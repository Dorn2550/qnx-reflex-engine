/*
 * main.c - Deterministic Robot Collision & Thruster Reflex Engine
 *
 *   Tier 1  rt-control   SCHED_FIFO 60   1 kHz   timer pulse -> sense -> reflex -> actuate
 *   Tier 2  telemetry    SCHED_FIFO 20   25 Hz   UDP JSON out / UDP commands in
 *   Tier 3  stress-N     SCHED_OTHER 10  free    FP matrix multiply, one per CPU
 *
 * Build:  make qnx   (qcc -Vgcc_ntox86_64)   |   make host   (gcc, Linux)
 */
#include "app.h"
#include "platform.h"
#include "sim.h"
#include "stress.h"
#include "telemetry.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static app_t g_app;     /* static storage: properly aligned, zeroed, locked */

/* ================================================================== */
/* Tier 1 - hard real-time reflex & thruster control loop              */
/* ================================================================== */
static void metrics_reset(ctrl_metrics_t *m)
{
    ctrl_metrics_t keep = *m;
    memset(m, 0, sizeof *m);
    m->total_cycles     = keep.total_cycles;
    m->period_us        = keep.period_us;
    m->tick_us          = keep.tick_us;
    m->policy           = keep.policy;
    m->priority         = keep.priority;
    m->commands_applied = keep.commands_applied;
}

static void apply_command(sim_t *sim, ctrl_metrics_t *m, int cmd)
{
    switch (cmd) {
    case CMD_SPAWN_OBSTACLE:
        sim_spawn_obstacle(sim);
        break;
    case CMD_RESET_SIM:
        sim_reset(sim);
        metrics_reset(m);
        break;
    default:
        return;
    }
    m->commands_applied++;
}

static void publish(app_t *app, const sim_t *sim, const ctrl_metrics_t *m)
{
    app_snapshot_t *out = &app->snap_buf[tb_back(&app->snap_idx)];
    out->sim = *sim;
    out->m   = *m;
    tb_publish(&app->snap_idx);
}

static void *control_thread(void *arg)
{
    app_t *app = arg;
    static sim_t sim;                 /* owned exclusively by Tier 1 */
    ctrl_metrics_t m;
    rt_endpoint_t *ep;
    uint64_t period_ns, prev_wake = 0;
    double dt;
    struct sched_param sp;
    int policy;

    memset(&m, 0, sizeof m);
    sim_reset(&sim);

    ep = rt_endpoint_open(CTRL_PERIOD_NS);
    if (!ep) {
        fprintf(stderr, "[tier1] cannot create periodic timer endpoint\n");
        kill(getpid(), SIGTERM);
        return NULL;
    }
    period_ns   = rt_endpoint_period_ns(ep);
    dt          = (double)period_ns * 1e-9;   /* physics step == real period */
    m.period_us = (double)period_ns / 1000.0;
    m.tick_us   = (double)plat_get_tick_ns() / 1000.0;
    if (pthread_getschedparam(pthread_self(), &policy, &sp) == 0) {
        m.policy   = policy;
        m.priority = sp.sched_priority;
    }

    publish(app, &sim, &m);
    app->ctrl_period_ns = period_ns;
    atomic_store(&app->control_ready, 1);   /* seq_cst: publishes the line above */

    while (atomic_load_explicit(&app->running, memory_order_relaxed)) {
        int cmd = CMD_NONE;
        uint64_t wake, actuated, done;
        double exec_us, jitter_us = 0.0;
        int reflex_edge;
        cycle_sample_t smp;

        rt_wake_t w = rt_endpoint_wait(ep, &cmd);
        if (w == RT_WAKE_COMMAND) {             /* QNX MsgSend from Tier 2 */
            apply_command(&sim, &m, cmd);
            rt_endpoint_ack(ep, 0);             /* MsgReply unblocks sender */
            continue;
        }
        if (w != RT_WAKE_TICK) continue;

        wake = plat_cycles();
        while (rt_endpoint_poll_cmd(ep, &cmd)) {  /* POSIX path */
            apply_command(&sim, &m, cmd);
        }

        /* sense -> decide -> actuate */
        sim_update_world(&sim, dt);
        sim_sense(&sim);
        reflex_edge = sim_control(&sim, dt);
        actuated = plat_cycles();               /* thruster command latched */
        sim_integrate(&sim, dt);

        if (reflex_edge) {
            m.last_reflex_lat_us = (double)plat_cycles_to_ns(actuated - wake) / 1000.0;
            if (m.last_reflex_lat_us > m.max_reflex_lat_us) {
                m.max_reflex_lat_us = m.last_reflex_lat_us;
            }
        }

        publish(app, &sim, &m);

        done    = plat_cycles();
        exec_us = (double)plat_cycles_to_ns(done - wake) / 1000.0;
        m.total_cycles++;
        m.cycles++;

        if (prev_wake != 0) {
            int64_t interval = (int64_t)plat_cycles_to_ns(wake - prev_wake);
            int64_t late     = interval - (int64_t)period_ns;
            jitter_us = fabs((double)late) / 1000.0;

            if (m.total_cycles > STATS_WARMUP_CYCLES) {
                uint64_t miss = 0;
                /* whole releases that never ran */
                if (late >= (int64_t)period_ns) {
                    miss = (uint64_t)(late / (int64_t)period_ns);
                    late -= (int64_t)miss * (int64_t)period_ns;
                }
                if (late < 0) late = 0;
                /* this release finished after its deadline */
                if ((double)late / 1000.0 + exec_us > m.period_us) {
                    miss++;
                }
                m.missed += miss;
                if (jitter_us > m.max_jitter_us) m.max_jitter_us = jitter_us;
                if (exec_us   > m.max_exec_us)   m.max_exec_us   = exec_us;
            }
        }
        prev_wake = wake;

        m.last_exec_us   = exec_us;
        m.last_jitter_us = jitter_us;
        m.sum_exec_us   += exec_us;

        smp.exec_us   = (float)exec_us;
        smp.jitter_us = (float)jitter_us;
        if (!ring_push(&app->samples, smp)) {
            m.sample_drops++;
        }
    }

    rt_endpoint_close(ep);
    return NULL;
}

/* ================================================================== */
/* Startup                                                             */
/* ================================================================== */
static void usage(const char *prog)
{
    printf("Usage: %s [options]\n"
           "  -H <ip>     dashboard host IP           (default %s)\n"
           "  -p <port>   telemetry UDP port          (default %d)\n"
           "  -c <port>   command UDP listen port     (default %d)\n"
           "  -w <n>      stress worker threads       (default: #CPUs)\n"
           "  -t <us>     QNX system tick (ClockPeriod) in us, e.g. 100\n"
           "  -S          start with CPU stress enabled\n"
           "  -h          this help\n",
           prog, DEFAULT_HOST_IP, DEFAULT_TELEM_PORT, DEFAULT_CMD_PORT);
}

static const char *policy_str(int ok, const char *want)
{
    return ok ? want : "DEFAULT (no RT privilege!)";
}

int main(int argc, char **argv)
{
    app_t *app = &g_app;
    pthread_t th_ctrl, th_tele;
    sigset_t sigs;
    int opt, sig, ctrl_rt = 0, i;
    const app_snapshot_t *fin;

    app->cfg.host_ip         = DEFAULT_HOST_IP;
    app->cfg.telem_port      = DEFAULT_TELEM_PORT;
    app->cfg.cmd_port        = DEFAULT_CMD_PORT;
    app->cfg.workers         = 0;
    app->cfg.tick_us         = 0;
    app->cfg.stress_on_start = 0;

    while ((opt = getopt(argc, argv, "H:p:c:w:t:Sh")) != -1) {
        switch (opt) {
        case 'H': app->cfg.host_ip    = optarg; break;
        case 'p': app->cfg.telem_port = atoi(optarg); break;
        case 'c': app->cfg.cmd_port   = atoi(optarg); break;
        case 'w': app->cfg.workers    = atoi(optarg); break;
        case 't': app->cfg.tick_us    = (unsigned)atoi(optarg); break;
        case 'S': app->cfg.stress_on_start = 1; break;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 2;
        }
    }
    if (app->cfg.workers <= 0) app->cfg.workers = plat_num_cpus();

    if (plat_init() != 0) {
        fprintf(stderr, "platform init failed\n");
        return 1;
    }
    if (app->cfg.tick_us) {
        if (plat_set_tick_us(app->cfg.tick_us) != 0) {
            fprintf(stderr, "[warn] could not set system tick to %u us: %s\n",
                    app->cfg.tick_us, strerror(errno));
        }
    }
    if (plat_lock_memory() != 0) {
        fprintf(stderr, "[warn] mlockall failed (%s) - page faults possible\n", strerror(errno));
    }

    atomic_init(&app->running, 1);
    atomic_init(&app->control_ready, 0);
    tb_init(&app->snap_idx);
    ring_init(&app->samples);

    /* Signals are handled synchronously by main() only. */
    sigemptyset(&sigs);
    sigaddset(&sigs, SIGINT);
    sigaddset(&sigs, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &sigs, NULL);
    signal(SIGPIPE, SIG_IGN);

    /* Tier 1 */
    if (plat_thread_create(&th_ctrl, "rt-control", SCHED_FIFO, PRIO_CONTROL,
                           control_thread, app, &ctrl_rt) != 0) {
        fprintf(stderr, "cannot create control thread\n");
        return 1;
    }
    for (i = 0; i < 2000 && !atomic_load(&app->control_ready); i++) {
        plat_sleep_ms(1);
    }

    /* Tier 3 */
    if (stress_start(&app->stress, &app->running, app->cfg.workers) != 0) {
        fprintf(stderr, "[warn] no stress workers started\n");
    }
    if (app->cfg.stress_on_start) stress_set(&app->stress, 1);

    /* Tier 2 */
    if (plat_thread_create(&th_tele, "telemetry", SCHED_FIFO, PRIO_TELEMETRY,
                           telemetry_thread, app, &app->telemetry_rt) != 0) {
        fprintf(stderr, "cannot create telemetry thread\n");
        atomic_store(&app->running, 0);
        pthread_join(th_ctrl, NULL);
        return 1;
    }

    printf("\n=== Deterministic Robot Collision & Thruster Reflex Engine ===\n");
    printf("  OS            : %s\n", plat_name());
    printf("  Tier 1 control: %s prio %d, period %.3f us (OS tick %.3f us)\n",
           policy_str(ctrl_rt, "SCHED_FIFO"), PRIO_CONTROL,
           atomic_load(&app->control_ready) ? (double)app->ctrl_period_ns / 1000.0
                                            : (double)CTRL_PERIOD_NS / 1000.0,
           (double)plat_get_tick_ns() / 1000.0);
    printf("  Tier 2 telem  : %s prio %d, 25 Hz -> %s:%d, commands on :%d\n",
           policy_str(app->telemetry_rt, "SCHED_FIFO"), PRIO_TELEMETRY,
           app->cfg.host_ip, app->cfg.telem_port, app->cfg.cmd_port);
    printf("  Tier 3 stress : %d workers, SCHED_OTHER prio %d, %s\n",
           app->stress.nworkers, PRIO_STRESS, app->cfg.stress_on_start ? "ON" : "idle");
    printf("  Command IPC   : %s\n", plat_ipc_name());
    printf("  Ctrl-C to stop.\n\n");
    fflush(stdout);

    sigwait(&sigs, &sig);
    printf("\n[main] signal %d - shutting down\n", sig);

    atomic_store(&app->running, 0);
    stress_set(&app->stress, 0);
    pthread_join(th_tele, NULL);
    pthread_join(th_ctrl, NULL);
    stress_join(&app->stress);

    /* All other threads are gone: main may act as the snapshot reader now. */
    tb_acquire(&app->snap_idx);
    fin = &app->snap_buf[tb_front(&app->snap_idx)];
    printf("[main] cycles=%llu missed=%llu max_jitter=%.2f us max_exec=%.2f us "
           "reflex=%u collisions=%u\n",
           (unsigned long long)fin->m.cycles, (unsigned long long)fin->m.missed,
           fin->m.max_jitter_us, fin->m.max_exec_us,
           fin->sim.reflex_events, fin->sim.collisions);
    return 0;
}
