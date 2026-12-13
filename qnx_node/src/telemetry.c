/*
 * telemetry.c - Tier 2 (SCHED_FIFO 20, 25 Hz)
 *
 *  - drains the per-cycle SPSC timing ring (wait-free for Tier 1)
 *  - grabs the latest state via the triple buffer (wait-free for Tier 1)
 *  - streams one JSON datagram to HOST_IP:5005
 *  - polls a non-blocking UDP socket on :5006 for dashboard commands
 *      SPAWN_OBSTACLE / RESET_SIM -> forwarded to Tier 1
 *                                    (QNX: MsgSend -> MsgReceive/MsgReply)
 *      TOGGLE_STRESS              -> flips the Tier 3 workers
 */
#include "telemetry.h"
#include "app.h"
#include "platform.h"

#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define JSON_CAP 8192

typedef struct {
    char   buf[JSON_CAP];
    size_t len;
    int    overflow;
} jbuf_t;

static void jb_printf(jbuf_t *j, const char *fmt, ...)
{
    va_list ap;
    int n;
    if (j->overflow) return;
    va_start(ap, fmt);
    n = vsnprintf(j->buf + j->len, JSON_CAP - j->len, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= JSON_CAP - j->len) {
        j->overflow = 1;
        return;
    }
    j->len += (size_t)n;
}

typedef struct {
    char     last_cmd[24];
    double   last_rtt_us;
    uint32_t count;
    uint32_t rejected;
} cmd_stats_t;

static const char *mode_name(robot_mode_t m)
{
    switch (m) {
    case MODE_NAV:    return "NAV";
    case MODE_AVOID:  return "AVOID";
    case MODE_REFLEX: return "REFLEX";
    }
    return "?";
}

static void handle_command(app_t *app, char *text, cmd_stats_t *cs)
{
    char *p;
    int cmd = CMD_NONE;
    const char *name = NULL;

    for (p = text; *p; p++) *p = (char)toupper((unsigned char)*p);

    if (strstr(text, "SPAWN_OBSTACLE"))      { cmd = CMD_SPAWN_OBSTACLE; name = "SPAWN_OBSTACLE"; }
    else if (strstr(text, "TOGGLE_STRESS"))  { cmd = CMD_TOGGLE_STRESS;  name = "TOGGLE_STRESS"; }
    else if (strstr(text, "RESET_SIM"))      { cmd = CMD_RESET_SIM;      name = "RESET_SIM"; }
    else {
        cs->rejected++;
        return;
    }

    if (cmd == CMD_TOGGLE_STRESS) {
        int on = !stress_is_on(&app->stress);
        stress_set(&app->stress, on);
        cs->last_rtt_us = 0.0;
        printf("[tier2] stress %s (%d workers)\n", on ? "ON" : "OFF", app->stress.nworkers);
    } else {
        uint64_t t0 = plat_cycles();
        int rc = rt_command_send(cmd);
        uint64_t t1 = plat_cycles();
        cs->last_rtt_us = (double)plat_cycles_to_ns(t1 - t0) / 1000.0;
        if (rc != 0) {
            cs->rejected++;
            printf("[tier2] command %s rejected by control thread\n", name);
            return;
        }
        printf("[tier2] %s delivered via %s in %.1f us\n", name, plat_ipc_name(), cs->last_rtt_us);
    }
    snprintf(cs->last_cmd, sizeof cs->last_cmd, "%s", name);
    cs->count++;
    fflush(stdout);
}

static void build_json(jbuf_t *j, const app_t *app, const app_snapshot_t *sn,
                       uint32_t seq, uint32_t n, double hz,
                       double exec_avg, double exec_max,
                       double jit_avg, double jit_max,
                       double gflops, const cmd_stats_t *cs)
{
    const sim_t *s = &sn->sim;
    const robot_t *r = &s->robot;
    const ctrl_metrics_t *m = &sn->m;
    int i, first;

    j->len = 0;
    j->overflow = 0;

    jb_printf(j, "{\"v\":1,\"os\":\"%s\",\"seq\":%u,\"t\":%.3f,", plat_name(), seq, s->t);
    jb_printf(j, "\"world\":[%.1f,%.1f],", WORLD_W, WORLD_H);
    jb_printf(j, "\"cfg\":{\"rr\":%.2f,\"safe\":%.2f,\"lr\":%.1f,\"prio\":[%d,%d,%d]},",
              ROBOT_RADIUS, SAFETY_DIST, LIDAR_RANGE, PRIO_CONTROL, PRIO_TELEMETRY, PRIO_STRESS);

    jb_printf(j, "\"r\":{\"x\":%.4f,\"y\":%.4f,\"vx\":%.4f,\"vy\":%.4f,"
                 "\"fx\":%.2f,\"fy\":%.2f,\"ax\":%.3f,\"ay\":%.3f,"
                 "\"mode\":%d,\"mode_s\":\"%s\",\"wp\":%d,\"gx\":%.2f,\"gy\":%.2f},",
              r->x, r->y, r->vx, r->vy, r->fx, r->fy, r->imu_ax, r->imu_ay,
              (int)r->mode, mode_name(r->mode), r->wp, r->gx, r->gy);

    jb_printf(j, "\"thr\":[%.3f,%.3f,%.3f,%.3f],", r->thr[0], r->thr[1], r->thr[2], r->thr[3]);

    jb_printf(j, "\"koz\":[");
    for (i = 0; i < NUM_KOZ; i++) {
        jb_printf(j, "%s[%.3f,%.3f,%.2f]", i ? "," : "", s->koz[i].x, s->koz[i].y, s->koz[i].r);
    }
    jb_printf(j, "],\"obs\":[");
    first = 1;
    for (i = 0; i < MAX_OBSTACLES; i++) {
        const obstacle_t *o = &s->obs[i];
        if (!o->active) continue;
        jb_printf(j, "%s[%.3f,%.3f,%.2f,%.3f,%.3f,%d]", first ? "" : ",",
                  o->x, o->y, o->r, o->vx, o->vy, o->kind);
        first = 0;
    }
    jb_printf(j, "],\"lidar\":[");
    for (i = 0; i < LIDAR_BEAMS; i++) {
        jb_printf(j, "%s%.2f", i ? "," : "", s->lidar[i]);
    }
    jb_printf(j, "],");

    jb_printf(j, "\"m\":{\"n\":%u,\"hz\":%.1f,\"period_us\":%.3f,\"tick_us\":%.3f,"
                 "\"exec_avg\":%.2f,\"exec_max\":%.2f,\"jit_avg\":%.2f,\"jit_max\":%.2f,"
                 "\"exec_max_all\":%.2f,\"jit_max_all\":%.2f,\"exec_avg_all\":%.2f,"
                 "\"missed\":%llu,\"cycles\":%llu,\"drops\":%llu,"
                 "\"reflex\":%u,\"reflex_lat\":%.2f,\"reflex_lat_max\":%.2f,"
                 "\"collisions\":%u,\"koz_viol\":%u,\"spawned\":%u,\"min_clr\":%.3f,"
                 "\"rt\":%d,\"prio\":%d,\"tele_rt\":%d},",
              n, hz, m->period_us, m->tick_us,
              exec_avg, exec_max, jit_avg, jit_max,
              m->max_exec_us, m->max_jitter_us,
              m->cycles ? m->sum_exec_us / (double)m->cycles : 0.0,
              (unsigned long long)m->missed, (unsigned long long)m->cycles,
              (unsigned long long)m->sample_drops,
              s->reflex_events, m->last_reflex_lat_us, m->max_reflex_lat_us,
              s->collisions, s->koz_violations, s->spawned_total, s->min_clearance,
              m->policy == SCHED_FIFO, m->priority, app->telemetry_rt);

    jb_printf(j, "\"stress\":{\"on\":%d,\"workers\":%d,\"gflops\":%.3f},",
              stress_is_on((stress_ctx_t *)&app->stress), app->stress.nworkers, gflops);

    jb_printf(j, "\"ipc\":{\"mode\":\"%s\",\"last\":\"%s\",\"rtt_us\":%.2f,\"count\":%u,\"rejected\":%u}}",
              plat_ipc_name(), cs->last_cmd, cs->last_rtt_us, cs->count, cs->rejected);
}

void *telemetry_thread(void *arg)
{
    app_t *app = arg;
    static jbuf_t json;            /* static: keep the RT thread's stack small */
    struct sockaddr_in dst, bind_addr;
    int tx, rx, one = 1;
    uint64_t next, last_win, last_flops, last_flops_ns;
    uint32_t seq = 0;
    cmd_stats_t cs;
    double gflops = 0.0;
    /* 1 Hz console status line: evidence in the target's own terminal. */
    uint32_t sec_frames = 0, sec_n = 0;
    double sec_jit = 0.0, sec_exec = 0.0;
    uint64_t sec_t0 = plat_cycles();

    memset(&cs, 0, sizeof cs);
    snprintf(cs.last_cmd, sizeof cs.last_cmd, "NONE");

    tx = socket(AF_INET, SOCK_DGRAM, 0);
    rx = socket(AF_INET, SOCK_DGRAM, 0);
    if (tx < 0 || rx < 0) {
        perror("[tier2] socket");
        kill(getpid(), SIGTERM);
        return NULL;
    }

    memset(&dst, 0, sizeof dst);
    dst.sin_family = AF_INET;
    dst.sin_port   = htons((uint16_t)app->cfg.telem_port);
    if (inet_pton(AF_INET, app->cfg.host_ip, &dst.sin_addr) != 1) {
        fprintf(stderr, "[tier2] invalid host IP '%s'\n", app->cfg.host_ip);
        kill(getpid(), SIGTERM);
        return NULL;
    }

    setsockopt(rx, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    memset(&bind_addr, 0, sizeof bind_addr);
    bind_addr.sin_family      = AF_INET;
    bind_addr.sin_port        = htons((uint16_t)app->cfg.cmd_port);
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(rx, (struct sockaddr *)&bind_addr, sizeof bind_addr) < 0) {
        perror("[tier2] bind command port");
        kill(getpid(), SIGTERM);
        return NULL;
    }
    fcntl(rx, F_SETFL, fcntl(rx, F_GETFL, 0) | O_NONBLOCK);

    next          = plat_now_ns() + TELEMETRY_PERIOD_NS;
    last_win      = plat_cycles();
    last_flops    = stress_total_flops(&app->stress);
    last_flops_ns = plat_now_ns();

    while (atomic_load_explicit(&app->running, memory_order_relaxed)) {
        cycle_sample_t smp;
        uint32_t n = 0;
        double sum_exec = 0.0, max_exec = 0.0, sum_jit = 0.0, max_jit = 0.0;
        double win_s, hz;
        uint64_t now_c, now_ns, flops;
        const app_snapshot_t *sn;
        char cbuf[128];
        int guard;

        plat_sleep_until_ns(next);
        next += TELEMETRY_PERIOD_NS;
        now_ns = plat_now_ns();
        if (now_ns > next) next = now_ns + TELEMETRY_PERIOD_NS;

        /* 1. Commands (non-blocking) */
        for (guard = 0; guard < 16; guard++) {
            struct sockaddr_in from;
            socklen_t fl = sizeof from;
            ssize_t got = recvfrom(rx, cbuf, sizeof cbuf - 1, 0, (struct sockaddr *)&from, &fl);
            if (got <= 0) break;
            cbuf[got] = '\0';
            handle_command(app, cbuf, &cs);
        }

        /* 2. Drain timing samples written by Tier 1 */
        while (ring_pop(&app->samples, &smp)) {
            n++;
            sum_exec += smp.exec_us;
            sum_jit  += smp.jitter_us;
            if (smp.exec_us   > max_exec) max_exec = smp.exec_us;
            if (smp.jitter_us > max_jit)  max_jit  = smp.jitter_us;
        }
        now_c = plat_cycles();
        win_s = (double)plat_cycles_to_ns(now_c - last_win) * 1e-9;
        last_win = now_c;
        hz = win_s > 0.0 ? (double)n / win_s : 0.0;

        /* 3. Stress throughput */
        flops = stress_total_flops(&app->stress);
        if (now_ns > last_flops_ns + 200000000ULL) {
            gflops = (double)(flops - last_flops) / (double)(now_ns - last_flops_ns);
            last_flops = flops;
            last_flops_ns = now_ns;
        }

        /* 4. Latest state snapshot */
        if (!atomic_load(&app->control_ready)) continue;
        tb_acquire(&app->snap_idx);
        sn = &app->snap_buf[tb_front(&app->snap_idx)];

        /* 5. Serialize + send */
        build_json(&json, app, sn, seq++, n, hz,
                   n ? sum_exec / n : 0.0, max_exec,
                   n ? sum_jit / n : 0.0, max_jit,
                   gflops, &cs);
        if (!json.overflow) {
            sendto(tx, json.buf, json.len, 0, (struct sockaddr *)&dst, sizeof dst);
        }

        /* 6. Once per second: one line of determinism metrics on stdout */
        sec_n += n;
        if (max_jit  > sec_jit)  sec_jit  = max_jit;
        if (max_exec > sec_exec) sec_exec = max_exec;
        if (++sec_frames >= 1000000000ULL / TELEMETRY_PERIOD_NS) {
            double s = (double)plat_cycles_to_ns(now_c - sec_t0) * 1e-9;
            printf("[t=%6.1fs] %7.1f Hz  jit_max %7.2f us  exec_max %7.2f us  "
                   "missed %llu/%llu  reflex %u (%.1f us)  ipc %.1f us  stress %s\n",
                   sn->sim.t, s > 0.0 ? sec_n / s : 0.0, sec_jit, sec_exec,
                   (unsigned long long)sn->m.missed, (unsigned long long)sn->m.cycles,
                   sn->sim.reflex_events, sn->m.last_reflex_lat_us, cs.last_rtt_us,
                   stress_is_on(&app->stress) ? "ON" : "off");
            fflush(stdout);
            sec_frames = 0; sec_n = 0; sec_jit = 0.0; sec_exec = 0.0;
            sec_t0 = now_c;
        }
    }

    close(tx);
    close(rx);
    return NULL;
}
