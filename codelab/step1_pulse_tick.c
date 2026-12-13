/*
 * Codelab step 1: a 1 kHz loop released by a QNX timer pulse.
 *
 *   qcc -Vgcc_ntox86_64 -o pulse_tick step1_pulse_tick.c -lm
 *   ./pulse_tick            # period = 1 000 000 ns exactly
 *   ./pulse_tick round      # period = whole number of system ticks
 *
 * Run as root so the thread can use SCHED_FIFO priority 60.
 */
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>

#define TICK_CODE   (_PULSE_CODE_MINAVAIL + 1)
#define PERIOD_NS   1000000ULL
#define CYCLES      5000
#define PRIO        60

int main(int argc, char **argv)
{
    struct sched_param sp;
    struct sigevent ev;
    struct itimerspec its;
    struct _clockperiod cp;
    struct _pulse pulse;
    timer_t timer;
    uint64_t period_ns = PERIOD_NS, prev = 0;
    double ns_per_cycle, sum_jit = 0.0, max_jit = 0.0;
    int chid, coid, rc, i = 0, late = 0;

    /* 1. Run this thread at SCHED_FIFO 60. */
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = PRIO;
    rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) {
        fprintf(stderr, "SCHED_FIFO %d failed: %s (run as root)\n", PRIO, strerror(rc));
    }

    /* 2. A channel to receive on, and a connection the timer delivers to. */
    chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (chid == -1) { perror("ChannelCreate"); return 1; }
    coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) { perror("ConnectAttach"); return 1; }

    /* 3. Optionally round the period to whole system ticks. */
    if (ClockPeriod(CLOCK_REALTIME, NULL, &cp, 0) == 0) {
        printf("system tick: %lu ns\n", (unsigned long)cp.nsec);
        if (argc > 1 && strcmp(argv[1], "round") == 0 && cp.nsec > 0) {
            uint64_t n = (PERIOD_NS + cp.nsec / 2) / cp.nsec;
            period_ns = (n ? n : 1) * cp.nsec;
        }
    }
    printf("timer period: %llu ns\n", (unsigned long long)period_ns);

    /* 4. A periodic timer that sends a pulse instead of a signal. */
    SIGEV_PULSE_INIT(&ev, coid, PRIO, TICK_CODE, 0);
    if (timer_create(CLOCK_MONOTONIC, &ev, &timer) == -1) { perror("timer_create"); return 1; }
    memset(&its, 0, sizeof its);
    its.it_value.tv_sec  = (time_t)(period_ns / 1000000000ULL);
    its.it_value.tv_nsec = (long)(period_ns % 1000000000ULL);
    its.it_interval      = its.it_value;
    if (timer_settime(timer, 0, &its, NULL) == -1) { perror("timer_settime"); return 1; }

    /* 5. ClockCycles() ticks at cycles_per_sec. */
    ns_per_cycle = 1e9 / (double)SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    /* 6. The loop: block in MsgReceive until the kernel delivers the pulse. */
    while (i < CYCLES) {
        long rcvid = MsgReceive(chid, &pulse, sizeof pulse, NULL);
        uint64_t now;

        if (rcvid == -1) {
            if (errno == EINTR) continue;
            perror("MsgReceive");
            return 1;
        }
        if (rcvid > 0) {                    /* a message, not a pulse */
            MsgError(rcvid, ENOSYS);
            continue;
        }
        if (pulse.code != TICK_CODE) continue;

        now = ClockCycles();
        if (prev != 0) {
            double interval_ns = (double)(now - prev) * ns_per_cycle;
            double jit_us = fabs(interval_ns - (double)period_ns) / 1000.0;
            sum_jit += jit_us;
            if (jit_us > max_jit) max_jit = jit_us;
            if (interval_ns > 1.5 * (double)period_ns) late++;
            i++;
        }
        prev = now;
    }

    printf("%d cycles  avg jitter %.2f us  max jitter %.2f us  intervals > 1.5 periods: %d\n",
           CYCLES, sum_jit / CYCLES, max_jit, late);

    timer_delete(timer);
    ConnectDetach(coid);
    ChannelDestroy(chid);
    return 0;
}
