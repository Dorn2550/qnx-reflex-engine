/*
 * platform.c - QNX Neutrino native implementation + POSIX fallback.
 */
#include "platform.h"
#include "config.h"

#include <errno.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sched.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>

#ifdef __QNXNTO__
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <sys/siginfo.h>
#endif

/* ================================================================== */
/* Common helpers                                                      */
/* ================================================================== */
uint64_t plat_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

void plat_sleep_until_ns(uint64_t abs_ns)
{
    struct timespec ts;
    ts.tv_sec  = (time_t)(abs_ns / 1000000000ULL);
    ts.tv_nsec = (long)(abs_ns % 1000000000ULL);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
        /* retry */
    }
}

void plat_sleep_ms(unsigned ms)
{
    plat_sleep_until_ns(plat_now_ns() + (uint64_t)ms * 1000000ULL);
}

int plat_lock_memory(void)
{
    /* No page faults inside the 1 kHz loop. */
#ifndef __QNXNTO__
    /* Linux without root: RLIMIT_MEMLOCK is small (often 8 MB), and
     * MCL_FUTURE would make later thread stacks fail with EAGAIN.
     * Lock only what is mapped now. */
    if (geteuid() != 0) {
        return mlockall(MCL_CURRENT);
    }
#endif
    return mlockall(MCL_CURRENT | MCL_FUTURE);
}

/* Every thread here keeps big buffers on the heap, so a small stack keeps
 * the locked footprint down (8 MB default x 30+ threads otherwise). */
#define PLAT_THREAD_STACK (256u * 1024u)

int plat_thread_create(pthread_t *th, const char *name, int policy, int prio,
                       void *(*fn)(void *), void *arg, int *rt_ok)
{
    pthread_attr_t attr;
    struct sched_param sp;
    int rc;

    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, PLAT_THREAD_STACK);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, policy);
    memset(&sp, 0, sizeof sp);
#ifndef __QNXNTO__
    if (policy == SCHED_OTHER) {
        prio = 0;               /* Linux: SCHED_OTHER must use priority 0 */
    }
#endif
    sp.sched_priority = prio;
    pthread_attr_setschedparam(&attr, &sp);

    rc = pthread_create(th, &attr, fn, arg);
    pthread_attr_destroy(&attr);

    if (rc == 0) {
        if (rt_ok) *rt_ok = 1;
    } else if (rc == EPERM || rc == EINVAL || rc == ENOTSUP) {
        /* Not privileged for this policy: fall back so the demo still runs. */
        pthread_attr_init(&attr);
        pthread_attr_setstacksize(&attr, PLAT_THREAD_STACK);
        rc = pthread_create(th, &attr, fn, arg);
        pthread_attr_destroy(&attr);
        if (rt_ok) *rt_ok = 0;
    }
    if (rc == 0 && name) {
        pthread_setname_np(*th, name);
    }
    return rc;
}

/* ================================================================== */
/* QNX Neutrino implementation                                         */
/* ================================================================== */
#ifdef __QNXNTO__

#define PULSE_CODE_TICK   (_PULSE_CODE_MINAVAIL + 1)
#define CTRL_MSG_TYPE     0x5245u   /* 'RE' - above the _IO_* system range */

typedef struct {
    uint16_t type;
    uint16_t subtype;
    int32_t  cmd;
} ctrl_msg_t;

typedef struct {
    int32_t  status;
    uint32_t reserved;
} ctrl_reply_t;

typedef union {
    struct _pulse pulse;
    ctrl_msg_t    msg;
} ctrl_rx_t;

struct rt_endpoint {
    int      chid;
    int      pulse_coid;
    timer_t  timer;
    uint64_t period_ns;
    long     pending_rcvid;   /* rcvid_t is 64-bit on newer SDPs */
};

static double             g_ns_per_cycle = 1.0;
static atomic_int         g_chid = -1;
static _Thread_local int  t_client_coid = -1;

const char *plat_name(void)     { return "QNX Neutrino"; }
const char *plat_ipc_name(void) { return "MsgSend/MsgReceive/MsgReply"; }

int plat_init(void)
{
    uint64_t cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    if (cps == 0) {
        return -1;
    }
    g_ns_per_cycle = 1e9 / (double)cps;
    return 0;
}

uint64_t plat_cycles(void)
{
    return ClockCycles();
}

uint64_t plat_cycles_to_ns(uint64_t delta)
{
    return (uint64_t)((double)delta * g_ns_per_cycle);
}

int plat_num_cpus(void)
{
    return _syspage_ptr->num_cpu;
}

int plat_set_tick_us(unsigned us)
{
    struct _clockperiod cp;
    cp.nsec  = (unsigned long)us * 1000UL;
    cp.fract = 0;
    return ClockPeriod(CLOCK_REALTIME, &cp, NULL, 0);
}

uint64_t plat_get_tick_ns(void)
{
    struct _clockperiod cp;
    if (ClockPeriod(CLOCK_REALTIME, NULL, &cp, 0) == -1 || cp.nsec == 0) {
        return 1000000ULL;
    }
    return (uint64_t)cp.nsec;
}

rt_endpoint_t *rt_endpoint_open(uint64_t period_ns)
{
    rt_endpoint_t *ep = calloc(1, sizeof *ep);
    struct sigevent ev;
    struct itimerspec its;
    uint64_t tick, n;

    if (!ep) return NULL;
    ep->pending_rcvid = -1;

    /* _NTO_CHF_FIXED_PRIORITY: the control thread must NOT inherit the
     * (lower) priority of a client that sends it a message.            */
    ep->chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (ep->chid == -1) {
        perror("ChannelCreate");
        free(ep);
        return NULL;
    }

    ep->pulse_coid = ConnectAttach(0, 0, ep->chid, _NTO_SIDE_CHANNEL, 0);
    if (ep->pulse_coid == -1) {
        perror("ConnectAttach");
        ChannelDestroy(ep->chid);
        free(ep);
        return NULL;
    }

    SIGEV_PULSE_INIT(&ev, ep->pulse_coid, PRIO_CONTROL, PULSE_CODE_TICK, 0);
    if (timer_create(CLOCK_MONOTONIC, &ev, &ep->timer) == -1) {
        perror("timer_create");
        ConnectDetach(ep->pulse_coid);
        ChannelDestroy(ep->chid);
        free(ep);
        return NULL;
    }

    /* Timers expire on system-tick boundaries. Use an exact multiple of the
     * real tick (e.g. 999 847 ns on many x86 targets) so the release
     * pattern never "beats" against the tick and produces a 2-tick gap.  */
    tick = plat_get_tick_ns();
    n = (period_ns + tick / 2) / tick;
    if (n == 0) n = 1;
    ep->period_ns = n * tick;

    memset(&its, 0, sizeof its);
    its.it_value.tv_sec     = (time_t)(ep->period_ns / 1000000000ULL);
    its.it_value.tv_nsec    = (long)(ep->period_ns % 1000000000ULL);
    its.it_interval         = its.it_value;
    if (timer_settime(ep->timer, 0, &its, NULL) == -1) {
        perror("timer_settime");
        timer_delete(ep->timer);
        ConnectDetach(ep->pulse_coid);
        ChannelDestroy(ep->chid);
        free(ep);
        return NULL;
    }

    atomic_store(&g_chid, ep->chid);
    return ep;
}

uint64_t rt_endpoint_period_ns(const rt_endpoint_t *ep)
{
    return ep->period_ns;
}

rt_wake_t rt_endpoint_wait(rt_endpoint_t *ep, int *cmd)
{
    ctrl_rx_t rx;

    for (;;) {
        long rcvid = MsgReceive(ep->chid, &rx, sizeof rx, NULL);
        if (rcvid == -1) {
            if (errno == EINTR) continue;
            return RT_WAKE_ERROR;
        }
        if (rcvid == 0) {                       /* pulse */
            if (rx.pulse.code == PULSE_CODE_TICK) {
                return RT_WAKE_TICK;
            }
            continue;
        }
        if (rx.msg.type != CTRL_MSG_TYPE) {     /* unknown message */
            MsgError(rcvid, ENOSYS);
            continue;
        }
        ep->pending_rcvid = rcvid;
        *cmd = rx.msg.cmd;
        return RT_WAKE_COMMAND;
    }
}

void rt_endpoint_ack(rt_endpoint_t *ep, int status)
{
    ctrl_reply_t rep;
    if (ep->pending_rcvid <= 0) return;
    rep.status   = status;
    rep.reserved = 0;
    MsgReply(ep->pending_rcvid, EOK, &rep, sizeof rep);
    ep->pending_rcvid = -1;
}

int rt_endpoint_poll_cmd(rt_endpoint_t *ep, int *cmd)
{
    (void)ep; (void)cmd;
    return 0;   /* commands arrive synchronously via MsgReceive */
}

void rt_endpoint_close(rt_endpoint_t *ep)
{
    if (!ep) return;
    atomic_store(&g_chid, -1);
    timer_delete(ep->timer);
    ConnectDetach(ep->pulse_coid);
    ChannelDestroy(ep->chid);
    free(ep);
}

int rt_command_send(int cmd)
{
    ctrl_msg_t   msg;
    ctrl_reply_t rep;
    int chid = atomic_load(&g_chid);

    if (chid < 0) return -1;
    if (t_client_coid == -1) {
        t_client_coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
        if (t_client_coid == -1) return -1;
    }
    msg.type    = CTRL_MSG_TYPE;
    msg.subtype = 0;
    msg.cmd     = cmd;
    if (MsgSend(t_client_coid, &msg, sizeof msg, &rep, sizeof rep) == -1) {
        return -1;
    }
    return rep.status;
}

/* ================================================================== */
/* POSIX fallback implementation                                       */
/* ================================================================== */
#else

struct rt_endpoint {
    uint64_t period_ns;
    uint64_t next_ns;
};

static struct {
    _Atomic uint32_t head;
    _Atomic uint32_t tail;
    int              buf[CMD_QUEUE_SIZE];
} g_cmdq;

static atomic_int g_ep_ready = 0;

const char *plat_name(void)     { return "POSIX (Linux)"; }
const char *plat_ipc_name(void) { return "lock-free SPSC queue"; }

int plat_init(void)               { return 0; }
uint64_t plat_cycles(void)        { return plat_now_ns(); }
uint64_t plat_cycles_to_ns(uint64_t delta) { return delta; }

int plat_num_cpus(void)
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 0 ? (int)n : 1;
}

int plat_set_tick_us(unsigned us)
{
    (void)us;
    errno = ENOTSUP;
    return -1;
}

uint64_t plat_get_tick_ns(void)
{
    struct timespec res;
    if (clock_getres(CLOCK_MONOTONIC, &res) == 0) {
        return (uint64_t)res.tv_sec * 1000000000ULL + (uint64_t)res.tv_nsec;
    }
    return 1;
}

rt_endpoint_t *rt_endpoint_open(uint64_t period_ns)
{
    rt_endpoint_t *ep = calloc(1, sizeof *ep);
    if (!ep) return NULL;
    ep->period_ns = period_ns;
    ep->next_ns   = plat_now_ns() + period_ns;
    atomic_store(&g_ep_ready, 1);
    return ep;
}

uint64_t rt_endpoint_period_ns(const rt_endpoint_t *ep)
{
    return ep->period_ns;
}

rt_wake_t rt_endpoint_wait(rt_endpoint_t *ep, int *cmd)
{
    uint64_t now;
    (void)cmd;

    plat_sleep_until_ns(ep->next_ns);
    ep->next_ns += ep->period_ns;
    now = plat_now_ns();
    if (now > ep->next_ns) {
        /* Overran by more than a period: skip the lost releases (they are
         * counted as missed deadlines from the long wake-up interval).  */
        uint64_t behind = (now - ep->next_ns) / ep->period_ns + 1;
        ep->next_ns += behind * ep->period_ns;
    }
    return RT_WAKE_TICK;
}

void rt_endpoint_ack(rt_endpoint_t *ep, int status)
{
    (void)ep; (void)status;
}

int rt_endpoint_poll_cmd(rt_endpoint_t *ep, int *cmd)
{
    uint32_t t = atomic_load_explicit(&g_cmdq.tail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(&g_cmdq.head, memory_order_acquire);
    (void)ep;
    if (t == h) return 0;
    *cmd = g_cmdq.buf[t & (CMD_QUEUE_SIZE - 1)];
    atomic_store_explicit(&g_cmdq.tail, t + 1, memory_order_release);
    return 1;
}

void rt_endpoint_close(rt_endpoint_t *ep)
{
    atomic_store(&g_ep_ready, 0);
    free(ep);
}

int rt_command_send(int cmd)
{
    uint32_t h, t;
    if (!atomic_load(&g_ep_ready)) return -1;
    h = atomic_load_explicit(&g_cmdq.head, memory_order_relaxed);
    t = atomic_load_explicit(&g_cmdq.tail, memory_order_acquire);
    if (h - t >= CMD_QUEUE_SIZE) return -1;   /* full */
    g_cmdq.buf[h & (CMD_QUEUE_SIZE - 1)] = cmd;
    atomic_store_explicit(&g_cmdq.head, h + 1, memory_order_release);
    return 0;
}

#endif /* __QNXNTO__ */
