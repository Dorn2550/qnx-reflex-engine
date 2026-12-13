/*
 * platform.h - OS abstraction layer.
 *
 *   __QNXNTO__ : QNX Neutrino native primitives
 *                - ClockCycles() + syspage cycles_per_sec
 *                - ChannelCreate / timer_create(SIGEV_PULSE) / MsgReceive
 *                - MsgSend / MsgReply for commands into the control thread
 *                - ClockPeriod() to tune the system tick
 *
 *   otherwise  : portable POSIX fallback for sanity checks on Linux
 *                - clock_gettime(CLOCK_MONOTONIC)
 *                - clock_nanosleep(TIMER_ABSTIME) periodic release
 *                - lock-free SPSC queue for commands
 */
#ifndef RE_PLATFORM_H
#define RE_PLATFORM_H

#include <stdint.h>
#include <pthread.h>

typedef enum {
    CMD_NONE           = 0,
    CMD_SPAWN_OBSTACLE = 1,
    CMD_TOGGLE_STRESS  = 2,
    CMD_RESET_SIM      = 3
} cmd_code_t;

typedef enum {
    RT_WAKE_TICK = 0,      /* periodic release                     */
    RT_WAKE_COMMAND,       /* synchronous command (QNX MsgSend)    */
    RT_WAKE_ERROR
} rt_wake_t;

/* ---- general ------------------------------------------------------ */
const char *plat_name(void);
const char *plat_ipc_name(void);
int         plat_init(void);
uint64_t    plat_cycles(void);                 /* free-running high-res counter */
uint64_t    plat_cycles_to_ns(uint64_t delta);
uint64_t    plat_now_ns(void);                 /* CLOCK_MONOTONIC */
void        plat_sleep_until_ns(uint64_t abs_ns);
void        plat_sleep_ms(unsigned ms);
int         plat_num_cpus(void);
int         plat_set_tick_us(unsigned us);     /* QNX ClockPeriod; -1 on POSIX */
uint64_t    plat_get_tick_ns(void);
int         plat_lock_memory(void);

/* Create a thread with an explicit policy/priority. If the OS refuses
 * (e.g. Linux without CAP_SYS_NICE) it falls back to default scheduling
 * and *rt_ok is set to 0. */
int plat_thread_create(pthread_t *th, const char *name, int policy, int prio,
                       void *(*fn)(void *), void *arg, int *rt_ok);

/* ---- control-thread endpoint (server side) ------------------------ */
typedef struct rt_endpoint rt_endpoint_t;

rt_endpoint_t *rt_endpoint_open(uint64_t period_ns);
uint64_t       rt_endpoint_period_ns(const rt_endpoint_t *ep);
rt_wake_t      rt_endpoint_wait(rt_endpoint_t *ep, int *cmd);
void           rt_endpoint_ack(rt_endpoint_t *ep, int status);
int            rt_endpoint_poll_cmd(rt_endpoint_t *ep, int *cmd);
void           rt_endpoint_close(rt_endpoint_t *ep);

/* ---- client side (Tier 2) ----------------------------------------- */
/* QNX: blocking MsgSend() round-trip to the control thread.
 * POSIX: wait-free enqueue. Returns 0 on success. */
int rt_command_send(int cmd);

#endif /* RE_PLATFORM_H */
