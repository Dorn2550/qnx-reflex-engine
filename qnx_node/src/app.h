/*
 * app.h - Process-wide shared context for the three tiers.
 */
#ifndef RE_APP_H
#define RE_APP_H

#include <stdatomic.h>
#include <stdint.h>

#include "config.h"
#include "shared.h"
#include "sim.h"
#include "stress.h"

/* Metrics owned and written exclusively by Tier 1. */
typedef struct {
    uint64_t cycles;             /* since last RESET_SIM          */
    uint64_t total_cycles;       /* since process start           */
    uint64_t missed;             /* deadline misses               */
    uint64_t sample_drops;       /* SPSC ring full (never blocks) */
    double   period_us;          /* effective timer period        */
    double   tick_us;            /* OS tick (QNX ClockPeriod)     */
    double   last_exec_us;
    double   last_jitter_us;
    double   max_exec_us;
    double   max_jitter_us;
    double   sum_exec_us;
    double   last_reflex_lat_us; /* wake-up -> thruster command   */
    double   max_reflex_lat_us;
    uint32_t commands_applied;
    int      policy;             /* actual scheduling policy      */
    int      priority;           /* actual priority               */
} ctrl_metrics_t;

typedef struct {
    sim_t          sim;
    ctrl_metrics_t m;
} app_snapshot_t;

typedef struct {
    const char *host_ip;
    int         telem_port;
    int         cmd_port;
    int         workers;
    unsigned    tick_us;
    int         stress_on_start;
} app_config_t;

typedef struct {
    atomic_int     running;
    atomic_int     control_ready;
    uint64_t       ctrl_period_ns;   /* written before control_ready = 1 */
    app_config_t   cfg;
    int            telemetry_rt;

    /* Tier 1 -> Tier 2, wait-free */
    tb_index_t     snap_idx;
    app_snapshot_t snap_buf[3];
    sample_ring_t  samples;

    /* Tier 3 */
    stress_ctx_t   stress;
} app_t;

#endif /* RE_APP_H */
