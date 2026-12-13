/*
 * config.h - Compile-time configuration for the
 *            Deterministic Robot Collision & Thruster Reflex Engine.
 */
#ifndef RE_CONFIG_H
#define RE_CONFIG_H

/* ------------------------------------------------------------------ */
/* Timing                                                              */
/* ------------------------------------------------------------------ */
#define CTRL_PERIOD_NS          1000000ULL   /* Tier 1: 1 kHz            */
#define TELEMETRY_PERIOD_NS     40000000ULL  /* Tier 2: 25 Hz            */
#define STATS_WARMUP_CYCLES     200          /* ignore first 200 ms (cold caches, page-in) */

/* ------------------------------------------------------------------ */
/* Priorities (QNX: 1..255, Linux SCHED_FIFO: 1..99)                    */
/* ------------------------------------------------------------------ */
#define PRIO_CONTROL            60   /* Tier 1  SCHED_FIFO */
#define PRIO_TELEMETRY          20   /* Tier 2  SCHED_FIFO */
#define PRIO_STRESS             10   /* Tier 3  SCHED_OTHER (QNX: RR-like at prio 10) */

/* ------------------------------------------------------------------ */
/* Network                                                             */
/* ------------------------------------------------------------------ */
#define DEFAULT_HOST_IP         "10.0.2.2"   /* QEMU user-mode net: the host */
#define DEFAULT_TELEM_PORT      5005
#define DEFAULT_CMD_PORT        5006

/* ------------------------------------------------------------------ */
/* World / robot model (SI units)                                      */
/* ------------------------------------------------------------------ */
#define WORLD_W                 20.0
#define WORLD_H                 12.0

#define ROBOT_RADIUS            0.35
#define ROBOT_MASS              10.0         /* kg                       */
#define THRUSTER_FORCE          120.0        /* N per thruster (+X -X +Y -Y) */
#define ROBOT_DRAG              3.0          /* N per m/s (linear drag)   */
#define CRUISE_SPEED            1.8          /* m/s                      */
#define NAV_GAIN                4.0          /* 1/s velocity loop gain    */
#define WAYPOINT_TOL            0.45         /* m                        */
#define WAYPOINT_TIMEOUT        20.0         /* s, escape local minima   */

/* Potential field */
#define KOZ_INFLUENCE           2.2
#define KOZ_REP_GAIN            140.0
#define OBS_INFLUENCE           1.8
#define OBS_REP_GAIN            120.0
#define WALL_INFLUENCE          0.9
#define WALL_REP_GAIN           100.0

/* Reflex */
#define SAFETY_DIST             0.9          /* m clearance -> reflex    */
#define REFLEX_TTC              0.8          /* s time-to-collision      */
#define REFLEX_RANGE            3.5          /* only consider TTC inside this clearance */
#define KOZ_REFLEX_DIST         0.20         /* m to KOZ boundary        */
#define REFLEX_HOLD             0.15         /* s hysteresis             */
#define REFLEX_FORCE            (THRUSTER_FORCE * 1.4142)

#define IMU_NOISE               0.05         /* m/s^2 1-sigma            */
#define WALL_RESTITUTION        0.3

/* Sensors */
#define LIDAR_BEAMS             36
#define LIDAR_RANGE             6.0

/* Entities */
#define MAX_OBSTACLES           8
#define AMBIENT_OBSTACLES       3
#define NUM_KOZ                 3
#define NUM_WAYPOINTS           5

/* Spawned "sudden" obstacle */
#define SPAWN_DISTANCE          4.5
#define SPAWN_SPEED             3.6
#define SPAWN_RADIUS            0.45
#define SPAWN_TTL               5.0

/* ------------------------------------------------------------------ */
/* Tier 3 stress + lock-free buffers                                   */
/* ------------------------------------------------------------------ */
#define MAX_STRESS_WORKERS      32
#define STRESS_MAT_N            48
#define SAMPLE_RING_SIZE        4096         /* power of two */
#define CMD_QUEUE_SIZE          16           /* power of two (POSIX path) */

#endif /* RE_CONFIG_H */
