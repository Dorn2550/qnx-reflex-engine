/*
 * sim.h - 2D omnidirectional thruster robot, Keep-Out Zones, moving
 *         obstacles, LiDAR/IMU sensing and the reflex controller.
 *
 * Everything here is deterministic, allocation-free and O(beams * objects)
 * so that it fits comfortably inside the 1 ms control budget.
 */
#ifndef RE_SIM_H
#define RE_SIM_H

#include <stdint.h>
#include "config.h"

typedef enum {
    MODE_NAV    = 0,   /* waypoint tracking                 */
    MODE_AVOID  = 1,   /* potential field active            */
    MODE_REFLEX = 2    /* emergency evasive / reverse thrust */
} robot_mode_t;

typedef enum {
    OBS_AMBIENT = 0,
    OBS_SPAWNED = 1
} obstacle_kind_t;

typedef struct {
    double x, y, vx, vy, r, ttl;
    int    active, kind, touching;
} obstacle_t;

typedef struct {
    double cx, cy, r, orbit, omega, phase;   /* orbit definition       */
    double x, y, vx, vy;                     /* current state          */
    int    violated;
} koz_t;

typedef struct {
    double x, y, vx, vy;
    double fx, fy;              /* applied thrust (after saturation) N */
    double thr[4];              /* duty 0..1 : +X, -X, +Y, -Y          */
    double imu_ax, imu_ay;      /* simulated accelerometer             */
    double gx, gy;              /* active waypoint                     */
    double wp_time;
    double reflex_hold;
    int    wp;
    robot_mode_t mode;
} robot_t;

typedef struct {
    double     t;
    uint64_t   steps;
    robot_t    robot;
    obstacle_t obs[MAX_OBSTACLES];
    koz_t      koz[NUM_KOZ];
    double     lidar[LIDAR_BEAMS];
    double     beam_c[LIDAR_BEAMS];
    double     beam_s[LIDAR_BEAMS];
    double     min_clearance;
    uint32_t   reflex_events;
    uint32_t   collisions;
    uint32_t   koz_violations;
    uint32_t   spawned_total;
    uint32_t   rng;
} sim_t;

void sim_reset(sim_t *s);
void sim_update_world(sim_t *s, double dt);     /* obstacles + KOZ motion  */
void sim_sense(sim_t *s);                       /* LiDAR + proximity       */
int  sim_control(sim_t *s, double dt);          /* returns 1 on reflex edge */
void sim_integrate(sim_t *s, double dt);        /* robot dynamics + contacts */
int  sim_spawn_obstacle(sim_t *s);              /* returns slot or -1      */

#endif /* RE_SIM_H */
