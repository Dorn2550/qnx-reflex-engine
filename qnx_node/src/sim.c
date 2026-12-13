/*
 * sim.c - Robot kinematics, sensing, potential-field navigation and the
 *         emergency reflex. Fixed-step, deterministic, no allocation.
 */
#include "sim.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Patrol route: every leg is deliberately blocked by a Keep-Out Zone. */
static const double WAYPOINTS[NUM_WAYPOINTS][2] = {
    {  2.5, 2.5 },
    { 17.5, 2.5 },
    { 17.5, 9.5 },
    { 10.0, 6.0 },
    {  2.5, 9.5 },
};

/* Dynamic KOZ: { cx, cy, radius, orbit radius, omega rad/s, phase } */
static const double KOZ_DEF[NUM_KOZ][6] = {
    {  7.5, 3.0, 1.2, 0.8,  0.35, 0.0 },
    { 13.5, 7.8, 1.4, 1.0, -0.25, 1.0 },
    {  5.5, 8.6, 1.1, 0.6,  0.50, 2.0 },
};

/* Ambient obstacles: { x, y, vx, vy, r } */
static const double AMBIENT_DEF[AMBIENT_OBSTACLES][5] = {
    { 10.0, 9.5,  1.0,  0.4, 0.40 },
    {  4.0, 5.5, -0.6,  0.9, 0.40 },
    { 15.0, 4.5,  0.8, -0.7, 0.40 },
};

static inline double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline double sqr(double v) { return v * v; }

static uint32_t xorshift32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

static double rand_uniform(uint32_t *s)
{
    return (double)(xorshift32(s) >> 8) * (1.0 / 16777216.0);
}

/* ~N(0,1) via Irwin-Hall (n=4): bounded, branch-free, deterministic. */
static double rand_noise(uint32_t *s)
{
    double a = rand_uniform(s) + rand_uniform(s) + rand_uniform(s) + rand_uniform(s);
    return (a - 2.0) * 1.7320508075688772;
}

static void koz_update(koz_t *k, double t)
{
    double a = k->phase + k->omega * t;
    double c = cos(a), sn = sin(a);
    k->x  = k->cx + k->orbit * c;
    k->y  = k->cy + k->orbit * sn;
    k->vx = -k->orbit * k->omega * sn;
    k->vy =  k->orbit * k->omega * c;
}

void sim_reset(sim_t *s)
{
    int i;
    memset(s, 0, sizeof *s);
    s->rng = 0x9E3779B9u;

    for (i = 0; i < LIDAR_BEAMS; i++) {
        double a = 2.0 * M_PI * (double)i / (double)LIDAR_BEAMS;
        s->beam_c[i] = cos(a);
        s->beam_s[i] = sin(a);
        s->lidar[i]  = LIDAR_RANGE;
    }

    s->robot.x  = 2.5;
    s->robot.y  = 6.0;
    s->robot.wp = 0;
    s->robot.gx = WAYPOINTS[0][0];
    s->robot.gy = WAYPOINTS[0][1];
    s->robot.mode = MODE_NAV;

    for (i = 0; i < NUM_KOZ; i++) {
        koz_t *k = &s->koz[i];
        k->cx = KOZ_DEF[i][0];
        k->cy = KOZ_DEF[i][1];
        k->r  = KOZ_DEF[i][2];
        k->orbit = KOZ_DEF[i][3];
        k->omega = KOZ_DEF[i][4];
        k->phase = KOZ_DEF[i][5];
        koz_update(k, 0.0);
    }

    for (i = 0; i < AMBIENT_OBSTACLES; i++) {
        obstacle_t *o = &s->obs[i];
        o->x  = AMBIENT_DEF[i][0];
        o->y  = AMBIENT_DEF[i][1];
        o->vx = AMBIENT_DEF[i][2];
        o->vy = AMBIENT_DEF[i][3];
        o->r  = AMBIENT_DEF[i][4];
        o->active = 1;
        o->kind = OBS_AMBIENT;
    }
    s->min_clearance = LIDAR_RANGE;
}

void sim_update_world(sim_t *s, double dt)
{
    int i;
    s->t += dt;
    s->steps++;

    for (i = 0; i < NUM_KOZ; i++) {
        koz_update(&s->koz[i], s->t);
    }

    for (i = 0; i < MAX_OBSTACLES; i++) {
        obstacle_t *o = &s->obs[i];
        if (!o->active) continue;
        o->x += o->vx * dt;
        o->y += o->vy * dt;

        if (o->kind == OBS_AMBIENT) {
            if (o->x < o->r)           { o->x = o->r;           o->vx =  fabs(o->vx); }
            if (o->x > WORLD_W - o->r) { o->x = WORLD_W - o->r; o->vx = -fabs(o->vx); }
            if (o->y < o->r)           { o->y = o->r;           o->vy =  fabs(o->vy); }
            if (o->y > WORLD_H - o->r) { o->y = WORLD_H - o->r; o->vy = -fabs(o->vy); }
        } else {
            o->ttl -= dt;
            if (o->ttl <= 0.0 ||
                o->x < -1.0 || o->x > WORLD_W + 1.0 ||
                o->y < -1.0 || o->y > WORLD_H + 1.0) {
                o->active = 0;
                o->touching = 0;
            }
        }
    }
}

/* Distance along a unit ray to a circle, INFINITY if missed, 0 if inside. */
static double ray_circle(double ox, double oy, double dx, double dy,
                         double cx, double cy, double r)
{
    double fx = ox - cx, fy = oy - cy;
    double b = fx * dx + fy * dy;
    double c = fx * fx + fy * fy - r * r;
    double disc, t;
    if (c <= 0.0) return 0.0;
    disc = b * b - c;
    if (disc < 0.0) return INFINITY;
    t = -b - sqrt(disc);
    return t >= 0.0 ? t : INFINITY;
}

static double ray_walls(double ox, double oy, double dx, double dy)
{
    double t = INFINITY;
    if (dx >  1e-12) t = fmin(t, (WORLD_W - ox) / dx);
    if (dx < -1e-12) t = fmin(t, -ox / dx);
    if (dy >  1e-12) t = fmin(t, (WORLD_H - oy) / dy);
    if (dy < -1e-12) t = fmin(t, -oy / dy);
    return t;
}

void sim_sense(sim_t *s)
{
    const robot_t *r = &s->robot;
    double mc;
    int i, j;

    /* 36-beam LiDAR */
    for (i = 0; i < LIDAR_BEAMS; i++) {
        double dx = s->beam_c[i], dy = s->beam_s[i];
        double best = fmin(LIDAR_RANGE, ray_walls(r->x, r->y, dx, dy));
        for (j = 0; j < NUM_KOZ; j++) {
            const koz_t *k = &s->koz[j];
            best = fmin(best, ray_circle(r->x, r->y, dx, dy, k->x, k->y, k->r));
        }
        for (j = 0; j < MAX_OBSTACLES; j++) {
            const obstacle_t *o = &s->obs[j];
            if (!o->active) continue;
            best = fmin(best, ray_circle(r->x, r->y, dx, dy, o->x, o->y, o->r));
        }
        s->lidar[i] = best;
    }

    /* Proximity: minimum clearance to anything */
    mc = fmin(fmin(r->x, WORLD_W - r->x), fmin(r->y, WORLD_H - r->y)) - ROBOT_RADIUS;
    for (j = 0; j < NUM_KOZ; j++) {
        const koz_t *k = &s->koz[j];
        mc = fmin(mc, hypot(r->x - k->x, r->y - k->y) - k->r - ROBOT_RADIUS);
    }
    for (j = 0; j < MAX_OBSTACLES; j++) {
        const obstacle_t *o = &s->obs[j];
        if (!o->active) continue;
        mc = fmin(mc, hypot(r->x - o->x, r->y - o->y) - o->r - ROBOT_RADIUS);
    }
    s->min_clearance = mc;
}

static int lidar_index(double dx, double dy)
{
    double a = atan2(dy, dx);
    long idx;
    if (a < 0.0) a += 2.0 * M_PI;
    idx = lround(a / (2.0 * M_PI / (double)LIDAR_BEAMS));
    return (int)(idx % LIDAR_BEAMS);
}

int sim_control(sim_t *s, double dt)
{
    robot_t *r = &s->robot;
    const robot_mode_t prev = r->mode;
    double gx, gy, ex, ey, ed, vs, vdx, vdy, fx, fy;
    double esx = 0.0, esy = 0.0;
    int avoiding = 0, critical = 0, i;

    /* ---- 1. Waypoint tracking (velocity loop with drag feed-forward) ---- */
    r->wp_time += dt;
    gx = WAYPOINTS[r->wp][0];
    gy = WAYPOINTS[r->wp][1];
    ex = gx - r->x;
    ey = gy - r->y;
    ed = hypot(ex, ey);
    if (ed < WAYPOINT_TOL || r->wp_time > WAYPOINT_TIMEOUT) {
        r->wp = (r->wp + 1) % NUM_WAYPOINTS;
        r->wp_time = 0.0;
        gx = WAYPOINTS[r->wp][0];
        gy = WAYPOINTS[r->wp][1];
        ex = gx - r->x;
        ey = gy - r->y;
        ed = hypot(ex, ey);
    }
    r->gx = gx;
    r->gy = gy;

    vs  = fmin(CRUISE_SPEED, 1.2 * ed);
    vdx = ed > 1e-6 ? ex / ed * vs : 0.0;
    vdy = ed > 1e-6 ? ey / ed * vs : 0.0;
    fx  = ROBOT_MASS * NAV_GAIN * (vdx - r->vx) + ROBOT_DRAG * r->vx;
    fy  = ROBOT_MASS * NAV_GAIN * (vdy - r->vy) + ROBOT_DRAG * r->vy;

    /* ---- 2. Potential field (repulsive + tangential steering) ---------- */
    for (i = 0; i < NUM_KOZ; i++) {
        const koz_t *k = &s->koz[i];
        double dx = r->x - k->x, dy = r->y - k->y, d = hypot(dx, dy);
        double clr, ux, uy, mag, tx, ty;
        if (d < 1e-6) continue;
        clr = d - k->r - ROBOT_RADIUS;
        if (clr >= KOZ_INFLUENCE) continue;
        ux = dx / d; uy = dy / d;
        mag = KOZ_REP_GAIN * sqr(1.0 - fmax(clr, 0.0) / KOZ_INFLUENCE);
        tx = -uy; ty = ux;
        if (tx * ex + ty * ey < 0.0) { tx = -tx; ty = -ty; }
        fx += mag * ux + 0.8 * mag * tx;
        fy += mag * uy + 0.8 * mag * ty;
        avoiding = 1;
    }
    for (i = 0; i < MAX_OBSTACLES; i++) {
        const obstacle_t *o = &s->obs[i];
        double dx, dy, d, clr, ux, uy, mag, tx, ty;
        if (!o->active) continue;
        dx = r->x - o->x; dy = r->y - o->y; d = hypot(dx, dy);
        if (d < 1e-6) continue;
        clr = d - o->r - ROBOT_RADIUS;
        if (clr >= OBS_INFLUENCE) continue;
        ux = dx / d; uy = dy / d;
        mag = OBS_REP_GAIN * sqr(1.0 - fmax(clr, 0.0) / OBS_INFLUENCE);
        tx = -uy; ty = ux;
        if (tx * ex + ty * ey < 0.0) { tx = -tx; ty = -ty; }
        fx += mag * ux + 0.5 * mag * tx;
        fy += mag * uy + 0.5 * mag * ty;
        avoiding = 1;
    }
    {
        double c;
        c = r->x - ROBOT_RADIUS;           if (c < WALL_INFLUENCE) fx += WALL_REP_GAIN * sqr(1.0 - fmax(c, 0.0) / WALL_INFLUENCE);
        c = WORLD_W - r->x - ROBOT_RADIUS; if (c < WALL_INFLUENCE) fx -= WALL_REP_GAIN * sqr(1.0 - fmax(c, 0.0) / WALL_INFLUENCE);
        c = r->y - ROBOT_RADIUS;           if (c < WALL_INFLUENCE) fy += WALL_REP_GAIN * sqr(1.0 - fmax(c, 0.0) / WALL_INFLUENCE);
        c = WORLD_H - r->y - ROBOT_RADIUS; if (c < WALL_INFLUENCE) fy -= WALL_REP_GAIN * sqr(1.0 - fmax(c, 0.0) / WALL_INFLUENCE);
    }

    /* ---- 3. Reflex: TTC / safety-distance breach => full evasive thrust -- */
    for (i = 0; i < MAX_OBSTACLES; i++) {
        const obstacle_t *o = &s->obs[i];
        double dx, dy, d, ux, uy, clr, rvx, rvy, closing, ttc;
        if (!o->active) continue;
        dx = r->x - o->x; dy = r->y - o->y; d = hypot(dx, dy);
        if (d < 1e-6) { dx = 1.0; dy = 0.0; d = 1.0; }
        ux = dx / d; uy = dy / d;                 /* obstacle -> robot      */
        clr = d - o->r - ROBOT_RADIUS;
        rvx = o->vx - r->vx; rvy = o->vy - r->vy; /* obstacle rel. velocity */
        closing = rvx * ux + rvy * uy;            /* >0 : approaching       */
        ttc = closing > 0.05 ? fmax(clr, 0.0) / closing : INFINITY;

        if (clr < SAFETY_DIST || (ttc < REFLEX_TTC && clr < REFLEX_RANGE)) {
            double w = 1.0 / fmax(fmin(clr, ttc), 0.05);
            double qx = ux, qy = uy;
            double rv = hypot(rvx, rvy);
            if (closing > 0.3 && rv > 1e-6) {
                /* Side-step perpendicular to the approach line; on a head-on
                 * course use the LiDAR to pick the side with more free space. */
                double ax = rvx / rv, ay = rvy / rv;
                double px = -ay, py = ax;
                double side = px * ux + py * uy;
                double n;
                if (fabs(side) < 0.25) {
                    if (s->lidar[lidar_index(-px, -py)] > s->lidar[lidar_index(px, py)]) {
                        px = -px; py = -py;
                    }
                } else if (side < 0.0) {
                    px = -px; py = -py;
                }
                qx = px + 0.6 * ux;
                qy = py + 0.6 * uy;
                n = hypot(qx, qy);
                qx /= n; qy /= n;
            }
            esx += w * qx;
            esy += w * qy;
            critical = 1;
        }
    }
    for (i = 0; i < NUM_KOZ; i++) {
        const koz_t *k = &s->koz[i];
        double dx = r->x - k->x, dy = r->y - k->y, d = hypot(dx, dy);
        double clr;
        if (d < 1e-6) continue;
        clr = d - k->r - ROBOT_RADIUS;
        if (clr < KOZ_REFLEX_DIST) {
            double w = 1.0 / fmax(clr, 0.05);
            esx += w * dx / d;
            esy += w * dy / d;
            critical = 1;
        }
    }

    if (critical) {
        r->reflex_hold = REFLEX_HOLD;
    } else if (r->reflex_hold > 0.0) {
        r->reflex_hold -= dt;
    }

    if (critical) {
        double n = hypot(esx, esy);
        if (n > 1e-9) {
            fx = esx / n * REFLEX_FORCE;
            fy = esy / n * REFLEX_FORCE;
        } else {
            fx = -r->vx * ROBOT_MASS * 10.0;   /* pure emergency brake */
            fy = -r->vy * ROBOT_MASS * 10.0;
        }
        r->mode = MODE_REFLEX;
    } else if (r->reflex_hold > 0.0 && prev == MODE_REFLEX) {
        r->mode = MODE_REFLEX;                 /* hold last evasive command */
        fx = r->fx;
        fy = r->fy;
    } else {
        r->mode = avoiding ? MODE_AVOID : MODE_NAV;
    }

    /* ---- 4. Thruster allocation with per-axis saturation ---------------- */
    r->thr[0] = fx > 0.0 ? clampd( fx / THRUSTER_FORCE, 0.0, 1.0) : 0.0;
    r->thr[1] = fx < 0.0 ? clampd(-fx / THRUSTER_FORCE, 0.0, 1.0) : 0.0;
    r->thr[2] = fy > 0.0 ? clampd( fy / THRUSTER_FORCE, 0.0, 1.0) : 0.0;
    r->thr[3] = fy < 0.0 ? clampd(-fy / THRUSTER_FORCE, 0.0, 1.0) : 0.0;
    r->fx = (r->thr[0] - r->thr[1]) * THRUSTER_FORCE;
    r->fy = (r->thr[2] - r->thr[3]) * THRUSTER_FORCE;

    if (r->mode == MODE_REFLEX && prev != MODE_REFLEX) {
        s->reflex_events++;
        return 1;
    }
    return 0;
}

void sim_integrate(sim_t *s, double dt)
{
    robot_t *r = &s->robot;
    double ax = (r->fx - ROBOT_DRAG * r->vx) / ROBOT_MASS;
    double ay = (r->fy - ROBOT_DRAG * r->vy) / ROBOT_MASS;
    int i;

    /* semi-implicit Euler */
    r->vx += ax * dt;
    r->vy += ay * dt;
    r->x  += r->vx * dt;
    r->y  += r->vy * dt;

    r->imu_ax = ax + IMU_NOISE * rand_noise(&s->rng);
    r->imu_ay = ay + IMU_NOISE * rand_noise(&s->rng);

    if (r->x < ROBOT_RADIUS)           { r->x = ROBOT_RADIUS;           if (r->vx < 0) r->vx = -WALL_RESTITUTION * r->vx; }
    if (r->x > WORLD_W - ROBOT_RADIUS) { r->x = WORLD_W - ROBOT_RADIUS; if (r->vx > 0) r->vx = -WALL_RESTITUTION * r->vx; }
    if (r->y < ROBOT_RADIUS)           { r->y = ROBOT_RADIUS;           if (r->vy < 0) r->vy = -WALL_RESTITUTION * r->vy; }
    if (r->y > WORLD_H - ROBOT_RADIUS) { r->y = WORLD_H - ROBOT_RADIUS; if (r->vy > 0) r->vy = -WALL_RESTITUTION * r->vy; }

    /* Contacts with obstacles (counted honestly as collisions) */
    for (i = 0; i < MAX_OBSTACLES; i++) {
        obstacle_t *o = &s->obs[i];
        double dx, dy, d, clr, ux, uy, vn;
        if (!o->active) continue;
        dx = r->x - o->x; dy = r->y - o->y; d = hypot(dx, dy);
        if (d < 1e-6) { dx = 1.0; dy = 0.0; d = 1.0; }
        clr = d - o->r - ROBOT_RADIUS;
        if (clr < 0.0) {
            if (!o->touching) {
                s->collisions++;
                o->touching = 1;
            }
            ux = dx / d; uy = dy / d;
            r->x -= ux * clr;
            r->y -= uy * clr;
            vn = (r->vx - o->vx) * ux + (r->vy - o->vy) * uy;
            if (vn < 0.0) {
                r->vx -= 1.5 * vn * ux;
                r->vy -= 1.5 * vn * uy;
            }
        } else if (clr > 0.05) {
            o->touching = 0;
        }
    }

    /* KOZ violations */
    for (i = 0; i < NUM_KOZ; i++) {
        koz_t *k = &s->koz[i];
        double clr = hypot(r->x - k->x, r->y - k->y) - k->r - ROBOT_RADIUS;
        if (clr < 0.0) {
            if (!k->violated) {
                s->koz_violations++;
                k->violated = 1;
            }
        } else if (clr > 0.05) {
            k->violated = 0;
        }
    }
}

int sim_spawn_obstacle(sim_t *s)
{
    robot_t *r = &s->robot;
    obstacle_t *o;
    double dx, dy, sp, sx, sy, ax, ay, n;
    int i, slot = -1;
    double min_ttl = INFINITY;

    for (i = AMBIENT_OBSTACLES; i < MAX_OBSTACLES; i++) {
        if (!s->obs[i].active) { slot = i; break; }
    }
    if (slot < 0) {                         /* recycle the oldest spawned */
        for (i = AMBIENT_OBSTACLES; i < MAX_OBSTACLES; i++) {
            if (s->obs[i].ttl < min_ttl) { min_ttl = s->obs[i].ttl; slot = i; }
        }
    }
    if (slot < 0) return -1;

    /* Place it directly in the robot's path, heading straight at it. */
    sp = hypot(r->vx, r->vy);
    if (sp > 0.2) {
        dx = r->vx / sp; dy = r->vy / sp;
    } else {
        dx = r->gx - r->x; dy = r->gy - r->y;
        n = hypot(dx, dy);
        if (n < 1e-6) { dx = 1.0; dy = 0.0; } else { dx /= n; dy /= n; }
    }

    sx = clampd(r->x + dx * SPAWN_DISTANCE, SPAWN_RADIUS + 0.1, WORLD_W - SPAWN_RADIUS - 0.1);
    sy = clampd(r->y + dy * SPAWN_DISTANCE, SPAWN_RADIUS + 0.1, WORLD_H - SPAWN_RADIUS - 0.1);
    ax = r->x - sx; ay = r->y - sy;
    n = hypot(ax, ay);
    if (n < 2.0) {                          /* robot hugging a wall: come from behind */
        sx = clampd(r->x - dx * SPAWN_DISTANCE, SPAWN_RADIUS + 0.1, WORLD_W - SPAWN_RADIUS - 0.1);
        sy = clampd(r->y - dy * SPAWN_DISTANCE, SPAWN_RADIUS + 0.1, WORLD_H - SPAWN_RADIUS - 0.1);
        ax = r->x - sx; ay = r->y - sy;
        n = hypot(ax, ay);
        if (n < 1e-6) { ax = 1.0; ay = 0.0; n = 1.0; }
    }

    o = &s->obs[slot];
    o->x = sx;
    o->y = sy;
    o->r = SPAWN_RADIUS;
    o->vx = ax / n * SPAWN_SPEED;
    o->vy = ay / n * SPAWN_SPEED;
    o->ttl = SPAWN_TTL;
    o->active = 1;
    o->kind = OBS_SPAWNED;
    o->touching = 0;
    s->spawned_total++;
    return slot;
}
