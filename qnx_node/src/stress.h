/*
 * stress.h - Tier 3: CPU saturation workers (dense FP matrix multiply).
 */
#ifndef RE_STRESS_H
#define RE_STRESS_H

#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include "config.h"

typedef struct stress_ctx stress_ctx_t;

typedef struct {
    stress_ctx_t *ctx;
    int           id;
} stress_arg_t;

typedef struct {
    _Alignas(64) _Atomic uint64_t flops;   /* one cache line per worker */
} stress_counter_t;

struct stress_ctx {
    atomic_int       enabled;
    atomic_int      *running;
    int              nworkers;
    int              started;
    int              policy_ok;
    pthread_t        threads[MAX_STRESS_WORKERS];
    stress_arg_t     args[MAX_STRESS_WORKERS];
    stress_counter_t counters[MAX_STRESS_WORKERS];
};

int      stress_start(stress_ctx_t *c, atomic_int *running, int nworkers);
void     stress_set(stress_ctx_t *c, int on);
int      stress_is_on(stress_ctx_t *c);
uint64_t stress_total_flops(stress_ctx_t *c);
void     stress_join(stress_ctx_t *c);

#endif /* RE_STRESS_H */
