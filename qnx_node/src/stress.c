/*
 * stress.c - Tier 3 CPU stress generator.
 *
 * One worker per CPU, each running a 48x48 double-precision GEMM in a
 * tight loop while enabled. They run at low priority (SCHED_OTHER, prio 10
 * on QNX) so the 1 kHz control loop preempts them instantly.
 */
#include "stress.h"
#include "platform.h"

#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static volatile double g_stress_sink;   /* defeats dead-code elimination */

static void *stress_worker(void *p)
{
    stress_arg_t *a = p;
    stress_ctx_t *c = a->ctx;
    const int N = STRESS_MAT_N;
    const uint64_t flops_per_iter = 2ULL * (uint64_t)N * (uint64_t)N * (uint64_t)N;
    double *A, *B, *C;
    double sink = 0.0;
    unsigned it = 0;
    int i, j, k;

    A = malloc(3u * (size_t)N * (size_t)N * sizeof(double));
    if (!A) {
        fprintf(stderr, "[stress] worker %d: out of memory\n", a->id);
        return NULL;
    }
    B = A + N * N;
    C = B + N * N;
    for (i = 0; i < N * N; i++) {
        A[i] = (double)((i * 7 + a->id) % 13) / 6.5 - 1.0;
        B[i] = (double)((i * 5 + 3) % 11) / 5.5 - 1.0;
        C[i] = 0.0;
    }

    while (atomic_load_explicit(c->running, memory_order_relaxed)) {
        if (!atomic_load_explicit(&c->enabled, memory_order_relaxed)) {
            plat_sleep_ms(20);
            continue;
        }
        for (i = 0; i < N; i++) {
            for (j = 0; j < N; j++) {
                double acc = 0.0;
                for (k = 0; k < N; k++) {
                    acc += A[i * N + k] * B[k * N + j];
                }
                C[i * N + j] = acc;
            }
        }
        /* feed a result back so every iteration depends on the last one;
         * |C| <= N, scaled by 1e-3 keeps the data bounded */
        A[it % (unsigned)(N * N)] = C[(it * 31u) % (unsigned)(N * N)] * 1e-3;
        sink += C[it % (unsigned)(N * N)];
        it++;
        atomic_fetch_add_explicit(&c->counters[a->id].flops, flops_per_iter,
                                  memory_order_relaxed);
    }

    g_stress_sink = sink;
    free(A);
    return NULL;
}

int stress_start(stress_ctx_t *c, atomic_int *running, int nworkers)
{
    int i, ok_all = 1;

    if (nworkers < 1) nworkers = 1;
    if (nworkers > MAX_STRESS_WORKERS) nworkers = MAX_STRESS_WORKERS;

    atomic_init(&c->enabled, 0);
    c->running  = running;
    c->nworkers = 0;
    c->started  = 0;

    for (i = 0; i < nworkers; i++) {
        char name[16];
        int rt_ok = 0;
        atomic_init(&c->counters[i].flops, 0);
        c->args[i].ctx = c;
        c->args[i].id  = i;
        snprintf(name, sizeof name, "stress-%d", i);
        if (plat_thread_create(&c->threads[i], name, SCHED_OTHER, PRIO_STRESS,
                               stress_worker, &c->args[i], &rt_ok) != 0) {
            fprintf(stderr, "[stress] failed to create worker %d\n", i);
            break;
        }
        ok_all &= rt_ok;
        c->nworkers++;
    }
    c->policy_ok = ok_all;
    c->started = c->nworkers > 0;
    return c->started ? 0 : -1;
}

void stress_set(stress_ctx_t *c, int on)
{
    atomic_store(&c->enabled, on ? 1 : 0);
}

int stress_is_on(stress_ctx_t *c)
{
    return atomic_load(&c->enabled);
}

uint64_t stress_total_flops(stress_ctx_t *c)
{
    uint64_t sum = 0;
    int i;
    for (i = 0; i < c->nworkers; i++) {
        sum += atomic_load_explicit(&c->counters[i].flops, memory_order_relaxed);
    }
    return sum;
}

void stress_join(stress_ctx_t *c)
{
    int i;
    for (i = 0; i < c->nworkers; i++) {
        pthread_join(c->threads[i], NULL);
    }
    c->nworkers = 0;
}
