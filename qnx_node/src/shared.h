/*
 * shared.h - Wait-free primitives between Tier 1 (writer) and Tier 2 (reader).
 *
 *  1. Triple buffer (state snapshots)
 *     Writer always owns a private "back" slot, reader a private "front"
 *     slot; a single atomic exchange swaps them through the "middle" slot.
 *     Neither side ever waits, spins or takes a lock, and there is no data
 *     race on the payload (unlike a seqlock).
 *
 *  2. SPSC ring buffer (per-cycle timing samples)
 *     Tier 1 pushes one sample per 1 ms cycle; Tier 2 drains them at 25 Hz.
 *     If the ring is ever full the sample is dropped and counted - Tier 1
 *     never blocks.
 */
#ifndef RE_SHARED_H
#define RE_SHARED_H

#include <stdatomic.h>
#include <stdint.h>
#include "config.h"

/* ---------------- triple buffer index manager ---------------------- */
#define TB_DIRTY 0x4u
#define TB_MASK  0x3u

typedef struct {
    _Atomic uint32_t middle;   /* shared: slot index | TB_DIRTY        */
    uint32_t         back;     /* owned by the writer                  */
    uint32_t         front;    /* owned by the reader                  */
} tb_index_t;

static inline void tb_init(tb_index_t *t)
{
    t->back  = 0;
    t->front = 2;
    atomic_init(&t->middle, 1u);
}

static inline uint32_t tb_back(const tb_index_t *t)  { return t->back;  }
static inline uint32_t tb_front(const tb_index_t *t) { return t->front; }

/* Writer: call after filling slot tb_back(). */
static inline void tb_publish(tb_index_t *t)
{
    uint32_t old = atomic_exchange_explicit(&t->middle, t->back | TB_DIRTY,
                                            memory_order_acq_rel);
    t->back = old & TB_MASK;
}

/* Reader: returns 1 if a newer snapshot became the front slot. */
static inline int tb_acquire(tb_index_t *t)
{
    if (atomic_load_explicit(&t->middle, memory_order_relaxed) & TB_DIRTY) {
        uint32_t old = atomic_exchange_explicit(&t->middle, t->front,
                                                memory_order_acq_rel);
        t->front = old & TB_MASK;
        return 1;
    }
    return 0;
}

/* ---------------- SPSC sample ring --------------------------------- */
typedef struct {
    float exec_us;     /* release -> completion of the cycle */
    float jitter_us;   /* |actual period - nominal period|   */
} cycle_sample_t;

typedef struct {
    _Alignas(64) _Atomic uint32_t head;   /* written by producer (Tier 1) */
    _Alignas(64) _Atomic uint32_t tail;   /* written by consumer (Tier 2) */
    _Alignas(64) cycle_sample_t   buf[SAMPLE_RING_SIZE];
} sample_ring_t;

static inline void ring_init(sample_ring_t *r)
{
    atomic_init(&r->head, 0u);
    atomic_init(&r->tail, 0u);
}

static inline int ring_push(sample_ring_t *r, cycle_sample_t s)
{
    uint32_t h = atomic_load_explicit(&r->head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&r->tail, memory_order_acquire);
    if (h - t >= SAMPLE_RING_SIZE) return 0;
    r->buf[h & (SAMPLE_RING_SIZE - 1)] = s;
    atomic_store_explicit(&r->head, h + 1, memory_order_release);
    return 1;
}

static inline int ring_pop(sample_ring_t *r, cycle_sample_t *s)
{
    uint32_t t = atomic_load_explicit(&r->tail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(&r->head, memory_order_acquire);
    if (t == h) return 0;
    *s = r->buf[t & (SAMPLE_RING_SIZE - 1)];
    atomic_store_explicit(&r->tail, t + 1, memory_order_release);
    return 1;
}

#endif /* RE_SHARED_H */
