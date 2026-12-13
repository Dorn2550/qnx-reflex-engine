/*
 * Codelab step 2: synchronous message passing with MsgSend / MsgReceive /
 * MsgReply, timed with ClockCycles().
 *
 *   qcc -Vgcc_ntox86_64 -o msgsend step2_msgsend.c
 *   ./msgsend
 *
 * A server thread at SCHED_FIFO 60 owns a channel. The main thread drops to
 * SCHED_FIFO 20 and sends it 10 000 messages, timing each round trip.
 */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>

#define MSG_TYPE  0x5245u      /* private type, above the _IO_* range */
#define ROUNDS    10000

typedef struct { uint16_t type; uint16_t subtype; int32_t value; } req_t;
typedef struct { int32_t value; } rep_t;

static int g_chid;

static void *server(void *arg)
{
    req_t req;
    rep_t rep;
    struct sched_param sp;
    int policy;

    (void)arg;
    if (pthread_getschedparam(pthread_self(), &policy, &sp) == 0) {
        printf("server: policy %s prio %d\n",
               policy == SCHED_FIFO ? "SCHED_FIFO" : "other", sp.sched_priority);
    }
    for (;;) {
        long rcvid = MsgReceive(g_chid, &req, sizeof req, NULL);
        if (rcvid == -1) {
            if (errno == EINTR) continue;
            perror("MsgReceive");
            return NULL;
        }
        if (rcvid == 0) continue;           /* pulse: nothing to reply to */
        if (req.type != MSG_TYPE) {
            MsgError(rcvid, ENOSYS);
            continue;
        }
        rep.value = req.value * 2;          /* the "work" */
        MsgReply(rcvid, EOK, &rep, sizeof rep);
    }
}

int main(void)
{
    pthread_attr_t attr;
    struct sched_param sp;
    pthread_t th;
    double ns_per_cycle, sum = 0.0, min = 1e12, max = 0.0;
    int coid, rc, i;

    /* Fixed priority: the server keeps 60 instead of inheriting 20 from us. */
    g_chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (g_chid == -1) { perror("ChannelCreate"); return 1; }

    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = 60;
    pthread_attr_setschedparam(&attr, &sp);
    rc = pthread_create(&th, &attr, server, NULL);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        fprintf(stderr, "pthread_create: %s (run as root)\n", strerror(rc));
        return 1;
    }

    sp.sched_priority = 20;
    rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) fprintf(stderr, "client SCHED_FIFO 20: %s\n", strerror(rc));

    coid = ConnectAttach(0, 0, g_chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) { perror("ConnectAttach"); return 1; }

    ns_per_cycle = 1e9 / (double)SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    for (i = 0; i < ROUNDS; i++) {
        req_t req = { MSG_TYPE, 0, i };
        rep_t rep;
        uint64_t t0 = ClockCycles();
        if (MsgSend(coid, &req, sizeof req, &rep, sizeof rep) == -1) {
            perror("MsgSend");
            return 1;
        }
        double us = (double)(ClockCycles() - t0) * ns_per_cycle / 1000.0;
        if (rep.value != 2 * i) {
            fprintf(stderr, "bad reply %d for %d\n", rep.value, i);
            return 1;
        }
        sum += us;
        if (us < min) min = us;
        if (us > max) max = us;
    }

    printf("%d round trips  min %.2f us  avg %.2f us  max %.2f us\n",
           ROUNDS, min, sum / ROUNDS, max);
    return 0;
}
