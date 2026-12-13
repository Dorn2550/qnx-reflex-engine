# Codelab: a 1 kHz hard real-time reflex loop on QNX 8.0

**Duration:** about 60 minutes · **Level:** intermediate C · **Target:** QNX 8.0 on QEMU x86_64, built with QNX SDP 8.0 `qcc`

## What you will build

A control loop that wakes every millisecond, reads simulated LiDAR, and fires an evasive thruster command when an obstacle comes too close. It keeps its deadline while every CPU core is saturated by lower priority work. A browser dashboard shows the timing live.

You build it in three stages:

1. A bare 1 kHz loop released by a kernel timer pulse, measuring its own jitter (`codelab/step1_pulse_tick.c`).
2. A second thread that talks to the loop through synchronous QNX messages (`codelab/step2_msgsend.c`).
3. The full reflex engine and dashboard in this repository, which combines both.

## What you will learn

- How a QNX timer delivers a **pulse** to a channel, and why that beats signals or `sleep` for periodic work
- How `MsgSend` / `MsgReceive` / `MsgReply` move a command into a real-time thread without a lock
- Why `_NTO_CHF_FIXED_PRIORITY` matters when a lower priority thread sends to a higher priority one
- How to time code with `ClockCycles()` and the system page
- How the system tick (`ClockPeriod`) shapes timer accuracy
- How to show the scheduler holding a deadline under full CPU load (`SCHED_FIFO`, `pidin`, `hogs`)

## What you need

- A free **QNX Everywhere** license and **QNX SDP 8.0**, installed through QNX Software Center
- A host PC running Linux or Windows, with QEMU and hardware virtualization (KVM on Linux, WHPX on Windows)
- Python 3.10 or newer on the host for the dashboard
- This repository: `git clone` it, or download the ZIP

---

## Step 1. Check the toolchain

Open a terminal and load the SDP environment. Adjust the path to where Software Center installed SDP 8.0.

```bash
# Linux
source ~/qnx800/qnxsdp-env.sh
```

```bat
:: Windows
C:\qnx800\qnxsdp-env.bat
```

Then confirm that `qcc` can target 64-bit x86:

```bash
qcc -V
```

The list must include `gcc_ntox86_64`. Every build in this codelab uses `-Vgcc_ntox86_64`.

## Step 2. Boot a QNX 8.0 virtual machine

SDP 8.0 ships `mkqnximage`, which builds and boots a QEMU image for you. On a Linux host:

```bash
mkdir ~/qnxvm && cd ~/qnxvm
mkqnximage --type=qemu --arch=x86_64 --run
```

Options and the default login accounts differ between SDP releases, so check `mkqnximage --help` for yours. Once it boots, log in as `root` and note the VM's IP address:

```sh
uname -a        # the release field should read 8.0.x
ifconfig        # e.g. 172.31.1.11 on the vm bridge
```

From the host you can now copy files with `scp` and open more shells with `ssh`.

If you start QEMU yourself instead (Windows hosts, for example), use the user-mode networking command in [README section 4, option A](README.md#4-qemu-networking). The VM is then reached with `ssh -p 2222 root@localhost`, and the host is `10.0.2.2` from inside the VM.

From here on, `<vm>` means your VM's address and `<host>` means the host as seen from the VM.

## Step 3. A loop released by a timer pulse

Open [codelab/step1_pulse_tick.c](codelab/step1_pulse_tick.c). It is about 100 lines and does five things.

**Raise its own priority.** `SCHED_FIFO` threads run until they block, and a higher priority thread always preempts a lower one.

```c
sp.sched_priority = PRIO;                      /* 60 */
rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
```

**Create a channel and connect to it.** A channel is where a QNX thread receives messages and pulses. The connection is what the timer will send to. `_NTO_SIDE_CHANNEL` keeps this connection id out of the range used for file descriptors.

```c
chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
```

**Ask the timer for a pulse, not a signal.** A pulse is a tiny non-blocking message that the kernel queues on the channel, tagged with the priority you give it. The thread wakes up inside its normal `MsgReceive` call: no signal handler and no polling.

```c
SIGEV_PULSE_INIT(&ev, coid, PRIO, TICK_CODE, 0);
timer_create(CLOCK_MONOTONIC, &ev, &timer);
timer_settime(timer, 0, &its, NULL);           /* 1 ms, repeating */
```

**Block in `MsgReceive`.** A return value of 0 means a pulse arrived. A positive value is a message from another thread, which this step does not expect, so it answers with `MsgError`.

```c
int rcvid = MsgReceive(chid, &pulse, sizeof pulse, NULL);
if (rcvid > 0) { MsgError(rcvid, ENOSYS); continue; }
if (pulse.code != TICK_CODE) continue;
```

**Time each wake-up with `ClockCycles()`.** It reads a free running cycle counter. The system page says how fast that counter runs.

```c
ns_per_cycle = 1e9 / (double)SYSPAGE_ENTRY(qtime)->cycles_per_sec;
...
now = ClockCycles();
interval_ns = (double)(now - prev) * ns_per_cycle;
```

Build it on the host, copy it in, and run it as root:

```bash
cd codelab
qcc -Vgcc_ntox86_64 -o pulse_tick step1_pulse_tick.c -lm
scp pulse_tick root@<vm>:/tmp/
```

```sh
# in the VM
/tmp/pulse_tick
/tmp/pulse_tick round
```

Each run prints the system tick, the timer period it used, then the average and maximum jitter over 5,000 cycles and how many intervals ran longer than 1.5 periods.

**Why two runs?** QNX timers expire on system tick boundaries. If the tick is not exactly 1,000,000 ns (on many x86 targets it is a little shorter), a 1 ms timer keeps drifting against it and every so often fires one tick late. The `round` run picks the closest whole number of ticks instead. Compare the two lines your VM prints. The full engine always uses the rounded period, in `rt_endpoint_open()`.

## Step 4. Send the loop a command

A real-time loop also needs input: an operator pressing a button, a planner sending a new goal. Shared variables need locks, and a lock held by a low priority thread can stall the loop. QNX message passing avoids that.

Open [codelab/step2_msgsend.c](codelab/step2_msgsend.c). A server thread at `SCHED_FIFO 60` owns a channel. The main thread runs at `SCHED_FIFO 20` and sends it 10,000 requests.

The client side is one call. `MsgSend` copies the request into the server, blocks the client until the server replies, and copies the reply back:

```c
uint64_t t0 = ClockCycles();
MsgSend(coid, &req, sizeof req, &rep, sizeof rep);
double us = (double)(ClockCycles() - t0) * ns_per_cycle / 1000.0;
```

The server receives, does its work, and replies:

```c
int rcvid = MsgReceive(g_chid, &req, sizeof req, NULL);
...
rep.value = req.value * 2;
MsgReply(rcvid, EOK, &rep, sizeof rep);
```

**Fixed priority.** By default a QNX server thread runs at the priority of whoever sent it the message. That is usually what you want, because it prevents priority inversion. A periodic control loop must keep its own priority, though, or a command from priority 20 would demote it below other work. `_NTO_CHF_FIXED_PRIORITY` on `ChannelCreate` turns that inheritance off. The server prints the policy and priority it runs at.

```bash
qcc -Vgcc_ntox86_64 -o msgsend step2_msgsend.c
scp msgsend root@<vm>:/tmp/
```

```sh
/tmp/msgsend
```

It prints the minimum, average and maximum round trip in microseconds. That figure is the full cost of a synchronous call into the real-time thread: two context switches and two copies.

## Step 5. How the reflex engine puts it together

The full engine in `qnx_node/` combines both steps. One channel receives **both** the timer pulse and command messages, in [qnx_node/src/platform.c](qnx_node/src/platform.c) `rt_endpoint_wait()`:

```c
int rcvid = MsgReceive(ep->chid, &rx, sizeof rx, NULL);
if (rcvid == 0) {                       /* pulse */
    if (rx.pulse.code == PULSE_CODE_TICK) return RT_WAKE_TICK;
    continue;
}
if (rx.msg.type != CTRL_MSG_TYPE) { MsgError(rcvid, ENOSYS); continue; }
ep->pending_rcvid = rcvid;
*cmd = rx.msg.cmd;
return RT_WAKE_COMMAND;
```

The control thread in [qnx_node/src/main.c](qnx_node/src/main.c) `control_thread()` applies a command and replies at once, or runs one control cycle on a tick:

```c
rt_wake_t w = rt_endpoint_wait(ep, &cmd);
if (w == RT_WAKE_COMMAND) {
    apply_command(&sim, &m, cmd);
    rt_endpoint_ack(ep, 0);             /* MsgReply unblocks the sender */
    continue;
}
wake = plat_cycles();                   /* ClockCycles() */
sim_update_world(&sim, dt);
sim_sense(&sim);                        /* 36 beam LiDAR, IMU */
reflex_edge = sim_control(&sim, dt);    /* potential field + emergency reflex */
actuated = plat_cycles();               /* thruster command latched */
```

Because commands are applied by the control thread itself, the simulation state has a single owner and needs no mutex. Data goes the other way through wait-free structures in [qnx_node/src/shared.h](qnx_node/src/shared.h): a triple buffer for the latest state and a single producer, single consumer ring for per-cycle timings. The loop never blocks on its readers.

Three priority tiers run in one process:

| Tier | Policy and priority | Job |
|---|---|---|
| 1 `rt-control` | `SCHED_FIFO` 60 | 1 kHz sense, decide, actuate; times itself |
| 2 `telemetry` | `SCHED_FIFO` 20 | 25 Hz JSON over UDP to the dashboard; forwards commands with `MsgSend` |
| 3 `stress-N` | `SCHED_OTHER` 10 | Floating point matrix multiply on every core, on demand |

The code also builds on Linux: everything QNX-specific sits behind `#ifdef __QNXNTO__` in `platform.c`, with a POSIX version underneath (`clock_nanosleep` and a lock-free queue). That lets you run the same code under both kernels and compare.

## Step 6. Build and run the full engine

Build on the host with the SDP environment loaded:

```bash
cd qnx_node
make qnx                          # qcc -Vgcc_ntox86_64 ... -lm -lsocket
scp build/qnx/reflex_engine root@<vm>:/tmp/
```

Start the dashboard bridge on the host. It relays UDP telemetry to the browser over a WebSocket:

```bash
pip install -r dashboard/requirements.txt
python dashboard/server.py
```

Open `http://127.0.0.1:8080`. Your host firewall must let Python receive UDP on port 5005.

Run the engine in the VM as root, pointing it at the host:

```sh
/tmp/reflex_engine -H <host>
```

The banner confirms the platform, the thread policies and the IPC mode. After that, one status line per second shows the loop rate, maximum jitter and execution time, missed deadlines, the last reflex latency and the last `MsgSend` round trip. The dashboard's NODE badge turns green, and the robot starts patrolling.

In a second VM shell, look at the threads:

```sh
pidin -p reflex_engine
```

The priority column shows `60f` for the control thread, `20f` for telemetry and `10o` for the stress workers (`f` is FIFO, `o` is other).

## Step 7. Put it under load

In the dashboard:

1. Press **O** to launch an obstacle at the robot. The red reflex aura fires and the thrusters swing. The VM console prints `SPAWN_OBSTACLE delivered via MsgSend/MsgReceive/MsgReply in … us`, and the event log shows the reflex latency, measured from the timer release to the thruster command.
2. Press **S** to start the stress workers. In the second VM shell, run `hogs -i 1` and watch the cores fill up.
3. Watch the execution time and jitter trace against the dashed 1 ms deadline line, and the missed deadline counter. Press **O** again while the load runs.
4. Use **Scale** to switch the chart to a log scale and see the remaining margin.
5. Press **S** again to stop the load, and **R** to reset.

Read the numbers your VM produces. Inside a virtual machine they include the host's scheduling too: give the VM two or more vCPUs, enable KVM or WHPX, and close heavy host programs. On real QNX hardware the jitter is lower again.

**Optional comparison.** Build the same source for Linux (`make host` in WSL or on a Linux box) and run it with stress on. The README explains how, and `qnx_node/run_wsl.sh` does it in one command under WSL. Compare its jitter trace and missed deadline counter with the QNX run.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `SCHED_FIFO 60 failed` / banner says `no RT privilege` | Run as root in the VM. |
| `qcc: unknown variant gcc_ntox86_64` | The SDP environment is not loaded in this shell, or the x86_64 target was not installed. |
| Dashboard stuck on *waiting for telemetry* | `-H` must be the host as the VM sees it (`10.0.2.2` with user-mode QEMU), and the host firewall must allow UDP 5005. |
| Buttons do nothing | With user-mode QEMU, add `hostfwd=udp::5006-:5006` so commands reach the VM. |
| Large jitter only in the VM | No hardware acceleration, or too few vCPUs. See the note in step 7. |

## Summary

You built a periodic real-time loop the QNX way: a kernel timer sends a pulse, the thread blocks in `MsgReceive`, and `ClockCycles` measures every release. You sent it commands with `MsgSend` without a lock, kept its priority with `_NTO_CHF_FIXED_PRIORITY`, and watched `SCHED_FIFO` scheduling protect it from a full CPU load.

Next ideas:

- Lower the system tick with `reflex_engine -t 100` (`ClockPeriod`) and see how jitter changes
- Move the stress workers to a separate process and use `pidin` to watch the scheduler across processes
- Run the binary on a QNX 8.0 board such as a Raspberry Pi 4 (`make qnx QNX_VARIANT=gcc_ntoaarch64le`)
