# Deterministic Robot Collision & Thruster Reflex Engine

| | |
|---|---|
| **QNX version** | QNX SDP 8.0 (QNX Neutrino RTOS 8.0, QNX Everywhere license) |
| **Target** | QNX 8.0 on QEMU, x86_64 (`gcc_ntox86_64`) |
| **Toolchain** | `qcc` from QNX SDP 8.0, driven by `qnx_node/Makefile` (`make qnx`) |
| **Category** | Robotics & Medical |
| **License** | MIT, see [LICENSE](LICENSE) |
| **Codelab** | [CODELAB.md](CODELAB.md): build a 1 kHz pulse-driven loop and QNX message passing step by step, then run this engine |

**QNX Global Hackathon entry.** A simulated 2D omnidirectional thruster robot patrols an arena full of moving Keep-Out Zones (KOZ) and obstacles. A 1 kHz hard real-time reflex loop on **QNX Neutrino** senses, decides, and fires its thrusters every millisecond. A live dashboard shows the loop holding its deadline while every core runs a 100 % floating-point stress load.

```
 ┌──────────────────── QNX Neutrino (x86_64 QEMU VM) ────────────────────┐
 │                                                                       │
 │  Tier 1  rt-control   SCHED_FIFO 60   1 kHz                           │
 │    timer_create(CLOCK_MONOTONIC, SIGEV_PULSE) ─► MsgReceive()         │
 │    sense (36-beam LiDAR, IMU) ─► potential field ─► REFLEX ─► thrust  │
 │    ClockCycles() jitter / exec time / missed-deadline accounting      │
 │        │ triple buffer (wait-free)      ▲ MsgSend/MsgReply            │
 │        │ SPSC ring  (wait-free)         │ (_NTO_CHF_FIXED_PRIORITY)   │
 │        ▼                                │                             │
 │  Tier 2  telemetry    SCHED_FIFO 20   25 Hz                           │
 │    JSON ──UDP──► HOST:5005        ◄──UDP── :5006 commands             │
 │                                                                       │
 │  Tier 3  stress-0..N  SCHED_OTHER 10  48×48 DGEMM on every core       │
 └───────────────────────────────────────────────────────────────────────┘
                     │ UDP 5005                ▲ UDP 5006
 ┌───────────────────▼─────────── Host ────────┴──────────────────────────┐
 │ dashboard/server.py  (UDP ⇄ WebSocket :8765, HTTP :8080)               │
 │ dashboard/index.html (60 FPS canvas radar + Chart.js latency trace)    │
 └────────────────────────────────────────────────────────────────────────┘
```

---

## 1. Directory tree

```
qnx-reflex-engine/
├── README.md
├── LICENSE                      # MIT
├── SUBMISSION.md                # "Evidence of QNX use" text for the submission form
├── CODELAB.md                   # step-by-step tutorial
├── codelab/
│   ├── step1_pulse_tick.c       # 1 kHz timer pulse loop + jitter measurement
│   └── step2_msgsend.c          # MsgSend/MsgReceive/MsgReply round-trip timing
├── qnx_node/
│   ├── Makefile                 # make qnx (qcc)  |  make host (gcc)
│   ├── run_wsl.sh               # WSL helper: build + run against the Windows host
│   └── src/
│       ├── config.h             # periods, priorities, ports, physics constants
│       ├── platform.h / .c      # QNX native layer + POSIX fallback (#ifdef __QNXNTO__)
│       ├── shared.h             # wait-free triple buffer + SPSC ring
│       ├── app.h                # process-wide context shared by the tiers
│       ├── sim.h / .c           # kinematics, KOZ, obstacles, LiDAR/IMU, reflex
│       ├── stress.h / .c        # Tier 3 FP matrix-multiply workers
│       ├── telemetry.h / .c     # Tier 2 UDP JSON telemetry + command server
│       └── main.c               # Tier 1 control loop, startup, shutdown
└── dashboard/
    ├── requirements.txt
    ├── server.py                # UDP ⇄ WebSocket bridge + static HTTP server
    └── index.html               # single-file dark-mode dashboard
```

## 2. What each piece shows

All QNX-specific code sits in the `#ifdef __QNXNTO__` block of [qnx_node/src/platform.c](qnx_node/src/platform.c). The same source also builds on Linux through a POSIX fallback, so the comparison runs the same code.

| QNX API | File and function | Why it matters |
|---|---|---|
| `ChannelCreate(_NTO_CHF_FIXED_PRIORITY)`, `ConnectAttach(…, _NTO_SIDE_CHANNEL, …)` | `platform.c` `rt_endpoint_open()` | Tier 1 owns a channel. Fixed priority means a message from Tier 2 does **not** drop Tier 1 to the sender's priority 20. |
| `SIGEV_PULSE_INIT` + `timer_create(CLOCK_MONOTONIC)` + `timer_settime` | `platform.c` `rt_endpoint_open()` | The kernel releases the control thread with a pulse every 1 ms. No signal handlers and no polling. |
| `MsgReceive()` | `platform.c` `rt_endpoint_wait()`, called from `main.c` `control_thread()` | One blocking call receives both the timer pulse and command messages. |
| `MsgSend()` | `platform.c` `rt_command_send()`, called from `telemetry.c` `handle_command()` | Dashboard commands (spawn obstacle, reset) reach Tier 1 as synchronous microkernel messages. The round trip is timed with `ClockCycles()` and shown on the dashboard and console. |
| `MsgReply()` / `MsgError()` | `platform.c` `rt_endpoint_ack()` / `rt_endpoint_wait()`, called from `main.c` `control_thread()` | Tier 1 applies the command to its own state, then replies. The sender stays blocked until then, so there is no shared lock. Unknown messages get `MsgError(ENOSYS)`. |
| `SCHED_FIFO` 60 / 20, `SCHED_OTHER` 10 workers via `pthread_attr_setschedpolicy` + `PTHREAD_EXPLICIT_SCHED` | `platform.c` `plat_thread_create()`, used by `main.c` and `stress.c` `stress_start()` | Priority preemption: the stress threads cannot delay the reflex. `pidin` shows `60f`, `20f`, `10o`. |
| `ClockCycles()` + `SYSPAGE_ENTRY(qtime)->cycles_per_sec` | `platform.c` `plat_cycles()`, `plat_init()`, `plat_cycles_to_ns()` | Every cycle's jitter and execution time are measured with cycle counter resolution. |
| `ClockPeriod()` | `platform.c` `plat_set_tick_us()`, `plat_get_tick_ns()`; `-t <us>` option | Optional finer system tick. The timer period is rounded to a whole number of ticks, so it never drifts against the tick. |
| `_syspage_ptr->num_cpu` | `platform.c` `plat_num_cpus()` | One stress worker per core by default. |
| `mlockall()` | `platform.c` `plat_lock_memory()`, called from `main.c` `main()` | No page faults inside the loop. |
| Wait-free triple buffer + SPSC ring | `shared.h` | Tier 1 never blocks, spins, or takes a lock to publish state. |

**Metrics definitions** (computed in Tier 1, for every cycle):

- `jitter = |actual wake-up interval − timer period|`
- `exec = wake-up → end of the cycle`. A cycle covers sensing, control, actuation, integration and publishing.
- **missed deadline**: one is counted for each whole release that never ran, plus one when `lateness + exec > period`. The first 200 cycles (cache warm-up) are left out.
- **reflex latency**: the time from the timer release to the cycle where the evasive thruster command is latched, measured on the cycle where the threat is detected.

---

## 3. Build

### 3a. QNX 8.0 (QNX SDP 8.0, x86_64)

You need QNX SDP 8.0 installed through QNX Software Center (the free QNX Everywhere license covers it). Every command below runs in a shell where the SDP environment script has been sourced, so `qcc` is on the `PATH`. Check with `qcc -V`: the list should include `gcc_ntox86_64`.

```bash
# Linux host
source ~/qnx800/qnxsdp-env.sh            # adjust to your SDP install path
cd qnx_node
make qnx                                  # -> build/qnx/reflex_engine
```

```bat
:: Windows host (QNX SDP command prompt)
call C:\qnx800\qnxsdp-env.bat
cd qnx_node
mkdir build\qnx
qcc -Vgcc_ntox86_64 -std=gnu11 -O2 -Wall -Wextra -o build\qnx\reflex_engine src\main.c src\platform.c src\sim.c src\stress.c src\telemetry.c -lm -lsocket
```

The same single command works anywhere `qcc` is on the `PATH`:

```bash
qcc -Vgcc_ntox86_64 -std=gnu11 -O2 -Wall -Wextra -o reflex_engine src/*.c -lm -lsocket
```

For an ARM board such as a Raspberry Pi 4 running QNX, use `make qnx QNX_VARIANT=gcc_ntoaarch64le`.

### 3b. Linux / WSL sanity build (POSIX fallback)

```bash
sudo apt install build-essential          # if needed
cd qnx_node
make host                                 # -> build/host/reflex_engine
sudo ./build/host/reflex_engine -H 127.0.0.1   # sudo: SCHED_FIFO needs CAP_SYS_NICE
```

On WSL with `server.py` running on Windows, the helper script finds the Windows host IP for you. From the project folder in PowerShell:

```powershell
wsl -u root sh qnx_node/run_wsl.sh
```

Without root it still runs, but the banner and the dashboard will say **NON-RT**.

---

## 4. QEMU networking

The node sends telemetry to `HOST_IP:5005` and listens for commands on UDP `:5006`. There are two common setups.

### Option A: QEMU user-mode networking (simplest, works on Windows/macOS/Linux)

Inside the guest the host is always **10.0.2.2**, which is the program's default `-H`. Forward SSH (for `scp`) and the UDP command port into the guest:

```bash
qemu-system-x86_64 \
  -machine q35 -accel kvm -cpu host -smp 2 -m 1G \
  -drive file=qnx-x86_64.img,format=raw,if=virtio \
  -netdev user,id=n0,hostfwd=tcp::2222-:22,hostfwd=udp::5006-:5006 \
  -device virtio-net-pci,netdev=n0 \
  -nographic
```

- On Windows use `-accel whpx` (or `-accel tcg`). On macOS use `-accel hvf`.
- Pick the NIC model (`virtio-net-pci`, `e1000`, …) that your QNX image has a driver for.
- Telemetry (guest → `10.0.2.2:5005`) needs no forwarding. Your firewall must allow inbound UDP 5005 to Python.
- `server.py` sees the telemetry arrive from `127.0.0.1`. It then sends commands to `127.0.0.1:5006`, and `hostfwd` passes them into the guest. No configuration is needed.

### Option B: TAP / bridged networking (e.g. images built with `mkqnximage`)

If you built the image with QNX's `mkqnximage --type=qemu ... --run`, the VM usually gets its own IP on a host bridge.

```sh
# in the QNX VM
ifconfig                  # note the VM IP, e.g. 172.31.1.11
```

Run the node with `-H <host IP on that bridge>`, for example `-H 172.31.1.1`. `server.py` learns the VM's IP from the first telemetry packet. You can also give it explicitly with `--qnx-ip`.

**Tip:** give the VM 2 or more vCPUs and hardware acceleration (KVM/WHPX/HVF). Jitter measured inside any VM also includes the host hypervisor's scheduling. Under pure TCG emulation the numbers are much noisier. For the strongest result, run the same binary on real QNX hardware.

---

## 5. Deploy and run

```bash
# 1. copy to the VM (user-mode net: port 2222; bridged: port 22 at the VM IP)
scp -P 2222 qnx_node/build/qnx/reflex_engine root@localhost:/tmp/

# 2. host: start the bridge + dashboard
cd dashboard
pip install -r requirements.txt
python server.py                     # add --qnx-ip <vm-ip> if you prefer
#   open http://127.0.0.1:8080/

# 3. VM: run as root (priorities > 63 / mlockall / ClockPeriod need privileges)
ssh -p 2222 root@localhost
chmod +x /tmp/reflex_engine
/tmp/reflex_engine -H 10.0.2.2                 # user-mode networking
/tmp/reflex_engine -H 172.31.1.1 -t 100        # bridged, 100 µs system tick
```

Command-line options:

| flag | meaning | default |
|---|---|---|
| `-H ip` | dashboard host | `10.0.2.2` |
| `-p port` | telemetry UDP port | `5005` |
| `-c port` | command UDP port | `5006` |
| `-w n` | stress workers | number of CPUs |
| `-t us` | QNX `ClockPeriod` tick in µs | unchanged |
| `-S` | start with stress enabled | off |

Watching the threads from a second QNX shell:

```sh
pidin -p reflex_engine          # thread priorities: 60f, 20f, 10o, …
hogs -i 1                       # CPU saturation while stress is ON
```

While running, the node prints one status line per second on the QNX console, for example:

```
[t=  12.0s]  1000.0 Hz  jit_max    4.10 us  exec_max    9.80 us  missed 0/11800  reflex 3 (4.3 us)  ipc 6.2 us  stress ON
```

(The numbers above only illustrate the format. Use the ones your VM prints.)

Ctrl-C prints a final summary (`cycles`, `missed`, `max_jitter`, `max_exec`, `reflex`, `collisions`).

You can also send commands without the dashboard:

```bash
echo -n SPAWN_OBSTACLE | nc -u -w0 127.0.0.1 5006
echo -n TOGGLE_STRESS  | nc -u -w0 127.0.0.1 5006
echo -n RESET_SIM      | nc -u -w0 127.0.0.1 5006
```

---

## 6. Dashboard

- **Left: physics radar** (60 FPS, dead-reckoned between 25 Hz packets). It shows the robot with live thruster flames, the velocity vector, the 36-beam LiDAR hull, the safety ring, orbiting red KOZs, amber ambient obstacles, magenta "sudden" obstacles, the active waypoint, and a pulsing red **REFLEX** aura.
- **Right: determinism metrics.**
  - KPI cards: loop frequency, max jitter, average loop time over 1 s, missed deadlines, and CPU stress state with GFLOP/s.
  - Secondary stats: robot mode, reflex count and latency, collisions / KOZ violations, minimum clearance, MsgSend round-trip.
  - A rolling 15 s chart of loop exec time and jitter (the maximum in each 40 ms window) against the dashed 1000 µs deadline. Stress periods are shaded red. **Scale** switches between *deadline* (0–1100 µs), *zoom* (auto), and *log*.
- **Controls:** Spawn Sudden Obstacle `O`, Toggle 100 % CPU Stress `S`, Reset Simulation `R`.
- **Offline venue?** Chart.js is loaded from a CDN. Before the demo, download `https://cdn.jsdelivr.net/npm/chart.js@4.4.1/dist/chart.umd.min.js` into `dashboard/`. The page falls back to that local copy automatically.

---

## 7. Demo video script (2:40, under the 3-minute limit)

Rules to keep in mind: the video must be under 3:00 and public on YouTube, with **no music and no copyrighted audio**. In OBS, mute Desktop Audio and record only your microphone (or record silently and add a voice track you made yourself).

Two windows are on screen the whole time: the **QNX 8.0 QEMU terminal** and the **dashboard**. The judges have to see the binary built with `qcc` and running on QNX, not only the web page.

| Time | On screen | Narration |
|---|---|---|
| **0:00–0:12** | Title card: project name, "QNX SDP 8.0 · QEMU x86_64 · Robotics & Medical". | "A thruster robot with a hard real-time collision reflex, running on QNX 8.0." |
| **0:12–0:35** | SDP terminal on the host: `qcc -V` (shows `gcc_ntox86_64`), then `make qnx`. Then `scp` the binary into the VM. | "We build with qcc from QNX SDP 8.0 for x86_64 and copy the binary into a QNX 8.0 virtual machine." |
| **0:35–0:55** | QNX terminal: `uname -a` (shows QNX 8.0), then `/tmp/reflex_engine -H 10.0.2.2`. The banner shows `QNX Neutrino`, `SCHED_FIFO prio 60`, `MsgSend/MsgReceive/MsgReply`, and the 1 Hz status lines start. Second QNX shell: `pidin -p reflex_engine` shows priorities `60f`, `20f`, `10o`. | "Tier 1 is a SCHED_FIFO priority 60 thread. A kernel timer releases it every millisecond with a pulse that it receives with MsgReceive." |
| **0:55–1:15** | Dashboard beside the QNX console. Point at **1000 Hz**, max jitter, **missed deadlines**. | "Each cycle runs a 36 beam LiDAR scan, avoids moving keep out zones and sets four thrusters. ClockCycles times every cycle." |
| **1:15–1:40** | Press **O**. The obstacle flies at the robot, the REFLEX aura fires, thrusters swing. The QNX console prints `SPAWN_OBSTACLE delivered via MsgSend/MsgReceive/MsgReply in … us`. | "A sudden obstacle. The command reached the control thread as a QNX MsgSend. The reflex fired within the same millisecond; the dashboard shows the measured latency." |
| **1:40–2:10** | Press **S**. Stress card turns red, `hogs -i 1` shows every core busy. Hold on the chart and the QNX status lines. Press **O** again under load. | "Now every core runs floating point stress at priority 10. Read the jitter and missed deadline numbers: this is what the scheduler does under full load." |
| **2:10–2:25** | *(Optional contrast)* Same source built for Linux and run in WSL with stress on: the jitter trace goes ragged and missed deadlines climb. | "The same code on a general purpose kernel, under the same load." |
| **2:25–2:40** | Closing card: "QNX 8.0 · ChannelCreate · timer pulse · MsgSend/MsgReceive · SCHED_FIFO · ClockCycles", plus the GitHub URL. | "The code, build steps and license are on GitHub." |

Say only what the run you recorded actually shows. If the QNX VM misses deadlines under stress (QEMU can, when the host is busy), say so, or give the VM dedicated vCPUs with KVM/WHPX and record again. Do not narrate "zero missed" unless the counter shows zero.

---
## 8. Troubleshooting

| Symptom | Fix |
|---|---|
| Dashboard says *waiting for telemetry* | Check `-H` points at the host, the host firewall allows UDP 5005, and `server.py` is running before the node. |
| Buttons do nothing | `server.py` needs telemetry first, to learn where to send. Otherwise pass `--qnx-ip`. With user-mode QEMU, make sure `hostfwd=udp::5006-:5006` is set. |
| Banner shows `DEFAULT (no RT privilege!)` | Run as root (QNX) or with `sudo` (Linux). |
| `could not set system tick` | `ClockPeriod` needs root. The program still runs on the default tick. |
| Large jitter only inside the VM | Enable KVM/WHPX/HVF, give the VM dedicated vCPUs, and close heavy host apps. |
