# Submission text

Text for the hackathon submission form, ready to paste.

- **Category:** Robotics & Medical
- **License:** MIT ([LICENSE](LICENSE))
- **Codelab / tutorial:** [CODELAB.md](CODELAB.md) in this repository. In the form's codelab field, paste this file's GitHub URL.
- **Repository and video:** the form has its own fields for the public repository URL and the public YouTube video (under 3 minutes).

## Short description

A 1 kHz collision reflex for a simulated thruster robot, running as a SCHED_FIFO priority 60 thread on QNX 8.0. A kernel timer pulse releases the loop every millisecond. Each cycle runs a 36 beam LiDAR scan, potential field avoidance of moving keep out zones and an emergency evasion reflex, and it times itself with `ClockCycles()`. Dashboard commands reach the control thread as QNX `MsgSend` messages. A live dashboard plots execution time and jitter against the 1 ms deadline while priority 10 workers load every core with floating point work.

## Evidence of QNX use

Target: **QNX SDP 8.0, QNX 8.0 on QEMU x86_64**, built with **`qcc -Vgcc_ntox86_64`** (`qnx_node/Makefile`, target `qnx`).

All QNX code is in the `#ifdef __QNXNTO__` block of `qnx_node/src/platform.c`:

| QNX API | Where |
|---|---|
| `ChannelCreate(_NTO_CHF_FIXED_PRIORITY)`, `ConnectAttach(…, _NTO_SIDE_CHANNEL, …)` | `rt_endpoint_open()` |
| `SIGEV_PULSE_INIT`, `timer_create(CLOCK_MONOTONIC)`, `timer_settime` (1 ms periodic pulse) | `rt_endpoint_open()` |
| `MsgReceive()` (timer pulses and command messages in one call), `MsgError()` | `rt_endpoint_wait()`, used by `control_thread()` in `main.c` |
| `MsgSend()` (Tier 2 to Tier 1 command, round trip timed) | `rt_command_send()`, used by `handle_command()` in `telemetry.c` |
| `MsgReply()` | `rt_endpoint_ack()` |
| `SCHED_FIFO` 60 and 20, `SCHED_OTHER` 10 via `pthread_attr_setschedpolicy` + `PTHREAD_EXPLICIT_SCHED` | `plat_thread_create()`, used by `main.c` and `stress.c` |
| `ClockCycles()`, `SYSPAGE_ENTRY(qtime)->cycles_per_sec` | `plat_cycles()`, `plat_init()` |
| `ClockPeriod()` (optional `-t <us>` tick) | `plat_set_tick_us()`, `plat_get_tick_ns()` |
| `_syspage_ptr->num_cpu` | `plat_num_cpus()` |
| `mlockall()` | `plat_lock_memory()` |

On the target the program prints a banner naming the OS, thread policies and IPC mode, one status line per second (rate, max jitter, max execution time, missed deadlines, reflex latency, `MsgSend` round trip), and every delivered command with its `MsgSend` round trip time. `pidin -p reflex_engine` shows the thread priorities `60f`, `20f` and `10o`.

## Build and run

```sh
# Host with QNX SDP 8.0 sourced (qnxsdp-env.sh / qnxsdp-env.bat)
cd qnx_node
make qnx                                   # qcc -Vgcc_ntox86_64 ... -lm -lsocket
scp -P 2222 build/qnx/reflex_engine root@localhost:/tmp/

# Host: dashboard bridge
pip install -r dashboard/requirements.txt
python dashboard/server.py                 # open http://127.0.0.1:8080

# QNX 8.0 VM (QEMU user networking, hostfwd tcp::2222-:22 and udp::5006-:5006)
/tmp/reflex_engine -H 10.0.2.2
```

Full steps, QEMU networking options and troubleshooting: `README.md`.
