#!/bin/sh
# Build (if needed) and run the POSIX build inside WSL, sending telemetry
# to the Windows host that runs dashboard/server.py.
#   From the project folder in PowerShell:  wsl -u root sh qnx_node/run_wsl.sh
# Run as root to get SCHED_FIFO; without root it still runs, marked NON RT.
# Extra arguments go to reflex_engine, e.g.  sh qnx_node/run_wsl.sh -S
set -e
cd "$(dirname "$0")"
[ -x build/host/reflex_engine ] || make host
HOST_IP=$(ip route show default | awk '{print $3}')
case "$(cat /proc/sys/kernel/osrelease 2>/dev/null)" in
  *WSL*) [ "$(wslinfo --networking-mode 2>/dev/null)" = "mirrored" ] && HOST_IP=127.0.0.1 ;;
esac
echo "Sending telemetry to $HOST_IP:5005 (Ctrl-C to stop)"
exec ./build/host/reflex_engine -H "$HOST_IP" "$@"
