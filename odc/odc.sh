#!/usr/bin/env bash
# ODC: the separate calibration + walk runtime on the duck. Everything lives in ~/odc.
#
#   odc.sh status        who owns the servo port, what is running
#   odc.sh dashboard     (re)start TNKR Robot Control -> http://openduck.local:5003  https://openduck.local:5443
#                        (the systemd --user service odc-dashboard, also started at boot; alias: walk)
#   odc.sh calib         start the calibration wizard   -> http://openduck.local:5002
#   odc.sh calib-fake    the wizard on a fake robot     -> http://openduck.local:5012 (no servos)
#   odc.sh stop          end any walk/stand (servos released), stop the wizard; the dashboard keeps running
#   odc.sh logs          follow the dashboard's log
#
# Only one program can use the servo board. The old runtime's tnkr-robot service holds it while it
# runs: `sudo systemctl stop tnkr-robot` first, `sudo systemctl start tnkr-robot` to go back.
set -uo pipefail
ODC="$HOME/odc"
PY="$ODC/.venv/bin/python"
WALK_PAT="^$PY v2_rl_walk_mujoco.py"
ENVS=(--setenv=DUCK_CONFIG="$ODC/duck_config.json" --setenv=ODC_RUNTIME="$ODC/runtime"
      --setenv=ODC_CALIB_STATE="$ODC/calib_state" --setenv=PYTHONUNBUFFERED=1)

port_owner() {
  local p; p=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -1)
  [ -z "$p" ] && { echo "no servo board found"; return; }
  local pids; pids=$(fuser "$p" 2>/dev/null | xargs)
  if [ -z "$pids" ]; then echo "$p: free"; else
    for x in $pids; do echo "$p: held by pid $x: $(tr '\0' ' ' < /proc/$x/cmdline | cut -c1-120)"; done
  fi
}

start_unit() {  # name, workdir, args...   (transient unit, for the wizard)
  local name=$1 dir=$2; shift 2
  systemctl --user stop "$name" 2>/dev/null; systemctl --user reset-failed "$name" 2>/dev/null
  systemd-run --user --unit="$name" --working-directory="$dir" "${ENVS[@]}" "$@" >/dev/null && echo "started $name"
}

case "${1:-status}" in
  status)
    port_owner
    echo "tnkr-robot (old runtime): $(systemctl is-active tnkr-robot)"
    for u in odc-dashboard odc-calib odc-calib-fake; do echo "$u: $(systemctl --user is-active $u 2>/dev/null)"; done
    pgrep -f "$WALK_PAT" >/dev/null && echo "ODC walk: running" || echo "ODC walk: not running"
    pgrep -f "^$PY $ODC/walk/stand.py" >/dev/null && echo "ODC stand: holding" || true
    ;;
  dashboard|walk)
    systemctl --user stop odc-walk-ui 2>/dev/null   # the old transient unit, if still around
    systemctl --user restart odc-dashboard && echo "odc-dashboard (re)started"
    echo "open http://$(hostname).local:5003/  or  https://$(hostname).local:5443/" ;;
  calib)
    start_unit odc-calib "$ODC/calib" "$PY" "$ODC/calib/server.py" --host :: --port 5002
    echo "open http://$(hostname).local:5002/" ;;
  calib-fake)
    start_unit odc-calib-fake "$ODC/calib" "$PY" "$ODC/calib/server.py" --fake --host :: --port 5012
    echo "open http://$(hostname).local:5012/" ;;
  stop)
    curl -s -m 10 -X POST http://127.0.0.1:5003/api/stop >/dev/null 2>&1
    for u in odc-calib odc-calib-fake; do systemctl --user stop $u 2>/dev/null; done
    pkill -TERM -f "$WALK_PAT" 2>/dev/null
    echo "stopped"; port_owner ;;
  logs) journalctl --user -u odc-dashboard -f ;;
  *) sed -n 2,14p "$0" ;;
esac
