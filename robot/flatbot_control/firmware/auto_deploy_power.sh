#!/usr/bin/env bash
# Watch for flatbot (bot13) to come back online, then flash the staged firmware/power.py to the Pico
# ONCE and verify. Safe to run in the background; exits after a successful deploy (or after MAXWAIT).
#
#   nohup setsid firmware/auto_deploy_power.sh >/dev/null 2>&1 &   # persistent, survives the shell
#   tail -f logs/deploy/power_autodeploy.log                        # follow progress
set -u

HERE="$(cd "$(dirname "$0")/.." && pwd)"                 # .../nanobot
FW_FILES="main.py drivetrain.py power.py imu.py"         # FULL firmware — provisions a blank/new Pico (incl. Pico W) too
LOG="$HERE/logs/deploy/power_autodeploy.log"
JETSON="jetson@192.168.16.162"
API="http://127.0.0.1:8080/api/robots"
STABLE_NEEDED=3          # consecutive good checks before deploying (ride out a flapping reconnect)
POLL_S=20
MAXWAIT_S=$((36*3600))   # give up after 36h

mkdir -p "$(dirname "$LOG")"
log(){ echo "[$(date '+%F %T')] $*" | tee -a "$LOG"; }
ssh_j(){ ssh -o StrictHostKeyChecking=no -o ConnectTimeout=6 "$JETSON" "$@"; }

for f in $FW_FILES; do [ -f "$HERE/firmware/$f" ] || { log "FATAL: staged firmware not found: firmware/$f"; exit 2; }; done

online_ok(){
  curl -s -m 5 "$API" 2>/dev/null | python3 -c "
import sys,json
try: rs=json.load(sys.stdin)
except Exception: print('0'); sys.exit()
rs=rs if isinstance(rs,list) else rs.get('robots',[])
print('1' if any(r.get('id')=='bot13' and r.get('online') for r in rs) else '0')" 2>/dev/null
}

log "watcher started (files: $FW_FILES). waiting for bot13 online + SSH (stable x$STABLE_NEEDED)…"
DEADLINE=$(( $(date +%s) + MAXWAIT_S ))
stable=0
while :; do
  [ "$(date +%s)" -ge "$DEADLINE" ] && { log "gave up: flatbot did not return within MAXWAIT"; exit 1; }
  if [ "$(online_ok)" = "1" ] && ssh_j 'true' 2>/dev/null; then
    stable=$((stable+1)); log "online + reachable ($stable/$STABLE_NEEDED)"
    [ "$stable" -ge "$STABLE_NEEDED" ] && break
  else
    [ "$stable" -ne 0 ] && log "not ready yet (reset streak)"; stable=0
  fi
  sleep "$POLL_S"
done

log "flatbot is back. flashing [$FW_FILES] to the Pico…"
for f in $FW_FILES; do
  if ! scp -o StrictHostKeyChecking=no "$HERE/firmware/$f" "$JETSON:/tmp/$f" 2>&1 | tee -a "$LOG"; then
    log "FATAL: scp of $f failed"; exit 3
  fi
done

# Deploy dance on the Jetson: stop agent (frees serial) -> mpremote cp each file -> reset -> start agent.
ssh_j "FW_FILES='$FW_FILES' bash -s" <<'REMOTE' 2>&1 | tee -a "$LOG"
set -u
SUDO(){ echo jetson | sudo -S "$@" 2>/dev/null; }
MP="$HOME/.local/bin/mpremote"; command -v "$MP" >/dev/null 2>&1 || MP="mpremote"
command -v "$MP" >/dev/null 2>&1 || MP="python3 -m mpremote"
DEV="$(ls /dev/serial/by-id/usb-MicroPython* 2>/dev/null | head -1)"
[ -z "$DEV" ] && DEV="$(ls /dev/serial/by-id/usb-Micropython* 2>/dev/null | head -1)"
[ -z "$DEV" ] && DEV=/dev/ttyACM0
echo "using mpremote='$MP' device='$DEV'"
echo "stop flatbot-agent (free serial)…"; SUDO systemctl stop flatbot-agent; sleep 2
RC=0
for f in $FW_FILES; do
  echo "backup :$f from Pico…"; $MP connect "$DEV" fs cp ":$f" "/tmp/$f.onpico.$(date +%H%M%S)" 2>/dev/null || true
  echo "copy $f -> Pico…"; $MP connect "$DEV" fs cp "/tmp/$f" ":$f" || RC=$?
done
linkof(){ curl -s -m 5 http://127.0.0.1:8100/status | python3 -c "import sys,json;d=json.load(sys.stdin);print((d.get('motor') or {}).get('link','none'))" 2>/dev/null; }
echo "reset Pico (run main.py)…"; $MP connect "$DEV" reset 2>/dev/null || true; sleep 6
echo "start flatbot-agent…"; SUDO systemctl start flatbot-agent; sleep 6
LINK="$(linkof)"; echo "motor link: ${LINK:-none}"
if [ -z "$LINK" ] || [ "$LINK" = "none" ]; then      # fresh board sometimes needs a second clean reset
  echo "no telemetry -> reset once more"; SUDO systemctl stop flatbot-agent; sleep 2
  $MP connect "$DEV" reset 2>/dev/null || true; sleep 6
  SUDO systemctl start flatbot-agent; sleep 6; LINK="$(linkof)"; echo "motor link after retry: ${LINK:-none}"
fi
echo "agent: $(systemctl is-active flatbot-agent)  cp_rc=$RC  link=${LINK:-none}"
exit $RC
REMOTE
DRC=${PIPESTATUS[0]}

sleep 5
log "verifying battery telemetry after deploy…"
ssh_j 'curl -s -m 5 http://127.0.0.1:8100/status' 2>/dev/null | python3 -c "
import sys,json
try: d=json.load(sys.stdin)
except Exception: print('  (no /status yet)'); sys.exit()
b=d.get('battery') or {}
print('  battery:', 'v=%s pct=%s a=%s uv=%s' % (b.get('voltage'),b.get('percent'),b.get('current_a'),b.get('uv')) if b else 'none')
" 2>&1 | tee -a "$LOG"

if [ "${DRC:-1}" -eq 0 ]; then
  log "DONE: power.py flashed to flatbot's Pico. Watch battery.percent vs voltage while driving to confirm it stays stable under load."
  exit 0
else
  log "WARN: deploy returned rc=$DRC — check the log above; the Pico copy may have failed (serial busy?). Re-run this watcher or deploy manually."
  exit 4
fi
