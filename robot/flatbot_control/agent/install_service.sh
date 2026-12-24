#!/usr/bin/env bash
# install_service.sh — install jetbot_agent as a systemd service on a robot so it
# survives crashes AND reboots (supersedes the transient `docker exec -d` loop that
# deploy_agent.sh used). Idempotent: rerun to update the agent or unit.
#
#   ./install_service.sh <robot_ip> [ssh_user] [ssh_pass]
#
# What it does on the robot (as root):
#   /opt/jetbot_agent.py           <- the agent script (source for docker cp)
#   /etc/systemd/system/jetbot-agent.service
#   systemctl enable --now jetbot-agent   (waits for the container, runs the agent inside it)
set -euo pipefail
HOST="${1:?usage: install_service.sh <robot_ip> [user] [pass]}"
USER="${2:-jetbot}"
PASS="${3:-jetbot}"
HERE="$(cd "$(dirname "$0")" && pwd)"

SSHOPTS=(-o StrictHostKeyChecking=no -o LogLevel=ERROR)
ssh_() { sshpass -p "$PASS" ssh "${SSHOPTS[@]}" "$USER@$HOST" "$@"; }
scp_() { sshpass -p "$PASS" scp "${SSHOPTS[@]}" "$@"; }

echo "[*] $HOST: uploading agent + unit ..."
scp_ "$HERE/jetbot_agent.py"       "$USER@$HOST:/tmp/jetbot_agent.py"       >/dev/null
scp_ "$HERE/jetbot-agent.service"  "$USER@$HOST:/tmp/jetbot-agent.service"  >/dev/null

# Remote bootstrap, run as root.
cat > /tmp/_jetbot_svc_boot.sh <<'BOOT'
#!/bin/bash
set -e
install -m 0644 /tmp/jetbot_agent.py      /opt/jetbot_agent.py
install -m 0644 /tmp/jetbot-agent.service /etc/systemd/system/jetbot-agent.service
# Stop the old transient self-restart loop + agent (both match this pattern inside the container).
docker exec jetbot_jupyter pkill -f jetbot_agent.py 2>/dev/null || true
sleep 1
systemctl daemon-reload
systemctl enable jetbot-agent.service >/dev/null 2>&1 || true
systemctl restart jetbot-agent.service
BOOT
scp_ /tmp/_jetbot_svc_boot.sh "$USER@$HOST:/tmp/_jetbot_svc_boot.sh" >/dev/null

echo "[*] $HOST: installing service (sudo) ..."
ssh_ "echo $PASS | sudo -S bash /tmp/_jetbot_svc_boot.sh" 2>/dev/null

echo "[*] $HOST: verifying ..."
CHECK='python3 -c "import urllib.request as u,sys; sys.stdout.write(u.urlopen(\"http://127.0.0.1:8100/status\",timeout=3).read().decode())"'
for i in $(seq 1 12); do
  ACTIVE=$(ssh_ "echo $PASS | sudo -S systemctl is-active jetbot-agent.service" 2>/dev/null || true)
  OUT=$(ssh_ "$CHECK" 2>/dev/null || true)
  if [ "$ACTIVE" = "active" ] && echo "$OUT" | grep -q '"ok": true'; then
    echo "[+] $HOST: service active & agent healthy -> $OUT"
    exit 0
  fi
  sleep 1
done
echo "[!] $HOST: not healthy yet. Diagnostics:"
ssh_ "echo $PASS | sudo -S systemctl status jetbot-agent.service --no-pager -l | head -20" 2>/dev/null || true
exit 1
