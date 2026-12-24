#!/bin/bash
# Deploy the updated native flatbot agent to flatbot's Orin (/opt/flatbot_agent.py) + restart it.
# flatbot's agent is 'native' -> the server's version auto-sync SKIPS it, so push it by hand after
# editing agent/flatbot_agent.py. Run this once flatbot is back online (its wifi/host reachable).
#   agent/deploy_flatbot_agent.sh [host]     (default 192.168.16.162)
set -u
REPO=/CoreTeam_NAS/WorkingSpace/thuann/research_room/nanobot
HOST=${1:-192.168.16.162}
SRC="$REPO/agent/flatbot_agent.py"
PASS=$(python3 -c "import json;b=[x for x in json.load(open('$REPO/robots.json'))['robots'] if x['id']=='bot13'][0];print(b.get('ssh_pass',''))")
SSH="sshpass -p $PASS ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=10 jetson@$HOST"

echo "[deploy] copying agent -> $HOST ..."
sshpass -p "$PASS" scp -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=10 "$SRC" "jetson@$HOST:/tmp/flatbot_agent.py" || { echo "[deploy] scp failed (flatbot reachable?)"; exit 1; }
echo "[deploy] installing to /opt + restarting flatbot-agent ..."
$SSH "echo '$PASS' | sudo -S cp /tmp/flatbot_agent.py /opt/flatbot_agent.py && echo '$PASS' | sudo -S systemctl restart flatbot-agent && sleep 2 && echo -n 'service: ' && systemctl is-active flatbot-agent && echo -n 'agent /status: ' && curl -s -m5 http://127.0.0.1:8100/status | head -c 220" || { echo "[deploy] install/restart failed"; exit 1; }
echo
echo "[deploy] done. Depth: website flatbot card -> 'Show depth', or GET /api/robots/bot13/depth"
