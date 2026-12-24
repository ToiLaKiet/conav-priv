#!/usr/bin/env bash
# add_jetbot.sh -- one-shot onboarding for a NEW JetBot. It:
#   1. adds the bot to the fleet (server /api/devices -> allocates bot id + loopback port,
#      deploys the jetbot_agent systemd service, starts the SSH control tunnel);
#   2. records the bot's wlan0 MAC in robots.json so the server can RELOCATE it by MAC when
#      its DHCP IP changes (server-side rediscovery);
#   3. installs the auto-IP-REGISTER hook (NetworkManager dispatcher) so the bot PUSHES its new
#      IP to the server on every network change / reboot (bot-side rediscovery);
#   4. provisions the WiFi access points with autoconnect PRIORITIES so the bot roams among them
#      automatically, and -- per lab policy -- "UIT Public" is ALWAYS the lowest priority.
#
#   ./add_jetbot.sh <robot_ip> [name] [ssh_user] [ssh_pass] [server_url]
#
# Idempotent: safe to re-run (updates agent/hook/wifi, won't duplicate the fleet entry).
set -uo pipefail
HOST="${1:?usage: add_jetbot.sh <robot_ip> [name] [ssh_user] [ssh_pass] [server_url]}"
NAME="${2:-}"
USER="${3:-jetbot}"
PASS="${4:-jetbot}"
SERVER="${5:-http://192.168.20.150:8080}"
HERE="$(cd "$(dirname "$0")" && pwd)"
ROBOTS_JSON="$(cd "$HERE/.." && pwd)/robots.json"

SSHOPTS=(-o StrictHostKeyChecking=no -o LogLevel=ERROR -o ConnectTimeout=10)
ssh_() { sshpass -p "$PASS" ssh "${SSHOPTS[@]}" "$USER@$HOST" "$@"; }

# ---- WiFi access points ------------------------------------------------------------------
# name|psk (empty psk = OPEN network) . Priority is assigned by array ORDER below.
# POLICY: UIT Public must be LAST (lowest priority) and never outrank an AICLUB network.
WIFI_APS=(
  "AICLUB_B8.2|aiclub_uit"     # DEFAULT / highest priority (lab room AP = the FLEET 192.168.16.x subnet)
  "AICLUB_Mesh|aiclub_uit"     # FALLBACK ONLY -- do NOT make this the default: AICLUB_Mesh is a SEPARATE
                               #   subnet the fleet server (20.150) can't reach, so a robot that defaults to
                               #   it gets STRANDED off 16.x on reboot (happened to flatbot 2026-09-28; reverted)
  "AICLUB|aiclub_uit"          # next
  "UIT Public|"                # LOWEST -- open campus fallback, must stay last
)

echo "==================================================================="
echo " Onboarding JetBot @ $HOST  (user=$USER server=$SERVER)"
echo "==================================================================="

# ---- 0. reachability + identity ----------------------------------------------------------
echo "[1/5] SSH reachability + wlan0 MAC ..."
MAC="$(ssh_ 'cat /sys/class/net/wlan0/address' 2>/dev/null | tr 'A-Z' 'a-z' | tr -d '[:space:]')"
if [ -z "$MAC" ]; then echo "[!] cannot SSH to $HOST as $USER -- aborting"; exit 1; fi
HOSTNAME_R="$(ssh_ hostname 2>/dev/null)"
echo "    reachable: host=$HOSTNAME_R  wlan0 mac=$MAC"

# ---- 1. add to fleet (deploys agent + tunnel) --------------------------------------------
echo "[2/5] adding to fleet via $SERVER/api/devices (deploys agent, ~15-90s) ..."
RESP="$(curl -s -m 120 -X POST "$SERVER/api/devices" -H 'Content-Type: application/json' \
        -d "{\"host\":\"$HOST\",\"name\":\"$NAME\",\"ssh_user\":\"$USER\",\"ssh_pass\":\"$PASS\"}")"
echo "    -> $RESP"
BOT_ID="$(echo "$RESP" | python3 -c 'import sys,json;d=json.load(sys.stdin);print(d.get("id",""))' 2>/dev/null)"
if [ -z "$BOT_ID" ]; then
  # already-exists (or the agent deploy failed): recover the id by matching host in robots.json
  BOT_ID="$(python3 -c "import json;print(next((r['id'] for r in json.load(open('$ROBOTS_JSON'))['robots'] if r['host']=='$HOST'),''))" 2>/dev/null)"
  if [ -z "$BOT_ID" ]; then
    echo "    NOTE: /api/devices did not add it (see response). Re-deploying agent directly ..."
    bash "$HERE/install_service.sh" "$HOST" "$USER" "$PASS" || true
  else
    echo "    already in fleet as $BOT_ID (updating agent) ..."
    bash "$HERE/install_service.sh" "$HOST" "$USER" "$PASS" || true
  fi
fi
[ -n "$BOT_ID" ] && echo "    fleet id: $BOT_ID"

# ---- 2. record MAC in robots.json (server relocates by MAC on IP change) ------------------
echo "[3/5] recording wlan0 MAC in robots.json (server-side rediscovery) ..."
python3 - "$ROBOTS_JSON" "$HOST" "$MAC" <<'PY'
import json,sys,os
path,host,mac=sys.argv[1],sys.argv[2],sys.argv[3]
cfg=json.load(open(path))
hit=None
for r in cfg.get("robots",[]):
    if r.get("host")==host: hit=r; break
if hit is None:
    print("    (no fleet entry for %s yet -- MAC will be added when it's registered)"%host)
else:
    if hit.get("mac","").lower()==mac:
        print("    MAC already set for %s (%s)"%(hit["id"],mac))
    else:
        hit["mac"]=mac
        json.dump(cfg,open(path+".tmp","w"),indent=2); os.replace(path+".tmp",path)
        print("    set mac %s=%s (takes effect for rediscovery on next server restart)"%(hit["id"],mac))
PY

# ---- 3. auto-IP-register hook (bot pushes its IP on every network change) -----------------
echo "[4/5] installing auto-IP-register NM hook ..."
bash "$HERE/install_register.sh" "$HOST" "$USER" "$PASS" "$SERVER" || echo "    [!] register hook install had a warning (continuing)"

# ---- 4. WiFi access points with priorities (UIT Public ALWAYS lowest) --------------------
echo "[5/5] provisioning WiFi APs with autoconnect priorities ..."
# Build a here-doc of nmcli commands. Priority DESCENDS with array order; UIT Public forced low.
N=${#WIFI_APS[@]}
CMDS=""
i=0
for entry in "${WIFI_APS[@]}"; do
  ssid="${entry%%|*}"; psk="${entry#*|}"
  # priority: first AP highest. UIT Public pinned to -50 no matter where it sits.
  prio=$(( (N - i) * 10 ))
  case "$ssid" in "UIT Public"|"UIT_Public") prio=-50 ;; esac
  if [ -n "$psk" ]; then
    sec="802-11-wireless-security.key-mgmt wpa-psk 802-11-wireless-security.psk '$psk'"
  else
    sec=""
  fi
  # modify if the connection already exists, else add -- never 'up/down' the ACTIVE one (would
  # drop our SSH). Setting priority/psk on the live connection is non-disruptive.
  CMDS+="
if nmcli -t -f NAME connection show | grep -Fxq '$ssid'; then
  nmcli connection modify '$ssid' connection.autoconnect yes connection.autoconnect-priority $prio $sec >/dev/null 2>&1 && echo '    updated: $ssid (prio $prio)'
else
  nmcli connection add type wifi con-name '$ssid' ssid '$ssid' connection.autoconnect yes connection.autoconnect-priority $prio $sec >/dev/null 2>&1 && echo '    added:   $ssid (prio $prio)'
fi"
  i=$((i+1))
done
ssh_ "echo $PASS | sudo -S bash -c \"$CMDS\"" 2>/dev/null | grep -vE 'password for' || true

# ---- verify ------------------------------------------------------------------------------
echo "-------------------------------------------------------------------"
echo "Verification:"
echo -n "  agent health:   "; ssh_ 'python3 -c "import urllib.request as u;print(u.urlopen(\"http://127.0.0.1:8100/status\",timeout=3).read().decode())"' 2>/dev/null | head -c 120; echo
echo -n "  register hook:  "; ssh_ 'test -f /etc/NetworkManager/dispatcher.d/90-fleet-register && echo present || echo MISSING' 2>/dev/null
echo    "  wifi priorities (higher = preferred; UIT Public must be lowest):"
ssh_ "echo $PASS | sudo -S nmcli -t -f NAME,TYPE connection show 2>/dev/null | awk -F: '\$2==\"802-11-wireless\"{print \$1}' | while read n; do p=\$(nmcli -g connection.autoconnect-priority connection show \"\$n\" 2>/dev/null); echo \"      \$n = \$p\"; done" 2>/dev/null | grep -vE 'password for'
echo -n "  fleet status:   "; curl -s -m8 "$SERVER/api/robots" 2>/dev/null | python3 -c "import sys,json;d=json.load(sys.stdin);print(next(('%s online=%s'%(r['id'],r.get('online')) for r in d['robots'] if r['host']=='$HOST'),'not listed'))" 2>/dev/null
echo "==================================================================="
echo " Done: $HOST ($BOT_ID). Auto-register + WiFi roam configured."
echo "==================================================================="
