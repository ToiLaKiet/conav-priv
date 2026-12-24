#!/usr/bin/env bash
# install_register.sh — install the auto-IP-registration NM dispatcher hook on a
# robot, so it POSTs its IP to the fleet server whenever the network changes.
#   ./install_register.sh <host> [ssh_user] [ssh_pass] [server_url]
set -euo pipefail
HOST="${1:?usage: install_register.sh <host> [user] [pass] [server_url]}"
USER="${2:-jetbot}"; PASS="${3:-jetbot}"
SERVER="${4:-http://192.168.20.150:8080}"
HERE="$(cd "$(dirname "$0")" && pwd)"
SSHOPTS=(-o StrictHostKeyChecking=no -o LogLevel=ERROR)

sshpass -p "$PASS" scp "${SSHOPTS[@]}" "$HERE/register_ip.sh" "$USER@$HOST:/tmp/register_ip.sh" >/dev/null
sshpass -p "$PASS" ssh "${SSHOPTS[@]}" "$USER@$HOST" "echo $PASS | sudo -S sh -c '
  echo $SERVER > /etc/fleet-server
  install -m 0755 /tmp/register_ip.sh /etc/NetworkManager/dispatcher.d/90-fleet-register
  sh /etc/NetworkManager/dispatcher.d/90-fleet-register wlan0 up   # register now
  echo installed on \$(hostname)
'" 2>/dev/null | grep -vE 'password for' || true
