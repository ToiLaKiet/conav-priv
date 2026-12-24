# flatbot control source bundle

Control stack for **flatbot** (fleet bot13 — custom Jetson Orin Nano JetBot).
Packaged 2026-12-24 from `research_room/nanobot`. **No credentials included** —
`robots.json` (holds the SSH password/fleet token) and any on-device `wifi_config.py`
are deliberately left out. Fill in `firmware/wifi_config.example.py` → `wifi_config.py`.

## agent/ — on-robot native agent (runs on the Orin)
- `flatbot_agent.py` — the agent: HTTP API on :8100 (status/imu/lidar/snapshot), a
  token-gated raw-TCP **drive socket** on :9090, motors over the Pico UART, LiDAR
  (RPLIDAR C1 auto-detect + LD19 fallback), OAK-D depth. Env knobs: `AGENT_PORT`,
  `AGENT_BIND`, `DRIVE_PORT`, `DRIVE_TOKEN`, `PICO_DEV`, `LIDAR_DEV`, `OAK_HFOV_DEG`.
- `flatbot-agent.service` — systemd unit.
- `deploy_flatbot_agent.sh` — push the agent to the Orin (reads host/pass from the
  server's `robots.json`, which is NOT in this bundle).
- `install_service.sh`, `install_register.sh`, `add_jetbot.sh` — first-time setup /
  self-register with the fleet server.

## firmware/ — Pico RP2040 drivetrain (MicroPython)
- `drivetrain.py` — motor + quadrature-encoder control, odometry, USB-CDC protocol
  (`M l r` duty, `V l r` m/s, `T v w` twist, `S` stop, `R` reset odo, `?` status);
  telemetry `O <t_ms> <odoL> <odoR> <vL> <vR>` @50 Hz.
- `imu.py` — MPU-6050 driver. `power.py` — INA226 battery monitor.
- `wifi_mgr.py`, `esp_at.py` — WiFi (native / ESP-AT bridge). `main.py` — autostart.
- `auto_deploy_power.sh` — flash helper.
- `wifi_config.example.py` — credential template (copy to `wifi_config.py` on-device).

## firmware/esp32c3/ — standalone ESP32-C3 power bridge
- `powerbridge.py` — WiFi wake/sleep of the Orin via a power relay; **poll model**
  (polls the fleet server every 3 s, applies queued wake/sleep). `main.py` — autostart.

## nav/ — driving helpers (server-side)
- `drive_straight.py`, `depth_map_drive.py`, `depth_boundary.py`.
