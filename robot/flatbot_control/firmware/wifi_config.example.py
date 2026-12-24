# wifi_config.py — provisioned ON-DEVICE only, NEVER committed to the repo.
# Copy this file to `wifi_config.py` on the Pico / ESP32-C3 and fill in real values.
# wifi_mgr.py and esp_at.py import SSID/PSK/SERVER/TOKEN from here.

SSID   = "YOUR_WIFI_SSID"        # e.g. "AICLUB_Mesh"
PSK    = "YOUR_WIFI_PASSWORD"
SERVER = "192.168.20.150:8080"   # fleet server host:port
TOKEN  = "YOUR_FLEET_TOKEN"      # fleet X-Token (do not hardcode the real one in git)

# ESP32-C3 power bridge supports an ordered AP list instead of a single SSID/PSK:
# WIFI_APS = [("AICLUB_B8.2", "pw1"), ("AICLUB_Mesh", "pw2"), ("AICLUB", "pw3")]
