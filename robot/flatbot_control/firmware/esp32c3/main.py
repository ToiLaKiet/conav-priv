# main.py -- autostart the flatbot power-bridge on the ESP32-C3.
# A short delay first so mpremote/Ctrl-C can always break in for reflashing before serve() blocks.
import time
time.sleep(2)
try:
    import robot_control.flatbot_control.firmware.esp32c3.powerbridge as powerbridge
    powerbridge.main()
except Exception as e:
    print("powerbridge crashed:", e)   # fall back to REPL rather than a boot loop
