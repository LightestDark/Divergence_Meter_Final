Nixie clock firmware (Pico 2 W, CircuitPython 10.3.1)

Copy ALL of these to the root of the CIRCUITPY drive:
  boot.py        your own file (static IP 192.168.1.175, USB drive off). Runs only on power-up / hard reset.
  code.py        boot-time internet time sync, then starts the firmware
  clock_main.py  the clock firmware itself
  handoff.py     3-line helper that passes values from code.py to clock_main.py
You also need your own settings.toml (Wi-Fi name and password). It is NOT in this zip.

Load order at power-up: boot.py -> code.py (NTP sync, <1 s normally) -> clock_main.py.
Look for "[SYNC] *** NTP WORKS" in the serial log. Hold the button 1.5 s to restart and re-sync.
Keep a copy of these four files somewhere off the clock.
