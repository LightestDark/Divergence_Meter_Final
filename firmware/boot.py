# Nixie clock: persistent Wi-Fi Web Workflow + static IPv4 configuration.
# CircuitPython auto-connects to Wi-Fi from settings.toml before boot.py runs.
# Apply the fixed address before code.py starts and before the clock firmware
# uses Wi-Fi for NTP. This does not change any clock GPIO or display logic.

import storage

# Keep USB power and USB CDC serial/REPL available, but disable USB mass
# storage so the Web Workflow is the only filesystem writer.
storage.disable_usb_drive()

try:
    import ipaddress
    import wifi

    if wifi.radio.connected:
        wifi.radio.set_ipv4_address(
            ipv4=ipaddress.IPv4Address("192.168.1.175"),
            netmask=ipaddress.IPv4Address("255.255.255.0"),
            gateway=ipaddress.IPv4Address("192.168.1.1"),
            ipv4_dns=ipaddress.IPv4Address("192.168.1.1"),
        )
        print("[NETWORK] Static IPv4 configured:", wifi.radio.ipv4_address)
    else:
        # Do not stop the clock from starting if Wi-Fi is unavailable.
        print("[NETWORK] Wi-Fi not connected during boot; static IPv4 not applied.")
except Exception as exc:
    # A network setup problem must not prevent the clock firmware from booting.
    print("[NETWORK] Static IPv4 setup failed:", repr(exc))
