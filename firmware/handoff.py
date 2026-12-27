# Values passed from code.py (boot sync) to clock_main.py (the firmware).
dot_pins = None            # the already-blank dot decoder pins
ntp_boot_synced = False    # True once the boot-time sync wrote the DS3231
rtc_untrusted = False      # True if the DS3231 lost power / holds nothing sane
