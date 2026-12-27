# -*- coding: utf-8 -*-
"""
Eight-tube IN-14 clock for Raspberry Pi Pico 2 W / CircuitPython 10.3.1.
LONG-RUN HARDENED BUILD: watchdog, crash-reset, free-running RTC fallback.
Single file: any failure in startup or the main loop blanks the tubes and resets
the board (the crash handler at the bottom covers the whole of startup).

Modified integration based on the GPL-3.0-licensed
https://github.com/alya-can-eat/divergence-meter
SPDX-License-Identifier: GPL-3.0-only
Modified for this Pico 2 W wiring on 2026-11-01.

Repository features adapted: time/date/misc displays, divergence animation,
hourly cathode exercise and left/right dot steering.
Original repository hardware abstractions/pin assignments are NOT used.

User-specific hardware:
  DS3231:       GP0 SDA, GP1 SCL, address 0x68
  IO Zero 32:   GP2 SDA, GP3 SCL, PCA9535 addresses 0x20 and 0x21
  EC11:         GP4 A/S1, GP5 B/S2, GP6 pushbutton
  Buzzer:       GP11 active LOW
  Left dot IC:  A=GP18, B=GP16, C=GP17, D=GP19
  Right dot IC: A=GP13, B=GP15, C=GP14, D=GP12

The locked, user-confirmed dot maps are applied centrally by
dot_output_for_tube() for every display mode and animation:
  LHD bulb 1..8 -> K155 outputs 0,1,5,4,6,7,3,2
  RHD bulb 1..8 -> K155 outputs 8,0,1,5,4,6,7,3

The GP4/GP5 sampler uses the RP2350 pad input-enable workaround proven by
this specific device's standalone test. This is not a claim that E9 is the
confirmed root cause; it is the working configuration established by testing.

Alarm settings are stored in two alternating checksummed records in the Pico's
dedicated non-volatile memory. No DS3231 EEPROM or writable CIRCUITPY
filesystem is required; the previous valid record remains as a recovery copy.

No third-party Python libraries are required.

The live loop has bounded I2C lock waits. RHD colon
updates use RP2350 SIO atomic GPIO toggles.

Timekeeping: the DS3231 holds UTC. UK local time (GMT/BST) is derived every
time the RTC is read, so the clock follows the seasons with no network at all.
The internet time sync is done by code.py (a small program) at every boot,
before this firmware is loaded: Wi-Fi traffic does not work once a program this
large has been compiled. This firmware never touches Wi-Fi. A housekeeping
reboot at 03:10 every Sunday (or a long press of the button) re-runs that sync.

The firmware blanks direct dot GPIOs at the earliest point in code.py and
preloads/verifies PCA9535 output latches HIGH before enabling their output pins.
Dot control uses the same per-bit DigitalInOut.value writer and 1111 blanking
functions as the user's standalone diagnostic. The direct GPIO output values
are not polled as a second source of truth; a false pin readback cannot shut the
dot display down. Changed PCA9535 digit groups are blanked before their new BCD
byte is committed. A central frame arbiter rejects every numeral/dot collision.
A brief high-impedance interval exists before CircuitPython starts executing;
firmware cannot control that pre-start interval on PCA9535 power-up defaults.

This file is provided without warranty. High voltage is present in the clock.
"""

# Import only the core GPIO modules first so the direct dot decoders can be
# driven to their blank code as early as possible in code.py execution.
import board
import digitalio

print("\n[BOOT] IN-14 CLOCK RELIABILITY-HARDENED RHD-COLON BUILD started.")

# LOCKED Pico wiring: GPIO tuple order is A, B, C, D.
LEFT_DOT_GPIO = (18, 16, 17, 19)
RIGHT_DOT_GPIO = (13, 15, 14, 12)


def initialise_bank(gpio_numbers):

    pins = []

    for gpio_number in gpio_numbers:

        pin = digitalio.DigitalInOut(
            getattr(board, "GP" + str(gpio_number))
        )

        pin.switch_to_output(value=True)

        pins.append(pin)

    return pins


# Use the standalone diagnostic's exact GPIO initialisation method.
import handoff
if handoff.dot_pins:
    # code.py (boot-time NTP sync) already holds the dots blank; reuse its pins.
    left_dot_pins, right_dot_pins = handoff.dot_pins
else:
    left_dot_pins = initialise_bank(LEFT_DOT_GPIO)
    right_dot_pins = initialise_bank(RIGHT_DOT_GPIO)
print("[BOOT] Direct dot GPIOs initialised to blank (A/B/C/D=1111).")

# Load the rest of the firmware only after the direct dots are placed in blank.
import busio
import keypad
import memorymap
import time
import random
import os
import json
import gc
import supervisor
import microcontroller


# ============================================================================
# USER CONFIGURATION
# ============================================================================

RTC_ADDRESS = 0x68
# Alarm settings use the Pico 2 W's dedicated CircuitPython NVM area.
# This is independent of the DS3231 and CIRCUITPY USB filesystem write mode.
# Two alternating 16-byte slots retain the previous record during updates.
ALARM_NVM_SLOT_SIZE = 16
ALARM_NVM_SLOT_COUNT = 2
ALARM_NVM_MAGIC = b"NXA1"
ALARM_NVM_VERSION = 1
# Alarm event state uses two separate slots at NVM offsets 32 and 48.
# The existing alarm configuration records at offsets 0 and 16 are untouched.
ALARM_EVENT_NVM_BASE = 32
ALARM_EVENT_SLOT_SIZE = 16
ALARM_EVENT_SLOT_COUNT = 2
ALARM_EVENT_MAGIC = b"NXE1"
ALARM_EVENT_VERSION = 1

BUS1 = 0x20
BUS2 = 0x21
OUTPUT_REG = 0x02
POLARITY_REG = 0x04
CONFIG_REG = 0x06

# The DS3231 holds UTC; UK local time (GMT/BST) is derived when it is read.
# Optional date intervals. They can be added here or in settings.toml as JSON.
# settings.toml example (TOML single-quoted string):
# DAYS_BETWEEN_DATES = '[[null, null, 3, "R", "Today"], [[2020, 1, 1], null, 3, "L", "Since 2020"]]'
# Each item is [date1, date2, display_seconds, "L"/"R", label].
# A null date means today. An empty list disables this display.
DAYS_BETWEEN_DATES = []

# Repository-inspired timings.
DATE_DISPLAY_MS = 3000
MISC_DISPLAY_MS = 3000
DIVERGENCE_BEGIN_MS = 1500
DIVERGENCE_FIX_DELAY_MS = 2000
DIVERGENCE_FIX_INTERVAL_MS = 250
DIVERGENCE_FRAME_INTERVAL_MS = 12
DIVERGENCE_END_MS = 3000
# While digits scramble, each tube is lit in only a random 70-100 % of frames
# (re-rolled every 150 ms), which the eye integrates as differing brightness.
DIVERGENCE_GLOW_MIN = 0.7
DIVERGENCE_GLOW_REROLL_MS = 150

# The upstream anti-cathode routine makes 9 passes at 0.5 s per frame.
# This is about 49.5 s. It runs hourly; the boot-time visual animation is skipped so the live clock appears immediately.
ANTI_POISON_PASSES = 9
ANTI_POISON_FRAME_MS = 500       # Existing numeral exercise timing.
ANTI_POISON_DOT_FRAME_MS = 200   # Quick hourly dot exercise: 200 ms per physical dot.
RHD_COLON_MUX_INTERVAL_MS = 4    # 4 ms per side = 125 Hz refresh per colon dot.

RTC_POLL_INTERVAL_MS = 1000  # RTC/alarm check once per second; lowers I2C interference with EC11 sampling.
RTC_BOOT_RETRIES = 4
RTC_RETRY_BACKOFF_MS = 5000
PCA_BOOT_RETRIES = 4
PCA_RETRY_DELAY_SECONDS = 0.25
EDIT_BLINK_VISIBLE_MS = 1200   # Selected field is shown for 1.2 s ...
EDIT_BLINK_HIDDEN_MS = 500     # ... and hidden for only 0.5 s.
ENCODER_IDLE_GUARD_MS = 25
HARDWARE_AUDIT_INTERVAL_MS = 30000  # Less intrusive periodic audit.
MULTICLICK_WINDOW_MS = 380
LONG_PRESS_MS = 1500
ALARM_ANIMATION_INTERVAL_MS = 150  # Independently-random eight-digit frame every 150 ms.

# Reliability guard: I2C lock acquisition is bounded. No automatic reset
# is armed; transient failures use the existing retry/recovery paths.
I2C_LOCK_TIMEOUT_SECONDS = 0.20

# Long-run protection. Set WATCHDOG_ENABLED = False while developing at the REPL.
WATCHDOG_ENABLED = True
WATCHDOG_TIMEOUT_SECONDS = 8.0   # RP2040/RP2350 maximum is about 8.3 s.
CRASH_RESET_DELAY_SECONDS = 3.0  # Pause after an unhandled exception, then reset.
# If DS3231 reads keep failing, keep time running from the Pico's own clock for
# this long before blanking the display to flag a real fault.
RTC_FREERUN_MAX_SECONDS = 7 * 86400
# Clock/edit frames are rebuilt at most this often (and instantly on a new second).
FRAME_REQUEST_INTERVAL_MS = 50

# Housekeeping reboot (UK local time), every Sunday. It also re-runs the boot-time
# internet sync in code.py. Never while an alarm, animation or edit menu is
# active, and never within 10 minutes of boot.
REBOOT_HOUR = 3
REBOOT_MINUTE = 10
REBOOT_MIN_UPTIME_MS = 10 * 60 * 1000

# ============================================================================
# PIN AND DRIVER MAPPINGS
# ============================================================================

def clear_i2c_bus(scl_pin, sda_pin):
    """Best effort: clock out a transaction that a reset left half-finished, so a
    device holding SDA low lets go. Never raises."""
    try:
        scl = digitalio.DigitalInOut(scl_pin)
        sda = digitalio.DigitalInOut(sda_pin)
    except Exception:
        return
    try:
        sda.switch_to_input(pull=digitalio.Pull.UP)
        scl.switch_to_output(value=True)
        for _ in range(9):
            if sda.value:
                break
            scl.value = False
            time.sleep(0.00001)
            scl.value = True
            time.sleep(0.00001)
        # STOP condition: SDA low while SCL is low, then SCL high, then SDA high.
        scl.value = False
        sda.switch_to_output(value=False)
        scl.value = True
        sda.value = True
    except Exception as error:
        print("[BOOT] I2C bus-clear warning:", repr(error))
    finally:
        scl.deinit()
        sda.deinit()


def create_i2c(scl, sda):
    """Bus-clear, then create the I2C bus, retrying for ~5 s (after a power cut
    the pull-ups can come up late: 'SDA or SCL needs a pull up'). If it never
    works, reset the board instead of leaving a headless clock dead."""
    last_error = None
    for attempt in range(10):
        clear_i2c_bus(scl, sda)
        try:
            return busio.I2C(scl, sda, frequency=100000)
        except Exception as error:
            last_error = error
            print("[BOOT] I2C bus creation failed ({}/10): {}".format(
                attempt + 1, repr(error)))
            time.sleep(0.5)
    print("[BOOT] I2C bus could not be created; resetting.")
    time.sleep(CRASH_RESET_DELAY_SECONDS)
    microcontroller.reset()


# DS3231: GP0 SDA / GP1 SCL
rtc_i2c = create_i2c(board.GP1, board.GP0)

# IO Zero 32: GP2 SDA / GP3 SCL (confirmed by user's successful test)
tube_i2c = create_i2c(board.GP3, board.GP2)

# K155ID1 decimal digit -> driver output number.
# This is the user's confirmed digit mapping.
DIGIT_TO_OUTPUT = (8, 2, 3, 7, 6, 4, 5, 1, 0, 9)

# PCA9535 local output pins mapped to K155ID1 A, B, C, D.
# Bus 2 local IO1..IO16 correspond to physical IO17..IO32.
BUS1_BULBS = {
    1: (4, 2, 1, 3),
    2: (8, 6, 5, 7),
    3: (12, 10, 9, 11),
    4: (16, 14, 13, 15),
}
BUS2_BULBS = {
    5: (3, 1, 2, 4),
    6: (7, 5, 6, 8),
    7: (11, 9, 10, 12),
    8: (15, 13, 14, 16),
}

# LOCKED DOT MAPPING: physical bulb number -> K155ID1 raw output.
# This is the user-confirmed mapping from the standalone diagnostic.
# All modes supply physical bulb positions; dot_output_for_tube() is the
# only conversion from a physical position to a K155 raw output.
LEFT_DOT_OUTPUT = {
    1: 0, 2: 1, 3: 5, 4: 4,
    5: 6, 6: 7, 7: 3, 8: 2,
}
RIGHT_DOT_OUTPUT = {
    1: 8, 2: 0, 3: 1, 4: 5,
    5: 4, 6: 6, 7: 7, 8: 3,
}

# The normal clock's colon alternates RHD tubes 3 and 6. Resolve their raw K155
# codes once so the 4 ms colon service does no dictionary or range work.
RHD_COLON_TUBES = (3, 6)
RHD_COLON_RAW = (RIGHT_DOT_OUTPUT[3], RIGHT_DOT_OUTPUT[6])

# Dot GPIO tuples are defined and initialised immediately after core imports.


# ============================================================================
# GENERAL HELPERS
# ============================================================================

def log(*parts):
    print(*parts)


watchdog_active = False


def start_watchdog():
    global watchdog_active
    if not WATCHDOG_ENABLED:
        log("[WATCHDOG] Disabled by configuration.")
        return
    try:
        from watchdog import WatchDogMode
        wd = microcontroller.watchdog
        wd.timeout = WATCHDOG_TIMEOUT_SECONDS
        wd.mode = WatchDogMode.RESET
        watchdog_active = True
        log("[WATCHDOG] Armed: {} s hardware reset timeout.".format(WATCHDOG_TIMEOUT_SECONDS))
    except Exception as error:
        log("[WATCHDOG] Could not arm watchdog:", repr(error))


def feed_watchdog():
    if watchdog_active:
        try:
            microcontroller.watchdog.feed()
        except Exception:
            pass


def stop_watchdog():
    global watchdog_active
    if watchdog_active:
        try:
            microcontroller.watchdog.deinit()
        except Exception:
            pass
        watchdog_active = False


# CircuitPython monotonic() is a float and gradually loses millisecond
# resolution during multi-hour uptime. Use wrapping supervisor ticks and
# accumulate their differences into an unbounded integer millisecond count.
_TICKS_PERIOD = 1 << 29
_TICKS_MAX = _TICKS_PERIOD - 1
_TICKS_HALFPERIOD = _TICKS_PERIOD // 2


def ticks_diff(ticks1, ticks2):
    """Wrap-safe signed difference for supervisor.ticks_ms()."""
    diff = (ticks1 - ticks2) & _TICKS_MAX
    return ((diff + _TICKS_HALFPERIOD) & _TICKS_MAX) - _TICKS_HALFPERIOD


_tick_last = supervisor.ticks_ms()
_tick_elapsed_ms = 0


def monotonic_ms():
    global _tick_last, _tick_elapsed_ms
    current = supervisor.ticks_ms()
    delta = ticks_diff(current, _tick_last)
    _tick_last = current
    if delta > 0:
        _tick_elapsed_ms += delta
    return _tick_elapsed_ms


def bcd_to_int(value):
    return ((value >> 4) * 10) + (value & 0x0F)


def int_to_bcd(value):
    return ((value // 10) << 4) | (value % 10)


def valid_bcd(value):
    return ((value & 0x0F) <= 9 and ((value >> 4) & 0x0F) <= 9)


def fmt_dt(dt):
    return "{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(
        dt[0], dt[1], dt[2], dt[3], dt[4], dt[5])


def date_key(year, month, day):
    return (year * 10000) + (month * 100) + day


def days_in_month(year, month):
    if month == 2:
        leap = (year % 4 == 0 and (year % 100 != 0 or year % 400 == 0))
        return 29 if leap else 28
    if month in (4, 6, 9, 11):
        return 30
    return 31


def days_before_year(year):
    y = year - 1
    return y * 365 + y // 4 - y // 100 + y // 400


def date_ordinal(year, month, day):
    total = days_before_year(year)
    for m in range(1, month):
        total += days_in_month(year, m)
    return total + day


def weekday_sunday0(year, month, day):
    # Sakamoto algorithm: Sunday=0 ... Saturday=6.
    offsets = (0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4)
    y = year
    if month < 3:
        y -= 1
    return (y + y // 4 - y // 100 + y // 400 + offsets[month - 1] + day) % 7


def iso_weekday(year, month, day):
    return ((weekday_sunday0(year, month, day) + 6) % 7) + 1


def day_of_year(year, month, day):
    return date_ordinal(year, month, day) - date_ordinal(year, 1, 1) + 1


def iso_weeks_in_year(year):
    jan1 = iso_weekday(year, 1, 1)
    leap = (year % 4 == 0 and (year % 100 != 0 or year % 400 == 0))
    return 53 if (jan1 == 4 or (jan1 == 3 and leap)) else 52


def iso_calendar_week(year, month, day):
    doy = day_of_year(year, month, day)
    wd = iso_weekday(year, month, day)
    week = (doy - wd + 10) // 7
    if week < 1:
        return iso_weeks_in_year(year - 1)
    weeks_this_year = iso_weeks_in_year(year)
    if week > weeks_this_year:
        return 1
    return week


def load_days_between_dates():
    """Load optional date intervals from settings.toml using safe JSON parsing."""
    raw = os.getenv("DAYS_BETWEEN_DATES")
    if not raw:
        return list(DAYS_BETWEEN_DATES)
    try:
        entries = json.loads(raw)
    except Exception as error:
        log("[DATE] Invalid DAYS_BETWEEN_DATES JSON:", repr(error))
        return list(DAYS_BETWEEN_DATES)
    if not isinstance(entries, list):
        log("[DATE] DAYS_BETWEEN_DATES must be a JSON list; ignoring it.")
        return list(DAYS_BETWEEN_DATES)

    validated = []
    for index, entry in enumerate(entries):
        try:
            if not isinstance(entry, list) or len(entry) != 5:
                raise ValueError("expected [date1, date2, seconds, alignment, label]")
            dates = []
            for date_value in entry[:2]:
                if date_value is None:
                    dates.append(None)
                else:
                    if (not isinstance(date_value, list) or len(date_value) != 3 or
                            not all(isinstance(v, int) for v in date_value)):
                        raise ValueError("dates must be null or [year, month, day]")
                    y, m, d = date_value
                    if not (2000 <= y <= 2099 and 1 <= m <= 12 and 1 <= d <= days_in_month(y, m)):
                        raise ValueError("date is outside supported range or invalid")
                    dates.append(tuple(date_value))
            duration = float(entry[2])
            if duration < 0 or duration > 3600:
                raise ValueError("display seconds must be between 0 and 3600")
            alignment = entry[3]
            if alignment not in ("L", "R"):
                raise ValueError("alignment must be L or R")
            label = str(entry[4])
            validated.append((dates[0], dates[1], duration, alignment, label))
        except Exception as error:
            log("[DATE] Ignoring DAYS_BETWEEN_DATES item", index, repr(error))
    log("[DATE] Loaded", len(validated), "date interval(s).")
    return validated


def utc_tuple_from_epoch(epoch_seconds):
    """Convert Unix UTC seconds to (Y, M, D, h, m, s) without gmtime().

    CircuitPython documents localtime()/mktime(), but gmtime() is not part
    of the documented common API on every build, so this conversion is local.
    """
    days = epoch_seconds // 86400
    seconds_in_day = epoch_seconds % 86400
    year = 1970
    while True:
        leap = (year % 4 == 0 and (year % 100 != 0 or year % 400 == 0))
        days_this_year = 366 if leap else 365
        if days < days_this_year:
            break
        days -= days_this_year
        year += 1
    month = 1
    while days >= days_in_month(year, month):
        days -= days_in_month(year, month)
        month += 1
    day = days + 1
    hour = seconds_in_day // 3600
    minute = (seconds_in_day % 3600) // 60
    second = seconds_in_day % 60
    return (year, month, day, hour, minute, second)


def k155_bits(output_number):
    """Return K155 A/B/C/D logic bits. None means blank code 1111."""
    if output_number is None:
        return (1, 1, 1, 1)
    if type(output_number) is not int or not 0 <= output_number <= 9:
        raise ValueError("K155 output must be an integer 0..9 or None")
    return (
        output_number & 1,
        (output_number >> 1) & 1,
        (output_number >> 2) & 1,
        (output_number >> 3) & 1,
    )


DAYS_BETWEEN_DATES = load_days_between_dates()


# ============================================================================
# PICO 2 W - EC11 ROTARY ENCODER POSITION TEST
# Exact GP4/GP5 RP2350 input-enable workaround and state machine supplied
# by the user. Keep this sampling/state-machine logic unchanged.
# ============================================================================

s1 = digitalio.DigitalInOut(board.GP4)
s1.switch_to_input(pull=digitalio.Pull.UP)

s2 = digitalio.DigitalInOut(board.GP5)
s2.switch_to_input(pull=digitalio.Pull.UP)

# ------------------------------------------------------------
# RP2350 PADS_BANK0 REGISTERS
# ------------------------------------------------------------

PADS_BASE = 0x40038000

pads = memorymap.AddressRange(
    start=PADS_BASE,
    length=0xC4
)

# RP2350 SIO registers used by the independent RHD colon multiplexer.
SIO_BASE = 0xD0000000
SIO_GPIO_OUT_OFFSET = 0x10
SIO_GPIO_OUT_XOR_OFFSET = 0x28
SIO_RANGE = memorymap.AddressRange(
    start=SIO_BASE,
    length=SIO_GPIO_OUT_XOR_OFFSET + 4,
)
RIGHT_DOT_GPIO_MASK = sum(1 << gpio for gpio in RIGHT_DOT_GPIO)

IE = 1 << 6
# These additional RP2350 pad bits are from the user's other clock build
# in which GP4/GP5 rotation was confirmed to work. They configure the pads
# once at startup; the per-sample enable/read/disable sequence below remains
# exactly the standalone test sequence.
PAD_PUE = 1 << 3
PAD_PDE = 1 << 2
PAD_SCHMITT = 1 << 1
PAD_ISO = 1 << 8

GP4_OFFSET = 4 + (4 * 4)
GP5_OFFSET = 4 + (5 * 4)


def read_pad(offset):

    return int.from_bytes(
        pads[offset:offset + 4],
        "little"
    )


def write_pad(offset, value):

    pads[offset:offset + 4] = value.to_bytes(
        4,
        "little"
    )


_pad_ie_bytes = {}


def set_input_enable(offset, enabled):
    # Hot path: runs 4x per 1 ms loop pass. Only the IE bit ever differs, so the
    # two register images are built once (configure_encoder_pads) and written
    # as-is: no read-modify-write and no per-call allocation.
    pads[offset:offset + 4] = _pad_ie_bytes[offset][1 if enabled else 0]


def configure_encoder_pads():
    """Apply the pad electrical configuration from the user's working clock."""
    for offset in (GP4_OFFSET, GP5_OFFSET):
        reg = read_pad(offset)
        reg |= IE
        reg |= PAD_PUE
        reg &= ~PAD_PDE
        reg &= ~PAD_SCHMITT
        reg &= ~PAD_ISO
        write_pad(offset, reg)
    # Build the two register images once: IE off between samples, IE on to sample.
    for offset in (GP4_OFFSET, GP5_OFFSET):
        off_value = read_pad(offset) & ~IE
        _pad_ie_bytes[offset] = (off_value.to_bytes(4, "little"),
                                 (off_value | IE).to_bytes(4, "little"))
    # Match the standalone test: input buffers disabled between samples.
    set_input_enable(GP4_OFFSET, False)
    set_input_enable(GP5_OFFSET, False)


# Configure the RP2350 pads once before entering the main loop.
configure_encoder_pads()


# ------------------------------------------------------------
# ORIGINAL ENCODER LOGIC
# ------------------------------------------------------------

RESTING = 3  # 11

position = 0
direction = 0
waiting_for_rest = False
# Detent acceptance uses wrap-safe integer ticks, NOT time.monotonic(): that
# float loses resolution within days of uptime and would break the 25 ms test.
last_count_ticks = (supervisor.ticks_ms() - 1000) & _TICKS_MAX

# Timing information is used only to keep slower clock/I2C work away from
# signal transitions; it is not part of the proven detent state machine.
last_encoder_raw_state = None
last_encoder_edge_time = 0



# ============================================================================
# BUTTON AND BUZZER
# ============================================================================

button = keypad.Keys(
    pins=(board.GP6,),
    value_when_pressed=False,
    pull=True,
    interval=0.010,          # 10 ms sample interval.
    max_events=32,           # Queue multiple clicks without losing events.
    debounce_threshold=2,    # Require two consistent samples (about 20 ms) to reject contact bounce.
)

buzzer = digitalio.DigitalInOut(board.GP11)
buzzer.switch_to_output(value=True)  # Active LOW: HIGH is OFF.


# ============================================================================
# DOT-DRIVER GPIO CONTROL — EXACT STANDALONE-TEST WRITE/BLANK LOGIC
# ============================================================================

# The standalone test uses a long 0.3 s blank dwell to make each diagnostic
# selection easy to observe. In the live clock, use a short 3 ms break-before-
# make interval so the colon does not visibly disappear for 0.3 s every second.
DOT_TRANSITION_BLANK_SECONDS = 0.003
DOT_STATE_UNKNOWN = -1
DOT_BLANK_BITS = (1, 1, 1, 1)

# Command-state shadows. These record what firmware has commanded; they are
# NOT treated as electrical GPIO readback or as proof of physical tube current.
last_left_dot_output = None
last_right_dot_output = None

# The normal clock uses only the RHD decoder. It alternates tubes 3 and 6
# every 4 ms (125 Hz per position), creating a visually continuous colon.
rhd_colon_mux_enabled = False
rhd_colon_mux_tube = None
rhd_colon_mux_last_slot = None


def write_raw_output(pins, output_number):
    """
    A = bit 0
    B = bit 1
    C = bit 2
    D = bit 3
    """

    for bit in range(4):

        pins[bit].value = bool(
            (output_number >> bit) & 1
        )


def blank_bank(pins):
    """
    Raw code 15 = 1111.
    K155ID1 invalid BCD input, all numeral outputs disabled.
    """

    for pin in pins:
        pin.value = True


def blank_all():
    global rhd_colon_mux_enabled, rhd_colon_mux_tube, rhd_colon_mux_last_slot
    global last_left_dot_output, last_right_dot_output
    global last_left_dot_tube, last_right_dot_tube

    rhd_colon_mux_enabled = False
    rhd_colon_mux_tube = None
    rhd_colon_mux_last_slot = None
    blank_bank(left_dot_pins)
    blank_bank(right_dot_pins)
    last_left_dot_output = None
    last_right_dot_output = None
    last_left_dot_tube = None
    last_right_dot_tube = None


def blank_dot_banks(blank_left=True, blank_right=True):
    """Use the standalone blank_bank() implementation for selected banks."""
    global last_left_dot_output, last_right_dot_output
    if blank_left:
        blank_bank(left_dot_pins)
        last_left_dot_output = None
    if blank_right:
        blank_bank(right_dot_pins)
        last_right_dot_output = None


def apply_dot_codes(left_output=None, right_output=None,
                    update_left=True, update_right=True):
    """Apply dot codes only after the relevant banks have been commanded blank."""
    global last_left_dot_output, last_right_dot_output

    if update_left:
        if last_left_dot_output is not None:
            raise RuntimeError("LHD make interlock refused: blank_bank() was not called")
        if left_output is not None:
            write_raw_output(left_dot_pins, left_output)
            last_left_dot_output = left_output

    if update_right:
        if last_right_dot_output is not None:
            raise RuntimeError("RHD make interlock refused: blank_bank() was not called")
        if right_output is not None:
            write_raw_output(right_dot_pins, right_output)
            last_right_dot_output = right_output


def dot_output_for_tube(side, tube):
    """Resolve a physical bulb position through the locked user-confirmed map."""
    if tube is None:
        return None
    if not 1 <= tube <= 8:
        raise ValueError("Dot tube position must be 1..8 or None")
    if side == "L":
        return LEFT_DOT_OUTPUT[tube]
    if side == "R":
        return RIGHT_DOT_OUTPUT[tube]
    raise ValueError("Dot side must be 'L' or 'R'")


def set_rhd_colon_mux(enabled):
    """Enable/disable the fast RHD-only tube-3/tube-6 colon multiplex."""
    global rhd_colon_mux_enabled, rhd_colon_mux_tube, rhd_colon_mux_last_slot
    global last_right_dot_output, last_right_dot_tube

    enabled = bool(enabled)
    if enabled == rhd_colon_mux_enabled:
        return

    # Stop the old RHD selection before changing display modes. The normal
    # frame renderer will establish any fixed RHD dot needed by other modes.
    blank_bank(right_dot_pins)
    last_right_dot_output = None
    last_right_dot_tube = None
    rhd_colon_mux_tube = None
    rhd_colon_mux_last_slot = None
    rhd_colon_mux_enabled = enabled
    if enabled:
        log("[COLON] RHD tube-3/tube-6 multiplex enabled at 125 Hz per dot.")
    else:
        log("[COLON] RHD colon multiplex disabled; fixed-dot modes may take control.")


_rhd_desired_bits_cache = {}


def write_rhd_raw_output_atomic(output_number):
    """Atomically set the four non-contiguous RHD GPIO outputs on RP2350."""
    if type(output_number) is not int or not 0 <= output_number <= 15:
        raise ValueError("RHD K155 raw code must be an integer from 0 to 15")

    desired_gpio_bits = _rhd_desired_bits_cache.get(output_number)
    if desired_gpio_bits is None:
        desired_gpio_bits = 0
        for bit, gpio_number in enumerate(RIGHT_DOT_GPIO):
            if (output_number >> bit) & 1:
                desired_gpio_bits |= 1 << gpio_number
        _rhd_desired_bits_cache[output_number] = desired_gpio_bits

    current_gpio_bits = int.from_bytes(
        SIO_RANGE[SIO_GPIO_OUT_OFFSET:SIO_GPIO_OUT_OFFSET + 4],
        "little",
    )
    toggle_mask = (current_gpio_bits ^ desired_gpio_bits) & RIGHT_DOT_GPIO_MASK
    if toggle_mask:
        SIO_RANGE[SIO_GPIO_OUT_XOR_OFFSET:SIO_GPIO_OUT_XOR_OFFSET + 4] = (
            toggle_mask.to_bytes(4, "little")
        )


colon_keepalive_render_safe = False


def service_rhd_colon_mux(now, force=False):
    """Refresh RHD colon positions via one atomic RP2350 GPIO update."""
    global rhd_colon_mux_tube, rhd_colon_mux_last_slot
    global last_right_dot_output, last_right_dot_tube

    if not rhd_colon_mux_enabled or (render_pending and not force):
        return
    # The slot comes from raw supervisor ticks (always a small int, so no heap
    # allocation, and always fresh even after slow I2C work). The caller's
    # `now` is intentionally ignored.

    # Both colon positions must remain numeral-blank, and no other fixed dot
    # request may be active while the multiplex owns the RHD GPIO bank.
    if (wanted_left_dot is not None or wanted_right_dot is not None or
            wanted_digits[2] is not None or wanted_digits[5] is not None):
        set_rhd_colon_mux(False)
        return

    slot = (supervisor.ticks_ms() // RHD_COLON_MUX_INTERVAL_MS) & 1
    tube = RHD_COLON_TUBES[slot]
    raw_output = RHD_COLON_RAW[slot]
    # A normal clock frame update can temporarily blank the RHD bank inside
    # render_pending_frame(). Re-write the active slot even if the time slot
    # has not changed when the renderer's command shadow is now blank.
    if (slot == rhd_colon_mux_last_slot and
            last_right_dot_tube == tube and
            last_right_dot_output == raw_output):
        return

    # RP2350 SIO XOR changes all four RHD decoder inputs in one atomic write.
    # This avoids passing through intermediate valid K155 codes while the
    # colon alternates; no I2C or frame-render work occurs in this function.
    write_rhd_raw_output_atomic(raw_output)
    rhd_colon_mux_tube = tube
    rhd_colon_mux_last_slot = slot
    last_right_dot_tube = tube
    last_right_dot_output = raw_output


def colon_keepalive():
    """Keep the colon multiplex running DURING slow I2C work.

    Every I2C transaction/wait calls this, so the two colon dots keep
    alternating every 4 ms instead of freezing on one dot for the whole I2C
    burst (RTC read, digit render, audit) - that freeze was the flicker.
    GPIO only; no I2C, so it is safe to call from inside I2C helpers.
    """
    if not rhd_colon_mux_enabled or not tube_hardware_ready:
        return
    if render_pending and not colon_keepalive_render_safe:
        return
    try:
        service_rhd_colon_mux(0, True)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Brightness: software PWM of the K155ID1 blank code (OUTPUT register all-ones
# = every tube dark). 100 Hz, 10 levels. The phase comes straight from the
# free-running millisecond tick, so it never depends on the render/encoder
# state and nothing is allocated. At 100 % this is skipped entirely.
# ---------------------------------------------------------------------------
PWM_NVM_OFFSET = 64
pwm_on_ms = 10       # lit milliseconds per 10 ms period (1..10)
pwm_state = None     # what the chips were last told: 1 lit, 0 dark, None unknown
pwm_fail = 0
pwm_retry_ms = 0
pwm_save_at = None
pwm_tick = -1
_pwm_buf = bytearray((OUTPUT_REG, 0xFF, 0xFF))
_PWM_OFF = bytes((OUTPUT_REG, 0xFF, 0xFF))


def _pwm_write(on):
    global pwm_state, pwm_fail, pwm_retry_ms
    bus = tube_i2c
    if not bus.try_lock():
        return  # another transaction is in progress; try again next tick
    try:
        if on:
            word = last_bus1_word
            if word is None:
                word = 0xFFFF
            _pwm_buf[1] = word & 0xFF
            _pwm_buf[2] = word >> 8
            bus.writeto(BUS1, _pwm_buf)
            word = last_bus2_word
            if word is None:
                word = 0xFFFF
            _pwm_buf[1] = word & 0xFF
            _pwm_buf[2] = word >> 8
            bus.writeto(BUS2, _pwm_buf)
        else:
            bus.writeto(BUS1, _PWM_OFF)
            bus.writeto(BUS2, _PWM_OFF)
    except Exception as error:
        pwm_state = None
        pwm_fail += 1
        _i2c_note_failure(bus, "pwm", error)
        if pwm_fail >= 3:
            pwm_retry_ms = monotonic_ms() + 1000
        return
    finally:
        bus.unlock()
    pwm_state = 1 if on else 0
    pwm_fail = 0


def pwm_service():
    if not tube_hardware_ready:
        return
    if pwm_fail >= 3 and monotonic_ms() < pwm_retry_ms:
        return
    want = 1 if (alarm_ring_active or supervisor.ticks_ms() % 10 < pwm_on_ms) else 0
    if want != pwm_state:
        _pwm_write(want)


def pwm_force_on():
    """Light the tubes with the last rendered frame (used before the audit)."""
    if pwm_on_ms < 10 and pwm_state != 1 and tube_hardware_ready:
        _pwm_write(1)


def change_brightness(direction):
    global pwm_on_ms, pwm_save_at
    level = pwm_on_ms + (1 if direction > 0 else -1)
    if level < 1:
        level = 1
    elif level > 10:
        level = 10
    if level != pwm_on_ms:
        pwm_on_ms = level
        pwm_save_at = monotonic_ms() + 5000
        log("[BRIGHTNESS] level {}/10".format(level))


def pwm_load():
    global pwm_on_ms
    try:
        raw = bytes(microcontroller.nvm[PWM_NVM_OFFSET:PWM_NVM_OFFSET + 4])
        if raw[0:2] == b"PW" and 1 <= raw[2] <= 10 and raw[3] == raw[2] ^ 0xA5:
            pwm_on_ms = raw[2]
    except Exception as error:
        log("[BRIGHTNESS] load failed:", repr(error))


def service_pwm_save(now):
    """Save the level once, 5 s after the knob stops (flash write stalls ~50 ms)."""
    global pwm_save_at
    if pwm_save_at is None or now < pwm_save_at:
        return
    pwm_save_at = None
    try:
        record = bytes((0x50, 0x57, pwm_on_ms, pwm_on_ms ^ 0xA5))
        if bytes(microcontroller.nvm[PWM_NVM_OFFSET:PWM_NVM_OFFSET + 4]) != record:
            microcontroller.nvm[PWM_NVM_OFFSET:PWM_NVM_OFFSET + 4] = record
            log("[BRIGHTNESS] level {}/10 saved; it will be restored at power-up.".format(pwm_on_ms))
    except Exception as error:
        log("[BRIGHTNESS] save failed:", repr(error))


def colon_sleep(seconds):
    """time.sleep() in 1 ms steps that keeps the colon multiplex alive."""
    global pwm_tick
    steps = int(seconds * 1000)
    if steps < 1:
        steps = 1
    for _ in range(steps):
        if pwm_on_ms < 10 or pwm_state != 1:
            # Wait for the next millisecond tick (same duration as the sleep).
            # Comparing with the last SERVICED tick means a slow I2C edge does
            # not cost an extra tick, so every tick of the period is served.
            # Tiny sleeps, not a bare busy loop (keeps background tasks serviced).
            while supervisor.ticks_ms() == pwm_tick:
                time.sleep(0.0002)
            pwm_tick = supervisor.ticks_ms()
            pwm_service()
        else:
            time.sleep(0.001)
        colon_keepalive()


def validate_dot_mappings():
    """Fail at startup unless the exact user-confirmed maps and wiring remain."""
    expected_left_gpio = (18, 16, 17, 19)
    expected_right_gpio = (13, 15, 14, 12)
    expected_left = {1: 0, 2: 1, 3: 5, 4: 4, 5: 6, 6: 7, 7: 3, 8: 2}
    expected_right = {1: 8, 2: 0, 3: 1, 4: 5, 5: 4, 6: 6, 7: 7, 8: 3}

    if LEFT_DOT_GPIO != expected_left_gpio:
        raise RuntimeError("LHD GPIO wiring differs from the locked wiring")
    if RIGHT_DOT_GPIO != expected_right_gpio:
        raise RuntimeError("RHD GPIO wiring differs from the locked wiring")
    if LEFT_DOT_OUTPUT != expected_left:
        raise RuntimeError("LHD mapping differs from the exact confirmed mapping")
    if RIGHT_DOT_OUTPUT != expected_right:
        raise RuntimeError("RHD mapping differs from the exact confirmed mapping")

    dot_gpios = list(LEFT_DOT_GPIO) + list(RIGHT_DOT_GPIO)
    if len(set(dot_gpios)) != 8:
        raise RuntimeError("Direct-dot GPIO assignments contain duplicates")
    reserved_gpios = {0, 1, 2, 3, 4, 5, 6, 11}
    if set(dot_gpios) & reserved_gpios:
        raise RuntimeError("A direct-dot GPIO conflicts with I2C, encoder, button or buzzer wiring")

    expected_bulbs = set(range(1, 9))
    for side, mapping in (("LHD", LEFT_DOT_OUTPUT), ("RHD", RIGHT_DOT_OUTPUT)):
        if set(mapping) != expected_bulbs:
            raise ValueError("{} dot map must contain bulbs 1..8 exactly".format(side))
        outputs = list(mapping.values())
        if any(type(value) is not int or not 0 <= value <= 9 for value in outputs):
            raise ValueError("{} dot outputs must be integer K155 codes 0..9".format(side))
        if len(set(outputs)) != 8:
            raise ValueError("{} dot map contains duplicate K155 outputs".format(side))

    log("[DOT MAP] LHD bulb 1..8 ->", [LEFT_DOT_OUTPUT[i] for i in range(1, 9)])
    log("[DOT MAP] RHD bulb 1..8 ->", [RIGHT_DOT_OUTPUT[i] for i in range(1, 9)])
    log("[DOT MAP] LHD bulb 6 MUST be raw 7 / A-B-C-D 1110 on GP18/16/17/19.")
    log("[DOT MAP] Exact GPIO tuples and both physical-bulb maps verified.")


def validate_digit_mappings():
    """Validate the preserved numeral BCD map and every PCA9535 pin group."""
    expected_digit_outputs = (8, 2, 3, 7, 6, 4, 5, 1, 0, 9)
    if DIGIT_TO_OUTPUT != expected_digit_outputs:
        raise RuntimeError("The confirmed numeral digit-to-K155 map has changed")
    if set(BUS1_BULBS) != {1, 2, 3, 4}:
        raise RuntimeError("BUS1 must map physical tubes 1..4")
    if set(BUS2_BULBS) != {5, 6, 7, 8}:
        raise RuntimeError("BUS2 must map physical tubes 5..8")
    for address, mapping in ((BUS1, BUS1_BULBS), (BUS2, BUS2_BULBS)):
        used = []
        for tube, pins in mapping.items():
            if len(pins) != 4 or any(type(pin) is not int or not 1 <= pin <= 16 for pin in pins):
                raise RuntimeError("Tube {} at PCA 0x{:02X} has invalid A/B/C/D pin map".format(
                    tube, address))
            if len(set(pins)) != 4:
                raise RuntimeError("Tube {} repeats a PCA9535 pin".format(tube))
            ports = {0 if pin <= 8 else 1 for pin in pins}
            if len(ports) != 1:
                raise RuntimeError("Tube {} BCD inputs span two PCA9535 port bytes".format(tube))
            used.extend(pins)
        if sorted(used) != list(range(1, 17)):
            raise RuntimeError("PCA9535 0x{:02X} pin map must use IO1..IO16 exactly once".format(
                address))
    if BUS1 == BUS2:
        raise RuntimeError("PCA9535 addresses must be distinct")
    log("[DIGIT MAP] Confirmed numeral map and all 32 PCA9535 A/B/C/D connections verified.")

# ============================================================================
# I2C HELPERS AND RECOVERY STATE
# ============================================================================

I2C_FAILURES_BEFORE_RECOVERY = 3
I2C_RECOVERY_INITIAL_DELAY_MS = 1000
I2C_RECOVERY_MAX_DELAY_MS = 60000
_i2c_recovery_in_progress = None
_i2c_bus_health = {
    "rtc": {"failures": 0, "success_streak": 0,
            "pending": False, "attempts": 0, "next_ms": 0},
    "tube": {"failures": 0, "success_streak": 0,
             "pending": False, "attempts": 0, "next_ms": 0},
}


def _i2c_bus_name(bus):
    if bus is rtc_i2c:
        return "rtc"
    if bus is tube_i2c:
        return "tube"
    return None


def _i2c_note_success(bus):
    key = _i2c_bus_name(bus)
    if key is None:
        return
    state = _i2c_bus_health[key]
    state["success_streak"] += 1
    # Require several consecutive successful transactions before clearing a
    # fault streak. A single success to another address is not enough proof.
    if state["success_streak"] >= 4 and _i2c_recovery_in_progress != key:
        state["failures"] = 0
        state["pending"] = False
        state["attempts"] = 0


def _i2c_note_failure(bus, operation, error):
    key = _i2c_bus_name(bus)
    if key is None or _i2c_recovery_in_progress == key:
        return
    state = _i2c_bus_health[key]
    state["failures"] += 1
    state["success_streak"] = 0
    if state["failures"] >= I2C_FAILURES_BEFORE_RECOVERY:
        if not state["pending"]:
            state["pending"] = True
            state["next_ms"] = monotonic_ms() + I2C_RECOVERY_INITIAL_DELAY_MS
            log("[I2C RECOVERY] {} bus queued after {} consecutive failed operations ({}): {}".format(
                key, state["failures"], operation, repr(error)))


def schedule_i2c_recovery(key, reason, delay_ms=I2C_RECOVERY_INITIAL_DELAY_MS):
    if key not in _i2c_bus_health:
        raise ValueError("Unknown I2C bus recovery key")
    state = _i2c_bus_health[key]
    state["pending"] = True
    state["failures"] = max(state["failures"], I2C_FAILURES_BEFORE_RECOVERY)
    state["success_streak"] = 0
    state["next_ms"] = monotonic_ms() + delay_ms
    log("[I2C RECOVERY] {} bus scheduled: {}".format(key, reason))


def acquire_i2c_lock(bus, operation):
    """Acquire an I2C bus lock or fail instead of waiting forever."""
    deadline = monotonic_ms() + int(I2C_LOCK_TIMEOUT_SECONDS * 1000)
    while not bus.try_lock():
        if monotonic_ms() >= deadline:
            raise TimeoutError("I2C lock timeout during {} after {:.0f} ms".format(
                operation, I2C_LOCK_TIMEOUT_SECONDS * 1000))
        colon_sleep(0.001)


def i2c_scan(bus):
    operation = "scan"
    locked = False
    try:
        acquire_i2c_lock(bus, operation)
        locked = True
        result = bus.scan()
        colon_keepalive()
        _i2c_note_success(bus)
        return result
    except Exception as error:
        _i2c_note_failure(bus, operation, error)
        raise
    finally:
        if locked:
            bus.unlock()


def i2c_write(bus, address, data, attempts=3):
    last_error = None
    operation = "write to 0x{:02X}".format(address)
    for attempt in range(attempts):
        locked = False
        try:
            acquire_i2c_lock(bus, operation)
            locked = True
            bus.writeto(address, data)
            colon_keepalive()
            _i2c_note_success(bus)
            return
        except Exception as error:
            last_error = error
        finally:
            if locked:
                bus.unlock()
        if attempt + 1 < attempts:
            colon_sleep(0.01)
    _i2c_note_failure(bus, operation, last_error)
    raise OSError("I2C write failed at 0x{:02X}: {}".format(address, repr(last_error)))


def i2c_write_then_read(bus, address, prefix, result, attempts=3):
    last_error = None
    operation = "write/read at 0x{:02X}".format(address)
    for attempt in range(attempts):
        locked = False
        try:
            acquire_i2c_lock(bus, operation)
            locked = True
            bus.writeto_then_readfrom(address, prefix, result)
            colon_keepalive()
            _i2c_note_success(bus)
            return
        except Exception as error:
            last_error = error
        finally:
            if locked:
                bus.unlock()
        if attempt + 1 < attempts:
            colon_sleep(0.01)
    _i2c_note_failure(bus, operation, last_error)
    raise OSError("I2C write/read failed at 0x{:02X}: {}".format(
        address, repr(last_error)))


def i2c_write_once(bus, address, data):
    """Single bounded transaction for recovery paths (no nested retry loops)."""
    feed_watchdog()
    locked = False
    try:
        acquire_i2c_lock(bus, "recovery write to 0x{:02X}".format(address))
        locked = True
        bus.writeto(address, data)
    finally:
        if locked:
            bus.unlock()


def i2c_write_then_read_once(bus, address, prefix, result):
    """Single bounded read transaction for recovery paths."""
    feed_watchdog()
    locked = False
    try:
        acquire_i2c_lock(bus, "recovery write/read at 0x{:02X}".format(address))
        locked = True
        bus.writeto_then_readfrom(address, prefix, result)
    finally:
        if locked:
            bus.unlock()


def read_pca_word_once(bus, address, register):
    result = bytearray(2)
    i2c_write_then_read_once(bus, address, bytes((register,)), result)
    return result[0] | (result[1] << 8)


def service_i2c_recovery(now):
    """Recreate a persistently faulty I2C controller and restore safe outputs.

    Recovery is scheduled outside the EC11 detent guard. The encoder sampler
    itself is untouched. Tube-bus recovery preloads both PCA9535s HIGH before
    setting their pins to outputs, then queues the still-requested display frame.
    """
    global rtc_i2c, tube_i2c, _i2c_recovery_in_progress
    global cached_datetime, last_rtc_poll, rtc_next_retry_ms
    global last_bus1_word, last_bus2_word, last_left_dot_tube, last_right_dot_tube
    global last_left_dot_output, last_right_dot_output, render_pending
    global render_retry_after_ms, last_hardware_audit_ms, tube_hardware_ready
    global rhd_colon_mux_enabled, rhd_colon_mux_tube, rhd_colon_mux_last_slot
    global pwm_state

    for key in ("tube", "rtc"):
        state = _i2c_bus_health[key]
        if not state["pending"] or now < state["next_ms"]:
            continue

        state["pending"] = False
        _i2c_recovery_in_progress = key
        try:
            if key == "tube":
                # Inhibit display writes until both PCA9535 devices have been
                # reinitialised and their blank state has been verified.
                tube_hardware_ready = False
                # Keep the independent dot drivers off during PCA controller reset.
                was_mux_enabled = rhd_colon_mux_enabled
                blank_bank(left_dot_pins)
                blank_bank(right_dot_pins)
                last_left_dot_output = None
                last_right_dot_output = None
                last_left_dot_tube = None
                last_right_dot_tube = None
                rhd_colon_mux_tube = None
                rhd_colon_mux_last_slot = None

                old_bus = tube_i2c
                try:
                    old_bus.deinit()
                except Exception as deinit_error:
                    log("[I2C RECOVERY] Tube bus deinit warning:", repr(deinit_error))
                clear_i2c_bus(board.GP3, board.GP2)
                tube_i2c = busio.I2C(board.GP3, board.GP2, frequency=100000)

                # Recovery-specific one-shot sequence keeps the entire attempt
                # bounded. Latches are preloaded before output direction enables.
                for address in (BUS1, BUS2):
                    i2c_write_once(tube_i2c, address,
                                   bytes((OUTPUT_REG, 0xFF, 0xFF)))
                for address in (BUS1, BUS2):
                    i2c_write_once(tube_i2c, address,
                                   bytes((POLARITY_REG, 0x00, 0x00)))
                for address in (BUS1, BUS2):
                    i2c_write_once(tube_i2c, address,
                                   bytes((CONFIG_REG, 0x00, 0x00)))
                for address in (BUS1, BUS2):
                    i2c_write_once(tube_i2c, address,
                                   bytes((OUTPUT_REG, 0xFF, 0xFF)))

                for address in (BUS1, BUS2):
                    config = read_pca_word_once(tube_i2c, address, CONFIG_REG)
                    polarity = read_pca_word_once(tube_i2c, address, POLARITY_REG)
                    output = read_pca_word_once(tube_i2c, address, OUTPUT_REG)
                    port0_buffer = bytearray(1)
                    i2c_write_then_read_once(tube_i2c, address, b"\x00", port0_buffer)
                    # Read port 1 separately; PCA9535 input registers are 0x00/0x01.
                    port0 = port0_buffer[0]
                    port1 = bytearray(1)
                    i2c_write_then_read_once(tube_i2c, address, b"\x01", port1)
                    pin_word = port0 | (port1[0] << 8)
                    if config != 0x0000 or polarity != 0x0000 or output != 0xFFFF or pin_word != 0xFFFF:
                        raise RuntimeError(
                            "PCA 0x{:02X} recovery verify failed: CFG={:04X} POL={:04X} OUT={:04X} PINS={:04X}".format(
                                address, config, polarity, output, pin_word))

                last_bus1_word = 0xFFFF
                last_bus2_word = 0xFFFF
                pwm_state = None
                render_pending = True
                render_retry_after_ms = now
                last_hardware_audit_ms = now
                tube_hardware_ready = True
                rhd_colon_mux_enabled = was_mux_enabled
                log("[I2C RECOVERY] PCA9535 bus restored; verified blank and queued display redraw.")

            else:
                old_bus = rtc_i2c
                try:
                    old_bus.deinit()
                except Exception as deinit_error:
                    log("[I2C RECOVERY] RTC bus deinit warning:", repr(deinit_error))
                clear_i2c_bus(board.GP1, board.GP0)
                rtc_i2c = busio.I2C(board.GP1, board.GP0, frequency=100000)
                devices = i2c_scan(rtc_i2c)
                if RTC_ADDRESS not in devices:
                    raise RuntimeError("DS3231 still absent at 0x68 after bus reset")
                cached_datetime = read_rtc_datetime()
                mark_rtc_good()
                last_rtc_poll = now
                rtc_next_retry_ms = 0
                log("[I2C RECOVERY] DS3231 bus restored; time read successfully.")
                check_alarm(now, cached_datetime)
                perform_scheduled_jobs(now)

            state["failures"] = 0
            state["success_streak"] = 0
            state["attempts"] = 0
            state["pending"] = False
            state["next_ms"] = 0

        except Exception as error:
            state["attempts"] += 1
            delay = min(
                I2C_RECOVERY_MAX_DELAY_MS,
                I2C_RECOVERY_INITIAL_DELAY_MS * (2 ** min(state["attempts"] - 1, 6)),
            )
            state["pending"] = True
            state["next_ms"] = now + delay
            if key == "rtc":
                rtc_next_retry_ms = max(rtc_next_retry_ms, now + delay)
            log("[I2C RECOVERY] {} bus recovery attempt {} failed; retry in {} ms: {}".format(
                key, state["attempts"], delay, repr(error)))
        finally:
            _i2c_recovery_in_progress = None


def write_pca_register(address, register, value):
    low = value & 0xFF
    high = (value >> 8) & 0xFF
    i2c_write(tube_i2c, address, bytes((register, low, high)))


def read_pca_register_word(address, register):
    result = bytearray(2)
    i2c_write_then_read(tube_i2c, address, bytes((register,)), result)
    return result[0] | (result[1] << 8)


def read_pca_input_port(address, port_index):
    if port_index not in (0, 1):
        raise ValueError("PCA9535 input port index must be 0 or 1")
    result = bytearray(1)
    i2c_write_then_read(tube_i2c, address, bytes((port_index,)), result)
    return result[0]


def write_pca_register_verified(address, register, value, attempts=3,
                                verify_pins=False):
    """Write a 16-bit PCA9535 register pair and verify its output latch."""
    last_error = None
    expected = value & 0xFFFF
    for attempt in range(attempts):
        try:
            write_pca_register(address, register, expected)
            observed = read_pca_register_word(address, register)
            if observed == expected:
                if verify_pins and register == OUTPUT_REG:
                    pin_levels = (read_pca_input_port(address, 0) |
                                  (read_pca_input_port(address, 1) << 8))
                    if pin_levels != expected:
                        last_error = RuntimeError(
                            "PCA9535 0x{:02X} output latch 0x{:04X}, physical pin readback 0x{:04X}".format(
                                address, expected, pin_levels))
                    else:
                        return
                else:
                    return
            else:
                last_error = RuntimeError(
                    "PCA9535 0x{:02X} reg 0x{:02X}: wrote 0x{:04X}, read 0x{:04X}".format(
                        address, register, expected, observed))
        except Exception as error:
            last_error = error
        if attempt + 1 < attempts:
            time.sleep(0.002)
    raise RuntimeError("PCA9535 register verification failed: {}".format(repr(last_error)))


def write_pca_output_port_verified(address, port_index, value, attempts=3):
    """Write one PCA9535 8-bit output port and verify its output latch."""
    if port_index not in (0, 1):
        raise ValueError("PCA9535 output port index must be 0 or 1")
    if not 0 <= value <= 0xFF:
        raise ValueError("PCA9535 output byte must be 0..255")
    register = OUTPUT_REG + port_index
    last_error = None
    for attempt in range(attempts):
        try:
            i2c_write(tube_i2c, address, bytes((register, value)))
            result = bytearray(1)
            i2c_write_then_read(tube_i2c, address, bytes((register,)), result)
            if result[0] == value:
                pin_value = read_pca_input_port(address, port_index)
                if pin_value == value:
                    return
                last_error = RuntimeError(
                    "PCA9535 0x{:02X} port {} latch=0x{:02X}, physical pins=0x{:02X}".format(
                        address, port_index, value, pin_value))
            else:
                last_error = RuntimeError(
                    "PCA9535 0x{:02X} port {}: wrote 0x{:02X}, read latch 0x{:02X}".format(
                        address, port_index, value, result[0]))
        except Exception as error:
            last_error = error
        if attempt + 1 < attempts:
            time.sleep(0.002)
    raise RuntimeError("PCA9535 output-port verification failed: {}".format(repr(last_error)))


def read_rtc_registers(register, length):
    result = bytearray(length)
    i2c_write_then_read(rtc_i2c, RTC_ADDRESS, bytes((register,)), result)
    return result


# ============================================================================
# RTC READ / WRITE
# ============================================================================

rtc_last_utc = None   # UTC tuple most recently read from / written to the DS3231


def _shift_hour(dt, step):
    """Move a (Y, M, D, h, m, s) tuple by exactly +1 or -1 hour."""
    y, mo, d, h, mi, s = dt
    h += step
    if h > 23:
        h = 0
        d += 1
        if d > days_in_month(y, mo):
            d = 1
            mo += 1
            if mo > 12:
                mo = 1
                y += 1
    elif h < 0:
        h = 23
        d -= 1
        if d < 1:
            mo -= 1
            if mo < 1:
                mo = 12
                y -= 1
            d = days_in_month(y, mo)
    return (y, mo, d, h, mi, s)


def utc_to_uk_local(utc):
    """UTC tuple -> UK local tuple (GMT, or BST = UTC+1)."""
    return _shift_hour(utc, 1) if is_uk_bst(utc) else utc


def uk_local_to_utc(local):
    """UK local tuple -> UTC tuple. In the repeated October hour BST (the first
    occurrence) is chosen; the non-existent March hour is read as GMT."""
    candidate = _shift_hour(local, -1)
    return candidate if is_uk_bst(candidate) else local


def _read_rtc_utc():
    raw = read_rtc_registers(0x00, 7)
    sec_raw, min_raw, hour_raw = raw[0], raw[1], raw[2]
    weekday_raw, date_raw, month_raw, year_raw = raw[3], raw[4], raw[5], raw[6]

    if month_raw & 0x80:
        raise ValueError("DS3231 century bit is set; this build supports 2000-2099")
    if not valid_bcd(sec_raw & 0x7F):
        raise ValueError("Invalid DS3231 seconds")
    if not valid_bcd(min_raw & 0x7F):
        raise ValueError("Invalid DS3231 minutes")
    if not valid_bcd(date_raw & 0x3F):
        raise ValueError("Invalid DS3231 date")
    if not valid_bcd(month_raw & 0x1F):
        raise ValueError("Invalid DS3231 month")
    if not valid_bcd(year_raw):
        raise ValueError("Invalid DS3231 year")

    seconds = bcd_to_int(sec_raw & 0x7F)
    minutes = bcd_to_int(min_raw & 0x7F)

    if hour_raw & 0x40:
        hour12 = bcd_to_int(hour_raw & 0x1F)
        pm = bool(hour_raw & 0x20)
        if not 1 <= hour12 <= 12:
            raise ValueError("Invalid DS3231 12-hour value")
        hours = (hour12 % 12) + (12 if pm else 0)
    else:
        if not valid_bcd(hour_raw & 0x3F):
            raise ValueError("Invalid DS3231 hours")
        hours = bcd_to_int(hour_raw & 0x3F)

    day = bcd_to_int(date_raw & 0x3F)
    month = bcd_to_int(month_raw & 0x1F)
    year = 2000 + bcd_to_int(year_raw)

    if not (0 <= seconds <= 59 and 0 <= minutes <= 59 and 0 <= hours <= 23):
        raise ValueError("Invalid DS3231 time range")
    if not 1 <= month <= 12 or not 1 <= day <= days_in_month(year, month):
        raise ValueError("Invalid DS3231 calendar date")

    return (year, month, day, hours, minutes, seconds)


def read_rtc_datetime():
    """Read the DS3231 (UTC) and return UK local time. rtc_last_utc keeps the raw UTC."""
    global rtc_last_utc
    utc = _read_rtc_utc()
    rtc_last_utc = utc
    return utc_to_uk_local(utc)


def write_rtc_datetime(year, month, day, hours, minutes, seconds):
    """Write a UTC date/time to the DS3231 and clear its oscillator-stop flag."""
    global rtc_last_utc
    if not (2000 <= year <= 2099):
        raise ValueError("This clock code supports DS3231 years 2000-2099")
    if not (1 <= month <= 12 and 1 <= day <= days_in_month(year, month)):
        raise ValueError("Invalid date")
    if not (0 <= hours <= 23 and 0 <= minutes <= 59 and 0 <= seconds <= 59):
        raise ValueError("Invalid time")
    # DS3231 weekday convention: Monday=1 ... Sunday=7.
    weekday = iso_weekday(year, month, day)
    payload = bytes((
        0x00,
        int_to_bcd(seconds),
        int_to_bcd(minutes),
        int_to_bcd(hours),
        int_to_bcd(weekday),
        int_to_bcd(day),
        int_to_bcd(month),
        int_to_bcd(year % 100),
    ))
    i2c_write(rtc_i2c, RTC_ADDRESS, payload)
    rtc_last_utc = (year, month, day, hours, minutes, seconds)
    status = read_rtc_registers(0x0F, 1)[0]
    if status & 0x80:
        i2c_write(rtc_i2c, RTC_ADDRESS, bytes((0x0F, status & 0x7F)))
    handoff.rtc_untrusted = False


def write_rtc_local(year, month, day, hours, minutes, seconds):
    """Store a UK local date/time (from the menus) in the DS3231 as UTC."""
    utc = uk_local_to_utc((year, month, day, hours, minutes, seconds))
    write_rtc_datetime(utc[0], utc[1], utc[2], utc[3], utc[4], utc[5])


# ============================================================================
# ALARM SETTINGS PERSISTENCE IN PICO 2 W NON-VOLATILE MEMORY
# ============================================================================


def _alarm_checksum(hour, minute, enabled):
    # Small corruption check; this is not a security hash.
    return (0x4E + 0x58 + 0x41 + 0x31 + hour + minute +
            (1 if enabled else 0)) & 0xFF


def _read_alarm_nvm_slot(slot):
    nvm = microcontroller.nvm
    offset = slot * ALARM_NVM_SLOT_SIZE
    raw = bytes(nvm[offset:offset + ALARM_NVM_SLOT_SIZE])
    if len(raw) != ALARM_NVM_SLOT_SIZE:
        return None
    if raw[0:4] != ALARM_NVM_MAGIC or raw[4] != ALARM_NVM_VERSION:
        return None
    generation, hour, minute, enabled_raw, checksum = raw[5:10]
    if not (0 <= hour <= 23 and 0 <= minute <= 59 and enabled_raw in (0, 1)):
        return None
    enabled = bool(enabled_raw)
    if checksum != _alarm_checksum(hour, minute, enabled):
        return None
    return (generation, hour, minute, enabled)


def _newer_alarm_slot(slot_a, record_a, slot_b, record_b):
    """Return the newer valid slot, handling 8-bit generation wraparound."""
    if record_a is None:
        return slot_b, record_b
    if record_b is None:
        return slot_a, record_a
    difference = (record_b[0] - record_a[0]) & 0xFF
    if 0 < difference < 128:
        return slot_b, record_b
    return slot_a, record_a


def load_alarm_settings():
    try:
        nvm = microcontroller.nvm
        if len(nvm) < ALARM_NVM_SLOT_SIZE * ALARM_NVM_SLOT_COUNT:
            raise RuntimeError("Pico NVM region is smaller than the two alarm slots")
        record_a = _read_alarm_nvm_slot(0)
        record_b = _read_alarm_nvm_slot(1)
        if record_a is not None or record_b is not None:
            _, record = _newer_alarm_slot(0, record_a, 1, record_b)
            log("[ALARM] Loaded persistent settings from Pico NVM.")
            return (record[1], record[2], record[3])
    except Exception as error:
        log("[ALARM] NVM read failed:", repr(error))

    log("[ALARM] No saved alarm; defaulting to disabled 07:00.")
    return (7, 0, False)


def save_alarm_settings(hour, minute, enabled):
    if not (0 <= hour <= 23 and 0 <= minute <= 59):
        raise ValueError("Alarm time outside valid range")
    if not isinstance(enabled, bool):
        raise ValueError("Alarm enabled must be boolean")

    nvm = microcontroller.nvm
    if len(nvm) < ALARM_NVM_SLOT_SIZE * ALARM_NVM_SLOT_COUNT:
        raise RuntimeError("Pico NVM region is too small for alarm persistence")

    record_a = _read_alarm_nvm_slot(0)
    record_b = _read_alarm_nvm_slot(1)
    if record_a is None and record_b is None:
        target_slot = 0
        generation = 0
    else:
        active_slot, active = _newer_alarm_slot(0, record_a, 1, record_b)
        target_slot = 1 - active_slot
        generation = (active[0] + 1) & 0xFF

    new_record = bytearray((
        ALARM_NVM_MAGIC[0], ALARM_NVM_MAGIC[1], ALARM_NVM_MAGIC[2], ALARM_NVM_MAGIC[3],
        ALARM_NVM_VERSION, generation, hour, minute,
        1 if enabled else 0, _alarm_checksum(hour, minute, enabled),
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    ))
    offset = target_slot * ALARM_NVM_SLOT_SIZE
    # Write one slot; the other valid slot remains as a recovery copy.
    nvm[offset:offset + ALARM_NVM_SLOT_SIZE] = new_record
    verified = _read_alarm_nvm_slot(target_slot)
    if verified != (generation, hour, minute, enabled):
        raise OSError("Pico NVM alarm record failed read-back verification")


def _valid_alarm_event_date(value):
    if value == 0:
        return True
    year = value // 10000
    month = (value // 100) % 100
    day = value % 100
    return (2000 <= year <= 2099 and 1 <= month <= 12 and
            1 <= day <= days_in_month(year, month))


def _read_alarm_event_slot(slot):
    nvm = microcontroller.nvm
    offset = ALARM_EVENT_NVM_BASE + slot * ALARM_EVENT_SLOT_SIZE
    raw = bytes(nvm[offset:offset + ALARM_EVENT_SLOT_SIZE])
    if len(raw) != ALARM_EVENT_SLOT_SIZE:
        return None
    if raw[0:4] != ALARM_EVENT_MAGIC or raw[4] != ALARM_EVENT_VERSION:
        return None
    generation = raw[5]
    fired_date = int.from_bytes(raw[6:10], "little")
    dismissed_date = int.from_bytes(raw[10:14], "little")
    active_raw = raw[14]
    checksum = raw[15]
    if active_raw not in (0, 1):
        return None
    if checksum != (sum(raw[:15]) & 0xFF):
        return None
    if not _valid_alarm_event_date(fired_date) or not _valid_alarm_event_date(dismissed_date):
        return None
    if active_raw and fired_date == 0:
        return None
    return (generation, fired_date, dismissed_date, bool(active_raw))


def load_alarm_event_state():
    """Restore fired/dismissed/active alarm state after a controller or power reset."""
    global alarm_ring_active, alarm_last_fired_date, alarm_dismissed_date
    try:
        nvm = microcontroller.nvm
        required = ALARM_EVENT_NVM_BASE + ALARM_EVENT_SLOT_SIZE * ALARM_EVENT_SLOT_COUNT
        if len(nvm) < required:
            log("[ALARM STATE] NVM too small for reset-persistent event state; live alarm still works.")
            return
        record_a = _read_alarm_event_slot(0)
        record_b = _read_alarm_event_slot(1)
        if record_a is None and record_b is None:
            log("[ALARM STATE] No saved alarm event state; starting clear.")
            return
        _, record = _newer_alarm_slot(0, record_a, 1, record_b)
        alarm_last_fired_date = record[1] or None
        alarm_dismissed_date = record[2] or None
        alarm_ring_active = record[3]
        log("[ALARM STATE] Restored fired={}, dismissed={}, active={}.".format(
            alarm_last_fired_date, alarm_dismissed_date, alarm_ring_active))
    except Exception as error:
        log("[ALARM STATE] Could not restore persistent event state:", repr(error))


def save_alarm_event_state():
    """Store runtime alarm state using alternating, checksummed NVM slots."""
    nvm = microcontroller.nvm
    required = ALARM_EVENT_NVM_BASE + ALARM_EVENT_SLOT_SIZE * ALARM_EVENT_SLOT_COUNT
    if len(nvm) < required:
        raise RuntimeError("Pico NVM region is too small for persistent alarm event state")

    record_a = _read_alarm_event_slot(0)
    record_b = _read_alarm_event_slot(1)
    if record_a is None and record_b is None:
        target_slot = 0
        generation = 0
    else:
        active_slot, active = _newer_alarm_slot(0, record_a, 1, record_b)
        target_slot = 1 - active_slot
        generation = (active[0] + 1) & 0xFF

    fired_date = alarm_last_fired_date or 0
    dismissed_date = alarm_dismissed_date or 0
    if not _valid_alarm_event_date(fired_date) or not _valid_alarm_event_date(dismissed_date):
        raise ValueError("Alarm event state contains an invalid calendar date")

    new_record = bytearray(ALARM_EVENT_MAGIC)
    new_record.extend((ALARM_EVENT_VERSION, generation))
    new_record.extend(int(fired_date).to_bytes(4, "little"))
    new_record.extend(int(dismissed_date).to_bytes(4, "little"))
    new_record.append(1 if alarm_ring_active else 0)
    new_record.append(sum(new_record) & 0xFF)
    if len(new_record) != ALARM_EVENT_SLOT_SIZE:
        raise RuntimeError("Internal alarm event record length error")

    offset = ALARM_EVENT_NVM_BASE + target_slot * ALARM_EVENT_SLOT_SIZE
    nvm[offset:offset + ALARM_EVENT_SLOT_SIZE] = new_record
    verified = _read_alarm_event_slot(target_slot)
    expected = (generation, fired_date, dismissed_date, bool(alarm_ring_active))
    if verified != expected:
        raise OSError("Pico NVM alarm event record failed read-back verification")


def persist_alarm_event_state(context):
    """Persistence errors must never stop an active alarm from sounding."""
    try:
        save_alarm_event_state()
    except Exception as error:
        log("[ALARM STATE] {} persistence failed; alarm continues in RAM: {}".format(
            context, repr(error)))


# ============================================================================
# UK GMT/BST CONVERSION
# ============================================================================

def is_uk_bst(utc_tuple):
    year, month, day, hour = utc_tuple[0], utc_tuple[1], utc_tuple[2], utc_tuple[3]
    if 4 <= month <= 9:
        return True
    if month < 3 or month > 10:
        return False

    if month == 3:
        last_sunday = 31 - weekday_sunday0(year, 3, 31)
        return day > last_sunday or (day == last_sunday and hour >= 1)

    # October: BST remains active until 01:00 UTC on the last Sunday.
    last_sunday = 31 - weekday_sunday0(year, 10, 31)
    return day < last_sunday or (day == last_sunday and hour < 1)


# ============================================================================
# EXCLUSIVE DIGIT / DOT DISPLAY COMPOSITOR
# ============================================================================

last_bus1_word = None
last_bus2_word = None
last_left_dot_tube = None
last_right_dot_tube = None
render_pending = False
wanted_digits = [None] * 8
wanted_left_dot = None
wanted_right_dot = None
render_retry_after_ms = 0
render_error_count = 0
last_hardware_audit_ms = 0
tube_hardware_ready = False


def validate_display_frame(digits, left_dot, right_dot):
    """Reject any frame that assigns both a numeral and a dot to one tube."""
    if len(digits) != 8:
        raise ValueError("A display frame must contain exactly eight digit slots")
    for digit in digits:
        if digit is not None and (type(digit) is not int or not 0 <= digit <= 9):
            raise ValueError("Digits must be integers 0-9 or None")
    if left_dot is not None and (type(left_dot) is not int or not 1 <= left_dot <= 8):
        raise ValueError("Left dot tube must be 1-8 or None")
    if right_dot is not None and (type(right_dot) is not int or not 1 <= right_dot <= 8):
        raise ValueError("Right dot tube must be 1-8 or None")
    if left_dot is not None and right_dot is not None and left_dot == right_dot:
        raise ValueError("LHD and RHD dots cannot occupy the same physical tube")
    if left_dot is not None and digits[left_dot - 1] is not None:
        raise ValueError("LHD dot/digit collision on physical tube {}".format(left_dot))
    if right_dot is not None and digits[right_dot - 1] is not None:
        raise ValueError("RHD dot/digit collision on physical tube {}".format(right_dot))
    return True


def build_output_word(bulbs, digits):
    """Build one PCA9535 word; 1111 blanks a tube's K155 digit decoder."""
    value = 0xFFFF
    for bulb, pins in bulbs.items():
        digit = digits[bulb - 1]
        if digit is None:
            continue
        driver_output = DIGIT_TO_OUTPUT[digit]
        for bit, pin in enumerate(pins):
            mask = 1 << (pin - 1)
            if driver_output & (1 << bit):
                value |= mask
            else:
                value &= ~mask
    return value & 0xFFFF


def request_frame(digits, left_dot=None, right_dot=None):
    """Queue a frame only after enforcing physical-tube exclusivity."""
    global wanted_digits, wanted_left_dot, wanted_right_dot, render_pending
    checked = list(digits)
    try:
        validate_display_frame(checked, left_dot, right_dot)
        # Also prove both physical positions resolve through the locked maps.
        dot_output_for_tube("L", left_dot)
        dot_output_for_tube("R", right_dot)
    except Exception as error:
        log("[DISPLAY SAFETY] Frame rejected; existing valid frame retained:", repr(error))
        return False

    if (checked != wanted_digits or
            left_dot != wanted_left_dot or
            right_dot != wanted_right_dot):
        wanted_digits = checked
        wanted_left_dot = left_dot
        wanted_right_dot = right_dot
        render_pending = True
    return True


def initialise_tube_expanders():
    # SAFE ORDER: preload both output latches HIGH before enabling outputs.
    log("[PCA DEBUG] Preloading BUS1 0x20 output latches HIGH...")
    write_pca_register_verified(BUS1, OUTPUT_REG, 0xFFFF)
    log("[PCA DEBUG] BUS1 output latches preloaded and verified.")
    log("[PCA DEBUG] Preloading BUS2 0x21 output latches HIGH...")
    write_pca_register_verified(BUS2, OUTPUT_REG, 0xFFFF)
    log("[PCA DEBUG] BUS2 output latches preloaded and verified.")

    # Explicitly disable input-polarity inversion on both PCA9535 devices.
    # The PCA9535 powers up with inversion disabled, but we write and verify
    # it rather than relying on a reset default or a previous session.
    write_pca_register_verified(BUS1, POLARITY_REG, 0x0000)
    write_pca_register_verified(BUS2, POLARITY_REG, 0x0000)
    log("[PCA DEBUG] Both polarity-inversion registers verified at 0x0000.")

    # Enable outputs only after both output latches contain 0xFFFF.
    log("[PCA DEBUG] Setting BUS1 pins to outputs...")
    write_pca_register_verified(BUS1, CONFIG_REG, 0x0000)
    log("[PCA DEBUG] BUS1 pins configured and verified as outputs.")
    log("[PCA DEBUG] Setting BUS2 pins to outputs...")
    write_pca_register_verified(BUS2, CONFIG_REG, 0x0000)
    log("[PCA DEBUG] BUS2 pins configured and verified as outputs.")

    # Reassert and verify blank output latches after changing pin direction.
    write_pca_register_verified(BUS1, OUTPUT_REG, 0xFFFF, verify_pins=True)
    write_pca_register_verified(BUS2, OUTPUT_REG, 0xFFFF, verify_pins=True)

    log("[PCA DEBUG] Scanning IO Zero 32 I2C bus...")
    devices = i2c_scan(tube_i2c)
    log("[PCA DEBUG] IO Zero 32 I2C scan returned.")
    log("[TUBES] PCA9535 addresses:", ["0x{:02X}".format(x) for x in devices])
    if BUS1 not in devices or BUS2 not in devices:
        raise RuntimeError("Both IO Zero 32 chips must be detected at 0x20 and 0x21")
    for address in (BUS1, BUS2):
        config = read_pca_register_word(address, CONFIG_REG)
        output = read_pca_register_word(address, OUTPUT_REG)
        pin_levels = (read_pca_input_port(address, 0) |
                      (read_pca_input_port(address, 1) << 8))
        if config != 0x0000 or output != 0xFFFF or pin_levels != 0xFFFF:
            raise RuntimeError(
                "PCA9535 0x{:02X} unsafe init: CONFIG=0x{:04X}, OUTPUT=0x{:04X}, PINS=0x{:04X}".format(
                    address, config, output, pin_levels))
    log("[TUBES] Both expanders initialised, blank and register-verified.")


def initialise_tube_expanders_with_retry():
    """Retry transient PCA9535/I2C power-up timing faults before giving up."""
    last_error = None
    for attempt in range(1, PCA_BOOT_RETRIES + 1):
        try:
            initialise_tube_expanders()
            return
        except Exception as error:
            last_error = error
            log("[BOOT] PCA9535 initialisation attempt {}/{} failed: {}".format(
                attempt, PCA_BOOT_RETRIES, repr(error)))
            blank_dot_banks(True, True)
            if attempt < PCA_BOOT_RETRIES:
                time.sleep(PCA_RETRY_DELAY_SECONDS)
    raise RuntimeError("PCA9535 boot initialisation failed after {} attempts: {}".format(
        PCA_BOOT_RETRIES, repr(last_error)))


def plan_digit_bank_update(old_word, new_word, bulb_map):
    """Plan per-tube blanking using one-byte PCA9535 port writes."""
    if old_word is None:
        old_word = 0xFFFF
    old_word &= 0xFFFF
    new_word &= 0xFFFF
    difference = old_word ^ new_word
    changed_mask = 0
    changed_ports = set()

    for pins in bulb_map.values():
        tube_mask = 0
        ports_for_tube = set()
        for pin in pins:
            tube_mask |= 1 << (pin - 1)
            ports_for_tube.add(0 if pin <= 8 else 1)
        if difference & tube_mask:
            if len(ports_for_tube) != 1:
                raise RuntimeError("A digit's four BCD lines span PCA9535 ports")
            changed_mask |= tube_mask
            changed_ports.update(ports_for_tube)

    blank_word = (old_word | changed_mask) & 0xFFFF
    return old_word, new_word, blank_word, sorted(changed_ports)


def verify_dot_target_numeral_blank(left_tube, right_tube):
    """Verify from PCA9535 output latches that dot-target numeral BCD is 1111."""
    checked_words = {}
    for side, tube in (("LHD", left_tube), ("RHD", right_tube)):
        if tube is None:
            continue
        if tube in BUS1_BULBS:
            address = BUS1
            pins = BUS1_BULBS[tube]
        else:
            address = BUS2
            pins = BUS2_BULBS[tube]

        if address not in checked_words:
            checked_words[address] = read_pca_register_word(address, OUTPUT_REG)
        output_word = checked_words[address]

        observed_bcd = 0
        for bit_index, pin in enumerate(pins):
            observed_bcd |= ((output_word >> (pin - 1)) & 1) << bit_index

        if observed_bcd != 0x0F:
            raise RuntimeError(
                "DOT MAKE INTERLOCK: {} dot target tube {} numeral OUTPUT latch is not blank; "
                "PCA=0x{:02X}, pins={}, observed A/B/C/D={:04b}".format(
                    side, tube, address, pins, observed_bcd))


def update_digit_banks_exclusive(out1, out2):
    """Blank all changed digit groups first, then commit their new BCD bytes."""
    global last_bus1_word, last_bus2_word

    # A cache value of None means a previous I2C fault left the actual PCA
    # output state unknown. Never assume it is blank: explicitly write and
    # physically verify the complete chip before calculating partial updates.
    if last_bus1_word is None:
        write_pca_register_verified(BUS1, OUTPUT_REG, 0xFFFF, verify_pins=True)
        last_bus1_word = 0xFFFF
    if last_bus2_word is None:
        write_pca_register_verified(BUS2, OUTPUT_REG, 0xFFFF, verify_pins=True)
        last_bus2_word = 0xFFFF

    plans = [
        (BUS1, BUS1_BULBS,
         plan_digit_bank_update(last_bus1_word, out1, BUS1_BULBS)),
        (BUS2, BUS2_BULBS,
         plan_digit_bank_update(last_bus2_word, out2, BUS2_BULBS)),
    ]

    # Phase 1: across BOTH expanders, blank every changed four-bit digit group.
    for address, bulb_map, plan in plans:
        old_word, new_word, blank_word, changed_ports = plan
        for port_index in changed_ports:
            shift = port_index * 8
            old_byte = (old_word >> shift) & 0xFF
            blank_byte = (blank_word >> shift) & 0xFF
            if blank_byte != old_byte:
                write_pca_output_port_verified(address, port_index, blank_byte)

    # Phase 2: only after all changed groups are blank, install their new BCD.
    for address, bulb_map, plan in plans:
        old_word, new_word, blank_word, changed_ports = plan
        for port_index in changed_ports:
            shift = port_index * 8
            new_byte = (new_word >> shift) & 0xFF
            blank_byte = (blank_word >> shift) & 0xFF
            if new_byte != blank_byte:
                write_pca_output_port_verified(address, port_index, new_byte)

    last_bus1_word = out1
    last_bus2_word = out2


def render_pending_frame():
    global colon_keepalive_render_safe
    try:
        _render_pending_frame_inner()
    finally:
        colon_keepalive_render_safe = False


def _render_pending_frame_inner():
    """Commit one exclusive numeral/fixed-dot frame.

    If an already-lit fixed dot's physical tube is becoming a numeral, blank
    that dot bank before changing the PCA9535 digit outputs. Otherwise, update
    numeral groups first and change only the dot bank(s) whose fixed selection
    changes. The normal clock's rapidly multiplexed RHD colon is managed by
    service_rhd_colon_mux() after each rendered frame, with tubes 3 and 6
    required to remain numeral-blank.
    """
    global render_pending, last_left_dot_tube, last_right_dot_tube
    global last_left_dot_output, last_right_dot_output
    global colon_keepalive_render_safe, pwm_state

    if not render_pending:
        return

    validate_display_frame(wanted_digits, wanted_left_dot, wanted_right_dot)

    out1 = build_output_word(BUS1_BULBS, wanted_digits)
    out2 = build_output_word(BUS2_BULBS, wanted_digits)
    new_left_output = dot_output_for_tube("L", wanted_left_dot)
    new_right_output = dot_output_for_tube("R", wanted_right_dot)

    unknown_dot_state = (
        last_left_dot_tube == DOT_STATE_UNKNOWN or
        last_right_dot_tube == DOT_STATE_UNKNOWN or
        last_left_dot_output == DOT_STATE_UNKNOWN or
        last_right_dot_output == DOT_STATE_UNKNOWN or
        ((last_left_dot_tube is None) != (last_left_dot_output is None)) or
        ((last_right_dot_tube is None) != (last_right_dot_output is None))
    )

    # When the normal clock colon mux owns the RHD bank, its active dot is
    # deliberately NOT represented by wanted_right_dot (which remains None).
    # Keep that live GPIO selection untouched while unrelated numeral groups
    # are refreshed. Otherwise every clock-frame update blanks the RHD bank,
    # causing a visible interruption in the colon.
    rhd_colon_owns_bank = (
        rhd_colon_mux_enabled and
        wanted_right_dot is None and
        wanted_digits[2] is None and
        wanted_digits[5] is None
    )

    # While the colon already owns the RHD bank and this render never touches
    # that bank, the colon may keep alternating between I2C transactions.
    colon_keepalive_render_safe = (
        rhd_colon_owns_bank and not unknown_dot_state and
        last_right_dot_tube in (3, 6)
    )

    # A side needs a new GPIO write if its physical target changed OR its
    # command shadow no longer agrees with the requested raw K155 output.
    # This also repairs a software-known blank without trusting GPIO readback.
    left_update = (
        unknown_dot_state or
        wanted_left_dot != last_left_dot_tube or
        new_left_output != last_left_dot_output
    )
    right_update = (
        unknown_dot_state or
        (not rhd_colon_owns_bank and (
            wanted_right_dot != last_right_dot_tube or
            new_right_output != last_right_dot_output
        ))
    )
    digit_change = out1 != last_bus1_word or out2 != last_bus2_word

    if not left_update and not right_update and not digit_change:
        render_pending = False
        return

    # Determine whether an old lit dot would collide with a numeral in the
    # incoming frame. Only this situation requires blanking BEFORE digit I2C.
    old_left_becomes_digit = (
        last_left_dot_tube not in (None, DOT_STATE_UNKNOWN) and
        wanted_digits[last_left_dot_tube - 1] is not None
    )
    old_right_becomes_digit = (
        last_right_dot_tube not in (None, DOT_STATE_UNKNOWN) and
        wanted_digits[last_right_dot_tube - 1] is not None
    )

    # Unknown state means neither bank can safely be assumed blank or valid.
    preblank_left = unknown_dot_state or old_left_becomes_digit
    preblank_right = unknown_dot_state or old_right_becomes_digit

    if preblank_left or preblank_right:
        blank_dot_banks(preblank_left, preblank_right)
        if preblank_left:
            last_left_dot_tube = None
        if preblank_right:
            last_right_dot_tube = None

    # For ordinary clock ticks, tubes 3 and 6 remain numeral-blank in BOTH
    # phases. Therefore keep their existing dots on while unrelated numeral
    # groups are updated. No same-tube digit/dot overlap is possible here.
    if digit_change:
        update_digit_banks_exclusive(out1, out2)
        if pwm_on_ms < 10:
            pwm_state = None  # chips may be partly lit; PWM resyncs next tick

    # Recompute after any preblank. Only blank the banks that still need a new
    # selection; an unchanged bank remains lit and is not needlessly pulsed.
    left_update = (
        wanted_left_dot != last_left_dot_tube or
        new_left_output != last_left_dot_output
    )
    right_update = (
        not rhd_colon_owns_bank and (
            wanted_right_dot != last_right_dot_tube or
            new_right_output != last_right_dot_output
        )
    )

    postblank_left = left_update and not preblank_left
    postblank_right = right_update and not preblank_right

    if postblank_left or postblank_right:
        blank_dot_banks(postblank_left, postblank_right)
        if postblank_left:
            last_left_dot_tube = None
        if postblank_right:
            last_right_dot_tube = None

    if left_update or right_update:
        # The PCA9535 output latches must show 1111 on every new dot target.
        # validate_display_frame() separately rejects all numeral/dot overlap.
        verify_dot_target_numeral_blank(wanted_left_dot, wanted_right_dot)

        if new_left_output is not None or new_right_output is not None:
            time.sleep(DOT_TRANSITION_BLANK_SECONDS)

        # Use the exact per-bit DigitalInOut.value writer from the standalone
        # dot test. Only the bank(s) actually being changed are rewritten.
        apply_dot_codes(
            left_output=new_left_output,
            right_output=new_right_output,
            update_left=left_update,
            update_right=right_update,
        )

        log("[DOT FRAME] LHD tube={} raw={} bits={} | RHD tube={} raw={} bits={} | updated L/R={}/{}".format(
            wanted_left_dot, new_left_output,
            (DOT_BLANK_BITS if new_left_output is None else k155_bits(new_left_output)),
            wanted_right_dot, new_right_output,
            (DOT_BLANK_BITS if new_right_output is None else k155_bits(new_right_output)),
            left_update, right_update))

    if left_update:
        last_left_dot_tube = wanted_left_dot
    if right_update:
        last_right_dot_tube = wanted_right_dot

    render_pending = False

def emergency_blank_hardware():
    """Best-effort hardware blank without discarding the requested frame."""
    global last_bus1_word, last_bus2_word
    global last_left_dot_tube, last_right_dot_tube
    global last_left_dot_output, last_right_dot_output
    global render_pending, pwm_state

    pwm_state = None
    dot_blank_ok = False
    try:
        blank_all()
        last_left_dot_output = None
        last_right_dot_output = None
        dot_blank_ok = True
    except Exception as error:
        log("[DISPLAY SAFETY] Direct-dot blank failed:", repr(error))
    last_left_dot_tube = None if dot_blank_ok else DOT_STATE_UNKNOWN
    last_right_dot_tube = None if dot_blank_ok else DOT_STATE_UNKNOWN
    if not dot_blank_ok:
        last_left_dot_output = DOT_STATE_UNKNOWN
        last_right_dot_output = DOT_STATE_UNKNOWN

    bus1_ok = False
    bus2_ok = False
    try:
        write_pca_register_verified(BUS1, OUTPUT_REG, 0xFFFF, verify_pins=True)
        bus1_ok = True
    except Exception as error:
        log("[DISPLAY SAFETY] Could not blank BUS1:", repr(error))
    try:
        write_pca_register_verified(BUS2, OUTPUT_REG, 0xFFFF, verify_pins=True)
        bus2_ok = True
    except Exception as error:
        log("[DISPLAY SAFETY] Could not blank BUS2:", repr(error))

    last_bus1_word = 0xFFFF if bus1_ok else None
    last_bus2_word = 0xFFFF if bus2_ok else None
    render_pending = True


def audit_display_hardware(now):
    """Periodically audit PCA9535 registers and software dot command state.

    Direct GPIO .value readback is deliberately not used as a safety gate:
    the proven standalone driver does not poll it, and a readback discrepancy
    must not blank an otherwise valid dot frame. A PCA register mismatch still
    commands all decoders blank and queues a verified redraw.
    """
    global last_hardware_audit_ms, render_retry_after_ms

    if not tube_hardware_ready:
        return False
    if render_pending or now - last_hardware_audit_ms < HARDWARE_AUDIT_INTERVAL_MS:
        return True
    last_hardware_audit_ms = now

    try:
        pwm_force_on()
        validate_display_frame(wanted_digits, wanted_left_dot, wanted_right_dot)
        expected_bus1 = build_output_word(BUS1_BULBS, wanted_digits)
        expected_bus2 = build_output_word(BUS2_BULBS, wanted_digits)

        for address, expected in ((BUS1, expected_bus1), (BUS2, expected_bus2)):
            config = read_pca_register_word(address, CONFIG_REG)
            polarity = read_pca_register_word(address, POLARITY_REG)
            output_latch = read_pca_register_word(address, OUTPUT_REG)
            input_pins = (read_pca_input_port(address, 0) |
                          (read_pca_input_port(address, 1) << 8))
            if config != 0x0000 or polarity != 0x0000:
                raise RuntimeError(
                    "PCA9535 0x{:02X} mode audit mismatch: CONFIG=0x{:04X}, POLARITY=0x{:04X}".format(
                        address, config, polarity))
            if output_latch != expected or input_pins != expected:
                raise RuntimeError(
                    "PCA9535 0x{:02X} audit mismatch: expected=0x{:04X}, "
                    "latch=0x{:04X}, physical pins=0x{:04X}".format(
                        address, expected, output_latch, input_pins))

        expected_left_output = dot_output_for_tube("L", wanted_left_dot)
        if rhd_colon_mux_enabled:
            if (wanted_left_dot is not None or wanted_right_dot is not None or
                    wanted_digits[2] is not None or wanted_digits[5] is not None):
                raise RuntimeError("RHD colon mux is active outside a valid clock frame")
            expected_right_tube = rhd_colon_mux_tube
            expected_right_output = (None if expected_right_tube is None else
                                     dot_output_for_tube("R", expected_right_tube))
        else:
            expected_right_tube = wanted_right_dot
            expected_right_output = dot_output_for_tube("R", wanted_right_dot)
        if last_left_dot_output != expected_left_output:
            raise RuntimeError(
                "LHD dot command-state mismatch: requested raw={}, commanded raw={}".format(
                    expected_left_output, last_left_dot_output))
        if (last_right_dot_output != expected_right_output or
                last_right_dot_tube != expected_right_tube):
            raise RuntimeError(
                "RHD dot command-state mismatch: expected tube/raw={}/{}, commanded={}/{}".format(
                    expected_right_tube, expected_right_output,
                    last_right_dot_tube, last_right_dot_output))

        return True

    except Exception as error:
        log("[DISPLAY AUDIT] Hardware state mismatch/read failure; commanding safe blank:",
            repr(error))
        try:
            emergency_blank_hardware()
        except Exception as blank_error:
            log("[DISPLAY AUDIT] Emergency blank also reported an error:", repr(blank_error))
        render_retry_after_ms = max(render_retry_after_ms, now + 250)
        return False


def safe_blank_all():
    """Blank all eight digit decoders and both dot decoders, then reset queue."""
    global wanted_digits, wanted_left_dot, wanted_right_dot
    global last_bus1_word, last_bus2_word, render_pending

    # Blank direct-dot GPIOs first, before changing any PCA9535 digit outputs.
    # (blank_all() also clears the dot command shadows.)
    blank_all()
    write_pca_register_verified(BUS1, OUTPUT_REG, 0xFFFF, verify_pins=True)
    write_pca_register_verified(BUS2, OUTPUT_REG, 0xFFFF, verify_pins=True)

    wanted_digits = [None] * 8
    wanted_left_dot = None
    wanted_right_dot = None
    last_bus1_word = 0xFFFF
    last_bus2_word = 0xFFFF
    render_pending = False


# ============================================================================
# DISPLAY LAYOUTS
# ============================================================================

def clock_digits(hours, minutes, seconds):
    return [hours // 10, hours % 10, None,
            minutes // 10, minutes % 10, None,
            seconds // 10, seconds % 10]


def display_clock(hours, minutes, seconds):
    """Show a visually continuous colon using only the RHD dot decoder."""
    set_rhd_colon_mux(True)
    # The clock numeral layout deliberately leaves physical tubes 3 and 6 blank.
    # The 4 ms RHD GPIO task alternates the dot between those positions.
    request_frame(clock_digits(hours, minutes, seconds), None, None)


def display_date(year, month, day):
    set_rhd_colon_mux(False)
    # Full DDMMYYYY display. All eight tubes carry numerals, so no dot driver is selected.
    digits = [day // 10, day % 10, month // 10, month % 10,
              year // 1000, (year // 100) % 10, (year // 10) % 10, year % 10]
    # All eight tubes contain date digits; do not also drive dot decoders
    # on those same physical tubes. Preserve all eight date digits.
    request_frame(digits, left_dot=None, right_dot=None)


def display_misc(year, month, day):
    set_rhd_colon_mux(False)
    weekday = iso_weekday(year, month, day)
    week = iso_calendar_week(year, month, day)
    doy = day_of_year(year, month, day)
    digits = [weekday, None, week // 10, week % 10, None,
              doy // 100, (doy // 10) % 10, doy % 10]
    request_frame(digits, None, None)


def display_days_between(entry, current_date):
    set_rhd_colon_mux(False)
    date1, date2, duration, alignment, label = entry
    if date1 is None:
        date1 = current_date
    if date2 is None:
        date2 = current_date
    delta = date_ordinal(date2[0], date2[1], date2[2]) - date_ordinal(date1[0], date1[1], date1[2])
    text = str(abs(delta))[-8:]
    if alignment == "R":
        text = text.rjust(8, " ")
    else:
        text = text.ljust(8, " ")
    digits = [None if char == " " else int(char) for char in text]
    # A negative marker uses RHD only; LHD is reserved for divergence and
    # the hourly cathode-maintenance sequence.
    negative_marker = 1 if delta < 0 and digits[0] is None else None
    request_frame(digits, left_dot=None, right_dot=negative_marker)
    if label:
        log("[DATE COUNT]", label, delta, "days")
    # Configuration durations are specified in seconds; scheduler uses ms.
    return max(0, int(float(duration) * 1000))


# ============================================================================
# REPOSITORY-STYLE DIVERGENCE ANIMATION (NON-BLOCKING)
# ============================================================================

last_divergence = "0.000000"
divergence_state = None


def new_divergence_value():
    # Eight tube positions: e.g. "0.123456" or "1.081163".
    return "{:.8f}".format(random.uniform(0.1, 1.081163))[:8]


def start_divergence(now, after=None):
    global divergence_state
    divergence_state = {
        "phase": "previous",
        "phase_until": now + DIVERGENCE_BEGIN_MS,
        "after": after,
        "target": None,
        "fixed": [False] * 8,
        "next_frame": now,
        "next_fix": None,
        "glow": [1.0] * 8,
        "next_glow": now,
    }
    display_divergence_string(last_divergence)
    log("[DIVERGENCE] Animation started.")


def display_divergence_string(value):
    # Divergence normally puts its decimal point on LHD. LHD physical bulbs
    # 6 and 7 are excluded because those two positions are unreliable; if a
    # future divergence format places the point there, show it on RHD instead.
    set_rhd_colon_mux(False)
    chars = value[:8]
    digits = []
    left_dot = None
    right_dot = None
    for index, char in enumerate(chars):
        if char == ".":
            tube = index + 1  # zero-based string index -> physical tube 1..8
            digits.append(None)
            if tube in (6, 7):
                right_dot = tube
            else:
                left_dot = tube
        elif char == " ":
            digits.append(None)
        else:
            digits.append(int(char))
    while len(digits) < 8:
        digits.append(None)
    request_frame(digits[:8], left_dot, right_dot)


def step_divergence(now):
    global divergence_state, last_divergence
    state = divergence_state
    if state is None:
        return False

    if state["phase"] == "previous":
        if now >= state["phase_until"]:
            state["target"] = new_divergence_value()
            state["phase"] = "scramble"
            state["next_frame"] = now
            state["next_fix"] = now + DIVERGENCE_FIX_DELAY_MS
        return True

    if state["phase"] == "scramble":
        if now >= state["next_frame"]:
            state["next_frame"] = now + DIVERGENCE_FRAME_INTERVAL_MS

            if now >= state["next_fix"] and not all(state["fixed"]):
                unfixed = [i for i, fixed in enumerate(state["fixed"]) if not fixed]
                chosen = random.choice(unfixed)
                state["fixed"][chosen] = True
                state["next_fix"] = now + DIVERGENCE_FIX_INTERVAL_MS

            # Per-tube brightness: a scrambling tube is lit in only a random
            # 70-100 % of frames; fixed tubes always stay fully lit.
            if now >= state["next_glow"]:
                state["glow"] = [random.uniform(DIVERGENCE_GLOW_MIN, 1.0)
                                 for _ in range(8)]
                state["next_glow"] = now + DIVERGENCE_GLOW_REROLL_MS
            random_digits = str(random.randint(10000000, 99999999))
            result = []
            for i in range(8):
                if state["fixed"][i]:
                    result.append(state["target"][i])
                elif random.random() < state["glow"][i]:
                    result.append(random_digits[i])
                else:
                    result.append(" ")
            # As in the upstream animation, the decimal point appears only
            # when its own position is selected and fixed. Until then that
            # tube continues showing a random numeral.
            display_divergence_string("".join(result))

            if all(state["fixed"]):
                display_divergence_string(state["target"])
                state["phase"] = "final"
                state["phase_until"] = now + DIVERGENCE_END_MS
        return True

    if state["phase"] == "final":
        if now >= state["phase_until"]:
            last_divergence = state["target"]
            after = state["after"]
            divergence_state = None
            log("[DIVERGENCE] Final value:", last_divergence)
            finish_view_task(after, now)
        return True

    return True


# ============================================================================
# CATHODE EXERCISE / ANTI-POISON ROUTINE - EXCLUSIVE PHASES
# ============================================================================

anti_state = None


def start_anti_poison(now, passes=ANTI_POISON_PASSES, reason="hourly"):
    global anti_state
    set_rhd_colon_mux(False)
    anti_state = {
        "phase": "digits",
        "pass": 0,
        "passes": passes,
        "digit_index": 0,
        "dot_tube": 1,
        "next_frame": now,
        "reason": reason,
    }
    log("[CATHODE] Hourly numeral exercise started:", reason, "passes=", passes)


def step_anti_poison(now):
    global anti_state
    state = anti_state
    if state is None or now < state["next_frame"]:
        return

    if state["phase"] == "digits":
        # Existing upstream-style numeral maintenance: 0..9 then blank,
        # repeated nine times on all eight numeral tubes.
        digit_index = state["digit_index"]
        digit = digit_index if digit_index <= 9 else None
        request_frame([digit] * 8, None, None)

        state["digit_index"] += 1
        if state["digit_index"] > 10:
            state["digit_index"] = 0
            state["pass"] += 1
            if state["pass"] >= state["passes"]:
                state["phase"] = "dots_right"
                state["dot_tube"] = 1
        state["next_frame"] = now + ANTI_POISON_FRAME_MS
        return

    if state["phase"] == "dots_right":
        # Exercise all eight RHD decimal-point cathodes, 200 ms each.
        request_frame([None] * 8, None, state["dot_tube"])
        state["dot_tube"] += 1
        if state["dot_tube"] > 8:
            state["phase"] = "dots_left"
            state["dot_tube"] = 1
        state["next_frame"] = now + ANTI_POISON_DOT_FRAME_MS
        return

    if state["phase"] == "dots_left":
        # Then exercise all eight LHD decimal-point cathodes, 200 ms each.
        # Bulbs 6 and 7 are included here; they are excluded only from the
        # divergence animation, not from this deliberate maintenance cycle.
        request_frame([None] * 8, state["dot_tube"], None)
        state["dot_tube"] += 1
        if state["dot_tube"] > 8:
            # Keep the final LHD8 frame on screen for its full dwell before
            # queuing the normal clock frame on the next maintenance step.
            state["phase"] = "complete"
        state["next_frame"] = now + ANTI_POISON_DOT_FRAME_MS
        return

    if state["phase"] == "complete":
        anti_state = None
        if (cached_datetime is not None and user_mode == "clock" and
                not alarm_ring_active):
            request_clock_frame()
        else:
            request_frame([None] * 8, None, None)
        log("[CATHODE] Hourly numeral + RHD/LHD dot exercise complete.")


# ============================================================================
# ON-DEMAND DATE / INFORMATION SEQUENCE
# ============================================================================

view_queue = []
view_until = None
view_kind = None


def start_info_sequence(now, manual=False):
    global view_queue, view_kind, view_until
    queue = ["divergence", "date", "misc"]
    for entry in DAYS_BETWEEN_DATES:
        queue.append(("days", entry))
    view_queue = queue
    view_kind = None
    view_until = None
    begin_next_view(now)
    if manual:
        log("[INFO] Manual date/info sequence requested.")


def begin_next_view(now):
    global view_queue, view_kind, view_until
    if not view_queue:
        view_kind = None
        view_until = None
        log("[INFO] Information sequence complete.")
        # Explicitly restore the clock at the end of the manual information
        # sequence. Do not leave the final information frame (or a blank
        # transitional frame) on the tubes.
        if (cached_datetime is not None and user_mode == "clock" and
                not alarm_ring_active):
            request_clock_frame()
        return
    item = view_queue.pop(0)
    if item == "divergence":
        view_kind = "divergence"
        start_divergence(now, after="info_next")
        return
    if item == "date":
        view_kind = "date"
        dt = cached_datetime
        display_date(dt[0], dt[1], dt[2])
        view_until = now + DATE_DISPLAY_MS
        return
    if item == "misc":
        view_kind = "misc"
        dt = cached_datetime
        display_misc(dt[0], dt[1], dt[2])
        view_until = now + MISC_DISPLAY_MS
        return
    if isinstance(item, tuple) and item[0] == "days":
        view_kind = "days"
        dt = cached_datetime
        duration = display_days_between(item[1], (dt[0], dt[1], dt[2]))
        view_until = now + duration
        return


def finish_view_task(after, now):
    global view_kind, view_until
    if after == "info_next":
        begin_next_view(now)
    else:
        view_kind = None
        view_until = None
        request_clock_frame()


def step_info_sequence(now):
    global view_kind, view_until
    if view_kind in ("date", "misc", "days") and view_until is not None and now >= view_until:
        begin_next_view(now)


# ============================================================================
# ALARM PERSISTENCE AND ALARM STATE
# ============================================================================

alarm_hour, alarm_minute, alarm_enabled = (7, 0, False)
alarm_ring_active = False
alarm_animation_next_ms = 0
alarm_last_fired_date = None
alarm_dismissed_date = None


def load_alarm():
    global alarm_hour, alarm_minute, alarm_enabled
    alarm_hour, alarm_minute, alarm_enabled = load_alarm_settings()
    log("[ALARM] {:02d}:{:02d} enabled={}".format(
        alarm_hour, alarm_minute, alarm_enabled))


def save_alarm():
    # Settings live in the Pico 2 W's dedicated NVM region, independently of
    # the RTC battery and the USB-visible CIRCUITPY filesystem.
    save_alarm_settings(alarm_hour, alarm_minute, alarm_enabled)
    log("[ALARM] Persisted and verified in Pico NVM.")


def start_alarm(reason="scheduled"):
    global alarm_ring_active, alarm_animation_next_ms, view_kind, view_until
    global divergence_state, anti_state, user_mode, pending_clicks
    global view_queue, anti_pending
    alarm_ring_active = True
    # Alarm takes priority over editing, the normal colon and all animations.
    user_mode = "clock"
    pending_clicks = 0
    divergence_state = None
    anti_state = None
    anti_pending = False
    view_queue = []
    view_kind = None
    view_until = None
    set_rhd_colon_mux(False)
    buzzer.value = False  # Active LOW: keep the buzzer continuously energised.
    alarm_animation_next_ms = 0  # First random frame is due immediately.
    log("[ALARM] RINGING:", reason)
    persist_alarm_event_state("ring start")


def dismiss_alarm_for_today():
    """Stop the active alarm until the next calendar day."""
    global alarm_ring_active, alarm_dismissed_date, pending_clicks

    if cached_datetime is not None:
        alarm_dismissed_date = date_key(
            cached_datetime[0], cached_datetime[1], cached_datetime[2])
    elif alarm_last_fired_date is not None:
        alarm_dismissed_date = alarm_last_fired_date

    alarm_ring_active = False
    pending_clicks = 0
    buzzer.value = True
    persist_alarm_event_state("dismissal")
    log("[ALARM] Dismissed by rotary-encoder button; will not ring again today.")


alarm_block_logged_key = None


def check_alarm(now, dt_tuple):
    global alarm_ring_active, alarm_last_fired_date, alarm_dismissed_date
    global alarm_block_logged_key

    if alarm_ring_active:
        # No timeout or snooze: remain continuously ON (active LOW) until GP6
        # dismisses the alarm. This also works if the RTC is temporarily
        # unavailable after a controller restart.
        buzzer.value = False
        return

    if dt_tuple is None:
        buzzer.value = True
        return

    year, month, day, hours, minutes, seconds = dt_tuple
    today_key = date_key(year, month, day)

    if alarm_dismissed_date is not None and alarm_dismissed_date != today_key:
        alarm_dismissed_date = None
        persist_alarm_event_state("new day rollover")

    buzzer.value = True

    due_now = (hours == alarm_hour and minutes == alarm_minute)
    if (alarm_enabled and alarm_dismissed_date != today_key and
            alarm_last_fired_date != today_key and due_now):
        alarm_last_fired_date = today_key
        start_alarm("scheduled {:02d}:{:02d}".format(alarm_hour, alarm_minute))
    elif due_now:
        block_key = today_key * 10000 + hours * 100 + minutes
        if block_key != alarm_block_logged_key:
            alarm_block_logged_key = block_key
            log("[ALARM] Alarm minute reached but NOT ringing: enabled={}, fired_date={}, dismissed_date={}, today={}".format(
                alarm_enabled, alarm_last_fired_date, alarm_dismissed_date, today_key))


def service_alarm_animation(now):
    """Queue a new independently-random 0..9 numeral on every tube while ringing."""
    global alarm_animation_next_ms

    if not alarm_ring_active or now < alarm_animation_next_ms:
        return

    # Each tube receives its own random digit. No decimal points or colon are
    # requested during the alarm; all eight numeral positions keep changing.
    alarm_digits = [random.randint(0, 9) for _ in range(8)]
    request_frame(alarm_digits, left_dot=None, right_dot=None)
    alarm_animation_next_ms = now + ALARM_ANIMATION_INTERVAL_MS


# ============================================================================
# USER MENU / ROTARY EDITING
# ============================================================================

user_mode = "clock"  # clock, time_edit, alarm_edit, date_edit
# Accepted detents only change a value in these editing modes. The
# underlying GP4/GP5 state machine itself remains the supplied standalone loop.
ENCODER_EDIT_MODES = ("time_edit", "alarm_edit", "date_edit")
edit_stage = 0
edit_hours = 0
edit_minutes = 0
edit_seconds = 0
edit_alarm_hour = 7
edit_alarm_minute = 0
edit_alarm_enabled = False
edit_year = 2026
edit_month = 1
edit_day = 1
edit_blink_start = 0.0

pending_clicks = 0
pending_click_deadline = 0.0
button_down_at = None
button_was_alarm = False

# Encoder state is initialised once beside the exact GP4/GP5 workaround.


clock_unavailable_logged = False


def request_clock_frame():
    """Queue the live clock if RTC time exists; otherwise keep the display safe."""
    global clock_unavailable_logged
    dt = cached_datetime
    if dt is None:
        set_rhd_colon_mux(False)
        request_frame([None] * 8, None, None)
        if not clock_unavailable_logged:
            log("[CLOCK] No valid RTC time; display stays blank until the RTC recovers (a reboot re-runs the boot sync).")
            clock_unavailable_logged = True
        return
    clock_unavailable_logged = False
    display_clock(dt[3], dt[4], dt[5])


def enter_time_edit(now):
    global user_mode, edit_stage, edit_hours, edit_minutes, edit_seconds
    global edit_blink_start, view_kind, view_until, divergence_state
    user_mode = "time_edit"
    edit_stage = 1
    edit_hours, edit_minutes, edit_seconds = cached_datetime[3], cached_datetime[4], cached_datetime[5]
    edit_blink_start = now
    view_kind = None
    view_until = None
    divergence_state = None
    log("[MENU] Time setting: edit hours. Click to move to minutes, seconds, then save.")
    request_edit_frame(now)


def enter_date_edit(now):
    global user_mode, edit_stage, edit_year, edit_month, edit_day
    global edit_blink_start, view_kind, view_until, divergence_state
    user_mode = "date_edit"
    edit_stage = 1
    edit_year, edit_month, edit_day = (
        cached_datetime[0], cached_datetime[1], cached_datetime[2]
    )
    edit_blink_start = now
    view_kind = None
    view_until = None
    divergence_state = None
    log("[MENU] Date setting: edit day, month, year, then save.")
    request_edit_frame(now)


def enter_alarm_edit(now):
    global user_mode, edit_stage, edit_alarm_hour, edit_alarm_minute
    global edit_alarm_enabled, edit_blink_start, view_kind, view_until
    global divergence_state
    user_mode = "alarm_edit"
    edit_stage = 1
    edit_alarm_hour = alarm_hour
    edit_alarm_minute = alarm_minute
    # Opening the alarm editor means the user wants an alarm: start with
    # enabled=True (01). Rotate left on the last field to disable it.
    edit_alarm_enabled = True
    edit_blink_start = now
    view_kind = None
    view_until = None
    divergence_state = None
    log("[MENU] Alarm setting: edit hours, then minutes, enable, save.")
    request_edit_frame(now)


def request_edit_frame(now):
    blink_cycle = EDIT_BLINK_VISIBLE_MS + EDIT_BLINK_HIDDEN_MS
    blink_visible = ((now - edit_blink_start) % blink_cycle) < EDIT_BLINK_VISIBLE_MS
    if user_mode == "time_edit":
        digits = clock_digits(edit_hours, edit_minutes, edit_seconds)
        if not blink_visible:
            if edit_stage == 1:
                digits[0] = None; digits[1] = None
            elif edit_stage == 2:
                digits[3] = None; digits[4] = None
            elif edit_stage == 3:
                digits[6] = None; digits[7] = None
        set_rhd_colon_mux(True)
        request_frame(digits, left_dot=None, right_dot=None)
    elif user_mode == "date_edit":
        set_rhd_colon_mux(False)
        # DD.MM.YYYY across all eight tubes.
        digits = [
            edit_day // 10, edit_day % 10,
            edit_month // 10, edit_month % 10,
            edit_year // 1000, (edit_year // 100) % 10,
            (edit_year // 10) % 10, edit_year % 10,
        ]
        if not blink_visible:
            if edit_stage == 1:
                digits[0] = None
                digits[1] = None
            elif edit_stage == 2:
                digits[2] = None
                digits[3] = None
            elif edit_stage == 3:
                digits[4] = None
                digits[5] = None
                digits[6] = None
                digits[7] = None
        # All eight positions are date digits; suppress dot outputs to keep
        # every tube single-driven.
        request_frame(digits, left_dot=None, right_dot=None)
    elif user_mode == "alarm_edit":
        # Alarm HH:MM is shown in the time positions; seconds pair shows
        # 01=enabled / 00=disabled while the enable field is selected.
        status = 1 if edit_alarm_enabled else 0
        digits = [edit_alarm_hour // 10, edit_alarm_hour % 10, None,
                  edit_alarm_minute // 10, edit_alarm_minute % 10, None,
                  status // 10, status % 10]
        if not blink_visible:
            if edit_stage == 1:
                digits[0] = None; digits[1] = None
            elif edit_stage == 2:
                digits[3] = None; digits[4] = None
            elif edit_stage == 3:
                digits[6] = None; digits[7] = None
        set_rhd_colon_mux(True)
        request_frame(digits, left_dot=None, right_dot=None)


def handle_edit_rotation(delta):
    global edit_hours, edit_minutes, edit_seconds
    global edit_alarm_hour, edit_alarm_minute, edit_alarm_enabled
    if user_mode == "time_edit":
        if edit_stage == 1:
            edit_hours = (edit_hours + delta) % 24
            log("[TIME EDIT] Hours:", edit_hours)
        elif edit_stage == 2:
            edit_minutes = (edit_minutes + delta) % 60
            log("[TIME EDIT] Minutes:", edit_minutes)
        elif edit_stage == 3:
            edit_seconds = (edit_seconds + delta) % 60
            log("[TIME EDIT] Seconds:", edit_seconds)
    elif user_mode == "date_edit":
        global edit_year, edit_month, edit_day
        if edit_stage == 1:
            limit = days_in_month(edit_year, edit_month)
            edit_day = ((edit_day - 1 + delta) % limit) + 1
            log("[DATE EDIT] Day:", edit_day)
        elif edit_stage == 2:
            edit_month = ((edit_month - 1 + delta) % 12) + 1
            edit_day = min(edit_day, days_in_month(edit_year, edit_month))
            log("[DATE EDIT] Month:", edit_month)
        elif edit_stage == 3:
            edit_year = 2000 + ((edit_year - 2000 + delta) % 100)
            edit_day = min(edit_day, days_in_month(edit_year, edit_month))
            log("[DATE EDIT] Year:", edit_year)
    elif user_mode == "alarm_edit":
        if edit_stage == 1:
            edit_alarm_hour = (edit_alarm_hour + delta) % 24
            log("[ALARM EDIT] Hour:", edit_alarm_hour)
        elif edit_stage == 2:
            edit_alarm_minute = (edit_alarm_minute + delta) % 60
            log("[ALARM EDIT] Minute:", edit_alarm_minute)
        elif edit_stage == 3:
            edit_alarm_enabled = (delta > 0)
            log("[ALARM EDIT] Enabled:", edit_alarm_enabled)


def handle_edit_click(now):
    global edit_stage, user_mode
    global alarm_hour, alarm_minute, alarm_enabled
    global last_rtc_poll, edit_blink_start, cached_datetime
    global alarm_last_fired_date, alarm_dismissed_date

    if user_mode == "time_edit":
        if edit_stage < 3:
            edit_stage += 1
            edit_blink_start = now
            labels = ("", "hours", "minutes", "seconds")
            log("[TIME EDIT] Now editing", labels[edit_stage])
            request_edit_frame(now)
            return
        try:
            write_rtc_local(cached_datetime[0], cached_datetime[1], cached_datetime[2],
                            edit_hours, edit_minutes, edit_seconds)
            cached_datetime = utc_to_uk_local(rtc_last_utc)
            mark_rtc_good()
            user_mode = "clock"
            last_rtc_poll = 0
            log("[TIME EDIT] Saved; RTC continues from edited time.")
            request_clock_frame()
        except Exception as error:
            log("[TIME EDIT] SAVE ERROR:", repr(error))
        return

    if user_mode == "date_edit":
        if edit_stage < 3:
            edit_stage += 1
            edit_blink_start = now
            labels = ("", "day", "month", "year")
            log("[DATE EDIT] Now editing", labels[edit_stage])
            request_edit_frame(now)
            return
        try:
            write_rtc_local(
                edit_year, edit_month, edit_day,
                cached_datetime[3], cached_datetime[4], cached_datetime[5]
            )
            cached_datetime = utc_to_uk_local(rtc_last_utc)
            mark_rtc_good()
            user_mode = "clock"
            last_rtc_poll = 0
            log("[DATE EDIT] Saved; DS3231 calendar updated.")
            request_clock_frame()
        except Exception as error:
            log("[DATE EDIT] SAVE ERROR:", repr(error))
        return

    if user_mode == "alarm_edit":
        if edit_stage < 3:
            edit_stage += 1
            edit_blink_start = now
            labels = ("", "hours", "minutes", "enabled")
            log("[ALARM EDIT] Now editing", labels[edit_stage])
            request_edit_frame(now)
            return
        previous_alarm = (alarm_hour, alarm_minute, alarm_enabled)
        alarm_hour = edit_alarm_hour
        alarm_minute = edit_alarm_minute
        alarm_enabled = edit_alarm_enabled
        try:
            save_alarm()
            log("[ALARM] Configured {:02d}:{:02d}; enabled={}".format(
                alarm_hour, alarm_minute, alarm_enabled))
        except Exception as error:
            # Keep RAM consistent with the last persistent settings if NVM
            # refuses the write or the read-back verification fails.
            alarm_hour, alarm_minute, alarm_enabled = previous_alarm
            log("[ALARM] SAVE ERROR; previous alarm settings retained:", repr(error))
        # A newly saved alarm must be able to ring today even if an earlier
        # alarm already fired / was dismissed today (state is kept in NVM and
        # would otherwise silently suppress it until tomorrow).
        alarm_last_fired_date = None
        alarm_dismissed_date = None
        persist_alarm_event_state("alarm re-armed by settings change")
        user_mode = "clock"
        request_clock_frame()


def dispatch_click_count(count, now):
    global user_mode, view_queue, view_kind, view_until, divergence_state, anti_state
    # Never let a delayed click/menu dispatch steal control while the alarm owns the clock.
    if user_mode != "clock" or alarm_ring_active:
        return

    # Cancel any information animation before opening a user mode.
    view_queue = []
    view_kind = None
    view_until = None
    divergence_state = None
    anti_state = None

    if count == 1:
        enter_alarm_edit(now)
    elif count == 2:
        enter_time_edit(now)
    elif count == 3:
        start_divergence(now, after=None)
        view_kind = "divergence"
    elif count == 4:
        start_info_sequence(now, manual=True)
    elif count == 5:
        enter_date_edit(now)
    else:
        log("[MENU] {} clicks: no action. Use 1=alarm, 2=time, 3=divergence, 4=date/info, 5=edit date.".format(count))
        request_clock_frame()


# ============================================================================
# FRAME RENDERER STATE / SCHEDULER
# ============================================================================

cached_datetime = None
last_rtc_poll = 0.0
rtc_next_retry_ms = 0
rtc_boot_available = False
last_hour_key = None
anti_pending = False
last_frame_request_ms = 0
last_clock_request_dt = None


def start_hourly_anti_poison(now):
    global anti_state
    if anti_state is None and user_mode == "clock" and not alarm_ring_active:
        start_anti_poison(now, ANTI_POISON_PASSES, "hourly cathode exercise")


# ============================================================================
# ENCODER / BUTTON POLLING (RUN FIRST, EVERY MAIN-LOOP ITERATION)
# ============================================================================


def poll_button(now):
    """Drain all queued GP6 events and time them from their hardware timestamps."""
    global button_down_at, button_was_alarm, pending_clicks, pending_click_deadline
    global buzzer, cached_datetime, user_mode

    while True:
        event = button.events.get()
        if event is None:
            break

        # keypad.Event.timestamp is in the supervisor.ticks_ms() timebase.
        # Convert its age to the clock's extended monotonic millisecond timebase.
        current_ticks = supervisor.ticks_ms()
        if event.timestamp is None:
            event_age = 0
        else:
            event_age = ticks_diff(current_ticks, event.timestamp)
            if event_age < 0:
                event_age = 0
        event_now = now - event_age

        if event.pressed:
            button_down_at = event_now
            button_was_alarm = alarm_ring_active
            if alarm_ring_active:
                # One push dismisses the alarm immediately; consume its release.
                dismiss_alarm_for_today()
                button_was_alarm = True
                log("[BUTTON] Alarm dismissed by encoder press.")
            else:
                buzzer.value = False  # Existing active-low press feedback.
            log("[BUTTON] PRESSED")

        elif event.released:
            press_duration = (0.0 if button_down_at is None
                              else event_now - button_down_at)
            button_down_at = None
            buzzer.value = True
            log("[BUTTON] RELEASED")

            if button_was_alarm:
                button_was_alarm = False
                continue

            if user_mode in ("time_edit", "alarm_edit", "date_edit"):
                if press_duration >= LONG_PRESS_MS:
                    log("[MENU] Edit cancelled; changes discarded.")
                    user_mode = "clock"
                    request_clock_frame()
                else:
                    handle_edit_click(event_now)
                continue

            if press_duration >= LONG_PRESS_MS:
                pending_clicks = 0
                reboot_clock("long press: restarting to re-run the boot-time NTP sync")
                continue

            pending_clicks += 1
            pending_click_deadline = event_now + MULTICLICK_WINDOW_MS

    # CircuitPython exposes EventQueue.overflowed. Draining it every main-loop
    # pass should prevent overflow; if one ever occurs, report and clear it.
    if button.events.overflowed:
        log("[BUTTON] WARNING: GP6 event queue overflowed; stale queued events cleared.")
        button.events.clear()


# ============================================================================
# DISPLAY TASKS / EVENT LOOP
# ============================================================================


def clock_is_idle():
    """True when nothing the user could be looking at would be interrupted."""
    return (user_mode == "clock" and not alarm_ring_active and
            anti_state is None and divergence_state is None and
            view_kind is None and pending_clicks == 0)


BOOT_SYNC_RETRY_MS = 5 * 60 * 1000


def service_boot_sync_retry(now):
    """The boot sync failed while the DS3231 cannot be trusted (dead battery after
    a power cut, router still down): restart to try again, at most every 5 min.
    A healthy DS3231 never triggers this; it is simply corrected on a later boot."""
    if (handoff.rtc_untrusted and not handoff.ntp_boot_synced and
            now > BOOT_SYNC_RETRY_MS and clock_is_idle()):
        reboot_clock("boot-time NTP sync failed and the DS3231 is untrusted; retrying")


def reboot_clock(reason):
    """Controlled restart: silence the buzzer, blank every tube, hard reset."""
    log("[REBOOT]", reason)
    try:
        buzzer.value = True
        safe_blank_all()
    except Exception as error:
        log("[REBOOT] Blanking before reset failed:", repr(error))
    time.sleep(0.2)
    microcontroller.reset()


def perform_scheduled_jobs(now):
    global last_hour_key, anti_pending
    if cached_datetime is None:
        return

    year, month, day, hours, minutes, seconds = cached_datetime
    today = date_key(year, month, day)
    hour_key = today * 100 + hours

    # The supplied repository's routine is called when the minute digits are 59.
    # Run once per hour during that minute, rather than every RTC poll.
    if minutes == 59 and last_hour_key != hour_key:
        last_hour_key = hour_key

        # The maintenance sequence starts at xx:59 and lasts about 52 seconds.
        # If the enabled alarm is due at the very next HH:00, skip this one
        # cycle so it cannot overlap the alarm animation. The next xx:59 check
        # (one hour later) is unaffected and maintenance resumes normally.
        next_hour = (hours + 1) % 24
        alarm_at_next_hour = (
            alarm_enabled and
            alarm_minute == 0 and
            alarm_hour == next_hour
        )

        if alarm_at_next_hour:
            anti_pending = False
            log("[CATHODE] Skipping this hourly sequence because the alarm is due at {:02d}:00; next hourly sequence remains enabled.".format(
                next_hour))
        elif alarm_ring_active:
            # Never defer a maintenance run until after the user dismisses an
            # alarm; that would interrupt the return to normal timekeeping.
            anti_pending = False
            log("[CATHODE] Skipping this hourly sequence while the alarm is active; next hourly sequence remains enabled.")
        elif user_mode == "clock":
            start_hourly_anti_poison(now)
        else:
            anti_pending = True

    # The upstream project's automatic per-minute information carousel is
    # intentionally disabled in this clock build (it interrupted timekeeping).
    # The same information sequence remains available via four button clicks.

    # Housekeeping reboot every Sunday (it also re-runs the boot-time NTP sync).
    # The uptime guard makes a reboot loop impossible.
    if (hours == REBOOT_HOUR and minutes == REBOOT_MINUTE and
            now > REBOOT_MIN_UPTIME_MS and clock_is_idle() and
            weekday_sunday0(year, month, day) == 0):
        reboot_clock("weekly housekeeping reboot")


rtc_anchor_utc = None
rtc_anchor_ms = 0
rtc_freerun_active = False
rtc_freerun_last_elapsed = -1


def _advance_datetime(dt, seconds):
    """Calendar arithmetic only (no DST): UTC tuple + whole seconds."""
    days = date_ordinal(dt[0], dt[1], dt[2]) - date_ordinal(1970, 1, 1)
    epoch = days * 86400 + dt[3] * 3600 + dt[4] * 60 + dt[5] + seconds
    return utc_tuple_from_epoch(epoch)


def mark_rtc_good():
    """Call right after cached_datetime was set from a trusted source."""
    global rtc_anchor_utc, rtc_anchor_ms
    global rtc_freerun_active, rtc_freerun_last_elapsed
    if rtc_freerun_active:
        log("[RTC] Time source restored; free-run ended.")
    rtc_anchor_utc = rtc_last_utc
    rtc_anchor_ms = monotonic_ms()
    rtc_freerun_active = False
    rtc_freerun_last_elapsed = -1


def start_rtc_freerun():
    global rtc_freerun_active, rtc_freerun_last_elapsed
    rtc_freerun_active = True
    rtc_freerun_last_elapsed = -1
    log("[RTC] Reads failing; free-running from the Pico clock (display and alarm continue).")


def rtc_freerun_tick(now):
    """Advance the displayed time once per second while the DS3231 is unreadable."""
    global cached_datetime, rtc_freerun_last_elapsed
    if not rtc_freerun_active or rtc_anchor_utc is None:
        return
    elapsed = (now - rtc_anchor_ms) // 1000
    if elapsed > RTC_FREERUN_MAX_SECONDS:
        if cached_datetime is not None:
            cached_datetime = None
            log("[RTC] No valid DS3231 reading for too long; blanking display to flag a fault.")
        return
    if elapsed == rtc_freerun_last_elapsed:
        return
    rtc_freerun_last_elapsed = elapsed
    # Advance the UTC anchor, then convert, so a GMT/BST change during a
    # free-run is still handled.
    cached_datetime = utc_to_uk_local(_advance_datetime(rtc_anchor_utc, elapsed))
    check_alarm(now, cached_datetime)
    perform_scheduled_jobs(now)


def refresh_rtc_if_due(now):
    global cached_datetime, last_rtc_poll, rtc_next_retry_ms
    global alarm_ring_active
    # RTC uses GP0/GP1, separate from the EC11 GPIOs. Always poll on schedule;
    # encoder movement must not stop timekeeping or alarm checks.
    if rtc_freerun_active:
        rtc_freerun_tick(now)
    if now < rtc_next_retry_ms:
        return
    if now - last_rtc_poll < RTC_POLL_INTERVAL_MS:
        return
    last_rtc_poll = now
    try:
        rtc_was_unavailable = cached_datetime is None
        new_dt = read_rtc_datetime()
        cached_datetime = new_dt
        mark_rtc_good()
        rtc_next_retry_ms = 0
        # If an alarm was restored as active while the RTC was unavailable
        # during boot, clear it only when the first valid RTC reading proves
        # that the saved alarm belongs to a previous calendar day. Once an
        # alarm is already running with a valid RTC, it continues until GP6.
        if rtc_was_unavailable and alarm_ring_active:
            recovered_date = date_key(new_dt[0], new_dt[1], new_dt[2])
            if alarm_last_fired_date != recovered_date:
                alarm_ring_active = False
                buzzer.value = True
                persist_alarm_event_state("stale ring cleared after RTC recovery")
                log("[ALARM STATE] Previous-day ring cleared after RTC recovered.")
        check_alarm(now, cached_datetime)
        perform_scheduled_jobs(now)
    except Exception as error:
        rtc_next_retry_ms = now + RTC_RETRY_BACKOFF_MS
        log("[RTC] Read error; retrying in {} ms: {}".format(
            RTC_RETRY_BACKOFF_MS, repr(error)))
        if (cached_datetime is not None and rtc_anchor_utc is not None
                and not rtc_freerun_active):
            start_rtc_freerun()
        rtc_freerun_tick(now)


def safe_for_background_io(now):
    # Time-only quiet guard: never block the clock indefinitely because the
    # encoder state machine is waiting for RESTING. If a detent transition is
    # missed, clock scheduling and display rendering still resume 25 ms after
    # the last observed GP4/GP5 change. Encoder sampling itself remains in the
    # main loop on every pass and its reference state machine is unchanged.
    return (now - last_encoder_edge_time) >= ENCODER_IDLE_GUARD_MS


def service_render(now):
    global render_retry_after_ms, render_error_count
    if not tube_hardware_ready:
        return
    # The PCA9535 display bus (GP2/GP3) is independent of the EC11 GPIOs.
    # Never make display refresh depend on an encoder quiet window: even a
    # bouncing/stuck encoder must not leave the Nixie display blank.
    if render_pending and now >= render_retry_after_ms:
        try:
            render_pending_frame()
            render_error_count = 0
            render_retry_after_ms = 0
        except Exception as error:
            render_error_count += 1
            # Any partial multi-chip update is treated as unsafe: blank both
            # dot banks and both PCA9535 output banks before retrying the same
            # still-queued, already-validated frame.
            try:
                emergency_blank_hardware()
            except Exception as blank_error:
                log("[DISPLAY SAFETY] Emergency blank sequence also failed:", repr(blank_error))
            delay = min(5000, 250 * render_error_count)
            render_retry_after_ms = now + delay
            log("[DISPLAY] Render failed; all outputs commanded blank; retry in {} ms:".format(
                delay), repr(error))




# ============================================================================
# PERIODIC RUNTIME MEMORY MAINTENANCE
# ============================================================================

GC_INTERVAL_MS = 6 * 60 * 60 * 1000
last_gc_ms = 0


def service_runtime_maintenance(now):
    global last_gc_ms
    if (now - last_gc_ms < GC_INTERVAL_MS or
            render_pending or not tube_hardware_ready):
        return
    try:
        gc.collect()
        last_gc_ms = now
        try:
            free_bytes = gc.mem_free()
        except Exception:
            free_bytes = None
        log("[MEMORY] Periodic garbage collection complete; free bytes:", free_bytes)
    except Exception as error:
        log("[MEMORY] Garbage collection warning:", repr(error))
        last_gc_ms = now


# ============================================================================
# STARTUP AND MAIN
# ============================================================================

log("\n" + "=" * 55)
log("PICO 2 W - ADVANCED 8-TUBE IN-14 CLOCK (RHD COLON MUX / HOURLY CATHODE CARE)")
log("DS3231 GP0/GP1 | IO Zero 32 GP2/GP3")
log("EC11 GP4/GP5 | Button GP6 | Buzzer GP11 active LOW")
log("=" * 55)

try:
    pwm_load()
    validate_dot_mappings()
    validate_digit_mappings()
    blank_dot_banks(True, True)

    # Initialise digit driver outputs only after direct dot drivers have been
    # driven to the blank code. A short retry handles I2C/PCA power-up settling.
    try:
        initialise_tube_expanders_with_retry()
        safe_blank_all()
        tube_hardware_ready = True
        log("[DOT GPIO] Startup dot sweep disabled; dots first activate from live clock/animation frames.")
    except Exception as boot_error:
        # Do not crash-loop merely because an expander is late or temporarily
        # unavailable. Keep the independent dot drivers blank, start the RTC/alarm
        # services, and let the main loop retry a bounded controller reinitialisation.
        log("[BOOT WARNING] PCA9535 initialisation failed; display held blank while recovery is scheduled:", repr(boot_error))
        tube_hardware_ready = False
        try:
            # Best-effort blank of any PCA9535 bank that may have been partially
            # configured before the other expander failed.
            safe_blank_all()
        except Exception as blank_error:
            log("[BOOT WARNING] Full display blank could not be verified:", repr(blank_error))
            try:
                blank_dot_banks(True, True)
            except Exception as dot_error:
                log("[BOOT WARNING] Could not blank direct dot drivers:", repr(dot_error))
        schedule_i2c_recovery("tube", "PCA9535 initialisation did not complete")
    # Alarm settings are independent of RTC availability and can always be loaded.
    load_alarm()
    load_alarm_event_state()

    # Read the battery-backed RTC with bounded retries. A transient DS3231 startup
    # delay must not abort code.py before the main event loop starts. If the RTC is
    # unavailable, keep time unset (never invent a time); the boot sync in code.py rewrites the DS3231 on the next boot.
    cached_datetime = None
    rtc_boot_available = False
    for rtc_attempt in range(1, RTC_BOOT_RETRIES + 1):
        try:
            rtc_devices = i2c_scan(rtc_i2c)
            log("[RTC] Devices:", ["0x{:02X}".format(x) for x in rtc_devices])
            if RTC_ADDRESS not in rtc_devices:
                raise RuntimeError("DS3231 not detected at 0x68")
            cached_datetime = read_rtc_datetime()
            mark_rtc_good()
            rtc_status = read_rtc_registers(0x0F, 1)[0]
            rtc_boot_available = True
            log("[CLOCK] RTC (UTC) {} -> UK local {}".format(
                fmt_dt(rtc_last_utc), fmt_dt(cached_datetime)))
            if rtc_status & 0x80:
                log("[RTC] WARNING: DS3231 oscillator-stop flag is set; time may be stale until the next boot sync or manual setting.")
            else:
                log("[RTC] Oscillator-stop flag clear.")
            break
        except Exception as error:
            log("[BOOT] RTC initialisation attempt {}/{} failed: {}".format(
                rtc_attempt, RTC_BOOT_RETRIES, repr(error)))
            if rtc_attempt < RTC_BOOT_RETRIES:
                time.sleep(0.25)

    if not rtc_boot_available:
        log("[RTC] UNAVAILABLE at boot. Display stays blank until the RTC recovers.")

    if alarm_ring_active and cached_datetime is not None:
        boot_date_key = date_key(cached_datetime[0], cached_datetime[1], cached_datetime[2])
        if alarm_last_fired_date != boot_date_key:
            alarm_ring_active = False
            buzzer.value = True
            persist_alarm_event_state("stale active alarm cleared at boot")
            log("[ALARM STATE] Previous-day ring state cleared after RTC date check.")
        else:
            log("[ALARM STATE] Resuming an alarm that was active before reset.")
    now = monotonic_ms()
    # Startup dot sweep and loaded pair tests are intentionally disabled.
    # The first normal clock frame is requested by the main loop below.
    last_rtc_poll = now
    rtc_next_retry_ms = (0 if rtc_boot_available else now + RTC_RETRY_BACKOFF_MS)
    # If the Pico starts during minute 59, do not launch a second maintenance
    # sequence merely because the board was rebooted within that same hour.
    if cached_datetime is not None and cached_datetime[4] == 59:
        last_hour_key = (date_key(cached_datetime[0], cached_datetime[1], cached_datetime[2]) *
                         100 + cached_datetime[3])
    else:
        last_hour_key = None

    if cached_datetime is None:
        log("[CLOCK] No valid RTC time at boot. Display remains blank until the RTC recovers.")
    else:
        log("[CLOCK] RTC valid. Live clock will start immediately without a dot sweep.")

    # Main loop: encoder sampler is deliberately first and runs every iteration.
    log("[BOOT] Hardware initialisation complete; RHD-only colon multiplex is ready.")
    log("[ENCODER] Original standalone detent loop runs at 1 ms; accepted turns edit time/alarm/date only.")
    log("[BOOT] Display arbitration active; slower I2C work waits 25 ms after an observed GP4/GP5 transition.")
    log("[BOOT] RTC available:", rtc_boot_available)
    try:
        log("[BOOT] Last reset reason:", microcontroller.cpu.reset_reason)
    except Exception:
        pass

    # Show the clock before the (blocking) boot-time network step.
    if cached_datetime is not None and tube_hardware_ready and not alarm_ring_active:
        request_clock_frame()
        service_render(now)
        service_rhd_colon_mux(now)

    start_watchdog()

    while True:
        feed_watchdog()
        # ============================================================
        # THE USER'S EXACT EC11 SAMPLE / DETENT LOOP
        # GP4 = S1/A, GP5 = S2/B. Keep this sequence and state logic intact.
        # ============================================================

        # Enable both input buffers before sampling.

        set_input_enable(GP4_OFFSET, True)
        set_input_enable(GP5_OFFSET, True)

        # Read encoder.

        a = int(s1.value)
        b = int(s2.value)

        # Disable buffers after sampling.

        set_input_enable(GP4_OFFSET, False)
        set_input_enable(GP5_OFFSET, False)

        state = (a << 1) | b

        # --------------------------------------------------------
        # START OF MOVEMENT
        # --------------------------------------------------------

        if not waiting_for_rest and state != RESTING:

            if state == 2:          # 10
                direction = 1       # RIGHT

            elif state == 1:        # 01
                direction = -1      # LEFT

            waiting_for_rest = True

        # --------------------------------------------------------
        # RETURN TO RESTING STATE
        # --------------------------------------------------------

        elif waiting_for_rest and state == RESTING:

            detent_ticks = supervisor.ticks_ms()
            detent_age = ticks_diff(detent_ticks, last_count_ticks)

            if detent_age > 25 or detent_age < 0:

                position += direction

                if direction > 0:

                    print(
                        "RIGHT | Position:",
                        position
                    )

                elif direction < 0:

                    print(
                        "LEFT  | Position:",
                        position
                    )

                # Clock integration only: apply the already-accepted detent
                # to an editable field. It does not alter the reference logic.
                if direction and user_mode in ENCODER_EDIT_MODES:
                    handle_edit_rotation(direction)
                    request_edit_frame(monotonic_ms())
                elif direction and user_mode == "clock" and not alarm_ring_active:
                    change_brightness(direction)  # right = brighter

                last_count_ticks = detent_ticks

            direction = 0
            waiting_for_rest = False

        # Separate scheduler bookkeeping. It does not affect the encoder's
        # direction, detent, return-to-rest or 25 ms acceptance conditions.
        now = monotonic_ms()
        if state != last_encoder_raw_state:
            last_encoder_raw_state = state
            last_encoder_edge_time = now

        # 2. GPIO-only work remains live while the encoder is moving.
        service_rhd_colon_mux(now)

        # 3. GP6 uses its own background keypad scanner; drain its event queue
        # every pass so quick clicks cannot be left waiting behind old events.
        poll_button(now)

        # 4. Resolve click groups without doing I2C.
        if pending_clicks and now >= pending_click_deadline:
            count = pending_clicks
            pending_clicks = 0
            dispatch_click_count(count, now)

        # 5. Keep slow work away from the encoder's last observed A/B edge for
        # 25 ms. The exact reference detent state machine above still samples
        # every 1 ms; this guard affects only the slower clock/I2C tasks.
        if not safe_for_background_io(now):
            if alarm_ring_active:
                # Alarm takeover is the exception to the encoder quiet guard:
                # keep its continuous buzzer and random digit animation live.
                check_alarm(now, cached_datetime)
                service_alarm_animation(now)
                service_render(now)
            else:
                service_rhd_colon_mux(now)
            colon_sleep(0.001)
            continue

        # 6. Recover a repeatedly failing I2C controller only in normal clock
        # mode. Editing remains responsive; a pending recovery runs after exit.
        if user_mode not in ENCODER_EDIT_MODES:
            service_i2c_recovery(now)

        # 8. RTC and alarm scheduling use I2C; perform only outside the EC11 guard.
        refresh_rtc_if_due(now)

        # 9. Alarm has priority over decorative screens.
        if alarm_ring_active:
            check_alarm(now, cached_datetime)
            service_alarm_animation(now)
        else:
            if anti_state is not None:
                step_anti_poison(now)
            elif divergence_state is not None:
                step_divergence(now)
            elif view_kind in ("date", "misc", "days"):
                step_info_sequence(now)
            elif anti_pending and user_mode == "clock":
                anti_pending = False
                start_hourly_anti_poison(now)
            elif user_mode in ("time_edit", "alarm_edit", "date_edit"):
                if now - last_frame_request_ms >= FRAME_REQUEST_INTERVAL_MS:
                    last_frame_request_ms = now
                    request_edit_frame(now)
            elif user_mode == "clock":
                # Rebuild the frame on a new RTC reading, otherwise at most every
                # 50 ms. This avoids allocating fresh lists on every 1 ms pass.
                if (cached_datetime is not last_clock_request_dt or
                        now - last_frame_request_ms >= FRAME_REQUEST_INTERVAL_MS):
                    last_clock_request_dt = cached_datetime
                    last_frame_request_ms = now
                    request_clock_frame()

        # 10. Render and audit only when encoder movement has been quiet for 25 ms.
        service_render(now)
        service_rhd_colon_mux(now)
        if user_mode not in ENCODER_EDIT_MODES:
            audit_display_hardware(now)
        service_runtime_maintenance(now)
        service_pwm_save(now)
        service_boot_sync_retry(now)

        colon_sleep(0.001)

except BaseException as shutdown_error:
    # If an unexpected runtime exception or Ctrl-C stops the program, make a
    # best-effort attempt to silence the buzzer and blank all eight digit and
    # both dot drivers before propagating the error.
    try:
        buzzer.value = True
        safe_blank_all()
    except Exception as safe_error:
        log("[SAFE SHUTDOWN] Could not complete blanking:", repr(safe_error))
    if isinstance(shutdown_error, KeyboardInterrupt):
        # Ctrl-C at the REPL while developing: stop the watchdog and exit.
        stop_watchdog()
        raise
    # Any other failure: a headless clock must not sit dead. Show the reason
    # on the serial console, wait briefly, then hard-reset the board.
    try:
        import traceback
        traceback.print_exception(shutdown_error)
    except Exception:
        log("[CRASH] Unhandled exception:", repr(shutdown_error))
    log("[CRASH] Resetting in {} s.".format(CRASH_RESET_DELAY_SECONDS))
    for _ in range(int(CRASH_RESET_DELAY_SECONDS * 10)):
        feed_watchdog()
        time.sleep(0.1)
    microcontroller.reset()
