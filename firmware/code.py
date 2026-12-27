# code.py - boot-time internet time sync, then the clock firmware (clock_main.py).
#
# WHY THIS EXISTS: on this board Wi-Fi traffic (DNS and NTP replies) stops
# working once a very large program (~130 KB+ of source) has been compiled, but
# works fine in a small program. So the sync is done here, BEFORE the big
# firmware is loaded, and the result is written to the DS3231 (UTC). The clock
# then runs from the DS3231 as before. The weekly Sunday reboot repeats this
# sync, so the DS3231 is corrected at least once a week.
#
# This file only ever sets the DS3231 to a UTC time that passed the same checks
# the firmware used. Any failure here is logged and the firmware starts anyway
# (the tubes stay dark until it does, so the whole sync is capped at ~30 s).
# If the sync fails AND the DS3231 cannot be trusted (battery died during a power
# cut), handoff.rtc_untrusted tells the firmware to reboot and retry.
import board
import digitalio

# Hold both dot decoders at the blank code (1111) while we work, and hand the
# pins over to the firmware (it would otherwise fail: "pin in use").
dot_pins = []
for _bank in ((18, 16, 17, 19), (13, 15, 14, 12)):
    _pins = []
    for _n in _bank:
        _p = digitalio.DigitalInOut(getattr(board, "GP" + str(_n)))
        _p.switch_to_output(value=True)
        _pins.append(_p)
    dot_pins.append(_pins)

import handoff
handoff.dot_pins = dot_pins

import gc
import os
import time
import busio
import microcontroller
import wifi
import socketpool

NTP_UNIX_OFFSET = 2208988800
HOSTS = (os.getenv("NTP_SERVER", "pool.ntp.org"), "time.cloudflare.com", "time.google.com")
LAST_RESORT_IPS = ("162.159.200.1", "162.159.200.123", "216.239.35.8")
WIFI_WAIT_S = 10            # Wi-Fi normally joins before this file even starts
DNS_UNTIL_S = 12            # no new DNS lookup after this many seconds
QUERY_UNTIL_S = 30          # no new NTP request after this many seconds

# A watchdog armed by a previous run survives a soft reboot (Ctrl-D in Thonny).
try:
    microcontroller.watchdog.deinit()
except Exception:
    pass


def log(*parts):
    print("[SYNC]", *parts)


def fmt(t):
    return "{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(*t)


def utc_from_epoch(e):
    """Unix seconds -> (Y, M, D, h, m, s), valid for 1970-2099 (civil-from-days)."""
    days, rem = divmod(e, 86400)
    z = days + 719468
    era = z // 146097
    doe = z - era * 146097
    yoe = (doe - doe // 1460 + doe // 36524 - doe // 146096) // 365
    doy = doe - (365 * yoe + yoe // 4 - yoe // 100)
    mp = (5 * doy + 2) // 153
    d = doy - (153 * mp + 2) // 5 + 1
    m = mp + 3 if mp < 10 else mp - 9
    y = yoe + era * 400 + (1 if m <= 2 else 0)
    return (y, m, d, rem // 3600, rem % 3600 // 60, rem % 60)


def epoch_from_utc(t):
    y, m, d, hh, mm, ss = t
    y -= m <= 2
    era = y // 400
    yoe = y - era * 400
    doy = (153 * (m - 3 if m > 2 else m + 9) + 2) // 5 + d - 1
    doe = yoe * 365 + yoe // 4 - yoe // 100 + doy
    return (era * 146097 + doe - 719468) * 86400 + hh * 3600 + mm * 60 + ss


def decode(resp, rtc_year):
    """Validate an NTP reply; return Unix UTC seconds. Same checks as the firmware."""
    if len(resp) < 48:
        raise ValueError("short reply")
    leap = (resp[0] >> 6) & 3
    version = (resp[0] >> 3) & 7
    mode = resp[0] & 7
    if leap == 3 or version not in (3, 4) or mode not in (4, 5):
        raise ValueError("bad header")
    if not 1 <= resp[1] <= 15:
        raise ValueError("server unsynchronised")
    secs = int.from_bytes(resp[40:44], "big")
    if secs == 0:
        raise ValueError("zero timestamp")
    if secs < NTP_UNIX_OFFSET:
        # 32-bit NTP seconds wrap on 7 Feb 2036; only believe it if the RTC agrees.
        if rtc_year is None or rtc_year < 2035:
            raise ValueError("era-1 timestamp implausible")
        secs += 1 << 32
    unix = secs - NTP_UNIX_OFFSET
    if not 1577836800 <= unix < 4102444800:     # 2020-01-01 .. 2100-01-01
        raise ValueError("timestamp out of range")
    return unix


def bcd(v):
    return ((v // 10) << 4) | (v % 10)


def unbcd(v):
    return (v >> 4) * 10 + (v & 15)


def rtc_read(i2c):
    """DS3231 -> (UTC tuple or None if not sane, oscillator-stop flag)."""
    try:
        while not i2c.try_lock():
            pass
        try:
            buf = bytearray(7)
            i2c.writeto_then_readfrom(0x68, b"\x00", buf)
            status = bytearray(1)
            i2c.writeto_then_readfrom(0x68, b"\x0f", status)
        finally:
            i2c.unlock()
        osf = bool(status[0] & 0x80)
        if buf[2] & 0x40:       # 12-hour mode: firmware handles it; here just skip
            return None, osf
        t = (2000 + unbcd(buf[6]), unbcd(buf[5] & 0x1F), unbcd(buf[4] & 0x3F),
             unbcd(buf[2] & 0x3F), unbcd(buf[1] & 0x7F), unbcd(buf[0] & 0x7F))
        if not (1 <= t[1] <= 12 and 1 <= t[2] <= 31 and t[3] < 24 and t[4] < 60 and t[5] < 60):
            return None, osf
        return t, osf
    except Exception:
        return None, True


def rtc_write(i2c, t):
    y, mo, d, hh, mi, ss = t
    weekday = (epoch_from_utc(t) // 86400 + 3) % 7 + 1      # ISO: Monday=1 .. Sunday=7
    data = bytes((0x00, bcd(ss), bcd(mi), bcd(hh), weekday, bcd(d), bcd(mo), bcd(y % 100)))
    while not i2c.try_lock():
        pass
    try:
        i2c.writeto(0x68, data)
        status = bytearray(1)
        i2c.writeto_then_readfrom(0x68, b"\x0f", status)
        if status[0] & 0x80:                                # clear oscillator-stop flag
            i2c.writeto(0x68, bytes((0x0F, status[0] & 0x7F)))
    finally:
        i2c.unlock()


def query(pool, ip, rtc_year):
    """One NTP request; returns Unix UTC seconds or raises."""
    packet = bytearray(48)
    packet[0] = 0x23                                        # LI 0, version 4, client
    buf = bytearray(48)
    s = pool.socket(pool.AF_INET, pool.SOCK_DGRAM)
    try:
        s.settimeout(0)
        s.sendto(packet, (ip, 123))
        end = time.monotonic() + 2.5
        while time.monotonic() < end:
            try:
                n, _ = s.recvfrom_into(buf)
                return decode(buf[:n], rtc_year)
            except OSError:
                time.sleep(0.005)
    finally:
        s.close()
    raise OSError("no reply")


def sync():
    started = time.monotonic()
    log("Boot-time internet time sync starting.")
    i2c = busio.I2C(board.GP1, board.GP0, frequency=100000)
    try:
        before, osf = rtc_read(i2c)
        log("DS3231 holds (UTC):", fmt(before) if before else "nothing valid",
            "(oscillator-stop flag SET)" if osf else "")
        # Untrusted = the DS3231 lost power / holds nothing sane / is far in the past.
        handoff.rtc_untrusted = bool(osf or before is None or before[0] < 2025)
        rtc_year = before[0] if before else None

        while time.monotonic() - started < WIFI_WAIT_S:
            try:
                if wifi.radio.connected and str(wifi.radio.ipv4_address) not in ("None", "0.0.0.0"):
                    break
            except Exception:
                pass
            time.sleep(0.2)
        else:
            log("Wi-Fi not connected after {} s; skipping (firmware still starts).".format(WIFI_WAIT_S))
            return
        log("Wi-Fi up: ip={} gw={} dns={} ({:.1f} s)".format(
            wifi.radio.ipv4_address, wifi.radio.ipv4_gateway, wifi.radio.ipv4_dns,
            time.monotonic() - started))

        pool = socketpool.SocketPool(wifi.radio)
        targets = []
        for host in HOSTS:
            if time.monotonic() - started > DNS_UNTIL_S:
                break
            try:
                targets.append((host, pool.getaddrinfo(host, 123)[0][4][0]))
            except Exception as e:
                log("DNS failed for", host, "-", repr(e))
        targets += [("fixed IP", ip) for ip in LAST_RESORT_IPS]

        unix = None
        for host, ip in targets:
            for attempt in (1, 2):
                if time.monotonic() - started > QUERY_UNTIL_S:
                    break
                try:
                    unix = query(pool, ip, rtc_year)
                    log("Reply from {} ({}).".format(host, ip))
                    break
                except Exception as e:
                    log("{} ({}) attempt {}: {}".format(host, ip, attempt, e))
            if unix is not None:
                break
        if unix is None:
            log("*** NTP FAILED: no valid reply. DS3231 time kept; clock keeps running from it. ***")
            return

        t = utc_from_epoch(unix)
        rtc_write(i2c, t)
        after, _ = rtc_read(i2c)
        if after is None or abs(epoch_from_utc(after) - unix) > 3:
            log("*** NTP reply OK but DS3231 readback does not match:", after, "***")
            return
        if before:
            off = epoch_from_utc(before) - unix
            log("DS3231 was {} s {} before this sync.".format(
                abs(off), "fast" if off > 0 else "slow" if off < 0 else "exact"))
        log("*** NTP WORKS: DS3231 set from the internet, now {} UTC (took {:.1f} s) ***".format(
            fmt(after), time.monotonic() - started))
        handoff.ntp_boot_synced = True
    finally:
        i2c.deinit()


try:
    sync()
except Exception as error:
    print("[SYNC] unexpected error, continuing:", repr(error))
if not handoff.ntp_boot_synced and handoff.rtc_untrusted:
    log("DS3231 is NOT trustworthy and the sync failed: the firmware will restart to retry.")
gc.collect()
print("[SYNC] Starting clock firmware (free memory {}).".format(gc.mem_free()))
try:
    import clock_main
except Exception as error:
    # A headless clock must not sit dead (missing/corrupt file, MemoryError, ...).
    # Ctrl-C is not caught here, so development is unaffected.
    print("[SYNC] clock_main failed to start:", repr(error))
    try:
        import traceback
        traceback.print_exception(error)
    except Exception:
        pass
    time.sleep(15)
    microcontroller.reset()
