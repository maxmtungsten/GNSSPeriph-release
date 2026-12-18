#!/usr/bin/env python3
"""
Read the Here4 UBX tee (SER_UBX_TEE=1) from a serial port and print the
jamming / spoofing state.

The Here4 copies three u-blox messages, unmodified, to its external serial
port at 115200 8N1:

    NAV-PVT  (0x01 0x07)  position / velocity / time, 5 Hz
    SEC-SIG  (0x27 0x09)  jamming and spoofing detector state, 1 Hz
    MON-RF   (0x0A 0x38)  per-RF-block AGC and CW interference, 1 Hz

Wiring: Here4 TX -> Pi RX (GPIO 15, pin 10) and GND. The tee is output only.

Usage:
    python3 ubx_tee_reader.py                      # /dev/ttyAMA0, 115200
    python3 ubx_tee_reader.py --port /dev/ttyAMA0 --pvt-every 5
    python3 ubx_tee_reader.py --record capture.ubx # also save the raw bytes
    python3 ubx_tee_reader.py --replay capture.ubx # parse a saved capture

Needs pyserial (python3 -m pip install pyserial) unless --replay is used.

SEC-SIG layout: version 1 is from the u-blox F9 HPG L1L5 1.40 interface
description. Version 2, which the NEO-F9P sends on HPG L1L5 1.41, is taken
from the u-blox X20 HPG 2.02 interface description; no public F9 document
for it was found, but it matches the bytes the receiver sends.
"""

import argparse
import struct
import sys
import time

JAM_STATE = {
    0: "unknown",
    1: "no jamming indicated",
    2: "WARNING: jamming indicated",
    3: "CRITICAL: jamming indicated, no fix",  # version 1 only
}
SPF_STATE = {
    0: "unknown",
    1: "no spoofing indicated",
    2: "SPOOFING INDICATED",
    3: "SPOOFING AFFIRMED",
}
FIX_TYPE = {0: "no fix", 1: "dead reckoning", 2: "2D", 3: "3D",
            4: "GNSS+DR", 5: "time only"}
ANT_STATUS = {0: "init", 1: "unknown", 2: "ok", 3: "short", 4: "open"}
CARR_SOLN = {0: "", 1: " RTK float", 2: " RTK fixed"}


class UBXFramer:
    """Turns a byte stream into (class, id, payload) for checksum-valid frames."""

    MAX_PAYLOAD = 4096

    def __init__(self):
        self.buf = bytearray()
        self.bad_checksums = 0

    def feed(self, data):
        self.buf += data
        buf = self.buf
        while True:
            start = buf.find(b"\xb5\x62")
            if start < 0:
                # keep a trailing 0xB5 in case 0x62 is the next byte to arrive
                del buf[:len(buf) - 1 if buf.endswith(b"\xb5") else len(buf)]
                return
            del buf[:start]
            if len(buf) < 6:
                return
            length = buf[4] | (buf[5] << 8)
            if length > self.MAX_PAYLOAD:
                del buf[:2]  # not a real header, resync
                continue
            if len(buf) < length + 8:
                return
            ck_a = ck_b = 0
            for b in buf[2:6 + length]:
                ck_a = (ck_a + b) & 0xFF
                ck_b = (ck_b + ck_a) & 0xFF
            if (ck_a, ck_b) != (buf[6 + length], buf[7 + length]):
                self.bad_checksums += 1
                del buf[:2]
                continue
            frame = (buf[2], buf[3], bytes(buf[6:6 + length]))
            del buf[:length + 8]
            yield frame


def parse_sec_sig(p):
    """Returns a dict, or None if the payload is not a known version."""
    if len(p) < 4:
        return None
    version = p[0]
    if version == 1 and len(p) >= 12:
        return {
            "version": 1,
            "jam_det_enabled": bool(p[4] & 0x01),
            "jam_state": (p[4] >> 1) & 0x03,
            "spf_det_enabled": bool(p[8] & 0x01),
            "spf_state": (p[8] >> 1) & 0x07,
            "bands": [],
        }
    if version == 2:
        flags = p[1]
        count = p[3]
        if len(p) < 4 + 4 * count:
            return None
        bands = []
        for n in range(count):
            value = struct.unpack_from("<I", p, 4 + 4 * n)[0]
            bands.append({"freq_khz": value & 0xFFFFFF,
                          "jammed": bool((value >> 24) & 0x01)})
        return {
            "version": 2,
            "jam_det_enabled": bool(flags & 0x01),
            "jam_state": (flags >> 1) & 0x03,
            "spf_det_enabled": bool((flags >> 3) & 0x01),
            "spf_state": (flags >> 4) & 0x07,
            "bands": bands,
        }
    return None


def parse_mon_rf(p):
    if len(p) < 4 or len(p) < 4 + 24 * p[1]:
        return None
    blocks = []
    for n in range(p[1]):
        b = p[4 + 24 * n:28 + 24 * n]
        noise, agc = struct.unpack_from("<HH", b, 12)
        blocks.append({
            "block_id": b[0],
            "ant_status": b[2],
            "noise_per_ms": noise,
            "agc_percent": 100.0 * agc / 8191.0,
            "cw_suppression": b[16],  # 0 = no CW jamming, 255 = strong
        })
    return {"version": p[0], "blocks": blocks}


def parse_nav_pvt(p):
    if len(p) < 92:
        return None
    year, month, day, hour, minute, sec, valid = struct.unpack_from("<HBBBBBB", p, 4)
    fix_type, flags, _flags2, num_sv = struct.unpack_from("<BBBB", p, 20)
    lon, lat, _height, h_msl, h_acc, v_acc = struct.unpack_from("<iiiiII", p, 24)
    g_speed = struct.unpack_from("<i", p, 60)[0]
    return {
        "utc": "%04u-%02u-%02u %02u:%02u:%02u" % (year, month, day, hour, minute, sec)
               if (valid & 0x03) == 0x03 else None,
        "fix_type": fix_type,
        "fix_ok": bool(flags & 0x01),
        "carr_soln": (flags >> 6) & 0x03,
        "num_sv": num_sv,
        "lat": lat * 1e-7,
        "lon": lon * 1e-7,
        "alt_msl_m": h_msl * 1e-3,
        "h_acc_m": h_acc * 1e-3,
        "v_acc_m": v_acc * 1e-3,
        "ground_speed_ms": g_speed * 1e-3,
    }


def format_sec_sig(m):
    def det(on):
        return "" if on else " (detector off)"
    alert = (m["jam_state"] >= 2 or m["spf_state"] >= 2 or
             any(b["jammed"] for b in m["bands"]))
    line = "%sSEC-SIG  jamming: %s%s | spoofing: %s%s" % (
        "!! " if alert else "",
        JAM_STATE.get(m["jam_state"], "state %u" % m["jam_state"]),
        det(m["jam_det_enabled"]),
        SPF_STATE.get(m["spf_state"], "state %u" % m["spf_state"]),
        det(m["spf_det_enabled"]))
    if m["bands"]:
        line += " | " + ", ".join(
            "%.3f MHz %s" % (b["freq_khz"] / 1000.0, "JAMMED" if b["jammed"] else "ok")
            for b in m["bands"])
    return line


def format_mon_rf(m):
    return "MON-RF   " + " | ".join(
        "block %u: antenna %s, AGC %.0f%%, CW %u/255, noise %u" % (
            b["block_id"], ANT_STATUS.get(b["ant_status"], "?"),
            b["agc_percent"], b["cw_suppression"], b["noise_per_ms"])
        for b in m["blocks"])


def format_nav_pvt(m):
    fix = FIX_TYPE.get(m["fix_type"], "fix %u" % m["fix_type"]) + CARR_SOLN[min(m["carr_soln"], 2)]
    line = "NAV-PVT  %s, %u sats" % (fix, m["num_sv"])
    if m["fix_ok"]:
        line += ", %.7f %.7f, %.1f m MSL, hAcc %.2f m, %.2f m/s" % (
            m["lat"], m["lon"], m["alt_msl_m"], m["h_acc_m"], m["ground_speed_ms"])
    if m["utc"]:
        line += ", UTC " + m["utc"]
    return line


def byte_chunks(args):
    """Yields chunks of raw bytes from the serial port or a replay file."""
    if args.replay:
        with open(args.replay, "rb") as f:
            while True:
                chunk = f.read(4096)
                if not chunk:
                    return
                yield chunk
    else:
        try:
            import serial
        except ImportError:
            sys.exit("pyserial is missing: python3 -m pip install pyserial")
        with serial.Serial(args.port, args.baud, timeout=0.2) as port:
            while True:
                yield port.read(4096)  # empty on timeout, which is fine


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument("--port", default="/dev/ttyAMA0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--pvt-every", type=int, default=5, metavar="N",
                    help="print every Nth NAV-PVT (default 5, i.e. about 1 Hz; 0 hides them)")
    ap.add_argument("--raw", action="store_true", help="also print each frame's payload as hex")
    ap.add_argument("--record", metavar="FILE", help="append the raw bytes to FILE")
    ap.add_argument("--replay", metavar="FILE", help="parse FILE instead of the serial port")
    args = ap.parse_args()

    framer = UBXFramer()
    record = open(args.record, "ab") if args.record else None
    pvt_count = 0
    last_data = time.monotonic()
    warned_silent = False

    try:
        for chunk in byte_chunks(args):
            now = time.monotonic()
            if chunk:
                last_data = now
                warned_silent = False
                if record:
                    record.write(chunk)
            elif now - last_data > 5 and not warned_silent:
                warned_silent = True
                print("no data for 5 s: is SER_UBX_TEE=1, the Here4 on CAN with a "
                      "node ID, and u-center passthrough closed?", file=sys.stderr)

            for cls, msg_id, payload in framer.feed(chunk):
                if (cls, msg_id) == (0x27, 0x09):
                    parsed = parse_sec_sig(payload)
                    text = format_sec_sig(parsed) if parsed else None
                elif (cls, msg_id) == (0x0A, 0x38):
                    parsed = parse_mon_rf(payload)
                    text = format_mon_rf(parsed) if parsed else None
                elif (cls, msg_id) == (0x01, 0x07):
                    pvt_count += 1
                    if args.pvt_every <= 0 or pvt_count % args.pvt_every:
                        continue
                    parsed = parse_nav_pvt(payload)
                    text = format_nav_pvt(parsed) if parsed else None
                else:
                    continue  # the tee does not send anything else we decode
                if text is None:
                    text = "UBX %02X-%02X  unrecognised layout, %u bytes: %s" % (
                        cls, msg_id, len(payload), payload.hex(" "))
                elif args.raw:
                    text += "\n         " + payload.hex(" ")
                print(time.strftime("%H:%M:%S"), text, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if record:
            record.close()
        if framer.bad_checksums:
            print("%u frame(s) dropped for bad checksum" % framer.bad_checksums,
                  file=sys.stderr)


if __name__ == "__main__":
    main()
