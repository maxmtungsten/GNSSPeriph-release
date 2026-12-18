#!/usr/bin/env python3
"""
Read the Here4 UBX tee (SER_UBX_TEE=1) from a serial port and print the
jamming / spoofing state. Framing and decoding are done by pyubx2.

The Here4 copies three u-blox messages, unmodified, to its external serial
port at 115200 8N1:

    NAV-PVT  (0x01 0x07)  position / velocity / time, 5 Hz
    SEC-SIG  (0x27 0x09)  jamming and spoofing detector state, 1 Hz
    MON-RF   (0x0A 0x38)  per-RF-block AGC and CW interference, 1 Hz

Wiring: Here4 TX -> Pi RX (GPIO 15, pin 10) and GND. The tee is output only.

Usage:
    python3 ubx_tee_reader.py                      # /dev/ttyAMA0, 115200
    python3 ubx_tee_reader.py --port /dev/ttyAMA0 --pvt-every 5
    python3 ubx_tee_reader.py --record capture.ubx # also save the UBX frames
    python3 ubx_tee_reader.py --replay capture.ubx # parse a saved capture

Needs pyubx2 and pyserial:
    python3 -m pip install pyubx2 pyserial

The NEO-F9P on HPG L1L5 1.41 sends the 20-byte version 2 SEC-SIG. pyubx2
picks the version 1 or version 2 layout from the message's version byte.
"""

import argparse
import sys
import time

from pyubx2 import ERR_LOG, UBX_PROTOCOL, VALCKSUM, UBXReader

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

# The serial read gives up after this long. pyubx2 drops a frame if a read
# times out part-way through it, so this must be well above the gap between
# bytes of one frame; the stream normally has a message every 200 ms.
SERIAL_TIMEOUT_S = 2.0
SILENCE_WARNING_S = 5.0


def group(msg, name, count):
    """Values of a repeated pyubx2 field: name_01, name_02, ..."""
    return [getattr(msg, "%s_%02u" % (name, n)) for n in range(1, count + 1)]


def format_sec_sig(m):
    def det(on):
        return "" if on else " (detector off)"
    # version 1 has no per-band list
    count = getattr(m, "jamNumCentFreqs", 0)
    bands = list(zip(group(m, "centFreq", count), group(m, "jammed", count)))
    alert = m.jammingState >= 2 or m.spoofingState >= 2 or any(j for _, j in bands)
    line = "%sSEC-SIG  jamming: %s%s | spoofing: %s%s" % (
        "!! " if alert else "",
        JAM_STATE.get(m.jammingState, "state %u" % m.jammingState),
        det(m.jamDetEnabled),
        SPF_STATE.get(m.spoofingState, "state %u" % m.spoofingState),
        det(m.spfDetEnabled))
    if bands:
        line += " | " + ", ".join(
            "%.3f MHz %s" % (khz / 1000.0, "JAMMED" if jammed else "ok")
            for khz, jammed in bands)
    return line


def format_mon_rf(m):
    n = m.nBlocks
    blocks = zip(group(m, "blockId", n), group(m, "antStatus", n),
                 group(m, "agcCnt", n), group(m, "jamInd", n),
                 group(m, "noisePerMS", n))
    # agcCnt is 0..8191; jamInd is u-blox's cwSuppression, 0 = none, 255 = strong
    return "MON-RF   " + " | ".join(
        "block %u: antenna %s, AGC %.0f%%, CW %u/255, noise %u" % (
            block, ANT_STATUS.get(ant, "?"), 100.0 * agc / 8191.0, cw, noise)
        for block, ant, agc, cw, noise in blocks)


def format_nav_pvt(m):
    fix = FIX_TYPE.get(m.fixType, "fix %u" % m.fixType) + CARR_SOLN.get(m.carrSoln, "")
    line = "NAV-PVT  %s, %u sats" % (fix, m.numSV)
    if m.gnssFixOk:
        # pyubx2 scales lat/lon to degrees; hMSL, hAcc are mm and gSpeed is mm/s
        line += ", %.7f %.7f, %.1f m MSL, hAcc %.2f m, %.2f m/s" % (
            m.lat, m.lon, m.hMSL / 1000.0, m.hAcc / 1000.0, m.gSpeed / 1000.0)
    if m.validDate and m.validTime:
        line += ", UTC %04u-%02u-%02u %02u:%02u:%02u" % (
            m.year, m.month, m.day, m.hour, m.min, m.second)
    return line


FORMATTERS = {
    "SEC-SIG": format_sec_sig,
    "MON-RF": format_mon_rf,
    "NAV-PVT": format_nav_pvt,
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument("--port", default="/dev/ttyAMA0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--pvt-every", type=int, default=5, metavar="N",
                    help="print every Nth NAV-PVT (default 5, i.e. about 1 Hz; 0 hides them)")
    ap.add_argument("--raw", action="store_true", help="also print each frame as hex")
    ap.add_argument("--record", metavar="FILE", help="append the received UBX frames to FILE")
    ap.add_argument("--replay", metavar="FILE", help="parse FILE instead of the serial port")
    args = ap.parse_args()

    if args.replay:
        stream = open(args.replay, "rb")
    else:
        import serial
        stream = serial.Serial(args.port, args.baud, timeout=SERIAL_TIMEOUT_S)

    errors = []
    reader = UBXReader(stream, protfilter=UBX_PROTOCOL, validate=VALCKSUM,
                       quitonerror=ERR_LOG, errorhandler=errors.append)
    record = open(args.record, "ab") if args.record else None
    pvt_count = 0
    last_data = time.monotonic()
    warned_silent = False

    try:
        while True:
            raw, msg = reader.read()
            if raw is None:
                # end of a replay file, or nothing arrived within the timeout
                if args.replay:
                    break
                if time.monotonic() - last_data > SILENCE_WARNING_S and not warned_silent:
                    warned_silent = True
                    print("no data for %.0f s: is SER_UBX_TEE=1, the Here4 on CAN with a "
                          "node ID, and u-center passthrough closed?" % SILENCE_WARNING_S,
                          file=sys.stderr)
                continue
            last_data = time.monotonic()
            warned_silent = False
            if record:
                record.write(raw)

            formatter = FORMATTERS.get(msg.identity)
            if formatter is None:
                continue  # the tee does not send anything else we decode
            if msg.identity == "NAV-PVT":
                pvt_count += 1
                if args.pvt_every <= 0 or pvt_count % args.pvt_every:
                    continue
            try:
                text = formatter(msg)
            except AttributeError as err:
                text = "%s  unexpected layout (%s): %s" % (msg.identity, err, msg)
            if args.raw:
                text += "\n         " + raw.hex(" ")
            print(time.strftime("%H:%M:%S"), text, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        if record:
            record.close()
        if errors:
            print("%u frame(s) dropped by pyubx2, last error: %s" % (len(errors), errors[-1]),
                  file=sys.stderr)


if __name__ == "__main__":
    main()
