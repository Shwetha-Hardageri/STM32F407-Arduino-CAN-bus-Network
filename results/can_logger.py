#!/usr/bin/env python3
"""
Day 10 CAN logger / analyser.

  live from the STM32:   python can_logger.py --port COM5 --out run1 --duration 60
  from a saved text log: python can_logger.py --file saved.txt --out run1

Input lines (from logger.c on the STM32):
  F,<t_ms>,<R|T>,<id hex>,<dlc>,<data hex>      frame received (R) or sent (T) by the STM32
  L,<seq>,<dec_us>,<led_us>                     latency of one throttle step
  #DROP,<n>                                     log buffer overflow on the STM32

Outputs:  <out>_frames.csv   every frame, decoded
          <out>_busload.csv  bus load per second
          <out>_latency.csv  one row per latency step
          and a summary on the screen.

Bus load = bits on the bus per second / bus bit rate (default 125000, what this project uses).
  nominal  bits = 47 + 8*DLC            (SOF..EOF + 3 bit interframe space, no stuff bits)
  worst    bits = nominal + floor((34 + 8*DLC - 1) / 4)   (maximum number of stuff bits)
"""
import argparse
import csv
import statistics
import sys
import time
from collections import defaultdict


def crc8(data):                     # CRC-8 SAE-J1850, same as the Uno and the STM32
    c = 0xFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x1D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c ^ 0xFF


def frame_bits(dlc):
    nominal = 47 + 8 * dlc
    worst = nominal + (34 + 8 * dlc - 1) // 4
    return nominal, worst


def decode(fid, data):
    """returns (name, value, ok)"""
    if fid == 0x100 and len(data) == 3:
        ok = crc8(data[:2]) == data[2]
        return "throttle", round(data[0] * 100 / 255, 1), ("ok" if ok else "CRC_ERROR") + f" cnt={data[1]}"
    if fid == 0x200 and len(data) >= 2:
        return "temperature", ((data[0] << 8) | data[1]) / 10, "ok"
    if fid == 0x300 and len(data) >= 1:
        return "command", f"fan={data[0] & 1} lamp={(data[0] >> 1) & 1}", f"cnt={data[1] if len(data) > 1 else '-'}"
    if fid == 0x555:
        return "noise", data.hex(), "ok"
    if fid == 0x7DF:
        return "diag_request", data.hex(), "ok"
    if fid == 0x7E8:
        return "diag_response", data.hex(), "negative" if len(data) > 1 and data[1] == 0x7F else "positive"
    return "other", data.hex(), "ok"


def lines_from_port(port, baud, duration):
    import serial                    # pip install pyserial
    ser = serial.Serial(port, baud, timeout=1)
    end = time.time() + duration if duration else None
    try:
        while end is None or time.time() < end:
            raw = ser.readline()
            if raw:
                yield raw.decode("ascii", errors="ignore")
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


def lines_from_file(path):
    with open(path, "r", errors="ignore") as f:
        yield from f


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    src.add_argument("--file", help="text file with a saved log")
    ap.add_argument("--baud", type=int, default=115200, help="UART baud rate (default 115200)")
    ap.add_argument("--bus-baud", type=int, default=125000, help="CAN bit rate (default 125000)")
    ap.add_argument("--duration", type=float, default=60, help="seconds to record when using --port (0 = until Ctrl+C)")
    ap.add_argument("--out", default="canlog", help="output file prefix")
    a = ap.parse_args()

    lines = lines_from_port(a.port, a.baud, a.duration) if a.port else lines_from_file(a.file)

    frames, lat, drops = [], [], 0
    for ln in lines:
        ln = ln.strip()
        if not ln:
            continue
        p = ln.split(",")
        try:
            if p[0] == "F" and len(p) >= 5:
                t_ms, d, fid, dlc = int(p[1]), p[2], int(p[3], 16), int(p[4])
                data = bytes.fromhex(p[5]) if len(p) > 5 and p[5] else b""
                if len(data) != dlc:
                    continue                                   # damaged line
                frames.append((t_ms, d, fid, dlc, data))
            elif p[0] == "L" and len(p) == 4:
                lat.append(p)
            elif p[0] == "#DROP":
                drops = int(p[1])
        except (ValueError, IndexError):
            continue                                           # ignore garbled lines

    if not frames:
        sys.exit("no frames found in the input")

    # ---- frames.csv ----
    with open(f"{a.out}_frames.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", "dir", "id", "dlc", "data", "signal", "value", "info"])
        for t_ms, d, fid, dlc, data in frames:
            name, value, info = decode(fid, data)
            w.writerow([t_ms, d, f"0x{fid:03X}", dlc, data.hex(), name, value, info])

    # ---- bus load per second ----
    t0 = frames[0][0]
    nom, wor, cnt = defaultdict(int), defaultdict(int), defaultdict(int)
    for t_ms, d, fid, dlc, data in frames:
        s = (t_ms - t0) // 1000
        n, w_ = frame_bits(dlc)
        nom[s] += n; wor[s] += w_; cnt[s] += 1
    last = max(nom)
    secs = range(0, last)                                      # the last second is incomplete, leave it out
    if len(secs) == 0:
        secs = range(0, last + 1)
    with open(f"{a.out}_busload.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["second", "frames", "bits_nominal", "bits_worst_case", "load_nominal_%", "load_worst_case_%"])
        for s in secs:
            w.writerow([s, cnt[s], nom[s], wor[s],
                        round(100 * nom[s] / a.bus_baud, 3), round(100 * wor[s] / a.bus_baud, 3)])
    loads = [100 * nom[s] / a.bus_baud for s in secs]
    loads_w = [100 * wor[s] / a.bus_baud for s in secs]

    # ---- per-ID statistics ----
    per = defaultdict(list)
    for t_ms, d, fid, dlc, data in frames:
        per[(fid, d)].append(t_ms)
    span = (frames[-1][0] - t0) / 1000 or 1

    print(f"\n=== {len(frames)} frames in {span:.1f} s  (input: {a.port or a.file}) ===")
    print(f"{'ID':>6} {'dir':>3} {'count':>6} {'rate/s':>7} {'period ms (min / mean / max)':>30}")
    for (fid, d), ts in sorted(per.items()):
        gaps = [b - a_ for a_, b in zip(ts, ts[1:])]
        pr = f"{min(gaps)} / {statistics.mean(gaps):.1f} / {max(gaps)}" if gaps else "-"
        print(f"0x{fid:03X} {d:>3} {len(ts):>6} {len(ts) / span:>7.1f} {pr:>30}")

    print(f"\nBus load at {a.bus_baud} bit/s over {len(list(secs))} full seconds:")
    print(f"  nominal    mean {statistics.mean(loads):.2f} %   peak {max(loads):.2f} %")
    print(f"  worst case mean {statistics.mean(loads_w):.2f} %   peak {max(loads_w):.2f} %   (maximum bit stuffing)")
    print("  note: the STM32 only sees frames that pass its filters. For a true bus load set DASH_FILTERS 0 on the STM32.")
    ids = {fid for (fid, _d) in per}
    if ids == {0x100, 0x200, 0x7E8} or ids <= {0x100, 0x200, 0x300, 0x7DF, 0x7E8}:
        print("  warning: 0x555 is missing, so the STM32 filters were probably on and this is a lower bound.")

    # ---- integrity check of the throttle frames in the log ----
    thr = [(t, d_[1], d_[2]) for t, d, fid, dlc, d_ in [(x[0], x[1], x[2], x[3], x[4]) for x in frames] if fid == 0x100 and len(d_) == 3]
    bad = sum(1 for t, c, k in thr if False)
    crc_bad = sum(1 for x in frames if x[2] == 0x100 and len(x[4]) == 3 and crc8(x[4][:2]) != x[4][2])
    print(f"\nThrottle frames: {sum(1 for x in frames if x[2] == 0x100)}, CRC errors in the log: {crc_bad}")

    # ---- latency ----
    rows, dec, led, to = [], [], [], 0
    for p in lat:
        if p[2] == "timeout":
            to += 1; rows.append([p[1], "", "", "timeout"])
        else:
            dec.append(int(p[2])); led.append(int(p[3])); rows.append([p[1], p[2], p[3], "ok"])
    with open(f"{a.out}_latency.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["step", "edge_to_decoded_us", "edge_to_led_us", "status"])
        w.writerows(rows)
    if lat:
        print(f"\nLatency, {len(dec)} steps ok, {to} timeouts (stimulus edge on PD0 -> ...):")
        if dec:
            for name, v in (("frame decoded", dec), ("LED written ", led)):
                print(f"  {name}: min {min(v) / 1000:.1f} ms   mean {statistics.mean(v) / 1000:.1f} ms   max {max(v) / 1000:.1f} ms")
    if drops:
        print(f"\nWARNING: the STM32 log buffer overflowed ({drops} bytes lost). Lower the traffic or raise LOG_BAUD.")
    print(f"\nwritten: {a.out}_frames.csv, {a.out}_busload.csv, {a.out}_latency.csv")


if __name__ == "__main__":
    main()
