#!/usr/bin/env python3
"""Tests decode.py with simulated captures: noise, timing errors and known messages."""
import os
import random
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import decode  # noqa: E402

random.seed(7)


def noise(us):
    out, total, level = [], 0, 1
    while total < us:
        n = 16 + int(random.expovariate(1 / 55))
        out.append(level * n)
        total += n
        level = -level
    return out


def message(payload, rate, jitter, flip=False, clock=1.0, sync="1101001110010001", whiten=False, preamble=4):
    frame = [len(payload)] + payload
    crc = decode.crc16(frame)
    frame += [crc >> 8, crc & 255]
    if whiten:
        frame = decode.unwhiten(frame)
    bits = "10" * (4 * preamble) + sync + "".join(format(b, "08b") for b in frame)
    if flip:
        bits = bits.translate(str.maketrans("01", "10"))
    width = 1e6 / rate * clock
    edges = [0.0] + [i * width + random.gauss(0, jitter * width) for i in range(1, len(bits)) if bits[i] != bits[i - 1]]
    edges.append(len(bits) * width)
    level = 1 if bits[0] == "1" else -1
    out = []
    for a, b in zip(edges, edges[1:]):
        out.append(level * max(1, int(b - a)))
        level = -level
    return out


def join(*parts):
    out = []
    for part in parts:
        for value in part:
            if out and (out[-1] > 0) == (value > 0):
                out[-1] += value
            else:
                out.append(value)
    return out


def valid(pulses):
    return [m["crc"][1][1:-2] for m in decode.decode(pulses) if m["crc"] and m["crc"][2]]


def run(name, tries, need, **options):
    ok = 0
    for _ in range(tries):
        payload = [random.getrandbits(8) for _ in range(random.randint(5, 16))]
        ok += payload in valid(join(noise(10000), message(payload, **options), noise(40000)))
    print("%-46s %d/%d %s" % (name, ok, tries, "ok" if ok >= need else "FAILED"))
    return ok >= need


results = [
    run("19.0 kbit/s, 6% timing error", 60, 57, rate=19000, jitter=0.06),
    run("19.0 kbit/s, 10% timing error", 60, 45, rate=19000, jitter=0.10),
    run("inverted", 40, 38, rate=19000, jitter=0.06, flip=True),
    run("clock 2% off", 40, 36, rate=19000, jitter=0.05, clock=1.02),
    run("whitened", 40, 38, rate=19000, jitter=0.05, whiten=True),
    run("4.8 kbit/s", 40, 38, rate=4800, jitter=0.05),
    run("38.4 kbit/s", 40, 36, rate=38400, jitter=0.05),
]
false = sum(len(valid(noise(300000))) for _ in range(60))
print("%-46s %d %s" % ("false messages in 18 s of pure noise", false, "ok" if false == 0 else "FAILED"))
results.append(false == 0)
unknown = 0
for _ in range(30):
    pulses = join(noise(8000), message([1, 2, 3, 4, 5, 6], 19000, 0.05, sync="0111011000010111"), noise(20000))
    unknown += any(not m["sync"] for m in decode.decode(pulses))
print("%-46s %d/30 %s" % ("other sync word still reported", unknown, "ok" if unknown >= 28 else "FAILED"))
results.append(unknown >= 28)
# whole path through a file in the app's format, two messages in one event
pulses = join(noise(9000), message([1, 1, 0x20, 0xD2], 19000, 0.05), noise(30000), message([1, 1, 0x20, 0xE6], 19000, 0.05), noise(50000))
with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "capture_test.txt")
    with open(path, "w") as handle:
        handle.write("ESBE Sniffer 1.8\nEVENT n=1 t_ms=5000 ch=1 freq=868050000 threshold=-80 peak=-45 above_ms=9 pulses=%d\nRSSI_ms: -45 -44\n" % len(pulses))
        for i in range(0, len(pulses), 256):
            handle.write("RAW_us: " + " ".join(map(str, pulses[i:i + 256])) + "\n")
        handle.write("END\n")
    decode.main([path])
    both = [valid(p) for _i, p in decode.load(path)] == [[[1, 1, 0x20, 0xD2], [1, 1, 0x20, 0xE6]]]
print("%-46s %s" % ("file with two messages", "ok" if both else "FAILED"))
results.append(both)
print("ALL OK" if all(results) else "SOMETHING FAILED")
sys.exit(not all(results))
