#!/usr/bin/env python3
"""Find radio messages in ESBE Sniffer captures (Listen and Packets) or Flipper RAW .sub files.

Usage: python3 decode.py capture_*.txt        Needs only Python 3.7 or newer.

Prints every message found: time, bit rate, polarity, bytes, and whether the
checksum matches. Nothing is assumed about what the bytes mean.
"""
import sys

RATES = (1200, 2400, 4800, 9600, 19000, 32768, 38400, 76800, 100000)
SYNC = 0xD391
MIN_PREAMBLE = 20  # alternating bits needed before we believe it is a message


def crc16(data):
    """CRC used by the CC1110/CC1101 radio chips."""
    crc = 0xFFFF
    for byte in data:
        for _ in range(8):
            bit = ((crc >> 15) ^ (byte >> 7)) & 1
            crc = (crc << 1) & 0xFFFF
            if bit:
                crc ^= 0x8005
            byte = (byte << 1) & 0xFF
    return crc


def crc_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = (crc << 1 ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def esbe_messages(bits):
    """The ESBE format: D3 91 D3 91, whitened length, system, receiver, data, CRC-16/CCITT over the data."""
    out, at, sync = [], 0, format(0xD391D391, "032b")
    while at + 32 < len(bits):
        if sum(a != b for a, b in zip(bits[at:at + 32], sync)) > 1:
            at += 1
            continue
        body = bits[at + 32:at + 32 + 24 * 8]
        data = unwhiten([int(body[k:k + 8], 2) for k in range(0, len(body) - 7, 8)])
        size = data[0] if data else 0
        if 5 <= size < len(data):
            data = data[:size + 1]
            out.append((at, data, crc_ccitt(data[3:-2]) == data[-2] << 8 | data[-1]))
            at += 32 + 8 * len(data)
        else:
            at += 32
    return out


def meaning(d):
    """What the 5 data bytes say. Temperatures are sent in 1/90 degree."""
    number = d[2] << 8 | d[3]
    name = {8: "room temperature", 9: "set temperature"}.get(d[1], "register %02X" % d[1])
    if d[0] == 0x80:
        return "asks for the " + name
    if d[0] == 0x81:
        return "%s is %.2f" % (name, number / 90.0)
    if d[0] == 0x01 and d[1] == 0xFE:
        return "received, status %02X %02X" % (d[2], d[3])
    if d[0] == 0x01:
        return "answers: %s is %.2f" % (name, number / 90.0)
    return "unknown"


def show_esbe(path):
    """Print the ESBE messages of a file. Returns how many had a correct checksum."""
    info, data, good = "", b"", 0
    for line in open(path, errors="replace"):
        if line.startswith("PACKET"):
            info, data = line, b""
        elif line.startswith("HEX:"):
            data += bytes.fromhex(line[4:].strip())
        elif line.startswith("END") and data:
            rate = int(info.split("rate=")[1].split()[0])
            bits = "".join(format(x, "08b") for x in data)
            if rate > 150000:  # oversampled: one run of equal samples is one or more bits
                step, runs, last = rate / 76800.0, "", 0
                for i in range(1, len(bits) + 1):
                    if i == len(bits) or bits[i] != bits[i - 1]:
                        runs += bits[last] * max(1, int((i - last) / step + 0.5))
                        last = i
                bits = runs
            for _at, m, ok in esbe_messages(bits):
                good += ok
                value = "  " + meaning(m[3:-2]) if len(m) == 10 else ""
                print("%8.1f s  system %02X to %02X  data %s  checksum %s%s" % (
                    int(info.split("t_ms=")[1].split()[0]) / 1000.0, m[1], m[2],
                    hexed(m[3:-2]), "OK" if ok else "BAD", value))
            data = b""
    return good


def unwhiten(data):
    """Undo the CC1101 data whitening (PN9)."""
    key, out = 0x1FF, []
    for byte in data:
        out.append(byte ^ (key & 0xFF))
        for _ in range(8):
            key = (key >> 1) | (((key ^ (key >> 5)) & 1) << 8)
    return out


def pulses_from_bits(data, width):
    """Bits from the radio's packet mode, as pulses."""
    pulses, level, length = [], None, 0
    for byte in data:
        for k in range(7, -1, -1):
            bit = (byte >> k) & 1
            if bit != level and length:
                pulses.append(length * width if level else -length * width)
                length = 0
            level = bit
            length += 1
    pulses.append(length * width if level else -length * width)
    return pulses


def load(path):
    """Return a list of (info, pulses). Pulses are +us for high, -us for low."""
    events, info, pulses, data = [], None, [], b""
    with open(path, errors="replace") as handle:
        for line in handle:
            if line.startswith("EVENT"):
                info, pulses = line.strip(), []
            elif line.startswith(("RAW_us:", "RAW_Data:")):
                pulses += [int(x) for x in line.split()[1:]]
            elif line.startswith("PACKET"):
                info, pulses, data = line.strip(), [], b""
            elif line.startswith("HEX:"):
                data += bytes.fromhex(line[4:].strip())
            elif line.startswith("END") and info:
                if data:
                    pulses = pulses_from_bits(data, 1e6 / int(info.split("rate=")[1].split()[0]))
                events.append((info, pulses))
                info, pulses, data = None, [], b""
    if pulses:
        events.append((info or "RAW file", pulses))
    return events


def bits_from(pulses, start, width):
    """Turn pulses into bits, following the sender's clock. Stops when it drifts into noise."""
    bits, phase, bad = [], 0.0, 0
    level, length = pulses[start] > 0, 0.0
    merged = []
    for value in pulses[start:]:
        if (value > 0) == level:
            length += abs(value)
        else:
            merged.append((level, length))
            level, length = value > 0, float(abs(value))
        if len(merged) > 1400:
            break
    merged.append((level, length))
    i = 0
    while i < len(merged):
        level, length = merged[i]
        # a glitch much shorter than a bit belongs to the pulse around it
        while i + 2 < len(merged) and merged[i + 1][1] < 0.4 * width:
            length += merged[i + 1][1] + merged[i + 2][1]
            i += 2
        exact = (length + phase) / width
        count = max(1, int(exact + 0.5))
        error = exact - count
        phase = max(-0.4, min(0.4, error)) * width * 0.6
        bad = bad + 1 if abs(error) > 0.33 else max(0, bad - 0.34)
        if bad >= 4 or count > 40:
            break
        bits += [1 if level else 0] * count
        i += 1
    return bits


def find_preambles(pulses, width):
    """Yield (index, refined bit width) for runs of one-bit-long pulses."""
    i = 0
    while i < len(pulses):
        j, total = i, 0
        while j < len(pulses) and 0.62 * width <= abs(pulses[j]) <= 1.38 * width:
            total += abs(pulses[j])
            j += 1
        if j - i >= MIN_PREAMBLE and abs(total / (j - i) / width - 1) < 0.08:
            yield i, total / (j - i)
        i = max(j, i + 1)


def to_bytes(bits):
    return [int("".join(map(str, bits[k:k + 8])), 2) for k in range(0, len(bits) - 7, 8)]


def check(data):
    """Look for a checksum. Return (description, frame length) or None."""
    for name, view in (("", data), (" (whitened)", unwhiten(data))):
        size = view[0] + 1 if view else 0
        if 3 <= size and size + 2 <= len(view):
            if crc16(view[:size]) == view[size] << 8 | view[size + 1]:
                return "checksum OK" + name, view[:size + 2], True
    for name, view in (("", data), (" (whitened)", unwhiten(data))):
        for size in range(5, len(view) - 1):
            if crc16(view[:size]) == view[size] << 8 | view[size + 1]:
                return "checksum fits %d bytes, length byte differs%s" % (size, name), view[:size + 2], False
    return None


def decode(pulses):
    """Return a list of message dictionaries, best interpretation per position."""
    starts = [0]
    for value in pulses:
        starts.append(starts[-1] + abs(value))
    found = []
    for rate in RATES:
        for index, width in find_preambles(pulses, 1e6 / rate):
            bits = bits_from(pulses, index, width)
            message = {"us": starts[index], "rate": 1e6 / width, "bits": len(bits),
                       "sync": False, "crc": None, "data": []}
            for flip in (0, 1):
                view = [b ^ flip for b in bits]
                text = "".join(map(str, view))
                at = text.find(format(SYNC, "016b"), MIN_PREAMBLE - 8)
                if 0 <= at < 160:
                    data = to_bytes(view[at + 16:])
                    message.update(sync=True, flip=flip, data=data, crc=check(data) if data else None)
                    break
            else:
                # Unknown sync word: show everything after the alternating part
                k = 1
                while k < len(bits) and bits[k] != bits[k - 1]:
                    k += 1
                message.update(flip=0, data=to_bytes(bits[k:]), after=k)
            found.append(message)
    # the same position may match several rates: keep the best one
    found.sort(key=lambda m: (not (m["crc"] and m["crc"][2]), not m["sync"], -m["bits"]))
    kept = []
    for message in found:
        if all(abs(message["us"] - other["us"]) > 3000 for other in kept):
            kept.append(message)
    return sorted(kept, key=lambda m: m["us"])


def hexed(data):
    return " ".join("%02X" % b for b in data)


def main(paths):
    if not paths:
        sys.exit(__doc__)
    good = []
    for path in paths:
        print("==", path)
        if show_esbe(path):
            continue
        for info, pulses in load(path):
            messages = decode(pulses)
            print(info, "->", "%d message(s)" % len(messages) if messages else "no message found")
            for m in messages:
                head = "  at %.1f ms, %.0f bit/s, %d bits%s: " % (
                    m["us"] / 1000, m["rate"], m["bits"], ", inverted" if m["flip"] else "")
                if m["crc"]:
                    print(head + m["crc"][0])
                    print("    " + hexed(m["crc"][1]))
                    good.append((info, m["crc"][1]))
                elif m["sync"]:
                    print(head + "sync word D3 91 found, checksum does NOT match")
                    print("    " + hexed(m["data"][:40]))
                else:
                    print(head + "alternating start found, unknown sync word")
                    print("    " + hexed(m["data"][:40]))
    if len(good) > 1:
        print("\n== Messages with a valid checksum, bytes that differ from the previous one of the same length are in [ ]")
        previous = {}
        for _info, data in good:
            old = previous.get(len(data))
            print(" ".join("[%02X]" % b if old and old[i] != b else " %02X " % b for i, b in enumerate(data)))
            previous[len(data)] = data


if __name__ == "__main__":
    main(sys.argv[1:])
