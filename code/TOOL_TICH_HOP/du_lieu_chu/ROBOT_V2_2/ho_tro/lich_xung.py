# v2
"""Compile quadratic LSPB pieces to per-axis Timer4 events on the host."""
import math
import struct


def compile_events(profile, clock_hz=2_000_000, minimum_spacing=40):
    total = round(profile.duration * clock_hz)
    if not 0 < total <= 3_900_000_000:
        raise ValueError('Pulse schedule duration exceeds Timer4 protocol range')
    result = []
    for axis in range(6):
        current = round(profile.initial[axis])
        pulses = []
        previous = 0
        for start, piece in zip(profile.starts, profile.pieces):
            duration, origin, velocity, acceleration = piece
            x0, v, a = origin[axis], velocity[axis], acceleration[axis]
            cuts = [0., duration]
            if a and 0 < -v/a < duration:
                cuts.insert(1, -v/a)
            for lo, hi in zip(cuts, cuts[1:]):
                speed = v + a*(lo+hi)/2
                if not speed:
                    continue
                direction = 1 if speed > 0 else -1
                end_position = x0 + v*hi + .5*a*hi*hi
                while direction*(end_position-(current+.5*direction)) >= -1e-9:
                    offset = current + .5*direction - x0
                    if not a:
                        crossing = offset/v
                    else:
                        root = math.sqrt(max(0., v*v+2*a*offset))*direction
                        crossing = (2*offset/(v+root) if v*direction > 0
                                    else (root-v)/a)
                    if crossing < lo-1e-7 or crossing > hi+1e-7:
                        break
                    at = max(1, math.ceil((start+max(lo, min(hi, crossing)))*clock_hz-1e-6))
                    if pulses and at-previous < minimum_spacing:
                        raise ValueError('Pulse spacing is below Timer4 limit')
                    pulses.append((at, 3 if direction > 0 else 1))
                    previous = at
                    current += direction
                    if len(pulses) > 2_000_000:
                        raise ValueError('Pulse schedule is too large')
        if current != round(profile.final[axis]):
            raise ValueError(f'Pulse endpoint mismatch on axis {axis+1}')
        if previous > total:
            raise ValueError('Pulse occurs after planned end')
        events = []
        tail = [(total, 0)] if not pulses or pulses[-1][0] != total else []
        previous = 0
        for at, flags in pulses + tail:
            gap = at-previous
            while gap > 65535:
                events.append((65535, 0))
                gap -= 65535
            events.append((gap, flags))
            previous = at
        if len(events) > 2_000_000:
            raise ValueError("Pulse schedule contains too many wait/pulse events")
        result.append(events)
    return total, result


def pack_events(events):
    packet = bytearray()
    for delta, flags in events:
        packet.extend(struct.pack('<HB', delta, flags))
    crc = 0xFFFF
    for byte in packet:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    packet.extend(struct.pack('<H', crc))
    return bytes(packet)
