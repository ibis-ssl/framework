"""Measure the ball speed and the recharge time of a straight kick through the ibis protocol.

A yellow robot stands behind the ball, drives into it slowly and kicks. Run it next to a
simulator-cli started with --ibis-team-color yellow, in a network without real robots:

    python3 data/scripts/ibis-kick-speed.py [ibis-port] [power ...]

Positions come from the ground truth in the feedback, ball positions from SSL vision.
"""

import math
import socket
import struct
import sys
import time

ROBOT = 8
APPROACH_SPEED = 0.2


def varint(value):
    out = b""
    while value > 0x7F:
        out += bytes([value & 0x7F | 0x80])
        value >>= 7
    return out + bytes([value])


def message(number, payload):
    return varint(number << 3 | 2) + varint(len(payload)) + payload


def number(field, value):
    return varint(field << 3 | 5) + struct.pack("<f", value)


def flag(field, value):
    return varint(field << 3) + varint(value)


def teleport(sock, port=10300):
    """Leave only the kicking robot on the field, the ball right in front of its dribbler."""
    control = message(1, number(1, 0.0) + number(2, 0.0) + number(4, 0.0) + number(5, 0.0))
    for team in (1, 2):
        for robot in range(11):
            robot_id = message(1, flag(1, robot) + flag(2, team))
            if team == 1 and robot == ROBOT:
                pose = number(2, -0.13) + number(3, 0.0) + number(4, 0.0)
                pose += number(5, 0.0) + number(6, 0.0) + number(7, 0.0) + flag(8, 1)
            else:
                pose = flag(8, 0)
            control += message(2, robot_id + pose)
    sock.sendto(message(1, control), ("127.0.0.1", port))


def two_byte(value, limit):
    raw = max(0, min(65535, int(32767.0 * value / limit + 32767.0)))
    return struct.pack(">H", raw)


def command(counter, x, y, speed, power):
    d = bytearray(64)
    d[1] = counter
    d[2:4], d[4:6] = two_byte(x, 32.767), two_byte(y, 32.767)
    d[6:8] = d[8:10] = two_byte(0.0, math.pi)
    d[10] = round(power * 20)
    d[12:14] = two_byte(4.0, 32.767)
    d[14:16] = two_byte(2.0, 32.767)
    d[16:18] = two_byte(10.0, 32.767)
    d[22] = 1  # IS_VISION_AVAILABLE
    d[23] = 3  # POLAR_VELOCITY_TARGET
    d[24:26], d[26:28] = two_byte(speed, 32.767), two_byte(0.0, 32.767)
    slots = bytearray(715)
    for slot in range(11):
        slots[slot * 65] = 0xFF
    slots[0] = ROBOT
    slots[1:65] = d
    return bytes(slots)


def fields(data):
    """Minimal protobuf reader: yields (field number, value)."""
    i = 0

    def read():
        nonlocal i
        shift = value = 0
        while True:
            value |= (data[i] & 0x7F) << shift
            shift += 7
            i += 1
            if not data[i - 1] & 0x80:
                return value

    while i < len(data):
        key = read()
        kind = key & 7
        if kind == 0:
            yield key >> 3, read()
        else:
            size = {1: 8, 5: 4}.get(kind) or read()
            yield key >> 3, data[i : i + size]
            i += size


def ball_in(packet):
    for n, detection in fields(packet):
        if n != 1:
            continue
        stamp = ball = None
        for k, value in fields(detection):
            if k == 2:
                stamp = struct.unpack("<d", value)[0]
            elif k == 5:
                ball = {a: b for a, b in fields(value)}
        if ball:
            return stamp, *(struct.unpack("<f", ball[k])[0] / 1e3 for k in (3, 4))
    return None


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 12346
    powers = [float(p) for p in sys.argv[2:]] or [0.15, 0.25]
    vision = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    vision.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    vision.bind(("", 10020))
    group = socket.inet_aton("224.5.23.2") + socket.inet_aton("127.0.0.1")
    vision.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group)
    vision.setblocking(False)
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    counter = 0
    for power in powers:
        speeds = []
        for _ in range(3):
            teleport(out)
            track, begin = [], time.monotonic()
            while time.monotonic() - begin < 2.5:
                elapsed = time.monotonic() - begin
                drive = 0.0 if elapsed < 1.0 else APPROACH_SPEED
                x = -0.13 + max(0.0, elapsed - 1.0) * APPROACH_SPEED
                counter = (counter + 1) % 200
                out.sendto(command(counter, x, 0.0, drive, power if elapsed > 1.0 else 0.0), ("127.0.0.1", port))
                try:
                    while True:
                        ball = ball_in(vision.recv(65535))
                        if ball and elapsed > 0.9:
                            track.append(ball)
                except BlockingIOError:
                    pass
                time.sleep(0.008)
            steps = [
                math.hypot(b[1] - a[1], b[2] - a[2]) / (b[0] - a[0])
                for a, b in zip(track, track[3:])
                if b[0] - a[0] > 0.03
            ]
            speeds.append(max(steps, default=0.0))
        print(f"power {power:.2f}: ball {', '.join(f'{s:.2f}' for s in speeds)} m/s")


if __name__ == "__main__":
    main()
