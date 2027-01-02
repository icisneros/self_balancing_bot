"""OpenSDA wire format shared by the localhost bridge and the K64F bench image."""
import math
import struct

MAGIC = b"BCH1"
FRAME = struct.Struct("<4s7I4f6hH2b2H")
ACK_MAGIC = b"ACK2"
ACK_FRAME = struct.Struct("<4sIHBBH")
COUNTS_PER_TURN = 48 * 34.014
POSE, FRESH, JOG, SHIELD, DRIVE_FAULT, UPRIGHT, LEFT_POS, RIGHT_POS = (1 << n for n in range(8))
MAX_DUTY = 30
ACK_CAPABLE = 1 << 8
ACK_RESULTS = {
    1: ("Accepted", ""), 2: ("Stopped", ""),
    3: ("Firmware rejected", "Jog output is disabled."),
    4: ("Firmware rejected", "Invalid motor or duty."),
    5: ("Firmware rejected", "A jog or cooldown is in progress."),
    6: ("Firmware rejected", "The request timestamp expired."),
    7: ("Firmware rejected", "IMU feedback is stale or faulted."),
    8: ("Firmware rejected", "The robot is outside the upright limit."),
    9: ("Shield fault", "The controller could not confirm the drive state."),
}


def checksum(data):
    a = b = 0
    for byte in data:
        a = (a + byte) % 255
        b = (b + a) % 255
    return a | (b << 8)


def signed32(value):
    return ((value + 2**31) % 2**32) - 2**31


def command(stamp, motors, duty, request_id=None):
    if request_id is None:
        data = struct.pack("<4sIBb", b"JOG1", stamp, motors, duty)
    else:
        data = struct.pack("<4sIHBb", b"JOG2", stamp, request_id, motors, duty)
    return data + struct.pack("<H", checksum(data))


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_frames = 0

    def feed(self, data):
        self.buffer.extend(data)
        while self.buffer:
            markers = [(self.buffer.find(magic), layout) for magic, layout in
                       ((MAGIC, FRAME), (ACK_MAGIC, ACK_FRAME))]
            matches = [(start, layout) for start, layout in markers if start >= 0]
            if not matches:
                del self.buffer[:-3]
                break
            start, layout = min(matches)
            del self.buffer[:start]
            if len(self.buffer) < layout.size:
                break
            fields = layout.unpack_from(self.buffer)
            if (checksum(self.buffer[:layout.size - 2]) != fields[-1]
                    or (layout is FRAME and not .99 < sum(x*x for x in fields[8:12]) < 1.01)):
                self.bad_frames += 1
                del self.buffer[0]
                continue
            del self.buffer[:layout.size]
            if layout is ACK_FRAME:
                yield {"ms": fields[1], "ack": fields[2], "result": fields[3]}
                continue
            q = fields[8:12]
            flags = fields[18]
            yield {
                "ms": fields[1], "counts": [signed32(c) for c in fields[2:4]],
                "invalid": fields[4:6], "poll_us": fields[6] / 20.97152,
                "imu_errors": fields[7], "q": q, "accel": fields[12:15], "gyro": fields[15:18],
                "flags": flags, "applied": fields[19:21],
                "signs": [1 if flags & LEFT_POS else -1, 1 if flags & RIGHT_POS else -1],
            }


def demo_sample(t, applied, position):
    # Synthetic feedback, expressed in the same coordinates as live telemetry.
    roll, pitch, yaw = .11*math.sin(.8*t), .23*math.sin(.63*t), .26*math.sin(.34*t)
    sr, cr = math.sin(roll/2), math.cos(roll/2)
    sp, cp = math.sin(pitch/2), math.cos(pitch/2)
    sy, cy = math.sin(yaw/2), math.cos(yaw/2)
    x, y, z, w = q = (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                     cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)
    up = (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y))
    rate = (.088*math.cos(.8*t), .145*math.cos(.63*t), .088*math.cos(.34*t))
    return {
        "ms": round(t*1000), "counts": [round(position[0]), -round(position[1])],
        "invalid": [0, 0], "poll_us": 24.5, "imu_errors": 0, "q": q,
        "accel": [round(g*4096) for g in (-up[1], -up[2], up[0])],
        "gyro": [round(math.degrees(g)*16) for g in (-rate[1], -rate[2], rate[0])],
        "flags": POSE | FRESH | JOG | SHIELD | UPRIGHT | LEFT_POS,
        "applied": applied, "signs": [1, -1],
    }
