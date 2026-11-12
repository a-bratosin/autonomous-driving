"""Protocolul serial Jetson <-> ESP32 pentru basic_for200hz.ino, modul stream.

Sursa de adevar e comentariul "Modul stream" din basic_for200hz.ino. Fisierul
merge si cu Python 3.6 (scripturile de test de pe host), si in containerul ROS2.

Cadre: COBS + CRC16-CCITT (poly 0x1021, init 0xFFFF), CRC-ul little endian la
sfarsitul payload-ului, fiecare cadru terminat cu 0x00. Toate campurile little
endian. Unitati SI, cadrul terenului (odom): x inainte, y la stanga, unghi antiorar.

    Jetson -> ESP32  PLAN (0x10), la 10-20 Hz
        u8 tip, u16 seq, u8 flags (bit0 = corectia PD pe ESP32, varianta B),
        u32 t0 (us, ceasul ESP32: momentul punctului 0), u16 dt_ms, u8 n (1..10),
        n x 6 f32: x, y [m], h [rad, continuu], vx, vy [m/s], w [rad/s]
    Jetson -> ESP32  STOP (0x12): stop si iesire din stream
    ESP32 -> Jetson  TELE (0x11), 50 Hz, la fiecare citire Pinpoint
        u8 tip, u16 seq (ultimul plan primit), u16 stare, u32 t_poz [us],
        u32 t_trimis [us], 3 f32 pozitia (m, m, rad in -pi..pi),
        3 f32 viteza (m/s, rad/s), 4 f32 turatii M1..M4 [RPM],
        3 f32 tinta urmarita acum (m, m, rad), u16 cadre gresite

Inainte de stream si dupa iesire, ESP32-ul vorbeste text (linii terminate cu \\n).
FrameReader le separa: produce ('frame', payload) si ('text', linie).
"""

import struct

MSG_PLAN = 0x10
MSG_TELE = 0x11
MSG_STOP = 0x12

FLAG_FB = 0x01            # varianta B: ESP32 corecteaza dupa Pinpoint, la 200 Hz

ST_STREAM = 0x01
ST_FB = 0x02
ST_POSE_OK = 0x04
ST_PLAN = 0x08
ST_HOLD = 0x10

MAX_PLAN = 10

PLAN_HEAD = struct.Struct('<BHBIHB')
PLAN_POINT = struct.Struct('<6f')
TELE_STRUCT = struct.Struct('<BHHII3f3f4f3fH')   # 67 octeti

STATUS_NAMES = (
    (ST_STREAM, 'stream'),
    (ST_FB, 'corectie PD'),
    (ST_POSE_OK, 'pinpoint ok'),
    (ST_PLAN, 'are plan'),
    (ST_HOLD, 'tine capatul'),
)


def describe_status(status):
    names = [name for bit, name in STATUS_NAMES if status & bit]
    return ', '.join(names) if names else '-'


# ---------------------------------------------------------------------------
def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    out = bytearray([0])
    code_idx = 0
    code = 1
    for byte in data:
        if byte == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data):
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise ValueError('octet de cod zero in cadrul COBS')
        i += 1
        end = i + code - 1
        if end > n:
            raise ValueError('cadru COBS trunchiat')
        out.extend(data[i:end])
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


def encode_frame(payload):
    return cobs_encode(payload + struct.pack('<H', crc16(payload))) + b'\x00'


def decode_frame(frame):
    body = cobs_decode(frame)
    if len(body) < 3:
        raise ValueError('cadru prea scurt')
    payload, received = body[:-2], struct.unpack('<H', body[-2:])[0]
    if crc16(payload) != received:
        raise ValueError('CRC gresit')
    return payload


# ---------------------------------------------------------------------------
def pack_plan(seq, t0_us, dt, points, fb=True):
    """points: lista de (x, y, h, vx, vy, w), SI, cadrul terenului."""
    n = len(points)
    if not 1 <= n <= MAX_PLAN:
        raise ValueError('planul are intre 1 si %d puncte' % MAX_PLAN)
    dt_ms = int(round(dt * 1000))
    if not 1 <= dt_ms <= 0xFFFF:
        raise ValueError('dt in afara limitelor')
    body = PLAN_HEAD.pack(MSG_PLAN, seq & 0xFFFF, FLAG_FB if fb else 0,
                          int(t0_us) & 0xFFFFFFFF, dt_ms, n)
    for p in points:
        body += PLAN_POINT.pack(*[float(v) for v in p])
    return encode_frame(body)


def pack_stop():
    return encode_frame(bytes([MSG_STOP]))


def unpack_tele(payload):
    if len(payload) != TELE_STRUCT.size or payload[0] != MSG_TELE:
        raise ValueError('nu e telemetrie (%d octeti)' % len(payload))
    f = TELE_STRUCT.unpack(payload)
    return {
        'seq': f[1],
        'status': f[2],
        't_pose_us': f[3],
        't_send_us': f[4],
        'pose': f[5:8],          # x, y [m], h [rad]
        'twist': f[8:11],        # vx, vy [m/s], w [rad/s], cadrul terenului
        'rpm': f[11:15],         # M1..M4
        'ref': f[15:18],         # tinta urmarita acum pe ESP32
        'bad_frames': f[18],
    }


def us_diff(a, b):
    """a - b pentru marcaje de 32 de biti care se reiau (la ~71 min)."""
    d = (a - b) & 0xFFFFFFFF
    return d - (1 << 32) if d & 0x80000000 else d


class FrameReader(object):
    """Acumuleaza octeti; produce ('frame', payload) si ('text', linie)."""

    def __init__(self, max_frame=512):
        self._buf = bytearray()
        self._max = max_frame
        self.crc_errors = 0

    @staticmethod
    def _is_text(seg):
        return all(b in (9, 10, 13) or 32 <= b < 127 for b in seg)

    def feed(self, chunk):
        self._buf.extend(chunk)
        while True:
            idx = self._buf.find(0)
            if idx < 0:
                # Text dupa iesirea din stream: nu vine niciun 0x00, deci il scoatem pe linii
                if b'\n' in self._buf and self._is_text(self._buf):
                    nl = self._buf.rfind(b'\n')
                    lines = bytes(self._buf[:nl + 1]).decode('ascii', 'replace').splitlines()
                    del self._buf[:nl + 1]
                    for line in lines:
                        if line.strip():
                            yield ('text', line.strip())
                elif len(self._buf) > self._max:
                    self._buf.clear()
                return
            seg = bytes(self._buf[:idx])
            del self._buf[:idx + 1]
            if not seg:
                continue
            for item in self._segment(seg):
                yield item

    def _segment(self, seg):
        try:
            yield ('frame', decode_frame(seg))
            return
        except ValueError:
            pass
        # Text lipit de un cadru (de ex. "STREAM,start\r\n" urmat direct de primul
        # cadru): liniile intregi de la inceput sunt text, restul se incearca drept cadru.
        p = 0
        while p < len(seg) and (seg[p] in (9, 10, 13) or 32 <= seg[p] < 127):
            p += 1
        nl = len(seg) - 1 if p == len(seg) else seg.rfind(b'\n', 0, p)
        if nl >= 0:
            for line in seg[:nl + 1].decode('ascii', 'replace').splitlines():
                if line.strip():
                    yield ('text', line.strip())
            rest = seg[nl + 1:]
            if rest:
                try:
                    yield ('frame', decode_frame(rest))
                except ValueError:
                    self.crc_errors += 1
        else:
            self.crc_errors += 1
