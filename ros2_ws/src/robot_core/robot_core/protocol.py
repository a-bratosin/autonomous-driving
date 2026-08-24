"""Protocol serial Jetson <-> ESP32.

Framing: COBS + CRC16-CCITT, delimitat cu 0x00.

De ce COBS si nu un header magic: COBS garanteaza ca octetul 0x00 nu apare
niciodata in interiorul unui cadru, deci resincronizarea dupa un octet pierdut
e imediata si fara ambiguitate - cauti pur si simplu urmatorul zero. Cu un
header de tip 0xAA55 exista mereu sansa ca secventa sa apara in date si sa
declanseze un cadru fals.

Toate campurile sunt little-endian (si ESP32 si aarch64 sunt LE, deci nu se
face nicio conversie).

    Jetson -> ESP32   CMD, 21 octeti
        u8   msg_type = 0x01
        u16  seq
        u8   flags          bit0 = enable, bit1 = reset_odom
        f32  wheel_sp[4]    rad/s, ordinea FL, FR, RL, RR
        u8   reserved

    ESP32 -> Jetson   TELEMETRY, 51 octeti
        u8   msg_type = 0x02
        u16  seq            oglindeste ultimul seq primit (masoara latenta)
        u16  status         campuri de biti, vezi STATUS_*
        u32  t_us           ceasul ESP32 la momentul esantionarii
        f32  pose[3]        x [m], y [m], theta [rad] de la Pinpoint
        f32  twist[3]       vx, vy [m/s], wz [rad/s] de la Pinpoint
        f32  wheel_meas[4]  rad/s masurat de encodere
        u16  pinpoint_loop  timpul de bucla al Pinpoint-ului, in us
"""

import struct

MSG_CMD = 0x01
MSG_TELEMETRY = 0x02

CMD_STRUCT = struct.Struct('<BHB4fB')
TELEMETRY_STRUCT = struct.Struct('<BHHI3f3f4fH')

FLAG_ENABLE = 1 << 0
FLAG_RESET_ODOM = 1 << 1

STATUS_ARMED = 1 << 0
STATUS_WATCHDOG_TRIP = 1 << 1
STATUS_PINPOINT_OK = 1 << 2
STATUS_PINPOINT_CALIBRATING = 1 << 3
STATUS_POD_X_MISSING = 1 << 4
STATUS_POD_Y_MISSING = 1 << 5
STATUS_MOTOR_FAULT = 1 << 6
STATUS_PID_SATURATED = 1 << 7

STATUS_NAMES = {
    STATUS_ARMED: 'armat',
    STATUS_WATCHDOG_TRIP: 'WATCHDOG DECLANSAT',
    STATUS_PINPOINT_OK: 'pinpoint ok',
    STATUS_PINPOINT_CALIBRATING: 'pinpoint se calibreaza',
    STATUS_POD_X_MISSING: 'POD X LIPSA',
    STATUS_POD_Y_MISSING: 'POD Y LIPSA',
    STATUS_MOTOR_FAULT: 'DEFECT MOTOR',
    STATUS_PID_SATURATED: 'pid saturat',
}


def describe_status(status: int) -> str:
    active = [name for bit, name in STATUS_NAMES.items() if status & bit]
    return ', '.join(active) if active else 'inactiv'


# ---------------------------------------------------------------------------
# CRC16-CCITT (poly 0x1021, init 0xFFFF)
# ---------------------------------------------------------------------------
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


# ---------------------------------------------------------------------------
# COBS
# ---------------------------------------------------------------------------
def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    code_idx = 0
    out.append(0)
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


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise ValueError("octet de cod zero in cadrul COBS")
        i += 1
        end = i + code - 1
        if end > n:
            raise ValueError("cadru COBS trunchiat")
        out.extend(data[i:end])
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


# ---------------------------------------------------------------------------
def encode_frame(payload: bytes) -> bytes:
    """payload -> cadru gata de trimis (COBS + CRC, terminat cu 0x00)."""
    body = payload + struct.pack('<H', crc16(payload))
    return cobs_encode(body) + b'\x00'


def decode_frame(frame: bytes) -> bytes:
    """Cadru brut (fara delimitatorul 0x00) -> payload verificat."""
    body = cobs_decode(frame)
    if len(body) < 3:
        raise ValueError("cadru prea scurt")
    payload, received = body[:-2], struct.unpack('<H', body[-2:])[0]
    if crc16(payload) != received:
        raise ValueError("CRC gresit")
    return payload


# ---------------------------------------------------------------------------
def pack_command(seq: int, wheel_setpoints, enable: bool, reset_odom: bool = False) -> bytes:
    flags = (FLAG_ENABLE if enable else 0) | (FLAG_RESET_ODOM if reset_odom else 0)
    w = [float(x) for x in wheel_setpoints]
    if len(w) != 4:
        raise ValueError("sunt necesare exact 4 setpoint-uri de roata")
    return encode_frame(CMD_STRUCT.pack(MSG_CMD, seq & 0xFFFF, flags, *w, 0))


def unpack_telemetry(payload: bytes) -> dict:
    if len(payload) != TELEMETRY_STRUCT.size:
        raise ValueError(
            f"telemetrie de {len(payload)} octeti, se asteptau {TELEMETRY_STRUCT.size}"
        )
    fields = TELEMETRY_STRUCT.unpack(payload)
    if fields[0] != MSG_TELEMETRY:
        raise ValueError(f"tip de mesaj neasteptat 0x{fields[0]:02x}")
    return {
        'seq': fields[1],
        'status': fields[2],
        't_us': fields[3],
        'pose': fields[4:7],          # x, y, theta
        'twist': fields[7:10],        # vx, vy, wz
        'wheel_meas': fields[10:14],  # FL, FR, RL, RR
        'pinpoint_loop_us': fields[14],
    }


class FrameReader:
    """Acumuleaza octeti si scoate payload-uri complete si verificate."""

    def __init__(self, max_frame: int = 512):
        self._buf = bytearray()
        self._max = max_frame
        self.crc_errors = 0
        self.dropped = 0

    def feed(self, chunk: bytes):
        """Consuma octeti bruti; produce fiecare payload valid gasit."""
        self._buf.extend(chunk)
        while True:
            idx = self._buf.find(0)
            if idx < 0:
                # Fara delimitator inca. Daca bufferul creste peste limita,
                # linia e probabil zgomot - arunca, altfel acumulam la infinit.
                if len(self._buf) > self._max:
                    self.dropped += len(self._buf)
                    self._buf.clear()
                return
            frame = bytes(self._buf[:idx])
            del self._buf[:idx + 1]
            if not frame:
                continue
            try:
                yield decode_frame(frame)
            except ValueError:
                self.crc_errors += 1
