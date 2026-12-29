"""V6 telemetry frame (FSD 13.2), loaded from the same C code as the device.

Compiles the pure parts of bean_telemetry — tel_logic.c (frame build/CRC) and
tel_sha256.c (the key derivation) — with gcc, so the tests exercise exactly the
code the ESP32 runs. The frame is little-endian, TEL_FRAME_LEN bytes (version 2):

    magic+version | seq u16 | tBoot u32 | staat u8 | vlaggen u8 | batterij u16
    | hoogte i16 | vz i16 | versnelling u16 | helling u8 | kanalen u8
    | gebeurtenissen u16 | stand 3 x i16 | CRC u16
"""

import ctypes
import os
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TEL = os.path.join(HERE, "..", "..", "components", "bean_telemetry")

# FSD 13.2: frame layout constants.
FRAME_LEN = 29
FRAME_LEN_V1 = 23
FRAME_VERSION = 2

# magic + version byte: 0xA0 marker on top, version in the low 5 bits.
MAGIC_MASK = 0xA0

# vlaggen bits (FSD 13.2 table).
FLAG_ARMED = 0x01
FLAG_USB_POWER = 0x02
FLAG_CHARGING = 0x04
FLAG_SENSOR_FAULT = 0x08
FLAG_STORAGE_FAULT = 0x10
FLAG_CONFIG_WARNING = 0x20
FLAG_ATTITUDE = 0x40

# kanalen bits.
CH_P0_FIRED = 0x01
CH_P1_FIRED = 0x02
CH_P2_FIRED = 0x04
CH_P3_FIRED = 0x08
CH_S0_MOVED = 0x10
CH_S1_MOVED = 0x20

# gebeurtenissen bits.
EVENT_LAUNCH = 0x0001
EVENT_APOGEE = 0x0002
EVENT_DROGUE = 0x0004
EVENT_MAIN = 0x0008
EVENT_LANDED = 0x0010
EVENT_FALSE_START = 0x0020
EVENT_DISARMED = 0x0040
EVENT_BACKUP = 0x0080

_lib = None


class Frame(ctypes.Structure):
    """Mirror of tel_frame_t (FSD 13.2). Field order is the byte order of the frame."""

    _fields_ = [
        ("seq", ctypes.c_uint16),
        ("tboot_ms", ctypes.c_uint32),
        ("state", ctypes.c_uint8),
        ("flags", ctypes.c_uint8),
        ("batt_mv", ctypes.c_uint16),
        ("height_dm", ctypes.c_int16),
        ("vz_dm_s", ctypes.c_int16),
        ("accel_dm_s2", ctypes.c_uint16),
        ("tilt_deg", ctypes.c_uint8),
        ("channels", ctypes.c_uint8),
        ("events", ctypes.c_uint16),
        ("turn", ctypes.c_int16 * 3),
    ]


class Moment(ctypes.Structure):
    """Mirror of tel_moment_t."""

    _fields_ = [("previous", ctypes.c_int), ("state", ctypes.c_int), ("fired", ctypes.c_uint8),
                ("drogue", ctypes.c_uint8), ("main", ctypes.c_uint8), ("backup", ctypes.c_uint8)]


def events(previous, state, fired=0, drogue=1, main=2, backup=4):
    f = build().tel_events
    f.argtypes = [ctypes.POINTER(Moment)]
    f.restype = ctypes.c_uint16
    return f(ctypes.byref(Moment(previous, state, fired, drogue, main, backup)))


def build():
    """Compile tel_logic.c + tel_sha256.c once and return the library handle."""
    global _lib
    if _lib:
        return _lib
    so = os.path.join(tempfile.mkdtemp(), "tel.so")
    subprocess.check_call(
        [
            "gcc",
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-O2",
            "-shared",
            "-fPIC",
            "-I" + os.path.join(TEL, "include"),
            os.path.join(TEL, "tel_logic.c"),
            os.path.join(TEL, "tel_sha256.c"),
            "-lm",
            "-o",
            so,
        ]
    )
    L = ctypes.CDLL(so)
    L.tel_magic_version_byte.argtypes = []
    L.tel_magic_version_byte.restype = ctypes.c_uint8
    L.tel_crc16.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    L.tel_crc16.restype = ctypes.c_uint16
    L.tel_build_frame.argtypes = [ctypes.POINTER(Frame), ctypes.c_char_p]
    L.tel_build_frame.restype = ctypes.c_size_t
    L.tel_frame_valid.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    L.tel_frame_valid.restype = ctypes.c_bool
    L.tel_pack_turn.argtypes = [ctypes.c_float * 4, ctypes.c_int16 * 3]
    L.tel_pack_turn.restype = None
    L.tel_sound.argtypes = [ctypes.c_uint8, ctypes.c_uint32, ctypes.c_uint32]
    L.tel_sound.restype = ctypes.c_uint16
    L.tel_sha256.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p]
    L.tel_sha256.restype = None
    L.tel_mac_parse.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
    L.tel_mac_parse.restype = ctypes.c_bool
    _lib = L
    return L


def crc16(data):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over data. Same code as device."""
    if isinstance(data, str):
        data = data.encode()
    return build().tel_crc16(data, len(data))


def sha256(data):
    """SHA-256 (FIPS 180-4) via tel_sha256.c; data is bytes."""
    L = build()
    out = ctypes.create_string_buffer(32)
    L.tel_sha256(data, len(data), out)
    return out.raw


def magic_version_byte():
    """The fixed magic + version byte the frame starts with (0xA2 for version 2)."""
    return build().tel_magic_version_byte()


def build_frame(frame):
    """Encode one tel_frame_t to the wire frame, little-endian, CRC last."""
    buf = ctypes.create_string_buffer(FRAME_LEN)
    n = build().tel_build_frame(ctypes.byref(frame), buf)
    assert n == FRAME_LEN, "tel_build_frame must return TEL_FRAME_LEN"
    return buf.raw


def build_frame_v1(frame):
    """The same frame as firmware up to 696d8d8 sent it: 23 bytes, without the orientation."""
    raw = b"\xa1" + build_frame(frame)[1:21]
    return raw + crc16(raw).to_bytes(2, "little")


def pack_turn(q):
    """The three numbers in the frame of an orientation w x y z."""
    out = (ctypes.c_int16 * 3)()
    build().tel_pack_turn((ctypes.c_float * 4)(*q), out)
    return out


def frame_valid(bytes_):
    """True when the bytes form a complete, well-formed frame with a matching CRC."""
    return bool(build().tel_frame_valid(bytes_, len(bytes_)))


def mac_parse(text):
    """Parse "aa:bb:cc:dd:ee:ff" (B29); returns (ok, bytes), bytes empty when not ok."""
    out = ctypes.create_string_buffer(6)
    ok = build().tel_mac_parse(text.encode() if isinstance(text, str) else text, out)
    return bool(ok), (out.raw if ok else b"")


def sound(number, at_ms, now_ms):
    """B47: bits 8 to 15 of the events."""
    return build().tel_sound(number, at_ms, now_ms)
