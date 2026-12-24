"""The V6 telemetry frame (FSD 13.2): the CRC, the SHA-256 key derivation and the
frame encoder/validator, all loaded from the same C code as the device."""
import hashlib, struct, unittest
import telib

class Sha256(unittest.TestCase):
    def test_nist_vectors(self):                                                    # FIPS 180-4
        v = {
            "": "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
            "abc": "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
            "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq": "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
            "a" * 1000000: "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0",
        }
        for data, want in v.items():
            self.assertEqual(telib.sha256(data.encode()).hex(), want, f"len {len(data)}")
    def test_matches_hashlib_over_lengths(self):                                        # padding paths 55..57, 63..65, 119..121
        for n in list(range(0, 201)) + [511, 512, 513, 1023, 1024, 1025, 4095, 4096, 4097]:
            data = bytes((i * 37 + 11) & 0xFF for i in range(n))
            self.assertEqual(telib.sha256(data), hashlib.sha256(data).digest(), f"len {n}")
    def test_lmk_derivation(self):                                                        # FSD 13.2: LMK = SHA-256(key)[0:16]
        for key in ("", "s0me-secrete-key", "x" * 63, "key with spaces and umlauts äöü"):
            b = key.encode()
            self.assertEqual(telib.sha256(b)[:16], hashlib.sha256(b).digest()[:16], f"key {key!r}")

class Crc16(unittest.TestCase):
    def test_check_vector(self):                                                             # CRC-16/CCITT-FALSE
        self.assertEqual(telib.crc16(b"123456789"), 0x29B1)
        self.assertEqual(telib.crc16(""), 0xFFFF)                                                  # init value only
        self.assertEqual(telib.crc16(b"\x00" * 8), 0x313E)

class Frame(unittest.TestCase):
    def setUp(s):
        s.frame = telib.Frame(seq=0x1234, tboot_ms=0xDEADBEEF, state=3, flags=telib.FLAG_ARMED,
                               batt_mv=3900, height_dm=-12, vz_dm_s=-1234, accel_dm_s2=5678,
                               tilt_deg=200, channels=0b101011, events=telib.EVENT_LAUNCH | telib.EVENT_APOGEE)
    def test_magic_byte(s):
        s.assertEqual(telib.magic_version_byte(), telib.MAGIC_MASK | telib.FRAME_VERSION)
        s.assertEqual(telib.magic_version_byte(), 0xA1)
    def test_build_round_trip(s):
        raw = telib.build_frame(s.frame)
        s.assertEqual(len(raw), telib.FRAME_LEN)
        s.assertTrue(telib.frame_valid(raw))
    def test_any_corruption_is_caught(s):                                                        # TEL-08
        raw = telib.build_frame(s.frame)
        for i in range(telib.FRAME_LEN):
            for bit in (0x01, 0x80):
                bad = bytearray(raw); bad[i] ^= bit
                s.assertFalse(telib.frame_valid(bytes(bad)), f"byte {i} bit {bit:#04x}")
    def test_wrong_length_and_magic(s):
        raw = telib.build_frame(s.frame)
        s.assertFalse(telib.frame_valid(raw[:-1])); s.assertFalse(telib.frame_valid(raw + b"\x00"))
        bad = bytearray(raw); bad[0] ^= 0x01; s.assertFalse(telib.frame_valid(bytes(bad)))
        s.assertFalse(telib.frame_valid(b""))
    def test_layout_follows_the_fsd_table(s):                                            # FSD 13.2, lines 761-775
        raw = telib.build_frame(s.frame)
        s.assertEqual(raw[0], 0xA1)
        s.assertEqual(struct.unpack_from("<H", raw, 1)[0], 0x1234)                              # seq
        s.assertEqual(struct.unpack_from("<I", raw, 3)[0], 0xDEADBEEF)                            # tBoot
        s.assertEqual(raw[7], 3); s.assertEqual(raw[8], telib.FLAG_ARMED)
        s.assertEqual(struct.unpack_from("<H", raw, 9)[0], 3900)                                   # batterij mV
        s.assertEqual(struct.unpack_from("<h", raw, 11)[0], -12)                                    # hoogte dm (signed)
        s.assertEqual(struct.unpack_from("<h", raw, 13)[0], -1234)                                   # vz dm/s (signed)
        s.assertEqual(struct.unpack_from("<H", raw, 15)[0], 5678)                                   # versnelling dm/s²
        s.assertEqual(raw[17], 200); s.assertEqual(raw[18], 0b101011)
        s.assertEqual(struct.unpack_from("<H", raw, 19)[0], telib.EVENT_LAUNCH | telib.EVENT_APOGEE)
        s.assertEqual(struct.unpack_from("<H", raw, 21)[0], telib.crc16(raw[:21]))                 # CRC little-endian

if __name__ == "__main__":
    unittest.main()