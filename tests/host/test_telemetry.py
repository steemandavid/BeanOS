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
                               tilt_deg=200, channels=0b101011, events=telib.EVENT_LAUNCH | telib.EVENT_APOGEE, turn=(1, -2, 32767))
    def test_magic_byte(s):
        s.assertEqual(telib.magic_version_byte(), telib.MAGIC_MASK | telib.FRAME_VERSION)
        s.assertEqual(telib.magic_version_byte(), 0xA2)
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
        s.assertEqual(raw[0], 0xA2)
        s.assertEqual(struct.unpack_from("<H", raw, 1)[0], 0x1234)                              # seq
        s.assertEqual(struct.unpack_from("<I", raw, 3)[0], 0xDEADBEEF)                            # tBoot
        s.assertEqual(raw[7], 3); s.assertEqual(raw[8], telib.FLAG_ARMED)
        s.assertEqual(struct.unpack_from("<H", raw, 9)[0], 3900)                                   # batterij mV
        s.assertEqual(struct.unpack_from("<h", raw, 11)[0], -12)                                    # hoogte dm (signed)
        s.assertEqual(struct.unpack_from("<h", raw, 13)[0], -1234)                                   # vz dm/s (signed)
        s.assertEqual(struct.unpack_from("<H", raw, 15)[0], 5678)                                   # versnelling dm/s²
        s.assertEqual(raw[17], 200); s.assertEqual(raw[18], 0b101011)
        s.assertEqual(struct.unpack_from("<H", raw, 19)[0], telib.EVENT_LAUNCH | telib.EVENT_APOGEE)
        s.assertEqual(struct.unpack_from("<3h", raw, 21), (1, -2, 32767))                            # stand (TEL-22)
        s.assertEqual(struct.unpack_from("<H", raw, 27)[0], telib.crc16(raw[:27]))                 # CRC little-endian
    def test_version_1_still_passes(s):                                                       # the dongle can be updated before the craft
        old = telib.build_frame_v1(s.frame); s.assertEqual(len(old), 23); s.assertTrue(telib.frame_valid(old))
        s.assertEqual(old[1:21], telib.build_frame(s.frame)[1:21])                                # the first 21 bytes keep their place
        for i in range(23):
            bad = bytearray(old); bad[i] ^= 0x04; s.assertFalse(telib.frame_valid(bytes(bad)), i)
        mixed = b"\xa2" + old[1:21]; s.assertFalse(telib.frame_valid(mixed + telib.crc16(mixed).to_bytes(2, "little")))
    def test_turn(s):
        for q in ((1, 0, 0, 0), (0, 1, 0, 0), (.5, -.5, .5, -.5), (.1, .7, -.7, .1), (-.6, 0, .8, 0)):
            n = sum(x*x for x in q)**.5; x, y, z = (v/32767 for v in telib.pack_turn([a/n for a in q])); w = max(0, 1-x*x-y*y-z*z)**.5
            s.assertGreater(abs(sum(a*b/n for a, b in zip(q, (w, x, y, z)))), .99995, q)             # the same turn within 1 degree
        s.assertEqual(list(telib.pack_turn([float("nan")]*4)), [0, 0, 0])

class Events(unittest.TestCase):
    """What a frame reports, from the state and from the channels that really fired."""
    P, A, LA, AS, D, DR, M, L = range(8)
    PARACHUTES = telib.EVENT_DROGUE | telib.EVENT_MAIN | telib.EVENT_BACKUP
    def test_a_landing_says_nothing_about_charges(s):                                  # a charge that did not fire is still live
        s.assertEqual(telib.events(s.AS, s.L), telib.EVENT_LAUNCH | telib.EVENT_LANDED)
        for state in range(8): s.assertEqual(telib.events(state, state) & s.PARACHUTES, 0, state)
    def test_each_channel_reports_its_own_function(s):
        for fired, want in ((1, telib.EVENT_DROGUE), (2, telib.EVENT_MAIN), (4, telib.EVENT_BACKUP), (8, 0), (7, s.PARACHUTES)):
            s.assertEqual(telib.events(s.L, s.L, fired=fired) & s.PARACHUTES, want)
    def test_apogee_only_after_apogee(s):
        for state in range(8): s.assertEqual(bool(telib.events(state, state) & telib.EVENT_APOGEE), state in (s.D, s.DR, s.M), state)
    def test_false_start_and_disarm(s):
        s.assertTrue(telib.events(s.LA, s.A) & telib.EVENT_FALSE_START); s.assertFalse(telib.events(s.P, s.A) & telib.EVENT_FALSE_START)
        for state in (s.A, s.L): s.assertEqual(telib.events(state, s.P), telib.EVENT_DISARMED)
        for state in (-1, s.P): s.assertEqual(telib.events(state, s.P), 0)

class MacParse(unittest.TestCase):
    def test_valid_unicast(self):                                                     # B29: either case, six hex pairs
        for text, want in [("d0:cf:13:09:b5:c0", "d0cf1309b5c0"), ("44:1B:F6:D3:F9:DC", "441bf6d3f9dc"),
                           ("02:00:00:00:00:00", "020000000000"), ("fe:fe:fe:fe:fe:fe", "fefefefefefe")]:
            ok, got = telib.mac_parse(text)
            self.assertTrue(ok, text); self.assertEqual(got, bytes.fromhex(want), text)
    def test_rejected(self):
        for text in ["", "d0:cf:13:09:b5:c", "d0cf1309b5c0", "d0:cf:13:09:b5:c0:11", "d0:cf:13:09:b5:c0 ",
                     "gg:cf:13:09:b5:c0", "01:02:03:04:05:06", "03:02:03:04:05:06", "ff:ff:ff:ff:ff:ff",
                     "00:00:00:00:00:00", "d0 :cf:13:09:b5:c0", ":d0:cf:13:09:b5:c0"]:
            ok, got = telib.mac_parse(text)
            self.assertFalse(ok, text); self.assertEqual(got, b"")
    def test_multicast_bit_is_the_first_octet_only(self):                                  # B29: odd first octet is multicast
        for text in ["01:00:00:00:00:00", "ff:00:00:00:00:00", "01:ff:ff:ff:ff:ff"]:
            self.assertFalse(telib.mac_parse(text)[0], text)
        for text in ["00:ff:ff:ff:ff:ff", "02:ff:ff:ff:ff:ff", "fe:ff:ff:ff:ff:ff"]:
            self.assertTrue(telib.mac_parse(text)[0], text)

if __name__ == "__main__":
    unittest.main()