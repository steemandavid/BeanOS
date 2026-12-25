"""The firmware update (V7, B31/B32) in three layers: the pure C the device runs
(bean_ota_verify.c: the upload split and the r||s -> DER encoding), the signing tool
(tools/sign_ota.py, with its keys kept in a temp directory), and the whole upload
against the fake device (a real ECDSA check, and the B32 confirm flag)."""
import argparse, ctypes, http.client, json, os, stat, sys, tempfile, unittest

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, utils

import fake_device

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
VERIFY_C = os.path.join(ROOT, "components", "bean_ota", "bean_ota_verify.c")
INCLUDE = os.path.join(ROOT, "components", "bean_ota", "include")
PRIVKEY = os.path.expanduser("~/.bean-ota/ota_private_key.pem")
sys.path.insert(0, os.path.join(ROOT, "tools"))
import sign_ota  # noqa: E402  (the signing tool, with its keys redirected to a temp dir)


# ---------------------------------------------------------------- the C layer
class Split(ctypes.Structure):  # bean_ota_split_t, in the C field order
    _fields_ = [("tail", ctypes.c_uint8 * 64), ("tail_len", ctypes.c_size_t),
                ("head", ctypes.c_uint8 * 16), ("head_len", ctypes.c_size_t),
                ("head_checked", ctypes.c_bool), ("total", ctypes.c_uint64),
                ("failed", ctypes.c_bool), ("err", ctypes.c_int),
                ("commit", ctypes.c_void_p), ("arg", ctypes.c_void_p)]


COMMIT = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, ctypes.c_void_p)
_lib = None


def build_verify():
    """Compile bean_ota_verify.c the way the device compiles it (strict warnings)."""
    global _lib
    if _lib:
        return _lib
    so = os.path.join(tempfile.mkdtemp(), "ota_verify.so")
    import subprocess
    subprocess.check_call(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-shared", "-fPIC",
                           "-I" + INCLUDE, VERIFY_C, "-o", so])
    L = ctypes.CDLL(so)
    L.bean_ota_split_init.argtypes = [ctypes.POINTER(Split), COMMIT, ctypes.c_void_p]
    L.bean_ota_split_feed.argtypes = [ctypes.POINTER(Split), ctypes.c_void_p, ctypes.c_size_t]
    L.bean_ota_split_finish.argtypes = [ctypes.POINTER(Split), ctypes.POINTER(ctypes.POINTER(ctypes.c_uint8))]
    L.bean_ota_header_ok.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    L.bean_ota_header_ok.restype = ctypes.c_bool
    L.bean_ota_rs_to_der.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8),
                                      ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t)]
    _lib = L
    return L


def fake_image(size=4096, chip=0x0009, magic=0xE9):
    """A stand-in ESP32-S3 app image: the magic byte at 0 and the chip id at 12."""
    img = bytearray(os.urandom(size))
    img[0] = magic
    img[12] = chip & 0xFF
    img[13] = (chip >> 8) & 0xFF
    return bytes(img)


def feed_all(L, upload, chunk):
    """Push an upload through the split in chunks; returns (commit_rc, reassembled, sig)."""
    got = []

    @COMMIT
    def commit(data, n, arg):
        got.append(ctypes.string_at(data, n))
        return 0

    s = Split()
    L.bean_ota_split_init(ctypes.byref(s), commit, None)
    rc = 0
    view = (ctypes.c_uint8 * len(upload)).from_buffer_copy(upload)
    for off in range(0, len(upload), chunk):
        rc = L.bean_ota_split_feed(ctypes.byref(s), ctypes.addressof(view) + off, min(chunk, len(upload) - off))
        if rc != 0:
            break
    sig = ctypes.POINTER(ctypes.c_uint8)()
    if rc == 0:
        rc = L.bean_ota_split_finish(ctypes.byref(s), ctypes.byref(sig))
    return rc, b"".join(got), (ctypes.string_at(sig, 64) if rc == 0 and sig else None)


class TestSplit(unittest.TestCase):
    """The rolling window splits [image][64-byte signature] at any chunk size."""
    def setUp(s):
        s.L = build_verify()

    def test_round_trip_any_chunk(self):                          # B31: the image is everything but the last 64 bytes
        upload = fake_image(5000) + os.urandom(64)
        image, sig = upload[:-64], upload[-64:]
        for chunk in (1, 3, 13, 63, 64, 65, 512, 4096, len(upload)):
            rc, got, s_sig = feed_all(self.L, upload, chunk)
            self.assertEqual(rc, 0, chunk)
            self.assertEqual(got, image, chunk)
            self.assertEqual(s_sig, sig, chunk)

    def test_single_feed(self):
        upload = fake_image(300) + os.urandom(64)
        rc, got, sig = feed_all(self.L, upload, len(upload))
        self.assertEqual((rc, got, sig), (0, upload[:-64], upload[-64:]))

    def test_short_upload(self):                                    # OTA-04: fewer than 64 bytes cannot hold a signature
        upload = fake_image(63)
        rc, got, sig = feed_all(self.L, upload, 7)
        self.assertEqual(rc, -1)                                      # OTA_ERR_SHORT
        self.assertIsNone(sig)

    def test_bad_magic_is_sticky(self):                             # OTA-04
        upload = fake_image(300, magic=0xE8) + os.urandom(64)
        rc, got, sig = feed_all(self.L, upload, 100)
        self.assertEqual(rc, -2)                                        # OTA_ERR_HEADER
        self.assertIsNone(sig)

    def test_wrong_chip_is_refused(self):
        upload = fake_image(300, chip=0x000F) + os.urandom(64)            # not ESP32-S3
        self.assertEqual(feed_all(self.L, upload, 64)[0], -2)

    def test_header_ok(self):
        ok = self.L.bean_ota_header_ok
        head = fake_image(16)
        self.assertTrue(ok(head, 16))
        self.assertFalse(ok(head, 13))                                     # too short to read the chip id
        bad = bytearray(head); bad[12] = 0x0F
        self.assertFalse(ok(bytes(bad), 16))

    def test_commit_failure_propagates(self):
        @COMMIT
        def refuse(data, n, arg):
            return -42

        s = Split()
        self.L.bean_ota_split_init(ctypes.byref(s), refuse, None)
        upload = fake_image(300) + os.urandom(64)
        view = (ctypes.c_uint8 * len(upload)).from_buffer_copy(upload)
        self.assertEqual(self.L.bean_ota_split_feed(ctypes.byref(s), ctypes.addressof(view), len(upload)), -42)
        self.assertEqual(self.L.bean_ota_split_feed(ctypes.byref(s), ctypes.addressof(view), 1), -42)  # sticky


class TestDer(unittest.TestCase):
    """bean_ota_rs_to_der produces the canonical DER mbedtls_pk_verify wants."""
    def setUp(s):
        s.L = build_verify()

    def to_der(s, rs, cap=128):
        der = (ctypes.c_uint8 * cap)()
        n = ctypes.c_size_t(0)
        rc = s.L.bean_ota_rs_to_der((ctypes.c_uint8 * 64).from_buffer_copy(rs), der, cap, ctypes.byref(n))
        s.assertEqual(rc, 0)
        return bytes(der[:n.value])

    def test_matches_cryptography(self):
        for _ in range(20):
            key = ec.generate_private_key(ec.SECP256R1())
            der = key.sign(os.urandom(100), ec.ECDSA(hashes.SHA256()))
            r, s_ = utils.decode_dss_signature(der)
            rs = r.to_bytes(32, "big") + s_.to_bytes(32, "big")
            self.assertEqual(self.to_der(rs), der)

    def test_leading_zeros_and_high_bit(self):
        rs = b"\x00" * 10 + b"\x01" + os.urandom(21) + b"\xff" + os.urandom(31)   # r has leading zeros, s has the high bit
        der = self.to_der(rs)
        r, s_ = utils.decode_dss_signature(der)
        self.assertEqual(r.to_bytes(32, "big"), rs[:32])
        self.assertEqual(s_.to_bytes(32, "big"), rs[32:])
        self.assertEqual(der[0], 0x30)                                          # SEQUENCE

    def test_capacity(self):
        rs = b"\x80" + b"\x00" * 31 + b"\x80" + b"\x00" * 31                   # both high bit set: the widest form (72 bytes)
        der = (ctypes.c_uint8 * 72)()
        n = ctypes.c_size_t(0)
        self.assertEqual(self.L.bean_ota_rs_to_der((ctypes.c_uint8 * 64).from_buffer_copy(rs), der, 72, ctypes.byref(n)), 0)
        self.assertEqual(self.L.bean_ota_rs_to_der((ctypes.c_uint8 * 64).from_buffer_copy(rs), der, 71, ctypes.byref(n)), -1)


# ---------------------------------------------------------------- the signing tool
class TestSignTool(unittest.TestCase):
    """sign_ota.py with its keys in a temp directory: keygen, sign, verify."""
    def setUp(s):
        s.tmp = tempfile.mkdtemp()
        s.keys = os.path.join(s.tmp, "keys")
        os.mkdir(s.keys)
        from pathlib import Path
        for name, path in (("HEADER", Path(s.tmp, "ota_public_key.h")),
                           ("PRIVKEY", Path(s.keys, "ota_private_key.pem")),
                           ("KEYDIR", Path(s.keys))):
            old = getattr(sign_ota, name)
            setattr(sign_ota, name, path)
            s.addCleanup(setattr, sign_ota, name, old)

    def test_keygen_refuses_to_overwrite(s):
        sign_ota.cmd_keygen(argparse.Namespace(force=False))
        s.assertTrue(os.path.exists(sign_ota.PRIVKEY))
        s.assertEqual(stat.S_IMODE(os.stat(sign_ota.PRIVKEY).st_mode), 0o600)
        with s.assertRaises(SystemExit):
            sign_ota.cmd_keygen(argparse.Namespace(force=False))
        sign_ota.cmd_keygen(argparse.Namespace(force=True))                   # --force replaces it

    def test_sign_verify_round_trip(s):
        sign_ota.cmd_keygen(argparse.Namespace(force=False))
        image = fake_image(2048)
        src = os.path.join(s.tmp, "app.bin")
        open(src, "wb").write(image)
        out = os.path.join(s.tmp, "app.bin.signed")
        sign_ota.cmd_sign(argparse.Namespace(image=src, out=out))
        data = open(out, "rb").read()
        s.assertEqual(data[:len(image)], image)                          # the image passes through unchanged
        s.assertEqual(len(data), len(image) + 64)                          # plus the 64-byte raw signature
        key = serialization.load_pem_private_key(open(sign_ota.PRIVKEY, "rb").read(), password=None)
        rs = data[len(image):]                                            # the raw r||s verifies against the image
        try:
            key.public_key().verify(utils.encode_dss_signature(
                int.from_bytes(rs[:32], "big"), int.from_bytes(rs[32:], "big")), image, ec.ECDSA(hashes.SHA256()))
        except InvalidSignature:
            s.fail("the signed file does not verify against the key that signed it")
        sign_ota.cmd_verify(argparse.Namespace(signed=out))                   # must not exit
        tampered = bytearray(open(out, "rb").read()); tampered[-1] ^= 0x01
        open(out, "wb").write(bytes(tampered))
        with s.assertRaises(SystemExit):
            sign_ota.cmd_verify(argparse.Namespace(signed=out))

    def test_sign_refuses_a_foreign_image(s):
        sign_ota.cmd_keygen(argparse.Namespace(force=False))
        for img, why in ((fake_image(100, magic=0xE8), "magic"),
                         (fake_image(100, chip=0x1234), "chip"),
                         (b"\xe9" * 5, "short")):
            src = os.path.join(s.tmp, "bad.bin")
            open(src, "wb").write(img)
            with s.assertRaises(SystemExit) as cx:
                sign_ota.cmd_sign(argparse.Namespace(image=src, out=None))
            s.assertIn(why, str(cx.exception))

    def test_sign_refuses_a_mismatched_key(s):
        sign_ota.cmd_keygen(argparse.Namespace(force=False))
        other = ec.generate_private_key(ec.SECP256R1())
        open(sign_ota.PRIVKEY, "wb").write(other.private_bytes(
            serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
        src = os.path.join(s.tmp, "app.bin")
        open(src, "wb").write(fake_image(100))
        with s.assertRaises(SystemExit):
            sign_ota.cmd_sign(argparse.Namespace(image=src, out=None))


# ---------------------------------------------------------------- end to end, over HTTP
class TestUpload(unittest.TestCase):
    """The fake device with the real ECDSA check: a signed upload is accepted,
    anything else is refused, and the B32 confirm flag rides along in the status."""
    def setUp(s):
        s.dev, s.srv = fake_device.serve()
        s.addCleanup(s.srv.server_close)
        s.addCleanup(s.srv.shutdown)
        s.token = None

    def call(s, method, path, body=None, raw=None):
        c = http.client.HTTPConnection("127.0.0.1", s.srv.server_port, timeout=5)
        s.addCleanup(c.close)
        headers = {"X-Bean-Session": s.token} if s.token else {}
        if raw is not None:
            headers["Content-Type"] = "application/octet-stream"
            data = raw
        else:
            data = json.dumps(body) if body is not None else None
        c.request(method, path, data, headers)
        r = c.getresponse()
        b = r.read()
        return r.status, (json.loads(b) if b[:1] in (b"{", b"[") else b)

    def login(s):
        code, b = s.call("POST", "/api/login", {"password": s.dev.password()})
        s.token = b.get("session")
        return code

    def signed_upload(s):
        """A fake image and a key made for this test, which the fake device then accepts. So no private key is needed, and CI runs it too."""
        key = ec.generate_private_key(ec.SECP256R1())
        s.dev.ota_pub = key.public_key()
        image = fake_image(2048)
        der = key.sign(image, ec.ECDSA(hashes.SHA256()))
        r, s_ = utils.decode_dss_signature(der)
        return image + r.to_bytes(32, "big") + s_.to_bytes(32, "big")

    @unittest.skipUnless(os.path.exists(PRIVKEY), "no OTA private key on this computer")
    def test_the_real_key_matches_the_firmware(s):
        with open(PRIVKEY, "rb") as f:
            key = serialization.load_pem_private_key(f.read(), password=None)
        s.assertEqual(key.public_key().public_numbers(), fake_device.ota_public_key().public_numbers())

    def test_check_before_the_upload(s):                                   # the page asks this first, without a body
        check = lambda: s.call("POST", "/api/ota?check=1")
        s.assertEqual(check()[0], 401)
        s.login()
        s.assertEqual(check(), (200, {"ready": True}))
        s.assertEqual((s.dev.ota_accepted, s.dev.reboots), (0, 0))
        s.dev.battery = 3650
        s.assertEqual(check()[0], 409)                                     # OTA-03
        s.dev.battery = 3950
        s.dev.review = True
        s.assertEqual(check()[0], 200)                                     # OTA-05: the new firmware rolls back by itself
        s.dev.review = False
        s.dev.state = "ARMED"
        s.assertEqual(check()[0], 409)

    def test_valid_upload_is_accepted(s):
        s.assertEqual(s.login(), 200)
        upload = s.signed_upload()
        s.assertEqual(s.call("POST", "/api/ota", raw=upload), (200, {"updated": True, "rebooting": True}))
        s.assertTrue(s.dev.ota_pending)                                  # B32: the flag is up after the update

    def test_tampered_signature_is_refused(s):
        s.login()
        upload = bytearray(os.urandom(64) + os.urandom(64))                   # a random "signature"
        s.assertEqual(s.call("POST", "/api/ota", raw=bytes(upload))[0], 400)
        s.assertFalse(s.dev.ota_pending)

    def test_real_key_rejects_a_foreign_signature(s):
        """An upload signed by another key than the one in the firmware is refused."""
        s.login()
        other = ec.generate_private_key(ec.SECP256R1())
        image = fake_image(2048)
        der = other.sign(image, ec.ECDSA(hashes.SHA256()))
        r, s_ = utils.decode_dss_signature(der)
        upload = image + r.to_bytes(32, "big") + s_.to_bytes(32, "big")
        s.assertEqual(s.call("POST", "/api/ota", raw=upload)[1]["error"], "the signature does not match the firmware key")

    def test_small_upload_is_refused(s):                                   # a body of 64 bytes holds no image
        s.login()
        s.assertEqual(s.call("POST", "/api/ota", raw=b"\x00" * 64)[0], 400)

    def test_upload_waits_for_the_ground(s):
        s.login()
        s.dev.state = "ARMED"
        s.assertEqual(s.call("POST", "/api/ota", raw=fake_image(300) + b"\x00" * 64)[0], 409)

    def test_confirm_flag_clears_on_a_saved_config(s):                     # B32 / OTA-07
        s.login()
        s.assertEqual(s.call("POST", "/api/ota", raw=s.signed_upload()), (200, {"updated": True, "rebooting": True}))
        s.assertEqual(s.call("GET", "/api/status")[1]["ota_confirm_pending"], True)
        s.assertEqual(s.call("POST", "/api/config", {"config_version": 4, "flight": {"launch_accel_g": 3}})[0], 200)
        s.assertEqual(s.call("GET", "/api/status")[1]["ota_confirm_pending"], False)


if __name__ == "__main__":
    unittest.main()