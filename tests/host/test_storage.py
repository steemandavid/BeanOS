"""Power loss while the file list is being written (LOG-05, LOG-06)"""
import ctypes, random, unittest
from flightlib import build
L = build(); N = 4096
def peek(k): b = ctypes.create_string_buffer(N); L.safe_peek(k, b); return b.raw[:N]

class SafeSector(unittest.TestCase):
    def run_cuts(s, direct, before):
        """-> number of power cuts after which the sector was neither the old nor the new version"""
        r = random.Random(1); bad = cuts = 0
        for cut in range(1, 12):
            L.safe_wipe(); s.assertTrue(L.safe_boot(0)); now = {}
            for k in range(before): t = k % 4; now[t] = r.randbytes(N); s.assertTrue(L.safe_put(t, now[t], 0, 0))
            new = r.randbytes(N); done = L.safe_put(1, new, cut, direct)
            if done: break
            cuts += 1; s.assertTrue(L.safe_boot(0)); got = peek(1); bad += got not in (now[1], new)
            for t in (0, 2, 3): s.assertEqual(peek(t), now[t])
            again = r.randbytes(N); s.assertTrue(L.safe_put(1, again, 0, 0)); s.assertTrue(L.safe_boot(0)); s.assertEqual(peek(1), again)
        s.assertGreaterEqual(cuts, 2); return bad
    def test_without_journal_loses_the_sector(s): s.assertGreater(s.run_cuts(1, 8), 0)     # the fault seen on the device
    def test_every_cut_keeps_old_or_new(s):
        for before in (4, 8, 126, 127, 128, 129, 256, 300): s.assertEqual(s.run_cuts(0, before), 0, before)  # 128 entries fit in the list
    def test_cut_during_repair(s):
        r = random.Random(2)
        for first in range(1, 8):
            for second in range(1, 5):
                L.safe_wipe(); L.safe_boot(0); old = r.randbytes(N); new = r.randbytes(N); L.safe_put(1, old, 0, 0); L.safe_put(1, new, first, 0)
                L.safe_boot(second); L.safe_boot(0); s.assertIn(peek(1), (old, new), (first, second))
    def test_random_cuts(s):
        r = random.Random(3); L.safe_wipe(); L.safe_boot(0); now = {k: b"\xff"*N for k in range(4)}
        for _ in range(3000):
            k = r.randrange(4); new = r.randbytes(N); cut = r.choice((0, 0, r.randint(1, 8)))
            if L.safe_put(k, new, cut, 0): now[k] = new
            else: L.safe_boot(r.choice((0, 1, 2, 3))); L.safe_boot(0); got = peek(k); s.assertIn(got, (now[k], new)); now[k] = got
            for q in range(4): s.assertEqual(peek(q), now[q])

if __name__ == "__main__": unittest.main()
