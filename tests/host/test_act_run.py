"""Whole flights over the real decisions of V5 part 5 (FSD 13.1): the act layer, the glue to
the pyro executor and the pyro slots, the same C code the device runs (runlib.py).

  ACT-01  every valid combination of the channel functions flies; only the free pyro actions
          and a back-up ever come from this path, and the right channel fires
  ACT-02  a free action fires at its trigger, after its delay
  ACT-03  only in a confirmed flight, at most once, never after a false launch, never on the ground
  ACT-04  recovery first: a free action waits while a recovery fire is pending, a back-up is
          due on the first recovery failure and cancelled when the recovery succeeds after all
  SAF-03  every refusal of the executor is final for the action; nothing is asked twice
  FL-12   after a reset in flight an action that already fired is not repeated

The mapping from flight states to events (bean_flight.c) is not C that runs here: the tests
feed the events as that code derives them.

Run with: python3 -m unittest test_act_run
"""

import itertools
import unittest

from runlib import *

S = 1_000_000
DUAL = (FN_DROGUE, FN_MAIN, FN_OFF, FN_OFF, FN_OFF, FN_OFF)


def fired_channels(board):
    return sorted(ch for _, ch in board.fires)


def asks(commands):
    """The channels the run asked the executor to fire (the polls left out)."""
    return [ch for ch, op, _ in commands if op == OP_ASK]


class Act03ConfirmedOnce(unittest.TestCase):
    """ACT-03: a free action only in a confirmed flight and at most once."""

    def board(s, trig=TRIG_START, **kw):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF, trig=trig, **kw))
        return b

    def test_nothing_before_the_flight_is_confirmed(s):
        b = s.board()
        b.event(EV_START, t_us=0)
        # LAUNCH: off the ground, but not confirmed, so the flight task asks nothing
        s.assertEqual(b.tick(2 * S, h=10, phase=PHASE_ASCENT, confirmed=False, allowed=False), [])
        s.assertEqual(b.fires, [])
        # A false launch: back to ARMED, nothing may come of it
        b.event(EV_FALSE_LAUNCH, t_us=3 * S)
        s.assertEqual(b.tick(4 * S, h=0, phase=PHASE_GROUND, confirmed=False, allowed=False), [])
        s.assertEqual(b.tick(5 * S, h=0, phase=PHASE_ASCENT, confirmed=True), [])
        s.assertEqual(b.status(CH_P2), ST_IDLE)
        s.assertEqual(b.fires, [])

    def test_fires_when_confirmed_exactly_once(s):
        b = s.board()
        b.event(EV_START, t_us=0)
        b.tick(2 * S, h=10, phase=PHASE_ASCENT, confirmed=False, allowed=False)
        # Confirmed (ASCENT): asked, taken, and the pulse starts in the next run
        s.assertEqual(b.tick(3 * S, h=20), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertTrue(b.waiting(CH_P2))
        s.assertEqual(b.tick(3 * S + 10_000, h=21), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertEqual(b.fires, [(3 * S + 10_000, CH_P2)])
        s.assertFalse(b.waiting(CH_P2))
        s.assertEqual(b.status(CH_P2), ST_DONE)
        for t in range(4, 40):
            s.assertEqual(b.tick(t * S, h=100), [])
        s.assertEqual(len(b.fires), 1)

    def test_not_asked_when_the_flight_task_forbids_it(s):
        # After a restart nothing fires before the barometer has a fresh height (FL-12)
        b = s.board()
        b.event(EV_START, t_us=0)
        for t in range(1, 6):
            s.assertEqual(b.tick(t * S, h=30, allowed=False), [])
        s.assertEqual(b.fires, [])
        s.assertEqual(b.tick(6 * S, h=30, allowed=True), [(CH_P2, OP_ASK, ANS_ACCEPTED)])

    def test_no_pyro_after_landing(s):
        # SAF-03: a free action that is still waiting when the flight lands is consumed, and a
        # free action "at landing" is never asked: the landing disarms the pyros
        b = s.board(delay_ms=60_000)
        b.event(EV_START, t_us=0)
        b.tick(1 * S, h=20)
        b.event(EV_LANDED, t_us=9 * S, h=0, phase=PHASE_LANDED, confirmed=True)
        b.disarm()
        s.assertEqual(b.status(CH_P2), ST_CANCELLED)
        s.assertEqual(b.tick(10 * S, h=0, phase=PHASE_LANDED, confirmed=True, allowed=False), [])
        landing = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF, trig=TRIG_LANDED))
        landing.event(EV_LANDED, t_us=0, h=0, phase=PHASE_LANDED, confirmed=True)
        s.assertEqual(landing.status(CH_P2), ST_LATCHED)  # the landing is its trigger...
        s.assertEqual(landing.tick(1 * S, h=0, phase=PHASE_LANDED, confirmed=True, allowed=False), [])  # ...and still it is never asked
        s.assertEqual(landing.status(CH_P2), ST_LATCHED)
        s.assertEqual((b.fires, landing.fires), ([], []))


class Act02Triggers(unittest.TestCase):
    """ACT-02: a free action fires at its trigger, after its delay of 0 to 60 s."""

    def test_the_delay_runs_in_the_act_layer(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF, trig=TRIG_START, delay_ms=10_000))
        b.event(EV_START, t_us=0)
        for t in range(0, 10):  # 0 to 9 s: the delay is still running
            s.assertEqual(b.tick(t * S, h=5 + t), [])
        s.assertEqual(b.tick(10 * S, h=15), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.fires, [])  # taken, the pulse has not started yet
        s.assertEqual(b.tick(10 * S + 10_000, h=15), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertEqual(b.fires, [(10 * S + 10_000, CH_P2)])

    def test_each_trigger_fires_its_own_channel(s):
        # One flight with a drogue and three free pyro channels, each on another trigger (the apogee
        # trigger flies in Act04RecoveryFirst)
        cfgs = [mkcfg(fn=FN_DROGUE), mkcfg(fn=FN_FREE, trig=TRIG_START), mkcfg(fn=FN_FREE, trig=TRIG_BURNOUT),
                mkcfg(fn=FN_FREE, trig=TRIG_ALT_DOWN, min_alt_m=100.0), mkcfg(), mkcfg()]
        b = Board(cfgs)
        s.assertEqual(b.used, [True, True, True, True])
        b.event(EV_START, t_us=0)
        s.assertEqual(asks(b.tick(1 * S, h=20)), [CH_P1])
        b.event(EV_BURNOUT, t_us=2 * S, h=120)
        s.assertEqual(asks(b.tick(2 * S, h=120)), [CH_P2])
        b.event(EV_APOGEE, t_us=3 * S, h=150)
        s.assertEqual(asks(b.tick(3 * S, h=150, phase=PHASE_DESCENT)), [])
        s.assertEqual(asks(b.tick(4 * S, h=100, phase=PHASE_DESCENT)), [CH_P3])  # the crossing level
        b.tick(4 * S + 10_000, h=95, phase=PHASE_DESCENT)
        s.assertEqual(fired_channels(b), [1, 2, 3])  # never the drogue: it is not an act fire

    def test_minimum_altitude_is_a_floor(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF, trig=TRIG_APOGEE, min_alt_m=200.0))
        b.event(EV_APOGEE, t_us=0, h=150, phase=PHASE_DESCENT)
        s.assertEqual(b.tick(1 * S, h=140, phase=PHASE_DESCENT), [])  # below the floor: never
        s.assertEqual(b.status(CH_P2), ST_DUE)
        s.assertEqual(b.fires, [])


class Act04RecoveryFirst(unittest.TestCase):
    """ACT-04: recovery has the right of way; a back-up is due on the first recovery failure."""

    def test_a_free_action_waits_for_a_pending_recovery(s):
        b = Board(with_free(FN_DROGUE, FN_MAIN, FN_FREE, FN_BACKUP, FN_OFF, FN_OFF, trig=TRIG_APOGEE))
        b.event(EV_APOGEE, t_us=0, h=150, phase=PHASE_DESCENT)
        # The drogue fire is asked and pending: the free action waits, the back-up is not due
        s.assertEqual(b.tick(1 * S, h=140, phase=PHASE_DESCENT, recovery_active=True), [])
        s.assertEqual(b.status(CH_P2), ST_DUE)
        s.assertEqual(b.status(CH_P3), ST_IDLE)
        # The drogue fired: the free action goes
        s.assertEqual(b.tick(2 * S, h=130, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(2 * S + 10_000, h=130, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])

    def test_a_waiting_back_up_blocks_the_free_actions(s):
        b = Board(with_free(FN_DROGUE, FN_MAIN, FN_FREE, FN_BACKUP, FN_OFF, FN_OFF, trig=TRIG_APOGEE))
        b.event(EV_APOGEE, t_us=0, h=150, phase=PHASE_DESCENT)
        b.event(EV_RECOVERY_FAIL, t_us=1 * S, h=150, phase=PHASE_DESCENT)
        # The back-up goes first, and alone; the flight task reports it as "recovery active"
        s.assertEqual(b.tick(1 * S, h=150, phase=PHASE_DESCENT, recovery_active=True), [(CH_P3, OP_ASK, ANS_ACCEPTED)])
        s.assertTrue(b.waiting(CH_P3))
        s.assertEqual(b.tick(1 * S + 10_000, h=150, phase=PHASE_DESCENT, recovery_active=True), [(CH_P3, OP_POLL, ANS_FIRED)])
        s.assertFalse(b.waiting(CH_P3))
        s.assertEqual(b.tick(2 * S, h=150, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])

    def test_back_up_fires_on_the_first_recovery_failure(s):
        b = Board(cfg6(DUAL[0], DUAL[1], FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        s.assertEqual(b.used, [True, True, True, False])
        b.event(EV_RECOVERY_FAIL, t_us=5 * S, h=80, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(b.tick(5 * S, h=80, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(5 * S + 10_000, h=80, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertEqual(fired_channels(b), [CH_P2])
        # It is spent: a second failure asks nothing
        b.event(EV_RECOVERY_FAIL, t_us=6 * S, h=70, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(b.tick(6 * S, h=70, phase=PHASE_DESCENT), [])
        s.assertEqual(b.status(CH_P2), ST_DONE)

    def test_a_recovery_that_succeeds_cancels_the_back_up(s):
        b = Board(cfg6(DUAL[0], DUAL[1], FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_RECOVERY_FAIL, t_us=5 * S, h=80, phase=PHASE_DESCENT, confirmed=True)
        b.event(EV_RECOVERY_OK, t_us=5 * S, h=80, phase=PHASE_DESCENT, confirmed=True)  # before the next run
        s.assertEqual(b.tick(5 * S, h=80, phase=PHASE_DESCENT), [])
        s.assertEqual(b.status(CH_P2), ST_CANCELLED)
        s.assertEqual(b.fires, [])
        # A later failure is a new rescue
        b.event(EV_RECOVERY_FAIL, t_us=6 * S, h=60, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(b.tick(6 * S, h=60, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])

    def test_nothing_without_a_failure(s):
        # A back-up that is never needed never fires
        b = Board(cfg6(DUAL[0], DUAL[1], FN_BACKUP, FN_FREE, FN_OFF, FN_OFF))
        b.event(EV_RECOVERY_OK, t_us=5 * S, h=80, phase=PHASE_DESCENT, confirmed=True)
        for t in range(1, 30):
            b.tick(t * S, h=max(0, 150 - 5 * t), phase=PHASE_DESCENT)
        s.assertEqual(b.fires, [])
        s.assertEqual((b.status(CH_P2), b.status(CH_P3)), (ST_IDLE, ST_IDLE))


class Saf03Refusals(unittest.TestCase):
    """SAF-03: what the executor refuses never fires; the glue does not keep asking."""

    def test_busy_is_asked_again(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_START, t_us=0)
        b.busy.add(CH_P2)  # the executor still has a request of this channel on its way
        s.assertEqual(b.tick(1 * S, h=20), [(CH_P2, OP_ASK, ANS_BUSY)])
        s.assertEqual(b.status(CH_P2), ST_DUE)
        b.busy.clear()
        s.assertEqual(b.tick(1 * S + 10_000, h=20), [(CH_P2, OP_ASK, ANS_ACCEPTED)])

    def test_a_pending_request_is_polled_and_never_asked_again(s):
        # While the executor still has the request, every run only reads its result. Asking again
        # would rely on the executor's own guard to refuse it (SAF-04).
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF))
        b.fire_delay_ms = 1_000  # the request waits inside the executor
        b.event(EV_START, t_us=0)
        s.assertEqual(b.tick(1 * S, h=20), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        for ms in (100, 200, 500, 999):
            s.assertEqual(b.tick(1 * S + ms * 1000, h=20 + ms // 100), [(CH_P2, OP_POLL, ANS_QUIET)])
            s.assertTrue(b.waiting(CH_P2))
        s.assertEqual(b.tick(1 * S + 1_000_000, h=21), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertFalse(b.waiting(CH_P2))
        s.assertEqual(b.fires, [(1 * S + 1_000_000, CH_P2)])

    def test_a_final_refusal_is_asked_once(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_START, t_us=0)
        b.disarm()  # the pyros are not armed: the executor refuses for good
        s.assertEqual(b.tick(1 * S, h=20), [(CH_P2, OP_ASK, ANS_REFUSED)])
        s.assertEqual(b.status(CH_P2), ST_CANCELLED)
        for t in range(2, 10):
            s.assertEqual(b.tick(t * S, h=20), [])
        s.assertEqual(b.fires, [])

    def test_without_a_recovery_set_nothing_fires(s):
        # SAF-03 in the executor: a pyro needs the recovery, whatever the glue asks
        b = Board(with_free(FN_OFF, FN_OFF, FN_FREE, FN_FREE, FN_OFF, FN_OFF))
        s.assertEqual(b.used, [False] * 4)  # a free action alone is not a pyro flight
        b.set = PyroSet()
        s.assertTrue(b.set.arm([True, True, True, True]))  # even with the slots armed by hand
        b.event(EV_START, t_us=0)
        s.assertEqual(b.tick(1 * S, h=50), [(CH_P2, OP_ASK, ANS_REFUSED), (CH_P3, OP_ASK, ANS_REFUSED)])
        for t in range(2, 20):
            b.tick(t * S, h=50)
        s.assertEqual(b.fires, [])

    def test_a_disarm_cancels_a_fire_that_still_waits(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF, delay_ms=5_000))
        b.event(EV_START, t_us=0)
        s.assertEqual(b.tick(5 * S, h=50), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        b.disarm()  # the landing: the fire that waits is cancelled
        s.assertEqual(b.tick(5 * S + 10_000, h=0, phase=PHASE_LANDED), [(CH_P2, OP_POLL, ANS_ENDED)])
        s.assertFalse(b.waiting(CH_P2))
        s.assertEqual(b.fires, [])

    def test_a_bench_simulation_spends_the_action_without_a_pulse(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_START, t_us=0)
        b.tick(1 * S, h=20)
        p, f = b.pending[CH_P2]
        s.assertEqual(p.step(f, 1 * S + 10_000, usb=True), USB)  # on the connector a bench flight drives no pin
        del b.pending[CH_P2]
        b.results[CH_P2] = USB
        s.assertEqual(b.tick(2 * S, h=25), [(CH_P2, OP_POLL, ANS_BENCH)])
        s.assertEqual(b.status(CH_P2), ST_DONE)
        s.assertEqual(b.tick(3 * S, h=30), [])


class Fl12ResetInFlight(unittest.TestCase):
    """FL-12: after a reset in flight the decisions start again; what fired never fires again."""

    def test_an_action_that_fired_is_not_repeated(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_START, t_us=0)
        b.tick(1 * S, h=20)
        b.tick(1 * S + 10_000, h=21)
        s.assertEqual(len(b.fires), 1)
        # The reset: the decisions are RAM and start again with the events that already happened;
        # the pyro slots come back from RTC memory
        kept = b.set
        b.new_session(arm=False)
        b.set = kept.resume()
        b.event(EV_START, t_us=2 * S, h=100)
        s.assertEqual(b.tick(2 * S, h=100), [(CH_P2, OP_ASK, ANS_ALREADY)])
        s.assertEqual(b.status(CH_P2), ST_DONE)
        s.assertEqual(b.tick(3 * S, h=100), [])
        s.assertEqual(len(b.fires), 1)

    def test_an_action_that_was_still_waiting_continues(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF, trig=TRIG_APOGEE, delay_ms=30_000))
        b.event(EV_APOGEE, t_us=0, h=150, phase=PHASE_DESCENT)
        b.tick(10 * S, h=100, phase=PHASE_DESCENT)
        s.assertEqual(b.fires, [])
        kept = b.set  # the reset 10 s into the delay
        b.new_session(arm=False)
        b.set = kept.resume()
        b.event(EV_APOGEE, t_us=20 * S, h=50, phase=PHASE_DESCENT)
        s.assertEqual(b.tick(25 * S, h=50, phase=PHASE_DESCENT), [])  # the delay starts again
        s.assertEqual(b.tick(50 * S, h=20, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(50 * S + 10_000, h=20, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])

    def test_after_a_long_outage_the_pyros_are_not_armed(s):
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF))
        kept = b.set
        b.new_session(arm=False)
        b.set = kept.resume(10.5)
        b.event(EV_START, t_us=0)
        s.assertEqual(b.tick(1 * S, h=100), [(CH_P2, OP_ASK, ANS_REFUSED)])
        s.assertEqual(b.fires, [])


class Act01EveryCombination(unittest.TestCase):
    """ACT-01 acceptance: every valid combination of the five channel functions flies. Only the free
    actions on pyro channels and a back-up come out of this path, each channel once, the right one."""

    def test_every_valid_combination_flies(s):
        n = 0
        for p0, p1, p2, p3 in itertools.product(range(5), repeat=4):
            for s0, s1 in itertools.product((FN_OFF, FN_FREE), repeat=2):
                fns = (p0, p1, p2, p3, s0, s1)
                b = Board(cfg6(*fns))
                s.assertEqual(b.used, used_pyros(cfg6(*fns)), fns)
                b.event(EV_START, t_us=0)
                b.tick(1 * S, h=20)
                b.tick(1 * S + 10_000, h=21)
                b.event(EV_BURNOUT, t_us=2 * S, h=60)
                b.tick(2 * S, h=60)
                b.tick(2 * S + 10_000, h=61)
                b.event(EV_APOGEE, t_us=3 * S, h=150)
                for t in (3 * S, 3 * S + 10_000, 4 * S, 5 * S):
                    b.tick(t, h=150 - (t - 3 * S) // S, phase=PHASE_DESCENT)
                b.event(EV_LANDED, t_us=6 * S, h=0, phase=PHASE_LANDED)
                b.disarm()
                b.tick(6 * S, h=0, phase=PHASE_LANDED, allowed=False)
                # SAF-03: a pyro fires only with the recovery set, so a free action on a pyro channel
                # fires only when one of P0..P3 is the drogue. A servo free action is not a pyro.
                drogue = FN_DROGUE in fns[:4]
                free_pyros = [i for i in range(4) if fns[i] == FN_FREE]
                want = sorted(free_pyros) if drogue else []
                s.assertEqual(fired_channels(b), want, fns)
                s.assertTrue(all(t <= 6 * S for t, _ in b.fires), fns)
                for ch in free_pyros:
                    s.assertEqual(sum(1 for _, c in b.fires if c == ch), 1 if drogue else 0, (fns, ch))
                    s.assertEqual(b.status(ch), ST_DONE if drogue else ST_CANCELLED, (fns, ch))
                for ch in range(4):  # a back-up is never needed in this flight, a parachute is no act fire
                    if fns[ch] in (FN_DROGUE, FN_MAIN, FN_BACKUP):
                        s.assertEqual(b.status(ch), ST_IDLE, (fns, ch))
                n += 1
        s.assertEqual(n, 5**4 * 2**2)


class RunQueries(unittest.TestCase):
    def test_waiting_and_null_safety(s):
        L = build3()
        s.assertFalse(L.act_run_waiting(None, 0))
        r = Run()
        L.act_run_init(ctypes.byref(r))
        s.assertFalse(L.act_run_waiting(ctypes.byref(r), 0))
        s.assertFalse(L.act_run_waiting(ctypes.byref(r), 4))
        s.assertFalse(L.act_run_waiting(ctypes.byref(r), -1))
        L.act_run_init(None)
        s.assertEqual(L.act_run_step(None, None, None, True, None, 0), 0)

    def test_a_poll_of_a_channel_without_a_request_is_ignored(s):
        L = build3()
        cfgs = macts(cfg6(FN_DROGUE, FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        a = Act()
        L.act_init(ctypes.byref(a), ctypes.byref(cfgs))
        r = Run()
        L.act_run_init(ctypes.byref(r))
        s.assertEqual(L.act_run_polled(ctypes.byref(r), ctypes.byref(a), CH_P2, FIRED), ANS_QUIET)
        s.assertFalse(r.waiting[CH_P2])


if __name__ == "__main__":
    unittest.main()
