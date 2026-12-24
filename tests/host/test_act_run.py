"""Whole flights over the real decisions of V5 part 5 (FSD 13.1): the act layer, the glue to
the pyro executor and the pyro slots, the same C code the device runs (runlib.py).

  ACT-01  every valid combination of the channel functions flies; only the free pyro actions
          and a back-up ever come from this path, and the right channel fires
  ACT-02  a free action fires at its trigger, after its delay
  ACT-03  only in a confirmed flight, at most once, never after a false launch, never on the ground
          (the servo clause: a servo may move again after landing)
  ACT-06  a servo free action moves once in a confirmed flight, is refused after a restart in
          flight, and the refusal is final for the action
  ACT-04  recovery first: a free action waits while a recovery fire is pending and while a
          back-up still has to fire
  ACT-10  a back-up always fires, one second after the parachute it backs up, also when that
          parachute fired and opened, and also when it could not fire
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
    """ACT-04: recovery has the right of way. ACT-10 (B24): a back-up always fires, one second
    after the parachute it backs up."""

    def test_a_free_action_waits_for_a_pending_recovery(s):
        b = Board(with_free(FN_DROGUE, FN_MAIN, FN_FREE, FN_BACKUP, FN_OFF, FN_OFF, trig=TRIG_APOGEE))
        b.event(EV_APOGEE, t_us=0, h=150, phase=PHASE_DESCENT)
        # The drogue fire is asked and pending: the free action waits, the back-up is not due yet
        s.assertEqual(b.tick(1 * S, h=140, phase=PHASE_DESCENT, recovery_active=True), [])
        s.assertEqual(b.status(CH_P2), ST_DUE)
        s.assertEqual((b.status(CH_P3), b.recovery_active()), (ST_IDLE, False))
        # The drogue fired: the free action goes
        s.assertEqual(b.tick(2 * S, h=130, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(2 * S + 10_000, h=130, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])

    def test_a_free_action_waits_while_a_back_up_still_has_to_fire(s):
        b = Board(with_free(FN_DROGUE, FN_MAIN, FN_FREE, FN_BACKUP, FN_OFF, FN_OFF, trig=TRIG_APOGEE))
        b.event(EV_APOGEE, t_us=0, h=150, phase=PHASE_DESCENT)
        b.tick(1 * S, h=140, phase=PHASE_DESCENT, recovery_active=True)  # drogue pending
        b.event(EV_DROGUE_FIRED, t_us=1 * S, h=140, phase=PHASE_DESCENT)
        # One second after the drogue pulse the back-up is due; the free action, due all along, waits
        s.assertTrue(b.recovery_active())
        s.assertEqual(b.tick(1 * S + 999_000, h=139, phase=PHASE_DESCENT, recovery_active=b.recovery_active()), [])
        s.assertEqual(asks(b.tick(2 * S, h=138, phase=PHASE_DESCENT, recovery_active=b.recovery_active())), [CH_P3])
        s.assertEqual(b.tick(2 * S + 10_000, h=138, phase=PHASE_DESCENT, recovery_active=b.recovery_active()), [(CH_P3, OP_POLL, ANS_FIRED)])
        s.assertFalse(b.recovery_active())
        s.assertEqual(asks(b.tick(2 * S + 20_000, h=138, phase=PHASE_DESCENT)), [CH_P2])
        s.assertEqual(b.tick(2 * S + 30_000, h=138, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertEqual(fired_channels(b), [CH_P2, CH_P3])
        s.assertLess(b.fires[0], b.fires[1])  # the back-up first

    def test_a_back_up_fires_one_second_after_the_drogue(s):
        b = Board(cfg6(FN_DROGUE, FN_OFF, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        s.assertEqual(b.used, [True, False, True, False])
        b.event(EV_DROGUE_FIRED, t_us=5 * S, h=80, phase=PHASE_DESCENT)
        s.assertEqual(b.tick(5 * S + 999_000, h=79, phase=PHASE_DESCENT), [])
        s.assertEqual(b.tick(6 * S, h=78, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(6 * S + 10_000, h=78, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertEqual(b.fires, [(6 * S + 10_000, CH_P2)])
        s.assertEqual(b.tick(7 * S, h=77, phase=PHASE_DESCENT), [])  # once
        s.assertEqual(b.status(CH_P2), ST_DONE)

    def test_a_back_up_of_the_main_waits_for_the_main(s):
        cfgs = backups(cfg6(FN_DROGUE, FN_MAIN, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF), (CH_P2, BACKUP_MAIN))
        b = Board(cfgs)
        b.event(EV_DROGUE_FIRED, t_us=5 * S, h=400, phase=PHASE_DESCENT)
        for t in (5 * S + 999_000, 6 * S, 10 * S):
            s.assertEqual(b.tick(t, h=300, phase=PHASE_DESCENT), [])
        b.event(EV_MAIN_FIRED, t_us=20 * S, h=150, phase=PHASE_DESCENT)
        s.assertEqual(b.tick(20 * S + 999_000, h=149, phase=PHASE_DESCENT), [])
        s.assertEqual(b.tick(21 * S, h=148, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(21 * S + 10_000, h=148, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertEqual(fired_channels(b), [CH_P2])

    def test_a_back_up_also_follows_a_drogue_that_could_not_fire(s):
        # The drogue fire was refused: the event is the same, and the back-up still follows (B24)
        b = Board(cfg6(FN_DROGUE, FN_OFF, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_DROGUE_FIRED, t_us=5 * S, h=80, phase=PHASE_DESCENT)
        s.assertEqual(b.tick(6 * S, h=78, phase=PHASE_DESCENT), [(CH_P2, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(6 * S + 10_000, h=78, phase=PHASE_DESCENT), [(CH_P2, OP_POLL, ANS_FIRED)])
        s.assertFalse(b.fired(CH_P0))

    def test_nothing_before_a_parachute_fired(s):
        b = Board(cfg6(FN_DROGUE, FN_MAIN, FN_BACKUP, FN_FREE, FN_OFF, FN_OFF))
        b.event(EV_START, t_us=0)
        b.event(EV_BURNOUT, t_us=2 * S, h=80)
        b.event(EV_APOGEE, t_us=3 * S, h=150)
        for t in (1 * S, 3 * S, 4 * S, 60 * S):
            b.tick(t, h=100, phase=PHASE_DESCENT)
        s.assertEqual(fired_channels(b), [CH_P3])  # only the free action (its trigger is "start")
        s.assertEqual((b.status(CH_P2), b.recovery_active()), (ST_IDLE, False))

    def test_a_back_up_counts_from_the_pulse_not_from_the_poll(s):
        # The flight task reads the result up to 10 ms late; the back-up counts from the pulse itself
        b = Board(cfg6(FN_DROGUE, FN_OFF, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_DROGUE_FIRED, t_us=5 * S, h=80, phase=PHASE_DESCENT)  # the pulse started at 5.000 s
        s.assertEqual(asks(b.tick(6 * S + 9_000, h=78, phase=PHASE_DESCENT)), [CH_P2])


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

    def test_a_free_action_alone_is_a_pyro_flight(s):
        # B25 (David, 2026-12-24): any pyro channel with a function makes it a pyro flight. Without a
        # drogue the free actions are armed, the flight passes "recovery set" to the executor, and they fire.
        b = Board(with_free(FN_OFF, FN_OFF, FN_FREE, FN_FREE, FN_OFF, FN_OFF))
        s.assertEqual(b.used, [False, False, True, True])
        s.assertTrue(b.recovery)
        b.event(EV_START, t_us=0)
        s.assertEqual(b.tick(1 * S, h=20), [(CH_P2, OP_ASK, ANS_ACCEPTED), (CH_P3, OP_ASK, ANS_ACCEPTED)])
        b.tick(1 * S + 10_000, h=21)
        s.assertEqual(fired_channels(b), [CH_P2, CH_P3])

    def test_the_recovery_gate_of_the_executor_still_counts(s):
        # SAF-03 in the executor itself: with the flight not a pyro flight (recovery not set), every
        # ask is refused for good, even with the slots armed by hand
        b = Board(with_free(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF))
        b.recovery = False
        b.event(EV_START, t_us=0)
        s.assertEqual(b.tick(1 * S, h=20), [(CH_P2, OP_ASK, ANS_REFUSED)])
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

    def test_a_restart_in_flight_recovers_a_drogue_back_up(s):
        # The device's act_resume() replays EV_DROGUE_FIRED when the flight state is DROGUE..MAIN,
        # so a back-up of the drogue still follows its parachute after a reset in flight (B24).
        b = Board(cfg6(FN_DROGUE, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        b.event(EV_DROGUE_FIRED, t_us=5 * S, h=80, phase=PHASE_DESCENT)
        kept = b.set  # the reset happens with the drogue already fired
        b.new_session(arm=False)
        b.set = kept.resume()
        b.event(EV_DROGUE_FIRED, t_us=6 * S, h=80, phase=PHASE_DESCENT)  # act_resume replays it
        s.assertEqual(b.tick(6 * S + 999_000, h=79, phase=PHASE_DESCENT), [])  # its second runs again
        s.assertEqual(b.tick(7 * S, h=78, phase=PHASE_DESCENT), [(CH_P1, OP_ASK, ANS_ACCEPTED)])
        s.assertEqual(b.tick(7 * S + 10_000, h=78, phase=PHASE_DESCENT), [(CH_P1, OP_POLL, ANS_FIRED)])
        s.assertEqual(b.fires, [(7 * S + 10_000, CH_P1)])


class ServoFreeActions(unittest.TestCase):
    """The servo half of the run (the servo clause of ACT-03, ACT-06): a free action on S0/S1 comes
    out of the glue as a MOVE command while the servo gate is open (in flight, or after landing), and
    the real servo decisions (servo_logic.c) decide whether the servo moved."""

    def board(s):
        return Board(with_free(FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_FREE, FN_FREE))

    def test_a_servo_moves_once_in_a_confirmed_flight(s):
        b = s.board()
        b.event(EV_START, t_us=0)
        # On the ground the servo gate is closed: nothing moves (the actions are latched, but the
        # act layer is not even stepped, so they never become due)
        s.assertEqual(b.tick(1 * S, h=10, confirmed=False, allowed=False), [])
        s.assertEqual((b.moves, (b.status(CH_S0), b.status(CH_S1))), ([], (ST_LATCHED, ST_LATCHED)))
        # Confirmed (ASCENT): the gate is open, both servos move, once
        s.assertEqual(b.tick(2 * S, h=20, servo_allowed=True),
                        [(CH_S0, OP_MOVE, True), (CH_S1, OP_MOVE, True)])
        s.assertEqual(b.moves, [(0, SERVO_IF), (1, SERVO_IF)])
        s.assertEqual((b.status(CH_S0), b.status(CH_S1)), (ST_DONE, ST_DONE))
        # Once: nothing more, also not in the descent and not after landing
        for t in range(3, 10):
            s.assertEqual(b.tick(t * S, h=50, servo_allowed=True), [])
        s.assertEqual(len(b.moves), 2)

    def test_the_gate_also_opens_after_landing(s):
        # poll_actions(): servo_allowed = allowed || landed. After landing the flight task is not
        # allowed anymore, but a servo may still move (ACT-03 servo clause), and the landing is its
        # trigger here.
        b = Board(with_free(FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_FREE, FN_OFF, trig=TRIG_LANDED))
        b.event(EV_START, t_us=0)
        b.event(EV_LANDED, t_us=6 * S, h=0, phase=PHASE_LANDED, confirmed=True)
        s.assertEqual(b.tick(6 * S, h=0, phase=PHASE_LANDED, confirmed=True, allowed=False, servo_allowed=True),
                        [(CH_S0, OP_MOVE, True)])
        s.assertEqual(b.moves, [(0, SERVO_LANDED)])
        s.assertEqual(b.status(CH_S0), ST_DONE)
        s.assertEqual(b.tick(7 * S, h=0, phase=PHASE_LANDED, allowed=False, servo_allowed=True), [])

    def test_a_restart_in_flight_refuses_a_servo_move(s):
        # ACT-06: after a restart in flight a moved servo does not return. The servo layer refuses the
        # move in flight, and the refusal is final for the action: the channel is spent.
        b = s.board()
        b.new_session(arm=False)
        b.event(EV_START, t_us=0)
        s.assertEqual(b.tick(1 * S, h=20, servo_allowed=True),
                        [(CH_S0, OP_MOVE, False), (CH_S1, OP_MOVE, False)])
        s.assertEqual(b.moves, [])
        s.assertEqual((b.status(CH_S0), b.status(CH_S1)), (ST_CANCELLED, ST_CANCELLED))
        # Final: nothing more, also not after landing (the actions are spent)
        for t in range(2, 8):
            s.assertEqual(b.tick(t * S, h=20, servo_allowed=True), [])
        s.assertEqual(b.moves, [])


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
                if FN_DROGUE in fns[:4]:
                    b.event(EV_DROGUE_FIRED, t_us=3 * S, h=150, phase=PHASE_DESCENT)  # the drogue pulse started
                for t in (3 * S, 3 * S + 10_000, 4 * S, 4 * S + 999_000, 4 * S + 1_000_000, 4 * S + 1_010_000, 5 * S):
                    b.tick(t, h=150 - (t - 3 * S) // S, phase=PHASE_DESCENT)
                b.event(EV_LANDED, t_us=6 * S, h=0, phase=PHASE_LANDED)
                b.disarm()
                b.tick(6 * S, h=0, phase=PHASE_LANDED, allowed=False)
                # B25: every pyro channel with a function is armed and fires once, parachute or not. A back-up
                # fires one second after the drogue pulse (ACT-10), so only when there is a drogue to fire. A
                # servo free action is not a pyro.
                drogue = FN_DROGUE in fns[:4]
                extras = [i for i in range(4) if fns[i] in (FN_FREE, FN_BACKUP)]
                want = sorted(i for i in extras if fns[i] == FN_FREE or drogue)
                s.assertEqual(fired_channels(b), want, fns)
                for ch in extras:
                    s.assertEqual(sum(1 for _, c in b.fires if c == ch), 1 if ch in want else 0, (fns, ch))
                    s.assertEqual(b.status(ch), ST_DONE if ch in want else ST_IDLE, (fns, ch))
                    if fns[ch] == FN_BACKUP and drogue:
                        s.assertEqual([t for t, c in b.fires if c == ch], [4 * S + 999_000], (fns, ch))  # asked at 4 s
                for ch in range(4):  # a parachute is no act fire: the drogue and the main never come from here
                    if fns[ch] in (FN_DROGUE, FN_MAIN):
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
        s.assertEqual(L.act_run_step(None, None, None, True, False, None, 0), 0)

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
