"""The per-channel decisions of FSD 13.1 (V5 part 2) on the PC.

Runs the same C code the device runs (components/bean_act/act_logic.c), so the
acceptance rows are checked on the exact logic:

  ACT-01  every channel gets a function; every valid combination works in a simulation
  ACT-02  a free action starts on one of six events, delay 0..60 s, minimum altitude
  ACT-03  a free action only in a confirmed flight and at most once; a servo may move again after landing
  ACT-04  recovery always wins over a free action
  ACT-10  a back-up always fires, one second after the parachute it backs up
  ACT-09  there is no "motor" function (V8); out-of-range values are rejected

Run with: python3 -m unittest test_act
"""

import itertools
import unittest
from actlib import *


def cfg6(*fns):
    """Six channel configs (P0..P3, S0/S1) from one function number each."""
    assert len(fns) == 6
    return [mkcfg(fn=fn) for fn in fns]


def sim_flight(c):
    """Drive one standard confirmed flight (ascent, burnout, apogee, descent,
    landing) and return the actions the act layer listed, in order."""
    actions = []

    def step(**kw):
        acts = c.step(**kw)
        actions.extend((a.ch, a.is_backup) for a in acts)
        return acts

    c.event(EV_START, t_us=0, phase=PHASE_GROUND)
    step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
    step(t_us=2_000_000, h=50, phase=PHASE_ASCENT, confirmed=True)
    c.event(EV_BURNOUT, t_us=2_000_000, h=50, phase=PHASE_ASCENT, confirmed=True)
    step(t_us=3_000_000, h=100, phase=PHASE_ASCENT, confirmed=True)
    c.event(EV_APOGEE, t_us=4_000_000, h=150, phase=PHASE_ASCENT, confirmed=True)
    step(t_us=5_000_000, h=120, phase=PHASE_DESCENT, confirmed=True)
    step(t_us=6_000_000, h=30, phase=PHASE_DESCENT, confirmed=True)
    step(t_us=7_000_000, h=5, phase=PHASE_DESCENT, confirmed=True)
    c.event(EV_LANDED, t_us=8_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True)
    step(t_us=9_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True)
    return actions


class Act01Functions(unittest.TestCase):
    """ACT-01: every channel gets a function (off, drogue, main, backup, free);
    ACT-09: no "motor" function. The recovery functions live only on P0..P3."""

    def test_all_valid_combinations_are_accepted(self):
        L = build()
        n = 0
        for p0, p1, p2, p3 in itertools.product(range(5), repeat=4):
            for s0, s1 in itertools.product((FN_OFF, FN_FREE), repeat=2):
                fns = (p0, p1, p2, p3, s0, s1)
                self.assertTrue(L.act_cfgs_ok(macts(cfg6(*fns))), fns)
                n += 1
        self.assertEqual(n, 5**4 * 2**2)

    def test_recovery_functions_need_a_pyro_charge(self):
        L = build()
        # A parachute needs a pyro charge: drogue/main/backup are rejected on a servo.
        for ch in (CH_S0, CH_S1):
            for fn in (FN_DROGUE, FN_MAIN, FN_BACKUP):
                fns = [FN_OFF] * 6
                fns[ch] = fn
                self.assertFalse(L.act_channel_ok(ch, mkcfg(fn=fn)))
        # And accepted on a pyro channel.
        for ch in range(4):
            for fn in (FN_DROGUE, FN_MAIN, FN_BACKUP):
                self.assertTrue(L.act_channel_ok(ch, mkcfg(fn=fn)))

    def test_every_valid_combination_works_in_a_simulation(self):
        # ACT-01 acceptance: "Elke combinatie werkt in een simulatie" (5^4 x 2^2).
        n = 0
        for p0, p1, p2, p3 in itertools.product(range(5), repeat=4):
            for s0, s1 in itertools.product((FN_OFF, FN_FREE), repeat=2):
                fns = (p0, p1, p2, p3, s0, s1)
                c = ActCtl(cfg6(*fns))
                actions = sim_flight(c)
                # Only free actions and a backup rescue may fire; the drogue and
                # main are configuration facts (read with act_find), not act fires.
                for ch, is_backup in actions:
                    fn = fns[ch]
                    self.assertTrue((not is_backup and fn == FN_FREE) or (is_backup and fn == FN_BACKUP), (fns, ch, is_backup))
                n += 1
        self.assertEqual(n, 5**4 * 2**2)

    def test_out_of_range_function_is_rejected(self):
        # ACT-09: there is no "motor" function (V8); the value is rejected, not guessed.
        L = build()
        self.assertFalse(L.act_cfg_ok(mkcfg(fn=5)))
        self.assertFalse(L.act_cfg_ok(mkcfg(fn=-1)))
        self.assertTrue(L.act_cfg_ok(mkcfg(fn=FN_FREE)))


class Act02FreeAction(unittest.TestCase):
    """ACT-02: a free action starts on one of six events, with a 0..60 s delay and
    a minimum altitude."""

    def _free(self, ch, trig, delay_ms=0, min_alt=0.0):
        cfgs = [mkcfg() for _ in range(6)]
        cfgs[ch] = mkcfg(fn=FN_FREE, trig=trig, delay_ms=delay_ms, min_alt_m=min_alt)
        return ActCtl(cfgs), ch

    def test_start_trigger_fires(self):
        c, ch = self._free(CH_P0, TRIG_START)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        acts = c.step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_burnout_trigger_fires(self):
        c, ch = self._free(CH_P1, TRIG_BURNOUT)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        self.assertEqual(c.step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=True), [])
        c.event(EV_BURNOUT, t_us=2_000_000, h=50, phase=PHASE_ASCENT, confirmed=True)
        acts = c.step(t_us=2_500_000, h=60, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_apogee_trigger_fires(self):
        c, ch = self._free(CH_P2, TRIG_APOGEE)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.event(EV_BURNOUT, t_us=2_000_000, h=50, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual(c.step(t_us=3_000_000, h=100, phase=PHASE_ASCENT, confirmed=True), [])
        c.event(EV_APOGEE, t_us=4_000_000, h=150, phase=PHASE_ASCENT, confirmed=True)
        acts = c.step(t_us=4_500_000, h=140, phase=PHASE_DESCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_altitude_up_trigger_fires_at_the_crossing(self):
        c, ch = self._free(CH_P3, TRIG_ALT_UP, min_alt=50.0)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        self.assertEqual(c.step(t_us=1_000_000, h=40, phase=PHASE_ASCENT, confirmed=True), [])
        acts = c.step(t_us=2_000_000, h=55, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_altitude_down_trigger_fires_at_the_crossing(self):
        c, ch = self._free(CH_P0, TRIG_ALT_DOWN, min_alt=30.0)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.event(EV_APOGEE, t_us=4_000_000, h=150, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual(c.step(t_us=5_000_000, h=120, phase=PHASE_DESCENT, confirmed=True), [])
        acts = c.step(t_us=6_000_000, h=25, phase=PHASE_DESCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_landing_trigger_fires_at_landing(self):
        c, ch = self._free(CH_P1, TRIG_LANDED)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.event(EV_LANDED, t_us=8_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True)
        acts = c.step(t_us=9_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_delay_zero_fires_at_once(self):
        c, ch = self._free(CH_P0, TRIG_START, delay_ms=0)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        acts = c.step(t_us=0, h=5, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_delay_60s_waits_the_full_delay(self):
        c, ch = self._free(CH_P1, TRIG_START, delay_ms=DELAY_MAX)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        # 59 s in: still running the delay.
        self.assertEqual(c.step(t_us=59_000_000, h=5, phase=PHASE_ASCENT, confirmed=True), [])
        # At 60 s: due.
        acts = c.step(t_us=60_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_min_altitude_is_a_floor(self):
        c, ch = self._free(CH_P2, TRIG_START, min_alt=100.0)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        # Below the floor: waits, still latched.
        self.assertEqual(c.step(t_us=1_000_000, h=40, phase=PHASE_ASCENT, confirmed=True), [])
        # At the floor: due.
        acts = c.step(t_us=2_000_000, h=100, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(ch, False)])

    def test_delay_bounds(self):
        L = build()
        self.assertTrue(L.act_delay_in_range(0))
        self.assertTrue(L.act_delay_in_range(DELAY_MAX))
        self.assertFalse(L.act_delay_in_range(DELAY_MAX + 1))

    def test_min_altitude_bounds(self):
        L = build()
        self.assertTrue(L.act_min_alt_in_range(MIN_ALT_MIN))
        self.assertTrue(L.act_min_alt_in_range(MIN_ALT_MAX))
        self.assertFalse(L.act_min_alt_in_range(MIN_ALT_MAX + 0.1))


class Act03ConfirmedOnce(unittest.TestCase):
    """ACT-03: a free action only in a confirmed flight and at most once; a servo
    may move again after landing."""

    def test_no_action_without_confirmation(self):
        c = ActCtl([mkcfg(fn=FN_FREE, trig=TRIG_START) if i == CH_P0 else mkcfg() for i in range(6)])
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        # Unconfirmed step: nothing fires.
        self.assertEqual(c.step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=False), [])

    def test_no_action_on_a_false_start(self):
        c = ActCtl([mkcfg(fn=FN_FREE, trig=TRIG_START) if i == CH_P0 else mkcfg() for i in range(6)])
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        # A false launch voids the flight and clears the latch.
        c.event(EV_FALSE_LAUNCH, t_us=5_000_000, h=2, phase=PHASE_GROUND)
        self.assertEqual(c.status(CH_P0), ST_IDLE)
        self.assertEqual(c.step(t_us=6_000_000, h=5, phase=PHASE_ASCENT, confirmed=True), [])

    def test_fires_at_most_once(self):
        c = ActCtl([mkcfg(fn=FN_FREE, trig=TRIG_START) if i == CH_P0 else mkcfg() for i in range(6)])
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        acts = c.step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(CH_P0, False)])
        c.settled(CH_P0, True)  # fired once
        # A repeat start event must not re-trigger a channel that already fired.
        c.event(EV_START, t_us=2_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
        self.assertEqual(c.step(t_us=2_500_000, h=5, phase=PHASE_ASCENT, confirmed=True), [])
        self.assertEqual(c.status(CH_P0), ST_DONE)

    def test_a_servo_may_move_again_after_landing(self):
        # A servo free action latched in flight may still be carried out after landing.
        c = ActCtl([mkcfg(fn=FN_FREE, trig=TRIG_START) if i == CH_S0 else mkcfg() for i in range(6)])
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.step(t_us=1_000_000, h=50, phase=PHASE_ASCENT, confirmed=True)  # latched, due
        c.settled(CH_S0, False)  # the first try did not take; it stays due
        # After landing it may move again (ACT-03 servo clause).
        c.event(EV_LANDED, t_us=8_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True)
        acts = c.step(t_us=9_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True)
        self.assertEqual([(a.ch, a.is_backup) for a in acts], [(CH_S0, False)])

    def test_a_pyro_never_fires_on_the_ground(self):
        # SAF-03: a pending pyro free action is consumed without firing at landing.
        c = ActCtl([mkcfg(fn=FN_FREE, trig=TRIG_START, delay_ms=60_000) if i == CH_P0 else mkcfg() for i in range(6)])
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.step(t_us=1_000_000, h=50, phase=PHASE_ASCENT, confirmed=True)
        # It is still running its delay when the flight ends.
        c.event(EV_LANDED, t_us=8_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True)
        self.assertEqual(c.status(CH_P0), ST_CANCELLED)
        self.assertEqual(c.step(t_us=9_000_000, h=0.5, phase=PHASE_LANDED, confirmed=True), [])


class Act04RecoveryWins(unittest.TestCase):
    """ACT-04: recovery always wins over a free action; the back-up is the recovery itself and is
    listed first."""

    def test_free_action_waits_while_recovery_is_active(s):
        # P0 = a back-up parachute, P1 = a free action that is also due.
        c = ActCtl(cfg6(FN_BACKUP, FN_FREE, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.event(EV_DROGUE_FIRED, t_us=2_000_000, h=80, phase=PHASE_DESCENT, confirmed=True)
        c.step(t_us=3_000_000, h=75, phase=PHASE_ASCENT, confirmed=True)  # the free action is due now
        # While the recovery fire is due, the free action waits but stays due.
        acts = c.step(t_us=3_500_000, h=70, phase=PHASE_DESCENT, confirmed=True, recovery_active=True)
        s.assertEqual([(a.ch, a.is_backup) for a in acts], [(CH_P0, True)])
        s.assertEqual(c.status(CH_P1), ST_DUE)
        # The recovery settles: the free action is listed again.
        c.settled(CH_P0, True)
        acts = c.step(t_us=4_000_000, h=60, phase=PHASE_DESCENT, confirmed=True, recovery_active=False)
        s.assertEqual([(a.ch, a.is_backup) for a in acts], [(CH_P1, False)])


class Act10BackupAlways(unittest.TestCase):
    """ACT-10 (B24, David 2026-12-24): a back-up always fires, also when its parachute fired and
    opened. It is due one second after that parachute fired, or should have fired and could not."""

    def test_due_one_second_after_its_parachute(s):
        c = ActCtl(cfg6(FN_DROGUE, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        s.assertFalse(c.backup_pending())
        c.event(EV_DROGUE_FIRED, t_us=5_000_000, h=80, phase=PHASE_DESCENT, confirmed=True)
        s.assertTrue(c.backup_pending())  # from the fire on, the free actions wait for it (ACT-04)
        s.assertEqual(c.step(t_us=5_999_000, h=79, phase=PHASE_DESCENT, confirmed=True), [])
        acts = c.step(t_us=6_000_000, h=78, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual([(a.ch, a.is_backup) for a in acts], [(CH_P1, True)])
        s.assertTrue(c.backup_pending())  # still, until it fired
        c.settled(CH_P1, True)
        s.assertFalse(c.backup_pending())

    def test_fires_once(s):
        c = ActCtl(cfg6(FN_DROGUE, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        c.event(EV_DROGUE_FIRED, t_us=5_000_000, phase=PHASE_DESCENT, confirmed=True)
        c.step(t_us=6_000_000, phase=PHASE_DESCENT, confirmed=True)
        c.settled(CH_P1, True)
        s.assertEqual(c.status(CH_P1), ST_DONE)
        # The parachute "fires" again (a restart replays it): the back-up is spent
        c.event(EV_DROGUE_FIRED, t_us=9_000_000, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(c.step(t_us=20_000_000, phase=PHASE_DESCENT, confirmed=True), [])
        s.assertEqual(c.status(CH_P1), ST_DONE)

    def test_back_up_of_the_main_follows_the_main(s):
        c = ActCtl(backups(cfg6(FN_DROGUE, FN_MAIN, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF), (CH_P2, BACKUP_MAIN)))
        c.event(EV_DROGUE_FIRED, t_us=5_000_000, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(c.step(t_us=30_000_000, phase=PHASE_DESCENT, confirmed=True), [])  # not the drogue
        s.assertFalse(c.backup_pending())
        c.event(EV_MAIN_FIRED, t_us=40_000_000, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(c.step(t_us=40_999_000, phase=PHASE_DESCENT, confirmed=True), [])
        acts = c.step(t_us=41_000_000, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual([(a.ch, a.is_backup) for a in acts], [(CH_P2, True)])

    def test_back_up_of_the_drogue_ignores_the_main(s):
        c = ActCtl(cfg6(FN_DROGUE, FN_MAIN, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))  # back-up of the drogue (default)
        c.event(EV_MAIN_FIRED, t_us=5_000_000, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(c.step(t_us=30_000_000, phase=PHASE_DESCENT, confirmed=True), [])

    def test_one_event_for_fired_and_for_a_dud(s):
        # The device cannot tell an open parachute from a dud, so both are the same event and the
        # back-up follows either way: that is the point of B24.
        for _ in range(2):
            c = ActCtl(cfg6(FN_DROGUE, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
            c.event(EV_DROGUE_FIRED, t_us=0, phase=PHASE_DESCENT, confirmed=True)
            s.assertEqual([(a.ch, a.is_backup) for a in c.step(t_us=BACKUP_DELAY_MS * 1000, phase=PHASE_DESCENT, confirmed=True)], [(CH_P1, True)])

    def test_two_back_ups_of_the_same_parachute_both_fire(s):
        c = ActCtl(cfg6(FN_DROGUE, FN_BACKUP, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        c.event(EV_DROGUE_FIRED, t_us=0, phase=PHASE_DESCENT, confirmed=True)
        acts = c.step(t_us=BACKUP_DELAY_MS * 1000, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(sorted((a.ch, a.is_backup) for a in acts), [(CH_P1, True), (CH_P2, True)])

    def test_nothing_before_its_parachute(s):
        c = ActCtl(cfg6(FN_DROGUE, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.event(EV_BURNOUT, t_us=1_000_000, phase=PHASE_ASCENT, confirmed=True)
        c.event(EV_APOGEE, t_us=2_000_000, phase=PHASE_ASCENT, confirmed=True)
        s.assertEqual(c.step(t_us=999_000_000, h=10, phase=PHASE_DESCENT, confirmed=True), [])
        s.assertEqual(c.status(CH_P1), ST_IDLE)

    def test_the_delay_setting_does_not_change_the_second(s):
        c = ActCtl([mkcfg(fn=FN_BACKUP, delay_ms=50_000) if i == CH_P1 else mkcfg(fn=FN_DROGUE if i == CH_P0 else FN_OFF) for i in range(6)])
        c.event(EV_DROGUE_FIRED, t_us=0, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(c.step(t_us=999_000, phase=PHASE_DESCENT, confirmed=True), [])
        s.assertEqual(len(c.step(t_us=1_000_000, phase=PHASE_DESCENT, confirmed=True)), 1)

    def test_backup_of_out_of_range_is_rejected(s):
        L = build()
        s.assertTrue(L.act_cfg_ok(mkcfg(fn=FN_BACKUP, backup_of=BACKUP_MAIN)))
        s.assertFalse(L.act_cfg_ok(mkcfg(fn=FN_BACKUP, backup_of=2)))
        s.assertFalse(L.act_cfg_ok(mkcfg(backup_of=-1)))

    def test_landing_inside_the_backup_second_cancels_it(s):
        # B26: no pyro after landing. A back-up latched inside its ACT-10 second is consumed
        # without firing; the free actions (servo landing moves) are no longer held back.
        c = ActCtl(cfg6(FN_DROGUE, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        c.event(EV_DROGUE_FIRED, t_us=5_000_000, phase=PHASE_DESCENT, confirmed=True)
        s.assertTrue(c.backup_pending())
        c.event(EV_LANDED, t_us=5_500_000, phase=PHASE_LANDED, confirmed=True)
        s.assertFalse(c.backup_pending())
        s.assertEqual(c.status(CH_P1), ST_CANCELLED)
        s.assertEqual(c.step(t_us=6_000_000, phase=PHASE_LANDED, confirmed=True), [])
        s.assertEqual(c.status(CH_P1), ST_CANCELLED)

    def test_landing_after_the_backup_became_due_cancels_it(s):
        # The same for a back-up whose second already ran and was listed: landing consumes it
        c = ActCtl(cfg6(FN_DROGUE, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        c.event(EV_DROGUE_FIRED, t_us=0, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual([(a.ch, a.is_backup) for a in c.step(t_us=BACKUP_DELAY_MS * 1000, phase=PHASE_DESCENT, confirmed=True)], [(CH_P1, True)])
        c.event(EV_LANDED, t_us=BACKUP_DELAY_MS * 1000 + 200_000, phase=PHASE_LANDED, confirmed=True)
        s.assertFalse(c.backup_pending())
        s.assertEqual(c.status(CH_P1), ST_CANCELLED)
        s.assertEqual(c.step(t_us=5_000_000, phase=PHASE_LANDED, confirmed=True), [])
        s.assertEqual(c.status(CH_P1), ST_CANCELLED)


class ActFindAndStatus(unittest.TestCase):
    """The glue reads the drogue/main/backup channel with act_find instead of
    separate config fields."""

    def test_find_returns_the_first_channel_with_the_function(self):
        cfgs = [mkcfg() for _ in range(6)]
        cfgs[CH_P1] = mkcfg(fn=FN_DROGUE)
        cfgs[CH_P3] = mkcfg(fn=FN_MAIN)
        c = ActCtl(cfgs)
        self.assertEqual(c.find(FN_DROGUE), CH_P1)
        self.assertEqual(c.find(FN_MAIN), CH_P3)
        self.assertEqual(c.find(FN_BACKUP), -1)
        self.assertEqual(c.find(FN_FREE), -1)

    def test_is_pyro(self):
        L = build()
        for ch in range(4):
            self.assertTrue(L.act_is_pyro(ch))
        for ch in (CH_S0, CH_S1):
            self.assertFalse(L.act_is_pyro(ch))


class Act01Deploy(unittest.TestCase):
    """ACT-01 (V5 part 4): the six channel configs name the drogue (apogee slot),
    the main (which follows the drogue, FL-08) and the backup; the glue maps this
    onto the drogue/main slots instead of the old flight.recovery fields."""

    def test_all_off_is_a_logger(self):
        d = deploy(cfg6(FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        self.assertFalse(d.has_pyros)
        self.assertFalse(d.dual)
        self.assertEqual((d.drogue_ch, d.main_ch, d.backup_ch), (-1, -1, -1))

    def test_drogue_alone_is_a_single_deploy(self):
        d = deploy(cfg6(FN_OFF, FN_DROGUE, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        self.assertTrue(d.has_pyros)
        self.assertFalse(d.dual)
        self.assertEqual((d.drogue_ch, d.main_ch), (CH_P1, -1))

    def test_drogue_and_main_is_dual(self):
        d = deploy(cfg6(FN_DROGUE, FN_MAIN, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        self.assertTrue(d.has_pyros)
        self.assertTrue(d.dual)
        self.assertEqual((d.drogue_ch, d.main_ch), (CH_P0, CH_P1))

    def test_channels_are_not_positional(self):
        # Drogue on P3, main on P1: the glue must find them by function, not slot.
        d = deploy(cfg6(FN_OFF, FN_MAIN, FN_OFF, FN_DROGUE, FN_OFF, FN_OFF))
        self.assertTrue(d.dual)
        self.assertEqual((d.drogue_ch, d.main_ch), (CH_P3, CH_P1))

    def test_main_without_a_drogue_is_not_a_deploy(self):
        # The main follows the drogue (FL-08): alone it is not a pyro flight.
        d = deploy(cfg6(FN_MAIN, FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        self.assertFalse(d.has_pyros)
        self.assertFalse(d.dual)
        self.assertEqual(d.drogue_ch, -1)

    def test_backup_channel_is_found(self):
        d = deploy(cfg6(FN_DROGUE, FN_MAIN, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        self.assertTrue(d.dual)
        self.assertEqual(d.backup_ch, CH_P2)

    def test_first_channel_wins(self):
        # Two channels cannot both be the drogue in a valid config, but the first
        # is picked anyway rather than a guess.
        d = deploy(cfg6(FN_DROGUE, FN_DROGUE, FN_OFF, FN_OFF, FN_OFF, FN_OFF))
        self.assertEqual(d.drogue_ch, CH_P0)

    def test_free_actions_are_not_pyros(self):
        d = deploy(cfg6(FN_FREE, FN_FREE, FN_OFF, FN_OFF, FN_FREE, FN_FREE))
        self.assertFalse(d.has_pyros)
        self.assertEqual((d.drogue_ch, d.main_ch, d.backup_ch), (-1, -1, -1))

    def test_a_recovery_function_on_a_servo_is_ignored(self):
        # A parachute needs a pyro charge (ACT-01): a recovery function that some
        # how landed on a servo channel must not arm a pyro slot.
        cfgs = [mkcfg() for _ in range(6)]
        cfgs[CH_S0] = mkcfg(fn=FN_DROGUE)
        cfgs[CH_S1] = mkcfg(fn=FN_MAIN)
        d = deploy(cfgs)
        self.assertFalse(d.has_pyros)
        self.assertEqual((d.drogue_ch, d.main_ch), (-1, -1))

    def test_null_is_a_logger(self):
        L = build()
        d = L.act_deploy(None)
        self.assertFalse(d.has_pyros)
        self.assertEqual((d.drogue_ch, d.main_ch, d.backup_ch), (-1, -1, -1))


class ActUsedPyros(unittest.TestCase):
    """V5 part 5: which pyro channels a flight may fire. Every P0..P3 with a function. B25 (David,
    2026-12-24): a free action alone is a pyro flight too, so nothing needs a drogue to be armed."""

    def test_every_function_is_armed_whatever_the_parachutes(s):
        s.assertEqual(used_pyros(cfg6(FN_DROGUE, FN_MAIN, FN_BACKUP, FN_FREE, FN_OFF, FN_OFF)), [True] * 4)
        s.assertEqual(used_pyros(cfg6(FN_FREE, FN_FREE, FN_FREE, FN_FREE, FN_OFF, FN_OFF)), [True] * 4)  # no parachute at all
        s.assertEqual(used_pyros(cfg6(FN_BACKUP, FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_OFF)), [True, False, False, False])
        s.assertEqual(used_pyros(cfg6(FN_MAIN, FN_OFF, FN_FREE, FN_OFF, FN_OFF, FN_OFF)), [True, False, True, False])

    def test_off_and_servos_are_not_armed(s):
        s.assertEqual(used_pyros(cfg6(FN_OFF, FN_OFF, FN_OFF, FN_OFF, FN_FREE, FN_FREE)), [False] * 4)
        s.assertEqual(used_pyros(cfg6(FN_DROGUE, FN_OFF, FN_FREE, FN_OFF, FN_FREE, FN_FREE)), [True, False, True, False])
        s.assertEqual(used_pyros(cfg6(FN_OFF, FN_DROGUE, FN_OFF, FN_OFF, FN_OFF, FN_OFF)), [False, True, False, False])

    def test_null_is_nothing(s):
        s.assertEqual(used_pyros(None), [False] * 4)


class ActAbandon(unittest.TestCase):
    """V5 part 5: the glue cannot carry out a due action (the executor refused it for good)."""

    def test_a_free_action_is_consumed_without_firing(s):
        cfgs = [mkcfg() for _ in range(6)]
        cfgs[CH_P0] = mkcfg(fn=FN_FREE, trig=TRIG_START)
        c = ActCtl(cfgs)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)  # due
        c.abandon(CH_P0)
        s.assertEqual(c.status(CH_P0), ST_CANCELLED)
        s.assertEqual(c.step(t_us=2_000_000, h=10, phase=PHASE_ASCENT, confirmed=True), [])

    def test_a_new_session_fires_again(s):
        cfgs = [mkcfg() for _ in range(6)]
        cfgs[CH_P0] = mkcfg(fn=FN_FREE, trig=TRIG_START)
        c = ActCtl(cfgs)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
        c.abandon(CH_P0)
        c.event(EV_DISARM, t_us=2_000_000)
        c.event(EV_START, t_us=3_000_000, phase=PHASE_GROUND)
        acts = c.step(t_us=3_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
        s.assertEqual([(a.ch, a.is_backup) for a in acts], [(CH_P0, False)])

    def test_an_abandoned_back_up_is_not_asked_again(s):
        # The executor refused it for good (for example: the pyros were disarmed). The same parachute
        # event does not bring it back: one charge, one attempt.
        c = ActCtl(cfg6(FN_DROGUE, FN_OFF, FN_BACKUP, FN_OFF, FN_OFF, FN_OFF))
        c.event(EV_DROGUE_FIRED, t_us=2_000_000, h=80, phase=PHASE_DESCENT, confirmed=True)
        c.step(t_us=3_000_000, h=75, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(c.status(CH_P2), ST_DUE)
        c.abandon(CH_P2)
        s.assertEqual(c.status(CH_P2), ST_CANCELLED)
        c.event(EV_DROGUE_FIRED, t_us=4_000_000, h=70, phase=PHASE_DESCENT, confirmed=True)
        s.assertEqual(c.step(t_us=9_000_000, h=60, phase=PHASE_DESCENT, confirmed=True), [])
        s.assertFalse(c.backup_pending())

    def test_abandon_changes_nothing_that_is_not_due(s):
        cfgs = [mkcfg() for _ in range(6)]
        cfgs[CH_P0] = mkcfg(fn=FN_FREE, trig=TRIG_START)
        c = ActCtl(cfgs)
        c.abandon(CH_P0)  # idle
        s.assertEqual(c.status(CH_P0), ST_IDLE)
        c.event(EV_START, t_us=0, phase=PHASE_GROUND)
        c.step(t_us=1_000_000, h=5, phase=PHASE_ASCENT, confirmed=True)
        c.settled(CH_P0, True)  # fired
        c.abandon(CH_P0)
        s.assertEqual(c.status(CH_P0), ST_DONE)  # a fired action stays spent


if __name__ == "__main__":
    unittest.main()
