#!/usr/bin/env python3
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car.avante_md.avantecan import CLU1_SW_CANCEL, CLU1_SW_SET
from opendbc.car.avante_md.cruise import ButtonRequest, CruiseState, CruiseStateMachine
from opendbc.car.avante_md.follow.command import FollowCommand
from opendbc.car.avante_md.follow.estimator import SetSpeedEstimator
from opendbc.car.avante_md.follow.policy import FollowController, FollowPlan, cluster_from_wheel, wheel_from_cluster
from opendbc.car.avante_md.follow.response import TapResponse
from opendbc.car.avante_md.follow.signals import FollowSignalDecoder, FollowSignals
from opendbc.car.avante_md.values import AVANTE_MD_DBC, CruiseParams, FollowParams, SetSpeedParams, TapResponseParams
from opendbc.car.common.conversions import Conversions as CV

FRAME = 10_000_000
SECOND = 1_000_000_000
STEP = FollowParams.TAP_STEP_KPH
WINDOW = SetSpeedParams.WINDOW_NANOS + 5 * FRAME


def some(x: float | None) -> float:
  assert x is not None
  return x


def normal_signals(**kwargs) -> FollowSignals:
  sig = FollowSignals(valid=True, rpm=1400., gear=6, target_gear=6, pedal_pct=20., long_accel=FollowParams.LONG_ACCEL_BIAS)
  for k, v in kwargs.items():
    setattr(sig, k, v)
  return sig


class TestSetSpeedEstimator(unittest.TestCase):
  def setUp(self):
    self.est = SetSpeedEstimator()
    self.now = 0

  def _hold(self, nanos, v_cluster, steady=True, wheel_jitter=0.):
    end = self.now + nanos
    i = 0
    while self.now < end:
      self.now += FRAME
      wheel = wheel_from_cluster(v_cluster) + (wheel_jitter if i % 2 else 0.)
      self.est.update(self.now, v_cluster, wheel, steady)
      i += 1

  def test_capture_is_the_set_speed(self):
    self.est.capture(self.now, 82.5)
    self.assertTrue(self.est.resolved)
    self.assertEqual(82.5, self.est.v_set)

  def test_heard_tap_is_confirmed_by_the_settled_speed(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self.assertTrue(self.est.pending)
    self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.WINDOW_NANOS + FRAME, 80. + STEP)
    self.assertTrue(self.est.resolved)
    self.assertAlmostEqual(80. + STEP, self.est.v_set)

  def test_unheard_tap_is_recognised(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, -1)
    self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.WINDOW_NANOS + FRAME, 80.)
    self.assertTrue(self.est.resolved)
    self.assertAlmostEqual(80., self.est.v_set)

  def test_no_decision_before_the_speed_settles(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS, 80. + STEP)
    self.assertTrue(self.est.pending)

  def test_unsteady_speed_never_decides(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self._hold(20 * SECOND, 80. + STEP, wheel_jitter=2 * SetSpeedParams.STEADY_WHEEL_RANGE_KPH)
    self.assertTrue(self.est.pending)

  def test_timeout_keeps_the_likeliest_step_and_asks_for_resync(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self._hold(SetSpeedParams.VERIFY_TIMEOUT_NANOS + FRAME, 80. + STEP, steady=False)
    self.assertEqual(1, self.est.last_commit_steps)
    self.assertFalse(self.est.pending)
    self.assertTrue(self.est.needs_resync)
    self.assertAlmostEqual(80. + STEP, self.est.v_set)

  def test_speed_far_from_every_step_asks_for_resync(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.MISMATCH_LIMIT * WINDOW, 80. - 0.8 * STEP)
    self.assertFalse(self.est.pending)
    self.assertTrue(self.est.needs_resync)
    self.assertAlmostEqual(80. - 0.8 * STEP, self.est.v_set)

  def test_speed_between_two_steps_is_not_evidence(self):
    for fraction in (0.4, 0.5, 0.6):
      with self.subTest(fraction=fraction):
        self.setUp()
        self.est.capture(self.now, 80.)
        self.est.tap(self.now, 1)
        self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + (SetSpeedParams.MISMATCH_LIMIT - 1) * WINDOW, 80. + fraction * STEP)
        self.assertTrue(self.est.pending)
        self._hold(WINDOW, 80. + fraction * STEP)
        self.assertTrue(self.est.needs_resync)

  def test_unsettled_tap_times_out_into_a_resync(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self._hold(SetSpeedParams.VERIFY_TIMEOUT_NANOS - FRAME, 80. + STEP, steady=False)
    self.assertTrue(self.est.pending)
    self._hold(2 * FRAME, 80. + STEP, steady=False)
    self.assertTrue(self.est.needs_resync)

  def test_a_second_tap_keeps_the_first_undecided(self):
    for heard, expected in (((True, False), 80. + STEP), ((False, True), 80. - STEP), ((True, True), 80.)):
      with self.subTest(heard=heard):
        self.setUp()
        self.est.capture(self.now, 80.)
        self.est.tap(self.now, 1)
        self._hold(SECOND, 80.)
        self.est.tap(self.now, -1)
        self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + 3 * SetSpeedParams.WINDOW_NANOS, expected)
        self.assertTrue(self.est.resolved)
        self.assertAlmostEqual(expected, self.est.v_set, delta=0.3)

  def test_resync_request_clears_once_the_speed_agrees_again(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self._hold(SetSpeedParams.VERIFY_TIMEOUT_NANOS + FRAME, 80. + STEP, steady=False)
    self.assertTrue(self.est.needs_resync)
    self._hold(SetSpeedParams.MISMATCH_LIMIT * WINDOW, 80. + STEP)
    self.assertFalse(self.est.needs_resync)

  def test_small_drift_is_tracked(self):
    self.est.capture(self.now, 80.)
    self._hold(SetSpeedParams.SETTLE_AFTER_CAPTURE_NANOS + 4 * SetSpeedParams.WINDOW_NANOS, 80.5)
    self.assertTrue(self.est.resolved)
    self.assertGreater(self.est.v_set, 80.2)

  def test_repeated_mismatch_asks_for_resync(self):
    self.est.capture(self.now, 80.)
    self._hold(SetSpeedParams.SETTLE_AFTER_CAPTURE_NANOS + (SetSpeedParams.MISMATCH_LIMIT - 1) * WINDOW, 82.)
    self.assertFalse(self.est.needs_resync)
    self.assertEqual(80., self.est.v_set)
    self._hold(WINDOW, 82.)
    self.assertTrue(self.est.needs_resync)
    self.assertEqual(82., self.est.v_set)

  def test_tap_without_capture_is_ignored(self):
    self.est.tap(self.now, 1)
    self.assertFalse(self.est.pending)
    self.assertFalse(self.est.valid)

  def test_answered_tap_is_confirmed_at_once(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, -1)
    self.est.answer(True)
    self.assertTrue(self.est.resolved)
    self.assertAlmostEqual(80. - STEP, self.est.v_set)

  def test_silence_leaves_the_tap_to_the_speed(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self.est.answer(False)
    self.assertTrue(self.est.pending)
    self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.WINDOW_NANOS + FRAME, 80.)
    self.assertTrue(self.est.resolved)
    self.assertEqual(0, self.est.last_commit_steps)
    self.assertAlmostEqual(80., self.est.v_set)

  def test_answer_counts_only_for_the_latest_tap(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self.est.answer(False)
    self._hold(SECOND, 80.)
    self.est.tap(self.now, 1)
    self.est.answer(True)
    self.assertTrue(self.est.pending)
    self.assertAlmostEqual(80. + STEP, self.est.v_set_likely)
    self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.WINDOW_NANOS + FRAME, 80. + STEP)
    self.assertTrue(self.est.resolved)
    self.assertAlmostEqual(80. + STEP, self.est.v_set)

  def test_answer_after_the_speed_decided_is_ignored(self):
    self.est.capture(self.now, 80.)
    self.est.tap(self.now, 1)
    self._hold(SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.WINDOW_NANOS + FRAME, 80.)
    self.assertTrue(self.est.resolved)
    self.est.answer(True)
    self.assertAlmostEqual(80., self.est.v_set)


class TestTapResponse(unittest.TestCase):
  def setUp(self):
    self.resp = TapResponse()
    self.now = 0
    self.verdicts: list[bool] = []

  def _feed(self, nanos, pedal, lamp_set=True, **kwargs):
    end = self.now + nanos
    while self.now < end:
      self.now += FRAME
      verdict = self.resp.update(self.now, normal_signals(pedal_pct=pedal, **kwargs), lamp_set)
      if verdict is not None:
        self.verdicts.append(verdict)

  def _tap(self, direction, before, after, **kwargs):
    self._feed(2 * SECOND, before)
    self.resp.start(self.now, direction)
    self.assertTrue(self.resp.busy)
    self._feed(TapResponseParams.WINDOW_NANOS + FRAME, after, **kwargs)
    self.assertFalse(self.resp.busy)
    return self.verdicts

  def test_demand_following_the_tap_is_an_answer(self):
    self.assertEqual([True], self._tap(-1, 30., 30. - TapResponseParams.ANSWER_PCT - 1.))

  def test_unmoved_demand_is_silence(self):
    self.assertEqual([False], self._tap(1, 25., 25.5))
    self.setUp()
    self.assertEqual([False], self._tap(-1, 25., 24.5))

  def test_demand_near_closed_throttle_answers_but_is_never_silence(self):
    low = TapResponseParams.SILENT_FLOOR_PCT - 1.
    self.assertEqual([], self._tap(-1, low, low))
    self.setUp()
    self.assertEqual([True], self._tap(-1, low, low - TapResponseParams.ANSWER_PCT - 1.))

  def test_only_an_answer_counts_soon_after_the_previous_tap(self):
    self.assertEqual([False], self._tap(-1, 25., 25.))
    for _ in range(2):  # each about 3 s after the one before
      self.assertEqual([False], self._tap(-1, 25., 25.))
    self.assertEqual([False, True], self._tap(-1, 25., 25. - TapResponseParams.ANSWER_PCT - 1.))
    self._feed(TapResponseParams.QUIET_AFTER_TAP_NANOS, 25.)
    self.assertEqual([False, True, False], self._tap(-1, 25., 25.))

  def test_demand_moving_the_other_way_decides_nothing(self):
    self.assertEqual([], self._tap(1, 25., 25. - TapResponseParams.ANSWER_PCT - 1.))

  def test_no_room_to_move_decides_nothing(self):
    self.assertEqual([], self._tap(-1, TapResponseParams.DROP_FLOOR_PCT - 1., TapResponseParams.DROP_FLOOR_PCT - 1.))
    self.setUp()
    self.assertEqual([], self._tap(1, TapResponseParams.RISE_CEILING_PCT + 1., TapResponseParams.RISE_CEILING_PCT + 1.))

  def test_driver_input_in_the_window_decides_nothing(self):
    self.assertEqual([], self._tap(1, 25., 25., gas=True))
    self.setUp()
    self.assertEqual([], self._tap(1, 25., 25., brake=True))

  def test_restless_demand_before_the_tap_decides_nothing(self):
    for _ in range(20):
      self._feed(5 * FRAME, 20.)
      self._feed(5 * FRAME, 26.)
    self.resp.start(self.now, 1)
    self._feed(TapResponseParams.WINDOW_NANOS + FRAME, 23.)
    self.assertEqual([], self.verdicts)

  def _drift(self, start, per_frame, frames):
    for i in range(frames):
      self._feed(FRAME, start + per_frame * i)
    return start + per_frame * frames

  def test_answer_against_a_drifting_demand_counts(self):
    end = self._drift(35., -0.1, 150)
    self.resp.start(self.now, 1)
    self._feed(TapResponseParams.WINDOW_NANOS + FRAME, end + TapResponseParams.ANSWER_PCT + 2.)
    self.assertEqual([True], self.verdicts)

  def test_drift_toward_the_tap_is_no_answer(self):
    end = self._drift(35., -0.1, 150)
    self.resp.start(self.now, -1)
    self._feed(TapResponseParams.WINDOW_NANOS + FRAME, end - TapResponseParams.ANSWER_PCT - 2.)
    self.assertEqual([], self.verdicts)

  def test_drifting_demand_is_never_silence(self):
    end = self._drift(35., -0.1, 150)
    self.resp.start(self.now, 1)
    self._feed(TapResponseParams.WINDOW_NANOS + FRAME, end)
    self.assertEqual([], self.verdicts)


class TestFollowSignals(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(AVANTE_MD_DBC)
    self.decoder = FollowSignalDecoder()

  def _feed(self, nanos, brake_act=1, cyl_pres=1.0, acl=0, pedal=25., rpm=2100., gear=6, target_gear=6, long_accel=0.3):
    frames = [
      self.packer.make_can_msg("EMS_DCT1", 0, {"PV_AV_CAN": pedal}),
      self.packer.make_can_msg("EMS_DCT2", 0, {"BRAKE_ACT": brake_act}),
      self.packer.make_can_msg("ESP2", 0, {"CYL_PRES": cyl_pres, "LONG_ACCEL": long_accel}),
      self.packer.make_can_msg("EMS6", 0, {"CF_Ems_AclAct": acl}),
      self.packer.make_can_msg("EMS1", 0, {"N": rpm}),
      self.packer.make_can_msg("TCU3", 0, {"CF_Tcu_TarGr": target_gear}),
      self.packer.make_can_msg("TCU2", 0, {"CUR_GR": gear}),
    ]
    for addr, dat, _ in frames:
      self.decoder.update_frame(addr, dat, nanos)

  def test_decodes_the_dbc_signals(self):
    self._feed(0)
    sig = self.decoder.decode(0)
    self.assertTrue(sig.valid)
    self.assertFalse(sig.brake)
    self.assertFalse(sig.gas)
    self.assertAlmostEqual(25., sig.pedal_pct, delta=0.4)
    self.assertAlmostEqual(2100., sig.rpm)
    self.assertEqual(6, sig.gear)
    self.assertEqual(6, sig.target_gear)
    self.assertAlmostEqual(0.3, sig.long_accel, places=2)

  def test_brake_from_switch_or_pressure(self):
    for brake_act, cyl_pres, expected in ((2, 1.0, True), (0, 1.0, True), (1, 3.0, True), (1, 1.0, False)):
      with self.subTest(brake_act=brake_act, cyl_pres=cyl_pres):
        self.setUp()
        for _ in range(FollowParams.BRAKE_PRESSURE_FRAMES):
          self._feed(0, brake_act=brake_act, cyl_pres=cyl_pres)
        self.assertEqual(expected, self.decoder.decode(0).brake)

  def test_pressure_spike_is_not_a_brake(self):
    for _ in range(10):
      self._feed(0, cyl_pres=2.0)
    self.assertFalse(self.decoder.decode(0).brake)

  def test_gas(self):
    self._feed(0, acl=1)
    self.assertTrue(self.decoder.decode(0).gas)

  def test_stale_or_missing_is_invalid(self):
    self.assertFalse(self.decoder.decode(0).valid)
    self._feed(0)
    self.assertFalse(self.decoder.decode(FollowParams.SIGNAL_STALE_NANOS + FRAME).valid)

  def test_other_frames_are_ignored(self):
    self.decoder.update_frame(0x4F0, bytes(8), 0)
    self.assertFalse(self.decoder.decode(0).valid)


class FakeEcm:
  """Stock cruise as measured: MAIN is an edge toggle, SET engages at the current speed, a short SET tap lowers the
  set speed one step on release, CANCEL drops SET but keeps MAIN. The car holds the set speed while engaged; once
  cruise lets go of it the car coasts. The driver's pedal overrides both at `pedal` km/h per second."""
  LATENCY = 60_000_000
  HOLD = 500_000_000

  def __init__(self, v_kph=80., cancel_works=True, set_min_kph=40.):
    self.main = False
    self.engaged = False
    self.v_set = 0.
    self.v = v_kph
    self.cancel_works = cancel_works
    self.set_min_kph = set_min_kph
    self.hear_taps = True
    self.deaf = False
    self.coasting = False
    self.pedal: float | None = None
    self._main_since: int | None = None
    self._main_done = False
    self._button = 0
    self._since = 0
    self._acted = False

  def update(self, now, sw_main, sw_state):
    if self.deaf:
      sw_main, sw_state = 0, 0
    if sw_main:
      if self._main_since is None:
        self._main_since = now
      elif not self._main_done and now - self._main_since >= self.LATENCY:
        self.main = not self.main
        self._main_done = True
        if not self.main and self.engaged:
          self.engaged = False
          self.coasting = True
    else:
      self._main_since = None
      self._main_done = False

    if sw_state != self._button:
      held = now - self._since
      if (self._button == CLU1_SW_SET and self.engaged and self.hear_taps and not self._acted and
          self.LATENCY <= held < self.HOLD):
        self.v_set -= FollowParams.TAP_STEP_KPH
      self._button = sw_state
      self._since = now
      self._acted = False
    elif sw_state and not self._acted and now - self._since >= self.LATENCY and self.main:
      if sw_state == CLU1_SW_SET and not self.engaged and self.v >= self.set_min_kph:
        self.engaged = True
        self.coasting = False
        self.v_set = self.v
        self._acted = True
      elif sw_state == CLU1_SW_CANCEL and self.engaged and self.cancel_works:
        self.engaged = False
        self.coasting = True
        self._acted = True

    dv = 1.08 * FRAME / SECOND
    if self.pedal is not None:
      self.v += self.pedal * FRAME / SECOND
    elif self.engaged:
      self.v += max(-dv, min(dv, self.v_set - self.v))
    elif self.coasting:
      self.v -= 1.3 * FRAME / SECOND

  def drop(self):
    self.engaged = False
    self.coasting = True

  def demand(self, cruising_pct: float) -> float:
    """Throttle demand: steps with the set speed the moment a tap registers, closed while not engaged."""
    if self.pedal is not None:
      return cruising_pct + 10.
    if not self.engaged:
      return 0.
    return max(0., min(47., cruising_pct + 5. * (self.v_set - self.v)))


class Sim:
  def __init__(self, ecm=None, plan=None):
    self.ecm = ecm if ecm is not None else FakeEcm()
    self.cruise = CruiseStateMachine()
    self.follow = FollowController()
    self.plan = plan if plan is not None else FollowPlan(True, 80., 0., False)
    self.signals = normal_signals()
    self.pedal_base = self.signals.pedal_pct
    self.brake = False
    self.precond = True
    self.urgent = False
    self.lamps_valid = True
    self.now = 0
    self.requests: list[ButtonRequest] = []
    # buttons the host pressed while the prerequisites were lost, before panda
    self.pressed_in_loss: list[tuple[int, int]] = []
    # each press as it starts: (nanos, 'MAIN' | 'SET' | 'CANCEL')
    self.presses: list[tuple[int, str]] = []
    self._sw_main_prev = 0
    self._sw_state_prev = 0
    self._main_press_off = False

  def step(self, long_press=False):
    self.now += FRAME
    self.signals.brake = self.brake
    self.signals.gas = self.ecm.pedal is not None
    self.signals.pedal_pct = self.ecm.demand(self.pedal_base)
    if self.brake and self.ecm.engaged:
      self.ecm.drop()
    request = self.follow.update(self.now, self.plan, self.cruise, self.ecm.engaged, self.ecm.v,
                                 wheel_from_cluster(self.ecm.v) * CV.KPH_TO_MS, 0., self.signals)
    if request != ButtonRequest.NONE:
      self.requests.append(request)
    self.cruise.update(self.now, long_press, self.lamps_valid, self.ecm.main, self.ecm.engaged, self.ecm.v, self.precond,
                       True,
                       brake=self.signals.brake if self.signals.valid else None, follow_active=self.plan.valid,
                       request=request, coast_requested=self.plan.valid and self.plan.coast, urgent=self.urgent)
    self.follow.after_buttons(self.now, self.cruise)
    sw_main, sw_state = self.cruise.sw_main, self.cruise.sw_state
    if sw_main and not self._sw_main_prev:
      self._main_press_off = self.ecm.main
      self.presses.append((self.now, 'MAIN'))
    if sw_state and sw_state != self._sw_state_prev:
      self.presses.append((self.now, 'SET' if sw_state == CLU1_SW_SET else 'CANCEL'))
    self._sw_main_prev, self._sw_state_prev = sw_main, sw_state
    if not self.precond and (sw_main or sw_state):
      self.pressed_in_loss.append((sw_main, sw_state))
    if not self.precond:
      # panda passes only the buttons that switch the cruise off: CANCEL, and MAIN pressed while the main is on
      sw_state = sw_state if sw_state == CLU1_SW_CANCEL else 0
      sw_main = sw_main if self._main_press_off else 0
    self.ecm.update(self.now, sw_main, sw_state)

  def presses_after(self, nanos):
    return [kind for t, kind in self.presses if t > nanos]

  def run(self, nanos):
    end = self.now + nanos
    while self.now < end:
      self.step()
    return self.cruise.state

  def run_until(self, predicate, limit):
    end = self.now + limit
    while self.now < end:
      self.step()
      if predicate():
        return True
    return False

  def until_engaged(self, limit):
    engaged = self.run_until(lambda: self.cruise.state == CruiseState.ACTIVE and self.ecm.engaged, limit)
    self.step()
    return engaged

  def engage_at(self, v_kph):
    self.ecm.v = v_kph
    set_min = self.ecm.set_min_kph
    self.ecm.set_min_kph = 0.
    self.engage()
    self.ecm.set_min_kph = set_min

  def engage(self):
    self.step()
    self.step(long_press=True)
    assert self.run_until(lambda: self.cruise.state == CruiseState.ACTIVE, 10 * SECOND)
    self.run(SetSpeedParams.SETTLE_AFTER_CAPTURE_NANOS + SetSpeedParams.WINDOW_NANOS + SECOND)


class TestFollow(unittest.TestCase):
  def test_engagement_arms_and_records_the_driver_speed(self):
    sim = Sim()
    sim.engage()
    self.assertTrue(sim.cruise.armed)
    self.assertAlmostEqual(80., some(sim.follow.v_user_kph))
    self.assertTrue(sim.follow.estimator.resolved)
    self.assertAlmostEqual(sim.ecm.v_set, some(sim.follow.v_set_kph), delta=0.3)

  def test_coast_request_cancels_and_keeps_main(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND))
    self.assertTrue(sim.ecm.main)
    self.assertFalse(sim.ecm.engaged)
    self.assertTrue(sim.cruise.armed)
    self.assertEqual(ButtonRequest.CANCEL, sim.requests[0])

  def test_recapture_after_the_lead_no_longer_needs_coasting(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    self.assertFalse(sim.run_until(lambda: sim.ecm.engaged, 5 * SECOND))

    sim.plan = FollowPlan(True, 70., 0., False)
    self.assertTrue(sim.until_engaged(5 * SECOND))
    self.assertAlmostEqual(sim.ecm.v_set, some(sim.follow.v_set_kph), delta=0.1)
    self.assertAlmostEqual(80., some(sim.follow.v_user_kph))

  def test_no_recapture_while_still_decelerating_toward_the_target(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 60., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.plan = FollowPlan(True, 60., -0.2, False)
    self.assertFalse(sim.run_until(lambda: sim.ecm.engaged, 3 * SECOND))
    self.assertTrue(sim.run_until(lambda: sim.ecm.engaged, 30 * SECOND))
    self.assertLessEqual(sim.ecm.v_set, 60. + FollowParams.RECAPTURE_SPEED_MARGIN_KPH + 0.1)

  def test_trim_down(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 77., -0.1, False)
    sim.run(FollowParams.TARGET_HOLD_NANOS + SECOND)
    self.assertEqual([ButtonRequest.DECEL], sim.requests)
    sim.run(20 * SECOND)
    self.assertAlmostEqual(80. - STEP, sim.ecm.v_set)
    self.assertAlmostEqual(80. - STEP, some(sim.follow.v_set_kph), delta=0.3)

  def test_unheard_tap_is_retried(self):
    sim = Sim()
    sim.engage()
    sim.ecm.hear_taps = False
    sim.plan = FollowPlan(True, 77., -0.1, False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.TAP, 5 * SECOND))
    sim.run(SECOND)
    sim.ecm.hear_taps = True
    sim.run(30 * SECOND)
    self.assertEqual(2, sim.requests.count(ButtonRequest.DECEL))
    self.assertAlmostEqual(80. - STEP, sim.ecm.v_set)

  def test_answered_tap_is_resolved_before_the_speed_settles(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 77., -0.1, False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.TAP, 5 * SECOND))
    pressed = sim.now
    self.assertTrue(sim.run_until(lambda: sim.follow.estimator.pending, SECOND))
    self.assertTrue(sim.run_until(lambda: sim.follow.estimator.resolved, 5 * SECOND))
    self.assertLess(sim.now - pressed, TapResponseParams.WINDOW_NANOS + 3 * FRAME)
    self.assertAlmostEqual(80. - STEP, some(sim.follow.v_set_kph))

  def test_silent_tap_is_pressed_again_only_once_the_speed_shows_it_unheard(self):
    sim = Sim()
    sim.engage()
    sim.ecm.hear_taps = False
    sim.plan = FollowPlan(True, 77., -0.1, False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.TAP, 5 * SECOND))
    pressed = sim.now
    self.assertTrue(sim.run_until(lambda: sim.follow.estimator.pending, SECOND))
    sim.ecm.hear_taps = True
    self.assertTrue(sim.run_until(lambda: sim.requests.count(ButtonRequest.DECEL) == 2, 20 * SECOND))
    self.assertGreaterEqual(sim.now - pressed, SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.WINDOW_NANOS)
    sim.run(20 * SECOND)
    self.assertEqual(2, sim.requests.count(ButtonRequest.DECEL))
    self.assertAlmostEqual(80. - STEP, sim.ecm.v_set)

  def test_taps_follow_each_other_before_the_speed_settles(self):
    sim = Sim(FakeEcm(v_kph=100.), FollowPlan(True, 100., 0., False))
    sim.engage()
    sim.plan = FollowPlan(True, 100. - 5 * STEP, -0.1, False)
    # moves enough to be no silence and too little to be an answer
    with mock.patch.object(sim.ecm, "demand", lambda cruising_pct: cruising_pct + 2. * (sim.ecm.v_set - sim.ecm.v)):
      self.assertTrue(sim.run_until(lambda: sim.ecm.v_set < 100. - 4.5 * STEP, 60 * SECOND))
    presses = [t for t, kind in sim.presses if kind == 'SET'][-5:]
    for before, after in zip(presses, presses[1:], strict=False):
      self.assertLess(after - before, SetSpeedParams.SETTLE_AFTER_TAP_NANOS + SetSpeedParams.WINDOW_NANOS)
    sim.run(20 * SECOND)
    self.assertAlmostEqual(100. - 5 * STEP, some(sim.follow.v_set_kph), delta=0.3)

  def test_no_more_taps_while_the_car_stays_far_above_the_set_speed(self):
    sim = Sim(FakeEcm(v_kph=100.), FollowPlan(True, 100., 0., False))
    sim.engage()
    update = sim.ecm.update

    def downhill(now, sw_main, sw_state):
      update(now, sw_main, sw_state)
      sim.ecm.v = 100.
    sim.signals.long_accel = FollowParams.LONG_ACCEL_BIAS - 0.3
    sim.plan = FollowPlan(True, 80., -0.1, False)
    with mock.patch.object(sim.ecm, "update", downhill):
      sim.run(30 * SECOND)
    self.assertEqual(FollowParams.TAP_AHEAD_STEPS, sim.requests.count(ButtonRequest.DECEL))
    sim.signals.long_accel = FollowParams.LONG_ACCEL_BIAS
    sim.run(30 * SECOND)
    self.assertLess(sim.ecm.v_set, 80. + FollowParams.TARGET_DEADBAND_KPH)

  def test_trimming_down_pauses_after_repeated_unheard_taps(self):
    sim = Sim()
    sim.engage()
    sim.ecm.hear_taps = False
    sim.plan = FollowPlan(True, 70., -0.1, False)
    self.assertTrue(sim.run_until(lambda: sim.follow._down_paused_nanos is not None, 60 * SECOND))
    self.assertGreaterEqual(sim.requests.count(ButtonRequest.DECEL), FollowParams.TAP_DOWN_MISS_LIMIT)
    sim.requests.clear()
    sim.run(FollowParams.TAP_DOWN_PAUSE_NANOS - SECOND)
    self.assertNotIn(ButtonRequest.DECEL, sim.requests)
    sim.ecm.hear_taps = True
    sim.run(10 * SECOND)
    self.assertIn(ButtonRequest.DECEL, sim.requests)

  def test_no_trim_below_the_ecm_minimum(self):
    sim = Sim(FakeEcm(v_kph=45.), FollowPlan(True, 45., 0., False))
    sim.engage()
    sim.plan = FollowPlan(True, 40., -0.1, False)
    sim.run(30 * SECOND)
    self.assertNotIn(ButtonRequest.DECEL, sim.requests)

  def test_steady_windows_skip_descents_and_their_aftermath(self):
    sim = Sim()
    sim.engage()
    sim.signals.long_accel = FollowParams.LONG_ACCEL_BIAS - 0.3
    sim.run(3 * SECOND)
    sim.signals.long_accel = FollowParams.LONG_ACCEL_BIAS
    sim.plan = FollowPlan(True, 80. + STEP, 0., False)
    sim.follow.estimator.tap(sim.now, 1)
    sim.run(SetSpeedParams.DOWNHILL_RECOVERY_NANOS - 2 * SECOND)
    self.assertTrue(sim.follow.estimator.pending)

  def test_brake_switches_main_off_and_disarms(self):
    sim = Sim()
    sim.engage()
    sim.brake = True
    sim.run(5 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.cruise.armed)
    self.assertIsNone(sim.follow.v_user_kph)
    self.assertEqual(CruiseState.IDLE, sim.cruise.state)

  def test_brake_while_coasting_switches_main_off(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.brake = True
    sim.run(5 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.cruise.armed)

  def test_unexpected_drop_pauses_then_recaptures(self):
    sim = Sim()
    sim.engage()
    sim.ecm.drop()
    sim.step()
    self.assertEqual(CruiseState.COAST, sim.cruise.state)
    self.assertTrue(sim.run_until(lambda: sim.ecm.engaged, 5 * SECOND))
    self.assertTrue(sim.ecm.main)

  def test_repeated_unexpected_drops_switch_off(self):
    sim = Sim()
    sim.engage()
    for _ in range(CruiseParams.UNEXPECTED_DROP_LIMIT):
      sim.ecm.drop()
      sim.step()
      sim.until_engaged(5 * SECOND)
    sim.run(5 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.main)

  def test_unexpected_drop_without_a_plan_switches_off(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan()
    sim.ecm.drop()
    sim.run(5 * SECOND)
    self.assertFalse(sim.ecm.main)

  def test_no_plan_no_buttons(self):
    sim = Sim(plan=FollowPlan())
    sim.engage()
    sim.requests.clear()
    sim.run(60 * SECOND)
    self.assertEqual([], sim.requests)
    self.assertTrue(sim.ecm.engaged)

  def test_invalid_signals_only_allow_coasting(self):
    sim = Sim()
    sim.engage()
    sim.signals = FollowSignals()
    sim.plan = FollowPlan(True, 90., 0.3, False)
    sim.follow.v_user_kph = 90.
    sim.run(10 * SECOND)
    self.assertEqual([], sim.requests)

    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run(10 * SECOND)
    self.assertEqual([ButtonRequest.CANCEL], sim.requests)
    # without brake information the coast cannot be resumed safely, so the session ends
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.main)

  def test_cancel_falls_back_to_main_off_and_recaptures_through_main(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: not sim.ecm.engaged, 10 * SECOND))
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.cruise.cancel_unsupported)
    self.assertTrue(sim.cruise.armed)

    sim.plan = FollowPlan(True, 70., 0., False)
    self.assertTrue(sim.run_until(lambda: sim.ecm.engaged, 15 * SECOND))
    self.assertAlmostEqual(80., some(sim.follow.v_user_kph))

  def _coast_and_recapture(self, sim):
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 15 * SECOND)
    sim.plan = FollowPlan(True, 80., 0., False)
    sim.until_engaged(20 * SECOND)
    sim.ecm.v = 80.

  def test_cancel_given_up_only_after_separate_failures(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    for _ in range(CruiseParams.CANCEL_FAILED_EPISODES - 1):
      self._coast_and_recapture(sim)
      sim.run(CruiseParams.CANCEL_EPISODE_SPACING_NANOS)
      self.assertFalse(sim.cruise.cancel_unsupported)
    self._coast_and_recapture(sim)
    self.assertTrue(sim.cruise.cancel_unsupported)

    sim.run(CruiseParams.CANCEL_RETRY_NANOS)
    self.assertFalse(sim.cruise.cancel_unsupported)

  def test_answered_cancel_forgets_earlier_failures(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    self._coast_and_recapture(sim)
    sim.ecm.cancel_works = True
    sim.run(CruiseParams.CANCEL_EPISODE_SPACING_NANOS)
    self._coast_and_recapture(sim)
    self.assertEqual(0, len(sim.cruise._cancel_failures))

  def test_rejected_recapture_is_retried_later(self):
    sim = Sim(FakeEcm(v_kph=50., set_min_kph=45.))
    sim.plan = FollowPlan(True, 50., 0., False)
    sim.engage()
    sim.plan = FollowPlan(True, 40., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.run_until(lambda: sim.ecm.v < 43., 10 * SECOND)
    sim.ecm.v = 43.
    sim.plan = FollowPlan(True, 43., 0., False)

    presses = []
    for _ in range(int(15 * SECOND / FRAME)):
      sim.ecm.v = 43.
      was = sim.cruise.state
      sim.step()
      if was != CruiseState.PRESS_SET and sim.cruise.state == CruiseState.PRESS_SET:
        presses.append(sim.now)
    self.assertGreaterEqual(len(presses), 2)
    for a, b in zip(presses, presses[1:], strict=False):
      self.assertGreaterEqual(b - a, FollowParams.RECAPTURE_RETRY_NANOS)
    self.assertTrue(sim.cruise.armed)
    self.assertFalse(sim.ecm.engaged)

  def test_slow_coast_ends_following(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 25., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.plan = FollowPlan(True, 25., 0., False)
    sim.ecm.v = FollowParams.COAST_DISARM_SPEED_KPH - 1.
    sim.run(5 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.main)

  def test_resync_cancels_and_sets_again(self):
    sim = Sim()
    sim.engage()
    sim.follow.estimator.needs_resync = True
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND))
    self.assertTrue(sim.until_engaged(3 * SECOND))
    self.assertFalse(sim.follow.estimator.needs_resync)

  def test_long_press_during_a_tap_switches_off(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 77., -0.1, False)
    sim.run_until(lambda: sim.cruise.state == CruiseState.TAP, 5 * SECOND)
    sim.step(long_press=True)
    sim.run(5 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.cruise.armed)

  def _lose_preconditions(self, sim, nanos):
    sim.precond = False
    sim.run(nanos)
    sim.precond = True

  def test_precondition_blip_keeps_the_session(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.ecm.v = 85.
    self._lose_preconditions(sim, CruiseParams.PRECOND_GRACE_NANOS - 2 * FRAME)
    self.assertTrue(sim.cruise.armed)
    sim.step()
    self.assertEqual(CruiseState.COAST, sim.cruise.state)
    self.assertAlmostEqual(80., some(sim.follow.v_user_kph))

  def test_lasting_precondition_loss_ends_the_session(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    self._lose_preconditions(sim, CruiseParams.PRECOND_GRACE_NANOS + FRAME)
    self.assertFalse(sim.cruise.armed)
    sim.plan = FollowPlan(True, 80., 0., False)
    sim.run(10 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertNotIn(ButtonRequest.SET, sim.requests)

  def test_lasting_loss_cancels_then_switches_main_off(self):
    sim = Sim()
    sim.engage()
    start = sim.now
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS - FRAME)
    self.assertTrue(sim.ecm.engaged)
    self.assertTrue(sim.run_until(lambda: not sim.ecm.engaged, SECOND))
    self.assertEqual(['CANCEL'], sim.presses_after(start))
    self.assertTrue(sim.run_until(lambda: not sim.ecm.main, 2 * SECOND))
    self.assertEqual(['CANCEL', 'MAIN'], sim.presses_after(start))
    self.assertFalse(sim.cruise.armed)
    sim.precond = True
    sim.run(10 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertNotIn(ButtonRequest.SET, sim.requests)
    self._reengage_and_coast(sim)

  def _reengage_and_coast(self, sim):
    """A session after a switch-off follows as usual: a lead coast cancels and keeps MAIN on."""
    sim.step(long_press=True)
    self.assertTrue(sim.until_engaged(10 * SECOND))
    sim.run(5 * SECOND)
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 3 * SECOND))
    sim.run(SECOND)
    self.assertTrue(sim.ecm.main)
    self.assertTrue(sim.cruise.armed)

  def test_lasting_loss_presses_only_main_once_cancel_is_given_up(self):
    sim = Sim()
    sim.engage()
    sim.cruise._cancel_unsupported_since = sim.now
    start = sim.now
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS + 3 * SECOND)
    self.assertEqual(['MAIN'], sim.presses_after(start))
    self.assertFalse(sim.ecm.main)

  def test_unanswered_switch_off_cancel_gives_way_to_main(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    # a lead coast whose CANCEL went unanswered leaves its attempts behind
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 15 * SECOND))
    sim.plan = FollowPlan(True, 80., 0., False)
    self.assertTrue(sim.until_engaged(20 * SECOND))
    sim.run(3 * SECOND)
    start = sim.now
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS + 6 * SECOND)
    self.assertEqual(['CANCEL'] * CruiseParams.OFF_CANCEL_ATTEMPTS + ['MAIN'], sim.presses_after(start))
    self.assertFalse(sim.ecm.main)

  def test_unanswered_switch_off_cancel_is_not_a_coast_failure(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS + 6 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertEqual(CruiseState.IDLE, sim.cruise.state)
    self.assertEqual(0, len(sim.cruise._cancel_failures))

  def test_brief_losses_apart_do_not_add_up(self):
    sim = Sim()
    sim.engage()
    for _ in range(3):
      self._lose_preconditions(sim, 15 * SECOND // 10)
      sim.run(16 * SECOND // 10)
    self.assertTrue(sim.cruise.armed)
    self.assertTrue(sim.ecm.engaged)

  def test_long_loss_before_engaging_leaves_only_the_grace(self):
    sim = Sim()
    self._lose_preconditions(sim, 30 * SECOND)
    sim.run(CruiseParams.PRECOND_GRACE_NANOS + 2 * FRAME)
    sim.engage()
    self._lose_preconditions(sim, SECOND)
    sim.run(3 * SECOND)
    self.assertTrue(sim.cruise.armed)
    self.assertTrue(sim.ecm.engaged)

  def test_urgent_blips_apart_do_not_add_up(self):
    sim = Sim()
    sim.engage()
    for lost_between in (False, True):
      for _ in range(2):
        sim.precond, sim.urgent = False, True
        sim.run(CruiseParams.PRECOND_URGENT_NANOS // 2)
        sim.precond, sim.urgent = not lost_between, False
        sim.run(3 * SECOND // 10)
      sim.precond = True
      sim.run(3 * SECOND)
    self.assertTrue(sim.cruise.armed)
    self.assertTrue(sim.ecm.engaged)

  def test_lasting_loss_ends_an_engagement_under_way(self):
    sim = Sim(FakeEcm(v_kph=30.))
    sim.step()
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.WAIT_SET_READY, 5 * SECOND))
    self._lose_preconditions(sim, CruiseParams.PRECOND_GRACE_NANOS + 2 * SECOND)
    sim.ecm.v = 80.
    sim.run(10 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.ecm.engaged)

  def test_lead_cancel_under_way_keeps_its_press_when_the_loss_lasts(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS - 3 * FRAME)
    start = sim.now
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run(3 * SECOND)
    self.assertEqual(['CANCEL', 'MAIN'], sim.presses_after(start))
    self.assertFalse(sim.ecm.main)

  def test_long_press_during_a_loss_engages_nothing(self):
    sim = Sim()
    sim.run(5 * FRAME)
    sim.precond = False
    sim.step(long_press=True)
    sim.run(SECOND // 2)
    sim.precond = True
    sim.run(5 * SECOND)
    self.assertEqual([], sim.presses)
    self.assertFalse(sim.ecm.main)

  def test_loss_during_the_main_on_press_lets_the_lamp_decide(self):
    for loss in (FRAME, 3 * SECOND // 10, 12 * SECOND // 10):
      with self.subTest(loss=loss):
        sim = Sim()
        sim.step()
        sim.step(long_press=True)
        self.assertTrue(sim.run_until(lambda sim=sim: sim.cruise.sw_main, SECOND))
        start = sim.now
        self._lose_preconditions(sim, loss)
        sim.run(3 * SECOND)
        self.assertEqual([], sim.presses_after(start))
        self.assertEqual(CruiseState.IDLE, sim.cruise.state)
        self.assertFalse(sim.ecm.main)

  def test_loss_before_the_main_on_press_starts_drops_the_engagement(self):
    sim = Sim()
    self._lose_preconditions(sim, SECOND // 2)
    sim.step(long_press=True)  # panda still stabilizing: MAIN waits
    self.assertEqual(CruiseState.PRESS_MAIN_ON, sim.cruise.state)
    self._lose_preconditions(sim, FRAME)
    self.assertEqual(CruiseState.IDLE, sim.cruise.state)
    sim.run(3 * SECOND)
    self.assertEqual([], sim.presses)
    self.assertFalse(sim.ecm.main)

  def test_blip_after_main_went_on_keeps_the_engagement(self):
    sim = Sim()
    sim.step()
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.ecm.main, SECOND))
    self._lose_preconditions(sim, FRAME)
    self.assertTrue(sim.until_engaged(5 * SECOND))

  def test_set_is_let_go_when_a_loss_starts_mid_press(self):
    sim = Sim(FakeEcm(set_min_kph=200.))
    sim.step()
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.sw_state == CLU1_SW_SET, 5 * SECOND))
    sim.precond = False
    sim.step()
    self.assertEqual(0, sim.cruise.sw_state)
    sim.run(SECOND)
    self.assertEqual([], sim.pressed_in_loss)

  def test_resync_waits_for_the_prerequisites(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.follow.estimator.needs_resync = True
    start = sim.now
    sim.run(CruiseParams.PRECOND_GRACE_NANOS // 2)
    self.assertEqual([], sim.presses_after(start))
    self.assertTrue(sim.ecm.engaged)

  def test_tap_cut_by_a_blip_is_not_pressed_again(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 77., -0.1, False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.TAP, 5 * SECOND))
    start = sim.now
    self._lose_preconditions(sim, FRAME)
    while sim.cruise.state == CruiseState.TAP:
      sim.step()
    self.assertEqual([], sim.presses_after(start))

  def test_missing_brake_information_during_a_brief_loss_keeps_the_coast(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND))
    signals = sim.signals
    sim.signals = FollowSignals()
    self._lose_preconditions(sim, SECOND // 2)
    sim.signals = signals
    sim.step()
    self.assertTrue(sim.cruise.armed)

  def test_lasting_loss_in_fault_tries_to_switch_off_at_once(self):
    sim = Sim()
    sim.engage()
    sim.ecm.deaf = True
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.FAULT, 30 * SECOND))
    self.assertTrue(sim.cruise.armed)
    start = sim.now
    sim.precond = False
    self.assertTrue(sim.run_until(lambda: sim.cruise.buttons_pressed, CruiseParams.PRECOND_GRACE_NANOS + SECOND))
    self.assertEqual(['CANCEL'], sim.presses_after(start))

  def test_switch_off_survives_quiet_lamps(self):
    sim = Sim()
    sim.engage()
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.sw_main, SECOND))
    sim.lamps_valid = False
    sim.run(5 * FRAME)
    sim.lamps_valid = True
    sim.run(5 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.cruise.armed)

  def test_quiet_lamps_during_the_switch_off_do_not_bring_the_session_back(self):
    sim = Sim()
    sim.engage()
    sim.precond, sim.urgent = False, True
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.PRESS_CANCEL, SECOND))
    sim.lamps_valid = False
    sim.run(5 * FRAME)
    sim.precond, sim.urgent = True, False
    sim.run(5 * FRAME)
    sim.lamps_valid = True
    sim.run(10 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.engaged)
    self.assertFalse(sim.ecm.main)
    self._reengage_and_coast(sim)

  def test_urgent_loss_ends_the_session_at_once(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.urgent = True
    self.assertTrue(sim.run_until(lambda: not sim.ecm.main, CruiseParams.PRECOND_URGENT_NANOS + SECOND))
    self.assertFalse(sim.cruise.armed)

  def test_no_set_or_trim_while_the_prerequisites_are_lost(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.plan = FollowPlan(True, 70., -0.1, False)
    sim.run(CruiseParams.PRECOND_GRACE_NANOS - 2 * FRAME)
    self.assertEqual([], [p for p in sim.pressed_in_loss if p[1] == CLU1_SW_SET])
    self.assertTrue(sim.cruise.armed)

  def test_no_recapture_while_the_prerequisites_are_lost(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.plan = FollowPlan(True, 70., 0., False)
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS - 2 * FRAME)
    self.assertEqual([], [p for p in sim.pressed_in_loss if p[1] == CLU1_SW_SET])
    sim.precond = True
    self.assertTrue(sim.until_engaged(5 * SECOND))

  def test_engagement_waits_while_the_prerequisites_are_lost(self):
    sim = Sim()
    sim.step()
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.WAIT_SET_READY, 5 * SECOND))
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS - 2 * FRAME)
    self.assertEqual([], [p for p in sim.pressed_in_loss if p[1] == CLU1_SW_SET])
    sim.precond = True
    self.assertTrue(sim.until_engaged(5 * SECOND))

  def test_ecm_cancelling_during_a_loss_ends_the_session(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.step()
    sim.ecm.drop()                          # the ECM's own cancel, as on N
    sim.run(30 * FRAME)
    sim.precond = True
    sim.run(10 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.engaged)
    self.assertNotIn(ButtonRequest.SET, sim.requests)

  def test_lead_coast_passes_during_a_short_loss(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, CruiseParams.PRECOND_GRACE_NANOS // 2))
    self.assertTrue(sim.ecm.main)
    self.assertTrue(sim.cruise.armed)

  def test_brake_during_a_short_loss_ends_the_session(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.brake = True
    sim.run(5 * FRAME)
    sim.brake = False
    sim.run(20 * FRAME)
    sim.precond = True
    sim.run(10 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.engaged)
    self.assertNotIn(ButtonRequest.SET, sim.requests)

  def test_long_press_during_a_loss_switches_off(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: not sim.ecm.main, CruiseParams.PRECOND_GRACE_NANOS))

  def test_engaged_cruise_is_switched_off_not_adopted_after_a_lasting_loss(self):
    sim = Sim()
    sim.engage()
    sim.precond = False
    sim.lamps_valid = False                 # the ECM's frame is quiet too: nothing can be pressed or confirmed
    sim.run(CruiseParams.PRECOND_GRACE_NANOS + SECOND)
    self.assertTrue(sim.ecm.engaged)
    self.assertFalse(sim.cruise.armed)
    sim.lamps_valid = True
    sim.precond = True
    self.assertTrue(sim.run_until(lambda: not sim.ecm.main, 20 * SECOND))
    self.assertFalse(sim.cruise.armed)

  def _start_recapture(self, sim):
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.plan = FollowPlan(True, 70., 0., False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.PRESS_SET, 5 * SECOND))

  def test_brake_during_recapture_ends_the_session(self):
    sim = Sim(FakeEcm(set_min_kph=200.))
    sim.engage_at(80.)
    self._start_recapture(sim)
    sim.brake = True
    sim.run(5 * FRAME)
    sim.brake = False
    sim.run(10 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.ecm.engaged)

  def test_long_press_during_recapture_ends_the_session(self):
    sim = Sim()
    sim.engage()
    self._start_recapture(sim)
    sim.step(long_press=True)
    sim.run(10 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.main)

  def test_long_press_during_main_recapture_ends_the_session(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: not sim.ecm.main, 10 * SECOND)
    sim.plan = FollowPlan(True, 70., 0., False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.PRESS_MAIN_ON, 5 * SECOND))
    sim.step(long_press=True)
    sim.run(10 * SECOND)
    self.assertFalse(sim.cruise.armed)
    self.assertFalse(sim.ecm.main)

  def test_long_press_during_the_main_off_press_of_a_coast_ends_the_session(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.PRESS_MAIN_OFF, 20 * SECOND))
    sim.step(long_press=True)
    sim.run(2 * SECOND)
    self.assertFalse(sim.cruise.armed)

    sim.plan = FollowPlan(True, 80., 0.2, False)
    self.assertFalse(sim.run_until(lambda: sim.ecm.engaged, 20 * SECOND))
    self.assertFalse(sim.ecm.main)

  def test_long_press_while_the_buttons_go_unanswered_keeps_switching_off(self):
    sim = Sim()
    sim.engage()
    sim.ecm.deaf = True
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.FAULT, 20 * SECOND))
    self.assertTrue(sim.ecm.engaged)

    sim.step(long_press=True)
    sim.ecm.deaf = False
    sim.run(2 * CruiseParams.FAULT_RETRY_NANOS)
    self.assertFalse(sim.ecm.engaged)
    self.assertFalse(sim.ecm.main)

  def test_long_press_while_the_lamps_are_quiet_switches_off(self):
    for quiet_frames in (1, 5, 15):
      with self.subTest(quiet_frames=quiet_frames):
        sim = Sim()
        sim.engage()
        sim.lamps_valid = False
        sim.step(long_press=True)
        sim.run(quiet_frames * FRAME)
        sim.lamps_valid = True
        sim.run(5 * SECOND)
        self.assertFalse(sim.ecm.engaged)
        self.assertFalse(sim.ecm.main)

  def test_long_press_as_the_lamps_come_back_switches_off(self):
    sim = Sim()
    sim.engage()
    sim.lamps_valid = False
    sim.step()
    sim.lamps_valid = True
    sim.step(long_press=True)
    sim.run(5 * SECOND)
    self.assertFalse(sim.ecm.engaged)
    self.assertFalse(sim.ecm.main)

  def test_main_recapture_waits_for_the_prerequisites(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: not sim.ecm.main, 10 * SECOND))
    sim.run(2 * SECOND)
    sim.plan = FollowPlan(True, 70., 0., False)
    self._lose_preconditions(sim, CruiseParams.PRECOND_GRACE_NANOS // 2)
    self.assertEqual([], sim.pressed_in_loss)
    self.assertTrue(sim.until_engaged(10 * SECOND))
    self.assertTrue(sim.cruise.armed)

  def test_brief_loss_during_a_main_recapture_keeps_the_session(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: not sim.ecm.main, 10 * SECOND))
    sim.plan = FollowPlan(True, 70., 0., False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.sw_main, 5 * SECOND))
    self._lose_preconditions(sim, FRAME)
    self.assertTrue(sim.cruise.armed)
    self.assertTrue(sim.until_engaged(10 * SECOND))

  def test_recapture_cut_by_a_loss_waits_for_a_new_request(self):
    sim = Sim(FakeEcm(set_min_kph=200.))
    sim.engage_at(80.)
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND))
    sim.plan = FollowPlan(True, 70., 0., False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.sw_state == CLU1_SW_SET, 5 * SECOND))
    sim.precond = False
    sim.plan = FollowPlan(True, 60., -0.5, False)  # the follow no longer asks for SET
    sim.ecm.v = 80.
    sim.run(3 * SECOND // 10)
    start = sim.now
    sim.precond = True
    sim.run(SECOND)
    self.assertNotIn('SET', sim.presses_after(start))

  def test_main_recapture_out_of_range_goes_back_to_coasting(self):
    sim = Sim(FakeEcm(cancel_works=False))
    sim.engage()
    sim.plan = FollowPlan(True, 70., -0.5, True)
    sim.run_until(lambda: not sim.ecm.main, 10 * SECOND)
    sim.plan = FollowPlan(True, 70., 0., False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.WAIT_SET_READY, 10 * SECOND))
    sim.ecm.v = CruiseParams.SET_SPEED_MIN_KPH - 1.
    sim.step()
    self.assertEqual(CruiseState.COAST, sim.cruise.state)
    self.assertTrue(sim.cruise.armed)

  def test_init_without_a_session_switches_main_off(self):
    sim = Sim()
    sim.ecm.main = True
    sim.run(5 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertNotIn(ButtonRequest.SET, sim.requests)

  def test_unanswered_coast_keeps_following_and_retries(self):
    sim = Sim()
    sim.engage()
    sim.ecm.deaf = True
    sim.plan = FollowPlan(True, 70., -0.5, True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.FAULT, 30 * SECOND))
    self.assertTrue(sim.ecm.engaged)
    self.assertTrue(sim.cruise.armed)
    self.assertIsNotNone(sim.follow.v_user_kph)

    sim.ecm.deaf = False
    sim.run(CruiseParams.FAULT_RETRY_NANOS + 5 * SECOND)
    self.assertFalse(sim.ecm.main)
    self.assertTrue(sim.cruise.armed)
    self.assertEqual(CruiseState.COAST, sim.cruise.state)

  def test_unanswered_switch_off_is_retried(self):
    sim = Sim()
    sim.engage()
    sim.ecm.deaf = True
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.FAULT, 30 * SECOND))
    self.assertTrue(sim.ecm.engaged)
    self.assertFalse(sim.cruise.armed)
    sim.ecm.deaf = False
    sim.run(CruiseParams.FAULT_RETRY_NANOS + 5 * SECOND)
    self.assertFalse(sim.ecm.main)

  def test_slow_coast_waits_while_the_lead_still_needs_coasting(self):
    sim = Sim()
    sim.engage()
    sim.plan = FollowPlan(True, 20., -0.5, True)
    sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 2 * SECOND)
    sim.ecm.v = FollowParams.COAST_DISARM_SPEED_KPH - 1.
    sim.run(5 * SECOND)
    self.assertTrue(sim.cruise.armed)
    sim.plan = FollowPlan(True, 20., 0., False)
    sim.run(5 * SECOND)
    self.assertFalse(sim.cruise.armed)

  def test_speeding_up_is_left_to_the_driver(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.requests.clear()
    sim.plan = FollowPlan(True, 80., 0.5, False)
    sim.run(60 * SECOND)
    self.assertEqual([], sim.requests)
    self.assertAlmostEqual(70., sim.ecm.v, delta=1.5)

  @staticmethod
  def _trim_to(sim, v_kph):
    sim.plan = FollowPlan(True, v_kph, -0.1, False)
    assert sim.run_until(lambda: sim.ecm.v_set <= v_kph + FollowParams.TARGET_DEADBAND_KPH and sim.follow.estimator.resolved,
                         120 * SECOND)
    sim.run(20 * SECOND)
    sim.requests.clear()

  @staticmethod
  def _press(sim, rate_kph_s, until):
    sim.ecm.pedal = rate_kph_s
    assert sim.run_until(until, 60 * SECOND)

  def test_pedal_to_the_engaged_speed_is_set_while_still_pressed(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 80., 0.3, False)
    self._press(sim, 2., lambda: sim.ecm.v >= 79.4)
    self.assertTrue(sim.run_until(lambda: ButtonRequest.SET in sim.requests, 3 * SECOND))
    self.assertEqual([ButtonRequest.CANCEL, ButtonRequest.SET], sim.requests)
    self.assertTrue(sim.until_engaged(3 * SECOND))
    self.assertAlmostEqual(80., sim.ecm.v_set, delta=1.)
    sim.ecm.pedal = None
    sim.run(20 * SECOND)
    self.assertAlmostEqual(80., sim.ecm.v, delta=1.)
    self.assertAlmostEqual(sim.ecm.v_set, some(sim.follow.v_set_kph), delta=0.3)

  def test_released_pedal_speed_becomes_the_set_speed(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 80., 0.3, False)
    self._press(sim, 2., lambda: sim.ecm.v >= 75.)
    self.assertEqual([], sim.requests)
    sim.ecm.pedal = None
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, SECOND))
    self.assertTrue(sim.until_engaged(3 * SECOND))
    self.assertAlmostEqual(75., sim.ecm.v_set, delta=1.)
    sim.run(20 * SECOND)
    self.assertAlmostEqual(sim.ecm.v_set, sim.ecm.v, delta=0.5)
    self.assertAlmostEqual(80., some(sim.follow.v_user_kph))

  def test_pedal_past_the_engaged_speed_comes_back_to_it(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 80., 0.3, False)
    self._press(sim, 2., lambda: sim.ecm.v >= 86.)
    sim.ecm.pedal = None
    sim.run(20 * SECOND)
    self.assertEqual([ButtonRequest.CANCEL, ButtonRequest.SET], sim.requests)
    self.assertAlmostEqual(80., sim.ecm.v_set, delta=1.)
    self.assertAlmostEqual(80., sim.ecm.v, delta=1.)

  def test_far_past_the_engaged_speed_comes_back_to_it(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    self._press(sim, 4., lambda: sim.ecm.v >= 95.)
    sim.ecm.pedal = None
    sim.run(2 * SECOND)
    sim.plan = FollowPlan(True, 80., 0.3, False)
    sim.run(40 * SECOND)
    self.assertAlmostEqual(80., sim.ecm.v_set, delta=FollowParams.TARGET_DEADBAND_KPH + 0.1)
    self.assertAlmostEqual(80., sim.ecm.v, delta=FollowParams.TARGET_DEADBAND_KPH + 0.1)

  def test_undecided_tap_is_not_set_again_under_the_pedal(self):
    sim = Sim()
    sim.engage()
    limit = 80. + FollowParams.TARGET_DEADBAND_KPH
    sim.plan = FollowPlan(True, 77., -0.1, False)
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.TAP, 5 * SECOND))
    sim.run(300_000_000)

    sim.ecm.pedal = 3.
    self.assertTrue(sim.run_until(lambda: sim.ecm.v >= 95., 60 * SECOND))
    sim.ecm.pedal = 0.
    sim.run(SetSpeedParams.VERIFY_TIMEOUT_NANOS + 10 * SECOND)
    self.assertTrue(sim.follow.estimator.needs_resync)
    self.assertLessEqual(sim.ecm.v_set, limit)

    sim.ecm.pedal = None
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, 40 * SECOND))
    self.assertLessEqual(sim.ecm.v, limit)
    self.assertTrue(sim.until_engaged(3 * SECOND))
    self.assertFalse(sim.follow.estimator.needs_resync)

  def test_resync_waits_for_the_release_below_the_engaged_speed_too(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 60.)
    self._press(sim, 3., lambda: sim.ecm.v >= 70.)
    sim.ecm.pedal = 0.
    sim.follow.estimator.needs_resync = True
    sim.run(5 * SECOND)
    self.assertEqual([], sim.requests)
    sim.ecm.pedal = None
    self.assertTrue(sim.run_until(lambda: ButtonRequest.CANCEL in sim.requests, SECOND))

  def test_no_resync_where_the_ecm_may_refuse_the_set(self):
    for v_kph, resynced in ((FollowParams.RESYNC_MIN_SPEED_KPH + 0.5, True), (FollowParams.RESYNC_MIN_SPEED_KPH - 0.5, False)):
      with self.subTest(v_kph=v_kph):
        sim = Sim()
        sim.engage()
        sim.plan = FollowPlan(True, v_kph, 0., False)
        sim.ecm.v = sim.ecm.v_set = sim.follow.estimator.v_set = v_kph
        sim.follow.estimator.needs_resync = True
        sim.run(SECOND)
        self.assertEqual(resynced, ButtonRequest.CANCEL in sim.requests)

  def test_set_speed_taken_above_the_engaged_speed_is_still_resynced(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 80., 0.3, False)
    self._press(sim, 6., lambda: sim.ecm.v_set > 80. + FollowParams.TARGET_DEADBAND_KPH)
    sim.ecm.pedal = None
    sim.run(SECOND)
    sim.follow.estimator.v_set -= FollowParams.TAP_STEP_KPH
    sim.run(60 * SECOND)
    self.assertTrue(sim.follow.estimator.resolved)
    self.assertAlmostEqual(80., sim.ecm.v_set, delta=FollowParams.TARGET_DEADBAND_KPH)

  def test_set_speed_too_high_to_resync_is_still_lowered(self):
    sim = Sim()
    sim.engage()
    sim.ecm.v = sim.ecm.v_set = 80. + 2 * FollowParams.TARGET_DEADBAND_KPH
    sim.follow.estimator.needs_resync = True
    sim.run(5 * SECOND)
    self.assertEqual([], sim.requests)
    sim.plan = FollowPlan(True, 75., -0.1, False)
    sim.run(3 * SECOND)
    self.assertEqual([ButtonRequest.DECEL], sim.requests)

  def test_set_speed_held_far_above_the_engaged_speed_comes_back_to_it(self):
    sim = Sim()
    sim.engage()
    sim.ecm.v = sim.ecm.v_set = 80. + 3 * FollowParams.TAP_STEP_KPH
    sim.run(60 * SECOND)
    self.assertEqual(ButtonRequest.DECEL, sim.requests[0])
    self.assertAlmostEqual(80., sim.ecm.v_set, delta=FollowParams.TARGET_DEADBAND_KPH)
    self.assertAlmostEqual(sim.ecm.v_set, some(sim.follow.v_set_kph), delta=0.5)

  def test_plan_rising_after_the_release_still_sets_the_speed(self):
    window = FollowParams.CAPTURE_WAIT_NANOS
    for v_release, wait, kept in ((78., SECOND, True), (78., window + SECOND, False), (85., SECOND, True),
                                  (85., window + SECOND, True), (85., window + 5 * SECOND, False)):
      with self.subTest(v_release=v_release, wait=wait):
        sim = Sim()
        sim.engage()
        self._trim_to(sim, 70.)
        self._press(sim, 2., lambda sim=sim, v=v_release: sim.ecm.v >= v)
        sim.ecm.pedal = None
        sim.run(wait)
        self.assertEqual([], sim.requests)
        allowed = min(80., sim.ecm.v)
        sim.plan = FollowPlan(True, 80., 0.3, False)
        sim.run(20 * SECOND)
        self.assertEqual([ButtonRequest.CANCEL, ButtonRequest.SET] if kept else [], sim.requests)
        if kept:
          self.assertAlmostEqual(allowed, sim.ecm.v_set, delta=1.)

  def test_a_new_press_forgets_the_last_release(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    self._press(sim, 2., lambda: sim.ecm.v >= 78.)
    sim.ecm.pedal = None
    sim.run(SECOND)
    sim.ecm.pedal = 0.
    sim.run(FollowParams.CAPTURE_PEDAL_NANOS // 2)
    sim.ecm.pedal = None
    sim.plan = FollowPlan(True, 80., 0.3, False)
    sim.run(20 * SECOND)
    self.assertEqual([], sim.requests)

  def test_a_nudge_of_the_pedal_sets_nothing(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 80., 0.3, False)
    sim.ecm.pedal = 6.
    sim.run(FollowParams.CAPTURE_PEDAL_NANOS - 2 * FRAME)
    sim.ecm.pedal = None
    sim.run(20 * SECOND)
    self.assertEqual([], sim.requests)
    self.assertAlmostEqual(70., sim.ecm.v_set, delta=FollowParams.TARGET_DEADBAND_KPH)

  def test_speed_the_plan_rejects_is_not_set(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 70., 0., False)
    self._press(sim, 2., lambda: sim.ecm.v >= 76.)
    sim.ecm.pedal = None
    sim.run(20 * SECOND)
    self.assertEqual([], sim.requests)
    self.assertAlmostEqual(70., sim.ecm.v, delta=1.)

  def test_speed_above_the_plan_is_set_only_once_it_has_dropped_to_it(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 73., 0., False)
    self._press(sim, 2., lambda: sim.ecm.v >= 76.)
    sim.ecm.pedal = None
    sim.run(20 * SECOND)
    self.assertEqual([ButtonRequest.CANCEL, ButtonRequest.SET], sim.requests)
    self.assertLessEqual(sim.ecm.v_set, 73. + FollowParams.CAPTURE_PLAN_MARGIN_KPH)

  def test_speed_gained_without_the_pedal_is_not_set(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.plan = FollowPlan(True, 80., 0.3, False)
    sim.ecm.v = 78.
    sim.run(20 * SECOND)
    self.assertEqual([], sim.requests)

  def test_speed_gained_after_the_release_is_not_set(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    sim.ecm.pedal = 0.
    sim.run(2 * SECOND)
    sim.ecm.pedal = None
    sim.run(SECOND)
    sim.ecm.v += 4.
    sim.plan = FollowPlan(True, 80., 0.3, False)
    sim.run(5 * SECOND)
    self.assertEqual([], sim.requests)

  def test_an_old_release_does_not_count_once_the_car_speeds_up_again(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    self._press(sim, 2., lambda: sim.ecm.v >= 78.)
    sim.ecm.pedal = None
    sim.run(20 * SECOND)
    sim.ecm.v = 84.
    sim.plan = FollowPlan(True, 80., 0.3, False)
    sim.run(20 * SECOND)
    self.assertEqual([], sim.requests)

  def test_a_plan_that_starts_over_does_not_set_the_released_speed(self):
    sim = Sim()
    sim.engage()
    self._trim_to(sim, 70.)
    self._press(sim, 2., lambda: sim.ecm.v >= 76.)
    sim.ecm.pedal = None
    for plan, nanos in ((sim.plan, SECOND), (FollowPlan(), 5 * FRAME), (FollowPlan(True, 80., 0., False), SECOND // 4),
                        (sim.plan, 10 * SECOND)):
      sim.plan = plan
      sim.run(nanos)
    self.assertEqual([], sim.requests)

  def test_nothing_is_tapped_under_the_pedal(self):
    sim = Sim()
    sim.engage()
    sim.ecm.pedal = 0.
    sim.plan = FollowPlan(True, 70., -0.1, False)
    sim.run(10 * SECOND)
    self.assertEqual([], sim.requests)
    sim.ecm.pedal = None
    self.assertTrue(sim.run_until(lambda: ButtonRequest.DECEL in sim.requests, 5 * SECOND))

  def test_engaging_under_the_pedal_then_losing_speed_sets_the_lower_speed(self):
    sim = Sim()
    sim.ecm.pedal = 0.
    sim.engage()
    self.assertAlmostEqual(80., sim.ecm.v_set, delta=0.1)
    sim.ecm.pedal = -1.
    sim.run_until(lambda: sim.ecm.v <= 78., 5 * SECOND)
    sim.ecm.pedal = None
    self.assertTrue(sim.run_until(lambda: sim.cruise.state == CruiseState.COAST, SECOND))
    self.assertTrue(sim.until_engaged(3 * SECOND))
    self.assertAlmostEqual(78., sim.ecm.v_set, delta=0.5)

  def test_a_later_press_does_not_set_a_lower_speed(self):
    sim = Sim()
    sim.step()
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.cruise.sw_state == CLU1_SW_SET, 10 * SECOND))
    sim.ecm.pedal = 0.
    self.assertTrue(sim.until_engaged(SECOND))
    sim.ecm.pedal = None
    sim.run(20 * SECOND)
    sim.ecm.v -= 5.
    sim.ecm.pedal = 0.
    sim.run(2 * SECOND)
    sim.ecm.pedal = None
    sim.run(5 * SECOND)
    self.assertEqual([], sim.requests)

  def test_display_follows_taps_at_once(self):
    sim = Sim()
    sim.engage()
    self.assertAlmostEqual(80., some(sim.follow.v_set_display_kph), delta=0.3)
    sim.plan = FollowPlan(True, 77., -0.1, False)
    self.assertTrue(sim.run_until(lambda: sim.follow.estimator.pending, 5 * SECOND))
    self.assertAlmostEqual(80. - STEP, some(sim.follow.v_set_display_kph), delta=0.3)


class TestFollowPlan(unittest.TestCase):
  def test_no_command_means_no_plan(self):
    self.assertFalse(FollowPlan.from_command(None).valid)
    self.assertFalse(FollowPlan.from_command(FollowCommand(0., 0., False)).valid)
    self.assertFalse(FollowPlan.from_command(FollowCommand(float('nan'), 0., False)).valid)

    plan = FollowPlan.from_command(FollowCommand(20., -0.4, True))
    self.assertTrue(plan.valid)
    self.assertAlmostEqual(cluster_from_wheel(72.), plan.v_target_kph)
    self.assertAlmostEqual(-0.4, plan.a_target, places=5)
    self.assertTrue(plan.coast)

  def test_speed_scales_round_trip(self):
    self.assertAlmostEqual(63.2, cluster_from_wheel(wheel_from_cluster(63.2)))


if __name__ == "__main__":
  unittest.main()
