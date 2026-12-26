#!/usr/bin/env python3
import re
import unittest
from pathlib import Path

from opendbc.car.avante_md.avantecan import CLU1, CLU1_SW_CANCEL, CLU1_SW_SET, StockFrames, create_clu1
from opendbc.car.avante_md.carstate import EcoLongPress
from opendbc.car.avante_md.cruise import ButtonRequest, CruiseState, CruiseStateMachine
from opendbc.car.avante_md.values import CanBus, CruiseParams

FRAME = 10_000_000
CLUSTER_FRAME = 20_000_000
SAFETY_HEADER = (Path(__file__).resolve().parents[3] / "safety" / "modes" / "avante_md.h").read_text()


def panda_nanos(name: str) -> int:
  return 1000 * int(re.search(rf"#define {name}\s+(\d+)U", SAFETY_HEADER)[1])


# panda counts pressed copies closer together than this as one press
RELEASE_FLOOR = panda_nanos("AVANTE_MD_CLU1_RELEASE_US")
LAMP_LATENCY = 100_000_000
SECOND_NANOS = 1_000_000_000
# panda passes MAIN on and SET once the prerequisites have held this long
STABLE = CruiseParams.PRECOND_STABLE_NANOS
MAIN_FAULT_BUDGET = CruiseParams.MAX_PRESS_ATTEMPTS * (CruiseParams.MAIN_PRESS_NANOS +
                                                       CruiseParams.MAIN_SETTLE_NANOS + 2 * FRAME)


class FakeEcm:
  """Minimal model of the measured ECM behavior: CruiseSwMain is an edge toggle, SwState 2 sets, SwState 4 cancels."""

  def __init__(self, main=False, set_=False, main_responds=True, set_responds=True):
    self.main = main
    self.set = set_
    self.main_responds = main_responds
    self.set_responds = set_responds
    self._main_since = None
    self._main_toggled = False
    self._set_since = None

  def update(self, now, sw_main, sw_state):
    if sw_main:
      if self._main_since is None:
        self._main_since = now
      elif self.main_responds and not self._main_toggled and now - self._main_since >= LAMP_LATENCY:
        self.main = not self.main
        self._main_toggled = True
        if not self.main:
          self.set = False
    else:
      self._main_since = None
      self._main_toggled = False

    if sw_state == CLU1_SW_SET and self.main:
      if self._set_since is None:
        self._set_since = now
      elif self.set_responds and now - self._set_since >= LAMP_LATENCY:
        self.set = True
    else:
      self._set_since = None

    if sw_state == CLU1_SW_CANCEL:
      self.set = False

  def lamps(self, now):
    return self.main, self.set


class LaggingEcm(FakeEcm):
  """Shows its lamps late, so a second MAIN edge can land before the first one shows."""
  LAG = 300_000_000

  def __init__(self, **kwargs):
    super().__init__(**kwargs)
    self.main_edges = 0
    self._shown = [(0, self.main, self.set)]

  def update(self, now, sw_main, sw_state):
    main = self.main
    super().update(now, sw_main, sw_state)
    self.main_edges += self.main != main
    self._shown.append((now, self.main, self.set))

  def lamps(self, now):
    return next(((m, s) for t, m, s in reversed(self._shown) if t <= now - self.LAG), self._shown[0][1:])


class Sim:
  def __init__(self, ecm=None, v_kph=60.):
    self.sm = CruiseStateMachine()
    self.ecm = ecm if ecm is not None else FakeEcm()
    self.now = 0
    self.v = v_kph
    self.precond = True
    self.urgent = False
    self.lamps_valid = True
    self.clu1_fresh = True
    self.brake: bool | None = None
    self.request = ButtonRequest.NONE

  def step(self, long_press=False):
    self.now += FRAME
    self.ecm.update(self.now, self.sm.sw_main, self.sm.sw_state)
    lamp_main, lamp_set = self.ecm.lamps(self.now)
    following = self.request != ButtonRequest.NONE
    self.sm.update(self.now, long_press, self.lamps_valid, lamp_main, lamp_set, self.v, self.precond, self.clu1_fresh,
                   brake=self.brake, follow_active=following, request=self.request,
                   coast_requested=self.request == ButtonRequest.CANCEL, urgent=self.urgent)
    return self.sm.state

  def run_until(self, predicate, limit):
    end = self.now + limit
    while self.now < end:
      self.step()
      if predicate():
        return True
    return False

  def run(self, nanos, long_press=False):
    end = self.now + nanos
    while self.now < end:
      self.step(long_press=long_press)
      long_press = False
    return self.sm.state

  def engage(self):
    self.run(STABLE)                      # leave INIT
    self.step(long_press=True)
    self.run(5 * LAMP_LATENCY + CruiseParams.SET_READY_DWELL_NANOS + CruiseParams.GAP_NANOS)
    return self.sm.state


class TestEcoLongPress(unittest.TestCase):
  def setUp(self):
    self.det = EcoLongPress(CruiseParams.HOLD_NANOS)
    self.now = 0

  def _hold(self, nanos, level=1):
    fired = False
    end = self.now + nanos
    while self.now < end:
      self.now += FRAME
      fired |= self.det.update(level, self.now)
    return fired

  def test_short_press_does_not_fire(self):
    self._hold(FRAME * EcoLongPress.DEBOUNCE_FRAMES, 0)
    self.assertFalse(self._hold(500_000_000))
    self.assertFalse(self.det.consumed)

  def test_long_press_fires_once_and_consumes_the_press(self):
    self._hold(FRAME * EcoLongPress.DEBOUNCE_FRAMES, 0)
    self.assertTrue(self._hold(CruiseParams.HOLD_NANOS + 5 * FRAME))
    self.assertTrue(self.det.consumed)

    # still held: no second trigger
    self.assertFalse(self._hold(CruiseParams.HOLD_NANOS))
    self.assertTrue(self.det.consumed)

    # released: the press stops shadowing the steering toggle
    self._hold(FRAME * (EcoLongPress.DEBOUNCE_FRAMES + 1), 0)
    self.assertFalse(self.det.consumed)

  def test_release_voids_the_hold_window(self):
    self._hold(FRAME * EcoLongPress.DEBOUNCE_FRAMES, 0)
    self.assertFalse(self._hold(CruiseParams.HOLD_NANOS - 200_000_000))
    self._hold(FRAME * EcoLongPress.DEBOUNCE_FRAMES, 0)
    self.assertFalse(self._hold(CruiseParams.HOLD_NANOS - 200_000_000))

  def test_hold_exceeds_steering_double_click_window(self):
    from opendbc.car.avante_md.carstate import MomentaryButtonDoubleClick
    self.assertGreater(CruiseParams.HOLD_NANOS / 1e9, MomentaryButtonDoubleClick.DOUBLE_CLICK_INTERVAL)


class TestCruiseStateMachine(unittest.TestCase):
  def test_init_syncs_from_lamps(self):
    for main, set_, expected in ((False, False, CruiseState.IDLE),
                                 (True, False, CruiseState.PRESS_MAIN_OFF),
                                 (True, True, CruiseState.ACTIVE)):
      sim = Sim(FakeEcm(main=main, set_=set_))
      self.assertEqual(expected, sim.run(FRAME))

  def test_long_press_engages_main_then_set(self):
    sim = Sim()
    self.assertEqual(CruiseState.ACTIVE, sim.engage())
    self.assertTrue(sim.ecm.main)
    self.assertTrue(sim.ecm.set)
    self.assertFalse(sim.sm.buttons_pressed)

  def test_long_press_does_not_engage_when_engaging_is_off(self):
    sim = Sim()
    sim.sm.allow_engage = False
    self.assertEqual(CruiseState.IDLE, sim.engage())
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.sm.buttons_pressed)

  def test_engaged_cruise_still_switches_off_when_engaging_is_off(self):
    sim = Sim()
    sim.engage()
    sim.sm.allow_engage = False
    sim.step(long_press=True)
    self.assertEqual(CruiseState.IDLE, sim.run(5 * LAMP_LATENCY))
    self.assertFalse(sim.ecm.main)

  def test_long_press_while_active_returns_to_idle(self):
    sim = Sim()
    sim.engage()
    sim.step(long_press=True)
    self.assertEqual(CruiseState.IDLE, sim.run(5 * LAMP_LATENCY))
    self.assertFalse(sim.ecm.main)
    self.assertFalse(sim.ecm.set)

  def test_set_lamp_drop_turns_main_off(self):
    sim = Sim()
    sim.engage()
    sim.ecm.set = False  # brake, sub-40 km/h or ECM cut
    self.assertEqual(CruiseState.PRESS_MAIN_OFF, sim.step())
    self.assertEqual(CruiseState.IDLE, sim.run(5 * LAMP_LATENCY))
    self.assertFalse(sim.ecm.main)

  def test_no_reset_without_a_new_long_press(self):
    sim = Sim()
    sim.engage()
    sim.ecm.set = False
    sim.run(5 * LAMP_LATENCY)
    self.assertEqual(CruiseState.IDLE, sim.run(10 * CruiseParams.SET_READY_TIMEOUT_NANOS))
    self.assertFalse(sim.ecm.main)

  def test_set_is_not_retapped_once_engaged(self):
    sim = Sim()
    sim.engage()
    for _ in range(500):
      self.assertNotEqual(CLU1_SW_SET, sim.sm.sw_state)
      sim.step()

  def test_externally_set_cruise_is_adopted_without_pressing(self):
    sim = Sim(v_kph=0.)
    sim.run(STABLE)
    sim.step(long_press=True)
    sim.run(5 * LAMP_LATENCY)
    self.assertEqual(CruiseState.WAIT_SET_READY, sim.sm.state)

    sim.ecm.set = True
    self.assertEqual(CruiseState.ACTIVE, sim.step())
    self.assertFalse(sim.sm.buttons_pressed)

  def test_main_lamp_loss_while_setting_returns_to_idle(self):
    sim = Sim(FakeEcm(set_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)
    sim.run(5 * LAMP_LATENCY + CruiseParams.SET_READY_DWELL_NANOS + CruiseParams.GAP_NANOS)
    self.assertEqual(CruiseState.PRESS_SET, sim.sm.state)

    sim.ecm.main = False
    self.assertEqual(CruiseState.IDLE, sim.step())
    self.assertFalse(sim.sm.buttons_pressed)

  def test_speed_below_minimum_blocks_set(self):
    sim = Sim(v_kph=CruiseParams.SET_SPEED_MIN_KPH - 1.)
    sim.run(STABLE)
    sim.step(long_press=True)
    self.assertEqual(CruiseState.WAIT_SET_READY, sim.run(5 * LAMP_LATENCY))
    self.assertTrue(sim.ecm.main)
    self.assertFalse(sim.ecm.set)

    sim.v = CruiseParams.SET_SPEED_MIN_KPH
    self.assertEqual(CruiseState.ACTIVE, sim.run(5 * LAMP_LATENCY + CruiseParams.SET_READY_DWELL_NANOS))

  def test_speed_above_maximum_blocks_set(self):
    sim = Sim(v_kph=CruiseParams.SET_SPEED_MAX_KPH + 1.)
    sim.run(STABLE)
    sim.step(long_press=True)
    self.assertEqual(CruiseState.WAIT_SET_READY, sim.run(5 * LAMP_LATENCY))
    self.assertFalse(sim.ecm.set)

  def test_set_ready_timeout_reverts_main(self):
    sim = Sim(v_kph=0.)
    sim.run(STABLE)
    sim.step(long_press=True)
    sim.run(5 * LAMP_LATENCY)
    self.assertTrue(sim.ecm.main)

    self.assertEqual(CruiseState.IDLE, sim.run(CruiseParams.SET_READY_TIMEOUT_NANOS + 5 * LAMP_LATENCY))
    self.assertFalse(sim.ecm.main)

  def test_brake_calls_an_engagement_off(self):
    cases = {
      "MAIN on its way": (60., lambda sim: sim.ecm.main_edges == 1),
      "waiting for the speed": (0., lambda sim: sim.sm.state == CruiseState.WAIT_SET_READY),
      "SET on its way": (60., lambda sim: sim.sm.state == CruiseState.PRESS_SET),
    }
    for name, (v_kph, reached) in cases.items():
      with self.subTest(name):
        sim = Sim(LaggingEcm(), v_kph=v_kph)
        sim.run(STABLE)
        sim.step(long_press=True)
        while not reached(sim):
          sim.step()
        sim.brake = True
        sim.run(5 * FRAME)
        sim.brake = False
        sim.v = 60.
        self.assertEqual(CruiseState.IDLE, sim.run(5 * SECOND_NANOS))
        self.assertFalse(sim.ecm.main)

  def test_long_press_with_the_brake_down_presses_nothing(self):
    sim = Sim()
    sim.run(STABLE)
    sim.brake = True
    sim.step(long_press=True)
    for _ in range(100):
      sim.step()
      self.assertFalse(sim.sm.buttons_pressed)
    self.assertEqual(CruiseState.IDLE, sim.sm.state)

  def test_main_press_without_lamp_faults_after_retries(self):
    sim = Sim(FakeEcm(main_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)
    budget = MAIN_FAULT_BUDGET
    self.assertEqual(CruiseState.FAULT, sim.run(budget + FRAME))
    self.assertFalse(sim.sm.buttons_pressed)

  def test_set_press_without_lamp_faults_after_retries(self):
    sim = Sim(FakeEcm(set_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)
    budget = CruiseParams.MAX_PRESS_ATTEMPTS * (CruiseParams.SET_PRESS_NANOS + CruiseParams.SET_SETTLE_NANOS +
                                                CruiseParams.GAP_NANOS + CruiseParams.SET_READY_DWELL_NANOS)
    self.assertEqual(CruiseState.FAULT, sim.run(budget + 5 * LAMP_LATENCY))

  def test_fault_is_cleared_by_a_new_long_press(self):
    sim = Sim(FakeEcm(main_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)
    budget = MAIN_FAULT_BUDGET
    self.assertEqual(CruiseState.FAULT, sim.run(budget + FRAME))

    sim.ecm.main_responds = True
    self.assertEqual(CruiseState.IDLE, sim.step(long_press=True))

  def test_fault_survives_signal_loss(self):
    sim = Sim(FakeEcm(main_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)
    budget = MAIN_FAULT_BUDGET
    sim.run(budget + FRAME)

    sim.lamps_valid = False
    self.assertEqual(CruiseState.FAULT, sim.run(10 * FRAME))

  def test_short_loss_keeps_the_cruise_and_presses_nothing(self):
    sim = Sim()
    sim.engage()

    sim.precond = False
    self.assertEqual(CruiseState.ACTIVE, sim.run(CruiseParams.PRECOND_GRACE_NANOS - 2 * FRAME))
    self.assertFalse(sim.sm.buttons_pressed)

    sim.precond = True
    self.assertEqual(CruiseState.ACTIVE, sim.step())
    self.assertTrue(sim.sm.armed)

  def test_stale_clu1_releases_the_buttons(self):
    sim = Sim(FakeEcm(main_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)
    sim.run(3 * FRAME)
    self.assertTrue(sim.sm.buttons_pressed)

    sim.clu1_fresh = False
    sim.step()
    self.assertFalse(sim.sm.buttons_pressed)

  def test_main_press_is_released_between_attempts(self):
    sim = Sim(FakeEcm(main_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)

    pressed = []
    for _ in range(int((CruiseParams.MAIN_PRESS_NANOS + CruiseParams.MAIN_SETTLE_NANOS) / FRAME) + 2):
      sim.step()
      pressed.append(sim.sm.sw_main)
    assert 1 in pressed
    assert 0 in pressed[-5:]

  def test_main_press_released_as_soon_as_the_lamp_answers(self):
    sim = Sim()
    sim.run(STABLE)
    sim.step(long_press=True)
    while sim.sm.state == CruiseState.PRESS_MAIN_ON:
      sim.step()
    self.assertEqual(0, sim.sm.sw_main)
    self.assertLess(sim.now, CruiseParams.MAIN_PRESS_NANOS + CruiseParams.MAIN_SETTLE_NANOS)

  def test_long_press_ends_an_engagement_the_ecm_does_not_answer(self):
    sim = Sim(FakeEcm(main_responds=False))
    sim.run(STABLE)
    sim.step(long_press=True)
    sim.run(3 * FRAME)
    sim.step(long_press=True)
    self.assertFalse(sim.run_until(lambda: sim.sm.buttons_pressed, MAIN_FAULT_BUDGET))
    self.assertEqual(CruiseState.IDLE, sim.sm.state)

  def test_a_short_lamp_loss_resumes_what_was_under_way(self):
    for name, v_kph, cancel_works, request, state in (
        ("waiting for the speed", 0., True, ButtonRequest.NONE, CruiseState.WAIT_SET_READY),
        ("coasting", 60., True, ButtonRequest.CANCEL, CruiseState.COAST),
        ("coasting with MAIN off", 60., False, ButtonRequest.CANCEL, CruiseState.COAST)):
      with self.subTest(name):
        sim = Sim(v_kph=v_kph)
        sim.brake = False
        sim.engage()
        sim.sm._cancel_unsupported_since = None if cancel_works else sim.now
        sim.request = request
        sim.run(5 * LAMP_LATENCY)
        self.assertEqual(state, sim.sm.state)
        sim.lamps_valid = False
        self.assertEqual(CruiseState.INIT, sim.step())
        sim.lamps_valid = True
        self.assertEqual(state, sim.step())

  def test_a_short_lamp_loss_does_not_stop_a_switch_off(self):
    for precond in (True, False):
      with self.subTest(precond=precond):
        sim = Sim()
        sim.engage()
        sim.precond = precond
        sim.step(long_press=True)
        sim.step()
        self.assertTrue(sim.sm.buttons_pressed)
        sim.lamps_valid = False
        sim.step()
        sim.lamps_valid = True
        self.assertEqual(CruiseState.IDLE, sim.run(3 * SECOND_NANOS))
        self.assertFalse(sim.ecm.main)

  def test_release_outlasts_the_panda_press_end_by_a_cluster_frame(self):
    self.assertGreaterEqual(CruiseParams.RELEASE_NANOS, RELEASE_FLOOR + CLUSTER_FRAME)

  def test_presses_wait_out_the_panda_stabilization(self):
    self.assertGreaterEqual(CruiseParams.PRECOND_STABLE_NANOS, panda_nanos("AVANTE_MD_STABILIZE_US") + FRAME)

  def test_blip_right_after_main_went_on_keeps_the_engagement(self):
    sim = Sim(LaggingEcm())
    sim.run(STABLE)
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.ecm.main_edges == 1, CruiseParams.MAIN_PRESS_NANOS))
    sim.precond = False
    sim.step()
    sim.precond = True
    self.assertEqual(CruiseState.ACTIVE, sim.run(5 * LaggingEcm.LAG + 5 * LAMP_LATENCY + CruiseParams.GAP_NANOS +
                                                 CruiseParams.SET_READY_DWELL_NANOS))
    self.assertEqual(1, sim.ecm.main_edges)

  def test_urgent_loss_right_after_main_went_on_switches_it_back_off(self):
    sim = Sim(LaggingEcm())
    sim.run(STABLE)
    sim.step(long_press=True)
    self.assertTrue(sim.run_until(lambda: sim.ecm.main_edges == 1, CruiseParams.MAIN_PRESS_NANOS))
    sim.precond, sim.urgent = False, True
    sim.run(5 * SECOND_NANOS)
    self.assertFalse(sim.ecm.main)
    self.assertEqual(2, sim.ecm.main_edges)

  def test_lasting_loss_during_a_main_off_coast_keeps_one_edge(self):
    sim = Sim(LaggingEcm(main=True, set_=True))
    sim.run(STABLE)
    self.assertEqual(CruiseState.ACTIVE, sim.sm.state)
    sim.sm._cancel_unsupported_since = sim.now  # a lead coast switches MAIN off instead of canceling
    sim.precond = False
    sim.run(CruiseParams.PRECOND_GRACE_NANOS - 20 * FRAME)
    sim.request = ButtonRequest.CANCEL  # the loss lasts once the ECM took this MAIN edge, before its lamp shows it
    sim.run(20 * FRAME + CruiseParams.MAIN_PRESS_NANOS + CruiseParams.MAIN_SETTLE_NANOS)
    self.assertEqual(1, sim.ecm.main_edges)
    self.assertFalse(sim.ecm.main)

  def test_next_press_waits_for_the_release_to_be_heard(self):
    sim = Sim(v_kph=0.)
    sim.run(STABLE)
    sim.step(long_press=True)
    while sim.sm.state == CruiseState.PRESS_MAIN_ON:
      sim.step()
    released = sim.now
    sim.step(long_press=True)  # asks for off as soon as MAIN is on
    while not sim.sm.buttons_pressed:
      sim.step()
    self.assertEqual(CruiseState.PRESS_MAIN_OFF, sim.sm.state)
    self.assertGreaterEqual(sim.now - released, RELEASE_FLOOR)
    sim.run(5 * LAMP_LATENCY)
    self.assertFalse(sim.ecm.main)

  def test_off_request_while_main_is_pressed_on_lets_go_for_the_lamp_to_decide(self):
    sim = Sim()
    sim.run(STABLE)
    sim.step(long_press=True)
    sim.step()
    self.assertTrue(sim.sm.buttons_pressed)
    sim.step(long_press=True)
    self.assertFalse(sim.sm.buttons_pressed)
    self.assertEqual(CruiseState.IDLE, sim.run(CruiseParams.MAIN_SETTLE_NANOS + FRAME))
    sim.run(5 * LAMP_LATENCY)
    self.assertFalse(sim.ecm.main)

  def test_tap_cut_by_quiet_lamps_still_reaches_the_estimator(self):
    sm = CruiseStateMachine()
    now = FRAME
    sm.update(now, False, True, True, True, 80., True, True)
    while now < FRAME + CruiseParams.PRECOND_STABLE_NANOS:
      now += FRAME
      sm.update(now, False, True, True, True, 80., True, True)
    now += FRAME
    sm.update(now, False, True, True, True, 80., True, True, request=ButtonRequest.DECEL)
    self.assertEqual(CruiseState.TAP, sm.state)
    self.assertIsNone(sm.tap_event)
    now += FRAME
    sm.update(now, False, False, True, True, 80., True, True)
    self.assertEqual(CruiseState.INIT, sm.state)
    self.assertEqual(-1, sm.tap_event)
    self.assertFalse(sm.buttons_pressed)

  def test_tap_after_an_interrupted_tap_waits_for_the_release(self):
    sm = CruiseStateMachine()
    now = FRAME

    def update(precond=True, request=ButtonRequest.NONE):
      sm.update(now, False, True, True, True, 80., precond, True, request=request)

    update()
    self.assertEqual(CruiseState.ACTIVE, sm.state)
    while now < FRAME + CruiseParams.PRECOND_STABLE_NANOS:  # panda takes SET once the prerequisites have held this long
      now += FRAME
      update()
    now += FRAME
    update(request=ButtonRequest.DECEL)
    self.assertEqual(CLU1_SW_SET, sm.sw_state)
    now += FRAME
    update(precond=False)  # a one-frame precondition blip cuts the tap short
    released = now
    self.assertFalse(sm.buttons_pressed)
    self.assertEqual(-1, sm.tap_event)  # the cut tap may have counted; the estimator weighs the engine's answer
    pressed = None
    while pressed is None and now - released < 200 * FRAME:
      now += FRAME
      update(request=ButtonRequest.DECEL)
      if sm.buttons_pressed:
        pressed = now
    self.assertIsNotNone(pressed)
    self.assertGreaterEqual(pressed - released, RELEASE_FLOOR)


class TestStockFrames(unittest.TestCase):
  def test_frames_are_taken_once_oldest_first(self):
    frames = StockFrames()
    frames.add([b"1", b"2"])
    self.assertEqual([b"1", b"2", None], [frames.take() for _ in range(3)])

  def test_a_frame_waiting_behind_two_is_dropped(self):
    frames = StockFrames()
    frames.add([b"1", b"2", b"3"])
    self.assertEqual([b"2", b"3", None], [frames.take() for _ in range(3)])


class TestCreateClu1(unittest.TestCase):
  GENUINE = bytes([0x85, 0x78, 0x3B, 0xFA, 0x11, 0x22, 0x33, 0x44])

  def test_only_cruise_bits_change(self):
    msg = create_clu1(self.GENUINE, CLU1_SW_SET, 1)
    self.assertEqual(CLU1, msg.address)
    self.assertEqual(CanBus.MAIN, msg.src)

    self.assertEqual(CLU1_SW_SET, msg.dat[0] & 0x07)
    self.assertEqual(1, msg.dat[3] & 0x01)
    self.assertEqual(self.GENUINE[0] & ~0x07, msg.dat[0] & ~0x07)
    self.assertEqual(self.GENUINE[3] & ~0x01, msg.dat[3] & ~0x01)
    self.assertEqual(self.GENUINE[1:3], msg.dat[1:3])
    self.assertEqual(self.GENUINE[4:], msg.dat[4:])

  def test_released_frame_matches_the_genuine_one(self):
    genuine = bytes([0x80, 0x78, 0x3B, 0x00, 0x11, 0x22, 0x33, 0x44])
    self.assertEqual(genuine, create_clu1(genuine, 0, 0).dat)


if __name__ == "__main__":
  unittest.main()
