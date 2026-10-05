#!/usr/bin/env python3
"""Every CLU1 copy the cruise buttons produce must pass panda safety, and the powertrain must hear each cluster frame once.

Reruns the follow scenarios through the cruise state machine and the port's copy path (StockFrames, create_clu1) while
feeding panda safety the same vehicle state, also while a prerequisite is lost. openpilot copies every cluster frame,
pressed or not, so after the frame the relay starts on, the powertrain hears each one exactly once, as openpilot's
copy, and hears a release before the next press. test_carcontroller covers how the car controller uses the copy path.
"""
import unittest
from collections import Counter
from unittest import mock

from opendbc.car.avante_md import avantecan
from opendbc.car.avante_md.cruise import CruiseState
from opendbc.car.avante_md.follow.policy import FollowPlan
from opendbc.car.avante_md.follow.policy import wheel_from_cluster
from opendbc.car.avante_md.tests import test_follow as follow
from opendbc.car.avante_md.values import CanBus, CruiseParams, FollowParams
from opendbc.car.common.conversions import Conversions as CV
from opendbc.safety.tests import common
from opendbc.safety.tests import test_avante_md as panda

FRAME_US = follow.FRAME // 1000
CLU1 = 0x4F0
# one cluster frame at the bus rate: the next copy after the controller lets go carries the release
RELEASE_HEARD_US = 20_000
# a lost prerequisite: the vehicle state panda and the host read, and whether the host switches the cruise off at once
LOSSES = {
  'seatbelt': ('seatbelt_unlatched', False),
  'door': ('door_open', False),
  'mdps': ('vsm2_fault', False),
  'parking_brake': ('parking_brake', True),
  'gear_n': ('gear_n', True),
  'esc': ('esc_active', True),
}


class SafetyCheckedSim(follow.Sim):
  # frames between messages; 1 means every 10 ms control frame
  TCS5_EVERY, TCS5_COPIES, CLU1_EVERY, CLU2_EVERY = 1, 6, 1, 1
  CLU1_PHASE = 0

  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.panda = panda.TestAvanteMdSafety("setUp")
    self.panda.setUp()
    # panda's prerequisites are stable before the scenario's first frame
    self.panda._set_prereqs_normal_and_stabilized(0)
    self.panda_offset_us = self.panda._auto_tx_time_us
    self.loss: str | None = None
    # what the bus has shown of a loss so far; once one is set, the host reads it from the same frames panda does
    self.seen: dict[str, bool] = {}
    self.loss_on_bus = False
    self.frames = avantecan.StockFrames()
    self.seq_of: dict[bytes, int] = {}
    self.frame = 0
    self.t_us = 0
    self.payload: bytes | None = None
    self.payload_seq = 0
    self.presses_sent = 0
    self.rejected: list[tuple[int, int, int]] = []
    # The powertrain hears the cluster frames panda forwards and the copies it accepts.
    self.op_pressing = False
    self.release_us: int | None = None
    self.heard_per_frame: Counter[int] = Counter()
    # how long a release took to be heard, presses that followed an unheard release
    self.release_lags_us: list[int] = []
    self.unheard_releases: list[int] = []

  def _heard(self, seq: int, pressed: bool) -> None:
    self.heard_per_frame[seq] += 1
    if not pressed and self.release_us is not None:
      self.release_lags_us.append(self.t_us - self.release_us)
      self.release_us = None

  def lose(self, loss: str | None) -> None:
    self.loss = loss
    self.loss_on_bus = True

  def _lost(self, flag: str) -> bool:
    self.seen[flag] = self.loss is not None and LOSSES[self.loss][0] == flag
    return self.seen[flag]

  def _vehicle_rx(self) -> None:
    p = self.panda
    esc = p._esc_vsm1_msg(torque=100, steer_req=1, ctr_mode=2) if self._lost('esc_active') else p._esc_vsm1_msg()
    for msg in (esc, p._tcs1_msg(), p._esp2_msg(), p._whl_pul_msg(), p._vsm2_msg(def_flag=int(self._lost('vsm2_fault'))),
                p._sas1_msg(), p._mdps1_msg(), p._ems6_msg(main=self.ecm.main, engaged=self.ecm.engaged)):
      p.safety.safety_rx_hook(msg)
    if self.frame % self.TCS5_EVERY == 0:
      speed = wheel_from_cluster(self.ecm.v) * CV.KPH_TO_MS
      for _ in range(self.TCS5_COPIES):
        p.safety.safety_rx_hook(p._tcs5_msg(speed_kph=speed))
    gear_n = self._lost('gear_n')
    p.safety.safety_rx_hook(p._tcu1_msg(gear_disp=6 if gear_n else 5))
    p.safety.safety_rx_hook(p._tcu2_msg(gear=0 if gear_n else 1))
    if self.frame % self.CLU2_EVERY == 0:
      p.safety.safety_rx_hook(p._clu2_msg(door_open=self._lost('door_open'),
                                          seatbelt_unlatched=self._lost('seatbelt_unlatched')))
    if self.payload is None or self.frame % self.CLU1_EVERY == self.CLU1_PHASE:
      self.payload = bytes(p._clu1_payload(parking_brake=self._lost('parking_brake')))
      self.payload_seq += 1
      self.seq_of[self.payload] = self.payload_seq
      if p.safety.safety_fwd_hook(CanBus.SUB, CLU1) == CanBus.MAIN:
        self._heard(self.payload_seq, pressed=False)
      p.safety.safety_rx_hook(common.make_msg(CanBus.SUB, CLU1, 8, self.payload))
      self.frames.add([self.payload])
    if self.loss_on_bus:
      self.precond = not any(self.seen.values())
      self.urgent = any(self.seen.get(flag, False) for flag, urgent in LOSSES.values() if urgent)

  def step(self, long_press=False):
    super().step(long_press)
    # Some scenarios advance the clock without stepping; the bus and the controller keep running meanwhile.
    while self.t_us < self.now // 1000:
      self.frame += 1
      self.t_us += FRAME_US
      self.panda.safety.set_timer(self.panda_offset_us + self.t_us)
      if self.op_pressing and not self.cruise.buttons_pressed and self.release_us is None:
        self.release_us = self.t_us
      self._vehicle_rx()
      self._transmit()

  def _transmit(self) -> None:
    frame = self.frames.take()
    if frame is None:
      return
    tx = avantecan.create_clu1(frame, self.cruise.sw_state, self.cruise.sw_main)
    pressed = (tx.dat[0] & 0x07) != 0 or (tx.dat[3] & 0x01) != 0
    self.presses_sent += pressed
    if not self.panda.safety.safety_tx_hook(common.make_msg(tx.src, tx.address, len(tx.dat), tx.dat)):
      self.rejected.append((self.now, self.cruise.sw_state, self.cruise.sw_main))
      return
    if pressed and self.release_us is not None:
      self.unheard_releases.append(self.t_us - self.release_us)
      self.release_us = None
    self._heard(self.seq_of[frame], pressed)
    self.op_pressing = pressed


class BusRateSim(SafetyCheckedSim):
  """Messages at the rates measured on the car: TCS5 and CLU1 at 50 Hz, CLU2 at 10 Hz."""
  TCS5_EVERY, TCS5_COPIES, CLU1_EVERY, CLU2_EVERY = 2, 1, 2, 10


class BusRateSimOtherPhase(BusRateSim):
  """The cluster frames fall between the control frames of BusRateSim."""
  CLU1_PHASE = 1


def assert_heard_as_sent(test: unittest.TestCase, sims: list[SafetyCheckedSim]) -> None:
  test.assertEqual([], [r for sim in sims for r in sim.rejected],
                   "panda safety rejected CLU1 copies the controller sent (nanos, sw_state, sw_main)")
  test.assertEqual([], [(i, seq) for i, sim in enumerate(sims) for seq in range(1, sim.payload_seq + 1)
                        if sim.heard_per_frame[seq] == 0], "cluster frames the powertrain never heard (sim, frame)")
  # The first frame passes before the copy that starts the relay.
  test.assertEqual([], [(i, seq) for i, sim in enumerate(sims) for seq, n in sim.heard_per_frame.items()
                        if n > 1 and seq != 1], "cluster frames the powertrain heard twice (sim, frame)")
  test.assertEqual([], [t for sim in sims for t in sim.unheard_releases],
                   "a press followed a release the powertrain never heard (us after the release)")
  test.assertLessEqual(max((lag for sim in sims for lag in sim.release_lags_us), default=0), RELEASE_HEARD_US)


class TestTxContract(follow.TestFollow):
  def setUp(self):
    self.sims: list[SafetyCheckedSim] = []
    sims = self.sims

    class TrackedSim(SafetyCheckedSim):
      def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        sims.append(self)

    patcher = mock.patch.object(follow, "Sim", TrackedSim)
    patcher.start()
    self.addCleanup(patcher.stop)

  def tearDown(self):
    assert_heard_as_sent(self, self.sims)

  def test_engagement_frames_reach_the_ecm(self):
    sim = follow.Sim()
    sim.engage()
    self.assertTrue(sim.ecm.engaged)
    self.assertGreater(sim.presses_sent, 0)

  def test_releases_are_heard_between_presses(self):
    sim = follow.Sim()
    sim.engage()
    self.assertGreater(len(sim.release_lags_us), 0)


class TestTxContractThroughLosses(unittest.TestCase):
  """A lost prerequisite reaches panda and the host from the same frames: a brief one keeps the cruise, a lasting or
  urgent one switches it off, and every button pressed meanwhile passes panda."""
  SIMS = (SafetyCheckedSim, BusRateSim, BusRateSimOtherPhase)

  def _engaged(self, sim_class):
    sim = sim_class()
    sim.engage()
    self.assertTrue(sim.ecm.engaged)
    return sim

  def test_brief_loss_keeps_the_cruise(self):
    for sim_class in self.SIMS:
      for loss in ('seatbelt', 'door', 'mdps'):
        with self.subTest(sim=sim_class.__name__, loss=loss):
          sim = self._engaged(sim_class)
          sim.lose(loss)
          sim.run(follow.SECOND)
          sim.lose(None)
          sim.run(3 * follow.SECOND)
          self.assertTrue(sim.ecm.engaged)
          self.assertTrue(sim.cruise.armed)
          assert_heard_as_sent(self, [sim])

  def test_lasting_loss_switches_the_cruise_off(self):
    for sim_class in self.SIMS:
      for loss in ('seatbelt', 'door', 'mdps'):
        with self.subTest(sim=sim_class.__name__, loss=loss):
          sim = self._engaged(sim_class)
          sim.lose(loss)
          sim.run(CruiseParams.PRECOND_GRACE_NANOS - 2 * follow.FRAME)
          self.assertTrue(sim.ecm.engaged)
          self.assertTrue(sim.run_until(lambda sim=sim: not sim.ecm.engaged, follow.SECOND))
          self.assertTrue(sim.run_until(lambda sim=sim: not sim.ecm.main, follow.SECOND))
          sim.lose(None)
          sim.run(10 * follow.SECOND)
          self.assertFalse(sim.ecm.main)
          self.assertFalse(sim.cruise.armed)
          assert_heard_as_sent(self, [sim])

  def test_urgent_loss_switches_the_cruise_off_at_once(self):
    for sim_class in self.SIMS:
      for loss in ('parking_brake', 'gear_n', 'esc'):
        with self.subTest(sim=sim_class.__name__, loss=loss):
          sim = self._engaged(sim_class)
          sim.lose(loss)
          self.assertTrue(sim.run_until(lambda sim=sim: not sim.ecm.main, follow.SECOND // 2))
          assert_heard_as_sent(self, [sim])

  def test_flickering_loss_adds_up(self):
    for sim_class in self.SIMS:
      with self.subTest(sim=sim_class.__name__):
        sim = self._engaged(sim_class)
        start = sim.now

        def flicker(sim=sim, start=start):
          # 1.9 s lost, 0.1 s back, over and over
          sim.lose('seatbelt' if (sim.now - start) % (2 * follow.SECOND) < 19 * follow.SECOND // 10 else None)
          return not sim.ecm.main
        self.assertTrue(sim.run_until(flicker, 4 * follow.SECOND))
        assert_heard_as_sent(self, [sim])

  def test_lead_coast_passes_during_a_brief_loss(self):
    for sim_class in self.SIMS:
      with self.subTest(sim=sim_class.__name__):
        sim = self._engaged(sim_class)
        sim.lose('seatbelt')
        sim.plan = FollowPlan(True, 70., -0.5, True)
        self.assertTrue(sim.run_until(lambda sim=sim: not sim.ecm.engaged, follow.SECOND))
        self.assertTrue(sim.ecm.main)
        self.assertTrue(sim.cruise.armed)
        assert_heard_as_sent(self, [sim])

  def test_set_waits_for_panda_after_a_brief_loss(self):
    for sim_class in self.SIMS:
      with self.subTest(sim=sim_class.__name__):
        sim = self._engaged(sim_class)
        sim.plan = FollowPlan(True, 70., -0.5, True)
        self.assertTrue(sim.run_until(lambda sim=sim: sim.cruise.state == CruiseState.COAST, 2 * follow.SECOND))
        sim.plan = FollowPlan(True, 80., 0., False)
        sim.lose('door')
        sim.run(3 * follow.SECOND // 10)
        sim.lose(None)
        self.assertTrue(sim.until_engaged(5 * follow.SECOND))
        assert_heard_as_sent(self, [sim])

  def test_recapture_due_during_a_loss_waits_for_panda(self):
    for sim_class in self.SIMS:
      with self.subTest(sim=sim_class.__name__):
        sim = self._engaged(sim_class)
        sim.plan = FollowPlan(True, 70., -0.5, True)
        self.assertTrue(sim.run_until(lambda sim=sim: sim.cruise.state == CruiseState.COAST, 2 * follow.SECOND))
        sim.run(2 * follow.SECOND)
        sim.ecm.v = 70.
        sim.lose('door')
        sim.run(follow.SECOND // 5)
        sim.plan = FollowPlan(True, 80., 0., False)
        sim.run(follow.SECOND // 5)
        back = sim.now
        sim.lose(None)
        self.assertTrue(sim.until_engaged(5 * follow.SECOND))
        first_set = next(t for t, kind in sim.presses if kind == 'SET' and t > back)
        self.assertGreaterEqual(first_set - back, CruiseParams.PRECOND_STABLE_NANOS)
        assert_heard_as_sent(self, [sim])

  def test_trim_due_during_a_loss_waits_for_panda(self):
    for sim_class in self.SIMS:
      with self.subTest(sim=sim_class.__name__):
        sim = self._engaged(sim_class)
        sim.plan = FollowPlan(True, 74., -0.1, False)
        sim.lose('door')
        sim.run(FollowParams.TARGET_HOLD_NANOS - 5 * follow.FRAME)  # the trim falls due just after the loss
        back = sim.now
        sim.lose(None)
        sim.run(2 * follow.SECOND)
        trims = [t for t, kind in sim.presses if kind == 'SET' and t > back]
        self.assertTrue(trims)
        self.assertGreaterEqual(trims[0] - back, CruiseParams.PRECOND_STABLE_NANOS)
        assert_heard_as_sent(self, [sim])

  def test_engagement_right_after_a_loss_waits_for_panda(self):
    for sim_class in self.SIMS:
      with self.subTest(sim=sim_class.__name__):
        sim = sim_class()
        sim.run(follow.SECOND)
        sim.lose('door')
        sim.run(3 * follow.SECOND // 10)
        sim.lose(None)
        self.assertTrue(sim.run_until(lambda sim=sim: sim.cruise.precond_ok, follow.SECOND))
        sim.step(long_press=True)
        self.assertTrue(sim.until_engaged(10 * follow.SECOND))
        assert_heard_as_sent(self, [sim])

  def test_loss_during_the_main_on_press_presses_no_more_main(self):
    for sim_class in self.SIMS:
      for loss in (12 * follow.SECOND // 10, CruiseParams.PRECOND_GRACE_NANOS + follow.SECOND):
        with self.subTest(sim=sim_class.__name__, loss=loss):
          sim = sim_class()
          sim.step()
          sim.step(long_press=True)
          self.assertTrue(sim.run_until(lambda sim=sim: sim.cruise.sw_main, follow.SECOND))
          sim.lose('seatbelt')
          sim.run(loss)
          back = sim.now
          sim.lose(None)
          sim.run(5 * follow.SECOND)
          self.assertEqual([], sim.presses_after(back))
          self.assertFalse(sim.ecm.main)
          self.assertLessEqual(len(sim.rejected), 1)  # the copy already on its way when panda saw the loss


class TestTxContractAtBusRates(unittest.TestCase):
  def test_every_scenario_at_bus_rates(self):
    for sim_class in (BusRateSim, BusRateSimOtherPhase):
      for scenario in sorted(n for n in dir(follow.TestFollow) if n.startswith("test_")):
        with self.subTest(sim=sim_class.__name__, scenario=scenario):
          sims = self._replay(sim_class, scenario)
          assert_heard_as_sent(self, sims)
          if scenario in ("test_trim_down", "test_pedal_to_the_engaged_speed_is_set_while_still_pressed",
                          "test_released_pedal_speed_becomes_the_set_speed"):
            self.assertGreater(sum(sim.presses_sent for sim in sims), 0)

  @staticmethod
  def _replay(sim_class: type[SafetyCheckedSim], scenario: str) -> list[SafetyCheckedSim]:
    sims: list[SafetyCheckedSim] = []

    def make(*args, **kwargs):
      sims.append(sim_class(*args, **kwargs))
      return sims[-1]

    with mock.patch.object(follow, "Sim", make):
      try:
        getattr(follow.TestFollow(scenario), scenario)()
      except unittest.SkipTest as e:
        raise AssertionError(f"the bus-rate contract replays {scenario}, which is skipped") from e
    return sims


if __name__ == "__main__":
  unittest.main()
