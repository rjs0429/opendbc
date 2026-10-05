#!/usr/bin/env python3
"""Every cruise button frame the car controller sends must pass panda safety, or the ECM never hears it.

Reruns the follow scenarios while feeding panda safety the same vehicle state and checking each CLU1 copy the
controller's Clu1Copier would transmit. While a button is held the powertrain must hear only those copies, one per
cluster frame, and it must hear a release before the next press.
"""
import unittest
from collections import Counter
from unittest import mock

from opendbc.car.avante_md import avantecan
from opendbc.car.avante_md.follow.policy import wheel_from_cluster
from opendbc.car.avante_md.tests import test_follow as follow
from opendbc.car.avante_md.values import CanBus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.safety.tests import common
from opendbc.safety.tests import test_avante_md as panda

FRAME_US = follow.FRAME // 1000
CLU1 = 0x4F0
# one cluster frame at the bus rate: the next frame after the controller lets go carries the release
RELEASE_HEARD_US = 20_000


class SafetyCheckedSim(follow.Sim):
  # frames between messages; 1 means every 10 ms control frame
  TCS5_EVERY, TCS5_COPIES, CLU1_EVERY, CLU2_EVERY = 1, 6, 1, 1

  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.panda = panda.TestAvanteMdSafety("setUp")
    self.panda.setUp()
    self.copier = avantecan.Clu1Copier()
    self.frame = 0
    self.t_us = 0
    self.payload: bytes | None = None
    self.payload_seq = 0
    self.sent = 0
    self.rejected: list[tuple[int, int, int]] = []
    # The powertrain hears the cluster frames panda forwards and the copies it accepts.
    self.op_pressing = False
    self.release_us: int | None = None
    self.heard_per_frame: Counter[int] = Counter()
    # cluster frames heard mid-press, how long a release took to be heard, presses that followed an unheard release
    self.leaked: list[int] = []
    self.release_lags_us: list[int] = []
    self.unheard_releases: list[int] = []

  def _heard(self, pressed: bool) -> None:
    self.heard_per_frame[self.payload_seq] += 1
    if not pressed and self.release_us is not None:
      self.release_lags_us.append(self.t_us - self.release_us)
      self.release_us = None

  def _vehicle_rx(self) -> None:
    p = self.panda
    if self.frame % self.TCS5_EVERY == 0:
      speed = wheel_from_cluster(self.ecm.v) * CV.KPH_TO_MS
      for _ in range(self.TCS5_COPIES):
        p.safety.safety_rx_hook(p._tcs5_msg(speed_kph=speed))
    p.safety.safety_rx_hook(p._tcu1_msg(gear_disp=5))
    p.safety.safety_rx_hook(p._tcu2_msg(gear=1))
    if self.frame % self.CLU2_EVERY == 0:
      p.safety.safety_rx_hook(p._clu2_msg())
    if self.payload is None or self.frame % self.CLU1_EVERY == 0:
      self.payload = bytes(p._clu1_payload())
      self.payload_seq += 1
      if p.safety.safety_fwd_hook(CanBus.CLUSTER, CLU1) == CanBus.VEHICLE:
        if self.op_pressing and self.cruise.transmitting:
          self.leaked.append(self.now)
        self._heard(pressed=False)
      p.safety.safety_rx_hook(common.make_msg(CanBus.CLUSTER, CLU1, 8, self.payload))

  def step(self, long_press=False):
    super().step(long_press)
    # Some scenarios advance the clock without stepping; the bus and the controller keep running meanwhile.
    while self.t_us < self.now // 1000:
      self.frame += 1
      self.t_us += FRAME_US
      self.panda.safety.set_timer(self.t_us)
      if self.op_pressing and not self.cruise.transmitting and self.release_us is None:
        self.release_us = self.t_us
      self._vehicle_rx()
      self._transmit()

  def _transmit(self) -> None:
    tx = self.copier.update(self.payload, self.payload_seq, self.cruise.sw_state, self.cruise.sw_main)
    if tx is None:
      return
    self.sent += 1
    pressed = (tx.dat[0] & 0x07) != 0 or (tx.dat[3] & 0x01) != 0
    if not self.panda.safety.safety_tx_hook(common.make_msg(tx.src, tx.address, len(tx.dat), tx.dat)):
      self.rejected.append((self.now, self.cruise.sw_state, self.cruise.sw_main))
      return
    if pressed and not self.op_pressing and self.release_us is not None:
      self.unheard_releases.append(self.t_us - self.release_us)
      self.release_us = None
    self._heard(pressed)
    self.op_pressing = pressed


class BusRateSim(SafetyCheckedSim):
  """Messages at the rates measured on the car: TCS5 and CLU1 at 50 Hz, CLU2 at 10 Hz."""
  TCS5_EVERY, TCS5_COPIES, CLU1_EVERY, CLU2_EVERY = 2, 1, 2, 10


def assert_heard_as_sent(test: unittest.TestCase, sims: list[SafetyCheckedSim]) -> None:
  test.assertEqual([], [r for sim in sims for r in sim.rejected],
                   "panda safety rejected cruise frames the controller sent (nanos, sw_state, sw_main)")
  test.assertEqual([], [t for sim in sims for t in sim.leaked], "the cluster's frame reached the powertrain mid-press (nanos)")
  test.assertEqual([], [t for sim in sims for t in sim.unheard_releases],
                   "a press followed a release the powertrain never heard (us after the release)")
  test.assertLessEqual(max((lag for sim in sims for lag in sim.release_lags_us), default=0), RELEASE_HEARD_US)
  test.assertLessEqual(max((n for sim in sims for n in sim.heard_per_frame.values()), default=0), 2,
                       "the powertrain heard a cluster frame more than once besides the copy that takes over from it")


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
    self.assertGreater(sim.sent, 0)

  def test_presses_hold_the_cluster_back_until_released(self):
    sim = follow.Sim()
    sim.engage()
    self.assertGreater(len(sim.release_lags_us), 0)


class TestTxContractAtBusRates(unittest.TestCase):
  def test_every_scenario_at_bus_rates(self):
    for scenario in sorted(n for n in dir(follow.TestFollow) if n.startswith("test_")):
      with self.subTest(scenario=scenario):
        sims = self._replay(scenario)
        assert_heard_as_sent(self, sims)
        if scenario in ("test_trim_down", "test_pedal_to_the_engaged_speed_is_set_while_still_pressed",
                        "test_released_pedal_speed_becomes_the_set_speed"):
          self.assertGreater(sum(sim.sent for sim in sims), 0)

  @staticmethod
  def _replay(scenario: str) -> list[SafetyCheckedSim]:
    sims: list[SafetyCheckedSim] = []

    def make(*args, **kwargs):
      sims.append(BusRateSim(*args, **kwargs))
      return sims[-1]

    with mock.patch.object(follow, "Sim", make):
      try:
        getattr(follow.TestFollow(scenario), scenario)()
      except unittest.SkipTest as e:
        raise AssertionError(f"the bus-rate contract replays {scenario}, which is skipped") from e
    return sims


if __name__ == "__main__":
  unittest.main()
