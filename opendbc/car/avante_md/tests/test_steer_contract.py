#!/usr/bin/env python3
"""Every VSM1 copy the car controller sends must pass panda safety, also while the driver turns against full torque
and while steering is withheld."""
import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.avante_md.carcontroller import AVANTE_CONTROL_READY_STABILIZE_NANOS, CarController
from opendbc.car.avante_md.interface import CarInterface
from opendbc.car.avante_md.tests.test_carcontroller import FakeCarState
from opendbc.car.avante_md.tests.test_cruise import panda_nanos
from opendbc.car.avante_md.values import CAR
from opendbc.safety.tests import common
from opendbc.safety.tests import test_avante_md as panda

FRAME_US = 10_000


class TestSteerContract(unittest.TestCase):
  def _rejected_frames(self, sign: int, withheld: tuple[range, ...] = ()) -> list[int]:
    p = panda.TestAvanteMdSafety("setUp")
    p.setUp()
    p._set_prereqs_normal_and_stabilized(0)
    CP = CarInterface.get_params(CAR.AVANTE_MD_2012, gen_empty_fingerprint(), [], False, False, False)
    controller = CarController({}, CP)
    CC = structs.CarControl.new_message()
    CC.enabled = True
    CC.actuators.torque = float(sign)
    CS = FakeCarState()
    rejected = []
    t_us = p._auto_tx_time_us
    for frame in range(300):
      t_us += FRAME_US
      p.safety.set_timer(t_us)
      # full torque by frame 100; the driver then grabs the wheel against it within 50 ms and lets go at frame 200
      driver = -sign * min(600, (frame - 100) * 120) if 100 <= frame < 200 else 0
      CC.latActive = not any(frame in r for r in withheld)
      p._last_driver_torque = driver
      CS.out.steeringTorque = driver
      p._set_prereqs_normal(skip="VSM1")
      esc = p._esc_vsm1_msg()
      p.safety.safety_rx_hook(esc)
      CS.vsm1_rx_raw = bytes(esc.data[i] for i in range(8))
      CS.vsm1_new_frames = [CS.vsm1_rx_raw]
      CS.vsm1_rx_nanos = t_us * 1000
      _, can_sends = controller.update(CC.as_reader(), CS, t_us * 1000)
      for msg in can_sends:
        if not p.safety.safety_tx_hook(common.make_msg(msg.src, msg.address, len(msg.dat), msg.dat)):
          rejected.append(frame)
    return rejected

  def test_driver_turning_against_full_torque(self):
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self.assertEqual([], self._rejected_frames(sign))

  def test_steering_withheld_while_engaged(self):
    # with and without the driver turning against it, each time back during the fade and after it
    withheld = (range(90, 95), range(130, 135), range(170, 215), range(250, 295))
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self.assertEqual([], self._rejected_frames(sign, withheld))

  def test_torque_waits_for_pandas_stabilization(self):
    self.assertGreaterEqual(AVANTE_CONTROL_READY_STABILIZE_NANOS, panda_nanos("AVANTE_MD_STABILIZE_US") + FRAME_US * 1000)


if __name__ == "__main__":
  unittest.main()
