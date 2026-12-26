#!/usr/bin/env python3
import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.avante_md.avantecan import CLU1, CLU1_STALE_NANOS, VSM1, vsm1_checksum
from opendbc.car.avante_md.carcontroller import AVANTE_CONTROL_READY_STABILIZE_NANOS, CarController
from opendbc.car.avante_md.follow.command import FollowCommand
from opendbc.car.avante_md.follow.signals import FollowSignals
from opendbc.car.avante_md.interface import CarInterface
from opendbc.car.avante_md.values import CAR, CanBus, CarControllerParams, CruiseParams
from opendbc.car.common.conversions import Conversions as CV


def normal_vsm1():
  dat = bytearray(8)
  dat[1] = 0x08
  dat[7] = vsm1_checksum(dat)
  return bytes(dat)


def esc_frame(counter: int) -> bytes:
  dat = bytearray(normal_vsm1())
  dat[6] = counter
  dat[7] = vsm1_checksum(dat)
  return bytes(dat)


def vsm1_torque(dat: bytes) -> int:
  raw_torque = dat[0] | ((dat[1] & 0x0f) << 8)
  return raw_torque - 2048


class FakeCarState:
  def __init__(self):
    self.lat_active = True
    self.vsm1_rx_raw = normal_vsm1()
    self.vsm1_rx_nanos = 0
    self.vsm1_normal = True
    self.vsm1_new_frames: list[bytes] = []
    self.openpilot_enabled = False
    self.clu1_rx_raw: bytes | None = None
    self.clu1_rx_nanos = 0
    self.clu1_new_frames: list[bytes] = []
    self.cruise_long_press = False
    self.cruise_lamp_main = False
    self.cruise_lamp_set = False
    self.cruise_lamps_valid = False
    self.cruise_precond = False
    self.cruise_precond_urgent = False
    self.follow_signals = FollowSignals()
    self.follow_v_user_kph: float | None = None
    self.out = structs.CarState()
    self.out.vEgo = 31 * CV.KPH_TO_MS


GENUINE_CLU1 = bytes([0x00, 0x78, 0x3B, 0x46, 0x5A, 0x11, 0x22, 0x33])


class TestAvanteMdCruiseSend(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_params(CAR.AVANTE_MD_2012, gen_empty_fingerprint(), [], False, False, False)
    self.controller = CarController({}, CP)
    self.CC = structs.CarControl.new_message()
    self.CS = FakeCarState()
    self.CS.cruise_lamps_valid = True
    self.CS.cruise_precond = True
    self.CS.out.vEgoCluster = 60. * CV.KPH_TO_MS
    self.now = 0

  def _step(self, long_press=False, new_frame=True):
    self.now += 10_000_000
    self.CS.clu1_new_frames = [GENUINE_CLU1] if new_frame else []
    if new_frame:
      self.CS.clu1_rx_raw = GENUINE_CLU1
      self.CS.clu1_rx_nanos = self.now
    self.CS.cruise_long_press = long_press
    self.CS.vsm1_rx_nanos = self.now
    self.CS.vsm1_new_frames = [self.CS.vsm1_rx_raw]
    _, can_sends = self.controller.update(self.CC.as_reader(), self.CS, self.now)
    return [m for m in can_sends if m.address == CLU1]

  def test_idle_relays_each_cluster_frame_unchanged(self):
    for _ in range(10):
      self.assertEqual([GENUINE_CLU1], [m.dat for m in self._step()])

  def test_pressing_copies_each_cluster_frame_once(self):
    self._step()
    self._step(long_press=True)

    self.assertEqual(1, len(self._step()))
    self.assertEqual([], self._step(new_frame=False))
    self.assertEqual(1, len(self._step()))

  def test_stale_cluster_frame_is_not_relayed(self):
    self._step()
    self.now += 10_000_000
    self.CS.clu1_new_frames = [GENUINE_CLU1]
    self.CS.clu1_rx_nanos = self.now - CLU1_STALE_NANOS - 1
    _, can_sends = self.controller.update(self.CC.as_reader(), self.CS, self.now)
    self.assertEqual([], [m for m in can_sends if m.address == CLU1])

  def test_no_set_speed_reported_while_disengaged(self):
    self.controller.set_follow_command(FollowCommand(20., 0., False))
    self._step()
    actuators, _ = self.controller.update(self.CC.as_reader(), self.CS, self.now + 1)
    self.assertEqual(0., actuators.speed)
    self.assertEqual(0., actuators.accel)
    self.assertIsNone(self.CS.follow_v_user_kph)

  def test_disabled_cruise_ignores_the_long_press(self):
    self.controller.set_cruise_enabled(False)
    self._step()
    self._step(long_press=True)
    for _ in range(10):
      self.assertEqual([GENUINE_CLU1], [m.dat for m in self._step()])

  def test_set_speed_displayed_only_while_engaged(self):
    self._step()
    self.assertIsNone(self.controller.cruise_display_kph())

  def test_urgent_loss_reaches_the_cruise(self):
    self.CS.cruise_lamp_main = self.CS.cruise_lamp_set = True
    for _ in range(5):
      self._step()
    self.assertTrue(self.controller.cruise.armed)
    self.CS.cruise_precond = False
    self.CS.cruise_precond_urgent = True
    for _ in range(CruiseParams.PRECOND_URGENT_NANOS // 10_000_000 + 2):
      self._step()
    self.assertFalse(self.controller.cruise.armed)

  def test_follow_command_lasts_one_cycle(self):
    self.controller.set_follow_command(FollowCommand(20., 0., False))
    self._step()
    self.assertIsNone(self.controller.follow_command)

  def test_injected_frame_only_flips_cruise_bits(self):
    for _ in range(CruiseParams.PRECOND_STABLE_NANOS // 10_000_000):
      self._step()
    self._step(long_press=True)
    sent = self._step()[0].dat

    self.assertEqual(1, sent[3] & 0x01)
    self.assertEqual(GENUINE_CLU1[0] & ~0x07, sent[0] & ~0x07)
    self.assertEqual(GENUINE_CLU1[3] & ~0x01, sent[3] & ~0x01)
    self.assertEqual(GENUINE_CLU1[1:3], sent[1:3])
    self.assertEqual(GENUINE_CLU1[4:], sent[4:])


class TestAvanteMdCarController(unittest.TestCase):
  def _setup_controller(self, v_ego_kph: float = 31.):
    CP = CarInterface.get_params(CAR.AVANTE_MD_2012, gen_empty_fingerprint(), [], False, False, False)
    CC = structs.CarControl.new_message()
    CC.latActive = True
    controller = CarController({}, CP)
    CS = FakeCarState()
    CS.out.vEgo = v_ego_kph * CV.KPH_TO_MS
    return controller, CC, CS

  @staticmethod
  def _update(controller, CC, CS, now_nanos, frames=None):
    CS.vsm1_rx_nanos = now_nanos
    CS.vsm1_new_frames = [CS.vsm1_rx_raw] if frames is None else frames
    return controller.update(CC.as_reader(), CS, now_nanos)

  def _update_with_torque(self, torque: float, enabled: bool = False, v_ego_kph: float = 31.):
    controller, CC, CS = self._setup_controller(v_ego_kph)
    CC.enabled = enabled
    CC.actuators.torque = torque

    self._update(controller, CC, CS, 0)
    actuators, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS)

    self.assertEqual(1, len(can_sends))
    self.assertEqual(VSM1, can_sends[0].address)
    self.assertEqual(CanBus.SUB, can_sends[0].src)
    return actuators, vsm1_torque(can_sends[0].dat), CS

  def test_positive_openpilot_torque_sends_positive_vsm1_torque(self):
    actuators, torque, _ = self._update_with_torque(0.5)

    self.assertGreater(torque, 0)
    self.assertGreater(actuators.torque, 0.)
    self.assertEqual(torque, actuators.torqueOutputCan)

  def test_negative_openpilot_torque_sends_negative_vsm1_torque(self):
    actuators, torque, _ = self._update_with_torque(-0.5)

    self.assertLess(torque, 0)
    self.assertLess(actuators.torque, 0.)
    self.assertEqual(torque, actuators.torqueOutputCan)

  def test_syncs_openpilot_enabled_to_carstate(self):
    _, _, CS = self._update_with_torque(0., enabled=True)
    self.assertTrue(CS.openpilot_enabled)

  def test_syncs_openpilot_disabled_to_carstate(self):
    _, _, CS = self._update_with_torque(0., enabled=False)
    self.assertFalse(CS.openpilot_enabled)

  def test_torque_ramps_from_zero_at_safety_rate(self):
    controller, CC, CS = self._setup_controller()
    CC.actuators.torque = -1.

    _, can_sends = self._update(controller, CC, CS, 0)
    self.assertEqual(0, vsm1_torque(can_sends[0].dat))

    _, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS)
    self.assertEqual(-CarControllerParams.STEER_DELTA_UP, vsm1_torque(can_sends[0].dat))

    _, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS + 10_000_000)
    self.assertEqual(-2 * CarControllerParams.STEER_DELTA_UP, vsm1_torque(can_sends[0].dat))

  def test_each_esc_frame_is_copied_once(self):
    controller, CC, CS = self._setup_controller()
    CC.actuators.torque = -1.
    self._update(controller, CC, CS, 0)
    self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS)

    actuators, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS + 10_000_000, [])
    self.assertEqual([], can_sends)
    self.assertEqual(-CarControllerParams.STEER_DELTA_UP, actuators.torqueOutputCan)

    _, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS + 20_000_000)
    self.assertEqual(-2 * CarControllerParams.STEER_DELTA_UP, vsm1_torque(can_sends[0].dat))

  def test_esc_frame_is_relayed_unchanged_once_while_not_steering(self):
    controller, CC, CS = self._setup_controller()
    CC.latActive = False
    _, can_sends = self._update(controller, CC, CS, 0)
    self.assertEqual([normal_vsm1()], [m.dat for m in can_sends])
    _, can_sends = self._update(controller, CC, CS, 10_000_000, [])
    self.assertEqual([], can_sends)

  def test_esc_frames_arriving_together_are_copied_in_order(self):
    controller, CC, CS = self._setup_controller()
    CC.latActive = False
    frames = [esc_frame(counter) for counter in range(3)]
    sent = [self._update(controller, CC, CS, 0, frames[:2])[1]]
    sent.append(self._update(controller, CC, CS, 10_000_000, frames[2:])[1])
    sent.append(self._update(controller, CC, CS, 20_000_000, [])[1])
    self.assertEqual([[frames[0]], [frames[1]], [frames[2]]], [[m.dat for m in s] for s in sent])

  def test_a_frame_waiting_behind_two_is_dropped(self):
    controller, CC, CS = self._setup_controller()
    CC.latActive = False
    frames = [esc_frame(counter) for counter in range(3)]
    sent = [self._update(controller, CC, CS, t, frames if t == 0 else [])[1] for t in (0, 10_000_000, 20_000_000)]
    self.assertEqual([[frames[1]], [frames[2]], []], [[m.dat for m in s] for s in sent])

  def test_torque_restarts_after_lat_inactive(self):
    controller, CC, CS = self._setup_controller()
    CC.actuators.torque = -1.

    for frame in range(3):
      self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS + frame * 10_000_000)

    CC.latActive = False
    actuators, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS + 30_000_000)
    self.assertEqual(0, actuators.torqueOutputCan)
    self.assertEqual(normal_vsm1(), can_sends[0].dat)

    CC.latActive = True
    _, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS + 40_000_000)
    self.assertEqual(0, vsm1_torque(can_sends[0].dat))

    _, can_sends = self._update(controller, CC, CS, AVANTE_CONTROL_READY_STABILIZE_NANOS + 240_000_000)
    self.assertEqual(-CarControllerParams.STEER_DELTA_UP, vsm1_torque(can_sends[0].dat))

  def _steering_while_engaged(self):
    controller, CC, CS = self._setup_controller()
    CC.enabled = True
    CC.actuators.torque = -1.
    self._update(controller, CC, CS, 0)
    self.now = AVANTE_CONTROL_READY_STABILIZE_NANOS
    self._torques(controller, CC, CS, 29)
    return controller, CC, CS

  def _torques(self, controller, CC, CS, frames: int) -> list[int]:
    """The torque before these frames, then the one each of them sends."""
    torques = [controller.apply_torque_last]
    for _ in range(frames):
      actuators, can_sends = self._update(controller, CC, CS, self.now)
      torques.append(vsm1_torque(can_sends[0].dat))
      self.assertEqual(torques[-1], actuators.torqueOutputCan)
      self.assertAlmostEqual(torques[-1] * CarControllerParams.STEER_COMMAND_SIGN / CarControllerParams.STEER_MAX, actuators.torque)
      self.now += 10_000_000
    return torques

  def test_withheld_steering_fades_out_while_engaged(self):
    controller, CC, CS = self._steering_while_engaged()
    CC.latActive = False
    torques = self._torques(controller, CC, CS, 40)
    steps = [b - a for a, b in zip(torques, torques[1:], strict=False)]

    self.assertLess(torques[1], 0)
    self.assertEqual(0, torques[-1])
    self.assertGreaterEqual(min(steps), 0)
    self.assertLessEqual(max(steps), CarControllerParams.STEER_DELTA_DOWN)
    _, can_sends = self._update(controller, CC, CS, self.now)
    self.assertEqual(normal_vsm1(), can_sends[0].dat)

  def test_steering_back_during_the_fade_goes_on_from_it(self):
    controller, CC, CS = self._steering_while_engaged()
    CC.latActive = False
    torques = self._torques(controller, CC, CS, 3)
    CC.latActive = True
    torques += self._torques(controller, CC, CS, 60)[1:]
    steps = [b - a for a, b in zip(torques, torques[1:], strict=False)]

    self.assertLessEqual(max(steps), CarControllerParams.STEER_DELTA_DOWN)
    self.assertGreaterEqual(min(steps), -CarControllerParams.STEER_DELTA_UP)
    self.assertLess(torques[-1], torques[0])

  def test_any_other_loss_ends_the_torque_at_once(self):
    def disengage(CC, CS):
      CC.enabled = CC.latActive = False

    losses = {
      "disengaged": disengage,
      "switched off, selfdrived silent": lambda CC, CS: setattr(CS, "lat_active", False),
      "ESC active": lambda CC, CS: setattr(CS, "vsm1_normal", False),
      "temporary fault": lambda CC, CS: setattr(CS.out, "steerFaultTemporary", True),
      "permanent fault": lambda CC, CS: setattr(CS.out, "steerFaultPermanent", True),
    }
    for name, lose in losses.items():
      for lat_active in (True, False):
        with self.subTest(name, lat_active=lat_active):
          controller, CC, CS = self._steering_while_engaged()
          self.assertLess(controller.apply_torque_last, 0)
          CC.latActive = lat_active
          lose(CC, CS)
          actuators, can_sends = self._update(controller, CC, CS, self.now)
          self.assertEqual(0, actuators.torqueOutputCan)
          self.assertEqual([normal_vsm1()], [m.dat for m in can_sends])


if __name__ == "__main__":
  unittest.main()
