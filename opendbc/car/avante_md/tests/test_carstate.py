#!/usr/bin/env python3
import unittest
from collections import defaultdict
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.avante_md.avantecan import CLU1, VSM1, VSM1_STALE_NANOS, vsm1_checksum
from opendbc.car.avante_md.carstate import AVANTE_ESC_CHECKSUM_LATCH_FRAMES, AVANTE_ESC_SETTLE_NANOS, AVANTE_FAULT_PERMANENT_FRAMES, \
                                          AVANTE_RX_LIMIT_NANOS, AVANTE_SETTLE_NANOS, CLU2, CarState, MomentaryButtonDoubleClick
from opendbc.car.avante_md.follow.signals import EMS6
from opendbc.car.avante_md.values import CruiseParams
from opendbc.car.avante_md.interface import CarInterface
from opendbc.car.avante_md.values import AVANTE_MD_DBC, CAR, CanBus, ParserBus
from opendbc.car.common.conversions import Conversions as CV

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

# every message panda needs besides VSM1; the parsers are fake, so only their arrival counts
OTHER_FRAMES = [(addr, bytes(8), bus) for bus, addr in AVANTE_RX_LIMIT_NANOS]


class FakeCANParser:
  def __init__(self, vl, can_valid=True):
    self.vl = vl
    self.can_valid = can_valid


def nested_vl():
  return defaultdict(lambda: defaultdict(int))


def normal_vsm1():
  dat = bytearray(8)
  dat[1] = 0x08
  dat[7] = vsm1_checksum(dat)
  return bytes(dat)


def esc_active_vsm1():
  """The ESC asking the MDPS for torque while it stabilizes the car."""
  dat = bytearray(8)
  dat[0], dat[1] = 0x10, 0x18
  dat[7] = vsm1_checksum(dat)
  return bytes(dat)


class TestAvanteMdCarState(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_params(CAR.AVANTE_MD_2012, gen_empty_fingerprint(), [], False, False, False)
    self.CS = CarState(CP)
    self.main = nested_vl()
    self.sub = nested_vl()
    self.parsers = {
      ParserBus.MAIN: FakeCANParser(self.main),
      ParserBus.SUB: FakeCANParser(self.sub),
    }
    self.nanos = 0
    self._set_normal_signals()

  def _set_normal_signals(self):
    self.sub["CLU1"]["CF_Clu_SPEED_UNIT"] = 0
    self.sub["CLU1"]["CF_Clu_Vanz"] = 30
    self.sub["CLU1"]["CF_Clu_ParkBrakeSw"] = 0
    self.sub["CLU2"]["CF_Clu_DrvDrSw"] = 0
    self.sub["CLU2"]["CF_Clu_AstDrSw"] = 0
    self.sub["CLU2"]["CF_Clu_DrvSeatBeltSw"] = 0  # 0 = latched per safety spec
    self.main["TCU1"]["CUR_GR"] = 5   # drive
    self.main["TCU2"]["CUR_GR"] = 1   # drive gear 1

    for signal in ("WHEEL_FL", "WHEEL_FR", "WHEEL_RL", "WHEEL_RR"):
      self.main["TCS5"][signal] = 30

    self.sub["SAS1"]["SAS_Stat"] = 7
    self.sub["SAS1"]["SAS_Angle"] = 0
    self.sub["SAS1"]["SAS_Speed"] = 0
    self.sub["VSM2"]["CF_Mdps_Def"] = 0
    self.sub["VSM2"]["CF_Mdps_SErr"] = 0
    self.sub["VSM2"]["CR_Mdps_StrTq"] = 0
    self.sub["VSM2"]["CR_Mdps_OutTq"] = 0

  def _update(self, vsm1=None, crossed=(), missing=None):
    self.nanos += 10_000_000  # 10 ms
    others = [frame for frame in OTHER_FRAMES if frame[0] != missing]
    self.CS.update_raw_frames([(self.nanos, [*others, (VSM1, vsm1 or normal_vsm1(), CanBus.MAIN), *crossed])])
    return self.CS.update(self.parsers)

  def _update_no_vsm1(self):
    self.nanos += 10_000_000
    self.CS.update_raw_frames([(self.nanos, OTHER_FRAMES)])
    return self.CS.update(self.parsers)

  def _eco_double_click(self):
    D = MomentaryButtonDoubleClick.DEBOUNCE_FRAMES
    for _ in range(D):
      self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = 0
      self._update()
    for _ in range(D):
      self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = 1
      self._update()
    ret = None
    for _ in range(D):
      self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = 0
      ret = self._update()
    return ret

  def _eco_hold(self, nanos):
    D = MomentaryButtonDoubleClick.DEBOUNCE_FRAMES
    for _ in range(D):
      self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = 0
      self._update()

    long_press = False
    self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = 1
    end = self.nanos + nanos
    while self.nanos < end:
      self._update()
      long_press |= self.CS.cruise_long_press

    self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = 0
    for _ in range(D + 1):
      self._update()
      long_press |= self.CS.cruise_long_press
    return long_press

  # ── Cruise long press ────────────────────────────────────────────────────────

  def test_cruise_hold_does_not_toggle_lateral_control(self):
    self._update()
    self.assertTrue(self.CS.openpilot_requested)

    self.assertTrue(self._eco_hold(CruiseParams.HOLD_NANOS + 5 * 10_000_000))
    self.assertTrue(self.CS.openpilot_requested)

  def test_short_press_still_toggles_lateral_control_after_a_cruise_hold(self):
    self._update()
    self._eco_hold(CruiseParams.HOLD_NANOS + 5 * 10_000_000)
    self.assertTrue(self.CS.openpilot_requested)

    self._eco_double_click()
    self.assertFalse(self.CS.openpilot_requested)

  def test_short_press_does_not_request_cruise(self):
    self._update()
    self.assertFalse(self._eco_hold(500_000_000))

  def test_a_hold_just_too_short_for_the_cruise_does_not_count_towards_the_next_press(self):
    with mock.patch("opendbc.car.avante_md.carstate.time.monotonic", lambda: self.nanos * 1e-9):
      self._update()
      self.assertFalse(self._eco_hold(CruiseParams.HOLD_NANOS - 5 * 10_000_000))
      self.assertTrue(self._eco_hold(CruiseParams.HOLD_NANOS + 5 * 10_000_000))
      self.assertTrue(self.CS.openpilot_requested)

  def test_eco_already_on_at_start_is_no_press(self):
    for quiet_updates in (0, 5):
      for on_nanos in (1_000_000_000, 2 * CruiseParams.HOLD_NANOS):
        with (self.subTest(quiet_updates=quiet_updates, on_nanos=on_nanos),
              mock.patch("opendbc.car.avante_md.carstate.time.monotonic", lambda: self.nanos * 1e-9)):
          self.setUp()
          for _ in range(quiet_updates):
            self._update(missing=CLU2)
          self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = 1
          on_since = self.nanos
          while self.nanos - on_since < on_nanos:
            self._update()
            self.assertFalse(self.CS.cruise_long_press)
          self.assertTrue(self._eco_hold(CruiseParams.HOLD_NANOS + 5 * 10_000_000))
          self.assertTrue(self.CS.openpilot_requested)

  # ── Interface params ──────────────────────────────────────────────────────────

  def test_interface_params_are_lat_only_and_allow_standstill_steering(self):
    CP = CarInterface.get_params(CAR.AVANTE_MD_2012, gen_empty_fingerprint(), [], False, False, False)

    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertFalse(CP.alphaLongitudinalAvailable)
    self.assertFalse(CP.pcmCruise)
    self.assertFalse(CP.autoResumeSng)
    self.assertTrue(CP.radarUnavailable)
    self.assertEqual(-1., CP.minEnableSpeed)
    self.assertEqual(0., CP.minSteerSpeed)
    self.assertTrue(CP.steerAtStandstill)
    self.assertEqual(structs.CarParams.SteerControlType.torque, CP.steerControlType)

  # ── Default request / Eco double-click toggle ────────────────────────────────

  def test_default_request_enables_openpilot(self):
    ret = self._update()

    self.assertTrue(self.CS.openpilot_requested)
    self.assertTrue(self.CS.lat_active)
    self.assertTrue(ret.buttonEnable)
    self.assertFalse(ret.buttonEvents)

  def test_eco_double_click_disables_openpilot(self):
    self._update()  # default request enables
    ret = self._eco_double_click()

    self.assertFalse(self.CS.openpilot_requested)
    self.assertFalse(self.CS.lat_active)
    self.assertFalse(ret.buttonEnable)

  def test_eco_single_click_does_not_disable(self):
    for level in (0, 1):
      with self.subTest(level=level), mock.patch("opendbc.car.avante_md.carstate.time.monotonic", lambda: self.nanos * 1e-9):
        self.setUp()
        for eco, seconds in ((level, 0.1), (1 - level, MomentaryButtonDoubleClick.DOUBLE_CLICK_INTERVAL + 0.1)):
          self.sub["CLU2"]["CF_Clu_ActiveEcoSW"] = eco
          for _ in range(round(seconds * 100)):
            ret = self._update()

        self.assertTrue(self.CS.openpilot_requested)
        self.assertTrue(self.CS.lat_active)
        self.assertTrue(ret.buttonEnable)

  def test_eco_double_click_toggles_back_on(self):
    self._eco_double_click()  # disable
    ret = self._eco_double_click()  # enable

    self.assertTrue(self.CS.openpilot_requested)
    self.assertTrue(self.CS.lat_active)
    self.assertTrue(ret.buttonEnable)
    self.assertFalse(ret.buttonEvents)

  def test_cancel_fires_when_eco_disables(self):
    self._update()  # default request enables
    ret = self._eco_double_click()  # disable

    self.assertEqual(1, len(ret.buttonEvents))
    self.assertEqual(ButtonType.cancel, ret.buttonEvents[0].type)
    self.assertFalse(ret.buttonEvents[0].pressed)

  def test_button_enable_persists_until_openpilot_enabled(self):
    self._update()  # default request enables

    ret = self._update()

    self.assertTrue(self.CS.lat_active)
    self.assertTrue(ret.buttonEnable)
    self.assertFalse(ret.buttonEvents)

  def test_button_enable_clears_when_openpilot_enabled(self):
    self._update()  # default request enables
    self.CS.openpilot_enabled = True

    ret = self._update()

    self.assertTrue(self.CS.lat_active)
    self.assertFalse(ret.buttonEnable)
    self.assertFalse(ret.buttonEvents)

  def test_cancel_event_when_unsafe_state_entered(self):
    self._update()  # default request enables

    self.sub["CLU1"]["CF_Clu_ParkBrakeSw"] = 1
    ret = self._update()

    self.assertFalse(self.CS.lat_active)
    self.assertEqual(1, len(ret.buttonEvents))
    self.assertEqual(ButtonType.cancel, ret.buttonEvents[0].type)
    self.assertFalse(ret.buttonEvents[0].pressed)

  def test_cancel_event_fires_only_once_per_transition(self):
    self._update()  # default request enables

    self.sub["CLU1"]["CF_Clu_ParkBrakeSw"] = 1
    self._update()  # cancel

    ret = self._update()  # still unsafe

    self.assertFalse(self.CS.lat_active)
    self.assertFalse(ret.buttonEvents)

  def test_cancel_on_temporary_steer_fault(self):
    self._update()  # default request enables

    self.sub["SAS1"]["SAS_Stat"] = 0
    ret = self._update()

    self.assertFalse(self.CS.lat_active)
    self.assertEqual(ButtonType.cancel, ret.buttonEvents[0].type)

  def test_cancel_on_permanent_steer_fault(self):
    self._update()  # default request enables

    self.CS.steer_fault_permanent = True
    ret = self._update()

    self.assertFalse(self.CS.lat_active)
    self.assertEqual(ButtonType.cancel, ret.buttonEvents[0].type)

  def test_eco_stays_armed_on_unsafe_condition(self):
    self._update()  # default request enables

    self.sub["CLU1"]["CF_Clu_ParkBrakeSw"] = 1
    self._update()  # cancel, openpilot_requested stays armed

    self.assertTrue(self.CS.openpilot_requested)

  def test_eco_reactivates_after_unsafe_clears(self):
    self._update()  # default request enables

    self.sub["CLU1"]["CF_Clu_ParkBrakeSw"] = 1
    self._update()  # cancel

    self.sub["CLU1"]["CF_Clu_ParkBrakeSw"] = 0
    ret = self._update()  # conditions safe, openpilot_requested=True

    self.assertTrue(self.CS.lat_active)
    self.assertTrue(ret.buttonEnable)
    self.assertFalse(ret.buttonEvents)

  def test_no_enable_while_unsafe_state(self):
    self.sub["CLU1"]["CF_Clu_ParkBrakeSw"] = 1
    ret = self._update()

    self.assertFalse(self.CS.lat_active)
    self.assertFalse(ret.buttonEvents)

  # ── Gear detection ────────────────────────────────────────────────────────────

  def test_gear_drive_requires_tcu1_and_tcu2_both(self):
    self.main["TCU1"]["CUR_GR"] = 5
    self.main["TCU2"]["CUR_GR"] = 3
    ret = self._update()
    self.assertEqual(GearShifter.drive, ret.gearShifter)
    self.assertTrue(self.CS.should_be_active)

  def test_gear_sport_is_drivable(self):
    self.main["TCU1"]["CUR_GR"] = 8
    self.main["TCU2"]["CUR_GR"] = 3
    ret = self._update()
    self.assertEqual(GearShifter.sport, ret.gearShifter)
    self.assertTrue(self.CS.should_be_active)
    self.assertTrue(self.CS.lat_active)
    assert GearShifter.sport in CarInterface.DRIVABLE_GEARS

  def test_gear_sport_every_forward_gear_stays_active(self):
    self.main["TCU1"]["CUR_GR"] = 5
    self._update()
    self.assertTrue(self.CS.lat_active)
    self.main["TCU1"]["CUR_GR"] = 8
    for gear in (1, 2, 3, 4, 5, 6, 5, 4, 3, 2, 1):
      self.main["TCU2"]["CUR_GR"] = gear
      ret = self._update()
      self.assertEqual(GearShifter.sport, ret.gearShifter)
      self.assertTrue(self.CS.lat_active)
      self.assertEqual(0, len(ret.buttonEvents))

  def test_gear_sport_requires_forward_tcu2_gear(self):
    self.main["TCU1"]["CUR_GR"] = 8
    self.main["TCU2"]["CUR_GR"] = 0
    ret = self._update()
    self.assertEqual(GearShifter.unknown, ret.gearShifter)
    self.assertFalse(self.CS.lat_active)

  def test_gear_not_drive_when_tcu1_not_5(self):
    self.main["TCU1"]["CUR_GR"] = 3  # not drive
    self.main["TCU2"]["CUR_GR"] = 3
    ret = self._update()
    self.assertNotEqual(GearShifter.drive, ret.gearShifter)
    self.assertFalse(self.CS.lat_active)

  def test_gear_not_drive_when_tcu2_out_of_range(self):
    self.main["TCU1"]["CUR_GR"] = 5
    self.main["TCU2"]["CUR_GR"] = 7  # out of 1..6
    ret = self._update()
    self.assertNotEqual(GearShifter.drive, ret.gearShifter)
    self.assertFalse(self.CS.lat_active)

  def test_gear_reverse_from_tcu2(self):
    self.main["TCU1"]["CUR_GR"] = 7
    self.main["TCU2"]["CUR_GR"] = 14
    ret = self._update()
    self.assertEqual(GearShifter.reverse, ret.gearShifter)
    self.assertFalse(self.CS.lat_active)

  def test_gear_park_from_tcu1_and_tcu2(self):
    self.main["TCU1"]["CUR_GR"] = 0
    self.main["TCU2"]["CUR_GR"] = 0
    ret = self._update()
    self.assertEqual(GearShifter.park, ret.gearShifter)
    self.assertFalse(self.CS.lat_active)

  def test_gear_neutral_from_tcu1_and_tcu2(self):
    self.main["TCU1"]["CUR_GR"] = 6
    self.main["TCU2"]["CUR_GR"] = 0
    ret = self._update()
    self.assertEqual(GearShifter.neutral, ret.gearShifter)
    self.assertFalse(self.CS.lat_active)

  def test_gear_unknown_falls_through(self):
    self.main["TCU1"]["CUR_GR"] = 3
    self.main["TCU2"]["CUR_GR"] = 0
    ret = self._update()
    self.assertEqual(GearShifter.unknown, ret.gearShifter)
    self.assertFalse(self.CS.lat_active)

  # ── Seatbelt polarity ─────────────────────────────────────────────────────────

  def test_seatbelt_unlatched_when_signal_nonzero(self):
    self.sub["CLU2"]["CF_Clu_DrvSeatBeltSw"] = 1
    ret = self._update()
    self.assertTrue(ret.seatbeltUnlatched)
    self.assertFalse(self.CS.lat_active)

  def test_seatbelt_latched_when_signal_zero(self):
    self.sub["CLU2"]["CF_Clu_DrvSeatBeltSw"] = 0
    ret = self._update()
    self.assertFalse(ret.seatbeltUnlatched)

  # ── Steering torque sign convention ──────────────────────────────────────────
  # CR_Mdps_StrTq positive = driver turning RIGHT (hardware convention).
  # openpilot expects positive = LEFT, so the sign must be inverted.

  def test_steering_torque_positive_raw_maps_to_negative_output(self):
    # 5.0 Nm right-turn hardware signal → openpilot must report negative
    self.sub["VSM2"]["CR_Mdps_StrTq"] = 5.0
    ret = self._update()
    self.assertEqual(-500, ret.steeringTorque)

  def test_steering_torque_negative_raw_maps_to_positive_output(self):
    # -5.0 Nm left-turn hardware signal → openpilot must report positive
    self.sub["VSM2"]["CR_Mdps_StrTq"] = -5.0
    ret = self._update()
    self.assertEqual(500, ret.steeringTorque)

  def test_steering_pressed_uses_absolute_value_of_corrected_torque(self):
    # steeringPressed threshold is 150 (1.5 Nm); sign inversion must not break it
    self.sub["VSM2"]["CR_Mdps_StrTq"] = 2.0   # 200 raw units after sign flip
    ret = self._update()
    # Need to call _update multiple times to clear the hysteresis filter
    for _ in range(5):
      ret = self._update()
    self.assertTrue(ret.steeringPressed)

  # ── Longitudinal fields zeroed ────────────────────────────────────────────────

  def test_brake_and_gas_always_zero(self):
    ret = self._update()
    self.assertEqual(0, ret.brake)
    self.assertFalse(ret.brakePressed)
    self.assertFalse(ret.gasPressed)

  # ── VSM1 staleness ────────────────────────────────────────────────────────────

  def test_vsm1_stale_triggers_temporary_fault(self):
    self._update()  # prime can_update_nanos and vsm1_rx_nanos

    # Advance can_update_nanos past the stale window without updating VSM1
    stale_gap = VSM1_STALE_NANOS + 1_000_000
    self.CS.can_update_nanos = self.CS.vsm1_rx_nanos + stale_gap

    ret = self.CS.update(self.parsers)

    self.assertTrue(ret.steerFaultTemporary)

  def test_vsm1_fresh_no_fault(self):
    ret = self._update()
    self.assertFalse(ret.steerFaultTemporary)

  # ── Bus sources ───────────────────────────────────────────────────────────────

  def test_cruise_waits_for_the_steering_prerequisites(self):
    self._update()
    self.assertTrue(self.CS.cruise_precond)
    self.sub["VSM2"]["CF_Mdps_Def"] = 1
    self._update()
    self.assertFalse(self.CS.cruise_precond)

  def test_cruise_lamps_need_only_the_ecm_frame(self):
    self.CS.update_raw_frames([(self.nanos + 10_000_000, [(EMS6, bytes(8), CanBus.MAIN), (VSM1, normal_vsm1(), CanBus.MAIN)])])
    self.nanos += 10_000_000
    self.parsers[ParserBus.SUB].can_valid = False
    self.CS.update(self.parsers)
    self.assertTrue(self.CS.cruise_lamps_valid)
    self.assertFalse(self.CS.cruise_precond)
    for _ in range(11):
      self._update()
    self.assertFalse(self.CS.cruise_lamps_valid)

  def test_joined_buses_are_a_steering_fault(self):
    """The ESC's VSM1 or the ECM's EMS6 on the sub bus, as panda reads it."""
    for addr, dat in ((VSM1, normal_vsm1()), (EMS6, bytes(8))):
      with self.subTest(addr=hex(addr)):
        self.setUp()
        self._update()
        self.assertTrue(self.CS.cruise_precond)
        ret = self._update(crossed=[(addr, dat, CanBus.SUB)])
        self.assertTrue(ret.steerFaultTemporary)
        self.assertFalse(self.CS.cruise_precond)
        for _ in range(6):
          ret = self._update()
        self.assertFalse(ret.steerFaultTemporary)
        self.assertTrue(self.CS.cruise_precond)

  def test_engaging_waits_after_the_buses_split(self):
    self._update(crossed=[(VSM1, normal_vsm1(), CanBus.SUB)])
    split = self.nanos
    while self.nanos - split < AVANTE_SETTLE_NANOS:
      ret = self._update()
      self.assertFalse(ret.buttonEnable)
    self.assertTrue(self._update().buttonEnable)

  def test_engaging_waits_after_the_esc_steered(self):
    self._update()
    cancels = 0
    for _ in range(6):
      for vsm1 in [esc_active_vsm1()] * 8 + [normal_vsm1()] * 25:
        ret = self._update(vsm1)
        cancels += len(ret.buttonEvents)
        self.assertFalse(ret.buttonEnable)
    self.assertEqual(1, cancels)

    self._update(esc_active_vsm1())
    steered = self.nanos
    while self.nanos - steered < AVANTE_ESC_SETTLE_NANOS:
      self.assertFalse(self._update().buttonEnable)
    self.assertTrue(self._update().buttonEnable)

  def test_a_corrupt_esc_frame_delays_nothing(self):
    corrupt = bytearray(normal_vsm1())
    corrupt[7] ^= 0xFF
    self._update(bytes(corrupt))
    self.assertFalse(self.CS.lat_active)
    self.assertTrue(self._update().buttonEnable)

  def test_urgent_cruise_causes(self):
    self._update()
    self.assertFalse(self.CS.cruise_precond_urgent)
    for sig, bus, value in (("CF_Clu_ParkBrakeSw", "CLU1", 1), ("CUR_GR", "TCU1", 6)):
      with self.subTest(sig=sig):
        self.setUp()
        (self.sub if bus.startswith("CLU") else self.main)[bus][sig] = value
        self._update()
        self.assertTrue(self.CS.cruise_precond_urgent)
    for sig in ("CF_Clu_DrvSeatBeltSw", "CF_Clu_DrvDrSw"):
      with self.subTest(sig=sig):
        self.setUp()
        self.sub["CLU2"][sig] = 1
        self._update()
        self.assertFalse(self.CS.cruise_precond)
        self.assertFalse(self.CS.cruise_precond_urgent)

  def test_esc_stabilizing_the_car_is_urgent_while_its_frame_is_fresh(self):
    self._update()
    self._update(esc_active_vsm1())
    self.assertFalse(self.CS.cruise_precond)
    self.assertTrue(self.CS.cruise_precond_urgent)
    while self.nanos - self.CS.vsm1_rx_nanos <= VSM1_STALE_NANOS:
      self._update_no_vsm1()
    self.assertFalse(self.CS.cruise_precond)
    self.assertFalse(self.CS.cruise_precond_urgent)

  def test_every_new_frame_is_kept_in_order(self):
    first, second = normal_vsm1(), bytes([0x00, 0x08, 0, 0, 0, 0, 0x01, 0x09])
    clu1 = bytes([0x00, 0x78, 0x3B, 0x46, 0x5A, 0x11, 0x22, 0x33])
    self.CS.update_raw_frames([(1, [(VSM1, first, CanBus.MAIN), (CLU1, clu1, CanBus.SUB)]), (2, [(VSM1, second, CanBus.MAIN)])])
    self.assertEqual([first, second], self.CS.vsm1_new_frames)
    self.assertEqual([clu1], self.CS.clu1_new_frames)
    self.CS.update_raw_frames([(3, [])])
    self.assertEqual(([], []), (self.CS.vsm1_new_frames, self.CS.clu1_new_frames))

  def test_cluster_frame_is_taken_from_the_sub_bus(self):
    clu1 = bytes([0x00, 0x78, 0x3B, 0x46, 0x5A, 0x11, 0x22, 0x33])
    self.CS.update_raw_frames([(1, [(CLU1, clu1, CanBus.MAIN), (VSM1, normal_vsm1(), CanBus.SUB)])])
    self.assertIsNone(self.CS.clu1_rx_raw)
    self.assertIsNone(self.CS.vsm1_rx_raw)

    self.CS.update_raw_frames([(2, [(CLU1, clu1, CanBus.SUB), (VSM1, normal_vsm1(), CanBus.MAIN)])])
    self.assertEqual(clu1, self.CS.clu1_rx_raw)
    self.assertEqual(2, self.CS.clu1_rx_nanos)
    self.assertEqual(normal_vsm1(), self.CS.vsm1_rx_raw)

  def test_cluster_values_come_from_the_sub_bus(self):
    self.sub["CLU1"]["CF_Clu_Vanz"] = 55
    self.sub["CLU2"]["CF_Clu_TurnSigLh"] = 1
    ret = self._update()
    self.assertTrue(self.CS.is_metric)
    self.assertAlmostEqual(55 * CV.KPH_TO_MS, ret.vEgoCluster, places=5)
    self.assertTrue(ret.leftBlinker)

    self.sub["CLU1"]["CF_Clu_SPEED_UNIT"] = 1
    ret = self._update()
    self.assertFalse(self.CS.is_metric)
    self.assertAlmostEqual(55 * CV.MPH_TO_MS, ret.vEgoCluster, places=5)

  def test_cluster_signals_are_parsed_on_the_sub_bus(self):
    parsers = CarState.get_can_parsers(self.CS.CP)
    for msg in ("CLU1", "CLU2"):
      with self.subTest(msg=msg):
        self.assertEqual([CanBus.SUB], [p.bus for p in parsers.values() if msg in p.vl])

  # ── Permanent fault latch ─────────────────────────────────────────────────────

  def test_vsm2_fault_latches_steer_fault_permanent_after_10_frames(self):
    self.sub["VSM2"]["CF_Mdps_Def"] = 1
    for _ in range(AVANTE_FAULT_PERMANENT_FRAMES):
      ret = self._update()

    self.assertTrue(ret.steerFaultPermanent)

  def test_permanent_fault_does_not_latch_before_threshold(self):
    self.sub["VSM2"]["CF_Mdps_Def"] = 1
    for _ in range(AVANTE_FAULT_PERMANENT_FRAMES - 1):
      ret = self._update()

    self.assertFalse(ret.steerFaultPermanent)

  def test_permanent_fault_latches_and_persists_after_fault_clears(self):
    self.sub["VSM2"]["CF_Mdps_Def"] = 1
    for _ in range(AVANTE_FAULT_PERMANENT_FRAMES):
      self._update()

    self.sub["VSM2"]["CF_Mdps_Def"] = 0
    for _ in range(AVANTE_FAULT_PERMANENT_FRAMES):
      ret = self._update()

    self.assertTrue(ret.steerFaultPermanent)

  def test_can_timeout_is_never_latched(self):
    self._update()
    self.parsers[ParserBus.MAIN].can_valid = False
    for _ in range(10 * AVANTE_ESC_CHECKSUM_LATCH_FRAMES):
      ret = self._update()
      self.assertTrue(ret.steerFaultTemporary)
      self.assertFalse(ret.steerFaultPermanent)
    self.parsers[ParserBus.MAIN].can_valid = True
    ret = self._update()
    self.assertFalse(ret.steerFaultTemporary)
    self.assertFalse(ret.steerFaultPermanent)

  def test_esc_checksum_failures_latch_once_they_add_up(self):
    corrupt = bytearray(normal_vsm1())
    corrupt[7] ^= 0xFF
    for bad, good in ((150, 100), (AVANTE_ESC_CHECKSUM_LATCH_FRAMES - 51, 0)):
      for _ in range(bad):
        ret = self._update(bytes(corrupt))
        self.assertTrue(ret.steerFaultTemporary)
      for _ in range(good):
        ret = self._update()
    self.assertFalse(ret.steerFaultPermanent)
    ret = self._update(bytes(corrupt))
    self.assertTrue(ret.steerFaultPermanent)
    ret = self._update()
    self.assertTrue(ret.steerFaultPermanent)

  # ── Cruise state ──────────────────────────────────────────────────────────────

  def test_cruise_state_fields(self):
    ret = self._update()
    self.assertTrue(ret.cruiseState.available)
    self.assertFalse(ret.cruiseState.enabled)
    self.assertFalse(ret.cruiseState.standstill)
    self.assertFalse(ret.cruiseState.nonAdaptive)
    self.assertEqual(0., ret.cruiseState.speed)

  def test_follow_set_speed_is_reported_on_both_scales(self):
    from opendbc.car.avante_md.follow.policy import wheel_from_cluster
    from opendbc.car.common.conversions import Conversions as CV
    self.CS.follow_v_user_kph = 80.
    ret = self._update()
    self.assertFalse(ret.cruiseState.enabled)
    self.assertAlmostEqual(80. * CV.KPH_TO_MS, ret.cruiseState.speedCluster, places=5)
    self.assertAlmostEqual(wheel_from_cluster(80.) * CV.KPH_TO_MS, ret.cruiseState.speed, places=5)


class TestAvanteMdBuses(unittest.TestCase):
  def test_each_message_is_read_from_its_bus(self):
    """Through the real parsers, with every message also on the other bus carrying other values."""
    CP = CarInterface.get_params(CAR.AVANTE_MD_2012, gen_empty_fingerprint(), [], False, False, False)
    CI = CarInterface(CP)
    packer = CANPacker(AVANTE_MD_DBC)
    main = {
      "TCS5": ({"WHEEL_FL": 60, "WHEEL_FR": 60, "WHEEL_RL": 60, "WHEEL_RR": 60},
               {"WHEEL_FL": 0, "WHEEL_FR": 0, "WHEEL_RL": 0, "WHEEL_RR": 0}),
      "TCU1": ({"CUR_GR": 5}, {"CUR_GR": 0}),
      "TCU2": ({"CUR_GR": 3}, {"CUR_GR": 0}),
      "EMS6": ({"CRUISE_LAMP_M": 1}, {"CRUISE_LAMP_M": 0}),
    }
    sub = {
      "CLU1": ({"CF_Clu_Vanz": 55, "CF_Clu_ParkBrakeSw": 1}, {"CF_Clu_Vanz": 30, "CF_Clu_ParkBrakeSw": 0}),
      "CLU2": ({"CF_Clu_TurnSigLh": 1}, {"CF_Clu_TurnSigLh": 0}),
      "SAS1": ({"SAS_Stat": 7, "SAS_Angle": 12}, {"SAS_Stat": 7, "SAS_Angle": -40}),
    }
    frames = []
    for msgs, bus, other in ((main, CanBus.MAIN, CanBus.SUB), (sub, CanBus.SUB, CanBus.MAIN)):
      for name, (values, decoy) in msgs.items():
        frames.append(packer.make_can_msg(name, bus, values))
        frames.append(packer.make_can_msg(name, other, decoy))

    for i in range(1, 4):
      ret = CI.update([(i * 10_000_000, frames)])
    self.assertAlmostEqual(55 * CV.KPH_TO_MS, ret.vEgoCluster, places=3)
    self.assertAlmostEqual(60 * CV.KPH_TO_MS, ret.vEgoRaw, delta=0.5)
    self.assertEqual(GearShifter.drive, ret.gearShifter)
    self.assertTrue(ret.parkingBrake)
    self.assertTrue(ret.leftBlinker)
    self.assertEqual(12, ret.steeringAngleDeg)
    self.assertTrue(CI.CS.cruise_lamp_main)


if __name__ == "__main__":
  unittest.main()
