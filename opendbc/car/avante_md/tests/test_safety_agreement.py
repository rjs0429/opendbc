#!/usr/bin/env python3
"""The car port (Python) and panda safety (C) decode the same vehicle signals separately; they must agree."""
import itertools
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint
from opendbc.car.avante_md.interface import CarInterface
from opendbc.car.avante_md.tests import test_carstate as port
from opendbc.car.avante_md.values import AVANTE_MD_DBC, CAR, CanBus
from opendbc.car.structs import CarParams
from opendbc.safety import DLC_TO_LEN
from opendbc.safety.tests import common
from opendbc.safety.tests import test_avante_md as panda

STABILIZE_US = 100_000
VSM1 = 0x164
CLU2 = 0x690
EMS6 = 0x260


class SameFrames:
  """The port and panda hearing the same frames: every message once each 10 ms."""

  def __init__(self):
    self.msgs = panda.TestAvanteMdSafety("setUp")
    self.msgs.setUp()
    self.safety = self.msgs.safety
    CP = CarInterface.get_params(CAR.AVANTE_MD_2012, gen_empty_fingerprint(), [], False, False, False)
    self.CI = CarInterface(CP)
    self.us = 0
    self.run(20)

  def hear(self, skip=None, extra=(), **replaced):
    self.us += 10_000
    self.safety.set_timer(self.us)
    msgs = (*self.msgs._prereq_msgs(), ("EMS6", self.msgs._ems6_msg))
    frames = [*extra, *(replaced[name] if name in replaced else msg() for name, msg in msgs if name != skip)]
    for f in frames:
      self.safety.safety_fwd_hook(f.bus, f.addr)
      self.safety.safety_rx_hook(f)
    can = [(f.addr, bytes(f.data[0:DLC_TO_LEN[f.data_len_code]]), f.bus) for f in frames]
    self.CS = self.CI.update([(self.us * 1000, can)])

  def run(self, n):
    for _ in range(n):
      self.hear()

  @property
  def port_allows(self) -> bool:
    return self.CI.CS.should_be_active

  @property
  def panda_allows(self) -> bool:
    return bool(self.safety.get_controls_allowed())


def port_allows(tcu1=5, tcu2=3, clu1=None, clu2=None, eps=None) -> bool:
  case = port.TestAvanteMdCarState("setUp")
  case.setUp()
  case.main["TCU1"]["CUR_GR"] = tcu1
  case.main["TCU2"]["CUR_GR"] = tcu2
  for k, v in (clu1 or {}).items():
    case.sub["CLU1"][k] = v
  for k, v in (clu2 or {}).items():
    case.sub["CLU2"][k] = v
  for (msg, sig), v in (eps or {}).items():
    case.sub[msg][sig] = v
  for _ in range(3):
    case._update()
  return case.CS.should_be_active


def panda_allows(tcu1=5, tcu2=3, parking_brake=False, drv_door=0, ast_door=0, belt=0, mdps_def=0, mdps_serr=0,
                 sas_stat=7) -> bool:
  case = panda.TestAvanteMdSafety("setUp")
  case.setUp()

  def clu2():
    cnt = case._clu2_cnt
    case._clu2_cnt = (cnt + 1) % 16
    dat = bytearray(8)
    dat[0] = (drv_door & 0x3) << 6
    dat[2] = belt & 0x3
    dat[6] = ((cnt & 0xF) << 2) | ((ast_door & 0x3) << 6)
    return common.make_msg(CanBus.SUB, CLU2, 8, bytes(dat))

  for t in (0, STABILIZE_US, 2 * STABILIZE_US):
    case.safety.set_timer(t)
    for msg in (case._esc_vsm1_msg(), case._tcs1_msg(), case._tcs5_msg(), case._esp2_msg(), case._whl_pul_msg(),
                case._clu1_msg(parking_brake=parking_brake), clu2(), case._tcu1_msg(gear_disp=tcu1),
                case._tcu2_msg(gear=tcu2), case._vsm2_msg(def_flag=mdps_def, serr_flag=mdps_serr),
                case._sas1_msg(stat=sas_stat), case._mdps1_msg()):
      case.safety.safety_rx_hook(msg)
  return bool(case.safety.get_controls_allowed())


def port_main_lamp(dat: bytes) -> bool:
  parser = CANParser(AVANTE_MD_DBC, [("EMS6", 100)], CanBus.MAIN)
  parser.update([(1, [(EMS6, dat, CanBus.MAIN)])])
  return parser.vl["EMS6"]["CRUISE_LAMP_M"] != 0


def panda_main_lamp(case, ems6) -> bool:
  """MAIN outside the prerequisites passes only while panda reads the cruise main as on."""
  case._cruise_rx(main_lamp=None)
  case.safety.safety_rx_hook(ems6)
  return case._cruise_tx(sw_main=1, main_lamp=None, gear_drive=False, dt_us=10_000)


class TestAvanteMdSafetyAgreement(unittest.TestCase):
  def test_every_gear_combination(self):
    for tcu1 in range(16):
      for tcu2 in range(16):
        with self.subTest(tcu1=tcu1, tcu2=tcu2):
          self.assertEqual(port_allows(tcu1, tcu2), panda_allows(tcu1, tcu2))

  def test_drive_and_sport_are_allowed(self):
    for tcu1 in (5, 8):
      with self.subTest(tcu1=tcu1):
        self.assertTrue(port_allows(tcu1))
        self.assertTrue(panda_allows(tcu1))

  def test_parking_brake(self):
    for on in (False, True):
      with self.subTest(on=on):
        self.assertEqual(port_allows(clu1={"CF_Clu_ParkBrakeSw": int(on)}), panda_allows(parking_brake=on))

  def test_doors_and_seatbelt(self):
    for drv in range(4):
      for ast in range(4):
        for belt in range(4):
          with self.subTest(drv=drv, ast=ast, belt=belt):
            clu2 = {"CF_Clu_DrvDrSw": drv, "CF_Clu_AstDrSw": ast, "CF_Clu_DrvSeatBeltSw": belt}
            self.assertEqual(port_allows(clu2=clu2), panda_allows(drv_door=drv, ast_door=ast, belt=belt))

  def test_steering_faults(self):
    for mdps_def in (0, 1):
      for mdps_serr in (0, 1):
        with self.subTest(mdps_def=mdps_def, mdps_serr=mdps_serr):
          eps = {("VSM2", "CF_Mdps_Def"): mdps_def, ("VSM2", "CF_Mdps_SErr"): mdps_serr}
          self.assertEqual(port_allows(eps=eps), panda_allows(mdps_def=mdps_def, mdps_serr=mdps_serr))

  def test_cruise_main_lamp(self):
    for glow, main, engaged in itertools.product((False, True), repeat=3):
      with self.subTest(glow=glow, main=main, engaged=engaged):
        case = panda.TestAvanteMdSafety("setUp")
        case.setUp()
        ems6 = case._ems6_msg(main=main, engaged=engaged, glow=glow)
        self.assertEqual(port_main_lamp(bytes(ems6[0].data[0:8])), panda_main_lamp(case, ems6))

  def test_steering_angle_sensor_state(self):
    for stat in range(256):
      with self.subTest(stat=stat):
        self.assertEqual(port_allows(eps={("SAS1", "SAS_Stat"): stat}), panda_allows(sas_stat=stat))

  def test_message_gone_quiet(self):
    for name in [name for name, _ in SameFrames().msgs._prereq_msgs()]:
      with self.subTest(msg=name):
        bus = SameFrames()
        self.assertTrue(bus.port_allows and bus.panda_allows)
        for _ in range(40):
          bus.hear(skip=name)
          if name == "VSM1":  # its limit is tighter on the port
            self.assertLessEqual(bus.port_allows, bus.panda_allows)
          else:
            self.assertEqual(bus.port_allows, bus.panda_allows)
        self.assertFalse(bus.port_allows)

  def test_joined_buses(self):
    for addr in (VSM1, EMS6):
      with self.subTest(addr=hex(addr)):
        bus = SameFrames()
        bus.hear(extra=[common.make_msg(CanBus.SUB, addr, 8, bytes(8))])
        self.assertFalse(bus.port_allows)
        self.assertFalse(bus.panda_allows)
        for _ in range(200):
          bus.hear()
          self.assertLessEqual(bus.CI.CS.lat_active, bus.panda_allows)
        self.assertTrue(bus.CI.CS.lat_active)

  def test_engaging_waits_for_a_clean_check_after_the_split(self):
    """panda checks its messages once a second, here for the first time right after the split."""
    bus = SameFrames()
    bus.hear(extra=[common.make_msg(CanBus.SUB, VSM1, 8, bytes(8))])
    bus.safety.set_safety_hooks(CarParams.SafetyModel.avanteMd, 0)
    for frame in range(200):
      if frame % 100 == 0:
        bus.safety.safety_tick_current_safety_config()
        clean = bus.safety.safety_config_valid()
      bus.hear()
      self.assertLessEqual(bus.CI.CS.lat_active, clean)
    self.assertTrue(bus.CI.CS.lat_active)

  def test_esc_idle_state(self):
    """Every bit of the ESC's idle VSM1 flipped, with the checksum left alone and made up for it."""
    bus = SameFrames()
    for byte, bit, fixed in itertools.product(range(8), range(8), (False, True)):
      with self.subTest(byte=byte, bit=bit, fixed=fixed):
        dat = bytearray(bus.msgs._esc_vsm1_msg().data[0:8])
        dat[byte] ^= 1 << bit
        if fixed:
          dat[7] = bus.msgs._vsm_xor_checksum(dat)
        bus.hear(VSM1=common.make_msg(CanBus.MAIN, VSM1, 8, bytes(dat)))
        self.assertEqual(bus.port_allows, bus.panda_allows)
        bus.run(15)
        self.assertTrue(bus.port_allows and bus.panda_allows)

  def test_driver_torque(self):
    bus = SameFrames()
    for torque in range(-1000, 1001, 40):
      with self.subTest(torque=torque):
        for _ in range(common.MAX_SAMPLE_VALS):
          bus.hear(VSM2=bus.msgs._vsm2_msg(torque=torque))
        self.assertEqual(bus.safety.get_torque_driver_min(), bus.safety.get_torque_driver_max())
        self.assertEqual(bus.CS.steeringTorque, bus.safety.get_torque_driver_max())

  def test_wheel_speed(self):
    bus = SameFrames()
    packer = CANPacker(AVANTE_MD_DBC)
    for kph in range(0, 201, 10):
      with self.subTest(kph=kph):
        wheels = {"WHEEL_FL": kph, "WHEEL_FR": kph + 1.5, "WHEEL_RL": kph + 0.25, "WHEEL_RR": kph + 3}
        addr, dat, src = packer.make_can_msg("TCS5", CanBus.MAIN, wheels)
        for _ in range(common.MAX_SAMPLE_VALS):
          bus.hear(TCS5=common.make_msg(src, addr, 8, bytes(dat)))
        self.assertAlmostEqual(bus.CS.vEgoRaw, bus.safety.get_vehicle_speed_max(), delta=0.01)
        self.assertAlmostEqual(bus.CS.vEgoRaw, bus.safety.get_vehicle_speed_min(), delta=0.01)


if __name__ == "__main__":
  unittest.main()
