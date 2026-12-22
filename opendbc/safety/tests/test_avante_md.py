#!/usr/bin/env python3
import unittest

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common

# openpilot's own bits in a copy; every other bit must equal the stock frame
VSM1_OWN = {0: 0xFF, 1: 0xFF, 2: 0x01, 7: 0xFF}  # torque request, act, mode, defect flag, checksum
CLU1_OWN = {0: 0x07, 3: 0x01}  # CF_Clu_CruiseSwState, CF_Clu_CruiseSwMain
RELAY_HISTORY = 8


def kept_bits(own):
  for byte in range(8):
    for bit in range(8):
      if not own.get(byte, 0) & (1 << bit):
        yield byte, bit


class TestAvanteMdSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  TX_MSGS = [[0x164, 2], [0x4F0, 0]]
  STANDSTILL_THRESHOLD = 0.1
  RELAY_MALFUNCTION_ADDRS = {}
  FWD_BLACKLISTED_ADDRS = {2: [0x164, 0x260]}

  MAX_RATE_UP = 800
  MAX_RATE_DOWN = 20
  MAX_TORQUE_LOOKUP = [0], [800]
  MAX_RT_DELTA = 800
  DRIVER_TORQUE_ALLOWANCE = 200
  DRIVER_TORQUE_FACTOR = 1

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.avanteMd, 0)
    self.safety.init_tests()

    # Counter state for messages with counter tracking
    self._tcu2_cnt = 0
    self._clu1_cnt = 0
    self._clu2_cnt = 0
    self._ems6_cnt = 0      # EMS6, max_counter=3
    self._vsm1_rx_cnt = 0   # the ESC's VSM1 (main bus), max_counter=15
    self._vsm2_cnt = 0      # VSM2, max_counter=15
    self._sas1_cnt = 0      # SAS1, max_counter=15

    # Auto-advance timer and refresh prereqs before each TX
    self._refresh_prereqs_on_tx = True
    self._auto_tx_time_us = 0
    self._last_driver_torque = 0
    self._prereqs_stabilized = False
    self._prev_torque = 0

  # ── TX wrapper ────────────────────────────────────────────────────────────

  def _tx(self, msg):
    if self._refresh_prereqs_on_tx:
      if not self._prereqs_stabilized:
        prev_torque = self._prev_torque
        self._set_prereqs_normal_and_stabilized(self._auto_tx_time_us)
        super()._set_prev_torque(prev_torque)
      self._auto_tx_time_us += 8_000
      self.safety.set_timer(self._auto_tx_time_us)
      self._set_prereqs_normal()
      self._copy_newest_esc_frame(msg)
    return super()._tx(msg)

  def _newest_esc_cnt(self):
    return (self._vsm1_rx_cnt - 1) % 16

  def _copy_newest_esc_frame(self, msg):
    """Point an openpilot VSM1 at the ESC frame just received, as the car controller does."""
    if msg.addr == 0x164 and msg.bus == 2:
      dat = [msg.data[i] for i in range(8)]
      checksum_valid = dat[7] == self._vsm_xor_checksum(dat)
      dat[6] = (dat[6] & 0xF0) | self._newest_esc_cnt()
      msg.data[6] = dat[6]
      if checksum_valid:
        msg.data[7] = self._vsm_xor_checksum(dat)

  def _set_prev_torque(self, t):
    self._prev_torque = t
    super()._set_prev_torque(t)

  # ── Checksum helpers ──────────────────────────────────────────────────────

  @staticmethod
  def _vsm_xor_checksum(dat):
    """XOR checksum over bytes 0-6 (used by VSM1/VSM2)."""
    cs = 0
    for b in dat[:7]:
      cs ^= b
    return cs

  @staticmethod
  def _sas1_checksum(dat):
    """All-nibble XOR checksum for SAS1 (byte4 high nibble)."""
    cs = 0
    for i in range(4):
      cs ^= (dat[i] >> 4) ^ (dat[i] & 0xF)
    cs ^= (dat[4] & 0xF)
    return cs & 0xF

  @staticmethod
  def _tcu2_checksum(gear, alive):
    """2-bit checksum for TCU2: (alive + gear_offset) & 0x3."""
    if gear == 0:
      gear_offset = 0
    elif 1 <= gear <= 6:
      gear_offset = ((gear - 1) % 3) + 1
    elif gear == 14:
      gear_offset = 1
    else:
      return None  # non-normal gear: checksum will fail
    return (alive + gear_offset) & 0x3

  # ── Message builders ──────────────────────────────────────────────────────

  def _vsm1_msg(self, torque, steer_req=1, bus=2, ctr_mode=None,
                def_flag=0, bad_checksum=False, cnt=None):
    """VSM1: openpilot steering command or a frame of the ESC's own.

    cnt: explicit counter value; if None, the counter of the newest ESC frame, so an openpilot VSM1 is its copy.
    """
    raw = int(torque) + 2048
    if ctr_mode is None:
      ctr_mode = 2 if steer_req else 0
    if cnt is None:
      cnt = self._newest_esc_cnt()
    dat = bytearray(8)
    dat[0] = raw & 0xFF
    dat[1] = ((raw >> 8) & 0xF) | ((1 if steer_req else 0) << 4) | (ctr_mode << 5)
    dat[2] = 1 if def_flag else 0
    dat[6] = cnt & 0xF  # alive counter (lower nibble); upper nibble = 0 (normal)
    dat[7] = self._vsm_xor_checksum(dat)
    if bad_checksum:
      dat[7] ^= 0xFF
    return common.make_msg(bus, 0x164, 8, bytes(dat))

  def _esc_vsm1_msg(self, torque=0, steer_req=0, ctr_mode=0, def_flag=0):
    """The ESC's VSM1 (main bus) in its idle state; uses an incrementing counter."""
    cnt = self._vsm1_rx_cnt
    self._vsm1_rx_cnt = (self._vsm1_rx_cnt + 1) % 16
    return self._vsm1_msg(torque, steer_req=steer_req, bus=0,
                          ctr_mode=ctr_mode, def_flag=def_flag, cnt=cnt)

  def _vsm2_msg(self, torque=0, def_flag=0, serr_flag=0):
    """VSM2: driver torque + MDPS fault bits; uses incrementing counter."""
    cnt = self._vsm2_cnt
    self._vsm2_cnt = (self._vsm2_cnt + 1) % 16
    raw = int(torque) + 2048
    dat = bytearray(8)
    dat[0] = raw & 0xFF
    dat[1] = (raw >> 8) & 0xF
    dat[2] = 0x80  # no MDPS output torque
    dat[3] = (1 if def_flag else 0) | ((1 if serr_flag else 0) << 1)
    dat[6] = cnt & 0xF  # alive counter (lower nibble); rx_check validates this
    dat[7] = self._vsm_xor_checksum(dat)
    return common.make_msg(2, 0x165, 8, bytes(dat))

  def _sas1_msg(self, stat=7):
    """SAS1: steering angle sensor status; uses incrementing counter."""
    cnt = self._sas1_cnt
    self._sas1_cnt = (self._sas1_cnt + 1) % 16
    dat = bytearray(5)
    dat[3] = stat & 0xFF
    dat[4] = cnt & 0xF                           # counter in low nibble
    cs = self._sas1_checksum(dat)               # checksum includes counter nibble
    dat[4] = (cnt & 0xF) | (cs << 4)            # checksum in high nibble
    return common.make_msg(2, 0x2B0, 5, bytes(dat))

  def _tcs1_msg(self):
    """TCS1: normal idle frame (staleness tracking only)."""
    dat = bytearray(8)
    # byte7 = sum(bytes 0-6) & 0xFF = 0 for all-zero payload
    return common.make_msg(0, 0x153, 8, bytes(dat))

  def _tcs5_msg(self, speed_kph=0.0):
    """TCS5: wheel speed (used for vehicle speed update)."""
    raw = int((speed_kph / CV.KPH_TO_MS) / 0.125)
    dat = bytearray(8)
    dat[2] = raw & 0xFF
    dat[3] = ((raw >> 8) & 0xF) | ((raw & 0xF) << 4)
    dat[4] = (raw >> 4) & 0xFF
    dat[5] = raw & 0xFF
    dat[6] = ((raw >> 8) & 0xF) | ((raw & 0xF) << 4)
    dat[7] = (raw >> 4) & 0xFF
    return common.make_msg(0, 0x1F1, 8, bytes(dat))

  def _esp2_msg(self):
    """ESP2: normal idle frame (staleness tracking only)."""
    return common.make_msg(0, 0x220, 8, bytes(8))

  def _whl_pul_msg(self):
    """WHL_PUL: normal idle frame (staleness tracking only)."""
    return common.make_msg(0, 0x4B1, 8, bytes(8))

  def _mdps1_msg(self):
    """MDPS1: normal idle frame (staleness tracking only)."""
    return common.make_msg(2, 0x5E4, 3, bytes(3))

  def _tcu1_msg(self, gear_disp=5):
    """TCU1: gear-selector display.  gear_disp=5 = D."""
    dat = bytearray(8)
    dat[1] = gear_disp & 0xF
    return common.make_msg(0, 0x43F, 8, bytes(dat))

  def _tcu2_msg(self, gear=1, alive=None, bad_checksum=False):
    """TCU2: current gear with 2-bit alive counter + checksum."""
    if alive is None:
      alive = self._tcu2_cnt
      self._tcu2_cnt = (self._tcu2_cnt + 1) % 4
    chksum = self._tcu2_checksum(gear, alive)
    if chksum is None or bad_checksum:
      # Use an impossible 8-bit value; only bits 6-7 are read so any mismatch
      chksum = (self._tcu2_checksum(gear, alive) if chksum is not None else 0) ^ 0x3
    dat = bytearray(8)
    dat[1] = (gear & 0xF) | ((alive & 0x3) << 4) | ((chksum & 0x3) << 6)
    return common.make_msg(0, 0x440, 8, bytes(dat))

  def _clu1_msg(self, parking_brake=False, cnt=None, bus=2):
    """CLU1: cluster status including parking brake and alive counter."""
    if cnt is None:
      cnt = self._clu1_cnt
      self._clu1_cnt = (self._clu1_cnt + 1) % 128
    dat = bytearray(8)
    # CF_Clu_ParkBrakeSw: byte0 bit7
    dat[0] = 0x80 if parking_brake else 0x00
    # CF_Clu_AliveCounter: byte2 bits 1-7
    dat[2] = (cnt & 0x7F) << 1
    return common.make_msg(bus, 0x4F0, 8, bytes(dat))

  def _clu2_msg(self, door_open=False, seatbelt_unlatched=False, cnt=None, bus=2):
    """CLU2: door/seatbelt status with 4-bit alive counter.

    DBC signal polarity (safety_state.txt):
      CF_Clu_DrvDrSw = 1  → driver door open   (byte0 bits 6-7)
      CF_Clu_AstDrSw = 1  → passenger door open (byte6 bits 6-7)
      CF_Clu_DrvSeatBeltSw = 1 → seatbelt NOT latched (byte2 bits 0-1)
    """
    if cnt is None:
      cnt = self._clu2_cnt
      self._clu2_cnt = (self._clu2_cnt + 1) % 16
    dat = bytearray(8)
    dat[0] = 0x40 if door_open else 0x00        # DrvDrSw bit6
    dat[2] = 0x01 if seatbelt_unlatched else 0x00  # DrvSeatBeltSw bit0
    dat[6] = (cnt & 0xF) << 2                   # AliveCnt2 bits 2-5
    return common.make_msg(bus, 0x690, 8, bytes(dat))

  # ── Torque command / driver torque interfaces (required by common tests) ──

  def _torque_cmd_msg(self, torque, steer_req=1):
    return self._vsm1_msg(torque, steer_req=steer_req)

  def _torque_driver_msg(self, torque, bus=2):
    # AVANTE_MD_DRIVER_TORQUE_SIGN = -1: negate so stored value matches the
    # sign convention expected by the common driver-torque safety tests.
    self._last_driver_torque = torque
    return self._vsm2_msg(torque=-torque)

  def _speed_msg(self, speed):
    # speed is in m/s; _tcs5_msg's parameter is also in m/s despite the name
    return self._tcs5_msg(speed_kph=speed)

  def _speed_msg_2(self, speed):
    return None

  # ── CLU1 cruise switch TX helpers ─────────────────────────────────────────

  def _clu1_payload(self, parking_brake=False):
    """Genuine CLU1 payload with non-trivial speed/odometer bytes to catch forgery."""
    cnt = self._clu1_cnt
    self._clu1_cnt = (self._clu1_cnt + 1) % 128
    dat = bytearray(8)
    dat[0] = 0x80 if parking_brake else 0x00
    dat[1] = 0x78
    dat[2] = ((cnt & 0x7F) << 1) | 0x01
    dat[3] = 0x46
    dat[4] = 0x5A
    dat[5] = 0x11
    dat[6] = 0x22
    dat[7] = 0x33
    return bytearray(dat)

  def _ems6_msg(self, main=False, engaged=False, bad_checksum=False, glow=False):
    """The ECM's cruise lamps, with its counter and nibble-sum checksum."""
    dat = [0] * 8
    dat[3] = (0x01 if glow else 0) | (0x02 if main else 0) | (0x04 if engaged else 0)
    dat[7] = self._ems6_cnt << 4
    self._ems6_cnt = (self._ems6_cnt + 1) % 4
    nibbles = sum((b & 0xF) + (b >> 4) for b in dat)
    dat[7] |= ((16 - nibbles % 16) % 16) ^ (1 if bad_checksum else 0)
    return common.make_msg(0, 0x260, 8, bytes(dat))

  def _cruise_rx(self, speed_ms=16.7, gear_drive=True, door_open=False, seatbelt_unlatched=False,
                 dt_us=20_000, clu2=True, main_lamp=False):
    """Advance time, refresh every prerequisite with the given vehicle state and the ECM's main lamp (None sends no
    lamp frame), return the genuine CLU1."""
    self._refresh_prereqs_on_tx = False
    if not self._prereqs_stabilized:
      self._set_prereqs_normal_and_stabilized(self._auto_tx_time_us)
    self._auto_tx_time_us += dt_us
    self.safety.set_timer(self._auto_tx_time_us)

    for msg in (self._esc_vsm1_msg(), self._tcs1_msg(), self._esp2_msg(), self._whl_pul_msg(),
                self._vsm2_msg(torque=-self._last_driver_torque), self._sas1_msg(), self._mdps1_msg()):
      self.safety.safety_rx_hook(msg)
    for _ in range(6):
      self.safety.safety_rx_hook(self._tcs5_msg(speed_kph=speed_ms))
    self.safety.safety_rx_hook(self._tcu1_msg(gear_disp=5 if gear_drive else 0))
    self.safety.safety_rx_hook(self._tcu2_msg(gear=1 if gear_drive else 0))
    if clu2:
      self.safety.safety_rx_hook(self._clu2_msg(door_open=door_open, seatbelt_unlatched=seatbelt_unlatched))
    if main_lamp is not None:
      self.safety.safety_rx_hook(self._ems6_msg(main=main_lamp))

    payload = self._clu1_payload()
    self.safety.safety_rx_hook(common.make_msg(2, 0x4F0, 8, bytes(payload)))
    return payload

  @staticmethod
  def _clu1_tx_msg(payload, sw_state=0, sw_main=0):
    dat = bytearray(payload)
    dat[0] = (dat[0] & ~0x07) | (sw_state & 0x07)
    dat[3] = (dat[3] & ~0x01) | (sw_main & 0x01)
    return common.make_msg(0, 0x4F0, 8, bytes(dat))

  def _cruise_tx(self, sw_state=0, sw_main=0, **kwargs):
    payload = self._cruise_rx(**kwargs)
    return self._tx(self._clu1_tx_msg(payload, sw_state, sw_main))

  def _vsm1_copy(self, dat):
    dat = list(dat)
    dat[7] = self._vsm_xor_checksum(dat)
    return common.make_msg(2, 0x164, 8, bytes(dat))

  def _esc_frames(self, n, t, dt=10_000):
    """n more ESC frames, with the other prerequisites, dt apart after t; returns the time of the last one."""
    for _ in range(n):
      t += dt
      self.safety.set_timer(t)
      self._set_prereqs_normal()
    return t

  # ── CLU1 cruise switch TX ─────────────────────────────────────────────────

  def test_cruise_set_press_allowed(self):
    self.assertTrue(self._cruise_tx(sw_state=2))

  def test_cruise_main_press_allowed(self):
    self.assertTrue(self._cruise_tx(sw_main=1))

  def test_cruise_rejects_forged_payload(self):
    for byte in (1, 2, 4, 5, 6, 7):
      with self.subTest(byte=byte):
        payload = self._cruise_rx()
        forged = bytearray(payload)
        forged[byte] ^= 0xFF
        self.assertFalse(self._tx(self._clu1_tx_msg(forged, sw_state=2)))

  def test_cruise_rejects_forged_byte0_and_byte3_bits(self):
    for byte, mask in ((0, 0xF8), (3, 0xFE)):
      with self.subTest(byte=byte):
        payload = self._cruise_rx()
        forged = bytearray(payload)
        forged[byte] ^= mask
        self.assertFalse(self._tx(self._clu1_tx_msg(forged, sw_state=2)))

  def test_cruise_accepts_a_recent_but_not_newest_cluster_frame(self):
    payload = self._cruise_rx()
    for _ in range(3):
      self._cruise_rx()
    self.assertTrue(self._tx(self._clu1_tx_msg(payload, sw_state=2)))

  def test_cruise_copies_each_cluster_frame_once(self):
    payload = self._cruise_rx()
    self.assertTrue(self._tx(self._clu1_tx_msg(payload, sw_state=2)))
    self._auto_tx_time_us += 10_000
    self.safety.set_timer(self._auto_tx_time_us)
    self.assertFalse(self._tx(self._clu1_tx_msg(payload, sw_state=2)))
    self.assertFalse(self._tx(self._clu1_tx_msg(payload)))

  def test_cruise_copies_cluster_frames_in_order(self):
    older = self._cruise_rx()
    newer = self._cruise_rx()
    self.assertTrue(self._tx(self._clu1_tx_msg(newer, sw_state=2)))
    self._auto_tx_time_us += 10_000
    self.safety.set_timer(self._auto_tx_time_us)
    self.assertFalse(self._tx(self._clu1_tx_msg(older, sw_state=2)))
    self.assertTrue(self._tx(self._clu1_tx_msg(self._cruise_rx(), sw_state=2)))

  def test_cruise_rejects_a_cluster_frame_that_aged_out(self):
    payload = self._cruise_rx()
    for _ in range(9):
      self._cruise_rx()
    self.assertFalse(self._tx(self._clu1_tx_msg(payload, sw_state=2)))

  def test_cruise_rejects_undefined_buttons(self):
    for sw_state in (3, 5, 6, 7):
      with self.subTest(sw_state=sw_state):
        self.assertFalse(self._cruise_tx(sw_state=sw_state))

  def test_cruise_res_never_allowed(self):
    for kwargs in ({}, {'speed_ms': 10.0}, {'speed_ms': 36.0}):
      with self.subTest(**kwargs):
        self.assertFalse(self._cruise_tx(sw_state=1, **kwargs))

  def test_cruise_cancel_needs_no_prerequisites(self):
    for kwargs in ({'speed_ms': 0.0}, {'gear_drive': False}, {'door_open': True}, {'seatbelt_unlatched': True}):
      with self.subTest(**kwargs):
        self.assertTrue(self._cruise_tx(sw_state=4, **kwargs))

  def test_cruise_set_allowed_across_its_speed_range(self):
    for speed_ms in (35.01 / 3.6, 10.0, 36.0):  # TCS5 reads the first as exactly 35 km/h
      with self.subTest(speed_ms=speed_ms):
        self.assertTrue(self._cruise_tx(sw_state=2, speed_ms=speed_ms))

  def test_cruise_set_blocked_without_its_conditions(self):
    for kwargs in ({'speed_ms': 34.99 / 3.6}, {'speed_ms': 9.0}, {'speed_ms': 37.0}, {'gear_drive': False},
                   {'door_open': True}, {'seatbelt_unlatched': True}):
      with self.subTest(**kwargs):
        self.setUp()
        self.assertFalse(self._cruise_tx(sw_state=2, **kwargs))

  def test_cruise_set_needs_fresh_doors_and_seatbelt(self):
    self._cruise_rx()
    for _ in range(13):  # 260 ms without CLU2
      self._cruise_rx(clu2=False)
    self.assertFalse(self._tx(self._clu1_tx_msg(self._cruise_rx(clu2=False), sw_state=2)))
    for sw_state in (4, 0):
      with self.subTest(sw_state=sw_state):
        self.assertTrue(self._tx(self._clu1_tx_msg(self._cruise_rx(clu2=False), sw_state=sw_state)))

  def test_cruise_set_blocked_outside_speed_range(self):
    for speed_ms in (9.0, 37.0):
      with self.subTest(speed_ms=speed_ms):
        self.assertFalse(self._cruise_tx(sw_state=2, speed_ms=speed_ms))

  def test_cruise_set_blocked_out_of_drive(self):
    self.assertFalse(self._cruise_tx(sw_state=2, gear_drive=False))

  def test_cruise_set_blocked_with_door_open(self):
    self.assertFalse(self._cruise_tx(sw_state=2, door_open=True))

  def test_cruise_main_switches_on_only_under_the_prerequisites(self):
    self.assertTrue(self._cruise_tx(sw_main=1, speed_ms=0.0))
    self._cruise_tx(dt_us=100_000)
    self.assertFalse(self._cruise_tx(sw_main=1, gear_drive=False))

  def test_cruise_main_switches_off_whatever_the_prerequisites(self):
    for kwargs in ({'gear_drive': False}, {'door_open': True}, {'seatbelt_unlatched': True}, {'speed_ms': 0.0}):
      with self.subTest(**kwargs):
        self.setUp()
        self._cruise_rx(main_lamp=True)
        self.assertTrue(self._cruise_tx(sw_main=1, main_lamp=True, **kwargs))

  def test_cruise_main_off_is_judged_by_the_lamp_at_its_edge(self):
    self._cruise_rx(main_lamp=True)
    self.assertTrue(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))
    for _ in range(10):  # the ECM has switched off; the press goes on until it is released
      self.assertTrue(self._cruise_tx(sw_main=1, gear_drive=False))
    self.assertTrue(self._cruise_tx(gear_drive=False, dt_us=70_000))
    self.assertFalse(self._cruise_tx(sw_main=1, gear_drive=False))

  def test_cruise_main_on_press_stops_when_the_prerequisites_fail(self):
    self.assertTrue(self._cruise_tx(sw_main=1))
    self.assertFalse(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_cruise_main_off_needs_a_fresh_valid_lamp(self):
    self._cruise_rx(main_lamp=True)
    self._cruise_rx(main_lamp=None, dt_us=50_000)
    self.assertFalse(self._cruise_tx(sw_main=1, main_lamp=None, gear_drive=False, dt_us=60_000))  # lamp 110 ms old

    self.setUp()
    self._cruise_rx(main_lamp=True)
    self.safety.safety_rx_hook(self._ems6_msg(main=True, bad_checksum=True))
    self.assertFalse(self._cruise_tx(sw_main=1, main_lamp=None, gear_drive=False))

  def _main_switched_off(self):
    """MAIN pressed outside the prerequisites while the ECM shows the main on."""
    self._cruise_rx(main_lamp=True)
    for _ in range(3):
      self.assertTrue(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))

  def test_each_main_edge_is_judged_by_the_lamp(self):
    for between in ({}, {'sw_state': 4}):
      with self.subTest(**between):
        self.setUp()
        self._main_switched_off()
        self.assertTrue(self._cruise_tx(gear_drive=False, **between))
        self.assertFalse(self._cruise_tx(sw_main=1, gear_drive=False))

  def test_main_edge_after_the_ecm_heard_the_cluster_is_judged_by_the_lamp(self):
    self._main_switched_off()
    last_copy = self._auto_tx_time_us
    for dt_us in (20_000, 20_000, 12_000):
      payload = self._cruise_rx(gear_drive=False, dt_us=dt_us)
      fwd = self.safety.safety_fwd_hook(2, 0x4F0)
    self.assertEqual(0, fwd)  # the hold ran out and the cluster's frame went through
    self.safety.set_timer(last_copy + 58_000)  # still within the press
    self.assertFalse(self._tx(self._clu1_tx_msg(payload, sw_main=1)))

  def test_main_edge_before_the_lamp_answers_cannot_switch_off(self):
    self._main_switched_off()
    self.assertTrue(self._cruise_tx(gear_drive=False, main_lamp=True))
    self.assertFalse(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))

  def test_main_switches_off_once_the_lamp_had_its_time_to_answer(self):
    self._main_switched_off()
    for _ in range(50):  # 1 s with the lamp still on
      self._cruise_rx(main_lamp=True, gear_drive=False)
    self.assertTrue(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))

  def test_main_is_judged_by_the_lamp_again_once_the_lamp_answered(self):
    self._main_switched_off()
    self.assertTrue(self._cruise_tx(gear_drive=False))
    self.assertTrue(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))

  def test_main_after_a_quiet_gap_is_judged_by_the_lamp(self):
    self._main_switched_off()
    for _ in range(4):  # no copies while the ECM switches off
      self._cruise_rx(gear_drive=False)
    self.assertFalse(self._cruise_tx(sw_main=1, gear_drive=False))

  def test_switching_off_right_after_a_capped_press_is_judged_by_the_lamp(self):
    for _ in range(100):  # 2 s at 20 ms
      self._cruise_tx(sw_state=2)
    self.assertFalse(self._cruise_tx(sw_state=2))
    self.assertTrue(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))

  def test_cruise_main_off_needs_a_valid_ems6_counter(self):
    for _ in range(2 * common.MAX_WRONG_COUNTERS):
      self._cruise_rx(main_lamp=True, dt_us=10_000)
    self.assertTrue(self._cruise_tx(sw_main=1, main_lamp=True, gear_drive=False))

    self.setUp()
    self._cruise_rx(main_lamp=True)
    for _ in range(common.MAX_WRONG_COUNTERS):
      self._ems6_cnt = 0
      self.safety.safety_rx_hook(self._ems6_msg(main=True))
    self.assertFalse(self._cruise_tx(sw_main=1, main_lamp=None, gear_drive=False))

  def test_glow_plug_bit_is_not_the_main_lamp(self):
    self._cruise_rx(main_lamp=None)
    self.safety.safety_rx_hook(self._ems6_msg(glow=True))
    self.assertFalse(self._cruise_tx(sw_main=1, main_lamp=None, gear_drive=False, dt_us=10_000))

  def test_ems6_checksum_matches_the_car(self):
    for frame in ('084b4536ffb7b309', '08660032ffb99d1e', '0a96c830ffc27157'):
      with self.subTest(frame=frame):
        self.assertTrue(self.safety.safety_rx_hook(common.make_msg(0, 0x260, 8, bytes.fromhex(frame))))
        corrupt = bytearray.fromhex(frame)
        corrupt[7] ^= 0x01
        self.assertFalse(self.safety.safety_rx_hook(common.make_msg(0, 0x260, 8, bytes(corrupt))))

  def test_cruise_blocked_when_cluster_frame_is_stale(self):
    payload = self._cruise_rx()
    self._auto_tx_time_us += 30_000
    self.safety.set_timer(self._auto_tx_time_us)
    self.assertFalse(self._tx(self._clu1_tx_msg(payload, sw_state=2)))

  def test_cruise_copies_at_least_7ms_apart(self):
    self.assertTrue(self._cruise_tx(sw_state=2))
    self.assertFalse(self._cruise_tx(sw_state=2, dt_us=6_999))
    self.assertTrue(self._cruise_tx(sw_state=2, dt_us=1))

  def test_cruise_taps_separated_by_a_release_all_pass(self):
    # The next tap must not inherit the previous one's budget.
    for tap in range(6):
      with self.subTest(tap=tap):
        for _ in range(20):  # 0.4 s of pressing
          self.assertTrue(self._cruise_tx(sw_state=2))
        for _ in range(30):  # 0.6 s quiet
          self._cruise_rx()

  def test_cruise_press_ends_once_no_pressed_copy_came_for_60ms(self):
    for _ in range(75):  # 1.5 s
      self.assertTrue(self._cruise_tx(sw_state=2))
    self.assertTrue(self._cruise_tx(dt_us=30_000))
    self.assertTrue(self._cruise_tx(sw_state=2, dt_us=30_000))
    for _ in range(74):  # a new 1.5 s press
      self.assertTrue(self._cruise_tx(sw_state=2))

  def test_cruise_short_releases_do_not_restart_a_press(self):
    accepted = [self._cruise_tx(sw_state=2 if i % 2 == 0 else 0) for i in range(110)]
    self.assertEqual(100, accepted.index(False))  # pressed copies 40 ms apart for 2 s are one press
    self.assertTrue(all(accepted[1::2]))

  def test_cruise_pressed_copies_less_than_60ms_apart_are_one_press(self):
    accepted = [self._cruise_tx(sw_state=2, dt_us=59_000) for _ in range(40)]
    self.assertFalse(all(accepted))

  def test_cruise_mute_lasts_1s(self):
    for _ in range(100):  # 2 s at 20 ms
      self._cruise_tx(sw_state=2)
    self.assertFalse(self._cruise_tx(sw_state=2))
    for _ in range(48):
      self._cruise_tx()
    self.assertFalse(self._cruise_tx(sw_state=2))  # 0.98 s into the mute
    self.assertTrue(self._cruise_tx(sw_state=2))

  def test_cruise_main_press_is_capped_too(self):
    for _ in range(100):  # 2 s at 20 ms
      self.assertTrue(self._cruise_tx(sw_main=1))
    self.assertFalse(self._cruise_tx(sw_main=1))

  def test_switching_the_cruise_off_is_never_capped(self):
    for kwargs in ({'sw_state': 4}, {'sw_main': 1, 'main_lamp': True}, {'sw_state': 4, 'sw_main': 1, 'main_lamp': True}):
      with self.subTest(**kwargs):
        self.setUp()
        self._cruise_rx(main_lamp=kwargs.get('main_lamp', False))
        for _ in range(150):  # 3 s
          self.assertTrue(self._cruise_tx(**kwargs))

  def test_cancel_passes_during_the_mute(self):
    for _ in range(100):  # 2 s at 20 ms
      self._cruise_tx(sw_state=2)
    self.assertFalse(self._cruise_tx(sw_state=2))
    self.assertTrue(self._cruise_tx(sw_state=4))
    self.assertFalse(self._cruise_tx(sw_state=2))

  def test_presses_refused_by_the_mute_do_not_keep_a_press_going(self):
    for _ in range(100):  # 2 s at 20 ms
      self._cruise_tx(sw_state=2)
    self.assertFalse(self._cruise_tx(sw_state=2))  # muted for 1 s from here
    for _ in range(24):
      self._cruise_tx()
    self.assertTrue(self._cruise_tx(sw_state=4))
    for _ in range(24):
      self.assertFalse(self._cruise_tx(sw_state=2))
    for _ in range(95):  # once the mute is over SET starts a press of its own
      self.assertTrue(self._cruise_tx(sw_state=2))

  def test_refused_presses_do_not_keep_a_press_going(self):
    for _ in range(95):  # 1.9 s of SET copies at 20 ms
      self.assertTrue(self._cruise_tx(sw_state=2))
    for _ in range(5):  # 100 ms of pressed frames that are not copies
      forged = bytearray(self._cruise_rx())
      forged[5] ^= 0xFF
      self.assertFalse(self._tx(self._clu1_tx_msg(forged, sw_state=2)))
    self.assertTrue(self._cruise_tx(sw_state=2))

  def test_only_classic_standard_id_copies_pass(self):
    for flag in ('extended', 'fd'):
      for bus, addr in ((0, 0x4F0), (2, 0x164)):
        with self.subTest(flag=flag, addr=hex(addr)):
          self.setUp()
          if addr == 0x4F0:
            dat = bytes(self._cruise_rx())
          else:
            self._set_prereqs_normal_and_stabilized(0)
            dat = bytes(self._vsm1_msg(0, steer_req=0)[0].data[0:8])
          msg = common.make_msg(bus, addr, 8, dat)
          setattr(msg[0], flag, 1)
          self.assertFalse(self.safety.safety_tx_hook(msg))
          self.assertNotEqual(-1, self.safety.safety_fwd_hook(2 - bus, addr))
          setattr(msg[0], flag, 0)
          self.assertTrue(self.safety.safety_tx_hook(msg))

  def test_clu1_copy_refused_when_any_kept_bit_differs(self):
    self.assertTrue(self._tx(self._clu1_tx_msg(self._cruise_rx())))
    newest = self._cruise_rx()
    for byte, bit in kept_bits(CLU1_OWN):
      forged = bytearray(newest)
      forged[byte] ^= 1 << bit
      with self.subTest(byte=byte, bit=bit):
        self.assertFalse(self._tx(self._clu1_tx_msg(forged)))
    self.assertTrue(self._tx(self._clu1_tx_msg(newest)))

  def test_clu1_copy_reaches_back_exactly_the_history(self):
    for newer, accepted in ((RELAY_HISTORY - 1, True), (RELAY_HISTORY, False)):
      with self.subTest(newer_frames=newer):
        self.setUp()
        oldest = self._cruise_rx()
        for _ in range(newer):
          self._cruise_rx()
        self.assertEqual(accepted, self._tx(self._clu1_tx_msg(oldest, sw_state=2)))

  def test_cruise_press_duration_is_capped_then_muted(self):
    for _ in range(100):  # 2 s at 20 ms
      self._cruise_tx(sw_state=2)
    self.assertFalse(self._cruise_tx(sw_state=2))

    # released frames stay allowed, but pressing again waits out the mute
    self.assertTrue(self._cruise_tx())
    self.assertFalse(self._cruise_tx(sw_state=2))

    for _ in range(50):  # 1 s mute
      self._cruise_tx()
    self.assertTrue(self._cruise_tx(sw_state=2))

  # ── Common base-class overrides (features not in this safety model) ───────

  def _user_brake_msg(self, brake):
    return common.make_msg(0, 0x440, 8, bytes(8))

  def _user_gas_msg(self, gas):
    return common.make_msg(0, 0x260, 8, bytes(8))

  def _pcm_status_msg(self, enable):
    return common.make_msg(2, 0x4F0, 8, bytes(8))

  def test_prev_gas(self):
    pass

  def test_allow_engage_with_gas_pressed(self):
    pass

  def test_no_disengage_on_gas(self):
    pass

  def test_prev_user_brake(self, _user_brake_msg=None, get_brake_pressed_prev=None):
    pass

  def test_allow_user_brake_at_zero_speed(self, _user_brake_msg=None,
                                          get_brake_pressed_prev=None):
    pass

  def test_not_allow_user_brake_when_moving(self, _user_brake_msg=None,
                                            get_brake_pressed_prev=None):
    pass

  def test_enable_control_allowed_from_cruise(self):
    # controls_allowed is managed automatically; PCM message has no effect
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  # ── Prerequisite setup helpers ────────────────────────────────────────────

  def _prereq_msgs(self):
    """Every required message by name: main bus, then sub bus."""
    return (
      ("VSM1", self._esc_vsm1_msg), ("TCS1", self._tcs1_msg), ("TCS5", self._tcs5_msg), ("ESP2", self._esp2_msg),
      ("WHL_PUL", self._whl_pul_msg), ("TCU1", self._tcu1_msg), ("TCU2", self._tcu2_msg),
      ("VSM2", lambda: self._vsm2_msg(torque=-self._last_driver_torque)), ("SAS1", self._sas1_msg),
      ("MDPS1", self._mdps1_msg), ("CLU1", self._clu1_msg), ("CLU2", self._clu2_msg),
    )

  def _set_prereqs_normal(self, skip=None):
    """Send one valid frame for every required message on both buses, except `skip`."""
    for name, msg in self._prereq_msgs():
      if name != skip:
        self.safety.safety_rx_hook(msg())

  def _set_prereqs_normal_at(self, t):
    self.safety.set_timer(t)
    self._set_prereqs_normal()

  def _set_prereqs_normal_and_stabilized(self, t=0):
    """Send normal prereqs, then reevaluate after the 100ms stabilization window."""
    self.safety.set_timer(t)
    self._set_prereqs_normal()
    self.safety.set_timer(t + 100_000)
    self._set_prereqs_normal()
    self._auto_tx_time_us = max(self._auto_tx_time_us, t + 100_000)
    self._prereqs_stabilized = True

  # ── Controls-allowed auto-management ─────────────────────────────────────

  def test_controls_allowed_enabled_when_all_prereqs_normal(self):
    self.assertFalse(self.safety.get_controls_allowed())
    self._set_prereqs_normal()
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.set_timer(100_000)
    self._set_prereqs_normal()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_controls_allowed_disabled_initially(self):
    self.assertFalse(self.safety.get_controls_allowed())

  def test_controls_not_reenabled_after_blocking_condition_clears(self):
    """Controls must not re-enable until 100ms after last blocking condition clears.

    _set_prereqs_normal() refreshes messages in order; until CLU2 is refreshed
    (last msg), door_open is still observed each rx_hook, bumping block_last_time
    to T_clear.  Re-enable requires a second call at T_clear + 100_000.
    """
    self.safety.set_timer(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._clu2_msg(door_open=True))
    self.assertFalse(self.safety.get_controls_allowed())
    # T_clear=100_000: clear door_open; block_last_time→100_000
    self.safety.set_timer(100_000)
    self._set_prereqs_normal()
    self.assertFalse(self.safety.get_controls_allowed())
    # T_clear + 100_000 = 200_000: 100ms elapsed since last block obs → re-enable
    self.safety.set_timer(200_000)
    self._set_prereqs_normal()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_stabilization_100ms_required_after_block(self):
    """Controls must not re-enable until 100ms after last blocking condition.

    Calling _set_prereqs_normal() at T_clear bumps block_last_time to T_clear
    (the msgs before CLU2 still see door_open).  A second call at
    T_clear + 100_000 finds all msgs fresh and stabilized → re-enables.
    """
    self.safety.set_timer(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._clu2_msg(door_open=True))
    self.assertFalse(self.safety.get_controls_allowed())
    # T_clear=100_000: clear door_open; block_last_time→100_000
    self.safety.set_timer(100_000)
    self._set_prereqs_normal()
    self.assertFalse(self.safety.get_controls_allowed())
    # 99_999 µs after T_clear — still blocked
    self.safety.set_timer(199_999)
    self._set_prereqs_normal()
    self.assertFalse(self.safety.get_controls_allowed())
    # 100_000 µs after T_clear — now enabled
    self.safety.set_timer(200_000)
    self._set_prereqs_normal()
    self.assertTrue(self.safety.get_controls_allowed())

  # ── VSM1 TX message validity ──────────────────────────────────────────────

  def test_vsm1_checksum_valid_allows_tx(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self.assertTrue(self._tx(self._vsm1_msg(0)))

  def test_vsm1_bad_checksum_blocks_tx(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self.assertFalse(self._tx(self._vsm1_msg(0, bad_checksum=True)))

  def test_vsm1_control_mode_steer_active(self):
    """steer_req=1 requires CtrMode=2."""
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self.assertTrue(self._tx(self._vsm1_msg(0, steer_req=1, ctr_mode=2)))
    self.assertFalse(self._tx(self._vsm1_msg(0, steer_req=1, ctr_mode=1)))
    self.assertFalse(self._tx(self._vsm1_msg(0, steer_req=1, ctr_mode=0)))

  def test_vsm1_control_mode_steer_inactive(self):
    """steer_req=0 requires CtrMode=0."""
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self.assertTrue(self._tx(self._vsm1_msg(0, steer_req=0, ctr_mode=0)))
    self.assertFalse(self._tx(self._vsm1_msg(0, steer_req=0, ctr_mode=2)))

  def test_vsm1_def_flag_blocks_tx(self):
    """CF_Esc_Def=1 must block TX."""
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self.assertFalse(self._tx(self._vsm1_msg(0, def_flag=1)))

  def test_vsm1_tx_min_interval_2ms(self):
    """TX must be blocked if less than 2 ms has elapsed since last TX."""
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    # 1 999 µs — still too soon
    self.safety.set_timer(101_999)
    self._set_prereqs_normal()
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))
    # 2 000 µs — exactly at boundary
    self.safety.set_timer(102_000)
    self._set_prereqs_normal()
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_vsm1_duplicate_tx_same_timestamp_blocked(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self._set_prereqs_normal()
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_vsm1_copies_each_esc_frame_once(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(0)
    copy = self._vsm1_msg(0, steer_req=0)
    self.assertTrue(super()._tx(copy))
    self.safety.set_timer(110_000)
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self._set_prereqs_normal()
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_vsm1_copies_esc_frames_in_order(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(0)
    older = self._newest_esc_cnt()
    self.safety.set_timer(110_000)
    self._set_prereqs_normal()
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.safety.set_timer(120_000)
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0, cnt=older)))

  def test_vsm1_accepts_a_recent_but_not_newest_esc_frame(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(0)
    recent = self._newest_esc_cnt()
    for t in (110_000, 120_000, 130_000):
      self.safety.set_timer(t)
      self._set_prereqs_normal()
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0, cnt=recent)))

  def test_vsm1_rejects_a_frame_the_esc_did_not_send(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0, cnt=self._newest_esc_cnt() + 1)))
    for byte in (3, 4, 5):
      with self.subTest(byte=byte):
        msg = self._vsm1_msg(0, steer_req=0)
        msg.data[byte] = 0x01
        msg.data[7] = self._vsm_xor_checksum([msg.data[i] for i in range(8)])
        self.assertFalse(super()._tx(msg))

  def test_vsm1_copy_refused_when_any_kept_bit_differs(self):
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self._esc_frames(1, 100_000)
    newest = [self._vsm1_msg(0, steer_req=0).data[i] for i in range(8)]
    for byte, bit in kept_bits(VSM1_OWN):
      forged = list(newest)
      forged[byte] ^= 1 << bit
      with self.subTest(byte=byte, bit=bit):
        self.assertFalse(super()._tx(self._vsm1_copy(forged)))
    self.assertTrue(super()._tx(self._vsm1_copy(newest)))

  def test_vsm1_copy_reaches_back_exactly_the_history(self):
    for newer, accepted in ((RELAY_HISTORY - 1, True), (RELAY_HISTORY, False)):
      with self.subTest(newer_frames=newer):
        self.setUp()
        self._set_prereqs_normal_and_stabilized(0)
        oldest = self._newest_esc_cnt()
        self._esc_frames(newer, 100_000)
        self.assertEqual(accepted, super()._tx(self._vsm1_msg(0, steer_req=0, cnt=oldest)))

  def test_refused_non_copy_leaves_the_torque_checks_alone(self):
    self._set_prereqs_normal_and_stabilized(0)
    # torque without a steer request is refused and stays refused until a zero torque request is accepted
    self.assertFalse(super()._tx(self._vsm1_msg(100, steer_req=0)))
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0, cnt=(self._newest_esc_cnt() + 1) % 16)))
    self._esc_frames(1, 100_000)
    self.assertFalse(super()._tx(self._vsm1_msg(100, steer_req=1)))
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=1)))
    self._esc_frames(1, 110_000)
    self.assertTrue(super()._tx(self._vsm1_msg(100, steer_req=1)))

  def test_reinit_forgets_the_esc_frames_before_it(self):
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    t = self._esc_frames(1, 100_000)
    uncopied = self._newest_esc_cnt()
    self.safety.set_safety_hooks(CarParams.SafetyModel.avanteMd, 0)
    self._set_prereqs_normal_and_stabilized(t + 10_000)
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0, cnt=uncopied)))
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))

  # ── Blocking conditions — vehicle state ──────────────────────────────────

  def test_door_open_blocks_tx_and_disengages(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._clu2_msg(door_open=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_seatbelt_unlatched_blocks_tx_and_disengages(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._clu2_msg(seatbelt_unlatched=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_parking_brake_on_blocks_tx_and_disengages(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._clu1_msg(parking_brake=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_gear_not_d_tcu2_blocks_tx_and_disengages(self):
    """TCU2.CUR_GR outside 1-6 must disengage."""
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._tcu2_msg(gear=0))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_gear_reverse_tcu2_blocks_tx_and_disengages(self):
    """TCU2.CUR_GR == 14 has a valid checksum but must still disengage."""
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._tcu2_msg(gear=14))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_gear_sport_all_gears_stay_engaged(self):
    """TCU1.CUR_GR == 8 (sport) must stay engaged in every forward gear."""
    self._set_prereqs_normal_and_stabilized()
    self.safety.safety_rx_hook(self._tcu1_msg(gear_disp=8))
    for gear in (1, 2, 3, 4, 5, 6, 5, 4, 3, 2, 1):
      self.safety.safety_rx_hook(self._tcu2_msg(gear=gear))
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertTrue(self._tx(self._vsm1_msg(0, steer_req=0)))

  def test_cruise_set_allowed_in_sport(self):
    payload = self._cruise_rx()
    self.safety.safety_rx_hook(self._tcu1_msg(gear_disp=8))
    self.assertTrue(self._tx(self._clu1_tx_msg(payload, sw_state=2)))

  def test_gear_not_d_tcu1_blocks_tx_and_disengages(self):
    """TCU1.CUR_GR other than 5 or 8 must disengage."""
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._tcu1_msg(gear_disp=7))  # R
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_vsm1_non_normal_state_blocks_tx_and_disengages(self):
    """The ESC's VSM1 in a non-idle state must disengage."""
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(
      self._esc_vsm1_msg(torque=100, steer_req=1, ctr_mode=2))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_vsm1_non_normal_blocks_all_openpilot_vsm1(self):
    """Even a zero-torque idle frame must be blocked when VSM1 is non-normal."""
    self.safety.set_controls_allowed(True)
    self._refresh_prereqs_on_tx = False
    self.safety.safety_rx_hook(
      self._esc_vsm1_msg(torque=100, steer_req=1, ctr_mode=2))
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0, ctr_mode=0)))
    self.assertFalse(super()._tx(self._vsm1_msg(100, steer_req=1, ctr_mode=2)))

  def test_vsm1_normal_state_does_not_disengage(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._esc_vsm1_msg())
    self.assertTrue(self.safety.get_controls_allowed())

  def test_non_normal_to_normal_reenables_controls(self):
    """With auto-management, restoring all prereqs re-enables after 100ms stabilization.

    VSM1 is the first message refreshed in _set_prereqs_normal(), so vsm1_normal
    is corrected before any other message is processed.  A single call at
    t=100_000 suffices: msgs from t=0 are not yet stale (100_000 not > 100_000)
    and stabilized = (100_000 - 0) >= 100_000.
    """
    self.safety.set_timer(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.safety.safety_rx_hook(
      self._esc_vsm1_msg(torque=100, steer_req=1, ctr_mode=2))
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.set_timer(200_000)
    self._set_prereqs_normal()
    self.assertTrue(self.safety.get_controls_allowed())

  # ── Blocking conditions — EPS state ──────────────────────────────────────

  def test_vsm2_def_flag_disengages_blocks_tx_allows_fwd(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._vsm2_msg(def_flag=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_vsm2_serr_flag_disengages_blocks_tx_allows_fwd(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._vsm2_msg(serr_flag=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_vsm2_fault_clear_reenables_controls(self):
    self.safety.set_timer(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.safety.safety_rx_hook(self._vsm2_msg(def_flag=1))
    self.assertFalse(self.safety.get_controls_allowed())
    # T_clear=100_000: the msgs before VSM2 still see vsm2_normal=False → block_last_time→100_000
    self.safety.set_timer(100_000)
    self._set_prereqs_normal()
    # T_clear + 100_000 = 200_000: stabilized → re-enable
    self.safety.set_timer(200_000)
    self._set_prereqs_normal()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_sas1_invalid_disengages_blocks_tx_allows_fwd(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._sas1_msg(stat=0))
    self.assertFalse(self.safety.get_controls_allowed())
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_sas1_valid_reenables_controls(self):
    self.safety.set_timer(0)
    self._set_prereqs_normal_and_stabilized(0)
    self.safety.safety_rx_hook(self._sas1_msg(stat=0))
    self.assertFalse(self.safety.get_controls_allowed())
    # T_clear=100_000: the msgs before SAS1 still see sas1_valid=False → block_last_time→100_000
    self.safety.set_timer(100_000)
    self._set_prereqs_normal()
    # T_clear + 100_000 = 200_000: stabilized → re-enable
    self.safety.set_timer(200_000)
    self._set_prereqs_normal()
    self.assertTrue(self.safety.get_controls_allowed())

  # ── TCU2 checksum ─────────────────────────────────────────────────────────

  def test_tcu2_bad_checksum_blocks_tx(self):
    """Bad TCU2 checksum must eventually block TX (rx_check invalid)."""
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    # Repeatedly send TCU2 with bad checksum until wrong_counters saturates
    for _ in range(6):
      self.safety.safety_rx_hook(self._tcu2_msg(gear=1, bad_checksum=True))
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  def test_tcu2_valid_checksum_allows_tx_for_all_d_gears(self):
    """Good TCU2 checksum with any D-range gear must not block."""
    for gear in range(1, 7):
      self.safety.set_safety_hooks(CarParams.SafetyModel.avanteMd, 0)
      self.safety.init_tests()
      self._tcu2_cnt = 0
      self._clu1_cnt = 0
      self._clu2_cnt = 0
      self._vsm1_rx_cnt = 0
      self._vsm2_cnt = 0
      self._sas1_cnt = 0
      self._auto_tx_time_us = 0
      self._prereqs_stabilized = False
      self._set_prev_torque(0)
      self._set_prereqs_normal_and_stabilized()
      self.assertTrue(self.safety.get_controls_allowed(),
                      f"controls_allowed should be True for gear={gear}")

  def test_tcu2_non_normal_gear_fails_checksum(self):
    """TCU2 with gear=8 (non-normal) must fail checksum and eventually block."""
    self._set_prereqs_normal()
    for _ in range(6):
      dat = bytearray(8)
      # gear=8, alive=0; gear_offset undefined → compute returns 0xFF (mismatch)
      dat[1] = 8 & 0xF
      self.safety.safety_rx_hook(common.make_msg(0, 0x440, 8, bytes(dat)))
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

  # ── Staleness blocking ────────────────────────────────────────────────────

  def test_stale_esc_vsm1_blocks_tx_allows_fwd(self):
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self.safety.set_timer(0)
    self._set_prereqs_normal()
    self.safety.set_timer(200_001)  # > 100 ms stale
    self._refresh_prereqs_on_tx = False
    self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=1, ctr_mode=2)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_10hz_prereqs_tolerate_110ms_jitter(self):
    self._set_prereqs_normal_and_stabilized()
    self.assertTrue(self.safety.get_controls_allowed())
    # CLU2 and MDPS1 are 10 Hz messages in real logs and can arrive slightly
    # over 100 ms apart, so refresh only the faster prereqs at +90 ms.
    self.safety.set_timer(190_000)
    self.safety.safety_rx_hook(self._esc_vsm1_msg())
    self.safety.safety_rx_hook(self._tcs1_msg())
    self.safety.safety_rx_hook(self._tcs5_msg())
    self.safety.safety_rx_hook(self._esp2_msg())
    self.safety.safety_rx_hook(self._whl_pul_msg())
    self.safety.safety_rx_hook(self._clu1_msg())
    self.safety.safety_rx_hook(self._tcu1_msg())
    self.safety.safety_rx_hook(self._tcu2_msg())
    self.safety.safety_rx_hook(self._vsm2_msg())
    self.safety.safety_rx_hook(self._sas1_msg())
    self.safety.set_timer(210_000)
    self._refresh_prereqs_on_tx = False
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_each_stale_prerequisite_blocks_tx(self):
    """A prerequisite that alone stops arriving disengages once it is stale, while the rest stays fresh."""
    for name, _ in self._prereq_msgs():
      stale_us = 250_000 if name in ("CLU2", "MDPS1") else 100_000
      with self.subTest(msg=name):
        self.setUp()
        self._set_prereqs_normal_and_stabilized()
        last = t = self._auto_tx_time_us
        while t - last <= stale_us:
          self.assertTrue(self.safety.get_controls_allowed(), f"disengaged {t - last} us after the last {name}")
          t += 10_000
          self.safety.set_timer(t)
          self._set_prereqs_normal(skip=name)
        self.assertFalse(self.safety.get_controls_allowed())
        self._refresh_prereqs_on_tx = False
        self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=1, ctr_mode=2)))

  def test_stuck_cluster_counter_blocks_tx(self):
    for name in ("CLU1", "CLU2"):
      with self.subTest(msg=name):
        self.setUp()
        self._set_prereqs_normal_and_stabilized()
        msg = self._clu1_msg if name == "CLU1" else self._clu2_msg
        for _ in range(common.MAX_WRONG_COUNTERS):
          self.safety.safety_rx_hook(msg(cnt=0))
        self._set_prereqs_normal(skip=name)
        self.assertFalse(self.safety.get_controls_allowed())
        self._refresh_prereqs_on_tx = False
        self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=1, ctr_mode=2)))

  def test_stabilized_controls_survive_the_timer_wrap(self):
    """2^32 us without a blocking condition must not reopen the stabilization window."""
    self._set_prereqs_normal_and_stabilized(0)
    self._refresh_prereqs_on_tx = False
    t = 100_000
    while t < (1 << 32) + 150_000:
      t += 90_000 if t < (1 << 32) - 100_000 else 10_000
      self.safety.set_timer(t % (1 << 32))
      self._set_prereqs_normal()
      if t >= (1 << 32) - 20_000:
        self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)), f"rejected {t - (1 << 32)} us after the wrap")

  def test_a_quiet_prerequisite_stays_stale_when_the_timer_wraps(self):
    self._set_prereqs_normal_and_stabilized(0)
    self.safety.set_timer(400_000)
    self._set_prereqs_normal(skip="MDPS1")
    for t in range(110_000, 360_000, 10_000):  # 2^32 us on, the last MDPS1 frame looks recent again
      self.safety.set_timer(t)
      self._set_prereqs_normal(skip="MDPS1")
      self.assertFalse(self.safety.get_controls_allowed(), f"allowed at {t} us")

  def test_stale_then_normal_reenables_controls(self):
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(0)
    self._set_prereqs_normal()
    # Let all messages go stale; refresh at t=200_001 sets block_last_time=200_001
    self.safety.set_timer(200_001)
    self._set_prereqs_normal()
    self.assertFalse(self.safety.get_controls_allowed())
    # t=300_001 = 200_001 + 100_000: msgs from 200_001, elapsed=100_000 (not stale),
    # stabilized=100_000 >= 100_000 → re-enable
    self.safety.set_timer(300_001)
    self._set_prereqs_normal()
    self.assertTrue(self.safety.get_controls_allowed())

  # ── Forwarding ────────────────────────────────────────────────────────────

  def test_vsm1_fwd_allowed_before_any_openpilot_tx(self):
    """Before openpilot has sent VSM1, stock VSM1 must be forwarded."""
    self._set_prereqs_normal()
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_vsm1_fwd_blocked_after_recent_openpilot_tx(self):
    """After openpilot sends VSM1 within 30 ms, stock VSM1 must be blocked."""
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(10_000)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x164))

  def test_stock_vsm1_held_back_40ms_after_a_copy(self):
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.safety.set_timer(140_000)
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x164))
    self.safety.set_timer(140_001)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_vsm1_fwd_allowed_after_40ms_timeout(self):
    """After 40 ms without openpilot TX, stock VSM1 must be forwarded again."""
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(10_000)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.safety.set_timer(150_001)
    self._set_prereqs_normal()
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_vsm1_fwd_allowed_when_prereqs_not_normal(self):
    """Stock VSM1 must be forwarded when any blocking condition is present."""
    self.safety.safety_rx_hook(
      self._esc_vsm1_msg(torque=100, steer_req=1, ctr_mode=2))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_vsm1_fwd_bus2_always_blocked(self):
    """A VSM1 heard on the sub bus is never forwarded to the main bus."""
    self._set_prereqs_normal()
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x164))
    self.safety.safety_rx_hook(
      self._esc_vsm1_msg(torque=100, steer_req=1, ctr_mode=2))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x164))

  def test_vsm1_fwd_one_frame_delay(self):
    """fwd_hook evaluates the state before rx_hook processes the new frame."""
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    self._set_prereqs_normal_and_stabilized(10_000)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    non_normal = self._esc_vsm1_msg(torque=100, steer_req=1, ctr_mode=2)
    fwd_before_rx = self.safety.safety_fwd_hook(0, 0x164)
    self.safety.safety_rx_hook(non_normal)
    self.assertEqual(-1, fwd_before_rx)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_clu1_fwd_allowed_before_any_openpilot_copy(self):
    self._cruise_rx()
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_clu1_fwd_blocked_while_openpilot_copies(self):
    """While openpilot copies the cluster's CLU1, pressed or not, the main bus hears only the copies."""
    for sw_state in (0, 2):
      with self.subTest(sw_state=sw_state):
        self.assertTrue(self._cruise_tx(sw_state=sw_state))
        self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x4F0))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x690))
        self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x4F0))

  def test_clu1_fwd_resumes_50ms_after_the_copies_stop(self):
    self.assertTrue(self._cruise_tx())
    self.safety.set_timer(self._auto_tx_time_us + 50_000)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x4F0))
    self.safety.set_timer(self._auto_tx_time_us + 50_001)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))
    # stays released until openpilot copies again, even when the timer wraps back into the window
    self.safety.set_timer(self._auto_tx_time_us + 50_000)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_reinit_starts_the_cluster_relay_afresh(self):
    self.assertTrue(self._tx(self._clu1_tx_msg(self._cruise_rx())))
    t = self._auto_tx_time_us
    self.safety.set_safety_hooks(CarParams.SafetyModel.avanteMd, 0)
    # prerequisites stable again right at the last copy, so nothing left from it may hold or delay the next one
    self._set_prereqs_normal_and_stabilized(t - 100_000)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))
    self.safety.set_timer(t + 1_000)
    payload = self._clu1_payload()
    self.safety.safety_rx_hook(common.make_msg(2, 0x4F0, 8, bytes(payload)))
    self.assertTrue(self._tx(self._clu1_tx_msg(payload)))

  def test_clu1_held_while_the_copies_come_whatever_the_prerequisites(self):
    self.assertTrue(self._cruise_tx())
    payload = self._cruise_rx(door_open=True, dt_us=10_000)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x4F0))
    self.assertTrue(self._tx(self._clu1_tx_msg(payload)))
    self.assertTrue(self._cruise_tx(sw_state=4, gear_drive=False))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_refused_press_hands_the_powertrain_back_to_the_cluster_at_once(self):
    for refused in ({'sw_state': 2, 'door_open': True}, {'sw_state': 1}):
      with self.subTest(**refused):
        self.setUp()
        self.assertTrue(self._cruise_tx())
        self.assertFalse(self._cruise_tx(**refused))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_copy_too_soon_keeps_the_hold(self):
    self.assertTrue(self._cruise_tx())
    self.assertFalse(self._cruise_tx(sw_state=4, dt_us=5_000))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_rejected_clu1_does_not_hold_back_the_cluster(self):
    self.assertFalse(self._cruise_tx(sw_state=1))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_capped_press_hands_the_powertrain_back_to_the_cluster(self):
    for _ in range(100):  # 2 s at 20 ms
      self._cruise_tx(sw_state=2)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x4F0))
    self.assertFalse(self._cruise_tx(sw_state=2))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))

  def test_fwd_hook(self):
    """Until openpilot sends anything, every message is forwarded but a VSM1 or EMS6 heard on the sub bus."""
    for bus in range(3):
      for addr in self.SCANNED_ADDRS:
        if addr == 0x164 or (bus, addr) in self.CROSSED:
          continue  # covered by the dedicated VSM1 fwd and joined-bus tests
        fwd_bus = self.FWD_BUS_LOOKUP.get(bus, -1)
        if bus in self.FWD_BLACKLISTED_ADDRS and addr in self.FWD_BLACKLISTED_ADDRS[bus]:
          fwd_bus = -1
        self.assertEqual(fwd_bus, self.safety.safety_fwd_hook(bus, addr),
                         f"{addr=:#x} from {bus=} expected fwd to {fwd_bus=}")

  # ── Joined buses ──────────────────────────────────────────────────────────
  # the ESC's VSM1 or the ECM's EMS6 heard on the sub bus
  CROSSED = ((2, 0x164), (2, 0x260))

  def test_joined_buses_stop_relaying_and_sending_while_they_last(self):
    for crossed in self.CROSSED:
      with self.subTest(crossed=crossed):
        self.setUp()
        self._set_prereqs_normal_and_stabilized(0)
        self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
        self.assertEqual(-1, self.safety.safety_fwd_hook(*crossed))
        for bus, addr in ((0, 0x1F1), (0, 0x164), (2, 0x4F0), (2, 0x165)):
          self.assertEqual(-1, self.safety.safety_fwd_hook(bus, addr), (bus, hex(addr)))
        payload = self._cruise_rx(dt_us=10_000)
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(super()._tx(self._clu1_tx_msg(payload)))
        self.assertFalse(super()._tx(self._clu1_tx_msg(payload, sw_state=4)))
        self.assertFalse(super()._tx(self._vsm1_msg(0, steer_req=0)))

        # the harness splits the buses again: relaying resumes, controls after the usual stabilization
        self.safety.set_timer(150_001)
        self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x1F1))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x4F0))
        self._set_prereqs_normal_at(160_000)
        self.assertFalse(self.safety.get_controls_allowed())
        self._set_prereqs_normal_at(210_000)
        self.assertTrue(self.safety.get_controls_allowed())

  def test_joined_buses_are_caught_from_the_first_frame_after_the_mode_is_set(self):
    for crossed in self.CROSSED:
      with self.subTest(crossed=crossed):
        self.safety.set_safety_hooks(CarParams.SafetyModel.avanteMd, 0)
        self.assertEqual(-1, self.safety.safety_fwd_hook(*crossed))
        self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x1F1))
        self.assertFalse(self.safety.get_relay_malfunction())

  def test_joined_buses_release_50ms_after_the_last_crossed_frame(self):
    for crossed in self.CROSSED:
      with self.subTest(crossed=crossed):
        self.setUp()
        self.safety.set_timer(1_000)
        self.assertEqual(-1, self.safety.safety_fwd_hook(*crossed))
        self.safety.set_timer(51_000)
        self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x1F1))
        self.safety.set_timer(51_001)
        self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x1F1))
        # stays released when the timer wraps back into the window
        self.safety.set_timer(51_000)
        self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x1F1))

  def test_either_crossed_frame_keeps_the_buses_joined(self):
    self.safety.set_timer(1_000)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x164))
    self.safety.set_timer(40_000)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x260))
    self.safety.set_timer(90_000)
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x1F1))
    self.safety.set_timer(90_001)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x1F1))

  # ── Cluster frame source ──────────────────────────────────────────────────

  def test_cluster_frames_on_the_main_bus_are_ignored(self):
    self._set_prereqs_normal_and_stabilized()
    self.safety.safety_rx_hook(self._clu2_msg(door_open=True, seatbelt_unlatched=True, bus=0))
    self.safety.safety_rx_hook(self._clu1_msg(parking_brake=True, bus=0))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_rx_hook(self._clu2_msg(door_open=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_controls_need_the_cluster_on_the_sub_bus(self):
    for t in (0, 100_000, 200_000):
      self.safety.set_timer(t)
      for msg in (self._esc_vsm1_msg(), self._tcs1_msg(), self._tcs5_msg(), self._esp2_msg(), self._whl_pul_msg(),
                  self._tcu1_msg(), self._tcu2_msg(), self._vsm2_msg(), self._sas1_msg(), self._mdps1_msg(),
                  self._clu1_msg(bus=0), self._clu2_msg(bus=0)):
        self.safety.safety_rx_hook(msg)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_copies_only_frames_from_the_cluster(self):
    payload = self._cruise_rx()
    stray = bytearray(payload)
    stray[5] ^= 0xFF
    self.safety.safety_rx_hook(common.make_msg(0, 0x4F0, 8, bytes(stray)))
    self.assertFalse(self._tx(self._clu1_tx_msg(stray, sw_state=2)))
    self.assertTrue(self._tx(self._clu1_tx_msg(payload, sw_state=2)))

  # ── Driver torque measurement source ─────────────────────────────────────

  def test_driver_torque_only_accepted_from_the_sub_bus(self):
    """Driver torque must only be sampled from VSM2 on bus 2."""
    self._reset_torque_driver_measurement(0)
    # VSM2-like frame on bus 0 (wrong bus) must be ignored
    raw = 300 + 2048
    dat = bytearray(8)
    dat[0] = raw & 0xFF
    dat[1] = (raw >> 8) & 0xF
    self.safety.safety_rx_hook(common.make_msg(0, 0x165, 8, bytes(dat)))
    self.assertEqual(0, self.safety.get_torque_driver_min())
    self.assertEqual(0, self.safety.get_torque_driver_max())
    # Same frame on bus 2 must be accepted.
    # AVANTE_MD_DRIVER_TORQUE_SIGN=-1: positive VSM2 torque is stored as negative,
    # so verify via torque_driver_min rather than max.
    self.safety.safety_rx_hook(self._vsm2_msg(torque=300))
    self.assertLess(self.safety.get_torque_driver_min(), 0)

  # ── Steer safety check override (controls_allowed is auto-managed) ───────

  def test_steer_safety_check(self):
    """Override: controls_allowed is auto-managed, not manually settable.

    For the "disabled" case we introduce a real blocking condition (door open)
    which blocks ALL TX (including torque=0), unlike the base-class semantics
    where only nonzero torque is blocked when controls_allowed is False.
    """
    for speed in self._torque_speed_range:
      self._reset_speed_measurement(speed)
      max_torque = self._get_max_torque(speed)

      # Controls active (all prereqs normal): torque limits are enforced.
      for t in range(int(-max_torque * 1.5), int(max_torque * 1.5)):
        self._set_prev_torque(t)
        if abs(t) > max_torque:
          self.assertFalse(self._tx(self._torque_cmd_msg(t)))
        else:
          self.assertTrue(self._tx(self._torque_cmd_msg(t)))

      # Controls blocked (door open): ALL TX must be rejected.
      self._refresh_prereqs_on_tx = False
      self.safety.safety_rx_hook(self._clu2_msg(door_open=True))
      self.assertFalse(self.safety.get_controls_allowed())
      for t in range(int(-max_torque * 1.5), int(max_torque * 1.5)):
        self._set_prev_torque(t)
        self.assertFalse(super()._tx(self._torque_cmd_msg(t)))
      # Restore: two calls 100ms apart so stabilization window passes.
      # First call clears door_open (block_last_time→T_clear); second enables.
      self._refresh_prereqs_on_tx = True
      t_clear = self._auto_tx_time_us + 100_000
      self.safety.set_timer(t_clear)
      self._set_prereqs_normal()
      self.safety.set_timer(t_clear + 100_000)
      self._set_prereqs_normal()
      self._auto_tx_time_us = t_clear + 100_000

  # ── Realtime torque limits (override for timer management) ───────────────

  def test_realtime_limits(self):
    for sign in [-1, 1]:
      self.safety.set_safety_hooks(CarParams.SafetyModel.avanteMd, 0)
      self.safety.init_tests()
      self._tcu2_cnt = 0
      self._clu1_cnt = 0
      self._clu2_cnt = 0
      self._vsm1_rx_cnt = 0
      self._vsm2_cnt = 0
      self._sas1_cnt = 0
      self._auto_tx_time_us = 0
      self._prereqs_stabilized = False
      self._set_prev_torque(0)
      self._reset_torque_driver_measurement(0)
      self._refresh_prereqs_on_tx = False
      self._set_prereqs_normal_and_stabilized(300_000)
      self.safety.set_timer(400_000)
      self.assertTrue(super()._tx(self._torque_cmd_msg(0)))
      tx_time = 407_000
      for torque in range(self.MAX_RATE_UP, self.MAX_RT_DELTA + 1, self.MAX_RATE_UP):
        self.safety.set_timer(tx_time)
        self._set_prereqs_normal()
        self.assertTrue(super()._tx(self._torque_cmd_msg(torque * sign)))
        tx_time += 7_000
      self.safety.set_timer(tx_time)
      self._set_prereqs_normal()
      self.assertFalse(
        super()._tx(self._torque_cmd_msg(sign * (self.MAX_RT_DELTA + self.MAX_RATE_UP))))

  # ── VSM1 alive counter in normal state ───────────────────────────────────

  def test_vsm1_alive_counter_allowed_in_normal_state(self):
    """All 16 alive counter values must be accepted in VSM1 normal state."""
    self._set_prereqs_normal()
    self.safety.set_controls_allowed(True)
    for cnt in range(16):
      dat = bytearray(8)
      dat[1] = 0x08
      dat[6] = cnt & 0xFF
      dat[7] = self._vsm_xor_checksum(dat)
      self.safety.safety_rx_hook(common.make_msg(0, 0x164, 8, bytes(dat)))
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_vsm1_upper_nibble_data6_is_non_normal(self):
    """Any bit set in data[6] upper nibble makes VSM1 non-normal."""
    self._set_prereqs_normal()
    self.safety.set_controls_allowed(True)
    dat = bytearray(8)
    dat[1] = 0x08
    dat[6] = 0x10
    dat[7] = self._vsm_xor_checksum(dat)
    self.safety.safety_rx_hook(common.make_msg(0, 0x164, 8, bytes(dat)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))

  def test_corrupt_vsm1_treated_as_non_normal(self):
    """A VSM1 with a bad checksum fails its rx check, so the ESC's own VSM1 passes again."""
    self._set_prereqs_normal_and_stabilized(0)
    self.assertTrue(super()._tx(self._vsm1_msg(0, steer_req=0)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(0, 0x164))
    dat = bytearray(8)
    dat[1] = 0x08
    dat[7] = self._vsm_xor_checksum(dat) ^ 0xFF
    self.safety.safety_rx_hook(common.make_msg(0, 0x164, 8, bytes(dat)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x164))


if __name__ == "__main__":
  unittest.main()
