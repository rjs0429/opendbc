from opendbc.car.can_definitions import CanData
from opendbc.car.avante_md.values import CanBus

VSM1 = 0x164
VSM1_ACTIVE_CTR_MODE = 2
VSM1_STALE_NANOS = 75_000_000


def vsm1_checksum(dat: bytes | bytearray) -> int:
  checksum = 0
  for b in dat[:7]:
    checksum ^= b
  return checksum


def vsm1_checksum_valid(raw: bytes) -> bool:
  return len(raw) == 8 and vsm1_checksum(raw) == raw[7]


def vsm1_is_normal_state(raw: bytes) -> bool:
  return (vsm1_checksum_valid(raw) and
          raw[0] == 0x00 and
          raw[1] == 0x08 and
          raw[2] == 0x00 and
          raw[3] == 0x00 and
          raw[4] == 0x00 and
          raw[5] == 0x00 and
          (raw[6] & 0xF0) == 0x00)


def create_vsm1(raw_vsm1: bytes, apply_torque: int, enabled: bool) -> CanData:
  dat = bytearray(raw_vsm1[:8])

  raw_torque = max(0, min(4095, apply_torque + 2048))
  act = 1 if enabled else 0
  ctr_mode = VSM1_ACTIVE_CTR_MODE if enabled else 0

  dat[0] = raw_torque & 0xff
  dat[1] = ((raw_torque >> 8) & 0x0f) | (act << 4) | (ctr_mode << 5)
  dat[2] = 0
  dat[7] = vsm1_checksum(dat)

  return CanData(VSM1, bytes(dat), CanBus.EPS)


CLU1 = 0x4F0
CLU1_STALE_NANOS = 60_000_000
CLU1_SW_NONE = 0
CLU1_SW_SET = 2
CLU1_SW_CANCEL = 4


def create_clu1(raw_clu1: bytes, sw_state: int, sw_main: int) -> CanData:
  """Copy the cluster's own CLU1 and flip only the cruise switch bits.

  Speed, odometer, counter and parity are carried over untouched; re-encoding from signals would
  put a zeroed speed and odometer on the powertrain bus.
  """
  dat = bytearray(raw_clu1[:8])

  dat[0] = (dat[0] & ~0x07) | (sw_state & 0x07)
  dat[3] = (dat[3] & ~0x01) | (sw_main & 0x01)

  return CanData(CLU1, bytes(dat), CanBus.VEHICLE)


class Clu1Copier:
  """Presses a cruise button by copying each new cluster CLU1 once, from the first frame of the press to a few frames
  after it with the buttons released. panda holds the cluster's own frame back while the copies keep coming, so the
  powertrain hears CLU1 at the cluster's own rate with only the cruise switch bits changed."""
  RELEASE_COPIES = 2

  def __init__(self):
    self._copied_nanos: int | None = None
    self._release_left = 0

  def update(self, raw_clu1: bytes, rx_nanos: int, sw_state: int, sw_main: int) -> CanData | None:
    pressed = sw_state != CLU1_SW_NONE or sw_main != 0
    if pressed:
      self._release_left = self.RELEASE_COPIES
    if rx_nanos == self._copied_nanos or not (pressed or self._release_left):
      return None
    if not pressed:
      self._release_left -= 1
    self._copied_nanos = rx_nanos
    return create_clu1(raw_clu1, sw_state, sw_main)
