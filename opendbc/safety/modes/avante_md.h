#pragma once

#include "opendbc/safety/declarations.h"

// Takes the retired toyotaIpas slot of CarParams.SafetyModel rather than a new number.
#define SAFETY_AVANTE_MD 16U

// ── Message IDs ──────────────────────────────────────────────────────────────
#define AVANTE_MD_TCS1    0x153U
#define AVANTE_MD_VSM1    0x164U
#define AVANTE_MD_VSM2    0x165U
#define AVANTE_MD_TCS5    0x1F1U
#define AVANTE_MD_ESP2    0x220U
#define AVANTE_MD_EMS6    0x260U
#define AVANTE_MD_SAS1    0x2B0U
#define AVANTE_MD_TCU1    0x43FU
#define AVANTE_MD_TCU2    0x440U
#define AVANTE_MD_WHL_PUL 0x4B1U
#define AVANTE_MD_CLU1    0x4F0U
#define AVANTE_MD_MDPS1   0x5E4U
#define AVANTE_MD_CLU2    0x690U

// ── Bus IDs ──────────────────────────────────────────────────────────────────
// The harness splits a sub bus off the car's C-CAN, and panda relays between it and the main bus.
#define AVANTE_MD_MAIN_BUS 0U
#define AVANTE_MD_SUB_BUS  2U

// ── Timing thresholds (microseconds) ─────────────────────────────────────────
#define AVANTE_MD_STALE_FAST_US     100000U
#define AVANTE_MD_STALE_10HZ_US     250000U
#define AVANTE_MD_VSM1_TX_MIN_US    2000U
#define AVANTE_MD_CLU1_TX_MIN_US    7000U
#define AVANTE_MD_CLU1_RX_RECENT_US 25000U
#define AVANTE_MD_CLU1_PRESS_MAX_US 2000000U
#define AVANTE_MD_CLU1_MUTE_US      1000000U
#define AVANTE_MD_CLU1_RELEASE_US   60000U
#define AVANTE_MD_MAIN_ANSWER_US    1000000U
#define AVANTE_MD_OP_VSM1_RECENT_US 40000U
#define AVANTE_MD_OP_CLU1_RECENT_US 50000U
#define AVANTE_MD_STABILIZE_US      100000U
#define AVANTE_MD_JOINED_US         50000U

// ── Signal value constants ────────────────────────────────────────────────────
#define AVANTE_MD_VALID_SAS_STAT 7U
#define AVANTE_MD_TCU1_DRIVE     5U
#define AVANTE_MD_TCU1_SPORT     8U
#define AVANTE_MD_TCU2_GEAR_MIN  1U
#define AVANTE_MD_TCU2_GEAR_MAX  6U
#define AVANTE_MD_TCU2_GEAR_R    14U
#define AVANTE_MD_DRIVER_TORQUE_SIGN (-1)

// ── Cruise switch injection limits ───────────────────────────────────────────
// Switching the cruise off needs no prerequisites: CANCEL, and MAIN pressed while the ECM shows the cruise main on. SET
// (engage, or lower the set speed) and MAIN switching the cruise on need the same prerequisites as steering. RES would
// raise the set speed and is never allowed.
#define AVANTE_MD_CLU1_SW_MASK   0x07U
#define AVANTE_MD_CLU1_SW_SET    2U
#define AVANTE_MD_CLU1_SW_CANCEL 4U
#define AVANTE_MD_CLU1_MAIN_MASK 0x01U
// SET is gated to 35..130 km/h, outside the 40..120 the controller uses (m/s * VEHICLE_SPEED_FACTOR)
#define AVANTE_MD_SET_MIN_SPEED  9722
#define AVANTE_MD_SET_MAX_SPEED  36111

// ── Steering torque safety limits (0.01 Nm units) ────────────────────────────
// max 8.0 Nm, rate_up 8.0 Nm, rate_down 0.2 Nm, rt_delta 8.0 Nm, allowance 2.0 Nm
// Past the driver limit the torque must come down by at least rate_down a frame, so rate_down must not exceed the car
// controller's STEER_DELTA_DOWN.
#define AVANTE_MD_MAX_STEER_TORQUE  800
#define AVANTE_MD_MAX_RATE_UP       800
#define AVANTE_MD_MAX_RATE_DOWN     20
#define AVANTE_MD_MAX_RT_DELTA      800
#define AVANTE_MD_DRIVER_ALLOWANCE  200

// ── RX message state tracking ─────────────────────────────────────────────────
typedef struct {
  bool     seen;
  uint32_t last_time;
} AvanteMdRxState;

static AvanteMdRxState avante_md_tcs1_state    = {false, 0U};
static AvanteMdRxState avante_md_vsm1_state    = {false, 0U};
static AvanteMdRxState avante_md_tcs5_state    = {false, 0U};
static AvanteMdRxState avante_md_esp2_state    = {false, 0U};
static AvanteMdRxState avante_md_whl_pul_state = {false, 0U};
static AvanteMdRxState avante_md_clu1_state    = {false, 0U};
static AvanteMdRxState avante_md_clu2_state    = {false, 0U};
static AvanteMdRxState avante_md_tcu1_state    = {false, 0U};
static AvanteMdRxState avante_md_tcu2_state    = {false, 0U};
static AvanteMdRxState avante_md_vsm2_state    = {false, 0U};
static AvanteMdRxState avante_md_sas1_state    = {false, 0U};
static AvanteMdRxState avante_md_mdps1_state   = {false, 0U};
static AvanteMdRxState avante_md_ems6_state    = {false, 0U};

// ── Derived vehicle state flags ───────────────────────────────────────────────
static bool avante_md_vsm1_normal          = false;
static bool avante_md_vsm2_normal          = false;
static bool avante_md_sas1_valid           = false;
static bool avante_md_tcu1_drive           = false;
static bool avante_md_tcu2_drive           = false;
static bool avante_md_doors_closed         = false;
static bool avante_md_seatbelt_latched     = false;
static bool avante_md_parking_brake_off    = false;
static bool avante_md_cruise_main_lamp     = false;

// ── Relayed messages ─────────────────────────────────────────────────────────
// openpilot replaces VSM1 and CLU1 with one copy of each stock frame, in order, changing only its own bits; copies lag
// behind, so each is matched against the last few frames. The stock frame is held back while the copies keep coming
// (VSM1's only under the prerequisites), so the first copy of a hold may repeat a frame already forwarded.
#define AVANTE_MD_RELAY_HISTORY 8U

typedef struct {
  uint8_t  frames[AVANTE_MD_RELAY_HISTORY][8];
  uint32_t seqs[AVANTE_MD_RELAY_HISTORY];
  uint8_t  len;
  uint8_t  idx;
  uint32_t rx_seq;
  uint32_t copied_seq;
  bool     tx_seen;
  uint32_t tx_last_time;
  bool     holding;
} AvanteMdRelay;

static AvanteMdRelay avante_md_vsm1_relay;
static AvanteMdRelay avante_md_clu1_relay;

static bool     avante_md_steer_req_violation_latched = false;

// ── CLU1 cruise switch press tracking ────────────────────────────────────────
static bool     avante_md_clu1_pressing          = false;
static uint32_t avante_md_clu1_press_start       = 0U;
static uint32_t avante_md_clu1_pressed_last_time = 0U;
static bool     avante_md_clu1_muted             = false;
static uint32_t avante_md_clu1_mute_start        = 0U;
static bool     avante_md_clu1_main_sent         = false;
// The MAIN the ECM now hears began while the ECM showed the cruise main on, so it switches the cruise off.
static bool     avante_md_clu1_main_off          = false;
// The last MAIN edge until the lamp answers it, and the lamp when it was sent.
static bool     avante_md_clu1_main_unanswered   = false;
static bool     avante_md_clu1_main_edge_lamp    = false;
static uint32_t avante_md_clu1_main_edge_time    = 0U;

// ── TX-block stabilization tracking ──────────────────────────────────────────
static bool     avante_md_block_seen      = false;
static uint32_t avante_md_block_last_time = 0U;

// ── Joined buses ─────────────────────────────────────────────────────────────
// Only the ESC sends VSM1 and only the ECM sends EMS6, both on the main bus, so either one heard on the sub bus means
// the harness joined the buses. The ECM keeps sending while the ESC is down.
static bool     avante_md_joined           = false;
static uint32_t avante_md_joined_last_time = 0U;

// ── RX state helpers ──────────────────────────────────────────────────────────

static void avante_md_reset_rx_state(AvanteMdRxState *state) {
  state->seen      = false;
  state->last_time = 0U;
}

static void avante_md_update_rx_state(AvanteMdRxState *state, uint32_t now) {
  state->seen      = true;
  state->last_time = now;
}

static bool avante_md_rx_state_stale(const AvanteMdRxState *state, uint32_t now, uint32_t stale_us) {
  return !state->seen ||
         (safety_get_ts_elapsed(now, state->last_time) > stale_us);
}

// A message quiet for longer than the longest freshness limit counts as unheard until its next frame.
static void avante_md_rx_state_expire(AvanteMdRxState *state, uint32_t now) {
  if (state->seen && (safety_get_ts_elapsed(now, state->last_time) > AVANTE_MD_STALE_10HZ_US)) {
    state->seen = false;
  }
}

static void avante_md_expire_rx_states(uint32_t now) {
  avante_md_rx_state_expire(&avante_md_tcs1_state, now);
  avante_md_rx_state_expire(&avante_md_vsm1_state, now);
  avante_md_rx_state_expire(&avante_md_tcs5_state, now);
  avante_md_rx_state_expire(&avante_md_esp2_state, now);
  avante_md_rx_state_expire(&avante_md_whl_pul_state, now);
  avante_md_rx_state_expire(&avante_md_clu1_state, now);
  avante_md_rx_state_expire(&avante_md_clu2_state, now);
  avante_md_rx_state_expire(&avante_md_tcu1_state, now);
  avante_md_rx_state_expire(&avante_md_tcu2_state, now);
  avante_md_rx_state_expire(&avante_md_vsm2_state, now);
  avante_md_rx_state_expire(&avante_md_sas1_state, now);
  avante_md_rx_state_expire(&avante_md_mdps1_state, now);
  avante_md_rx_state_expire(&avante_md_ems6_state, now);
}

// ── Relay helpers ─────────────────────────────────────────────────────────────

static void avante_md_relay_reset(AvanteMdRelay *relay) {
  for (uint8_t i = 0U; i < AVANTE_MD_RELAY_HISTORY; i++) {
    for (uint8_t j = 0U; j < 8U; j++) {
      relay->frames[i][j] = 0U;
    }
    relay->seqs[i] = 0U;
  }
  relay->len          = 0U;
  relay->idx          = 0U;
  relay->rx_seq       = 0U;
  relay->copied_seq   = 0U;
  relay->tx_seen      = false;
  relay->tx_last_time = 0U;
  relay->holding      = false;
}

static void avante_md_relay_rx(AvanteMdRelay *relay, const CANPacket_t *msg) {
  relay->rx_seq++;
  for (uint8_t i = 0U; i < 8U; i++) {
    relay->frames[relay->idx][i] = msg->data[i];
  }
  relay->seqs[relay->idx] = relay->rx_seq;
  relay->idx = (relay->idx + 1U) % AVANTE_MD_RELAY_HISTORY;
  if (relay->len < AVANTE_MD_RELAY_HISTORY) {
    relay->len++;
  }
}

// Every kept bit must equal one of the recent stock frames, so nothing but openpilot's own bits can be forged.
// Returns that frame's sequence number if neither it nor a newer frame has been copied yet, 0 otherwise.
static uint32_t avante_md_relay_copied_frame(const AvanteMdRelay *relay, const CANPacket_t *msg, const uint8_t kept[8]) {
  uint32_t seq = 0U;
  for (uint8_t h = 0U; h < relay->len; h++) {
    bool match = true;
    for (uint8_t i = 0U; i < 8U; i++) {
      if (((msg->data[i] ^ relay->frames[h][i]) & kept[i]) != 0U) {
        match = false;
      }
    }
    if (match && (relay->seqs[h] > seq)) {
      seq = relay->seqs[h];
    }
  }
  return (seq > relay->copied_seq) ? seq : 0U;
}

static void avante_md_relay_sent(AvanteMdRelay *relay, uint32_t seq, uint32_t now) {
  relay->copied_seq   = seq;
  relay->tx_seen      = true;
  relay->tx_last_time = now;
  relay->holding      = true;
}

// Once the copies stop for longer than the window, the stock frame passes until the next copy.
static bool avante_md_relay_holding(AvanteMdRelay *relay, uint32_t now, uint32_t window_us) {
  if (relay->holding && (safety_get_ts_elapsed(now, relay->tx_last_time) > window_us)) {
    relay->holding = false;
  }
  return relay->holding;
}

// While the buses are joined, panda relays and sends nothing and controls are not allowed, so the car runs on its
// own wiring. That ends once neither VSM1 nor EMS6 has been heard on the sub bus for the window.
static bool avante_md_buses_joined(uint32_t now) {
  if (avante_md_joined && (safety_get_ts_elapsed(now, avante_md_joined_last_time) > AVANTE_MD_JOINED_US)) {
    avante_md_joined = false;
  }
  return avante_md_joined;
}

// Checks rx_msg_safety_check status for a given addr/bus pair.
static bool avante_md_rx_check_valid(int addr, unsigned int bus) {
  bool valid = false;
  for (int i = 0; i < current_safety_config.rx_checks_len; i++) {
    const RxCheck *check = &current_safety_config.rx_checks[i];
    if (check->status.msg_seen) {
      const CanMsgCheck *msg_check = &check->msg[check->status.index];
      if ((msg_check->addr == addr) && (msg_check->bus == bus)) {
        valid = check->status.valid_checksum &&
                check->status.valid_quality_flag &&
                (check->status.wrong_counters < MAX_WRONG_COUNTERS);
        break;
      }
    }
  }
  return valid;
}

// ── Checksum computation ──────────────────────────────────────────────────────

static uint8_t avante_md_get_counter(const CANPacket_t *msg) {
  uint8_t counter = 0U;
  if ((msg->addr == AVANTE_MD_VSM1) || (msg->addr == AVANTE_MD_VSM2)) {
    counter = msg->data[6] & 0xFU;
  } else if (msg->addr == AVANTE_MD_SAS1) {
    counter = msg->data[4] & 0xFU;
  } else if (msg->addr == AVANTE_MD_TCU2) {
    counter = (msg->data[1] >> 4U) & 0x3U;
  } else if (msg->addr == AVANTE_MD_CLU1) {
    counter = (msg->data[2] >> 1U) & 0x7FU;
  } else if (msg->addr == AVANTE_MD_CLU2) {
    counter = (msg->data[6] >> 2U) & 0xFU;
  } else if (msg->addr == AVANTE_MD_EMS6) {
    counter = (msg->data[7] >> 4U) & 0x3U;
  } else {
    // no counter for this message
  }
  return counter;
}

static uint32_t avante_md_get_checksum(const CANPacket_t *msg) {
  uint32_t checksum = 0U;
  if ((msg->addr == AVANTE_MD_TCS1) || (msg->addr == AVANTE_MD_WHL_PUL) ||
      (msg->addr == AVANTE_MD_VSM1) || (msg->addr == AVANTE_MD_VSM2)) {
    checksum = (uint32_t)msg->data[7];
  } else if (msg->addr == AVANTE_MD_SAS1) {
    checksum = (uint32_t)(msg->data[4] >> 4U);
  } else if (msg->addr == AVANTE_MD_TCU2) {
    checksum = (uint32_t)((msg->data[1] >> 6U) & 0x3U);
  } else if (msg->addr == AVANTE_MD_EMS6) {
    checksum = (uint32_t)(msg->data[7] & 0xFU);
  } else {
    // no checksum for this message
  }
  return checksum;
}

static uint32_t avante_md_compute_checksum(const CANPacket_t *msg) {
  uint32_t checksum = 0U;

  if ((msg->addr == AVANTE_MD_TCS1) || (msg->addr == AVANTE_MD_WHL_PUL)) {
    // Sum of bytes 0..6, truncated to 8 bits
    for (uint8_t i = 0U; i < 7U; i++) {
      checksum += (uint32_t)msg->data[i];
    }
    checksum &= 0xFFU;

  } else if ((msg->addr == AVANTE_MD_VSM1) || (msg->addr == AVANTE_MD_VSM2)) {
    // XOR of bytes 0..6
    for (uint8_t i = 0U; i < 7U; i++) {
      checksum ^= (uint32_t)msg->data[i];
    }

  } else if (msg->addr == AVANTE_MD_SAS1) {
    // All payload nibbles XOR; byte4 low nibble is MsgCount (included)
    uint8_t cs = 0U;
    for (uint8_t i = 0U; i < 4U; i++) {
      cs ^= (msg->data[i] >> 4U) ^ (msg->data[i] & 0xFU);
    }
    cs ^= (msg->data[4] & 0xFU);
    checksum = ((uint32_t)cs) & 0xFU;

  } else if (msg->addr == AVANTE_MD_TCU2) {
    // 2-bit checksum: (alive + gear_offset) & 0x3
    // Valid gears: 0, 1-6, 14 (R).  Non-valid gears return sentinel that never matches.
    uint8_t gear  = msg->data[1] & 0xFU;
    uint8_t alive = (msg->data[1] >> 4U) & 0x3U;
    uint8_t gear_offset = 0U;
    bool valid_gear = true;

    if (gear == 0U) {
      gear_offset = 0U;
    } else if ((gear >= AVANTE_MD_TCU2_GEAR_MIN) && (gear <= AVANTE_MD_TCU2_GEAR_MAX)) {
      gear_offset = ((gear - 1U) % 3U) + 1U;
    } else if (gear == AVANTE_MD_TCU2_GEAR_R) {
      gear_offset = 1U;
    } else {
      // Non-normal gear value: fail checksum to trigger safety block
      valid_gear = false;
    }

    if (valid_gear) {
      checksum = (((uint32_t)alive) + ((uint32_t)gear_offset)) & 0x3U;
    } else {
      checksum = 0xFFU;
    }

  } else if (msg->addr == AVANTE_MD_EMS6) {
    // Sum of every nibble but the checksum's own, made up to a multiple of 16
    uint32_t sum = 0U;
    for (uint8_t i = 0U; i < 8U; i++) {
      uint32_t b = (uint32_t)msg->data[i];
      if (i == 7U) {
        b &= 0xF0U;
      }
      sum += (b & 0xFU) + (b >> 4U);
    }
    checksum = (16U - (sum % 16U)) % 16U;

  } else {
    // No checksum defined for this message
  }

  return checksum;
}

// ── Vehicle signal predicates ──────────────────────────────────────────────────

// VSM1 RX normal state: the ESC requests no steering (data[0..5] = 0x00 0x08 0x00 0x00 0x00 0x00,
// data[6] upper nibble = 0x0, checksum matches).
static bool avante_md_vsm1_normal_state(const CANPacket_t *msg) {
  return (msg->data[0] == 0x00U) &&
         (msg->data[1] == 0x08U) &&
         (msg->data[2] == 0x00U) &&
         (msg->data[3] == 0x00U) &&
         (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) &&
         ((msg->data[6] & 0xF0U) == 0x00U) &&
         (avante_md_get_checksum(msg) == avante_md_compute_checksum(msg));
}

// VSM2: fault-free when CF_Mdps_Def == 0 and CF_Mdps_SErr == 0 (byte3 bits 0-1).
static bool avante_md_vsm2_fault_free(const CANPacket_t *msg) {
  return (msg->data[3] & 0x3U) == 0U;
}

// SAS1: valid when SAS_Stat == AVANTE_MD_VALID_SAS_STAT (byte3).
static bool avante_md_sas1_status_valid(const CANPacket_t *msg) {
  return msg->data[3] == AVANTE_MD_VALID_SAS_STAT;
}

// TCU1: D or sport range when CUR_GR is 5 or 8 (byte1 bits 0-3).
static bool avante_md_tcu1_in_drive(const CANPacket_t *msg) {
  uint8_t gear = msg->data[1] & 0xFU;
  return (gear == AVANTE_MD_TCU1_DRIVE) || (gear == AVANTE_MD_TCU1_SPORT);
}

// TCU2: D range when CUR_GR in 1..6 (byte1 bits 0-3).
static bool avante_md_tcu2_in_drive(const CANPacket_t *msg) {
  uint8_t gear = msg->data[1] & 0xFU;
  return (gear >= AVANTE_MD_TCU2_GEAR_MIN) && (gear <= AVANTE_MD_TCU2_GEAR_MAX);
}

// CLU1: parking brake released when CF_Clu_ParkBrakeSw == 0 (byte0 bit7).
static bool avante_md_clu1_parking_brake_off(const CANPacket_t *msg) {
  return (msg->data[0] & 0x80U) == 0U;
}

// CLU2: both doors closed when CF_Clu_DrvDrSw == 0 and CF_Clu_AstDrSw == 0.
// DrvDrSw: byte0 bits 6-7.  AstDrSw: byte6 bits 6-7.
static bool avante_md_clu2_doors_closed(const CANPacket_t *msg) {
  bool driver_door_open    = ((msg->data[0] >> 6U) & 0x3U) != 0U;
  bool passenger_door_open = ((msg->data[6] >> 6U) & 0x3U) != 0U;
  return !driver_door_open && !passenger_door_open;
}

// CLU2: driver seatbelt latched when CF_Clu_DrvSeatBeltSw == 0 (byte2 bits 0-1).
static bool avante_md_clu2_seatbelt_latched(const CANPacket_t *msg) {
  return (msg->data[2] & 0x3U) == 0U;
}

// Torque value encoded in VSM1/VSM2: 12-bit field, offset 2048.
static int avante_md_get_vsm_torque(const CANPacket_t *msg) {
  uint16_t raw = (((uint16_t)msg->data[1] & 0xFU) << 8U) | (uint16_t)msg->data[0];
  return (int)raw - 2048;
}

// ── Readiness predicate helpers ───────────────────────────────────────────────

// Returns true when all main bus messages are fresh AND rx_check passes for
// VSM1/TCU2 (checksum+counter).
static bool avante_md_main_bus_ready(uint32_t now) {
  bool messages_fresh =
      !avante_md_rx_state_stale(&avante_md_tcs1_state,    now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_vsm1_state,    now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_tcs5_state,    now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_esp2_state,    now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_whl_pul_state, now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_tcu1_state,    now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_tcu2_state,    now, AVANTE_MD_STALE_FAST_US);

  bool safety_checks_pass =
      avante_md_rx_check_valid((int)AVANTE_MD_VSM1, AVANTE_MD_MAIN_BUS) &&
      avante_md_rx_check_valid((int)AVANTE_MD_TCU2, AVANTE_MD_MAIN_BUS);

  return messages_fresh && safety_checks_pass;
}

// Returns true when all sub bus messages are fresh AND rx_check passes for
// VSM2/SAS1 (checksum+counter) and CLU1/CLU2 (counter).
static bool avante_md_sub_bus_ready(uint32_t now) {
  bool messages_fresh =
      !avante_md_rx_state_stale(&avante_md_vsm2_state,  now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_sas1_state,  now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_mdps1_state, now, AVANTE_MD_STALE_10HZ_US) &&
      !avante_md_rx_state_stale(&avante_md_clu1_state,  now, AVANTE_MD_STALE_FAST_US) &&
      !avante_md_rx_state_stale(&avante_md_clu2_state,  now, AVANTE_MD_STALE_10HZ_US);

  bool safety_checks_pass =
      avante_md_rx_check_valid((int)AVANTE_MD_VSM2, AVANTE_MD_SUB_BUS) &&
      avante_md_rx_check_valid((int)AVANTE_MD_SAS1, AVANTE_MD_SUB_BUS) &&
      avante_md_rx_check_valid((int)AVANTE_MD_CLU1, AVANTE_MD_SUB_BUS) &&
      avante_md_rx_check_valid((int)AVANTE_MD_CLU2, AVANTE_MD_SUB_BUS);

  return messages_fresh && safety_checks_pass;
}

// Returns true when the ESC, gear, doors, seatbelt and parking brake allow control.
static bool avante_md_vehicle_state_normal(void) {
  return avante_md_vsm1_normal       &&
         avante_md_tcu1_drive        &&
         avante_md_tcu2_drive        &&
         avante_md_doors_closed      &&
         avante_md_seatbelt_latched  &&
         avante_md_parking_brake_off;
}

// Returns true when the MDPS and the steering angle sensor report no fault.
static bool avante_md_eps_state_normal(void) {
  return avante_md_vsm2_normal && avante_md_sas1_valid;
}

// ── Controls-allowed auto-management ─────────────────────────────────────────

static void avante_md_disengage_controls(void) {
  controls_allowed   = false;
  desired_torque_last = 0;
  rt_torque_last     = 0;
  avante_md_steer_req_violation_latched = false;
}

// Evaluates all TX-unblock prerequisites (condition 1: vehicle/EPS state).
// Automatically sets controls_allowed when ready AND 100ms have elapsed since
// the last TX-blocking condition was observed; disengages when not ready.
// Returns true only when both ready and stabilized.
static bool avante_md_control_prereqs_normal(void) {
  uint32_t now    = microsecond_timer_get();
  avante_md_expire_rx_states(now);

  bool     joined = avante_md_buses_joined(now);
  bool     ready  = !joined                           &&
                    avante_md_main_bus_ready(now)     &&
                    avante_md_sub_bus_ready(now)      &&
                    avante_md_vehicle_state_normal()  &&
                    avante_md_eps_state_normal();

  if (!ready) {
    avante_md_block_last_time = now;
    avante_md_block_seen      = true;
    avante_md_disengage_controls();
  } else if (avante_md_block_seen &&
             (safety_get_ts_elapsed(now, avante_md_block_last_time) >= AVANTE_MD_STABILIZE_US)) {
    avante_md_block_seen = false;
  } else {
    // still stabilizing, or already stable
  }

  bool stabilized = ready && !avante_md_block_seen;
  if (stabilized) {
    controls_allowed = true;
  }
  return stabilized;
}

// ── TX VSM1 message validity checks (condition 2) ────────────────────────────

static bool avante_md_vsm1_tx_checksum_valid(const CANPacket_t *msg) {
  return avante_md_get_checksum(msg) == avante_md_compute_checksum(msg);
}

// CF_Esc_Def must be 0 (byte2 bit0).
static bool avante_md_vsm1_tx_defect_clear(const CANPacket_t *msg) {
  return (msg->data[2] & 0x1U) == 0U;
}

// CF_Esc_Act (steer_req) = byte1 bit4.  CF_Esc_CtrMode = byte1 bits5-7.
// Valid: (act=1 -> mode=2) or (act=0 -> mode=0).
static bool avante_md_vsm1_tx_control_mode_valid(const CANPacket_t *msg) {
  bool    steer_req = (msg->data[1] & 0x10U) != 0U;
  uint8_t ctr_mode  = (msg->data[1] >> 5U) & 0x7U;
  return (steer_req && (ctr_mode == 2U)) || (!steer_req && (ctr_mode == 0U));
}

// One copy per ESC frame already holds copies to the ESC's rate; the minimum interval only spaces copies that reach
// panda together.
static bool avante_md_vsm1_tx_interval_ok(uint32_t now) {
  uint32_t elapsed = safety_get_ts_elapsed(now, avante_md_vsm1_relay.tx_last_time);
  return !avante_md_vsm1_relay.tx_seen || (elapsed >= AVANTE_MD_VSM1_TX_MIN_US);
}

// Steering torque safety limits.
static bool avante_md_vsm1_tx_torque_valid(const CANPacket_t *msg) {
  static const TorqueSteeringLimits AVANTE_MD_STEERING_LIMITS = {
    .max_torque             = AVANTE_MD_MAX_STEER_TORQUE,
    .max_rate_up            = AVANTE_MD_MAX_RATE_UP,
    .max_rate_down          = AVANTE_MD_MAX_RATE_DOWN,
    .max_rt_delta           = AVANTE_MD_MAX_RT_DELTA,
    .driver_torque_multiplier = 1,
    .driver_torque_allowance  = AVANTE_MD_DRIVER_ALLOWANCE,
    .type                   = TorqueDriverLimited,
  };

  int  desired_torque = avante_md_get_vsm_torque(msg);
  bool steer_req      = (msg->data[1] & 0x10U) != 0U;
  bool torque_valid;

  if (desired_torque == 0) {
    avante_md_steer_req_violation_latched = false;
    torque_valid = !steer_torque_cmd_checks(desired_torque, steer_req, AVANTE_MD_STEERING_LIMITS);
  } else if (avante_md_steer_req_violation_latched) {
    torque_valid = false;
  } else {
    torque_valid = !steer_torque_cmd_checks(desired_torque, steer_req, AVANTE_MD_STEERING_LIMITS);
    if (!torque_valid && !steer_req) {
      avante_md_steer_req_violation_latched = true;
    }
  }

  return torque_valid;
}

// Aggregated TX message validity (condition 2).
static bool avante_md_vsm1_tx_msg_valid(const CANPacket_t *msg, uint32_t now) {
  return avante_md_vsm1_tx_checksum_valid(msg)    &&
         avante_md_vsm1_tx_defect_clear(msg)      &&
         avante_md_vsm1_tx_control_mode_valid(msg) &&
         avante_md_vsm1_tx_interval_ok(now)       &&
         avante_md_vsm1_tx_torque_valid(msg);
}

// ── TX CLU1 cruise switch checks ─────────────────────────────────────────────

// Bounds how long a button can be held, then forces a release window; switching the cruise off is never held back. A
// press lasts until no pressed copy has been accepted for the release time.
static bool avante_md_clu1_press_gate(uint32_t now, bool pressed, bool turn_off) {
  bool allowed = true;

  if (avante_md_clu1_pressing &&
      (safety_get_ts_elapsed(now, avante_md_clu1_pressed_last_time) >= AVANTE_MD_CLU1_RELEASE_US)) {
    avante_md_clu1_pressing = false;
  }

  if (avante_md_clu1_muted &&
      (safety_get_ts_elapsed(now, avante_md_clu1_mute_start) >= AVANTE_MD_CLU1_MUTE_US)) {
    avante_md_clu1_muted = false;
  }

  if (pressed) {
    if (!turn_off && avante_md_clu1_muted) {
      allowed = false;
    } else if (!avante_md_clu1_pressing) {
      avante_md_clu1_pressing    = true;
      avante_md_clu1_press_start = now;
    } else if (!turn_off &&
               (safety_get_ts_elapsed(now, avante_md_clu1_press_start) >= AVANTE_MD_CLU1_PRESS_MAX_US)) {
      avante_md_clu1_muted      = true;
      avante_md_clu1_mute_start = now;
      avante_md_clu1_pressing   = false;
      allowed = false;
    } else {
      // press still within its budget, or switching the cruise off
    }

    if (allowed) {
      avante_md_clu1_pressed_last_time = now;
    }
  }

  return allowed;
}

static bool avante_md_cruise_main_lamp_on(uint32_t now) {
  return avante_md_cruise_main_lamp &&
         !avante_md_rx_state_stale(&avante_md_ems6_state, now, AVANTE_MD_STALE_FAST_US) &&
         avante_md_rx_check_valid((int)AVANTE_MD_EMS6, AVANTE_MD_MAIN_BUS);
}

// The ECM and the MDPS hear only classic standard-ID frames.
static bool avante_md_classic_frame(const CANPacket_t *msg) {
  return (msg->extended == 0U) && (msg->fd == 0U);
}

// A classic copy of a recent cluster frame, at least the minimum interval after the last one.
static bool avante_md_clu1_tx_frame_ok(const CANPacket_t *msg, uint32_t now, uint32_t copied) {
  bool ok = avante_md_classic_frame(msg) && (copied != 0U) &&
            !avante_md_rx_state_stale(&avante_md_clu1_state, now, AVANTE_MD_CLU1_RX_RECENT_US);

  if (ok && avante_md_clu1_relay.tx_seen &&
      (safety_get_ts_elapsed(now, avante_md_clu1_relay.tx_last_time) < AVANTE_MD_CLU1_TX_MIN_US)) {
    ok = false;
  }

  return ok;
}

static bool avante_md_clu1_tx_buttons_ok(const CANPacket_t *msg, uint32_t now, bool prereqs_ok) {
  uint8_t sw_state  = msg->data[0] & AVANTE_MD_CLU1_SW_MASK;
  bool    sw_main   = (msg->data[3] & AVANTE_MD_CLU1_MAIN_MASK) != 0U;
  bool    pressed   = (sw_state != 0U) || sw_main;
  bool    new_press = !avante_md_clu1_pressing ||
                      (safety_get_ts_elapsed(now, avante_md_clu1_pressed_last_time) >= AVANTE_MD_CLU1_RELEASE_US);
  // The ECM toggles the main on every MAIN edge it hears: after a copy without MAIN, or once it has heard the
  // cluster's own frame. Each edge is judged by the lamp, which shows a toggle only some time after it: until the lamp
  // has answered the last edge, or the wait for it has run out, that edge may already have switched the main off.
  bool    main_edge = sw_main && (new_press || !avante_md_clu1_main_sent || !avante_md_clu1_relay.holding);
  bool    lamp_on   = avante_md_cruise_main_lamp_on(now);
  if (avante_md_clu1_main_unanswered &&
      ((lamp_on != avante_md_clu1_main_edge_lamp) ||
       (safety_get_ts_elapsed(now, avante_md_clu1_main_edge_time) >= AVANTE_MD_MAIN_ANSWER_US))) {
    avante_md_clu1_main_unanswered = false;
  }
  bool    main_off  = main_edge ? (lamp_on && !avante_md_clu1_main_unanswered) : avante_md_clu1_main_off;
  bool    turn_off  = pressed && (sw_state != AVANTE_MD_CLU1_SW_SET) && (!sw_main || main_off);

  bool ok = (sw_state == 0U) || (sw_state == AVANTE_MD_CLU1_SW_SET) || (sw_state == AVANTE_MD_CLU1_SW_CANCEL);
  if (ok && (sw_state == AVANTE_MD_CLU1_SW_SET)) {
    ok = prereqs_ok &&
         (vehicle_speed.min >= AVANTE_MD_SET_MIN_SPEED) &&
         (vehicle_speed.max <= AVANTE_MD_SET_MAX_SPEED);
  }

  if (ok && sw_main) {
    ok = prereqs_ok || main_off;
  }

  if (ok) {
    ok = avante_md_clu1_press_gate(now, pressed, turn_off);
  }

  if (ok) {
    avante_md_clu1_main_sent = sw_main;
    if (main_edge) {
      avante_md_clu1_main_off        = main_off;
      avante_md_clu1_main_unanswered = true;
      avante_md_clu1_main_edge_lamp  = lamp_on;
      avante_md_clu1_main_edge_time  = now;
    }
  }

  return ok;
}

// ── Speed update from TCS5 ────────────────────────────────────────────────────

static void avante_md_update_speed_from_tcs5(const CANPacket_t *msg) {
  uint16_t wheel_fl  = (uint16_t)msg->data[2] | (((uint16_t)msg->data[3] & 0xFU) << 8U);
  uint16_t wheel_fr  = ((uint16_t)msg->data[3] >> 4U) | ((uint16_t)msg->data[4] << 4U);
  uint16_t wheel_rl  = (uint16_t)msg->data[5] | (((uint16_t)msg->data[6] & 0xFU) << 8U);
  uint16_t wheel_rr  = ((uint16_t)msg->data[6] >> 4U) | ((uint16_t)msg->data[7] << 4U);
  uint32_t wheel_sum = (uint32_t)wheel_fl + (uint32_t)wheel_fr +
                       (uint32_t)wheel_rl + (uint32_t)wheel_rr;
  float wheel_avg = (float)wheel_sum / 4.0F;
  float speed_ms = wheel_avg * 0.125F / 3.6F;
  UPDATE_VEHICLE_SPEED(speed_ms);
  vehicle_moving = speed_ms > 0.1F;
}

// ── Safety hooks ─────────────────────────────────────────────────────────────

static void avante_md_rx_hook(const CANPacket_t *msg) {
  uint32_t now = microsecond_timer_get();

  if (msg->bus == (unsigned char)AVANTE_MD_MAIN_BUS) {
    if (msg->addr == AVANTE_MD_TCS1) {
      avante_md_update_rx_state(&avante_md_tcs1_state, now);
    }

    if (msg->addr == AVANTE_MD_VSM1) {
      avante_md_update_rx_state(&avante_md_vsm1_state, now);
      avante_md_vsm1_normal = avante_md_vsm1_normal_state(msg);
      avante_md_relay_rx(&avante_md_vsm1_relay, msg);
    }

    if (msg->addr == AVANTE_MD_TCS5) {
      avante_md_update_rx_state(&avante_md_tcs5_state, now);
      avante_md_update_speed_from_tcs5(msg);
    }

    if (msg->addr == AVANTE_MD_ESP2) {
      avante_md_update_rx_state(&avante_md_esp2_state, now);
    }

    if (msg->addr == AVANTE_MD_WHL_PUL) {
      avante_md_update_rx_state(&avante_md_whl_pul_state, now);
    }

    if (msg->addr == AVANTE_MD_TCU1) {
      avante_md_update_rx_state(&avante_md_tcu1_state, now);
      avante_md_tcu1_drive = avante_md_tcu1_in_drive(msg);
    }

    if (msg->addr == AVANTE_MD_TCU2) {
      avante_md_update_rx_state(&avante_md_tcu2_state, now);
      avante_md_tcu2_drive = avante_md_tcu2_in_drive(msg);
    }

    if (msg->addr == AVANTE_MD_EMS6) {
      avante_md_update_rx_state(&avante_md_ems6_state, now);
      avante_md_cruise_main_lamp = (msg->data[3] & 0x02U) != 0U;
    }
  }

  if (msg->bus == (unsigned char)AVANTE_MD_SUB_BUS) {
    if (msg->addr == AVANTE_MD_VSM2) {
      avante_md_update_rx_state(&avante_md_vsm2_state, now);
      avante_md_vsm2_normal = avante_md_vsm2_fault_free(msg);
      update_sample(&torque_driver, AVANTE_MD_DRIVER_TORQUE_SIGN * avante_md_get_vsm_torque(msg));
    }

    if (msg->addr == AVANTE_MD_SAS1) {
      avante_md_update_rx_state(&avante_md_sas1_state, now);
      avante_md_sas1_valid = avante_md_sas1_status_valid(msg);
    }

    if (msg->addr == AVANTE_MD_MDPS1) {
      avante_md_update_rx_state(&avante_md_mdps1_state, now);
    }

    if (msg->addr == AVANTE_MD_CLU1) {
      avante_md_update_rx_state(&avante_md_clu1_state, now);
      avante_md_parking_brake_off = avante_md_clu1_parking_brake_off(msg);
      avante_md_relay_rx(&avante_md_clu1_relay, msg);
    }

    if (msg->addr == AVANTE_MD_CLU2) {
      avante_md_update_rx_state(&avante_md_clu2_state, now);
      avante_md_doors_closed     = avante_md_clu2_doors_closed(msg);
      avante_md_seatbelt_latched = avante_md_clu2_seatbelt_latched(msg);
    }
  }

  // Auto-manage controls_allowed on every accepted prerequisite RX. This treats
  // the initial unseen/stale prerequisite state as a real blocking condition, so
  // the first full normal prerequisite set still needs the 100 ms stabilization
  // window before controls are allowed.
  (void)avante_md_control_prereqs_normal();
}

static bool avante_md_tx_hook(const CANPacket_t *msg) {
  // Bits a copy keeps from its stock frame: VSM1 carries openpilot's torque request, defect flag and checksum, CLU1
  // its cruise switch bits.
  static const uint8_t AVANTE_MD_VSM1_KEPT[8] = {0x00U, 0x00U, 0xFEU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0x00U};
  static const uint8_t AVANTE_MD_CLU1_KEPT[8] = {0xF8U, 0xFFU, 0xFFU, 0xFEU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
  bool tx = true;

  if ((msg->addr == AVANTE_MD_VSM1) &&
      (msg->bus  == (unsigned char)AVANTE_MD_SUB_BUS)) {
    uint32_t now    = microsecond_timer_get();
    uint32_t copied = avante_md_relay_copied_frame(&avante_md_vsm1_relay, msg, AVANTE_MD_VSM1_KEPT);

    // Fresh prerequisite check at TX time catches stale messages not yet
    // detected by the rx_hook (e.g., if a message went stale since last RX).
    bool prereqs_ok = avante_md_control_prereqs_normal();
    tx = prereqs_ok && avante_md_classic_frame(msg) && (copied != 0U) && avante_md_vsm1_tx_msg_valid(msg, now);

    if (tx) {
      avante_md_relay_sent(&avante_md_vsm1_relay, copied, now);
    }
  }

  if ((msg->addr == AVANTE_MD_CLU1) &&
      (msg->bus  == (unsigned char)AVANTE_MD_MAIN_BUS)) {
    uint32_t now    = microsecond_timer_get();
    uint32_t copied = avante_md_relay_copied_frame(&avante_md_clu1_relay, msg, AVANTE_MD_CLU1_KEPT);

    bool prereqs_ok = avante_md_control_prereqs_normal();
    bool frame_ok   = !avante_md_buses_joined(now) && avante_md_clu1_tx_frame_ok(msg, now, copied);

    // Only a frame that passes as a copy has its buttons judged, so nothing else counts toward a press.
    if (frame_ok) {
      tx = avante_md_clu1_tx_buttons_ok(msg, now, prereqs_ok);
      if (tx) {
        avante_md_relay_sent(&avante_md_clu1_relay, copied, now);
      } else {
        // A copy refused for its buttons ends the hold, so the ECM hears the cluster's next frame.
        avante_md_clu1_relay.holding = false;
      }
    } else {
      // a frame that does not pass as a copy now leaves the hold to its window
      tx = false;
    }
  }

  return tx;
}

static bool avante_md_fwd_hook(int bus_num, int addr) {
  uint32_t now = microsecond_timer_get();

  bool main_bus_sender = (addr == (int)AVANTE_MD_VSM1) || (addr == (int)AVANTE_MD_EMS6);
  if (main_bus_sender && (bus_num == (int)AVANTE_MD_SUB_BUS)) {
    avante_md_joined           = true;
    avante_md_joined_last_time = now;
  }
  bool block = avante_md_buses_joined(now);

  // The ESC's own VSM1 also passes whenever the prerequisites fail, so its stability requests reach the MDPS.
  if (!block && (addr == (int)AVANTE_MD_VSM1) && (bus_num == (int)AVANTE_MD_MAIN_BUS)) {
    bool prereqs_ok = avante_md_control_prereqs_normal();
    bool replaced   = avante_md_relay_holding(&avante_md_vsm1_relay, now, AVANTE_MD_OP_VSM1_RECENT_US);
    block = prereqs_ok && replaced;
  }

  if (!block && (addr == (int)AVANTE_MD_CLU1) && (bus_num == (int)AVANTE_MD_SUB_BUS)) {
    block = avante_md_relay_holding(&avante_md_clu1_relay, now, AVANTE_MD_OP_CLU1_RECENT_US);
  }

  return block;
}

// ── State reset and init ──────────────────────────────────────────────────────

static void avante_md_reset_state(void) {
  avante_md_reset_rx_state(&avante_md_tcs1_state);
  avante_md_reset_rx_state(&avante_md_vsm1_state);
  avante_md_reset_rx_state(&avante_md_tcs5_state);
  avante_md_reset_rx_state(&avante_md_esp2_state);
  avante_md_reset_rx_state(&avante_md_whl_pul_state);
  avante_md_reset_rx_state(&avante_md_clu1_state);
  avante_md_reset_rx_state(&avante_md_clu2_state);
  avante_md_reset_rx_state(&avante_md_tcu1_state);
  avante_md_reset_rx_state(&avante_md_tcu2_state);
  avante_md_reset_rx_state(&avante_md_vsm2_state);
  avante_md_reset_rx_state(&avante_md_sas1_state);
  avante_md_reset_rx_state(&avante_md_mdps1_state);
  avante_md_reset_rx_state(&avante_md_ems6_state);

  avante_md_vsm1_normal       = false;
  avante_md_vsm2_normal       = false;
  avante_md_sas1_valid        = false;
  avante_md_tcu1_drive        = false;
  avante_md_tcu2_drive        = false;
  avante_md_doors_closed      = false;
  avante_md_seatbelt_latched  = false;
  avante_md_parking_brake_off = false;
  avante_md_cruise_main_lamp  = false;

  avante_md_relay_reset(&avante_md_vsm1_relay);
  avante_md_relay_reset(&avante_md_clu1_relay);
  avante_md_clu1_pressing          = false;
  avante_md_clu1_press_start       = 0U;
  avante_md_clu1_pressed_last_time = 0U;
  avante_md_clu1_muted             = false;
  avante_md_clu1_mute_start        = 0U;
  avante_md_clu1_main_sent         = false;
  avante_md_clu1_main_off          = false;
  avante_md_clu1_main_unanswered   = false;
  avante_md_clu1_main_edge_lamp    = false;
  avante_md_clu1_main_edge_time    = 0U;
  avante_md_steer_req_violation_latched = false;

  avante_md_block_seen      = false;
  avante_md_block_last_time = 0U;

  avante_md_joined           = false;
  avante_md_joined_last_time = 0U;
}

static safety_config avante_md_init(uint16_t param) {
  static const CanMsg AVANTE_MD_TX_MSGS[] = {
    // A relay malfunction would latch and keep the sub bus cut off after the harness splits the buses again, so
    // joined buses are handled by the fwd hook instead.
    {AVANTE_MD_VSM1, AVANTE_MD_SUB_BUS, 8, .check_relay = false},
    {AVANTE_MD_CLU1, AVANTE_MD_MAIN_BUS, 8, .check_relay = false},
  };

  static RxCheck avante_md_rx_checks[] = {
    // Main bus — staleness only (checksum verified by framework, counter not required)
    {.msg = {{AVANTE_MD_TCS1, AVANTE_MD_MAIN_BUS, 8, 100U,
              .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    // Main bus — checksum + counter required (VSM1)
    {.msg = {{AVANTE_MD_VSM1, AVANTE_MD_MAIN_BUS, 8, 100U,
              .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},
    // Main bus — staleness only
    {.msg = {{AVANTE_MD_TCS5, AVANTE_MD_MAIN_BUS, 8, 50U,
              .ignore_checksum = true, .ignore_counter = true,
              .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{AVANTE_MD_ESP2, AVANTE_MD_MAIN_BUS, 8, 100U,
              .ignore_checksum = true, .ignore_counter = true,
              .ignore_quality_flag = true}, {0}, {0}}},
    // Main bus — checksum, no counter (WHL_PUL)
    {.msg = {{AVANTE_MD_WHL_PUL, AVANTE_MD_MAIN_BUS, 8, 100U,
              .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    // Main bus — staleness only (TCU1)
    {.msg = {{AVANTE_MD_TCU1, AVANTE_MD_MAIN_BUS, 8, 100U,
              .ignore_checksum = true, .ignore_counter = true,
              .ignore_quality_flag = true}, {0}, {0}}},
    // Main bus — checksum + counter required (TCU2, EMS6)
    {.msg = {{AVANTE_MD_TCU2, AVANTE_MD_MAIN_BUS, 8, 100U,
              .max_counter = 3U, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{AVANTE_MD_EMS6, AVANTE_MD_MAIN_BUS, 8, 100U,
              .max_counter = 3U, .ignore_quality_flag = true}, {0}, {0}}},
    // Sub bus — checksum + counter required (VSM2, SAS1)
    {.msg = {{AVANTE_MD_VSM2, AVANTE_MD_SUB_BUS, 8, 100U,
              .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{AVANTE_MD_SAS1, AVANTE_MD_SUB_BUS, 5, 100U,
              .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},
    // Sub bus — staleness only (MDPS1)
    {.msg = {{AVANTE_MD_MDPS1, AVANTE_MD_SUB_BUS, 3, 100U,
              .ignore_checksum = true, .ignore_counter = true,
              .ignore_quality_flag = true}, {0}, {0}}},
    // Sub bus — counter required (CLU1, CLU2)
    {.msg = {{AVANTE_MD_CLU1, AVANTE_MD_SUB_BUS, 8, 50U,
              .ignore_checksum = true, .max_counter = 127U,
              .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{AVANTE_MD_CLU2, AVANTE_MD_SUB_BUS, 8, 10U,
              .ignore_checksum = true, .max_counter = 15U,
              .ignore_quality_flag = true}, {0}, {0}}},
  };

  avante_md_reset_state();

  SAFETY_UNUSED(param);
  return BUILD_SAFETY_CFG(avante_md_rx_checks, AVANTE_MD_TX_MSGS);
}

extern const safety_hooks avante_md_hooks;
const safety_hooks avante_md_hooks = {
  .init             = avante_md_init,
  .rx               = avante_md_rx_hook,
  .tx               = avante_md_tx_hook,
  .fwd              = avante_md_fwd_hook,
  .get_counter      = avante_md_get_counter,
  .get_checksum     = avante_md_get_checksum,
  .compute_checksum = avante_md_compute_checksum,
};
