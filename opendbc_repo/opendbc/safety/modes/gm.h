#ifndef SAFETY_MODES_GM_H
#define SAFETY_MODES_GM_H

#include "opendbc/safety/declarations.h"

// TODO: do checksum and counter checks. Add correct timestep, 0.1s for now.
#define GM_COMMON_RX_CHECKS \
    {.msg = {{0x184, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{0x34A, 0, 5, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{0x1E1, 0, 7, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{0xBE, 0, 6, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},    /* Volt, Silverado, Acadia Denali */ \
             {0xBE, 0, 7, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},    /* Bolt EUV */ \
             {0xBE, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}}},  /* Escalade */ \
    {.msg = {{0x1C4, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{0xC9, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{0x1F1, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define GM_BTN_RESUME 2U
#define GM_BTN_SET 3U
#define GM_BTN_CANCEL 6U

// cppcheck-suppress unusedFunction ; used in ignition.h
static bool gm_ignition(const CANPacket_t *msg) {
  // SystemPowerMode (2=Run, 3=Crank Request)
  const bool car_on = GET_BIT(msg, 1U);
  // Hold ignition for 0.85 s after the car is turned off, so openpilot can make the ASCM stock again
  return car_on || ((safety.gm_ts_ignition_on != 0U) && (safety_get_ts_elapsed(safety_ts, safety.gm_ts_ignition_on) < 850000U));
}

static void gm_rx_hook(const CANPacket_t *msg) {
  const uint32_t GM_STANDSTILL_THRSLD = 10U;  // 0.311kph

  if (msg_matches(msg, 0x184U, 0U)) {
    int torque_driver_new = to_signed(GET_BYTES_BE(msg, 6, 2) & 0x7FFU, 11);
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // sample rear wheel speeds
  if (msg_matches(msg, 0x34AU, 0U)) {
    uint32_t left_rear_speed = GET_BYTES_BE(msg, 0, 2);
    uint32_t right_rear_speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = (left_rear_speed > GM_STANDSTILL_THRSLD) || (right_rear_speed > GM_STANDSTILL_THRSLD);
  }

  // ACC steering wheel buttons (GM_CAM is tied to the PCM)
  if (msg_matches(msg, 0x1E1U, 0U) && !safety_setup.gm_pcm_cruise) {
    uint8_t button = (msg->data[5] & 0x70U) >> 4;

    // enter controls on falling edge of set or rising edge of resume (avoids fault)
    bool set = (button != GM_BTN_SET) && (safety.cruise_button_prev == GM_BTN_SET);
    bool res = (button == GM_BTN_RESUME) && (safety.cruise_button_prev != GM_BTN_RESUME);
    if (set || res) {
      enter_controls();
    }

    // exit controls on cancel press
    if (button == GM_BTN_CANCEL) {
      exit_controls();
    }

    safety.cruise_button_prev = button;
  }

  // Reference for brake pressed signals:
  // https://github.com/commaai/openpilot/blob/master/selfdrive/car/gm/carstate.py
  if (msg_matches(msg, 0xBEU, 0U) && (safety_setup.gm_hw == GM_ASCM)) {
    safety.brake_pressed = msg->data[1] >= 8U;
  }

  if (msg_matches(msg, 0xC9U, 0U) && (safety_setup.gm_hw == GM_CAM)) {
    safety.brake_pressed = GET_BIT(msg, 40U);
  }

  if (msg_matches(msg, 0x1C4U, 0U)) {
    safety.gas_pressed = msg->data[5] != 0U;

    // enter controls on rising edge of ACC, exit controls when ACC off
    if (safety_setup.gm_pcm_cruise) {
      bool cruise_engaged = (msg->data[1] >> 5) != 0U;
      pcm_cruise_check(cruise_engaged);
    }
  }

  if (msg_matches(msg, 0xBDU, 0U)) {
    safety.regen_braking = (msg->data[0] >> 4) != 0U;
  }

  if (msg_matches(msg, 0x1F1U, 0U) && safety_setup.gm_disable_ascm_lka_acc) {
    if (GET_BIT(msg, 1U)) {
      safety.gm_ts_ignition_on = safety_ts;  // for gm_ignition, which runs outside the safety hooks and can't write it
    } else {
      safety.safety_mode_cnt = 0U;  // car is off: openpilot enables the ASCM's LKA and ACC again
    }
  }
}

static bool gm_tx_hook(const CANPacket_t *msg) {
  // Volt (GM_PARAM_VOLT_4NM) commands at 50 Hz with a speed-scheduled rise that peaks at 10 Nm/s, 20 counts per
  // command (CarControllerParams.VOLT_STEER_SLEW_V). Panda has no vehicle speed here, so it guards the peak only.
  // max_rate_down is the least the command must fall per message while the driver overrides; the sender falls by
  // this much then (STEER_DELTA_DOWN_OVERRIDE) and by its speed schedule otherwise. max_rt_delta: 13 commands can
  // land in one 250 ms window (260), plus two commands of margin.
  const TorqueSteeringLimits GM_STEERING_LIMITS = {
    .max_torque = safety_setup.gm_volt_4nm ? 400 : 300,
    .max_rate_up = safety_setup.gm_volt_4nm ? 20 : 10,
    .max_rate_down = safety_setup.gm_volt_4nm ? 20 : 15,
    .driver_torque_allowance = 65,
    .driver_torque_multiplier = 4,
    .max_rt_delta = safety_setup.gm_volt_4nm ? 300 : 128,
    .type = TorqueDriverLimited,
  };

  bool tx = true;

  // BRAKE: the EBCM request is a signed acceleration in 0.01 m/s^2 counts, not a brake pressure
  if (msg->addr == 0x315U) {
    const uint32_t raw = GET_BYTES_BE(msg, 0, 2) & 0xFFFU;
    const int request = to_signed(raw, 12);
    if (longitudinal_accel_checks(request, *safety_setup.gm_long_limits)) {
      tx = false;
    }
  }

  // LKA STEER: safety check
  if (msg->addr == 0x180U) {
    int desired_torque = to_signed(GET_BYTES_BE(msg, 0, 2) & 0x7FFU, 11);

    bool steer_req = GET_BIT(msg, 3U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, GM_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // ACC POWERTRAIN: axle torque safety check
  if (msg->addr == 0x2CBU) {
    bool apply = GET_BIT(msg, 0U);
    // convert float CAN signal to an int for gas checks: 22534 / 0.125 = 180272
    int gas_regen = from_offset(GET_BYTES_BE(msg, 1, 3) & 0x7FFFFU, 180272);

    // Allow apply bit in pre-enabled and overriding states
    const bool apply_violation = !safety.controls_allowed && apply;
    const bool gas_violation = longitudinal_gas_checks(gas_regen, *safety_setup.gm_long_limits);
    bool violation = apply_violation || gas_violation;

    if (violation) {
      tx = false;
    }
  }

  // AEB: block all actuation. 0x320 and 0x321 carry the same brake request, 0x325 a separate one, 0x2CD reduces torque
  const uint32_t AEB_320_COUNTER_MASK = 0x60000000U;
  const bool aeb_req = (msg->addr == 0x320U) && ((GET_BYTES_BE(msg, 0, 4) & ~AEB_320_COUNTER_MASK) != 0U);
  const bool aeb_req_2 = (msg->addr == 0x321U) && (GET_BYTES_BE(msg, 0, 2) != 0x1000U);
  const bool aeb_req_3 = (msg->addr == 0x325U) && ((GET_BYTES_BE(msg, 2, 4) & 0x3FFFFFFEU) != 0U);
  const bool aeb_torque_req = (msg->addr == 0x2CDU) && GET_BIT(msg, 15U);
  if (aeb_req || aeb_req_2 || aeb_req_3 || aeb_torque_req) {
    tx = false;
  }

  // ASCM: openpilot may only change its RAM and fill in for it while there's no relay check. A restart or car-off pauses that for 1 to 2 s
  if (safety_setup.gm_disable_ascm_lka_acc && (msg->addr == 0x24BU) && (GET_BYTES_BE(msg, 0, 4) == 0x03AE0302U)) {
    safety.safety_mode_cnt = 0U;
  }
  const bool ascm_restarting = safety_setup.gm_disable_ascm_lka_acc && (safety.safety_mode_cnt <= 1U);
  const bool only_restarting = (msg->addr == 0x24BU) || (msg->addr == 0x6F2U) || (msg->addr == 0x2CDU) || (msg->addr == 0x365U) ||
                               (msg->addr == 0x510U) || (msg->addr == 0x320U) || (msg->addr == 0x321U) || (msg->addr == 0x325U);
  if (only_restarting && !ascm_restarting) {
    tx = false;
  }

  // BUTTONS: used for resume spamming and cruise cancellation with stock longitudinal
  if (safety_setup.gm_pcm_cruise && (msg->addr == 0x1E1U)) {
    uint8_t button = (msg->data[5] >> 4) & 0x7U;

    bool allowed_cancel = (button == 6U) && safety.cruise_engaged_prev;
    if (!allowed_cancel) {
      tx = false;
    }
  }

  return tx;
}

static safety_config gm_init(uint16_t param) {
  const uint16_t GM_PARAM_HW_CAM = 1;
  const uint16_t GM_PARAM_EV = 4;
  const uint16_t GM_PARAM_DISABLE_ASCM_LKA_ACC = 8;
  const uint16_t GM_PARAM_VOLT_4NM = 32;

  // common safety checks assume unscaled integer values
  enum { GM_GAS_TO_CAN = 8 };  // 1 / 0.125

  static const LongitudinalLimits GM_ASCM_LONG_LIMITS = {
    // Powertrain torque limits, converted from Nm to CAN counts.
    .max_gas = 1018 * GM_GAS_TO_CAN,
    .min_gas = -650 * GM_GAS_TO_CAN,
    .inactive_gas = -650 * GM_GAS_TO_CAN,
    // Brake controller acceleration limits, 0.01 m/s^2 per count.
    .min_accel = -400,  // Maximum requested deceleration.
    .max_accel = 200,   // Positive requests only release braking already applied (creep/downhill hold).
    .inactive_accel = 0,
  };

  static const CanMsg GM_ASCM_TX_MSGS[] = {
    {0x180, 0, 4, .check_relay = true},
    {0x409, 0, 7, .check_relay = false},
    {0x40A, 0, 7, .check_relay = false},
    {0x2CB, 0, 8, .check_relay = true},
    {0x370, 0, 6, .check_relay = false},
    {0x24B, 0, 8, .check_relay = false},  // ASCM diagnostics
    {0x6F2, 0, 8, .check_relay = false},  // ASCM XCP
    {0x6F2, 2, 8, .check_relay = false},
    {0xA1, 1, 7, .check_relay = false},
    {0x306, 1, 8, .check_relay = false},
    {0x308, 1, 7, .check_relay = false},
    {0x310, 1, 2, .check_relay = false},
    {0x315, 2, 5, .check_relay = false},
    // fill-in for the ASCM's other messages while it restarts
    {0x2CD, 0, 5, .check_relay = false},
    {0x365, 0, 4, .check_relay = false},
    {0x510, 0, 4, .check_relay = false},
    {0x320, 2, 6, .check_relay = false},
    {0x321, 2, 5, .check_relay = false},
    {0x325, 2, 8, .check_relay = false},
  };

  static const LongitudinalLimits GM_CAM_LONG_LIMITS = {
    // Powertrain torque limits, converted from Nm to CAN counts.
    .max_gas = 1346 * GM_GAS_TO_CAN,
    .min_gas = -540 * GM_GAS_TO_CAN,
    .inactive_gas = -500 * GM_GAS_TO_CAN,
    // Brake controller acceleration limits, 0.01 m/s^2 per count.
    .min_accel = -400,  // Maximum requested deceleration.
    .max_accel = 200,   // Positive requests only release braking already applied (creep/downhill hold).
    .inactive_accel = 0,
  };

#ifdef ALLOW_DEBUG
  // block PSCMStatus (0x184); forwarded through openpilot to hide an alert from the camera
  static const CanMsg GM_CAM_LONG_TX_MSGS[] = {
    {0x180, 0, 4, .check_relay = true},
    {0x315, 0, 5, .check_relay = true},
    {0x2CB, 0, 8, .check_relay = true},
    {0x370, 0, 6, .check_relay = true},
    {0x184, 2, 8, .check_relay = true},
  };
#endif

  static const RxCheck gm_rx_checks[] = {
    GM_COMMON_RX_CHECKS
  };

  static const RxCheck gm_ev_rx_checks[] = {
    GM_COMMON_RX_CHECKS
    {.msg = {{0xBD, 0, 7, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const CanMsg GM_CAM_TX_MSGS[] = {
    {0x180, 0, 4, .check_relay = true},
    {0x1E1, 2, 7, .check_relay = false},
    {0x184, 2, 8, .check_relay = true},
  };

  if (GET_FLAG(param, GM_PARAM_HW_CAM)) {
    safety_setup.gm_hw = GM_CAM;
    safety_setup.gm_long_limits = &GM_CAM_LONG_LIMITS;
  } else {
    safety_setup.gm_hw = GM_ASCM;
    safety_setup.gm_long_limits = &GM_ASCM_LONG_LIMITS;
  }

  safety_setup.gm_pcm_cruise = (safety_setup.gm_hw == GM_CAM);
  safety_setup.gm_disable_ascm_lka_acc = GET_FLAG(param, GM_PARAM_DISABLE_ASCM_LKA_ACC);
  safety_setup.gm_volt_4nm = GET_FLAG(param, GM_PARAM_VOLT_4NM);

  safety_config ret;
  if (safety_setup.gm_hw == GM_CAM) {
    ret = BUILD_SAFETY_CFG(gm_rx_checks, GM_CAM_TX_MSGS);
#ifdef ALLOW_DEBUG
    const uint16_t GM_PARAM_HW_CAM_LONG = 2;
    const bool gm_cam_long = GET_FLAG(param, GM_PARAM_HW_CAM_LONG);
    safety_setup.gm_pcm_cruise = !gm_cam_long;
    if (gm_cam_long) {
      ret = BUILD_SAFETY_CFG(gm_rx_checks, GM_CAM_LONG_TX_MSGS);
    }
#endif
  } else {
    ret = BUILD_SAFETY_CFG(gm_rx_checks, GM_ASCM_TX_MSGS);
  }

  const bool gm_ev = GET_FLAG(param, GM_PARAM_EV);
  if (gm_ev) {
    SET_RX_CHECKS(gm_ev_rx_checks, ret);
  }

  // ASCM does not forward any messages
  if (safety_setup.gm_hw == GM_ASCM) {
    ret.disable_forwarding = true;
  }
  return ret;
}

static const safety_hooks gm_hooks = {
  .init = gm_init,
  .rx = gm_rx_hook,
  .tx = gm_tx_hook,
};

#endif  // SAFETY_MODES_GM_H
