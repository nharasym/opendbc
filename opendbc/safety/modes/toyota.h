#ifndef SAFETY_MODES_TOYOTA_H
#define SAFETY_MODES_TOYOTA_H

#include "opendbc/safety/declarations.h"

// Stock longitudinal
#define TOYOTA_BASE_TX_MSGS \
  {0x191, 0, 8, .check_relay = true}, {0x412, 0, 8, .check_relay = true}, {0x1D2, 0, 8, .check_relay = false},  /* LKAS + LTA + PCM cancel cmd */  \

#define TOYOTA_COMMON_TX_MSGS \
  TOYOTA_BASE_TX_MSGS \
  {0x2E4, 0, 5, .check_relay = true}, \
  {0x343, 0, 8, .check_relay = false},  /* ACC cancel cmd */  \

#define TOYOTA_COMMON_SECOC_TX_MSGS \
  TOYOTA_BASE_TX_MSGS \
  {0x2E4, 0, 8, .check_relay = true}, {0x131, 0, 8, .check_relay = true}, \
  {0x343, 0, 8, .check_relay = false},  /* ACC cancel cmd */ \

#define TOYOTA_COMMON_LONG_TX_MSGS \
  TOYOTA_COMMON_TX_MSGS \
  /* DSU bus 0 */ \
  {0x283, 0, 7, .check_relay = false}, {0x2E6, 0, 8, .check_relay = false}, {0x2E7, 0, 8, .check_relay = false}, {0x33E, 0, 7, .check_relay = false}, \
  {0x344, 0, 8, .check_relay = false}, {0x365, 0, 7, .check_relay = false}, {0x366, 0, 7, .check_relay = false}, {0x4CB, 0, 8, .check_relay = false}, \
  /* DSU bus 1 */ \
  {0x128, 1, 6, .check_relay = false}, {0x141, 1, 4, .check_relay = false}, {0x160, 1, 8, .check_relay = false}, {0x161, 1, 7, .check_relay = false}, \
  {0x470, 1, 4, .check_relay = false}, \
  /* PCS_HUD */                        \
  {0x411, 0, 8, .check_relay = false}, \
  /* radar diagnostic address */       \
  {0x750, 0, 8, .check_relay = false}, \
  /* ACC */                            \
  {0x343, 0, 8, .check_relay = true},  \

#define TOYOTA_COMMON_SECOC_LONG_TX_MSGS \
  TOYOTA_COMMON_SECOC_TX_MSGS \
  {0x343, 0, 8, .check_relay = true}, \
  {0x183, 0, 8, .check_relay = true},  /* ACC_CONTROL_2 */ \

#define TOYOTA_COMMON_RX_CHECKS(lta)                                                                                                       \
  {.msg = {{ 0xaa, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},      \
  {.msg = {{0x260, 0, 8, 50U, .ignore_counter = true, .ignore_quality_flag=!(lta)}, { 0 }, { 0 }}},  \
  /* MADS: LDA/LKAS button presses arrive via the camera's LKAS_HUD, which has no fixed rate (~1Hz + on change), */                         \
  /* so it is exempt from both frequency and liveness enforcement: a silent camera must never block controls */                            \
  {.msg = {{0x412, 2, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true, .ignore_lag_check = true}, { 0 }, { 0 }}},  \

#define TOYOTA_RX_CHECKS(lta)                                                                                                               \
  TOYOTA_COMMON_RX_CHECKS(lta)                                                                                                              \
  {.msg = {{0x1D2, 0, 8, 33U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                            \
  {.msg = {{0x226, 0, 8, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},  { 0 }, { 0 }}},  \

#define TOYOTA_ALT_BRAKE_RX_CHECKS(lta)                                                                                                    \
  TOYOTA_COMMON_RX_CHECKS(lta)                                                                                                             \
  {.msg = {{0x1D2, 0, 8, 33U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                           \
  {.msg = {{0x224, 0, 8, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define TOYOTA_SECOC_RX_CHECKS                                                                                                             \
  TOYOTA_COMMON_RX_CHECKS(false)                                                                                                           \
  {.msg = {{0x176, 0, 8, 32U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                           \
  {.msg = {{0x116, 0, 8, 42U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0x101, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define TOYOTA_PCM_CRUISE_2_ADDR_CHECK                                                                                                     \
  {.msg = {{0x1D3, 0, 8, 33U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define TOYOTA_DSU_CRUISE_ADDR_CHECK                                                                                                      \
  {.msg = {{0x365, 0, 7, 5U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},  \

#define TOYOTA_GAS_INTERCEPTOR_ADDR_CHECK                                                   \
  {.msg = {{0x201, 0, 6, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

// HL-FEAT(brake-hold): 0x361 (DBC name CLUTCH) carries the cruise stalk's RES (byte0 bit5) at ~15.5 Hz with no checksum or
// counter. Checked only with the RES hand-back on, and exempt from liveness: a missing 0x361 only means no RES hand-back,
// it must never end or block normal engagement
#define TOYOTA_BRAKE_HOLD_RES_ADDR_CHECK                                                                                                   \
  {.msg = {{0x361, 0, 8, 15U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_lag_check = true}, { 0 }, { 0 }}},  \

// HL-FEAT(low-set-speed): the comma's number on the dash (opendbc/sunnypilot/car/toyota/low_set_speed.py, THE DASH
// NUMBER). 0x399 (PCM_CRUISE_SM) is the PCM's own frame on bus 0, every 1.02-1.03 s and on every change, no checksum or
// counter: byte0 bit4 MAIN_ON, byte1 the cruise state, the distance lines and the ACC fault bit, byte3 UI_SET_SPEED, the
// number the cluster shows. Checked only with the dash switch on, and exempt from liveness: a missing 0x399 only means no
// number of the comma's, it must never end or block engagement.
#define TOYOTA_DASH_SPEED_ADDR_CHECK                                                                                                       \
  {.msg = {{0x399, 0, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true, .ignore_lag_check = true}, { 0 }, { 0 }}},  \

// The comma may send back the frame the car last sent with only byte3 changed, to a number from 1 up to the car's own: a
// lower number than the car's own, never a higher one, and every other bit (main on, the state, the fault bit) as the car
// last said. A frame of the car's that says anything new (armed after a brake or cancel) takes over at once, as nothing
// built on the frame before matches it. At most TOYOTA_DASH_SENDS_PER_FRAME sends per received frame (1.5 s at the
// comma's 20 Hz), and only a 0x399 frame of the car's refills them: once the car's frames stop, the comma has those few
// left and no more. The kept frame is not aged; the count is the bound
#define TOYOTA_DASH_SPEED_BYTE 3
#define TOYOTA_DASH_SENDS_PER_FRAME 30U

// HL-FIX(lkas-button) MADS LDA/LKAS button decode, state in SafetyState (safety.toyota_*): toyota_lkas_hud_look is the look of the
// camera's last LKAS_HUD, its off look or any other (on). Unsynced (the zero value, also after (re)init) makes the
// first sample only a baseline that can never count
#define TOYOTA_LKAS_HUD_UNSYNCED 0U
#define TOYOTA_LKAS_HUD_OFF 1U
#define TOYOTA_LKAS_HUD_ON 2U

// HL-FEAT(brake-hold): hand-back from the PCM's standstill hold. openpilot/opendbc's sunnypilot/car/toyota/brake_hold.py
// mirrors this machine exactly (lockstep test: tests/test_toyota_brake_hold_lockstep.py), read its docstring first.
// After a brake press at an openpilot stop the PCM holds in CRUISE_STATE 7 with CRUISE_ACTIVE still 1; it leaves the hold
// (7 -> 11 -> 8) only on driver input. Grant on that exit when the brake is up and the driver's input is in evidence:
// GAS_RELEASED=0 in the exit frame itself, or (RES path) a brake-free RES rising edge in the last
// TOYOTA_RES_PRE_SAMPLES 0x361 samples before it or the first TOYOTA_RES_POST_SAMPLES after it, each window also no
// longer than TOYOTA_RES_PCM_FRAMES PCM_CRUISE frames.
// Both RES windows also close after TOYOTA_RES_PCM_FRAMES PCM_CRUISE frames (33 Hz, 30.2 ms median: ~150 ms), so a 0x361
// stall (it is liveness-exempt) can never hold one open. The logged RES samples land within one PCM_CRUISE frame of the
// exit, and two 0x361 samples (<= 129 ms) always fit in five frames.
#define TOYOTA_PCM_STANDSTILL_HOLD 7U
#define TOYOTA_RES_PRE_SAMPLES 2U
#define TOYOTA_RES_POST_SAMPLES 2U
#define TOYOTA_RES_PCM_FRAMES 5U
#define TOYOTA_RES_AGE_MAX 255U

static uint32_t toyota_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U) + (uint8_t)(len);
  for (uint32_t i = 0U; (i + 1U) < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static uint32_t toyota_get_checksum(const CANPacket_t *msg) {
  uint32_t checksum_byte = GET_LEN(msg) - 1U;
  return (uint8_t)(msg->data[checksum_byte]);
}

static bool toyota_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x260U) {
    valid = !GET_BIT(msg, 3U);  // STEER_TORQUE_SENSOR.STEER_ANGLE_INITIALIZING
  }
  if (msg->addr == 0xaaU) {  // WHEEL_SPEEDS
    // each wheel speed is 1-bit fault + 15-bit speed
    valid = true;
    for (uint8_t i = 0U; i < 4U; i += 1U) {
      if (GET_BIT(msg, (i * 16U) + 7U)) {  // WHEEL_SPEED_xx_FAULT
        valid = false;
        break;
      }
    }
  }
  return valid;
}

static int TOYOTA_GET_INTERCEPTOR(const CANPacket_t *msg) {
  uint16_t val1 = (uint16_t)((uint16_t)msg->data[0] << 8U) | (uint16_t)msg->data[1];
  uint16_t val2 = (uint16_t)((uint16_t)msg->data[2] << 8U) | (uint16_t)msg->data[3];
  uint16_t avg  = (uint16_t)((val1 + val2) / 2U);

  return (int)avg;
}

// HL-FEAT(brake-hold): one PCM_CRUISE frame. Grants on a brake-free hold exit with the accelerator, or with a recent RES
// edge; with the RES path on, an exit without either arms the pending-exit latch for the next RES samples.
static void toyota_brake_hold_pcm_cruise(bool cruise_engaged, uint8_t cruise_state, bool gas_pressed) {
  const bool hold = cruise_engaged && (cruise_state == TOYOTA_PCM_STANDSTILL_HOLD);
  const bool hold_exit = safety.toyota_pcm_hold_prev && cruise_engaged && (cruise_state != TOYOTA_PCM_STANDSTILL_HOLD);
  if (safety.toyota_hold_exit_pcm_left > 0U) {
    safety.toyota_hold_exit_pcm_left -= 1U;
  }
  if (!cruise_engaged || hold || (safety.toyota_hold_exit_pcm_left == 0U)) {
    safety.toyota_hold_exit_pending = 0U;
  }

  const bool brake_free_exit = hold_exit && !safety.brake_pressed;
  const bool res_recent = safety_setup.toyota_brake_hold_res && (safety.toyota_res_edge_age < TOYOTA_RES_PRE_SAMPLES) &&
                          (safety.toyota_res_edge_pcm_age < TOYOTA_RES_PCM_FRAMES);
  if (brake_free_exit && (gas_pressed || res_recent)) {
    enter_controls();
  }
  if (brake_free_exit && !gas_pressed && !res_recent && safety_setup.toyota_brake_hold_res) {
    safety.toyota_hold_exit_pending = TOYOTA_RES_POST_SAMPLES;
    safety.toyota_hold_exit_pcm_left = TOYOTA_RES_PCM_FRAMES;
  }
  if (safety.toyota_res_edge_pcm_age < TOYOTA_RES_AGE_MAX) {
    safety.toyota_res_edge_pcm_age += 1U;
  }
  safety.toyota_pcm_hold_prev = hold;
}

// HL-FEAT(brake-hold): one 0x361 sample (RES path only). A RES edge counts only with the brake up; it grants a pending
// exit, and otherwise stays usable for the next TOYOTA_RES_PRE_SAMPLES samples.
static void toyota_brake_hold_res_sample(bool res) {
  const bool res_edge = res && !safety.toyota_res_prev && !safety.brake_pressed;
  if (res_edge) {
    safety.toyota_res_edge_age = 0U;
    safety.toyota_res_edge_pcm_age = 0U;
  }
  if (!res_edge && (safety.toyota_res_edge_age < TOYOTA_RES_AGE_MAX)) {
    safety.toyota_res_edge_age += 1U;
  }
  safety.toyota_res_prev = res;

  if ((safety.toyota_hold_exit_pending > 0U) && res_edge) {
    enter_controls();
    safety.toyota_hold_exit_pending = 0U;
  }
  if (safety.toyota_hold_exit_pending > 0U) {
    safety.toyota_hold_exit_pending -= 1U;
  }
}

static void toyota_rx_hook(const CANPacket_t *msg) {
  // a button pulse lasts exactly one processed message: clear it on the next rx of any
  // address so back-to-back presses (each a new LKAS_HUD look) each
  // form a distinct rising edge for the MADS layer — without this, the pulse persists
  // until the next 0x412 (~1s) and a rapid second press cannot produce a new edge
  if (safety.toyota_lda_button_pulse && (safety.mads_button_press == MADS_BUTTON_PRESSED)) {
    safety.mads_button_press = MADS_BUTTON_NOT_PRESSED;
    safety.toyota_lda_button_pulse = false;
  }

  // get eps motor torque (0.66 factor in dbc)
  if (msg_matches(msg, 0x260U, 0U)) {
    int torque_meas_new = to_signed(GET_BYTES_BE(msg, 5, 2), 16);

    // scale by dbc_factor
    torque_meas_new = (torque_meas_new * safety_setup.toyota_dbc_eps_torque_factor) / 100;

    // update array of sample
    update_sample(&safety.torque_meas, torque_meas_new);

    // increase torque_meas by 1 to be conservative on rounding
    safety.torque_meas.min--;
    safety.torque_meas.max++;

    // driver torque for angle limiting
    int torque_driver_new = to_signed(GET_BYTES_BE(msg, 1, 2), 16);
    update_sample(&safety.torque_driver, torque_driver_new);

    // LTA request angle should match current angle while inactive, clipped to max accepted angle.
    // note that angle can be relative to init angle on some TSS2 platforms, LTA has the same offset
    bool steer_angle_initializing = GET_BIT(msg, 3U);
    if (!steer_angle_initializing) {
      int angle_meas_new = to_signed(GET_BYTES_BE(msg, 3, 2), 16);
      update_sample(&safety.angle_meas, angle_meas_new);
    }
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  // exit controls on rising edge of gas press, if not alternative experience
  // exit controls on rising edge of brake press
  if (safety_setup.toyota_secoc) {
    if (msg_matches(msg, 0x176U, 0U)) {
      bool cruise_engaged = GET_BIT(msg, 5U);  // PCM_CRUISE.CRUISE_ACTIVE
      pcm_cruise_check(cruise_engaged);
    }
    if (msg_matches(msg, 0x116U, 0U)) {
      safety.gas_pressed = msg->data[1] != 0U;  // GAS_PEDAL.GAS_PEDAL_USER
    }
    if (msg_matches(msg, 0x101U, 0U)) {
      safety.brake_pressed = GET_BIT(msg, 3U);  // BRAKE_MODULE.BRAKE_PRESSED (toyota_rav4_prime_generated.dbc)
    }
  } else {
    if (msg_matches(msg, 0x1D2U, 0U)) {
      bool cruise_engaged = GET_BIT(msg, 5U);  // PCM_CRUISE.CRUISE_ACTIVE
      pcm_cruise_check(cruise_engaged);

      if (!safety_setup.enable_gas_interceptor) {
        safety.gas_pressed = !GET_BIT(msg, 4U);  // PCM_CRUISE.GAS_RELEASED
      }

      // HL-FEAT(brake-hold): PCM_CRUISE.CRUISE_STATE (55|4) and the frame's own GAS_RELEASED
      if (safety_setup.toyota_brake_hold) {
        toyota_brake_hold_pcm_cruise(cruise_engaged, (uint8_t)(msg->data[6] >> 4U), !GET_BIT(msg, 4U));
      }
    }
    if (!safety_setup.toyota_alt_brake && msg_matches(msg, 0x226U, 0U)) {
      safety.brake_pressed = GET_BIT(msg, 37U);  // BRAKE_MODULE.BRAKE_PRESSED (toyota_nodsu_pt_generated.dbc)
    }
    if (safety_setup.toyota_alt_brake && msg_matches(msg, 0x224U, 0U)) {
      safety.brake_pressed = GET_BIT(msg, 5U);  // BRAKE_MODULE.BRAKE_PRESSED (toyota_new_mc_pt_generated.dbc)
    }

    // HL-FEAT(brake-hold): 0x361 byte0 bit5 is RES; any brake press, however short, cancels a pending hold exit
    if (safety_setup.toyota_brake_hold_res && msg_matches(msg, 0x361U, 0U)) {
      toyota_brake_hold_res_sample(GET_BIT(msg, 5U));
    }
    // HL-FEAT(low-set-speed): keep the car's latest 0x399 frame, the only one the comma may send back (with a lower number)
    if (safety_setup.toyota_dash_speed && msg_matches(msg, 0x399U, 0U)) {
      for (int i = 0; i < 8; i++) {
        safety.toyota_dash_frame[i] = msg->data[i];
      }
      safety.toyota_dash_sends_left = TOYOTA_DASH_SENDS_PER_FRAME;
    }
    if (safety.brake_pressed) {
      safety.toyota_hold_exit_pending = 0U;
    }
  }

  if (msg_matches(msg, 0x1D3U, 0U)) {
    safety.acc_main_on = GET_BIT(msg, 15U);
  }

  if (msg_matches(msg, 0x365U, 0U)) {
    safety.acc_main_on = GET_BIT(msg, 0U);
  }

  // sample gas interceptor
  if (msg_matches(msg, 0x201U, 0U)) {
    // panda interceptor threshold needs to be equivalent to openpilot threshold to avoid controls mismatches
    // If thresholds are mismatched then it is possible for panda to see the gas fall and rise while openpilot is in the pre-enabled state
    // Threshold calculated from DBC gains: round((((15 + 75.555) / 0.159375) + ((15 + 151.111) / 0.159375)) / 2) = 805
    const int toyota_gas_interceptor_thrsld = 805;

    int gas_interceptor = TOYOTA_GET_INTERCEPTOR(msg);
    safety.gas_pressed = gas_interceptor > toyota_gas_interceptor_thrsld;

    safety.gas_interceptor_prev = gas_interceptor;
  }

  // sample speed
  if (msg_matches(msg, 0xaaU, 0U)) {
    int speed = 0;
    bool moving = false;
    // sum 4 wheel speeds. conversion: raw * 0.01 - 67.67
    for (int i = 0; i < 8; i += 2) {
      uint32_t wheel_speed_raw = GET_BYTES_BE(msg, i, 2) & 0x7FFFU;
      int wheel_speed = (int)wheel_speed_raw - 6767;
      speed += wheel_speed;
      // moving if any wheel turns, either way, even when the speeds sum to zero
      moving = moving || (wheel_speed != 0);
    }
    safety.vehicle_moving = moving;

    UPDATE_VEHICLE_SPEED((float)speed / 4.0f * 0.01f * KPH_TO_MS);
  }

  // HL-FIX(lkas-button) MADS: the LDA/LKAS button is wired to the camera. Measured on-car (2023 Highlander, every
  // logged drive 2026-07 to 2026-12): each physical press switches the camera's own lane tracing on or off, and the
  // LKAS_HUD it sends at once shows which. Off is one look only: LKAS_STATUS 0 with no lane lines (LEFT_LINE 0,
  // RIGHT_LINE 0). Every other look is on: standby (1), active (2), a departure warning (3), and the looks that keep
  // the lane lines with LKAS_STATUS 0: the fault state after the camera gave up steering (LDA_UNAVAILABLE, kept until
  // the next press), a malfunction, and a blip of a few tenths of a second inside its active state. Every switch-on
  // leaves the off look for a nonzero LKAS_STATUS with LDA_ON_MESSAGE (the cluster's 6 s "LKA ON" pulse) set in that
  // frame; a camera that becomes ready with lane tracing remembered on has no pulse. Not in those logs: a blocked or
  // adjusting camera, another LDA setting in the car's menu, any other car's camera.
  // So a press is: the off look -> LKAS_STATUS nonzero WITH the pulse (on), or any other look -> the off look (off).
  // The camera's own moves between its on looks (1 <-> 2, its cancel 2 -> 0 with LDA_UNAVAILABLE, the blip and its
  // return) are not presses. Mirror each press as a single-message button pulse for the MADS lateral grant. The
  // first sample after (re)init only sets the baseline. A press counts regardless of ACC main: the physical button
  // is fresh driver intent and stock LTA has no main-cruise requirement (openpilot mirrors this with allow_always);
  // the acc_main FALLING edge still revokes lateral in the generic MADS layer (master off switch). openpilot's
  // carstate applies the identical rule: the two layers must stay in lockstep or the permission layers desync
  // (EPS starvation). The rule before this one read LKAS_STATUS edges alone: it missed the press out of the fault
  // state and the press out of the active state, and counted a blip that returned while the pulse was still set.
  if (msg_matches(msg, 0x412U, 2U)) {
    const uint8_t lkas_status = (uint8_t)((msg->data[0] >> 6U) & 0x3U);
    const uint8_t lane_lines = (uint8_t)((msg->data[0] >> 2U) & 0xFU);  // LEFT_LINE and RIGHT_LINE
    const uint8_t lda_on_message = (uint8_t)((msg->data[3] >> 6U) & 0x3U);
    const bool hud_off = (lkas_status == 0U) && (lane_lines == 0U);
    bool pressed = false;
    // two independent ifs, no else-if and no empty else, to match upstream's style (#3753) and stay MISRA-clean;
    // an unsynced tracker takes neither
    if (safety.toyota_lkas_hud_look == TOYOTA_LKAS_HUD_OFF) {
      pressed = (lkas_status != 0U) && (lda_on_message != 0U);
    }
    if (safety.toyota_lkas_hud_look == TOYOTA_LKAS_HUD_ON) {
      pressed = hud_off;
    }
    safety.mads_button_press = pressed ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    safety.toyota_lda_button_pulse = pressed;
    safety.toyota_lkas_hud_look = hud_off ? TOYOTA_LKAS_HUD_OFF : TOYOTA_LKAS_HUD_ON;
  }
}

// true if both the smallest and largest recent samples are beyond +/-limit
static bool toyota_torque_over_limit(const struct sample_t *sample, const int limit) {
  return safety_max_limit_check(sample->min, limit, -limit) && safety_max_limit_check(sample->max, limit, -limit);
}

static bool toyota_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits TOYOTA_TORQUE_STEERING_LIMITS = {
    .max_torque = safety_setup.toyota_steer_max,  // HL-FEAT(torque-cap): 1500 unless the torque limit setting raised it
    .max_rate_up = 15,          // ramp up slow
    .max_rate_down = 25,        // ramp down fast
    .max_torque_error = 350,    // max torque cmd in excess of motor torque
    .max_rt_delta = 450,        // the real time limit is 1800/sec, a 20% buffer
    .type = TorqueMotorLimited,

    // the EPS faults when the steering angle rate is above a certain threshold for too long. to prevent this,
    // we allow setting STEER_REQUEST bit to 0 while maintaining the requested torque value for a single frame
    .min_valid_request_frames = 17,
    .max_invalid_request_frames = 1,
    .min_valid_request_rt_interval = 162000,  // 162ms; a ~10% buffer on cutting every 18 frames
    .has_steer_req_tolerance = true,
  };

  static const AngleSteeringLimits TOYOTA_ANGLE_STEERING_LIMITS = {
    // LTA angle limits
    // factor for STEER_TORQUE_SENSOR->STEER_ANGLE and STEERING_LTA->STEER_ANGLE_CMD (1 / 0.0573)
    .max_angle = 1657,  // EPS only accepts up to 94.9461
    .angle_deg_to_can = 17.452007f,
    .angle_rate_up_lookup = {
      {5.f, 25.f, 25.f},
      {0.3f, 0.15f, 0.15f}
    },
    .angle_rate_down_lookup = {
      {5.f, 25.f, 25.f},
      {0.36f, 0.26f, 0.26f}
    },
  };

  // HL-FEAT(angle-steer): the Highlander steered by angle by the ToyotaAngleSteering switch (toyota_sp_angle_steering,
  // openpilot/opendbc sunnypilot/car/toyota/angle_steer.py). The angle moves under the vehicle-model limits (lateral
  // acceleration and jerk, as on Tesla) instead of the speed table, and three bounds the table rules do not have hold
  // while a request is set:
  //  - the angle is within what the EPS accepts, or the wheel limit setting (the table rules bound it only while NOT steering),
  //  - the angle is within TOYOTA_SP_LTA_MAX_TRACK_ERROR of the recent measured wheel angles (their smallest and largest
  //    sample, so a little more while the wheel moves): a target far from the wheel is what makes an EPS in angle mode
  //    pull hard against the driver and snap back on release. openpilot keeps it within 6 deg,
  //  - within TOYOTA_SP_LTA_MAX_TRACK_ERROR_FIRM while the driver pushes beyond TOYOTA_LTA_MAX_DRIVER_TORQUE (openpilot: 3 deg),
  //  - no request at all while the driver pushes beyond TOYOTA_SP_LTA_MAX_USER_TORQUE (openpilot drops it at that torque).
  // The bounds are on where the target is, not on the EPS's force toward it: that is bounded by toyota_lta_max_meas_torque.
  // With toyota_sp_angle_torque_feel the firm bound REPLACES comma's "no EPS torque while the driver pushes beyond
  // TOYOTA_LTA_MAX_DRIVER_TORQUE": the EPS may keep its torque under a firm hand, as it always could with torque steering
  // on this car, but only toward a target next to the wheel. Without it comma's rule holds as well.
  static const AngleSteeringLimits TOYOTA_SP_ANGLE_STEERING_LIMITS = {
    .max_angle = 1657,  // EPS only accepts up to 94.9461
    .angle_deg_to_can = 17.452007f,
    .frequency = 50U,
  };

  // TOYOTA_HIGHLANDER_TSS2's vehicle model, the same numbers openpilot limits with (tests/test_toyota_angle_steer.py)
  static const AngleSteeringParams TOYOTA_SP_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.0007436342403362278f,  // calc_slip_factor(VM)
    .steer_ratio = 16.f,
    .wheelbase = 2.8194f,
  };

  const int TOYOTA_SP_LTA_MAX_TRACK_ERROR = 140;      // 8 deg
  const int TOYOTA_SP_LTA_MAX_TRACK_ERROR_FIRM = 70;  // 4 deg
  const int TOYOTA_SP_LTA_MAX_USER_TORQUE = 500;      // the car controller's MAX_USER_TORQUE

  const int TOYOTA_LTA_MAX_DRIVER_TORQUE = 150;

  // longitudinal limits
  const LongitudinalLimits TOYOTA_LONG_LIMITS = {
    .max_accel = 2000,   // 2.0 m/s2
    .min_accel = -3500,  // -3.5 m/s2
  };

  bool tx = true;

  // Check if msg is sent on BUS 0
  // ACCEL: safety check on byte 1-2
  if (msg_matches(msg, 0x343U, 0U)) {
    int desired_accel = to_signed(GET_BYTES_BE(msg, 0, 2), 16);

    bool violation = false;
    if (safety_setup.toyota_secoc) {
      // SecOC cars move accel to 0x183. Only allow inactive accel on 0x343 to match stock behavior
      violation = desired_accel != TOYOTA_LONG_LIMITS.inactive_accel;
    }
    const bool accel_violation = longitudinal_accel_checks(desired_accel, TOYOTA_LONG_LIMITS);
    violation = violation || accel_violation;

    // only ACC messages that cancel are allowed when openpilot is not controlling longitudinal
    if (safety_setup.toyota_stock_longitudinal) {
      bool cancel_req = GET_BIT(msg, 24U);
      if (!cancel_req) {
        violation = true;
      }
      if (desired_accel != TOYOTA_LONG_LIMITS.inactive_accel) {
        violation = true;
      }
    }

    if (violation) {
      tx = false;
    }
  }

  if (msg_matches(msg, 0x183U, 0U)) {
    int desired_accel = to_signed(GET_BYTES_BE(msg, 0, 2), 16);

    tx = !longitudinal_accel_checks(desired_accel, TOYOTA_LONG_LIMITS);
  }

  // AEB: block all actuation. only used when DSU is unplugged
  if (msg_matches(msg, 0x283U, 0U)) {
    // only allow the checksum, which is the last byte
    bool block = GET_BYTES_64_LE(msg, 0, 6) != 0U;
    if (block) {
      tx = false;
    }
  }

  // STEERING_LTA angle steering check
  if (msg_matches(msg, 0x191U, 0U)) {
    // check the STEER_REQUEST, STEER_REQUEST_2, TORQUE_WIND_DOWN, STEER_ANGLE_CMD signals
    bool lta_request = GET_BIT(msg, 0U);
    bool lta_request2 = GET_BIT(msg, 25U);
    uint8_t torque_wind_down = msg->data[5];
    int lta_angle = to_signed(GET_BYTES_BE(msg, 1, 2), 16);

    bool steer_control_enabled = lta_request || lta_request2;
    if (!safety_setup.toyota_lta) {
      // using torque (LKA), block LTA msgs with actuation requests
      if (steer_control_enabled || (lta_angle != 0) || (torque_wind_down != 0U)) {
        tx = false;
      }
    } else {
      // HL-FEAT(angle-steer): read once, for comma's wind-down rule below and for this mode's firm tracking bound
      const bool driver_firm = toyota_torque_over_limit(&safety.torque_driver, TOYOTA_LTA_MAX_DRIVER_TORQUE);

      // check angle rate limits and inactive angle
      if (safety_setup.toyota_sp_angle_steering) {
        // HL-FEAT(angle-steer): vehicle-model limits and inactive angle, then this mode's bounds on a set request
        if (steer_angle_cmd_checks_vm(lta_angle, steer_control_enabled, TOYOTA_SP_ANGLE_STEERING_LIMITS, TOYOTA_SP_ANGLE_STEERING_PARAMS)) {
          tx = false;
        }

        if (steer_control_enabled) {
          // HL-FEAT(wheel-limit): 94.9461 deg unless this drive was started with a higher wheel limit (toyota_init). With no
          // request, and as the last angle after a refused frame, the shared checks above keep to 94.9461 whatever it is
          if (safety_max_limit_check(lta_angle, safety_setup.toyota_sp_angle_max, -safety_setup.toyota_sp_angle_max)) {
            tx = false;
          }

          const int track_error = driver_firm ? TOYOTA_SP_LTA_MAX_TRACK_ERROR_FIRM : TOYOTA_SP_LTA_MAX_TRACK_ERROR;
          if (safety_max_limit_check(lta_angle, safety.angle_meas.max + track_error, safety.angle_meas.min - track_error)) {
            tx = false;
          }

          if (toyota_torque_over_limit(&safety.torque_driver, TOYOTA_SP_LTA_MAX_USER_TORQUE)) {
            tx = false;
          }
        }
      } else {
        if (steer_angle_cmd_checks(lta_angle, steer_control_enabled, TOYOTA_ANGLE_STEERING_LIMITS)) {
          tx = false;
        }
      }

      if (lta_request != lta_request2) {
        tx = false;
      }

      // TORQUE_WIND_DOWN is gated on steer request
      if (!steer_control_enabled && (torque_wind_down != 0U)) {
        tx = false;
      }

      // TORQUE_WIND_DOWN can only be no or full torque
      if ((torque_wind_down != 0U) && (torque_wind_down != 100U)) {
        tx = false;
      }

      // check if we should wind down torque
      // HL-FEAT(angle-steer): not under the torque-like hand rule, where the firm tracking bound above stands in for it
      if (driver_firm && (torque_wind_down != 0U) && !safety_setup.toyota_sp_angle_torque_feel) {
        tx = false;
      }

      // HL-FEAT(angle-limit): comma's 1500 unless this drive was started with a higher angle force limit (toyota_init)
      if (toyota_torque_over_limit(&safety.torque_meas, safety_setup.toyota_lta_max_meas_torque) && (torque_wind_down != 0U)) {
        tx = false;
      }
    }
  }

  // STEERING_LTA_2 angle steering check (SecOC)
  if (safety_setup.toyota_secoc && msg_matches(msg, 0x131U, 0U)) {
    // SecOC cars block any form of LTA actuation for now
    bool lta_request = GET_BIT(msg, 3U);  // STEERING_LTA_2.STEER_REQUEST
    bool lta_request2 = GET_BIT(msg, 0U);  // STEERING_LTA_2.STEER_REQUEST_2
    uint8_t lta_angle_msb = msg->data[2];  // STEERING_LTA_2.STEER_ANGLE_CMD (MSB)
    uint8_t lta_angle_lsb = msg->data[3];  // STEERING_LTA_2.STEER_ANGLE_CMD (LSB)

    bool actuation = lta_request || lta_request2 || (lta_angle_msb != 0U) || (lta_angle_lsb != 0U);
    if (actuation) {
      tx = false;
    }
  }

  // STEER: safety check on bytes 2-3
  if (msg_matches(msg, 0x2E4U, 0U)) {
    int desired_torque = to_signed(GET_BYTES_BE(msg, 1, 2), 16);
    bool steer_req = GET_BIT(msg, 0U);
    // When using LTA (angle control), assert no actuation on LKA message
    if (!safety_setup.toyota_lta) {
      if (steer_torque_cmd_checks(desired_torque, steer_req, TOYOTA_TORQUE_STEERING_LIMITS)) {
        tx = false;
      }
    } else {
      if ((desired_torque != 0) || steer_req) {
        tx = false;
      }
    }
  }

  // GAS PEDAL: safety check (gas interceptor)
  if (msg_matches(msg, 0x200U, 0U)) {
    if (longitudinal_interceptor_checks(msg)) {
      tx = false;
    }
  }

  // HL-FEAT(low-set-speed): 0x399 on bus 0 is the car's own cruise display frame. Allowed only as the car's latest frame
  // with byte3 (the number shown) from 1 up to the car's own and every other byte copied, with controls allowed, the
  // cruise engaged and sends left for that frame. Sends are left only with toyota_dash_speed set (the RX store) and only
  // after a frame of the car's since the last init, and only that setup has 0x399 in its TX list
  if (msg_matches(msg, 0x399U, 0U)) {
    const uint8_t shown = msg->data[TOYOTA_DASH_SPEED_BYTE];
    bool dash_speed_ok = (safety.toyota_dash_sends_left > 0U) && safety.controls_allowed && safety.cruise_engaged_prev &&
                         (shown >= 1U) && (shown <= safety.toyota_dash_frame[TOYOTA_DASH_SPEED_BYTE]);
    for (int i = 0; i < 8; i++) {
      if (i != TOYOTA_DASH_SPEED_BYTE) {
        dash_speed_ok = dash_speed_ok && (msg->data[i] == safety.toyota_dash_frame[i]);
      }
    }
    if (dash_speed_ok) {
      safety.toyota_dash_sends_left -= 1U;
    }
    if (!dash_speed_ok) {
      tx = false;
    }
  }

  // UDS: Only tester present ("\x0F\x02\x3E\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (msg->addr == 0x750U) {
    // this address is sub-addressed. only allow tester present to radar (0xF)
    bool invalid_uds_msg = GET_BYTES_64_LE(msg, 0, 8) != 0x00000000003E020FULL;

    if (safety_setup.toyota_enhanced_bsm) {
      const uint64_t uds_msg = GET_BYTES_64_LE(msg, 0, 8);
      const bool bsm_msg = (uds_msg == 0x0000000001100241ULL) ||  // disable left BSM debug
                           (uds_msg == 0x0000000060100241ULL) ||  // enable left BSM debug
                           (uds_msg == 0x0000000069210241ULL) ||  // poll left BSM status
                           (uds_msg == 0x0000000001100242ULL) ||  // disable right BSM debug
                           (uds_msg == 0x0000000060100242ULL) ||  // enable right BSM debug
                           (uds_msg == 0x0000000069210242ULL);    // poll right BSM status
      // stock longitudinal gets 0x750 only for BSM: nothing sends radar tester present there
      invalid_uds_msg = safety_setup.toyota_stock_longitudinal ? !bsm_msg : (invalid_uds_msg && !bsm_msg);
    }

    if (invalid_uds_msg) {
      tx = false;
    }
  }

  return tx;
}

static safety_config toyota_init(uint16_t param) {
  static const CanMsg TOYOTA_TX_MSGS[] = {
    TOYOTA_COMMON_TX_MSGS
  };

  static const CanMsg TOYOTA_SECOC_TX_MSGS[] = {
    TOYOTA_COMMON_SECOC_TX_MSGS
  };

  static const CanMsg TOYOTA_LONG_TX_MSGS[] = {
    TOYOTA_COMMON_LONG_TX_MSGS
  };

  static const CanMsg TOYOTA_SECOC_LONG_TX_MSGS[] = {
    TOYOTA_COMMON_SECOC_LONG_TX_MSGS
  };

  static const CanMsg TOYOTA_INTERCEPTOR_TX_MSGS[] = {
    TOYOTA_COMMON_LONG_TX_MSGS
    {0x200, 0, 6, .check_relay = false},  // gas interceptor
  };

  static const CanMsg TOYOTA_STOCK_LONG_ENHANCED_BSM_TX_MSGS[] = {
    TOYOTA_COMMON_TX_MSGS
    {0x750, 0, 8, .check_relay = false},  // blind spot monitor diagnostics
  };

  // HL-FEAT(low-set-speed): openpilot longitudinal plus the car's own cruise display frame. The PCM sends 0x399 on bus 0
  // itself, so no relay check (a relay check would read the car's own frames as a malfunction)
  static const CanMsg TOYOTA_LONG_DASH_SPEED_TX_MSGS[] = {
    TOYOTA_COMMON_LONG_TX_MSGS
    {0x399, 0, 8, .check_relay = false},
  };

  // safety param flags
  // first byte is for EPS factor, second is for flags
  const uint32_t TOYOTA_PARAM_OFFSET = 8U;
  const uint32_t TOYOTA_EPS_FACTOR = (1UL << TOYOTA_PARAM_OFFSET) - 1U;
  const uint32_t TOYOTA_PARAM_ALT_BRAKE = 1UL << TOYOTA_PARAM_OFFSET;
  const uint32_t TOYOTA_PARAM_STOCK_LONGITUDINAL = 2UL << TOYOTA_PARAM_OFFSET;
  const uint32_t TOYOTA_PARAM_LTA = 4UL << TOYOTA_PARAM_OFFSET;

  const uint16_t TOYOTA_PARAM_SP_UNSUPPORTED_DSU = 1;
  const uint16_t TOYTOA_PARAM_SP_GAS_INTERCEPTOR = 2;
  const uint16_t TOYOTA_PARAM_SP_ENHANCED_BSM = 4;
  // HL-FEAT(brake-hold): CarParamsSP.safetyParam is Int16 on the Python side, so 0x4000 is the highest usable bit
  const uint16_t TOYOTA_PARAM_SP_BRAKE_HOLD = 0x4000U;
  const uint16_t TOYOTA_PARAM_SP_BRAKE_HOLD_RES = 0x2000U;
  // HL-FEAT(low-set-speed): the comma's number on the dash, 0x399 (0x40 was the r90 "-" press on 0x361, removed in r93)
  const uint16_t TOYOTA_PARAM_SP_DASH_SPEED = 0x40U;
  // HL-FEAT(angle-steer): the Highlander steered by angle, and the torque-like hand rule on top of it (0x08 is left free
  // for upstream's next flag)
  const uint16_t TOYOTA_PARAM_SP_ANGLE_STEERING = 0x20U;
  const uint16_t TOYOTA_PARAM_SP_ANGLE_TORQUE_FEEL = 0x10U;
  // HL-FEAT(torque-cap): bits 7-12 carry the steering torque limit setting as a code. The limit is 1500 + 50 * code for
  // codes 1-46 (1550-3800); code 0 (no setting) and codes 47-63 mean 1500, today's limit. This must decode exactly like
  // torque_cap_from_safety_param in opendbc/sunnypilot/car/toyota/torque_cap.py
  const uint16_t TOYOTA_PARAM_SP_TORQUE_CAP_MASK = 0x1F80U;
  const uint16_t TOYOTA_PARAM_SP_TORQUE_CAP_SHIFT = 7U;
  const uint16_t TOYOTA_PARAM_SP_TORQUE_CAP_CODE_MAX = 46U;
  const int TOYOTA_TORQUE_CAP_BASE = 1500;
  const int TOYOTA_TORQUE_CAP_STEP = 50;
  // HL-FEAT(angle-limit): comma's EPS torque limit for angle-steered cars, and the highest code of the angle force limit
  const int TOYOTA_LTA_MAX_MEAS_TORQUE = 1500;
  const uint16_t TOYOTA_PARAM_SP_ANGLE_LIMIT_MASK = 0x0780U;  // the code: the lower four of the torque limit's six bits
  // HL-FEAT(wheel-limit): the wheel limit's code, 0-7, in three bits that mean nothing on a car steered by angle: the dash
  // speed's (code bit 0) and the upper two of the torque limit's six (code bits 1-2)
  const uint16_t TOYOTA_PARAM_SP_WHEEL_LIMIT_LOW = 0x40U;
  const uint16_t TOYOTA_PARAM_SP_WHEEL_LIMIT_HIGH_SHIFT = 11U;
  const int TOYOTA_WHEEL_LIMIT_BASE = 1657;  // 94.9461 deg
  const int TOYOTA_WHEEL_LIMIT_STEP = 175;   // 10 deg (174.5)

#ifdef ALLOW_DEBUG
  const uint32_t TOYOTA_PARAM_SECOC = 8UL << TOYOTA_PARAM_OFFSET;
  safety_setup.toyota_secoc = GET_FLAG(param, TOYOTA_PARAM_SECOC);
#endif

  safety_setup.toyota_alt_brake = GET_FLAG(param, TOYOTA_PARAM_ALT_BRAKE);
  safety_setup.toyota_stock_longitudinal = GET_FLAG(param, TOYOTA_PARAM_STOCK_LONGITUDINAL);
  safety_setup.toyota_lta = GET_FLAG(param, TOYOTA_PARAM_LTA);
  uint32_t eps_factor = param & TOYOTA_EPS_FACTOR;
  safety_setup.toyota_dbc_eps_torque_factor = (int)eps_factor;

  // reset MADS button tracking so a stale press cannot carry across a safety mode (re)init
  safety.toyota_lkas_hud_look = TOYOTA_LKAS_HUD_UNSYNCED;
  safety.toyota_lda_button_pulse = false;
  safety.mads_button_press = MADS_BUTTON_UNAVAILABLE;

  const bool toyota_unsupported_dsu = GET_FLAG(safety_setup.current_safety_param_sp, TOYOTA_PARAM_SP_UNSUPPORTED_DSU);
  safety_setup.enable_gas_interceptor = GET_FLAG(safety_setup.current_safety_param_sp, TOYTOA_PARAM_SP_GAS_INTERCEPTOR);
  safety_setup.toyota_enhanced_bsm = GET_FLAG(safety_setup.current_safety_param_sp, TOYOTA_PARAM_SP_ENHANCED_BSM);

  // gas interceptor should not be used if openpilot is not controlling longitudinal or is a TSK car
  if (safety_setup.toyota_stock_longitudinal || safety_setup.toyota_secoc) {
    safety_setup.enable_gas_interceptor = false;
  }

  // HL-FEAT(angle-steer): only on top of the LTA bit and only with the layout the mode was built for: not SecOC, not alt
  // brake, not a DSU-less car, not with the gas interceptor (openpilot's latch has the same list). Any other combination
  // runs comma's LTA rules
  safety_setup.toyota_sp_angle_steering = safety_setup.toyota_lta &&
                                          GET_FLAG(safety_setup.current_safety_param_sp, TOYOTA_PARAM_SP_ANGLE_STEERING) &&
                                          !safety_setup.toyota_secoc && !safety_setup.toyota_alt_brake &&
                                          !toyota_unsupported_dsu && !safety_setup.enable_gas_interceptor;
  safety_setup.toyota_sp_angle_torque_feel = safety_setup.toyota_sp_angle_steering &&
                                             GET_FLAG(safety_setup.current_safety_param_sp, TOYOTA_PARAM_SP_ANGLE_TORQUE_FEEL);

  // HL-FEAT(brake-hold): openpilot longitudinal only, not SecOC, not with the gas interceptor. The RES path also needs an
  // RX set that carries the 0x361 check below: the plain torque (LKA) set with 0x226 and the DSU's PCM_CRUISE_2, or the
  // LTA set of the Highlander steered by angle (HL-FEAT(angle-steer)).
  safety_setup.toyota_brake_hold = GET_FLAG(safety_setup.current_safety_param_sp, TOYOTA_PARAM_SP_BRAKE_HOLD) &&
                                   !safety_setup.toyota_stock_longitudinal && !safety_setup.toyota_secoc &&
                                   !safety_setup.enable_gas_interceptor;
  safety_setup.toyota_brake_hold_res = safety_setup.toyota_brake_hold &&
                                       GET_FLAG(safety_setup.current_safety_param_sp, TOYOTA_PARAM_SP_BRAKE_HOLD_RES) &&
                                       (!safety_setup.toyota_lta || safety_setup.toyota_sp_angle_steering) &&
                                       !safety_setup.toyota_alt_brake && !toyota_unsupported_dsu;
  safety.toyota_pcm_hold_prev = false;
  safety.toyota_res_prev = true;
  safety.toyota_res_edge_age = TOYOTA_RES_AGE_MAX;
  safety.toyota_res_edge_pcm_age = TOYOTA_RES_AGE_MAX;
  safety.toyota_hold_exit_pending = 0U;
  safety.toyota_hold_exit_pcm_left = 0U;

  // HL-FEAT(low-set-speed): openpilot longitudinal only, not SecOC, not with the gas interceptor, and only with the plain
  // torque (LKA) RX set with 0x226 and PCM_CRUISE_2, the one that carries the 0x399 check below. No frame is kept across
  // an init: the first send needs a frame received after it
  safety_setup.toyota_dash_speed = GET_FLAG(safety_setup.current_safety_param_sp, TOYOTA_PARAM_SP_DASH_SPEED) &&
                                   !safety_setup.toyota_stock_longitudinal && !safety_setup.toyota_secoc &&
                                   !safety_setup.enable_gas_interceptor && !safety_setup.toyota_lta &&
                                   !safety_setup.toyota_alt_brake && !toyota_unsupported_dsu;
  for (int i = 0; i < 8; i++) {
    safety.toyota_dash_frame[i] = 0U;
  }
  safety.toyota_dash_sends_left = 0U;

  // HL-FEAT(torque-cap): set on every init, so a re-init never keeps a stale limit. It stays fixed until the next init
  uint16_t torque_cap_code = (safety_setup.current_safety_param_sp & TOYOTA_PARAM_SP_TORQUE_CAP_MASK) >> TOYOTA_PARAM_SP_TORQUE_CAP_SHIFT;
  if (torque_cap_code > TOYOTA_PARAM_SP_TORQUE_CAP_CODE_MAX) {
    torque_cap_code = 0U;
  }
  // HL-FEAT(angle-limit): a car steered by angle has no torque limit: there the bits are the angle force limit's (below)
  safety_setup.toyota_steer_max = TOYOTA_TORQUE_CAP_BASE + (safety_setup.toyota_lta ? 0 : (TOYOTA_TORQUE_CAP_STEP * (int)torque_cap_code));

  // HL-FEAT(angle-limit): the EPS torque beyond which an angle-steered car may not ask for force. comma's 1500 on every car;
  // the Highlander steered by the Angle Steering switch may be started with a higher one, 1500 + 50 * code for codes 1-15
  // (1550-2250), and only under comma's hand rule, where a firm push winds the force down whatever the limit is. This must
  // decode exactly like latched_angle_limit in opendbc/sunnypilot/car/toyota/angle_limit.py. Set on every init and fixed until
  // the next one, like the torque limit
  safety_setup.toyota_lta_max_meas_torque = TOYOTA_LTA_MAX_MEAS_TORQUE;
  // HL-FEAT(wheel-limit): and the largest wheel angle a set request may carry: 94.9461 deg, or 95 + 10 * code deg for codes 1-7
  // (105-165) under the same two conditions. This must decode exactly like latched_wheel_limit in
  // opendbc/sunnypilot/car/toyota/wheel_limit.py
  safety_setup.toyota_sp_angle_max = TOYOTA_WHEEL_LIMIT_BASE;
  if (safety_setup.toyota_sp_angle_steering && !safety_setup.toyota_sp_angle_torque_feel) {
    const uint16_t param_sp = safety_setup.current_safety_param_sp;
    const uint16_t force_code = (param_sp & TOYOTA_PARAM_SP_ANGLE_LIMIT_MASK) >> TOYOTA_PARAM_SP_TORQUE_CAP_SHIFT;
    safety_setup.toyota_lta_max_meas_torque += TOYOTA_TORQUE_CAP_STEP * (int)force_code;

    const uint16_t wheel_code_high = (param_sp >> TOYOTA_PARAM_SP_WHEEL_LIMIT_HIGH_SHIFT) & 3U;
    const int wheel_code = (2 * (int)wheel_code_high) + (GET_FLAG(param_sp, TOYOTA_PARAM_SP_WHEEL_LIMIT_LOW) ? 1 : 0);
    safety_setup.toyota_sp_angle_max += TOYOTA_WHEEL_LIMIT_STEP * wheel_code;
  }

  safety_config ret;
  if (safety_setup.toyota_secoc) {
    if (safety_setup.toyota_stock_longitudinal) {
      SET_TX_MSGS(TOYOTA_SECOC_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(TOYOTA_SECOC_LONG_TX_MSGS, ret);
    }
  } else {
    if (safety_setup.toyota_stock_longitudinal) {
      SET_TX_MSGS(TOYOTA_TX_MSGS, ret);
    } else if (safety_setup.toyota_dash_speed) {  // HL-FEAT(low-set-speed)
      SET_TX_MSGS(TOYOTA_LONG_DASH_SPEED_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(TOYOTA_LONG_TX_MSGS, ret);
    }
  }

  if (safety_setup.toyota_secoc) {
    static const RxCheck toyota_secoc_rx_checks[] = {
      TOYOTA_SECOC_RX_CHECKS
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
    };

    SET_RX_CHECKS(toyota_secoc_rx_checks, ret);
  } else if (safety_setup.toyota_lta) {
    // Check the quality flag for angle measurement when using LTA, since it's not set on TSS-P cars
    static const RxCheck toyota_lta_rx_checks[] = {
      TOYOTA_RX_CHECKS(true)
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
    };
    // HL-FEAT(angle-steer): the same set plus 0x361 for the RES hand-back (HL-FEAT(brake-hold)), which under the LTA bit
    // is only ever on for the Highlander steered by angle
    static const RxCheck toyota_lta_brake_hold_res_rx_checks[] = {
      TOYOTA_RX_CHECKS(true)
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
      TOYOTA_BRAKE_HOLD_RES_ADDR_CHECK
    };

    if (safety_setup.toyota_brake_hold_res) {  // HL-FEAT(angle-steer)
      SET_RX_CHECKS(toyota_lta_brake_hold_res_rx_checks, ret);
    } else {
      SET_RX_CHECKS(toyota_lta_rx_checks, ret);
    }
  } else {
    static const RxCheck toyota_lka_rx_checks[] = {
      TOYOTA_RX_CHECKS(false)
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
    };
    // HL-FEAT(brake-hold): the same set plus 0x361 for the RES hand-back
    static const RxCheck toyota_lka_brake_hold_res_rx_checks[] = {
      TOYOTA_RX_CHECKS(false)
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
      TOYOTA_BRAKE_HOLD_RES_ADDR_CHECK
    };
    // HL-FEAT(low-set-speed): the same sets plus 0x399 for the comma's number on the dash
    static const RxCheck toyota_lka_dash_speed_rx_checks[] = {
      TOYOTA_RX_CHECKS(false)
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
      TOYOTA_DASH_SPEED_ADDR_CHECK
    };
    static const RxCheck toyota_lka_brake_hold_res_dash_speed_rx_checks[] = {
      TOYOTA_RX_CHECKS(false)
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
      TOYOTA_BRAKE_HOLD_RES_ADDR_CHECK
      TOYOTA_DASH_SPEED_ADDR_CHECK
    };
    static const RxCheck toyota_lka_alt_brake_rx_checks[] = {
      TOYOTA_ALT_BRAKE_RX_CHECKS(false)
      TOYOTA_PCM_CRUISE_2_ADDR_CHECK
    };
    static const RxCheck toyota_lka_unsupported_dsu_rx_checks[] = {
      TOYOTA_RX_CHECKS(false)
      TOYOTA_DSU_CRUISE_ADDR_CHECK
    };
    static const RxCheck toyota_lka_alt_brake_unsupported_dsu_rx_checks[] = {
      TOYOTA_ALT_BRAKE_RX_CHECKS(false)
      TOYOTA_DSU_CRUISE_ADDR_CHECK
    };

    if (!safety_setup.toyota_alt_brake) {
      if (toyota_unsupported_dsu) {
        SET_RX_CHECKS(toyota_lka_unsupported_dsu_rx_checks, ret);
      } else if (safety_setup.toyota_brake_hold_res && safety_setup.toyota_dash_speed) {  // HL-FEAT(low-set-speed)
        SET_RX_CHECKS(toyota_lka_brake_hold_res_dash_speed_rx_checks, ret);
      } else if (safety_setup.toyota_brake_hold_res) {
        SET_RX_CHECKS(toyota_lka_brake_hold_res_rx_checks, ret);
      } else if (safety_setup.toyota_dash_speed) {  // HL-FEAT(low-set-speed)
        SET_RX_CHECKS(toyota_lka_dash_speed_rx_checks, ret);
      } else {
        SET_RX_CHECKS(toyota_lka_rx_checks, ret);
      }
    } else {
      if (toyota_unsupported_dsu) {
        SET_RX_CHECKS(toyota_lka_alt_brake_unsupported_dsu_rx_checks, ret);
      } else {
        SET_RX_CHECKS(toyota_lka_alt_brake_rx_checks, ret);
      }
    }
  }

  if (safety_setup.toyota_enhanced_bsm && safety_setup.toyota_stock_longitudinal && !safety_setup.toyota_secoc) {
    SET_TX_MSGS(TOYOTA_STOCK_LONG_ENHANCED_BSM_TX_MSGS, ret);
  }

  if (safety_setup.enable_gas_interceptor) {
    SET_TX_MSGS(TOYOTA_INTERCEPTOR_TX_MSGS, ret);

    if (safety_setup.toyota_lta) {
      static const RxCheck toyota_lta_interceptor_rx_checks[] = {
        TOYOTA_RX_CHECKS(true)
        TOYOTA_PCM_CRUISE_2_ADDR_CHECK
        TOYOTA_GAS_INTERCEPTOR_ADDR_CHECK
      };

      SET_RX_CHECKS(toyota_lta_interceptor_rx_checks, ret);
    } else {
      static const RxCheck toyota_lka_interceptor_rx_checks[] = {
        TOYOTA_RX_CHECKS(false)
        TOYOTA_PCM_CRUISE_2_ADDR_CHECK
        TOYOTA_GAS_INTERCEPTOR_ADDR_CHECK
      };
      static const RxCheck toyota_lka_alt_brake_interceptor_rx_checks[] = {
        TOYOTA_ALT_BRAKE_RX_CHECKS(false)
        TOYOTA_PCM_CRUISE_2_ADDR_CHECK
        TOYOTA_GAS_INTERCEPTOR_ADDR_CHECK
      };
      static const RxCheck toyota_lka_unsupported_dsu_interceptor_rx_checks[] = {
        TOYOTA_RX_CHECKS(false)
        TOYOTA_DSU_CRUISE_ADDR_CHECK
        TOYOTA_GAS_INTERCEPTOR_ADDR_CHECK
      };
      static const RxCheck toyota_lka_alt_brake_unsupported_dsu_interceptor_rx_checks[] = {
        TOYOTA_ALT_BRAKE_RX_CHECKS(false)
        TOYOTA_DSU_CRUISE_ADDR_CHECK
        TOYOTA_GAS_INTERCEPTOR_ADDR_CHECK
      };

      if (!safety_setup.toyota_alt_brake) {
        if (toyota_unsupported_dsu) {
          SET_RX_CHECKS(toyota_lka_unsupported_dsu_interceptor_rx_checks, ret);
        } else {
          SET_RX_CHECKS(toyota_lka_interceptor_rx_checks, ret);
        }
      } else {
        if (toyota_unsupported_dsu) {
          SET_RX_CHECKS(toyota_lka_alt_brake_unsupported_dsu_interceptor_rx_checks, ret);
        } else {
          SET_RX_CHECKS(toyota_lka_alt_brake_interceptor_rx_checks, ret);
        }
      }
    }
  }

  return ret;
}

static const safety_hooks toyota_hooks = {
  .init = toyota_init,
  .rx = toyota_rx_hook,
  .tx = toyota_tx_hook,
  .get_checksum = toyota_get_checksum,
  .compute_checksum = toyota_compute_checksum,
  .get_quality_flag_valid = toyota_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_TOYOTA_H
