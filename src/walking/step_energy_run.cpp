#if WALKING_STEP_ENERGY
#include "../experiment_runner.h"
#include <esp_timer.h>

namespace {
constexpr uint32_t kSlotUs = 5000;
constexpr uint32_t kWheelStaleUs = 5 * Config::WHEEL_SPEED_READ_PERIOD_US;
constexpr int32_t kFootHoldUs = 250000;

// Stored in every decision. FootAging alone permits the bounded prediction.
enum Guard : uint16_t {
  NoFoot = 1, Imu = 2, Heading = 4, Wheel = 8, ForeAft = 16, Roller = 32,
  InvalidDecision = 64, SendFailed = 128, FootAging = 256, FootExpired = 512
};
}

void ExperimentRunner::beginStepEnergyWalking() {
  const int sign = logger_->startKickMotorCommandMa() > 0 ? 1 : -1;
  step_energy_policy_.reset(sign);
#if GRID_LINE_TRIAL
  step_grid_guide_=grid_line::Guide{};
  step_grid_={};
  step_grid_received_us_=0;
  step_grid_sequence_=0;
#endif
  const auto& aligned = gait_turn_run_.alignedStart();
  const double left = aligned.valid() ? aligned.left() * step_energy::kRad : NAN;
  const double right = aligned.valid() ? aligned.right() * step_energy::kRad : NAN;
  if (aligned.valid()) step_energy_policy_.setAlignedFeet(left, right);
#if GRID_LINE_TRIAL
  step_grid_shadow_.begin(sign,left,right);
#endif
  const auto& attitude = status_.mekf_attitude;
  step_body_motion_.reset(attitude.valid ? -mekf6::unitQuaternionRollRad(attitude.quaternion) : NAN, left, right);
  step_foot_capture_us_ = -1;
  step_turn_side_ = 0;
  step_saw_outward_ = step_reported_peak_ = false;
  step_foot_sequence_ = 0;
  step_left_rad_ = step_right_rad_ = NAN;
  step_yaw_zero_deg_ = status_.steering.gyro_valid ? status_.steering.yaw_deg : NAN;
  step_energy_previous_slot_ = UINT32_MAX;
  step_energy_epoch_us_ = esp_timer_get_time();
  if (!logger_->beginStepEnergyAudit(static_cast<uint32_t>(step_energy_epoch_us_), sign, left, right)) {
    requestEmergencyStop("step_energy_log_unavailable");
    return;
  }
  energy_control_autonomous_phase_ = EnergyControlAutonomousPhase::ENERGY_CONTROL;
}

void ExperimentRunner::updateStepEnergyWalking(const RollerTelemetry& feedback) {
  const uint64_t now = esp_timer_get_time();
  const uint32_t time_us = static_cast<uint32_t>(now - step_energy_epoch_us_);
  const uint32_t slot = time_us / kSlotUs;
  if (slot == step_energy_previous_slot_ || time_us >= status_.trial_duration_ms * 1000U ||
      status_.trial_elapsed_ms >= status_.trial_duration_ms) return;
  step_energy_previous_slot_ = slot;

  // Take measured angles together from the very same camera exposure. Capture
  // time is preserved when the control core sees the same frame repeatedly.
  const auto& f = walking_return_frame_;
  if (f.run_id == status_.run_id && f.timestamp_valid && f.frame_valid && f.zero_ready &&
      f.left_detected && f.right_detected && f.left_range_ok && f.right_range_ok &&
      std::isfinite(f.left_deg) && std::isfinite(f.right_deg) &&
      f.image_us >= step_energy_epoch_us_ && f.image_us <= f.received_us && f.received_us <= now) {
    const int32_t capture = static_cast<int32_t>(f.image_us - step_energy_epoch_us_);
    if (capture > step_foot_capture_us_) {
      step_foot_capture_us_ = capture;
      step_foot_sequence_ = f.sequence;
      step_left_rad_ = f.left_deg * step_energy::kRad;
      step_right_rad_ = f.right_deg * step_energy::kRad;
    }
  }

  const uint32_t boot_us = static_cast<uint32_t>(now);
  const auto& att = status_.mekf_attitude;
  uint16_t guard = 0;
  const float pitch_forward = att.valid ? -mekf6::unitQuaternionRollRad(att.quaternion) : NAN;
  if (!std::isfinite(pitch_forward) || !att.sample_us || boot_us - att.sample_us > 10000 ||
      !status_.body_rate_sample_time_us || boot_us - status_.body_rate_sample_time_us > 10000 ||
      !imu_->acquisitionHealthy()) guard |= Imu;
  if (!status_.steering.gyro_valid || !std::isfinite(status_.steering.yaw_deg)) guard |= Heading;
  else if (!std::isfinite(step_yaw_zero_deg_)) step_yaw_zero_deg_ = status_.steering.yaw_deg;
  if (!feedback.speed_valid || !feedback.speed_sample_time_us ||
      boot_us - feedback.speed_sample_time_us > kWheelStaleUs) guard |= Wheel;
  if (!feedback.io_task_ready || !feedback.roller_ok || feedback.error_raw) guard |= Roller;
  if (!walkingForeAftAllowsOutput()) guard |= ForeAft;
  if (step_foot_capture_us_ < 0) guard |= NoFoot;
  else {
    const int32_t age = static_cast<int32_t>(time_us) - step_foot_capture_us_;
    if (age > static_cast<int32_t>(periodic_foot::maximum_age_us)) guard |= FootAging;
    if (age > kFootHoldUs) guard |= FootExpired;
  }

  // The IMU heading is left-positive. The PC policy, absolute MEKF lean and
  // roller command use right-positive tilt/heading and the raw driver sign.
  const step_energy::Sensors sensors{slot, step_foot_capture_us_,
      raw_mekf_pitch_abs_deg_ * step_energy::kRad, status_.physical_roll_rate_dps * step_energy::kRad,
      (step_yaw_zero_deg_ - status_.steering.yaw_deg) * step_energy::kRad,
      feedback.speed_rpm, step_left_rad_, step_right_rad_};
  if (!(guard & (Imu | Heading))) {
    // A capture uses the latest attitude already published by its exposure.
    // Its IMU/rate acquisition is within the 10 ms freshness guard above.
    step_body_motion_.attitude(time_us, sensors.angle_rad, sensors.rate_rad_s,
                               -sensors.yaw_right_rad, pitch_forward);
  }
  if (step_foot_capture_us_>=0) step_body_motion_.feet(step_foot_capture_us_,step_left_rad_,step_right_rad_);
#if GRID_LINE_TRIAL
  const auto& grid=step_grid_;
  const bool new_grid=grid.run_id==status_.run_id && grid.sequence!=step_grid_sequence_;
  if (new_grid) {
    step_grid_sequence_=grid.sequence;
    if (grid.frame_us>=step_energy_epoch_us_ && grid.frame_us<=now && now-grid.frame_us<=grid_line::kFreshUs) {
      const int32_t stamp=static_cast<int32_t>(grid.frame_us-step_energy_epoch_us_);
      step_grid_guide_.observe(stamp,grid.view,step_body_motion_.yawRightAt(stamp));
    } else step_grid_guide_.invalidate();
  }
  step_energy_policy_.setGridReference(step_grid_guide_.reference(time_us),step_grid_guide_.fresh(time_us));
#endif
  step_energy_log::Io io{};
  step_energy::Decision decision{};
  decision.body=step_body_motion_.motion(time_us);
  io.decision_us = time_us;
  io.left_sequence = io.right_sequence = step_foot_sequence_;
  io.applied_sequence = feedback.applied_command_sequence;
  io.applied_boot_us = feedback.applied_command_time_us;
  io.applied_ma = feedback.applied_current_mA;
  // An inhibited motor must not consume the launch allowance or train leg losses.
  if (!(guard & ~FootAging)) {
    decision = step_energy_policy_.step(sensors,decision.body,time_us);
    io.evaluated = true;
    if (!decision.valid) guard |= InvalidDecision;
  }

  io.submitted_ma = (guard & ~FootAging) ? 0 : static_cast<int16_t>(std::lround(decision.output_ma));
  io.submit_called = true;
  io.submit_ok = roller_->setStepEnergyCurrentMa(io.submitted_ma, &io.request_sequence);
  if (!io.submit_ok) guard |= SendFailed;
  io.guard_mask = guard;
#if GRID_LINE_TRIAL
  // The live request and guard outcome are final. Skip the comparison on a
  // failed submission, so it cannot delay the emergency stop.
  if (io.submit_ok) {
    const auto started=esp_timer_get_time();
    if (new_grid)
      step_grid_shadow_.observe(io.shadow,grid,step_grid_received_us_,step_energy_epoch_us_,now,step_body_motion_);
    step_grid_shadow_.evaluate(io.shadow,sensors,decision.body,time_us,io.evaluated);
    const auto cost=esp_timer_get_time()-started;
    io.shadow.cost_us=cost>65535 ? 65535 : uint16_t(cost);
  }
#endif
  logger_->recordStepEnergy(sensors, decision, io);
  if (!io.submit_ok) {
    requestEmergencyStop("step_energy_current_queue_failed");
    return;
  }
  const int16_t previous = status_.motor_cmd_mA;
  status_.motor_cmd_mA = io.submitted_ma;
  status_.pulse_active = io.submitted_ma != 0;
  energy_control_autonomous_pulse_authorized_ = status_.pulse_active;
  status_.pulse_direction = (io.submitted_ma > 0) - (io.submitted_ma < 0);
  if (previous != 0 && !status_.pulse_active) last_pulse_end_ms_ = millis();
  if (status_.pulse_active && ((previous > 0) != (io.submitted_ma > 0) || previous == 0))
    ++status_.pulse_id;
  if (decision.valid)
    observeStepEnergyTurn(sensors.angle_rad>=0. ? 1 : -1, sensors.angle_rad, sensors.rate_rad_s, time_us / 1000U);
}

// The cycle display compares real right/left peaks. Count the first measured
// reversal after an outward excursion, once per observed half-cycle. This
// observer writes no setpoint and never feeds back into the energy policy.
void ExperimentRunner::observeStepEnergyTurn(int8_t side, double angle, double rate, uint32_t time_ms) {
  if (side != step_turn_side_) {
    step_turn_side_ = side;
    step_saw_outward_ = step_reported_peak_ = false;
  }
  if (!side || step_reported_peak_) return;
  if (side * angle >= 1.5 * step_energy::kRad && side * rate > 0.0) step_saw_outward_ = true;
  if (step_saw_outward_ && side * angle > 0.0 && side * rate < 0.0) {
    gait_turn_run_.peak(side, time_ms, status_.steering.yaw_deg);
    step_reported_peak_ = true;
  }
}
#endif
