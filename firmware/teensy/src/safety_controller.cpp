#include "safety_controller.h"

#include <cmath>

#include "firmware_config.h"  // Bench limits, encoder calibration, and watchdog timing.

// The & means this object shares the existing PID controllers. The list
// after the colon sets the starting value of each member when it is created.
SafetyController::SafetyController(PidControllers& controllers)
    : controllers_(controllers),
      state_(SafetyState::kDisarmed),
      emergency_stop_asserted_(false),
      command_received_(false),
      last_command_ms_(0),
      safe_throttle_command_(0.0),
      safe_steering_command_(0.0) {}

// At startup, turn off PID control, clear the emergency stop (E-stop) flag,
// and request neutral throttle and centered steering. Start in DISARMED.
void SafetyController::begin() {
  controllers_.disable();
  state_ = SafetyState::kDisarmed;
  emergency_stop_asserted_ = false;
  command_received_ = false;
  forceNeutral();
}

// now_ms is the current time in milliseconds. Return false if the E-stop is
// on or a fault is still stored. Return true after switching to ARMED, where
// the truck waits at neutral for a valid drive command.
bool SafetyController::arm(uint32_t now_ms) {
  if (emergency_stop_asserted_ || state_ == SafetyState::kEmergencyStop ||
      state_ == SafetyState::kWatchdogFault ||
      state_ == SafetyState::kCommandFault ||
      state_ == SafetyState::kSensorFault) {
    return false;
  }

  controllers_.disable();
  command_received_ = false;
  last_command_ms_ = now_ms;
  state_ = SafetyState::kArmed;
  forceNeutral();
  return true;
}

// Turn off PID control and request neutral outputs. If a fault is already
// stored, keep it so the operator has to clear it before arming again.
void SafetyController::disarm() {
  controllers_.disable();
  command_received_ = false;
  if (emergency_stop_asserted_) state_ = SafetyState::kEmergencyStop;
  else if (state_ == SafetyState::kActive || state_ == SafetyState::kArmed)
    state_ = SafetyState::kDisarmed;
  forceNeutral();
}

// Passing true stores an emergency-stop fault and sets both commands to zero.
// Passing false releases the E-stop flag. clearFaults() clears the stored fault.
void SafetyController::setEmergencyStop(bool asserted) {
  emergency_stop_asserted_ = asserted;
  if (asserted) {
    enterFault(SafetyState::kEmergencyStop);
  }
}

// Return false if the E-stop is still on. Otherwise, reset to DISARMED with
// neutral commands and return true. The operator must arm again to drive.
bool SafetyController::clearFaults() {
  if (emergency_stop_asserted_) {
    return false;
  }
  controllers_.disable();
  command_received_ = false;
  state_ = SafetyState::kDisarmed;
  forceNeutral();
  return true;
}

// Check the requested speed (m/s) and steering angle (degrees). Return false
// if the state blocks commands or either target is invalid. If accepted,
// save both targets and the receipt time (now_ms), then return true.
bool SafetyController::acceptCommand(double speed_target_mps,
                                     double steering_target_degrees,
                                     uint32_t now_ms) {
  if (state_ != SafetyState::kArmed && state_ != SafetyState::kActive) {
    return false;
  }
  // Reject NaN and infinity, reverse speed, and targets outside the bench limits.
  if (!std::isfinite(speed_target_mps) ||
      !std::isfinite(steering_target_degrees) ||
      speed_target_mps < 0.0 || speed_target_mps > firmware_config::kBenchSpeedLimitMps ||
      std::fabs(steering_target_degrees) >
          firmware_config::kBenchSteeringLimitDegrees) {
    enterFault(SafetyState::kCommandFault);
    return false;
  }

  controllers_.setSpeedTarget(speed_target_mps);
  controllers_.setSteeringTarget(steering_target_degrees);
  last_command_ms_ = now_ms;
  command_received_ = true;
  // The first valid command after arming enables PID control and allows driving.
  if (state_ == SafetyState::kArmed) {
    controllers_.enable();
    state_ = SafetyState::kActive;
  }
  return true;
}

// Each time through the loop, use the measured speed (m/s) and current time
// (ms) to check for faults before calculating throttle and steering.
// TruckHardware reads the stored commands and sends pulses to the actuators.
void SafetyController::update(double measured_speed_mps,
                              uint32_t now_ms) {
  if (emergency_stop_asserted_) {
    enterFault(SafetyState::kEmergencyStop);
    return;
  }
  if (state_ != SafetyState::kArmed && state_ != SafetyState::kActive) {
    forceNeutral();
    return;
  }
  if (firmware_config::kEncoderMetresPerCount > 0.0 && !sensorsValid(measured_speed_mps)) {
    enterFault(SafetyState::kSensorFault);
    return;
  }
  // The watchdog measures time since the last valid command. If commands
  // stop arriving for too long, enter a fault and request neutral outputs.
  if (command_received_ &&
      now_ms - last_command_ms_ > firmware_config::kCommandWatchdogMs) {
    enterFault(SafetyState::kWatchdogFault);
    return;
  }
  if (state_ != SafetyState::kActive) {
    forceNeutral();
    return;
  }

  if (controllers_.speedTarget() == 0.0) {
    // A target of zero sets throttle directly to neutral and turns off PID control.
    controllers_.disable();
    safe_throttle_command_ = 0.0;
  } else if (firmware_config::kEncoderMetresPerCount > 0.0) {
    // With encoder calibration, PID adjusts throttle using the difference
    // between the target speed and the measured speed.
    controllers_.enable();
    controllers_.update(measured_speed_mps, 0.0);
    safe_throttle_command_ = clamp(controllers_.throttleCommand(),
        firmware_config::kSafeThrottleMin, firmware_config::kSafeThrottleMax);
  } else {
    // During bench testing without encoder calibration, use the requested
    // speed as a fraction of the speed limit to set a fraction of max throttle.
    controllers_.disable();
    safe_throttle_command_ = firmware_config::kSafeThrottleMax *
        controllers_.speedTarget() / firmware_config::kBenchSpeedLimitMps;
  }
  // Scale the target angle into the allowed steering command range. The RC
  // servo uses its own internal controller to move toward the requested position.
  safe_steering_command_ = clamp(controllers_.steeringTarget() /
      firmware_config::kBenchSteeringLimitDegrees * firmware_config::kSafeSteeringMax,
      firmware_config::kSafeSteeringMin, firmware_config::kSafeSteeringMax);
}
// Returns the current safety state.
SafetyState SafetyController::state() const { return state_; }

// Use the switch to match each state to the text reported over serial.
const char* SafetyController::stateName() const {
  switch (state_) {
    case SafetyState::kDisarmed: return "DISARMED";
    case SafetyState::kArmed: return "ARMED";
    case SafetyState::kActive: return "ACTIVE";
    case SafetyState::kEmergencyStop: return "ESTOP";
    case SafetyState::kWatchdogFault: return "WATCHDOG_FAULT";
    case SafetyState::kCommandFault: return "COMMAND_FAULT";
    case SafetyState::kSensorFault: return "SENSOR_FAULT";
  }
  return "UNKNOWN";
}

// Returns true if the truck is allowed to drive based on the current safety state.
bool SafetyController::mayDrive() const {
  return state_ == SafetyState::kActive;
}

// Return the bounded throttle command for TruckHardware to convert to an ESC pulse.
double SafetyController::throttleCommand() const {
  return safe_throttle_command_;
}

// Return the bounded steering command for TruckHardware to convert to a servo pulse.
double SafetyController::steeringCommand() const {
  return safe_steering_command_;
}

// Remember the fault state until it is cleared. Turn off PID control, mark
// the previous command as inactive, and request neutral outputs.
void SafetyController::enterFault(SafetyState fault) {
  controllers_.disable();
  command_received_ = false;
  state_ = fault;
  forceNeutral();
}

// Zero the stored commands. TruckHardware maps these to ESC neutral and servo center.
void SafetyController::forceNeutral() {
  safe_throttle_command_ = 0.0;
  safe_steering_command_ = 0.0;
}

// Return true when speed is a finite number and its absolute value is within
// the configured limit. fabs() checks the same limit in either direction.
bool SafetyController::sensorsValid(double speed_mps) const {
  return std::isfinite(speed_mps) &&
         std::fabs(speed_mps) <= firmware_config::kMaximumPlausibleSpeedMps;
}

// Clamps the given value between the specified minimum and maximum.
double SafetyController::clamp(double value, double minimum, double maximum) {
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}
