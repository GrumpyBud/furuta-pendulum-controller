#include <Arduino.h>
#include <SPI.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "as5048a_protocol.hpp"
#include "config.hpp"
#include "control_math.hpp"
#include "uart_protocol.hpp"

namespace {

enum class Mode : uint8_t {
  kDisarmed,
  kTest,
  kSwingCentering,
  kSwingSettling,
  kSwingUp,
  kPivotSweep,
  kBalance,
  kTuning,
  kFault,
};

enum class FaultReferencePolicy : uint8_t {
  kPreserve,
  kInvalidate,
};

class ODriveUart {
 public:
  explicit ODriveUart(HardwareSerial& serial) : serial_(serial) {}

  void begin() { serial_.begin(config::kODriveUartBaud); }

  bool send(const char* command) {
    char framed[112]{};
    const int body_length = std::snprintf(framed, sizeof(framed), "%s ", command);
    if (body_length <= 0 || static_cast<size_t>(body_length) >= sizeof(framed)) {
      return false;
    }
    const uint8_t sum =
        odrive_ascii::checksum(framed, static_cast<size_t>(body_length));
    const size_t remaining =
        sizeof(framed) - static_cast<size_t>(body_length);
    const int total_length = std::snprintf(
        framed + body_length, remaining,
        "*%u\n", static_cast<unsigned>(sum));
    if (total_length <= 0 ||
        static_cast<size_t>(total_length) >= remaining) return false;
    return serial_.write(reinterpret_cast<const uint8_t*>(framed),
                         static_cast<size_t>(body_length + total_length)) ==
           static_cast<size_t>(body_length + total_length);
  }

  bool request(const char* command, char* response, const size_t response_size,
               const uint32_t timeout_us = config::kUartResponseTimeoutUs,
               const bool require_feedback_shape = false) {
    drainInput();
    if (!send(command)) return false;
    size_t length = 0;
    bool discarding_line = false;
    const uint32_t started_us = micros();
    while (micros() - started_us < timeout_us) {
      while (serial_.available() > 0) {
        const char incoming = static_cast<char>(serial_.read());
        if (incoming == '\r') continue;
        if (incoming == '\n') {
          if (discarding_line) {
            discarding_line = false;
            length = 0U;
            continue;
          }
          if (length == 0U) continue;
          response[length] = '\0';
          if (odrive_ascii::validateAndStripChecksum(response) &&
              (!require_feedback_shape ||
               std::strchr(response, ' ') != nullptr)) {
            return true;
          }
          // A reply that completed just after the preceding timeout can leave
          // a partial line—or a valid reply of the wrong type—in the RX FIFO.
          // Ignore it and keep looking for this request's reply.
          length = 0U;
          continue;
        }
        if (discarding_line) continue;
        if (length + 1U >= response_size) {
          // Resynchronize at the next newline instead of turning one noisy or
          // stale line into consecutive transaction failures.
          discarding_line = true;
          length = 0U;
          continue;
        }
        response[length++] = incoming;
      }
    }
    return false;
  }

  bool feedback(float& position_turns, float& velocity_turns_s,
                const uint32_t timeout_us = config::kUartResponseTimeoutUs) {
    char command[12]{};
    const int written =
        std::snprintf(command, sizeof(command), "f %u", config::kODriveAxis);
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(command)) {
      return false;
    }
    char response[64]{};
    return request(command, response, sizeof(response), timeout_us, true) &&
           odrive_ascii::parseFeedback(response, position_turns,
                                       velocity_turns_s);
  }

  bool readUnsigned(const char* property, uint32_t& value,
                    const uint32_t timeout_us =
                        config::kUartResponseTimeoutUs) {
    char command[80]{};
    const int written =
        std::snprintf(command, sizeof(command), "r %s", property);
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(command)) {
      return false;
    }
    char response[48]{};
    if (!request(command, response, sizeof(response), timeout_us)) return false;
    char* end = nullptr;
    const unsigned long parsed = std::strtoul(response, &end, 0);
    while (end != nullptr && *end == ' ') ++end;
    if (end == response || end == nullptr || *end != '\0') return false;
    value = static_cast<uint32_t>(parsed);
    return true;
  }

  bool readFloat(const char* property, float& value,
                 const uint32_t timeout_us =
                     config::kUartResponseTimeoutUs) {
    char command[80]{};
    const int written = std::snprintf(command, sizeof(command), "r %s",
                                      property);
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(command)) {
      return false;
    }
    char response[48]{};
    if (!request(command, response, sizeof(response), timeout_us)) return false;
    char* end = nullptr;
    value = std::strtof(response, &end);
    while (end != nullptr && *end == ' ') ++end;
    return end != response && end != nullptr && *end == '\0' &&
           std::isfinite(value);
  }

  bool setTorque(const float torque_nm) {
    char command[40]{};
    const int written =
        std::snprintf(command, sizeof(command), "c %u %.6f",
                      config::kODriveAxis, static_cast<double>(torque_nm));
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(command)) {
      return false;
    }
    return send(command);
  }

  bool setPosition(const float position_turns,
                   const float velocity_limit_turns_s,
                   const float torque_limit_nm) {
    char command[64]{};
    const int written = std::snprintf(
        command, sizeof(command), "q %u %.7f %.6f %.6f",
        config::kODriveAxis, static_cast<double>(position_turns),
        static_cast<double>(velocity_limit_turns_s),
        static_cast<double>(torque_limit_nm));
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(command)) {
      return false;
    }
    return send(command);
  }

  bool feedWatchdog() {
    char command[12]{};
    const int written =
        std::snprintf(command, sizeof(command), "u %u", config::kODriveAxis);
    return written > 0 && static_cast<size_t>(written) < sizeof(command) &&
           send(command);
  }

  bool writeProperty(const char* property, const char* value) {
    char command[112]{};
    const int written = std::snprintf(command, sizeof(command), "w %s %s",
                                      property, value);
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(command)) {
      return false;
    }
    return send(command);
  }

  bool writeFloatProperty(const char* property, const float value) {
    char text[24]{};
    const int written = std::snprintf(text, sizeof(text), "%.7g",
                                      static_cast<double>(value));
    return written > 0 && static_cast<size_t>(written) < sizeof(text) &&
           writeProperty(property, text);
  }

  bool clearErrors() { return send("sc"); }

  void drainInput() {
    while (serial_.available() > 0) static_cast<void>(serial_.read());
  }

 private:
  HardwareSerial& serial_;
};

class PendulumEncoder {
 public:
  void begin() {
    pinMode(config::kPendulumChipSelectPin, OUTPUT);
    digitalWrite(config::kPendulumChipSelectPin, HIGH);
    SPI.begin();
    delay(20);
    clearError();
  }

  bool readAngle(uint16_t& count) {
    return readRegister(as5048a::kRegisterAngle, count);
  }

  bool readDiagnostics(as5048a::Diagnostics& diagnostics) {
    uint16_t raw = 0;
    if (!readRegister(as5048a::kRegisterDiagnostics, raw)) return false;
    diagnostics = as5048a::decodeDiagnostics(raw);
    return true;
  }

  uint32_t parityErrors() const { return parity_errors_; }
  uint32_t protocolErrors() const { return protocol_errors_; }

 private:
  uint16_t transfer(const uint16_t value) {
    const SPISettings settings(config::kEncoderSpiHz, MSBFIRST, SPI_MODE1);
    SPI.beginTransaction(settings);
    digitalWrite(config::kPendulumChipSelectPin, LOW);
    delayNanoseconds(400);
    const uint16_t response = SPI.transfer16(value);
    delayNanoseconds(100);
    digitalWrite(config::kPendulumChipSelectPin, HIGH);
    SPI.endTransaction();
    delayNanoseconds(400);
    return response;
  }

  void clearError() {
    transfer(as5048a::makeReadCommand(as5048a::kRegisterClearError));
    transfer(as5048a::kNopCommand);
  }

  bool readRegister(const uint16_t address, uint16_t& value) {
    transfer(as5048a::makeReadCommand(address));
    const as5048a::Response response =
        as5048a::parseResponse(transfer(as5048a::kNopCommand));
    if (!response.parity_ok) {
      ++parity_errors_;
      return false;
    }
    if (response.error_flag) {
      ++protocol_errors_;
      clearError();
      return false;
    }
    value = response.data;
    return true;
  }

  uint32_t parity_errors_ = 0;
  uint32_t protocol_errors_ = 0;
};

ODriveUart odrive(Serial1);
PendulumEncoder encoder;
Mode mode = Mode::kDisarmed;
furuta::State state{};
furuta::Gains gains = config::kDefaultBalanceGains;
furuta::SwingSettings swing_settings = config::kDefaultSwingSettings;
as5048a::Diagnostics encoder_diagnostics{};
uint16_t pendulum_count = 0;
uint16_t pendulum_down_count = 0;
float arm_position_turns = 0.0F;
float arm_velocity_turns_s = 0.0F;
float arm_zero_turns = 0.0F;
float last_pendulum_angle = -furuta::kPi;
float pendulum_velocity = 0.0F;
float settling_pendulum_velocity = 0.0F;
uint32_t last_valid_encoder_sample_us = 0U;
bool pendulum_rate_initialized = false;
uint32_t consecutive_pendulum_step_outliers = 0U;
bool raw_pendulum_overspeed = false;
float settling_arm_velocity = 0.0F;
float commanded_torque_nm = 0.0F;
uint32_t last_feedback_us = 0;
uint32_t next_control_us = 0;
uint32_t last_inactive_feedback_ms = 0;
uint32_t last_health_poll_ms = 0;
uint32_t last_diagnostics_ms = 0;
uint32_t last_telemetry_ms = 0;
uint32_t tuning_started_ms = 0;
uint32_t run_started_ms = 0;
uint32_t swing_phase_started_ms = 0;
uint32_t swing_settle_ready_ms = 0;
uint32_t last_position_watchdog_feed_ms = 0;
uint32_t last_position_feedback_poll_ms = 0;
uint32_t browser_deadman_ms = 0;
uint32_t last_state_sample_us = 0;
uint32_t consecutive_encoder_errors = 0;
uint32_t consecutive_feedback_errors = 0;
uint32_t consecutive_health_query_errors = 0;
uint32_t consecutive_deadline_misses = 0;
uint32_t last_tick_duration_us = 0;
uint32_t maximum_tick_duration_us = 0;
uint32_t odrive_active_errors = 0;
bool zero_valid = false;
bool odrive_online = false;
bool encoder_healthy = false;
bool browser_deadman_held = false;
bool guarded_swing_trial = false;
bool pivot_sweep_requested = false;
bool centering_only_requested = false;
char fault_reason[112]{};
char odrive_arm_failure[112]{};
char command_buffer[128]{};
size_t command_length = 0;

bool commandODriveCenter(uint32_t now_ms);
bool switchODriveToTorqueControl();

bool isActive() {
  return mode == Mode::kSwingCentering || mode == Mode::kSwingSettling ||
         mode == Mode::kSwingUp || mode == Mode::kPivotSweep ||
         mode == Mode::kBalance ||
         mode == Mode::kTuning;
}

bool odriveManagesPosition() {
  return mode == Mode::kSwingCentering || mode == Mode::kSwingSettling;
}

bool browserDeadmanFresh(const uint32_t now_ms) {
  return furuta::keepaliveFresh(browser_deadman_held, now_ms,
                                browser_deadman_ms,
                                config::kBrowserDeadmanTimeoutMs);
}

const char* modeName() {
  switch (mode) {
    case Mode::kDisarmed: return "DISARMED";
    case Mode::kTest: return "TEST";
    case Mode::kSwingCentering: return "CENTERING";
    case Mode::kSwingSettling: return "SETTLING";
    case Mode::kSwingUp: return "SWING_UP";
    case Mode::kPivotSweep: return "PIVOT_SWEEP";
    case Mode::kBalance: return "BALANCE";
    case Mode::kTuning: return "TUNING";
    case Mode::kFault: return "FAULT";
  }
  return "UNKNOWN";
}

void event(const char* level, const char* code, const char* message) {
  Serial.print(F("@E,"));
  Serial.print(level);
  Serial.print(',');
  Serial.print(code);
  Serial.print(',');
  Serial.println(message);
}

void requestIdle() {
  static_cast<void>(odrive.setTorque(0.0F));
  static_cast<void>(
      odrive.writeProperty("axis0.requested_state", "1"));  // IDLE
  // If UART is healthy, do not leave a previously armed watchdog running while
  // deliberately idle. If UART is broken these writes cannot arrive, so the
  // already-running ODrive watchdog still provides the intended fallback.
  static_cast<void>(
      odrive.writeProperty("axis0.config.enable_watchdog", "0"));
  commanded_torque_nm = 0.0F;
}

void enterFault(
    const char* reason,
    const FaultReferencePolicy reference_policy =
        FaultReferencePolicy::kPreserve) {
  if (mode == Mode::kFault) return;
  requestIdle();
  mode = Mode::kFault;
  guarded_swing_trial = false;
  pivot_sweep_requested = false;
  centering_only_requested = false;
  const bool invalidated_zero =
      zero_valid &&
      reference_policy == FaultReferencePolicy::kInvalidate;
  if (invalidated_zero) zero_valid = false;
  std::snprintf(fault_reason, sizeof(fault_reason), "%s", reason);
  event("ERROR", "FAULT", fault_reason);
  if (invalidated_zero) {
    event("WARN", "ZERO_INVALIDATED",
          "sensor or drive-reference integrity was lost; save zero again");
  }
}

bool readODriveFeedback(
    const uint32_t timeout_us = config::kUartResponseTimeoutUs) {
  if (!odrive.feedback(arm_position_turns, arm_velocity_turns_s, timeout_us)) {
    return false;
  }
  odrive_online = true;
  last_feedback_us = micros();
  return true;
}

bool sampleEncoder(const float dt_s, const uint32_t sample_us) {
  uint16_t new_count = 0;
  if (!encoder.readAngle(new_count)) {
    consecutive_pendulum_step_outliers = 0U;
    raw_pendulum_overspeed = false;
    ++consecutive_encoder_errors;
    return false;
  }
  const int32_t delta_count = static_cast<int32_t>(new_count) -
                              static_cast<int32_t>(pendulum_down_count);
  const float count_to_rad = config::kPendulumDirection * furuta::kTwoPi /
                             as5048a::kCountsPerRevolution;
  const float pendulum_angle =
      furuta::wrapAngle(delta_count * count_to_rad - furuta::kPi);

  float encoder_dt_s = dt_s;
  if (last_valid_encoder_sample_us != 0U) {
    encoder_dt_s = furuta::clamp(
        (sample_us - last_valid_encoder_sample_us) * 1.0e-6F,
        0.001F, 0.100F);
  }
  if (pendulum_rate_initialized &&
      !furuta::angularStepPlausible(
          last_pendulum_angle, pendulum_angle, encoder_dt_s,
          furuta::pendulumRawVelocityEnvelope(
              pendulum_angle,
              config::kPendulumRawVelocityUprightLimitRadS,
              config::kPendulumRawVelocityHangingLimitRadS))) {
    // Do not advance the accepted angle or timestamp. The next valid sample
    // will calculate velocity across the complete elapsed interval instead of
    // treating recovery from this outlier as a second enormous velocity spike.
    // These are plausibility rejections, not validated velocity measurements:
    // at balance they were producing false "pendulum overspeed" stops from
    // consecutive bad frames. Sustained SPI loss still uses the independent
    // read-error gate, while accepted samples still use the filtered physical
    // speed limit in stateIsHealthy.
    consecutive_encoder_errors = 0U;
    ++consecutive_pendulum_step_outliers;
    raw_pendulum_overspeed =
        consecutive_pendulum_step_outliers >=
        config::kMaximumConsecutivePendulumStepOutliers;
    return false;
  }

  const float raw_velocity =
      pendulum_rate_initialized
          ? furuta::wrapAngle(pendulum_angle - last_pendulum_angle) /
                encoder_dt_s
          : 0.0F;
  consecutive_encoder_errors = 0;
  consecutive_pendulum_step_outliers = 0U;
  raw_pendulum_overspeed = false;
  pendulum_count = new_count;
  pendulum_velocity = furuta::lowPass(
      pendulum_velocity, raw_velocity, config::kVelocityFilterHz,
      encoder_dt_s);
  settling_pendulum_velocity = furuta::lowPass(
      settling_pendulum_velocity, raw_velocity,
      config::kSwingSettleVelocityFilterHz, encoder_dt_s);
  last_pendulum_angle = pendulum_angle;
  last_valid_encoder_sample_us = sample_us;
  pendulum_rate_initialized = true;
  const float arm_scale =
      config::kMotorTurnsToArmRadians * config::kMotorDirection;
  const float arm_velocity = arm_velocity_turns_s * arm_scale;
  settling_arm_velocity = furuta::lowPass(
      settling_arm_velocity, arm_velocity,
      config::kSwingSettleArmVelocityFilterHz, dt_s);
  state = {(arm_position_turns - arm_zero_turns) * arm_scale, pendulum_angle,
           arm_velocity, pendulum_velocity};
  return true;
}

const char* encoderStatus() {
  if (!encoder_diagnostics.offset_compensation_finished) return "OCF_NOT_READY";
  if (encoder_diagnostics.cordic_overflow) return "CORDIC_OVERFLOW";
  if (encoder_diagnostics.magnetic_field_too_weak) return "MAGNET_WEAK";
  if (encoder_diagnostics.magnetic_field_too_strong) return "MAGNET_STRONG";
  return encoder_healthy ? "OK" : "READ_ERROR";
}

bool stateIsHealthy(const uint32_t now_us) {
  const uint32_t feedback_timeout_us =
      odriveManagesPosition() ? config::kPositionFeedbackTimeoutUs
                              : config::kFeedbackTimeoutUs;
  if (!browserDeadmanFresh(millis())) {
    enterFault("browser Space dead-man released or page lost focus");
  } else if (!encoder_healthy ||
             consecutive_encoder_errors >=
                 config::kMaximumConsecutiveEncoderErrors) {
    enterFault("AS5048A encoder unhealthy",
               FaultReferencePolicy::kInvalidate);
  } else if (!odrive_online ||
             now_us - last_feedback_us > feedback_timeout_us) {
    enterFault("ODrive UART feedback timeout",
               FaultReferencePolicy::kInvalidate);
  } else if (odrive_active_errors != 0U) {
    enterFault("ODrive reports an active error",
               FaultReferencePolicy::kInvalidate);
  } else if (!std::isfinite(state.arm_angle_rad) ||
             !std::isfinite(state.pendulum_angle_rad) ||
             !std::isfinite(state.arm_velocity_rad_s) ||
             !std::isfinite(state.pendulum_velocity_rad_s)) {
    enterFault("non-finite sensor value",
               FaultReferencePolicy::kInvalidate);
  } else if (furuta::projectedAbsoluteTravel(
                 state.arm_angle_rad, state.arm_velocity_rad_s,
                 config::kArmTravelPredictionSeconds) >
             config::kArmAngleLimitRad) {
    enterFault("arm travel stopping margin");
  } else if (std::fabs(state.arm_velocity_rad_s) >
             config::kArmVelocityLimitRadS) {
    enterFault("arm overspeed");
  } else if (furuta::pendulumVelocityGateEnabled(
                 mode == Mode::kSwingUp || mode == Mode::kPivotSweep) &&
             std::fabs(state.pendulum_velocity_rad_s) >
             config::kPendulumVelocityLimitRadS) {
    enterFault("pendulum overspeed");
  }
  return mode != Mode::kFault;
}

void refreshDiagnostics(const uint32_t now_ms) {
  // The AS5048A diagnostic register is useful while stationary, but it is not
  // part of the real-time angle path.  At high pendulum speed its extra
  // command/response pair can transiently report OCF-not-ready (and disturb
  // the next pipelined read) despite valid angle samples.  Keep the last
  // verified magnetic health during active motion; sustained angle transfer
  // loss, implausible motion, and all mechanical limits are still handled in
  // sampleEncoder/stateIsHealthy on every control tick.
  if (isActive()) return;
  if (now_ms - last_diagnostics_ms < config::kEncoderDiagnosticsPeriodMs) {
    return;
  }
  last_diagnostics_ms = now_ms;
  if (encoder.readDiagnostics(encoder_diagnostics)) {
    encoder_healthy = encoder_diagnostics.healthy();
  } else {
    // A diagnostic register transfer shares the same SPI bus as the angle
    // sample. Do not turn one transient diagnostic-frame failure into an
    // immediate motion fault when the current angle sample is valid. The
    // consecutive angle-read gate below still stops on sustained SPI loss;
    // a successfully decoded magnetic diagnostic fault still stops at once.
    ++consecutive_encoder_errors;
  }
}

void pollODriveHealth(const uint32_t now_ms) {
  last_health_poll_ms = now_ms;
  uint32_t errors = 0;
  if (!odrive.readUnsigned("axis0.active_errors", errors)) {
    if (isActive()) {
      ++consecutive_health_query_errors;
      if (consecutive_health_query_errors >=
          config::kMaximumConsecutiveHealthQueryErrors) {
        // Successful cyclic feedback between these property-query attempts
        // proves that the position reference still exists. Stop motion, but
        // preserve zero; a real feedback loss has its own immediate fault.
        enterFault("ODrive health query failed after rapid retries");
      } else {
        // Pull the next health poll forward without blocking normal feedback
        // on the intervening 5 ms control tick.
        last_health_poll_ms =
            now_ms - config::kODriveHealthPollMs +
            config::kODriveHealthRetryMs;
      }
    } else {
      odrive_online = false;
      consecutive_health_query_errors = 0U;
    }
    return;
  }
  consecutive_health_query_errors = 0U;
  odrive_active_errors = errors;
  odrive_online = true;
}

void runControlTick() {
  const uint32_t now_ms = millis();
  refreshDiagnostics(now_ms);

  // A health-property request replaces one feedback request periodically. The
  // previous arm sample remains safely inside the feedback age limit.
  const uint32_t health_interval_ms =
      isActive() ? config::kODriveHealthPollMs
                 : config::kODriveInactiveHealthPollMs;
  const bool health_poll_due =
      now_ms - last_health_poll_ms >= health_interval_ms;
  const bool position_managed = odriveManagesPosition();
  const bool feedback_poll_due =
      !position_managed ||
      now_ms - last_position_feedback_poll_ms >=
          config::kPositionFeedbackPeriodMs;
  bool feedback_missed = false;
  if (health_poll_due) {
    pollODriveHealth(now_ms);
  } else if (isActive()) {
    // Active operation owns the UART feedback schedule. If its lower-rate
    // position poll is not due, do nothing this tick; never fall through to the
    // shorter disarmed/background transaction.
    if (feedback_poll_due) {
      const uint32_t feedback_response_timeout_us =
          position_managed ? config::kPositionFeedbackResponseTimeoutUs
                           : config::kUartResponseTimeoutUs;
      if (!readODriveFeedback(feedback_response_timeout_us)) {
        feedback_missed = true;
        ++consecutive_feedback_errors;
        const uint32_t maximum_errors =
            position_managed
                ? config::kPositionMaximumConsecutiveFeedbackErrors
                : config::kMaximumConsecutiveFeedbackErrors;
        const uint32_t freshness_limit_us =
            position_managed ? config::kPositionFeedbackTimeoutUs
                             : config::kFeedbackTimeoutUs;
        if (consecutive_feedback_errors >= maximum_errors ||
            micros() - last_feedback_us > freshness_limit_us) {
          odrive_online = false;
          char message[112]{};
          std::snprintf(
              message, sizeof(message),
              "ODrive UART feedback failed after %lu tries (age %lu ms)",
              static_cast<unsigned long>(consecutive_feedback_errors),
              static_cast<unsigned long>((micros() - last_feedback_us) / 1000U));
          enterFault(message, FaultReferencePolicy::kInvalidate);
        }
      } else {
        // Advance the lower-rate position feedback schedule only on success. A
        // failed request remains due, so the very next control iteration retries
        // instead of spending another tick waiting for the nominal period.
        if (position_managed) last_position_feedback_poll_ms = now_ms;
        consecutive_feedback_errors = 0U;
      }
    }
  } else if (odrive_ascii::inactiveFeedbackDue(
                 isActive(), now_ms, last_inactive_feedback_ms, 20U)) {
    last_inactive_feedback_ms = now_ms;
    if (!readODriveFeedback()) odrive_online = false;
  }

  const uint32_t sample_us = micros();
  float dt_s = config::kControlPeriodUs * 1.0e-6F;
  if (last_state_sample_us != 0U) {
    dt_s = furuta::clamp((sample_us - last_state_sample_us) * 1.0e-6F,
                         0.001F, 0.025F);
  }
  last_state_sample_us = sample_us;
  if (!sampleEncoder(dt_s, sample_us)) {
    if (isActive() && consecutive_encoder_errors >=
                          config::kMaximumConsecutiveEncoderErrors) {
      enterFault("AS5048A repeated read errors",
                 FaultReferencePolicy::kInvalidate);
    }
    return;
  }

  // Do not calculate or refresh a motor command from a stale arm sample. The
  // existing command remains under the 50 ms ODrive watchdog while a later
  // scheduled transaction retries feedback.
  if (feedback_missed || !isActive()) return;
  // Position preparation uses its deliberately slower feedback freshness
  // limit here. Teensy torque-controlled modes retain the strict 15 ms limit.
  if (!stateIsHealthy(micros())) return;

  float requested_torque = 0.0F;
  if (mode == Mode::kTuning) {
    if (now_ms - tuning_started_ms > config::kTuningMaximumRunMs) {
      enterFault("tuning time limit reached");
      return;
    }
    if (std::fabs(state.pendulum_angle_rad) > config::kTuningAbortAngleRad) {
      enterFault("pendulum left tuning catch region");
      return;
    }
    requested_torque = furuta::clamp(
        furuta::balanceTorque(state, gains), -config::kTuningTorqueLimitNm,
        config::kTuningTorqueLimitNm);
  } else if (mode == Mode::kSwingCentering) {
    if (now_ms - swing_phase_started_ms > config::kSwingCenterTimeoutMs) {
      enterFault("automatic arm centering time limit reached");
      return;
    }
    if (!health_poll_due && !commandODriveCenter(now_ms)) {
      enterFault("ODrive position-hold watchdog feed failed",
                 FaultReferencePolicy::kInvalidate);
      return;
    }
    commanded_torque_nm = 0.0F;
    if (std::fabs(state.arm_angle_rad) <
            config::kSwingCenterAngleToleranceRad &&
        std::fabs(state.arm_velocity_rad_s) <
            config::kSwingCenterRateToleranceRadS) {
      mode = Mode::kSwingSettling;
      swing_phase_started_ms = now_ms;
      swing_settle_ready_ms = 0U;
      event("INFO", "SWING_PHASE", "arm centered; waiting for pendulum to settle");
    }
    return;
  } else if (mode == Mode::kSwingSettling) {
    if (now_ms - swing_phase_started_ms > config::kSwingSettleTimeoutMs) {
      enterFault("pendulum settling time limit reached");
      return;
    }
    if (!health_poll_due && !commandODriveCenter(now_ms)) {
      enterFault("ODrive position-hold watchdog feed failed",
                 FaultReferencePolicy::kInvalidate);
      return;
    }
    commanded_torque_nm = 0.0F;
    const bool settled = furuta::swingPreparationSettled(
        {state.arm_angle_rad, state.pendulum_angle_rad,
         settling_arm_velocity, settling_pendulum_velocity},
        config::kSwingCenterAngleToleranceRad,
        config::kSwingCenterRateToleranceRadS,
        config::kSwingSettleDownToleranceRad,
        config::kSwingSettlePendulumRateRadS);
    if (!settled) {
      swing_settle_ready_ms = 0U;
    } else if (swing_settle_ready_ms == 0U) {
      swing_settle_ready_ms = now_ms;
    } else if (now_ms - swing_settle_ready_ms >=
               config::kSwingSettleHoldMs) {
      if (centering_only_requested) {
        requestIdle();
        mode = Mode::kDisarmed;
        guarded_swing_trial = false;
        centering_only_requested = false;
        event("INFO", "CENTERED",
              "arm and pendulum settled at the saved reference; motor idle");
        return;
      }
      if (pivot_sweep_requested) {
        if (!switchODriveToTorqueControl()) {
          enterFault(odrive_arm_failure[0] == '\0'
                         ? "ODrive refused resonant-sweep torque handoff"
                         : odrive_arm_failure,
                     FaultReferencePolicy::kInvalidate);
          return;
        }
        mode = Mode::kPivotSweep;
        run_started_ms = now_ms;
        event("WARN", "SWING_PHASE",
              "pendulum settled; resonant torque sweep started");
        return;
      }
      if (!switchODriveToTorqueControl()) {
        enterFault(odrive_arm_failure[0] == '\0'
                       ? "ODrive refused torque-mode handoff"
                       : odrive_arm_failure,
                   FaultReferencePolicy::kInvalidate);
        return;
      }
      mode = Mode::kSwingUp;
      run_started_ms = now_ms;
      event("WARN", "SWING_PHASE", "pendulum settled; energy swing started");
    }
    return;
  } else if (mode == Mode::kPivotSweep) {
    if (guarded_swing_trial &&
        now_ms - run_started_ms > config::kSwingTuningMaximumRunMs) {
      enterFault("pivot-sweep tuning time limit reached");
      return;
    }
    if (std::fabs(state.pendulum_angle_rad) < config::kCatchAngleRad &&
        std::fabs(state.pendulum_velocity_rad_s) <
            config::kCatchPendulumVelocityRadS &&
        std::fabs(state.arm_velocity_rad_s) <
            config::kCatchArmVelocityRadS) {
      mode = Mode::kBalance;
      event("INFO", "MODE", "balance catch from pivot sweep");
    }
    if (mode == Mode::kPivotSweep) {
      const float approach_scale = furuta::uprightApproachScale(
          state.pendulum_angle_rad, config::kCatchAngleRad,
          config::kPivotSweepApproachFullDriveAngleRad);
      const float elapsed_s = (now_ms - run_started_ms) * 1.0e-3F;
      const float startup_scale = furuta::clamp(
          elapsed_s / config::kPivotSweepRampS, 0.0F, 1.0F);
      requested_torque = approach_scale * startup_scale *
          furuta::resonantPivotTarget(
              elapsed_s, config::kPivotSweepTorqueAmplitudeNm,
              config::kPivotSweepPeriodS);
      requested_torque -=
          (config::kPivotSweepArmDampingNmPerRadS +
           (1.0F - approach_scale) *
               config::kPivotSweepApproachDampingNmPerRadS) *
              state.arm_velocity_rad_s +
          config::kPivotSweepArmCenteringNmPerRad * state.arm_angle_rad;
      requested_torque += furuta::armSpeedBrakeTorque(
          state.arm_velocity_rad_s, config::kSwingArmSpeedGuardStartRadS,
          config::kSwingArmSpeedBrakeGainNmPerRadS);
      requested_torque = furuta::clamp(
          requested_torque, -config::kSwingTuningTorqueLimitNm,
          config::kSwingTuningTorqueLimitNm);
    }
  } else {
    // A swing attempt remains bounded, but a verified upright catch may stay
    // in balance as long as the focused web control continues its keepalive.
    // Releasing the toggle, losing focus, USB loss, every mechanical limit,
    // and all sensor/drive faults still immediately idle the motor.
    if (guarded_swing_trial && mode != Mode::kBalance &&
        now_ms - run_started_ms > config::kSwingTuningMaximumRunMs) {
      enterFault("swing-up tuning time limit reached");
      return;
    }
    if (mode == Mode::kSwingUp &&
        std::fabs(state.pendulum_angle_rad) < config::kCatchAngleRad &&
        std::fabs(state.pendulum_velocity_rad_s) <
            config::kCatchPendulumVelocityRadS &&
        std::fabs(state.arm_velocity_rad_s) <
            config::kCatchArmVelocityRadS) {
      mode = Mode::kBalance;
      event("INFO", "MODE", "balance catch");
    } else if (mode == Mode::kBalance &&
               std::fabs(state.pendulum_angle_rad) > config::kDropAngleRad) {
      mode = Mode::kSwingUp;
      event("WARN", "MODE", "returned to swing-up");
    }

    if (mode == Mode::kBalance) {
      requested_torque = furuta::balanceTorque(state, gains);
    } else {
      const uint32_t startup_elapsed_ms = now_ms - run_started_ms;
      if (startup_elapsed_ms < config::kSwingStartupKickPhaseMs) {
        requested_torque = swing_settings.startup_kick_nm;
      } else {
        requested_torque = furuta::travelAwareSwingUpTorque(
            state, config::kPendulumMassKg, config::kPendulumComLengthM,
            config::kPendulumInertiaKgM2, swing_settings.energy_gain,
            swing_settings.arm_damping, swing_settings.arm_centering,
            config::kSwingTravelGuardStartRad,
            config::kSwingTravelGuardFullRad,
            config::kSwingArmSpeedGuardStartRadS,
            config::kSwingArmSpeedGuardFullRadS,
            config::kSwingArmSpeedBrakeGainNmPerRadS,
            config::kSwingApproachReserveJPerRadS,
            config::kSwingMaximumApproachReserveJ);
      }
      // The initial nudge also respects the same restoring terms, so it cannot
      // ignore an unexpected arm offset during the torque-mode handoff.
      if (startup_elapsed_ms < config::kSwingStartupKickPhaseMs) {
        requested_torque -=
            swing_settings.arm_damping * state.arm_velocity_rad_s +
            swing_settings.arm_centering * state.arm_angle_rad;
      }
      const float active_swing_limit_nm = std::fmin(
          swing_settings.torque_limit_nm, config::kSwingTorqueLimitNm);
      requested_torque = furuta::clamp(
          requested_torque, -active_swing_limit_nm,
          active_swing_limit_nm);
    }
    if (guarded_swing_trial) {
      requested_torque = furuta::clamp(
          requested_torque, -config::kSwingTuningTorqueLimitNm,
          config::kSwingTuningTorqueLimitNm);
    }
    // Swing-up has a separately reviewed phase-current envelope. As soon as
    // the pendulum is caught and mode changes to BALANCE, the original lower
    // commissioning clamp applies again.
    const float final_torque_limit_nm =
        mode == Mode::kSwingUp ? config::kSwingTorqueLimitNm
                               : config::kTorqueLimitNm;
    requested_torque = furuta::clamp(
        requested_torque, -final_torque_limit_nm, final_torque_limit_nm);
  }

  const float torque_slew_nm_per_s =
      mode == Mode::kSwingUp ? config::kSwingTorqueSlewNmPerSecond
                             : config::kTorqueSlewNmPerSecond;
  commanded_torque_nm = furuta::slewLimit(
      commanded_torque_nm, requested_torque,
      torque_slew_nm_per_s * dt_s);
  // State and gains use the configured positive arm coordinate. Convert the
  // logical torque back into the ODrive encoder/motor coordinate here.
  if (!odrive.setTorque(commanded_torque_nm * config::kMotorDirection)) {
    enterFault("ODrive UART torque write failed",
               FaultReferencePolicy::kInvalidate);
  }
}

bool gainsAreAllowed(const furuta::Gains& candidate) {
  return furuta::gainsWithinAbsoluteLimits(candidate,
                                           config::kGainAbsoluteLimits) &&
         furuta::gainsWithinScaledProfile(
             candidate, config::kModelBalanceGains,
             config::kMinimumRuntimeGainScale,
             config::kMaximumRuntimeGainScale);
}

bool parseStrictFloat(const char* text, float& value) {
  if (text == nullptr || *text == '\0') return false;
  char* end = nullptr;
  value = std::strtof(text, &end);
  return end != text && end != nullptr && *end == '\0' &&
         std::isfinite(value);
}

bool nearlyEqual(const float actual, const float expected,
                 const float tolerance = 0.001F) {
  return std::isfinite(actual) && std::fabs(actual - expected) <= tolerance;
}

bool commandODriveCenter(const uint32_t now_ms) {
  if (now_ms - last_position_watchdog_feed_ms <
      config::kSwingCenterWatchdogFeedPeriodMs) {
    return true;
  }
  // The target was written and read back during arming. ODrive retains and
  // filters it internally; use the short update command instead of repeatedly
  // streaming the much longer q command into the time-critical UART link.
  if (!odrive.feedWatchdog()) return false;
  last_position_watchdog_feed_ms = now_ms;
  return true;
}

bool switchODriveToTorqueControl() {
  odrive_arm_failure[0] = '\0';
  const auto fail = [](const char* reason) {
    std::snprintf(odrive_arm_failure, sizeof(odrive_arm_failure), "%s",
                  reason);
    requestIdle();
    return false;
  };

  // PASSTHROUGH is valid for position and torque modes, so change it first.
  // The official ASCII `c` command then changes control mode to torque and
  // feeds the already-running ODrive watchdog with an explicit zero request.
  if (!odrive.writeProperty("axis0.controller.config.input_mode", "1")) {
    return fail("ODrive rejected torque passthrough during swing handoff");
  }
  if (!odrive.setTorque(0.0F)) {
    return fail("ODrive rejected zero torque during swing handoff");
  }

  // CENTERING deliberately overwrites vel_limit with 0.5 turn/s. ODrive's
  // torque-mode velocity limiter uses vel_limit * vel_gain as its zero-speed
  // torque allowance, so carrying 0.5 and 0.167 into swing-up silently limits
  // the motor to about 0.0835 N m even when Teensy requests 0.45 N m. Restore
  // and verify a separate torque-mode envelope before allowing any motion.
  if (!odrive.writeFloatProperty(
          "axis0.controller.config.vel_limit",
          config::kSwingTorqueModeVelocityLimitTurnsS) ||
      !odrive.writeFloatProperty("axis0.controller.config.vel_gain",
                                 config::kSwingTorqueModeVelocityGain) ||
      !odrive.writeProperty(
          "axis0.controller.config.enable_torque_mode_vel_limit", "1") ||
      !odrive.setTorque(0.0F)) {
    return fail("ODrive rejected swing torque velocity envelope");
  }

  uint32_t control_mode = 0;
  uint32_t input_mode = 0;
  uint32_t torque_velocity_limit_enabled = 0;
  float velocity_limit = 0.0F;
  float velocity_gain = 0.0F;
  if (!odrive.readUnsigned("axis0.controller.config.control_mode",
                           control_mode,
                           config::kUartConfigurationResponseTimeoutUs) ||
      !odrive.setTorque(0.0F)) {
    return fail("ODrive did not verify torque mode during swing handoff");
  }
  if (!odrive.readUnsigned("axis0.controller.config.input_mode", input_mode,
                           config::kUartConfigurationResponseTimeoutUs) ||
      !odrive.setTorque(0.0F)) {
    return fail("ODrive did not verify passthrough during swing handoff");
  }
  if (!odrive.readFloat("axis0.controller.config.vel_limit", velocity_limit,
                        config::kUartConfigurationResponseTimeoutUs) ||
      !odrive.setTorque(0.0F) ||
      !odrive.readFloat("axis0.controller.config.vel_gain", velocity_gain,
                        config::kUartConfigurationResponseTimeoutUs) ||
      !odrive.setTorque(0.0F) ||
      !odrive.readUnsigned(
          "axis0.controller.config.enable_torque_mode_vel_limit",
          torque_velocity_limit_enabled,
          config::kUartConfigurationResponseTimeoutUs) ||
      !odrive.setTorque(0.0F)) {
    return fail("ODrive did not verify swing torque velocity envelope");
  }
  if (control_mode != 1U || input_mode != 1U ||
      torque_velocity_limit_enabled != 1U ||
      !nearlyEqual(velocity_limit,
                   config::kSwingTorqueModeVelocityLimitTurnsS) ||
      !nearlyEqual(velocity_gain, config::kSwingTorqueModeVelocityGain)) {
    return fail("ODrive swing torque envelope readback mismatch");
  }
  event("INFO", "ODRIVE_TORQUE_ENVELOPE",
        "verified 1.5 turn/s limit and 0.500 N m/(turn/s) slope");
  commanded_torque_nm = 0.0F;
  last_health_poll_ms = millis();
  consecutive_feedback_errors = 0U;
  consecutive_health_query_errors = 0U;
  return true;
}

bool armODriveTorque() {
  odrive_arm_failure[0] = '\0';
  const auto fail = [](const char* reason) {
    std::snprintf(odrive_arm_failure, sizeof(odrive_arm_failure), "%s",
                  reason);
    requestIdle();
    return false;
  };

  odrive.drainInput();
  // Disable a watchdog left over from an earlier interrupted trial before
  // clearing errors. Enabling it before these UART verification transactions
  // can make the 50 ms timer expire during the arming procedure itself.
  if (!odrive.writeProperty("axis0.config.enable_watchdog", "0")) {
    return fail("ODrive UART failed while disabling the stale watchdog");
  }
  if (!odrive.clearErrors()) {
    return fail("ODrive UART failed while clearing errors before arming");
  }
  if (!odrive.writeProperty("axis0.config.watchdog_timeout",
                            config::kODriveWatchdogSeconds)) {
    return fail("ODrive rejected the watchdog timeout");
  }
  if (!odrive.writeProperty("axis0.controller.config.input_mode", "1")) {
    return fail("ODrive rejected torque passthrough input mode");
  }
  if (!odrive.writeProperty("axis0.controller.config.control_mode", "1")) {
    return fail("ODrive rejected torque control mode");
  }
  if (!odrive.setTorque(0.0F)) {
    return fail("ODrive UART failed while writing zero torque");
  }
  if (!odrive.writeProperty("axis0.requested_state", "8")) {
    return fail("ODrive UART failed while requesting closed-loop state");
  }

  delay(30);
  uint32_t watchdog_enabled = 0;
  uint32_t control_mode = 0;
  uint32_t input_mode = 0;
  uint32_t current_state = 0;
  uint32_t active_errors = 0;
  if (!odrive.readUnsigned("axis0.controller.config.control_mode",
                           control_mode,
                           config::kUartConfigurationResponseTimeoutUs)) {
    return fail("ODrive did not answer the control-mode verification query");
  }
  if (!odrive.readUnsigned("axis0.controller.config.input_mode", input_mode,
                           config::kUartConfigurationResponseTimeoutUs)) {
    return fail("ODrive did not answer the input-mode verification query");
  }
  if (!odrive.readUnsigned("axis0.current_state", current_state,
                           config::kUartConfigurationResponseTimeoutUs)) {
    return fail("ODrive did not answer the axis-state verification query");
  }
  if (!odrive.readUnsigned("axis0.active_errors", active_errors,
                           config::kUartConfigurationResponseTimeoutUs)) {
    return fail("ODrive did not answer the active-error verification query");
  }

  odrive_active_errors = active_errors;
  commanded_torque_nm = 0.0F;
  if (active_errors != 0U || current_state != 8U) {
    std::snprintf(odrive_arm_failure, sizeof(odrive_arm_failure),
                  "ODrive closed-loop refusal: state %lu, errors 0x%08lX",
                  static_cast<unsigned long>(current_state),
                  static_cast<unsigned long>(active_errors));
    requestIdle();
    return false;
  }
  if (control_mode != 1U || input_mode != 1U) {
    std::snprintf(odrive_arm_failure, sizeof(odrive_arm_failure),
                  "ODrive mode mismatch: control %lu, input %lu",
                  static_cast<unsigned long>(control_mode),
                  static_cast<unsigned long>(input_mode));
    requestIdle();
    return false;
  }

  // Start the short hardware watchdog only after closed-loop state and the
  // zero-torque modes are proven. Feed it immediately before further reads.
  if (!odrive.writeProperty("axis0.config.enable_watchdog", "1") ||
      !odrive.setTorque(0.0F)) {
    return fail("ODrive UART failed while starting the verified watchdog");
  }
  if (!odrive.readUnsigned("axis0.config.enable_watchdog",
                           watchdog_enabled,
                           config::kUartConfigurationResponseTimeoutUs)) {
    return fail("ODrive did not answer the watchdog verification query");
  }
  if (watchdog_enabled != 1U) {
    return fail("ODrive watchdog did not enable after closed-loop entry");
  }
  if (!readODriveFeedback()) {
    return fail("ODrive feedback failed immediately after closed-loop entry");
  }
  if (!odrive.setTorque(0.0F)) {
    return fail("ODrive zero-torque watchdog feed failed after arming");
  }
  last_health_poll_ms = millis();
  consecutive_feedback_errors = 0U;
  consecutive_health_query_errors = 0U;
  return true;
}

bool armODrivePosition() {
  odrive_arm_failure[0] = '\0';
  const auto fail = [](const char* reason) {
    std::snprintf(odrive_arm_failure, sizeof(odrive_arm_failure), "%s",
                  reason);
    requestIdle();
    return false;
  };

  odrive.drainInput();
  if (!odrive.writeProperty("axis0.config.enable_watchdog", "0")) {
    return fail("ODrive UART failed while disabling the stale watchdog");
  }
  if (!odrive.clearErrors()) {
    return fail("ODrive UART failed while clearing errors before centering");
  }
  // The swing command ceiling is meaningful only if the ODrive's own motor
  // current clamp permits it. Apply this for the current powered session (do
  // not save to ODrive flash), then verify both configured and effective
  // limits before any swing motion is allowed.
  if (!odrive.writeFloatProperty("axis0.config.motor.current_soft_max",
                                 config::kODriveConfiguredCurrentSoftMaxAmp)) {
    return fail("ODrive rejected the 15 A swing current soft limit");
  }
  if (!odrive.writeProperty("axis0.config.watchdog_timeout",
                            config::kODriveWatchdogSeconds)) {
    return fail("ODrive rejected the watchdog timeout");
  }
  if (!odrive.writeFloatProperty(
          "axis0.controller.config.input_filter_bandwidth",
          config::kSwingCenterInputFilterBandwidth) ||
      !odrive.writeFloatProperty("axis0.controller.config.vel_limit",
                                 config::kSwingCenterVelocityLimitTurnsS) ||
      !odrive.writeProperty("axis0.controller.config.enable_vel_limit", "1") ||
      !odrive.writeFloatProperty("axis0.controller.config.pos_gain",
                                 config::kSwingCenterPositionGain) ||
      !odrive.writeFloatProperty("axis0.controller.config.vel_gain",
                                 config::kSwingCenterVelocityGain) ||
      !odrive.writeFloatProperty(
          "axis0.controller.config.vel_integrator_gain",
          config::kSwingCenterVelocityIntegratorGain)) {
    return fail("ODrive rejected filtered-position gains or limits");
  }
  if (!odrive.writeProperty("axis0.controller.config.input_mode", "3") ||
      !odrive.writeProperty("axis0.controller.config.control_mode", "3")) {
    return fail("ODrive rejected filtered position control mode");
  }

  // Seed the filtered setpoint at the measured position before closed-loop
  // entry. Only after the mode and gains are verified do we command saved zero.
  if (!odrive.setPosition(arm_position_turns,
                          config::kSwingCenterVelocityLimitTurnsS,
                          config::kSwingCenterTorqueLimitNm) ||
      !odrive.writeProperty("axis0.requested_state", "8")) {
    return fail("ODrive refused filtered-position closed-loop entry");
  }
  delay(30);

  uint32_t control_mode = 0;
  uint32_t input_mode = 0;
  uint32_t velocity_limit_enabled = 0;
  uint32_t current_state = 0;
  uint32_t active_errors = 0;
  float filter_bandwidth = 0.0F;
  float velocity_limit = 0.0F;
  float position_gain = 0.0F;
  float velocity_gain = 0.0F;
  float velocity_integrator_gain = 0.0F;
  float current_soft_limit = 0.0F;
  float current_hard_limit = 0.0F;
  float effective_current_limit = 0.0F;
  const uint32_t timeout = config::kUartConfigurationResponseTimeoutUs;
  if (!odrive.readUnsigned("axis0.controller.config.control_mode",
                           control_mode, timeout) ||
      !odrive.readUnsigned("axis0.controller.config.input_mode", input_mode,
                           timeout) ||
      !odrive.readUnsigned("axis0.controller.config.enable_vel_limit",
                           velocity_limit_enabled, timeout) ||
      !odrive.readUnsigned("axis0.current_state", current_state, timeout) ||
      !odrive.readUnsigned("axis0.active_errors", active_errors, timeout) ||
      !odrive.readFloat("axis0.controller.config.input_filter_bandwidth",
                        filter_bandwidth, timeout) ||
      !odrive.readFloat("axis0.controller.config.vel_limit", velocity_limit,
                        timeout) ||
      !odrive.readFloat("axis0.controller.config.pos_gain", position_gain,
                        timeout) ||
      !odrive.readFloat("axis0.controller.config.vel_gain", velocity_gain,
                        timeout) ||
      !odrive.readFloat("axis0.controller.config.vel_integrator_gain",
                        velocity_integrator_gain, timeout) ||
      !odrive.readFloat("axis0.config.motor.current_soft_max",
                        current_soft_limit, timeout) ||
      !odrive.readFloat("axis0.config.motor.current_hard_max",
                        current_hard_limit, timeout) ||
      !odrive.readFloat("axis0.motor.effective_current_lim",
                        effective_current_limit, timeout)) {
    return fail("ODrive did not verify filtered-position configuration");
  }
  odrive_active_errors = active_errors;
  const float required_swing_current =
      config::kSwingSettingLimits.torque_limit_nm /
      config::kMotorTorqueConstantNmPerAmp;
  const bool position_configuration_matches =
      active_errors == 0U && current_state == 8U && control_mode == 3U &&
      input_mode == 3U && velocity_limit_enabled == 1U &&
      nearlyEqual(filter_bandwidth,
                  config::kSwingCenterInputFilterBandwidth) &&
      nearlyEqual(velocity_limit,
                  config::kSwingCenterVelocityLimitTurnsS) &&
      nearlyEqual(position_gain, config::kSwingCenterPositionGain) &&
      nearlyEqual(velocity_gain, config::kSwingCenterVelocityGain) &&
      nearlyEqual(velocity_integrator_gain,
                  config::kSwingCenterVelocityIntegratorGain);
  if (!position_configuration_matches) {
    return fail("ODrive filtered-position readback mismatch");
  }
  if (current_soft_limit + 0.05F <
          config::kODriveConfiguredCurrentSoftMaxAmp ||
      current_hard_limit <= current_soft_limit ||
      effective_current_limit + 0.05F < required_swing_current) {
    std::snprintf(
        odrive_arm_failure, sizeof(odrive_arm_failure),
        "ODrive current ceiling low: soft %.1f, hard %.1f, effective %.1f A",
        static_cast<double>(current_soft_limit),
        static_cast<double>(current_hard_limit),
        static_cast<double>(effective_current_limit));
    requestIdle();
    return false;
  }

  char current_message[96]{};
  std::snprintf(current_message, sizeof(current_message),
                "swing current verified: soft %.1f A, effective %.1f A",
                static_cast<double>(current_soft_limit),
                static_cast<double>(effective_current_limit));
  event("INFO", "ODRIVE_CURRENT", current_message);

  if (!odrive.writeProperty("axis0.config.enable_watchdog", "1") ||
      !odrive.setPosition(arm_zero_turns,
                          config::kSwingCenterVelocityLimitTurnsS,
                          config::kSwingCenterTorqueLimitNm)) {
    return fail("ODrive failed to start the centered-position watchdog");
  }
  uint32_t watchdog_enabled = 0;
  float commanded_position = 0.0F;
  if (!odrive.readUnsigned("axis0.config.enable_watchdog", watchdog_enabled,
                           timeout) ||
      !odrive.setPosition(arm_zero_turns,
                          config::kSwingCenterVelocityLimitTurnsS,
                          config::kSwingCenterTorqueLimitNm) ||
      !odrive.readFloat("axis0.controller.input_pos", commanded_position,
                        timeout)) {
    return fail("ODrive did not verify the centered-position target");
  }
  if (watchdog_enabled != 1U ||
      !nearlyEqual(commanded_position, arm_zero_turns, 0.0001F)) {
    return fail("ODrive centered-position target readback mismatch");
  }
  if (!readODriveFeedback() ||
      !odrive.setPosition(arm_zero_turns,
                          config::kSwingCenterVelocityLimitTurnsS,
                          config::kSwingCenterTorqueLimitNm)) {
    return fail("ODrive position feedback failed immediately after arming");
  }
  commanded_torque_nm = 0.0F;
  last_position_watchdog_feed_ms = millis();
  last_position_feedback_poll_ms = millis();
  // Arming already performed comprehensive property verification. Start the
  // periodic health interval here so the first active transaction is cyclic
  // feedback, not another long property request.
  last_health_poll_ms = millis();
  consecutive_feedback_errors = 0U;
  consecutive_health_query_errors = 0U;
  return true;
}

void disarm(const bool acknowledge_fault) {
  requestIdle();
  delay(10);
  uint32_t current_state = 0;
  if (odrive.readUnsigned("axis0.current_state", current_state) &&
      current_state == 1U) {
    static_cast<void>(
        odrive.writeProperty("axis0.config.enable_watchdog", "0"));
  }
  mode = Mode::kDisarmed;
  guarded_swing_trial = false;
  pivot_sweep_requested = false;
  centering_only_requested = false;
  swing_phase_started_ms = 0U;
  swing_settle_ready_ms = 0U;
  last_position_watchdog_feed_ms = 0U;
  last_position_feedback_poll_ms = 0U;
  consecutive_feedback_errors = 0U;
  consecutive_health_query_errors = 0U;
  commanded_torque_nm = 0.0F;
  if (acknowledge_fault) fault_reason[0] = '\0';
  event("INFO", "DISARMED", "motor requested idle");
}

void zeroSystem() {
  if (mode != Mode::kDisarmed && mode != Mode::kTest) {
    event("WARN", "REFUSED", "zero is allowed only while motor is disabled");
    return;
  }
  if (!encoder_healthy || !odrive_online) {
    event("WARN", "REFUSED", "encoder and ODrive must both be online");
    return;
  }
  if (std::fabs(state.arm_velocity_rad_s) >
          config::kZeroMaximumArmRateRadS ||
      std::fabs(state.pendulum_velocity_rad_s) >
          config::kZeroMaximumPendulumRateRadS) {
    event("WARN", "REFUSED", "hold both arm and pendulum motionless before zero");
    return;
  }
  pendulum_down_count = pendulum_count;
  arm_zero_turns = arm_position_turns;
  last_pendulum_angle = -furuta::kPi;
  pendulum_velocity = 0.0F;
  settling_pendulum_velocity = 0.0F;
  last_valid_encoder_sample_us = micros();
  pendulum_rate_initialized = true;
  consecutive_pendulum_step_outliers = 0U;
  raw_pendulum_overspeed = false;
  settling_arm_velocity = 0.0F;
  zero_valid = true;
  event("INFO", "ZEROED", "reference saved; pendulum must have been hanging down");
}

void restoreReference(const float arm_error_rad, const char* confirmation) {
  if (mode != Mode::kDisarmed && mode != Mode::kTest) {
    event("WARN", "REFUSED", "reference restore is allowed only while motor is disabled");
    return;
  }
  if (zero_valid) {
    event("WARN", "REFUSED", "reference is already valid; use zero only at physical center");
    return;
  }
  if (confirmation == nullptr || std::strcmp(confirmation, "CONFIRM") != 0 ||
      !std::isfinite(arm_error_rad) ||
      std::fabs(arm_error_rad) > config::kArmAngleLimitRad) {
    event("WARN", "REFUSED", "restore needs a finite in-limit arm error and CONFIRM");
    return;
  }
  if (!encoder_healthy || !odrive_online ||
      std::fabs(state.arm_velocity_rad_s) > config::kZeroMaximumArmRateRadS ||
      std::fabs(state.pendulum_velocity_rad_s) >
          config::kZeroMaximumPendulumRateRadS) {
    event("WARN", "REFUSED", "encoder, ODrive, and both link rates must be healthy and still");
    return;
  }

  // Preserve a known center across a Teensy restart after a recoverable,
  // observed transport fault. The supplied arm error is the last trustworthy
  // relative angle (current arm minus saved center); setting the reference
  // this way does not claim the current arm position is center.
  const float arm_scale =
      config::kMotorTurnsToArmRadians * config::kMotorDirection;
  arm_zero_turns = arm_position_turns - arm_error_rad / arm_scale;
  pendulum_down_count = pendulum_count;  // Caller verified the pendulum hangs down.
  last_pendulum_angle = -furuta::kPi;
  pendulum_velocity = 0.0F;
  settling_pendulum_velocity = 0.0F;
  last_valid_encoder_sample_us = micros();
  pendulum_rate_initialized = true;
  consecutive_encoder_errors = 0U;
  consecutive_pendulum_step_outliers = 0U;
  raw_pendulum_overspeed = false;
  settling_arm_velocity = 0.0F;
  zero_valid = true;
  event("INFO", "REFERENCE_RESTORED",
        "prior center reconstructed; automatic centering may now be used");
}

void clearODriveErrors() {
  if (isActive()) {
    event("WARN", "REFUSED", "disarm motor control before clearing ODrive errors");
    return;
  }

  // Keep this action fail-safe: first request zero torque and IDLE, then clear
  // the drive's latched errors, and finally read back the live error mask. A
  // successful UART write alone is not proof that the underlying fault cleared.
  requestIdle();
  delay(10);
  if (!odrive.clearErrors()) {
    odrive_online = false;
    event("ERROR", "ODRIVE_CLEAR_FAILED", "UART write failed while clearing ODrive errors");
    return;
  }

  delay(20);
  uint32_t errors = 0;
  if (!odrive.readUnsigned("axis0.active_errors", errors)) {
    odrive_online = false;
    event("ERROR", "ODRIVE_CLEAR_FAILED", "ODrive did not answer the verification query");
    return;
  }

  odrive_online = true;
  odrive_active_errors = errors;
  if (errors == 0U) {
    event("INFO", "ODRIVE_CLEARED", "ODrive active errors are now clear");
    return;
  }

  char message[80]{};
  std::snprintf(message, sizeof(message),
                "underlying condition remains; active errors 0x%08lX",
                static_cast<unsigned long>(errors));
  event("WARN", "ODRIVE_ERRORS_REMAIN", message);
}

void executeCommand() {
  command_buffer[command_length] = '\0';
  char original[sizeof(command_buffer)]{};
  std::snprintf(original, sizeof(original), "%s", command_buffer);
  char* save = nullptr;
  char* verb = strtok_r(command_buffer, " ", &save);
  if (verb == nullptr) return;

  if (std::strcmp(verb, "disarm") == 0) {
    disarm(true);
  } else if (std::strcmp(verb, "odrive_clear") == 0) {
    clearODriveErrors();
  } else if (std::strcmp(verb, "deadman_hold") == 0) {
    browser_deadman_held = true;
    browser_deadman_ms = millis();
  } else if (std::strcmp(verb, "deadman_release") == 0) {
    browser_deadman_held = false;
    if (isActive()) disarm(false);
  } else if (std::strcmp(verb, "test_start") == 0) {
    if (mode == Mode::kFault) {
      event("WARN", "REFUSED", "acknowledge the fault with disarm first");
    } else if (isActive()) {
      event("WARN", "REFUSED", "disarm before entering sensor test mode");
    } else {
      requestIdle();
      mode = Mode::kTest;
      event("INFO", "TEST", "sensor test mode; motor output is disabled");
    }
  } else if (std::strcmp(verb, "test_stop") == 0) {
    if (mode == Mode::kTest) disarm(false);
  } else if (std::strcmp(verb, "zero") == 0) {
    zeroSystem();
  } else if (std::strcmp(verb, "restore_reference") == 0) {
    char* arm_error_text = strtok_r(nullptr, " ", &save);
    char* confirmation = strtok_r(nullptr, " ", &save);
    char* end = nullptr;
    const float arm_error = arm_error_text == nullptr
                                ? NAN
                                : std::strtof(arm_error_text, &end);
    if (arm_error_text == nullptr || end == arm_error_text || *end != '\0') {
      event("WARN", "REFUSED", "restore needs an arm error in radians");
    } else {
      restoreReference(arm_error, confirmation);
    }
  } else if (std::strcmp(verb, "gains") == 0) {
    if (mode != Mode::kDisarmed && mode != Mode::kTest) {
      event("WARN", "REFUSED", "change gains only while motor is disabled");
      return;
    }
    char* first = strtok_r(nullptr, " ", &save);
    if (first != nullptr && std::strcmp(first, "default") == 0) {
      gains = config::kDefaultBalanceGains;
      event("INFO", "GAINS", "default runtime gains restored");
      return;
    }
    if (first == nullptr) {
      event("WARN", "BAD_GAINS", "four gain values are required");
      return;
    }
    char* second = strtok_r(nullptr, " ", &save);
    char* third = strtok_r(nullptr, " ", &save);
    char* fourth = strtok_r(nullptr, " ", &save);
    char* extra = strtok_r(nullptr, " ", &save);
    if (second == nullptr || third == nullptr || fourth == nullptr ||
        extra != nullptr) {
      event("WARN", "BAD_GAINS", "four gain values are required");
      return;
    }
    furuta::Gains candidate{};
    if (!parseStrictFloat(first, candidate.arm_angle) ||
        !parseStrictFloat(second, candidate.pendulum_angle) ||
        !parseStrictFloat(third, candidate.arm_velocity) ||
        !parseStrictFloat(fourth, candidate.pendulum_velocity) ||
        !gainsAreAllowed(candidate)) {
      event("WARN", "BAD_GAINS", "values or signs exceed firmware limits");
      return;
    }
    gains = candidate;
    event("INFO", "GAINS", "runtime gains accepted; they reset on reboot");
  } else if (std::strcmp(verb, "swing_settings") == 0) {
    if (mode != Mode::kDisarmed && mode != Mode::kTest) {
      event("WARN", "REFUSED", "change swing settings only while motor is disabled");
      return;
    }
    char* values[5]{};
    for (size_t index = 0; index < 5U; ++index) {
      values[index] = strtok_r(nullptr, " ", &save);
    }
    if (values[0] == nullptr || values[1] == nullptr ||
        values[2] == nullptr || values[3] == nullptr ||
        values[4] == nullptr ||
        strtok_r(nullptr, " ", &save) != nullptr) {
      event("WARN", "BAD_SWING", "energy damping centering kick torque-limit are required");
      return;
    }
    furuta::SwingSettings candidate{};
    if (!parseStrictFloat(values[0], candidate.energy_gain) ||
        !parseStrictFloat(values[1], candidate.arm_damping) ||
        !parseStrictFloat(values[2], candidate.arm_centering) ||
        !parseStrictFloat(values[3], candidate.startup_kick_nm) ||
        !parseStrictFloat(values[4], candidate.torque_limit_nm) ||
        !furuta::swingSettingsWithinLimits(
            candidate, config::kSwingSettingLimits)) {
      event("WARN", "BAD_SWING", "swing values exceed firmware limits");
      return;
    }
    swing_settings = candidate;
    event("INFO", "SWING_SETTINGS", "runtime swing settings accepted");
  } else if (std::strcmp(verb, "tune_start") == 0) {
    const char* confirmation = strtok_r(nullptr, " ", &save);
    if (mode != Mode::kDisarmed && mode != Mode::kTest) {
      event("WARN", "REFUSED", "disarm before a tuning trial");
    } else if (!config::kMechanismSetupComplete) {
      event("WARN", "REFUSED", "mechanism measurements and calculated gains are incomplete");
    } else if (confirmation == nullptr ||
               std::strcmp(confirmation, "CONFIRM") != 0) {
      event("WARN", "REFUSED", "tuning confirmation missing");
    } else if (!zero_valid || !encoder_healthy || !odrive_online ||
               !browserDeadmanFresh(millis())) {
      event("WARN", "REFUSED", "setup checks are incomplete");
    } else if (std::fabs(state.pendulum_angle_rad) >
                   config::kTuningStartAngleRad ||
               std::fabs(state.pendulum_velocity_rad_s) >
                   config::kTuningStartRateRadS) {
      event("WARN", "REFUSED", "hold pendulum nearly upright and motionless");
    } else if (!armODriveTorque()) {
      enterFault(odrive_arm_failure[0] == '\0'
                     ? "ODrive refused tuning arm request"
                     : odrive_arm_failure);
    } else {
      mode = Mode::kTuning;
      tuning_started_ms = millis();
      event("WARN", "TUNING", "low-torque Space dead-man tuning active");
    }
  } else if (std::strcmp(verb, "swing_start") == 0 ||
             std::strcmp(verb, "pivot_start") == 0 ||
             std::strcmp(verb, "center_start") == 0) {
    const bool requested_pivot_sweep =
        std::strcmp(verb, "pivot_start") == 0;
    const bool requested_center_only =
        std::strcmp(verb, "center_start") == 0;
    const char* confirmation = strtok_r(nullptr, " ", &save);
    const float down_error =
        furuta::downAngleError(state.pendulum_angle_rad);
    if (mode != Mode::kDisarmed) {
      event("WARN", "REFUSED", "disarm before a swing-up tuning trial");
    } else if (!config::kSwingTuningEnabled ||
               !config::kMechanismSetupComplete) {
      event("WARN", "REFUSED", "guarded swing-up tuning is locked");
    } else if (confirmation == nullptr ||
               std::strcmp(confirmation, "CONFIRM") != 0) {
      event("WARN", "REFUSED", "swing-up tuning confirmation missing");
    } else if (!zero_valid || !encoder_healthy || !odrive_online ||
               !browserDeadmanFresh(millis())) {
      event("WARN", "REFUSED", "setup checks are incomplete");
    } else if (down_error >
                   config::kSwingPrepositionStartDownToleranceRad ||
               std::fabs(state.pendulum_velocity_rad_s) >
                   config::kSwingPrepositionStartPendulumRateRadS ||
               std::fabs(state.arm_angle_rad) >
                   (requested_center_only ? config::kArmAngleLimitRad
                                          : config::kSwingPrepositionStartArmAngleRad) ||
               std::fabs(state.arm_velocity_rad_s) >
                   config::kSwingPrepositionStartArmRateRadS) {
      event("WARN", "REFUSED", "hold arm and hanging pendulum inside safe start envelope");
    } else if (!armODrivePosition()) {
      enterFault(odrive_arm_failure[0] == '\0'
                     ? "ODrive refused guarded swing-up request"
                     : odrive_arm_failure);
    } else {
      guarded_swing_trial = !requested_center_only;
      pivot_sweep_requested = requested_pivot_sweep;
      centering_only_requested = requested_center_only;
      mode = Mode::kSwingCentering;
      swing_phase_started_ms = millis();
      swing_settle_ready_ms = 0U;
      event(requested_center_only ? "INFO" : "WARN",
            requested_center_only ? "CENTERING" : "SWING_TUNING",
            requested_center_only
                ? "guarded automatic centering and settling active"
                : (requested_pivot_sweep
                       ? "guarded pivot sweep active; slowly centering arm"
                       : "guarded energy swing active; slowly centering arm"));
    }
  } else if (std::strcmp(verb, "arm") == 0) {
    const char* confirmation = strtok_r(nullptr, " ", &save);
    if (mode != Mode::kDisarmed) {
      event("WARN", "REFUSED", "controller must be disarmed");
    } else if (!config::kMechanismSetupComplete) {
      event("WARN", "REFUSED", "mechanism measurements and calculated gains are incomplete");
    } else if (!config::kAutomaticSwingUpEnabled) {
      event("WARN", "REFUSED", "automatic swing-up remains locked pending stable upright trials");
    } else if (confirmation == nullptr ||
               std::strcmp(confirmation, "CONFIRM") != 0) {
      event("WARN", "REFUSED", "arm confirmation missing");
    } else if (!zero_valid || !encoder_healthy || !odrive_online ||
               !browserDeadmanFresh(millis())) {
      event("WARN", "REFUSED", "setup checks are incomplete");
    } else if (!armODrivePosition()) {
      enterFault(odrive_arm_failure[0] == '\0'
                     ? "ODrive refused closed-loop control"
                     : odrive_arm_failure);
    } else {
      guarded_swing_trial = false;
      pivot_sweep_requested = false;
      centering_only_requested = false;
      mode = Mode::kSwingCentering;
      swing_phase_started_ms = millis();
      swing_settle_ready_ms = 0U;
      event("WARN", "ARMED", "automatic centering, settling, swing-up, and balance active");
    }
  } else if (std::strcmp(verb, "status") == 0) {
    last_telemetry_ms = 0;
  } else if (std::strcmp(verb, "help") == 0) {
    event("INFO", "HELP", "zero | odrive_clear | gains a p av pv | swing_settings energy damping centering kick torque-limit | tune_start CONFIRM | swing_start CONFIRM | pivot_start CONFIRM | arm CONFIRM | disarm | status");
  } else {
    event("WARN", "UNKNOWN", original);
  }
}

void readConsole() {
  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r') continue;
    if (incoming == '\n') {
      if (command_length > 0U) executeCommand();
      command_length = 0;
    } else if (command_length + 1U < sizeof(command_buffer)) {
      command_buffer[command_length++] = incoming;
    } else {
      command_length = 0;
      event("WARN", "COMMAND", "command too long");
    }
  }
}

void printTelemetry() {
  Serial.print(F("@T,"));
  Serial.print(millis());
  Serial.print(','); Serial.print(modeName());
  Serial.print(','); Serial.print(state.arm_angle_rad, 5);
  Serial.print(','); Serial.print(state.pendulum_angle_rad, 5);
  Serial.print(','); Serial.print(state.arm_velocity_rad_s, 4);
  Serial.print(','); Serial.print(state.pendulum_velocity_rad_s, 4);
  Serial.print(','); Serial.print(commanded_torque_nm, 5);
  Serial.print(','); Serial.print(browserDeadmanFresh(millis()) ? 1 : 0);
  Serial.print(','); Serial.print(odrive_online ? 1 : 0);
  Serial.print(','); Serial.print(encoderStatus());
  Serial.print(','); Serial.print(zero_valid ? 1 : 0);
  Serial.print(','); Serial.print(pendulum_count);
  Serial.print(','); Serial.print(encoder_diagnostics.agc);
  Serial.print(','); Serial.print(encoder.parityErrors());
  Serial.print(','); Serial.print(encoder.protocolErrors());
  Serial.print(','); Serial.print(gains.arm_angle, 4);
  Serial.print(','); Serial.print(gains.pendulum_angle, 4);
  Serial.print(','); Serial.print(gains.arm_velocity, 4);
  Serial.print(','); Serial.print(gains.pendulum_velocity, 4);
  Serial.print(','); Serial.print(odrive_active_errors);
  Serial.print(','); Serial.print(last_tick_duration_us);
  Serial.print(','); Serial.print(maximum_tick_duration_us);
  Serial.print(','); Serial.print(config::kMechanismSetupComplete ? 1 : 0);
  Serial.print(','); Serial.print(config::kAutomaticSwingUpEnabled ? 1 : 0);
  Serial.print(','); Serial.print(config::kSwingTuningEnabled ? 1 : 0);
  Serial.print(','); Serial.print(guarded_swing_trial ? 1 : 0);
  Serial.print(','); Serial.print(swing_settings.energy_gain, 4);
  Serial.print(','); Serial.print(swing_settings.arm_damping, 4);
  Serial.print(','); Serial.print(swing_settings.arm_centering, 4);
  Serial.print(','); Serial.print(swing_settings.startup_kick_nm, 4);
  Serial.print(','); Serial.print(swing_settings.torque_limit_nm, 4);
  Serial.print(','); Serial.print(settling_arm_velocity, 4);
  Serial.print(','); Serial.print(settling_pendulum_velocity, 4);
  Serial.print(','); Serial.println(fault_reason[0] == '\0' ? "-" : fault_reason);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  encoder.begin();
  odrive.begin();
  delay(20);
  requestIdle();
  next_control_us = micros() + config::kControlPeriodUs;
  Serial.println(F("@HELLO,9,Teensy 4.1,ODrive UART,AS5048A SPI"));
  event("INFO", "READY", "controller booted DISARMED; open the setup page");
}

void loop() {
  readConsole();

  const uint32_t now_us = micros();
  if (static_cast<int32_t>(now_us - next_control_us) >= 0) {
    next_control_us += config::kControlPeriodUs;
    if (static_cast<int32_t>(now_us - next_control_us) >= 0) {
      ++consecutive_deadline_misses;
      next_control_us = now_us + config::kControlPeriodUs;
      if (isActive() && consecutive_deadline_misses >=
                            config::kMaximumConsecutiveDeadlineMisses) {
        enterFault("repeated control deadline misses");
      }
    } else {
      consecutive_deadline_misses = 0;
    }
    const uint32_t tick_started_us = micros();
    runControlTick();
    last_tick_duration_us = micros() - tick_started_us;
    if (last_tick_duration_us > maximum_tick_duration_us) {
      maximum_tick_duration_us = last_tick_duration_us;
    }
  }

  const uint32_t now_ms = millis();
  const uint32_t telemetry_period_ms =
      mode == Mode::kTuning || guarded_swing_trial
          ? config::kTuningTelemetryPeriodMs
          : config::kTelemetryPeriodMs;
  if (now_ms - last_telemetry_ms >= telemetry_period_ms) {
    last_telemetry_ms = now_ms;
    printTelemetry();
  }
}
