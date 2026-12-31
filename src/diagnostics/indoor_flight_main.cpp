#include <Arduino.h>

#if defined(NURA_ROLE_BOOSTER)
#include <Preferences.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <optional>
#endif

#include "board_pins.h"
#include "core/flight_state_machine.h"
#include "flight_config.h"
#include "hal/flight_actuator_output.h"
#include "hal/flight_sd.h"
#include "vehicle_role_config.h"

#if !defined(NURA_BENCH_SAFE) || defined(NURA_FLIGHT_OUTPUTS_VALIDATED)
#error "The USB flight simulator requires the indoor-only build."
#endif
#if defined(NURA_ENABLE_HEATER_OUTPUTS) && NURA_ENABLE_HEATER_OUTPUTS
#error "The USB flight simulator cannot be built with live heater outputs."
#endif
#if !defined(NURA_MUTE_FLIGHT_BUZZER) || !NURA_MUTE_FLIGHT_BUZZER
#error "The USB flight simulator requires the buzzer to be muted."
#endif

namespace {
constexpr bool kBooster = kBuildRole == VehicleRole::Booster;
constexpr uint32_t kImuPeriodMs = 10;
constexpr uint32_t kBarometerPeriodMs = 50;

FlightStateMachine machine(kBuildRole);
FlightActuatorOutput blockedOutput;
SPIClass sdSpi(HSPI);
SensorSample sample;
uint32_t launchMs = 0;

FlightState state() { return machine.snapshot().state; }

void step(ControlCommand command = ControlCommand::None) {
  sample.timestampMs += kImuPeriodMs;
  sample.imuTimestampMs = sample.timestampMs;
  if (sample.timestampMs % kBarometerPeriodMs == 0) {
    sample.barometerTimestampMs = sample.timestampMs;
  }

  const FlightState previous = state();
  const auto update = machine.step(sample, command);
  const auto& frame = update.snapshot;
  if (update.stateChanged) {
    Serial.printf("[FSM] %s -> %s (%s) at %lu ms\n", flightStateName(previous),
                  flightStateName(frame.state), reasonCodeName(frame.reason),
                  static_cast<unsigned long>(frame.timestampMs));
  }
  if (update.actuatorCommandValid) {
    Serial.printf("[PYRO BLOCKED] actuator=%u requested=%s at %lu ms\n",
                  static_cast<unsigned>(update.actuator.channel),
                  update.actuator.enabled ? "ON" : "OFF",
                  static_cast<unsigned long>(update.actuator.timestampMs));
  }
}

bool advanceUntil(FlightState expected, uint32_t budgetMs) {
  for (uint32_t ms = 0; ms < budgetMs && state() != expected; ms += kImuPeriodMs) step();
  if (state() == expected) return true;
  Serial.printf("[SIM] expected %s, reached %s after %lu ms of input\n",
                flightStateName(expected), flightStateName(state()),
                static_cast<unsigned long>(budgetMs));
  return false;
}

void initializeSimulation() {
  machine = FlightStateMachine(kBuildRole);
  sample = {};
  launchMs = 0;
  sample.imuValid = true;
  sample.barometerValid = true;
  sample.tiltDeg = 10.0f;
  const bool sdReady = mountFlightSd(sdSpi);
  if (sdReady) SD.end();
  Serial.println(sdReady ? "[SD] mounted" : "[SD] NOT MOUNTED; insert card and type reset");
  sample.peripheralsReady = sdReady;
  sample.initializationFailed = !sample.peripheralsReady;
}

#if defined(NURA_ROLE_BOOSTER)
constexpr char kBenchNamespace[] = "nura-indoor-s1";
constexpr char kBenchGroundAltitudeKey[] = "ground_m";
constexpr char kBenchRebootAltitudeKey[] = "reboot_m";

struct RebootTestReading {
  float groundAltitudeM;
  float rebootAltitudeM;
  float relativeAltitudeM;
};

Preferences rebootPreferences;
bool rebootStorageReady = false;
std::optional<RebootTestReading> rebootTestReading;

void showRebootTest() {
  if (!rebootTestReading) return;
  const auto& reading = *rebootTestReading;
  Serial.printf("[REBOOT TEST] ground=%.3f m boot=%.3f m above_ground=%.3f m\n",
                reading.groundAltitudeM, reading.rebootAltitudeM, reading.relativeAltitudeM);
}

bool restoreRebootTest() {
  if (!rebootStorageReady || !rebootPreferences.isKey(kBenchRebootAltitudeKey)) return false;
  const float rebootAltitudeM = rebootPreferences.getFloat(kBenchRebootAltitudeKey);
  if (!rebootPreferences.remove(kBenchRebootAltitudeKey)) {
    Serial.println("[REBOOT TEST] Failed to clear pending test");
    return false;
  }
  const float groundAltitudeM = rebootPreferences.getFloat(kBenchGroundAltitudeKey);
  const float relativeAltitudeM = rebootAltitudeM - groundAltitudeM;
  if (!std::isfinite(relativeAltitudeM)) {
    Serial.println("[REBOOT TEST] Invalid saved altitude");
    return false;
  }

  rebootTestReading = RebootTestReading{groundAltitudeM, rebootAltitudeM, relativeAltitudeM};
  if (FlightConfig::boosterRestartRecoveryNeeded(relativeAltitudeM)) {
    sample.altitudeM = relativeAltitudeM;
    sample.boosterBootCheck = BoosterBootCheck::Recovery;
  } else {
    sample.boosterBootCheck = BoosterBootCheck::Normal;
  }
  showRebootTest();
  step();
  return true;
}

void setRebootTestAltitude(const char* value, bool reboot) {
  if (!rebootStorageReady) {
    Serial.println("[REBOOT TEST] NVS unavailable");
    return;
  }
  char* end = nullptr;
  const float altitudeM = std::strtof(value, &end);
  if (end == value || *end != '\0' || !std::isfinite(altitudeM)) {
    Serial.println("[REBOOT TEST] Enter a finite altitude in meters");
    return;
  }
  if (reboot) {
    if (!rebootPreferences.isKey(kBenchGroundAltitudeKey) ||
        !std::isfinite(altitudeM - rebootPreferences.getFloat(kBenchGroundAltitudeKey))) {
      Serial.println("[REBOOT TEST] Set a valid ground reference with baseline <m> first");
      return;
    }
    if (rebootPreferences.putFloat(kBenchRebootAltitudeKey, altitudeM) != sizeof(altitudeM)) {
      Serial.println("[REBOOT TEST] Failed to save boot altitude");
      return;
    }
    Serial.printf("[REBOOT TEST] Restarting with simulated altitude %.3f m\n", altitudeM);
    Serial.flush();
    ESP.restart();
  } else if (rebootPreferences.putFloat(kBenchGroundAltitudeKey, altitudeM) == sizeof(altitudeM)) {
    Serial.printf("[REBOOT TEST] Ground reference saved: %.3f m\n", altitudeM);
  } else {
    Serial.println("[REBOOT TEST] Failed to save ground reference");
  }
}
#endif

bool launch() {
  if (state() != FlightState::Armed) return false;
  sample.accelerationG = 8.0f;
  const auto expected = kBooster ? FlightState::Launch : FlightState::Ride;
  if (!advanceUntil(expected, 100)) return false;
  launchMs = sample.timestampMs;
  sample.altitudeM = 60.0f;
  sample.verticalVelocityMps = 35.0f;
  sample.integratedVelocityMps = 35.0f;
  for (uint32_t ms = 0; ms < 600; ms += kImuPeriodMs) step();
  return state() == expected;
}

bool separate() {
  const auto allowedState = kBooster ? FlightState::Separating : FlightState::Ride;
  if (state() != allowedState || sample.separationDetected) return false;
  sample.separationDetected = true;
  sample.separationTimestampMs = sample.timestampMs + kImuPeriodMs;
  sample.accelerationG = 1.0f;
  step();
  Serial.printf("[SIM] separation input at %lu ms\n",
                static_cast<unsigned long>(sample.separationTimestampMs));
  if (kBooster) {
    return advanceUntil(FlightState::Coast, FlightConfig::kPyroPulseMs + 4 * kImuPeriodMs);
  }
  return advanceUntil(FlightState::Igniting, 600);
}

bool confirmIgnition() {
  if (kBooster || state() != FlightState::Igniting) return false;
  sample.accelerationG = 4.0f;
  return advanceUntil(FlightState::Boost, 1300);
}

bool burnout() {
  const auto allowedState = kBooster ? FlightState::Launch : FlightState::Boost;
  if (state() != allowedState) return false;
  sample.accelerationG = 1.0f;
  if (!kBooster) return advanceUntil(FlightState::Coast, 100);
  if (!advanceUntil(FlightState::Separating, 100)) return false;
  // Simulate J7 only when asked, after the mock CH1 request has had time to start.
  for (uint32_t ms = 0; ms <= FlightConfig::kHeaterArmSettleMs; ms += kImuPeriodMs) step();
  return state() == FlightState::Separating;
}

bool descendFromApogee() {
  if (state() != FlightState::Coast) return false;
  const uint32_t referenceMs = kBooster ? launchMs : machine.snapshot().sustainerIgnitionMs;
  // Let the simulated altitude peak inside the existing detection window.
  const uint32_t descentStartMs = referenceMs + (kBooster ? 4000 : 6500);
  sample.altitudeM = 100.0f;
  sample.verticalVelocityMps = 10.0f;
  while (sample.timestampMs < descentStartMs) step();
  if (state() != FlightState::Coast) return false;
  sample.altitudeM = 95.0f;
  sample.verticalVelocityMps = -5.0f;
  return advanceUntil(FlightState::Apogee, 500);
}

bool land() {
  if (state() != FlightState::Apogee && state() != FlightState::Deploy) return false;
  if (!advanceUntil(FlightState::Deploy, 3000)) return false;
  sample.altitudeM = 0.0f;
  sample.verticalVelocityMps = 0.0f;
  return advanceUntil(FlightState::Ground, 2 * FlightConfig::kLandingWindowMs + 100);
}

void showHelp() {
  Serial.println("Commands: help | status | reset | run | arm | disarm | launch | sep | ignite | burnout | apogee | land");
  Serial.println(kBooster ? "STAGE-1: arm -> launch -> burnout -> sep -> apogee -> land"
                          : "STAGE-2: arm -> launch -> sep -> ignite -> burnout -> apogee -> land");
  if (kBooster) Serial.println("Restart test: baseline <ground m> | reboot <boot m> | status");
}

bool executeCommand(const String& command) {
#if defined(NURA_ROLE_BOOSTER)
  if (std::strncmp(command.c_str(), "baseline ", 9) == 0) {
    setRebootTestAltitude(command.c_str() + 9, false);
    return true;
  }
  if (std::strncmp(command.c_str(), "reboot ", 7) == 0) {
    setRebootTestAltitude(command.c_str() + 7, true);
    return true;
  }
#endif
  if (command == "help") {
    showHelp();
  } else if (command == "status") {
    const auto frame = machine.snapshot();
    Serial.printf("[SIM] %s (%s) at %lu ms; separated=%u\n", flightStateName(frame.state),
                  reasonCodeName(frame.reason), static_cast<unsigned long>(frame.timestampMs),
                  frame.separationSeen ? 1u : 0u);
#if defined(NURA_ROLE_BOOSTER)
    showRebootTest();
#endif
  } else if (command == "reset") {
#if defined(NURA_ROLE_BOOSTER)
    rebootTestReading.reset();
#endif
    initializeSimulation();
    step();
  } else if (command == "run" && state() == FlightState::Safe) {
    step(ControlCommand::Arm);
    if (!launch()) return false;
    const bool coastReached = kBooster ? burnout() && separate()
                                      : separate() && confirmIgnition() && burnout();
    return coastReached && descendFromApogee() && land();
  } else if (command == "arm" && state() == FlightState::Safe) {
    step(ControlCommand::Arm);
  } else if (command == "disarm" && state() == FlightState::Armed) {
    step(ControlCommand::Disarm);
  } else if (command == "launch") {
    return launch();
  } else if (command == "sep") {
    return separate();
  } else if (command == "ignite") {
    return confirmIgnition();
  } else if (command == "burnout") {
    return burnout();
  } else if (command == "apogee") {
    return descendFromApogee();
  } else if (command == "land") {
    return land();
  } else {
    return false;
  }
  return true;
}
}  // namespace

void setup() {
  blockedOutput.begin();
  digitalWrite(BoardPins::kBuzzer, LOW);
  pinMode(BoardPins::kBuzzer, OUTPUT);
  Serial.begin(BoardPins::kSerialBaud);
  Serial.printf("\n%s | USB sensor simulation | OUTPUTS: %s | buzzer: MUTED\n",
                NURA_ROLE_NAME, FlightActuatorOutput::modeName());
  showHelp();
  initializeSimulation();
#if defined(NURA_ROLE_BOOSTER)
  rebootStorageReady = rebootPreferences.begin(kBenchNamespace);
  if (restoreRebootTest()) return;
#endif
  step();
}

void loop() {
  static String line;
  static bool overlong = false;
  while (Serial.available()) {
    const char value = static_cast<char>(Serial.read());
    if (value == '\r' || value == '\n') {
      line.trim();
      line.toLowerCase();
      if (overlong) {
        Serial.println("[SIM] Command too long");
      } else if (line.length() > 0 && !executeCommand(line)) {
        Serial.printf("[SIM] '%s' did not complete in %s; type help\n",
                      line.c_str(), flightStateName(state()));
      }
      line = "";
      overlong = false;
    } else if (line.length() < 32) {
      line += value;
    } else {
      overlong = true;
    }
  }
  delay(5);
}
