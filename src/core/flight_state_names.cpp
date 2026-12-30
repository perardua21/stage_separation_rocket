#include "flight_types.h"

const char* flightStateName(FlightState state) {
  switch (state) {
    case FlightState::Init: return "INIT";
    case FlightState::Safe: return "SAFE";
    case FlightState::Armed: return "ARMED";
    case FlightState::Launch: return "LAUNCH";
    case FlightState::Separating: return "SEPARATING";
    case FlightState::Ride: return "RIDE";
    case FlightState::Separated: return "SEPARATED";
    case FlightState::Igniting: return "IGNITING";
    case FlightState::Boost: return "BOOST";
    case FlightState::Coast: return "COAST";
    case FlightState::Recovery: return "RECOVERY";
    case FlightState::Apogee: return "APOGEE";
    case FlightState::Deploy: return "DEPLOY";
    case FlightState::Ground: return "GROUND";
    case FlightState::Fault: return "FAULT";
  }
  return "UNKNOWN";
}

const char* reasonCodeName(ReasonCode reason) {
  switch (reason) {
    case ReasonCode::None: return "NONE";
    case ReasonCode::InitFailed: return "INIT_FAILED";
    case ReasonCode::LaunchDetected: return "LAUNCH_DETECTED";
    case ReasonCode::BurnoutDetected: return "BURNOUT_DETECTED";
    case ReasonCode::BurnoutTimeout: return "BURNOUT_TIMEOUT";
    case ReasonCode::SeparationDetected: return "SEPARATION_DETECTED";
    case ReasonCode::NoSeparation: return "NO_SEP";
    case ReasonCode::Tilt: return "TILT";
    case ReasonCode::LowVelocity: return "LOW_VEL";
    case ReasonCode::LowAltitude: return "LOW_ALT";
    case ReasonCode::IgnitionCommanded: return "IGNITION_COMMANDED";
    case ReasonCode::IgnitionDetected: return "IGNITION_DETECTED";
    case ReasonCode::NoIgnition: return "NO_IGN";
    case ReasonCode::BoostBurnout: return "BOOST_BURNOUT";
    case ReasonCode::BoostTimeout: return "BOOST_TIMEOUT";
    case ReasonCode::ApogeeDetected: return "APOGEE_DETECTED";
    case ReasonCode::ApogeeTimeout: return "APOGEE_TIMEOUT";
    case ReasonCode::Landed: return "LANDED";
    case ReasonCode::LandingTimeout: return "LANDING_TIMEOUT";
    case ReasonCode::ImuInvalid: return "IMU_INVALID";
    case ReasonCode::BarometerInvalid: return "BAROMETER_INVALID";
    case ReasonCode::SeparationWindowExpired: return "SEP_WINDOW_EXPIRED";
    case ReasonCode::RebootRecovery: return "REBOOT_RECOVERY";
  }
  return "UNKNOWN";
}
