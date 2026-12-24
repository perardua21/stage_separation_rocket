#include <Arduino.h>

#include "app/flight_controller_app.h"

// 비행 앱은 역할을 지정한 빌드에서 실행한다.
#if !defined(NURA_FLIGHT_OUTPUTS_VALIDATED) || defined(NURA_BENCH_SAFE)
#error "The flight application requires -e flight_s1 or -e flight_s2."
#endif

namespace {
FlightControllerApp app;
}

void setup() { app.setup(millis()); }

void loop() { app.loop(millis()); }
