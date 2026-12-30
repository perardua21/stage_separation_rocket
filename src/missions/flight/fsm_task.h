#pragma once

#include "core/flight_state_machine.h"
#include "hal/booster_flight_store.h"
#include "runtime_channels.h"

class FsmTask {
 public:
  FsmTask(VehicleRole role, RuntimeChannels& channels, RuntimeStats& stats,
          BoosterFlightStore& boosterFlightStore)
      : machine_(role), channels_(channels), stats_(stats), boosterFlightStore_(boosterFlightStore) {}
  bool start(BaseType_t core);

 private:
  static void entry(void* context);
  void run();
  FlightStateMachine machine_;
  RuntimeChannels& channels_;
  RuntimeStats& stats_;
  BoosterFlightStore& boosterFlightStore_;
};
