#pragma once

#include <SD.h>
#include <SPI.h>

#include "runtime_channels.h"

class FlightLogTask {
 public:
  FlightLogTask(RuntimeChannels& channels, RuntimeStats& stats)
      : channels_(channels), stats_(stats), sdSpi_(HSPI) {}
  bool start(BaseType_t core);

 private:
  static void entry(void* context);
  void run();
  RuntimeChannels& channels_;
  RuntimeStats& stats_;
  SPIClass sdSpi_;
};

void writeCsvRow(Print& out, const FlightSnapshot& frame);
void writeSeparationDiagnosticRow(Print& out, const FlightSnapshot& frame);
