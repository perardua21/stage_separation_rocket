#pragma once

#include <Preferences.h>

#include <optional>

struct BoosterFlightRecord {
  float groundAltitudeM;
  uint32_t chuteRequested;
};

// Opened before starting the tasks. After startup, only the FSM task writes here.
class BoosterFlightStore {
 public:
  bool begin();
  const std::optional<BoosterFlightRecord>& record() const { return record_; }
  bool save(BoosterFlightRecord record);
  bool clear();

 private:
  Preferences preferences_;
  bool ready_ = false;
  std::optional<BoosterFlightRecord> record_;
};
