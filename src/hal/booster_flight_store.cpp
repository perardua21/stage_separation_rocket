#include "hal/booster_flight_store.h"

#include <cmath>

namespace {
constexpr char kNamespace[] = "nura-booster";
constexpr char kFlightKey[] = "flight_v1";
}  // namespace

bool BoosterFlightStore::begin() {
  ready_ = preferences_.begin(kNamespace);
  if (!ready_) return false;

  BoosterFlightRecord saved{};
  if (preferences_.isKey(kFlightKey) && preferences_.getBytesLength(kFlightKey) == sizeof(saved) &&
      preferences_.getBytes(kFlightKey, &saved, sizeof(saved)) == sizeof(saved) &&
      std::isfinite(saved.groundAltitudeM) && saved.chuteRequested <= 1) {
    record_ = saved;
  }
  return true;
}

bool BoosterFlightStore::save(BoosterFlightRecord record) {
  record_ = record;
  return ready_ && preferences_.putBytes(kFlightKey, &record, sizeof(record)) == sizeof(record);
}

bool BoosterFlightStore::clear() {
  record_.reset();
  return ready_ && (!preferences_.isKey(kFlightKey) || preferences_.remove(kFlightKey));
}
