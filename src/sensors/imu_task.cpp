#include "sensors/imu_task.h"

#include <Arduino.h>
#include <math.h>

#include <cmath>

namespace {
constexpr uint32_t kPeriodMs = 10;
constexpr uint32_t kBaselineDurationMs = 10000;
constexpr float kGravityMps2 = 9.80665f;

struct Vec3 { float x; float y; float z; };
struct Quaternion { float w; float x; float y; float z; };

Vec3 rotate(const Quaternion& q, const Vec3& v) {
  const Vec3 t{2.0f * (q.y * v.z - q.z * v.y),
               2.0f * (q.z * v.x - q.x * v.z),
               2.0f * (q.x * v.y - q.y * v.x)};
  return {v.x + q.w * t.x + (q.y * t.z - q.z * t.y),
          v.y + q.w * t.y + (q.z * t.x - q.x * t.z),
          v.z + q.w * t.z + (q.x * t.y - q.y * t.x)};
}

float dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
float norm(const Vec3& v) { return sqrtf(dot(v, v)); }
Vec3 normalized(const Vec3& v) {
  const float length = norm(v);
  return length < 0.001f ? Vec3{1.0f, 0.0f, 0.0f}
                         : Vec3{v.x / length, v.y / length, v.z / length};
}
// Estimate upward vertical from a stationary accelerometer window.
namespace mount_tilt {
float fromUpDeg(float x, float y, float z) {
  return std::atan2(std::hypot(x, z), -y) * 57.2957795f;
}

bool gravityLike(float x, float y, float z) {
  const float norm = std::hypot(std::hypot(x, y), z);
  return norm >= 8.5f && norm <= 11.0f;
}

struct Window {
  float sum[3]{}, low[3]{}, high[3]{};
  unsigned count = 0;

  void add(float x, float y, float z) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return;
    const float sample[]{x, y, z};
    for (int i = 0; i < 3; ++i) {
      if (!count || sample[i] < low[i]) low[i] = sample[i];
      if (!count || sample[i] > high[i]) high[i] = sample[i];
      sum[i] += sample[i];
    }
    ++count;
  }

  bool estimate(float& angleDeg) const {
    if (count < 5) return false;
    for (int i = 0; i < 3; ++i)
      if (high[i] - low[i] >= 0.7f) return false;
    const float x = sum[0] / count, y = sum[1] / count, z = sum[2] / count;
    if (!gravityLike(x, y, z)) return false;
    angleDeg = fromUpDeg(x, y, z);
    return true;
  }
};
}  // namespace mount_tilt

namespace tilt {
struct Vec { float x, y, z; };
struct Quat { float w, x, y, z; };

float dot(Vec a, Vec b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
Vec cross(Vec a, Vec b) {
  return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
bool normalize(Quat& q) {
  const float n = std::sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
  if (!std::isfinite(n) || n < 0.5f || n > 1.5f) return false;
  q = {q.w/n, q.x/n, q.y/n, q.z/n};
  return true;
}
Vec rotate(Quat q, Vec v) {
  const Vec u{q.x, q.y, q.z};
  const Vec c = cross(u, v);
  const Vec d = cross(u, c);
  return {v.x + 2*(q.w*c.x+d.x), v.y + 2*(q.w*c.y+d.y),
          v.z + 2*(q.w*c.z+d.z)};
}
float mountAngle(Quat q, Vec up) {
  const Vec mount = rotate(q, {0, -1, 0});
  const Vec c = cross(mount, up);
  return std::atan2(std::sqrt(dot(c,c)), dot(mount,up)) * 57.2957795f;
}
}  // namespace tilt
}  // namespace

bool ImuTask::start(BaseType_t core) {
  return xTaskCreatePinnedToCore(entry, "imu", 6144, this, 4, nullptr, core) ==
         pdPASS;
}

void ImuTask::entry(void* context) { static_cast<ImuTask*>(context)->run(); }

void ImuTask::run() {
  const bool ready = imu_.begin();
  stats_.imuStartup = ready ? RuntimeStats::Startup::Ready
                            : RuntimeStats::Startup::Failed;
  Serial.printf("[IMU] BNO085 initialization %s\n", ready ? "PASS" : "FAIL");
  const uint32_t baselineStartMs = millis();
  uint32_t lastSampleMs = baselineStartMs;
  Quaternion orientation{1.0f, 0.0f, 0.0f, 0.0f};
  Vec3 launchVerticalWorld{1.0f, 0.0f, 0.0f};
  bool launchReferenceCaptured = false;
  float integratedVelocityMps = 0.0f;
  mount_tilt::Window tiltWindow;
  uint32_t lastTiltSampleMs = baselineStartMs;
  uint32_t lastTiltWindowMs = baselineStartMs;
  uint32_t tiltOrientationRxMs = 0;
  uint32_t tiltEpoch = 0;
  bool tiltReferenceReady = false;
  bool tiltReferenceLost = false;
  bool tiltOrientationValid = false;
  tilt::Quat tiltOrientation{};
  tilt::Vec tiltUp{};

  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    const uint32_t nowMs = millis();
    Bno085Reading reading;
    const bool readOk = ready && imu_.read(reading, nowMs);
    if (readOk) {
      orientation = {reading.quaternionW, reading.quaternionX,
                     reading.quaternionY, reading.quaternionZ};
      if (reading.orientationValid && !launchReferenceCaptured &&
          nowMs - baselineStartMs >= kBaselineDurationMs) {
        launchVerticalWorld =
            normalized(rotate(orientation, {1.0f, 0.0f, 0.0f}));
        launchReferenceCaptured = true;
      }

      const float dtS = (reading.sampleMs - lastSampleMs) / 1000.0f;
      lastSampleMs = reading.sampleMs;
      if (launchReferenceCaptured && dtS > 0.0f && dtS < 0.1f) {
        const Vec3 linear{reading.linearAccelXMps2,
                          reading.linearAccelYMps2,
                          reading.linearAccelZMps2};
        integratedVelocityMps +=
            dot(rotate(orientation, linear), launchVerticalWorld) * dtS;
      }

      const Vec3 acceleration{reading.accelXMps2, reading.accelYMps2,
                              reading.accelZMps2};
      if (reading.orientationValid && reading.orientationEpoch != tiltEpoch) {
        tiltEpoch = reading.orientationEpoch;
        tiltReferenceLost = tiltReferenceLost || tiltReferenceReady;
        tiltReferenceReady = false;
        tiltWindow = {};
      }
      tiltOrientation = {reading.quaternionW, reading.quaternionX,
                         reading.quaternionY, reading.quaternionZ};
      tiltOrientationRxMs = reading.orientationRxMs;
      tiltOrientationValid = reading.orientationValid &&
                             tilt::normalize(tiltOrientation);
      tiltWindow.add(acceleration.x, acceleration.y, acceleration.z);
      lastTiltSampleMs = nowMs;
      SensorMessage message;
      message.source = SensorSource::Imu;
      message.timestampMs = reading.sampleMs;
      message.accelerationG = norm(acceleration) / kGravityMps2;
      const bool tiltFresh = tiltOrientationValid &&
                             millis() - tiltOrientationRxMs <= 150;
      message.tiltDeg = tiltReferenceReady && tiltFresh
                            ? tilt::mountAngle(tiltOrientation, tiltUp)
                            : kTiltUnavailableDeg;
      message.integratedVelocityMps = integratedVelocityMps;
      message.valid = reading.orientationValid && launchReferenceCaptured;
      if (xQueueSend(channels_.sensor, &message, 0) != pdTRUE) {
        ++stats_.droppedSensorSamples;
      }
    }
    if (nowMs - lastTiltWindowMs >= 1000) {
      lastTiltWindowMs = nowMs;
      float angleDeg = 0;
      if (nowMs - lastTiltSampleMs <= 250 && tiltWindow.estimate(angleDeg)) {
        if (!tiltReferenceReady && !tiltReferenceLost && tiltOrientationValid &&
            millis() - tiltOrientationRxMs <= 150) {
          tilt::Vec up{tiltWindow.sum[0], tiltWindow.sum[1], tiltWindow.sum[2]};
          const float length = sqrtf(tilt::dot(up, up));
          up = {up.x / length, up.y / length, up.z / length};
          tiltUp = tilt::rotate(tiltOrientation, up);
          tiltReferenceReady = true;
          Serial.println("[IMU] log vertical reference captured");
        }
      }
      tiltWindow = {};
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPeriodMs));
  }
}
