#ifndef KATYDID_WALK_DETECTOR_H
#define KATYDID_WALK_DETECTOR_H

#include <stdint.h>

namespace WalkSettings
{
constexpr uint32_t windowUs = 100000;       // Motion statistics every 100 ms
constexpr uint32_t baselineStillUs = 5000000;
constexpr uint32_t stopStillUs = 5000000;
constexpr uint16_t minSamplesPerWindow = 50; // About 86 normally
constexpr float quietGyroRmsDps = 2.0f;
constexpr float quietGyroPeakDps = 5.0f;
constexpr float quietAccelRmsG = 0.020f;
constexpr float quietGravityToleranceG = 0.05f;
constexpr float startGyroPeakDps = 8.0f;
constexpr float startAccelRmsG = 0.030f;
constexpr uint8_t startMotionWindows = 2;
}

enum class WalkPhase { Baseline, AwaitingMotion, Walking };

// Detect sustained rest for recording control. This is not a step-level
// zero-velocity detector; the full-rate samples are saved for that analysis.
class WalkDetector
{
public:
  WalkPhase phase = WalkPhase::Baseline;
  uint32_t baselineEndUs = 0;
  uint32_t motionStartUs = 0;
  uint32_t finalRestStartUs = 0;
  uint32_t invalidWindows = 0;
  bool stopped = false;

  void observe(uint32_t timestampUs, bool valid, const int16_t gyro[3],
               const int16_t accel[3], float gyroScale, float accelScale,
               const float gyroBias[3]);

private:
  struct Window
  {
    uint16_t samples = 0;
    bool damaged = false;
    float gyroSquaredSum = 0;
    float gyroPeakSquared = 0;
    float accelSum[3] = {};
    float accelSquaredSum = 0;
  };

  Window window;
  bool haveWindow = false;
  uint32_t windowIndex = 0;
  uint16_t stillWindows = 0;
  uint8_t movingWindows = 0;
  bool strongMotion = false;
  uint32_t candidateStartUs = 0;

  void closeWindow(uint32_t endUs);
  void breakContinuity();
};

#endif
