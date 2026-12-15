#include "WalkDetector.h"

using namespace WalkSettings;


// Cancel a continuous-still or initial-motion interval if sampling is
// incomplete. Never interpret missing measurements as stationary data.
void WalkDetector::breakContinuity()
{
  stillWindows = 0;
  movingWindows = 0;
  strongMotion = false;
}


// Finish a 100 ms window and advance the capture phase only when its
// measurements are valid. Feet can be stationary briefly between steps;
// the longer five-second termination dwell is intentionally separate.
void WalkDetector::closeWindow(uint32_t endUs)
{
  if (window.damaged || window.samples < minSamplesPerWindow)
  {
    ++invalidWindows;
    breakContinuity();
    return;
  }

  const float inverseCount = 1.0f / window.samples;
  const float gyroMeanSquared = window.gyroSquaredSum * inverseCount;
  float accelMeanSquared = 0;
  for (uint8_t axis = 0; axis < 3; ++axis)
  {
    const float mean = window.accelSum[axis] * inverseCount;
    accelMeanSquared += mean * mean;
  }
  float accelVariance = window.accelSquaredSum * inverseCount - accelMeanSquared;
  if (accelVariance < 0) accelVariance = 0; // Roundoff in stationary windows.
  const float gravityMin = 1.0f - quietGravityToleranceG;
  const float gravityMax = 1.0f + quietGravityToleranceG;
  const bool gravityOK = accelMeanSquared >= gravityMin * gravityMin &&
                         accelMeanSquared <= gravityMax * gravityMax;
  const bool quiet = gyroMeanSquared <= quietGyroRmsDps * quietGyroRmsDps &&
      window.gyroPeakSquared <= quietGyroPeakDps * quietGyroPeakDps &&
      accelVariance <= quietAccelRmsG * quietAccelRmsG && gravityOK;
  const bool strong = window.gyroPeakSquared >= startGyroPeakDps * startGyroPeakDps ||
      accelVariance >= startAccelRmsG * startAccelRmsG || !gravityOK;

  if (phase == WalkPhase::Baseline)
  {
    stillWindows = quiet ? stillWindows + 1 : 0;
    if ((uint32_t)stillWindows * windowUs >= baselineStillUs)
    {
      baselineEndUs = endUs;
      phase = WalkPhase::AwaitingMotion;
      breakContinuity();
    }
  }
  else if (phase == WalkPhase::AwaitingMotion)
  {
    if (quiet)
    {
      movingWindows = 0;
      strongMotion = false;
    }
    else
    {
      if (!movingWindows) candidateStartUs = endUs - windowUs;
      if (movingWindows < startMotionWindows) ++movingWindows;
      strongMotion |= strong;
      if (movingWindows >= startMotionWindows && strongMotion)
      {
        motionStartUs = candidateStartUs;
        phase = WalkPhase::Walking;
        stillWindows = 0;
      }
    }
  }
  else
  {
    stillWindows = quiet ? stillWindows + 1 : 0;
    if ((uint32_t)stillWindows * windowUs >= stopStillUs)
    {
      finalRestStartUs = endUs - stopStillUs;
      stopped = true;
    }
  }
}


// Use native full-rate samples with inexpensive squared statistics.
// No I2C, serial calls, waiting, or dynamic allocation occur here.
void WalkDetector::observe(uint32_t timestampUs, bool valid, const int16_t gyro[3],
                           const int16_t accel[3], float gyroScale, float accelScale,
                           const float gyroBias[3])
{
  if (stopped) return;
  const uint32_t index = timestampUs / windowUs;
  if (!haveWindow)
  {
    haveWindow = true;
    windowIndex = index;
    if (index) invalidWindows += index;
  }
  else if (index != windowIndex)
  {
    closeWindow((windowIndex + 1) * windowUs);
    if (stopped) return;
    if (index > windowIndex + 1)
    {
      invalidWindows += index - windowIndex - 1;
      breakContinuity();
    }
    window = Window{};
    windowIndex = index;
  }

  if (!valid)
  {
    window.damaged = true;
    return;
  }

  ++window.samples;
  float gyroSquared = 0;
  for (uint8_t axis = 0; axis < 3; ++axis)
  {
    const float rate = gyro[axis] * gyroScale - gyroBias[axis];
    const float acceleration = accel[axis] * accelScale;
    gyroSquared += rate * rate;
    window.accelSum[axis] += acceleration;
    window.accelSquaredSum += acceleration * acceleration;
  }
  window.gyroSquaredSum += gyroSquared;
  if (gyroSquared > window.gyroPeakSquared) window.gyroPeakSquared = gyroSquared;
}
