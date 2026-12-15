#ifndef WALK_ESTIMATOR_H
#define WALK_ESTIMATOR_H
#include <stdint.h>
#include <math.h>

// Incremental inertial integration between externally selected stance anchors.
class WalkEstimator {
public:
  struct Vector {
    float x, y, z;
    Vector operator+(Vector b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vector operator-(Vector b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vector operator*(float s) const { return {x*s,y*s,z*s}; }
    float dot(Vector b) const { return x*b.x+y*b.y+z*b.z; }
    Vector cross(Vector b) const { return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x}; }
    float length() const { return sqrtf(dot(*this)); }
  };

  struct Stride {
    uint32_t durationUs;
    Vector displacementM;
    Vector velocityResidualMps;
  };

  // Use the mean reported acceleration and gyro from the stationary lead-in.
  void begin(uint32_t startUs, Vector restingAccelG, Vector gyroBiasDps) {
    rest = restingAccelG;
    bias = gyroBiasDps;
    attitude = {1,{0,0,0}};
    gyroTime = startUs;
    hasGyro = false;
    resetInterval(startUs);
  }

  // Feed samples in order. Close an interval before feeding samples at or
  // beyond its end anchor. Attitude carries over across interval boundaries.
  void sample(uint32_t timeUs, Vector gyroDps, Vector accelG) {
    Vector rate = gyroDps - bias;
    rate.z = -rate.z; // Match the established USFSMAX walking-axis convention.
    const float gyroDt = (timeUs-gyroTime)*1.0e-6f;
    const Vector delta = (hasGyro ? (rate+previousGyro)*0.5f : rate)
                       * (0.00872664626f*gyroDt);
    Quaternion next = {attitude.w-attitude.v.dot(delta),
                       attitude.v+delta*attitude.w+attitude.v.cross(delta)};
    const float invNorm = 1.0f/sqrtf(next.w*next.w+next.v.dot(next.v));
    attitude = {next.w*invNorm,next.v*invNorm};
    previousGyro = rate;
    gyroTime = timeUs;
    hasGyro = true;

    const Vector twiceCross = attitude.v.cross(accelG)*2.0f;
    const Vector rotated = accelG+twiceCross*attitude.w+attitude.v.cross(twiceCross);
    const Vector linear = (rotated-rest)*9.80665f;
    advance(timeUs, hasAccel ? (linear+previousAccel)*0.5f : linear);
    previousAccel = linear;
    hasAccel = true;
  }

  // Extrapolate the last sample to the anchor, then apply the linear
  // velocity ramp. The pre-correction residual remains available for logging.
  bool closeStride(uint32_t endUs, Stride &stride) {
    const uint32_t durationUs = endUs - intervalStart;
    if (!hasAccel || !durationUs || (endUs-lastAccelTime)>durationUs) return false;
    advance(endUs, previousAccel);
    stride = {durationUs,position-velocity*(durationUs*0.5e-6f),velocity};
    resetInterval(endUs);
    return true;
  }

private:
  struct Quaternion { float w; Vector v; };
  Quaternion attitude;
  Vector rest, bias, previousGyro, previousAccel, position, velocity;
  uint32_t gyroTime, intervalStart, lastAccelTime;
  bool hasGyro, hasAccel;

  void resetInterval(uint32_t timeUs) {
    intervalStart = lastAccelTime = timeUs;
    position = velocity = {0,0,0};
    hasAccel = false;
  }

  void advance(uint32_t timeUs, Vector acceleration) {
    const float dt = (timeUs-lastAccelTime)*1.0e-6f;
    const Vector dv = acceleration*dt;
    position = position+(velocity+dv*0.5f)*dt;
    velocity = velocity+dv;
    lastAccelTime = timeUs;
  }
};
#endif
