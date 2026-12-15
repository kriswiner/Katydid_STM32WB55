#ifndef STRIDE_STREAM_H
#define STRIDE_STREAM_H
#include <stdint.h>
#include <math.h>
#include "WalkEstimator.h"

// Replay a bounded look-ahead window. The five-second delay lets the same
// stationary-stop decision establish the last anchor before strides are sealed.
class StrideStream {
public:
  using V = WalkEstimator::Vector;
  struct Sample { uint32_t us; int16_t g[3], a[3]; };
  struct Result { uint32_t startUs, endUs; V displacement, residual; };
  using Sink = bool (*)(const Result&);
  static constexpr uint32_t lagUs = 5260000;
  V up{0,0,1};

  void add(const Sample &s, float gs, float as) {
    ring[count++ % capacity] = s;
    if (s.us >= 2000000 && s.us < 5000000) {
      gyroSum = gyroSum + vector(s.g, gs);
      accelSum = accelSum + vector(s.a, as);
      ++baselineCount;
    }
  }

  bool process(uint32_t motion, uint32_t limit, bool finish, bool stationary,
               float gs, float as, Sink sink) {
    if (!motion) return true;
    if (!begun) {
      if (!baselineCount) return false;
      bias = gyroSum*(1.0f/baselineCount);
      rest = accelSum*(1.0f/baselineCount);
      if (rest.length() < 0.5f) return false;
      up = rest*(1.0f/rest.length());
      anchor.us = motion-100000;
      center = motion;
      lastTime = anchor.us;
      cursor = window = count > capacity ? count-capacity : 0;
      while (cursor < count && at(cursor).us < anchor.us) ++cursor;
      begun = true;
    }
    if (cursor < (count > capacity ? count-capacity : 0)) return false;
    while (center <= limit) {
      integrateBefore(center, gs, as);
      const Checkpoint point = checkpoint(center, gs, as);
      if (groupCount && center-lastGood > 60000 && !closeGroup(finish, limit, sink, stationary))
        return false;

      const uint32_t low = center-50000;
      const uint32_t oldest = count > capacity ? count-capacity : 0;
      if (window < oldest) window = oldest;
      if (window == oldest && at(window).us > low) return false;
      while (window < count && at(window).us < low) ++window;
      V sum{0,0,0};
      float acc2 = 0, gyro2 = 0;
      uint32_t i = window;
      for (; i < count && at(i).us < center+50000; ++i) {
        const V a = vector(at(i).a, as), g = vector(at(i).g, gs)-bias;
        sum = sum+a;
        acc2 += a.dot(a);
        gyro2 += g.dot(g);
      }
      const uint32_t n = i-window;
      if (n >= 50) {
        const V mean = sum*(1.0f/n);
        const float variance = fmaxf(0,acc2/n-mean.dot(mean));
        if (gyro2/n < 144 && variance < 0.0009f && fabsf(mean.length()-1)<0.04f) {
          const float score = gyro2/n/144 + variance/0.0009f;
          if (!groupCount) {
            groupFirst = center;
            bestScore = earlyScore = 1.0e9f;
          }
          if (score < bestScore) { best = point; bestScore = score; }
          if (center-groupFirst <= 200000 && score < earlyScore) {
            early = point;
            earlyScore = score;
          }
          ++groupCount;
          lastGood = center;
        }
      }
      center += 20000;
    }
    if (!finish) { integrateBefore(limit, gs, as); return true; }
    if (!closeGroup(true, limit, sink, stationary)) return false;
    if (!stationary || limit <= anchor.us) return true;
    integrateBefore(limit, gs, as);
    return emit(checkpoint(limit, gs, as), sink);
  }

private:
  // 5.5 s at the configured ~863 Hz, with headroom for clock and rate variation.
  static constexpr uint32_t capacity = 5600;
  Sample ring[capacity];
  struct D {
    double x,y,z;
    D operator+(D b) const { return {x+b.x,y+b.y,z+b.z}; }
    D operator-(D b) const { return {x-b.x,y-b.y,z-b.z}; }
    D operator*(double s) const { return {x*s,y*s,z*s}; }
    V narrow() const { return {float(x),float(y),float(z)}; }
  };
  struct Checkpoint {
    uint32_t us;
    D p, v, initialDv, initialDp;
  };
  uint32_t count=0, cursor=0, window=0, center=0, baselineCount=0;
  uint32_t lastTime=0, lastGood=0, groupFirst=0, groupCount=0;
  bool begun=false, haveSample=false;
  V gyroSum{},accelSum{},bias{},rest{},previousGyro{},previousAccel{},q{};
  float qw=1, bestScore=0, earlyScore=0;
  D position{},velocity{};
  Checkpoint anchor{},best{},early{};

  const Sample &at(uint32_t i) const { return ring[i % capacity]; }
  static V vector(const int16_t *v, float scale) {
    return {v[0]*scale,v[1]*scale,v[2]*scale};
  }
  static D wide(V v) { return {v.x,v.y,v.z}; }

  // Rotate acceleration with the same gyro integration and USFSMAX Z sign
  // as the Python replay. Position and velocity prefixes use double precision.
  V acceleration(const Sample &s, float gs, float as, V &nextQ, float &nextW) const {
    V rate=vector(s.g,gs)-bias;
    rate.z=-rate.z;
    const V delta=(haveSample ? (rate+previousGyro)*0.5f : rate) *
                  ((s.us-lastTime)*0.00872664626e-6f);
    nextQ=q+delta*qw+q.cross(delta);
    nextW=qw-q.dot(delta);
    const float inv=1.0f/sqrtf(nextW*nextW+nextQ.dot(nextQ));
    nextW*=inv;
    nextQ=nextQ*inv;
    const V a=vector(s.a,as), cross=nextQ.cross(a)*2;
    return (a+cross*nextW+nextQ.cross(cross)-rest)*9.80665f;
  }

  void integrateBefore(uint32_t t, float gs, float as) {
    while (cursor < count && at(cursor).us < t) {
      const Sample &s=at(cursor++);
      V nextQ;
      float nextW;
      const V a=acceleration(s,gs,as,nextQ,nextW);
      const double dt=(s.us-lastTime)*1.0e-6;
      const D dv=wide(haveSample ? (previousAccel+a)*0.5f : a)*dt;
      position=position+(velocity+dv*0.5)*dt;
      velocity=velocity+dv;
      q=nextQ;
      qw=nextW;
      previousAccel=a;
      previousGyro=vector(s.g,gs)-bias;
      previousGyro.z=-previousGyro.z;
      lastTime=s.us;
      haveSample=true;
    }
  }

  // End the prefix by holding the last sample to the anchor. For the next
  // interval, save the small first-sample correction needed to reproduce
  // the replay's convention of using the first new sample back to the anchor.
  Checkpoint checkpoint(uint32_t t, float gs, float as) const {
    const double before=(t-lastTime)*1.0e-6;
    const D dv=wide(previousAccel)*before;
    Checkpoint out{t,position+(velocity+dv*0.5)*before,velocity+dv,{},{}};
    if (cursor < count && haveSample) {
      V nextQ;
      float nextW;
      const V a=acceleration(at(cursor),gs,as,nextQ,nextW);
      const double after=(at(cursor).us-t)*1.0e-6;
      // Difference between resetting at the anchor and integrating across it.
      const D diff=wide(a-previousAccel)*0.5;
      out.initialDv=diff*(after-before);
      out.initialDp=diff*(-0.5*(after*after+before*before));
    }
    return out;
  }

  bool closeGroup(bool final, uint32_t end, Sink sink, bool stationary=false) {
    if (groupCount >= 3) {
      const Checkpoint &p=final && lastGood+200000>end ? early : best;
      if (p.us-anchor.us>400000 && (!stationary || p.us+200000<end))
        if (!emit(p,sink)) return false;
    }
    groupCount=0;
    return true;
  }

  bool emit(const Checkpoint &p, Sink sink) {
    const double t=(p.us-anchor.us)*1.0e-6;
    const D residual=p.v-anchor.v+anchor.initialDv;
    const D raw=p.p-anchor.p-anchor.v*t+
                anchor.initialDv*t+anchor.initialDp;
    const Result result{anchor.us,p.us,(raw-residual*(0.5*t)).narrow(),
                        residual.narrow()};
    if (!sink(result)) return false;
    anchor=p;
    return true;
  }
};
#endif

