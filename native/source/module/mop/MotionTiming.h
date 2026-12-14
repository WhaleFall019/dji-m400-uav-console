#pragma once
#include <cstdint>
#include <cmath>

namespace maicro {
// Diagnostic only. Stale/repeated samples never advance the confirmation window.
struct MotionObservation {
  int64_t lastSample=0,candidate=0,first=0;
  int64_t Update(double speed,int64_t sample,double threshold) {
    if(first || sample<=lastSample)return first;
    if(lastSample && sample-lastSample>600000000)candidate=0;
    lastSample=sample;
    if(!std::isfinite(speed) || speed<threshold){candidate=0;return 0;}
    if(!candidate)candidate=sample;
    if(sample-candidate>=150000000)first=candidate;
    return first;
  }
};
}
