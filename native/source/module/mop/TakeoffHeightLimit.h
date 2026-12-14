#pragma once
#include <algorithm>
#include <cmath>

namespace maicro {
// Bound the autonomous phase before the normal vertical controller takes over.
// A successful brake API return alone is not proof that the ceiling was held.
struct TakeoffHeightLimit {
  double origin=0,target=0,peak=0;
  bool triggered=false;
  explicit TakeoffHeightLimit(double from,double to):origin(from),target(to),peak(from){}
  double Lead(double up,bool velocityFresh) const {
    const double speed=velocityFresh?std::max(0.0,up):0.0;
    return .1+.5*speed+speed*speed/(2*.5);
  }
  bool Update(double altitude,double up,bool velocityFresh) {
    if(!std::isfinite(altitude))return triggered;
    peak=std::max(peak,altitude);
    const double minimumRise=std::min(.5,(target-origin)*.5);
    if(altitude>=origin+minimumRise && altitude+Lead(up,velocityFresh)>=target)triggered=true;
    return triggered;
  }
  bool Exceeded() const {return peak>target+.5;}
};
}
