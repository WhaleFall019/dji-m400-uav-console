#pragma once
#include <cmath>
#include <cstdint>

namespace maicro {
// An accepted joystick packet is not proof of motion. Only continue a pure
// vertical correction while measured error is making bounded-time progress.
struct VerticalProgress {
  int64_t since=0;
  double anchorError=0,bestError=0;
  void Reset(){since=0;anchorError=bestError=0;}
  bool Update(double error,double command,int64_t stamp,bool arrived){
    if(arrived || !std::isfinite(error)||!std::isfinite(command)||std::abs(error)<=.25 ||
       std::abs(command)<.3 || error*command<=0){Reset();return false;}
    const double current=std::abs(error);
    if(!since || stamp<since){since=stamp;anchorError=bestError=current;return false;}
    bestError=std::fmin(bestError,current);
    if(anchorError-bestError>=.08){since=stamp;anchorError=bestError;return false;}
    return stamp-since>=3000000000LL;
  }
};
// Transfer from auto-takeoff can still have residual upward velocity. A new
// downward correction must start in its requested direction, not seed an
// initial upward joystick command from that old flight phase.
inline double InitialVerticalCommand(double measured,double requestedDelta){
  if(!std::isfinite(measured)||!std::isfinite(requestedDelta)||measured*requestedDelta<=0)return 0;
  return std::fmax(-1.0,std::fmin(1.0,measured));
}
}
