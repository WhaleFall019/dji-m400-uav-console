#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace maicro {
struct MotionVector {double x=0,y=0,z=0,yaw=0;};
constexpr double kHorizontalSpeed=2.0,kVerticalSpeed=1.0;
constexpr double kHorizontalAcceleration=0.8,kVerticalAcceleration=0.5,kYawAcceleration=30.0;
// Reserve distance for the aircraft's velocity response, in addition to the
// command ramp. Saved flights were still moving at 1.5-1.6 m/s on arrival.
constexpr double kHorizontalBrakeAcceleration=0.6,kHorizontalResponseSeconds=0.8;
constexpr double kHorizontalStopMargin=0.12;
constexpr double kVerticalBrakeAcceleration=.4,kVerticalResponseSeconds=.6,kVerticalStopMargin=.08;
inline double MotionClamp(double value,double cap){return std::max(-cap,std::min(cap,value));}
inline double Approach(double current,double target,double change){return current+MotionClamp(target-current,change);}

// A wider exit radius prevents small position noise from restarting a stopped
// axis. The other requested axes can continue to converge independently.
struct ArrivalAxis {
  bool inside=false;
  bool Update(double error,double enter,double leave){
    if(inside){if(std::abs(error)>leave)inside=false;}
    else if(std::abs(error)<=enter)inside=true;
    return inside;
  }
};

inline double HorizontalStopDistance(double speed) {
  speed=std::max(0.0,speed);
  return speed*kHorizontalResponseSeconds+speed*speed/(2*kHorizontalBrakeAcceleration);
}

inline double EndpointSpeed(double distance) {
  const double remaining=std::max(0.0,distance-kHorizontalStopMargin);
  const double reserve=kHorizontalBrakeAcceleration*kHorizontalResponseSeconds;
  // Solve d = v * response_time + v^2 / (2 * braking_acceleration).
  return std::min({kHorizontalSpeed,distance,
                   std::sqrt(reserve*reserve+2*kHorizontalBrakeAcceleration*remaining)-reserve});
}

inline MotionVector ProportionalVelocity(double north,double east,double up) {
  MotionVector out;const double horizontal=std::hypot(north,east);
  if(horizontal>0) {
    const double speed=EndpointSpeed(horizontal);
    out.x=north/horizontal*speed;out.y=east/horizontal*speed;
  }
  if(up!=0) {
    const double reserve=kVerticalBrakeAcceleration*kVerticalResponseSeconds;
    const double remaining=std::max(0.0,std::abs(up)-kVerticalStopMargin);
    const double cap=std::sqrt(reserve*reserve+2*kVerticalBrakeAcceleration*remaining)-reserve;
    out.z=std::copysign(std::min({kVerticalSpeed,std::abs(up),cap}),up);
  }
  return out;
}

inline double VerticalEndpointVelocity(double error,double command,double actual,bool velocityFresh) {
  const double base=ProportionalVelocity(0,0,error).z;
  if(!velocityFresh || error==0)return base;
  const double sign=std::copysign(1.0,error);
  const double lag=std::max(0.0,(actual-command)*sign);
  return sign*std::max(0.0,std::abs(base)-.5*lag);
}

inline MotionVector EndpointVelocity(double north,double east,const MotionVector &command,
                                     double actualNorth,double actualEast,bool velocityFresh) {
  auto out=ProportionalVelocity(north,east,0);
  const double distance=std::hypot(north,east);
  if(velocityFresh && distance>1e-6) {
    const double nx=north/distance,ny=east/distance;
    const double actualClosing=actualNorth*nx+actualEast*ny;
    const double commandClosing=command.x*nx+command.y*ny;
    // Measured speed above the decelerating command means the aircraft is
    // lagging. Add damping without commanding a reversal before the target.
    const double speed=std::max(0.0,EndpointSpeed(distance)-0.5*std::max(0.0,actualClosing-commandClosing));
    out.x=nx*speed;out.y=ny*speed;
  }
  return out;
}

struct MotionRamp {
  MotionVector command;
  MotionVector Update(const MotionVector &target,double elapsed){
    // Never turn a delayed cycle into a large step in commanded velocity.
    const double dt=std::max(0.001,std::min(elapsed,0.1));
    double x=target.x-command.x,y=target.y-command.y,change=std::hypot(x,y);
    const double cap=kHorizontalAcceleration*dt;
    if(change>cap){x*=cap/change;y*=cap/change;}
    command.x+=x;command.y+=y;
    command.z=Approach(command.z,target.z,kVerticalAcceleration*dt);
    command.yaw=Approach(command.yaw,target.yaw,kYawAcceleration*dt);
    return command;
  }
};

inline bool IsContinuousSquare(const std::vector<MotionVector> &legs) {
  if(legs.size()!=4)return false;
  double sumX=0,sumY=0;const double side=std::hypot(legs[0].x,legs[0].y);
  if(!std::isfinite(side)||side<0.5||side>10)return false;
  double turn=0;
  for(size_t i=0;i<legs.size();++i) {
    const auto &a=legs[i],&b=legs[(i+1)%legs.size()];
    if(!std::isfinite(a.x)||!std::isfinite(a.y)||!std::isfinite(a.z)||a.z!=0 ||
       std::abs(std::hypot(a.x,a.y)-side)>1e-6 || std::abs(a.x*b.x+a.y*b.y)>1e-6)return false;
    const double cross=a.x*b.y-a.y*b.x;
    if(i && cross*turn<=0)return false;
    turn=cross;sumX+=a.x;sumY+=a.y;
  }
  return std::hypot(sumX,sumY)<1e-6;
}

// State is kept for the entire closed path. Crossing an intermediate waypoint
// changes only the steering target; it neither sends zero nor changes authority.
struct SquareTrajectory {
  std::vector<MotionVector> points;
  size_t index=0;
  double radius=0.4,lookahead=0.6,cornerSpeed=0.56;
  explicit SquareTrajectory(const std::vector<MotionVector> &legs,double yawRadians) {
    MotionVector p;
    if(!legs.empty()) {
      radius=std::min(0.4,std::hypot(legs[0].x,legs[0].y)*0.2);
      lookahead=radius*1.5;cornerSpeed=std::min(0.6,std::sqrt(kHorizontalAcceleration*radius));
    }
    for(const auto &leg:legs) {
      p.x+=leg.x*std::cos(yawRadians)+leg.y*std::sin(yawRadians);
      p.y+=leg.x*std::sin(yawRadians)-leg.y*std::cos(yawRadians);
      points.push_back(p);
    }
  }
  MotionVector Target(double north,double east,double &distance) {
    auto p=points[index];distance=std::hypot(p.x-north,p.y-east);
    if(index+1<points.size() && distance<=radius){++index;p=points[index];distance=std::hypot(p.x-north,p.y-east);}
    if(index+1==points.size())return ProportionalVelocity(p.x-north,p.y-east,0);
    const auto next=points[index+1];const double length=std::hypot(next.x-p.x,next.y-p.y);
    MotionVector steering=p;
    if(distance<lookahead && length>0) {
      steering.x+=(next.x-p.x)/length*(lookahead-distance);
      steering.y+=(next.y-p.y)/length*(lookahead-distance);
    }
    const double dx=steering.x-north,dy=steering.y-east,magnitude=std::hypot(dx,dy);
    const double speed=std::min(kHorizontalSpeed,std::sqrt(cornerSpeed*cornerSpeed+
                                      2*kHorizontalAcceleration*std::max(0.0,distance-radius)));
    MotionVector out;
    if(magnitude>0){out.x=dx/magnitude*speed;out.y=dy/magnitude*speed;}
    return out;
  }
};
}
