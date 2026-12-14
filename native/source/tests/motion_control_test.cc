#include "mop/MotionControl.h"
#include <cassert>
#include <iostream>
#include <deque>
using namespace maicro;
// Delayed first-order velocity response reproduces the relevant field failure:
// actual speed remains high while the slew-limited command is already braking.
void CheckLaggedStop(double target,double delay,double response,double gain) {
 MotionRamp ramp;ArrivalAxis arrival;double position=0,velocity=0,peakOvershoot=0,firstArrivalSpeed=-1;
 std::deque<double> commands(static_cast<size_t>(delay/.05)+1,0);
 int stable=0;bool finished=false,escaped=false;
 for(int n=0;n<1600;n++) {
  const double error=target-position;
  const bool inside=arrival.Update(error,.35,.55);
  if(inside && firstArrivalSpeed<0)firstArrivalSpeed=std::abs(velocity);
  if(firstArrivalSpeed>=0 && !inside)escaped=true;
  auto desired=inside?MotionVector{}:EndpointVelocity(error,0,ramp.command,velocity,0,true);
  const auto previous=ramp.command,command=ramp.Update(desired,.05);
  assert(std::abs(command.x-previous.x)<=.040001 && std::abs(command.x)<=2.00001);
  commands.push_back(command.x);const auto delayed=commands.front();commands.pop_front();
  velocity+=(gain*delayed-velocity)*std::min(1.0,.05/response);position+=velocity*.05;
  peakOvershoot=std::max(peakOvershoot,position-target);
  stable=inside && std::abs(command.x)<.05 && std::abs(velocity)<.2?stable+1:0;
  if(stable>=6){finished=true;break;}
 }
 std::cout<<"lagged_stop target="<<target<<" delay="<<delay<<" response="<<response<<" gain="<<gain
          <<" first_arrival_speed="<<firstArrivalSpeed<<" overshoot="<<peakOvershoot<<" escaped="<<escaped<<"\n";
 assert(finished && std::abs(target-position)<.55 && peakOvershoot<.35 && firstArrivalSpeed<1.0 && !escaped);
}
int main(){
 ArrivalAxis latch;assert(latch.Update(.34,.35,.55));assert(latch.Update(.5,.35,.55));assert(!latch.Update(.56,.35,.55));
 MotionRamp ramp;MotionVector target;target.x=2;target.y=2;target.z=1;
 for(int n=0;n<100;n++){auto old=ramp.command,cmd=ramp.Update(target,.05);assert(std::hypot(cmd.x-old.x,cmd.y-old.y)<=.040001);assert(cmd.z-old.z<=.025001);}
 // Input velocities passed by the controller must already respect the caps.
 auto far=ProportionalVelocity(6,8,2),near=ProportionalVelocity(.36,0,-.26);
 assert(std::abs(std::hypot(far.x,far.y)-2)<1e-8 && far.z==1);assert(near.x<.37 && near.z<0 && near.z>-.27);
 for(double side:{.5,2.,10.}) {
  std::vector<MotionVector> legs(4);legs[0].x=side;legs[1].y=-side;legs[2].x=-side;legs[3].y=side;
  assert(IsContinuousSquare(legs));SquareTrajectory path(legs,0);MotionRamp control;ArrivalAxis arrival;
  double x=0,y=0,minCorner=10;size_t old=0;bool finished=false;
  for(int n=0;n<4000;n++) {
   double error=0;auto desired=path.Target(x,y,error);
   if(path.index!=old){minCorner=std::min(minCorner,std::hypot(control.command.x,control.command.y));old=path.index;}
   if(path.index==3 && arrival.Update(error,.35,.55))desired=MotionVector{};
   auto command=control.Update(desired,.05);x+=command.x*.05;y+=command.y*.05;
   assert(std::hypot(command.x,command.y)<=2.00001);
   if(path.index==3 && arrival.inside && std::hypot(command.x,command.y)<.05){finished=true;break;}
  }
  std::cout<<"square "<<side<<" final="<<std::hypot(x,y)<<" min_corner_speed="<<minCorner<<" finished="<<finished<<"\n";
  assert(finished && std::hypot(x,y)<.56 && minCorner>.05);
 }
 for(double target:{.5,2.,10.})for(double delay:{0.,.2,.6})for(double response:{.2,.5})
  CheckLaggedStop(target,delay,response,1.08);
 std::cout<<"PASS acceleration bounds, proportional braking, hysteresis, continuous square geometry\n";
}
