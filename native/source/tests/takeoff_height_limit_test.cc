#include "mop/TakeoffHeightLimit.h"
#include "mop/MotionControl.h"
#include <cassert>
#include <deque>
#include <fstream>
#include <iostream>
using namespace maicro;
int main(int argc,char **argv) {
 TakeoffHeightLimit limit(100,105);
 assert(!limit.Update(101.2,.2,true));
 assert(limit.Update(104,1,true));
 assert(!limit.Exceeded());limit.Update(106.3,0,true);assert(limit.Exceeded());
 TakeoffHeightLimit unknown(0,5);assert(!unknown.Update(4.5,9,false));assert(unknown.Update(4.95,0,false));
 // An autonomous controller which continues to 6.3 m must be interrupted
 // before 5 m; a rejected/ignored brake must be classified as exceeded.
 for(bool accepts:{false,true}) {
  TakeoffHeightLimit ceiling(0,5);double altitude=0,up=1,first=-1;
  for(int n=0;n<200;n++) {
   const bool brake=ceiling.Update(altitude,up,true);
   if(brake&&first<0)first=altitude;
   if(brake&&accepts)up=std::max(0.0,up-.5*.05);
   altitude+=up*.05;
   if(up==0 || altitude>=6.3)break;
  }
  ceiling.Update(altitude,up,true);
  assert(first>0 && first<5);
  assert(accepts ? altitude<=5.2 && !ceiling.Exceeded() : ceiling.Exceeded());
  std::cout<<"auto_ceiling brake_accepted="<<accepts<<" trigger="<<first<<" final="<<altitude<<"\n";
 }
 for(double distance:{.5,1.,3.14733777,8.})for(double sign:{-1.,1.})for(double delay:{0.,.2,.6}) {
  MotionRamp ramp;ArrivalAxis arrival;double position=0,velocity=sign*.126,peak=0;int stable=0;bool finished=false;
  ramp.command.z=velocity;std::deque<double> commands(static_cast<size_t>(delay/.05)+1,velocity);
  for(int n=0;n<1600;n++) {
   const double error=sign*distance-position;const bool inside=arrival.Update(error,.25,.4);
   MotionVector desired;desired.z=inside?0:VerticalEndpointVelocity(error,ramp.command.z,velocity,true);
   const auto before=ramp.command,command=ramp.Update(desired,.05);
   assert(std::abs(command.z)<=1.00001 && std::abs(command.z-before.z)<=.025001);
   commands.push_back(command.z);const auto delayed=commands.front();commands.pop_front();
   velocity+=(1.08*delayed-velocity)*.05/.4;position+=velocity*.05;
   peak=std::max(peak,sign*position-distance);
   stable=inside && std::abs(command.z)<.05 && std::abs(velocity)<.15?stable+1:0;
   if(stable>=6){finished=true;break;}
  }
  assert(finished && peak<.25 && std::abs(sign*distance-position)<.4);
 }
 // Optional saved-flight samples: origin,target on first line, altitude/up/fresh thereafter.
 for(int i=1;i<argc;i++) {
  std::ifstream in(argv[i]);double origin=0,target=0,altitude=0,up=0;int fresh=0;assert(in>>origin>>target);
  TakeoffHeightLimit replay(origin,target);double first=-1;
  while(in>>altitude>>up>>fresh)if(replay.Update(altitude,up,fresh) && first<0)first=altitude-origin;
  assert(first>0 && first<target-origin);
  std::cout<<"saved_flight "<<argv[i]<<" would_brake_at_relative_m="<<first<<"\n";
 }
 std::cout<<"PASS takeoff ceiling, rejected brake detection, 24 delayed vertical endpoint cases\n";
}
