#include "mop/VerticalProgress.h"
#include <cassert>
#include <fstream>
#include <iostream>
using namespace maicro;
int main(int argc,char **argv){
 assert(InitialVerticalCommand(.16,-1.3)==0);assert(InitialVerticalCommand(-.16,1.3)==0);
 assert(InitialVerticalCommand(.16,1.3)==.16);assert(InitialVerticalCommand(-3,-1.3)==-1);
 for(int n=1;n<argc;++n){
  std::ifstream in(argv[n]);int64_t stamp=0,first=0;double error=0,command=0;int arrived=0;VerticalProgress guard;bool aborted=false;
  while(in>>stamp>>error>>command>>arrived){if(!first)first=stamp;if(guard.Update(error,command,stamp,arrived)){
    const double seconds=(stamp-first)/1e9;assert(seconds<6 && seconds>=3);std::cout<<"Saved flight "<<n<<" exits after "<<seconds<<" s\n";aborted=true;break;}}
  assert(aborted);
 }
 VerticalProgress healthy;
 for(int n=0;n<100;n++)assert(!healthy.Update(-2+n*.02,-.5,1000000000LL+n*50000000LL,false));
 healthy.Reset();for(int n=0;n<100;n++)assert(!healthy.Update(.24,0,1000000000LL+n*50000000LL,true));
 std::cout<<"PASS stalled saved flights, healthy progress, arrival and direction handoff\n";
}
