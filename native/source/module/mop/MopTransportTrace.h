#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace maicro {
struct MopTransportTrace {
  static int64_t Now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static std::string Id(const std::string &json, const std::string &key) {
    std::smatch match;
    return std::regex_search(json, match, std::regex("\\\""+key+"\\\"\\s*:\\s*\\\"([a-f0-9]{32})\\\"")) ? match[1].str() : "";
  }
  int64_t received=Now(), httpStart=0, httpEnd=0, encodeStart=0, sendStart=0, sendEnd=0, firstFragment=0;
  std::string exchangeId,rpcId,requestTrace;
  explicit MopTransportTrace(uint64_t sequence) {
    std::ostringstream id;id<<std::hex<<std::setfill('0')<<std::setw(16)<<received<<std::setw(16)<<sequence;
    exchangeId=id.str();
  }
  std::string Metadata() const {
    std::ostringstream out;
    out<<"{\"exchange_id\":\""<<exchangeId<<"\",\"rpc_id\":\""<<rpcId
       <<"\",\"received_mono_ns\":"<<received<<",\"http_start_mono_ns\":"<<httpStart
       <<",\"http_end_mono_ns\":"<<httpEnd<<",\"encode_start_mono_ns\":"<<encodeStart<<"}";
    return out.str();
  }
  std::string AddMetadata(std::string reply) const {
    const auto end=reply.find_last_of('}');
    if(end!=std::string::npos)reply.insert(end,",\"_mop_trace\":"+Metadata());
    return reply;
  }
  void Finish(const std::string &reply, bool success, uint32_t bytes,
              const std::string &directory="/home/dji/box/workspace/m400/logs/runtime") const {
    try {
    // Logging failures never change the MOP reply or command processing.
    static const std::string boot=[] {std::ifstream in("/proc/sys/kernel/random/boot_id");std::string id;std::getline(in,id);return id;}();
    const auto wall=std::chrono::system_clock::now();
    const auto seconds=std::chrono::system_clock::to_time_t(wall);std::tm utc{};gmtime_r(&seconds,&utc);
    std::ostringstream timestamp,date;timestamp<<std::put_time(&utc,"%Y-%m-%dT%H:%M:%SZ");date<<std::put_time(&utc,"%Y-%m-%d");
    auto line=[&](const std::string &trace) {
      std::ostringstream out;out<<"{\"schema\":1,\"stage\":\"mop.exchange\",\"component\":\"native_mop\",\"build_id\":\"mop-delivery-v1\",\"ts\":\""<<timestamp.str()
        <<"\",\"boot_id\":\""<<boot<<"\",\"pid\":"<<getpid()<<",\"trace_id\":\""<<trace
        <<"\",\"exchange_id\":\""<<exchangeId<<"\",\"rpc_id\":\""<<rpcId
        <<"\",\"mono_ns\":"<<received<<",\"recorded_mono_ns\":"<<Now()
        <<",\"received_mono_ns\":"<<received<<",\"http_start_mono_ns\":"<<httpStart
        <<",\"http_end_mono_ns\":"<<httpEnd<<",\"send_start_mono_ns\":"<<sendStart
        <<",\"encode_start_mono_ns\":"<<encodeStart<<",\"first_fragment_mono_ns\":"<<firstFragment
        <<",\"send_end_mono_ns\":"<<sendEnd<<",\"bytes\":"<<bytes<<",\"send_success\":"<<(success?"true":"false")<<"}\n";
      return out.str();
    };
    auto append=[](const std::string &path,const std::string &data) {
      int fd=open(path.c_str(),O_WRONLY|O_CREAT|O_APPEND|O_CLOEXEC,0660);
      if(fd>=0){fchmod(fd,0660);const auto ignored=write(fd,data.data(),data.size());(void)ignored;close(fd);}
    };
    const std::string path=directory+"/mop-transport.jsonl";
    int lock=open((directory+"/mop-transport.lock").c_str(),O_CREAT|O_WRONLY|O_CLOEXEC,0660);
    if(lock>=0) {
      if(flock(lock,LOCK_EX)==0) {
        struct stat st{};
        if(stat(path.c_str(),&st)==0 && st.st_size>20*1024*1024) {
          for(int n=4;n>=1;--n){std::string from=n==1?path:path+"."+std::to_string(n-1);rename(from.c_str(),(path+"."+std::to_string(n)).c_str());}
        }
        append(path,line(exchangeId));flock(lock,LOCK_UN);
      }
      close(lock);
    }
    std::set<std::string> tasks;
    if(!requestTrace.empty())tasks.insert(requestTrace);
    std::smatch match;
    if(std::regex_search(reply,match,std::regex("\\\"trace_ids\\\"\\s*:\\s*\\[([^\\]]*)\\]"))) {
      const auto list=match[1].str();const std::regex ids("[a-f0-9]{32}");
      for(std::sregex_iterator i(list.begin(),list.end(),ids),end;i!=end;++i)tasks.insert(i->str());
    }
    const auto taskDirectory=directory+"/tasks/"+date.str();mkdir((directory+"/tasks").c_str(),02770);mkdir(taskDirectory.c_str(),02770);
    for(const auto &task:tasks) {
      const auto taskPath=taskDirectory+"/"+task+".jsonl";struct stat st{};
      if(stat(taskPath.c_str(),&st)!=0 || st.st_size<2*1024*1024)append(taskPath,line(task));
    }
    } catch(...) { /* Diagnostic failure must not disconnect the command channel. */ }
  }
};
}  // namespace maicro
