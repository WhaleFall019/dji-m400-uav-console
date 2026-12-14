#pragma once
#include <atomic>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace maicro {
// No disk I/O or waiting for the writer mutex on the flight-control thread.
class MotionTrace {
 public:
  static MotionTrace &Instance(){static MotionTrace value;return value;}
  static int64_t Now(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  // The shared TaskWorker is the single producer. A lock-free bounded ring
  // avoids dropping a sample merely because the disk writer is popping one.
  void Push(const std::string &id,const std::string &stage,int64_t stamp,const std::string &fields) noexcept {
    try {
      if(disabled_){++dropped_;return;}
      const auto head=head_.load(std::memory_order_relaxed),next=(head+1)%rows_.size();
      if(next==tail_.load(std::memory_order_acquire)){++dropped_;return;}
      rows_[head]={id,stage,stamp,fields};
      head_.store(next,std::memory_order_release);condition_.notify_one();
    } catch(...) {++dropped_;}
  }
  ~MotionTrace(){stopping_.store(true);condition_.notify_one();if(writer_.joinable())writer_.join();}
 private:
  struct Row {std::string id,stage;int64_t stamp;std::string fields;};
  std::mutex wakeup_;std::condition_variable condition_;std::array<Row,1024> rows_;
  std::atomic<size_t> head_{0},tail_{0};std::atomic<uint64_t> dropped_{0};std::atomic<bool> stopping_{false};
  bool disabled_=false;std::string directory_,boot_;std::thread writer_;
  MotionTrace() noexcept {
    try {
    const char *path=std::getenv("UAV_LOG_DIR");directory_=path?path:"/home/dji/box/workspace/m400/logs/runtime";
    std::ifstream in("/proc/sys/kernel/random/boot_id");std::getline(in,boot_);
    writer_=std::thread([this]{Run();});
    } catch(...) {disabled_=true;}
  }
  static void Append(const std::string &path,const std::string &line){
    const int fd=open(path.c_str(),O_WRONLY|O_CREAT|O_APPEND|O_CLOEXEC,0660);
    if(fd>=0){fchmod(fd,0660);const auto ignored=write(fd,line.data(),line.size());(void)ignored;close(fd);}
  }
  void Run() noexcept {
    for(;;) {
      const auto tail=tail_.load(std::memory_order_relaxed);
      if(tail==head_.load(std::memory_order_acquire)) {
        if(stopping_.load())return;
        std::unique_lock<std::mutex> lock(wakeup_);
        condition_.wait_for(lock,std::chrono::milliseconds(20),[this]{return stopping_.load()||tail_.load()!=head_.load();});
        continue;
      }
      Row row=std::move(rows_[tail]);tail_.store((tail+1)%rows_.size(),std::memory_order_release);
      try {
        std::time_t now=std::time(nullptr);std::tm utc{};gmtime_r(&now,&utc);std::ostringstream date,ts;
        date<<std::put_time(&utc,"%Y-%m-%d");ts<<std::put_time(&utc,"%Y-%m-%dT%H:%M:%SZ");
        std::ostringstream line;line<<"{\"schema\":1,\"stage\":\""<<row.stage<<"\",\"component\":\"native_motion\",\"build_id\":\"motion-control-v1\",\"ts\":\""<<ts.str()
          <<"\",\"boot_id\":\""<<boot_<<"\",\"pid\":"<<getpid()<<",\"trace_id\":\""<<row.id<<"\",\"native_goal_id\":\""<<row.id
          <<"\",\"mono_ns\":"<<row.stamp<<",\"recorded_mono_ns\":"<<Now()<<",\"log_queue_dropped\":"<<dropped_.load()<<row.fields<<"}\n";
        const auto data=line.str(),path=directory_+"/motion-control.jsonl";
        int fd=open((directory_+"/motion-control.lock").c_str(),O_CREAT|O_WRONLY|O_CLOEXEC,0660);
        if(fd<0)continue;
        if(flock(fd,LOCK_EX)==0) {
          struct stat st{};
          if(stat(path.c_str(),&st)==0 && st.st_size+data.size()>20*1024*1024) {
            for(int n=4;n>=1;--n){const auto from=n==1?path:path+"."+std::to_string(n-1);rename(from.c_str(),(path+"."+std::to_string(n)).c_str());}
          }
          Append(path,data);
          const auto dir=directory_+"/tasks/"+date.str();mkdir((directory_+"/tasks").c_str(),02770);mkdir(dir.c_str(),02770);
          const auto task=dir+"/"+row.id+".jsonl";
          if(stat(task.c_str(),&st)!=0||st.st_size+data.size()<=2*1024*1024)Append(task,data);
          flock(fd,LOCK_UN);
        }
        close(fd);
      } catch(...) {}
    }
  }
};
}
