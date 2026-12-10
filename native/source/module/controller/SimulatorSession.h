#pragma once
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <regex>
#include <string>

namespace maicro {
inline bool SimulatorSessionId(const std::string &value) {
  return !value.empty()&&value.size()<=96&&std::all_of(value.begin(),value.end(),[](unsigned char c){return std::isalnum(c)||c=='-'||c=='_';});
}
inline bool SimulatorSnapshotMatches(const std::string &body,const std::string &session,bool airborne) {
  if(body.find("\"ready\":true")==std::string::npos || body.find("\"aircraft\":\"pm440\"")==std::string::npos)return false;
  if(!session.empty() && (!SimulatorSessionId(session)||body.find("\"session_id\":\""+session+"\"")==std::string::npos))return false;
  if(airborne && body.find("\"flying\":true")==std::string::npos)return false;
  static const std::regex pattern("\\\"age_ms\\\"\\s*:\\s*([0-9]{1,6})[,}]");
  std::smatch age;
  return std::regex_search(body,age,pattern)&&std::stoi(age[1])<500;
}
inline bool SimulatorSessionLive(const std::string &session,bool airborne) {
  const int fd=socket(AF_INET,SOCK_STREAM|SOCK_CLOEXEC,0);
  if(fd<0)return false;
  struct Close{int fd;~Close(){close(fd);}}closeSocket{fd};
  const timeval timeout{0,150000};
  setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
  setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof(timeout));
  sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(18106);address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
  if(connect(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address)))return false;
  const std::string request="GET /state HTTP/1.1\r\nHost: 127.0.0.1:18106\r\nConnection: close\r\n\r\n";
  if(send(fd,request.data(),request.size(),MSG_NOSIGNAL)!=static_cast<ssize_t>(request.size()))return false;
  std::string response;char buffer[1024];ssize_t count;
  while((count=recv(fd,buffer,sizeof(buffer),0))>0){response.append(buffer,count);if(response.size()>8192)return false;}
  if(count<0||response.compare(0,12,"HTTP/1.1 200"))return false;
  const auto separator=response.find("\r\n\r\n");
  return separator!=std::string::npos&&SimulatorSnapshotMatches(response.substr(separator+4),session,airborne);
}
inline std::function<bool()> VisualExecutionGuard(bool simulation,const std::string &session) {
  struct Cache{std::mutex mutex;std::chrono::steady_clock::time_point checked{};bool allowed=false;};
  auto cache=std::make_shared<Cache>();
  return [cache,simulation,session]{
    std::lock_guard<std::mutex> lock(cache->mutex);const auto now=std::chrono::steady_clock::now();
    if(cache->checked==std::chrono::steady_clock::time_point{}||now-cache->checked>=std::chrono::milliseconds(100)){
      cache->allowed=simulation?SimulatorSessionLive(session,true):!SimulatorSessionLive("",false);cache->checked=now;
    }
    return cache->allowed;
  };
}
}
