#include "mop/UavStatusMop.h"
#include "mop/MopTransportTrace.h"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <string>

#include "dji_error.h"

namespace maicro {
namespace {
constexpr uint16_t kChannel = 8896;
constexpr auto kOk = DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
constexpr char kStatusRequest[] = "GET /api/m4e/status HTTP/1.0\r\n"
                                 "Host: 127.0.0.1:18104\r\nConnection: close\r\n\r\n";
constexpr char kUnavailable[] = "{\"error\":\"console_unavailable\"}\n";

std::string ReadLocalStatus(const std::string &rpc, const MopTransportTrace &trace) {
  const int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) return kUnavailable;
  struct Socket {
    int fd;
    ~Socket() { close(fd); }
  } socketOwner{fd};
  const timeval timeout{2, 0};
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(18104);
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) return kUnavailable;
  const std::string request = rpc.empty() ? kStatusRequest :
      "POST /api/m400/radio HTTP/1.0\r\nHost: 127.0.0.1:18104\r\n"
      "Origin: http://127.0.0.1:18104\r\nContent-Type: application/json\r\n"
      "X-UAV-Exchange: " + trace.exchangeId + "\r\nX-UAV-RPC: " + trace.rpcId + "\r\n"
      "Connection: close\r\nContent-Length: " + std::to_string(rpc.size()) + "\r\n\r\n" + rpc;
  size_t offset = 0;
  while (offset < request.size()) {
    const auto sent = send(fd, request.data() + offset, request.size() - offset, MSG_NOSIGNAL);
    if (sent <= 0) return kUnavailable;
    offset += static_cast<size_t>(sent);
  }

  std::string response;
  char buffer[1024];
  for (;;) {
    const ssize_t length = recv(fd, buffer, sizeof(buffer), 0);
    if (length < 0) return kUnavailable;
    if (length == 0) break;
    response.append(buffer, static_cast<size_t>(length));
    if (response.size() > 32768) return kUnavailable;
  }
  const auto header = response.find("\r\n\r\n");
  if (response.compare(0, 12, "HTTP/1.0 200") != 0 || header == std::string::npos)
    return kUnavailable;
  const std::string body = response.substr(header + 4);
  if (body.empty() || body.front() != '{' || body.back() != '}' ||
      body.find('\n') != std::string::npos) return kUnavailable;
  return body + "\n";
}
}  // namespace

bool UavStatusMop::Start() {
  std::lock_guard<std::mutex> lock(handles_);
  if (running_) return true;
  if (DjiMopChannel_Create(&listener_, DJI_MOP_CHANNEL_TRANS_RELIABLE) != kOk) return false;
  if (DjiMopChannel_Bind(listener_, kChannel) != kOk) {
    DjiMopChannel_Destroy(listener_);
    listener_ = nullptr;
    return false;
  }
  running_ = true;
  worker_ = std::thread(&UavStatusMop::Serve, this);
  return true;
}

void UavStatusMop::Stop() {
  {
    std::lock_guard<std::mutex> lock(handles_);
    if (!running_) return;
    running_ = false;
    if (client_) {
      DjiMopChannel_Close(client_);
      client_ = nullptr;
    }
    if (listener_) DjiMopChannel_Close(listener_);
  }
  if (worker_.joinable()) worker_.join();
  DjiMopChannel_Destroy(listener_);
  listener_ = nullptr;
}

void UavStatusMop::Serve() {
  while (running_) {
    T_DjiMopChannelHandle client = nullptr;
    if (DjiMopChannel_Accept(listener_, &client) != kOk || !client) {
      if (running_) std::this_thread::sleep_for(std::chrono::milliseconds(200));
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(handles_);
      if (!running_) {
        DjiMopChannel_Close(client);
        DjiMopChannel_Destroy(client);
        return;
      }
      client_ = client;
    }
    ReplyToRequests(client);
    {
      std::lock_guard<std::mutex> lock(handles_);
      if (client_ == client) DjiMopChannel_Close(client);
      DjiMopChannel_Destroy(client);
      client_ = nullptr;
    }
  }
}

void UavStatusMop::ReplyToRequests(T_DjiMopChannelHandle client) {
  std::string line;
  uint8_t packet[8192];
  int64_t firstFragment=0;
  static uint64_t exchangeSequence=0;
  while (running_) {
    uint32_t received = 0;
    const auto result = DjiMopChannel_RecvData(client, packet, sizeof(packet), &received);
    if (result == DJI_ERROR_SYSTEM_MODULE_CODE_TIMEOUT) continue;
    if (result != kOk || received == 0 || received > sizeof(packet) || line.size() + received > 8192) return;
    if(line.empty())firstFragment=MopTransportTrace::Now();
    line.append(reinterpret_cast<const char *>(packet), received);
    if (line.find('\n') == std::string::npos) continue;
    MopTransportTrace trace(++exchangeSequence);
    trace.firstFragment=firstFragment;
    std::string rpc;
    if (line != "UAV_STATUS\n") {
      if (line.compare(0, 8, "UAV_RPC ") != 0 || line.back() != '\n' ||
          line.find('\n') != line.size() - 1) return;
      rpc = line.substr(8, line.size() - 9);
      trace.rpcId=MopTransportTrace::Id(rpc,"id");
      trace.requestTrace=MopTransportTrace::Id(rpc,"trace_id");
    }
    line.clear();
    trace.httpStart=MopTransportTrace::Now();
    auto reply = ReadLocalStatus(rpc,trace);
    trace.httpEnd=MopTransportTrace::Now();
    trace.encodeStart=MopTransportTrace::Now();
    reply=trace.AddMetadata(reply);
    trace.sendStart=MopTransportTrace::Now();
    uint32_t sent = 0;
    const auto sentResult=DjiMopChannel_SendData(client, reinterpret_cast<uint8_t *>(&reply[0]),reply.size(),&sent);
    trace.sendEnd=MopTransportTrace::Now();
    trace.Finish(reply,sentResult==kOk && sent==reply.size(),sent);
    if(sentResult!=kOk || sent!=reply.size())return;
  }
}
}  // namespace maicro
