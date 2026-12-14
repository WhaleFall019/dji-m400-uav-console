#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "dji_perception.h"
#include "dji_hms_manager.h"

namespace maicro {

class RosPsdkData {
 public:
  RosPsdkData(bool read_only, bool allow_root) : read_only_(read_only), allow_root_(allow_root) {}
  ~RosPsdkData();
  bool Start(const std::string &path);

 private:
  struct Frame {
    T_DjiPerceptionImageInfo info;
    std::vector<uint8_t> pixels;
  };
  using Pair = std::array<std::shared_ptr<const Frame>, 2>;
  static void ReceiveImage(T_DjiPerceptionImageInfo info, uint8_t *pixels, uint32_t size);
  void Run();
  void Serve(int client, const std::string &request);
  std::string Telemetry() const;
  void SendStereo(int client, uint64_t previous);
  void EnableStereo(int client, bool enable);
  void Camera(int client, const std::string &request);
  void SendHms(int client);
  static T_DjiReturnCode ReceiveHms(T_DjiHmsInfoTable table);

  bool read_only_;
  bool allow_root_;
  std::string path_;
  std::atomic<bool> running_{false};
  std::thread worker_;
  bool perception_ready_ = false;
  bool stereo_enabled_ = false;
  bool camera_ready_ = false;
  std::array<bool, 9> owned_topics_{};
  std::array<bool, 9> available_topics_{};
  Pair latest_;
  Pair paired_;
  uint64_t pair_sequence_ = 0;
  uint64_t image_callbacks_ = 0;
  std::array<T_DjiPerceptionImageInfo, 2> last_images_{};
  std::array<uint32_t, 2> last_image_sizes_{};
  T_DjiPerceptionCameraParameters calibration_{};
  bool calibrated_ = false;
  static RosPsdkData *receiver_;
  static std::mutex image_mutex_;
  bool hms_initialized_ = false;
  std::chrono::steady_clock::time_point hms_time_{};
  std::vector<T_DjiHmsInfo> hms_events_;
  static RosPsdkData *hms_receiver_;
  static std::mutex hms_mutex_;
};

}  // namespace maicro
