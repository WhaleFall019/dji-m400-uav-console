#include "RosPsdkData.h"
#include "RosBridgeSocket.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <locale>
#include <poll.h>
#include <sstream>

#include "dji_camera_manager.h"
#include "dji_error.h"
#include "dji_fc_subscription.h"

namespace maicro {
namespace {

constexpr auto kCamera = DJI_MOUNT_POSITION_PAYLOAD_PORT_NO1;
constexpr auto kStereo = DJI_PERCEPTION_RECTIFY_FRONT;
constexpr auto kOk = DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
constexpr size_t kMaxPixels = 1920 * 1200 * 2;
constexpr E_DjiFcSubscriptionTopic kTopics[] = {
    DJI_FC_SUBSCRIPTION_TOPIC_ACCELERATION_RAW, DJI_FC_SUBSCRIPTION_TOPIC_ANGULAR_RATE_RAW,
    DJI_FC_SUBSCRIPTION_TOPIC_QUATERNION, DJI_FC_SUBSCRIPTION_TOPIC_VELOCITY,
    DJI_FC_SUBSCRIPTION_TOPIC_POSITION_FUSED, DJI_FC_SUBSCRIPTION_TOPIC_GPS_POSITION,
    DJI_FC_SUBSCRIPTION_TOPIC_GPS_DETAILS, DJI_FC_SUBSCRIPTION_TOPIC_BATTERY_INFO,
    DJI_FC_SUBSCRIPTION_TOPIC_BATTERY_SINGLE_INFO_INDEX1};
constexpr E_DjiDataSubscriptionTopicFreq kRates[] = {
    DJI_DATA_SUBSCRIPTION_TOPIC_10_HZ, DJI_DATA_SUBSCRIPTION_TOPIC_10_HZ,
    DJI_DATA_SUBSCRIPTION_TOPIC_50_HZ, DJI_DATA_SUBSCRIPTION_TOPIC_10_HZ,
    DJI_DATA_SUBSCRIPTION_TOPIC_10_HZ, DJI_DATA_SUBSCRIPTION_TOPIC_5_HZ,
    DJI_DATA_SUBSCRIPTION_TOPIC_5_HZ, DJI_DATA_SUBSCRIPTION_TOPIC_1_HZ, DJI_DATA_SUBSCRIPTION_TOPIC_1_HZ};

std::string Result(T_DjiReturnCode code) {
  std::ostringstream out;
  out << "{\"ok\":" << (code == kOk ? "true" : "false")
      << ",\"sdk_code\":\"0x" << std::hex << code << "\"}\n";
  return out.str();
}

void Array(std::ostream &out, const float *values, size_t size) {
  out << '[';
  for (size_t i = 0; i < size; ++i) {
    if (i) out << ',';
    if (std::isfinite(values[i])) out << values[i]; else out << "null";
  }
  out << ']';
}

template <typename T, typename Convert>
bool Topic(std::ostream &out, const char *name, size_t index,
           const std::array<bool, 9> &available, Convert convert) {
  if (index >= available.size() || !available[index]) return false;
  T sample{};
  T_DjiDataTimestamp time{};
  if (DjiFcSubscription_GetLatestValueOfTopic(kTopics[index], reinterpret_cast<uint8_t *>(&sample),
                                             sizeof(sample), &time) != kOk) return false;
  const auto values = convert(sample);
  if (!std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); })) return false;
  out << ",\"" << name << "\":{\"t\":[" << time.millisecond << ',' << time.microsecond << "],\"v\":[";
  for (size_t i = 0; i < values.size(); ++i) {
    if (i) out << ',';
    out << values[i];
  }
  out << "]}";
  return true;
}

}  // namespace

std::string RosPsdkData::Telemetry() const {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(15) << "{\"ok\":true";
  const auto xyz = [](const T_DjiVector3f &v) { return std::array<double, 3>{v.x, v.y, v.z}; };
  Topic<T_DjiFcSubscriptionAccelerationRaw>(out, "accel_frd", 0, available_topics_, xyz);
  Topic<T_DjiFcSubscriptionAngularRateRaw>(out, "gyro_frd", 1, available_topics_, xyz);
  Topic<T_DjiFcSubscriptionQuaternion>(out, "quaternion_ned_frd", 2, available_topics_, [](const auto &q) {
    return std::array<double, 4>{q.q1, q.q2, q.q3, q.q0};
  });
  Topic<T_DjiFcSubscriptionVelocity>(out, "velocity_neu", 3, available_topics_, [](const auto &v) {
    return std::array<double, 4>{v.data.x, v.data.y, v.data.z, static_cast<double>(v.health)};
  });
  Topic<T_DjiFcSubscriptionPositionFused>(out, "fused", 4, available_topics_, [](const auto &p) {
    return std::array<double, 4>{p.latitude, p.longitude, p.altitude, static_cast<double>(p.visibleSatelliteNumber)};
  });
  Topic<T_DjiFcSubscriptionGpsPosition>(out, "gps", 5, available_topics_, [](const auto &p) {
    return std::array<double, 3>{p.y * 1e-7, p.x * 1e-7, p.z * 1e-3};
  });
  Topic<T_DjiFcSubscriptionGpsDetails>(out, "gps_detail", 6, available_topics_, [](const auto &p) {
    return std::array<double, 3>{p.fixState, p.hacc * 1e-3, p.vacc * 1e-3};
  });
  const auto percent = [](int32_t voltage, uint8_t capacity) {
    return std::array<double, 1>{voltage > 0 && capacity <= 100 ? static_cast<double>(capacity)
        : std::numeric_limits<double>::quiet_NaN()};
  };
  const bool wholeBattery = Topic<T_DjiFcSubscriptionWholeBatteryInfo>(out, "battery", 7, available_topics_, [&](const auto &p) {
    return percent(p.voltage, p.percentage);
  });
  if (!wholeBattery) {
    Topic<T_DjiFcSubscriptionSingleBatteryInfo>(out, "battery", 8, available_topics_, [&](const auto &p) {
      return percent(p.currentVoltage, p.batteryCapacityPercent);
    });
  }
  out << "}\n";
  return out.str();
}

std::mutex RosPsdkData::image_mutex_;
RosPsdkData *RosPsdkData::receiver_ = nullptr;
std::mutex RosPsdkData::hms_mutex_;
RosPsdkData *RosPsdkData::hms_receiver_ = nullptr;

bool RosPsdkData::Start(const std::string &path) {
  if (path.empty() || path[0] != '/') return false;
  path_ = path;
  running_ = true;
  worker_ = std::thread(&RosPsdkData::Run, this);
  return true;
}

RosPsdkData::~RosPsdkData() {
  running_ = false;
  if (worker_.joinable()) worker_.join();
  {
    std::lock_guard<std::mutex> lock(image_mutex_);
    if (receiver_ == this) receiver_ = nullptr;
  }
  if (stereo_enabled_) DjiPerception_UnsubscribePerceptionImage(kStereo);
  if (perception_ready_) DjiPerception_Deinit();
  if (camera_ready_) DjiCameraManager_DeInit();
  {
    std::lock_guard<std::mutex> lock(hms_mutex_);
    if (hms_receiver_ == this) hms_receiver_ = nullptr;
  }
  if (hms_initialized_) DjiHmsManager_DeInit();
  for (size_t i = 0; i < owned_topics_.size(); ++i) {
    if (owned_topics_[i]) DjiFcSubscription_UnSubscribeTopic(kTopics[i]);
  }
}

void RosPsdkData::Run() {
  // Position and quaternion are already subscribed by VehicleDjiPsdk. The SDK
  // rejects duplicate subscriptions, so ownership stays with the original module.
  for (size_t i = 0; i < owned_topics_.size() && running_; ++i) {
    const auto rc = DjiFcSubscription_SubscribeTopic(kTopics[i], kRates[i], nullptr);
    owned_topics_[i] = rc == kOk;
    available_topics_[i] = (rc == kOk || rc == DJI_ERROR_SUBSCRIPTION_MODULE_CODE_TOPIC_DUPLICATE);
    if (rc != kOk && rc != DJI_ERROR_SUBSCRIPTION_MODULE_CODE_TOPIC_DUPLICATE) {
      std::fprintf(stderr, "ROS 2 PSDK topic %u returned 0x%llx\n",
                   static_cast<unsigned>(kTopics[i]), static_cast<unsigned long long>(rc));
    }
  }
  if (running_ && DjiHmsManager_Init() == kOk) {
    hms_initialized_ = true;
    {
      std::lock_guard<std::mutex> lock(hms_mutex_);
      hms_receiver_ = this;
    }
    if (DjiHmsManager_RegHmsInfoCallback(&ReceiveHms) != kOk) {
      std::lock_guard<std::mutex> lock(hms_mutex_);
      hms_receiver_ = nullptr;
    }
  }
  ros_socket::Listener listener(path_);
  while (running_) {
    pollfd event{listener.Refresh(), POLLIN, 0};
    if (poll(&event, 1, 200) <= 0 || !(event.revents & POLLIN)) continue;
    const int client = accept4(event.fd, nullptr, nullptr, SOCK_CLOEXEC);
    if (client < 0) continue;
    if (ros_socket::ConfigureClient(client, allow_root_)) {
      std::string request;
      char byte;
      while (request.size() < 96 && recv(client, &byte, 1, 0) == 1) {
        if (byte == '\n') { Serve(client, request); break; }
        request += byte;
      }
    }
    close(client);
  }
}

T_DjiReturnCode RosPsdkData::ReceiveHms(T_DjiHmsInfoTable table) {
  std::lock_guard<std::mutex> lock(hms_mutex_);
  if (!hms_receiver_) return kOk;
  auto &events = hms_receiver_->hms_events_;
  events.clear();
  if (table.hmsInfo) {
    const auto count = std::min<uint32_t>(table.hmsInfoNum, 128);
    events.assign(table.hmsInfo, table.hmsInfo + count);
  }
  hms_receiver_->hms_time_ = std::chrono::steady_clock::now();
  return kOk;
}

void RosPsdkData::SendHms(int client) {
  std::vector<T_DjiHmsInfo> events;
  bool current;
  {
    std::lock_guard<std::mutex> lock(hms_mutex_);
    current = hms_receiver_ == this &&
        std::chrono::steady_clock::now() - hms_time_ < std::chrono::seconds(5);
    if (current) events = hms_events_;
  }
  std::ostringstream out;
  out << "{\"ok\":true,\"current\":" << (current ? "true" : "false") << ",\"events\":[";
  for (size_t i = 0; i < events.size(); ++i) {
    if (i) out << ',';
    out << '[' << events[i].errorCode << ',' << static_cast<unsigned>(events[i].componentIndex)
        << ',' << static_cast<unsigned>(events[i].errorLevel) << ']';
  }
  out << "]}\n";
  ros_socket::Write(client, out.str());
}

void RosPsdkData::ReceiveImage(T_DjiPerceptionImageInfo info, uint8_t *pixels, uint32_t size) {
  std::lock_guard<std::mutex> lock(image_mutex_);
  if (!receiver_) return;
  auto &self = *receiver_;
  const size_t side = info.dataType == RECTIFY_FRONT_RIGHT ? 1 : 0;
  ++self.image_callbacks_;
  self.last_images_[side] = info;
  self.last_image_sizes_[side] = size;
  const auto &raw = info.rawInfo;
  const uint64_t pixel_count = static_cast<uint64_t>(raw.width) * raw.height;
  if (!pixels || pixel_count == 0 || pixel_count > kMaxPixels) return;
  if (info.dataType != RECTIFY_FRONT_LEFT && info.dataType != RECTIFY_FRONT_RIGHT) return;
  size_t bytes = pixel_count;
  uint8_t bits = 8;
  if ((raw.bpp == 16 || raw.bpp == 2) && size == pixel_count * 2 && size <= kMaxPixels) {
    bytes = size;
    bits = 16;
  } else if (size != pixel_count && !(raw.width % 2 == 0 && raw.height % 2 == 0 &&
                                      size == pixel_count + pixel_count / 2)) {
    return;
  }
  auto frame = std::make_shared<Frame>();
  info.rawInfo.bpp = bits;
  frame->info = info;
  frame->pixels.assign(pixels, pixels + bytes);
  self.latest_[side] = std::move(frame);
  if (!self.latest_[0] || !self.latest_[1]) return;
  const auto &left = self.latest_[0]->info;
  const auto &right = self.latest_[1]->info;
  const bool same_capture = (left.timeStamp != 0 && left.timeStamp == right.timeStamp) ||
      (left.rawInfo.index != 0 && left.rawInfo.index == right.rawInfo.index);
  if (same_capture && left.rawInfo.width == right.rawInfo.width && left.rawInfo.height == right.rawInfo.height) {
    self.paired_ = self.latest_;
    self.latest_ = {};
    ++self.pair_sequence_;
  }
}

void RosPsdkData::EnableStereo(int client, bool enable) {
  if (enable == stereo_enabled_) { ros_socket::Write(client, Result(kOk)); return; }
  T_DjiReturnCode rc = kOk;
  if (enable && !perception_ready_) {
    rc = DjiPerception_Init();
    perception_ready_ = rc == kOk;
  }
  if (rc == kOk && enable) {
    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      image_callbacks_ = 0;
      last_images_ = {};
      last_image_sizes_ = {};
      receiver_ = this;
    }
    rc = DjiPerception_SubscribePerceptionImage(kStereo, &ReceiveImage);
    if (rc == kOk) {
      T_DjiPerceptionCameraParametersPacket packet{};
      calibrated_ = false;
      if (DjiPerception_GetStereoCameraParameters(&packet) == kOk) {
        for (size_t i = 0; i < std::min<size_t>(packet.directionNum, IMAGE_MAX_DIRECTION_NUM); ++i) {
          if (packet.cameraParameters[i].direction == kStereo) {
            calibration_ = packet.cameraParameters[i];
            calibrated_ = true;
            break;
          }
        }
      }
    }
  } else if (!enable) {
    rc = DjiPerception_UnsubscribePerceptionImage(kStereo);
  }
  if (rc == kOk) stereo_enabled_ = enable;
  if (!stereo_enabled_) {
    std::lock_guard<std::mutex> lock(image_mutex_);
    receiver_ = nullptr;
    latest_ = {};
    paired_ = {};
  }
  ros_socket::Write(client, Result(rc));
}

void RosPsdkData::SendStereo(int client, uint64_t previous) {
  Pair pair;
  uint64_t sequence;
  uint64_t callbacks;
  std::array<T_DjiPerceptionImageInfo, 2> last;
  std::array<uint32_t, 2> sizes;
  {
    std::lock_guard<std::mutex> lock(image_mutex_);
    pair = paired_;
    sequence = pair_sequence_;
    callbacks = image_callbacks_;
    last = last_images_;
    sizes = last_image_sizes_;
  }
  if (pair[0] && previous == sequence) {
    ros_socket::Write(client, "{\"ok\":true,\"frames\":[]}\n");
    return;
  }
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(10) << "{\"ok\":true,\"sequence\":" << sequence << ",\"frames\":[";
  for (size_t i = 0; pair[0] && i < pair.size(); ++i) {
    const auto &raw = pair[i]->info.rawInfo;
    if (i) out << ',';
    out << "{\"width\":" << raw.width << ",\"height\":" << raw.height << ",\"bpp\":"
        << static_cast<unsigned>(raw.bpp) << ",\"size\":" << pair[i]->pixels.size() << '}';
  }
  out << ']';
  if (!pair[0]) {
    out << ",\"callbacks\":" << callbacks;
    out << ",\"last\":[";
    for (size_t i = 0; i < last.size(); ++i) {
      const auto &raw = last[i].rawInfo;
      if (i) out << ',';
      out << '[' << last[i].dataType << ',' << raw.width << ',' << raw.height << ','
          << static_cast<unsigned>(raw.bpp) << ',' << sizes[i] << ',' << raw.index
          << ',' << last[i].timeStamp << ']';
    }
    out << ']';
  }
  if (calibrated_) {
    out << ",\"left_k\":"; Array(out, calibration_.leftIntrinsics, 9);
    out << ",\"right_k\":"; Array(out, calibration_.rightIntrinsics, 9);
    out << ",\"right_r_left\":"; Array(out, calibration_.rotationLeftInRight, 9);
    out << ",\"right_t_left\":"; Array(out, calibration_.translationLeftInRight, 3);
  }
  out << "}\n";
  if (!ros_socket::Write(client, out.str())) return;
  if (!pair[0]) return;
  for (const auto &frame : pair) {
    if (!ros_socket::Write(client, frame->pixels.data(), frame->pixels.size())) return;
  }
}

void RosPsdkData::Camera(int client, const std::string &request) {
  T_DjiReturnCode rc = kOk;
  if (!camera_ready_) {
    rc = DjiCameraManager_Init();
    camera_ready_ = rc == kOk;
  }
  if (rc != kOk) { ros_socket::Write(client, Result(rc)); return; }

  if (request == "CAMERA_STATE") {
    E_DjiCameraType type = DJI_CAMERA_TYPE_UNKNOWN;
    E_DjiCameraManagerWorkMode mode = DJI_CAMERA_MANAGER_WORK_MODE_WORK_MODE_UNKNOWN;
    bool connected = false;
    rc = DjiCameraManager_GetCameraConnectStatus(kCamera, &connected);
    if (rc == kOk && connected) rc = DjiCameraManager_GetCameraType(kCamera, &type);
    if (rc == kOk && connected) rc = DjiCameraManager_GetMode(kCamera, &mode);
    if (rc != kOk) { ros_socket::Write(client, Result(rc)); return; }
    std::ostringstream out;
    out << "{\"ok\":true,\"connected\":" << (connected ? "true" : "false")
        << ",\"camera_type\":" << static_cast<int>(type) << ",\"mode\":" << static_cast<int>(mode) << "}\n";
    ros_socket::Write(client, out.str());
    return;
  }
  if (read_only_) { ros_socket::Write(client, "{\"ok\":false,\"reason\":\"read_only\"}\n"); return; }
  if (request == "CAMERA_MODE_PHOTO") {
    rc = DjiCameraManager_SetMode(kCamera, DJI_CAMERA_MANAGER_WORK_MODE_SHOOT_PHOTO);
  } else if (request == "CAMERA_MODE_VIDEO") {
    rc = DjiCameraManager_SetMode(kCamera, DJI_CAMERA_MANAGER_WORK_MODE_RECORD_VIDEO);
  } else if (request == "CAMERA_PHOTO") {
    rc = DjiCameraManager_SetShootPhotoMode(kCamera, DJI_CAMERA_MANAGER_SHOOT_PHOTO_MODE_SINGLE);
    if (rc == kOk) rc = DjiCameraManager_StartShootPhoto(kCamera, DJI_CAMERA_MANAGER_SHOOT_PHOTO_MODE_SINGLE);
  } else if (request == "CAMERA_RECORD_START") {
    rc = DjiCameraManager_StartRecordVideo(kCamera);
  } else if (request == "CAMERA_RECORD_STOP") {
    rc = DjiCameraManager_StopRecordVideo(kCamera);
  } else if (request.compare(0, 12, "CAMERA_ZOOM ") == 0) {
    std::istringstream value(request.substr(12));
    value.imbue(std::locale::classic());
    double factor;
    if (!(value >> factor) || !value.eof() || !std::isfinite(factor) || factor < 1) {
      ros_socket::Write(client, "{\"ok\":false,\"reason\":\"invalid_zoom\"}\n");
      return;
    }
    T_DjiCameraManagerOpticalZoomParam zoom{};
    rc = DjiCameraManager_GetOpticalZoomParam(kCamera, &zoom);
    if (rc == kOk) {
      if (!std::isfinite(zoom.maxOpticalZoomFactor) || factor > zoom.maxOpticalZoomFactor) {
        ros_socket::Write(client, "{\"ok\":false,\"reason\":\"zoom_out_of_range\"}\n");
        return;
      }
      rc = DjiCameraManager_SetOpticalZoomParam(kCamera, factor < zoom.currentOpticalZoomFactor
          ? DJI_CAMERA_ZOOM_DIRECTION_OUT : DJI_CAMERA_ZOOM_DIRECTION_IN, static_cast<float>(factor));
    }
  } else {
    ros_socket::Write(client, "{\"ok\":false,\"reason\":\"unknown_camera_command\"}\n");
    return;
  }
  ros_socket::Write(client, Result(rc));
}

void RosPsdkData::Serve(int client, const std::string &request) {
  if (request == "TELEMETRY") ros_socket::Write(client, Telemetry());
  else if (request == "HMS") SendHms(client);
  else if (request.compare(0, 12, "STEREO_PAIR ") == 0) {
    std::istringstream value(request.substr(12));
    uint64_t previous;
    if (value >> previous && value.eof()) SendStereo(client, previous);
    else ros_socket::Write(client, "{\"ok\":false,\"reason\":\"invalid_sequence\"}\n");
  }
  else if (request == "STEREO_ON" || request == "STEREO_OFF") EnableStereo(client, request == "STEREO_ON");
  else if (request.compare(0, 7, "CAMERA_") == 0) Camera(client, request);
  else ros_socket::Write(client, "{\"ok\":false,\"reason\":\"unsupported_request\"}\n");
}

}  // namespace maicro
