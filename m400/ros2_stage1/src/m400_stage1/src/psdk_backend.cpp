#include "backend.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <stdexcept>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

extern "C" {
#include "dji_aircraft_info.h"
#include "dji_core.h"
#include "dji_error.h"
#include "dji_fc_subscription.h"
#include "dji_flight_controller.h"
#include "dji_logger.h"
#include "dji_platform.h"
#include "hal/hal_usb_bulk.h"
#include "osal/osal.h"
#include "osal/osal_fs.h"
#include "osal/osal_socket.h"
}

namespace m400 {
namespace {
constexpr auto kStale = std::chrono::milliseconds(900);
constexpr double kDegrees = 57.29577951308232;
constexpr auto kOk = DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;
constexpr char kRecoveryLock[] = "/workspace/m400/app/control-ipc/psdk-recovery.lock";

void require(const char *what, T_DjiReturnCode code) {
  if (code == kOk) return;
  char reason[120];
  std::snprintf(reason, sizeof(reason), "%s failed, PSDK code 0x%llx",
                what, static_cast<unsigned long long>(code));
  throw std::runtime_error(reason);
}

void reportFailure(const char *what, T_DjiReturnCode code) {
  if (code != kOk) std::fprintf(stderr, "%s: PSDK code 0x%llx\n", what,
                               static_cast<unsigned long long>(code));
}

T_DjiReturnCode sdkLog(const uint8_t *line, uint16_t count) {
  std::fwrite(line, 1, count, stderr);
  return kOk;
}

void registerPlatform() {
  T_DjiOsalHandler osal{};
  osal.TaskCreate = Osal_TaskCreate;
  osal.TaskDestroy = Osal_TaskDestroy;
  osal.TaskSleepMs = Osal_TaskSleepMs;
  osal.MutexCreate = Osal_MutexCreate;
  osal.MutexDestroy = Osal_MutexDestroy;
  osal.MutexLock = Osal_MutexLock;
  osal.MutexUnlock = Osal_MutexUnlock;
  osal.SemaphoreCreate = Osal_SemaphoreCreate;
  osal.SemaphoreDestroy = Osal_SemaphoreDestroy;
  osal.SemaphoreWait = Osal_SemaphoreWait;
  osal.SemaphoreTimedWait = Osal_SemaphoreTimedWait;
  osal.SemaphorePost = Osal_SemaphorePost;
  osal.Malloc = Osal_Malloc;
  osal.Free = Osal_Free;
  osal.GetRandomNum = Osal_GetRandomNum;
  osal.GetTimeMs = Osal_GetTimeMs;
  osal.GetTimeUs = Osal_GetTimeUs;
  require("DjiPlatform_RegOsalHandler", DjiPlatform_RegOsalHandler(&osal));
  T_DjiLoggerConsole console{};
  console.func = sdkLog;
  console.consoleLevel = DJI_LOGGER_CONSOLE_LOG_LEVEL_INFO;
  require("DjiLogger_AddConsole", DjiLogger_AddConsole(&console));

  T_DjiHalUsbBulkHandler usb{};
  usb.UsbBulkInit = HalUsbBulk_Init;
  usb.UsbBulkDeInit = HalUsbBulk_DeInit;
  usb.UsbBulkWriteData = HalUsbBulk_WriteData;
  usb.UsbBulkReadData = HalUsbBulk_ReadData;
  usb.UsbBulkGetDeviceInfo = HalUsbBulk_GetDeviceInfo;
  require("DjiPlatform_RegHalUsbBulkHandler", DjiPlatform_RegHalUsbBulkHandler(&usb));

  T_DjiFileSystemHandler fs{};
  fs.FileOpen = Osal_FileOpen;
  fs.FileClose = Osal_FileClose;
  fs.FileWrite = Osal_FileWrite;
  fs.FileRead = Osal_FileRead;
  fs.FileSync = Osal_FileSync;
  fs.FileSeek = Osal_FileSeek;
  fs.DirOpen = Osal_DirOpen;
  fs.DirClose = Osal_DirClose;
  fs.DirRead = Osal_DirRead;
  fs.Mkdir = Osal_Mkdir;
  fs.Unlink = Osal_Unlink;
  fs.Rename = Osal_Rename;
  fs.Stat = Osal_Stat;
  require("DjiPlatform_RegFileSystemHandler", DjiPlatform_RegFileSystemHandler(&fs));

  T_DjiSocketHandler sockets{};
  sockets.Socket = Osal_Socket;
  sockets.Bind = Osal_Bind;
  sockets.Close = Osal_Close;
  sockets.UdpSendData = Osal_UdpSendData;
  sockets.UdpRecvData = Osal_UdpRecvData;
  sockets.TcpListen = Osal_TcpListen;
  sockets.TcpAccept = Osal_TcpAccept;
  sockets.TcpConnect = Osal_TcpConnect;
  sockets.TcpSendData = Osal_TcpSendData;
  sockets.TcpRecvData = Osal_TcpRecvData;
  require("DjiPlatform_RegSocketHandler", DjiPlatform_RegSocketHandler(&sockets));
}

template <size_t N>
void getRegistration(const char *key, char (&dest)[N], bool terminated = false) {
  const auto *value = std::getenv(key);
  const auto size = value ? std::strlen(value) : 0;
  if (size == 0 || size > N - static_cast<size_t>(terminated)) {
    throw std::runtime_error(std::string("Invalid registration environment field: ") + key);
  }
  std::memcpy(dest, value, size);
}

double registrationNumber(const char *key, double low, double high) {
  const char *input = std::getenv(key);
  char *end = nullptr;
  errno = 0;
  const double value = input ? std::strtod(input, &end) : 0;
  if (!input || end == input || *end || errno || !std::isfinite(value) || value < low || value > high) {
    throw std::runtime_error(std::string("Missing or invalid actual operator RID field: ") + key);
  }
  return value;
}

T_DjiFlightControllerRidInfo operatorRid() {
  const double latitude = registrationNumber("M400_PSDK_RID_LAT_RAD", -1.5707963268, 1.5707963268);
  const double longitude = registrationNumber("M400_PSDK_RID_LON_RAD", -3.1415926536, 3.1415926536);
  const double altitude = registrationNumber("M400_PSDK_RID_ALT", 0, 65535);
  if (altitude != std::floor(altitude)) throw std::runtime_error("RID altitude must match the SDK integer field");
  return {latitude, longitude, static_cast<uint16_t>(altitude)};
}

void ensureSocketIdle(const std::string &path) {
  sockaddr_un address{};
  if (path.empty() || path.size() >= sizeof(address.sun_path)) {
    throw std::runtime_error("Invalid existing PSDK socket path");
  }
  address.sun_family = AF_UNIX;
  std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
  const int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) throw std::runtime_error("Could not check existing PSDK socket");
  const int rc = connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address));
  const int error = errno;
  close(fd);
  if (rc == 0 || (error != ENOENT && error != ECONNREFUSED)) {
    throw std::runtime_error("Another PSDK process is active or its socket could not be verified");
  }
}

struct Samples {
  std::mutex mutex;
  Status status;
  Clock::time_point flight_received{}, mode_received{}, gps_received{};
  T_DjiDataTimestamp flight_clock{};
  bool have_flight_clock = false;
};
Samples samples;

T_DjiReturnCode flightCallback(const uint8_t *data, uint16_t size, const T_DjiDataTimestamp *stamp) {
  if (!data || size != sizeof(T_DjiFcSubscriptionFlightStatus) || !stamp) {
    return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
  }
  std::lock_guard<std::mutex> lock(samples.mutex);
  if (!samples.have_flight_clock || std::memcmp(&samples.flight_clock, stamp, sizeof(*stamp)) != 0) {
    samples.flight_received = Clock::now();
    samples.status.flight = *data;
    ++samples.status.flight_sequence;
    samples.flight_clock = *stamp;
    samples.have_flight_clock = true;
  }
  return kOk;
}
T_DjiReturnCode modeCallback(const uint8_t *data, uint16_t size, const T_DjiDataTimestamp *) {
  if (!data || size != sizeof(T_DjiFcSubscriptionDisplaymode)) return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
  std::lock_guard<std::mutex> lock(samples.mutex);
  samples.status.display = *data;
  samples.mode_received = Clock::now();
  return kOk;
}
T_DjiReturnCode gpsCallback(const uint8_t *data, uint16_t size, const T_DjiDataTimestamp *) {
  if (!data || size != sizeof(T_DjiFcSubscriptionGpsControlLevel)) return DJI_ERROR_SYSTEM_MODULE_CODE_INVALID_PARAMETER;
  std::lock_guard<std::mutex> lock(samples.mutex);
  samples.status.gps = *data;
  samples.gps_received = Clock::now();
  return kOk;
}
T_DjiReturnCode authorityCallback(T_DjiFlightControllerJoystickCtrlAuthorityEventInfo event) {
  std::lock_guard<std::mutex> lock(samples.mutex);
  samples.status.owner = event.curJoystickCtrlAuthority;
  samples.status.owner_event = event.joystickCtrlAuthoritySwitchEvent;
  ++samples.status.event_sequence;
  return kOk;
}

class PsdkBackend : public Backend {
 public:
  explicit PsdkBackend(const std::string &existing_socket) {
    lock_ = open(kRecoveryLock, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (lock_ < 0 || flock(lock_, LOCK_EX | LOCK_NB) != 0) {
      if (lock_ >= 0) close(lock_);
      throw std::runtime_error("Could not obtain the M400 SDK lock shared with host recovery");
    }
    try {
      ensureSocketIdle(existing_socket);
      T_DjiUserInfo user{};
      getRegistration("M400_PSDK_APP_NAME", user.appName, true);
      getRegistration("M400_PSDK_APP_ID", user.appId);
      getRegistration("M400_PSDK_APP_KEY", user.appKey);
      getRegistration("M400_PSDK_APP_LICENSE", user.appLicense);
      getRegistration("M400_PSDK_DEVELOPER_ACCOUNT", user.developerAccount, true);
      getRegistration("M400_PSDK_BAUD_RATE", user.baudRate);
      const auto rid = operatorRid();
      registerPlatform();
      require("DjiCore_Init", DjiCore_Init(&user));
      core_ = true;
      T_DjiAircraftInfoBaseInfo aircraft{};
      require("DjiAircraftInfo_GetBaseInfo", DjiAircraftInfo_GetBaseInfo(&aircraft));
      if (aircraft.aircraftType != DJI_AIRCRAFT_TYPE_M400) throw std::runtime_error("Connected airframe is not an M400");
      T_DjiAircraftVersion version{};
      const auto code = DjiAircraftInfo_GetAircraftVersion(&version);
      reportFailure("DjiAircraftInfo_GetAircraftVersion", code);
      if (code == kOk) {
        char firmware[40];
        std::snprintf(firmware, sizeof(firmware), "%02u.%02u.%02u.%02u",
                      version.majorVersion, version.minorVersion, version.modifyVersion, version.debugVersion);
        samples.status.firmware = firmware;
      }
      samples.status.aircraft_type = aircraft.aircraftType;
      require("DjiCore_SetAlias", DjiCore_SetAlias("M400-Stage1"));
      require("DjiCore_ApplicationStart", DjiCore_ApplicationStart());
      require("DjiFlightController_Init", DjiFlightController_Init(rid));
      flight_ = true;
      require("DjiFlightController_RegJoystickCtrlAuthorityEventCallback",
              DjiFlightController_RegJoystickCtrlAuthorityEventCallback(authorityCallback));
      require("DjiFcSubscription_Init", DjiFcSubscription_Init());
      subscription_ = true;
      require("subscribe flight status", DjiFcSubscription_SubscribeTopic(
          DJI_FC_SUBSCRIPTION_TOPIC_STATUS_FLIGHT, DJI_DATA_SUBSCRIPTION_TOPIC_10_HZ, flightCallback));
      require("subscribe display mode", DjiFcSubscription_SubscribeTopic(
          DJI_FC_SUBSCRIPTION_TOPIC_STATUS_DISPLAYMODE, DJI_DATA_SUBSCRIPTION_TOPIC_10_HZ, modeCallback));
      require("subscribe GPS control level", DjiFcSubscription_SubscribeTopic(
          DJI_FC_SUBSCRIPTION_TOPIC_GPS_CONTROL_LEVEL, DJI_DATA_SUBSCRIPTION_TOPIC_5_HZ, gpsCallback));
      samples.status.connected = true;
    } catch (...) {
      closeBackend();
      throw;
    }
  }

  ~PsdkBackend() override { closeBackend(); }
  Status status() override {
    std::lock_guard<std::mutex> lock(samples.mutex);
    auto status = samples.status;
    const auto now = Clock::now();
    status.fresh = now - samples.flight_received < kStale && now - samples.mode_received < kStale;
    if (!status.fresh) status.flight = status.display = kUnknown;
    if (now - samples.gps_received >= kStale) status.gps = kUnknown;
    return status;
  }
  uint64_t obtain() override { return DjiFlightController_ObtainJoystickCtrlAuthority(); }
  uint64_t release() override { return DjiFlightController_ReleaseJoystickCtrlAuthority(); }
  uint64_t startFlight(bool takeoff) override {
    return takeoff ? DjiFlightController_StartTakeoff() : DjiFlightController_StartLanding();
  }
  uint64_t cancelLanding() override { return DjiFlightController_CancelLanding(); }
  uint64_t send(Setpoint command) override {
    const T_DjiFlightControllerJoystickMode mode{
      DJI_FLIGHT_CONTROLLER_HORIZONTAL_VELOCITY_CONTROL_MODE,
      DJI_FLIGHT_CONTROLLER_VERTICAL_VELOCITY_CONTROL_MODE,
      command.absolute_yaw ? DJI_FLIGHT_CONTROLLER_YAW_ANGLE_CONTROL_MODE : DJI_FLIGHT_CONTROLLER_YAW_ANGLE_RATE_CONTROL_MODE,
      command.absolute_yaw ? DJI_FLIGHT_CONTROLLER_HORIZONTAL_GROUND_COORDINATE : DJI_FLIGHT_CONTROLLER_HORIZONTAL_BODY_COORDINATE,
      DJI_FLIGHT_CONTROLLER_STABLE_CONTROL_MODE_ENABLE
    };
    if (!mode_set_ || angle_mode_ != command.absolute_yaw) {
      DjiFlightController_SetJoystickMode(mode);  // This SDK API has a void return.
      angle_mode_ = command.absolute_yaw;
      mode_set_ = true;
    }
    const float yaw = command.absolute_yaw ?
        std::remainder(90.0 - command.yaw * kDegrees, 360.0) : -command.yaw * kDegrees;
    return DjiFlightController_ExecuteJoystickAction({static_cast<float>(command.x),
        static_cast<float>(-command.y), static_cast<float>(command.z), yaw});
  }

 private:
  void closeBackend() {
    if (subscription_) reportFailure("DjiFcSubscription_DeInit", DjiFcSubscription_DeInit());
    if (flight_) reportFailure("DjiFlightController_DeInit", DjiFlightController_DeInit());
    if (core_) reportFailure("DjiCore_DeInit", DjiCore_DeInit());
    close(lock_);
  }
  int lock_ = -1;
  bool core_ = false, flight_ = false, subscription_ = false;
  bool mode_set_ = false, angle_mode_ = false;
};
}

std::unique_ptr<Backend> makePsdkBackend(const std::string &previous_socket) {
  return std::make_unique<PsdkBackend>(previous_socket);
}
}
