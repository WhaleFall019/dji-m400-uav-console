#pragma once

#include <cerrno>
#include <cstring>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>
#include <utility>

namespace maicro {
namespace ros_socket {

inline int Listen(const std::string &path) {
  sockaddr_un address{};
  if (path.empty() || path[0] != '/' || path.size() >= sizeof(address.sun_path)) return -1;
  address.sun_family = AF_UNIX;
  std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
  int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (fd < 0) return -1;
  const auto *endpoint = reinterpret_cast<const sockaddr *>(&address);
  int result = bind(fd, endpoint, sizeof(address));
  if (result != 0 && errno == EADDRINUSE) {
    struct stat existing{}, current{};
    if (lstat(path.c_str(), &existing) == 0 && S_ISSOCK(existing.st_mode) &&
        existing.st_uid == geteuid()) {
      const int probe = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
      if (probe >= 0) {
        const bool stale = connect(probe, endpoint, sizeof(address)) < 0 && errno == ECONNREFUSED;
        close(probe);
        if (stale && lstat(path.c_str(), &current) == 0 && current.st_ino == existing.st_ino &&
            current.st_dev == existing.st_dev && unlink(path.c_str()) == 0) {
          result = bind(fd, endpoint, sizeof(address));
        }
      }
    }
  }
  if (result == 0 && chmod(path.c_str(), S_IRUSR | S_IWUSR) == 0 && listen(fd, 8) == 0) return fd;
  if (result == 0) unlink(path.c_str());
  close(fd);
  return -1;
}

// Rebind if the pathname vanishes while the owning PSDK process stays alive.
class Listener {
 public:
  explicit Listener(std::string path) : path_(std::move(path)) {}

  ~Listener() {
    if (fd_ >= 0) {
      if (OwnsPath()) unlink(path_.c_str());
      close(fd_);
    }
  }

  int Refresh() {
    if (fd_ >= 0 && !OwnsPath()) {
      close(fd_);
      fd_ = -1;
    }
    if (fd_ < 0) {
      fd_ = Listen(path_);
      if (fd_ >= 0 && lstat(path_.c_str(), &bound_) != 0) {
        close(fd_);
        fd_ = -1;
      }
    }
    return fd_;
  }

 private:
  bool OwnsPath() const {
    struct stat actual{};
    return lstat(path_.c_str(), &actual) == 0 && S_ISSOCK(actual.st_mode) &&
        actual.st_dev == bound_.st_dev && actual.st_ino == bound_.st_ino;
  }

  std::string path_;
  struct stat bound_{};
  int fd_ = -1;
};

inline bool ConfigureClient(int client, bool allow_root) {
  ucred peer{};
  socklen_t size = sizeof(peer);
  if (getsockopt(client, SOL_SOCKET, SO_PEERCRED, &peer, &size) != 0 ||
      (peer.uid != geteuid() && !(allow_root && peer.uid == 0))) return false;
  timeval timeout{1, 0};
  return setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0 &&
      setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) == 0;
}

inline bool Write(int client, const void *data, size_t size) {
  const auto *bytes = static_cast<const char *>(data);
  while (size > 0) {
    const auto sent = send(client, bytes, size, MSG_NOSIGNAL);
    if (sent < 0 && errno == EINTR) continue;
    if (sent <= 0) return false;
    bytes += sent;
    size -= static_cast<size_t>(sent);
  }
  return true;
}

inline bool Write(int client, const std::string &data) {
  return Write(client, data.data(), data.size());
}

}  // namespace ros_socket
}  // namespace maicro
