"""Bound the aircraft handshake so Manifold's local recovery can retry it."""

from pathlib import Path
import sys

from apply_simulator import edit


def apply(root):
    source = 'module/vehicle/VehicleDjiPsdk.cc'
    edit(root, source, '#include <chrono>\n#include <mutex>',
         '#include <chrono>\n#include <condition_variable>\n#include <cstdio>\n'
         '#include <cstdlib>\n#include <mutex>\n#include <thread>')
    edit(root, source, '  returnCode = DjiCore_Init(&userInfo);', '''  // The SDK can retry aircraft detection indefinitely. Bound this call
  // before the flight and MOP services are initialized.
  std::mutex coreInitMutex;
  std::condition_variable coreInitChanged;
  bool coreInitReturned = false;
  std::thread coreInitWatchdog([&] {
    std::unique_lock<std::mutex> lock(coreInitMutex);
    if (!coreInitChanged.wait_for(lock, std::chrono::seconds(45),
                                  [&] { return coreInitReturned; })) {
      std::fputs("PSDK core initialization timed out; retrying on the next recovery check.\\n", stderr);
      std::_Exit(EXIT_FAILURE);
    }
  });
  returnCode = DjiCore_Init(&userInfo);
  {
    std::lock_guard<std::mutex> lock(coreInitMutex);
    coreInitReturned = true;
  }
  coreInitChanged.notify_one();
  coreInitWatchdog.join();''')


if __name__ == '__main__':
    apply(Path(sys.argv[1]))
