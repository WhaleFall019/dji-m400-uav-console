#include "vehicle/UplinkGuard.h"
#include "vehicle/dji_psdk/JoystickWrite.h"
#include <cassert>
#include <iostream>
using namespace maicro;
using namespace std::chrono;

int main() {
  {
    JoystickWrite local;
    assert(JoystickWrite::Current() == &local);
    std::thread other([] { assert(!JoystickWrite::Current()); });
    other.join();
  }
  assert(!JoystickWrite::Current());

  UplinkGuard guard(milliseconds(15));
  std::atomic<int> probes{0};
  std::atomic<bool> complete{false};
  guard.Start([&] {
    const auto n = ++probes;
    if (n == 1) while (!complete) std::this_thread::sleep_for(milliseconds(1));
    return n != 2;
  });
  guard.Trip();
  while (probes < 1) std::this_thread::sleep_for(milliseconds(1));
  guard.Trip();  // late successful result from first epoch must not unlock
  complete = true;
  while (probes < 2) std::this_thread::sleep_for(milliseconds(1));
  assert(guard.Blocked());
  while (guard.Blocked()) std::this_thread::sleep_for(milliseconds(1));
  assert(probes == 3);
  guard.Trip();
  guard.Stop();
  assert(probes == 3);
  std::cout << "PASS thread isolation, recovery, stale probe, shutdown\n";
}
