#pragma once

namespace maicro {
// Tracks whether the current thread is executing a joystick command so
// CheckedBulkWrite can record write errors without interrupting USB write(2).
struct JoystickWrite {
  enum : int { slowWarnMs = 100, stallBudgetMs = 400 };
  static JoystickWrite *&Current() {
    static thread_local JoystickWrite *current = nullptr;
    return current;
  }
  JoystickWrite() : previous(Current()) { Current() = this; }
  ~JoystickWrite() { Current() = previous; }
  JoystickWrite *previous;
  bool failed = false;
};
}  // namespace maicro
