#pragma once

// One user at a time on the head I2C bus (Wire1). Needed only with the depth
// sensor, which has its own task: arduino-esp32 lets go of its own lock before
// the received bytes are read out. Without the depth sensor this does nothing.
struct HeadBusLock {
#if DOMINO_DEPTH_ENABLED && !defined(DOMINO_SIL)
  HeadBusLock();
  ~HeadBusLock();
  HeadBusLock(const HeadBusLock &) = delete;
  HeadBusLock &operator=(const HeadBusLock &) = delete;

 private:
  bool held_;
#else
  HeadBusLock() {}
#endif
};
