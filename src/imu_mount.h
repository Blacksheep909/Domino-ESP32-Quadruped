#pragma once

// MPU6050 sensor axes -> robot body axes (forward, left, up). The one place
// that knows how the board is mounted. Used for acceleration and for rotation
// rate (rate about forward = roll, about left = pitch, about up = yaw).

// 1: head mount revC. The sensor's +Z (out of the chip) points to the robot's
//    left and its printed X arrow points forward, away from the header edge.
// 0: the mapping used up to firmware 0.8.31. Not verified, see below.
#ifndef DOMINO_IMU_MOUNT_HEAD
#define DOMINO_IMU_MOUNT_HEAD 0
#endif

struct ImuBodyAxes {
  float forward;
  float left;
  float up;
};

// forward = +X, left = +Z, up = -Y. Right-handed: X x Z = -Y.
inline ImuBodyAxes imuHeadMountToBody(float x, float y, float z) {
  return ImuBodyAxes{x, z, -y};
}

// Kept exactly as it was. Note that it is left-handed (Y x Z = +X, not -X), so
// one of its three signs cannot be right for any real mounting.
inline ImuBodyAxes imuLegacyMountToBody(float x, float y, float z) {
  return ImuBodyAxes{y, z, -x};
}

inline ImuBodyAxes imuToBody(float x, float y, float z) {
#if DOMINO_IMU_MOUNT_HEAD
  return imuHeadMountToBody(x, y, z);
#else
  return imuLegacyMountToBody(x, y, z);
#endif
}
