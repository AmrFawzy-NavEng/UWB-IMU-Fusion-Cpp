#pragma once
// ============================================================================
// rotation.h — Rotation utilities (DCM ↔ Euler, skew-symmetric)
// ============================================================================

#include "types.h"
#include <cmath>

namespace uwb_imu {

/// Skew-symmetric (cross-product) matrix: [v×]
inline Mat3 skew(const Vec3& v) {
    Mat3 S;
    S <<     0, -v(2),  v(1),
          v(2),     0, -v(0),
         -v(1),  v(0),     0;
    return S;
}

/// Build body-to-navigation DCM from Euler angles (ZYX convention).
///
/// Rotation order: Yaw (Z) → Pitch (Y) → Roll (X)
///
///        ┌ cψcθ   cψsθsφ−sψcφ   cψsθcφ+sψsφ ┐
/// C_b^n =│ sψcθ   sψsθsφ+cψcφ   sψsθcφ−cψsφ │
///        └ −sθ    cθsφ           cθcφ          ┘
///
/// where φ=roll, θ=pitch, ψ=yaw
inline Mat3 euler_to_dcm(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll),  sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw),   sy = std::sin(yaw);

    Mat3 C;
    C << cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr,
         sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr,
        -sp,     cp*sr,             cp*cr;
    return C;
}

/// Extract Euler angles from DCM (ZYX convention).
/// Returns (roll, pitch, yaw) in radians.
inline Vec3 dcm_to_euler(const Mat3& C) {
    double pitch = std::asin(-C(2, 0));
    double roll, yaw;

    if (std::abs(C(2, 0)) < 0.999) {
        roll = std::atan2(C(2, 1), C(2, 2));
        yaw  = std::atan2(C(1, 0), C(0, 0));
    } else {
        // Gimbal lock fallback
        roll = std::atan2(-C(1, 2), C(1, 1));
        yaw  = 0.0;
    }
    return {roll, pitch, yaw};
}

/// Wrap angle to [-π, π].
inline double wrap_pi(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

} // namespace uwb_imu
