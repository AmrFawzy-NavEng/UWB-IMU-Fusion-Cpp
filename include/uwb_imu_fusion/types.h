#pragma once
// ============================================================================
// types.h — Eigen type aliases and data structures
// ============================================================================

#include <Eigen/Dense>
#include <vector>

namespace uwb_imu {

// ── Eigen Aliases ───────────────────────────────────────────────────────────
using Vec3   = Eigen::Vector3d;
using Vec15  = Eigen::Matrix<double, 15, 1>;
using Mat3   = Eigen::Matrix3d;
using Mat15  = Eigen::Matrix<double, 15, 15>;
using MatX   = Eigen::MatrixXd;
using RowVec = Eigen::Matrix<double, 1, 15>;

// ── Sensor Data ─────────────────────────────────────────────────────────────

/// Raw IMU measurement (body frame)
struct ImuSample {
    double time;         ///< Timestamp [s]
    Vec3   accel;        ///< Specific force [m/s²] (body frame)
    Vec3   gyro;         ///< Angular rate [rad/s] (body frame)
};

/// UWB range measurement to a known anchor
struct UwbRange {
    double time;         ///< Timestamp [s]
    int    anchor_id;    ///< Anchor index
    double range;        ///< Measured range [m]
};

/// Anchor configuration
struct AnchorConfig {
    std::vector<Vec3> positions;    ///< Anchor positions in navigation frame [m]

    void add(const Vec3& pos) { positions.push_back(pos); }

    const Vec3& operator[](int id) const { return positions.at(id); }
    int count() const { return static_cast<int>(positions.size()); }
};

// ── EKF State Definition ────────────────────────────────────────────────────

/// 15-state vector layout:
///   [0:3]   position      [m]       (North, East, Down)
///   [3:6]   velocity      [m/s]     (North, East, Down)
///   [6:9]   attitude      [rad]     (roll, pitch, yaw — Euler ZYX)
///   [9:12]  accel bias    [m/s²]    (body frame)
///   [12:15] gyro bias     [rad/s]   (body frame)
///
/// Reference frames:
///   Navigation: NED (North-East-Down)
///   Body:       Forward-Right-Down (FRD)

constexpr int STATE_DIM = 15;
constexpr int POS_IDX   = 0;
constexpr int VEL_IDX   = 3;
constexpr int ATT_IDX   = 6;
constexpr int BA_IDX    = 9;
constexpr int BG_IDX    = 12;

constexpr double GRAVITY = 9.80665;  ///< Standard gravity [m/s²]

} // namespace uwb_imu
