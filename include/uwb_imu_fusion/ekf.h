#pragma once
// ============================================================================
// ekf.h — 15-State Extended Kalman Filter for UWB/IMU Tight Integration
// ============================================================================
//
// State vector (15):
//   x = [p(3), v(3), ψ(3), b_a(3), b_g(3)]
//
// Measurement models:
//   - UWB range:    h(x) = ‖p − anchor‖         (nonlinear)
//   - ZUPT:         h(x) = v = 0                 (linear)
//   - Height lock:  h(x) = p_z = z_ref           (linear)
//   - Mag heading:  h(x) = ψ_yaw = ψ_mag        (linear in yaw)
//
// State transition Jacobian F (15×15):
//
//       pos   vel   att       b_a     b_g
// pos [ 0     I     0         0       0   ]
// vel [ 0     0    −[a^n×]   −C_b^n   0   ]
// att [ 0     0     0         0      −I   ]
// b_a [ 0     0     0         0       0   ]
// b_g [ 0     0     0         0       0   ]
//
// where [a^n×] is the skew-symmetric of nav-frame specific force,
// and C_b^n is the body-to-navigation DCM.
//
// References:
//   Groves, P. D. (2013). "Principles of GNSS, Inertial, and
//     Multisensor Integrated Navigation Systems." Ch. 14.
//   Titterton, D. H. & Weston, J. L. (2004). "Strapdown Inertial
//     Navigation Technology." Ch. 12.

#include "types.h"
#include "rotation.h"
#include "zupt.h"
#include <iostream>
#include <iomanip>
#include <cmath>

namespace uwb_imu {

// ── Filter Configuration ────────────────────────────────────────────────────

struct FusionConfig {
    double imu_rate  = 200.0;       ///< IMU sample rate [Hz]

    // Process noise spectral densities
    double sigma_accel  = 0.1;      ///< Accelerometer noise [m/s²/√Hz]
    double sigma_gyro   = 0.01;     ///< Gyroscope noise [rad/s/√Hz]
    double sigma_ba     = 1e-4;     ///< Accel bias random walk [m/s²·√Hz]
    double sigma_bg     = 1e-5;     ///< Gyro bias random walk [rad/s·√Hz]

    // Measurement noise
    double sigma_uwb    = 0.30;     ///< UWB range std dev [m]
    double sigma_zupt   = 0.01;     ///< ZUPT velocity noise [m/s]
    double sigma_height = 0.10;     ///< Height constraint std dev [m]
    double sigma_mag    = 10.0;     ///< Magnetometer heading std dev [deg]

    // ZUPT
    ZuptConfig zupt;

    // Initial uncertainties
    double init_pos_std = 1.0;      ///< Initial position std [m]
    double init_vel_std = 0.1;      ///< Initial velocity std [m/s]
    double init_att_std = 5.0;      ///< Initial attitude std [deg]
    double init_ba_std  = 0.05;     ///< Initial accel bias std [m/s²]
    double init_bg_std  = 0.01;     ///< Initial gyro bias std [rad/s]
};

// ── EKF Implementation ─────────────────────────────────────────────────────

class TightlyCoupledEKF {
public:
    explicit TightlyCoupledEKF(const FusionConfig& cfg = {})
        : cfg_(cfg)
        , dt_(1.0 / cfg.imu_rate)
        , zupt_(cfg.zupt)
    {
        x_.setZero();
        P_ = build_initial_P();
        Q_ = build_process_noise();
        g_nav_ = Vec3(0.0, 0.0, GRAVITY);   // NED: gravity points down (+z)
    }

    /// Initialize state from known position and (optionally) attitude.
    void initialize(const Vec3& pos, const Vec3& vel = Vec3::Zero(),
                    const Vec3& euler_rad = Vec3::Zero()) {
        x_.segment<3>(POS_IDX) = pos;
        x_.segment<3>(VEL_IDX) = vel;
        x_.segment<3>(ATT_IDX) = euler_rad;
        // Biases start at zero (estimated online)
    }

    // ─── Prediction ─────────────────────────────────────────────────────

    /// IMU prediction step with proper Jacobian-based covariance propagation.
    ///
    /// 1. Compensate raw IMU for estimated biases
    /// 2. Integrate attitude (Euler angle rates)
    /// 3. Transform specific force to navigation frame
    /// 4. Integrate velocity and position
    /// 5. Build state transition Jacobian F
    /// 6. Propagate covariance: P = Φ·P·Φᵀ + Q
    void predict(const ImuSample& imu) {
        // Bias compensation
        Vec3 accel = imu.accel - x_.segment<3>(BA_IDX);
        Vec3 gyro  = imu.gyro  - x_.segment<3>(BG_IDX);

        // Attitude integration (Euler angles += body rates × dt)
        // Note: This is valid for small dt and moderate attitudes.
        // For aggressive maneuvers, quaternion integration is preferred.
        x_.segment<3>(ATT_IDX) += gyro * dt_;

        // Body-to-nav DCM from current Euler angles
        double roll  = x_(ATT_IDX + 0);
        double pitch = x_(ATT_IDX + 1);
        double yaw   = x_(ATT_IDX + 2);
        Mat3 C_bn = euler_to_dcm(roll, pitch, yaw);

        // Specific force in navigation frame
        Vec3 accel_nav = C_bn * accel + g_nav_;

        // Velocity and position integration (2nd-order Taylor)
        x_.segment<3>(VEL_IDX) += accel_nav * dt_;
        x_.segment<3>(POS_IDX) += x_.segment<3>(VEL_IDX) * dt_
                                 + 0.5 * accel_nav * dt_ * dt_;

        // ── Build state transition Jacobian F (15×15) ───────────────
        Mat15 F = Mat15::Zero();

        // ∂ṗ/∂v = I
        F.block<3,3>(POS_IDX, VEL_IDX) = Mat3::Identity();

        // ∂v̇/∂ψ = −[a_nav×]  (skew-symmetric of nav-frame accel)
        F.block<3,3>(VEL_IDX, ATT_IDX) = -skew(accel_nav);

        // ∂v̇/∂b_a = −C_b^n
        F.block<3,3>(VEL_IDX, BA_IDX) = -C_bn;

        // ∂ψ̇/∂b_g = −I
        F.block<3,3>(ATT_IDX, BG_IDX) = -Mat3::Identity();

        // ── Discrete state transition: Φ = I + F·dt ─────────────────
        Mat15 Phi = Mat15::Identity() + F * dt_;

        // ── Covariance propagation: P = Φ·P·Φᵀ + Q ─────────────────
        P_ = Phi * P_ * Phi.transpose() + Q_;

        // ── ZUPT check ──────────────────────────────────────────────
        if (zupt_.update(imu.accel, imu.gyro)) {
            apply_zupt();
            zupt_count_++;
        }

        predict_count_++;
    }

    // ─── Measurement Updates ────────────────────────────────────────────

    /// UWB range measurement update.
    ///
    /// Measurement model: h(x) = ‖p − anchor‖
    /// Jacobian:          H = [(p − anchor)ᵀ / ‖p − anchor‖, 0₁ₓ₁₂]
    void update_uwb(double range_meas, int anchor_id,
                    const AnchorConfig& anchors) {
        Vec3 anchor_pos = anchors[anchor_id];
        Vec3 pos = x_.segment<3>(POS_IDX);
        Vec3 delta = pos - anchor_pos;
        double dist_est = delta.norm();

        if (dist_est < 0.01) return;  // Degenerate geometry

        // Residual
        double residual = range_meas - dist_est;

        // Jacobian (1×15)
        RowVec H = RowVec::Zero();
        H.segment<3>(POS_IDX) = (delta / dist_est).transpose();

        // Measurement noise
        double R = cfg_.sigma_uwb * cfg_.sigma_uwb;

        // Kalman update
        kalman_update_scalar(H, residual, R);

        uwb_count_++;
    }

    /// Magnetometer heading update.
    ///
    /// Extracts yaw from body-frame magnetometer reading (2D heading).
    /// Only updates the yaw component of attitude.
    void update_mag(const Vec3& mag_body) {
        double norm = mag_body.norm();
        if (norm < 1e-6) return;

        Vec3 mag = mag_body / norm;

        // Measured yaw from magnetometer (NED frame: yaw = atan2(-my, mx))
        double yaw_meas = std::atan2(-mag(1), mag(0));
        double yaw_curr = x_(ATT_IDX + 2);

        // Residual with wrap-around
        double residual = wrap_pi(yaw_meas - yaw_curr);

        // Jacobian (1×15): observes yaw only
        RowVec H = RowVec::Zero();
        H(ATT_IDX + 2) = 1.0;

        // Measurement noise
        double sigma_rad = cfg_.sigma_mag * M_PI / 180.0;
        double R = sigma_rad * sigma_rad;

        kalman_update_scalar(H, residual, R);
    }

    /// Height constraint update (floor assumption: z = z_ref).
    void update_height(double z_ref = 0.0) {
        double residual = z_ref - x_(POS_IDX + 2);

        RowVec H = RowVec::Zero();
        H(POS_IDX + 2) = 1.0;

        double R = cfg_.sigma_height * cfg_.sigma_height;

        kalman_update_scalar(H, residual, R);
    }

    // ─── Accessors ──────────────────────────────────────────────────────

    Vec3 position()    const { return x_.segment<3>(POS_IDX); }
    Vec3 velocity()    const { return x_.segment<3>(VEL_IDX); }
    Vec3 attitude()    const { return x_.segment<3>(ATT_IDX); }
    Vec3 accel_bias()  const { return x_.segment<3>(BA_IDX);  }
    Vec3 gyro_bias()   const { return x_.segment<3>(BG_IDX);  }

    double roll()  const { return x_(ATT_IDX + 0); }
    double pitch() const { return x_(ATT_IDX + 1); }
    double yaw()   const { return x_(ATT_IDX + 2); }

    const Vec15& state()      const { return x_; }
    const Mat15& covariance() const { return P_; }

    Vec3 position_std() const {
        return P_.diagonal().segment<3>(POS_IDX).cwiseSqrt();
    }
    Vec3 velocity_std() const {
        return P_.diagonal().segment<3>(VEL_IDX).cwiseSqrt();
    }

    int predict_count() const { return predict_count_; }
    int uwb_count()     const { return uwb_count_;     }
    int zupt_count()    const { return zupt_count_;     }

private:
    // ─── Kalman Update (scalar measurement) ─────────────────────────────

    /// Generic scalar Kalman measurement update.
    /// Handles H(1×15), scalar residual, scalar R.
    void kalman_update_scalar(const RowVec& H, double residual, double R) {
        // Innovation covariance: S = H·P·Hᵀ + R (scalar)
        double S = (H * P_ * H.transpose())(0, 0) + R;

        // Kalman gain: K = P·Hᵀ / S (15×1)
        Vec15 K = P_ * H.transpose() / S;

        // State update
        x_ += K * residual;

        // Covariance update (Joseph form for numerical stability):
        // P = (I − K·H)·P·(I − K·H)ᵀ + K·R·Kᵀ
        Mat15 IKH = Mat15::Identity() - K * H;
        P_ = IKH * P_ * IKH.transpose() + R * K * K.transpose();
    }

    // ─── ZUPT Update ────────────────────────────────────────────────────

    /// Zero Velocity Update: observe v = 0 when stationary.
    void apply_zupt() {
        Vec3 vel = x_.segment<3>(VEL_IDX);
        Vec3 residual = -vel;  // z - h(x) = 0 - v

        // H (3×15): identity block at velocity states
        Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
        H.block<3,3>(0, VEL_IDX) = Mat3::Identity();

        // Measurement noise
        Mat3 R = Mat3::Identity() * (cfg_.sigma_zupt * cfg_.sigma_zupt);

        // Innovation covariance
        Mat3 S = H * P_ * H.transpose() + R;

        // Kalman gain (15×3)
        Eigen::Matrix<double, 15, 3> K = P_ * H.transpose() * S.inverse();

        // State and covariance update
        x_ += K * residual;
        Mat15 IKH = Mat15::Identity() - K * H;
        P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
    }

    // ─── Initialization Helpers ─────────────────────────────────────────

    Mat15 build_initial_P() const {
        Vec15 diag;
        double d2r = M_PI / 180.0;
        diag.segment<3>(POS_IDX).setConstant(cfg_.init_pos_std * cfg_.init_pos_std);
        diag.segment<3>(VEL_IDX).setConstant(cfg_.init_vel_std * cfg_.init_vel_std);
        diag.segment<3>(ATT_IDX).setConstant((cfg_.init_att_std * d2r) *
                                              (cfg_.init_att_std * d2r));
        diag.segment<3>(BA_IDX).setConstant(cfg_.init_ba_std * cfg_.init_ba_std);
        diag.segment<3>(BG_IDX).setConstant(cfg_.init_bg_std * cfg_.init_bg_std);
        return diag.asDiagonal();
    }

    Mat15 build_process_noise() const {
        Vec15 diag;
        // Q = σ² · dt (discrete-time approximation)
        diag.segment<3>(POS_IDX).setConstant(1e-6 * dt_);  // Position (driven by vel)
        diag.segment<3>(VEL_IDX).setConstant(cfg_.sigma_accel * cfg_.sigma_accel * dt_);
        diag.segment<3>(ATT_IDX).setConstant(cfg_.sigma_gyro * cfg_.sigma_gyro * dt_);
        diag.segment<3>(BA_IDX).setConstant(cfg_.sigma_ba * cfg_.sigma_ba * dt_);
        diag.segment<3>(BG_IDX).setConstant(cfg_.sigma_bg * cfg_.sigma_bg * dt_);
        return diag.asDiagonal();
    }

    // ─── Members ────────────────────────────────────────────────────────

    FusionConfig   cfg_;
    double         dt_;
    Vec15          x_;          ///< State vector
    Mat15          P_;          ///< Error covariance
    Mat15          Q_;          ///< Process noise (discrete)
    Vec3           g_nav_;      ///< Gravity in NED [0, 0, +g]
    ZuptDetector   zupt_;

    int predict_count_ = 0;
    int uwb_count_     = 0;
    int zupt_count_    = 0;
};

} // namespace uwb_imu
