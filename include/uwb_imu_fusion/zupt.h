#pragma once
// ============================================================================
// zupt.h — Zero Velocity Update (ZUPT) detector
// ============================================================================
//
// Detects stationary periods from IMU data by monitoring the variance
// of accelerometer and gyroscope readings within a sliding window.
//
// Reference:
//   Skog, I., Handel, P., Nilsson, J.O., Rantakokko, J. (2010).
//   "Zero-Velocity Detection — An Algorithm Evaluation."
//   IEEE Trans. Biomedical Engineering, 57(11).

#include "types.h"
#include <deque>
#include <cmath>

namespace uwb_imu {

struct ZuptConfig {
    int    window_size   = 25;     ///< Sliding window length [samples]
    double gyro_std_thr  = 0.6;   ///< Max gyro std for stationary [deg/s]
    double accel_std_thr = 0.05;  ///< Max accel std for stationary [m/s²]
};

class ZuptDetector {
public:
    explicit ZuptDetector(const ZuptConfig& cfg = {})
        : cfg_(cfg)
        , gyro_thr_rad_(cfg.gyro_std_thr * M_PI / 180.0) {}

    /// Add a new IMU sample and check for stationary condition.
    /// Returns true if the sensor is considered stationary.
    bool update(const Vec3& accel, const Vec3& gyro) {
        buffer_.push_back({accel, gyro});
        if (static_cast<int>(buffer_.size()) > cfg_.window_size)
            buffer_.pop_front();

        if (static_cast<int>(buffer_.size()) < cfg_.window_size)
            return false;

        // Compute per-axis standard deviation
        Vec3 acc_mean = Vec3::Zero(), gyr_mean = Vec3::Zero();
        for (const auto& s : buffer_) {
            acc_mean += s.accel;
            gyr_mean += s.gyro;
        }
        acc_mean /= buffer_.size();
        gyr_mean /= buffer_.size();

        Vec3 acc_var = Vec3::Zero(), gyr_var = Vec3::Zero();
        for (const auto& s : buffer_) {
            Vec3 da = s.accel - acc_mean;
            Vec3 dg = s.gyro  - gyr_mean;
            acc_var += da.cwiseProduct(da);
            gyr_var += dg.cwiseProduct(dg);
        }
        acc_var /= buffer_.size();
        gyr_var /= buffer_.size();

        double acc_std = std::sqrt(acc_var.mean());
        double gyr_std = std::sqrt(gyr_var.mean());

        return (gyr_std < gyro_thr_rad_) && (acc_std < cfg_.accel_std_thr);
    }

private:
    struct Sample { Vec3 accel, gyro; };

    ZuptConfig           cfg_;
    double               gyro_thr_rad_;
    std::deque<Sample>   buffer_;
};

} // namespace uwb_imu
