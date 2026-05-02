// ============================================================================
// uwb_imu_demo.cpp — Synthetic UWB/IMU tight integration demonstration
// ============================================================================
//
// Simulates a pedestrian walking a rectangular path inside a room with
// UWB anchors, fuses noisy IMU + UWB range data via the 15-state EKF,
// and outputs CSV files for visualization.
//
// No external data required — fully self-contained.

#include "uwb_imu_fusion/ekf.h"
#include <fstream>
#include <random>
#include <iostream>
#include <iomanip>

using namespace uwb_imu;

// ── Synthetic Scene Configuration ───────────────────────────────────────────

AnchorConfig create_room_anchors() {
    // 8 anchors in a 20×12m room at ~2m height
    AnchorConfig anchors;
    anchors.add({0.0,  0.0,  2.0});   // 0: Corner NW
    anchors.add({20.0, 0.0,  2.0});   // 1: Corner NE
    anchors.add({20.0, 12.0, 2.0});   // 2: Corner SE
    anchors.add({0.0,  12.0, 2.0});   // 3: Corner SW
    anchors.add({10.0, 0.0,  2.0});   // 4: Mid N
    anchors.add({10.0, 12.0, 2.0});   // 5: Mid S
    anchors.add({0.0,  6.0,  2.0});   // 6: Mid W
    anchors.add({20.0, 6.0,  2.0});   // 7: Mid E
    return anchors;
}

/// Generate a rectangular walking trajectory.
/// Returns waypoints as (x, y) with constant speed segments.
struct TruthState {
    double time;
    Vec3   pos;
    Vec3   vel;
    double yaw;
};

std::vector<TruthState> generate_trajectory(double duration, double speed) {
    std::vector<TruthState> traj;
    double dt = 0.005;  // 200 Hz truth

    // Waypoints: rectangular path
    struct WP { double x, y; };
    std::vector<WP> waypoints = {
        {3.0, 3.0}, {17.0, 3.0}, {17.0, 9.0}, {3.0, 9.0}, {3.0, 3.0}
    };

    double t = 0.0;
    int wp_idx = 0;
    double px = waypoints[0].x, py = waypoints[0].y;

    while (t < duration && wp_idx < (int)waypoints.size() - 1) {
        double tx = waypoints[wp_idx + 1].x - px;
        double ty = waypoints[wp_idx + 1].y - py;
        double dist = std::sqrt(tx*tx + ty*ty);

        if (dist < 0.1) {
            wp_idx++;
            continue;
        }

        double vx = speed * tx / dist;
        double vy = speed * ty / dist;
        double yaw = std::atan2(vy, vx);

        TruthState s;
        s.time = t;
        s.pos = Vec3(px, py, 0.0);
        s.vel = Vec3(vx, vy, 0.0);
        s.yaw = yaw;
        traj.push_back(s);

        px += vx * dt;
        py += vy * dt;
        t  += dt;
    }

    return traj;
}

// ── Main ────────────────────────────────────────────────────────────────────

int main() {
    std::cout << "=== UWB/IMU Tight Integration Demo ===\n\n";

    // Setup
    auto anchors = create_room_anchors();
    auto truth   = generate_trajectory(60.0, 1.2);  // 60s at 1.2 m/s

    std::cout << "Room:      20m x 12m, " << anchors.count() << " anchors\n";
    std::cout << "Trajectory: " << truth.size() << " samples, "
              << truth.back().time << "s\n\n";

    // Configure EKF
    FusionConfig cfg;
    cfg.imu_rate    = 200.0;
    cfg.sigma_uwb   = 0.30;
    cfg.sigma_accel  = 0.15;
    cfg.sigma_gyro   = 0.005;

    TightlyCoupledEKF ekf(cfg);
    ekf.initialize(truth[0].pos, truth[0].vel,
                   Vec3(0, 0, truth[0].yaw));

    // Noise generators
    std::mt19937 rng(42);
    std::normal_distribution<double> acc_noise(0, 0.15);
    std::normal_distribution<double> gyr_noise(0, 0.005);
    std::normal_distribution<double> uwb_noise(0, 0.30);

    // Output files
    std::ofstream f_nav("nav_solution.csv");
    std::ofstream f_truth("ground_truth.csv");
    f_nav   << "time,px,py,pz,vx,vy,vz,roll,pitch,yaw,pos_std_x,pos_std_y\n";
    f_truth << "time,px,py,pz\n";

    // UWB measurement scheduling
    double uwb_interval = 0.05;  // 20 Hz
    double next_uwb_time = 0.0;
    int    uwb_anchor_cycle = 0;

    // ── Main Loop ───────────────────────────────────────────────────────
    double pos_err_sum = 0.0;
    int    pos_err_n   = 0;

    for (size_t i = 0; i < truth.size(); i++) {
        const auto& gt = truth[i];

        // ── Generate synthetic IMU ──────────────────────────────────
        // True specific force (body frame):
        //   In NED, gravity = [0, 0, +g], so accelerometer reads
        //   f = a_true - g = [0, 0, -g] when stationary (pointing up)
        //
        // For walking at constant speed on flat ground:
        //   True accel ≈ 0, so f ≈ [0, 0, -g] in nav frame
        //   Rotate to body frame: f_body = C_n^b * [0, 0, -g]
        Mat3 C_bn = euler_to_dcm(0, 0, gt.yaw);
        Mat3 C_nb = C_bn.transpose();
        Vec3 f_true_nav = Vec3(0, 0, -GRAVITY);  // Sensed specific force in nav
        Vec3 f_body = C_nb * f_true_nav;

        Vec3 gyro_true = Vec3::Zero();
        // Add yaw rate when turning (finite difference)
        if (i > 0) {
            double dyaw = truth[i].yaw - truth[i-1].yaw;
            dyaw = std::atan2(std::sin(dyaw), std::cos(dyaw));
            gyro_true(2) = dyaw / 0.005;
        }

        ImuSample imu;
        imu.time  = gt.time;
        imu.accel = f_body + Vec3(acc_noise(rng), acc_noise(rng), acc_noise(rng));
        imu.gyro  = gyro_true + Vec3(gyr_noise(rng), gyr_noise(rng), gyr_noise(rng));

        // ── EKF Predict ─────────────────────────────────────────────
        ekf.predict(imu);

        // ── Height constraint (flat floor) ──────────────────────────
        ekf.update_height(0.0);

        // ── UWB Range Updates (cycle through anchors at 20 Hz) ──────
        if (gt.time >= next_uwb_time) {
            int aid = uwb_anchor_cycle % anchors.count();
            double true_range = (gt.pos - anchors[aid]).norm();
            double meas_range = true_range + uwb_noise(rng);

            if (meas_range > 0.1) {
                ekf.update_uwb(meas_range, aid, anchors);
            }

            uwb_anchor_cycle++;
            next_uwb_time += uwb_interval;
        }

        // ── Record ──────────────────────────────────────────────────
        Vec3 p = ekf.position();
        Vec3 v = ekf.velocity();
        Vec3 pstd = ekf.position_std();

        f_nav << std::fixed << std::setprecision(4)
               << gt.time << "," << p(0) << "," << p(1) << "," << p(2) << ","
               << v(0) << "," << v(1) << "," << v(2) << ","
               << ekf.roll() * 180/M_PI << ","
               << ekf.pitch() * 180/M_PI << ","
               << ekf.yaw() * 180/M_PI << ","
               << pstd(0) << "," << pstd(1) << "\n";

        f_truth << std::fixed << std::setprecision(4)
                << gt.time << "," << gt.pos(0) << "," << gt.pos(1)
                << "," << gt.pos(2) << "\n";

        // Position error
        double err = (p - gt.pos).head<2>().norm();  // 2D error
        pos_err_sum += err;
        pos_err_n++;
    }

    f_nav.close();
    f_truth.close();

    // ── Summary ─────────────────────────────────────────────────────────
    double rmse = pos_err_sum / pos_err_n;
    std::cout << "\n--- Results ---\n";
    std::cout << "  IMU predictions:  " << ekf.predict_count() << "\n";
    std::cout << "  UWB updates:      " << ekf.uwb_count() << "\n";
    std::cout << "  ZUPT updates:     " << ekf.zupt_count() << "\n";
    std::cout << "  Mean 2D error:    " << std::fixed << std::setprecision(3)
              << rmse << " m\n";
    std::cout << "  Final position:   ["
              << ekf.position().transpose() << "]\n";
    std::cout << "  Final pos std:    ["
              << ekf.position_std().transpose() << "]\n";
    std::cout << "\nCSV saved: nav_solution.csv, ground_truth.csv\n";
    std::cout << "Run: python scripts/plot_results.py\n";

    return 0;
}
