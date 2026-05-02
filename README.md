# UWB-IMU-Fusion-Cpp

[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://isocpp.org/std/the-standard)
[![Eigen](https://img.shields.io/badge/Eigen-3.4-orange.svg)](https://eigen.tuxfamily.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Header-only C++17 library implementing a **15-state Extended Kalman Filter** for tightly-coupled UWB/IMU indoor positioning — with ZUPT detection, magnetometer heading fusion, and height constraints.

## Mathematical Architecture

### State Vector (15 states)

$$\mathbf{x} = \begin{bmatrix} \mathbf{p} \\ \mathbf{v} \\ \boldsymbol{\psi} \\ \mathbf{b}_a \\ \mathbf{b}_g \end{bmatrix} \in \mathbb{R}^{15}$$

| States | Description | Units |
|--------|-------------|-------|
| $\mathbf{p}$ (3) | Position (NED) | m |
| $\mathbf{v}$ (3) | Velocity (NED) | m/s |
| $\boldsymbol{\psi}$ (3) | Attitude (roll, pitch, yaw) | rad |
| $\mathbf{b}_a$ (3) | Accelerometer bias | m/s² |
| $\mathbf{b}_g$ (3) | Gyroscope bias | rad/s |

### Prediction (IMU Mechanization)

**Specific force transformation:**
$$\mathbf{a}^n = C_b^n (\mathbf{f}^b - \mathbf{b}_a) + \mathbf{g}^n$$

**State transition Jacobian (15×15):**

$$F = \begin{bmatrix} 0 & I & 0 & 0 & 0 \\ 0 & 0 & -[\mathbf{a}^n \times] & -C_b^n & 0 \\ 0 & 0 & 0 & 0 & -I \\ 0 & 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 & 0 \end{bmatrix}$$

**Covariance propagation:**
$$P_k = \Phi_k P_{k-1} \Phi_k^T + Q_d, \qquad \Phi_k = I + F \Delta t$$

### UWB Range Update

$$h(\mathbf{x}) = \|\mathbf{p} - \mathbf{p}_{\text{anchor}}\|, \qquad H = \frac{(\mathbf{p} - \mathbf{p}_{\text{anchor}})^T}{\|\mathbf{p} - \mathbf{p}_{\text{anchor}}\|}$$

### ZUPT (Zero Velocity Update)

$$h(\mathbf{x}) = \mathbf{v} = \mathbf{0}, \qquad H_{3 \times 15} = [0_{3 \times 3} \;\; I_{3 \times 3} \;\; 0_{3 \times 9}]$$

## Build

Requires **CMake ≥ 3.14** and a **C++17** compiler. Eigen is downloaded automatically.

```bash
git clone https://github.com/AmrFawzy-NavEng/UWB-IMU-Fusion-Cpp.git
cd UWB-IMU-Fusion-Cpp
mkdir build && cd build
cmake ..
cmake --build .
```

## Run

```bash
./uwb_imu_demo                         # Runs the EKF demo, outputs CSV
cd .. && python scripts/plot_results.py  # Generates plots from CSV
```

## Example Output

The demo simulates a pedestrian walking a rectangular path inside a 20×12m room with 8 UWB anchors at 200 Hz IMU + 20 Hz UWB ranging.

![Fusion Results](examples/fusion_results.png)

## Project Structure

```
UWB-IMU-Fusion-Cpp/
├── CMakeLists.txt                      # Build system (auto-fetches Eigen)
├── include/uwb_imu_fusion/
│   ├── types.h                         # Eigen aliases, ImuSample, UwbRange
│   ├── rotation.h                      # DCM ↔ Euler, skew-symmetric [v×]
│   ├── zupt.h                          # ZUPT stationary detector
│   └── ekf.h                           # 15-state EKF (prediction + updates)
├── examples/
│   └── uwb_imu_demo.cpp               # Self-contained demo with synthetic sensors
└── scripts/
    └── plot_results.py                 # Visualization from CSV output
```

## Measurement Update Models

| Sensor | Observation | Dimension | Noise Model |
|--------|-------------|-----------|-------------|
| UWB Range | $h = \\|p - anchor\\|$ | 1 | σ = 0.30 m |
| ZUPT | $h = v = 0$ | 3 | σ = 0.01 m/s |
| Height Lock | $h = p_z$ | 1 | σ = 0.10 m |
| Magnetometer | $h = \psi_{yaw}$ | 1 | σ = 10° |

## References

- Groves, P. D. (2013). *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems.* Artech House, Ch. 14.
- Titterton, D. H. & Weston, J. L. (2004). *Strapdown Inertial Navigation Technology.* IET, Ch. 12.
- Skog, I. et al. (2010). *Zero-Velocity Detection — An Algorithm Evaluation.* IEEE Trans. BME, 57(11).

## License

MIT — see [LICENSE](LICENSE) for details.
