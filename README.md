# EKF & UKF Sensor Fusion for an Autonomous Ground Vehicle (C++)

Real-time estimation of a vehicle's **position, heading, speed and gyro bias** by fusing a **gyroscope, GPS and lidar**, with an **unknown starting state** and **sensors that are not fully relaible**: GPS faults, a GPS-denied zone, a biased gyro, and lidar returns without landmark IDs.

I built both an **Extended Kalman Filter** and an **Unscented Kalman Filter** from scratch in C++ (Eigen), on top of the simulator from the *Advanced Kalman Filtering and Sensor Fusion* course (Dr. Steven Dumble). The filter never sees the true state. It only uses sensor data.

| EKF | UKF |
|---|---|
| ![EKF demo](docs/capstone_demo.gif) | ![UKF demo](docs/capstone_demo_ukf.gif) |

*Project profile 9: white × = GPS (including faulty readings), yellow lines = lidar returns, green = true path, red = filter estimate + covariance ellipse, orange circle = GPS-denied zone.*

---

## Results

On the capstone profile (faulty GPS, GPS-denied area, gyro bias −3.1°/s, unknown start), compared with the course's reference filters:

| Filter | X RMSE | Y RMSE | Heading RMSE |
|---|---|---|---|
|  reference EKF | ≈ 61 m | ≈ 70 m | ≈ 97° |
|  reference UKF | 62.6 m | 70.8 m | 96.8° |
| **My EKF** | **0.22 m** | **0.43 m** | **0.29°** |
| **My UKF** | **0.23 m** | **0.40 m** | **0.27°** |

Compared with the  reference filter, position error drops from tens of meters to under half a meter. The gap is large mainly because the reference filter doesn't handle faulty GPS, an unknown start or gyro bias, which is exactly what this project adds. Profile 0 (lidar returns without landmark IDs) gives the same results.

![Trajectory](docs/trajectory.png)

- The estimate stays on the true path, including through the GPS-denied zone.
- All 187 faulty GPS readings (reported at (0, 0)) are rejected by the NIS gate.
- Zoom: the GPS scatters about 3 m, and the estimate stays on the path.

### All 10 profiles (X / Y RMSE in m, heading RMSE in deg)

| Profile | Sensors / scenario | My EKF | My UKF |
|---|---|---|---|
| 1 | GPS + gyro, constant velocity | 2.74 / 3.00, 5.44° | 2.72 / 2.99, 5.39° |
| 2 | GPS + gyro, non-zero start | 2.77 / 3.11, 5.44° | 2.77 / 3.13, 5.31° |
| 3 | GPS + gyro, constant speed | 1.57 / 2.24, 5.60° | 1.53 / 2.22, 5.54° |
| 4 | GPS + gyro, variable speed | 1.84 / 2.50, 6.32° | 1.80 / 2.48, 6.10° |
| 5 | + lidar | 0.32 / 0.32, 0.11° | 0.32 / 0.32, 0.11° |
| 6 | + lidar | 0.39 / 0.43, 0.84° | 0.38 / 0.44, 0.82° |
| 7 | + lidar | 0.17 / 0.24, 0.11° | 0.17 / 0.24, 0.11° |
| 8 | + lidar | 0.18 / 0.28, 0.11° | 0.18 / 0.28, 0.11° |
| **9** | **Main project scenario** | **0.22 / 0.43, 0.29°** | **0.23 / 0.40, 0.27°** |
| **0** | **Main scenario, no lidar IDs** | **0.22 / 0.43, 0.29°** | **0.23 / 0.40, 0.27°** |

The EKF runs **2–3× faster** than the UKF (profile 9: 66 ms vs 151 ms for the full run) with the same accuracy.


---

## What I built

**State:** `x = [pₓ, p_y, ψ, V, b]`. The gyro bias `b` is augmented into the state so the filter estimates it online.

**Models**
- **Process (predict, 10 Hz, gyro as input):** `pₓ += Δt·V cos ψ`, `p_y += Δt·V sin ψ`, `ψ += Δt·(r_gyro − b)`, `V += Δt·w_a`, `b += Δt·w_b`
- **GPS (1 Hz):** linear, `z = [pₓ, p_y] + v`
- **Lidar (10 Hz):** nonlinear range and bearing to known landmarks

**Filters**
- **EKF:** Jacobians computed **numerically** (forward difference, with angle wrapping), `P = F P Fᵀ + L Q Lᵀ`
- **UKF:** augmented sigma points (17 for predict, 15 for the lidar update), Cholesky, and **angle-aware weighted means**

**Making it robust (the actual capstone)**
1. **Delayed initialization:** position from two consistent GPS fixes. Heading from lidar bearings (weighted circular mean), or from a **best-fit heading search** when landmarks have no IDs.
2. **GPS fault detection:** **NIS / χ² gate** (`νᵀ S⁻¹ ν < 5.99`, 95%, 2 DOF), with a looser gate (13.82) until heading converges.
3. **Data association:** nearest-neighbor by minimum NIS when the lidar can't tell which landmark it sees.
4. **Tuning with NIS:** average NIS ≈ 2 (= measurement dimension). Raising accel noise 1 → 2 m/s² fixed a gate lockout where good GPS was being rejected.

**Code design:** a shared base class `KalmanFilter` holds initialization, GPS gating, data association and the update. `ExtendedKalmanFilter` and `UnscentedKalmanFilter` only override `predict()` and `computeLidarInnovation()`. Also I can switch filters live with **E / U**.

```
src/filters/
├── filter_config.h       # Tunable parameters (noise, gates, init thresholds)
├── vehicle_models.*      # process model + lidar measurement model
├── kalman_filter.*       # base class: init, GPS gate, data association, update
├── ekf.*                 # numerical Jacobians, EKF predict + lidar innovation
└── ukf.*                 # sigma points, UKF predict + lidar innovation
```

---

## Build & run (Ubuntu)

```bash
sudo apt install build-essential cmake libeigen3-dev libsdl2-dev libsdl2-ttf-dev
mkdir build && cd build
cmake ..
make
./AKFSFSimulation
```

| Key | Action |
|---|---|
| `1`–`9`, `0` | Motion profile (9 = capstone, 0 = capstone without lidar IDs) |
| `E` / `U` | Switch to EKF / UKF |
| `r` | Reset |
| `space` | Pause |
| `+` / `-` | Zoom |
| `[` / `]` | Speed |

Read the RMSE when the run says **FINISHED**. It's a running average.

---

## Credits

The simulator (display, sensors, vehicle, profiles) comes from the *Advanced Kalman Filtering and Sensor Fusion* course by Dr. Steven Dumble (Technitute), GPL-3.0. Everything in `src/filters/`, and the filter-switching changes in `simulation.*` and `main.cpp`, is my work.
