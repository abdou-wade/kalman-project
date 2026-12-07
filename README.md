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
| Course reference EKF | ≈ 61 m | ≈ 70 m | ≈ 97° |
| Course reference UKF | 62.6 m | 70.8 m | 96.8° |
| **My EKF** | **0.22 m** | **0.43 m** | **0.29°** |
| **My UKF** | **0.23 m** | **0.40 m** | **0.27°** |

That's a **>99% reduction in position error**. The bonus profile 0 (lidar returns with **no landmark IDs**) gives the same numbers. The course baseline gets ~150 m there.

![Results](docs/results.png)

- **Top:** position error over the 500 s run (log scale). My filters stay under ~1 m, including inside the GPS-denied zones.
- **Bottom:** the gyro bias estimate starts at 0 and converges to the true −3.1°/s in about 10 s. Nobody gives the filter that value.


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
