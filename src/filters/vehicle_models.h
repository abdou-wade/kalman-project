// ------------------------------------------------------------------------------- //
// Estimation Project -  2D Vehicle State Estimation (EKF & UKF)
//
// System model (shared by the EKF and the UKF):
//   - process model:            x_k = f(x_{k-1}, u_k, w_k)
//   - lidar measurement model:  z   = h(x, v)
// The GPS model is linear (z = H x + v) and lives in the GPS update.
// ------------------------------------------------------------------------------- //

#ifndef INCLUDE_CAPSTONE_VEHICLE_MODELS_H
#define INCLUDE_CAPSTONE_VEHICLE_MODELS_H

#include <Eigen/Dense>

// Vehicle Process Model: x_k = f(x_{k-1}, u_k, w_k)
//   state   = [PX, PY, PSI, V, BIAS] at time k-1
//   psi_dot = gyro measurement r_gyro (the input u_k)
//   dt      = time step
//   noise   = [w_g, w_a, w_b] (zero for the EKF prediction, from the sigma point for the UKF)
// NOTE: the heading is NOT wrapped here, so the EKF Jacobian differences and the
//       UKF sigma points stay smooth. The caller wraps the heading afterwards.
Eigen::VectorXd vehicleProcessModel(const Eigen::VectorXd& state, double psi_dot, double dt, const Eigen::VectorXd& noise);

// Lidar Measurement Model: z = h(x) + v for ONE landmark at (beacon_x, beacon_y)
//   state = [PX, PY, PSI, V, BIAS], noise = [v_r, v_theta] (zero for the EKF)
//   returns [range, bearing], the bearing is relative to the vehicle heading
Eigen::VectorXd lidarMeasurementModel(const Eigen::VectorXd& state, const Eigen::VectorXd& noise, double beacon_x, double beacon_y);

#endif  // INCLUDE_CAPSTONE_VEHICLE_MODELS_H
