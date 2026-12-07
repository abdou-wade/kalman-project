// ------------------------------------------------------------------------------- //
// EstimationProject -  2D Vehicle State Estimation (EKF & UKF)
//
// Extended Kalman Filter: prediction and lidar innovation (cause lidar is non linear Gps is linear )
// (everything else is shared in kalman_filter.cpp)
// ------------------------------------------------------------------------------- //

#include "ekf.h"
#include "filter_config.h"
#include "vehicle_models.h"
#include "utils.h"

#include <functional>

// ----------------------------------------------------------------------- //
// USEFUL HELPER FUNCTIONS

// Numerical Jacobian (State Jacobian Algorithm i didn't do it by hand to avoid mistake )
//   func        = the function y = f(x) to differentiate (all other inputs held fixed)
//   x0          = the point to evaluate the Jacobian at (X_0)
//   angle_index = index of an output that is an angle (wrap its difference), -1 if none
//
//   (1) select the perturbation amount Delta x   -> JACOBIAN_DELTA
//   (2) calculate the initial output Y_0 = f(X_0)
//   (3) for each element i of x:
//         X_i = X_0 + Delta x on element i only
//         Y_i = f(X_i)
//         column i of the Jacobian = (Y_i - Y_0) / Delta x
static MatrixXd numericalJacobian(const std::function<VectorXd(const VectorXd&)>& func, const VectorXd& x0, int angle_index)
{
    // (2) Initial output
    VectorXd y0 = func(x0);
    MatrixXd jacobian = MatrixXd::Zero(y0.size(), x0.size());

    // (3) One column per input element
    for (int i = 0; i < x0.size(); ++i)
    {
        VectorXd xi = x0;
        xi(i) += JACOBIAN_DELTA;                              // perturb element i only

        VectorXd dy = func(xi) - y0;                          // Y_i - Y_0
        if (angle_index >= 0)
        {
            dy(angle_index) = wrapAngle(dy(angle_index));     // a jump across +/-pi would give ~2pi/delta
        }
        jacobian.col(i) = dy / JACOBIAN_DELTA;
    }
    return jacobian;
}

// ----------------------------------------------------------------------- //
// PREDICTION STEP (EKF)
// State vector [PX, PY, PSI, V, BIAS], input u_k = psi_dot (gyro)
void ExtendedKalmanFilter::predict(VectorXd& state, MatrixXd& cov, double psi_dot, double dt)
{
    // Process noise covariance Q = diag(sigma_g^2, sigma_a^2, sigma_b^2) (3x3)
    MatrixXd Q = MatrixXd::Zero(NUM_PROCESS_NOISE, NUM_PROCESS_NOISE);
    Q(0,0) = GYRO_STD*GYRO_STD;
    Q(1,1) = ACCEL_STD*ACCEL_STD;
    Q(2,2) = GYRO_BIAS_STD*GYRO_BIAS_STD;

    VectorXd zero_noise = VectorXd::Zero(NUM_PROCESS_NOISE);

    // Jacobian df/dx (5x5) -> perturb the STATE, noise held at zero 
    auto f_x = [&](const VectorXd& x){ return vehicleProcessModel(x, psi_dot, dt, zero_noise); };
    MatrixXd F = numericalJacobian(f_x, state, PSI);           // output PSI is an angle

    // Jacobian df/dw (5x3) -> perturb the NOISE around zero, state held fixed (like L in the LKF)
    auto f_w = [&](const VectorXd& w){ return vehicleProcessModel(state, psi_dot, dt, w); };
    MatrixXd L = numericalJacobian(f_w, zero_noise, PSI);

    // State Prediction x_hat^- = f(x_hat^+, u, 0)   
    state = vehicleProcessModel(state, psi_dot, dt, zero_noise);

    // Covariance Prediction P^- = F P F^T + L Q L^T
    cov = F * cov * F.transpose() + L * Q * L.transpose();
}

// ----------------------------------------------------------------------- //
// LIDAR INNOVATION (EKF) for one return and one landmark
LidarInnovation ExtendedKalmanFilter::computeLidarInnovation(const VectorXd& state, const MatrixXd& cov,
                                                            const LidarMeasurement& meas, double beacon_x, double beacon_y)
{
    LidarInnovation result;
    VectorXd zero_noise = VectorXd::Zero(NUM_LIDAR_NOISE);

    // Measurement Vector z = [range, bearing]
    VectorXd z = Vector2d::Zero();
    z << meas.range, meas.theta;

    // Predicted Measurement z_hat = h(x_hat^-, 0)
    VectorXd z_hat = lidarMeasurementModel(state, zero_noise, beacon_x, beacon_y);

    // Measurement Jacobian dh/dx (2x5) -> numerically, landmark position held fixed
    auto h = [&](const VectorXd& x){ return lidarMeasurementModel(x, zero_noise, beacon_x, beacon_y); };
    MatrixXd H = numericalJacobian(h, state, 1);               // output 1 (bearing) is an angle

    // Measurement Noise Covariance R (noise is additive -> dh/dv = I)
    MatrixXd R = Matrix2d::Zero();
    R(0,0) = LIDAR_RANGE_STD*LIDAR_RANGE_STD;
    R(1,1) = LIDAR_THETA_STD*LIDAR_THETA_STD;

    // Innovation
    result.y = z - z_hat;
    result.y(1) = wrapAngle(result.y(1));

    // Innovation Covariance S = H P H^T + R, Cross Covariance Pxz = P H^T
    result.S = H * cov * H.transpose() + R;
    result.Pxz = cov * H.transpose();

    // Normalised Innovation Squared (used by the gate and data association)
    result.nis = result.y.transpose() * result.S.inverse() * result.y;
    return result;
}
