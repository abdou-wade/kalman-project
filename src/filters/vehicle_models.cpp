// ------------------------------------------------------------------------------- //
// Estimation Project -  2D Vehicle State Estimation (EKF & UKF)
//
// System model implementation (see vehicle_models.h)
// ------------------------------------------------------------------------------- //

#include "vehicle_models.h"
#include "filter_config.h"
#include "utils.h"

using Eigen::VectorXd;

VectorXd vehicleProcessModel(const VectorXd& state, double psi_dot, double dt, const VectorXd& noise)
{
    double px = state(PX);
    double py = state(PY);
    double psi = state(PSI);
    double vel = state(V);
    double bias = state(BIAS);

    double w_g = noise(0);   // gyro noise
    double w_a = noise(1);   // acceleration noise
    double w_b = noise(2);   // bias drift noise

    VectorXd new_state = VectorXd::Zero(NUM_STATES);
    new_state(PX)   = px + dt * vel * cos(psi);               // moves in the direction it is facing
    new_state(PY)   = py + dt * vel * sin(psi);
    new_state(PSI)  = psi + dt * (psi_dot - bias - w_g);      // true turn rate = gyro - bias - noise
    new_state(V)    = vel + dt * w_a;                         // constant speed + random acceleration
    new_state(BIAS) = bias + dt * w_b;                        // constant bias + small random drift
    return new_state;
}

VectorXd lidarMeasurementModel(const VectorXd& state, const VectorXd& noise, double beacon_x, double beacon_y)
{
    double delta_x = beacon_x - state(PX);                    // vector from vehicle to landmark
    double delta_y = beacon_y - state(PY);

    VectorXd z_hat = VectorXd::Zero(NUM_LIDAR_MEAS);
    z_hat(0) = sqrt(delta_x*delta_x + delta_y*delta_y) + noise(0);          // range (Pythagoras)
    z_hat(1) = wrapAngle(atan2(delta_y, delta_x) - state(PSI) + noise(1));   // bearing = map direction - heading
    return z_hat;
}
