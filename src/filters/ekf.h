// ------------------------------------------------------------------------------- //
// Estimation Project -  2D Vehicle State Estimation (EKF & UKF)
//
// Extended Kalman Filter
//   - non-linear models linearised with Jacobians
//   - all Jacobians calculated NUMERICALLY (State Jacobian Algorithm)
// The shared parts (initialisation, GPS update, gate, data association)
// are in the KalmanFilter base class.
// ------------------------------------------------------------------------------- //

#ifndef INCLUDE_CAPSTONE_EKF_H
#define INCLUDE_CAPSTONE_EKF_H

#include "kalman_filter.h"

class ExtendedKalmanFilter : public KalmanFilter
{
    public:
        std::string getName() const override {return "EKF";}

    protected:
        void predict(VectorXd& state, MatrixXd& cov, double psi_dot, double dt) override;
        LidarInnovation computeLidarInnovation(const VectorXd& state, const MatrixXd& cov,
                                               const LidarMeasurement& meas, double beacon_x, double beacon_y) override;
};

#endif  // INCLUDE_CAPSTONE_EKF_H
