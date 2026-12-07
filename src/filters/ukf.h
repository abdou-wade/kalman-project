// ------------------------------------------------------------------------------- //
// Estimation Project - 2D Vehicle State Estimation (EKF & UKF)
//
// Unscented Kalman Filter
//   - non-linear models handled with sigma points (Unscented Transform), no Jacobians
//   - prediction: state augmented with the process noise -> n = 8, 17 sigma points
//   - lidar:      state augmented with the lidar noise   -> n = 7, 15 sigma points
// The shared parts (initialisation, GPS update, gate, data association)
// are in the KalmanFilter base class.
// ------------------------------------------------------------------------------- //

#ifndef INCLUDE_CAPSTONE_UKF_H
#define INCLUDE_CAPSTONE_UKF_H

#include "kalman_filter.h"

class UnscentedKalmanFilter : public KalmanFilter
{
    public:
        std::string getName() const override {return "UKF";}

    protected:
        void predict(VectorXd& state, MatrixXd& cov, double psi_dot, double dt) override;
        void prepareLidarUpdate(const VectorXd& state, const MatrixXd& cov) override;
        LidarInnovation computeLidarInnovation(const VectorXd& state, const MatrixXd& cov,
                                               const LidarMeasurement& meas, double beacon_x, double beacon_y) override;

    private:
        // Lidar sigma points [x ; v] built once per return (prepareLidarUpdate),
        // then reused for every candidate landmark
        std::vector<VectorXd> m_lidar_sigma_points;
        std::vector<double> m_lidar_weights;
};

#endif  // INCLUDE_CAPSTONE_UKF_H
