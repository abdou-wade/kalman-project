// ------------------------------------------------------------------------------- //
// Estimation Project -  2D Vehicle State Estimation (EKF & UKF)
//
// KalmanFilter: the base class shared by the EKF and the UKF.
//
// Everything that is the SAME for both filters is here (written once):
//   - delayed initialisation (position from GPS, heading from lidar)
//   - GPS update + NIS gate (linear model -> same update for both filters)
//   - lidar: data association (profile 0) + NIS gate + state/covariance update
//
// Each filter only implements what is DIFFERENT:
//   - predict()                 EKF: numerical Jacobians   | UKF: sigma points
//   - computeLidarInnovation()  EKF: numerical Jacobian H  | UKF: sigma points
// ------------------------------------------------------------------------------- //

#ifndef INCLUDE_CAPSTONE_KALMAN_FILTER_H
#define INCLUDE_CAPSTONE_KALMAN_FILTER_H

#include <string>
#include <vector>
#include <Eigen/Dense>

#include "car.h"
#include "sensors.h"
#include "beacons.h"

using Eigen::VectorXd;
using Eigen::Vector2d;
using Eigen::MatrixXd;
using Eigen::Matrix2d;

// Everything the lidar update needs for ONE return matched to ONE landmark.
// Both filters fill it in their own way; the base class then gates and updates.
struct LidarInnovation
{
    VectorXd y;      // innovation             y = z - z_hat                  (2x1)
    MatrixXd S;      // innovation covariance                                 (2x2)
    MatrixXd Pxz;    // state-measurement cross covariance                    (5x2)
                     //   EKF: Pxz = P H^T      UKF: Pxz = sum W (x_i - x)(z_i - z_hat)^T
    double nis;      // normalised innovation squared  y^T S^-1 y
};

class KalmanFilter
{
    public:

        virtual ~KalmanFilter() {}

        // Name shown on screen ("EKF" or "UKF")
        virtual std::string getName() const = 0;

        // ---------- Called by the simulation ----------
        void reset();
        bool isInitialised() const {return m_initialised;}
        VehicleState getVehicleState() const;
        Matrix2d getVehicleStatePositionCovariance() const;

        void predictionStep(GyroMeasurement gyro, double dt);
        void handleGPSMeasurement(GPSMeasurement meas);
        void handleLidarMeasurements(const std::vector<LidarMeasurement>& dataset, const BeaconMap& map);

    protected:

        // ---------- Implemented by the EKF / UKF ----------

        // Prediction step: x_hat^+ (k-1) -> x_hat^- (k), P^+ (k-1) -> P^- (k)
        virtual void predict(VectorXd& state, MatrixXd& cov, double psi_dot, double dt) = 0;

        // Called once per lidar return, before the landmark candidates are scored
        // (the UKF builds its sigma points here so they're shared by all candidates)
        virtual void prepareLidarUpdate(const VectorXd& state, const MatrixXd& cov) {}

        // Innovation of ONE lidar return against ONE landmark
        virtual LidarInnovation computeLidarInnovation(const VectorXd& state, const MatrixXd& cov,
                                                       const LidarMeasurement& meas, double beacon_x, double beacon_y) = 0;

    private:

        void handleLidarMeasurement(const LidarMeasurement& meas, const BeaconMap& map);
        void initialiseFromLidar(const std::vector<LidarMeasurement>& dataset, const BeaconMap& map);
        void initialiseFilter(double px, double py, double psi, double psi_var);

        // Filter state
        bool m_initialised = false;
        VectorXd m_state;                         // [PX, PY, PSI, V, BIAS]
        MatrixXd m_covariance;                    // 5x5

        // ------------------------------------------------------------------ //
        // DELAYED INITIALISATION DATA
        // The filter only starts once the measurements tell us enough about
        // every state. Until then, we collect the data we need here.
        bool m_init_have_last_gps = false;        // do we have a previous GPS reading?
        double m_init_last_gps_x = 0.0;           // previous GPS reading (consistency check)
        double m_init_last_gps_y = 0.0;
        bool m_init_position_valid = false;       // two consistent GPS readings received?
        bool m_init_lidar_seen = false;           // has any lidar scan arrived? (no-lidar fallback)
        double m_init_px = 0.0;                   // accepted initial position
        double m_init_py = 0.0;
        // ------------------------------------------------------------------ //
};

#endif  // INCLUDE_CAPSTONE_KALMAN_FILTER_H
