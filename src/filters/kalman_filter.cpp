// ------------------------------------------------------------------------------- //
// Estimation Project -  2D Vehicle State Estimation (EKF & UKF)
//
// KalmanFilter base class: the parts shared by the EKF and the UKF
//   - delayed initialisation
//   - GPS update + NIS gate
//   - lidar data association + NIS gate + update
// ------------------------------------------------------------------------------- //

#include "kalman_filter.h"
#include "filter_config.h"
#include "utils.h"

#include <algorithm>
#include <limits>

// ----------------------------------------------------------------------- //
// USEFUL HELPER FUNCTIONS

// Heading from lidar returns matched to known landmarks (used by the initialisation)
//   psi_j = atan2(Ly - py, Lx - px) - theta_j     (theta_j is RELATIVE to the heading)
// Combined with a weighted circular mean: angles can't be averaged directly
// (179 deg and -179 deg would give 0 deg), so we average their sin and cos.
// Returns false if no return could be used.
static bool headingFromLandmarks(const std::vector<LidarMeasurement>& returns, const std::vector<BeaconData>& beacons,
                                 double px, double py, double& psi_out, double& psi_var_out)
{
    double sum_sin = 0.0;
    double sum_cos = 0.0;
    double sum_inv_var = 0.0;
    int num_used = 0;

    for (unsigned int j = 0; j < returns.size(); ++j)
    {
        // Heading implied by this return
        double map_direction = atan2(beacons[j].y - py, beacons[j].x - px);
        double psi_j = wrapAngle(map_direction - returns[j].theta);

        // Uncertainty of this heading:
        //   bearing noise + GPS position error seen at range r (angle error ~ sigma_GPS / r)
        double range = std::max(returns[j].range, 1.0);       // avoid dividing by ~0
        double var_j = LIDAR_THETA_STD*LIDAR_THETA_STD + (GPS_POS_STD/range)*(GPS_POS_STD/range);

        // Far landmarks give a better heading -> weight each return by 1/variance
        double weight = 1.0 / var_j;
        sum_sin += weight * sin(psi_j);
        sum_cos += weight * cos(psi_j);
        sum_inv_var += weight;
        num_used++;
    }

    if (num_used == 0) {return false;}

    psi_out = atan2(sum_sin, sum_cos);

    // The GPS error is the SAME for every return (they all use the same position),
    // so averaging does NOT shrink it by N -> use the (weighted) average variance
    psi_var_out = num_used / sum_inv_var;
    return true;
}

// ----------------------------------------------------------------------- //
// SIMULATION INTERFACE

void KalmanFilter::reset()
{
    // Filter not initialised anymore + clear the delayed initialisation data
    // (called by the simulation when a profile starts / restarts)
    m_initialised = false;
    m_init_have_last_gps = false;
    m_init_position_valid = false;
    m_init_lidar_seen = false;
    m_init_last_gps_x = 0.0;
    m_init_last_gps_y = 0.0;
    m_init_px = 0.0;
    m_init_py = 0.0;
}

VehicleState KalmanFilter::getVehicleState() const
{
    if (isInitialised())
    {
        return VehicleState(m_state(PX), m_state(PY), m_state(PSI), m_state(V));
    }
    return VehicleState();
}

Matrix2d KalmanFilter::getVehicleStatePositionCovariance() const
{
    Matrix2d pos_cov = Matrix2d::Zero();
    if (isInitialised()) {pos_cov = m_covariance.topLeftCorner(2, 2);}   // [PX, PY] block
    return pos_cov;
}

// ----------------------------------------------------------------------- //
// PREDICTION STEP (every gyro reading)
void KalmanFilter::predictionStep(GyroMeasurement gyro, double dt)
{
    // Before initialisation there is no x_hat to predict from -> skip
    if (!isInitialised()) {return;}

    // EKF or UKF prediction (implemented by each filter)
    predict(m_state, m_covariance, gyro.psi_dot, dt);
    m_state(PSI) = wrapAngle(m_state(PSI));                   // keep heading in (-pi, pi]
}

// ----------------------------------------------------------------------- //
// GPS MEASUREMENT (1 Hz)
void KalmanFilter::handleGPSMeasurement(GPSMeasurement meas)
{
    if (isInitialised())
    {
        // ------------------------------------------------------------------- //
        // GPS UPDATE STEP
        // Linear model -> exact H. For the UKF, the sigma points would give the
        // same result as this standard Kalman update, so both filters share it.

        // Measurement Vector z = [x, y]
        VectorXd z = Vector2d::Zero();
        z << meas.x, meas.y;

        // Measurement Matrix H (2x5): the GPS sees PX and PY directly
        MatrixXd H = MatrixXd::Zero(2, NUM_STATES);
        H(0,PX) = 1.0;
        H(1,PY) = 1.0;

        // Measurement Noise Covariance R = sigma_GPS^2 * I2
        MatrixXd R = Matrix2d::Zero();
        R(0,0) = GPS_POS_STD*GPS_POS_STD;
        R(1,1) = GPS_POS_STD*GPS_POS_STD;

        // Innovation and Innovation Covariance
        VectorXd y = z - H * m_state;
        MatrixXd S = H * m_covariance * H.transpose() + R;    // 2x2

        // ------------------------------------------------------------------- //
        // FAULT DETECTION: NIS GATE
        // NIS = y^T S^-1 y -> how surprising this reading is compared to what we expect.
        // Faulty GPS readings (and readings in a GPS-denied area) give a huge NIS
        // -> rejected. ~5% of good readings are also rejected: the price of the gate.
        double nis = y.transpose() * S.inverse() * y;

        // Heading not converged yet (sigma_psi > 5 deg) -> use the looser gate
        bool heading_converged = sqrt(m_covariance(PSI,PSI)) < HEADING_CONVERGED_STD;
        double gate = heading_converged ? NIS_GATE_2DOF : NIS_GATE_2DOF_LOOSE;

        if (nis < gate)
        {
            // Kalman Gain
            MatrixXd K = m_covariance * H.transpose() * S.inverse();   // 5x2

            // State and Covariance Update
            m_state = m_state + K * y;
            m_state(PSI) = wrapAngle(m_state(PSI));            // keep heading in (-pi, pi]
            m_covariance = (MatrixXd::Identity(NUM_STATES, NUM_STATES) - K * H) * m_covariance;
        }
        // ------------------------------------------------------------------- //
    }
    else
    {
        // ------------------------------------------------------------------- //
        // DELAYED INITIALISATION - STEP 1: POSITION FROM GPS
        // A single GPS reading may be faulty -> only accept the position when two
        // consecutive readings are consistent (closer than INIT_GPS_CONSISTENCY_DIST).

        if (m_init_have_last_gps)
        {
            double dx = meas.x - m_init_last_gps_x;            // displacement since the last reading
            double dy = meas.y - m_init_last_gps_y;
            double dist = sqrt(dx*dx + dy*dy);

            if (dist < INIT_GPS_CONSISTENCY_DIST)
            {
                if (!m_init_position_valid)
                {
                    // First consistent pair -> position accepted (latest reading).
                    // Now wait for a lidar scan to give the heading (step 2).
                    m_init_position_valid = true;
                    m_init_px = meas.x;
                    m_init_py = meas.y;
                }
                else if (!m_init_lidar_seen)
                {
                    // ------------------------------------------------------------- //
                    // NO-LIDAR FALLBACK (profiles 1-4)
                    // The position was already valid one GPS reading ago and no lidar
                    // scan has EVER arrived -> there is no lidar. Use the direction
                    // of the GPS displacement instead (assumes moving forward), with a
                    // large uncertainty since it can be 180 deg off when reversing.
                    double psi_init = (dist > INIT_MIN_GPS_DISPLACEMENT) ? atan2(dy, dx) : 0.0;
                    initialiseFilter(meas.x, meas.y, psi_init, INIT_PSI_STD*INIT_PSI_STD);
                    // ------------------------------------------------------------- //
                }
            }
            else
            {
                // Inconsistent -> one of the two readings is faulty, start over
                m_init_position_valid = false;
            }
        }

        // Remember this reading for the next consistency check
        m_init_last_gps_x = meas.x;
        m_init_last_gps_y = meas.y;
        m_init_have_last_gps = true;
        // ------------------------------------------------------------------- //
    }
}

// ----------------------------------------------------------------------- //
// LIDAR SCAN (10 Hz)
void KalmanFilter::handleLidarMeasurements(const std::vector<LidarMeasurement>& dataset, const BeaconMap& map)
{
    if (!isInitialised())
    {
        // Not started yet -> use the scan for the heading (delayed initialisation)
        initialiseFromLidar(dataset, map);
        return;
    }

    // Assume No Correlation between the Measurements and Update Sequentially
    for (const auto& meas : dataset) {handleLidarMeasurement(meas, map);}
}

// LIDAR UPDATE STEP for ONE return
void KalmanFilter::handleLidarMeasurement(const LidarMeasurement& meas, const BeaconMap& map)
{
    // Let the filter prepare anything shared by all candidates (UKF: sigma points)
    prepareLidarUpdate(m_state, m_covariance);

    LidarInnovation innov;
    bool have_match = false;

    BeaconData map_beacon = map.getBeaconWithId(meas.id);
    if (meas.id != -1 && map_beacon.id != -1)
    {
        // Landmark ID given by the sensor (profile 9)
        innov = computeLidarInnovation(m_state, m_covariance, meas, map_beacon.x, map_beacon.y);
        have_match = true;
    }
    else
    {
        // ------------------------------------------------------------------- //
        // DATA ASSOCIATION (profile 0: no landmark ID)
        // (1) Candidates: landmarks the lidar could see from the estimated position
        std::vector<BeaconData> candidates = map.getBeaconsWithinRange(m_state(PX), m_state(PY), LIDAR_MAX_RANGE + DA_RANGE_MARGIN);

        // (2) Score each candidate with its NIS
        // (3) Associate: keep the candidate with the smallest NIS (nearest neighbour)
        double best_nis = std::numeric_limits<double>::max();
        for (const auto& candidate : candidates)
        {
            LidarInnovation candidate_innov = computeLidarInnovation(m_state, m_covariance, meas, candidate.x, candidate.y);
            if (candidate_innov.nis < best_nis)
            {
                best_nis = candidate_innov.nis;
                innov = candidate_innov;
                have_match = true;
            }
        }
        // (4) The gate below rejects the return if even the best match doesn't fit
        // ------------------------------------------------------------------- //
    }

    // ------------------------------------------------------------------- //
    // FAULT DETECTION: NIS GATE
    // If the filter is right, NIS ~ chi-squared(2). 95% of good returns have
    // NIS < 5.99 -> anything above is treated as faulty and NOT fused.
    if (have_match && innov.nis < NIS_GATE_2DOF)
    {
        // Kalman Gain K = Pxz S^-1
        //   EKF: Pxz = P H^T -> K = P H^T S^-1   (the usual EKF gain)
        //   UKF: Pxz from the sigma points
        MatrixXd K = innov.Pxz * innov.S.inverse();            // 5x2

        // State Update
        m_state = m_state + K * innov.y;
        m_state(PSI) = wrapAngle(m_state(PSI));                // keep heading in (-pi, pi]

        // Covariance Update P^+ = P^- - K S K^T
        //   EKF: K S K^T = P H^T S^-1 S K^T = P H^T K^T = K H P -> same as (I - K H) P
        m_covariance = m_covariance - K * innov.S * K.transpose();
    }
    // ------------------------------------------------------------------- //
}

// ----------------------------------------------------------------------- //
// DELAYED INITIALISATION - STEP 2: HEADING FROM LIDAR
// GPS can't give the heading (the vehicle may be reversing or stopped).
// With the position known, lidar bearings to known landmarks give it.
void KalmanFilter::initialiseFromLidar(const std::vector<LidarMeasurement>& dataset, const BeaconMap& map)
{
    m_init_lidar_seen = true;                                  // this vehicle has a lidar (disables the no-lidar fallback)
    if (!m_init_position_valid) {return;}                      // need the position first (step 1)

    // Pair each return with its landmark
    std::vector<LidarMeasurement> matched_returns;
    std::vector<BeaconData> matched_beacons;

    // (a) Landmark IDs available (profile 9) -> use them directly
    for (const auto& meas : dataset)
    {
        BeaconData map_beacon = map.getBeaconWithId(meas.id);
        if (meas.id != -1 && map_beacon.id != -1)
        {
            matched_returns.push_back(meas);
            matched_beacons.push_back(map_beacon);
        }
    }

    // (b) No IDs (profile 0) -> best-fit heading search:
    //     for each candidate heading, project every return onto the map and
    //     check how close it lands to a real landmark. Keep the best heading.
    if (matched_returns.empty())
    {
        std::vector<BeaconData> candidates = map.getBeaconsWithinRange(m_init_px, m_init_py, LIDAR_MAX_RANGE + DA_RANGE_MARGIN);
        if (candidates.empty()) {return;}

        const double max_dist2 = INIT_BESTFIT_MAX_DIST*INIT_BESTFIT_MAX_DIST;
        double best_cost = std::numeric_limits<double>::max();
        double best_psi = 0.0;

        for (double psi = -M_PI; psi < M_PI; psi += INIT_HEADING_SEARCH_STEP)
        {
            double cost = 0.0;
            for (const auto& meas : dataset)
            {
                // Where this return lands on the map if the heading were psi
                double lx = m_init_px + meas.range * cos(psi + meas.theta);
                double ly = m_init_py + meas.range * sin(psi + meas.theta);

                // Squared distance to the nearest landmark, capped so one
                // unmatched return can't dominate the cost
                double min_d2 = max_dist2;
                for (const auto& b : candidates)
                {
                    double d2 = (lx - b.x)*(lx - b.x) + (ly - b.y)*(ly - b.y);
                    min_d2 = std::min(min_d2, d2);
                }
                cost += min_d2;
            }
            if (cost < best_cost) {best_cost = cost; best_psi = psi;}
        }

        // With the best heading, match each return to its nearest landmark
        for (const auto& meas : dataset)
        {
            double lx = m_init_px + meas.range * cos(best_psi + meas.theta);
            double ly = m_init_py + meas.range * sin(best_psi + meas.theta);
            double min_d2 = max_dist2;
            BeaconData nearest;
            for (const auto& b : candidates)
            {
                double d2 = (lx - b.x)*(lx - b.x) + (ly - b.y)*(ly - b.y);
                if (d2 < min_d2) {min_d2 = d2; nearest = b;}
            }
            if (nearest.id != -1)
            {
                matched_returns.push_back(meas);
                matched_beacons.push_back(nearest);
            }
        }

        // Too few matches -> the heading could be ambiguous, wait for the next scan.
        // With a single candidate landmark there is no ambiguity: 1 match is enough.
        bool unique_landmark = (candidates.size() == 1);
        if ((int)matched_returns.size() < INIT_BESTFIT_MIN_MATCHES && !(unique_landmark && !matched_returns.empty())) {return;}
    }

    // Heading (weighted circular mean) and its variance
    double psi_init = 0.0;
    double psi_var = 0.0;
    if (!headingFromLandmarks(matched_returns, matched_beacons, m_init_px, m_init_py, psi_init, psi_var)) {return;}

    // DELAYED INITIALISATION - STEP 4: COMBINE AND START THE FILTER
    initialiseFilter(m_init_px, m_init_py, psi_init, psi_var);

    // This scan was just used to compute the heading -> it is NOT fused again
    // (using the same data twice would make the filter overconfident)
}

// ----------------------------------------------------------------------- //
// DELAYED INITIALISATION - STEP 3 + 4: VELOCITY/BIAS AND START THE FILTER
// Position and heading come from the measurements (steps 1 and 2).
// Velocity and bias have no direct measurement -> start at 0 with a variance
// large enough to cover the expected range.
void KalmanFilter::initialiseFilter(double px, double py, double psi, double psi_var)
{
    // Initial state x_hat_0^+ = [PX, PY, PSI, 0, 0]
    m_state = VectorXd::Zero(NUM_STATES);
    m_state(PX) = px;
    m_state(PY) = py;
    m_state(PSI) = wrapAngle(psi);
    m_state(V) = 0.0;
    m_state(BIAS) = 0.0;

    // Initial covariance P_0^+ = diag(sigma_GPS^2, sigma_GPS^2, sigma_psi0^2, sigma_V0^2, sigma_b0^2)
    m_covariance = MatrixXd::Zero(NUM_STATES, NUM_STATES);
    m_covariance(PX,PX) = GPS_POS_STD*GPS_POS_STD;
    m_covariance(PY,PY) = GPS_POS_STD*GPS_POS_STD;
    m_covariance(PSI,PSI) = psi_var;
    m_covariance(V,V) = INIT_VEL_STD*INIT_VEL_STD;
    m_covariance(BIAS,BIAS) = INIT_BIAS_STD*INIT_BIAS_STD;

    m_initialised = true;
}
