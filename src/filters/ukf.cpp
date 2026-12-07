// ------------------------------------------------------------------------------- //
// Estimation Project -  2D Vehicle State Estimation (EKF & UKF)
//
// Unscented Kalman Filter: prediction and lidar innovation
// (everything else is shared, see kalman_filter.cpp)
// ------------------------------------------------------------------------------- //

#include "ukf.h"
#include "filter_config.h"
#include "vehicle_models.h"
#include "utils.h"

// ----------------------------------------------------------------------- //
// USEFUL HELPER FUNCTIONS

// Sigma points for a Gaussian N(x, P) of size n:
//   x^(0)   = x
//   x^(i)   = x + sqrt(n + kappa) * L_i       i = 1..n
//   x^(n+i) = x - sqrt(n + kappa) * L_i
// where L is the Cholesky factor of P (P = L L^T) and L_i its i-th column,
// and kappa = 3 - n  (matches the 4th moment of a Gaussian -> n + kappa = 3)
static std::vector<VectorXd> generateSigmaPoints(const VectorXd& x, const MatrixXd& P)
{
    int n = x.size();
    double kappa = 3.0 - n;
    double gamma = sqrt(n + kappa);                           // = sqrt(3) for every n

    // Cholesky factor (matrix square root). Symmetrise first: round-off can make
    // P slightly non-symmetric, and the Cholesky needs a symmetric matrix.
    MatrixXd P_sym = 0.5 * (P + P.transpose());
    Eigen::LLT<MatrixXd> llt(P_sym);
    if (llt.info() != Eigen::Success)
    {
        // P lost positive-definiteness (possible with the negative W^(0)):
        // add a tiny value on the diagonal and try again
        P_sym += 1e-9 * MatrixXd::Identity(n, n);
        llt.compute(P_sym);
    }
    MatrixXd L = llt.matrixL();

    std::vector<VectorXd> sigma_points;
    sigma_points.push_back(x);                                // x^(0) = the mean
    for (int i = 0; i < n; ++i)
    {
        sigma_points.push_back(x + gamma * L.col(i));         // x^(i)
        sigma_points.push_back(x - gamma * L.col(i));         // x^(n+i)
    }
    return sigma_points;                                      // 2n + 1 points
}

// Sigma point weights for size n (kappa = 3 - n):
//   W^(0) = kappa / (n + kappa)          (negative when n > 3, that's allowed)
//   W^(i) = 1 / (2 (n + kappa))          i = 1..2n
// The weights always add up to 1.
static std::vector<double> generateSigmaWeights(int n)
{
    double kappa = 3.0 - n;
    std::vector<double> weights;
    weights.push_back(kappa / (n + kappa));
    for (int i = 0; i < 2*n; ++i) {weights.push_back(0.5 / (n + kappa));}
    return weights;
}

// Weighted mean of vectors that contain an angle at index angle_index.
// Angles can't be averaged directly (179 deg and -179 deg -> 0 deg), so we
// average the WRAPPED differences from the first point, then add them back.
static VectorXd weightedMeanWithAngle(const std::vector<VectorXd>& points, const std::vector<double>& weights, int angle_index)
{
    VectorXd reference = points[0];
    VectorXd mean_diff = VectorXd::Zero(reference.size());
    for (unsigned int i = 0; i < points.size(); ++i)
    {
        VectorXd diff = points[i] - reference;
        diff(angle_index) = wrapAngle(diff(angle_index));
        mean_diff += weights[i] * diff;
    }
    VectorXd mean = reference + mean_diff;
    mean(angle_index) = wrapAngle(mean(angle_index));
    return mean;
}

// ----------------------------------------------------------------------- //
// PREDICTION STEP (UKF)
// State vector [PX, PY, PSI, V, BIAS], input u_k = psi_dot (gyro)
void UnscentedKalmanFilter::predict(VectorXd& state, MatrixXd& cov, double psi_dot, double dt)
{
    // Process noise covariance Q = diag(sigma_g^2, sigma_a^2, sigma_b^2) (3x3)
    MatrixXd Q = MatrixXd::Zero(NUM_PROCESS_NOISE, NUM_PROCESS_NOISE);
    Q(0,0) = GYRO_STD*GYRO_STD;
    Q(1,1) = ACCEL_STD*ACCEL_STD;
    Q(2,2) = GYRO_BIAS_STD*GYRO_BIAS_STD;

    // (a) Augment the state with the process noise:
    //     x^a = [x_hat^+ ; 0, 0, 0],  P^a = [[P^+, 0], [0, Q]]
    //     -> n = 5 + 3 = 8, kappa = 3 - 8 = -5, gamma = sqrt(3), 17 sigma points
    int n_aug = NUM_STATES + NUM_PROCESS_NOISE;
    VectorXd x_aug = VectorXd::Zero(n_aug);
    MatrixXd P_aug = MatrixXd::Zero(n_aug, n_aug);
    x_aug.head(NUM_STATES) = state;
    P_aug.topLeftCorner(NUM_STATES, NUM_STATES) = cov;
    P_aug.bottomRightCorner(NUM_PROCESS_NOISE, NUM_PROCESS_NOISE) = Q;

    // (a) Sigma points for time k-1 and their weights: W^(0) = -5/3, W^(i) = 1/6
    std::vector<VectorXd> sigma_points = generateSigmaPoints(x_aug, P_aug);
    std::vector<double> weights = generateSigmaWeights(n_aug);

    // (b) Push every sigma point through the real non-linear model:
    //     x_k^(i) = f(x^(i), u_k, w^(i))   (state part, noise part of each sigma point)
    //     NOTE: the heading is NOT wrapped inside f for the sigma points
    std::vector<VectorXd> sigma_points_predict;
    for (const auto& sp : sigma_points)
    {
        sigma_points_predict.push_back(vehicleProcessModel(sp.head(NUM_STATES), psi_dot, dt, sp.tail(NUM_PROCESS_NOISE)));
    }

    // (c) Predicted mean x_hat^- = sum W^(i) x_k^(i)   (heading averaged safely, then wrapped)
    state = weightedMeanWithAngle(sigma_points_predict, weights, PSI);

    // (c) Predicted covariance P^- = sum W^(i) (x_k^(i) - x_hat^-)(.)^T
    //     NO "+ Q": the noise is already inside, through the noise sigma points
    cov = MatrixXd::Zero(NUM_STATES, NUM_STATES);
    for (unsigned int i = 0; i < sigma_points_predict.size(); ++i)
    {
        VectorXd diff = sigma_points_predict[i] - state;
        diff(PSI) = wrapAngle(diff(PSI));                      // wrap the heading difference
        cov += weights[i] * diff * diff.transpose();
    }
}

// ----------------------------------------------------------------------- //
// LIDAR UPDATE PREPARATION (UKF)
// Augment the state with the lidar noise: x^a = [x_hat^- ; 0], P^a = [[P^-, 0], [0, R]]
// -> n = 5 + 2 = 7, kappa = -4, 15 sigma points.
// Built ONCE per return, then reused for every candidate landmark.
void UnscentedKalmanFilter::prepareLidarUpdate(const VectorXd& state, const MatrixXd& cov)
{
    // Measurement Noise Covariance R
    MatrixXd R = MatrixXd::Zero(NUM_LIDAR_NOISE, NUM_LIDAR_NOISE);
    R(0,0) = LIDAR_RANGE_STD*LIDAR_RANGE_STD;
    R(1,1) = LIDAR_THETA_STD*LIDAR_THETA_STD;

    int n_aug = NUM_STATES + NUM_LIDAR_NOISE;
    VectorXd x_aug = VectorXd::Zero(n_aug);
    MatrixXd P_aug = MatrixXd::Zero(n_aug, n_aug);
    x_aug.head(NUM_STATES) = state;
    P_aug.topLeftCorner(NUM_STATES, NUM_STATES) = cov;
    P_aug.bottomRightCorner(NUM_LIDAR_NOISE, NUM_LIDAR_NOISE) = R;

    m_lidar_sigma_points = generateSigmaPoints(x_aug, P_aug);
    m_lidar_weights = generateSigmaWeights(n_aug);
}

// ----------------------------------------------------------------------- //
// LIDAR INNOVATION (UKF) for one return and one landmark
LidarInnovation UnscentedKalmanFilter::computeLidarInnovation(const VectorXd& state, const MatrixXd& cov,
                                                             const LidarMeasurement& meas, double beacon_x, double beacon_y)
{
    LidarInnovation result;

    // (1) Push every sigma point through the measurement model: z^(i) = h(x^(i), v^(i))
    std::vector<VectorXd> z_sig;
    for (const auto& sp : m_lidar_sigma_points)
    {
        z_sig.push_back(lidarMeasurementModel(sp.head(NUM_STATES), sp.tail(NUM_LIDAR_NOISE), beacon_x, beacon_y));
    }

    // (2) Predicted measurement = weighted mean (bearing averaged safely)
    VectorXd z_hat = weightedMeanWithAngle(z_sig, m_lidar_weights, 1);

    // (3) Innovation covariance S and cross covariance Pxz
    result.S = MatrixXd::Zero(NUM_LIDAR_MEAS, NUM_LIDAR_MEAS);
    result.Pxz = MatrixXd::Zero(NUM_STATES, NUM_LIDAR_MEAS);
    for (unsigned int i = 0; i < m_lidar_sigma_points.size(); ++i)
    {
        VectorXd z_diff = z_sig[i] - z_hat;
        z_diff(1) = wrapAngle(z_diff(1));                     // wrap the bearing difference

        VectorXd x_diff = m_lidar_sigma_points[i].head(NUM_STATES) - state;
        x_diff(PSI) = wrapAngle(x_diff(PSI));                 // wrap the heading difference

        result.S += m_lidar_weights[i] * z_diff * z_diff.transpose();
        result.Pxz += m_lidar_weights[i] * x_diff * z_diff.transpose();
    }

    // (4) Innovation and NIS
    VectorXd z = Vector2d::Zero();
    z << meas.range, meas.theta;
    result.y = z - z_hat;
    result.y(1) = wrapAngle(result.y(1));                     // 179 deg vs -179 deg is 2 deg, not 358 deg
    result.nis = result.y.transpose() * result.S.inverse() * result.y;
    return result;
}
