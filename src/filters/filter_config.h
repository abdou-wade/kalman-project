// ------------------------------------------------------------------------------- //
// Estimation Project -  2D Vehicle State Estimation (EKF & UKF)
//
// Filter configuration: every tunable value and the state vector layout,
// in ONE place, shared by the EKF and the UKF.
// ------------------------------------------------------------------------------- //

#ifndef INCLUDE_CAPSTONE_FILTER_CONFIG_H
#define INCLUDE_CAPSTONE_FILTER_CONFIG_H

#include <cmath>

// -------------------------------------------------- //

// Sensor noise (1 sigma) -> from the sensor specifications (simulation settings)
constexpr double GPS_POS_STD = 3.0;                       // [m]     GPS position noise
constexpr double LIDAR_RANGE_STD = 3.0;                   // [m]     Lidar range noise
constexpr double LIDAR_THETA_STD = 0.02;                  // [rad]   Lidar bearing noise
constexpr double LIDAR_MAX_RANGE = 90.0;                  // [m]     Lidar maximum range
constexpr double GYRO_STD = 0.001;                        // [rad/s] Gyro white noise

// Process noise (1 sigma) -> design choices, tuned thru  the NIS
constexpr double ACCEL_STD = 2.0;                         // [m/s^2]   How fast the speed can change
                                                          // (1.0 gave an average GPS NIS of 6.4 on
                                                          //  profile 4 -> overconfident -> gate lockout;
                                                          //  2.0 gives an average NIS ~2 on all profiles)
constexpr double GYRO_BIAS_STD = 0.0001;                  // [rad/s^2] How fast the bias can drift (small)

// Initial uncertainty (1 sigma) -> used by the delayed initialisation
constexpr double INIT_PSI_STD = 45.0/180.0 * M_PI;        // [rad]   Heading unknown 
constexpr double INIT_VEL_STD = 10.0;                     // [m/s]   Speed unknown at start
constexpr double INIT_BIAS_STD = 5.0/180.0 * M_PI;        // [rad/s] Bias unknown at start 

// Delayed initialisation making sure to not start the filter from a bad guess i want to know(heading+position)
// Two consecutive GPS readings are "consistent" if they are closer than this.
// -> the difference of two readings has a noise std of sqrt(2)*3 = 4.2 m per axis
//    (3 sigma ~ 13 m) + the vehicle can move a few metres in 1 s -> 20 m
constexpr double INIT_GPS_CONSISTENCY_DIST = 20.0;        // [m]
// No-lidar fallback: only trust the GPS displacement direction if we moved enough
constexpr double INIT_MIN_GPS_DISPLACEMENT = 1.0;         // [m]
// Best-fit heading search (no landmark IDs)
constexpr double INIT_HEADING_SEARCH_STEP = 0.5/180.0 * M_PI; // [rad] grid resolution
constexpr double INIT_BESTFIT_MAX_DIST = 10.0;            // [m] a projected return further than this
                                                          //     from every landmark doesn't match anything
constexpr int INIT_BESTFIT_MIN_MATCHES = 2;               // need >= 2 matched returns to trust the heading
                                                          // (unless only ONE landmark is in range: then the
                                                          //  match is unique and 1 return is enough)

// Fault detection: chi-squared threshold, 2 degrees of freedom (GPS & lidar are 2D), p = 0.05 chi-squared table
constexpr double NIS_GATE_2DOF = 5.99;
// Looser GPS gate (p = 0.001) used while the heading has not converged yet.
// -> right after initialisation the heading is uncertain, the Gaussian approximation
//    is poor and S underestimates the real spread: the normal gate would reject
//    GOOD readings. Faulty readings still have a NIS in the hundreds -> still rejected.
constexpr double NIS_GATE_2DOF_LOOSE = 13.82;
constexpr double HEADING_CONVERGED_STD = 5.0/180.0 * M_PI; // [rad] heading considered converged below this

// Data association: extra search radius on top of the lidar max range,
// to cover the uncertainty of the estimated position (Profile 0)
constexpr double DA_RANGE_MARGIN = 10.0;                  // [m]

// EKF only: numerical Jacobian perturbation size
// -> small for accuracy (forward difference error ~ delta),
//    not too small or floating point round-off dominates
constexpr double JACOBIAN_DELTA = 1e-6;
// -------------------------------------------------- //

// State vector layout [PX, PY, PSI, V, BIAS]
// Just adding indices  state(PSI) instead of state(2)
constexpr int PX = 0;
constexpr int PY = 1;
constexpr int PSI = 2;
constexpr int V = 3;
constexpr int BIAS = 4;
constexpr int NUM_STATES = 5;

// Noise / measurement vector sizes
constexpr int NUM_PROCESS_NOISE = 3;                      // [w_g, w_a, w_b]
constexpr int NUM_LIDAR_NOISE = 2;                        // [v_r, v_theta]
constexpr int NUM_LIDAR_MEAS = 2;                         // [range, bearing]

#endif  // INCLUDE_CAPSTONE_FILTER_CONFIG_H
