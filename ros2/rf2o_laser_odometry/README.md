# rf2o_laser_odometry

Estimation of 2D odometry based on planar laser scans. rf2o is a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. Useful for mobile robots with inaccurate wheel odometry.

For every scanned point we formulate the range flow constraint equation in terms of the sensor velocity, and minimize a robust function of the resulting geometric constraints to obtain the motion estimate. Conversely to traditional approaches, this method does not search for correspondences but performs dense scan alignment based on the scan gradients, in the fashion of dense 3D visual odometry.

The very low computational cost (0.9 milliseconds on a single CPU core) together whit its high precision, makes RF2O a suitable method for those robotic applications that require planar odometry.

For a full description of the algorithm, please refer to: **Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA 2016** Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf

The local implementation maps coarse pyramid bins to the original scan's
`angle_min` and `angle_increment`; it does not stretch a decimated level across
the full field of view. A Phase 8A stationary-bag replay reduced unwrapped yaw
drift from -3.03 deg to +1.15 deg, while net translation did not improve. This
single offline replay is not a hardware accuracy validation and does not
validate the RF2O covariance.

Laser ranges outside each message's inclusive `[range_min, range_max]` bounds,
including non-finite returns, are represented as missing beams before pyramid
construction. A scan whose angular geometry changes from the initialized scan
is rejected rather than being aligned using stale beam angles.

The published per-scan covariance uses residuals from the final robust-weighted
least-squares system and is converted from per-scan increments to rate units.
The legacy covariance used internally by the multilevel velocity smoother is
kept separate to avoid changing that filter's behavior before regression
evidence supports it. The published estimate is residual-scaled, not a
hardware-calibrated sensor-noise model; validate it against stationary and
controlled-motion data before enabling EKF fusion.

Each scan increment is also checked against the full residual-scaled covariance
with a Mahalanobis-squared score. Increments above the configurable
`motion_confidence_threshold` are rejected and the node's existing recovery
path rebases on the current scan. The default score limit of 2000 was selected
from the available stationary and three motion recordings. In the stationary
offline core replay, the gate reduced accepted scan pairs from 655/708 to
647/708, path length from 0.69166 m to 0.69048 m, net yaw magnitude from 1.148
degrees to 0.296 degrees, and peak yaw excursion from 7.774 degrees to 6.331
degrees; maximum XY excursion changed from 0.02828 m to 0.02834 m. The short,
medium, and long motion recordings retained the same 124/125, 425/426, and
1136/1138 accepted increments as the ungated replay. These are replay
comparisons, not ground-truth accuracy measurements. The threshold is an
empirical screening value, not a calibrated chi-square probability; verify it
with controlled movement before relying on it for safety-critical motion.