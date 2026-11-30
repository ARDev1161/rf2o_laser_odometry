# rf2o_laser_odometry

Estimation of 2D odometry based on planar laser scans. rf2o is a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. Useful for mobile robots with inaccurate wheel odometry.

For every scanned point we formulate the range flow constraint equation in terms of the sensor velocity, and minimize a robust function of the resulting geometric constraints to obtain the motion estimate. Conversely to traditional approaches, this method does not search for correspondences but performs dense scan alignment based on the scan gradients, in the fashion of dense 3D visual odometry.

The very low computational cost (0.9 milliseconds on a single CPU core) together whit its high precision, makes RF2O a suitable method for those robotic applications that require planar odometry.

For a full description of the algorithm, please refer to: **Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA 2016** Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf
## Fork development
See [roadmap](docs/roadmap.md). Default TF and ground-truth initialization disabled. Legacy Odometry has unknown covariance, diagnostic only; it may reset after a gap. R1 admits symmetric angular lattices only; arbitrary geometry is R2. Native interval output and validated uncertainty are subsequent gates. Jazzy x86-64/AArch64 CI.

R2 adds actual noncentered angular lattice at every pyramid level (positive increments, <= 2pi aperture) and optional pair_local=true to eliminate the previous-pair velocity prior. Legacy mode retains smoothing by default. Native fusion remains disabled until independent uncertainty and transport gates pass.

### R3: offline final-delta covariance calibration
Run `python3 tools/calibrate_pairs.py pairs.csv profile.json --id DATASET_ID --min-dt 0.09 --max-dt 0.11 --max-translation 0.15 --max-yaw 0.12` with actual independent pair-local RF2O replay and independent reference deltas in start sensor coordinates. CSV columns: split (fit/scale/validate), session, start_ns, end_ns, truth_x, truth_y, truth_yaw, estimate_x, estimate_y, estimate_yaw. At least 100 pairs per split; no shared endpoints or sessions across splits. Record failures separately, do not cherry-pick or mix environments without documenting coverage. The final-delta error second moment retains bias, uses a separate scaling split and checks untouched validation coverage. A synthetic room CI profile is evidence only for that fixture, never production calibration. Actual sensor, scene, scan timing, motion and deskew conditions must match an independently validated dataset. The C++ PairCalibration helper accepts explicit SPD covariance and in-envelope delta/time; R4 connects it to disjoint live intervals. No live fusion yet.
