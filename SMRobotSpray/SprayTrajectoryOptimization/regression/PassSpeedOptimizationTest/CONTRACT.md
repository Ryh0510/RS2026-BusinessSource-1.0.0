# PassSpeedOptimizationTest Contract

Verifies pure C++ single-pass and multi-pass trajectory speed optimization in `SMRobotSpray::SprayTrajectoryOptimization`:

1. Separate spray jet direction (`sprayDirectionLocal = -Z`) and TCP offset (`tcpOffsetDirectionLocal = +Z`, `sprayPointOffsetMeters = 0.110 m`) accurately shift spray points on the substrate to actual TCP nozzle origins.
2. Collision-avoidance roll tilt and standoff variations along a single pass are compensated via slowness Box-QP (`Eigen::LDLT` active-set + projected Barzilai-Borwein), reducing centerline thickness RMSE and CV while honoring `[vMin, vMax]` and forward-backward acceleration bounds.
3. Thermal history fixed-point iterations converge and multi-pass speed matrix / FANUC `.LS` speed update preserve structure and timestamps.

The default Method 2b regression uses 11 curved serpentine passes, measured surface
spacing from 7.0 to 4.6 mm, standoff from 120 to 155 mm, and a varying tilt up to
26 degrees. Linear air moves provide acceleration and deceleration leads. The
independent verifier samples the filtered controlled TCP every 4 ms, applies the
rotated nozzle offset and accumulates the calibrated elliptical Gaussian and heat
history on 1,767 interior surface probes. It compares the constant-speed input,
the legacy peak optimizer and the default optimizer. The assertions require
an optimized CV below 2%, an improvement over both baselines, exact sparse
poses, synchronization of Cartesian speeds and integer command/tick round trips.

The LS case also exercises selected-pass operation with measured neighboring
tracks, ACC100, a 73% override and byte-for-byte preservation of the POS section.
The diagnostic solve time covers both kernel reconstructions and bounded fits.
The total optimization time also includes raycasting, spacing, integer refinement
and the saturation compensation sweep. GPU rendering is optional in the workbench.
