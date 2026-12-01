# Optimal track spacing

The Release headless test checks the calibrated PaperGaussian spacing at 100, 110, 120, and 150 mm for the three UI tolerances. It independently sums nine tracks at 41 transverse positions using the fitted angle and distance efficiencies, Gaussian rotation and offsets, and the geometric projection. It verifies that the chosen spacing satisfies the ripple limit and that increasing it by one bisection step exceeds the limit. It also checks axis selection, custom calibration, the upper bound, and invalid or infeasible inputs.
