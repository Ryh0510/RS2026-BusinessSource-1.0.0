#include <SprayThicknessPrediction/ThicknessPrediction.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace
{
    void require(bool condition, const char* message)
    {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    double referenceRipple(double distanceMeters, double spacingMeters, bool alongPsi,
        const spraythickness::PaperGaussianParameters& dep)
    {
        constexpr double radiansToDegrees = 180.0 / 3.14159265358979323846;
        const double c = std::cos(dep.rotationRadians);
        const double s = std::sin(dep.rotationRadians);
        std::array<double, 41> heights{};
        for (int i = -20; i <= 20; ++i) {
            const double x = (i / 40.0) * spacingMeters;
            for (int k = -4; k <= 4; ++k) {
                const double offset = x - k * spacingMeters;
                const double bearing = std::atan(offset / distanceMeters);
                const double incidence = std::abs(bearing);
                const double distance = std::hypot(distanceMeters, offset);
                const double phi = (alongPsi ? 0.0 : bearing) - dep.phiOffsetRadians;
                const double psi = (alongPsi ? bearing : 0.0) - dep.psiOffsetRadians;
                const double p = (c * phi + s * psi) / dep.sigmaPhiRadians;
                const double q = (c * psi - s * phi) / dep.sigmaPsiRadians;
                const double angleDegrees = 90.0 - incidence * radiansToDegrees;
                const double angEff = (40.81414 + 0.73808 * angleDegrees
                    - 0.000838598 * angleDegrees * angleDegrees) / 100.0;
                const double z = std::log(distance * 1000.0 / 106.8615) / 0.0839;
                const double distEff = 0.9789 + 0.1456 * std::exp(-z * z);
                const double distanceScale = dep.referenceDistanceMeters / distance;
                // Normalization constants are common to all samples and cancel in the ripple.
                heights[i + 20] += std::exp(-0.5 * (p * p + q * q)) * angEff * distEff
                    * distanceScale * distanceScale * std::cos(incidence);
            }
        }
        const auto bounds = std::minmax_element(heights.begin(), heights.end());
        const double mean = std::accumulate(heights.begin(), heights.end(), 0.0) / heights.size();
        return (*bounds.second - *bounds.first) / mean;
    }

    void checkSpacing(const spraythickness::OptimalTrackSpacingResult& result,
        double distance, double tolerance, bool alongPsi, const spraythickness::PaperGaussianParameters& dep)
    {
        const double sigma = distance * std::tan(alongPsi ? dep.sigmaPsiRadians : dep.sigmaPhiRadians);
        require(std::abs(result.sigmaPerpMeters - sigma) < 1.0e-14, "Incorrect track sigma.");
        require(std::abs(result.overlapRatio - result.optimalSpacingMeters / sigma) < 1.0e-12,
            "Incorrect spacing-to-sigma ratio.");
        require(result.overlapRatio >= 1.2 - 1.0e-12 && result.overlapRatio <= 2.3 + 1.0e-12,
            "Spacing is outside the search interval.");
        const double actualRipple = referenceRipple(distance, result.optimalSpacingMeters, alongPsi, dep);
        require(actualRipple <= tolerance && result.ripplePercent <= tolerance * 100.0,
            "The returned spacing exceeds the ripple limit.");
        require(std::abs(result.ripplePercent - actualRipple * 100.0) < 1.0e-10,
            "Reported ripple differs from the independent deposition sum.");
        const double step = std::ldexp(1.1 * sigma, -25);
        const double nextSpacing = result.optimalSpacingMeters + step * 1.01;
        if (nextSpacing <= 2.3 * sigma) {
            require(referenceRipple(distance, nextSpacing, alongPsi, dep) > tolerance,
                "A spacing one bisection step larger still meets the ripple limit.");
        }
    }
}

int main()
{
    using spraythickness::computeOptimalTrackSpacingMeters;
    try {
        const spraythickness::PaperGaussianParameters defaults;
        for (const double distance : { 0.100, 0.110, 0.120, 0.150 }) {
            for (const double tolerance : { 0.002, 0.01, 0.03, 0.033 }) {
                const auto start = std::chrono::steady_clock::now();
                const auto result = computeOptimalTrackSpacingMeters(distance, tolerance);
                const auto elapsed = std::chrono::steady_clock::now() - start;
                require(result.has_value(), "No spacing returned at a calibrated standoff.");
                checkSpacing(*result, distance, tolerance, true, defaults);
                std::cout << std::fixed << std::setprecision(6) << "d=" << distance * 1000.0
                    << " mm; limit=" << tolerance * 100.0 << "%; S="
                    << result->optimalSpacingMeters * 1000.0 << " mm; ripple="
                    << result->ripplePercent << "%; runtime="
                    << std::chrono::duration<double, std::milli>(elapsed).count() << " ms\n";
            }
        }

        const auto standard = computeOptimalTrackSpacingMeters(0.120);
        const auto phi = computeOptimalTrackSpacingMeters(0.120, 0.01, false);
        require(standard && phi && phi->optimalSpacingMeters < standard->optimalSpacingMeters,
            "The narrower phi axis should yield a smaller spacing.");
        checkSpacing(*phi, 0.120, 0.01, false, defaults);

        auto custom = defaults;
        custom.rotationRadians = 0.43;
        custom.sigmaPhiRadians = 0.025;
        custom.psiOffsetRadians = -0.004;
        const auto rotated = computeOptimalTrackSpacingMeters(0.120, 0.01, true, custom);
        require(rotated && rotated->optimalSpacingMeters < standard->optimalSpacingMeters,
            "Custom deposition calibration did not change the spacing as expected.");
        checkSpacing(*rotated, 0.120, 0.01, true, custom);

        const auto upper = computeOptimalTrackSpacingMeters(0.120, 0.20);
        require(upper && std::abs(upper->overlapRatio - 2.3) < 1.0e-12,
            "The upper search bound should be used when feasible.");
        checkSpacing(*upper, 0.120, 0.20, true, defaults);
        require(!computeOptimalTrackSpacingMeters(0.120, 0.0001),
            "Infeasible ripple limit should not yield a spacing.");
        require(!computeOptimalTrackSpacingMeters(0.0) && !computeOptimalTrackSpacingMeters(-0.120)
            && !computeOptimalTrackSpacingMeters(0.120, -0.01)
            && !computeOptimalTrackSpacingMeters(0.120, std::numeric_limits<double>::quiet_NaN()),
            "Invalid inputs should not yield a spacing.");
        custom.sigmaPhiRadians = 0.0;
        require(!computeOptimalTrackSpacingMeters(0.120, 0.01, true, custom),
            "A zero Gaussian width should not yield a spacing.");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
