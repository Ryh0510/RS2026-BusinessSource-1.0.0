#include <SprayThicknessPrediction/PaperGaussianDeposition.h>

#include <limits>

namespace spraythickness
{
    namespace
    {
        bool positiveFinite(double value)
        {
            return std::isfinite(value) && value > 0.0;
        }

        double trackRippleRatio(double spacingMm, double standoffMm,
            bool crossTrackAlongPsi, const PaperGaussianDeposition& deposition)
        {
            constexpr int halfTrackCount = 4;
            constexpr int sampleCount = 41;
            double minRate = std::numeric_limits<double>::infinity();
            double maxRate = 0.0;
            double sumRate = 0.0;
            for (int i = 0; i < sampleCount; ++i) {
                const double fraction = static_cast<double>(i) / (sampleCount - 1) - 0.5;
                double rate = 0.0;
                for (int track = -halfTrackCount; track <= halfTrackCount; ++track) {
                    const double offsetMm = (fraction - track) * spacingMm;
                    const double distanceMm = std::sqrt(standoffMm * standoffMm + offsetMm * offsetMm);
                    const double radiusSquared = deposition.normalizedPatternRadiusSquared(
                        crossTrackAlongPsi ? 0.0 : offsetMm,
                        crossTrackAlongPsi ? offsetMm : 0.0, standoffMm);
                    rate += deposition.peakRateMillimetersPerSecond(distanceMm, standoffMm / distanceMm)
                        * std::exp(-0.5 * radiusSquared);
                }
                minRate = std::min(minRate, rate);
                maxRate = std::max(maxRate, rate);
                sumRate += rate;
            }
            return positiveFinite(sumRate)
                ? (maxRate - minRate) / (sumRate / sampleCount)
                : std::numeric_limits<double>::infinity();
        }
    }

    std::optional<OptimalTrackSpacingResult> computeOptimalTrackSpacingMeters(
        double sprayDistanceMeters, double maxAllowedRippleRatio, bool crossTrackAlongPsi,
        const PaperGaussianParameters& dep)
    {
        constexpr double halfPi = 1.5707963267948966;
        const double standoffMm = sprayDistanceMeters * 1000.0;
        if (!positiveFinite(standoffMm) || !std::isfinite(maxAllowedRippleRatio)
            || maxAllowedRippleRatio < 0.0 || !positiveFinite(dep.sigmaPhiRadians)
            || !positiveFinite(dep.sigmaPsiRadians) || dep.sigmaPhiRadians >= halfPi
            || dep.sigmaPsiRadians >= halfPi || !std::isfinite(dep.rotationRadians)
            || !std::isfinite(dep.phiOffsetRadians) || !std::isfinite(dep.psiOffsetRadians)
            || !positiveFinite(dep.referenceDistanceMeters)
            || !std::isfinite(dep.referenceAngleDegrees)
            || !positiveFinite(dep.referenceExposureSeconds)
            || !positiveFinite(dep.amplitudeMillimeters)) {
            return std::nullopt;
        }

        const double sigmaAngle = crossTrackAlongPsi ? dep.sigmaPsiRadians : dep.sigmaPhiRadians;
        const double sigmaPerpMm = standoffMm * std::tan(sigmaAngle);
        double lowerMm = 1.2 * sigmaPerpMm;
        double upperMm = 2.3 * sigmaPerpMm;
        if (!positiveFinite(lowerMm) || !std::isfinite(upperMm)) {
            return std::nullopt;
        }

        const PaperGaussianDeposition deposition(dep);
        const auto rippleAt = [&](double spacingMm) {
            return trackRippleRatio(spacingMm, standoffMm, crossTrackAlongPsi, deposition);
        };
        double lowerRipple = rippleAt(lowerMm);
        const double upperRipple = rippleAt(upperMm);
        if (upperRipple <= maxAllowedRippleRatio) {
            lowerMm = upperMm;
            lowerRipple = upperRipple;
        } else {
            if (lowerRipple > maxAllowedRippleRatio) {
                return std::nullopt;
            }
            // Keep the feasible endpoint so the returned value stays within the limit.
            for (int iteration = 0; iteration < 25; ++iteration) {
                const double midpointMm = lowerMm + (upperMm - lowerMm) * 0.5;
                const double midpointRipple = rippleAt(midpointMm);
                if (midpointRipple <= maxAllowedRippleRatio) {
                    lowerMm = midpointMm;
                    lowerRipple = midpointRipple;
                } else {
                    upperMm = midpointMm;
                }
            }
        }

        return OptimalTrackSpacingResult{
            sigmaPerpMm / 1000.0, lowerMm / 1000.0, lowerRipple * 100.0, lowerMm / sigmaPerpMm
        };
    }
}
