#include <SprayTrajectoryCore/FanucKinematics/FanucKinematicModel.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace spraytrajectory
{
    namespace
    {
        constexpr double kItp = FanucKinematicProfile::itpSeconds;
        constexpr double kStep = FanucKinematicProfile::sampleSeconds;

        bool positive(double value)
        {
            return std::isfinite(value) && value > 0.0;
        }

        void validateOverride(const FanucKinematicProfile& profile)
        {
            if(!positive(profile.overrideRatio) || profile.overrideRatio > 1.0) {
                throw std::invalid_argument("FANUC override must be in (0, 1].");
            }
        }

        std::size_t stepCount(double count)
        {
            if(!std::isfinite(count) ||
               count >= static_cast<double>(std::numeric_limits<std::ptrdiff_t>::max())) {
                throw std::length_error("FANUC sample count exceeds the supported range.");
            }
            return static_cast<std::size_t>(count);
        }

        std::size_t firstWindow(std::size_t total, double fraction)
        {
            // Round the larger window upward to preserve the calibrated 98/48 split.
            return std::clamp(stepCount(std::ceil(static_cast<double>(total) * fraction)),
                std::size_t{1}, total - 1);
        }
    }

    FanucKinematicProfile FanucKinematicProfile::default10kgGunAcc100()
    {
        return {};
    }

    FanucSegmentTiming computeSegmentItpTicks(
        double distanceMeters, double cmdSpeedMps, const FanucKinematicProfile& profile)
    {
        validateOverride(profile);
        if(!std::isfinite(distanceMeters) || distanceMeters < 0.0 || !positive(cmdSpeedMps)) {
            throw std::invalid_argument("FANUC segment requires finite distance and positive speed.");
        }
        const double exactTicks = (distanceMeters / cmdSpeedMps) / profile.overrideRatio / kItp;
        const auto ticks = stepCount(std::max(1.0, std::ceil(exactTicks)));
        const double duration = kItp * static_cast<double>(ticks);
        return { ticks, duration, FanucKinematicProfile::stepsPerItp * ticks, distanceMeters / duration };
    }

    FanucDualFilterWindow resolveDualFilterWindow(
        std::size_t chainStepCount4ms, double maxDeltaSpeedMps, double accPercent,
        const FanucKinematicProfile& profile)
    {
        const double fraction = profile.firstFilterFraction;
        if(!positive(profile.baseAccelerationSeconds) || !positive(accPercent)
           || !positive(profile.maxPhysicalAccelMetersPerSecSq)
           || !positive(fraction) || fraction >= 1.0
           || !std::isfinite(maxDeltaSpeedMps) || maxDeltaSpeedMps < 0.0) {
            throw std::invalid_argument("Invalid FANUC acceleration profile.");
        }
        const auto baseline = stepCount(std::max(2.0,
            std::round(profile.baseAccelerationSeconds * (100.0 / accPercent) / kStep)));
        auto total = std::clamp(chainStepCount4ms, std::size_t{2}, baseline);
        const bool compressed = total < baseline;
        const auto minimumFirst = stepCount(std::ceil(
            maxDeltaSpeedMps / profile.maxPhysicalAccelMetersPerSecSq / kStep));
        auto first = firstWindow(total, fraction);
        const bool limited = first < minimumFirst;
        if(limited) {
            // Find the first total whose split satisfies the acceleration bound.
            total = std::max(total, minimumFirst + 1);
            if(firstWindow(total, fraction) < minimumFirst) {
                auto high = stepCount(std::ceil(static_cast<double>(minimumFirst) / fraction));
                while(total < high) {
                    const auto mid = total + (high - total) / 2;
                    if(firstWindow(mid, fraction) < minimumFirst) {
                        total = mid + 1;
                    } else {
                        high = mid;
                    }
                }
            }
            first = firstWindow(total, fraction);
        }
        return { first, total - first, compressed, limited };
    }

    std::size_t computeCntDelaySteps(int cntValue, bool isFine, std::size_t n1, std::size_t n2)
    {
        if(isFine || cntValue <= 0 || cntValue >= 100) {
            return 0;
        }
        return stepCount(std::round((1.0 - cntValue / 100.0) *
            (static_cast<double>(n1) + static_cast<double>(n2))));
    }

    double recommendedDistanceForTicks(double targetActualSpeedMps, std::size_t targetTicks)
    {
        if(!positive(targetActualSpeedMps) || targetTicks == 0) {
            throw std::invalid_argument("FANUC speed lock requires positive speed and tick count.");
        }
        return targetActualSpeedMps * (kItp * static_cast<double>(targetTicks));
    }

    std::size_t nearestTicksForSpeed(double distanceMeters, double targetActualSpeedMps)
    {
        if(!positive(distanceMeters) || !positive(targetActualSpeedMps)) {
            throw std::invalid_argument("FANUC speed lock requires positive distance and speed.");
        }
        const double ideal = (distanceMeters / targetActualSpeedMps) / kItp;
        const auto lower = stepCount(std::max(1.0, std::floor(ideal)));
        const auto upper = stepCount(std::max(1.0, std::ceil(ideal)));
        const double lowerError = std::abs(distanceMeters / (kItp * lower) - targetActualSpeedMps);
        const double upperError = std::abs(distanceMeters / (kItp * upper) - targetActualSpeedMps);
        return lowerError < upperError ? lower : upper;
    }

    FanucSpeedLock lockCommandSpeedForTicks(
        double distanceMeters, std::size_t targetTicks, const FanucKinematicProfile& profile)
    {
        validateOverride(profile);
        if(!positive(distanceMeters) || targetTicks == 0) {
            throw std::invalid_argument("FANUC speed lock requires positive distance and tick count.");
        }
        const double actual = distanceMeters / (kItp * static_cast<double>(targetTicks));
        const double lower = actual / profile.overrideRatio;
        const double upper = targetTicks == 1 ? std::numeric_limits<double>::infinity()
            : distanceMeters / (kItp * static_cast<double>(targetTicks - 1)) / profile.overrideRatio;
        const double command = lower + std::min(0.002, (upper - lower) / 2.0);
        if(computeSegmentItpTicks(distanceMeters, command, profile).ticks != targetTicks) {
            throw std::range_error("FANUC speed lock cannot represent the requested tick interval.");
        }
        return { command, actual };
    }
}
