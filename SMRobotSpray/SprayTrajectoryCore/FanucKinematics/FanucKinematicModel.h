#pragma once

#include <cstddef>

namespace spraytrajectory
{
    struct FanucCntV2Options
    {
        double itp_ms{ 8.0 };
        std::size_t filter_n1{ 36 };
        std::size_t filter_n2{ 36 };
        double output_dt_ms{ 4.0 };
        double speedOverrideRatio{ 1.0 };
        int defaultCntValue{ 100 };
    };

    struct FanucKinematicProfile
    {
        static constexpr double itpSeconds = 0.008;
        static constexpr double sampleSeconds = 0.004;
        static constexpr std::size_t stepsPerItp = 2;
        double baseAccelerationSeconds{ 0.584 };
        double firstFilterFraction{ 2.0 / 3.0 };
        double accPercent{ 100.0 };
        double overrideRatio{ 1.0 };
        double maxPhysicalAccelMetersPerSecSq{ 6.5 };

        static FanucKinematicProfile default10kgGunAcc100();
    };

    struct FanucSegmentTiming
    {
        std::size_t ticks;
        double durationSeconds;
        std::size_t steps4ms;
        double actualSpeedMps;
    };

    struct FanucDualFilterWindow
    {
        std::size_t n1;
        std::size_t n2;
        bool shortChainCompressed;
        bool physicalLimitApplied;
    };

    struct FanucSpeedLock
    {
        double commandSpeedMps;
        double actualSpeedMps;
    };

    FanucSegmentTiming computeSegmentItpTicks(
        double distanceMeters, double cmdSpeedMps, const FanucKinematicProfile& profile);
    FanucDualFilterWindow resolveDualFilterWindow(
        std::size_t chainStepCount4ms, double maxDeltaSpeedMps, double accPercent,
        const FanucKinematicProfile& profile);
    std::size_t computeCntDelaySteps(
        int cntValue, bool isFine, std::size_t n1, std::size_t n2);

    double recommendedDistanceForTicks(
        double targetActualSpeedMps, std::size_t targetTicks);
    std::size_t nearestTicksForSpeed(double distanceMeters, double targetActualSpeedMps);
    FanucSpeedLock lockCommandSpeedForTicks(
        double distanceMeters, std::size_t targetTicks, const FanucKinematicProfile& profile);
}
