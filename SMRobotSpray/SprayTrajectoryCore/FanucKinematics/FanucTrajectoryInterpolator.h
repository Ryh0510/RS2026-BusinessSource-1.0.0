#pragma once

#include <SprayTrajectoryCore/FanucKinematics/FanucKinematicModel.h>
#include <SprayTrajectoryCore/SprayTrajectory.h>

#include <functional>

namespace spraytrajectory
{
    std::size_t fanucCntGapTicks(const SprayPathPoint& finish, bool nextIsJoint,
        std::size_t windowSum, int defaultCntValue = 100);

    struct FanucInterpolationDiagnostics
    {
        std::size_t physicalLimitChainCount{ 0 };
    };

    std::vector<SprayTrajectorySample> interpolateFanucTrajectory4ms(
        const SprayTrajectory& trajectory,
        const FanucKinematicProfile& profile = FanucKinematicProfile::default10kgGunAcc100(),
        FanucInterpolationDiagnostics* diagnostics = nullptr);

    std::vector<SprayTrajectorySample> interpolateFanucCntV2(
        const SprayTrajectory& trajectory, const FanucCntV2Options& options = {},
        const std::function<bool()>& cancelled = {});
    std::vector<SprayTrajectorySample> interpolateFanucCntV2(
        const SprayTrajectory& trajectory, const FanucCntV2Options& options,
        const std::function<bool()>& cancelled, std::vector<std::size_t>* sourceEdges);

    void applyNozzleExitOffset(
        std::vector<SprayTrajectorySample>& samples, const Eigen::Vector3d& nozzleExitOffsetLocal);
}
