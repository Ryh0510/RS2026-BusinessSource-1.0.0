#pragma once

#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>
#include <Eigen/Core>

namespace sprayoptimization::detail
{
    constexpr double itp = 0.008;
    constexpr int boxWidth = 36;
    struct MotionBlock
    {
        Eigen::Vector3d delta;
        double length;
        int gapAfter;
        int minTicks;
        int maxTicks;
        int beforeTicks;
        double originalSpeed;
        bool air;
    };

    struct TimingFit
    {
        // Includes fixed context on both sides up to one filter support.
        std::vector<MotionBlock> blocks;
        int firstVariable = 0;
        int variableCount = 0;
        std::vector<int> ticks;
        std::vector<double> sampleArcs;
        Eigen::VectorXd target;
        Eigen::VectorXd weights;
    };

    int commandTicks(double length, double command, double overrideRatio);
    double lockedCommand(double length, int ticks, double overrideRatio);
    Eigen::VectorXd filteredSlowness(const TimingFit& fit);
    void fitIntegerTicks(TimingFit& fit, const PassSpeedOptimizationOptions& options,
        SinglePassSpeedResult& result, double& kernelSolveMilliseconds);
}
