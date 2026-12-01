#pragma once

#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>

namespace sprayoptimization::detail
{
    PassSpeedOptimizationResult optimizeSurfaceFlux(const PassSpeedOptimizationTask& task, bool continuous = false);
}
