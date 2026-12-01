#pragma once
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <array>

namespace rws_native_program {
// Frozen geometry-conditioned four-control model. No point IDs or path templates.
class GeometricCntPath {
public:
    static const char* modelHash();
    // Coordinates and returned residuals are metres; nodes use nominal polyline arc.
    static std::vector<Eigen::Vector3d> residual(
        const std::array<Eigen::Vector3d,4>& points, double speed, double cnt);
    static std::vector<ProgramDemoSample> sample(const std::vector<ProgramDemoMove>& moves,
        int frameRate, std::size_t& corners, ProgramDemoCalibration* report,
        const std::function<bool()>& cancelled);
};
}
