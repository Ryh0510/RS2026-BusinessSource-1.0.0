#pragma once
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <array>

namespace rws_native_program {
// Frozen, path-specific RG calibration. No controller connection or commands.
class CalibratedCntPath {
public:
    struct Prediction {
        std::vector<Eigen::Isometry3d> poses; // in the original UF2, metres
        std::vector<std::array<double,6>> joints; // FANUC controller radians
    };
    static const char* modelHash();
    static std::vector<ProgramDemoMove> controls(std::size_t window, double speed, double cnt);
    static Prediction predict(std::size_t window, double speed, double cnt);
    // Replace the interior of matched windows. Embedded boundaries retain the
    // generic sampler's outside corners; small endpoint corrections taper to zero.
    static void apply(const std::vector<ProgramDemoMove>& moves,
        std::vector<ProgramDemoSample>& samples, ProgramDemoCalibration& report,
        const std::function<bool()>& cancelled,
        const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk);
};
}
