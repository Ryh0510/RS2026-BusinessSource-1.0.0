#pragma once

#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <NativePlanning/ProjectMotionPlanning/CoordinatedInverseKinematics.h>
#include <SimulationProject/ProjectDocument.h>
#include <functional>

namespace rws_native_program {

struct PlacementSearchOptions {
    Eigen::Isometry3d reference = Eigen::Isometry3d::Identity();
    // Offsets from reference origin, along WORLD axes, metres.
    Eigen::Vector3d minimumOffset{-0.8,-1.2,-0.6}, maximumOffset{0.8,1.2,0.6};
    int verticalAxis = -1; // USER X/Y/Z, or no preference.
    int verticalDirection = 0; // +up, -up, either.
    bool requireVertical = false, rotate = true;
    int candidateBudget = 160;
    int endpointBudget = 12, fullBudget = 5, resultCount = 3;
};

enum class PlacementCheck { Representative, AllControls, FullPath };

struct PlacementEvaluation {
    double coverage = 0, maxPositionError = 0, maxOrientationError = 0;
    double maxJointStep = 0, minimumLimitMargin = 0;
    double minimumJacobianSigma = 0;
    double interpolationPositionError = 0, interpolationOrientationError = 0;
    std::size_t pointCount = 0;
    bool fullPath = false, collisionChecked = false;
    std::string detail;
};

struct PlacementCandidate {
    Eigen::Isometry3d frame = Eigen::Isometry3d::Identity();
    PlacementEvaluation evaluation;
    double verticalError = 0, referenceDistance = 0;
};

struct PlacementSearchResult {
    std::vector<PlacementCandidate> candidates;
    bool cancelled = false;
    std::size_t evaluated = 0;
    std::string message;
};

class PlacementSearch {
public:
    using Evaluator = std::function<PlacementEvaluation(const Eigen::Isometry3d&,PlacementCheck)>;
    using Cancelled = std::function<bool()>;
    using Progress = std::function<void(const std::string&,std::size_t,std::size_t)>;
    static double verticalError(const Eigen::Isometry3d&,const PlacementSearchOptions&);
    static std::vector<Eigen::Isometry3d> frames(const PlacementSearchOptions&);
    static PlacementSearchResult run(const PlacementSearchOptions&,const Evaluator&,
        const Cancelled& = {},const Progress& = {});
};

// Owns isolated native model callbacks. All input moves are USER-local, including
// world/workpiece records converted once against the captured reference frame.
struct PlacementSearchRequest {
    simulation_project::ProjectDocument document;
    std::filesystem::path basePath;
    std::string robotId;
    std::vector<std::string> names;
    std::vector<double> seed;
    std::vector<ProgramDemoMove> localMoves;
    std::function<Eigen::Isometry3d(const std::vector<double>&)> forward;
    rws_native_planning::CoordinatedIkModel coordinated;
    rws_native_planning::StoredMotionPlan coordinatedSource;
    rws_native_planning::CoordinatedIkOptions coordinatedOptions;
    // Captured positioner frame at the start of the search.
    Eigen::Isometry3d referenceWorkpiece = Eigen::Isometry3d::Identity();
    int frameRate = 30;
};

PlacementSearchResult searchTrajectoryPlacement(const PlacementSearchRequest&,
    const PlacementSearchOptions&,const PlacementSearch::Cancelled& = {},const PlacementSearch::Progress& = {});

}
