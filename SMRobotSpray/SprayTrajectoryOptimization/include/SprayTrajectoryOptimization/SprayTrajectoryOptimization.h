#pragma once

#include <SprayCore/SprayModel.h>
#include <SprayThicknessPrediction/ThicknessPrediction.h>
#include <SprayTrajectoryCore/SprayTrajectory.h>
#include <WorkpieceCore/WorkpieceModel.h>

#include <Eigen/Core>

#include <cstddef>
#include <string>
#include <vector>

namespace sprayoptimization
{
    struct SprayTrajectoryEvaluation
    {
        spraythickness::ThicknessPredictionResult thickness;
        double cycleTime{ 0.0 };
        double score{ 0.0 };
        bool valid{ true };
        std::vector<std::string> warnings;
    };

    struct SprayEvaluationWeights
    {
        double meanAbsErrorWeight{ 1.0 };
        double maxAbsErrorWeight{ 1.0 };
        double cycleTimeWeight{ 0.0 };
    };

    struct SprayOptimizationOptions
    {
        spraythickness::ThicknessPredictionOptions thicknessOptions;
        SprayEvaluationWeights weights;
        std::vector<double> speedScaleCandidates{ 0.8, 1.0, 1.2 };
    };

    struct SprayOptimizationTask
    {
        sprayworkpiece::WorkpieceModel workpiece;
        spraycore::SprayTool tool;
        spraycore::SprayProcess process;
        spraytrajectory::SprayTrajectory initialTrajectory;
        SprayOptimizationOptions options;
    };

    struct SprayOptimizationResult
    {
        spraytrajectory::SprayTrajectory trajectory;
        SprayTrajectoryEvaluation evaluation;
        bool improved{ false };
        std::vector<std::string> warnings;
    };

    enum class PassTargetThicknessMode
    {
        ReferenceNominal = 0,
        ExplicitThickness = 1
    };

    struct PassSpeedOptimizationOptions
    {
        PassTargetThicknessMode targetMode{ PassTargetThicknessMode::ReferenceNominal };
        double referenceSpeedMetersPerSecond{ 0.50 };
        double explicitTargetThicknessMeters{ 20.0e-6 };
        double minSpeedMetersPerSecond{ 0.10 };
        double maxSpeedMetersPerSecond{ 0.80 };
        double maxAccelerationMetersPerSecondSquared{ 2.50 };
        double arcSampleStepMeters{ 0.0015 };
        double gaussianCutoffSigmas{ 3.5 };
        double firstOrderSmoothness{ 0.02 };
        double secondOrderSmoothness{ 0.05 };
        double referenceRegularization{ 1.0e-5 };

        // tcpPose is the controlled UTOOL pose. Apply the local nozzle offset
        // after pose interpolation, exclusively for raycasting and deposition.
        Eigen::Vector3d sprayDirectionLocal = -Eigen::Vector3d::UnitZ();
        Eigen::Vector3d tcpOffsetDirectionLocal = Eigen::Vector3d::UnitZ();
        double sprayPointOffsetMeters{ 0.0 };
        Eigen::Vector3d powderFeedDirectionLocal = Eigen::Vector3d::UnitX();

        bool enableBvhOcclusion{ true };
        bool enableHistoryCorrection{ true };
        bool autoFlipBackFacingNormals{ true };
        int maxHistoryIterations{ 3 };
        double shadowBiasMeters{ 1.0e-5 };
        double turnaroundBreakAngleDegrees{ 75.0 };
        double jumpBreakDistanceMeters{ 0.0 };
        // -1 optimizes every detected active spray pass independently; >= 0 optimizes only that pass.
        int selectedPassIndex{ -1 };
        bool enableMultiPassSurfaceFluxOptimization{ true };
        double nominalTrackSpacingMeters{ 0.0 };
        int defaultCntValue{ 100 };
        double speedOverrideRatio{ 1.0 };
    };

    struct PassTargetThicknessSample
    {
        double arcLengthMeters{ 0.0 };
        Eigen::Vector3d sprayPointPosition = Eigen::Vector3d::Zero();
        Eigen::Vector3d tcpPosition = Eigen::Vector3d::Zero();
        Eigen::Vector3d targetPosition = Eigen::Vector3d::Zero();
        Eigen::Vector3d targetNormal = Eigen::Vector3d::UnitZ();
        double standoffDistanceMeters{ 0.0 };
        double incidenceAngleDegrees{ 90.0 };
        double beforeThicknessMeters{ 0.0 };
        double afterThicknessMeters{ 0.0 };
        bool valid{ false };
        bool occluded{ false };
        bool interiorWeightActive{ false };
        double stripWidthMeters{ 0.0 };
        double idealSlownessSecondsPerMeter{ 0.0 };
    };

    struct PassUniformityMetrics
    {
        std::size_t validSampleCount{ 0 };
        double minThicknessMeters{ 0.0 };
        double maxThicknessMeters{ 0.0 };
        double meanThicknessMeters{ 0.0 };
        double stdDevThicknessMeters{ 0.0 };
        double coefficientOfVariation{ 0.0 };
        double rangeThicknessMeters{ 0.0 };
        double maxAbsErrorMeters{ 0.0 };
        double rmseMeters{ 0.0 };
    };

    struct SinglePassSpeedResult
    {
        int passIndex{ 0 };
        std::size_t segmentIndex{ 0 };
        std::size_t startPointIndex{ 0 };
        // On a continuous pass the segment's point count denotes the next segment's first point.
        std::size_t endPointIndex{ 0 };
        double passLengthMeters{ 0.0 };
        double targetThicknessMeters{ 0.0 };
        std::vector<double> beforeSegmentSpeedsMetersPerSecond;
        std::vector<double> segmentSpeedsMetersPerSecond;
        std::vector<PassTargetThicknessSample> samples;
        PassUniformityMetrics beforeMetrics;
        PassUniformityMetrics afterMetrics;
        int qpIterations{ 0 };
        int historyIterations{ 0 };
        double kktResidual{ 0.0 };
        std::size_t minClampedCount{ 0 };
        std::size_t maxClampedCount{ 0 };
        std::size_t accelClampedCount{ 0 };
        // Original destination indices (flattened program order), including linear air leads.
        std::vector<std::size_t> lockedPointIndices;
        std::vector<int> lockedSegmentTicks;
    };

    struct PassSpeedOptimizationDiagnostics
    {
        std::size_t detectedPassCount{ 0 };
        std::size_t optimizedPassCount{ 0 };
        std::size_t totalMotionSegments{ 0 };
        std::size_t validTargetCount{ 0 };
        std::size_t occludedTargetCount{ 0 };
        std::size_t missedTargetCount{ 0 };
        double minAssignedSpeedMetersPerSecond{ 0.0 };
        double maxAssignedSpeedMetersPerSecond{ 0.0 };
        double maxKktResidual{ 0.0 };
        double elapsedMilliseconds{ 0.0 };
        double detectedNominalSpacingMeters{ 0.0 };
        double nominalTrackSpacingMeters{ 0.0 };
        std::size_t beforeMotionTicks{ 0 };
        std::size_t afterMotionTicks{ 0 };
        double beforeSpraySeconds{ 0.0 };
        double afterSpraySeconds{ 0.0 };
        double kernelSolveMilliseconds{ 0.0 };
    };

    struct PassSpeedOptimizationTask
    {
        sprayworkpiece::WorkpieceModel workpiece;
        spraycore::SprayTool tool;
        spraycore::SprayProcess process;
        spraytrajectory::SprayTrajectory initialTrajectory;
        spraythickness::PaperGaussianParameters deposition;
        spraythickness::HeatHistoryParameters history;
        PassSpeedOptimizationOptions options;
    };

    struct PassSpeedOptimizationResult
    {
        spraytrajectory::SprayTrajectory trajectory;
        std::vector<SinglePassSpeedResult> passes;
        std::vector<std::vector<double>> speedMatrixMetersPerSecond;
        double targetThicknessMeters{ 0.0 };
        PassUniformityMetrics overallBeforeMetrics;
        PassUniformityMetrics overallAfterMetrics;
        PassSpeedOptimizationDiagnostics diagnostics;
        bool success{ false };
        bool improved{ false };
        std::vector<std::string> warnings;
    };

    class SprayTrajectoryEvaluator
    {
    public:
        static SprayTrajectoryEvaluation evaluate(
            const sprayworkpiece::WorkpieceModel& workpiece,
            const spraycore::SprayTool& tool,
            const spraycore::SprayProcess& process,
            const spraytrajectory::SprayTrajectory& trajectory,
            const SprayOptimizationOptions& options = {});
    };

    class SprayTrajectoryOptimizer
    {
    public:
        static SprayOptimizationResult optimizeSpeedScale(
            const SprayOptimizationTask& task);

        static PassSpeedOptimizationResult optimizePassSpeeds(
            const PassSpeedOptimizationTask& task);
        // Coating workbench process: include travel and inter-pass links in the surface fit.
        static PassSpeedOptimizationResult optimizeContinuousPassSpeeds(
            const PassSpeedOptimizationTask& task);
        static std::size_t countContinuousSprayPasses(
            const spraytrajectory::SprayTrajectory& trajectory,
            double turnaroundBreakAngleDegrees = 75.0,
            double jumpBreakDistanceMeters = 0.0);

        static std::size_t countActiveSprayPasses(
            const spraytrajectory::SprayTrajectory& trajectory,
            double turnaroundBreakAngleDegrees = 75.0,
            double jumpBreakDistanceMeters = 0.0);

        static double computeOptimalTrackSpacingMeters(
            double standoffDistanceMeters,
            const spraythickness::PaperGaussianParameters& deposition = {},
            double maxAllowedRippleRatio = 0.01,
            bool alongMinorAxis = false);

        static double computeReferenceNominalPassThickness(
            const spraycore::SprayProcess& process,
            const spraythickness::PaperGaussianParameters& deposition,
            const spraythickness::HeatHistoryParameters& history,
            double referenceSpeedMetersPerSecond,
            bool enableHistoryCorrection = true,
            bool alongMinorAxis = false);

        static bool exportTrajectoryPointText(
            const spraytrajectory::SprayTrajectory& trajectory,
            const std::string& filePath,
            std::string* errorMessage = nullptr);

        static bool exportSpeedMatrixCsv(
            const PassSpeedOptimizationResult& result,
            const std::string& filePath,
            std::string* errorMessage = nullptr);

        static bool updateFanucLsSpeeds(
            const std::string& sourceLsText,
            const spraytrajectory::SprayTrajectory& optimizedTrajectory,
            std::string& updatedLsText,
            std::string* errorMessage = nullptr);
    };
}
