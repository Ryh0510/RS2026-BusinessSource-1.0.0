#pragma once

#include "PaintingAnalysisMeshAdapter.h"
#include "ThicknessUniformityAnalysis.h"

#include <SprayThicknessPrediction/AlgorithmReproduction.h>
#include <SprayThicknessPrediction/ThicknessPrediction.h>
#include <SprayTrajectoryCore/SprayTrajectory.h>
#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>
#include <VisualizationSDK/SurfaceScalarOverlay.h>

#include <QString>

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

namespace robot_qt_viewer
{
    enum class CoatingAnalysisMode
    {
        Prediction = 0,
        Simulation = 1,
        Reproduction = 2,
        SpeedOptimization = 3
    };

    struct CoatingAnalysisModelInfo
    {
        std::size_t subMeshCount = 0;
        std::size_t vertexCount = 0;
        std::size_t triangleCount = 0;
        double sizeXMeters = 0.0;
        double sizeYMeters = 0.0;
        double sizeZMeters = 0.0;
        bool valid = false;
    };

    struct CoatingAnalysisTrajectoryInfo
    {
        std::size_t pointCount = 0;
        std::size_t warningCount = 0;
        double startTimeSeconds = 0.0;
        double endTimeSeconds = 0.0;
        double durationSeconds = 0.0;
        double pathLengthMeters = 0.0;
        double averageSpeedMetersPerSecond = 0.0;
        double rangeXMeters = 0.0;
        double rangeYMeters = 0.0;
        double rangeZMeters = 0.0;
        bool valid = false;
    };

    struct CoatingAnalysisSession
    {
        QString objectId;
        bool useRefinedMesh = false;
        QString modelName;
        QString sourcePath;
        QString trajectoryName;
        QString trajectoryPath;
        Eigen::Isometry3d trajectoryFileFromWorld = Eigen::Isometry3d::Identity();
        CoatingAnalysisModelInfo modelInfo;
        CoatingAnalysisTrajectoryInfo trajectoryInfo;
        spraytrajectory::SprayTrajectory trajectory;
        spraytrajectory::SprayTrajectory originalTrajectory;
        bool hasOriginalTrajectory = false;
        sprayoptimization::PassSpeedOptimizationResult speedOptimization;
        double optimizationReferenceSpeed = 0.0;
        bool hasSpeedOptimizationResult = false;
        std::vector<spraytrajectory::SprayPathPoint> waypoints;
        std::vector<std::optional<Eigen::Vector3d>> surfaceTargets;
        PaintingAnalysisMeshBinding binding;
        std::shared_ptr<assetcore::ModelDesc> predictionDisplayModel;
        spraythickness::ThicknessPredictionResult prediction;
        spraythickness::AlgorithmReproductionResult reproduction;
        smrobot::visualization::SurfaceScalarOverlay overlay;
        smrobot::visualization::SurfaceScalarOverlay thicknessOverlay;
        double predictionElapsedSeconds = 0.0;
        bool hasResult = false;
        bool hasReproductionResult = false;
        bool showModel = true;
        bool showTrajectory = true;
        bool showSprayPoints = true;
        bool showTcpPoints = true;
        bool showThickness = false;
        bool thicknessPickEnabled = false;
        bool showRelativeError = false;
        bool manualThicknessRange = false;
        double minimumDisplayThicknessMeters = 0.0;
        double maximumDisplayThicknessMeters = 0.0;
        ThicknessUniformityStatistics uniformityStatistics;

        void clearResult()
        {
            binding.sampleIndicesBySubMesh.clear();
            predictionDisplayModel.reset();
            prediction = spraythickness::ThicknessPredictionResult();
            reproduction = spraythickness::AlgorithmReproductionResult();
            overlay = smrobot::visualization::SurfaceScalarOverlay();
            thicknessOverlay = smrobot::visualization::SurfaceScalarOverlay();
            predictionElapsedSeconds = 0.0;
            hasResult = false;
            hasReproductionResult = false;
            showThickness = false;
            thicknessPickEnabled = false;
            showRelativeError = false;
            uniformityStatistics = ThicknessUniformityStatistics();
        }

        void clear()
        {
            const bool preservedShowModel = showModel;
            const bool preservedShowTrajectory = showTrajectory;
            const bool preservedShowSprayPoints = showSprayPoints;
            const bool preservedShowTcpPoints = showTcpPoints;
            objectId.clear();
            useRefinedMesh = false;
            modelName.clear();
            sourcePath.clear();
            trajectoryName.clear();
            trajectoryPath.clear();
            trajectoryFileFromWorld.setIdentity();
            modelInfo = CoatingAnalysisModelInfo();
            trajectoryInfo = CoatingAnalysisTrajectoryInfo();
            trajectory = spraytrajectory::SprayTrajectory();
            originalTrajectory = spraytrajectory::SprayTrajectory();
            hasOriginalTrajectory = false;
            speedOptimization = sprayoptimization::PassSpeedOptimizationResult();
            hasSpeedOptimizationResult = false;
            waypoints.clear();
            surfaceTargets.clear();
            clearResult();
            manualThicknessRange = false;
            minimumDisplayThicknessMeters = 0.0;
            maximumDisplayThicknessMeters = 0.0;
            showModel = preservedShowModel;
            showTrajectory = preservedShowTrajectory;
            showSprayPoints = preservedShowSprayPoints;
            showTcpPoints = preservedShowTcpPoints;
        }
    };
}
