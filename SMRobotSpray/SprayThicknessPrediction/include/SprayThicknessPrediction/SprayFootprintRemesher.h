#pragma once

#include <SprayThicknessPrediction/ThicknessPrediction.h>

#include <functional>
#include <utility>

namespace spraythickness
{
    inline constexpr std::size_t kMaxSprayFootprintTriangles = 8000000;

    struct SprayFootprintRemeshOptions
    {
        PaperGaussianParameters deposition;
        double sprayHeightMeters{ 0.110 };
        int minTrianglesPerFootprint{ 20 };
        double footprintCutoffRatio{ 0.05 };
        double sharpEdgeAngleDegrees{ 40.0 };
        unsigned int remeshIterations{ 3 };
        std::size_t maxOutputTriangles{ kMaxSprayFootprintTriangles };
        bool allowCoarsening{ true };
        // Original face ordinals. Empty means the entire mesh.
        std::vector<std::uint32_t> targetFaceIndices;
    };

    struct SprayFootprintRemeshReport
    {
        bool success{ false };
        bool cancelled{ false };
        std::string message;
        double footprintMajorHalfAxisMeters{ 0.0 };
        double footprintMinorHalfAxisMeters{ 0.0 };
        double footprintAreaSquareMeters{ 0.0 };
        double targetEdgeLengthMeters{ 0.0 };
        std::size_t inputTriangleCount{ 0 };
        std::size_t outputTriangleCount{ 0 };
        // Conservative lower bound over the certified interior, for any spray roll.
        int verifiedMinTrianglesInFootprint{ 0 };
        double verifiedMeanTrianglesInFootprint{ 0.0 };
        std::size_t verificationCenters{ 0 };
        double minAngleDegreesP10{ 0.0 };
        double minAngleDegreesMedian{ 0.0 };
        double elapsedSeconds{ 0.0 };
    };

    // Interior excludes the equivalent footprint radius around open edges and
    // selection seams. An empty interior, failed certification, or an aborted
    // operation returns an empty model. Progress and cancellation run on the
    // caller's thread (outside OpenMP regions).
    std::pair<sprayworkpiece::WorkpieceModel, SprayFootprintRemeshReport> remeshWorkpieceForFootprint(
        const sprayworkpiece::WorkpieceModel& input,
        const SprayFootprintRemeshOptions& options = {},
        std::function<bool()> isCancelled = {},
        std::function<void(int, const std::string&)> onProgress = {});
}
