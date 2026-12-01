#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>
#include <SprayThicknessPrediction/PaperGaussianDeposition.h>

#include "PassGeometry.h"
#include "SurfaceFluxOptimization.h"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <regex>
#include <sstream>
#include <utility>

namespace sprayoptimization
{
    namespace
    {
        using namespace detail;
        constexpr double kMetersToMillimeters = 1000.0;
        constexpr double kMillimetersToMeters = 1.0e-3;

        Eigen::Vector3d orthogonalUnitAxis(
            const Eigen::Vector3d& preferred,
            const Eigen::Vector3d& normalAxis,
            const Eigen::Vector3d& fallback)
        {
            Eigen::Vector3d projected = preferred - preferred.dot(normalAxis) * normalAxis;
            if (projected.squaredNorm() > 1.0e-18)
                return projected.normalized();

            projected = fallback - fallback.dot(normalAxis) * normalAxis;
            if (projected.squaredNorm() > 1.0e-18)
                return projected.normalized();

            const Eigen::Vector3d alt = std::abs(normalAxis.x()) < 0.9
                ? Eigen::Vector3d::UnitX()
                : Eigen::Vector3d::UnitY();
            return (alt - alt.dot(normalAxis) * normalAxis).normalized();
        }

        spraythickness::PaperGaussianDeposition makeDepositionModel(
            const spraycore::SprayProcess& process,
            const spraythickness::PaperGaussianParameters& deposition)
        {
            const double processScale = std::max(
                0.0,
                process.flowRate * process.atomizationFactor * process.materialScale);
            return spraythickness::PaperGaussianDeposition(deposition, processScale);
        }

        struct DenseSubSample
        {
            std::size_t localSegIndex{ 0 };
            double sprayArcMid{ 0.0 };
            double sprayStepLength{ 0.0 };
            Eigen::Vector3d sprayPosition = Eigen::Vector3d::Zero();
            Eigen::Vector3d tcpPosition = Eigen::Vector3d::Zero();
            Eigen::Vector3d sprayDirection = -Eigen::Vector3d::UnitZ();
            Eigen::Vector3d majorAxis = Eigen::Vector3d::UnitX();
            Eigen::Vector3d minorAxis = Eigen::Vector3d::UnitY();
            double hintTargetDistance{ 0.0 };
            Eigen::Vector3d hintTargetNormal = Eigen::Vector3d::UnitZ();
        };

        struct BoxQpResult
        {
            Eigen::VectorXd u;
            int iterations{ 0 };
            double kktResidual{ 0.0 };
        };

        double kktBoxResidual(
            const Eigen::MatrixXd& H,
            const Eigen::VectorXd& g,
            const Eigen::VectorXd& u,
            double uMin,
            double uMax)
        {
            const Eigen::VectorXd grad = H * u - g;
            double maxRes = 0.0;
            for (Eigen::Index i = 0; i < u.size(); ++i)
            {
                const double projected = std::clamp(u[i] - grad[i], uMin, uMax);
                maxRes = std::max(maxRes, std::abs(u[i] - projected));
            }
            return maxRes;
        }

        BoxQpResult solveBoxQpSpd(
            const Eigen::MatrixXd& H,
            const Eigen::VectorXd& g,
            const Eigen::VectorXd& uInit,
            double uMin,
            double uMax)
        {
            const Eigen::Index n = g.size();
            BoxQpResult out;
            out.u = uInit.cwiseMax(uMin).cwiseMin(uMax);
            if (n == 0)
                return out;

            auto objective = [&H, &g](const Eigen::VectorXd& u) -> double
            {
                return 0.5 * u.dot(H * u) - g.dot(u);
            };

            // Stage 1: Primal-Dual Active Set with safeguarded LDLT subspace solves for moderate N.
            if (n <= 600)
            {
                std::vector<int> state(static_cast<std::size_t>(n), 0);
                for (Eigen::Index i = 0; i < n; ++i)
                {
                    if (out.u[i] <= uMin + 1.0e-12)
                        state[static_cast<std::size_t>(i)] = -1;
                    else if (out.u[i] >= uMax - 1.0e-12)
                        state[static_cast<std::size_t>(i)] = 1;
                }

                for (int iter = 0; iter < 35; ++iter)
                {
                    ++out.iterations;
                    const Eigen::VectorXd grad = H * out.u - g;
                    std::vector<Eigen::Index> freeIdx;
                    std::vector<Eigen::Index> fixedIdx;
                    freeIdx.reserve(static_cast<std::size_t>(n));
                    fixedIdx.reserve(static_cast<std::size_t>(n));

                    bool stateChanged = (iter == 0);
                    for (Eigen::Index i = 0; i < n; ++i)
                    {
                        int nextState = 0;
                        if (out.u[i] <= uMin + 1.0e-12 && grad[i] > 0.0)
                            nextState = -1;
                        else if (out.u[i] >= uMax - 1.0e-12 && grad[i] < 0.0)
                            nextState = 1;

                        if (nextState != state[static_cast<std::size_t>(i)])
                            stateChanged = true;
                        state[static_cast<std::size_t>(i)] = nextState;

                        if (nextState == 0)
                            freeIdx.push_back(i);
                        else
                            fixedIdx.push_back(i);
                    }

                    Eigen::VectorXd candidate = out.u;
                    for (Eigen::Index idx : fixedIdx)
                    {
                        candidate[idx] = state[static_cast<std::size_t>(idx)] < 0 ? uMin : uMax;
                    }

                    if (!freeIdx.empty())
                    {
                        const Eigen::Index nf = static_cast<Eigen::Index>(freeIdx.size());
                        Eigen::MatrixXd Hff(nf, nf);
                        Eigen::VectorXd rhs(nf);
                        for (Eigen::Index r = 0; r < nf; ++r)
                        {
                            const Eigen::Index ir = freeIdx[static_cast<std::size_t>(r)];
                            double rhsVal = g[ir];
                            for (Eigen::Index fixed : fixedIdx)
                                rhsVal -= H(ir, fixed) * candidate[fixed];
                            rhs[r] = rhsVal;
                            for (Eigen::Index c = 0; c < nf; ++c)
                                Hff(r, c) = H(ir, freeIdx[static_cast<std::size_t>(c)]);
                        }

                        Eigen::LDLT<Eigen::MatrixXd> ldlt(Hff);
                        if (ldlt.info() == Eigen::Success)
                        {
                            const Eigen::VectorXd uf = ldlt.solve(rhs);
                            if (uf.allFinite())
                            {
                                for (Eigen::Index r = 0; r < nf; ++r)
                                    candidate[freeIdx[static_cast<std::size_t>(r)]] = uf[r];
                            }
                        }
                    }

                    const Eigen::VectorXd projectedCandidate =
                        candidate.cwiseMax(uMin).cwiseMin(uMax);
                    const bool strictlyInterior = (candidate - projectedCandidate).lpNorm<Eigen::Infinity>() <= 1.0e-11;

                    if (strictlyInterior && !stateChanged)
                    {
                        out.u = projectedCandidate;
                        break;
                    }

                    // Safeguarded projected Armijo search between out.u and candidate.
                    const double f0 = objective(out.u);
                    double step = 1.0;
                    Eigen::VectorXd accepted = projectedCandidate;
                    for (int ls = 0; ls < 12; ++ls)
                    {
                        const Eigen::VectorXd trial =
                            (out.u + step * (candidate - out.u)).cwiseMax(uMin).cwiseMin(uMax);
                        const Eigen::VectorXd d = trial - out.u;
                        if (objective(trial) <= f0 + 1.0e-4 * grad.dot(d) + 1.0e-18)
                        {
                            accepted = trial;
                            break;
                        }
                        step *= 0.5;
                    }

                    const double moveNorm = (accepted - out.u).lpNorm<Eigen::Infinity>();
                    out.u = accepted;
                    if (moveNorm < 1.0e-11 && !stateChanged)
                        break;
                }
            }

            // Stage 2: Spectral Projected Gradient (Barzilai-Borwein) polish / large-N solver.
            const double diagScale = std::max(1.0e-15, H.diagonal().mean());
            const double tol = 1.0e-9 / std::max(1.0, diagScale);
            out.kktResidual = kktBoxResidual(H, g, out.u, uMin, uMax);

            if (out.kktResidual > tol)
            {
                Eigen::VectorXd grad = H * out.u - g;
                double alpha = 1.0 / std::max(1.0e-12, H.diagonal().maxCoeff());
                std::array<double, 8> historyF{};
                historyF.fill(objective(out.u));

                for (int iter = 0; iter < 250; ++iter)
                {
                    ++out.iterations;
                    const Eigen::VectorXd d =
                        (out.u - alpha * grad).cwiseMax(uMin).cwiseMin(uMax) - out.u;
                    if (d.lpNorm<Eigen::Infinity>() < 1.0e-12)
                        break;

                    const double fRef = *std::max_element(historyF.begin(), historyF.end());
                    const double gd = grad.dot(d);
                    const Eigen::VectorXd Hd = H * d;
                    const double dHd = d.dot(Hd);
                    const double fCurr = objective(out.u);

                    double step = 1.0;
                    while (step > 1.0e-6)
                    {
                        const double fTrial = fCurr + step * gd + 0.5 * step * step * dHd;
                        if (fTrial <= fRef + 1.0e-4 * step * gd + 1.0e-18)
                            break;
                        step *= 0.5;
                    }

                    const Eigen::VectorXd s = step * d;
                    const Eigen::VectorXd y = step * Hd;
                    out.u = (out.u + s).cwiseMax(uMin).cwiseMin(uMax);
                    grad += y;
                    historyF[static_cast<std::size_t>(iter % historyF.size())] = objective(out.u);

                    const double sy = s.dot(y);
                    const double ss = s.squaredNorm();
                    if (sy > 1.0e-24 && ss > 1.0e-24)
                        alpha = std::clamp(ss / sy, 1.0e-12, 1.0e12);

                    if ((iter & 7) == 7)
                    {
                        out.kktResidual = kktBoxResidual(H, g, out.u, uMin, uMax);
                        if (out.kktResidual <= tol)
                            break;
                    }
                }
            }

            out.kktResidual = kktBoxResidual(H, g, out.u, uMin, uMax);
            return out;
        }

        double meanAbsError(const spraythickness::ThicknessField& field)
        {
            if (field.results.empty())
                return 0.0;

            double sum = 0.0;
            for (const auto& result : field.results)
                sum += std::abs(result.error);

            return sum / static_cast<double>(field.results.size());
        }

        spraytrajectory::SprayTrajectory scaleTrajectoryTime(
            const spraytrajectory::SprayTrajectory& trajectory,
            double speedScale)
        {
            if (speedScale <= 0.0)
                return trajectory;

            spraytrajectory::SprayTrajectory scaled = trajectory;
            for (auto& segment : scaled.segments)
            {
                for (auto& point : segment.points)
                {
                    point.time /= speedScale;
                    point.velocity *= speedScale;
                }
            }
            return scaled;
        }
    }

    SprayTrajectoryEvaluation SprayTrajectoryEvaluator::evaluate(
        const sprayworkpiece::WorkpieceModel& workpiece,
        const spraycore::SprayTool& tool,
        const spraycore::SprayProcess& process,
        const spraytrajectory::SprayTrajectory& trajectory,
        const SprayOptimizationOptions& options)
    {
        SprayTrajectoryEvaluation evaluation;
        evaluation.thickness = spraythickness::SprayThicknessPredictor::predict(
            workpiece,
            tool,
            process,
            trajectory,
            options.thicknessOptions);

        evaluation.cycleTime = trajectory.duration();

        const double meanAbs = meanAbsError(evaluation.thickness.field);
        evaluation.score =
            options.weights.meanAbsErrorWeight * meanAbs
            + options.weights.maxAbsErrorWeight * evaluation.thickness.metrics.maxAbsError
            + options.weights.cycleTimeWeight * evaluation.cycleTime;

        evaluation.warnings = evaluation.thickness.warnings;
        evaluation.valid = evaluation.warnings.empty();
        return evaluation;
    }

    SprayOptimizationResult SprayTrajectoryOptimizer::optimizeSpeedScale(
        const SprayOptimizationTask& task)
    {
        SprayOptimizationResult result;
        result.trajectory = task.initialTrajectory;
        result.evaluation = SprayTrajectoryEvaluator::evaluate(
            task.workpiece,
            task.tool,
            task.process,
            task.initialTrajectory,
            task.options);

        if (task.initialTrajectory.empty())
        {
            result.warnings.push_back("Initial spray trajectory is empty.");
            return result;
        }

        SprayTrajectoryEvaluation bestEvaluation = result.evaluation;
        spraytrajectory::SprayTrajectory bestTrajectory = task.initialTrajectory;

        for (double speedScale : task.options.speedScaleCandidates)
        {
            if (speedScale <= 0.0)
            {
                result.warnings.push_back("Skipped non-positive speed scale candidate.");
                continue;
            }

            spraytrajectory::SprayTrajectory candidate = scaleTrajectoryTime(
                task.initialTrajectory,
                speedScale);

            SprayTrajectoryEvaluation candidateEvaluation = SprayTrajectoryEvaluator::evaluate(
                task.workpiece,
                task.tool,
                task.process,
                candidate,
                task.options);

            if (candidateEvaluation.score < bestEvaluation.score)
            {
                bestEvaluation = candidateEvaluation;
                bestTrajectory = candidate;
            }
        }

        result.improved = bestEvaluation.score < result.evaluation.score;
        result.trajectory = bestTrajectory;
        result.evaluation = bestEvaluation;
        return result;
    }

    std::size_t SprayTrajectoryOptimizer::countActiveSprayPasses(
        const spraytrajectory::SprayTrajectory& trajectory,
        double turnaroundBreakAngleDegrees,
        double jumpBreakDistanceMeters)
    {
        return detectActivePasses(
            trajectory,
            turnaroundBreakAngleDegrees,
            jumpBreakDistanceMeters).size();
    }

    double SprayTrajectoryOptimizer::computeReferenceNominalPassThickness(
        const spraycore::SprayProcess& process,
        const spraythickness::PaperGaussianParameters& deposition,
        const spraythickness::HeatHistoryParameters& history,
        double referenceSpeedMetersPerSecond,
        bool enableHistoryCorrection,
        bool alongMinorAxis)
    {
        const double speedMmPerSec = std::max(referenceSpeedMetersPerSecond * kMetersToMillimeters, 1.0e-3);
        const auto model = makeDepositionModel(process, deposition);
        const double dMm = model.referenceDistanceMillimeters();
        const double halfSpanMm = std::max(30.0, 4.5 * model.maxSigmaRadians() * dMm);
        const double dxMm = std::max(0.1, dMm * model.maxSigmaRadians() * 0.05);
        const int halfSteps = std::max(20, static_cast<int>(std::ceil(halfSpanMm / dxMm)));
        const double dt = dxMm / speedMmPerSec;
        const double coolingTime = std::max(history.coolingTimeSeconds, 1.0e-6);

        double accumulatedMm = 0.0;
        double tau = 0.0;
        double currentTime = 0.0;
        double lastTime = 0.0;

        for (int i = -halfSteps; i <= halfSteps; ++i)
        {
            const double xMm = static_cast<double>(i) * dxMm;
            const double uMm = alongMinorAxis ? 0.0 : xMm;
            const double vMm = alongMinorAxis ? xMm : 0.0;
            const double distMm = std::sqrt(dMm * dMm + xMm * xMm);
            const double cosInc = std::clamp(dMm / std::max(distMm, 1.0e-6), 0.0, 1.0);
            const double peakMm = model.peakRateMillimetersPerSecond(distMm, cosInc) * dt;
            const double pattern = std::exp(-0.5 * model.normalizedPatternRadiusSquared(uMm, vMm, dMm));
            const double baseMm = peakMm * pattern;

            double factor = 1.0;
            if (enableHistoryCorrection && baseMm > 0.0)
            {
                tau *= std::exp(-std::max(0.0, currentTime - lastTime) / coolingTime);
                if (baseMm >= history.activityThresholdRatio * peakMm)
                    tau += dt;
                factor = historyCorrectionFactor(tau, history);
                lastTime = currentTime;
            }
            accumulatedMm += baseMm * factor;
            currentTime += dt;
        }

        return accumulatedMm * kMillimetersToMeters;
    }

    PassSpeedOptimizationResult SprayTrajectoryOptimizer::optimizePassSpeeds(
        const PassSpeedOptimizationTask& task)
    {
        if (task.options.enableMultiPassSurfaceFluxOptimization)
            return detail::optimizeSurfaceFlux(task);

        const auto startClock = std::chrono::steady_clock::now();
        PassSpeedOptimizationResult result;
        result.trajectory = task.initialTrajectory;

        if (task.initialTrajectory.empty())
        {
            result.warnings.push_back("Initial spray trajectory is empty.");
            return result;
        }

        const auto& opt = task.options;
        const double vMin = std::max(1.0e-4, opt.minSpeedMetersPerSecond);
        const double vMax = std::max(vMin + 1.0e-6, opt.maxSpeedMetersPerSecond);
        const double uMin = 1.0 / vMax;
        const double uMax = 1.0 / vMin;
        const double vRef = std::clamp(
            opt.referenceSpeedMetersPerSecond > 0.0
                ? opt.referenceSpeedMetersPerSecond
                : std::max(0.1, task.process.defaultSpeed),
            vMin,
            vMax);
        const double uRef = 1.0 / vRef;

        const Eigen::Vector3d localSprayDir = safeNormalized(
            opt.sprayDirectionLocal, -Eigen::Vector3d::UnitZ());
        const Eigen::Vector3d localTcpOffsetDir = safeNormalized(
            opt.tcpOffsetDirectionLocal, Eigen::Vector3d::UnitZ());
        const Eigen::Vector3d localOffset = opt.sprayPointOffsetMeters * localTcpOffsetDir;
        const Eigen::Vector3d localFeedDir = safeNormalized(
            opt.powderFeedDirectionLocal, Eigen::Vector3d::UnitX());

        const auto depositionModel = makeDepositionModel(task.process, task.deposition);

        result.targetThicknessMeters =
            opt.targetMode == PassTargetThicknessMode::ExplicitThickness
            ? std::max(1.0e-9, opt.explicitTargetThicknessMeters)
            : computeReferenceNominalPassThickness(
                task.process,
                task.deposition,
                task.history,
                vRef,
                opt.enableHistoryCorrection,
                false);

        const WorkpieceRayBvh bvh(task.workpiece);
        if (!bvh.hasMesh() && task.workpiece.samples.empty())
        {
            result.warnings.push_back(
                "Workpiece has no surface mesh or samples; falling back to trajectory target distances if present.");
        }

        const std::vector<PassIntervalRange> detectedPasses = detectActivePasses(
            result.trajectory,
            opt.turnaroundBreakAngleDegrees,
            opt.jumpBreakDistanceMeters);
        result.diagnostics.detectedPassCount = detectedPasses.size();

        if (detectedPasses.empty())
        {
            result.warnings.push_back("No active spray passes found in trajectory.");
            return result;
        }

        const double arcStep = std::max(2.0e-4, opt.arcSampleStepMeters);
        const double cutoffSq = std::max(1.5, opt.gaussianCutoffSigmas)
            * std::max(1.5, opt.gaussianCutoffSigmas);
        const double shadowBias = std::max(1.0e-6, opt.shadowBiasMeters);

        std::vector<PassTargetThicknessSample> allEvaluatedSamples;
        double globalMinSpeed = std::numeric_limits<double>::max();
        double globalMaxSpeed = 0.0;

        // Optimize each selected pass independently as a 1D banded problem.
        for (const PassIntervalRange& range : detectedPasses)
        {
            if (opt.selectedPassIndex >= 0 && range.passIndex != opt.selectedPassIndex)
                continue;

            auto& segment = result.trajectory.segments[range.segmentIndex];
            const std::size_t nSeg = range.endPointIndex - range.startPointIndex;
            if (nSeg == 0)
                continue;

            SinglePassSpeedResult passResult;
            passResult.passIndex = range.passIndex;
            passResult.segmentIndex = range.segmentIndex;
            passResult.startPointIndex = range.startPointIndex;
            passResult.endPointIndex = range.endPointIndex;
            passResult.targetThicknessMeters = result.targetThicknessMeters;
            passResult.beforeSegmentSpeedsMetersPerSecond.resize(nSeg, vRef);
            passResult.segmentSpeedsMetersPerSecond.resize(nSeg, vRef);

            std::vector<double> segLengths(nSeg, 0.0);
            Eigen::VectorXd uBefore(static_cast<Eigen::Index>(nSeg));
            std::vector<DenseSubSample> subSamples;

            double cumulativeArc = 0.0;
            for (std::size_t j = 0; j < nSeg; ++j)
            {
                const auto& pA = segment.points[range.startPointIndex + j];
                const auto& pB = segment.points[range.startPointIndex + j + 1];
                const double len = (pB.tcpPose.translation() - pA.tcpPose.translation()).norm();
                segLengths[j] = std::max(1.0e-7, len);

                double initialV = pB.velocity > 1.0e-6 ? pB.velocity : pA.velocity;
                if (initialV <= 1.0e-6 && pB.time > pA.time + 1.0e-9)
                    initialV = segLengths[j] / (pB.time - pA.time);
                if (initialV <= 1.0e-6)
                    initialV = vRef;
                passResult.beforeSegmentSpeedsMetersPerSecond[j] = initialV;
                uBefore[static_cast<Eigen::Index>(j)] = 1.0 / initialV;

                const std::size_t subCount = std::max<std::size_t>(
                    1, static_cast<std::size_t>(std::ceil(segLengths[j] / arcStep)));
                const double stepLen = segLengths[j] / static_cast<double>(subCount);

                for (std::size_t s = 0; s < subCount; ++s)
                {
                    const double alpha = (static_cast<double>(s) + 0.5) / static_cast<double>(subCount);
                    const Eigen::Isometry3d sprayPose = interpolatePose(pA.tcpPose, pB.tcpPose, alpha);

                    // Convert from original spray point to actual TCP pose:
                    // p_TCP = p_spray + R_spray * (d_offset * e_offset), then apply tool.T_link_tool.
                    Eigen::Isometry3d shiftedSprayPose = sprayPose;
                    shiftedSprayPose.translation() =
                        sprayPose.translation() + sprayPose.linear() * localOffset;
                    const Eigen::Isometry3d toolPose = shiftedSprayPose * task.tool.T_link_tool;

                    const Eigen::Vector3d worldJet = safeNormalized(
                        toolPose.linear() * localSprayDir, -Eigen::Vector3d::UnitZ());
                    const Eigen::Vector3d preferredMajor = toolPose.linear() * localFeedDir;
                    const Eigen::Vector3d major = orthogonalUnitAxis(
                        preferredMajor, worldJet, toolPose.linear().col(1));
                    const Eigen::Vector3d minor = safeNormalized(
                        worldJet.cross(major),
                        orthogonalUnitAxis(toolPose.linear().col(1), worldJet, Eigen::Vector3d::UnitY()));

                    DenseSubSample sub;
                    sub.localSegIndex = j;
                    sub.sprayArcMid = cumulativeArc + (static_cast<double>(s) + 0.5) * stepLen;
                    sub.sprayStepLength = stepLen;
                    sub.sprayPosition = sprayPose.translation();
                    sub.tcpPosition = toolPose.translation();
                    sub.sprayDirection = worldJet;
                    sub.majorAxis = major;
                    sub.minorAxis = minor;
                    sub.hintTargetDistance =
                        pA.targetDistance * (1.0 - alpha) + pB.targetDistance * alpha;
                    sub.hintTargetNormal = safeNormalized(
                        pA.targetNormal * (1.0 - alpha) + pB.targetNormal * alpha,
                        -worldJet);
                    subSamples.push_back(sub);
                }

                cumulativeArc += segLengths[j];
            }
            passResult.passLengthMeters = cumulativeArc;
            result.diagnostics.totalMotionSegments += nSeg;

            const std::size_t mCount = subSamples.size();
            passResult.samples.resize(mCount);

            double avgStandoff = task.deposition.referenceDistanceMeters;
            double sumStandoff = 0.0;
            std::size_t validHitCount = 0;

            for (std::size_t i = 0; i < mCount; ++i)
            {
                const DenseSubSample& sub = subSamples[i];
                PassTargetThicknessSample& target = passResult.samples[i];
                target.arcLengthMeters = sub.sprayArcMid;
                target.sprayPointPosition = sub.sprayPosition;
                target.tcpPosition = sub.tcpPosition;

                Eigen::Vector3d hitPos = Eigen::Vector3d::Zero();
                Eigen::Vector3d hitNorm = -sub.sprayDirection;
                double hitDist = 0.0;

                if (bvh.hasMesh())
                {
                    if (bvh.raycastClosest(
                            sub.tcpPosition, sub.sprayDirection, 1.0e-4, 2.0,
                            hitPos, hitNorm, hitDist))
                    {
                        target.valid = true;
                    }
                    else
                    {
                        ++result.diagnostics.missedTargetCount;
                    }
                }
                else if (!task.workpiece.samples.empty())
                {
                    double bestMetric = std::numeric_limits<double>::max();
                    const double coneLimit = 2.0 * depositionModel.maxSigmaRadians();
                    for (const auto& ws : task.workpiece.samples)
                    {
                        if (!ws.valid)
                            continue;
                        const Eigen::Vector3d rel = ws.position - sub.tcpPosition;
                        const double axial = rel.dot(sub.sprayDirection);
                        if (axial <= 1.0e-4 || axial > 2.0)
                            continue;
                        const double latSq = (rel - axial * sub.sprayDirection).squaredNorm();
                        if (latSq > (coneLimit * axial) * (coneLimit * axial) + 4.0e-6)
                            continue;
                        const double metric = latSq + 0.01 * axial * axial;
                        if (metric < bestMetric)
                        {
                            bestMetric = metric;
                            hitPos = ws.position;
                            hitNorm = safeNormalized(ws.normal, -sub.sprayDirection);
                            hitDist = rel.norm();
                            target.valid = true;
                        }
                    }
                    if (!target.valid)
                        ++result.diagnostics.missedTargetCount;
                }
                else if (sub.hintTargetDistance > 1.0e-4)
                {
                    hitDist = sub.hintTargetDistance;
                    hitPos = sub.tcpPosition + sub.sprayDirection * hitDist;
                    hitNorm = sub.hintTargetNormal;
                    target.valid = true;
                }
                else
                {
                    ++result.diagnostics.missedTargetCount;
                }

                if (target.valid)
                {
                    if (opt.autoFlipBackFacingNormals && hitNorm.dot(-sub.sprayDirection) < 0.0)
                        hitNorm = -hitNorm;

                    target.targetPosition = hitPos;
                    target.targetNormal = hitNorm;
                    target.standoffDistanceMeters = hitDist;
                    const double cosInc = std::clamp(
                        std::abs(hitNorm.dot(-sub.sprayDirection)), 0.0, 1.0);
                    target.incidenceAngleDegrees = 90.0 - std::acos(cosInc) * 180.0 / kPi;
                    sumStandoff += hitDist;
                    ++validHitCount;
                    ++result.diagnostics.validTargetCount;
                }
            }

            if (validHitCount == 0)
            {
                result.warnings.push_back(
                    "Pass " + std::to_string(range.passIndex) + " missed the workpiece on all samples; preserved original speeds.");
                passResult.segmentSpeedsMetersPerSecond = passResult.beforeSegmentSpeedsMetersPerSecond;
                result.speedMatrixMetersPerSecond.push_back(passResult.segmentSpeedsMetersPerSecond);
                result.passes.push_back(std::move(passResult));
                continue;
            }

            avgStandoff = sumStandoff / static_cast<double>(validHitCount);
            const double edgeMargin = 2.0 * depositionModel.maxSigmaRadians() * avgStandoff;
            const bool applyEdgeGuard = passResult.passLengthMeters > 6.0 * edgeMargin;

            for (auto& target : passResult.samples)
            {
                if (!target.valid)
                    continue;
                target.interiorWeightActive = !applyEdgeGuard
                    || (target.arcLengthMeters >= edgeMargin
                        && target.arcLengthMeters <= passResult.passLengthMeters - edgeMargin);
            }

            // Precompute sparse pairwise non-zero PaperGaussian kernel entries (i, k).
            struct KernelPair
            {
                std::size_t targetIdx{ 0 };
                std::size_t sourceIdx{ 0 };
                double peakPerSecMm{ 0.0 };
                double baseRateMetersPerSec{ 0.0 };
            };
            std::vector<std::vector<KernelPair>> pairsByTarget(mCount);

            for (std::size_t i = 0; i < mCount; ++i)
            {
                auto& target = passResult.samples[i];
                if (!target.valid)
                    continue;

                bool anyVisible = false;
                bool anyFront = false;
                for (std::size_t k = 0; k < mCount; ++k)
                {
                    const DenseSubSample& src = subSamples[k];
                    const Eigen::Vector3d sprayToVertex = target.targetPosition - src.tcpPosition;
                    const double axialMeters = sprayToVertex.dot(src.sprayDirection);
                    if (axialMeters <= 1.0e-6)
                        continue;

                    const double axialMm = axialMeters * kMetersToMillimeters;
                    const double uMm = sprayToVertex.dot(src.majorAxis) * kMetersToMillimeters;
                    const double vMm = sprayToVertex.dot(src.minorAxis) * kMetersToMillimeters;
                    const double normArgSq = depositionModel.normalizedPatternRadiusSquared(uMm, vMm, axialMm);
                    if (normArgSq > cutoffSq)
                        continue;

                    const double distMeters = sprayToVertex.norm();
                    const Eigen::Vector3d vertexToSprayDir = -sprayToVertex / std::max(distMeters, 1.0e-9);
                    double cosInc = target.targetNormal.dot(vertexToSprayDir);
                    if (opt.autoFlipBackFacingNormals)
                        cosInc = std::abs(cosInc);
                    if (cosInc <= 0.0)
                        continue;
                    anyFront = true;

                    if (opt.enableBvhOcclusion && bvh.hasMesh()
                        && bvh.isOccluded(target.targetPosition, vertexToSprayDir, distMeters, shadowBias))
                    {
                        continue;
                    }
                    anyVisible = true;

                    const double distMm = distMeters * kMetersToMillimeters;
                    const double peakPerSecMm = depositionModel.peakRateMillimetersPerSecond(distMm, cosInc);
                    const double pattern = std::exp(-0.5 * normArgSq);
                    const double baseRateMmPerSec = peakPerSecMm * pattern;
                    if (baseRateMmPerSec <= 0.0)
                        continue;

                    KernelPair kp;
                    kp.targetIdx = i;
                    kp.sourceIdx = k;
                    kp.peakPerSecMm = peakPerSecMm;
                    kp.baseRateMetersPerSec = baseRateMmPerSec * kMillimetersToMeters;
                    pairsByTarget[i].push_back(kp);
                }

                if (anyFront && !anyVisible)
                {
                    target.occluded = true;
                    ++result.diagnostics.occludedTargetCount;
                }
            }

            auto evaluateThicknessAndBuildSensitivity = [&](
                const Eigen::VectorXd& uVec,
                bool computeMatrix,
                Eigen::MatrixXd* BOut,
                std::vector<double>* thicknessOut)
            {
                std::vector<double> subStartTimes(mCount, 0.0);
                std::vector<double> subDt(mCount, 0.0);
                double runningTime = 0.0;
                for (std::size_t k = 0; k < mCount; ++k)
                {
                    subStartTimes[k] = runningTime;
                    const double dt = subSamples[k].sprayStepLength
                        * std::max(1.0e-6, uVec[static_cast<Eigen::Index>(subSamples[k].localSegIndex)]);
                    subDt[k] = dt;
                    runningTime += dt;
                }

                if (computeMatrix && BOut != nullptr)
                    BOut->setZero(static_cast<Eigen::Index>(mCount), static_cast<Eigen::Index>(nSeg));
                if (thicknessOut != nullptr)
                    thicknessOut->assign(mCount, 0.0);

                const double coolingTime = std::max(task.history.coolingTimeSeconds, 1.0e-6);

                for (std::size_t i = 0; i < mCount; ++i)
                {
                    const auto& kps = pairsByTarget[i];
                    if (kps.empty())
                        continue;

                    double tau = 0.0;
                    double lastTime = 0.0;
                    bool hasHistoryEvent = false;
                    double accMeters = 0.0;

                    for (const KernelPair& kp : kps)
                    {
                        const double dt = subDt[kp.sourceIdx];
                        const double tNow = subStartTimes[kp.sourceIdx];
                        const double peakMm = kp.peakPerSecMm * dt;
                        const double baseMeters = kp.baseRateMetersPerSec * dt;
                        const double baseMm = baseMeters * kMetersToMillimeters;

                        double factor = 1.0;
                        if (opt.enableHistoryCorrection)
                        {
                            if (hasHistoryEvent)
                                tau *= std::exp(-std::max(0.0, tNow - lastTime) / coolingTime);
                            if (baseMm >= task.history.activityThresholdRatio * peakMm)
                                tau += dt;
                            factor = historyCorrectionFactor(tau, task.history);
                            lastTime = tNow;
                            hasHistoryEvent = true;
                        }

                        accMeters += baseMeters * factor;
                        if (computeMatrix && BOut != nullptr)
                        {
                            const std::size_t segJ = subSamples[kp.sourceIdx].localSegIndex;
                            (*BOut)(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(segJ)) +=
                                kp.baseRateMetersPerSec * subSamples[kp.sourceIdx].sprayStepLength * factor;
                        }
                    }

                    if (thicknessOut != nullptr)
                        (*thicknessOut)[i] = accMeters;
                }
            };

            // Evaluate initial ("before") profile using the full forward model.
            std::vector<double> beforeThickness;
            evaluateThicknessAndBuildSensitivity(uBefore, false, nullptr, &beforeThickness);
            for (std::size_t i = 0; i < mCount; ++i)
                passResult.samples[i].beforeThicknessMeters = beforeThickness[i];

            // Prebuild smoothness penalty matrices D1^T D1 and D2^T D2.
            const Eigen::Index nIdx = static_cast<Eigen::Index>(nSeg);
            Eigen::MatrixXd D1tD1 = Eigen::MatrixXd::Zero(nIdx, nIdx);
            for (Eigen::Index j = 0; j + 1 < nIdx; ++j)
            {
                D1tD1(j, j) += 1.0;
                D1tD1(j + 1, j + 1) += 1.0;
                D1tD1(j, j + 1) -= 1.0;
                D1tD1(j + 1, j) -= 1.0;
            }

            Eigen::MatrixXd D2tD2 = Eigen::MatrixXd::Zero(nIdx, nIdx);
            for (Eigen::Index j = 1; j + 1 < nIdx; ++j)
            {
                const std::array<Eigen::Index, 3> idx{ j - 1, j, j + 1 };
                const std::array<double, 3> coeff{ 1.0, -2.0, 1.0 };
                for (int a = 0; a < 3; ++a)
                {
                    for (int b = 0; b < 3; ++b)
                        D2tD2(idx[a], idx[b]) += coeff[a] * coeff[b];
                }
            }

            Eigen::VectorXd wDiag = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(mCount));
            for (std::size_t i = 0; i < mCount; ++i)
            {
                const auto& s = passResult.samples[i];
                if (s.valid && !s.occluded && s.interiorWeightActive && !pairsByTarget[i].empty())
                    wDiag[static_cast<Eigen::Index>(i)] = 1.0;
            }
            if (wDiag.sum() <= 0.0)
            {
                for (std::size_t i = 0; i < mCount; ++i)
                {
                    const auto& s = passResult.samples[i];
                    if (s.valid && !s.occluded && !pairsByTarget[i].empty())
                        wDiag[static_cast<Eigen::Index>(i)] = 1.0;
                }
            }

            const int outerIters = opt.enableHistoryCorrection
                ? std::clamp(opt.maxHistoryIterations, 1, 8)
                : 1;
            Eigen::VectorXd uCurrent = Eigen::VectorXd::Constant(nIdx, uRef);
            Eigen::MatrixXd B(static_cast<Eigen::Index>(mCount), nIdx);

            for (int histIter = 0; histIter < outerIters; ++histIter)
            {
                ++passResult.historyIterations;
                if (histIter == 0 && !opt.enableHistoryCorrection)
                {
                    evaluateThicknessAndBuildSensitivity(uCurrent, true, &B, nullptr);
                }
                else if (histIter == 0)
                {
                    // First solve uses reference slowness history baseline, then refines.
                    evaluateThicknessAndBuildSensitivity(uCurrent, true, &B, nullptr);
                }
                else
                {
                    evaluateThicknessAndBuildSensitivity(uCurrent, true, &B, nullptr);
                }

                const Eigen::MatrixXd WB = wDiag.asDiagonal() * B;
                const Eigen::MatrixXd BtWB = B.transpose() * WB;

                double activeDiagSum = 0.0;
                int activeDiagCount = 0;
                for (Eigen::Index j = 0; j < nIdx; ++j)
                {
                    if (BtWB(j, j) > 1.0e-24)
                    {
                        activeDiagSum += BtWB(j, j);
                        ++activeDiagCount;
                    }
                }
                const double scaleH = activeDiagCount > 0
                    ? (activeDiagSum / static_cast<double>(activeDiagCount))
                    : 1.0;

                const double lam1 = std::max(0.0, opt.firstOrderSmoothness) * scaleH;
                const double lam2 = std::max(0.0, opt.secondOrderSmoothness) * scaleH;
                const double lam0 = std::max(1.0e-9, opt.referenceRegularization) * scaleH;

                Eigen::MatrixXd H = BtWB + lam1 * D1tD1 + lam2 * D2tD2;
                H.diagonal().array() += lam0;

                const Eigen::VectorXd hTarget =
                    Eigen::VectorXd::Constant(static_cast<Eigen::Index>(mCount), result.targetThicknessMeters);
                Eigen::VectorXd g = B.transpose() * (wDiag.cwiseProduct(hTarget));
                for (Eigen::Index j = 0; j < nIdx; ++j)
                {
                    const double anchorU = BtWB(j, j) > 1.0e-24
                        ? uRef
                        : std::clamp(uBefore[j], uMin, uMax);
                    if (BtWB(j, j) <= 1.0e-24 && nIdx == 1)
                    {
                        H(j, j) += scaleH;
                        g[j] += scaleH * anchorU;
                    }
                    g[j] += lam0 * anchorU;
                }

                const BoxQpResult qp = solveBoxQpSpd(H, g, uCurrent, uMin, uMax);
                passResult.qpIterations += qp.iterations;
                passResult.kktResidual = qp.kktResidual;
                result.diagnostics.maxKktResidual = std::max(
                    result.diagnostics.maxKktResidual, qp.kktResidual);

                double maxSpeedDelta = 0.0;
                for (Eigen::Index j = 0; j < nIdx; ++j)
                {
                    const double vPrev = 1.0 / std::max(1.0e-9, uCurrent[j]);
                    const double vNext = 1.0 / std::max(1.0e-9, qp.u[j]);
                    maxSpeedDelta = std::max(maxSpeedDelta, std::abs(vNext - vPrev));
                }
                uCurrent = qp.u;
                if (maxSpeedDelta < 2.0e-4)
                    break;
            }

            // Convert slowness back to speed and apply forward-backward kinematic acceleration clamping.
            std::vector<double> vOpt(nSeg, vRef);
            for (std::size_t j = 0; j < nSeg; ++j)
            {
                const double rawV = 1.0 / std::max(1.0e-9, uCurrent[static_cast<Eigen::Index>(j)]);
                if (rawV <= vMin + 1.0e-7)
                    ++passResult.minClampedCount;
                if (rawV >= vMax - 1.0e-7)
                    ++passResult.maxClampedCount;
                vOpt[j] = std::clamp(rawV, vMin, vMax);
            }

            if (opt.maxAccelerationMetersPerSecondSquared > 1.0e-6 && nSeg > 1)
            {
                const double aMax = opt.maxAccelerationMetersPerSecondSquared;
                for (std::size_t j = 1; j < nSeg; ++j)
                {
                    const double ds = 0.5 * (segLengths[j - 1] + segLengths[j]);
                    const double limit = std::sqrt(vOpt[j - 1] * vOpt[j - 1] + 2.0 * aMax * ds);
                    if (vOpt[j] > limit + 1.0e-9)
                    {
                        vOpt[j] = limit;
                        ++passResult.accelClampedCount;
                    }
                }
                for (std::size_t j = nSeg - 1; j > 0; --j)
                {
                    const double ds = 0.5 * (segLengths[j - 1] + segLengths[j]);
                    const double limit = std::sqrt(vOpt[j] * vOpt[j] + 2.0 * aMax * ds);
                    if (vOpt[j - 1] > limit + 1.0e-9)
                    {
                        vOpt[j - 1] = limit;
                        ++passResult.accelClampedCount;
                    }
                }
            }

            Eigen::VectorXd uFinal(nIdx);
            for (std::size_t j = 0; j < nSeg; ++j)
            {
                vOpt[j] = std::clamp(vOpt[j], vMin, vMax);
                uFinal[static_cast<Eigen::Index>(j)] = 1.0 / vOpt[j];
                globalMinSpeed = std::min(globalMinSpeed, vOpt[j]);
                globalMaxSpeed = std::max(globalMaxSpeed, vOpt[j]);
            }
            passResult.segmentSpeedsMetersPerSecond = vOpt;

            // Evaluate exact post-optimization thickness profile.
            std::vector<double> afterThickness;
            evaluateThicknessAndBuildSensitivity(uFinal, false, nullptr, &afterThickness);
            for (std::size_t i = 0; i < mCount; ++i)
                passResult.samples[i].afterThicknessMeters = afterThickness[i];

            passResult.beforeMetrics = calculatePassMetrics(
                passResult.samples, false, result.targetThicknessMeters, true);
            passResult.afterMetrics = calculatePassMetrics(
                passResult.samples, true, result.targetThicknessMeters, true);

            // Write velocities back to the segment target points:
            // interval [startPointIndex + j -> startPointIndex + j + 1] uses points[startPointIndex + j + 1].velocity.
            // Preserve incoming transition/stepover speed on points[startPointIndex] when startPointIndex > 0.
            if (range.startPointIndex == 0)
                segment.points[0].velocity = vOpt.front();
            for (std::size_t j = 0; j < nSeg; ++j)
                segment.points[range.startPointIndex + j + 1].velocity = vOpt[j];

            allEvaluatedSamples.insert(
                allEvaluatedSamples.end(),
                passResult.samples.begin(),
                passResult.samples.end());
            result.speedMatrixMetersPerSecond.push_back(passResult.segmentSpeedsMetersPerSecond);
            result.passes.push_back(std::move(passResult));
            ++result.diagnostics.optimizedPassCount;
        }

        // Rebuild monotonic point timestamps across every segment while preserving air-move durations.
        double segmentBaseOffset = 0.0;
        for (std::size_t segIdx = 0; segIdx < result.trajectory.segments.size(); ++segIdx)
        {
            const auto& origSeg = task.initialTrajectory.segments[segIdx];
            auto& optSeg = result.trajectory.segments[segIdx];
            if (optSeg.points.empty())
                continue;

            optSeg.points[0].time = origSeg.points[0].time + segmentBaseOffset;
            for (std::size_t ptIdx = 0; ptIdx + 1 < optSeg.points.size(); ++ptIdx)
            {
                const double origDt = std::max(
                    1.0e-4, origSeg.points[ptIdx + 1].time - origSeg.points[ptIdx].time);
                const double dist = (optSeg.points[ptIdx + 1].tcpPose.translation()
                    - optSeg.points[ptIdx].tcpPose.translation()).norm();
                const double vAssigned = optSeg.points[ptIdx + 1].velocity;
                const bool wasUpdated = std::abs(vAssigned - origSeg.points[ptIdx + 1].velocity) > 1.0e-9
                    || (optSeg.points[ptIdx].sprayEnabled && optSeg.sprayEnabled
                        && optSeg.points[ptIdx].pointType == spraytrajectory::SprayPathPointType::Regular
                        && vAssigned > 1.0e-6 && dist > 1.0e-7);

                const double newDt = (wasUpdated && vAssigned > 1.0e-6 && dist > 1.0e-7)
                    ? std::max(1.0e-5, dist / vAssigned)
                    : origDt;
                optSeg.points[ptIdx + 1].time = optSeg.points[ptIdx].time + newDt;
            }

            if (optSeg.points.size() >= 2)
            {
                segmentBaseOffset = optSeg.points.back().time - origSeg.points.back().time;
            }
        }

        // Keep baseCartesianTrajectory timestamps synchronized when sizes match flattened points.
        const auto flattened = result.trajectory.flattenedPoints();
        if (result.trajectory.baseCartesianTrajectory.points.size() == flattened.size())
        {
            for (std::size_t i = 0; i < flattened.size(); ++i)
                result.trajectory.baseCartesianTrajectory.points[i].time = flattened[i].time;
        }

        if (globalMinSpeed <= globalMaxSpeed)
        {
            result.diagnostics.minAssignedSpeedMetersPerSecond = globalMinSpeed;
            result.diagnostics.maxAssignedSpeedMetersPerSecond = globalMaxSpeed;
        }
        result.overallBeforeMetrics = calculatePassMetrics(
            allEvaluatedSamples, false, result.targetThicknessMeters, true);
        result.overallAfterMetrics = calculatePassMetrics(
            allEvaluatedSamples, true, result.targetThicknessMeters, true);
        result.success = result.diagnostics.optimizedPassCount > 0;
        result.improved = result.success
            && (result.overallAfterMetrics.rmseMeters < result.overallBeforeMetrics.rmseMeters
                || result.overallAfterMetrics.coefficientOfVariation
                    < result.overallBeforeMetrics.coefficientOfVariation);

        if (result.diagnostics.occludedTargetCount > 0)
        {
            result.warnings.push_back(
                std::to_string(result.diagnostics.occludedTargetCount)
                + " target sample(s) were occluded by workpiece geometry.");
        }

        const auto endClock = std::chrono::steady_clock::now();
        result.diagnostics.elapsedMilliseconds =
            std::chrono::duration<double, std::milli>(endClock - startClock).count();
        return result;
    }

    bool SprayTrajectoryOptimizer::exportTrajectoryPointText(
        const spraytrajectory::SprayTrajectory& trajectory,
        const std::string& filePath,
        std::string* errorMessage)
    {
        std::ofstream out(filePath, std::ios::out | std::ios::trunc);
        if (!out.is_open())
        {
            if (errorMessage != nullptr)
                *errorMessage = "Cannot open trajectory output file: " + filePath;
            return false;
        }
        out.imbue(std::locale::classic());
        out << std::fixed << std::setprecision(6);
        out << "# time_s x_mm y_mm z_mm qw qx qy qz spray_enabled speed_mm_s\n";

        const auto points = trajectory.flattenedPoints();
        for (const auto& pt : points)
        {
            const Eigen::Vector3d posMm = pt.tcpPose.translation() * kMetersToMillimeters;
            const Eigen::Quaterniond q(pt.tcpPose.linear());
            out << pt.time << ' '
                << posMm.x() << ' ' << posMm.y() << ' ' << posMm.z() << ' '
                << q.w() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' '
                << (pt.sprayEnabled ? 1 : 0) << ' '
                << (pt.velocity * kMetersToMillimeters) << '\n';
        }
        return out.good();
    }

    bool SprayTrajectoryOptimizer::exportSpeedMatrixCsv(
        const PassSpeedOptimizationResult& result,
        const std::string& filePath,
        std::string* errorMessage)
    {
        std::ofstream out(filePath, std::ios::out | std::ios::trunc);
        if (!out.is_open())
        {
            if (errorMessage != nullptr)
                *errorMessage = "Cannot open CSV output file: " + filePath;
            return false;
        }
        out.imbue(std::locale::classic());
        out << std::fixed << std::setprecision(4);
        out << "pass_index,motion_segment_index,start_point_index,end_point_index,"
               "before_speed_mm_s,optimized_speed_mm_s,target_thickness_um\n";
        for (const auto& pass : result.passes)
        {
            for (std::size_t j = 0; j < pass.segmentSpeedsMetersPerSecond.size(); ++j)
            {
                const double vBeforeMm = j < pass.beforeSegmentSpeedsMetersPerSecond.size()
                    ? pass.beforeSegmentSpeedsMetersPerSecond[j] * kMetersToMillimeters
                    : 0.0;
                const double vAfterMm = pass.segmentSpeedsMetersPerSecond[j] * kMetersToMillimeters;
                out << pass.passIndex << ','
                    << j << ','
                    << (pass.startPointIndex + j) << ','
                    << (pass.startPointIndex + j + 1) << ','
                    << vBeforeMm << ','
                    << vAfterMm << ','
                    << (pass.targetThicknessMeters * 1.0e6) << '\n';
            }
        }
        return out.good();
    }

    bool SprayTrajectoryOptimizer::updateFanucLsSpeeds(
        const std::string& sourceLsText,
        const spraytrajectory::SprayTrajectory& optimizedTrajectory,
        std::string& updatedLsText,
        std::string* errorMessage)
    {
        const auto points = optimizedTrajectory.flattenedPoints();
        if (points.empty())
        {
            if (errorMessage != nullptr)
                *errorMessage = "Optimized trajectory has no points.";
            return false;
        }

        const std::size_t mnStart = sourceLsText.find("\n/MN");
        const std::size_t posStart = mnStart == std::string::npos
            ? std::string::npos
            : sourceLsText.find("\n/POS", mnStart + 1);
        if (mnStart == std::string::npos || posStart == std::string::npos)
        {
            if (errorMessage != nullptr)
                *errorMessage = "Source text is not a valid FANUC LS program (/MN and /POS required).";
            return false;
        }

        static const std::regex pointMotion(
            R"(^(\s*[0-9]+\s*:\s*)([JLS])(\s+P\[\s*[0-9]+\s*\]\s+))",
            std::regex::icase);
        static const std::regex linearSpeed(
            R"(^[-+]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[Ee][-+]?[0-9]+)?(\s*mm/sec)\b)",
            std::regex::icase);

        const std::string prefix = sourceLsText.substr(0, mnStart + 4);
        const std::string mnBody = sourceLsText.substr(mnStart + 4, posStart - (mnStart + 4));
        const std::string suffix = sourceLsText.substr(posStart);

        std::ostringstream rebuiltMn;
        rebuiltMn.imbue(std::locale::classic());
        std::istringstream lines(mnBody);
        std::string line;
        std::size_t motionIdx = 0;
        while (std::getline(lines, line))
        {
            std::smatch move;
            if (std::regex_search(line, move, pointMotion))
            {
                if (motionIdx >= points.size()) {
                    if (errorMessage) *errorMessage = "More FANUC moves than optimized points.";
                    return false;
                }
                if (move[2] == "J" || move[2] == "j") {
                    rebuiltMn << line;
                } else {
                    const std::string tail = move.suffix().str();
                    std::smatch speed;
                    if (!std::regex_search(tail, speed, linearSpeed)) {
                        if (errorMessage) *errorMessage = "Expected a numeric FANUC linear speed in mm/sec.";
                        return false;
                    }
                    if (motionIdx == 0) {
                        rebuiltMn << move[1] << 'J' << move[3] << "10%";
                    } else {
                        const auto mmPerSec = std::max(1LL, std::llround(
                            points[motionIdx].velocity * kMetersToMillimeters));
                        rebuiltMn << move[0] << mmPerSec << speed[1];
                    }
                    rebuiltMn << speed.suffix().str();
                }
                ++motionIdx;
            }
            else
            {
                rebuiltMn << line;
            }
            if (!lines.eof())
                rebuiltMn << '\n';
        }

        if (motionIdx != points.size())
        {
            if (errorMessage != nullptr)
                *errorMessage = "FANUC /MN motion count or linear speeds do not match the optimized program.";
            return false;
        }

        updatedLsText = prefix + rebuiltMn.str() + suffix;
        return true;
    }
}
