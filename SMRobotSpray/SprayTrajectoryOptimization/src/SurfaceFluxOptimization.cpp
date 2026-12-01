#include "SurfaceFluxOptimization.h"
#include "FilteredPassTiming.h"
#include "PassGeometry.h"
#include <SprayThicknessPrediction/PaperGaussianDeposition.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>
#include <chrono>
#include <stdexcept>

namespace sprayoptimization
{
    PassSpeedOptimizationResult SprayTrajectoryOptimizer::optimizeContinuousPassSpeeds(const PassSpeedOptimizationTask& task)
    {
        return detail::optimizeSurfaceFlux(task, true);
    }

    std::size_t SprayTrajectoryOptimizer::countContinuousSprayPasses(
        const spraytrajectory::SprayTrajectory& trajectory, double turnaroundBreakAngleDegrees,
        double jumpBreakDistanceMeters)
    {
        return detail::detectActivePasses(trajectory, turnaroundBreakAngleDegrees, jumpBreakDistanceMeters, true).size();
    }

    double SprayTrajectoryOptimizer::computeOptimalTrackSpacingMeters(double distance,
        const spraythickness::PaperGaussianParameters& dep, double ripple, bool alongMinorAxis)
    {
        if (!(distance > 0 && dep.sigmaPhiRadians > 0 && dep.sigmaPsiRadians > 0 && ripple >= 0))
            return 0;
        const spraythickness::PaperGaussianDeposition model(dep);
        const double c = std::cos(dep.rotationRadians), s = std::sin(dep.rotationRadians);
        const double sigma = distance * std::tan(1.0 / std::hypot(
            (alongMinorAxis ? c : s) / dep.sigmaPhiRadians,
            (alongMinorAxis ? s : c) / dep.sigmaPsiRadians));
        if (!std::isfinite(sigma) || sigma <= 0) return 0;
        const auto rippleAt = [&](double spacing) {
            const int radius = static_cast<int>(std::ceil(12 * sigma / spacing)) + 1;
            double lo = std::numeric_limits<double>::max(), hi = 0, sum = 0;
            for (int i = 0; i < 64; ++i) {
                double rate = 0;
                for (int track = -radius; track <= radius; ++track) {
                    const double x = spacing * (double(i) / 64 - 0.5 - track);
                    const double d = std::hypot(distance, x);
                    const double rr = model.normalizedPatternRadiusSquared(
                        alongMinorAxis ? x : 0, alongMinorAxis ? 0 : x, distance);
                    rate += model.peakRateMillimetersPerSecond(d * 1000, distance / d) * std::exp(-0.5 * rr);
                }
                sum += rate;
                lo = std::min(lo, rate);
                hi = std::max(hi, rate);
            }
            return (hi - lo) * 64 / sum;
        };
        double lo = 0.5 * sigma, hi = 3 * sigma;
        if (rippleAt(lo) > ripple) return 0;
        if (rippleAt(hi) <= ripple) return hi;
        for (int i = 0; i < 30; ++i) {
            const double mid = (lo + hi) / 2;
            if (rippleAt(mid) <= ripple) lo = mid;
            else hi = mid;
        }
        return lo;
    }
}

namespace sprayoptimization::detail
{
    namespace
    {
        using Point = spraytrajectory::SprayPathPoint;
        using Gaussian = spraythickness::PaperGaussianDeposition;
        struct Projection
        {
            int sample = -1;
            double fraction = 0;
            double distance = 0;
        };

        struct Pass
        {
            SinglePassSpeedResult output;
            TimingFit fit;
            int begin, end; // global edge indices [begin,end)
            int contextBegin;
            std::vector<int> edges;
            std::vector<double> flux, sampleLength, residual;
            std::vector<std::array<Projection,2>> neighbors;
            bool selected;
        };

        bool isAir(const Point& point)
        {
            return !point.sprayEnabled || point.pointType == spraytrajectory::SprayPathPointType::AirMove;
        }

        std::vector<MotionBlock> motionBlocks(const std::vector<Point>& points,
            const PassSpeedOptimizationOptions& opt, bool continuous)
        {
            std::vector<MotionBlock> result;
            for (size_t j = 1; j < points.size(); ++j) {
                const auto& a = points[j-1];
                const auto& b = points[j];
                MotionBlock block{};
                block.delta = b.tcpPose.translation() - a.tcpPose.translation();
                block.length = block.delta.norm();
                block.air = !continuous && isAir(a);
                block.originalSpeed = b.velocity;
                if (!(block.originalSpeed > 0)) {
                    const double dt = b.time - a.time;
                    block.originalSpeed = dt > 0 && block.length > 0 ? block.length / dt : opt.referenceSpeedMetersPerSecond;
                }
                block.beforeTicks = commandTicks(block.length, block.originalSpeed, opt.speedOverrideRatio);
                block.minTicks = commandTicks(block.length, opt.maxSpeedMetersPerSecond, 1);
                const double maxTicks = std::floor(block.length / (itp * opt.minSpeedMetersPerSecond));
                if (maxTicks >= std::numeric_limits<int>::max()) throw std::length_error("ITP bound overflow.");
                block.maxTicks = std::max(block.minTicks, static_cast<int>(maxTicks));
                if (j+1 < points.size()) {
                    block.gapAfter = static_cast<int>(spraytrajectory::fanucCntGapTicks(
                        b, points[j+1].isJointMove, 2*boxWidth, opt.defaultCntValue));
                }
                result.push_back(block);
            }
            return result;
        }

        double localFlux(const PassSpeedOptimizationTask& task, double distance, double angle)
        {
            const auto& d = task.deposition;
            const double volume = 2 * kPi * d.sigmaPhiRadians * d.sigmaPsiRadians *
                d.referenceDistanceMeters * d.referenceDistanceMeters * std::sin(d.referenceAngleDegrees * kPi / 180)
                * d.amplitudeMillimeters * 0.001 * task.process.flowRate * task.process.materialScale *
                task.process.atomizationFactor / d.referenceExposureSeconds;
            // Approximate the active half-footprint exposure up to the centerline crossing.
            const double threshold = std::clamp(task.history.activityThresholdRatio, 1e-12, 1.0);
            const double exposure = distance * d.sigmaPhiRadians * std::sqrt(-2 * std::log(threshold))
                / task.options.referenceSpeedMetersPerSecond;
            const double history = task.options.enableHistoryCorrection ? historyCorrectionFactor(exposure, task.history) : 1;
            return volume * Gaussian::distanceEfficiency(distance * 1000) * Gaussian::angleEfficiency(angle) * history;
        }

        void samplePass(Pass& pass, const std::vector<Point>& points, const std::vector<MotionBlock>& blocks,
            const PassSpeedOptimizationTask& task, const WorkpieceRayBvh& bvh, PassSpeedOptimizationDiagnostics& diag)
        {
            const auto& opt = task.options;
            const Eigen::Vector3d offset = opt.sprayPointOffsetMeters *
                safeNormalized(opt.tcpOffsetDirectionLocal, Eigen::Vector3d::UnitZ());
            const Eigen::Vector3d jet = safeNormalized(opt.sprayDirectionLocal, -Eigen::Vector3d::UnitZ());
            double arc = 0;
            for (int j = pass.begin; j < pass.end; ++j) {
                const double length = blocks[j].length;
                const double count = std::ceil(length / opt.arcSampleStepMeters);
                if (count > std::numeric_limits<int>::max()) throw std::length_error("Too many ray samples.");
                const int n = std::max(1, static_cast<int>(count));
                for (int k = 0; k < n; ++k) {
                    const double t = (k + 0.5) / n;
                    const auto pose = interpolatePose(points[j].tcpPose, points[j+1].tcpPose, t);
                    PassTargetThicknessSample sample;
                    sample.arcLengthMeters = arc + t * length;
                    sample.sprayPointPosition = pose.translation(); // controlled TCP
                    sample.tcpPosition = pose * offset; // physical emission origin (legacy field name)
                    const Eigen::Vector3d dir = pose.linear() * jet;
                    sample.valid = bvh.raycastClosest(sample.tcpPosition, dir, 1e-8,
                        std::numeric_limits<double>::max(), sample.targetPosition, sample.targetNormal,
                        sample.standoffDistanceMeters);
                    if (sample.valid) {
                        double cosine = -dir.dot(sample.targetNormal);
                        if (cosine < 0 && opt.autoFlipBackFacingNormals) {
                            sample.targetNormal *= -1;
                            cosine = -cosine;
                        }
                        sample.valid = cosine > 0;
                        sample.incidenceAngleDegrees = std::asin(std::clamp(cosine,0.0,1.0)) * 180 / kPi;
                        sample.occluded = opt.enableBvhOcclusion && bvh.isOccluded(sample.targetPosition,
                            -dir, sample.standoffDistanceMeters, std::max(1e-8, opt.shadowBiasMeters));
                    }
                    if (sample.occluded) ++diag.occludedTargetCount;
                    else if (sample.valid) ++diag.validTargetCount;
                    else ++diag.missedTargetCount;
                    sample.interiorWeightActive = sample.valid && !sample.occluded;
                    pass.flux.push_back(sample.interiorWeightActive ?
                        localFlux(task, sample.standoffDistanceMeters, sample.incidenceAngleDegrees) : 0);
                    pass.output.samples.push_back(sample);
                    pass.edges.push_back(j);
                    pass.sampleLength.push_back(length / n);
                }
                arc += length;
            }
            pass.output.passLengthMeters = arc;
            pass.neighbors.resize(pass.edges.size());
        }

        // Bounding boxes over consecutive pieces prune distant runs, while preserving
        // exact nearest-segment projection (including serpentine reverse traversal).
        struct HitPolyline
        {
            const std::vector<PassTargetThicknessSample>& samples;
            std::vector<Eigen::AlignedBox3d> bounds;
            static constexpr int group = 24;
            explicit HitPolyline(const Pass& pass) : samples(pass.output.samples)
            {
                for (int j = 1; j < int(samples.size()); ++j) {
                    if ((j-1) % group == 0) bounds.emplace_back();
                    if (!samples[j-1].interiorWeightActive || !samples[j].interiorWeightActive) continue;
                    bounds.back().extend(samples[j-1].targetPosition);
                    bounds.back().extend(samples[j].targetPosition);
                }
            }
            Projection nearest(const Eigen::Vector3d& x, const Eigen::Vector3d& tangent) const
            {
                Projection out;
                double best = std::numeric_limits<double>::max();
                for (int g = 0; g < int(bounds.size()); ++g) {
                    if (bounds[g].isEmpty() || bounds[g].squaredExteriorDistance(x) >= best) continue;
                    const int end = std::min(int(samples.size()) - 1, (g+1)*group);
                    for (int j = g*group; j < end; ++j) {
                        if (!samples[j].interiorWeightActive || !samples[j+1].interiorWeightActive) continue;
                        const Eigen::Vector3d chord = samples[j+1].targetPosition - samples[j].targetPosition;
                        const double l2 = chord.squaredNorm();
                        if (l2 < 1e-16 || std::pow(chord.dot(tangent), 2) < 0.25*l2) continue;
                        const Eigen::Vector3d rel = x - samples[j].targetPosition;
                        const double t = std::clamp(rel.dot(chord)/l2, 0.0, 1.0);
                        const Eigen::Vector3d across = rel - t*chord;
                        const double d2 = across.squaredNorm();
                        if (d2 >= best || std::pow(across.dot(tangent),2) > 0.25*d2) continue;
                        out = {j, t, std::sqrt(d2)};
                        best = d2;
                    }
                }
                return out;
            }
        };

        double measureSpacing(std::vector<Pass>& passes)
        {
            std::vector<HitPolyline> lines;
            for (auto& p : passes) lines.emplace_back(p);
            std::vector<double> measured;
            for (int p = 0; p < int(passes.size()); ++p) {
                auto& pass = passes[p];
                auto& samples = pass.output.samples;
                for (int k = 0; k < int(samples.size()); ++k) {
                    if (!samples[k].interiorWeightActive) continue;
                    const auto& a = samples[std::max(0,k-1)];
                    const auto& b = samples[std::min(k+1,int(samples.size())-1)];
                    const Eigen::Vector3d delta = a.interiorWeightActive && b.interiorWeightActive ?
                        b.targetPosition - a.targetPosition : b.sprayPointPosition - a.sprayPointPosition;
                    const auto tangent = safeNormalized(delta, Eigen::Vector3d::Zero());
                    double sum = 0;
                    int n = 0;
                    for (int side = 0; side < 2; ++side) {
                        const int q = p + 2*side-1;
                        if (q < 0 || q >= int(passes.size())) continue;
                        auto& match = pass.neighbors[k][side];
                        match = lines[q].nearest(samples[k].targetPosition, tangent);
                        if (match.sample < 0) continue;
                        sum += match.distance;
                        measured.push_back(match.distance);
                        ++n;
                    }
                    samples[k].stripWidthMeters = n ? sum / n : -1;
                }
            }
            if (measured.empty()) return 0;
            const auto mid = measured.begin() + measured.size()/2;
            std::nth_element(measured.begin(), mid, measured.end());
            return measured.size()%2 ? *mid : 0.5 * (*mid + *std::max_element(measured.begin(),mid));
        }

        void prepareFit(Pass& pass, const std::vector<MotionBlock>& blocks, const std::vector<Point>& points,
            const PassSpeedOptimizationOptions& opt, double nominal, double target)
        {
            int first = pass.begin, end = pass.end;
            const auto lead = [&](int j) {
                return blocks[j].air && !points[j+1].isJointMove && blocks[j].length > 1e-7;
            };
            if (first > 0 && lead(first-1)) --first;
            if (end < int(blocks.size()) && lead(end)) ++end;
            int left = first, right = end;
            for (int ticks = 0; left > 0 && ticks < 70;) {
                const auto& b = blocks[--left];
                ticks += std::min(70,std::min(b.beforeTicks,b.minTicks)) + b.gapAfter;
            }
            for (int ticks = 0; right < int(blocks.size()) && ticks < 70;) {
                const auto& b = blocks[right++];
                ticks += std::min(70,std::min(b.beforeTicks,b.minTicks)) + b.gapAfter;
            }
            auto& fit = pass.fit;
            fit.blocks.assign(blocks.begin()+left,blocks.begin()+right);
            fit.firstVariable = first-left;
            fit.variableCount = end-first;
            pass.contextBegin = left;
            double offset = 0;
            for (int j = left; j < pass.begin; ++j) offset += blocks[j].length;
            for (const auto& b : fit.blocks) fit.ticks.push_back(b.beforeTicks);
            auto& samples = pass.output.samples;
            fit.target.resize(samples.size());
            fit.weights.resize(samples.size());
            for (int i = 0; i < int(samples.size()); ++i) {
                auto& s = samples[i];
                s.stripWidthMeters = std::clamp(s.stripWidthMeters < 0 ? nominal : s.stripWidthMeters,
                    0.35*nominal, 2.2*nominal);
                s.idealSlownessSecondsPerMeter = std::clamp(pass.flux[i] > 0 ?
                    target * s.stripWidthMeters / pass.flux[i] : 1.0/opt.referenceSpeedMetersPerSecond,
                    1.0/opt.maxSpeedMetersPerSecond, 1.0/opt.minSpeedMetersPerSecond);
                fit.target[i] = s.idealSlownessSecondsPerMeter;
                fit.weights[i] = s.interiorWeightActive ? pass.sampleLength[i]/opt.arcSampleStepMeters : 0;
                fit.sampleArcs.push_back(offset + s.arcLengthMeters);
            }
            pass.output.targetThicknessMeters = target;
            pass.selected = pass.selected && fit.weights.sum() > 0;
            pass.residual.assign(samples.size(),0);
        }

        void seedFit(Pass& pass, const PassSpeedOptimizationOptions& opt)
        {
            auto& fit = pass.fit;
            const int first = fit.firstVariable;
            std::vector<double> sum(fit.variableCount), weight(fit.variableCount);
            for (size_t i = 0; i < pass.edges.size(); ++i) {
                const int var = pass.edges[i] - pass.contextBegin - first;
                weight[var] += fit.weights[i];
                sum[var] += fit.weights[i] * fit.target[i];
            }
            for (int j = 0; j < fit.variableCount; ++j) {
                const auto& b = fit.blocks[first+j];
                const double slow = weight[j] > 0 ? sum[j]/weight[j] : 1 / opt.referenceSpeedMetersPerSecond;
                fit.ticks[first+j] = b.air ? b.minTicks : int(std::round(std::clamp(b.length * slow / itp,
                    double(b.minTicks), double(b.maxTicks))));
            }
        }

        void syncContext(Pass& pass, const std::vector<int>& program, bool includeVariables)
        {
            for (int j = 0; j < int(pass.fit.ticks.size()); ++j)
                if (includeVariables || j < pass.fit.firstVariable || j >= pass.fit.firstVariable + pass.fit.variableCount)
                    pass.fit.ticks[j] = program[pass.contextBegin+j];
        }

        void solve(Pass& pass, const PassSpeedOptimizationOptions& opt, std::vector<int>& program,
            double& elapsed)
        {
            syncContext(pass, program, false);
            fitIntegerTicks(pass.fit, opt, pass.output, elapsed);
            const int first = pass.fit.firstVariable;
            std::copy_n(pass.fit.ticks.begin()+first, pass.fit.variableCount, program.begin()+pass.contextBegin+first);
        }

        void compensateNeighbors(std::vector<Pass>& passes, const PassSpeedOptimizationOptions& opt,
            std::vector<int>& program, double target, double& elapsed)
        {
            // Freeze every residual before changing any neighbor's target.
            for (auto& pass : passes) {
                if (!pass.selected) continue;
                syncContext(pass, program, true);
                const auto slow = filteredSlowness(pass.fit);
                for (size_t i = 0; i < pass.edges.size(); ++i) {
                    const int j = pass.edges[i] - pass.contextBegin;
                    if (pass.fit.ticks[j] != pass.fit.blocks[j].minTicks) continue;
                    const double width = pass.output.samples[i].stripWidthMeters;
                    int neighbors = 0;
                    for (auto& n : pass.neighbors[i]) neighbors += n.sample >= 0;
                    if (neighbors)
                        pass.residual[i] = std::max(0.0, pass.flux[i]*slow[i]/width-target)/neighbors;
                }
            }
            for (int p = 0; p < int(passes.size()); ++p) {
                auto& pass = passes[p];
                if (!pass.selected) continue;
                bool affected = false;
                for (size_t k = 0; k < pass.edges.size(); ++k) {
                    if (!(pass.flux[k] > 0)) continue;
                    double excess = 0;
                    for (int side = 0; side < 2; ++side) {
                        const auto& n = pass.neighbors[k][side];
                        if (n.sample < 0) continue;
                        const auto& r = passes[p+2*side-1].residual;
                        excess += (1-n.fraction)*r[n.sample] + n.fraction*r[n.sample+1];
                    }
                    const auto& s = pass.output.samples[k];
                    const double adjusted = std::clamp((target-excess)*s.stripWidthMeters/pass.flux[k],
                        1.0/opt.maxSpeedMetersPerSecond, 1.0/opt.minSpeedMetersPerSecond);
                    affected |= adjusted < pass.fit.target[k];
                    pass.fit.target[k] = adjusted;
                }
                if (affected) solve(pass, opt, program, elapsed);
            }
        }
    }

    PassSpeedOptimizationResult optimizeSurfaceFlux(const PassSpeedOptimizationTask& task, bool continuous)
    {
        const auto start = std::chrono::steady_clock::now();
        PassSpeedOptimizationResult result;
        const auto& opt = task.options;
        result.trajectory = task.initialTrajectory;
        auto& diag = result.diagnostics;
        try {
            if (!(opt.referenceSpeedMetersPerSecond > 0 && opt.minSpeedMetersPerSecond > 0 &&
                  opt.maxSpeedMetersPerSecond >= opt.minSpeedMetersPerSecond && opt.arcSampleStepMeters > 0 &&
                  opt.speedOverrideRatio > 0 && std::isfinite(opt.speedOverrideRatio)))
                throw std::invalid_argument("Invalid speed, ITP override or sampling interval.");
            WorkpieceRayBvh bvh(task.workpiece);
            if (!bvh.hasMesh()) throw std::invalid_argument("Surface-flux optimization requires a workpiece triangle mesh.");
            std::vector<Point> points;
            std::vector<Point*> destinations;
            std::vector<int> offsets;
            for (auto& segment : result.trajectory.segments) {
                if (continuous) segment.sprayEnabled = true;
                offsets.push_back(int(points.size()));
                for (auto& point : segment.points) {
                    if (continuous) point.sprayEnabled = true;
                    points.push_back(point);
                    points.back().sprayEnabled &= segment.sprayEnabled;
                    destinations.push_back(&point);
                }
            }
            auto blocks = motionBlocks(points, opt, continuous);
            if (!continuous) {
                // An explicitly disabled segment can start with the preceding pass's lead-out.
                for (size_t seg = 1; seg < offsets.size(); ++seg) {
                    const int index = offsets[seg];
                    if (index > 0 && index < int(points.size()) && isAir(points[index]))
                        blocks[index-1].air = true;
                }
            }
            const auto ranges = detectActivePasses(result.trajectory,opt.turnaroundBreakAngleDegrees,
                opt.jumpBreakDistanceMeters, continuous);
            diag.detectedPassCount = ranges.size();
            std::vector<Pass> passes;
            for (const auto& r : ranges) {
                Pass p{};
                p.begin = offsets[r.segmentIndex] + int(r.startPointIndex);
                p.end = offsets[r.segmentIndex] + int(r.endPointIndex);
                p.output.passIndex = r.passIndex;
                p.output.startPointIndex = r.startPointIndex;
                p.output.endPointIndex = r.endPointIndex;
                p.output.segmentIndex = r.segmentIndex;
                p.selected = opt.selectedPassIndex < 0 || opt.selectedPassIndex == r.passIndex;
                samplePass(p,points,blocks,task,bvh,diag);
                passes.push_back(std::move(p));
            }
            diag.detectedNominalSpacingMeters = measureSpacing(passes);
            double nominal = opt.nominalTrackSpacingMeters > 0 ? opt.nominalTrackSpacingMeters : diag.detectedNominalSpacingMeters;
            if (!(nominal > 0)) nominal = SprayTrajectoryOptimizer::computeOptimalTrackSpacingMeters(
                task.deposition.referenceDistanceMeters,task.deposition);
            diag.nominalTrackSpacingMeters = nominal;
            const double refFlux = localFlux(task,task.deposition.referenceDistanceMeters,task.deposition.referenceAngleDegrees);
            const double target = opt.targetMode == PassTargetThicknessMode::ExplicitThickness ? opt.explicitTargetThicknessMeters :
                refFlux / (nominal * opt.referenceSpeedMetersPerSecond);
            if (!(refFlux > 0 && nominal > 0 && target > 0 && std::isfinite(target)))
                throw std::invalid_argument("Invalid deposition parameters, track spacing or target thickness.");
            result.targetThicknessMeters = target;
            std::vector<int> program;
            for (const auto& b : blocks) program.push_back(b.beforeTicks);
            for (auto& pass : passes) {
                const bool requested = pass.selected;
                prepareFit(pass,blocks,points,opt,nominal,target);
                if (!pass.selected) {
                    if (requested) result.warnings.push_back("No visible surface hits on pass " +
                        std::to_string(pass.output.passIndex) + ". Original commands retained.");
                    continue;
                }
                const auto before = filteredSlowness(pass.fit);
                for (size_t i = 0; i < pass.edges.size(); ++i) {
                    auto& s = pass.output.samples[i];
                    s.beforeThicknessMeters = pass.flux[i] * before[i] / s.stripWidthMeters;
                }
                seedFit(pass,opt);
                solve(pass,opt,program,diag.kernelSolveMilliseconds);
            }
            compensateNeighbors(passes,opt,program,target,diag.kernelSolveMilliseconds);
            std::vector<PassTargetThicknessSample> all;
            std::vector<bool> assigned(blocks.size());
            for (auto& pass : passes) {
                if (!pass.selected) continue;
                syncContext(pass,program,true);
                const auto after = filteredSlowness(pass.fit);
                for (size_t i = 0; i < pass.edges.size(); ++i) {
                    auto& s = pass.output.samples[i];
                    s.afterThicknessMeters = pass.flux[i]*after[i]/s.stripWidthMeters;
                }
                auto& out = pass.output;
                for (int v = 0; v < pass.fit.variableCount; ++v) {
                    const int j = pass.contextBegin + pass.fit.firstVariable + v;
                    const double cmd = lockedCommand(blocks[j].length,program[j],opt.speedOverrideRatio);
                    if (commandTicks(blocks[j].length,cmd,opt.speedOverrideRatio) != program[j])
                        throw std::runtime_error("Integer mm/sec speed cannot reproduce requested ticks.");
                    destinations[j+1]->velocity = cmd;
                    auto& base = result.trajectory.baseCartesianTrajectory.points;
                    if (base.size() == points.size()) base[j+1].linearSpeed = cmd;
                    out.lockedPointIndices.push_back(j+1);
                    out.lockedSegmentTicks.push_back(program[j]);
                    if (!assigned[j]) {
                        if (!diag.totalMotionSegments++) diag.minAssignedSpeedMetersPerSecond = cmd;
                        diag.minAssignedSpeedMetersPerSecond = std::min(diag.minAssignedSpeedMetersPerSecond,cmd);
                        diag.maxAssignedSpeedMetersPerSecond = std::max(diag.maxAssignedSpeedMetersPerSecond,cmd);
                        assigned[j] = true;
                    }
                    if (program[j] == blocks[j].minTicks) ++out.maxClampedCount;
                    if (program[j] == blocks[j].maxTicks) ++out.minClampedCount;
                    if (j >= pass.begin && j < pass.end) {
                        out.beforeSegmentSpeedsMetersPerSecond.push_back(blocks[j].originalSpeed);
                        out.segmentSpeedsMetersPerSecond.push_back(cmd);
                        diag.beforeSpraySeconds += itp*(blocks[j].beforeTicks + blocks[j].gapAfter);
                        diag.afterSpraySeconds += itp*(program[j] + blocks[j].gapAfter);
                    }
                }
                out.beforeMetrics = calculatePassMetrics(out.samples,false,target,false);
                out.afterMetrics = calculatePassMetrics(out.samples,true,target,false);
                all.insert(all.end(),out.samples.begin(),out.samples.end());
                result.speedMatrixMetersPerSecond.push_back(out.segmentSpeedsMetersPerSecond);
                result.passes.push_back(std::move(out));
            }
            diag.optimizedPassCount = result.passes.size();
            if (all.empty()) throw std::invalid_argument("No selected spray pass has valid surface hits.");
            for (size_t j = 0; j < blocks.size(); ++j) {
                diag.beforeMotionTicks += blocks[j].beforeTicks;
                diag.afterMotionTicks += program[j];
            }
            result.overallBeforeMetrics = calculatePassMetrics(all,false,target,false);
            result.overallAfterMetrics = calculatePassMetrics(all,true,target,false);
            result.improved = result.overallAfterMetrics.rmseMeters < result.overallBeforeMetrics.rmseMeters;
            result.success = true;
        } catch (const std::exception& e) {
            result = PassSpeedOptimizationResult{};
            result.trajectory = task.initialTrajectory;
            result.warnings.push_back(e.what());
        }
        diag.elapsedMilliseconds = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        return result;
    }
}
