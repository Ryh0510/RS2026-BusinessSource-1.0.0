#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace spraytrajectory
{
    namespace
    {
        constexpr double kStep = FanucKinematicProfile::sampleSeconds;
        constexpr double kCoincidentDistanceSquared = 1.0e-24;

        struct MotionSegment
        {
            Eigen::Vector3d displacement;
            std::size_t steps;
            std::size_t startStep{ 0 };
        };

        struct Projection
        {
            std::size_t segment;
            double alpha;
        };

        MotionSegment timeSegment(const SprayPathPoint& start, const SprayPathPoint& end,
            const FanucKinematicProfile& profile)
        {
            const Eigen::Vector3d displacement = end.tcpPose.translation() - start.tcpPose.translation();
            const double distance = displacement.norm();
            const double sourceDuration = end.time - start.time;
            if(distance <= 1.0e-12) {
                // Use source timing for an in-place turn or dwell, where chord speed is undefined.
                const auto timing = computeSegmentItpTicks(std::max(0.0, sourceDuration), 1.0, profile);
                return { displacement, timing.steps4ms };
            }
            const double speed = end.velocity > 0.0 ? end.velocity : distance / sourceDuration;
            return { displacement, computeSegmentItpTicks(distance, speed, profile).steps4ms };
        }

        std::vector<Eigen::Vector3d> movingAverage(
            const std::vector<Eigen::Vector3d>& input, std::size_t window)
        {
            std::vector<Eigen::Vector3d> prefix(input.size() + 1, Eigen::Vector3d::Zero());
            for(std::size_t i = 0; i < input.size(); ++i) {
                prefix[i + 1] = prefix[i] + input[i];
            }
            std::vector<Eigen::Vector3d> output(input.size() + (window - 1));
            for(std::size_t i = 0; i < output.size(); ++i) {
                const auto left = i + 1 > window ? i + 1 - window : 0;
                const auto right = std::min(i + 1, input.size());
                output[i] = (prefix[right] - prefix[left]) / static_cast<double>(window);
            }
            return output;
        }

        bool exceedsAccelerationLimit(const std::vector<Eigen::Vector3d>& increments, double limit)
        {
            const double maxStepChange = (limit + 1.0e-9) * kStep * kStep;
            Eigen::Vector3d previous = Eigen::Vector3d::Zero();
            for(const auto& increment : increments) {
                if((increment - previous).norm() > maxStepChange) {
                    return true;
                }
                previous = increment;
            }
            return previous.norm() > maxStepChange;
        }

        Projection projectLocally(const std::vector<SprayPathPoint>& points, std::size_t firstPoint,
            const std::vector<MotionSegment>& segments, const Eigen::Vector3d& position,
            double centerStep, std::size_t center, Projection previous)
        {
            constexpr std::size_t radius = 2;
            const auto& centerMotion = segments[center];
            if(centerMotion.displacement.squaredNorm() <= kCoincidentDistanceSquared
               && center >= previous.segment) {
                return { center, std::clamp(
                    (centerStep - double(centerMotion.startStep)) / double(centerMotion.steps),
                    center == previous.segment ? previous.alpha : 0.0, 1.0) };
            }
            const auto first = std::max(previous.segment, center > radius ? center - radius : 0);
            const auto last = std::min(segments.size() - 1, center + radius);
            Projection best = previous;
            double bestError = std::numeric_limits<double>::infinity();
            double bestTimeError = std::numeric_limits<double>::infinity();
            for(std::size_t i = first; i <= last; ++i) {
                const auto& motion = segments[i];
                const auto local = position - points[firstPoint + i].tcpPose.translation();
                const double squaredLength = motion.displacement.squaredNorm();
                const double timeAlpha = (centerStep - double(motion.startStep)) / double(motion.steps);
                const double minAlpha = i == previous.segment ? previous.alpha : 0.0;
                const double alpha = std::clamp(squaredLength > kCoincidentDistanceSquared
                    ? local.dot(motion.displacement) / squaredLength : timeAlpha, minAlpha, 1.0);
                const double error = (local - alpha * motion.displacement).squaredNorm();
                const double timeError = std::abs(timeAlpha - alpha) * double(motion.steps);
                if(error < bestError - kCoincidentDistanceSquared
                    || (std::abs(error - bestError) <= kCoincidentDistanceSquared
                        && (timeError < bestTimeError ||
                            (timeError == bestTimeError && i > best.segment)))) {
                    best = { i, alpha };
                    bestError = error;
                    bestTimeError = timeError;
                }
            }
            return best;
        }

        SprayTrajectorySample makeSample(const SprayPathPoint& a, const SprayPathPoint& b,
            double alpha, const Eigen::Vector3d& position)
        {
            SprayTrajectorySample sample;
            sample.tcpPose.translation() = position;
            sample.tcpPose.linear() = Eigen::Quaterniond(a.tcpPose.linear())
                .slerp(alpha, Eigen::Quaterniond(b.tcpPose.linear())).normalized().toRotationMatrix();
            const auto& nearest = alpha < 0.5 ? a : b;
            sample.jointValues = nearest.jointValues;
            if(a.jointValues.size() == b.jointValues.size()) {
                for(std::size_t i = 0; i < sample.jointValues.size(); ++i) {
                    sample.jointValues[i] = a.jointValues[i] * (1.0 - alpha) + b.jointValues[i] * alpha;
                }
            }
            sample.sprayEnabled = a.sprayEnabled;
            sample.processId = a.processId;
            sample.targetDistance = a.targetDistance * (1.0 - alpha) + b.targetDistance * alpha;
            const Eigen::Vector3d normal = a.targetNormal * (1.0 - alpha) + b.targetNormal * alpha;
            sample.targetNormal = normal.norm() > 1.0e-12 ? normal.normalized() : Eigen::Vector3d::UnitZ();
            sample.workpieceRegionId = a.workpieceRegionId;
            sample.pointType = nearest.pointType;
            return sample;
        }

        bool stopsAt(const SprayPathPoint& point)
        {
            return point.isFineTermination || point.cntValue <= 0;
        }

        void appendChain(const std::vector<SprayPathPoint>& points, std::size_t start, std::size_t end,
            const FanucKinematicProfile& profile, std::vector<SprayTrajectorySample>& samples,
            FanucInterpolationDiagnostics* diagnostics)
        {
            std::vector<MotionSegment> segments;
            segments.reserve(end - start);
            std::size_t movingSteps = 0;
            double maxDeltaSpeed = 0.0;
            double accPercent = std::numeric_limits<double>::infinity();
            Eigen::Vector3d precedingVelocity = Eigen::Vector3d::Zero();
            Eigen::Vector3d minVelocity = Eigen::Vector3d::Zero();
            Eigen::Vector3d maxVelocity = Eigen::Vector3d::Zero();
            for(std::size_t i = start + 1; i <= end; ++i) {
                auto segment = timeSegment(points[i - 1], points[i], profile);
                const Eigen::Vector3d velocity = segment.displacement / (double(segment.steps) * kStep);
                maxDeltaSpeed = std::max(maxDeltaSpeed, (velocity - precedingVelocity).norm());
                minVelocity = minVelocity.cwiseMin(velocity);
                maxVelocity = maxVelocity.cwiseMax(velocity);
                accPercent = std::min(accPercent, profile.accPercent * points[i].accPercent / 100.0);
                movingSteps += segment.steps;
                segments.push_back(segment);
                if((i < end && points[i].cntValue < 100)
                   || (i > start + 1 && points[i - 1].cntValue < 100)) {
                    maxDeltaSpeed = std::max(maxDeltaSpeed, velocity.norm());
                }
                precedingVelocity = velocity;
            }
            maxDeltaSpeed = std::max(maxDeltaSpeed, precedingVelocity.norm());
            auto window = resolveDualFilterWindow(movingSteps, maxDeltaSpeed, accPercent, profile);

            const auto filterChain = [&](const FanucDualFilterWindow& filter) {
                std::vector<Eigen::Vector3d> raw;
                raw.reserve(movingSteps);
                for(std::size_t i = 0; i < segments.size(); ++i) {
                    auto& motion = segments[i];
                    motion.startStep = raw.size();
                    raw.insert(raw.end(), motion.steps, motion.displacement / double(motion.steps));
                    if(i + 1 < segments.size()) {
                        const auto& point = points[start + i + 1];
                        const auto delay = computeCntDelaySteps(
                            point.cntValue, point.isFineTermination, filter.n1, filter.n2);
                        raw.insert(raw.end(), delay, Eigen::Vector3d::Zero());
                    }
                }
                return movingAverage(movingAverage(raw, filter.n1), filter.n2);
            };
            auto increments = filterChain(window);
            if(exceedsAccelerationLimit(increments, profile.maxPhysicalAccelMetersPerSecSq)) {
                // Nearby velocity jumps can overlap. The velocity bounds cap the
                // difference between any two inputs to the first-stage window.
                window = resolveDualFilterWindow(
                    movingSteps, (maxVelocity - minVelocity).norm(), accPercent, profile);
                increments = filterChain(window);
                if(exceedsAccelerationLimit(increments, profile.maxPhysicalAccelMetersPerSecSq)) {
                    throw std::runtime_error("FANUC filtered chain exceeds its acceleration limit.");
                }
            }
            if(diagnostics && window.physicalLimitApplied) {
                ++diagnostics->physicalLimitChainCount;
            }

            const double groupDelay = 0.5 * double(window.n1 + window.n2 - 2);
            Eigen::Vector3d position = points[start].tcpPose.translation();
            std::size_t center = 0;
            Projection projected{ 0, 0.0 };
            // The finite convolution has N1+N2-2 tail increments. Keep two
            // stopped intervals, one at each end, for the calibrated N1+N2.
            for(std::size_t step = 0; step <= increments.size() + 1; ++step) {
                const auto& last = samples.back();
                SprayTrajectorySample sample;
                if(step == 0) {
                    sample = makeSample(points[start], points[start], 0.0, position);
                } else if(step >= increments.size()) {
                    position = points[end].tcpPose.translation();
                    sample = makeSample(points[end], points[end], 0.0, position);
                } else {
                    position += increments[step - 1];
                    const double centerStep = double(step) - groupDelay;
                    while(center + 1 < segments.size() &&
                          centerStep >= double(segments[center + 1].startStep)) {
                        ++center;
                    }
                    projected = projectLocally(points, start, segments, position, centerStep, center, projected);
                    const auto pointIndex = start + projected.segment;
                    sample = makeSample(points[pointIndex], points[pointIndex + 1], projected.alpha, position);
                }
                sample.time = points.front().time + double(samples.size()) * kStep;
                sample.velocity = (position - last.tcpPose.translation()).norm() / kStep;
                sample.acceleration = (sample.velocity - last.velocity) / kStep;
                samples.push_back(std::move(sample));
            }
        }
    }

    std::vector<SprayTrajectorySample> interpolateFanucTrajectory4ms(
        const SprayTrajectory& trajectory, const FanucKinematicProfile& profile,
        FanucInterpolationDiagnostics* diagnostics)
    {
        if(diagnostics) {
            *diagnostics = {};
        }
        const auto points = trajectory.flattenedPoints();
        if(points.empty()) {
            return {};
        }
        const auto& first = points.front();
        std::vector<SprayTrajectorySample> samples;
        samples.push_back(makeSample(first, first, 0.0, first.tcpPose.translation()));
        samples.front().time = first.time;
        for(std::size_t start = 0; start + 1 < points.size();) {
            std::size_t end = start + 1;
            // LS move metadata belongs to the instruction arriving at its target.
            while(end + 1 < points.size() && !stopsAt(points[end])
                  && !points[end].isJointMove && !points[end + 1].isJointMove) {
                ++end;
            }
            appendChain(points, start, end, profile, samples, diagnostics);
            start = end;
        }
        return samples;
    }

    void applyNozzleExitOffset(
        std::vector<SprayTrajectorySample>& samples, const Eigen::Vector3d& nozzleExitOffsetLocal)
    {
        if(!nozzleExitOffsetLocal.allFinite()) {
            throw std::invalid_argument("The local nozzle exit offset must be finite.");
        }
        if(nozzleExitOffsetLocal.isZero(0.0)) {
            return;
        }
        for(auto& sample : samples) {
            sample.tcpPose.translation() += sample.tcpPose.linear() * nozzleExitOffsetLocal;
        }
    }
}
