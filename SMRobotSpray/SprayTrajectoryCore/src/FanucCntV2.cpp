#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace spraytrajectory
{
    std::size_t fanucCntGapTicks(const SprayPathPoint& finish, bool nextIsJoint, std::size_t windowSum, int defaultCntValue)
    {
        if(finish.isFineTermination || finish.isJointMove || nextIsJoint) {
            return windowSum;
        }
        const int cnt = finish.hasExplicitCntValue || finish.cntValue != 100 ? finish.cntValue : defaultCntValue;
        const double eta = std::sqrt(std::clamp(cnt, 0, 100) / 100.0);
        return static_cast<std::size_t>(std::round(double(windowSum) * (1.0 - eta)));
    }


    namespace
    {
        struct RawTick
        {
            Eigen::Vector3d step;
            std::size_t source;
            double fraction;
        };

        std::vector<double> orientationWeights(std::size_t n1, std::size_t n2)
        {
            // Impulse response of the same two box filters used for translation.
            std::vector<double> weights(n1 + n2 - 1);
            for(std::size_t lag = 0; lag < weights.size(); ++lag) {
                const auto overlap = std::min({lag + 1, n1, n2, weights.size() - lag});
                weights[lag] = double(overlap) / (double(n1) * double(n2));
            }
            return weights;
        }

        Eigen::Quaterniond windowOrientation(const std::vector<Eigen::Quaterniond>& commands,
            const std::vector<RawTick>& raw, const std::vector<double>& weights, std::size_t tick)
        {
            const auto first = tick + 1 - std::min(tick + 1, weights.size());
            Eigen::Quaterniond rotations = Eigen::Quaterniond::Identity();
            double newerWeight = 0.0;
            for(auto end = tick + 1; end > first;) {
                const auto edge = raw[end - 1].source;
                // Later commands have already completed this edge (fraction 1).
                double progress = newerWeight;
                do {
                    --end;
                    const double weight = weights[tick - end];
                    progress += weight * raw[end].fraction;
                    newerWeight += weight;
                } while(end > first && raw[end - 1].source == edge);

                if(edge + 1 < commands.size()) {
                    const auto& from = commands[edge];
                    const auto blended = from.slerp(std::clamp(progress, 0.0, 1.0), commands[edge + 1]);
                    // Newest world-frame rotation is the leftmost factor.
                    rotations = rotations * (blended * from.conjugate());
                }
            }
            return (rotations * commands[raw[first].source]).normalized();
        }

        std::size_t tickCount(double ratio, std::size_t limit)
        {
            // Avoid adding a tick to an exact integer represented a few ULPs above it.
            const double nearest = std::round(ratio);
            const double tolerance = 8.0 * std::numeric_limits<double>::epsilon() * std::abs(ratio);
            const double count = std::abs(ratio - nearest) <= tolerance ? nearest : std::ceil(ratio);
            if(!std::isfinite(count) || count < 0.0 || count >= double(limit)) {
                throw std::length_error("CNTv2 trajectory exceeds the representable sample count.");
            }
            return std::max(std::size_t{ 1 }, static_cast<std::size_t>(count));
        }

        std::vector<RawTick> rawTrajectory(const std::vector<SprayPathPoint>& points,
            double itp, std::size_t windowSum, const FanucCntV2Options& options,
            const std::function<bool()>& cancelled)
        {
            std::vector<RawTick> raw;
            for(std::size_t j = 1; j < points.size(); ++j) {
                if(cancelled && cancelled()) {
                    throw std::runtime_error("CNTv2 interpolation cancelled.");
                }
                const auto& start = points[j - 1];
                const auto& finish = points[j];
                const Eigen::Vector3d displacement = finish.tcpPose.translation() - start.tcpPose.translation();
                const double distance = displacement.norm();
                if(!std::isfinite(distance) || !std::isfinite(finish.velocity) || finish.velocity < 0.0) {
                    throw std::invalid_argument("CNTv2 requires finite poses and non-negative speeds.");
                }
                // Timed paths without a command speed retain the existing chord-speed fallback.
                const double commandDuration = finish.velocity > 0.0
                    ? distance / (finish.velocity * options.speedOverrideRatio) : finish.time - start.time;
                if(distance > 0.0 && commandDuration <= 0.0) {
                    throw std::invalid_argument("CNTv2 requires a positive command speed or source interval.");
                }
                const auto moves = tickCount(commandDuration / itp, raw.max_size() - raw.size());
                const Eigen::Vector3d increment = displacement / double(moves);
                for(std::size_t tick = 0; tick < moves; ++tick) {
                    raw.push_back({ increment, j - 1, double(tick + 1) / double(moves) });
                }
                if(j + 1 < points.size()) {
                    raw.insert(raw.end(), fanucCntGapTicks(finish, points[j + 1].isJointMove, windowSum, options.defaultCntValue),
                        { Eigen::Vector3d::Zero(), j - 1, 1.0 });
                }
            }
            raw.insert(raw.end(), windowSum - 1, { Eigen::Vector3d::Zero(), points.size() - 1, 0.0 });
            return raw;
        }

        SprayTrajectorySample sampleState(const std::vector<SprayPathPoint>& points,
            const RawTick& tick)
        {
            const auto& start = points[tick.source];
            const auto& finish = points[std::min(tick.source + 1, points.size() - 1)];
            const auto& nearest = tick.fraction < 0.5 ? start : finish;
            SprayTrajectorySample sample;
            sample.sprayEnabled = start.sprayEnabled;
            sample.processId = start.processId;
            sample.workpieceRegionId = start.workpieceRegionId;
            sample.pointType = start.pointType;
            sample.jointValues = nearest.jointValues;
            if(start.jointValues.size() == finish.jointValues.size()) {
                for(std::size_t j = 0; j < sample.jointValues.size(); ++j) {
                    sample.jointValues[j] = start.jointValues[j] * (1.0 - tick.fraction)
                        + finish.jointValues[j] * tick.fraction;
                }
            }
            sample.targetDistance = start.targetDistance * (1.0 - tick.fraction)
                + finish.targetDistance * tick.fraction;
            const Eigen::Vector3d normal =
                start.targetNormal * (1.0 - tick.fraction) + finish.targetNormal * tick.fraction;
            sample.targetNormal = normal.norm() > 1.0e-12 ? normal.normalized() : Eigen::Vector3d::UnitZ();
            return sample;
        }
    }

    std::vector<SprayTrajectorySample> interpolateFanucCntV2(
        const SprayTrajectory& trajectory, const FanucCntV2Options& options,
        const std::function<bool()>& cancelled)
    {
        return interpolateFanucCntV2(trajectory, options, cancelled, nullptr);
    }

    std::vector<SprayTrajectorySample> interpolateFanucCntV2(
        const SprayTrajectory& trajectory, const FanucCntV2Options& options,
        const std::function<bool()>& cancelled, std::vector<std::size_t>* sourceEdges)
    {
        const double itp = options.itp_ms * 0.001;
        const double outputDt = options.output_dt_ms * 0.001;
        const auto n1 = options.filter_n1;
        const auto n2 = options.filter_n2;
        if(!std::isfinite(itp) || itp <= 0.0 || !std::isfinite(outputDt) || outputDt <= 0.0 ||
            !std::isfinite(options.speedOverrideRatio) || options.speedOverrideRatio <= 0.0 ||
            n1 == 0 || n2 == 0 || n2 > std::numeric_limits<std::size_t>::max() - n1) {
            throw std::invalid_argument("CNTv2 requires positive time steps and filter widths.");
        }
        const auto points = trajectory.flattenedPoints();
        if(sourceEdges) sourceEdges->clear();
        if(points.empty()) {
            return {};
        }
        auto first = sampleState(points, { Eigen::Vector3d::Zero(), 0, 0.0 });
        first.tcpPose = points.front().tcpPose;
        first.time = points.front().time;
        if(sourceEdges) sourceEdges->push_back(0);
        if(points.size() == 1) {
            return { std::move(first) };
        }

        std::vector<Eigen::Quaterniond> commands;
        commands.reserve(points.size());
        for(const auto& point : points) {
            Eigen::Quaterniond orientation(point.tcpPose.linear());
            if(!orientation.coeffs().allFinite() || !(orientation.norm() > 0.0)) {
                throw std::invalid_argument("CNTv2 requires finite orientations.");
            }
            commands.push_back(orientation.normalized());
        }
        const auto weights = orientationWeights(n1, n2);
        const auto raw = rawTrajectory(points, itp, n1 + n2, options, cancelled);
        const auto delay = (n1 + n2 - 2) / 2;
        const double duration = double(raw.size()) * itp;
        std::vector<SprayTrajectorySample> output;
        const auto outputTicks = tickCount(duration / outputDt, output.max_size() - 1);
        output.reserve(outputTicks + 1);
        output.push_back(first);

        // Each update adds the entering value and removes the oldest value.
        std::vector<Eigen::Vector3d> stageOne(n2, Eigen::Vector3d::Zero());
        Eigen::Vector3d sumOne = Eigen::Vector3d::Zero();
        Eigen::Vector3d sumTwo = Eigen::Vector3d::Zero();
        auto previous = std::move(first);
        Eigen::Vector3d position = previous.tcpPose.translation();
        std::size_t outputTick = 1;
        std::size_t previousSource = 0;
        for(std::size_t tick = 0; tick < raw.size(); ++tick) {
            if(cancelled && cancelled()) {
                throw std::runtime_error("CNTv2 interpolation cancelled.");
            }
            sumOne += raw[tick].step;
            if(tick >= n1) {
                sumOne -= raw[tick - n1].step;
            }
            auto& outgoing = stageOne[tick % n2];
            sumTwo -= outgoing;
            outgoing = sumOne / double(n1);
            sumTwo += outgoing;
            const Eigen::Vector3d filtered = sumTwo / double(n2);
            position += filtered;

            const auto& source = raw[tick >= delay ? tick - delay : 0];
            auto current = sampleState(points, source);
            const bool final = tick + 1 == raw.size();
            current.tcpPose.translation() = final ? points.back().tcpPose.translation() : position;
            current.tcpPose.linear() = windowOrientation(commands, raw, weights, tick).toRotationMatrix();
            current.velocity = final ? 0.0 : filtered.norm() / itp;
            const double intervalEnd = double(tick + 1) * itp;
            while(outputTick <= outputTicks) {
                const double elapsed = outputTick == outputTicks ? duration : double(outputTick) * outputDt;
                if(elapsed > intervalEnd) {
                    break;
                }
                const double fraction = std::clamp(1.0 - (intervalEnd - elapsed) / itp, 0.0, 1.0);
                auto sample = elapsed == intervalEnd ? current : previous;
                sample.time = points.front().time + elapsed;
                sample.tcpPose.translation() =
                    previous.tcpPose.translation() * (1.0 - fraction) + current.tcpPose.translation() * fraction;
                sample.tcpPose.linear() = Eigen::Quaterniond(previous.tcpPose.linear()).slerp(
                    fraction, Eigen::Quaterniond(current.tcpPose.linear())).normalized().toRotationMatrix();
                // The filtered increment is the actual velocity over the enclosing ITP interval.
                sample.velocity = current.velocity;
                sample.acceleration = (sample.velocity - output.back().velocity) /
                    (sample.time - output.back().time);
                output.push_back(std::move(sample));
                if(sourceEdges) sourceEdges->push_back(elapsed == intervalEnd ? source.source : previousSource);
                ++outputTick;
            }
            previous = std::move(current);
            previousSource = source.source;
        }
        return output;
    }
}
