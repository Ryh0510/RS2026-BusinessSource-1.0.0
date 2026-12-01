#include <SprayThicknessPredictionOpenGL/PeriodicSectorReduction.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <iterator>
#include <stdexcept>

namespace
{
    using namespace spraytrajectory;
    constexpr double dt = FanucKinematicProfile::sampleSeconds;

    void require(bool condition, const char* message)
    {
        if(!condition) {
            throw std::runtime_error(message);
        }
    }

    bool near(double value, double expected)
    {
        return std::abs(value - expected) < 1.0e-9;
    }

    void append(SprayTrajectory& trajectory, const Eigen::Vector3d& p,
        double command, bool spraying = false, double pitch = 0.0)
    {
        if(trajectory.segments.empty()) {
            trajectory.segments.emplace_back();
        }
        auto& points = trajectory.segments.back().points;
        SprayPathPoint point;
        point.time = double(points.size());
        point.tcpPose.translation() = p;
        point.tcpPose.linear() = Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
        point.velocity = command;
        point.sprayEnabled = spraying;
        points.push_back(point);
    }

    void checkGrid(const std::vector<SprayTrajectorySample>& samples)
    {
        for(std::size_t i = 1; i < samples.size(); ++i) {
            require(near(samples[i].time, samples.front().time + i * dt), "Expected a 4 ms grid");
            const auto d = samples[i].tcpPose.translation() - samples[i - 1].tcpPose.translation();
            require(near(samples[i].velocity, d.norm() / dt), "Speed must equal TCP displacement per step");
        }
    }

    void testTiming()
    {
        auto profile = FanucKinematicProfile::default10kgGunAcc100();
        const auto baseline = resolveDualFilterWindow(1000, 1.0, 100, profile);
        require(baseline.n1 == 98 && baseline.n2 == 48, "ACC100 baseline must use 98/48 windows");
        const auto slow = computeSegmentItpTicks(0.015, 0.500, profile);
        require(slow.ticks == 4 && slow.actualSpeedMps == 0.46875, "15 mm at 500 mm/s");
        require(computeSegmentItpTicks(0.015, 0.550, profile).ticks == 4, "550 mm/s remains in the same bin");
        require(computeSegmentItpTicks(0.015, 0.625, profile).ticks == 3, "625 mm/s reaches the next bin");
        require(near(computeSegmentItpTicks(0.015, 0.626, profile).actualSpeedMps, 0.625), "Above the bin edge");
        require(computeCntDelaySteps(50, false, 98, 48) == 73, "CNT50 hold");
        require(computeCntDelaySteps(100, false, 98, 48) == 0, "CNT100 hold");
        require(computeCntDelaySteps(70, true, 98, 48) == 0, "FINE hold");
        require(computeCntDelaySteps(0, false, 98, 48) == 0, "CNT0 hold");
        const auto acc50 = resolveDualFilterWindow(500, 1.0, 50, profile);
        require(acc50.n1 + acc50.n2 == 292, "ACC50 doubles the base window");

        profile.overrideRatio = 0.8;
        const auto recommended = recommendedDistanceForTicks(0.5, 5);
        const auto lock = lockCommandSpeedForTicks(recommended, 5, profile);
        require(near(recommended, 0.020) && near(lock.actualSpeedMps, 0.5), "Exact editable-distance lock");
        require(computeSegmentItpTicks(recommended, lock.commandSpeedMps, profile).ticks == 5,
            "Command lock must incorporate override");
        require(nearestTicksForSpeed(0.0125, 0.521) == 3, "Fixed distance selects the nearest speed bin");
        const auto narrow = lockCommandSpeedForTicks(0.001, 100, profile);
        require(computeSegmentItpTicks(0.001, narrow.commandSpeedMps, profile).ticks == 100,
            "Narrow bins must constrain command headroom");
    }

    void testStraightChains()
    {
        const Eigen::Vector3d origin(0.2, -0.71, 0.85);
        const Eigen::Vector3d finish = origin + Eigen::Vector3d(0.4, 0.0, 0.8);
        for(double command : {0.1, 0.25, 0.5, 1.0}) {
            SprayTrajectory trajectory;
            append(trajectory, origin, command);
            append(trajectory, finish, command);
            const auto samples = interpolateFanucTrajectory4ms(trajectory);
            const auto segment = computeSegmentItpTicks(
                (finish - origin).norm(), command, FanucKinematicProfile::default10kgGunAcc100());
            const auto plateau = std::find_if(samples.begin(), samples.end(), [&](const auto& sample) {
                return near(sample.velocity, segment.actualSpeedMps);
            });
            require(plateau != samples.end() && near(plateau->time, 0.584), "Long chain acceleration time");
            require(near(samples.back().time, segment.durationSeconds + 0.584), "Long chain total time");
            require((samples.back().tcpPose.translation() - finish).norm() < 1.0e-9, "3D endpoint conservation");
            checkGrid(samples);
        }

        SprayTrajectory shortChain;
        append(shortChain, Eigen::Vector3d::Zero(), 1.3);
        append(shortChain, Eigen::Vector3d(0.52, 0.0, 0.0), 1.3);
        const auto shortSamples = interpolateFanucTrajectory4ms(shortChain);
        require(near(shortSamples.back().time, 0.8), "Short chain must take twice its raw duration");
        const auto peak = std::max_element(shortSamples.begin(), shortSamples.end(),
            [](const auto& a, const auto& b) { return a.velocity < b.velocity; });
        require(std::count_if(shortSamples.begin(), shortSamples.end(),
            [&](const auto& s) { return near(s.velocity, peak->velocity); }) <= 3, "Short chain has a narrow peak");

        auto profile = FanucKinematicProfile::default10kgGunAcc100();
        profile.maxPhysicalAccelMetersPerSecSq = 2.0;
        FanucInterpolationDiagnostics diagnostics;
        const auto limited = interpolateFanucTrajectory4ms(shortChain, profile, &diagnostics);
        require(diagnostics.physicalLimitChainCount == 1 && limited.back().time > shortSamples.back().time,
            "Physical acceleration threshold must expand the window and set diagnostics");
        for(const auto& sample : limited) {
            require(std::abs(sample.acceleration) <= 2.0 + 1.0e-9, "Acceleration limit");
        }

        SprayTrajectory reversal;
        append(reversal, {0.0, 0.0, 0.0}, 2.0);
        append(reversal, {1.5, 0.0, 0.0}, 2.0);
        append(reversal, {1.51, 0.01, 0.0}, 2.0);
        append(reversal, {1.51, 0.02, 0.0}, 2.0);
        append(reversal, {1.50, 0.03, 0.0}, 2.0);
        append(reversal, {0.0, 0.03, 0.0}, 2.0);
        profile.maxPhysicalAccelMetersPerSecSq = 6.5;
        const auto reversed = interpolateFanucTrajectory4ms(reversal, profile, &diagnostics);
        require(diagnostics.physicalLimitChainCount == 1, "Overlapping changes must trigger the limit");
        for(std::size_t i = 2; i < reversed.size(); ++i) {
            const Eigen::Vector3d a = (reversed[i].tcpPose.translation()
                - 2.0 * reversed[i - 1].tcpPose.translation()
                + reversed[i - 2].tcpPose.translation()) / (dt * dt);
            require(a.norm() <= 6.5 + 1.0e-8, "Acceleration limit applies to the full 3D velocity");
        }

        SprayTrajectory partialCnt;
        append(partialCnt, {0.0, 0.0, 0.0}, 0.5);
        append(partialCnt, {0.5, 0.0, 0.0}, 0.5);
        append(partialCnt, {1.0, 0.0, 0.0}, 0.5);
        partialCnt.segments.front().points[1].cntValue = 50;
        const auto held = interpolateFanucTrajectory4ms(partialCnt);
        require(near(held.back().time, 2.0 + 0.584 + 73 * dt), "Partial CNT hold is added within the chain");
    }

    void testCornerProjection()
    {
        SprayTrajectory trajectory;
        constexpr double command = 0.5;
        constexpr int passes = 12;
        for(int i = 0; i < passes; ++i) {
            const double y = 0.08 * i;
            const bool forward = i % 2 == 0;
            append(trajectory, {forward ? -0.4 : 1.4, y, 0.0}, command);
            append(trajectory, {forward ? 0.0 : 1.0, y, 0.0}, command, true, 0.1);
            append(trajectory, {forward ? 1.0 : 0.0, y, 0.0}, command, false, 0.3);
            append(trajectory, {forward ? 1.4 : -0.4, y, 0.0}, command);
        }
        const auto samples = interpolateFanucTrajectory4ms(trajectory);
        checkGrid(samples);
        double arcLength = 0.0;
        int iPass = 0;
        for(std::size_t i = 1; i < samples.size(); ++i) {
            const auto& previous = samples[i - 1];
            const auto& current = samples[i];
            arcLength += current.velocity * dt;
            if(previous.sprayEnabled == current.sprayEnabled) {
                continue;
            }
            const auto& p = current.tcpPose.translation();
            require(near(p.y(), 0.08 * iPass), "Spray event stays on its original pass");
            const bool forward = iPass % 2 == 0;
            const double boundary = current.sprayEnabled == forward ? 0.0 : 1.0;
            const double direction = forward ? 1.0 : -1.0;
            require(direction * (previous.tcpPose.translation().x() - boundary) <= 1.0e-9
                    && direction * (p.x() - boundary) >= -1.0e-9, "Gun state changes across the correct edge");
            require(std::abs(p.x() - boundary) <= (current.velocity * dt + 1.0e-9),
                "Spray event must occur at the first sample crossing the workpiece edge");
            if(!current.sprayEnabled) {
                ++iPass;
            }
        }
        require(iPass == passes, "Every pass must have its own ON/OFF pair");
        require(arcLength < passes * 1.8 + (passes - 1) * 0.08 - 0.01,
            "CNT100 smooths corners inside the polyline");

        auto& points = trajectory.segments.front().points;
        points[3].isFineTermination = true;
        points[4].isJointMove = true;
        const auto stopped = interpolateFanucTrajectory4ms(trajectory);
        for(std::size_t index : {3, 4}) {
            require(std::any_of(stopped.begin(), stopped.end(), [&](const auto& sample) {
                return near(sample.velocity, 0.0)
                    && (sample.tcpPose.translation() - points[index].tcpPose.translation()).norm() < 1.0e-9;
            }), "FINE and J/L junctions must stop at programmed targets");
        }
    }

    void testOffsetAndPrediction()
    {
        SprayTrajectory trajectory;
        append(trajectory, {0.0, 0.0, 0.0}, 0.5, true, 0.0);
        append(trajectory, {0.45, 0.0, 0.05}, 0.5, true, 1.3);
        append(trajectory, {0.7, 0.0, 0.4}, 0.5, true, 2.7);
        spraythickness::ThicknessPredictionTask task;
        task.trajectory = trajectory;
        task.options.base.trajectorySamplingMode = spraythickness::TrajectorySamplingMode::ResampleByTimeStep;
        task.options.base.timeStep = 0.005;
        const Eigen::Vector3d offset(0.0, 0.0, 0.110);
        task.options.base.nozzleExitOffsetLocal = offset;
        task.options.base.kinematicMode = TrajectoryKinematicMode::CNTv1;
        const auto tcp = interpolateFanucTrajectory4ms(trajectory);
        const auto nozzle = spraythickness::makeThicknessTrajectorySamples(trajectory, task.options.base);
        const auto periodic = spraythickness::opengl::makePeriodicSpraySamples(task);
        require(tcp.size() == nozzle.size() && periodic.size() + 1 == tcp.size(), "Prediction sample count");
        for(std::size_t i = 0; i < tcp.size(); ++i) {
            const auto expected = tcp[i].tcpPose * offset;
            require((nozzle[i].tcpPose.translation() - expected).norm() < 1.0e-12, "Rigid nozzle offset");
            require(near(tcp[i].time, nozzle[i].time), "Offset preserves the TCP sample grid");
            if(i < periodic.size()) {
                require((periodic[i].position - expected).norm() < 1.0e-12, "Shader sample uses nozzle position");
                require(near(periodic[i].duration, dt), "Shader deposition uses a 4 ms interval");
            }
        }
        task.options.base.kinematicMode = TrajectoryKinematicMode::IdealLinear;
        const auto linear = spraythickness::makeThicknessTrajectorySamples(trajectory, task.options.base);
        require(near(linear[1].time - linear[0].time, 0.005), "IdealLinear retains its requested time step");
        task.options.base.trajectorySamplingMode = spraythickness::TrajectorySamplingMode::OriginalPoints;
        require(spraythickness::makeThicknessTrajectorySamples(trajectory, task.options.base).size() == 3,
            "Original point mode must preserve source sampling");
    }

    void testCntV2RoboGuide()
    {
        const auto run = [](std::initializer_list<Eigen::Vector3d> positions, int cnt) {
            SprayTrajectory path;
            for(const auto& position : positions) {
                append(path, position * 0.001, 0.5);
                path.segments.back().points.back().cntValue = cnt;
            }
            spraythickness::ThicknessPredictionOptions options;
            options.trajectorySamplingMode = spraythickness::TrajectorySamplingMode::ResampleByTimeStep;
            require(options.kinematicMode == TrajectoryKinematicMode::IdealLinear && near(options.timeStep, .005),
                "Existing prediction keeps its linear 5 ms defaults");
            options.kinematicMode = TrajectoryKinematicMode::CNTv2;
            const auto samples = spraythickness::makeThicknessTrajectorySamples(path, options);
            checkGrid(samples);
            require((samples.back().tcpPose.translation() - *std::prev(positions.end()) * 0.001).norm()
                    < 1e-6 && samples.back().velocity == 0.0,
                "CNTv2 final position and stop");
            return samples;
        };
        const auto minSpeed = [](const auto& samples, double begin, double end) {
            const SprayTrajectorySample* best = nullptr;
            for(const auto& sample : samples) {
                if(sample.time >= begin && sample.time <= end && (!best || sample.velocity <= best->velocity)) {
                    best = &sample;
                }
            }
            if(!best) throw std::runtime_error("CNTv2 empty corner interval");
            return *best;
        };

        const auto corner = run({{1200, 900, 235}, {1200, 600, 235}, {2200, 600, 235}}, 100);
        const Eigen::Vector3d waypoint(1.2, 0.6, 0.235);
        const auto vertex = std::min_element(corner.begin(), corner.end(), [&](const auto& a, const auto& b) {
            return (a.tcpPose.translation() - waypoint).squaredNorm() <
                (b.tcpPose.translation() - waypoint).squaredNorm();
        });
        const auto xy = vertex->tcpPose.translation() * 1000;
        const double cornerSpeed = minSpeed(corner, 0.6, 1.15).velocity * 1000;
        std::cout << "CNT100 right angle: " << xy.x() << ", " << xy.y()
            << " mm; minimum " << cornerSpeed << " mm/s" << std::endl;
        require(std::abs(xy.x() - 1224.0) <= 0.05 && std::abs(xy.y() - 624.0) <= 0.05,
            "RoboGuide 90 degree corner position");
        require(std::abs(cornerSpeed - 353.6) <= 0.5, "RoboGuide 90 degree minimum speed");

        const auto turn = run({{1200, 900, 235}, {2200, 900, 235}, {2200, 1000, 235},
            {1200, 1000, 235}}, 100);
        const auto farthest = std::max_element(turn.begin(), turn.end(), [](const auto& a, const auto& b) {
            return a.tcpPose.translation().x() < b.tcpPose.translation().x();
        });
        const double x = farthest->tcpPose.translation().x() * 1000;
        const double turnSpeed = minSpeed(turn, 2.0, 2.75).velocity * 1000;
        require(std::abs(x - 2186.69) <= 0.1 && std::abs((2200 - x) - 13.31) <= 0.1,
            "RoboGuide U-turn setback");
        require(std::abs(turnSpeed - 286.9) <= 0.5, "RoboGuide U-turn minimum speed");
        std::cout << "CNT100 U-turn: " << x << " mm; minimum " << turnSpeed << " mm/s\n";

        for(const int cnt : {10, 20, 50, 80, 100}) {
            const auto straight = run({{0, 0, 0}, {400, 0, 0}, {800, 0, 0}}, cnt);
            const double gap = std::round(72.0 * (1.0 - std::sqrt(cnt / 100.0)));
            const double speed = minSpeed(straight, 0.8, 0.8 + (gap + 70.0) * 0.008).velocity * 1000;
            require(std::abs(speed - 5 * cnt) <= 5.0, "RoboGuide partial CNT straight-line minimum speed");
            std::cout << "CNT" << cnt << " straight: minimum " << speed << " mm/s\n";
        }
    }

    void testCntV2OrderedRotations()
    {
        SprayTrajectory path;
        append(path, {0, 0, 0}, 1.0);
        append(path, {0.008, 0, 0}, 1.0);
        append(path, {0.016, 0, 0}, 1.0);
        append(path, {0.096, 0, 0}, 1.0);
        auto& points = path.segments.front().points;
        const Eigen::Quaterniond start(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()));
        const auto aboutX = [](double angle) { return Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX()); };
        const auto aboutY = [](double angle) { return Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()); };
        const Eigen::Quaterniond middle = aboutX(1.2) * start;
        const Eigen::Quaterniond finish = aboutY(0.8) * middle;
        points[0].tcpPose.linear() = start.toRotationMatrix();
        points[1].tcpPose.linear() = middle.toRotationMatrix();
        points[2].tcpPose.linear() = points[3].tcpPose.linear() = finish.toRotationMatrix();

        const FanucCntV2Options options{8.0, 2, 2, 8.0};
        const auto frames = interpolateFanucCntV2(path, options);
        // At the second tick the [1,2,1]/4 window gives 3/4 of X and 1/4 of Y.
        const Eigen::Quaterniond overlap = aboutY(0.8 * 0.25) * aboutX(1.2 * 0.75) * start;
        require(near(frames.at(2).time, 0.016) &&
                Eigen::Quaterniond(frames[2].tcpPose.linear()).angularDistance(overlap) < 1e-12,
            "CNTv2 composes overlapping world rotations in command order");
        for(std::size_t i = 4; i < frames.size(); ++i) {
            require(Eigen::Quaterniond(frames[i].tcpPose.linear()).angularDistance(finish) < 1e-12,
                "Completed rotations cannot drift into a constant-orientation segment");
        }
    }

    void testCntV2OutputAndCompatibility()
    {
        SprayTrajectory path;
        append(path, {0, 0, 0}, 0.5, false);
        append(path, {0.4, 0, 0}, 0.5, true, 0.3);
        append(path, {0.8, 0, 0}, 0.5, false, 0.4);
        const auto v1 = interpolateFanucTrajectory4ms(path);
        const auto switched = SprayTrajectorySampler::sample(path, dt, TrajectoryKinematicMode::CNTv1);
        require(v1.size() == switched.size(), "CNTv1 preserves sample count");
        for(std::size_t i = 0; i < v1.size(); ++i) {
            require(v1[i].time == switched[i].time && v1[i].velocity == switched[i].velocity
                    && v1[i].acceleration == switched[i].acceleration
                    && v1[i].sprayEnabled == switched[i].sprayEnabled
                    && v1[i].tcpPose.matrix() == switched[i].tcpPose.matrix(),
                "CNTv1 matches the original interpolator sample for sample");
        }

        const auto samples = interpolateFanucCntV2(path);
        const auto sprayStart = std::find_if(samples.begin(), samples.end(),
            [](const auto& sample) { return sample.sprayEnabled; });
        require(sprayStart != samples.end() && near(sprayStart->time, (100 + 35 + 1) * 0.008),
            "Spray switches on the group-delay-aligned ITP boundary");
        const auto sprayEnd = std::find_if(sprayStart, samples.end(),
            [](const auto& sample) { return !sample.sprayEnabled; });
        require(sprayEnd != samples.end() && near(sprayEnd->time, (200 + 35 + 1) * 0.008),
            "Spray switches off on the group-delay-aligned ITP boundary");
        require(Eigen::Quaterniond(samples.back().tcpPose.linear()).angularDistance(
            Eigen::Quaterniond(path.segments.front().points.back().tcpPose.linear())) < 1.0e-12,
            "Same-axis orientation increments reach the commanded rotation");

        auto& stop = path.segments.front().points[1];
        stop.isFineTermination = true;
        const auto fine = interpolateFanucCntV2(path);
        stop.isFineTermination = false;
        stop.cntValue = 0;
        const auto zero = interpolateFanucCntV2(path);
        require(fine.size() == zero.size() && fine.size() == samples.size() + 144,
            "FINE and CNT0 both add 72 ITP ticks");
        require((fine[343].tcpPose.translation() - stop.tcpPose.translation()).norm() < 1.0e-12
                && fine[343].velocity < 1.0e-12, "FINE holds its exact waypoint at zero velocity");

        const FanucCntV2Options custom{10.0, 2, 3, 3.0};
        const auto alternate = interpolateFanucCntV2(path, custom);
        require(near(alternate[1].time, 0.003) && near(alternate.back().time, 1.69)
                && (alternate.back().tcpPose.translation() - Eigen::Vector3d(0.8, 0, 0)).norm() < 1e-6,
            "Configurable ITP, FIR widths, output grid and exact off-grid endpoint");
    }
}

int main()
{
    try {
        testTiming();
        testStraightChains();
        testCornerProjection();
        testOffsetAndPrediction();
        testCntV2RoboGuide();
        testCntV2OrderedRotations();
        testCntV2OutputAndCompatibility();
        std::cout << "FANUC 4 ms interpolation checks passed.\n";
        return 0;
    } catch(const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
