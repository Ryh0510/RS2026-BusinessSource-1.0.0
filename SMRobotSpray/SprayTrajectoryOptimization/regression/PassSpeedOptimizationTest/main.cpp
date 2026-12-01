#include <SprayTrajectoryCore/SprayTrajectoryIo.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>
#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
    constexpr double kPi = 3.1415926535897932384626433832795;

    void require(bool condition, const std::string& message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    // Independent 5 ms time-step resampled full-mesh evaluator mirroring
    // CoatingAnalysisModuleController::trajectoryForPrediction() + PaperGaussianHistoryShader.
    std::vector<double> predictMeshThicknessResampled5ms(
        const sprayworkpiece::WorkpieceModel& workpiece,
        const spraytrajectory::SprayTrajectory& sprayPointTrajectory,
        const Eigen::Vector3d& sprayDirLocal,
        const Eigen::Vector3d& tcpOffsetDirLocal,
        double tcpOffsetMeters,
        const Eigen::Vector3d& feedDirLocal,
        const spraycore::SprayProcess& process = {},
        const spraythickness::PaperGaussianParameters& dep = {},
        const spraythickness::HeatHistoryParameters& hist = {},
        double timeStepSeconds = 0.005,
        bool filtered = false)
    {
        const Eigen::Vector3d localOffset = tcpOffsetMeters * tcpOffsetDirLocal.normalized();
        std::vector<spraytrajectory::SprayTrajectorySample> samples;
        if (filtered) {
            samples = spraytrajectory::interpolateFanucCntV2(sprayPointTrajectory);
            spraytrajectory::applyNozzleExitOffset(samples, localOffset);
        } else {
            auto shifted = sprayPointTrajectory;
            for (auto& seg : shifted.segments)
                for (auto& pt : seg.points)
                    pt.tcpPose.translation() += pt.tcpPose.linear() * localOffset;
            samples = spraytrajectory::SprayTrajectorySampler::sample(shifted, timeStepSeconds);
        }
        std::vector<double> vertexThicknessMeters(workpiece.samples.size(), 0.0);
        if (samples.empty())
            return vertexThicknessMeters;

        const double dRefMm = dep.referenceDistanceMeters * 1000.0;
        const double dRefSq = dRefMm * dRefMm;
        const double refProj = std::max(1.0e-6, std::cos((90.0 - dep.referenceAngleDegrees) * kPi / 180.0));
        auto distEff = [](double dMm) {
            const double z = std::log(std::max(dMm, 1.0e-6) / 106.8615) / 0.0839;
            return 0.9789 + 0.1456 * std::exp(-z * z);
        };
        auto angEff = [](double aDeg) {
            return std::max(1.0e-6, (40.81414 + 0.73808 * aDeg - 0.000838598 * aDeg * aDeg) * 0.01);
        };
        auto histCorr = [&hist](double tau) {
            const double sc = std::max(hist.historyScaleSeconds, 1.0e-6);
            return std::max(1.0, 1.0 + hist.correctionAmplitude
                * (std::exp(-tau / sc) - std::exp(-hist.referenceHistorySeconds / sc)));
        };

        const double refDistEff = distEff(dRefMm);
        const double refAngEff = angEff(dep.referenceAngleDegrees);
        const double procScale = process.flowRate * process.atomizationFactor * process.materialScale;
        const double peakScale = dep.amplitudeMillimeters * procScale / std::max(dep.referenceExposureSeconds, 1.0e-6);
        const double cRot = std::cos(dep.rotationRadians);
        const double sRot = std::sin(dep.rotationRadians);
        const Eigen::Vector3d unitSpray = sprayDirLocal.normalized();
        const Eigen::Vector3d unitFeed = feedDirLocal.normalized();

        struct PreparedSpray
        {
            Eigen::Vector3d posMm;
            Eigen::Vector3d dir;
            Eigen::Vector3d major;
            Eigen::Vector3d minor;
            double time{ 0.0 };
            double dt{ 0.0 };
        };
        std::vector<PreparedSpray> sprays;
        sprays.reserve(samples.size());
        for (std::size_t k = 0; k + 1 < samples.size(); ++k)
        {
            if (!samples[k].sprayEnabled || samples[k].pointType == spraytrajectory::SprayPathPointType::AirMove)
                continue;
            const double dt = std::max(0.0, samples[k + 1].time - samples[k].time);
            if (dt <= 0.0)
                continue;
            const Eigen::Matrix3d& R = samples[k].tcpPose.linear();
            const Eigen::Vector3d d = (R * unitSpray).normalized();
            Eigen::Vector3d maj = R * unitFeed;
            maj = (maj - maj.dot(d) * d);
            if (maj.squaredNorm() <= 1.0e-18)
                maj = R.col(1) - R.col(1).dot(d) * d;
            maj.normalize();
            const Eigen::Vector3d minAx = d.cross(maj).normalized();
            sprays.push_back({ samples[k].tcpPose.translation() * 1000.0, d, maj, minAx, samples[k].time, dt });
        }

        for (std::size_t v = 0; v < workpiece.samples.size(); ++v)
        {
            const Eigen::Vector3d posMm = workpiece.samples[v].position * 1000.0;
            const Eigen::Vector3d n = workpiece.samples[v].normal.normalized();
            double accMm = 0.0;
            double tau = 0.0;
            double lastTime = 0.0;
            for (const auto& sp : sprays)
            {
                const Eigen::Vector3d rel = posMm - sp.posMm;
                const double axial = rel.dot(sp.dir);
                if (axial <= 0.001)
                    continue;
                const double distMm = rel.norm();
                const double cosInc = std::abs(n.dot(-rel / std::max(distMm, 1.0e-6)));
                if (cosInc <= 0.0)
                    continue;
                const double angDeg = 90.0 - std::acos(std::clamp(cosInc, -1.0, 1.0)) * 180.0 / kPi;
                const double geom = (dRefSq / std::max(distMm * distMm, 1.0e-12)) * (cosInc / refProj);
                const double peak = peakScale * geom * (distEff(distMm) / refDistEff)
                    * (angEff(angDeg) / refAngEff) * sp.dt;
                const double phi = std::atan2(rel.dot(sp.major), axial) - dep.phiOffsetRadians;
                const double psi = std::atan2(rel.dot(sp.minor), axial) - dep.psiOffsetRadians;
                const double rPhi = (cRot * phi + sRot * psi) / dep.sigmaPhiRadians;
                const double rPsi = (-sRot * phi + cRot * psi) / dep.sigmaPsiRadians;
                const double base = peak * std::exp(-0.5 * (rPhi * rPhi + rPsi * rPsi));
                if (base <= 0.0)
                    continue;
                tau *= std::exp(-std::max(0.0, sp.time - lastTime) / std::max(hist.coolingTimeSeconds, 1.0e-6));
                if (base >= hist.activityThresholdRatio * peak)
                    tau += sp.dt;
                accMm += base * histCorr(tau);
                lastTime = sp.time;
            }
            vertexThicknessMeters[v] = accMm * 1.0e-3;
        }
        return vertexThicknessMeters;
    }

    struct StripStats
    {
        double minUm{ 0.0 };
        double maxUm{ 0.0 };
        double meanUm{ 0.0 };
        double rangeUm{ 0.0 };
        double cvPercent{ 0.0 };
    };

    StripStats computeStripStats(
        const std::vector<double>& valuesMeters,
        const std::vector<std::size_t>& indices)
    {
        StripStats s;
        if (indices.empty())
            return s;
        std::vector<double> um;
        um.reserve(indices.size());
        for (std::size_t idx : indices)
            um.push_back(valuesMeters[idx] * 1.0e6);
        s.minUm = *std::min_element(um.begin(), um.end());
        s.maxUm = *std::max_element(um.begin(), um.end());
        s.rangeUm = s.maxUm - s.minUm;
        s.meanUm = std::accumulate(um.begin(), um.end(), 0.0) / static_cast<double>(um.size());
        double sq = 0.0;
        for (double v : um)
            sq += (v - s.meanUm) * (v - s.meanUm);
        const double sd = std::sqrt(sq / static_cast<double>(um.size()));
        s.cvPercent = s.meanUm > 1.0e-9 ? (sd / s.meanUm * 100.0) : 0.0;
        return s;
    }

    sprayworkpiece::WorkpieceModel makeFlatPlateMesh(
        double halfExtentX,
        double halfExtentY,
        int nx,
        int ny)
    {
        sprayworkpiece::WorkpieceModel wp;
        wp.name = "flat_plate";
        const int cols = nx + 1;
        for (int iy = 0; iy <= ny; ++iy)
        {
            const double y = -halfExtentY + (2.0 * halfExtentY * iy) / ny;
            for (int ix = 0; ix <= nx; ++ix)
            {
                const double x = -halfExtentX + (2.0 * halfExtentX * ix) / nx;
                sprayworkpiece::SurfaceSample sample;
                sample.position = Eigen::Vector3d(x, y, 0.0);
                sample.normal = Eigen::Vector3d::UnitZ();
                sample.valid = true;
                wp.samples.push_back(sample);
            }
        }
        for (int iy = 0; iy < ny; ++iy)
        {
            for (int ix = 0; ix < nx; ++ix)
            {
                const auto i00 = static_cast<std::uint32_t>(iy * cols + ix);
                const auto i10 = static_cast<std::uint32_t>(iy * cols + ix + 1);
                const auto i01 = static_cast<std::uint32_t>((iy + 1) * cols + ix);
                const auto i11 = static_cast<std::uint32_t>((iy + 1) * cols + ix + 1);
                wp.triangleIndices.insert(wp.triangleIndices.end(), { i00, i10, i11, i00, i11, i01 });
            }
        }
        return wp;
    }

    sprayworkpiece::WorkpieceModel makeCylindricalArchMesh(
        double radiusMeters,
        double halfLengthX,
        double halfAngleRad,
        int nx,
        int nTheta)
    {
        sprayworkpiece::WorkpieceModel wp;
        wp.name = "cylindrical_arch";
        const int cols = nx + 1;
        for (int it = 0; it <= nTheta; ++it)
        {
            const double theta = -halfAngleRad + (2.0 * halfAngleRad * it) / nTheta;
            const Eigen::Vector3d normal(0.0, std::sin(theta), std::cos(theta));
            for (int ix = 0; ix <= nx; ++ix)
            {
                const double x = -halfLengthX + (2.0 * halfLengthX * ix) / nx;
                sprayworkpiece::SurfaceSample sample;
                sample.position = Eigen::Vector3d(
                    x,
                    radiusMeters * std::sin(theta),
                    radiusMeters * (std::cos(theta) - 1.0));
                sample.normal = normal;
                sample.valid = true;
                wp.samples.push_back(sample);
            }
        }
        for (int it = 0; it < nTheta; ++it)
        {
            for (int ix = 0; ix < nx; ++ix)
            {
                const auto i00 = static_cast<std::uint32_t>(it * cols + ix);
                const auto i10 = static_cast<std::uint32_t>(it * cols + ix + 1);
                const auto i01 = static_cast<std::uint32_t>((it + 1) * cols + ix);
                const auto i11 = static_cast<std::uint32_t>((it + 1) * cols + ix + 1);
                wp.triangleIndices.insert(wp.triangleIndices.end(), { i00, i10, i11, i00, i11, i01 });
            }
        }
        return wp;
    }

    // Case 1: Flat plate + single straight pass with collision-avoidance 35 deg roll & +25 mm standoff lift,
    // independently verified by 5 ms resampled full-mesh thickness prediction.
    void testFlatPlateSinglePassResampledVerification()
    {
        using namespace sprayoptimization;

        PassSpeedOptimizationTask task;
        task.options.enableMultiPassSurfaceFluxOptimization = false; // Legacy centerline contract.
        task.workpiece = makeFlatPlateMesh(0.14, 0.04, 56, 16);
        task.options.sprayDirectionLocal = -Eigen::Vector3d::UnitZ();
        task.options.tcpOffsetDirectionLocal = Eigen::Vector3d::UnitZ();
        task.options.sprayPointOffsetMeters = 0.110;
        task.options.powderFeedDirectionLocal = Eigen::Vector3d::UnitX();
        task.options.referenceSpeedMetersPerSecond = 0.50;
        task.options.minSpeedMetersPerSecond = 0.15;
        task.options.maxSpeedMetersPerSecond = 0.70;
        task.options.maxAccelerationMetersPerSecondSquared = 4.0;
        task.options.enableHistoryCorrection = true;
        task.options.enableBvhOcclusion = true;

        spraytrajectory::SpraySegment seg;
        seg.sprayEnabled = true;
        const int numPts = 25;
        double currentTime = 0.0;
        for (int i = 0; i < numPts; ++i)
        {
            const double alpha = static_cast<double>(i) / static_cast<double>(numPts - 1);
            const double x = -0.12 + 0.24 * alpha;
            const double bump = (alpha > 0.25 && alpha < 0.75)
                ? std::sin((alpha - 0.25) / 0.50 * kPi)
                : 0.0;
            const double rollRad = (35.0 * kPi / 180.0) * bump;
            const double extraZ = 0.025 * bump;

            spraytrajectory::SprayPathPoint pt;
            pt.sprayEnabled = true;
            pt.velocity = 0.50;
            pt.tcpPose = Eigen::Isometry3d::Identity();
            // Keep spray point shifted along -Y when rolling around X so jet still hits y = 0 centerline!
            const Eigen::Matrix3d rot = Eigen::AngleAxisd(rollRad, Eigen::Vector3d::UnitX()).toRotationMatrix();
            const Eigen::Vector3d jetWorld = rot * (-Eigen::Vector3d::UnitZ());
            const double standoff = 0.110 + extraZ;
            const Eigen::Vector3d desiredTcp = Eigen::Vector3d(x, 0.0, 0.0) - jetWorld * standoff;
            pt.tcpPose.linear() = rot;
            pt.tcpPose.translation() = desiredTcp - rot * (0.110 * Eigen::Vector3d::UnitZ());

            if (i > 0)
                currentTime += (pt.tcpPose.translation() - seg.points.back().tcpPose.translation()).norm() / pt.velocity;
            pt.time = currentTime;
            seg.points.push_back(pt);
        }
        task.initialTrajectory.segments.push_back(seg);

        const PassSpeedOptimizationResult res = SprayTrajectoryOptimizer::optimizePassSpeeds(task);
        require(res.success && res.passes.size() == 1, "Case 1 optimization failed.");

        // Independent 5 ms time-step full-mesh verification along y = 0 interior centerline [-0.08, +0.08] m
        const auto meshBefore = predictMeshThicknessResampled5ms(
            task.workpiece, task.initialTrajectory,
            task.options.sprayDirectionLocal, task.options.tcpOffsetDirectionLocal,
            task.options.sprayPointOffsetMeters, task.options.powderFeedDirectionLocal);
        const auto meshAfter = predictMeshThicknessResampled5ms(
            task.workpiece, res.trajectory,
            task.options.sprayDirectionLocal, task.options.tcpOffsetDirectionLocal,
            task.options.sprayPointOffsetMeters, task.options.powderFeedDirectionLocal);

        std::vector<std::size_t> centerlineVertices;
        for (std::size_t v = 0; v < task.workpiece.samples.size(); ++v)
        {
            const auto& pos = task.workpiece.samples[v].position;
            if (std::abs(pos.y()) < 1.0e-6 && std::abs(pos.x()) <= 0.085)
                centerlineVertices.push_back(v);
        }
        require(centerlineVertices.size() >= 20, "Centerline vertices missing.");

        const StripStats sBefore = computeStripStats(meshBefore, centerlineVertices);
        const StripStats sAfter = computeStripStats(meshAfter, centerlineVertices);

        std::cout << std::fixed << std::setprecision(2)
                  << "[Case 1: Flat Plate + 35deg Tilt & +25mm Standoff (5ms Resampled Mesh)]\n"
                  << "  Before (const 500 mm/s): min=" << sBefore.minUm << " um, max=" << sBefore.maxUm
                  << " um, range=" << sBefore.rangeUm << " um, CV=" << sBefore.cvPercent << "%\n"
                  << "  After  (opt   " << (res.diagnostics.minAssignedSpeedMetersPerSecond * 1000.0)
                  << ".." << (res.diagnostics.maxAssignedSpeedMetersPerSecond * 1000.0)
                  << " mm/s): min=" << sAfter.minUm << " um, max=" << sAfter.maxUm
                  << " um, range=" << sAfter.rangeUm << " um, CV=" << sAfter.cvPercent << "%\n";

        require(sAfter.cvPercent < 3.0 && sAfter.cvPercent < 0.25 * sBefore.cvPercent,
            "Case 1: 5ms resampled mesh CV did not drop as expected.");
        require(sAfter.rangeUm < 0.30 * sBefore.rangeUm,
            "Case 1: 5ms resampled mesh thickness range did not drop by >70%.");
    }

    // Case 2: Curved cylindrical arch mesh + curved pass with tilt & standoff perturbation.
    void testCurvedCylinderPassVerification()
    {
        using namespace sprayoptimization;

        PassSpeedOptimizationTask task;
        task.options.enableMultiPassSurfaceFluxOptimization = false; // Legacy centerline contract.
        task.workpiece = makeCylindricalArchMesh(0.20, 0.12, 0.35, 48, 20);
        task.options.sprayDirectionLocal = -Eigen::Vector3d::UnitZ();
        task.options.tcpOffsetDirectionLocal = Eigen::Vector3d::UnitZ();
        task.options.sprayPointOffsetMeters = 0.110;
        task.options.powderFeedDirectionLocal = Eigen::Vector3d::UnitX();
        task.options.referenceSpeedMetersPerSecond = 0.45;
        task.options.minSpeedMetersPerSecond = 0.15;
        task.options.maxSpeedMetersPerSecond = 0.65;
        task.options.maxAccelerationMetersPerSecondSquared = 3.5;

        // Sweep across the curved arch along theta at x = 0..0.18 m? Let's sweep along the crown (theta = 0)
        // AND curve along theta simultaneously while adding a collision-avoidance tilt perturbation!
        spraytrajectory::SpraySegment seg;
        seg.sprayEnabled = true;
        const int numPts = 21;
        double t = 0.0;
        for (int i = 0; i < numPts; ++i)
        {
            const double alpha = static_cast<double>(i) / static_cast<double>(numPts - 1);
            const double x = -0.10 + 0.20 * alpha;
            const double surfTheta = 0.12 * std::sin(2.0 * kPi * alpha);
            const Eigen::Vector3d surfPt(
                x,
                0.20 * std::sin(surfTheta),
                0.20 * (std::cos(surfTheta) - 1.0));
            const Eigen::Vector3d surfNormal(0.0, std::sin(surfTheta), std::cos(surfTheta));

            // Collision avoidance perturbation in the second half: 30 deg extra roll + 20 mm extra distance
            const double perturb = alpha > 0.35 && alpha < 0.85
                ? std::sin((alpha - 0.35) / 0.50 * kPi)
                : 0.0;
            const double extraTilt = (30.0 * kPi / 180.0) * perturb;
            const double standoff = 0.115 + 0.020 * perturb;

            const Eigen::Matrix3d baseRot =
                Eigen::AngleAxisd(-surfTheta + extraTilt, Eigen::Vector3d::UnitX()).toRotationMatrix();
            const Eigen::Vector3d jetDir = baseRot * (-Eigen::Vector3d::UnitZ());
            const Eigen::Vector3d desiredTcp = surfPt - jetDir * standoff;

            spraytrajectory::SprayPathPoint pt;
            pt.sprayEnabled = true;
            pt.velocity = 0.45;
            pt.tcpPose = Eigen::Isometry3d::Identity();
            pt.tcpPose.linear() = baseRot;
            pt.tcpPose.translation() = desiredTcp - baseRot * (0.110 * Eigen::Vector3d::UnitZ());
            if (i > 0)
                t += (pt.tcpPose.translation() - seg.points.back().tcpPose.translation()).norm() / pt.velocity;
            pt.time = t;
            seg.points.push_back(pt);
        }
        task.initialTrajectory.segments.push_back(seg);

        const PassSpeedOptimizationResult res = SprayTrajectoryOptimizer::optimizePassSpeeds(task);
        require(res.success && res.passes.size() == 1, "Case 2 curved cylinder optimization failed.");

        std::cout << std::fixed << std::setprecision(2)
                  << "[Case 2: Curved Cylindrical Arch + 30deg Perturbation]\n"
                  << "  Before: min=" << (res.overallBeforeMetrics.minThicknessMeters * 1e6)
                  << " um, max=" << (res.overallBeforeMetrics.maxThicknessMeters * 1e6)
                  << " um, CV=" << (res.overallBeforeMetrics.coefficientOfVariation * 100.0) << "%\n"
                  << "  After : min=" << (res.overallAfterMetrics.minThicknessMeters * 1e6)
                  << " um, max=" << (res.overallAfterMetrics.maxThicknessMeters * 1e6)
                  << " um, CV=" << (res.overallAfterMetrics.coefficientOfVariation * 100.0) << "%\n";

        require(res.overallAfterMetrics.coefficientOfVariation < 0.03
            && res.overallAfterMetrics.coefficientOfVariation < 0.25 * res.overallBeforeMetrics.coefficientOfVariation,
            "Case 2 curved arch CV did not drop below 3%.");
    }

    // Case 3: End-to-end FANUC .LS 3-pass serpentine program -> loadFile -> optimizePassSpeeds
    // -> updateFanucLsSpeeds -> re-import updated .LS -> 5 ms resampled 3-pass mesh verification!
    void testThreePassFanucLsEndToEndRoundTrip()
    {
        using namespace sprayoptimization;

        const sprayworkpiece::WorkpieceModel plate = makeFlatPlateMesh(0.14, 0.08, 56, 32);

        // Generate a realistic 3-pass FANUC .LS program (y = -20 mm, 0 mm, +20 mm):
        // - Pass 0 (y = -20 mm): nominal perpendicular (W=0, P=0, R=0, Z=0 -> TCP at Z=110 mm)
        // - Pass 1 (y =   0 mm): middle segments tilted W=32 deg + lifted Z=+18 mm (collision avoidance!)
        // - Pass 2 (y = +20 mm): entire pass pulled further away Z=+22 mm
        std::ostringstream mn;
        std::ostringstream pos;
        mn.imbue(std::locale::classic());
        pos.imbue(std::locale::classic());
        pos << std::fixed << std::setprecision(3);

        mn << "/PROG  SIMPLE3PASS\n/ATTR\n/MN\n"
           << "   1:  UFRAME_NUM=1 ;\n"
           << "   2:  UTOOL_NUM=1 ;\n";

        int lineNo = 3;
        int ptId = 1;
        const double passY[3] = { -20.0, 0.0, 20.0 };
        for (int p = 0; p < 3; ++p)
        {
            const int nPts = 11;
            for (int k = 0; k < nPts; ++k)
            {
                const double alpha = static_cast<double>(k) / static_cast<double>(nPts - 1);
                const double xMm = (p % 2 == 0)
                    ? (-100.0 + 200.0 * alpha)
                    : (100.0 - 200.0 * alpha);
                double yMm = passY[p];
                double zMm = 0.0;
                double wDeg = 0.0;

                if (p == 1 && alpha > 0.2 && alpha < 0.8)
                {
                    const double s = std::sin((alpha - 0.2) / 0.6 * kPi);
                    wDeg = 32.0 * s;
                    const double wRad = wDeg * kPi / 180.0;
                    const double standoffMm = 110.0 + 18.0 * s;
                    const Eigen::Matrix3d rot =
                        Eigen::AngleAxisd(wRad, Eigen::Vector3d::UnitX()).toRotationMatrix();
                    const Eigen::Vector3d jet = rot * (-Eigen::Vector3d::UnitZ());
                    const Eigen::Vector3d tcpMm = Eigen::Vector3d(xMm, passY[p], 0.0) - jet * standoffMm;
                    const Eigen::Vector3d sprayMm = tcpMm - rot * Eigen::Vector3d(0.0, 0.0, 110.0);
                    yMm = sprayMm.y();
                    zMm = sprayMm.z();
                }
                else if (p == 2)
                {
                    zMm = 22.0; // Standoff increased from 110 mm to 132 mm across the entire 3rd pass
                }

                mn << std::setw(4) << lineNo++ << ":L P[" << ptId << "] 500mm/sec CNT100 ACC100 ;\n";
                pos << "P[" << ptId << "]{\n"
                    << "   GP1:\n"
                    << "\tUF : 1, UT : 1,\tCONFIG : 'N U T, 0, 0, 0',\n"
                    << "\tX = " << xMm << " mm, Y = " << yMm << " mm, Z = " << zMm << " mm,\n"
                    << "\tW = " << wDeg << " deg, P = 0.000 deg, R = 0.000 deg\n"
                    << "};\n";
                ++ptId;
            }
        }
        const std::string lsSource = mn.str() + "/POS\n" + pos.str() + "/END\n";

        const std::filesystem::path tmpDir = std::filesystem::temp_directory_path();
        const std::filesystem::path srcLsPath = tmpDir / "rws_speed_opt_test_in.ls";
        const std::filesystem::path optLsPath = tmpDir / "rws_speed_opt_test_out.ls";
        {
            std::ofstream out(srcLsPath, std::ios::binary | std::ios::trunc);
            out << lsSource;
        }

        // Named gun I/O changes the interval following the current position.
        {
            std::string gatedLs = lsSource;
            const auto beforeSecond = gatedLs.find('\n',gatedLs.find(":L P[1]")) + 1;
            gatedLs.insert(beforeSecond,"  50: DO[3:SPRAY]=OFF ;\n");
            const auto beforeThird = gatedLs.find('\n',gatedLs.find(":L P[2]")) + 1;
            gatedLs.insert(beforeThird,"  51: DO[3:SPRAY]=ON ;\n");
            { std::ofstream f(optLsPath,std::ios::binary); f << gatedLs; }
            const auto gated = spraytrajectory::SprayTrajectoryIo::loadFile(optLsPath);
            require(gated.success && !gated.trajectory.segments[0].points[0].sprayEnabled &&
                gated.trajectory.segments[0].points[0].pointType == spraytrajectory::SprayPathPointType::AirMove &&
                gated.trajectory.segments[0].points[1].sprayEnabled, "Imported LS gun transition was lost.");
        }
        const auto loadedBefore = spraytrajectory::SprayTrajectoryIo::loadFile(srcLsPath);
        require(loadedBefore.success, "Failed to load generated 3-pass .LS program.");

        PassSpeedOptimizationTask task;
        task.options.enableMultiPassSurfaceFluxOptimization = false; // Legacy centerline contract.
        task.workpiece = plate;
        task.initialTrajectory = loadedBefore.trajectory;
        task.options.sprayDirectionLocal = -Eigen::Vector3d::UnitZ();
        task.options.tcpOffsetDirectionLocal = Eigen::Vector3d::UnitZ();
        task.options.sprayPointOffsetMeters = 0.110;
        task.options.powderFeedDirectionLocal = Eigen::Vector3d::UnitX();
        task.options.referenceSpeedMetersPerSecond = 0.50;
        task.options.minSpeedMetersPerSecond = 0.15;
        task.options.maxSpeedMetersPerSecond = 0.70;
        task.options.maxAccelerationMetersPerSecondSquared = 4.0;

        const PassSpeedOptimizationResult optRes = SprayTrajectoryOptimizer::optimizePassSpeeds(task);
        require(optRes.success && optRes.passes.size() == 3,
            "Expected 3 active spray passes in 3-pass .LS program, got " + std::to_string(optRes.passes.size()));

        auto fluxTask = task;
        fluxTask.options.enableMultiPassSurfaceFluxOptimization = true;
        fluxTask.options.speedOverrideRatio = 0.73;
        fluxTask.options.selectedPassIndex = 1;
        const auto locked = SprayTrajectoryOptimizer::optimizePassSpeeds(fluxTask);
        require(locked.success && locked.passes.size() == 1 && locked.diagnostics.detectedPassCount == 3,
            "Selected-pass optimization lost neighboring surface tracks.");
        require(locked.diagnostics.nominalTrackSpacingMeters == locked.diagnostics.detectedNominalSpacingMeters,
            "Automatic nominal spacing did not use the measured median.");
        std::string lockedLs;
        require(SprayTrajectoryOptimizer::updateFanucLsSpeeds(lsSource,locked.trajectory,lockedLs),
            "Integer speed export with ACC100 failed.");
        require(lockedLs.substr(lockedLs.find("/POS")) == lsSource.substr(lsSource.find("/POS")),
            "Locked export changed the bytes in /POS.");
        require(lockedLs.find(":J P[1] 10% CNT100 ACC100 ;") != std::string::npos,
            "Joint entry did not preserve CNT and ACC");
        {
            std::ofstream out(optLsPath, std::ios::binary);
            out << lockedLs;
        }
        const auto reread = spraytrajectory::SprayTrajectoryIo::loadFile(optLsPath);
        require(reread.success, "Could not reload locked LS.");
        const auto roundtrip = reread.trajectory.flattenedPoints();
        const auto& selected = locked.passes.front();
        for (size_t k = 0; k < selected.lockedPointIndices.size(); ++k) {
            const size_t j = selected.lockedPointIndices[k];
            const double length = (roundtrip[j].tcpPose.translation()-roundtrip[j-1].tcpPose.translation()).norm();
            require(int(std::ceil(length / (0.008 * 0.73 * roundtrip[j].velocity))) == selected.lockedSegmentTicks[k],
                "Reimported integer command lost the ITP lock at 73% override.");
        }
        auto stop = roundtrip[1];
        require(spraytrajectory::fanucCntGapTicks(stop,false,72,20) == 0,
            "Explicit LS CNT100 was overridden.");
        stop.hasExplicitCntValue = false;
        require(spraytrajectory::fanucCntGapTicks(stop,false,72,20) == 40,
            "Missing CNT did not use the configured default.");
        stop.isFineTermination = true;
        require(spraytrajectory::fanucCntGapTicks(stop,false,72) == 72, "FINE must insert 72 zeros.");

        std::string updatedLs;
        std::string lsErr;
        require(SprayTrajectoryOptimizer::updateFanucLsSpeeds(lsSource, optRes.trajectory, updatedLs, &lsErr),
            "Failed to write updated .LS speeds: " + lsErr);
        {
            std::ofstream out(optLsPath, std::ios::binary | std::ios::trunc);
            out << updatedLs;
        }

        require(updatedLs.substr(updatedLs.find("/POS")) == lsSource.substr(lsSource.find("/POS")),
            "FANUC /POS or CONFIG changed.");

        // Re-import the exported .LS file from disk using production SprayTrajectoryIo!
        const auto loadedAfter = spraytrajectory::SprayTrajectoryIo::loadFile(optLsPath);
        require(loadedAfter.success, "Failed to re-import optimized .LS file.");

        const auto meshBefore = predictMeshThicknessResampled5ms(
            plate, loadedBefore.trajectory,
            task.options.sprayDirectionLocal, task.options.tcpOffsetDirectionLocal,
            task.options.sprayPointOffsetMeters, task.options.powderFeedDirectionLocal);
        const auto meshAfter = predictMeshThicknessResampled5ms(
            plate, loadedAfter.trajectory,
            task.options.sprayDirectionLocal, task.options.tcpOffsetDirectionLocal,
            task.options.sprayPointOffsetMeters, task.options.powderFeedDirectionLocal);

        std::vector<std::size_t> passCenterVertices;
        for (std::size_t v = 0; v < plate.samples.size(); ++v)
        {
            const auto& pos = plate.samples[v].position;
            const bool onPassLine = std::abs(pos.y() + 0.020) < 1.0e-5
                || std::abs(pos.y()) < 1.0e-5
                || std::abs(pos.y() - 0.020) < 1.0e-5;
            if (onPassLine && std::abs(pos.x()) <= 0.075)
                passCenterVertices.push_back(v);
        }
        require(passCenterVertices.size() >= 60, "3-pass centerline vertices missing.");

        const StripStats sBefore = computeStripStats(meshBefore, passCenterVertices);
        const StripStats sAfter = computeStripStats(meshAfter, passCenterVertices);

        std::cout << std::fixed << std::setprecision(2)
                  << "[Case 3: 3-Pass FANUC .LS Round-Trip (.LS -> Optimize -> Export .LS -> Re-import -> 5ms Mesh)]\n"
                  << "  Before (const 500 mm/s .LS): min=" << sBefore.minUm << " um, max=" << sBefore.maxUm
                  << " um, range=" << sBefore.rangeUm << " um, CV=" << sBefore.cvPercent << "%\n"
                  << "  After  (re-imported opt .LS): min=" << sAfter.minUm << " um, max=" << sAfter.maxUm
                  << " um, range=" << sAfter.rangeUm << " um, CV=" << sAfter.cvPercent << "%\n";

        std::error_code ec;
        std::filesystem::remove(srcLsPath, ec);
        std::filesystem::remove(optLsPath, ec);

        require(sAfter.cvPercent < 3.5 && sAfter.cvPercent < 0.30 * sBefore.cvPercent,
            "Case 3: Re-imported 3-pass .LS CV did not drop as expected.");
        require(sAfter.rangeUm < 0.35 * sBefore.rangeUm,
            "Case 3: Re-imported 3-pass .LS thickness range did not drop by >65%.");
    }
    void testMultiPassSurfaceFlux()
    {
        using namespace sprayoptimization;
        constexpr int passCount = 11;
        constexpr double radius = 0.40, halfLength = 0.60;
        constexpr int moves = 20;
        PassSpeedOptimizationTask task;
        task.workpiece = makeCylindricalArchMesh(radius, 0.85, 0.13, 100, 64);
        task.options.sprayPointOffsetMeters = 0.12;
        task.options.maxSpeedMetersPerSecond = 0.85;
        task.options.nominalTrackSpacingMeters = 0.007;
        const auto pointAt = [&](int p, double x, bool spraying) {
            const double bend = 0.5 + 0.5*std::cos(kPi * std::clamp(x / halfLength,-1.0,1.0));
            const double theta = (p - 5) * (0.007 - 0.0024*bend) / radius;
            const double distance = 0.120 + 0.035*bend;
            const double tilt = 26.0*kPi/180 * bend;
            const Eigen::Vector3d hit(x, radius*std::sin(theta), radius*(std::cos(theta)-1));
            spraytrajectory::SprayPathPoint point;
            point.tcpPose.linear() = Eigen::AngleAxisd(-theta + tilt,Eigen::Vector3d::UnitX()).toRotationMatrix();
            point.tcpPose.translation() = hit + point.tcpPose.linear().col(2) * (distance - 0.120);
            point.sprayEnabled = spraying;
            point.pointType = spraying ? spraytrajectory::SprayPathPointType::Regular :
                spraytrajectory::SprayPathPointType::AirMove;
            point.velocity = task.options.referenceSpeedMetersPerSecond;
            return point;
        };
        auto& points = task.initialTrajectory.segments.emplace_back().points;
        for (int p = 0; p < passCount; ++p) {
            const double direction = p % 2 ? -1 : 1;
            points.push_back(pointAt(p,-direction*(halfLength+0.19),false));
            for (int j = 0; j <= moves; ++j)
                points.push_back(pointAt(p,direction*(2.0*j/moves-1)*halfLength,j < moves));
            points.push_back(pointAt(p,direction*(halfLength+0.19),false));
        }
        for (size_t i = 0; i < points.size(); ++i) {
            if (i) points[i].time = points[i-1].time +
                (points[i].tcpPose.translation()-points[i-1].tcpPose.translation()).norm()/points[i].velocity;
            auto& base = task.initialTrajectory.baseCartesianTrajectory.points.emplace_back();
            base.time = points[i].time;
            base.tcpPose = points[i].tcpPose;
            base.linearSpeed = points[i].velocity;
        }
        const auto result = SprayTrajectoryOptimizer::optimizePassSpeeds(task);
        require(result.success, result.warnings.empty() ? "Method 2b failed." : result.warnings.front());
        require(result.passes.size() == passCount, "Wrong number of curved passes.");
        const auto& edited = result.trajectory.segments.front().points;
        require(edited.size() == points.size(), "Sparse TCP count changed.");
        for (size_t i = 0; i < points.size(); ++i) {
            require(edited[i].tcpPose.matrix() == points[i].tcpPose.matrix(), "TCP pose changed.");
            require(result.trajectory.baseCartesianTrajectory.points[i].linearSpeed == edited[i].velocity,
                "Base Cartesian command differs.");
        }
        for (const auto& pass : result.passes) {
            require(pass.lockedPointIndices.size() == moves+2, "A lead move was omitted.");
            for (size_t j = 0; j < pass.lockedSegmentTicks.size(); ++j) {
                const size_t i = pass.lockedPointIndices[j];
                const double d = (points[i].tcpPose.translation()-points[i-1].tcpPose.translation()).norm();
                const double mm = std::round(1000*edited[i].velocity);
                require(mm*0.001 == edited[i].velocity &&
                    int(std::ceil(d/(0.008*(mm*0.001)))) == pass.lockedSegmentTicks[j], "ITP lock failed.");
            }
        }
        // Surface grid spans the inner seven tracks and all spacing/tilt regimes.
        sprayworkpiece::WorkpieceModel interior;
        for (int ix = -28; ix <= 28; ++ix) {
            for (int iy = -15; iy <= 15; ++iy) {
                const double theta = iy*0.001/radius;
                sprayworkpiece::SurfaceSample v;
                v.position = {ix*0.02,radius*std::sin(theta),radius*(std::cos(theta)-1)};
                v.normal = {0,std::sin(theta),std::cos(theta)};
                interior.samples.push_back(v);
            }
        }
        std::vector<size_t> indices(interior.samples.size());
        std::iota(indices.begin(),indices.end(),size_t(0));
        const auto verify = [&](const spraytrajectory::SprayTrajectory& traj) {
            const auto& o = task.options;
            return computeStripStats(predictMeshThicknessResampled5ms(interior,traj,
                o.sprayDirectionLocal,o.tcpOffsetDirectionLocal,o.sprayPointOffsetMeters,
                o.powderFeedDirectionLocal,task.process,task.deposition,task.history,0.004,true),indices);
        };
        const auto before = verify(task.initialTrajectory);
        const auto after = verify(result.trajectory);
        task.options.enableMultiPassSurfaceFluxOptimization = false;
        const auto legacy = SprayTrajectoryOptimizer::optimizePassSpeeds(task);
        require(legacy.success, "Legacy comparison failed.");
        const auto peak = verify(legacy.trajectory);
        const auto& diag = result.diagnostics;
        double length = 0;
        for (auto& p : result.passes) length += p.passLengthMeters;
        const double meanSpeed = length/diag.afterSpraySeconds;
        const double spacing = SprayTrajectoryOptimizer::computeOptimalTrackSpacingMeters(0.12);
        std::cout << std::fixed << std::setprecision(3)
            << "[Method 2b / 11 curved passes] sparse points=" << points.size()
            << ", mesh probes=" << indices.size() << ", spacing=" << diag.detectedNominalSpacingMeters*1000
            << " mm, theoretical spacing=" << spacing*1000 << " mm"
            << ", Gaussian mesh CV: constant=" << before.cvPercent << "%, peak=" << peak.cvPercent
            << "%, optimized=" << after.cvPercent << "%, mean speed=" << meanSpeed*1000 << " mm/s"
            << ", spray time=" << diag.beforeSpraySeconds << " -> " << diag.afterSpraySeconds
            << " s, ITP ticks=" << diag.beforeMotionTicks << " -> " << diag.afterMotionTicks
            << ", target=" << result.targetThicknessMeters*1e6 << " um, command="
            << diag.minAssignedSpeedMetersPerSecond*1000 << ".." << diag.maxAssignedSpeedMetersPerSecond*1000
            << " mm/s, solve=" << diag.kernelSolveMilliseconds/passCount << " ms/pass, total="
            << diag.elapsedMilliseconds << " ms\n";
        require(spacing > 0.0065 && spacing < 0.0073, "Unexpected theoretical track spacing.");
        require(diag.detectedNominalSpacingMeters > 0.0046 && diag.detectedNominalSpacingMeters < 0.007,
            "Measured strip spacing outside fixture range.");
        require(after.cvPercent < 2 && after.cvPercent < 0.5*peak.cvPercent && after.cvPercent < 0.5*before.cvPercent,
            "Independent filtered Gaussian mesh did not meet CV target.");
        require(std::abs(meanSpeed / task.options.referenceSpeedMetersPerSecond - 1) < 0.20,
            "Mean spray speed departed from the reference.");
    }

}

int main()
{
    try
    {
        testFlatPlateSinglePassResampledVerification();
        testCurvedCylinderPassVerification();
        testThreePassFanucLsEndToEndRoundTrip();
        testMultiPassSurfaceFlux();
        std::cout << "All practical model/trajectory speed optimization tests passed.\n";
        return 0;
    }
    catch (const std::exception& ex)
    {
        std::cerr << "PassSpeedOptimizationTest failed: " << ex.what() << '\n';
        return 1;
    }
}
