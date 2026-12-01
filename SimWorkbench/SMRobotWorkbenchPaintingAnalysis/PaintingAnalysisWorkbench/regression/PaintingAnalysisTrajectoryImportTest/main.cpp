#include <SprayTrajectoryCore/SprayTrajectoryIo.h>
#include "CoatingSpeedExport.h"
#include <QJsonArray>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace
{
    using spraytrajectory::SprayTrajectoryIo;
    using spraytrajectory::SprayTrajectoryLoadOptions;
    using spraytrajectory::SprayTrajectoryLoadResult;

    void require(bool condition, const char* message)
    {
        if(!condition) {
            throw std::runtime_error(message);
        }
    }

    struct Fixtures
    {
        std::filesystem::path directory = std::filesystem::temp_directory_path() /
            ("rws-coating-import-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));

        Fixtures() { std::filesystem::create_directory(directory); }
        ~Fixtures()
        {
            std::error_code ignored;
            std::filesystem::remove_all(directory, ignored);
        }

        SprayTrajectoryLoadResult load(
            const char* filename, const std::string& source, const SprayTrajectoryLoadOptions& options = {}) const
        {
            const auto path = directory / filename;
            std::ofstream file(path, std::ios::binary);
            file << source;
            file.close();
            require(static_cast<bool>(file), "Could not write fixture.");
            return SprayTrajectoryIo::loadFile(path, options);
        }
    };

    void checkProgram(const SprayTrajectoryLoadResult& result)
    {
        if(!result.success && !result.warnings.empty()) {
            throw std::runtime_error(result.warnings.front());
        }
        const auto points = result.trajectory.flattenedPoints();
        require(result.success && points.size() == 3, "Expected 3 robot program targets.");
        require(!result.warnings.empty(), "Estimated timing must be reported.");
        require(points[0].tcpPose.translation().isApprox(Eigen::Vector3d(0.1, 0.2, 0.3)),
                "Position units or motion instruction order are wrong.");
        require(points[1].tcpPose.translation().isApprox(Eigen::Vector3d(0.3, 0.2, 0.3)),
                "Second target is wrong.");
        require((points[1].tcpPose.linear() * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d::UnitY()),
                "Orientation convention is wrong.");
        require(std::abs(points[1].time - 1.0) < 1e-9 && std::abs(points[1].velocity - 0.2) < 1e-9,
                "Program speed was not used to estimate elapsed time.");
        require(points[2].tcpPose.isApprox(points[0].tcpPose) && points[2].time > points[1].time,
                "A repeated target must be imported in program order.");
        require(points[1].sprayEnabled && points[1].processId == "paper_gaussian",
                "Targets must be available to the spray prediction sampler.");
        const auto sampled = spraytrajectory::SprayTrajectorySampler::sample(result.trajectory, 0.005);
        require(sampled.size() == 401 && std::abs(sampled[100].time - 0.5) < 1e-9 &&
                sampled[100].tcpPose.translation().isApprox(Eigen::Vector3d(0.2, 0.2, 0.3)) &&
                sampled.back().time == points.back().time,
                "Untimed programs must resample at 5 ms using their programmed travel speeds.");
    }
}

int main()
{
    try {
        const Fixtures fixtures;
        const std::string fanuc = R"(/PROG TEST
/MN
   1: UFRAME_NUM=2 ;
   2: J P[2] 10% CNT100 ;
   3: L P[1] 200mm/sec CNT45 ACC70 ;
   4: S P[2] 200mm/sec FINE ;
/POS
P[1]{
   GP1:
   UF : 2, UT : 1, CONFIG : 'N U T, 0, 0, 0',
   X = 300 mm, Y = 200 mm, Z = 300 mm,
   W = 0 deg, P = 0 deg, R = 90 deg
};
P[2]{
   GP1:
   UF : 2, UT : 1, CONFIG : 'N U T, 0, 0, 0',
   X = 100 mm, Y = 200 mm, Z = 300 mm,
   W = 0 deg, P = 0 deg, R = 0 deg
};
/END
)";
        const std::string rapid = R"(MODULE Test
    CONST robtarget p1:=[[300,200,300],[0.70710678,0,0,0.70710678],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST robtarget p2:=[[100,200,300],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST speeddata vCoat := [200,100,5000,1000];
    PROC main()
        MoveJ P2,v100,fine,tool0;
        ! MoveL p2,v100,z1,tool0;
        MoveL p1,vCoat,z10,tool0\WObj:=wobj0;
        MoveL p2,v200,fine,tool0;
    ENDPROC
ENDMODULE
)";
        SprayTrajectoryLoadOptions meters;
        meters.lengthScaleToMeters = 1.0;
        meters.velocityScaleToMetersPerSecond = 1.0;
        const auto fanucResult = fixtures.load("program.LS", fanuc, meters);
        checkProgram(fanucResult);
        const auto fanucPoints = fanucResult.trajectory.flattenedPoints();
        require(fanucPoints[0].isJointMove && fanucPoints[0].cntValue == 100
                    && fanucPoints[0].accPercent == 100, "J, CNT and default ACC must survive import.");
        require(!fanucPoints[1].isJointMove && fanucPoints[1].cntValue == 45
                    && fanucPoints[1].accPercent == 70, "L, CNT and ACC must survive import.");
        require(fanucPoints[2].isFineTermination && fanucPoints[2].cntValue == 0,
                "FINE must survive import.");
        checkProgram(fixtures.load("program.MOD", rapid, meters));
        checkProgram(fixtures.load("fanuc.ls.mod", "\xEF\xBB\xBF" + fanuc));
        checkProgram(fixtures.load("rapid.LS.MOD", rapid));

        auto longRapid = rapid;
        std::string moves;
        for(int i = 0; i < 3000; ++i) {
            moves += "        MoveL p1,v200,z10,tool0;\n";
        }
        longRapid.insert(longRapid.find("    ENDPROC"), moves);
        const auto longResult = fixtures.load("long.mod", longRapid);
        require(longResult.success && longResult.trajectory.flattenedPoints().size() == 3003,
                "Multi-thousand-point programs must retain all motion targets.");

        const auto badFanuc = fixtures.load("bad.ls", "/MN\n1: L P[1] 200mm/sec FINE;\n/POS\n/END\n");
        require(!badFanuc.success && badFanuc.trajectory.empty() && !badFanuc.warnings.empty(),
                "Unresolved FANUC targets must fail explicitly.");
        auto badRapidText = rapid;
        badRapidText.replace(badRapidText.find("MoveL p1"), 8, "MoveL p3");
        const auto badRapid = fixtures.load("bad.mod", badRapidText);
        require(!badRapid.success && badRapid.trajectory.empty() && !badRapid.warnings.empty(),
                "Malformed RAPID programs must fail without leaving a partial trajectory.");

        const std::string pointText = "1 2 3 1 0 0 0 0.2 0 0 0 1\n";
        const auto paq = fixtures.load("existing.paq", pointText, meters);
        const auto txt = fixtures.load("existing.txt", pointText);
        require(paq.success && txt.success, "PAQ and TXT imports must continue to work.");
        require(paq.trajectory.flattenedPoints().front().tcpPose.translation().isApprox(Eigen::Vector3d(1, 2, 3)),
                "PAQ must use the chosen unit scale.");
        require(txt.trajectory.flattenedPoints().front().tcpPose.translation().isApprox(Eigen::Vector3d(0.001, 0.002, 0.003)),
                "TXT must use the chosen unit scale.");

        auto optimized = fixtures.load("part.paq.txt",
            "100 200 300 1 0 0 0 100 15 0 1 85\n300 200 300 0.5 0.5 -0.5 0.5 200 25 1 2 82\n").trajectory;
        const auto localPoints = optimized.flattenedPoints();
        require(localPoints.size() == 2, "PAQ fixture did not load.");
        Eigen::Isometry3d worldFromFile = Eigen::Isometry3d::Identity();
        worldFromFile.translate(Eigen::Vector3d(0.8, -0.2, 1.1));
        worldFromFile.rotate(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()));
        for(auto& p : optimized.segments.front().points) p.tcpPose = worldFromFile * p.tcpPose;
        optimized.segments.front().points.back().velocity = 0.137;
        optimized.segments.front().points.back().time = 1.46;
        for(const auto* format : {"paq", "mod", "ls"}) {
            const auto bytes = robot_qt_viewer::coatingSpeedTrajectoryContent(optimized, format,
                "part speed opt", worldFromFile.inverse(), {}, 0.1);
            const auto filename = std::string("optimized.") + (std::string(format) == "paq" ? "paq.txt" : format);
            const auto loaded = fixtures.load(filename.c_str(), bytes.toStdString());
            require(loaded.success, "Generated speed result could not be imported.");
            const auto read = loaded.trajectory.flattenedPoints();
            require(read.size() == localPoints.size() && read[0].tcpPose.isApprox(localPoints[0].tcpPose, 1e-9) &&
                    read[1].tcpPose.isApprox(localPoints[1].tcpPose, 1e-9), "Export changed pose, frame or order.");
            if(std::string(format) == "ls")
                require(bytes.contains("J P[1] 10%") && read[0].isJointMove, "LS entry must use joint speed");
            else
                require(std::abs(read[0].velocity - 0.1) < 1e-9, "Entry speed data lost");
            if(std::string(format) == "mod") require(bytes.contains("MoveJ p1,"), "RAPID entry must use joint motion");
            require(std::abs(read[1].velocity - 0.137) < 1e-9,
                    "Optimized arrival speed was lost.");
            if(std::string(format) == "paq") {
                require(read[0].sourcePointRole == 1 && read[1].sourcePointRole == 2 &&
                    std::abs(read[1].time - 1.46) < 1e-9 && std::abs(read[1].acceleration - 0.025) < 1e-9 &&
                    std::abs(read[1].targetDistance - 0.082) < 1e-9, "PAQ process or timing columns changed.");
            }
        }
        QJsonObject projectPoint{{"position_m", QJsonArray{1, 2, 3}},
            {"quaternion_xyzw", QJsonArray{0, 0, 0, 1}}, {"point_type", 1},
            {"source", QJsonObject{{"speed_mm_s", 500}, {"configuration", "F D B, 1, 0, -1"},
                                   {"user_frame", 4}, {"tool_number", 3}}}};
        const QJsonObject project{{"points", QJsonArray{projectPoint, projectPoint}}};
        const auto projectLs = robot_qt_viewer::coatingSpeedTrajectoryContent(optimized, "ls", "PROJECT",
            worldFromFile.inverse(), project, 0.1);
        require(projectLs.contains("UF : 4, UT : 3") && projectLs.contains("F D B, 1, 0, -1") &&
                projectLs.contains("X = 1000 mm") && projectLs.contains("137mm/sec"),
                "Project export lost its source frame, controller metadata or optimized speed.");
        return 0;
    } catch(const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
