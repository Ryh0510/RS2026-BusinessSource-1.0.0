#include <SprayTrajectoryCore/SprayTrajectoryIo.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iterator>
#include <locale>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace spraytrajectory
{
    namespace
    {
        constexpr double kMillimetersToMeters = 0.001;
        constexpr double kDefaultJointSpeedMmPerSecond = 50.0;
        constexpr double kRadiansPerDegree = 3.14159265358979323846 / 180.0;
        const std::string kNumber = R"([-+]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[Ee][-+]?[0-9]+)?)";
        const std::string kIdentifier = R"([A-Za-z_][A-Za-z_0-9]*)";

        std::string lower(std::string text)
        {
            std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
                return static_cast<char>(std::tolower(c));
            });
            return text;
        }

        double number(const std::string& text)
        {
            std::istringstream input(text);
            input.imbue(std::locale::classic());
            double value = 0.0;
            if(!(input >> value) || !input.eof() || !std::isfinite(value)) {
                throw std::runtime_error("Invalid robot program number: " + text);
            }
            return value;
        }

        void appendTarget(SpraySegment& segment, const Eigen::Isometry3d& pose,
                          double speedMmPerSecond)
        {
            SprayPathPoint point;
            point.tcpPose = pose;
            point.processId = segment.processId;
            point.sprayEnabled = true;
            point.velocity = speedMmPerSecond * kMillimetersToMeters;
            if(!pose.matrix().allFinite() || !std::isfinite(point.velocity) || point.velocity <= 0.0) {
                throw std::runtime_error("Invalid robot program pose or speed.");
            }
            if(!segment.points.empty()) {
                const auto& previous = segment.points.back();
                const double distance = (pose.translation() - previous.tcpPose.translation()).norm();
                point.time = previous.time + std::max(0.001, distance / point.velocity);
                if(!std::isfinite(point.time)) {
                    throw std::runtime_error("Invalid estimated robot program time.");
                }
            }
            segment.points.push_back(std::move(point));
        }

        std::string fanucSection(const std::string& text, const char* first, const char* last)
        {
            const auto begin = text.find(first);
            const auto end = begin == std::string::npos ? begin : text.find(last, begin + 1);
            if(end == std::string::npos) {
                throw std::runtime_error("FANUC LS requires /MN, /POS and /END sections.");
            }
            return text.substr(begin + std::char_traits<char>::length(first),
                               end - begin - std::char_traits<char>::length(first));
        }

        void loadFanuc(const std::string& text, SpraySegment& segment, int sprayOutput)
        {
            const auto positions = fanucSection(text, "\n/POS", "\n/END");
            const auto motions = fanucSection(text, "\n/MN", "\n/POS");
            static const std::regex target(R"(P\[\s*([0-9]+)\s*\]\s*\{([^}]*)\})", std::regex::icase);
            static const std::regex group(R"(\bGP([0-9]+)\s*:)", std::regex::icase);
            static const std::regex components(
                R"(\bX\s*=\s*()" + kNumber + R"()\s*mm\s*,\s*Y\s*=\s*()" + kNumber +
                R"()\s*mm\s*,\s*Z\s*=\s*()" + kNumber + R"()\s*mm\s*,\s*W\s*=\s*()" + kNumber +
                R"()\s*deg\s*,\s*P\s*=\s*()" + kNumber + R"()\s*deg\s*,\s*R\s*=\s*()" +
                kNumber + R"()\s*deg)", std::regex::icase);
            static const std::regex motion(
                R"(^\s*[0-9]+\s*:\s*([JLS])\s+P\[\s*([0-9]+)\s*\]\s+()" + kNumber +
                R"()\s*(mm/sec|%)\s+(FINE|CNT\s*([0-9]+))(?:\s+ACC\s*([0-9]+))?\s*;\s*$)",
                std::regex::icase);
            static const std::regex nonMotion(
                R"(^\s*(?:[0-9]+\s*:\s*(?:!.*|U(?:FRAME|TOOL)_NUM\s*=\s*[0-9]+\s*;|;))?\s*$)",
                std::regex::icase);
            static const std::regex frameOrTool(R"(\b(UF|UT)\s*:\s*([0-9]+))", std::regex::icase);

            struct Target
            {
                Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
                std::string context;
            };
            std::unordered_map<std::string, Target> targets;
            for(std::sregex_iterator it(positions.begin(), positions.end(), target), end; it != end; ++it) {
                const auto body = (*it)[2].str();
                const auto groups = std::sregex_iterator(body.begin(), body.end(), group);
                std::smatch values;
                if(groups == end || (*groups)[1] != "1" || std::next(groups) != end ||
                   !std::regex_search(body, values, components)) {
                    continue;
                }
                Target parsed;
                for(std::sregex_iterator field(body.begin(), body.end(), frameOrTool); field != end; ++field) {
                    parsed.context += lower((*field)[1].str()) + (*field)[2].str() + ';';
                }
                parsed.pose.translation() = kMillimetersToMeters *
                    Eigen::Vector3d(number(values[1]), number(values[2]), number(values[3]));
                const Eigen::AngleAxisd roll(number(values[4]) * kRadiansPerDegree, Eigen::Vector3d::UnitX());
                const Eigen::AngleAxisd pitch(number(values[5]) * kRadiansPerDegree, Eigen::Vector3d::UnitY());
                const Eigen::AngleAxisd yaw(number(values[6]) * kRadiansPerDegree, Eigen::Vector3d::UnitZ());
                parsed.pose.linear() = (yaw * pitch * roll).toRotationMatrix();
                if(!targets.emplace((*it)[1].str(), std::move(parsed)).second) {
                    throw std::runtime_error("Duplicate FANUC LS position P[" + (*it)[1].str() + "].");
                }
            }

            static const std::regex sprayDo(
                R"(^\s*[0-9]+\s*:\s*DO\[\s*([0-9]+)\s*(?::\s*(SPRAY)\s*)?\]\s*=\s*(ON|OFF)\s*;\s*$)",
                std::regex::icase);
            bool spraying = true;
            const auto applySprayState = [&](SprayPathPoint& point) {
                point.sprayEnabled = spraying;
                point.pointType = spraying ? SprayPathPointType::Regular : SprayPathPointType::AirMove;
            };
            std::istringstream lines(motions);
            std::string line;
            std::string context;
            while(std::getline(lines, line)) {
                std::smatch output;
                if(std::regex_match(line, output, sprayDo) &&
                   (output[2].matched || std::stoi(output[1]) == sprayOutput)) {
                    spraying = lower(output[3]) == "on";
                    // Spray state belongs to the outgoing interval at the current target.
                    if(!segment.points.empty()) applySprayState(segment.points.back());
                    continue;
                }
                if(std::regex_match(line, nonMotion)) {
                    continue;
                }
                std::smatch move;
                if(!std::regex_match(line, move, motion)) {
                    throw std::runtime_error("Unsupported FANUC LS instruction: " + line);
                }
                const auto found = targets.find(move[2].str());
                if(found == targets.end()) {
                    throw std::runtime_error("FANUC LS requires a Cartesian GP1 target for P[" + move[2].str() + "].");
                }
                if(segment.points.empty()) {
                    context = found->second.context;
                } else if(context != found->second.context) {
                    throw std::runtime_error("FANUC LS targets use different UF or UT values.");
                }
                const double speed = number(move[3]);
                const bool joint = lower(move[1]) == "j";
                if((joint != (move[4] == "%")) || speed <= 0.0 || (joint && speed > 100.0)) {
                    throw std::runtime_error("Invalid FANUC LS speed for P[" + move[2].str() + "].");
                }
                appendTarget(segment, found->second.pose, joint ? kDefaultJointSpeedMmPerSecond : speed);
                auto& point = segment.points.back();
                applySprayState(point);
                point.isJointMove = joint;
                point.isFineTermination = lower(move[5]) == "fine";
                point.hasExplicitCntValue = true;
                point.cntValue = point.isFineTermination ? 0 : std::stoi(move[6]);
                point.accPercent = move[7].matched ? std::stoi(move[7]) : 100;
                if(point.cntValue > 100 || point.accPercent <= 0) {
                    throw std::runtime_error("Invalid FANUC LS CNT or ACC for P[" + move[2].str() + "].");
                }
            }
        }

        void loadRapid(std::string text, SpraySegment& segment)
        {
            static const std::regex comment(R"(![^\r\n]*)");
            text = std::regex_replace(text, comment, "");
            static const std::regex target(
                R"(\brobtarget\s+()" + kIdentifier + R"()\s*:=\s*\[\s*\[\s*()" + kNumber +
                R"()\s*,\s*()" + kNumber + R"()\s*,\s*()" + kNumber + R"()\s*\]\s*,\s*\[\s*()" +
                kNumber + R"()\s*,\s*()" + kNumber + R"()\s*,\s*()" + kNumber + R"()\s*,\s*()" +
                kNumber + R"()\s*\]\s*,\s*\[[^\]]*\]\s*,\s*\[[^\]]*\]\s*\]\s*;)", std::regex::icase);
            static const std::regex speedData(
                R"(\bspeeddata\s+()" + kIdentifier + R"()\s*:=\s*\[\s*()" + kNumber + R"()\s*,)",
                std::regex::icase);
            static const std::regex procedure(
                R"((?:^|\n)[ \t]*(?:(?:LOCAL|TASK)\s+)?PROC\s+([A-Za-z_][A-Za-z_0-9]*)\s*\(\s*\))",
                std::regex::icase);
            static const std::regex endProcedure(R"(\bENDPROC\b)", std::regex::icase);
            static const std::regex motion(
                R"(^\s*Move[LJ]\s+()" + kIdentifier + R"()\s*,\s*)" +
                "(v" + kNumber + "|" + kIdentifier +
                R"()\s*,\s*)" + kIdentifier + R"(\s*,\s*()" + kIdentifier +
                R"()(?:\s*\\WObj\s*:=\s*()" + kIdentifier + R"())?\s*$)", std::regex::icase);
            static const std::regex builtinSpeed("v(" + kNumber + ")", std::regex::icase);
            static const std::regex velocityOverride(
                R"(^\s*VelSet\s+()" + kNumber + R"()\s*,\s*()" + kNumber + R"()\s*$)", std::regex::icase);
            static const std::regex output(
                R"(^\s*(?:SetDO\s+()" + kIdentifier + R"()\s*,\s*[01]|Set\s+()" + kIdentifier +
                R"()|Reset\s+()" + kIdentifier + R"())\s*$)", std::regex::icase);

            std::unordered_map<std::string, Eigen::Isometry3d> targets;
            for(std::sregex_iterator it(text.begin(), text.end(), target), end; it != end; ++it) {
                const auto& values = *it;
                Eigen::Quaterniond q(number(values[5]), number(values[6]), number(values[7]), number(values[8]));
                const double norm = q.norm();
                if(!std::isfinite(norm) || norm <= 1.0e-12) {
                    throw std::runtime_error("Invalid ABB RAPID orientation for " + values[1].str() + '.');
                }
                Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
                pose.translation() = kMillimetersToMeters *
                    Eigen::Vector3d(number(values[2]), number(values[3]), number(values[4]));
                pose.linear() = q.normalized().toRotationMatrix();
                if(!targets.emplace(lower(values[1]), pose).second) {
                    throw std::runtime_error("Duplicate ABB RAPID target: " + values[1].str());
                }
            }
            std::unordered_map<std::string, double> speeds;
            for(std::sregex_iterator it(text.begin(), text.end(), speedData), end; it != end; ++it) {
                speeds.emplace(lower((*it)[1]), number((*it)[2]));
            }

            auto bodyStart = text.cend();
            std::size_t procedureCount = 0;
            bool foundMain = false;
            for(std::sregex_iterator it(text.begin(), text.end(), procedure), end; it != end; ++it) {
                ++procedureCount;
                bodyStart = (*it)[0].second;
                if(lower((*it)[1]) == "main") {
                    foundMain = true;
                    break;
                }
            }
            if(!foundMain && procedureCount != 1) {
                throw std::runtime_error("ABB RAPID requires a main procedure or a single motion procedure.");
            }
            std::smatch bodyEnd;
            if(!std::regex_search(bodyStart, text.cend(), bodyEnd, endProcedure)) {
                throw std::runtime_error("ABB RAPID motion procedure has no ENDPROC.");
            }

            std::istringstream statements(std::string(bodyStart, bodyEnd[0].first));
            std::string statement;
            std::string context;
            double speedRatio = 1.0;
            double maxSpeed = 0.0;
            while(std::getline(statements, statement, ';')) {
                if(statement.find_first_not_of(" \t\r\n") == std::string::npos ||
                   std::regex_match(statement, output)) {
                    continue;
                }
                std::smatch move;
                if(std::regex_match(statement, move, velocityOverride)) {
                    speedRatio = number(move[1]) / 100.0;
                    maxSpeed = number(move[2]);
                    if(speedRatio <= 0.0 || speedRatio > 1.0 || maxSpeed <= 0.0) {
                        throw std::runtime_error("Invalid ABB RAPID VelSet speed.");
                    }
                    continue;
                }
                if(!std::regex_match(statement, move, motion)) {
                    throw std::runtime_error("Unsupported ABB RAPID instruction: " + statement);
                }
                const auto found = targets.find(lower(move[1]));
                if(found == targets.end()) {
                    throw std::runtime_error("Unknown ABB RAPID Cartesian target: " + move[1].str());
                }
                const auto moveContext = lower(move[3]) + ':' + (move[4].matched ? lower(move[4]) : "wobj0");
                if(segment.points.empty()) {
                    context = moveContext;
                } else if(context != moveContext) {
                    throw std::runtime_error("ABB RAPID targets use different tools or work objects.");
                }
                const auto speedName = lower(move[2]);
                const auto speed = speeds.find(speedName);
                std::smatch builtin;
                if(speed == speeds.end() && !std::regex_match(speedName, builtin, builtinSpeed)) {
                    throw std::runtime_error("Unknown ABB RAPID speed: " + speedName);
                }
                const double requested = (speed == speeds.end() ? number(builtin[1]) : speed->second) * speedRatio;
                appendTarget(segment, found->second, maxSpeed > 0.0 ? std::min(maxSpeed, requested) : requested);
            }
        }
    }

    bool SprayTrajectoryIo::isRobotProgram(const std::filesystem::path& path)
    {
        const auto extension = lower(path.extension().u8string());
        return extension == ".ls" || extension == ".mod";
    }

    SprayTrajectoryLoadResult SprayTrajectoryIo::loadFile(
        const std::filesystem::path& path, const SprayTrajectoryLoadOptions& options)
    {
        if(!isRobotProgram(path)) {
            return loadText(path, options);
        }

        SprayTrajectoryLoadResult result;
        try {
            std::ifstream input(path, std::ios::binary);
            if(!input) {
                throw std::runtime_error("Failed to open the robot program.");
            }
            std::ostringstream contents;
            contents << input.rdbuf();
            std::string text = contents.str();
            if(text.compare(0, 3, "\xEF\xBB\xBF") == 0) {
                text.erase(0, 3);
            }
            text.insert(text.begin(), '\n');
            SpraySegment segment;
            segment.processId = options.processId;
            const auto stem = path.stem();
            const bool compound = lower(stem.extension().u8string()) == ".ls";
            if(lower(path.extension().u8string()) == ".ls" || (compound && text.find("\n/MN") != std::string::npos)) {
                loadFanuc(text, segment, options.fanucSprayOutput);
            } else {
                loadRapid(std::move(text), segment);
            }
            if(segment.points.empty()) {
                throw std::runtime_error("The robot program has no Cartesian motion targets.");
            }
            result.trajectory.name = stem.u8string();
            result.trajectory.segments.push_back(std::move(segment));
            result.warnings.emplace_back("Robot program source timing is estimated from target distances and speeds. "
                "Process I/O and tool/workpiece offsets require external configuration.");
            result.success = true;
        } catch(const std::exception& error) {
            result.warnings.emplace_back(error.what());
        }
        return result;
    }
}
