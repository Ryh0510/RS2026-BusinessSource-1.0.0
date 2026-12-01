#include <NativePlanning/ProjectMotionPlanning/CollisionTrajectoryIo.h>

#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <NativePlanning/ProjectMotionPlanning/TrajectoryOptimization.h>
#include <Eigen/Geometry>
#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QRegularExpression>
#include <QStringList>
#include <QTextCodec>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace rws_native_planning {
namespace {
constexpr double kPi = 3.14159265358979323846;

[[noreturn]] void fail(const QString& message)
{
    throw std::runtime_error(message.toUtf8().constData());
}

void require(bool condition, const QString& message)
{
    if(!condition) fail(message);
}

QString decodeTextFile(const QByteArray& raw)
{
    if(raw.startsWith("\xEF\xBB\xBF")) {
        return QString::fromUtf8(raw.constData() + 3, raw.size() - 3);
    }
    QTextCodec::ConverterState state;
    QTextCodec* utf8 = QTextCodec::codecForName("UTF-8");
    const QString decoded = utf8->toUnicode(raw.constData(), raw.size(), &state);
    if(state.invalidChars == 0) return decoded;
    if(QTextCodec* gb = QTextCodec::codecForName("GB18030")) {
        return gb->toUnicode(raw);
    }
    return QString::fromUtf8(raw);
}

int checkPointRole(double rawValue)
{
    require(std::isfinite(rawValue) && rawValue == std::floor(rawValue),
        QStringLiteral("点类型必须为整数 0、1 或 2"));
    const int role = static_cast<int>(rawValue);
    require(role == 0 || role == 1 || role == 2,
        QStringLiteral("点类型必须为 0（喷涂点）、1（边界点）或 2（过渡点）"));
    return role;
}

int annotatedRole(const QString& comment)
{
    static const QRegularExpression kTransition(
        QStringLiteral("(?:\\bTransition offset point\\b|过渡点|过渡偏移点)"),
        QRegularExpression::CaseInsensitiveOption);
    static const QRegularExpression kBoundary(
        QStringLiteral("(?:\\bBoundary point\\b|边界点)"),
        QRegularExpression::CaseInsensitiveOption);
    if(kTransition.match(comment).hasMatch()) return 2;
    if(kBoundary.match(comment).hasMatch()) return 1;
    return 0;
}

std::vector<double> extractNumbers(const QString& text)
{
    static const QRegularExpression kNumber(
        QStringLiteral("[-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[Ee][-+]?\\d+)?"));
    std::vector<double> values;
    auto it = kNumber.globalMatch(text);
    while(it.hasNext()) {
        const auto match = it.next();
        bool ok = false;
        const double value = match.captured(0).toDouble(&ok);
        require(ok && std::isfinite(value), QStringLiteral("轨迹包含非有限数值"));
        values.push_back(value);
    }
    return values;
}

QJsonArray normalizedQuaternion(const std::vector<double>& raw, bool wxyz)
{
    require(raw.size() == 4, QStringLiteral("四元数需要 4 个分量"));
    const double x = wxyz ? raw[1] : raw[0];
    const double y = wxyz ? raw[2] : raw[1];
    const double z = wxyz ? raw[3] : raw[2];
    const double w = wxyz ? raw[0] : raw[3];
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    require(std::isfinite(norm) && std::abs(norm - 1.0) <= 0.01,
        QStringLiteral("四元数未归一化（容差 0.01）"));
    return {x / norm, y / norm, z / norm, w / norm};
}

QJsonArray wprDegreesToQuaternion(double wDeg, double pDeg, double rDeg)
{
    const double w = (wDeg * kPi / 180.0) * 0.5;
    const double p = (pDeg * kPi / 180.0) * 0.5;
    const double r = (rDeg * kPi / 180.0) * 0.5;
    const double cw = std::cos(w), sw = std::sin(w);
    const double cp = std::cos(p), sp = std::sin(p);
    const double cr = std::cos(r), sr = std::sin(r);
    return normalizedQuaternion({
        sw * cp * cr - cw * sp * sr,
        cw * sp * cr + sw * cp * sr,
        cw * cp * sr - sw * sp * cr,
        cw * cp * cr + sw * sp * sr
    }, false);
}

QJsonObject makeCartesianPoint(const std::vector<double>& xyzMm,
    const QJsonArray& quatXyzw,
    const QJsonObject& source,
    double timeS = -1.0)
{
    require(xyzMm.size() == 3, QStringLiteral("笛卡尔点需要 3 个位置坐标"));
    QJsonObject point{
        {"position_m", QJsonArray{xyzMm[0] / 1000.0, xyzMm[1] / 1000.0, xyzMm[2] / 1000.0}},
        {"quaternion_xyzw", quatXyzw},
        {"source", source}
    };
    if(timeS >= 0.0) point["time_s"] = timeS;
    return point;
}

std::pair<QJsonArray, QJsonArray> parsePaqText(const QString& text)
{
    QJsonArray result;
    const QStringList lines = text.split('\n');
    for(int lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        QString line = lines[lineIndex];
        const int hashPos = line.indexOf('#');
        if(hashPos >= 0) line = line.left(hashPos);
        line = line.trimmed();
        if(line.isEmpty()) continue;
        const QStringList parts = line.split(QRegularExpression(QStringLiteral("[\\s,]+")), Qt::SkipEmptyParts);
        require(parts.size() == 12,
            QStringLiteral("PAQ/TXT 第 %1 行需要 12 列，实际为 %2 列").arg(lineIndex + 1).arg(parts.size()));
        std::vector<double> values;
        values.reserve(12);
        for(const QString& part : parts) {
            bool ok = false;
            const double v = part.toDouble(&ok);
            require(ok && std::isfinite(v),
                QStringLiteral("PAQ/TXT 第 %1 行包含无效数值").arg(lineIndex + 1));
            values.push_back(v);
        }
        const int pointType = checkPointRole(values[10]);
        QJsonArray extraColumns;
        for(int i = 7; i < 12; ++i) extraColumns.append(values[i]);
        QJsonObject source{
            {"line", lineIndex + 1},
            {"speed_mm_s", values[7]},
            {"columns", extraColumns}
        };
        QJsonObject point = makeCartesianPoint(
            {values[0], values[1], values[2]},
            normalizedQuaternion({values[3], values[4], values[5], values[6]}, true),
            source,
            values[9]);
        point["point_type"] = pointType;
        point["spray_distance_mm"] = values[11];
        result.append(point);
    }
    return {result, QJsonArray{QStringLiteral("PAQ column 12 is spray distance in mm; column 10 is source time_s; remaining process columns retained.")}};
}

std::pair<QJsonArray, QJsonArray> parseModText(QString text)
{
    const bool diagnostic = text.contains(QStringLiteral("! CONTINUITY FAILURE - DIAGNOSTIC ONLY"));
    if(diagnostic) {
        static const QRegularExpression kDiagnosticMove(
            QStringLiteral("^\\s*! RWS_DIAGNOSTIC_MOVE ((?:Move[LJ]|VelSet)\\b[^\\r\\n]*)$"),
            QRegularExpression::MultilineOption);
        text.replace(kDiagnosticMove, QStringLiteral("\\1"));
    }
    QHash<QString, int> roles;
    static const QRegularExpression kTargetOrMove(
        QStringLiteral("\\brobtarget\\s+(\\w+)\\s*:=|\\bMove[LJ]\\s+(\\w+)\\s*,"),
        QRegularExpression::CaseInsensitiveOption);
    for(const QString& line : text.split('\n')) {
        const int bang = line.indexOf('!');
        if(bang < 0) continue;
        const QString code = line.left(bang);
        const QString comment = line.mid(bang + 1);
        const int role = annotatedRole(comment);
        if(role == 0) continue;
        const auto m = kTargetOrMove.match(code);
        if(m.hasMatch()) {
            const QString name = (!m.captured(1).isEmpty() ? m.captured(1) : m.captured(2)).toLower();
            if(roles.contains(name) && roles.value(name) != role) {
                fail(QStringLiteral("MOD 点类型注释冲突：%1").arg(name));
            }
            roles.insert(name, role);
        }
    }
    static const QRegularExpression kStripComment(QStringLiteral("!.*"));
    QStringList strippedLines;
    for(QString line : text.split('\n')) {
        line.replace(kStripComment, QString());
        strippedLines.append(line);
    }
    const QString cleaned = strippedLines.join('\n');

    QHash<QString, double> speeds;
    static const QRegularExpression kSpeedData(
        QStringLiteral("\\bspeeddata\\s+(\\w+)\\s*:=\\s*\\[([^\\]]+)\\]"),
        QRegularExpression::CaseInsensitiveOption);
    auto speedIt = kSpeedData.globalMatch(cleaned);
    while(speedIt.hasNext()) {
        const auto m = speedIt.next();
        const auto nums = extractNumbers(m.captured(2));
        require(!nums.empty(), QStringLiteral("MOD speeddata 无效：%1").arg(m.captured(1)));
        speeds.insert(m.captured(1).toLower(), nums[0]);
    }

    QHash<QString, QJsonObject> targets;
    static const QRegularExpression kRobTarget(
        QStringLiteral("\\brobtarget\\s+(\\w+)\\s*:=\\s*\\[\\s*\\[([^\\]]+)\\]\\s*,\\s*\\[([^\\]]+)\\]\\s*,\\s*\\[([^\\]]+)\\]\\s*,\\s*\\[([^\\]]+)\\]\\s*\\]"),
        QRegularExpression::CaseInsensitiveOption);
    auto targetIt = kRobTarget.globalMatch(cleaned);
    while(targetIt.hasNext()) {
        const auto m = targetIt.next();
        const auto xyz = extractNumbers(m.captured(2));
        const auto quat = extractNumbers(m.captured(3));
        const auto cfg = extractNumbers(m.captured(4));
        const auto ext = extractNumbers(m.captured(5));
        QJsonArray cfgArr, extArr;
        for(double v : cfg) cfgArr.append(v);
        for(double v : ext) extArr.append(v);
        QJsonObject source{
            {"target", m.captured(1)},
            {"configuration", cfgArr},
            {"external_axes", extArr}
        };
        targets.insert(m.captured(1).toLower(),
            makeCartesianPoint(xyz, normalizedQuaternion(quat, true), source));
    }

    static const QRegularExpression kProcMain(
        QStringLiteral("\\bPROC\\s+main\\s*\\([^)]*\\)(.*?)\\bENDPROC\\b"),
        QRegularExpression::CaseInsensitiveOption | QRegularExpression::DotMatchesEverythingOption);
    const auto proc = kProcMain.match(cleaned);
    require(proc.hasMatch(), QStringLiteral("MOD 文件缺少 PROC main() 过程"));
    const QString body = proc.captured(1);
    static const QRegularExpression kUnsupportedFlow(
        QStringLiteral("\\b(?:IF|FOR|WHILE|GOTO|MoveC|MoveAbsJ|CallByVar)\\b"),
        QRegularExpression::CaseInsensitiveOption);
    require(!kUnsupportedFlow.match(body).hasMatch(),
        QStringLiteral("MOD 暂不支持控制流、圆弧 MoveC 或关节目标 MoveAbsJ"));

    static const QRegularExpression kVelSet(
        QStringLiteral("^VelSet\\s+([-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[Ee][-+]?\\d+)?)\\s*,\\s*100$"),
        QRegularExpression::CaseInsensitiveOption);
    static const QRegularExpression kMoveStmt(
        QStringLiteral("^Move([LJ])\\s+(\\w+)\\s*,\\s*(v[-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[Ee][-+]?\\d+)?|\\w+)\\s*,\\s*(\\w+)\\s*,\\s*(\\w+)(?:\\s*\\\\WObj\\s*:=\\s*(\\w+))?$"),
        QRegularExpression::CaseInsensitiveOption);
    static const QRegularExpression kInlineSpeed(
        QStringLiteral("^v([-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[Ee][-+]?\\d+)?)$"),
        QRegularExpression::CaseInsensitiveOption);

    QJsonArray result;
    std::set<std::pair<QString, QString>> contexts;
    double percent = 100.0;
    for(const QString& rawStmt : body.split(';')) {
        const QString stmt = rawStmt.trimmed();
        if(stmt.isEmpty()) continue;
        const auto velMatch = kVelSet.match(stmt);
        if(velMatch.hasMatch()) {
            percent = velMatch.captured(1).toDouble();
            require(std::isfinite(percent) && percent > 0.0 && percent <= 100.0,
                QStringLiteral("MOD VelSet 百分比无效"));
            continue;
        }
        const auto m = kMoveStmt.match(stmt);
        require(m.hasMatch(), QStringLiteral("不支持的 MOD 语句：%1").arg(stmt.left(120)));
        const QString targetKey = m.captured(2).toLower();
        require(targets.contains(targetKey), QStringLiteral("未知的 MOD robtarget：%1").arg(m.captured(2)));
        QJsonObject point = targets.value(targetKey);
        const QString speedToken = m.captured(3).toLower();
        double speed = 0.0;
        if(speeds.contains(speedToken)) {
            speed = speeds.value(speedToken);
        } else {
            const auto inlineMatch = kInlineSpeed.match(m.captured(3));
            require(inlineMatch.hasMatch(), QStringLiteral("未知的 MOD speeddata：%1").arg(m.captured(3)));
            speed = inlineMatch.captured(1).toDouble();
        }
        const QString motion = m.captured(1).toUpper();
        const QString tool = m.captured(5);
        const QString wobj = m.captured(6).isEmpty() ? QStringLiteral("wobj0") : m.captured(6);
        point["point_type"] = roles.value(targetKey, 0);
        auto source = point.value("source").toObject();
        source["motion"] = motion;
        source["speed_mm_s"] = speed;
        source["zone"] = m.captured(4);
        source["tool"] = tool;
        source["workobject"] = wobj;
        point["source"] = source;
        if(motion == QStringLiteral("J")) point["joint_speed_percent"] = percent;
        contexts.emplace(tool.toLower(), wobj.toLower());
        result.append(point);
    }
    require(contexts.size() <= 1, QStringLiteral("MOD 包含多个 tool/wobj 上下文，请拆分后导入"));
    QJsonArray warnings{QStringLiteral("MOD source tool/workobject retained; selected RWS tool TCP and frame must match. Timing estimated from chord length/speed.")};
    if(diagnostic) warnings.append(QStringLiteral("Unverified diagnostic candidate; not executable or certified."));
    return {result, warnings};
}

std::pair<QJsonArray, QJsonArray> parseLsText(const QString& text)
{
    const int mnPos = text.indexOf(QStringLiteral("/MN"));
    require(mnPos >= 0, QStringLiteral("LS 文件缺少 /MN 段"));
    const QString afterMn = text.mid(mnPos + 3);
    const int posIdx = afterMn.indexOf(QStringLiteral("/POS"));
    require(posIdx >= 0, QStringLiteral("LS 文件缺少 /POS 段"));
    const QString mn = afterMn.left(posIdx);
    const QString positions = afterMn.mid(posIdx + 4);

    static const QRegularExpression kDiagPoint(
        QStringLiteral("! RWS_DIAGNOSTIC_POINT (\\{[^\\r\\n]+\\})\\s*;"));
    QJsonArray diagPoints;
    auto diagIt = kDiagPoint.globalMatch(mn);
    while(diagIt.hasNext()) {
        const auto m = diagIt.next();
        QJsonParseError err;
        const auto doc = QJsonDocument::fromJson(m.captured(1).toUtf8(), &err);
        require(err.error == QJsonParseError::NoError && doc.isObject(),
            QStringLiteral("诊断 LS 点数据 JSON 无效"));
        diagPoints.append(doc.object());
    }
    static const QRegularExpression kLinePrefix(QStringLiteral("^\\s*\\d+\\s*:\\s*"));
    static const QRegularExpression kFrameToolStmt(
        QStringLiteral("^U(?:FRAME|TOOL)_NUM\\s*=\\s*\\d+$"),
        QRegularExpression::CaseInsensitiveOption);

    if(!diagPoints.isEmpty()) {
        for(const QString& rawLine : mn.split('\n')) {
            QString stmt = rawLine;
            stmt.replace(kLinePrefix, QString());
            stmt = stmt.trimmed();
            if(stmt.endsWith(';')) stmt.chop(1);
            stmt = stmt.trimmed();
            if(stmt.isEmpty() || stmt.startsWith('!') || stmt == QStringLiteral("PAUSE") ||
                kFrameToolStmt.match(stmt).hasMatch()) {
                continue;
            }
            fail(QStringLiteral("诊断型 LS 文件不能混有可执行运动语句"));
        }
        for(int i = 0; i < diagPoints.size(); ++i) {
            const auto p = diagPoints[i].toObject();
            const auto xyz = p.value("position_m").toArray();
            const auto q = p.value("quaternion_xyzw").toArray();
            require(xyz.size() == 3 && q.size() == 4, QStringLiteral("诊断 LS 点位姿缺失"));
            for(const auto& v : xyz) require(v.isDouble() && std::isfinite(v.toDouble()), QStringLiteral("诊断 LS 位置无效"));
            std::vector<double> qv;
            for(const auto& v : q) {
                require(v.isDouble() && std::isfinite(v.toDouble()), QStringLiteral("诊断 LS 四元数无效"));
                qv.push_back(v.toDouble());
            }
            normalizedQuaternion(qv, false);
            checkPointRole(p.value("point_type").toDouble(0.0));
        }
        return {diagPoints, QJsonArray{QStringLiteral("Diagnostic LS only; unresolved CONFIG; original point/joint data retained; not an executable trajectory.")}};
    }

    QHash<int, QJsonArray> jointMetadata;
    static const QRegularExpression kJointMeta(
        QStringLiteral("! RWS_Q_RAD P\\[(\\d+)\\] (\\[[^\\r\\n]+\\])\\s*;"));
    auto jmIt = kJointMeta.globalMatch(mn);
    while(jmIt.hasNext()) {
        const auto m = jmIt.next();
        QJsonParseError err;
        const auto doc = QJsonDocument::fromJson(m.captured(2).toUtf8(), &err);
        require(err.error == QJsonParseError::NoError && doc.isArray() && doc.array().size() == 6,
            QStringLiteral("LS 导出的关节元数据无效"));
        for(const auto& v : doc.array()) {
            require(v.isDouble() && std::isfinite(v.toDouble()), QStringLiteral("LS 关节元数据包含非有限值"));
        }
        jointMetadata.insert(m.captured(1).toInt(), doc.array());
    }

    QHash<int, int> roles;
    static const QRegularExpression kRoleComment(
        QStringLiteral("!\\s*P\\[(\\d+)\\]\\s+([^;\\r\\n]+)"),
        QRegularExpression::CaseInsensitiveOption);
    auto roleIt = kRoleComment.globalMatch(mn);
    while(roleIt.hasNext()) {
        const auto m = roleIt.next();
        const int idx = m.captured(1).toInt();
        const int role = annotatedRole(m.captured(2));
        if(roles.contains(idx) && roles.value(idx) != role) {
            fail(QStringLiteral("LS 点 P[%1] 类型注释冲突").arg(idx));
        }
        roles.insert(idx, role);
    }

    QHash<int, QJsonObject> targets;
    static const QRegularExpression kPosBlock(
        QStringLiteral("P\\[(\\d+)\\]\\s*\\{(.*?)\\}"),
        QRegularExpression::CaseInsensitiveOption | QRegularExpression::DotMatchesEverythingOption);
    static const QRegularExpression kGroupTag(QStringLiteral("GP\\d+\\s*:"), QRegularExpression::CaseInsensitiveOption);
    static const QRegularExpression kJointAxisTag(QStringLiteral("\\b[JE]\\d+\\s*="));
    static const QRegularExpression kConfigTag(QStringLiteral("CONFIG\\s*:\\s*'([^']+)'"), QRegularExpression::CaseInsensitiveOption);
    static const QRegularExpression kUfTag(QStringLiteral("UF\\s*:\\s*(\\d+)"), QRegularExpression::CaseInsensitiveOption);
    static const QRegularExpression kUtTag(QStringLiteral("UT\\s*:\\s*(\\d+)"), QRegularExpression::CaseInsensitiveOption);

    auto posIt = kPosBlock.globalMatch(positions);
    while(posIt.hasNext()) {
        const auto m = posIt.next();
        const int index = m.captured(1).toInt();
        const QString body = m.captured(2);
        int groupCount = 0;
        auto gIt = kGroupTag.globalMatch(body);
        while(gIt.hasNext()) { gIt.next(); ++groupCount; }
        require(groupCount == 1 && !kJointAxisTag.match(body).hasMatch(),
            QStringLiteral("LS 暂不支持多轴组、外部轴或关节型目标 P[%1]").arg(index));

        auto readCoord = [&](const QString& axis, const QString& expectedUnit) -> double {
            const QRegularExpression re(
                QStringLiteral("\\b%1\\s*=\\s*([-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[Ee][-+]?\\d+)?)\\s*(mm|deg)").arg(axis),
                QRegularExpression::CaseInsensitiveOption);
            const auto cm = re.match(body);
            require(cm.hasMatch() && cm.captured(2).compare(expectedUnit, Qt::CaseInsensitive) == 0,
                QStringLiteral("LS 目标 P[%1] 缺少有效 %2 坐标").arg(index).arg(axis));
            bool ok = false;
            const double value = cm.captured(1).toDouble(&ok);
            require(ok && std::isfinite(value), QStringLiteral("LS 目标 P[%1] 数值无效").arg(index));
            return value;
        };

        const std::vector<double> xyz{
            readCoord(QStringLiteral("X"), QStringLiteral("mm")),
            readCoord(QStringLiteral("Y"), QStringLiteral("mm")),
            readCoord(QStringLiteral("Z"), QStringLiteral("mm"))
        };
        const double w = readCoord(QStringLiteral("W"), QStringLiteral("deg"));
        const double p = readCoord(QStringLiteral("P"), QStringLiteral("deg"));
        const double r = readCoord(QStringLiteral("R"), QStringLiteral("deg"));

        QJsonObject source{{"target", index}};
        const auto cfgMatch = kConfigTag.match(body);
        if(cfgMatch.hasMatch()) source["configuration"] = cfgMatch.captured(1).trimmed();
        const auto ufMatch = kUfTag.match(body);
        if(ufMatch.hasMatch()) source["user_frame"] = ufMatch.captured(1).toInt();
        const auto utMatch = kUtTag.match(body);
        if(utMatch.hasMatch()) source["tool_number"] = utMatch.captured(1).toInt();

        targets.insert(index, makeCartesianPoint(xyz, wprDegreesToQuaternion(w, p, r), source));
    }

    static const QRegularExpression kLsMove(
        QStringLiteral("^([LJS])\\s+P\\[(\\d+)\\]\\s+([-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)(?:[Ee][-+]?\\d+)?)\\s*(mm/sec|%)\\s+(FINE|CNT\\d+)(?:\\s+ACC\\s*(\\d+))?$"),
        QRegularExpression::CaseInsensitiveOption);

    QJsonArray result;
    std::set<std::pair<int, int>> contexts;
    int pendingRole = 0;
    for(const QString& rawLine : mn.split('\n')) {
        QString stmt = rawLine;
        stmt.replace(kLinePrefix, QString());
        stmt = stmt.trimmed();
        if(stmt.endsWith(';')) stmt.chop(1);
        stmt = stmt.trimmed();
        if(stmt.isEmpty()) continue;
        if(stmt.startsWith('!')) {
            if(!kRoleComment.match(stmt).hasMatch()) {
                const int lineRole = annotatedRole(stmt.mid(1));
                if(lineRole != 0) pendingRole = lineRole;
            }
            continue;
        }
        if(kFrameToolStmt.match(stmt).hasMatch()) {
            pendingRole = 0;
            continue;
        }
        const auto m = kLsMove.match(stmt);
        const QString motion = m.hasMatch() ? m.captured(1).toUpper() : QString();
        const QString unit = m.hasMatch() ? m.captured(4) : QString();
        require(m.hasMatch() && !(motion == QStringLiteral("S") && unit.compare(QStringLiteral("mm/sec"), Qt::CaseInsensitive) != 0),
            QStringLiteral("不支持的 LS 语句：%1").arg(stmt.left(120)));
        const int targetIdx = m.captured(2).toInt();
        require(targets.contains(targetIdx), QStringLiteral("LS 引用了未定义的目标 P[%1]").arg(targetIdx));

        QJsonObject point = targets.value(targetIdx);
        auto source = point.value("source").toObject();
        if(jointMetadata.contains(targetIdx)) {
            source["selected_joints_rad"] = jointMetadata.value(targetIdx);
        }
        const double speed = m.captured(3).toDouble();
        require(std::isfinite(speed) && speed > 0.0, QStringLiteral("LS 速度必须为正数"));
        if(pendingRole != 0 && roles.contains(targetIdx) && roles.value(targetIdx) != pendingRole) {
            fail(QStringLiteral("LS 点 P[%1] 类型注释冲突").arg(targetIdx));
        }
        point["point_type"] = pendingRole != 0 ? pendingRole : roles.value(targetIdx, 0);
        pendingRole = 0;
        source["motion"] = motion;
        source["speed"] = speed;
        source["speed_unit"] = unit;
        source["termination"] = m.captured(5).toUpper();
        if(!m.captured(6).isEmpty()) {
            bool validAcc = false;
            const auto accPercent = m.captured(6).toInt(&validAcc);
            require(validAcc && accPercent > 0, QStringLiteral("LS ACC 必须为正整数"));
            source["acc_percent"] = accPercent;
        }
        if(unit.compare(QStringLiteral("mm/sec"), Qt::CaseInsensitive) == 0) {
            source["speed_mm_s"] = speed;
        }
        point["source"] = source;
        contexts.emplace(source.value("user_frame").toInt(-1), source.value("tool_number").toInt(-1));
        result.append(point);
    }
    require(contexts.size() <= 1, QStringLiteral("LS 包含多个 UF/UT 上下文，请拆分后导入"));
    return {result, QJsonArray{QStringLiteral("LS UF/UT/CONFIG/CNT retained as metadata. Selected RWS TCP/frame must match. Timing estimated; no FANUC CNT execution certificate.")}};
}

void renumberLsLines(QString& lsContent, const QStringList& extraMnComments)
{
    const QString normalized = lsContent.trimmed().replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    const int mnPos = normalized.indexOf(QStringLiteral("\n/MN\n"));
    const int posPos = normalized.indexOf(QStringLiteral("\n/POS\n"));
    if(mnPos < 0 || posPos < 0 || posPos <= mnPos) return;

    QString header = normalized.left(mnPos);
    const QString mnBody = normalized.mid(mnPos + 5, posPos - (mnPos + 5));
    const QString tail = normalized.mid(posPos + 1);

    static const QRegularExpression kStripNo(QStringLiteral("^\\s*\\d+\\s*:\\s*"));
    QStringList rawStatements;
    for(const QString& c : extraMnComments) {
        rawStatements.append(QStringLiteral("  ! %1 ;").arg(c));
    }
    for(const QString& line : mnBody.split('\n', Qt::SkipEmptyParts)) {
        QString body = line;
        body.replace(kStripNo, QString());
        rawStatements.append(body);
    }
    QStringList numbered;
    numbered.reserve(rawStatements.size());
    for(int i = 0; i < rawStatements.size(); ++i) {
        numbered.append(QStringLiteral("%1:%2").arg(i + 1, 4).arg(rawStatements[i]));
    }
    header.replace(QRegularExpression(QStringLiteral("LINE_COUNT\\s*=\\s*\\d+\\s*;")),
        QStringLiteral("LINE_COUNT = %1;").arg(numbered.size()));
    lsContent = header + QStringLiteral("\n/MN\n") + numbered.join('\n') + QStringLiteral("\n") + tail + QStringLiteral("\n");
    lsContent.replace(QStringLiteral("\n"), QStringLiteral("\r\n"));
}

} // namespace

QString sanitizeFanucProgramName(const QString& rawStem)
{
    QString cleaned = rawStem.trimmed().toUpper();
    cleaned.replace(QRegularExpression(QStringLiteral("[^A-Z0-9_]")), QStringLiteral("_"));
    while(cleaned.startsWith('_')) cleaned.remove(0, 1);
    if(cleaned.isEmpty() || !cleaned[0].isLetter()) {
        cleaned.prepend('P');
    }
    if(cleaned.size() > 8) cleaned.truncate(8);
    return cleaned;
}

QJsonObject loadCollisionTrajectoryFile(const QString& filePath,
    const QString& frame,
    double fallbackSpeedMmS)
{
    require(frame == QStringLiteral("user") || frame == QStringLiteral("world") || frame == QStringLiteral("workpiece"),
        QStringLiteral("无效的轨迹坐标系"));
    require(std::isfinite(fallbackSpeedMmS) && fallbackSpeedMmS > 0.0,
        QStringLiteral("默认回退速度必须为正数"));

    const QFileInfo info(filePath);
    require(info.exists() && info.isFile(), QStringLiteral("轨迹文件不存在：%1").arg(filePath));
    QFile file(filePath);
    require(file.open(QIODevice::ReadOnly), QStringLiteral("无法打开轨迹文件：%1").arg(filePath));
    const QByteArray rawBytes = file.readAll();
    file.close();

    const QString fileName = info.fileName();
    if(fileName.endsWith(QStringLiteral(".oringe.txt"), Qt::CaseInsensitive)) {
        const std::string imported = importTrajectoryCandidateArchive(rawBytes.toStdString());
        QJsonParseError err;
        const auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(imported), &err);
        require(err.error == QJsonParseError::NoError && doc.isObject(),
            QStringLiteral("候选位姿档案 JSON 解析失败"));
        auto record = doc.object();
        record["source_file"] = info.absoluteFilePath();
        record["source_filename"] = fileName;
        return record;
    }

    if(fileName.endsWith(QStringLiteral(".rws.json"), Qt::CaseInsensitive)) {
        QJsonParseError err;
        const auto doc = QJsonDocument::fromJson(rawBytes, &err);
        require(err.error == QJsonParseError::NoError && doc.isObject(),
            QStringLiteral("工作站轨迹快照 JSON 无效"));
        auto record = doc.object();
        const QString snapFrame = record.value("frame").toString();
        const auto points = record.value("points").toArray();
        require(record.value("station_snapshot").toInt() == 1 &&
            (snapFrame == QStringLiteral("user") || snapFrame == QStringLiteral("world") || snapFrame == QStringLiteral("workpiece")) &&
            !points.isEmpty(),
            QStringLiteral("工作站轨迹快照结构无效"));
        double lastTime = -1.0;
        for(int i = 0; i < points.size(); ++i) {
            const auto p = points[i].toObject();
            const auto pos = p.value("position_m").toArray();
            const auto quat = p.value("quaternion_xyzw").toArray();
            require(pos.size() == 3 && quat.size() == 4, QStringLiteral("快照点位姿缺失"));
            double normSq = 0.0;
            for(const auto& v : pos) require(v.isDouble() && std::isfinite(v.toDouble()), QStringLiteral("快照点位置无效"));
            for(const auto& v : quat) {
                require(v.isDouble() && std::isfinite(v.toDouble()), QStringLiteral("快照点四元数无效"));
                normSq += v.toDouble() * v.toDouble();
            }
            require(std::abs(std::sqrt(normSq) - 1.0) <= 0.01, QStringLiteral("快照点四元数未归一化"));
            const double t = p.value("time_s").toDouble(-1.0);
            require(std::isfinite(t) && t >= 0.0 && (i == 0 || t > lastTime),
                QStringLiteral("快照点时间戳必须严格递增"));
            lastTime = t;
            checkPointRole(p.value("point_type").toDouble(0.0));
        }
        record["source_file"] = info.absoluteFilePath();
        record["source_filename"] = fileName;
        return record;
    }

    const QString suffix = info.suffix().toLower();
    require(suffix == QStringLiteral("paq") || suffix == QStringLiteral("txt") ||
        suffix == QStringLiteral("mod") || suffix == QStringLiteral("ls"),
        QStringLiteral("不支持的轨迹扩展名：.%1").arg(suffix));
    const QString kind = suffix == QStringLiteral("txt") ? QStringLiteral("paq") : suffix;
    const QString text = decodeTextFile(rawBytes);

    std::pair<QJsonArray, QJsonArray> parsed;
    if(kind == QStringLiteral("paq")) parsed = parsePaqText(text);
    else if(kind == QStringLiteral("mod")) parsed = parseModText(text);
    else parsed = parseLsText(text);

    QJsonArray points = parsed.first;
    QJsonArray warnings = parsed.second;
    require(!points.isEmpty(), QStringLiteral("轨迹文件中未解析到任何有效路径点"));

    const bool hasSpline = [&]() {
        if(kind != QStringLiteral("ls")) return false;
        for(const auto& item : points) {
            if(item.toObject().value("source").toObject().value("motion").toString() == QStringLiteral("S"))
                return true;
        }
        return false;
    }();
    if(hasSpline) {
        warnings.append(QStringLiteral("LS S spline instructions loaded as target points; RWS previews S targets with straight target-point segments rather than controller spline curvature."));
    }

    if(kind != QStringLiteral("paq")) {
        double currentTime = 0.0;
        for(int i = 0; i < points.size(); ++i) {
            auto p = points[i].toObject();
            if(i > 0) {
                const auto prev = points[i - 1].toObject();
                const auto a = prev.value("position_m").toArray();
                const auto b = p.value("position_m").toArray();
                const Eigen::Vector3d va(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
                const Eigen::Vector3d vb(b[0].toDouble(), b[1].toDouble(), b[2].toDouble());
                const Eigen::Quaterniond qa(
                    prev.value("quaternion_xyzw").toArray()[3].toDouble(),
                    prev.value("quaternion_xyzw").toArray()[0].toDouble(),
                    prev.value("quaternion_xyzw").toArray()[1].toDouble(),
                    prev.value("quaternion_xyzw").toArray()[2].toDouble());
                const Eigen::Quaterniond qb(
                    p.value("quaternion_xyzw").toArray()[3].toDouble(),
                    p.value("quaternion_xyzw").toArray()[0].toDouble(),
                    p.value("quaternion_xyzw").toArray()[1].toDouble(),
                    p.value("quaternion_xyzw").toArray()[2].toDouble());
                const double distMm = (vb - va).norm() * 1000.0;
                const double angleRad = qa.normalized().angularDistance(qb.normalized());
                const auto src = p.value("source").toObject();
                double speed = src.value("speed_mm_s").toDouble(fallbackSpeedMmS);
                if(!(speed > 0.0)) speed = fallbackSpeedMmS;
                if(p.contains("joint_speed_percent")) {
                    speed *= p.value("joint_speed_percent").toDouble(100.0) / 100.0;
                }
                const double dt = std::max({distMm / std::max(speed, 1e-6), angleRad / 1.5, 0.02});
                currentTime += dt;
            }
            p["time_s"] = currentTime;
            points[i] = p;
        }
    }

    QJsonArray sourceJoints;
    bool allHaveJoints = (kind == QStringLiteral("ls"));
    double prevTime = -1.0;
    for(int i = 0; i < points.size(); ++i) {
        const auto p = points[i].toObject();
        const double t = p.value("time_s").toDouble(-1.0);
        require(std::isfinite(t) && t >= 0.0 && (i == 0 || t > prevTime),
            QStringLiteral("轨迹时间戳必须有限、非负且严格递增（第 %1 点）").arg(i + 1));
        prevTime = t;
        if(allHaveJoints) {
            const auto qArr = p.value("source").toObject().value("selected_joints_rad").toArray();
            if(qArr.size() == 6) sourceJoints.append(qArr);
            else allHaveJoints = false;
        }
    }

    QJsonObject record{
        {"format", kind},
        {"frame", frame},
        {"source_file", info.absoluteFilePath()},
        {"source_filename", fileName},
        {"points", points},
        {"warnings", warnings},
        {"timing", kind == QStringLiteral("paq")
            ? QStringLiteral("source_column_10")
            : QStringLiteral("estimated_not_controller_timing")}
    };
    if(hasSpline) record["contains_ls_spline"] = true;
    if(allHaveJoints && sourceJoints.size() == points.size()) {
        record["source_selected_joints_rad"] = sourceJoints;
    }
    return record;
}

QByteArray exportCollisionTrajectoryContent(const QJsonObject& record,
    const QString& format,
    const QString& programName,
    const rws_native_program::TrajectoryConfiguration& configuration,
    const rws_native_program::TrajectoryExportCnt& cnt,
    bool qualified,
    const QJsonObject& validationSummary,
    const QByteArray& candidateArchiveBytes)
{
    const QString kind = format.trimmed().toLower();
    require(kind == QStringLiteral("ls") || kind == QStringLiteral("paq") ||
        kind == QStringLiteral("txt") || kind == QStringLiteral("mod") || kind == QStringLiteral("oringe"),
        QStringLiteral("不支持的轨迹导出格式：%1").arg(format));

    const auto points = record.value("points").toArray();
    require(!points.isEmpty(), QStringLiteral("当前没有可导出的轨迹点"));

    if(kind == QStringLiteral("oringe")) {
        if(!candidateArchiveBytes.isEmpty()) {
            QJsonParseError err;
            const auto doc = QJsonDocument::fromJson(candidateArchiveBytes, &err);
            require(err.error == QJsonParseError::NoError && doc.isObject() &&
                doc.object().value("candidate_format").toString() == QStringLiteral("rws.free.oringe"),
                QStringLiteral("保存的 free.oringe.txt 候选档案格式无效"));
            return candidateArchiveBytes;
        }
        QJsonObject archive = record;
        archive["candidate_format"] = QStringLiteral("rws.free.oringe");
        archive["candidate_format_version"] = 1;
        archive["safe_pose_limit"] = 50;
        archive["qualified"] = false;
        archive["success"] = false;
        archive["status"] = QStringLiteral("candidate_unverified");
        QJsonArray layers;
        for(int i = 0; i < points.size(); ++i) {
            auto p = points[i].toObject();
            if(!p.contains("cnt")) p["cnt"] = cnt.enabled ? cnt.middle : 100;
            QJsonObject entry{
                {"original", true},
                {"source", QStringLiteral("original_input")},
                {"state", QStringLiteral("unverified")},
                {"cnt", p.value("cnt").toInt(100)},
                {"point", p},
                {"configurations", QJsonArray{}}
            };
            layers.append(QJsonObject{
                {"point_index", i},
                {"control_id", p.value("collision_control_id").toInt(i)},
                {"poses", QJsonArray{entry}}
            });
        }
        archive["candidate_layers"] = layers;
        return QJsonDocument(archive).toJson(QJsonDocument::Compact);
    }

    QJsonObject exportRecord = record;
    QJsonArray sanitizedPoints = points;
    QString fallbackConfig;
    for(int i = 0; i < sanitizedPoints.size(); ++i) {
        const auto cfg = sanitizedPoints[i].toObject().value("source").toObject().value("configuration").toString();
        if(!cfg.isEmpty()) { fallbackConfig = cfg; break; }
    }

    double lastExportTime = -1.0;
    for(int i = 0; i < sanitizedPoints.size(); ++i) {
        auto p = sanitizedPoints[i].toObject();
        auto src = p.value("source").toObject();
        if(p.contains("spray") && !p.contains("spray_distance_mm")) {
            p["spray_distance_mm"] = p.value("spray").toObject().value("distance_mm");
        }
        if(kind == QStringLiteral("paq") || kind == QStringLiteral("txt")) {
            auto cols = src.value("columns").toArray();
            double candidateTime = (cols.size() == 5 && cols[2].isDouble())
                ? cols[2].toDouble()
                : p.value("time_s").toDouble(i == 0 ? 0.0 : lastExportTime + 0.035);
            if(!std::isfinite(candidateTime) || candidateTime < 0.0) candidateTime = 0.0;
            if(i > 0 && candidateTime <= lastExportTime) {
                double step = 0.035;
                const auto curPos = p.value("position_m").toArray();
                const auto prevPos = sanitizedPoints[i - 1].toObject().value("position_m").toArray();
                if(curPos.size() == 3 && prevPos.size() == 3) {
                    const Eigen::Vector3d delta(
                        curPos[0].toDouble() - prevPos[0].toDouble(),
                        curPos[1].toDouble() - prevPos[1].toDouble(),
                        curPos[2].toDouble() - prevPos[2].toDouble());
                    const double spd = std::max(1.0, src.value("speed_mm_s").toDouble(500.0));
                    step = std::max(0.001, delta.norm() * 1000.0 / spd);
                }
                candidateTime = lastExportTime + step;
            }
            lastExportTime = candidateTime;
            p["time_s"] = candidateTime;
            if(cols.size() == 5) {
                cols[2] = candidateTime;
                src["columns"] = cols;
                p["source"] = src;
            }
        }
        if(kind == QStringLiteral("ls")) {
            if(src.contains("speed_mm_s")) {
                const double spd = src.value("speed_mm_s").toDouble(500.0);
                if(std::isfinite(spd) && (spd != std::floor(spd) || spd < 1.0 || spd > 2000.0)) {
                    src["speed_mm_s"] = std::clamp(std::round(spd), 1.0, 2000.0);
                    p["source"] = src;
                }
            }
            const auto sol = p.value("robot_solution").toObject();
            const auto qRad = sol.value("q_rad").toArray();
            if(qRad.size() == 6 && !configuration && !qualified) {
                p.remove("robot_solution");
            }
            if((!qualified || qRad.isEmpty()) && p.contains("original_pose") && !qualified) {
                p.remove("original_pose");
                p.remove("robot_solution");
                if(src.value("configuration").toString().isEmpty() && !fallbackConfig.isEmpty()) {
                    src["configuration"] = fallbackConfig;
                    p["source"] = src;
                }
            }
        }
        sanitizedPoints[i] = p;
    }
    exportRecord["points"] = sanitizedPoints;

    const QString effectiveFormat = kind == QStringLiteral("paq") ? QStringLiteral("txt") : kind;
    const QString safeLsName = sanitizeFanucProgramName(programName);
    QString content = rws_native_program::exportTrajectoryFile(
        exportRecord, effectiveFormat, safeLsName, configuration, cnt);

    if(!qualified) {
        QJsonObject counts;
        for(const char* key : {"collision_intervals", "collision_samples", "unknown_samples", "ik_failed_samples"}) {
            counts[QLatin1String(key)] = validationSummary.contains(QLatin1String(key))
                ? validationSummary.value(QLatin1String(key))
                : QJsonValue(QJsonValue::Null);
        }
        const QString note = QString::fromUtf8(QJsonDocument(QJsonObject{
            {"status", QStringLiteral("candidate_unverified")},
            {"qualified", false},
            {"counts", counts}
        }).toJson(QJsonDocument::Compact));

        if(kind == QStringLiteral("ls")) {
            QStringList comments{QStringLiteral("RWS_STATUS candidate_unverified")};
            QString sanitizedNote = note;
            sanitizedNote.replace(';', ',');
            for(int pos = 0; pos < sanitizedNote.size(); pos += 60) {
                comments.append(QStringLiteral("RWS_SNAPSHOT ") + sanitizedNote.mid(pos, 60));
            }
            renumberLsLines(content, comments);
        } else if(kind == QStringLiteral("mod")) {
            content.prepend(QStringLiteral("! RWS_STATUS %1\n").arg(note));
        } else {
            content.prepend(QStringLiteral("# RWS_STATUS %1\n").arg(note));
        }
    }
    return content.toUtf8();
}

} // namespace rws_native_planning
