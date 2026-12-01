#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include <QJsonArray>
#include <QJsonDocument>
#include <algorithm>
#include <QRegularExpression>
#include <cmath>
#include <stdexcept>

namespace rws_native_program {
std::vector<ProgramDemoMove> readProgramTrajectoryMoves(const QJsonObject& record,
    const Eigen::Isometry3d& worldFromFrame) {
    std::vector<ProgramDemoMove> moves;
    const auto points=record.value("points").toArray();
    int uf=-1,ut=-1;
    for(const auto& entry:points) {
        const auto point=entry.toObject(),source=point.value("source").toObject();
        const auto xyz=point.value("position_m").toArray(),rotation=point.value("quaternion_xyzw").toArray();
        if(xyz.size()!=3 || rotation.size()!=4) throw std::runtime_error("Missing program target pose");
        for(const auto& v:xyz)if(!v.isDouble() || !std::isfinite(v.toDouble()))throw std::runtime_error("Invalid target position");
        for(const auto& v:rotation)if(!v.isDouble() || !std::isfinite(v.toDouble()))throw std::runtime_error("Invalid target quaternion");
        Eigen::Quaterniond q(rotation[3].toDouble(),rotation[0].toDouble(),rotation[1].toDouble(),rotation[2].toDouble());
        if(std::abs(q.norm()-1)>1e-5)throw std::runtime_error("Non-unit target quaternion");
        ProgramDemoMove move;
        move.target=source.value("target").toInt(int(moves.size()+1));
        move.pose.translation()=Eigen::Vector3d(xyz[0].toDouble(),xyz[1].toDouble(),xyz[2].toDouble());
        move.pose.linear()=q.toRotationMatrix();move.pose=worldFromFrame*move.pose;
        // Original LS metadata survives the legacy linear_only snapshot.
        const auto motion=source.value("motion").toString(point.value("motion").toString("L")).toUpper();
        if(motion!="L" && motion!="J")throw std::runtime_error("Unsupported motion at P["+std::to_string(move.target)+"]");
        move.motion=motion=="J"?'J':'L';
        const auto unit=source.value("speed_unit").toString(move.motion=='J'?"%":"mm/sec").toLower();
        if((move.motion=='J' && unit!="%") || (move.motion=='L' && unit!="mm/sec" && unit!="mm/s"))
            throw std::runtime_error("Invalid speed units at P["+std::to_string(move.target)+"]");
        move.speed=source.value("speed").toDouble(source.value("speed_mm_s").toDouble(move.motion=='J'?10:50));
        move.accPercent=source.value("acc_percent").toInt(100);
        if(move.accPercent<=0)throw std::runtime_error("Invalid ACC at P["+std::to_string(move.target)+"]");
        if(!std::isfinite(move.speed) || move.speed<=0 || (move.motion=='J' && move.speed>100))
            throw std::runtime_error("Invalid speed at P["+std::to_string(move.target)+"]");
        const auto termination=source.value("termination").toString("FINE").toUpper();
        if(termination=="FINE")move.fine=true;
        else {
            const auto match=QRegularExpression("^CNT([0-9]{1,3})$").match(termination);
            if(!match.hasMatch() || match.captured(1).toInt()>100)throw std::runtime_error("Invalid CNT at P["+std::to_string(move.target)+"]");
            move.fine=false;move.cnt=match.captured(1).toDouble();
        }
        if(source.contains("user_frame") && source.contains("tool_number")) {
            const int nextUf=source.value("user_frame").toInt(),nextUt=source.value("tool_number").toInt();
            if(uf>=0 && (uf!=nextUf || ut!=nextUt))throw std::runtime_error("Multiple UF/UT contexts are unsupported");
            uf=nextUf;ut=nextUt;
        }
        moves.push_back(std::move(move));
    }
    if(moves.empty())throw std::runtime_error("No program moves");
    return moves;
}


}

namespace rws_native_program {
namespace {
QJsonObject decodeRecord(const simulation_project::ProjectExtensionDesc& extension) {
    return QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object();
}

simulation_project::ProjectExtensionDesc encodeRecord(const std::string& key, const QJsonObject& record) {
    simulation_project::ProjectExtensionDesc extension;
    extension.key = key;
    extension.version = 1;
    extension.serializedPayload = QJsonDocument(record).toJson(QJsonDocument::Compact).toStdString();
    return extension;
}
} // namespace

QJsonObject readRunTrajectoryRecord(const simulation_project::ProjectDocument& document, const std::string& key) {
    const auto found = std::find_if(document.extensions.rbegin(), document.extensions.rend(),
        [&](const auto& extension) { return extension.key == key; });
    return found == document.extensions.rend() ? QJsonObject{} : decodeRecord(*found);
}

std::vector<std::pair<QString, QJsonObject>> listRunTrajectoryRecords(const simulation_project::ProjectDocument& document) {
    std::vector<std::pair<QString, QJsonObject>> records;
    for (const auto& extension : document.extensions) {
        if (extension.key.rfind("rws.trajectory.", 0) == 0)
            records.emplace_back(QString::fromStdString(extension.key), decodeRecord(extension));
    }
    return records;
}

void appendRunTrajectoryRecord(simulation_project::ProjectDocument& document, const std::string& key, const QJsonObject& record) {
    document.extensions.push_back(encodeRecord(key, record));
}

void upsertRunTrajectoryRecord(simulation_project::ProjectDocument& document, const std::string& key, const QJsonObject& record) {
    const auto found = std::find_if(document.extensions.begin(), document.extensions.end(),
        [&](const auto& extension) { return extension.key == key; });
    if (found == document.extensions.end())
        appendRunTrajectoryRecord(document, key, record);
    else
        *found = encodeRecord(key, record);
}
} // namespace rws_native_program
