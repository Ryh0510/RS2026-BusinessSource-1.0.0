#pragma once
#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <cmath>

namespace spray_preview {
inline bool vector3(const QJsonArray& value) {
    if(value.size()!=3)return false;
    for(const auto& v:value)if(!v.isDouble() || !std::isfinite(v.toDouble()))return false;
    return true;
}
// Display references only: never create a source pose for a generated control.
inline bool references(const QJsonObject& point,QJsonArray& input,QJsonArray& target,QString& error) {
    const auto spray=point.value("spray").toObject();
    for(const auto* key:{"source_position_mm","original_tcp_position_mm"}) {
        if(spray.contains(key) && !vector3(spray.value(key).toArray())) {
            error="Invalid explicit spray reference points";return false;
        }
    }
    input=spray.value("source_position_mm").toArray();
    if(input.isEmpty())input=spray.value("original_tcp_position_mm").toArray();
    target=spray.value("target_mm").toArray();
    if(!vector3(target)){error="Invalid spray reference target";return false;}
    const auto insertion=point.value("source").toObject().value("sparse_insertion").toObject();
    const auto edge=insertion.value("original_edge");
    const auto fraction=insertion.value("fraction");
    const bool legacyInserted=point.value("point_type").toInt(-1)==2 &&
        spray.value("fixed_target").isBool() && !spray.value("fixed_target").toBool() &&
        insertion.value("version").toInt(-1)==1 && edge.isDouble() &&
        std::isfinite(edge.toDouble()) && edge.toDouble()>=0 && std::floor(edge.toDouble())==edge.toDouble() &&
        fraction.isDouble() && fraction.toDouble()>0 && fraction.toDouble()<1 &&
        !spray.contains("source_position_mm") && !spray.contains("original_tcp_position_mm");
    if(legacyInserted)return true; // Such controls have no original input marker to draw.
    if(!vector3(input)){error="Invalid spray reference points";return false;}
    return true;
}
}
