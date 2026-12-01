#pragma once

#include <QJsonArray>
#include <QJsonObject>

namespace robot_qt_viewer::detail {

// Eligibility to reuse geometry, not validation results. Cached-only independent
// screening supplies every tested joint state explicitly, just like path anchors.
// The bridge still owns and hashes the scene/assets; native validation rejects
// malformed roots and applies the current FK/limits/collision/clearance gates.
inline bool hasExplicitPlanningStates(const QJsonObject& request)
{
    const bool cachedOnly = request.value("ik_cached_candidates_only").toBool();
    const bool independentScreen = cachedOnly &&
        request.value("control_points_only").toBool() &&
        request.value("independent_points_only").toBool();
    return independentScreen ||
        (cachedOnly && request.value("sparse_collision_only").toBool()) ||
        !request.value("interior_probe_anchors").toArray().isEmpty();
}

} // namespace robot_qt_viewer::detail
