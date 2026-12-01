#pragma once
#include <QString>

namespace robot_qt_viewer {
class RobotQtViewerDocumentContext;
struct PlanningDataSnapshot;
enum class FreeformTrajectoryHandoff { Retain, RobotRun, CoatingAnalysis };
inline constexpr char freeformCoatingHandoffSource[] = "freeform.coatingTrajectoryHandoff";
// Planning uses model coordinates at WORLD origin. Other workbenches use USER.
// Only workpieces registered by the planning workbench are moved on Robot Run entry.
bool placeFreeformWorkpieces(RobotQtViewerDocumentContext& context, bool planning, QString& error,
    const PlanningDataSnapshot* trajectory = nullptr,
    FreeformTrajectoryHandoff handoff = FreeformTrajectoryHandoff::Retain);
}
