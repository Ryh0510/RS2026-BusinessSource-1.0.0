#pragma once

#include <SimulationProject/ProjectAttachmentCommands.h>

namespace robot_qt_viewer
{
    // Move the source entity into its attachment. Only editing metadata is retained;
    // no hidden SceneObject (and therefore no second render/collision node) remains.
    bool consumeMountedToolSources(simulation_project::ProjectDocument& document);
    void reuseDetachedToolAsset(simulation_project::ProjectDocument& document,
        const std::string& sourceObjectId, simulation_project::BindFramesResult& binding);

    simulation_project::AttachmentUnbindResult detachMountedTool(
        simulation_project::ProjectDocument& document,
        const std::string& attachmentId,
        const simulation_project::TransformDesc& worldVisual);
}
