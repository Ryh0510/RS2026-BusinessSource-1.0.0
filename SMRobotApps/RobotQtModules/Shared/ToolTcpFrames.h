#pragma once
#include <SimulationProject/ProjectDocument.h>
#include <algorithm>
#include <utility>
#include <string>

namespace robot_qt_viewer {
// A single legacy TCP need not have the primary flag. Multiple TCPs require exactly one.
template<class Frames> auto activeTcp(Frames& frames) -> decltype(frames.begin())
{
    auto selected = frames.end();
    int count = 0, primaries = 0;
    for(auto it = frames.begin(); it != frames.end(); ++it) {
        if(it->frameType != "tcp") continue;
        ++count;
        if(it->primary) ++primaries;
        if(count == 1 || it->primary) selected = it;
    }
    return count == 1 || primaries == 1 ? selected : frames.end();
}
inline std::string tcpStateKey(const std::string& asset, const std::string& frame)
{
    return "tooltcp:" + std::to_string(asset.size()) + ":" + asset + ":" + frame;
}

// Editing an installed instance isolates it from other installations of the same definition.
template<class Service> auto* editableMountedTool(Service& service, simulation_project::MountedAttachmentDesc& attachment)
{
    auto& doc = service.document();
    const auto oldId = attachment.assetId;
    auto* asset = service.findAttachmentAsset(oldId);
    if(!asset || std::count_if(doc.mountedAttachments.begin(), doc.mountedAttachments.end(),
        [&](const auto& item){return item.assetId == oldId;}) < 2) return asset;
    auto copy = *asset;
    copy.id = service.makeUniqueId(oldId + "_tcp");
    for(const auto& frame : copy.functionalFrames) {
        if(frame.frameType != "tcp") continue;
        for(const std::string prefix : {"rws.frame.", "rws.tcp."}) {
            const auto oldKey = prefix + tcpStateKey(oldId,frame.id);
            auto found = std::find_if(doc.extensions.begin(), doc.extensions.end(), [&](const auto& e){return e.key == oldKey;});
            if(found != doc.extensions.end()) {
                auto ext = *found;
                ext.key = prefix + tcpStateKey(copy.id,frame.id);
                doc.extensions.push_back(std::move(ext));
            }
        }
    }
    attachment.assetId = copy.id;
    doc.attachmentAssets.push_back(std::move(copy));
    return &doc.attachmentAssets.back();
}
}
