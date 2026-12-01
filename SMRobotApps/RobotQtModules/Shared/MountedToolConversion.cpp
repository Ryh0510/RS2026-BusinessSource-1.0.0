#include "MountedToolConversion.h"
#include "SceneEntitySemantics.h"
#include <SimulationProject/ProjectAttachmentEditor.h>

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <Eigen/Geometry>

namespace
{
    using namespace simulation_project;
    const std::string metadataPrefix = "rws.assembly.mountedObject.";
    const std::string detachedPrefix = "rws.assembly.detachedAsset.";

    Eigen::Isometry3d matrix(const TransformDesc& t)
    {
        auto m = Eigen::Isometry3d::Identity();
        m.translate(Eigen::Vector3d(t.x, t.y, t.z));
        m.rotate(Eigen::AngleAxisd(t.yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(t.pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(t.roll, Eigen::Vector3d::UnitX()));
        return m;
    }

    TransformDesc description(const Eigen::Isometry3d& m)
    {
        const Eigen::Vector3d rpy = m.linear().eulerAngles(2, 1, 0);
        return {m.translation().x(), m.translation().y(), m.translation().z(),
            rpy[2], rpy[1], rpy[0]};
    }

    QJsonObject transformJson(const TransformDesc& t)
    {
        return {{"x", t.x}, {"y", t.y}, {"z", t.z},
            {"roll", t.roll}, {"pitch", t.pitch}, {"yaw", t.yaw}};
    }

    TransformDesc readTransform(const QJsonObject& t)
    {
        return {t["x"].toDouble(), t["y"].toDouble(), t["z"].toDouble(),
            t["roll"].toDouble(), t["pitch"].toDouble(), t["yaw"].toDouble()};
    }

    // Source and attachment use the same geometry coordinates. These references
    // must follow the entity transition, rather than silently dropping collision rules.
    void remapReferences(ProjectDocument& d, const std::string& from,
        const std::string& to, bool attaching, const Eigen::Isometry3d& targetFromSource)
    {
        auto replace = [&](std::string& id) { if(id == from) id = to; };
        auto endpoint = [&](auto& e) {
            if(attaching && e.objectId == from) { e.objectId.clear(); e.attachmentId = to; }
            else if(!attaching && e.attachmentId == from) { e.attachmentId.clear(); e.objectId = to; }
        };
        for(auto& s : d.collision.selectionSets) for(auto& m : s.members) endpoint(m);
        for(auto& detector : d.collision.detectors) {
            for(auto& b : detector.modelBindings) endpoint(b);
            for(auto& t : detector.targets) replace(t.objectId);
            for(auto& g : detector.pairGenerators) {
                replace(g.objectId); replace(g.objectA); replace(g.objectB);
            }
        }
        for(auto& o : d.collision.objectOverrides) {
            if(o.objectId != from) continue;
            o.objectId = to;
            for(auto& element : o.elements)
                element.localTransform = description(targetFromSource * matrix(element.localTransform));
        }
        for(auto& s : d.collision.objectModelSelections) replace(s.objectId);
        for(auto& p : d.collision.query.robotObjectPairs) replace(p.objectId);
        for(auto& p : d.collision.allowedPairs) { replace(p.bodyA); replace(p.bodyB); }
        for(auto& m : d.assetStore.collisionModels) {
            const bool matches = attaching ? m.target.objectId == from : m.target.attachmentId == from;
            endpoint(m.target);
            if(matches) m.target.kind = attaching ? "attachment" : "object";
        }
    }
}

namespace robot_qt_viewer
{
    void reuseDetachedToolAsset(simulation_project::ProjectDocument& d,
        const std::string& sourceId, simulation_project::BindFramesResult& binding)
    {
        const auto link = std::find_if(d.extensions.begin(), d.extensions.end(),
            [&](const auto& e) { return e.key == detachedPrefix + sourceId; });
        if(link == d.extensions.end()) return;
        const auto previous = std::find_if(d.attachmentAssets.begin(), d.attachmentAssets.end(),
            [&](const auto& a) { return a.id == link->serializedPayload; });
        const auto generated = std::find_if(d.attachmentAssets.begin(), d.attachmentAssets.end(),
            [&](const auto& a) { return a.id == binding.assetId; });
        if(previous == d.attachmentAssets.end() || generated == d.attachmentAssets.end() ||
            attachmentRole(*previous) != "tool" || attachmentRole(*generated) != "tool" ||
            previous == generated || previous->visualPath != generated->visualPath) return;
        const Eigen::Isometry3d correction = matrix(generated->assetMountToVisual) * matrix(previous->assetMountToVisual).inverse();
        auto replacement = *previous;
        replacement.assetMountToVisual = generated->assetMountToVisual;
        replacement.visualScale = generated->visualScale;
        const auto source = std::find_if(d.objects.begin(), d.objects.end(),
            [&](const auto& o) { return o.id == sourceId; });
        for(auto& frame : replacement.functionalFrames) {
            frame.assetMountToFrame = description(correction * matrix(frame.assetMountToFrame));
            if(source == d.objects.end()) continue;
            const auto editedFrame = std::find_if(source->objectFrames.begin(), source->objectFrames.end(),
                [&](const auto& f) { return f.id == frame.id; });
            if(editedFrame != source->objectFrames.end())
                frame.assetMountToFrame = description(matrix(replacement.assetMountToVisual) * matrix(editedFrame->objectToFrame));
        }
        const bool shared = std::any_of(d.mountedAttachments.begin(), d.mountedAttachments.end(),
            [&](const auto& a) { return a.assetId == previous->id; });
        if(shared) {
            replacement.id = generated->id;
            *generated = replacement;
        } else {
            const std::string generatedId = generated->id;
            *previous = replacement;
            for(auto& a : d.mountedAttachments) if(a.id == binding.attachmentId) a.assetId = replacement.id;
            binding.assetId = replacement.id;
            d.attachmentAssets.erase(std::remove_if(d.attachmentAssets.begin(), d.attachmentAssets.end(),
                [&](const auto& a) { return a.id == generatedId; }), d.attachmentAssets.end());
        }
        d.extensions.erase(link);
    }

    bool consumeMountedToolSources(simulation_project::ProjectDocument& d)
    {
        bool changed = false;
        for(auto& a : d.mountedAttachments) {
            if(a.sourceObjectId.empty()) continue;
            const auto source = std::find_if(d.objects.begin(), d.objects.end(),
                [&](const auto& o) { return o.id == a.sourceObjectId; });
            const auto asset = std::find_if(d.attachmentAssets.begin(), d.attachmentAssets.end(),
                [&](const auto& x) { return x.id == a.assetId; });
            // Ambiguous old scenes need an explicit user edit, not data loss.
            if(source == d.objects.end() || asset == d.attachmentAssets.end() ||
                attachmentRole(*asset) != "tool" ||
                source->visible || source->collisionEnabled ||
                source->sourcePath != asset->visualPath ||
                std::count_if(d.mountedAttachments.begin(), d.mountedAttachments.end(),
                    [&](const auto& x) { return x.sourceObjectId == source->id; }) != 1) continue;
            QJsonArray frames;
            for(const auto& f : source->objectFrames) frames.append(QJsonObject{
                {"id", QString::fromStdString(f.id)}, {"name", QString::fromStdString(f.name)},
                {"transform", transformJson(f.objectToFrame)}, {"visible", f.visible}});
            QJsonObject metadata{{"id", QString::fromStdString(source->id)},
                {"name", QString::fromStdString(source->name)},
                {"objectType", QStringLiteral("tool")},
                {"collisionScale", source->collisionScale}, {"frames", frames}};
            const std::string key = metadataPrefix + a.id;
            auto extension = std::find_if(d.extensions.begin(), d.extensions.end(),
                [&](const auto& e) { return e.key == key; });
            const std::string payload = QJsonDocument(metadata).toJson(QJsonDocument::Compact).toStdString();
            if(extension == d.extensions.end()) d.extensions.push_back({key, 1, payload});
            else { extension->version = 1; extension->serializedPayload = payload; }
            const std::string sourceId = source->id;
            remapReferences(d, sourceId, a.id, true, matrix(asset->assetMountToVisual));
            d.objects.erase(source);
            a.sourceObjectId.clear();
            a.sourceObjectFrameId.clear();
            changed = true;
        }
        return changed;
    }

    simulation_project::AttachmentUnbindResult detachMountedTool(
        simulation_project::ProjectDocument& document, const std::string& attachmentId,
        const simulation_project::TransformDesc& worldVisual)
    {
        using namespace simulation_project;
        // Keep failure atomic, including legacy migration and asset removal.
        ProjectDocument d = document;
        consumeMountedToolSources(d);
        const auto a = std::find_if(d.mountedAttachments.begin(), d.mountedAttachments.end(),
            [&](const auto& x) { return x.id == attachmentId; });
        if(a == d.mountedAttachments.end()) return {{false, false, "Mounted attachment not found"}};
        const auto asset = std::find_if(d.attachmentAssets.begin(), d.attachmentAssets.end(),
            [&](const auto& x) { return x.id == a->assetId; });
        if(asset == d.attachmentAssets.end()) return {{false, false, "Attachment asset not found"}};
        if(attachmentRole(*asset) != "tool") return {{false, false, "This conversion is only for mounted tools"}};
        if(!a->sourceObjectId.empty())
            return {{false, false, "Ambiguous source object; resolve the shared binding before detaching"}};
        SceneObjectDesc object;
        object.id = attachmentId;
        object.name = asset->name;
        object.objectType = "tool";
        object.sourcePath = asset->visualPath;
        object.visualScale = asset->visualScale;
        object.collisionScale = asset->visualScale;
        object.transform = worldVisual;
        object.visible = a->visible;
        object.collisionEnabled = a->enabled;
        const std::string detachedAssetId = asset->id;
        const std::string key = metadataPrefix + attachmentId;
        const auto metadata = std::find_if(d.extensions.begin(), d.extensions.end(),
            [&](const auto& e) { return e.key == key; });
        if(metadata != d.extensions.end()) {
            QJsonParseError error;
            const auto json = QJsonDocument::fromJson(
                QByteArray::fromStdString(metadata->serializedPayload), &error);
            if(metadata->version != 1 || error.error != QJsonParseError::NoError || !json.isObject())
                return {{false, false, "Invalid mounted object editing metadata"}};
            const auto m = json.object();
            object.id = m["id"].toString().toStdString();
            if(object.name.empty()) object.name = m["name"].toString().toStdString();
            object.objectType = m["objectType"].toString().toStdString();
            object.collisionScale = m["collisionScale"].toDouble(object.visualScale);
            for(const auto& value : m["frames"].toArray()) {
                const auto f = value.toObject();
                object.objectFrames.push_back({f["id"].toString().toStdString(),
                    f["name"].toString().toStdString(), readTransform(f["transform"].toObject()),
                    f["visible"].toBool()});
            }
        }
        const std::string baseId = object.id.empty() ? attachmentId : object.id;
        object.id = ProjectAttachmentEditor(d).makeUniqueId(baseId);
        // Functional frames belong to the retained tool definition, not to a
        // discarded hidden object. Express them relative to the detached mesh.
        for(const auto& f : asset->functionalFrames) {
            const auto local = description(matrix(asset->assetMountToVisual).inverse() * matrix(f.assetMountToFrame));
            const auto existing = std::find_if(object.objectFrames.begin(), object.objectFrames.end(),
                [&](const auto& x) { return x.id == f.id; });
            if(existing != object.objectFrames.end()) existing->objectToFrame = local;
            else object.objectFrames.push_back({f.id, f.name, local, false});
        }
        d.objects.push_back(object);
        remapReferences(d, attachmentId, object.id, false, matrix(asset->assetMountToVisual).inverse());
        AttachmentUnbindRequest request;
        request.attachmentId = attachmentId;
        request.restoreSourceObject = false;
        // Keep the asset's TCP/sensor definition available for reattachment.
        request.removeUnusedAsset = false;
        auto result = ProjectAttachmentCommands(d).unbindAttachment(request);
        if(!result.success) return result;
        d.extensions.erase(std::remove_if(d.extensions.begin(), d.extensions.end(),
            [&](const auto& e) { return e.key == key; }), d.extensions.end());
        d.extensions.push_back({detachedPrefix + object.id, 1, detachedAssetId});
        result.restoredSourceObjectId = object.id;
        document = std::move(d);
        return result;
    }
}
