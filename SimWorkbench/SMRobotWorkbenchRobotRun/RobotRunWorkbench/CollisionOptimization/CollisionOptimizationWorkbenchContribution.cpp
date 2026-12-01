#include "../MotionControl/RobotRunWorkbenchLifecycle.h"
#include "CollisionOptimizationModuleController.h"
#include "CollisionOptimizationPanel.h"
#include "RobotQtViewerDocumentViewRegistry.h"
#include <QScrollArea>
#include <QSizePolicy>

namespace robot_qt_viewer {
namespace {
class CollisionOptimizationLifecycle final : public IRobotQtViewerWorkbenchLifecycle {
public:
    explicit CollisionOptimizationLifecycle(CollisionOptimizationModuleController& controller) : m_controller(controller) {}
    RobotQtViewerWorkbenchTransitionResult activate(const RobotQtViewerWorkbenchActivationContext&) override {
        m_controller.activate();
        return workbenchTransitionSucceeded();
    }
    RobotQtViewerWorkbenchTransitionResult prepareDeactivate(const RobotQtViewerWorkbenchTransitionContext&) override {
        return workbenchTransitionSucceeded();
    }
    RobotQtViewerWorkbenchTransitionResult deactivate(const RobotQtViewerWorkbenchTransitionContext&) override {
        m_controller.deactivate();
        return workbenchTransitionSucceeded();
    }
    void releaseProject(const RobotQtViewerWorkbenchProjectReleaseContext&) noexcept override { m_controller.deactivate(); }
    void shutdown(const RobotQtViewerWorkbenchShutdownContext&) noexcept override { m_controller.deactivate(); }
private:
    CollisionOptimizationModuleController& m_controller;
};
}

QString collisionOptimizationWorkbenchId()
{
    return QStringLiteral("smrobot.mode.collision-optimization");
}

bool registerCollisionOptimizationWorkbench(RobotQtViewerWorkbenchPackageRegistry& catalog, const QString& packageId)
{
    auto descriptor = robotQtViewerWorkbenchDescriptor(RobotQtViewerWorkbenchKind::Collision);
    descriptor.id = collisionOptimizationWorkbenchId();
    descriptor.displayName = descriptor.rightPanelTitle = QStringLiteral("碰撞优化");
    descriptor.defaultViewportMode = RobotQtViewerViewportInteractionMode::Browse;
    descriptor.collisionActions = false;
    descriptor.collisionTreeProjection = false;
    return catalog.registerWorkbench(makeRobotQtViewerWorkbench(packageId, descriptor,
        QStringLiteral("collisionOptimizationWorkbench"), 41, {},
        {robotQtViewerWorkbenchId(RobotQtViewerWorkbenchKind::Browse)}));
}

RobotQtViewerWorkbenchRuntimeContributionFactoryDesc makeCollisionOptimizationWorkbenchFactory(
    RobotQtViewerDocumentContext& context, RobotQtViewerDocumentViewRegistry& registry,
    std::function<void(std::function<void(const QString&)>)> bindSelect)
{
    const auto id = collisionOptimizationWorkbenchId();
    return {id, [id, &context, &registry, bindSelect = std::move(bindSelect)](QWidget* parent) {
        auto* scroll = new QScrollArea(parent);
        scroll->setObjectName("collisionOptimizationScrollArea");
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        auto* panel = new CollisionOptimizationPanel(scroll);
        panel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        scroll->setWidget(panel);
        auto* controller = new CollisionOptimizationModuleController(*panel, context);
        registry.registerModule(QStringLiteral("collisionOptimization"), controller,
            [controller](const RobotQtViewerEvent& event) { controller->handleEvent(event); },
            { RobotQtViewerEventKind::ProjectOpened, RobotQtViewerEventKind::ProjectDocumentChanged,
              RobotQtViewerEventKind::ToolSetupChanged, RobotQtViewerEventKind::AttachmentChanged,
              RobotQtViewerEventKind::CollisionChanged, RobotQtViewerEventKind::ViewportPreviewChanged,
              RobotQtViewerEventKind::ViewportReloaded });
        if(bindSelect) bindSelect([controller](const QString& trajectory) { controller->selectTrajectory(trajectory); });
        auto language = std::make_unique<RobotQtViewerWidgetLanguageParticipant>();
        language->addRoot(*panel);
        return std::make_unique<RobotQtViewerBasicWorkbenchRuntimeContribution>(id,
            [scroll] { return scroll; }, std::make_unique<CollisionOptimizationLifecycle>(*controller),
            RobotQtViewerWorkbenchLifecyclePolicy{RobotQtViewerWorkbenchExecutionPolicy::MustQuiesce,
                RobotQtViewerWorkbenchReactivationPolicy::ManualResume},
            std::move(language), false, RobotQtViewerWorkbenchRuntimeContribution::PanelTitleResolver{},
            [&registry, controller, scroll, bindSelect] {
                if(bindSelect) bindSelect({});
                registry.unregisterModule(controller);
                delete scroll;
            });
    }};
}
}
