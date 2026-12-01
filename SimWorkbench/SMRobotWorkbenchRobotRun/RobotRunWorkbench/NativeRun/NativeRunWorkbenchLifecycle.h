#pragma once

#include "RobotQtViewerWorkbenchLifecycle.h"
#include "RobotQtViewerWorkbenchContribution.h"
#include "RobotQtViewerWorkbenchPackageRegistry.h"
#include "RobotRunWorkbenchShellPort.h"

#include <functional>

class QObject;
class QDockWidget;
class QMainWindow;
class QWidget;

namespace robotruntime
{
    class IRobotRunService;
}

namespace robot_qt_viewer
{
    class RobotQtViewerDocumentContext;
    class RobotQtViewerDocumentViewRegistry;
    class NativeRunModuleController;

    struct NativeRunWorkbenchComposition
    {
        RobotQtViewerDocumentContext* documentContext = nullptr;
        RobotQtViewerDocumentViewRegistry* documentViewRegistry = nullptr;
        robotruntime::IRobotRunService* runService = nullptr;
        QMainWindow* mainWindow = nullptr;
        QString detailsTitle;
        std::function<void(const QString&, int)> showStatus;
        std::function<void(bool)> collisionQueriesChanged;
        std::function<void(bool)> collisionGeometryVisibilityChanged;
        std::function<void(bool)> detailsVisibilityChanged;
        std::function<void(QDockWidget*)> bindDetailsDock;
        std::function<void(RobotRunWorkbenchShellPort*)> bindShellPort;
        std::function<void(const QString&)> openCollisionOptimization;
    };

    class NativeRunWorkbenchLifecycle final : public IRobotQtViewerWorkbenchLifecycle
    {
    public:
        NativeRunWorkbenchLifecycle(
            NativeRunModuleController& controller,
            robotruntime::IRobotRunService& runService,
            QDockWidget* detailsDock = nullptr);

        RobotQtViewerWorkbenchTransitionResult prepareDeactivate(
            const RobotQtViewerWorkbenchTransitionContext& context) override;
        RobotQtViewerWorkbenchTransitionResult deactivate(
            const RobotQtViewerWorkbenchTransitionContext& context) override;
        RobotQtViewerWorkbenchTransitionResult activate(
            const RobotQtViewerWorkbenchActivationContext& context) override;
        void releaseProject(
            const RobotQtViewerWorkbenchProjectReleaseContext& context) noexcept override;
        void shutdown(
            const RobotQtViewerWorkbenchShutdownContext& context) noexcept override;

    private:
        RobotQtViewerWorkbenchTransitionResult quiesce();

        NativeRunModuleController& m_controller;
        robotruntime::IRobotRunService& m_runService;
        QDockWidget* m_detailsDock = nullptr;
        bool m_restoreDetails = false;
    };

    QString collisionOptimizationWorkbenchId();
    bool registerCollisionOptimizationWorkbench(RobotQtViewerWorkbenchPackageRegistry& catalog, const QString& packageId);
    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc makeCollisionOptimizationWorkbenchFactory(
        RobotQtViewerDocumentContext& context, RobotQtViewerDocumentViewRegistry& registry,
        std::function<void(std::function<void(const QString&)>)> bindSelect);

    QString nativeRunWorkbenchId();
    bool registerNativeRunWorkbenchContribution(
        RobotQtViewerWorkbenchPackageRegistry& catalog);
    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
        makeNativeRunWorkbenchRuntimeContributionFactory(
            NativeRunModuleController& controller,
            robotruntime::IRobotRunService& runService,
            QWidget& taskPanel,
            QObject& motionControlRoot,
            QObject* collisionDetailsRoot);
    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
        makeOwnedNativeRunWorkbenchRuntimeContributionFactory(
            NativeRunWorkbenchComposition composition);
}
