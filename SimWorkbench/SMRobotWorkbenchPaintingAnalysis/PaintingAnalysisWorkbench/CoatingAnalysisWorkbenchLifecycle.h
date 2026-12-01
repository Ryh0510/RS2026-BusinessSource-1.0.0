#pragma once

#include "RobotQtViewerWorkbenchLifecycle.h"
#include "RobotQtViewerWorkbenchContribution.h"
#include "RobotQtViewerWorkbenchPackageRegistry.h"

#include <QPoint>

#include <functional>

class QObject;
class QWidget;
class QMenu;

namespace robot_qt_viewer
{
    class RobotQtViewerDocumentContext;
    class RobotQtViewerDocumentViewRegistry;
    class CoatingAnalysisModuleController;

    struct PaintingAnalysisWorkbenchComposition
    {
        using SurfaceHoverHandler =
            std::function<void(const QString&, double, double, double, double, const QPoint&, bool)>;

        RobotQtViewerDocumentContext* documentContext = nullptr;
        RobotQtViewerDocumentViewRegistry* documentViewRegistry = nullptr;
        QObject* dataSource = nullptr;
        QWidget* overlayParent = nullptr;
        QWidget* tooltipViewport = nullptr;
        std::function<void(const QString&, int)> showStatus;
        std::function<void(QObject&, SurfaceHoverHandler)> connectSurfaceHover;
        std::function<void(QWidget*)> bindLegendOverlay;
        std::function<void(QWidget*)> installLeftPanel;
        std::function<void(CoatingAnalysisModuleController&)> bindViewportInteractions;
        std::function<void(const QString&)> showSpeedOptimizationOutput;
    };

    class CoatingAnalysisWorkbenchLifecycle final : public IRobotQtViewerWorkbenchLifecycle
    {
    public:
        explicit CoatingAnalysisWorkbenchLifecycle(
            CoatingAnalysisModuleController& controller);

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
        CoatingAnalysisModuleController& m_controller;
    };

    QString passSpeedOptimizationWorkbenchId();
    bool registerPaintingAnalysisWorkbenchContribution(
        RobotQtViewerWorkbenchPackageRegistry& catalog);
    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
        makePaintingAnalysisWorkbenchRuntimeContributionFactory(
            CoatingAnalysisModuleController& controller,
            QWidget& taskPanel,
            QObject& panelRoot,
            QObject& overlayRoot);
    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
        makeOwnedPaintingAnalysisWorkbenchRuntimeContributionFactory(
            PaintingAnalysisWorkbenchComposition composition);
    std::vector<RobotQtViewerWorkbenchRuntimeContributionFactoryDesc>
        makeOwnedPaintingAnalysisWorkbenchRuntimeContributionFactories(
            PaintingAnalysisWorkbenchComposition composition);
}
