#include "TrajectoryOptimizationWorkbench.h"
#include "CoatingAnalysisWorkbenchLifecycle.h"

#include "CoatingAnalysisModuleController.h"
#include "CoatingAnalysisPanel.h"
#include "CoatingAnalysisTreePanel.h"
#include "CoatingAnalysisInfoPanel.h"
#include "CoatingAnalysisVisibilityBar.h"
#include "PlanningDataSource.h"
#include <QVBoxLayout>
#include "ThicknessLegendWidget.h"

#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentViewRegistry.h"

#include <QFrame>
#include <QScrollArea>
#include <QSizePolicy>
#include <QToolTip>

namespace robot_qt_viewer
{
    class CoatingLanguage final : public IRobotQtViewerLanguageParticipant {
    public:
        explicit CoatingLanguage(CoatingAnalysisModuleController& controller, ThicknessLegendWidget& legend):m_controller(controller),m_legend(legend){}
        void retranslateUi(const RobotQtViewerLocalizationService& localization) noexcept override {
            m_controller.setLanguageCode(localization.currentLanguageId()); m_legend.setLanguageCode(localization.currentLanguageId());
        }
    private: CoatingAnalysisModuleController& m_controller; ThicknessLegendWidget& m_legend;
    };

    class CoatingModeWorkbenchLifecycle final : public IRobotQtViewerWorkbenchLifecycle
    {
    public:
        CoatingModeWorkbenchLifecycle(
            CoatingAnalysisModuleController& controller,
            CoatingAnalysisMode targetMode)
            : m_controller(controller)
            , m_targetMode(targetMode)
        {
        }

        RobotQtViewerWorkbenchTransitionResult prepareDeactivate(
            const RobotQtViewerWorkbenchTransitionContext&) override
        {
            return workbenchTransitionSucceeded();
        }

        RobotQtViewerWorkbenchTransitionResult deactivate(
            const RobotQtViewerWorkbenchTransitionContext&) override
        {
            m_controller.deactivate();
            return workbenchTransitionSucceeded();
        }

        RobotQtViewerWorkbenchTransitionResult activate(
            const RobotQtViewerWorkbenchActivationContext&) override
        {
            m_controller.setAnalysisMode(m_targetMode);
            m_controller.activate();
            return workbenchTransitionSucceeded();
        }

        void releaseProject(
            const RobotQtViewerWorkbenchProjectReleaseContext&) noexcept override
        {
            m_controller.releaseProjectSession();
        }

        void shutdown(
            const RobotQtViewerWorkbenchShutdownContext&) noexcept override
        {
            m_controller.deactivate();
        }

    private:
        CoatingAnalysisModuleController& m_controller;
        CoatingAnalysisMode m_targetMode;
    };

    QString passSpeedOptimizationWorkbenchId()
    {
        return QStringLiteral("smrobot.mode.pass-speed-optimization");
    }

    std::vector<RobotQtViewerWorkbenchRuntimeContributionFactoryDesc>
    makeOwnedPaintingAnalysisWorkbenchRuntimeContributionFactories(
        PaintingAnalysisWorkbenchComposition composition)
    {
        struct SharedPaintingAnalysisUi
        {
            QScrollArea* panel = nullptr;
            QWidget* left = nullptr;
            ThicknessLegendWidget* legend = nullptr;
            CoatingAnalysisModuleController* controller = nullptr;
            RobotQtViewerDocumentViewRegistry* registry = nullptr;
            std::function<void(QWidget*)> bindLegendOverlay;

            ~SharedPaintingAnalysisUi()
            {
                if(registry != nullptr && controller != nullptr) {
                    registry->unregisterModule(controller);
                }
                if(bindLegendOverlay) {
                    bindLegendOverlay(nullptr);
                }
                delete left;
                delete legend;
                delete panel;
            }
        };

        auto sharedComposition =
            std::make_shared<PaintingAnalysisWorkbenchComposition>(std::move(composition));
        auto sharedUi = std::make_shared<std::shared_ptr<SharedPaintingAnalysisUi>>();

        auto ensureUi = [sharedComposition, sharedUi](QWidget* panelParent)
            -> std::shared_ptr<SharedPaintingAnalysisUi> {
            if(*sharedUi) {
                return *sharedUi;
            }
            if(panelParent == nullptr || sharedComposition->documentContext == nullptr ||
                sharedComposition->documentViewRegistry == nullptr ||
                sharedComposition->overlayParent == nullptr) {
                return {};
            }
            auto ui = std::make_shared<SharedPaintingAnalysisUi>();
            ui->registry = sharedComposition->documentViewRegistry;
            ui->bindLegendOverlay = sharedComposition->bindLegendOverlay;
            ui->panel = new QScrollArea(panelParent);
            ui->panel->setMinimumWidth(0);
            ui->panel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
            ui->panel->setWidgetResizable(true);
            ui->panel->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
            ui->panel->setFrameShape(QFrame::NoFrame);
            auto* container = new QWidget(ui->panel);
            auto* layout = new QVBoxLayout(container);
            auto* analysisPanel = new CoatingAnalysisPanel(container);
            if(sharedComposition->showSpeedOptimizationOutput) {
                QObject::connect(analysisPanel, &CoatingAnalysisPanel::speedOptimizationOutputRequested,
                    analysisPanel, sharedComposition->showSpeedOptimizationOutput);
            }
            auto* visibilityBar = new CoatingAnalysisVisibilityBar(container);
            ui->left = new QWidget(panelParent);
            auto* leftLayout = new QVBoxLayout(ui->left);
            auto* treePanel = new CoatingAnalysisTreePanel(ui->left);
            auto* infoPanel = new CoatingAnalysisInfoPanel(ui->left);
            leftLayout->addWidget(treePanel, 1);
            leftLayout->addWidget(infoPanel, 2);
            layout->addWidget(analysisPanel, 1);
            layout->addWidget(visibilityBar);
            if(sharedComposition->installLeftPanel) {
                sharedComposition->installLeftPanel(ui->left);
            }

            ui->controller = new CoatingAnalysisModuleController(
                *analysisPanel,
                *treePanel,
                *infoPanel,
                *visibilityBar,
                *sharedComposition->documentContext,
                ui->panel);
            if(sharedComposition->bindViewportInteractions) {
                sharedComposition->bindViewportInteractions(*ui->controller);
            }
            ui->legend = new ThicknessLegendWidget(sharedComposition->overlayParent);
            ui->legend->hide();
            ui->panel->setWidget(container);
            auto* source = qobject_cast<robot_qt_viewer::PlanningDataSource*>(
                sharedComposition->dataSource);
            if(source) {
                CoatingAnalysisModuleController* ctrl = ui->controller;
                auto synchronize = [ctrl](const robot_qt_viewer::PlanningDataSnapshot& snapshot) {
                    ctrl->synchronizePlanningData(snapshot);
                };
                QObject::connect(
                    source,
                    &robot_qt_viewer::PlanningDataSource::analysisSnapshotChanged,
                    ctrl,
                    synchronize);
                synchronize(source->analysisSnapshot());
            }
            QObject::connect(ui->legend, &ThicknessLegendWidget::rangeChangeRequested,
                ui->controller, &CoatingAnalysisModuleController::setThicknessDisplayRange);
            QObject::connect(ui->legend, &ThicknessLegendWidget::automaticRangeRequested,
                ui->controller, &CoatingAnalysisModuleController::resetThicknessDisplayRange);
            if(sharedComposition->bindLegendOverlay) {
                sharedComposition->bindLegendOverlay(ui->legend);
            }
            QObject::connect(
                ui->controller,
                &CoatingAnalysisModuleController::statusMessageRequested,
                ui->panel,
                [showStatus = sharedComposition->showStatus](const QString& message, int timeoutMs) {
                    if(showStatus) {
                        showStatus(message, timeoutMs);
                    }
                });
            ThicknessLegendWidget* legendPtr = ui->legend;
            QObject::connect(
                ui->controller,
                &CoatingAnalysisModuleController::thicknessLegendChanged,
                ui->panel,
                [legendPtr, bindLegend = sharedComposition->bindLegendOverlay](
                    bool visible,
                    double minimumMicrometers,
                    double maximumMicrometers, bool relativeError, bool editingEnabled) {
                    legendPtr->setRange(minimumMicrometers, maximumMicrometers);
                    legendPtr->setRelativeErrorMode(relativeError);
                    legendPtr->setEditingEnabled(editingEnabled);
                    legendPtr->setVisible(visible);
                    if(visible && bindLegend) {
                        bindLegend(legendPtr);
                    }
                });
            QWidget* const tooltipViewport = sharedComposition->tooltipViewport;
            QObject::connect(
                ui->controller,
                &CoatingAnalysisModuleController::thicknessToolTipRequested,
                ui->panel,
                [tooltipViewport](const QString& text, const QPoint& position, bool visible) {
                    if(!visible || text.isEmpty() || tooltipViewport == nullptr) {
                        QToolTip::hideText();
                        return;
                    }
                    QToolTip::showText(
                        tooltipViewport->mapToGlobal(position),
                        text,
                        tooltipViewport);
                });
            if(sharedComposition->connectSurfaceHover) {
                CoatingAnalysisModuleController* ctrl = ui->controller;
                sharedComposition->connectSurfaceHover(
                    *ui->panel,
                    [ctrl](
                        const QString& objectId,
                        double valueMeters,
                        double x, double y, double z,
                        const QPoint& position,
                        bool hit) {
                        ctrl->handleSurfaceScalarHover(
                            objectId, valueMeters, x, y, z, position, hit);
                    });
            }
            CoatingAnalysisModuleController* ctrl = ui->controller;
            ui->registry->registerModule(
                QStringLiteral("coatingAnalysis"),
                ctrl,
                [ctrl](const RobotQtViewerEvent& event) {
                    ctrl->handleEvent(event);
                });
            *sharedUi = ui;
            return ui;
        };

        const auto makeFactoryForMode = [ensureUi, sharedUi](
                                            const QString& workbenchId,
                                            CoatingAnalysisMode mode)
            -> RobotQtViewerWorkbenchRuntimeContributionFactoryDesc {
            return {
                workbenchId,
                [workbenchId, mode, ensureUi, sharedUi](QWidget* panelParent) {
                    auto ui = ensureUi(panelParent);
                    if(!ui) {
                        return std::unique_ptr<RobotQtViewerWorkbenchRuntimeContribution>();
                    }
                    auto language = std::make_unique<CoatingLanguage>(*ui->controller, *ui->legend);
                    QScrollArea* panelPtr = ui->panel;
                    // Read the controller before transferring ui into the cleanup callback.
                    auto lifecycle = std::make_unique<CoatingModeWorkbenchLifecycle>(*ui->controller, mode);
                    return std::unique_ptr<RobotQtViewerWorkbenchRuntimeContribution>(
                        std::make_unique<RobotQtViewerBasicWorkbenchRuntimeContribution>(
                            workbenchId,
                            [panelPtr]() { return panelPtr; },
                            std::move(lifecycle),
                            RobotQtViewerWorkbenchLifecyclePolicy{
                                RobotQtViewerWorkbenchExecutionPolicy::NoOwnedExecution,
                                RobotQtViewerWorkbenchReactivationPolicy::RestoreUiOnly },
                            std::move(language),
                            false,
                            RobotQtViewerWorkbenchRuntimeContribution::PanelTitleResolver{},
                            [uiHold = std::move(ui), sharedUi]() mutable {
                                sharedUi->reset();
                                uiHold.reset();
                            }));
                }
            };
        };

        return {
            makeFactoryForMode(
                robotQtViewerWorkbenchId(RobotQtViewerWorkbenchKind::CoatingAnalysis),
                CoatingAnalysisMode::Prediction),
            makeFactoryForMode(
                passSpeedOptimizationWorkbenchId(),
                CoatingAnalysisMode::SpeedOptimization)
        };
    }

    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
    makeOwnedPaintingAnalysisWorkbenchRuntimeContributionFactory(
        PaintingAnalysisWorkbenchComposition composition)
    {
        const QString workbenchId = robotQtViewerWorkbenchId(
            RobotQtViewerWorkbenchKind::CoatingAnalysis);
        return {
            workbenchId,
            [workbenchId, composition = std::move(composition)](QWidget* panelParent) {
                if(panelParent == nullptr || composition.documentContext == nullptr ||
                    composition.documentViewRegistry == nullptr ||
                    composition.overlayParent == nullptr) {
                    return std::unique_ptr<RobotQtViewerWorkbenchRuntimeContribution>();
                }
                auto* panel = new QScrollArea(panelParent);
                panel->setMinimumWidth(0);
                panel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
                panel->setWidgetResizable(true);
                panel->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
                panel->setFrameShape(QFrame::NoFrame);
                auto* container = new QWidget(panel);
                auto* layout = new QVBoxLayout(container);
                auto* analysisPanel = new CoatingAnalysisPanel(container);
                if(composition.showSpeedOptimizationOutput) {
                    QObject::connect(analysisPanel, &CoatingAnalysisPanel::speedOptimizationOutputRequested,
                        analysisPanel, composition.showSpeedOptimizationOutput);
                }
                auto* visibilityBar = new CoatingAnalysisVisibilityBar(container);
                auto* left = new QWidget(panelParent);
                auto* leftLayout = new QVBoxLayout(left);
                auto* treePanel = new CoatingAnalysisTreePanel(left);
                auto* infoPanel = new CoatingAnalysisInfoPanel(left);
                leftLayout->addWidget(treePanel, 1);
                leftLayout->addWidget(infoPanel, 2);
                layout->addWidget(analysisPanel, 1);
                layout->addWidget(visibilityBar);
                if(composition.installLeftPanel) composition.installLeftPanel(left);

                auto* controller = new CoatingAnalysisModuleController(
                    *analysisPanel,
                    *treePanel,
                    *infoPanel,
                    *visibilityBar,
                    *composition.documentContext,
                    panel);
                if(composition.bindViewportInteractions) composition.bindViewportInteractions(*controller);
                auto* legend = new ThicknessLegendWidget(composition.overlayParent);
                legend->hide();
                panel->setWidget(container);
                auto* source = qobject_cast<robot_qt_viewer::PlanningDataSource*>(composition.dataSource);
                if(source) {
                    auto synchronize = [controller](const robot_qt_viewer::PlanningDataSnapshot& snapshot) {
                        controller->synchronizePlanningData(snapshot);
                    };
                    QObject::connect(source, &robot_qt_viewer::PlanningDataSource::analysisSnapshotChanged, controller, synchronize);
                    synchronize(source->analysisSnapshot());
                }
                QObject::connect(legend, &ThicknessLegendWidget::rangeChangeRequested,
                    controller, &CoatingAnalysisModuleController::setThicknessDisplayRange);
                QObject::connect(legend, &ThicknessLegendWidget::automaticRangeRequested,
                    controller, &CoatingAnalysisModuleController::resetThicknessDisplayRange);
                if(composition.bindLegendOverlay) {
                    composition.bindLegendOverlay(legend);
                }
                QObject::connect(
                    controller,
                    &CoatingAnalysisModuleController::statusMessageRequested,
                    panel,
                    [showStatus = composition.showStatus](const QString& message, int timeoutMs) {
                        if(showStatus) {
                            showStatus(message, timeoutMs);
                        }
                    });
                QObject::connect(
                    controller,
                    &CoatingAnalysisModuleController::thicknessLegendChanged,
                    panel,
                    [legend, bindLegend = composition.bindLegendOverlay](
                        bool visible,
                        double minimumMicrometers,
                        double maximumMicrometers, bool relativeError, bool editingEnabled) {
                        legend->setRange(minimumMicrometers, maximumMicrometers);
                        legend->setRelativeErrorMode(relativeError);
                        legend->setEditingEnabled(editingEnabled);
                        legend->setVisible(visible);
                        if(visible && bindLegend) {
                            bindLegend(legend);
                        }
                    });
                QWidget* const tooltipViewport = composition.tooltipViewport;
                QObject::connect(
                    controller,
                    &CoatingAnalysisModuleController::thicknessToolTipRequested,
                    panel,
                    [tooltipViewport](const QString& text, const QPoint& position, bool visible) {
                        if(!visible || text.isEmpty() || tooltipViewport == nullptr) {
                            QToolTip::hideText();
                            return;
                        }
                        QToolTip::showText(
                            tooltipViewport->mapToGlobal(position),
                            text,
                            tooltipViewport);
                    });
                if(composition.connectSurfaceHover) {
                    composition.connectSurfaceHover(
                        *panel,
                        [controller](
                            const QString& objectId,
                            double valueMeters,
                            double x, double y, double z,
                            const QPoint& position,
                            bool hit) {
                            controller->handleSurfaceScalarHover(
                                objectId,
                                valueMeters,
                                x, y, z,
                                position,
                                hit);
                        });
                }
                RobotQtViewerDocumentViewRegistry* const registry =
                    composition.documentViewRegistry;
                registry->registerModule(
                    QStringLiteral("coatingAnalysis"),
                    controller,
                    [controller](const RobotQtViewerEvent& event) {
                        controller->handleEvent(event);
                    });
                auto language = std::make_unique<CoatingLanguage>(*controller,*legend);
                return std::unique_ptr<RobotQtViewerWorkbenchRuntimeContribution>(
                    std::make_unique<RobotQtViewerBasicWorkbenchRuntimeContribution>(
                        workbenchId,
                        [panel]() { return panel; },
                        std::make_unique<CoatingAnalysisWorkbenchLifecycle>(*controller),
                        RobotQtViewerWorkbenchLifecyclePolicy{
                            RobotQtViewerWorkbenchExecutionPolicy::NoOwnedExecution,
                            RobotQtViewerWorkbenchReactivationPolicy::RestoreUiOnly },
                        std::move(language),
                        false,
                        RobotQtViewerWorkbenchRuntimeContribution::PanelTitleResolver{},
                        [registry,
                         controller,
                         panel,
                         left,
                         legend,
                         bindLegend = composition.bindLegendOverlay]() {
                            registry->unregisterModule(controller);
                            if(bindLegend) {
                                bindLegend(nullptr);
                            }
                            delete left;
                            delete legend;
                            delete panel;
                        }));
            }
        };
    }

    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
    makePaintingAnalysisWorkbenchRuntimeContributionFactory(
        CoatingAnalysisModuleController& controller,
        QWidget& taskPanel,
        QObject& panelRoot,
        QObject& overlayRoot)
    {
        const QString workbenchId = robotQtViewerWorkbenchId(
            RobotQtViewerWorkbenchKind::CoatingAnalysis);
        return {
            workbenchId,
            [workbenchId, &controller, &taskPanel, &panelRoot, &overlayRoot](QWidget*) {
                auto language =
                    std::make_unique<RobotQtViewerWidgetLanguageParticipant>();
                language->addRoot(panelRoot);
                language->addRoot(overlayRoot);
                return std::make_unique<RobotQtViewerBasicWorkbenchRuntimeContribution>(
                    workbenchId,
                    [&taskPanel]() { return &taskPanel; },
                    std::make_unique<CoatingAnalysisWorkbenchLifecycle>(controller),
                    RobotQtViewerWorkbenchLifecyclePolicy{
                        RobotQtViewerWorkbenchExecutionPolicy::NoOwnedExecution,
                        RobotQtViewerWorkbenchReactivationPolicy::RestoreUiOnly },
                    std::move(language));
            }
        };
    }

    bool registerPaintingAnalysisWorkbenchContribution(
        RobotQtViewerWorkbenchPackageRegistry& catalog)
    {
        const QString packageId = QStringLiteral("smrobot.workbench.painting-analysis");
        auto speedOptDescriptor =
            robotQtViewerWorkbenchDescriptor(RobotQtViewerWorkbenchKind::CoatingAnalysis);
        speedOptDescriptor.id = passSpeedOptimizationWorkbenchId();
        speedOptDescriptor.displayName = QStringLiteral("轨迹速度优化");
        speedOptDescriptor.rightPanelTitle = QStringLiteral("轨迹速度优化");

        if(!catalog.registerPackage(makeRobotQtViewerWorkbenchPackage(
               packageId, QStringLiteral("Painting Analysis"))) ||
            !catalog.registerWorkbench(makeRobotQtViewerWorkbench(
               packageId,
               RobotQtViewerWorkbenchKind::CoatingAnalysis,
               QStringLiteral("coatingAnalysisWorkbench"),
               70,
               { QStringLiteral("smrobot.feature.coating-analysis") },
               { robotQtViewerWorkbenchId(RobotQtViewerWorkbenchKind::Browse) })) ||
            !catalog.registerWorkbench(makeRobotQtViewerWorkbench(
               packageId,
               speedOptDescriptor,
               QStringLiteral("passSpeedOptimizationWorkbench"),
               71,
               { QStringLiteral("smrobot.feature.pass-speed-optimization") },
               { robotQtViewerWorkbenchId(RobotQtViewerWorkbenchKind::Browse) }))) {
            return false;
        }
        if(!catalog.registerFeature(makeRobotQtViewerWorkbenchFeature(
               QStringLiteral("smrobot.feature.coating-analysis"),
               QStringLiteral("Coating Analysis"),
               packageId,
               { robotQtViewerWorkbenchId(RobotQtViewerWorkbenchKind::CoatingAnalysis) }))) {
            return false;
        }
        return registerTrajectoryOptimizationWorkbench(catalog) && catalog.registerFeature(makeRobotQtViewerWorkbenchFeature(
            QStringLiteral("smrobot.feature.pass-speed-optimization"),
            QStringLiteral("Trajectory Speed Optimization"),
            packageId,
            { passSpeedOptimizationWorkbenchId() }));
    }

    CoatingAnalysisWorkbenchLifecycle::CoatingAnalysisWorkbenchLifecycle(
        CoatingAnalysisModuleController& controller)
        : m_controller(controller)
    {
    }

    RobotQtViewerWorkbenchTransitionResult
    CoatingAnalysisWorkbenchLifecycle::prepareDeactivate(
        const RobotQtViewerWorkbenchTransitionContext&)
    {
        return workbenchTransitionSucceeded();
    }

    RobotQtViewerWorkbenchTransitionResult CoatingAnalysisWorkbenchLifecycle::deactivate(
        const RobotQtViewerWorkbenchTransitionContext&)
    {
        m_controller.deactivate();
        return workbenchTransitionSucceeded();
    }

    RobotQtViewerWorkbenchTransitionResult CoatingAnalysisWorkbenchLifecycle::activate(
        const RobotQtViewerWorkbenchActivationContext&)
    {
        m_controller.activate();
        return workbenchTransitionSucceeded();
    }

    void CoatingAnalysisWorkbenchLifecycle::releaseProject(
        const RobotQtViewerWorkbenchProjectReleaseContext&) noexcept
    {
        m_controller.releaseProjectSession();
    }

    void CoatingAnalysisWorkbenchLifecycle::shutdown(
        const RobotQtViewerWorkbenchShutdownContext&) noexcept
    {
        m_controller.deactivate();
    }
}
