#include "NativeRunWorkbenchLifecycle.h"

#include "NativeRunModuleController.h"
#include "NativeRunWidget.h"

#include "CollisionRuntimeResultsWidget.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentViewRegistry.h"

#include <RobotRuntime/RobotRunService.h>

#include <QDockWidget>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QScrollArea>
#include <QSizePolicy>
#include <QToolButton>
#include <QVariant>

namespace robot_qt_viewer
{
    using namespace rws_native_program;
    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
    makeOwnedNativeRunWorkbenchRuntimeContributionFactory(
        NativeRunWorkbenchComposition composition)
    {
        const QString workbenchId = nativeRunWorkbenchId();
        return {
            workbenchId,
            [workbenchId, composition = std::move(composition)](QWidget* panelParent) {
                if(panelParent == nullptr || composition.documentContext == nullptr ||
                    composition.documentViewRegistry == nullptr ||
                    composition.runService == nullptr || composition.mainWindow == nullptr) {
                    return std::unique_ptr<RobotQtViewerWorkbenchRuntimeContribution>();
                }
                auto* panel = new QScrollArea(panelParent);
                panel->setMinimumWidth(0);
                panel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
                panel->setWidgetResizable(true);
                panel->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
                panel->setFrameShape(QFrame::NoFrame);
                auto* widget = new NativeRunWidget(panel);
                auto* controller = new NativeRunModuleController(
                    *widget,
                    *composition.documentContext,
                    *composition.runService,
                    panel);
                panel->setWidget(widget);
                if(composition.openCollisionOptimization) {
                    QObject::connect(widget, &NativeRunWidget::collisionOptimizationRequested, controller,
                        [widget, open = composition.openCollisionOptimization] { open(widget->currentTrajectoryId()); });
                } else if(auto* action = widget->findChild<QPushButton*>(QStringLiteral("nativeRobotRunCollisionOptimization"))) {
                    action->hide();
                }

                auto* detailsDock = new QDockWidget(composition.detailsTitle, composition.mainWindow);
                detailsDock->setObjectName(QStringLiteral("nativeProgramRunDetailsDock"));
                constexpr int expandedHeight = 280;
                constexpr int collapsedHeight = 36;
                auto* titleBar = new QWidget(detailsDock);
                auto* titleLayout = new QHBoxLayout(titleBar);
                titleLayout->setContentsMargins(8, 2, 4, 2);
                titleLayout->setSpacing(4);
                auto* title = new QLabel(composition.detailsTitle, titleBar);
                title->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
                auto* collapseButton = new QToolButton(titleBar);
                collapseButton->setText(QStringLiteral("-"));
                collapseButton->setToolTip(QStringLiteral("Collapse Robot Run Details"));
                collapseButton->setAutoRaise(true);
                auto* closeButton = new QToolButton(titleBar);
                closeButton->setText(QStringLiteral("x"));
                closeButton->setToolTip(QStringLiteral("Close Robot Run Details"));
                closeButton->setAutoRaise(true);
                titleLayout->addWidget(title, 1);
                titleLayout->addWidget(collapseButton);
                titleLayout->addWidget(closeButton);
                detailsDock->setTitleBarWidget(titleBar);
                auto* details = new CollisionRuntimeResultsWidget(detailsDock);
                details->setDisplayMode(CollisionResultsWidget::DisplayMode::Full);
                details->setMinimumHeight(expandedHeight - 32);
                detailsDock->setWidget(details);
                detailsDock->setMinimumHeight(expandedHeight);
                detailsDock->resize(detailsDock->width(), expandedHeight);
                detailsDock->setFeatures(
                    QDockWidget::DockWidgetClosable |
                    QDockWidget::DockWidgetMovable |
                    QDockWidget::DockWidgetFloatable);
                detailsDock->setProperty("nativeRobotRunDetailsCollapsed", false);
                detailsDock->setVisible(false);
                composition.mainWindow->addDockWidget(Qt::BottomDockWidgetArea, detailsDock);
                controller->setCollisionDetailsWidget(details->resultsWidget());

                QObject::connect(collapseButton, &QToolButton::clicked, detailsDock,
                    [detailsDock, collapseButton, expandedHeight, collapsedHeight]() {
                        const bool collapsed =
                            detailsDock->property("nativeRobotRunDetailsCollapsed").toBool();
                        if(QWidget* dockWidget = detailsDock->widget()) {
                            dockWidget->setVisible(collapsed);
                        }
                        detailsDock->setMinimumHeight(collapsed ? expandedHeight : collapsedHeight);
                        detailsDock->setMaximumHeight(collapsed ? 16777215 : collapsedHeight);
                        detailsDock->resize(
                            detailsDock->width(),
                            collapsed ? expandedHeight : collapsedHeight);
                        collapseButton->setText(collapsed ? QStringLiteral("-") : QStringLiteral("+"));
                        collapseButton->setToolTip(collapsed
                            ? QStringLiteral("Collapse Robot Run Details")
                            : QStringLiteral("Restore Robot Run Details"));
                        detailsDock->setProperty("nativeRobotRunDetailsCollapsed", !collapsed);
                    });
                QObject::connect(closeButton, &QToolButton::clicked, detailsDock, &QDockWidget::hide);
                QObject::connect(widget, &NativeRunWidget::collisionDetailsRequested,
                    detailsDock,
                    [detailsDock, controller]() {
                        detailsDock->show();
                        detailsDock->raise();
                        controller->refreshCollisionMonitor();
                    });
                QObject::connect(detailsDock, &QDockWidget::visibilityChanged, detailsDock,
                    [callback = composition.detailsVisibilityChanged](bool visible) {
                        if(callback) {
                            callback(visible);
                        }
                    });
                QObject::connect(controller, &NativeRunModuleController::statusMessageRequested,
                    panel,
                    [callback = composition.showStatus](const QString& message, int timeoutMs) {
                        if(callback) {
                            callback(message, timeoutMs);
                        }
                    });
                QObject::connect(controller, &NativeRunModuleController::collisionQueriesEnabledChanged,
                    panel,
                    [callback = composition.collisionQueriesChanged](bool enabled) {
                        if(callback) {
                            callback(enabled);
                        }
                    });
                QObject::connect(controller, &NativeRunModuleController::collisionGeometryVisibleChanged,
                    panel,
                    [callback = composition.collisionGeometryVisibilityChanged](bool visible) {
                        if(callback) {
                            callback(visible);
                        }
                    });
                RobotQtViewerDocumentViewRegistry* const registry = composition.documentViewRegistry;
                registry->registerModule(QStringLiteral("motion"), controller,
                    [controller](const RobotQtViewerEvent& event) {
                        controller->handleEvent(event);
                    }, { RobotQtViewerEventKind::SelectionChanged,
                         RobotQtViewerEventKind::RobotRuntimeChanged,
                         RobotQtViewerEventKind::ProjectDocumentChanged,
                         RobotQtViewerEventKind::CollisionChanged,
                         RobotQtViewerEventKind::ViewportReloaded,
                         RobotQtViewerEventKind::ViewportReloadRequested,
                         RobotQtViewerEventKind::ProjectOpened,
                         RobotQtViewerEventKind::ToolSetupChanged,
                         RobotQtViewerEventKind::AttachmentChanged,
                         RobotQtViewerEventKind::ViewportPreviewChanged });
                if(composition.bindDetailsDock) {
                    composition.bindDetailsDock(detailsDock);
                }
                if(composition.bindShellPort) {
                    composition.bindShellPort(controller);
                }
                auto language = std::make_unique<RobotQtViewerWidgetLanguageParticipant>();
                language->addRoot(*widget);
                language->addRoot(*details);
                return std::unique_ptr<RobotQtViewerWorkbenchRuntimeContribution>(
                    std::make_unique<RobotQtViewerBasicWorkbenchRuntimeContribution>(
                        workbenchId,
                        [panel]() { return panel; },
                        std::make_unique<NativeRunWorkbenchLifecycle>(
                            *controller,
                            *composition.runService, detailsDock),
                        RobotQtViewerWorkbenchLifecyclePolicy{
                            RobotQtViewerWorkbenchExecutionPolicy::MustQuiesce,
                            RobotQtViewerWorkbenchReactivationPolicy::ManualResume },
                        std::move(language),
                        false,
                        RobotQtViewerWorkbenchRuntimeContribution::PanelTitleResolver{},
                        [registry,
                         controller,
                         panel,
                         detailsDock,
                         bindDock = composition.bindDetailsDock,
                         bindPort = composition.bindShellPort]() {
                            registry->unregisterModule(controller);
                            if(bindPort) {
                                bindPort(nullptr);
                            }
                            if(bindDock) {
                                bindDock(nullptr);
                            }
                            delete detailsDock;
                            delete panel;
                        }));
            }
        };
    }

    RobotQtViewerWorkbenchRuntimeContributionFactoryDesc
    makeNativeRunWorkbenchRuntimeContributionFactory(
        NativeRunModuleController& controller,
        robotruntime::IRobotRunService& runService,
        QWidget& taskPanel,
        QObject& motionControlRoot,
        QObject* collisionDetailsRoot)
    {
        const QString workbenchId = nativeRunWorkbenchId();
        return {
            workbenchId,
            [workbenchId, &controller, &runService, &taskPanel,
                &motionControlRoot, collisionDetailsRoot](QWidget*) {
                auto language =
                    std::make_unique<RobotQtViewerWidgetLanguageParticipant>();
                language->addRoot(motionControlRoot);
                if(collisionDetailsRoot != nullptr) {
                    language->addRoot(*collisionDetailsRoot);
                }
                return std::make_unique<RobotQtViewerBasicWorkbenchRuntimeContribution>(
                    workbenchId,
                    [&taskPanel]() { return &taskPanel; },
                    std::make_unique<NativeRunWorkbenchLifecycle>(controller, runService),
                    RobotQtViewerWorkbenchLifecyclePolicy{
                        RobotQtViewerWorkbenchExecutionPolicy::MustQuiesce,
                        RobotQtViewerWorkbenchReactivationPolicy::ManualResume },
                    std::move(language));
            }
        };
    }

    QString nativeRunWorkbenchId() { return QStringLiteral("smrobot.mode.native-program-run"); }
    bool registerNativeRunWorkbenchContribution(RobotQtViewerWorkbenchPackageRegistry& catalog)
    {
        auto descriptor = robotQtViewerWorkbenchDescriptor(RobotQtViewerWorkbenchKind::Motion);
        descriptor.id = nativeRunWorkbenchId();
        descriptor.displayName = descriptor.rightPanelTitle = QStringLiteral("Robot Program / CNT");
        return catalog.registerWorkbench(makeRobotQtViewerWorkbench(
            QStringLiteral("smrobot.workbench.robot-run"), descriptor,
            QStringLiteral("nativeProgramRunWorkbench"), 31, {},
            {robotQtViewerWorkbenchId(RobotQtViewerWorkbenchKind::Browse)}));
    }

    NativeRunWorkbenchLifecycle::NativeRunWorkbenchLifecycle(
        NativeRunModuleController& controller,
        robotruntime::IRobotRunService& runService, QDockWidget* detailsDock)
        : m_controller(controller)
        , m_runService(runService)
        , m_detailsDock(detailsDock)
    {
    }

    RobotQtViewerWorkbenchTransitionResult
    NativeRunWorkbenchLifecycle::prepareDeactivate(
        const RobotQtViewerWorkbenchTransitionContext&)
    {
        return workbenchTransitionSucceeded();
    }

    RobotQtViewerWorkbenchTransitionResult NativeRunWorkbenchLifecycle::deactivate(
        const RobotQtViewerWorkbenchTransitionContext&)
    {
        const RobotQtViewerWorkbenchTransitionResult result = quiesce();
        if(result.succeeded()) {
            m_controller.setWorkbenchActive(false);
            if(m_detailsDock) {
                m_restoreDetails = m_detailsDock->isVisible();
                m_detailsDock->hide();
            }
        }
        return result;
    }

    RobotQtViewerWorkbenchTransitionResult NativeRunWorkbenchLifecycle::activate(
        const RobotQtViewerWorkbenchActivationContext&)
    {
        QString error;
        if(!m_controller.prepareWorkbenchPlacement(error)) return workbenchTransitionFailed(error);
        m_controller.setWorkbenchActive(true);
        m_controller.updateRowsFromScene();
        m_controller.refreshTrajectories();
        m_controller.refreshCollisionMonitor();
        if(m_detailsDock && m_restoreDetails) m_detailsDock->show();
        return workbenchTransitionSucceeded();
    }

    void NativeRunWorkbenchLifecycle::releaseProject(
        const RobotQtViewerWorkbenchProjectReleaseContext&) noexcept
    {
        m_controller.setWorkbenchActive(false);
        m_controller.clearRuntime();
        if(m_detailsDock) m_detailsDock->hide();
        m_restoreDetails = false;
    }

    void NativeRunWorkbenchLifecycle::shutdown(
        const RobotQtViewerWorkbenchShutdownContext&) noexcept
    {
        m_controller.setWorkbenchActive(false);
        if(m_detailsDock) m_detailsDock->hide();
        quiesce();
    }

    RobotQtViewerWorkbenchTransitionResult NativeRunWorkbenchLifecycle::quiesce()
    {
        m_controller.stopAllAutoMotion();
        const robotruntime::RobotRunExecutionSnapshot snapshot = m_runService.trajectorySnapshot();
        if(snapshot.state != robotruntime::RobotRunExecutionState::Running) {
            return workbenchTransitionSucceeded();
        }
        const robotruntime::RobotRunCommandResult pause = m_runService.pauseTrajectory();
        if(!pause.success) {
            return workbenchTransitionFailed(
                QString::fromStdString(pause.message),
                QStringLiteral("robot_run.trajectory.pause_failed"));
        }
        return workbenchTransitionSucceeded(QString::fromStdString(pause.message));
    }
}
