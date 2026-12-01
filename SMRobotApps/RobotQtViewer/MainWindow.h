#include "CaptureTrajectoryHost.h"
#pragma once

namespace robot_qt_viewer { class RobotQtViewerEnvironmentController; }

#include <QMainWindow>
#include <QHash>
#include <QString>
#include <QStringList>
#include <QVector>

#include <SimulationProject/ProjectSession.h>

#include <memory>
#include <vector>

#include "RobotQtViewerAppController.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerDocumentViewRegistry.h"
#include "RobotQtViewerEditSession.h"
#include "RobotQtViewerEventHub.h"
#include "RobotQtViewerLocalization.h"
#include "RobotQtViewerOperationStatus.h"
#include "RobotQtViewerSelectionModel.h"
#include "RobotQtViewerViewportPreviewState.h"
#include "RobotQtViewerWorkbench.h"
#include "RobotQtViewerWorkbenchLifecycle.h"
#include "RobotQtViewerWorkbenchContribution.h"
#include "RobotQtViewerWorkbenchPackageRegistry.h"
#include "RobotQtViewerPlatformProfile.h"
#include "RobotQtViewerWorkbenchTransitionCoordinator.h"
#include "RobotQtViewerWindowConfig.h"
#include "SceneTreeIntentController.h"
#include "SceneExplorerViewModel.h"

#include <filesystem>

class QLabel;
class QLineEdit;
class QAction;
class QDockWidget;
class QEvent;
class QCloseEvent;
class QMenu;
class QPushButton;
class QProgressBar;
class QPoint;
class QStackedWidget;
class QWidget;
class RobotViewport;
class StatusPanelWidget;
class QDockWidget;
class QWidget;

namespace robot_qt_viewer
{
    class PlanningDataSource;
}

namespace robot_qt_viewer
{
    class CollisionConfigWorkbenchShellPort;
    class RobotRunWorkbenchShellPort;
    class RobotQtViewerCollisionWorkbenchServicesAdapter;
    class RobotQtViewerSceneExplorerActionRouter;
    class RobotQtViewerToolbarController;
    class RobotQtViewerWorkbenchPluginLoader;
    class RobotQtViewerToolSetupAppServicesAdapter;
    class RobotQtViewerViewportEventController;
    class RobotQtViewerViewportPresentationController;
    class RobotQtViewerAssemblyViewportAdapter;
    class RobotQtViewerCollisionViewportAdapter;
    class RobotQtViewerDocumentViewportAdapter;
    class RobotQtViewerMotionPlanningViewportAdapter;
    class RobotQtViewerTelemetryAdapter;
    class RobotQtViewerRobotRunServiceAdapter;
    class RobotQtViewerSelectionViewportAdapter;
    class RobotQtViewerVisualizationViewportAdapter;
    struct RobotQtViewerViewportProjectState;
    class SceneExplorerWorkbenchShellPort;
    class ToolSetupWorkbenchShellPort;

}

namespace smrobotgen2
{
namespace sdk
{
    class IRobotLoader;
    class IRobotModel;
    class IRobotSdk;
}
}

class MainWindow
    : public QMainWindow, public robot_qt_viewer::CaptureTrajectoryHost
    , public robot_qt_viewer::IRobotQtViewerLanguageParticipant
{
public:
    MainWindow(
        robot_qt_viewer::RobotQtViewerWorkbenchPackageRegistry workbenchCatalog,
        robot_qt_viewer::RobotQtViewerPlatformProfile platformProfile,
        robot_qt_viewer::RobotQtViewerResolvedPlatformComposition platformComposition,
        std::filesystem::path platformProfilesDirectory,
        std::filesystem::path platformSelectionPath,
        robot_qt_viewer::RobotQtViewerWorkbenchPluginLoader* workbenchPluginLoader,
        const QString& startupLanguageId = QString(),
        QWidget* parent = nullptr);
    ~MainWindow() override;
    bool setUserCoordinateFrame(const simulation_project::TransformDesc& pose, QString& error);
    bool commitSdkSceneChanges(QString& error);
    bool commitTrajectoryVisibility(QString& error);
    bool setTrajectoryVisibility(const QString& id, bool visible, QString& error);
    bool followControllerPosition(const QJsonObject& position, QString& error) override;
    bool displayCaptureTrajectory(const QJsonObject& record, QString& error) override;
    bool openProjectPathForProfiling(
        const std::filesystem::path& path,
        int exitDelayMs = -1,
        int repeatCount = 1,
        bool enableCollisionAfterLoad = false,
        const QString& profileGenerateObjectCoacdId = QString(),
        bool setGeneratedCollisionCurrent = false,
        const std::filesystem::path& profileSavePath = std::filesystem::path(),
        const QString& profileEnvironmentPresetId = QString(),
        const std::filesystem::path& profileScreenshotPath = std::filesystem::path());

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void closeEvent(QCloseEvent* event) override;

private:
    void applyIndustrialStyle();
    void applyTheme(const QString& themeName);
    void applyLanguage(const QString& languageName);
    QString uiText(const QString& key) const;
    void retranslateUi(
        const robot_qt_viewer::RobotQtViewerLocalizationService& localization) noexcept override;
    QString beginProjectOpenOperation(
        const std::filesystem::path& path,
        const QString& sourceId);
    void refreshOperationStatusPresentation(const QString& focusOperationId = QString());
    void createActions();
    void createCameraViewOverlay();
    void showCameraViewPalette();
    void updateCameraViewOverlayGeometry();
    void setViewportPresentationMode(bool active);
    void updateViewportPresentationAction();
    void updateThicknessLegendOverlayGeometry();
    void createPanels();
    void initializeWorkbenchContributions();
    void configureSimulationPlatform();
    void restartWithPlatformConfiguration(const QString& profileId);
    bool persistPlatformConfiguration(const QString& profileId);
    void applyInitialPanelLayout();
    void enterWorkbench(robot_qt_viewer::RobotQtViewerWorkbenchKind kind, const QString& sourceId);
    void enterWorkbench(const QString& workbenchId, const QString& sourceId);
    void showWorkbenchTransitionResult(
        const robot_qt_viewer::RobotQtViewerWorkbenchTransitionResult& result,
        const QString& fallbackMessage = QString());
    void updateWorkbenchActions();
    void setRobotRunDetailsRequested(bool requested);
    void updateRobotRunDetailsDockVisibility();
    void updateTaskPanel();
    void newProject();
    void openProject();
    void saveProject();
    void saveProjectAs();
    void saveProjectAsV3();
    void importRobotPackage();
    void exportSelectedRobotPackage();
    void loadRobot();
    void importRobot();
    void importObject();
    void addCameraDefinition();
    void importPointCloud();
    void deleteSelectedRobot();
    void renamePointCloud(
        const robot_qt_viewer::SceneTreeIntentController::ContextMenuAction& action);
    void handleToolTcpAction(const robot_qt_viewer::SceneTreeIntentController::ContextMenuAction& action);
    void handleSceneTreeContextMenuAction(
        const robot_qt_viewer::SceneTreeIntentController::ContextMenuAction& action);
    void addRobotLinksToTree(
        const QString& robotId,
        const QString& robotName,
        const QStringList& links,
        const QStringList& joints,
        const QStringList& movableJoints,
        const QStringList& movableJointTypes);
    void addSceneObjectToTree(const QString& objectId, const QString& objectName);
    void refreshSceneExplorerViewModel();
    bool prepareEditSessionTransition(
        robot_qt_viewer::RobotQtViewerWorkbenchTransitionCause cause,
        const QString& sourceId,
        bool restoreEditorTarget = true);
    bool handleCollisionModelConfigurationNodeActivated(
        const robot_qt_viewer::SceneExplorerNodeRef& node);
    bool selectCollisionModelConfigurationTarget(
        const robot_qt_viewer::SceneExplorerNodeRef& node,
        const QString& sourceId);
    QString collisionModelConfigurationLinkName(
        const robot_qt_viewer::SceneExplorerNodeRef& node) const;
    void rememberCollisionModelConfigurationTarget(
        const robot_qt_viewer::SceneExplorerNodeRef& node);
    bool currentSceneExplorerNodeIsLink() const;
    void focusSceneExplorerMountFrame(
        const QString& robotId,
        const QString& linkName,
        const QString& mountId);
    void handleSceneExplorerNodeActivated(const robot_qt_viewer::SceneExplorerNodeRef& node, int column);
    bool selectRobotContext(
        const QString& robotId,
        const QString& preferredLinkName = QString(),
        const QString& preferredMountId = QString());
    void clearInspectorSelectionContext();
    void setActiveCollisionDetectorContext(const QString& detectorId);
    void setMarkedCollisionPairAContext(const QString& robotId, const QString& linkName);
    void refreshSelectedLinkMaterialSummary();
    void updateRobotPanel(const smrobotgen2::sdk::IRobotModel& model);
    void saveViewportImage();
    bool saveProjectToPath(const std::filesystem::path& path, bool saveAsV3 = false);
    bool reloadViewportProject(const QString& operationId = QString());

private:
    RobotViewport* m_viewport = nullptr;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerViewportProjectState> m_viewportProjectState;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerDocumentViewportAdapter> m_documentViewport;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerMotionPlanningViewportAdapter> m_motionPlanningViewport;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerTelemetryAdapter> m_telemetry;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerSelectionViewportAdapter> m_selectionViewport;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerAssemblyViewportAdapter> m_assemblyViewport;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerCollisionViewportAdapter> m_collisionViewport;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerVisualizationViewportAdapter> m_visualizationViewport;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerRobotRunServiceAdapter> m_robotRunService;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerToolSetupAppServicesAdapter> m_toolSetupServices;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerCollisionWorkbenchServicesAdapter> m_collisionWorkbenchServices;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerSceneExplorerActionRouter> m_sceneExplorerActionRouter;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerViewportPresentationController>
        m_viewportPresentationController;
    robot_qt_viewer::RobotQtViewerViewportEventController* m_viewportEventController = nullptr;
    QString m_languageId = QStringLiteral("en-US");
    QMenu* m_fileMenu = nullptr;
    QMenu* m_viewMenu = nullptr;
    QMenu* m_windowMenu = nullptr;
    QMenu* m_themeMenu = nullptr;
    QMenu* m_languageMenu = nullptr;
    QMenu* m_cameraViewMenu = nullptr;
    QMenu* m_environmentMenu = nullptr;
    QDockWidget* m_sceneExplorerDock = nullptr;
    QDockWidget* m_taskPanelDock = nullptr;
    QDockWidget* m_bottomPanelDock = nullptr;
    robot_qt_viewer::RobotQtViewerToolbarController* m_toolbarController = nullptr;
    QHash<QString, QAction*> m_themeActions;
    QHash<QString, QAction*> m_languageActions;
    QHash<QString, QAction*> m_cameraViewActions;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerEnvironmentController> m_environmentController;
    QWidget* m_cameraViewOverlay = nullptr;
    QWidget* m_thicknessLegendOverlay = nullptr;
    QAction* m_loadRobotAction = nullptr;
    QAction* m_newProjectAction = nullptr;
    QAction* m_openProjectAction = nullptr;
    QAction* m_saveProjectAction = nullptr;
    QAction* m_saveProjectAsAction = nullptr;
    QAction* m_saveProjectAsV3Action = nullptr;
    QAction* m_importRobotPackageAction = nullptr;
    QAction* m_exportRobotPackageAction = nullptr;
    QAction* m_saveCollisionOverridesAction = nullptr;
    QAction* m_saveCollisionSidecarAction = nullptr;
    QAction* m_exportCollisionUrdfAction = nullptr;
    QAction* m_importRobotAction = nullptr;
    QAction* m_importObjectAction = nullptr;
    QAction* m_addCameraAction = nullptr;
    QAction* m_importPointCloudAction = nullptr;
    QAction* m_deleteRobotAction = nullptr;
    QAction* m_saveImageAction = nullptr;
    QAction* m_resetCameraAction = nullptr;
    QAction* m_viewportPresentationAction = nullptr;
    QAction* m_collisionGeometryAction = nullptr;
    QAction* m_collisionQueriesAction = nullptr;
    QAction* m_robotRunDetailsAction = nullptr;
    QAction* m_configurePlatformAction = nullptr;
    QAction* m_browseWorkbenchAction = nullptr;
    QAction* m_motionWorkbenchAction = nullptr;
    QAction* m_toolSetupWorkbenchAction = nullptr;
    QAction* m_addLinkMountAction = nullptr;
    QAction* m_collisionWorkbenchAction = nullptr;
    QAction* m_trajectoryPlanningWorkbenchAction = nullptr;
    QAction* m_sprayProcessWorkbenchAction = nullptr;
    QAction* m_coatingAnalysisWorkbenchAction = nullptr;
    QAction* m_digitalTwinWorkbenchAction = nullptr;
    QHash<QString, QAction*> m_dynamicWorkbenchActions;
    QLabel* m_statusLabel = nullptr;
    QProgressBar* m_operationProgressBar = nullptr;
    robot_qt_viewer::SceneExplorerWorkbenchShellPort* m_sceneExplorerWorkbenchPort = nullptr;
    StatusPanelWidget* m_statusPanelWidget = nullptr;
    robot_qt_viewer::RobotRunWorkbenchShellPort* m_robotRunWorkbenchPort = nullptr;
    robot_qt_viewer::RobotRunWorkbenchShellPort* m_nativeRunWorkbenchPort = nullptr;
    std::function<void(const QString&)> m_selectCollisionOptimizationTrajectory;
    robot_qt_viewer::ToolSetupWorkbenchShellPort* m_toolSetupWorkbenchPort = nullptr;
    robot_qt_viewer::CollisionConfigWorkbenchShellPort* m_collisionWorkbenchPort = nullptr;
    QStackedWidget* m_taskPanelStack = nullptr;
    robot_qt_viewer::SceneExplorerNodeRef m_collisionModelConfigurationNode;
    bool m_hasCollisionModelConfigurationNode = false;
    smrobotgen2::sdk::IRobotSdk* m_sdk = nullptr;
    smrobotgen2::sdk::IRobotLoader* m_robotLoader = nullptr;
    smrobotgen2::sdk::IRobotModel* m_robotModel = nullptr;
    simulation_project::ProjectSession m_projectSession;
    robot_qt_viewer::RobotQtViewerWindowConfig m_windowConfig;
    robot_qt_viewer::RobotQtViewerEventHub m_eventHub;
    robot_qt_viewer::RobotQtViewerOperationStatusStore m_operationStatusStore;
    robot_qt_viewer::RobotQtViewerDocumentViewRegistry m_documentViewRegistry;
    robot_qt_viewer::RobotQtViewerDocumentController m_documentController;
    robot_qt_viewer::RobotQtViewerEditSessionCoordinator m_editSessionCoordinator;
    robot_qt_viewer::RobotQtViewerSelectionModel m_selectionModel;
    robot_qt_viewer::RobotQtViewerViewportPreviewState m_viewportPreviewState;
    robot_qt_viewer::RobotQtViewerPlatformProfile m_platformProfile;
    robot_qt_viewer::RobotQtViewerResolvedPlatformComposition m_platformComposition;
    std::filesystem::path m_platformProfilesDirectory;
    std::filesystem::path m_platformSelectionPath;
    robot_qt_viewer::RobotQtViewerWorkbenchPackageRegistry m_workbenchPackageRegistry;
    robot_qt_viewer::RobotQtViewerWorkbenchPluginLoader* m_workbenchPluginLoader = nullptr;
    robot_qt_viewer::RobotQtViewerWorkbenchManager m_workbenchManager;
    robot_qt_viewer::RobotQtViewerDocumentContext m_documentContext;
    robot_qt_viewer::RobotQtViewerAppController m_appController;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerWorkbenchContributionHost>
        m_workbenchContributionHost;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerLocalizationService> m_localization;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerOperationStatusPresenter>
        m_operationStatusPresenter;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerLanguageCoordinator>
        m_languageCoordinator;
    std::unique_ptr<robot_qt_viewer::RobotQtViewerWorkbenchTransitionCoordinator>
        m_workbenchTransitionCoordinator;
    std::filesystem::path& m_projectPath;
    bool m_robotRunDetailsRequested = false;
    QDockWidget* m_freeformTrajPlanDock = nullptr;
    QWidget* m_freeformTrajPlanWorkflowPanel = nullptr;
    std::unique_ptr<robot_qt_viewer::PlanningDataSource>
        m_freeformTrajPlanDataSource;
};
