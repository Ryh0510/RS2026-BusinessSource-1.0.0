#pragma once

#include "CoatingAnalysisViewModel.h"

#include <SprayThicknessPrediction/AlgorithmReproduction.h>
#include <SprayThicknessPrediction/ThicknessPrediction.h>
#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>

#include <QHash>
#include <QWidget>
#include <QVector>

#include <cstddef>
#include <optional>

#include "SimulationExperiment.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QTabBar;

namespace robot_qt_viewer
{
    class DepositionCurveWidget;
    struct PublishedReproductionRuntimeInputs;

    enum class PredictionInputMode
    {
        CompleteAllSprayPoints = 0,
        LocalAllSprayPoints = 1,
        CompleteSpatialFilteredSprayPoints = 2,
        LocalSpatialFilteredSprayPoints = 3,
        AxisymmetricProfileSpatialFilteredSprayPoints = 4,
        CompleteSpatialFilteredCandidateVertices = 5,
        AdaptiveMeshSpatialFilteredCandidateVertices = 6,
        LocalSpatialFilteredCandidateVerticesFullBvh = 7
    };

    // Right-side computation controls of the coating analysis workbench. Pure
    // input surface: selection and toggles forward to the module controller.
    // Read-out information lives in CoatingAnalysisInfoPanel, element visibility
    // lives in CoatingAnalysisVisibilityBar.
    class CoatingAnalysisPanel : public QWidget
    {
        Q_OBJECT

    public:
        explicit CoatingAnalysisPanel(QWidget* parent = nullptr);
        void applyViewModel(const CoatingAnalysisViewModel& viewModel);
        void setLanguageCode(const QString& languageCode);

        spraythickness::ThicknessModelKind thicknessModel() const;
        void setSourceAxes(int sprayAxis, int feedAxis);
        void setCollisionSprayDirection(int zSign);
        Eigen::Vector3d sprayDirectionLocal() const;
        double sprayPointOffsetMeters() const;
        Eigen::Vector3d tcpOffsetDirectionLocal() const;
        Eigen::Vector3d powderFeedDirectionLocal() const;
        spraythickness::TrajectorySamplingMode trajectorySamplingMode() const;
        void configureTrajectorySampling(spraythickness::ThicknessPredictionOptions& options) const;
        double timeStepSeconds() const;
        bool bvhOcclusionEnabled() const;
        bool historyCorrectionEnabled() const;
        bool autoFlipBackFacingNormalsEnabled() const;
        int footprintTriangleCount() const;
        double footprintHeightMeters() const;
        PredictionInputMode predictionInputMode() const;
        bool periodicLocalPredictionEnabled() const;
        bool axisymmetricProfilePredictionEnabled() const;
        bool rotationBasedPredictionEnabled() const;
        bool spatialInfluenceFilteringEnabled() const;
        bool spatialCandidateVertexFilteringEnabled() const;
        bool adaptiveMeshPredictionEnabled() const;
        bool localCandidateVertexPredictionEnabled() const;
        double adaptiveMeshSimplificationPercent() const;
        bool overrideSpatialGridCellSize() const;
        double spatialGridCellSizeMillimeters() const;
        void setPeriodicLocalPredictionEnabled(bool enabled);
        Eigen::Vector3d periodicAxisDirection() const;
        std::size_t periodicSectorCount() const;
        std::size_t axisymmetricProfileSampleCount() const;
        QString selectedWorkpieceId() const;
        SimulationExperimentParameters simulationParameters() const;
        bool simulationActive() const;
        CoatingAnalysisMode mode() const;
        spraythickness::ReproductionAlgorithmKind reproductionAlgorithm() const;
        PublishedReproductionRuntimeInputs reproductionRuntimeInputs() const;
        QString reproductionConfigurationPath() const;
        void setReproductionConfigurationPath(const QString& path);
        sprayoptimization::PassSpeedOptimizationOptions speedOptimizationOptions() const;

    signals:
        void openModelRequested();
        void openTrajectoryRequested();
        void selectModelFileRequested();
        void selectTrajectoryFileRequested();
        void workpieceViewToggled(bool enabled);
        void footprintRemeshRequested();
        void footprintRemeshCancelRequested();
        void predictionRequested();
        void cancelPredictionRequested();
        void setReferenceRequested();
        void clearReferenceRequested();
        void checkReferenceRequested();
        void localInputPreviewRequested();
        void localPreviewParametersChanged();
        void rotationAxisChanged();
        void axisymmetricProfileSampleCountChanged();
        void spatialGridParametersChanged();
        void depositionGeometryChanged();
        void profileRegionSelectionRequested();
        void adaptiveRegionSelectionRequested();
        void localDebugVisibilityChanged(
            bool cylindricalSurface,
            bool rotationAxis,
            bool localSector,
            bool sprayPoints);
        void workpieceChanged(const QString& objectId);
        void projectTrajectorySelected(const QString& id);
        void rotationSurfacePickRequested();
        void enterSimulationRequested();
        void exitSimulationRequested();
        void simulationParametersChanged();
        void simulationPredictionRequested();
        void simulationExportRequested();
        void enterReproductionRequested();
        void exitReproductionRequested();
        void reproductionRequested();
        void reproductionInputsChanged();
        void reproductionTemplateRequested();
        void cancelReproductionRequested();
        void reproductionExportRequested();
        void enterSpeedOptimizationRequested();
        void exitSpeedOptimizationRequested();
        void speedOptimizationRequested(bool runPredictionAfter);
        void speedOptimizationOutputRequested(const QString& output);
        void restoreOriginalSpeedsRequested();
        void exportSpeedOptimizationRequested();

    private:
        void refreshDepositionCurve();
        void ensurePowderFeedDirectionValid();
        void updateTrajectorySamplingUi();
        void updateSpeedOptimizationUi();
        void emitLocalDebugVisibilityChanged();
        void setModeTab(int index);
        void updateReproductionInputUi();
        bool reproductionForcesOriginalTrajectoryPoints() const;

        QComboBox* m_workpieceCombo = nullptr;
        QComboBox* m_algorithmCombo = nullptr;
        QComboBox* m_sprayDirectionCombo = nullptr;
        QDoubleSpinBox* m_sprayPointOffsetSpinBox = nullptr;
        QComboBox* m_tcpOffsetDirectionCombo = nullptr;
        QComboBox* m_powderFeedDirectionCombo = nullptr;
        DepositionCurveWidget* m_curveWidget = nullptr;
        QPushButton* m_openModelButton = nullptr;
        QPushButton* m_openTrajectoryButton = nullptr;
        QPushButton* m_selectModelButton = nullptr;
        QPushButton* m_selectTrajectoryButton = nullptr;
        QComboBox* m_projectTrajectoryCombo = nullptr;
        QPushButton* m_workpieceViewButton = nullptr;
        QComboBox* m_trajectorySamplingCombo = nullptr;
        std::optional<int> m_samplingIndexBeforeFixedReproduction;
        QWidget* m_timeStepLabel = nullptr;
        QDoubleSpinBox* m_timeStepSpinBox = nullptr;
        QComboBox* m_kinematicModeCombo = nullptr;
        QDoubleSpinBox* m_cntItpMs = nullptr;
        QSpinBox* m_cntFilterN1 = nullptr;
        QSpinBox* m_cntFilterN2 = nullptr;
        QSpinBox* m_fanucAccSpinBox = nullptr;
        QDoubleSpinBox* m_fanucOverrideSpinBox = nullptr;
        QLabel* m_fanucTimeStepLabel = nullptr;
        QCheckBox* m_bvhCheckBox = nullptr;
        QCheckBox* m_historyCheckBox = nullptr;
        QCheckBox* m_autoFlipBackFacingNormalsCheckBox = nullptr;
        QComboBox* m_predictionModeCombo = nullptr;
        QWidget* m_spatialGridOptionsWidget = nullptr;
        QCheckBox* m_overrideSpatialGridCellSizeCheckBox = nullptr;
        QDoubleSpinBox* m_spatialGridCellSizeSpinBox = nullptr;
        QWidget* m_adaptiveMeshOptionsWidget = nullptr;
        QPushButton* m_selectAdaptiveRegionButton = nullptr;
        QDoubleSpinBox* m_adaptiveMeshSimplificationSpinBox = nullptr;
        QGroupBox* m_localConfigGroup = nullptr;
        QLabel* m_rotationAxisStatusLabel = nullptr;
        QLabel* m_periodicSectorLabel = nullptr;
        QComboBox* m_periodicAxisCombo = nullptr;
        QSpinBox* m_footprintCount = nullptr;
        QDoubleSpinBox* m_footprintHeight = nullptr;
        QPushButton* m_footprintStart = nullptr;
        QPushButton* m_footprintCancel = nullptr;
        QLabel* m_footprintStatus = nullptr;
        QLabel* m_footprintSummary = nullptr;
        QSpinBox* m_periodicSectorCountSpinBox = nullptr;
        QLabel* m_axisymmetricProfileSampleCountLabel = nullptr;
        QSpinBox* m_axisymmetricProfileSampleCountSpinBox = nullptr;
        QPushButton* m_pickRotationSurfaceButton = nullptr;
        QPushButton* m_selectProfileRegionButton = nullptr;
        QPushButton* m_previewLocalInputsButton = nullptr;
        QCheckBox* m_showCylindricalSurfaceCheckBox = nullptr;
        QCheckBox* m_showRotationAxisCheckBox = nullptr;
        QCheckBox* m_showLocalSectorCheckBox = nullptr;
        QCheckBox* m_showLocalSprayPointsCheckBox = nullptr;
        QPushButton* m_predictionButton = nullptr;
        QPushButton* m_cancelButton = nullptr;
        QProgressBar* m_progressBar = nullptr;
        QLabel* m_statusLabel = nullptr;
        QGroupBox* m_validationGroup = nullptr;
        QPushButton* m_setReferenceButton = nullptr;
        QPushButton* m_clearReferenceButton = nullptr;
        QPushButton* m_checkReferenceButton = nullptr;
        QLabel* m_referenceStatusLabel = nullptr;
        QGroupBox* m_simulationGroup = nullptr;
        QComboBox* m_simulationKindCombo = nullptr;
        QDoubleSpinBox* m_plateSideSpinBox = nullptr;
        QDoubleSpinBox* m_plateCellSpinBox = nullptr;
        QDoubleSpinBox* m_simulationDistanceSpinBox = nullptr;
        QDoubleSpinBox* m_trajectoryOverrunSpinBox = nullptr;
        QDoubleSpinBox* m_simulationIncidenceSpinBox = nullptr;
        QDoubleSpinBox* m_simulationAzimuthSpinBox = nullptr;
        QDoubleSpinBox* m_simulationToolRollSpinBox = nullptr;
        QDoubleSpinBox* m_pointDurationSpinBox = nullptr;
        QDoubleSpinBox* m_scanSpeedSpinBox = nullptr;
        QSpinBox* m_scanPassCountSpinBox = nullptr;
        QDoubleSpinBox* m_entrySpeedSpinBox = nullptr;
        QDoubleSpinBox* m_exitSpeedSpinBox = nullptr;
        QDoubleSpinBox* m_trajectoryPointIntervalSpinBox = nullptr;
        QDoubleSpinBox* m_scanStartXSpinBox = nullptr;
        QDoubleSpinBox* m_scanStartYSpinBox = nullptr;
        QDoubleSpinBox* m_scanEndXSpinBox = nullptr;
        QDoubleSpinBox* m_scanEndYSpinBox = nullptr;
        QPushButton* m_runSimulationButton = nullptr;
        QPushButton* m_exportSimulationButton = nullptr;
        QGroupBox* m_reproductionGroup = nullptr;
        QComboBox* m_reproductionAlgorithmCombo = nullptr;
        QLineEdit* m_reproductionConfigurationEdit = nullptr;
        QPushButton* m_selectReproductionConfigurationButton = nullptr;
        QPushButton* m_createReproductionTemplateButton = nullptr;
        QLabel* m_reproductionModelInputLabel = nullptr;
        QLabel* m_reproductionTrajectoryInputLabel = nullptr;
        QWidget* m_tzinavaRotationLabel = nullptr;
        QWidget* m_tzinavaRotationWidget = nullptr;
        QDoubleSpinBox* m_tzinavaRotationOriginXSpinBox = nullptr;
        QDoubleSpinBox* m_tzinavaRotationOriginYSpinBox = nullptr;
        QDoubleSpinBox* m_tzinavaRotationOriginZSpinBox = nullptr;
        QDoubleSpinBox* m_tzinavaRotationAxisXSpinBox = nullptr;
        QDoubleSpinBox* m_tzinavaRotationAxisYSpinBox = nullptr;
        QDoubleSpinBox* m_tzinavaRotationAxisZSpinBox = nullptr;
        QDoubleSpinBox* m_tzinavaAngularSpeedSpinBox = nullptr;
        QPushButton* m_runReproductionButton = nullptr;
        QPushButton* m_cancelReproductionButton = nullptr;
        QPushButton* m_exportReproductionButton = nullptr;
        QProgressBar* m_reproductionProgressBar = nullptr;
        QLabel* m_reproductionStatusLabel = nullptr;
        QGroupBox* m_speedOptimizationGroup = nullptr;
        QComboBox* m_speedOptScopeCombo = nullptr;
        QWidget* m_speedOptPassIndexLabel = nullptr;
        QSpinBox* m_speedOptPassIndexSpinBox = nullptr;
        QComboBox* m_speedOptTargetModeCombo = nullptr;
        QWidget* m_speedOptRefSpeedLabel = nullptr;
        QDoubleSpinBox* m_speedOptReferenceSpeedSpinBox = nullptr;
        QWidget* m_speedOptTargetThicknessLabel = nullptr;
        QDoubleSpinBox* m_speedOptTargetThicknessSpinBox = nullptr;
        QDoubleSpinBox* m_speedOptMinSpeedSpinBox = nullptr;
        QDoubleSpinBox* m_speedOptMaxSpeedSpinBox = nullptr;
        QDoubleSpinBox* m_speedOptSpacingSpinBox = nullptr;
        QDoubleSpinBox* m_speedOptSampleStepSpinBox = nullptr;
        QDoubleSpinBox* m_speedOptSmoothnessSpinBox = nullptr;
        QPushButton* m_runSpeedOptimizationButton = nullptr;
        QCheckBox* m_predictAfterOptimization = nullptr;
        QPushButton* m_restoreOriginalSpeedsButton = nullptr;
        QPushButton* m_exportSpeedOptimizationButton = nullptr;
        QString m_speedOptimizationOutput;
        QHash<int, QString> m_reproductionConfigurationPaths;
        int m_reproductionConfigurationAlgorithm = -1;
        bool m_reproductionControlsLocked = false;
        CoatingAnalysisMode m_mode{ CoatingAnalysisMode::Prediction };
        QTabBar* m_modeTabBar = nullptr;
        QVector<QWidget*> m_sharedSections;
        QVector<QWidget*> m_depositionGeometrySections;
        QVector<QWidget*> m_predictionSections;
        QString m_languageCode{ QStringLiteral("en") };
    };
}
