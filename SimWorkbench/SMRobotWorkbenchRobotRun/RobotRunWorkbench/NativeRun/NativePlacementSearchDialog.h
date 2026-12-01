#pragma once
#include <NativePlanning/ProjectMotionPlanning/PlacementSearch.h>
#include <QDialog>
#include <QJsonObject>
#include <memory>

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QPushButton;
class QProgressBar;
class QTableWidget;
class QTimer;

namespace robot_qt_viewer {
class RobotQtViewerDocumentContext;

class NativePlacementSearchDialog : public QDialog {
public:
    NativePlacementSearchDialog(rws_native_program::PlacementSearchRequest request,RobotQtViewerDocumentContext&,
        const QJsonObject& normalizedRecord,const QString& trajectoryId,
        std::function<void()> invalidate,QWidget* parent=nullptr);
    ~NativePlacementSearchDialog() override;
    void reject() override;
private:
    struct Job;
    void startSearch();
    void poll();
    void showResults();
    void restorePreview();
    void preview();
    void apply(bool restoreReference=false);
    bool currentSnapshot();
    void updateActions();
    rws_native_program::PlacementSearchOptions options() const;
    rws_native_program::PlacementSearchRequest m_request;
    RobotQtViewerDocumentContext& m_context;
    QJsonObject m_record;
    QString m_trajectoryId;
    std::function<void()> m_invalidate;
    std::uint64_t m_expectedRevision=0;
    std::shared_ptr<Job> m_job;
    rws_native_program::PlacementSearchResult m_result;
    bool m_preview=false,m_contextAlive=true;
    QGroupBox* m_configuration=nullptr;
    QComboBox *m_axis=nullptr,*m_direction=nullptr,*m_quality=nullptr;
    QCheckBox *m_strict=nullptr,*m_rotate=nullptr;
    QDoubleSpinBox *m_minimum[3]{},*m_maximum[3]{};
    QPushButton *m_start=nullptr,*m_cancel=nullptr,*m_previewButton=nullptr,*m_apply=nullptr,*m_restore=nullptr;
    QTableWidget* m_table=nullptr;
    QLabel* m_status=nullptr;
    QProgressBar* m_progress=nullptr;
    QTimer* m_timer=nullptr;
};
}
