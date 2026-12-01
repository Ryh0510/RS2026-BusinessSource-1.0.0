#include "CollisionOptimizationPanel.h"
#include "NativeRunWidget.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QFrame>
#include <QGridLayout>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QSpinBox>
#include <QStackedWidget>
#include <QTimer>
#include <iostream>
#include <stdexcept>

using namespace robot_qt_viewer;
using namespace rws_native_program;

namespace {
void require(bool ok, const std::string& message)
{
    if(!ok) throw std::runtime_error(message);
    std::cout << "PASS " << message << '\n';
}

void verifyNoHorizontalOverflow(QWidget& root, int dockViewportWidth, const std::string& label)
{
    QScrollArea host;
    host.setFrameShape(QFrame::NoFrame);
    host.setWidgetResizable(true);
    host.setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    host.setWidget(&root);
    struct DetachRoot {
        QScrollArea& host;
        ~DetachRoot() { host.takeWidget(); }
    } detach{host};
    host.resize(dockViewportWidth, 720);
    host.show();
    QApplication::processEvents();

    const int availableWidth = host.viewport()->width();
    require(root.width() <= availableWidth,
        label + ": root width (" + std::to_string(root.width()) + ") fits inside viewport (" +
        std::to_string(availableWidth) + ")");

    for(QWidget* child : root.findChildren<QWidget*>()) {
        if(!child->isVisibleTo(&root) || child->width() <= 0 || child->height() <= 0) continue;
        if(qobject_cast<QAbstractButton*>(child) == nullptr &&
           qobject_cast<QComboBox*>(child) == nullptr &&
           qobject_cast<QAbstractSpinBox*>(child) == nullptr &&
           qobject_cast<QSlider*>(child) == nullptr &&
           qobject_cast<QProgressBar*>(child) == nullptr) {
            continue;
        }
        const QPoint topLeft = child->mapTo(&root, QPoint(0, 0));
        const int rightEdge = topLeft.x() + child->width();
        if(topLeft.x() < -1 || rightEdge > availableWidth + 1) {
            const std::string name = child->objectName().isEmpty()
                ? child->metaObject()->className()
                : child->objectName().toStdString();
            throw std::runtime_error(label + ": control '" + name + "' overflows horizontally (x=" +
                std::to_string(topLeft.x()) + ", right=" + std::to_string(rightEdge) +
                ", viewport=" + std::to_string(availableWidth) + ")");
        }
    }
    if (const auto* run = qobject_cast<const NativeRunWidget*>(&root)) {
        const auto* title = run->findChild<QLabel*>("nativeRobotRunTrajectoryExecutionTitle");
        const auto* speed = run->findChild<QCheckBox*>("nativeRobotRunTcpSpeedVisible");
        const auto* acceleration = run->findChild<QCheckBox*>("nativeRobotRunTcpAccelerationVisible");
        const auto* tcp = run->findChild<QCheckBox*>("nativeRobotRunTcpTrace");
        const auto x = [&](const QWidget* control) { return control->mapTo(&root, QPoint()).x(); };
        const auto centerY = [&](const QWidget* control) { return control->mapTo(&root, control->rect().center()).y(); };
        require(title && speed && acceleration && tcp, "TCP annotation header controls exist");
        require(x(title) < x(speed) && x(speed) < x(acceleration) && x(acceleration) < x(tcp),
            "TCP annotation header controls are ordered left to right");
        require(qAbs(centerY(title) - centerY(speed)) <= 1
                && qAbs(centerY(speed) - centerY(acceleration)) <= 1
                && qAbs(centerY(acceleration) - centerY(tcp)) <= 1,
            "The execution title and all three visibility controls share one row");
        require(speed->width() >= speed->sizeHint().width() &&
                acceleration->width() >= acceleration->sizeHint().width(),
            "Both checkbox labels fit their allocated widths");
        if(dockViewportWidth >= 440) {
            require(speed->text() == speed->accessibleName()
                    && acceleration->text() == acceleration->accessibleName(),
                "The full visibility labels appear when the panel has room");
        }
    }
    require(true, label + ": all interactive controls fit without right-edge clipping at " +
        std::to_string(dockViewportWidth) + "px");
}
} // namespace

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    try {
#ifdef Q_OS_WIN
        const int fontId = QFontDatabase::addApplicationFont(qEnvironmentVariable("WINDIR") + "/Fonts/msyh.ttc");
        if(fontId >= 0) app.setFont(QFont(QFontDatabase::applicationFontFamilies(fontId).front(), 10));
#endif
        // 1. Verify NativeRunWidget has zero right-edge clipping even in a narrow 256px dock viewport
        NativeRunWidget motionWidget;
        motionWidget.setRobots({{"m710ic_50_controller", "m710ic_50_controller"}}, "m710ic_50_controller");
        motionWidget.setRobotId("m710ic_50_controller");
        motionWidget.setJoints({"J1", "J2", "J3", "J4", "J5", "J6"},
            {"revolute", "revolute", "revolute", "revolute", "revolute", "revolute"});
        motionWidget.setJointDisplayValue("J1", 107.472, true);
        motionWidget.setTrajectories({{"t1", "Z5.LS [2400 点]", 100, 100}});
        motionWidget.setCollisionDetectors({{"det1", "rws_collision_optimization", true, true}}, "det1");

        const auto* fps = motionWidget.findChild<QComboBox*>("nativeRobotRunPlaybackFps");
        require(fps && fps->count() == 4 && fps->itemData(0).toInt() == 30
                && fps->itemData(1).toInt() == 60 && fps->itemData(2).toInt() == 125
                && fps->itemData(3).toInt() == 256 && motionWidget.trajectoryFrameRate() == 125,
            "Playback offers 30, 60, 125 and 256 FPS and defaults to 125");
        auto* speed = motionWidget.findChild<QCheckBox*>("nativeRobotRunTcpSpeedVisible");
        auto* acceleration = motionWidget.findChild<QCheckBox*>("nativeRobotRunTcpAccelerationVisible");
        const auto* tcp = motionWidget.findChild<QCheckBox*>("nativeRobotRunTcpTrace");
        require(speed && acceleration && tcp && !motionWidget.findChild<QWidget*>("nativeRobotRunTcpKinematics"),
            "TCP annotations have individual checkboxes in place of the inline plot");
        speed->setChecked(true);
        require(motionWidget.tcpSpeedVisible() && !motionWidget.tcpAccelerationVisible() && !tcp->isChecked(),
            "Speed annotations are independent of acceleration and the TCP trace");
        acceleration->setChecked(true);
        speed->setChecked(false);
        require(!motionWidget.tcpSpeedVisible() && motionWidget.tcpAccelerationVisible() && !tcp->isChecked(),
            "Acceleration annotations can be displayed alone");
        verifyNoHorizontalOverflow(motionWidget, 256, "NativeRunWidget@256px");
        verifyNoHorizontalOverflow(motionWidget, 300, "NativeRunWidget@300px");
        verifyNoHorizontalOverflow(motionWidget, 440, "NativeRunWidget@440px");

        // 2. Verify CollisionOptimizationPanel 2x2 grid, in-place ProgressBar swap, and zero horizontal clipping
        CollisionOptimizationPanel optPanel(nullptr);
        optPanel.setChoices({{"t1", "Z5.LS"}}, "t1");
        optPanel.setEndpoints({
            {CollisionOptimizationEndpoint::Kind::Link, "J6_link", "J6_link", true},
            {CollisionOptimizationEndpoint::Kind::Workpiece, "wp", "Azhaunhau", true}
        }, false);
        optPanel.setActionAvailability(false, true);

        verifyNoHorizontalOverflow(optPanel, 256, "CollisionOptimizationPanel(Idle)@256px");
        verifyNoHorizontalOverflow(optPanel, 300, "CollisionOptimizationPanel(Idle)@300px");

        auto* clearanceCheck = optPanel.findChild<QCheckBox*>("collisionOptimizationClearanceEnabled");
        auto* clearanceInput = optPanel.findChild<QDoubleSpinBox*>("collisionOptimizationClearance");
        require(clearanceCheck && clearanceInput && clearanceCheck->isVisibleTo(&optPanel) &&
                clearanceCheck->width() >= clearanceCheck->sizeHint().width(),
            "Minimum clearance checkbox has room for its indicator and label");
        require(clearanceCheck->isChecked() && clearanceInput->isEnabled() && clearanceInput->value()==8.,
            "Minimum clearance starts enabled at 8 mm");
        clearanceCheck->click();
        require(!clearanceInput->isEnabled(), "Minimum clearance checkbox disables its input");
        clearanceCheck->click();
        require(clearanceInput->isEnabled(), "Minimum clearance checkbox enables its input again");

        auto* pairsButton = optPanel.findChild<QPushButton*>("collisionOptimizationPairs");
        require(pairsButton && pairsButton->isEnabled(), "Collision pair dialog can be opened");
        bool footerVisible = false;
        bool pairSelectionApplied = false;
        QObject::connect(&optPanel, &CollisionOptimizationPanel::parametersEdited, &optPanel,
            [&pairSelectionApplied] { pairSelectionApplied = true; });
        QTimer::singleShot(0, &optPanel, [&] {
            auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
            if(!dialog) return;
            auto* buttons = dialog->findChild<QDialogButtonBox*>();
            auto* apply = buttons ? buttons->button(QDialogButtonBox::Ok) : nullptr;
            auto* cancel = buttons ? buttons->button(QDialogButtonBox::Cancel) : nullptr;
            const auto fits = [&](QPushButton* button) {
                return button && button->isVisibleTo(dialog) && button->width() >= button->sizeHint().width() &&
                    dialog->rect().contains(QRect(button->mapTo(dialog, QPoint()), button->size()));
            };
            footerVisible = fits(apply) && fits(cancel);
            if(footerVisible && apply->isEnabled()) apply->click();
            else dialog->reject();
        });
        pairsButton->click();
        require(footerVisible, "Collision pair dialog displays both buttons at their natural width");
        require(pairSelectionApplied, "Collision pair dialog applies the checked A and B endpoints");

        auto* params = optPanel.findChild<QWidget*>("collisionOptimizationParameters");
        auto* lockable = optPanel.findChild<QWidget*>("collisionOptimizationLockableParameters");
        auto* bafflesCheck = optPanel.findChild<QCheckBox*>("collisionOptimizationVirtualBaffles");
        auto* stack = optPanel.findChild<QStackedWidget*>("collisionOptimizationPrimaryStack");
        auto* startBtn = optPanel.findChild<QPushButton*>("collisionOptimizationStart");
        auto* applyBtn = optPanel.findChild<QPushButton*>("collisionOptimizationApply");
        auto* cancelApplyBtn = optPanel.findChild<QPushButton*>("collisionOptimizationCancelApply");
        auto* progressBar = optPanel.findChild<QProgressBar*>("collisionOptimizationProgress");
        auto* gridWidget = optPanel.findChild<QWidget*>("collisionOptimizationActionGrid");
        auto* stopBtn = optPanel.findChild<QPushButton*>("collisionOptimizationStop");
        auto* pauseBtn = optPanel.findChild<QPushButton*>("collisionOptimizationPause");
        auto* resumeBtn = optPanel.findChild<QPushButton*>("collisionOptimizationResume");
        auto* exportBtn = optPanel.findChild<QPushButton*>("collisionOptimizationExport");

        require(params && lockable && bafflesCheck && stack && startBtn && progressBar &&
                gridWidget && stopBtn && pauseBtn && resumeBtn && exportBtn,
            "CollisionOptimizationPanel instantiates all required controls");

        require(applyBtn && cancelApplyBtn && applyBtn->isVisibleTo(&optPanel) && cancelApplyBtn->isVisibleTo(&optPanel) &&
                applyBtn->isEnabled() && !cancelApplyBtn->isEnabled() && !startBtn->isEnabled(),
            "Draft can be applied but cannot start optimization");
        require(optPanel.previewLayers().value("surface_points").toBool() && optPanel.previewLayers().value("surface_line").toBool() &&
                !optPanel.previewLayers().value("tcp_points").toBool() && !optPanel.previewLayers().value("tcp_line").toBool(),
            "The default preview shows surface dots and path only");
        auto tcpDefaults = optPanel.options();
        tcpDefaults.sprayInputKind = "tcp";
        optPanel.applyDefaults(tcpDefaults);
        require(!optPanel.previewLayers().value("surface_points").toBool() && !optPanel.previewLayers().value("surface_line").toBool() &&
                optPanel.previewLayers().value("tcp_points").toBool() && optPanel.previewLayers().value("tcp_line").toBool(),
            "TCP input previews TCP dots and line only by default");
        optPanel.setApplicationState(true, true);
        require(applyBtn->isEnabled() && cancelApplyBtn->isEnabled() && !startBtn->isEnabled(),
            "An edited draft requires reapplication before Start");
        optPanel.setApplicationState(true, false);
        require(!applyBtn->isEnabled() && cancelApplyBtn->isEnabled() && startBtn->isEnabled(),
            "An applied draft enables Start");
        auto* precisionCheck = optPanel.findChild<QCheckBox*>("collisionOptimizationPrecisionSearchEnabled");
        require(precisionCheck && precisionCheck->isVisibleTo(&optPanel) && precisionCheck->isEnabled() &&
                !precisionCheck->isChecked() && !optPanel.options().precisionSearchEnabled &&
                precisionCheck->mapTo(&optPanel, QPoint()).y() < stack->mapTo(&optPanel, QPoint()).y(),
            "Precision search is visible above Start and defaults off");
        precisionCheck->click();
        require(optPanel.options().precisionSearchEnabled && startBtn->isEnabled(),
            "Precision search can be enabled after applying collision settings");
        optPanel.setRunning(true);
        require(!precisionCheck->isEnabled() && precisionCheck->isChecked(),
            "Precision configuration is locked during optimization");
        optPanel.setRunning(false);

        auto* gridLayout = qobject_cast<QGridLayout*>(gridWidget->layout());
        require(gridLayout != nullptr &&
                gridLayout->itemAtPosition(0, 0)->widget() == stopBtn &&
                gridLayout->itemAtPosition(0, 1)->widget() == pauseBtn &&
                gridLayout->itemAtPosition(1, 0)->widget() == resumeBtn &&
                gridLayout->itemAtPosition(1, 1)->widget() == exportBtn,
            "CollisionOptimizationPanel action buttons form a 2x2 side-by-side grid");

        optPanel.setRunning(true);
        verifyNoHorizontalOverflow(optPanel, 256, "CollisionOptimizationPanel(Running)@256px");
        require(stack->currentWidget() == progressBar &&
                !lockable->isEnabled() &&
                !bafflesCheck->isEnabled() &&
                stopBtn->isEnabled() &&
                pauseBtn->isEnabled() &&
                !resumeBtn->isEnabled() &&
                exportBtn->isEnabled(),
            "Running state swaps Start button in-place to ProgressBar and keeps parameters visible");

        optPanel.setRunning(false);
        optPanel.setActionAvailability(true, true);
        require(stack->currentWidget() == startBtn &&
                resumeBtn->isEnabled() &&
                exportBtn->isEnabled() &&
                !stopBtn->isEnabled() &&
                !pauseBtn->isEnabled(),
            "Paused/interrupted state restores Start button and enables Continue & Export");

        std::cout << "All RobotRun panel UI layout tests passed.\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
