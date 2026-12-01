#include "NativeRunWidget.h"

#include "CollisionResultsWidget.h"
#include "RobotQtWidgetUtils.h"
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QFormLayout>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSlider>
#include <QSpinBox>
#include <QStyle>
#include <QStringList>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace
{
    class ExecutionHeader final : public QWidget
    {
    public:
        ExecutionHeader(QLabel* title, QCheckBox* speed, QCheckBox* acceleration,
            QLabel* traceLabel, QCheckBox* trace, QWidget* parent)
            : QWidget(parent), m_speed(speed), m_acceleration(acceleration), m_traceLabel(traceLabel)
        {
            setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
            auto* row = new QHBoxLayout(this);
            row->setContentsMargins(0, 0, 0, 0);
            row->setSpacing(4);
            row->setSizeConstraint(QLayout::SetNoConstraint);
            row->addWidget(title);
            row->addWidget(speed);
            row->addWidget(acceleration);
            row->addStretch();
            row->addWidget(traceLabel);
            row->addWidget(trace);
        }

    protected:
        void resizeEvent(QResizeEvent* event) override
        {
            QWidget::resizeEvent(event);
            const auto tcpVisibility = QStringLiteral("TCP可视化");
            m_speed->setText(m_speed->accessibleName());
            m_acceleration->setText(m_acceleration->accessibleName());
            m_traceLabel->setText(tcpVisibility);
            if(layout()->sizeHint().width() > width()) {
                m_speed->setText(QStringLiteral("速度"));
                m_acceleration->setText(QStringLiteral("加速度"));
                m_traceLabel->setText(QStringLiteral("TCP"));
            }
        }

    private:
        QCheckBox* m_speed;
        QCheckBox* m_acceleration;
        QLabel* m_traceLabel;
    };

    struct JointDisplayRange
    {
        double minimum = -100.0;
        double maximum = 100.0;
        double sliderScale = 10.0;
        int decimals = 3;
        double singleStep = 0.01;
        QString suffix = " raw";
    };

    bool isParallelPoseAngular(const QString& jointName)
    {
        return jointName == QStringLiteral("parallel.pose.roll") ||
            jointName == QStringLiteral("parallel.pose.pitch") ||
            jointName == QStringLiteral("parallel.pose.yaw");
    }

    bool isParallelPoseLinear(const QString& jointName)
    {
        return jointName == QStringLiteral("parallel.pose.x") ||
            jointName == QStringLiteral("parallel.pose.y") ||
            jointName == QStringLiteral("parallel.pose.z");
    }

    bool isParallelActuator(const QString& jointName)
    {
        return jointName.startsWith(QStringLiteral("parallel.actuator."));
    }

    void calibrateActuatorRange(
        QSlider* slider,
        QDoubleSpinBox* valueSpin,
        double sliderScale,
        bool& rangeCalibrated,
        double length)
    {
        if(!std::isfinite(length) ||
            length <= 0.0 ||
            slider == nullptr ||
            valueSpin == nullptr) {
            return;
        }

        if(rangeCalibrated &&
            length >= valueSpin->minimum() &&
            length <= valueSpin->maximum()) {
            return;
        }

        const double minimum = std::max(0.001, length * 0.5);
        const double maximum = std::max(minimum + 0.001, length * 1.5);
        slider->setRange(
            static_cast<int>(minimum * sliderScale),
            static_cast<int>(maximum * sliderScale));
        valueSpin->setRange(minimum, maximum);
        rangeCalibrated = true;
    }

    JointDisplayRange jointDisplayRangeFor(const QString& jointName, bool revolute)
    {
        if(isParallelPoseAngular(jointName)) {
            return JointDisplayRange{ -45.0, 45.0, 10.0, 3, 1.0, " deg" };
        }
        if(isParallelPoseLinear(jointName)) {
            return JointDisplayRange{ -1.0, 1.0, 1000.0, 4, 0.001, " m" };
        }
        if(isParallelActuator(jointName)) {
            return JointDisplayRange{ 0.001, 2.0, 1000.0, 4, 0.001, " m" };
        }
        if(revolute) {
            return JointDisplayRange{ -180.0, 180.0, 10.0, 3, 1.0, " deg" };
        }
        return JointDisplayRange{};
    }
}

NativeRunWidget::NativeRunWidget(QWidget* parent)
    : QWidget(parent)
{
    robot_qt_viewer::makeHorizontallyCompressible(this);
    auto* motionLayout = new QVBoxLayout(this);
    motionLayout->setContentsMargins(2, 4, 2, 4);
    motionLayout->setSpacing(6);
    motionLayout->setSizeConstraint(QLayout::SetNoConstraint);

    motionLayout->addWidget(robot_qt_viewer::makePanelTitle("Robot Selection", this));
    m_robotCombo = new QComboBox(this);
    robot_qt_viewer::configureInspectorEntityCombo(m_robotCombo, 6);
    connect(m_robotCombo, static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
        this, [this]() {
            if(m_updatingUi || m_robotCombo == nullptr) {
                return;
            }
            emit robotSelectionChanged(currentRobotId());
        });
    motionLayout->addWidget(m_robotCombo);

    motionLayout->addWidget(robot_qt_viewer::makePanelTitle("Joint Control", this));
    m_jointRobotLabel = new QLabel("No robot selected", this);
    m_jointRobotLabel->setWordWrap(true);
    robot_qt_viewer::makeHorizontallyCompressible(m_jointRobotLabel);
    motionLayout->addWidget(m_jointRobotLabel);

    auto* autoLayout = new QGridLayout();
    autoLayout->setContentsMargins(0, 0, 0, 0);
    autoLayout->setSpacing(6);

    m_autoMotionMode = new QComboBox(this);
    m_autoMotionMode->setObjectName(QStringLiteral("autoMotionMode"));
    m_autoMotionMode->addItems({QStringLiteral("默认自动运动"),QStringLiteral("联合运动")});
    robot_qt_viewer::configureInspectorCombo(m_autoMotionMode, 4);
    autoLayout->addWidget(m_autoMotionMode, 0, 0);

    m_applyInitialPoseButton = new QPushButton("Apply as Initial Pose", this);
    robot_qt_viewer::configureActionButton(
        m_applyInitialPoseButton,
        robot_qt_viewer::UiActionRole::Accent);
    connect(m_applyInitialPoseButton, &QPushButton::clicked, this, &NativeRunWidget::applyInitialPoseRequested);
    autoLayout->addWidget(m_applyInitialPoseButton, 0, 1);

    m_autoMotionCheck = new QPushButton(QStringLiteral("开始自动运动"), this);
    m_autoMotionCheck->setObjectName(QStringLiteral("autoMotionToggle"));
    m_autoMotionCheck->setCheckable(true);
    robot_qt_viewer::configureActionButton(
        m_autoMotionCheck,
        robot_qt_viewer::UiActionRole::Standard);
    connect(m_autoMotionCheck, &QPushButton::toggled, this, [this]() {
        m_autoMotionCheck->setText(m_autoMotionCheck->isChecked()?QStringLiteral("停止自动运动"):QStringLiteral("开始自动运动"));
        if(!m_updatingUi) {
            emit autoMotionChanged();
        }
    });
    autoLayout->addWidget(m_autoMotionCheck, 1, 0, 1, 2);

    m_autoAmplitudeSpin = new QDoubleSpinBox(this);
    robot_qt_viewer::makeHorizontallyCompressible(m_autoAmplitudeSpin);
    m_autoAmplitudeSpin->setRange(0.0, 360.0);
    m_autoAmplitudeSpin->setDecimals(3);
    m_autoAmplitudeSpin->setSingleStep(5.0);
    m_autoAmplitudeSpin->setValue(30.0);
    m_autoAmplitudeSpin->setPrefix("Amp ");
    m_autoAmplitudeSpin->setSuffix(" deg");
    m_autoAmplitudeSpin->setToolTip("Auto motion amplitude (deg/raw).");
    connect(m_autoAmplitudeSpin, static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged), this, [this]() {
        if(!m_updatingUi) {
            emit autoMotionChanged();
        }
    });
    autoLayout->addWidget(m_autoAmplitudeSpin, 2, 0);

    m_autoSpeedSpin = new QDoubleSpinBox(this);
    robot_qt_viewer::makeHorizontallyCompressible(m_autoSpeedSpin);
    m_autoSpeedSpin->setRange(0.0, 20.0);
    m_autoSpeedSpin->setDecimals(3);
    m_autoSpeedSpin->setSingleStep(0.1);
    m_autoSpeedSpin->setValue(1.0);
    m_autoSpeedSpin->setPrefix("Speed ");
    m_autoSpeedSpin->setToolTip("Auto motion speed.");
    connect(m_autoSpeedSpin, static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged), this, [this]() {
        if(!m_updatingUi) {
            emit autoMotionChanged();
        }
    });
    autoLayout->addWidget(m_autoSpeedSpin, 2, 1);
    robot_qt_viewer::configureInspectorGrid(autoLayout);
    motionLayout->addLayout(autoLayout);

    auto* solverForm = new QFormLayout;
    robot_qt_viewer::configureInspectorForm(solverForm);
    m_ikSolverMode = new QComboBox(this);
    m_ikSolverMode->setObjectName(QStringLiteral("nativeRobotRunIkSolverMode"));
    m_ikSolverMode->addItems({QStringLiteral("自动判断"),QStringLiteral("原逆解"),QStringLiteral("联合逆解")});
    m_ikSolverMode->setToolTip(QStringLiteral("决定导入轨迹和演示的逆解器，与轨迹坐标系类型无关。自动判断：有转台绑定走联合逆解，普通机器人走原逆解。用户坐标系默认绑定转台盘面中心。"));
    robot_qt_viewer::configureInspectorCombo(m_ikSolverMode, 4);
    solverForm->addRow(QStringLiteral("逆解方式"),m_ikSolverMode);
    motionLayout->addLayout(solverForm);
    m_cylinderSettings = new QWidget(this);
    robot_qt_viewer::makeHorizontallyCompressible(m_cylinderSettings);
    auto* cylinder = new QFormLayout(m_cylinderSettings);
    robot_qt_viewer::configureInspectorForm(cylinder);
    cylinder->setContentsMargins(0,0,0,0);
    auto* example = new QPushButton(QStringLiteral("添加 Panda＋转台示例"),m_cylinderSettings);
    example->setObjectName(QStringLiteral("addCoordinatedExample"));
    example->setToolTip(QStringLiteral("向当前项目添加独立的 Panda 与转台组合；保留已有机器人。"));
    robot_qt_viewer::configureActionButton(example, robot_qt_viewer::UiActionRole::Standard);
    cylinder->addRow(example);
    connect(example,&QPushButton::clicked,this,&NativeRunWidget::coordinatedExampleRequested);
    auto* generate = new QPushButton(QStringLiteral("生成并准备圆柱栅格"),m_cylinderSettings);
    generate->setObjectName(QStringLiteral("prepareCylinderRaster"));
    robot_qt_viewer::configureActionButton(generate, robot_qt_viewer::UiActionRole::Standard);
    cylinder->addRow(generate);
    connect(generate,&QPushButton::clicked,this,&NativeRunWidget::cylinderTemplateRequested);
    motionLayout->addWidget(m_cylinderSettings);
    m_cylinderSettings->hide();
    connect(m_autoMotionMode,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this](int mode) {
        m_cylinderSettings->setVisible(mode==1);
        m_autoMotionCheck->setVisible(mode==0);
        m_autoAmplitudeSpin->setVisible(mode==0); m_autoSpeedSpin->setVisible(mode==0);
        emit motionTemplateChanged();
    });
    connect(m_ikSolverMode,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this](){emit motionTemplateChanged();});

    m_jointRowsWidget = new QWidget(this);
    robot_qt_viewer::makeHorizontallyCompressible(m_jointRowsWidget);
    m_jointRowsLayout = new QVBoxLayout(m_jointRowsWidget);
    m_jointRowsLayout->setContentsMargins(0, 2, 0, 2);
    m_jointRowsLayout->setSpacing(6);
    m_jointRowsLayout->setSizeConstraint(QLayout::SetNoConstraint);
    m_jointRowsLayout->addStretch(1);
    m_jointRowsWidget->setLayout(m_jointRowsLayout);

    auto* executionTitle = robot_qt_viewer::makePanelTitle(QStringLiteral("轨迹执行"), this);
    executionTitle->setObjectName(QStringLiteral("nativeRobotRunTrajectoryExecutionTitle"));
    auto* traceLabel = new QLabel(QStringLiteral("TCP可视化"), this);
    m_tcpTraceCheck = new QCheckBox(this);
    m_tcpTraceCheck->setObjectName(QStringLiteral("nativeRobotRunTcpTrace"));
    m_tcpTraceCheck->setAccessibleName(QStringLiteral("TCP可视化"));
    m_tcpTraceCheck->setToolTip(QStringLiteral("显示当前仿真TCP的运行轨迹，与Agent网页同步。"));
    traceLabel->setBuddy(m_tcpTraceCheck);
    m_tcpSpeedCheck = new QCheckBox(QStringLiteral("速度可视化"), this);
    m_tcpSpeedCheck->setObjectName(QStringLiteral("nativeRobotRunTcpSpeedVisible"));
    m_tcpSpeedCheck->setAccessibleName(m_tcpSpeedCheck->text());
    m_tcpSpeedCheck->setToolTip(m_tcpSpeedCheck->text());
    m_tcpAccelerationCheck = new QCheckBox(QStringLiteral("加速度可视化"), this);
    m_tcpAccelerationCheck->setObjectName(QStringLiteral("nativeRobotRunTcpAccelerationVisible"));
    m_tcpAccelerationCheck->setAccessibleName(m_tcpAccelerationCheck->text());
    m_tcpAccelerationCheck->setToolTip(m_tcpAccelerationCheck->text());
    motionLayout->addWidget(new ExecutionHeader(executionTitle, m_tcpSpeedCheck,
        m_tcpAccelerationCheck, traceLabel, m_tcpTraceCheck, this));
    connect(m_tcpSpeedCheck, &QCheckBox::toggled, this, &NativeRunWidget::tcpKinematicsVisibilityChanged);
    connect(m_tcpAccelerationCheck, &QCheckBox::toggled, this, &NativeRunWidget::tcpKinematicsVisibilityChanged);

    auto* playbackOptsLayout = new QGridLayout();
    playbackOptsLayout->setContentsMargins(0, 0, 0, 0);
    playbackOptsLayout->setSpacing(6);
    m_trajectoryPlaybackRate = new QDoubleSpinBox(this);
    m_trajectoryPlaybackRate->setObjectName(QStringLiteral("nativeRobotRunPlaybackRate"));
    m_trajectoryPlaybackRate->setRange(0.5,100.0);
    m_trajectoryPlaybackRate->setDecimals(1);
    m_trajectoryPlaybackRate->setSingleStep(0.5);
    m_trajectoryPlaybackRate->setSuffix(QStringLiteral("×"));
    m_trajectoryPlaybackRate->setValue(1.0);
    m_trajectoryPlaybackRate->setToolTip(QStringLiteral("仿真播放倍率：0.5×～100×，播放中可调整。"));
    robot_qt_viewer::makeHorizontallyCompressible(m_trajectoryPlaybackRate);
    playbackOptsLayout->addWidget(m_trajectoryPlaybackRate, 0, 0);

    m_trajectoryInterpolation=new QComboBox(this);
    m_trajectoryInterpolation->setObjectName("nativeRobotRunInterpolationMode");
    m_trajectoryInterpolation->setAccessibleName(QStringLiteral("轨迹插值模式"));
    m_trajectoryInterpolation->addItem(QStringLiteral("直线"),"linear");
    m_trajectoryInterpolation->addItem(QStringLiteral("CNTv1"),"CNTv1");
    m_trajectoryInterpolation->addItem(QStringLiteral("CNTv2"),"CNTv2");
    m_trajectoryInterpolation->setCurrentIndex(m_trajectoryInterpolation->findData("CNTv2"));
    m_trajectoryInterpolation->setProperty("interpolationRevision",0.0);
    m_trajectoryInterpolation->setToolTip(QStringLiteral("直线模式在拐角停靠。CNTv1 使用原插值，CNTv2 使用 8 ms ITP 双级 FIR，默认以 4 ms 输出。"));
    robot_qt_viewer::configureInspectorCombo(m_trajectoryInterpolation, 5);
    playbackOptsLayout->addWidget(m_trajectoryInterpolation, 0, 1);
    robot_qt_viewer::configureInspectorGrid(playbackOptsLayout);
    motionLayout->addLayout(playbackOptsLayout);

    connect(m_trajectoryInterpolation,QOverload<int>::of(&QComboBox::currentIndexChanged),this,
        [this](){
            m_trajectoryInterpolation->setProperty("interpolationRevision",m_trajectoryInterpolation->property("interpolationRevision").toDouble()+1);
            emit trajectoryInterpolationChanged();
        });
    connect(m_tcpTraceCheck,&QCheckBox::toggled,this,&NativeRunWidget::tcpTraceVisibilityChanged);
    connect(m_trajectoryPlaybackRate,QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,&NativeRunWidget::trajectoryPlaybackRateChanged);

    auto* trajectoryLayout = new QGridLayout();
    trajectoryLayout->setContentsMargins(0, 0, 0, 0);
    trajectoryLayout->setSpacing(6);
    m_trajectoryCombo = new QComboBox(this);
    m_trajectoryCombo->setObjectName(QStringLiteral("nativeRobotRunProgramCombo"));
    robot_qt_viewer::configureInspectorEntityCombo(m_trajectoryCombo, 6);
    trajectoryLayout->addWidget(m_trajectoryCombo, 0, 0, 1, 3);
    m_trajectoryFileButton = new QPushButton(QStringLiteral("加载文件…"), this);
    robot_qt_viewer::configureActionButton(
        m_trajectoryFileButton,
        robot_qt_viewer::UiActionRole::Standard);
    m_trajectoryFps = new QComboBox(this);
    m_trajectoryFps->setObjectName(QStringLiteral("nativeRobotRunPlaybackFps"));
    m_trajectoryFps->addItem(QStringLiteral("30 帧/秒"), 30);
    m_trajectoryFps->addItem(QStringLiteral("60 帧/秒"), 60);
    m_trajectoryFps->addItem(QStringLiteral("125 帧/秒"), 125);
    m_trajectoryFps->addItem(QStringLiteral("256 帧/秒"), 256);
    m_trajectoryFps->setCurrentIndex(m_trajectoryFps->findData(rws_native_program::ProgramDemoTrajectory::defaultFrameRate));
    m_trajectoryFps->setToolTip(QStringLiteral("画面刷新帧率。运动模型固定以 8 ms ITP 和 4 ms 滤波计算。"));
    robot_qt_viewer::configureInspectorCombo(m_trajectoryFps, 4);
    m_trajectoryLoadButton = new QPushButton(QStringLiteral("准备演示"), this);
    m_trajectoryLoadButton->setObjectName(QStringLiteral("nativeRobotRunProgramPrepare"));
    m_placementSearchButton = new QPushButton(QStringLiteral("一键查找最优摆放位置…"), this);
    m_placementSearchButton->setObjectName(QStringLiteral("nativeRobotRunPlacementSearch"));
    m_placementSearchButton->setToolTip(QStringLiteral("以当前用户坐标系为基准，搜索工件位置和朝向，验证完整轨迹逆解。"));
    robot_qt_viewer::configureActionButton(
        m_placementSearchButton,
        robot_qt_viewer::UiActionRole::Standard);
    connect(m_placementSearchButton,&QPushButton::clicked,this,&NativeRunWidget::placementSearchRequested);
    m_trajectoryOptimizationButton=new QPushButton(QStringLiteral("一键优化当前轨迹…"),this);
    m_trajectoryOptimizationButton->setObjectName(QStringLiteral("nativeRobotRunTrajectoryOptimize"));
    m_trajectoryOptimizationButton->setToolTip(QStringLiteral("固定当前工件位置与原速度：GPU构型搜索、奇异与连续性修复、关节速度和加速度优化；超限只报告，不自动降速。无需网页。"));
    robot_qt_viewer::configureActionButton(
        m_trajectoryOptimizationButton,
        robot_qt_viewer::UiActionRole::Standard);
    connect(m_trajectoryOptimizationButton,&QPushButton::clicked,this,&NativeRunWidget::trajectoryOptimizationRequested);
    m_trajectoryExportButton = new QPushButton(QStringLiteral("轨迹导出…"), this);
    m_trajectoryExportButton->setObjectName(QStringLiteral("nativeRobotRunTrajectoryExport"));
    m_trajectoryExportButton->setToolTip(QStringLiteral("导出当前轨迹，保留原速度；在保存窗口选择 TXT、MOD 或 LS 格式。"));
    robot_qt_viewer::configureActionButton(
        m_trajectoryExportButton,
        robot_qt_viewer::UiActionRole::Standard);
    connect(m_trajectoryExportButton, &QPushButton::clicked, this, &NativeRunWidget::trajectoryExportRequested);
    m_trajectoryStartButton = new QPushButton(QStringLiteral("开始"), this);
    m_trajectoryStartButton->setObjectName(QStringLiteral("nativeRobotRunProgramStart"));
    m_trajectoryPauseButton = new QPushButton(QStringLiteral("暂停"), this);
    m_trajectoryPauseButton->setObjectName(QStringLiteral("nativeRobotRunProgramPause"));
    m_trajectoryStopButton = new QPushButton(QStringLiteral("停止"), this);
    m_trajectoryStopButton->setObjectName(QStringLiteral("nativeRobotRunProgramStop"));
    m_trajectoryStepButton = new QPushButton("Step", this);
    robot_qt_viewer::configureActionButton(
        m_trajectoryLoadButton,
        robot_qt_viewer::UiActionRole::Standard);
    robot_qt_viewer::configureActionButton(
        m_trajectoryStartButton,
        robot_qt_viewer::UiActionRole::Primary);
    robot_qt_viewer::configureActionButton(
        m_trajectoryPauseButton,
        robot_qt_viewer::UiActionRole::Accent);
    robot_qt_viewer::configureActionButton(
        m_trajectoryStopButton,
        robot_qt_viewer::UiActionRole::Destructive);
    robot_qt_viewer::configureActionButton(
        m_trajectoryStepButton,
        robot_qt_viewer::UiActionRole::Standard);
    trajectoryLayout->addWidget(m_trajectoryLoadButton, 1, 0);
    trajectoryLayout->addWidget(m_trajectoryStartButton, 1, 1);
    trajectoryLayout->addWidget(m_trajectoryPauseButton, 1, 2);
    trajectoryLayout->addWidget(m_trajectoryStopButton, 2, 0);
    m_trajectoryStepButton->hide();
    trajectoryLayout->addWidget(m_trajectoryFileButton, 2, 1);
    trajectoryLayout->addWidget(m_trajectoryFps, 2, 2);
    m_trajectoryStatus = new QLabel("No trajectory loaded", this);
    m_trajectoryStatus->setObjectName(QStringLiteral("nativeRobotRunProgramStatus"));
    m_trajectoryStatus->setWordWrap(true);
    robot_qt_viewer::makeHorizontallyCompressible(m_trajectoryStatus);
    trajectoryLayout->addWidget(m_placementSearchButton, 3, 0, 1, 3);
    trajectoryLayout->addWidget(m_trajectoryOptimizationButton,4,0,1,3);
    m_collisionOptimizationButton = new QPushButton(tr("碰撞优化…"), this);
    m_collisionOptimizationButton->setObjectName(QStringLiteral("nativeRobotRunCollisionOptimization"));
    m_collisionOptimizationButton->setEnabled(false);
    robot_qt_viewer::configureActionButton(
        m_collisionOptimizationButton,
        robot_qt_viewer::UiActionRole::Accent);
    connect(m_collisionOptimizationButton, &QPushButton::clicked, this,
        &NativeRunWidget::collisionOptimizationRequested);
    trajectoryLayout->addWidget(m_collisionOptimizationButton,8,0,1,3);
    auto* cntLayout = new QGridLayout;
    cntLayout->setContentsMargins(0, 0, 0, 0);
    cntLayout->setHorizontalSpacing(6);
    cntLayout->setVerticalSpacing(2);
    m_trajectoryMiddleCnt = new QSpinBox(this);
    m_trajectoryMiddleCnt->setObjectName(QStringLiteral("nativeRobotRunExportMiddleCnt"));
    m_trajectoryTransitionCnt = new QSpinBox(this);
    m_trajectoryTransitionCnt->setObjectName(QStringLiteral("nativeRobotRunExportTransitionCnt"));
    for(auto* spin : {m_trajectoryMiddleCnt, m_trajectoryTransitionCnt}) {
        spin->setRange(0,100);
        spin->setValue(100);
        spin->setToolTip(QStringLiteral("仅用于LS导出，边界点跟随到达前的段；不修改轨迹、速度或优化参数。"));
        robot_qt_viewer::makeHorizontallyCompressible(spin);
    }
    auto* middleLabel = new QLabel(QStringLiteral("中间点 CNT"),this);
    auto* transitionLabel = new QLabel(QStringLiteral("过渡点 CNT"),this);
    middleLabel->setWordWrap(true);
    transitionLabel->setWordWrap(true);
    robot_qt_viewer::makeHorizontallyCompressible(middleLabel);
    robot_qt_viewer::makeHorizontallyCompressible(transitionLabel);
    middleLabel->setBuddy(m_trajectoryMiddleCnt);
    transitionLabel->setBuddy(m_trajectoryTransitionCnt);
    cntLayout->addWidget(middleLabel, 0, 0);
    cntLayout->addWidget(transitionLabel, 0, 1);
    cntLayout->addWidget(m_trajectoryMiddleCnt, 1, 0);
    cntLayout->addWidget(m_trajectoryTransitionCnt, 1, 1);
    robot_qt_viewer::configureInspectorGrid(cntLayout);
    trajectoryLayout->addLayout(cntLayout,5,0,1,3);
    trajectoryLayout->addWidget(m_trajectoryExportButton,6,0,1,3);
    trajectoryLayout->addWidget(m_trajectoryStatus, 7, 0, 1, 3);
    robot_qt_viewer::configureInspectorGrid(trajectoryLayout);
    motionLayout->addLayout(trajectoryLayout);

    motionLayout->addWidget(robot_qt_viewer::makePanelTitle(QStringLiteral("关节位置"), this));
    motionLayout->addWidget(m_jointRowsWidget);

    connect(m_trajectoryFileButton, &QPushButton::clicked, this, &NativeRunWidget::trajectoryFileRequested);
    connect(m_trajectoryCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        const auto middle = m_trajectoryCombo->currentData(Qt::UserRole + 1);
        const auto transition = m_trajectoryCombo->currentData(Qt::UserRole + 2);
        if(middle.isValid() && middle.toInt() >= 0) m_trajectoryMiddleCnt->setValue(middle.toInt());
        if(transition.isValid() && transition.toInt() >= 0) m_trajectoryTransitionCnt->setValue(transition.toInt());
        emit trajectorySelectionChanged();
    });
    connect(m_trajectoryLoadButton, &QPushButton::clicked, this, [this]() {
        emit trajectoryLoadRequested(currentTrajectoryId());
    });
    connect(m_trajectoryStartButton, &QPushButton::clicked,
        this, &NativeRunWidget::trajectoryStartRequested);
    connect(m_trajectoryPauseButton, &QPushButton::clicked,
        this, &NativeRunWidget::trajectoryPauseRequested);
    connect(m_trajectoryStopButton, &QPushButton::clicked,
        this, &NativeRunWidget::trajectoryStopRequested);
    connect(m_trajectoryStepButton, &QPushButton::clicked,
        this, &NativeRunWidget::trajectoryStepRequested);

    m_collisionSeparator = new QFrame(this);
    m_collisionSeparator->setFrameShape(QFrame::HLine);
    m_collisionSeparator->setFrameShadow(QFrame::Sunken);
    motionLayout->addWidget(m_collisionSeparator);

    motionLayout->addWidget(robot_qt_viewer::makePanelTitle("Collision Detector", this));

    auto* collisionControlLayout = new QGridLayout();
    collisionControlLayout->setContentsMargins(0, 0, 0, 0);
    collisionControlLayout->setSpacing(6);

    m_collisionDetectorCombo = new QComboBox(this);
    robot_qt_viewer::configureInspectorEntityCombo(m_collisionDetectorCombo, 6);
    connect(m_collisionDetectorCombo, static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
        this, [this]() {
            if(m_updatingUi || m_collisionDetectorCombo == nullptr) {
                return;
            }
            emit collisionDetectorSelectionChanged(currentCollisionDetectorId());
        });
    collisionControlLayout->addWidget(m_collisionDetectorCombo, 0, 0, 1, 2);
    m_virtualBafflesCheck = new QCheckBox(QStringLiteral("显示虚拟挡板"), this);
    m_virtualBafflesCheck->setObjectName(QStringLiteral("nativeRobotRunVirtualBafflesVisible"));
    m_virtualBafflesCheck->setChecked(true);
    m_virtualBafflesCheck->setToolTip(QStringLiteral("仅控制挡板显示，隐藏后仍参与碰撞检测"));
    robot_qt_viewer::makeHorizontallyCompressible(m_virtualBafflesCheck);
    collisionControlLayout->addWidget(m_virtualBafflesCheck, 1, 0, 1, 2);
    connect(m_virtualBafflesCheck, &QCheckBox::toggled, this, &NativeRunWidget::virtualBafflesVisibilityChanged);

    m_collisionMonitoringButton = new QPushButton("Enable Runtime Detection", this);
    m_collisionMonitoringButton->setCheckable(true);
    m_collisionMonitoringButton->setObjectName(QStringLiteral("nativeRobotRunCollisionMonitoringButton"));
    m_collisionMonitoringButton->setMinimumHeight(32);
    m_collisionMonitoringButton->setToolTip("Enable collision detection for Robot Run.");
    robot_qt_viewer::configureActionButton(
        m_collisionMonitoringButton,
        robot_qt_viewer::UiActionRole::Accent);
    connect(m_collisionMonitoringButton, &QPushButton::toggled, this, [this](bool checked) {
        if(m_collisionMonitoringButton != nullptr) {
            m_collisionMonitoringButton->setText(
                checked ? "Disable Runtime Detection" : "Enable Runtime Detection");
            m_collisionMonitoringButton->setToolTip(checked
                ? "Disable collision queries for Robot Run."
                : "Enable collision queries for Robot Run.");
        }
        if(m_collisionGeometryButton != nullptr) {
            m_collisionGeometryButton->setEnabled(m_collisionMonitoringAvailable && checked);
            if(!checked && m_collisionGeometryButton->isChecked()) {
                m_collisionGeometryButton->setChecked(false);
            }
        }
        if(!m_updatingUi) {
            emit collisionMonitoringChanged(checked);
        }
    });
    collisionControlLayout->addWidget(m_collisionMonitoringButton, 2, 0, 1, 2);

    m_collisionGeometryButton = new QPushButton("Show Collision Model", this);
    m_collisionGeometryButton->setCheckable(true);
    m_collisionGeometryButton->setMinimumHeight(32);
    m_collisionGeometryButton->setToolTip("Show collision geometry for the active robot run detector.");
    robot_qt_viewer::configureActionButton(
        m_collisionGeometryButton,
        robot_qt_viewer::UiActionRole::Accent);
    connect(m_collisionGeometryButton, &QPushButton::toggled, this, [this](bool checked) {
        if(m_collisionGeometryButton != nullptr) {
            m_collisionGeometryButton->setText(checked ? "Hide Collision Model" : "Show Collision Model");
            m_collisionGeometryButton->setToolTip(checked
                ? "Hide collision geometry and keep detector results visible."
                : "Show collision geometry for the active robot run detector.");
        }
        if(!m_updatingUi) {
            emit collisionGeometryVisibilityChanged(checked);
        }
    });
    collisionControlLayout->addWidget(m_collisionGeometryButton, 3, 0, 1, 2);

    m_collisionDetailsButton = new QPushButton("Result Details", this);
    m_collisionDetailsButton->setObjectName(QStringLiteral("nativeRobotRunCollisionDetailsButton"));
    m_collisionDetailsButton->setIcon(style()->standardIcon(QStyle::SP_FileDialogDetailedView));
    m_collisionDetailsButton->setToolTip("Open contact, nearest-point, and timing results.");
    robot_qt_viewer::configureActionButton(
        m_collisionDetailsButton,
        robot_qt_viewer::UiActionRole::Standard);
    connect(m_collisionDetailsButton, &QPushButton::clicked,
        this, &NativeRunWidget::collisionDetailsRequested);
    collisionControlLayout->addWidget(m_collisionDetailsButton, 4, 0, 1, 2);
    robot_qt_viewer::configureInspectorGrid(collisionControlLayout);
    motionLayout->addLayout(collisionControlLayout);

    m_collisionRuntimeStatus = new QLabel("Runtime queries: Off", this);
    m_collisionRuntimeStatus->setObjectName(QStringLiteral("nativeRobotRunCollisionRuntimeStatus"));
    m_collisionRuntimeStatus->setWordWrap(true);
    robot_qt_viewer::makeHorizontallyCompressible(m_collisionRuntimeStatus);
    motionLayout->addWidget(m_collisionRuntimeStatus);

    m_collisionResultsWidget = new CollisionResultsWidget(this);
    m_collisionResultsWidget->setObjectName(QStringLiteral("nativeRobotRunCollisionResultSummary"));
    m_collisionResultsWidget->setDisplayMode(CollisionResultsWidget::DisplayMode::SummaryOnly);
    motionLayout->addWidget(m_collisionResultsWidget);

    setMotionActionsEnabled(false);
    setCollisionMonitoringAvailable(false);
}

void NativeRunWidget::setRobots(const QVector<RobotItem>& robots, const QString& preferredRobotId)
{
    if(m_robotCombo == nullptr) {
        return;
    }

    const QString previousId = currentRobotId();
    const QString targetId = !preferredRobotId.isEmpty() ? preferredRobotId : previousId;

    QSignalBlocker blocker(m_robotCombo);
    const bool wasUpdating = m_updatingUi;
    m_updatingUi = true;
    m_robotCombo->clear();

    int targetIndex = -1;
    for(const RobotItem& robot : robots) {
        const QString label = robot.label.isEmpty() ? robot.id : robot.label;
        m_robotCombo->addItem(label, robot.id);
        if(robot.id == targetId) {
            targetIndex = m_robotCombo->count() - 1;
        }
    }

    if(targetIndex < 0 && m_robotCombo->count() > 0) {
        targetIndex = 0;
    }
    if(targetIndex >= 0) {
        m_robotCombo->setCurrentIndex(targetIndex);
    }
    m_robotCombo->setEnabled(m_robotCombo->count() > 0);
    m_updatingUi = wasUpdating;
}

QString NativeRunWidget::currentRobotId() const
{
    return m_robotCombo != nullptr
        ? m_robotCombo->currentData().toString()
        : QString();
}

void NativeRunWidget::setRobotId(const QString& robotId)
{
    if(m_jointRobotLabel == nullptr) {
        return;
    }

    m_jointRobotLabel->setText(robotId.isEmpty()
        ? "No robot selected"
        : QString("Robot: %1").arg(robotId));
}

void NativeRunWidget::setJoints(const QStringList& jointNames, const QStringList& jointTypes)
{
    m_updatingUi = true;
    clearJointRows();
    for(int i = 0; i < jointNames.size(); ++i) {
        const QString jointType = i < jointTypes.size() ? jointTypes.at(i) : QString();
        addJointRow(jointNames.at(i), jointType);
    }
    m_updatingUi = false;
    setMotionActionsEnabled(!m_jointRows.empty());
}

void NativeRunWidget::setJointDisplayLimits(const QString& jointName, double minimum, double maximum)
{
    if(!std::isfinite(minimum) || !std::isfinite(maximum) || minimum > maximum) {
        return;
    }
    for(JointControlRow& row : m_jointRows) {
        if(row.jointName != jointName) {
            continue;
        }
        const QSignalBlocker sliderBlocker(row.slider);
        const QSignalBlocker spinBlocker(row.valueSpin);
        row.valueSpin->setRange(minimum, maximum);
        row.slider->setRange(static_cast<int>(std::ceil(minimum * row.sliderScale)),
                             static_cast<int>(std::floor(maximum * row.sliderScale)));
        row.rangeCalibrated = true;
        return;
    }
}

void NativeRunWidget::setJointDisplayValue(const QString& jointName, double displayValue, bool valueValid)
{
    for(JointControlRow& row : m_jointRows) {
        if(row.jointName != jointName) {
            continue;
        }

        QSignalBlocker sliderBlocker(row.slider);
        QSignalBlocker spinBlocker(row.valueSpin);
        if(valueValid && isParallelActuator(row.jointName)) {
            calibrateActuatorRange(
                row.slider,
                row.valueSpin,
                row.sliderScale,
                row.rangeCalibrated,
                displayValue);
        }
        // Preserve the actual winding angle instead of clipping it to the initial +/-180 degree range.
        if(valueValid && std::isfinite(displayValue) && isRevoluteJoint(row.jointType) &&
           row.slider != nullptr && row.valueSpin != nullptr &&
           (displayValue < row.valueSpin->minimum() || displayValue > row.valueSpin->maximum())) {
            const double minimum = std::min(row.valueSpin->minimum(), std::floor(displayValue));
            const double maximum = std::max(row.valueSpin->maximum(), std::ceil(displayValue));
            row.valueSpin->setRange(minimum, maximum);
            row.slider->setRange(static_cast<int>(minimum * row.sliderScale),
                                 static_cast<int>(maximum * row.sliderScale));
        }
        if(row.slider != nullptr) {
            row.slider->setEnabled(valueValid);
            row.slider->setValue(valueValid ? static_cast<int>(displayValue * row.sliderScale) : 0);
        }
        if(row.valueSpin != nullptr) {
            row.valueSpin->setEnabled(valueValid);
            row.valueSpin->setValue(valueValid ? displayValue : 0.0);
        }
        return;
    }
}

void NativeRunWidget::setMotionActionsEnabled(bool enabled)
{
    if(m_autoMotionCheck != nullptr) {
        m_autoMotionCheck->setEnabled(enabled);
    }
    if(m_autoAmplitudeSpin != nullptr) {
        m_autoAmplitudeSpin->setEnabled(enabled);
    }
    if(m_autoSpeedSpin != nullptr) {
        m_autoSpeedSpin->setEnabled(enabled);
    }
    if(m_applyInitialPoseButton != nullptr) {
        m_applyInitialPoseButton->setEnabled(enabled);
    }
}

void NativeRunWidget::setAutoMotionControls(bool checked, double amplitude, double speed)
{
    const bool wasUpdating = m_updatingUi;
    m_updatingUi = true;
    if(m_autoMotionCheck != nullptr) {
        QSignalBlocker blocker(m_autoMotionCheck);
        m_autoMotionCheck->setChecked(checked);
        m_autoMotionCheck->setText(checked?QStringLiteral("停止自动运动"):QStringLiteral("开始自动运动"));
    }
    if(m_autoAmplitudeSpin != nullptr) {
        QSignalBlocker blocker(m_autoAmplitudeSpin);
        m_autoAmplitudeSpin->setValue(amplitude);
    }
    if(m_autoSpeedSpin != nullptr) {
        QSignalBlocker blocker(m_autoSpeedSpin);
        m_autoSpeedSpin->setValue(speed);
    }
    m_updatingUi = wasUpdating;
}

void NativeRunWidget::setAutoMotionChecked(bool checked)
{
    if(m_autoMotionCheck == nullptr) {
        return;
    }

    QSignalBlocker blocker(m_autoMotionCheck);
    m_autoMotionCheck->setChecked(checked);
    m_autoMotionCheck->setText(checked?QStringLiteral("停止自动运动"):QStringLiteral("开始自动运动"));
}

bool NativeRunWidget::autoMotionChecked() const
{
    return m_autoMotionCheck != nullptr && m_autoMotionCheck->isChecked();
}

double NativeRunWidget::autoAmplitude() const
{
    return m_autoAmplitudeSpin != nullptr ? m_autoAmplitudeSpin->value() : 30.0;
}

double NativeRunWidget::autoSpeed() const
{
    return m_autoSpeedSpin != nullptr ? m_autoSpeedSpin->value() : 1.0;
}

bool NativeRunWidget::hasRevoluteJoint() const
{
    for(const JointControlRow& row : m_jointRows) {
        if(isRevoluteJoint(row.jointType)) {
            return true;
        }
    }
    return false;
}

int NativeRunWidget::autoMotionMode() const { return m_autoMotionMode->currentIndex(); }
int NativeRunWidget::ikSolverMode() const { return m_ikSolverMode->currentIndex(); }
rws_native_program::CylinderRasterSettings NativeRunWidget::cylinderRasterSettings() const
{
    return {};
}

void NativeRunWidget::setTrajectories(const QVector<TrajectoryItem>& trajectories)
{
    const QString previousId = currentTrajectoryId();
    QSignalBlocker blocker(m_trajectoryCombo);
    m_trajectoryCombo->clear();
    int selectedIndex = -1;
    for(const TrajectoryItem& trajectory : trajectories) {
        m_trajectoryCombo->addItem(trajectory.label, trajectory.id);
        m_trajectoryCombo->setItemData(m_trajectoryCombo->count() - 1, trajectory.middleCnt, Qt::UserRole + 1);
        m_trajectoryCombo->setItemData(m_trajectoryCombo->count() - 1, trajectory.transitionCnt, Qt::UserRole + 2);
        if(trajectory.id == previousId) {
            selectedIndex = m_trajectoryCombo->count() - 1;
        }
    }
    if(selectedIndex >= 0) {
        m_trajectoryCombo->setCurrentIndex(selectedIndex);
    }
    const bool available = m_trajectoryCombo->count() > 0;
    m_trajectoryCombo->setEnabled(available);
    m_trajectoryLoadButton->setEnabled(available);
    setTrajectoryPlaybackState(false, false, false, false);
    if(currentTrajectoryId() != previousId) {
        const auto middle = m_trajectoryCombo->currentData(Qt::UserRole + 1);
        const auto transition = m_trajectoryCombo->currentData(Qt::UserRole + 2);
        if(middle.isValid() && middle.toInt() >= 0) m_trajectoryMiddleCnt->setValue(middle.toInt());
        if(transition.isValid() && transition.toInt() >= 0) m_trajectoryTransitionCnt->setValue(transition.toInt());
    }
}

QString NativeRunWidget::currentTrajectoryId() const
{
    return m_trajectoryCombo != nullptr
        ? m_trajectoryCombo->currentData().toString()
        : QString();
}

void NativeRunWidget::setTrajectoryStatus(const QString& status)
{
    if(m_trajectoryStatus != nullptr) {
        m_trajectoryStatus->setText(status);
    }
}

void NativeRunWidget::setCollisionDetectors(
    const QVector<CollisionDetectorItem>& detectors,
    const QString& preferredDetectorId)
{
    if(m_collisionDetectorCombo == nullptr || m_collisionMonitoringButton == nullptr) {
        return;
    }

    const QString previousId = currentCollisionDetectorId();
    QString targetId = !preferredDetectorId.isEmpty() ? preferredDetectorId : previousId;

    QSignalBlocker comboBlocker(m_collisionDetectorCombo);
    QSignalBlocker buttonBlocker(m_collisionMonitoringButton);
    m_collisionDetectorCombo->clear();

    int targetIndex = -1;
    int activeIndex = -1;
    for(const CollisionDetectorItem& detector : detectors) {
        const QString label = detector.label.isEmpty() ? detector.id : detector.label;
        m_collisionDetectorCombo->addItem(label, detector.id);
        const int index = m_collisionDetectorCombo->count() - 1;
        if(detector.id == targetId) {
            targetIndex = index;
        }
        if(detector.active) {
            activeIndex = index;
        }
    }

    if(targetIndex < 0) {
        targetIndex = activeIndex >= 0 ? activeIndex : (m_collisionDetectorCombo->count() > 0 ? 0 : -1);
    }
    if(targetIndex >= 0) {
        m_collisionDetectorCombo->setCurrentIndex(targetIndex);
        const QString targetDetectorId = m_collisionDetectorCombo->itemData(targetIndex).toString();
        for(const CollisionDetectorItem& detector : detectors) {
            if(detector.id == targetDetectorId) {
                setCollisionMonitoringChecked(detector.enabled);
                break;
            }
        }
    } else {
        setCollisionMonitoringChecked(false);
    }

    setCollisionMonitoringAvailable(m_collisionDetectorCombo->count() > 0);
}

QString NativeRunWidget::currentCollisionDetectorId() const
{
    return m_collisionDetectorCombo != nullptr
        ? m_collisionDetectorCombo->currentData().toString()
        : QString();
}

void NativeRunWidget::setCollisionMonitoringChecked(bool checked)
{
    if(m_collisionMonitoringButton == nullptr) {
        return;
    }

    QSignalBlocker blocker(m_collisionMonitoringButton);
    m_collisionMonitoringButton->setChecked(checked);
    m_collisionMonitoringButton->setText(
        checked ? "Disable Runtime Detection" : "Enable Runtime Detection");
    m_collisionMonitoringButton->setToolTip(checked
        ? "Disable collision detection and show motion only."
        : "Enable collision detection for Robot Run.");
    if(m_collisionGeometryButton != nullptr) {
        m_collisionGeometryButton->setEnabled(m_collisionMonitoringAvailable && checked);
        if(!checked) {
            QSignalBlocker geometryBlocker(m_collisionGeometryButton);
            m_collisionGeometryButton->setChecked(false);
            m_collisionGeometryButton->setText("Show Collision Model");
            m_collisionGeometryButton->setToolTip("Show collision geometry for the active robot run detector.");
        }
    }
    if(m_collisionRuntimeStatus != nullptr) {
        m_collisionRuntimeStatus->setText(
            checked ? "Runtime queries: On" : "Runtime queries: Off");
    }
}

bool NativeRunWidget::collisionMonitoringChecked() const
{
    return m_collisionMonitoringButton != nullptr && m_collisionMonitoringButton->isChecked();
}

void NativeRunWidget::setCollisionMonitoringAvailable(bool available)
{
    m_collisionMonitoringAvailable = available;
    if(m_collisionDetectorCombo != nullptr) {
        m_collisionDetectorCombo->setEnabled(available);
    }
    if(m_collisionMonitoringButton != nullptr) {
        m_collisionMonitoringButton->setEnabled(available);
    }
    if(m_collisionGeometryButton != nullptr) {
        m_collisionGeometryButton->setEnabled(available && collisionMonitoringChecked());
        if(!available) {
            QSignalBlocker blocker(m_collisionGeometryButton);
            m_collisionGeometryButton->setChecked(false);
            m_collisionGeometryButton->setText("Show Collision Model");
        }
    }
    if(m_collisionDetailsButton != nullptr) {
        m_collisionDetailsButton->setEnabled(available);
    }
    if(m_collisionRuntimeStatus != nullptr && !available) {
        m_collisionRuntimeStatus->setText("Runtime queries: No detector");
    }
    if(m_collisionResultsWidget != nullptr) {
        m_collisionResultsWidget->setEnabled(available);
    }
}

void NativeRunWidget::setCollisionGeometryChecked(bool checked)
{
    if(m_collisionGeometryButton == nullptr) {
        return;
    }

    QSignalBlocker blocker(m_collisionGeometryButton);
    m_collisionGeometryButton->setChecked(checked);
    m_collisionGeometryButton->setText(checked ? "Hide Collision Model" : "Show Collision Model");
    m_collisionGeometryButton->setToolTip(checked
        ? "Hide collision geometry and keep detector results visible."
        : "Show collision geometry for the active robot run detector.");
}

CollisionResultsWidget* NativeRunWidget::collisionResultsWidget() const
{
    return m_collisionResultsWidget;
}

void NativeRunWidget::clearJointRows()
{
    for(const JointControlRow& row : m_jointRows) {
        if(row.rowWidget != nullptr) {
            if(m_jointRowsLayout != nullptr) {
                m_jointRowsLayout->removeWidget(row.rowWidget);
            }
            delete row.rowWidget;
        }
    }
    m_jointRows.clear();
}

void NativeRunWidget::addJointRow(const QString& jointName, const QString& jointType)
{
    if(m_jointRowsLayout == nullptr || m_jointRowsWidget == nullptr) {
        return;
    }

    const bool revolute = isRevoluteJoint(jointType);
    const JointDisplayRange range = jointDisplayRangeFor(jointName, revolute);
    const int rowIndex = m_jointRows.size();

    auto* rowWidget = new QFrame(m_jointRowsWidget);
    rowWidget->setProperty("jointRow", true);
    robot_qt_viewer::makeHorizontallyCompressible(rowWidget);
    auto* rowLayout = new QGridLayout(rowWidget);
    rowLayout->setContentsMargins(6, 4, 6, 4);
    rowLayout->setHorizontalSpacing(6);
    rowLayout->setVerticalSpacing(4);
    rowLayout->setSizeConstraint(QLayout::SetNoConstraint);

    auto* nameLabel = new QLabel(jointName, rowWidget);
    nameLabel->setProperty("jointName", true);
    nameLabel->setWordWrap(true);
    nameLabel->setToolTip(jointName);
    robot_qt_viewer::makeHorizontallyCompressible(nameLabel);
    rowLayout->addWidget(nameLabel, 0, 0);

    auto* spin = new QDoubleSpinBox(rowWidget);
    spin->setObjectName(QStringLiteral("nativeRobotRunJointValue_") + jointName);
    spin->setDecimals(range.decimals);
    spin->setRange(range.minimum, range.maximum);
    spin->setSingleStep(range.singleStep);
    spin->setSuffix(range.suffix);
    robot_qt_viewer::makeHorizontallyCompressible(spin);
    rowLayout->addWidget(spin, 0, 1);

    auto* slider = new QSlider(Qt::Horizontal, rowWidget);
    slider->setObjectName(QStringLiteral("nativeRobotRunJointSlider_") + jointName);
    slider->setRange(
        static_cast<int>(range.minimum * range.sliderScale),
        static_cast<int>(range.maximum * range.sliderScale));
    robot_qt_viewer::makeHorizontallyCompressible(slider);
    rowLayout->addWidget(slider, 1, 0, 1, 2);
    rowLayout->setColumnMinimumWidth(0, 0);
    rowLayout->setColumnMinimumWidth(1, 0);
    rowLayout->setColumnStretch(0, 1);
    rowLayout->setColumnStretch(1, 1);

    if(m_jointRowsLayout->count() > 0) {
        m_jointRowsLayout->insertWidget(m_jointRowsLayout->count() - 1, rowWidget);
    } else {
        m_jointRowsLayout->addWidget(rowWidget);
    }

    connect(slider, &QSlider::valueChanged, this, [this, rowIndex, sliderScale = range.sliderScale](int value) {
        applyRowDisplayValue(rowIndex, static_cast<double>(value) / sliderScale);
    });
    connect(spin, static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged), this, [this, rowIndex](double value) {
        applyRowDisplayValue(rowIndex, value);
    });

    JointControlRow row;
    row.jointName = jointName;
    row.jointType = jointType;
    row.rowWidget = rowWidget;
    row.slider = slider;
    row.valueSpin = spin;
    row.sliderScale = range.sliderScale;
    m_jointRows.push_back(row);
}

void NativeRunWidget::applyRowDisplayValue(int rowIndex, double displayValue)
{
    if(m_updatingUi || rowIndex < 0 || rowIndex >= m_jointRows.size()) {
        return;
    }

    JointControlRow& row = m_jointRows[rowIndex];
    m_updatingUi = true;
    if(row.slider != nullptr) {
        row.slider->setValue(static_cast<int>(displayValue * row.sliderScale));
    }
    if(row.valueSpin != nullptr) {
        row.valueSpin->setValue(displayValue);
    }
    m_updatingUi = false;

    emit jointDisplayValueChanged(row.jointName, row.jointType, displayValue);
}

bool NativeRunWidget::isRevoluteJoint(const QString& jointType) const
{
    return jointType.compare("revolute", Qt::CaseInsensitive) == 0 ||
        jointType.compare("continuous", Qt::CaseInsensitive) == 0;
}

int NativeRunWidget::trajectoryFrameRate() const { return m_trajectoryFps->currentData().toInt(); }
bool NativeRunWidget::tcpSpeedVisible() const
{
    return m_tcpSpeedCheck->isChecked();
}
bool NativeRunWidget::tcpAccelerationVisible() const
{
    return m_tcpAccelerationCheck->isChecked();
}
QString NativeRunWidget::trajectoryInterpolation() const { return m_trajectoryInterpolation->currentData().toString(); }
double NativeRunWidget::trajectoryPlaybackRate() const { return m_trajectoryPlaybackRate->value(); }
int NativeRunWidget::trajectoryExportMiddleCnt() const { return m_trajectoryMiddleCnt->value(); }
int NativeRunWidget::trajectoryExportTransitionCnt() const { return m_trajectoryTransitionCnt->value(); }
void NativeRunWidget::setTcpTraceChecked(bool checked) {
    const QSignalBlocker blocker(m_tcpTraceCheck);
    m_tcpTraceCheck->setChecked(checked);
}
void NativeRunWidget::setVirtualBafflesChecked(bool checked) {
    const QSignalBlocker blocker(m_virtualBafflesCheck);
    m_virtualBafflesCheck->setChecked(checked);
}
void NativeRunWidget::selectTrajectory(const QString& id) {
    const int index = m_trajectoryCombo->findData(id);
    if(index >= 0) m_trajectoryCombo->setCurrentIndex(index);
}
void NativeRunWidget::setTrajectoryPlaybackState(bool preparing, bool running, bool paused, bool ready) {
    const bool busy = preparing || running || paused;
    if(m_trajectoryInterpolation->isEnabled()==busy)
        m_trajectoryInterpolation->setProperty("interpolationRevision",m_trajectoryInterpolation->property("interpolationRevision").toDouble()+1);
    m_trajectoryInterpolation->setEnabled(!busy);
    m_trajectoryCombo->setEnabled(!busy && m_trajectoryCombo->count() > 0);
    m_trajectoryFileButton->setEnabled(!busy);
    m_trajectoryLoadButton->setEnabled(!busy && m_trajectoryCombo->count() > 0);
    m_placementSearchButton->setEnabled(!busy && m_trajectoryCombo->count() > 0 && !currentRobotId().isEmpty());
    m_trajectoryOptimizationButton->setEnabled(!busy && m_trajectoryCombo->count()>0 && !currentRobotId().isEmpty());
    m_collisionOptimizationButton->setEnabled(!busy && m_trajectoryCombo->count()>0 && !currentRobotId().isEmpty());
    m_trajectoryExportButton->setEnabled(!busy && !currentTrajectoryId().isEmpty());
    m_trajectoryStartButton->setEnabled(!busy && ready && m_trajectoryCombo->count() > 0);
    m_trajectoryPauseButton->setEnabled(running || paused);
    m_trajectoryPauseButton->setText(paused ? QStringLiteral("继续") : QStringLiteral("暂停"));
    m_trajectoryStopButton->setEnabled(busy || ready);
    m_trajectoryFps->setEnabled(!preparing);
}
