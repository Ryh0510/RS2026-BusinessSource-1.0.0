#include "CollisionOptimizationPanel.h"
#include "RobotQtWidgetUtils.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <algorithm>

namespace robot_qt_viewer {
namespace {
QDoubleSpinBox* millimetres(QWidget* owner, double minimum = 0., double maximum = 10000.)
{
    auto* input = new QDoubleSpinBox(owner);
    input->setRange(minimum, maximum);
    input->setDecimals(3);
    input->setSuffix(QStringLiteral(" mm"));
    makeHorizontallyCompressible(input);
    return input;
}

QDoubleSpinBox* degrees(QWidget* owner, double minimum, double maximum)
{
    auto* input = new QDoubleSpinBox(owner);
    input->setRange(minimum, maximum);
    input->setDecimals(2);
    input->setSuffix(QStringLiteral(" °"));
    makeHorizontallyCompressible(input);
    return input;
}
} // namespace

CollisionOptimizationPanel::CollisionOptimizationPanel(QWidget* parent)
    : QWidget(parent)
{
    setObjectName(QStringLiteral("collisionOptimizationPanel"));
    makeHorizontallyCompressible(this);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(6);
    layout->setSizeConstraint(QLayout::SetNoConstraint);

    auto* scroll = new QScrollArea(this);
    makeHorizontallyCompressible(scroll);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    layout->addWidget(scroll, 1);

    auto* body = new QWidget(scroll);
    makeHorizontallyCompressible(body);
    scroll->setWidget(body);
    auto* content = new QVBoxLayout(body);
    content->setContentsMargins(0, 0, 2, 0);
    content->setSpacing(6);
    content->setSizeConstraint(QLayout::SetNoConstraint);

    m_parameters = new QWidget(body);
    m_parameters->setObjectName(QStringLiteral("collisionOptimizationParameters"));
    makeHorizontallyCompressible(m_parameters);
    auto* paramLayout = new QVBoxLayout(m_parameters);
    paramLayout->setContentsMargins(0, 0, 0, 0);
    paramLayout->setSpacing(6);
    paramLayout->setSizeConstraint(QLayout::SetNoConstraint);

    auto* togglesGrid = new QGridLayout;
    togglesGrid->setContentsMargins(0, 0, 0, 0);
    togglesGrid->setSpacing(6);
    m_virtualBaffles = new QCheckBox(tr("显示虚拟挡板"), m_parameters);
    m_virtualBaffles->setObjectName(QStringLiteral("collisionOptimizationVirtualBaffles"));
    m_virtualBaffles->setChecked(true);
    makeHorizontallyCompressible(m_virtualBaffles);
    m_livePreview = new QCheckBox(tr("实时预览姿态"), m_parameters);
    m_livePreview->setObjectName(QStringLiteral("collisionOptimizationLivePreview"));
    m_livePreview->setChecked(true);
    makeHorizontallyCompressible(m_livePreview);
    togglesGrid->addWidget(m_virtualBaffles, 0, 0);
    togglesGrid->addWidget(m_livePreview, 0, 1);
    configureInspectorGrid(togglesGrid);
    paramLayout->addLayout(togglesGrid);

    m_lockableParameters = new QWidget(m_parameters);
    m_lockableParameters->setObjectName(QStringLiteral("collisionOptimizationLockableParameters"));
    makeHorizontallyCompressible(m_lockableParameters);
    auto* form = new QFormLayout(m_lockableParameters);
    configureInspectorForm(form);
    form->setRowWrapPolicy(QFormLayout::WrapAllRows);
    form->setContentsMargins(0, 0, 0, 0);
    form->setVerticalSpacing(6);

    m_trajectory = new QComboBox(m_lockableParameters);
    m_trajectory->setObjectName(QStringLiteral("collisionOptimizationTrajectory"));
    configureInspectorEntityCombo(m_trajectory, 4);
    m_import = new QPushButton(tr("加载轨迹…"), m_lockableParameters);
    m_import->setObjectName(QStringLiteral("collisionOptimizationImport"));
    configureActionButton(m_import, UiActionRole::Standard);
    m_pairs = new QPushButton(m_lockableParameters);
    m_pairs->setObjectName(QStringLiteral("collisionOptimizationPairs"));
    configureActionButton(m_pairs, UiActionRole::Standard);

    m_clearanceEnabled = new QCheckBox(tr("启用最小碰撞距离"), m_lockableParameters);
    m_clearanceEnabled->setObjectName(QStringLiteral("collisionOptimizationClearanceEnabled"));
    m_clearanceEnabled->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    m_clearance = millimetres(m_lockableParameters);
    m_clearance->setObjectName(QStringLiteral("collisionOptimizationClearance"));
    m_clearance->setToolTip(tr("启用后实测净距必须严格大于设定值。"));

    m_scoring = new QComboBox(m_lockableParameters);
    m_scoring->addItem(tr("生产综合法"), QStringLiteral("production"));
    m_scoring->addItem(tr("直接加权法"), QStringLiteral("direct"));

    m_sprayMode = new QComboBox(m_lockableParameters);
    m_sprayMode->addItems({tr("跟随逐点喷距"), tr("统一喷距")});
    m_spray = millimetres(m_lockableParameters, -10000.);

    m_sprayAxis = new QComboBox(m_lockableParameters);
    m_sprayAxis->addItem(QStringLiteral("+Z"), 1);
    m_sprayAxis->addItem(QStringLiteral("−Z"), -1);

    m_adjustment = millimetres(m_lockableParameters);
    m_adjustment->setPrefix(QStringLiteral("±"));

    m_forwardAxis = new QComboBox(m_lockableParameters);
    m_forwardAxis->addItems({QStringLiteral("+X"), QStringLiteral("-X"), QStringLiteral("+Y"),
        QStringLiteral("-Y"), QStringLiteral("+Z"), QStringLiteral("-Z")});

    auto* trajectoryGrid = new QGridLayout;
    trajectoryGrid->setContentsMargins(0, 0, 0, 0);
    trajectoryGrid->setSpacing(6);
    trajectoryGrid->addWidget(m_trajectory, 0, 0);
    trajectoryGrid->addWidget(m_import, 0, 1);
    configureInspectorGrid(trajectoryGrid);
    trajectoryGrid->setColumnStretch(0, 2);
    trajectoryGrid->setColumnStretch(1, 1);
    form->addRow(tr("轨迹"), trajectoryGrid);
    form->addRow(tr("碰撞对"), m_pairs);
    form->addRow(m_clearanceEnabled);
    form->addRow(m_clearance);
    form->addRow(tr("碰撞评分方法"), m_scoring);

    auto* cntGrid = new QGridLayout;
    cntGrid->setContentsMargins(0, 0, 0, 0);
    cntGrid->setHorizontalSpacing(6);
    cntGrid->setVerticalSpacing(2);
    m_middleCnt = new QSpinBox(m_lockableParameters);
    m_middleCnt->setObjectName(QStringLiteral("collisionOptimizationMiddleCnt"));
    m_transitionCnt = new QSpinBox(m_lockableParameters);
    m_transitionCnt->setObjectName(QStringLiteral("collisionOptimizationTransitionCnt"));
    const auto addCnt = [&](int col, const QString& label, QSpinBox* cnt) {
        auto* title = new QLabel(label, m_lockableParameters);
        title->setWordWrap(true);
        makeHorizontallyCompressible(title);
        cnt->setRange(0, 100);
        makeHorizontallyCompressible(cnt);
        cntGrid->addWidget(title, 0, col);
        cntGrid->addWidget(cnt, 1, col);
    };
    addCnt(0, tr("中间点 CNT"), m_middleCnt);
    addCnt(1, tr("过渡点 CNT"), m_transitionCnt);
    configureInspectorGrid(cntGrid);
    form->addRow(cntGrid);

    m_inputKind = new QComboBox(m_lockableParameters);
    m_inputKind->addItem(tr("沿用轨迹设置"), QStringLiteral("preserve"));
    m_inputKind->addItem(tr("偏移前 · 表面点"), QStringLiteral("surface"));
    m_inputKind->addItem(tr("偏移后 · 喷枪 TCP"), QStringLiteral("tcp"));
    m_inputKind->setToolTip(tr("「沿用轨迹设置」优先使用轨迹保存的喷涂点，否则使用输入点。\n"
                               "「偏移前 · 表面点」始终将输入点作为喷涂点。\n"
                               "喷距和喷距调整范围均为 0 mm 时，以绿色喷涂点为中心调整姿态，位置固定。"));
    form->addRow(tr("输入轨迹含义"), m_inputKind);
    auto* previewGrid = new QGridLayout;
    const auto addLayer = [&](int row, int column, const QString& label, const QString& name) {
        auto* box = new QCheckBox(label, m_lockableParameters);
        box->setObjectName(name);
        previewGrid->addWidget(box, row, column);
        connect(box, &QCheckBox::toggled, this, &CollisionOptimizationPanel::previewGeometryChanged);
        return box;
    };
    m_surfacePoints = addLayer(0, 0, tr("喷涂点（绿）"), QStringLiteral("collisionOptimizationSurfacePoints"));
    m_surfaceLine = addLayer(0, 1, tr("喷涂轨迹（黄）"), QStringLiteral("collisionOptimizationSurfaceLine"));
    m_tcpPoints = addLayer(1, 0, tr("TCP 点（红）"), QStringLiteral("collisionOptimizationTcpPoints"));
    m_tcpLine = addLayer(1, 1, tr("TCP 轨迹（蓝）"), QStringLiteral("collisionOptimizationTcpLine"));
    configureInspectorGrid(previewGrid);
    form->addRow(previewGrid);
    resetPreviewLayers();
    form->addRow(tr("喷涂距离"), m_sprayMode);
    form->addRow(tr("统一喷距"), m_spray);
    form->addRow(tr("TCP 局部喷射方向"), m_sprayAxis);

    const auto addBoundary = [&](const QString& label, QDoubleSpinBox*& distance, QCheckBox*& follow) {
        auto* row = new QGridLayout;
        row->setContentsMargins(0, 0, 0, 0);
        row->setSpacing(6);
        distance = millimetres(m_lockableParameters, -10000.);
        follow = new QCheckBox(tr("跟随全局"), m_lockableParameters);
        follow->setSizePolicy(QSizePolicy::Maximum, QSizePolicy::Preferred);
        row->addWidget(distance, 0, 0);
        row->addWidget(follow, 0, 1);
        row->setColumnMinimumWidth(0, 0);
        row->setColumnStretch(0, 1);
        row->setColumnStretch(1, 0);
        form->addRow(label, row);
        connect(follow, &QCheckBox::toggled, distance, &QWidget::setDisabled);
        follow->setChecked(true);
    };
    addBoundary(tr("下边界喷涂距离"), m_lower, m_lowerGlobal);
    addBoundary(tr("上边界喷涂距离"), m_upper, m_upperGlobal);
    form->addRow(tr("喷距调整范围"), m_adjustment);
    form->addRow(tr("TCP 局部轴预览"), m_forwardAxis);

    auto* searchGrid = new QGridLayout;
    searchGrid->setContentsMargins(0, 0, 0, 0);
    searchGrid->setHorizontalSpacing(6);
    searchGrid->setVerticalSpacing(4);
    m_pointRounds = new QSpinBox(m_lockableParameters);
    m_pointRounds->setRange(1, 1000);
    m_pointRounds->setValue(16);
    makeHorizontallyCompressible(m_pointRounds);
    m_stepAngle = degrees(m_lockableParameters, 0.1, 30.0);
    m_stepAngle->setValue(3.0);
    m_stepDistance = millimetres(m_lockableParameters, 0.1, 1000.0);
    m_stepDistance->setValue(3.0);
    m_rollStep = degrees(m_lockableParameters, 0.0, 180.0);
    m_rollStep->setValue(3.0);

    const auto addSearchCell = [&](int r, int c, const QString& label, QWidget* field) {
        auto* cell = new QVBoxLayout;
        cell->setContentsMargins(0, 0, 0, 0);
        cell->setSpacing(2);
        auto* title = new QLabel(label, m_lockableParameters);
        title->setWordWrap(true);
        makeHorizontallyCompressible(title);
        cell->addWidget(title);
        cell->addWidget(field);
        searchGrid->addLayout(cell, r, c);
    };
    addSearchCell(0, 0, tr("单点最大轮数"), m_pointRounds);
    addSearchCell(0, 1, tr("方向步距"), m_stepAngle);
    addSearchCell(1, 0, tr("喷距步距"), m_stepDistance);
    addSearchCell(1, 1, tr("滚转步距"), m_rollStep);
    configureInspectorGrid(searchGrid);
    form->addRow(searchGrid);

    for(auto* combo : {m_scoring, m_inputKind, m_sprayMode, m_sprayAxis, m_forwardAxis}) {
        configureInspectorCombo(combo, 4);
    }

    paramLayout->addWidget(m_lockableParameters);
    auto* applyGrid = new QGridLayout;
    m_apply = new QPushButton(tr("确定应用"), m_parameters);
    m_apply->setObjectName(QStringLiteral("collisionOptimizationApply"));
    configureActionButton(m_apply, UiActionRole::Primary);
    m_cancelApply = new QPushButton(tr("取消应用"), m_parameters);
    m_cancelApply->setObjectName(QStringLiteral("collisionOptimizationCancelApply"));
    configureActionButton(m_cancelApply, UiActionRole::Standard);
    applyGrid->addWidget(m_apply, 0, 0);
    applyGrid->addWidget(m_cancelApply, 0, 1);
    configureInspectorGrid(applyGrid);
    paramLayout->addLayout(applyGrid);
    content->addWidget(m_parameters);
    content->addStretch();

    m_status = new QLabel(this);
    m_status->setObjectName(QStringLiteral("collisionOptimizationStatus"));
    m_status->setWordWrap(true);
    m_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    makeHorizontallyCompressible(m_status);
    layout->addWidget(m_status);

    m_precisionSearchEnabled = new QCheckBox(tr("开启精密搜索"), this);
    m_precisionSearchEnabled->setObjectName(QStringLiteral("collisionOptimizationPrecisionSearchEnabled"));
    m_precisionSearchEnabled->setToolTip(tr("默认搜索后，对仍未通过的控制点和碰撞区间追加精密搜索。也可勾选后点击“继续优化”从断点追加搜索。"));
    layout->addWidget(m_precisionSearchEnabled);

    m_primaryStack = new QStackedWidget(this);
    m_primaryStack->setObjectName(QStringLiteral("collisionOptimizationPrimaryStack"));
    makeHorizontallyCompressible(m_primaryStack);
    m_start = new QPushButton(tr("开始优化"), m_primaryStack);
    m_start->setObjectName(QStringLiteral("collisionOptimizationStart"));
    configureActionButton(m_start, UiActionRole::Primary);
    m_progress = new QProgressBar(m_primaryStack);
    m_progress->setObjectName(QStringLiteral("collisionOptimizationProgress"));
    m_progress->setRange(0, 100);
    m_progress->setFormat(QStringLiteral("%p%"));
    m_progress->setTextVisible(true);
    makeHorizontallyCompressible(m_progress);
    m_primaryStack->addWidget(m_start);
    m_primaryStack->addWidget(m_progress);
    const int primaryHeight = std::max(30, std::max(m_start->sizeHint().height(), m_progress->sizeHint().height()));
    m_primaryStack->setFixedHeight(primaryHeight);
    m_primaryStack->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    layout->addWidget(m_primaryStack);

    auto* actionGridWidget = new QWidget(this);
    actionGridWidget->setObjectName(QStringLiteral("collisionOptimizationActionGrid"));
    makeHorizontallyCompressible(actionGridWidget);
    auto* actionGrid = new QGridLayout(actionGridWidget);
    actionGrid->setContentsMargins(0, 0, 0, 0);
    actionGrid->setHorizontalSpacing(6);
    actionGrid->setVerticalSpacing(6);
    m_stop = new QPushButton(tr("停止优化"), actionGridWidget);
    m_stop->setObjectName(QStringLiteral("collisionOptimizationStop"));
    configureActionButton(m_stop, UiActionRole::Destructive);
    m_pause = new QPushButton(tr("暂停优化"), actionGridWidget);
    m_pause->setObjectName(QStringLiteral("collisionOptimizationPause"));
    configureActionButton(m_pause, UiActionRole::Accent);
    m_resume = new QPushButton(tr("继续优化"), actionGridWidget);
    m_resume->setObjectName(QStringLiteral("collisionOptimizationResume"));
    configureActionButton(m_resume, UiActionRole::Primary);
    m_export = new QPushButton(tr("导出轨迹…"), actionGridWidget);
    m_export->setObjectName(QStringLiteral("collisionOptimizationExport"));
    configureActionButton(m_export, UiActionRole::Standard);
    actionGrid->addWidget(m_stop, 0, 0);
    actionGrid->addWidget(m_pause, 0, 1);
    actionGrid->addWidget(m_resume, 1, 0);
    actionGrid->addWidget(m_export, 1, 1);
    configureInspectorGrid(actionGrid);
    layout->addWidget(actionGridWidget);

    connect(m_start, &QPushButton::clicked, this, &CollisionOptimizationPanel::startRequested);
    connect(m_stop, &QPushButton::clicked, this, &CollisionOptimizationPanel::stopRequested);
    connect(m_pause, &QPushButton::clicked, this, &CollisionOptimizationPanel::pauseRequested);
    connect(m_resume, &QPushButton::clicked, this, &CollisionOptimizationPanel::resumeRequested);
    connect(m_export, &QPushButton::clicked, this, &CollisionOptimizationPanel::exportRequested);

    connect(m_clearanceEnabled, &QCheckBox::toggled, m_clearance, &QWidget::setEnabled);
    connect(m_apply, &QPushButton::clicked, this, &CollisionOptimizationPanel::applyRequested);
    connect(m_cancelApply, &QPushButton::clicked, this, &CollisionOptimizationPanel::cancelApplicationRequested);
    const auto edited = [this] {
        if(!m_updatingDefaults) emit parametersEdited();
    };
    const auto geometryEdited = [this, edited] {
        if(m_updatingDefaults) return;
        edited();
        emit previewGeometryChanged();
    };
    for(auto* box : {m_clearanceEnabled, m_virtualBaffles}) {
        connect(box, &QCheckBox::toggled, this, edited);
    }
    for(auto* box : {m_lowerGlobal, m_upperGlobal}) {
        connect(box, &QCheckBox::toggled, this, geometryEdited);
    }
    for(auto* field : {m_spray, m_lower, m_upper}) {
        connect(field, qOverload<double>(&QDoubleSpinBox::valueChanged), this, geometryEdited);
    }
    for(auto* field : {m_clearance, m_adjustment, m_stepAngle, m_stepDistance, m_rollStep}) {
        connect(field, qOverload<double>(&QDoubleSpinBox::valueChanged), this, edited);
    }
    for(auto* field : {m_middleCnt, m_transitionCnt, m_pointRounds}) {
        connect(field, qOverload<int>(&QSpinBox::valueChanged), this, edited);
    }
    for(auto* combo : {m_sprayMode, m_sprayAxis}) {
        connect(combo, qOverload<int>(&QComboBox::currentIndexChanged), this, geometryEdited);
    }
    connect(m_scoring, qOverload<int>(&QComboBox::currentIndexChanged), this, edited);
    connect(m_inputKind, qOverload<int>(&QComboBox::currentIndexChanged), this, [this, geometryEdited] {
        if(!m_updatingDefaults) resetPreviewLayers();
        geometryEdited();
    });
    connect(m_sprayMode, qOverload<int>(&QComboBox::currentIndexChanged), this,
        [this](int index) { m_spray->setEnabled(index == 1); });
    connect(m_trajectory, qOverload<int>(&QComboBox::currentIndexChanged), this,
        [this] { emit trajectoryChanged(m_trajectory->currentData().toString()); });
    connect(m_sprayAxis, qOverload<int>(&QComboBox::activated), this, [this] {
        emit tcpAxisSelected(m_sprayAxis->currentData().toInt() < 0 ? QStringLiteral("-Z") : QStringLiteral("+Z"));
    });
    connect(m_forwardAxis, qOverload<int>(&QComboBox::activated), this, [this] {
        emit tcpAxisSelected(m_forwardAxis->currentText());
    });
    connect(m_pairs, &QPushButton::clicked, this, &CollisionOptimizationPanel::chooseEndpoints);
    connect(m_import, &QPushButton::clicked, this, &CollisionOptimizationPanel::importRequested);

    applyDefaults(CollisionOptimizationOptions{});
    setRunning(false);
}

void CollisionOptimizationPanel::setChoices(const QVector<CollisionOptimizationChoice>& choices,
    const QString& selected)
{
    const QSignalBlocker blocker(m_trajectory);
    const QString preferred = selected.isEmpty() ? m_trajectory->currentData().toString() : selected;
    m_trajectory->clear();
    for(const auto& choice : choices) m_trajectory->addItem(choice.label, choice.id);
    const int index = m_trajectory->findData(preferred);
    m_trajectory->setCurrentIndex(index < 0 && m_trajectory->count() ? 0 : index);
    updateActionStates();
}

void CollisionOptimizationPanel::setEndpoints(const QVector<CollisionOptimizationEndpoint>& endpoints, bool preserve)
{
    auto current = endpoints;
    if(preserve) {
        for(auto& endpoint : current) {
            const auto previous = std::find_if(m_endpoints.cbegin(), m_endpoints.cend(), [&](const auto& item) {
                return item.kind == endpoint.kind && item.id == endpoint.id;
            });
            if(previous != m_endpoints.cend()) endpoint.selected = previous->selected;
        }
    }
    m_endpoints = std::move(current);
    updateActionStates();
}

void CollisionOptimizationPanel::chooseEndpoints()
{
    QDialog dialog(this);
    dialog.setWindowTitle(tr("碰撞检测对 · A × B"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* columns = new QHBoxLayout;
    layout->addLayout(columns);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(tr("确定应用"));
    buttons->button(QDialogButtonBox::Cancel)->setText(tr("取消"));
    configureDialogButtonBox(buttons);
    for(auto* button : buttons->buttons()) {
        button->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
        button->setMinimumWidth(button->sizeHint().width());
    }
    layout->addWidget(buttons);
    auto draft = m_endpoints;
    const auto validate = [&] {
        bool a = false, b = false;
        for(const auto& item : draft) {
            if(item.selected) {
                if(item.kind == CollisionOptimizationEndpoint::Kind::Workpiece) b = true;
                else a = true;
            }
        }
        buttons->button(QDialogButtonBox::Ok)->setEnabled(a && b);
    };
    for(const bool workpiece : {false, true}) {
        auto* column = new QVBoxLayout;
        columns->addLayout(column, 1);
        column->addWidget(new QLabel(workpiece ? tr("B · 工件") : tr("A · 机器人连杆 / 已安装工具"), &dialog));
        auto* toggle = new QPushButton(tr("全选 / 取消全选"), &dialog);
        auto* list = new QListWidget(&dialog);
        configureInspectorList(list, false, true);
        column->addWidget(toggle);
        column->addWidget(list);
        for(int i = 0; i < draft.size(); ++i) {
            const auto& endpoint = draft[i];
            if((endpoint.kind == CollisionOptimizationEndpoint::Kind::Workpiece) != workpiece) continue;
            auto* item = addInspectorListItem(list, endpoint.label);
            item->setData(Qt::UserRole, i);
            item->setCheckState(endpoint.selected ? Qt::Checked : Qt::Unchecked);
        }
        connect(list, &QListWidget::itemChanged, &dialog, [&](QListWidgetItem* item) {
            draft[item->data(Qt::UserRole).toInt()].selected = item->checkState() == Qt::Checked;
            validate();
        });
        connect(toggle, &QPushButton::clicked, &dialog, [list] {
            bool all = true;
            for(int i = 0; i < list->count(); ++i) all &= list->item(i)->checkState() == Qt::Checked;
            for(int i = 0; i < list->count(); ++i) list->item(i)->setCheckState(all ? Qt::Unchecked : Qt::Checked);
        });
    }
    validate();
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    dialog.resize(620, 430);
    if(dialog.exec() == QDialog::Accepted && draft.size() == m_endpoints.size()) {
        for(int i = 0; i < draft.size(); ++i) {
            if(draft[i].kind != m_endpoints[i].kind || draft[i].id != m_endpoints[i].id) return;
        }
        setEndpoints(draft, false);
        emit parametersEdited();
    }
}

void CollisionOptimizationPanel::setImporting(bool importing)
{
    m_importing = importing;
    updateActionStates();
}

void CollisionOptimizationPanel::setVirtualBafflesChecked(bool checked)
{
    const QSignalBlocker blocker(m_virtualBaffles);
    m_virtualBaffles->setChecked(checked);
}

void CollisionOptimizationPanel::applyDefaults(const CollisionOptimizationOptions& options)
{
    m_updatingDefaults = true;
    setVirtualBafflesChecked(options.virtualBafflesVisible);
    const QSignalBlocker previewBlocker(m_livePreview);
    m_livePreview->setChecked(options.livePreview);
    const QSignalBlocker clearanceBlocker(m_clearanceEnabled);
    m_clearanceEnabled->setChecked(options.clearanceEnabled);
    m_clearance->setEnabled(options.clearanceEnabled);
    m_clearance->setValue(options.clearanceMm);
    m_scoring->setCurrentIndex(qMax(0, m_scoring->findData(options.scoring)));
    m_sprayMode->setCurrentIndex(options.uniformSpray ? 1 : 0);
    m_spray->setEnabled(options.uniformSpray);
    m_spray->setValue(options.sprayMm);
    m_inputKind->setCurrentIndex(qMax(0, m_inputKind->findData(options.sprayInputKind)));
    m_lower->setValue(options.lowerSprayMm);
    m_upper->setValue(options.upperSprayMm);
    m_lowerGlobal->setChecked(options.lowerFollowsGlobal);
    m_upperGlobal->setChecked(options.upperFollowsGlobal);
    m_middleCnt->setValue(options.middleCnt);
    m_transitionCnt->setValue(options.transitionCnt);
    m_sprayAxis->setCurrentIndex(qMax(0, m_sprayAxis->findData(options.sprayAxisSign)));
    m_adjustment->setValue(options.adjustmentMm);
    m_forwardAxis->setCurrentIndex(qMax(0, m_forwardAxis->findText(options.forwardAxis)));
    m_pointRounds->setValue(options.pointSearchRounds);
    m_precisionSearchEnabled->setChecked(options.precisionSearchEnabled);
    m_stepAngle->setValue(options.stepAngleDeg);
    m_stepDistance->setValue(options.stepDistanceMm);
    m_rollStep->setValue(options.rollStepDeg);
    resetPreviewLayers();
    m_updatingDefaults = false;
}

CollisionOptimizationOptions CollisionOptimizationPanel::options() const
{
    CollisionOptimizationOptions opts;
    opts.trajectory = m_trajectory->currentData().toString();
    for(const auto& item : m_endpoints) {
        if(item.selected) opts.endpoints.append(item);
    }
    opts.virtualBafflesVisible = m_virtualBaffles->isChecked();
    opts.livePreview = m_livePreview->isChecked();
    opts.sprayInputKind = m_inputKind->currentData().toString();
    opts.lowerFollowsGlobal = m_lowerGlobal->isChecked();
    opts.upperFollowsGlobal = m_upperGlobal->isChecked();
    opts.lowerSprayMm = m_lower->value();
    opts.upperSprayMm = m_upper->value();
    opts.middleCnt = m_middleCnt->value();
    opts.transitionCnt = m_transitionCnt->value();
    opts.clearanceEnabled = m_clearanceEnabled->isChecked();
    opts.clearanceMm = m_clearance->value();
    opts.scoring = m_scoring->currentData().toString();
    opts.uniformSpray = m_sprayMode->currentIndex() == 1;
    opts.sprayMm = m_spray->value();
    opts.sprayAxisSign = m_sprayAxis->currentData().toInt();
    opts.adjustmentMm = m_adjustment->value();
    opts.forwardAxis = m_forwardAxis->currentText();
    opts.pointSearchRounds = m_pointRounds->value();
    opts.precisionSearchEnabled = m_precisionSearchEnabled->isChecked();
    opts.stepAngleDeg = m_stepAngle->value();
    opts.stepDistanceMm = m_stepDistance->value();
    opts.rollStepDeg = m_rollStep->value();
    return opts;
}

void CollisionOptimizationPanel::setActionAvailability(bool canResume, bool canExport)
{
    m_canResume = canResume;
    m_canExport = canExport;
    updateActionStates();
}

void CollisionOptimizationPanel::resetPreviewLayers()
{
    const bool tcpInput = m_inputKind->currentData().toString() == QStringLiteral("tcp");
    for(auto* box : {m_surfacePoints, m_surfaceLine, m_tcpPoints, m_tcpLine}) {
        const QSignalBlocker blocker(box);
        box->setChecked((box == m_tcpPoints || box == m_tcpLine) == tcpInput);
    }
}

QJsonObject CollisionOptimizationPanel::previewLayers() const
{
    return {{"surface_points", m_surfacePoints->isChecked()}, {"surface_line", m_surfaceLine->isChecked()},
        {"tcp_points", m_tcpPoints->isChecked()}, {"tcp_line", m_tcpLine->isChecked()}};
}

void CollisionOptimizationPanel::setApplicationState(bool applied, bool dirty)
{
    m_applied = applied;
    m_dirty = dirty;
    updateActionStates();
}

void CollisionOptimizationPanel::updateActionStates()
{
    int a = 0, b = 0;
    for(const auto& item : m_endpoints) {
        if(item.selected) {
            if(item.kind == CollisionOptimizationEndpoint::Kind::Workpiece) ++b;
            else ++a;
        }
    }
    const QString pairLabel = tr("选择碰撞对…（%1 × %2）").arg(a).arg(b);
    m_pairs->setText(pairLabel);
    m_pairs->setToolTip(pairLabel);
    m_pairs->setEnabled(!m_endpoints.isEmpty() && !m_running && !m_importing);
    m_import->setEnabled(!m_running && !m_importing);
    m_lockableParameters->setEnabled(!m_running && !m_importing);
    m_precisionSearchEnabled->setEnabled(!m_running && !m_importing);

    const bool canApply = !m_running && !m_importing && a > 0 && b > 0 && m_trajectory->currentIndex() >= 0;
    m_apply->setEnabled(canApply && (!m_applied || m_dirty));
    m_cancelApply->setEnabled(m_applied);
    m_virtualBaffles->setEnabled(!m_running && !m_importing);
    const bool readyToRun = canApply && m_applied && !m_dirty;
    m_start->setEnabled(readyToRun);
    m_stop->setEnabled(m_running);
    m_pause->setEnabled(m_running);
    m_resume->setEnabled(readyToRun && m_canResume);
    m_export->setEnabled(!m_importing && (m_canExport || m_trajectory->currentIndex() >= 0));
}

void CollisionOptimizationPanel::setRunning(bool running)
{
    m_running = running;
    m_primaryStack->setCurrentWidget(running ? static_cast<QWidget*>(m_progress) : static_cast<QWidget*>(m_start));
    updateActionStates();
}

void CollisionOptimizationPanel::setPercent(int percent)
{
    m_progress->setValue(std::clamp(percent, 0, 100));
}

void CollisionOptimizationPanel::setProgressSummary(int percent, const QString& summary)
{
    m_progress->setValue(std::clamp(percent, 0, 100));
    if(!summary.isEmpty()) {
        m_status->setText(summary);
    }
}

void CollisionOptimizationPanel::setResult(const QString& text)
{
    m_status->setText(text);
}
} // namespace robot_qt_viewer
