#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include "NativePlacementSearchDialog.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include <SimulationProject/ProjectDocumentService.h>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <atomic>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <thread>

namespace robot_qt_viewer {
using namespace rws_native_program;
namespace {
constexpr double degrees=180/3.14159265358979323846;
QString description(const Eigen::Isometry3d& frame) {
    const auto p=coordinatePose(frame);
    return QStringLiteral("X %1  Y %2  Z %3 mm；Roll %4°  Pitch %5°  Yaw %6°")
        .arg(p.x*1000,0,'f',1).arg(p.y*1000,0,'f',1).arg(p.z*1000,0,'f',1)
        .arg(p.roll*degrees,0,'f',1).arg(p.pitch*degrees,0,'f',1).arg(p.yaw*degrees,0,'f',1);
}
}
struct NativePlacementSearchDialog::Job {
    std::atomic_bool cancelled{false},done{false};
    std::atomic_size_t completed{0},total{0};
    std::mutex mutex;
    std::string stage;
    PlacementSearchResult result;
};

NativePlacementSearchDialog::NativePlacementSearchDialog(PlacementSearchRequest request,RobotQtViewerDocumentContext& context,
    const QJsonObject& record,const QString& id,std::function<void()> invalidate,QWidget* parent)
    :QDialog(parent),m_request(std::move(request)),m_context(context),m_record(record),m_trajectoryId(id),m_invalidate(std::move(invalidate)) {
    setObjectName("placementSearchDialog");setWindowTitle(QStringLiteral("一键查找最优摆放位置"));
    setWindowModality(Qt::ApplicationModal);resize(840,730);setSizeGripEnabled(true);
    m_expectedRevision=context.documentController().revision();
    connect(&context.documentController(),&QObject::destroyed,this,[this] {
        m_contextAlive=false;m_preview=false;if(m_job)m_job->cancelled=true;
        if(m_timer)m_timer->stop();close();
    });
    auto* outer=new QVBoxLayout(this);
    auto* scroll=new QScrollArea(this);scroll->setWidgetResizable(true);
    auto* body=new QWidget(scroll);auto* layout=new QVBoxLayout(body);scroll->setWidget(body);outer->addWidget(scroll);
    auto* reference=new QLabel(QStringLiteral("固定基准：搜索开始前的用户坐标系（相对 WORLD）\n%1\n地面向上：世界 +Z；平移偏移沿世界 X/Y/Z。")
        .arg(description(coordinateTransform(userCoordinateFrame(m_request.document)))),body);
    reference->setWordWrap(true);reference->setObjectName("placementSearchReference");layout->addWidget(reference);
    m_configuration=new QGroupBox(QStringLiteral("搜索范围与摆放偏好"),body);layout->addWidget(m_configuration);
    auto* grid=new QGridLayout(m_configuration);
    m_axis=new QComboBox(m_configuration);m_axis->setObjectName("placementVerticalAxis");
    m_axis->addItem(QStringLiteral("无偏好"),-1);m_axis->addItem(QStringLiteral("用户 X 轴垂直地面"),0);
    m_axis->addItem(QStringLiteral("用户 Y 轴垂直地面"),1);m_axis->addItem(QStringLiteral("用户 Z 轴垂直地面"),2);
    grid->addWidget(new QLabel(QStringLiteral("竖直轴偏好")),0,0);grid->addWidget(m_axis,0,1,1,2);
    m_direction=new QComboBox(m_configuration);m_direction->setObjectName("placementVerticalDirection");
    m_direction->addItem(QStringLiteral("正方向向上"),0);m_direction->addItem(QStringLiteral("负方向向上"),1);
    m_direction->addItem(QStringLiteral("正负方向均可"),2);m_direction->setCurrentIndex(2);
    grid->addWidget(new QLabel(QStringLiteral("轴方向")),1,0);grid->addWidget(m_direction,1,1,1,2);
    m_strict=new QCheckBox(QStringLiteral("必须竖直（误差 ≤ 1°），不放宽偏好"),m_configuration);
    m_strict->setObjectName("placementRequireVertical");grid->addWidget(m_strict,2,0,1,3);
    m_rotate=new QCheckBox(QStringLiteral("允许调整朝向，并搜索绕竖直轴的角度"),m_configuration);
    m_rotate->setObjectName("placementAllowRotation");m_rotate->setChecked(true);grid->addWidget(m_rotate,3,0,1,3);
    grid->addWidget(new QLabel(QStringLiteral("相对基准偏移")),4,0);
    grid->addWidget(new QLabel(QStringLiteral("最小值 (mm)")),4,1);grid->addWidget(new QLabel(QStringLiteral("最大值 (mm)")),4,2);
    const auto defaults=PlacementSearchOptions{};
    for(int j=0;j<3;++j) {
        grid->addWidget(new QLabel(QString(QChar('X'+j))),5+j,0);
        m_minimum[j]=new QDoubleSpinBox(m_configuration);m_maximum[j]=new QDoubleSpinBox(m_configuration);
        for(auto* spin:{m_minimum[j],m_maximum[j]}) {spin->setRange(-10000,10000);spin->setDecimals(1);spin->setSingleStep(100);spin->setSuffix(" mm");}
        m_minimum[j]->setObjectName(QString("placementMinimum%1").arg(j));m_maximum[j]->setObjectName(QString("placementMaximum%1").arg(j));
        m_minimum[j]->setValue(defaults.minimumOffset[j]*1000);m_maximum[j]->setValue(defaults.maximumOffset[j]*1000);
        grid->addWidget(m_minimum[j],5+j,1);grid->addWidget(m_maximum[j],5+j,2);
    }
    m_quality=new QComboBox(m_configuration);m_quality->setObjectName("placementSearchQuality");
    m_quality->addItem(QStringLiteral("快速：160 个初选候选"),160);m_quality->addItem(QStringLiteral("标准：320 个初选候选"),320);
    m_quality->addItem(QStringLiteral("精细：640 个初选候选"),640);m_quality->setCurrentIndex(1);
    grid->addWidget(new QLabel(QStringLiteral("搜索精度")),8,0);grid->addWidget(m_quality,8,1,1,2);
    auto* note=new QLabel(QStringLiteral("先筛选代表点，再验证全部原始点和完整插补。优先连续运动、限位余量和竖直偏好，最后减少基准偏移。\n软偏好没有完整可解结果时才尝试 ±15° 倾斜；有限搜索不保证全局最优。"),body);
    note->setWordWrap(true);layout->addWidget(note);
    auto* searchRow=new QHBoxLayout();m_start=new QPushButton(QStringLiteral("开始搜索"),body);m_start->setObjectName("placementSearchStart");
    m_cancel=new QPushButton(QStringLiteral("取消搜索"),body);m_cancel->setObjectName("placementSearchCancel");
    searchRow->addWidget(m_start);searchRow->addWidget(m_cancel);layout->addLayout(searchRow);
    m_progress=new QProgressBar(body);m_progress->setObjectName("placementSearchProgress");layout->addWidget(m_progress);
    m_status=new QLabel(QStringLiteral("选择偏好和范围后开始；搜索期间保持场景和机器人不变。"),body);
    m_status->setWordWrap(true);m_status->setObjectName("placementSearchStatus");layout->addWidget(m_status);
    m_table=new QTableWidget(0,7,body);m_table->setObjectName("placementSearchResults");
    m_table->setHorizontalHeaderLabels({QStringLiteral("方案"),QStringLiteral("用户原点 WORLD (mm)"),QStringLiteral("姿态 R/P/Y (°)"),
        QStringLiteral("全轨迹"),QStringLiteral("最大关节步长"),QStringLiteral("竖直偏差"),QStringLiteral("碰撞")});
    m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_table->setSelectionMode(QAbstractItemView::SingleSelection);m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_table->horizontalHeader()->setStretchLastSection(true);m_table->setMinimumHeight(145);layout->addWidget(m_table);
    auto* actions=new QDialogButtonBox(this);outer->addWidget(actions);
    m_previewButton=actions->addButton(QStringLiteral("预览所选"),QDialogButtonBox::ActionRole);m_previewButton->setObjectName("placementSearchPreview");
    m_restore=actions->addButton(QStringLiteral("恢复基准位置"),QDialogButtonBox::ActionRole);m_restore->setObjectName("placementSearchRestore");
    m_apply=actions->addButton(QStringLiteral("应用所选"),QDialogButtonBox::ActionRole);m_apply->setObjectName("placementSearchApply");
    auto* close=actions->addButton(QDialogButtonBox::Close);close->setText(QStringLiteral("关闭"));
    connect(close,&QPushButton::clicked,this,&NativePlacementSearchDialog::reject);
    connect(m_start,&QPushButton::clicked,this,&NativePlacementSearchDialog::startSearch);
    connect(m_cancel,&QPushButton::clicked,this,[this]{if(m_job){m_job->cancelled=true;m_status->setText(QStringLiteral("正在取消，等待当前逆解退出…"));}});
    connect(m_previewButton,&QPushButton::clicked,this,&NativePlacementSearchDialog::preview);
    connect(m_restore,&QPushButton::clicked,this,[this]{apply(true);});
    connect(m_apply,&QPushButton::clicked,this,[this]{apply();});
    connect(m_table,&QTableWidget::itemSelectionChanged,this,&NativePlacementSearchDialog::updateActions);
    auto preferenceChanged=[this]{const bool has=m_axis->currentData().toInt()>=0;m_direction->setEnabled(has);m_strict->setEnabled(has);};
    connect(m_axis,QOverload<int>::of(&QComboBox::currentIndexChanged),this,preferenceChanged);preferenceChanged();
    m_timer=new QTimer(this);m_timer->setInterval(100);connect(m_timer,&QTimer::timeout,this,&NativePlacementSearchDialog::poll);
    const auto edited=[this] {
        if(m_job)return;
        restorePreview();m_result={};m_table->setRowCount(0);updateActions();
        m_status->setText(QStringLiteral("搜索条件已改变，请重新开始搜索。"));
    };
    for(auto* combo:{m_axis,m_direction,m_quality})connect(combo,QOverload<int>::of(&QComboBox::currentIndexChanged),this,edited);
    for(auto* check:{m_strict,m_rotate})connect(check,&QCheckBox::toggled,this,edited);
    for(int j=0;j<3;++j)for(auto* spin:{m_minimum[j],m_maximum[j]})connect(spin,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,edited);
    updateActions();
}
NativePlacementSearchDialog::~NativePlacementSearchDialog() {if(m_job)m_job->cancelled=true;restorePreview();}
void NativePlacementSearchDialog::reject() {if(m_job)m_job->cancelled=true;restorePreview();QDialog::reject();}

PlacementSearchOptions NativePlacementSearchDialog::options() const {
    PlacementSearchOptions o;o.reference=coordinateTransform(userCoordinateFrame(m_request.document));
    for(int j=0;j<3;++j){o.minimumOffset[j]=m_minimum[j]->value()*.001;o.maximumOffset[j]=m_maximum[j]->value()*.001;}
    o.verticalAxis=m_axis->currentData().toInt();o.verticalDirection=m_direction->currentData().toInt();
    o.requireVertical=o.verticalAxis>=0 && m_strict->isChecked();o.rotate=m_rotate->isChecked();o.candidateBudget=m_quality->currentData().toInt();
    return o;
}
bool NativePlacementSearchDialog::currentSnapshot() {
    if(!m_contextAlive)return false;
    if(m_context.documentController().revision()!=m_expectedRevision) {
        m_status->setText(QStringLiteral("场景或工具已变化，当前搜索结果已失效；关闭并重新搜索。"));return false;
    }
    auto* view=m_context.motionPlanningViewport();
    if(!view)return false;
    const auto& names=m_request.coordinated.forward?m_request.coordinated.jointNames:m_request.names;
    const auto& seed=m_request.coordinated.forward?m_request.coordinated.seed:m_request.seed;
    for(std::size_t i=0;i<names.size();++i) {
        bool ok=false;const double q=view->robotJointValue(QString::fromStdString(m_request.robotId),QString::fromStdString(names[i]),&ok);
        if(!ok || !std::isfinite(q) || std::abs(q-seed[i])>1e-6) {
            m_status->setText(QStringLiteral("机器人或转台姿态已变化；请关闭并重新搜索。"));return false;
        }
    }
    return true;
}
void NativePlacementSearchDialog::startSearch() {
    restorePreview();if(m_job || !currentSnapshot())return;
    const auto o=options();
    try {if(PlacementSearch::frames(o).empty())throw std::runtime_error("当前朝向与严格竖直要求冲突，或搜索范围没有候选；请允许调整朝向。");}
    catch(const std::exception& e){m_status->setText(QString::fromUtf8(e.what()));return;}
    m_result={};m_table->setRowCount(0);m_job=std::make_shared<Job>();const auto job=m_job;
    const auto request=m_request;
    std::thread([job,request,o] {
        try {job->result=searchTrajectoryPlacement(request,o,[job]{return job->cancelled.load();},[job](const auto& stage,auto n,auto total){
            {std::lock_guard<std::mutex> lock(job->mutex);job->stage=stage;}job->completed=n;job->total=total;
        });}catch(const std::exception& e){job->result.message=e.what();}
        job->done=true;
    }).detach();
    m_status->setText(QStringLiteral("正在建立独立模型并搜索…"));m_timer->start();updateActions();
}
void NativePlacementSearchDialog::poll() {
    const auto job=m_job;if(!job)return;
    if(m_context.documentController().revision()!=m_expectedRevision)job->cancelled=true;
    std::string stage;{std::lock_guard<std::mutex> lock(job->mutex);stage=job->stage;}
    const auto total=job->total.load(),done=job->completed.load();
    m_progress->setRange(0,int(total));m_progress->setValue(int(done));
    m_status->setText(QStringLiteral("%1：%2 / %3%4").arg(QString::fromStdString(stage)).arg(qulonglong(done)).arg(qulonglong(total))
        .arg(job->cancelled?QStringLiteral("；正在取消…"):QString()));
    if(!job->done)return;
    m_timer->stop();m_result=std::move(job->result);
    if(job->cancelled){m_result.candidates.clear();m_result.message="搜索已取消，未应用任何位置。";}
    m_job.reset();m_progress->setRange(0,1);m_progress->setValue(1);showResults();
}
void NativePlacementSearchDialog::showResults() {
    m_table->setRowCount(int(m_result.candidates.size()));
    for(int i=0;i<m_table->rowCount();++i) {
        const auto& c=m_result.candidates[i];const auto p=coordinatePose(c.frame);
        const QStringList values={i==0?QStringLiteral("推荐"):QStringLiteral("备选 %1").arg(i),
            QStringLiteral("%1, %2, %3").arg(p.x*1000,0,'f',1).arg(p.y*1000,0,'f',1).arg(p.z*1000,0,'f',1),
            QStringLiteral("%1, %2, %3").arg(p.roll*degrees,0,'f',1).arg(p.pitch*degrees,0,'f',1).arg(p.yaw*degrees,0,'f',1),
            QStringLiteral("100% 可解"),QStringLiteral("%1°").arg(c.evaluation.maxJointStep*degrees,0,'f',2),
            options().verticalAxis<0?QStringLiteral("无偏好"):QStringLiteral("%1°").arg(c.verticalError*degrees,0,'f',2),
            c.evaluation.collisionChecked?QStringLiteral("已检查"):QStringLiteral("未检查")};
        for(int j=0;j<values.size();++j)m_table->setItem(i,j,new QTableWidgetItem(values[j]));
        const auto& e=c.evaluation;
        m_table->item(i,0)->setToolTip(QStringLiteral("采样点 %1；最大 TCP 误差 %2 mm；关节插值中点误差 %3 mm；最小限位余量 %4%（行程比例）")
            .arg(qulonglong(e.pointCount)).arg(e.maxPositionError*1000,0,'g',4).arg(e.interpolationPositionError*1000,0,'g',4).arg(e.minimumLimitMargin*100,0,'f',1));
    }
    m_status->setText(QString::fromStdString(m_result.message));if(m_table->rowCount())m_table->selectRow(0);updateActions();
}
void NativePlacementSearchDialog::restorePreview() {
    if(!m_preview || !m_contextAlive)return;
    if(auto* view=m_context.assemblyViewport())view->applyWorkpiecePlacementDocument(m_context.document());
    m_preview=false;
}
void NativePlacementSearchDialog::preview() {
    restorePreview();if(!currentSnapshot())return;
    const int row=m_table->currentRow();if(row<0 || row>=int(m_result.candidates.size()))return;
    try {
        auto candidate=m_context.document();synchronizeUserCoordinateFrame(candidate,m_context.motionPlanningViewport());
        changeUserCoordinateFrame(candidate,coordinatePose(m_result.candidates[row].frame));
        // World/workpiece input was normalized against the captured USER exactly once.
        if(!m_record.isEmpty())for(auto& ext:candidate.extensions)if(ext.key==m_trajectoryId.toStdString())
            ext.serializedPayload=QJsonDocument(m_record).toJson(QJsonDocument::Compact).toStdString();
        auto* view=m_context.assemblyViewport();
        m_preview=true;
        if(!view || !view->applyWorkpiecePlacementDocument(candidate)){restorePreview();throw std::runtime_error("无法预览候选位置");}
        m_status->setText(QStringLiteral("正在预览所选摆放；尚未应用。关闭可恢复，应用可保留。"));
    } catch(const std::exception& e){m_status->setText(QString::fromUtf8(e.what()));}
}
void NativePlacementSearchDialog::apply(bool restoreReference) {
    restorePreview();if(!currentSnapshot())return;
    const int row=m_table->currentRow();if(!restoreReference && (row<0 || row>=int(m_result.candidates.size())))return;
    const auto target=restoreReference?coordinateTransform(userCoordinateFrame(m_request.document)):m_result.candidates[row].frame;
    try {
        const auto previous=m_context.document();const bool dirty=m_context.projectSession().isDirty();
        auto candidate=previous;synchronizeUserCoordinateFrame(candidate,m_context.motionPlanningViewport());
        changeUserCoordinateFrame(candidate,coordinatePose(target));
        if(!m_record.isEmpty()) {
            auto record=m_record;record["status"]="input_unverified";
            record["diagnostics"]=QJsonObject{{"scope","Placement changed; prepare the trajectory again before playback"}};
            upsertRunTrajectoryRecord(candidate, m_trajectoryId.toStdString(), record);
        }
        if(m_invalidate)m_invalidate();
        const auto mutation=m_context.documentController().mutateProject("placementSearch.apply",ProjectDirtyPolicy::UserEdit,
            [candidate](simulation_project::ProjectDocumentService& service,bool& changed,std::string&){service.document()=candidate;changed=true;return true;});
        if(!mutation.success)throw std::runtime_error(mutation.message.toStdString());
        auto* view=m_context.assemblyViewport();
        if(!view || !view->applyWorkpiecePlacementDocument(candidate)) {
            m_context.documentController().restoreProjectSnapshot("placementSearch.rollback",previous,dirty);
            if(view)view->applyWorkpiecePlacementDocument(previous);
            m_expectedRevision=m_context.documentController().revision();throw std::runtime_error("无法同步场景，已恢复之前的位置");
        }
        if(m_invalidate)m_invalidate();
        m_expectedRevision=m_context.documentController().revision();
        m_status->setText((restoreReference?QStringLiteral("已恢复搜索前的基准位置。\n"):QStringLiteral("已应用所选位置，工件与轨迹一起移动。\n"))+
            description(target)+QStringLiteral("\n旧演示已失效，请重新准备演示；碰撞尚未验证。"));
    } catch(const std::exception& e){m_status->setText(QString::fromUtf8(e.what()));}
}
void NativePlacementSearchDialog::updateActions() {
    const bool busy=bool(m_job),selected=m_table->currentRow()>=0;
    m_configuration->setEnabled(!busy);m_start->setEnabled(!busy);m_cancel->setEnabled(busy);
    m_previewButton->setEnabled(!busy && selected);m_apply->setEnabled(!busy && selected);m_restore->setEnabled(!busy);
}
}
