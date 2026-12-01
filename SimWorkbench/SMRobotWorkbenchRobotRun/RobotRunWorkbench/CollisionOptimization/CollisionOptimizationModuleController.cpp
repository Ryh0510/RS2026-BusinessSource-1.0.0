#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerViewportPorts.h"
#include "CollisionOptimizationModuleController.h"
#include "CollisionOptimizationPanel.h"
#include "RobotQtViewerEvents.h"
#include <NativePlanning/ProjectMotionPlanning/CollisionOptimizationService.h>
#include <QFileDialog>
#include <QFileInfo>
#include <QStringList>
#include <QTimer>
#include <atomic>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace robot_qt_viewer {
namespace {
using Service = rws_native_planning::CollisionOptimizationService;
}

struct CollisionOptimizationModuleController::Task {
    CollisionOptimizationJobInput input;
    std::atomic_bool cancelled{false};
    std::atomic_bool pauseRequested{false};
    std::atomic_bool done{false};
    std::atomic_int percent{0};
    std::atomic_size_t gpuCalls{0};
    std::atomic_size_t gpuSeeds{0};
    std::atomic_int openmpWorkers{0};

    std::mutex stateMutex;
    QString liveSummary;
    std::vector<double> latestPreviewJoints;
    bool hasNewPreview = false;
    bool hasNewSprayCenter = false;
    std::optional<Eigen::Vector3d> latestSprayCenter;

    QJsonObject result;
    std::thread worker;
    ~Task()
    {
        cancelled = true;
        if(worker.joinable()) worker.join();
    }
};

CollisionOptimizationModuleController::CollisionOptimizationModuleController(CollisionOptimizationPanel& panel,
    RobotQtViewerDocumentContext& context)
    : QObject(&panel), m_context(context), m_panel(panel), m_document(context), m_timer(new QTimer(this)),
      m_axisTimer(new QTimer(this)), m_previewTimer(new QTimer(this))
{
    m_timer->setInterval(150);
    m_axisTimer->setSingleShot(true);
    m_axisTimer->setInterval(2500);
    connect(m_axisTimer, &QTimer::timeout, this, [this] { clearTcpAxis(); });
    m_previewTimer->setSingleShot(true);
    m_previewTimer->setInterval(35);
    connect(m_previewTimer, &QTimer::timeout, this, [this] {
        if(m_active) refreshPreview(m_panel.options().trajectory);
    });
    connect(&panel, &CollisionOptimizationPanel::tcpAxisSelected, this, [this](const QString& axis) {
        if(!m_active) return;
        QString error;
        if(m_document.previewTcpAxis(m_panel.options().trajectory, axis, error)) m_axisTimer->start();
        else m_panel.setResult(error);
    });
    connect(m_timer, &QTimer::timeout, this, [this] { poll(); });
    connect(&panel, &CollisionOptimizationPanel::startRequested, this, [this] { start(); });
    connect(&panel, &CollisionOptimizationPanel::resumeRequested, this, [this] { resume(); });
    connect(&panel, &CollisionOptimizationPanel::pauseRequested, this, [this] { pause(); });
    connect(&panel, &CollisionOptimizationPanel::stopRequested, this, [this] { stop(); });
    connect(&panel, &CollisionOptimizationPanel::exportRequested, this, [this] { exportTrajectory(); });
    connect(&panel, &CollisionOptimizationPanel::importRequested, this, [this] { importTrajectory(); });
    connect(&panel, &CollisionOptimizationPanel::applyRequested, this, [this] { apply(); });
    connect(&panel, &CollisionOptimizationPanel::cancelApplicationRequested, this, [this] {
        cancelApplication();
        m_panel.setResult(tr("已取消应用。碰撞检测和最小距离检测已关闭。"));
    });
    connect(&panel, &CollisionOptimizationPanel::parametersEdited, this, [this] {
        if(m_applied && !m_draftDirty) {
            m_draftDirty = true;
            m_panel.setApplicationState(true, true);
            m_panel.setResult(tr("参数有改动，请重新确定应用。"));
        }
    });
    connect(&panel, &CollisionOptimizationPanel::previewGeometryChanged, this, [this] {
        if(m_active) m_previewTimer->start();
    });
    connect(&panel, &CollisionOptimizationPanel::trajectoryChanged, this,
        [this](const QString& id) {
            m_panel.applyDefaults(m_document.defaults(id));
            refreshEndpoints(false);
            if(m_active) {
                clearTcpAxis();
                cancelApplication();
                refreshPreview(id);
            }
            updatePanelActions();
        });
}

CollisionOptimizationModuleController::~CollisionOptimizationModuleController() = default;

const CollisionOptimizationJobInput* CollisionOptimizationModuleController::activeOrLatestJob() const
{
    if(m_task) return &m_task->input;
    if(m_lastJob) return &*m_lastJob;
    return nullptr;
}

void CollisionOptimizationModuleController::apply()
{
    if(!m_active || m_task) return;
    const auto draft = m_panel.options();
    if(!refreshPreview(draft.trajectory)) return;
    QString error;
    if(!m_document.syncCollisionEnvironment(draft, &error)) {
        m_document.clearCollisionEnvironment(true);
        m_applied.reset();
        m_draftDirty = false;
        updatePanelActions();
        m_panel.setResult(tr("应用失败 · %1").arg(error));
        return;
    }
    m_applied = draft;
    m_draftDirty = false;
    updatePanelActions();
    m_panel.setResult(draft.clearanceEnabled ? tr("已应用。碰撞检测和最小距离检测已开启。")
                                           : tr("已应用。碰撞检测已开启。"));
}

void CollisionOptimizationModuleController::cancelApplication()
{
    const bool hadApplication = m_applied.has_value();
    m_applied.reset();
    m_draftDirty = false;
    stop();
    m_document.clearCollisionEnvironment(hadApplication);
    m_document.previewSprayCenter(std::nullopt);
    m_panel.setApplicationState(false, false);
}

void CollisionOptimizationModuleController::updatePanelActions()
{
    const auto opts = m_panel.options();
    const auto* job = activeOrLatestJob();
    const bool canExport = m_document.hasExportableTrajectory(opts.trajectory, job);
    bool canResume = false;
    if(!m_task && m_canResume && m_lastJob && !m_lastJob->directory.empty()) {
        const bool sameTrajectory = opts.trajectory == m_lastJob->trajectory ||
            (!m_lastJob->committedTrajectory.isEmpty() && opts.trajectory == m_lastJob->committedTrajectory);
        canResume = sameTrajectory;
    }
    m_panel.setApplicationState(m_applied.has_value(), m_draftDirty);
    m_panel.setActionAvailability(canResume, canExport);
}

void CollisionOptimizationModuleController::activate()
{
    if(auto* viewport = m_context.motionPlanningViewport()) viewport->setNativePlanningPresentation(true);
    m_active = true;
    if(!m_task) refresh(true);
    else {
        m_document.clearCollisionEnvironment(false);
        refreshPreview(m_panel.options().trajectory);
    }
}

void CollisionOptimizationModuleController::deactivate()
{
    if(auto* viewport = m_context.motionPlanningViewport()) viewport->setNativePlanningPresentation(false);
    if(!m_active) return;
    m_active = false;
    m_previewTimer->stop();
    cancelApplication();
    clearTcpAxis();
    QString error;
    m_document.previewTrajectory({}, false, error);
}

void CollisionOptimizationModuleController::selectTrajectory(const QString& id)
{
    m_preferredTrajectory = id;
    if(m_active && !m_task) refresh();
}

bool CollisionOptimizationModuleController::refresh(bool reset)
{
    const auto previous = m_panel.options().trajectory;
    const auto preferred = !m_preferredTrajectory.isEmpty() ? m_preferredTrajectory :
        reset || previous.isEmpty() ? m_document.activeTrajectory() : previous;
    m_preferredTrajectory.clear();
    m_panel.setChoices(m_document.trajectories(), preferred);
    const auto current = m_panel.options().trajectory;
    if(reset || current != previous) {
        cancelApplication();
        clearTcpAxis();
        m_panel.applyDefaults(m_document.defaults(current));
    }
    refreshEndpoints(!reset && current == previous);
    updatePanelActions();
    return refreshPreview(current);
}

bool CollisionOptimizationModuleController::refreshPreview(const QString& id)
{
    m_previewTimer->stop();
    QString error;
    if(id.isEmpty()) {
        m_document.previewTrajectory({}, false, error);
        return false;
    }
    if(m_document.previewSpray(m_panel.options(), m_panel.previewLayers(), error)) return true;
    QString ignored;
    m_document.previewTrajectory({}, false, ignored);
    m_panel.setResult(tr("无法预览轨迹 · %1").arg(error));
    return false;
}

void CollisionOptimizationModuleController::clearTcpAxis()
{
    m_axisTimer->stop();
    QString error;
    m_document.previewTcpAxis({}, {}, error);
}

void CollisionOptimizationModuleController::refreshEndpoints(bool preserve)
{
    try {
        const auto id = m_panel.options().trajectory;
        const auto robot = m_document.robotForTrajectory(id);
        m_panel.setEndpoints(m_document.endpoints(id), preserve && robot == m_endpointRobot);
        m_endpointRobot = robot;
    } catch(const std::exception& error) {
        m_panel.setEndpoints({}, false);
        m_panel.setResult(QString::fromUtf8(error.what()));
    }
}

void CollisionOptimizationModuleController::importTrajectory()
{
    if(!m_active || m_task) return;
    const auto filename = QFileDialog::getOpenFileName(&m_panel, tr("加载轨迹"), {},
        tr("轨迹文件 (*.ls *.LS *.mod *.MOD *.paq *.PAQ *.txt *.TXT *.oringe.txt *.rws.json)"));
    if(filename.isEmpty() || !m_active) return;

    m_panel.setImporting(true);
    m_panel.setResult(tr("正在解析轨迹…"));
    try {
        const auto robot = m_document.robotForTrajectory(m_panel.options().trajectory);
        const auto imported = m_document.importTrajectoryFile(filename, robot);
        m_panel.setImporting(false);
        m_preferredTrajectory = imported.id;
        if(refresh()) {
            auto message = tr("已加载 %1 个轨迹点（纯 C++ 原生解析）。").arg(imported.pointCount);
            if(imported.containsLsSpline) {
                message += tr(" 已读取 S 指令目标点，RWS 按目标点预览。");
            }
            m_panel.setResult(message);
        }
    } catch(const std::exception& error) {
        m_panel.setImporting(false);
        m_panel.setResult(tr("加载失败 · %1").arg(QString::fromUtf8(error.what())));
    }
    updatePanelActions();
}

void CollisionOptimizationModuleController::handleEvent(const RobotQtViewerEvent& event)
{
    if(m_committing) return;
    if(event.kind == RobotQtViewerEventKind::ViewportReloaded) {
        if(m_active && event.viewport.reloadSucceeded) {
            QString error;
            if(m_applied && !m_document.syncCollisionEnvironment(*m_applied, &error)) {
                cancelApplication();
                m_panel.setResult(tr("场景重载后碰撞检测未能恢复 · %1").arg(error));
            } else if(!m_applied) {
                m_document.clearCollisionEnvironment(false);
            }
            refreshPreview(m_panel.options().trajectory);
        }
        return;
    }
    if(m_task) {
        if(event.kind == RobotQtViewerEventKind::ProjectOpened) {
            m_stale = true;
            m_lastJob.reset();
            m_lastReport = {};
            m_canResume = false;
            cancelApplication();
        } else {
            verifyInputs();
        }
    } else if(m_active && event.kind != RobotQtViewerEventKind::ViewportPreviewChanged) {
        if(event.kind == RobotQtViewerEventKind::ProjectOpened) {
            m_lastJob.reset();
            m_lastReport = {};
            m_canResume = false;
        }
        refresh(event.kind == RobotQtViewerEventKind::ProjectOpened);
    }
}

void CollisionOptimizationModuleController::verifyInputs()
{
    if(!m_task || m_task->cancelled) return;
    try {
        if(m_document.matchesSceneOnly(m_task->input)) return;
    } catch(const std::exception&) {
    }
    m_stale = true;
    stop();
}

void CollisionOptimizationModuleController::start()
{
    if(m_task || !m_active || !m_applied || m_draftDirty) return;
    try {
        auto options = *m_applied;
        const auto current = m_panel.options();
        options.livePreview = current.livePreview;
        options.precisionSearchEnabled = current.precisionSearchEnabled;
        launchJob(m_document.prepare(options), false);
    } catch(const std::exception& error) {
        m_panel.setResult(QString::fromUtf8(error.what()));
    }
}

void CollisionOptimizationModuleController::resume()
{
    if(m_task || !m_active || !m_applied || m_draftDirty) return;
    try {
        auto options = *m_applied;
        const auto current = m_panel.options();
        options.livePreview = current.livePreview;
        options.precisionSearchEnabled = current.precisionSearchEnabled;
        launchJob(m_document.prepareContinuation(
            options, m_lastJob ? &*m_lastJob : nullptr, m_lastReport), true);
    } catch(const std::exception& error) {
        m_panel.setResult(QString::fromUtf8(error.what()));
    }
}

void CollisionOptimizationModuleController::launchJob(CollisionOptimizationJobInput input, bool isResume)
{
    auto task = std::make_unique<Task>();
    task->input = std::move(input);
    const QString initialSummary = isResume
        ? tr("正在从上次优化结果继续执行（CUDA GPU IK + OpenMP BVH）…")
        : tr("正在启动原生碰撞优化（CUDA GPU IK + OpenMP BVH）…");
    {
        std::lock_guard<std::mutex> lock(task->stateMutex);
        task->liveSummary = initialSummary;
    }
    m_stale = false;
    task->worker = std::thread([job = task.get()] {
        job->result = Service::executeJob(
            job->input,
            [&] { return job->cancelled.load(); },
            [&](const rws_native_planning::CollisionOptimizationProgressEvent& snap) {
                job->gpuCalls = snap.gpuCalls;
                job->gpuSeeds = snap.gpuSeeds;
                job->openmpWorkers = snap.openmpWorkers;
                if(snap.percent >= 0) job->percent = snap.percent;
                if(!snap.liveSummary.isEmpty() || snap.hasPreviewJoints || snap.hasSprayCenterUpdate) {
                    std::lock_guard<std::mutex> lock(job->stateMutex);
                    if(!snap.liveSummary.isEmpty()) job->liveSummary = snap.liveSummary;
                    if(snap.hasSprayCenterUpdate) {
                        job->latestSprayCenter.reset();
                        if(snap.sprayCenterWorld) {
                            const auto& center = *snap.sprayCenterWorld;
                            job->latestSprayCenter.emplace(center[0], center[1], center[2]);
                        }
                        job->hasNewSprayCenter = true;
                    }
                    if(snap.hasPreviewJoints) {
                        job->latestPreviewJoints = snap.previewJoints;
                        job->hasNewPreview = true;
                    }
                }
            });
        job->done = true;
    });

    m_task = std::move(task);
    m_panel.setRunning(true);
    m_panel.setProgressSummary(0, initialSummary);
    updatePanelActions();
    m_timer->start();
}

void CollisionOptimizationModuleController::pause()
{
    if(!m_task) return;
    m_task->pauseRequested = true;
    m_task->cancelled = true;
    m_panel.setResult(tr("正在保存当前检查点并暂停优化…"));
}

void CollisionOptimizationModuleController::stop()
{
    if(!m_task) return;
    m_task->pauseRequested = false;
    m_task->cancelled = true;
    m_panel.setResult(tr("正在停止优化并保留中间轨迹…"));
}

void CollisionOptimizationModuleController::exportTrajectory()
{
    if(!m_active) return;
    const auto opts = m_panel.options();
    const auto* job = activeOrLatestJob();
    if(!m_document.hasExportableTrajectory(opts.trajectory, job)) {
        m_panel.setResult(tr("当前没有可导出的轨迹。"));
        return;
    }

    const QString filterLs = tr("FANUC LS 程序 (*.LS *.ls)");
    const QString filterPaq = tr("喷涂工艺轨迹 (*.paq)");
    const QString filterTxt = tr("通用文本轨迹 (*.txt)");
    const QString filterMod = tr("ABB RAPID 模块 (*.mod)");
    const QString filterOringe = tr("无碰撞候选位姿集 (*.oringe.txt)");
    const QString allFilters = QStringList{filterLs, filterPaq, filterTxt, filterMod, filterOringe}.join(QStringLiteral(";;"));

    QString selectedFilter = filterLs;
    QString defaultName = QStringLiteral("optimized_trajectory.LS");
    if(job && !job->source.value("display_name").toString().isEmpty()) {
        const QString baseStem = QFileInfo(job->source.value("display_name").toString()).completeBaseName();
        if(!baseStem.isEmpty()) defaultName = baseStem + QStringLiteral("_opt.LS");
    }

    QString targetPath = QFileDialog::getSaveFileName(&m_panel, tr("导出当前最新轨迹"), defaultName,
        allFilters, &selectedFilter);
    if(targetPath.isEmpty()) return;

    QString format;
    const QString lower = targetPath.toLower();
    if(lower.endsWith(QStringLiteral(".oringe.txt")) || selectedFilter == filterOringe) {
        format = QStringLiteral("oringe");
        if(!lower.endsWith(QStringLiteral(".oringe.txt"))) targetPath += QStringLiteral(".oringe.txt");
    } else if(lower.endsWith(QStringLiteral(".paq")) || selectedFilter == filterPaq) {
        format = QStringLiteral("paq");
        if(!lower.endsWith(QStringLiteral(".paq"))) targetPath += QStringLiteral(".paq");
    } else if(lower.endsWith(QStringLiteral(".mod")) || selectedFilter == filterMod) {
        format = QStringLiteral("mod");
        if(!lower.endsWith(QStringLiteral(".mod"))) targetPath += QStringLiteral(".mod");
    } else if(lower.endsWith(QStringLiteral(".txt")) || selectedFilter == filterTxt) {
        format = QStringLiteral("txt");
        if(!lower.endsWith(QStringLiteral(".txt"))) targetPath += QStringLiteral(".txt");
    } else {
        format = QStringLiteral("ls");
        if(!lower.endsWith(QStringLiteral(".ls"))) targetPath += QStringLiteral(".LS");
    }

    try {
        const QJsonObject reportSnapshot = m_task ? QJsonObject{} : m_lastReport;
        const auto outcome = m_document.exportTrajectoryToFile(targetPath, format, opts, job, reportSnapshot);
        const QString badge = outcome.qualified
            ? tr("1 mm 独立碰撞复核已通过")
            : tr("当前最新未完结/快照轨迹");
        m_panel.setResult(tr("已导出 %1 个轨迹点至 %2（%3）。")
            .arg(outcome.pointCount)
            .arg(QFileInfo(outcome.filePath).fileName(), badge));
    } catch(const std::exception& error) {
        m_panel.setResult(tr("导出失败 · %1").arg(QString::fromUtf8(error.what())));
    }
}

void CollisionOptimizationModuleController::poll()
{
    if(!m_task) return;

    QString summary;
    std::vector<double> previewJoints;
    bool applyPreview = false;
    bool applySprayCenter = false;
    std::optional<Eigen::Vector3d> sprayCenter;
    {
        std::lock_guard<std::mutex> lock(m_task->stateMutex);
        summary = m_task->liveSummary;
        if(m_task->hasNewSprayCenter) {
            sprayCenter = m_task->latestSprayCenter;
            m_task->hasNewSprayCenter = false;
            applySprayCenter = true;
        }
        if(m_task->hasNewPreview) {
            previewJoints = m_task->latestPreviewJoints;
            m_task->hasNewPreview = false;
            applyPreview = true;
        }
    }
    if(m_task->cancelled && !m_task->done) {
        m_panel.setProgressSummary(m_task->percent.load(), m_task->pauseRequested
            ? tr("正在暂停优化…") : tr("正在停止优化…"));
        return;
    }
    m_panel.setProgressSummary(m_task->percent.load(), summary);
    if(applySprayCenter && m_active && m_applied && !m_task->done) {
        m_document.previewSprayCenter(sprayCenter);
    }
    if(applyPreview && m_active && m_applied && m_panel.options().livePreview && !m_task->done) {
        m_document.previewCandidateJoints(m_task->input, previewJoints);
    }

    if(!m_task->done) return;
    m_timer->stop();
    auto task = std::move(m_task);
    if(m_active) m_document.previewSprayCenter(std::nullopt);
    m_document.restoreInitialJoints(task->input);

    const bool interrupted = task->cancelled || task->result.value("cancelled").toBool();
    if(interrupted) {
        task->result["cancelled"] = true;
        task->result["success"] = false;
    }
    const auto outcome = Service::summarizeOutcome(
        task->result,
        task->pauseRequested.load(),
        task->cancelled.load(),
        m_stale,
        task->gpuCalls.load(),
        task->gpuSeeds.load(),
        task->openmpWorkers.load());

    QString message = outcome.statusMessage;
    bool savedQualified = false;
    if(m_stale) {
        m_canResume = false;
    } else {
        m_committing = true;
        try {
            const bool qualified = outcome.qualifiedAndReadyToCommit && !interrupted;
            const QString committedId = m_document.commit(task->input, task->result, !qualified);
            task->input.committedTrajectory = committedId;
            if(qualified) m_preferredTrajectory = committedId;
            m_lastJob = task->input;
            m_lastReport = task->result;
            m_canResume = outcome.canResume;
            savedQualified = qualified;
            if(!qualified) message += tr(" 已保存到项目轨迹，可用于厚度预测和轨迹优化。");
        } catch(const std::exception& error) {
            m_lastJob = task->input;
            m_lastReport = task->result;
            m_canResume = true;
            message = tr("轨迹未入库：%1（仍可点击“导出轨迹…”保存结果）").arg(QString::fromUtf8(error.what()));
        }
        m_committing = false;
    }

    m_panel.setRunning(false);
    if(m_active) refresh();
    if(savedQualified) m_panel.setPercent(100);
    m_panel.setResult(message);
    updatePanelActions();
    m_panel.setToolTip(QString::fromStdString((task->input.directory / "report.json").u8string()));
}
} // namespace robot_qt_viewer
