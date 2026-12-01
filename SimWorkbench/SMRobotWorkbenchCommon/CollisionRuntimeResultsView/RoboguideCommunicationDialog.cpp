#include "RoboguideCommunicationDialog.h"
#include "RoboguideCaptureCsv.h"
#include "CaptureTrajectoryHost.h"
#include <QTimer>
#include <QUuid>
#include <QHash>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QVBoxLayout>

namespace {
class CommunicationDialog final : public QDialog {
public:
    explicit CommunicationDialog(QWidget* parent) : QDialog(parent)
    {
        setObjectName("RoboguideCommunicationDialog");
        setWindowTitle(tr("ROBOGUIDE 通信"));
        resize(740, 420);
        auto* layout = new QVBoxLayout(this);
        auto* connections = new QHBoxLayout;
        auto* connectStation = new QPushButton(tr("连接工作站"), this);
        connectStation->setObjectName("RoboguideConnectStation");
        stationLabel_ = new QLabel(tr("未选择工作站"), this);
        stationLabel_->setObjectName("RoboguideSelectedStation");
        stationLabel_->setWordWrap(true);
        connections->addWidget(connectStation);
        connections->addWidget(stationLabel_, 1);
        layout->addLayout(connections);
        auto* settings = new QGroupBox(tr("采集设置"), this);
        auto* form = new QFormLayout(settings);
        bind_ = new QLineEdit("127.0.0.1", settings);
        peer_ = new QLineEdit("127.0.0.1", settings);
        port_ = new QSpinBox(settings);
        port_->setRange(1, 65535);
        port_->setValue(19001);
        protocol_ = new QComboBox(settings);
        protocol_->addItem(tr("虚拟控制器实时读取（Robot Server）"), "controller-rpc");
        protocol_->addItem(tr("SDK 同步采集（需已安装 SDK 桥）"), "controller");
        protocol_->addItem(tr("R891 / UDP"), "udp");
        protocol_->addItem(tr("R891 / TCP"), "tcp");
        endian_ = new QComboBox(settings);
        endian_->addItem(tr("大端"), "big");
        endian_->addItem(tr("小端"), "little");
        group_ = new QSpinBox(settings);
        group_->setRange(1, 8);
        mapping_ = new QComboBox(settings);
        mapping_->addItem(tr("GO / R891 I/O"), "go");
        mapping_->addItem(tr("R891 有符号整数变量"), "i");
        mapping_->addItem(tr("R891 无符号整数变量"), "I");
        mapping_->addItem(tr("R891 浮点变量"), "f");
        index_ = new QSpinBox(settings);
        index_->setRange(1, 65535);
        fastClock_ = new QCheckBox(tr("计数单位已核实为 2 ms"), settings);
        scale_ = new QLineEdit(settings);
        scale_->setPlaceholderText(tr("原值最小,原值最大,速度最小,速度最大"));
        form->addRow(tr("数据源"), protocol_);
        form->addRow(tr("本地监听 IPv4"), bind_);
        form->addRow(tr("来源 IPv4"), peer_);
        form->addRow(tr("监听端口"), port_);
        form->addRow(tr("字节序"), endian_);
        form->addRow(tr("R891 时钟"), fastClock_);
        form->addRow(tr("运动组"), group_);
        form->addRow(tr("J694 映射"), mapping_);
        form->addRow(tr("GO 编号 / 变量槽"), index_);
        form->addRow(tr("J694 标定范围"), scale_);
        layout->addWidget(settings);
        auto* actions = new QHBoxLayout;
        read_ = new QPushButton(tr("数据读取"), this);
        read_->setObjectName("RoboguideReadData");
        preview_ = new QPushButton(tr("可视化轨迹"), this);
        preview_->setEnabled(false);
        export_ = new QPushButton(tr("导出 CSV"), this);
        export_->setObjectName("RoboguideExportCsv");
        export_->setEnabled(false);
        exportPdf_ = new QPushButton(tr("导出 PDF"), this);
        exportPdf_->setObjectName("RoboguideExportPdf");
        exportPdf_->setEnabled(false);
        exportPdf_->setToolTip(tr("按采集时间导出 TCP 速度及六轴关节速度、加速度图"));
        actions->addWidget(read_);
        sync_ = new QPushButton(tr("同步 RG 运动"), this);
        sync_->setCheckable(true);
        actions->addWidget(sync_);
        syncTimer_.setTimerType(Qt::PreciseTimer);
        syncTimer_.setInterval(16);
        connect(&syncTimer_, &QTimer::timeout, this, [this] { followLatestFrame(); });
        connect(sync_, &QPushButton::toggled, this, [this](bool enabled) {
            if (enabled) {
                syncStartedCapture_ = !capture_;
                if (!capture_) toggleCapture();
                if (!capture_) { sync_->setChecked(false); return; }
                lastShown_ = {};
                syncTimer_.start();
            } else {
                syncTimer_.stop();
                if (syncStartedCapture_ && capture_) finishCapture();
                syncStartedCapture_ = false;
            }
            sync_->setText(enabled ? tr("停止同步") : tr("同步 RG 运动"));
        });
        auto* loadCsv = new QPushButton(tr("加载 CSV"), this);
        actions->addWidget(loadCsv);
        actions->addWidget(preview_);
        connect(loadCsv, &QPushButton::clicked, this, [this] {
            const auto path = QFileDialog::getOpenFileName(this, tr("加载轨迹 CSV"), {}, tr("轨迹文件 (*.csv *.CSV *.cvs);;所有文件 (*)"));
            if (path.isEmpty()) return;
            QFile file(path);
            if (!file.open(QIODevice::ReadOnly)) { status_->setText(file.errorString()); return; }
            QString error;
            auto track = capture_preview::readCsv(file,error);
            if (!error.isEmpty()) { status_->setText(error); return; }
            pdfCsv_ = path;
            exportPdf_->setEnabled(!capture_);
            publishTrack(track,path);
        });
        actions->addWidget(export_);
        actions->addWidget(exportPdf_);
        alignExport_ = new QCheckBox(tr("对齐任务时间"), this);
        alignExport_->setEnabled(false);
        actions->addWidget(alignExport_);
        showSpeed_ = new QCheckBox(tr("显示速度"),this);
        showSpeed_->setToolTip(tr("按 TCP 速度着色：蓝色较慢，红色较快，灰色为未知，≈ 表示同次轮询读数"));
        actions->addWidget(showSpeed_);
        connect(showSpeed_, &QCheckBox::toggled, this, [this] { if (!record_.isEmpty()) displayRecord(); });
        actions->addStretch();
        layout->addLayout(actions);
        status_ = new QLabel(tr("请选择正在运行的虚拟工作站。"), this);
        status_->setWordWrap(true);
        layout->addWidget(status_);
        connect(connectStation, &QPushButton::clicked, this, [this] { listStations(); });
        connect(read_, &QPushButton::clicked, this, [this] { toggleCapture(); });
        connect(preview_, &QPushButton::clicked, this, [this] {
            QFile file(frames_);
            if (!file.open(QIODevice::ReadOnly)) { status_->setText(file.errorString()); return; }
            auto track = capture_preview::read(file);
            if (track.points.isEmpty()) { status_->setText(tr("本次采集没有可显示的 XYZ 位置。")); return; }
            publishTrack(track,frames_);
        });
        connect(export_, &QPushButton::clicked, this, [this] { exportCsv(); });
        connect(exportPdf_, &QPushButton::clicked, this, [this] { exportSpeedPdf(); });
        connect(mapping_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
            index_->setMaximum(mapping_->currentData().toString() == "go" ? 65535 : 10);
        });
        const auto updateSource = [this] {
            const auto source = protocol_->currentData().toString();
            const bool r891 = source == "udp" || source == "tcp";
            for (auto* widget : QList<QWidget*>{bind_, peer_, port_, endian_, fastClock_, mapping_, index_, scale_})
                widget->setEnabled(r891);
            sync_->setEnabled(!r891);
            group_->setMaximum(r891 ? 8 : 1);
        };
        connect(protocol_, qOverload<int>(&QComboBox::currentIndexChanged), this, updateSource);
        updateSource();
        settings_ = settings;
        connectStation_ = connectStation;
    }

protected:
    void done(int result) override
    {
        if (capture_ && capture_->state() != QProcess::NotRunning) {
            finishCapture();
            return;
        }
        QDialog::done(result);
    }

private:
    QString executable() const
    {
        return QDir(QCoreApplication::applicationDirPath()).filePath("RoboguideCaptureBridge.exe");
    }

    QProcess* start(const QStringList& args)
    {
        auto* process = new QProcess(this);
        connect(process, &QProcess::errorOccurred, this, [this, process](QProcess::ProcessError error) {
            if (error == QProcess::FailedToStart) {
                status_->setText(tr("无法启动采集桥接程序：%1").arg(process->errorString()));
                if (capture_ == process) resetCaptureControls();
                process->deleteLater();
            }
        });
        process->start(executable(), args);
        return process;
    }

    void listStations()
    {
        auto* process = start({"list"});
        connect(process, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
                [this, process](int code, QProcess::ExitStatus exit) {
            const auto data = process->readAllStandardOutput();
            const auto error = QString::fromUtf8(process->readAllStandardError()).trimmed();
            process->deleteLater();
            const auto list = QJsonDocument::fromJson(data);
            if (code != 0 || exit != QProcess::NormalExit || !list.isArray()) {
                status_->setText(tr("工作站枚举失败：%1").arg(error));
                return;
            }
            if (list.array().isEmpty()) {
                status_->setText(tr("没有发现正在运行的 ROBOGUIDE 工作站。"));
                return;
            }
            QDialog selector(this);
            selector.setObjectName("RoboguideStationSelector");
            selector.setWindowTitle(tr("选择已打开的 ROBOGUIDE 工作站"));
            auto* layout = new QVBoxLayout(&selector);
            auto* stations = new QComboBox(&selector);
            for (const auto& entry : list.array()) {
                const auto station = entry.toObject();
                stations->addItem(QString("%1 | C%2 | PID %3 | %4").arg(station.value("name").toString())
                    .arg(station.value("controller").toInt()).arg(station.value("rg_pid").toInt())
                    .arg(station.value("frw").toString()), station);
            }
            layout->addWidget(stations);
            auto* choose = new QPushButton(tr("选择工作站"), &selector);
            layout->addWidget(choose);
            connect(choose, &QPushButton::clicked, &selector, &QDialog::accept);
            if (selector.exec() != QDialog::Accepted) return;
            station_ = stations->currentData().value<QJsonObject>();
            stationLabel_->setText(stations->currentText());
            status_->setText(tr("已选择工作站。开始读取后等待控制器发包。"));
        });
    }

    void toggleCapture()
    {
        if (capture_) {
            finishCapture();
            return;
        }
        const auto protocol = protocol_->currentData().toString();
        const bool controller = protocol == "controller" || protocol == "controller-rpc";
        if (station_.isEmpty()) {
            status_->setText(tr("请选择正在运行的工作站。"));
            return;
        }
        if (!controller && scale_->text().trimmed().isEmpty()) {
            status_->setText(tr("请填写控制器实际配置的 J694 标定范围。"));
            return;
        }
        const QString base = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/RoboguideCapture";
        if (!QDir().mkpath(base)) {
            status_->setText(tr("无法创建采集目录。"));
            return;
        }
        QTemporaryDir run(base + "/session-XXXXXX");
        if (!run.isValid()) {
            status_->setText(tr("无法创建采集会话。"));
            return;
        }
        run.setAutoRemove(false);
        const auto output = run.filePath("capture");
        setProperty("roboguideCaptureDirectory", output);
        stopFile_ = run.filePath("stop");
        QStringList args{"capture", "--frw", station_.value("frw").toString(),
            "--pid", QString::number(station_.value("rg_pid").toInt()),
            "--controller", QString::number(station_.value("controller").toInt()),
            "--group", QString::number(group_->value()), "--protocol", protocol,
            "--output", output, "--stop-file", stopFile_};
        if (!controller) {
            args << "--port" << QString::number(port_->value())
                 << "--bind" << bind_->text().trimmed() << "--peer" << peer_->text().trimmed()
                 << "--endian" << endian_->currentData().toString() << "--j694-scale" << scale_->text().trimmed();
            if (fastClock_->isChecked()) args << "--r891-fast-clock";
            const auto mode = mapping_->currentData().toString();
            if (mode == "go") args << "--j694-go" << QString::number(index_->value());
            else args << "--j694-var-slot" << QString::number(index_->value()) << "--j694-var-type" << mode;
        }
        frames_.clear();
        preview_->setEnabled(false);
        alignExport_->setChecked(false);
        alignExport_->setEnabled(false);
        if (controller) args << "--stream-pose";
        pendingPose_.clear();
        latestPose_ = {};
        capture_ = start(args);
        if (controller) connect(capture_, &QProcess::readyReadStandardOutput, this, [this] {
            pendingPose_ += capture_->readAllStandardOutput();
            const auto end = pendingPose_.lastIndexOf('\n');
            if (end < 0) return;
            const auto begin = end ? pendingPose_.lastIndexOf('\n', end - 1) + 1 : 0;
            const auto pose = QJsonDocument::fromJson(pendingPose_.mid(begin, end - begin)).object();
            pendingPose_.remove(0, end + 1);
            if (pose.contains("j1")) latestPose_ = pose;
        });
        read_->setText(tr("停止读取"));
        settings_->setEnabled(false);
        connectStation_->setEnabled(false);
        export_->setEnabled(false);
        exportPdf_->setEnabled(false);
        status_->setText(controller ? tr("正在读取控制器实时数据。")
            : tr("正在监听端口 %1，等待 R891 / J694 输出。").arg(port_->value()));
        connect(capture_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
                [this, output, controller](int code, QProcess::ExitStatus exit) {
            const auto error = QString::fromUtf8(capture_->readAllStandardError()).trimmed();
            capture_->deleteLater();
            resetCaptureControls();
            QFile file(output + "/session.json");
            if (!file.open(QIODevice::ReadOnly) || exit != QProcess::NormalExit) {
                status_->setText(tr("采集失败：%1").arg(error));
                return;
            }
            const auto report = QJsonDocument::fromJson(file.readAll()).object();
            const auto taskTiming = capture_preview::taskTimingFromSession(report);
            const auto frames = report.value("frames").toDouble();
            const auto speed = report.value("j694_samples").toDouble();
            const QFileInfo captured(output + "/frames.jsonl");
            if (frames > 0 && captured.isFile() && captured.size() > 0) {
                frames_ = captured.filePath();
                captureStationDir_ = QFileInfo(station_.value("frw").toString()).absolutePath();
                alignExport_->setEnabled(controller && report.value("source").toString() != "fanuc_roboguide_simulation_step");
                export_->setEnabled(true);
                pdfCsv_.clear();
                exportPdf_->setEnabled(true);
                preview_->setEnabled(true);
                QFile samples(frames_);
                if (samples.open(QIODevice::ReadOnly)) {
                    const auto track = capture_preview::read(samples, taskTiming);
                    if (!track.points.isEmpty()) publishTrack(track,frames_);
                }
            }
            if (controller) {
                const bool sdk = report.value("source").toString() == "fanuc_roboguide_simulation_step";
                status_->setText((sdk ? tr("%1。共 %2 个样本，%3 个位置变化样本，%4 个仿真步差分速度样本。\n%5\n%6")
                                     : tr("%1。共 %2 个样本，%3 个位置变化样本，%4 个时间戳稳定的非零速度样本。\n%5\n%6"))
                    .arg(report.value("ready").toBool() ? tr("实时读取完成") : tr("实时数据不完整"))
                    .arg(frames, 0, 'f', 0).arg(report.value("changed_position_samples").toDouble(), 0, 'f', 0)
                    .arg(report.value(sdk ? "controller_actual_speed_samples" : "controller_speed_nonzero_samples").toDouble(), 0, 'f', 0)
                    .arg(report.value("capture_error").toString(), output));
                return;
            }
            status_->setText(tr("%1。收到 %2 帧，含 %3 个 J694 样本，归档 %4 次运行。\n%5")
                .arg(code == 0 ? tr("读取完成") : tr("通道不全或采集有错误"))
                .arg(frames, 0, 'f', 0).arg(speed, 0, 'f', 0)
                .arg(report.value("archived_runs").toInt()).arg(output));
        });
    }

    void publishTrack(const capture_preview::Track& track, const QString& path)
    {
        QString& id = captureIds_[QFileInfo(path).absoluteFilePath()];
        if (id.isEmpty()) id = QUuid::createUuid().toString(QUuid::WithoutBraces);
        const QFileInfo source(path);
        const QString name = source.suffix() == "jsonl" ? source.dir().dirName() : source.fileName();
        QJsonArray points;
        for (const auto& sample : track.points) {
            QJsonObject point{{"position_m",QJsonArray{sample.xyz[0]/1000,sample.xyz[1]/1000,sample.xyz[2]/1000}},
                {"quaternion_xyzw",QJsonArray{0,0,0,1}}, {"spray_enabled",false}};
            if (std::isfinite(sample.time)) point["capture_time_from_task_start_s"] = sample.time;
            if (std::isfinite(sample.speed)) point["capture_speed_mm_s"] = sample.speed;
            if (sample.samePoll) point["capture_speed_same_poll"] = true;
            points.append(point);
        }
        record_ = QJsonObject{{"library_id",id},{"display_name",name},{"source_file",path},
            {"frame",track.controllerWorld ? "fanuc_world" : "world"},{"format","capture"},{"points",points},
            {"capture_source",track.synchronous ? "controller_sdk_simulation_step" : "controller_rpc_cartesian_samples"},{"capture_frame_count",track.sourceFrames},
            {"capture_task_frame_count",track.taskFrames},{"capture_stationary_count",track.stationary},
            {"capture_stationary_time_s",track.stationaryTime},
            {"capture_display_point_count",track.points.size()},
            {"capture_speed_sample_count",track.speeds},{"capture_max_speed_mm_s",track.maximumSpeed},
            {"capture_reference_max_speed_mm_s",track.maximumReferenceSpeed},
            {"capture_speed_outlier_count",track.speedOutliers},
            {"capture_task_duration_s",track.taskDuration},
            {"capture_task_coverage_complete",track.taskCoverageComplete},
            {"capture_first_task_time_s",track.firstTaskTime},{"capture_last_task_time_s",track.lastTaskTime},
            {"capture_speed_method",track.synchronous ? "controller_position_difference_over_simulation_step" : "controller_position_difference_over_cart_refresh_timestamps"},
            {"capture_speed_time_basis",track.synchronous ? "SimulationTime_ms" : "FAST_CLOCK cart.Refresh interval midpoint"}};
        displayRecord();
    }

    void displayRecord()
    {
        auto* host = dynamic_cast<robot_qt_viewer::CaptureTrajectoryHost*>(parentWidget()->window());
        record_["capture_show_speed"] = showSpeed_->isChecked();
        QString error;
        if (!host || !host->displayCaptureTrajectory(record_,error)) {
            status_->setText(tr("无法在主视图显示轨迹。%1").arg(error));
            return;
        }
        const auto duration = record_.value("capture_task_duration_s");
        status_->setText(tr("主视图：%1，任务总时间 %2 秒，覆盖 %3，采集 %4 帧，任务内 %5 帧，重复/静止 %6（%7 秒），实际绘制 %8 点，含速度 %9，超限 %10")
            .arg(record_.value("display_name").toString())
            .arg(duration.isDouble() ? QString::number(duration.toDouble(), 'f', 3) : tr("未对齐"))
            .arg(record_.value("capture_task_coverage_complete").toBool() ? tr("完整") : tr("采集窗口有截断"))
            .arg(record_.value("capture_frame_count").toInt())
            .arg(record_.value("capture_task_frame_count").toInt())
            .arg(record_.value("capture_stationary_count").toInt())
            .arg(record_.value("capture_stationary_time_s").toDouble(), 0, 'f', 3)
            .arg(record_.value("capture_display_point_count").toInt())
            .arg(record_.value("capture_speed_sample_count").toInt())
            .arg(record_.value("capture_speed_outlier_count").toInt()));
    }

    void followLatestFrame()
    {
        if (latestPose_.isEmpty() || latestPose_ == lastShown_) return;
        lastShown_ = latestPose_;
        auto* host = dynamic_cast<robot_qt_viewer::CaptureTrajectoryHost*>(parentWidget()->window());
        QString error;
        if (!host || !host->followControllerPosition(lastShown_, error)) {
            sync_->setChecked(false);
            status_->setText(tr("运动同步已停止。%1").arg(error));
        }
    }

    void finishCapture()
    {
        QFile stop(stopFile_);
        if (!stop.open(QIODevice::WriteOnly)) {
            status_->setText(tr("无法通知采集程序停止：%1").arg(stop.errorString()));
            return;
        }
        read_->setEnabled(false);
        status_->setText(tr("正在结束读取并写入采集报告。"));
    }

    void resetCaptureControls()
    {
        capture_ = nullptr;
        sync_->setChecked(false);
        settings_->setEnabled(true);
        connectStation_->setEnabled(true);
        read_->setText(tr("数据读取"));
        read_->setEnabled(true);
        export_->setEnabled(!frames_.isEmpty());
        exportPdf_->setEnabled(!frames_.isEmpty() || !pdfCsv_.isEmpty());
    }

    void exportSpeedPdf()
    {
        const bool fromCsv = !pdfCsv_.isEmpty();
        const auto input = fromCsv ? pdfCsv_ : frames_;
        const auto destination = QFileDialog::getSaveFileName(this, tr("导出 ROBOGUIDE 速度 PDF"),
            QDir::home().filePath("roboguide_speed.pdf"), tr("PDF 文件 (*.pdf)"));
        if (destination.isEmpty()) return;
        auto* process = start({"export-pdf", fromCsv ? "--csv" : "--frames", input,
                               "--output", destination});
        connect(process, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
                [this, process, destination](int code, QProcess::ExitStatus exit) {
            status_->setText(code == 0 && exit == QProcess::NormalExit ? tr("已导出 %1").arg(destination)
                : tr("PDF 导出失败：%1").arg(QString::fromUtf8(process->readAllStandardError()).trimmed()));
            process->deleteLater();
        });
    }

    void exportCsv()
    {
        QStringList args{"export", "--frames", frames_};
        if (alignExport_->isChecked()) {
            const QDir station(captureStationDir_);
            const auto trace = QFileDialog::getOpenFileName(this, tr("选择本次运行的 TCPTrace"),
                station.filePath("TCPTrace"), tr("TCPTrace (*.bin)"));
            if (trace.isEmpty()) return;
            const QString key = QFileInfo(trace).completeBaseName();
            const auto task = QFileDialog::getOpenFileName(this, tr("选择对应的 PGTrace"),
                station.filePath("PGTrace"), tr("PGTrace (%1TSKTRC*.pgx)").arg(key));
            if (task.isEmpty()) return;
            args << "--bin" << trace << "--pgx" << task;
        }
        const auto destination = QFileDialog::getSaveFileName(this, tr("导出 ROBOGUIDE 数据"),
            QDir::home().filePath("roboguide_capture.csv"), tr("CSV 文件 (*.csv)"));
        if (destination.isEmpty()) return;
        args << "--output" << destination;
        auto* process = start(args);
        connect(process, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
                [this, process, destination](int code, QProcess::ExitStatus exit) {
            status_->setText(code == 0 && exit == QProcess::NormalExit ? tr("已导出 %1").arg(destination)
                : tr("导出失败：%1").arg(QString::fromUtf8(process->readAllStandardError()).trimmed()));
            process->deleteLater();
        });
    }

    QLabel* stationLabel_{};
    QLabel* status_{};
    QGroupBox* settings_{};
    QLineEdit* bind_{};
    QLineEdit* peer_{};
    QLineEdit* scale_{};
    QSpinBox* port_{};
    QSpinBox* group_{};
    QSpinBox* index_{};
    QComboBox* protocol_{};
    QComboBox* endian_{};
    QCheckBox* fastClock_{};
    QCheckBox* alignExport_{};
    QCheckBox* showSpeed_{};
    QHash<QString,QString> captureIds_;
    QJsonObject record_;
    QComboBox* mapping_{};
    QPushButton* read_{};
    QPushButton* export_{};
    QPushButton* exportPdf_{};
    QPushButton* preview_{};
    QPushButton* connectStation_{};
    QPushButton* sync_{};
    QTimer syncTimer_;
    QByteArray pendingPose_;
    QJsonObject latestPose_, lastShown_;
    bool syncStartedCapture_ = false;
    QProcess* capture_{};
    QJsonObject station_;
    QString stopFile_;
    QString frames_;
    QString pdfCsv_;
    QString captureStationDir_;
};
}

void showRoboguideCommunicationDialog(QWidget* parent)
{
    const auto dialogs = parent->findChildren<QDialog*>("RoboguideCommunicationDialog", Qt::FindDirectChildrenOnly);
    auto* dialog = dialogs.isEmpty() ? new CommunicationDialog(parent) : dialogs.front();
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
}
