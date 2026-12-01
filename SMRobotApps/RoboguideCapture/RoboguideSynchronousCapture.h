#pragma once

// Included inside the bridge's anonymous namespace, after its archive helpers.
std::optional<double> simulationCartesianSpeed(const QJsonObject& previous, double previousMs,
                                               const QJsonObject& current, double currentMs)
{
    const double seconds = (currentMs - previousMs) / 1000.0;
    if (!(seconds > 0.0) || !std::isfinite(seconds)) return {};
    const double distance = std::hypot(current.value("x").toDouble() - previous.value("x").toDouble(),
                                       current.value("y").toDouble() - previous.value("y").toDouble(),
                                       current.value("z").toDouble() - previous.value("z").toDouble());
    return std::isfinite(distance) ? std::optional<double>(distance / seconds) : std::nullopt;
}

struct SdkCaptureLease {
    HANDLE handle = INVALID_HANDLE_VALUE;
    OVERLAPPED overlap{};
    QUrl ownerUrl;
    QByteArray ownerToken;
    QString remoteLease;
    QJsonValue ownerCall(QJsonObject payload)
    {
        QNetworkAccessManager manager;
        QNetworkRequest request(ownerUrl);
        request.setHeader(QNetworkRequest::ContentTypeHeader, "application/json");
        request.setRawHeader("Authorization", "Bearer " + ownerToken);
        auto* reply = manager.post(request, QJsonDocument(payload).toJson(QJsonDocument::Compact));
        QEventLoop loop; QTimer timeout; timeout.setSingleShot(true);
        QObject::connect(reply, &QNetworkReply::finished, &loop, &QEventLoop::quit);
        QObject::connect(&timeout, &QTimer::timeout, &loop, &QEventLoop::quit);
        timeout.start(5000); loop.exec();
        if (!reply->isFinished()) { reply->abort(); fail("Station owner lease request timed out"); }
        if (reply->error() != QNetworkReply::NoError) fail("Station owner lease transport failed");
        const auto result = QJsonDocument::fromJson(reply->readAll()).object();
        if (!result.value("ok").toBool()) fail(result.value("error").toString());
        return result.value("value");
    }
    explicit SdkCaptureLease(const QString& path, const QString& appDirectory)
    {
        handle = CreateFileW(reinterpret_cast<LPCWSTR>(path.utf16()), GENERIC_READ | GENERIC_WRITE,
                             FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (handle == INVALID_HANDLE_VALUE) fail("Cannot open SDK session lock");
        if (!LockFileEx(handle, LOCKFILE_EXCLUSIVE_LOCK | LOCKFILE_FAIL_IMMEDIATELY, 0, 1, 0, &overlap)) {
            CloseHandle(handle); handle = INVALID_HANDLE_VALUE;
            // The Agent's persistent station service owns the byte lock even
            // while idle. Borrow its authenticated lease instead of bypassing it.
            const QDir infoDir(QDir(appDirectory).filePath("tmp/station"));
            const auto processes = processNames();
            QJsonObject owner;
            for (const auto& file : infoDir.entryList({"*.json"}, QDir::Files)) {
                QFile candidate(infoDir.filePath(file));
                if (!candidate.open(QIODevice::ReadOnly)) continue;
                const auto info = QJsonDocument::fromJson(candidate.readAll()).object();
                const auto pid = quint32(info.value("pid").toDouble());
                const QUrl url(info.value("url").toString());
                if (processes.value(pid) != "python.exe" || url.scheme() != "http" ||
                    url.host() != "127.0.0.1" || url.port() <= 0 || !url.userInfo().isEmpty() ||
                    !url.query().isEmpty() || !url.fragment().isEmpty() ||
                    (!url.path().isEmpty() && url.path() != "/") || info.value("token").toString().isEmpty()) continue;
                if (!owner.isEmpty() && owner != info) fail("Multiple station owners found; SDK capture cannot select a lease");
                owner = info;
            }
            if (owner.isEmpty()) fail("Another capture or validation is using the ROBOGUIDE SDK");
            ownerUrl = QUrl(owner.value("url").toString()); ownerToken = owner.value("token").toString().toUtf8();
            remoteLease = ownerCall({{"op", "lease"}, {"client_pid", double(GetCurrentProcessId())}}).toString();
            if (remoteLease.isEmpty()) fail("Station owner returned an invalid capture lease");
        }
    }
    ~SdkCaptureLease() {
        if (!remoteLease.isEmpty()) { try { ownerCall({{"op", "release"}, {"lease", remoteLease}}); } catch (...) {} }
        if (handle != INVALID_HANDLE_VALUE) { UnlockFileEx(handle, 0, 1, 0, &overlap); CloseHandle(handle); }
    }
    SdkCaptureLease(const SdkCaptureLease&) = delete;
    SdkCaptureLease& operator=(const SdkCaptureLease&) = delete;
};

void touchCaptureFile(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate) || file.write("1") != 1)
        fail("Cannot update SDK capture heartbeat/stop file");
}

struct CaptureEndpoint {
    QDir directory;
    QString session;
};

CaptureEndpoint captureEndpoint(const QDir& root, const Station& station, const QHash<quint32, QString>& processes)
{
    const QDir directory(root.filePath(QString("capture-%1").arg(station.guidePid)));
    const auto registration = directory.filePath("endpoint.json");
    if (QFileInfo::exists(registration)) {
        const auto info = QJsonDocument::fromJson(readFile(registration)).object();
        const auto session = info.value("session").toString();
        if (info.value("pid").toDouble() != station.guidePid || session.isEmpty())
            fail("Invalid capture plugin registration for the selected ROBOGUIDE process");
        return {directory, session};
    }
    if (processes.value(station.guidePid) != "rgcore.exe" || processes.values().count("rgcore.exe") != 1)
        fail(QStringLiteral("请保存并重新打开所选 ROBOGUIDE 实例（PID %1）以加载定向采集插件，其他工作站可以保持打开。").arg(station.guidePid));
    return {root, {}}; // A single older instance still supports the legacy handshake.
}

bool isCaptureReply(const QJsonObject& result, const QString& id, const CaptureEndpoint& endpoint, const Station& station)
{
    if (result.value("id").toString() != id) return false;
    if (!endpoint.session.isEmpty() && (result.value("session").toString() != endpoint.session ||
            result.value("pid").toDouble() != station.guidePid))
        fail("Capture reply does not belong to the selected ROBOGUIDE process");
    if (!result.value("ok").toBool()) fail(result.value("error").toString());
    const auto actual = QFileInfo(result.value("workcell").toString()).canonicalFilePath();
    if (actual.isEmpty() || actual.compare(station.frw, Qt::CaseInsensitive) != 0)
        fail("The SDK plugin is attached to a different workcell");
    return true;
}

QJsonObject sdkCaptureRequest(const CaptureEndpoint& endpoint, const Station& station, QJsonObject request)
{
    const auto id = QUuid::createUuid().toString(QUuid::WithoutBraces);
    request.insert("id", id);
    if (!endpoint.session.isEmpty()) {
        request.insert("pid", double(station.guidePid));
        request.insert("frw", station.frw);
        request.insert("session", endpoint.session);
    }
    jsonFile(endpoint.directory.filePath("repair_request.json"), request);
    QElapsedTimer timeout; timeout.start();
    while (timeout.elapsed() < 20000) {
        QFile response(endpoint.directory.filePath("repair_response.json"));
        if (response.open(QIODevice::ReadOnly)) {
            const auto data = response.readAll();
            response.close(); // The plugin atomically replaces this file on Windows.
            const auto result = QJsonDocument::fromJson(data).object();
            if (isCaptureReply(result, id, endpoint, station)) return result;
        }
        Sleep(25);
    }
    fail(QStringLiteral("所选 ROBOGUIDE 实例（PID %1）未响应采集请求，请确认该工作站已加载采集插件。").arg(station.guidePid));
}

struct SdkCaptureStop {
    QDir job;
    bool armed = false;
    ~SdkCaptureStop()
    {
        if (!armed) return;
        try {
            touchCaptureFile(job.filePath("STOP"));
            QElapsedTimer timer; timer.start();
            while (!QFileInfo::exists(job.filePath("sdk-complete.json")) && timer.elapsed() < 3000) Sleep(25);
        } catch (...) {}
    }
};

int captureSynchronousController(const Station& station, const Options& options, const QString& outputPath)
{
    if (options.group != 1) fail("Synchronous SDK capture requires motion group 1");
    const QDir settingsRoot(qEnvironmentVariable("PROGRAMDATA") + "/FANUC/QuickPlacement");
    const auto config = QJsonDocument::fromJson(readFile(settingsRoot.filePath("settings.json"))).object();
    const QDir channel(config.value("repairChannelDirectory").toString());
    const QDir transport(config.value("transportDirectory").toString());
    const QDir jobs(config.value("repairJobsDirectory").toString());
    if (config.value("repairChannelDirectory").toString().isEmpty() || config.value("transportDirectory").toString().isEmpty() ||
        config.value("repairJobsDirectory").toString().isEmpty() || !channel.exists() || !transport.exists() || !jobs.exists())
        fail("Synchronous capture requires the installed ROBOGUIDE SDK bridge and configured job directories");
    SdkCaptureLease lease(transport.filePath("session.lock"), config.value("appDirectory").toString());
    const auto endpoint = captureEndpoint(channel, station, processNames());
    const auto info = sdkCaptureRequest(endpoint, station, {{"op", "inspect"}});
    if (info.value("state").toString() != "NotRunning")
        fail("Start data capture before running the ROBOGUIDE program");
    const QFileInfo output(outputPath);
    if (output.exists() || !QDir().mkpath(output.absolutePath()) || !QDir(output.absolutePath()).mkdir(output.fileName()))
        fail("Cannot create new capture directory: " + output.absoluteFilePath());
    const QDir directory(output.absoluteFilePath());
    const auto jobName = "capture-" + QUuid::createUuid().toString(QUuid::WithoutBraces);
    if (!QDir().mkpath(jobs.filePath(jobName))) fail("Cannot create SDK capture job");
    SdkCaptureStop stop{QDir(jobs.filePath(jobName))};
    jsonFile(stop.job.filePath("managed_workcell.json"), {{"path", station.frw}, {"mode", "existing"}, {"rg_pid", double(station.guidePid)}});
    touchCaptureFile(stop.job.filePath("heartbeat"));
    stop.armed = true;
    sdkCaptureRequest(endpoint, station, {{"op", "worker"}, {"job", stop.job.path()}, {"name", "rg_capture_arm"}, {"file", options.startProgram}});
    QFile input(stop.job.filePath("sdk-frames.jsonl")), file(directory.filePath("frames.jsonl"));
    if (!input.open(QIODevice::ReadOnly) || !file.open(QIODevice::WriteOnly | QIODevice::NewOnly))
        fail("Cannot open synchronous capture stream");
    ConsoleHandler handler;
    QElapsedTimer elapsed; elapsed.start();
    QByteArray pending;
    QJsonObject previous;
    double previousMs = 0, originMs = 0, previousFast = 0;
    double motionSim = 0, motionFast = 0, maxSpeed = 0;
    quint64 frames = 0, changed = 0, speedSamples = 0, clockMismatches = 0;
    QString captureError;
    qint64 heartbeatAt = 0;
    bool stopping = false;
    qint64 stopAt = 0;
    for (;;) {
        const auto now = elapsed.elapsed();
        if (!stopping && (interrupted.load() || now >= options.durationMs ||
                         (!options.stopFile.isEmpty() && QFileInfo::exists(options.stopFile)))) {
            touchCaptureFile(stop.job.filePath("STOP")); stopping = true; stopAt = now;
        }
        if (!stopping && now >= heartbeatAt) {
            touchCaptureFile(stop.job.filePath("heartbeat")); heartbeatAt = now + 500;
        }
        pending += input.readAll();
        int end;
        while ((end = pending.indexOf('\n')) >= 0) {
            const auto line = pending.left(end); pending.remove(0, end + 1);
            QJsonParseError error;
            auto frame = QJsonDocument::fromJson(line, &error).object();
            const double ms = frame.value("simulation_time_ms").toDouble(-1);
            const double fast = frame.value("fast_clock_raw").toDouble();
            const auto position = frame.value("position").toObject();
            if (error.error != QJsonParseError::NoError || ms < 0 || position.isEmpty())
                fail("Invalid synchronous SDK pose record");
            if (!frames) originMs = ms;
            else {
                const auto speed = simulationCartesianSpeed(previous, previousMs, position, ms);
                if (!speed) fail("Invalid simulation interval in synchronous capture");
                frame.insert("controller_actual_speed_mm_s", *speed);
                frame.insert("sample_interval_ms", ms - previousMs);
                const double fastMs = double(quint32(qint64(fast)) - quint32(qint64(previousFast))) * 2.0;
                frame.insert("fast_clock_interval_ms", fastMs);
                if (std::abs(fastMs - (ms - previousMs)) > .001) ++clockMismatches;
                ++speedSamples; maxSpeed = std::max(maxSpeed, *speed);
                if (*speed * (ms - previousMs) / 1000 > .001) {
                    ++changed; motionSim += (ms - previousMs) / 1000; motionFast += fastMs / 1000;
                }
            }
            previous = position; previousMs = ms; previousFast = fast;
            frame.insert("record", double(frames++)); frame.insert("group", options.group);
            frame.insert("receive_monotonic_ns", double(elapsed.nsecsElapsed()));
            frame.insert("controller_pose_time_from_capture_start_s", (ms - originMs) / 1000.0);
            frame.insert("controller_pose_clock_source", "SimulationTime_ms in ISimulationListener.OnSimulationStep");
            put(file, QJsonDocument(frame).toJson(QJsonDocument::Compact) + '\n');
            if (options.streamPose) {
                const auto pose = QJsonDocument(position).toJson(QJsonDocument::Compact) + '\n';
                if (std::fwrite(pose.constData(), 1, pose.size(), stdout) != size_t(pose.size()) || std::fflush(stdout))
                    fail("Could not stream SDK controller pose");
            }
        }
        if (!file.flush()) fail(file.errorString());
        if (QFileInfo::exists(stop.job.filePath("sdk-complete.json"))) {
            // Close receipt is published only after the producer flushes.
            if (input.pos() < input.size()) continue;
            QJsonParseError parseError;
            const auto document = QJsonDocument::fromJson(readFile(stop.job.filePath("sdk-complete.json")), &parseError);
            const auto receipt = document.object();
            if (parseError.error != QJsonParseError::NoError || !document.isObject() || !receipt.value("ok").isBool() ||
                !receipt.value("samples").isDouble() || receipt.value("samples").toDouble() != double(frames))
                captureError = "Invalid SDK completion receipt or sample count mismatch";
            else if (!receipt.value("ok").toBool())
                captureError = receipt.value("error").toString("SDK capture failed");
            break;
        }
        if (stopping && now - stopAt > 5000) { captureError = "SDK listener did not detach after stop"; break; }
        Sleep(8);
    }
    if (!pending.trimmed().isEmpty()) captureError = "Incomplete SDK record at capture end";
    const bool ready = changed > 0 && speedSamples > 0 && captureError.isEmpty();
    QJsonObject report{{"station", station.json()}, {"source", "fanuc_roboguide_simulation_step"},
        {"group", options.group}, {"frames", double(frames)}, {"changed_position_samples", double(changed)},
        {"controller_actual_speed_samples", double(speedSamples)}, {"speed_source", "cartesian_position_difference"},
        {"clock_source", "SimulationTime_ms"}, {"clock_tick_seconds", .001},
        {"pose_time_basis", "synchronous_simulation_step"}, {"cartesian_reference", "world_active_tool"},
        {"motion_simulation_s", motionSim}, {"motion_fast_clock_s", motionFast},
        {"clock_mismatch_intervals", double(clockMismatches)}, {"maximum_speed_mm_s", maxSpeed},
        {"sdk_job", stop.job.path()}, {"capture_error", captureError}, {"ready", ready},
        {"archived_runs", 0}, {"archive_errors", QJsonObject{}}};
    jsonFile(directory.filePath("session.json"), report);
    std::cout << QJsonDocument(report).toJson(QJsonDocument::Compact).constData() << '\n';
    return ready ? 0 : 1;
}
