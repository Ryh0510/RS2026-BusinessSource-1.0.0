#include <memory>
#include <QCommandLineParser>
#include <QCoreApplication>
#include <QGuiApplication>
#include "RoboguideSpeedPdf.h"
#include <QCryptographicHash>
#include <QDir>
#include <QDirIterator>
#include <QElapsedTimer>
#include <cstdio>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkDatagram>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QEventLoop>
#include <QSaveFile>
#include <QSettings>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTimer>
#include <QUdpSocket>
#include <QXmlStreamReader>
#include <QtEndian>
#include <QDateTime>
#include <QRegularExpression>
#include <QSet>
#include <QUuid>

#define NOMINMAX
#include <windows.h>
#include <tlhelp32.h>
#include "RoboguideControllerLive.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <future>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>

namespace {

[[noreturn]] void fail(const QString& message)
{
    throw std::runtime_error(message.toUtf8().constData());
}

void put(QIODevice& device, const QByteArray& data)
{
    if (device.write(data) != data.size())
        fail(device.errorString());
}

void jsonFile(const QString& path, const QJsonObject& object)
{
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly))
        fail(file.errorString());
    put(file, QJsonDocument(object).toJson());
    if (!file.commit())
        fail(file.errorString());
}

QByteArray readFile(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
        fail(path + QStringLiteral(": ") + file.errorString());
    const auto data = file.readAll();
    if (file.error() != QFileDevice::NoError)
        fail(file.errorString());
    return data;
}

template<class UInt> UInt integer(const QByteArray& data, int offset, bool little = true)
{
    return little ? qFromLittleEndian<UInt>(data.constData() + offset)
                  : qFromBigEndian<UInt>(data.constData() + offset);
}

float real32(const QByteArray& data, int offset, bool little = true)
{
    const quint32 bits = integer<quint32>(data, offset, little);
    float value;
    static_assert(sizeof(value) == sizeof(bits));
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

struct Station {
    QString frw;
    QString name;
    quint32 guidePid;
    quint32 robotPid;
    int controller;
    QString rpc;

    QJsonObject json() const
    {
        return {{"frw", frw}, {"name", name}, {"rg_pid", double(guidePid)},
                {"robot_pid", double(robotPid)}, {"controller", controller}, {"rpc_endpoint", rpc}};
    }
};

QHash<quint32, QString> processNames()
{
    const HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    if (snapshot == INVALID_HANDLE_VALUE)
        fail("Cannot enumerate Windows processes");
    PROCESSENTRY32W entry{};
    entry.dwSize = sizeof(entry);
    QHash<quint32, QString> result;
    if (Process32FirstW(snapshot, &entry)) {
        do {
            auto name = QString::fromWCharArray(entry.szExeFile).toLower();
            // COM may launch FRVirtual through its DOS 8.3 alias. Resolve the
            // actual image instead of accepting ambiguous executable prefixes.
            const HANDLE process = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, entry.th32ProcessID);
            if(process) {
                wchar_t imagePath[32768]; DWORD length = 32768;
                if(QueryFullProcessImageNameW(process, 0, imagePath, &length)) {
                    wchar_t longPath[32768];
                    const DWORD expanded = GetLongPathNameW(imagePath, longPath, 32768);
                    const auto path = expanded > 0 && expanded < 32768
                        ? QString::fromWCharArray(longPath, int(expanded))
                        : QString::fromWCharArray(imagePath, int(length));
                    name = QFileInfo(path).fileName().toLower();
                }
                CloseHandle(process);
            }
            result.insert(entry.th32ProcessID, name);
        } while (Process32NextW(snapshot, &entry));
    }
    CloseHandle(snapshot);
    return result;
}

QList<Station> discover(QStringList candidates, const QHash<quint32, QString>& processes)
{
    QList<Station> result;
    QSet<QString> visited;
    const QRegularExpression controllerName("^Robot_(\\d+)$", QRegularExpression::CaseInsensitiveOption);
    for (const auto& candidate : candidates) {
        const QFileInfo frw(candidate);
        const auto path = frw.canonicalFilePath();
        if (path.isEmpty() || visited.contains(path.toCaseFolded()))
            continue;
        visited.insert(path.toCaseFolded());
        QFile xmlFile(path);
        if (!xmlFile.open(QIODevice::ReadOnly))
            continue;
        QXmlStreamReader xml(&xmlFile);
        if (!xml.readNextStartElement() || xml.name() != QStringLiteral("WorkCell"))
            continue;
        auto name = xml.attributes().value(QStringLiteral("Name")).toString();
        if (name.isEmpty())
            name = frw.completeBaseName();
        const auto directory = frw.absoluteDir();
        for (const auto& folder : directory.entryList({"Robot_*"}, QDir::Dirs | QDir::NoDotAndDotDot)) {
            const auto match = controllerName.match(folder);
            QFile services(directory.filePath(folder + "/services.txt"));
            if (!match.hasMatch() || !services.open(QIODevice::ReadOnly))
                continue;
            QHash<QByteArray, QByteArray> fields;
            for (const auto& line : services.readAll().split('\n')) {
                const auto colon = line.indexOf(':');
                if (colon > 0)
                    fields.insert(line.left(colon).trimmed(), line.mid(colon + 1).trimmed());
            }
            const auto guide = fields.value("ROBOGUIDE (pid)").toUInt();
            const auto robot = fields.value("Virtual Robot (pid)").toUInt();
            if (processes.value(guide) == "rgcore.exe" && processes.value(robot) == "frvirtual.exe")
                result.push_back({path, name, guide, robot, match.captured(1).toInt(),
                                  QString::fromLatin1(fields.value("Robot Server HostName"))});
        }
    }
    return result;
}

QStringList workcellPaths(const QCommandLineParser& cli)
{
    QStringList paths;
    const QString registry = "HKEY_CURRENT_USER\\Software\\VB and VBA Program Settings\\RGCore\\RecentWorkcell";
    for (const auto format : {QSettings::Registry32Format, QSettings::Registry64Format}) {
        QSettings recent(registry, format);
        for (const auto& key : recent.childKeys()) {
            const auto value = recent.value(key).toString();
            if (key.startsWith("File", Qt::CaseInsensitive) && value.endsWith(".frw", Qt::CaseInsensitive))
                paths.push_back(value);
        }
    }
    if (cli.isSet("frw"))
        paths.push_back(cli.value("frw"));
    for (const auto& root : cli.values("root")) {
        QDirIterator iterator(root, {"*.frw"}, QDir::Files, QDirIterator::Subdirectories);
        while (iterator.hasNext())
            paths.push_back(iterator.next());
    }
    return paths;
}

Station selectStation(QList<Station> stations, const QCommandLineParser& cli)
{
    const auto selected = QFileInfo(cli.value("frw")).canonicalFilePath();
    for (auto it = stations.begin(); it != stations.end();) {
        if ((cli.isSet("frw") && selected.compare(it->frw, Qt::CaseInsensitive) != 0) ||
            (cli.isSet("pid") && cli.value("pid").toUInt() != it->guidePid) ||
            (cli.isSet("controller") && cli.value("controller").toInt() != it->controller))
            it = stations.erase(it);
        else
            ++it;
    }
    if (stations.isEmpty())
        fail("No matching active ROBOGUIDE controller");
    if (stations.size() == 1)
        return stations.front();
    for (int i = 0; i < stations.size(); ++i) {
        const auto& station = stations.at(i);
        std::cerr << i + 1 << ". " << station.frw.toUtf8().constData()
                  << " PID " << station.guidePid << " C" << station.controller << '\n';
    }
    const auto console = GetStdHandle(STD_INPUT_HANDLE);
    DWORD mode;
    if (!GetConsoleMode(console, &mode))
        fail("Multiple controllers match. Specify --frw, --pid or --controller");
    std::cerr << "Select controller: " << std::flush;
    int index = 0;
    if (!(std::cin >> index) || index < 1 || index > stations.size())
        fail("Invalid controller selection");
    return stations.at(index - 1);
}

struct SpeedMap {
    int go = 0;
    int slot = 0;
    QString type;
    double rawMin = 0;
    double rawMax = 0;
    double speedMin = 0;
    double speedMax = 0;

    QJsonObject json() const
    {
        return {{"go", go}, {"variable_slot", slot}, {"variable_type", type},
                {"raw_min", rawMin}, {"raw_max", rawMax}, {"speed_min_mm_s", speedMin},
                {"speed_max_mm_s", speedMax}, {"source", "operator_supplied_controller_mapping"}};
    }
};

int packetSize(quint16 kind)
{
    switch (kind) {
    case 1: return 48;
    case 4: return 60;
    case 16: return 54;
    default: return 0;
    }
}

QJsonObject decodePacket(const QByteArray& data, bool little, const SpeedMap& mapping)
{
    // FANUC B-83284EN-2/10, 68.1.1: binary packet fields are packed.
    if (data.size() < 14)
        fail("Short R891 header");
    const auto kind = integer<quint16>(data, 12, little);
    if (packetSize(kind) != data.size())
        fail("Unexpected R891 packet type or length");
    QByteArray axes[] = {"x", "y", "z", "w", "p", "r"};
    QJsonObject frame{{"version", double(integer<quint32>(data, 0, little))},
                      {"sequence", double(integer<quint32>(data, 4, little))},
                      {"controller_clock_us", double(integer<quint32>(data, 8, little))},
                      {"packet_type", int(kind)}};
    std::optional<double> speed;
    if (kind == 16) {
        QJsonArray words;
        for (int i = 0; i < 10; ++i)
            words.push_back(double(integer<quint32>(data, 14 + 4 * i, little)));
        frame.insert("variable_words_u32", words);
        if (mapping.slot) {
            const auto offset = 14 + 4 * (mapping.slot - 1);
            const auto word = integer<quint32>(data, offset, little);
            if (mapping.type == "f")
                speed = real32(data, offset, little);
            else if (mapping.type == "i")
                speed = word > 0x7fffffffu ? double(word) - 4294967296.0 : double(word);
            else
                speed = word;
        }
    } else {
        const auto group = integer<quint16>(data, 14, little);
        if (group < 1 || group > 8)
            fail("Invalid R891 motion group");
        const int length = kind == 1 ? 6 : 9;
        QJsonObject position;
        for (int i = 0; i < length; ++i) {
            const auto value = real32(data, 16 + 4 * i, little);
            if (!std::isfinite(value))
                fail("Non-finite R891 position value");
            const auto axis = kind == 1 ? QString::fromLatin1(axes[i]) : QString("j%1").arg(i + 1);
            position.insert(axis, double(value));
        }
        const auto io = integer<quint32>(data, data.size() - 4, little);
        frame.insert("group", int(group));
        frame.insert("position", position);
        frame.insert("status", double(integer<quint32>(data, data.size() - 8, little)));
        frame.insert("io_raw", double(io));
        if (mapping.go && group == 1)
            speed = io;
    }
    if (speed) {
        const auto converted = mapping.speedMin + (*speed - mapping.rawMin) /
            (mapping.rawMax - mapping.rawMin) * (mapping.speedMax - mapping.speedMin);
        if (!std::isfinite(*speed) || !std::isfinite(converted))
            fail("Invalid J694 value or conversion");
        frame.insert("j694_raw", *speed);
        frame.insert("j694_predicted_speed_mm_s", converted);
        frame.insert("j694_scale_in_range", *speed >= std::min(mapping.rawMin, mapping.rawMax) &&
                                          *speed <= std::max(mapping.rawMin, mapping.rawMax));
    }
    return frame;
}

struct TaskTrace {
    QString key;
    QString program;
    quint32 begin;
    quint32 end;
    double duration;

    QJsonObject json() const
    {
        const double clockSpan = double(end) - double(begin);
        return {{"key", key}, {"program", program}, {"start_tick", double(begin)},
                {"end_tick", double(end)}, {"duration_s", duration},
                {"clock_span_s", clockSpan * .002},
                {"clock_to_time_s_per_tick", clockSpan > 0.0 ? duration / clockSpan : 0.0}};
    }
};

TaskTrace readTask(const QString& path);

std::optional<TaskTrace> matchingTask(const QString& directory, double captureBegin, double captureEnd,
    const QDateTime& notOlderThan = {})
{
    if (!std::isfinite(captureBegin) || !std::isfinite(captureEnd) || captureEnd < captureBegin)
        return std::nullopt;
    std::optional<TaskTrace> result;
    double bestOverlap = 0.0;
    const QDir tasks(directory);
    for (const auto& name : tasks.entryList({QStringLiteral("*.pgx")}, QDir::Files)) {
        try {
            // FAST_CLOCK values can repeat after loading a saved controller.
            // Historic traces must not be associated with a new live capture.
            if(notOlderThan.isValid() && QFileInfo(tasks.filePath(name)).lastModified().toUTC() < notOlderThan) continue;
            const auto task = readTask(tasks.filePath(name));
            if (task.end <= task.begin || task.duration <= 0.0) continue;
            const double overlap = std::max(0.0, std::min(captureEnd, double(task.end)) -
                                               std::max(captureBegin, double(task.begin)));
            if (overlap > bestOverlap) {
                bestOverlap = overlap;
                result = task;
            }
        } catch (const std::exception&) {
            // PGTrace contains incomplete records while ROBOGUIDE is writing them.
        }
    }
    return result;
}

TaskTrace readTask(const QString& path)
{
    QXmlStreamReader xml(readFile(path));
    if (!xml.readNextStartElement() || xml.name() != QStringLiteral("TaskTrace"))
        fail("Missing PGTrace TaskTrace element");
    const auto root = xml.attributes();
    TaskTrace task{root.value(QStringLiteral("Key")).toString(),
                   root.value(QStringLiteral("Name")).toString(), 0, 0, 0};
    bool found = false;
    while (xml.readNextStartElement()) {
        if (xml.name() == QStringLiteral("RootLine")) {
            const auto a = xml.attributes();
            bool validBegin, validEnd, validDuration;
            task.begin = a.value(QStringLiteral("FastClockStart1")).toUInt(&validBegin);
            task.end = a.value(QStringLiteral("FastClockEnd1")).toUInt(&validEnd);
            task.duration = a.value(QStringLiteral("RunTime1")).toDouble(&validDuration);
            found = validBegin && validEnd && validDuration && std::isfinite(task.duration) && task.duration >= 0;
        }
        xml.skipCurrentElement();
    }
    if (!found || xml.hasError() || task.key.isEmpty() || task.program.isEmpty())
        fail("Invalid PGTrace timing or task name");
    return task;
}

QJsonObject decodeTrace(const QString& path, const QString& output, const std::optional<TaskTrace>& task)
{
    const auto data = readFile(path);
    if (data.size() < 24 || !data.startsWith(QByteArray::fromHex("cff0dbf0")))
        fail("Unsupported TCPTrace header");
    const auto header = integer<quint32>(data, 4);
    const auto stride = integer<quint32>(data, 16);
    const auto count = integer<quint32>(data, 20);
    const quint64 end = header + quint64(stride) * count;
    if (header != 24 || stride != 248 || !count || end > quint64(data.size()) ||
        std::any_of(data.constBegin() + end, data.constEnd(), [](char byte) { return byte != 0; }))
        fail("Unsupported or incomplete TCPTrace layout");
    double tickSeconds = 0;
    if (task) {
        const auto prefix = QFileInfo(path).completeBaseName() + "TSKTRC";
        if (!task->key.startsWith(prefix, Qt::CaseInsensitive))
            fail("Task key does not match TCPTrace");
        if (task->end > task->begin &&
            std::abs((task->end - task->begin) * .002 - task->duration) < .0005)
            tickSeconds = .002;
    }
    if (QFileInfo::exists(output))
        fail("Output already exists: " + output);
    QSaveFile file(output);
    if (!file.open(QIODevice::WriteOnly))
        fail(file.errorString());
    put(file, "sample,file_offset,raw_trace_tick,time_from_task_start_s,inferred_x_mm,inferred_y_mm,"
              "inferred_z_mm,inferred_w_deg,inferred_p_deg,inferred_r_deg,dt_s,derived_speed_mm_s\n");
    quint32 firstTick = 0;
    quint32 previousTick = 0;
    double previous[3]{};
    for (quint32 sample = 0; sample < count; ++sample) {
        const int offset = int(header + quint64(sample) * stride);
        const auto tick = integer<quint32>(data, offset + 88);
        if (sample && tick <= previousTick)
            fail("TCPTrace clock did not increase at record " + QString::number(sample));
        if (!sample)
            firstTick = tick;
        QByteArray line = QByteArray::number(sample) + ',' + QByteArray::number(offset) + ',' +
                          QByteArray::number(tick) + ',';
        if (tickSeconds)
            line += QByteArray::number((qint64(tick) - task->begin) * tickSeconds, 'f', 3);
        double distanceSquared = 0;
        for (int axis = 0; axis < 6; ++axis) {
            const double value = real32(data, offset + 148 + 4 * axis);
            if (!std::isfinite(value))
                fail("Non-finite TCPTrace position");
            line += ',' + QByteArray::number(value, 'g', 17);
            if (axis < 3) {
                const auto difference = value - previous[axis];
                distanceSquared += difference * difference;
                previous[axis] = value;
            }
        }
        if (sample && tickSeconds) {
            const auto dt = (tick - previousTick) * tickSeconds;
            line += ',' + QByteArray::number(dt, 'f', 3) + ',' +
                    QByteArray::number(std::sqrt(distanceSquared) / dt, 'f', 6);
        } else {
            line += ",,";
        }
        put(file, line + '\n');
        previousTick = tick;
    }
    if (!file.commit())
        fail(file.errorString());
    return {{"samples", double(count)}, {"first_tick", double(firstTick)}, {"last_tick", double(previousTick)},
            {"tick_seconds", tickSeconds ? QJsonValue(tickSeconds) : QJsonValue(QJsonValue::Null)},
            {"sha256", QString::fromLatin1(QCryptographicHash::hash(data, QCryptographicHash::Sha256).toHex())},
            {"pose_coordinates", "inferred_unverified_frame"}};
}

struct FileStamp {
    qint64 bytes;
    qint64 modified;
    qint64 created;

    bool operator==(const FileStamp& other) const
    { return bytes == other.bytes && modified == other.modified && created == other.created; }
};

std::optional<FileStamp> stamp(const QString& path)
{
    const QFileInfo info(path);
    if (!info.isFile())
        return std::nullopt;
    return FileStamp{info.size(), info.lastModified().toMSecsSinceEpoch(), info.birthTime().toMSecsSinceEpoch()};
}

class Archive {
public:
    Archive(const Station& station, const QDir& output)
        : station_(station), output_(output), traces_(QFileInfo(station.frw).absoluteDir().filePath("TCPTrace")),
          tasks_(QFileInfo(station.frw).absoluteDir().filePath("PGTrace")),
          key_(QString("^C%1RT\\d+$").arg(station.controller), QRegularExpression::CaseInsensitiveOption)
    {
        for (const auto& name : traces_.entryList({"*.bin"}, QDir::Files))
            if (const auto current = stamp(traces_.filePath(name)))
                archived_.insert(name, *current);
        for (const auto& name : tasks_.entryList({"*.pgx"}, QDir::Files))
            if (const auto current = stamp(tasks_.filePath(name)))
                baselineTasks_.insert(name, *current);
        clock_.start();
    }

    void scan()
    {
        for (const auto& name : traces_.entryList({"*.bin"}, QDir::Files)) {
            const auto key = QFileInfo(name).completeBaseName();
            const auto source = traces_.filePath(name);
            const auto current = stamp(source);
            if (!current || !key_.match(key).hasMatch() || same(archived_, name, *current))
                continue;
            auto pending = pending_.find(name);
            if (pending == pending_.end() || !(pending->stamp == *current)) {
                pending_.insert(name, {*current, clock_.elapsed()});
                errors.insert(name, "Waiting for TCPTrace to stabilize");
                continue;
            }
            if (clock_.elapsed() - pending->seen < 1000)
                continue;
            try {
                save(name, key, source, *current);
                archived_.insert(name, *current);
                pending_.remove(name);
                errors.remove(name);
                ++runs;
            } catch (const std::exception& error) {
                errors.insert(name, QString::fromUtf8(error.what()));
            }
        }
    }

    int runs = 0;
    QJsonObject errors;

private:
    static bool same(const QHash<QString, FileStamp>& files, const QString& name, const FileStamp& current)
    {
        const auto existing = files.constFind(name);
        return existing != files.cend() && existing.value() == current;
    }

    void save(const QString& name, const QString& key, const QString& source, const FileStamp& expected)
    {
        QTemporaryDir staging(output_.filePath(".run-XXXXXX"));
        if (!staging.isValid())
            fail(staging.errorString());
        const QDir directory(staging.path());
        QJsonArray matches;
        std::optional<TaskTrace> task;
        const QRegularExpression taskKey("^" + QRegularExpression::escape(key) + "TSKTRC\\d+$",
                                          QRegularExpression::CaseInsensitiveOption);
        for (const auto& file : tasks_.entryList({key + "TSKTRC*.pgx"}, QDir::Files)) {
            const auto taskPath = tasks_.filePath(file);
            const auto current = stamp(taskPath);
            if (!current || same(baselineTasks_, file, *current))
                continue;
            const auto info = readTask(taskPath);
            if (!taskKey.match(info.key).hasMatch() ||
                info.key.compare(QFileInfo(file).completeBaseName(), Qt::CaseInsensitive) != 0)
                continue;
            if (!QFile::copy(taskPath, directory.filePath(file)) || !(stamp(taskPath) == current))
                fail("PGTrace changed during archive copy");
            matches.append(info.json());
            task = info;
        }
        if (matches.isEmpty())
            fail("Waiting for matching PGTrace timing");
        if (matches.size() != 1)
            task.reset();
        const auto copy = directory.filePath(name);
        if (!QFile::copy(source, copy) || !(stamp(source) == std::optional<FileStamp>(expected)))
            fail("TCPTrace changed during archive copy");
        const auto summary = decodeTrace(copy, directory.filePath("trace.csv"), task);
        jsonFile(directory.filePath("run.json"), {{"station", station_.json()}, {"trace_source", source},
                 {"trace", summary}, {"tasks", matches}, {"live_session", "../frames.jsonl"},
                 {"alignment", "unverified_between_r891_clock_and_tcptrace_clock"}});
        const auto target = output_.filePath(QString("%1_%2_%3").arg(key).arg(expected.modified).arg(expected.created));
        if (QFileInfo::exists(target) || !QDir().rename(staging.path(), target))
            fail("Could not publish run directory");
    }

    struct Pending { FileStamp stamp; qint64 seen; };
    Station station_;
    QDir output_;
    QDir traces_;
    QDir tasks_;
    QRegularExpression key_;
    QElapsedTimer clock_;
    QHash<QString, FileStamp> archived_;
    QHash<QString, FileStamp> baselineTasks_;
    QHash<QString, Pending> pending_;
};

struct Options {
    QHostAddress bind{QHostAddress::LocalHost};
    QHostAddress peer{QHostAddress::LocalHost};
    int port = 0;
    int group = 1;
    int durationMs = 0;
    bool tcp = false;
    bool little = false;
    bool r891FastClock = false;
    QJsonValue userFrame{QJsonValue::Null};
    QJsonValue toolFrame{QJsonValue::Null};
    SpeedMap speed;
    bool streamPose = false;
    QString stopFile;
    QString startProgram;
};

class CaptureLog {
public:
    CaptureLog(QFile& file, const Options& options) : file_(file), options_(options) { timer_.start(); }

    void append(const QByteArray& data, const QHostAddress& address, quint16 port)
    {
        const auto now = timer_.nsecsElapsed();
        QJsonObject frame{{"record", double(frames++)}, {"receive_monotonic_ns", double(now)},
                          {"peer", address.toString()}, {"peer_port", int(port)},
                          {"raw_hex", QString::fromLatin1(data.toHex())}};
        if (!lastReceive_)
            firstReceive_ = now;
        else
            maxGap_ = std::max(maxGap_, now - *lastReceive_);
        lastReceive_ = now;
        try {
            const auto decoded = decodePacket(data, options_.little, options_.speed);
            for (auto key = decoded.begin(); key != decoded.end(); ++key)
                frame.insert(key.key(), key.value());
            const auto group = frame.value("group").toInt();
            const auto kind = frame.value("packet_type").toInt();
            const auto clock = quint32(frame.value("controller_clock_us").toDouble());
            if (options_.r891FastClock) {
                frame.remove("controller_clock_us");
                frame.insert("controller_clock_raw", double(clock));
            }
            const auto seq = quint32(frame.value("sequence").toDouble());
            if (lastSequence_) {
                const quint32 delta = seq - *lastSequence_;
                if (delta > 1 && delta < 0x80000000u)
                    sequenceGaps_ += delta - 1;
                if (delta >= 0x80000000u)
                    ++sequenceDiscontinuities_;
            }
            lastSequence_ = seq;
            auto& timing = timings_[QString("%1:%2").arg(kind).arg(group)];
            if (timing.samples) {
                const quint32 delta = clock - timing.last;
                if (delta && delta < 0x80000000u) {
                    timing.elapsed += delta;
                    timing.maximum = std::max(timing.maximum, delta);
                    ++timing.steps;
                } else if (!delta) {
                    ++timing.repeats;
                } else {
                    ++timing.discontinuities;
                }
            }
            timing.last = clock;
            ++timing.samples;
            const auto position = frame.value("position").toObject();
            if (std::any_of(position.begin(), position.end(), [](const QJsonValue& value) { return value.toDouble() != 0; }))
                ++timing.nonzeroPositionSamples;
            if (frame.contains("j694_raw"))
                ++speedSamples;
        } catch (const std::exception& error) {
            frame.insert("decode_error", QString::fromUtf8(error.what()));
            ++invalid;
        }
        put(file_, QJsonDocument(frame).toJson(QJsonDocument::Compact) + '\n');
    }

    bool ready() const
    {
        return timings_.value(QString("1:%1").arg(options_.group)).nonzeroPositionSamples > 0 &&
               timings_.value(QString("4:%1").arg(options_.group)).nonzeroPositionSamples > 0 && speedSamples > 0;
    }

    QJsonObject json() const
    {
        QJsonObject streams;
        for (auto entry = timings_.cbegin(); entry != timings_.cend(); ++entry) {
            const auto& timing = entry.value();
            streams.insert(entry.key(), QJsonObject{{"samples", double(timing.samples)},
                {"nonzero_position_samples", double(timing.nonzeroPositionSamples)},
                {"elapsed_us", double(timing.elapsed) * clockUsPerTick()}, {"max_interval_us", double(timing.maximum) * clockUsPerTick()},
                {"clock_steps", double(timing.steps)}, {"repeated_clock", double(timing.repeats)},
                {"clock_discontinuities", double(timing.discontinuities)},
                {"mean_rate_from_clock_hz", timing.elapsed ? QJsonValue(timing.steps * 1e6 / (timing.elapsed * clockUsPerTick()))
                                                          : QJsonValue(QJsonValue::Null)}});
        }
        return {{"frames", double(frames)}, {"bad_frames", double(invalid)}, {"j694_samples", double(speedSamples)},
                {"ready", ready()}, {"apparent_sequence_gaps", double(sequenceGaps_)},
                {"sequence_discontinuities", double(sequenceDiscontinuities_)}, {"device_stream_timing", streams},
                {"max_receive_gap_ns", double(maxGap_)},
                {"receive_span_ns", lastReceive_ ? QJsonValue(double(*lastReceive_ - firstReceive_)) : QJsonValue(QJsonValue::Null)}};
    }
    qint64 frames = 0;
    qint64 invalid = 0;
    qint64 speedSamples = 0;

private:
    int clockUsPerTick() const { return options_.r891FastClock ? 2000 : 1; }
    struct Timing { quint32 last = 0, maximum = 0; quint64 samples = 0, elapsed = 0, steps = 0, repeats = 0, discontinuities = 0, nonzeroPositionSamples = 0; };
    QFile& file_;
    const Options& options_;
    QElapsedTimer timer_;
    QHash<QString, Timing> timings_;
    std::optional<quint32> lastSequence_;
    std::optional<qint64> lastReceive_;
    qint64 firstReceive_ = 0;
    qint64 maxGap_ = 0;
    quint64 sequenceGaps_ = 0;
    quint64 sequenceDiscontinuities_ = 0;
};

std::atomic_bool interrupted{false};

BOOL WINAPI handleConsoleEvent(DWORD event)
{
    if (event != CTRL_C_EVENT && event != CTRL_BREAK_EVENT)
        return FALSE;
    interrupted.store(true);
    return TRUE;
}

struct ConsoleHandler {
    ConsoleHandler() { SetConsoleCtrlHandler(handleConsoleEvent, TRUE); }
    ~ConsoleHandler() { SetConsoleCtrlHandler(handleConsoleEvent, FALSE); }
};

struct TcpFrames {
    QByteArray pending;

    template<class Emit> bool add(const QByteArray& bytes, bool little, Emit consume)
    {
        pending.append(bytes);
        int offset = 0;
        while (pending.size() - offset >= 14) {
            const auto size = packetSize(integer<quint16>(pending, offset + 12, little));
            if (!size) {
                consume(pending.mid(offset));
                pending.clear();
                return false;
            }
            if (pending.size() - offset < size)
                break;
            consume(pending.mid(offset, size));
            offset += size;
        }
        if (offset)
            pending.remove(0, offset);
        return true;
    }
};

int capture(const Station& station, const Options& options, const QString& outputPath)
{
    QTcpServer server;
    QUdpSocket udp;
    if (options.tcp) {
        if (!server.listen(options.bind, quint16(options.port)))
            fail(server.errorString());
    } else {
        if (!udp.bind(options.bind, quint16(options.port), QAbstractSocket::DontShareAddress))
            fail(udp.errorString());
        udp.setSocketOption(QAbstractSocket::ReceiveBufferSizeSocketOption, 1 << 20);
    }
    const QFileInfo output(outputPath);
    const auto parent = output.absolutePath();
    if (output.exists() || !QDir().mkpath(parent) || !QDir(parent).mkdir(output.fileName()))
        fail("Cannot create new capture directory: " + output.absoluteFilePath());
    const QDir directory(output.absoluteFilePath());
    Archive archive(station, directory);
    QFile file(directory.filePath("frames.jsonl"));
    if (!file.open(QIODevice::WriteOnly | QIODevice::NewOnly))
        fail(file.errorString());
    CaptureLog log(file, options);
    QElapsedTimer elapsed;
    ConsoleHandler handler;
    QTcpSocket* client = nullptr;
    TcpFrames stream;
    std::future<void> archiveWork;
    qint64 nextScan = 0;
    elapsed.start();
    while (!interrupted.load() && elapsed.elapsed() < options.durationMs) {
        const qint64 now = elapsed.elapsed();
        if (!options.stopFile.isEmpty() && QFileInfo::exists(options.stopFile))
            break;
        if (now >= nextScan && (!archiveWork.valid() || archiveWork.wait_for(std::chrono::seconds(0)) == std::future_status::ready)) {
            if (archiveWork.valid())
                archiveWork.get();
            archiveWork = std::async(std::launch::async, [&] { archive.scan(); });
            nextScan = now + 500;
            if (!file.flush())
                fail(file.errorString());
        }
        if (options.tcp) {
            if (!client) {
                if (!server.hasPendingConnections())
                    server.waitForNewConnection(25);
                if (!server.hasPendingConnections())
                    continue;
                client = server.nextPendingConnection();
                if (client->peerAddress() != options.peer) {
                    delete client;
                    client = nullptr;
                    continue;
                }
            }
            const auto address = client->peerAddress();
            const auto port = client->peerPort();
            const auto consume = [&](const QByteArray& packet) { log.append(packet, address, port); };
            if (client->state() == QAbstractSocket::ConnectedState && !client->bytesAvailable())
                client->waitForReadyRead(25);
            const bool framed = stream.add(client->readAll(), options.little, consume);
            if (!framed || client->state() != QAbstractSocket::ConnectedState) {
                if (!stream.pending.isEmpty())
                    consume(stream.pending);
                stream.pending.clear();
                delete client;
                client = nullptr;
            }
        } else {
            if (!udp.hasPendingDatagrams())
                udp.waitForReadyRead(25);
            // Bound the drain so stop and archive checks remain responsive under load.
            for (int i = 0; i < 256 && udp.hasPendingDatagrams(); ++i) {
                const auto datagram = udp.receiveDatagram();
                if (datagram.isValid() && datagram.senderAddress() == options.peer)
                    log.append(datagram.data(), datagram.senderAddress(), quint16(datagram.senderPort()));
            }
        }
    }
    if (client) {
        const auto consume = [&](const QByteArray& packet) { log.append(packet, client->peerAddress(), client->peerPort()); };
        stream.add(client->readAll(), options.little, consume);
        if (!stream.pending.isEmpty())
            consume(stream.pending);
        delete client;
    }
    if (archiveWork.valid())
        archiveWork.get();
    archive.scan();
    if (!file.flush())
        fail(file.errorString());
    auto report = log.json();
    report.insert("station", station.json());
    report.insert("group", options.group);
    report.insert("archived_runs", archive.runs);
    report.insert("archive_errors", archive.errors);
    report.insert("clock_unit", options.r891FastClock ? "fast_clock_tick" : "us");
    report.insert("clock_tick_seconds", options.r891FastClock ? .002 : .000001);
    report.insert("speed_mapping", options.speed.go || options.speed.slot ? QJsonValue(options.speed.json()) : QJsonValue(QJsonValue::Null));
    report.insert("cartesian_user_frame", options.userFrame);
    report.insert("tool_frame", options.toolFrame);
    report.insert("transport", options.tcp ? "tcp" : "udp");
    report.insert("endian", options.little ? "little" : "big");
    report.insert("controller_peer", options.peer.toString());
    report.insert("bind_port", options.port);
    report.insert("joint_axis_units", "degrees for rotary axes; verify configured external axes");
    report.insert("receiver_loss_detection", "apparent_sequence_gaps; OS socket drops not available separately");
    jsonFile(directory.filePath("session.json"), report);
    std::cout << QJsonDocument(report).toJson(QJsonDocument::Compact).constData() << '\n';
    return log.ready() && !log.invalid && archive.errors.isEmpty() ? 0 : 1;
}

std::optional<double> actualCartesianSpeed(const QJsonObject& previous, double previousPoseClock,
                                           const QJsonObject& current, double currentPoseClock);

int captureController(const Station& station, const Options& options, const QString& outputPath)
{
    // Filter discovery metadata before asking the installed FANUC server to connect.
    const QRegularExpression localEndpoint(R"(^127\.0\.0\.1:([0-9]{1,5})$)");
    const auto endpoint = localEndpoint.match(station.rpc);
    const auto port = endpoint.captured(1).toInt();
    if (!endpoint.hasMatch() || port < 1 || port > 65535 || options.group != 1)
        fail("Controller capture requires a local virtual controller and motion group 1");
    RwsRoboguide::LiveController controller(station.rpc, short(options.group));
    const QFileInfo output(outputPath);
    const auto parent = output.absolutePath();
    if (output.exists() || !QDir().mkpath(parent) || !QDir(parent).mkdir(output.fileName()))
        fail("Cannot create new capture directory: " + output.absoluteFilePath());
    const QDir directory(output.absoluteFilePath());
    Archive archive(station, directory);
    QFile file(directory.filePath("frames.jsonl"));
    if (!file.open(QIODevice::WriteOnly | QIODevice::NewOnly))
        fail(file.errorString());
    ConsoleHandler handler;
    QElapsedTimer elapsed;
    elapsed.start();
    const auto captureStartUtc = QDateTime::currentDateTimeUtc();
    qint64 nextSample = 0;
    qint64 nextScan = 0;
    quint64 frames = 0, changed = 0, actualSpeedSamples = 0, nonzeroSpeeds = 0, stableSpeedSamples = 0;
    std::optional<quint32> firstTick;
    std::optional<double> firstPoseTick;
    std::optional<double> firstCaptureClock;
    std::optional<double> lastCaptureClock;
    QJsonObject previousPosition;
    std::optional<double> previousPoseClock;
    QString captureError;
    std::future<void> archiveWork;
    while (!interrupted.load() && elapsed.elapsed() < options.durationMs) {
        if (!options.stopFile.isEmpty() && QFileInfo::exists(options.stopFile))
            break;
        try {
            const auto startNs = elapsed.nsecsElapsed();
            auto frame = controller.sample();
            const auto endNs = elapsed.nsecsElapsed();
            const auto begin = quint32(frame.value("controller_clock_raw").toDouble());
            const double captureClockBegin = frame.value("controller_clock_raw").toDouble();
            const double captureClockEnd = frame.value("controller_clock_end_raw").toDouble(captureClockBegin);
            const double positionBegin = frame.value("controller_pose_clock_begin_raw").toDouble(captureClockBegin);
            const double positionEnd = frame.value("controller_pose_clock_end_raw").toDouble(captureClockEnd);
            const double positionTick = frame.value("controller_pose_clock_raw").toDouble(
                frame.value("controller_position_clock_mid_raw").toDouble((positionBegin + positionEnd) * 0.5));
            if (!firstTick) firstTick = begin;
            const quint32 delta = begin - *firstTick;
            if (delta >= 0x80000000u)
                fail("ROBOGUIDE FAST_CLOCK reset during capture");
            const auto position = frame.value("position").toObject();
            if (!firstCaptureClock) firstCaptureClock = captureClockBegin;
            lastCaptureClock = captureClockEnd;
            const auto distanceFromPrevious = [](const QJsonObject& a, const QJsonObject& b) {
                return std::hypot(a.value("x").toDouble() - b.value("x").toDouble(),
                                  a.value("y").toDouble() - b.value("y").toDouble(),
                                  a.value("z").toDouble() - b.value("z").toDouble());
            };
            const bool hasPreviousSample = !previousPosition.isEmpty() && previousPoseClock.has_value();
            const bool changedPosition = hasPreviousSample && distanceFromPrevious(position, previousPosition) > 0.001;
            if (changedPosition) ++changed;
            // Calculate actual TCP speed from every consecutive controller sample.
            // Repeated positions are valid time samples and must produce 0 mm/s.
            if (hasPreviousSample) {
                const auto actual = actualCartesianSpeed(previousPosition, *previousPoseClock, position, positionTick);
                if (actual) {
                    frame.insert("controller_actual_speed_mm_s", *actual);
                    ++actualSpeedSamples;
                }
            }
            previousPosition = position;
            previousPoseClock = positionTick;
            const bool stable = frame.value("controller_speed_clock_raw") == frame.value("controller_speed_clock_end_raw");
            if (stable) {
                ++stableSpeedSamples;
                if (frame.value("controller_predicted_speed_mm_s").toDouble() > 0) ++nonzeroSpeeds;
            }
            frame.insert("record", double(frames));
            frame.insert("group", options.group);
            frame.insert("receive_monotonic_ns", double(endNs));
            frame.insert("controller_poll_span_ns", double(endNs - startNs));
            if (!firstPoseTick) firstPoseTick = positionTick;
            frame.insert("controller_pose_clock_raw", positionTick);
            frame.insert("controller_pose_clock_begin_raw", positionBegin);
            frame.insert("controller_pose_clock_end_raw", positionEnd);
            frame.insert("controller_pose_clock_origin_raw", *firstPoseTick);
            frame.insert("controller_pose_time_from_capture_start_s", (positionTick - *firstPoseTick) * .002);
            frame.insert("controller_time_from_capture_start_s", delta * .002);
            frame.insert("controller_speed_clock_stable", stable);
            if (options.streamPose) {
                const auto line = QJsonDocument(position).toJson(QJsonDocument::Compact) + '\n';
                if (std::fwrite(line.constData(), 1, line.size(), stdout) != size_t(line.size()) || std::fflush(stdout))
                    fail("Could not stream controller pose");
            }
            put(file, QJsonDocument(frame).toJson(QJsonDocument::Compact) + '\n');
            ++frames;
            if (elapsed.elapsed() >= nextScan && (!archiveWork.valid() || archiveWork.wait_for(std::chrono::seconds(0)) == std::future_status::ready)) {
                if (archiveWork.valid()) archiveWork.get();
                archiveWork = std::async(std::launch::async, [&] { archive.scan(); });
                nextScan = elapsed.elapsed() + 500;
                if (!file.flush()) fail(file.errorString());
            }
        } catch (const std::exception& error) {
            captureError = QString::fromUtf8(error.what());
            break;
        }
        nextSample += 8;
        const auto now = elapsed.elapsed();
        if (nextSample > now) Sleep(DWORD(nextSample - now));
        else nextSample = now;
    }
    if (archiveWork.valid()) archiveWork.get();
    archive.scan();
    if (!file.flush()) fail(file.errorString());
    // A stationary controller is still a valid telemetry source. Motion
    // evidence is reported separately from successful time/pose acquisition.
    const bool ready = frames > 1 && actualSpeedSamples > 0 && captureError.isEmpty();
    QJsonObject report{{"station", station.json()}, {"source", "fanuc_frrobot_rpc"},
        {"group", options.group}, {"frames", double(frames)}, {"changed_position_samples", double(changed)},
        {"motion_observed", changed > 0},
        {"controller_speed_stable_samples", double(stableSpeedSamples)}, {"controller_speed_nonzero_samples", double(nonzeroSpeeds)},
        {"controller_actual_speed_samples", double(actualSpeedSamples)},
        {"speed_source", "cartesian_position_difference"},
        {"predicted_speed_source", "$TCPPSPEED.$SPEED"}, {"clock_source", "$FAST_CLOCK"}, {"clock_tick_seconds", .002},
        {"pose_time_basis", "cart_refresh_interval_midpoint"},
        {"cartesian_reference", "world_active_tool"}, {"target_poll_interval_ms", 8}, {"capture_error", captureError},
        {"ready", ready}, {"capture_start_utc", captureStartUtc.toString(Qt::ISODateWithMs)}, {"archived_runs", archive.runs}, {"archive_errors", archive.errors}};
    if (firstCaptureClock && lastCaptureClock) {
        report.insert("capture_clock_start_raw", *firstCaptureClock);
        report.insert("capture_clock_end_raw", *lastCaptureClock);
        if (const auto task = matchingTask(QFileInfo(station.frw).absoluteDir().filePath("PGTrace"),
                                           *firstCaptureClock, *lastCaptureClock, captureStartUtc)) {
            report.insert("task_timing", task->json());
            report.insert("task_time_basis", "PGTrace.RunTime1 mapped by FAST_CLOCK interval");
        }
    }
    jsonFile(directory.filePath("session.json"), report);
    std::cout << QJsonDocument(report).toJson(QJsonDocument::Compact).constData() << '\n';
    return ready && archive.errors.isEmpty() ? 0 : 1;
}

void check(bool passed, const char* message)
{
    if (!passed)
        fail(QString::fromLatin1(message));
}

#include "RoboguideSynchronousCapture.h"

std::optional<double> actualCartesianSpeed(const QJsonObject& previous, double previousPoseClock,
                                           const QJsonObject& current, double currentPoseClock)
{
    // The timestamps belong to the two cart.Refresh() snapshots. COM property
    // read latency is outside this interval and must not dilute the motion
    // speed. Repeated positions remain valid samples and return zero.
    const double tickDelta = currentPoseClock - previousPoseClock;
    if (!(tickDelta > 0.0) || !std::isfinite(tickDelta) || tickDelta >= 0x80000000u) return std::nullopt;
    const double dx = current.value("x").toDouble() - previous.value("x").toDouble();
    const double dy = current.value("y").toDouble() - previous.value("y").toDouble();
    const double dz = current.value("z").toDouble() - previous.value("z").toDouble();
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) return std::nullopt;
    return std::hypot(dx, dy, dz) / (tickDelta * 0.002);
}

QByteArray fixturePacket(quint16 kind, bool little)
{
    QByteArray bytes(packetSize(kind), '\0');
    const auto write = [&](auto word, int offset) {
        if (little) qToLittleEndian(word, bytes.data() + offset);
        else qToBigEndian(word, bytes.data() + offset);
    };
    write(quint32(1), 0);
    write(quint32(kind), 4);
    write(quint32(123456), 8);
    write(kind, 12);
    if (kind == 16) {
        write(quint32(0xfffffff6), 14);
    } else {
        write(quint16(1), 14);
        write(quint32(0x3f800000), 16);
        write(quint32(1), bytes.size() - 8);
        write(quint32(250), bytes.size() - 4);
    }
    return bytes;
}

void fixtureFile(const QString& path, const QByteArray& value)
{
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::NewOnly))
        fail(file.errorString());
    put(file, value);
}

void fixtures(const QDir& dir, const QString& key)
{
    QByteArray bytes(24 + 2 * 248 + 16, '\0');
    bytes.replace(0, 4, QByteArray::fromHex("cff0dbf0"));
    qToLittleEndian(quint32(24), bytes.data() + 4);
    qToLittleEndian(quint32(248), bytes.data() + 16);
    qToLittleEndian(quint32(2), bytes.data() + 20);
    qToLittleEndian(quint32(1000), bytes.data() + 24 + 88);
    qToLittleEndian(quint32(1048), bytes.data() + 24 + 248 + 88);
    qToLittleEndian(quint32(0x42400000), bytes.data() + 24 + 248 + 148);
    fixtureFile(dir.filePath("TCPTrace/" + key + ".bin"), bytes);
    fixtureFile(dir.filePath("PGTrace/" + key + "TSKTRC12.pgx"),
        "<TaskTrace Name=\"AXFUTJ\" Key=\"" + key.toUtf8() + "TSKTRC12\"><RootLine RunTime1=\"0.096\" "
        "FastClockStart1=\"1000\" FastClockEnd1=\"1048\"/></TaskTrace>");
}

qint64 exportFrames(const QString& input, const QString& output, const std::optional<TaskTrace>& task = {});

void selfTest()
{
    const QJsonObject syncA{{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}, syncB{{"x", 3.4}, {"y", 0.0}, {"z", 0.0}};
    const auto synchronous = simulationCartesianSpeed(syncA, 1000, syncB, 1008);
    check(synchronous && std::abs(*synchronous - 425) < 1e-9, "SDK millisecond time regression failed");
    check(!simulationCartesianSpeed(syncA, 1000, syncB, 1000) &&
          !simulationCartesianSpeed(syncA, 1000, syncB, 992), "SDK non-increasing time accepted");
    const auto actual = actualCartesianSpeed(QJsonObject{{"x", 0.0}, {"y", 0.0}, {"z", 0.0}},
        100, QJsonObject{{"x", 10.0}, {"y", 0.0}, {"z", 0.0}}, 110);
    check(actual && std::abs(*actual - 500.0) < 1e-9, "Actual Cartesian speed regression failed");
    const auto stationary = actualCartesianSpeed(QJsonObject{{"x", 10.0}, {"y", 0.0}, {"z", 0.0}},
        110, QJsonObject{{"x", 10.0}, {"y", 0.0}, {"z", 0.0}}, 114);
    check(stationary && std::abs(*stationary) < 1e-9, "Stationary controller sample regression failed");
    const auto delayed = actualCartesianSpeed(QJsonObject{{"x", 0.0}, {"y", 0.0}, {"z", 0.0}},
        100, QJsonObject{{"x", 40.0}, {"y", 0.0}, {"z", 0.0}}, 140);
    check(delayed && std::abs(*delayed - 500.0) < 1e-9, "Variable controller interval regression failed");
    const auto poseTimestamp = actualCartesianSpeed(QJsonObject{{"x", 0.0}, {"y", 0.0}, {"z", 0.0}},
        100, QJsonObject{{"x", 10.0}, {"y", 0.0}, {"z", 0.0}}, 110);
    check(poseTimestamp && std::abs(*poseTimestamp - 500.0) < 1e-9,
          "Pose refresh timestamp regression failed");


    QTemporaryDir temporary;
    check(temporary.isValid(), "Temporary folder unavailable");
    const QDir root(temporary.path());
    check(root.mkdir("Robot_1") && root.mkdir("TCPTrace") && root.mkdir("PGTrace") && root.mkdir("archive"),
          "Fixture folder creation failed");
    const auto frw = root.filePath("test.frw");
    fixtureFile(frw, "<WorkCell Name=\"jinhuaC\"/>");
    fixtureFile(root.filePath("Robot_1/services.txt"),
                "ROBOGUIDE (pid): 11\nVirtual Robot (pid): 22\nRobot Server HostName: 127.0.0.1:3002\n");
    const auto stations = discover({frw, frw}, {{11, "rgcore.exe"}, {22, "frvirtual.exe"}});
    check(stations.size() == 1 && stations.front().name == "jinhuaC", "Discovery or deduplication failed");
    check(discover({frw}, {{11, "rgcore.exe"}}).isEmpty(), "Stale station accepted");
    {
        const auto& first = stations.front();
        auto second = first;
        second.guidePid = 33;
        second.frw = root.filePath("other.frw");
        fixtureFile(second.frw, "<WorkCell Name=\"jinhuaC\"/>");
        const QHash<quint32, QString> both{{11, "rgcore.exe"}, {33, "rgcore.exe"}};
        check(captureEndpoint(root, first, {{11, "rgcore.exe"}}).session.isEmpty(), "Legacy single station");
        bool refusedShared = false;
        try { captureEndpoint(root, first, both); } catch (const std::runtime_error&) { refusedShared = true; }
        check(refusedShared, "Multiple stations must not broadcast a capture request");
        for (const auto& s : {first, second}) {
            const auto directory = QString("capture-%1").arg(s.guidePid);
            check(root.mkdir(directory), "Cannot create test station endpoint");
            jsonFile(root.filePath(directory + "/endpoint.json"), {{"pid", double(s.guidePid)}, {"session", directory}});
            const auto endpoint = captureEndpoint(root, s, both);
            check(endpoint.directory.dirName() == directory && endpoint.session == directory, "Selected station routing");
            const QJsonObject reply{{"id", "test"}, {"pid", double(s.guidePid)}, {"session", endpoint.session},
                                    {"ok", true}, {"workcell", s.frw}};
            check(isCaptureReply(reply, "test", endpoint, s) && !isCaptureReply(reply, "stale", endpoint, s),
                  "Current and stale capture replies");
            for (const QString key : {"pid", "session", "workcell"}) {
                auto other = reply;
                other.insert(key, key == "workcell" ? QJsonValue(s.guidePid == first.guidePid ? second.frw : first.frw)
                                                     : QJsonValue("other station"));
                bool rejected = false;
                try { isCaptureReply(other, "test", endpoint, s); } catch (const std::runtime_error&) { rejected = true; }
                check(rejected, "Accepted a reply from the wrong station");
            }
        }
    }
    const SpeedMap mapping{1, 0, {}, 0, 1000, 0, 2000};
    for (bool little : {false, true}) {
        for (quint16 kind : {quint16(1), quint16(4)}) {
            const auto decoded = decodePacket(fixturePacket(kind, little), little, mapping);
            check(decoded.value("position").toObject().size() == (kind == 1 ? 6 : 9), "Wrong axis count");
            check(decoded.value("controller_clock_us").toInt() == 123456 &&
                  decoded.value("j694_predicted_speed_mm_s").toInt() == 500, "Clock or speed mismatch");
        }
        const auto vars = decodePacket(fixturePacket(16, little), little, {0, 1, "i", -10, 100, 0, 500});
        check(vars.value("j694_raw").toInt() == -10, "Incorrect signed variable decode");
    }
    fixtures(root, "C1RT10");
    const auto bin = root.filePath("TCPTrace/C1RT10.bin");
    const auto task = readTask(root.filePath("PGTrace/C1RT10TSKTRC12.pgx"));
    const auto matched = matchingTask(root.filePath("PGTrace"), 1004.0, 1050.0);
    check(matched && matched->key == task.key && std::abs(matched->duration - .096) < 1e-12,
          "PGTrace task matching regression failed");
    check(!matchingTask(root.filePath("PGTrace"), 1004.0, 1050.0,
        QFileInfo(root.filePath("PGTrace/C1RT10TSKTRC12.pgx")).lastModified().toUTC().addSecs(1)),
        "Historic PGTrace must not match a later live capture with repeated controller ticks");
    const auto csv = root.filePath("trace.csv");
    check(decodeTrace(bin, csv, task).value("samples").toInt() == 2 &&
          readFile(csv).endsWith(",0.096,500.000000\n"), "Trace decode or finite difference mismatch");
    Archive archive(stations.front(), QDir(root.filePath("archive")));
    fixtures(root, "C1RT11");
    fixtures(root, "C1RT12");
    archive.scan();
    check(archive.runs == 0, "Unstable file archived");
    Sleep(1020);
    archive.scan();
    archive.scan();
    check(archive.runs == 2 && archive.errors.isEmpty(), "Same-name runs were not archived separately");
    for (bool tcp : {false, true}) {
        Options options;
        options.tcp = tcp;
        options.durationMs = 700;
        options.speed = mapping;
        if (tcp) {
            QTcpServer port;
            check(port.listen(QHostAddress::LocalHost), "Cannot get TCP test port");
            options.port = port.serverPort();
        } else {
            QUdpSocket port;
            check(port.bind(QHostAddress(QHostAddress::LocalHost)), "Cannot get UDP test port");
            options.port = port.localPort();
        }
        const auto first = fixturePacket(1, false);
        const auto second = fixturePacket(4, false);
        const auto destination = root.filePath(tcp ? "tcp" : "udp");
        auto sender = std::async(std::launch::async, [&] {
            for (int i = 0; i < 30 && !QFileInfo::exists(destination + "/frames.jsonl"); ++i)
                Sleep(10);
            if (tcp) {
                QTcpSocket socket;
                socket.connectToHost(QHostAddress::LocalHost, quint16(options.port));
                check(socket.waitForConnected(300), "TCP loopback connection failed");
                put(socket, first.left(7));
                socket.flush();
                Sleep(20);
                put(socket, first.mid(7) + second);
                socket.flush();
                socket.disconnectFromHost();
                if (socket.state() != QAbstractSocket::UnconnectedState)
                    socket.waitForDisconnected(300);
            } else {
                QUdpSocket socket;
                check(socket.writeDatagram(first, QHostAddress::LocalHost, quint16(options.port)) == first.size() &&
                      socket.writeDatagram(second, QHostAddress::LocalHost, quint16(options.port)) == second.size(),
                      "UDP loopback send failed");
            }
        });
        check(capture(stations.front(), options, destination) == 0, "Loopback capture failed");
        sender.get();
        const auto frames = readFile(destination + "/frames.jsonl");
        check(frames.count('\n') == 2 && frames.contains(first.toHex()) && frames.contains(second.toHex()),
              "Raw loopback frames were lost or modified");
        const auto csvPath = destination + "/export.csv";
        check(exportFrames(destination + "/frames.jsonl", csvPath) == 2 &&
              readFile(csvPath).contains("j694_predicted_speed_mm_s"), "CSV export failed");
    }
    QFile zeroFile(root.filePath("zero-positions.jsonl"));
    check(zeroFile.open(QIODevice::WriteOnly), "Cannot open zero-position regression fixture");
    Options zeroOptions;
    zeroOptions.speed.go = 1;
    zeroOptions.speed.rawMax = zeroOptions.speed.speedMax = 100;
    CaptureLog zeroLog(zeroFile, zeroOptions);
    for (quint16 kind : {1, 4}) {
        auto packet = fixturePacket(kind, false);
        std::fill(packet.begin() + 16, packet.end() - 8, char(0));
        zeroLog.append(packet, QHostAddress::LocalHost, 19001);
    }
    check(zeroLog.speedSamples == 2 && !zeroLog.ready(), "All-zero R891 positions must fail closed");
    // No source configured must be reported as incomplete rather than a successful capture.
    Options empty;
    empty.durationMs = 80;
    check(capture(stations.front(), empty, root.filePath("empty")) == 1, "Empty capture did not fail closed");
}

qint64 exportFrames(const QString& input, const QString& output, const std::optional<TaskTrace>& task)
{
    QFile source(input);
    const QFileInfo sourceInfo(input), destinationInfo(output);
    if (sourceInfo.canonicalFilePath().compare(destinationInfo.absoluteFilePath(), Qt::CaseInsensitive) == 0 ||
        (destinationInfo.exists() && sourceInfo.canonicalFilePath().compare(destinationInfo.canonicalFilePath(), Qt::CaseInsensitive) == 0))
        fail("Cannot overwrite the source frames");
    if (!source.open(QIODevice::ReadOnly))
        fail(source.errorString());
    QSaveFile destination(output);
    if (!destination.open(QIODevice::WriteOnly))
        fail(destination.errorString());
    const QStringList fields{"record", "receive_monotonic_ns", "controller_clock_us", "sequence", "version",
        "packet_type", "group", "status", "io_raw", "j694_raw", "j694_predicted_speed_mm_s",
        "j694_scale_in_range", "peer", "peer_port", "decode_error", "raw_hex",
        "source", "controller_clock_raw", "controller_clock_end_raw", "controller_position_clock_mid_raw",
        "controller_pose_clock_raw", "controller_pose_clock_begin_raw", "controller_pose_clock_end_raw",
        "controller_pose_clock_source",
        "controller_pose_clock_origin_raw", "controller_pose_time_from_capture_start_s",
        "controller_time_from_capture_start_s",
        "controller_predicted_speed_mm_s", "controller_actual_speed_mm_s",
        "simulation_time_ms", "fast_clock_raw", "sample_interval_ms", "fast_clock_interval_ms", "user_frame", "tool_frame",
        "controller_speed_clock_raw", "controller_speed_clock_end_raw",
        "controller_speed_clock_stable", "controller_poll_span_ns", "task_program", "task_key",
        "task_start_clock_raw", "task_end_clock_raw", "task_duration_s", "task_frame_in_range",
        "pose_time_from_task_start_s", "speed_time_from_task_start_s"};
    const QStringList axes{"x", "y", "z", "w", "p", "r", "j1", "j2", "j3", "j4", "j5", "j6", "j7", "j8", "j9"};
    const QStringList axisHeaders{"x_mm", "y_mm", "z_mm", "w_deg", "p_deg", "r_deg", "j1", "j2", "j3", "j4", "j5", "j6", "j7", "j8", "j9"};
    put(destination, (fields + axisHeaders).join(',').toUtf8() + "\r\n");
    const auto csv = [](const QJsonValue& value) -> QByteArray {
        if (value.isDouble()) return QByteArray::number(value.toDouble(), 'g', 17);
        if (value.isBool()) return value.toBool() ? "true" : "false";
        if (!value.isString() || value.toString().isEmpty()) return {};
        auto text = value.toString().toUtf8();
        text.replace("\"", "\"\"");
        return '"' + text + '"';
    };
    qint64 records = 0;
    qint64 aligned = 0;
    while (!source.atEnd()) {
        QJsonParseError error;
        const auto record = QJsonDocument::fromJson(source.readLine(), &error);
        if (error.error != QJsonParseError::NoError || !record.isObject())
            fail("Invalid capture row " + QString::number(records + 1));
        auto object = record.object();
        if (task && object.value("source").toString() == "fanuc_frrobot_rpc") {
            const double poseBegin = object.value("controller_pose_clock_begin_raw").toDouble(
                object.value("controller_clock_raw").toDouble(std::numeric_limits<double>::quiet_NaN()));
            const double poseEnd = object.value("controller_pose_clock_end_raw").toDouble(
                object.value("controller_clock_end_raw").toDouble(poseBegin));
            const double poseClock = object.value("controller_pose_clock_raw").toDouble(
                object.value("controller_position_clock_mid_raw").toDouble(
                    (poseBegin + poseEnd) * 0.5));
            const auto mapClock = [&](double clock) -> std::optional<double> {
                if (!std::isfinite(clock) || clock < task->begin || clock > task->end || task->end <= task->begin)
                    return {};
                return (clock - task->begin) / double(task->end - task->begin) * task->duration;
            };
            const bool inTask = std::isfinite(poseBegin) && std::isfinite(poseEnd) &&
                                poseBegin >= task->begin && poseEnd <= task->end && poseEnd >= poseBegin;
            if (!inTask) continue;
            const auto pose = mapClock(poseClock);
            const auto speed = mapClock(object.value("controller_speed_clock_raw").toDouble(
                std::numeric_limits<double>::quiet_NaN()));
            object.insert("task_start_clock_raw", double(task->begin));
            object.insert("task_end_clock_raw", double(task->end));
            object.insert("task_duration_s", task->duration);
            object.insert("task_frame_in_range", true);
            if (pose) {
                object.insert("pose_time_from_task_start_s", *pose);
                object.insert("task_program", task->program);
                object.insert("task_key", task->key);
                ++aligned;
            }
            if (speed && object.value("controller_speed_clock_stable").toBool())
                object.insert("speed_time_from_task_start_s", *speed);
        }
        const auto position = object.value("position").toObject();
        QByteArrayList columns;
        for (const auto& field : fields) columns.append(csv(object.value(field)));
        for (const auto& axis : axes) columns.append(csv(position.value(axis)));
        put(destination, columns.join(',') + "\r\n");
        ++records;
    }
    if (source.error() != QFileDevice::NoError) fail(source.errorString());
    if (!records) fail("No captured frames to export");
    if (task && !aligned) fail("No controller samples overlap the supplied PGTrace task");
    if (!destination.commit()) fail(destination.errorString());
    return records;
}
int numberOption(const QCommandLineParser& cli, const QString& name, int low, int high)
{
    bool ok;
    const int value = cli.value(name).toInt(&ok);
    if (!ok || value < low || value > high)
        fail("Invalid --" + name);
    return value;
}

int run(const QStringList& args)
{
    QCommandLineParser cli;
    cli.setApplicationDescription("Read-only ROBOGUIDE Classic capture and TCPTrace decoding");
    cli.addHelpOption();
    cli.addPositionalArgument("command", "list, probe, capture, decode, export, export-pdf or self-test");
    cli.addOptions({{QStringLiteral("frw"), "Explicit workcell candidate and selection", "path"},
        {QStringLiteral("root"), "Additional workcell search root (repeatable)", "path"},
        {QStringLiteral("pid"), "ROBOGUIDE process ID", "pid"}, {QStringLiteral("controller"), "Controller number", "id"},
        {QStringLiteral("group"), "Required motion group", "id", "1"}, {QStringLiteral("port"), "Configured R891 destination port", "port"},
        {QStringLiteral("bind"), "Local IPv4 listener address", "address", "127.0.0.1"},
        {QStringLiteral("peer"), "Expected source IPv4 address", "address", "127.0.0.1"},
        {QStringLiteral("protocol"), "Data source (udp, tcp, controller synchronous SDK, or controller-rpc diagnostic)", "protocol", "udp"},
        {QStringLiteral("endian"), "Byte order (big or little)", "endian", "big"},
        {QStringLiteral("r891-fast-clock"), "Interpret R891 timestamp as a validated ROBOGUIDE 2 ms FAST_CLOCK tick"},
        {QStringLiteral("seconds"), "Capture duration", "seconds"}, {QStringLiteral("output"), "New output directory, CSV or PDF", "path"},
        {QStringLiteral("stream-pose"), "Stream controller positions on stdout"},
        {QStringLiteral("start-program"), "Explicitly run an existing program after arming synchronous SDK capture", "name"},
        {QStringLiteral("stop-file"), "Finish capture when this file appears", "path"},
        {QStringLiteral("frames"), "Capture session frames.jsonl input", "path"},
        {QStringLiteral("csv"), "Existing capture CSV input for export-pdf", "path"},
        {QStringLiteral("bin"), "TCPTrace .bin input", "path"}, {QStringLiteral("pgx"), "Matching PGTrace .pgx input", "path"},
        {QStringLiteral("user-frame"), "Configured Cartesian reference frame", "id"}, {QStringLiteral("tool-frame"), "Configured tool frame", "id"},
        {QStringLiteral("j694-go"), "J694 GO mapped to the R891 I/O field", "index"},
        {QStringLiteral("j694-var-slot"), "J694 source in the R891 variable frame", "slot"},
        {QStringLiteral("j694-var-type"), "Variable type (i, I or f)", "type"},
        {QStringLiteral("j694-scale"), "Configured raw and speed endpoints", "rawMin,rawMax,speedMin,speedMax"}});
    if (!cli.parse(args))
        fail(cli.errorText());
    if (cli.isSet("help"))
        cli.showHelp(0);
    const auto commands = cli.positionalArguments();
    if (commands.size() != 1)
        fail("Specify one command. Use --help for options");
    const auto command = commands.front();
    const auto output = cli.value("output");
    if (command == "self-test") {
        selfTest();
        std::cout << "All native ROBOGUIDE regressions passed\n";
        return 0;
    }
    if (command == "export-pdf") {
        if (output.isEmpty() || cli.isSet("frames") == cli.isSet("csv"))
            fail("export-pdf requires --output and exactly one of --frames or --csv");
        roboguide_pdf::exportReport(cli.value(cli.isSet("csv") ? "csv" : "frames"), cli.isSet("csv"), output);
        return 0;
    }
    if (command == "export") {
        if (output.isEmpty() || !cli.isSet("frames"))
            fail("export requires --frames and --output");
        std::optional<TaskTrace> task;
        if (cli.isSet("pgx")) {
            if (!cli.isSet("bin") || !QFileInfo(cli.value("bin")).isFile())
                fail("PGTrace alignment requires its matching --bin");
            task = readTask(cli.value("pgx"));
            const auto prefix = QFileInfo(cli.value("bin")).completeBaseName() + "TSKTRC";
            if (!task->key.startsWith(prefix, Qt::CaseInsensitive) || task->end <= task->begin ||
                std::abs((task->end - task->begin) * .002 - task->duration) >= .0005)
                fail("PGTrace task key or FAST_CLOCK timing does not match");
        }
        std::cout << exportFrames(cli.value("frames"), output, task) << " rows\n";
        return 0;
    }
    if (command == "decode") {
        if (output.isEmpty() || !cli.isSet("bin"))
            fail("decode requires --bin and --output");
        std::optional<TaskTrace> task;
        if (cli.isSet("pgx")) task = readTask(cli.value("pgx"));
        std::cout << QJsonDocument(decodeTrace(cli.value("bin"), output, task)).toJson().constData();
        return 0;
    }
    if (command != "list" && command != "probe" && command != "capture")
        fail("Unknown command: " + command);
    const auto stations = discover(workcellPaths(cli), processNames());
    if (command == "list") {
        QJsonArray result;
        for (const auto& station : stations) result.append(station.json());
        std::cout << QJsonDocument(result).toJson().constData();
        return 0;
    }
    const auto station = selectStation(stations, cli);
    if (command == "probe" && !cli.isSet("port") && cli.value("protocol") != "controller") {
        QFile file(QFileInfo(station.frw).absoluteDir().filePath(QString("Robot_%1/temp/ORDERFIL.DAT").arg(station.controller)));
        const auto options = file.open(QIODevice::ReadOnly) ? file.readAll() : QByteArray{};
        const QJsonObject report{{"station", station.json()}, {"options_listed", QJsonObject{
            {"J694", options.contains("J694")}, {"R891", options.contains("R891")}}},
            {"live_status", "awaiting_configured_r891_destination"}};
        std::cout << QJsonDocument(report).toJson().constData();
        return 0;
    }
    Options options;
    if (output.isEmpty()) fail("Capture requires --output");
    options.group = numberOption(cli, "group", 1, 8);
    bool secondsValid = true;
    const auto seconds = cli.isSet("seconds") ? cli.value("seconds").toDouble(&secondsValid) : (command == "probe" ? 5.0 : 3600.0);
    if (!secondsValid || !std::isfinite(seconds) || seconds < .001 || seconds > 86400)
        fail("Invalid --seconds (expected .001 through 86400)");
    options.durationMs = int(seconds * 1000);
    options.streamPose = cli.isSet("stream-pose");
    options.stopFile = cli.value("stop-file");
    options.startProgram = cli.value("start-program");
    if (!options.startProgram.isEmpty() && cli.value("protocol") != "controller")
        fail("--start-program requires synchronous --protocol controller");
    if (cli.value("protocol") == "controller" || cli.value("protocol") == "controller-rpc") {
        if (cli.isSet("j694-go") || cli.isSet("j694-var-slot") || cli.isSet("j694-var-type") || cli.isSet("j694-scale"))
            fail("R891/J694 mapping cannot be applied to FANUC controller RPC samples");
        return cli.value("protocol") == "controller-rpc" ? captureController(station, options, output)
                                                         : captureSynchronousController(station, options, output);
    }
    options.port = numberOption(cli, "port", 1, 65535);
    if (!options.bind.setAddress(cli.value("bind")) || !options.peer.setAddress(cli.value("peer")) ||
        options.bind.protocol() != QAbstractSocket::IPv4Protocol || options.peer.protocol() != QAbstractSocket::IPv4Protocol)
        fail("Expected IPv4 addresses for --bind and --peer");
    const auto protocol = cli.value("protocol");
    const auto endian = cli.value("endian");
    if (protocol != "tcp" && protocol != "udp") fail("Invalid --protocol");
    if (endian != "big" && endian != "little") fail("Invalid --endian");
    options.tcp = protocol == "tcp";
    options.little = endian == "little";
    options.r891FastClock = cli.isSet("r891-fast-clock");
    if (cli.isSet("user-frame")) options.userFrame = numberOption(cli, "user-frame", 0, 999);
    if (cli.isSet("tool-frame")) options.toolFrame = numberOption(cli, "tool-frame", 0, 999);
    if (cli.isSet("j694-go") && cli.isSet("j694-var-slot")) fail("Select one J694 mapping");
    if (cli.isSet("j694-go")) options.speed.go = numberOption(cli, "j694-go", 1, 65535);
    if (cli.isSet("j694-var-slot")) {
        options.speed.slot = numberOption(cli, "j694-var-slot", 1, 10);
        options.speed.type = cli.value("j694-var-type");
        if (!QStringList{"i", "I", "f"}.contains(options.speed.type)) fail("Invalid --j694-var-type");
    }
    if (options.speed.go || options.speed.slot) {
        const auto scale = cli.value("j694-scale").split(',');
        double* values[] = {&options.speed.rawMin, &options.speed.rawMax, &options.speed.speedMin, &options.speed.speedMax};
        if (scale.size() != 4) fail("J694 requires four comma-separated --j694-scale values");
        for (int i = 0; i < 4; ++i) {
            bool valid;
            *values[i] = scale.at(i).toDouble(&valid);
            if (!valid || !std::isfinite(*values[i])) fail("Invalid --j694-scale value");
        }
        if (options.speed.rawMin == options.speed.rawMax) fail("J694 scale has zero raw range");
    } else if (cli.isSet("j694-scale") || cli.isSet("j694-var-type")) {
        fail("J694 scale and type require a J694 output mapping");
    }
    return capture(station, options, output);
}

} // namespace

int main(int argc, char** argv)
{
    // Only PDF export needs font and painting services from QtGui.
    bool pdf = false;
    for (int i = 1; i < argc; ++i)
        pdf |= QByteArray(argv[i]) == "export-pdf";
    std::unique_ptr<QCoreApplication> app;
    if (pdf)
        app = std::make_unique<QGuiApplication>(argc, argv);
    else
        app = std::make_unique<QCoreApplication>(argc, argv);
    SetConsoleOutputCP(CP_UTF8);
    try {
        return run(app->arguments());
    } catch (const std::exception& error) {
        std::cerr << "RoboguideCaptureBridge: " << error.what() << '\n';
        return 2;
    }
}
