#pragma once

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QFile>
#include <QHash>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPainter>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

namespace capture_preview {

inline double missingValue()
{
    return std::numeric_limits<double>::quiet_NaN();
}

struct TaskTiming {
    double startClock = missingValue();
    double endClock = missingValue();
    double durationSeconds = missingValue();
    QString key;
    QString program;

    bool valid() const
    {
        return std::isfinite(startClock) && std::isfinite(endClock) && endClock > startClock &&
               std::isfinite(durationSeconds) && durationSeconds > 0.0;
    }

    double mapClock(double clock) const
    {
        if (!valid() || !std::isfinite(clock)) return missingValue();
        return std::clamp((clock - startClock) / (endClock - startClock) * durationSeconds,
                          0.0, durationSeconds);
    }

    bool containsInterval(double begin, double end) const
    {
        return valid() && std::isfinite(begin) && std::isfinite(end) &&
               begin >= startClock && end <= endClock && end >= begin;
    }
};

inline std::optional<TaskTiming> taskTimingFromSession(const QJsonObject& session)
{
    const auto value = session.value(QStringLiteral("task_timing"));
    if (!value.isObject()) return std::nullopt;
    const auto object = value.toObject();
    TaskTiming timing;
    timing.startClock = object.value(QStringLiteral("start_tick")).toDouble(missingValue());
    timing.endClock = object.value(QStringLiteral("end_tick")).toDouble(missingValue());
    timing.durationSeconds = object.value(QStringLiteral("duration_s")).toDouble(missingValue());
    timing.key = object.value(QStringLiteral("key")).toString();
    timing.program = object.value(QStringLiteral("program")).toString();
    return timing.valid() ? std::optional<TaskTiming>(timing) : std::nullopt;
}

struct Sample {
    std::array<double,3> xyz;
    double speed;
    bool samePoll = false;
    double time = missingValue();
};

struct Track {
    QVector<Sample> points;
    bool controllerWorld = false;
    bool synchronous = false;
    int sourceFrames = 0;
    int taskFrames = 0;
    int stationary = 0;
    int speeds = 0;
    int speedOutliers = 0;
    double maximumSpeed = 0;
    double maximumReferenceSpeed = missingValue();
    double taskDuration = missingValue();
    double firstTaskTime = missingValue();
    double lastTaskTime = missingValue();
    double stationaryTime = 0;
    bool taskCoverageComplete = false;
};

struct Frame {
    std::array<double,3> xyz;
    double tick, seconds;
    double speed = missingValue();
    double pollSpeed = missingValue();
    bool allowPollSpeed = true;
    double clockBegin = missingValue();
    double clockEnd = missingValue();
    bool synchronous = false;
};

inline Track buildTrack(const QVector<Frame>& frames, const QHash<qint64,double>& speeds,
                        const std::optional<TaskTiming>& timing = std::nullopt)
{
    Track track;
    track.sourceFrames = frames.size();
    const double missing = missingValue();
    const bool hasTaskTiming = timing && timing->valid();
    if (hasTaskTiming) track.taskDuration = timing->durationSeconds;

    QVector<Frame> selected;
    selected.reserve(frames.size());
    for (auto frame : frames) {
        const double begin = std::isfinite(frame.clockBegin) ? frame.clockBegin : frame.tick;
        const double end = std::isfinite(frame.clockEnd) ? frame.clockEnd : frame.tick;
        if (hasTaskTiming) {
            if (!timing->containsInterval(begin, end)) continue;
            const double poseClock = std::isfinite(frame.tick) ? frame.tick : (begin + end) * 0.5;
            frame.seconds = timing->mapClock(poseClock);
        } else if (!std::isfinite(frame.seconds) && std::isfinite(frame.tick)) {
            frame.seconds = frame.tick * 0.002;
        }
        selected.append(frame);
    }
    track.taskFrames = selected.size();
    if (selected.isEmpty()) return track;

    QVector<double> times;
    times.reserve(selected.size());
    for (const auto& frame : selected) {
        const double time = std::isfinite(frame.seconds) ? frame.seconds :
            (std::isfinite(frame.tick) ? frame.tick * 0.002 : missing);
        times.append(time);
        if (std::isfinite(time)) {
            if (!std::isfinite(track.firstTaskTime)) track.firstTaskTime = time;
            track.lastTaskTime = time;
        }
        if (std::isfinite(frame.pollSpeed) && frame.pollSpeed > 0.0)
            track.maximumReferenceSpeed = std::isfinite(track.maximumReferenceSpeed)
                ? std::max(track.maximumReferenceSpeed, frame.pollSpeed) : frame.pollSpeed;
    }

    if (hasTaskTiming && std::isfinite(track.firstTaskTime) && std::isfinite(track.lastTaskTime))
        track.taskCoverageComplete = track.firstTaskTime <= 0.050 &&
                                     track.lastTaskTime >= track.taskDuration - 0.050;

    const auto mappedClock = [&](double clock) {
        if (!std::isfinite(clock)) return missing;
        return hasTaskTiming ? timing->mapClock(clock) : clock * 0.002;
    };

    for (int i = 0; i < selected.size(); ++i) {
        const auto& frame = selected[i];
        double distance = 0.0;
        bool changed = true;
        if (i > 0) {
            const auto& previous = selected[i - 1];
            distance = std::hypot(frame.xyz[0] - previous.xyz[0],
                                  frame.xyz[1] - previous.xyz[1],
                                  frame.xyz[2] - previous.xyz[2]);
            changed = distance > 0.001;
            if (!changed) {
                ++track.stationary;
                const double stationaryStart = times[i - 1];
                const double stationaryEnd = times[i];
                if (std::isfinite(stationaryStart) && std::isfinite(stationaryEnd) &&
                    stationaryEnd > stationaryStart)
                    track.stationaryTime += stationaryEnd - stationaryStart;
            }
        }

        double speed = missing;
        if (i > 0) {
            const auto& previous = selected[i - 1];
            double startTime = times[i - 1];
            double endTime = times[i];
            if (std::isfinite(previous.tick) && std::isfinite(frame.tick)) {
                const double poseStart = mappedClock(previous.tick);
                const double poseEnd = mappedClock(frame.tick);
                if (std::isfinite(poseStart) && std::isfinite(poseEnd)) {
                    startTime = poseStart;
                    endTime = poseEnd;
                }
            } else if (std::isfinite(previous.clockBegin) && std::isfinite(frame.clockEnd)) {
                const double fallbackStart = mappedClock(previous.clockBegin);
                const double fallbackEnd = mappedClock(frame.clockEnd);
                if (std::isfinite(fallbackStart) && std::isfinite(fallbackEnd)) {
                    startTime = fallbackStart;
                    endTime = fallbackEnd;
                }
            }
            const double span = endTime - startTime;
            if (std::isfinite(span) && span > 0.0)
                speed = changed ? distance / span : 0.0;
        }

        // CSV files without controller clocks may carry a direct speed value.
        if (!std::isfinite(speed) && !std::isfinite(frame.tick) &&
            std::isfinite(frame.speed) && frame.speed >= 0.0)
            speed = frame.speed;
        if (!std::isfinite(speed) && std::isfinite(frame.tick))
            speed = speeds.value(qint64(frame.tick), missing);
        if (!std::isfinite(speed) && frame.allowPollSpeed &&
            std::isfinite(frame.pollSpeed) && frame.pollSpeed >= 0.0)
            speed = frame.pollSpeed;

        if (std::isfinite(speed) && speed >= 0.0 &&
            std::isfinite(track.maximumReferenceSpeed) && !frame.synchronous) {
            if (speed > track.maximumReferenceSpeed + 1.0) {
                ++track.speedOutliers;
                speed = missing;
            } else {
                speed = std::min(speed, track.maximumReferenceSpeed);
            }
        }
        if (std::isfinite(speed) && speed >= 0.0) {
            ++track.speeds;
            track.maximumSpeed = std::max(track.maximumSpeed, speed);
        } else {
            speed = missing;
        }

        // Keep repeated controller frames in the timing calculation, while the
        // displayed trajectory contains one point per position change.
        if (!changed && i > 0) continue;
        track.points.append({frame.xyz, speed, false, times[i]});
    }
    return track;
}

inline Track read(QFile& file, const std::optional<TaskTiming>& timing = std::nullopt)
{
    QVector<Frame> frames;
    QHash<qint64,double> speeds;
    const double missing = missingValue();
    bool controllerWorld = false;
    bool synchronous = false;
    while (!file.atEnd()) {
        const auto row = QJsonDocument::fromJson(file.readLine()).object();
        const bool sdk = row.value("source").toString() == "fanuc_roboguide_simulation_step";
        synchronous |= sdk;
        controllerWorld |= sdk || row.value("source").toString() == "fanuc_frrobot_rpc";
        const double tick = sdk ? missing : row.value("controller_pose_clock_raw").toDouble(
            row.value("controller_position_clock_mid_raw").toDouble(
                row.value("controller_clock_raw").toDouble(missing)));
        const double seconds = row.value("pose_time_from_task_start_s").toDouble(
            row.value("controller_pose_time_from_capture_start_s").toDouble(
                row.value("controller_time_from_capture_start_s").toDouble(missing)));
        double speed = row.value("j694_predicted_speed_mm_s").toDouble(missing);
        if (!row.value("j694_scale_in_range").toBool(true)) speed = missing;
        double speedTick = tick;
        if (row.contains("controller_predicted_speed_mm_s")) {
            speed = row.value("controller_speed_clock_stable").toBool()
                ? row.value("controller_predicted_speed_mm_s").toDouble(missing) : missing;
            speedTick = row.value("controller_speed_clock_raw").toDouble(-1);
        }
        if (speedTick >= 0 && std::isfinite(speed) && speed >= 0) speeds.insert(qint64(speedTick), speed);
        const auto pos = row.value("position").toObject();
        Frame frame{{pos.value("x").toDouble(missing), pos.value("y").toDouble(missing),
                     pos.value("z").toDouble(missing)}, tick, seconds,
                    row.value("controller_actual_speed_mm_s").toDouble(missing),
                    controllerWorld ? missing : row.value("controller_predicted_speed_mm_s").toDouble(missing),
                    !controllerWorld};
        frame.clockBegin = row.value("controller_pose_clock_begin_raw").toDouble(
            row.value("controller_clock_raw").toDouble(missing));
        frame.clockEnd = row.value("controller_pose_clock_end_raw").toDouble(
            row.value("controller_clock_end_raw").toDouble(frame.clockBegin));
        frame.synchronous = sdk;
        if (std::all_of(frame.xyz.begin(), frame.xyz.end(), [](double x) { return std::isfinite(x); }))
            frames.append(frame);
    }
    auto track = buildTrack(frames, speeds, timing);
    track.controllerWorld = controllerWorld;
    track.synchronous = synchronous;
    return track;
}

} // namespace capture_preview
