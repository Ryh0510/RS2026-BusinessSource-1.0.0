#pragma once
#include "RoboguideCapturePreview.h"
#include "../../../SMRobotApps/RoboguideCapture/RoboguideCsvRecord.h"

namespace capture_preview {
using roboguide_csv::csvRecord;
inline Track readCsv(QFile& file, QString& error)
{
    if (file.peek(3) == QByteArray::fromHex("efbbbf")) file.read(3);
    QList<QByteArray> fields;
    if (!csvRecord(file,fields)) { error = QObject::tr("CSV 表头为空或引号不完整。"); return {}; }
    for (auto& name : fields) name = name.toLower();
    const auto column = [&](std::initializer_list<const char*> names) {
        for (const char* name : names) { const int i = fields.indexOf(name); if (i >= 0) return i; }
        return -1;
    };
    const int x = column({"x_mm","inferred_x_mm","x"});
    const int y = column({"y_mm","inferred_y_mm","y"});
    const int z = column({"z_mm","inferred_z_mm","z"});
    if (std::min({x,y,z}) < 0) { error = QObject::tr("CSV 需要 X、Y、Z 三列坐标（毫米）。"); return {}; }
    const int tick = column({"controller_pose_clock_raw", "controller_position_clock_mid_raw", "controller_clock_raw"}),
              clockBegin = column({"controller_pose_clock_begin_raw", "controller_clock_raw"}),
              clockEnd = column({"controller_pose_clock_end_raw", "controller_clock_end_raw"}),
              speedTick = column({"controller_speed_clock_raw"});
    const int stable = column({"controller_speed_clock_stable"}), inRange = column({"j694_scale_in_range"});
    const int actualController = column({"controller_actual_speed_mm_s"}),
              predictedController = column({"controller_predicted_speed_mm_s"}),
              j694 = column({"j694_predicted_speed_mm_s"});
    const int speed = column({"translation_speed_from_prev_mm_s","derived_speed_mm_s","speed_mm_s"});
    const bool captureClock = tick >= 0 || column({"receive_monotonic_ns"}) >= 0;
    const int seconds = column({"controller_pose_time_from_capture_start_s","time_from_axfutj_start_s","time_from_task_start_s","controller_time_from_capture_start_s","time_s"});
    const double missing = std::numeric_limits<double>::quiet_NaN();
    const auto number = [&](int index) {
        bool ok = false;
        const double value = fields.value(index).toDouble(&ok);
        return ok && std::isfinite(value) ? value : missing;
    };
    const int source = column({"source"});
    bool controllerWorld = false;
    bool synchronous = false;
    QVector<Frame> frames;
    QHash<qint64,double> speeds;
    std::optional<TaskTiming> timing;
    const int taskStart = column({"task_start_clock_raw"}), taskEnd = column({"task_end_clock_raw"}),
              taskDuration = column({"task_duration_s"});
    while (!file.atEnd()) {
        if (!csvRecord(file,fields)) { error = QObject::tr("CSV 数据行的引号不完整。"); return {}; }
        const bool sdk = fields.value(source) == "fanuc_roboguide_simulation_step";
        synchronous |= sdk;
        controllerWorld |= sdk || fields.value(source) == "fanuc_frrobot_rpc";
        const double poseTick = sdk ? missing : number(tick), observedTick = number(speedTick);
        double direct = number(speed);
        const double actualMeasured = number(actualController), predicted = number(predictedController), mapped = number(j694);
        if (std::isfinite(actualMeasured) && std::isfinite(poseTick))
            speeds.insert(qint64(poseTick),actualMeasured);
        if (std::isfinite(mapped) && fields.value(inRange) != "false") {
            if (std::isfinite(poseTick)) speeds.insert(qint64(poseTick),mapped);
            else direct = mapped;
        }
        Frame frame{{number(x),number(y),number(z)},std::isfinite(poseTick) ? poseTick : missing,
                    sdk || !captureClock ? number(seconds) : missing,
                    std::isfinite(actualMeasured) ? actualMeasured : direct,
                    predicted};
        frame.clockBegin = std::isfinite(number(clockBegin)) ? number(clockBegin) : poseTick;
        frame.clockEnd = std::isfinite(number(clockEnd)) ? number(clockEnd) : frame.clockBegin;
        frame.synchronous = sdk;
        if (sdk) frame.allowPollSpeed = false;
        if (!timing && std::isfinite(number(taskStart)) && std::isfinite(number(taskEnd)) &&
            std::isfinite(number(taskDuration))) {
            TaskTiming candidate;
            candidate.startClock = number(taskStart);
            candidate.endClock = number(taskEnd);
            candidate.durationSeconds = number(taskDuration);
            if (candidate.valid()) timing = candidate;
        }
        if (std::all_of(frame.xyz.begin(),frame.xyz.end(),[](double v){return std::isfinite(v);})) frames.append(frame);
    }
    if (frames.isEmpty()) error = QObject::tr("CSV 中没有有效的 XYZ 坐标。");
    auto track = buildTrack(frames,speeds,timing);
    track.controllerWorld = controllerWorld;
    track.synchronous = synchronous;
    return track;
}
}
