#include "RoboguideSpeedPdf.h"
#include "RoboguideCsvRecord.h"

#include <QFileInfo>
#include <QFont>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPageLayout>
#include <QPainter>
#include <QPainterPath>
#include <QPdfWriter>
#include <QSaveFile>
#include <QVector>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace roboguide_pdf {
namespace {
const double missing = std::numeric_limits<double>::quiet_NaN();
const std::array<const char*, 9> axes{"x", "y", "z", "j1", "j2", "j3", "j4", "j5", "j6"};
const std::array<const char*, 4> clocks{"simulation_time_ms", "controller_pose_time_from_capture_start_s",
                                        "controller_clock_us", "time_s"};
const std::array<double, 4> clockScale{.001, 1, .000001, 1};
const std::array<QColor, 6> colors{QColor("#185FA5"), QColor("#16815E"), QColor("#B96819"),
                                   QColor("#9F4376"), QColor("#6656A1"), QColor("#087D88")};
const std::array<Qt::PenStyle, 6> styles{Qt::SolidLine, Qt::DashLine, Qt::DashDotLine,
                                        Qt::DotLine, Qt::DashDotDotLine, Qt::DashLine};
const QColor red("#C63138"), ink("#192F40"), muted("#476574"), light("#D8E0E3");

[[noreturn]] void fail(const QString& message)
{
    throw std::runtime_error(message.toUtf8().constData());
}

struct Frame {
    std::array<double, 9> position;
    std::array<double, 4> time;
};

struct Interval {
    double time;
    double step;
    std::array<double, 7> values;
    bool startsSegment;
};

struct Report {
    QVector<Interval> intervals;
    QVector<Interval> accelerations;
    QVector<Interval> jerks;
    std::array<double, 7> minimum{}, maximum{};
    std::array<double, 7> accelerationMinimum{}, accelerationMaximum{};
    std::array<double, 7> jerkMinimum{}, jerkMaximum{};
    double maxAcceleration = 0;
    int peakAccelerationJoint = 1;
    double maxJerk = 0;
    int peakJerkJoint = 1;
    int frames = 0;
    int clock = -1;
    double duration = 0;
    double minStep = std::numeric_limits<double>::infinity();
    double maxStep = 0;

    Report()
    {
        minimum.fill(std::numeric_limits<double>::infinity());
        maximum.fill(-std::numeric_limits<double>::infinity());
        accelerationMinimum.fill(std::numeric_limits<double>::infinity());
        accelerationMaximum.fill(-std::numeric_limits<double>::infinity());
        jerkMinimum.fill(std::numeric_limits<double>::infinity());
        jerkMaximum.fill(-std::numeric_limits<double>::infinity());
    }
};

Report readReport(QFile& file, bool csv)
{
    QList<QByteArray> fields;
    int line = 0;
    std::array<int, axes.size()> axisColumns{};
    std::array<int, clocks.size()> clockColumns{};
    if (csv) {
        if (file.peek(3) == QByteArray::fromHex("efbbbf")) file.read(3);
        if (!roboguide_csv::csvRecord(file, fields)) fail(QStringLiteral("CSV 表头为空或格式错误。"));
        ++line;
        for (auto& field : fields) field = field.toLower();
        for (size_t i = 0; i < axes.size(); ++i) {
            axisColumns[i] = i < 3 ? fields.indexOf(QByteArray(axes[i]) + "_mm") : -1;
            if (axisColumns[i] < 0) axisColumns[i] = fields.indexOf(axes[i]);
        }
        for (size_t i = 0; i < clocks.size(); ++i) clockColumns[i] = fields.indexOf(clocks[i]);
    }

    Report report;
    Frame previous{};
    double origin = missing, previousTime = missing, lastTime = missing;
    bool previousIntervalValid = false;
    bool previousAccelerationValid = false;
    while (!file.atEnd()) {
        ++line;
        Frame frame;
        if (csv) {
            if (!roboguide_csv::csvRecord(file, fields))
                fail(QStringLiteral("CSV 第 %1 条记录格式错误。").arg(line));
            if (fields.size() == 1 && fields.front().isEmpty()) continue;
            const auto cell = [&](int column) {
                bool ok = false;
                const auto value = fields.value(column).toDouble(&ok);
                return ok && std::isfinite(value) ? value : missing;
            };
            for (size_t i = 0; i < axes.size(); ++i) frame.position[i] = cell(axisColumns[i]);
            for (size_t i = 0; i < clocks.size(); ++i) frame.time[i] = cell(clockColumns[i]);
        } else {
            const auto row = file.readLine().trimmed();
            if (row.isEmpty()) continue;
            const auto document = QJsonDocument::fromJson(row);
            if (!document.isObject()) fail(QStringLiteral("采集记录第 %1 行格式错误。").arg(line));
            const auto object = document.object();
            const auto position = object.value("position").toObject();
            for (size_t i = 0; i < axes.size(); ++i) frame.position[i] = position.value(axes[i]).toDouble(missing);
            for (size_t i = 0; i < clocks.size(); ++i) frame.time[i] = object.value(clocks[i]).toDouble(missing);
        }
        ++report.frames;
        if (report.clock < 0) {
            for (size_t i = 0; i < clocks.size(); ++i) {
                if (!std::isfinite(frame.time[i])) continue;
                report.clock = int(i);
                origin = frame.time[i];
                break;
            }
        }
        if (report.clock < 0) continue;
        const double rawTime = frame.time[report.clock];
        const double time = (rawTime - origin) * clockScale[report.clock];
        if (std::isfinite(time)) {
            if (time < lastTime) fail(QStringLiteral("第 %1 条记录的采集时间倒退，无法计算速度。").arg(line));
            lastTime = time;
            report.duration = time;
        }
        const double step = (rawTime - previousTime) * clockScale[report.clock];
        bool intervalValid = false;
        if (std::isfinite(step) && step > 0) {
            Interval interval{time, step, {}, !previousIntervalValid};
            std::array<double, axes.size()> delta;
            for (size_t i = 0; i < delta.size(); ++i)
                delta[i] = (frame.position[i] - previous.position[i]) / step;
            interval.values[0] = std::hypot(delta[0], delta[1], delta[2]);
            std::copy(delta.begin() + 3, delta.end(), interval.values.begin() + 1);
            intervalValid = std::all_of(interval.values.begin(), interval.values.end(),
                                        [](double v) { return std::isfinite(v); });
            if (intervalValid) {
                for (size_t i = 0; i < interval.values.size(); ++i) {
                    report.minimum[i] = std::min(report.minimum[i], interval.values[i]);
                    report.maximum[i] = std::max(report.maximum[i], interval.values[i]);
                }
                report.minStep = std::min(report.minStep, step);
                report.maxStep = std::max(report.maxStep, step);
                if (previousIntervalValid) {
                    const auto& prior = report.intervals.back();
                    const double midpointDistance = (prior.step + step) / 2;
                    const double currentVelocityTime = time - step * .5;
                    const double priorVelocityTime = prior.time - prior.step * .5;
                    Interval acceleration{(currentVelocityTime + priorVelocityTime) * .5, 0, {}, prior.startsSegment};
                    for (int j = 1; j <= 6; ++j)
                        acceleration.values[j] = (interval.values[j] - prior.values[j]) / midpointDistance;
                    if (std::all_of(acceleration.values.begin(), acceleration.values.end(),
                                    [](double v) { return std::isfinite(v); })) {
                        for (int j = 1; j <= 6; ++j) {
                            report.accelerationMinimum[j] = std::min(report.accelerationMinimum[j], acceleration.values[j]);
                            report.accelerationMaximum[j] = std::max(report.accelerationMaximum[j], acceleration.values[j]);
                            const double magnitude = std::abs(acceleration.values[j]);
                            if (magnitude > report.maxAcceleration) {
                                report.maxAcceleration = magnitude;
                                report.peakAccelerationJoint = j;
                            }
                        }
                        if (previousAccelerationValid) {
                            const auto& priorAcceleration = report.accelerations.back();
                            const double accelerationStep = acceleration.time - priorAcceleration.time;
                            if (accelerationStep > 0 && std::isfinite(accelerationStep)) {
                                Interval jerk{acceleration.time, 0, {}, priorAcceleration.startsSegment};
                                for (int j = 1; j <= 6; ++j)
                                    jerk.values[j] = (acceleration.values[j] - priorAcceleration.values[j]) / accelerationStep;
                                if (std::all_of(jerk.values.begin(), jerk.values.end(),
                                                [](double v) { return std::isfinite(v); })) {
                                    for (int j = 1; j <= 6; ++j) {
                                        report.jerkMinimum[j] = std::min(report.jerkMinimum[j], jerk.values[j]);
                                        report.jerkMaximum[j] = std::max(report.jerkMaximum[j], jerk.values[j]);
                                        const double magnitude = std::abs(jerk.values[j]);
                                        if (magnitude > report.maxJerk) {
                                            report.maxJerk = magnitude;
                                            report.peakJerkJoint = j;
                                        }
                                    }
                                    report.jerks.append(jerk);
                                }
                            }
                        }
                        report.accelerations.append(acceleration);
                        previousAccelerationValid = true;
                    } else {
                        previousAccelerationValid = false;
                    }
                } else {
                    previousAccelerationValid = false;
                }
                report.intervals.append(interval);
            } else {
                previousAccelerationValid = false;
            }
        }
        previousIntervalValid = intervalValid;
        previous = frame;
        previousTime = rawTime;
    }
    if (file.error() != QFileDevice::NoError) fail(file.errorString());
    if (report.intervals.isEmpty())
        fail(QStringLiteral("未找到有效的速度区间。需要至少两帧连续记录，且具有递增时间、XYZ 和 J1～J6。"));
    return report;
}

void text(QPainter& painter, QRectF box, const QString& value, qreal size = 11,
          QColor color = muted, int alignment = Qt::AlignLeft, bool bold = false)
{
    QFont font(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(size);
    font.setBold(bold);
    painter.setFont(font);
    painter.setPen(color);
    painter.drawText(box, alignment | Qt::AlignVCenter, value);
}

double niceStep(double range, int marks)
{
    const double raw = range / marks;
    const double power = std::pow(10, std::floor(std::log10(raw)));
    const double fraction = raw / power;
    return power * (fraction <= 1 ? 1 : fraction <= 2 ? 2 : fraction <= 5 ? 5 : 10);
}

QString number(double value)
{
    return QString::number(value, 'g', 6);
}

struct Plot {
    QRectF box;
    double duration;
    double jointLimit;
    double tcpLimit;

    qreal x(double t) const { return box.left() + t / duration * box.width(); }
    qreal jointY(double w) const { return box.center().y() - w / jointLimit * box.height() / 2; }
    qreal tcpY(double v) const { return box.bottom() - v / tcpLimit * box.height(); }

    void grid(QPainter& painter, int marks, bool xLabels = true) const
    {
        const double xStep = niceStep(duration, 11);
        for (int i = 0; i <= std::floor(duration / xStep + 1e-8); ++i) {
            const auto px = x(i * xStep);
            painter.setPen(QPen(light, .6));
            painter.drawLine(QPointF(px, box.top()), QPointF(px, box.bottom()));
            if (xLabels)
                text(painter, {px - 23, box.bottom() + 4, 46, 16}, number(i * xStep), 9, muted, Qt::AlignHCenter);
        }
        for (int i = -marks; i <= marks; ++i) {
            const auto value = i * jointLimit / marks;
            const auto py = jointY(value);
            painter.setPen(QPen(i == 0 ? QColor("#899AA3") : light, .65));
            painter.drawLine(QPointF(box.left(), py), QPointF(box.right(), py));
            text(painter, {box.left() - 59, py - 9, 52, 18}, number(value), 9, muted, Qt::AlignRight);
        }
        painter.setPen(QPen(QColor("#A6B3BC"), .7));
        painter.drawRect(box);
    }

    void line(QPainter& painter, const QVector<Interval>& points, int channel, const QPen& pen) const
    {
        painter.save();
        painter.setClipRect(box);
        painter.setPen(pen);
        QPainterPath path;
        for (int i = 0; i < points.size(); ++i) {
            const auto& point = points.at(i);
            const QPointF xy(x(point.time), channel == 0 ? tcpY(point.values[0]) : jointY(point.values[channel]));
            if (point.startsSegment) {
                path.moveTo(xy);
                if (i + 1 == points.size() || points.at(i + 1).startsSegment)
                    painter.drawPoint(xy);
            } else {
                path.lineTo(xy);
            }
        }
        painter.drawPath(path);
        painter.restore();
    }
};

void heading(QPainter& painter, const Report& report, const QString& title, int page)
{
    text(painter, {65, 37, 950, 45}, title, 25, ink, Qt::AlignLeft, true);
    text(painter, {1030, 41, 95, 30}, QStringLiteral("%1 / 4").arg(page), 10, muted, Qt::AlignRight);
    const QString step = std::abs(report.maxStep - report.minStep) < 1e-9
        ? number(report.maxStep * 1000)
        : QStringLiteral("%1～%2").arg(number(report.minStep * 1000), number(report.maxStep * 1000));
    text(painter, {65, 90, 1060, 23}, QStringLiteral("ROBOGUIDE   /   %1 帧   ·   %2 个有效速度区间   ·   采样间隔 %3 ms   ·   全程 %4 s")
        .arg(report.frames).arg(report.intervals.size()).arg(step, QString::number(report.duration, 'f', 3)));
}

void verticalLabel(QPainter& painter, qreal x, qreal y, const QString& label, QColor color)
{
    painter.save();
    painter.translate(x, y);
    painter.rotate(-90);
    text(painter, {-150, -10, 300, 20}, label, 11, color, Qt::AlignHCenter);
    painter.restore();
}

void drawReport(QPdfWriter& pdf, const Report& report)
{
    QPainter painter;
    if (!painter.begin(&pdf)) fail(QStringLiteral("无法开始绘制 PDF。"));
    painter.setRenderHint(QPainter::Antialiasing);
    double maxJoint = 0;
    int peakJoint = 1;
    for (int j = 1; j <= 6; ++j) {
        const double peak = std::max(std::abs(report.minimum[j]), std::abs(report.maximum[j]));
        if (peak > maxJoint) { maxJoint = peak; peakJoint = j; }
    }
    const auto tickScale = [](double peak) {
        const double step = niceStep(std::max(1., peak) * 1.03, 5);
        const int ticks = std::max(1, int(std::ceil(peak * 1.03 / step)));
        return std::pair<double, int>(step * ticks, ticks);
    };
    const auto [jointLimit, jointTicks] = tickScale(maxJoint);
    const auto [accelLimit, accelTicks] = tickScale(report.maxAcceleration);
    const auto [jerkLimit, jerkTicks] = tickScale(report.maxJerk);
    const double tcpStep = niceStep(std::max(500., report.maximum[0]), 6);
    const double tcpLimit = std::max(500., report.maximum[0]) + .45 * tcpStep;
    const QString xLabel = report.clock == 0 ? QStringLiteral("仿真时间（s，采集首个时间戳为 0）")
                                            : QStringLiteral("采集数据时间（s，首个时间戳为 0）");
    const auto drawOverview = [&](const QVector<Interval>& joints, double limit, int ticks, const QString& jointLabel) {
        Plot overview{{87, 178, 1016, 475}, report.duration, limit, tcpLimit};
        overview.grid(painter, ticks);
        for (int i = 0; i <= std::floor(tcpLimit / tcpStep); ++i)
            text(painter, {1111, overview.tcpY(i * tcpStep) - 9, 52, 18}, number(i * tcpStep), 9, red);
        verticalLabel(painter, 20, overview.box.center().y(), jointLabel, muted);
        verticalLabel(painter, 1172, overview.box.center().y(), QStringLiteral("TCP 末端速度（mm/s）"), red);
        painter.setPen(QPen(ink, 1, Qt::DashLine));
        painter.drawLine(QPointF(overview.box.left(), overview.tcpY(500)), QPointF(overview.box.right(), overview.tcpY(500)));
        for (int j = 0; j < 6; ++j) overview.line(painter, joints, j + 1, QPen(colors[j], 1.15, styles[j]));
        overview.line(painter, report.intervals, 0, QPen(red, 1.7));
        const auto legend = [&](int x, const QString& label, const QPen& pen) {
            painter.setPen(pen);
            painter.drawLine(x, 145, x + 26, 145);
            text(painter, {double(x + 32), 133, 142, 24}, label, 10, ink);
        };
        legend(238, QStringLiteral("TCP 末端速度"), QPen(red, 1.7));
        legend(362, QStringLiteral("500 mm/s 参考线"), QPen(ink, 1, Qt::DashLine));
        for (int j = 0; j < 6; ++j)
            legend(510 + 74 * j, QStringLiteral("J%1").arg(j + 1), QPen(colors[j], 1.15, styles[j]));
        text(painter, {87, 680, 1016, 24}, xLabel, 11, muted, Qt::AlignHCenter);
    };
    heading(painter, report, QStringLiteral("TCP 末端速度与六轴关节速度"), 1);
    drawOverview(report.intervals, jointLimit, jointTicks, QStringLiteral("关节角速度（°/s）"));
    text(painter, {87, 726, 385, 28}, QStringLiteral("TCP 峰值   %1 mm/s").arg(report.maximum[0], 0, 'f', 3), 15, red);
    text(painter, {470, 726, 610, 28}, QStringLiteral("最大关节角速度绝对值   J%1   %2 °/s").arg(peakJoint).arg(maxJoint, 0, 'f', 3), 15, ink);
    text(painter, {87, 776, 1016, 24}, QStringLiteral("速度取相邻两帧的位置差或关节角差除以时间差，标在区间结束时刻。"));

    if (!pdf.newPage()) fail(QStringLiteral("无法创建 PDF 新页面。"));
    heading(painter, report, QStringLiteral("六轴关节速度、加速度与加加速度"), 2);
    text(painter, {65, 119, 1040, 23}, QStringLiteral("每个关节单独显示三种量；实线为速度，虚线为加速度，点划线为加加速度。"));
    const auto metricBand = [&](const QRectF& box, const QVector<Interval>& points, int channel,
                                double limit, int ticks, const QString& label, const QPen& pen, bool xLabels) {
        Plot metric{{box.left(), box.top(), box.width(), box.height()}, report.duration, limit, tcpLimit};
        metric.grid(painter, ticks, xLabels);
        metric.line(painter, points, channel, pen);
        text(painter, {box.left() + 7, box.top() + 2, 190, 17}, label, 9, pen.color(), Qt::AlignLeft, true);
    };
    for (int j = 0; j < 6; ++j) {
        const double left = j % 2 ? 660 : 87;
        const double top = 164 + (j / 2) * 211;
        text(painter, {left, top - 23, 83, 20}, QStringLiteral("J%1").arg(j + 1), 12, colors[j], Qt::AlignLeft, true);
        text(painter, {left + 150, top - 23, 293, 20}, QStringLiteral("速度范围 %1～%2 °/s")
            .arg(report.minimum[j + 1], 0, 'f', 1).arg(report.maximum[j + 1], 0, 'f', 1), 9, muted, Qt::AlignRight);
        metricBand({left, top, 443, 49}, report.intervals, j + 1, jointLimit, 2,
                   QStringLiteral("速度（°/s）"), QPen(colors[j], 1.15, Qt::SolidLine), false);
        metricBand({left, top + 59, 443, 49}, report.accelerations, j + 1, accelLimit, 2,
                   QStringLiteral("加速度（°/s²）"), QPen(colors[j], 1.05, Qt::DashLine), false);
        metricBand({left, top + 118, 443, 49}, report.jerks, j + 1, jerkLimit, 2,
                   QStringLiteral("加加速度（°/s³）"), QPen(colors[j], 1.05, Qt::DashDotLine), true);
    }
    text(painter, {87, 805, 1010, 20}, QStringLiteral("时间字段   %1   ·   各阶导数均使用相邻有效仿真时间差计算。")
        .arg(QString::fromLatin1(clocks[report.clock])), 10, muted);
    if (!pdf.newPage()) fail(QStringLiteral("无法创建 PDF 新页面。"));
    heading(painter, report, QStringLiteral("TCP 末端速度与六轴关节加速度"), 3);
    drawOverview(report.accelerations, accelLimit, accelTicks, QStringLiteral("关节角加速度（°/s²）"));
    if (report.accelerations.isEmpty()) {
        text(painter, {87, 726, 1016, 28}, QStringLiteral("至少需要三个连续有效帧才能计算关节加速度。"), 13, ink);
    } else {
        text(painter, {87, 726, 1016, 28}, QStringLiteral("最大关节角加速度绝对值   J%1   %2 °/s²     ·     %3 个有效加速度样本")
            .arg(report.peakAccelerationJoint).arg(report.maxAcceleration, 0, 'f', 3).arg(report.accelerations.size()), 15, ink);
    }
    text(painter, {87, 776, 1016, 24}, QStringLiteral("角加速度为相邻两段角速度之差除以两段中点的时间差，曲线标在这两段共用的帧时刻。"));
    if (!pdf.newPage()) fail(QStringLiteral("无法创建 PDF 新页面。"));
    heading(painter, report, QStringLiteral("TCP 末端速度与六轴关节加加速度"), 4);
    drawOverview(report.jerks, jerkLimit, jerkTicks, QStringLiteral("关节角加加速度（°/s³）"));
    if (report.jerks.isEmpty()) {
        text(painter, {87, 726, 1016, 28}, QStringLiteral("至少需要四个连续有效帧才能计算关节加加速度。"), 13, ink);
    } else {
        text(painter, {87, 726, 1016, 28}, QStringLiteral("最大关节角加加速度绝对值   J%1   %2 °/s³     ·     %3 个有效加加速度样本")
            .arg(report.peakJerkJoint).arg(report.maxJerk, 0, 'f', 3).arg(report.jerks.size()), 15, ink);
    }
    text(painter, {87, 776, 1016, 24}, QStringLiteral("加加速度为相邻两段角加速度之差除以两段加速度样本的实际时间差。"));
    if (!painter.end()) fail(QStringLiteral("无法完成 PDF 绘制。"));
}
} // namespace

void exportReport(const QString& input, bool csv, const QString& output)
{
    const QFileInfo sourceInfo(input), destinationInfo(output);
    if (sourceInfo.absoluteFilePath().compare(destinationInfo.absoluteFilePath(), Qt::CaseInsensitive) == 0 ||
        (destinationInfo.exists() && sourceInfo.canonicalFilePath().compare(destinationInfo.canonicalFilePath(), Qt::CaseInsensitive) == 0))
        fail(QStringLiteral("PDF 目标不能覆盖采集源文件。"));
    QFile source(input);
    if (!source.open(QIODevice::ReadOnly)) fail(QStringLiteral("无法读取 %1。%2").arg(input, source.errorString()));
    const auto report = readReport(source, csv);
    QSaveFile destination(output);
    const auto outputError = [&] { return QStringLiteral("无法保存 %1。%2").arg(output, destination.errorString()); };
    if (!destination.open(QIODevice::WriteOnly)) fail(outputError());
    {
        QPdfWriter pdf(&destination);
        pdf.setTitle(QStringLiteral("ROBOGUIDE 末端与关节速度"));
        pdf.setCreator(QStringLiteral("RWS ROBOGUIDE Capture Bridge"));
        pdf.setResolution(72);
        pdf.setPageLayout(QPageLayout(QPageSize(QPageSize::A3), QPageLayout::Landscape, QMarginsF()));
        drawReport(pdf, report);
    }
    if (destination.error() != QFileDevice::NoError || !destination.commit()) fail(outputError());
}
} // namespace roboguide_pdf
