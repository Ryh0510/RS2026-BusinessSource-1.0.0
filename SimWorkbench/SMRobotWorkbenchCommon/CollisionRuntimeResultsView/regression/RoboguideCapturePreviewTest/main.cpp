#include "RoboguideCaptureCsv.h"
#include <QCoreApplication>
#include <QTemporaryDir>
#include <iostream>
#include <stdexcept>

void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
void write(const QString& path, const QByteArray& bytes) {
    QFile file(path); require(file.open(QIODevice::WriteOnly), "Fixture open failed");
    require(file.write(bytes) == bytes.size(), "Fixture write failed");
}
int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        QTemporaryDir folder; require(folder.isValid(), "Temporary directory unavailable");
        const auto jsonPath = folder.filePath("poses.jsonl");
        // A deliberately asynchronous diagnostic clock advances 4 ms while the
        // pose advances 8 ms. Both JSON and CSV must retain the 8 ms pose time.
        write(jsonPath,
            "{\"source\":\"fanuc_roboguide_simulation_step\",\"simulation_time_ms\":1000,\"fast_clock_raw\":100,\"controller_pose_time_from_capture_start_s\":0,\"position\":{\"x\":0,\"y\":0,\"z\":0}}\n"
            "{\"source\":\"fanuc_roboguide_simulation_step\",\"simulation_time_ms\":1008,\"fast_clock_raw\":102,\"controller_pose_time_from_capture_start_s\":0.008,\"controller_predicted_speed_mm_s\":100,\"position\":{\"x\":3.4,\"y\":0,\"z\":0}}\n"
            "{\"source\":\"fanuc_roboguide_simulation_step\",\"simulation_time_ms\":1016,\"fast_clock_raw\":104,\"controller_pose_time_from_capture_start_s\":0.016,\"position\":{\"x\":6.8,\"y\":0,\"z\":0}}\n");
        QFile input(jsonPath); require(input.open(QIODevice::ReadOnly), "JSON input failed");
        const auto track = capture_preview::read(input);
        require(track.synchronous && track.controllerWorld && track.points.size() == 3, "SDK source/frame lost");
        require(std::abs(track.maximumSpeed - 425) < 1e-9, "SDK speed used the wrong clock or a predicted-speed cap");
        const auto csvPath = folder.filePath("poses.csv");
        write(csvPath, "source,receive_monotonic_ns,simulation_time_ms,fast_clock_raw,controller_pose_clock_raw,controller_pose_time_from_capture_start_s,controller_predicted_speed_mm_s,x_mm,y_mm,z_mm\n"
             "fanuc_roboguide_simulation_step,0,1000,100,,0,100,0,0,0\n"
             "fanuc_roboguide_simulation_step,1,1008,102,,0.008,100,3.4,0,0\n"
             "fanuc_roboguide_simulation_step,2,1016,104,,0.016,100,6.8,0,0\n");
        QFile csv(csvPath); require(csv.open(QIODevice::ReadOnly), "CSV input failed");
        QString error; const auto roundTrip = capture_preview::readCsv(csv, error);
        require(error.isEmpty() && roundTrip.synchronous && roundTrip.controllerWorld, "CSV SDK source/frame lost");
        require(std::abs(roundTrip.maximumSpeed - 425) < 1e-9, "CSV speed used the wrong clock or a predicted-speed cap");
        if (argc == 3) {
            QFile actual(QString::fromLocal8Bit(argv[1])), exported(QString::fromLocal8Bit(argv[2]));
            require(actual.open(QIODevice::ReadOnly) && exported.open(QIODevice::ReadOnly), "Live evidence unavailable");
            const auto a = capture_preview::read(actual); const auto b = capture_preview::readCsv(exported, error);
            require(error.isEmpty() && a.synchronous && b.synchronous && a.sourceFrames > 1000, "Live evidence incomplete");
            require(a.sourceFrames == b.sourceFrames && a.points.size() == b.points.size(), "Export dropped live samples");
            for (int i = 0; i < a.points.size(); ++i) {
                require(std::abs(a.points[i].time - b.points[i].time) < 1e-9, "CSV changed simulation pose time");
                if (std::isfinite(a.points[i].speed)) require(std::abs(a.points[i].speed - b.points[i].speed) < 1e-6, "CSV changed live speed");
            }
            require(a.maximumSpeed < 501 && a.speedOutliers == 0 && b.speedOutliers == 0, "Live SDK speed spike detected");
            std::cout << "Live JSON/CSV replay: " << a.sourceFrames << " samples, maximum " << a.maximumSpeed << " mm/s\n";
        }
        std::cout << "Synchronous preview and CSV regressions passed\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
