#include <QTemporaryDir>
#include <QSettings>
#include "MainWindow.h"
#include "RobotViewport.h"
#include <InterprocessCommunication/RwsPythonBridge.h>
#include "regression/PlaybackWindowProfile.h"
#include "RobotQtViewerBuiltWorkbenchCatalog.h"
#include "RobotQtViewerTheme.h"
#include "RobotQtViewerWorkbenchPlugin.h"

#include <CustomLog/CustomLog.h>
#include <SimulationProject/RuntimePaths.h>
#include <data_path.h>

#include <QApplication>
#include <QByteArray>
#include <QIcon>
#include <QMessageBox>
#include <QSurfaceFormat>
#include <QTimer>

#ifdef Q_OS_WIN
#include "RobotQtViewerResource.h"

#include <windows.h>
#endif

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

namespace
{
    struct PlatformStartupContext
    {
        robot_qt_viewer::RobotQtViewerWorkbenchPackageRegistry catalog;
        robot_qt_viewer::RobotQtViewerPlatformProfile profile;
        robot_qt_viewer::RobotQtViewerResolvedPlatformComposition composition;
        std::filesystem::path profilesDirectory;
        std::filesystem::path selectionPath;
        std::unique_ptr<robot_qt_viewer::RobotQtViewerWorkbenchPluginLoader> pluginLoader;
    };

    void initializeLogging()
    {
        std::map<std::string, std::pair<bool, bool>> logInfo = {
            {"rs2026", {true, true}},
            {"SMRobot", {true, true}},
            {"RobotIO", {true, true}},
            {"AssetCore", {true, true}},
            {"asset.model", {true, true}},
            {"render.geometry", {true, true}},
            {"collision.geometry", {true, true}},
        };

        CustomLog::init(logInfo);
        CustomLog::set_level(CustomLog::Level::debug);
        CustomLog::rotate_all();
    }

    std::string argumentValue(int argc, char* argv[], const std::string& name)
    {
        for(int i = 1; i + 1 < argc; ++i) {
            if(argv[i] != nullptr && name == argv[i]) {
                return argv[i + 1] != nullptr ? argv[i + 1] : std::string();
            }
        }
        return std::string();
    }

    int intArgumentValue(int argc, char* argv[], const std::string& name, int fallback)
    {
        const std::string value = argumentValue(argc, argv, name);
        if(value.empty()) {
            return fallback;
        }
        try {
            return std::stoi(value);
        } catch(...) {
            return fallback;
        }
    }

    bool hasArgument(int argc, char* argv[], const std::string& name)
    {
        for(int i = 1; i < argc; ++i) {
            if(argv[i] != nullptr && name == argv[i]) {
                return true;
            }
        }
        return false;
    }

    std::filesystem::path utf8Path(const QString& value)
    {
        const QByteArray utf8 = value.toUtf8();
        return std::filesystem::u8path(utf8.constData());
    }

    PlatformStartupContext loadPlatformStartupContext(int argc, char* argv[])
    {
        PlatformStartupContext context;
        QString catalogError;
        context.catalog = robot_qt_viewer::makeRobotQtViewerBuiltWorkbenchCatalog(&catalogError);
        if(!catalogError.isEmpty()) {
            throw std::runtime_error(catalogError.toStdString());
        }

        context.pluginLoader =
            std::make_unique<robot_qt_viewer::RobotQtViewerWorkbenchPluginLoader>();
        QStringList pluginDiagnostics;
        context.pluginLoader->discover(
            simulation_project::RuntimePaths::applicationRoot() / "workbenches",
            context.catalog,
            &pluginDiagnostics);
        for(const QString& diagnostic : pluginDiagnostics) {
            LOG_WARNING("rs2026") << diagnostic.toStdString();
        }

        const std::filesystem::path configRoot =
            simulation_project::RuntimePaths::applicationRoot() / "config";
        context.profilesDirectory = configRoot / "platforms";
        context.selectionPath = configRoot / "simulation-platform.json";
        const std::string requestedArgument =
            argumentValue(argc, argv, "--platform-profile");
        const bool hasExplicitProfile = !requestedArgument.empty();
        QString requested = QString::fromUtf8(requestedArgument.c_str());
        if(!hasExplicitProfile) {
            robot_qt_viewer::RobotQtViewerPlatformSelection selection;
            QString selectionError;
            if(robot_qt_viewer::RobotQtViewerPlatformProfileIo::loadSelection(
                   context.selectionPath, &selection, &selectionError)) {
                requested = selection.profileId;
            } else {
                requested = QStringLiteral("base-robot");
                LOG_WARNING("rs2026")
                    << "Simulation platform selection is unavailable; using base-robot. "
                    << selectionError.toStdString();
            }
        }
        const auto resolveProfilePath = [&](const QString& profileReference) {
            if(profileReference.endsWith(QStringLiteral(".json"), Qt::CaseInsensitive) ||
                profileReference.contains(QLatin1Char('/')) ||
                profileReference.contains(QLatin1Char('\\'))) {
                std::filesystem::path path = utf8Path(profileReference);
                if(path.is_relative()) {
                    path = std::filesystem::current_path() / path;
                }
                return path;
            }
            return context.profilesDirectory /
                utf8Path(profileReference + QStringLiteral(".platform.json"));
        };

        std::filesystem::path profilePath = resolveProfilePath(requested);
        QString profileError;
        if(!robot_qt_viewer::RobotQtViewerPlatformProfileIo::loadProfile(
               profilePath, &context.profile, &profileError)) {
            if(hasExplicitProfile) {
                throw std::runtime_error(profileError.toStdString());
            }
            LOG_WARNING("rs2026") << "Selected Product Profile is unavailable; falling back to base-robot. "
                << profileError.toStdString();
            if(requested != QStringLiteral("base-robot")) {
                profilePath = resolveProfilePath(QStringLiteral("base-robot"));
                robot_qt_viewer::RobotQtViewerPlatformProfileIo::loadProfile(
                    profilePath, &context.profile, &profileError);
            }
            if(context.profile.id.isEmpty()) {
                context.profile =
                    robot_qt_viewer::makeRobotQtViewerBuiltInBaseProfile(context.catalog);
                LOG_WARNING("rs2026")
                    << "Shipped base-robot Product Profile is unavailable; using the built-in fallback. "
                    << profileError.toStdString();
            }
        }
        context.composition = robot_qt_viewer::RobotQtViewerPlatformProfileResolver::resolve(
            context.catalog, context.profile);
        if(!context.composition.succeeded()) {
            if(hasExplicitProfile) {
                throw std::runtime_error(context.composition.diagnosticText().toStdString());
            }
            LOG_WARNING("rs2026")
                << "Selected Product Profile cannot be composed; using the built-in fallback. "
                << context.composition.diagnosticText().toStdString();
            context.profile =
                robot_qt_viewer::makeRobotQtViewerBuiltInBaseProfile(context.catalog);
            context.composition = robot_qt_viewer::RobotQtViewerPlatformProfileResolver::resolve(
                context.catalog, context.profile);
            if(!context.composition.succeeded()) {
                throw std::runtime_error(context.composition.diagnosticText().toStdString());
            }
        }
        QString applyError;
        if(!context.catalog.setEnabledWorkbenchIds(
               context.composition.enabledWorkbenchIds, &applyError)) {
            throw std::runtime_error(applyError.toStdString());
        }
        QString pluginError;
        if(!context.pluginLoader->loadEnabled(
               context.composition.enabledWorkbenchIds, context.catalog, &pluginError)) {
            if(hasExplicitProfile) {
                throw std::runtime_error(pluginError.toStdString());
            }
            LOG_WARNING("rs2026")
                << "Selected Product Profile plugin load failed; using the built-in fallback. "
                << pluginError.toStdString();
            context.profile =
                robot_qt_viewer::makeRobotQtViewerBuiltInBaseProfile(context.catalog);
            context.composition = robot_qt_viewer::RobotQtViewerPlatformProfileResolver::resolve(
                context.catalog, context.profile);
            if(!context.composition.succeeded() ||
                !context.catalog.setEnabledWorkbenchIds(
                    context.composition.enabledWorkbenchIds, &applyError)) {
                throw std::runtime_error(
                    context.composition.succeeded()
                        ? applyError.toStdString()
                        : context.composition.diagnosticText().toStdString());
            }
        }
        return context;
    }

    bool isAuthorizationFailure(const std::exception& error)
    {
        return std::string(error.what()).find("authorization failed") != std::string::npos;
    }

    void reportStartupFailure(const std::exception& error, bool showDialog)
    {
        const bool authorizationFailure = isAuthorizationFailure(error);
        const QString message = authorizationFailure
            ? QStringLiteral("This computer is not authorized.")
            : QStringLiteral("RobotQtViewer failed to start.");

        LOG_ERROR("rs2026") << message.toStdString() << " " << error.what();
        std::cerr << message.toStdString() << " " << error.what() << '\n';
        if(showDialog) {
            QMessageBox::critical(
                nullptr,
                authorizationFailure
                    ? QStringLiteral("Authorization Failed")
                    : QStringLiteral("Startup Failed"),
                authorizationFailure
                    ? message
                    : QStringLiteral("%1\n\n%2")
                        .arg(message, QString::fromUtf8(error.what())));
        }
    }

#ifdef Q_OS_WIN
    void applyWindowsTaskbarIcon(QWidget& window)
    {
        const HINSTANCE instance = GetModuleHandleW(nullptr);
        const HWND handle = reinterpret_cast<HWND>(window.winId());
        if(instance == nullptr || handle == nullptr) {
            return;
        }

        const auto loadIcon = [instance](int width, int height) {
            return static_cast<HICON>(LoadImageW(
                instance,
                MAKEINTRESOURCEW(IDI_ROBOT_QT_VIEWER),
                IMAGE_ICON,
                width,
                height,
                LR_DEFAULTCOLOR | LR_SHARED));
        };

        const HICON largeIcon = loadIcon(GetSystemMetrics(SM_CXICON), GetSystemMetrics(SM_CYICON));
        const HICON smallIcon = loadIcon(GetSystemMetrics(SM_CXSMICON), GetSystemMetrics(SM_CYSMICON));
        if(largeIcon != nullptr) {
            SendMessageW(handle, WM_SETICON, ICON_BIG, reinterpret_cast<LPARAM>(largeIcon));
        }
        if(smallIcon != nullptr) {
            SendMessageW(handle, WM_SETICON, ICON_SMALL, reinterpret_cast<LPARAM>(smallIcon));
        }
    }
#endif
}

int main(int argc, char* argv[])
{
    // Preserve explicit/deployed data roots; use the configured source data only
    // when an externally built SDK still points at its original build machine.
    if(!qEnvironmentVariableIsSet("SMROBOT_DATA_ROOT") &&
        (!std::filesystem::is_directory(simulation_project::RuntimePaths::dataRoot()) ||
         (!std::filesystem::is_directory(simulation_project::RuntimePaths::dataRoot() / "drake_models") &&
          !std::filesystem::is_directory(simulation_project::RuntimePaths::dataRoot() / "fanuc_m710ic50"))) &&
        std::filesystem::is_directory(std::filesystem::u8path(DATA_PATH))) {
        qputenv("SMROBOT_DATA_ROOT", QByteArray(DATA_PATH));
    }
    QApplication::setAttribute(Qt::AA_ShareOpenGLContexts);
    if(hasArgument(argc, argv, "--profile-playback") || hasArgument(argc, argv, "--profile-stl-import")) {
        QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    }

    QSurfaceFormat format;
    format.setVersion(4, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);
    QApplication::setOrganizationName("RS2026");
    QApplication::setApplicationName("RobotQtViewer");
    std::unique_ptr<QTemporaryDir> profileSettings;
    if(hasArgument(argc, argv, "--profile-isolated")) {
        profileSettings = std::make_unique<QTemporaryDir>();
        if(!profileSettings->isValid()) return 1;
        QSettings::setDefaultFormat(QSettings::IniFormat);
        QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, profileSettings->path());
    }
    QApplication::setWindowIcon(QIcon(QStringLiteral(":/RobotQtViewer/icons/app/robot_qt_viewer.png")));
    robot_qt_viewer::ThemeManager::applySaved(app);
    initializeLogging();

#if defined(_DEBUG)
    constexpr const char* buildConfiguration = "Debug";
#else
    constexpr const char* buildConfiguration = "Release";
#endif
    LOG_INFO("rs2026") << "RobotQtViewer build identity: configuration="
        << buildConfiguration
        << ", pointerBits=" << (sizeof(void*) * 8)
        << ", compiled=" << __DATE__ << ' ' << __TIME__;

    QObject::connect(&app, &QCoreApplication::aboutToQuit, []() {
        CustomLog::shutdown();
    });

    try {
        PlatformStartupContext platform = loadPlatformStartupContext(argc, argv);
        LOG_INFO("rs2026") << "Simulation platform profile: id="
            << platform.profile.id.toStdString()
            << ", workbenches="
            << platform.composition.enabledWorkbenchIds.join(',').toStdString();
        std::unique_ptr<robot_qt_viewer::RobotQtViewerWorkbenchPluginLoader> pluginLoader =
            std::move(platform.pluginLoader);
        MainWindow window(
            std::move(platform.catalog),
            std::move(platform.profile),
            std::move(platform.composition),
            std::move(platform.profilesDirectory),
            std::move(platform.selectionPath),
            pluginLoader.get(),
            QString::fromUtf8(argumentValue(argc, argv, "--language").c_str()));
        window.resize(1760, 920);
        window.setWindowIcon(QApplication::windowIcon());
        if(hasArgument(argc, argv, "--profile-isolated")) {
            window.setAttribute(Qt::WA_ShowWithoutActivating);
            window.setAttribute(Qt::WA_TransparentForMouseEvents);
            window.setWindowFlag(Qt::WindowDoesNotAcceptFocus, true);
        }
        window.show();
        const auto sdkDirectory=argumentValue(argc,argv,"--rws-sdk-dir");
        if(!sdkDirectory.empty()) {
            auto* viewport=window.findChild<RobotViewport*>();
            if(!viewport) throw std::runtime_error("RWS SDK viewport unavailable");
            auto* bridge=new RwsPythonBridge(viewport,QString::fromStdString(sdkDirectory),&window);
            bridge->setUserFrame=[&window](const simulation_project::TransformDesc& pose,QString& error) {
                return window.setUserCoordinateFrame(pose,error);
            };
            bridge->commitSceneChanges=[&window](QString& error) {return window.commitSdkSceneChanges(error);};
            bridge->commitTrajectoryVisibility=[&window](QString& error) {return window.commitTrajectoryVisibility(error);};
        }
#ifdef Q_OS_WIN
        applyWindowsTaskbarIcon(window);
#endif
        robot_qt_viewer::ThemeManager::applyNativeWindowFrame(
            window,
            robot_qt_viewer::ThemeManager::savedTheme());

        const int smokeExitMs = intArgumentValue(argc, argv, "--smoke-exit-ms", 0);
        if(smokeExitMs > 0) {
            QTimer::singleShot(smokeExitMs, &app, &QCoreApplication::quit);
        }

        const std::string profileProject = argumentValue(argc, argv, "--profile-project");
        if(!profileProject.empty()) {
            const int exitDelayMs = intArgumentValue(argc, argv, "--profile-exit-ms", 1500);
            const int repeatCount = intArgumentValue(argc, argv, "--profile-repeat", 1);
            const bool enableCollisionAfterLoad = hasArgument(argc, argv, "--profile-enable-collision");
            const std::string profileGenerateObjectCoacd =
                argumentValue(argc, argv, "--profile-generate-object-coacd");
            const bool profileSetGeneratedCurrent =
                hasArgument(argc, argv, "--profile-set-generated-current");
            const std::string profileSaveProject =
                argumentValue(argc, argv, "--profile-save-project");
            const std::string profileEnvironment =
                argumentValue(argc, argv, "--profile-environment");
            const std::string profileScreenshot =
                argumentValue(argc, argv, "--profile-screenshot");
            QTimer::singleShot(
                0,
                &window,
                [&window,
                 profileProject,
                 exitDelayMs,
                 repeatCount,
                 enableCollisionAfterLoad,
                 profileGenerateObjectCoacd,
                 profileSetGeneratedCurrent,
                 profileSaveProject,
                 profileEnvironment,
                 profileScreenshot]() {
                const bool profileOk = window.openProjectPathForProfiling(
                    std::filesystem::path(profileProject),
                    exitDelayMs,
                    repeatCount,
                    enableCollisionAfterLoad,
                    QString::fromStdString(profileGenerateObjectCoacd),
                    profileSetGeneratedCurrent,
                    std::filesystem::path(profileSaveProject),
                    QString::fromStdString(profileEnvironment),
                    std::filesystem::path(profileScreenshot));
                if(!profileOk) QCoreApplication::exit(EXIT_FAILURE);
            });
        }

        const auto stlImportFile = argumentValue(argc, argv, "--profile-stl-import");
        if(!stlImportFile.empty()) {
            startStlImportWindowProfile(window, QString::fromStdString(stlImportFile),
                QString::fromStdString(argumentValue(argc, argv, "--profile-stl-report")));
        }

        const auto moveBaseReport = argumentValue(argc, argv, "--profile-move-base");
        if(!moveBaseReport.empty()) {
            startMoveBaseWindowProfile(window, QString::fromStdString(moveBaseReport));
        }

        const auto coexistenceReport = argumentValue(argc, argv, "--profile-feature-coexistence");
        if(!coexistenceReport.empty()) startFeatureCoexistenceWindowProfile(window, QString::fromUtf8(coexistenceReport.c_str()));
        const auto nativeReport = argumentValue(argc, argv, "--profile-native-program");
        if(!nativeReport.empty()) startProgramDemoWindowProfile(window, QString::fromUtf8(nativeReport.c_str()));
        const auto handoffReport = argumentValue(argc, argv, "--profile-workbench-handoff");
        if(!handoffReport.empty()) startWorkbenchHandoffWindowProfile(window, QString::fromUtf8(handoffReport.c_str()));
        const auto visibilityReport = argumentValue(argc, argv, "--profile-trajectory-visibility");
        if(!visibilityReport.empty()) startTrajectoryVisibilityWindowProfile(window, QString::fromUtf8(visibilityReport.c_str()));

        const auto playbackFile = argumentValue(argc, argv, "--profile-playback");
        if(!playbackFile.empty()) {
            startPlaybackWindowProfile(window, QString::fromStdString(playbackFile),
                QString::fromStdString(argumentValue(argc, argv, "--profile-playback-report")));
        }
        return app.exec();
    } catch(const std::exception& error) {
        reportStartupFailure(error, !hasArgument(argc, argv, "--smoke-exit-ms"));
    }

    CustomLog::shutdown();
    return EXIT_FAILURE;
}
