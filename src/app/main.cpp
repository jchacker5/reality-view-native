#include "app_context.hpp"
#include "demo_director.hpp"
#include "frame_recorder.hpp"

#include <QCommandLineParser>
#include <QGuiApplication>
#include <QLoggingCategory>
#include <QQmlApplicationEngine>
#include <QQuickWindow>
#include <QSurfaceFormat>
#include <QTimer>
#include <QtQml/QQmlExtensionPlugin>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>

Q_LOGGING_CATEGORY(lcApp, "rvn.app")

// The QML module is a static library; make its types and files visible to the engine.
Q_IMPORT_QML_PLUGIN(RealityViewPlugin)

namespace {

/// The surface format must be set before QGuiApplication exists, so --msaa is read from argv
/// directly (QCommandLineParser below still documents and validates it).
int msaaSamplesFromArgs(int argc, char* argv[]) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "--msaa") == 0) {
            return std::clamp(std::atoi(argv[i + 1]), 0, 8);
        }
    }
    return 4;
}

} // namespace

int main(int argc, char* argv[]) {
    // MSAA smooths road edges and car outlines, at a fill-rate cost (see docs/PERFORMANCE.md).
    QSurfaceFormat format = QSurfaceFormat::defaultFormat();
    format.setSamples(msaaSamplesFromArgs(argc, argv));
    QSurfaceFormat::setDefaultFormat(format);

    QGuiApplication app(argc, argv);
    QGuiApplication::setApplicationName(QStringLiteral("Reality View Native"));
    QGuiApplication::setApplicationVersion(QStringLiteral(RVN_VERSION));

    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("Real-time vehicle visualization with simulated telemetry"));
    parser.addHelpOption();
    parser.addVersionOption();
    const QCommandLineOption seedOpt(QStringLiteral("seed"), QStringLiteral("Road and traffic seed."),
                                     QStringLiteral("n"), QStringLiteral("7"));
    const QCommandLineOption rateOpt(QStringLiteral("rate"), QStringLiteral("Telemetry publish rate in Hz (10-4000)."),
                                     QStringLiteral("hz"), QStringLiteral("240"));
    const QCommandLineOption replayOpt(QStringLiteral("replay"),
                                       QStringLiteral("Replay a recorded telemetry CSV instead of simulating."),
                                       QStringLiteral("file"));
    const QCommandLineOption dbcOpt(QStringLiteral("dbc"),
                                    QStringLiteral("DBC database describing CAN signals (with --can or --can-log)."),
                                    QStringLiteral("file"));
    const QCommandLineOption canOpt(
        QStringLiteral("can"), QStringLiteral("Read live CAN frames from a Linux SocketCAN interface (e.g. vcan0)."),
        QStringLiteral("iface"));
    const QCommandLineOption canLogOpt(QStringLiteral("can-log"),
                                       QStringLiteral("Replay a candump log file decoded with --dbc."),
                                       QStringLiteral("file"));
    const QCommandLineOption benchOpt(QStringLiteral("benchmark-seconds"),
                                      QStringLiteral("Run for N seconds, print frame statistics as JSON, and exit."),
                                      QStringLiteral("n"));
    const QCommandLineOption shotOpt(QStringLiteral("screenshot"),
                                     QStringLiteral("Save a PNG of the window after 3 s, then exit."),
                                     QStringLiteral("file"));
    const QCommandLineOption msaaOpt(QStringLiteral("msaa"),
                                     QStringLiteral("Multisample anti-aliasing samples: 0, 2, 4 or 8."),
                                     QStringLiteral("n"), QStringLiteral("4"));
    const QCommandLineOption viewOpt(QStringLiteral("view"),
                                     QStringLiteral("Initial camera: 3d (tilted) or 2d (top-down)."),
                                     QStringLiteral("mode"), QStringLiteral("3d"));
    const QCommandLineOption panelOpt(QStringLiteral("panel"),
                                      QStringLiteral("Show the side panel (on) or the visualization only (off)."),
                                      QStringLiteral("on|off"), QStringLiteral("on"));
    const QCommandLineOption demoOpt(
        QStringLiteral("demo"), QStringLiteral("Play a scripted 30 s demonstration sequence (loops until closed)."));
    const QCommandLineOption recordOpt(
        QStringLiteral("record"),
        QStringLiteral("Record the window to an MP4 via GPU readback and ffmpeg (no screen capture), then exit."),
        QStringLiteral("file.mp4"));
    const QCommandLineOption recordSecondsOpt(QStringLiteral("record-seconds"),
                                              QStringLiteral("Length of --record in seconds (default 30)."),
                                              QStringLiteral("n"), QStringLiteral("30"));
    const QCommandLineOption recordFpsOpt(QStringLiteral("record-fps"),
                                          QStringLiteral("Frame rate of --record (default 60)."), QStringLiteral("n"),
                                          QStringLiteral("60"));
    parser.addOptions({seedOpt, rateOpt, replayOpt, dbcOpt, canOpt, canLogOpt, benchOpt, shotOpt, msaaOpt, viewOpt,
                       panelOpt, demoOpt, recordOpt, recordSecondsOpt, recordFpsOpt});
    parser.process(app);

    const bool hasCan = parser.isSet(canOpt) || parser.isSet(canLogOpt);
    if (parser.isSet(canOpt) && parser.isSet(canLogOpt)) {
        std::fprintf(stderr, "error: --can and --can-log are mutually exclusive\n");
        return 2;
    }
    if (parser.isSet(replayOpt) && hasCan) {
        std::fprintf(stderr, "error: --replay cannot be combined with --can or --can-log\n");
        return 2;
    }
    if (hasCan && !parser.isSet(dbcOpt)) {
        std::fprintf(stderr, "error: --dbc <file.dbc> is required with --can or --can-log\n");
        return 2;
    }
    if (parser.isSet(demoOpt) && (parser.isSet(replayOpt) || hasCan)) {
        std::fprintf(stderr, "error: --demo cannot be combined with --replay, --can, or --can-log\n");
        return 2;
    }

    rvn::AppOptions options;
    options.seed = parser.value(seedOpt).toULongLong();
    options.publishRateHz = parser.value(rateOpt).toInt();
    options.replayPath = parser.value(replayOpt);
    options.denseTraffic = parser.isSet(demoOpt);
    options.dbcPath = parser.value(dbcOpt);
    options.canInterface = parser.value(canOpt);
    options.canLogPath = parser.value(canLogOpt);

    std::unique_ptr<rvn::AppContext> context;
    try {
        context = std::make_unique<rvn::AppContext>(options);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 2;
    }

    // Declared before the engine so it is destroyed after the window and its render thread.
    std::unique_ptr<rvn::FrameRecorder> recorder;
    if (parser.isSet(recordOpt)) {
        recorder = std::make_unique<rvn::FrameRecorder>(parser.value(recordOpt), parser.value(recordFpsOpt).toInt());
    }

    QQmlApplicationEngine engine;
    engine.setInitialProperties({
        {QStringLiteral("vehicle"), QVariant::fromValue(context->vehicle())},
        {QStringLiteral("monitor"), QVariant::fromValue(context->monitor())},
        {QStringLiteral("startTilted"), parser.value(viewOpt) != QStringLiteral("2d")},
        {QStringLiteral("showPanel"), parser.value(panelOpt) != QStringLiteral("off")},
    });
    QObject::connect(
        &engine, &QQmlApplicationEngine::objectCreationFailed, &app, [] { QCoreApplication::exit(1); },
        Qt::QueuedConnection);
    engine.loadFromModule("RealityView", "Main");
    if (engine.rootObjects().isEmpty()) {
        return 1;
    }
    auto* window = qobject_cast<QQuickWindow*>(engine.rootObjects().constFirst());
    if (window == nullptr) {
        qCCritical(lcApp) << "root object is not a window";
        return 1;
    }
    context->monitor()->attach(window);
    context->start();
    // Bring the window forward: macOS throttles occluded windows, which would skew measurements.
    window->raise();
    window->requestActivate();

    std::unique_ptr<rvn::DemoDirector> demo;
    if (parser.isSet(demoOpt)) {
        demo = std::make_unique<rvn::DemoDirector>(*context->vehicle(), options.publishRateHz, true);
        QObject::connect(demo.get(), &rvn::DemoDirector::viewToggleRequested, window,
                         [window] { QMetaObject::invokeMethod(window, "toggleView"); });
        demo->start();
    }

    if (parser.isSet(benchOpt)) {
        const int seconds = std::max(1, parser.value(benchOpt).toInt());
        // Discard the first second (shader compilation, first uploads) from the statistics.
        QTimer::singleShot(1000, context->monitor(), &rvn::FrameMonitor::resetStats);
        QTimer::singleShot((seconds + 1) * 1000, &app, [&context] {
            std::printf("%s\n", qPrintable(context->monitor()->summaryJson()));
            std::fflush(stdout);
            QCoreApplication::quit();
        });
    }

    if (parser.isSet(shotOpt)) {
        const QString path = parser.value(shotOpt);
        QTimer::singleShot(3000, window, [window, path] {
            const bool ok = window->grabWindow().save(path);
            std::fprintf(ok ? stdout : stderr, "%s %s\n", ok ? "saved" : "failed to save", qPrintable(path));
            QCoreApplication::exit(ok ? 0 : 1);
        });
    }

    if (recorder) {
        recorder->attach(window);
        const int seconds = std::max(1, parser.value(recordSecondsOpt).toInt());
        // Start once shaders are compiled and the first uploads are done.
        QTimer::singleShot(600, recorder.get(), &rvn::FrameRecorder::start);
        QTimer::singleShot(600 + seconds * 1000, &app, [&recorder] {
            recorder->stop();
            QCoreApplication::quit();
        });
    }

    int rc = QGuiApplication::exec();
    if (recorder) {
        const bool ok = recorder->finish();
        std::fprintf(ok ? stdout : stderr, "%s %d frames (%d dropped)\n", ok ? "recorded" : "recording failed after",
                     recorder->framesWritten(), recorder->framesDropped());
        rc = ok ? rc : 1;
    }
    engine.clearComponentCache();
    return rc;
}
