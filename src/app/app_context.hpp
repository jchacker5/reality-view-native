#pragma once

#include "frame_monitor.hpp"
#include "telemetry_worker.hpp"
#include "vehicle_view_model.hpp"

#include <QObject>
#include <QString>

#include <memory>

namespace rvn {

struct AppOptions {
    std::uint64_t seed{7};
    int publishRateHz{240};
    QString replayPath;       ///< empty = live simulator (unless CAN options are set)
    QString dbcPath;          ///< .dbc database for --can or --can-log
    QString canInterface;     ///< SocketCAN interface name on Linux (e.g. vcan0)
    QString canLogPath;       ///< recorded candump log file
    bool denseTraffic{false}; ///< start with traffic close around the car (used by --demo)
};

/// Composition root: builds the object graph in dependency order and tears it down in reverse.
/// Destruction order matters: the worker thread must stop before the view model that reads
/// its queue goes away, so the worker is declared first (destroyed last) and stopped
/// explicitly in the destructor.
class AppContext : public QObject {
    Q_OBJECT
public:
    /// Throws std::runtime_error if a replay file cannot be read or parsed.
    explicit AppContext(const AppOptions& options, QObject* parent = nullptr);
    ~AppContext() override;

    /// Start the producer. Call once the UI is loaded: started earlier, a slow cold start (QML
    /// compilation under load) can overflow the queue before the first frame drains it.
    void start();

    [[nodiscard]] VehicleViewModel* vehicle() const { return vehicle_.get(); }
    [[nodiscard]] FrameMonitor* monitor() const { return monitor_.get(); }
    [[nodiscard]] TelemetryWorker& worker() const { return *worker_; }

private:
    std::unique_ptr<TelemetryWorker> worker_;
    std::unique_ptr<VehicleViewModel> vehicle_;
    std::unique_ptr<FrameMonitor> monitor_;
};

} // namespace rvn
