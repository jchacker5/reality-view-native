#pragma once

#include <QObject>
#include <QPointer>
#include <QString>

#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

class QQuickWindow;

namespace rvn {

/// Records the window to a video file without screen capture: for each video frame the render
/// thread queues an asynchronous GPU readback of the swapchain, and a writer thread pipes the
/// pixels to ffmpeg. Only this window's pixels are ever read.
///
/// Cost on the frame path is one readback command per captured frame; the copy completes a
/// frame or two later and never blocks the render thread. Readbacks land in a fixed pool of
/// reused buffers, so recording does not allocate per frame; if the encoder falls behind and
/// the pool runs dry, frames are dropped and counted rather than stalling rendering.
///
/// Lifetime: destroy it after the window (the render thread must be gone), e.g. declare it
/// before the QQmlApplicationEngine.
class FrameRecorder : public QObject {
    Q_OBJECT
public:
    FrameRecorder(QString outputPath, int fps, QObject* parent = nullptr);
    ~FrameRecorder() override;

    void attach(QQuickWindow* window);
    void start();
    /// Stop capturing (render thread may keep running).
    void stop();
    /// Stop, flush the remaining frames and wait for ffmpeg to finalise the file. Returns true
    /// only if the encoder started, accepted every frame and exited cleanly. Idempotent.
    [[nodiscard]] bool finish();

    [[nodiscard]] int framesWritten() const { return written_.load(); }
    [[nodiscard]] int framesDropped() const { return dropped_.load(); }

private:
    static constexpr std::size_t kSlots = 4;
    struct Slot; // holds a QRhiReadbackResult; defined in the .cpp to keep QRhi out of this header

    void onAfterRendering(); // render thread
    void writerLoop();

    QString path_;
    int fps_;
    QPointer<QQuickWindow> window_;
    std::atomic<bool> capturing_{false};
    std::atomic<int> written_{0};
    std::atomic<int> dropped_{0};
    double nextCaptureS_{-1.0}; // render thread only

    std::unique_ptr<Slot[]> slots_;
    std::mutex mutex_; // guards free_, ready_, done_; never held across I/O or Qt calls
    std::condition_variable cv_;
    std::vector<std::size_t> free_; ///< slots available for a new readback
    std::deque<std::size_t> ready_; ///< completed readbacks, in order, waiting for the writer
    bool done_{false};
    bool encoderOk_{false}; ///< written by the writer thread, read after it is joined
    std::thread writer_;
};

} // namespace rvn
