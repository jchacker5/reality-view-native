#include "frame_recorder.hpp"

#include <QQuickWindow>
#include <rhi/qrhi.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <string>

#if defined(__unix__) || defined(__APPLE__)
#include <csignal>
#include <sys/wait.h>
#endif

namespace rvn {
namespace {

double nowSeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// Single-quote for /bin/sh.
std::string shellQuote(const std::string& s) {
    std::string out = "'";
    for (char c : s) {
        if (c == '\'') {
            out += "'\\''";
        } else {
            out += c;
        }
    }
    return out + "'";
}

} // namespace

struct FrameRecorder::Slot {
    QRhiReadbackResult result;
    int repeats{1};
    bool flipY{};
};

FrameRecorder::FrameRecorder(QString outputPath, int fps, QObject* parent)
    : QObject(parent), path_(std::move(outputPath)), fps_(std::clamp(fps, 1, 120)),
      slots_(std::make_unique<Slot[]>(kSlots)) {
#if defined(__unix__) || defined(__APPLE__)
    // If ffmpeg cannot start or exits early, writing to its pipe raises SIGPIPE, which would
    // kill the app. Ignore it (only when recording) so the write fails with EPIPE and the
    // failure is reported. Blocking it on the writer thread alone is not enough on macOS.
    std::signal(SIGPIPE, SIG_IGN);
#endif
    free_.reserve(kSlots);
    for (std::size_t i = 0; i < kSlots; ++i) {
        free_.push_back(kSlots - 1 - i);
    }
    writer_ = std::thread([this] { writerLoop(); });
}

FrameRecorder::~FrameRecorder() {
    static_cast<void>(finish());
}

bool FrameRecorder::finish() {
    stop();
    if (writer_.joinable()) {
        {
            const std::lock_guard lock(mutex_);
            done_ = true;
        }
        cv_.notify_all();
        writer_.join();
    }
    return encoderOk_;
}

void FrameRecorder::attach(QQuickWindow* window) {
    window_ = window;
    connect(window, &QQuickWindow::afterRendering, this, &FrameRecorder::onAfterRendering, Qt::DirectConnection);
}

void FrameRecorder::start() {
    // The encoder's input size is fixed by the first frame, so hold the window at its current
    // size for the duration of the recording rather than silently dropping resized frames.
    if (window_) {
        window_->setMinimumSize(window_->size());
        window_->setMaximumSize(window_->size());
    }
    capturing_.store(true);
}

void FrameRecorder::stop() {
    capturing_.store(false);
}

void FrameRecorder::onAfterRendering() {
    // Render thread, after the frame's render pass and before present.
    if (!capturing_.load() || !window_) {
        return;
    }
    const double now = nowSeconds();
    const double period = 1.0 / fps_;
    if (nextCaptureS_ < 0.0) {
        nextCaptureS_ = now;
    }
    if (now + 0.25 * period < nextCaptureS_) {
        return; // not yet time for the next video frame
    }
    // Keep the video on the wall clock: if rendering missed a video tick, repeat this frame.
    const int repeats = 1 + static_cast<int>(std::floor((now - nextCaptureS_) / period + 0.25));
    nextCaptureS_ += repeats * period;

    QRhi* rhi = window_->rhi();
    QRhiSwapChain* swapChain = window_->swapChain();
    if (rhi == nullptr || swapChain == nullptr) {
        return;
    }
    std::size_t index = 0;
    {
        const std::lock_guard lock(mutex_);
        if (free_.empty()) {
            dropped_.fetch_add(repeats); // encoder is behind; never wait on it here
            return;
        }
        index = free_.back();
        free_.pop_back();
    }
    Slot& slot = slots_[index];
    slot.repeats = repeats;
    slot.flipY = rhi->isYUpInFramebuffer();
    // The slot's QByteArray keeps its capacity between uses, so steady-state recording
    // allocates nothing: QRhi resizes it to the same size and copies into it.
    slot.result.completed = [this, index] {
        {
            const std::lock_guard lock(mutex_);
            ready_.push_back(index);
        }
        cv_.notify_one();
    };
    QRhiResourceUpdateBatch* batch = rhi->nextResourceUpdateBatch();
    batch->readBackTexture(QRhiReadbackDescription(), &slot.result); // default description = backbuffer
    swapChain->currentFrameCommandBuffer()->resourceUpdate(batch);
}

void FrameRecorder::writerLoop() {
    std::FILE* pipe = nullptr;
    bool failed = false; // the encoder could not start or stopped accepting frames
    bool warnedResize = false;
    QSize size;
    for (;;) {
        std::size_t index = 0;
        {
            std::unique_lock lock(mutex_);
            cv_.wait(lock, [this] { return done_ || !ready_.empty(); });
            if (ready_.empty()) {
                break; // done and drained
            }
            index = ready_.front();
            ready_.pop_front();
        }
        Slot& slot = slots_[index];
        const QRhiReadbackResult& r = slot.result;
        const auto expected = static_cast<qsizetype>(r.pixelSize.width()) * r.pixelSize.height() * 4;
        bool ok = !failed && r.data.size() == expected;
        if (ok && pipe != nullptr && r.pixelSize != size) {
            ok = false; // e.g. moved to a screen with another pixel ratio; start() locks the size
            if (!warnedResize) {
                warnedResize = true;
                std::fprintf(stderr, "recorder: window pixel size changed; dropping frames until it returns\n");
            }
        }
        if (ok && pipe == nullptr) {
            size = r.pixelSize;
            const char* ffmpeg = std::getenv("RVN_FFMPEG");
            const std::string vf =
                std::string(slot.flipY ? "vflip," : "") + "scale=1920:-2:flags=lanczos,format=yuv420p";
            const std::string cmd =
                shellQuote(ffmpeg != nullptr ? ffmpeg : "ffmpeg") + " -loglevel error -y -f rawvideo -pix_fmt " +
                (r.format == QRhiTexture::BGRA8 ? "bgra" : "rgba") + " -s " + std::to_string(size.width()) + "x" +
                std::to_string(size.height()) + " -framerate " + std::to_string(fps_) + " -i - -vf " + vf +
                " -c:v h264_videotoolbox -b:v 14M -movflags +faststart " + shellQuote(path_.toStdString());
            pipe = ::popen(cmd.c_str(), "w");
            if (pipe == nullptr) {
                std::fprintf(stderr, "recorder: could not start ffmpeg\n");
                ok = false;
                failed = true;
            }
        }
        int repeatsLeft = slot.repeats;
        const auto bytes = static_cast<std::size_t>(r.data.size());
        while (ok && repeatsLeft > 0) {
            if (std::fwrite(r.data.constData(), 1, bytes, pipe) != bytes) {
                std::fprintf(stderr, "recorder: ffmpeg stopped accepting frames\n");
                ok = false;
                failed = true;
                break;
            }
            written_.fetch_add(1);
            --repeatsLeft;
        }
        dropped_.fetch_add(repeatsLeft);
        {
            const std::lock_guard lock(mutex_);
            free_.push_back(index);
        }
    }
    if (pipe != nullptr) {
        // pclose flushes and waits for ffmpeg; a non-zero status covers ffmpeg missing (the
        // shell exits 127), an unwritable output path, or an encoder error.
        const int status = ::pclose(pipe);
        if (status != 0) {
#if defined(__unix__) || defined(__APPLE__)
            const int code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
#else
            const int code = status;
#endif
            std::fprintf(stderr, "recorder: ffmpeg exited with code %d\n", code);
            failed = true;
        }
    }
    encoderOk_ = pipe != nullptr && !failed;
}

} // namespace rvn
