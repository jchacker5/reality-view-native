#include "camera.hpp"

#include <QtTest>

#include <cmath>
#include <numbers>

using namespace rvn;

namespace {

/// Apply the column-major matrix the way the GPU does, then divide by w.
ScreenPoint viaMatrix(const Camera& cam, Vec3 p) {
    const auto& m = cam.matrix();
    const auto row = [&](int r) {
        const auto c = [&](int col) { return static_cast<double>(m[static_cast<std::size_t>(col * 4 + r)]); };
        return c(0) * p.x + c(1) * p.y + c(2) * p.z + c(3);
    };
    const double w = row(3);
    return {row(0) / w, row(1) / w, w};
}

CameraParams params(double tilt) {
    CameraParams p;
    p.viewportWidth = 1200;
    p.viewportHeight = 800;
    p.tilt = tilt;
    return p;
}

} // namespace

class TstCamera : public QObject {
    Q_OBJECT

private slots:
    void topDownMatchesTheMapScaleAndAnchor() {
        // Heading north at (100, 50), floating origin elsewhere: top-down must reproduce the
        // old orthographic map exactly on the ground plane.
        const Pose2 ego{{100.0, 50.0}, std::numbers::pi / 2};
        const Vec2 origin{90.0, 40.0};
        const CameraParams p = params(0.0);
        const Camera cam(ego, origin, p);
        const ScreenPoint car = cam.project({10.0, 10.0, 0.0});
        QVERIFY(std::abs(car.x - 600.0) < 1e-6);
        QVERIFY(std::abs(car.y - p.egoAnchorY * 800.0) < 1e-6);
        // 10 m ahead (north) is 10 * ppm pixels up; 10 m east is 10 * ppm pixels right.
        const ScreenPoint ahead = cam.project({10.0, 20.0, 0.0});
        QVERIFY(std::abs((car.y - ahead.y) - 10.0 * p.pixelsPerMeter) < 1e-6);
        const ScreenPoint right = cam.project({20.0, 10.0, 0.0});
        QVERIFY(std::abs((right.x - car.x) - 10.0 * p.pixelsPerMeter) < 1e-6);
        QVERIFY(cam.horizonY() < 0.0); // looking straight down: no horizon
    }

    void matrixAgreesWithProjectionEverywhere() {
        const Pose2 ego{{-3.0, 7.0}, 0.7};
        for (double tilt : {0.0, 0.3, 0.75, 1.0}) {
            const Camera cam(ego, Vec2{-5.0, 5.0}, params(tilt));
            for (Vec3 p : {Vec3{2, 2, 0}, Vec3{30, 25, 1.2}, Vec3{-1, 4, 0.5}, Vec3{80, 60, 0}}) {
                const ScreenPoint a = cam.project(p);
                if (a.depth <= 0) {
                    continue;
                }
                const ScreenPoint b = viaMatrix(cam, p);
                QVERIFY2(std::abs(a.x - b.x) < 0.05 && std::abs(a.y - b.y) < 0.05,
                         qPrintable(QStringLiteral("tilt %1").arg(tilt)));
                QVERIFY(std::abs(a.depth - b.depth) < 1e-3);
            }
            // The z row is flattened so every in-front vertex stays inside the clip volume.
            for (int col = 0; col < 4; ++col) {
                QCOMPARE(cam.matrix()[static_cast<std::size_t>(col * 4 + 2)], 0.0F);
            }
        }
    }

    void chaseViewLooksAheadWithAHorizon() {
        const Pose2 ego{{0.0, 0.0}, 0.0}; // heading east
        const Camera cam(ego, Vec2{}, params(1.0));
        // Eye is behind (west of) and above the car.
        QVERIFY(cam.eye().x < -5.0);
        QVERIFY(cam.eye().z > 3.0);
        QVERIFY(std::abs(cam.eye().y) < 1e-9);
        // The car is in the lower half, centred; the horizon is in the upper part of the view.
        const ScreenPoint car = cam.project({0.0, 0.0, 0.0});
        QVERIFY(car.depth > 0);
        QVERIFY(std::abs(car.x - 600.0) < 1e-6);
        QVERIFY(car.y > 400.0 && car.y < 800.0);
        QVERIFY(cam.horizonY() > 0.0 && cam.horizonY() < 400.0);
        // Far points along the road converge on the horizon.
        const ScreenPoint far = cam.project({5000.0, 0.0, 0.0});
        QVERIFY(std::abs(far.y - cam.horizonY()) < 2.0);
        // Points behind the eye have no valid projection; the GPU clips them (w <= 0).
        QVERIFY(cam.project({-60.0, 0.0, 0.0}).depth <= 0.0);
        QVERIFY(viaMatrix(cam, {-60.0, 0.0, 0.0}).depth <= 0.0);
        // Left of the car (north, +y) is left on screen.
        QVERIFY(cam.project({0.0, 3.0, 0.0}).x < car.x);
    }

    void carStaysInFrameThroughoutTheFlyDown() {
        const Pose2 ego{{0.0, 0.0}, 1.1};
        double previousPitch = 91.0;
        for (int i = 0; i <= 40; ++i) {
            const double tilt = i / 40.0;
            const Camera cam(ego, Vec2{}, params(tilt));
            const ScreenPoint car = cam.project({0.0, 0.0, 0.7});
            QVERIFY2(car.depth > 0 && car.y > 0.0 && car.y < 800.0 * 0.95,
                     qPrintable(QStringLiteral("tilt %1 y %2").arg(tilt).arg(car.y)));
            QVERIFY(std::abs(car.x - 600.0) < 1.0);
            QVERIFY(cam.pitchDeg() < previousPitch); // monotonic: no wobble
            previousPitch = cam.pitchDeg();
        }
    }

    void zoomMovesTheChaseCameraCloser() {
        const Pose2 ego{{0.0, 0.0}, 0.0};
        CameraParams wide = params(1.0);
        CameraParams close = wide;
        close.pixelsPerMeter = wide.pixelsPerMeter * 2.0;
        const Camera a(ego, Vec2{}, wide);
        const Camera b(ego, Vec2{}, close);
        QVERIFY(length(b.eye()) < length(a.eye()));
        QVERIFY(std::abs(a.horizonY() - b.horizonY()) < 1e-9); // same pitch, same horizon
    }

    void degenerateViewportsStayFinite() {
        CameraParams p = params(0.5);
        p.viewportWidth = 0;
        p.viewportHeight = 0;
        p.pixelsPerMeter = 0;
        const Camera cam(Pose2{}, Vec2{}, p);
        for (float v : cam.matrix()) {
            QVERIFY(std::isfinite(v));
        }
    }
};

QTEST_APPLESS_MAIN(TstCamera)
#include "tst_camera.moc"
