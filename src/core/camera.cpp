#include "camera.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace rvn {
namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;

double lerp(double a, double b, double t) noexcept {
    return a + (b - a) * t;
}

/// Smoothstep: the fly-down eases in and out even when QML animates tilt linearly.
double ease(double t) noexcept {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

} // namespace

Camera::Camera(const Pose2& ego, Vec2 origin, const CameraParams& p) noexcept {
    const double w = std::max(p.viewportWidth, 1.0);
    const double h = std::max(p.viewportHeight, 1.0);
    const double ppm = std::max(p.pixelsPerMeter, 0.1);
    cx_ = 0.5 * w;
    cy_ = 0.5 * h;
    focalPx_ = cy_ / std::tan(0.5 * std::clamp(p.verticalFovDeg, 5.0, 150.0) * kDegToRad);

    // The camera orbits a target point on the ground ahead of the car: tilt moves the target,
    // the distance to it and the pitch together, so the car stays in frame throughout the
    // fly-down instead of sweeping off the bottom of the screen mid-way.
    //  * Top-down: straight above a point ahead of the car, high enough that the ground scale
    //    is exactly `ppm` and the car sits at `egoAnchorY`.
    //  * Chase: eye behind and above the car (zoom scales the whole rig); the target is where
    //    the view axis meets the ground.
    const double topDist = focalPx_ / ppm;
    const double topAhead = (std::clamp(p.egoAnchorY, 0.0, 1.0) - 0.5) * h / ppm;
    const double zoom = p.referencePpm / ppm;
    const double chasePitch = std::clamp(p.chasePitchDeg, 1.0, 89.0) * kDegToRad;
    const double chaseHeight = p.chaseHeightM * zoom;
    const double chaseDist = chaseHeight / std::sin(chasePitch);
    const double chaseAhead = -p.chaseBackM * zoom + chaseHeight / std::tan(chasePitch);

    const double t = ease(p.tilt);
    // The distance changes by ~4x; interpolate it geometrically so the motion feels uniform.
    const double dist = std::exp(lerp(std::log(topDist), std::log(chaseDist), t));
    const double ahead = lerp(topAhead, chaseAhead, t);
    pitchDeg_ = lerp(90.0, p.chasePitchDeg, t);
    const double pitch = pitchDeg_ * kDegToRad;

    const Vec2 dir2 = unitFromHeading(ego.heading);
    const Vec3 dir{dir2.x, dir2.y, 0.0};
    const Vec2 egoLocal = ego.position - origin;
    const Vec3 target = Vec3{egoLocal.x, egoLocal.y, 0.0} + dir * ahead;

    // Orthonormal basis: forward pitched down from the heading, right = heading rotated -90
    // degrees, up = right x forward (equals the heading when looking straight down).
    forward_ = dir * std::cos(pitch) + Vec3{0, 0, -std::sin(pitch)};
    eye_ = target - forward_ * dist;
    right_ = Vec3{dir.y, -dir.x, 0.0};
    up_ = cross(right_, forward_);

    // Ground-plane horizon: directions along the heading project to cy - f * tan(pitch).
    horizonY_ = pitchDeg_ < 89.0 ? cy_ - focalPx_ * std::tan(pitch) : -1.0;

    // Rows of the homogeneous map  p -> (f*r + cx*fwd, -f*u + cy*fwd, 0, fwd) . (p - eye).
    const auto row = [&](Vec3 axis) { return std::array<double, 4>{axis.x, axis.y, axis.z, -dot(axis, eye_)}; };
    const auto rx = row(right_ * focalPx_ + forward_ * cx_);
    const auto ry = row(up_ * -focalPx_ + forward_ * cy_);
    const auto rw = row(forward_);
    for (int col = 0; col < 4; ++col) {
        const auto c = static_cast<std::size_t>(col);
        matrix_[c * 4 + 0] = static_cast<float>(rx[c]);
        matrix_[c * 4 + 1] = static_cast<float>(ry[c]);
        matrix_[c * 4 + 2] = 0.0F;
        matrix_[c * 4 + 3] = static_cast<float>(rw[c]);
    }
}

ScreenPoint Camera::project(Vec3 local) const noexcept {
    const Vec3 d = local - eye_;
    const double depth = dot(d, forward_);
    if (depth <= 1e-9) {
        return {0.0, 0.0, depth};
    }
    return {cx_ + focalPx_ * dot(d, right_) / depth, cy_ - focalPx_ * dot(d, up_) / depth, depth};
}

} // namespace rvn
