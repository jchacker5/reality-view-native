#pragma once

#include "geometry.hpp"

#include <array>

namespace rvn {

struct Vec3 {
    double x{};
    double y{};
    double z{};

    constexpr Vec3 operator+(Vec3 o) const noexcept { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(Vec3 o) const noexcept { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(double s) const noexcept { return {x * s, y * s, z * s}; }
};

constexpr double dot(Vec3 a, Vec3 b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
constexpr Vec3 cross(Vec3 a, Vec3 b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(Vec3 v) noexcept {
    return std::sqrt(dot(v, v));
}
inline Vec3 normalized(Vec3 v) noexcept {
    const double n = length(v);
    return n > 0.0 ? v * (1.0 / n) : Vec3{};
}

/// A point after projection: pixel coordinates and depth along the view axis (metres).
/// `depth <= 0` means the point is at or behind the camera and has no valid pixel position.
struct ScreenPoint {
    double x{};
    double y{};
    double depth{};
};

/// Chase-camera framing. `tilt` blends from a top-down map (0) to a low perspective chase
/// view behind the car (1); every intermediate value is a valid camera, so the 2D/3D switch
/// is a continuous fly-down rather than a cut.
struct CameraParams {
    double viewportWidth{1280};
    double viewportHeight{800};
    double tilt{1.0};            ///< 0 = top-down, 1 = chase
    double pixelsPerMeter{11.0}; ///< top-down scale; also acts as zoom for the chase view
    double egoAnchorY{0.72};     ///< top-down: where the car sits vertically (0 top, 1 bottom)
    double verticalFovDeg{52.0};
    double chaseHeightM{6.0};   ///< eye height at tilt = 1 and reference zoom
    double chaseBackM{14.0};    ///< eye distance behind the car at tilt = 1
    double chasePitchDeg{17.0}; ///< look-down angle at tilt = 1
    double referencePpm{11.0};  ///< zoom level at which the chase distances apply unscaled
};

/// A pinhole camera expressed as one 4x4 matrix that maps a point relative to the floating
/// origin straight to homogeneous pixel coordinates: (x*w, y*w, 0, w) with w = depth.
///
/// The z row is deliberately zero. Qt Quick's 2D scene graph has no depth buffer for this
/// content (we sort back-to-front ourselves), so z is unused; keeping it at 0 keeps every
/// in-front vertex inside the clip volume while the GPU still clips anything with w <= 0,
/// i.e. behind the camera. This is the same flattening QMatrix4x4::projectedRotate uses.
class Camera {
public:
    Camera() = default;
    /// `ego` is the car pose in world coordinates; `origin` the floating origin vertices are
    /// relative to.
    Camera(const Pose2& ego, Vec2 origin, const CameraParams& params) noexcept;

    /// World point relative to the floating origin -> pixels.
    [[nodiscard]] ScreenPoint project(Vec3 local) const noexcept;

    /// Column-major 4x4 (OpenGL / QMatrix4x4 memory order), ready for a QSGTransformNode.
    [[nodiscard]] const std::array<float, 16>& matrix() const noexcept { return matrix_; }

    /// Eye position relative to the floating origin.
    [[nodiscard]] Vec3 eye() const noexcept { return eye_; }
    [[nodiscard]] Vec3 forward() const noexcept { return forward_; }
    /// Pixel row of the horizon of the ground plane; negative when it is above the viewport
    /// (or the camera looks straight down).
    [[nodiscard]] double horizonY() const noexcept { return horizonY_; }
    [[nodiscard]] double focalPx() const noexcept { return focalPx_; }
    [[nodiscard]] double pitchDeg() const noexcept { return pitchDeg_; }

private:
    Vec3 eye_{};
    Vec3 forward_{0, 0, -1};
    Vec3 right_{1, 0, 0};
    Vec3 up_{0, 1, 0};
    double cx_{};
    double cy_{};
    double focalPx_{1};
    double horizonY_{-1};
    double pitchDeg_{90};
    std::array<float, 16> matrix_{};
};

} // namespace rvn
