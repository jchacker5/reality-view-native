#pragma once

#include "camera.hpp"
#include "geometry.hpp"
#include "road.hpp"
#include "telemetry.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace rvn {

/// Byte-compatible with QSGGeometry::ColoredPoint2D (float x, y; uchar r, g, b, a), so the
/// renderer can memcpy a whole mesh into a scene-graph geometry. Colours are premultiplied
/// by alpha, which is what Qt's vertex-colour material expects.
struct ColoredVertex {
    float x;
    float y;
    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;
    std::uint8_t a;
};
static_assert(sizeof(ColoredVertex) == 12);

struct Rgba {
    std::uint8_t r{};
    std::uint8_t g{};
    std::uint8_t b{};
    std::uint8_t a{255};

    /// Straight-alpha colour -> premultiplied. `alpha` is 0..1.
    [[nodiscard]] static constexpr Rgba premultiplied(std::uint8_t r, std::uint8_t g, std::uint8_t b,
                                                      double alpha) noexcept {
        const double a = alpha < 0.0 ? 0.0 : (alpha > 1.0 ? 1.0 : alpha);
        return Rgba{static_cast<std::uint8_t>(r * a + 0.5), static_cast<std::uint8_t>(g * a + 0.5),
                    static_cast<std::uint8_t>(b * a + 0.5), static_cast<std::uint8_t>(255.0 * a + 0.5)};
    }
};

/// Appends triangles (DrawTriangles topology, no index buffer) relative to a floating origin.
/// Positions are computed in double and narrowed to float only after subtracting the origin.
class MeshBuilder {
public:
    MeshBuilder(std::vector<ColoredVertex>& out, Vec2 origin) noexcept : out_(out), origin_(origin) {}

    void triangle(Vec2 a, Vec2 b, Vec2 c, Rgba color);
    void quad(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Rgba color); ///< a-b-c-d in order around the quad
    /// Convex polygon as a triangle fan.
    void convexPolygon(std::span<const Vec2> points, Rgba color);
    /// Quad with a colour per corner (the GPU interpolates), e.g. for soft shadow edges.
    void gradientQuad(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Rgba ca, Rgba cb, Rgba cc, Rgba cd);

private:
    void vertex(Vec2 p, Rgba c);
    std::vector<ColoredVertex>& out_;
    Vec2 origin_;
};

struct VehicleLights {
    bool braking{};
    bool leftSignalOn{};
    bool rightSignalOn{};
    bool reversing{};
};

struct VehicleAppearance {
    double length{4.72};
    double width{1.85};
    double roadWheelAngle{};
    Rgba body{232, 236, 240, 255};
    Rgba glass{40, 48, 58, 255};
    VehicleLights lights{};
};

/// Road surface, shoulders, solid edge lines and dashed lane dividers between sFrom and sTo.
/// Roughly 35 vertices per metre of road.
void buildRoadMesh(const Road& road, double sFrom, double sTo, Vec2 origin, std::vector<ColoredVertex>& out);

/// The ribbon the driver-assist stack plans to follow (the blue path ahead of the car). It
/// starts at the car's current lateral offset and eases into `targetLateral` over `blendM`,
/// so during a lane change it shows where the car is going rather than the lane it is leaving.
void buildPlannedPathMesh(const Road& road, double sFrom, double lengthM, double startLateral, double targetLateral,
                          double blendM, Vec2 origin, Rgba color, std::vector<ColoredVertex>& out);

/// Which lane the assist is steering for: during a signalled change that is the neighbouring
/// lane until the car crosses into it (its offset from the new lane centre flips sign), then
/// the lane it is in. `signal` is TurnSignal (left = towards higher lane indices).
[[nodiscard]] int plannedLane(int lane, double laneOffsetM, TurnSignal signal, int laneCount) noexcept;

/// Fading trail behind the vehicle, oldest point first.
void buildTrailMesh(std::span<const Vec2> points, double widthM, Vec2 origin, std::vector<ColoredVertex>& out);

/// A stylized top-down car at `pose` (relative to `origin`): body, glass, wheels (fronts
/// steered), and lights.
void appendVehicleMesh(MeshBuilder& mb, const Pose2& pose, const VehicleAppearance& look);

/// Every tracked object as a stylized car.
void buildTrackedObjectsMesh(std::span<const TrackedObject> objects, Vec2 origin, std::vector<ColoredVertex>& out);

// ---- 3D (perspective view) -------------------------------------------------------------

/// A vertex with height. Same layout as ColoredVertex plus z (16 bytes).
struct ColoredVertex3 {
    float x;
    float y;
    float z;
    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;
    std::uint8_t a;
};
static_assert(sizeof(ColoredVertex3) == 16);

/// How solids are lit and fogged. Shading is baked into vertex colours on the CPU: one
/// directional light, flat per-face shading, and linear-in-distance fog toward the horizon
/// colour so far traffic dissolves into the sky the way the road does.
struct SolidShading {
    Vec3 eye{};                                        ///< camera, relative to the floating origin
    Vec3 toLight{normalized(Vec3{-0.35, 0.30, 0.89})}; ///< unit vector pointing at the light
    double ambient{0.46};
    Rgba fog{30, 37, 48, 255};
    double fogStartM{80.0};
    double fogEndM{360.0};
};

struct SolidCar {
    Pose2 pose{};
    VehicleAppearance look{};
};

/// Appearance for a tracked object: a palette colour chosen by id, so a car keeps its colour.
[[nodiscard]] SolidCar solidCarFor(const TrackedObject& object);

/// Low-poly cars (wheels, tapered body, glass cabin, lamps) and roadside delineator posts
/// (world base positions, metres) as triangles. Faces are culled against `shading.eye` and all
/// objects are sorted back to front together, so a near post hides a far car and vice versa
/// without a depth buffer. Roughly 150-250 vertices per car; at most kMaxSceneSolids objects.
inline constexpr std::size_t kMaxSceneSolids = 64;
void buildSceneSolids(std::span<const SolidCar> cars, std::span<const Vec2> posts, Vec2 origin,
                      const SolidShading& shading, std::vector<ColoredVertex3>& out);

/// Delineator posts along both road edges every `spacingM`, between sFrom and sTo.
void roadsidePosts(const Road& road, double sFrom, double sTo, double spacingM, std::vector<Vec2>& out);

/// Soft contact shadows on the ground under each car (flat, drawn before the solids).
void buildVehicleShadows(std::span<const SolidCar> cars, Vec2 origin, std::vector<ColoredVertex>& out);

} // namespace rvn
