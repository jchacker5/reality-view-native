#include "scene_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace rvn {
namespace {

constexpr Rgba kAsphalt{38, 42, 48, 255};
constexpr Rgba kShoulder{26, 29, 33, 255};
constexpr Rgba kEdgeLine{200, 205, 212, 255};
constexpr Rgba kLaneDash{150, 156, 165, 255};
constexpr double kLineWidth = 0.15;
constexpr double kDashLength = 3.0;
constexpr double kDashPeriod = 12.0;

/// Emit a strip of quads between two lateral offsets along the road, optionally dashed.
void lateralStrip(MeshBuilder& mb, const Road& road, double sFrom, double sTo, double latA, double latB, Rgba color,
                  bool dashed) {
    const double ds = road.params().spacingM;
    double s = sFrom;
    while (s < sTo) {
        double sNext = std::min(s + ds, sTo);
        if (dashed) {
            const double phase = std::fmod(s, kDashPeriod);
            if (phase >= kDashLength) {
                // Skip ahead to the start of the next dash.
                s += kDashPeriod - phase;
                continue;
            }
            sNext = std::min(sNext, s + (kDashLength - phase));
        }
        const RoadPoint p0 = road.at(s);
        const RoadPoint p1 = road.at(sNext);
        const Vec2 n0 = leftNormal(p0.heading);
        const Vec2 n1 = leftNormal(p1.heading);
        mb.quad(p0.position + n0 * latA, p1.position + n1 * latA, p1.position + n1 * latB, p0.position + n0 * latB,
                color);
        s = sNext;
    }
}

} // namespace

void MeshBuilder::vertex(Vec2 p, Rgba c) {
    out_.push_back(
        ColoredVertex{static_cast<float>(p.x - origin_.x), static_cast<float>(p.y - origin_.y), c.r, c.g, c.b, c.a});
}

void MeshBuilder::triangle(Vec2 a, Vec2 b, Vec2 c, Rgba color) {
    vertex(a, color);
    vertex(b, color);
    vertex(c, color);
}

void MeshBuilder::quad(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Rgba color) {
    triangle(a, b, c, color);
    triangle(a, c, d, color);
}

void MeshBuilder::gradientQuad(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Rgba ca, Rgba cb, Rgba cc, Rgba cd) {
    vertex(a, ca);
    vertex(b, cb);
    vertex(c, cc);
    vertex(a, ca);
    vertex(c, cc);
    vertex(d, cd);
}

void MeshBuilder::convexPolygon(std::span<const Vec2> points, Rgba color) {
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        triangle(points[0], points[i], points[i + 1], color);
    }
}

void buildRoadMesh(const Road& road, double sFrom, double sTo, Vec2 origin, std::vector<ColoredVertex>& out) {
    sFrom = std::max(sFrom, 0.0);
    sTo = std::min(sTo, road.length());
    if (sTo <= sFrom) {
        return;
    }
    MeshBuilder mb(out, origin);
    const double half = road.halfWidth();
    const RoadParams& rp = road.params();

    lateralStrip(mb, road, sFrom, sTo, -half - rp.shoulderM, -half, kShoulder, false);
    lateralStrip(mb, road, sFrom, sTo, half, half + rp.shoulderM, kShoulder, false);
    lateralStrip(mb, road, sFrom, sTo, -half, half, kAsphalt, false);
    // Solid edge lines.
    lateralStrip(mb, road, sFrom, sTo, -half, -half + kLineWidth, kEdgeLine, false);
    lateralStrip(mb, road, sFrom, sTo, half - kLineWidth, half, kEdgeLine, false);
    // Dashed dividers between lanes.
    for (int lane = 0; lane + 1 < rp.laneCount; ++lane) {
        const double boundary = road.laneCenterOffset(lane) + 0.5 * rp.laneWidthM;
        lateralStrip(mb, road, sFrom, sTo, boundary - 0.5 * kLineWidth, boundary + 0.5 * kLineWidth, kLaneDash, true);
    }
}

void buildPlannedPathMesh(const Road& road, double sFrom, double lengthM, double startLateral, double targetLateral,
                          double blendM, Vec2 origin, Rgba color, std::vector<ColoredVertex>& out) {
    MeshBuilder mb(out, origin);
    constexpr double kHalfWidth = 0.9;
    constexpr double kStep = 2.0;
    const double sEnd = std::min(sFrom + lengthM, road.length());
    const auto lateralAt = [&](double s) {
        const double t = blendM > 0.0 ? std::clamp((s - sFrom) / blendM, 0.0, 1.0) : 1.0;
        const double e = t * t * (3.0 - 2.0 * t);
        return startLateral + (targetLateral - startLateral) * e;
    };
    for (double s = sFrom; s < sEnd; s += kStep) {
        const double s1 = std::min(s + kStep, sEnd);
        // Fade out toward the far end.
        const double fade = 1.0 - (s - sFrom) / lengthM;
        const Rgba c = Rgba::premultiplied(color.r, color.g, color.b, (color.a / 255.0) * fade);
        const RoadPoint p0 = road.at(s);
        const RoadPoint p1 = road.at(s1);
        const Vec2 c0 = p0.position + leftNormal(p0.heading) * lateralAt(s);
        const Vec2 c1 = p1.position + leftNormal(p1.heading) * lateralAt(s1);
        const Vec2 n0 = leftNormal(p0.heading) * kHalfWidth;
        const Vec2 n1 = leftNormal(p1.heading) * kHalfWidth;
        mb.quad(c0 - n0, c1 - n1, c1 + n1, c0 + n0, c);
    }
}

int plannedLane(int lane, double laneOffsetM, TurnSignal signal, int laneCount) noexcept {
    if (signal == TurnSignal::Left && laneOffsetM >= 0.0 && lane + 1 < laneCount) {
        return lane + 1;
    }
    if (signal == TurnSignal::Right && laneOffsetM <= 0.0 && lane > 0) {
        return lane - 1;
    }
    return lane;
}

void buildTrailMesh(std::span<const Vec2> points, double widthM, Vec2 origin, std::vector<ColoredVertex>& out) {
    if (points.size() < 2) {
        return;
    }
    MeshBuilder mb(out, origin);
    const double half = 0.5 * widthM;
    const auto normalAt = [&](std::size_t i) {
        const Vec2 a = points[i == 0 ? 0 : i - 1];
        const Vec2 b = points[std::min(i + 1, points.size() - 1)];
        const Vec2 d = b - a;
        const double len = length(d);
        return len > 1e-9 ? Vec2{-d.y / len, d.x / len} : Vec2{0.0, 0.0};
    };
    const double n = static_cast<double>(points.size() - 1);
    Vec2 prevNormal = normalAt(0);
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        const Vec2 nextNormal = normalAt(i + 1);
        const double alpha = 0.55 * (static_cast<double>(i) / n); // oldest end fades to transparent
        const Rgba c = Rgba::premultiplied(61, 123, 255, alpha);
        mb.quad(points[i] - prevNormal * half, points[i + 1] - nextNormal * half, points[i + 1] + nextNormal * half,
                points[i] + prevNormal * half, c);
        prevNormal = nextNormal;
    }
}

void appendVehicleMesh(MeshBuilder& mb, const Pose2& pose, const VehicleAppearance& look) {
    const double hl = 0.5 * look.length;
    const double hw = 0.5 * look.width;
    const double chamfer = 0.35;
    const auto w = [&pose](double x, double y) { return pose.toWorld({x, y}); };

    // Wheels first so the body overlaps their inner halves.
    const double wheelL = 0.70;
    const double wheelW = 0.26;
    const double axleFront = hl - 0.95;
    const double axleRear = -hl + 0.95;
    const Rgba tyre{14, 15, 17, 255};
    const auto wheel = [&](double cx, double cy, double angle) {
        const Pose2 wp{pose.toWorld({cx, cy}), pose.heading + angle};
        mb.quad(wp.toWorld({-wheelL / 2, -wheelW / 2}), wp.toWorld({wheelL / 2, -wheelW / 2}),
                wp.toWorld({wheelL / 2, wheelW / 2}), wp.toWorld({-wheelL / 2, wheelW / 2}), tyre);
    };
    wheel(axleFront, hw - 0.12, look.roadWheelAngle);
    wheel(axleFront, -hw + 0.12, look.roadWheelAngle);
    wheel(axleRear, hw - 0.12, 0.0);
    wheel(axleRear, -hw + 0.12, 0.0);

    const std::array<Vec2, 8> body{w(hl, hw - chamfer),        w(hl - chamfer, hw),         w(-hl + chamfer * 0.6, hw),
                                   w(-hl, hw - chamfer * 0.6), w(-hl, -hw + chamfer * 0.6), w(-hl + chamfer * 0.6, -hw),
                                   w(hl - chamfer, -hw),       w(hl, -hw + chamfer)};
    mb.convexPolygon(body, look.body);

    // Glass canopy: windshield to rear window as one dark trapezoid, roof slightly lighter.
    const std::array<Vec2, 4> glass{w(hl * 0.42, hw * 0.78), w(-hl * 0.70, hw * 0.80), w(-hl * 0.70, -hw * 0.80),
                                    w(hl * 0.42, -hw * 0.78)};
    mb.convexPolygon(glass, look.glass);
    const Rgba roof{static_cast<std::uint8_t>((look.glass.r + look.body.r) / 2),
                    static_cast<std::uint8_t>((look.glass.g + look.body.g) / 2),
                    static_cast<std::uint8_t>((look.glass.b + look.body.b) / 2), 255};
    const std::array<Vec2, 4> roofPanel{w(hl * 0.12, hw * 0.66), w(-hl * 0.45, hw * 0.68), w(-hl * 0.45, -hw * 0.68),
                                        w(hl * 0.12, -hw * 0.66)};
    mb.convexPolygon(roofPanel, roof);

    // Lights.
    const Rgba head{255, 248, 225, 255};
    const Rgba tailOff{120, 20, 24, 255};
    const Rgba tailOn{255, 40, 48, 255};
    const Rgba amber{255, 170, 0, 255};
    const Rgba reverseWhite{240, 240, 240, 255};
    const auto lamp = [&](double x0, double x1, double y0, double y1, Rgba c) {
        mb.quad(w(x0, y0), w(x1, y0), w(x1, y1), w(x0, y1), c);
    };
    lamp(hl - 0.12, hl - 0.02, hw * 0.45, hw * 0.85, head);
    lamp(hl - 0.12, hl - 0.02, -hw * 0.85, -hw * 0.45, head);
    const Rgba tail = look.lights.braking ? tailOn : tailOff;
    lamp(-hl + 0.02, -hl + 0.14, hw * 0.40, hw * 0.85, tail);
    lamp(-hl + 0.02, -hl + 0.14, -hw * 0.85, -hw * 0.40, tail);
    if (look.lights.reversing) {
        lamp(-hl + 0.02, -hl + 0.10, -hw * 0.20, hw * 0.20, reverseWhite);
    }
    if (look.lights.leftSignalOn) {
        lamp(hl - 0.30, hl - 0.05, hw - 0.12, hw + 0.02, amber);
        lamp(-hl + 0.05, -hl + 0.30, hw - 0.12, hw + 0.02, amber);
    }
    if (look.lights.rightSignalOn) {
        lamp(hl - 0.30, hl - 0.05, -hw - 0.02, -hw + 0.12, amber);
        lamp(-hl + 0.05, -hl + 0.30, -hw - 0.02, -hw + 0.12, amber);
    }
}

void buildTrackedObjectsMesh(std::span<const TrackedObject> objects, Vec2 origin, std::vector<ColoredVertex>& out) {
    MeshBuilder mb(out, origin);
    for (const TrackedObject& o : objects) {
        VehicleAppearance look;
        look.length = static_cast<double>(o.length);
        look.width = static_cast<double>(o.width);
        look.body = Rgba{112, 122, 136, 255};
        look.glass = Rgba{44, 50, 60, 255};
        appendVehicleMesh(mb, Pose2{{o.x, o.y}, static_cast<double>(o.heading)}, look);
    }
}

// ---- 3D solids --------------------------------------------------------------------------

namespace {

constexpr std::array<Rgba, 6> kTrafficPalette{{
    {128, 138, 152, 255}, // graphite
    {176, 182, 190, 255}, // silver
    {72, 80, 94, 255},    // slate
    {150, 62, 60, 255},   // muted red
    {64, 92, 132, 255},   // steel blue
    {206, 208, 210, 255}, // pearl
}};

double smoothstep(double e0, double e1, double x) noexcept {
    const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

Rgba scaleRgb(Rgba c, double k) noexcept {
    const auto ch = [k](std::uint8_t v) { return static_cast<std::uint8_t>(std::clamp(v * k, 0.0, 255.0) + 0.5); };
    return Rgba{ch(c.r), ch(c.g), ch(c.b), c.a};
}

Rgba mixRgb(Rgba a, Rgba b, double t) noexcept {
    const auto ch = [t](std::uint8_t x, std::uint8_t y) {
        return static_cast<std::uint8_t>(std::clamp(x + (y - x) * t, 0.0, 255.0) + 0.5);
    };
    return Rgba{ch(a.r, b.r), ch(a.g, b.g), ch(a.b, b.b), 255};
}

/// Emits convex planar faces with flat shading, fog and back-face culling.
class SolidBuilder {
public:
    SolidBuilder(std::vector<ColoredVertex3>& out, const SolidShading& shading) noexcept
        : out_(out), shading_(shading) {}

    /// `emissive` faces (lamps) skip lighting but still fog.
    void face(std::span<const Vec3> pts, Rgba color, bool emissive = false) {
        if (pts.size() < 3) {
            return;
        }
        Vec3 centre{};
        for (const Vec3& p : pts) {
            centre = centre + p;
        }
        centre = centre * (1.0 / static_cast<double>(pts.size()));
        const Vec3 normal = normalized(cross(pts[1] - pts[0], pts[2] - pts[0]));
        if (dot(normal, shading_.eye - centre) <= 0.0) {
            return; // facing away from the camera
        }
        Rgba c = color;
        if (!emissive) {
            const double diffuse = std::max(0.0, dot(normal, shading_.toLight));
            c = scaleRgb(color, shading_.ambient + (1.0 - shading_.ambient) * diffuse);
        }
        const double dx = centre.x - shading_.eye.x;
        const double dy = centre.y - shading_.eye.y;
        c = mixRgb(c, shading_.fog, smoothstep(shading_.fogStartM, shading_.fogEndM, std::hypot(dx, dy)));
        for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
            emit(pts[0], c);
            emit(pts[i], c);
            emit(pts[i + 1], c);
        }
    }

    void quad(Vec3 a, Vec3 b, Vec3 c, Vec3 d, Rgba color, bool emissive = false) {
        const std::array<Vec3, 4> q{a, b, c, d};
        face(q, color, emissive);
    }

    /// Frustum between two convex counter-clockwise outlines of equal size; no bottom face.
    template <std::size_t N>
    void prism(const std::array<Vec3, N>& bottom, const std::array<Vec3, N>& top, Rgba side, Rgba cap) {
        for (std::size_t i = 0; i < N; ++i) {
            const std::size_t j = (i + 1) % N;
            quad(bottom[i], bottom[j], top[j], top[i], side);
        }
        face(top, cap);
    }

private:
    void emit(Vec3 p, Rgba c) {
        out_.push_back(ColoredVertex3{static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z), c.r,
                                      c.g, c.b, c.a});
    }

    std::vector<ColoredVertex3>& out_;
    const SolidShading& shading_;
};

/// A point on a vertical-ish face spanned by bottom edge (b0, b1) and top edge (t0, t1), at
/// fraction u along the edge and v up the face, nudged outwards so it draws over the face.
Vec3 onFace(Vec3 b0, Vec3 b1, Vec3 t0, Vec3 t1, double u, double v, Vec3 outward) {
    const Vec3 bottom = b0 + (b1 - b0) * u;
    const Vec3 top = t0 + (t1 - t0) * u;
    return bottom + (top - bottom) * v + outward * 0.02;
}

void appendSolidCar(SolidBuilder& sb, const SolidCar& car, Vec2 origin) {
    const VehicleAppearance& look = car.look;
    const Pose2& pose = car.pose;
    const double hl = 0.5 * look.length;
    const double hw = 0.5 * look.width;
    const auto at = [&](double x, double y, double z) {
        const Vec2 p = pose.toWorld({x, y}) - origin;
        return Vec3{p.x, p.y, z};
    };

    // Wheels: boxes, fronts steered. Drawn first so the body covers their inner parts.
    const Rgba tyre{20, 21, 24, 255};
    const double wheelR = 0.34;
    const double wheelW = 0.24;
    const auto wheel = [&](double cx, double cy, double angle) {
        const Pose2 wp{pose.toWorld({cx, cy}), pose.heading + angle};
        const auto wpt = [&](double x, double y, double z) {
            const Vec2 p = wp.toWorld({x, y}) - origin;
            return Vec3{p.x, p.y, z};
        };
        const std::array<Vec3, 4> bottom{wpt(wheelR, wheelW / 2, 0.0), wpt(-wheelR, wheelW / 2, 0.0),
                                         wpt(-wheelR, -wheelW / 2, 0.0), wpt(wheelR, -wheelW / 2, 0.0)};
        const std::array<Vec3, 4> top{wpt(wheelR, wheelW / 2, 2 * wheelR), wpt(-wheelR, wheelW / 2, 2 * wheelR),
                                      wpt(-wheelR, -wheelW / 2, 2 * wheelR), wpt(wheelR, -wheelW / 2, 2 * wheelR)};
        sb.prism(bottom, top, tyre, tyre);
    };
    const double axleFront = hl - 0.95;
    const double axleRear = -hl + 0.95;
    const double track = hw - 0.14;
    wheel(axleFront, track, look.roadWheelAngle);
    wheel(axleFront, -track, look.roadWheelAngle);
    wheel(axleRear, track, 0.0);
    wheel(axleRear, -track, 0.0);

    // Body: chamfered octagon, tapering inwards towards the beltline for a rounded look.
    const double ch = 0.36;
    const double z0 = 0.26;
    const double z1 = 0.86;
    const double inX = 0.16;
    const double inY = 0.09;
    const std::array<Vec2, 8> plan{Vec2{hl, hw - ch},        Vec2{hl - ch, hw},         Vec2{-hl + ch * 0.6, hw},
                                   Vec2{-hl, hw - ch * 0.6}, Vec2{-hl, -hw + ch * 0.6}, Vec2{-hl + ch * 0.6, -hw},
                                   Vec2{hl - ch, -hw},       Vec2{hl, -hw + ch}};
    std::array<Vec3, 8> bodyB{};
    std::array<Vec3, 8> bodyT{};
    for (std::size_t i = 0; i < plan.size(); ++i) {
        const Vec2 q = plan[i];
        bodyB[i] = at(q.x, q.y, z0);
        bodyT[i] = at(q.x - std::copysign(inX, q.x), q.y - std::copysign(inY, q.y), z1);
    }
    sb.prism(bodyB, bodyT, look.body, look.body);

    // Cabin: glass sides, darker roof.
    const double cz1 = 1.44;
    // Fastback profile: long raked windshield and rear glass, short roof.
    const std::array<Vec3, 4> cabB{at(hl * 0.40, hw * 0.80, z1), at(-hl * 0.78, hw * 0.80, z1),
                                   at(-hl * 0.78, -hw * 0.80, z1), at(hl * 0.40, -hw * 0.80, z1)};
    const std::array<Vec3, 4> cabT{at(-hl * 0.02, hw * 0.60, cz1), at(-hl * 0.42, hw * 0.60, cz1),
                                   at(-hl * 0.42, -hw * 0.60, cz1), at(-hl * 0.02, -hw * 0.60, cz1)};
    const Rgba roof = mixRgb(look.glass, look.body, 0.25);
    sb.prism(cabB, cabT, look.glass, roof);

    // Lamps on the body faces. Rear face = plan edge 3 -> 4, front face = edge 7 -> 0.
    const Vec2 fwd2 = unitFromHeading(pose.heading);
    const Vec2 left2 = leftNormal(pose.heading);
    const Vec3 back{-fwd2.x, -fwd2.y, 0};
    const Vec3 front{fwd2.x, fwd2.y, 0};
    const Vec3 leftOut{left2.x, left2.y, 0};
    const auto lamp = [&](std::size_t i, std::size_t j, double u0, double u1, double v0, double v1, Vec3 out, Rgba c) {
        sb.quad(onFace(bodyB[i], bodyB[j], bodyT[i], bodyT[j], u0, v0, out),
                onFace(bodyB[i], bodyB[j], bodyT[i], bodyT[j], u1, v0, out),
                onFace(bodyB[i], bodyB[j], bodyT[i], bodyT[j], u1, v1, out),
                onFace(bodyB[i], bodyB[j], bodyT[i], bodyT[j], u0, v1, out), c, true);
    };
    const bool braking = look.lights.braking;
    const Rgba tail = braking ? Rgba{255, 52, 60, 255} : Rgba{150, 26, 32, 255};
    lamp(3, 4, 0.06, 0.36, 0.52, 0.76, back, tail);
    lamp(3, 4, 0.64, 0.94, 0.52, 0.76, back, tail);
    if (braking) {
        lamp(3, 4, 0.36, 0.64, 0.66, 0.74, back, Rgba{255, 70, 78, 255}); // light bar
    }
    if (look.lights.reversing) {
        lamp(3, 4, 0.42, 0.58, 0.40, 0.52, back, Rgba{245, 245, 240, 255});
    }
    const Rgba head{255, 246, 222, 255};
    lamp(7, 0, 0.04, 0.30, 0.56, 0.74, front, head);
    lamp(7, 0, 0.70, 0.96, 0.56, 0.74, front, head);
    const Rgba amber{255, 172, 20, 255};
    if (look.lights.leftSignalOn) {
        lamp(3, 4, 0.0, 0.14, 0.36, 0.56, back, amber);
        lamp(7, 0, 0.86, 1.0, 0.40, 0.58, front, amber);
        lamp(1, 2, 0.04, 0.16, 0.55, 0.80, leftOut, amber);
    }
    if (look.lights.rightSignalOn) {
        lamp(3, 4, 0.86, 1.0, 0.36, 0.56, back, amber);
        lamp(7, 0, 0.0, 0.14, 0.40, 0.58, front, amber);
        lamp(5, 6, 0.84, 0.96, 0.55, 0.80, leftOut * -1.0, amber);
    }
}

} // namespace

SolidCar solidCarFor(const TrackedObject& o) {
    SolidCar car;
    car.pose = Pose2{{o.x, o.y}, static_cast<double>(o.heading)};
    car.look.length = static_cast<double>(o.length);
    car.look.width = static_cast<double>(o.width);
    car.look.body = kTrafficPalette[o.id % kTrafficPalette.size()];
    car.look.glass = Rgba{36, 42, 52, 255};
    return car;
}

void buildSceneSolids(std::span<const SolidCar> cars, std::span<const Vec2> posts, Vec2 origin,
                      const SolidShading& shading, std::vector<ColoredVertex3>& out) {
    // Painter's algorithm: objects never interpenetrate, so far-to-near by centre distance is
    // exact for whole objects; within a car, culled convex parts are emitted in a safe order.
    struct Item {
        double distSq;
        std::size_t index; ///< < cars.size(): a car; otherwise a post
    };
    std::array<Item, kMaxSceneSolids> order{};
    std::size_t n = 0;
    const auto push = [&](Vec2 world, std::size_t index) {
        if (n == order.size()) {
            return;
        }
        const Vec2 p = world - origin;
        const double dx = p.x - shading.eye.x;
        const double dy = p.y - shading.eye.y;
        order[n++] = Item{dx * dx + dy * dy, index};
    };
    for (std::size_t i = 0; i < cars.size(); ++i) {
        push(cars[i].pose.position, i);
    }
    for (std::size_t i = 0; i < posts.size(); ++i) {
        push(posts[i], cars.size() + i);
    }
    std::sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(n),
              [](const Item& a, const Item& b) { return a.distSq > b.distSq; });

    SolidBuilder sb(out, shading);
    const Rgba postBody{196, 200, 206, 255};
    const Rgba reflector{255, 176, 40, 255};
    for (std::size_t k = 0; k < n; ++k) {
        const std::size_t idx = order[k].index;
        if (idx < cars.size()) {
            appendSolidCar(sb, cars[idx], origin);
            continue;
        }
        const Vec2 base = posts[idx - cars.size()] - origin;
        constexpr double r = 0.07;
        constexpr double h = 0.95;
        const auto ring = [&](double z) {
            return std::array<Vec3, 4>{Vec3{base.x + r, base.y + r, z}, Vec3{base.x - r, base.y + r, z},
                                       Vec3{base.x - r, base.y - r, z}, Vec3{base.x + r, base.y - r, z}};
        };
        sb.prism(ring(0.0), ring(h - 0.18), postBody, postBody);
        sb.prism(ring(h - 0.18), ring(h), reflector, reflector);
    }
}

void roadsidePosts(const Road& road, double sFrom, double sTo, double spacingM, std::vector<Vec2>& out) {
    if (spacingM <= 0.0) {
        return;
    }
    sFrom = std::max(sFrom, road.startS());
    sTo = std::min(sTo, road.length());
    const double offset = road.halfWidth() + 0.6 * road.params().shoulderM;
    // Anchor to multiples of the spacing so posts stay put as the window slides.
    for (double s = std::ceil(sFrom / spacingM) * spacingM; s < sTo; s += spacingM) {
        const RoadPoint p = road.at(s);
        const Vec2 n = leftNormal(p.heading);
        out.push_back(p.position + n * offset);
        out.push_back(p.position - n * offset);
    }
}

void buildVehicleShadows(std::span<const SolidCar> cars, Vec2 origin, std::vector<ColoredVertex>& out) {
    MeshBuilder mb(out, origin);
    const Rgba core = Rgba::premultiplied(0, 0, 0, 0.55);
    const Rgba clear = Rgba::premultiplied(0, 0, 0, 0.0);
    for (const SolidCar& car : cars) {
        const double hl = 0.5 * car.look.length;
        const double hw = 0.5 * car.look.width;
        const auto w = [&](double x, double y) { return car.pose.toWorld({x, y}); };
        const std::array<Vec2, 4> inner{w(hl - 0.1, hw - 0.05), w(-hl + 0.1, hw - 0.05), w(-hl + 0.1, -hw + 0.05),
                                        w(hl - 0.1, -hw + 0.05)};
        const double grow = 0.45;
        const std::array<Vec2, 4> outer{w(hl + grow, hw + grow), w(-hl - grow, hw + grow), w(-hl - grow, -hw - grow),
                                        w(hl + grow, -hw - grow)};
        mb.convexPolygon(inner, core);
        for (std::size_t i = 0; i < 4; ++i) {
            const std::size_t j = (i + 1) % 4;
            mb.gradientQuad(inner[i], outer[i], outer[j], inner[j], core, clear, clear, core);
        }
    }
}

} // namespace rvn
