#include "scene_geometry.hpp"

#include <QtTest>

#include <cmath>

using namespace rvn;

namespace {
Vec3 at(const ColoredVertex3& v) {
    return {static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)};
}
Vec2 at2(float x, float y) {
    return {static_cast<double>(x), static_cast<double>(y)};
}
bool allFinite(const std::vector<ColoredVertex>& v) {
    return std::all_of(v.begin(), v.end(),
                       [](const ColoredVertex& c) { return std::isfinite(c.x) && std::isfinite(c.y); });
}
} // namespace

class TstSceneGeometry : public QObject {
    Q_OBJECT

private slots:
    void premultipliedAlpha() {
        constexpr Rgba c = Rgba::premultiplied(200, 100, 50, 0.5);
        QCOMPARE(int(c.r), 100);
        QCOMPARE(int(c.g), 50);
        QCOMPARE(int(c.b), 25);
        QCOMPARE(int(c.a), 128);
        constexpr Rgba clamped = Rgba::premultiplied(10, 10, 10, 2.0);
        QCOMPARE(int(clamped.a), 255);
    }

    void roadMeshIsTrianglesAndFinite() {
        Road road(3);
        road.ensureLength(2000);
        std::vector<ColoredVertex> v;
        buildRoadMesh(road, 100.0, 700.0, road.at(400.0).position, v);
        QVERIFY(!v.empty());
        QCOMPARE(v.size() % 3, std::size_t{0});
        QVERIFY(allFinite(v));
        // Budget: ~35 vertices per metre. Guard against an accidental quadratic blow-up.
        QVERIFY2(v.size() < 600 * 45, qPrintable(QString::number(v.size())));
    }

    void floatingOriginKeepsCoordinatesSmall() {
        Road road(3);
        road.ensureLength(60'000);
        const Vec2 origin = road.at(55'000.0).position;
        std::vector<ColoredVertex> v;
        buildRoadMesh(road, 54'800.0, 55'200.0, origin, v);
        for (const auto& c : v) {
            QVERIFY(std::abs(c.x) < 300.0F && std::abs(c.y) < 300.0F);
        }
    }

    void emptyAndDegenerateInputs() {
        Road road(3);
        std::vector<ColoredVertex> v;
        buildRoadMesh(road, 500.0, 400.0, {}, v); // reversed range
        QVERIFY(v.empty());
        const std::vector<Vec2> one{{0, 0}};
        buildTrailMesh(one, 1.0, {}, v);
        QVERIFY(v.empty());
        const std::vector<Vec2> dup{{0, 0}, {0, 0}, {0, 0}};
        buildTrailMesh(dup, 1.0, {}, v); // zero-length segments must not produce NaN
        QVERIFY(allFinite(v));
    }

    void trailFadesFromOldToNew() {
        std::vector<Vec2> pts;
        for (int i = 0; i < 50; ++i) {
            pts.push_back({static_cast<double>(i), 0.0});
        }
        std::vector<ColoredVertex> v;
        buildTrailMesh(pts, 1.0, {}, v);
        QCOMPARE(v.size(), std::size_t{49 * 6});
        QVERIFY(v.front().a < v.back().a);
    }

    void vehicleMeshTracksPose() {
        std::vector<ColoredVertex> v;
        MeshBuilder mb(v, {100.0, 100.0});
        appendVehicleMesh(mb, Pose2{{110.0, 100.0}, 0.0}, VehicleAppearance{});
        QVERIFY(!v.empty());
        float minX = 1e9F;
        float maxX = -1e9F;
        for (const auto& c : v) {
            minX = std::min(minX, c.x);
            maxX = std::max(maxX, c.x);
        }
        // Centred at x = 10 (relative to the origin), ~4.7 m long.
        QVERIFY(std::abs((minX + maxX) / 2.0F - 10.0F) < 0.2F);
        QVERIFY(std::abs((maxX - minX) - 4.72F) < 0.2F);
    }

    void lightsAddGeometry() {
        std::vector<ColoredVertex> plain;
        std::vector<ColoredVertex> lit;
        MeshBuilder a(plain, {});
        MeshBuilder b(lit, {});
        VehicleAppearance look;
        appendVehicleMesh(a, {}, look);
        look.lights.leftSignalOn = true;
        look.lights.reversing = true;
        appendVehicleMesh(b, {}, look);
        QVERIFY(lit.size() > plain.size());
    }

    void solidsCullBackFacesAndSortFarToNear() {
        // Camera behind and above, looking east along +x.
        SolidShading shading;
        shading.eye = Vec3{-12.0, 0.0, 6.0};
        SolidCar near;
        near.pose = Pose2{{0.0, 0.0}, 0.0};
        SolidCar far = near;
        far.pose.position = {60.0, 0.0};
        far.look.body = Rgba{200, 0, 0, 255};

        std::vector<ColoredVertex3> one;
        buildSceneSolids(std::span<const SolidCar>(&near, 1), {}, Vec2{}, shading, one);
        QVERIFY(!one.empty());
        QCOMPARE(one.size() % 3, std::size_t{0});
        // Every emitted triangle faces the camera (counter-clockwise outward winding).
        for (std::size_t i = 0; i < one.size(); i += 3) {
            const Vec3 a = at(one[i]);
            const Vec3 b = at(one[i + 1]);
            const Vec3 c = at(one[i + 2]);
            const Vec3 n = cross(b - a, c - a);
            QVERIFY(dot(n, shading.eye - a) > -1e-3);
        }
        // Culling roughly halves the geometry: a car is not emitted in full.
        QVERIFY2(one.size() < 400, qPrintable(QString::number(one.size())));

        // Two cars given near-first come out far-first (painter's algorithm).
        const std::array<SolidCar, 2> cars{near, far};
        std::vector<ColoredVertex3> two;
        buildSceneSolids(cars, {}, Vec2{}, shading, two);
        QVERIFY(two.size() > one.size());
        QVERIFY(two.front().x > 50.0F); // first triangles belong to the far car
        QVERIFY(two.back().x < 10.0F);
    }

    void solidsFogIntoTheHorizon() {
        SolidShading shading;
        shading.eye = Vec3{0.0, 0.0, 5.0};
        SolidCar car;
        car.look.body = Rgba{250, 250, 250, 255};
        car.pose = Pose2{{shading.fogEndM + 100.0, 0.0}, 0.0};
        std::vector<ColoredVertex3> v;
        buildSceneSolids(std::span<const SolidCar>(&car, 1), {}, Vec2{}, shading, v);
        QVERIFY(!v.empty());
        for (const ColoredVertex3& p : v) {
            QCOMPARE(int(p.r), int(shading.fog.r)); // fully fogged beyond fogEndM
            QCOMPARE(int(p.b), int(shading.fog.b));
        }
    }

    void postsAndCarsShareOneDepthOrder() {
        Road road(5);
        road.ensureLength(800.0);
        std::vector<Vec2> posts;
        roadsidePosts(road, 100.0, 300.0, 25.0, posts);
        QCOMPARE(posts.size(), std::size_t{16}); // 8 stations x both sides
        // Posts sit outside the carriageway, symmetric about the centreline.
        const RoadProjection proj = road.project(posts[0], 100.0);
        QVERIFY(std::abs(proj.lateral) > road.halfWidth());

        SolidShading shading;
        const RoadPoint at = road.at(80.0);
        shading.eye = Vec3{at.position.x, at.position.y, 6.0};
        SolidCar car = solidCarFor(TrackedObject{3, road.at(320.0).position.x, road.at(320.0).position.y,
                                                 static_cast<float>(road.at(320.0).heading)});
        std::vector<ColoredVertex3> v;
        buildSceneSolids(std::span<const SolidCar>(&car, 1), posts, Vec2{}, shading, v);
        // The car is farther than every post, so it is drawn first.
        const Vec2 first = at2(v.front().x, v.front().y);
        QVERIFY(length(first - road.at(320.0).position) < 4.0);
    }

    void shadowsAreSoftAndUnderTheCar() {
        SolidCar car;
        car.pose = Pose2{{5.0, 5.0}, 0.3};
        std::vector<ColoredVertex> v;
        buildVehicleShadows(std::span<const SolidCar>(&car, 1), Vec2{}, v);
        QVERIFY(!v.empty());
        bool sawClear = false;
        bool sawDark = false;
        for (const ColoredVertex& p : v) {
            sawClear = sawClear || p.a == 0;
            sawDark = sawDark || p.a > 100;
            QVERIFY(length(at2(p.x, p.y) - car.pose.position) < 4.0);
        }
        QVERIFY(sawClear && sawDark);
    }

    void plannedPathLeadsIntoTheTargetLane() {
        // Left change from lane 1: aim for lane 2 until the car crosses over, then stay.
        QCOMPARE(plannedLane(1, 0.4, TurnSignal::Left, 3), 2);
        QCOMPARE(plannedLane(2, -1.5, TurnSignal::Left, 3), 2); // crossed: offset flipped sign
        QCOMPARE(plannedLane(2, 0.2, TurnSignal::Left, 3), 2);  // no lane further left
        QCOMPARE(plannedLane(1, -0.4, TurnSignal::Right, 3), 0);
        QCOMPARE(plannedLane(1, 0.0, TurnSignal::Off, 3), 1);

        Road road(4);
        road.ensureLength(400.0);
        std::vector<ColoredVertex> v;
        const double from = road.laneCenterOffset(1);
        const double to = road.laneCenterOffset(2);
        buildPlannedPathMesh(road, 100.0, 60.0, from, to, 30.0, Vec2{}, Rgba{61, 123, 255, 150}, v);
        QVERIFY(!v.empty());
        // First quad starts at the car's lateral offset; the last one sits in the target lane.
        const RoadProjection first = road.project(at2(v[0].x, v[0].y), 100.0);
        const RoadProjection last = road.project(at2(v[v.size() - 2].x, v[v.size() - 2].y), 158.0);
        QVERIFY2(std::abs(first.lateral - (from - 0.9)) < 0.05, qPrintable(QString::number(first.lateral)));
        QVERIFY2(std::abs(last.lateral - (to + 0.9)) < 0.05, qPrintable(QString::number(last.lateral)));
    }
};

QTEST_GUILESS_MAIN(TstSceneGeometry)
#include "tst_scene_geometry.moc"
