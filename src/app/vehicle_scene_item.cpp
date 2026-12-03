#include "vehicle_scene_item.hpp"

#include "vehicle_view_model.hpp"

#include <QMatrix4x4>
#include <QSGGeometryNode>
#include <QSGTransformNode>
#include <QSGVertexColorMaterial>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>

namespace rvn {
namespace {

constexpr double kRoadBehindM = 250.0;
constexpr double kRoadAheadM = 550.0;
constexpr double kRebuildDistanceM = 150.0;

static_assert(sizeof(ColoredVertex) == sizeof(QSGGeometry::ColoredPoint2D));

/// Position (x, y, z) + colour, matching ColoredVertex3. The vertex-colour material's shader
/// takes a vec4 position, so the missing w defaults to 1.
const QSGGeometry::AttributeSet& coloredPoint3DAttributes() {
    static const QSGGeometry::Attribute attributes[] = {
        QSGGeometry::Attribute::createWithAttributeType(0, 3, QSGGeometry::FloatType, QSGGeometry::PositionAttribute),
        QSGGeometry::Attribute::createWithAttributeType(1, 4, QSGGeometry::UnsignedByteType,
                                                        QSGGeometry::ColorAttribute),
    };
    static const QSGGeometry::AttributeSet set = {2, sizeof(ColoredVertex3), attributes};
    return set;
}

/// One vertex-coloured triangle mesh in the scene graph.
QSGGeometryNode*
makeMeshNode(QSGGeometry::DataPattern pattern,
             const QSGGeometry::AttributeSet& attributes = QSGGeometry::defaultAttributes_ColoredPoint2D()) {
    auto* geometry = new QSGGeometry(attributes, 0);
    geometry->setDrawingMode(QSGGeometry::DrawTriangles);
    geometry->setVertexDataPattern(pattern);
    auto* node = new QSGGeometryNode;
    node->setGeometry(geometry);
    node->setMaterial(new QSGVertexColorMaterial);
    node->setFlags(QSGNode::OwnsGeometry | QSGNode::OwnsMaterial);
    return node;
}

template <typename Vertex> void upload(QSGGeometryNode* node, const std::vector<Vertex>& vertices) {
    QSGGeometry* g = node->geometry();
    Q_ASSERT(g->sizeOfVertex() == static_cast<int>(sizeof(Vertex)));
    const int count = static_cast<int>(vertices.size());
    if (g->vertexCount() != count) {
        g->allocate(count); // reallocates only when the size changes
    }
    if (count > 0) {
        std::memcpy(g->vertexData(), vertices.data(), vertices.size() * sizeof(Vertex));
    }
    node->markDirty(QSGNode::DirtyGeometry);
}

/// Root of our subtree. Holding the child pointers avoids walking the node tree each frame.
struct SceneRoot : QSGTransformNode {
    QSGGeometryNode* road = makeMeshNode(QSGGeometry::StaticPattern);
    QSGGeometryNode* plannedPath = makeMeshNode(QSGGeometry::StreamPattern);
    QSGGeometryNode* trail = makeMeshNode(QSGGeometry::StreamPattern);
    QSGGeometryNode* shadows = makeMeshNode(QSGGeometry::StreamPattern);
    QSGGeometryNode* cars = makeMeshNode(QSGGeometry::StreamPattern, coloredPoint3DAttributes());

    SceneRoot() {
        // Draw order = child order (back to front).
        for (QSGNode* n : {static_cast<QSGNode*>(road), static_cast<QSGNode*>(plannedPath),
                           static_cast<QSGNode*>(trail), static_cast<QSGNode*>(shadows), static_cast<QSGNode*>(cars)}) {
            appendChildNode(n);
            n->setFlag(QSGNode::OwnedByParent);
        }
    }
};

} // namespace

VehicleSceneItem::VehicleSceneItem(QQuickItem* parent) : QQuickItem(parent) {
    setFlag(ItemHasContents, true);
    trail_.reserve(TelemetryConsumer::kTrailCapacity);
    scratch_.reserve(32 * 1024);
    solids_.reserve(4 * 1024);
    cars_.reserve(kMaxTrackedObjects + 1);
    posts_.reserve(kMaxSceneSolids);
}

VehicleSceneItem::~VehicleSceneItem() = default;

void VehicleSceneItem::setVehicle(VehicleViewModel* vehicle) {
    if (vehicle_ == vehicle) {
        return;
    }
    if (vehicle_) {
        disconnect(vehicle_, nullptr, this, nullptr);
    }
    vehicle_ = vehicle;
    if (vehicle_) {
        road_ = std::make_unique<Road>(static_cast<std::uint64_t>(vehicle_->roadSeed()));
        roadDirty_ = true;
        connect(vehicle_, &VehicleViewModel::telemetryChanged, this, &VehicleSceneItem::snapshot);
    }
    emit vehicleChanged();
}

void VehicleSceneItem::setPixelsPerMeter(double ppm) {
    ppm = std::clamp(ppm, 1.0, 60.0);
    if (qFuzzyCompare(ppm, pixelsPerMeter_)) {
        return;
    }
    pixelsPerMeter_ = ppm;
    emit pixelsPerMeterChanged();
    updateHorizon();
    update();
}

void VehicleSceneItem::setEgoAnchorY(double y) {
    y = std::clamp(y, 0.0, 1.0);
    if (qFuzzyCompare(y, egoAnchorY_)) {
        return;
    }
    egoAnchorY_ = y;
    emit egoAnchorYChanged();
    updateHorizon();
    update();
}

void VehicleSceneItem::setShowTrail(bool show) {
    if (show == showTrail_) {
        return;
    }
    showTrail_ = show;
    emit showTrailChanged();
    update();
}

void VehicleSceneItem::setTilt(double tilt) {
    tilt = std::clamp(tilt, 0.0, 1.0);
    if (qFuzzyCompare(tilt + 1.0, tilt_ + 1.0)) {
        return;
    }
    tilt_ = tilt;
    emit tiltChanged();
    updateHorizon();
    update();
}

CameraParams VehicleSceneItem::cameraParams() const {
    CameraParams p;
    p.viewportWidth = width();
    p.viewportHeight = height();
    p.tilt = tilt_;
    p.pixelsPerMeter = pixelsPerMeter_;
    p.egoAnchorY = egoAnchorY_;
    return p;
}

void VehicleSceneItem::updateHorizon() {
    // The horizon depends only on the camera rig, not on where the car is.
    const double y = Camera(Pose2{}, Vec2{}, cameraParams()).horizonY();
    if (!qFuzzyCompare(y + 1e6, horizonY_ + 1e6)) {
        horizonY_ = y;
        emit horizonYChanged();
    }
}

void VehicleSceneItem::geometryChange(const QRectF& newGeometry, const QRectF& oldGeometry) {
    QQuickItem::geometryChange(newGeometry, oldGeometry);
    updateHorizon();
}

void VehicleSceneItem::snapshot() {
    // GUI thread. Copy just what the next frame needs; the render thread never sees the model.
    const auto& latest = vehicle_->consumer().latest();
    if (!latest || !road_) {
        return;
    }
    sample_ = *latest;
    hasSample_ = true;
    trail_.clear();
    vehicle_->consumer().trail().copyTo(std::back_inserter(trail_));
    // Extending the road allocates, so it happens here rather than on the render thread.
    road_->ensureLength(static_cast<double>(sample_.roadS) + kRoadAheadM + 50.0);
    road_->trimBefore(static_cast<double>(sample_.roadS) - kRoadBehindM - 200.0);
    update();
}

QSGNode* VehicleSceneItem::updatePaintNode(QSGNode* oldNode, UpdatePaintNodeData* /*data*/) {
    auto* root = static_cast<SceneRoot*>(oldNode);
    if (root == nullptr) {
        root = new SceneRoot;
        roadDirty_ = true;
    }
    if (!hasSample_ || !road_) {
        return root;
    }

    const Vec2 ego{sample_.x, sample_.y};
    const double egoS = static_cast<double>(sample_.roadS);

    // 1. Road: rebuild rarely, and re-base the floating origin when we do.
    if (roadDirty_ || std::abs(egoS - roadBuiltAtS_) > kRebuildDistanceM) {
        origin_ = ego;
        scratch_.clear();
        buildRoadMesh(*road_, egoS - kRoadBehindM, egoS + kRoadAheadM, origin_, scratch_);
        upload(root->road, scratch_);
        roadBuiltAtS_ = egoS;
        roadDirty_ = false;
        ++roadRebuilds_;
        QMetaObject::invokeMethod(this, &VehicleSceneItem::roadRebuildsChanged, Qt::QueuedConnection);
    }

    // 2. Planned path, only while the driver-assist stack is steering.
    scratch_.clear();
    if (sample_.autopilot == AutopilotState::Active) {
        const double lateral = road_->laneCenterOffset(sample_.lane) + static_cast<double>(sample_.laneOffsetM);
        const int target = plannedLane(sample_.lane, static_cast<double>(sample_.laneOffsetM), sample_.turnSignal,
                                       road_->params().laneCount);
        buildPlannedPathMesh(*road_, egoS + 2.0, 70.0, lateral, road_->laneCenterOffset(target), 32.0, origin_,
                             Rgba{61, 123, 255, 150}, scratch_);
    }
    upload(root->plannedPath, scratch_);

    // 3. Trail.
    scratch_.clear();
    if (showTrail_) {
        buildTrailMesh(trail_, 0.5, origin_, scratch_);
    }
    upload(root->trail, scratch_);

    // 4. Camera. One matrix maps floating-origin metres straight to pixels; see Camera.
    const Pose2 egoPose{ego, static_cast<double>(sample_.heading)};
    const Camera camera(egoPose, origin_, cameraParams());
    QMatrix4x4 m;
    std::memcpy(m.data(), camera.matrix().data(), sizeof(float) * 16); // both column-major
    root->setMatrix(m);

    // 5. Cars: traffic plus the ego car. Turn signals blink at 1.4 Hz on simulation time, so a
    //    paused sim stops blinking.
    cars_.clear();
    for (std::size_t i = 0; i < sample_.objectCount; ++i) {
        cars_.push_back(solidCarFor(sample_.objects[i]));
    }
    {
        SolidCar me;
        me.pose = egoPose;
        VehicleAppearance& look = me.look;
        look.body = Rgba{236, 239, 243, 255};
        look.glass = Rgba{30, 36, 46, 255};
        look.roadWheelAngle = static_cast<double>(sample_.steeringWheelDeg) / 15.0 * std::numbers::pi / 180.0;
        const bool blinkOn = std::fmod(sample_.simTimeS, 0.7) < 0.35;
        look.lights.braking = sample_.brake > 0.05F || (sample_.speedMps < 0.1F && sample_.gear == Gear::Drive);
        look.lights.leftSignalOn = blinkOn && sample_.turnSignal == TurnSignal::Left;
        look.lights.rightSignalOn = blinkOn && sample_.turnSignal == TurnSignal::Right;
        look.lights.reversing = sample_.gear == Gear::Reverse;
        cars_.push_back(me);
    }
    scratch_.clear();
    buildVehicleShadows(cars_, origin_, scratch_);
    upload(root->shadows, scratch_);

    SolidShading shading;
    shading.eye = camera.eye();
    posts_.clear();
    if (tilt_ > 0.0) {
        roadsidePosts(*road_, egoS - 30.0, egoS + 260.0, 25.0, posts_);
    }
    solids_.clear();
    buildSceneSolids(cars_, posts_, origin_, shading, solids_);
    upload(root->cars, solids_);
    return root;
}

} // namespace rvn
