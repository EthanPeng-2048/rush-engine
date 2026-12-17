module;
#include <algorithm>
#include <chrono>
#include <map>
#include <vector>
#include <cstdint>
#include <functional>
#include <memory>
#include "q3.h"
#include "dynamics/q3Contact.h"
#include "raycast_probe.h"

module rush.engine.physics;
import rush.engine.core;

namespace apex {

namespace {

q3Vec3 ToQ3(const Vec3& v) { return {v.x, v.y, v.z}; }
Vec3 FromQ3(const q3Vec3& v) { return {v.x, v.y, v.z}; }

q3Transform ToQ3Transform(const Transform& t) {
    q3Transform out;
    out.position = ToQ3(t.position);
    // q3Mat3 columns ex/ey/ez from quaternion.
    const float x = t.rotation.x, y = t.rotation.y, z = t.rotation.z, w = t.rotation.w;
    out.rotation.ex = {1.f - 2.f * (y * y + z * z), 2.f * (x * y + z * w), 2.f * (x * z - y * w)};
    out.rotation.ey = {2.f * (x * y - z * w), 1.f - 2.f * (x * x + z * z), 2.f * (y * z + x * w)};
    out.rotation.ez = {2.f * (x * z + y * w), 2.f * (y * z - x * w), 1.f - 2.f * (x * x + y * y)};
    return out;
}

Transform FromQ3Transform(const q3Transform& t, const q3Quaternion& q) {
    Transform out;
    out.position = FromQ3(t.position);
    out.rotation = {q.x, q.y, q.z, q.w};
    return out;
}

}  // namespace

// Captures contacts produced during the most recent scene step.
struct Qu3eWorld::Impl final : public q3ContactListener {
public:
    struct PendingForce {
        BodyHandle body = kInvalidBody;
        Vec3 force;
        Vec3 point;
    };

    explicit Impl(float stepDt)
        // q3Scene advances by the fixed dt given here on every Step(). The
        // game calls Step() once per physics substep, so use the same rate.
        : scene(stepDt, q3Vec3{0.f, -9.81f, 0.f}, 12) {}

    q3Scene scene;
    std::map<BodyHandle, q3Body*> bodies;
    // One box per body today (CreateBody); kept for friction get/set without
    // walking private q3Body::m_boxes.
    std::map<BodyHandle, q3Box*> bodyBoxes;
    BodyHandle nextHandle = 1;
    std::vector<ContactEvent> contacts;
    std::map<const q3Box*, BodyHandle> boxToBody;
    std::vector<PendingForce> pendingForces;

    void BeginContact(const q3ContactConstraint* contact) override {
        if (!contact || contact->manifold.contactCount <= 0) return;
        const q3Body* a = contact->bodyA;
        const q3Body* b = contact->bodyB;
        if (!a || !b) return;

        ContactEvent event;
        event.bodyA = handleOf(a);
        event.bodyB = handleOf(b);
        if (event.bodyA == 0 || event.bodyB == 0) return;

        // q3Contact::position is already a world-space contact point.
        event.worldPoint = FromQ3(contact->manifold.contacts[0].position);
        event.worldNormal = FromQ3(contact->manifold.normal);
        // Closing speed along the normal only. Full relative velocity counts
        // the driving speed as "impact" — a floor scrape at 250 km/h used to
        // report 70 m/s and blow half the car's health off in a corner.
        const Vec3 point = event.worldPoint;
        const Vec3 rel = FromQ3(a->GetVelocityAtWorldPoint(ToQ3(point)) -
                                b->GetVelocityAtWorldPoint(ToQ3(point)));
        // normal runs A -> B, so Dot(rel, n) > 0 means A closes on B.
        event.impactSpeed = std::max(0.f, Dot(rel, event.worldNormal));
        event.userDataA = const_cast<void*>(a->GetUserData());
        event.userDataB = const_cast<void*>(b->GetUserData());
        // Shape tags: contact->A/B are the actual boxes (q3ContactConstraint
        // exposes them). The tag rides on the box userdata as value + 1 so
        // CarPart 0 (FrontWing) stays distinct from "no tag" (nullptr).
        const auto tagOf = [](const q3Box* box) {
            return box && box->GetUserdata()
                       ? static_cast<int>(reinterpret_cast<uintptr_t>(box->GetUserdata())) - 1
                       : -1;
        };
        event.partA = tagOf(contact->A);
        event.partB = tagOf(contact->B);
        contacts.push_back(event);
    }

    void EndContact(const q3ContactConstraint*) override {}

    BodyHandle handleOf(const q3Body* body) const {
        for (const auto& [handle, ptr] : bodies) {
            if (ptr == body) return handle;
        }
        return 0;
    }
};

namespace {

// q3Scene::RayCast performs the box intersection test before invoking
// ReportShape and writes the hit into the shared q3RaycastData, so the
// callback can read the hit directly and only has to pick the closest one.
class ClosestHitCallback final : public q3QueryCallback {
public:
    const q3Scene* scene = nullptr;
    q3RaycastData* ray = nullptr;
    float maxDistance = 0.f;
    BodyHandle ignore = kInvalidBody;
    const std::map<const q3Box*, BodyHandle>* boxToBody = nullptr;
    RayHit result;
    // Candidate "the origin started inside this collider" report. It is only
    // a candidate: a real hit further along the ray wins, because a hardpoint
    // buried in a barrier still has the road underneath it.
    RayHit insideCandidate;
    bool sawInside = false;
    uint64_t leafTests = 0;  // TEMP probe

    // Final answer: the closest real hit, else the buried report, else a miss.
    RayHit Finish() const {
        if (result.hit) return result;
        if (!sawInside) return result;
        RayHit out = insideCandidate;
        out.hit = false;
        out.inside = true;
        return out;
    }

    bool ReportShape(q3Box* box) override {
        ++leafTests;  // TEMP probe
        const auto it = boxToBody->find(box);
        if (it != boxToBody->end() && it->second == ignore) return true;

        // `ray->toi` / `ray->normal` were just written by the scene's test.
        const float t = ray->toi;
        // A ray that starts inside a box reports toi=0 with an uninitialized
        // normal (q3Box::Raycast never writes n0 when all entry t0 < 0), so
        // those hits are untrustworthy. They are not a miss either: remember
        // them as `inside` (see RayHit::inside) so the caller can tell a
        // buried suspension hardpoint from an airborne one — but do not
        // overwrite a real hit with it (box order is not deterministic, and a
        // hardpoint inside a barrier box still sees the road below).
        if (t <= 0.f) {
            if (!sawInside && box->TestPoint(box->body->GetTransform(), ray->start)) {
                sawInside = true;
                insideCandidate.body = it != boxToBody->end() ? it->second : kInvalidBody;
                insideCandidate.point = FromQ3(ray->start);
                insideCandidate.userData = box->GetUserdata();
                insideCandidate.friction = box->friction;
            }
            return true;
        }
        if (!result.hit || t < ray->t) {
            ray->t = t;  // prune anything farther than the best hit so far
            result.hit = true;
            result.point = FromQ3(ray->GetImpactPoint());
            result.normal = FromQ3(ray->normal);
            result.fraction = maxDistance > 1e-6f ? t / maxDistance : 0.f;
            result.body = it != boxToBody->end() ? it->second : kInvalidBody;
            result.userData = box->GetUserdata();
            result.friction = box->friction;
        }
        return true;
    }
};

}  // namespace

Qu3eWorld::Qu3eWorld(float stepDt) : impl_(new Impl(stepDt)) {
    impl_->scene.SetContactListener(impl_.get());
    impl_->scene.SetAllowSleep(false);
    impl_->scene.SetIterations(16);
}

Qu3eWorld::~Qu3eWorld() = default;

void Qu3eWorld::SetGravity(const Vec3& gravity) { impl_->scene.SetGravity(ToQ3(gravity)); }

void Qu3eWorld::Step(float dt) {
    for (const Impl::PendingForce& pf : impl_->pendingForces) {
        const auto it = impl_->bodies.find(pf.body);
        if (it == impl_->bodies.end()) continue;
        it->second->ApplyLinearImpulseAtWorldPoint(ToQ3(pf.force * dt), ToQ3(pf.point));
    }
    impl_->pendingForces.clear();
    (void)dt;  // q3Scene advances by the dt fixed at construction (1/240).
    impl_->scene.Step();
    // Async: publish contacts to CollisionBus; consumers Drain on their stage.
    for (const ContactEvent& e : impl_->contacts) CollisionBus().Publish(e);
    impl_->contacts.clear();
}

// Compat adapter: always succeeds. Invalid handles yield default/sentinel
// values wrapped as rush::Result success — stock qu3e has no failure channel.
rush::Result<BodyHandle> Qu3eWorld::CreateBody(const BodyDesc& desc) {
    q3BodyDef def;
    def.position = ToQ3(desc.transform.position);
    // q3BodyDef takes axis+angle; convert from quaternion.
    const Quat& q = desc.transform.rotation;
    const float sinHalf = std::sqrt(std::max(0.f, 1.f - q.w * q.w));
    if (sinHalf > 1e-5f) {
        def.axis = q3Vec3{q.x / sinHalf, q.y / sinHalf, q.z / sinHalf};
        def.angle = 2.f * std::atan2(sinHalf, q.w);
    }
    def.bodyType = desc.mass > 0.f ? eDynamicBody : eStaticBody;
    def.linearDamping = desc.linearDamping;
    def.angularDamping = desc.angularDamping;
    def.allowSleep = desc.allowSleep;
    def.userData = desc.userData;

    q3Body* body = impl_->scene.CreateBody(def);
    q3Box* firstBox = nullptr;

    // Multi-shape composite: place every shape on the body and derive the
    // density from mass / sum(volumes) so the total mass is exact. Legacy
    // single-box path (empty shapes) keeps the old density formula.
    if (!desc.shapes.empty()) {
        float volume = 0.f;
        for (const ShapeDesc& s : desc.shapes) {
            volume += 8.f * s.halfExtents.x * s.halfExtents.y * s.halfExtents.z;
        }
        const float density =
            desc.mass > 0.f ? desc.mass / std::max(0.001f, volume) : 0.f;
        for (const ShapeDesc& s : desc.shapes) {
            q3BoxDef boxDef;
            boxDef.Set(ToQ3Transform(s.localTransform), ToQ3(s.halfExtents * 2.f));
            boxDef.SetFriction(s.friction > 0.f ? s.friction : desc.friction);
            boxDef.SetRestitution(desc.restitution);
            if (desc.mass > 0.f) boxDef.SetDensity(density);
            const q3Box* box = body->AddBox(boxDef);
            // partTag + 1: CarPart 0 would otherwise be a nullptr tag.
            box->SetUserdata(s.partTag >= 0
                                 ? reinterpret_cast<void*>(static_cast<uintptr_t>(s.partTag) + 1u)
                                 : nullptr);
            impl_->boxToBody[box] = impl_->nextHandle;
            if (!firstBox) firstBox = const_cast<q3Box*>(box);
        }
    } else {
        q3BoxDef boxDef;
        q3Transform local;
        q3Identity(local);
        // q3BoxDef::Set takes FULL extents and halves them internally (q3Box.inl:
        // m_e = extents * 0.5). Passing half-extents would shrink every collider
        // by 2x (and mass by 8x).
        boxDef.Set(local, ToQ3(desc.halfExtents * 2.f));
        boxDef.SetFriction(desc.friction);
        boxDef.SetRestitution(desc.restitution);
        if (desc.mass > 0.f) {
            boxDef.SetDensity(desc.mass / std::max(0.001f, 8.f * desc.halfExtents.x * desc.halfExtents.y *
                                                                desc.halfExtents.z));
        }
        const q3Box* box = body->AddBox(boxDef);
        // Ray hits report the BOX payload, contacts report the body one. The
        // legacy single-box path used to leave the box payload null, so every
        // surface tag (road/grass/gravel/wall) vanished for qu3e ray hits and
        // the vehicle lost its grip model on that backend.
        box->SetUserdata(desc.userData);
        impl_->boxToBody[box] = impl_->nextHandle;
        firstBox = const_cast<q3Box*>(box);
    }
    impl_->bodies[impl_->nextHandle] = body;
    impl_->bodyBoxes[impl_->nextHandle] = firstBox;
    return impl_->nextHandle++;
}

rush::Result<void> Qu3eWorld::DestroyBody(BodyHandle handle) {
    const auto it = impl_->bodies.find(handle);
    if (it == impl_->bodies.end()) return {};
    impl_->scene.RemoveBody(it->second);
    impl_->bodies.erase(it);
    impl_->bodyBoxes.erase(handle);
    return {};
}

rush::Result<Transform> Qu3eWorld::GetTransform(BodyHandle handle) const {
    const auto it = impl_->bodies.find(handle);
    if (it == impl_->bodies.end()) return Transform{};
    return FromQ3Transform(it->second->GetTransform(), it->second->GetQuaternion());
}

rush::Result<void> Qu3eWorld::SetTransform(BodyHandle handle, const Transform& transform) {
    const auto it = impl_->bodies.find(handle);
    if (it == impl_->bodies.end()) return {};
    q3Body* body = it->second;
    // GetTransform() hands back the body ORIGIN, SetTransform() wants the mass
    // center. Feeding one straight into the other shifted every dynamic body by
    // R * localCenter on each set — 16 cm on a car, re-applied on every rollback.
    const Vec3 center =
        transform.position + Rotate(transform.rotation, FromQ3(body->GetLocalCenter()));
    const Quat& q = transform.rotation;
    const float sinHalf = std::sqrt(std::max(0.f, 1.f - q.w * q.w));
    if (sinHalf > 1e-5f) {
        body->SetTransform(ToQ3(center), q3Vec3{q.x / sinHalf, q.y / sinHalf, q.z / sinHalf},
                           2.f * std::atan2(sinHalf, q.w));
    } else {
        body->SetTransform(ToQ3(center));
    }
    return {};
}

rush::Result<Vec3> Qu3eWorld::GetLinearVelocity(BodyHandle handle) const {
    const auto it = impl_->bodies.find(handle);
    return it == impl_->bodies.end() ? Vec3{} : FromQ3(it->second->GetLinearVelocity());
}

rush::Result<Vec3> Qu3eWorld::GetAngularVelocity(BodyHandle handle) const {
    const auto it = impl_->bodies.find(handle);
    return it == impl_->bodies.end() ? Vec3{} : FromQ3(it->second->GetAngularVelocity());
}

rush::Result<void> Qu3eWorld::SetLinearVelocity(BodyHandle handle, const Vec3& velocity) {
    const auto it = impl_->bodies.find(handle);
    if (it != impl_->bodies.end()) it->second->SetLinearVelocity(ToQ3(velocity));
    return {};
}

rush::Result<void> Qu3eWorld::SetAngularVelocity(BodyHandle handle, const Vec3& velocity) {
    const auto it = impl_->bodies.find(handle);
    if (it != impl_->bodies.end()) it->second->SetAngularVelocity(ToQ3(velocity));
    return {};
}

rush::Result<Vec3> Qu3eWorld::GetVelocityAtPoint(BodyHandle handle, const Vec3& worldPoint) const {
    const auto it = impl_->bodies.find(handle);
    return it == impl_->bodies.end() ? Vec3{} : FromQ3(it->second->GetVelocityAtWorldPoint(ToQ3(worldPoint)));
}

rush::Result<ChassisSnapshot> Qu3eWorld::FetchChassis(BodyHandle handle) const {
    ChassisSnapshot out;
    const auto it = impl_->bodies.find(handle);
    if (it != impl_->bodies.end()) {
        out.transform = FromQ3Transform(it->second->GetTransform(), it->second->GetQuaternion());
        out.linearVelocity = FromQ3(it->second->GetLinearVelocity());
        out.angularVelocity = FromQ3(it->second->GetAngularVelocity());
    }
    return out;
}

rush::Result<void> Qu3eWorld::ApplyForce(BodyHandle handle, const Vec3& force, const Vec3& worldPoint) {
    // Buffer and convert to an impulse in Step(): qu3e's ApplyForceAtWorldPoint
    // treats its argument as a mass-scaled acceleration (m_force += force *
    // mass) while leaving the torque term unscaled, so passing Newtons makes
    // linear response mass-independent and explodes. Impulses have clean
    // semantics on both axes.
    impl_->pendingForces.push_back({handle, force, worldPoint});
    return {};
}

rush::Result<void> Qu3eWorld::ApplyImpulse(BodyHandle handle, const Vec3& impulse, const Vec3& worldPoint) {
    const auto it = impl_->bodies.find(handle);
    if (it == impl_->bodies.end()) return {};
    it->second->ApplyLinearImpulseAtWorldPoint(ToQ3(impulse), ToQ3(worldPoint));
    return {};
}

rush::Result<void> Qu3eWorld::ApplyTorque(BodyHandle handle, const Vec3& torque) {
    const auto it = impl_->bodies.find(handle);
    if (it == impl_->bodies.end()) return {};
    it->second->ApplyTorque(ToQ3(torque));
    return {};
}

RayHit Qu3eWorld::Raycast(const Vec3& origin, const Vec3& direction, float maxDistance,
                          BodyHandle ignore) const {
    q3RaycastData ray;
    // dir is normalized, so t is the arc length to the endpoint.
    ray.Set(ToQ3(origin), ToQ3(Normalize(direction)), maxDistance);

    ClosestHitCallback callback;
    callback.scene = &impl_->scene;
    callback.ray = &ray;
    callback.maxDistance = maxDistance;
    callback.ignore = ignore;
    callback.boxToBody = &impl_->boxToBody;
    const auto t0 = std::chrono::steady_clock::now();  // TEMP probe
    impl_->scene.RayCast(&callback, ray);
    Qu3eRaycastProbeAdd(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count(),
                        callback.leafTests);
    return callback.Finish();
}

void Qu3eWorld::RaycastBatch(const Vec3* origins, const Vec3& direction, float maxDistance,
                             int count, BodyHandle ignore, RayHit* out) const {
    // Interface obligation: stock qu3e has no batched traversal, so the
    // batch is `count` single-ray queries with identical semantics.
    for (int j = 0; j < count; ++j) out[j] = Raycast(origins[j], direction, maxDistance, ignore);
}

std::vector<ContactEvent> Qu3eWorld::DrainContacts() {
    std::vector<ContactEvent> out;
    CollisionBus().Drain(out);
    return out;
}

PhysicsCapability Qu3eWorld::Capabilities() const {
    // Stock qu3e exposes box.friction and q3MixFriction — full native path.
    return PhysicsCapability::NativeSetFriction | PhysicsCapability::NativeRaycastFriction |
           PhysicsCapability::NativeContactFriction;
}

rush::Result<float> Qu3eWorld::GetFriction(BodyHandle handle) const {
    const auto it = impl_->bodyBoxes.find(handle);
    return it != impl_->bodyBoxes.end() && it->second ? it->second->friction : 0.f;
}

rush::Result<void> Qu3eWorld::SetFriction(BodyHandle handle, float friction) {
    const auto it = impl_->bodyBoxes.find(handle);
    if (it != impl_->bodyBoxes.end() && it->second) it->second->friction = friction;
    return {};
}

rush::Result<float> Qu3eWorld::GetContactFriction(BodyHandle a, BodyHandle b) const {
    const auto itA = impl_->bodyBoxes.find(a);
    const auto itB = impl_->bodyBoxes.find(b);
    if (itA == impl_->bodyBoxes.end() || itB == impl_->bodyBoxes.end() || !itA->second ||
        !itB->second) {
        return 0.f;
    }
    return q3MixFriction(itA->second, itB->second);
}

}  // namespace apex