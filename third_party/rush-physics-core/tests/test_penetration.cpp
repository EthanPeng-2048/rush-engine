// Penetration-resolution regression: overlapping bodies must push themselves
// apart and hold a resting contact under gravity — with NO velocity clips
// (run the binary with RPC_NO_VELOCITY_CLIP=1; the engine honours it).
//
// The bug this guards: the TGS contact re-projection in rpcIsland dropped the
// two center-of-mass terms (and inverted the drop test), so the solver saw a
// fake body-size-sized "separation" for every resting contact, position
// correction was dead, and piles never healed — the root of the "cars fly up
// and spin" pile-up symptom.
//
// Expected (240 Hz, 2 s, 1 m boxes, ground top at y = 0):
//   A) box sunk to center y = 0.30 (0.20 m overlap) rises to the slop
//      equilibrium (~0.45) and stays there under gravity;
//   B) a 0.40 m-overlap stack un-embeds to ~1.0 m center distance.

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "rpc.h"
#include "dynamics/rpcBody.h"

namespace {

constexpr int kHz = 240;
constexpr int kSteps = 2 * kHz;

int failures = 0;

void Check(bool ok, const char* name, double got, double limit) {
    std::printf("  %s %s: got %.3f (limit %.3f)\n", ok ? "[PASS]" : "[FAIL]", name, got, limit);
    if (!ok) ++failures;
}

rpcBody* AddBox(rpcScene& scene, const rpcVec3& center, const rpcVec3& half, bool dynamic) {
    rpcBodyDef def;
    def.position = center;
    def.bodyType = dynamic ? eDynamicBody : eStaticBody;
    def.allowSleep = false;
    def.awake = true;
    rpcBody* body = scene.CreateBody(def);
    if (!body) {
        std::printf("[FATAL] CreateBody returned null\n");
        std::exit(2);
    }
    rpcBoxDef boxDef;
    rpcTransform local;
    rpcIdentity(local);
    boxDef.Set(local, rpcVec3(half.x * 2.f, half.y * 2.f, half.z * 2.f));
    boxDef.SetFriction(0.5f);
    boxDef.SetRestitution(0.0f);
    if (dynamic) boxDef.SetDensity(1000.f);
    if (!body->AddBox(boxDef)) {
        std::printf("[FATAL] AddBox returned null\n");
        std::exit(2);
    }
    return body;
}

rpcBody* AddGround(rpcScene& scene) {
    // Flat slab, top face exactly at y = 0.
    return AddBox(scene, rpcVec3(0.f, -0.5f, 0.f), rpcVec3(10.f, 0.5f, 10.f), false);
}

void RunSteps(rpcScene& scene) {
    for (int i = 0; i < kSteps; ++i) scene.Step();
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::printf("penetration test: %d Hz, %d steps, velocity clips %s\n", kHz, kSteps,
                std::getenv("RPC_NO_VELOCITY_CLIP") ? "OFF (RPC_NO_VELOCITY_CLIP=1)" : "ON");

    // A) A 1 m box sunk 0.20 m into the ground must rise to the slop
    //    equilibrium (~0.45) and stay — not stay sunk (dead correction) and
    //    not launch (energy-injecting correction).
    {
        rpcSceneConfig config(static_cast<r32>(1.0) / kHz);
        config.iterations = 16;
        rpcScene scene(config);
        scene.SetAllowSleep(false);
        AddGround(scene);
        rpcBody* box = AddBox(scene, rpcVec3(0.f, 0.30f, 0.f), rpcVec3(0.5f, 0.5f, 0.5f), true);
        RunSteps(scene);
        const double y = box->GetTransform().position.y;
        const double vy = box->GetLinearVelocity().y;
        Check(y >= 0.40, "sunk box rises", y, 0.40);
        Check(y <= 0.70, "sunk box does not launch", y, 0.70);
        Check(std::fabs(vy) < 0.5, "sunk box settles", vy, 0.5);
    }

    // B) Two overlapping boxes (0.40 m) must separate to ~1.0 m centers.
    {
        rpcSceneConfig config(static_cast<r32>(1.0) / kHz);
        config.iterations = 16;
        rpcScene scene(config);
        scene.SetAllowSleep(false);
        AddGround(scene);
        rpcBody* bottom =
            AddBox(scene, rpcVec3(0.f, 0.50f, 0.f), rpcVec3(0.5f, 0.5f, 0.5f), true);
        rpcBody* top =
            AddBox(scene, rpcVec3(0.f, 1.10f, 0.f), rpcVec3(0.5f, 0.5f, 0.5f), true);
        RunSteps(scene);
        const double gap =
            top->GetTransform().position.y - bottom->GetTransform().position.y;
        Check(gap >= 0.90, "overlap stack separates", gap, 0.90);
        Check(gap <= 1.30, "overlap stack does not explode", gap, 1.30);
    }

    std::printf("penetration test: %d FAILURE(S)\n", failures);
    return failures == 0 ? 0 : 1;
}
