module;
#include <algorithm>
#include <atomic>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "CarModelData.h"
#include <rush/core/WheelAxes.h>

module rush.engine.physics;
import rush.engine.core;
import rush.engine.render;

namespace apex {

namespace {

using namespace wheel;

float BodySlipBeta(const CarFrame& f) {
    return std::atan2(Dot(f.velocity, f.left), std::max(std::fabs(f.forwardSpeed), 3.f));
}
float Correction(float beta, float excess, float betaGain, float yawGain) {
    return beta * betaGain - excess * yawGain;
}


bool IsFront(int wheel) { return wheel < 2; }

// FNV-1a over one value's representation. Applied to scalars and to the
// parameter sub-structs, which hold nothing but 4-byte members — the layout
// asserts below keep that true, so no uninitialised padding can reach the
// digest.
template <typename T>
std::uint32_t HashValue(std::uint32_t h, const T& value) {
    const auto* bytes = reinterpret_cast<const std::uint8_t*>(&value);
    for (std::size_t i = 0; i < sizeof(T); ++i) {
        h ^= bytes[i];
        h *= 16777619u;
    }
    return h;
}

}  // namespace

// ParamsDigest hashes whole sub-structs as byte spans, which is exact only
// while each one holds nothing but 4-byte members and its last member ends
// exactly on sizeof: every byte of the span then belongs to a member. These
// fire when a member is added, removed or reordered — extend the digest list
// below to match.
static_assert(offsetof(TireModel::Params, minGrip) + sizeof(float) == sizeof(TireModel::Params),
              "TireModel::Params layout moved: review ParamsDigest");
static_assert(offsetof(EngineParams, idleHoldTorque) + sizeof(float) == sizeof(EngineParams),
              "EngineParams layout moved: review ParamsDigest");
static_assert(offsetof(ErsParams, overtakeMultiplier) + sizeof(float) == sizeof(ErsParams),
              "ErsParams layout moved: review ParamsDigest");
static_assert(offsetof(TransmissionParams, brakeForceMax) + sizeof(float) == sizeof(TransmissionParams),
              "TransmissionParams layout moved: review ParamsDigest");
static_assert(offsetof(DifferentialParams, deltaMax) + sizeof(float) == sizeof(DifferentialParams),
              "DifferentialParams layout moved: review ParamsDigest");
static_assert(offsetof(SuspensionParams, wheelProbeHalfWidth) + sizeof(float) ==
                  sizeof(SuspensionParams),
              "SuspensionParams layout moved: review ParamsDigest");
static_assert(offsetof(AeroKitParams, copHeight) + sizeof(float) == sizeof(AeroKitParams),
              "AeroKitParams layout moved: review ParamsDigest");
static_assert(offsetof(DriverAssistanceParams, escBetaDeepSport) + sizeof(float) ==
                  sizeof(DriverAssistanceParams),
              "DriverAssistanceParams layout moved: review ParamsDigest");
static_assert(offsetof(DriverControlsParams, steerLevel) + sizeof(AssistLevel) ==
                  sizeof(DriverControlsParams),
              "DriverControlsParams layout moved: review ParamsDigest");
static_assert(offsetof(PartBoxDesc, halfExtents) + sizeof(Vec3) == sizeof(PartBoxDesc),
              "PartBoxDesc layout moved: review ParamsDigest");
// Top level: one assert per joint, so a new member anywhere trips one of them.
static_assert(offsetof(VehicleParams, chassisHalfX) ==
                  offsetof(VehicleParams, rollingResistance) + sizeof(float),
              "VehicleParams layout moved: review ParamsDigest");
static_assert(alignof(VehicleParams) == 4, "ParamsDigest spans assume 4-byte members");
static_assert(offsetof(VehicleParams, damageEnabled) ==
                  offsetof(VehicleParams, controls) + sizeof(DriverControlsParams),
              "VehicleParams layout moved: review ParamsDigest");
static_assert(offsetof(VehicleParams, capabilities) ==
                  offsetof(VehicleParams, damageEnabled) + sizeof(bool),
              "VehicleParams layout moved: review ParamsDigest");
// The last two bytes of the struct are alignment padding, not a member: they
// hold whatever the stack left there. Hashing the object as a whole (what this
// digest deliberately does not do) made two machines on the same exe disagree.
static_assert(sizeof(VehicleParams) == offsetof(VehicleParams, capabilities) + 1 + 2,
              "VehicleParams tail padding changed: review ParamsDigest");

std::uint32_t ParamsDigest(const VehicleParams& p, std::uint32_t seed) {
    std::uint32_t h = seed;
    // Chassis
    h = HashValue(h, p.mass);
    h = HashValue(h, p.wheelbase);
    h = HashValue(h, p.trackWidth);
    h = HashValue(h, p.wheelRadius);
    h = HashValue(h, p.comTargetZ);
    h = HashValue(h, p.rollingResistance);
    h = HashValue(h, p.chassisHalfX);
    h = HashValue(h, p.chassisHalfY);
    h = HashValue(h, p.chassisHalfZ);
    h = HashValue(h, p.partBoxes);
    h = HashValue(h, p.chassisBox);
    // Tires
    h = HashValue(h, p.frontTire);
    h = HashValue(h, p.rearTire);
    // Components
    h = HashValue(h, p.engine);
    h = HashValue(h, p.ers);
    h = HashValue(h, p.gearbox);
    h = HashValue(h, p.differential);
    h = HashValue(h, p.suspension);
    h = HashValue(h, p.aero);
    h = HashValue(h, p.assists);
    h = HashValue(h, p.controls);
    // Fitted features
    h = HashValue(h, p.damageEnabled);
    h = HashValue(h, p.capabilities);
    return h;
}

TireModel::TireModel(const Params& params)
    : params_(params), law_(TireLaw::FromLoadExp(params.D0, params.Fz0, params.loadExp)) {}

float TireModel::GripMultiplier() const {
    return std::max(params_.minGrip, 1.f - params_.wearGripLoss * wear_);
}

void TireModel::Reset() {
    wear_ = 0.f;
    kappaRelax_ = 0.f;
    omega_ = 0.f;
    alpha_ = 0.f;
}

TireModel::Output TireModel::Compute(float verticalLoad, const Vec3& contactVelocity,
                                     const Vec3& forward, const Vec3& right, float driveForce,
                                     float brakeForce, float dt, float camberLean, bool slaved,
                                     float omegaCommanded, float casterTrail,
                                     float rollResistForce) {
    Output out;
    const float r = params_.wheelRadius;
    const float Iw = params_.wheelInertia;

    // Wheel-frame velocity at the contact patch.
    const float vLong = Dot(contactVelocity, forward);
    const float vLat = Dot(contactVelocity, right);

    // Spin at substep entry, i.e. the state the implicit solve starts from. It is
    // NOT what this substep ends up running at — see `omegaReport` below.
    const float omegaEntry = slaved ? omegaCommanded : omega_;

    // Airborne: spin the wheel from drive/brake torque alone (no ground force).
    // Slaved wheels keep the commanded crank speed (rigid driveline).
    if (verticalLoad <= 1.f) {
        if (!slaved) {
            const float spinSign =
                std::fabs(omega_) > 0.5f ? Signf(omega_) : Signf(vLong + 1e-3f);
            omega_ += dt * (driveForce * r - brakeForce * r * spinSign) / Iw;

        }
        return out;
    }

    const float vRef = std::max(std::fabs(vLong), params_.slipDenomFloor);

    // --- Lateral: transient slip angle (relaxation length) ---------------
    const float alphaTarget = std::atan2(vLat, std::max(std::fabs(vLong), params_.slipDenomFloor));
    const float relaxRate = std::min(1.f, dt * std::max(std::fabs(vLong), 10.f) / params_.relaxLength);
    alpha_ += (alphaTarget - alpha_) * relaxRate;
    const float tanA = std::tan(alpha_);

    // --- Peak force with load sensitivity ---------------------------------
    // 峰值律来自 TireLaw（physics.cppm）——圈速标尺用的是同一支律，不另写一份。
    const float peak = law_.PeakForce(verticalLoad) * GripMultiplier();

    // 归一化曲线（σ 或 κ 或 tanα 通用）：返回 [-1,1] 的力占比。奇函数。
    const float By = params_.By;
    const float C = params_.C;
    const float E = params_.E;
    auto curve = [By, C, E](float s) { return TireShape(By, C, E, s); };
    // 曲线在 s=0 处的斜率 = B·C（sin(C·atan(Bs)) 对 s 求导在 0 处）。
    const float curveSlope0 = By * C;

    // --- Combined slip: 合成滑移 σ 上的一条曲线（相似法）--------------------
    // 力的方向沿**滑移方向**、模长由**同一条**曲线给出。纯侧滑（κ=0）时
    // σ=|tanα| 且曲线是奇函数，于是 Fy 与旧实现逐位同值 —— 侧向的标定不动，
    // 差异只出现在纵向与组合滑移（docs/tyre-model-v2.md §3.1/§4）。
    //
    // Backward Euler: k = kFree - cImp * Fx(k). Iterate a positive
    // secant stiffness so the contact torque cannot reverse free slip.
    const float spinSign = std::fabs(omegaEntry) > 0.5f ? Signf(omegaEntry) : Signf(vLong + 1e-3f);
    // 滚阻与刹车都抵抗转动，力矩项同号；但**只有刹车**能触发下面的握住分支。
    const float omegaFree =
        slaved ? omegaEntry
               : omega_ + dt * (driveForce * r - (brakeForce + rollResistForce) * r * spinSign) / Iw;
    const float kappaFree = (omegaFree * r - vLong) / vRef;

    const float cImp = dt * r * r / (Iw * vRef);
    float kappaStar = kappaFree;
    for (int it = 0; it < (slaved ? 1 : 4); ++it) {
        const float sigma = std::hypot(kappaStar, tanA);
        const float stiffness = peak * (sigma > 1e-6f ? curve(sigma) / sigma : curveSlope0);
        kappaStar = kappaFree / (1.f + cImp * stiffness);
    }

    // 合成滑移与力：模长走同一条曲线，方向沿滑移方向（摩擦圆）。
    //
    struct Contact {
        float fx = 0.f;
        float fy = 0.f;
        float sigma = 0.f;
        float fMag = 0.f;
    };
    const auto solveContact = [&](float kappaLong) {
        Contact c;
        c.sigma = std::sqrt(kappaLong * kappaLong + tanA * tanA);
        c.fMag = peak * curve(c.sigma);
        c.fx = c.sigma > 1e-6f ? c.fMag * (kappaLong / c.sigma) : 0.f;
        const float latDir = c.sigma > 1e-6f ? tanA / c.sigma : 0.f;
        c.fy = Clampf(-c.fMag * latDir - params_.camberCoef * verticalLoad * camberLean,
                      -1.15f * peak, 1.15f * peak);
        return c;
    };


    // 纵向松弛（与侧向 `alpha_` 对称，T-16）：力不在一个子步里跳到滑移的瞬时值，
    // 而是在 `relaxLength` 上建立。没有它时，零速附近的纵向力是**速度的立即函数**
    // —— 低速刚度 Σ2·peak·By·C/vRef ≈ 627 kN/(m/s)，是 240 Hz 显式积分稳定上限
    // 2m/dt = 384 kN/(m/s) 的 1.63 倍，力因此退化成继电器：踩住刹车在 7.4% 合成坡上
    // 仍以约 1 cm/s 行走、8 s 漂 0.084 m（docs/tyre-model-v2.md §6.5 ④）。
    // 速率里的 `max(|vLong|, 10)` 与侧向那条用同一个地板同一个理由：v→0 时松弛不能
    // 停摆，否则静摩擦又被冻成一个不衰减的力（那正是 §6.4 毛刷失败的原因）。
    const float kappaRate =
        std::min(1.f, dt * std::max(std::fabs(vLong), 10.f) / params_.relaxLength);

    float kappaTarget = kappaStar;   // slaved 轮没有轮速自由度，目标就是隐式解
    if (!slaved) {
        // Recover spin from the SAME implicit slip. Re-evaluating a
        // nonlinear force here as an explicit impulse can overshoot zero.
        const float omegaTire = (vLong + kappaStar * vRef) / r;
        // 刹车是单向的：能把轮子刹停，永远不能把它拖着倒转 —— 而且这条在**任何
        // 速度**都成立。旧写法把它门在 |vLong| > 0.5 m/s 上，于是步行速度以下
        // 刹车把轮子倒拖、轮胎反力再把刚停住的车推开，踩着刹车根本停不下来。
        // spinSign 是刹车抵抗的方向，结果越过零就是倒转。
        //
        // 谓词只看**服务刹车** brakeForce：滚阻走 rollResistForce 这个独立实参
        // （见 physics.cppm 的签名注释），否则纯滑行时 20 N 的滚阻会让"踩了刹车"
        // 恒成立，握住分支把 20 N 换成全锁死力并自锁。
        if (brakeForce > 1.f && omegaTire * spinSign < 0.f) {
            omega_ = 0.f;
            kappaTarget = (0.f - vLong) / vRef;
        } else {
            omega_ = omegaTire;
        }
    }
    // 松弛状态**所有轮**都要推进（包括 slaved 的驱动后轴）：早期版本只在
    // `!slaved` 分支里写它，于是后轴的 kappaRelax_ 永远是 0、接触力被算成 0 ——
    // 车只剩前轴，连加速都做不到（drive-test 的 ers 两条当场红）。
    kappaRelax_ += (kappaTarget - kappaRelax_) * kappaRate;
    const Contact contact = solveContact(kappaRelax_);

    // Slip from the wheel speed that actually runs **this substep**. For a free
    // wheel that is the post-branch `omega_` — the lock branch above pins it to 0
    // and re-solves the force at κ = −vLong/vRef, so the report has to follow it in
    // the same substep. For slaved wheels it is the commanded crank speed, not the
    // stale internal spin (which would read a permanent lock). TCS/ESC/ABS consume
    // this. Reporting the entry-substep spin instead left the lock one substep
    // behind the force, and ABS reads state a substep later still, so a locking
    // wheel was reported as turning for ~8.3 ms (docs/tyre-model-v2.md §6.5/§6.6).
    const float omegaReport = slaved ? omegaCommanded : omega_;
    const float kappa = (omegaReport * r - vLong) / vRef;

    // Dissipation below stays on the entry sample (`omegaEntry`) — the left
    // endpoint of this substep's sliding integral, exactly as before. The two
    // samples differ by one substep of change everywhere and only disagree outright
    // at the substep that enters the lock branch, so re-pointing wear at the
    // realized slip buys O(dt) and walks 19 baseline metrics through wear→grip
    // (measured, §6.6).
    const float kappaEntry = (omegaEntry * r - vLong) / vRef;

    out.force = forward * contact.fx + right * contact.fy;

    // Self-aligning yaw moment: lateral force times caster trail. The lateral
    // force runs along `right` (+X = geometric left), so a right-hand turn
    // (fy < 0) emits a positive (restoring) up-yaw moment — sign convention:
    // right turn is negative yaw, alignment adds positive yaw.
    out.alignMoment = -contact.fy * casterTrail;

    // Wear accrues from sliding dissipation.
    const float sliding = std::fabs(vLong * kappaEntry) + std::fabs(vLat * tanA);
    out.slipRatio = kappa;
    out.slipAngleDeg = alpha_ * kRadToDeg;
    out.slipMagnitude = std::sqrt(kappaEntry * kappaEntry + tanA * tanA);
    out.wearDelta = params_.wearRate * sliding * dt * (out.slipMagnitude > 0.35f ? 3.f : 1.f);
    wear_ = Clampf(wear_ + out.wearDelta, 0.f, 1.f);

    return out;
}

// ============================================================================
// Component implementations.

float LateralGripLimit(const VehicleParams& p, float speed) {
    const float gripRef = 0.5f * (p.frontTire.D0 + p.rearTire.D0);
    const float dfPerV2 = 0.5f * p.aero.airDensity * p.aero.downforceArea / p.mass;
    return 9.81f * gripRef * 0.92f + dfPerV2 * speed * speed;
}

float SteerEnvelopeDeg(const VehicleParams& p, float speed) {
    const float aMax = LateralGripLimit(p, speed);
    return std::min(21.f, 1.2f * p.wheelbase * aMax / (speed * speed + 1.f) * kRadToDeg);
}

// --- Engine ---------------------------------------------------------------

float Engine::TorqueFactor() const {
    const float rpm = st_.rpm;
    if (rpm > params_.peakRpm) {
        const float over = (rpm - params_.peakRpm) /
                           std::max(1.f, params_.redlineRpm - params_.peakRpm);
        return Clampf(1.f - over * 0.45f, 0.4f, 1.f);
    }
    // Flat torque plateau below peak (F1-style); the launch needs the engine
    // to out-torque the grip-reflected driveline load or it lugs at the floor.
    return 1.f;
}

float Engine::FrictionTorque(float throttleEff) const {
    const float visc = params_.frictionC0 + params_.frictionC1 * st_.omega;
    const float pump = params_.pumpingTorque * (1.f - throttleEff);
    return visc + pump;
}

Engine::StepOutput Engine::Step(const StepInput& in) {
    StepOutput out;
    const float dt = std::max(1e-5f, in.dt);

    // 1. Intake lag: throttle -> airflow (first-order fill).
    st_.intakeFill += (in.throttle - st_.intakeFill) * std::min(1.f, dt / params_.intakeLag);
    float throttleEff = st_.intakeFill;

    // 2. Rev limiter: hysteretic fuel cut.
    if (st_.fuelCut) {
        if (st_.rpm < params_.fuelCutResumeRpm) st_.fuelCut = false;
    } else if (st_.rpm >= params_.fuelCutRpm) {
        st_.fuelCut = true;
    }
    if (st_.fuelCut) throttleEff = 0.f;

    // 3. Firing phase advance (one firing per 720/cyl deg of crank rotation);
    //    roll the seeded misfire die per firing event.
    const float interval = 4.f * kPi / static_cast<float>(std::max(1, params_.cylinders));
    const float phaseNew = st_.firingPhase + st_.omega * dt / interval;
    const int fired = static_cast<int>(phaseNew) - static_cast<int>(st_.firingPhase);
    st_.firingPhase = phaseNew - std::floor(phaseNew);
    bool misfired = false;
    for (int i = 0; i < fired; ++i) {
        rng_ = rng_ * 1664525u + 1013904223u;
        if (((rng_ >> 8) & 0xFFFFu) / 65535.f < params_.misfireRate) misfired = true;
    }

    // 4. Gas torque: curve * throttle * firing ripple; a misfire kills the stroke.
    const float bump = 0.5f - 0.5f * std::cos(2.f * kPi * st_.firingPhase);
    float gas = params_.maxTorque * TorqueFactor() * throttleEff
              * (1.f + params_.torquePulse * (2.f * bump - 1.f));
    if (misfired) gas *= 0.25f;

    // 5. Idle governor: off-throttle hold at idleRpm; a soft rpm floor keeps
    //    the engine alive at standstill (auto-clutch game behaviour).
    const float friction = FrictionTorque(throttleEff);
    const float idleGap = std::max(0.f, (params_.idleRpm - st_.rpm) / std::max(1.f, params_.idleRpm));
    if (in.throttle < 0.05f && idleGap > 0.f) {
        gas = std::max(gas, friction + params_.idleHoldTorque * idleGap);
    }
    if (st_.rpm < 200.f) {
        st_.omega = 200.f * kPi / 30.f;
        st_.rpm = 200.f;
    }

    // 6. Crank integration against the driveline load; the energy store adds
    //    its deploy power as crank torque.
    const float ersCrank = in.ersPower / std::max(6.f, st_.omega);
    const float net = gas - friction - in.loadTorque + ersCrank;
    st_.omega += net / std::max(0.1f, in.inertia) * dt;
    st_.omega = std::max(0.f, st_.omega);
    st_.rpm = st_.omega * 60.f / (2.f * kPi);

    out.crankTorque = gas - friction + ersCrank;
    out.rpm = st_.rpm;
    out.firingPhase = st_.firingPhase;
    out.fuelCut = st_.fuelCut;
    out.misfire = misfired;
    return out;
}

void Engine::Rescale(float factor) {
    st_.omega *= factor;
    st_.rpm = st_.omega * 60.f / (2.f * kPi);
}

void Engine::Reset() {
    st_ = State{};
    rng_ = params_.misfireSeed;
}

// --- Transmission ----------------------------------------------------------

Transmission::Output Transmission::Compute(const CarInput& intent, float crankTorque,
                                           float rpm, float speed, float forwardSpeed,
                                           float wheelRadius, float rearBrakeScale, float dt) {
    Output out;
    const float ratio = params_.gearRatios[static_cast<size_t>(std::max(0, st_.gear - 1))];
    const float totalRatio = ratio * params_.finalDrive;

    // Shift on rpm with a short torque cut (automatic gearbox, simcade). The
    // crank speed rescale for the new ratio happens in the vehicle
    // orchestrator (rigid driveline); here we only cut the delivered torque.
    if (st_.shiftTimer > 0.f) {
        st_.shiftTimer -= dt;
    } else {
        if (rpm > params_.shiftUpRpm && st_.gear < static_cast<int>(params_.gearRatios.size())) {
            ++st_.gear;
            st_.shiftTimer = params_.shiftTime;
        } else if (rpm < params_.shiftDownRpm && st_.gear > 1) {
            --st_.gear;
            st_.shiftTimer = params_.shiftTime * 0.7f;
        }
    }

    // Reverse gear handling.
    if (intent.reverse && forwardSpeed < 0.8f) {
        st_.gear = 0;
    } else if (st_.gear == 0 && !intent.reverse) {
        st_.gear = 1;
    }

    const float ratioNow = params_.gearRatios[static_cast<size_t>(std::max(0, st_.gear - 1))];
    const float totalRatioNow = ratioNow * params_.finalDrive;

    // Drive force at the rear axle: the engine's net crank torque (already
    // throttle-inclusive, engine braking and ERS included) through the gear.
    float driveForce = 0.f;
    if (st_.shiftTimer > 0.f) {
        driveForce = 0.f;
    } else if (st_.gear == 0) {
        driveForce = -crankTorque * totalRatioNow / wheelRadius * 0.55f;
    } else {
        driveForce = crankTorque * totalRatioNow / wheelRadius;
    }

    // Engine braking is inside crankTorque (friction + pumping at the crank),
    // so no separate wheel-side engine-brake term. Service brakes:
    const float brakeForce = intent.brake * params_.brakeForceMax;

    // Split to wheels: axle-level drive (the Differential splits it between
    // the driven wheels), brake 60:40 front-biased per wheel.
    const float brakeFront = brakeForce * 0.6f * 0.5f;
    const float brakeRear = brakeForce * 0.4f * 0.5f * rearBrakeScale;

    out.rearAxleDrive = driveForce;
    out.brakePerWheel[kFrontMinusX] = brakeFront;
    out.brakePerWheel[kFrontPlusX] = brakeFront;
    out.brakePerWheel[kRearMinusX] = brakeRear;
    out.brakePerWheel[kRearPlusX] = brakeRear;
    return out;
}

void Transmission::Reset() { st_ = State{}; }

// --- Differential -----------------------------------------------------------

void Differential::Step(const Input& in) {
    const float r = std::max(in.wheelRadius, 1e-3f);
    const float T_axle = in.axleDrive * r;

    // Power vs braking (engine braking included) parameter sets. Reverse
    // drive is a signed negative force, same as engine braking.
    const bool accel = T_axle > 0.f;
    const float preload = accel ? params_.preloadAccel : params_.preloadDecel;
    const float ramp = accel ? params_.rampAccel : params_.rampDecel;
    const float lock = accel ? params_.lockFactorAccel : params_.lockFactorDecel;

    // Predict the free split in torque units. Preload is a capacity, not
    // a signed command: static friction can hold zero split without ever
    // creating one. Solve the viscous ramp against the end-of-step speed.
    const float dt = std::max(in.dt, 1e-5f);
    const float inertiaRate = 2.f * std::max(in.wheelInertia, 1e-3f) / dt;
    const float effective = inertiaRate * (1.f + params_.deltaDamping * dt);
    const float freeTorque = inertiaRate * st_.delta - in.fxTorqueDiff;
    const float demand = std::fabs(freeTorque);
    const float slip = std::min(params_.deltaMax,
                                std::max(0.f, demand - preload) / (effective + 2.f * ramp));
    const float target = -std::copysign(preload + 2.f * ramp * slip, freeTorque);

    // Slew clutch engagement, but release immediately if carrying the old
    // torque would drive the split past zero or assist the faster wheel.
    const float step = params_.biasRateLimit * dt;
    const float limit = std::min(demand, lock * std::fabs(T_axle));
    const float bias = Clampf(target, st_.bias - step, st_.bias + step);
    st_.bias = freeTorque > 0.f ? Clampf(bias, -limit, 0.f) : Clampf(bias, 0.f, limit);
    st_.delta = Clampf((freeTorque + st_.bias) / effective, -params_.deltaMax, params_.deltaMax);


}

// --- Suspension ------------------------------------------------------------

void Suspension::Step(const CarFrame& frame, BodyHandle chassis, float wheelRadius,
                      float trackWidth, const std::array<Vec3, 4>& hardpoints, float camber[4],
                      float dt) {
    const Vec3 up = frame.up;
    BodyHandle support[4]{};

    for (int i = 0; i < 4; ++i) {
        // Static toe (front toeF, rear toeR) rotates the wheel frame around
        // the body up axis. Steer itself is applied by the orchestrator so
        // the ESC-corrected angle reaches the tire model.
        // Positive toe-in points both wheels toward the vehicle centreline.
        const float toe = -kSideSign[i] *
                          (IsFront(i) ? params_.toeF : params_.toeR);
        Vec3 wheelForward = frame.forward;
        Vec3 wheelRight = frame.left;
        if (toe != 0.f) {
            const Quat toeQ = Quat::FromAxisAngle(up, toe);
            wheelForward = Rotate(toeQ, frame.forward);
            wheelRight = Rotate(toeQ, frame.left);
        }

        const float k = IsFront(i) ? params_.springKf : params_.springKr;
        const float c = IsFront(i) ? params_.damperCf : params_.damperCr;
        auto& corner = st_.corner[i];

        // 探针球放在**全伸展**位置的轮心：球底就是轮底，于是它陷进地面多深
        // 压缩量就是多少。这不是近似——静态坐姿时穿透量正好等于 mg/(4k)
        // （实测见门禁 suspension: static compression），所以换成探针不会改变
        // 静止时的高度。
        const Vec3 hub = TransformPoint(frame.chassis, hardpoints[i]);
        const Vec3 probeCenter = hub - up * params_.suspensionRestLength;
        // 胎宽上两个采样球：压路肩/板边时轮子真正骑的是**最深**的那个接触，
        // 单个球在轮胎边缘上只能看到一半。
        WheelContact contact;
        bool found = false;
        for (int s = 0; s < 2; ++s) {
            const float offset = params_.wheelProbeHalfWidth * kSideSign[i] * (s == 0 ? 1.f : -1.f);
            const WheelContact probe = frame.world->ProbeWheel(
                probeCenter + wheelRight * offset, wheelRadius, chassis);
            // 只认"从下往上顶"的面：墙、护栏的侧面不是地面（boxes 也会被探针
            // 找到，法线是水平的）。
            if (!probe.hit || Dot(probe.normal, up) <= 0.25f) continue;
            if (!found || probe.depth > contact.depth) {
                contact = probe;
                found = true;
            } else if (probe.depth == contact.depth && probe.body == contact.body &&
                       probe.userData == contact.userData) {
                // Equal support on one flat surface acts at the tread centre.
                contact.point = (contact.point + probe.point) * 0.5f;
            }
        }

        if (found) {
            // 穿透量 = 压缩量，钳到机械行程（弹簧在 CompressionLimit 处到底）。
            const float compression = Clampf(contact.depth, 0.f, params_.CompressionLimit());
            const float compressionRate =
                (compression - corner.compression) / std::max(dt, 1e-5f);

            const float springForce = params_.SpringForce(compression, k);
            // Digressive valves. Preserve the body-mode slope at low shaft
            // speeds, then relieve sharp kerb inputs. Rebound has a later
            // knee. Bound recontact impulses by shaft speed, not spring rate.
            const float knee = compressionRate >= 0.f ? .25f : .40f;
            const float speed = std::fabs(compressionRate);
            const float effective = std::min(speed, knee) +
                                    .12f * std::max(0.f, speed - knee);
            const float damperForce = c * std::copysign(std::min(effective, 1.f), compressionRate);
            const float normalForce = std::max(0.f, springForce + damperForce);

            corner.grounded = true;
            corner.suspensionLength = params_.suspensionRestLength - compression;
            corner.compression = compression;
            corner.contactPoint = contact.point;
            corner.contactNormal = contact.normal;
            corner.load = normalForce;
            support[i] = contact.body;
            corner.surface = SurfaceFromTag(contact.userData);
            corner.contactVelocity =
                frame.world->GetVelocityAtPoint(chassis, corner.contactPoint).value_or(Vec3{});
            corner.wheelForward = wheelForward;
            corner.wheelRight = wheelRight;

            // Suspension force along the strut (chassis up).
            (void)frame.world->ApplyForce(chassis, up * normalForce, corner.contactPoint);
            // Newton's third law: when the probe's contact is with ANOTHER
            // body (a car in a pile), the strut's push must push back on it at
            // the SAME point (the couple stays momentum- and angular-momentum-
            // conserving). Without the reaction the chassis gains free upward
            // momentum every substep — one-sided 29 kN pushes (4x car weight)
            // that with velocity clips off run away to km/s in the pile-up
            // stress (the "gyro" bug). Static ground needs no reaction
            // (invMass 0 = no-op).
            if (contact.body != kInvalidBody && contact.body != chassis) {
                (void)frame.world->ApplyForce(contact.body, up * -normalForce,
                                              corner.contactPoint);
            }
        } else {
            corner.grounded = false;
            // 全伸展：轮子悬空时它挂在行程的尽头（压缩量 0）。压缩量**保留**上一次的
            // 值，别在这一子步把它抹成 0——下一子步重新接触时那会变成一个假的
            // 「瞬间压缩」，被阻尼放大成一次弹跳。
            corner.suspensionLength = params_.suspensionRestLength;
            corner.load = 0.f;
            corner.contactPoint = Vec3{};
            corner.contactNormal = Vec3{};
            corner.contactVelocity = Vec3{};
            corner.surface = SurfaceType::None;
            corner.wheelForward = wheelForward;
            corner.wheelRight = wheelRight;
        }
    }

    // Anti-roll bars: equal-and-opposite load correction from the axle's
    // compression difference. Total axle load and net force are unchanged;
    // the correction becomes roll moment through the wheel contact offsets,
    // and front/rear bar ratio tunes the roll stiffness split = balance.
    // Only grounded corners preload the bar. `compression` is deliberately kept
    // across an airborne frame (see above) so the damper derivative does not see
    // a fake instant compression, but an unloaded corner must not tilt the bar.
    const auto barCompression = [&](int i) {
        return st_.corner[i].grounded ? st_.corner[i].compression : 0.f;
    };
    for (int i : {0, 2}) {
        auto& a = st_.corner[i];
        auto& b = st_.corner[i + 1];
        if (!a.grounded || !b.grounded) continue;
        const float k = IsFront(i) ? params_.kArbF : params_.kArbR;
        const float transfer = Clampf(k * (a.compression - b.compression), -a.load, b.load);
        for (int j : {i, i + 1}) {
            auto& c = st_.corner[j];
            const float df = j == i ? transfer : -transfer;
            c.load += df;
            (void)frame.world->ApplyForce(chassis, up * df, c.contactPoint);
            if (support[j] != kInvalidBody && support[j] != chassis)
                (void)frame.world->ApplyForce(support[j], up * -df, c.contactPoint);
        }
    }

    // Simplified camber: static negative camber plus body roll claw-back,
    // per axle.
    const float rollF = (barCompression(kFrontMinusX) - barCompression(kFrontPlusX)) / trackWidth;
    const float rollR = (barCompression(kRearMinusX) - barCompression(kRearPlusX)) / trackWidth;
    const float camberShiftF = (params_.camberGainF - 1.f) * rollF;
    const float camberShiftR = (params_.camberGainR - 1.f) * rollR;
    // fy = -camberCoef * Fz * lean along +X. Negative static camber
    // gives inward thrust. Roll contributes a common world-space tilt.
    for (int i = 0; i < 4; ++i)
        camber[i] = kSideSign[i] * (IsFront(i) ? params_.camberStaticF : params_.camberStaticR)
                    + (IsFront(i) ? camberShiftF : camberShiftR);
}

void Suspension::Reset() { st_ = State{}; }

// --- Aero kit --------------------------------------------------------------

void AeroKit::ApplyDamage(CarPart part, float amount) {
    st_.partHealth[static_cast<int>(part)] =
        Clampf(st_.partHealth[static_cast<int>(part)] - amount, 0.f, 1.f);
}

float AeroKit::DamageTotal() const {
    float sum = 0.f;
    for (int i = 0; i < static_cast<int>(CarPart::Count); ++i) sum += st_.partHealth[i];
    return 1.f - sum / static_cast<float>(CarPart::Count);
}

AeroKit::Output AeroKit::Compute(const CarFrame& frame, WingMode wingMode, bool drsActive) {
    const float frontH = st_.partHealth[static_cast<int>(CarPart::FrontWing)];
    const float rearH = st_.partHealth[static_cast<int>(CarPart::RearWing)];
    const float sideH = st_.partHealth[static_cast<int>(CarPart::Sidepods)];
    const float floorH = st_.partHealth[static_cast<int>(CarPart::Floor)];

    const float floorGain = 0.55f + 0.45f * floorH;
    const float sideGain = 0.82f + 0.18f * sideH;

    // Pitch shifts aero balance: a nose-down car (braking) moves the center
    // of pressure forward. Nose-up pitch is positive (body forward.y > 0).
    const float pitch = std::asin(Clampf(frame.forward.y, -1.f, 1.f));
    const float frontShare =
        Clampf(params_.frontDownforceShare - params_.aeroPitchBalance * pitch, 0.30f, 0.58f);

    float frontDfArea = params_.downforceArea * frontShare * (0.35f + 0.65f * frontH) *
                        floorGain * sideGain;
    float rearDfArea = params_.downforceArea * (1.f - frontShare) * (0.30f + 0.70f * rearH) *
                       floorGain * sideGain;
    float dragArea = params_.dragArea * (1.f + 0.35f * (1.f - sideH) + 0.25f * (1.f - frontH) +
                                         0.30f * (1.f - rearH));

    // 2026 X/Z-mode: X trims both downforce and drag, Z is high downforce.
    if (wingMode == WingMode::XMode) {
        frontDfArea *= 0.72f;
        rearDfArea *= 0.78f;
        dragArea *= 0.80f;
    }

    // DRS: rear wing flap opens — big drag cut, rear downforce loss.
    if (drsActive) {
        dragArea *= 0.74f;
        rearDfArea *= 0.55f;
    }

    const float dyn = 0.5f * params_.airDensity * frame.speed * frame.speed;
    st_.frontDownforce = dyn * frontDfArea;
    st_.rearDownforce = dyn * rearDfArea;
    st_.dragForce = dyn * dragArea;

    // Directional stability: body slip beta (along +X = geometric left) and
    // yaw rate feed the aero side force / yaw moment derivatives. The terms
    // scale with q ~ v^2, so they vanish at standstill — no extra gate.
    const float beta = BodySlipBeta(frame);
    const float yawRate = Dot(frame.angularVelocity, frame.up);
    const float qSide = dyn * params_.sideArea;
    const Vec3 sideForce = frame.left * (-qSide * params_.aeroClBeta * beta);
    const float yawMag = -qSide * params_.aeroRefLength *
                         (-params_.aeroCnBeta * beta + params_.aeroCnR * yawRate);

    Output out;
    out.frontDF = st_.frontDownforce;
    out.rearDF = st_.rearDownforce;
    out.drag = st_.dragForce;
    out.cop = frame.chassis.position + frame.forward * params_.centerOfPressureOffset +
              frame.up * params_.copHeight;
    out.sideForce = sideForce;
    out.yawMoment = frame.up * yawMag;
    return out;
}

void AeroKit::Reset() { st_ = State{}; }

// --- Driver assistance -----------------------------------------------------

DriverAssistance::Output DriverAssistance::Step(const CarInput& intent, const CarFrame& frame,
                                                float steerAngle,
                                                const std::array<WheelState, 4>& wheels,
                                                float rearLoad, const VehicleParams& p,
                                                float dt) {
    Output out;
    out.throttle = intent.throttle;
    out.steer = steerAngle;
    out.rearBrakeScale = 1.f;
    (void)rearLoad;

    // TCS: throttle cut on driven-wheel slip (previous substep's spin state).
    if (params_.tcLevel != AssistLevel::Off) {
        const float direction = intent.reverse ? -1.f : 1.f;
        const float slip = std::max(direction * wheels[kRearMinusX].slipRatio,
                                    direction * wheels[kRearPlusX].slipRatio);
        const float thresh =
            (params_.tcLevel == AssistLevel::Full) ? params_.tcThreshFull : params_.tcThreshSport;
        const float cut = Clampf((slip - thresh) * params_.tcCutGain, 0.f, 0.94f);
        out.throttle *= (1.f - cut);
    }

    // ABS: release brake pressure per wheel on lock-up.
    //
    // 泄压起点 = 倍数 × 该轴轮胎曲线的峰值滑移率（TireModel::Params::PeakSlipRatio），
    // 全仓只有这一处定义。旧写法是两个绝对常量（Sport 0.18 / Full 0.115），那是"力随
    // dv 涨到上限为止"的旧模型的遗产：现行曲线的峰值在 κ≈0.13，0.18 已经滑过峰值
    // 40%，等于让轮子先滑进深滑移区再救（docs/feel-metrics.md §6 O-2 补正四）。
    //
    // 泄压律的比例带**不是自由常量**：滑移率在 ω=0 时就是 κ = −v/vRef，而 vRef 取
    // |v|（高于 slipDenomFloor 时），所以锁死滑移率恒为 1。于是"从泄压起点到锁死"的
    // 剩余区间就是这条律的自然比例带 —— 轮子锁死那一刻正好用满 absMaxRelease，中间
    // 按线性给压。这样泄压速率由曲线的峰值位置唯一决定，没有第三个可调数。
    if (params_.absLevel != AssistLevel::Off) {
        const float peakMultiple = (params_.absLevel == AssistLevel::Full)
                                       ? params_.absPeakSlipFull
                                       : params_.absPeakSlipSport;
        for (int i = 0; i < 4; ++i) {
            const float thresh = peakMultiple * (i < 2 ? p.frontTire.PeakSlipRatio()
                                                       : p.rearTire.PeakSlipRatio());
            // band = 距锁死还剩多少滑移率；thresh 已越过锁死（不可能）时不泄压。
            const float band = 1.f - thresh;
            const float excess = (frame.forwardSpeed < 0.f ? 1.f : -1.f) * wheels[i].slipRatio - thresh;
            const float release =
                (excess > 0.f && band > 0.f)
                    ? Clampf(excess / band, 0.f, 1.f) * params_.absMaxRelease
                    : 0.f;
            out.absBrakeScale[i] = 1.f - release;
        }
    }

    // ESC rear-brake reserve while steering (independent of oversteer).
    const float escTrim = (params_.escLevel == AssistLevel::Full)
                              ? 1.f
                              : (params_.escLevel == AssistLevel::Sport ? 0.58f : 0.f);
    out.rearBrakeScale =
        1.f - params_.escRearBrakeReserve * escTrim *
                  Clampf(std::fabs(steerAngle) * params_.escRearBrakeGain, 0.f, 1.f);

    // ESC: preventive stability on genuine oversteer — counter-steer trim,
    // yaw damping + lateral damping (the big counter-steer is the controls').
    st_.escStrength = 0.f;
    if (params_.escLevel != AssistLevel::Off && !intent.handbrake && frame.speed > 5.f) {
        const float beta = BodySlipBeta(frame);
        const float yawRate = Dot(frame.angularVelocity, frame.up);
        const float yawRef = frame.forwardSpeed * std::tan(steerAngle) / p.wheelbase;
        const float excess = yawRate - yawRef;
        const bool full = params_.escLevel == AssistLevel::Full;
        const float strength = full ? params_.escStrengthFull : params_.escStrengthSport;
        const bool oversteer =
            (std::fabs(excess) > params_.escOversteerYaw && std::fabs(beta) > params_.escOversteerBeta) ||
            std::fabs(beta) > (full ? params_.escBetaDeepFull : params_.escBetaDeepSport);
        if (oversteer) {
            st_.escStrength = strength;
            const float limit = SteerEnvelopeDeg(p, frame.speed) * kDegToRad;
            const float correction = Clampf(Correction(beta, excess, 0.55f, 0.4f),
                                            -limit, limit);
            out.steer = Clampf(steerAngle + correction * strength, -limit, limit);
            // Yaw damping about +Y (a right turn is negative yaw).
            const float iz = p.mass * 1.6f;
            out.yawTorque = frame.up * (iz * strength * Correction(
                beta, excess, params_.escYawSport, params_.escYawFull));
            // Lateral damping kills the sideways velocity component.
            out.lateralForce =
                frame.left * (-params_.escLateral * p.mass * Dot(frame.velocity, frame.left) * strength);
        }
    }
    return out;
}

void DriverAssistance::Reset() { st_ = State{}; }

// --- Driver controls (input processing, NOT a car component) ---------------

DriverControls::Output DriverControls::Process(const CarInput& raw, const CarFrame& frame,
                                               const VehicleParams& p) {
    Output out;
    out.handbrake = raw.handbrake;
    out.reverse = raw.reverse;
    out.drsRequest = raw.drsRequest;
    out.drsZone = raw.drsZone;
    out.wingToggle = raw.wingToggle;
    out.overtake = raw.overtake;

    // Speed-sensitive steering filter. Raw keyboard input steps to full lock
    // instantly, so the road-wheel angle must ramp (BeamNG-style easing):
    // wind-up grows slower with speed; unwind is quicker but still eased.
    const float steerRange = SteerEnvelopeDeg(p, frame.speed) * kDegToRad;
    float steerTarget = -raw.steer * steerRange;

    // Counter-steer / anti-spin: steer toward the velocity vector — but ONLY
    // on genuine oversteer (balanced cornering runs a small body slip angle).
    if (params_.steerLevel != AssistLevel::Off && frame.speed > params_.counterSteerMinSpeed &&
        !raw.handbrake) {
        const float beta = BodySlipBeta(frame);
        const float yawRate = Dot(frame.angularVelocity, frame.up);
        const float yawRef = frame.forwardSpeed * std::tan(st_.steerAngle) / p.wheelbase;
        const float excess = yawRate - yawRef;
        const bool oversteer =
            (std::fabs(excess) > params_.oversteerYaw && std::fabs(beta) > params_.oversteerBeta) ||
            std::fabs(beta) > params_.oversteerBetaDeep;
        if (oversteer) {
            const bool full = params_.steerLevel == AssistLevel::Full;
            const float maxCorr =
                (full ? params_.counterSteerMaxFull : params_.counterSteerMaxSport) * steerRange;
            const float demand = Correction(beta, excess, 1.f / params_.counterSteerBetaNorm,
                                            1.f / params_.counterSteerExcessNorm);
            steerTarget += Clampf(demand, -1.f, 1.f) * maxCorr;
        }
    }

    steerTarget = Clampf(steerTarget, -steerRange, steerRange);

    // A reversal spends only the time to centre at the release rate.
    // Use the remainder for wind-up, even when both happen in one tick.
    float remaining = frame.dt;
    if (steerTarget * st_.steerAngle < 0.f && steerRange > 0.f) {
        const float toCentre = std::fabs(st_.steerAngle) * params_.steerTauUnwind / steerRange;
        if (remaining >= toCentre) {
            remaining -= toCentre;
            st_.steerAngle = 0.f;
        } else {
            steerTarget = 0.f;
        }
    }
    const float tau = std::fabs(steerTarget) < std::fabs(st_.steerAngle)
                          ? params_.steerTauUnwind
                          : std::min(params_.steerTauWindBase +
                                         params_.steerTauWindPerSpeed * frame.speed,
                                     params_.steerTauWindMax);
    const float steerRate = steerRange / tau * remaining;
    if (st_.steerAngle < steerTarget) st_.steerAngle = std::min(st_.steerAngle + steerRate, steerTarget);
    else st_.steerAngle = std::max(st_.steerAngle - steerRate, steerTarget);

    // A lift should clear engine demand promptly during the brake transition.
    const float gasRate = raw.throttle < st_.throttleSmooth
        ? std::max(params_.throttleRate, params_.brakeRate) : params_.throttleRate;
    st_.throttleSmooth += (raw.throttle - st_.throttleSmooth) *
                          std::min(1.f, gasRate * frame.dt);
    st_.brakeSmooth += (raw.brake - st_.brakeSmooth) *
                       std::min(1.f, params_.brakeRate * frame.dt);

    out.throttle = st_.throttleSmooth;
    out.brake = st_.brakeSmooth;
    out.steer = st_.steerAngle;  // [rad] realized road-wheel angle
    return out;
}

DriverControls::Output DriverControls::Passthrough(const CarInput& raw, float speed,
                                                   const VehicleParams& p) {
    Output out;
    out.handbrake = raw.handbrake;
    out.reverse = raw.reverse;
    out.drsRequest = raw.drsRequest;
    out.drsZone = raw.drsZone;
    out.wingToggle = raw.wingToggle;
    out.overtake = raw.overtake;
    // 与 Process 同一套符号与包络：整形器只是把"这一步走多远"变成"一步到位"，
    // 幅值口径不变（所以扫频幅度按包络百分比声明时，两条通道可直接对照）。
    const float steerRange = SteerEnvelopeDeg(p, speed) * kDegToRad;
    out.steer = -raw.steer * steerRange;
    out.throttle = raw.throttle;
    out.brake = raw.brake;
    return out;
}

void DriverControls::Reset() { st_ = State{}; }

// ============================================================================
// Vehicle — the component orchestrator.

// Model space: origin sits on the ground at the wheelbase centre, +Z forward,
// exported by tools/export_car_model.py from the CC0 RaceCar.glb.
constexpr float kStaticSuspension = 0.112f;

// The baked model is stubbier than the physics car (wheelbase 3.09 m vs the
// physics 3.6 m). Scale the BODY so the visual footprint matches the physics;
// the wheel mesh keeps the physics radius (0.33 m) and rides the suspension.
constexpr float kBodyScale = 3.6f / 3.088f;

// The source asset names are independent of the +X left convention, so
// anchors are referenced by position: (xSign, zSign) -> physics wheel index.
struct WheelDraw {
    int wheelIndex;
    float anchorX, anchorZ;
};

const WheelDraw kWheelDraws[4] = {
    {kFrontMinusX, -0.705f * kBodyScale, 1.544f * kBodyScale},   // x<0, z>0
    {kFrontPlusX, 0.705f * kBodyScale, 1.544f * kBodyScale},   // x>0, z>0
    {kRearMinusX, -0.705f * kBodyScale, -1.544f * kBodyScale},   // x<0, z<0
    {kRearPlusX, 0.705f * kBodyScale, -1.544f * kBodyScale},   // x>0, z<0
};

// Lazily-built GPU meshes shared by every car (body + one wheel drawn 4x).
struct ModelCache {
    MeshHandle body = kInvalidMesh;
    MeshHandle wheel = kInvalidMesh;
    TextureHandle livery = kInvalidTexture;
};

ModelCache& GetModelCache() {
    static ModelCache cache;
    return cache;
}

MeshData BlobToMesh(const car_model::MeshBlob& blob, float scale = 1.f) {
    MeshData data;
    data.positions.resize(static_cast<size_t>(blob.vertexCount));
    data.normals.resize(static_cast<size_t>(blob.vertexCount));
    for (int i = 0; i < blob.vertexCount; ++i) {
        data.positions[static_cast<size_t>(i)] = {blob.positions[i * 3 + 0] * scale,
                                                  blob.positions[i * 3 + 1] * scale,
                                                  blob.positions[i * 3 + 2] * scale};
        data.normals[static_cast<size_t>(i)] = {blob.normals[i * 3 + 0], blob.normals[i * 3 + 1],
                                                blob.normals[i * 3 + 2]};
    }
    data.uvs.assign(blob.uvs, blob.uvs + blob.vertexCount * 2);
    data.colors.assign(blob.colors, blob.colors + blob.vertexCount * 4);
    data.indices.assign(blob.indices, blob.indices + blob.indexCount);
    return data;
}

void EnsureModel(IRenderer& renderer) {
    ModelCache& cache = GetModelCache();
    if (cache.body == kInvalidMesh) cache.body = renderer.CreateMesh(BlobToMesh(car_model::kBody, kBodyScale));
    if (cache.wheel == kInvalidMesh) cache.wheel = renderer.CreateMesh(BlobToMesh(car_model::kWheel));
    if (cache.livery == kInvalidTexture) {
        TextureData tex;
        tex.width = car_model::kLiveryWidth;
        tex.height = car_model::kLiveryHeight;
        tex.pixels = car_model::kLiveryTexture;
        cache.livery = renderer.CreateTexture(tex);
    }
}

// 车模资产（assets/models/cars/*.cvb）缺失或损坏时的兜底：内建的低模车。
// 留这条路径是为了失败模式可见——.cvb 是外部文件，装坏了应当还能开出一台车，
// 而 DrawCarVisual 已经在 stderr 说明了缺什么。轮胎磨损淡出在这里不生效。
void DrawBuiltInCar(IRenderer& renderer, const CarDrawInput& input, const Color& tint) {
    EnsureModel(renderer);
    const ModelCache& cache = GetModelCache();

    Transform bodyT = input.chassis;
    bodyT.position += TransformDirection(input.chassis, Vec3{0.f, -input.bodyDrop, 0.f});
    if (input.shadowGrounded && renderer.ShadowsEnabled()) {
        renderer.DrawMeshShadow(cache.body, bodyT, input.shadowGroundY,
                                Color{0.f, 0.f, 0.f, 0.32f});
    }
    renderer.DrawMesh(cache.body, bodyT, tint, cache.livery);

    for (const WheelDraw& draw : kWheelDraws) {
        Quat rot = input.chassis.rotation;
        if (IsFront(draw.wheelIndex)) {
            rot = rot * Quat::FromAxisAngle(Vec3{0.f, 1.f, 0.f}, input.steerRad);
        }
        rot = rot * Quat::FromAxisAngle(Vec3{1.f, 0.f, 0.f}, input.spinRad);

        Transform t;
        t.position = TransformPoint(
            input.chassis,
            Vec3{draw.anchorX, -input.suspensionLength[static_cast<size_t>(draw.wheelIndex)],
                 draw.anchorZ});
        t.rotation = rot;
        renderer.DrawMesh(cache.wheel, t, Color{0.45f, 0.45f, 0.48f, 1.f}, cache.livery);
    }
}

void Vehicle::Spawn(IPhysicsWorld& world, const Transform& pose, const VehicleParams& params,
                    void* userData) {
    world_ = &world;
    params_ = params;

    BodyDesc desc;
    desc.transform = pose;
    desc.halfExtents = {params.chassisHalfX, params.chassisHalfY, params.chassisHalfZ};
    desc.mass = params.mass;
    desc.friction = 0.2f;
    desc.restitution = 0.05f;
    desc.linearDamping = 0.02f;
    desc.angularDamping = 0.25f;
    desc.allowSleep = false;
    desc.userData = userData;

    // Composite collision layout (qu3e/rpc): one tagged box per CarPart plus
    // the untagged main chassis box. The density is derived from the sum of
    // volumes, so the total mass stays exactly `mass` and the inertia tensor
    // follows the real distribution (wide flat body, overhanging wings).
    // nudge ignores shapes and falls back to the single chassisHalf box.
    //
    // 质心：后端按密度×体积算盒体质心（密度均匀 ⇒ 体积加权），这里在**同一个**
    // 堆盒子的循环里把同一份几何累加成质心，不另写一份盒表（AP-01）。
    Vec3 boxCentroid{};
    float boxVolume = 0.f;
    const auto addBox = [&desc, &boxCentroid, &boxVolume](const PartBoxDesc& b, int partTag) {
        if (b.halfExtents.x <= 0.f || b.halfExtents.y <= 0.f || b.halfExtents.z <= 0.f) return;
        ShapeDesc shape;
        shape.localTransform.position = b.position;  // identity rotation
        shape.halfExtents = b.halfExtents;
        shape.partTag = partTag;
        desc.shapes.push_back(shape);
        const float volume = 8.f * b.halfExtents.x * b.halfExtents.y * b.halfExtents.z;
        boxVolume += volume;
        boxCentroid += b.position * volume;
    };
    for (int p = 0; p < static_cast<int>(CarPart::Count); ++p) {
        if (p == static_cast<int>(CarPart::Sidepods)) {
            // The sidepod entry describes the symmetric +/- offset; expand
            // into two boxes sharing the Sidepods tag.
            const PartBoxDesc& s = params.partBoxes[p];
            if (s.halfExtents.x > 0.f && std::fabs(s.position.x) > 1e-4f) {
                PartBoxDesc l = s, r = s;
                l.position.x = -std::fabs(s.position.x);
                r.position.x = std::fabs(s.position.x);
                addBox(l, p);
                addBox(r, p);
            } else {
                addBox(s, p);
            }
        } else {
            addBox(params.partBoxes[p], p);
        }
    }
    addBox(params.chassisBox, -1);  // main box: no part tag (fallback)

    // 静态配重：只改纵向（+Z 向前）。前后轴硬点在 ±wheelbase/2，所以前轴载荷比
    // = 0.5 + comZ/wheelbase —— comTargetZ 是**目标**质心位置（相对车身原点），
    // 这里换成相对盒体质心的偏移交给后端，质心高度 y 保持盒体几何的值不变。
    if (boxVolume > 0.f) {
        const Vec3 centroid = boxCentroid * (1.f / boxVolume);
        desc.localCenterOffset = {0.f, 0.f, params.comTargetZ - centroid.z};
        // APEX_CAR_COM=1 打印一次接线结果（QA 探针，正常跑不打）：质心高度必须还是
        // 盒体几何那个数，被抹成 0 会顺手改掉侧倾力臂与载荷转移。
        static const bool traceCom = [] {
            const char* v = std::getenv("APEX_CAR_COM");
            return v != nullptr && v[0] == '1';
        }();
        static std::atomic<bool> printed{false};
        if (traceCom && !printed.exchange(true)) {
            std::printf("[car-com] box centroid (%.4f, %.4f, %.4f) + offset (%.4f, %.4f, %.4f) "
                        "= com (%.4f, %.4f, %.4f)\n",
                        static_cast<double>(centroid.x), static_cast<double>(centroid.y),
                        static_cast<double>(centroid.z),
                        static_cast<double>(desc.localCenterOffset.x),
                        static_cast<double>(desc.localCenterOffset.y),
                        static_cast<double>(desc.localCenterOffset.z),
                        static_cast<double>(centroid.x + desc.localCenterOffset.x),
                        static_cast<double>(centroid.y + desc.localCenterOffset.y),
                        static_cast<double>(centroid.z + desc.localCenterOffset.z));
        }
    }

    chassis_ = world.CreateBody(desc).value_or(kInvalidBody);

    // Hardpoints: front axle at +wheelbase/2, rear at -wheelbase/2 (local +Z forward).
    const float halfWb = params.wheelbase * 0.5f;
    const float halfTrack = params.trackWidth * 0.5f;
    for (int i = 0; i < 4; ++i)
        hardpoints_[i] = {kSideSign[i] * halfTrack, 0.f, IsFront(i) ? halfWb : -halfWb};

    tires_[kFrontMinusX] = TireModel(params.frontTire);
    tires_[kFrontPlusX] = TireModel(params.frontTire);
    tires_[kRearMinusX] = TireModel(params.rearTire);
    tires_[kRearPlusX] = TireModel(params.rearTire);

    // Component assembly.
    engine_.Init(params.engine);
    ers_.Init(params.ers, params.capabilities);
    gearbox_.Init(params.gearbox);
    diff_.Init(params.differential);
    susp_.Init(params.suspension);
    aero_.Init(params.aero);
    assists_.Init(params.assists);
    controls_.Init(params.controls);

    for (int i = 0; i < 4; ++i) state_.wheels[i] = WheelState{};
    state_.ersCharge = ers_.StateRef().charge;
    state_.wingMode = WingMode::ZMode;
    state_.transform = pose;
}

void Vehicle::Despawn() {
    if (world_ && chassis_ != kInvalidBody) {
        (void)world_->DestroyBody(chassis_);
        chassis_ = kInvalidBody;
    }
    world_ = nullptr;
}

void Vehicle::Reset(const Transform& pose) {
    if (!world_ || chassis_ == kInvalidBody) return;
    (void)world_->SetTransform(chassis_, pose);
    (void)world_->SetLinearVelocity(chassis_, Vec3{});
    (void)world_->SetAngularVelocity(chassis_, Vec3{});
    state_ = VehicleState{};
    state_.transform = pose;
    brakePerWheel_ = {};
    rearAxleDrive_ = 0.f;
    wingTogglePrev_ = false;
    wheelSpinAngle_ = 0.f;
    for (int i = 0; i < 4; ++i) {
        state_.wheels[i].wear = 0.f;
        state_.wheels[i].temperature = 70.f;
        state_.wheels[i].slipRatio = 0.f;
        tires_[i].Reset();
    }
    engine_.Reset();
    ers_.Reset();
    gearbox_.Reset();
    diff_.Reset();
    susp_.Reset();
    aero_.Reset();
    assists_.Reset();
    controls_.Reset();
    gearPrev_ = gearbox_.StateRef().gear;
    drivelineLoad_ = 0.f;
    state_.ersCharge = ers_.StateRef().charge;
    state_.wingMode = WingMode::ZMode;
}

float Vehicle::SteerEnvelopeDeg(float speed) const { return apex::SteerEnvelopeDeg(params_, speed); }

VehicleSnapshotState Vehicle::SaveState() const {
    VehicleSnapshotState s;
    s.state = state_;
    s.transform = state_.transform;
    s.linearVelocity = state_.velocity;
    s.angularVelocity = state_.angularVelocity;
    // The authoritative pose lives in the backend, not in state_.
    if (world_ && chassis_ != kInvalidBody) {
        if (const auto t = world_->GetTransform(chassis_)) s.transform = *t;
        if (const auto v = world_->GetLinearVelocity(chassis_)) s.linearVelocity = *v;
        if (const auto w = world_->GetAngularVelocity(chassis_)) s.angularVelocity = *w;
    }
    for (int i = 0; i < 4; ++i) {
        s.wheelOmega[i] = tires_[i].Omega();
        s.wheelAlpha[i] = tires_[i].Alpha();
        s.wheelKappaRelax[i] = tires_[i].KappaRelax();
    }
    s.engine = engine_;
    s.ers = ers_;
    s.gearbox = gearbox_;
    s.diff = diff_;
    s.susp = susp_;
    s.aero = aero_;
    s.assists = assists_;
    s.controls = controls_;
    s.wingTogglePrev = wingTogglePrev_;
    s.brakePerWheel = brakePerWheel_;
    s.rearAxleDrive = rearAxleDrive_;
    s.drivelineLoad = drivelineLoad_;
    s.gearPrev = gearPrev_;
    s.wheelSpinAngle = wheelSpinAngle_;
    return s;
}

void Vehicle::RestoreState(const VehicleSnapshotState& snapshot) {
    state_ = snapshot.state;
    state_.transform = snapshot.transform;
    state_.velocity = snapshot.linearVelocity;
    state_.angularVelocity = snapshot.angularVelocity;
    for (int i = 0; i < 4; ++i) {
        tires_[i].SetIntegrator(snapshot.wheelOmega[i], snapshot.wheelAlpha[i],
                             snapshot.wheelKappaRelax[i]);
        // Wear is authored by the snapshot's readout (that is the field the
        // network carries); keep the tire model in step with it.
        tires_[i].SetWear(state_.wheels[i].wear);
    }
    engine_ = snapshot.engine;
    ers_ = snapshot.ers;
    gearbox_ = snapshot.gearbox;
    diff_ = snapshot.diff;
    susp_ = snapshot.susp;
    aero_ = snapshot.aero;
    assists_ = snapshot.assists;
    controls_ = snapshot.controls;
    wingTogglePrev_ = snapshot.wingTogglePrev;
    brakePerWheel_ = snapshot.brakePerWheel;
    rearAxleDrive_ = snapshot.rearAxleDrive;
    drivelineLoad_ = snapshot.drivelineLoad;
    gearPrev_ = snapshot.gearPrev;
    wheelSpinAngle_ = snapshot.wheelSpinAngle;
    if (world_ && chassis_ != kInvalidBody) {
        (void)world_->SetTransform(chassis_, snapshot.transform);
        (void)world_->SetLinearVelocity(chassis_, snapshot.linearVelocity);
        (void)world_->SetAngularVelocity(chassis_, snapshot.angularVelocity);
    }
}

// --- Build the chassis frame handed to every component ---------------------
CarFrame Vehicle::FetchFrame(float dt) const {
    CarFrame frame;
    frame.world = world_;
    frame.dt = dt;
    // One batched backend round-trip instead of three handle lookups.
    const ChassisSnapshot snap = world_->FetchChassis(chassis_).value_or(ChassisSnapshot{});
    frame.chassis = snap.transform;
    frame.velocity = snap.linearVelocity;
    frame.speed = Length(frame.velocity);
    frame.forward = TransformDirection(frame.chassis, Vec3{0.f, 0.f, 1.f});
    frame.forwardSpeed = Dot(frame.velocity, frame.forward);
    frame.left = TransformDirection(frame.chassis, Vec3{1.f, 0.f, 0.f});
    frame.up = TransformDirection(frame.chassis, Vec3{0.f, 1.f, 0.f});
    frame.angularVelocity = snap.angularVelocity;
    return frame;
}

void Vehicle::Update(const CarInput& input, float dt) {
    if (!world_ || chassis_ == kInvalidBody) return;

    // --- 1. Driver controls: smoothing + counter-steer (input processing) --
    const CarFrame frame = FetchFrame(dt);
    StepShaped(input, controls_.Process(input, frame, params_), frame, dt);
}

void Vehicle::UpdateUnshaped(const CarInput& input, float dt) {
    if (!world_ || chassis_ == kInvalidBody) return;
    const CarFrame frame = FetchFrame(dt);
    StepShaped(input, DriverControls::Passthrough(input, frame.speed, params_), frame, dt);
}

void Vehicle::StepShaped(const CarInput& input, const DriverControls::Output& ctrl,
                         const CarFrame& frame, float dt) {
    // --- Mode latching (wing mode / DRS) ----------------------------------
    if (HasCapability(params_.capabilities, VehicleCapability::ActiveAero) && ctrl.wingToggle &&
        !wingTogglePrev_) {
        state_.wingMode = (state_.wingMode == WingMode::ZMode) ? WingMode::XMode : WingMode::ZMode;
    }
    wingTogglePrev_ = ctrl.wingToggle;
    state_.drsAvailable = HasCapability(params_.capabilities, VehicleCapability::Drs) && ctrl.drsZone;
    state_.drsActive = ctrl.drsRequest && state_.drsAvailable;

    // --- 2. Suspension: per-corner loads + contacts -------------------------
    float camber[4];
    susp_.Step(frame, chassis_, params_.wheelRadius, params_.trackWidth, hardpoints_, camber, dt);
    const Suspension::State& susp = susp_.StateRef();
    const float rearLoad = susp.corner[kRearMinusX].load + susp.corner[kRearPlusX].load;

    // --- 3. Driver assistance: TCS / ESC / ABS -----------------------------
    CarInput pedals = input;
    pedals.throttle = ctrl.throttle;
    pedals.brake = ctrl.brake;
    const DriverAssistance::Output aid =
        assists_.Step(pedals, frame, ctrl.steer, state_.wheels, rearLoad, params_, dt);

    // --- 4. Powertrain: crank dynamics -> torque, gearbox drive/brake split --
    // The engine integrates its own crank speed against the driveline load
    // reflected from the previous substep; the driven wheels are slaved to the
    // crank through the current gear (rigid driveline, tire slip as the only
    // compliance). The crank load is the measured rear-axle reaction (tire
    // force + brake torque): slip feeds back negatively, so braking cannot
    // pull the driveline open (front braking outpacing the commanded wheel
    // speed would flip the rear to drive). The clutch opens only at
    // standstill idle so the engine can hold rpm without shoving the car
    // (auto-clutch behaviour). TCS/ESC enter as throttle cut / brake reserve.
    // The energy store steps first: its charge is part of the car state, so it
    // decides regen / deploy from the smoothed driver inputs and the engine
    // then only sees a power contribution at the crank.
    ErsUnit::StepInput ers;
    ers.throttle = ctrl.throttle;
    ers.brake = ctrl.brake;
    ers.speed = frame.speed;
    ers.overtake = input.overtake;
    ers.dt = dt;

    const int gearPre = gearbox_.StateRef().gear;
    const float ratioPre = params_.gearbox.gearRatios[static_cast<size_t>(std::max(0, gearPre - 1))];
    const float totalRatioPre = ratioPre * params_.gearbox.finalDrive;

    const bool clutchOpen =
        gearPre != 0 && std::fabs(frame.forwardSpeed) < 1.f && ctrl.throttle < 0.05f;

    const float omega = engine_.StateRef().omega;
    // Limit generator torque to the rear brake request. Blend it out
    // of the hydraulic pressure so pedal feel survives a full battery.
    const float rearRequest = ctrl.brake * params_.gearbox.brakeForceMax * 0.4f *
                              aid.rearBrakeScale;
    const float absScale = std::min(aid.absBrakeScale[2], aid.absBrakeScale[3]);
    if (!clutchOpen && gearPre > 0 && omega > 6.f && rearLoad > 0.f)
        ers.regenLimitW = rearRequest * absScale * params_.wheelRadius * omega / totalRatioPre;
    ers_.Step(ers);
    const float ersPower = ers_.StateRef().power;

    // Gearbox shift reference: the rigid-lock-matched rpm (crank slaved to
    // wheel speed), so a free-revving crank (launch, clutch slip) cannot
    // ratchet the box up through all gears.
    const float matchedRpm =
        std::fabs(frame.forwardSpeed) * totalRatioPre * 60.f / (2.f * kPi * params_.wheelRadius);

    Engine::StepInput ein;
    ein.throttle = gearbox_.StateRef().shiftTimer > 0.f ? 0.f : aid.throttle;
    ein.loadTorque = clutchOpen ? 0.f : drivelineLoad_;
    ein.ersPower = ersPower;
    // Crank + driven-wheel inertias only; the vehicle mass enters through the
    // measured rear-axle reaction (tire force) in loadTorque — reflecting it
    // here as well would double-count it.
    ein.inertia = clutchOpen
                      ? params_.engine.crankInertia
                      : params_.engine.crankInertia +
                            2.f * params_.rearTire.wheelInertia / (totalRatioPre * totalRatioPre);
    ein.dt = dt;
    const Engine::StepOutput eng = engine_.Step(ein);

    const Transmission::Output gb =
        gearbox_.Compute(pedals, clutchOpen ? 0.f : eng.crankTorque, matchedRpm, frame.speed,
                         frame.forwardSpeed, params_.wheelRadius, aid.rearBrakeScale, dt);

    // Rigid driveline: a gear change rescales the crank speed to the new
    // ratio — but only while engaged; an open clutch leaves the crank free.
    const int gearNow = gearbox_.StateRef().gear;
    if (!clutchOpen && gearNow != gearPrev_) {
        const float ratioPrev = params_.gearbox.gearRatios[static_cast<size_t>(std::max(0, gearPrev_ - 1))];
        const float ratioNew = params_.gearbox.gearRatios[static_cast<size_t>(std::max(0, gearNow - 1))];
        engine_.Rescale((ratioNew * params_.gearbox.finalDrive) /
                        std::max(1e-3f, ratioPrev * params_.gearbox.finalDrive));
        gearPrev_ = gearNow;
    }
    const float totalRatioNow = params_.gearbox.gearRatios[static_cast<size_t>(std::max(0, gearNow - 1))] *
                                params_.gearbox.finalDrive;

    rearAxleDrive_ = gb.rearAxleDrive;
    brakePerWheel_ = gb.brakePerWheel;

    // --- 5. Aero forces ----------------------------------------------------
    const AeroKit::Output aero = aero_.Compute(frame, state_.wingMode, state_.drsActive);
    if (aero.frontDF + aero.rearDF > 1.f) {
        // Downforce along the BODY up axis (not world up): on a banked or
        // pitched surface the load presses the car onto the road correctly.
        // The application points sit at the aero centre height, so drag and
        // downforce keep their pitch moments through the COP offset.
        const Vec3 frontPoint = frame.chassis.position + frame.forward * (params_.wheelbase * 0.5f) +
                                frame.up * params_.aero.copHeight;
        const Vec3 rearPoint = frame.chassis.position - frame.forward * (params_.wheelbase * 0.5f) +
                               frame.up * params_.aero.copHeight;
        (void)world_->ApplyForce(chassis_, -frame.up * aero.frontDF, frontPoint);
        (void)world_->ApplyForce(chassis_, -frame.up * aero.rearDF, rearPoint);
    }
    if (frame.speed > 0.2f) {
        (void)world_->ApplyForce(chassis_, Normalize(frame.velocity) * -aero.drag, aero.cop);
        // Directional stability: the side force acts at the COP (raised by
        // copHeight -> roll moment balanced by the suspension), the yaw
        // moment directly about the body up axis.
        (void)world_->ApplyForce(chassis_, aero.sideForce, aero.cop);
        (void)world_->ApplyTorque(chassis_, aero.yawMoment);
    }

    // --- 6. Wheels: copy suspension + apply tire forces ---------------------
    int grassWheels = 0, gravelWheels = 0;
    float rearFx = 0.f, rearBrake = 0.f;  // driveline load accumulation
    float rearFxL = 0.f, rearFxR = 0.f;   // per-wheel Fx for the diff split dynamics
    float alignMoment = 0.f;              // caster-trail self-aligning yaw
    const float crankOmega = engine_.StateRef().omega;
    const bool reverse = gearNow == 0;
    // Differential case command: the rigid driveline locks the average rear-
    // wheel speed to the crank; the split delta offsets each wheel around it
    // (a spool is delta == 0). With the clutch open the wheels roll free.
    const float caseOmega = (reverse ? -1.f : 1.f) * crankOmega / totalRatioNow;
    const float deltaPrev = diff_.StateRef().delta;
    for (int i = 0; i < 4; ++i) {
        const Suspension::Corner& c = susp.corner[i];
        state_.wheels[i].grounded = c.grounded;
        state_.wheels[i].suspensionLength = c.suspensionLength;
        state_.wheels[i].compression = c.compression;
        state_.wheels[i].load = c.load;
        state_.wheels[i].contactPoint = c.contactPoint;
        state_.wheels[i].contactNormal = c.contactNormal;
        state_.wheels[i].contactVelocity = c.contactVelocity;

        if (!c.grounded) {
            state_.wheels[i].force = Vec3{};
            continue;
        }

        // Wheel frame from the suspension (static toe applied); front wheels
        // add the assistance-corrected steer plus roll steer (front-axle
        // roll → toe change) around the body up axis.
        Vec3 wheelForward = c.wheelForward;
        Vec3 wheelRight = c.wheelRight;
        if (IsFront(i)) {
            const float frontRoll =
                (susp.corner[kFrontMinusX].compression - susp.corner[kFrontPlusX].compression) /
                params_.trackWidth;
            const Quat steerQ =
                Quat::FromAxisAngle(frame.up, aid.steer + params_.suspension.rollSteerF * frontRoll);
            wheelForward = Rotate(steerQ, wheelForward);
            wheelRight = Rotate(steerQ, wheelRight);
        }

        float brakeForce = brakePerWheel_[i];
        // ABS modulates on κ, and κ is only defined while the contact speed is
        // above the tire's slip-denominator floor: below it the reported slip is
        // an artifact of that normalization, and releasing against the artifact
        // just runs the pads in a 240 Hz release/apply cycle that never lets the
        // car stop (docs/feel-metrics.md §6 O-2 补正三). Real ABS drops out at
        // walking pace for the same reason. The gate is the model's own number,
        // so it introduces no new tuning constant.
        const float contactSpeedLong = std::fabs(Dot(c.contactVelocity, wheelForward));
        const float slipDenom = IsFront(i) ? params_.frontTire.slipDenomFloor
                                           : params_.rearTire.slipDenomFloor;
        if (params_.assists.absLevel != AssistLevel::Off && brakeForce > 1.f &&
            contactSpeedLong > slipDenom) {
            brakeForce *= aid.absBrakeScale[i];
        }

        if (!IsFront(i)) {
            if (ersPower < 0.f)
                brakeForce = std::max(0.f, brakeForce + 0.5f * ersPower * totalRatioPre /
                                                   (omega * params_.wheelRadius));
            if (ctrl.handbrake) brakeForce += 0.325f * params_.gearbox.brakeForceMax;
        }
        brakePerWheel_[i] = brakeForce;

        // 滚阻：轮端力矩，地面表现 Fx ≈ Crr·Fz（assets/cars 的 rolling_resistance）。
        // 走**独立实参** rollResistForce，不并进 brakeForce：brakeForce 是"驾驶员在
        // 踩刹车"的信号（TireModel 的握住谓词只看它），而滚阻在纯滑行时也有 20 N
        // 量级 —— 混进去会让捂住谓词恒真，一次滑行就被换成全锁死力并自锁。
        // 放在 ABS 之后：ABS 只管液压制动，不该按滑移把滚阻也削掉。
        // tanh(|v|/slipDenomFloor) 让它在接触速度趋 0 时趋 0 —— 静止时凭空造力会把
        // T-06 刚修好的静止验收重新搞红（docs/feel-metrics.md §6 O-2 补正三）。
        const float rollResist =
            params_.rollingResistance > 0.f
                ? params_.rollingResistance * c.load * std::tanh(contactSpeedLong / slipDenom)
                : 0.f;

        float surfaceGrip = 1.f;
        if (c.surface == SurfaceType::Grass) {
            surfaceGrip = 0.55f;
            ++grassWheels;
        } else if (c.surface == SurfaceType::Gravel) {
            surfaceGrip = 0.30f;
            ++gravelWheels;
        }

        // Driven wheels are slaved to the differential case at their own
        // commanded spin (case +/- split): the average stays locked to the
        // crank while the LSD split offsets each wheel, so the bias shows up
        // as real per-wheel slip. Drive force is delivered through the crank
        // reaction (drivelineLoad_) exactly like the spool baseline; the
        // Differential only reshapes the spin commands, never the brakes.
        const bool slaved = !IsFront(i) && !clutchOpen;
        const float wheelOmega = (i == kRearMinusX) ? caseOmega + deltaPrev : caseOmega - deltaPrev;
        const float trail = IsFront(i) ? params_.suspension.casterTrailF : 0.f;
        const float temperature = state_.wheels[i].temperature;
        surfaceGrip *= 1.f - 0.003f * std::max(0.f, temperature - 110.f);
        const TireModel::Output tire =
            tires_[i].Compute(c.load * surfaceGrip, c.contactVelocity, wheelForward, wheelRight,
                              0.f, brakeForce, dt, camber[i], slaved, wheelOmega, trail,
                              rollResist);
        (void)world_->ApplyForce(chassis_, tire.force, c.contactPoint);
        state_.wheels[i].force = tire.force;
        state_.wheels[i].slipRatio = tire.slipRatio;
        state_.wheels[i].slipAngleDeg = tire.slipAngleDeg;
        state_.wheels[i].wear = tires_[i].Wear();
        alignMoment += tire.alignMoment;

        // Driveline load: the rear axle's measured reaction — tire force plus
        // applied brake torque. This is the coupling torque the crank must
        // provide; slip feeds back negatively, so braking cannot pull the
        // driveline open (front braking outpacing the commanded wheel speed
        // would flip the rear to drive). Rolling resistance rides the same
        // sum on purpose: the crank has to supply that torque too, exactly as
        // it does for the pads (AP-01 — one resistance path, not two).
        if (!IsFront(i) && !clutchOpen) {
            const float fxAlong = Dot(tire.force, wheelForward);
            rearFx += fxAlong;
            if (i == kRearMinusX) rearFxL = fxAlong;
            else rearFxR = fxAlong;
            rearBrake += brakeForce + rollResist;
        }

        // Tire temperature: heats with slip work, cools with speed.
        // Effective tread layer (~1.5 kg at 1.6 kJ/kg/K), 50% heat partition.
        const float vx = Dot(c.contactVelocity, wheelForward);
        const float vy = Dot(c.contactVelocity, wheelRight);
        const float slipSpeed = tire.slipRatio * std::max(std::fabs(vx),
            IsFront(i) ? params_.frontTire.slipDenomFloor : params_.rearTire.slipDenomFloor);
        const float watts = std::max(0.f, Dot(tire.force, wheelForward) * slipSpeed -
                                          Dot(tire.force, wheelRight) * vy);
        const float cooling = (30.f + 1.5f * frame.speed) * (temperature - 65.f);
        state_.wheels[i].temperature += (0.5f * watts - cooling) * dt / 2400.f;
        state_.wheels[i].temperature = Clampf(state_.wheels[i].temperature, 40.f, 160.f);
    }

    // Self-aligning yaw moment from caster trail (front axle only).
    if (alignMoment != 0.f) {
        (void)world_->ApplyTorque(chassis_, frame.up * alignMoment);
    }

    // Differential split dynamics: bias vs tire-reaction difference, with the
    // damper bounding the split under saturated spin-up. Steps AFTER the tire
    // step so the reaction difference is the one just resolved; the updated
    // delta feeds the next substep's commanded spins.
    {
        Differential::Input din;
        din.axleDrive = rearAxleDrive_;
        din.wheelRadius = params_.wheelRadius;
        din.dt = dt;
        din.fxTorqueDiff = (rearFxL - rearFxR) * params_.wheelRadius;
        din.wheelInertia = params_.rearTire.wheelInertia;
        diff_.Step(din);
    }

    // Driveline load reflected to the crank for the next engine step.
    drivelineLoad_ = clutchOpen ? 0.f : ((reverse ? -rearFx : rearFx) + rearBrake) * params_.wheelRadius / totalRatioNow;

    // Runoff drag: grass / gravel bleed speed hard.
    if ((grassWheels > 0 || gravelWheels > 0) && frame.speed > 0.3f) {
        float dragAccel = 0.f;
        dragAccel += (0.8f + 0.10f * frame.speed) * static_cast<float>(grassWheels) * 0.25f;
        dragAccel += (1.6f + 0.16f * frame.speed) * static_cast<float>(gravelWheels) * 0.25f;
        (void)world_->ApplyForce(chassis_, Normalize(frame.velocity) * (-dragAccel * params_.mass),
                                 frame.chassis.position);
    }

    // --- 7. ESC actuators ---------------------------------------------------
    if (assists_.StateRef().escStrength > 0.f) {
        (void)world_->ApplyTorque(chassis_, aid.yawTorque);
        (void)world_->ApplyForce(chassis_, aid.lateralForce, frame.chassis.position);
    }

    // --- Collect state ------------------------------------------------------
    state_.transform = frame.chassis;
    state_.velocity = frame.velocity;
    state_.angularVelocity = frame.angularVelocity;
    state_.speed = frame.speed;
    state_.speedKmh = frame.speed * 3.6f;
    state_.forwardSpeed = frame.forwardSpeed;
    state_.rpm = engine_.StateRef().rpm;
    state_.gear = gearbox_.StateRef().gear;
    state_.throttle = ctrl.throttle;
    state_.brake = ctrl.brake;
    state_.steerAngleDeg = aid.steer * kRadToDeg;
    state_.ersCharge = ers_.StateRef().charge;
    state_.ersDeploying = ers_.StateRef().deploying;
    state_.ersPowerW = ers_.StateRef().power;
    state_.frontDownforce = aero_.StateRef().frontDownforce;
    state_.rearDownforce = aero_.StateRef().rearDownforce;
    state_.dragForce = aero_.StateRef().dragForce;
    state_.wheelSpin = wheelSpinAngle_;
    wheelSpinAngle_ += (frame.forwardSpeed / params_.wheelRadius) * dt;
}

void Vehicle::ProcessContacts(const std::vector<ContactEvent>& contacts, float dt) {
    for (const ContactEvent& event : contacts) {
        if (event.bodyA == chassis_ || event.bodyB == chassis_) {
            UpdateDamageFromContact(event, dt);
        }
    }
}

void Vehicle::UpdateDamageFromContact(const ContactEvent& event, float dt) {
    if (!world_ || !params_.damageEnabled) return;
    const Transform transform = world_->GetTransform(chassis_).value_or(Transform{});

    // Map the world contact point into chassis-local space and pick the part
    // whose region contains it. Local axes: +X left, +Y up, +Z forward.
    const Vec3 local = RotateInv(transform.rotation, event.worldPoint - transform.position);

    // Closing-speed damage. Crash energy scales with v^2; scrapes stay harmless.
    const float speed01 = Clampf(event.impactSpeed / 40.f, 0.f, 1.5f);
    if (speed01 < 0.05f) return;

    const bool wallHit = SurfaceFromTag(event.userDataA) == SurfaceType::Wall ||
                         SurfaceFromTag(event.userDataB) == SurfaceType::Wall;

    // Part tag takes precedence: the tag belongs to THIS car's body (the
    // contact's other side is a wall / ground / other car). Fall back to the
    // coordinate regions when the backend reports no tag (nudge single box)
    // or the hit landed on the untagged main chassis box.
    CarPart part;
    const int selfPart = (event.bodyA == chassis_) ? event.partA : event.partB;
    if (selfPart >= 0 && selfPart < static_cast<int>(CarPart::Count)) {
        part = static_cast<CarPart>(selfPart);
    } else {
        if (local.z > 1.1f) part = CarPart::FrontWing;
        else if (local.z < -1.15f) part = CarPart::RearWing;
        else if (std::fabs(local.x) > 0.52f) part = CarPart::Sidepods;
        else part = CarPart::Floor;
    }

    const float damage = (dt * 240.f) * speed01 * speed01 * (wallHit ? 0.70f : 0.55f);
    aero_.ApplyDamage(part, damage);

    // Side impacts may also clip the floor edge.
    if (part == CarPart::Sidepods && speed01 > 0.35f) {
        aero_.ApplyDamage(CarPart::Floor, damage * 0.3f);
    }
}

void Vehicle::Render(IRenderer& renderer, const Color& tint, CarPresentation view) const {
    if (!world_ || chassis_ == kInvalidBody) return;
    const Transform transform = world_->GetTransform(chassis_).value_or(Transform{});
    RenderPose(renderer, transform, state_, params_, tint, view);
}

void Vehicle::RenderPose(IRenderer& renderer, const Transform& transform,
                         const VehicleState& state, const VehicleParams& params,
                         const Color& tint, CarPresentation view) {
    CarDrawInput input;
    input.chassis = transform;
    // 模型的「地面平面」= 轮胎接地面，离底盘原点 = 静态悬挂长度 + 物理轮半径。
    input.bodyDrop = kStaticSuspension + params.wheelRadius;
    input.wheelRadius = params.wheelRadius;
    input.steerRad = state.steerAngleDeg * kDegToRad;
    input.spinRad = state.wheelSpin;
    if (view.flap < 0.f) view.Advance(state.drsActive || state.wingMode == WingMode::XMode,0.f);
    input.view = view;
    input.gear = state.gear;
    input.rpm = state.rpm;
    for (size_t i = 0; i < state.wheels.size(); ++i) {
        const WheelState& wheel = state.wheels[i];
        // 腾空时把轮子挂在静态行程上，避免解算出来的 0 长度把轮子塞进车里。
        if (wheel.grounded) input.contactNormal[i] = wheel.contactNormal;
        input.suspensionLength[i] = wheel.grounded ? wheel.suspensionLength : kStaticSuspension;
        if (wheel.grounded && (!input.shadowGrounded || wheel.contactPoint.y < input.shadowGroundY)) {
            input.shadowGroundY = wheel.contactPoint.y;
            input.shadowGrounded = true;
        }
    }

    // 外观跟着**车本身**走，不跟全局赛季走：2026 规则的车装了主动空力（X/Z
    // 模式），2025 没有。于是设置里换 SEASON 预设，车壳同时换掉，不需要第二条
    // 开关，也不会出现"2026 物理配 2025 壳"这种对不上的组合。
    const CarAppearance appearance =
        HasCapability(params.capabilities, VehicleCapability::ActiveAero)
            ? CarAppearance::F1_2026
            : CarAppearance::F1_2025;
    if (!DrawCarVisual(renderer, appearance, input, tint)) {
        DrawBuiltInCar(renderer, input, tint);
    }
}

}  // namespace apex
