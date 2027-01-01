#pragma once

namespace apex::wheel {
// Wire order and model anchors are fixed. With +Z forward and +Y up,
// Cross(up, forward) is +X, the driver's left.
inline constexpr int kFrontMinusX = 0, kFrontPlusX = 1, kRearMinusX = 2, kRearPlusX = 3;
inline constexpr float kSideSign[] = {-1.f, 1.f, -1.f, 1.f};
static_assert(kSideSign[kFrontPlusX] > 0 && kSideSign[kRearPlusX] > 0 &&
              kSideSign[kFrontMinusX] < 0 && kSideSign[kRearMinusX] < 0);
}
