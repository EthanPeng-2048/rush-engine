# Rush Engine

Native async multithreaded game engine: rendering, physics, and a fully
asynchronous event-driven runtime. Used by [Apex Rush Online](https://github.com/EthanPeng-2048/Apex-Rush-Online).

## Layout

```
modules/          C++20 named modules: rush.engine.{core,physics,render,events,job,runtime}
src/              implementation (physics adapters, vehicle, config/map IO, jobs)
include/rush/     umbrella headers where needed (e.g. rush/rush.h)
third_party/      L1 flat siblings: exstl · kvrec · rush-physics-core
```

Layering (host repo docs: `../docs/architecture.md`):

- **L2** owns vehicle dynamics, `IPhysicsWorld` adapters, `rush::Result`, collision event bus, sim thread.
- **L1** is collision-only (and storage libs); no vehicle code sinks into physics forks.

## Build

Typical host builds use the parent presets (`release` / `debug` / `debug-tools` / `web`).
Standalone:

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
```

Requires C++23 (`std::expected`) and module scanning. [exstl](https://github.com/neuralnet-cpp-dev/exstl) is vendored under `third_party/exstl`.

## Physics backend

One backend: `RushPhysicsCore` (`rpc*` symbols), the `rush-physics-core` fork under
`third_party/`. qu3e and nudge were removed in v2.0.0 — neither can represent the
triangular-mesh road surface the game is built on, and keeping a second solver
alive meant every collision feature had to be written twice
(see `../docs/track-surface-rework.md` §4). `IPhysicsWorld` stays an interface
because the vehicle layer is tested against fakes, not because a second
implementation is planned.

Wheel contact is a **sphere probe query** (`IPhysicsWorld::ProbeWheel`), not a
rigid wheel body: a body there would give the same vertical degree of freedom two
force laws (spring + solver contact) and the seam impulses that come with them.

## License

See repository ownership; third-party licenses under each `third_party/*` tree.

## 材质、阴影与输入

`TextureData` 接收 RGBA8 漫反射和两个可选的同尺寸 RGBA8 数组。调用方在
`CreateTexture` 返回前保持三个指针有效。法线用 OpenGL 切线空间，ARM 的
RGB 分别为环境遮蔽、粗糙度和金属度。调用方最终只销毁一个纹理句柄。

```cpp
TextureData data{width, height, rgba, normalGL, arm};
auto surface = renderer.CreateTexture(data);
renderer.DrawMesh(mesh, transform, Color::White(), surface);
```

Raylib 根据世界坐标与 UV 导数重建切线基，使用 GGX 分布、Schlick 菲涅耳、
地图太阳和天空渐变反射。无 UV 的模型可使用 1×1 常量材质。地面通过
`unlit=true` 保留顶点色的漫反射，只增加局部法线变化、材质高光与阴影。
无纹理的网格使用顶点色、阴影与雾。软件后端只近似几何、布局和基础光照。

开启 `VideoConfig::shadows` 后，后端会保留本帧网格命令直到 `EndScene`。
请在该调用之后释放本帧使用的网格和纹理。相机和太阳各自按局部包围盒做
视锥剔除。太阳深度图覆盖相机前方 12 米处为中心的 64 米正方形，使用
3×3 PCF、接收面斜率校正、光空间网格对齐与边缘淡出。环境变量
`RUSH_SHADOW_SIZE` 支持 1024、1536（默认）、2048。深度缓冲不可用时
记录错误并使用调用方提交的接触影。关闭阴影可跳过深度通道。

`rush::engine::LatestMailbox<T>` 定义于 `rush/core/LatestMailbox.h`，适用于
一写一读且只关心最新状态的通道。生产者在 `publish` 回调内覆盖轴值并合并
事件位。消费者用 `consume(out)` 接收并清空待取值。返回 false 时 out 不变，
由消费者保留连续值、清除单次事件。不要在回调内阻塞或递归访问邮箱。
需要保留每次点击次数的场景应使用事件队列。
