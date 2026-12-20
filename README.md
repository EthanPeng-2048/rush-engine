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
