cmake_minimum_required(VERSION 3.28)
project(rush-engine VERSION 0.1.0 LANGUAGES CXX C)

# C++23: exstl needs std::expected; public API is C++20 named modules.
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_SCAN_FOR_MODULES ON)

# --- Third-party (L1 flat siblings; no nested exSTL) --------------------------
# Order here only creates CMake targets; kvrec must see exstl::exstl already
# defined so it does not pull a second copy.
add_subdirectory(third_party/exstl)
add_subdirectory(third_party/kvrec)
add_subdirectory(third_party/rush-physics-core)

# raylib: host (Apex Rush) provides the target when embedding the engine.
set(RUSH_ENGINE_RAYLIB_TARGET "" CACHE STRING "Externally provided raylib target")

# --- Rush Engine --------------------------------------------------------------
# Public C++20 modules:
#   import rush.engine.core;      math, config, paths, Result
#   import rush.engine.physics;   IPhysicsWorld + rush-physics-core (the only backend)
#   import rush.engine.render;    IRenderer + raylib/null backends
#   import rush.engine.track;     TrackModel + 剖面求值 + 网格/碰撞构建器
add_library(rush-engine STATIC
    src/audio/audio_engine.cpp
    src/audio/audio_tables.cpp
    src/audio/dsp.cpp
    src/audio/engine_voice.cpp
    src/audio/turbo_voice.cpp
    src/audio/ers_voice.cpp
    src/audio/tyre_voice.cpp
    src/audio/wind_voice.cpp
    src/audio/gearbox_voice.cpp
    src/audio/event_voice.cpp
    src/audio/neighbor_voice.cpp
    src/audio/limiter.cpp
    src/audio/reverb.cpp
    src/core/config_impl.cpp
    src/core/map_io.cpp
    src/core/map_csv.cpp
    src/core/map_obj.cpp
    src/core/map_validate.cpp
    src/core/profile.cpp
    src/core/paths_impl.cpp
    src/core/version.cpp
    src/input/input_system.cpp
    src/job/job_impl.cpp
    src/physics/rpc_impl.cpp
    src/physics/vehicle_impl.cpp
    src/physics/ers_impl.cpp
    src/physics/collision_bus.cpp
    src/render/null_impl.cpp
    src/render/headless_impl.cpp
    src/render/car_visual.cpp
    src/render/texture_decode.cpp
    src/track/collision.cpp
    src/track/geometry.cpp
    src/track/mesh_chunker.cpp
    src/track/track_model.cpp
    src/lapsim/lapsim.cpp
    src/ui/ui_impl.cpp
    src/ui/hud.cpp
)
target_sources(rush-engine PUBLIC
    FILE_SET CXX_MODULES
    FILES
        modules/core.cppm
        modules/audio.cppm
        modules/physics.cppm
        modules/render.cppm
        modules/input.cppm
        modules/events.cppm
        modules/job.cppm
        modules/runtime.cppm
        modules/track.cppm
        modules/lapsim.cppm
        modules/ui.cppm
        modules/hud.cppm
)

add_library(rush::engine ALIAS rush-engine)

target_include_directories(rush-engine PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
# stb_image (decode-only) for embedded building textures; implementation
# lives in src/render/texture_decode.cpp.
target_include_directories(rush-engine PRIVATE third_party/stb_image)
target_link_libraries(rush-engine
    PUBLIC exstl::exstl rush-physics-core
    # kvrec is implementation-only (map_io/config_impl); keep it off the
    # public interface so game TUs cannot include <kvrec/...> by accident.
    PRIVATE kvrec::kvrec
)
target_compile_features(rush-engine PUBLIC cxx_std_23)

# raylib backend + input source are optional: only compile when the host
# provides raylib (native/web interactive builds).
if(RUSH_ENGINE_RAYLIB_TARGET)
    target_sources(rush-engine PRIVATE src/render/raylib_impl.cpp src/input/raylib_source.cpp)
    target_link_libraries(rush-engine PRIVATE ${RUSH_ENGINE_RAYLIB_TARGET})
endif()

if(WIN32)
    target_link_options(rush-engine PUBLIC "LINKER:/STACK:8388608")
endif()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    enable_testing()
endif()
