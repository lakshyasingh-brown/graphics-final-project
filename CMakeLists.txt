# I used Claude for managing the CMake file

cmake_minimum_required(VERSION 3.27)

project(GPU_RayTracer LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 75)
endif()

set(CMAKE_AUTOMOC OFF)

# ---- Dependencies ----------------------------------------------------------------

find_package(CUDAToolkit REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Core Gui)

set(OptiX_INSTALL_DIR "$ENV{OptiX_INSTALL_DIR}" CACHE PATH "Path to the OptiX SDK")
find_path(OptiX_INCLUDE optix.h PATHS "${OptiX_INSTALL_DIR}/include" NO_DEFAULT_PATH)
if(NOT OptiX_INCLUDE)
    message(FATAL_ERROR "optix.h not found. Set OptiX_INSTALL_DIR to your OptiX SDK (e.g. C:/ProgramData/NVIDIA Corporation/OptiX SDK 9.1.0).")
endif()

# ---- Device programs -> OptiX IR ---------------------------------------------------

add_library(optix_programs OBJECT
    src/device/programs.cu
    src/device/shapes.cuh
    src/device/sdf.cuh
    src/device/lighting.cuh
    src/device/camera.cuh
    src/device/sampling.cuh
)
set_target_properties(optix_programs PROPERTIES CUDA_OPTIX_COMPILATION ON)
target_include_directories(optix_programs PRIVATE ${OptiX_INCLUDE} src)
target_compile_options(optix_programs PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:--use_fast_math>
    $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:Debug>>:-lineinfo>
)

# ---- Host executable -----------------------------------------------------------------

add_executable(GPU_RayTracer
    src/main.cpp

    # OptiX host side
    src/optix/optixrenderer.h src/optix/optixrenderer.cpp
    src/optix/CUDABuffer.h
    src/optix/finalcolor.cu

    # Shared host/device types
    src/shared/LaunchParams.h
    src/shared/math.cuh
    src/shared/scenetypes.h

    # Scene loading (from Project 2) + conversion to the GPU structs
    src/scene/scenedata.h
    src/scene/scenefilereader.h src/scene/scenefilereader.cpp
    src/scene/sceneparser.h src/scene/sceneparser.cpp
    src/scene/sceneconvert.h src/scene/sceneconvert.cpp
    src/scene/objloader.h src/scene/objloader.cpp

    # Tessellation of the unit primitives (from Project 5)
    src/tessellation/shape.h src/tessellation/shape.cpp
    src/tessellation/Sphere.h src/tessellation/Sphere.cpp
    src/tessellation/Cube.h src/tessellation/Cube.cpp
    src/tessellation/Cylinder.h src/tessellation/Cylinder.cpp
    src/tessellation/Cone.h src/tessellation/Cone.cpp

    # Device helpers
    src/device/shapes.cuh
    src/device/sdf.cuh
    src/device/lighting.cuh
    src/device/camera.cuh
    src/device/sampling.cuh

    # Live view window (--live), with Project 5's camera
    src/viewer/viewer.h src/viewer/viewer.cpp
    src/camera/camera.h src/camera/camera.cpp
    src/camera/camerapath.h src/camera/camerapath.cpp
    src/device/volume.cuh


)
add_dependencies(GPU_RayTracer optix_programs)

target_include_directories(GPU_RayTracer PRIVATE src ${CMAKE_SOURCE_DIR} ${OptiX_INCLUDE})
target_compile_definitions(GPU_RayTracer PRIVATE
    GLM_FORCE_SWIZZLE
    NOMINMAX
    OPTIX_MODULE_FILE="$<TARGET_OBJECTS:optix_programs>"
)
target_link_libraries(GPU_RayTracer PRIVATE
    CUDA::cudart
    Qt6::Core
    Qt6::Gui
)
if(WIN32)
    target_link_libraries(GPU_RayTracer PRIVATE advapi32)
endif()

set_target_properties(GPU_RayTracer PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
