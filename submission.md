## Project 6: Final Project Gear Up

The project handout can be found [here](https://cs1230.graphics/projects/final/gear-up).

### Overview

A GPU port of my Project 2 ray tracer, written with NVIDIA OptiX 9.1 and CUDA 13.3. It reads the same scene files and `.ini` configs as Project 2 and supports Phong lighting (point, directional and spot lights), shadows, recursive reflections, texture mapping and supersampling. It renders either exact analytic shapes or Project 5's tessellated triangle meshes and has a live window (`--live`) with movement and camera-path playback.

### Test Cases

Hardware: NVIDIA GeForce RTX 5080 Laptop GPU. The CPU ray tracer is my Project 2 with multithreading and BVH acceleration on. All renders are in `student_outputs/tests/`. The configs for tests 2 and 3 are in `template_inis/tests/` (`performance/` and `geometry/`).

All images in tests 1 and 3 use 16 samples per pixel (Halton). The timings in test 2 use 1 sample per pixel.

#### 1. GPU output vs the Project 2 CPU ray tracer

Each test renders the same `.ini` with both ray tracers.

**Conclusion:** the images match. The only thing I found that may be visible is slightly softer edges inside textures which is probably from the GPU's hardware texture filtering.

**General cases**

| Test | CPU (Project 2) | GPU (OptiX) |
| --- | --- | --- |
| Unit sphere | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_sphere.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_sphere.png) |
| Unit cube | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_cube.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_cube.png) |
| Unit cylinder | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_cylinder.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_cylinder.png) |
| Unit cone | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_cone.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_cone.png) |
| Scene-graph transforms | ![](student_outputs/tests/cpu_compare/cpu/intersect_parse_matrix.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_parse_matrix.png) |
| Full Phong model | ![](student_outputs/tests/cpu_compare/cpu/illuminate_phong_total.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_phong_total.png) |
| Directional light | ![](student_outputs/tests/cpu_compare/cpu/illuminate_directional_light_1.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_directional_light_1.png) |
| Point light + attenuation | ![](student_outputs/tests/cpu_compare/cpu/illuminate_point_light_1.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_point_light_1.png) |
| Spot light | ![](student_outputs/tests/cpu_compare/cpu/illuminate_spot_light_1.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_spot_light_1.png) |
| Shadows | ![](student_outputs/tests/cpu_compare/cpu/illuminate_simple_shadow.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_simple_shadow.png) |
| Shadows from several lights | ![](student_outputs/tests/cpu_compare/cpu/illuminate_shadow_test.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_shadow_test.png) |
| Reflections | ![](student_outputs/tests/cpu_compare/cpu/illuminate_reflections_basic.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_reflections_basic.png) |
| Texture: sphere | ![](student_outputs/tests/cpu_compare/cpu/illuminate_texture_sphere.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_texture_sphere.png) |
| Texture: cube | ![](student_outputs/tests/cpu_compare/cpu/illuminate_texture_cube.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_texture_cube.png) |
| Texture: cylinder | ![](student_outputs/tests/cpu_compare/cpu/illuminate_texture_cyl.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_texture_cyl.png) |
| Texture: cone | ![](student_outputs/tests/cpu_compare/cpu/illuminate_texture_cone.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_texture_cone.png) |

**Edge cases**

| Test | CPU (Project 2) | GPU (OptiX) |
| --- | --- | --- |
| Camera inside a sphere (back faces) | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_sphere_inside.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_sphere_inside.png) |
| Looking down at the cone apex | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_cone_top.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_cone_top.png) |
| Cone base seen edge-on | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_cone_cap.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_cone_cap.png) |
| Cylinder from below (cap only) | ![](student_outputs/tests/cpu_compare/cpu/intersect_unit_cylinder_bottom.png) | ![](student_outputs/tests/cpu_compare/gpu/intersect_unit_cylinder_bottom.png) |
| Spot light penumbra edge | ![](student_outputs/tests/cpu_compare/cpu/illuminate_spot_light_2.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_spot_light_2.png) |
| Light between objects | ![](student_outputs/tests/cpu_compare/cpu/illuminate_shadow_special_case.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_shadow_special_case.png) |
| Deep reflections (depth 4) | ![](student_outputs/tests/cpu_compare/cpu/illuminate_reflections_complex.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_reflections_complex.png) |
| Texture blend and repeat | ![](student_outputs/tests/cpu_compare/cpu/illuminate_texture_sphere2.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_texture_sphere2.png) |
| Texture repeat on caps | ![](student_outputs/tests/cpu_compare/cpu/illuminate_texture_cyl2.png) | ![](student_outputs/tests/cpu_compare/gpu/illuminate_texture_cyl2.png) |

#### 2. Performance: GPU vs CPU

Both ray tracers print the same timing checkpoints:

- **Setup** = preparing to render. GPU: creating the `OptixRenderer` (CUDA/OptiX start-up, loading the compiled programs, uploading the scene, building the acceleration structure). CPU: creating the `RayTraceScene` (building the BVH, loading textures).
- **1st / 2nd frame** = one full render, rendered twice. The GPU's first frame carries about 1 ms of one-time launch overhead, so the second frame is the real per-frame cost. The CPU's two frames are about the same.
- **Frame speedup** = CPU 2nd frame ÷ GPU 2nd frame.
- **Whole program** = time from start to exit, including scene parsing and saving the PNG.

**Conclusion:** per frame, the GPU is about 30–170x faster. But each GPU run spends about 0.17 s starting CUDA and OptiX, so for a single normal-sized image the CPU program finishes first. The GPU wins overall only for very large work (4K, millions of shapes) or when rendering many frames, as in the live viewer.

**Scene complexity** (1024x768, shadows on):

| Scene | Shapes | Setup GPU / CPU (ms) | 1st frame GPU / CPU (ms) | 2nd frame GPU / CPU (ms) | Frame speedup | Whole program GPU / CPU (ms) |
| --- | --- | --- | --- | --- | --- | --- |
| recursive_sphere_2 | 7 | 191 / 0.03 | 0.89 / 7.20 | 0.16 / 6.38 | 40x | 449 / 209 |
| recursive_sphere_4 | 187 | 166 / 0.07 | 0.95 / 19.4 | 0.25 / 18.2 | 74x | 433 / 249 |
| recursive_sphere_6 | 4,687 | 179 / 1.28 | 0.76 / 40.6 | 0.36 / 33.2 | 91x | 462 / 292 |
| recursive_sphere_8 | 117,187 | 205 / 48.9 | 1.16 / 65.7 | 0.36 / 60.6 | 169x | 532 / 445 |
| recursive_sphere_10 | 2,929,687 | 1,201 / 1,272 | 2.28 / 93.7 | 0.61 / 90.6 | 150x | 2,898 / 3,037 |
| recursiveCubes4 (shadows + reflections) | 187 | 179 / 7.05 | 1.43 / 39.3 | 0.40 / 38.8 | 97x | 428 / 313 |
| primitive_salad_2 (shadows + reflections) | 1,250 | 160 / 0.44 | 1.58 / 112 | 0.76 / 111 | 146x | 474 / 472 |
| chess (shadows + reflections) | 411 | 160 / 0.15 | 1.17 / 40.2 | 0.30 / 33.4 | 112x | 419 / 287 |



**Resolution** (recursive_sphere_6, shadows on):

| Resolution | Setup GPU / CPU (ms) | 1st frame GPU / CPU (ms) | 2nd frame GPU / CPU (ms) | Frame speedup | Whole program GPU / CPU (ms) |
| --- | --- | --- | --- | --- | --- |
| 64x48 | 168 / 1.36 | 0.54 / 2.87 | 0.10 / 2.76 | 28x | 407 / 182 |
| 512x384 | 176 / 1.39 | 0.98 / 12.3 | 0.13 / 11.7 | 89x | 419 / 207 |
| 1024x768 | 165 / 1.24 | 1.82 / 32.4 | 0.29 / 31.9 | 112x | 451 / 294 |
| 1920x1080 | 173 / 1.41 | 1.87 / 65.3 | 0.71 / 62.6 | 88x | 483 / 374 |
| 3840x2160 | 162 / 1.44 | 5.31 / 238 | 1.95 / 237 | 122x | 706 / 951 |

- The GPU needs enough pixels to stay busy. Hence tiny images get only 28x, 512x384 and up get about 90–120x. At 4K the whole GPU program finishes first.

**Reflection depth** (reflections_complex, shadows on):

| Reflection depth | Setup GPU / CPU (ms) | 1st frame GPU / CPU (ms) | 2nd frame GPU / CPU (ms) | Frame speedup | Whole program GPU / CPU (ms) |
| --- | --- | --- | --- | --- | --- |
| 0 (no reflections) | 162 / 0.03 | 1.14 / 29.2 | 0.40 / 26.1 | 65x | 421 / 285 |
| 1 | 163 / 0.02 | 1.32 / 42.2 | 0.54 / 34.6 | 64x | 422 / 279 |
| 2 | 165 / 0.02 | 1.39 / 45.0 | 0.59 / 37.0 | 63x | 422 / 300 |
| 4 | 165 / 0.04 | 1.30 / 46.3 | 0.63 / 37.3 | 59x | 429 / 283 |
| 6 | 164 / 0.02 | 1.40 / 47.2 | 0.67 / 40.1 | 60x | 429 / 310 |

- The first reflection bounce costs the most and deeper levels add little.

**Shadows** (shadow_test)

| Shadows | Setup GPU / CPU (ms) | 1st frame GPU / CPU (ms) | 2nd frame GPU / CPU (ms) | Frame speedup | Whole program GPU / CPU (ms) |
| --- | --- | --- | --- | --- | --- |
| off | 174 / 0.03 | 0.59 / 10.4 | 0.17 / 10.2 | 60x | 426 / 208 |
| on | 176 / 0.02 | 1.13 / 37.8 | 0.79 / 32.3 | 41x | 423 / 271 |

- Shadows make frames about 3–5x slower on both as there is one extra ray per light per radiance ray.

#### 3. Exact analytic shapes vs tessellated triangles (GPU)

The same scene rendered with exact shapes and with triangle meshes at tessellation 3, 10 and 25, at 16 samples per pixel (Halton).

| Scene | Analytic | Triangles 3x3 | Triangles 10x10 | Triangles 25x25 |
| --- | --- | --- | --- | --- |
| Sphere | ![](student_outputs/tests/geometry/intersect_unit_sphere_analytic.png) | ![](student_outputs/tests/geometry/intersect_unit_sphere_tess_3x3.png) | ![](student_outputs/tests/geometry/intersect_unit_sphere_tess_10x10.png) | ![](student_outputs/tests/geometry/intersect_unit_sphere_tess_25x25.png) |
| Cone | ![](student_outputs/tests/geometry/intersect_unit_cone_analytic.png) | ![](student_outputs/tests/geometry/intersect_unit_cone_tess_3x3.png) | ![](student_outputs/tests/geometry/intersect_unit_cone_tess_10x10.png) | ![](student_outputs/tests/geometry/intersect_unit_cone_tess_25x25.png) |
| Cube | ![](student_outputs/tests/geometry/intersect_unit_cube_analytic.png) | ![](student_outputs/tests/geometry/intersect_unit_cube_tess_3x3.png) | ![](student_outputs/tests/geometry/intersect_unit_cube_tess_10x10.png) | ![](student_outputs/tests/geometry/intersect_unit_cube_tess_25x25.png) |

| Frame time (ms) | Analytic | 3x3 | 10x10 | 25x25 |
| --- | --- | --- | --- | --- |
| Sphere | 0.70 | 0.63 | 0.59 | 0.59 |
| Cone | 0.85 | 0.58 | 0.58 | 0.58 |
| Cube | 0.68 | 0.64 | 0.65 | 0.61 |

**Conclusion:** 

At 25x25 the meshes look the same as the exact shapes, and the cube is identical at every level. 

On single shapes both take about 0.6–0.7 ms a frame, with triangles slightly faster.

On a big scene triangles are faster, because the RTX hardware tests triangles directly.

| recursive_sphere_8, analytic (4.9 ms) | recursive_sphere_8, triangles 25x25 (3.2 ms) |
| --- | --- |
| ![](student_outputs/tests/geometry/recursive_sphere_8_analytic.png) | ![](student_outputs/tests/geometry/recursive_sphere_8_tess_25x25.png) |

Technically, there are always going to be differences between both of the approaches since trimeshes are coarse, which would cause shadow level differences at the very least.

#### 4. Camera paths (live viewer)

| Case | Scene | What it checks | Recording |
| --- | --- | --- | --- |
| `orbit_full` | primitive_salad_1 | Full circle around the scene (5 keyframes, 8 s): smooth. Ends where it started | https://github.com/user-attachments/assets/71a935c1-7d87-441e-a293-13e255c6edb1 |
| `uneven_times` | shadow_test (shadows + reflections) | Keyframes at 0, 0.5, 3 and 4 s: speed stays smooth where segments join | https://github.com/user-attachments/assets/430aab6d-4c92-4ed2-9e67-38bc3a118eaa |
| `flythrough_spheres` | recursive_sphere_8 (117,187 spheres) | We fly into the fractal, ending at a close-up to check how smooth the motion is and frame rate in a heavy scene | https://github.com/user-attachments/assets/f06e8660-6cef-4e1b-a0a3-0d5cb3bf47e6 |
| `straight_down` | shadow_test (shadows + reflections) | The `look` vector is always pointed at the origin and the `up` vector is constant | https://github.com/user-attachments/assets/92b550b3-c58e-4a56-86ea-0603c31ca4ae |
| `through_sphere` | unit_sphere | Camera flies through the sphere: outside, inside (back faces), then behind | https://github.com/user-attachments/assets/e0166ab4-309d-4fd2-9279-14fb168caf30 |

### Design Choices

- **OptiX pipeline:** Easiest framework to learn for ray tracing. Builds on CUDA. Also works on Nvidia GPUs which I have access to.
       We use one raygen program (with one thread per pixel), two ray types - radiance (primary, reflections) and shadows, each with its own miss and hit-group record.  Shadow rays use `TERMINATE_ON_FIRST_HIT` because we only care if 'anything' occludes the path to the light source.

- **Two-level acceleration structure:** one bottom-level structure per unit shape type (sphere, cube, cylinder, cone) and one top-level structure with one instance per scene shape, whose transform is the shape's CTM. Shapes share geometry, so memory grows with the instance count only, and OptiX moves rays into object space for free.

- **Analytic or triangle geometry (chosen at start-up):** custom primitives use the intersection program ported from Project 2 (`device/shapes.cuh`).
Triangles come from Project 5's tessellation. Both use the same closest-hit program, so lighting code is shared. The hit-group records are laid out as kind × ray type and selected by each instance's SBT offset.

- **Recursion depth:** One trace level is always kept for the deepest hit's shadow ray.

- **Shared host/device code:** `shared/math.cuh` and `shared/scenetypes.h` hold plain structs and `__host__ __device__` math, so lighting and camera code from Project 2 was ported almost line for line. glm stays on the CPU side only.

- **Textures:** each texture is uploaded once into a CUDA array and read through a texture object with hardware bilinear filtering and wrap addressing (for repeat).

- **Camera Paths interpolation:** I first tried linear interpolation but the movement was abrupt so I quickly moved onto Bezier splines as was recommended in the course Features list page. 

### Collaboration/References

- The OptiX host-side structure (`OptixRenderer`, `CUDABuffer`, SBT records) is adapted from Ingo Wald's [OptiX 7 course](https://github.com/ingowald/optix7course).

- I used Claude for debugging help and as a tutor, especially for explaining the Bezier curves paper among other OptiX related concepts. The only file edited/generated using Claude was CMakeLists.txt. Actual code wasn't generated but certain parts were explained using pseudocode to refer to in case I got stuck. I also asked Claude to make the tables in this submission file and quickly replicate the .ini files.

- Scene parsing, intersection, lighting, camera and supersampling math are ported from my CPU Ray tracer (Projects 2,3,4). Tessellation and the live-view camera from my Realtime Project 5.

- NVIDIA OptiX 9.1 SDK headers and programming guide.

### Known Bugs

None known

### Extra Credit

GPU Ray tracer - 100 points (base credit)

Camera Paths - 40 points (20 points of base credit + 20 points extra credit)
