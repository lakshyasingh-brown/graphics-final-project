# Project 7: Final Project

## How to use

### Requirements
- Windows with an NVIDIA RTX GPU (OptiX 9), CUDA Toolkit, Qt 6 (Core, Gui), CMake ≥ 3.27
- Set the `OptiX_INSTALL_DIR` environment variable to your OptiX SDK
  (e.g. `C:/ProgramData/NVIDIA Corporation/OptiX SDK 9.1.0`), then build with CMake / Qt Creator.

### Running
    GPU_RayTracer.exe <config.ini> [--live] [--tessellate]

- **No flags:** renders the scene once and saves a PNG to `IO/output`.
- **`--live`:** opens a window for interactive rendering.
- **`--tessellate`:** uses triangle meshes instead of exact analytic shapes for the basic primitives (fractals are always rendered as SDFs).
- **`IO/video`:** if set in the .ini, renders the camera path in `IO/camerapath` to numbered PNGs in that folder.

Paths in the .ini are relative to the repository root; the program finds them even when launched from the build folder.

### Live controls
| Key | Action |
|---|---|
| W / A / S / D | Move |
| Space / Ctrl | Up / down |
| Mouse drag | Look around |
| Enter | Play / stop the camera path (`IO/camerapath`) |
| P | Print the current view as a camera-path keyframe |
| Esc | Quit |

### Useful .ini settings
| Key | Meaning |
|---|---|
| `Canvas/width`, `Canvas/height` | Output resolution |
| `Feature/shadows`, `reflect`, `texture` | Toggle shadows, reflections, texture mapping |
| `Feature/super-sample` + `Settings/samples-per-pixel` | Anti-aliasing (e.g. 4) |
| `Settings/super-sampler-pattern` | `grid`, `halton` or `hammersley` |
| `Settings/march-steps` | Sphere-tracing step limit for the fractals (default 256) |
| `Settings/area-light-samples` | 0 = full area-light grid, N = N random samples per frame |
| `Settings/video-fps` | Frame rate for video renders |
| `Settings/video-resume` | `true` (default): a stopped video render resumes where it left off; `false`: re-render all frames |

### Scenes
Scene files are JSON (see `scenefiles/`). Besides `sphere`, `cube`, `cylinder` and `cone`, primitives can be:
- `"mandelbulb"` / `"mengersponge"`: SDF fractals filling the unit cube
- `"mesh"` with `"meshFile"`: an OBJ file, with optional `"textureFile"` (texture alpha cuts out leaves)

Groups can contain `"volumes"` (fog / cloud / smoke with `sigmaA`, `sigmaS`, `g` and a noise `density`),
and lights can be `point`, `directional`, `spot` or `area`.

The final scene is `template_inis/sdf/menger_bulb_ivy_fog.ini` (Mandelbulb inside an ivy-covered Menger sponge, in fog).

### Making the video
    ffmpeg -framerate 60 -i student_outputs/sdf/frames/frame_%04d.png -c:v libx264 -preset slow -crf 16 -pix_fmt yuv420p student_outputs/sdf/flythrough.mp4
