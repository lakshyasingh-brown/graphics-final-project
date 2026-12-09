#include <QGuiApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QSettings>
#include <QCryptographicHash>
#include <QFile>
#include <QImageReader>
#include <QTextStream>

#include <chrono>
#include <cstring>
#include <iostream>
#include <vector>

#include "scene/sceneparser.h"
#include "optix/optixrenderer.h"
#include "viewer/viewer.h"

// CMake passes the path of the compiled programs.cu (OptiX IR) in this macro
#ifndef OPTIX_MODULE_FILE
#error "OPTIX_MODULE_FILE must be defined by CMake (path to the compiled programs.cu)"
#endif

// Timing checkpoints: checkpoint("label") prints the milliseconds since the previous checkpoint
static auto lastCheckpoint = std::chrono::steady_clock::now();
static void checkpoint(const char* label) {
    auto now = std::chrono::steady_clock::now();
    std::cout << "[time] " << label << ": " << std::chrono::duration<double, std::milli>(now - lastCheckpoint).count() << " ms" << std::endl;
    lastCheckpoint = now;
}

// Flow: read the .ini config -> parse the scene JSON -> render into a pixel buffer -> save as an image.
int main(int argc, char *argv[])
{
    // QGuiApplication: needed for the --live window; the offline path works the same with it
    QGuiApplication a(argc, argv);

    // ---- 1. Command line: expect exactly one argument, the path to a .ini config ----
    QCommandLineParser parser;
    parser.addHelpOption();                                                    // enables --help / -h
    parser.addPositionalArgument("config", "Path of the config file.");        // documents the argument for --help
    QCommandLineOption liveOption("live", "Open a window and render live (WASD + mouse) instead of saving a PNG.");
    parser.addOption(liveOption);
    QCommandLineOption tessellateOption("tessellate", "Render Project 5's triangle meshes instead of exact analytic shapes (overrides Settings/tessellate).");
    parser.addOption(tessellateOption);
    parser.process(a);                                                         // parses argv (exits on --help)

    auto positionalArgs = parser.positionalArguments();   // arguments that aren't flags
    if (positionalArgs.size() != 1) {
        std::cerr << "Not enough arguments. Please provide a path to a config file (.ini) as a command-line argument." << std::endl;
        return 1;
    }

    // ---- 2. Read the .ini config ----
    QSettings settings( positionalArgs[0], QSettings::IniFormat );
    QString iScenePath = settings.value("IO/scene").toString();    // input scene (.json)
    QString oImagePath = settings.value("IO/output").toString();   // output image (.png)

    // The .ini paths are relative to the repo root, but IDEs (Qt Creator) run the exe from the
    // build folder. If the scene isn't found from here, walk up from the .ini's folder to the
    // first folder it resolves from and work from there, so the output, camera path and any
    // texture paths in the scene resolve the same way.
    if (QDir::isRelativePath(iScenePath) && !QFileInfo::exists(iScenePath)) {
        QDir dir = QFileInfo(positionalArgs[0]).absoluteDir();
        do {
            if (QFileInfo::exists(dir.filePath(iScenePath))) {
                QDir::setCurrent(dir.absolutePath());
                std::cout << "Resolving .ini paths from " << dir.absolutePath().toStdString() << std::endl;
                break;
            }
        } while (dir.cdUp());
    }

    // ---- 3. Parse the scene file ----
    // SceneParser (from Project 2) reads the JSON scene graph and flattens it:
    // every primitive gets its CTM and every light its world-space position/direction
    // so RenderData is a flat list of shapes + lights + camera + global coefficients
    RenderData metaData;
    if (!SceneParser::parse(iScenePath.toStdString(), metaData)) {
        std::cerr << "Error loading scene: \"" << iScenePath.toStdString() << "\"" << std::endl;
        return 1;
    }
    std::cout << "Shapes: " << metaData.shapes.size() << std::endl;
    checkpoint("start + parse");

    // Output resolution, from the [Canvas] section
    const int width  = settings.value("Canvas/width").toInt();
    const int height = settings.value("Canvas/height").toInt();

    // ---- 4. Render ----
    // The frame buffer on the host side with one uchar4 (r, g, b, a bytes) per pixel, stored row by row
    // Pixel (row, col) is pixels[row * width + col].
    std::vector<uchar4> pixels(static_cast<size_t>(width) * height, make_uchar4(0, 0, 0, 255));

    // OptixRenderer throws std::runtime_error on any CUDA / OptiX failure
    try {
        // Geometry representation (Settings/tessellate): exact analytic shapes by default,
        // or Project 5's triangle meshes so the two modes can be compared
        OptixRenderer::GeometryOptions geometry;
        geometry.tessellate = parser.isSet(tessellateOption) || settings.value("Settings/tessellate", false).toBool();
        geometry.param1     = settings.value("Settings/tessellation-param1", geometry.param1).toInt();
        geometry.param2     = settings.value("Settings/tessellation-param2", geometry.param2).toInt();

        // Steps: CUDA + OptiX init, module, programs, pipeline, scene upload, BVH, SBT
        checkpoint("before setup");
        OptixRenderer renderer(OPTIX_MODULE_FILE, metaData, geometry);
        checkpoint("setup");

        // Feature toggles from the .ini (copied into LaunchParams by render())
        renderer.features.enableShadows     = settings.value("Feature/shadows").toBool();
        renderer.features.enableReflection  = settings.value("Feature/reflect").toBool();
        renderer.features.enableRefraction  = settings.value("Feature/refract").toBool();
        renderer.features.enableTextureMap  = settings.value("Feature/texture").toBool();
        renderer.features.maxRecursiveDepth = settings.value("Settings/maximum-recursive-depth", 4).toInt();
        renderer.features.onlyRenderNormals = settings.value("Settings/only-render-normals").toBool();
        renderer.features.marchSteps        = settings.value("Settings/march-steps", 256).toInt();

        // Area lights (soft shadows): still images default to Sam's full grid every frame;
        // live mode defaults to 1 random cell per frame and lets accumulation smooth it out
        renderer.features.areaLightSamples = settings.value("Settings/area-light-samples",
                                                            parser.isSet(liveOption) ? 1 : 0).toInt();

        // Supersampling: one sample per pixel unless Feature/super-sample is on
        if (settings.value("Feature/super-sample").toBool()) {
            renderer.features.samplesPerPixel = settings.value("Settings/samples-per-pixel", 1).toInt();

            const QString pattern = settings.value("Settings/super-sampler-pattern", "grid").toString();
            if      (pattern == "halton")     renderer.features.superSamplePattern = SUPERSAMPLE_HALTON;
            else if (pattern == "hammersley") renderer.features.superSamplePattern = SUPERSAMPLE_HAMMERSLEY;
            else                              renderer.features.superSamplePattern = SUPERSAMPLE_GRID;
        }

        // Live mode: the window keeps rendering until it is closed
        if (parser.isSet(liveOption)) {
            Viewer viewer(renderer, metaData.cameraData, width, height);

            // Camera paths (IO/camerapath in the .ini), played back with Enter
            const QString cameraPathFile = settings.value("IO/camerapath").toString();
            if (!cameraPathFile.isEmpty()) {
                CameraPath path;
                if (!path.load(cameraPathFile.toStdString())) {
                    std::cerr << "Error loading camera path: \"" << cameraPathFile.toStdString() << "\"" << std::endl;
                    return 1;
                }
                viewer.setCameraPath(path);
            }

            viewer.show();
            return a.exec();
        }

        // Steps: frame buffers, launch, sync, download
        renderer.resize(make_int2(width, height));

        // Video: IO/video = folder. Renders IO/camerapath at Settings/video-fps into numbered PNGs.
        //
        // Resumable: re-running the same .ini skips every frame that is already on disk and complete,
        // so a render that stopped (crash, power cut, Ctrl+C) carries on where it left off.
        //   - Each frame is written to frame_XXXX.png.part and renamed only once fully saved, so a
        //     frame that was being written when the render stopped is never mistaken for a finished one.
        //   - The folder keeps a fingerprint (render_fingerprint.txt) of everything that changes the
        //     pictures: the .ini's [Canvas]/[Feature]/[Settings], the scene file and the camera path.
        //     If they no longer match the frames already there, it stops instead of mixing old and new.
        //   - Settings/video-resume = false re-renders every frame (and overwrites the old ones).
        // Skipped frames still go through setCamera, so the camera is identical to an uninterrupted run.
        const QString videoDir = settings.value("IO/video").toString();
        if (!videoDir.isEmpty()) {
            const QString cameraPathFile = settings.value("IO/camerapath").toString();
            CameraPath path;
            if (!path.load(cameraPathFile.toStdString())) return 1;
            QDir().mkpath(videoDir);
            const int  fps    = settings.value("Settings/video-fps", 30).toInt();
            const bool resume = settings.value("Settings/video-resume", true).toBool();
            const int  lastFrame = static_cast<int>(path.duration() * fps);   // same frames as before: f <= duration * fps
            auto framePath = [&](int f) { return QString("%1/frame_%2.png").arg(videoDir).arg(f, 4, 10, QChar('0')); };

            // ---- Fingerprint of everything that changes the pictures ----
            QCryptographicHash hash(QCryptographicHash::Sha1);
            QString summary;
            QStringList keys = settings.allKeys();
            keys.sort();
            for (const QString& key : keys) {
                if (key.startsWith("IO/")) continue;               // file locations, not picture settings
                if (key == "Settings/video-resume") continue;      // doesn't change the pictures
                const QString line = key + " = " + settings.value(key).toString() + "\n";
                hash.addData(line.toUtf8());
                summary += line;
            }
            for (const QString& file : {iScenePath, cameraPathFile}) {
                QFile in(file);
                if (in.open(QIODevice::ReadOnly)) hash.addData(in.readAll());
                summary += "file " + QFileInfo(file).absoluteFilePath() + "\n";
            }
            const QString fingerprint = QString::fromLatin1(hash.result().toHex());
            const QString fingerprintFile = videoDir + "/render_fingerprint.txt";

            // Frames already in the folder, and the fingerprint they were rendered with
            const int existing = QDir(videoDir).entryList({"frame_*.png"}, QDir::Files).size();
            QString previous;
            {
                QFile in(fingerprintFile);
                if (in.open(QIODevice::ReadOnly | QIODevice::Text)) previous = QString::fromUtf8(in.readLine()).trimmed();
            }
            if (resume && existing > 0 && previous != fingerprint) {
                std::cerr << "\n" << videoDir.toStdString() << " already has " << existing << " frame(s) that were rendered "
                          << (previous.isEmpty() ? "without a fingerprint (older run)" : "with different settings, scene or camera path")
                          << ".\nNot resuming, so old and new frames don't get mixed. Either:\n"
                          << "  - empty that folder (or point IO/video at a new one), or\n"
                          << "  - set Settings/video-resume = false to re-render and overwrite every frame.\n";
                return 1;
            }
            {
                QFile out(fingerprintFile);
                if (out.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
                    QTextStream ts(&out);
                    ts << fingerprint << "\n" << summary;
                }
            }

            // A frame counts as done if it is a PNG of the right size that ends with its IEND chunk
            // (a file cut short anywhere, e.g. by a crash or a full disk, is missing it)
            auto frameDone = [&](int f) {
                QFile file(framePath(f));
                if (!file.open(QIODevice::ReadOnly) || file.size() < 64) return false;
                file.seek(file.size() - 12);
                if (!file.read(12).contains("IEND")) return false;
                file.close();
                QImageReader reader(framePath(f));
                return reader.canRead() && reader.size() == QSize(width, height);
            };

            int skipped = 0, rendered = 0;
            const auto start = std::chrono::steady_clock::now();
            QImage frame(width, height, QImage::Format_RGBX8888);
            for (int f = 0; f <= lastFrame; ++f) {
                const CameraKeyframe k = path.evaluate(f / float(fps));
                CameraView view;
                view.from = make_float3(k.from.x, k.from.y, k.from.z);
                view.at   = make_float3(k.at.x, k.at.y, k.at.z);
                view.up   = make_float3(k.up.x, k.up.y, k.up.z);
                renderer.setCamera(view, f > 0);   // also for skipped frames: keeps the up-vector continuity

                if (resume && frameDone(f)) { ++skipped; continue; }

                renderer.render();
                renderer.downloadPixels(reinterpret_cast<uint32_t*>(frame.bits()));

                // Write to a temporary name, then rename: a frame on disk is always a complete one
                const QString finalName = framePath(f);
                const QString partName  = finalName + ".part";
                if (!frame.save(partName, "PNG")) {
                    std::cerr << "\nError: failed to write " << partName.toStdString() << std::endl;
                    return 1;
                }
                QFile::remove(finalName);
                if (!QFile::rename(partName, finalName)) {
                    std::cerr << "\nError: failed to rename " << partName.toStdString() << std::endl;
                    return 1;
                }
                ++rendered;

                const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
                const int remaining = lastFrame - f;
                const double eta = remaining * elapsed / rendered;
                std::cout << "\rframe " << f << " / " << lastFrame
                          << "  (" << skipped << " already done, " << rendered << " rendered this run, ~"
                          << static_cast<int>(eta / 60) << " min left)   " << std::flush;
            }
            std::cout << "\n" << (lastFrame + 1) << " frames complete in " << videoDir.toStdString()
                      << " (" << skipped << " were already done, " << rendered << " rendered this run)" << std::endl;
            return 0;
        }

        // render() waits for the GPU (CUDA_SYNC_CHECK), so each checkpoint is a full frame.
        // The second frame skips the one-time cost of the first launch.
        checkpoint("before render");
        renderer.render();
        checkpoint("first frame");
        renderer.render();
        checkpoint("second frame");
        renderer.render();
        checkpoint("third frame");

        // finalColorBuffer holds one packed rgba8 per pixel, same bytes as uchar4
        renderer.downloadPixels(reinterpret_cast<uint32_t*>(pixels.data()));
    }
    catch (const std::exception& e) {
        std::cerr << "Render failed: " << e.what() << std::endl;
        return 1;
    }

    // ---- 5. Save the image ----
    QImage image(width, height, QImage::Format_RGBX8888);
    for (int row = 0; row < height; ++row)
        std::memcpy(image.scanLine(row), pixels.data() + static_cast<size_t>(row) * width, width * sizeof(uchar4));

    // Create the output folder if it doesn't exist
    QDir().mkpath(QFileInfo(oImagePath).absolutePath());

    // save() picks the format from the file extension, else force PNG
    if (image.save(oImagePath) || image.save(oImagePath, "PNG")) {
        checkpoint("save");
        std::cout << "Saved rendered image to \"" << oImagePath.toStdString() << "\"" << std::endl;
    } else {
        std::cerr << "Error: failed to save image to \"" << oImagePath.toStdString() << "\"" << std::endl;
        return 1;
    }

    return 0;
}
