#include <QCommandLineParser>
#include <QImage>
#include <QtCore>

#include <iostream>
#include "geometry/sdf.h"
#include "utils/ini_utils.h"
#include "utils/sceneparser.h"
#include "raytracer/raytracer.h"
#include "raytracer/raytracescene.h"
#include <chrono>
#include <fstream>

int main(int argc, char *argv[])
{
    QCoreApplication a(argc, argv);

    QCommandLineParser parser;
    parser.addHelpOption();
    parser.addPositionalArgument("config", "Path of the config file.");
    parser.process(a);

    auto positionalArgs = parser.positionalArguments();
    if (positionalArgs.size() != 1) {
        std::cerr << "Not enough arguments. Please provide a path to a config file (.ini) as a command-line argument." << std::endl;
        a.exit(1);
        return 1;
    }

    QSettings settings( positionalArgs[0], QSettings::IniFormat );
    QString iScenePath = settings.value("IO/scene").toString();
    QString oImagePath = settings.value("IO/output").toString();


    RayTracer::Config rtConfig{};
    rtConfig.enableSphereTracing    = settings.value("Feature/spheretrace").toBool();
    rtConfig.efficientSphereTracing    = settings.value("Feature/efficienttrace").toBool();


    RenderData metaData;
    bool success = SceneParser::parse(iScenePath.toStdString(), metaData,rtConfig.enableSphereTracing, rtConfig.efficientSphereTracing);

    if (!success) {
        std::cerr << "Error loading scene: \"" << iScenePath.toStdString() << "\"" << std::endl;
        a.exit(1);
        return 1;
    }

    // Raytracing-relevant code starts here

    int width = settings.value("Canvas/width").toInt();
    int height = settings.value("Canvas/height").toInt();

    // Extracting data pointer from Qt's image API
    QImage image = QImage(width, height, QImage::Format_RGBX8888);
    image.fill(Qt::black);
    RGBA *data = reinterpret_cast<RGBA *>(image.bits());

    // Setting up the raytracer
    rtConfig.enableShadow        = settings.value("Feature/shadows").toBool();
    rtConfig.enableReflection    = settings.value("Feature/reflect").toBool();
    rtConfig.enableRefraction    = settings.value("Feature/refract").toBool();

    rtConfig.enableTextureMap = settings.value("Feature/texture").toBool();

    if (rtConfig.enableTextureMap)
        rtConfig.textureFilterType = IniUtils::textureFilterTypeFromString(settings.value("Feature/texture-filter").toString());

    rtConfig.enableParallelism   = settings.value("Feature/parallel").toBool();

    rtConfig.enableSuperSample   = settings.value("Feature/super-sample").toBool();
    if (settings.contains("Settings/samples-per-pixel"))
        rtConfig.samplesPerPixel = settings.value("Settings/samples-per-pixel").toInt();
    if (settings.contains("Settings/super-sampler-pattern"))
        rtConfig.superSamplerPattern = IniUtils::superSamplerPatternFromString(settings.value("Settings/super-sampler-pattern").toString());
    if (settings.contains("Feature/adaptive-sampling"))
        rtConfig.enableAdaptiveSampling = settings.value("Feature/adaptive-sampling").toBool();
    if (settings.contains("Feature/mip-debug-colors"))
        rtConfig.enableMipDebugColors = settings.value("Feature/mip-debug-colors").toBool();
    if (settings.contains("Settings/adaptive-threshold"))
        rtConfig.adaptiveSamplingThreshold = settings.value("Settings/adaptive-threshold").toFloat();

    rtConfig.enableAcceleration  = settings.value("Feature/acceleration").toBool();
    rtConfig.enableDepthOfField  = settings.value("Feature/depthoffield").toBool();
    rtConfig.maxRecursiveDepth   = settings.value("Settings/maximum-recursive-depth", 4).toInt();
    rtConfig.onlyRenderNormals   = settings.value("Settings/only-render-normals").toBool();

    rtConfig.enableMipMapping = settings.value("Feature/mipmapping").toBool();


    if (rtConfig.textureFilterType == TextureFilterType::Trilinear && !rtConfig.enableMipMapping) {
        std::cerr << "Error: Trilinear filtering requires mip-mapping." << std::endl;
        a.exit(1);
        return 1;
    }


    if(rtConfig.enableTextureMap){
        SceneParser::populateTextures(metaData, rtConfig.enableMipMapping);
    }


    RayTracer raytracer{ rtConfig };

    RayTraceScene rtScene{ width, height, metaData };

    if(rtConfig.enableAcceleration){
        rtScene.createAABB();
    }




    // Note that we're passing `data` as a pointer (to its first element)
    // Recall from Lab 1 that you can access its elements like this: `data[i]`
    auto start = std::chrono::steady_clock::now();
    raytracer.render(data, rtScene);
    auto end = std::chrono::steady_clock::now();

    double time = std::chrono::duration<double, std::milli>(end-start).count();
    std::cout << "Render time " << time << " ms" << std::endl;
    if(raytracer.getConfig().enableAdaptiveSampling)
        std::cout << "avg samples per pixel " << double(raytracer.m_totalSamples) / (width * height) << std::endl;

    if(raytracer.getConfig().enableSphereTracing){
        std::cout << "steps " << g_totalSteps.load() << " rays " << g_totalRays.load() << std::endl;
        std::cout << "average steps per sphere trace " << double(g_totalSteps/g_totalRays) << std::endl;
        std::cout << "hits: " << g_hits << " misses: " << g_misses << std::endl;
    }
    // Saving the image
    success = image.save(oImagePath);
    if (!success) {
        success = image.save(oImagePath, "PNG");
    }
    if (success) {
        std::cout << "Saved rendered image to \"" << oImagePath.toStdString() << "\"" << std::endl;
    } else {
        std::cerr << "Error: failed to save image to \"" << oImagePath.toStdString() << "\"" << std::endl;
    }

    a.exit();
    return 0;
}
