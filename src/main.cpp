#include <QCoreApplication>
#include <QCommandLineParser>
#include <QImage>
#include <QtCore>

#include <iostream>
#include "utils/ini_utils.h"
#include "utils/sceneparser.h"
#include "raytracer/raytracer.h"
#include "raytracer/raytracescene.h"

int main(int argc, char *argv[])
{
    QCoreApplication a(argc, argv);

    // Get the command line parser
    QCommandLineParser parser;
    parser.addHelpOption();

    // add positiional argument => for config file ...
    parser.addPositionalArgument("config", "Path of the config file.");
    parser.process(a);

    // Get positional cmd args; need at least 1
    auto positionalArgs = parser.positionalArguments();
    if (positionalArgs.size() != 1) {
        std::cerr << "Not enough arguments. Please provide a path to a config file (.ini) as a command-line argument." << std::endl;
        a.exit(1);
        return 1;
    }

    // init a QSettings with the ini file
    QSettings settings( positionalArgs[0], QSettings::IniFormat );

    // Get the input scene file and the output image file.
    QString iScenePath = settings.value("IO/scene").toString();
    QString oImagePath = settings.value("IO/output").toString();


    // The RenderData ... (need to remember what this is)
    // contains all the data needed to render a scene
    RenderData metaData;

    // I guess if you parse and write into metaData which is all the data we
    // need to render scene
    bool success = SceneParser::parse(iScenePath.toStdString(), metaData);

    // If it wasn't successful, we ain't parse scene proper
    if (!success) {
        std::cerr << "Error loading scene: \"" << iScenePath.toStdString() << "\"" << std::endl;
        a.exit(1);
        return 1;
    }

    // Raytracing-relevant code starts here

    // Get canvas width and height
    int width = settings.value("Canvas/width").toInt();
    int height = settings.value("Canvas/height").toInt();


    // Extracting data pointer from Qt's image API
    // Guessing, you make an image and then flatten the list for accessing into each pixel  yuno...
    QImage image = QImage(width, height, QImage::Format_RGBX8888);
    image.fill(Qt::black);

    // Note this is a ptr to an rgba type, so essentially it's just an array.
    RGBA *data = reinterpret_cast<RGBA *>(image.bits());

    // Setting up the raytracer
    // RayTracer config stuff, features I guess
    RayTracer::Config rtConfig{};
    rtConfig.enableShadow        = settings.value("Feature/shadows").toBool();
    rtConfig.enableReflection    = settings.value("Feature/reflect").toBool();
    rtConfig.enableRefraction    = settings.value("Feature/refract").toBool();

    // Enabling different settings
    rtConfig.enableTextureMap = settings.value("Feature/texture").toBool();

    if (rtConfig.enableTextureMap)
        rtConfig.textureFilterType = IniUtils::textureFilterTypeFromString(settings.value("Feature/texture-filter").toString());

    rtConfig.enableParallelism   = settings.value("Feature/parallel").toBool();

    rtConfig.enableSuperSample   = settings.value("Feature/super-sample").toBool();
    if (settings.contains("Settings/samples-per-pixel"))
        rtConfig.samplesPerPixel = settings.value("Settings/samples-per-pixel").toInt();
    if (settings.contains("Settings/super-sampler-pattern"))
        rtConfig.superSamplerPattern = IniUtils::superSamplerPatternFromString(settings.value("Settings/super-sampler-pattern").toString());

    rtConfig.enableAcceleration  = settings.value("Feature/acceleration").toBool();
    rtConfig.enableDepthOfField  = settings.value("Feature/depthoffield").toBool();
    rtConfig.maxRecursiveDepth   = settings.value("Settings/maximum-recursive-depth").toInt();
    rtConfig.onlyRenderNormals   = settings.value("Settings/only-render-normals").toBool();

    rtConfig.enableMipMapping = settings.value("Feature/mipmapping").toBool();

    rtConfig.mipDebugColors = settings.value("Feature/mip-debug-colors").toBool();

    rtConfig.fullRayDifferentials = settings.value("Feature/full-ray-differentials", true).toBool();

    bool gaussianPrefilter = settings.value("Settings/mip-prefilter").toString() == "gaussian";

    if (rtConfig.textureFilterType == TextureFilterType::Trilinear && !rtConfig.enableMipMapping) {
        std::cerr << "Error: Trilinear filtering requires mip-mapping." << std::endl;
        a.exit(1);
        return 1;
    }

    // Now make your raytracer with said settings
    RayTracer raytracer{ rtConfig };

    // Make your RayTracerScene with metaData which is the RenderData
    // contains all the data needed to render a scene
    // constructed from parsing the scene data.
    // width and height here is the canvas's width and height.
    RayTraceScene rtScene{ width, height, rtConfig.enableMipMapping, gaussianPrefilter, metaData };



    // Note that we're passing `data` as a pointer (to its first element)
    // Recall from Lab 1 that you can access its elements like this: `data[i]`
    // data in this case is your canvas, your image canvas. 
    // The place where you're gonna render
    raytracer.render(data, rtScene);

    // Saving the image
    // Save image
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
