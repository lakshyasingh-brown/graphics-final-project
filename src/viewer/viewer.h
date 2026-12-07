#pragma once

// Live view: a window that re-renders with OptixRenderer every tick and shows the result.

// Input, ticking and the Camera class are Project 5's (Realtime + camera/camera.h):
//   WASD = move, Space / Ctrl = up / down, left-drag = look around,
//   P = print the camera, Esc = quit,
//   Enter = play / stop the camera path.

#include <QElapsedTimer>
#include <QImage>
#include <QRasterWindow>

#include <memory>
#include <unordered_map>

#include <glm/glm.hpp>

#include "camera/camera.h"
#include "camera/camerapath.h"
#include "optix/optixrenderer.h"
#include "scene/scenedata.h"

class Viewer : public QRasterWindow
{
public:
    // The renderer must outlive the window. The starting view comes from the scene file's camera.
    Viewer(OptixRenderer& renderer, const SceneCameraData& sceneCamera, int width, int height);

    // Path that Enter plays back
    void setCameraPath(const CameraPath& path) { m_path = path; }

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void timerEvent(QTimerEvent* event) override;

    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;

private:
    // Send m_camera's position / look / up to the renderer (restarts accumulation)
    void pushCamera();
    // One frame: render on the GPU, copy into m_image
    void renderFrame();

    OptixRenderer& m_renderer;
    QImage         m_image;

    // Project 5's camera. Only its position / look / up are used: the view and projection
    // matrices it also keeps are for OpenGL and the ray tracer never reads them.
    std::unique_ptr<Camera> m_camera;
    bool m_cameraDirty = true;

    // Camera path playback: while playing, the path drives the view instead of m_camera
    CameraPath m_path;
    bool       m_playing  = false;
    float      m_playTime = 0.f;   // seconds since playback started

    // Ticking (Project 5)
    int           m_timer = 0;
    QElapsedTimer m_elapsedTimer;
    QElapsedTimer m_fpsTimer;
    int           m_framesSinceFps = 0;

    // Input (Project 5)
    bool m_mouseDown = false;
    glm::vec2 m_prev_mouse_pos{0.f};
    std::unordered_map<Qt::Key, bool> m_keyMap;

    static constexpr float MOVE_SPEED        = 5.f;     // world units per second
    static constexpr float MOUSE_SENSITIVITY = 0.005f;  // radians per pixel
};
