#include "viewer/viewer.h"

#include <QGuiApplication>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>

#include <iostream>

Viewer::Viewer(OptixRenderer& renderer, const SceneCameraData& sceneCamera, int width, int height)
    : m_renderer(renderer)
{
    m_camera = std::make_unique<Camera>(sceneCamera);

    // ---- From Project 5's Realtime constructor ----
    m_keyMap[Qt::Key_W]       = false;
    m_keyMap[Qt::Key_A]       = false;
    m_keyMap[Qt::Key_S]       = false;
    m_keyMap[Qt::Key_D]       = false;
    m_keyMap[Qt::Key_Control] = false;
    m_keyMap[Qt::Key_Space]   = false;

    setTitle("GPU Ray Tracer");
    resize(width, height);

    m_timer = startTimer(0);   // tick as fast as frames finish as render() itself is the pacing
    m_elapsedTimer.start();
    m_fpsTimer.start();
}

// ---------------------------------------------------------------------------------------------
// Rendering (new)
// ---------------------------------------------------------------------------------------------

void Viewer::pushCamera()
{
    const glm::vec3 pos = m_camera->getPosition();
    const glm::vec3 at  = pos + m_camera->getLook();
    const glm::vec3 up  = m_camera->getUp();

    CameraView view;
    view.from = make_float3(pos.x, pos.y, pos.z);
    view.at   = make_float3(at.x, at.y, at.z);
    view.up   = make_float3(up.x, up.y, up.z);
    m_renderer.setCamera(view);   // also resets frameID, so accumulation restarts
    m_cameraDirty = false; // flag for the camera moved, so the GPU needs the new view
}

void Viewer::renderFrame()
{
    if (m_image.isNull())
        return;   // no size yet

    if (m_cameraDirty)
        pushCamera();

    m_renderer.render();
    m_renderer.downloadPixels(reinterpret_cast<uint32_t*>(m_image.bits()));
}

void Viewer::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    if (!m_image.isNull())
        painter.drawImage(QRect(0, 0, width(), height()), m_image);
}

void Viewer::resizeEvent(QResizeEvent*)
{
    // Render at the window's logical size (not device pixels): fewer rays, and QPainter scales it up
    const int w = width(), h = height();
    if (w <= 0 || h <= 0)
        return;

    m_renderer.resize(make_int2(w, h));   // also resets frameID
    // RGBX8888 rows are w * 4 bytes with no padding, so the buffer matches finalColorBuffer exactly
    m_image = QImage(w, h, QImage::Format_RGBX8888);
    m_image.fill(Qt::black);
}

// ---------------------------------------------------------------------------------------------
// Tick: movement from Project 5's Realtime::timerEvent, then render (new)
// ---------------------------------------------------------------------------------------------

void Viewer::timerEvent(QTimerEvent*)
{
    int elapsedms   = m_elapsedTimer.elapsed();
    float deltaTime = elapsedms * 0.001f;
    m_elapsedTimer.restart();

    // ---- From Project 5 ----
    const glm::vec3 look = glm::normalize(m_camera->getLook());
    const glm::vec3 worldUp(0.f, 1.f, 0.f);
    const glm::vec3 right = glm::normalize(glm::cross(look, worldUp));

    glm::vec3 dir(0.f);
    if (m_keyMap[Qt::Key_W])       dir += look;
    if (m_keyMap[Qt::Key_S])       dir -= look;
    if (m_keyMap[Qt::Key_D])       dir += right;
    if (m_keyMap[Qt::Key_A])       dir -= right;
    if (m_keyMap[Qt::Key_Space])   dir += worldUp;
    if (m_keyMap[Qt::Key_Control]) dir -= worldUp;

    // Normalized so diagonals (W+D, W+D+Space, ...) also move at MOVE_SPEED.
    // Opposite keys (W+S) cancel to zero and don't move.
    if (glm::length(dir) > 1e-6f) {
        m_camera->translate(MOVE_SPEED * deltaTime * glm::normalize(dir));
        m_cameraDirty = true;
    }

    // ---- New: camera path playback ----
    // After the movement above, so the path's view wins while it plays
    if (m_playing) {
        // The first frame of a playback starts fresh and later ones continue the path's orientation
        const bool continuous = m_playTime > 0.f;
        m_playTime += deltaTime;
        const CameraKeyframe k = m_path.evaluate(m_playTime);

        CameraView view;
        view.from = make_float3(k.from.x, k.from.y, k.from.z);
        view.at   = make_float3(k.at.x, k.at.y, k.at.z);
        view.up   = make_float3(k.up.x, k.up.y, k.up.z);
        m_renderer.setCamera(view, continuous);
        m_cameraDirty = false;

        // Stop at the end and hold the last keyframe (it keeps accumulating until you move)
        if (m_playTime >= m_path.duration())
            m_playing = false;
    }

    // ---- New: render, repaint, frame rate ----
    // An exception escaping into Qt's event loop would abort, so stop cleanly instead
    try {
        renderFrame();
    } catch (const std::exception& e) {
        std::cerr << "Render failed: " << e.what() << std::endl;
        killTimer(m_timer);
        QGuiApplication::exit(1);
        return;
    }
    update();   // schedule paintEvent

    ++m_framesSinceFps;
    if (m_fpsTimer.elapsed() >= 500) {
        const double fps = m_framesSinceFps * 1000.0 / m_fpsTimer.restart();
        setTitle(QString("GPU Ray Tracer - %1 fps").arg(fps, 0, 'f', 1));
        m_framesSinceFps = 0;
    }
}

// ---------------------------------------------------------------------------------------------
// Input: Project 5's Realtime handlers (+ Esc / P, new)
// ---------------------------------------------------------------------------------------------

void Viewer::keyPressEvent(QKeyEvent *event) {
    if (event->key() == Qt::Key_Escape) {
        close();
        return;
    }
    if (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) {
        if (!m_path.empty()) {
            m_playing  = !m_playing;
            m_playTime = 0.f;
            if (!m_playing)
                m_cameraDirty = true;   // stopped early: go back to the free camera
        }
        return;
    }
    if (event->key() == Qt::Key_P) {
        // Print the current view, in the from / at / up form a camera-path keyframe uses
        const glm::vec3 p = m_camera->getPosition(), at = p + m_camera->getLook(), up = m_camera->getUp();
        std::cout << "from: [" << p.x << ", " << p.y << ", " << p.z << "]"
                  << "  at: [" << at.x << ", " << at.y << ", " << at.z << "]"
                  << "  up: [" << up.x << ", " << up.y << ", " << up.z << "]" << std::endl;
        return;
    }
    m_keyMap[Qt::Key(event->key())] = true;
}

void Viewer::keyReleaseEvent(QKeyEvent *event) {
    m_keyMap[Qt::Key(event->key())] = false;
}

void Viewer::mousePressEvent(QMouseEvent *event) {
    if (event->buttons().testFlag(Qt::LeftButton)) {
        m_mouseDown = true;
        m_prev_mouse_pos = glm::vec2(event->position().x(), event->position().y());
    }
}

void Viewer::mouseReleaseEvent(QMouseEvent *event) {
    if (!event->buttons().testFlag(Qt::LeftButton)) {
        m_mouseDown = false;
    }
}

void Viewer::mouseMoveEvent(QMouseEvent *event) {
    if (m_mouseDown) {
        int posX = event->position().x();
        int posY = event->position().y();
        int deltaX = posX - m_prev_mouse_pos.x;
        int deltaY = posY - m_prev_mouse_pos.y;
        m_prev_mouse_pos = glm::vec2(posX, posY);

        // Drag right turns right, drag down looks down
        const glm::vec3 worldUp(0.f, 1.f, 0.f);
        const glm::vec3 right = glm::normalize(glm::cross(m_camera->getLook(), worldUp));
        m_camera->rotate(worldUp, -MOUSE_SENSITIVITY * deltaX);
        m_camera->rotate(right,   -MOUSE_SENSITIVITY * deltaY);

        m_cameraDirty = true;
    }
}
