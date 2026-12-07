#include "camera/camerapath.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>

namespace
{
    glm::vec3 toVec3(const QJsonValue& v)
    {
        const QJsonArray a = v.toArray();
        return glm::vec3(a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble());
    }

    glm::vec3 interpolate(const glm::vec3& a, const glm::vec3& b, float u)
    {
        return a + u * (b - a);
    }

    // Inner control points c1[i], c2[i] for each segment i between points k[i] and k[i + 1],
    // with keyframe times t. Zero velocity at both ends.
    void controlPoints(const std::vector<glm::vec3>& k, const std::vector<float>& t,
                       std::vector<glm::vec3>& c1, std::vector<glm::vec3>& c2)
    {
        const size_t n = k.size() - 1;   // number of segments
        c1.assign(n, glm::vec3(0.f));
        c2.assign(n, glm::vec3(0.f));

        c1.front() = k.front();   // start at rest
        c2.back()  = k.back();    // stop at rest

        // Each inner keyframe i sets the outgoing control point c1[i] and the incoming one c2[i - 1]
        for (size_t i = 1; i < n; ++i)
        {
            // Ratio of the next segment's duration to the previous one's
            const float pr = (t[i + 1] - t[i]) / (t[i] - t[i - 1]);

            const glm::vec3 r = interpolate(k[i - 1], k[i], 1.f + pr);   // incoming direction, extended past k[i]
            const glm::vec3 m = interpolate(r, k[i + 1], 0.5f);          // tangent target: mean of in and out
            c1[i]     = interpolate(k[i], m, 1.f / 3.f);
            c2[i - 1] = interpolate(k[i], c1[i], -1.f / pr);             // mirrored through k[i], scaled so speed matches
        }
    }

    // Cubic with control points p0, p1, p2, p3 at u in [0, 1]
    glm::vec3 bezier(const glm::vec3& p0, const glm::vec3& p1, const glm::vec3& p2, const glm::vec3& p3, float u)
    {
        const glm::vec3 a = interpolate(p0, p1, u), b = interpolate(p1, p2, u), c = interpolate(p2, p3, u);
        const glm::vec3 d = interpolate(a, b, u),   e = interpolate(b, c, u);
        return interpolate(d, e, u);
    }
}

bool CameraPath::load(const std::string& filePath)
{
    m_keys.clear();
    m_segments.clear();

    QFile file(QString::fromStdString(filePath));
    if (!file.open(QIODevice::ReadOnly))
        return false;

    const QJsonArray keyframes = QJsonDocument::fromJson(file.readAll()).object()["keyframes"].toArray();
    for (const QJsonValue& value : keyframes)
    {
        const QJsonObject k = value.toObject();
        m_keys.push_back({static_cast<float>(k["t"].toDouble()),
                          toVec3(k["from"]), toVec3(k["at"]), toVec3(k["up"])});
    }

    std::stable_sort(m_keys.begin(), m_keys.end(),
                     [](const CameraKeyframe& a, const CameraKeyframe& b) { return a.t < b.t; });
    // Two keyframes at the same time would make a zero-length segment: keep the first
    m_keys.erase(std::unique(m_keys.begin(), m_keys.end(),
                             [](const CameraKeyframe& a, const CameraKeyframe& b) { return a.t == b.t; }),
                 m_keys.end());
    if (m_keys.empty())
        return false;

    // Control points, computed once for the whole path
    if (m_keys.size() >= 2)
    {
        std::vector<glm::vec3> from, at, c1From, c2From, c1At, c2At;
        std::vector<float> t;
        for (const CameraKeyframe& k : m_keys)
        {
            from.push_back(k.from);
            at.push_back(k.at);
            t.push_back(k.t);
        }
        controlPoints(from, t, c1From, c2From);
        controlPoints(at,   t, c1At,   c2At);

        for (size_t i = 0; i + 1 < m_keys.size(); ++i)
            m_segments.push_back({c1From[i], c2From[i], c1At[i], c2At[i]});
    }
    return true;
}

CameraKeyframe CameraPath::evaluate(float time) const
{
    if (time <= m_keys.front().t)
        return m_keys.front();
    if (time >= m_keys.back().t)
        return m_keys.back();

    // The segment [k, k + 1] that contains time
    size_t k = 0;
    while (m_keys[k + 1].t <= time)
        ++k;

    const CameraKeyframe& a = m_keys[k];
    const CameraKeyframe& b = m_keys[k + 1];
    const float s = (time - a.t) / (b.t - a.t);   // 0 at a, 1 at b

    const Segment& seg = m_segments[k];

    // up is lerped: setCamera() rebuilds an orthonormal basis, so it needs no fixing here
    return {time,
            bezier(a.from, seg.c1From, seg.c2From, b.from, s),
            bezier(a.at,   seg.c1At,   seg.c2At,   b.at,   s),
            glm::mix(a.up, b.up, s)};
}
