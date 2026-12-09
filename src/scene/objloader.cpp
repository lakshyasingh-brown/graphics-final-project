#include "objloader.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>

namespace
{
    struct Vec3 { float x, y, z; };
    struct Vec2 { float u, v; };

    // One face corner: 0-based indices, -1 = not given
    struct Corner { long v = -1, vt = -1, vn = -1; };

    bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r'; }

    const char* skipSpace(const char* p, const char* end)
    {
        while (p < end && isSpace(*p))
            ++p;
        return p;
    }

    // OBJ indices are 1-based; negative ones count back from the end of the list so far
    long resolveIndex(long index, size_t count)
    {
        if (index > 0)
            return index - 1;
        if (index < 0)
            return static_cast<long>(count) + index;
        return -1;
    }

    // Parses "v", "v/vt", "v//vn" or "v/vt/vn" starting at p; advances p past it
    bool parseCorner(const char*& p, const char* end, size_t nv, size_t nvt, size_t nvn, Corner& c)
    {
        char* next = nullptr;
        const long v = std::strtol(p, &next, 10);
        if (next == p)
            return false;
        c.v = resolveIndex(v, nv);
        p = next;

        if (p < end && *p == '/')
        {
            ++p;
            if (p < end && *p != '/')
            {
                const long vt = std::strtol(p, &next, 10);
                if (next != p)
                    c.vt = resolveIndex(vt, nvt);
                p = next;
            }
            if (p < end && *p == '/')
            {
                ++p;
                const long vn = std::strtol(p, &next, 10);
                if (next != p)
                    c.vn = resolveIndex(vn, nvn);
                p = next;
            }
        }
        return true;
    }

    // Reads up to n floats from p
    int parseFloats(const char* p, const char* end, float* out, int n)
    {
        int count = 0;
        while (count < n)
        {
            p = skipSpace(p, end);
            if (p >= end)
                break;
            char* next = nullptr;
            const float f = std::strtof(p, &next);
            if (next == p)
                break;
            out[count++] = f;
            p = next;
        }
        return count;
    }
}

bool loadObj(const std::string& path, ObjMesh& out, std::string& error)
{
    out = ObjMesh{};

    // Whole file in memory: much faster than line-by-line streams on big Blender exports
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        error = "could not open \"" + path + "\"";
        return false;
    }
    const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

    std::vector<Vec3> vertices, normals;
    std::vector<Vec2> uvs;
    std::vector<Corner> face;
    bool allCornersHaveUV = true;
    size_t lineNumber = 0;

    const char* p   = text.data();
    const char* end = p + text.size();
    while (p < end)
    {
        const char* lineEnd = static_cast<const char*>(std::memchr(p, '\n', end - p));
        if (!lineEnd)
            lineEnd = end;
        ++lineNumber;

        const char* q = skipSpace(p, lineEnd);
        if (q + 1 < lineEnd && q[0] == 'v' && isSpace(q[1]))
        {
            Vec3 v{};
            if (parseFloats(q + 1, lineEnd, &v.x, 3) != 3)
            {
                error = "bad vertex on line " + std::to_string(lineNumber);
                return false;
            }
            vertices.push_back(v);
        }
        else if (q + 2 < lineEnd && q[0] == 'v' && q[1] == 'n' && isSpace(q[2]))
        {
            Vec3 n{};
            if (parseFloats(q + 2, lineEnd, &n.x, 3) != 3)
            {
                error = "bad normal on line " + std::to_string(lineNumber);
                return false;
            }
            normals.push_back(n);
        }
        else if (q + 2 < lineEnd && q[0] == 'v' && q[1] == 't' && isSpace(q[2]))
        {
            Vec2 t{};
            if (parseFloats(q + 2, lineEnd, &t.u, 2) < 1)
            {
                error = "bad texture coordinate on line " + std::to_string(lineNumber);
                return false;
            }
            uvs.push_back(t);
        }
        else if (q + 1 < lineEnd && q[0] == 'f' && isSpace(q[1]))
        {
            face.clear();
            const char* c = q + 1;
            while (true)
            {
                c = skipSpace(c, lineEnd);
                if (c >= lineEnd)
                    break;
                Corner corner;
                if (!parseCorner(c, lineEnd, vertices.size(), uvs.size(), normals.size(), corner) ||
                    corner.v < 0 || corner.v >= static_cast<long>(vertices.size()))
                {
                    error = "bad face on line " + std::to_string(lineNumber);
                    return false;
                }
                if (corner.vt >= static_cast<long>(uvs.size()))
                    corner.vt = -1;
                if (corner.vn >= static_cast<long>(normals.size()))
                    corner.vn = -1;
                face.push_back(corner);
            }
            if (face.size() < 3)
            {
                error = "face with fewer than 3 corners on line " + std::to_string(lineNumber);
                return false;
            }

            // Fan: (0, i, i + 1)
            for (size_t i = 1; i + 1 < face.size(); ++i)
            {
                const Corner tri[3] = {face[0], face[i], face[i + 1]};
                const Vec3& a = vertices[tri[0].v];
                const Vec3& b = vertices[tri[1].v];
                const Vec3& d = vertices[tri[2].v];

                // Flat normal, used for corners without a vn
                const Vec3 e1{b.x - a.x, b.y - a.y, b.z - a.z};
                const Vec3 e2{d.x - a.x, d.y - a.y, d.z - a.z};
                Vec3 fn{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
                const float len = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
                if (len > 0.f)
                    fn = {fn.x / len, fn.y / len, fn.z / len};

                for (const Corner& k : tri)
                {
                    const Vec3& v = vertices[k.v];
                    out.positions.insert(out.positions.end(), {v.x, v.y, v.z});

                    const Vec3 n = (k.vn >= 0) ? normals[k.vn] : fn;
                    out.normals.insert(out.normals.end(), {n.x, n.y, n.z});

                    if (k.vt >= 0)
                        out.uvs.insert(out.uvs.end(), {uvs[k.vt].u, uvs[k.vt].v});
                    else
                    {
                        out.uvs.insert(out.uvs.end(), {0.f, 0.f});
                        allCornersHaveUV = false;
                    }
                }
                ++out.numTriangles;
            }
        }

        p = lineEnd + 1;
    }

    if (out.numTriangles == 0)
    {
        error = "no faces in \"" + path + "\"";
        return false;
    }

    // Partial texture coordinates would texture some triangles with garbage: drop them all
    if (!allCornersHaveUV)
        out.uvs.clear();
    return true;
}
