#pragma once

// Wavefront OBJ loader for triangle meshes (scene primitives of type "mesh").
//
// Port of Stephen's Mesh::loadMesh (src-fractals/geometry/mesh.cpp), extended for the files
// Blender exports:
//   - v, vt, vn, and faces as  v  |  v/vt  |  v//vn  |  v/vt/vn
//   - negative (relative) indices
//   - polygons with more than 3 corners (fan-triangulated)
//   - faces without normals get their flat face normal
// Everything else (o, g, s, usemtl, mtllib, ...) is ignored.
//
// The result is unindexed: 3 corners per triangle, ready for an OptiX triangle build input.

#include <string>
#include <vector>

struct ObjMesh
{
    std::vector<float> positions;   // xyz per corner
    std::vector<float> normals;     // xyz per corner
    std::vector<float> uvs;         // uv per corner, empty if the file has no usable texture coordinates
    size_t numTriangles = 0;
};

// Loads `path` into `out`. On failure returns false and describes why in `error`.
bool loadObj(const std::string& path, ObjMesh& out, std::string& error);
