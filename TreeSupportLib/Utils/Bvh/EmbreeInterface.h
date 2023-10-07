#pragma once

#include <optional>
#include <vector>


#include <QVector3D>

#include "StructImpTreeSupportDef.h"
#include "Mesh/meshDef.h"
#include<embree3/rtcore.h>

using namespace  TreeSupportDef;

class EmbreeInterface
{
public:
    //using Scalar = Mesh::Scalar;
    using Scalar   = double;
    struct Vertex   { float x,y,z;  }; // FIXME: rename to Vertex4f
    struct Triangle { int v0, v1, v2; };


public:
    EmbreeInterface(std::map<int,OpenMesh::FaceHandle>& triIndexToFaceHandlerMap = _initTriIndexToFaceHandlerMap) : _triIndexToFaceHandlerMap(triIndexToFaceHandlerMap)
    {
         device = rtcNewDevice(NULL);
         scene = rtcNewScene(device);
    }
    ~EmbreeInterface()
    {
         rtcReleaseScene(scene);
         rtcReleaseDevice(device);
    }

    void build(const QList<GeomTriangle> &triList);
    void build(const MyMesh &mesh);

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<OpenMesh::FaceHandle>& faceArea,bool& isHitFront=_isHitFront) const;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) const;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) const;

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt,bool& isHitFront=_isHitFront) const;

private:
    RTCDevice device ;
    RTCScene scene ;
    std::vector<Triangle> _triangles;
    std::vector<OpenMesh::Vec3d> _verticeVec;
    std::map<int,OpenMesh::FaceHandle>& _triIndexToFaceHandlerMap;
    static std::map<int,OpenMesh::FaceHandle> _initTriIndexToFaceHandlerMap;
    static bool _isHitFront;
    //static Vector3 from_mesh_pt(const QVector3D &pt) { return Vector3(pt[0], pt[1], pt[2]); }

};
