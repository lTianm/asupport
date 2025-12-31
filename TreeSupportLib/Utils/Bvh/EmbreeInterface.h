#pragma once

#include <optional>
#include <vector>


#include <QVector3D>

#include "StructImpTreeSupportDef.h"
#include "Mesh/meshDef.h"
#ifdef Q_OS_LINUX
#include <embree4/rtcore_config.h>
#include <embree4/rtcore_common.h>
#include <embree4/rtcore_device.h>
#include <embree4/rtcore_buffer.h>
#include <embree4/rtcore_ray.h>
#include <embree4/rtcore_geometry.h>
#include <embree4/rtcore_scene.h>
#include <embree4/rtcore_builder.h>
#include <embree4/rtcore_quaternion.h>
#else
#include<embree3/rtcore.h>
#endif

using namespace  TreeSupportDef;

class EmbreeInterface
{
public:
    //using Scalar = Mesh::Scalar;
    using Scalar   = double;
    struct Vertex   { float x,y,z;  }; // FIXME: rename to Vertex4f
    struct Triangle { int v0, v1, v2; };


public:
    EmbreeInterface()
    {
        // device = rtcNewDevice(NULL);
         //scene = rtcNewScene(device);
        device = nullptr;
        scene = nullptr;
    }
    ~EmbreeInterface()
    {
        // rtcReleaseScene(scene);
       //  rtcReleaseDevice(device);

         if(scene != nullptr)
             rtcReleaseScene(scene);
         if(device != nullptr)
             rtcReleaseDevice(device);

    }
    void clearEmbreeInterface()
    {
         if(scene != nullptr)
         {
            rtcReleaseScene(scene);
            scene = nullptr;
         }
         if(device != nullptr)
         {
            rtcReleaseDevice(device);
            device = nullptr;
         }
         _triangles.clear();
         _verticeVec.clear();
         _triIndexToFaceHandlerMap.clear();
         //_initTriIndexToFaceHandlerMap.clear();

    }

    void build(const QList<GeomTriangle> &triList);
    void build(const MyMesh &mesh,std::function<bool()> isStopFun=NULL);

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<int>& faceArea,bool& isHitFront=_isHitFront) const;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) const;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) const;
    bool intersectFront(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) const;

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt,bool& isHitFront=_isHitFront) const;

private:
    RTCDevice device ;
    RTCScene scene ;
    std::vector<Triangle> _triangles;
    std::vector<OpenMesh::Vec3d> _verticeVec;
    std::map<int,OpenMesh::FaceHandle> _triIndexToFaceHandlerMap;
    //static std::map<int,OpenMesh::FaceHandle> _initTriIndexToFaceHandlerMap;
    static bool _isHitFront;
    //static Vector3 from_mesh_pt(const QVector3D &pt) { return Vector3(pt[0], pt[1], pt[2]); }

    Vertex* m_verticesPtr;
    Triangle* m_trianglesPtr;
};
