#pragma once

#include <optional>
#include <vector>


#include <QVector3D>

#include "StructImpTreeSupportDef.h"
#include "Mesh/meshDef.h"
#ifdef USE_EMBREE4
#include<embree4/rtcore.h>
#else
#include<embree3/rtcore.h>
#endif

using namespace  TreeSupportDef;


#ifdef USE_EMBREE4
// 2. 自定义 Embree4 光线结构体（严格遵循内存布局，成员顺序不可改）
struct Ray {
    float org[3];  // 光线原点
    float dir[3];  // 光线方向
    float tnear;   // 近裁剪距离
    float tfar;    // 远裁剪距离（命中后更新为交点距离）
    float time;    // 时间参数（静态场景设为 0.0f）
    unsigned int mask; // 光线掩码
};

// 3. 自定义 Embree4 相交结果结构体（与 Ray 配套，成员顺序不可改）
struct Hit {
    float Ng[3];   // 交点几何法向量
    float u;       // 纹理坐标 u
    float v;       // 纹理坐标 v
    unsigned int primID; // 命中图元ID
    unsigned int geomID; // 命中几何ID
    unsigned int instID; // 命中实例ID（未使用则为 0）
};

#endif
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
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, std::vector<int>& faceAreaInserct);
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<int>& faceArea,bool& isHitFront=_isHitFront);
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,int flag=0);
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) ;
    bool intersectFront(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) ;

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt,bool& isHitFront=_isHitFront) ;

    bool  intersect(MyMesh& mesh, const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,int faceAreaFlag,bool& isHitFront,int flag=0);
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, float enableLen,std::vector<std::tuple<bool,int,QVector3D>>& faceAreaInserct);

private:
#ifdef USE_EMBREE4
    RTCDevice device ;
    RTCScene scene ;
#else
    RTCDevice device ;
    RTCScene scene ;
    RTCIntersectContext m_context;
#endif
    std::vector<Triangle> _triangles;
    std::vector<Traits::Point> _verticeVec;
    std::map<int,OpenMesh::FaceHandle> _triIndexToFaceHandlerMap; //这个变量用不到了
    //static std::map<int,OpenMesh::FaceHandle> _initTriIndexToFaceHandlerMap;
    static bool _isHitFront;
    //static Vector3 from_mesh_pt(const QVector3D &pt) { return Vector3(pt[0], pt[1], pt[2]); }

    Vertex* m_verticesPtr;
    Triangle* m_trianglesPtr;

};
