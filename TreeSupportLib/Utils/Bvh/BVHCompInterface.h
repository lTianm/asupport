#pragma once

#include <optional>
#include <vector>


#include <QVector3D>

#include "StructImpTreeSupportDef.h"
#include "Mesh/meshDef.h"
#ifdef Q_OS_LINUX
#include<embree4/rtcore.h>
#else
#include<embree3/rtcore.h>
#endif
#include "BvhInterface.h""
#include "EmbreeInterface.h"

using namespace  TreeSupportDef;

class BVHCompInterface
{
public:



public:
    BVHCompInterface()
    {

    }
    ~BVHCompInterface()
    {

    }

    void build(const QList<GeomTriangle> &triList);
    void build(const MyMesh &mesh);

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<int>& faceArea,bool& isHitFront=_isHitFront) const;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) const;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) const;

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt,bool& isHitFront=_isHitFront) const;

private:
    BvhInterface m_meshBvh;
    EmbreeInterface m_meshBvhNew;
    static bool _isHitFront;

};
