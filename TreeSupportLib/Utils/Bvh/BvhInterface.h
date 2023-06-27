#pragma once

#include <optional>
#include <vector>

#include <bvh/bvh.hpp>
#include <bvh/vector.hpp>
#include <bvh/triangle.hpp>
#include <bvh/ray.hpp>
#include <bvh/sweep_sah_builder.hpp>
#include <QVector3D>

#include "StructImpTreeSupportDef.h"


using namespace  TreeSupportDef;

class BvhInterface
{
public:
    //using Scalar = Mesh::Scalar;
    using Scalar   = double;
	using Vector3 = bvh::Vector3<Scalar>;
	using Triangle = bvh::Triangle<Scalar, false>;
	using Bvh = bvh::Bvh<Scalar>;

public:
	BvhInterface() : _builder(_bvh) {}

    void build(const QList<GeomTriangle> &triList);
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) const;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt) const;

private:
	Bvh _bvh;
	std::vector<Triangle> _triangles;
	bvh::SweepSahBuilder<Bvh> _builder;

    static Vector3 from_mesh_pt(const QVector3D &pt) { return Vector3(pt[0], pt[1], pt[2]); }

};
