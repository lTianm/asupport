#include "BvhInterface.h"

#include <bvh/single_ray_traverser.hpp>
#include <bvh/primitive_intersectors.hpp>
#include <QList>


void BvhInterface::build(const QList<GeomTriangle> &triList)
{
	// update triangles
	_triangles.clear();
    for(auto itr:triList)
	{
		std::vector<Vector3> vertices;
        for(int i=0;i<3;i++)
        {
            vertices.emplace_back( itr.vertex[i][0], itr.vertex[i][1], itr.vertex[i][2]);
        }
		_triangles.emplace_back(vertices[0], vertices[1], vertices[2]);
	}
	// update builder
	auto [bboxes, centers] = bvh::compute_bounding_boxes_and_centers(_triangles.data(), _triangles.size());
	auto global_bbox = bvh::compute_bounding_boxes_union(bboxes.get(), _triangles.size());
	_builder.build(global_bbox, bboxes.get(), centers.get(), _triangles.size());
}

bool BvhInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) const
{
	bvh::ClosestPrimitiveIntersector<Bvh, Triangle> intersector(_bvh, _triangles.data());
	bvh::SingleRayTraverser<Bvh, 64, bvh::RobustNodeIntersector<Bvh>> traverser(_bvh);
    //bvh::Ray<Scalar> ray(from_mesh_pt(ray_origin), from_mesh_pt(ray_direction), 1.0e-4f);
    bvh::Ray<Scalar> ray(from_mesh_pt(ray_origin), from_mesh_pt(ray_direction), 1.0e-16f);
	auto result = traverser.traverse(ray, intersector);
	if (result)
	{
		intersect_id = result->primitive_index;
		intersect_pt = ray_origin + result->intersection.t * ray_direction;
		return true;
	}
	return false;
}

bool BvhInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt) const
{
	size_t intersect_id;
    return intersect(ray_origin, ray_direction, intersect_id, intersect_pt);
}

