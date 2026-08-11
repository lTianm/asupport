#include "BvhInterface.h"

#include <bvh/single_ray_traverser.hpp>
#include <bvh/primitive_intersectors.hpp>
#include <QList>
#include "Mesh/meshDef.h"
#include "Mesh/math3dhelper.h"
#include "omp.h"
#include "Utils/CustomUtils.h"

std::map<int,OpenMesh::FaceHandle> BvhInterface::_initTriIndexToFaceHandlerMap;
 bool BvhInterface::_isHitFront = true;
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


void BvhInterface::build(const MyMesh &mesh)
{
    // update triangles
    _triangles.clear();
    _triIndexToFaceHandlerMap.clear();
    _triangles.resize(mesh.n_faces());
    std::mutex mutex;
    start_timer();
#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
    for ( int i = 0; i < (int)mesh.n_faces(); i++)
    {
        auto f_h = mesh.face_handle(i);
        std::vector<Vector3> vertices;
        for (auto v_h : mesh.fv_range(f_h))
        {
            const auto &point = mesh.point(v_h);
            vertices.emplace_back(point[0], point[1], point[2]);
        }
        //std::lock_guard<std::mutex> locker(mutex);
        _triangles[i] = {vertices[0], vertices[1], vertices[2]};
        #pragma omp critical(noConcurrentArea)
        {
            _triIndexToFaceHandlerMap[i] = f_h; //此处是否会需要锁机制？？
        }

    }
    end_timer("BvhInterface::build set _triangles _triIndexToFaceHandlerMap  time=======");
    // update builder
    auto [bboxes, centers] = bvh::compute_bounding_boxes_and_centers(_triangles.data(), _triangles.size());
    auto global_bbox = bvh::compute_bounding_boxes_union(bboxes.get(), _triangles.size());
    _builder.build(global_bbox, bboxes.get(), centers.get(), _triangles.size());
    end_timer("BvhInterface::build BVHbuild time=======");

}
//射线是否射中模型上指定的面片区域
bool BvhInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<OpenMesh::FaceHandle>& faceArea,bool& isHitFront) const
{
    QVector3D ray_origin2 = ray_origin;
    QVector3D ray_direction2 = ray_direction.normalized();
    QVector3D intersect_pt2;
    size_t intersect_id2;
    while(true)
    {
        bool res = intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2);
        if(!res)
        {
            return false;
        }
        else
        {
            int triIndex = (int)intersect_id2;
            if(_triIndexToFaceHandlerMap.size() ==0)
            {
                intersect_id = intersect_id2;
                intersect_pt = intersect_pt2;
               return true;
            }
            else
            {
                if(_triIndexToFaceHandlerMap.find(triIndex) != _triIndexToFaceHandlerMap.end())
                {
                    intersect_id = intersect_id2;
                    intersect_pt = intersect_pt2;
                    return  true;
                }
                else
                {
                    //ray_origin2 = intersect_pt2 + 1e-4*ray_direction2; //1e-4 的偏差是否精度上足够，又是否有必要？？？
                    ray_origin2 = Math3DHelper::slightDirAddCacul(intersect_pt2,intersect_pt2,ray_direction2,1e-4);
                }
            }
        }
    }
    return false;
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

bool BvhInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) const
{
    bool res = intersect(ray_origin, ray_direction, intersect_id, intersect_pt);
    if(res)
    {
        QVector3D qp0( _triangles[intersect_id].p0[0],_triangles[intersect_id].p0[1],_triangles[intersect_id].p0[2]);
        const auto& p1 = _triangles[intersect_id].p1();
        const auto& p2 = _triangles[intersect_id].p2();
        QVector3D qp1( p1[0],p1[1],p1[2]);
        QVector3D qp2( p2[0],p2[1],p2[2]);
        QVector3D normal = Math3DHelper::getNormal(qp0,qp1,qp2);
        if(Math3DHelper::dotProduct(normal,ray_direction) < 0)
        {
            isHitFront = true;
        }
        else
        {
            isHitFront = false;
        }
    }
    return res;
}

bool BvhInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt,bool& isHitFront) const
{
	size_t intersect_id;
    bool res = intersect(ray_origin, ray_direction, intersect_id, intersect_pt);
    if(res)
    {
        QVector3D qp0( _triangles[intersect_id].p0[0],_triangles[intersect_id].p0[1],_triangles[intersect_id].p0[2]);
        const auto& p1 = _triangles[intersect_id].p1();
        const auto& p2 = _triangles[intersect_id].p2();
        QVector3D qp1( p1[0],p1[1],p1[2]);
        QVector3D qp2( p2[0],p2[1],p2[2]);
        QVector3D normal = Math3DHelper::getNormal(qp0,qp1,qp2);
        if(Math3DHelper::dotProduct(normal,ray_direction) < 0)
        {
            isHitFront = true;
        }
        else
        {
            isHitFront = false;
        }
    }
    return res;

}

