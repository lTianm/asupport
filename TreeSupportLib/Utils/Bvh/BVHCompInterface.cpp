#include "BVHCompInterface.h".h"

#include <bvh/single_ray_traverser.hpp>
#include <bvh/primitive_intersectors.hpp>
#include <QList>
#include "Mesh/meshDef.h"
#include "Mesh/math3dhelper.h"
#include "omp.h"
#include "Utils/CustomUtils.h"

bool BVHCompInterface::_isHitFront = true;

void BVHCompInterface::build(const QList<GeomTriangle> &triList)
{

}


void BVHCompInterface::build(const MyMesh &mesh)
{
     m_meshBvh.build(mesh);
     m_meshBvhNew.build(mesh);
}



//射线是否射中模型上指定的面片区域
bool BVHCompInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<OpenMesh::FaceHandle>& faceArea,bool& isHitFront) const
{
     QVector3D ray_origin2=ray_origin;
     QVector3D ray_direction2=ray_direction;
     bool res = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceArea,isHitFront);
     //QVector3D ray_origin2=ray_origin;
    // QVector3D ray_direction2=ray_direction;
     size_t intersect_id2;
     QVector3D intersect_pt2;
     std::vector<OpenMesh::FaceHandle> faceArea2;
     bool isHitFront2;
     bool res2 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2,faceArea2,isHitFront2);
     if(!(!res && !res2))
     {
         if(res2 != res || (intersect_id2 != intersect_id) || (isHitFront2 != isHitFront))
         {
             res = res;
             bool res11 = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceArea,isHitFront);
             bool res22 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2,faceArea2,isHitFront2);

         }
     }
     return res;
}

bool BVHCompInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt) const
{
     QVector3D ray_origin2=ray_origin;
     QVector3D ray_direction2=ray_direction;
     bool res = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_id,intersect_pt);
     //QVector3D ray_origin2=ray_origin;
     //QVector3D ray_direction2=ray_direction;
     size_t intersect_id2;
     QVector3D intersect_pt2;
     bool res2 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2);
     if(!(!res && !res2))
     {
         if(res2 != res || (intersect_id2 != intersect_id) )
         {
             res = res;
             bool res11 = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_id,intersect_pt);
             bool res22 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2);

         }
     }
     return res;
}

bool BVHCompInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) const
{
     QVector3D ray_origin2=ray_origin;
     QVector3D ray_direction2=ray_direction;
     bool res = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_id,intersect_pt,isHitFront);

     size_t intersect_id2;
     QVector3D intersect_pt2;
     bool isHitFront2;
     bool res2 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2,isHitFront2);
     if(!(!res && !res2))
     {
         if(res2 != res || (intersect_id2 != intersect_id) || (isHitFront2 != isHitFront))
         {
             res = res;
             bool res11 = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_id,intersect_pt,isHitFront);
             bool res22 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2,isHitFront2);

         }
     }


     return res;
}

bool BVHCompInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt,bool& isHitFront) const
{
     QVector3D ray_origin2=ray_origin;
     QVector3D ray_direction2=ray_direction;
     bool res = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_pt,isHitFront);

     QVector3D intersect_pt2;
     bool isHitFront2;
     bool res2 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_pt2,isHitFront2);
     if(!(!res && !res2))
     {
         if(res2 != res  || (isHitFront2 != isHitFront))
         {
             res = res;
             bool res11 = m_meshBvhNew.intersect(ray_origin,ray_direction,intersect_pt,isHitFront);
             bool res22 = m_meshBvh.intersect(ray_origin2,ray_direction2,intersect_pt2,isHitFront2);

         }
     }
     return res;

}

