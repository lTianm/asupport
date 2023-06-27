#ifndef DELAUNAYTRIANGULATION_H
#define DELAUNAYTRIANGULATION_H

#include "Delaunay/include/vector2.h"
#include "Delaunay/include/triangle.h"
#include "Delaunay/include/delaunay.h"

//#include "outlinet.h"
#include "Mesh/math3dhelper.h"
#include "Mesh/meshDef.h"
#include "Mesh/trigdivmanager.h"

class DelaunayTriangulation
{
public:
    void getTrigs(const std::set<OpenMesh::Vec3d> &origin3DPoint,const std::vector<OpenMesh::Vec3d> &faceVertx3DPoint,const std::vector<OpenMesh::Vec3d> &inLeadingDelauVertx3DPoint,
                  const OpenMesh::Vec3d &normal,
                  std::vector<std::vector<OpenMesh::Vec3d>> &faces);
    /*
    void getTrigs_(const std::set<OpenMesh::Vec3d> &origin3DPoint,const std::vector<OpenMesh::Vec3d> &faceVertx3DPoint,
                  const OpenMesh::Vec3d &normal,
                  std::vector<std::vector<OpenMesh::Vec3d>> &faces);
*/
private:
    size_t get3DTo2DIndex(const OpenMesh::Vec3d &nor);
    void tranPointTo2D(const OpenMesh::Vec3d &p3D,
                       size_t index, dt::Vector2<double> &p2D);
    double judgePointLineRelation(dt::Vector2<double>& lineP1,dt::Vector2<double>& lineP2,dt::Vector2<double>& point);

};

#endif // DELAUNAYTRIANGULATION_H
