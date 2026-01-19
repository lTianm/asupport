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
    void getTrigs(const std::set<Traits::Point> &origin3DPoint,const std::vector<Traits::Point> &faceVertx3DPoint,const std::vector<Traits::Point> &inLeadingDelauVertx3DPoint,
                  const Traits::Point &normal,
                  std::vector<std::vector<Traits::Point>> &faces);
    /*
    void getTrigs_(const std::set<Traits::Point> &origin3DPoint,const std::vector<Traits::Point> &faceVertx3DPoint,
                  const Traits::Point &normal,
                  std::vector<std::vector<Traits::Point>> &faces);
*/
private:
    size_t get3DTo2DIndex(const Traits::Point &nor);
    void tranPointTo2D(const Traits::Point &p3D,
                       size_t index, dt::Vector2<double> &p2D);
    double judgePointLineRelation(dt::Vector2<double>& lineP1,dt::Vector2<double>& lineP2,dt::Vector2<double>& point);

};

#endif // DELAUNAYTRIANGULATION_H
