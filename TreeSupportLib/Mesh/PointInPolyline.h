#ifndef PointInPolyLine_H
#define PointInPolyLine_H

#include "meshDef.h"
#include "Utils/clipper.hpp"
#include "math3dhelper.h"
#include <QVector2D>

class PointInPolyLine
{
public:
    static bool checkPointInPolyline(OpenMesh::Vec3d point,std::vector<OpenMesh::Vec3d>& polyLine,bool& res);

private:
    static size_t get3DTo2DIndex(const OpenMesh::Vec3d &nor);
    static void tranPointTo2D(const OpenMesh::Vec3d &p3D,
                                              size_t index, QVector2D &p2D);



};

#endif // MODELMESHMANAGER_H
