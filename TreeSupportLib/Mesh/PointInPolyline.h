#ifndef PointInPolyLine_H
#define PointInPolyLine_H

#include "meshDef.h"
#include "Utils/clipper.hpp"
#include "math3dhelper.h"
#include <QVector2D>

class PointInPolyLine
{
public:
    static bool checkPointInPolyline(Traits::Point point,std::vector<Traits::Point>& polyLine,bool& res);

private:
    static size_t get3DTo2DIndex(const Traits::Point &nor);
    static void tranPointTo2D(const Traits::Point &p3D,
                                              size_t index, QVector2D &p2D);



};

#endif // MODELMESHMANAGER_H
