
#include "PointInPolyline.h"
#include "meshDef.h"
#include "Utils/clipper.hpp"
#include "math3dhelper.h"
#include <QVector2D>



size_t PointInPolyLine::get3DTo2DIndex(const OpenMesh::Vec3d &nor)
{
    OpenMesh::Vec3d normal(std::abs(nor[0]), std::abs(nor[1]), std::abs(nor[2]));

    size_t index = 0;
    float max = normal[0];

    for(size_t i = 1; i < 3; ++i)
    if(max < normal[i]) {
        max = normal[i];
        index = i;
    }
    return index;
}
void PointInPolyLine::tranPointTo2D(const OpenMesh::Vec3d &p3D,
                                          size_t index, QVector2D &p2D)
{
    size_t i = 0;
    if(i == index) ++i; //法向量中的最大分量的index，排除这个分量的映射
    p2D[0] = (p3D[i]);  //大量测试下，得出这个 1e10 是表现最好的参数
    ++i; if(i == index) ++i;
    p2D[1] = p3D[i];
}
bool PointInPolyLine::checkPointInPolyline(OpenMesh::Vec3d point,std::vector<OpenMesh::Vec3d>& polyLine,bool& res)
{
    if(polyLine.size()<4)
        return false;
    int indexSecond = 0;
    for(int i=1;i<polyLine.size();i++)
    {
        double dis = Math3DHelper::distance(polyLine[0],polyLine[i]);
        if(dis >0.001 )
        {
            indexSecond = i;
            break;
        }
    }
    if(indexSecond==(polyLine.size()-1))
    {
        return false;
    }
    int indexThird = indexSecond;
    for(int i=(indexSecond+1);i<polyLine.size();i++)
    {
        double dis = Math3DHelper::distance(polyLine[indexSecond],polyLine[i]);
        if(dis >0.001 )
        {
            indexThird = i;
            break;
        }
    }
    if(indexSecond==indexThird)
    {
        return false;
    }
    double dis = Math3DHelper::distance(polyLine[0],polyLine[indexThird]);
    if(dis <0.001 )
    {
        return false;
    }
    OpenMesh::Vec3d normal =  Math3DHelper::getNormal(polyLine[0],polyLine[indexSecond],polyLine[indexThird]);
    size_t axisIndex = get3DTo2DIndex(normal);
    std::vector<QVector2D> polyLine2D;
    QVector2D p2DTemp;
    std::for_each(polyLine.cbegin(), polyLine.cend(), [&](const OpenMesh::Vec3d &vertex) {
        tranPointTo2D(vertex, axisIndex, p2DTemp);
        polyLine2D.push_back(p2DTemp);
    });
    QVector2D point2D;
    tranPointTo2D(point, axisIndex, point2D);
    int biggerAct = 10000;
    //test
     BotRectCoverLib_ClipperLib::Path input_path;
     std::for_each(polyLine2D.cbegin(), polyLine2D.cend(), [&](const QVector2D &vertex) {
         input_path.push_back(BotRectCoverLib_ClipperLib::IntPoint(static_cast<BotRectCoverLib_ClipperLib::cInt>(vertex[0]*biggerAct), static_cast<BotRectCoverLib_ClipperLib::cInt>(vertex[1]*biggerAct)));
     });
    BotRectCoverLib_ClipperLib::IntPoint pt(point2D[0]*biggerAct,point2D[1]*biggerAct);
    int clipRes = BotRectCoverLib_ClipperLib::PointInPolygon(pt,input_path);
    if(clipRes==0)
        res = false;
    else
        res = true;
    return true;
}
