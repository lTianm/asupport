#pragma once
#ifndef _SUPPORT_BASE_H_
#define _SUPPORT_BASE_H_

#include <vector>
#include <qvector3d.h>
#include "Mesh/meshDef.h"

//class MeshCommonArg;
namespace ACSlicer {
using namespace std;
typedef vector<pair<QVector3D, QVector3D>> Pair;
typedef vector<QVector3D> Polygon;

enum BasePlateType
{
    RECTANGLE = 0,
    CONVEX_HULL,
    MINIMUM_AREA,
    PROJECT_AREA
};

struct SupportParaBase
{
    bool  enabled = false;//是否启用底板
    float offset = 2.0f; //底板偏置
    float height = 2.5f; //底板高度
    float slotAngle = 90.0f; //底板槽角
    BasePlateType type = RECTANGLE; //底部类型
    bool enableHoles = false; //是否打洞
    float holeRadius = 2.0f;
    float holeInterval = 7.50f;//洞的间距
    int holeEdgeNum = 12; //洞的多边形边数
    float projectHeight = 1; //投影高度，投影类型底座中，从模型的投影高度位置夹取以下部分进行投影
};

struct BaseHoleConfig{
    float holeRadius = 1.0f;    //孔洞半径
    float holeInterval = 3.0f;  //孔洞的间距
    int holeEdgeNum = 6;        //孔洞的多边形边数
};

struct GeomTriangles{
    std::vector<std::array<float, 3>> vertices;
    int                         vertcount;
    std::vector<std::array<int, 3>>   faces;
    int                         facecount;
};

class SupportBase{
public:
    SupportBase(SupportParaBase& baseConfig);
    ~SupportBase();
    void setBaseConfig(SupportParaBase& baseConfig);
    SupportParaBase& getBaseConfig(){return m_baseConfig;}
    int generateSupportBase(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles);

//private:
    /**
     * @brief convexHullBase    生成凸包底筏
     * @param points            支撑在平台上的点
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int convexHullBase(vector<QVector3D> points, GeomTriangles& baseTriangles);
    /**
     * @brief rectangleBase     生成矩形底筏
     * @param points            支撑在平台上的点
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int rectangleBase(vector<QVector3D> points, GeomTriangles& baseTriangles);
    /**
     * @brief minAreaBase       生成最小面积底筏
     * @param points            支撑在平台上的点
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int minAreaBase(vector<QVector3D> points, GeomTriangles& baseTriangles);
    /**
     * @brief projectBase       生成投影底筏
     * @param points            支撑在平台上的点
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int projectBase(vector<QVector3D> points, GeomTriangles& baseTriangles);

    /**
     * @brief convexHull    生成给定点集凸包
     * @param points        点集
     * @param polygon       凸包轮廓
     * @param indices       轮廓点索引
     * @return
     */
    int convexHull(vector<QVector3D> points, Polygon& polygon);

    int makeBaseTriangles(Polygon polygon, vector<vector<QVector3D>> baseHoles, GeomTriangles& baseTriangles);

    int makePointPairs(vector<QVector3D> points, double range, Pair& pointPairs);

    int projectPolygon(vector<QVector3D> points, Polygon& polygon, vector<int>& indices);
    /**
     * @brief minAreaBoundingRectangle 最小外接矩形
     * @param points    点集
     * @param polygon   最小外接矩形轮廓
     * @return
     */
    int minAreaBoundingRectangle(vector<QVector3D> points, Polygon& polygon);
    /**
     * @brief boundingRectangle 外接矩形
     * @param points            点集
     * @param polygon           外接矩形轮廓
     * @return
     */
    int boundingRectangle(vector<QVector3D> points, Polygon& polygon);

    int generateBaseHoles(Polygon polygon, vector<QVector3D> bottomPoints, vector<vector<QVector3D>>& baseHoles);

    int generateHoleCenters(Polygon polygon, vector<QVector3D> bottomPoints, vector<QVector3D>& centers);

    int generateHoleBounding(QVector3D center,float radius, int edgeNum, vector<QVector3D>& bounding);

    int generateUpBottomBoundary(Polygon polygon, Polygon& upBoundary);
    /**
     * @brief expandPolygon 轮廓延展
     * @param polygon       轮廓
     * @param offset        延展距离（正值外扩，负值内缩）
     * @param expandPoly    拓展后轮廓
     * @return
     */
    int expandPolygon(Polygon polygon, float offset, Polygon& expandPoly);

    int intersectingEdges(MyMesh& mesh, vector<QVector3D>& vertBelowHeight);


private:
    SupportParaBase m_baseConfig;
    BaseHoleConfig m_baseHoleConfig;
};

} // namespace ACSlicer

#endif // !_SUPPORT_BASE_H_
