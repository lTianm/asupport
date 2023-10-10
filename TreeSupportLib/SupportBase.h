#pragma once
#ifndef _SUPPORT_BASE_H_
#define _SUPPORT_BASE_H_

#include <vector>
#include <qvector3d.h>
#include "Mesh/meshDef.h"
#include "TreeSupportLibExport.h"
#include "TreeSupportCollisionHelper.h"

using namespace std;
using namespace AnycubicSupport;
namespace ACSlicer {
typedef vector<pair<QVector3D, QVector3D>> Pair;
typedef vector<QVector3D> Polygon;

struct BaseHoleConfig{
    float holeRadius = 1.0f;    //孔洞半径
    float holeInterval = 3.0f;  //孔洞的间距
    int holeEdgeNum = 6;        //孔洞的多边形边数
};

class SupportBase{
public:
    SupportBase(const TreeSupportConfig::SupportParaBase& baseConfig, TreeSupportCollisionHelper* collisionCheckHelpler);
    ~SupportBase();
    void setBaseConfig(const TreeSupportConfig::SupportParaBase& baseConfig);
    TreeSupportConfig::SupportParaBase& getBaseConfig(){return m_baseConfig;}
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
    int projectBase(MyMesh& mesh, vector<QVector3D> points, GeomTriangles& baseTriangles);

    /**
     * @brief convexHull    生成给定点集凸包
     * @param points        点集
     * @param polygon       凸包轮廓
     * @param indices       轮廓点索引
     * @return
     */
    int convexHull(vector<QVector3D> points, Polygon& polygon);

    int convexHull(vector<QVector3D>& points, vector<QVector3D>& polygon, vector<int>& indices);

    int makeBaseTriangles(Polygon polygon, vector<vector<QVector3D>> baseHoles, GeomTriangles& baseTriangles);

    int makePointPairs(vector<QVector3D> points, double range, Pair& pointPairs);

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

    int generateShadowPoints(vector<QVector3D> rangeBox, vector<QVector3D>& points);


private:
    TreeSupportConfig::SupportParaBase m_baseConfig;
    BaseHoleConfig m_baseHoleConfig;
    TreeSupportCollisionHelper* m_collisionCheckHelpler;
};

} // namespace ACSlicer

#endif // !_SUPPORT_BASE_H_
