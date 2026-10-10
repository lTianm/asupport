#pragma once
#ifndef _SUPPORT_BASE_H_
#define _SUPPORT_BASE_H_

#include <vector>
#include <qvector3d.h>
#include "Mesh/meshDef.h"
#include "TreeSupportLibExport.h"
#include "TreeSupportCollisionHelper.h"
#include "Utils/clipper.hpp"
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
    SupportBase(const TreeSupportConfig::SupportParaBase& baseConfig, TreeSupportCollisionHelper* collisionCheckHelpler = nullptr);
    ~SupportBase();
    /**
     * @brief setBaseConfig     设置/更新底筏配置参数
     * @param baseConfig    底筏配置参数
     */
    void setBaseConfig(const TreeSupportConfig::SupportParaBase& baseConfig);
    /**
     * @brief getBaseConfig     获取当前底筏配置
     * @return      当前底筏配置
     */
    TreeSupportConfig::SupportParaBase& getBaseConfig(){return m_baseConfig;}
    /**
     * @brief generateSupportBase   生成支撑底阀
     * @param mesh  模型网格
     * @param bottomPoints      支撑下底点
     * @param baseTriangles     底筏几何参数（顶点，面片）
     * @return
     */
    int generateSupportBase(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles);

    int generateSupportBase(vector<QVector3D> bottomPoints,GeomTriangles& baseTriangles);

    vector<QVector3D> getModelProjectPoints(){ return m_modelPrjPts;}
    void setModelProjectPoint(vector<QVector3D>& modelPrjPts){m_modelPrjPts = modelPrjPts;};
    vector<QVector3D> getHoleProjectPoints(){ return m_holeProjectPts;}
    void setHoleProjectPoint(vector<QVector3D>& holePrjPts){m_holeProjectPts = holePrjPts;};
private:
    /**
     * @brief convexHullBase    生成凸包底筏
     * @param points            支撑在平台上的点
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int convexHullBaseNew(vector<QVector3D>& points, GeomTriangles& baseTriangles);
    int convexHullBaseNoSlot(vector<QVector3D>& points, GeomTriangles& baseTriangles,Polygon& convexOut,Polygon& convexDownOut,Polygon& convexUpOut);

    /**
     * @brief rectangleBase     生成矩形底筏
     * @param points            支撑在平台上的点
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int rectangleBase(vector<QVector3D>& points, GeomTriangles& baseTriangles);
    int rectangleBaseNew(vector<QVector3D>& points, GeomTriangles& baseTriangles);
    int rectangleBaseNoSlot(vector<QVector3D>& points, GeomTriangles& baseTriangles,Polygon& convexOut,Polygon& convexDownOut,Polygon& convexUpOut);

    /**
     * @brief minAreaBase       生成最小面积底筏
     * @param points            支撑在平台上的点
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int minAreaBase(vector<QVector3D>& points, GeomTriangles& baseTriangles);
    /**
     * @brief projectBase
     * @param mesh      模型网格
     * @param points    支撑点
     * @param baseTriangles     底筏几何数据（顶点，面片）
     * @return
     */
    int projectBase(MyMesh& mesh, vector<QVector3D> points, GeomTriangles& baseTriangles);
    int projectBase(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles);
    int projectBaseNew(vector<QVector3D>& bottomPoints,GeomTriangles& baseTriangles);
    int projectBaseNew(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles);
    int projectBaseNoSlot(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles,Polygon& convex,Polygon& downConvex,Polygon& upConvex);
    int projectBaseNoSlot(vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles,Polygon& convexOut,Polygon& downConvexOut,Polygon& upConvexOut);

    /**
     * @brief convexHull    生成给定点集凸包
     * @param points        点集
     * @param polygon       凸包轮廓
     * @param indices       轮廓点索引
     * @return
     */
    int convexHull(vector<QVector3D> points, Polygon& polygon);
    int convexHull(vector<QVector3D> points, Polygon& polygon, vector<int>& indices);
    /**
     * @brief makeBaseTriangles     几何（三角）化底筏
     * @param polygon       底筏轮廓
     * @param baseHoles     底筏孔洞
     * @param baseTriangles     底筏几何数据
     * @return
     */
    int makeBaseTriangles(Polygon& polygon, vector<vector<QVector3D>>& baseHoles, GeomTriangles& baseTriangles);
    /**
     * @brief makePointPairs    生成点对（就近原则）
     * @param points    点集
     * @param range     最大距离限制（若最近点距离超过限制，则点对为空）
     * @param pointPairs    点对
     * @return
     */

    int makePointPairsNew(vector<QVector3D> points, double limit, Pair& pointPairs);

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
    int boundingRectangle(vector<QVector3D>& points, Polygon& polygon);
    /**
     * @brief generateBaseHoles     生成底筏孔洞
     * @param polygon       底筏轮廓
     * @param bottomPoints  支撑支撑点
     * @param baseHoles     孔洞（边缘点）
     * @return
     */
    int generateBaseHoles(Polygon& polygon, vector<QVector3D>& bottomPoints, std::vector<vector<QVector3D>>& projectHoleV,vector<vector<QVector3D>>& baseHoles);
    /**
     * @brief generateHoleCenters   生成孔洞圆心
     * @param polygon       底筏轮廓
     * @param bottomPoints  支撑点
     * @param centers       圆心
     * @return
     */
    int generateHoleCenters(Polygon& polygon, vector<QVector3D> bottomPoints, vector<QVector3D>& centers);
    /**
     * @brief generateHoleBounding  生成孔洞边缘点
     * @param center    圆心
     * @param radius    半径
     * @param edgeNum   边缘数
     * @param bounding  边缘点
     * @return
     */
    int generateHoleBounding(QVector3D center,float radius, int edgeNum, vector<QVector3D>& bounding);
    /**
     * @brief generateUpBottomBoundary  生成上底面轮廓
     * @param polygon   原有轮廓
     * @param upBoundary    上底面轮廓
     * @return
     */
    int generateUpBottomBoundaryForConvexHullBase(Polygon &polygon, double offsetDis, Polygon& output);
    int generateUpBottomBoundaryForRectangleBase(Polygon& polygon, Polygon& upBoundary);
    int generateUpBottomBoundaryForConvexHullBase(Polygon& polygon, Polygon& upBoundary);
    int generateUpBottomBoundaryForRectangleBase(Polygon &polygon, double offsetDis, Polygon& output);
    int generateUpBottomBoundaryForProjArea(Polygon &polygon, double offsetDis, Polygon& output);
    int generateUpBottomBoundaryForProjArea(Polygon& polygon, Polygon& upBoundary);
    /**
     * @brief expandPolygon 轮廓延展
     * @param polygon       轮廓
     * @param offset        延展距离（正值外扩，负值内缩）
     * @param expandPoly    拓展后轮廓
     * @return
     */
    int expandPolygon(Polygon polygon, float offset, Polygon& expandPoly);
    /**
     * @brief generateShadowPoints  生成模型投影点集
     * @param rangeBox  点集范围
     * @param points    投影点集
     * @return
     */
    int generateShadowPoints(vector<QVector3D> rangeBox, vector<QVector3D>& points,vector<QVector3D>& pointsNoCollV);

    int removeAcutePoints(Polygon &polygon);

    int offset_contours(Polygon &polygon, double offsetDis, Polygon&outputs);
    void caculHoleProjectPoints(int type,vector<QVector3D>range, vector<QVector3D>& pointsNoCollV,std::vector<vector<QVector3D>>& pointsNoCollVV);
    void caculModelProjectHole(float offset, std::vector<vector<QVector3D>>&  pointsNoCollVV,std::vector<vector<QVector3D>>& projectHoleV);
    void expandPolygen(vector<QVector3D>& contoursA,float offset,std::vector<QVector3D>& polyOut);
    void filterBottomPoint(vector<QVector3D>& bottomPointsIn,std::vector<vector<QVector3D>>& projectHoleV,vector<QVector3D>& bottomPointsOut);
    int addSlotComponent(Polygon&  upOffsetConvex,Polygon&  upConvex,Polygon&  downConvex, GeomTriangles& baseTriangles);
    void connetTwoLine(std::vector<int>& downPolyPointIndexV,std::vector<int>& upPolyPointIndexV,GeomTriangles& baseTriangles);// 两个逆时针线，缝合出一个外侧看过去是正面的面片集合
    bool interpolateSlotPolygon(Polygon& convex,Polygon& downConvex,Polygon& upConvex,Polygon& convexOut,Polygon& downConvexOut,Polygon& upConvexOut);


private:
    TreeSupportConfig::SupportParaBase m_baseConfig;
    BaseHoleConfig m_baseHoleConfig;
    TreeSupportCollisionHelper* m_collisionCheckHelpler;
    vector<QVector3D> m_modelPrjPts;
    vector<QVector3D> m_holeProjectPts;
    float m_step = 0.5f; //0.5f;
};

} // namespace ACSlicer

#endif // !_SUPPORT_BASE_H_
