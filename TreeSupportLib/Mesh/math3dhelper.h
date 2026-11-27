#ifndef MATH3DHELPER_H
#define MATH3DHELPER_H

#include <vector>
#include <QVector3D>
#include <QVector2D>
#include "meshDef.h"
#include <math.h>
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif

enum CrossPointPosT {
    inTrig = 0,
    onEdge,
    outTrig,
};

typedef struct faceExp2_ {
    double a;
    double b;
    double c;
    double d;
} FaceExp2;

class Math3DHelper
{
public:
    class BoundingBox {public: QVector2D _min, _max; };
    Math3DHelper();
    static float angleToRadian(const float angle);
    static float radianToAngle(const float radian);

    static double distance(const OpenMesh::Vec3d &p);
    static float distance(const OpenMesh::Vec3f &p);
    static double distance(const QVector3D &p);
    static double distance(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2);
    static double distance(const QVector3D& p1, const QVector3D &p2);
    static double distanceInXY(const QVector3D& p1, const QVector3D &p2);
    static double distanceInXY(const OpenMesh::Vec3d& p1, const OpenMesh::Vec3d &p2);
    static double distanceInXY(const OpenMesh::Vec3f& p1, const OpenMesh::Vec3f &p2);

    static float distance(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2);
    static double distanceSquare(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2);
    static double distanceSquare(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2);
    static double distanceSquare(const QVector3D &p1, const QVector3D &p2);

    static double calOpenLineLen(const std::vector<QVector3D>& line);
    static double calCloseLineLen(const std::vector<QVector3D>& line);
    static bool getPointOnLineByStep(float stepDis,int num,std::vector<QVector3D>& path,std::vector<QVector3D>& stepPointVOut);
    static bool getPointOnLineByStep(float stepDis,int num,std::vector<QVector3D>& pathXY,std::vector<QVector3D>& pathXYZ,std::vector<QVector3D>& stepPointVOut);

    static bool pointOnLine(const OpenMesh::Vec3d &p1,
                            const OpenMesh::Vec3d &p2,
                            const OpenMesh::Vec3d &p);
    static bool pointOnLine(const OpenMesh::Vec3f &p1,
                            const OpenMesh::Vec3f &p2,
                            const OpenMesh::Vec3f &p);
    static bool pointOnLine(const QVector3D &p1,
                            const QVector3D &p2,
                            const QVector3D &p);
    static bool pointOnLineWithBigError(const OpenMesh::Vec3f& p1,
        const OpenMesh::Vec3f& p2,
        const OpenMesh::Vec3f& p);

    static void getVertex(const MyMesh &mesh, const OpenMesh::FaceHandle &face,
                   std::vector<OpenMesh::VertexHandle> &vhandles);

    static bool getVerticalPoint(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2,
                                 const OpenMesh::Vec3d &p, OpenMesh::Vec3d &pCross);
    static bool getVerticalPoint(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2,
                                 const OpenMesh::Vec3f &p, OpenMesh::Vec3f &pCross);

    //p1为射线上一点
    //normal为射线的方向
    //p为射线外一点
    //返回垂直投影点
    static OpenMesh::Vec3d getVerticalPoint(
            const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &normal,
            const OpenMesh::Vec3d &p);
    static OpenMesh::Vec3f getVerticalPoint(
            const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &normal,
            const OpenMesh::Vec3f &p);

    static OpenMesh::Vec3d getNormal(const OpenMesh::Vec3d &p1,
                                     const OpenMesh::Vec3d &p2,
                                     const OpenMesh::Vec3d &p3);

    static OpenMesh::Vec3f getNormal(const OpenMesh::Vec3f &p1,
                                     const OpenMesh::Vec3f &p2,
                                     const OpenMesh::Vec3f &p3);
    static QVector3D getNormal(const QVector3D &p1,
                                      const QVector3D &p2, const QVector3D &p3);

    static bool getCrossPoint(const QVector3D &line1P1,
                              const QVector3D &line1P2,
                              const QVector3D &line2P1,
                              const QVector3D &line2P2,
                              QVector3D &intersectP);

    static bool getCrossPoint(const OpenMesh::Vec3d &p1,
                              const OpenMesh::Vec3d &p2,
                              const OpenMesh::Vec3d &p3,
                              const OpenMesh::Vec3d &p4,
                              OpenMesh::Vec3d &p, double &num);

    static bool getCrossPointWithSeg(const OpenMesh::Vec3d &p1,
                                     const OpenMesh::Vec3d &p2,
                                     const OpenMesh::Vec3d &p3,
                                     const OpenMesh::Vec3d &p4,
                                     OpenMesh::Vec3d &p, double &num);

    static bool getCross(const OpenMesh::Vec3d &pSeg1,
                         const OpenMesh::Vec3d &pSeg2,
                         const OpenMesh::Vec3d &pStr1,
                         const OpenMesh::Vec3d &pStr2,
                         OpenMesh::Vec3d &pCross,
                         CrossPointPosT &crossShorter);

    static bool samePoint(const OpenMesh::Vec3d &p1,
                          const OpenMesh::Vec3d &p2);
    static bool samePoint2(const OpenMesh::Vec3d &p1,
                          const OpenMesh::Vec3d &p2);
    static bool sameQVector3DPoint(const QVector3D &p1,
                              const QVector3D &p2);
    static bool sameTriangle(const QVector3D tri1p0,const QVector3D tri1p1,const QVector3D tri1p2, const QVector3D tri2p0,const QVector3D tri2p1,const QVector3D tri2p2 );


    static double dotProduct(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2);
    static double dotProduct(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2);
    static double dotProduct(const QVector3D &p1, const QVector3D &p2);
    static OpenMesh::Vec3d crossProduct(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2);
    static OpenMesh::Vec3f crossProduct(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2);
    static double calTriangleArea(const OpenMesh::Vec3d &p1,const OpenMesh::Vec3d &p2, const OpenMesh::Vec3d &p3);
    static double calTriangleArea(const OpenMesh::Vec3f &p1,const OpenMesh::Vec3f &p2, const OpenMesh::Vec3f &p3);

    static QVector3D crossProduct(const QVector3D &p1, const QVector3D &p2);

    static double lengthSquared(const OpenMesh::Vec3d &p);
    static double lengthSquared(const OpenMesh::Vec3f &p);
    static double length(const OpenMesh::Vec3d &p);

    static double getCosValue(const OpenMesh::Vec3d &line1, const OpenMesh::Vec3d &line2);
    static float getCosValue(const OpenMesh::Vec3f &line1, const OpenMesh::Vec3f &line2);
    static bool sameDirWithNormal(const OpenMesh::Vec3d &line1,
                                  const OpenMesh::Vec3d &line2,
                                  const OpenMesh::Vec3d &normal);
    static bool sameDirWithNormal(const OpenMesh::Vec3f &line1,
                                  const OpenMesh::Vec3f &line2,
                                  const OpenMesh::Vec3f &normal);
    static bool getCenterPointOfCircle(std::vector<OpenMesh::Vec3d>& pt, OpenMesh::Vec3d& centerpoint);
    static bool getCenterPointOfCircle(std::vector<OpenMesh::Vec3f>& pt, OpenMesh::Vec3f& centerpoint);
    static bool isTriCircumcircleHasVert(OpenMesh::Vec3d& triV0, OpenMesh::Vec3d& triV1,OpenMesh::Vec3d& triV2,OpenMesh::Vec3d p);
    static bool isTriCircumcircleHasVert(OpenMesh::Vec3f& triV0, OpenMesh::Vec3f& triV1,OpenMesh::Vec3f& triV2,OpenMesh::Vec3f p);

    static bool getCrossPointFromCrayToCircle(OpenMesh::Vec3d& circleCenter,double& ballR,OpenMesh::Vec3d& crayOriginalP,OpenMesh::Vec3d& crayDir,std::vector<OpenMesh::Vec3d>& outCrossPVec);
    static bool getCrossPointFromCrayToCircle(OpenMesh::Vec3f& circleCenter,double& ballR,OpenMesh::Vec3f& crayOriginalP,OpenMesh::Vec3f& crayDir,std::vector<OpenMesh::Vec3f>& outCrossPVec);

    static bool getCrossPointFromCrayToCircle(OpenMesh::Vec3d& circleCenter,double ballR,OpenMesh::Vec3d& crayOriginalP,OpenMesh::Vec3d& crayDir,OpenMesh::Vec3d& outCrossP);
    static bool getCrossPointFromCrayToCircle(OpenMesh::Vec3f& circleCenter,double ballR,OpenMesh::Vec3f& crayOriginalP,OpenMesh::Vec3f& crayDir,OpenMesh::Vec3f& outCrossP);

    static bool IsSameSide(OpenMesh::Vec3d& p1,OpenMesh::Vec3d& p2, OpenMesh::Vec3d& lineStartP,OpenMesh::Vec3d& lineEndP);
    static bool IsSameSide(OpenMesh::Vec3f& p1,OpenMesh::Vec3f& p2, OpenMesh::Vec3f& lineStartP,OpenMesh::Vec3f& lineEndP);

    static bool IsSameSide(QVector3D& p1,QVector3D& p2, QVector3D& lineStartP,QVector3D& lineEndP);

    static bool IsPointInTriangle(OpenMesh::Vec3d& p, OpenMesh::Vec3d& a,OpenMesh::Vec3d& b,OpenMesh::Vec3d& c);
    static bool IsPointInTriangle(OpenMesh::Vec3f& p, OpenMesh::Vec3f& a,OpenMesh::Vec3f& b,OpenMesh::Vec3f& c);
    static bool IsPointIn3DTriangle(const OpenMesh::Vec3d& p, const OpenMesh::Vec3d& a,const OpenMesh::Vec3d& b,const OpenMesh::Vec3d& c,float error=1e-6);
    static bool IsPointIn3DTriangle(const OpenMesh::Vec3f& p, const OpenMesh::Vec3f& a,const OpenMesh::Vec3f& b,const OpenMesh::Vec3f& c,float error=1e-6);

    static float projectedZArea(std::vector<QVector3D>& contour);
    static bool orientPath(std::vector<QVector3D>& contour);

    static BoundingBox getBoundingBox(const std::vector<QVector3D>& contour);
    static double judgePolylineElipse( const std::vector<QVector3D>& polyline);
    static bool getRoundPointVec(OpenMesh::Vec3d centerP,OpenMesh::Vec3d dir,float circleR,int port,std::vector<OpenMesh::Vec3d>& roundPointVec);
    static bool getRoundPointVec(OpenMesh::Vec3f centerP,OpenMesh::Vec3f dir,float circleR,int port,std::vector<OpenMesh::Vec3f>& roundPointVec);

    static bool getRoundLine(OpenMesh::Vec3d centerP1,float circleR1,OpenMesh::Vec3d centerP2,float circleR2,OpenMesh::Vec3d dir,int port,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& roundLineVec);
    static bool getRoundLine(OpenMesh::Vec3f centerP1,float circleR1,OpenMesh::Vec3f centerP2,float circleR2,OpenMesh::Vec3f dir,int port,std::vector<std::pair<OpenMesh::Vec3f,OpenMesh::Vec3f>>& roundLineVec);

    static bool getRoundAndCrossLine(OpenMesh::Vec3d centerP1,float circleR1,OpenMesh::Vec3d centerP2,float circleR2,OpenMesh::Vec3d dir,int port,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& roundLineVec,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& crossLineVec);
    static bool getRoundAndCrossLine(OpenMesh::Vec3f centerP1,float circleR1,OpenMesh::Vec3f centerP2,float circleR2,OpenMesh::Vec3f dir,int port,std::vector<std::pair<OpenMesh::Vec3f,OpenMesh::Vec3f>>& roundLineVec,std::vector<std::pair<OpenMesh::Vec3f,OpenMesh::Vec3f>>& crossLineVec);

    static void getLinePoint(OpenMesh::Vec3d pFrom,OpenMesh::Vec3d pTo,std::vector<QVector3D>& linePointVec);
    static void getLinePoint(OpenMesh::Vec3f pFrom,OpenMesh::Vec3f pTo,std::vector<QVector3D>& linePointVec);
    static void getLinePoint(OpenMesh::Vec3f pFrom,OpenMesh::Vec3f pTo,float step,std::vector<QVector3D>& linePointVec);

    static void getLinePoint(OpenMesh::Vec3d pFrom,OpenMesh::Vec3d pTo,std::vector<OpenMesh::Vec3d>& linePointVec);
    static void getLinePoint(OpenMesh::Vec3f pFrom,OpenMesh::Vec3f pTo,std::vector<OpenMesh::Vec3f>& linePointVec);
    static void getLinePoint(QVector3D pFrom,QVector3D pTo,std::vector<QVector3D>& linePointVec);
    static void getLinePointWithNOStart(QVector3D pFrom,QVector3D pTo,float step,std::vector<QVector3D>& linePointVec);
    static void getLinePointNoWithStartEndP(QVector3D pFrom,QVector3D pTo,float step,std::vector<QVector3D>& linePointVec);

    static bool getRangePointVec(std::vector<QVector3D> range,OpenMesh::Vec3d dir,float step,std::vector<OpenMesh::Vec3d>& rangePointVec);
    static bool getRangePointVec(std::vector<QVector3D> range,OpenMesh::Vec3f dir,float step,std::vector<OpenMesh::Vec3f>& rangePointVec);

    static bool getCrossPointFromLineAndPlane(QVector3D lineDir,QVector3D pOnLine,QVector3D faceNormal,QVector3D pOnFace);
    static bool getFaceExp(const MyMesh &mesh,
                                         const OpenMesh::FaceHandle &face, FaceExp2 &exp);
    static bool getFaceExp(OpenMesh::Vec3d fNor,
                    const OpenMesh::Vec3d pointOnFace, FaceExp2 &exp);
    static bool getFaceExp(OpenMesh::Vec3f fNor,
                           const OpenMesh::Vec3f pointOnFace, FaceExp2 &exp);
    static bool getCrossPointOnFace(
        const FaceExp2 &face, const OpenMesh::Vec3d &nor,
        const OpenMesh::Vec3d &p1,
        OpenMesh::Vec3d &p2);
    static bool getCrossPointOnFace(
        const FaceExp2 &face, const OpenMesh::Vec3f &nor,
        const OpenMesh::Vec3f &p1,
        OpenMesh::Vec3f &p2);
    static bool getCrossPointOnFace(
        OpenMesh::Vec3d fNor,
        const OpenMesh::Vec3d pointOnFace, const OpenMesh::Vec3d &lineNor,
        const OpenMesh::Vec3d &p1,
        OpenMesh::Vec3d &pCross);
    static bool getCrossPointOnFace(
        OpenMesh::Vec3f fNor,
        const OpenMesh::Vec3f pointOnFace, const OpenMesh::Vec3f &lineNor,
        const OpenMesh::Vec3f &p1,
        OpenMesh::Vec3f &pCross);

    static bool lineIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    static bool lineIntersectWithError(QVector3D a, QVector3D b, QVector3D c, QVector3D d,float r);

    static QVector3D slightDirAddCacul(QVector3D& originalCompIn,QVector3D& p,QVector3D& q,float scale = 1e-5f);
    static QVector3D slightDirDecreaseCacul(QVector3D& originalCompIn,QVector3D& p,QVector3D& q,float scale = 1e-5f);
    static Traits::Point slightDirAddCacul(Traits::Point& originalCompIn,Traits::Point& p,Traits::Point& q,float scale = 1e-5f);
    static Traits::Point slightDirDecreaseCacul(Traits::Point& originalCompIn,Traits::Point& p,Traits::Point& q,float scale = 1e-5f);


private:
    static bool boundingBoxIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    static bool lineSegmentCross(QVector3D a, QVector3D b, QVector3D c, QVector3D d);

};

#endif // MATH3DHELPER_H
