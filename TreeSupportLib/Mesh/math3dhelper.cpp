#include "math3dhelper.h"
#include <cmath>
#include <QVector3D>
#include "math.h"
#include <QQuaternion>
#include <QMatrix4x4>
#include "qquaternion.h"
Math3DHelper::Math3DHelper()
{

}
float Math3DHelper::angleToRadian(const float angle)
{
    return (angle/180.0)*3.1415926;
}
float Math3DHelper::radianToAngle(const float radian)
{
    return (radian/3.1415926)*180.0;
}

double Math3DHelper::distance(const OpenMesh::Vec3d &p)
{
    return sqrt((p[0]) * (p[0]) + (p[1]) * (p[1]) + (p[2]) * (p[2]));
}
double Math3DHelper::distance(const QVector3D &p)
{
    return std::sqrt((p[0]) * (p[0]) + (p[1]) * (p[1]) + (p[2]) * (p[2]));
}

float Math3DHelper::distance(const OpenMesh::Vec3f &p)
{
    return sqrtf((p[0]) * (p[0]) + (p[1]) * (p[1]) + (p[2]) * (p[2]));
}

double Math3DHelper::distance(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2)
{
   return std::sqrt((p1[0] - p2[0]) * (p1[0] - p2[0])  +
           (p1[1] - p2[1]) * (p1[1] - p2[1])  +
           (p1[2] - p2[2]) * (p1[2] - p2[2]));
}

double Math3DHelper::distance(const QVector3D& p1, const QVector3D &p2)
{
   return std::sqrt((p1[0] - p2[0]) * (p1[0] - p2[0])  +
           (p1[1] - p2[1]) * (p1[1] - p2[1])  +
           (p1[2] - p2[2]) * (p1[2] - p2[2]));
}
double Math3DHelper::distanceInXY(const QVector3D& p1, const QVector3D &p2)
{
   return std::sqrt((p1[0] - p2[0]) * (p1[0] - p2[0])  +
                    (p1[1] - p2[1]) * (p1[1] - p2[1])
                        );
}
double Math3DHelper::distanceInXY(const OpenMesh::Vec3d& p1, const OpenMesh::Vec3d &p2)
{
    return std::sqrt((p1[0] - p2[0]) * (p1[0] - p2[0])  +
                     (p1[1] - p2[1]) * (p1[1] - p2[1])
                     );
}
double Math3DHelper::distanceInXY(const OpenMesh::Vec3f& p1, const OpenMesh::Vec3f &p2)
{
    return std::sqrt((p1[0] - p2[0]) * (p1[0] - p2[0])  +
                     (p1[1] - p2[1]) * (p1[1] - p2[1])
                     );
}
double Math3DHelper::distanceSquare(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2)
{
   return (p1[0] - p2[0]) * (p1[0] - p2[0])  +
           (p1[1] - p2[1]) * (p1[1] - p2[1])  +
           (p1[2] - p2[2]) * (p1[2] - p2[2]);
}
double Math3DHelper::distanceSquare(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2)
{
    return (p1[0] - p2[0]) * (p1[0] - p2[0])  +
           (p1[1] - p2[1]) * (p1[1] - p2[1])  +
           (p1[2] - p2[2]) * (p1[2] - p2[2]);
}
double Math3DHelper::distanceSquare(const QVector3D &p1, const QVector3D &p2)
{
   return (p1[0] - p2[0]) * (p1[0] - p2[0])  +
           (p1[1] - p2[1]) * (p1[1] - p2[1])  +
           (p1[2] - p2[2]) * (p1[2] - p2[2]);
}

float Math3DHelper::distance(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2)
{
   return sqrtf((p1[0] - p2[0]) * (p1[0] - p2[0])  +
           (p1[1] - p2[1]) * (p1[1] - p2[1])  +
           (p1[2] - p2[2]) * (p1[2] - p2[2]));
}
bool Math3DHelper::getPointOnLineByStep(float stepDisXY,int num,std::vector<QVector3D>& pathXY,std::vector<QVector3D>& stepPointVOut)
{
    float oneStepSumLen =0.f;
    float sumLen = 0.f;
    float pathLen = Math3DHelper::calOpenLineLen(pathXY);
    int curLineIndex = 0;
    QVector3D curPos = pathXY[0];
    stepPointVOut.push_back(curPos);
    while(true)
    {
        QVector3D lineEndQ = pathXY[curLineIndex+1];
        float curLineRemainLen = distance(curPos,lineEndQ);//curPos落在curLine上
        if( (oneStepSumLen+curLineRemainLen) > stepDisXY) //取 curLine 中的一个点 ， oneStepSumLen 一定是小于等于 stepDisXY
        {
            float needLen = stepDisXY - oneStepSumLen;//从 curPos 位置寻找一个 needLen 长度的线段，终点作为新的 curPos
            QVector3D dirTemp = lineEndQ - curPos;
            dirTemp.normalize();
            QVector3D nextPos = curPos + needLen*dirTemp;
            curPos = nextPos; //新的curPos仍然落在 curline 上
            stepPointVOut.push_back(curPos);
            oneStepSumLen = 0.f;
            if(distance(curPos,pathXY[pathXY.size()-1]) < 1e-5) // curPos 已经是path 的最后一个点
            {
                break; //遍历到了最后那个点
            }


        }
        else //小于等于stepDisXY，   取 curLine中的末尾点作为新的 curPos,并更新 curlineIndex,
        {
            oneStepSumLen += curLineRemainLen;
            curLineIndex++;
            if(curLineIndex >= (pathXY.size()-1)) //遍历完了整条path
            {
                stepPointVOut.push_back(pathXY[pathXY.size()-1]);//path的最后一个点加入
                break;
            }
            else
            {
                curPos = pathXY[curLineIndex]; //curLineIndex序号线段的起点,也是上一段的末尾点
            }
        }
    }

    return true;
}
//pathXY 是 pathXYZ 的投影
bool Math3DHelper::getPointOnLineByStep(float stepDisXY,int num,std::vector<QVector3D>& pathXY,std::vector<QVector3D>& pathXYZ,std::vector<QVector3D>& stepPointVOut)
{
    float oneStepSumLen =0.f;
    float sumLen = 0.f;
    float pathLen = Math3DHelper::calOpenLineLen(pathXY);
    int curLineIndex = 0;
    QVector3D curPos = pathXY[0];
    QVector3D curPosZ =  curPos;
    curPosZ[2] = pathXYZ[0].z();
    stepPointVOut.push_back(curPosZ);
    while(true)
    {
        QVector3D lineEndQ = pathXY[curLineIndex+1];
        float curLineRemainLen = distance(curPos,lineEndQ);//curPos落在curLine上
        if( (oneStepSumLen+curLineRemainLen) > stepDisXY) //取 curLine 中的一个点 ， oneStepSumLen 一定是小于等于 stepDisXY
        {
            float needLen = stepDisXY - oneStepSumLen;//从 curPos 位置寻找一个 needLen 长度的线段，终点作为新的 curPos
            QVector3D dirTemp = lineEndQ - curPos;
            dirTemp.normalize();
            QVector3D nextPos = curPos + needLen*dirTemp;
            curPos = nextPos; //新的curPos仍然落在 curline 上
            //计算curPos 的z坐标
            float curLineRemainLenNew = distance(curPos,lineEndQ);
            float lineLen = distance(pathXY[curLineIndex],lineEndQ);
            float scale = 1.f - curLineRemainLenNew/lineLen;
            float zValue = pathXYZ[curLineIndex][2] + scale*(pathXYZ[curLineIndex+1][2]-pathXYZ[curLineIndex][2]);
            QVector3D curPosZ =  curPos;
            curPosZ[2] = zValue;
            stepPointVOut.push_back(curPosZ);
            oneStepSumLen = 0.f;
            if(distance(curPos,pathXY[pathXY.size()-1]) < 1e-5) // curPos 已经是path 的最后一个点
            {
                break; //遍历到了最后那个点
            }


        }
        else //小于等于stepDisXY，   取 curLine中的末尾点作为新的 curPos,并更新 curlineIndex,
        {
            oneStepSumLen += curLineRemainLen;
            curLineIndex++;
            if(curLineIndex >= (pathXY.size()-1)) //遍历完了整条path
            {
                curPos = pathXY[pathXY.size()-1];
                QVector3D curPosZ =  curPos;
                curPosZ[2] = pathXYZ[pathXY.size()-1].z();
                stepPointVOut.push_back(curPosZ);//path的最后一个点加入
                break;
            }
            else
            {
                curPos = pathXY[curLineIndex]; //curLineIndex序号线段的起点,也是上一段的末尾点
            }
        }
    }

    return true;
}

double Math3DHelper::calOpenLineLen( const std::vector<QVector3D>& line)
{

    if(line.size() < 2)
        return 0;
    double length = 0;
    for(int i=0;i<(line.size()-1);i++)
    {
        length += Math3DHelper::distance(line[i],line[i+1]);
    }
    return length;

}
double Math3DHelper::calCloseLineLen(const std::vector<QVector3D>& line)
{

    if(line.size() < 2)
        return 0;
    double length = 0;
    for(int i=0;i<(line.size()-1);i++)
    {
        length += Math3DHelper::distance(line[i],line[i+1]);
    }
    length += Math3DHelper::distance(line[line.size()-1],line[0]);
    return length;
}

double Math3DHelper::dotProduct(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2)
{
    return p1[0] * p2[0] + p1[1] * p2[1] + p1[2] * p2[2];
}
double Math3DHelper::dotProduct(const QVector3D &p1, const QVector3D &p2)
{
    return p1[0] * p2[0] + p1[1] * p2[1] + p1[2] * p2[2];
}

double Math3DHelper::dotProduct(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2)
{
    return (double)p1[0] *(double) p2[0] + (double)p1[1] * (double)p2[1] + (double)p1[2] * (double)p2[2];
}

OpenMesh::Vec3d Math3DHelper::crossProduct(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2)
{
    return { p1[1] * p2[2] - p1[2] * p2[1],
             p1[2] * p2[0] - p1[0] * p2[2],
             p1[0] * p2[1] - p1[1] * p2[0] };
}
QVector3D Math3DHelper::crossProduct(const QVector3D &p1, const QVector3D &p2)
{
    return { p1[1] * p2[2] - p1[2] * p2[1],
             p1[2] * p2[0] - p1[0] * p2[2],
             p1[0] * p2[1] - p1[1] * p2[0] };
}
OpenMesh::Vec3f Math3DHelper::crossProduct(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2)
{
    return { p1[1] * p2[2] - p1[2] * p2[1],
             p1[2] * p2[0] - p1[0] * p2[2],
             p1[0] * p2[1] - p1[1] * p2[0] };
}

double Math3DHelper::calTriangleArea(const OpenMesh::Vec3d &p1,
                                 const OpenMesh::Vec3d &p2,
                                 const OpenMesh::Vec3d &p3)
{
    OpenMesh::Vec3d edg1 = p2-p1;
    OpenMesh::Vec3d edg2 = p3-p1;
    OpenMesh::Vec3d areaDir = crossProduct(edg1,edg2);
    return areaDir.length()/2.0f;
}
double Math3DHelper::calTriangleArea(const OpenMesh::Vec3f &p1,
                                     const OpenMesh::Vec3f &p2,
                                     const OpenMesh::Vec3f &p3)
{
    OpenMesh::Vec3f edg1 = p2-p1;
    OpenMesh::Vec3f edg2 = p3-p1;
    OpenMesh::Vec3f areaDir = crossProduct(edg1,edg2);
    return areaDir.length()/2.0f;
}

double Math3DHelper::lengthSquared(const OpenMesh::Vec3d &p)
{
    return p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
}
double Math3DHelper::lengthSquared(const OpenMesh::Vec3f &p)
{
    return p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
}

double Math3DHelper::length(const OpenMesh::Vec3d &p) {
    return sqrt(lengthSquared(p));
}

bool Math3DHelper::pointOnLine(const OpenMesh::Vec3d &p1,
                               const OpenMesh::Vec3d &p2,
                               const OpenMesh::Vec3d &p)
{
    float d = distance(p1, p2);
    float d1 = distance(p1, p);
    float d2 = distance(p2, p);

    return std::abs(d1 + d2 - d) < 0.00001f;
}

bool Math3DHelper::pointOnLine(const OpenMesh::Vec3f &p1,
                               const OpenMesh::Vec3f &p2,
                               const OpenMesh::Vec3f &p)
{
    float d = distance(p1, p2);
    float d1 = distance(p1, p);
    float d2 = distance(p2, p);

    return std::abs(d1 + d2 - d) < 0.00001f;
}
bool Math3DHelper::pointOnLineWithBigError(const OpenMesh::Vec3f& p1,
    const OpenMesh::Vec3f& p2,
    const OpenMesh::Vec3f& p)
{
    float d = distance(p1, p2);
    float d1 = distance(p1, p);
    float d2 = distance(p2, p);

    return std::abs(d1 + d2 - d) < 0.00001f;
}
bool Math3DHelper::pointOnLine(const QVector3D &p1,
                               const QVector3D &p2,
                               const QVector3D &p)
{
    float d = distance(p1, p2);
    float d1 = distance(p1, p);
    float d2 = distance(p2, p);

    return std::abs(d1 + d2 - d) < 0.00001f;
}

void Math3DHelper::getVertex(const MyMesh &mesh, const OpenMesh::FaceHandle &face,
               std::vector<OpenMesh::VertexHandle> &vhandles)
{
    vhandles.clear();
    vhandles.reserve(3);
    for(auto v : mesh.fv_range(face)) {
      vhandles.push_back(v);
    }
}

bool Math3DHelper::getVerticalPoint(const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &p2,
                      const OpenMesh::Vec3d &p, OpenMesh::Vec3d &pCross)
{
    OpenMesh::Vec3d p21 = p1 - p2;
    OpenMesh::Vec3d pp1 = p - p1;

    double u = dotProduct(pp1, p21) / lengthSquared(p21);

    pCross = p1 + u * p21;
    return true;
}
bool Math3DHelper::getVerticalPoint(const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &p2,
                                    const OpenMesh::Vec3f &p, OpenMesh::Vec3f &pCross)
{
    OpenMesh::Vec3f p21 = p1 - p2;
    OpenMesh::Vec3f pp1 = p - p1;

    double u = dotProduct(pp1, p21) / lengthSquared(p21);

    pCross = p1 + u * p21;
    return true;
}
//得到点 p在 经过p1点且向量为 normal 的线上的投影点
OpenMesh::Vec3d Math3DHelper::getVerticalPoint(
        const OpenMesh::Vec3d &p1, const OpenMesh::Vec3d &normal,
        const OpenMesh::Vec3d &p)
{
    OpenMesh::Vec3d pp1 = p - p1;

    double u = dotProduct(pp1, normal) / lengthSquared(normal);

    return p1 + u * normal;
}
//点 p在 经过p1点且向量为 normal 的线上的投影点 q,将 q 返回
OpenMesh::Vec3f Math3DHelper::getVerticalPoint(
        const OpenMesh::Vec3f &p1, const OpenMesh::Vec3f &normal,
        const OpenMesh::Vec3f &p)
{
    return OpenMesh::Vec3f(getVerticalPoint(OpenMesh::Vec3d(p1),
                            OpenMesh::Vec3d(normal), OpenMesh::Vec3d(p)));
}

OpenMesh::Vec3d Math3DHelper::getNormal(const OpenMesh::Vec3d &p1,
                                  const OpenMesh::Vec3d &p2, const OpenMesh::Vec3d &p3)
{
    OpenMesh::Vec3d normal = crossProduct(p2 - p1, p3 - p1);
    double l = length(normal);
    if(l < DBL_EPSILON) return normal;
    normal /= l;
    return normal;
}
QVector3D Math3DHelper::getNormal(const QVector3D &p1,
                                  const QVector3D &p2, const QVector3D &p3)
{
    QVector3D normal = crossProduct(p2 - p1, p3 - p1);
    double l = normal.length();
    if(l < DBL_EPSILON) return normal;
    normal /= l;
    return normal;
}

OpenMesh::Vec3f Math3DHelper::getNormal(const OpenMesh::Vec3f &p1,
                                  const OpenMesh::Vec3f &p2, const OpenMesh::Vec3f &p3)
{
    return OpenMesh::Vec3f(getNormal(OpenMesh::Vec3d(p1),
                                     OpenMesh::Vec3d(p2), OpenMesh::Vec3d(p3)));
}

bool Math3DHelper::getCrossPoint(const QVector3D &p1, const QVector3D &p2,
                                 const QVector3D &p3, const QVector3D &p4,
                                 QVector3D &p)
{
    QVector3D v12 = p2 - p1;
    QVector3D v34 = p4 - p3;
    QVector3D v13 = p3 - p1;

    QVector3D s1 = QVector3D::crossProduct(v12, v34);
    QVector3D s2 = QVector3D::crossProduct(v13, v34);

    float num = QVector3D::dotProduct(s2, s1) / s1.lengthSquared();

    p = p1 + v12 * num;
    std::cout << num;
    return num >= -0.000001f;
}
//寻找p1p2  p3p4之间的交点，num必须大于0，即交点必须落在射线p3p4上，射线起点是 p3,？？？？未理解其中的的计算方式
//num 是对向量 （p3,p4）的比例
bool Math3DHelper::getCrossPoint(const OpenMesh::Vec3d &p1,
                                 const OpenMesh::Vec3d &p2,
                                 const OpenMesh::Vec3d &p3,
                                 const OpenMesh::Vec3d &p4,
                                 OpenMesh::Vec3d &p, double &num)
{
    OpenMesh::Vec3d v12 = p2 - p1;
    OpenMesh::Vec3d v34 = p4 - p3;
    OpenMesh::Vec3d v31 = p1 - p3;

    OpenMesh::Vec3d s1 = crossProduct(v34, v12); //cos<s1,s2> == 1
    OpenMesh::Vec3d s2 = crossProduct(v31, v12);

    num = dotProduct(s2, s1) / lengthSquared(s1); //==|s2|COS<s1,s2>/|s1| ==(sin<p3,p1> / sin<(p3,p0),(p1,p2)> )*v31/v34 ==p3p0/v34 == num

    p = p3 + v34 * num; // p4 要么在 p1p2p3三角形内部，要么在 三角形外部且在 p1p2下方，那么如果是在 p1p2线上怎么办？？？


    return num > 0; //num <0 时，投影点在 pcuurp 的上方，而不是在它的下方，什么时候会在上方？？？？
}
//num 是（p3,p4）的比例，但交点一定要落在 向量 （p1,p2） 内部
bool Math3DHelper::getCrossPointWithSeg(const OpenMesh::Vec3d &p1,
                                        const OpenMesh::Vec3d &p2,
                                        const OpenMesh::Vec3d &p3,
                                        const OpenMesh::Vec3d &p4,
                                        OpenMesh::Vec3d &p, double &num)
{
    //num 对 （p1,p2）的比例，（p3,p4)与（p1,p2）的交点落在 （p1,p2）上方，即p1端的延长线上，则num<0,为false
    if(!getCrossPoint(p3, p4, p1, p2, p, num))
    {

        return false;
    }
    //若 上述 num 》1，即落在 (p1,p2)的p2端的延长线上
    if(num > 1.000001)
    {
        return false;
    }
//num 对 （p3,p4）的比例 ，交点
     bool temp = getCrossPoint(p1, p2, p3, p4, p, num);
     return temp;
}
// 寻找pSeg1pSeg2  pStr1pStr2 之间的交点pCross，交点下落的位置关系crossShorter
//pStr1 是当前的摄影点，pStr2 是下一个在面片上的投影点， pseg1,pseg2 是当前投影点 的对边上的端点
bool Math3DHelper::getCross(const OpenMesh::Vec3d &pSeg1,
                            const OpenMesh::Vec3d &pSeg2,
                            const OpenMesh::Vec3d &pStr1,
                            const OpenMesh::Vec3d &pStr2,
                            OpenMesh::Vec3d &pCross,
                            CrossPointPosT &crossShorter)
{
    OpenMesh::Vec3d l1(pSeg1 - pStr1);
    OpenMesh::Vec3d l2(pStr2 - pStr1);
    OpenMesh::Vec3d l3(pSeg2 - pStr1);

    OpenMesh::Vec3d c1 = crossProduct(l1, l2);
    OpenMesh::Vec3d c2 = crossProduct(l2, l3);
    OpenMesh::Vec3d crossP;
    double num;

    if (dotProduct(c1, c2) < 0) return false;   //什么情况会这样？？从面片背后做投影，得到无效投影会发生到这吗？？

    if(!getCrossPoint(OpenMesh::Vec3d(pSeg1), OpenMesh::Vec3d(pSeg2),
                      OpenMesh::Vec3d(pStr1), OpenMesh::Vec3d(pStr2),
                      crossP, num)) return false;

    OpenMesh::Vec3d l0(crossP - pStr1);

    pCross = crossP;
    //l2： 当前投影点与下一个面片上的投影点的线段  l0: l2与 （pseg1，pseg2) 的交点，l2>l0 下一个投影点在面片外
    crossShorter = (l2.length() > l0.length()) ? CrossPointPosT::outTrig : CrossPointPosT::inTrig;
    // 分割比例为1 时，则下一个摄影点落在 pseg1.pseg2线条上。这里存在精度问题，可能有bug????
    if((num > 0.9999) &&(num < 1.0001)) crossShorter = CrossPointPosT::onEdge; //???这个if条件有问题，此处if条件会判断为 射影点落在点上
    return true;
}

bool Math3DHelper::samePoint(const OpenMesh::Vec3d &p1,
                          const OpenMesh::Vec3d &p2)
{
    //return (distance(p1, p2) < 0.0001f);
   bool res =  std::abs(p1[0]-p2[0]) <1e-12 && std::abs(p1[1]-p2[1]) <1e-12 &&std::abs(p1[2]-p2[2]) <1e-12;
   return res;
}
bool Math3DHelper::samePoint2(const OpenMesh::Vec3d &p1,
                          const OpenMesh::Vec3d &p2)
{
    //return (distance(p1, p2) < 0.0001f);
   bool res =  std::abs(p1[0]-p2[0]) <1e-4 && std::abs(p1[1]-p2[1]) <1e-4 &&std::abs(p1[2]-p2[2]) <1e-4;
   return res;
}
bool Math3DHelper::sameQVector3DPoint(const QVector3D &p1,
                          const QVector3D &p2)
{
    //return (distance(p1, p2) < 0.0001f);
   bool res =  std::abs(p1[0]-p2[0]) <1e-4 && std::abs(p1[1]-p2[1]) <1e-4 &&std::abs(p1[2]-p2[2]) <1e-4;
   return res;
}
bool Math3DHelper::sameTriangle(const QVector3D tri1p0,const QVector3D tri1p1,const QVector3D tri1p2, const QVector3D tri2p0,const QVector3D tri2p1,const QVector3D tri2p2 )
{
    if(sameQVector3DPoint(tri1p0,tri2p0))
    {
        if(sameQVector3DPoint(tri1p1,tri2p1) &&sameQVector3DPoint(tri1p2,tri2p2)  )
            return true;
    }
    else if(sameQVector3DPoint(tri1p0,tri2p1))
    {
        if(sameQVector3DPoint(tri1p1,tri2p2) &&sameQVector3DPoint(tri1p2,tri2p0)  )
            return true;
    }
    else if(sameQVector3DPoint(tri1p0,tri2p2))
    {
        if(sameQVector3DPoint(tri1p1,tri2p0) &&sameQVector3DPoint(tri1p2,tri2p1)  )
            return true;
    }
    return false;
}

double Math3DHelper::getCosValue(const OpenMesh::Vec3d &line1,
                                 const OpenMesh::Vec3d &line2)
{
    return Math3DHelper::dotProduct(
                OpenMesh::Vec3d(line1), OpenMesh::Vec3d(line2)) /
            ( Math3DHelper::distance(OpenMesh::Vec3d(line1)) * Math3DHelper::distance(OpenMesh::Vec3d(line2)) );

}

float Math3DHelper::getCosValue(const OpenMesh::Vec3f &line1,
                                const OpenMesh::Vec3f &line2)
{
    return static_cast<float>(getCosValue(OpenMesh::Vec3d(line1), OpenMesh::Vec3d(line2)));
}

//line1与line2的叉积，与normal的方向作比较，判断是否同侧，这里代码逻辑存在问题，判断不准确？？？？
//函数名字取得很差
bool Math3DHelper::sameDirWithNormal(const OpenMesh::Vec3d &line1,
                                     const OpenMesh::Vec3d &line2,
                                     const OpenMesh::Vec3d &normal)
{
    OpenMesh::Vec3d normal1 = crossProduct(line1, line2);
    double l1 = length(normal1);
    if(l1 < DBL_EPSILON) return false;
    normal1 /= l1; //单位向量

    OpenMesh::Vec3d normal2 = normal;
    double l2 = length(normal2);
    if(l2 < DBL_EPSILON) return false;
    normal2 /= l2; //normal2 单位向量

    return Math3DHelper::lengthSquared(OpenMesh::Vec3d(normal1 + normal2))
            < Math3DHelper::lengthSquared(OpenMesh::Vec3d(normal1));
}
//line1与line2的叉积，与normal的方向作比较，判断是否同侧
bool Math3DHelper::sameDirWithNormal(const OpenMesh::Vec3f &line1,
                                     const OpenMesh::Vec3f &line2,
                                     const OpenMesh::Vec3f &normal)
{
    return sameDirWithNormal(OpenMesh::Vec3d(line1), OpenMesh::Vec3d(line2),
                             OpenMesh::Vec3d(normal));
}
//p点与 triV1 ，triV2 共为一个三角面片,(triv0,triv1,triv2) 必须逆时针关系
bool Math3DHelper::isTriCircumcircleHasVert(OpenMesh::Vec3d& triV0, OpenMesh::Vec3d& triV1,OpenMesh::Vec3d& triV2,OpenMesh::Vec3d p)
{
    OpenMesh::Vec3d centerpoint;
    std::vector<OpenMesh::Vec3d> ptVec;
    ptVec.push_back(triV0);
    ptVec.push_back(triV1);
    ptVec.push_back(triV2);
    getCenterPointOfCircle(ptVec,centerpoint);
    OpenMesh::Vec3d verticalPoint;
    verticalPoint = getVerticalPoint(triV1,(triV2-triV1),p);
    OpenMesh::Vec3d triNormal = getNormal(triV0,triV1,triV2);
    OpenMesh::Vec3d extendNormal = crossProduct(triV2-triV1,triNormal);
    extendNormal = extendNormal.normalized();
    OpenMesh::Vec3d newP = verticalPoint+ distance(p,verticalPoint)*extendNormal;
	double dotValueTemp = Math3DHelper::dotProduct(newP- verticalPoint, p- verticalPoint);
    if(dotValueTemp <0)
    {
        dotValueTemp = dotValueTemp;
    }
    double centerTotriVerDis = distanceSquare(centerpoint,triV0);
    double centerToNewpVerDis = distanceSquare(centerpoint,newP);
    if(centerToNewpVerDis < centerTotriVerDis)
        return   true;
 return false;

}
bool Math3DHelper::isTriCircumcircleHasVert(OpenMesh::Vec3f& triV0, OpenMesh::Vec3f& triV1,OpenMesh::Vec3f& triV2,OpenMesh::Vec3f p)
{
    OpenMesh::Vec3f centerpoint;
    std::vector<OpenMesh::Vec3f> ptVec;
    ptVec.push_back(triV0);
    ptVec.push_back(triV1);
    ptVec.push_back(triV2);
    getCenterPointOfCircle(ptVec,centerpoint);
    OpenMesh::Vec3f verticalPoint;
    verticalPoint = getVerticalPoint(triV1,(triV2-triV1),p);
    OpenMesh::Vec3f triNormal = getNormal(triV0,triV1,triV2);
    OpenMesh::Vec3f extendNormal = crossProduct(triV2-triV1,triNormal);
    extendNormal = extendNormal.normalized();
    OpenMesh::Vec3f newP = verticalPoint+ distance(p,verticalPoint)*extendNormal;
    double dotValueTemp = Math3DHelper::dotProduct(newP- verticalPoint, p- verticalPoint);
    if(dotValueTemp <0)
    {
        dotValueTemp = dotValueTemp;
    }
    double centerTotriVerDis = distanceSquare(centerpoint,triV0);
    double centerToNewpVerDis = distanceSquare(centerpoint,newP);
    if(centerToNewpVerDis < centerTotriVerDis)
        return   true;
    return false;

}

bool Math3DHelper::getCenterPointOfCircle(std::vector<OpenMesh::Vec3d>& pt, OpenMesh::Vec3d& centerpoint)
{
    double a1, b1, c1, d1;
    double a2, b2, c2, d2;
    double a3, b3, c3, d3;

    double x1 = pt[0][0], y1 = pt[0][1], z1 = pt[0][2];
    double x2 = pt[1][0], y2 = pt[1][1], z2 = pt[1][2];
    double x3 = pt[2][0], y3 = pt[2][1], z3 = pt[2][2];

    a1 = (y1*z2 - y2*z1 - y1*z3 + y3*z1 + y2*z3 - y3*z2);
    b1 = -(x1*z2 - x2*z1 - x1*z3 + x3*z1 + x2*z3 - x3*z2);
    c1 = (x1*y2 - x2*y1 - x1*y3 + x3*y1 + x2*y3 - x3*y2);
    d1 = -(x1*y2*z3 - x1*y3*z2 - x2*y1*z3 + x2*y3*z1 + x3*y1*z2 - x3*y2*z1);

    a2 = 2 * (x2 - x1);
    b2 = 2 * (y2 - y1);
    c2 = 2 * (z2 - z1);
    d2 = x1 * x1 + y1 * y1 + z1 * z1 - x2 * x2 - y2 * y2 - z2 * z2;

    a3 = 2 * (x3 - x1);
    b3 = 2 * (y3 - y1);
    c3 = 2 * (z3 - z1);
    d3 = x1 * x1 + y1 * y1 + z1 * z1 - x3 * x3 - y3 * y3 - z3 * z3;

    centerpoint[0] = -(b1*c2*d3 - b1*c3*d2 - b2*c1*d3 + b2*c3*d1 + b3*c1*d2 - b3*c2*d1)
        /(a1*b2*c3 - a1*b3*c2 - a2*b1*c3 + a2*b3*c1 + a3*b1*c2 - a3*b2*c1);
    centerpoint[1] =  (a1*c2*d3 - a1*c3*d2 - a2*c1*d3 + a2*c3*d1 + a3*c1*d2 - a3*c2*d1)
        /(a1*b2*c3 - a1*b3*c2 - a2*b1*c3 + a2*b3*c1 + a3*b1*c2 - a3*b2*c1);
    centerpoint[2] = -(a1*b2*d3 - a1*b3*d2 - a2*b1*d3 + a2*b3*d1 + a3*b1*d2 - a3*b2*d1)
        /(a1*b2*c3 - a1*b3*c2 - a2*b1*c3 + a2*b3*c1 + a3*b1*c2 - a3*b2*c1);

    double dis0 = distance(centerpoint,pt[0]);
    double dis1 = distance(centerpoint,pt[1]);
    double dis2 = distance(centerpoint,pt[2]);
	double cha1 = std::abs(dis0 - dis1);
	double cha2 = std::abs(dis0 - dis2);
	if (cha1 > 0.001 || cha2 > 0.001)
	{
		cha1 = cha1;
	}

    return true;
}

bool Math3DHelper::getCenterPointOfCircle(std::vector<OpenMesh::Vec3f>& pt, OpenMesh::Vec3f& centerpoint)
{
    double a1, b1, c1, d1;
    double a2, b2, c2, d2;
    double a3, b3, c3, d3;

    double x1 = pt[0][0], y1 = pt[0][1], z1 = pt[0][2];
    double x2 = pt[1][0], y2 = pt[1][1], z2 = pt[1][2];
    double x3 = pt[2][0], y3 = pt[2][1], z3 = pt[2][2];

    a1 = (y1*z2 - y2*z1 - y1*z3 + y3*z1 + y2*z3 - y3*z2);
    b1 = -(x1*z2 - x2*z1 - x1*z3 + x3*z1 + x2*z3 - x3*z2);
    c1 = (x1*y2 - x2*y1 - x1*y3 + x3*y1 + x2*y3 - x3*y2);
    d1 = -(x1*y2*z3 - x1*y3*z2 - x2*y1*z3 + x2*y3*z1 + x3*y1*z2 - x3*y2*z1);

    a2 = 2 * (x2 - x1);
    b2 = 2 * (y2 - y1);
    c2 = 2 * (z2 - z1);
    d2 = x1 * x1 + y1 * y1 + z1 * z1 - x2 * x2 - y2 * y2 - z2 * z2;

    a3 = 2 * (x3 - x1);
    b3 = 2 * (y3 - y1);
    c3 = 2 * (z3 - z1);
    d3 = x1 * x1 + y1 * y1 + z1 * z1 - x3 * x3 - y3 * y3 - z3 * z3;

    centerpoint[0] = -(b1*c2*d3 - b1*c3*d2 - b2*c1*d3 + b2*c3*d1 + b3*c1*d2 - b3*c2*d1)
                     /(a1*b2*c3 - a1*b3*c2 - a2*b1*c3 + a2*b3*c1 + a3*b1*c2 - a3*b2*c1);
    centerpoint[1] =  (a1*c2*d3 - a1*c3*d2 - a2*c1*d3 + a2*c3*d1 + a3*c1*d2 - a3*c2*d1)
                     /(a1*b2*c3 - a1*b3*c2 - a2*b1*c3 + a2*b3*c1 + a3*b1*c2 - a3*b2*c1);
    centerpoint[2] = -(a1*b2*d3 - a1*b3*d2 - a2*b1*d3 + a2*b3*d1 + a3*b1*d2 - a3*b2*d1)
                     /(a1*b2*c3 - a1*b3*c2 - a2*b1*c3 + a2*b3*c1 + a3*b1*c2 - a3*b2*c1);

    double dis0 = distance(centerpoint,pt[0]);
    double dis1 = distance(centerpoint,pt[1]);
    double dis2 = distance(centerpoint,pt[2]);
    double cha1 = std::abs(dis0 - dis1);
    double cha2 = std::abs(dis0 - dis2);
    if (cha1 > 0.001 || cha2 > 0.001)
    {
        cha1 = cha1;
    }

    return true;
}

bool Math3DHelper::getCrossPointFromCrayToCircle(OpenMesh::Vec3d& circleCenter,double& ballR,OpenMesh::Vec3d& crayOriginalP,OpenMesh::Vec3d& crayDir,std::vector<OpenMesh::Vec3d>& outCrossPVec)
{
    double& a = circleCenter[0];
    double& b = circleCenter[1];
    double& c = circleCenter[2];
    double& m = crayOriginalP[0];
    double& n = crayOriginalP[1];
    double& t = crayOriginalP[2];
    double& d1 = crayDir[0];
    double& d2 = crayDir[1];
    double& d3 = crayDir[2];

    double factor_a = std::pow(d1,2)+std::pow(d2,2)+std::pow(d3,2);
    double factor_b = 2*(d1*(m-a)+d2*(n-b)+d3*(t-c));
    double factor_c = std::pow(m-a,2)+std::pow(n-b,2)+std::pow(t-c,2) - std::pow(ballR,2);
    double delt = std::pow(factor_b,2) - 4*factor_a*factor_c;
    if(delt < -1e-6) //方程无解
    {
        return false;
    }
    else if(std::abs(delt) < 1e-15) //方程只有一个解
    {
        double k = -factor_b/(2*factor_a);
        OpenMesh::Vec3d crossPoint(k*d1+m,k*d2+n,k*d3+t);
        outCrossPVec.push_back(std::move(crossPoint));
    }
    else  //方程两个解
    {
        double deltSqr = std::sqrt(delt);
        double k1 =  (-factor_b+deltSqr)/(2*factor_a);
        double k2 =  (-factor_b-deltSqr)/(2*factor_a);
        OpenMesh::Vec3d crossPoint1(k1*d1+m,k1*d2+n,k1*d3+t);
        OpenMesh::Vec3d crossPoint2(k2*d1+m,k2*d2+n,k2*d3+t);
        outCrossPVec.push_back(std::move(crossPoint1));
        outCrossPVec.push_back(std::move(crossPoint2));


    }
    return true;
}
bool Math3DHelper::getCrossPointFromCrayToCircle(OpenMesh::Vec3f& circleCenter,double& ballR,OpenMesh::Vec3f& crayOriginalP,OpenMesh::Vec3f& crayDir,std::vector<OpenMesh::Vec3f>& outCrossPVec)
{
    float& a = circleCenter[0];
    float& b = circleCenter[1];
    float& c = circleCenter[2];
    float& m = crayOriginalP[0];
    float& n = crayOriginalP[1];
    float& t = crayOriginalP[2];
    float& d1 = crayDir[0];
    float& d2 = crayDir[1];
    float& d3 = crayDir[2];

    float factor_a = std::pow(d1,2)+std::pow(d2,2)+std::pow(d3,2);
    float factor_b = 2*(d1*(m-a)+d2*(n-b)+d3*(t-c));
    float factor_c = std::pow(m-a,2)+std::pow(n-b,2)+std::pow(t-c,2) - std::pow(ballR,2);
    float delt = std::pow(factor_b,2) - 4*factor_a*factor_c;
    if(delt < -1e-6) //方程无解
    {
        return false;
    }
    else if(std::abs(delt) < 1e-15) //方程只有一个解
    {
        double k = -factor_b/(2*factor_a);
        OpenMesh::Vec3f crossPoint(k*d1+m,k*d2+n,k*d3+t);
        outCrossPVec.push_back(std::move(crossPoint));
    }
    else  //方程两个解
    {
        double deltSqr = std::sqrt(delt);
        double k1 =  (-factor_b+deltSqr)/(2*factor_a);
        double k2 =  (-factor_b-deltSqr)/(2*factor_a);
        OpenMesh::Vec3f crossPoint1(k1*d1+m,k1*d2+n,k1*d3+t);
        OpenMesh::Vec3f crossPoint2(k2*d1+m,k2*d2+n,k2*d3+t);
        outCrossPVec.push_back(std::move(crossPoint1));
        outCrossPVec.push_back(std::move(crossPoint2));


    }
    return true;
}

bool Math3DHelper::getCrossPointFromCrayToCircle(OpenMesh::Vec3d& circleCenter,double ballR,OpenMesh::Vec3d& crayOriginalP,OpenMesh::Vec3d& crayDir,OpenMesh::Vec3d& outCrossP)
{
    std::vector<OpenMesh::Vec3d> crossPVec;
    bool res = getCrossPointFromCrayToCircle(circleCenter,ballR,crayOriginalP,crayDir, crossPVec);
    if(!res)
        return false;
    if(crossPVec.size()==1)
        return false;
    OpenMesh::Vec3d& firstCrossP = crossPVec[0];
    double dotValue = Math3DHelper::dotProduct(crayDir,(firstCrossP-crayOriginalP));
    if(dotValue >0)
        outCrossP = firstCrossP;
    else
        outCrossP = crossPVec[1];
    return true;
}
bool Math3DHelper::getCrossPointFromCrayToCircle(OpenMesh::Vec3f& circleCenter,double ballR,OpenMesh::Vec3f& crayOriginalP,OpenMesh::Vec3f& crayDir,OpenMesh::Vec3f& outCrossP)
{
    std::vector<OpenMesh::Vec3f> crossPVec;
    bool res = getCrossPointFromCrayToCircle(circleCenter,ballR,crayOriginalP,crayDir, crossPVec);
    if(!res)
        return false;
    if(crossPVec.size()==1)
        return false;
    OpenMesh::Vec3f& firstCrossP = crossPVec[0];
    double dotValue = Math3DHelper::dotProduct(crayDir,(firstCrossP-crayOriginalP));
    if(dotValue >0)
        outCrossP = firstCrossP;
    else
        outCrossP = crossPVec[1];
    return true;
}


bool Math3DHelper::IsSameSide(OpenMesh::Vec3d& p1,OpenMesh::Vec3d& p2, OpenMesh::Vec3d& lineStartP,OpenMesh::Vec3d& lineEndP)
{
    OpenMesh::Vec3d cp1 =crossProduct(lineEndP-lineStartP, p1-lineStartP);
    OpenMesh::Vec3d cp2 = crossProduct(lineEndP-lineStartP, p2-lineStartP);
    if( dotProduct(cp1, cp2) >= 0 )
        return true;
    else
        return false;
}
bool Math3DHelper::IsSameSide(OpenMesh::Vec3f& p1,OpenMesh::Vec3f& p2, OpenMesh::Vec3f& lineStartP,OpenMesh::Vec3f& lineEndP)
{
    OpenMesh::Vec3f cp1 =crossProduct(lineEndP-lineStartP, p1-lineStartP);
    OpenMesh::Vec3f cp2 = crossProduct(lineEndP-lineStartP, p2-lineStartP);
    if( dotProduct(cp1, cp2) >= 0 )
        return true;
    else
        return false;
}
bool Math3DHelper::IsSameSide(QVector3D& p1,QVector3D& p2, QVector3D& lineStartP,QVector3D& lineEndP)
{
    QVector3D cp1 =crossProduct(lineEndP-lineStartP, p1-lineStartP);
    QVector3D cp2 = crossProduct(lineEndP-lineStartP, p2-lineStartP);
    if( dotProduct(cp1, cp2) >= 0 )
        return true;
    else
        return false;
}
//得到 centerP 在中轴dir 方向，半径 circleR 上的周围点
bool Math3DHelper::getRoundPointVec(OpenMesh::Vec3f centerP,OpenMesh::Vec3f dir,float circleR,int port,std::vector<OpenMesh::Vec3f>& roundPointVec)
{
    float decreaseAngle = 360.0f/port;
    float angle = 0.f;
    OpenMesh::Vec3d p;
    for(int i=0;i<port;i++)
    {
        angle = decreaseAngle*i;
        p[0] = std::cos(Math3DHelper::angleToRadian(angle))*circleR;
        p[1] = std::sin(Math3DHelper::angleToRadian(angle))*circleR;
        p[2] = 0;
        roundPointVec.emplace_back(std::move(p));
    }
    QMatrix4x4 trans;
    auto rotationQua = QQuaternion::rotationTo(QVector3D(0,0,1),QVector3D(dir[0],dir[1],dir[2]));
    QMatrix4x4 transRotation;
    transRotation.rotate(rotationQua);
    QMatrix4x4 transMove;
    transMove.translate(QVector3D(centerP[0],centerP[1],centerP[2]));
    trans = transMove*transRotation;
    QVector3D tempQp;
    for(auto& pTemp:roundPointVec)
    {
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        pTemp[0] = tempQp[0];
        pTemp[1] = tempQp[1];
        pTemp[2] = tempQp[2];
    }

    return true;
}

//得到 centerP 在中轴dir 方向，半径 circleR 上的周围点
bool Math3DHelper::getRoundPointVec(OpenMesh::Vec3d centerP,OpenMesh::Vec3d dir,float circleR,int port,std::vector<OpenMesh::Vec3d>& roundPointVec)
{
    float decreaseAngle = 360.0f/port;
    float angle = 0.f;
    OpenMesh::Vec3d p;
    for(int i=0;i<port;i++)
    {
        angle = decreaseAngle*i;
        p[0] = std::cos(Math3DHelper::angleToRadian(angle))*circleR;
        p[1] = std::sin(Math3DHelper::angleToRadian(angle))*circleR;
        p[2] = 0;
        roundPointVec.emplace_back(std::move(p));
    }
    QMatrix4x4 trans;
    auto rotationQua = QQuaternion::rotationTo(QVector3D(0,0,1),QVector3D(dir[0],dir[1],dir[2]));
    QMatrix4x4 transRotation;
    transRotation.rotate(rotationQua);
    QMatrix4x4 transMove;
    transMove.translate(QVector3D(centerP[0],centerP[1],centerP[2]));
    trans = transMove*transRotation;
    QVector3D tempQp;
    for(auto& pTemp:roundPointVec)
    {
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        pTemp[0] = tempQp[0];
        pTemp[1] = tempQp[1];
        pTemp[2] = tempQp[2];
    }

    return true;
}
//centerP1是后续射线求教的起点方位，从 roundPointVec1发出射线
bool Math3DHelper::getRoundLine(OpenMesh::Vec3d centerP1,float circleR1,OpenMesh::Vec3d centerP2,float circleR2,OpenMesh::Vec3d dir,int port,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& roundLineVec)
{
    std::vector<OpenMesh::Vec3d> roundPointVec1;
    getRoundPointVec(centerP1,dir,circleR1,port, roundPointVec1);
    std::vector<OpenMesh::Vec3d> roundPointVec2;
    getRoundPointVec(centerP2,dir,circleR2,port, roundPointVec2);
    for(int i=0;i<roundPointVec1.size();i++)
    {
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[i]);
    }
    return true;
}
bool Math3DHelper::getRoundLine(OpenMesh::Vec3f centerP1,float circleR1,OpenMesh::Vec3f centerP2,float circleR2,OpenMesh::Vec3f dir,int port,std::vector<std::pair<OpenMesh::Vec3f,OpenMesh::Vec3f>>& roundLineVec)
{
    std::vector<OpenMesh::Vec3f> roundPointVec1;
    getRoundPointVec(centerP1,dir,circleR1,port, roundPointVec1);
    std::vector<OpenMesh::Vec3f> roundPointVec2;
    getRoundPointVec(centerP2,dir,circleR2,port, roundPointVec2);
    for(int i=0;i<roundPointVec1.size();i++)
    {
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[i]);
    }
    return true;
}
//判断 cone 是否有穿模，这种对向点连接线的方式，对于从cone的上下端部穿模一点点进来可能判断失败，因为对向线会在上下形成射线空隙
bool Math3DHelper::getRoundAndCrossLine(OpenMesh::Vec3d centerP1,float circleR1,OpenMesh::Vec3d centerP2,float circleR2,OpenMesh::Vec3d dir,int port,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& roundLineVec,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& crossLineVec)
{
    std::vector<OpenMesh::Vec3d> roundPointVec1;
    getRoundPointVec(centerP1,dir,circleR1,port, roundPointVec1);
    std::vector<OpenMesh::Vec3d> roundPointVec2;
    getRoundPointVec(centerP2,dir,circleR2,port, roundPointVec2);
    for(int i=0;i<roundPointVec1.size();i++)
    {
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[i]);
    }
    int size =  roundPointVec1.size();
    int midIndex = size/2;
    //for(int i=0;i<roundPointVec1.size();i++) //老的速度优化前的写法
    int step = std::ceil(roundPointVec1.size()/5);

    for(int i=0;i<roundPointVec1.size();i=i+step)
    {
        //crossLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+midIndex)%size]);
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+midIndex)%size]);
    }
    /*
    int mid2Index = size/4;
    for(int i=0;i<roundPointVec1.size();i++)
    {
        //crossLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+mid2Index)%size]);
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+mid2Index)%size]);
    }
    */
    return true;
}

bool Math3DHelper::getRoundAndCrossLine(OpenMesh::Vec3f centerP1,float circleR1,OpenMesh::Vec3f centerP2,float circleR2,OpenMesh::Vec3f dir,int port,std::vector<std::pair<OpenMesh::Vec3f,OpenMesh::Vec3f>>& roundLineVec,std::vector<std::pair<OpenMesh::Vec3f,OpenMesh::Vec3f>>& crossLineVec)
{
    std::vector<OpenMesh::Vec3f> roundPointVec1;
    getRoundPointVec(centerP1,dir,circleR1,port, roundPointVec1);
    std::vector<OpenMesh::Vec3f> roundPointVec2;
    getRoundPointVec(centerP2,dir,circleR2,port, roundPointVec2);
    for(int i=0;i<roundPointVec1.size();i++)
    {
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[i]);
    }
    int size =  roundPointVec1.size();
    int midIndex = size/2;
    //for(int i=0;i<roundPointVec1.size();i++) //老的速度优化前的写法
    int step = std::ceil((float)roundPointVec1.size()/5);
    //step = 1;
    for(int i=0;i<roundPointVec1.size();i=i+step)
    {
        //crossLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+midIndex)%size]);
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+midIndex)%size]); //交叉到对岸方位的线
    }
    /*
    int mid2Index = size/4;
    for(int i=0;i<roundPointVec1.size();i++)
    {
        //crossLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+mid2Index)%size]);
        roundLineVec.emplace_back(roundPointVec1[i],roundPointVec2[(i+mid2Index)%size]);
    }
    */
    return true;
}
bool Math3DHelper::IsPointIn3DTriangle(const OpenMesh::Vec3d& p, const OpenMesh::Vec3d& a,const OpenMesh::Vec3d& b,const OpenMesh::Vec3d& c,float error)
{
    double areaBig = std::abs(calTriangleArea(a,b,c));
    double areaSmall1 = std::abs(calTriangleArea(a,b,p));
    double areaSmall2 = std::abs(calTriangleArea(b,c,p));
    double areaSmall3 = std::abs(calTriangleArea(c,a,p));
    float scale =  std::abs(areaSmall1+areaSmall2+areaSmall3-areaBig)/areaBig;
    if(scale<=error)
        return true;
    return false;

}
bool Math3DHelper::IsPointIn3DTriangle(const OpenMesh::Vec3f& p, const OpenMesh::Vec3f& a,const OpenMesh::Vec3f& b,const OpenMesh::Vec3f& c,float error)
{
    float areaBig = std::abs(calTriangleArea(a,b,c));
    float areaSmall1 = std::abs(calTriangleArea(a,b,p));
    float areaSmall2 = std::abs(calTriangleArea(b,c,p));
    float areaSmall3 = std::abs(calTriangleArea(c,a,p));
    float scale =  std::abs(areaSmall1+areaSmall2+areaSmall3-areaBig)/areaBig;
    if(scale<=error)
        return true;
    return false;
}
bool Math3DHelper::IsPointInTriangle(OpenMesh::Vec3d& p, OpenMesh::Vec3d& a,OpenMesh::Vec3d& b,OpenMesh::Vec3d& c)
{
    if( IsSameSide(p,a, b,c)&& IsSameSide(p,b, a,c)
        &&IsSameSide(p,c, a,b) )
            return true;
    else
            return false;
}
bool Math3DHelper::IsPointInTriangle(OpenMesh::Vec3f& p, OpenMesh::Vec3f& a,OpenMesh::Vec3f& b,OpenMesh::Vec3f& c)
{
    if( IsSameSide(p,a, b,c)&& IsSameSide(p,b, a,c)
        &&IsSameSide(p,c, a,b) )
        return true;
    else
        return false;
}

float Math3DHelper::projectedZArea(std::vector<QVector3D>& contour)
{
    float area = 0.0f;
    for (int i = 0; i < contour.size(); ++i) {
        auto j = (i + 1) % contour.size();
        QVector3D a = contour[i];
        QVector3D b = contour[j];
        area += ( a.x() * b.y() - b.x() * a.y() ); // a与b 构成 ×积，围成的四边形面积，这个面积是带方向正负号的，沿着边缘线走一圈，抵消得到的最终面积就是轮廓线在 oxy 平面上的投影面积
    }
    area *= 0.5f;
    return fabs(area);
}
bool Math3DHelper::orientPath(std::vector<QVector3D>& contour)
{
    float area = 0.0f;
    for (int i = 0; i < contour.size(); ++i) {
        auto j = (i + 1) % contour.size();
        QVector3D a = contour[i];
        QVector3D b = contour[j];
        area += ( a.x() * b.y() - b.x() * a.y() ); // a与b 构成 ×积，围成的四边形面积，这个面积是带方向正负号的，沿着边缘线走一圈，抵消得到的最终面积就是轮廓线在 oxy 平面上的投影面积
    }
    area *= 0.5f;
    return area >=0; //大于 0 则逆时针顺序
}

Math3DHelper::BoundingBox Math3DHelper::getBoundingBox(const std::vector<QVector3D>& contour)
{
    BoundingBox  box;
    box._min = QVector2D(std::numeric_limits<int>().max(), std::numeric_limits<int>().max());
    box._max = QVector2D(std::numeric_limits<int>().min(), std::numeric_limits<int>().min());
    for (auto& p : contour) {
                box._min.setX(p.x() < box._min.x() ? p.x() : box._min.x());
                box._min.setY(p.y() < box._min.y() ? p.y() : box._min.y());
                box._max.setX(p.x() > box._max.x() ? p.x() : box._max.x());
                box._max.setY(p.y() > box._max.y() ? p.y() : box._max.y());
            }
    return box;
}
//前提条件时 polylineInput接近一个椭圆，长轴短轴是明显的，包围盒中心可以作为椭圆中心，对于polylineInput 只属于椭圆中的一个局部是不能处理的
double Math3DHelper::judgePolylineElipse(const std::vector<QVector3D>& polylineInput)
{
    Math3DHelper::BoundingBox box = getBoundingBox(polylineInput);
    QVector2D center = (box._min +box._max)/2;
    std::vector<float> disVec;
    float minDis = std::numeric_limits<float>::max();
    float maxDis = std::numeric_limits<float>::min();
    int minIndex = -1;
    int maxIndex = -1;
    for(int i=0;i<polylineInput.size();i++)
    {
        QVector2D temp(polylineInput[i][0],polylineInput[i][1]);
        float disTemp = center.distanceToPoint(temp);
        disVec.push_back(disTemp);
        if(minDis > disTemp)
        {
            minDis = disTemp;
            minIndex = i;

        }
        if(maxDis < disTemp)
        {
            maxDis = disTemp;
            maxIndex = i;

        }
    }
    float disValue = maxDis - minDis;
    if(disValue < minDis*0.1)  //认为是圆形
    {
        return true;
    }
    else
    {
        //找出长轴短轴是否接近垂直，不接近垂直的则肯定不是椭圆
        QVector2D lenP(polylineInput[maxIndex][0],polylineInput[maxIndex][1]);
        QVector2D widthP(polylineInput[minIndex][0],polylineInput[minIndex][1]);
        QVector2D lenDir = lenP - center;
        lenDir.normalize();
        QVector2D widthDir = widthP - center;
        widthDir.normalize();
        float dotValue = QVector2D::dotProduct(lenDir,widthDir);
        float dot70 = std::cos((70.0/180.0)*3.1415926);
        if(std::abs(dotValue) > dot70) //长轴短轴没有接近垂直
        {
            return false;
        }
        else
        {
            QVector2D dirX(1,0);
            float dotDirxValue = QVector2D::dotProduct(lenDir,dirX);
            if(dotDirxValue <0 )
                lenDir = -lenDir;
            //auto rotation = QQuaternion::rotationTo(lenDir,QVector3D(1.0f, 0, 0));
            auto rotation = QQuaternion::rotationTo( {lenDir[0],lenDir[1],lenDir[2]},QVector3D(1.0f, 0, 0));
            QMatrix4x4 transform;
            QVector3D tran(-center[0],-center[1],0);
            transform.translate(tran);
            transform.rotate(rotation);
             std::vector<QVector2D> polylineTra;
            for (auto& t : polylineInput) {
                    QVector3D newV = transform * t;
                    QVector2D newP2d(newV[0],newV[1]);
                    polylineTra.push_back(newP2d);
                }
            QVector2D lenPTran = polylineTra[maxIndex];
            QVector2D widthPTran = polylineTra[minIndex];
            float r1 = std::sqrt(lenPTran[0]*lenPTran[0]/(maxDis*maxDis) + lenPTran[1]*lenPTran[1]/(minDis*minDis));
            float r2 = std::sqrt(widthPTran[0]*widthPTran[0]/(maxDis*maxDis) + widthPTran[1]*widthPTran[1]/(minDis*minDis));
            float r = (r1+r2)/2;
            //计算 polylineTra 中的点 到椭圆方程的偏差 x^2/maxDis +y^2/minDis
            float sum = 0;
            float average = 0;
            float rPowDis = (0.1*r)*(0.1*r);
            for(int i=0;i<polylineTra.size();i++)
            {
                float yPow = (r*r - (polylineTra[i][0]*polylineTra[i][0])/(maxDis*maxDis)) *(minDis*minDis) ;
                float yPowSqrt = std::sqrt(yPow); //椭圆方程的理论值
                if(polylineTra[i][1] <0 )
                    yPowSqrt = -yPowSqrt;
                float yDis = std::abs(yPowSqrt - polylineTra[i][1]);
                sum +=  yDis*yDis;
            }
            average = sum / polylineTra.size();
            if(average < rPowDis) //是椭圆
                return true;



        }
    }
    return false;


}

void Math3DHelper::getLinePoint(OpenMesh::Vec3d pFrom,OpenMesh::Vec3d pTo,std::vector<QVector3D>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    int cnt = std::ceil(len/0.1f);
    linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    //linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}
void Math3DHelper::getLinePoint(OpenMesh::Vec3f pFrom,OpenMesh::Vec3f pTo,std::vector<QVector3D>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    int cnt = std::ceil(len/0.1f);
    linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        OpenMesh::Vec3f midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    //linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}
void Math3DHelper::getLinePoint(OpenMesh::Vec3f pFrom,OpenMesh::Vec3f pTo,float step,std::vector<QVector3D>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    int cnt = std::ceil(len/step);
    linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        OpenMesh::Vec3f midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    //linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}
void Math3DHelper::getLinePoint(QVector3D pFrom,QVector3D pTo,std::vector<QVector3D>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    int cnt = std::ceil(len/0.1f);
    linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        QVector3D midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    //linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}
void Math3DHelper::getLinePointWithNOStart(QVector3D pFrom,QVector3D pTo,float step,std::vector<QVector3D>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    int cnt = std::ceil(len/step);
    //linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        QVector3D midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}
void Math3DHelper::getLinePoint(OpenMesh::Vec3d pFrom,OpenMesh::Vec3d pTo,std::vector<OpenMesh::Vec3d>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    int cnt = std::ceil(len/0.1f);
    //int cnt = std::ceil(len/0.2f); //用这个0.2f 可以减少一些狭长区域边缘的点，chiguotianwang模型支撑区域采样点函数执行debug非并发从56秒下降为28秒，但release并发模式并没有明显的性能提升，所以暂时不考虑这种优化。
    linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    //linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}
void Math3DHelper::getLinePointNoWithStartEndP(QVector3D pFrom,QVector3D pTo,float step,std::vector<QVector3D>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    if(len< 1.5f*step)
        return ;
    int cnt = std::ceil(len/step);
    //int cnt = std::ceil(len/0.2f); //用这个0.2f 可以减少一些狭长区域边缘的点，chiguotianwang模型支撑区域采样点函数执行debug非并发从56秒下降为28秒，但release并发模式并没有明显的性能提升，所以暂时不考虑这种优化。
    //linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        QVector3D midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    //linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}
void Math3DHelper::getLinePoint(OpenMesh::Vec3f pFrom,OpenMesh::Vec3f pTo,std::vector<OpenMesh::Vec3f>& linePointVec)
{
    float len = Math3DHelper::distance(pFrom,pTo);
    int cnt = std::ceil(len/0.1f);
    //int cnt = std::ceil(len/0.2f); //用这个0.2f 可以减少一些狭长区域边缘的点，chiguotianwang模型支撑区域采样点函数执行debug非并发从56秒下降为28秒，但release并发模式并没有明显的性能提升，所以暂时不考虑这种优化。
    linePointVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
    for(int i=1;i<=cnt;i++)
    {
        OpenMesh::Vec3f midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
        linePointVec.emplace_back(midP[0],midP[1],midP[2]);
    }
    //linePointVec.emplace_back(pTo[0],pTo[1],pTo[2]);
}


bool Math3DHelper::getRangePointVec(std::vector<QVector3D> range,OpenMesh::Vec3d dir,float step,std::vector<OpenMesh::Vec3d>& rangePointVec)
{
    double minx = range[0].x();
    double maxx = range[0].x();
    double miny = range[0].y();
    double maxy = range[0].y();

    for(int i = 1; i < range.size(); i++)
    {
        double x = range[i].x();
        double y = range[i].y();
        minx = std::min(minx,x);
        maxx = std::max(maxx,x);
        miny = std::min(miny, y);
        maxy = std::max(maxy,y);
    }

    OpenMesh::Vec3d p;
    double x = minx - step;
    while (x<=maxx+step) {
        double y = miny - step;
        p[0] = x;
        while(y<=maxy+step){
            p[1] = y;
            p[2] = 0.0;
            rangePointVec.emplace_back(std::move(p));
            y+=step;
        }
        x+=step;
    }
    QMatrix4x4 trans;
    auto rotationQua = QQuaternion::rotationTo(QVector3D(0,0,1),QVector3D(dir[0],dir[1],dir[2]));
    QMatrix4x4 transRotation;
    transRotation.rotate(rotationQua);
    trans = transRotation;
    QVector3D tempQp;
    for(auto& pTemp:rangePointVec)
    {
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        pTemp[0] = tempQp[0];
        pTemp[1] = tempQp[1];
        pTemp[2] = tempQp[2];
    }

    return true;
}

bool Math3DHelper::getRangePointVec(std::vector<QVector3D> range,OpenMesh::Vec3f dir,float step,std::vector<OpenMesh::Vec3f>& rangePointVec)
{
    double minx = range[0].x();
    double maxx = range[0].x();
    double miny = range[0].y();
    double maxy = range[0].y();

    for(int i = 1; i < range.size(); i++)
    {
        double x = range[i].x();
        double y = range[i].y();
        minx = std::min(minx,x);
        maxx = std::max(maxx,x);
        miny = std::min(miny, y);
        maxy = std::max(maxy,y);
    }

    OpenMesh::Vec3d p;
    double x = minx - step;
    while (x<=maxx+step) {
        double y = miny - step;
        p[0] = x;
        while(y<=maxy+step){
            p[1] = y;
            p[2] = 0.0;
            rangePointVec.emplace_back(std::move(p));
            y+=step;
        }
        x+=step;
    }
    QMatrix4x4 trans;
    auto rotationQua = QQuaternion::rotationTo(QVector3D(0,0,1),QVector3D(dir[0],dir[1],dir[2]));
    QMatrix4x4 transRotation;
    transRotation.rotate(rotationQua);
    trans = transRotation;
    QVector3D tempQp;
    for(auto& pTemp:rangePointVec)
    {
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        pTemp[0] = tempQp[0];
        pTemp[1] = tempQp[1];
        pTemp[2] = tempQp[2];
    }

    return true;
}

bool Math3DHelper::getCrossPointFromLineAndPlane(QVector3D ceilLineDir,QVector3D pOnLine,QVector3D ceilFaceNormal,QVector3D pOnFace)
{



    return true;
}

bool Math3DHelper::getFaceExp(const MyMesh &mesh,
                                 const OpenMesh::FaceHandle &face, FaceExp2 &exp)
{
    if(!face.is_valid()) return false;

    auto fNor = mesh.calc_face_normal(face); //这个是单位向量

    std::vector<OpenMesh::VertexHandle> vs;
    Math3DHelper::getVertex(mesh, face, vs); //面片的三个顶点
    if(vs.size() != 3) return false;

    //OpenMesh::Vec3d p = mesh.point(vs[0]);
    Traits::Point p = mesh.point(vs[0]);

    exp.a = fNor[0]; //面片法向量存入 exp
    exp.b = fNor[1];
    exp.c = fNor[2];
    exp.d = -fNor[0] * p[0] - fNor[1] * p[1] - fNor[2] * p[2]; //点p向量 在面片法向量上的投影长度，取反向，可认为是个负值

    return true;
}

bool Math3DHelper::getFaceExp(OpenMesh::Vec3d fNor,
                                 const OpenMesh::Vec3d pointOnFace, FaceExp2 &exp)
{

    OpenMesh::Vec3d fNorCeil = fNor.normalized();
    exp.a = fNorCeil[0]; //面片法向量存入 exp
    exp.b = fNorCeil[1];
    exp.c = fNorCeil[2];
    exp.d = -fNorCeil[0] * pointOnFace[0] - fNorCeil[1] * pointOnFace[1] - fNorCeil[2] * pointOnFace[2]; //点p向量 在面片法向量上的投影长度，取反向，可认为是个负值

    return true;
}
bool Math3DHelper::getFaceExp(OpenMesh::Vec3f fNor,
                              const OpenMesh::Vec3f pointOnFace, FaceExp2 &exp)
{

    OpenMesh::Vec3f fNorCeil = fNor.normalized();
    exp.a = fNorCeil[0]; //面片法向量存入 exp
    exp.b = fNorCeil[1];
    exp.c = fNorCeil[2];
    exp.d = -fNorCeil[0] * pointOnFace[0] - fNorCeil[1] * pointOnFace[1] - fNorCeil[2] * pointOnFace[2]; //点p向量 在面片法向量上的投影长度，取反向，可认为是个负值

    return true;
}
bool Math3DHelper::getCrossPointOnFace(
    const FaceExp2 &face, const OpenMesh::Vec3d &nor,
    const OpenMesh::Vec3d &p1,
    OpenMesh::Vec3d &pCross)
{
    //光线向量在面片法向量上的投影距离
    double temp = face.a * nor[0] + face.b * nor[1] + face.c * nor[2];

    //-face.d 正值  (face.a * p1[0] + face.b * p1[1] + face.c * p1[2]) > -face.d  ,num 负值，
    //temp 是负数值，因为光线朝着面片下方，与面片法向量不在一侧方向，
    //此处num  = (p1,p2)在面片法向量上的投影距离 ，最终计算出p2 点
    double num = -face.d - (face.a * p1[0] + face.b * p1[1] + face.c * p1[2]);
    num /= temp; //比例为正值
    pCross = p1 + (num * nor);

    return true;
}
bool Math3DHelper::getCrossPointOnFace(
    const FaceExp2 &face, const OpenMesh::Vec3f &nor,
    const OpenMesh::Vec3f &p1,
    OpenMesh::Vec3f &pCross)
{
    //光线向量在面片法向量上的投影距离
    double temp = face.a * nor[0] + face.b * nor[1] + face.c * nor[2];

    //-face.d 正值  (face.a * p1[0] + face.b * p1[1] + face.c * p1[2]) > -face.d  ,num 负值，
    //temp 是负数值，因为光线朝着面片下方，与面片法向量不在一侧方向，
    //此处num  = (p1,p2)在面片法向量上的投影距离 ，最终计算出p2 点
    double num = -face.d - (face.a * p1[0] + face.b * p1[1] + face.c * p1[2]);
    num /= temp; //比例为正值
    pCross = p1 + (num * nor);

    return true;
}
bool Math3DHelper::getCrossPointOnFace(
    OpenMesh::Vec3d fNor,
    const OpenMesh::Vec3d pointOnFace, const OpenMesh::Vec3d &lineNor,
    const OpenMesh::Vec3d &p1,
    OpenMesh::Vec3d &pCross)
{
    FaceExp2 exp;
    getFaceExp(fNor,pointOnFace,exp);
    getCrossPointOnFace(exp,lineNor,p1,pCross);
    return true;
}
bool Math3DHelper::getCrossPointOnFace(
    OpenMesh::Vec3f fNor,
    const OpenMesh::Vec3f pointOnFace, const OpenMesh::Vec3f &lineNor,
    const OpenMesh::Vec3f &p1,
    OpenMesh::Vec3f &pCross)
{
    FaceExp2 exp;
    getFaceExp(fNor,pointOnFace,exp);
    getCrossPointOnFace(exp,lineNor,p1,pCross);
    return true;
}
bool Math3DHelper::boundingBoxIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d){
    return !(std::min(a.x(),b.x()) > std::max(c.x(),d.x())||
             std::max(a.x(),b.x()) < std::min(c.x(),d.x())||
             std::min(a.y(),b.y()) > std::max(c.y(),d.y())||
             std::max(a.y(),b.y()) < std::min(c.y(),d.y()));
}

bool Math3DHelper::lineSegmentCross(QVector3D a, QVector3D b, QVector3D c, QVector3D d){
    QVector3D ad = a-d;
    QVector3D bd = b-d;
    QVector3D cd = c-d;
    QVector3D v1 = crossProduct(ad.normalized(),cd.normalized());
    QVector3D v2 = crossProduct(bd.normalized(),cd.normalized());
    return dotProduct(v1,v2) <= 0;
}

bool Math3DHelper::lineIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d){

    return boundingBoxIntersect(a,b,c,d) && lineSegmentCross(a,b,c,d);
}

bool Math3DHelper::lineIntersectWithError(QVector3D a, QVector3D b, QVector3D c, QVector3D d,float r){

    r += 0.5;
    QVector3D dir = a-b;
    dir.normalize();
    QVector3D verticalDir = {dir[1],-dir[0],0};
    QVector3D c1 = c+r*verticalDir;
    QVector3D c2 = c-r*verticalDir;
    QVector3D d1 = d+r*verticalDir;
    QVector3D d2 = d-r*verticalDir;
    float res1 = boundingBoxIntersect(a,b,c1,d1) && lineSegmentCross(a,b,c1,d1);
    float res2 = boundingBoxIntersect(a,b,c2,d2) && lineSegmentCross(a,b,c2,d2);
    float res3 = boundingBoxIntersect(a,b,c1,c2) && lineSegmentCross(a,b,c1,c2);
    float res4 = boundingBoxIntersect(a,b,d1,d2) && lineSegmentCross(a,b,d1,d2);
    return res1||res2||res3||res4;
}
QVector3D Math3DHelper::slightDirAddCacul(QVector3D& originalCompIn,QVector3D& p,QVector3D& q,float scale)
{
    int cnt = 0;
    QVector3D res(-1,-1,-1);
    while(true)
    {
        cnt++;
        res = p + q*scale*cnt;
        if(res != originalCompIn)
        {
            break;
        }
    }
    return res;
}
QVector3D Math3DHelper::slightDirDecreaseCacul(QVector3D& originalCompIn,QVector3D& p,QVector3D& q,float scale)
{
    int cnt = 0;
    QVector3D res(-1,-1,-1);
    while(true)
    {
        cnt++;
        res = p - q*scale*cnt;
        if(res != originalCompIn)
        {
            break;
        }
    }
    return res;
}
Traits::Point Math3DHelper::slightDirAddCacul(Traits::Point& originalCompIn,Traits::Point& p,Traits::Point& q,float scale)
{
    int cnt = 0;
    Traits::Point res(-1,-1,-1);
    while(true)
    {
        cnt++;
        res = p + q*scale*cnt;
        if(res != originalCompIn)
        {
            break;
        }
    }
    return res;
}
Traits::Point Math3DHelper::slightDirDecreaseCacul(Traits::Point& originalCompIn,Traits::Point& p,Traits::Point& q,float scale)
{
    int cnt = 0;
    Traits::Point res(-1,-1,-1);
    while(true)
    {
        cnt++;
        res = p - q*scale*cnt;
        if(res != originalCompIn)
        {
            break;
        }
    }
    return res;
}




