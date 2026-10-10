#include "SupportBase.h"
#include "CDT/CDT.h"
#include "Mesh/math3dhelper.h"
#include "Utils/concaveHull.h"
#include "TreeSupportDrawHelper.h""
#include "Mesh/meshCommonArg.h"
using namespace std;
namespace ACSlicer {

const double PI = acos(-1);

static double crossproduct(const QVector3D& v1, const QVector3D& v2) {
    return v1.x() * v2.y() - v1.y() * v2.x();
}

static int clamp(double x)
{
    if(fabs(x)<1e-6)
        return 0;
    else
        return x<0?-1:1;
}

static bool onSegment(const QVector3D& P1,const QVector3D& P2,const QVector3D& Q)
{
    QVector3D v1 = P1 - Q;
    QVector3D v2 = P2 - Q;
    return clamp(crossproduct(v1,v2))==0 && clamp(QVector3D::dotProduct(v1,v2))<=0;
}

static bool inPolygon(const Polygon& polygon, const QVector3D& point){
    bool flag = false;
    QVector3D P1,P2;
    int num = polygon.size();
    for(int i=0,j=num-1;i<=num-1;j=i++)
    {
        P1 = polygon[i];
        P2 = polygon[j];
        if(onSegment(P1, P2, point))
            return true; //点在多边形一条边上
        if( (clamp(P1.y()-point.y())>0 != clamp(P2.y()-point.y())>0)
            && clamp(point.x() - (point.y()-P1.y())*(P1.x()-P2.x())/(P1.y()-P2.y())-P1.x())<0)
            flag = !flag;
    }
    return flag;
}

static bool coverPoint(const vector<QVector3D>& points, const QVector3D& point, float radius){
    for (int i = 0; i < points.size(); ++i) {
        double lenght = point.distanceToPoint(points[i]);
        if(lenght<=radius){
            return true;
        }
    }
    return false;
}

static bool intersectEdge(const Polygon& polygon, const QVector3D& center, float offset){
    for (int i = 0; i < polygon.size(); ++i) {
        int next = (i+1)%polygon.size();
        QVector3D s = polygon[i];
        QVector3D e = polygon[next];

        QVector3D edge = (e-s).normalized();
        QVector3D dir = (center - s).normalized();
        float length = center.distanceToPoint(s);
        float cross = crossproduct(edge,dir);
        float distance=length*abs(cross);
        if( distance < offset){
            QVector3D rev_edge = (s-e).normalized();
            QVector3D rev_dir = (center - e).normalized();
            if( QVector3D::dotProduct(edge,dir)>0 && QVector3D::dotProduct(rev_edge, rev_dir)>0){
                return true;
            }
        }
    }
    return false;
}

vector<CDT_ST::V2d<double>>
convertToV2d(vector<QVector3D> points) {
    vector<CDT_ST::V2d<double>> res;
    for (size_t i = 0; i < points.size(); i++)
    {
        res.push_back(CDT_ST::V2d<double>::make(points[i].x(), points[i].y()));
    }
    return res;
}

SupportBase::SupportBase(const TreeSupportConfig::SupportParaBase& baseConfig, TreeSupportCollisionHelper* collisionCheckHelpler)
    : m_baseConfig(baseConfig),m_collisionCheckHelpler(collisionCheckHelpler){
    m_baseHoleConfig.holeEdgeNum = baseConfig.holeEdgeNum;
    m_baseHoleConfig.holeInterval = baseConfig.holeInterval;
    m_baseHoleConfig.holeRadius = baseConfig.holeRadius;
    m_step = 0.5f;
}

SupportBase::~SupportBase(){

}

void SupportBase::setBaseConfig(const TreeSupportConfig::SupportParaBase& baseConfig){
    m_baseConfig.enabled = baseConfig.enabled;
    m_baseConfig.height = baseConfig.height;
    m_baseConfig.offset = baseConfig.offset;
    m_baseConfig.slotAngle = baseConfig.slotAngle;
    m_baseConfig.type = baseConfig.type;
    m_baseConfig.enableHoles = baseConfig.enableHoles;
    m_baseConfig.holeRadius = baseConfig.holeRadius;
    m_baseConfig.holeInterval = baseConfig.holeInterval;
    m_baseConfig.holeEdgeNum = baseConfig.holeEdgeNum;
    m_baseConfig.projectHeight = baseConfig.projectHeight;

    m_baseHoleConfig.holeEdgeNum = baseConfig.holeEdgeNum;
    m_baseHoleConfig.holeInterval = baseConfig.holeInterval;
    m_baseHoleConfig.holeRadius = baseConfig.holeRadius;

    return;
}
//底阀数据的导入这么做搞得太复杂，就简单的把底阀面片导出最简单，且不论各种类型的底阀都可以统一成底阀面片数据形式，这样只需要关注支撑库内部计算底阀，不需要关注导入时底阀的二次计算的问题。
int SupportBase::generateSupportBase(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles){
    int result = 0;
    TreeSupportConfig::BasePlateType baseType = m_baseConfig.type;
    Polygon basePolygon;
    vector<vector<QVector3D>> baseHoles;
    baseTriangles.facecount = 0;
    baseTriangles.vertcount = 0;
    baseTriangles.vertices.clear();
    baseTriangles.faces.clear();
    try{
        if(baseType == TreeSupportConfig::RECTANGLE){
            result = rectangleBaseNew(bottomPoints, baseTriangles);
        }else if(baseType == TreeSupportConfig::CONVEX_HULL){
            result = convexHullBaseNew(bottomPoints, baseTriangles);
        }else if(baseType == TreeSupportConfig::MINIMUM_AREA){
            result = minAreaBase(bottomPoints, baseTriangles);
        }else if(baseType == TreeSupportConfig::PROJECT_AREA){
            result = projectBaseNew(mesh, bottomPoints, baseTriangles);
        }
    }
    catch(...)
    {
        //底阀生成异常，则返回空底阀
        baseTriangles.facecount = 0;
        baseTriangles.vertcount = 0;
        baseTriangles.vertices.clear();
        baseTriangles.faces.clear();
    }
    return result;
}
//底阀数据的导入这么做搞得太复杂，就简单的把底阀面片导出最简单，且不论各种类型的底阀都可以统一成底阀面片数据形式，这样只需要关注支撑库内部计算底阀，不需要关注导入时底阀的二次计算的问题。
int SupportBase::generateSupportBase(vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles){
    int result = 0;
    TreeSupportConfig::BasePlateType baseType = m_baseConfig.type;
    Polygon basePolygon;
    vector<vector<QVector3D>> baseHoles;
    baseTriangles.facecount = 0;
    baseTriangles.vertcount = 0;
    baseTriangles.vertices.clear();
    baseTriangles.faces.clear();
    try{
        if(baseType == TreeSupportConfig::RECTANGLE){
            result = rectangleBaseNew(bottomPoints, baseTriangles);
        }else if(baseType == TreeSupportConfig::CONVEX_HULL){
            result = convexHullBaseNew(bottomPoints, baseTriangles);
        }else if(baseType == TreeSupportConfig::MINIMUM_AREA){
            result = minAreaBase(bottomPoints, baseTriangles);
        }else if(baseType == TreeSupportConfig::PROJECT_AREA){
            result = projectBaseNew(bottomPoints, baseTriangles); //导入模型时用的算法和自动支撑时的算法不一致，这会导致导入导出前后不一致，但如果要做到一致，那么就需要新增导出一些中空变量，这样才能下次导入时恢复一致
        }
    }
    catch(...)
    {
        baseTriangles.facecount = 0;
        baseTriangles.vertcount = 0;
        baseTriangles.vertices.clear();
        baseTriangles.faces.clear();
    }
    return result;
}

int SupportBase::convexHullBaseNew(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles){
    Polygon downConvex;
    Polygon upConvex;
    Polygon convex;
    int res = convexHullBaseNoSlot(bottomPoints, baseTriangles,convex,downConvex,upConvex);
    if(res < 0)
        return res;
    Polygon  upOffsetConvex;
    int res2 = generateUpBottomBoundaryForConvexHullBase(convex, upOffsetConvex);
    if(res2 > 0)
    {
        addSlotComponent(upOffsetConvex,upConvex,downConvex, baseTriangles); //upOffsetConvex,upConvex,downConvex 都是逆时针顺序
    }
    return res;
}
int SupportBase::addSlotComponent(Polygon&  upOffsetConvex,Polygon&  upConvex,Polygon&  downConvex, GeomTriangles& baseTriangles)
{
    /*
    for (int i = 0; i < upOffsetConvex.size(); i++)
    {
        int nextIndex = (i + 1) % upOffsetConvex.size();
        QVector3D p = upOffsetConvex[i];
        QVector3D pNext = upOffsetConvex[nextIndex];
        float dis = Math3DHelper::distance(p, pNext);
        if(std::abs(p[0])>500.f ||std::abs(p[1])>500.f || std::abs(p[2])>500.f)
        {
            std::cout <<"zyl addSlotComponent 22222222222222222222222221111  big 500"<<std::endl;
        }
        if (dis < 1e-3)
        {
            std::cout <<"zyl addSlotComponent 22222222222222222222222221111"<<std::endl;
        }
        else
        {
        }
    }
    */
    int initVertSize = baseTriangles.vertcount;
    baseTriangles.vertcount += upOffsetConvex.size();
    std::vector<int> upOffsetPolyPointIndexV;
    for(int t = 0;t<upOffsetConvex.size();t++)
    {
        auto& ele = upOffsetConvex[t];
        upOffsetPolyPointIndexV.push_back(initVertSize+t);
        baseTriangles.vertices.push_back({ele[0],ele[1],ele[2]});
    }

    initVertSize = baseTriangles.vertcount;
    baseTriangles.vertcount += upConvex.size();
    std::vector<int> upPolyPointIndexV;
    for(int t = 0;t<upConvex.size();t++)
    {
        auto& ele = upConvex[t];
        upPolyPointIndexV.push_back(initVertSize+t);
        baseTriangles.vertices.push_back({ele[0],ele[1],ele[2]});
    }

    initVertSize = baseTriangles.vertcount;
    baseTriangles.vertcount += downConvex.size();
    std::vector<int> downPolyPointIndexV;
    for(int t = 0;t<downConvex.size();t++)
    {
        auto& ele = downConvex[t];
        downPolyPointIndexV.push_back(initVertSize+t);
        baseTriangles.vertices.push_back({ele[0],ele[1],ele[2]});
    }
    connetTwoLine(downPolyPointIndexV,upOffsetPolyPointIndexV,baseTriangles);
    connetTwoLine(upOffsetPolyPointIndexV,upPolyPointIndexV,baseTriangles);
    connetTwoLine(upPolyPointIndexV,downPolyPointIndexV,baseTriangles);

    return 0;

}
void SupportBase::connetTwoLine(std::vector<int>& downPolyPointIndexV,std::vector<int>& upPolyPointIndexV,GeomTriangles& baseTriangles)// 两个逆时针线，缝合出一个外侧看过去是正面的面片集合
{
    int downPolyPointSize = downPolyPointIndexV.size();
    int upPolyPointSize = upPolyPointIndexV.size();
    int minSize = std::min(downPolyPointSize,upPolyPointSize);
    int morePolySizeIndex = 1;//下方线初始化为更长
    if(minSize == downPolyPointSize)
    {
        morePolySizeIndex = 2; //上方线更长
        if(minSize == upPolyPointSize)
            morePolySizeIndex = 0; //上下相等
    }
    for(int i = 0; i < (minSize-1); i++) {
        int index = (i+1) % (minSize);
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[i], upPolyPointIndexV[index],upPolyPointIndexV[i]});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[i], downPolyPointIndexV[index], upPolyPointIndexV[index]}); // 下下上
        baseTriangles.facecount++;
    }
    if(morePolySizeIndex==0)//上下相等
    {
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[minSize-1], upPolyPointIndexV[0],upPolyPointIndexV[minSize-1]});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[minSize-1], downPolyPointIndexV[0], upPolyPointIndexV[0]}); // 下下上
        baseTriangles.facecount++;
    }
    else if(morePolySizeIndex==1)//下方线初始化为更长
    {
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[minSize-1], upPolyPointIndexV[0],upPolyPointIndexV[minSize-1]});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[minSize-1], downPolyPointIndexV[minSize], upPolyPointIndexV[0]}); // 下下上
        baseTriangles.facecount++;
        for(int t=(minSize);t<downPolyPointSize;t++)
        {
            int index = (t+1) % (downPolyPointSize);
            baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[t], downPolyPointIndexV[index], upPolyPointIndexV[0]}); // 下下上
            baseTriangles.facecount++;
        }
    }
    else if(morePolySizeIndex==2)//上方线初始化为更长
    {
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[minSize-1], upPolyPointIndexV[minSize],upPolyPointIndexV[minSize-1]});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[minSize-1], downPolyPointIndexV[0], upPolyPointIndexV[minSize]}); // 下下上
        baseTriangles.facecount++;
        for(int t=(minSize);t<upPolyPointSize;t++)
        {
            int index = (t+1) % (upPolyPointSize);
            baseTriangles.faces.push_back(array<int,3>{downPolyPointIndexV[0], upPolyPointIndexV[index], upPolyPointIndexV[t]}); // 下上上
            baseTriangles.facecount++;
        }
    }
}
int SupportBase::convexHullBaseNoSlot(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles,Polygon& convex,Polygon& downConvex,Polygon& upConvex){
    if(bottomPoints.size()<3){
        return -1;
    }
    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    float enableHoles = m_baseConfig.enableHoles;

    //Polygon convex;
    Polygon expand, temp;
    vector<vector<QVector3D>> baseHoles, upHoles;
    GeomTriangles tempGeo;

    TreeSupportDrawHelper drawHelper;

    int result = convexHull(bottomPoints, convex); //生成凸包
    if(result < 0)
        return result;
    if(convex.size()==0)
        return -1;
    // MeshCommonArg::writePoints(convex,"D:\\testModels\\Log\\convex.obj");
    // removeAcutePoints(convex);
    // result = expandPolygon(convex, offset + 0.1, expand);

    //offset_contours(convex, offset + 0.1, expand);
    generateUpBottomBoundaryForConvexHullBase(convex, offset + 0.1, expand);

    Polygon expandAnother;
    std::vector<bool> flagV2( expand.size(), false); //解决 abcdeff.stl 生成投影底阀偶发失败的问题，concavehullCopy中存在靠太近的点，甚至重合点，引起后续做偏置异常
    for (int i = 0; i < expand.size(); i++)
    {
        int nextIndex = (i + 1) % expand.size();
        QVector3D p = expand[i];
        QVector3D pNext = expand[nextIndex];
        float dis = Math3DHelper::distance(p, pNext);
        if (dis < 1e-4)
        {
            flagV2[nextIndex] = true;
            //std::cout <<"zyl 2222222222222222222222222"<<std::endl;
        }
    }
    for(int i=0;i<flagV2.size();i++)
    {
        if(!flagV2[i])
        {
            expandAnother.push_back(expand[i]);
        }
    }
    expand = expandAnother;


    if(expand.size()==0)
        return -1;
    // MeshCommonArg::writePoints(expand,"D:\\testModels\\Log\\expand.obj");
    // convex = expand;
    if(enableHoles){
        std::vector<vector<QVector3D>> projectHoleV;
        result = generateBaseHoles(expand, bottomPoints, projectHoleV,baseHoles);
    }
    //下底面三角面片
    result = makeBaseTriangles(expand, baseHoles, tempGeo);

    int idxOffset = 0;
    int bottomoffset = tempGeo.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    baseTriangles.vertices.insert(baseTriangles.vertices.end(), tempGeo.vertices.begin(), tempGeo.vertices.end());
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][2]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][0]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    //result = generateUpBottomBoundary(convex, upConvex);
    upConvex = expand;
    downConvex = expand;
    for (auto&ver:upConvex) {
        ver[2] += height;
    }
    // MeshCommonArg::writePoints(upConvex,"D:\\testModels\\Log\\upConvex.obj");
    idxOffset = baseTriangles.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;

    for (auto&ver:upConvex) { //上底面边缘点
        baseTriangles.vertices.push_back(array<float,3>{ver.x(), ver.y(), ver.z()});
    }
    for (int i = 0; i < baseHoles.size(); ++i) { //上底面中的孔洞边缘顶点， 上底面中总共就是 for (auto&ver:upConvex) 和 baseHoles的顶点，结合起来刚好也就是下底面的 tempGeo 中的顶点
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            baseTriangles.vertices.push_back(array<float,3>{baseHoles[i][j].x(), baseHoles[i][j].y(), height});
        }
    }
    //上底面三角面片
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][0]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][2]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    // 上下侧面边缘
    for(int i = 0; i < expand.size(); i++) {
        int index = (i+1) % (expand.size());
        baseTriangles.faces.push_back(array<int,3>{i, index + bottomoffset,i + bottomoffset});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{i, index, index + bottomoffset}); // 下下上
        baseTriangles.facecount++;
    }

    // 上下孔洞的侧面边缘
    int baseHoleOffset = expand.size();
    int upHoleOffset = bottomoffset + upConvex.size();
    for (int j = 0; j < baseHoles.size(); ++j) {
        for(int i = 0; i < baseHoles[j].size(); i++) {
            int bottom = i+baseHoleOffset;
            int up = i+upHoleOffset;
            int index = (i+1) % (baseHoles[j].size());
            baseTriangles.faces.push_back(array<int,3>{bottom,  index + upHoleOffset, up});//下上上
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int,3>{bottom, index + baseHoleOffset, index + upHoleOffset}); // 下下上
            baseTriangles.facecount++;
        }
        baseHoleOffset += baseHoles[j].size();
        upHoleOffset += baseHoles[j].size();
    }

    return result;
}

int SupportBase::rectangleBaseNoSlot(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles,Polygon& rect,Polygon& downConvex,Polygon& upRect)
{
    if(bottomPoints.size()<3){
        return -1;
    }

    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    float enableHoles = m_baseConfig.enableHoles;

    Polygon  expand;
    vector<vector<QVector3D>> baseHoles, upHoles;
    GeomTriangles tempGeo;

    //    int result = minAreaBoundingRectangle(bottomPoints, rect);
    int result = boundingRectangle(bottomPoints, rect);
    if(result<0)
        return result;
    if(rect.size()==0)
        return -1;
    // result = expandPolygon(rect, offset, expand);
    //offset_contours(rect, offset + 0.1, expand);
    generateUpBottomBoundaryForRectangleBase(rect, offset + 0.1, expand);
    if(expand.size()==0)
        return -1;
    // rect = expand;
    if(enableHoles){
        std::vector<vector<QVector3D>> projectHoleV;
        result = generateBaseHoles(expand, bottomPoints, projectHoleV,baseHoles);
    }
    //下底面三角面片
    result = makeBaseTriangles(expand, baseHoles, tempGeo);

    int idxOffset = 0;
    int bottomoffset = tempGeo.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    baseTriangles.vertices.insert(baseTriangles.vertices.end(), tempGeo.vertices.begin(), tempGeo.vertices.end());
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][2]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][0]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    upRect = expand;
    downConvex = expand;
    for (auto&ver:upRect) {
        ver[2] += height;
    }

    idxOffset = baseTriangles.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;

    for (auto&ver:upRect) {
        baseTriangles.vertices.push_back(array<float,3>{ver.x(), ver.y(), ver.z()});
    }
    for (int i = 0; i < baseHoles.size(); ++i) {
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            baseTriangles.vertices.push_back(array<float,3>{baseHoles[i][j].x(), baseHoles[i][j].y(), height});
        }
    }
    //    上底面三角面
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][0]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][2]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    // 上下边缘
    for(int i = 0; i < expand.size(); i++) {
        int index = (i+1) % (expand.size());
        baseTriangles.faces.push_back(array<int,3>{i, index + bottomoffset,i + bottomoffset});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{i, index, index + bottomoffset}); // 下下上
        baseTriangles.facecount++;
    }

    // 上下孔洞
    int baseHoleOffset = expand.size();
    int upHoleOffset = bottomoffset + upRect.size();
    for (int j = 0; j < baseHoles.size(); ++j) {
        for(int i = 0; i < baseHoles[j].size(); i++) {
            int bottom = i+baseHoleOffset;
            int up = i+upHoleOffset;
            int index = (i+1) % (baseHoles[j].size());
            baseTriangles.faces.push_back(array<int,3>{bottom,  index + upHoleOffset, up});//下上上
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int,3>{bottom, index + baseHoleOffset, index + upHoleOffset}); // 下下上
            baseTriangles.facecount++;
        }
        baseHoleOffset += baseHoles[j].size();
        upHoleOffset += baseHoles[j].size();
    }

    return result;
}

int SupportBase::rectangleBaseNew(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles){
    Polygon downConvex;
    Polygon upConvex;
    Polygon convex;
    int res = rectangleBaseNoSlot(bottomPoints, baseTriangles,convex,downConvex,upConvex);
    if(res < 0)
        return res;
    Polygon  upOffsetConvex;
    int res2 = generateUpBottomBoundaryForRectangleBase(convex, upOffsetConvex);
    if(res2 > 0)
    {
        addSlotComponent(upOffsetConvex,upConvex,downConvex, baseTriangles); //upOffsetConvex,upConvex,downConvex 都是逆时针顺序
    }
    return res;
}
//老的矩形底座是正常运行的，因为矩形多边形再如何扩张，得到的仍旧是四个点，不会出现上下边缘顶点数量不同的情况。
int SupportBase::rectangleBase(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles){
    if(bottomPoints.size()<3){
        return -1;
    }

    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    float enableHoles = m_baseConfig.enableHoles;

    Polygon rect, expand, upRect;
    vector<vector<QVector3D>> baseHoles, upHoles;
    GeomTriangles tempGeo;

//    int result = minAreaBoundingRectangle(bottomPoints, rect);
    int result = boundingRectangle(bottomPoints, rect);
    if(result<0)
        return result;
    if(rect.size()==0)
        return -1;
    // result = expandPolygon(rect, offset, expand);
    //offset_contours(rect, offset + 0.1, expand);
    generateUpBottomBoundaryForRectangleBase(rect, offset + 0.1, expand);
    if(expand.size()==0)
        return -1;
    // rect = expand;
    if(enableHoles){
        std::vector<vector<QVector3D>> projectHoleV;
        result = generateBaseHoles(expand, bottomPoints, projectHoleV,baseHoles);
    }
    //下底面三角面片
    result = makeBaseTriangles(expand, baseHoles, tempGeo);

    int idxOffset = 0;
    int bottomoffset = tempGeo.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    baseTriangles.vertices.insert(baseTriangles.vertices.end(), tempGeo.vertices.begin(), tempGeo.vertices.end());
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][2]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][0]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    result = generateUpBottomBoundaryForRectangleBase(rect, upRect);

    idxOffset = baseTriangles.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;

    for (auto&ver:upRect) {
        baseTriangles.vertices.push_back(array<float,3>{ver.x(), ver.y(), ver.z()});
    }
    for (int i = 0; i < baseHoles.size(); ++i) {
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            baseTriangles.vertices.push_back(array<float,3>{baseHoles[i][j].x(), baseHoles[i][j].y(), height});
        }
    }
//    上底面三角面
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][0]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][2]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    // 上下边缘
    for(int i = 0; i < expand.size(); i++) {
        int index = (i+1) % (expand.size());
        baseTriangles.faces.push_back(array<int,3>{i, index + bottomoffset,i + bottomoffset});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{i, index, index + bottomoffset}); // 下下上
        baseTriangles.facecount++;
    }

    // 上下孔洞
    int baseHoleOffset = expand.size();
    int upHoleOffset = bottomoffset + upRect.size();
    for (int j = 0; j < baseHoles.size(); ++j) {
        for(int i = 0; i < baseHoles[j].size(); i++) {
            int bottom = i+baseHoleOffset;
            int up = i+upHoleOffset;
            int index = (i+1) % (baseHoles[j].size());
            baseTriangles.faces.push_back(array<int,3>{bottom,  index + upHoleOffset, up});//下上上
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int,3>{bottom, index + baseHoleOffset, index + upHoleOffset}); // 下下上
            baseTriangles.facecount++;
        }
        baseHoleOffset += baseHoles[j].size();
        upHoleOffset += baseHoles[j].size();
    }

    return result;
}

//距离，两个中心点，各绘制两个圆，两个圆再用矩形包裹连接，然后再上下绘制缝合
int SupportBase::minAreaBase(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles){
    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    float slotAngle = m_baseConfig.slotAngle;
    if(bottomPoints.size()<3){
        return -1;
    }
    //if(offset<1e-6 || height < 1e-6){
    if( height < 1e-6){
        return -1;
    }

    float radius = 2.0 + offset;
    //float radius =  offset;
    int edgeNum =32;
    vector<pair<QVector3D,vector<QVector3D>>> circles;
    vector<QVector3D> bounding;

    // 下底面圆
    baseTriangles.vertcount = bottomPoints.size()*(edgeNum + 1); //中心点是 bottomPoints[i],围绕中心点有 32个顶点，与中心点拼接三角形
    for (int i = 0; i < bottomPoints.size(); ++i) {
        bounding.clear();
        generateHoleBounding(bottomPoints[i], radius, edgeNum, bounding);
        baseTriangles.vertices.push_back(array<float,3>{bottomPoints[i].x(), bottomPoints[i].y(), bottomPoints[i].z()});
        for (int cnt = 0; cnt < bounding.size(); ++cnt) {
            baseTriangles.vertices.push_back(array<float,3>{bounding[cnt].x(), bounding[cnt].y(), bounding[cnt].z()});

            int offset = i*(edgeNum+1); //顶点起始序号，这个是中心点bottomPoints[i]
            int localId = (cnt+1)% (edgeNum); //offset+cnt+1,当前顶点，   offset + localId + 1 下一个顶点
            baseTriangles.faces.push_back(array<int, 3>{offset, offset+cnt+1, offset + localId + 1});
            baseTriangles.facecount++;
        }
    }

    // 下底面连接
    Pair pointPairs;
    int result = makePointPairsNew(bottomPoints, 30, pointPairs);
    for (auto&pair : pointPairs) {
        int indOffset = baseTriangles.vertcount;
        QVector3D vec = pair.second-pair.first;
        QVector3D dir = QVector3D(vec.y(),-vec.x(),vec.z());
        dir.normalize();
        QVector3D p1 = pair.first + dir*radius;
        baseTriangles.vertices.push_back(array<float,3>{p1.x(), p1.y(), p1.z()});
        baseTriangles.vertcount++;
        QVector3D p2 = pair.first - dir*radius;
        baseTriangles.vertices.push_back(array<float,3>{p2.x(), p2.y(), p2.z()});
        baseTriangles.vertcount++;
        QVector3D p3 = pair.second + dir*radius;
        baseTriangles.vertices.push_back(array<float,3>{p3.x(), p3.y(), p3.z()});
        baseTriangles.vertcount++;
        QVector3D p4 = pair.second - dir*radius;
        baseTriangles.vertices.push_back(array<float,3>{p4.x(), p4.y(), p4.z()});
        baseTriangles.vertcount++;

        baseTriangles.faces.push_back(array<int, 3>{indOffset, indOffset+1, indOffset+2});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{indOffset+1, indOffset+3, indOffset+2});
        baseTriangles.facecount++;
    }

    int downVertNum = baseTriangles.vertcount;
    float rad = slotAngle/180.0*PI;
    float upRadius = abs(rad)< 1e-6?0:(height*(1/tan(rad))) + radius;
    //上底面圆
    baseTriangles.vertcount += bottomPoints.size()*(edgeNum + 1);
    for (int i = 0; i < bottomPoints.size(); ++i) {
        bounding.clear();
        generateHoleBounding(bottomPoints[i], upRadius, edgeNum, bounding);
        baseTriangles.vertices.push_back(array<float,3>{bottomPoints[i].x(), bottomPoints[i].y(), height});
        for (int cnt = 0; cnt < bounding.size(); ++cnt) {
            baseTriangles.vertices.push_back(array<float,3>{bounding[cnt].x(), bounding[cnt].y(), height});

            int offset = i*(edgeNum + 1) + downVertNum;
            int localId = (cnt+1)% (edgeNum);
            baseTriangles.faces.push_back(array<int, 3>{offset, offset + localId + 1, offset+cnt+1});
            baseTriangles.facecount++;
        }
    }
    //上底面连接
    for (auto&pair : pointPairs) {
        int indOffset = baseTriangles.vertcount;
        QVector3D vec = pair.second-pair.first;
        QVector3D dir = QVector3D(vec.y(),-vec.x(),height);
        dir.normalize();
        QVector3D p1 = pair.first + dir*upRadius;
        baseTriangles.vertices.push_back(array<float,3>{p1.x(), p1.y(), height});
        baseTriangles.vertcount++;
        QVector3D p2 = pair.first - dir*upRadius;
        baseTriangles.vertices.push_back(array<float,3>{p2.x(), p2.y(), height});
        baseTriangles.vertcount++;
        QVector3D p3 = pair.second + dir*upRadius;
        baseTriangles.vertices.push_back(array<float,3>{p3.x(), p3.y(), height});
        baseTriangles.vertcount++;
        QVector3D p4 = pair.second - dir*upRadius;
        baseTriangles.vertices.push_back(array<float,3>{p4.x(), p4.y(), height});
        baseTriangles.vertcount++;
        baseTriangles.faces.push_back(array<int, 3>{indOffset, indOffset+2, indOffset+1});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{indOffset+1, indOffset+2, indOffset+3});
        baseTriangles.facecount++;
    }

    //上下圆
    for (int i = 0; i < bottomPoints.size(); ++i) {
        int offset = i*(edgeNum + 1);
        for (int j = 0; j < edgeNum; ++j) {
            int downIdx = offset + 1;
            int upIdx = downIdx + downVertNum;
            int localIdx = (j+1) % edgeNum; // 0~edgNum
            baseTriangles.faces.push_back(array<int, 3>{downIdx + j, upIdx + j , upIdx+ localIdx});
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int, 3>{downIdx + j, upIdx + localIdx, downIdx + localIdx});
            baseTriangles.facecount++;
        }

    }

    int circlePointNum = bottomPoints.size()*(edgeNum + 1);
    int edgePointNum = pointPairs.size()*4;
    int upOffset = circlePointNum*2 + edgePointNum;
    //上下连接
    for(int i = 0; i < pointPairs.size(); i++){
        int local = i * 4;
        baseTriangles.faces.push_back(array<int, 3>{circlePointNum + local, upOffset + local + 2 , upOffset + local});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{circlePointNum + local, circlePointNum + local +2, upOffset + local + 2});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{circlePointNum + local + 2, upOffset + local + 3 , upOffset + local + 2});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int ,3>{circlePointNum + local + 2, circlePointNum + local + 3 , upOffset + local + 3});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{circlePointNum + local + 1, upOffset + local + 1, upOffset + local + 3});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{circlePointNum + local + 1, upOffset + local + 3, circlePointNum + local + 3});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{circlePointNum + local + 1, upOffset + local, upOffset + local + 1});
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int, 3>{circlePointNum + local + 1, circlePointNum + local, upOffset + local});
        baseTriangles.facecount++;
    }

    return result;
}
//用聚类的方法将点进行分类，点在生成时候是按照x,y 方向 0.5 的步长进行添加的，分类后，再用range的四个端点去检测去除最外围的区域点，剩下的就是在模型的中间镂空区域的点
//type: 0 是非场景导入内部构建底阀， 1 是场景导入时的二次复原底阀
void SupportBase::caculHoleProjectPoints(int type, vector<QVector3D>range, vector<QVector3D>& pointsNoCollV,std::vector<vector<QVector3D>>& pointsNoCollVV)
{
    //float searchR = std::sqrt(0.5*0.5*2)+0.1;
    float searchR = std::sqrt(m_step*m_step*2)+0.2*m_step;
    /*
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
*/


    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<pointsNoCollV.size();i++)
    {
        KdTree::Point kdp ;
        kdp.x = pointsNoCollV[i][0];
        kdp.y = pointsNoCollV[i][1];
        kdp.z = pointsNoCollV[i][2];
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> visitFlagVec;
    visitFlagVec.resize(pointCloud.pts.size(),false);
    kdtree.buildIndex(pointCloud);

    int sumcnt = 0;
    std::vector<int> groundTreeGroup;
    std::vector<std::vector<int>> pointGroupVec;
    for(int i=0;i<pointCloud.pts.size();i++) // 0 号点落在空白区域的最外层，不属于模型的镂空区域
    {
        //if(sumcnt > 10)
        // break;
        if(visitFlagVec[i])
            continue;
        visitFlagVec[i] = true;
        std::set<int> seedSet;
        seedSet.insert(i);
        std::vector<int> pointGroup;
        pointGroup.push_back(i);
        while(seedSet.size()>0)
        {
            int pointIndex = *seedSet.begin();
            seedSet.erase(seedSet.begin());
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            Vector centerP;
            centerP[0] = pointCloudCopy.pts[pointIndex].x;
            centerP[1] = pointCloudCopy.pts[pointIndex].y;
            centerP[2] = pointCloudCopy.pts[pointIndex].z;
            //kdtree.radiusSearch(pointCloudCopy.pts[i],10.f,indexDistances);
            float rSq = searchR*searchR;
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            for(int k=0;k<indexDistances.size();k++)
            {
                if(indexDistances[k].first == pointIndex)
                    continue;
                else
                {
                    if(!visitFlagVec[indexDistances[k].first])//扩散
                    {
                        seedSet.insert(indexDistances[k].first);
                        pointGroup.push_back(indexDistances[k].first);
                        visitFlagVec[indexDistances[k].first] = true;
                    }
                }
            }
        }
        if(type == 0)
        {
            if(i>0 && pointGroup.size()>3) //太小的点集合舍弃  , 存在mesh ，构建过射线求交库情景下，i=0 序号是模型外围的没有射中的点，因为做射线求交投影模型时就是从最左上角不可能射中模型的位置开始一行行进行的，模型外围的矩形框是做过稍微放大处理的，一定不会接触到模型表面
            {
                pointGroupVec.push_back(std::move(pointGroup)); //得到一类点集合
            }
        }
        else
        {
            if(pointGroup.size()>3) //太小的点集合舍弃
            {
                pointGroupVec.push_back(std::move(pointGroup)); //得到一类点集合
            }
        }

    }
    for(auto& group:pointGroupVec)
    {
        vector<QVector3D> pointV;
        for(auto& pIndex:group)
        {
            pointV.push_back(pointsNoCollV[pIndex]);
        }
        pointsNoCollVV.push_back(std::move(pointV));
    }
}

void SupportBase::expandPolygen(vector<QVector3D>& contoursA,float offset,std::vector<QVector3D>& polyOut)
{
    constexpr float kScale = 1.0e6f;
    TreeSupportLib_ClipperLib::Paths input_pathsA;
    {
       TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contoursA.begin(), contoursA.end(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_pathsA.push_back(std::move(input_path));
    };

    std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
    TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
    MeshCommonArg::offset_openContours5(input_pathsA, offset,input_pathsBOffset);//做完支撑线扩张过滤后，再做边缘线内缩
    if(input_pathsBOffset.size()>0)
    {

        std::for_each(input_pathsBOffset[0].begin(), input_pathsBOffset[0].end(), [&](const TreeSupportLib_ClipperLib::IntPoint &vertex) {
            polyOut.push_back(QVector3D(vertex.X/kScale,vertex.Y/kScale,0));
        });
    }

}
//计算模型在底座投影时的中空区域周围 收缩 offset 后得到的边缘， 找出中空区域的凹包，将凹包收缩，这样相当于投影区域在扩张膨胀
void SupportBase::caculModelProjectHole(float offset, std::vector<vector<QVector3D>>& pointsNoCollVV,std::vector<vector<QVector3D>>& projectHoleV)
{
    for(auto& projectPoints: pointsNoCollVV)
    {
        vector<QVector3D>  convex, concave;
        vector<int> convexIdx;
        int res = convexHull(projectPoints, convex, convexIdx); //计算投影点的凸包
        if(res <0)
            continue;
        if(convex.size()==0)
            continue;
        vector<pair<int,QVector3D>> concavehull;
        ConcaveHull concaveHull(projectPoints);
        concaveHull.generateConcaveHull(projectPoints, convex, convexIdx, 0.00, concavehull);//计算投影区域的凹包

        vector<QVector3D> concavehullPoly;
        for(auto& ele:concavehull)
        {
            concavehullPoly.push_back(ele.second);
        }
        std::vector<QVector3D> polyOffset;
        expandPolygen(concavehullPoly,-offset,polyOffset); // 收缩 offset 距离，中空区域需要收缩，这样才相当于投影区域膨胀

        std::vector<bool> flagV( polyOffset.size(), false); //解决 abcdeff.stl 模型投影底阀生成底阀偶发失败的问题，polyOffset 中出现靠太近的点，怀疑是引起偏置异常
        Polygon polyOffsetAnother;
        for (int i = 0; i < polyOffset.size(); i++)
        {
            int nextIndex = (i + 1) % polyOffset.size();
            QVector3D p = polyOffset[i];
            QVector3D pNext = polyOffset[nextIndex];
            float dis = Math3DHelper::distance(p, pNext);
            if (dis < 1e-4)
            {
                flagV[nextIndex] = true;
                //std::cout <<"zyl 2222222222222222222222222  caculModelProjectHole"<<std::endl;
            }
            else
            {
            }

        }
        for(int i=0;i<flagV.size();i++)
        {
            if(!flagV[i])
            {
                polyOffsetAnother.push_back(polyOffset[i]);
            }
        }
        polyOffset = polyOffsetAnother;


        if(polyOffset.size()==0)
            continue;
        std::reverse(polyOffset.begin(),polyOffset.end()); //必须逆转，否则中空底阀的中空位置的面片会反向,会出现切片异常
        projectHoleV.push_back(std::move(polyOffset));
        /*
        Polygon expand;
        int result = concaveHull.expandConcaveHull(concavehull, convex, -(offset), expand); //扩张 凹包
        if(expand.size()==0)
            continue;
        projectHoleV.push_back(std::move(expand));
*/
    }

    /*
    for(auto& poly:projectHoleV) //这段是废代码，考虑删除
    {
        std::vector<QVector3D> polyOffset;
        expandPolygen(poly,-offset,polyOffset);
    }
    */
}
void SupportBase::filterBottomPoint(vector<QVector3D>& bottomPointsIn,std::vector<vector<QVector3D>>& projectHoleV,vector<QVector3D>& bottomPointsOut)
{

    constexpr float kScale = 1.0e6f;
    std::vector<TreeSupportLib_ClipperLib::Paths> contoursPolygonVecGroup;
    TreeSupportLib_ClipperLib::Paths contourPolygonVec;
    for(auto& contour:projectHoleV) //expandFilterclassifyContoursPolygonVec 扩张过滤后的结果再进行缩进过滤
    {
        TreeSupportLib_ClipperLib::Path path;
        std::for_each(contour.begin(), contour.end(), [&](const QVector3D &vertex) {
            path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        contourPolygonVec.push_back(std::move(path));
    }
    contoursPolygonVecGroup.push_back(std::move(contourPolygonVec));

    if(projectHoleV.size()>0)
    {
        for_each(bottomPointsIn.begin(),bottomPointsIn.end(),[&](const QVector3D& p){

            TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p[0]*kScale),static_cast<long long>(p[1]*kScale) );
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(contoursPolygonVecGroup, polygonP);
            if(!isInArea)
            {
                //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                bottomPointsOut.push_back(p);
            }
        });
    }
    else
    {
        bottomPointsOut = bottomPointsIn;
    }


}
//可以改进方案，比如对 upConvex，downConvex 做均匀插值，插值密集些，然后在 generateUpBottomBoundaryForProjArea 中clipper库生成的 upOffsetConvex，对 upOffsetConvex 做相对均匀插值，让插值点数量等于 upConvex ，downConvex 的数量， 最后upConvex中去参考点找到 upOffsetConvex 中的最近点，以此重新调整 upOffsetConvex 中元素的摆放顺序使得按照upConvex中的对应点摆放，这样后续生成slot就能均匀
//暂时不实现，后续需要时再处理
bool SupportBase::interpolateSlotPolygon(Polygon& convex,Polygon& downConvex,Polygon& upConvex,Polygon& convexOut,Polygon& downConvexOut,Polygon& upConvexOut)
{

    return true;
}
int SupportBase::projectBaseNew(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles)
{
/*  //test check code
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for (int i = 0; i < bottomPoints.size(); i++)
    {
        KdTree::Point kdp;
        kdp.x = bottomPoints[i][0];
        kdp.y = bottomPoints[i][1];
        kdp.z = bottomPoints[i][2];
        pointCloud.pts.push_back(kdp);
    }
    kdtree.buildIndex(pointCloud);

    for (int i = 0; i < pointCloud.pts.size(); i++) // 0 号点落在空白区域的最外层，不属于模型的镂空区域
    {
        Vector centerP;
        centerP[0] = pointCloud.pts[i].x;
        centerP[1] = pointCloud.pts[i].y;
        centerP[2] = pointCloud.pts[i].z;
        //kdtree.radiusSearch(pointCloudCopy.pts[i],10.f,indexDistances);
        float r = 1e-2;
        float rSq = r * r;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        kdtree.radiusSearch(centerP, rSq, indexDistances);
        if (indexDistances.size() > 1)
        {
            rSq = rSq;
        }
        for (int k = 0; k < indexDistances.size(); k++)
        {

        }
    }
*/

    Polygon downConvex;
    Polygon upConvex;
    Polygon convex;
    int res = projectBaseNoSlot(mesh,bottomPoints, baseTriangles,convex,downConvex,upConvex);//convex扩张生成了 downConvex，此处的 upConvex数值上等于downConvex
    if(res < 0)
        return res;

    Polygon  upOffsetConvex;
    //int res2 = generateUpBottomBoundaryForProjArea(convex, upOffsetConvex); //基于convex扩张比  downConvex 更大些范围，考虑到 slot倒角引起的扩张,这种扩张对于非凸包类型可能导致upOffsetConvex内点的个数远远多余 upConvex点的个数，这样后续构建slot倒角面片时会因为顶点数量严重匹配不了引起生成的slot形态变形严重
    //不用上述 generateUpBottomBoundaryForProjArea 方案，用等数量点的膨胀方式，这样得到的点虽然出现交叉，生成的slot 中会有少量交叉面片，但整体上还是相对均匀的
    //再就是可以改进方案，比如对 upConvex，downConvex 做均匀插值，插值密集些，然后在 generateUpBottomBoundaryForProjArea 中clipper库生成的 upOffsetConvex，对 upOffsetConvex 做相对均匀插值，让插值点数量等于 upConvex ，downConvex 的数量， 最后upConvex中去参考点找到 upOffsetConvex 中的最近点，以此重新调整 upOffsetConvex 中元素的摆放顺序使得按照upConvex中的对应点摆放，这样后续生成slot就能均匀

    float height = m_baseConfig.height;
    float slotAngle = m_baseConfig.slotAngle;
    if(slotAngle>=88.9f)
        return res;
    float rad = slotAngle / 180.0 *PI;
    float offsetDis = abs(rad)< 1e-6?0:(height*(1/tan(rad)));
    int res2 = ConcaveHull::expandPolyNoChangePSize(downConvex, offsetDis, upOffsetConvex);
    for (int i = 0; i < upOffsetConvex.size(); ++i) {
        upOffsetConvex[i].setZ(height);
    }

    if(res2 > 0)
    {
        addSlotComponent(upOffsetConvex,upConvex,downConvex, baseTriangles); //upOffsetConvex,upConvex,downConvex 都是逆时针顺序
    }
    return res;
}

int SupportBase::projectBaseNoSlot(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles,Polygon& convexOut,Polygon& downConvexOut,Polygon& upConvexOut){
    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    bool enableHoles = m_baseConfig.enableHoles;

    if(bottomPoints.size()<3){
        return -1;
    }
    vector<QVector3D> projPoints, rangeBox, shadow, convex, concave;
    vector<int> convexIdx;

    for (auto&vert : mesh.all_vertices()) {
        Traits::Point p = mesh.point(vert);
        projPoints.push_back(QVector3D(p[0],p[1],0.0));
    }
    //得到的矩形是相对于模型严格包裹的矩形稍微放大一点的矩形，这样后续做射线求交时可以把外围没有射中的点轻松过滤掉
    int result = boundingRectangle(projPoints, rangeBox); //取模型中的所有顶点集合，再取该集合的矩体，矩体内用点阵向模型做射线，射中模型的就是投影点
    if(result <0)
        return result;
    vector<QVector3D> pointsNoCollV;
    result = generateShadowPoints(rangeBox, m_modelPrjPts,pointsNoCollV); //pointsNoCollV 没有射中模型的点，m_modelPrjPts射中模型的点
    if(result < 0)
        return result;
    result = convexHull(m_modelPrjPts, convex, convexIdx); //计算投影点的凸包convex   ， convexIdx 是凸包点在 m_modelPrjPts 中的序号集合
    //QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\projectBase1.obj";
    //MeshCommonArg::writeClosePolygen(convex,pathTemp.toStdString());
    if(result < 0)
        return result;
    if(convex.size()==0)
        return -1;
    vector<pair<int,QVector3D>> concavehull;
    vector<QVector3D> concavehullCopy;
    ConcaveHull concaveHull(m_modelPrjPts);
    concaveHull.generateConcaveHull(m_modelPrjPts, convex, convexIdx, 0.00, concavehull);//计算投影区域的凹包concavehull
    for(auto& ele:concavehull)
    {
        concavehullCopy.push_back(ele.second);
    }
    /*
    QString pathTemp2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\concavehullCopy.obj";
    MeshCommonArg::writeClosePolygen(concavehullCopy,pathTemp2.toStdString());
    QString pathTemp3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\convex.obj";
    MeshCommonArg::writeClosePolygen(convex,pathTemp3.toStdString());
    QString pathTemp4 = "D:\\zyl\\modelData\\supportModelData\\outputData\\modelPrjPts.obj";
    MeshCommonArg::writeClosePolygen(m_modelPrjPts,pathTemp4.toStdString());
    */

    
    Polygon concavehullCopyAnother;
    std::vector<bool> flagV2( concavehullCopy.size(), false); //解决 abcdeff.stl 生成投影底阀偶发失败的问题，concavehullCopy中存在靠太近的点，甚至重合点，引起后续做偏置异常
    for (int i = 0; i < concavehullCopy.size(); i++)
    {
        int nextIndex = (i + 1) % concavehullCopy.size();
        QVector3D p = concavehullCopy[i];
        QVector3D pNext = concavehullCopy[nextIndex];
        float dis = Math3DHelper::distance(p, pNext);
        if (dis < 1e-4)
        {
            flagV2[nextIndex] = true;
            //std::cout <<"zyl 2222222222222222222222222"<<std::endl;
        }
    }
    for(int i=0;i<flagV2.size();i++)
    {
        if(!flagV2[i])
        {
            concavehullCopyAnother.push_back(concavehullCopy[i]);
        }
    }
    concavehullCopy = concavehullCopyAnother;
    
    convexOut = concavehullCopy;
    Polygon expand, upConcave;
    vector<vector<QVector3D>> baseHoles, upHoles;
    GeomTriangles tempGeo;

    //下底面凹包外扩
    //result = concaveHull.expandConcaveHull(concavehull, convex, (offset+0.5), expand); //扩张 凹包
    generateUpBottomBoundaryForProjArea(concavehullCopy, offset + 0.1, expand);


    std::vector<bool> flagV( expand.size(), false);
    Polygon expandAnother;
    for (int i = 0; i < expand.size(); i++)//解决 abcdeff.stl 生成投影底阀偶发失败的问题，concavehullCopy中存在靠太近的点，甚至重合点，引起后续做偏置异常
    {
		int nextIndex = (i + 1) % expand.size();
        QVector3D p = expand[i];
        QVector3D pNext = expand[nextIndex];
		float dis = Math3DHelper::distance(p, pNext);
        if (dis < 1e-4) //存在dis 接近0，甚至完全等于 0 的情况
        {
            flagV[nextIndex] = true;
            //std::cout <<"zyl 2222222222222222222222222"<<std::endl;
        }
    }
    for(int i=0;i<flagV.size();i++)
    {
        if(!flagV[i])
        {
            expandAnother.push_back(expand[i]);
        }
    }
    expand = expandAnother;


    if(expand.size()==0)
        return -1;
    //QString pathTemp3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\expand1.obj";
    //MeshCommonArg::writeClosePolygen(expand,pathTemp3.toStdString());
    std::vector<vector<QVector3D>> pointsNoCollVV;
    std::vector<vector<QVector3D>> projectHoleV;
    caculHoleProjectPoints(0,rangeBox, pointsNoCollV, pointsNoCollVV);//模型的中间镂空区域的点,这些点在模型的矩形底座范围内，但又不是投影区域，按照聚类存放在 pointsNoCollVV 中
    //pointsNoCollVV.clear(); //测试时，放开改行代码可以关闭投影面积的中空效果
    caculModelProjectHole(offset,  pointsNoCollVV,projectHoleV);//计算模型在底座投影时的中空区域收缩 offset 后得到的多条边缘projectHoleV
    for(auto& pointsNoCollVEle:pointsNoCollVV) //孔洞区域的投射点需要导出到场景文件，用于导入恢复，但最好的做法是直接导出底阀网格数据，这样不需要在还原处理上搞这么复杂，后期可以改进
    {
        std::copy(pointsNoCollVEle.begin(),pointsNoCollVEle.end(),std::back_inserter(m_holeProjectPts));
    }

    concave = expand;
    downConvexOut = expand;
    
    if(enableHoles){
        generateBaseHoles(expand, bottomPoints,projectHoleV, baseHoles); //生成镂空多边形
    }
    std::copy(projectHoleV.begin(),projectHoleV.end(),std::back_inserter(baseHoles)); //中空区域本身也相当于镂空，把数据放入 baseHoles，后续按照镂空绘制
    //baseHoles.clear();
    //下底面三角面片
    result = makeBaseTriangles(concave, baseHoles, tempGeo);// baseHoles 允许是空的，，可有孔洞

    //test  check
    /*
    std::vector<QVector3D> verticsQV;
    for(auto& vertP:tempGeo.vertices)
    {
        verticsQV.emplace_back(vertP[0], vertP[1], vertP[2]);
    }
    for (auto& vertP : verticsQV)
    {
        if (isnan(vertP[0]) || isnan(vertP[1]) || isnan(vertP[2]))
        {
            vertP = vertP;
        }
        if (std::abs(vertP[0]) > 500.f || std::abs(vertP[1]) > 500.f || std::abs(vertP[2]) > 500.f)
        {
            vertP = vertP;
        }
    }
*/
    //test  check  end

    int idxOffset = 0;
    int bottomoffset = tempGeo.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    baseTriangles.vertices.insert(baseTriangles.vertices.end(), tempGeo.vertices.begin(), tempGeo.vertices.end());
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][2]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][0]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }


    upConcave = expand;
    for (int i = 0; i < upConcave.size(); ++i) {
        upConcave[i].setZ(height);
    }
    upConvexOut = upConcave;
    idxOffset = baseTriangles.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;

    //test  check
    /*
    for(auto& vertP:upConcave)
    {
        if(isnan(vertP[0]) || isnan(vertP[1]) || isnan(vertP[2]))
        {
            vertP = vertP;
        }
        if(std::abs(vertP[0])>500.f || std::abs(vertP[1])>500.f ||std::abs(vertP[2])>500.f )
        {
            vertP = vertP;
        }
    }
    for (int i = 0; i < baseHoles.size(); ++i) {
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            auto& vertP = baseHoles[i][j];
            if(isnan(vertP[0]) || isnan(vertP[1]) || isnan(vertP[2]))
            {
                vertP = vertP;
            }
            if(std::abs(vertP[0])>500.f || std::abs(vertP[1])>500.f ||std::abs(vertP[2])>500.f )
            {
                vertP = vertP;
            }
        }
    }
    */
    //test  check end

    //上底面 面片
    for (auto&ver:upConcave) {
        baseTriangles.vertices.push_back(array<float,3>{ver.x(), ver.y(), ver.z()});
    }
    for (int i = 0; i < baseHoles.size(); ++i) {
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            baseTriangles.vertices.push_back(array<float,3>{baseHoles[i][j].x(), baseHoles[i][j].y(), height});
        }
    }
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][0]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][2]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    // 上下底面外边缘的侧向连接
    for(int i = 0; i < concave.size(); i++) {
        int index = (i+1) % (concave.size());
        baseTriangles.faces.push_back(array<int,3>{i, index + bottomoffset,i + bottomoffset});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{i, index, index + bottomoffset}); // 下下上
        baseTriangles.facecount++;
    }

    // 上下孔洞，这其中已经把中空区域当成了孔洞区域，中空区域侧边连接也在此完成
    int baseHoleOffset = concave.size();
    int upHoleOffset = bottomoffset + upConcave.size();
    for (int j = 0; j < baseHoles.size(); ++j) {
        for(int i = 0; i < baseHoles[j].size(); i++) {
            int bottom = i+baseHoleOffset;
            int up = i+upHoleOffset;
            int index = (i+1) % (baseHoles[j].size());
            baseTriangles.faces.push_back(array<int,3>{bottom,  index + upHoleOffset, up});//下上上
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int,3>{bottom, index + baseHoleOffset, index + upHoleOffset}); // 下下上
            baseTriangles.facecount++;
        }
        baseHoleOffset += baseHoles[j].size();
        upHoleOffset += baseHoles[j].size();
    }

    return result;
}
int SupportBase::projectBaseNoSlot(vector<QVector3D> bottomPoints,GeomTriangles& baseTriangles,Polygon& convexOut,Polygon& downConvexOut,Polygon& upConvexOut)
{
    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    bool enableHoles = m_baseConfig.enableHoles;

    if(bottomPoints.size()<3){
        return -1;
    }
    vector<QVector3D> projPoints, rangeBox, shadow, convex, concave;
    vector<int> convexIdx;
    vector<QVector3D> pointsNoCollV = m_holeProjectPts; //落在模型中空区域的投射点
    int result = convexHull(m_modelPrjPts, convex, convexIdx); //计算模型投影点的凸包convex
    //QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\projectBase1.obj";
    //MeshCommonArg::writeClosePolygen(convex,pathTemp.toStdString());
    if(result < 0)
        return result;
    if(convex.size()==0)
        return -1;
    vector<pair<int,QVector3D>> concavehull;
    vector<QVector3D> concavehullCopy;
    ConcaveHull concaveHull(m_modelPrjPts);
    concaveHull.generateConcaveHull(m_modelPrjPts, convex, convexIdx, 0.00, concavehull);//计算投影区域的凹包concavehull
    for(auto& ele:concavehull)
    {
        concavehullCopy.push_back(ele.second);
    }
    //QString pathTemp2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\concavehull1.obj";
    // MeshCommonArg::writeClosePolygen(concavehullCopy,pathTemp2.toStdString());


    Polygon concavehullCopyAnother;
    std::vector<bool> flagV2( concavehullCopy.size(), false); //解决 abcdeff.stl 生成投影底阀偶发失败的问题，concavehullCopy中存在靠太近的点，甚至重合点，引起后续做偏置异常
    for (int i = 0; i < concavehullCopy.size(); i++)
    {
        int nextIndex = (i + 1) % concavehullCopy.size();
        QVector3D p = concavehullCopy[i];
        QVector3D pNext = concavehullCopy[nextIndex];
        float dis = Math3DHelper::distance(p, pNext);
        if (dis < 1e-4)
        {
            flagV2[nextIndex] = true;
            //std::cout <<"zyl 2222222222222222222222222"<<std::endl;
        }
    }
    for(int i=0;i<flagV2.size();i++)
    {
        if(!flagV2[i])
        {
            concavehullCopyAnother.push_back(concavehullCopy[i]);
        }
    }
    concavehullCopy = concavehullCopyAnother;


    convexOut = concavehullCopy;
    Polygon expand, upConcave;
    vector<vector<QVector3D>> baseHoles, upHoles;
    GeomTriangles tempGeo;

    //下底面凹包外扩
    //result = concaveHull.expandConcaveHull(concavehull, convex, (offset+0.5), expand); //扩张 凹包
    generateUpBottomBoundaryForProjArea(concavehullCopy, offset + 0.1, expand);

    std::vector<bool> flagV( expand.size(), false);
    Polygon expandAnother;
    for (int i = 0; i < expand.size(); i++)//解决 abcdeff.stl 生成投影底阀偶发失败的问题，concavehullCopy中存在靠太近的点，甚至重合点，引起后续做偏置异常
    {
        int nextIndex = (i + 1) % expand.size();
        QVector3D p = expand[i];
        QVector3D pNext = expand[nextIndex];
        float dis = Math3DHelper::distance(p, pNext);
        if (dis < 1e-4)
        {
            flagV[nextIndex] = true;
            //std::cout <<"zyl 2222222222222222222222222"<<std::endl;
        }
    }
    for(int i=0;i<flagV.size();i++)
    {
        if(!flagV[i])
        {
            expandAnother.push_back(expand[i]);
        }
    }
    expand = expandAnother;

    if(expand.size()==0)
        return -1;
    //QString pathTemp3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\expand1.obj";
    //MeshCommonArg::writeClosePolygen(expand,pathTemp3.toStdString());
    std::vector<vector<QVector3D>> pointsNoCollVV;
    std::vector<vector<QVector3D>> projectHoleV;
    caculHoleProjectPoints(1,rangeBox, pointsNoCollV, pointsNoCollVV);//模型的中间镂空区域的点,这些点在模型的矩形底座范围内，但又不是投影区域，按照聚类存放在 pointsNoCollVV 中
    caculModelProjectHole(offset,  pointsNoCollVV,projectHoleV);//计算模型在底座投影时的中空区域收缩 offset 后得到的多条边缘projectHoleV


    concave = expand;
    downConvexOut = expand;

    if(enableHoles){
        generateBaseHoles(expand, bottomPoints,projectHoleV, baseHoles); //生成镂空多边形
    }
    std::copy(projectHoleV.begin(),projectHoleV.end(),std::back_inserter(baseHoles)); //中空区域本身也相当于镂空，把数据放入 baseHoles，后续按照镂空绘制
    //baseHoles.clear();
    //下底面三角面片
    result = makeBaseTriangles(concave, baseHoles, tempGeo);// baseHoles 允许是空的，，可有孔洞

    int idxOffset = 0;
    int bottomoffset = tempGeo.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    baseTriangles.vertices.insert(baseTriangles.vertices.end(), tempGeo.vertices.begin(), tempGeo.vertices.end());
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][2]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][0]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }


    upConcave = expand;
    for (int i = 0; i < upConcave.size(); ++i) {
        upConcave[i].setZ(height);
    }
    upConvexOut = upConcave;
    idxOffset = baseTriangles.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    //上底面 面片
    for (auto&ver:upConcave) {
        baseTriangles.vertices.push_back(array<float,3>{ver.x(), ver.y(), ver.z()});
    }
    for (int i = 0; i < baseHoles.size(); ++i) {
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            baseTriangles.vertices.push_back(array<float,3>{baseHoles[i][j].x(), baseHoles[i][j].y(), height});
        }
    }
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][0]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][2]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    // 上下底面外边缘的侧向连接
    for(int i = 0; i < concave.size(); i++) {
        int index = (i+1) % (concave.size());
        baseTriangles.faces.push_back(array<int,3>{i, index + bottomoffset,i + bottomoffset});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{i, index, index + bottomoffset}); // 下下上
        baseTriangles.facecount++;
    }

    // 上下孔洞，这其中已经把中空区域当成了孔洞区域，中空区域侧边连接也在此完成
    int baseHoleOffset = concave.size();
    int upHoleOffset = bottomoffset + upConcave.size();
    for (int j = 0; j < baseHoles.size(); ++j) {
        for(int i = 0; i < baseHoles[j].size(); i++) {
            int bottom = i+baseHoleOffset;
            int up = i+upHoleOffset;
            int index = (i+1) % (baseHoles[j].size());
            baseTriangles.faces.push_back(array<int,3>{bottom,  index + upHoleOffset, up});//下上上
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int,3>{bottom, index + baseHoleOffset, index + upHoleOffset}); // 下下上
            baseTriangles.facecount++;
        }
        baseHoleOffset += baseHoles[j].size();
        upHoleOffset += baseHoles[j].size();
    }

    return result;
}



//expandConcaveHull 输入的concavehull, convex 相同，则输出的扩张得到的新曲线必定也相同，不存在像 convexHullBase计算凸包投影的方式那样出现上下边缘顶点数量不同的问题。
int SupportBase::projectBase(MyMesh& mesh, vector<QVector3D> bottomPoints, GeomTriangles& baseTriangles){
    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    bool enableHoles = m_baseConfig.enableHoles;

    if(bottomPoints.size()<3){
        return -1;
    }
    vector<QVector3D> projPoints, rangeBox, shadow, convex, concave;
    vector<int> convexIdx;

    for (auto&vert : mesh.all_vertices()) {
        Traits::Point p = mesh.point(vert);
        projPoints.push_back(QVector3D(p[0],p[1],0.0));
    }

    int result = boundingRectangle(projPoints, rangeBox); //取模型中的所有顶点集合，再取该集合的矩体，矩体内用点阵向模型做射线，射中模型的就是投影点
    if(result <0)
        return result;
    vector<QVector3D> pointsNoCollV;
    result = generateShadowPoints(rangeBox, m_modelPrjPts,pointsNoCollV); //pointsNoCollV 没有射中模型的点，m_modelPrjPts射中模型的点
    if(result < 0)
        return result;
    result = convexHull(m_modelPrjPts, convex, convexIdx); //计算投影点的凸包convex
    QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\projectBase1.obj";
    MeshCommonArg::writeClosePolygen(convex,pathTemp.toStdString());
    if(result < 0)
        return result;
    if(convex.size()==0)
        return -1;
    vector<pair<int,QVector3D>> concavehull;
    vector<QVector3D> concavehullCopy;
    ConcaveHull concaveHull(m_modelPrjPts);
    concaveHull.generateConcaveHull(m_modelPrjPts, convex, convexIdx, 0.00, concavehull);//计算投影区域的凹包concavehull
    for(auto& ele:concavehull)
    {
        concavehullCopy.push_back(ele.second);
    }
    QString pathTemp2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\concavehull1.obj";
    MeshCommonArg::writeClosePolygen(concavehullCopy,pathTemp2.toStdString());

    Polygon expand, upConcave;
    vector<vector<QVector3D>> baseHoles, upHoles;
    GeomTriangles tempGeo;

    //下底面凹包外扩
    result = concaveHull.expandConcaveHull(concavehull, convex, (offset+0.5), expand); //扩张 凹包
    if(expand.size()==0)
        return -1;
    QString pathTemp3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\expand1.obj";
    MeshCommonArg::writeClosePolygen(expand,pathTemp3.toStdString());
    std::vector<vector<QVector3D>> pointsNoCollVV;
    std::vector<vector<QVector3D>> projectHoleV;
    caculHoleProjectPoints(0,rangeBox, pointsNoCollV, pointsNoCollVV);//模型的中间镂空区域的点,这些点在模型的矩形底座范围内，但又不是投影区域，按照聚类存放在 pointsNoCollVV 中
    caculModelProjectHole(offset,  pointsNoCollVV,projectHoleV);//计算模型在底座投影时的中空区域收缩 offset 后得到的多条边缘projectHoleV


    concave = expand;

    if(enableHoles){
        generateBaseHoles(expand, bottomPoints,projectHoleV, baseHoles); //生成镂空多边形
    }
    std::copy(projectHoleV.begin(),projectHoleV.end(),std::back_inserter(baseHoles)); //中空区域本身也相当于镂空，把数据放入 baseHoles，后续按照镂空绘制
    //baseHoles.clear();
    //下底面三角面片
    result = makeBaseTriangles(concave, baseHoles, tempGeo);// baseHoles 允许是空的，，可有孔洞

    int idxOffset = 0;
    int bottomoffset = tempGeo.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    baseTriangles.vertices.insert(baseTriangles.vertices.end(), tempGeo.vertices.begin(), tempGeo.vertices.end());
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][2]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][0]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    float slotAngle = m_baseConfig.slotAngle;
    float rad = slotAngle / 180.0 *PI;
    float upoffset = abs(rad)< 1e-6?0:(height*(1/tan(rad)));
    result = concaveHull.expandConcaveHull(concavehull, convex, (upoffset+offset+0.5), upConcave); //expandConcaveHull 输入的concavehull, convex 相同，则输出的扩张得到的新曲线必定也相同，不存在像 convexHullBase计算凸包投影的方式那样出现上下边缘顶点数量不同的问题。
    QString pathTemp4 = "D:\\zyl\\modelData\\supportModelData\\outputData\\upConcave1.obj";
    MeshCommonArg::writeClosePolygen(upConcave,pathTemp4.toStdString());
    for (int i = 0; i < upConcave.size(); ++i) {
        upConcave[i].setZ(height);
    }

    idxOffset = baseTriangles.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    //上底面 面片
    for (auto&ver:upConcave) {
        baseTriangles.vertices.push_back(array<float,3>{ver.x(), ver.y(), ver.z()});
    }
    for (int i = 0; i < baseHoles.size(); ++i) {
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            baseTriangles.vertices.push_back(array<float,3>{baseHoles[i][j].x(), baseHoles[i][j].y(), height});
        }
    }
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][0]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][2]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    // 上下底面外边缘的侧向连接
    for(int i = 0; i < concave.size(); i++) {
        int index = (i+1) % (concave.size());
        baseTriangles.faces.push_back(array<int,3>{i, index + bottomoffset,i + bottomoffset});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{i, index, index + bottomoffset}); // 下下上
        baseTriangles.facecount++;
    }

    // 上下孔洞，这其中已经把中空区域当成了孔洞区域，中空区域侧边连接也在此完成
    int baseHoleOffset = concave.size();
    int upHoleOffset = bottomoffset + upConcave.size();
    for (int j = 0; j < baseHoles.size(); ++j) {
        for(int i = 0; i < baseHoles[j].size(); i++) {
            int bottom = i+baseHoleOffset;
            int up = i+upHoleOffset;
            int index = (i+1) % (baseHoles[j].size());
            baseTriangles.faces.push_back(array<int,3>{bottom,  index + upHoleOffset, up});//下上上
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int,3>{bottom, index + baseHoleOffset, index + upHoleOffset}); // 下下上
            baseTriangles.facecount++;
        }
        baseHoleOffset += baseHoles[j].size();
        upHoleOffset += baseHoles[j].size();
    }

    return result;
}
int SupportBase::projectBaseNew(vector<QVector3D>& bottomPoints,GeomTriangles& baseTriangles)
{
    Polygon downConvex;
    Polygon upConvex;
    Polygon convex;
    int res = projectBaseNoSlot(bottomPoints, baseTriangles,convex,downConvex,upConvex);//convex扩张生成了 downConvex，此处的 upConvex数值上等于downConvex
    if(res < 0)
        return res;
    Polygon  upOffsetConvex;
    //int res2 = generateUpBottomBoundaryForProjArea(convex, upOffsetConvex); //基于convex扩张比  downConvex 更大些范围，考虑到 slot倒角引起的扩张,这种扩张对于非凸包类型可能导致upOffsetConvex内点的个数远远多余 upConvex点的个数，这样后续构建slot倒角面片时会因为顶点数量严重匹配不了引起生成的slot形态变形严重
    //不用上述 generateUpBottomBoundaryForProjArea 方案，用等数量点的膨胀方式，这样得到的点虽然出现交叉，生成的slot 中会有少量交叉面片，但整体上还是相对均匀的
    //再就是可以改进方案，比如对 upConvex，downConvex 做均匀插值，插值密集些，然后在 generateUpBottomBoundaryForProjArea 中clipper库生成的 upOffsetConvex，对 upOffsetConvex 做相对均匀插值，让插值点数量等于 upConvex ，downConvex 的数量， 最后upConvex中去参考点找到 upOffsetConvex 中的最近点，以此重新调整 upOffsetConvex 中元素的摆放顺序使得按照upConvex中的对应点摆放，这样后续生成slot就能均匀

    float height = m_baseConfig.height;
    float slotAngle = m_baseConfig.slotAngle;
    if(slotAngle>=88.9f)
        return res;
    float rad = slotAngle / 180.0 *PI;
    float offsetDis = abs(rad)< 1e-6?0:(height*(1/tan(rad)));
    int res2 = ConcaveHull::expandPolyNoChangePSize(downConvex, offsetDis, upOffsetConvex);
    for (int i = 0; i < upOffsetConvex.size(); ++i) {
        upOffsetConvex[i].setZ(height);
    }

    if(res2 > 0)
    {
        addSlotComponent(upOffsetConvex,upConvex,downConvex, baseTriangles); //upOffsetConvex,upConvex,downConvex 都是逆时针顺序
    }
    return res;
}
int SupportBase::projectBase(vector<QVector3D>& bottomPoints, GeomTriangles& baseTriangles){
    float offset = m_baseConfig.offset;
    float height = m_baseConfig.height;
    float enableHoles = m_baseConfig.enableHoles;

    vector<QVector3D> convex, concave;
    vector<int> convexIdx;

    int result = convexHull(m_modelPrjPts, convex, convexIdx);//生成凸包
    if(result <0)
        return result;

    vector<pair<int,QVector3D>> concavehull;
    ConcaveHull concaveHull(m_modelPrjPts);
    concaveHull.generateConcaveHull(m_modelPrjPts, convex, convexIdx, 0.00, concavehull);//生成凹包

    Polygon expand, upConcave;
    vector<vector<QVector3D>> baseHoles, upHoles;
    GeomTriangles tempGeo;

    //下底面凹包外扩
    result = concaveHull.expandConcaveHull(concavehull, convex, offset+0.5, expand);
    concave = expand;
    if(enableHoles){
        std::vector<vector<QVector3D>> projectHoleV;
        generateBaseHoles(expand, bottomPoints,projectHoleV,baseHoles);
    }
    //下底面三角面片  // baseHoles 允许是空的，没有孔洞
    result = makeBaseTriangles(concave, baseHoles, tempGeo);

    int idxOffset = 0;
    int bottomoffset = tempGeo.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;
    baseTriangles.vertices.insert(baseTriangles.vertices.end(), tempGeo.vertices.begin(), tempGeo.vertices.end());
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][2]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][0]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    float slotAngle = m_baseConfig.slotAngle;
    float rad = slotAngle / 180.0 *PI;
    float upoffset = abs(rad)< 1e-6?0:(height*(1/tan(rad)));
    result = concaveHull.expandConcaveHull(concavehull, convex, upoffset+offset+0.5, upConcave);
    for (int i = 0; i < upConcave.size(); ++i) {
        upConcave[i].setZ(height);
    }

    idxOffset = baseTriangles.vertcount;
    baseTriangles.vertcount += tempGeo.vertcount;

    for (auto&ver:upConcave) {
        baseTriangles.vertices.push_back(array<float,3>{ver.x(), ver.y(), ver.z()});
    }
    for (int i = 0; i < baseHoles.size(); ++i) {
        for (int j = 0; j < baseHoles[i].size(); ++j) {
            baseTriangles.vertices.push_back(array<float,3>{baseHoles[i][j].x(), baseHoles[i][j].y(), height});
        }
    }
    for (int i = 0; i < tempGeo.facecount; ++i) {
        array<int,3> face = array<int,3>{tempGeo.faces[i][0]+idxOffset,tempGeo.faces[i][1]+idxOffset,tempGeo.faces[i][2]+idxOffset};
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(face);
    }

    // 上下边缘
    for(int i = 0; i < concave.size(); i++) {
        int index = (i+1) % (concave.size());
        baseTriangles.faces.push_back(array<int,3>{i, index + bottomoffset,i + bottomoffset});//下上上
        baseTriangles.facecount++;
        baseTriangles.faces.push_back(array<int,3>{i, index, index + bottomoffset}); // 下下上
        baseTriangles.facecount++;
    }

    // 上下孔洞
    int baseHoleOffset = concave.size();
    int upHoleOffset = bottomoffset + upConcave.size();
    for (int j = 0; j < baseHoles.size(); ++j) {
        for(int i = 0; i < baseHoles[j].size(); i++) {
            int bottom = i+baseHoleOffset;
            int up = i+upHoleOffset;
            int index = (i+1) % (baseHoles[j].size());
            baseTriangles.faces.push_back(array<int,3>{bottom,  index + upHoleOffset, up});//下上上
            baseTriangles.facecount++;
            baseTriangles.faces.push_back(array<int,3>{bottom, index + baseHoleOffset, index + upHoleOffset}); // 下下上
            baseTriangles.facecount++;
        }
        baseHoleOffset += baseHoles[j].size();
        upHoleOffset += baseHoles[j].size();
    }

    return result;
}


int SupportBase::makeBaseTriangles(Polygon& polygon, vector<vector<QVector3D>>& baseHoles, GeomTriangles& baseTriangles){
    int result = 0;
    vector<QVector3D> qtvert(polygon.begin(), polygon.end());
    for (size_t i = 0; i < baseHoles.size(); i++)
    {
        qtvert.insert(qtvert.end(), baseHoles[i].begin(), baseHoles[i].end());
    }
    vector<CDT_ST::V2d<double>> vertices = convertToV2d(qtvert);
    baseTriangles.vertcount = vertices.size(); //底座定点添加
    for (int i = 0; i < baseTriangles.vertcount; ++i) {
        baseTriangles.vertices.push_back(array<float,3>{(float)vertices[i].x, (float)vertices[i].y, qtvert[i].z()});
    }

    CDT_ST::EdgeVec edges;
    int count = polygon.size(); // 边缘点数量
    // 底筏边界边
    for (int i = 0; i < count - 1; i++)
    {
        CDT_ST::Edge e = CDT_ST::Edge(i, i + 1);
        edges.push_back(e);
    }
    edges.push_back(CDT_ST::Edge(0, count - 1));

    // 孔洞边
    for (int cnt = 0; cnt < baseHoles.size(); cnt++)
    {
        int num = baseHoles[cnt].size();
        for (int i = 0, j = num - 1; i < num;j = i++) {
            edges.push_back(CDT_ST::Edge(j + count, i + count));
        }
        count += num;
    }
    /* // test check
    for (auto& ele : edges)
    {
        std::array<float, 3> v1 = baseTriangles.vertices[ele.v1()];
        std::array<float, 3> v2 = baseTriangles.vertices[ele.v2()];
        QVector3D q1(v1[0], v1[1], v1[2]);
        QVector3D q2(v2[0], v2[1], v2[2]);
        float disTemp = Math3DHelper::distance(q1,q2);
        if (disTemp < 1e-5)
        {
            disTemp = disTemp;
        }
    }
    */

    CDT_ST::Triangulation<double> cdt;
//    CDT::RemoveDuplicates(vertices);
    cdt.insertVertices(vertices);
//    cdt.eraseSuperTriangle();
    cdt.insertEdges(edges); //外围边缘边，内部孔洞边加入 cdt
    cdt.eraseOuterTrianglesAndHoles();

    CDT_ST::TriangleVec triangles = cdt.triangles;
    baseTriangles.facecount = triangles.size();
    for (int i = 0; i < baseTriangles.facecount; ++i) {
        CDT_ST::VerticesArr3 verts = triangles[i].vertices;
        baseTriangles.faces.push_back(array<int,3>{(int)verts.at(0),(int)verts.at(1),(int)verts.at(2)});
    }

    return result;
}
//生成凸包
int SupportBase::convexHull(vector<QVector3D> points, Polygon& polygon) {
    if(points.size()<3){
        return -1;
    }
    int key = 0;
    QVector3D original_point = points[key];
    for (int i = 1; i < points.size(); i++) {//定位横纵坐标都最小的点
        QVector3D compare_point = points[i];
        if ((compare_point.y() - original_point.y()) < 1e-6 ||
            (std::abs(compare_point.y() - original_point.y()) < 1e-6 && (compare_point.x() - original_point.x()) < 1e-6)) {
            original_point = compare_point;
            key = i;
        }
    }
    swap(points[key], points[0]);
    //根据极角排序
    sort(points.begin() + 1, points.end(), [original_point](QVector3D& p1, QVector3D& p2) {
        QVector3D vec1 = p1 - original_point;
        QVector3D vec2 = p2 - original_point;
        double cross = crossproduct(vec1.normalized(), vec2.normalized());
        if (cross > 1e-6) { //  叉积大于0 则p2在p1逆时针方向，为左旋; p1排在p2的前面
            return true;
        }
        else if (std::abs(cross) < 1e-6) {// 叉积=0， 则两点在同一条线上，取距离较短的，小于是true,大于是false
            if (vec1.length() < vec2.length())
                return true;
        }
        return false;
        });

    polygon.push_back(points[0]);
    polygon.push_back(points[1]);

    for (int i = 2; i < points.size(); i++) {
        int len = polygon.size();
        QVector3D vec1 = polygon[len - 1] - polygon[len - 2];
        QVector3D vec2 = points[i] - polygon[len - 2];
        while (crossproduct(vec1.normalized(), vec2.normalized()) <= 1e-6) { // Vector(polygon[len - 2], points[i])  在 Vector(polygon[len - 2], polygon[len - 1])的右边
            polygon.pop_back();
            len = polygon.size();
            if (len < 2)
                break;
            vec1 = polygon[len - 1] - polygon[len - 2];
            vec2 = points[i] - polygon[len - 2];
        }
        polygon.push_back(points[i]);
    }

    return 1;
}

int SupportBase::convexHull(vector<QVector3D> points, Polygon& polygon, vector<int>& indices) {
    polygon.clear();
    indices.clear();
    if(points.size()<3){
        return -1;
    }
    int key = 0;
    QVector3D original_point = points[key];
    for (int i = 1; i < points.size(); i++) {//定位横纵坐标都最小的点
        QVector3D compare_point = points[i];
        if ((compare_point.y() - original_point.y()) < 1e-6) {
            original_point = compare_point;
            key = i;
        }
    }
    swap(points[key], points[0]);
    //根据极角排序
    sort(points.begin() + 1, points.end(), [original_point](QVector3D& p1, QVector3D& p2) {
        QVector3D vec1 = p1 - original_point;
        QVector3D vec2 = p2 - original_point;
        float cross = crossproduct(vec1.normalized(), vec2.normalized());
        if (cross > 1e-6) { //  叉积大于0 则p2在p1逆时针方向，为左旋; p1排在p2的前面
            return true;
        }
        else if (std::abs(cross) < 1e-6) {// 叉积=0， 则两点在同一条线上，取距离较短的，小于是true,大于是false
            if (original_point.distanceToPoint(p1) < original_point.distanceToPoint(p2))
                return true;
        }
        return false;
    });

    polygon.push_back(points[0]);
    polygon.push_back(points[1]);
    indices.push_back(0);
    indices.push_back(1);

    for (int i = 2; i < points.size(); i++) {
        int len = polygon.size();
        QVector3D vec1 = polygon[len - 1] - polygon[len - 2];
        QVector3D vec2 = points[i] - polygon[len - 2];
        while (crossproduct(vec1.normalized(), vec2.normalized()) <= 1e-6) { // Vector(res[len - 2], pointList[i])  在 Vector(res[len - 2], res[len - 1])的右边
            polygon.pop_back();
            indices.pop_back();
            len = polygon.size();
            if (len < 2)
                break;
            vec1 = polygon[len - 1] - polygon[len - 2];
            vec2 = points[i] - polygon[len - 2];
        }
        polygon.push_back(points[i]);
        indices.push_back(i);
    }

    return 1;
}

int SupportBase::minAreaBoundingRectangle(vector<QVector3D> points, Polygon& polygon)
{
    if(points.size()<3){
        return -1;
    }
    vector<pair<double, Polygon>> boundRec;
    Polygon boundary;
    //vector<int> boundIndx;
    int result = SupportBase::convexHull(points, boundary);
    if(result != 1){
        return result;
    }

    for (int i = 0; i < boundary.size() - 1; i++)
    {
        QVector3D p1 = boundary[i + 1] - boundary[i];

        //最上顶点
        QVector3D up = boundary[i];
        double uparea = DBL_MIN;
        for (int j = 0; j < boundary.size() - 1; j++)
        {
            QVector3D p2 = boundary[j] - boundary[i];
            double areaj = abs(p1.x() * p2.y() - p2.x() * p1.y());
            if (uparea < areaj)
            {
                up = boundary[j];
                uparea = areaj;
            }
        }

        //最右边顶点
        QVector3D right = boundary[i + 1];
        double rightshadow = DBL_MIN;
        for (int j = 0; j < boundary.size() - 1; j++)
        {
            QVector3D p3 = boundary[j] - boundary[i];
            double dot = (p1.x() * p3.x() + p1.y() * p3.y()) / p1.length();
            if (rightshadow < dot)
            {
                right = boundary[j];
                rightshadow = dot;
            }
        }

        //最左边顶点
        QVector3D left = boundary[i];
        double leftshadow = DBL_MIN;
        QVector3D p1Inv = boundary[i] - boundary[i + 1];
        for (int j = 0; j < boundary.size() - 1; j++)
        {
            QVector3D p4 = boundary[j] - boundary[i + 1];
            double dot = (p1Inv.x() * p4.x() + p1Inv.y() * p4.y()) / p1Inv.length();
            if (leftshadow < dot)
            {
                left = boundary[j];
                leftshadow = dot;
            }
        }

        double dis = p1.length();
        QVector3D Rvec = right - boundary[i];
        double R = (Rvec.x() * p1.x() + Rvec.y() * p1.y()) / dis;
        QVector3D Lvec = left - boundary[i + 1];
        double L = (Lvec.x() * p1Inv.x() + Lvec.y() * p1Inv.y()) / dis;
        double length = R + L - dis;

        QVector3D upvec = up - boundary[i];
        double height = (upvec.x() * p1.y() - upvec.y() * p1.x()) / dis;

        double rec_area = length * height;
        Polygon rec;
        QVector3D right_down = boundary[i] + p1 / dis * R;
        QVector3D left_down = boundary[i + 1] + p1Inv / dis * L;

        double upshadowlen = (upvec.x() * p1.x() + upvec.y() * p1.y()) / dis;
        QVector3D upshadow = (p1 / dis) * upshadowlen;
        QVector3D heightVec = upvec - upshadow;
        QVector3D right_up = right_down + (heightVec / heightVec.length()) * height;
        QVector3D left_up = left_down + (heightVec / heightVec.length()) * height;

        rec.push_back(left_down);
        rec.push_back(right_down);
        rec.push_back(right_up);
        rec.push_back(left_up);

        pair<double, Polygon> m_rec(rec_area, rec);
        boundRec.push_back(m_rec);

    }

    sort(boundRec.begin(), boundRec.end(), [](const pair<double, Polygon> a, const pair<double, Polygon> b) {
        return a.first < b.first;
        });
    polygon = boundRec[0].second;
    return 1;
}
// polygon 比如投影区域凹包，这个polygon 区域内存存在 bottomPoints投影点，存在中空区域projectHoleV，根据上述条件生成 镂空baseHoles
int SupportBase::generateBaseHoles(Polygon& polygon, vector<QVector3D>& bottomPoints,std::vector<vector<QVector3D>>& projectHoleV, vector<vector<QVector3D>>& baseHoles){
    int edgeNum = m_baseHoleConfig.holeEdgeNum;
    float radius = m_baseHoleConfig.holeRadius;//镂空半径
    vector<QVector3D> centers;
    int result = generateHoleCenters(polygon, bottomPoints, centers); //初步生成各个镂空的中心位置，后续过滤中心位置落在中空区域内的点
    if(result <0)
        return result;

    std::vector<vector<QVector3D>> projectHoleVExpand;
    for(auto& contour:projectHoleV)
    {
        std::vector<QVector3D> polyOffset;
        expandPolygen(contour,2*radius,polyOffset);
        projectHoleVExpand.push_back(std::move(polyOffset));
    }


    vector<QVector3D> centersFilter;
    filterBottomPoint(centers,projectHoleVExpand,centersFilter); //centers 中落在中空区域内的点过滤掉

    vector<QVector3D> bounding;


    for (size_t i = 0; i < centersFilter.size(); i++) //根据剩下的合法镂空的中心点，生成镂空在xoy平面上的多边形
    {   bounding.clear();
        generateHoleBounding(centersFilter[i],radius, edgeNum, bounding);
        baseHoles.push_back(bounding);
    }

    return 1;
}
int SupportBase::makePointPairsNew(vector<QVector3D> points, double limit, Pair& pointPairs)
{
    std::vector<std::vector<std::pair<uint32_t, Scalar>>> pointIndexToAroundpVec;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(auto& p:points) //faceToTipsMapIn 绘制区域的点
    {
        KdTree::Point kdp;
        kdp.x = p[0];
        kdp.y = p[1];
        kdp.z = p[2];
        pointCloud.pts.push_back(std::move(kdp));
    }
    kdtree.buildIndex(pointCloud);

    Vector centerP;
    for(int t=0;t<pointCloud.pts.size();t++)
    {
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float anchorDistanceTemp = 20.f; //20.f   group生长允许的最大距离
        float rSq = anchorDistanceTemp*anchorDistanceTemp;
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        pointIndexToAroundpVec.emplace_back(indexDistances);
    }
    std::vector<bool> selectFlagVec(pointCloud.pts.size(),false);
    std::vector<int> isolatedPointV;
    for(int t=0;t<pointCloud.pts.size();t++)
    {
        if(selectFlagVec[t])
            continue;
        int seedPointIndex = t;
        selectFlagVec[seedPointIndex] = true;
        std::vector<int> pIndexGroup;
        pIndexGroup.push_back(seedPointIndex);
        while(true)
        {
            float minDis = std::numeric_limits<float>::max();
            int findAroundPIndexRes = -1;
            int findStartIndex = -1;
            for(auto groupEleIndex:pIndexGroup)
            {
                std::vector<std::pair<uint32_t, Scalar>>& aroundVec = pointIndexToAroundpVec[groupEleIndex];
                for(auto& aroundPEle:aroundVec)
                {
                    if(aroundPEle.first == groupEleIndex)
                        continue;
                    if(selectFlagVec[aroundPEle.first])
                        continue;
                    if(aroundPEle.second >= minDis)
                        break;
                    findAroundPIndexRes = aroundPEle.first;
                    findStartIndex = groupEleIndex; //group中的groupEleIndex 点，去链接 findAroundPIndexRes点，完成一次探测，循环遍历完后则找到一个group的最小距离生长情景
                }
            }
            if(findAroundPIndexRes < 0)//向外生长没有找到可链接的情景，说明当前group 生长结束，可以去取新种子，计算新的group
            {
                break;
            }
            else
            {
                selectFlagVec[findAroundPIndexRes] = true;
                pIndexGroup.push_back(findAroundPIndexRes);
                pair<QVector3D, QVector3D> ptpair(points[findStartIndex], points[findAroundPIndexRes]);
                pointPairs.push_back(ptpair);
            }
        }
        if(pIndexGroup.size() <2) //pIndexGroup 只有单独的一个点，这个点就是那个种子点，那么还是需要进行链接到底阀上的，否则会出现孤立的点
        {
            isolatedPointV.push_back(t);
        }

    }
    //处理孤立点的链接
    for(auto& pIndex:isolatedPointV) //找100.f 距离范围内最近的点，这如果还不能链接成功，那就剔除这种点
    {
        std::cout <<"zyl for(auto& pIndex:isolatedPointV pIndex== "<<pIndex<<std::endl;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        centerP[0] =pointCloud.pts[pIndex].x;
        centerP[1] = pointCloud.pts[pIndex].y;
        centerP[2] = pointCloud.pts[pIndex].z;
        float anchorDistanceTemp = 100.f; //group生长允许的最大距离
        float rSq = anchorDistanceTemp*anchorDistanceTemp;
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        if(indexDistances.size() > 1)
        {
            std::pair<uint32_t, Scalar>& desP = indexDistances[1];
            pair<QVector3D, QVector3D> ptpair(points[pIndex], points[desP.first]);
            pointPairs.push_back(ptpair);
        }
    }


    return 0;
}
int SupportBase::makePointPairs(vector<QVector3D> points, double limit, Pair& pointPairs) {
    sort(points.begin(), points.end(), [](QVector3D p1, QVector3D p2){
        if(p1.x() - p2.x() < 1e-6||(abs(p1.x() - p2.x()) < 1e-6 && (p1.y() - p2.y()) < 1e-6)){
            return false;
        }
        return true;
    });
    QVector3D start_point = points[0];
    int startPointIndex = 0;
    pointPairs.clear();
    while (points.size()>0) {
        double dist = DBL_MAX;
        //swap(start_point, points[points.size()-1]);
        swap(points[startPointIndex], points[points.size()-1]);
        points.pop_back();
        if(points.size()<=0){
            break;
        }
        QVector3D next_point = points[0];
        int nextIndexTemp = 0;
        for (int i = 0; i < points.size(); ++i) {
            double len = start_point.distanceToPoint(points[i]);
            if(len<dist){
                dist = len;
                next_point = points[i];
                nextIndexTemp = i;
            }
        }
        pair<QVector3D, QVector3D> ptpair(start_point, next_point);
        pointPairs.push_back(ptpair);
        start_point = next_point;
        startPointIndex = nextIndexTemp;
    }

    return 1;
}
//得到的矩形是相对于模型严格包裹的矩形稍微放大一点的矩形，这样后续做射线求交时可以把外围没有射中的点轻松过滤掉
int SupportBase::boundingRectangle(vector<QVector3D>& points, Polygon& polygon){
    Polygon boundary;
    int result = convexHull(points, boundary);
    if(result <0)
        return result;
    double left = boundary[0].x();
    double right = boundary[0].x();
    double down = boundary[0].y();
    double up = boundary[0].y();

    for (size_t i = 1; i < boundary.size(); i++)
    {
        double x = boundary[i].x();
        double y = boundary[i].y();
        left = min(left,x);
        right = max(right,x);
        down = min(down, y);
        up = max(up,y);
    }
    float  dis = 0.1f; //以前是  10.f
    left -= dis; //用于后期用外围矩形的四个顶点判断去除外围不在投影区域的点集
    down -= dis;
    right += dis;
    up += dis;
    polygon.push_back(QVector3D(left, down, 0));
    polygon.push_back(QVector3D(right, down, 0));
    polygon.push_back(QVector3D(right, up, 0));
    polygon.push_back(QVector3D(left, up, 0));

    return result;
}

int SupportBase::generateHoleCenters(Polygon& polygon, vector<QVector3D> bottomPoints, vector<QVector3D>& centers){
    float radius = m_baseHoleConfig.holeRadius;
    float interval = m_baseHoleConfig.holeInterval + 2*radius;
    vector<QVector3D> boundingRect;
    int result = boundingRectangle(polygon, boundingRect);
    if(result<0)
        return result;
    vector<QVector3D> sets = bottomPoints;
    bottomPoints.insert(bottomPoints.end(),polygon.begin(),polygon.end());
    QVector3D candidate = boundingRect[0];
    while (candidate.x()<=boundingRect[2].x()) {
        while (candidate.y()<=boundingRect[2].y()) {
            if(inPolygon(polygon, candidate) &&
                !coverPoint(bottomPoints, candidate, radius) &&
                !intersectEdge(polygon, candidate, radius+0.5)){
                centers.push_back(candidate); //boundingRect矩形区域内采样的点candidate，candidate落在 polygon范围内，且candidate半径附近范围内没有bottomPoints点，且 与polygon 无相交，那么这样的采样点可以作为镂空中心点
            }
            candidate.setY(candidate.y()+interval);
        }
        candidate.setX(candidate.x()+interval);
        candidate.setY(boundingRect[0].y());
    }

    return 1;
}

int SupportBase::generateHoleBounding(QVector3D center,float radius, int edgeNum, vector<QVector3D>& bounding){
    double angle = 2 * PI / edgeNum;
    bounding.clear();
    for (int i = 0; i < edgeNum; ++i) {
        QVector3D rotated = center + QVector3D(radius * sin(angle * i), radius * cos(angle * i), 0);
        bounding.push_back(rotated);
    }
    return 1;
}
//生成上下相等边缘，和外围圈时使用相同的 generateUpBottomBoundaryForConvexHullBase，这样上下边缘的顶点数量才会一样多。
//最好是通过clipper库重写一个等数量顶点的扩张函数，这样也可以应付多条polygon内外线圈的情景。
int SupportBase::generateUpBottomBoundaryForConvexHullBase(Polygon &polygon, double offsetDis, Polygon& output)
{
    int result = 1;
    // int result = expandPolygon(polygon, offset+0.1, upBoundary);
     result = offset_contours(polygon,offsetDis, output); //数量会改变的膨胀，虽然程序能兼容数量改变，不会崩溃，但上下边缘的顶点序号可能因为数量不一致而发生错乱，进而引起连接的面片整体形状看着不规则。

    //result = ConcaveHull::expandPolyNoChangePSize(polygon, offsetDis, output); //数量不变的膨胀

    /*
    std::vector<std::vector<QVector3D>> paths;
    std::vector<std::vector<QVector3D>> expendPaths;
    paths.push_back(polygon);
    expendPaths = ConcaveHull::OffsetWithSameVertexCount(paths, offset + m_baseConfig.offset + 0.1);
    upBoundary = expendPaths[0];
*/
    return result;
}
int SupportBase::generateUpBottomBoundaryForProjArea(Polygon &polygon, double offsetDis, Polygon& output)
{
    int result = 1;
    // int result = expandPolygon(polygon, offset+0.1, upBoundary);
    result = offset_contours(polygon,offsetDis, output);
    return result;
}
int SupportBase::generateUpBottomBoundaryForRectangleBase(Polygon &polygon, double offsetDis, Polygon& output)
{

    // int result = expandPolygon(polygon, offset+0.1, upBoundary);
    int result = offset_contours(polygon, offsetDis, output); //数量会改变的膨胀，虽然程序能兼容数量改变，不会崩溃，但上下边缘的顶点序号可能因为数量不一致而发生错乱，进而引起连接的面片整体形状看着不规则。
    return result;
}

int SupportBase::generateUpBottomBoundaryForRectangleBase(Polygon& polygon, Polygon& upBoundary){
    float height = m_baseConfig.height;
    float slotAngle = m_baseConfig.slotAngle;
    float rad = slotAngle / 180.0 *PI;

    float offset = abs(rad)< 1e-6?0:(height*(1/tan(rad)));
    if(offset < 0.1)
        return -1;
    //int result = offset_contours(polygon, offset + m_baseConfig.offset + 0.1, upBoundary); //数量会改变的膨胀，虽然程序能兼容数量改变，不会崩溃，但上下边缘的顶点序号可能因为数量不一致而发生错乱，进而引起连接的面片整体形状看着不规则。
    int result = generateUpBottomBoundaryForRectangleBase(polygon, offset + m_baseConfig.offset + 0.1, upBoundary);
    for (int i = 0; i < upBoundary.size(); ++i) {
        upBoundary[i].setZ(height);
    }
    return result;
}
int SupportBase::generateUpBottomBoundaryForConvexHullBase(Polygon& polygon, Polygon& upBoundary){
    float height = m_baseConfig.height;
    float slotAngle = m_baseConfig.slotAngle;
    float rad = slotAngle / 180.0 *PI;

    float offset = abs(rad)< 1e-6?0:(height*(1/tan(rad)));
    if(offset < 0.1)
        return -1;
    int result = generateUpBottomBoundaryForConvexHullBase(polygon, offset + m_baseConfig.offset + 0.1, upBoundary);
    for (int i = 0; i < upBoundary.size(); ++i) {
        upBoundary[i].setZ(height);
    }
    return result;
}
int SupportBase::generateUpBottomBoundaryForProjArea(Polygon& polygon, Polygon& upBoundary){
    float height = m_baseConfig.height;
    float slotAngle = m_baseConfig.slotAngle;
    float rad = slotAngle / 180.0 *PI;

    float offset = abs(rad)< 1e-6?0:(height*(1/tan(rad)));
    if(offset < 0.1)
        return -1;
    int result = generateUpBottomBoundaryForProjArea(polygon, offset + m_baseConfig.offset + 0.1, upBoundary);
    for (int i = 0; i < upBoundary.size(); ++i) {
        upBoundary[i].setZ(height);
    }
    return result;
}

int SupportBase::expandPolygon(Polygon polygon, float offset, Polygon& expandPoly){
    //float offset = m_baseConfig.offset;
    int num = polygon.size();
    QVector3D vec1,vec2;
    for (int i = 0; i < num; i++) {
        if (i == 0) {
            vec1 = polygon[num - 1] - polygon[i];
            vec2 = polygon[i + 1] - polygon[i];
        }
        else if (i == num - 1) {
            vec1 = polygon[i - 1] - polygon[i];
            vec2 = polygon[0] - polygon[i];
        }
        else
        {
            vec1 = polygon[i - 1] - polygon[i];
            vec2 = polygon[i + 1] - polygon[i];
        }

        double cross = crossproduct(vec1.normalized(), vec2.normalized());
        QVector3D expandPoint, dir;
        bool checkDirect;
        if (cross == 0){
            dir = QVector3D(vec1.y(),-vec1.x(),vec1.z());
            dir.normalize();
            expandPoint = polygon[i] + offset * dir;
            checkDirect = inPolygon(polygon,expandPoint);
            if(offset<0){
                checkDirect = !checkDirect;
            }
            if(checkDirect){
                expandPoint = polygon[i] - offset * dir;
            }
        }else{
            dir = vec1.normalized() + vec2.normalized();
            float length = offset / abs(cross);
            expandPoint = polygon[i] + length * dir;
            checkDirect = inPolygon(polygon,expandPoint);
            if(offset<0){
                checkDirect = !checkDirect;
            }
            if(checkDirect){
                expandPoint = polygon[i] - length * dir;
            }
        }
        expandPoly.push_back(expandPoint);
    }
    return 1;
}

int SupportBase::generateShadowPoints(vector<QVector3D> rangeBox, vector<QVector3D>& points,vector<QVector3D>& pointsNoCollV){
    if(m_collisionCheckHelpler == nullptr){
        return -1;
    }
    Traits::Point dir(0,0,1);
    float step =  m_step; //0.50;  //步长，那么投影到xoy平面上的投影区域的厚度如果比这个薄则可能会产生错误。
    vector<Traits::Point> rangePointVec;
    Math3DHelper::getRangePointVec(rangeBox, dir, step, rangePointVec); //竖直向下的方向做投影射线
    for (auto&ray : rangePointVec) { //rangePointVec 中的 0序号的点是左下角，
        if(m_collisionCheckHelpler->checkRayCollision(ray, dir)){
            points.push_back(QVector3D(ray[0],ray[1],ray[2]));
        }
        else
        {
            pointsNoCollV.emplace_back(ray[0],ray[1],ray[2]); //0 号点会落在空白区域的最外层
        }
    }
    return 1;
}

int SupportBase::removeAcutePoints(Polygon &polygon){
    int num = polygon.size();
    QVector3D vec1,vec2;
    int i = 0;
    while(i < num) {
        if (i == 0) {
            vec1 = polygon[num - 1] - polygon[i];
            vec2 = polygon[i + 1] - polygon[i];
        }
        else if (i == num - 1) {
            vec1 = polygon[i - 1] - polygon[i];
            vec2 = polygon[0] - polygon[i];
        }
        else
        {
            vec1 = polygon[i - 1] - polygon[i];
            vec2 = polygon[i + 1] - polygon[i];
        }
        float dot = QVector3D::dotProduct(vec1, vec2);
        if(dot > 0){
            QVector3D dir1, dir2;
            dir1 = QVector3D(vec1.y(),-vec1.x(),vec1.z());
            dir2 = QVector3D(vec2.y(),-vec2.x(),vec2.z());
            QVector3D newpt1 = polygon[i] + vec1.normalized()*1;
            QVector3D newpt2 = polygon[i] + vec2.normalized()*1;
            polygon.insert(polygon.begin() + i, newpt1);
            polygon[i+1] = newpt2;
            num++;
            i++;
        }
        i++;
    }
    return 1;
}


int SupportBase::offset_contours(Polygon &polygon, double offsetDis, Polygon& output)
{
    constexpr float kScale = 1.0e6f;
    TreeSupportLib_ClipperLib::Path input_path;
    std::for_each(polygon.cbegin(), polygon.cend(), [&](const QVector3D &vertex) {
        input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale),
                                                                 static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
    });

    TreeSupportLib_ClipperLib::Paths paths;
    TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
    clipperOffset.AddPath(input_path, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon);
    clipperOffset.Execute(paths, offsetDis * kScale);
    //TreeSupportLib_ClipperLib::SimplifyPolygons(paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);//这行代码之前为何注释？？？ 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative //调试 abcdeff.stl 模型发现注释不注释这行代码对底阀生成CDT崩溃在添加边时的异常没有任何帮助

    for(auto path:paths)
    {
        for (auto p : path) {
          output.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
        }

    }
    return 1;
}


}
