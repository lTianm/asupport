#ifndef TREESUPPORTLIB_H
#define TREESUPPORTLIB_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include "Utils/clipper.hpp"
#include <QList>
#include "Utils/Bvh/BvhInterface.h"
#include <unordered_set>
#include <QMatrix4x4>
#include "Utils/kdTree/KdTree.h"

using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

class TreeMy;
enum TextureIndex{
    SUPPORT_FACE_INDEX = 1,    //悬垂面
    MAX_DEGREE_DOWN_INDEX = 2, //朝下，但是倾斜很大，不符合悬垂面角度范围的面片
    UP_FACE_INDEX = 3,  //朝上的面片
    GROUP_NUM_INIT = 6,
    VISIT_FLAG = 7,
    GROUP_NUM_RELEATION_INIT = 100


};
enum SupportTipAttr
{
    SUPPORT_FACE_POINT = 1,
    LOWEST_FACE_POINT = 2,
    LOWEST_LINE_POINT = 3,
    LOWEST_VERT_POINT = 4

};
enum CreateTreeFailCode
{
    CREATETREE_SUC = 0,
    CREATEVT_UPLINK_COLL_ISINSEGMENT = 1,
    CREATEVT_TRUNCK_COLL_ISINSEGMENT = 2,
    CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK = 3,
    CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK = 6,

    CREATEVT_OTHER_FAILERROR = 4,
    CREATEVT_SUC = 5
};

class ItrCmp
{
    // FLT_MIN
public:

    bool operator()( const std::vector<std::vector<OpenMesh::FaceHandle>>::iterator& v0,const  std::vector<std::vector<OpenMesh::FaceHandle>>::iterator& v1 ) const
    {
        int dis = v0-v1;
        if(dis>0)
            return true;
        return false;
    }

};

typedef struct _DrawTreePara
{

    int port ;
    float supportStickUpCircleR ;
    float supportStickDownCircleR ;
    float upEmbedWidthInDepth ; //上方嵌入体的顶部的宽度
    float upEmbedDistanceInPart ; //上方嵌入体的顶部的插入深度
    float upLinkLength ; //绘制中使用支撑点到uplink的底部点的距离即可
    float downEmbedWidthInDepth ;
    float downEmbedDistanceInPart ;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInDepth + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    float supportUpLinkUpCircleR ;
    float supportUpLinkUpCircleRFromSet ;
    float supportUpLinkDownCircleR  ; //此处数值衔接stick 的上方宽度，需要修改
    float supportDownLinkUpCircleR ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    float supportDownLinkLen ;

    float supportDownLinkDownCircleR  ;
    float supportDownLinkDownCircleRFromSet ;
    float trunckUpCircleR ;
    float trunckDowmCircleR ;
    float treeDowmBaseCircleR ;
    float bottomBaseSlotAngle ;
    float bottomBaseHeight ;
    float bottomBaseUpR ;

    bool  isUpLinkBallContact ;
    bool  isDownLinkBallContact ;

    float upEmbedBallDiameter ;
    float downEmbedBallDiameter ;
//后面需要删除以下字段
    float trunckLen;
    float minLen;
    float stickMinLen ;
    float stickLenTemp;
    float botMinLen ;
    float botLenTemp ;
}DrawTreePara;

class SupportTip
{
public:
    OpenMesh::Vec3d point;
    OpenMesh::Vec3d normnal;
    SupportTipAttr attr;
};
class SupportTipWithRelation
{
public:
    OpenMesh::Vec3d point;
    SupportTipAttr atrr;
    //union BeyondEle{
    OpenMesh::VertexHandle lowestVertH;
    int lowestLineGroupIndex;
    std::vector<std::vector<OpenMesh::FaceHandle>>::iterator lowestFaceAreaItr;
    std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportAreaItr;
   // } beyondEle;

};
typedef struct _VertLineFaceRelation
{
    std::map<OpenMesh::VertexHandle,int > lowestVertToLowestLineMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToLowestFaceMap;
    std::map<int,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestLineToLowestFaceMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToSupportFaceMap; //一个局部最低点周围可以相邻很多悬垂面区域
    std::map<int,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestLineToSupportFaceMap;
    std::map<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator>,ItrCmp > lowestFaceToSupportFaceMap;

} VertLineFaceRelation;

class SupportTipHashCal
{
public:
    size_t operator()(const SupportTip& v) const
    {
        return 1;
    }
};
class SupportTipComparator
{
public:
    static void updateDistance(float distance) {
        _distance = distance;
    }
    bool operator()(const SupportTip& ele1,const SupportTip& ele2) const
    {
         return Math3DHelper::distance( ele1.point ,ele2.point) < _distance; //距离小于 _distance则认为是相等
    }
private:
    static float _distance; //此处没有去设置静态初值，导致set没法编译时匹配到操作重载函数，报错信息与实际错误不符。
};
class SupportRelationTipHashCal
{
public:
    size_t operator()(const SupportTipWithRelation& v) const
    {
         return 1;
    }
};
class SupportTipComparatorWithRelation
{
public:

    static void updateDistance(float distance) {
         _distance = distance;
    }
    static void updateSpaceRelation(VertLineFaceRelation& relationTemp) {
         relation = relationTemp;
    }
    bool operator()(const SupportTipWithRelation& ele1,const SupportTipWithRelation& ele2) const
    {

         if(Math3DHelper::distance( ele1.point ,ele2.point) > _distance) //挨着很远，不用进行过滤，直接插入set
             return false;
         else //挨着近，判断是否过滤，过滤返回true
         {
             const SupportTipWithRelation& eleLower = (ele1.atrr > ele2.atrr)?ele2:ele1;
             const SupportTipWithRelation& eleHigher = (ele1.atrr > ele2.atrr)?ele1:ele2;
            // SupportTipWithRelation eleLower;
           //  SupportTipWithRelation eleHigher;

             if(eleLower.atrr == eleHigher.atrr)
             {
                 if(eleLower.atrr == LOWEST_VERT_POINT)
                 {
                     if(eleLower.lowestVertH == eleHigher.lowestVertH) //来自同一个局部最低点周围的点，所以需要过滤
                     {
                         return true;
                     }
                 }
                 else if(eleLower.atrr == LOWEST_LINE_POINT)
                 {
                     if(eleLower.lowestLineGroupIndex == eleHigher.lowestLineGroupIndex)
                     {
                         return true;
                     }
                 }
                 else if(eleLower.atrr == LOWEST_FACE_POINT)
                 {
                     if(eleLower.lowestFaceAreaItr == eleHigher.lowestFaceAreaItr)
                     {
                         return true;
                     }
                 }
                 else if(eleLower.atrr == SUPPORT_FACE_POINT)
                 {
                     if(eleLower.supportAreaItr == eleHigher.supportAreaItr)
                     {
                         return true;
                     }
                 }
             }

             else
             {
                 if(eleHigher.atrr==LOWEST_VERT_POINT)
                 {
                     if(eleLower.atrr==LOWEST_LINE_POINT)
                     {
                         if(relation.lowestVertToLowestLineMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestLineMap.end())
                         {
                             if(relation.lowestVertToLowestLineMap[eleHigher.lowestVertH]==eleLower.lowestLineGroupIndex)
                                 return true;
                         }
                     }
                     else if(eleLower.atrr==LOWEST_FACE_POINT)
                     {
                         if(relation.lowestVertToLowestFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceMap.end())
                         {
                             auto& setTemp = relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH];
                             auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                             if(res != setTemp.end())
                                 return true;
                         }
                     }
                     else if(eleLower.atrr==SUPPORT_FACE_POINT)
                     {
                         if(relation.lowestVertToSupportFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceMap.end())
                         {
                             auto& setTemp = relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH];
                             auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                             if(res != setTemp.end())
                                 return true;
                         }
                     }
                 }
                 else if(eleHigher.atrr==LOWEST_LINE_POINT)
                 {
                     if(eleLower.atrr==LOWEST_FACE_POINT)
                     {
                         if(relation.lowestLineToLowestFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToLowestFaceMap.end())
                         {
                             auto& setTemp = relation.lowestLineToLowestFaceMap[eleHigher.lowestLineGroupIndex];
                             auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                             if(res!= setTemp.end())
                                 return true;
                         }
                     }
                     else if(eleLower.atrr==SUPPORT_FACE_POINT)
                     {
                         if(relation.lowestLineToSupportFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToSupportFaceMap.end())
                         {
                             auto& setTemp = relation.lowestLineToSupportFaceMap[eleHigher.lowestLineGroupIndex];
                             auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                             if(res != setTemp.end())
                                 return true;
                         }
                     }
                 }
                 else if(eleHigher.atrr==LOWEST_FACE_POINT)
                 {
                     if(eleLower.atrr==SUPPORT_FACE_POINT)
                     {
                         if(relation.lowestFaceToSupportFaceMap.find(eleHigher.lowestFaceAreaItr) != relation.lowestFaceToSupportFaceMap.end())
                         {
                             auto& setTemp = relation.lowestFaceToSupportFaceMap[eleHigher.lowestFaceAreaItr];
                             auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                             if(res != setTemp.end())
                                 return true;
                         }
                     }
                 }
             }


         }
         return false;
    }
private:
    static float _distance; //此处没有去设置静态初值，导致set没法编译时匹配到操作重载函数，报错信息与实际错误不符。
    static VertLineFaceRelation relation;

};

///////////////////////////////////////采样 end



class NodeMy{
public:
    NodeMy* pre;
    QList<NodeMy*> childNodeList; //树枝的分叉节点
    OpenMesh::Vec3d point;
    OpenMesh::Vec3d normal; //不是每种node类型都存入normal，或者 childNodeList，pre数据 ,normal暂时设定给锚点使用
    int nodeId; //通过id 与 当前node的地址建立map映射关系。 通过node*得到QList迭代器进行删除修改操作。  这种id值需要具备自增功能。外界传入数据时需要重新修改id值，并将这个id值告诉给客户端，这个id值不用存入文件中
    int treeId; //node所属的tree
    NodeArttibute attr;
    bool isValid; //是否还有用，没用了的内存管理中会被删除
};

//主干的最上方关节点不加入 jointPointVec，而是作为 stickNode，从这个最上方关节点开始分叉树枝。这样调整是为了减少数据冗余
class TreeMy{
public:
    NodeMy* stickNode; //此处进行树枝分叉
    //关节点和底部点也需要nodeid，这样跟外界方便实现手动操控，需要补上这个数据。。。考虑关节和底部点也改成node指针形式，方便map统一管理
   // std::vector<OpenMesh::Vec3d> jointPointVec;//主干的关节点，垂直方向从上到下顺序存放
   // std::vector<OpenMesh::Vec3d> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个

    std::vector<NodeMy*> jointPointVec;  //主干的关节点，垂直方向从 下到上 顺序存放, 主干最上方的关节点是 stickNode
    std::vector<NodeMy*> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个
    bool isGroundTree; //是否是落地支撑
    TreeAttribute treeAttr; //短小需要退化的支撑,等等各种树的属性
    bool isValid; //是否还有用，没用了的内存管理中会被删除
    int treeId;
    int configId;// 暂时定义一颗树中的节点全部采用相同配置，后期手动支撑发生配置变更，手动生成的支撑会吸附在原有的树中，那么这种情况的配置该如何应对？？？？
    SupportTip supportTip;
    bool isAdaptivePara;
    float wholeScale;  //每个部位在做tree生成过程中自适应产生的各个比例值累乘得到的结果
    float upLinkScale; //uplink在做生成时产生的收缩比例，这个比例值会用于tree的合并后的绘制中。
    std::vector<NodeMy*> leafNodeVec;
    bool isHasStick;
    bool isMergeFrom;
    bool isMergeTo;
    int mergeToTreeId;
public:
    TreeMy()
    {
         isMergeFrom = false;
         isMergeTo = false;
         mergeToTreeId = -1;
    }
};
class OriginalTreeDataMy{
public:
    TreeAttribute treeAttr;
    bool isHasStick;
    bool isGroundTree;
    OpenMesh::Vec3d bottomP;
    OpenMesh::Vec3d trunckDowmP;
    OpenMesh::Vec3d trunckUpP;
    OpenMesh::Vec3d upLinkDownP; //当 isHasStick为false,没有树枝时， linkDownP == trunckUpP
    OpenMesh::Vec3d upLinkUpP;
    OpenMesh::Vec3d tipNormal;


};

class CrossBarMy
{
public:
    int        id;
    int        startTreeId;
    int        endTreeId;
    QVector3D  startPoint;
    QVector3D  endPoint;
    int        configId;
    bool       isValid;
};


///////////////////////////////
typedef TreeMy* TreeMyPtr;

class TreeMergeSetHashCal
{
 public:
     size_t operator()(const TreeMyPtr & v) const
 {
  return 1;
}
};
class TreeMergeSetComp
{
public:

    static void updateDistance(float distance) {
         _distance = distance;
    }
    bool operator()(const TreeMyPtr & ele1,const TreeMyPtr& ele2) const
    {
         float dis = Math3DHelper::distance(ele1->supportTip.point,ele2->supportTip.point);
         return dis < _distance;
    }
private:
    static float _distance;
};



class  TreeSupportLib :public AnycubicSupport::TreeSupportLibExport
{
public:

    void setTreeSupportConfig(TreeSupportConfigMy config);
    void initTreeSupport( MyMesh& mesh);
    void cleanTreeSupport(); //清除不需要再用的动态申请的内存
    static bool clearSupportScene();

     bool initConfig(const TreeSupportConfig &config);
     bool initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewIDMap);
     TreeSupportConfigMy getTreeSupportConfig();

     //自动支撑;
    bool  setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config); //config id list
     bool  getTreeGroups(AnycubicSupport::TreeGroup& treeDataOut,AnycubicSupport::SupportConfigGroup& config)const ;
     bool  executeAutoSupport(AnycubicSupport::TreeEntityList& supportTriOut); //id - GeomTriangles 映射表，适应手动支撑;
     bool  setModel(const AnycubicSupport::SupportModelType &model);
     bool  updateConfig(const TreeSupportConfig &config);

     //手动支撑;
     bool addTreeByHandle(QVector3D point, int faceIndex, GeomTrianglesType meshType, TreeEntity& supportTreeTriOut); //id - GeomTriangles 映射表;
     bool changeTreeByHandle()  {return true;}
     bool delTreeByHandle() {return true;}
     ~TreeSupportLib();
     TreeSupportLib();


public:

    bool searchSupportArea( MyMesh& mesh,GeomTrianglesType type, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV);
    bool seperatorFaces(MyMesh& mesh,std::set<OpenMesh::FaceHandle> allFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& faceAreaSet);
    bool findLowestVert(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);
    bool findSupportLine(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV);
    bool findLowestFace(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& allSupportFaceSet,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV);

    bool samplingTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV, std::vector<SupportTip>& supportTipV);
    bool samplingFaceTips(MyMesh& mesh, const std::vector<OpenMesh::FaceHandle>& supportArea, std::vector<SupportTip>& faceSamplingPointV);
    bool samplingOneFaceTips(MyMesh& mesh,OpenMesh::FaceHandle face, std::vector<SupportTip>& faceSamplingPointV);

    bool samplingLowestVertTips(MyMesh& mesh,OpenMesh::VertexHandle centerVert,std::set<OpenMesh::FaceHandle>& faceInBallVec,std::vector<SupportTip>& vertAroundTip);
    bool samplingSupportFaceAreasTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV);
    bool samplingLowestLineTips(MyMesh& mesh,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& lineRangeFaceV,std::vector<SupportTip>& lowestLinesAroundTip);
    bool samplingLowestFaceTips(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,std::vector<SupportTip>& lowestOneFaceAreaTip);
    bool calSpaceRelation(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMap,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,VertLineFaceRelation& relationOut);

    void boundary2DInterpolation(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<QVector2D>>& contoursOut);

    bool calDrawtreePara(TreeMy* tree,bool isAdaptivePara,float scale,DrawTreePara& para);
    bool drawTree(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut);
    bool writeTreeEntityList(TreeEntityList& treeEntityList,std::string path);
    bool writeCrossBarEntityList(CrossBarEntityList& crossBarEntityList,std::string path);


    bool drawCone( float downR,OpenMesh::Vec3d downCenter,float upR,OpenMesh::Vec3d upCenter,int port,GeomTriangles& cone);
    bool drawTreeLine(TreeMy* tree,std::vector<QVector3D>& linePoint);
    bool drawSphere(OpenMesh::Vec3d center, float radius,GeomTriangles& sphere);



private:
    bool executeAutoSupport2(MyMesh& mesh,GeomTrianglesType type,TreeEntityList& treeEntityList);

    int createOneTree(MyMesh& mesh,SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale);
    bool createDownLink(MyMesh& mesh,OpenMesh::Vec3d trunckDownP,float trunckLen,bool& isAdaptivePara,float& scale,OpenMesh::Vec3d& bottomP);
    int createVerticalTrunck(MyMesh& mesh,bool isFromUpLinkUp,OpenMesh::Vec3d trunckUpPoint,OpenMesh::Vec3d& trunckDownPointOut,OpenMesh::Vec3d& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale);

    bool getOriginalTreeDataBeforeLinkCal(SupportTip& supportTip, OpenMesh::Vec3d upLinkUpP,OpenMesh::Vec3d bottomPoint,OpenMesh::Vec3d trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeDataOut);
    bool getOriginalTreeDataAfterLinkCal(SupportTip& supportTip, OpenMesh::Vec3d upLinkUpP,OpenMesh::Vec3d upLinkDownP,OpenMesh::Vec3d bottomPoint,OpenMesh::Vec3d trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeDataOut);
    bool allocationTreeMemory(OriginalTreeDataMy& treeDataOut,TreeMy*& tree);

    bool checkSegmentGroupCollision(std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& segmentVec,float firstInsectError, bool& isSomeSegInModel);
    float getAntiCollisionR(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,float antiCollision);
    bool checkConeCollision(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel);

    bool checkConeCollisionWithError(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel);

    bool checkConeCollision(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port);

    bool checkConeCollisionWithError(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port);

    bool checkConeDoubleCollisionWithError(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port);

    bool checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r, bool& isSomeSegInModel);
    bool checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg, OpenMesh::Vec3d& intersect_pt,bool& isSomeSegInModel);
    bool checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel);

    bool checkVerticalTrunckCollision(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para,int& type,OpenMesh::Vec3d& newBottomPt);
    bool trimTrunck(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para);


    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir);
    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,OpenMesh::Vec3d& intersect_pt);
    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id,bool& isFront);


    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r,OpenMesh::Vec3d& intersect_pt);

    bool checkRayGroupCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,float r);

    static int getID();
    void clearTreeSupport();  //清除所有动态申请的内存

    bool mergeTree(std::vector<TreeMy*>& treeVec);
    bool mergeTree_old(std::vector<TreeMy*>& treeVec);
    bool connectTree(std::vector<TreeMy*>& treeVec);
    bool drawConnectBranch(CrossBarEntityList& crossBarEntityList);



private:
    BvhInterface m_meshBvh;

    ////////////////生成树 start
   //QList<Node*> m_nodelis;  //存放节点链表
   //QList<Tree*> m_trunckList; //  存放树干列表
   std::map<int,NodeMy*> m_idToNodeMap; //通过id 快速找到对应node地址
   std::map<int,TreeMy*> m_idToTreeMap;
   std::map<int,CrossBarMy*> m_idToCrossBarMap;


   //因为客户端会在同一个场景下导入多个模型，需要对多个模型交替操作，做数据序列化时也可能一步操作序列化同一场景下的多个模型，所以ID 不能混淆，所以要用静态变量，但程序一直使用情况下，
   //比如切换场景后需要把之前的支撑数据清空，以免静态数据影响到下一次场景做支撑，所以需要提供清空场景中的静态数据，堆资源的接口
   static int ms_id;


   std::map<GeomTrianglesType,MyMesh> m_meshMap;
    std::map<GeomTrianglesType,QMatrix4x4> m_meshMatrixMap;

   std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle> > m_supportFaceSMap;
    std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle>> m_upFaceSMap;
   std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle>> m_bigDegreeDownFaceSMap;

   std::map<GeomTrianglesType, std::map<int,int>> m_triIndexToFaceIDMapS;
   std::map<GeomTrianglesType, std::map<int,int>> m_faceIDToTriIndexMapS;


   int faceIdClick;  //测试手动支撑用的
   OpenMesh::Vec3d pointClick;

   std::vector<QVector3D> m_CreateTreeFail_errorCode3_PointVec;
   std::vector<QVector3D> m_CreateTreeFail_errorCode1_PointVec;


};

#endif //
