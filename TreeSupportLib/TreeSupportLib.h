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

using namespace  TreeSupportDef;
using namespace  AnycubicSupport;
enum TextureIndex{
    SUPPORT_FACE_INDEX = 1,
    MAX_DEGREE_DOWN_INDEX = 2,
    UP_FACE_INDEX = 3,
    GROUP_NUM_INIT = 6,
    VISIT_FLAG = 7,


};

class SupportTip
{
public:
    OpenMesh::Vec3d point;
    OpenMesh::Vec3d normnal;
};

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

class TreeMy{
public:
    NodeMy* stickNode; //此处进行树枝分叉
    //关节点和底部点也需要nodeid，这样跟外界方便实现手动操控，需要补上这个数据。。。考虑关节和底部点也改成node指针形式，方便map统一管理
   // std::vector<OpenMesh::Vec3d> jointPointVec;//主干的关节点，垂直方向从上到下顺序存放
   // std::vector<OpenMesh::Vec3d> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个

    std::vector<NodeMy*> jointPointVec;  //主干的关节点，垂直方向从上到下顺序存放, vector中存放的点不去跟上下点建立链接关系，通过vector方便快速访问。
    std::vector<NodeMy*> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个
    bool isGroundTree; //是否是落地支撑
    bool isShortTree; //短小需要退化的支撑
    bool isValid; //是否还有用，没用了的内存管理中会被删除
    int treeId;

};


class  TreeSupportLib :public AnycubicSupport::TreeSupportLibExport
{
public:
    void setTreeSupportConfig(TreeSupportConfigMy config);
    void initTreeSupport( MyMesh& mesh);
    void clearTreeSupport();  //清除所有动态申请的内存
    void cleanTreeSupport(); //清除不需要再用的动态申请的内存
    const void* getChildConfig(int configId,const type_info& childTypeInfo);
    bool  initConfig(const TreeSupportConfig &config);




     //自动支撑;
    bool initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn);
    bool  setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config) {return true;} //config id list
     bool  getTreeGroups(AnycubicSupport::TreeGroup& treeDataOut,AnycubicSupport::SupportConfigGroup& config)const {return true;}
     bool  executeAutoSupport(AnycubicSupport::TreeEntityList& supportTriOut) {return true;} //id - GeomTriangles 映射表，适应手动支撑;
     bool  setModel(const AnycubicSupport::SupportModelType &model);
     bool  updateConfig(const TreeSupportConfig &config) {  return true;}

     //手动支撑;
     bool addTreeByHandle(QVector3D point, int faceIndex, AnycubicSupport::TreeEntity& supportTreeTriOut)  {return true;} //id - GeomTriangles 映射表;
     bool changeTreeByHandle()  {return true;}
     bool delTreeByHandle() {return true;}



public:
     bool executeAutoSupport2(std::vector<GeomTriangle>& supportTriOut);

    bool searchSupportArea( MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV);
    bool seperatorFaces(MyMesh& mesh,std::set<OpenMesh::FaceHandle> allFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& faceAreaSet);
    bool findLowestVert(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);
    bool findSupportLine(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV);

    bool samplingTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV, std::vector<std::vector<SupportTip>>& supportFaceTipV);
    bool samplingFaceTips(MyMesh& mesh, const std::vector<OpenMesh::FaceHandle>& supportArea, std::vector<SupportTip>& faceSamplingPointV);
    bool samplingVertTips(MyMesh& mesh,OpenMesh::VertexHandle centerVert);

    void boundary2DInterpolation(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<QVector2D>>& contoursOut);

    bool drawTree(TreeMy* tree,TreeEntity& supportTreeTriOut);
    bool drawCone(float upR,OpenMesh::Vec3d upCenter, float downR,OpenMesh::Vec3d downCenter,int port,GeomTriangles& cone);
    bool drawTreeLine(TreeMy* tree,std::vector<QVector3D>& linePoint);


private:
    bool executeAutoSupport2(MyMesh& mesh,std::vector<GeomTriangle>& supportTriOut);

    bool createOneTree(MyMesh& mesh,SupportTip& supportTip,TreeMy*& tree);
    bool checkSegmentGroupCollision(std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& segmentVec);
    float getAntiCollisionR(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,float antiCollision);
    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir);
    static int getID();

private:
    BvhInterface m_meshBvh;

    ////////////////生成树 start
   //QList<Node*> m_nodelis;  //存放节点链表
   //QList<Tree*> m_trunckList; //  存放树干列表
   std::map<int,NodeMy*> m_idToNodeMap; //通过id 快速找到对应node地址
   std::map<int,TreeMy*> m_idToTrunckMap;

   AnycubicSupport::SupportConfigGroup m_configGroup;
   int m_curConfigId;

   static int ms_id;

   MyMesh meshMain;


};

#endif //
