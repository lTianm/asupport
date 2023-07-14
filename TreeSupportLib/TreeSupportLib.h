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

class Node{
public:
    Node* pre;
    QList<Node*> childNodeList; //树枝的分叉节点
    OpenMesh::Vec3d point;
    OpenMesh::Vec3d normal;
    int nodeId; //通过id 与 当前node的地址建立map映射关系。 通过node*得到QList迭代器进行删除修改操作。  这种id值需要具备自增功能。外界传入数据时需要重新修改id值，并将这个id值告诉给客户端，这个id值不用存入文件中
    NodeArttibute attr;
    bool isValid; //是否还有用，没用了的内存管理中会被删除
};

class Tree{
public:
    Node* stickNode; //此处进行树枝分叉
    //关节点和底部点也需要nodeid，这样跟外界方便实现手动操控，需要补上这个数据。。。考虑关节和底部点也改成node指针形式，方便map统一管理
    std::vector<OpenMesh::Vec3d> jointPointVec;//主干的关节点，垂直方向从上到下顺序存放
    std::vector<OpenMesh::Vec3d> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个
    bool isGroundTree; //是否是落地支撑
    bool isShortTree; //短小需要退化的支撑
    bool isValid; //是否还有用，没用了的内存管理中会被删除
    int treeId;

};


class  TreeSupportLib :public TreeSupportLibExport
{
public:
    void setTreeSupportConfig(TreeSupportConfig config);
    void initTreeSuport( MyMesh& mesh);

     bool  setTreeSupportData(std::vector<OneTreeGroup>& treeDataIn) {return true;}
     bool getTreeSupportData(std::vector<OneTreeGroup>& treeDataOut) {return true;}
     bool executeAutoSupport(std::vector<GeomTriangle>& supportTriOut) {return true;}
     bool initAutoSupport(/* 补充输入参数*/) {return true;}
     bool createOneTreeByHandle(QVector3D point,int faceIndex,std::vector<GeomTriangle>& supportTreeTriOut){ return true;};



public:
    bool executeAutoSupport2(MyMesh& mesh,std::vector<GeomTriangle>& supportTriOut);

    bool searchSupportArea( MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV);
    bool seperatorFaces(MyMesh& mesh,std::set<OpenMesh::FaceHandle> allFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& faceAreaSet);
    bool findLowestVert(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);
    bool findSupportLine(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV);

    bool samplingTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV, std::vector<std::vector<SupportTip>>& supportFaceTipV);
    bool samplingFaceTips(MyMesh& mesh, const std::vector<OpenMesh::FaceHandle>& supportArea, std::vector<SupportTip>& faceSamplingPointV);
    bool samplingVertTips(MyMesh& mesh,OpenMesh::VertexHandle centerVert);

    void boundary2DInterpolation(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<QVector2D>>& contoursOut);

    bool drawTree(Tree* tree,std::vector<GeomTriangle>& treeTriVec);


private:
    bool createOneTree(MyMesh& mesh,SupportTip& supportTip);
    bool checkSegmentGroupCollision(std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& segmentVec);
    float getAntiCollisionR(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,float antiCollision);
    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir);
    static int getID();

private:
    BvhInterface m_meshBvh;

    ////////////////生成树 start
   //QList<Node*> m_nodelis;  //存放节点链表
   //QList<Tree*> m_trunckList; //  存放树干列表
   std::map<int,Node*> m_idToNodeMap; //通过id 快速找到对应node地址
   std::map<int,Tree*> m_idToTrunckMap;

   static int ms_id;


};

#endif //
