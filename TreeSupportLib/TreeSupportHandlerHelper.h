#ifndef TREESUPPORTHANDLERHELPER_H
#define TREESUPPORTHANDLERHELPER_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportDrawHelper.h"
#include "TreeSupportOneTreeHelper.h"




using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

class TreeMy;




///////////////////////////////


class  TreeSupportHandlerHelper
{
public:
     void initTreeSupportHandlerHelper(std::map<int,TreeMy*>* idToTreeMapIn,std::map<int,NodeMy*>* idToNodeMapIn,
                             std::map<int,CrossBarMy*>* idToCrossBarMapIn, std::map<GeomTrianglesType, std::map<int,int>>* triIndexToFaceIDMapSIn,
                                      std::map<GeomTrianglesType,MyMesh>* meshMapIn,
                                      std::map<int,SupportTip>* idToSupportTipMapIn,
                                      TreeSupportDrawHelper* drawHelperIn,
                                      TreeSupportCollisionHelper* collisionCheckHelplerIn,
                                      TreeSupportOneTreeHelper* oneTreeHelperIn
                             )
    {
         m_idToTreeMapPtr = (idToTreeMapIn);
        m_idToNodeMapPtr = (idToNodeMapIn);
         m_idToCrossBarMapPtr = (idToCrossBarMapIn);
        m_triIndexToFaceIDMapSPtr = (triIndexToFaceIDMapSIn);
         m_meshMapPtr = (meshMapIn);
        m_idToSupportTipMapPtr = (idToSupportTipMapIn);
         drawHelperPtr = (drawHelperIn);
        collisionCheckHelplerPtr = (collisionCheckHelplerIn);
         oneTreeHelperPtr = (oneTreeHelperIn);
     }
    //手动支撑;
    bool addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList);
    bool moveCrossBarByHandle(int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList);
    bool deleteCrossBarByHandle(std::vector<int> crossBarId);

    //point要求是在算法库内部的坐标系下，目前设定为点击朝上方的面片不会生成支撑，方向只要朝下的面片都会生成支撑，没做是否点击在悬垂面上的判断
    bool addTreeByHandle(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntity& supportTreeTriOut) ; //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分
    //newPos 水平方向的位置，水平方向上移动
    bool moveTreeConeNodeByHandle(GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos, OneTreeMoveHandleEntity& entityOut) ;
    //只能上下方向移动,可以移动 trunck的up，dowm关节，stick与link的连接关节
    bool moveTreeSphereNodeByHandle(int treeId,int SphereNodeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut);
    bool moveSupportTipNodeByHandle(int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut);
    bool moveDownLinkTipNodeByHandle(int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut);

    //合并树状态下，可能删除的是一个分叉，其余情况删除的是整颗树，或者整颗归并树
    bool delTreeByHandle(int coneDownNodeId,std::vector<int>& deleteTreeVec,std::vector<int>& deleteCrossbarVec,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::vector<int>& deleteDownHalfCenterTreeVecOut);
    bool delTreeByHandle(std::vector<int> coneDownNodeIdVec,std::vector<int>& deleteTreeVec,std::vector<int>& deleteCrossbarVec,std::vector<int>& deleteUpHalfCenterTreeVecOut);

    int deleteOneTree(TreeMy* tree);
    bool deleteOnePreviewTempTree(TreeMy* tree);
    bool getTreeFeature(int treeId,TreeFeature& treeFeature);

private:
    bool oneTreeConnectByHandle(TreeMy* oneTree,std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>>& crossBarDataVecTemp);
    bool oneTreeMergeByHandle(TreeMy* oneTree, bool isPreview);

private:
    std::map<int,TreeMy*>* m_idToTreeMapPtr;
    std::map<int,NodeMy*>* m_idToNodeMapPtr; //通过id 快速找到对应node地址
    std::map<int,CrossBarMy*>* m_idToCrossBarMapPtr;
    std::map<GeomTrianglesType, std::map<int,int>>* m_triIndexToFaceIDMapSPtr;
    std::map<GeomTrianglesType,MyMesh>* m_meshMapPtr;
    std::map<int,SupportTip>* m_idToSupportTipMapPtr;

    TreeSupportDrawHelper* drawHelperPtr;
    TreeSupportCollisionHelper* collisionCheckHelplerPtr;
    TreeSupportOneTreeHelper* oneTreeHelperPtr;




};

#endif //
