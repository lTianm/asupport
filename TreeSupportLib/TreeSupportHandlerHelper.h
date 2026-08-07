#ifndef TREESUPPORTHANDLERHELPER_H
#define TREESUPPORTHANDLERHELPER_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportDrawHelper.h"
#include "TreeSupportOneTreeHelper.h"
#include "TreeSupportRedoUndoHelper.h"
#include "TreeSupportModel.h"


using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

class TreeMy;




///////////////////////////////


class  TreeSupportHandlerHelper
{
public:
     void initTreeSupportHandlerHelper(std::map<int,TreeMy*>* idToTreeMapIn,std::map<int,NodeMy*>* idToNodeMapIn,
                             std::map<int,CrossBarMy*>* idToCrossBarMapIn, std::map<GeomTrianglesType, MapVec>* triIndexToFaceIDMapSIn,
                                      std::map<GeomTrianglesType,MyMesh>* meshMapIn,
                                      std::map<int,SupportTip>* idToSupportTipMapIn,
                                      TreeSupportDrawHelper* drawHelperIn,
                                      TreeSupportCollisionHelper* collisionCheckHelplerIn,
                                      TreeSupportOneTreeHelper* oneTreeHelperIn,TreeSupportRedoUndoHelper* redoUndoHelperPtrTemp,
                                      TreeSupportSearchTip* tipSearchHelplerPtr,
                                      std::shared_ptr<TreeSupportModel> modelPtr

                             )
    {
         m_idToTreeMapPtr = idToTreeMapIn;
        m_idToNodeMapPtr = idToNodeMapIn;
         m_idToCrossBarMapPtr = idToCrossBarMapIn;
        m_triIndexToFaceIDMapSPtr = triIndexToFaceIDMapSIn;
         m_meshMapPtr = meshMapIn;
        m_idToSupportTipMapPtr = idToSupportTipMapIn;
         drawHelperPtr = drawHelperIn;
        collisionCheckHelplerPtr = collisionCheckHelplerIn;
         oneTreeHelperPtr = oneTreeHelperIn;
        redoUndoHelperPtr = redoUndoHelperPtrTemp;
         m_tipSearchHelplerPtr = tipSearchHelplerPtr;
        m_modelPtr = modelPtr;
     }
    //手动支撑;
    bool addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList,CrossBarEntityListImf& crossBarEntityListImf);
    bool moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList,CrossBarEntityListImf& crossBarEntityListImf);
    bool deleteCrossBarByHandle(std::vector<int> crossBarId);

    //point要求是在算法库内部的坐标系下，目前设定为点击朝上方的面片不会生成支撑，方向只要朝下的面片都会生成支撑，没做是否点击在悬垂面上的判断
    bool addTreeByHandle(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntity& supportTreeTriOut,OneTreeCreateHandleEntityImf& supportTreeTriImfOut) ; //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分
    bool addTreeByHandleUpdate(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntity& supportTreeTriOut,OneTreeCreateHandleEntityImf& supportTreeTriImfOut) ; //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分

    //newPos 水平方向的位置，水平方向上移动
    bool moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityImfOut) ;
    bool moveTreeConeNodeByHandleUpdate(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityImfOut);

    //只能上下方向移动,可以移动 trunck的up，dowm关节，stick与link的连接关节
    bool moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int SphereNodeId, QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityOutImf);
    bool moveTreeSphereNodeByHandleUpdate(MoveFlag moveFlag,int treeId,int SphereNodeId, QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityOutImf);
    bool moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf);
    bool moveSupportTipNodeByHandleUpdate(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf);

    bool moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf);
    bool moveDownLinkTipNodeByHandleUpdate(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf);

    //合并树状态下，可能删除的是一个分叉，其余情况删除的是整颗树，或者整颗归并树
    bool delTreeByHandle(int coneDownNodeId,std::vector<int>& deleteTreeVec,std::vector<int>& deleteCrossbarVec,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::vector<int>& deleteDownHalfCenterTreeVecOut,PreAfterDataRecord& preAfterDataRecord,std::set<int>& deleteConeSetOut,std::set<int>&  deleteSphereSet);

    //bool delTreeByHandle(std::vector<int> coneDownNodeIdVec,std::vector<int>& deleteTreeVec,std::vector<int>& deleteCrossbarVec,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::set<int>& deleteConeVecOut,std::set<int>&  deleteSphereVecOut);
    bool delTreeByHandle(const std::vector<int>& coneNodeIdVec,const std::vector<int>& crossIdVecIn,std::vector<int>& deleteTreeVec,std::vector<int>& deleteConnectTreeCrossbarVec,std::vector<int>& deleteDisConnectTreeCrossbarVec,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::vector<PartTreeDele>&  deletePartTreeVecOut,std::vector<int>& deleteConeVecOut,std::vector<int>&  deleteSphereVecOut);
    //bool delTreeByHandle(const std::vector<int>& treeIdVecIn,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteConnectTreeCrossbarVecOut,std::vector<int>& deleteDisConnectTreeCrossbarVecOut,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::vector<PartTreeDele>&  deletePartTreeVecOut,std::vector<int>& deleteConeVecOut,std::vector<int>&  deleteSphereVecOut);



    int deleteOneTree(TreeMy* tree,PreAfterDataRecord& preAfterDataRecord);
    bool deleteOnePreviewTempTree(TreeMy*& tree);
    bool getTreeFeature(int treeId,TreeFeature& treeFeature);

private:
    bool calSupportTipAtrr(int faceId,SupportTipAttr& attr,SupportTipAttr& childAttr);
    bool oneTreeConnectByHandle(TreeMy* oneTree,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVecTemp);
    bool oneTreeMergeByHandle(TreeMy* oneTree,OneStepRecord& oneStepRecord,TreeMy*& mergeToTreeSearch, bool isPreview);
    bool deleteCrossBarByHandle(std::vector<int> crossBarId, std::vector<int>& sucessDelCrossBarIdVec,PreAfterDataRecord& preAfterDataRecord);
    void testConnectData();
    void testCrossbarData();

private:
    std::map<int,TreeMy*>* m_idToTreeMapPtr; //存在一些拷贝备份的node数据，实际中有没有利用到，比如手动编辑一个步骤最终发现失败了，不用去备份，但实际中已经备份了。
                                             //解决这种问题的方法是提供析构没用到的备份数据的函数方法，在手动编辑流程中的适当位置进行数据备份的析构。
    std::map<int,NodeMy*>* m_idToNodeMapPtr; //通过id 快速找到对应node地址
    std::map<int,CrossBarMy*>* m_idToCrossBarMapPtr;
    std::map<GeomTrianglesType, MapVec>* m_triIndexToFaceIDMapSPtr;
    std::map<GeomTrianglesType,MyMesh>* m_meshMapPtr;
    std::map<int,SupportTip>* m_idToSupportTipMapPtr;

    TreeSupportDrawHelper* drawHelperPtr;
    TreeSupportCollisionHelper* collisionCheckHelplerPtr;
    TreeSupportOneTreeHelper* oneTreeHelperPtr;
    TreeSupportRedoUndoHelper* redoUndoHelperPtr;
    TreeSupportSearchTip* m_tipSearchHelplerPtr;
    std::shared_ptr<TreeSupportModel> m_modelPtr;
    OneStepRecord oneStepRecordMove;
    PreAfterDataRecord preAfterDataRecordMove;




};

#endif //
