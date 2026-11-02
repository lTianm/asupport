#ifndef TREESUPPORTLIB_H
#define TREESUPPORTLIB_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include "Utils/clipper.hpp"
#include <QList>

#include <unordered_set>
#include <QMatrix4x4>
#include "Utils/kdTree/KdTree.h"
#include "TreeSupportSearchTip.h"
#include "TreeSupportCollisionHelper.h"
#include "TreeSupportDrawHelper.h"
#include "TreeSupportOneTreeHelper.h"
#include "Mesh/ProcessManager.h"
#include "TreeSupportHandlerHelper.h"
#include "TreeSupportSceneHelper.h"
#include "TreeSupportRedoUndoHelper.h"
#include "voxelGrid/VoxelGrid.h"
#include "TreeSupportModel.h"
#include <QMutexLocker>
using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

class TreeMy;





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
    static bool clearSupportScene();
    static bool setGlobalConfig(const TreeSupportConfigGlobal &tempConfig);
     //bool setGlobalConfig(const TreeSupportConfigGlobal &tempConfig);
     bool initConfig(const TreeSupportConfigG &config);
     bool initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewIDMap);
     TreeSupportConfigMy getTreeSupportConfig();

     //////////////////////新增返回骨架的接口
     bool  executeAutoSupport(EntityListImf& supportImfOut);  //id - GeomTriangles 映射表，适应手动支撑;
     bool getSupportScene(std::string& treeDataJsonOut,EntityListImf& supportTriOutImf);
    bool addTreeByHandle(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntityImf& supportTreeTriOut); //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分
     bool getSupportSceneWithUndoRedo(AnycubicSupport::TreeGroup& treeDataOut,UndoRedoScene& undoRedoSceneOut);
    bool setSupportSceneWithUndoRedo(AnycubicSupport::TreeGroup& treeDataIn,UndoRedoScene& undoRedoSceneIn);

     //////////////////////////////////////////

     //自动支撑;
    int  getModeId();

     bool  getSupportScene(std::string& treeDataOut,EntityList& supportTriOut) ;
     bool getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut,AnycubicSupport::TreeGroup& treeDataOut);
     bool  getSupportScene(AnycubicSupport::TreeGroup& treeDataOut,EntityListImf& supportTriOutImf);

     bool  setSupportScene(std::string& treeDataIn);
     bool  setSupportScene(AnycubicSupport::TreeGroup& treeDataOut);




     bool  executeAutoSupport(AnycubicSupport::EntityList& supportTriOut); //id - GeomTriangles 映射表，适应手动支撑;
     bool  executeAgainAutoSupportClick(const AnycubicSupport::SupportModelType &modelVec,AnycubicSupport::EntityListImf& supportTriOutImf);
     bool  removeTreeSupportClick();

     bool executeAutoAddSupport(EntityList& entityList);
     bool executeAutoAddSupportTestPartAdd(EntityListImf& entityList);
     bool executeAutoAddSupport(EntityListImf& entityList);

     bool executeAutoAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,AnycubicSupport::EntityListImf& supportTriOutImf);
     bool executeAutoAddSupportWithNoParaSetModel(AnycubicSupport::EntityListImf& supportTriOutImf);

     bool executePartAreaAddSupport(bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV, float error,std::set<int>& allFaceIndexSetIn,EntityListImf& supportImf);
     bool executePartAreaAddSupport(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error, std::set<int>& allFaceIndexSetIn,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw=true);
     bool executePartAreaAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,AnycubicSupport::EntityListImf& supportTriOutImf);
     bool executePartAreaAddSupportWithNoParaSetModel(bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,AnycubicSupport::EntityListImf& supportTriOutImf);

    bool executePaintLineAddSupportOld(bool isAllAreaFaceNeedSupport,float intervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipV,EntityListImf& supportImfOut);
    bool executePaintLineAddSupportWithSetModelOld(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,float intervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipV,EntityListImf& supportImfOut);
    bool executePaintLineAddSupportWithNoParaSetModelOld(bool isAllAreaFaceNeedSupport,float intervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipV,EntityListImf& supportImfOut);
    bool executePaintLineAddSupport(bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut);
    bool executePaintLineAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut);
    bool executePaintLineAddSupportWithNoParaSetModel(bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut);

    bool executeEqualLineAddSupport(bool isPreview, bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D hightP,EntityListImf& supportImfOut);



     bool  setModel(const AnycubicSupport::SupportModelType &model,bool isRecoverScene = false);
     bool  setModelRecoverScene(const AnycubicSupport::SupportModelType &modelVec);
     void  setModelTriData(const AnycubicSupport::SupportModelType &modelVec);
     bool  setModel(); //场景导入时，会预先网格数据设置进来，进入手动编辑后才会去setmode(),也可能会直接进行追加支撑
     bool  setCloneModel();
     bool  updateConfig(const TreeSupportConfigG &config);
     void  initHelper();

     //手动支撑;
     bool addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList);
    bool addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityListImf& crossBarEntityListImf);

     bool moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList);
     bool moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityListImf& crossBarEntityList);

    bool deleteCrossBarByHandle(std::vector<int> crossBarId);

     //point要求是在算法库内部的坐标系下，目前设定为点击朝上方的面片不会生成支撑，方向只要朝下的面片都会生成支撑，没做是否点击在悬垂面上的判断
      bool addTreeByHandle(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntity& supportTreeTriOut) ; //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分
     //newPos 水平方向的位置，水平方向上移动
      bool moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos, OneTreeMoveHandleEntity& entityOut) ;
      bool moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneDownPosNodeId,QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntityImf& entityOut);
      //只能上下方向移动,可以移动 trunck的up，dowm关节，stick与link的连接关节
      bool moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int SphereNodeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut);
      bool moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int SphereNodeId, QVector3D newPos, std::vector<int>& deleteCrossbarVec,OneTreeMoveHandleEntityImf& entityOut);
      bool moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut);
      bool moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntityImf& entityOut);
      bool moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut);
      bool moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntityImf& entityOut);
     //合并树状态下，可能删除的是一个分叉，其余情况删除的是整颗树，或者整颗归并树
      bool delTreeByHandle(std::vector<int> coneNodeIdVec,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteCrossbarVecOut,std::vector<int>&  deleteUpHalfCenterTreeVecOut);
      bool delTreeByHandle(std::vector<int> coneNodeIdVec,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteCrossbarVecOut);
      bool delTreeByHandle(const std::vector<int>& coneIdVecIn,const std::vector<int>& crossBarIdVecIn,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteConnectTreeCrossVecOut,std::vector<int>& deleteDisconnectTreeCrossVecOut,std::vector<PartTreeDele>&  deletePartTreeVecOut);

      bool deleteOnePreviewTempTree(TreeMy*& tree);
      bool getTreeFeature(int treeId,TreeFeature& treeFeature);
      bool getSupportPoint(std::vector<std::pair<QVector3D,int>>& lowestVertSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestVertAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceNoImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& supportAreaSupportPointV);

      bool setProcessCallBack(ProgressCallback callbackFun);
      bool setProcessCallBack(ProgressCallbackWithReturn callbackFun);

      bool getTreeRelative(int coneNodeId,std::vector<int>& treeVec,std::vector<int>& crossbarVec);
      bool getTreeRelative(std::vector<int> coneNodeIdVec,std::vector<int>& treeVec,std::vector<int>& crossbarVec);
      bool getRelativeCross(int treeId, std::vector<int>& crossbarVec);

      void clearTreeSupport();
      void clearUndoRedoAndTreeSupport();


      bool rollBack(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool redo(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool rollBackAll(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool redoAll(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool rollBack(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool redo(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool rollBackHistory(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool redoHistory(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
      bool setUndoLimit(int maxRecordNum);
      int getCanUndoNum();
      int getCanRedoNum();
      int getCanHistoryUndoNum();
      int getCanHistoryRedoNum();
      bool pushOperatorToHistory(GeomTriangles& baseTriGeoNewOut);
      bool pushOperatorToHistory();


     ~TreeSupportLib();
     TreeSupportLib();
     void cloneSupportTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn);
     void cloneSupportTreeData(std::shared_ptr<TreeSupportLibExport>,std::string& treeDataJsonOut,EntityList& supportTriOut);
     void cloneSupportMeshData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn);
     void cloneSupportMeshAndTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn,std::string& treeDataJsonOut,EntityList& supportTriOut);
     void cloneSupportMeshAndTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn);
     void shareSupportMeshData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn);


     void releaseTreeSupportObj();
     bool drawSupport(int index);
     void setInvertMatrix(std::array<float, 16> &mat);
     std::array<float,16> getInvertMatrix();

     void getCurrentAllCrossID(std::vector<int>& crossIdV);
     void getCurrentAllTreeID(std::vector<int>& crossIdV);
     void getCurrentNodeID(std::vector<int>& nodeIdV);



    //////////////////////////////////////////////////////////////
     bool exchangeEntityImf2Topo(EntityListImf& supportTri,TreeEntityTopo& topoDataOut,bool isPreview=false);//用于完整的tree的数据转换，比如手动绘制区域的树生成，自动追加支撑的树生成，自动生成树的 数据转换，对于数据不完备的上半颗树用这个接口会崩溃在 assert校验上。
     bool exchangeOneTreeCreateHandleEntityImf2Topo(bool isPreview,OneTreeCreateHandleEntityImf& supportTri,TreeEntityTopo& topoDataOut);
     bool exchangeOneTreeMoveHandleEntityImf2Topo(OneTreeMoveHandleEntityImf& supportTri,TreeEntityTopo& topoDataOut);
     bool exchangeCrossBarEntityListImf2Topo(bool isPreview,CrossBarEntityListImf& supportTri,TreeEntityTopo& topoDataOut);
     bool exchangeStyleEditEntityImf2Topo(EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut);
     int isStopMergePosSearch( std::vector<DrawTreePara>& drawTreeParaVec,int eleFirst,std::vector<int>& eleSecond,std::vector<std::tuple<int,TreeMy*,Traits::Point>>& mergeImfV, Traits::Point centerTreeStickNodeP,Traits::Point centerTreeTrunkDowmNodeP,int nearestTreeIndex,float mergePosOffsetDis,int maxBranchNum);



     void  setStop(bool isNeedStopTemp){}

     /////////////////////////////////////////////////////////////
public:
     //手动编辑中的样式显示与修改
    bool getTreeStyle(int treeId,TreeFeature& treeFeatureOut,TreeSupportConfigG& configOut);
    bool getCrossBarStyle(int crossBarId,TreeSupportConfigG& configOut);
    bool getBaseStyle(TreeSupportConfigG& configOut);
    bool setTreeStyle(int treeId,TreeSupportConfigG& configIn,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut);
    bool setTreeStyle(int treeId,int configIdNew,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut);
    bool setCrossBarStyle(int crossBarId,TreeSupportConfigG& configIn,EntityListImf& supportImfOut);
    bool setCrossBarStyle(int crossBarId,int configIdNew,EntityListImf& supportImfOut);
    int getTreeConfigId(int treeId);
    int getCrossBarConfigId(int crossBarId);
    int getBaseConfigId();
    bool setBaseStyle(TreeSupportConfigG& configOut,GeomTriangles& baseTriGeoOut);
    bool setBaseStyle(int configIdNew,GeomTriangles& baseTriGeoImf);
    bool setComponentsStyle(std::vector<int>& treeIdV,std::vector<int>& crossBarIdV,bool isNeedSetBaseStyle,TreeSupportConfigG& configIn,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut);
    bool setComponentsStyle(std::vector<std::tuple< std::vector<int>,std::vector<int>,bool ,TreeSupportConfigG> >& configSetIn,EntityListImf& supportImfOut);
    bool setComponentsStyle(std::map<int, std::tuple<std::vector<int>, std::vector<int>, TreeSupportConfigG>>&  selectedConfigIdsMap, std::pair<bool,TreeSupportConfigG>& baseNewConfig ,EntityListImf& supportImfOut);

private:
    //////////////////////新增返回骨架的接口
    bool  executeAutoSupport(AnycubicSupport::EntityList& supportTriOut,EntityListImf& supportImfOut);  //id - GeomTriangles 映射表，适应手动支撑;
    bool  executeAutoSupportWithRecord(AnycubicSupport::EntityList& supportTriOut,EntityListImf& supportImfOut, OneStepRecord& oneStepRecord);

    //////////////////////////////////////////
    void setAvoidArea(const std::vector<int>& faceIndexV);
    void testIdNode(bool needTest = false);
    bool executeAutoSupportFunUseStratery(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw=true);
    bool executeAutoSupportFun(MyMesh& mesh,GeomTrianglesType type,EntityList& treeEntityList,EntityListImf& supportImfOut,bool isNeedDraw=true);
    bool executeAutoSupportFunUpdate(MyMesh& mesh,GeomTrianglesType type,EntityList& treeEntityList,EntityListImf& supportImfOut,bool isNeedDraw=true);

    bool executeAutoAddSupport(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw=true);

    bool adjustTrunck(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para);
    bool adjustTrunckUpdate(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para);

    static int getID();
//    void clearTreeSupport();  //清除所有动态申请的内存
    bool mergeTree(std::vector<TreeMy*>& treeVec);
    bool mergeTreeFast_youhua(std::vector<TreeMy*>& treeVec);
    bool mergeTreeFast(std::vector<TreeMy*>& treeVec,bool isPreview=false);
    bool mergeTreeFastUpdate(MyMesh& mesh,std::vector<TreeMy*>& treeVec,bool isPreview=false);

    bool connectTree(std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap,bool isPreview=false);
    bool connectTree2(std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap);
    bool reinforceSingleTree(MyMesh& mesh,std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap,std::vector<TreeMy*>& reinforceTreeV,bool isPreview=false);
    bool reinforceSingleTreeNew(MyMesh& mesh,std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap,std::vector<TreeMy*>& reinforceTreeV,bool isPreview=false);

    bool  setCloneModelWithException();
    void clearTreeSupportOnly(bool isNeedRecord,OneStepRecord& oneStepRecord);
    void clearTreeSupportOnlyWithNoRecord();

    bool getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut,EntityListImf& supportTriOutImf,AnycubicSupport::TreeGroup& treeDataOut,bool isNeedDrawTri=true);
    bool exchangeEntityImf2Topo(bool isTest, EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut);
    bool exchangeEntityImf2TopoUpdate(bool isTest, EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut);
    bool exchangeEntityImf2TopoForPreview(EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut); //需要导出给客户端使用
    bool exchangeEntityImf2TopoUpdateForPreview(bool isTest,EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut);

    bool  setSupportScene(bool isNeedIdMap,AnycubicSupport::TreeGroup& treeDataOut,SceneOldIdToNew& sceneOldIdToNew);
    bool  setSupportScene(bool isNeedIdMap,std::string treeDataJsonIn,SceneOldIdToNew& sceneOldIdToNew);
    bool generateBase(MyMesh& mesh,GeomTriangles& baseTriGeo);
    bool generateAddSupportRecord(EntityListImf& supportImfOut, OneStepRecord& oneStepRecord);
    bool generateClearSupportRecord(OneStepRecord& oneStepRecord);
    bool  setModelPrivate(const AnycubicSupport::SupportModelType &model,bool isNeedClearModel,bool isNeedCreateNewMode,bool isRecoverScene = false);
    bool  calcuModelFeatrueWithException(bool isNeedClearModelFeatrue,bool isRecoverScene);

    bool writeModel(int index);
    bool writeSupport(int index);
    bool getCurrentTipSet(std::set<int>& tipIdSet);
    bool updateTreeSupportTipFaceId();
    bool updateTreeSupportTipFaceIndex(std::map<int,int>& supoortTipIdToNewFaceIndexMap);

    bool createTreeStrategyUpdate(bool isPreview,MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTip,TreeEntityList& treeEntityListFilter,TreeEntityListImf& treeEntityImfListFilter,std::vector<TreeMy*>& treeVec,TreeMy*& tree,bool isNeedDraw);
    bool createTreeStrategy(bool isPreview,MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTip,TreeEntityList& treeEntityListFilter,TreeEntityListImf& treeEntityImfListFilter,std::vector<TreeMy*>& treeVec,TreeMy*& tree,bool isNeedDraw);
    bool executeAutoSupportFunStrategyCompare(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw);

    bool executePaintLineAddSupportOld(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float intervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipV,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw=true);
    bool executePaintLineAddSupport(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& pathTipV,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw=true);
    bool getDrawPathMidP(MyMesh& mesh,int depthN,QVector3D rayDir,QVector3D curP,QVector3D nextP,std::vector<std::pair<int,QVector3D>>& midPV);
    bool caculateEqualHightLine(MyMesh& mesh,GeomTrianglesType type,QVector3D maxVectangleP,QVector3D minVectangleP,QVector3D hightP,std::vector<std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> >& someEqualLineInterpolateOut);
    bool caculateLineAddSupport(bool isPreview,MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,std::vector<std::pair<int,QVector3D>> someLineTipVNew,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw);
    bool executeEqualLineAddSupport(bool isPreview, MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,QVector3D maxVectangleP,QVector3D minVectangleP,QVector3D hightP,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw = true);




    void deleteSingleTree(TreeMy*& tree,bool isPreview=false);
    bool isConnectCross(std::vector<TreeMy*>& treeVec,int centerTreeIndex,int searchIndex,std::map<int,std::vector<int>>& connectMap,std::vector<bool>& beConnectedFlagVec,KdTree& kdtree,KdTree::PointCloud& pointCloud,float connectTreeSearchR);
    bool  generateSupportTipFromTree(std::map<int,SupportTip>& idToSupportTipMapTemp);


    bool setComponentsStyle(std::vector<int>& treeIdV,std::vector<int>& crossBarIdV,bool isNeedSetBaseStyle,TreeSupportConfigG& configIn,PreAfterDataRecord& preAfterDataRecordMove,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut);


    bool isShortFilter(TreeMy* tree);

    static int createSupportID();

private:
    //TreeSupportCollisionHelper collisionCheckHelpler;
    TreeSupportOneTreeHelper oneTreeHelper;
    TreeSupportDrawHelper drawHelper;
    TreeSupportHandlerHelper handlerSupportHelper;
    TreeSupportSceneHelper supportSceneHelper;
    TreeSupportRedoUndoHelper redoUndoHelper;
    ////////////////生成树 start
   //QList<Node*> m_nodelis;  //存放节点链表
   //QList<Tree*> m_trunckList; //  存放树干列表
   std::map<int,NodeMy*> m_idToNodeMap; //通过id 快速找到对应node地址
   std::map<int,TreeMy*> m_idToTreeMap;
   std::map<int,CrossBarMy*> m_idToCrossBarMap;
   std::shared_ptr<TreeSupportModel> modelPtr;
   std::vector<TreeMy*> m_treeConnectVec;  //撤销重做中不会去维护这个 m_treeConnectVec ，这个变量是用的时候从 m_idToTreeMap临时计算得到
   std::vector<TreeMy*> m_reinforceTreeV;  //撤销重做中不会去维护这个 m_reinforceTreeV ，这个变量是用的时候从 m_idToTreeMap临时计算得到
   ProcessManager processManeger;
   std::vector<QVector3D> m_modelProjectPts;
   std::vector<QVector3D> m_holeProjectLibPts;
   int m_baseConfigId = -1; // -1 是没有支撑configID, 但如果是关闭底阀那么应该是 configID >0 ,但其内部的底阀开关是关闭状态。
   int m_baseConfigIdPre = -1;
   int m_pushOperatorUseBaseId = -1;
   std::array<float, 16> m_invertMatrix;
   GeomTriangles m_curBaseGeo; //当前底座
   GeomTriangles m_preBaseGeo;

   ProgressCallback m_callbackFun;
   ProgressCallbackWithReturn m_callbackFunWithReturn;

   Traits::Point boundMinP;
   Traits::Point boundMaxP;

   int m_modeConfigId;

   static int ms_supportId ;
   static std::mutex supportIdMutex;
   int m_supportId;

   std::vector<int> m_avoidFaceIndexV;//用 vectorTemp去存放 faceid，对 vectgorTemp 排序，之后再查找就会快速。这样释放起来也比set快速。

   std::mutex m_supportLibMutex;

   std::mutex m_supportLibMutexTemp;

   QMutex m_supportLibMutexQ;


public:
   static std::vector<std::shared_ptr<TreeSupportLib>> treeSupportLibPtrVec;

};

#endif //
