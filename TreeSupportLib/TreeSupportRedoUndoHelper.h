#ifndef TREESUPPORTREDOUNDOHELPER_H
#define TREESUPPORTREDOUNDOHELPER_H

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
#include "TreeSupportSearchTip.h"
#include "TreeSupportDrawHelper.h"




class TreeSupportRedoUndoHelper
{
public:
    TreeSupportRedoUndoHelper()
    {
        m_maxRollbackNum = 1000; //默认设置很大，表示关闭这个最大撤销步骤的功能
    }
    void initTreeSupportRedoUndoHelper(TreeSupportDrawHelper* drawHelperTemp,std::map<int,TreeMy*>* idToTreeMapPtr,std::map<int,NodeMy*>* idToNodeMapPtr,std::map<int,CrossBarMy*>* idToCrossBarMapPtr,int* baseConfigIdPtr,int* baseConfigIdPrePtr);
    TreeRecord* exchangeToTreeRecordData(TreeMy* treeMy);
    CrossBarRecord* exchangeToCrossBarRecordData(CrossBarMy* crossBarMy);
    bool createNodeRecordWithLinkRelation(NodeMy* nodeMy,std::map<int,int>& nodeMyIdToRecordIdMap,NodeRecord*& nodeRecord);
    bool createNodeRecord(NodeMy* nodeMy,std::map<int,int>& nodeMyIdToRecordIdMap,NodeRecord*& nodeRecord);
    bool pushBackOneStep(OneStepRecord& oneStep);
    bool pushOneStepToHistory(OneStepRecord& oneStep);

    bool rollBack(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
    bool rollBackAll(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw=true);

    bool redoAll(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw=true);

    void clear();
    void cleanAfterSceneRecover();
    bool redo(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec);
    bool setUndoLimit(int maxRecordNum);
    int getCanUndoNum();
    int getCanRedoNum();
    int getCanHistoryUndoNum();
    int getCanHistoryRedoNum();
    bool pushOperatorToHistory(GeomTriangles& baseTriGeoOld,GeomTriangles& baseTriGeoNew);
    bool getUndoRedoScene(UndoRedoScene& undoRedoScene);
    bool setUndoRedoScene(UndoRedoScene& undoRedoScene);
    bool updateIdAfterSceneRecover(SceneOldIdToNew& sceneOldIdToNew);

    bool visiteConfigRedoUndo();
private:
    bool copyNodeMyToNodeRecord(NodeMy* nodeMy,std::map<int,int>& nodeMyIdToRecordIdMap,NodeRecord* nodeRecord);
    bool filterOneStepRecord(OneStepRecord& oneStepRecord);
    bool filterPreAfterDataRecord2(PreAfterDataRecord& preAfterDataRecord);
    bool filterPreAfterDataRecord3(PreAfterDataRecord& preAfterDataRecord);
    bool filterPreAfterDataRecord(PreAfterDataRecord& preAfterDataRecord);

    bool deleteTreeRecord(TreeRecord* treeRecord);

    bool deleteCrossBarRecord(CrossBarRecord* treeRecord);
    void deleteOneTree(TreeMy* tree);
    void deleteCrossBar(CrossBarMy* crossBarMy);
    TreeMy* exchangeToTreeMyData(TreeRecord* treeRecord);
    bool createNodeMyWithLinkRelation(NodeRecord*  nodeRecord,std::map<int,int>& RecordIdToNodeMyIdMap,NodeMy* nodeMy);
    bool createNodeMy(NodeRecord*& nodeRecord,std::map<int,int>& recordIdToNodeMyIdMap,NodeMy*& nodeMy);
    bool copyNodeRecordToNodeMy(NodeRecord* nodeRecord,std::map<int,int>& recordIdToNodeMyIdMap,NodeMy* nodeMy);
    CrossBarMy* exchangeToCrossBarMyData(CrossBarRecord* crossBarRecord);
    bool copyToRedo(OneStepRecord& oneStepRecord);
    bool copyToRedoHistory(OneStepRecord& oneStepRecord);
    bool copyToUndo(OneStepRecord& oneStepRecord);
    bool copyToUndoHistory(OneStepRecord& oneStepRecord);
    bool copyOneStepRecord(OneStepRecord& oneStepRecord,OneStepRecord& oneStepRecordOut);
    TreeRecord* copyTreeRecord(TreeRecord* treeRecord);
    CrossBarRecord* copyCrossBarRecord(CrossBarRecord* crossBarRecord);
    bool createNodeRecordWithLinkRelation(NodeRecord* nodeRecordIn,std::map<int,int>& nodeRecordIdToRecordIdMap,NodeRecord*& nodeRecord);
    bool createNodeRecord(NodeRecord* nodeRecordIn,std::map<int,int>& nodeRecordInIdToRecordIdMap,NodeRecord*& nodeRecord);
    bool copyNodeRecordToNodeRecord(NodeRecord* nodeRecordIn,std::map<int,int>& nodeRecordInIdToRecordIdMap,NodeRecord* nodeRecord);
    void clearRedoRecord();
    void clearRedoHistoryRecord();
    void clearUndoHistoryRecord();
    bool rollBackOneStepRecord(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw=true);
    bool rollBackOneStepRecordOld(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw=true);

    void clearUndoRecord();
    void clearUndoBuffRecord();
    bool redoOneStepRecord(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw=true);

    bool redoOneStepRecordOld(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw=true);
    void deepClearRecordVec(std::vector<OneStepRecord>& recordVec);
    bool exchangeStepToScene(std::vector<OneStepRecord>& step,std::vector<OneStepRecordScene>& stepScene);
    bool exchangeSceneToStep(std::vector<OneStepRecordScene>& stepSceneIn,std::vector<OneStepRecord>& stepOut);



private:
    TreeSupportDrawHelper* drawHelper;


    //使用者备份的数据可能并没有关联起来使用，导致存在一直没有释放的内存，需要做检查，对于没用到的node,tree进行释放。简化使用redoun的规则。需要做内存管理
    std::map<int,NodeRecord*> m_idToRecordNodeMap; //通过id 快速找到对应node地址
    std::map<int,TreeRecord*> m_idToRecordTreeMap;
    std::map<int,CrossBarRecord*> m_idToRecordCrossBarMap;

    std::map<int,NodeMy*>* m_idToNodeMapPtr;
    std::map<int,TreeMy*>* m_idToTreeMapPtr;
    std::map<int,CrossBarMy*>* m_idToCrossBarMapPtr;
    int* m_baseConfigIdPtr;
    int* m_baseConfigIdPrePtr;
    std::vector<OneStepRecord> operatorBufferRecord;//进入手动编辑后的局部 undo 栈

    std::vector<OneStepRecord> operatorRecord;//进入手动编辑后的局部 undo 栈,但最多存放m_maxRollbackNum条，超出后会把早期的操作记录转存到 operatorBufferRecord
    std::vector<OneStepRecord> redoRecord; //进入手动编辑后的局部 redo 栈

    std::vector<OneStepRecord> redoHistoryRecord; //手动编辑之外的 redo栈，手动编辑内部的操作会压缩成这一条记录
    std::vector<OneStepRecord> operatorHistoryRecord;//手动编辑之外的 undo栈，手动编辑内部的操作会压缩成这一条记录



    int m_maxRollbackNum;
};

#endif
