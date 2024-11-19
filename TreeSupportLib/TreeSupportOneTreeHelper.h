#ifndef TREESUPPORTONETREEHELPER_H
#define TREESUPPORTONETREEHELPER_H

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
#include "TreeSupportConfigHelper.h"
#include "TreeSupportCollisionHelper.h"
#include <mutex>
#include <QMutexLocker>
class TreeSupportOneTreeHelper
{
public:
    void initTreeSupportOneTreeHelper(TreeSupportCollisionHelper* collisionCheckHelplerTemp,std::map<int,TreeMy*>* m_idToTreeMapPtr,std::map<int,NodeMy*>* idToNodeMapPtr,std::map<int,NodeMy*>* idToNodeMapLibTestPtr,std::mutex* supportLibMutexPtr);
    int createOneTree(MyMesh& mesh,bool isDecreaseAntiCollision, const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave = true);
    bool createDownLink(MyMesh& mesh,bool isDecreaseAntiCollision,OpenMesh::Vec3d trunckDownP,float trunckLen,bool& isAdaptivePara,float& scale,OpenMesh::Vec3d& bottomP);
    int createVerticalTrunck(MyMesh& mesh,bool isDecreaseAntiCollision,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,OpenMesh::Vec3d trunckUpPoint,OpenMesh::Vec3d& trunckDownPointOut,OpenMesh::Vec3d& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale);
    int createVerticalTrunck_old(MyMesh& mesh,bool isDecreaseAntiCollision,bool isFromUpLinkUp,OpenMesh::Vec3d trunckUpPoint,OpenMesh::Vec3d& trunckDownPointOut,OpenMesh::Vec3d& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale);
    bool getOriginalTreeDataBeforeLinkCal(const SupportTip& supportTip, OpenMesh::Vec3d upLinkUpP,OpenMesh::Vec3d bottomPoint,OpenMesh::Vec3d trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeDataOut);
    bool getOriginalTreeDataAfterLinkCal(const SupportTip& supportTip, OpenMesh::Vec3d upLinkUpP,OpenMesh::Vec3d upLinkDownP,OpenMesh::Vec3d bottomPoint,OpenMesh::Vec3d trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeDataOut);
    bool allocationTreeMemory(OriginalTreeDataMy& treeDataOut,TreeMy*& tree,bool isNeedSave);
    bool checkVerticalTrunckCollision(MyMesh& mesh,bool isDecreaseAntiCollision,TreeMy*& tree,DrawTreePara& para,int& type,OpenMesh::Vec3d& newBottomPt);
    bool reinforceSingleTree(MyMesh& mesh,TreeMy* treeIn,TreeMy*& reinforceTree,std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>>& crossBarDataVec);
private:
    bool connectReinforceTree(MyMesh& mesh,TreeMy* treeIn,TreeMy* reinforceTree,std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>>& crossBarDataVec);
    void testIdNode();

public:
    std::vector<QVector3D> m_CreateTreeFail_errorCode3_PointVec;
    std::vector<QVector3D> m_CreateTreeFail_errorCode1_PointVec;
    std::vector<std::pair<int,int>> m_errcodeTipIdVec;
    TreeSupportCollisionHelper* collisionCheckHelpler;
    std::map<int,NodeMy*>* m_idToNodeMapPtr;
    std::map<int,NodeMy*> m_idToNodeMapTest;
    std::map<int,NodeMy*> m_idToNodeMapTest2;
    std::map<int,NodeMy*>* m_idToNodeMapLibTestPtr;
    std::vector<int> m_idToNodeMapSizeVec;
    std::map<int,TreeMy*>* m_idToTreeMapPtr;

    std::mutex mutex;

    std::mutex mutexTemp;

    QMutex mutexQ;

    std::mutex* m_supportLibMutexPtr;


    int size1 = 0;
    int size2 = 0;
    int size3 = 0;
    int size4 = 0;
    int size5 = 0;
    int size6 = 0;
    int size7 = 0;

    int size21 = 0;
    int size22 = 0;
    int size23 = 0;
    int size24 = 0;
    int size25 = 0;
    int size26 = 0;
    int size27 = 0;

};

#endif
