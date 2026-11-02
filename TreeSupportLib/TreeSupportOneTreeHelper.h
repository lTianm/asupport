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
    void initTreeSupportOneTreeHelper(TreeSupportCollisionHelper* collisionCheckHelplerTemp,std::map<int,TreeMy*>* m_idToTreeMapPtr,std::map<int,NodeMy*>* idToNodeMapPtr,std::mutex* supportLibMutexPtr);
    int createOneTree(MyMesh& mesh,bool isDecreaseAntiCollision, const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave = true);
    int createOneTreeUpdate(MyMesh& mesh,int searchTreeTye,bool isDecreaseAntiCollision,const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave = true);
    int createOneTreeUpdateNew(MyMesh& mesh,int searchTreeTye,bool isDecreaseMinDownLinkEnableLen,bool isDecreaseAntiCollision,const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave=true);
    int searchUplink(MyMesh& mesh,AnycubicSupport::TreeSupportConfig::ConnectTipType type,float supportUpLinkUpCircleR ,float supportUpLinkDownCircleR,float trunckMaxCircleR,const SupportTip& supportTip,float supportUpLinkLength,Traits::Point& upLinkDowmPRes,std::vector<Traits::Point>& noTrunckCheckLowestUplinkDownV,std::vector<Traits::Point>& allNoTrunckCheckLowestUplinkDownVOut);

    int createOneTree_OneLine(MyMesh& mesh,int searchTreeTye,bool isDecreaseAntiCollision,const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave= true);

    bool createDownLink(MyMesh& mesh,bool isDecreaseAntiCollision,Traits::Point trunckDownP,float trunckLen,bool& isAdaptivePara,float& scale,Traits::Point& bottomP);
    bool createDownLinkUpdate(MyMesh& mesh,int searchTreeTye,bool isDecreaseAntiCollision,Traits::Point trunckDownP,float trunckLen,bool& isAdaptivePara,float& scale,Traits::Point& bottomP);

    int createVerticalTrunck(MyMesh& mesh,bool isDecreaseAntiCollision,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& trunckDownPointOut,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale);
    int createVerticalTrunckUpdate(MyMesh& mesh,int searchTreeTye,bool isDecreaseAntiCollision,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& trunckDownPointOut,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale);

    int createVerticalTrunck_old(MyMesh& mesh,bool isDecreaseAntiCollision,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& trunckDownPointOut,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale);
    bool getOriginalTreeDataBeforeLinkCal(const SupportTip& supportTip, Traits::Point upLinkUpP,Traits::Point bottomPoint,Traits::Point trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeDataOut);
    bool getOriginalTreeDataAfterLinkCal(const SupportTip& supportTip, Traits::Point upLinkUpP,Traits::Point upLinkDownP,Traits::Point bottomPoint,Traits::Point trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeDataOut);
    bool allocationTreeMemory(OriginalTreeDataMy& treeDataOut,TreeMy*& tree,bool isNeedSave);
    bool checkVerticalTrunckCollision(MyMesh& mesh,bool isDecreaseAntiCollision,TreeMy*& tree,DrawTreePara& para,int& type,Traits::Point& newBottomPt);
    bool reinforceSingleTree(MyMesh& mesh,TreeMy* treeIn,TreeMy*& reinforceTree,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVec,bool isPreview=false);
    bool doubleReinforceSingleTree(MyMesh& mesh,TreeMy* treeIn,std::vector<TreeMy*>& reinforceTreeV,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVec,bool isPreview);

    int createSingleTreeStrategy(MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTip,TreeMy*& tree,    bool& isAdaptivePara,
                                 float& scale,
                                 float& upLinkScale,bool isPreview);
    int createSingleTreeStrategyUpdate(MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTip,TreeMy*& tree,    bool& isAdaptivePara,
                                       float& scale,
                                       float& upLinkScale,bool isPreview);
    void oneTreeHelperClear();


private:
    bool connectReinforceTree(MyMesh& mesh,TreeMy* treeIn,TreeMy* reinforceTree,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVec);
    void testIdNode();
    bool searchOneLineUplinkDownLink(MyMesh& mesh,bool isDecreaseAntiCollision,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical);
    bool searchOneLineUplinkDownLink2(MyMesh& mesh,bool isDecreaseAntiCollision,const SupportTip& supportTip,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical);
    bool searchOneLineUplinkDownLink2Test(MyMesh& mesh,bool isDecreaseAntiCollision,const SupportTip& supportTip,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical);

    bool getOneLineUplinkDownLink(const SupportTip& supportTip,Traits::Point upLinkUpP,Traits::Point bottomPoint, bool isGround, bool isVertical,OriginalTreeDataMy& treeData);


public:
    std::vector<QVector3D> m_CreateTreeFail_errorCode3_PointVec;
    std::vector<QVector3D> m_CreateTreeFail_errorCode1_PointVec;
    std::vector<std::pair<int,int>> m_errcodeTipIdVec;
    TreeSupportCollisionHelper* collisionCheckHelpler;
    std::map<int,NodeMy*>* m_idToNodeMapPtr;
    std::vector<int> m_idToNodeMapSizeVec;
    std::map<int,TreeMy*>* m_idToTreeMapPtr;
    std::mutex mutex;
    std::mutex* m_supportLibMutexPtr;



};

#endif
