#ifndef TREESUPPORTDRAWHELPER_H
#define TREESUPPORTDRAWHELPER_H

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

class TreeSupportDrawHelper
{
public:
    TreeSupportDrawHelper()
    {
        tipSearchHelpler = nullptr;
    }
    void initTreeSupportDrawHelper(TreeSupportSearchTip* tipSearchHelpler);

    bool calDrawtreePara(TreeMy* tree,int configId,bool isAdaptivePara,float scale,bool isSaveRetrogradeScale,DrawTreePara& para);
    bool calDrawtreeParaUpdate(TreeMy* tree,int configId,bool isAdaptivePara,float scale,bool isSaveRetrogradeScale,DrawTreePara& para);

    bool drawTree(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut);
    bool drawTree(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut,TreeEntityImf& supportTreeImfOut,bool isNeedDrawTri=true);
    bool drawTreeUpdate(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut,TreeEntityImf& supportTreeImfOut,bool isNeedDrawTri=true);

    bool drawTree_old(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut);
    static bool writeTreeEntityList(TreeEntityList& treeEntityList,std::string path);
    bool writeTreeEntityListToModel(TreeEntityList& treeEntityList,QList<GeomTriangle>& originModel);

    bool writeCrossBarEntityList(CrossBarEntityList& crossBarEntityList,std::string path);
    bool writeCrossBarEntityListToModel(CrossBarEntityList& crossBarEntityList,QList<GeomTriangle>& originModel);

    bool writeSupportBase(GeomTriangles& geoTriList,std::string path);
    bool writeSupportBaseToModel(GeomTriangles& geoTriList, QList<GeomTriangle>& originModel);

    bool drawConnectBranch(std::map<int,CrossBarMy*>& idToCrossBarMap, CrossBarEntityList& crossBarEntityListOut);
    bool drawConnectBranch(CrossBarMy* crossBar, CrossBarEntityList& crossBarEntityListOut);
    bool drawConnectBranch(std::map<int,CrossBarMy*>& idToCrossBarMap, CrossBarEntityList& crossBarEntityListOut,CrossBarEntityListImf& crossBarEntityListImfOut,bool isNeedDraw=true);


    bool drawCone( float downR,Traits::Point downCenter,float upR,Traits::Point upCenter,int port,GeomTriangles& cone,bool isNeedDrawTri=true);
    bool drawTreeLine(TreeMy* tree,std::vector<QVector3D>& linePoint);
    bool drawSphere(Traits::Point center, float radius,GeomTriangles& sphere,bool isNeedDrawTri=true);
    bool drawPartSphere(Traits::Point fn1,Traits::Point fn2, float radius1,float radius2,Traits::Point center,int port,GeomTriangles& sphere,bool isNeedDrawTri=true);

    bool drawAllTree(std::map<int,TreeMy*>& m_idToTreeMap,TreeEntityList& treeEntityList);
    bool drawTreeVec(std::vector<TreeMy*>& treeVec,TreeEntityList& treeEntityList);

    bool testDrawPartSphere();
    bool drawConnectBranch(CrossBarMy* crossBar, CrossBarEntityList& crossBarEntityListOut,CrossBarEntityListImf& crossBarEntityListOutImf,bool isNeedDraw=true);

private:
    bool drawPartSphere(Traits::Point dir, Traits::Point fn2,Traits::Point center, float radius, float angle,int port,GeomTriangles& sphere);

public:
    TreeSupportSearchTip* tipSearchHelpler;
};

#endif
