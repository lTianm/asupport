#ifndef TREESUPPORTMODEL_H
#define TREESUPPORTMODEL_H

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

using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

class TreeMy;

class  TreeSupportModel
{
public:



    TreeSupportModel()
    {
        isNeedStop=false;
    };
      bool  buildSpaceRelation(GeomTrianglesType type);
      bool  setModelWithException(const AnycubicSupport::SupportModelType &model,bool isRecoverScene = false);
      bool  setCloneModelWithException();
      void clearMode();
      void setStop(bool isNeedStopTemp);
      void isNeedInterupWithSave();
      bool  initSupportByMesh(MyMesh& mesh,GeomTrianglesType meshType,int loopCnt,int stepProgress);
      bool setProcessCallBack(ProgressCallback callbackFun);
      bool setProcessCallBack(ProgressCallbackWithReturn callbackFun);
      bool  caculateTip(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipV);
      bool  caculateAddNewTip(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipV);



public:
    ////////////////生成树 start
    TreeSupportCollisionHelper collisionCheckHelpler;


   std::map<GeomTrianglesType,MyMesh> m_meshMap;
    std::map<GeomTrianglesType,QMatrix4x4> m_meshMatrixMap;
    std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle>> m_upFaceSMap;
   std::map<GeomTrianglesType, std::map<int,int>> m_triIndexToFaceIDMapS;
   std::map<GeomTrianglesType, std::map<int,int>> m_faceIDToTriIndexMapS;

   std::set<std::vector<OpenMesh::FaceHandle>> m_supportFaceVV;
   std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> m_supportEdgeVV;
   std::vector<OpenMesh::VertexHandle> m_supportVertV;
   std::vector<std::vector<OpenMesh::FaceHandle>> m_supportLowestFaceVV;
   std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> m_lowestVertToRangeFaceMap;
   std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> m_lowestLinesToRangeFaceMap;
   std::vector<LowestFaceAreaDescribe> m_supportLowestFaceDesV;

   std::vector<std::pair<SupportTipWithRelation,SupportTip>> m_supportTipDescV;
   std::map<int,SupportTip> m_idToSupportTipMap;
   std::vector<std::pair<SupportTipWithRelation,int>> m_supportTipDesc2V; //int 是 supportTipId
   VertLineFaceRelation m_spaceRelation;
   OpenMesh::Vec3d boundMinP;
   OpenMesh::Vec3d boundMaxP;
   bool isNeedStop;
   GridVoxel* m_gridVoxel; //暂时没用上
public:
   ProcessManager processManeger; //mode 有自己独立的进度，支撑模块也有自己独立的进度，因为mode模块可以被过个支撑模块共享一份，必须做到进度独立
   TreeSupportSearchTip tipSearchHelpler;

};

#endif //
