#ifndef TREESUPPORTMODEL_H
#define TREESUPPORTMODEL_H

#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include <QMatrix4x4>
#include "TreeSupportSearchTip.h"
#include "TreeSupportCollisionHelper.h"
#include "Mesh/ProcessManager.h"
#include "voxelGrid/VoxelGrid.h"
#include "TreeSupportModelMesh.h"

using namespace  TreeSupportDef;
using namespace  AnycubicSupport;


struct SupportTipScene{
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;
    std::map<int,SupportTip> idToSupportTipMap;
    std::map<int,std::pair<bool,float>> tipThicknessMap;
    std::map<int,int> supoortTipIdToNewFaceIndexMap;

};

class  TreeSupportModel
{
public:
    TreeSupportModel()
    {
        modelMeshPtr = std::make_shared<TreeSupportModelMesh>();
        isFinishCaculateWhenSceneRecover = false;
        m_modelId = createModelID();
        m_modelConfigId = -1; //初始化一个model 对象时，默认的配置为 -1
        isDoSearchFeatureAgainWhenAddTree = false;
    };
      bool  buildSpaceRelation(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap);
    bool buildSpaceRelationMerge(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap);

      bool  setModelWithException(const AnycubicSupport::SupportModelType &model,bool isNeedClearModel=true,bool isRecoverScene = false);
      bool  setCloneModelWithException();
      void clearMode();
      void clearModeFeatrue();
      void  clearModeByCancelAddTree();

      int getModeId();
      void setStopFlag(bool isNeedStopTemp);
      bool  calcuModelFeatrueWithException(bool isNeedClearModelFeatrue,bool isRecoverScene);
      bool  initSupportByMesh(MyMesh& mesh,GeomTrianglesType meshType,int loopCnt,int stepProgress);
      bool setProcessCallBack(ProgressCallback callbackFun);
      bool setProcessCallBack(ProgressCallbackWithReturn callbackFun);
      bool setProcessCallBack(ProgressCallback callbackFunOld,ProgressCallbackWithReturn callbackFun);

      bool  caculateTipNew(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipV);
      bool  caculateTipNewMerge(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipV);

      bool  caculateAddNewTipMerge(MyMesh& mesh,GeomTrianglesType type,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipVFilter);
      bool  caculateAddNewTip(MyMesh& mesh,GeomTrianglesType type,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipV);
      void  getSupportTipScene(SupportTipScene& supportTipSceneOut)
      {
          supportTipSceneOut.idToSupportTipMap = m_idToSupportTipMap;
          supportTipSceneOut.supportTipDescV = m_supportTipDescV;
          supportTipSceneOut.tipThicknessMap = tipSearchHelpler.m_tipThicknessMap;
          supportTipSceneOut.supoortTipIdToNewFaceIndexMap = m_supoortTipIdToNewFaceIndexMap;


      }
      void  setSupportTipScene(SupportTipScene& supportTipSceneIn)
      {
          m_idToSupportTipMap = supportTipSceneIn.idToSupportTipMap;
          m_supportTipDescV = supportTipSceneIn.supportTipDescV;
          tipSearchHelpler.m_tipThicknessMap = supportTipSceneIn.tipThicknessMap;
          m_supoortTipIdToNewFaceIndexMap = supportTipSceneIn.supoortTipIdToNewFaceIndexMap;
      }
      bool calAreaBelowHorizontalLine(MyMesh& mesh,OpenMesh::VertexHandle lowestVert,int lowestVertIndex,int i,float zPlane,float& areaOut,float& maxDegreeDownAreaOut,std::vector<OpenMesh::FaceHandle>& areaFaceVOut);
      bool isDunPaiClass(MyMesh& mesh,OpenMesh::VertexHandle lowestVert,int vertCntIndex,std::vector<OpenMesh::FaceHandle>& areaFaceVOut,float& zPlaneHOut);
      bool  getPartAreaFeature(MyMesh& mesh,GeomTrianglesType meshType,bool isAllAreaFaceNeedSupport,std::vector<int>& areaFaceIndexV,std::vector<OpenMesh::FaceHandle>& supportAndLowestFaceS,std::vector<OpenMesh::FaceHandle>& supportFaceS,std::vector<OpenMesh::FaceHandle>& lowestFaceS,std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceS,std::vector<OpenMesh::FaceHandle>& upFaceS, std::map<int,int>& faceTextureMapOut);
      bool  caculatePartAreaNewTip(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipVFilter);
      bool  caculatePaintLineNewTip(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,std::vector<std::pair<int,QVector3D>>& partPaintLineTipV,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipVFilter,bool isPreview=false);

      bool updatePartSupportTipDescToWholeDesc(std::vector<SupportTip>& supportTipVFilter,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescVFilterOut);
      bool updatePartSupportTipDescToWholeDescForPaintLineSupport(std::vector<SupportTip>& supportTipVFilter,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescVFilterOut);

      bool updateSuppotTipFaceIndexOld(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap);

      bool updateSuppotTipFaceIndex(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap);
      bool  updateSupportTipAndDescImf(std::map<int,SupportTip>& idToSupportTipMapIn);
      bool  updateSupportTipImf(std::map<int,SupportTip>& idToSupportTipMapIn);




      static int createModelID();
  private:

      bool  updateSupportTipFaceId();
      bool updateSupportTipDesc(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap);
      bool updateSupportTipDescMerge(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap);
      bool calSupportTipAtrr(MyMesh& mesh,int faceId,SupportTip& tipInOut);
      bool calSupportTipAtrrMerge(MyMesh& mesh,int faceId,SupportTip& tipInOut);
      bool filtePartAreaSamplingTip(std::map<int,std::vector<QVector3D>>& faceToSeedTipsMapIn,float error,std::vector<SupportTip>& faceSamplingPointV,std::map<int,std::vector<QVector3D>>& faceToValidSamplingTipsMapOut);



public:
    ////////////////生成树 start
    //TreeSupportCollisionHelper collisionCheckHelpler;
   //std::map<GeomTrianglesType,MyMesh> m_meshMap;
   // std::map<GeomTrianglesType,QMatrix4x4> m_meshMatrixMap;
   //std::map<GeomTrianglesType, std::map<int,int>> m_triIndexToFaceIDMapS;
   //std::map<GeomTrianglesType, std::map<int,int>> m_faceIDToTriIndexMapS;

   std::shared_ptr<TreeSupportModelMesh> modelMeshPtr;
    //数据上并没有记录低于最小面积参数的支撑区域，所以手动划线到这个区域时，生成的支撑无法参与锚点互斥，或者是否可以作为其他类型的支撑属性，对这类特殊的支撑统一做锚点互斥。
    //划线会画到极小面积区域，所以还是会用到这类数据的，所以至少极小面积区域需要记录保存的。m_belowMinAreaSupportFaceSet 存放了这类数据
   std::set<std::vector<OpenMesh::FaceHandle>> m_supportFaceVV;
   std::set<std::vector<OpenMesh::FaceHandle>> m_supportAndLowestFaceVV;
   std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> m_supportEdgeVV;
   std::vector<OpenMesh::VertexHandle> m_supportVertV;
   std::vector<std::vector<OpenMesh::FaceHandle>> m_supportLowestFaceVV;
   std::vector<std::vector<OpenMesh::FaceHandle>> m_bigDegreeDownFaceVV;
   std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> m_lowestVertToRangeFaceMap;
   std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> m_lowestLinesToRangeFaceMap;
   std::vector<LowestFaceAreaDescribe> m_supportLowestFaceDesV;
   std::vector<std::vector<OpenMesh::FaceHandle>> m_supportDunPaiFaceVV;

   std::set<OpenMesh::FaceHandle> m_belowMinAreaSupportFaceSet;
   std::set<OpenMesh::FaceHandle> m_belowMinAreaSupportAndLowestFaceSet;
   std::set<OpenMesh::FaceHandle> m_belowMinAreaLowestFaceSet;
   std::map<int,std::vector<OpenMesh::VertexHandle>> m_lowestFaceAreaFilterLowestVertMap;


   //这两个关于锚点的信息，在多次撤销后重新setmode时目前会因为创建了新的model 导致被清空，从而破坏了数据的协调性。如何解决？

   //认真考虑是否把这两个变量当成零时变量，否则各种场景下要维护它们实在太复杂，需要时临时提取计算得到这两个数据？？？？？
   std::vector<std::pair<SupportTipWithRelation,SupportTip>> m_supportTipDescV; //动态调整支撑点位置，手动添加支撑，没有去绑定支撑点与空间的关系？？？后面需要改进
   std::map<int,SupportTip> m_idToSupportTipMap; //手动支撑添加时不会用到这个变量， setmodel 操作时会用这个变量判断是否有现存的支撑，有的话则需要更新这个支撑中的faceindex，faceid，
   std::map<int,int> m_supoortTipIdToNewFaceIndexMap;

   VertLineFaceRelation m_spaceRelation;
   bool isFinishCaculateWhenSceneRecover;


   Traits::Point boundMinP;
   Traits::Point boundMaxP;
   GridVoxel m_gridVoxel; //暂时没用上
public:
   ProcessManager processManeger; //mode 有自己独立的进度，支撑模块也有自己独立的进度，因为mode模块可以被过个支撑模块共享一份，必须做到进度独立
   TreeSupportSearchTip tipSearchHelpler;
   int m_modelId;
   static int ms_modelId;
   static std::mutex modelIdMutex;

   int m_modelConfigId;
   bool isDoSearchFeatureAgainWhenAddTree;

   //std::vector<float>     m_triVertsVec;
   //std::vector<int>     m_triFaceVec;
   //AnycubicSupport::SupportModelType m_modelVec;


};

#endif //
