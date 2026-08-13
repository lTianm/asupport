#ifndef TREESUPPORTSCENEHELPER_H
#define TREESUPPORTSCENEHELPER_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportDrawHelper.h"
#include "TreeSupportOneTreeHelper.h"




using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

class TreeMy;


///////////////////////////////


class  TreeSupportSceneHelper
{
public:
     void initTreeSupportSceneHelper(std::map<int,TreeMy*>* idToTreeMapIn,std::map<int,NodeMy*>* idToNodeMapIn,
                             std::map<int,CrossBarMy*>* idToCrossBarMapIn, std::map<GeomTrianglesType, MapVec>* triIndexToFaceIDMapSIn,
                                      std::map<GeomTrianglesType,MyMesh>* meshMapIn,
                                      std::map<int,SupportTip>* idToSupportTipMapIn,
                                      TreeSupportDrawHelper* drawHelperIn,
                                    std::map<GeomTrianglesType, MapVec>* faceIDToTriIndexMapSIn, std::vector<QVector3D>* modelPrjPts,std::vector<QVector3D>* holePrjPts,int* baseConfigPtr,std::array<float, 16>* invertMatPtr,int* modelConfigIdPtrIn
                             )
    {
         m_idToTreeMapPtr = (idToTreeMapIn);
        m_idToNodeMapPtr = (idToNodeMapIn);
         m_idToCrossBarMapPtr = (idToCrossBarMapIn);
        m_triIndexToFaceIDMapSPtr = (triIndexToFaceIDMapSIn);
         m_meshMapPtr = (meshMapIn);
        m_idToSupportTipMapPtr = (idToSupportTipMapIn);
         drawHelperPtr = (drawHelperIn);
        m_faceIDToTriIndexMapSPtr = faceIDToTriIndexMapSIn;
         m_modelConfigIdPtr = modelConfigIdPtrIn;
         m_modelPrjPts = modelPrjPts;
         m_holePrjPts = holePrjPts;
         m_baseConfig = baseConfigPtr;
         m_invertMat = invertMatPtr;
        //m_baseConfig = -1;
        //m_invertMat = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
     }

    bool getSupportScene(AnycubicSupport::TreeGroup& treeDataOut);
    bool getSupportScene(std::string& treeDataJsonOut,EntityListImf& supportTriOutImf);
    bool getSupportScene(std::string& treeDataOut,EntityList& supportTriOut) ;
    bool getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut,EntityListImf& supportTriOutImf,AnycubicSupport::TreeGroup& treeDataOut, bool isNeedDrawTri=true);

    bool  setSupportScene(AnycubicSupport::TreeGroup& treeDataIn);
    bool  setSupportScene(bool isNeedIdMap,std::string& treeDataIn,SceneOldIdToNew& sceneOldIdToNew);
    bool  setSupportScene(bool isNeedIdMap,AnycubicSupport::TreeGroup& treeDataIn,SceneOldIdToNew& sceneOldIdToNew);
    std::string generateJson(AnycubicSupport::TreeGroup& treeDataOut);

    void  setBaseConfigId(int id){*m_baseConfig = id;};
    int   getBaseConfigId(){return *m_baseConfig;}

    void  setInvertMat(std::array<float, 16> &mat){*m_invertMat = mat;}
    std::array<float, 16> getInvertMat(){return *m_invertMat;}
private:
    bool  recoverScene(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config,EntityList& entityList);
    bool  setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config); //config id list
    bool  setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config,std::map<int,SupportTip>& supportTipMapTemp);
    bool  getTreeGroupsOld(AnycubicSupport::TreeGroup& treeDataOut,AnycubicSupport::SupportConfigGroup& config) ;


    bool parseJson(std::string jsonStr, AnycubicSupport::TreeGroup& treeDataOut);
    void generateJson4(AnycubicSupport::TreeGroup& treeDataOut);

private:
    std::map<int,TreeMy*>* m_idToTreeMapPtr;
    TreeSupportDrawHelper* drawHelperPtr;
    std::map<int,CrossBarMy*>* m_idToCrossBarMapPtr;
    std::map<int,SupportTip>* m_idToSupportTipMapPtr;
    std::map<GeomTrianglesType, MapVec>* m_triIndexToFaceIDMapSPtr;
    std::map<int,NodeMy*>* m_idToNodeMapPtr; //通过id 快速找到对应node地址
    std::map<GeomTrianglesType,MyMesh>* m_meshMapPtr;
    std::map<GeomTrianglesType, MapVec>* m_faceIDToTriIndexMapSPtr; //std::map<GeomTrianglesType, std::map<int,int>>*
    int* m_modelConfigIdPtr;

    int* m_baseConfig;
    std::vector<QVector3D>* m_modelPrjPts;
    std::vector<QVector3D>* m_holePrjPts;
    std::array<float, 16>* m_invertMat;



};

#endif //
