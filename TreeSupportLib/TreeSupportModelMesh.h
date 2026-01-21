#ifndef TREESUPPORTMODELMESH_H
#define TREESUPPORTMODELMESH_H

#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include <QMatrix4x4>
#include "TreeSupportCollisionHelper.h"
#include "Mesh/ProcessManager.h"
#include "voxelGrid/VoxelGrid.h"

using namespace  TreeSupportDef;
using namespace  AnycubicSupport;
class  TreeSupportModelMesh
{
public:
    TreeSupportModelMesh()
    {
        isExchangeTriToMesh = false;
        isNeedStop = false;
    }
    void getAvoidFaceIdVec(std::vector<int>& faceIndexVecIn,std::vector<int>& faceIdVecOut);
    bool setModelMesh(const AnycubicSupport::SupportModelType &modelVec);
    void  setModelTriData(const AnycubicSupport::SupportModelType &modelVec);
    void clearModeMesh();
    bool setProcessCallBack(ProgressCallback callbackFun);
    bool setProcessCallBack(ProgressCallbackWithReturn callbackFun);
private:
    bool isStopMeshSet();


public:
    TreeSupportCollisionHelper collisionCheckHelpler;
    std::map<GeomTrianglesType,MyMesh> m_meshMap;
    std::map<GeomTrianglesType,QMatrix4x4> m_meshMatrixMap;

    //std::map<GeomTrianglesType, std::map<int,int>> m_triIndexToFaceIDMapS;
    //std::map<GeomTrianglesType, std::map<int,int>> m_faceIDToTriIndexMapS;

    std::map<GeomTrianglesType, std::vector<std::pair<int,int>>> m_triIndexToFaceIDMapSC;
    std::map<GeomTrianglesType, std::vector<std::pair<int,int>>> m_faceIDToTriIndexMapSC;

    std::vector<float>     m_triVertsVec;
    std::vector<int>     m_triFaceVec;
    AnycubicSupport::SupportModelType m_modelVec;
    bool isExchangeTriToMesh;
     ProcessManager processManeger;
    bool isNeedStop;

};


#endif //
