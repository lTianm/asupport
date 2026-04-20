#include "TreeSupportModelMesh.h"
#include "TreeSupportLibExport.h"
#include "TreeSupportConfigHelper.h"
#include <QMatrix4x4>
#include "Mesh/IO/IO.h"
#include "Utils/CustomUtils.h"
#include "Mesh/ProcessManager.h"
#include "StructImpTreeSupportDef.h"
#include "voxelGrid/VoxelGrid.h"




bool TreeSupportModelMesh::setProcessCallBack(ProgressCallback callbackFun)
{
    processManeger.init(callbackFun);
    return true;
}
bool TreeSupportModelMesh::setProcessCallBack(ProgressCallbackWithReturn callbackFun)
{
    processManeger.init(callbackFun);
    return true;
}
void TreeSupportModelMesh::clearModeMesh()
{
    m_meshMatrixMap.clear(); //需要看具体需求，先清空
    m_meshMap.clear();
    m_triIndexToFaceIDMapS.clear();
    m_faceIDToTriIndexMapS.clear();
}
void  TreeSupportModelMesh::setModelTriData(const AnycubicSupport::SupportModelType &modelVec)
{
    m_triVertsVec.clear();
    m_triFaceVec.clear();
    m_modelVec.clear();
    for(const GeomTrianglesPtr& ele:modelVec)
    {
        m_triVertsVec.resize(ele.vertsCount*3);
        m_triFaceVec.resize(ele.faceCount*3);
        float* vertAdr = m_triVertsVec.data();
        int* faceAdr = m_triFaceVec.data();
        memcpy(vertAdr,ele.vertsPtr,ele.vertsCount*3*sizeof(float));
        memcpy(faceAdr,ele.facesPtr,ele.faceCount*3*sizeof(int));
        AnycubicSupport::GeomTrianglesPtr temp={ele.meshType,ele.meshMatrix,vertAdr,ele.vertsCount,faceAdr,ele.faceCount};
        m_modelVec.push_back(std::move(temp));
    }
}
bool TreeSupportModelMesh::isStopMeshSet()
{
    if(!processManeger.isNeedStop)
    {
        if(processManeger.setModelIng())
        {
            processManeger.setStopFlag(true);
            return true;
        }
    }
    else
        return true;

    return false;
}
void TreeSupportModelMesh::getAvoidFaceIdVec(std::vector<int>& faceIndexVecIn,std::vector<int>& faceIdVecOut)
{
    static int avoidFaceAreaCnt = 0;
    avoidFaceAreaCnt++;
    if(m_triIndexToFaceIDMapS.find(MAIN_MESH) != m_triIndexToFaceIDMapS.end())
    {
        for(auto& faceIndexTemp:faceIndexVecIn)
        {
            auto itr = m_triIndexToFaceIDMapS[MAIN_MESH].find(faceIndexTemp);
            if(itr != m_triIndexToFaceIDMapS[MAIN_MESH].end())
            {
                faceIdVecOut.push_back(itr->second);
            }
        }
    }
    std::sort(faceIdVecOut.begin(),faceIdVecOut.end());

#ifdef NEED_MODELOUT
    std::vector<OpenMesh::FaceHandle> faceVec;
    for(auto& faceId: faceIdVecOut)
    {
        faceVec.push_back(OpenMesh::FaceHandle(faceId));
    }
    QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\avoidFaceArea_"+QString::number(avoidFaceAreaCnt)+".obj";
    MeshCommonArg::writeOutFaceSet(m_meshMap[MAIN_MESH],faceVec,path.toStdString());
#endif
}
//1. 传入的网格数据如果有非流形，那么会分拆成没有拓扑关联的多个部分，这时 支撑区域的紧挨位置会作为不同支撑区域无法作为一个支撑区域，
bool TreeSupportModelMesh::setModelMesh(const AnycubicSupport::SupportModelType &modelVec)
{
    collisionCheckHelpler.clearCollisionCheck();
    int loopCnt = -1;
    int stepProgress = (12 - 3)/modelVec.size();
    for(auto& model:modelVec )
    {
        loopCnt++;
        if(model.meshType != MAIN_MESH)//暂时只处理主体模型
            continue;

        //std::map<int,int> triIndexToFaceIDMap;
        //std::map<int,int> faceIDToTriIndexMap;

        MapVec triIndexToFaceIDMap;
        MapVec faceIDToTriIndexMap;
        MyMesh meshMain;

        m_triIndexToFaceIDMapS[model.meshType] = std::move(triIndexToFaceIDMap);
        m_faceIDToTriIndexMapS[model.meshType] = std::move(faceIDToTriIndexMap);
        m_meshMap[model.meshType] = std::move(meshMain);

        QMatrix4x4 mat={model.meshMatrix[0],model.meshMatrix[1],model.meshMatrix[2],model.meshMatrix[3],
                          model.meshMatrix[4],model.meshMatrix[5],model.meshMatrix[6],model.meshMatrix[7],
                          model.meshMatrix[8],model.meshMatrix[9],model.meshMatrix[10],model.meshMatrix[11],
                          model.meshMatrix[12],model.meshMatrix[13],model.meshMatrix[14],model.meshMatrix[15]};
        /*      //不适合做手动支撑的矩阵修正
        std::array<float,16> meshMatrix = std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1};
        QMatrix4x4 mat={meshMatrix[0],meshMatrix[1],meshMatrix[2],meshMatrix[3],
                          meshMatrix[4],meshMatrix[5],meshMatrix[6],meshMatrix[7],
                          meshMatrix[8],meshMatrix[9],meshMatrix[10],meshMatrix[11],
                          meshMatrix[12],meshMatrix[13],meshMatrix[14],meshMatrix[15]};
*/
        auto boundFunc = std::bind(&TreeSupportModelMesh::isStopMeshSet, this);
        //MeshCommonArg::triToMesh(model,mat,meshMain,triIndexToFaceIDMap,faceIDToTriIndexMap,boundFunc);
        //2G-->5G
        #ifdef _WIN32
        CompactProcessMemory(GetCurrentProcessId()); // 紧缩当前进程
        #endif
        MeshCommonArg::triToMesh(model,mat,m_meshMap[model.meshType],m_triIndexToFaceIDMapS[model.meshType],m_faceIDToTriIndexMapS[model.meshType],boundFunc);
        #ifdef _WIN32
        CompactProcessMemory(GetCurrentProcessId()); // 紧缩当前进程
        #endif
        if(processManeger.setModel(3+loopCnt*stepProgress + stepProgress/2)) processManeger.setStopFlag(true);
        processManeger.isNeedInterupWithSave();
        m_meshMatrixMap[model.meshType] = std::move(mat);
        /*
        m_triIndexToFaceIDMapS[model.meshType] = std::move(triIndexToFaceIDMap);
        triIndexToFaceIDMap.clear();
        m_faceIDToTriIndexMapS[model.meshType] = std::move(faceIDToTriIndexMap);
        faceIDToTriIndexMap.clear();
        m_meshMap[model.meshType] = std::move(meshMain);
        */
        MyMesh& mesh = m_meshMap[model.meshType];
        collisionCheckHelpler.initCollisionCheck(mesh,boundFunc);//5G-->7.5G
        if(processManeger.setModel(3+loopCnt*stepProgress + stepProgress/2)) processManeger.setStopFlag(true);
        #ifdef _WIN32
        CompactProcessMemory(GetCurrentProcessId()); // 紧缩当前进程
        #endif
        processManeger.isNeedInterupWithSave();
    }
    return true;
}
