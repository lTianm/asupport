
#include "TreeSupportLib.h"
#include "TreeSupportLibExport.h"
#include "TreeSupportConfigHelper.h"
#include "Utils/PointInPolygon.h"
#include <random>
#include <unordered_set>
#include <QMatrix4x4>
#include "Mesh/IO/IO.h"
#include <typeinfo>
#include <algorithm>
#include "Utils/log/basiclogging.h"
#include "Utils/kdTree/KdTree.h"
#include "Utils/kdTree/Vector.h"
#include "Utils/kdTree/nanoflann.hpp"
#include "Utils/CustomUtils.h"
#include <omp.h>
#include <execution>
#include "SupportBase.h"

#include "Mesh/ProcessManager.h"
#include "StructImpTreeSupportDef.h"

#include "voxelGrid/VoxelGrid.h"

#include <random> // std::default_random_engine
#include <chrono> // std::chrono::system_clock
#include <assert.h>




using namespace HoleRecogniseLib_BasicLogging;




float TreeMergeSetComp::_distance = 6.f;
int TreeSupportLib::ms_supportId = -1;
std::mutex TreeSupportLib::supportIdMutex;
std::vector<std::shared_ptr<TreeSupportLib>> TreeSupportLib::treeSupportLibPtrVec;
int TreeSupportLib::createSupportID()
{
    std::lock_guard<std::mutex> locker(supportIdMutex);
    ms_supportId++;
    return ms_supportId;
}

void TreeSupportLib::setTreeSupportConfig(TreeSupportConfigMy config)
{
    TreeSupportConfigHelper::treeSupportConfig = config;
    TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale = 2.0f;
    //TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale = 0.5f;
    //TreeSupportConfigHelper::treeSupportConfig.reforcePToRoundPDisScale = 0.5f;
}
bool TreeSupportLib::setProcessCallBack(ProgressCallback callbackFun)
{
    processManeger.init(callbackFun);
    modelPtr->setProcessCallBack(callbackFun);
    m_callbackFun = callbackFun;
    return true;
}
bool TreeSupportLib::setProcessCallBack(ProgressCallbackWithReturn callbackFun)
{
    processManeger.init(callbackFun);
    modelPtr->setProcessCallBack(callbackFun);
    m_callbackFunWithReturn = callbackFun;

    return true;
}
bool TreeSupportLib::setGlobalConfig(const TreeSupportConfigGlobal &globalConfig)
{
    TreeSupportConfigHelper::treeSupportGlobalConfig = globalConfig;
    return true;
}
bool TreeSupportLib::initConfig(const TreeSupportConfigG &config)
{
    if(!TreeSupportConfigHelper::isConfigValueChange(config)) //参数设置没有发生变化，则直接返回true
        return true;

    TreeSupportConfigMy configMy;
    setTreeSupportConfig(configMy);
/* //最低面非悬垂边缘加强锚点的自测修改
   TreeSupportConfigG configTemp = config;
    configTemp.configNew.lowestBorderReiforceDis = 0.5f;
    TreeSupportConfigHelper::initConfig(configTemp);
*/
    TreeSupportConfigHelper::initConfig(config);
    m_pushOperatorUseBaseId = TreeSupportConfigHelper::getCurConfigId();
     return true;
}
bool  TreeSupportLib::updateConfig(const TreeSupportConfigG &config)
{

    bool res = TreeSupportConfigHelper::updateConfig(config);
    m_pushOperatorUseBaseId = TreeSupportConfigHelper::getCurConfigId();
    return res;
}
bool TreeSupportLib::initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewConfigIDMap)
{
    return TreeSupportConfigHelper::initConfigGroup(true,configGroupIn,oldToNewConfigIDMap);
}
TreeSupportConfigMy TreeSupportLib::getTreeSupportConfig()
{
    return TreeSupportConfigHelper::treeSupportConfig;
}

//这个函数看着已经用不到了
void TreeSupportLib::initTreeSupport( MyMesh& mesh) //这个接口要导出，因为模型设置和配置设置完成后会做一些初始化计算工作,setModel ，initConfig 不能有接口的先后执行顺序
{

}
//？？？？？？？？？？导入场景时，因为还没有构造mesh，没办法无法计算出薄片厚度，导致如果用户要删除所有支撑再回退，会出现支撑前后形态不一致的bug，需要把薄片厚度也导出导入场景
void  TreeSupportLib::setModelTriData(const AnycubicSupport::SupportModelType &modelVec)
{
    if(modelPtr.get()==nullptr)
    {
        modelPtr = std::make_shared<TreeSupportModel>();
        modelPtr->m_modelConfigId = m_modeConfigId;
    }
    modelPtr->modelMeshPtr->setModelTriData(modelVec);
    //drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);
    drawHelper.initTreeSupportDrawHelper(nullptr);//导入场景时，因为还没有构造mesh，没办法无法计算出薄片厚度，导致如果用户要删除所有支撑再回退，会出现支撑前后形态不一致的bug，需要把薄片厚度也导出导入场景
    redoUndoHelper.initTreeSupportRedoUndoHelper(&drawHelper,&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,&m_baseConfigId,&m_baseConfigIdPre);

}
void TreeSupportLib::initHelper()
{
    oneTreeHelper.initTreeSupportOneTreeHelper(&modelPtr->modelMeshPtr->collisionCheckHelpler,&m_idToTreeMap,&m_idToNodeMap,&m_supportLibMutex);

    redoUndoHelper.initTreeSupportRedoUndoHelper(&drawHelper,&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,&m_baseConfigId,&m_baseConfigIdPre);
    handlerSupportHelper.initTreeSupportHandlerHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                      &modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS,&modelPtr->modelMeshPtr->m_meshMap,&modelPtr->m_idToSupportTipMap,
                                                      &drawHelper,&modelPtr->modelMeshPtr->collisionCheckHelpler,&oneTreeHelper,&redoUndoHelper,&modelPtr->tipSearchHelpler,modelPtr);
    supportSceneHelper.initTreeSupportSceneHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                  &modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS,&modelPtr->modelMeshPtr->m_meshMap,&modelPtr->m_idToSupportTipMap,
                                                  &drawHelper,&modelPtr->modelMeshPtr->m_faceIDToTriIndexMapS, &m_modelProjectPts,&m_baseConfigId,&m_invertMatrix,&m_modeConfigId);


    drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);
}
//之前设置过modeldata 进来，只是没有构造 mesh及支撑面片，此处进行计算。使用创建treesupport对象时默认自带的model对象,这个对象会恢复场景时携带支撑点信息，不用新创建，也不用清空model
bool  TreeSupportLib::setModel()
{
    if(modelPtr.get() != nullptr && !modelPtr->modelMeshPtr->m_modelVec.empty())
    {
        if(!modelPtr->modelMeshPtr->isExchangeTriToMesh) //之前没有进行过 mesh的构建
        {
            modelPtr->modelMeshPtr->isExchangeTriToMesh = true;
            modelPtr->isFinishCaculateWhenSceneRecover = true;
            modelPtr->m_modelConfigId = m_modeConfigId;
            bool res = setModelPrivate(modelPtr->modelMeshPtr->m_modelVec,false,false,true);
            if(res)
            {
                updateTreeSupportTipFaceId();
            }
            //writeModel(m_supportId);
            //writeSupport(m_supportId);
            return res;
        }
        else if(!modelPtr->isFinishCaculateWhenSceneRecover) //如果共享的mesh被构造过，但没有共享model的中间数据，那么此处需要计算中间数据
        {
            modelPtr->isFinishCaculateWhenSceneRecover = true;
            modelPtr->m_modelConfigId = m_modeConfigId;
            bool res = calcuModelFeatrueWithException(true,true);

            //writeModel(m_supportId);
            //writeSupport(m_supportId);

            return res;
        }
        else //共享的mesh 已经构建，共享的中间数据model 也已经构建，那么更新 这个拷贝支撑对象中的支撑数据 m_idToSupportTipMap，其中的 faceIndex 按理也需要更新吗？？
        {
            if(true)
            {
                initHelper();
                updateTreeSupportTipFaceIndex(modelPtr->m_supoortTipIdToNewFaceIndexMap);
                if(modelPtr->m_idToSupportTipMap.size()>0) //进行初始化时支撑对象中就已经有了支撑点，所以这个支撑点只能是 场景恢复或者模型支撑克隆时就已经设置进来的，所以就需要重建数据上的关联关系
                {
                     for(auto& ele:m_idToTreeMap) //后期需要优化这个数据冗余，全局保留一份 supportTip,用 id去映射
                     {
                         ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceId];
                     }
                }
                updateTreeSupportTipFaceId();
            }
            return true; //此处需要返回进度值表示setmode的结束？？？？
        }

    }
    else if(modelPtr.get() != nullptr && !(modelPtr->m_supportEdgeVV.empty() &&modelPtr->m_supportFaceVV.empty() &&modelPtr->m_supportLowestFaceVV.empty() && modelPtr->m_supportVertV.empty()))
    {
        //已经有模型的特征数据了，那么在执行setmode()  这个当前函数前已经做了比如追加支撑的操作，使得已经有模型相关数据构建了
        return true;

    }
    return false;
}
bool  TreeSupportLib::setModel(const AnycubicSupport::SupportModelType &modelVec,bool isRecoverScene)
{
    if(!isRecoverScene)
    {
        m_modeConfigId = TreeSupportConfigHelper::getCurConfigId(); //不是恢复场景时，使用的 m_modeConfigId 就是新设置进来的参数
        modelPtr->m_modelConfigId = m_modeConfigId;
        return setModelPrivate(modelVec,false,true,false);
    }
    else
    {
        modelPtr->m_modelConfigId = m_modeConfigId;    //恢复场景则使用恢复时导入的那个modeconfig的值
        return setModelPrivate(modelVec,false,false,true);
    }
    return true;
}
bool  TreeSupportLib::setModelRecoverScene(const AnycubicSupport::SupportModelType &modelVec)
{
    modelPtr->m_modelConfigId = m_modeConfigId;
    return setModelPrivate(modelVec,false,false,true);
}
bool  TreeSupportLib::calcuModelFeatrueWithException(bool isNeedClearModelFeatrue,bool isRecoverScene)
{
    modelPtr->setProcessCallBack(m_callbackFun,m_callbackFunWithReturn);
    try {
        bool res = modelPtr->calcuModelFeatrueWithException(isNeedClearModelFeatrue,isRecoverScene);
        if(res)
        {
            initHelper();
            updateTreeSupportTipFaceIndex(modelPtr->m_supoortTipIdToNewFaceIndexMap);
            if(modelPtr->m_idToSupportTipMap.size()>0) //进行初始化时支撑对象中就已经有了支撑点，所以这个支撑点只能是 场景恢复或者模型支撑克隆时就已经设置进来的，所以就需要重建数据上的关联关系 faceId 进行更新
            {
                 for(auto& ele:m_idToTreeMap) //后期需要优化这个数据冗余，全局保留一份 supportTip,用 id去映射
                 {
                     ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceId];
                 }
            }
        }
        return res;
    } catch (...) {
       // clearTreeSupport();
        modelPtr->clearModeFeatrue();
        return false;
    }
}
bool TreeSupportLib::writeModel(int index)
{
    QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh"+QString::number(index)+".obj";
    MeshCommonArg::write(modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH],path.toStdString());
    return true;
}
bool TreeSupportLib::writeSupport(int index)
{
    TreeEntityList treeEntityList;
    for(auto& ele:m_idToTreeMap)
    {
        TreeMy* tree = ele.second;
        if(tree==nullptr)
            continue;
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
    }
    QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh"+QString::number(index)+".obj";

    drawHelper.writeTreeEntityList(treeEntityList,path.toStdString());
    return true;

}
//  手动编辑不会用到 tree的 supportTip.faceid, 自动支撑也不会用到，只有追加支撑会用到，所以追加支撑时进行 这个数据的更新即可。 场景导出直接用的是 tree的 supportTip.faceIndex, 撤销重做用不到这个数据，只是简单的缓存
//只在 追加支撑时调用，这个环节一定有 model数据
bool  TreeSupportLib::generateSupportTipFromTree(std::map<int,SupportTip>& idToSupportTipMapOut)
{
    for(auto& treeTemp:m_idToTreeMap) //单根过长支撑加强没做特殊考虑
    {
        if(!treeTemp.second->isReinForceSingleTree && !treeTemp.second->isHalfTree) //单根过长的tree不考虑， 删除上半部分只留下下半部分的半树不考虑支撑点
        {
            if(treeTemp.second->supportTip.attr != HOLLOW_REMAIN_SUPPORT_TIP && treeTemp.second->supportTip.attr != FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP) //存在一些支撑因为抽壳打孔重新匹配模型时，匹配失败，导致这类支撑的支撑点作废，这种支撑不参与追加支撑等操作中的锚点互斥功能
            {
                if(modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH].size()==0)
                    treeTemp.second->supportTip.faceId = -1;
                else
                {
                    treeTemp.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][treeTemp.second->supportTip.faceIndex];
                }
                idToSupportTipMapOut[treeTemp.second->supportTip.tipId] = treeTemp.second->supportTip;
            }

        }

    }
    return true;
}
bool  TreeSupportLib::setModelPrivate(const AnycubicSupport::SupportModelType &modelVec,bool isNeedClearModel,bool isNeedCreateNewMode,bool isRecoverScene) //isRecoverScene 场景恢复，或者克隆后再进入手动支撑时进行的setmode都可以设置这个值为 true
{
    //qDebug()<<" setModel this=="<<this;
    if(isNeedCreateNewMode)
    {
        modelPtr = std::make_shared<TreeSupportModel>(); //原先使用过的 model 此时会智能内存管理，需要释放则会释放
        modelPtr->m_modelConfigId = m_modeConfigId; //配置id赋予给  TreeSupportModel

    }
    else
    {
        if(modelPtr.get()==nullptr) //场景导入时的第一份模型数据在恢复时需要创建model
        {
            modelPtr = std::make_shared<TreeSupportModel>();
            modelPtr->m_modelConfigId = m_modeConfigId;
        }
    }
    modelPtr->setProcessCallBack(m_callbackFun,m_callbackFunWithReturn);
    try {
        std::map<int,SupportTip> idToSupportTipMapTemp;
        generateSupportTipFromTree(idToSupportTipMapTemp);
        modelPtr->updateSupportTipImf(idToSupportTipMapTemp); //更新 model 中的 m_idToSupportTipMap，这个变量用于 setModelWithException 进行更新faceindex
        bool res = modelPtr->setModelWithException(modelVec,isNeedClearModel,isRecoverScene);
        if(res)
        {
            initHelper();
            updateTreeSupportTipFaceIndex(modelPtr->m_supoortTipIdToNewFaceIndexMap); //更新faceIndex
            updateTreeSupportTipFaceId();//用于恢复 当前支撑拥有的锚点信息, 用不着干这个事情，只有追加支撑时需要用到 tree.supportTip.faceid，将其绑定到空间关系，严格讲 setmode中的 initMesh中不需要进行锚点到空间关系的绑定，因为只有追加时需要这种数据，那就追加时去更新这个数据就行
            if(modelPtr->m_idToSupportTipMap.size()>0) //进行初始化时支撑对象中就已经有了支撑点，所以这个支撑点只能是 场景恢复或者模型支撑克隆时就已经设置进来的，所以就需要重建数据上的关联关系, 撤销重做时也可能设置model进来，如何考虑？？？
            {
                 for(auto& ele:m_idToTreeMap) //后期需要优化这个数据冗余，全局保留一份 supportTip,用 id去映射
                 {
                     //ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceId];
                     ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceIndex];
                 }
            }
        }
        return res;
    } catch (...) {
        //clearTreeSupport(); //每次setmode时会重新新建一个model，原先老的model由智能指针负责释放
        //modelPtr->clearMode(); //model 实现了共享机制，不要再轻易去手动清空，会影响到其他支撑对象
        //这行代码最好的修改方案是将插入深度这个值写入 tree中保存，跟随场景，跟随undoredo数据，否则插入深度可能因为撤销回退，导入场景这种操作难以保持前后一致。
        drawHelper.tipSearchHelpler = nullptr;//有一种操作，用户导入模型，手动添加支撑再退出，再自动支撑，过程在 setmode时退出，这是model对象为空，用户回退时会重新绘制之前手动添加的支撑，这时的插入深度因为缺少model数据却drawer对象中继续保留了之前的 tipSearcher支撑，导致错误的以为能获取到插入深度的值。
        return false;
    }

}
//新版本中不需要再调用这个  setCloneModel，克隆时会连同模型数据共享方式拷贝
bool  TreeSupportLib::setCloneModel() //克隆操作的支撑对象进行的初始化
{
    //qDebug()<<" setModel this=="<<this;
    try {
        modelPtr->m_modelConfigId = m_modeConfigId;
        bool res = modelPtr->setCloneModelWithException();
        if(res)
        {
            initHelper();
            updateTreeSupportTipFaceIndex(modelPtr->m_supoortTipIdToNewFaceIndexMap);
            if(modelPtr->m_idToSupportTipMap.size()>0) //进行初始化时支撑对象中就已经有了支撑点，所以这个支撑点只能是 场景恢复或者模型支撑克隆时就已经设置进来的，所以就需要重建数据上的关联关系
            {
                //这段代码可以考虑舍弃
                for(auto& ele:m_idToTreeMap) //后期需要优化这个数据冗余，全局保留一份 supportTip,用 id去映射
                {
                   //ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceId];
                    ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceIndex];
                }
            }
            updateTreeSupportTipFaceId();
        }
        return res;
    } catch (...) {
        clearTreeSupport();
        return false;
    }
}

bool  TreeSupportLib::setCloneModelWithException()
{
    modelPtr->m_modelConfigId = m_modeConfigId;
    return modelPtr->setCloneModelWithException();

}

TreeSupportLib::TreeSupportLib()
{
    m_modeConfigId = -1;
    m_callbackFun = NULL;
    m_callbackFunWithReturn = NULL;
    modelPtr = std::make_shared<TreeSupportModel>();
    m_modelProjectPts.clear();
    m_baseConfigId = -1;
    m_baseConfigIdPre = -1;
     m_invertMatrix =  {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    m_supportId = createSupportID();
#ifdef NEED_LOG
    BasicLogging::instance();
#endif

    once_run(
        TreeSupportConfigHelper::clearConfig();//改成使用场景文件中的配置，而不是客户端当前的配置，所以配置也需要序列化

        );
}
TreeSupportLib::~TreeSupportLib()
{
    clearTreeSupport();
    redoUndoHelper.clear();
}
void TreeSupportLib::releaseTreeSupportObj()
{
    delete this;
}
void TreeSupportLib::cloneSupportTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn,std::string& treeDataJsonOut,EntityList& supportTriOut)
{
    std::string treeDataJsonSrc;
    EntityList supportTriSrc;
    sourceTreeSupportLibObjIn->getSupportScene(treeDataJsonSrc,supportTriSrc);
    setSupportScene(treeDataJsonSrc);
    getSupportScene(treeDataJsonOut,supportTriOut);
}
void TreeSupportLib::cloneSupportTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)
{// sourceTreeSupportLibObjIn的支撑数据克隆到 当前对象中
    AnycubicSupport::TreeGroup treeDataOut;
    EntityListImf supportTriOutImf;

    sourceTreeSupportLibObjIn->getSupportScene(treeDataOut,supportTriOutImf);
    setSupportScene(treeDataOut);

}
void TreeSupportLib::cloneSupportMeshData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)
{
    TreeSupportLib*  sourceTreeSupportLibPtr = (TreeSupportLib*)sourceTreeSupportLibObjIn.get();
    modelPtr->modelMeshPtr->m_meshMap.clear();
    for(auto& ele:sourceTreeSupportLibPtr->modelPtr->modelMeshPtr->m_meshMap)
    {
        modelPtr->modelMeshPtr->m_meshMap[ele.first] = ele.second;
    }
    for(auto& ele:sourceTreeSupportLibPtr->modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS)
    {
        modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[ele.first] = ele.second;
    }
    for(auto& ele:sourceTreeSupportLibPtr->modelPtr->modelMeshPtr->m_faceIDToTriIndexMapS)
    {
        modelPtr->modelMeshPtr->m_faceIDToTriIndexMapS[ele.first] = ele.second;
    }

}

void TreeSupportLib::shareSupportMeshData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)
{//sourceTreeSupportLibObjIn 的 模型相关数据克隆到当前对象中
    TreeSupportLib*  sourceTreeSupportLibPtr = (TreeSupportLib*)sourceTreeSupportLibObjIn.get();
    if(m_modeConfigId==sourceTreeSupportLibPtr->m_modeConfigId) //可以延用sourceTreeSupportLibPtr 的模型特征，因为modelconfig 是同一套配置，不需要更新这种数据
    {
        this->modelPtr = sourceTreeSupportLibPtr->modelPtr; //共享model和model的中间数据
    }
    else //什么场景下会走这种接口？？？
    {
        this->modelPtr->modelMeshPtr = sourceTreeSupportLibPtr->modelPtr->modelMeshPtr;//只共享model
    }

    if(true)
    {
        initHelper();
        if(modelPtr->m_idToSupportTipMap.size()>0) //进行初始化时支撑对象中就已经有了支撑点，所以这个支撑点只能是 场景恢复或者模型支撑克隆时就已经设置进来的，所以就需要重建数据上的关联关系
        {
             for(auto& ele:m_idToTreeMap) //后期需要优化这个数据冗余，全局保留一份 supportTip,用 id去映射
             {
                 ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceId];
             }
        }
    }
}
void TreeSupportLib::cloneSupportMeshAndTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn,std::string& treeDataJsonOut,EntityList& supportTriOut)
{
    cloneSupportTreeData( sourceTreeSupportLibObjIn,treeDataJsonOut,supportTriOut);
    cloneSupportMeshData( sourceTreeSupportLibObjIn);

}
void TreeSupportLib::cloneSupportMeshAndTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)
{//做克隆时，走这个接口
    cloneSupportTreeData( sourceTreeSupportLibObjIn);
    shareSupportMeshData( sourceTreeSupportLibObjIn);

}
void TreeSupportLib::clearTreeSupportOnlyWithNoRecord()
{
    OneStepRecord oneStepRecord;
    clearTreeSupportOnly(false, oneStepRecord);
}
void TreeSupportLib::clearTreeSupportOnly(bool isNeedRecord,OneStepRecord& oneStepRecord)
{
    if(isNeedRecord)
    {
#ifdef NEW_LIB_VER
        generateClearSupportRecord( oneStepRecord);
#endif
    }
    for(auto& ele:m_idToNodeMap)
    {
        if(ele.second != NULL)
            delete ele.second;
    }
    for(auto& ele:m_idToTreeMap)
    {
        if(ele.second != NULL)
            delete ele.second;
    }
    for(auto& ele:m_idToCrossBarMap)
    {
        if(ele.second != NULL)
            delete ele.second;
    }

    m_idToNodeMap.clear();
    m_idToTreeMap.clear();
    m_idToCrossBarMap.clear();
    m_treeConnectVec.clear();
    m_reinforceTreeV.clear();

    //collisionCheckHelpler.clearCollisionCheck(); //内部的bvh 构建的数据考虑不要清空，留着下次使用？？？？？
    //redoUndoHelper.clear(); //放置到场景退出时去清空，只有场景还在，这个redoundo就一直记录用户操作

    m_modelProjectPts.clear(); //底阀的落地点可以清空
    //m_baseConfigId = -1; //清空支撑时不要去修改底阀的配置信息，因为紧接着可以直接进入手动支撑生成底阀，配置继续沿用
     //m_invertMatrix =  {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};

}


void TreeSupportLib::clearTreeSupport() //不带record 记录生成功能
{
    OneStepRecord oneStepRecord;
    clearTreeSupportOnly(false,oneStepRecord);
    //modelPtr->clearMode(); //model特征数据，和 mesh 数据交给智能指针管理，不用再手动清空
}
bool TreeSupportLib::clearSupportScene()
{

    TreeSupportConfigHelper::clearConfig();
    TreeSupportConfigHelper::resetId();

    return true;
}
void TreeSupportLib::clearUndoRedoAndTreeSupport()
{
    OneStepRecord oneStepRecord;
    clearTreeSupportOnly(false,oneStepRecord);
    //modelPtr->clearMode(); //model 实现了共享机制，不要再轻易去手动清空，会影响到其他支撑对象
    redoUndoHelper.clear();  //
}

bool TreeSupportLib::rollBackAll(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    EntityListImf entityListImf;
    redoUndoHelper.rollBackAll(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);


    return true;
}
bool TreeSupportLib::redoAll(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    EntityListImf entityListImf;
    redoUndoHelper.redoAll(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);
    return true;
}

bool TreeSupportLib::rollBack(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    EntityListImf entityListImf;
    redoUndoHelper.rollBack(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);
    return true;
}
bool TreeSupportLib::redo(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    EntityListImf entityListImf;
    redoUndoHelper.redo(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);
    return true;
}
bool TreeSupportLib::rollBack(EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    EntityList entityList;
    redoUndoHelper.rollBack(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);
    return true;
}
bool TreeSupportLib::redo(EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    EntityList entityList;
    redoUndoHelper.redo(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);
    return true;
}
bool TreeSupportLib::rollBackHistory(EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    start_timer();
    EntityList entityList;
    redoUndoHelper.rollBackAll(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec,false);
    //std::string treeDataJsonOut;
   // UndoRedoScene undoRedoSceneOut;
    //getSupportSceneWithUndoRedo(treeDataJsonOut,undoRedoSceneOut);
    //setSupportSceneWithUndoRedo(treeDataJsonOut,undoRedoSceneOut);
    end_timer("zyl rollBackHistory");
    return true;
}
bool TreeSupportLib::redoHistory(EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    start_timer();
    EntityList entityList;
    redoUndoHelper.redoAll(entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec,false);
    end_timer("zyl redoHistory");

    return true;
}
bool TreeSupportLib::setUndoLimit(int maxRecordNum)
{
    redoUndoHelper.setUndoLimit(maxRecordNum);
    return true;
}
int TreeSupportLib::getCanUndoNum()
{
    return redoUndoHelper.getCanUndoNum();
}
int TreeSupportLib::getCanRedoNum()
{
    return redoUndoHelper.getCanRedoNum();

}
int TreeSupportLib::getCanHistoryUndoNum()
{
    return redoUndoHelper.getCanHistoryUndoNum();
}
int TreeSupportLib::getCanHistoryRedoNum()
{
    return redoUndoHelper.getCanHistoryRedoNum();

}
bool TreeSupportLib::pushOperatorToHistory()
{
    GeomTriangles baseTriGeoNewOut;
    pushOperatorToHistory(baseTriGeoNewOut);
    return true;
}
bool TreeSupportLib::pushOperatorToHistory(GeomTriangles& baseTriGeoNewOut)
{
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    if(m_pushOperatorUseBaseId != -1 && false)
    {
        //代码中手动修改一次底阀样式，这次修改会写入撤销重做栈中，这样就可以继续向下正常走流程
        AnycubicSupport::EntityListImf supportImf;
        std::vector<int> emptyV;

        std::vector<std::tuple< std::vector<int>,std::vector<int>,bool ,AnycubicSupport::TreeSupportConfigG> > configModifySet;
        const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getChildConfig(m_pushOperatorUseBaseId);
        configModifySet.emplace_back(emptyV,emptyV,true,curConfig);
        bool ret = setComponentsStyle(configModifySet, supportImf);
        m_pushOperatorUseBaseId = -1;
    }
    generateBase( mesh,baseTriGeoNewOut);
    bool res = redoUndoHelper.pushOperatorToHistory(m_curBaseGeo,baseTriGeoNewOut);
    if(res)
    {
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeoNewOut;
    }
    return res;
}

bool TreeSupportLib::mergeTree(std::vector<TreeMy*>& treeVec)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int maxBranchNum = curConfig.configOld.supportParaBar.structure.bar.brunch.maxBrunchNum;
    float mergeTreeSearchAroundR = TreeSupportConfigHelper::treeSupportConfig._mergeTreeSearchAroundR;
    mergeTreeSearchAroundR *= 2;
    float mergePosOffsetDis = TreeSupportConfigHelper::treeSupportConfig._mergePosOffsetDis;

    std::vector<DrawTreePara> drawTreeParaVec;
    for(auto& tree:treeVec)
    {
        DrawTreePara para;
        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,true,para);
        drawTreeParaVec.push_back(std::move(para));
    }


    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<treeVec.size();i++)
    {
        //KdTree::Point kdp = {treeVec[i]->supportTip.point[0],treeVec[i]->supportTip.point[1],treeVec[i]->supportTip.point[2]};
        KdTree::Point kdp ;
        kdp.x = treeVec[i]->supportTip.point[0];
        kdp.y = treeVec[i]->supportTip.point[1];
        kdp.z = treeVec[i]->supportTip.point[2];
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> visitFlagVec;
    visitFlagVec.resize(pointCloud.pts.size(),false);
    kdtree.buildIndex(pointCloud);

    int sumcnt = 0;
    std::vector<int> groundTreeGroup;

    for(int i=0;i<pointCloud.pts.size();i++)
    {
        //if(sumcnt > 10)
           // break;
        if(visitFlagVec[i])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] = pointCloudCopy.pts[i].x;
        centerP[1] = pointCloudCopy.pts[i].y;
        centerP[2] = pointCloudCopy.pts[i].z;
        //kdtree.radiusSearch(pointCloudCopy.pts[i],10.f,indexDistances);
        float rSq = mergeTreeSearchAroundR*mergeTreeSearchAroundR;
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        /*
        std::vector<double> disVec;
        for(int k=0;k<indexDistances.size();k++)
        {
            int index = (int)indexDistances[k].first;
            Traits::Point p1(pointCloud.pts[index].x,pointCloud.pts[index].y,pointCloud.pts[index].z);
            Traits::Point p2(pointCloud.pts[i].x,pointCloud.pts[i].y,pointCloud.pts[i].z);
            double dis = Math3DHelper::distance(p1,p2);
            dis = dis;
            disVec.push_back(dis);
        }
*/
        //寻找分组中的中间支撑，中间支撑需要落地支撑优先
        groundTreeGroup.clear();
        std::vector<int> oneGroup ;
        for(auto& ele:indexDistances)
        {
            if(visitFlagVec[ele.first])
                continue;
            oneGroup.push_back(ele.first);
            if(treeVec[ele.first]->isGroundTree)
            {
                groundTreeGroup.push_back(ele.first);
            }
        }
        std::vector<int>& groupTemp = (groundTreeGroup.size()==0)?oneGroup:groundTreeGroup;
        if(groupTemp.size() <2)
            continue;
        Traits::Point groupCenterP(0,0,0);
        for(auto& treeIndex:groupTemp)
        {
            groupCenterP += treeVec[treeIndex]->supportTip.point;
        }
        groupCenterP /= groupTemp.size();


        float maxDis = std::numeric_limits<float>::min();
        int nearestTreeIndex = -1;
        int nearestTreeId = -1;
        /*
        for(int k=0;k<indexDistances.size();k++) //主干最长的支撑
        {

            int treeIndex = indexDistances[k].first;
            if(visitFlagVec[treeIndex])
                continue;
            float dis = Math3DHelper::distance(treeVec[treeIndex]->stickNode->point,treeVec[treeIndex]->jointPointVec[0]->point);
            if(dis>maxDis)
            {
                maxDis = dis;
                nearestTreeIndex = treeIndex;
            }
        }
        */
        float minDis = std::numeric_limits<float>::max();
        for(int k=0;k<indexDistances.size();k++) //距离中央最近的支撑
        {

            int treeIndex = indexDistances[k].first;
            if(visitFlagVec[treeIndex])
                continue;
            float dis = Math3DHelper::distance(treeVec[treeIndex]->supportTip.point,groupCenterP);
            if(dis < minDis )
            {
                minDis = dis;
                nearestTreeIndex = treeIndex;
            }
        }
        nearestTreeId = treeVec[nearestTreeIndex]->treeId;
        int susCnt = 0;
        std::vector<std::tuple<int,TreeMy*,Traits::Point>> mergeImfV;
        for(int k=0;k<indexDistances.size();k++)
        {



            int treeIndex = indexDistances[k].first;
            //int nearestTreeIndex = i;
            if(visitFlagVec[treeIndex])
                continue;
            TreeMy* & treeCur = treeVec[treeIndex];
            TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            Traits::Point mergePos;
            if(treeIndex == nearestTreeIndex)
            {
                mergePos = treeCenter->stickNode->point;
                mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //这个是中心支撑杆，支撑杆需要 stickNode 位置下移动
                continue;
            }


            Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
            float horizontalDis = Math3DHelper::distance(Traits::Point(upLinkDownP[0],upLinkDownP[1],0),Traits::Point(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
            float verticalOffset = std::tan(Math3DHelper::angleToRadian(45))*horizontalDis;
            if((upLinkDownP[2]- verticalOffset) <  treeCenter->jointPointVec[0]->point[2])
                continue;
            mergePos = {treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],(upLinkDownP[2]- verticalOffset) };
            if((upLinkDownP[2]- verticalOffset) >  treeCenter->stickNode->point[2])
            {
                mergePos = treeCenter->stickNode->point;
            }

            float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
            float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
            float scale = treeCur->isAdaptivePara ? treeCur->upLinkScale : 1.f;
            checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
            bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePos,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
            if(isColl)
                continue;
            mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //多条支撑的 mergePos 可能是同一个位置，所以代码中需要做这种特殊考虑

        }
        if(mergeImfV.size() < 2) //只有当前中心支撑
            continue;
        //mergeImfV 从上到下排列
        std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,Traits::Point>& ele1,std::tuple<int,TreeMy*,Traits::Point>& ele2)
                  {
            return std::get<2>(ele1)[2] > std::get<2>(ele2)[2];
        });
        std::map<int,std::vector<int>> mergePosMap;

        //qDebug()<<"point i=="<<i<<"  mergeImfV.size()== " <<mergeImfV.size();
        for(int t=0;t<mergeImfV.size();t++) //找出每个关节点位置假定上方支撑都下移合并到同一个关节点，这个关节点上成功合并的支撑索引Vector
        {
            std::vector<int> sucTreeIndexV;
            bool isTryMergeSuc = true;
            for(int m=0;m<=t;m++)
            {
                TreeMy* & treeTemp = std::get<1>(mergeImfV[m]);
                Traits::Point mergePosTemp =  std::get<2>(mergeImfV[t]);
                Traits::Point upLinkDownP = treeTemp->leafNodeVec[0]->pre->point;
                float scale = treeTemp->isAdaptivePara ? treeTemp->upLinkScale : 1.f;
                if(nearestTreeId == treeTemp->treeId) //如果是当前中心支撑，且upLinkDownP 就是 mergePosTemp，即无需做进一步合并处理，则直接加入 sucTreeIndexV
                {
                    //if(!treeTemp->isHasStick) //此处中心树可能是竖直的树，没有stick,所以 upLinkDownP，mergePosTemp是重合点，不需要计算，如果进入到 checkConeCollision，则会引起getAntiCollisionR 计算出 nan值。
                    if(std::abs(upLinkDownP[0]-mergePosTemp[0])<1e-6 && std::abs(upLinkDownP[1]-mergePosTemp[1])<1e-6  && std::abs(upLinkDownP[2]-mergePosTemp[2])<1e-6 )
                    {
                        sucTreeIndexV.push_back(m);
                        continue;
                    }
                   // scale = treeTemp->isAdaptivePara ? treeTemp->wholeScale : 1.f;
                }
                checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                if(!isColl)
                    sucTreeIndexV.push_back(m);
                else if(nearestTreeId == treeTemp->treeId) //中心支撑挪动 stick ，新的stick 与模型碰撞，则在这个 mergePosTemp位置不适合合并
                {
                    isTryMergeSuc = false;
                    break;
                }

            }
            if(isTryMergeSuc)
            {
                int mergeTrunckNum = sucTreeIndexV.size();
                mergePosMap[t] = std::move(sucTreeIndexV);
              //  if(mergeTrunckNum > 3) //3根支撑合并 即可,可以尽量多的支撑，从中挑选距离最近的支撑做合并
                //    break;
            }

        }
        int maxSizeTemp = 0;
        int key = -1;
        TreeMy* & treeCenter = treeVec[nearestTreeIndex];
        Traits::Point centerTreeStickNodeP = treeCenter->stickNode->point;
        Traits::Point centerTreeTrunkDowmNodeP = treeCenter->jointPointVec[0]->point;
        for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
        {
            if(ele.second.size() >maxSizeTemp)
            {
                Traits::Point mergePosTemp = std::get<2>(mergeImfV[ ele.first] );
                if(std::abs(centerTreeStickNodeP[0]-mergePosTemp[0])<1e-6 && std::abs(centerTreeStickNodeP[1]-mergePosTemp[1])<1e-6  && std::abs(centerTreeStickNodeP[2]-mergePosTemp[2])<1e-6 )
                {
                    maxSizeTemp = ele.second.size();
                    key = ele.first;
                }
                else
                {
                    //去除合并导致 stick 太小或者trunck 太小的问题，否则会引起树杆绘制太细小
                    float height1 =  std::abs(mergePosTemp[2]-centerTreeStickNodeP[2]);
                    float height2 =  std::abs(mergePosTemp[2]-centerTreeTrunkDowmNodeP[2]);
                    if(height1 < mergePosOffsetDis || height2 < mergePosOffsetDis)
                    {
                        continue;
                    }
                    else
                    {
                        TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]);
                        DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                        DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                        if(paraTemp.supportStickDownCircleR > paraCenter.supportStickDownCircleR)
                        {
                            continue;
                        }
                        else
                        {
                            maxSizeTemp = ele.second.size();
                            key = ele.first;
                        }
                    }
                }
            }
        }
        if(maxSizeTemp <= 0 )
            continue;
        Traits::Point supportTipCenter = treeCenter->leafNodeVec[0]->point;
        supportTipCenter[2] = 0;
        std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑

        std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
              {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                    TreeMy* & treeEle1 = std::get<1>(mergeImfV[ ele1] );
                    TreeMy* & treeEle2 = std::get<1>(mergeImfV[ ele2] );
                    Traits::Point supportTip1 = treeEle1->leafNodeVec[0]->point;
                    Traits::Point supportTip2 = treeEle2->leafNodeVec[0]->point;
                    supportTip1[2] = 0;
                    supportTip2[2] = 0;
                    return Math3DHelper::distance(supportTip1,supportTipCenter) < Math3DHelper::distance(supportTip2,supportTipCenter);
              });

        Traits::Point mergePos = std::get<2>(mergeImfV[ key ]);

        for(int i=0;i<treeIndexNeedMergeVec.size();i++)//执行合并过程
        {
            TreeMy* & treeCur = std::get<1>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
            int treeIndex =  std::get<0>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
            if(treeCur->isHasStick)
            {
                treeCur->stickNode->point = mergePos;
                if(treeIndex != nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;
                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;
                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }

            }
            else
            {
                Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                if(treeIndex == nearestTreeIndex) //所以归并树中，存在其中成员树没有stick,这颗树也一定是中央支撑树，其他树在归并中肯定会要么原先有stick，要么创建stick
                {
                    if(std::abs(upLinkDownP[0]-mergePos[0])<1e-6 && std::abs(upLinkDownP[1]-mergePos[1])<1e-6  && std::abs(upLinkDownP[2]-mergePos[2])<1e-6 )
                    {
                        continue; //中心支撑，且 mergePos 就是原先的 upLinkDownP，这种情况不用处理
                    }
                }

                NodeMy* link = new NodeMy();
                link->childNodeList.push_back(treeCur->leafNodeVec[0]);
                treeCur->leafNodeVec[0]->pre = link;
                link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                link->treeId = treeCur->treeId;
                link->attr = LINK_NODE;
                link->point = treeCur->stickNode->point;
                link->pre = treeCur->stickNode;
                treeCur->stickNode->childNodeList[0] = link; //sticknode 到 linknode 之间就是 stick
                treeCur->stickNode->point = mergePos;
                treeCur->isHasStick = true;
                m_idToNodeMap[link->nodeId] = link;
                if(treeIndex != nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;

                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;
                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }
            }
            if(treeIndex != nearestTreeIndex)
            {
                treeCur->mergeToTreeId = treeVec[nearestTreeIndex]->treeId;
                treeCur->isMergeFrom = true;
                treeCur->isMergeTo= false;
                treeVec[nearestTreeIndex]->isMergeFrom = false;
                treeVec[nearestTreeIndex]->isMergeTo = true;
            }


            susCnt++;
            visitFlagVec[treeIndex] = true;
            visitFlagVec[nearestTreeIndex] = true;

            sumcnt++;
            if(susCnt >=maxBranchNum)
                break;
        }



    }


    return true;

}

int TreeSupportLib::isStopMergePosSearch( std::vector<DrawTreePara>& drawTreeParaVec,int eleFirst,std::vector<int>& eleSecond,std::vector<std::tuple<int,TreeMy*,Traits::Point>>& mergeImfV, Traits::Point centerTreeStickNodeP,Traits::Point centerTreeTrunkDowmNodeP,int nearestTreeIndex,float mergePosOffsetDis,int maxBranchNum)
{
    int maxSizeTemp = 0;
    //for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
    {
        //if(eleSecond.size() >maxSizeTemp)
        {
            //if(maxSizeTemp > maxBranchNum) //自上而下查找最适合的归并位置，最多就到这个数量就行，合适的位置已经有了
              //  break;
            Traits::Point mergePosTemp = std::get<2>(mergeImfV[ eleFirst] );
            if(std::abs(centerTreeStickNodeP[0]-mergePosTemp[0])<1e-6 && std::abs(centerTreeStickNodeP[1]-mergePosTemp[1])<1e-6  && std::abs(centerTreeStickNodeP[2]-mergePosTemp[2])<1e-6 )
            {
                //可能存在周边树的理想归并点在中央树的trunck 上方，然后归并点下移到 中央树trunck 的上方点。
                int treeIndexTemp = std::get<0>(mergeImfV[eleFirst]);
                if(treeIndexTemp != nearestTreeIndex)
                {
                    //非中央支撑treeIndexTemp引起的归并位置点，该位置点刚好是中央支撑的sticknode位置（trunckUp位置），
                    TreeMy* & treeTemp = std::get<1>(mergeImfV[eleFirst]); //此处只是判断了 嫁接点对应的序号ele.first的tree不会出现粗支撑嫁接到细支撑的情况，一个归并点上还有其他的支撑，
                    //其他支撑可能出现粗支撑嫁接到细支撑上，这个问题需要解决？？？？？???
                    DrawTreePara& paraTemp = drawTreeParaVec[eleFirst];
                    DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                    if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR) //不允许粗支撑合并到细支撑， ele.first 这个位置的归并作废，但逻辑中并没有过滤该粗支撑合并到细中央支撑的其他位置？？？
                    { //周边树的更粗的树枝嫁接到 中央支撑树的trunck上
                        return -1;  //无效搜索
                    }
                    else
                    { //treeIndexTemp树引起的归并点在 中央支撑的sticknode位置，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？

                        maxSizeTemp = (int)eleSecond.size(); //ele.first 合并位置处的 支撑数量
                        //key = eleFirst;
                        if(maxSizeTemp > maxBranchNum)
                        {
                            return 1; //可以停止搜做
                        }
                        else
                            return 0; //继续搜索
                    }
                }
                else//mergeImfV[ ele.first] 对应到的就是中央支撑树的对自身的归并信息，太多细节上的处理耦合到了正常的逻辑流程，导致代码难理解，需要重构逻辑
                {
                    //由中央支撑树对应产生的归并点，该归并点对应的支撑归并数量
                   // maxSizeTemp = (int)eleSecond.size();
                   // key = eleFirst;
                    if(maxSizeTemp > maxBranchNum)
                    {
                        return 1;
                    }
                    else
                        return 0;
                }

            }
            else //else 情况中也存在 粗支撑嫁接到细支撑的现象，判断中只是解决了 mergeImfV[ele.first 序号的tree不会出现粗嫁接到细上
                //但归并到这个位置的其他tree可能出现粗嫁接到细上，也需要解决？？？？，这种嫁接不是嫁接在中央支撑的trunckup位置，而是下方些的位置
            {
                //去除合并导致 stick 太小或者trunck 太小的问题，否则会引起树杆绘制太细小
                float height1 =  std::abs(mergePosTemp[2]-centerTreeStickNodeP[2]);
                float height2 =  std::abs(mergePosTemp[2]-centerTreeTrunkDowmNodeP[2]);
               // if(height1 < mergePosOffsetDis || height2 < mergePosOffsetDis) //归并点位置距离中央支撑的trunckUp或者 trunckDown位置太近，舍弃
                if( height2 < mergePosOffsetDis) //height1 无所谓，因为中央支撑树的 sticknode会下拉到mergePos 位置
                {
                    return -1;
                }
                else
                {

                    int indextemp = eleFirst;
                    TreeMy* & treeTemp = std::get<1>(mergeImfV[eleFirst]);
                    DrawTreePara& paraTemp = drawTreeParaVec[eleFirst];
                    DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                    int treeTempId = treeTemp->treeId;
                    if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR)//不让粗支撑合并到细支撑
                    {
                        //treeIndexTemp树引起的归并点，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？
                        return -1;
                    }
                    else
                    {
                        //maxSizeTemp = (int)eleSecond.size();
                       // key = eleFirst;
                        if(maxSizeTemp > maxBranchNum)
                        {
                            return 1;
                        }
                        else
                            return 0;
                    }
                }
            }
        }
    }
    return -1;
}
bool TreeSupportLib::mergeTreeFast_youhua(std::vector<TreeMy*>& treeVec)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int maxBranchNum = curConfig.configOld.supportParaBar.structure.bar.brunch.maxBrunchNum;
    float mergePosDropDis = curConfig.configNew.mergePosDropDis;
    float mergeTreeSearchAroundR = TreeSupportConfigHelper::treeSupportConfig._mergeTreeSearchAroundR;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    mergeTreeSearchAroundR = anchorDistance*4; //改用锚点间距的4倍距离进行搜索 , 过去是 4* 2=8，对应这锚点间距 2.0
    float stickMinAngleToHorizontal = curConfig.configOld.supportParaBar.structure.bar.trunk.maxBranchAngle;

    float mergePosOffsetDis = TreeSupportConfigHelper::treeSupportConfig._mergePosOffsetDis;


    std::vector<DrawTreePara> drawTreeParaVec;
    for(auto& tree:treeVec)
    {
        DrawTreePara para;
        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,true,para);
        drawTreeParaVec.push_back(std::move(para));
    }

    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<treeVec.size();i++)
    {
        //KdTree::Point kdp = {treeVec[i]->supportTip.point[0],treeVec[i]->supportTip.point[1],treeVec[i]->supportTip.point[2]};
        KdTree::Point kdp ;
        kdp.x = treeVec[i]->supportTip.point[0];
        kdp.y = treeVec[i]->supportTip.point[1];
        kdp.z = treeVec[i]->supportTip.point[2];
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> visitFlagVec;
    visitFlagVec.resize(pointCloud.pts.size(),false);
    kdtree.buildIndex(pointCloud);

    std::vector<int> groundTreeGroup;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    std::vector<int> oneGroup ;
    std::vector<std::tuple<int,TreeMy*,Traits::Point>> mergeImfV;
    std::vector<int> sucTreeIndexV;
    //
    typedef struct _MergeData
    {
    public:
        int num;
        int nearestTreeIndex;
        Traits::Point mergePos;
        std::vector<int> treeIndexNeedMergeVec;
        std::vector<std::tuple<int,TreeMy*,Traits::Point>> mergeImfV;
    }MergeData;
    std::vector<MergeData> mergeDataVec;


    int cntIndex = 277;
    //int loopCnt=0;
    for(int loopCnt=0;loopCnt<3;loopCnt++)
    {
        if(loopCnt > 0 )
            mergeTreeSearchAroundR = mergeTreeSearchAroundR /2;
        for(int i=0;i<pointCloud.pts.size();i++)
        {

            //if(sumcnt > 10)
            // break;
            if(visitFlagVec[i])
                continue;
            indexDistances.clear();
            Vector centerP;
            centerP[0] = pointCloudCopy.pts[i].x;
            centerP[1] = pointCloudCopy.pts[i].y;
            centerP[2] = pointCloudCopy.pts[i].z;
            //kdtree.radiusSearch(pointCloudCopy.pts[i],10.f,indexDistances);
            float rSq = mergeTreeSearchAroundR*mergeTreeSearchAroundR;
            std::vector<std::pair<uint32_t, Scalar>> indexDistancesTemp;
            kdtree.radiusSearch(centerP,rSq,indexDistancesTemp);
            for(auto& ele:indexDistancesTemp) //优化此处
            {
                if(visitFlagVec[ele.first])
                    continue;
                else
                {
                    indexDistances.push_back(ele);
                }
            }

            /*
            std::vector<double> disVec;
            for(int k=0;k<indexDistances.size();k++)
            {
                int index = (int)indexDistances[k].first;
                Traits::Point p1(pointCloud.pts[index].x,pointCloud.pts[index].y,pointCloud.pts[index].z);
                Traits::Point p2(pointCloud.pts[i].x,pointCloud.pts[i].y,pointCloud.pts[i].z);
                double dis = Math3DHelper::distance(p1,p2);
                dis = dis;
                disVec.push_back(dis);
            }
    */
            //寻找分组中的中间支撑，中间支撑需要落地支撑优先
            groundTreeGroup.clear();
            oneGroup.clear() ;
            for(auto& ele:indexDistances)
            {
                if(visitFlagVec[ele.first])
                    continue;
                oneGroup.push_back(ele.first);
                if(treeVec[ele.first]->isGroundTree)
                {
                    groundTreeGroup.push_back(ele.first);
                }
            }

            std::vector<int>& groupTemp = (groundTreeGroup.size()==0)?oneGroup:groundTreeGroup;
            bool isGroundGroup = (groundTreeGroup.size()==0)?false:true; //优先归并到 落地支撑上去
            if(groupTemp.size() <2)
                continue;
            Traits::Point groupCenterP(0,0,0);
            for(auto& treeIndex:groupTemp)
            {
                groupCenterP += treeVec[treeIndex]->supportTip.point;
            }
            groupCenterP /= groupTemp.size();


            float maxDis = std::numeric_limits<float>::min();
            int nearestTreeIndex = -1;
            int nearestTreeId = -1;
            /*
            for(int k=0;k<indexDistances.size();k++) //主干最长的支撑
            {

                int treeIndex = indexDistances[k].first;
                if(visitFlagVec[treeIndex])
                    continue;
                float dis = Math3DHelper::distance(treeVec[treeIndex]->stickNode->point,treeVec[treeIndex]->jointPointVec[0]->point);
                if(dis>maxDis)
                {
                    maxDis = dis;
                    nearestTreeIndex = treeIndex;
                }
            }
            */
            float minDis = std::numeric_limits<float>::max();
            for(int k=0;k<indexDistances.size();k++) //距离中央最近的支撑 ，，如果有落地支撑，此处并没有做到一定是落地支撑优先，因为可能落模型支撑是最靠近中心的？？？
            {

                int treeIndex = indexDistances[k].first;
                if(visitFlagVec[treeIndex])
                    continue;
                if(isGroundGroup && !treeVec[treeIndex]->isGroundTree)//存在落地支撑优先的分组中落模型的支撑不作为中央支撑，也就是只要有落地支撑在分组中则一定优先落地支撑
                {
                        continue;
                }
                //没有落地支撑的分组，则计算改组中所有支撑到中心点的距离，对于有落地支撑的分组，则只计算其中的落地支撑到中心点的距离
                float dis = Math3DHelper::distance(treeVec[treeIndex]->supportTip.point,groupCenterP);
                if(dis < minDis )
                {
                    minDis = dis;
                    nearestTreeIndex = treeIndex;
                }
            }
            //对indexDistances 按照距离中央树的距离重新排序，越近的越优先合并，这样可以减少支撑结果中的支撑交叉现象
            TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            std::sort(indexDistances.begin(),indexDistances.end(),[&](std::pair<uint32_t, Scalar>& ele1,std::pair<uint32_t, Scalar>& ele2)
                      {
                          int treeIndex1 = ele1.first;
                          int treeIndex2 = ele2.first;
                          TreeMy* & tree1 = treeVec[treeIndex1];
                          TreeMy* & tree2 = treeVec[treeIndex2];
                          float dis1 = Math3DHelper::distanceSquare(tree1->supportTip.point,treeCenter->supportTip.point);
                          float dis2 = Math3DHelper::distanceSquare(tree2->supportTip.point,treeCenter->supportTip.point);
                          return dis1 < dis2;
                      });
            nearestTreeId = treeVec[nearestTreeIndex]->treeId;
            mergeImfV.clear();
            for(int k=0;k<indexDistances.size();k++)
            {
                int treeIndex = indexDistances[k].first;
                //int nearestTreeIndex = i;
                if(visitFlagVec[treeIndex])
                    continue;
                TreeMy* & treeCur = treeVec[treeIndex];
                Traits::Point mergePos;
                //中央支撑树自己合并到自己身上
                if(treeIndex == nearestTreeIndex)//周围树合并到中央支撑后，中央支撑的数据结构也需要做调整，改变内部的节点关系
                {
                    mergePos = treeCenter->stickNode->point;
                    mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //这个是中心支撑杆，支撑杆需要 stickNode 位置下移动
                    continue;
                }
                //if(mergeImfV.size() > 50)// indexDistances 存在容量为 1400多的数据量，严重影响速度，限定大小，但 nearestTreeIndex 需要加入到  mergeImfV
                   if(mergeImfV.size() > 50) //影响速度 50
                    continue;


                Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                float horizontalDis = Math3DHelper::distance(Traits::Point(upLinkDownP[0],upLinkDownP[1],0),Traits::Point(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
                float verticalOffset = std::tan(Math3DHelper::angleToRadian(stickMinAngleToHorizontal))*horizontalDis;
                if((upLinkDownP[2]- verticalOffset) <  treeCenter->jointPointVec[0]->point[2])//理想归并点在 中央支撑的trunck 下方
                    continue;
                mergePos = {treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],(upLinkDownP[2]- verticalOffset) };
                if((upLinkDownP[2]- verticalOffset) >  treeCenter->stickNode->point[2]) //理想归并点在 中央支撑的trunck 上方，下移归并点
                {
                    mergePos = treeCenter->stickNode->point;
                }
                //treeCur合并到中央支撑上去时对 stick进行碰撞检测
                float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
                float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
                float scale = treeCur->isAdaptivePara ? treeCur->upLinkScale : 1.f;
                //bool isColl =  collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePos,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                //if(isColl)//上述方式的合并位置导致stick 穿模，但并不能说明向上述合并点的下方合并会引起穿模，所以此处会造成支撑合并丢失？？？？？？？？？
                  //  continue;
                //此处不再做穿模检测，而是后续做将归并点上方的支撑挪动到同一个归并点时再做穿模检测，这样可以让树有更多的归并机会
                mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //多条支撑的 mergePos 可能是同一个位置，所以代码中需要做这种特殊考虑，目前下述代码支持这种特殊情况

            }

            if(mergeImfV.size() < 2) //只有当前中心支撑，所以不用做处理，保留原样
                continue;
            //以上获取到各个周围支撑合并到中央支撑时的  合并点 位置，接下来对合并点自上而下排序
            //mergeImfV 从上到下排列，排序好后里面可能出现多个合并点在同一个位置上，一根树映射一个mergeImfV元素，
            //但因为共享相同合并点的树有作为 mergeImfV的独立元素，这些元素都会被遍历到，所以终究还是能找到这个共享合并点的最多数量的合并方式，这种共享合并点通常就是中央支撑树的trunckUp点
            std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,Traits::Point>& ele1,std::tuple<int,TreeMy*,Traits::Point>& ele2)
                      {
                          return std::get<2>(ele1)[2] > std::get<2>(ele2)[2];
                      });
            std::map<int,std::vector<int>> mergePosMap;


            //简化过滤mergeImfV 中的重合的归并点
            std::vector<bool> mergeImfFlagV;
            mergeImfFlagV.resize(mergeImfV.size(),true);
            for(int t=0;t<mergeImfV.size();t++)
            {
                Traits::Point mergePosTemp =  std::get<2>(mergeImfV[t]); //t序号是要合并的位置，m:[0,t]是要合并到t位置的树
                if(t<(mergeImfV.size()-1))
                {
                    Traits::Point mergePosTempNext =  std::get<2>(mergeImfV[t+1]);
                    if(std::abs(mergePosTempNext[0]-mergePosTemp[0])<1e-6 && std::abs(mergePosTempNext[1]-mergePosTemp[1])<1e-6  && std::abs(mergePosTempNext[2]-mergePosTemp[2])<1e-6 )
                    {
                        //重合的归并点
                        mergeImfFlagV[t] = false; //舍弃的归并点，因为有重合,保留下方归并点，这样让上方的tree归并到下方点。
                    }

                }

            }

            //mergeImfV排序过，按照归并点从上到下的顺序排序
            //mergeImfV 支持上下顺序中出现同一个位置重复的归并点
            int maxSizeTemp = 0;
            int key = -1; //找出最合适的归并位置 key
            Traits::Point mergePosUp;
            Traits::Point centerTreeStickNodeP = treeCenter->stickNode->point; //中央树的trunckUp点
            Traits::Point centerTreeTrunkDowmNodeP = treeCenter->jointPointVec[0]->point;
            //for(int t=0;t<mergeImfV.size();t++) //找出每个关节点位置假定上方支撑都下移合并到同一个关节点，这个关节点上成功合并的支撑索引Vector
            for(int t=mergeImfV.size()-1;t<mergeImfV.size();t--)//大部分时候就是需要全遍历，再所难免，这段循环代码是影响效率的关键地方，两层循环，每个支撑点都需要做一次这个两层循环
            {//很难高效的做到提前终止这段两层循环
                if(!mergeImfFlagV[t])
                    continue;
                Traits::Point mergePosTemp =  std::get<2>(mergeImfV[t]); //t序号是要合并的位置，m:[0,t]是要合并到t位置的树
                //std::vector<int> sucTreeIndexV;
                sucTreeIndexV.clear();
                bool isTryMergeSuc = true;
                for(int m=0;m<=t;m++)//想法是中央支撑也需要当做特殊的周围树进行归并操作
                {
                    TreeMy* & treeTemp = std::get<1>(mergeImfV[m]);

                    Traits::Point upLinkDownP = treeTemp->leafNodeVec[0]->pre->point;
                    float scale = treeTemp->isAdaptivePara ? treeTemp->upLinkScale : 1.f;
                    if(nearestTreeId == treeTemp->treeId) //如果是当前中心支撑，且upLinkDownP 就是 mergePosTemp，即无需做进一步合并处理，则直接加入 sucTreeIndexV
                    {
                        //此处不能用 if(!treeTemp->isHasStick，因为这样的话每次外层循环重新一轮，即不论归并到哪个t位置，都会有 nearestTreeId == treeTemp->treeId的情况出现，然后nearestTreeId 支撑会被加入 sucTreeIndexV
                        //if(!treeTemp->isHasStick) //此处中心树可能是竖直的树，没有stick,所以 upLinkDownP，mergePosTemp是重合点，不需要计算，如果进入到 checkConeCollision，则会引起getAntiCollisionR 计算出 nan值。
                        //对于有stick的中央支撑树对自身的归并，mergePosTemp即便是sticknode位置，紧接着下面流程的碰撞检测不会出现异常，虽然因为stick不变所以也没必要做多余的碰撞检测
                        //此处可以修改为中央支撑的sticknode 为mergePosTemp时，保留不变，不需要做后续的碰撞检测
                        if(std::abs(upLinkDownP[0]-mergePosTemp[0])<1e-6 && std::abs(upLinkDownP[1]-mergePosTemp[1])<1e-6  && std::abs(upLinkDownP[2]-mergePosTemp[2])<1e-6 )
                        {
                            //当 归并到 t=0 位置时，nearestTreeId支撑的 upLinkDownP如果刚巧是 mergePosTemp，即nearestTreeId树没有stick,且归并点就是 upLinkDownP位置，这时会引起后续的 checkConeCollision 异常，所以此处做这个处理
                            sucTreeIndexV.push_back(m);
                            continue;
                        }
                        // scale = treeTemp->isAdaptivePara ? treeTemp->wholeScale : 1.f;
                    }
                    //归并位置t>0时，nearestTreeId如果没有stick,那么会把 （upLinkDownP，mergePosTemp）变成 stick
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);

                    if(!isColl)
                        sucTreeIndexV.push_back(m);
                    else if(nearestTreeId == treeTemp->treeId) //在当前归并到 t位置的尝试中，若中心支撑上下挪动 stick ，新的stick 与模型碰撞，则在这个 mergePosTemp位置不适合合并，中央支撑挪动出现stick穿模则直接作废当前归并位置的的整个归并
                    {
                        isTryMergeSuc = false;
                        break;
                    }
                    if(m==t && isColl) //t位置的支撑树是该归并点的发起树，如果这颗树都出现stick穿模了，那简单处理就作废，当然也可以有更好的保留该归并点的处理方式，比如去除t支撑树，保留该归并点？？？
                    {
                        //这种大不了引发t位置归并点的支撑树不存入sucTreeIndexV，但其他支撑树仍旧存入
                        //isTryMergeSuc = false; // 这两行代码注释后引起 "if(maxSizeTemp <= 0 ) i==" ？？？？？？？？
                       // break;
                    }

                }
                if(isTryMergeSuc)
                {
                    int mergeTrunckNum = sucTreeIndexV.size();
                    //t位置可以归并的各根树为 sucTreeIndexV，t位置与周围被归并的树序号产生一对一映射，所以上下t1,t2可能在同一个实际位置
                    if(mergeTrunckNum > 0)
                    {
                        if(mergePosMap.size()==0)
                        {
                            mergePosUp = std::get<2>(mergeImfV[t]);
                        }
                        Traits::Point mergePosTemp = std::get<2>(mergeImfV[t]);
                        float verticalDis = mergePosUp[2] - mergePosTemp[2];
                        if(verticalDis < mergePosDropDis) //5,10,50
                        {
                            mergePosMap[t] = std::move(sucTreeIndexV); //记录归并位置为t 时的归并结果,sucTreeIndexV中的值对应到 mergeImfV的索引
                            int statusRes = isStopMergePosSearch( drawTreeParaVec,t,mergePosMap[t],mergeImfV, centerTreeStickNodeP, centerTreeTrunkDowmNodeP,nearestTreeIndex, mergePosOffsetDis,maxBranchNum);
                            if(statusRes==1)
                            {
                                maxSizeTemp = mergePosMap[t].size();
                                key = t;
                                break;
                            }
                            else if(statusRes== 0 )
                            {
                                int sizeTemp = mergePosMap[t].size(); //ele.first 合并位置处的 支撑数量
                                if(sizeTemp > maxSizeTemp)
                                {
                                    maxSizeTemp = sizeTemp;
                                    key = t;
                                }

                            }
                            else //无效搜索 无效搜索需不要 删除 mergePosMap[t] ,是否会影响到其他地方
                            {
                                //mergePosMap.erase(t);
                            }
                        }
                        else
                        {
                            if(mergePosMap.size() > 0) //后续的遍历都会得到 verticalDis > mergePosDropDis 的结果，提前终止,也就是不能出现归并点下落太过分的情况，不美观，这行代码之后的其他归并情况都 下落太多
                                break;
                        }

                    }
                    //  if(mergeTrunckNum > 3) //3根支撑合并 即可,可以尽量多的支撑，从中挑选距离最近的支撑做合并
                    //    break;
                }

            }
            if(mergePosMap.size()==0) //中央支撑树的归并点在 mergeImfv 中也并非排 第 0 序号，导致轮到中央支撑计算归并时会因为附带其他也归并到这个位置的树也同时计算，这样上方代码中就可能出现 mergePosMap.size()==0，取消归并即可
            {
                // visitFlagVec[nearestTreeIndex] = true; //不做设置，方便下次归并到其他中央支撑上去
                continue;
            }
            //mergePosMap归并到每个归并点上的情况统计完成，接下来求出归并数量最多的归并点


/*
            for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
            {
                if(ele.second.size() >maxSizeTemp)
                {
                    if(maxSizeTemp > maxBranchNum) //自上而下查找最适合的归并位置，最多就到这个数量就行，合适的位置已经有了
                        break;
                    Traits::Point mergePosTemp = std::get<2>(mergeImfV[ ele.first] );
                    if(std::abs(centerTreeStickNodeP[0]-mergePosTemp[0])<1e-6 && std::abs(centerTreeStickNodeP[1]-mergePosTemp[1])<1e-6  && std::abs(centerTreeStickNodeP[2]-mergePosTemp[2])<1e-6 )
                    {
                        //可能存在周边树的理想归并点在中央树的trunck 上方，然后归并点下移到 中央树trunck 的上方点。
                        int treeIndexTemp = std::get<0>(mergeImfV[ele.first]);
                        if(treeIndexTemp != nearestTreeIndex)
                        {
                            //非中央支撑treeIndexTemp引起的归并位置点，该位置点刚好是中央支撑的sticknode位置（trunckUp位置），
                            TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]); //此处只是判断了 嫁接点对应的序号ele.first的tree不会出现粗支撑嫁接到细支撑的情况，一个归并点上还有其他的支撑，
                            //其他支撑可能出现粗支撑嫁接到细支撑上，这个问题需要解决？？？？？???
                            DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                            DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR) //不允许粗支撑合并到细支撑， ele.first 这个位置的归并作废，但逻辑中并没有过滤该粗支撑合并到细中央支撑的其他位置？？？
                            { //周边树的更粗的树枝嫁接到 中央支撑树的trunck上
                                continue;
                            }
                            else
                            { //treeIndexTemp树引起的归并点在 中央支撑的sticknode位置，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？
                                maxSizeTemp = (int)ele.second.size(); //ele.first 合并位置处的 支撑数量
                                key = ele.first;
                            }
                        }
                        else//mergeImfV[ ele.first] 对应到的就是中央支撑树的对自身的归并信息，太多细节上的处理耦合到了正常的逻辑流程，导致代码难理解，需要重构逻辑
                        {
                            //由中央支撑树对应产生的归并点，该归并点对应的支撑归并数量
                            maxSizeTemp = (int)ele.second.size();
                            key = ele.first;
                        }

                    }
                    else //else 情况中也存在 粗支撑嫁接到细支撑的现象，判断中只是解决了 mergeImfV[ele.first 序号的tree不会出现粗嫁接到细上
                        //但归并到这个位置的其他tree可能出现粗嫁接到细上，也需要解决？？？？，这种嫁接不是嫁接在中央支撑的trunckup位置，而是下方些的位置
                    {
                        //去除合并导致 stick 太小或者trunck 太小的问题，否则会引起树杆绘制太细小
                        float height1 =  std::abs(mergePosTemp[2]-centerTreeStickNodeP[2]);
                        float height2 =  std::abs(mergePosTemp[2]-centerTreeTrunkDowmNodeP[2]);
                        if(height1 < mergePosOffsetDis || height2 < mergePosOffsetDis) //归并点位置距离中央支撑的trunckUp或者 trunckDown位置太近，舍弃
                        {
                            continue;
                        }
                        else
                        {

                            int indextemp = ele.first;
                            TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]);
                            DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                            DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                            int treeTempId = treeTemp->treeId;
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR)//不让粗支撑合并到细支撑
                            {
                                //treeIndexTemp树引起的归并点，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？
                                continue;
                            }
                            else
                            {
                                maxSizeTemp = (int)ele.second.size();
                                key = ele.first;
                            }
                        }
                    }


                }
            }
            */
            if(maxSizeTemp < 1 ) //这个基本不会发生，因为其中至少有中央支撑，这根支撑使得 maxSizeTemp 至少为 1
            {
                continue;
            }
            //TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            Traits::Point supportTipCenter = treeCenter->leafNodeVec[0]->point;
            supportTipCenter[2] = 0; //合并到 key 这个归并点上的各个tree中，按照由近到远的方式进行先后归并，归并到允许的数量后就停止
            std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑,   mergePosMap[key] 最合适的归并位置信息
            //treeIndexNeedMergeVec 中存在粗合并到细的可能性？？？
            std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
                      {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                          TreeMy* & treeEle1 = std::get<1>(mergeImfV[ ele1] );
                          TreeMy* & treeEle2 = std::get<1>(mergeImfV[ ele2] );
                          Traits::Point supportTip1 = treeEle1->leafNodeVec[0]->point;
                          Traits::Point supportTip2 = treeEle2->leafNodeVec[0]->point;
                          supportTip1[2] = 0;
                          supportTip2[2] = 0;
                          return Math3DHelper::distanceSquare(supportTip1,supportTipCenter) < Math3DHelper::distanceSquare(supportTip2,supportTipCenter);
                      });

            Traits::Point mergePos = std::get<2>(mergeImfV[ key ]);         //mergeImfV排序过，按照归并点从上到下的顺序排序，key位置映射得到最初初始化时归并点在该位置的树的信息，从中得到归并点坐标

            int susCnt = 0;
            for(int i=0;i<treeIndexNeedMergeVec.size();i++)//执行合并过程
            {
                TreeMy* & treeCur = std::get<1>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
                int treeIndex =  std::get<0>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
                susCnt++;
                visitFlagVec[treeIndex] = true;
                visitFlagVec[nearestTreeIndex] = true;

                if(susCnt >=maxBranchNum)
                    break;
            }
            mergeDataVec.push_back({susCnt,nearestTreeIndex,mergePos,treeIndexNeedMergeVec,mergeImfV});


        }

    }


    std::cout<<"mergeDataVec.size== "<<mergeDataVec.size()<<std::endl;
#pragma omp parallel for num_threads(5) schedule(dynamic,1000)
    for(int k=0;k<mergeDataVec.size();k++)
    {

        MergeData& mergeData = mergeDataVec[k];
        for(int i=0;i<mergeData.num;i++)//执行合并过程
        {
            TreeMy* & treeCur = std::get<1>(mergeData.mergeImfV[ mergeData.treeIndexNeedMergeVec[i] ]);
            int treeIndex =  std::get<0>(mergeData.mergeImfV[ mergeData.treeIndexNeedMergeVec[i] ]);
            TreeMy* & treeCenter = treeVec[mergeData.nearestTreeIndex];

            if(treeCur->isHasStick)
            {
                treeCur->stickNode->point = mergeData.mergePos;
                if(treeIndex != mergeData.nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;

                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;

                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }

            }
            else
            {
                Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                if(treeIndex == mergeData.nearestTreeIndex)
                {
                    if(std::abs(upLinkDownP[0]-mergeData.mergePos[0])<1e-6 && std::abs(upLinkDownP[1]-mergeData.mergePos[1])<1e-6  && std::abs(upLinkDownP[2]-mergeData.mergePos[2])<1e-6 )
                    {
                        continue; //中心支撑，且 mergePos 就是原先的 upLinkDownP，这种情况不用处理
                    }
                }
                //即便当前执行的是中央支撑的自身归并，也走下面流程
                NodeMy* link = new NodeMy();
                link->childNodeList.push_back(treeCur->leafNodeVec[0]);
                treeCur->leafNodeVec[0]->pre = link;
                link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                link->treeId = treeCur->treeId;
                link->attr = LINK_NODE;
                link->point = treeCur->stickNode->point;
                link->pre = treeCur->stickNode;
                treeCur->stickNode->childNodeList[0] = link;
                treeCur->stickNode->point = mergeData.mergePos;
                treeCur->isHasStick = true;
                #pragma omp critical(noConcurrentArea)
                {
                    m_idToNodeMap[link->nodeId] = link;

                }
                if(treeIndex != mergeData.nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;

                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;

                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }
            }
            if(treeIndex != mergeData.nearestTreeIndex) // treeIndex == mergeData.nearestTreeIndex 的isMergeFrom，isMergeTo的处理会在 此段代码中囊括
            {
                treeCur->mergeToTreeId = treeVec[mergeData.nearestTreeIndex]->treeId;
                treeCur->isMergeFrom = true;
                treeCur->isMergeTo= false;
                #pragma omp critical(noConcurrentArea)
                {
                    treeVec[mergeData.nearestTreeIndex]->isMergeFrom = false;
                    treeVec[mergeData.nearestTreeIndex]->isMergeTo = true;
                }
            }

            Traits::Point p1 = treeCur->stickNode->point;
            Traits::Point p2 = treeCur->stickNode->childNodeList[0]->point;
            if(std::abs(p1[0]-p2[0])<1e-6 && std::abs(p1[1]-p2[1])<1e-6  && std::abs(p1[2]-p2[2])<1e-6 )
            {
                p1 = p2;
                std::cout<<"zyl p1 p2 k=="<<k<<" i="<< i<<std::endl;
            }

        }

    }

    return true;

}

bool TreeSupportLib::mergeTreeFast(std::vector<TreeMy*>& treeVec,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int maxBranchNum = curConfig.configOld.supportParaBar.structure.bar.brunch.maxBrunchNum;
    float mergePosDropDis = curConfig.configNew.mergePosDropDis;
    float mergeTreeSearchAroundR = TreeSupportConfigHelper::treeSupportConfig._mergeTreeSearchAroundR;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    mergeTreeSearchAroundR = anchorDistance*4; //改用锚点间距的4倍距离进行搜索 , 过去是 4* 2=8，对应这锚点间距 2.0
    float stickMinAngleToHorizontal = curConfig.configOld.supportParaBar.structure.bar.trunk.maxBranchAngle;
    float stickMaxHorizontalLength = curConfig.configNew._stickMaxHorizontalLength;
    float mergePosOffsetDis = TreeSupportConfigHelper::treeSupportConfig._mergePosOffsetDis;

    float groundTreeMinMergeTrunckHight = curConfig.configNew.groundTreeMinMergeTrunckHight;
    //groundTreeMinMergeTrunckHight = 5.f; //调试的高度
    std::vector<DrawTreePara> drawTreeParaVec;
    for(auto& tree:treeVec)
    {
        DrawTreePara para;
        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,true,para);
        drawTreeParaVec.push_back(std::move(para));
    }

    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<treeVec.size();i++)
    {
        //KdTree::Point kdp = {treeVec[i]->supportTip.point[0],treeVec[i]->supportTip.point[1],treeVec[i]->supportTip.point[2]};
        KdTree::Point kdp ;
        kdp.x = treeVec[i]->supportTip.point[0];
        kdp.y = treeVec[i]->supportTip.point[1];
        kdp.z = treeVec[i]->supportTip.point[2];
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> visitFlagVec;
    visitFlagVec.resize(pointCloud.pts.size(),false);
    kdtree.buildIndex(pointCloud);

    std::vector<int> groundTreeGroup;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    std::vector<int> oneGroup ;
    std::vector<std::tuple<int,TreeMy*,Traits::Point>> mergeImfV;
    std::vector<int> sucTreeIndexV;
    //
    typedef struct _MergeData
    {
    public:
        int num;
        int nearestTreeIndex;
        Traits::Point mergePos;
        std::vector<int> treeIndexNeedMergeVec;
        std::vector<std::tuple<int,TreeMy*,Traits::Point>> mergeImfV;
    }MergeData;
    std::vector<MergeData> mergeDataVec;


    int cntIndex = 277;
    for(int loopCnt=0;loopCnt<3;loopCnt++)
    {
        if(loopCnt > 0 )
            mergeTreeSearchAroundR = mergeTreeSearchAroundR /2;
        for(int i=0;i<pointCloud.pts.size();i++)
        {
            if(processManeger.isNeedStop)
            {
                continue;
            }
            {
                if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
            }

            //if(sumcnt > 10)
            // break;
            if(visitFlagVec[i])
                continue;
            indexDistances.clear();
            Vector centerP;
            centerP[0] = pointCloudCopy.pts[i].x;
            centerP[1] = pointCloudCopy.pts[i].y;
            centerP[2] = pointCloudCopy.pts[i].z;
            //kdtree.radiusSearch(pointCloudCopy.pts[i],10.f,indexDistances);
            float rSq = mergeTreeSearchAroundR*mergeTreeSearchAroundR;
            kdtree.radiusSearch(centerP,rSq,indexDistances);

            /*
            std::vector<double> disVec;
            for(int k=0;k<indexDistances.size();k++)
            {
                int index = (int)indexDistances[k].first;
                Traits::Point p1(pointCloud.pts[index].x,pointCloud.pts[index].y,pointCloud.pts[index].z);
                Traits::Point p2(pointCloud.pts[i].x,pointCloud.pts[i].y,pointCloud.pts[i].z);
                double dis = Math3DHelper::distance(p1,p2);
                dis = dis;
                disVec.push_back(dis);
            }
    */
            //寻找分组中的中间支撑，中间支撑需要落地支撑优先
            groundTreeGroup.clear();
            oneGroup.clear() ;
            for(auto& ele:indexDistances)
            {
                if(visitFlagVec[ele.first])
                    continue;
                //此处设置落平台很短trunck 的支撑为独立不用归并
                {
                    if(treeVec[ele.first]->isGroundTree)
                    {
                       // if(treeVec[ele.first]->stickNode->point[2] < 5.f)
                        if(treeVec[ele.first]->supportTip.point[2] < groundTreeMinMergeTrunckHight) //限制落地支撑太短的不参与归并
                        {
                            visitFlagVec[ele.first] = true;
                            continue;
                        }
                    }
                }
                oneGroup.push_back(ele.first);
                if(treeVec[ele.first]->isGroundTree)
                {
                    groundTreeGroup.push_back(ele.first);
                }
            }

            std::vector<int>& groupTemp = (groundTreeGroup.size()==0)?oneGroup:groundTreeGroup;
            bool isGroundGroup = (groundTreeGroup.size()==0)?false:true; //优先归并到 落地支撑上去
            if(groupTemp.size() <2)
                continue;
            Traits::Point groupCenterP(0,0,0);
            for(auto& treeIndex:groupTemp)
            {
                groupCenterP += treeVec[treeIndex]->supportTip.point;
            }
            groupCenterP /= groupTemp.size();


            float maxDis = std::numeric_limits<float>::min();
            int nearestTreeIndex = -1;
            int nearestTreeId = -1;
            /*
            for(int k=0;k<indexDistances.size();k++) //主干最长的支撑
            {

                int treeIndex = indexDistances[k].first;
                if(visitFlagVec[treeIndex])
                    continue;
                float dis = Math3DHelper::distance(treeVec[treeIndex]->stickNode->point,treeVec[treeIndex]->jointPointVec[0]->point);
                if(dis>maxDis)
                {
                    maxDis = dis;
                    nearestTreeIndex = treeIndex;
                }
            }
            */
            float minDis = std::numeric_limits<float>::max();
            for(int k=0;k<indexDistances.size();k++) //距离中央最近的支撑 ，，如果有落地支撑，此处并没有做到一定是落地支撑优先，因为可能落模型支撑是最靠近中心的？？？
            {

                int treeIndex = indexDistances[k].first;
                if(visitFlagVec[treeIndex])
                    continue;
                if(isGroundGroup && !treeVec[treeIndex]->isGroundTree)//存在落地支撑优先的分组中落模型的支撑不作为中央支撑，也就是只要有落地支撑在分组中则一定优先落地支撑
                {
                        continue;
                }
                //没有落地支撑的分组，则计算改组中所有支撑到中心点的距离，对于有落地支撑的分组，则只计算其中的落地支撑到中心点的距离
                float dis = Math3DHelper::distance(treeVec[treeIndex]->supportTip.point,groupCenterP);
                if(dis < minDis )
                {
                    minDis = dis;
                    nearestTreeIndex = treeIndex;
                }
            }
            //对indexDistances 按照距离中央树的距离重新排序，越近的越优先合并，这样可以减少支撑结果中的支撑交叉现象
            TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            std::sort(indexDistances.begin(),indexDistances.end(),[&](std::pair<uint32_t, Scalar>& ele1,std::pair<uint32_t, Scalar>& ele2)
                      {
                          int treeIndex1 = ele1.first;
                          int treeIndex2 = ele2.first;
                          TreeMy* & tree1 = treeVec[treeIndex1];
                          TreeMy* & tree2 = treeVec[treeIndex2];
                          float dis1 = Math3DHelper::distance(tree1->supportTip.point,treeCenter->supportTip.point);
                          float dis2 = Math3DHelper::distance(tree2->supportTip.point,treeCenter->supportTip.point);
                          return dis1 < dis2;
                      });
            nearestTreeId = treeVec[nearestTreeIndex]->treeId;
            mergeImfV.clear();
            for(int k=0;k<indexDistances.size();k++)
            {
                int treeIndex = indexDistances[k].first;
                //int nearestTreeIndex = i;
                if(visitFlagVec[treeIndex])
                    continue;
                TreeMy* & treeCur = treeVec[treeIndex];
                double stickHorizontalDis = Math3DHelper::distanceInXY( treeCur->leafNodeVec[0]->pre->point,treeCenter->jointPointVec[0]->point);
                if(stickHorizontalDis > stickMaxHorizontalLength)//水平方向到支撑杆的距离超出了允许的stick的最大长度，这个变量作为阈值不合理，存在问题，需求上是锚点到主干的水平距离而不是stick的水平距离
                    continue;
                Traits::Point mergePos;
                //中央支撑树自己合并到自己身上
                if(treeIndex == nearestTreeIndex)//周围树合并到中央支撑后，中央支撑的数据结构也需要做调整，改变内部的节点关系
                {
                    mergePos = treeCenter->stickNode->point;
                    mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //这个是中心支撑杆，支撑杆需要 stickNode 位置下移动
                    continue;
                }
                //if(mergeImfV.size() > 50)// indexDistances 存在容量为 1400多的数据量，严重影响速度，限定大小，但 nearestTreeIndex 需要加入到  mergeImfV
                   if(mergeImfV.size() > 15) //影响速度 50 ,直接决定两层循环的循环次数
                    continue;


                Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                float horizontalDis = Math3DHelper::distance(Traits::Point(upLinkDownP[0],upLinkDownP[1],0),Traits::Point(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
                float verticalOffset = std::tan(Math3DHelper::angleToRadian(stickMinAngleToHorizontal))*horizontalDis;
                if((upLinkDownP[2]- verticalOffset) <  treeCenter->jointPointVec[0]->point[2])//理想归并点在 中央支撑的trunck 下方
                    continue;
                mergePos = {treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],(upLinkDownP[2]- verticalOffset) };
                if((upLinkDownP[2]- verticalOffset) >  treeCenter->stickNode->point[2]) //理想归并点在 中央支撑的trunck 上方，下移归并点
                {
                    mergePos = treeCenter->stickNode->point;
                }
                //treeCur合并到中央支撑上去时对 stick进行碰撞检测
                float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
                float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
                float scale = treeCur->isAdaptivePara ? treeCur->upLinkScale : 1.f;
                //bool isColl =  collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePos,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                //if(isColl)//上述方式的合并位置导致stick 穿模，但并不能说明向上述合并点的下方合并会引起穿模，所以此处会造成支撑合并丢失？？？？？？？？？
                  //  continue;
                //此处不再做穿模检测，而是后续做将归并点上方的支撑挪动到同一个归并点时再做穿模检测，这样可以让树有更多的归并机会
                mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //多条支撑的 mergePos 可能是同一个位置，所以代码中需要做这种特殊考虑，目前下述代码支持这种特殊情况

            }

            if(mergeImfV.size() < 2) //只有当前中心支撑，所以不用做处理，保留原样
                continue;
            //以上获取到各个周围支撑合并到中央支撑时的  合并点 位置，接下来对合并点自上而下排序
            //mergeImfV 从上到下排列，排序好后里面可能出现多个合并点在同一个位置上，一根树映射一个mergeImfV元素，
            //但因为共享相同合并点的树有作为 mergeImfV的独立元素，这些元素都会被遍历到，所以终究还是能找到这个共享合并点的最多数量的合并方式，这种共享合并点通常就是中央支撑树的trunckUp点
            std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,Traits::Point>& ele1,std::tuple<int,TreeMy*,Traits::Point>& ele2)
                      {
                          return std::get<2>(ele1)[2] > std::get<2>(ele2)[2];
                      });
            std::map<int,std::vector<int>> mergePosMap;


            //mergeImfV排序过，按照归并点从上到下的顺序排序
            //mergeImfV 支持上下顺序中出现同一个位置重复的归并点
            Traits::Point mergePosUp;
            for(int t=0;t<mergeImfV.size();t++) //找出每个关节点位置假定上方支撑都下移合并到同一个关节点，这个关节点上成功合并的支撑索引Vector
            {
                //std::vector<int> sucTreeIndexV;
                sucTreeIndexV.clear();
                bool isTryMergeSuc = true;
                for(int m=0;m<=t;m++)//想法是中央支撑也需要当做特殊的周围树进行归并操作
                {
                    TreeMy* & treeTemp = std::get<1>(mergeImfV[m]);
                    Traits::Point mergePosTemp =  std::get<2>(mergeImfV[t]); //t序号是要合并的位置，m:[0,t]是要合并到t位置的树
                    Traits::Point upLinkDownP = treeTemp->leafNodeVec[0]->pre->point;
                    float scale = treeTemp->isAdaptivePara ? treeTemp->upLinkScale : 1.f;
                    if(nearestTreeId == treeTemp->treeId) //如果是当前中心支撑，且upLinkDownP 就是 mergePosTemp，即无需做进一步合并处理，则直接加入 sucTreeIndexV
                    {
                        //此处不能用 if(!treeTemp->isHasStick，因为这样的话每次外层循环重新一轮，即不论归并到哪个t位置，都会有 nearestTreeId == treeTemp->treeId的情况出现，然后nearestTreeId 支撑会被加入 sucTreeIndexV
                        //if(!treeTemp->isHasStick) //此处中心树可能是竖直的树，没有stick,所以 upLinkDownP，mergePosTemp是重合点，不需要计算，如果进入到 checkConeCollision，则会引起getAntiCollisionR 计算出 nan值。
                        //对于有stick的中央支撑树对自身的归并，mergePosTemp即便是sticknode位置，紧接着下面流程的碰撞检测不会出现异常，虽然因为stick不变所以也没必要做多余的碰撞检测
                        //此处可以修改为中央支撑的sticknode 为mergePosTemp时，保留不变，不需要做后续的碰撞检测
                        if(std::abs(upLinkDownP[0]-mergePosTemp[0])<1e-6 && std::abs(upLinkDownP[1]-mergePosTemp[1])<1e-6  && std::abs(upLinkDownP[2]-mergePosTemp[2])<1e-6 )
                        {
                            //当 归并到 t=0 位置时，nearestTreeId支撑的 upLinkDownP如果刚巧是 mergePosTemp，即nearestTreeId树没有stick,且归并点就是 upLinkDownP位置，这时会引起后续的 checkConeCollision 异常，所以此处做这个处理
                            sucTreeIndexV.push_back(m);
                            continue;
                        }
                        // scale = treeTemp->isAdaptivePara ? treeTemp->wholeScale : 1.f;
                    }
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    //归并位置t>0时，nearestTreeId如果没有stick,那么会把 （upLinkDownP，mergePosTemp）变成 stick
                    bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);

                    if(!isColl)
                        sucTreeIndexV.push_back(m);
                    else if(nearestTreeId == treeTemp->treeId) //在当前归并到 t位置的尝试中，若中心支撑上下挪动 stick ，新的stick 与模型碰撞，则在这个 mergePosTemp位置不适合合并，中央支撑挪动出现stick穿模则直接作废当前归并位置的的整个归并
                    {
                        isTryMergeSuc = false;
                        break;
                    }
                    if(m==t && isColl) //t位置的支撑树是该归并点的发起树，如果这颗树都出现stick穿模了，那简单处理就作废，当然也可以有更好的保留该归并点的处理方式，比如去除t支撑树，保留该归并点？？？
                    {
                        //这种大不了引发t位置归并点的支撑树不存入sucTreeIndexV，但其他支撑树仍旧存入
                        //isTryMergeSuc = false; // 这两行代码注释后引起 "if(maxSizeTemp <= 0 ) i==" ？？？？？？？？
                       // break;
                    }

                }
                if(isTryMergeSuc)
                {
                    int mergeTrunckNum = sucTreeIndexV.size();
                    //t位置可以归并的各根树为 sucTreeIndexV，t位置与周围被归并的树序号产生一对一映射，所以上下t1,t2可能在同一个实际位置
                    if(mergeTrunckNum > 0)
                    {
                        if(mergePosMap.size()==0)
                        {
                            mergePosUp = std::get<2>(mergeImfV[t]);
                        }
                        Traits::Point mergePosTemp = std::get<2>(mergeImfV[t]);
                        float verticalDis = mergePosUp[2] - mergePosTemp[2];
                        if(verticalDis < mergePosDropDis) //5,10,50
                            mergePosMap[t] = std::move(sucTreeIndexV); //记录归并位置为t 时的归并结果,sucTreeIndexV中的值对应到 mergeImfV的索引
                        else
                        {
                            if(mergePosMap.size() > 0) //后续的遍历都会得到 verticalDis > mergePosDropDis 的结果，提前终止
                                break;
                        }

                    }
                    //  if(mergeTrunckNum > 3) //3根支撑合并 即可,可以尽量多的支撑，从中挑选距离最近的支撑做合并
                    //    break;
                }

            }
            if(mergePosMap.size()==0) //中央支撑树的归并点在 mergeImfv 中也并非排 第 0 序号，导致轮到中央支撑计算归并时会因为附带其他也归并到这个位置的树也同时计算，这样上方代码中就可能出现 mergePosMap.size()==0，取消归并即可
            {
                // visitFlagVec[nearestTreeIndex] = true; //不做设置，方便下次归并到其他中央支撑上去
                continue;
            }
            int maxSizeTemp = 0;
            int key = -1; //找出最合适的归并位置 key
           // TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            Traits::Point centerTreeStickNodeP = treeCenter->stickNode->point;
            Traits::Point centerTreeTrunkDowmNodeP = treeCenter->jointPointVec[0]->point;

            for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
            {
                if(ele.second.size() >maxSizeTemp)
                {
                    Traits::Point mergePosTemp = std::get<2>(mergeImfV[ ele.first] );
                    if(std::abs(centerTreeStickNodeP[0]-mergePosTemp[0])<1e-6 && std::abs(centerTreeStickNodeP[1]-mergePosTemp[1])<1e-6  && std::abs(centerTreeStickNodeP[2]-mergePosTemp[2])<1e-6 )
                    {
                        //可能存在周边树的理想归并点在中央树的trunck 上方，然后归并点下移到 中央树trunck 的上方点。
                        int treeIndexTemp = std::get<0>(mergeImfV[ele.first]);
                        if(treeIndexTemp != nearestTreeIndex)
                        {
                            //非中央支撑treeIndexTemp引起的归并位置点，该位置点刚好是中央支撑的sticknode位置，
                            TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]);
                            DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                            DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR) //不允许粗支撑合并到细支撑， ele.first 这个位置的归并作废，但逻辑中并没有过滤该粗支撑合并到细中央支撑的其他位置？？？
                            {
                                continue;
                            }
                            else
                            { //treeIndexTemp树引起的归并点在 中央支撑的sticknode位置，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？
                                maxSizeTemp = (int)ele.second.size(); //ele.first 合并位置处的 支撑数量
                                key = ele.first;
                            }
                        }
                        else//mergeImfV[ ele.first] 对应到的就是中央支撑树的对自身的归并信息，太多细节上的处理耦合到了正常的逻辑流程，导致代码难理解，需要重构逻辑
                        {
                            //由中央支撑树对应产生的归并点，该归并点对应的支撑归并数量
                            maxSizeTemp = (int)ele.second.size();
                            key = ele.first;
                        }

                    }
                    else
                    {
                        //去除合并导致 stick 太小或者trunck 太小的问题，否则会引起树杆绘制太细小
                        float height1 =  std::abs(mergePosTemp[2]-centerTreeStickNodeP[2]);
                        float height2 =  std::abs(mergePosTemp[2]-centerTreeTrunkDowmNodeP[2]);
                        if(height1 < mergePosOffsetDis || height2 < mergePosOffsetDis)
                        {
                            continue;
                        }
                        else
                        {

                            int indextemp = ele.first;
                            TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]);
                            DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                            DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                            int treeTempId = treeTemp->treeId;
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR)//不让粗支撑合并到细支撑
                            {
                                //treeIndexTemp树引起的归并点，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？
                                continue;
                            }
                            else
                            {
                                maxSizeTemp = (int)ele.second.size();
                                key = ele.first;
                            }
                        }
                    }


                }
            }
            if(maxSizeTemp < 1 ) //这个基本不会发生，因为其中至少有中央支撑，这根支撑使得 maxSizeTemp 至少为 1
            {
                continue;
            }
            //TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            Traits::Point supportTipCenter = treeCenter->leafNodeVec[0]->point;
            supportTipCenter[2] = 0;
            std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑,   mergePosMap[key] 最合适的归并位置信息
            //treeIndexNeedMergeVec 中存在粗合并到细的可能性？？？
            std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
                      {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                          TreeMy* & treeEle1 = std::get<1>(mergeImfV[ ele1] );
                          TreeMy* & treeEle2 = std::get<1>(mergeImfV[ ele2] );
                          Traits::Point supportTip1 = treeEle1->leafNodeVec[0]->point;
                          Traits::Point supportTip2 = treeEle2->leafNodeVec[0]->point;
                          supportTip1[2] = 0;
                          supportTip2[2] = 0;
                          return Math3DHelper::distance(supportTip1,supportTipCenter) < Math3DHelper::distance(supportTip2,supportTipCenter);
                      });

            Traits::Point mergePos = std::get<2>(mergeImfV[ key ]);         //mergeImfV排序过，按照归并点从上到下的顺序排序，key位置映射得到最初初始化时归并点在该位置的树的信息，从中得到归并点坐标
            if(treeCenter->isGroundTree && mergePos[2] < groundTreeMinMergeTrunckHight)
            {
                //visitFlagVec[nearestTreeIndex] = true; 归并到 treeCenter 引起trunck太短，但是改变让treeCenter后续归并到周围其他树上说不定不会引起这个现象，所以不要设置状态 visitFlagVec[nearestTreeIndex]
                continue;
            }

            int susCnt = 0;
            for(int i=0;i<treeIndexNeedMergeVec.size();i++)//执行合并过程
            {
                TreeMy* & treeCur = std::get<1>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
                int treeIndex =  std::get<0>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
                susCnt++;
                visitFlagVec[treeIndex] = true;
                visitFlagVec[nearestTreeIndex] = true;

                if(susCnt >=maxBranchNum)
                    break;
            }
            mergeDataVec.push_back({susCnt,nearestTreeIndex,mergePos,treeIndexNeedMergeVec,mergeImfV});


        }

    }


    processManeger.isNeedInterupWithSave();
    std::cout<<"mergeDataVec.size== "<<mergeDataVec.size()<<std::endl;
#pragma omp parallel for num_threads(5) schedule(dynamic,1000)
    for(int k=0;k<mergeDataVec.size();k++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            {
                if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
            }
        }


        MergeData& mergeData = mergeDataVec[k];
        for(int i=0;i<mergeData.num;i++)//执行合并过程
        {
            //TreeMy* & treeCur;
            TreeMy*  treeCur = std::get<1>(mergeData.mergeImfV[ mergeData.treeIndexNeedMergeVec[i] ]);
            int treeIndex =  std::get<0>(mergeData.mergeImfV[ mergeData.treeIndexNeedMergeVec[i] ]);
            //TreeMy* & treeCenter
            TreeMy*  treeCenter = treeVec[mergeData.nearestTreeIndex];

            if(treeCur->isHasStick)
            {
                treeCur->stickNode->point = mergeData.mergePos;
                if(treeIndex != mergeData.nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;

                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;

                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }

            }
            else
            {
                Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                if(treeIndex == mergeData.nearestTreeIndex)
                {
                    if(std::abs(upLinkDownP[0]-mergeData.mergePos[0])<1e-6 && std::abs(upLinkDownP[1]-mergeData.mergePos[1])<1e-6  && std::abs(upLinkDownP[2]-mergeData.mergePos[2])<1e-6 )
                    {
                        continue; //中心支撑，且 mergePos 就是原先的 upLinkDownP，这种情况不用处理
                    }
                }
                //即便当前执行的是中央支撑的自身归并，也走下面流程
                NodeMy* link = new NodeMy();
                link->childNodeList.push_back(treeCur->leafNodeVec[0]);
                treeCur->leafNodeVec[0]->pre = link;
                link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                link->treeId = treeCur->treeId;
                link->attr = LINK_NODE;
                link->point = treeCur->stickNode->point;
                link->pre = treeCur->stickNode;
                treeCur->stickNode->childNodeList[0] = link;
                treeCur->stickNode->point = mergeData.mergePos;
                treeCur->isHasStick = true;
                #pragma omp critical(noConcurrentArea)
                {
                    if(!isPreview)
                        m_idToNodeMap[link->nodeId] = link;

                }
                if(treeIndex != mergeData.nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;

                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;

                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }
            }
            if(treeIndex != mergeData.nearestTreeIndex) // treeIndex == mergeData.nearestTreeIndex 的isMergeFrom，isMergeTo的处理会在 此段代码中囊括
            {
                treeCur->mergeToTreeId = treeVec[mergeData.nearestTreeIndex]->treeId;
                treeCur->isMergeFrom = true;
                treeCur->isMergeTo= false;
                #pragma omp critical(noConcurrentArea)
                {
                    treeVec[mergeData.nearestTreeIndex]->isMergeFrom = false;
                    treeVec[mergeData.nearestTreeIndex]->isMergeTo = true;
                }
            }

            Traits::Point p1 = treeCur->stickNode->point;
            Traits::Point p2 = treeCur->stickNode->childNodeList[0]->point;
            if(std::abs(p1[0]-p2[0])<1e-6 && std::abs(p1[1]-p2[1])<1e-6  && std::abs(p1[2]-p2[2])<1e-6 )
            {
                p1 = p2;
                std::cout<<"zyl p1 p2 k=="<<k<<" i="<< i<<std::endl;
            }

        }

    }

    processManeger.isNeedInterupWithSave();

    return true;

}

bool TreeSupportLib::mergeTreeFastUpdate(std::vector<TreeMy*>& treeVecIn,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int maxBranchNum = curConfig.configOld.supportParaBar.structure.bar.brunch.maxBrunchNum;
    float mergePosDropDis = curConfig.configNew.mergePosDropDis;
    float mergeTreeSearchAroundR = TreeSupportConfigHelper::treeSupportConfig._mergeTreeSearchAroundR;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    mergeTreeSearchAroundR = anchorDistance*4; //改用锚点间距的4倍距离进行搜索 , 过去是 4* 2=8，对应这锚点间距 2.0
    float stickMinAngleToHorizontal = curConfig.configOld.supportParaBar.structure.bar.trunk.maxBranchAngle;
    float stickMaxHorizontalLength = curConfig.configNew._stickMaxHorizontalLength;
    float mergePosOffsetDis = TreeSupportConfigHelper::treeSupportConfig._mergePosOffsetDis;

    float groundTreeMinMergeTrunckHight = curConfig.configNew.groundTreeMinMergeTrunckHight;
    //groundTreeMinMergeTrunckHight = 5.f; //调试的高度
    std::vector<DrawTreePara> drawTreeParaVec;

    std::vector<TreeMy*> treeVec;
    for(auto& tree:treeVecIn)
    {
        if(tree->treeChildAttr == INIT_TREE_ATRR)
            treeVec.push_back(tree);
    }
    if(treeVec.size()==0)
        return false;
    for(auto& tree:treeVec)
    {
        DrawTreePara para;
        drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,true,para);
        drawTreeParaVec.push_back(std::move(para));
    }

    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<treeVec.size();i++)
    {
        //KdTree::Point kdp = {treeVec[i]->supportTip.point[0],treeVec[i]->supportTip.point[1],treeVec[i]->supportTip.point[2]};
        KdTree::Point kdp ;
        kdp.x = treeVec[i]->supportTip.point[0];
        kdp.y = treeVec[i]->supportTip.point[1];
        kdp.z = treeVec[i]->supportTip.point[2];
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> visitFlagVec;
    visitFlagVec.resize(pointCloud.pts.size(),false);
    kdtree.buildIndex(pointCloud);

    std::vector<int> groundTreeGroup;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    std::vector<int> oneGroup ;
    std::vector<std::tuple<int,TreeMy*,Traits::Point>> mergeImfV;
    std::vector<int> sucTreeIndexV;
    //
    typedef struct _MergeData
    {
    public:
        int num;
        int nearestTreeIndex;
        Traits::Point mergePos;
        std::vector<int> treeIndexNeedMergeVec;
        std::vector<std::tuple<int,TreeMy*,Traits::Point>> mergeImfV;
    }MergeData;
    std::vector<MergeData> mergeDataVec;


    int cntIndex = 277;
    for(int loopCnt=0;loopCnt<3;loopCnt++)
    {
        if(loopCnt > 0 )
            mergeTreeSearchAroundR = mergeTreeSearchAroundR /2;
        for(int i=0;i<pointCloud.pts.size();i++)
        {
            if(processManeger.isNeedStop)
            {
                continue;
            }
            {
                if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
            }

            //if(sumcnt > 10)
            // break;
            if(visitFlagVec[i])
                continue;
            indexDistances.clear();
            Vector centerP;
            centerP[0] = pointCloudCopy.pts[i].x;
            centerP[1] = pointCloudCopy.pts[i].y;
            centerP[2] = pointCloudCopy.pts[i].z;
            //kdtree.radiusSearch(pointCloudCopy.pts[i],10.f,indexDistances);
            float rSq = mergeTreeSearchAroundR*mergeTreeSearchAroundR;
            kdtree.radiusSearch(centerP,rSq,indexDistances);

            /*
            std::vector<double> disVec;
            for(int k=0;k<indexDistances.size();k++)
            {
                int index = (int)indexDistances[k].first;
                Traits::Point p1(pointCloud.pts[index].x,pointCloud.pts[index].y,pointCloud.pts[index].z);
                Traits::Point p2(pointCloud.pts[i].x,pointCloud.pts[i].y,pointCloud.pts[i].z);
                double dis = Math3DHelper::distance(p1,p2);
                dis = dis;
                disVec.push_back(dis);
            }
    */
            //寻找分组中的中间支撑，中间支撑需要落地支撑优先
            groundTreeGroup.clear();
            oneGroup.clear() ;
            for(auto& ele:indexDistances)
            {
                if(visitFlagVec[ele.first])
                    continue;
                //此处设置落平台很短trunck 的支撑为独立不用归并
                {
                    if(treeVec[ele.first]->isGroundTree)
                    {
                       // if(treeVec[ele.first]->stickNode->point[2] < 5.f)
                        if(treeVec[ele.first]->supportTip.point[2] < groundTreeMinMergeTrunckHight) //限制落地支撑太短的不参与归并
                        {
                            visitFlagVec[ele.first] = true;
                            continue;
                        }
                    }
                }
                oneGroup.push_back(ele.first);
                if(treeVec[ele.first]->isGroundTree)
                {
                    groundTreeGroup.push_back(ele.first);
                }
            }

            std::vector<int>& groupTemp = (groundTreeGroup.size()==0)?oneGroup:groundTreeGroup;
            bool isGroundGroup = (groundTreeGroup.size()==0)?false:true; //优先归并到 落地支撑上去
            if(groupTemp.size() <2)
                continue;
            Traits::Point groupCenterP(0,0,0);
            for(auto& treeIndex:groupTemp)
            {
                groupCenterP += treeVec[treeIndex]->supportTip.point;
            }
            groupCenterP /= groupTemp.size();


            float maxDis = std::numeric_limits<float>::min();
            int nearestTreeIndex = -1;
            int nearestTreeId = -1;
            /*
            for(int k=0;k<indexDistances.size();k++) //主干最长的支撑
            {

                int treeIndex = indexDistances[k].first;
                if(visitFlagVec[treeIndex])
                    continue;
                float dis = Math3DHelper::distance(treeVec[treeIndex]->stickNode->point,treeVec[treeIndex]->jointPointVec[0]->point);
                if(dis>maxDis)
                {
                    maxDis = dis;
                    nearestTreeIndex = treeIndex;
                }
            }
            */
            float minDis = std::numeric_limits<float>::max();
            for(int k=0;k<indexDistances.size();k++) //距离中央最近的支撑 ，，如果有落地支撑，此处并没有做到一定是落地支撑优先，因为可能落模型支撑是最靠近中心的？？？
            {

                int treeIndex = indexDistances[k].first;
                if(visitFlagVec[treeIndex])
                    continue;
                if(isGroundGroup && !treeVec[treeIndex]->isGroundTree)//存在落地支撑优先的分组中落模型的支撑不作为中央支撑，也就是只要有落地支撑在分组中则一定优先落地支撑
                {
                        continue;
                }
                //没有落地支撑的分组，则计算改组中所有支撑到中心点的距离，对于有落地支撑的分组，则只计算其中的落地支撑到中心点的距离
                float dis = Math3DHelper::distance(treeVec[treeIndex]->supportTip.point,groupCenterP);
                if(dis < minDis )
                {
                    minDis = dis;
                    nearestTreeIndex = treeIndex;
                }
            }
            //对indexDistances 按照距离中央树的距离重新排序，越近的越优先合并，这样可以减少支撑结果中的支撑交叉现象
            TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            std::sort(indexDistances.begin(),indexDistances.end(),[&](std::pair<uint32_t, Scalar>& ele1,std::pair<uint32_t, Scalar>& ele2)
                      {
                          int treeIndex1 = ele1.first;
                          int treeIndex2 = ele2.first;
                          TreeMy* & tree1 = treeVec[treeIndex1];
                          TreeMy* & tree2 = treeVec[treeIndex2];
                          float dis1 = Math3DHelper::distance(tree1->supportTip.point,treeCenter->supportTip.point);
                          float dis2 = Math3DHelper::distance(tree2->supportTip.point,treeCenter->supportTip.point);
                          return dis1 < dis2;
                      });
            nearestTreeId = treeVec[nearestTreeIndex]->treeId;
            mergeImfV.clear();
            for(int k=0;k<indexDistances.size();k++)
            {
                int treeIndex = indexDistances[k].first;
                //int nearestTreeIndex = i;
                if(visitFlagVec[treeIndex])
                    continue;
                TreeMy* & treeCur = treeVec[treeIndex];
                double stickHorizontalDis = Math3DHelper::distanceInXY( treeCur->leafNodeVec[0]->pre->point,treeCenter->jointPointVec[0]->point);
                if(stickHorizontalDis > stickMaxHorizontalLength)//水平方向到支撑杆的距离超出了允许的stick的最大长度，这个变量作为阈值不合理，存在问题，需求上是锚点到主干的水平距离而不是stick的水平距离
                    continue;
                Traits::Point mergePos;
                //中央支撑树自己合并到自己身上
                if(treeIndex == nearestTreeIndex)//周围树合并到中央支撑后，中央支撑的数据结构也需要做调整，改变内部的节点关系
                {
                    mergePos = treeCenter->stickNode->point;
                    mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //这个是中心支撑杆，支撑杆需要 stickNode 位置下移动
                    continue;
                }
                //if(mergeImfV.size() > 50)// indexDistances 存在容量为 1400多的数据量，严重影响速度，限定大小，但 nearestTreeIndex 需要加入到  mergeImfV
                   if(mergeImfV.size() > 15) //影响速度 50 ,直接决定两层循环的循环次数
                    continue;


                Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                float horizontalDis = Math3DHelper::distance(Traits::Point(upLinkDownP[0],upLinkDownP[1],0),Traits::Point(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
                float verticalOffset = std::tan(Math3DHelper::angleToRadian(stickMinAngleToHorizontal))*horizontalDis;
                if((upLinkDownP[2]- verticalOffset) <  treeCenter->jointPointVec[0]->point[2])//理想归并点在 中央支撑的trunck 下方
                    continue;
                mergePos = {treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],(upLinkDownP[2]- verticalOffset) };
                if((upLinkDownP[2]- verticalOffset) >  treeCenter->stickNode->point[2]) //理想归并点在 中央支撑的trunck 上方，下移归并点
                {
                    mergePos = treeCenter->stickNode->point;
                }
                //treeCur合并到中央支撑上去时对 stick进行碰撞检测
                float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
                float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
                float scale = treeCur->isAdaptivePara ? treeCur->upLinkScale : 1.f;
                //bool isColl =  collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePos,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                //if(isColl)//上述方式的合并位置导致stick 穿模，但并不能说明向上述合并点的下方合并会引起穿模，所以此处会造成支撑合并丢失？？？？？？？？？
                  //  continue;
                //此处不再做穿模检测，而是后续做将归并点上方的支撑挪动到同一个归并点时再做穿模检测，这样可以让树有更多的归并机会
                mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //多条支撑的 mergePos 可能是同一个位置，所以代码中需要做这种特殊考虑，目前下述代码支持这种特殊情况

            }

            if(mergeImfV.size() < 2) //只有当前中心支撑，所以不用做处理，保留原样
                continue;
            //以上获取到各个周围支撑合并到中央支撑时的  合并点 位置，接下来对合并点自上而下排序
            //mergeImfV 从上到下排列，排序好后里面可能出现多个合并点在同一个位置上，一根树映射一个mergeImfV元素，
            //但因为共享相同合并点的树有作为 mergeImfV的独立元素，这些元素都会被遍历到，所以终究还是能找到这个共享合并点的最多数量的合并方式，这种共享合并点通常就是中央支撑树的trunckUp点
            std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,Traits::Point>& ele1,std::tuple<int,TreeMy*,Traits::Point>& ele2)
                      {
                          return std::get<2>(ele1)[2] > std::get<2>(ele2)[2];
                      });
            std::map<int,std::vector<int>> mergePosMap;


            //mergeImfV排序过，按照归并点从上到下的顺序排序
            //mergeImfV 支持上下顺序中出现同一个位置重复的归并点
            Traits::Point mergePosUp;
            for(int t=0;t<mergeImfV.size();t++) //找出每个关节点位置假定上方支撑都下移合并到同一个关节点，这个关节点上成功合并的支撑索引Vector
            {
                //std::vector<int> sucTreeIndexV;
                sucTreeIndexV.clear();
                bool isTryMergeSuc = true;
                for(int m=0;m<=t;m++)//想法是中央支撑也需要当做特殊的周围树进行归并操作
                {
                    TreeMy* & treeTemp = std::get<1>(mergeImfV[m]);
                    Traits::Point mergePosTemp =  std::get<2>(mergeImfV[t]); //t序号是要合并的位置，m:[0,t]是要合并到t位置的树
                    Traits::Point upLinkDownP = treeTemp->leafNodeVec[0]->pre->point;
                    float scale = treeTemp->isAdaptivePara ? treeTemp->upLinkScale : 1.f;
                    if(nearestTreeId == treeTemp->treeId) //如果是当前中心支撑，且upLinkDownP 就是 mergePosTemp，即无需做进一步合并处理，则直接加入 sucTreeIndexV
                    {
                        //此处不能用 if(!treeTemp->isHasStick，因为这样的话每次外层循环重新一轮，即不论归并到哪个t位置，都会有 nearestTreeId == treeTemp->treeId的情况出现，然后nearestTreeId 支撑会被加入 sucTreeIndexV
                        //if(!treeTemp->isHasStick) //此处中心树可能是竖直的树，没有stick,所以 upLinkDownP，mergePosTemp是重合点，不需要计算，如果进入到 checkConeCollision，则会引起getAntiCollisionR 计算出 nan值。
                        //对于有stick的中央支撑树对自身的归并，mergePosTemp即便是sticknode位置，紧接着下面流程的碰撞检测不会出现异常，虽然因为stick不变所以也没必要做多余的碰撞检测
                        //此处可以修改为中央支撑的sticknode 为mergePosTemp时，保留不变，不需要做后续的碰撞检测
                        if(std::abs(upLinkDownP[0]-mergePosTemp[0])<1e-6 && std::abs(upLinkDownP[1]-mergePosTemp[1])<1e-6  && std::abs(upLinkDownP[2]-mergePosTemp[2])<1e-6 )
                        {
                            //当 归并到 t=0 位置时，nearestTreeId支撑的 upLinkDownP如果刚巧是 mergePosTemp，即nearestTreeId树没有stick,且归并点就是 upLinkDownP位置，这时会引起后续的 checkConeCollision 异常，所以此处做这个处理
                            sucTreeIndexV.push_back(m);
                            continue;
                        }
                        // scale = treeTemp->isAdaptivePara ? treeTemp->wholeScale : 1.f;
                    }
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    //归并位置t>0时，nearestTreeId如果没有stick,那么会把 （upLinkDownP，mergePosTemp）变成 stick
                    bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);

                    if(!isColl)
                        sucTreeIndexV.push_back(m);
                    else if(nearestTreeId == treeTemp->treeId) //在当前归并到 t位置的尝试中，若中心支撑上下挪动 stick ，新的stick 与模型碰撞，则在这个 mergePosTemp位置不适合合并，中央支撑挪动出现stick穿模则直接作废当前归并位置的的整个归并
                    {
                        isTryMergeSuc = false;
                        break;
                    }
                    if(m==t && isColl) //t位置的支撑树是该归并点的发起树，如果这颗树都出现stick穿模了，那简单处理就作废，当然也可以有更好的保留该归并点的处理方式，比如去除t支撑树，保留该归并点？？？
                    {
                        //这种大不了引发t位置归并点的支撑树不存入sucTreeIndexV，但其他支撑树仍旧存入
                        //isTryMergeSuc = false; // 这两行代码注释后引起 "if(maxSizeTemp <= 0 ) i==" ？？？？？？？？
                       // break;
                    }

                }
                if(isTryMergeSuc)
                {
                    int mergeTrunckNum = sucTreeIndexV.size();
                    //t位置可以归并的各根树为 sucTreeIndexV，t位置与周围被归并的树序号产生一对一映射，所以上下t1,t2可能在同一个实际位置
                    if(mergeTrunckNum > 0)
                    {
                        if(mergePosMap.size()==0)
                        {
                            mergePosUp = std::get<2>(mergeImfV[t]);
                        }
                        Traits::Point mergePosTemp = std::get<2>(mergeImfV[t]);
                        float verticalDis = mergePosUp[2] - mergePosTemp[2];
                        if(verticalDis < mergePosDropDis) //5,10,50
                            mergePosMap[t] = std::move(sucTreeIndexV); //记录归并位置为t 时的归并结果,sucTreeIndexV中的值对应到 mergeImfV的索引
                        else
                        {
                            if(mergePosMap.size() > 0) //后续的遍历都会得到 verticalDis > mergePosDropDis 的结果，提前终止
                                break;
                        }

                    }
                    //  if(mergeTrunckNum > 3) //3根支撑合并 即可,可以尽量多的支撑，从中挑选距离最近的支撑做合并
                    //    break;
                }

            }
            if(mergePosMap.size()==0) //中央支撑树的归并点在 mergeImfv 中也并非排 第 0 序号，导致轮到中央支撑计算归并时会因为附带其他也归并到这个位置的树也同时计算，这样上方代码中就可能出现 mergePosMap.size()==0，取消归并即可
            {
                // visitFlagVec[nearestTreeIndex] = true; //不做设置，方便下次归并到其他中央支撑上去
                continue;
            }
            int maxSizeTemp = 0;
            int key = -1; //找出最合适的归并位置 key
           // TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            Traits::Point centerTreeStickNodeP = treeCenter->stickNode->point;
            Traits::Point centerTreeTrunkDowmNodeP = treeCenter->jointPointVec[0]->point;

            for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
            {
                if(ele.second.size() >maxSizeTemp)
                {
                    Traits::Point mergePosTemp = std::get<2>(mergeImfV[ ele.first] );
                    if(std::abs(centerTreeStickNodeP[0]-mergePosTemp[0])<1e-6 && std::abs(centerTreeStickNodeP[1]-mergePosTemp[1])<1e-6  && std::abs(centerTreeStickNodeP[2]-mergePosTemp[2])<1e-6 )
                    {
                        //可能存在周边树的理想归并点在中央树的trunck 上方，然后归并点下移到 中央树trunck 的上方点。
                        int treeIndexTemp = std::get<0>(mergeImfV[ele.first]);
                        if(treeIndexTemp != nearestTreeIndex)
                        {
                            //非中央支撑treeIndexTemp引起的归并位置点，该位置点刚好是中央支撑的sticknode位置，
                            TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]);
                            DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                            DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR) //不允许粗支撑合并到细支撑， ele.first 这个位置的归并作废，但逻辑中并没有过滤该粗支撑合并到细中央支撑的其他位置？？？
                            {
                                continue;
                            }
                            else
                            { //treeIndexTemp树引起的归并点在 中央支撑的sticknode位置，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？
                                maxSizeTemp = (int)ele.second.size(); //ele.first 合并位置处的 支撑数量
                                key = ele.first;
                            }
                        }
                        else//mergeImfV[ ele.first] 对应到的就是中央支撑树的对自身的归并信息，太多细节上的处理耦合到了正常的逻辑流程，导致代码难理解，需要重构逻辑
                        {
                            //由中央支撑树对应产生的归并点，该归并点对应的支撑归并数量
                            maxSizeTemp = (int)ele.second.size();
                            key = ele.first;
                        }

                    }
                    else
                    {
                        //去除合并导致 stick 太小或者trunck 太小的问题，否则会引起树杆绘制太细小
                        float height1 =  std::abs(mergePosTemp[2]-centerTreeStickNodeP[2]);
                        float height2 =  std::abs(mergePosTemp[2]-centerTreeTrunkDowmNodeP[2]);
                        if(height1 < mergePosOffsetDis || height2 < mergePosOffsetDis)
                        {
                            continue;
                        }
                        else
                        {

                            int indextemp = ele.first;
                            TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]);
                            DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                            DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                            int treeTempId = treeTemp->treeId;
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR)//不让粗支撑合并到细支撑
                            {
                                //treeIndexTemp树引起的归并点，虽然treeIndexTemp不会出现粗合并到细的问题，但与该treeIndexTemp一并归并到该位置的其他树中可能出现这个问题，所以并没有完全解决粗合并到细的问题？？？？
                                continue;
                            }
                            else
                            {
                                maxSizeTemp = (int)ele.second.size();
                                key = ele.first;
                            }
                        }
                    }


                }
            }
            if(maxSizeTemp < 1 ) //这个基本不会发生，因为其中至少有中央支撑，这根支撑使得 maxSizeTemp 至少为 1
            {
                continue;
            }
            //TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            Traits::Point supportTipCenter = treeCenter->leafNodeVec[0]->point;
            supportTipCenter[2] = 0;
            std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑,   mergePosMap[key] 最合适的归并位置信息
            //treeIndexNeedMergeVec 中存在粗合并到细的可能性？？？
            std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
                      {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                          TreeMy* & treeEle1 = std::get<1>(mergeImfV[ ele1] );
                          TreeMy* & treeEle2 = std::get<1>(mergeImfV[ ele2] );
                          Traits::Point supportTip1 = treeEle1->leafNodeVec[0]->point;
                          Traits::Point supportTip2 = treeEle2->leafNodeVec[0]->point;
                          supportTip1[2] = 0;
                          supportTip2[2] = 0;
                          return Math3DHelper::distance(supportTip1,supportTipCenter) < Math3DHelper::distance(supportTip2,supportTipCenter);
                      });

            Traits::Point mergePos = std::get<2>(mergeImfV[ key ]);         //mergeImfV排序过，按照归并点从上到下的顺序排序，key位置映射得到最初初始化时归并点在该位置的树的信息，从中得到归并点坐标
            if(treeCenter->isGroundTree && mergePos[2] < groundTreeMinMergeTrunckHight)
            {
                //visitFlagVec[nearestTreeIndex] = true; 归并到 treeCenter 引起trunck太短，但是改变让treeCenter后续归并到周围其他树上说不定不会引起这个现象，所以不要设置状态 visitFlagVec[nearestTreeIndex]
                continue;
            }

            int susCnt = 0;
            for(int i=0;i<treeIndexNeedMergeVec.size();i++)//执行合并过程
            {
                TreeMy* & treeCur = std::get<1>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
                int treeIndex =  std::get<0>(mergeImfV[ treeIndexNeedMergeVec[i] ]);
                susCnt++;
                visitFlagVec[treeIndex] = true;
                visitFlagVec[nearestTreeIndex] = true;

                if(susCnt >=maxBranchNum)
                    break;
            }
            mergeDataVec.push_back({susCnt,nearestTreeIndex,mergePos,treeIndexNeedMergeVec,mergeImfV});


        }

    }


    processManeger.isNeedInterupWithSave();
    std::cout<<"mergeDataVec.size== "<<mergeDataVec.size()<<std::endl;
#pragma omp parallel for num_threads(5) schedule(dynamic,1000)
    for(int k=0;k<mergeDataVec.size();k++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            {
                if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
            }
        }


        MergeData& mergeData = mergeDataVec[k];
        for(int i=0;i<mergeData.num;i++)//执行合并过程
        {
            //TreeMy* & treeCur;
            TreeMy*  treeCur = std::get<1>(mergeData.mergeImfV[ mergeData.treeIndexNeedMergeVec[i] ]);
            int treeIndex =  std::get<0>(mergeData.mergeImfV[ mergeData.treeIndexNeedMergeVec[i] ]);
            //TreeMy* & treeCenter
            TreeMy*  treeCenter = treeVec[mergeData.nearestTreeIndex];

            if(treeCur->isHasStick)
            {
                treeCur->stickNode->point = mergeData.mergePos;
                if(treeIndex != mergeData.nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;

                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;

                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }

            }
            else
            {
                Traits::Point upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                if(treeIndex == mergeData.nearestTreeIndex)
                {
                    if(std::abs(upLinkDownP[0]-mergeData.mergePos[0])<1e-6 && std::abs(upLinkDownP[1]-mergeData.mergePos[1])<1e-6  && std::abs(upLinkDownP[2]-mergeData.mergePos[2])<1e-6 )
                    {
                        continue; //中心支撑，且 mergePos 就是原先的 upLinkDownP，这种情况不用处理
                    }
                }
                //即便当前执行的是中央支撑的自身归并，也走下面流程
                NodeMy* link = new NodeMy();
                link->childNodeList.push_back(treeCur->leafNodeVec[0]);
                treeCur->leafNodeVec[0]->pre = link;
                link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                link->treeId = treeCur->treeId;
                link->attr = LINK_NODE;
                link->point = treeCur->stickNode->point;
                link->pre = treeCur->stickNode;
                treeCur->stickNode->childNodeList[0] = link;
                treeCur->stickNode->point = mergeData.mergePos;
                treeCur->isHasStick = true;
                #pragma omp critical(noConcurrentArea)
                {
                    if(!isPreview)
                        m_idToNodeMap[link->nodeId] = link;
                }
                if(treeIndex != mergeData.nearestTreeIndex)
                {
                    //treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->jointPointVec[0]->point = treeCenter->jointPointVec[0]->point;

                    //treeCur->bottomPointVec.clear();
                    //treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->bottomPointVec[0]->point = treeCenter->bottomPointVec[0]->point;

                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }
            }
            if(treeIndex != mergeData.nearestTreeIndex) // treeIndex == mergeData.nearestTreeIndex 的isMergeFrom，isMergeTo的处理会在 此段代码中囊括
            {
                treeCur->mergeToTreeId = treeVec[mergeData.nearestTreeIndex]->treeId;
                treeCur->isMergeFrom = true;
                treeCur->isMergeTo= false;
                #pragma omp critical(noConcurrentArea)
                {
                    treeVec[mergeData.nearestTreeIndex]->isMergeFrom = false;
                    treeVec[mergeData.nearestTreeIndex]->isMergeTo = true;
                }
            }

            Traits::Point p1 = treeCur->stickNode->point;
            Traits::Point p2 = treeCur->stickNode->childNodeList[0]->point;
            if(std::abs(p1[0]-p2[0])<1e-6 && std::abs(p1[1]-p2[1])<1e-6  && std::abs(p1[2]-p2[2])<1e-6 )
            {
                p1 = p2;
                std::cout<<"zyl p1 p2 k=="<<k<<" i="<< i<<std::endl;
            }

        }

    }

    processManeger.isNeedInterupWithSave();

    return true;

}

bool TreeSupportLib::reinforceSingleTree(MyMesh& mesh,std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap,std::vector<TreeMy*>& reinforceTreeV,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceSingleTreeHeight = curConfig.configNew._reinforceSingleTreeHeight;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;

    std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
    std::vector<TreeMy*> needReinforceTreeV;
    for(auto& tree:treeVec)
    {
        if(tree->connectTreeSet.size()==0)
        {
            if(tree->isGroundTree)
            {
                if(tree->stickNode->point[2] > reinforceSingleTreeHeight)
                {
                    needReinforceTreeV.push_back(tree);
                }
            }
        }
        else
        {
            if( (tree->lowestCrossBarH) > reinforceSingleTreeHeight || (tree->stickNode->point[2]-tree->heighestCrossBarH) >  reinforceSingleTreeHeight )
            {
                needReinforceTreeV.push_back(tree);
            }
        }
    }
    //std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
    for(auto& tree:needReinforceTreeV)
    {
        if(processManeger.isNeedStop)
        {
            break;
        }
        {
            if(processManeger.reinforceTreeIng()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        TreeMy* reinforceTree;
        bool reinforceSuc = oneTreeHelper.reinforceSingleTree(mesh,tree,reinforceTree,crossBarDataVec, isPreview);
        if(reinforceSuc)
            reinforceTreeV.push_back(reinforceTree);
    }
    processManeger.isNeedInterupWithSave();

    if(crossBarEnable)
    {
        int cntTest = 0;
        for(auto& ele:crossBarDataVec)
        {
            if(processManeger.isNeedStop)
            {
                break;
            }
            {
                if(processManeger.reinforceTreeIng()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
            }
            cntTest++;
            CrossBarMy* crossBar = new CrossBarMy();
            crossBar->configId = TreeSupportConfigHelper::getCurConfigId();
            crossBar->id = TreeSupportConfigHelper::getNodeAndTreeID();
            crossBar->startTreeId = std::get<0>(ele);
            crossBar->startPoint = {(float)std::get<1>(ele)[0],(float)std::get<1>(ele)[1],(float)std::get<1>(ele)[2]};
            crossBar->endTreeId = std::get<2>(ele);
            crossBar->endPoint = {(float)std::get<3>(ele)[0],(float)std::get<3>(ele)[1],(float)std::get<3>(ele)[2]};
            crossBar->isValid = true;
            idToCrossBarMap[crossBar->id] = crossBar;
            if(!isPreview)
            {
                TreeMy* treeStart = m_idToTreeMap[crossBar->startTreeId];
                TreeMy* treeEnd = m_idToTreeMap[crossBar->endTreeId];
                treeStart->connectTreeSet.insert(treeEnd->treeId);
                treeEnd->connectTreeSet.insert(treeStart->treeId);
                if(crossBar->startPoint[2] > treeStart->heighestCrossBarH) //第一根crossbar会使得heighestCrossBarH  lowestCrossBarH 值相等，这是合理的
                {
                    treeStart->heighestCrossBarH = crossBar->startPoint[2];
                }
                if(crossBar->startPoint[2] < treeStart->lowestCrossBarH)
                {
                    treeStart->lowestCrossBarH = crossBar->startPoint[2];
                }
                if(crossBar->endPoint[2] > treeEnd->heighestCrossBarH)
                {
                    treeEnd->heighestCrossBarH = crossBar->endPoint[2];
                }
                if(crossBar->endPoint[2] < treeEnd->lowestCrossBarH)
                {
                    treeEnd->lowestCrossBarH = crossBar->endPoint[2];
                }
            }
        }
        processManeger.isNeedInterupWithSave();

    }



    return true;
}
bool TreeSupportLib::connectTree2(std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort;
    float startHeight  = curConfig.configOld.supportParaBar.structure.cross.startHeight;
    float angle  = curConfig.configOld.supportParaBar.structure.cross.angle;
    float interval  = curConfig.configOld.supportParaBar.structure.cross.interval;
    float crossBarR  = curConfig.configOld.supportParaBar.structure.cross.width/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    float _connectTreeSearchR = TreeSupportConfigHelper::treeSupportConfig._connectTreeSearchR;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    _connectTreeSearchR = anchorDistance*8; //改用锚点间距的8倍距离进行搜索
    int maxConnectNum =  TreeSupportConfigHelper::treeSupportConfig._maxConnectNum;
    std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<treeVec.size();i++)
    {
        KdTree::Point kdp ;
        kdp.x = treeVec[i]->stickNode->point[0];
        kdp.y = treeVec[i]->stickNode->point[1];
        kdp.z = 0;
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> beConnectedFlagVec;
    std::vector<int> connectNumVec;
    beConnectedFlagVec.resize(pointCloud.pts.size(),false);
    connectNumVec.resize(pointCloud.pts.size(),0);
    kdtree.buildIndex(pointCloud);

    for(int i=0;i<pointCloud.pts.size();i++)
    {
        if(beConnectedFlagVec[i])
            continue;
        int seedIndex = i;
        int startIndex = i;
        bool isLoopGoOn = true;
        while(isLoopGoOn)
        {
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            Vector centerP;
            centerP[0] = pointCloud.pts[seedIndex].x;
            centerP[1] = pointCloud.pts[seedIndex].y;
            centerP[2] = pointCloud.pts[seedIndex].z;
            float rSq = _connectTreeSearchR*_connectTreeSearchR; //这个值不该写死
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            int centerTreeIndex = seedIndex;
            Traits::Point centerTrunckUpP = treeVec[centerTreeIndex]->stickNode->point;
            Traits::Point centerTrunckDowmP = treeVec[centerTreeIndex]->jointPointVec[0]->point;
            int cnt = 0;


            for(int k=0;k<indexDistances.size();k++)
            {


                int searchIndex = (int)indexDistances[k].first;
                if((searchIndex == centerTreeIndex) || (searchIndex == startIndex)) //(searchIndex == startIndex) 不允许首尾连接
                {
                    cnt++;
                    continue;
                }
                if(beConnectedFlagVec[searchIndex])
                {
                    cnt++;
                    continue;
                }
                Traits::Point searchTrunckUpP = treeVec[searchIndex]->stickNode->point;
                Traits::Point searchTrunckDowmP = treeVec[searchIndex]->jointPointVec[0]->point;
                if( (searchTrunckUpP[2] < centerTrunckDowmP[2] )||(searchTrunckDowmP[2] > centerTrunckUpP[2] ))
                { //位置低处 的trunck,和高处的trunck没法进行连接
                    cnt++;
                    continue;
                }
                float upPosZ = std::min(centerTrunckUpP[2],searchTrunckUpP[2]);
                float downPosZ = std::max(centerTrunckDowmP[2],searchTrunckDowmP[2]);
                float crossBarHeight = std::tan(Math3DHelper::angleToRadian(angle))*std::sqrt(indexDistances[k].second);
                if((upPosZ - downPosZ) < (crossBarHeight+startHeight) )
                {//能进行连接的区间发现一层 crossbar都没法添加
                    cnt++;
                    continue;
                }
                std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
                std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVecTemp;
                float curZ = downPosZ + startHeight;
                while(true)
                {//生成交叉crossbar
                    Traits::Point crossStartP1 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ};
                    Traits::Point crossEndP1 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ+crossBarHeight};
                    crossLineVec.emplace_back(crossStartP1,crossEndP1);
                    Traits::Point crossStartP2 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ+crossBarHeight};
                    Traits::Point crossEndP2 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ};
                    crossLineVec.emplace_back(crossStartP2,crossEndP2);
                    curZ += crossBarHeight + interval;
                    if( (curZ+crossBarHeight) > upPosZ)
                        break;

                }
                for(auto& line:crossLineVec)
                {//没有触碰模型的crossbar加入保存
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                    if(!isColl)
                    {
                        crossBarDataVecTemp.emplace_back(treeVec[centerTreeIndex]->treeId,line.first,treeVec[searchIndex]->treeId,line.second);
                    }
                }
                if(crossBarDataVecTemp.size()>0)
                {//准备连接下一个树的位置，不断扩散进行connnet
                    std::copy(crossBarDataVecTemp.begin(),crossBarDataVecTemp.end(), std::back_inserter(crossBarDataVec) );
                    beConnectedFlagVec[searchIndex] = true;
                    seedIndex = searchIndex;
                    isLoopGoOn = true;
                    connectNumVec[searchIndex]++; //某根支撑trunck 进行connnect 的次数
                    connectNumVec[centerTreeIndex]++;
                    break;

                }
                else
                {
                    isLoopGoOn = false;
                }

            }
            if(cnt == indexDistances.size())
                isLoopGoOn = false;
        }
    }

    for(int i=0;i<connectNumVec.size();i++)
    {
        if( connectNumVec[i]==0) //被独立出来的单根支撑需要再次去补充连接
        {
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            Vector centerP;
            centerP[0] = pointCloud.pts[i].x;
            centerP[1] = pointCloud.pts[i].y;
            centerP[2] = pointCloud.pts[i].z;
            float rSq = _connectTreeSearchR*_connectTreeSearchR;
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            int centerTreeIndex = i;
            Traits::Point centerTrunckUpP = treeVec[centerTreeIndex]->stickNode->point;
            Traits::Point centerTrunckDowmP = treeVec[centerTreeIndex]->jointPointVec[0]->point;
            int cnt = 0;
            for(int k=0;k<indexDistances.size();k++)
            {
                int searchIndex = (int)indexDistances[k].first;
                if((searchIndex == centerTreeIndex) )
                {
                    cnt++;
                    continue;
                }
                if(connectNumVec[searchIndex] >=maxConnectNum) //一根支撑不超过 4次连接
                {
                    cnt++;
                    continue;
                }
                Traits::Point searchTrunckUpP = treeVec[searchIndex]->stickNode->point;
                Traits::Point searchTrunckDowmP = treeVec[searchIndex]->jointPointVec[0]->point;
                if( (searchTrunckUpP[2] < centerTrunckDowmP[2] )||(searchTrunckDowmP[2] > centerTrunckUpP[2] ))
                {
                    cnt++;
                    continue;
                }
                float upPosZ = std::min(centerTrunckUpP[2],searchTrunckUpP[2]);
                float downPosZ = std::max(centerTrunckDowmP[2],searchTrunckDowmP[2]);
                float crossBarHeight = std::tan(Math3DHelper::angleToRadian(angle))*std::sqrt(indexDistances[k].second);
                if((upPosZ - downPosZ) < (crossBarHeight+startHeight) )
                {
                    cnt++;
                    continue;
                }
                std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
                std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVecTemp;
                float curZ = downPosZ + startHeight;
                while(true)
                {
                    Traits::Point crossStartP1 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ};
                    Traits::Point crossEndP1 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ+crossBarHeight};
                    crossLineVec.emplace_back(crossStartP1,crossEndP1);
                    Traits::Point crossStartP2 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ+crossBarHeight};
                    Traits::Point crossEndP2 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ};
                    crossLineVec.emplace_back(crossStartP2,crossEndP2);
                    curZ += crossBarHeight + interval;
                    if( (curZ+crossBarHeight) > upPosZ)
                        break;
                }
                for(auto& line:crossLineVec)
                {
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                    if(!isColl)
                    {
                        crossBarDataVecTemp.emplace_back(treeVec[centerTreeIndex]->treeId,line.first,treeVec[searchIndex]->treeId,line.second);
                    }
                }

                if(crossBarDataVecTemp.size()>0)
                {
                    std::copy(crossBarDataVecTemp.begin(),crossBarDataVecTemp.end(), std::back_inserter(crossBarDataVec) );
                    connectNumVec[searchIndex]++;
                    connectNumVec[centerTreeIndex]++;
                    break;
                }
            }
        }
    }
    for(auto& ele:crossBarDataVec)
    {
        CrossBarMy* crossBar = new CrossBarMy();
        crossBar->configId = TreeSupportConfigHelper::getCurConfigId();
        crossBar->id = TreeSupportConfigHelper::getNodeAndTreeID();
        crossBar->startTreeId = std::get<0>(ele);
        crossBar->startPoint = {(float)std::get<1>(ele)[0],(float)std::get<1>(ele)[1],(float)std::get<1>(ele)[2]};
        crossBar->endTreeId = std::get<2>(ele);
        crossBar->endPoint = {(float)std::get<3>(ele)[0],(float)std::get<3>(ele)[1],(float)std::get<3>(ele)[2]};
        crossBar->isValid = true;
        idToCrossBarMap[crossBar->id] = crossBar;
    }

    {
        //记录tree中的connect信息,在支撑多脚本功能中也需要增加这个功能
        for(auto& crossBar:idToCrossBarMap)
        {
            TreeMy* treeStart = m_idToTreeMap[crossBar.second->startTreeId];
            TreeMy* treeEnd = m_idToTreeMap[crossBar.second->endTreeId];
            treeStart->connectTreeSet.insert(treeEnd->treeId);
            treeEnd->connectTreeSet.insert(treeStart->treeId);
            if(crossBar.second->startPoint[2] > treeStart->heighestCrossBarH) //第一根crossbar会使得heighestCrossBarH  lowestCrossBarH 值相等，这是合理的
            {
                treeStart->heighestCrossBarH = crossBar.second->startPoint[2];
            }
            if(crossBar.second->startPoint[2] < treeStart->lowestCrossBarH)
            {
                treeStart->lowestCrossBarH = crossBar.second->startPoint[2];
            }
            if(crossBar.second->endPoint[2] > treeEnd->heighestCrossBarH)
            {
                treeEnd->heighestCrossBarH = crossBar.second->endPoint[2];
            }
            if(crossBar.second->endPoint[2] < treeEnd->lowestCrossBarH)
            {
                treeEnd->lowestCrossBarH = crossBar.second->endPoint[2];
            }

        }

    }

    return true;
}

bool TreeSupportLib::isConnectCross(std::vector<TreeMy*>& treeVec, int centerTreeIndex,int searchIndex,std::map<int,std::vector<int>>& connectMap,std::vector<bool>& beConnectedFlagVec,KdTree& kdtree,KdTree::PointCloud& pointCloud,float connectTreeSearchR)
{
     if(!(treeVec[centerTreeIndex]->isGroundTree &&treeVec[searchIndex]->isGroundTree) )
     {
        return false;
     }
    float rSq = connectTreeSearchR*connectTreeSearchR; //这个值不该写死
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float botWidth  = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth;
    float topWidth  = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth;
    float widthError = std::max(botWidth,topWidth);
    std::vector<std::pair<uint32_t, Scalar>> indexDistancesCenter;
    Vector centerP;
    centerP[0] = pointCloud.pts[centerTreeIndex].x;
    centerP[1] = pointCloud.pts[centerTreeIndex].y;
    centerP[2] = pointCloud.pts[centerTreeIndex].z;
    kdtree.radiusSearch(centerP,rSq,indexDistancesCenter);
    std::vector<std::pair<uint32_t, Scalar>> indexDistancesSearch;
    Vector searchP;
    searchP[0] = pointCloud.pts[searchIndex].x;
    searchP[1] = pointCloud.pts[searchIndex].y;
    searchP[2] = pointCloud.pts[searchIndex].z;
    kdtree.radiusSearch(searchP,rSq,indexDistancesSearch);
    std::set<int> searchIndexSet;
    for(auto& ele:indexDistancesCenter)//与 centerTreeIndex  crosbar连接的周围 点
    {
        if(beConnectedFlagVec[ele.first] && ele.first != centerTreeIndex && ele.first != searchIndex)
        {
            searchIndexSet.insert(ele.first);
        }
    }
    for(auto& ele:indexDistancesSearch)//与 searchIndex  crosbar连接的周围 点
    {
        if(beConnectedFlagVec[ele.first] && ele.first != centerTreeIndex && ele.first != searchIndex)
        {
            searchIndexSet.insert(ele.first);
        }
    }
    for(auto& indexTempStart:searchIndexSet) //与 （centerTreeIndex，searchIndex） 连接的周围 点searchIndexSet， 这些点indexTempStart 关联的cross  与（centerTreeIndex，searchIndex） 是否相交
    {
        std::vector<int>& indexTempEndVec = connectMap[indexTempStart];
        for(auto& indexTempEnd:indexTempEndVec)
        {
            if(indexTempEnd != centerTreeIndex && indexTempEnd != searchIndex)
            {
                QVector3D a = {(float)pointCloud.pts[centerTreeIndex].x,(float)pointCloud.pts[centerTreeIndex].y,(float)pointCloud.pts[centerTreeIndex].z};
                QVector3D b = {(float)pointCloud.pts[searchIndex].x,(float)pointCloud.pts[searchIndex].y,(float)pointCloud.pts[searchIndex].z};
                QVector3D c = {(float)pointCloud.pts[indexTempStart].x,(float)pointCloud.pts[indexTempStart].y,(float)pointCloud.pts[indexTempStart].z};
                QVector3D d = {(float)pointCloud.pts[indexTempEnd].x,(float)pointCloud.pts[indexTempEnd].y,(float)pointCloud.pts[indexTempEnd].z};
                bool isCross = Math3DHelper::lineIntersectWithError(a,b,c,d,widthError);
                //bool isCross = Math3DHelper::lineIntersect(a,b,c,d);
                if(isCross)
                {
                    if((treeVec[indexTempStart]->isGroundTree &&treeVec[indexTempEnd]->isGroundTree) )
                        return true;
                }
            }
        }
    }
    return false;
}
//new
bool TreeSupportLib::connectTree(std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort;
    float startHeight  = curConfig.configOld.supportParaBar.structure.cross.startHeight;
    float angle  = curConfig.configOld.supportParaBar.structure.cross.angle;
    float interval  = curConfig.configOld.supportParaBar.structure.cross.interval;
    float crossBarR  = curConfig.configOld.supportParaBar.structure.cross.width/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    float _connectTreeSearchR = TreeSupportConfigHelper::treeSupportConfig._connectTreeSearchR;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    _connectTreeSearchR = anchorDistance*8; //改用锚点间距的8倍距离进行搜索
    int maxConnectNum =  TreeSupportConfigHelper::treeSupportConfig._maxConnectNum;
    std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<treeVec.size();i++)
    {
        KdTree::Point kdp ;
        kdp.x = treeVec[i]->stickNode->point[0];
        kdp.y = treeVec[i]->stickNode->point[1];
        kdp.z = 0;
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> beConnectedFlagVec;
    std::vector<int> connectNumVec;
    beConnectedFlagVec.resize(pointCloud.pts.size(),false);
    connectNumVec.resize(pointCloud.pts.size(),0);
    kdtree.buildIndex(pointCloud);
    std::map<int,std::vector<int>> connectMap;
    for(int i=0;i<pointCloud.pts.size();i++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        {
            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }

        if(beConnectedFlagVec[i]) //一个种子发展处的连接链条，种子这个元素对应的 beConnectedFlagVec中的状态是false，这会带来风险？？？可能种子关联的connect与 周围的connet产生交叉
            continue;
        int seedIndex = i;
        int startIndex = i;
        bool isLoopGoOn = true;
        while(isLoopGoOn)
        {
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            Vector centerP;
            centerP[0] = pointCloud.pts[seedIndex].x;
            centerP[1] = pointCloud.pts[seedIndex].y;
            centerP[2] = pointCloud.pts[seedIndex].z;
            float rSq = _connectTreeSearchR*_connectTreeSearchR; //这个值不该写死
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            int centerTreeIndex = seedIndex;
            Traits::Point centerTrunckUpP = treeVec[centerTreeIndex]->stickNode->point;
            Traits::Point centerTrunckDowmP = treeVec[centerTreeIndex]->jointPointVec[0]->point;
            int cnt = 0;
            for(int k=0;k<indexDistances.size();k++)
            {

                cnt++;
                int searchIndex = (int)indexDistances[k].first;
                if((searchIndex == centerTreeIndex) || (searchIndex == startIndex)) //(searchIndex == startIndex) 不允许首尾连接
                {
                    continue;
                }
                if(beConnectedFlagVec[searchIndex])
                {
                    continue;
                }
                Traits::Point searchTrunckUpP = treeVec[searchIndex]->stickNode->point;
                Traits::Point searchTrunckDowmP = treeVec[searchIndex]->jointPointVec[0]->point;
                if( (searchTrunckUpP[2] < centerTrunckDowmP[2] )||(searchTrunckDowmP[2] > centerTrunckUpP[2] ))
                { //位置低处 的trunck,和高处的trunck没法进行连接
                    continue;
                }
                float upPosZ = std::min(centerTrunckUpP[2],searchTrunckUpP[2]);
                float downPosZ = std::max(centerTrunckDowmP[2],searchTrunckDowmP[2]);
                float crossBarHeight = std::tan(Math3DHelper::angleToRadian(angle))*std::sqrt(indexDistances[k].second);
                if((upPosZ - downPosZ) < (crossBarHeight+startHeight) )
                {//能进行连接的区间发现一层 crossbar都没法添加
                    continue;
                }
                std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
                std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVecTemp;
                float curZ = downPosZ + startHeight;
                while(true)
                {//生成交叉crossbar
                    Traits::Point crossStartP1 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ};
                    Traits::Point crossEndP1 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ+crossBarHeight};
                    crossLineVec.emplace_back(crossStartP1,crossEndP1);
                    Traits::Point crossStartP2 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ+crossBarHeight};
                    Traits::Point crossEndP2 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ};
                    crossLineVec.emplace_back(crossStartP2,crossEndP2);
                    curZ += crossBarHeight + interval;
                    if( (curZ+crossBarHeight) > upPosZ)
                        break;

                }
                for(auto& line:crossLineVec)
                {//没有触碰模型的crossbar加入保存
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                    if(!isColl)
                    {
                        crossBarDataVecTemp.emplace_back(treeVec[centerTreeIndex]->treeId,line.first,treeVec[searchIndex]->treeId,line.second);
                    }
                }
                if(crossBarDataVecTemp.size()>0)
                {
                    bool isConnectCrossRes = isConnectCross(treeVec,centerTreeIndex,searchIndex,connectMap,beConnectedFlagVec,kdtree,pointCloud,_connectTreeSearchR);
                    if( !isConnectCrossRes ) //除非是两个落地支撑的crossbar 之间出现交叉，否则就添加crossbar
                    {
                        //准备连接下一个树的位置，不断扩散进行connnet
                        std::copy(crossBarDataVecTemp.begin(),crossBarDataVecTemp.end(), std::back_inserter(crossBarDataVec) );
                        beConnectedFlagVec[searchIndex] = true;
                        //维护connectMap
                        if(connectMap.find(centerTreeIndex) == connectMap.end())
                        {
                            std::vector<int> tempV;
                            tempV.push_back(searchIndex);
                            connectMap[centerTreeIndex] = std::move(tempV);
                        }
                        else
                        {
                            connectMap[centerTreeIndex].push_back(searchIndex);
                        }
                        if(connectMap.find(searchIndex) == connectMap.end())
                        {
                            std::vector<int> tempV;
                            tempV.push_back(centerTreeIndex);
                            connectMap[searchIndex] = std::move(tempV);
                        }
                        else
                        {
                            connectMap[searchIndex].push_back(centerTreeIndex);
                        }
                        seedIndex = searchIndex;
                        isLoopGoOn = true;
                        connectNumVec[searchIndex]++; //某根支撑trunck 进行connnect 的次数
                        connectNumVec[centerTreeIndex]++;
                        break;
                    }
                    else
                    {
                        //继续寻找新的connect
                    }


                }
                else
                {
                    //isLoopGoOn = false;//要么进行了connnect 连接，break当前for循环，要么没生成connnect连接，寻找新种子发展connect连接
                }

            }
            if(cnt == indexDistances.size()) //向前延伸没办法进行connect,结束一轮connect连接，寻找新种子进行连接
                isLoopGoOn = false;
        }
    }

    processManeger.isNeedInterupWithSave();
    for(int i=0;i<connectNumVec.size();i++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        {
            if(processManeger.connectTreeIng()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        if( connectNumVec[i]==0 || connectNumVec[i]==1) //被独立出来的单根支撑需要再次去补充连接
        {
            if(connectNumVec[i]==1)
            {
                i=i;
            }
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            Vector centerP;
            centerP[0] = pointCloud.pts[i].x;
            centerP[1] = pointCloud.pts[i].y;
            centerP[2] = pointCloud.pts[i].z;
            float rSq = _connectTreeSearchR*_connectTreeSearchR;
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            int centerTreeIndex = i;
            Traits::Point centerTrunckUpP = treeVec[centerTreeIndex]->stickNode->point;
            Traits::Point centerTrunckDowmP = treeVec[centerTreeIndex]->jointPointVec[0]->point;
            for(int k=0;k<indexDistances.size();k++)
            {
                int searchIndex = (int)indexDistances[k].first;
                if((searchIndex == centerTreeIndex) )
                {
                    continue;
                }
                if(connectNumVec[i]==1) // 一条connect链条的两端trunck，再次寻找新的目标连接对象
                {
                    std::vector<int>& connectVecTemp = connectMap[i];
                    if((searchIndex == connectVecTemp[0]) ) //已经存在的连接不需要重新再连接
                    {
                        continue;
                    }
                }
                if(connectNumVec[searchIndex] >=maxConnectNum) //一根支撑不超过 4次连接
                {
                    continue;
                }
                Traits::Point searchTrunckUpP = treeVec[searchIndex]->stickNode->point;
                Traits::Point searchTrunckDowmP = treeVec[searchIndex]->jointPointVec[0]->point;
                if( (searchTrunckUpP[2] < centerTrunckDowmP[2] )||(searchTrunckDowmP[2] > centerTrunckUpP[2] ))
                {
                    continue;
                }
                float upPosZ = std::min(centerTrunckUpP[2],searchTrunckUpP[2]);
                float downPosZ = std::max(centerTrunckDowmP[2],searchTrunckDowmP[2]);
                float crossBarHeight = std::tan(Math3DHelper::angleToRadian(angle))*std::sqrt(indexDistances[k].second);
                if((upPosZ - downPosZ) < (crossBarHeight+startHeight) )
                {
                    continue;
                }
                std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
                std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVecTemp;
                float curZ = downPosZ + startHeight;
                while(true)
                {
                    Traits::Point crossStartP1 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ};
                    Traits::Point crossEndP1 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ+crossBarHeight};
                    crossLineVec.emplace_back(crossStartP1,crossEndP1);
                    Traits::Point crossStartP2 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ+crossBarHeight};
                    Traits::Point crossEndP2 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ};
                    crossLineVec.emplace_back(crossStartP2,crossEndP2);
                    curZ += crossBarHeight + interval;
                    if( (curZ+crossBarHeight) > upPosZ)
                        break;
                }
                for(auto& line:crossLineVec)
                {
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isColl = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                    if(!isColl)
                    {
                        crossBarDataVecTemp.emplace_back(treeVec[centerTreeIndex]->treeId,line.first,treeVec[searchIndex]->treeId,line.second);
                    }
                }

                if(crossBarDataVecTemp.size()>0)
                {
                    bool isConnectCrossRes = isConnectCross(treeVec,centerTreeIndex,searchIndex,connectMap,beConnectedFlagVec,kdtree,pointCloud,_connectTreeSearchR);
                    if(!isConnectCrossRes)
                    {
                        if(connectNumVec[i]==1) // 一条connect链条的两端trunck，再次寻找新的目标连接对象
                        {
                            std::vector<int>& connectVecTemp = connectMap[i];
                            QVector3D a = {(float)pointCloud.pts[centerTreeIndex].x,(float)pointCloud.pts[centerTreeIndex].y,(float)pointCloud.pts[centerTreeIndex].z};
                            QVector3D b = {(float)pointCloud.pts[searchIndex].x,(float)pointCloud.pts[searchIndex].y,(float)pointCloud.pts[searchIndex].z};
                            QVector3D c = {(float)pointCloud.pts[connectVecTemp[0]].x,(float)pointCloud.pts[connectVecTemp[0]].y,(float)pointCloud.pts[connectVecTemp[0]].z};
                            QVector3D dir1 = b-a;
                            QVector3D dir2 = c-a;
                            dir1.normalize();
                            dir2.normalize();
                            float dotValue = Math3DHelper::dotProduct(dir1,dir2);
                            if(dotValue > std::cos(Math3DHelper::angleToRadian(10))) //出现夹角很小的链接
                                continue;

                        }
                        beConnectedFlagVec[centerTreeIndex] = true; //searchIndex 之前就已经设置过连接状态
                        //维护connectMap
                        if(connectMap.find(centerTreeIndex) == connectMap.end())
                        {
                            std::vector<int> tempV;
                            tempV.push_back(searchIndex);
                            connectMap[centerTreeIndex] = std::move(tempV);
                        }
                        else
                        {
                            connectMap[centerTreeIndex].push_back(searchIndex);
                        }
                        if(connectMap.find(searchIndex) == connectMap.end())
                        {
                            std::vector<int> tempV;
                            tempV.push_back(centerTreeIndex);
                            connectMap[searchIndex] = std::move(tempV);
                        }
                        else
                        {
                            connectMap[searchIndex].push_back(centerTreeIndex);
                        }

                        std::copy(crossBarDataVecTemp.begin(),crossBarDataVecTemp.end(), std::back_inserter(crossBarDataVec) );
                        connectNumVec[searchIndex]++;
                        connectNumVec[centerTreeIndex]++;
                        break;
                    }
                    else
                    {
                        //不要进行连接，作为独立单根树
                    }

                }
            }
        }
    }
    processManeger.isNeedInterupWithSave();

    for(auto& ele:crossBarDataVec)
    {
        CrossBarMy* crossBar = new CrossBarMy();
        crossBar->configId = TreeSupportConfigHelper::getCurConfigId();
        crossBar->id = TreeSupportConfigHelper::getNodeAndTreeID();
        crossBar->startTreeId = std::get<0>(ele);
        crossBar->startPoint = {(float)std::get<1>(ele)[0],(float)std::get<1>(ele)[1],(float)std::get<1>(ele)[2]};
        crossBar->endTreeId = std::get<2>(ele);
        crossBar->endPoint = {(float)std::get<3>(ele)[0],(float)std::get<3>(ele)[1],(float)std::get<3>(ele)[2]};
        crossBar->isValid = true;
        idToCrossBarMap[crossBar->id] = crossBar;
    }
    if(!isPreview)
    {
        //记录tree中的connect信息,在支撑多脚本功能中也需要增加这个功能
        for(auto& crossBar:idToCrossBarMap)
        {
            TreeMy* treeStart = m_idToTreeMap[crossBar.second->startTreeId];
            TreeMy* treeEnd = m_idToTreeMap[crossBar.second->endTreeId];
            treeStart->connectTreeSet.insert(treeEnd->treeId);
            treeEnd->connectTreeSet.insert(treeStart->treeId);
            if(crossBar.second->startPoint[2] > treeStart->heighestCrossBarH) //第一根crossbar会使得heighestCrossBarH  lowestCrossBarH 值相等，这是合理的
            {
                treeStart->heighestCrossBarH = crossBar.second->startPoint[2];
            }
            if(crossBar.second->startPoint[2] < treeStart->lowestCrossBarH)
            {
                treeStart->lowestCrossBarH = crossBar.second->startPoint[2];
            }
            if(crossBar.second->endPoint[2] > treeEnd->heighestCrossBarH)
            {
                treeEnd->heighestCrossBarH = crossBar.second->endPoint[2];
            }
            if(crossBar.second->endPoint[2] < treeEnd->lowestCrossBarH)
            {
                treeEnd->lowestCrossBarH = crossBar.second->endPoint[2];
            }

        }

    }

    return true;
}
bool TreeSupportLib::getSupportPoint(std::vector<std::pair<QVector3D,int>>& lowestVertSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestVertAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceNoImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& supportAreaSupportPointV)
{
    lowestVertSupportPointV = modelPtr->tipSearchHelpler.m_lowestVertSupportPointV;
    lowestLineSupportPointV = modelPtr->tipSearchHelpler.m_lowestLineSupportPointV;
    lowestVertAroundSupportPointV = modelPtr->tipSearchHelpler.m_lowestVertAroundSupportPointV;
    lowestLineAroundSupportPointV = modelPtr->tipSearchHelpler.m_lowestLineAroundSupportPointV;
    lowestFaceImpendencySupportPointV = modelPtr->tipSearchHelpler.m_lowestFaceImpendencySupportPointV;
    lowestFaceNoImpendencySupportPointV = modelPtr->tipSearchHelpler.m_lowestFaceNoImpendencySupportPointV;
    supportAreaSupportPointV = modelPtr->tipSearchHelpler.m_supportAreaSupportPointV;
    return true;
}


//新版本调用的函数
//出现过手动支撑客户单setmode，导致里面的支撑点空间关系描述信息丢失，这个不会影响手动支撑，但完成手动编辑后直接去追加支撑就因为丢失了过去的支撑点描述信息导致无法做去重处理，导致重复添加支撑。
//所以要么用户导入场景后进行手动编辑，这时需要设置mode，这个过程中会修复支撑点空间关系描述信息，从而可以追加支撑
//要么老版本中克隆模型，同时会克隆支撑点空间关系信息，也可以setmode后进行追加支撑，此外setmode 就需要重新生成支撑。
bool TreeSupportLib::executeAgainAutoSupportClick(const AnycubicSupport::SupportModelType &modelVec,AnycubicSupport::EntityListImf& supportTriOutImf)
{

    GeomTriangles preBaseGeoTemp = m_curBaseGeo;
     AnycubicSupport::EntityList supportTriOut;
     OneStepRecord oneStepRecord;
     initHelper();//有可能用户导入场景文件，场景文件中有支撑，直接第一步就自动支撑，这时clearTreeSupportOnly 中会用到 redoundo,所以需要初始化
    clearTreeSupportOnly(true,oneStepRecord);
    //modelPtr->clearMode(); //model 实现了共享机制，不要再轻易去手动清空，会影响到其他支撑对象
    bool setModelSuc = setModel(modelVec);
    end_timer("end setModel into executeAutoSupportWithRecord=======");
    bool res = false;
    if(setModelSuc) //setModelSuc 为false 时，return res 为返回 false
    {
        bool executeAutoSupportSuc = executeAutoSupportWithRecord(supportTriOut,supportTriOutImf,oneStepRecord);
        res = executeAutoSupportSuc;
    }

      if(res)
    {
        oneStepRecord.PreAfterDataVecRecord[0].preData.baseGeo = preBaseGeoTemp;
        oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo = m_curBaseGeo;  //???此处pre  cur configId 有些乱，需要考虑下，类似其他这种场景也需要修改。
        oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId = m_baseConfigIdPre;
        oneStepRecord.PreAfterDataVecRecord[0].afterData.baseConfigId = m_baseConfigId;
    }
    else
    {
        oneStepRecord.PreAfterDataVecRecord[0].preData.baseGeo = preBaseGeoTemp;
        oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo.clear();
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = -1;
        m_curBaseGeo.clear();
        oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId = m_baseConfigIdPre;
        oneStepRecord.PreAfterDataVecRecord[0].afterData.baseConfigId = m_baseConfigId;
    }

    redoUndoHelper.pushOneStepToHistory(oneStepRecord); //如果生成支撑过程中被中途取消，则生成过程不会有记录内容，但生成之前的清空操作会有操作记录内容

    ///test
    /*
    int treeId = 39792;
    TreeFeature treeFeatureOut;
    TreeSupportConfigG configOut;
    getTreeStyle(treeId,treeFeatureOut,configOut);

    int crossBarId = 41354;
    TreeSupportConfigG configOut2;
    getCrossBarStyle(crossBarId,configOut2);

    std::vector<int> treeIdV;
    treeIdV.push_back(39792);
    std::vector<int> crossBarIdV;
    crossBarIdV.push_back(41354);
    bool isNeedSetBaseStyle = false;
    TreeSupportConfigG configIn = configOut;
    EntityListImf supportImfOut;
    setComponentsStyle(treeIdV,crossBarIdV,isNeedSetBaseStyle,configIn,supportImfOut);
    */




    #ifdef _WIN32
    CompactProcessMemory(GetCurrentProcessId()); // 紧缩当前进程
    #endif

    return res;
}
bool TreeSupportLib::removeTreeSupportClick()
{
    initHelper(); //可能导入场景后直接就删除所有支撑，这时候会因为 redoundoeScene 没有初始化而崩溃
    OneStepRecord oneStepRecord;
    clearTreeSupportOnly(true,oneStepRecord);
    if(!oneStepRecord.isEmpty())
    {
        redoUndoHelper.pushOneStepToHistory(oneStepRecord);
       // clearMode(); //移除所有支撑的按钮点击时，移除支撑即可，不需要清空模型数据
        return true;
    }
    return false; //空的移除支撑操作
}
bool TreeSupportLib::executeAutoSupport(AnycubicSupport::EntityList& supportTriOut)
{
    AnycubicSupport::EntityListImf supportImfOut;
    return  executeAutoSupport(supportTriOut,supportImfOut);
}

bool TreeSupportLib::executeAutoSupport(EntityListImf& supportImfOut)
{
    AnycubicSupport::EntityList supportTri;
    return  executeAutoSupport(supportTri,supportImfOut);
}
bool  TreeSupportLib::executeAutoSupport(AnycubicSupport::EntityList& supportTriOut,EntityListImf& supportImfOut)
{
    OneStepRecord oneStepRecord;
    bool res = executeAutoSupportWithRecord(supportTriOut,supportImfOut,oneStepRecord);
    if(res)
    {
        //if(!oneStepRecord.isEmpty()) //与客户端同步，客户端应该不会知道是否为空操作
        {
            #ifdef NEW_LIB_VER
                redoUndoHelper.pushOneStepToHistory(oneStepRecord);
            #endif
        }

    }
    return res;

}
bool  TreeSupportLib::executeAutoSupportWithRecord(AnycubicSupport::EntityList& supportTriOut,EntityListImf& supportImfOut, OneStepRecord& oneStepRecord)
{

    // TreeSupportLib* a = new TreeSupportLib;
    //a = nullptr;
     //a->getCanUndoNum();

    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    try {
#ifdef NEED_MODELOUT
    #ifdef UPDATE_TREE_CREATE_METHOD
            //bool res = executeAutoSupportFunUpdate(mesh, MAIN_MESH, supportTriOut, supportImfOut); //false
            bool res = executeAutoSupportFunStrategyCompare(mesh, MAIN_MESH,supportTriOut,supportImfOut,true); //false

    #else
            bool res = executeAutoSupportFun(mesh, MAIN_MESH, supportTriOut, supportImfOut); //false
    #endif
#else
    #ifdef UPDATE_TREE_CREATE_METHOD
        //bool res = executeAutoSupportFunUpdate(mesh, MAIN_MESH,supportTriOut,supportImfOut,true); //false
        //bool res = executeAutoSupportFun(mesh, MAIN_MESH, supportTriOut, supportImfOut); //false

        bool res = executeAutoSupportFunStrategyCompare(mesh, MAIN_MESH,supportTriOut,supportImfOut,true); //false
        //bool res = executeAutoSupportFunUseStratery(mesh, MAIN_MESH, supportTriOut, supportImfOut); //false

/*
          //自测划线支撑功能
        Traits::Point boundMinPTemp(1e8,1e8,1e8);
        Traits::Point boundMaxPTemp(-1e8,-1e8,-1e8);
        for(int index=0; index< mesh.n_vertices();index++)
        {
            #pragma omp critical(noConcurrentArea)
            {
                OpenMesh::VertexHandle vert = mesh.vertex_handle(index);
                Traits::Point p = mesh.point(vert);
                if(p[0] < boundMinPTemp[0])
                    boundMinPTemp[0] = p[0];
                if(p[1] < boundMinPTemp[1])
                    boundMinPTemp[1] = p[1];
                if(p[2] < boundMinPTemp[2])
                    boundMinPTemp[2] = p[2];
                if(p[0] > boundMaxPTemp[0])
                    boundMaxPTemp[0] = p[0];
                if(p[1] > boundMaxPTemp[1])
                    boundMaxPTemp[1] = p[1];
                if(p[2] > boundMaxPTemp[2])
                    boundMaxPTemp[2] = p[2];
            }

        }
        boundMinP = boundMinPTemp;
        boundMaxP = boundMaxPTemp;
        QVector3D rayDir(0,1,0);
        std::vector<std::vector<QVector3D>> drawPathV;
        std::vector<QVector3D> drawPath;
        //drawPath.push_back(QVector3D(boundMinP[0],boundMinP[1],boundMinP[2]));
        //drawPath.push_back(QVector3D(boundMaxP[0],boundMaxP[1],boundMaxP[2]));
        drawPath.push_back(QVector3D(-50,-50,25));
        drawPath.push_back(QVector3D(50,-50,25));
        drawPathV.push_back(drawPath);
        //bool res = executePaintLineAddSupport(true,0.5f,rayDir,drawPathV,supportImfOut);
        QVector3D hightP (0,0,20);
        bool res = executeEqualLineAddSupport(false,true,0.5f, hightP,supportImfOut);
*/
    #else
        bool res = false;
        res = executeAutoSupportFun(mesh, MAIN_MESH,supportTriOut,supportImfOut,true); //false //暂时关闭测试划线支撑
/*
 * //自测划线支撑功能
        float area = -1;
        OpenMesh::FaceHandle faceSelectTest;
        for(auto& faceTemp:mesh.faces())
        {
           Traits::Point fnTemp = mesh.calc_face_normal(faceTemp);
           if(fnTemp[2] < 0)
           {
                float areaTemp = mesh.calc_face_area(faceTemp);
               if(areaTemp >area)
               {
                   area = areaTemp;
                   faceSelectTest = faceTemp;
               }
           }
        }
        std::vector<Traits::Point> vertPv;
        for(const auto& vTemp:mesh.fv_range(faceSelectTest))
        {
            Traits::Point p =  mesh.point(vTemp);
            vertPv.push_back(p);
        }
        Traits::Point startP = (vertPv[0]+vertPv[1])/2;
        Traits::Point endP = (vertPv[0]+vertPv[2])/2;
        QVector3D startPq(startP[0],startP[1],startP[2]);
        QVector3D endPq(endP[0],endP[1],endP[2]);
        std::vector<std::tuple<int,bool,QVector3D>> path;
        path.emplace_back(faceSelectTest.idx(),true,startPq);
        path.emplace_back(faceSelectTest.idx(),true,endPq);
        std::vector<std::vector<std::tuple<int,bool,QVector3D>>> pathTipV;
        pathTipV.push_back(path);
        res = executePaintLineAddSupportOld( mesh,MAIN_MESH,true,0.5,pathTipV,supportTriOut,supportImfOut,true);
*/
    #endif
#endif
        if(res) //执行成功才生成记录
        {
            #ifdef NEW_LIB_VER
                generateAddSupportRecord(supportImfOut,oneStepRecord);
            #endif
        }
        return res;
    } catch (...) {
        clearTreeSupportOnlyWithNoRecord();
        supportTriOut.clear();
        supportImfOut.clear();
        return false;
    }
    return true;
}
//导入模型，直接进行追加支撑
bool TreeSupportLib::executeAutoAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,AnycubicSupport::EntityListImf& supportTriOutImf)
{

     AnycubicSupport::EntityList supportTriOut;
    bool setModelSuc = setModel(modelVec);
    bool res = false;
    if(setModelSuc) //setModelSuc 为false 时，return res 为返回 false
    {
        res = executeAutoAddSupport(supportTriOutImf);
    }
 return res;
}
//导入场景文件，直接追加支撑的使用情景
bool TreeSupportLib::executeAutoAddSupportWithNoParaSetModel(AnycubicSupport::EntityListImf& supportTriOutImf)
{

     AnycubicSupport::EntityList supportTriOut;
    bool setModelSuc = setModel();
    bool res = false;
    if(setModelSuc) //setModelSuc 为false 时，return res 为返回 false
    {
        res = executeAutoAddSupport(supportTriOutImf);
    }
 return res;
}
bool TreeSupportLib::executePartAreaAddSupportWithNoParaSetModel(bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,AnycubicSupport::EntityListImf& supportTriOutImf)
{

     AnycubicSupport::EntityList supportTriOut;
    bool setModelSuc = setModel();
    bool res = false;
    if(setModelSuc) //setModelSuc 为false 时，return res 为返回 false
    {
        res = executePartAreaAddSupport(isAllAreaFaceNeedSupport,partAreaTipV,error,allFaceIndexSetIn,supportTriOutImf);
    }
 return res;
}
bool TreeSupportLib::executePartAreaAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,AnycubicSupport::EntityListImf& supportTriOutImf)
{

     AnycubicSupport::EntityList supportTriOut;
    bool setModelSuc = setModel(modelVec);
    bool res = false;
    if(setModelSuc) //setModelSuc 为false 时，return res 为返回 false
    {
        res = executePartAreaAddSupport(isAllAreaFaceNeedSupport,partAreaTipV,error,allFaceIndexSetIn,supportTriOutImf);
    }
 return res;
}
bool TreeSupportLib::executePartAreaAddSupport(bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn, EntityListImf& supportImf)
{

    // TreeSupportLib* a = new TreeSupportLib;
    //a = nullptr;
     //a->getCanUndoNum();
    initHelper(); //防止意外，有没有可能性导入场景直接从这进入，然后引起崩溃
    GeomTriangles preBaseGeoTemp = m_curBaseGeo;

    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    EntityList entityList;
    OneStepRecord oneStepRecord;
    AnycubicSupport::TreeGroup treeDataPre;
    supportSceneHelper.getSupportScene(treeDataPre);
    SupportTipScene supportTipScenePre;
    modelPtr->getSupportTipScene(supportTipScenePre);
    modelPtr->isDoSearchFeatureAgainWhenAddTree = false;

    //isAllAreaFaceNeedSupport = true;
    try {

#ifdef NEED_MODELOUT
        bool res = executePartAreaAddSupport(mesh, MAIN_MESH,isAllAreaFaceNeedSupport,partAreaTipV,error,allFaceIndexSetIn,entityList,supportImf);
#else
        bool res = executePartAreaAddSupport(mesh, MAIN_MESH,isAllAreaFaceNeedSupport,partAreaTipV,error,allFaceIndexSetIn,entityList,supportImf,false);
#endif
        if(res) //执行成功才生成记录
        {

        #ifdef NEW_LIB_VER
            OneStepRecord oneStepRecord;
            generateAddSupportRecord(supportImf,oneStepRecord);
            redoUndoHelper.pushBackOneStep(oneStepRecord);
            //redoUndoHelper.pushOneStepToHistory(oneStepRecord);
        #endif
        }
        return res;
    } catch (...) {
        clearTreeSupportOnlyWithNoRecord();
        if(modelPtr->isDoSearchFeatureAgainWhenAddTree) //只有追加支撑时确实重新计算过特征信息，那么半路取消追加支撑时才进行数据清空回退
        { //不要轻易清空model信息，因为过去的锚点描述信息依赖的 最低面，悬垂面等迭代器信息是依赖  model 的特征的。清空后过去的锚点信息中的描述信息将失效，所以只有不存在过去的锚点信息时才能做这种清空操作。
            modelPtr->clearModeByCancelAddTree();
        }
        modelPtr->setSupportTipScene(supportTipScenePre);
        supportSceneHelper.setSupportScene(treeDataPre);  //数据还原回去，注意支撑点被全部清空后再还原，数据还原要充分回到原先一模一样的状态
        return false;
    }

}
bool TreeSupportLib::executePaintLineAddSupport(bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut)
{

    // TreeSupportLib* a = new TreeSupportLib;
    //a = nullptr;
     //a->getCanUndoNum();
    initHelper(); //防止意外，有没有可能性导入场景直接从这进入，然后引起崩溃
    GeomTriangles preBaseGeoTemp = m_curBaseGeo;

    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    EntityList entityList;
    OneStepRecord oneStepRecord;
    AnycubicSupport::TreeGroup treeDataPre;
    supportSceneHelper.getSupportScene(treeDataPre);
    SupportTipScene supportTipScenePre;
    modelPtr->getSupportTipScene(supportTipScenePre);
    modelPtr->isDoSearchFeatureAgainWhenAddTree = false;

    //isAllAreaFaceNeedSupport = true;
    try {

#ifdef NEED_MODELOUT
        bool res =  executePaintLineAddSupport(mesh,MAIN_MESH,isAllAreaFaceNeedSupport,intervalDis,rayDir,drawPathV,entityList,supportImfOut);
#else
        bool res =  executePaintLineAddSupport(mesh,MAIN_MESH,isAllAreaFaceNeedSupport,intervalDis,rayDir,drawPathV,entityList,supportImfOut,false);

#endif
        if(res) //执行成功才生成记录
        {

        #ifdef NEW_LIB_VER
            OneStepRecord oneStepRecord;
            generateAddSupportRecord(supportImfOut,oneStepRecord);
            redoUndoHelper.pushBackOneStep(oneStepRecord);
            //redoUndoHelper.pushOneStepToHistory(oneStepRecord);
        #endif
        }
        return res;
    } catch (...) {
        clearTreeSupportOnlyWithNoRecord();
        if(modelPtr->isDoSearchFeatureAgainWhenAddTree) //只有追加支撑时确实重新计算过特征信息，那么半路取消追加支撑时才进行数据清空回退
        { //不要轻易清空model信息，因为过去的锚点描述信息依赖的 最低面，悬垂面等迭代器信息是依赖  model 的特征的。清空后过去的锚点信息中的描述信息将失效，所以只有不存在过去的锚点信息时才能做这种清空操作。
            modelPtr->clearModeByCancelAddTree();
        }
        modelPtr->setSupportTipScene(supportTipScenePre);
        supportSceneHelper.setSupportScene(treeDataPre);  //数据还原回去，注意支撑点被全部清空后再还原，数据还原要充分回到原先一模一样的状态
        return false;
    }

}
bool TreeSupportLib::executePaintLineAddSupportOld(bool isAllAreaFaceNeedSupport,float intervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipV,EntityListImf& supportImfOut)
{

    // TreeSupportLib* a = new TreeSupportLib;
    //a = nullptr;
     //a->getCanUndoNum();
    initHelper(); //防止意外，有没有可能性导入场景直接从这进入，然后引起崩溃
    GeomTriangles preBaseGeoTemp = m_curBaseGeo;

    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    EntityList entityList;
    OneStepRecord oneStepRecord;
    AnycubicSupport::TreeGroup treeDataPre;
    supportSceneHelper.getSupportScene(treeDataPre);
    SupportTipScene supportTipScenePre;
    modelPtr->getSupportTipScene(supportTipScenePre);
    modelPtr->isDoSearchFeatureAgainWhenAddTree = false;

    //isAllAreaFaceNeedSupport = true;
    try {

#ifdef NEED_MODELOUT
        bool res =  executePaintLineAddSupportOld(mesh,MAIN_MESH,isAllAreaFaceNeedSupport,intervalDis,pathTipV,entityList,supportImfOut);
#else
        bool res =  executePaintLineAddSupportOld(mesh,MAIN_MESH,isAllAreaFaceNeedSupport,intervalDis,pathTipV,entityList,supportImfOut,false);

#endif
        if(res) //执行成功才生成记录
        {

        #ifdef NEW_LIB_VER
            OneStepRecord oneStepRecord;
            generateAddSupportRecord(supportImfOut,oneStepRecord);
            redoUndoHelper.pushBackOneStep(oneStepRecord);
            //redoUndoHelper.pushOneStepToHistory(oneStepRecord);
        #endif
        }
        return res;
    } catch (...) {
        clearTreeSupportOnlyWithNoRecord();
        if(modelPtr->isDoSearchFeatureAgainWhenAddTree) //只有追加支撑时确实重新计算过特征信息，那么半路取消追加支撑时才进行数据清空回退
        { //不要轻易清空model信息，因为过去的锚点描述信息依赖的 最低面，悬垂面等迭代器信息是依赖  model 的特征的。清空后过去的锚点信息中的描述信息将失效，所以只有不存在过去的锚点信息时才能做这种清空操作。
            modelPtr->clearModeByCancelAddTree();
        }
        modelPtr->setSupportTipScene(supportTipScenePre);
        supportSceneHelper.setSupportScene(treeDataPre);  //数据还原回去，注意支撑点被全部清空后再还原，数据还原要充分回到原先一模一样的状态
        return false;
    }

}


bool TreeSupportLib::executeEqualLineAddSupport(bool isPreview, bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D hightP,EntityListImf& supportImfOut)
{

    // TreeSupportLib* a = new TreeSupportLib;
    //a = nullptr;
     //a->getCanUndoNum();
    initHelper(); //防止意外，有没有可能性导入场景直接从这进入，然后引起崩溃
    GeomTriangles preBaseGeoTemp = m_curBaseGeo;

    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    EntityList entityList;
    OneStepRecord oneStepRecord;
    AnycubicSupport::TreeGroup treeDataPre;
    supportSceneHelper.getSupportScene(treeDataPre);
    SupportTipScene supportTipScenePre;
    modelPtr->getSupportTipScene(supportTipScenePre);
    modelPtr->isDoSearchFeatureAgainWhenAddTree = false;


    Traits::Point boundMinPTemp(1e8,1e8,1e8);
    Traits::Point boundMaxPTemp(-1e8,-1e8,-1e8);
    for(int index=0; index< mesh.n_vertices();index++)
    {
        #pragma omp critical(noConcurrentArea)
        {
            OpenMesh::VertexHandle vert = mesh.vertex_handle(index);
            Traits::Point p = mesh.point(vert);
            if(p[0] < boundMinPTemp[0])
                boundMinPTemp[0] = p[0];
            if(p[1] < boundMinPTemp[1])
                boundMinPTemp[1] = p[1];
            if(p[2] < boundMinPTemp[2])
                boundMinPTemp[2] = p[2];
            if(p[0] > boundMaxPTemp[0])
                boundMaxPTemp[0] = p[0];
            if(p[1] > boundMaxPTemp[1])
                boundMaxPTemp[1] = p[1];
            if(p[2] > boundMaxPTemp[2])
                boundMaxPTemp[2] = p[2];
        }

    }
    boundMinP = boundMinPTemp;
    boundMaxP = boundMaxPTemp;
    QVector3D boundMinPQ(boundMinP[0],boundMinP[1],boundMinP[2]);
    QVector3D boundMaxPQ(boundMaxP[0],boundMaxP[1],boundMaxP[2]);

    //isAllAreaFaceNeedSupport = true;
    try {

#ifdef NEED_MODELOUT
        bool res =  executeEqualLineAddSupport(isPreview,mesh, MAIN_MESH,isAllAreaFaceNeedSupport, intervalDis, boundMaxPQ, boundMinPQ,hightP,entityList,supportImfOut);

#else
        bool res =  executeEqualLineAddSupport(isPreview,mesh, MAIN_MESH,isAllAreaFaceNeedSupport, intervalDis, boundMaxPQ,boundMinPQ,hightP,entityList,supportImfOut,false);

#endif
        if(res) //执行成功才生成记录
        {
        #ifdef NEW_LIB_VER
            if(!isPreview)
            {
                OneStepRecord oneStepRecord;
                generateAddSupportRecord(supportImfOut,oneStepRecord);
                redoUndoHelper.pushBackOneStep(oneStepRecord);
                //redoUndoHelper.pushOneStepToHistory(oneStepRecord);
            }
        #endif
        }
        return res;
    } catch (...) {
        clearTreeSupportOnlyWithNoRecord();
        if(modelPtr->isDoSearchFeatureAgainWhenAddTree) //只有追加支撑时确实重新计算过特征信息，那么半路取消追加支撑时才进行数据清空回退
        { //不要轻易清空model信息，因为过去的锚点描述信息依赖的 最低面，悬垂面等迭代器信息是依赖  model 的特征的。清空后过去的锚点信息中的描述信息将失效，所以只有不存在过去的锚点信息时才能做这种清空操作。
            modelPtr->clearModeByCancelAddTree();
        }
        modelPtr->setSupportTipScene(supportTipScenePre);
        supportSceneHelper.setSupportScene(treeDataPre);  //数据还原回去，注意支撑点被全部清空后再还原，数据还原要充分回到原先一模一样的状态
        return false;
    }

}
bool TreeSupportLib::executeAutoAddSupportTestPartAdd(EntityListImf& supportImf)
{
    bool isAllAreaFaceNeedSupport = false;
    std::vector<std::pair<int,QVector3D>> partAreaTipV;
    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    int n= mesh.n_faces();
    for(int i=0;i<n;i++)
    {
        OpenMesh::FaceHandle face = mesh.face_handle(i);
        Traits::Point fn = mesh.calc_face_normal(face);
        if(fn[2] > 0)
            continue;
        std::vector<SupportTip> faceSamplingPointV;
        modelPtr->tipSearchHelpler.samplingOneFaceTips(mesh,face,0.5,faceSamplingPointV);
        for(auto& ele:faceSamplingPointV)
        {
            QVector3D tempP = {(float)ele.point[0],(float)ele.point[1],(float)ele.point[2]};
            int faceIndex = modelPtr->modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][i];
            partAreaTipV.emplace_back(faceIndex,tempP);
        }

    }
    float error = 0.1f;
    //bool res = executePartAreaAddSupport(isAllAreaFaceNeedSupport, partAreaTipV,error,supportImf);

    return true;
}
bool TreeSupportLib::executeAutoAddSupport(EntityListImf& supportImf)
{

    // TreeSupportLib* a = new TreeSupportLib;
    //a = nullptr;
     //a->getCanUndoNum();
    initHelper(); //防止意外，有没有可能性导入场景直接从这进入，然后引起崩溃
    GeomTriangles preBaseGeoTemp = m_curBaseGeo;

    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    EntityList entityList;
    OneStepRecord oneStepRecord;
    AnycubicSupport::TreeGroup treeDataPre;
    supportSceneHelper.getSupportScene(treeDataPre);
    SupportTipScene supportTipScenePre;
    modelPtr->getSupportTipScene(supportTipScenePre);
    modelPtr->isDoSearchFeatureAgainWhenAddTree = false;

    try {

#ifdef NEED_MODELOUT
        bool res = executeAutoAddSupport(mesh, MAIN_MESH,entityList,supportImf);
#else
        bool res = executeAutoAddSupport(mesh, MAIN_MESH,entityList,supportImf,false);
#endif
        if(res) //执行成功才生成记录
        {

        #ifdef NEW_LIB_VER
            OneStepRecord oneStepRecord;
            generateAddSupportRecord(supportImf,oneStepRecord);
            redoUndoHelper.pushOneStepToHistory(oneStepRecord);
        #endif
        }
        return res;
    } catch (...) {
        clearTreeSupportOnlyWithNoRecord();
        if(modelPtr->isDoSearchFeatureAgainWhenAddTree) //只有追加支撑时确实重新计算过特征信息，那么半路取消追加支撑时才进行数据清空回退
        { //不要轻易清空model信息，因为过去的锚点描述信息依赖的 最低面，悬垂面等迭代器信息是依赖  model 的特征的。清空后过去的锚点信息中的描述信息将失效，所以只有不存在过去的锚点信息时才能做这种清空操作。
            modelPtr->clearModeByCancelAddTree();
        }
        modelPtr->setSupportTipScene(supportTipScenePre);
        supportSceneHelper.setSupportScene(treeDataPre);  //数据还原回去，注意支撑点被全部清空后再还原，数据还原要充分回到原先一模一样的状态
        return false;
    }

}
//追加支撑目前没有做终止函数的操作，后续需要增加，添加中断处理
bool TreeSupportLib::executeAutoAddSupport(EntityList& entityList)
{
    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    EntityListImf supportImf;
    return executeAutoAddSupport(mesh, MAIN_MESH,entityList,supportImf);
}
bool TreeSupportLib::updateTreeSupportTipFaceId()
{
    for(auto& ele:m_idToTreeMap)
    {
        if(!ele.second->isReinForceSingleTree)//此处需要区别 faceindex==-1????,抽壳挖空后的faceid更新
        {
            if(ele.second->supportTip.faceIndex >=0)
                ele.second->supportTip.faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceIndex];
            else
            {
                ele.second->supportTip.faceId = -1; //faceindex 为 -1 的话，那么faceid 也需要修改为 -1 ， 比如一些挖空区域的支撑，或者faceindex更新时没有匹配到空间关系的支撑，这类支撑目前不考虑参与互斥
            }
        }
    }
    return true;
}
bool TreeSupportLib::updateTreeSupportTipFaceIndex(std::map<int,int>& supoortTipIdToNewFaceIndexMap)
{
    for(auto& ele:m_idToTreeMap)
    {
        if(!ele.second->isReinForceSingleTree)
        {
            if(supoortTipIdToNewFaceIndexMap.find(ele.second->supportTip.tipId) != supoortTipIdToNewFaceIndexMap.end())
            {
                ele.second->supportTip.faceIndex = supoortTipIdToNewFaceIndexMap[ele.second->supportTip.tipId];
                if(ele.second->supportTip.faceIndex == -1) //使用m_idToSupportTipMap 中的atrr, attrChild 进行更新
                {
                    ele.second->supportTip.attr = modelPtr->m_idToSupportTipMap[ele.second->supportTip.tipId].attr;
                    ele.second->supportTip.attrChild = modelPtr->m_idToSupportTipMap[ele.second->supportTip.tipId].attrChild;
                }
            }
        }
    }
    return true;
}
bool TreeSupportLib::getCurrentTipSet(std::set<int>& tipIdSet)
{
    for(auto& ele:m_idToTreeMap)
    {
        TreeMy* tree = ele.second;
        if(!tree->isReinForceSingleTree)
        {
            tipIdSet.insert(tree->supportTip.tipId);
        }
    }
    return true;
}
bool TreeSupportLib::executePaintLineAddSupportWithSetModelOld(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,float intervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipV,EntityListImf& supportImfOut)
{
    return false;
}
bool TreeSupportLib::executePaintLineAddSupportWithNoParaSetModelOld(bool isAllAreaFaceNeedSupport,float intervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipV,EntityListImf& supportImfOut)
{
    return false;
}
bool TreeSupportLib::executePaintLineAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut)
{
    return false;
}
bool TreeSupportLib::executePaintLineAddSupportWithNoParaSetModel(bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut)
{
    return false;
}
//逻辑中存在一个风险，射线平面上的前后点距离<0.01f, 投射到模型上恰好也射中破碎区域，但实际上射中的这两个区域比较远，但代码逻辑中会把这种情形终结，不再细分射线平面上的这两个前后点，从而遗漏射到模型上的插值点。但这种极端情况也不至于产生什么严重的后果，降低些用户体验而已。
bool TreeSupportLib::getDrawPathMidP(MyMesh& mesh,int depthN,QVector3D rayDirIn,QVector3D curP,QVector3D nextP,std::vector<std::pair<int,QVector3D>>& midPV)
{
    if(depthN > 8) //下述代码pathChild.push_back(tempP); 中会出现精度丢失问题，导致递归死循环，解决这个递归太多层的问题。
        return true;
    float disCurToNext = Math3DHelper::distance(curP, nextP);
    //if (disCurToNext < 1e-6)
      //  return true;
    QVector3D pathDir = nextP - curP;
    pathDir.normalize();
    Traits::Point rayDir{rayDirIn[0],rayDirIn[1],rayDirIn[2]};
    Traits::Point originalCurP{curP[0],curP[1],curP[2]} ;
    rayDir.normalize();
    bool isFront = false;
    Traits::Point intersect_pt;
    size_t intersect_id;
    bool isHit = modelPtr->modelMeshPtr->collisionCheckHelpler.checkRayCollision(originalCurP,rayDir,intersect_pt,intersect_id,isFront); //此处需要异常处理，没有构建出这些对象时需要return false
    Traits::Point originalNextP{nextP[0],nextP[1],nextP[2]} ;
    rayDir.normalize();
    bool isFrontNext = false;
    Traits::Point intersect_ptNext;
    size_t intersect_idNext;
    bool isHitNext = modelPtr->modelMeshPtr->collisionCheckHelpler.checkRayCollision(originalNextP,rayDir,intersect_ptNext,intersect_idNext,isFrontNext);

    if( (isHit&&isFront) && (isHitNext&&isFrontNext))
    {
        float disTemp = Math3DHelper::distance(intersect_pt,intersect_ptNext);
        if(disTemp < 0.1f)
        {
            midPV.emplace_back((int)intersect_id,QVector3D(intersect_pt[0],intersect_pt[1],intersect_pt[2]));
            midPV.emplace_back((int)intersect_idNext,QVector3D(intersect_ptNext[0],intersect_ptNext[1],intersect_ptNext[2]));
        }
        else
        {
            int cnt = disTemp/0.1f +1; //一定要+1.否则 cnt取值为1 的话就会出现死循环，不断的重复 （curP,nextP）作为 pathChild进入一下轮递归
            float disOriginalTemp = Math3DHelper::distance(curP,nextP);
            float stepTemp = disOriginalTemp/cnt;
            std::vector<QVector3D> pathChild;
            if (depthN > 100)
                depthN = depthN;
            for(int j=0;j<cnt;j++)
            {
                //调试发现有这种情况： stepTemp 值非常小，QVector3D q 是一个很小的增量，加到 tempP 中后，浮点数被舍弃，curp和tempP相同，当 q稍微大些时，tempP会比 curp 稍微大些，pathChild存放（a,a,a,b,b,b）,
                //a = curP,b = nextP,于是遍历到（a,b）时，递归出现死循环，要么解决精度问题，要么拦截这种死循环递归，舍弃精度。
                QVector3D q = j * stepTemp * pathDir;
                QVector3D tempP = curP + j*stepTemp*pathDir;
                pathChild.push_back(tempP);
            }
            pathChild.push_back(nextP);
            midPV.emplace_back((int)intersect_id,QVector3D(intersect_pt[0],intersect_pt[1],intersect_pt[2]));
            for(int j=0;j<(pathChild.size()-1);j++)
            {
                getDrawPathMidP(mesh,depthN+1,rayDirIn,pathChild[j],pathChild[j+1],midPV);
            }
            midPV.emplace_back((int)intersect_idNext,QVector3D(intersect_ptNext[0],intersect_ptNext[1],intersect_ptNext[2]));
        }
    }
    else if(isHit&&isFront)
    {
        float disOriginalTemp = Math3DHelper::distance(curP,nextP);
        if(disOriginalTemp < 0.01f)
        {
            midPV.emplace_back((int)intersect_id,QVector3D(intersect_pt[0],intersect_pt[1],intersect_pt[2]));
        }
        else
        {
            int cnt = disOriginalTemp/0.01f+1;
            float stepTemp = disOriginalTemp/cnt;
            std::vector<QVector3D> pathChild;
            for(int j=0;j<cnt;j++)
            {
                QVector3D tempP = curP + j*stepTemp*pathDir;
                pathChild.push_back(tempP);
            }
            pathChild.push_back(nextP);
            midPV.emplace_back((int)intersect_id,QVector3D(intersect_pt[0],intersect_pt[1],intersect_pt[2]));
            for(int j=0;j<(pathChild.size()-1);j++)
            {
                getDrawPathMidP(mesh,depthN+1,rayDirIn,pathChild[j],pathChild[j+1],midPV);
            }
        }
    }
    else if(isHitNext&&isFrontNext)
    {
        float disOriginalTemp = Math3DHelper::distance(curP,nextP);
        if(disOriginalTemp < 0.01f)
        {
            midPV.emplace_back((int)intersect_idNext,QVector3D(intersect_ptNext[0],intersect_ptNext[1],intersect_ptNext[2]));
        }
        else
        {
            int cnt = disOriginalTemp/0.01f+1;
            float stepTemp = disOriginalTemp/cnt;
            std::vector<QVector3D> pathChild;
            for(int j=0;j<cnt;j++)
            {
                QVector3D tempP = curP + j*stepTemp*pathDir;
                pathChild.push_back(tempP);
            }
            pathChild.push_back(nextP);
            for(int j=0;j<(pathChild.size()-1);j++)
            {
                getDrawPathMidP(mesh,depthN+1,rayDirIn,pathChild[j],pathChild[j+1],midPV);
            }
            midPV.emplace_back((int)intersect_idNext,QVector3D(intersect_ptNext[0],intersect_ptNext[1],intersect_ptNext[2]));
        }
    }
    else
    {
        float disOriginalTemp = Math3DHelper::distance(curP,nextP);
        if(disOriginalTemp < 0.01f)
        {
            //始末点不用存入midpath
        }
        else
        {
            int cnt = disOriginalTemp/0.01f+1;
            float stepTemp = disOriginalTemp/cnt;
            std::vector<QVector3D> pathChild;
            for(int j=0;j<cnt;j++)
            {
                QVector3D tempP = curP + j*stepTemp*pathDir;
                pathChild.push_back(tempP);
            }
            pathChild.push_back(nextP);
            for(int j=0;j<(pathChild.size()-1);j++)
            {
                getDrawPathMidP(mesh,depthN+1,rayDirIn,pathChild[j],pathChild[j+1],midPV);
            }
        }
    }


    return true;
}
bool TreeSupportLib::caculateEqualHightLine(MyMesh& mesh,GeomTrianglesType type,QVector3D maxVectangleP,QVector3D minVectangleP,QVector3D hightP,std::vector<std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> >& someEqualLineInterpolateOut)
{
    hightP[2] += 1e-6; //加入这种轻微的偏差，可以避开等高线与面片顶点或者面片边的完全重合，简化逻辑，用户输入是鼠标移动方式的输入，不是输入框编辑数值的输入
    //QVector3D minVectangleP;
    //QVector3D maxVectangleP;
    float modelLengh = maxVectangleP[0] - minVectangleP[0];
    float modelWidth = maxVectangleP[1] - minVectangleP[1];
    float modelHight = maxVectangleP[2] - minVectangleP[2];
    float rayStep = 0.1f;
    if(hightP[2]<minVectangleP[2] && hightP[2]>minVectangleP[2] )
    {
        return false;
    }
    std::vector<QVector3D> lengthOriginalRayPV;
    std::vector<QVector3D> widthOriginalRayPV;
    int lengthCnt = modelLengh/rayStep;
    int widthCnt = modelWidth/rayStep;
    float lenghtStep = modelLengh/lengthCnt;
    float widthStep = modelLengh/widthCnt;
    for(int i=0;i<lengthCnt;i++)
    {
        QVector3D originalTempP;
        originalTempP[0] = minVectangleP[0]+i*lenghtStep;
        originalTempP[1] = minVectangleP[1];
        originalTempP[2] = hightP[2];
        lengthOriginalRayPV.push_back(originalTempP);
    }
    for(int i=0;i<widthCnt;i++)
    {
        QVector3D originalTempP;
        originalTempP[1] = minVectangleP[1]+i*widthStep;
        originalTempP[0] = minVectangleP[0];
        originalTempP[2] = hightP[2];
        widthOriginalRayPV.push_back(originalTempP);
    }
    std::set<int> faceIdSet;
    for(auto& originalP:lengthOriginalRayPV)
    {
        bool isFront = false;
        Traits::Point intersect_pt;
        size_t intersect_id;
        Traits::Point rayDir(0,1,0);
        Traits::Point originalCurP{originalP[0],originalP[1],originalP[2]} ;
        std::vector<int> faceAreaInserct;
        bool isHit = modelPtr->modelMeshPtr->collisionCheckHelpler.checkRayCollision(originalCurP,rayDir,faceAreaInserct); //此处需要异常处理，没有构建出这些对象时需要return false
        if(isHit)
        {
            for(auto& faceIdEle:faceAreaInserct)
                faceIdSet.insert(faceIdEle);
        }
    }
    for(auto& originalP:widthOriginalRayPV)
    {
        bool isFront = false;
        Traits::Point intersect_pt;
        size_t intersect_id;
        Traits::Point rayDir(1,0,0);
        Traits::Point originalCurP{originalP[0],originalP[1],originalP[2]} ;
        std::vector<int> faceAreaInserct;
        bool isHit = modelPtr->modelMeshPtr->collisionCheckHelpler.checkRayCollision(originalCurP,rayDir,faceAreaInserct); //此处需要异常处理，没有构建出这些对象时需要return false
        if(isHit)
        {
            for(auto& faceIdEle:faceAreaInserct)
                faceIdSet.insert(faceIdEle);
        }
    }
    //开始计算轨迹线，找出多条等高轨迹线。
    std::map<OpenMesh::FaceHandle,bool> visitMap;
    for(auto& faceId:faceIdSet)
    {
         OpenMesh::FaceHandle faceTemp(faceId);
         visitMap[faceTemp] = false;
    }
    std::vector<std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> > someEqualLine;

    auto dirSearchEqualLineFun = [&](OpenMesh::FaceHandle faceHandleSeed,std::vector<OpenMesh::HalfedgeHandle> validHfV,std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>>& oneEqualLine)->bool
    {
            Traits::Point fromP0 = mesh.point(mesh.from_vertex_handle(validHfV[0]));
            Traits::Point toP0 = mesh.point(mesh.to_vertex_handle(validHfV[0]));
            Traits::Point inserctP0 = ((hightP[2]-fromP0[2])/(toP0[2]-fromP0[2]) )*(toP0-fromP0) + fromP0;
            Traits::Point fromP1 = mesh.point(mesh.from_vertex_handle(validHfV[1]));
            Traits::Point toP1 = mesh.point(mesh.to_vertex_handle(validHfV[1]));
            Traits::Point inserctP1 = ((hightP[2]-fromP1[2])/(toP1[2]-fromP1[2]) )*(toP1-fromP1) + fromP1;
            OpenMesh::HalfedgeHandle nextHf = validHfV[1];
            oneEqualLine.emplace_back(inserctP0,faceHandleSeed);
            OpenMesh::HalfedgeHandle oppositeHfTemp = mesh.opposite_halfedge_handle(nextHf);
            OpenMesh::FaceHandle p1HfFace = mesh.face_handle(oppositeHfTemp);
            oneEqualLine.emplace_back(inserctP1,p1HfFace);
            if(p1HfFace.is_valid())
                visitMap[p1HfFace] = true; //visitMap 中可能没有 p1HfFace 元素，那就当做插入一个新值也没关系
            bool isBackToOriginalPos = false;
            while(true)
            {
                OpenMesh::HalfedgeHandle oppositeHfTemp = mesh.opposite_halfedge_handle(nextHf);
                OpenMesh::FaceHandle nextHfFace = mesh.face_handle(oppositeHfTemp);
                if(!nextHfFace.is_valid())
                {
                    break;
                }
                OpenMesh::HalfedgeHandle oppositeFaceNextHf;
                int cnt = 0;
                std::vector<std::pair<Traits::Point, Traits::Point>> lineVec;
                for(const auto& hfTemp:mesh.fh_range(nextHfFace))
                {
                    cnt++;
                    Traits::Point fromP = mesh.point(mesh.from_vertex_handle(hfTemp));
                    Traits::Point toP = mesh.point(mesh.to_vertex_handle(hfTemp));
                    lineVec.emplace_back(fromP,toP);
                    if((fromP[2]>hightP[2]&&toP[2]<hightP[2]) || (fromP[2]<hightP[2]&&toP[2]>hightP[2]))
                    {
                        if(hfTemp != oppositeHfTemp)
                        {
                            oppositeFaceNextHf = hfTemp;
                            break;
                        }
                    }
                    if (cnt == 3)
                    {
                        cnt = cnt;
                    }
                }
                if (!oppositeFaceNextHf.is_valid()) //此处代码观察数值自测确实遇到过，需要找出合适的解决方法？？？？
                {
                    break;
                }
                Traits::Point fromPNext = mesh.point(mesh.from_vertex_handle(nextHf));
                Traits::Point toPNext = mesh.point(mesh.to_vertex_handle(nextHf));
                Traits::Point inserctPNext = ((hightP[2]-fromPNext[2])/(toPNext[2]-fromPNext[2]) )*(toPNext-fromPNext) + fromPNext;
                oneEqualLine.emplace_back(inserctPNext,nextHfFace);
                if(nextHfFace.is_valid())
                    visitMap[nextHfFace] = true;//visitMap 中可能没有 p1HfFace 元素，那就当做插入一个新值也没关系
                float disToOriginalPos =  Math3DHelper::distance(inserctPNext,inserctP0);
                if(disToOriginalPos < 1e-6)//回到起点
                {
                    isBackToOriginalPos = true;
                    break;
                }
                nextHf = oppositeFaceNextHf;
            }
            return isBackToOriginalPos;
    };
    while(faceIdSet.size()>0)
    {
        auto itr = faceIdSet.begin();
        int faceIdSeed = *itr;
        OpenMesh::FaceHandle faceHandleSeed(faceIdSeed);
        faceIdSet.erase(itr);
        if(visitMap[faceHandleSeed])
        {
            continue;
        }
        std::vector<OpenMesh::HalfedgeHandle> validHfV;
        for(const auto& hfTemp:mesh.fh_range(faceHandleSeed))
        {
            Traits::Point fromP = mesh.point(mesh.from_vertex_handle(hfTemp));
            Traits::Point toP = mesh.point(mesh.to_vertex_handle(hfTemp));
            if((fromP[2]>hightP[2]&&toP[2]<hightP[2]) || (fromP[2]<hightP[2]&&toP[2]>hightP[2]))
            {
                validHfV.push_back(hfTemp);
            }
        }
        if(validHfV.size() != 2)
            continue;
        std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> oneEqualLine0To1Dir; //OpenMesh::FaceHandle 边界边时为无效面片
        bool isBackToOriginal = dirSearchEqualLineFun(faceHandleSeed,validHfV,oneEqualLine0To1Dir); //0-->1的方向，从0做起点的等高线
        std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> opposite0To1OneEqualLine;
        if(!isBackToOriginal) //没有回到起点，那么意味着遇到了边界边停下来了，那么需要从最初起点再反向寻找一次反向的等高线，并将正向和反向的拼接起来。
        {
            std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> opposite1To0DirOneEqualLine;
            std::vector<OpenMesh::HalfedgeHandle> validHfVOpposite;
            validHfVOpposite.push_back(validHfV[1]);
            validHfVOpposite.push_back(validHfV[0]);
            dirSearchEqualLineFun(faceHandleSeed,validHfVOpposite,opposite1To0DirOneEqualLine); //1--》0的方向，从1 做起点的等高线。
            for(int t=opposite1To0DirOneEqualLine.size()-1; t>=0;t-- )
            {
                auto ele = opposite1To0DirOneEqualLine[t];
                if(t>=2)
                {
                    auto preEle = opposite1To0DirOneEqualLine[t-1];
                    opposite0To1OneEqualLine.emplace_back(ele.first,preEle.second); //纠正为 oneEqualLine0To1Dir 一致的方向规则，并为了与 oneEqualLine0To1Dir 进行拼接需要if(t>=2)
                }
            }
        }
        //拼接两个反向的line
        std::copy(oneEqualLine0To1Dir.begin(),oneEqualLine0To1Dir.end(),std::back_inserter(opposite0To1OneEqualLine));
        someEqualLine.push_back(std::move(opposite0To1OneEqualLine));


    }
    //开始做首尾拼接，不能形成那种靠太近，拓扑不关联但又重合,这种极端情况暂时不考虑

    //插值处理
    //std::vector<std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> > someEqualLineInterpolateOut;
    for(int t=0;t<someEqualLine.size();t++) //做插值处理
    {
        auto& path = someEqualLine[t];
        std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> pathNew;
        std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> pathNewTemp;
        std::vector<std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>>> pathInterpolateTipVTempT;
        for(int i = 0;i<(path.size()-1);i++)
        {
            auto& eleCur = path[i];
            auto& eleNext = path[i+1];
            QVector3D curP{eleCur.first[0],eleCur.first[1],eleCur.first[2]};
            QVector3D nextP{eleNext.first[0],eleNext.first[1],eleNext.first[2]};
            std::vector<QVector3D> linePointVec;
            float disTemp = Math3DHelper::distance(curP,nextP);
            if(disTemp >2.f)
            {
                disTemp = disTemp;
            }
            //Math3DHelper::getLinePointNoWithStartEndP(curP, nextP,paintLineIntervalDis,linePointVec);
            Math3DHelper::getLinePointNoWithStartEndP(curP, nextP,0.1,linePointVec);
            pathNew.push_back(eleCur);
           // pathNewTemp.push_back(eleCur);
            //someLineTipV.emplace_back(std::get<0>(eleCur),std::get<2>(eleCur));
            for(auto& interpolateP:linePointVec)
            {
                Traits::Point pTemp(interpolateP[0],interpolateP[1],interpolateP[2]);
                pathNew.emplace_back(pTemp,eleCur.second);
                //someLineTipV.emplace_back(std::get<0>(eleCur),interpolateP);
            }
            if(i==(path.size()-1-1))
            {
                pathNew.push_back(eleNext);
               // pathNewTemp.push_back(eleNext);
               // someLineTipV.emplace_back(std::get<0>(eleNext),std::get<2>(eleNext));
            }
        }
        someEqualLineInterpolateOut.push_back(pathNew);
        //pathInterpolateTipVTemp.push_back(pathNewTemp);
        pathInterpolateTipVTempT.push_back(pathNew);
        std::vector<QVector3D> pointVecTempT;
        for(auto& path:pathInterpolateTipVTempT)
        {
            for(auto& ele:path)
            {
                QVector3D p = {ele.first[0],ele.first[1],ele.first[2]};
                pointVecTempT.push_back(p);
            }
        }
#ifdef MESH_LOG
        QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\equalLineNoInterpolateOnePeth_"+QString::number(t)+".obj";
        MeshCommonArg::writePoints( pointVecTempT,pathTemp.toStdString());
#endif

    }

   // float
    return true;
}
bool TreeSupportLib::caculateLineAddSupport(bool isPreview,MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,std::vector<std::pair<int,QVector3D>> someLineTipVNew,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/3;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3; //要兼顾最低点加强区域，悬垂面，最低面区域的采样间距，做到统一的采样间距，且比各种类型的锚点间距要小。
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);

    std::set<int> paintLinetipFaceIdSetIn;

    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;
    std::vector<SupportTip> supportTipVFilter;
    std::set<int> tipIdSet;
    getCurrentTipSet(tipIdSet);
    std::map<int,SupportTip> idToSupportTipMapTemp;
    std::map<int,int> supoortTipIdToNewFaceIndexMap;
    generateSupportTipFromTree(idToSupportTipMapTemp);

    paintLineIntervalDis = 0.1f;
#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculatePaintLineNewTip(mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipVNew,paintLinetipFaceIdSetIn,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#else
    modelPtr->caculatePaintLineNewTip(mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipVNew,paintLinetipFaceIdSetIn,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#endif
    //updateTreeSupportTipFaceIndex(supoortTipIdToNewFaceIndexMap);
    updateTreeSupportTipFaceId();//更新之前的 tree中的 supportTip.faceid
    //drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);
    initHelper();

    end_timer("executeAutoAddSupport addNewTips ===");

    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityListFilterImf;

    std::vector<TreeMy*> treeVec;
    std::vector<QVector3D> treeLinePoint;

    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
#pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipVFilter.size();i++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }

        SupportTip& supportTip = supportTipVFilter[i]; // supportTip 是全局资源，注意并发的锁机制，和不小心的修改
        if(supportTip.tipId == 7 || supportTip.tipId == 9 ||supportTip.tipId == 11||supportTip.tipId == 13
            )
        {
            //supportTip.tipId = supportTip.tipId ;
        }

        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域

        TreeMy* tree;
        bool updateStategy = createTreeStrategyUpdate(isPreview,mesh,type, supportTip,treeEntityListFilter,treeEntityListFilterImf,treeVec,tree,isNeedDraw);
      }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);
    end_timer("executeAutoAddSupport create tree ===");

    if(!isPreview) //这会造成预览和实际生成的支撑的插入深度不一致，出现轻微偏差，后续再优化。
        modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipVFilter);
    /*
    for(auto& treeTemp:treeVec) //设置 tree的插入深度， 单根加强支撑并没有去计算插入深度，而是使用TreeMy 中默认的插入深度 0.2
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTemp->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTemp->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTemp->supportId].second;
        }
    }
    */

    if(TreeSupportConfigHelper::treeSupportGlobalConfig.isSingleTreeNeedMerge )
    {
        //预览引起崩溃
        mergeTreeFast(treeVec,isPreview); //归并支撑的预览模式暂时没写，需求上也是先关闭这种归并功能
    }

    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);
    processManeger.isNeedInterupWithSave();

    end_timer("executeAutoAddSupport merge tree ===");

    std::vector<TreeMy*> treeNeedConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            treeNeedConnectVec.push_back(tree);
        }
    }
    std::map<int,CrossBarMy*> idToCrossBarMap;
    if(crossBarEnable ) //加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        //预览引起崩溃
        connectTree(treeNeedConnectVec,idToCrossBarMap,isPreview); //这种connnet 只会对划线生成的支撑进行connect,没有与周围的支撑进行connect,相当于自动支撑中的追加支撑，这样处理可以简单些不至于影响先前的数据，否则预览模式处理起来会很复杂。
    }
    std::vector<TreeMy*> reinforceTreeV;
    if(isReinforceSingleTreeEnable ) //预览单独引起崩溃
    {
        bool reinforceSuc = reinforceSingleTree(mesh,treeNeedConnectVec,idToCrossBarMap,reinforceTreeV,isPreview);
        if(reinforceSuc)
        {
            std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
            //std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );
        }
    }

    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);
        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeTriImf));

    }
#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_partArea.obj");
#endif

    //connect， reinforce 里面有退出中断机制，后续的底阀生成因为不到一秒就不加入这种机制
    drawHelper.drawConnectBranch(idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
    if(!isPreview)
    {
        for(auto& ele:idToCrossBarMap)
        {
            m_idToCrossBarMap[ele.first] = ele.second;
        }
    }
    end_timer("executeAutoAddSupport connect tree ===");
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList_partArea.obj");
#endif

    if(!isPreview) //预览模式下底阀不用去实时调整，否则和原有的底阀会显示上冲撞
    {
        m_treeConnectVec.clear();
        m_reinforceTreeV.clear(); //手动支撑中删除支撑需要动态更新支撑点的删除，这样在追加支撑时删除的支撑点才不会影响到新支撑的插入位置。
        for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
        {
            TreeMy* tree = ele.second;
            if(tree ==NULL) continue;
            if(!tree->isReinForceSingleTree && ( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo) ) )//归并的支撑或者未做归并的独立支撑
            {
                m_treeConnectVec.push_back(tree);
            }
            if(tree->isReinForceSingleTree)
            {
                m_reinforceTreeV.push_back(tree);
            }
        }
        //std::copy(treeNeedConnectVec.begin(),treeNeedConnectVec.end(), std::back_inserter(m_treeConnectVec) );//不需要再拷贝一份，因为是全局编辑计算得到的  m_treeConnectVec
        if(curConfig.configOld.supportParaBase.enabled){
            ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
            vector<QVector3D> bottomPoints;
            for(auto& tree:m_treeConnectVec)
            {
                Traits::Point bot;

                bool isMainTree = false;
                if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
                {
                    isMainTree = true;
                }
                if(tree->isGroundTree && isMainTree)
                {
                    bot = tree->bottomPointVec[0]->point;
                    bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
                }
            }
            for(auto& tree:m_reinforceTreeV)
            {
                 Traits::Point  bot = tree->bottomPointVec[0]->point;
                 bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }

            supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
            baseTriGeoImf = baseTriGeo;
        }
        end_timer("executeAutoAddSupport generateSupportBase ===");
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeoImf;
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
    }
    if(isPreview)
    {
        //释放内存，tree，cross
        for(auto& ele:idToCrossBarMap)
        {
            delete ele.second;
        }
        for(auto& tree:treeVec)
        {
            if(tree!=NULL){
                deleteOnePreviewTempTree(tree);
            }
        }

    }


    return true;
}
bool TreeSupportLib::executeEqualLineAddSupport(bool isPreview, MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,QVector3D maxVectangleP,QVector3D minVectangleP,QVector3D hightP,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{

    paintLineIntervalDis = 2.f;
    start_timer();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/3;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3; //要兼顾最低点加强区域，悬垂面，最低面区域的采样间距，做到统一的采样间距，且比各种类型的锚点间距要小。
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);
    paintLineIntervalDis = curConfig.configOld.supportParaBar.anchorDistance;
    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f;//2.0f;// 0.5f;

    std::vector<std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> > someEqualLineInterpolate;

    bool caculRes = caculateEqualHightLine(mesh,type, maxVectangleP, minVectangleP,hightP,someEqualLineInterpolate);

    /////让输入的轨迹点均匀化
    std::vector<std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>>> someLineVNew;
    for(auto& oneLine:someEqualLineInterpolate)
    {
        float rSq = paintLineIntervalDis*paintLineIntervalDis;
        KdTree kdtree;
        KdTree::PointCloud pointCloud;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector kdCenterP;
        std::vector<bool> visitFlagV;
        std::vector<bool> selectFlagV;
        visitFlagV.resize(oneLine.size(),false);
        std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> oneLineNew;
        for(auto& ele:oneLine)
        {
            KdTree::Point kdp;
            kdp.x = ele.first[0];
            kdp.y = ele.first[1];
            kdp.z = ele.first[2];
            pointCloud.pts.push_back(std::move(kdp));
        }

        kdtree.buildIndex(pointCloud);
        for(int t=0;t<(pointCloud.pts.size());t++)
        {
            if(visitFlagV[t])
                continue;
            oneLineNew.push_back(oneLine[t]);
            Vector centerPTemp;
            centerPTemp[0] =pointCloud.pts[t].x;
            centerPTemp[1] = pointCloud.pts[t].y;
            centerPTemp[2] = pointCloud.pts[t].z;
            kdtree.radiusSearch(centerPTemp,rSq,indexDistances);
            if(indexDistances.size()>0)
            {
                for(auto& roundEle:indexDistances)
                {
                    visitFlagV[roundEle.first] = true;
                }
            }
        }
        someLineVNew.push_back(std::move(oneLineNew));
    }
     std::vector<std::pair<int,QVector3D>> someLineTipV;
    for(auto& oneLine:someLineVNew)
    {
        for(auto& ele:oneLine)
        {
            QVector3D tempP(ele.first[0],ele.first[1],ele.first[2]);
            someLineTipV.emplace_back(ele.second.idx(),tempP);
        }
    }

    bool res = caculateLineAddSupport(isPreview,mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipV,entityList,supportImfOut,isNeedDraw);
    return true;
}
bool TreeSupportLib::executePaintLineAddSupport(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{

    paintLineIntervalDis = 2.f;
    start_timer();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/3;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3; //要兼顾最低点加强区域，悬垂面，最低面区域的采样间距，做到统一的采样间距，且比各种类型的锚点间距要小。
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);
    paintLineIntervalDis = curConfig.configOld.supportParaBar.anchorDistance;
    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f;//2.0f;// 0.5f;

    std::vector<std::vector<std::pair<int,QVector3D>>> pathOnModelV;
    std::vector<std::pair<int,QVector3D>> someLineTipV;
    for(int t=0;t<drawPathV.size();t++)
    {
        auto& path = drawPathV[t];
        std::vector<std::pair<int,QVector3D>> pathInterval;
        for(int i=0;i<(path.size()-1);i++)
        {
            QVector3D curP = path[i];
            QVector3D nextP = path[i+1];
            std::vector<std::pair<int,QVector3D>> midPV;
            getDrawPathMidP(mesh,0,rayDir,curP,nextP,midPV);
            //pathInterval.push_back(curP);
            std::copy(midPV.begin(),midPV.end(),std::back_inserter(pathInterval));
            std::copy(midPV.begin(),midPV.end(),std::back_inserter(someLineTipV));
            //pathInterval.push_back(curP);
        }
        if(pathInterval.size()>2)
            pathOnModelV.push_back(pathInterval);
    }

    std::vector<QVector3D> pointVecTemp;
    for(auto& ele:someLineTipV)
    {
        pointVecTemp.push_back(ele.second);
    }
#ifdef MESH_LOG
    MeshCommonArg::writePoints( pointVecTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLineNoInterpolate.obj");
#endif



    /////让输入的轨迹点均匀化
    std::set<OpenMesh::FaceHandle> seedFaceSet;
    std::set<OpenMesh::FaceHandle> visiteFaceSet;
    float rSq = paintLineIntervalDis*paintLineIntervalDis;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    Vector kdCenterP;
    std::vector<bool> visitFlagV;
    std::vector<bool> selectFlagV;
    visitFlagV.resize(someLineTipV.size(),false);
    std::vector<std::pair<int,QVector3D>> someLineTipVNew;
    for(auto& ele:someLineTipV)
    {
        KdTree::Point kdp;
        kdp.x = ele.second[0];
        kdp.y = ele.second[1];
        kdp.z = ele.second[2];
        pointCloud.pts.push_back(std::move(kdp));
    }

    kdtree.buildIndex(pointCloud);
    for(int t=0;t<(pointCloud.pts.size());t++)
    {
        if(visitFlagV[t])
            continue;
        someLineTipVNew.push_back(someLineTipV[t]);
        Vector centerPTemp;
        centerPTemp[0] =pointCloud.pts[t].x;
        centerPTemp[1] = pointCloud.pts[t].y;
        centerPTemp[2] = pointCloud.pts[t].z;
        kdtree.radiusSearch(centerPTemp,rSq,indexDistances);
        if(indexDistances.size()>0)
        {
            for(auto& roundEle:indexDistances)
            {
                visitFlagV[roundEle.first] = true;
            }
        }
    }
    //someLineTipV = someLineTipVNew;

    bool res = caculateLineAddSupport(false,mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipVNew,entityList,supportImfOut,isNeedDraw);

    /*
    std::set<int> paintLinetipFaceIdSetIn;

    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;
    std::vector<SupportTip> supportTipVFilter;
    std::set<int> tipIdSet;
    getCurrentTipSet(tipIdSet);
    std::map<int,SupportTip> idToSupportTipMapTemp;
    std::map<int,int> supoortTipIdToNewFaceIndexMap;
    generateSupportTipFromTree(idToSupportTipMapTemp);

    paintLineIntervalDis = 0.1f;
#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculatePaintLineNewTip(mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipVNew,paintLinetipFaceIdSetIn,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#else
    modelPtr->caculatePaintLineNewTip(mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipVNew,paintLinetipFaceIdSetIn,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#endif
    //updateTreeSupportTipFaceIndex(supoortTipIdToNewFaceIndexMap);
    updateTreeSupportTipFaceId();//更新之前的 tree中的 supportTip.faceid
    //drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);
    initHelper();

    end_timer("executeAutoAddSupport addNewTips ===");

    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityListFilterImf;

    std::vector<TreeMy*> treeVec;
    std::vector<QVector3D> treeLinePoint;

    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
#pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipVFilter.size();i++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }

        SupportTip& supportTip = supportTipVFilter[i]; // supportTip 是全局资源，注意并发的锁机制，和不小心的修改
        if(supportTip.tipId == 7 || supportTip.tipId == 9 ||supportTip.tipId == 11||supportTip.tipId == 13
            )
        {
            //supportTip.tipId = supportTip.tipId ;
        }

        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域

        TreeMy* tree;
        //if(i==1) continue;
        {
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeTriImf;

            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;
            int res = -1;
             res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
            {
                if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
                {
                    isAdaptivePara = false;
                    scale = 1.f;
                    upLinkScale = 1.f;
                    isDecreaseAntiCollision = true;
                    res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

                }
            }
            if(res == CREATETREE_SUC)
            {
                tree->isValid = true;
                tree->supportTip = supportTip;
                tree->supportId = supportTip.tipId;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                //treeVec.push_back(tree);

                DrawTreePara para;
                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                Traits::Point newBottomPt;
                bool checkRes = false;
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
                if( !checkRes)
                {
                    if(!isShortFilter(tree))
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeVec.push_back(tree);
                        }
                    }
                    else
                    {
                        deleteSingleTree(tree);
                    }
                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        if(!isShortFilter(tree))
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeVec.push_back(tree);
                            }
                        }
                        else
                        {
                            deleteSingleTree(tree);
                        }

                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool adjustRes = adjustTrunck(mesh,tree,para);
                            if(adjustRes)
                            {

                                if(!isShortFilter(tree))
                                {
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                        treeVec.push_back(tree);
                                    }
                                }
                                else
                                {
                                    deleteSingleTree(tree);
                                }
                            }
                            else
                            {
                                tree->isValid = false;

                                drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                                //drawHelper.drawTreeLine(tree, treeLinePoint);
                                #pragma omp critical(noConcurrentArea)
                                {
                                    treeEntityListFilter.push_back(std::move(supportTreeTri));
                                    treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                                }

                            }

                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                            //drawHelper.drawTreeLine(tree, treeLinePoint);
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                                treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                            }

                        }
                    }
                }
            }
            else
            {
                bool isAdaptivePara = false;
                float scale = 1.f;
                float upLinkScale = 1.f;
                // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            }

        }
    }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);
    end_timer("executeAutoAddSupport create tree ===");


    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipVFilter);

    mergeTreeFast(treeVec);

    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);
    processManeger.isNeedInterupWithSave();

    end_timer("executeAutoAddSupport merge tree ===");

    std::vector<TreeMy*> treeNeedConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            treeNeedConnectVec.push_back(tree);
        }
    }
    std::map<int,CrossBarMy*> idToCrossBarMap;
    if(crossBarEnable) //加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(treeNeedConnectVec,idToCrossBarMap);
    }
    std::vector<TreeMy*> reinforceTreeV;
    if(isReinforceSingleTreeEnable)
    {
        bool reinforceSuc = reinforceSingleTree(mesh,treeNeedConnectVec,idToCrossBarMap,reinforceTreeV);
        if(reinforceSuc)
        {
            std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
            //std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );
        }
    }

    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);
        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeTriImf));

    }
#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_partArea.obj");
#endif

    //connect， reinforce 里面有退出中断机制，后续的底阀生成因为不到一秒就不加入这种机制
    drawHelper.drawConnectBranch(idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
    for(auto& ele:idToCrossBarMap)
    {
        m_idToCrossBarMap[ele.first] = ele.second;
    }
    end_timer("executeAutoAddSupport connect tree ===");
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList_partArea.obj");
#endif

    m_treeConnectVec.clear();
    m_reinforceTreeV.clear(); //手动支撑中删除支撑需要动态更新支撑点的删除，这样在追加支撑时删除的支撑点才不会影响到新支撑的插入位置。
    for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
    {
        TreeMy* tree = ele.second;
        if(tree ==NULL) continue;
        if(!tree->isReinForceSingleTree && ( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo) ) )//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
        if(tree->isReinForceSingleTree)
        {
            m_reinforceTreeV.push_back(tree);
        }
    }
    //std::copy(treeNeedConnectVec.begin(),treeNeedConnectVec.end(), std::back_inserter(m_treeConnectVec) );//不需要再拷贝一份，因为是全局编辑计算得到的  m_treeConnectVec
    if(curConfig.configOld.supportParaBase.enabled){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;

            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV)
        {
             Traits::Point  bot = tree->bottomPointVec[0]->point;
             bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
    }
    end_timer("executeAutoAddSupport generateSupportBase ===");
    m_preBaseGeo = m_curBaseGeo;
    m_curBaseGeo = baseTriGeoImf;
    m_baseConfigIdPre = m_baseConfigId;
    m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();

    */
    return true;
}
bool TreeSupportLib::executePaintLineAddSupportOld(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,std::vector<std::vector<std::tuple<int,PAINT_PATH_POINT_TYPE,QVector3D>>>& pathTipVIn,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{

    paintLineIntervalDis = 2.f;
    start_timer();
    std::vector<std::vector<std::tuple<int, PAINT_PATH_POINT_TYPE, QVector3D>>> pathTipV = pathTipVIn;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/3;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3; //要兼顾最低点加强区域，悬垂面，最低面区域的采样间距，做到统一的采样间距，且比各种类型的锚点间距要小。
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);

    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f;//2.0f;// 0.5f;

    for(int t=0;t<pathTipV.size();t++)
    {
        auto& path = pathTipV[t];
        for(int i = 0;i<path.size();i++)
        {
            auto& ele = path[i];
            int faceIndex = std::get<0>(ele);
            QVector3D p = std::get<2>(ele);
           // qDebug()<<"pathIndex=="<<t<<" pointIndex "<<i<<": "<< "faceIndex=="<<faceIndex<<" type: "<<std::get<1>(ele) <<" xyz: "<<p[0]<<" "<<p[1] <<" "<<p[2];
        }
    }

    //剔除客户端传入的落在faceindex 上的点，但这个点的faceindex在支撑库中又因为是不合法的面片而没有加入到mesh中，不剔除这类点会因为崩溃
    std::vector<std::vector<std::tuple<int, PAINT_PATH_POINT_TYPE, QVector3D>>> pathTipVNew;
    for(auto& path:pathTipV)
    {
        std::vector<std::tuple<int, PAINT_PATH_POINT_TYPE, QVector3D>> newPath;
        for(int i = 0;i<path.size();i++)
        {
            auto& ele = path[i];
            int faceIndex = std::get<0>(ele);
            MapVec& mapVecObj = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH];
            if(mapVecObj.find(faceIndex) == mapVecObj.end())
            {
                //需要裂开
                if(newPath.size()>1)
                {
                    pathTipVNew.push_back(newPath);
                    newPath.clear();
                }
            }
            else
            {
                newPath.push_back(ele);
            }
        }
        if(newPath.size()>1) //最后那条裂开的path
        {
            pathTipVNew.push_back(newPath);
            newPath.clear();
        }
        else
        {
             newPath.clear();
        }
    }
    pathTipV = pathTipVNew;

    bool isUnnormalAssert = true;
    bool isSplitPathAssert = true;
    // 从输入的path 计算得到每个面片上的点
    std::vector<std::vector<std::tuple<int,bool,QVector3D>>> pathInterpolateTipV;
    std::vector<std::vector<std::tuple<int,bool,QVector3D>>> pathInterpolateTipVTemp;
    std::vector<std::pair<int,QVector3D>> someLineTipV;
    std::set<int> paintLinetipFaceIdSetIn;
    {

        for(auto& path:pathTipV)
        {
            for(int i = 0;i<path.size();i++)
            {
                auto& ele = path[i];
                int faceIndex = std::get<0>(ele);
                int faceId = modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][faceIndex];
                std::get<0>(ele) = faceId;
            }
        }
        if(false)
        {
            //调整输入的顶点与边上的点的数值，使得做到零误差
            for (auto& path : pathTipV) //修正path中的 顶点类型的点所在的faceindex
            {
                //continue; //关闭调整边上的点
                for (int i = 0; i < path.size(); i++)
                {
                    auto& ele = path[i];
                    if (std::get<1>(ele) == ON_VERT)
                    {
                        QVector3D curPQ = std::get<2>(ele);
                        Traits::Point curVertP{ curPQ[0],curPQ[1],curPQ[2] };
                        int curFaceId = std::get<0>(ele);
                        OpenMesh::FaceHandle curFaceHandle(curFaceId);
                        for (const auto& vertTemp : mesh.fv_range(curFaceHandle))
                        {
                            Traits::Point vertPTemp = mesh.point(vertTemp);
                            float disTemp = Math3DHelper::distance(vertPTemp, curVertP);
                            if (disTemp < 1e-3)
                            {
                                std::get<2>(ele) = { vertPTemp[0],vertPTemp[1], vertPTemp[2]};
                                break;
                            }
                        }
                    }
                    else if (std::get<1>(ele) == ON_EDGE)
                    {
                        int faceId = std::get<0>(ele);
                        OpenMesh::FaceHandle facehandle(faceId);
                        QVector3D curPQ = std::get<2>(ele);
                        Traits::Point curVertP{curPQ[0],curPQ[1],curPQ[2]};
                        bool isPOnHf = false;
                        for (const auto& hfTemp : mesh.fh_range(facehandle))
                        {
                            Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                            Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                            bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP, endP, curVertP);
                            if (isOnLine) //下一个点确实在 面片facehandleNex 的边上
                            {
                                isPOnHf = true;
                                float dis1 = Math3DHelper::distance(curVertP,startP);
                                float dis2 = Math3DHelper::distance(curVertP,endP);
                                float disLine = Math3DHelper::distance(endP,startP);
                                Traits::Point dirTemp = endP - startP;
                                dirTemp = dirTemp.normalized();
                                if(dis1 > dis2) //更远离 startP
                                {
                                    if(dis1>disLine)
                                        dis1 = disLine;
                                    Traits::Point adjustP = startP + dirTemp*dis1;
                                    std::get<2>(ele) = {adjustP[0],adjustP[1],adjustP[2]};
                                }
                                else //更远离 endP
                                {
                                    if(dis2>disLine)
                                        dis2 = disLine;
                                    Traits::Point adjustP = endP - dirTemp*dis2;
                                    std::get<2>(ele) = {adjustP[0],adjustP[1],adjustP[2]};
                                }
                                break;
                            }
                        }
                        if(!isPOnHf)
                        {
    #ifdef MESH_LOG
                std::vector<QVector3D> pointVecTemp;
                QVector3D pTemp = std::get<2>(ele);
                pointVecTemp.push_back(std::get<2>(ele));
                QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointNotOnVertPoint_0_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
                MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
                std::set<OpenMesh::FaceHandle> faceHandleVec;
                int faceId = std::get<0>(ele);
                faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
                 MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointNotOnVertFaceId_0_.obj");
    #endif
                                assert(false);
                                return false;
                        }
                    }
                }
            }

        }


        //test
        for(auto& path:pathTipV) //修正path中的 顶点类型的点所在的faceindex
        {
            for(int i = 0;i<path.size();i++)
            {
                auto& ele = path[i];
                if(std::get<1>(ele) == ON_VERT)
                {
                    QVector3D curPQ = std::get<2>(ele);
                    Traits::Point curVertP{curPQ[0],curPQ[1],curPQ[2]};
                    int curFaceId = std::get<0>(ele);
                    OpenMesh::FaceHandle curFaceHandle(curFaceId);
                    bool isFindVert = false;
                    for(const auto& vertTemp:mesh.fv_range(curFaceHandle))
                    {
                        Traits::Point vertPTemp = mesh.point(vertTemp);
                        float disTemp = Math3DHelper::distance(vertPTemp,curVertP);
                        if(disTemp < 1e-6)
                        {
                            isFindVert = true;
                            break;
                        }
                    }
                    if (!isFindVert)
                    {
#ifdef MESH_LOG
                        std::vector<QVector3D> pointVecTemp;
                        QVector3D pTemp = std::get<2>(ele);
                        pointVecTemp.push_back(std::get<2>(ele));
                        QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointNotOnVertPoint_1_" + QString::number(pTemp[0]) + "_" + QString::number(pTemp[1]) + "_" + QString::number(pTemp[2]) + ".obj";
                        MeshCommonArg::writePoints(pointVecTemp, pathTemp.toStdString());
                        std::set<OpenMesh::FaceHandle> faceHandleVec;
                        int faceId = std::get<0>(ele);
                        faceHandleVec.insert(OpenMesh::FaceHandle(std::get<0>(ele)));
                        MeshCommonArg::writeOutFaceSet(mesh, faceHandleVec, "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointNotOnVertFaceId_1_.obj");
#endif
                        if (isUnnormalAssert)
                        {
                            assert(false);
                            return false;
                        }
                    }
                }
            }
        }


        for(auto& path:pathTipV) //修正path中的 顶点类型的点所在的faceindex
        {
            for(int i = 0;i<path.size();i++)
            {
                auto& ele = path[i];
                if(std::get<1>(ele) == ON_VERT)
                {
                    if(i<(path.size()-1)) //得到下一个点。
                    {
                        auto& ele2 = path[i+1];
                        QVector3D curPQ = std::get<2>(ele);
                        Traits::Point curVertP{curPQ[0],curPQ[1],curPQ[2]};
                        QVector3D nextPQ = std::get<2>(ele);
                        Traits::Point nextVertP{nextPQ[0],nextPQ[1],nextPQ[2]};
                        if(std::get<1>(ele2) == ON_VERT)//前后两个点都是 顶点性质
                        {
                            int curFaceId = std::get<0>(ele);
                            OpenMesh::FaceHandle curFaceHandle(curFaceId);
                            bool isFindRightFaceId = false;
                            for(const auto& vertTemp:mesh.fv_range(curFaceHandle))
                            {
                                Traits::Point vertPTemp = mesh.point(vertTemp);
                                float disTemp = Math3DHelper::distance(vertPTemp,curVertP);
                                if(disTemp < 1e-6) //当前面片curFaceHandle 包含到了 当前这个 轨迹点
                                {
                                    for(const auto& faceTemp:mesh.vf_range(vertTemp)) //找到当前点周围面片中包含下一个轨迹点的面片，找到了则  isFindRightFaceId = true;同时修正当前点所在的面片faceindex
                                    {
                                        for(const auto& vertTemp2:mesh.fv_range(faceTemp))
                                        {
                                            Traits::Point vertPTemp2 = mesh.point(vertTemp2);
                                            float disTemp2 = Math3DHelper::distance(vertPTemp2,nextVertP);
                                            if(disTemp2 < 1e-6)
                                            {
                                                //找到了纠正 curP 的faceId 的面片
                                                std::get<0>(ele) = faceTemp.idx();
                                                std::get<1>(ele) = ON_EDGE;
                                                isFindRightFaceId = true;
                                            }
                                        }
                                        if(isFindRightFaceId)
                                        {
                                            break;
                                        }
                                    }
                                    if(isFindRightFaceId)
                                    {
                                        break;
                                    }
                                }
                                if(isFindRightFaceId)
                                {
                                    break;
                                }
                            }
                            if(!isFindRightFaceId)//当前面片curFaceHandle 没有包含到 当前这个 轨迹点，则说明这个输入的面片与实际点所在位置不匹配，是异常
                            {
#ifdef MESH_LOG
            std::vector<QVector3D> pointVecTemp;
            QVector3D pTemp = std::get<2>(ele);
            pointVecTemp.push_back(std::get<2>(ele));
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointVertVertNoOnSameLinePoint_2_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
            MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVec;
            int faceId = std::get<0>(ele);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
            MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointVertVertNoOnSameLineFaceId_2_.obj");
#endif
                                if(isUnnormalAssert)
                                {
                                    assert(false); // 前后两个点都属于顶点，但没法对当前点进行面片纠正，这是个数据输入异常
                                    return false;
                                }

                            }

                        }
                        else if(std::get<1>(ele2) == ON_EDGE) //下一个点是边上的性质，则让当前顶点性质的点所在的faceindex 与 下一个点的faceindex 相同
                        {
                            int faceIdNext = std::get<0>(ele2);
                            OpenMesh::FaceHandle facehandleNex(faceIdNext);
                            bool isNextPOnHf = false;
                            for(const auto& hfTemp:mesh.fh_range(facehandleNex))
                            {
                                Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                                Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                                bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP,endP,nextVertP);
                                if(isOnLine) //下一个点确实在 面片facehandleNex 的边上
                                {
                                    isNextPOnHf = true;
                                    bool isFindCurPoint = false;
                                    for(const auto& vertTemp3:mesh.fv_range(facehandleNex)) //判断下一个点所在面片 facehandleNex 是否包含当前点
                                    {
                                        Traits::Point vertPTemp3 = mesh.point(vertTemp3);
                                        float disTemp3 = Math3DHelper::distance(vertPTemp3,curVertP);
                                        if(disTemp3 < 1e-6)
                                        {
                                             isFindCurPoint= true;
                                             break;
                                        }
                                    }
                                    if(isFindCurPoint) //下一个点所在面片 facehandleNex 包含当前点
                                    {
                                    }
                                    else //下一个点所在面片 facehandleNex 没有包含当前点，则判断 facehandleNex 的反向面片是否包含 当前点
                                    {
                                        bool isFindCurPoint = false;
                                        OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hfTemp);
                                        OpenMesh::FaceHandle oppositeFacehandleNext = mesh.face_handle(oppositeHf);
                                        if(oppositeFacehandleNext.is_valid())
                                        {
                                            for(const auto& vertTemp3:mesh.fv_range(oppositeFacehandleNext)) //判断面片 oppositeFacehandleNext 是否包含当前点
                                            {
                                                Traits::Point vertPTemp3 = mesh.point(vertTemp3);
                                                float disTemp3 = Math3DHelper::distance(vertPTemp3,curVertP);
                                                if(disTemp3 < 1e-6)
                                                {
                                                     isFindCurPoint= true;
                                                     break;
                                                }
                                            }
                                        }
                                        if(isFindCurPoint) //facehandleNex 的反向面片包含当前点
                                        {
                                            std::get<0>(ele) = oppositeFacehandleNext.idx();
                                        }
                                        else
                                        {
#ifdef MESH_LOG
            std::vector<QVector3D> pointVecTemp;
            QVector3D pTemp = std::get<2>(ele);
            pointVecTemp.push_back(std::get<2>(ele));
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointVertEdgNoOnSameFacePoint_3_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
            MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVec;
            int faceId = std::get<0>(ele);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
            MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointVertEdgNoOnSameFaceFaceId_3_.obj");
#endif
                                            if(isUnnormalAssert)
                                            {
                                            assert(false);
                                            return false;
                                            }
                                        }
                                    }
                                }
                            }
                            if(!isNextPOnHf)
                            {
                                if (isUnnormalAssert)
                                {
#ifdef MESH_LOG
                                    std::vector<QVector3D> pointVecTempNext;
                                    QVector3D pTempNext = std::get<2>(ele2);
                                    pointVecTempNext.push_back(std::get<2>(ele2));
                                    QString pathTempNext = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_3_1_NextP_" + QString::number(pTempNext[0]) + "_" + QString::number(pTempNext[1]) + "_" + QString::number(pTempNext[2]) + ".obj";
                                    MeshCommonArg::writePoints(pointVecTempNext, pathTempNext.toStdString());
                                    std::set<OpenMesh::FaceHandle> faceHandleVecNext;
                                    int faceIdNext = std::get<0>(ele2);
                                    faceHandleVecNext.insert(OpenMesh::FaceHandle(std::get<0>(ele2)));
                                    MeshCommonArg::writeOutFaceSet(mesh, faceHandleVecNext, "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_3_1_NextP_.obj");
#endif
                                    assert(false);
                                    return false;
                                }
                            }
                            std::get<1>(ele) = ON_EDGE;
                        }
                        else //下一个顶点是面片内部的点
                        {
                            std::get<0>(ele) =  std::get<0>(ele2);
                            std::get<1>(ele) = ON_EDGE; //此处不能写成 INSIDE_FACE ，会导致后续的纠正逻辑出错，两个面片内部的前后点要么共同属于一个面片，若不在同一个面片则之间必定存在边上的轨迹点， 但边上的轨迹点允许连续出现，最终前后点属性对为 （边，边）（边，面） （面 ，面），（面，边）
                        }

                    }
                }
            }
        }

        //test
        for(int i=0;i<pathTipV.size();i++) //修正path中的点所在面片的faceindex,使得沿着path的前进方向计算轨迹点落在两个面片公共边上时的情景
        {
            auto& path = pathTipV[i];
            for(int i = 0;i<path.size();i++)
            {
                auto& ele = path[i];

                int faceCurId = std::get<0>(ele);
                OpenMesh::FaceHandle faceCur = mesh.face_handle(faceCurId);
                QVector3D curPq = std::get<2>(ele);
                Traits::Point curP(curPq[0],curPq[1],curPq[2]);
                bool isOnEdge = std::get<1>(ele);
                if(std::get<1>(ele)==ON_EDGE )
                {
                    OpenMesh::HalfedgeHandle hfOn;
                    std::vector<std::tuple<Traits::Point, Traits::Point,float>> fvVec2;
                    for(const auto& hfTemp:mesh.fh_range(faceCur))
                    {
                        Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                        Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                        //bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP,endP,curP); //面片顶点落在边上时会就成 ON_EDGE 执行到此处，此处要能处理得了这种情景
                        bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP, endP, curP); //面片顶点落在边上时会就成 ON_EDGE 执行到此处，此处要能处理得了这种情景
                        float areaTemp = Math3DHelper::calTriangleArea(startP,endP,curP);
                        fvVec2.emplace_back(startP, endP,areaTemp);
                        if(isOnLine)
                        {
                            hfOn = hfTemp;
                            break;
                        }
                    }
                    if (!hfOn.is_valid())
                    {
            #ifdef MESH_LOG
                        std::vector<QVector3D> pointVecTemp;
                        QVector3D pTemp = std::get<2>(ele);
                        pointVecTemp.push_back(std::get<2>(ele));
                        QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_4_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
                        MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
                        std::set<OpenMesh::FaceHandle> faceHandleVec;
                        int faceId = std::get<0>(ele);
                        faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
                        MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_4_.obj");
            #endif
                        if(isUnnormalAssert)
                        {
                        assert(false);
                        return false;
                        }
                    }
                }
                else if(std::get<1>(ele)==INSIDE_FACE )
                {
                    std::vector<Traits::Point> fvTemp;
                    for(const auto& vertTemp:mesh.fv_range(faceCur))
                    {
                        Traits::Point p = mesh.point(vertTemp);
                        fvTemp.push_back(p);
                    }
                    bool isOnTrangle = Math3DHelper::IsPointInTriangle(curP,fvTemp[0],fvTemp[1],fvTemp[2]);
                    if(!isOnTrangle) //当前点如果没有落在下一个点所在的面片内部，则异常
                    {
        #ifdef MESH_LOG
                        bool isOnTrangle = Math3DHelper::IsPointInTriangle(curP,fvTemp[0],fvTemp[1],fvTemp[2]);
                    std::vector<QVector3D> pointVecTemp;
                    QVector3D pTemp = std::get<2>(ele);
                    pointVecTemp.push_back(std::get<2>(ele));
                    QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_5_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
                    MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
                    std::set<OpenMesh::FaceHandle> faceHandleVec;
                    int faceId = std::get<0>(ele);
                    faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
                    MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_5_.obj");
        #endif
                    if(isUnnormalAssert)
                    {
                    assert(false);
                    return false;
                    }
                    }

                }


            }
        }

        //校验
        std::vector<std::vector<bool>> isNormalFlagVV;
        for(auto& path:pathTipV) //修正path中的边上的点和面内部的点 所在面片的faceindex,使得沿着path的前进方向计算轨迹点落在两个面片公共边上时的情景
        {
            std::vector<bool> isNormalFlagVTemp;
            isNormalFlagVTemp.resize(path.size(),true);
            for(int i = 0;i<path.size();i++)
            {
                auto& ele = path[i];
                int faceCurId = std::get<0>(ele);
                OpenMesh::FaceHandle faceCur(faceCurId);
                if(std::get<1>(ele)==ON_EDGE) //落在边上的点，这种点需要调整所在的面片，方便插值时提供插值点所在的面片信息
                {
                    if(i<(path.size()-1)) //得到下一个点。
                    {
                        auto& nextEle = path[i+1];
                        QVector3D curPq = std::get<2>(ele);
                        QVector3D nextPq = std::get<2>(nextEle);
                        Traits::Point curP(curPq[0],curPq[1],curPq[2]);
                        Traits::Point nextP(nextPq[0],nextPq[1],nextPq[2]);

                        OpenMesh::HalfedgeHandle hfOnCur;
                        std::vector<std::tuple<Traits::Point, Traits::Point,float>> fvVec2;
                        for(const auto& hfTemp:mesh.fh_range(faceCur))
                        {
                            Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                            Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                            bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP, endP, curP); //面片顶点落在边上时会就成 ON_EDGE 执行到此处，此处要能处理得了这种情景
                            if(isOnLine)
                            {
                                hfOnCur = hfTemp;
                                break;
                            }
                        }
                        if (!hfOnCur.is_valid())
                        {
#ifdef MESH_LOG
                            std::vector<QVector3D> pointVecTemp;
                            QVector3D pTemp = std::get<2>(ele);
                            pointVecTemp.push_back(std::get<2>(ele));
                            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_4_1_" + QString::number(pTemp[0]) + "_" + QString::number(pTemp[1]) + "_" + QString::number(pTemp[2]) + ".obj";
                            MeshCommonArg::writePoints(pointVecTemp, pathTemp.toStdString());
                            std::set<OpenMesh::FaceHandle> faceHandleVec;
                            int faceId = std::get<0>(ele);
                            faceHandleVec.insert(OpenMesh::FaceHandle(std::get<0>(ele)));
                            MeshCommonArg::writeOutFaceSet(mesh, faceHandleVec, "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_4_1_.obj");
#endif
                            if(isUnnormalAssert)
                            {
                            assert(false);
                            return false;
                            }
                        }
                        int faceNextId = std::get<0>(nextEle);
                        OpenMesh::FaceHandle faceNext(faceNextId);
                        OpenMesh::FaceHandle faceCurOpposite = mesh.face_handle(mesh.opposite_halfedge_handle(hfOnCur));
                        if(std::get<1>(nextEle)==INSIDE_FACE) //下一个点落在面片内部
                        {

                            if(faceCurOpposite != faceNext && faceCur != faceNext)
                            {
                                //异常地方
                                isNormalFlagVTemp[i] = false;
#ifdef MESH_LOG
            std::vector<QVector3D> pointVecTemp;
            QVector3D pTemp = std::get<2>(ele);
            pointVecTemp.push_back(std::get<2>(ele));
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_6_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
            MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVec;
            int faceId = std::get<0>(ele);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
            MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_6_.obj");

            std::vector<QVector3D> pointVecTempNext;
            QVector3D pTempNext = std::get<2>(nextEle);
            pointVecTempNext.push_back(std::get<2>(nextEle));
            QString pathTempNext = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_6_NextP_" + QString::number(pTempNext[0]) + "_" + QString::number(pTempNext[1]) + "_" + QString::number(pTempNext[2]) + ".obj";
            MeshCommonArg::writePoints(pointVecTempNext, pathTempNext.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVecNext;
            int faceIdNext = std::get<0>(nextEle);
            faceHandleVecNext.insert(OpenMesh::FaceHandle(std::get<0>(nextEle)));
            MeshCommonArg::writeOutFaceSet(mesh, faceHandleVecNext, "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_6_NextP_.obj");
#endif
                                if(isUnnormalAssert && isSplitPathAssert)
                                {
                                 assert(false);
                                continue;
                                }
                            }
                        }
                        else if(std::get<1>(nextEle)==ON_EDGE)
                        {
                            OpenMesh::HalfedgeHandle hfOnNext;
                            for(const auto& hfTemp:mesh.fh_range(faceNext))
                            {
                                Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                                Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                                bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP, endP, nextP); //面片顶点落在边上时会就成 ON_EDGE 执行到此处，此处要能处理得了这种情景
                                if(isOnLine)
                                {
                                    hfOnNext = hfTemp;
                                    break;
                                }
                            }
                            if (!hfOnNext.is_valid())
                            {
#ifdef MESH_LOG
                                std::vector<QVector3D> pointVecTemp;
                                QVector3D pTemp = std::get<2>(nextEle);
                                pointVecTemp.push_back(std::get<2>(nextEle));
                                QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_6_1_" + QString::number(pTemp[0]) + "_" + QString::number(pTemp[1]) + "_" + QString::number(pTemp[2]) + ".obj";
                                MeshCommonArg::writePoints(pointVecTemp, pathTemp.toStdString());
                                std::set<OpenMesh::FaceHandle> faceHandleVec;
                                int faceId = std::get<0>(nextEle);
                                faceHandleVec.insert(OpenMesh::FaceHandle(std::get<0>(nextEle)));
                                MeshCommonArg::writeOutFaceSet(mesh, faceHandleVec, "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_6_1_.obj");
#endif
                                if(isUnnormalAssert)
                                {
                                assert(false);
                                return false;
                                }
                            }
                            OpenMesh::FaceHandle faceCurOpposite = mesh.face_handle(mesh.opposite_halfedge_handle(hfOnCur));
                            OpenMesh::FaceHandle faceNextOpposite = mesh.face_handle(mesh.opposite_halfedge_handle(hfOnNext));
                            if((faceCur==faceNextOpposite && faceNextOpposite.is_valid()) || (faceCur==faceNext && faceNext.is_valid())
                                    || (faceCurOpposite==faceNextOpposite && faceNextOpposite.is_valid()) || (faceCurOpposite==faceNext && faceNext.is_valid()) )
                            {
                                //正常
                            }
                            else
                            {
                                //异常
                                isNormalFlagVTemp[i] = false;
#ifdef MESH_LOG
            std::vector<QVector3D> pointVecTemp;
            QVector3D pTemp = std::get<2>(ele);
            pointVecTemp.push_back(std::get<2>(ele));
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_7_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
            MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVec;
            int faceId = std::get<0>(ele);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
            MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_7_.obj");

            std::vector<QVector3D> pointVecTempNext;
            QVector3D pTempNext = std::get<2>(nextEle);
            pointVecTempNext.push_back(std::get<2>(nextEle));
            QString pathTempNext = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_7_NextP_" + QString::number(pTempNext[0]) + "_" + QString::number(pTempNext[1]) + "_" + QString::number(pTempNext[2]) + ".obj";
            MeshCommonArg::writePoints(pointVecTempNext, pathTempNext.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVecNext;
            int faceIdNext = std::get<0>(nextEle);
            faceHandleVecNext.insert(OpenMesh::FaceHandle(std::get<0>(nextEle)));
            MeshCommonArg::writeOutFaceSet(mesh, faceHandleVecNext, "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_7_NextP_.obj");
#endif
                                if(isUnnormalAssert && isSplitPathAssert)
                                {
                                 assert(false);
                                continue;
                                }
                            }
                        }
                    }
                }
                else if(std::get<1>(ele)==INSIDE_FACE)
                {


                    if(i<(path.size()-1)) //得到下一个点。
                    {
                        auto& nextEle = path[i+1];
                        QVector3D curPq = std::get<2>(ele);
                        QVector3D nextPq = std::get<2>(nextEle);
                        Traits::Point curP(curPq[0],curPq[1],curPq[2]);
                        Traits::Point nextP(nextPq[0],nextPq[1],nextPq[2]);
                        int faceNextId = std::get<0>(ele);
                        OpenMesh::FaceHandle faceNext(faceNextId);
                        if(std::get<1>(nextEle)==INSIDE_FACE) //下一个点落在面片内部
                        {
                            if(faceNext != faceCur)
                            {
                                //异常
                                isNormalFlagVTemp[i] = false;
#ifdef MESH_LOG
            std::vector<QVector3D> pointVecTemp;
            QVector3D pTemp = std::get<2>(ele);
            pointVecTemp.push_back(std::get<2>(ele));
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_8_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
            MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVec;
            int faceId = std::get<0>(ele);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
            MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_8_.obj");
#endif
                                if(isUnnormalAssert && isSplitPathAssert)
                                {
                                 assert(false);
                                continue;
                                }
                            }

                        }
                        else if(std::get<1>(nextEle)==ON_EDGE)
                        {
                            OpenMesh::HalfedgeHandle hfOnNext;
                            for(const auto& hfTemp:mesh.fh_range(faceNext))
                            {
                                Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                                Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                                bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP, endP, nextP); //面片顶点落在边上时会就成 ON_EDGE 执行到此处，此处要能处理得了这种情景
                                if(isOnLine)
                                {
                                    hfOnNext = hfTemp;
                                    break;
                                }
                            }
                            if (!hfOnNext.is_valid())
                            {
#ifdef MESH_LOG
                                std::vector<QVector3D> pointVecTemp;
                                QVector3D pTemp = std::get<2>(nextEle);
                                pointVecTemp.push_back(std::get<2>(nextEle));
                                QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_8_1_" + QString::number(pTemp[0]) + "_" + QString::number(pTemp[1]) + "_" + QString::number(pTemp[2]) + ".obj";
                                MeshCommonArg::writePoints(pointVecTemp, pathTemp.toStdString());
                                std::set<OpenMesh::FaceHandle> faceHandleVec;
                                int faceId = std::get<0>(nextEle);
                                faceHandleVec.insert(OpenMesh::FaceHandle(std::get<0>(nextEle)));
                                MeshCommonArg::writeOutFaceSet(mesh, faceHandleVec, "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_8_1_.obj");
#endif
                            }
                            OpenMesh::FaceHandle faceNextOpposite = mesh.face_handle(mesh.opposite_halfedge_handle(hfOnNext));
                            if( (faceCur==faceNext&&faceNext.is_valid() ) || (faceCur==faceNextOpposite&&faceNextOpposite.is_valid() ))
                            {
                                //正常
                            }
                            else
                            {
                                //异常
                                isNormalFlagVTemp[i] = false;
#ifdef MESH_LOG
            std::vector<QVector3D> pointVecTemp;
            QVector3D pTemp = std::get<2>(ele);
            pointVecTemp.push_back(std::get<2>(ele));
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_9_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
            MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVec;
            int faceId = std::get<0>(ele);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
            MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_9_.obj");
#endif
                                if(isUnnormalAssert && isSplitPathAssert)
                                {
                                assert(false);
                                continue;
                                }
                            }
                        }
                    }
                }
            }
            isNormalFlagVV.push_back(isNormalFlagVTemp);
        }
        //分裂成多条线,不采用直接返回false，而是裂开成多条线的原因是： 客户端输入的轨迹线中的faceindex在支撑库中有，但实际上轨迹线调整后的faceindex按照前进方向的规则调整时会可能经过 模型的破碎区域，如此支撑库内部难以判断是输入的点前后之间漏掉了边上的过度点，还是前后点之间出现破碎区域，所以保险的做法就是裂开成多条线。
        std::vector<std::vector<std::tuple<int, PAINT_PATH_POINT_TYPE, QVector3D>>> pathTipVNew2;
        for(int t=0;t<pathTipV.size();t++) //修正path中的边上的点和面内部的点 所在面片的faceindex,使得沿着path的前进方向计算轨迹点落在两个面片公共边上时的情景
        {
            auto& path = pathTipV[t];
            std::vector<std::tuple<int, PAINT_PATH_POINT_TYPE, QVector3D>> pathNew;
            for(int i = 0;i<path.size();i++)
            {
                if(isNormalFlagVV[t][i])
                {
                    pathNew.push_back(path[i]);
                }
                else
                {
                    pathNew.push_back(path[i]);
                    if(pathNew.size() > 1)
                    {
                        pathTipVNew2.push_back(pathNew);
                        pathNew.clear();
                    }
                    else
                    {
                        pathNew.clear();
                    }
                }
            }
            if(pathNew.size() > 1)
            {
                pathTipVNew2.push_back(pathNew);
                pathNew.clear();
            }
            pathNew.clear();
        }
        pathTipV = pathTipVNew2;

        for(auto& path:pathTipV) //修正path中的边上的点和面内部的点 所在面片的faceindex,使得沿着path的前进方向计算轨迹点落在两个面片公共边上时的情景
        {
            for(int i = 0;i<path.size();i++)
            {
                auto& ele = path[i];
                if(std::get<1>(ele)==ON_EDGE) //落在边上的点，这种点需要调整所在的面片，方便插值时提供插值点所在的面片信息
                {
                    if(i<(path.size()-1)) //得到下一个点。
                    {
                        auto& nextEle = path[i+1];
                        QVector3D curPq = std::get<2>(ele);
                        QVector3D nextPq = std::get<2>(nextEle);
                        Traits::Point curP(curPq[0],curPq[1],curPq[2]);
                        Traits::Point nextP(nextPq[0],nextPq[1],nextPq[2]);
                        if(std::get<1>(nextEle)==INSIDE_FACE) //下一个点落在面片内部
                        {
                            std::get<0>(ele) = std::get<0>(nextEle);

                        }
                        else if(std::get<1>(nextEle)==ON_EDGE) //
                        {
                            if(std::get<0>(ele) == std::get<0>(nextEle)) //两个边上的点落在同一个面片上
                            {
                                 //什么也不用做
                            }
                            else //两个相邻点，且关联的面片不同，先判断有没有公共边
                            {
                                int faceCurId = std::get<0>(ele);
                                int faceNextId = std::get<0>(nextEle);
                                OpenMesh::FaceHandle faceCur = mesh.face_handle(faceCurId);
                                OpenMesh::FaceHandle faceNext = mesh.face_handle(faceNextId);
                                bool isRange = false;
                                for(const auto& hfTemp:mesh.fh_range(faceCur))
                                {
                                    OpenMesh::FaceHandle faceRange = mesh.face_handle( mesh.opposite_halfedge_handle(hfTemp));
                                    if(faceRange == faceNext)
                                    {
                                        isRange = true;
                                        break;
                                    }
                                }
                                //得到当前点所在的边
                                OpenMesh::HalfedgeHandle hfOnCur;
                                int cnt = 0;
                                std::vector<std::pair<Traits::Point, Traits::Point>> fvVec;
                                for(const auto& hfTemp:mesh.fh_range(faceCur))
                                {
                                    Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                                    Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                                    fvVec.emplace_back(startP,endP);
                                    //bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP,endP,curP);
                                    bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP, endP, curP);
                                    if(isOnLine)
                                    {
                                        hfOnCur = hfTemp;
                                        break;
                                    }
                                }
                                if (!hfOnCur.is_valid())
                                {
                                    assert(false);
                                    return false;
                                }
                                OpenMesh::HalfedgeHandle hfOnNext;
                                std::vector<std::pair<Traits::Point, Traits::Point>> fvVec2;
                                for(const auto& hfTemp:mesh.fh_range(faceNext)) //得到下一个点所在的边
                                {
                                    Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfTemp));
                                    Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfTemp));
                                    fvVec2.emplace_back(startP, endP);
                                    //bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP,endP,nextP);
                                    bool isOnLine = Math3DHelper::pointOnLineWithBigError(startP, endP, nextP);
                                    if(isOnLine)
                                    {
                                        hfOnNext = hfTemp;
                                        break;
                                    }
                                }
                                if (!hfOnNext.is_valid())
                                {
#ifdef MESH_LOG
            std::vector<QVector3D> pointVecTemp;
            QVector3D pTemp = std::get<2>(nextEle);
            pointVecTemp.push_back(std::get<2>(nextEle));
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFacePoint_10_"+QString::number(pTemp[0])+"_"+QString::number(pTemp[1])+"_"+QString::number(pTemp[2])+".obj";
            MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());
            std::set<OpenMesh::FaceHandle> faceHandleVec;
            int faceId = std::get<0>(nextEle);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(nextEle) ) );
            MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLinePointOutSideFaceId_10_.obj");
#endif
                                    if(isUnnormalAssert)
                                    {
                                    assert(false);
                                    return false;
                                    }
                                }
                                if(isRange)//其中有两种情况
                                {
                                    OpenMesh::HalfedgeHandle hfOnNextOpposite = mesh.opposite_halfedge_handle(hfOnNext);
                                    OpenMesh::FaceHandle faceNextOpposite = mesh.face_handle(hfOnNextOpposite);
                                    if(!faceNextOpposite.is_valid())
                                    {
                                         std::get<0>(ele) = std::get<1>(ele); //cur，next 都在path倒退方向取面片id
                                    }
                                    else
                                    {
                                        if(faceNextOpposite==faceCur)
                                        {
                                            //正常的面片关联，不用修改  //cur，next 都在path前进方向取面片id
                                        }
                                        else
                                        {
                                            std::get<0>(ele) = std::get<1>(ele);//cur，next 都在path倒退方向取面片id
                                        }
                                    }
                                }
                                else
                                {
                                    OpenMesh::HalfedgeHandle hfOnCurOpposite = mesh.opposite_halfedge_handle(hfOnCur);
                                    OpenMesh::FaceHandle faceCurOpposite = mesh.face_handle(hfOnCurOpposite);
                                      if(!faceCurOpposite.is_valid())
                                      {
                                          //这种情况其实是传入的一条轨迹线经过了破洞，按理破洞位置需要客户端将一条path 断裂成两条传入进来
                                          //??????????此处需要特殊处理，或者与客户端约定规则，轨迹线不能经历破碎位置
                                      }
                                      else
                                      {
                                          std::get<0>(ele) = faceCurOpposite.idx();
                                      }

                                }
                            }
                        }
                    }
                    else //下一个点是最后那个点,将最后那个点的faceid 设置成倒数第二个点相同的faceid 即可
                    {
                        auto& elePre = path[i-1];
                        std::get<0>(ele) = std::get<0>(elePre);
                    }
                }
            }

        }

        for(int t=0;t<pathTipV.size();t++) //做插值处理
        {
            auto& path = pathTipV[t];
            std::vector<std::tuple<int,bool,QVector3D>> pathNew;
            std::vector<std::tuple<int,bool,QVector3D>> pathNewTemp;
            std::vector<std::vector<std::tuple<int,bool,QVector3D>>> pathInterpolateTipVTempT;
            for(int i = 0;i<(path.size()-1);i++)
            {
                auto& eleCur = path[i];
                auto& eleNext = path[i+1];
                QVector3D curP = std::get<2>(eleCur);
                QVector3D nextP = std::get<2>(eleNext);
                std::vector<QVector3D> linePointVec;
                float disTemp = Math3DHelper::distance(curP,nextP);
                if(disTemp >2.f)
                {
                    disTemp = disTemp;
                }
                //Math3DHelper::getLinePointNoWithStartEndP(curP, nextP,paintLineIntervalDis,linePointVec);
                Math3DHelper::getLinePointNoWithStartEndP(curP, nextP,0.1,linePointVec);
                pathNew.push_back(eleCur);
                pathNewTemp.push_back(eleCur);
                someLineTipV.emplace_back(std::get<0>(eleCur),std::get<2>(eleCur));
                for(auto& interpolateP:linePointVec)
                {
                    pathNew.emplace_back(std::get<0>(eleCur),false,interpolateP);
                    someLineTipV.emplace_back(std::get<0>(eleCur),interpolateP);
                }
                if(i==(path.size()-1-1))
                {
                    pathNew.push_back(eleNext);
                    pathNewTemp.push_back(eleNext);
                    someLineTipV.emplace_back(std::get<0>(eleNext),std::get<2>(eleNext));
                }
            }
            pathInterpolateTipV.push_back(pathNew);
            pathInterpolateTipVTemp.push_back(pathNewTemp);
            pathInterpolateTipVTempT.push_back(pathNewTemp);
            std::vector<QVector3D> pointVecTempT;
            for(auto& path:pathInterpolateTipVTempT)
            {
                for(auto& ele:path)
                {
                    QVector3D p = std::get<2>(ele);
                    pointVecTempT.push_back(p);
                }
            }
#ifdef MESH_LOG
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\drawLineNoInterpolateOnePeth_"+QString::number(t)+".obj";
            MeshCommonArg::writePoints( pointVecTempT,pathTemp.toStdString());
#endif

        }
    }

    //test
    std::vector<QVector3D> pointVec;
    std::set<OpenMesh::FaceHandle> faceHandleVec;
    for(auto& path:pathInterpolateTipV)
    {
        for(auto& ele:path)
        {
            QVector3D p = std::get<2>(ele);
            pointVec.push_back(p);
            faceHandleVec.insert(OpenMesh::FaceHandle( std::get<0>(ele) ) );
        }
    }
    std::vector<QVector3D> pointVecTemp;
    for(auto& path:pathInterpolateTipVTemp)
    {
        for(auto& ele:path)
        {
            QVector3D p = std::get<2>(ele);
            pointVecTemp.push_back(p);
        }
    }
#ifdef MESH_LOG
    MeshCommonArg::writePoints( pointVecTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLineNoInterpolate.obj");
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLine.obj");
    MeshCommonArg::writeOutFaceSet(mesh,faceHandleVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\drawLineFaceHandle.obj");
#endif

    /////让输入的轨迹点均匀化
    std::set<OpenMesh::FaceHandle> seedFaceSet;
    std::set<OpenMesh::FaceHandle> visiteFaceSet;
    float rSq = paintLineIntervalDis*paintLineIntervalDis;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    Vector kdCenterP;
    std::vector<bool> visitFlagV;
    std::vector<bool> selectFlagV;
    visitFlagV.resize(someLineTipV.size(),false);
    std::vector<std::pair<int,QVector3D>> someLineTipVNew;
    for(auto& ele:someLineTipV)
    {
        KdTree::Point kdp;
        kdp.x = ele.second[0];
        kdp.y = ele.second[1];
        kdp.z = ele.second[2];
        pointCloud.pts.push_back(std::move(kdp));
    }

    kdtree.buildIndex(pointCloud);
    for(int t=0;t<(pointCloud.pts.size());t++)
    {
        if(visitFlagV[t])
            continue;
        someLineTipVNew.push_back(someLineTipV[t]);
        Vector centerPTemp;
        centerPTemp[0] =pointCloud.pts[t].x;
        centerPTemp[1] = pointCloud.pts[t].y;
        centerPTemp[2] = pointCloud.pts[t].z;
        kdtree.radiusSearch(centerPTemp,rSq,indexDistances);
        if(indexDistances.size()>0)
        {
            for(auto& roundEle:indexDistances)
            {
                visitFlagV[roundEle.first] = true;
            }
        }
    }
    someLineTipV = someLineTipVNew;


    //return false;

    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;
    std::vector<SupportTip> supportTipVFilter;
    std::set<int> tipIdSet;
    getCurrentTipSet(tipIdSet);
    std::map<int,SupportTip> idToSupportTipMapTemp;
    std::map<int,int> supoortTipIdToNewFaceIndexMap;
    generateSupportTipFromTree(idToSupportTipMapTemp);

    paintLineIntervalDis = 0.1f;
#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculatePaintLineNewTip(mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipV,paintLinetipFaceIdSetIn,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#else
    modelPtr->caculatePaintLineNewTip(mesh,type,isAllAreaFaceNeedSupport,paintLineIntervalDis,someLineTipV,paintLinetipFaceIdSetIn,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#endif
    //updateTreeSupportTipFaceIndex(supoortTipIdToNewFaceIndexMap);
    updateTreeSupportTipFaceId();//更新之前的 tree中的 supportTip.faceid
    //drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);
    initHelper();

    end_timer("executeAutoAddSupport addNewTips ===");

    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityListFilterImf;

    std::vector<TreeMy*> treeVec;
    std::vector<QVector3D> treeLinePoint;

    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
#pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipVFilter.size();i++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }

        SupportTip& supportTip = supportTipVFilter[i]; // supportTip 是全局资源，注意并发的锁机制，和不小心的修改
        if(supportTip.tipId == 7 || supportTip.tipId == 9 ||supportTip.tipId == 11||supportTip.tipId == 13
            )
        {
            //supportTip.tipId = supportTip.tipId ;
        }

        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域

        TreeMy* tree;
        //if(i==1) continue;
        {
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeTriImf;

            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;
            int res = -1;
             res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
            {
                if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
                {
                    isAdaptivePara = false;
                    scale = 1.f;
                    upLinkScale = 1.f;
                    isDecreaseAntiCollision = true;
                    res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

                }
            }
            if(res == CREATETREE_SUC)
            {
                tree->isValid = true;
                tree->supportTip = supportTip;
                tree->supportId = supportTip.tipId;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                //treeVec.push_back(tree);

                DrawTreePara para;
                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                Traits::Point newBottomPt;
                bool checkRes = false;
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
                if( !checkRes)
                {
                    if(!isShortFilter(tree))
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeVec.push_back(tree);
                        }
                    }
                    else
                    {
                        deleteSingleTree(tree);
                    }
                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        if(!isShortFilter(tree))
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeVec.push_back(tree);
                            }
                        }
                        else
                        {
                            deleteSingleTree(tree);
                        }

                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool adjustRes = adjustTrunck(mesh,tree,para);
                            if(adjustRes)
                            {

                                if(!isShortFilter(tree))
                                {
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                        treeVec.push_back(tree);
                                    }
                                }
                                else
                                {
                                    deleteSingleTree(tree);
                                }
                            }
                            else
                            {
                                tree->isValid = false;

                                drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                                //drawHelper.drawTreeLine(tree, treeLinePoint);
                                #pragma omp critical(noConcurrentArea)
                                {
                                    treeEntityListFilter.push_back(std::move(supportTreeTri));
                                    treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                                }

                            }

                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                            //drawHelper.drawTreeLine(tree, treeLinePoint);
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                                treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                            }

                        }
                    }
                }
            }
            else
            {
                bool isAdaptivePara = false;
                float scale = 1.f;
                float upLinkScale = 1.f;
                // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            }

        }
    }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);
    end_timer("executeAutoAddSupport create tree ===");


    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipVFilter);
    /*
    for(auto& treeTemp:treeVec) //设置 tree的插入深度， 单根加强支撑并没有去计算插入深度，而是使用TreeMy 中默认的插入深度 0.2
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTemp->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTemp->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTemp->supportId].second;
        }
    }
    */


    mergeTreeFast(treeVec);

    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);
    processManeger.isNeedInterupWithSave();

    end_timer("executeAutoAddSupport merge tree ===");

    std::vector<TreeMy*> treeNeedConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            treeNeedConnectVec.push_back(tree);
        }
    }
    std::map<int,CrossBarMy*> idToCrossBarMap;
    if(crossBarEnable) //加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(treeNeedConnectVec,idToCrossBarMap);
    }
    std::vector<TreeMy*> reinforceTreeV;
    if(isReinforceSingleTreeEnable)
    {
        bool reinforceSuc = reinforceSingleTree(mesh,treeNeedConnectVec,idToCrossBarMap,reinforceTreeV);
        if(reinforceSuc)
        {
            std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
            //std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );
        }
    }

    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);
        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeTriImf));

    }
#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_partArea.obj");
#endif

    //connect， reinforce 里面有退出中断机制，后续的底阀生成因为不到一秒就不加入这种机制
    drawHelper.drawConnectBranch(idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
    for(auto& ele:idToCrossBarMap)
    {
        m_idToCrossBarMap[ele.first] = ele.second;
    }
    end_timer("executeAutoAddSupport connect tree ===");
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList_partArea.obj");
#endif

    m_treeConnectVec.clear();
    m_reinforceTreeV.clear(); //手动支撑中删除支撑需要动态更新支撑点的删除，这样在追加支撑时删除的支撑点才不会影响到新支撑的插入位置。
    for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
    {
        TreeMy* tree = ele.second;
        if(tree ==NULL) continue;
        if(!tree->isReinForceSingleTree && ( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo) ) )//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
        if(tree->isReinForceSingleTree)
        {
            m_reinforceTreeV.push_back(tree);
        }
    }
    //std::copy(treeNeedConnectVec.begin(),treeNeedConnectVec.end(), std::back_inserter(m_treeConnectVec) );//不需要再拷贝一份，因为是全局编辑计算得到的  m_treeConnectVec
    if(curConfig.configOld.supportParaBase.enabled){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;

            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV)
        {
             Traits::Point  bot = tree->bottomPointVec[0]->point;
             bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
    }
    end_timer("executeAutoAddSupport generateSupportBase ===");
    m_preBaseGeo = m_curBaseGeo;
    m_curBaseGeo = baseTriGeoImf;
    m_baseConfigIdPre = m_baseConfigId;
    m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();


    return true;
    return true;
}
//error 1倍的体素边长，最终会有 0.2f的长度，如果用户放大模型则可能误差变大
bool TreeSupportLib::executePartAreaAddSupport(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{
#ifdef NEED_MODELOUT
   std::vector<QVector3D> pointVec;
   for(auto& ele:partAreaTipV)
   {
       pointVec.push_back(ele.second);
   }
   MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\partAreaTipVIn.obj");
#endif

    start_timer();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/3;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3; //要兼顾最低点加强区域，悬垂面，最低面区域的采样间距，做到统一的采样间距，且比各种类型的锚点间距要小。
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);

    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f;//2.0f;// 0.5f;



    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;
    std::vector<SupportTip> supportTipVFilter;
    std::set<int> tipIdSet;
    getCurrentTipSet(tipIdSet);
    std::map<int,SupportTip> idToSupportTipMapTemp;
    std::map<int,int> supoortTipIdToNewFaceIndexMap;
    generateSupportTipFromTree(idToSupportTipMapTemp);
#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculatePartAreaNewTip(mesh,type,isAllAreaFaceNeedSupport,partAreaTipV,error,allFaceIndexSetIn,tipIdSet,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#else
    modelPtr->caculatePartAreaNewTip(mesh,type,isAllAreaFaceNeedSupport,partAreaTipV,error,,allFaceIndexSetIn,tipIdSet,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#endif
    //updateTreeSupportTipFaceIndex(supoortTipIdToNewFaceIndexMap);
    updateTreeSupportTipFaceId();//更新之前的 tree中的 supportTip.faceid
    //drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);
    initHelper();

    end_timer("executeAutoAddSupport addNewTips ===");

    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityListFilterImf;

    std::vector<TreeMy*> treeVec;
    std::vector<QVector3D> treeLinePoint;

    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
#pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipVFilter.size();i++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }

        SupportTip& supportTip = supportTipVFilter[i]; // supportTip 是全局资源，注意并发的锁机制，和不小心的修改
        if(supportTip.tipId == 7 || supportTip.tipId == 9 ||supportTip.tipId == 11||supportTip.tipId == 13
            )
        {
            //supportTip.tipId = supportTip.tipId ;
        }

        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域

        TreeMy* tree;
        //if(i==1) continue;
        {
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeTriImf;

            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;
            int res = -1;
             res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
            {
                if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
                {
                    isAdaptivePara = false;
                    scale = 1.f;
                    upLinkScale = 1.f;
                    isDecreaseAntiCollision = true;
                    res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

                }
            }
            if(res == CREATETREE_SUC)
            {
                tree->isValid = true;
                tree->supportTip = supportTip;
                tree->supportId = supportTip.tipId;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                //treeVec.push_back(tree);

                DrawTreePara para;
                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                Traits::Point newBottomPt;
                bool checkRes = false;
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
                if( !checkRes)
                {
                    if(!isShortFilter(tree))
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeVec.push_back(tree);
                        }
                    }
                    else
                    {
                        deleteSingleTree(tree);
                    }
                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        if(!isShortFilter(tree))
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeVec.push_back(tree);
                            }
                        }
                        else
                        {
                            deleteSingleTree(tree);
                        }

                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool adjustRes = adjustTrunck(mesh,tree,para);
                            if(adjustRes)
                            {

                                if(!isShortFilter(tree))
                                {
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                        treeVec.push_back(tree);
                                    }
                                }
                                else
                                {
                                    deleteSingleTree(tree);
                                }
                            }
                            else
                            {
                                tree->isValid = false;

                                drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                                //drawHelper.drawTreeLine(tree, treeLinePoint);
                                #pragma omp critical(noConcurrentArea)
                                {
                                    treeEntityListFilter.push_back(std::move(supportTreeTri));
                                    treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                                }

                            }

                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                            //drawHelper.drawTreeLine(tree, treeLinePoint);
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                                treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                            }

                        }
                    }
                }
            }
            else
            {
                bool isAdaptivePara = false;
                float scale = 1.f;
                float upLinkScale = 1.f;
                // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            }

        }
    }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);
    end_timer("executeAutoAddSupport create tree ===");


    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipVFilter);
    /*
    for(auto& treeTemp:treeVec) //设置 tree的插入深度， 单根加强支撑并没有去计算插入深度，而是使用TreeMy 中默认的插入深度 0.2
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTemp->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTemp->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTemp->supportId].second;
        }
    }
    */


    mergeTreeFast(treeVec);

    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);
    processManeger.isNeedInterupWithSave();

    end_timer("executeAutoAddSupport merge tree ===");

    std::vector<TreeMy*> treeNeedConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            treeNeedConnectVec.push_back(tree);
        }
    }
    std::map<int,CrossBarMy*> idToCrossBarMap;
    if(crossBarEnable) //加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(treeNeedConnectVec,idToCrossBarMap);
    }
    std::vector<TreeMy*> reinforceTreeV;
    if(isReinforceSingleTreeEnable)
    {
        bool reinforceSuc = reinforceSingleTree(mesh,treeNeedConnectVec,idToCrossBarMap,reinforceTreeV);
        if(reinforceSuc)
        {
            std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
            //std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );
        }
    }

    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);
        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeTriImf));

    }
#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_partArea.obj");
#endif

    //connect， reinforce 里面有退出中断机制，后续的底阀生成因为不到一秒就不加入这种机制
    drawHelper.drawConnectBranch(idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
    for(auto& ele:idToCrossBarMap)
    {
        m_idToCrossBarMap[ele.first] = ele.second;
    }
    end_timer("executeAutoAddSupport connect tree ===");
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList_partArea.obj");
#endif

    m_treeConnectVec.clear();
    m_reinforceTreeV.clear(); //手动支撑中删除支撑需要动态更新支撑点的删除，这样在追加支撑时删除的支撑点才不会影响到新支撑的插入位置。
    for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
    {
        TreeMy* tree = ele.second;
        if(tree ==NULL) continue;
        if(!tree->isReinForceSingleTree && ( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo) ) )//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
        if(tree->isReinForceSingleTree)
        {
            m_reinforceTreeV.push_back(tree);
        }
    }
    //std::copy(treeNeedConnectVec.begin(),treeNeedConnectVec.end(), std::back_inserter(m_treeConnectVec) );//不需要再拷贝一份，因为是全局编辑计算得到的  m_treeConnectVec
    if(curConfig.configOld.supportParaBase.enabled){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;

            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV)
        {
             Traits::Point  bot = tree->bottomPointVec[0]->point;
             bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
    }
    end_timer("executeAutoAddSupport generateSupportBase ===");
    m_preBaseGeo = m_curBaseGeo;
    m_curBaseGeo = baseTriGeoImf;
    m_baseConfigIdPre = m_baseConfigId;
    m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();


    return true;
}


bool TreeSupportLib::executeAutoAddSupport(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{
    start_timer();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/3;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3; //要兼顾最低点加强区域，悬垂面，最低面区域的采样间距，做到统一的采样间距，且比各种类型的锚点间距要小。
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);
    bool isOnlyNeedGroundTree = curConfig.configNew._isOnlyNeedGroundTree;
    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f;//2.0f;// 0.5f;



    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;
    std::vector<SupportTip> supportTipVFilter;
    std::set<int> tipIdSet;
    getCurrentTipSet(tipIdSet);
    std::map<int,SupportTip> idToSupportTipMapTemp;
    std::map<int,int> supoortTipIdToNewFaceIndexMap;
    generateSupportTipFromTree(idToSupportTipMapTemp);
#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculateAddNewTipMerge(mesh,type,tipIdSet,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#else
    modelPtr->caculateAddNewTip(mesh,type,tipIdSet,idToSupportTipMapTemp,supoortTipIdToNewFaceIndexMap,supportTipVFilter);
#endif
    //updateTreeSupportTipFaceIndex(supoortTipIdToNewFaceIndexMap);
    updateTreeSupportTipFaceId();//更新之前的 tree中的 supportTip.faceid
    //drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);
    initHelper();

    end_timer("executeAutoAddSupport addNewTips ===");

    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityListFilterImf;

    std::vector<TreeMy*> treeVec;
    std::vector<QVector3D> treeLinePoint;

    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
    std::cout <<"zyl executeAutoAddSupport supportTipVFilter.size =="<<supportTipVFilter.size()<<std::endl;
#pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipVFilter.size();i++)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }

        SupportTip& supportTip = supportTipVFilter[i]; // supportTip 是全局资源，注意并发的锁机制，和不小心的修改
        if(supportTip.tipId == 7 || supportTip.tipId == 9 ||supportTip.tipId == 11||supportTip.tipId == 13
            )
        {
            //supportTip.tipId = supportTip.tipId ;
        }

        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域

        TreeMy* tree;
        //if(i==1) continue;
        {
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeTriImf;

            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;
            int res = -1;
             res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
            {
                if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
                {
                    isAdaptivePara = false;
                    scale = 1.f;
                    upLinkScale = 1.f;
                    isDecreaseAntiCollision = true;
                    res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);

                }
            }
            if(res == CREATETREE_SUC)
            {
                tree->isValid = true;
                tree->supportTip = supportTip;
                tree->supportId = supportTip.tipId;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                //treeVec.push_back(tree);

                DrawTreePara para;
                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                Traits::Point newBottomPt;
                bool checkRes = false;
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
                if( !checkRes)
                {
                    if(!isShortFilter(tree))
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeVec.push_back(tree);
                        }
                    }
                    else
                    {
                        deleteSingleTree(tree);
                    }

                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        if(!isShortFilter(tree))
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeVec.push_back(tree);
                            }
                        }
                        else
                        {
                            deleteSingleTree(tree);
                        }

                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool adjustRes = adjustTrunck(mesh,tree,para);
                            if(adjustRes)
                            {

                                if(!isShortFilter(tree))
                                {
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                        treeVec.push_back(tree);
                                    }
                                }
                                else
                                {
                                    deleteSingleTree(tree);
                                }
                            }
                            else
                            {
                                tree->isValid = false;

                                drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                                //drawHelper.drawTreeLine(tree, treeLinePoint);
                                #pragma omp critical(noConcurrentArea)
                                {
                                    treeEntityListFilter.push_back(std::move(supportTreeTri));
                                    treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                                }

                            }

                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                            //drawHelper.drawTreeLine(tree, treeLinePoint);
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                                treeEntityListFilterImf.push_back(std::move(supportTreeTriImf));
                            }

                        }
                    }
                }
            }
            else
            {
                bool isAdaptivePara = false;
                float scale = 1.f;
                float upLinkScale = 1.f;
                // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            }

        }
    }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);
    end_timer("executeAutoAddSupport create tree ===");
    if(isOnlyNeedGroundTree) //只生成落平台的支撑,这个字段没有传入值进来？？？
       {
           std::vector<TreeMy*> treeVecTemp;
           for(auto& tree:treeVec)
           {

               if(tree->isGroundTree)
               {
                   treeVecTemp.push_back(tree);
               }
               else
               {
                   deleteSingleTree(tree); // 落模型的支撑需要删除，以免影响到后续的手动支撑
               }
           }
           //#pragma omp critical(noConcurrentArea)
           {
           treeVec = treeVecTemp;
           }
       }

    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipVFilter);
    /*
    for(auto& treeTemp:treeVec) //设置 tree的插入深度， 单根加强支撑并没有去计算插入深度，而是使用TreeMy 中默认的插入深度 0.2
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTemp->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTemp->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTemp->supportId].second;
        }
    }
    */


    mergeTreeFast(treeVec);

    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);
    processManeger.isNeedInterupWithSave();

    end_timer("executeAutoAddSupport merge tree ===");

    std::vector<TreeMy*> treeNeedConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            treeNeedConnectVec.push_back(tree);
        }
    }
    std::map<int,CrossBarMy*> idToCrossBarMap;
    if(crossBarEnable)//加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(treeNeedConnectVec,idToCrossBarMap);
    }
    std::vector<TreeMy*> reinforceTreeV;
    if(isReinforceSingleTreeEnable)
    {
        bool reinforceSuc = reinforceSingleTree(mesh,treeNeedConnectVec,idToCrossBarMap,reinforceTreeV);
        if(reinforceSuc)
        {
            std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
            //std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );
        }
    }

    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);
        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeTriImf));

    }
#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_add.obj");
#endif

    //connect， reinforce 里面有退出中断机制，后续的底阀生成因为不到一秒就不加入这种机制
    drawHelper.drawConnectBranch(idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
    for(auto& ele:idToCrossBarMap)
    {
        m_idToCrossBarMap[ele.first] = ele.second;
    }
    end_timer("executeAutoAddSupport connect tree ===");

    //drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList_add.obj");


    m_treeConnectVec.clear();
    m_reinforceTreeV.clear(); //手动支撑中删除支撑需要动态更新支撑点的删除，这样在追加支撑时删除的支撑点才不会影响到新支撑的插入位置。
    for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
    {
        TreeMy* tree = ele.second;
        if(tree ==NULL) continue;
        if(!tree->isReinForceSingleTree && ( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo) ) )//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
        if(tree->isReinForceSingleTree)
        {
            m_reinforceTreeV.push_back(tree);
        }
    }
    //std::copy(treeNeedConnectVec.begin(),treeNeedConnectVec.end(), std::back_inserter(m_treeConnectVec) );//不需要再拷贝一份，因为是全局编辑计算得到的  m_treeConnectVec
    if(curConfig.configOld.supportParaBase.enabled){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;

            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV)
        {
             Traits::Point  bot = tree->bottomPointVec[0]->point;
             bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
    }
    end_timer("executeAutoAddSupport generateSupportBase ===");
    m_preBaseGeo = m_curBaseGeo;
    m_curBaseGeo = baseTriGeoImf;
    m_baseConfigIdPre = m_baseConfigId;
    m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();

    /* 由调用此函数的外面去选择性是否推入一条操作记录，因为如果是中途停止运行的情况是不用生成一条记录的
#ifdef NEW_LIB_VER
    OneStepRecord oneStepRecord;
    generateAddSupportRecord(supportImfOut,oneStepRecord);
    redoUndoHelper.pushOneStepToHistory(oneStepRecord);
#endif
*/
    //drawHelper.writeSupportBase(baseTriGeo,"D:\\zyl\\modelData\\supportModelData\\outputData\\baseTrianglesEntity_add.obj");


    /*
     //测试自由女神模型存在上下面片完全重叠，导致faceindex更新异常的情况，将这种异常面片上的支撑打印出来
    TreeEntityList treeEntityListTest;
    for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
    {
        TreeMy* tree = ele.second;
        if(tree ==NULL) continue;
        if(tree->supportTip.tipId == 5415 ||
                tree->supportTip.tipId == 5416 ||
                tree->supportTip.tipId == 5417 ||
                tree->supportTip.tipId == 5420 ||
                tree->supportTip.tipId == 5421 ||
                tree->supportTip.tipId == 5423 ||
                tree->supportTip.tipId == 5424 ||
                tree->supportTip.tipId == 5431 ||
                tree->supportTip.tipId == 5437 ||
                tree->supportTip.tipId == 5440
                )
        {
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeTriImf;

            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            DrawTreePara para;

            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);
            drawHelper.drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
            treeEntityListTest.push_back(std::move(supportTreeTri));
        }
    }
#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityListTest,"D:\\zyl\\modelData\\supportModelData\\outputData\\someTreeEntityListTest.obj");
#endif
*/
    return true;
}

bool TreeSupportLib::generateAddSupportRecord(EntityListImf& supportImfOut, OneStepRecord& oneStepRecord)
{
    //追加支撑添加一条操作历史记录
    //OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    if(oneStepRecord.PreAfterDataVecRecord.size()==0)
        oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));

    for(auto& ele: supportImfOut.treeEntityList)
    {
        TreeMy* tree = m_idToTreeMap[ele.treeId];
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
    }
    for(auto& ele: supportImfOut.crossBarEntityList)
    {
        CrossBarMy* crossBar = m_idToCrossBarMap[ele.id];
        oneStepRecord.PreAfterDataVecRecord[0].preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);

    }
    oneStepRecord.PreAfterDataVecRecord[0].preData.baseGeo = m_preBaseGeo;
    oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo = supportImfOut.baseTriGeo;
    oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId = m_baseConfigIdPre;
    oneStepRecord.PreAfterDataVecRecord[0].afterData.baseConfigId = m_baseConfigId;

    //redoUndoHelper.pushOneStepToHistory(oneStepRecord);

    return true;
}
//这个函数不应该去修改 m_curBaseGeo  和 m_preBaseGeo 数据,需要交给使用地方去修改这类数据，此处只负责生成redoundo需要的数据
bool TreeSupportLib::generateClearSupportRecord(OneStepRecord& oneStepRecord)
{
    //追加支撑添加一条操作历史记录
    //OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    if(oneStepRecord.PreAfterDataVecRecord.size()==0)
        oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));

    for(auto& ele: m_idToTreeMap)
    {
        TreeMy* tree = ele.second;
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_DELETE);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_DELETE);
    }
    for(auto& ele: m_idToCrossBarMap)
    {
        CrossBarMy* crossBar = ele.second;
        oneStepRecord.PreAfterDataVecRecord[0].preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_DELETE);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_DELETE);

    }
    oneStepRecord.PreAfterDataVecRecord[0].preData.baseGeo = m_curBaseGeo;
    oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo.clear();
    oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId = m_baseConfigId; //此刻还是上一次自动支撑的底阀，将这个底阀删除
    oneStepRecord.PreAfterDataVecRecord[0].afterData.baseConfigId = -1;
    //redoUndoHelper.pushOneStepToHistory(oneStepRecord);

    return true;
}
bool TreeSupportLib::generateBase(MyMesh& mesh,GeomTriangles& baseTriGeo)
{
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    //const TreeSupportConfigG& curConfig = m_pushOperatorUseBaseId ==-1 ? TreeSupportConfigHelper::getChildConfig(m_baseConfigId) : TreeSupportConfigHelper::getChildConfig(m_pushOperatorUseBaseId); //考虑到新增了手动编辑底阀样式的功能，关闭底阀属于编辑底阀
     /*
     TreeSupportConfigG curConfig;
     if(m_baseConfigId >=0)
         curConfig = TreeSupportConfigHelper::getChildConfig(m_baseConfigId);
         */
    //存在导入模型后直接进入手动支撑，手动绘制，这时 m_baseConfigId为 -1， 完成手动编辑手动绘制退出时生成底阀。
    const TreeSupportConfigG& curConfig = m_baseConfigId <0 ? TreeSupportConfigHelper::getCurConfig() : TreeSupportConfigHelper::getChildConfig(m_baseConfigId) ;
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getChildConfig(m_baseConfigId); //考虑到新增了手动编辑底阀样式的功能，关闭底阀属于编辑底阀

    m_treeConnectVec.clear();
    m_reinforceTreeV.clear(); //手动支撑中删除支撑需要动态更新支撑点的删除，这样在追加支撑时删除的支撑点才不会影响到新支撑的插入位置。
    for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
    {
        TreeMy* tree = ele.second;
        if(tree ==NULL) continue;
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
        if(tree->isReinForceSingleTree)
        {
            m_reinforceTreeV.push_back(tree);
        }
    }
    //m_baseConfigId = -1;
    //if(m_baseConfigId》=0 && curConfig.configOld.supportParaBase.enabled){
    if(curConfig.configOld.supportParaBase.enabled){
        //m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;

            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV)
        {
             Traits::Point  bot = tree->bottomPointVec[0]->point;
             bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        //preBaseGeo = curBaseGeo; 不在此处做新旧底阀更新，在调用这个函数的地方做更新
        //curBaseGeo = baseTriGeo;
        if(curConfig.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
            m_modelProjectPts = supportBase.getModelProjectPoints();
        }
        if(m_baseConfigId <0) //这步修改底阀config数值会在后续操作中配套底阀面片数据写入一条操作记录，如果此处没有更新底阀configid ，那么就是用原先的底阀configid 配套生成的底阀面片写入一条记录
        {
            m_baseConfigIdPre = m_baseConfigId;
            m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
        }
    }
    else
    {
        if(m_baseConfigId <0) //大于0 的情况不需要在此处赋值，其他地方已经赋值完成了。
        {
            m_baseConfigIdPre = m_baseConfigId;
            m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
        }
    }
    return true;
}

bool TreeSupportLib::isShortFilter(TreeMy* tree)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float shortSupportLength = curConfig.configOld.supportParaBar.structure.filter.shortSupportLength;
    bool filterShortFlag = curConfig.configOld.supportParaBar.structure.filter.filterShort;

    Traits::Point botP = tree->bottomPointVec[0]->point;
    Traits::Point upP = tree->supportTip.point;
    float height = upP[2] - botP[2];
    float dis = Math3DHelper::distance(upP,botP);
    //落平台，非局部最低性质的点，太短的会被过滤
    if(filterShortFlag && height < shortSupportLength && dis<shortSupportLength && !tree->isGroundTree && !( tree->supportTip.attr == LOWEST_VERT_POINT || tree->supportTip.attr == LOWEST_FACE_POINT || tree->supportTip.attr == LOWEST_LINE_POINT ))
    {
        if(tree->treeAttr == RETROGRADE && (tree->treeChildAttr == RETROGRADE_LINE || tree->treeChildAttr == RETROGRADE_HALF_UPLINK ) )
        { //一截支撑或者，RETROGRADE_HALF_UPLINK 支撑时的短小支撑过滤阈值，这个需要结合实际打印去评估
            if(height < shortSupportLength*0.5 && dis<shortSupportLength*0.5)
            {
                return true;
            }
        }
        else
        {
            return true;
        }

    }
    if(height < 0.05 && tree->isGroundTree) //  0.01 没法过滤The_Little_Prince_and_the_Fox_original底座贴底的支撑， 落平台上的很短的支撑，考虑到贴底打印的过滤效果，将其过滤掉。
    {
        return true;
    }
    return false;
}


 //删除单根支撑
 void TreeSupportLib::deleteSingleTree(TreeMy*& tree,bool isPreview)
 {
     if(isPreview)
     {
        deleteOnePreviewTempTree(tree);
        return;
     }
     //return;
     std::vector<NodeMy*> nodeVec;
     std::set<NodeMy*> drawNodeSet;
     drawNodeSet.insert(tree->stickNode);
     nodeVec.push_back(tree->stickNode);
     while(drawNodeSet.size()>0) //树的 trunck的up顶点以上的绘制，所有树都会绘制这个区域，但 这个顶点以下区域只会对单根支撑或者 合并后的中央支撑绘制
     {
         const auto& itr = drawNodeSet.begin();
         NodeMy* curNode = *itr;
         drawNodeSet.erase(itr);
         if(curNode->attr != LEAF_NODE )
         {
             for(auto& childNode : curNode->childNodeList)
             {
                 drawNodeSet.insert(childNode);
                 nodeVec.push_back(childNode);

             }
         }
     }
    {
         std::lock_guard<std::mutex> locker(m_supportLibMutex);
         //QMutexLocker lockerQ(&m_supportLibMutexQ); //这个 delete 因为有和 ontree 中的操作排斥，所以需要用同一把锁
         for(auto& nodePtr:tree->jointPointVec)
         {
             m_idToNodeMap.erase(nodePtr->nodeId);
             delete nodePtr;
         }
         for(auto& nodePtr:tree->bottomPointVec)
         {
             m_idToNodeMap.erase(nodePtr->nodeId);
             delete nodePtr;
         }
         for(auto& nodePtr:nodeVec)
         {
             m_idToNodeMap.erase(nodePtr->nodeId);

             delete nodePtr;
         }
         m_idToTreeMap.erase(tree->treeId);
         delete tree;
         tree = NULL;
     }
 }
void TreeSupportLib::setAvoidArea(const std::vector<int>& faceIndexV)
{
    m_avoidFaceIndexV = faceIndexV;

}
void TreeSupportLib::testIdNode(bool needTest )
{
    //if(!needTest)
       // return ;
    return ;
    std::lock_guard<std::mutex> locker(m_supportLibMutex);
    int size = m_idToTreeMap.size();
    int sizeUpdate = size;
     int s=0;
    for(auto& nodeEle:(m_idToNodeMap))
    {
        if(nodeEle.second == nullptr)
            s++;
    }
    for(auto& treeTempTEle:m_idToTreeMap)
    {
        {
            //test
            int s=0;
            TreeMy* treeTempT = treeTempTEle.second;
            //if(res == CREATETREE_SUC)
            {
                //std::map 的 find 不是线程安全的，并发调试中发现m_idToNodeMap 明明有这个元素，但find 就是返回查找失败，就是线程不安全引起
                if(m_idToNodeMap.find( treeTempT->bottomPointVec[0]->nodeId) == m_idToNodeMap.end()  )
                {
                    s++;
                }
                //else if(m_idToNodeMap[treeTempT->bottomPointVec[0]->nodeId] == NULL)
                {
                    s++;
                }
                sizeUpdate = m_idToTreeMap.size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if(m_idToNodeMap.find( treeTempT->jointPointVec[0]->nodeId) == m_idToNodeMap.end()  )
                {
                    s++;
                }
                //else if(m_idToNodeMap[treeTempT->jointPointVec[0]->nodeId] == NULL)
                {
                    s++;
                }
                sizeUpdate = m_idToTreeMap.size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if(m_idToNodeMap.find( treeTempT->stickNode->nodeId) == m_idToNodeMap.end()  )
                {
                    s++;
                }
                //else if(m_idToNodeMap[treeTempT->stickNode->nodeId] == NULL)
                {
                    s++;
                }
                sizeUpdate = m_idToTreeMap.size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if(m_idToNodeMap.find( treeTempT->stickNode->childNodeList[0]->nodeId) == m_idToNodeMap.end()  )
                {
                    s++;
                }
                //else if(m_idToNodeMap[treeTempT->stickNode->childNodeList[0]->nodeId] == NULL)
                {
                    s++;
                }
                sizeUpdate = m_idToTreeMap.size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if(treeTempT->isHasStick)
                {
                    if(m_idToNodeMap.find( treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId) == m_idToNodeMap.end()  )
                    {
                        s++;
                    }
                    //else if(m_idToNodeMap[treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId] == NULL)
                    {
                        s++;
                    }
                    sizeUpdate = m_idToTreeMap.size();
                    if(sizeUpdate != size)
                    {
                        size = size;
                    }
                }
            }
        }
    }


}
/*
// 点集适配器（同上）
struct DynamicPointCloud {
    std::vector<std::vector<double>> points;  // 每个点是 {x, y, z}

    // 必须实现的接口
    size_t kdtree_get_point_count() const { return points.size(); }
    double kdtree_get_pt(const size_t i, const size_t dim) const {
        return points[i][dim];  // dim=0→x, dim=1→y, dim=2→z
    }
    template <class BBOX> bool kdtree_get_bbox(BBOX&) const { return false; }
};
*/
/*
template <typename num_t>
void kdtree_demo(const size_t N)
{
    PointCloud<num_t> cloud;

    // construct a kd-tree index:
    using my_kd_tree_t = nanoflann::KDTreeSingleIndexDynamicAdaptor<
        nanoflann::L2_Simple_Adaptor<num_t, PointCloud<num_t>>,
        PointCloud<num_t>, 3
        >;

    dump_mem_usage();

    my_kd_tree_t index(3, cloud, {10});

    // Generate points:
    generateRandomPointCloud(cloud, N);

    num_t query_pt[3] = {0.5, 0.5, 0.5};

    // add points in chunks at a time
    size_t chunk_size = 100;
    for (size_t i = 0; i < N; i = i + chunk_size)
    {
        size_t end = std::min<size_t>(i + chunk_size, N - 1);
        // Inserts all points from [i, end]
        index.addPoints(i, end);
    }

    // remove a point
    size_t removePointIndex = N - 1;
    index.removePoint(removePointIndex);

    dump_mem_usage();
    {
        std::cout << "Searching for 1 element..." << std::endl;
        // do a knn search
        const size_t                   num_results = 1;
        size_t                         ret_index;
        num_t                          out_dist_sqr;
        nanoflann::KNNResultSet<num_t> resultSet(num_results);
        resultSet.init(&ret_index, &out_dist_sqr);
        index.findNeighbors(resultSet, query_pt, {10});

        std::cout << "knnSearch(nn=" << num_results << "): \n";
        std::cout << "ret_index=" << ret_index
                  << " out_dist_sqr=" << out_dist_sqr << std::endl;
        std::cout << "point: ("
                  << "point: (" << cloud.pts[ret_index].x << ", "
                  << cloud.pts[ret_index].y << ", " << cloud.pts[ret_index].z
                  << ")" << std::endl;
        std::cout << std::endl;
    }
    {
        // do a knn search searching for more than one result
        const size_t num_results = 5;
        std::cout << "Searching for " << num_results << " elements"
                  << std::endl;
        size_t                         ret_index[num_results];
        num_t                          out_dist_sqr[num_results];
        nanoflann::KNNResultSet<num_t> resultSet(num_results);
        resultSet.init(ret_index, out_dist_sqr);
        index.findNeighbors(resultSet, query_pt);

        std::cout << "knnSearch(nn=" << num_results << "): \n";
        std::cout << "Results: " << std::endl;
        for (size_t i = 0; i < resultSet.size(); ++i)
        {
            std::cout << "#" << i << ",\t"
                      << "index: " << ret_index[i] << ",\t"
                      << "dist: " << out_dist_sqr[i] << ",\t"
                      << "point: (" << cloud.pts[ret_index[i]].x << ", "
                      << cloud.pts[ret_index[i]].y << ", "
                      << cloud.pts[ret_index[i]].z << ")" << std::endl;
        }
        std::cout << std::endl;
    }
    {
        // Unsorted radius search:
        std::cout << "Unsorted radius search" << std::endl;
        const num_t                                       radiusSqr = 1;
        std::vector<nanoflann::ResultItem<size_t, num_t>> indices_dists;
        nanoflann::RadiusResultSet<num_t, size_t>         resultSet(
                    radiusSqr, indices_dists);

        index.findNeighbors(resultSet, query_pt);

        nanoflann::ResultItem<size_t, num_t> worst_pair =
            resultSet.worst_item();
        std::cout << "Worst pair: idx=" << worst_pair.first
                  << " dist=" << worst_pair.second << std::endl;
        std::cout << "point: (" << cloud.pts[worst_pair.first].x << ", "
                  << cloud.pts[worst_pair.first].y << ", "
                  << cloud.pts[worst_pair.first].z << ")" << std::endl;
        std::cout << std::endl;
    }
}
        */
void test()
{

    /////////////////////////////111111走通不做改动
    /*
        const int D = 3;

        // 点集对象
        KdTree::PointCloud cloud;

        // 初始化动态 kdTree（参数：点集、树的配置）
        // 配置参数：叶子节点最大点数（影响性能，通常设 10-20）


        nanoflann::KDTreeSingleIndexDynamicAdaptor<nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,KdTree::PointCloud, 3> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));
       // nanoflann::KDTreeSingleIndexDynamicAdaptor_<nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,KdTree::PointCloud, 3> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));


      //  nanoflann::KDTreeSingleIndexDynamicAdaptor<
          //     nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,
          //     KdTree::PointCloud, 3
          //     >  kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));

        cloud.pts.push_back({1.0, 2.0, 3.0});  // 先添加到点集容器
        kdtree2.addPoints(cloud.pts.size() - 1, cloud.pts.size() - 1);  // 通知 kdTree 插入最后一个点

        // 批量插入（例如插入 3 个新点）
        cloud.pts.push_back({4.0, 5.0, 6.0});
        cloud.pts.push_back({7.0, 8.0, 9.0});
        cloud.pts.push_back({10.0, 11.0, 12.0});
        kdtree2.addPoints(cloud.pts.size() - 3, cloud.pts.size() - 1);  // 插入索引范围 [start, end] 的点
        // KNN 查询示例（查找距离 (0,0,0) 最近的 2 个点）
        std::vector<size_t> ret_indexes(2);  // 存储结果点的索引
        //std::vector<double> out_dist_sqr(2);  // 存储结果点的平方距离
        size_t                         ret_index[10];
        double                          out_dist_sqr[10];
        nanoflann::KNNResultSet<double> resultSet(10);
        resultSet.init(ret_index, out_dist_sqr);
        double query_pt[3] = {0.5, 0.5, 0.5};
        SearchParams searchParams;
        kdtree2.findNeighbors(resultSet, query_pt,searchParams);
        */
    //////////////////////////////////////////33333333333333333333333
    /// //////////////////////////

        const int D = 3;

        // 点集对象
        KdTree::PointCloud cloud;

        // 初始化动态 kdTree（参数：点集、树的配置）
        // 配置参数：叶子节点最大点数（影响性能，通常设 10-20）


        nanoflann::KDTreeSingleIndexDynamicAdaptor<nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,KdTree::PointCloud, 3> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));
       // nanoflann::KDTreeSingleIndexDynamicAdaptor_<nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,KdTree::PointCloud, 3> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));

        /*
        // 2. 配置模板参数
           using Distance = L2_Simple_Adaptor<double, DynamicPointCloud>;  // 距离类型
           using DynamicKDTree = KDTreeSingleIndexDynamicAdaptor_<
               Distance,       // 模板参数 1：距离类型
               DynamicPointCloud,  // 模板参数 2：适配器类型
               3 ,           // 模板参数 3：固定维度（3D）
               size_t          // 模板参数 4：索引类型（默认）
           >;



           // 3. 初始化点集适配器（可空）
           DynamicPointCloud cloud2;

           // 4. 配置树参数（叶子节点最大点数=10）
          // KDTreeSingleIndexAdaptorParams params(10);
              KDTreeSingleIndexAdaptorParams params;
              params.leaf_max_size = 10;  // 显式设置叶子节点大小
           // 5. 构造动态 kdTree（关键步骤）
           DynamicKDTree kdtree(
               3,              // 构造参数 1：维度（与模板参数 Dims 一致）
               cloud2,          // 构造参数 2：点集适配器实例
               params          // 构造参数 3：树配置
           );
           */
        //KDTreeSingleIndexDynamicAdaptor<float, KdTree::PointCloud> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));

      //  nanoflann::KDTreeSingleIndexDynamicAdaptor<
          //     nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,
          //     KdTree::PointCloud, 3
          //     >  kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));

        cloud.pts.push_back({1.0, 2.0, 3.0});  // 先添加到点集容器
        kdtree2.addPoints(cloud.pts.size() - 1, cloud.pts.size() - 1);  // 通知 kdTree 插入最后一个点

        // 批量插入（例如插入 3 个新点）
        cloud.pts.push_back({4.0, 5.0, 6.0});
        cloud.pts.push_back({7.0, 8.0, 9.0});
        cloud.pts.push_back({10.0, 11.0, 12.0});
        kdtree2.addPoints(cloud.pts.size() - 3, cloud.pts.size() - 1);  // 插入索引范围 [start, end] 的点
        // KNN 查询示例（查找距离 (0,0,0) 最近的 2 个点）
        std::vector<size_t> ret_indexes(2);  // 存储结果点的索引
        //std::vector<double> out_dist_sqr(2);  // 存储结果点的平方距离
        size_t                         ret_index[10];
        double                          out_dist_sqr[10];
        nanoflann::KNNResultSet<double> resultSet(10);
        resultSet.init(ret_index, out_dist_sqr);
        double query_pt[3] = {0.5, 0.5, 0.5};
        SearchParams searchParams;
        kdtree2.findNeighbors(resultSet, query_pt,searchParams);

    //////////////////////////

    //////////////////////////////////222222222222222222222
    /*
        const int D = 3;

        // 点集对象
        KdTree::PointCloud cloud;

        // 初始化动态 kdTree（参数：点集、树的配置）
        // 配置参数：叶子节点最大点数（影响性能，通常设 10-20）
       // nanoflann::KDTreeSingleIndexDynamicAdaptor<nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,KdTree::PointCloud, 3> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));
        //nanoflann::KDTreeSingleIndexDynamicAdaptor_<nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,KdTree::PointCloud, 3> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));
        nanoflann::KDTreeSingleIndexDynamicAdaptor_<nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,KdTree::PointCloud, 3> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));

        //KDTreeSingleIndexDynamicAdaptor<float, KdTree::PointCloud> kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));

       // nanoflann::KDTreeSingleIndexDynamicAdaptor<
         //      nanoflann::L2_Simple_Adaptor<double, KdTree::PointCloud>,
        //       KdTree::PointCloud, 3
         //      >  kdtree2(D, cloud, KDTreeSingleIndexAdaptorParams(10));

        cloud.pts.push_back({1.0, 2.0, 3.0});  // 先添加到点集容器
        kdtree2.buildIndex();
       // kdtree2.addPoints(cloud.pts.size() - 1, cloud.pts.size() - 1);  // 通知 kdTree 插入最后一个点

        // 批量插入（例如插入 3 个新点）
        cloud.pts.push_back({4.0, 5.0, 6.0});
        cloud.pts.push_back({7.0, 8.0, 9.0});
        cloud.pts.push_back({10.0, 11.0, 12.0});
        //kdtree2.addPoints(cloud.pts.size() - 3, cloud.pts.size() - 1);  // 插入索引范围 [start, end] 的点

        kdtree2.buildIndex();
        // KNN 查询示例（查找距离 (0,0,0) 最近的 2 个点）
        std::vector<size_t> ret_indexes(2);  // 存储结果点的索引
        //std::vector<double> out_dist_sqr(2);  // 存储结果点的平方距离
        size_t                         ret_index[10];
        double                          out_dist_sqr[10];
        nanoflann::KNNResultSet<double> resultSet(10);
        resultSet.init(ret_index, out_dist_sqr);
        double query_pt[3] = {0.5, 0.5, 0.5};
        SearchParams searchParams;
        kdtree2.findNeighbors(resultSet, query_pt,searchParams);
        std::vector<std::pair<uint32_t, double>> indexDistancesTemp;

        kdtree2.radiusSearch(query_pt,4.0f,indexDistancesTemp,searchParams);

    */

    /*
        using Distance = L2_Simple_Adaptor<double, DynamicPointCloud>;
            using DynamicKDTree = KDTreeSingleIndexDynamicAdaptor_<
                Distance, DynamicPointCloud, 3, size_t
            >;

            // 2. 初始化点集和 kdTree 参数
            DynamicPointCloud cloud;
            KDTreeSingleIndexAdaptorParams params;
            params.leaf_max_size = 10;  // 叶子节点最大点数

            // 3. 初始化动态 kdTree
            DynamicKDTree kdtree2(3, cloud, params);

            // 4. 动态插入点
            cloud.points.push_back({1.0, 2.0, 3.0});  // 添加点到容器
            kdtree.addPoints(0, 0);  // 插入索引 0 的点

            cloud.points.push_back({4.0, 5.0, 6.0});
            cloud.points.push_back({7.0, 8.0, 9.0});
            kdtree.addPoints(1, 2);  // 插入索引 1-2 的点
    */
    /*
        using Distance = L2_Simple_Adaptor<double, DynamicPointCloud>;

            // 2. 直接使用底层模板类 KDTreeSingleIndexDynamicAdaptor_
            // 模板参数：距离类型、适配器类型、维度（3D）、索引类型（size_t）
            using DynamicKDTree = KDTreeSingleIndexDynamicAdaptor_<Distance, DynamicPointCloud, 3, size_t>;

            // 3. 初始化点集和 kdTree
            DynamicPointCloud cloud;
            // 构造函数参数：维度、点集适配器、叶子节点参数
            //DynamicKDTree kdtree(3, cloud, KDTreeSingleIndexAdaptorParams(10));
            KDTreeSingleIndexDynamicAdaptor_<double, KdTree::PointCloud> kdtree2(3, cloud, KDTreeSingleIndexAdaptorParams(10));

            // 4. 动态插入点（同上）
            cloud.points.push_back({1.0, 2.0, 3.0});
            kdtree.addPoints(0, 0);  // 插入索引 0 的点

        // 查询（参数：查询点、返回数量、结果索引、结果距离平方）
        kdtree2.knnSearch(&cloud.pts[0], 2, &ret_indexes[0], &out_dist_sqr[0]);

        // 输出结果
        for (size_t i = 0; i < ret_indexes.size(); ++i) {
            std::cout << "第 " << i+1 << " 近点：索引 " << ret_indexes[i]
                      << "，距离平方：" << out_dist_sqr[i] << std::endl;
        }
        */


}

bool TreeSupportLib::executeAutoSupportFunUseStratery(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{

#ifdef MESH_LOG
    QList<GeomTriangle> origin_supportModel;
    MeshCommonArg::meshToTri(mesh,origin_supportModel);
#endif
    processManeger.isNeedInterupWithSave();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    bool isOnlyNeedGroundTree = curConfig.configNew._isOnlyNeedGroundTree;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/4;;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);

    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f; //0.5f 和 0.1f 都会导致下巴处只有一根支撑; //2.0f;// 0.5f;  密度为 0.1时 ，支撑点采集反而变少了，调查这个原因？？


    TreeEntityList& treeEntityList = entityList.treeEntityList;
    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;

    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;

    std::vector<SupportTip> supportTipV;

#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculateTipNewMerge(mesh,type,supportTipV);
#else
    modelPtr->caculateTipNew(mesh,type,supportTipV);
#endif
    drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);


    //test
#ifdef NEED_LOG
    std::vector<QVector3D> pointVec;

    for(auto& supportTip:supportTipV)
    {
        pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceTipPoint.obj");
#endif


    std::vector<QVector3D> treeLinePoint;

    int cnt =0;
    int cntsuc = 0;
    int cntfail = 0;
    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityImfListFilter;

    std::vector<TreeMy*> treeVec;

    std::cout<<"supportTipV.size 22 == "<< supportTipV.size() <<std::endl;
    start_timer();
    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
    #pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipV.size();i++)
    {

        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        //资源抢占引发的崩溃也是偶发的，甚至极其偶发的，一定要在代码编写中谨慎对待对并发而言的全局资源
        SupportTip& supportTip = supportTipV[i]; //supportTip 作为全局资源，在传入子函数时需要参数用 const限制，防止并发处理中，子函数对 全局资源不小心做修改
        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域
/*
        if(supportTip.tipId == 81706 )
        {
            int test=0;
            test++;
        }
        Traits::Point centerVertP =supportTip.point;
        //Traits::Point testP1(-1.93635,3.08296,10.3); //boy1模型鞋子位置的最低点bug坐标
        //Traits::Point testP2(-2.92584,3.80802,10.2989);//boy1模型鞋子位置的最低点bug坐标

        //Traits::Point testP1(-23.8062,-7.29975,30.2937);
        Traits::Point testP1(-2.93307,   32.473,   63.603);
        Traits::Point testP2(2.85521,  -2.13063,  9.61694); //刺背龙右边牙齿  v 25.112644 2.062984 125.368507
        Traits::Point testP3(2.90581,  1.21281,  9.61715); // head.stl 模型局部最低点的加强点丢失的测试
        Traits::Point testP7(2.679740 ,  0.999256,   12.66791);

        Traits::Point testP4(25.012962, 1.612942, 125.474144); //刺背龙  左边
        Traits::Point testP5(25.112644, 2.062984, 125.368507); //刺背龙  右边
        Traits::Point testP6(20.505314, 2.734534, 120.422424); //刺背龙  侧边牙齿
        bool isTest = false;
        if(Math3DHelper::distance(centerVertP,testP1) < 0.01)
        {
            testP1 = testP1;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP2) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP7) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }
*/


        TreeMy* tree= NULL;
        SupportTip supportTipPre = supportTip;
        bool oldStategy = createTreeStrategy(false,mesh,type,supportTipPre,treeEntityListFilter,treeEntityImfListFilter,treeVec,tree,isNeedDraw);

       }
    processManeger.isNeedInterupWithSave();



    oneTreeHelper.m_idToNodeMapSizeVec.push_back(m_idToNodeMap.size());
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);

    end_timer("ctreat tree time ===");
    start_timer();

    if(isOnlyNeedGroundTree) //只生成落平台的支撑,这个字段没有传入值进来？？？
    {
        std::vector<TreeMy*> treeVecTemp;
        for(auto& tree:treeVec)
        {

            if(tree->isGroundTree)
            {
                treeVecTemp.push_back(tree);
            }
            else
            {
                deleteSingleTree(tree); // 落模型的支撑需要删除，以免影响到后续的手动支撑
            }
        }
        //#pragma omp critical(noConcurrentArea)
        {
        treeVec = treeVecTemp;
        }
    }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);

    /* //link 的法向检测
    for(auto& tree:treeVec)
    {
        Traits::Point linkDownP = tree->leafNodeVec[0]->pre->point;
        Traits::Point linkUpP = tree->leafNodeVec[0]->point;
        Traits::Point dir = linkDownP - linkUpP;
        dir.normalize();
        Traits::Point vertical(0,0,-1);
        float dotValue = Math3DHelper::dotProduct(dir,vertical);
        if(dir[2] >0)
        {
            int supportId = tree->supportId;
            int treeId = tree->treeId;
            dir = dir;
        }
    }
*/

    processManeger.isNeedInterupWithSave();
    mergeTreeFast(treeVec); //暂时关闭进行自测
    processManeger.isNeedInterupWithSave();
    end_timer("mergeTree  time  ===");
    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);


    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipV);
    /*
    for(auto& treeTempEle:m_idToTreeMap) //设置 tree的插入深度
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTempEle.second->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTempEle.second->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTempEle.second->supportId].second;
        }
    }
    */

    //std::vector<TreeMy*> treeConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
    }

    /*
    //test
    TreeEntityList treeEntityListTest;
    for(auto& tree:treeConnectVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,isAdaptivePara,scale,para);
        drawHelper.drawTree(tree,para,supportTreeTri);
        drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityListTest.push_back(std::move(supportTreeTri));
    }
    drawHelper.writeTreeEntityList(treeEntityListTest,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTest.obj");
*/


    start_timer();
    if(crossBarEnable)//加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(m_treeConnectVec,m_idToCrossBarMap); //暂时关闭，自测性能
    }
    processManeger.finishConnectTree();
    processManeger.isNeedInterupWithSave();


    end_timer("connectTree  time ===");
    std::vector<TreeMy*> reinforceTreeV;
    if( isReinforceSingleTreeEnable)
    {

        reinforceSingleTree(mesh,m_treeConnectVec,m_idToCrossBarMap,reinforceTreeV);

        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );

    }
    processManeger.isNeedInterupWithSave();


    for(auto& tree:treeVec)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        {

            if(processManeger.drawTreeIng()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeImf));

    }

    processManeger.isNeedInterupWithSave();

#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityListToModel(treeEntityList,origin_supportModel);
    //MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
#endif
    end_timer("write supportMesh.obj  ===");



    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);

    //CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(m_idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");
    drawHelper.writeCrossBarEntityListToModel(crossBarEntityList,origin_supportModel);
#endif
    end_timer("end drawConnectBranch");


/*
    //手动支撑自测：
    int size = treeConnectVec.size();
    int index = size/2;
    TreeMy* treeTest =  treeConnectVec[index];
    int nodeId = treeTest->jointPointVec[0]->nodeId;
    std::vector<int> deleteTreeVec;
    std::vector<int> deleteCrossbarVec;
    start_timer();
    //delTreeByHandle(nodeId,deleteTreeVec,deleteCrossbarVec);


    Traits::Point trunckPos = treeTest->jointPointVec[0]->point;
    QVector3D trunckPosQ(trunckPos[0] + 2,trunckPos[1] + 2,trunckPos[2]);
    OneTreeMoveHandleEntity entityOut;
    moveTreeConeNodeByHandle(MAIN_MESH,treeTest->treeId,nodeId,trunckPosQ,entityOut);
*/

/*
    int verticalMoveNodeId = treeTest->stickNode->nodeId;
    Traits::Point trunckPos = treeTest->stickNode->point;
    QVector3D trunckPosQ(trunckPos[0],trunckPos[1],trunckPos[2]-4);
    OneTreeMoveHandleEntity entityOut;
    moveTreeSphereNodeByHandle(treeTest->treeId,verticalMoveNodeId, trunckPosQ, entityOut);
*/

/*
    end_timer("deleteOneTree  time ===");
    std::map<int,TreeMy*> idToTreeMap;
    TreeEntityList treeEntityListTemp;
    drawHelper.drawAllTree(m_idToTreeMap,treeEntityListTemp);
    drawHelper.writeTreeEntityList(treeEntityListTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshDeleOnetree.obj");
*/




    //若 bottomPoints 中存在点的坐标值有 nan  值，则生成底阀会失败，高达模型遇到过这种情况
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    if(curConfig.configOld.supportParaBase.enabled ){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;
            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV) //单根支撑加强需要融入底座
        {
            Traits::Point bot = tree->bottomPointVec[0]->point;
            bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeo;
        if(curConfig.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
            m_modelProjectPts = supportBase.getModelProjectPoints();
        }

    }else{
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
        GeomTriangles baseTriGeoEmpty;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeoEmpty;
        //m_baseConfigId = -1; //此处需要斟酌？？？ 没有底阀不是configid 为-1，而是id>0 ,但其中的开关处于关闭
    }
    //if(processManeger.finishBaseGenerate()) processManeger.setStopFlag(true); //底阀都生成完了，再回退就没意义了
    std::cout<<"end supportParaBase "<<std::endl;

    end_timer("end supportParaBase =");
/*
    //添加支撑也需要添加一条操作历史记录，因为存在先手动编辑，再退出，再自动添加添加支撑的操作
    OneStepRecord oneHistoryStep;
    OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));

    for(auto& ele: supportImfOut.treeEntityList)
    {
        TreeMy* tree = m_idToTreeMap[ele.treeId];
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
    }
    for(auto& ele: supportImfOut.crossBarEntityList)
    {
        CrossBarMy* crossBar = m_idToCrossBarMap[ele.id];
        preAfterDataRecord.preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);
        preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);

    }
    preAfterDataRecord.preData.baseGeo = curBaseGeo;
    preAfterDataRecord.afterData.baseGeo = baseTriGeoImf;
    curBaseGeo = baseTriGeoImf;
    redoUndoHelper.pushOneStepToHistory(oneStepRecord);
*/
#ifdef MESH_LOG
        drawHelper.writeSupportBase(baseTriGeo,"D:\\testModels\\Log\\baseTrianglesEntity.obj");
        drawHelper.writeSupportBaseToModel(baseTriGeo,origin_supportModel);
        util::saveToObj(origin_supportModel,"D:\\zyl\\modelData\\supportModelData\\outputData\\origin_supportModel.obj");
#endif





/*  //调查丢失的支撑时可以将此处放开，单根支撑尾部追加id序号。
    for(auto& ele:treeEntityListFilter)
    {
        TreeEntityList treeEntityListFilterTemp;
        treeEntityListFilterTemp.push_back(ele);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter_";
        path += QString::number(ele.treeId)+".obj";
        drawHelper.writeTreeEntityList(treeEntityListFilterTemp,path.toStdString());
    }
    //drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityList(treeEntityListFilter,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter.obj");

    MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode3_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail33_errorCode3_PointVec.obj");

    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode1_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail11_errorCode1_PointVec.obj");
*/


/*  //test
    GeomTriangles coneTest;
    QList<GeomTriangle> originModelTest;
    MyMesh meshConeTestmesh;
    GeomTriangle geoTriTest;
    drawCone( 2,Traits::Point(1,5,2),1, Traits::Point(4,6,10),10,coneTest);
    for(auto& faceTemp: coneTest.faces)
    {
        auto& vert0 = coneTest.vertices[faceTemp[0]];

        auto& vert1 = coneTest.vertices[faceTemp[1]];

        auto& vert2 =  coneTest.vertices[faceTemp[2]];
        geoTriTest.vertex[0] = {vert0[0],vert0[1],vert0[2]};
        geoTriTest.vertex[1] = {vert1[0],vert1[1],vert1[2]};
        geoTriTest.vertex[2] = {vert2[0],vert2[1],vert2[2]};
        originModelTest.push_back(geoTriTest);
    }
    MeshCommonArg::triToMesh(originModelTest,meshConeTestmesh);
    MeshCommonArg::write(meshConeTestmesh,"D:\\zyl\\modelData\\supportModelData\\outputData\\meshConeTestMesh.stl");
*/


    //processManeger.isNeedInterupWithSave();
    //if(processManeger.argSucessEnd()) processManeger.setStopFlag(true);

    for(int i=0;i<oneTreeHelper.m_errcodeTipIdVec.size();i++)
    {
        //qDebug()<<"zyl failTip tipId=="<<oneTreeHelper.m_errcodeTipIdVec[i].first <<" errorCode=="<< oneTreeHelper.m_errcodeTipIdVec[i].second;
    }

    //drawHelper.testDrawPartSphere();
    end_timer("end autoSupport Excute =");
    return true;
}


bool TreeSupportLib::executeAutoSupportFun(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{

#ifdef MESH_LOG
    QList<GeomTriangle> origin_supportModel;
    MeshCommonArg::meshToTri(mesh,origin_supportModel);
#endif
    processManeger.isNeedInterupWithSave();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    bool isOnlyNeedGroundTree = curConfig.configNew._isOnlyNeedGroundTree;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/4;;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);

    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f; //0.5f 和 0.1f 都会导致下巴处只有一根支撑; //2.0f;// 0.5f;  密度为 0.1时 ，支撑点采集反而变少了，调查这个原因？？


    TreeEntityList& treeEntityList = entityList.treeEntityList;
    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;

    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;

    std::vector<SupportTip> supportTipV;

#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculateTipNewMerge(mesh,type,supportTipV);
#else
    modelPtr->caculateTipNew(mesh,type,supportTipV);
#endif
    drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);


    //test
#ifdef NEED_LOG
    std::vector<QVector3D> pointVec;

    for(auto& supportTip:supportTipV)
    {
        pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceTipPoint.obj");
#endif


    std::vector<QVector3D> treeLinePoint;

    int cnt =0;
    int cntsuc = 0;
    int cntfail = 0;
    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityImfListFilter;

    std::vector<TreeMy*> treeVec;

    std::cout<<"supportTipV.size 22 == "<< supportTipV.size() <<std::endl;
    start_timer();
    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
    #pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipV.size();i++)
    {

        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        //资源抢占引发的崩溃也是偶发的，甚至极其偶发的，一定要在代码编写中谨慎对待对并发而言的全局资源
        SupportTip& supportTip = supportTipV[i]; //supportTip 作为全局资源，在传入子函数时需要参数用 const限制，防止并发处理中，子函数对 全局资源不小心做修改
        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域
/*
        if(supportTip.tipId == 81706 )
        {
            int test=0;
            test++;
        }
        Traits::Point centerVertP =supportTip.point;
        //Traits::Point testP1(-1.93635,3.08296,10.3); //boy1模型鞋子位置的最低点bug坐标
        //Traits::Point testP2(-2.92584,3.80802,10.2989);//boy1模型鞋子位置的最低点bug坐标

        //Traits::Point testP1(-23.8062,-7.29975,30.2937);
        Traits::Point testP1(-2.93307,   32.473,   63.603);
        Traits::Point testP2(2.85521,  -2.13063,  9.61694); //刺背龙右边牙齿  v 25.112644 2.062984 125.368507
        Traits::Point testP3(2.90581,  1.21281,  9.61715); // head.stl 模型局部最低点的加强点丢失的测试
        Traits::Point testP7(2.679740 ,  0.999256,   12.66791);

        Traits::Point testP4(25.012962, 1.612942, 125.474144); //刺背龙  左边
        Traits::Point testP5(25.112644, 2.062984, 125.368507); //刺背龙  右边
        Traits::Point testP6(20.505314, 2.734534, 120.422424); //刺背龙  侧边牙齿
        bool isTest = false;
        if(Math3DHelper::distance(centerVertP,testP1) < 0.01)
        {
            testP1 = testP1;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP2) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP7) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }
*/


        TreeMy* tree;
        //if(i==1) continue;
        {
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeImf;
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;// 这种create 一旦成功，涉及到向全局map 中添加数据，这种是否涉及抢占资源
            int res;
            //#pragma omp critical(noConcurrentArea) //注释会崩溃
            {
                //std::lock_guard<std::mutex> locker(m_supportLibMutex);
            res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            }
            // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
            {
                if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
                {
                     isAdaptivePara = false;
                     scale = 1.f;
                     upLinkScale = 1.f;
                     isDecreaseAntiCollision = true;
                    {
                     res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                     }
                }
            }
            if(res == CREATETREE_SUC)
            {
                if(tree->treeId==33386 )
                    tree->treeId = tree->treeId;
                tree->isValid = true;
                tree->supportTip = supportTip; //成功了的支撑点存放入 tree中
                tree->supportId = supportTip.tipId;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                //treeVec.push_back(tree);

                DrawTreePara para;
                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                Traits::Point newBottomPt;
                bool checkRes = false;
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
                //checkRes = false; //放开可以取消二次检测，得到所有支撑
                //if(isTest)
                  //  checkRes = false;
                if( !checkRes)//没有穿模，包括落模型支撑在误差范围内的穿模也时允许的，被认为是没有穿模
                {

                        Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                        tipNormal.normalize();
                        #pragma omp critical(noConcurrentArea)
                        {
                        supportTip.normnal = tipNormal; //supportTip 是全局资源，并发需要加锁
                        }
                        if(!isShortFilter(tree))
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeVec.push_back(tree);
                            }
                        }
                        else
                        {
                            {
                            deleteSingleTree(tree);
                            }
                        }

                }
                else{
                    //落平台的支撑不会出现二次检测穿模，除非前后用的检测的圆分割段数值不同，这会引起误差，导致最初生成时不穿模，二次检测时穿模，有遇到过这个bug.
                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        //#pragma omp critical(noConcurrentArea)
                        {

                            Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                            tipNormal.normalize();
                            #pragma omp critical(noConcurrentArea)
                            {
                            supportTip.normnal = tipNormal;
                            }
                            if(!isShortFilter(tree))
                            {
                                #pragma omp critical(noConcurrentArea)
                                {
                                treeVec.push_back(tree);
                                }
                            }
                            else
                            {
                                deleteSingleTree(tree);
                            }
                        }
                    }
                    else if(filterType == 0 || filterType == 2 ) //落模型支撑误差范围内出现穿模，需要调整位置
                    {
                        //最低性质的点尝试微调，微调不成功的，只有 最低点，最低面，最低线上的支撑继续保留，周围加强支撑照样去除不要
                         //暂时修改为各种性质的支撑点都进行挪动trunck 寻找不穿模的位置
                        if(true|| supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT||supportTip.attr == LOWEST_FACE_POINT||supportTip.attr == LOWEST_VERT_AROUND_POINT||supportTip.attr == LOWEST_LINE_AROUND_POINT )
                        {
                            bool adjustRes;
                            //#pragma omp critical(noConcurrentArea)
                            {
                              adjustRes = adjustTrunck(mesh,tree,para); //只对落模型支撑的穿模做位置 ,
                            }
                            if(!adjustRes)
                            {
                                //缩小支撑后再尝试调整位置
                                float treeShrinkScale = curConfig.configNew._treeShrinkScale;
                                if(tree->wholeScale>treeShrinkScale) //没有发生过缩小的则缩小一次，尝试缩小后再寻找合适的挪动位置
                                {
                                    tree->wholeScale *= treeShrinkScale;
                                    tree->upLinkScale = upLinkScale;
                                    DrawTreePara para;
                                    drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
                                    //#pragma omp critical(noConcurrentArea)
                                    {
                                    adjustRes = adjustTrunck(mesh,tree,para);
                                    }
                                }

                            }
                            if(adjustRes) //最低性质的点也可能微调失败，仍旧会穿模，海贼王模型中确实出现了这种情况
                            {
                                //#pragma omp critical(noConcurrentArea)
                                {

                                    Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                                    tipNormal.normalize();
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                    supportTip.normnal = tipNormal;
                                    }
                                    if(!isShortFilter(tree)) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                    {
                                        #pragma omp critical(noConcurrentArea)
                                        {
                                        treeVec.push_back(tree);
                                        }
                                    }
                                    else
                                    {
                                        deleteSingleTree(tree);
                                    }
                                }
                            }
                            else
                            {
                                //最低点，最低线，最低面的支撑在自适应调整失败后，保留原样生效 ，周围加强点则舍弃不要了
                                if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT || supportTip.attr == LOWEST_FACE_POINT )
                                {
                                    //#pragma omp critical(noConcurrentArea)
                                    {
                                        //最低性质的点，调整还是无法避免穿模，那么仍旧照常添加
                                        if(!isShortFilter(tree)) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                        {
                                            #pragma omp critical(noConcurrentArea)
                                            {
                                            treeVec.push_back(tree);
                                            }
                                        }
                                        else
                                        {
                                            deleteSingleTree(tree);
                                        }
                                    }
                                }
                                else
                                {
                                    tree->isValid = false; //无效支撑可以考虑删除清空掉 ,目前无效支撑会长期保留在 m_idToTreeMap 中，因为不会导入到撤销重做记录中
                                    drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                                    //drawHelper.drawTreeLine(tree, treeLinePoint);
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                        treeEntityListFilter.push_back(std::move(supportTreeTri));
                                        treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                                    }
                                    deleteSingleTree(tree);
                                }

                            }
                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                            //drawHelper.drawTreeLine(tree, treeLinePoint);
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                                treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                            }
                            deleteSingleTree(tree);

                        }
                    }
                    else
                    {
                        tree->isValid = false;
                        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                        //drawHelper.drawTreeLine(tree, treeLinePoint);
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeEntityListFilter.push_back(std::move(supportTreeTri));
                            treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                        }
                        deleteSingleTree(tree);
                    }
                }
            }
            else
            {
                bool isAdaptivePara = false;
                float scale = 1.f;
                float upLinkScale = 1.f;
               // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            }
        }
    }
    processManeger.isNeedInterupWithSave();



    oneTreeHelper.m_idToNodeMapSizeVec.push_back(m_idToNodeMap.size());
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);

    end_timer("ctreat tree time ===");
    start_timer();

    if(isOnlyNeedGroundTree) //只生成落平台的支撑,这个字段没有传入值进来？？？
    {
        std::vector<TreeMy*> treeVecTemp;
        for(auto& tree:treeVec)
        {

            if(tree->isGroundTree)
            {
                treeVecTemp.push_back(tree);
            }
            else
            {
                deleteSingleTree(tree); // 落模型的支撑需要删除，以免影响到后续的手动支撑
            }
        }
        //#pragma omp critical(noConcurrentArea)
        {
        treeVec = treeVecTemp;
        }
    }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);

    /* //link 的法向检测
    for(auto& tree:treeVec)
    {
        Traits::Point linkDownP = tree->leafNodeVec[0]->pre->point;
        Traits::Point linkUpP = tree->leafNodeVec[0]->point;
        Traits::Point dir = linkDownP - linkUpP;
        dir.normalize();
        Traits::Point vertical(0,0,-1);
        float dotValue = Math3DHelper::dotProduct(dir,vertical);
        if(dir[2] >0)
        {
            int supportId = tree->supportId;
            int treeId = tree->treeId;
            dir = dir;
        }
    }
*/

    processManeger.isNeedInterupWithSave();
    mergeTreeFast(treeVec); //暂时关闭进行自测
    processManeger.isNeedInterupWithSave();
    end_timer("mergeTree  time  ===");
    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);


    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipV);
    /*
    for(auto& treeTempEle:m_idToTreeMap) //设置 tree的插入深度
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTempEle.second->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTempEle.second->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTempEle.second->supportId].second;
        }
    }
    */

    //std::vector<TreeMy*> treeConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
    }

    /*
    //test
    TreeEntityList treeEntityListTest;
    for(auto& tree:treeConnectVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,isAdaptivePara,scale,para);
        drawHelper.drawTree(tree,para,supportTreeTri);
        drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityListTest.push_back(std::move(supportTreeTri));
    }
    drawHelper.writeTreeEntityList(treeEntityListTest,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTest.obj");
*/


    start_timer();
    if(crossBarEnable)//加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(m_treeConnectVec,m_idToCrossBarMap); //暂时关闭，自测性能
    }
    processManeger.finishConnectTree();
    processManeger.isNeedInterupWithSave();


    end_timer("connectTree  time ===");
    std::vector<TreeMy*> reinforceTreeV;
    if( isReinforceSingleTreeEnable)
    {

        reinforceSingleTree(mesh,m_treeConnectVec,m_idToCrossBarMap,reinforceTreeV);

        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );

    }
    processManeger.isNeedInterupWithSave();


    for(auto& tree:treeVec)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        {

            if(processManeger.drawTreeIng()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;

        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeImf));

    }

    processManeger.isNeedInterupWithSave();

#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityListToModel(treeEntityList,origin_supportModel);
    //MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
#endif
    end_timer("write supportMesh.obj  ===");



    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);

    //CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(m_idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");
    drawHelper.writeCrossBarEntityListToModel(crossBarEntityList,origin_supportModel);
#endif
    end_timer("end drawConnectBranch");


/*
    //手动支撑自测：
    int size = treeConnectVec.size();
    int index = size/2;
    TreeMy* treeTest =  treeConnectVec[index];
    int nodeId = treeTest->jointPointVec[0]->nodeId;
    std::vector<int> deleteTreeVec;
    std::vector<int> deleteCrossbarVec;
    start_timer();
    //delTreeByHandle(nodeId,deleteTreeVec,deleteCrossbarVec);


    Traits::Point trunckPos = treeTest->jointPointVec[0]->point;
    QVector3D trunckPosQ(trunckPos[0] + 2,trunckPos[1] + 2,trunckPos[2]);
    OneTreeMoveHandleEntity entityOut;
    moveTreeConeNodeByHandle(MAIN_MESH,treeTest->treeId,nodeId,trunckPosQ,entityOut);
*/

/*
    int verticalMoveNodeId = treeTest->stickNode->nodeId;
    Traits::Point trunckPos = treeTest->stickNode->point;
    QVector3D trunckPosQ(trunckPos[0],trunckPos[1],trunckPos[2]-4);
    OneTreeMoveHandleEntity entityOut;
    moveTreeSphereNodeByHandle(treeTest->treeId,verticalMoveNodeId, trunckPosQ, entityOut);
*/

/*
    end_timer("deleteOneTree  time ===");
    std::map<int,TreeMy*> idToTreeMap;
    TreeEntityList treeEntityListTemp;
    drawHelper.drawAllTree(m_idToTreeMap,treeEntityListTemp);
    drawHelper.writeTreeEntityList(treeEntityListTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshDeleOnetree.obj");
*/




    //若 bottomPoints 中存在点的坐标值有 nan  值，则生成底阀会失败，高达模型遇到过这种情况
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    if(curConfig.configOld.supportParaBase.enabled ){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;
            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV) //单根支撑加强需要融入底座
        {
            Traits::Point bot = tree->bottomPointVec[0]->point;
            bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeo;
        if(curConfig.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
            m_modelProjectPts = supportBase.getModelProjectPoints();
        }

    }else{
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
        GeomTriangles baseTriGeoEmpty;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeoEmpty;
        //m_baseConfigId = -1; //此处需要斟酌？？？ 没有底阀不是configid 为-1，而是id>0 ,但其中的开关处于关闭
    }
    //if(processManeger.finishBaseGenerate()) processManeger.setStopFlag(true); //底阀都生成完了，再回退就没意义了
    std::cout<<"end supportParaBase "<<std::endl;

    end_timer("end supportParaBase =");
/*
    //添加支撑也需要添加一条操作历史记录，因为存在先手动编辑，再退出，再自动添加添加支撑的操作
    OneStepRecord oneHistoryStep;
    OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));

    for(auto& ele: supportImfOut.treeEntityList)
    {
        TreeMy* tree = m_idToTreeMap[ele.treeId];
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
    }
    for(auto& ele: supportImfOut.crossBarEntityList)
    {
        CrossBarMy* crossBar = m_idToCrossBarMap[ele.id];
        preAfterDataRecord.preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);
        preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);

    }
    preAfterDataRecord.preData.baseGeo = curBaseGeo;
    preAfterDataRecord.afterData.baseGeo = baseTriGeoImf;
    curBaseGeo = baseTriGeoImf;
    redoUndoHelper.pushOneStepToHistory(oneStepRecord);
*/
#ifdef MESH_LOG
        drawHelper.writeSupportBase(baseTriGeo,"D:\\testModels\\Log\\baseTrianglesEntity.obj");
        drawHelper.writeSupportBaseToModel(baseTriGeo,origin_supportModel);
        util::saveToObj(origin_supportModel,"D:\\zyl\\modelData\\supportModelData\\outputData\\origin_supportModel.obj");
#endif





/*  //调查丢失的支撑时可以将此处放开，单根支撑尾部追加id序号。
    for(auto& ele:treeEntityListFilter)
    {
        TreeEntityList treeEntityListFilterTemp;
        treeEntityListFilterTemp.push_back(ele);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter_";
        path += QString::number(ele.treeId)+".obj";
        drawHelper.writeTreeEntityList(treeEntityListFilterTemp,path.toStdString());
    }
    //drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityList(treeEntityListFilter,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter.obj");

    MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode3_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail33_errorCode3_PointVec.obj");

    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode1_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail11_errorCode1_PointVec.obj");
*/


/*  //test
    GeomTriangles coneTest;
    QList<GeomTriangle> originModelTest;
    MyMesh meshConeTestmesh;
    GeomTriangle geoTriTest;
    drawCone( 2,Traits::Point(1,5,2),1, Traits::Point(4,6,10),10,coneTest);
    for(auto& faceTemp: coneTest.faces)
    {
        auto& vert0 = coneTest.vertices[faceTemp[0]];

        auto& vert1 = coneTest.vertices[faceTemp[1]];

        auto& vert2 =  coneTest.vertices[faceTemp[2]];
        geoTriTest.vertex[0] = {vert0[0],vert0[1],vert0[2]};
        geoTriTest.vertex[1] = {vert1[0],vert1[1],vert1[2]};
        geoTriTest.vertex[2] = {vert2[0],vert2[1],vert2[2]};
        originModelTest.push_back(geoTriTest);
    }
    MeshCommonArg::triToMesh(originModelTest,meshConeTestmesh);
    MeshCommonArg::write(meshConeTestmesh,"D:\\zyl\\modelData\\supportModelData\\outputData\\meshConeTestMesh.stl");
*/


    //processManeger.isNeedInterupWithSave();
    //if(processManeger.argSucessEnd()) processManeger.setStopFlag(true);

    for(int i=0;i<oneTreeHelper.m_errcodeTipIdVec.size();i++)
    {
        //qDebug()<<"zyl failTip tipId=="<<oneTreeHelper.m_errcodeTipIdVec[i].first <<" errorCode=="<< oneTreeHelper.m_errcodeTipIdVec[i].second;
    }

    //drawHelper.testDrawPartSphere();
    end_timer("end autoSupport Excute =");
    return true;
}
//实在最终得到一截小柱子失败后还可以用老的策略再执行一次，这样至少有个最终跟老的方案一样的补救措施。 createOneTreeUpdateNew 生成，生成失败则特定的返回值转为一截支撑，一截支撑失败则老策略补救，createOneTreeUpdateNew失败返回其他特定值时的情况则老策略补救。
bool TreeSupportLib::createTreeStrategyUpdate(bool isPreview,MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTip, TreeEntityList& treeEntityListFilter,TreeEntityListImf& treeEntityImfListFilter,std::vector<TreeMy*>& treeVec,TreeMy*& tree,bool isNeedDraw)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    //TreeMy* tree;
    //if (supportTip.tipId == 189180)
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        bool isDecreaseAntiCollision = false;// 这种create 一旦成功，涉及到向全局map 中添加数据，这种是否涉及抢占资源
        int res = CREATEVT_OTHER_FAILERROR;
        //#pragma omp critical(noConcurrentArea) //注释会崩溃
        {
            //std::lock_guard<std::mutex> locker(m_supportLibMutex);
        SupportTip supportTipPre = supportTip;
        res = oneTreeHelper.createOneTreeUpdateNew(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
        if(res != CREATETREE_SUC && false) //去除避障距离，保证最低点一定有支撑  LiuMangXing.stl NiuMoWang.stl 发现需要这个策略才能不丢支撑
        {
            if(supportTipPre.attr == LOWEST_VERT_POINT || supportTipPre.attr == LOWEST_FACE_POINT || supportTipPre.attr == LOWEST_LINE_POINT)
            {
                 isAdaptivePara = false;
                 scale = 1.f;
                 upLinkScale = 1.f;
                 isDecreaseAntiCollision = true;
                {
                    SupportTip supportTipPre = supportTip;
                     res = oneTreeHelper.createOneTreeUpdateNew(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                     if( res == CREATETREE_SUC)
                     {
                          supportTip = supportTipPre;
                     }
                 }
            }
        }
        if(res==CREATEVT_UPLINK_SEARCH_COLLSION || res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK|| res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK ||res==CREATEVT_UPLINK_COLL_ISINSEGMENT)
         {
             isAdaptivePara = false;
             scale = 1.f;
             upLinkScale = 1.f;
             isDecreaseAntiCollision = false;
             SupportTip supportTipPre = supportTip;
             //res = oneTreeHelper.createOneTreeUpdateNew(mesh,SEATCH_HALFUPLINK_TREE,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
             if( false && res == CREATETREE_SUC) //关闭0.5*uplink, createOneTreeUpdateNew 生成失败则直接转为一截支撑，如果一截支撑再失败就用老的策略补救
             {
                 //tree->isSmallPillar = true;
                 tree->treeAttr = RETROGRADE;
                 if(tree->treeChildAttr != RETROGRADE_LINE)
                    tree->treeChildAttr = RETROGRADE_HALF_UPLINK;
                  supportTip = supportTipPre;
             }
             else
             {

                 isAdaptivePara = false;
                 scale = 1.f;
                 upLinkScale = 1.f;
                 isDecreaseAntiCollision = false;
                 SupportTip supportTipPre = supportTip;
                 res = oneTreeHelper.createOneTree_OneLine(mesh,SEARCH_SMALL_PILLAR_TREE,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                 if(res == CREATETREE_SUC)
                 {
                     tree->treeAttr = RETROGRADE;
                     if(tree->treeChildAttr != RETROGRADE_LINE)
                        tree->treeChildAttr = RETROGRADE_LINE;
                      supportTip = supportTipPre;
                 }
                 else if(true)
                 {  //新增的补救方案，用老的方案再去生成一次,暂时关闭补救
                     isAdaptivePara = false;
                     scale = 1.f;
                     upLinkScale = 1.f;
                     isDecreaseAntiCollision = false;
                     SupportTip supportTipPre = supportTip;
                     bool isSuccess = createTreeStrategy(isPreview,mesh,type,supportTipPre,treeEntityListFilter,treeEntityImfListFilter,treeVec,tree,isNeedDraw);
                     if(isSuccess)
                     {
                         supportTip = supportTipPre;
                         res = CREATETREE_SUC;
                         return true; //必须return，因为 createTreeStrategy 函数中已经将tree加入了 treeVec，不能再向下二次加入treeVec，否则后续会出奇怪的错误。

                     }
                 }
             }

         }
        else if(res != CREATETREE_SUC)
        {

            isAdaptivePara = false;
            scale = 1.f;
            upLinkScale = 1.f;
            isDecreaseAntiCollision = false;
            SupportTip supportTipPre = supportTip;
            bool isSuccess  = createTreeStrategy(isPreview,mesh,type,supportTipPre,treeEntityListFilter,treeEntityImfListFilter,treeVec,tree,isNeedDraw);
            if(isSuccess)
            {
                supportTip = supportTipPre;
                res = CREATETREE_SUC;
                return true; //必须return，因为 createTreeStrategy 函数中已经将tree加入了 treeVec，不能再向下二次加入treeVec，否则后续会出奇怪的错误。

            }

        }
        }

        // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
        if( false && res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑，这个避障距离减少去补救的方法不可取
        {
            if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
            {
                 isAdaptivePara = false;
                 scale = 1.f;
                 upLinkScale = 1.f;
                 isDecreaseAntiCollision = true;
                {
                     SupportTip supportTipPre = supportTip;
                     res = oneTreeHelper.createOneTreeUpdateNew(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                     if(res==CREATEVT_UPLINK_SEARCH_COLLSION ||res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK|| res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK ||res==CREATEVT_UPLINK_COLL_ISINSEGMENT)
                     {
                         isAdaptivePara = false;
                         scale = 1.f;
                         upLinkScale = 1.f;
                         isDecreaseAntiCollision = true;
                         SupportTip supportTipPre = supportTip;
                         res = oneTreeHelper.createOneTreeUpdateNew(mesh,SEATCH_HALFUPLINK_TREE,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                         if(res == CREATETREE_SUC)
                         {
                             //tree->isSmallPillar = true;
                             tree->treeAttr = RETROGRADE;
                             if(tree->treeChildAttr != RETROGRADE_LINE)
                                tree->treeChildAttr = RETROGRADE_HALF_UPLINK;
                             supportTip = supportTipPre;

                         }
                         else
                         {

                             isAdaptivePara = false;
                             scale = 1.f;
                             upLinkScale = 1.f;
                             isDecreaseAntiCollision = false;
                             SupportTip supportTipPre = supportTip;
                             res = oneTreeHelper.createOneTree_OneLine(mesh,SEARCH_SMALL_PILLAR_TREE,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                             if(res == CREATETREE_SUC)
                             {
                                 tree->treeAttr = RETROGRADE;
                                 if(tree->treeChildAttr != RETROGRADE_LINE)
                                    tree->treeChildAttr = RETROGRADE_LINE;
                                 supportTip = supportTipPre;
                             }
                             else//实在不行用最后的 老的支撑方案去做补救
                             {
                                 isAdaptivePara = false;
                                 scale = 1.f;
                                 upLinkScale = 1.f;
                                 isDecreaseAntiCollision = false;
                                 SupportTip supportTipPre = supportTip;
                                 bool isSuccess  = createTreeStrategy(isPreview,mesh,type,supportTipPre,treeEntityListFilter,treeEntityImfListFilter,treeVec,tree,isNeedDraw);
                                 if(isSuccess)
                                 {
                                     supportTip = supportTipPre;
                                     res = CREATETREE_SUC;
                                     return true; //必须return，因为 createTreeStrategy 函数中已经将tree加入了 treeVec，不能再向下二次加入treeVec，否则后续会出奇怪的错误。

                                 }
                             }

                         }
                     }
                 }
            }
            else
            { //此处不能用老策略，只有那种老策略能生成短小支撑，新策略对于类似竖直墙壁无法生成支撑的情景才用老策略去补救一次。 这样才不至于过分影响性能，此处若用老策略去尝试则会有很多生成支撑本就该失败的点会运行两次，支撑生成耗时会翻倍
                SupportTip supportTipPre = supportTip;
                bool isSuccess = false;
                isSuccess  = createTreeStrategy(isPreview,mesh,type,supportTipPre,treeEntityListFilter,treeEntityImfListFilter,treeVec,tree,isNeedDraw);
                if(isSuccess)
                {
                    supportTip = supportTipPre;
                    res = CREATETREE_SUC;
                    return true; //必须return，因为 createTreeStrategy 函数中已经将tree加入了 treeVec，不能再向下二次加入treeVec，否则后续会出奇怪的错误。
                }
            }
        }
        if(res == CREATETREE_SUC)
        {
            if(tree->treeId==215787 )
                tree->treeId = tree->treeId;
            tree->isValid = true;
            tree->supportTip = supportTip; //成功了的支撑点存放入 tree中
            tree->supportId = supportTip.tipId;
            tree->isAdaptivePara = isAdaptivePara;
            tree->wholeScale = scale;
            tree->upLinkScale = upLinkScale;
            //treeVec.push_back(tree);

            DrawTreePara para;
            drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

            int filterType = -1;
            Traits::Point newBottomPt;
            bool checkRes = false;
            float trunckLen = Math3DHelper::distance(tree->stickNode->point,tree->jointPointVec[0]->point);
            if(trunckLen < 1e-2) //一截的小柱子
                checkRes = false;
            else
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ; //二次检测也需要重写？？？
            //checkRes = false; //放开可以取消二次检测，得到所有支撑
            //if(isTest)
              //  checkRes = false;
            if( !checkRes)//没有穿模，包括落模型支撑在误差范围内的穿模也时允许的，被认为是没有穿模
            {

                    Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                    tipNormal.normalize();
                    #pragma omp critical(noConcurrentArea)
                    {
                    supportTip.normnal = tipNormal; //supportTip 是全局资源，并发需要加锁
                    }
                    if(!isShortFilter(tree) || false) //|| false 测试一截支撑短小支撑的过滤问题
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                            {
                                int test=0;
                                test++;
                            }
                           // if (tree->supportId == 195663)
                               // if (tree->treeChildAttr == RETROGRADE_LINE)
                            treeVec.push_back(tree);
                            return true;

                        }
                    }
                    else
                    {
                        {
                        deleteSingleTree(tree,isPreview);
                        }
                    }

            }
            else{
                //落平台的支撑不会出现二次检测穿模，除非前后用的检测的圆分割段数值不同，这会引起误差，导致最初生成时不穿模，二次检测时穿模，有遇到过这个bug.
                if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                {
                    tree->bottomPointVec[0]->point = newBottomPt;
                    tree->treeAttr = RETROGRADE;
                    //#pragma omp critical(noConcurrentArea)
                    {

                        Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                        tipNormal.normalize();
                        #pragma omp critical(noConcurrentArea)
                        {
                        supportTip.normnal = tipNormal;
                        }
                        if(!isShortFilter(tree) || true)
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                                if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                                {
                                    int test=0;
                                    test++;
                                }
                                //f (tree->supportId == 195663)
                                   // if (tree->treeChildAttr == RETROGRADE_LINE)
                            treeVec.push_back(tree);
                            return true;
                            }
                        }
                        else
                        {
                            deleteSingleTree(tree,isPreview);
                        }
                    }
                }
                else if(filterType == 0 || filterType == 2 ) //落模型支撑误差范围内出现穿模，需要调整位置
                {
                    //最低性质的点尝试微调，微调不成功的，只有 最低点，最低面，最低线上的支撑继续保留，周围加强支撑照样去除不要
                     //暂时修改为各种性质的支撑点都进行挪动trunck 寻找不穿模的位置
                    if(true|| supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT||supportTip.attr == LOWEST_FACE_POINT||supportTip.attr == LOWEST_VERT_AROUND_POINT||supportTip.attr == LOWEST_LINE_AROUND_POINT )
                    {
                        bool adjustRes;
                        //#pragma omp critical(noConcurrentArea)
                        {
                          adjustRes = adjustTrunckUpdate(mesh,tree,para); //只对落模型支撑的穿模做位置 ,
                        }
                        //adjustRes = true;
                        if(!adjustRes)
                        {
                            //缩小支撑后再尝试调整位置
                            float treeShrinkScale = curConfig.configNew._treeShrinkScale;
                            if(tree->wholeScale>treeShrinkScale) //没有发生过缩小的则缩小一次，尝试缩小后再寻找合适的挪动位置
                            {
                                tree->wholeScale *= treeShrinkScale;
                                tree->upLinkScale = upLinkScale;
                                DrawTreePara para;
                                drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
                                //#pragma omp critical(noConcurrentArea)
                                {
                                adjustRes = adjustTrunckUpdate(mesh,tree,para);
                                }
                            }

                        }
                        if(adjustRes) //最低性质的点也可能微调失败，仍旧会穿模，海贼王模型中确实出现了这种情况
                        {
                            //#pragma omp critical(noConcurrentArea)
                            {

                                Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                                tipNormal.normalize();
                                #pragma omp critical(noConcurrentArea)
                                {
                                supportTip.normnal = tipNormal;
                                }
                                if(!isShortFilter(tree) || true) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                {
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                        if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                                        {
                                            int test=0;
                                            test++;
                                        }
                                       // if (tree->supportId == 195663)
                                          //  if (tree->treeChildAttr == RETROGRADE_LINE)
                                    treeVec.push_back(tree);
                                    return true;
                                    }
                                }
                                else
                                {
                                    deleteSingleTree(tree,isPreview);
                                }
                            }
                        }
                        else
                        {
                            //最低点，最低线，最低面的支撑在自适应调整失败后，保留原样生效 ，周围加强点则舍弃不要了
                            if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT || supportTip.attr == LOWEST_FACE_POINT )
                            {
                                //#pragma omp critical(noConcurrentArea)
                                {
                                    //最低性质的点，调整还是无法避免穿模，那么仍旧照常添加
                                    if(!isShortFilter(tree) || true) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                    {
                                        #pragma omp critical(noConcurrentArea)
                                        {
                                            if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                                            {
                                                int test=0;
                                                test++;
                                            }
                                            //if (tree->supportId == 195663)
                                               // if (tree->treeChildAttr == RETROGRADE_LINE)
                                            treeVec.push_back(tree);
                                            return true;
                                        }
                                    }
                                    else
                                    {
                                        deleteSingleTree(tree,isPreview);
                                    }
                                }
                            }
                            else
                            {
                                tree->isValid = false; //无效支撑可以考虑删除清空掉 ,目前无效支撑会长期保留在 m_idToTreeMap 中，因为不会导入到撤销重做记录中
                                drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                                //drawHelper.drawTreeLine(tree, treeLinePoint);
                                #pragma omp critical(noConcurrentArea)
                                {
                                    treeEntityListFilter.push_back(std::move(supportTreeTri));
                                    treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                                }
                                deleteSingleTree(tree,isPreview);
                            }

                        }
                    }
                    else
                    {
                        tree->isValid = false;

                        drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                        //drawHelper.drawTreeLine(tree, treeLinePoint);
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeEntityListFilter.push_back(std::move(supportTreeTri));
                            treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                        }
                        deleteSingleTree(tree,isPreview);

                    }
                }
                else
                {
                    tree->isValid = false;
                    drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                    //drawHelper.drawTreeLine(tree, treeLinePoint);
                    #pragma omp critical(noConcurrentArea)
                    {
                        treeEntityListFilter.push_back(std::move(supportTreeTri));
                        treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                    }
                    deleteSingleTree(tree,isPreview);
                }
            }
        }
        else
        {
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
           // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

        }
    }
    return false;

}
bool TreeSupportLib::createTreeStrategy(bool isPreview,MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTip,TreeEntityList& treeEntityListFilter,TreeEntityListImf& treeEntityImfListFilter,std::vector<TreeMy*>& treeVec,TreeMy*& tree,bool isNeedDraw)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    //TreeMy* tree;
    //if(i==1) continue;
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        bool isDecreaseAntiCollision = false;// 这种create 一旦成功，涉及到向全局map 中添加数据，这种是否涉及抢占资源
        int res;
        //#pragma omp critical(noConcurrentArea) //注释会崩溃
        {
            //std::lock_guard<std::mutex> locker(m_supportLibMutex);
        res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
        }
        // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
        if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
        {
            if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
            {
                 isAdaptivePara = false;
                 scale = 1.f;
                 upLinkScale = 1.f;
                 isDecreaseAntiCollision = true;
                {
                 res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                 }
            }
        }
        if(res == CREATETREE_SUC)
        {
            if(tree->treeId==33386 )
                tree->treeId = tree->treeId;
            tree->isValid = true;
            tree->supportTip = supportTip; //成功了的支撑点存放入 tree中
            tree->supportId = supportTip.tipId;
            tree->isAdaptivePara = isAdaptivePara;
            tree->wholeScale = scale;
            tree->upLinkScale = upLinkScale;
            //treeVec.push_back(tree);

            DrawTreePara para;
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

            int filterType = -1;
            Traits::Point newBottomPt;
            bool checkRes = false;
            checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
            //checkRes = false; //放开可以取消二次检测，得到所有支撑
            //if(isTest)
             //checkRes = false;
            if( !checkRes)//没有穿模，包括落模型支撑在误差范围内的穿模也时允许的，被认为是没有穿模
            {

                    Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                    tipNormal.normalize();
                    #pragma omp critical(noConcurrentArea)
                    {
                    supportTip.normnal = tipNormal; //supportTip 是全局资源，并发需要加锁
                    }
                    if(!isShortFilter(tree))
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeVec.push_back(tree);
                            return true;
                        }
                    }
                    else
                    {
                        {
                        deleteSingleTree(tree,isPreview);
                        }
                    }

            }
            else{
                //落平台的支撑不会出现二次检测穿模，除非前后用的检测的圆分割段数值不同，这会引起误差，导致最初生成时不穿模，二次检测时穿模，有遇到过这个bug.
                if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                {
                    tree->bottomPointVec[0]->point = newBottomPt;
                    tree->treeAttr = RETROGRADE;
                    //#pragma omp critical(noConcurrentArea)
                    {

                        Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                        tipNormal.normalize();
                        #pragma omp critical(noConcurrentArea)
                        {
                        supportTip.normnal = tipNormal;
                        }
                        if(!isShortFilter(tree))
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                            treeVec.push_back(tree);
                            return true;
                            }
                        }
                        else
                        {
                            deleteSingleTree(tree,isPreview);
                        }
                    }
                }
                else if(filterType == 0 || filterType == 2 ) //落模型支撑误差范围内出现穿模，需要调整位置
                {
                    //最低性质的点尝试微调，微调不成功的，只有 最低点，最低面，最低线上的支撑继续保留，周围加强支撑照样去除不要
                     //暂时修改为各种性质的支撑点都进行挪动trunck 寻找不穿模的位置
                    if(true|| supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT||supportTip.attr == LOWEST_FACE_POINT||supportTip.attr == LOWEST_VERT_AROUND_POINT||supportTip.attr == LOWEST_LINE_AROUND_POINT )
                    {
                        bool adjustRes;
                        //#pragma omp critical(noConcurrentArea)
                        {
                          adjustRes = adjustTrunck(mesh,tree,para); //只对落模型支撑的穿模做位置 ,
                        }
                        if(!adjustRes)
                        {
                            //缩小支撑后再尝试调整位置
                            float treeShrinkScale = curConfig.configNew._treeShrinkScale;
                            if(tree->wholeScale>treeShrinkScale) //没有发生过缩小的则缩小一次，尝试缩小后再寻找合适的挪动位置
                            {
                                tree->wholeScale *= treeShrinkScale;
                                tree->upLinkScale = upLinkScale;
                                DrawTreePara para;
                                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
                                //#pragma omp critical(noConcurrentArea)
                                {
                                adjustRes = adjustTrunck(mesh,tree,para);
                                }
                            }

                        }
                        if(adjustRes) //最低性质的点也可能微调失败，仍旧会穿模，海贼王模型中确实出现了这种情况
                        {
                            //#pragma omp critical(noConcurrentArea)
                            {

                                Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                                tipNormal.normalize();
                                #pragma omp critical(noConcurrentArea)
                                {
                                supportTip.normnal = tipNormal;
                                }
                                if(!isShortFilter(tree)) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                {
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                    treeVec.push_back(tree);
                                    return true;
                                    }
                                }
                                else
                                {
                                    deleteSingleTree(tree,isPreview);
                                }
                            }
                        }
                        else
                        {
                            //最低点，最低线，最低面的支撑在自适应调整失败后，保留原样生效 ，周围加强点则舍弃不要了
                            if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT || supportTip.attr == LOWEST_FACE_POINT )
                            {
                                //#pragma omp critical(noConcurrentArea)
                                {
                                    //最低性质的点，调整还是无法避免穿模，那么仍旧照常添加
                                    if(!isShortFilter(tree)) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                    {
                                        #pragma omp critical(noConcurrentArea)
                                        {
                                        treeVec.push_back(tree);
                                        return true;
                                        }
                                    }
                                    else
                                    {
                                        deleteSingleTree(tree,isPreview);
                                    }
                                }
                            }
                            else
                            {
                                tree->isValid = false; //无效支撑可以考虑删除清空掉 ,目前无效支撑会长期保留在 m_idToTreeMap 中，因为不会导入到撤销重做记录中
                                drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                                //drawHelper.drawTreeLine(tree, treeLinePoint);
                                #pragma omp critical(noConcurrentArea)
                                {
                                    treeEntityListFilter.push_back(std::move(supportTreeTri));
                                    treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                                }
                                deleteSingleTree(tree,isPreview);
                            }

                        }
                    }
                    else
                    {
                        tree->isValid = false;

                        drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                        //drawHelper.drawTreeLine(tree, treeLinePoint);
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeEntityListFilter.push_back(std::move(supportTreeTri));
                            treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                        }
                        deleteSingleTree(tree,isPreview);

                    }
                }
                else
                {
                    tree->isValid = false;
                    drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                    //drawHelper.drawTreeLine(tree, treeLinePoint);
                    #pragma omp critical(noConcurrentArea)
                    {
                        treeEntityListFilter.push_back(std::move(supportTreeTri));
                        treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                    }
                    deleteSingleTree(tree,isPreview);
                }
            }
        }
        else
        {
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
           // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

        }
    }
    return false;
}
bool TreeSupportLib::executeAutoSupportFunStrategyCompare(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{
#ifdef MESH_LOG
    QList<GeomTriangle> origin_supportModel;
    MeshCommonArg::meshToTri(mesh,origin_supportModel);
    QList<GeomTriangle> strategyResModel;
#endif
    processManeger.isNeedInterupWithSave();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    bool isOnlyNeedGroundTree = curConfig.configNew._isOnlyNeedGroundTree;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/4;;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);

    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f; //0.5f 和 0.1f 都会导致下巴处只有一根支撑; //2.0f;// 0.5f;  密度为 0.1时 ，支撑点采集反而变少了，调查这个原因？？


    TreeEntityList& treeEntityList = entityList.treeEntityList;
    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;

    TreeEntityList treeEntityListCompareRes;
    TreeEntityListImf treeEntityListImfCompareRes;
    TreeEntityList treeEntityListCompareResTemp;
    TreeEntityListImf treeEntityListImfCompareResTemp;

    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;

    std::vector<SupportTip> supportTipV;

#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculateTipNewMerge(mesh,type,supportTipV);
#else
    modelPtr->caculateTipNew(mesh,type,supportTipV);
#endif
    drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);


    //test
#ifdef NEED_LOG
    std::vector<QVector3D> pointVec;

    for(auto& supportTip:supportTipV)
    {
        pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceTipPoint.obj");
#endif


    std::vector<QVector3D> treeLinePoint;

    int cnt =0;
    int cntsuc = 0;
    int cntfail = 0;
    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityImfListFilter;

    std::vector<TreeMy*> treeVec;
    std::vector<TreeMy*> treeVecCompareRes;
    std::vector<TreeMy*> treeVecCompareResNewStrategy;

    std::cout<<"supportTipV.size 22 == "<< supportTipV.size() <<std::endl;
    start_timer();
    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
    #pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipV.size();i++)
    {

        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        //资源抢占引发的崩溃也是偶发的，甚至极其偶发的，一定要在代码编写中谨慎对待对并发而言的全局资源
        SupportTip& supportTip = supportTipV[i]; //supportTip 作为全局资源，在传入子函数时需要参数用 const限制，防止并发处理中，子函数对 全局资源不小心做修改
        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域

       // if(supportTip.tipId == 24478 || supportTip.tipId == 24403 || supportTip.tipId == 24378) //treeId== 195967  tipId== 189316   //treeId== 195745  tipId== 188714 支撑变形
        if (supportTip.tipId == 307530 )
        {//438091  tipId== 432410 穿模  treeId== 6757  tipId== 6502
            int test=0;
            test++;
        }
        Traits::Point centerVertP =supportTip.point;
        //Traits::Point testP1(-1.93635,3.08296,10.3); //boy1模型鞋子位置的最低点bug坐标
        //Traits::Point testP2(-2.92584,3.80802,10.2989);//boy1模型鞋子位置的最低点bug坐标

        //Traits::Point testP1(-23.8062,-7.29975,30.2937);
        Traits::Point testP1(12.3226213,  14.0969324,  135.750488); //用坐标进入断点，可以一次打开应用程序，多次重复测试，而用id 进入断点则测试完一次就需要关闭重启应用。
        Traits::Point testP2(7.46429300, -0.352851003, 140.468079); //刺背龙右边牙齿  v 25.112644 2.062984 125.368507
        Traits::Point testP3(-53.3962975, -32.3703346,  130.874298); // head.stl 模型局部最低点的加强点丢失的测试
        Traits::Point testP7(4.15787458 ,  9.13317776,   14.1027727);

        Traits::Point testP4(-7.51772118,
                             7.85787344,
                             87.0233383); //刺背龙  左边
        Traits::Point testP5(25.112644, 2.062984, 125.368507); //刺背龙  右边
        Traits::Point testP6(20.505314, 2.734534, 120.422424); //刺背龙  侧边牙齿
        bool isTest = false;
        if(Math3DHelper::distance(centerVertP,testP1) < 0.01)
        {
            testP1 = testP1;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP2) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP3) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }
        if (Math3DHelper::distance(centerVertP, testP7) < 0.01)  //高达.stl  这个模型丢失了这个支撑
        {
            testP2 = testP2;
            isTest = true;
        }
        if (Math3DHelper::distance(centerVertP, testP4) < 0.01)  //高达.stl  这个模型丢失了这个支撑
        {
            testP2 = testP2;
            isTest = true;
        }
        TreeMy* treeOldStategy = NULL;
        TreeMy* treeUpdateStategy = NULL;
        SupportTip supportTipPre = supportTip;
        bool oldStategy = createTreeStrategy(false,mesh,type,supportTipPre,treeEntityListFilter,treeEntityImfListFilter,treeVec,treeOldStategy,isNeedDraw);

        if( oldStategy)
        {   //createTreeStrategy 会自适应调整 supportTip 的normal ，从而影响 createTreeStrategyUpdate 的生成。
            SupportTip supportTipPre = supportTip;
            bool updateStategy = createTreeStrategyUpdate(false,mesh,type, supportTipPre,treeEntityListFilter,treeEntityImfListFilter,treeVec,treeUpdateStategy,isNeedDraw);
            if(!updateStategy) //老的策略成功生成，新的策略生成失败，这是不允许的，需要对比找出原因
            {
                treeVecCompareRes.push_back(treeOldStategy);
            }
            else
            {
                if(false && isShortFilter(treeUpdateStategy)) //老的策略生成成功且不是被过滤的短小支撑，新策略生成的却是短小支撑，那么打印这类支撑进行评估。
                {
                    treeVecCompareRes.push_back(treeOldStategy);
                    treeVecCompareResNewStrategy.push_back(treeUpdateStategy);
                }
                //if (Math3DHelper::distance(centerVertP, testP4) < 0.01)  //高达.stl  这个模型丢失了这个支撑,调整后成功生成
                {
                   // treeVecCompareResNewStrategy.push_back(treeUpdateStategy); //调整 createTreeStrategyUpdate 后得到的成功的支撑输出
                }
            }
        }
    }


    if(false) //关闭归并
    {
        processManeger.isNeedInterupWithSave();
        mergeTreeFastUpdate(treeVec); //暂时关闭进行自测
        processManeger.isNeedInterupWithSave();
        end_timer("mergeTree  time  ===");
        if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);
    }


    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipV);
    /*
    for(auto& treeTempEle:m_idToTreeMap) //设置 tree的插入深度
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTempEle.second->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTempEle.second->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTempEle.second->supportId].second;
        }
    }
    */

    //std::vector<TreeMy*> treeConnectVec;
    for(auto& tree:treeVec)
    {
        if(tree->supportId == 189316 ) //treeId== 195967  tipId== 189316
        {
            int test=0;
            test++;
        }
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
    }

    /*
    //test
    TreeEntityList treeEntityListTest;
    for(auto& tree:treeConnectVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,isAdaptivePara,scale,para);
        drawHelper.drawTreeUpdate(tree,para,supportTreeTri);
        drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityListTest.push_back(std::move(supportTreeTri));
    }
    drawHelper.writeTreeEntityList(treeEntityListTest,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTest.obj");
*/


    start_timer();
    if(false && crossBarEnable)//加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(m_treeConnectVec,m_idToCrossBarMap); //暂时关闭，自测性能
    }
    processManeger.finishConnectTree();
    processManeger.isNeedInterupWithSave();


    end_timer("connectTree  time ===");
    std::vector<TreeMy*> reinforceTreeV;
    if(false && isReinforceSingleTreeEnable)
    {

        reinforceSingleTree(mesh,m_treeConnectVec,m_idToCrossBarMap,reinforceTreeV);

        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );

    }
    processManeger.isNeedInterupWithSave();


    for(auto& tree:treeVec)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        {

            if(processManeger.drawTreeIng()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;

        if (tree->supportId == 24366)
        {
            tree = tree;
        }
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeImf));

    }

    for(auto& tree:treeVecCompareRes)
    {

        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;

        if (tree->supportId == 24366)
        {
            tree = tree;
        }
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityListCompareRes.push_back(std::move(supportTreeTri));
        treeEntityListImfCompareRes.push_back(std::move(supportTreeImf));

    }
    for(auto& tree:treeVecCompareResNewStrategy)
    {

        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;

        if (tree->supportId == 24366)
        {
            tree = tree;
        }
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityListCompareResTemp.push_back(std::move(supportTreeTri));
        treeEntityListImfCompareResTemp.push_back(std::move(supportTreeImf));

    }

    processManeger.isNeedInterupWithSave();

#ifdef MESH_LOG
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityListToModel(treeEntityList,origin_supportModel);
    //MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    drawHelper.writeTreeEntityList(treeEntityListCompareRes,"D:\\zyl\\modelData\\supportModelData\\outputData\\strategyResModel.obj");
    drawHelper.writeTreeEntityList(treeEntityListCompareResTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\strategyResModelNew.obj");
#endif
    end_timer("write supportMesh.obj  ===");


    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);

    //CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(m_idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");
    drawHelper.writeCrossBarEntityListToModel(crossBarEntityList,origin_supportModel);
#endif
    end_timer("end drawConnectBranch");


/*
    //手动支撑自测：
    int size = treeConnectVec.size();
    int index = size/2;
    TreeMy* treeTest =  treeConnectVec[index];
    int nodeId = treeTest->jointPointVec[0]->nodeId;
    std::vector<int> deleteTreeVec;
    std::vector<int> deleteCrossbarVec;
    start_timer();
    //delTreeByHandle(nodeId,deleteTreeVec,deleteCrossbarVec);


    Traits::Point trunckPos = treeTest->jointPointVec[0]->point;
    QVector3D trunckPosQ(trunckPos[0] + 2,trunckPos[1] + 2,trunckPos[2]);
    OneTreeMoveHandleEntity entityOut;
    moveTreeConeNodeByHandle(MAIN_MESH,treeTest->treeId,nodeId,trunckPosQ,entityOut);
*/

/*
    int verticalMoveNodeId = treeTest->stickNode->nodeId;
    Traits::Point trunckPos = treeTest->stickNode->point;
    QVector3D trunckPosQ(trunckPos[0],trunckPos[1],trunckPos[2]-4);
    OneTreeMoveHandleEntity entityOut;
    moveTreeSphereNodeByHandle(treeTest->treeId,verticalMoveNodeId, trunckPosQ, entityOut);
*/

/*
    end_timer("deleteOneTree  time ===");
    std::map<int,TreeMy*> idToTreeMap;
    TreeEntityList treeEntityListTemp;
    drawHelper.drawAllTree(m_idToTreeMap,treeEntityListTemp);
    drawHelper.writeTreeEntityList(treeEntityListTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshDeleOnetree.obj");
*/




    //若 bottomPoints 中存在点的坐标值有 nan  值，则生成底阀会失败，高达模型遇到过这种情况
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    if(curConfig.configOld.supportParaBase.enabled ){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;
            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV) //单根支撑加强需要融入底座
        {
            Traits::Point bot = tree->bottomPointVec[0]->point;
            bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeo;
        if(curConfig.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
            m_modelProjectPts = supportBase.getModelProjectPoints();
        }

    }else{
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
        GeomTriangles baseTriGeoEmpty;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeoEmpty;
        //m_baseConfigId = -1;
    }
    //if(processManeger.finishBaseGenerate()) processManeger.setStopFlag(true); //底阀都生成完了，再回退就没意义了
    std::cout<<"end supportParaBase "<<std::endl;

    end_timer("end supportParaBase =");
/*
    //添加支撑也需要添加一条操作历史记录，因为存在先手动编辑，再退出，再自动添加添加支撑的操作
    OneStepRecord oneHistoryStep;
    OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));

    for(auto& ele: supportImfOut.treeEntityList)
    {
        TreeMy* tree = m_idToTreeMap[ele.treeId];
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
    }
    for(auto& ele: supportImfOut.crossBarEntityList)
    {
        CrossBarMy* crossBar = m_idToCrossBarMap[ele.id];
        preAfterDataRecord.preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);
        preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);

    }
    preAfterDataRecord.preData.baseGeo = curBaseGeo;
    preAfterDataRecord.afterData.baseGeo = baseTriGeoImf;
    curBaseGeo = baseTriGeoImf;
    redoUndoHelper.pushOneStepToHistory(oneStepRecord);
*/
#ifdef MESH_LOG
        drawHelper.writeSupportBase(baseTriGeo,"D:\\testModels\\Log\\baseTrianglesEntity.obj");
        drawHelper.writeSupportBaseToModel(baseTriGeo,origin_supportModel);
        util::saveToObj(origin_supportModel,"D:\\zyl\\modelData\\supportModelData\\outputData\\origin_supportModel.obj");
#endif





/*  //调查丢失的支撑时可以将此处放开，单根支撑尾部追加id序号。
    for(auto& ele:treeEntityListFilter)
    {
        TreeEntityList treeEntityListFilterTemp;
        treeEntityListFilterTemp.push_back(ele);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter_";
        path += QString::number(ele.treeId)+".obj";
        drawHelper.writeTreeEntityList(treeEntityListFilterTemp,path.toStdString());
    }
    //drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityList(treeEntityListFilter,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter.obj");

    MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode3_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail33_errorCode3_PointVec.obj");

    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode1_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail11_errorCode1_PointVec.obj");
*/


/*  //test
    GeomTriangles coneTest;
    QList<GeomTriangle> originModelTest;
    MyMesh meshConeTestmesh;
    GeomTriangle geoTriTest;
    drawCone( 2,Traits::Point(1,5,2),1, Traits::Point(4,6,10),10,coneTest);
    for(auto& faceTemp: coneTest.faces)
    {
        auto& vert0 = coneTest.vertices[faceTemp[0]];

        auto& vert1 = coneTest.vertices[faceTemp[1]];

        auto& vert2 =  coneTest.vertices[faceTemp[2]];
        geoTriTest.vertex[0] = {vert0[0],vert0[1],vert0[2]};
        geoTriTest.vertex[1] = {vert1[0],vert1[1],vert1[2]};
        geoTriTest.vertex[2] = {vert2[0],vert2[1],vert2[2]};
        originModelTest.push_back(geoTriTest);
    }
    MeshCommonArg::triToMesh(originModelTest,meshConeTestmesh);
    MeshCommonArg::write(meshConeTestmesh,"D:\\zyl\\modelData\\supportModelData\\outputData\\meshConeTestMesh.stl");
*/


    //processManeger.isNeedInterupWithSave();
    //if(processManeger.argSucessEnd()) processManeger.setStopFlag(true);

    for(int i=0;i<oneTreeHelper.m_errcodeTipIdVec.size();i++)
    {
        //qDebug()<<"zyl failTip tipId=="<<oneTreeHelper.m_errcodeTipIdVec[i].first <<" errorCode=="<< oneTreeHelper.m_errcodeTipIdVec[i].second;
    }

    //drawHelper.testDrawPartSphere();
    end_timer("end autoSupport Excute =");
    return true;


}

bool TreeSupportLib::executeAutoSupportFunUpdate(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList,EntityListImf& supportImfOut,bool isNeedDraw)
{

#ifdef MESH_LOG
    QList<GeomTriangle> origin_supportModel;
    MeshCommonArg::meshToTri(mesh,origin_supportModel);
#endif
    processManeger.isNeedInterupWithSave();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    bool isOnlyNeedGroundTree = curConfig.configNew._isOnlyNeedGroundTree;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(curConfig.configOld.supportParaBar.anchorDistance,curConfig.configOld.supportParaBar.borderAnchorDistance)/4;;
    float areaInsideDensity1 = std::max(curConfig.configOld.supportParaBar.anchorDistance,0.6f)/3;
    float areaInsideDensity2 = std::max(curConfig.configOld.supportParaBar.lowestAnchorDistance,0.6f)/3;
    TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = std::min(areaInsideDensity1,areaInsideDensity2);

    //TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity = 0.1f; //0.5f 和 0.1f 都会导致下巴处只有一根支撑; //2.0f;// 0.5f;  密度为 0.1时 ，支撑点采集反而变少了，调查这个原因？？


    TreeEntityList& treeEntityList = entityList.treeEntityList;
    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;

    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    GeomTriangles& baseTriGeoImf= supportImfOut.baseTriGeo;

    std::vector<SupportTip> supportTipV;

#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
    modelPtr->caculateTipNewMerge(mesh,type,supportTipV);
#else
    modelPtr->caculateTipNew(mesh,type,supportTipV);
#endif
    drawHelper.initTreeSupportDrawHelper(&modelPtr->tipSearchHelpler);


    //test
#ifdef NEED_LOG
    std::vector<QVector3D> pointVec;

    for(auto& supportTip:supportTipV)
    {
        pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceTipPoint.obj");
#endif


    std::vector<QVector3D> treeLinePoint;

    int cnt =0;
    int cntsuc = 0;
    int cntfail = 0;
    TreeEntityList treeEntityListFilter;
    TreeEntityListImf treeEntityImfListFilter;

    std::vector<TreeMy*> treeVec;

    std::cout<<"supportTipV.size 22 == "<< supportTipV.size() <<std::endl;
    start_timer();
    std::vector<int> avoidFaceIdV;
    modelPtr->modelMeshPtr->getAvoidFaceIdVec(m_avoidFaceIndexV,avoidFaceIdV);
    #pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipV.size();i++)
    {

        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        //资源抢占引发的崩溃也是偶发的，甚至极其偶发的，一定要在代码编写中谨慎对待对并发而言的全局资源
        SupportTip& supportTip = supportTipV[i]; //supportTip 作为全局资源，在传入子函数时需要参数用 const限制，防止并发处理中，子函数对 全局资源不小心做修改
        if(std::binary_search(avoidFaceIdV.begin(),avoidFaceIdV.end(),supportTip.faceId))
            continue; //支撑点落在需要避开的支撑区域

       // if(supportTip.tipId == 24478 || supportTip.tipId == 24403 || supportTip.tipId == 24378) //treeId== 195967  tipId== 189316   //treeId== 195745  tipId== 188714 支撑变形
        if (supportTip.tipId == 24369 )
        {//438091  tipId== 432410 穿模  treeId== 6757  tipId== 6502
            int test=0;
            test++;
        }
        Traits::Point centerVertP =supportTip.point;
        //Traits::Point testP1(-1.93635,3.08296,10.3); //boy1模型鞋子位置的最低点bug坐标
        //Traits::Point testP2(-2.92584,3.80802,10.2989);//boy1模型鞋子位置的最低点bug坐标

        //Traits::Point testP1(-23.8062,-7.29975,30.2937);
        Traits::Point testP1(-2.93307,   32.473,   63.603);
        Traits::Point testP2(2.85521,  -2.13063,  9.61694); //刺背龙右边牙齿  v 25.112644 2.062984 125.368507
        Traits::Point testP3(2.90581,  1.21281,  9.61715); // head.stl 模型局部最低点的加强点丢失的测试
        Traits::Point testP7(2.679740 ,  0.999256,   12.66791);

        Traits::Point testP4(25.012962, 1.612942, 125.474144); //刺背龙  左边
        Traits::Point testP5(25.112644, 2.062984, 125.368507); //刺背龙  右边
        Traits::Point testP6(20.505314, 2.734534, 120.422424); //刺背龙  侧边牙齿
        bool isTest = false;
        if(Math3DHelper::distance(centerVertP,testP1) < 0.01)
        {
            testP1 = testP1;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP2) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP7) < 0.01)
        {
            testP2 = testP2;
            isTest = true;
        }



        TreeMy* tree;
        //if (supportTip.tipId == 189180)
        {
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeImf;
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;// 这种create 一旦成功，涉及到向全局map 中添加数据，这种是否涉及抢占资源
            int res;
            //#pragma omp critical(noConcurrentArea) //注释会崩溃
            {
                //std::lock_guard<std::mutex> locker(m_supportLibMutex);

            res = oneTreeHelper.createOneTreeUpdate(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
             if(res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK|| res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK||res==CREATEVT_UPLINK_COLL_ISINSEGMENT)
             {
                 isAdaptivePara = false;
                 scale = 1.f;
                 upLinkScale = 1.f;
                 isDecreaseAntiCollision = false;
                 //res = oneTreeHelper.createOneTreeUpdate(mesh,SEATCH_HALFUPLINK_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                 if( false && res == CREATETREE_SUC)
                 {
                     //tree->isSmallPillar = true;
                     tree->treeAttr = RETROGRADE;
                     if(tree->treeChildAttr != RETROGRADE_LINE)
                        tree->treeChildAttr = RETROGRADE_HALF_UPLINK;
                 }
                 else
                 {

                     isAdaptivePara = false;
                     scale = 1.f;
                     upLinkScale = 1.f;
                     isDecreaseAntiCollision = false;
                     res = oneTreeHelper.createOneTree_OneLine(mesh,SEARCH_SMALL_PILLAR_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                     if(res == CREATETREE_SUC)
                     {
                         tree->treeAttr = RETROGRADE;
                         if(tree->treeChildAttr != RETROGRADE_LINE)
                            tree->treeChildAttr = RETROGRADE_LINE;
                     }

                 }

             }
            }
            // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(false && res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
            {
                if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
                {
                     isAdaptivePara = false;
                     scale = 1.f;
                     upLinkScale = 1.f;
                     isDecreaseAntiCollision = true;
                    {
                         res = oneTreeHelper.createOneTreeUpdate(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                         if(res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK|| res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK ||res==CREATEVT_UPLINK_COLL_ISINSEGMENT)
                         {
                             isAdaptivePara = false;
                             scale = 1.f;
                             upLinkScale = 1.f;
                             isDecreaseAntiCollision = true;
                             res = oneTreeHelper.createOneTreeUpdate(mesh,SEATCH_HALFUPLINK_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                             if(res == CREATETREE_SUC)
                             {
                                 //tree->isSmallPillar = true;
                                 tree->treeAttr = RETROGRADE;
                                 if(tree->treeChildAttr != RETROGRADE_LINE)
                                    tree->treeChildAttr = RETROGRADE_HALF_UPLINK;
                             }
                             else
                             {

                                 isAdaptivePara = false;
                                 scale = 1.f;
                                 upLinkScale = 1.f;
                                 isDecreaseAntiCollision = false;
                                 res = oneTreeHelper.createOneTree_OneLine(mesh,SEARCH_SMALL_PILLAR_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                                 if(res == CREATETREE_SUC)
                                 {
                                     tree->treeAttr = RETROGRADE;
                                     if(tree->treeChildAttr != RETROGRADE_LINE)
                                        tree->treeChildAttr = RETROGRADE_LINE;
                                 }

                             }
                         }
                     }
                }
            }
            if(res == CREATETREE_SUC)
            {
                if(tree->treeId==215787 )
                    tree->treeId = tree->treeId;
                tree->isValid = true;
                tree->supportTip = supportTip; //成功了的支撑点存放入 tree中
                tree->supportId = supportTip.tipId;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                //treeVec.push_back(tree);

                DrawTreePara para;
                drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                Traits::Point newBottomPt;
                bool checkRes = false;
                float trunckLen = Math3DHelper::distance(tree->stickNode->point,tree->jointPointVec[0]->point);
                if(trunckLen < 1e-2) //一截的小柱子
                    checkRes = false;
                else
                    checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ; //二次检测也需要重写？？？
                checkRes = false; //放开可以取消二次检测，得到所有支撑
                //if(isTest)
                  //  checkRes = false;
                if( !checkRes)//没有穿模，包括落模型支撑在误差范围内的穿模也时允许的，被认为是没有穿模
                {

                        Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                        tipNormal.normalize();
                        #pragma omp critical(noConcurrentArea)
                        {
                        supportTip.normnal = tipNormal; //supportTip 是全局资源，并发需要加锁
                        }
                        if(!isShortFilter(tree))
                        {
                            #pragma omp critical(noConcurrentArea)
                            {
                                if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                                {
                                    int test=0;
                                    test++;
                                }
                               // if (tree->supportId == 195663)
                                   // if (tree->treeChildAttr == RETROGRADE_LINE)
                                treeVec.push_back(tree);

                            }
                        }
                        else
                        {
                            {
                            deleteSingleTree(tree);
                            }
                        }

                }
                else{
                    //落平台的支撑不会出现二次检测穿模，除非前后用的检测的圆分割段数值不同，这会引起误差，导致最初生成时不穿模，二次检测时穿模，有遇到过这个bug.
                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        //#pragma omp critical(noConcurrentArea)
                        {

                            Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                            tipNormal.normalize();
                            #pragma omp critical(noConcurrentArea)
                            {
                            supportTip.normnal = tipNormal;
                            }
                            if(!isShortFilter(tree))
                            {
                                #pragma omp critical(noConcurrentArea)
                                {
                                    if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                                    {
                                        int test=0;
                                        test++;
                                    }
                                    //f (tree->supportId == 195663)
                                       // if (tree->treeChildAttr == RETROGRADE_LINE)
                                treeVec.push_back(tree);
                                }
                            }
                            else
                            {
                                deleteSingleTree(tree);
                            }
                        }
                    }
                    else if(filterType == 0 || filterType == 2 ) //落模型支撑误差范围内出现穿模，需要调整位置
                    {
                        //最低性质的点尝试微调，微调不成功的，只有 最低点，最低面，最低线上的支撑继续保留，周围加强支撑照样去除不要
                         //暂时修改为各种性质的支撑点都进行挪动trunck 寻找不穿模的位置
                        if(true|| supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT||supportTip.attr == LOWEST_FACE_POINT||supportTip.attr == LOWEST_VERT_AROUND_POINT||supportTip.attr == LOWEST_LINE_AROUND_POINT )
                        {
                            bool adjustRes;
                            //#pragma omp critical(noConcurrentArea)
                            {
                              adjustRes = adjustTrunck(mesh,tree,para); //只对落模型支撑的穿模做位置 ,
                            }
                            if(!adjustRes)
                            {
                                //缩小支撑后再尝试调整位置
                                float treeShrinkScale = curConfig.configNew._treeShrinkScale;
                                if(tree->wholeScale>treeShrinkScale) //没有发生过缩小的则缩小一次，尝试缩小后再寻找合适的挪动位置
                                {
                                    tree->wholeScale *= treeShrinkScale;
                                    tree->upLinkScale = upLinkScale;
                                    DrawTreePara para;
                                    drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
                                    //#pragma omp critical(noConcurrentArea)
                                    {
                                    adjustRes = adjustTrunck(mesh,tree,para);
                                    }
                                }

                            }
                            if(adjustRes) //最低性质的点也可能微调失败，仍旧会穿模，海贼王模型中确实出现了这种情况
                            {
                                //#pragma omp critical(noConcurrentArea)
                                {

                                    Traits::Point tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                                    tipNormal.normalize();
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                    supportTip.normnal = tipNormal;
                                    }
                                    if(!isShortFilter(tree)) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                    {
                                        #pragma omp critical(noConcurrentArea)
                                        {
                                            if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                                            {
                                                int test=0;
                                                test++;
                                            }
                                           // if (tree->supportId == 195663)
                                              //  if (tree->treeChildAttr == RETROGRADE_LINE)
                                        treeVec.push_back(tree);
                                        }
                                    }
                                    else
                                    {
                                        deleteSingleTree(tree);
                                    }
                                }
                            }
                            else
                            {
                                //最低点，最低线，最低面的支撑在自适应调整失败后，保留原样生效 ，周围加强点则舍弃不要了
                                if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT || supportTip.attr == LOWEST_FACE_POINT )
                                {
                                    //#pragma omp critical(noConcurrentArea)
                                    {
                                        //最低性质的点，调整还是无法避免穿模，那么仍旧照常添加
                                        if(!isShortFilter(tree)) //哪怕是最低性质的支撑，短小支撑一样需要被过滤
                                        {
                                            #pragma omp critical(noConcurrentArea)
                                            {
                                                if(tree->supportId == 195663 ) //treeId== 195967  tipId== 189316
                                                {
                                                    int test=0;
                                                    test++;
                                                }
                                                //if (tree->supportId == 195663)
                                                   // if (tree->treeChildAttr == RETROGRADE_LINE)
                                                treeVec.push_back(tree);
                                            }
                                        }
                                        else
                                        {
                                            deleteSingleTree(tree);
                                        }
                                    }
                                }
                                else
                                {
                                    tree->isValid = false; //无效支撑可以考虑删除清空掉 ,目前无效支撑会长期保留在 m_idToTreeMap 中，因为不会导入到撤销重做记录中
                                    drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                                    //drawHelper.drawTreeLine(tree, treeLinePoint);
                                    #pragma omp critical(noConcurrentArea)
                                    {
                                        treeEntityListFilter.push_back(std::move(supportTreeTri));
                                        treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                                    }
                                    deleteSingleTree(tree);
                                }

                            }
                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                            //drawHelper.drawTreeLine(tree, treeLinePoint);
                            #pragma omp critical(noConcurrentArea)
                            {
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                                treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                            }
                            deleteSingleTree(tree);

                        }
                    }
                    else
                    {
                        tree->isValid = false;
                        drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
                        //drawHelper.drawTreeLine(tree, treeLinePoint);
                        #pragma omp critical(noConcurrentArea)
                        {
                            treeEntityListFilter.push_back(std::move(supportTreeTri));
                            treeEntityImfListFilter.push_back(std::move(supportTreeImf));
                        }
                        deleteSingleTree(tree);
                    }
                }
            }
            else
            {
                bool isAdaptivePara = false;
                float scale = 1.f;
                float upLinkScale = 1.f;
               // int res = oneTreeHelper.createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);

            }
        }
    }
    processManeger.isNeedInterupWithSave();



    oneTreeHelper.m_idToNodeMapSizeVec.push_back(m_idToNodeMap.size());
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);

    end_timer("ctreat tree time ===");
    start_timer();
    if(false)
    {
        std::vector<TreeMy*> treeVecTemp;
        for(auto& treeTemp:treeVec)
        {

            if(treeTemp->treeChildAttr == RETROGRADE_LINE  ) //用于观察  RETROGRADE_LINE
            {
                treeVecTemp.push_back(treeTemp);
            }
            else
            {
                deleteSingleTree(treeTemp);
            }
        }
        treeVec.clear();
        treeVec = treeVecTemp;
    }


    if(isOnlyNeedGroundTree) //只生成落平台的支撑,这个字段没有传入值进来？？？
    {
        std::vector<TreeMy*> treeVecTemp;
        for(auto& treeTemp :treeVec)
        {

            if(treeTemp->isGroundTree)
            {
                treeVecTemp.push_back(treeTemp);
            }
            else
            {
                deleteSingleTree(treeTemp); // 落模型的支撑需要删除，以免影响到后续的手动支撑
            }
        }
        //#pragma omp critical(noConcurrentArea)
        {
        treeVec.clear();
        treeVec = treeVecTemp;
        }
    }
    if(processManeger.finishSupportGenerate()) processManeger.setStopFlag(true);

    /* //link 的法向检测
    for(auto& tree:treeVec)
    {
        Traits::Point linkDownP = tree->leafNodeVec[0]->pre->point;
        Traits::Point linkUpP = tree->leafNodeVec[0]->point;
        Traits::Point dir = linkDownP - linkUpP;
        dir.normalize();
        Traits::Point vertical(0,0,-1);
        float dotValue = Math3DHelper::dotProduct(dir,vertical);
        if(dir[2] >0)
        {
            int supportId = tree->supportId;
            int treeId = tree->treeId;
            dir = dir;
        }
    }
*/

    processManeger.isNeedInterupWithSave();
    mergeTreeFastUpdate(treeVec); //暂时关闭进行自测
    processManeger.isNeedInterupWithSave();
    end_timer("mergeTree  time  ===");
    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);


    modelPtr->tipSearchHelpler.calTipThickness(mesh,supportTipV);
    /*
    for(auto& treeTempEle:m_idToTreeMap) //设置 tree的插入深度
    {
        if(modelPtr->tipSearchHelpler.m_tipThicknessMap.find(treeTempEle.second->supportId) != modelPtr->tipSearchHelpler.m_tipThicknessMap.end())
        {
            treeTempEle.second->tipThickNess = modelPtr->tipSearchHelpler.m_tipThicknessMap[treeTempEle.second->supportId].second;
        }
    }
    */

    //std::vector<TreeMy*> treeConnectVec;
    for(auto& tree:treeVec)
    {
        if(tree->supportId == 189316 ) //treeId== 195967  tipId== 189316
        {
            int test=0;
            test++;
        }
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            m_treeConnectVec.push_back(tree);
        }
    }

    /*
    //test
    TreeEntityList treeEntityListTest;
    for(auto& tree:treeConnectVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,isAdaptivePara,scale,para);
        drawHelper.drawTreeUpdate(tree,para,supportTreeTri);
        drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityListTest.push_back(std::move(supportTreeTri));
    }
    drawHelper.writeTreeEntityList(treeEntityListTest,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTest.obj");
*/


    start_timer();
    if(crossBarEnable)//加强支撑与被加强支撑之间也有crossBarEnable控制 crossbar的连接。
    {
        connectTree(m_treeConnectVec,m_idToCrossBarMap); //暂时关闭，自测性能
    }
    processManeger.finishConnectTree();
    processManeger.isNeedInterupWithSave();


    end_timer("connectTree  time ===");
    std::vector<TreeMy*> reinforceTreeV;
    if( isReinforceSingleTreeEnable)
    {

        reinforceSingleTree(mesh,m_treeConnectVec,m_idToCrossBarMap,reinforceTreeV);

        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(m_reinforceTreeV) );

    }
    processManeger.isNeedInterupWithSave();


    for(auto& tree:treeVec)
    {
        if(processManeger.isNeedStop)
        {
            continue;
        }
        {

            if(processManeger.drawTreeIng()) processManeger.setStopFlag(true); //生成支撑的过程中随时可以关闭进度条结束支撑生成
        }
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeImf;

        if (tree->supportId == 24366)
        {
            tree = tree;
        }
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTreeUpdate(tree,para,supportTreeTri,supportTreeImf,isNeedDraw);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeImf));

    }

    processManeger.isNeedInterupWithSave();

#ifdef NEED_MODELOUT
    drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityListToModel(treeEntityList,origin_supportModel);
    //MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
#endif
    end_timer("write supportMesh.obj  ===");



    if(processManeger.finishMergeTree()) processManeger.setStopFlag(true);

    //CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(m_idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
#ifdef NEED_MODELOUT
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");
    drawHelper.writeCrossBarEntityListToModel(crossBarEntityList,origin_supportModel);
#endif
    end_timer("end drawConnectBranch");


/*
    //手动支撑自测：
    int size = treeConnectVec.size();
    int index = size/2;
    TreeMy* treeTest =  treeConnectVec[index];
    int nodeId = treeTest->jointPointVec[0]->nodeId;
    std::vector<int> deleteTreeVec;
    std::vector<int> deleteCrossbarVec;
    start_timer();
    //delTreeByHandle(nodeId,deleteTreeVec,deleteCrossbarVec);


    Traits::Point trunckPos = treeTest->jointPointVec[0]->point;
    QVector3D trunckPosQ(trunckPos[0] + 2,trunckPos[1] + 2,trunckPos[2]);
    OneTreeMoveHandleEntity entityOut;
    moveTreeConeNodeByHandle(MAIN_MESH,treeTest->treeId,nodeId,trunckPosQ,entityOut);
*/

/*
    int verticalMoveNodeId = treeTest->stickNode->nodeId;
    Traits::Point trunckPos = treeTest->stickNode->point;
    QVector3D trunckPosQ(trunckPos[0],trunckPos[1],trunckPos[2]-4);
    OneTreeMoveHandleEntity entityOut;
    moveTreeSphereNodeByHandle(treeTest->treeId,verticalMoveNodeId, trunckPosQ, entityOut);
*/

/*
    end_timer("deleteOneTree  time ===");
    std::map<int,TreeMy*> idToTreeMap;
    TreeEntityList treeEntityListTemp;
    drawHelper.drawAllTree(m_idToTreeMap,treeEntityListTemp);
    drawHelper.writeTreeEntityList(treeEntityListTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshDeleOnetree.obj");
*/




    //若 bottomPoints 中存在点的坐标值有 nan  值，则生成底阀会失败，高达模型遇到过这种情况
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    if(curConfig.configOld.supportParaBase.enabled ){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            Traits::Point bot;
            bool isMainTree = false;
            if(tree->isMergeTo || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV) //单根支撑加强需要融入底座
        {
            Traits::Point bot = tree->bottomPointVec[0]->point;
            bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }

        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeo;
        if(curConfig.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
            m_modelProjectPts = supportBase.getModelProjectPoints();
        }

    }else{
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = TreeSupportConfigHelper::getCurConfigId();
        GeomTriangles baseTriGeoEmpty;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeoEmpty;
        //m_baseConfigId = -1;
    }
    //if(processManeger.finishBaseGenerate()) processManeger.setStopFlag(true); //底阀都生成完了，再回退就没意义了
    std::cout<<"end supportParaBase "<<std::endl;

    end_timer("end supportParaBase =");
/*
    //添加支撑也需要添加一条操作历史记录，因为存在先手动编辑，再退出，再自动添加添加支撑的操作
    OneStepRecord oneHistoryStep;
    OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));

    for(auto& ele: supportImfOut.treeEntityList)
    {
        TreeMy* tree = m_idToTreeMap[ele.treeId];
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_ADD);
    }
    for(auto& ele: supportImfOut.crossBarEntityList)
    {
        CrossBarMy* crossBar = m_idToCrossBarMap[ele.id];
        preAfterDataRecord.preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);
        preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_ADD);

    }
    preAfterDataRecord.preData.baseGeo = curBaseGeo;
    preAfterDataRecord.afterData.baseGeo = baseTriGeoImf;
    curBaseGeo = baseTriGeoImf;
    redoUndoHelper.pushOneStepToHistory(oneStepRecord);
*/
#ifdef MESH_LOG
        drawHelper.writeSupportBase(baseTriGeo,"D:\\testModels\\Log\\baseTrianglesEntity.obj");
        drawHelper.writeSupportBaseToModel(baseTriGeo,origin_supportModel);
        util::saveToObj(origin_supportModel,"D:\\zyl\\modelData\\supportModelData\\outputData\\origin_supportModel.obj");
#endif





/*  //调查丢失的支撑时可以将此处放开，单根支撑尾部追加id序号。
    for(auto& ele:treeEntityListFilter)
    {
        TreeEntityList treeEntityListFilterTemp;
        treeEntityListFilterTemp.push_back(ele);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter_";
        path += QString::number(ele.treeId)+".obj";
        drawHelper.writeTreeEntityList(treeEntityListFilterTemp,path.toStdString());
    }
    //drawHelper.writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityList(treeEntityListFilter,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter.obj");

    MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode3_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail33_errorCode3_PointVec.obj");

    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode1_PointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail11_errorCode1_PointVec.obj");
*/


/*  //test
    GeomTriangles coneTest;
    QList<GeomTriangle> originModelTest;
    MyMesh meshConeTestmesh;
    GeomTriangle geoTriTest;
    drawCone( 2,Traits::Point(1,5,2),1, Traits::Point(4,6,10),10,coneTest);
    for(auto& faceTemp: coneTest.faces)
    {
        auto& vert0 = coneTest.vertices[faceTemp[0]];

        auto& vert1 = coneTest.vertices[faceTemp[1]];

        auto& vert2 =  coneTest.vertices[faceTemp[2]];
        geoTriTest.vertex[0] = {vert0[0],vert0[1],vert0[2]};
        geoTriTest.vertex[1] = {vert1[0],vert1[1],vert1[2]};
        geoTriTest.vertex[2] = {vert2[0],vert2[1],vert2[2]};
        originModelTest.push_back(geoTriTest);
    }
    MeshCommonArg::triToMesh(originModelTest,meshConeTestmesh);
    MeshCommonArg::write(meshConeTestmesh,"D:\\zyl\\modelData\\supportModelData\\outputData\\meshConeTestMesh.stl");
*/


    //processManeger.isNeedInterupWithSave();
    //if(processManeger.argSucessEnd()) processManeger.setStopFlag(true);

    for(int i=0;i<oneTreeHelper.m_errcodeTipIdVec.size();i++)
    {
        //qDebug()<<"zyl failTip tipId=="<<oneTreeHelper.m_errcodeTipIdVec[i].first <<" errorCode=="<< oneTreeHelper.m_errcodeTipIdVec[i].second;
    }

    //drawHelper.testDrawPartSphere();
    end_timer("end autoSupport Excute =");
    return true;
}



bool TreeSupportLib::drawSupport(int index)
{
    TreeEntityList treeEntityList;
    for(auto& ele:m_idToTreeMap)
    {
        if(ele.second !=NULL)
        {
            TreeMy* tree = ele.second;
                TreeEntity supportTreeTri;
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            DrawTreePara para;
            //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

            drawHelper.drawTree(tree,para,supportTreeTri);
            treeEntityList.push_back(std::move(supportTreeTri));

        }

    }
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_";
    path += QString::number(index)+".obj";

    drawHelper.writeTreeEntityList(treeEntityList,path.toStdString());

    return true;
}
//寻找的线中可能包含最低点，需要后续做过滤


///////////////生成支撑

//改函数名字，不容易理解
//能调整成功tree中的坐标才能改变，否则保持原样
bool TreeSupportLib::adjustTrunck(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para)
{

    if(tree->treeAttr == RETROGRADE && tree->treeChildAttr == RETROGRADE_LINE) //一截支撑不做微调，直接返回微调失败
        return false;
    if(tree->isGroundTree) //落地支撑不做调整吗？？？？
        return false;
     Traits::Point stickNodePointOld = tree->stickNode->point;
     Traits::Point jointPointOld = tree->jointPointVec[0]->point;
     float wholeScaleOld = tree->wholeScale;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;

    Traits::Point trunckUpPoint = tree->stickNode->point;
    Traits::Point  trunckDowmCenter{trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
    Traits::Point verticalDir(0,0,-1);
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    int type = -1;
    Traits::Point newBottomPt;
    NodeMy* curNode = tree->stickNode;
    Traits::Point upLinkUpPos;
    Traits::Point linkDir;

    while(true) //upLinkUpPos 寻找支撑点位置
    {
        if(curNode->attr == LEAF_NODE)
        {
            upLinkUpPos = curNode->point;
            break;
        }
        else
        {
            curNode = curNode->childNodeList[0];
        }
    }
    for(float r=0.1;r<2.0f;r+=0.1) //r<1.0f  这个调整半径是否多少合适
    {
        //Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort,roundLineVec);
        Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
        for(auto& seg:roundLineVec)
        {
            tree->stickNode->point = seg.first;
            tree->jointPointVec[0]->point = seg.second;
            tree->wholeScale = 1.f;
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),false,1.0,true,para);
            bool resCheck = oneTreeHelper.checkVerticalTrunckCollision(mesh,false,tree, para,type,newBottomPt);
            if(!resCheck)
            {
               linkDir = seg.first - upLinkUpPos;
               linkDir.normalize();
               if(Math3DHelper::dotProduct(linkDir,verticalDir) < std::cos(Math3DHelper::angleToRadian(75)))
                   continue; //微调后的link 太接近水平，微调的link 倾斜角度可以放宽些 75度比如
               //bitshop5 模型中的最低线点在自适应时出现uplink穿模但通过这个碰撞检测，需要考虑优化？？？？？
               port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
               bool isUpLinkCollision = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeDoubleCollisionWithError(true,upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port);
               if(!isUpLinkCollision)
               {
                   return true; //微调成功，tree数据已经更新
               }
            }

        }

    }
    tree->stickNode->point = stickNodePointOld;
    tree->jointPointVec[0]->point = jointPointOld; //还原回原样
    tree->wholeScale = wholeScaleOld;
    return false;
}

bool TreeSupportLib::adjustTrunckUpdate(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para)
{

    if(tree->treeAttr == RETROGRADE && tree->treeChildAttr == RETROGRADE_LINE) //一截支撑不做微调，直接返回微调失败
        return false;
    if(tree->isGroundTree) //落地支撑不做调整吗？？？？
        return false;
     Traits::Point stickNodePointOld = tree->stickNode->point;
     Traits::Point jointPointOld = tree->jointPointVec[0]->point;
     float wholeScaleOld = tree->wholeScale;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;

    Traits::Point trunckUpPoint = tree->stickNode->point;
    Traits::Point  trunckDowmCenter{trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
    Traits::Point verticalDir(0,0,-1);
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    int type = -1;
    Traits::Point newBottomPt;
    NodeMy* curNode = tree->stickNode;
    Traits::Point upLinkUpPos;
    Traits::Point linkDir;

    while(true) //upLinkUpPos 寻找支撑点位置
    {
        if(curNode->attr == LEAF_NODE)
        {
            upLinkUpPos = curNode->point;
            break;
        }
        else
        {
            curNode = curNode->childNodeList[0];
        }
    }
    bool isFindNoCollisionTrunck = false;
    for(float r=0.1;r<2.0f;r+=0.1) //r<1.0f  这个调整半径是否多少合适   r<2.0f 老的方法是 2.f 的微调范围
    {
        //Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort,roundLineVec);
        Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
        for(auto& seg:roundLineVec)
        {
            tree->stickNode->point = seg.first;
            tree->jointPointVec[0]->point = seg.second;
            tree->wholeScale = 1.f;
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),false,1.0,true,para);
            bool resCheck = oneTreeHelper.checkVerticalTrunckCollision(mesh,false,tree, para,type,newBottomPt);
            if(!resCheck)
            {
                isFindNoCollisionTrunck = true;
               linkDir = seg.first - upLinkUpPos;
               linkDir.normalize();
               if(Math3DHelper::dotProduct(linkDir,verticalDir) < std::cos(Math3DHelper::angleToRadian(75)))
                   continue; //微调后的link 太接近水平，微调的link 倾斜角度可以放宽些 75度比如
               //bitshop5 模型中的最低线点在自适应时出现uplink穿模但通过这个碰撞检测，需要考虑优化？？？？？
               port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
               //bool isUpLinkCollision = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeDoubleCollisionWithError(true,upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port);
               bool isUpLinkCollision = modelPtr->modelMeshPtr->collisionCheckHelpler.checkLinkCollisionWithError(upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,port,1.5f,0.5f,antiCollision);
               if(!isUpLinkCollision)
               {
                   return true; //微调成功，tree数据已经更新
               }
            }

        }
    }
    /*
    if(!isFindNoCollisionTrunck) //没有找到合适的挪动trunck 的位置，则需要缩小一半 trunck 再试试，若这么试过后还是不行，则可以再修改downlink,让downlink的Up点下降一些，这样trunck 可以向下降低一些，再做进一步调整，
    {
        tree->stickNode->point = stickNodePointOld;
        tree->jointPointVec[0]->point = jointPointOld; //还原回原样
        float trunckLen =  Math3DHelper::distance(tree->stickNode->point,tree->jointPointVec[0]->point);
        float sphereCircle = 1.f;
        float newTrunckLen = std::max(trunckLen*0.5f, sphereCircle*2.f);//保证能放下两个球体的一半
        if(newTrunckLen > trunckLen)
        {
            //原来更短的都会trunck 穿模，那就没必要再做无用的尝试
        }
        else
        {
            tree->stickNode->point[2] = (tree->stickNode->point[2] + tree->jointPointVec[0]->point[2])/2;
            trunckUpPoint = tree->stickNode->point;
            trunckDowmCenter = {trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
            roundLineVec.clear();
            for(float r=0.1;r<4.0f;r+=0.1) //r<1.0f  这个调整半径是否多少合适   r<2.0f 老的方法是 2.f 的微调范围
            {
                //Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort,roundLineVec);
                Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
                for(auto& seg:roundLineVec)
                {
                    tree->stickNode->point = seg.first;
                    tree->jointPointVec[0]->point = seg.second;
                    tree->wholeScale = 1.f;
                    drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),false,1.0,true,para);
                    bool resCheck = oneTreeHelper.checkVerticalTrunckCollision(mesh,false,tree, para,type,newBottomPt);
                    if(!resCheck)
                    {
                        isFindNoCollisionTrunck = true;
                       linkDir = seg.first - upLinkUpPos;
                       linkDir.normalize();
                       if(Math3DHelper::dotProduct(linkDir,verticalDir) < std::cos(Math3DHelper::angleToRadian(75)))
                           continue; //微调后的link 太接近水平，微调的link 倾斜角度可以放宽些 75度比如
                       //bitshop5 模型中的最低线点在自适应时出现uplink穿模但通过这个碰撞检测，需要考虑优化？？？？？
                       port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                       //bool isUpLinkCollision = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeDoubleCollisionWithError(true,upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port);
                       bool isUpLinkCollision = modelPtr->modelMeshPtr->collisionCheckHelpler.checkLinkCollisionWithError(upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,port,1.5f,0.5f,antiCollision);
                       if(!isUpLinkCollision)
                       {
                           return true; //微调成功，tree数据已经更新
                       }
                    }

                }
            }
        }

    }
    if(!isFindNoCollisionTrunck) //此时需要调整downlink, 但这样把事情搞得太麻烦了，可以后面再补充？？？？
    {
        int cnt = 10;
        while (true)
        {
            cnt--;
            if(cnt<1) break;
            tree->jointPointVec[0]->point[2] -= 0.2f;
            tree->stickNode->point[2] -= 0.2f;
            trunckUpPoint = tree->stickNode->point;
            trunckDowmCenter = {trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
            roundLineVec.clear();
            for(float r=0.1;r<4.0f;r+=0.1) //r<1.0f  这个调整半径是否多少合适   r<2.0f 老的方法是 2.f 的微调范围
            {
                //Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort,roundLineVec);
                Math3DHelper::getRoundLine(trunckUpPoint,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
                for(auto& seg:roundLineVec)
                {
                    tree->stickNode->point = seg.first;
                    tree->jointPointVec[0]->point = seg.second;
                    tree->wholeScale = 1.f;
                    drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),false,1.0,true,para);
                    bool resCheck = oneTreeHelper.checkVerticalTrunckCollision(mesh,false,tree, para,type,newBottomPt);
                    if(!resCheck)
                    {
                        isFindNoCollisionTrunck = true;
                       linkDir = seg.first - upLinkUpPos;
                       linkDir.normalize();
                       if(Math3DHelper::dotProduct(linkDir,verticalDir) < std::cos(Math3DHelper::angleToRadian(75)))
                           continue; //微调后的link 太接近水平，微调的link 倾斜角度可以放宽些 75度比如
                       //bitshop5 模型中的最低线点在自适应时出现uplink穿模但通过这个碰撞检测，需要考虑优化？？？？？
                       port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                       //bool isUpLinkCollision = modelPtr->modelMeshPtr->collisionCheckHelpler.checkConeDoubleCollisionWithError(true,upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port);
                       bool isUpLinkCollision = modelPtr->modelMeshPtr->collisionCheckHelpler.checkLinkCollisionWithError(upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,port,1.5f,0.5f,antiCollision);
                       if(!isUpLinkCollision)
                       {
                           return true; //微调成功，tree数据已经更新
                       }
                    }

                }
            }
        }
    }
    if(!isFindNoCollisionTrunck)
    {

    }
    */
    tree->stickNode->point = stickNodePointOld;
    tree->jointPointVec[0]->point = jointPointOld; //还原回原样
    tree->wholeScale = wholeScaleOld;
    return false;
}


////////////////////////////手动支撑

bool TreeSupportLib::addTreeByHandle(bool isPreview, QVector3D point, int faceIndex, GeomTrianglesType meshType, AnycubicSupport::OneTreeCreateHandleEntity& oneTreeCreateHandleEntityOut)
{

    OneTreeCreateHandleEntityImf supportTreeTriImfOut;
    return handlerSupportHelper.addTreeByHandle( isPreview,  point,  faceIndex, meshType,  oneTreeCreateHandleEntityOut,supportTreeTriImfOut);
}
bool TreeSupportLib::addTreeByHandle(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntityImf& supportTreeTriImfOut)
{

    if(!isPreview)
    {
        void* ptr = modelPtr->modelMeshPtr.get();
        void* ptr2 = modelPtr.get();
        qDebug()<<"zyl addTreeByHandle modelmesh adress=="<<ptr<<" modelAdress"<<ptr2;
    }
    AnycubicSupport::OneTreeCreateHandleEntity oneTreeCreateHandleEntityOut;
#ifdef UPDATE_TREE_CREATE_METHOD
    //return handlerSupportHelper.addTreeByHandle( isPreview,  point,  faceIndex, meshType,  oneTreeCreateHandleEntityOut,supportTreeTriImfOut);

    return handlerSupportHelper.addTreeByHandleUpdate( isPreview,  point,  faceIndex, meshType,  oneTreeCreateHandleEntityOut,supportTreeTriImfOut);

#else
    return handlerSupportHelper.addTreeByHandle( isPreview,  point,  faceIndex, meshType,  oneTreeCreateHandleEntityOut,supportTreeTriImfOut);
#endif
}
bool TreeSupportLib::addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList)
{
    CrossBarEntityListImf crossBarEntityListImf;
    return handlerSupportHelper.addCrossBarByHandle( isPreview, startTreeId, endTreeId, startPoint, endPoint, crossBarEntityList,crossBarEntityListImf);

}
bool TreeSupportLib::addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityListImf& crossBarEntityListImf)
{
    CrossBarEntityList crossBarEntityList;
    return handlerSupportHelper.addCrossBarByHandle( isPreview, startTreeId, endTreeId, startPoint, endPoint, crossBarEntityList,crossBarEntityListImf);

}
//批量删除支撑，底阀的接口
//newPos 水平方向的位置，水平方向上移动
//treeId 必须是中央支撑树
bool TreeSupportLib::moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos, OneTreeMoveHandleEntity& entityOut)
{
    //qDebug()<<" moveTreeConeNodeByHandle this=="<<this;
    OneTreeMoveHandleEntityImf entityImfOut;
    std::vector<int> deleteCrossbarVec;
    return handlerSupportHelper.moveTreeConeNodeByHandle(moveFlag, meshType, treeId, coneNodeId, newPos, deleteCrossbarVec, entityOut,entityImfOut);
}
bool TreeSupportLib::moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneDownPosNodeId,QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntityImf& entityImfOut)
{
     OneTreeMoveHandleEntity entityOut;
     return handlerSupportHelper.moveTreeConeNodeByHandle(moveFlag, meshType, treeId, coneDownPosNodeId, newPos, deleteCrossbarVec, entityOut,entityImfOut);

}

//需要检查移动没有超出 trunck 的高度范围
bool TreeSupportLib::moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList)
{
    CrossBarEntityListImf crossBarEntityListImf;
    return handlerSupportHelper.moveCrossBarByHandle(moveFlag, crossBarId, startPoint, endPoint, crossBarEntityList,crossBarEntityListImf);

}
bool TreeSupportLib::moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityListImf& crossBarEntityListImf)
{
    CrossBarEntityList crossBarEntityList;
    return handlerSupportHelper.moveCrossBarByHandle(moveFlag, crossBarId, startPoint, endPoint, crossBarEntityList,crossBarEntityListImf);

}
bool TreeSupportLib::deleteCrossBarByHandle(std::vector<int> crossBarId)
{
    return handlerSupportHelper.deleteCrossBarByHandle(crossBarId);

}
//移动link顶端的 支撑点位置，移动link 会影响到整颗树的粗细形态，从而间接导致crossbar 与树支撑的trunck 不协调，这个问题以后看情况优化，
//目前简单处理，只重新生成树，crossbar 保留以前一样的，所以不做更新，支撑锚点与支撑区域的空间关系也不做考虑，否则逻辑会非常复杂。
bool TreeSupportLib::moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut)
{
     OneTreeMoveHandleEntityImf entityOutImf;
#ifdef UPDATE_TREE_CREATE_METHOD
     return handlerSupportHelper.moveSupportTipNodeByHandleUpdate( moveFlag,treeId,  newPos,  entityOut,entityOutImf);
#else
     return handlerSupportHelper.moveSupportTipNodeByHandle( moveFlag,treeId,  newPos,  entityOut,entityOutImf);
#endif

}
bool TreeSupportLib::moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntityImf& entityOutImf)
{
    OneTreeMoveHandleEntity entityOut;
    #ifdef UPDATE_TREE_CREATE_METHOD
    return handlerSupportHelper.moveSupportTipNodeByHandleUpdate( moveFlag,treeId,  newPos,  entityOut,entityOutImf);
    #else
    return handlerSupportHelper.moveSupportTipNodeByHandle( moveFlag,treeId,  newPos,  entityOut,entityOutImf);
    #endif


}
bool TreeSupportLib::moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut)
{
    OneTreeMoveHandleEntityImf entityOutImf;
        #ifdef UPDATE_TREE_CREATE_METHOD
    return handlerSupportHelper.moveDownLinkTipNodeByHandleUpdate(moveFlag, treeId,  newPos,  entityOut,entityOutImf);
      #else
    return handlerSupportHelper.moveDownLinkTipNodeByHandle(moveFlag, treeId,  newPos,  entityOut,entityOutImf);
        #endif

}
bool TreeSupportLib::moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntityImf& entityOutImf)
{
    OneTreeMoveHandleEntity entityOut;
        #ifdef UPDATE_TREE_CREATE_METHOD
    return handlerSupportHelper.moveDownLinkTipNodeByHandleUpdate(moveFlag, treeId,  newPos,  entityOut,entityOutImf);
      #else
    return handlerSupportHelper.moveDownLinkTipNodeByHandle(moveFlag, treeId,  newPos,  entityOut,entityOutImf);
        #endif

}
//只能上下方向移动,可以移动 trunck的up，dowm关节，stick与link的连接关节
bool TreeSupportLib::moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int sphereNodeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut)
{
    OneTreeMoveHandleEntityImf entityOutImf;
    std::vector<int> deleteCrossbarVec;
    return handlerSupportHelper.moveTreeSphereNodeByHandle( moveFlag,treeId, sphereNodeId,  newPos,deleteCrossbarVec,  entityOut,entityOutImf);

}
bool TreeSupportLib::moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int sphereNodeId, QVector3D newPos, std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntityImf& entityOutImf)
{
    OneTreeMoveHandleEntity entityOut;
    return handlerSupportHelper.moveTreeSphereNodeByHandle( moveFlag,treeId, sphereNodeId,  newPos,deleteCrossbarVec,  entityOut,entityOutImf);

}

bool TreeSupportLib::deleteOnePreviewTempTree(TreeMy*& tree)
{
    return handlerSupportHelper.deleteOnePreviewTempTree( tree);

}
bool TreeSupportLib::delTreeByHandle(const std::vector<int>& coneIdVecIn,const std::vector<int>& crossBarIdVecIn,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteConnectTreeCrossVecOut,std::vector<int>& deleteDisconnectTreeCrossVecOut,std::vector<PartTreeDele>&  deletePartTreeVecOut)
{
    qDebug() << "delTreeByHandle this: "<<this;

    std::vector<int> deleteConeSetOut;
    std::vector<int> deleteSphereSet;
    std::vector<int> deleteUpHalfCenterTreeVecOut;
    return handlerSupportHelper.delTreeByHandle( coneIdVecIn,crossBarIdVecIn, deleteTreeVecOut,deleteConnectTreeCrossVecOut,deleteDisconnectTreeCrossVecOut,deleteUpHalfCenterTreeVecOut,deletePartTreeVecOut,deleteConeSetOut,deleteSphereSet);

}
bool TreeSupportLib::delTreeByHandle(std::vector<int> coneNodeIdVec,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteCrossbarVecOut, std::vector<int>& deleteUpHalfCenterTreeVecOut)
{

    std::vector<int> deleteConeSetOut;
    std::vector<int> deleteSphereSet;
    std::vector<int> crossIdVecIn;
    std::vector<int> deleteDisConnectTreeCrossbarVec;
    std::vector<PartTreeDele>  deletePartTreeVecOut;
    return handlerSupportHelper.delTreeByHandle( coneNodeIdVec,crossIdVecIn, deleteTreeVecOut,deleteCrossbarVecOut,deleteDisConnectTreeCrossbarVec,deleteUpHalfCenterTreeVecOut,deletePartTreeVecOut,deleteConeSetOut,deleteSphereSet);

}
bool TreeSupportLib::delTreeByHandle(std::vector<int> coneNodeIdVec,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteCrossbarVec)
{
    std::vector<int> deleteCrossbarVecOut;
    std::vector<int> deleteDisConnectTreeCrossbarVecOut;
    std::vector<int> deleteConeSetOut;
    std::vector<int> deleteSphereSet;
    std::vector<int> crossIdVecIn;
    std::vector<int> deleteDisConnectTreeCrossbarVec;
    std::vector<PartTreeDele>  deletePartTreeVecOut;
    std::vector<int> deleteUpHalfCenterTreeVecOut;

    return handlerSupportHelper.delTreeByHandle( coneNodeIdVec, crossIdVecIn,deleteTreeVecOut,deleteCrossbarVec,deleteDisConnectTreeCrossbarVecOut,deleteUpHalfCenterTreeVecOut,deletePartTreeVecOut,deleteConeSetOut,deleteSphereSet);

}

bool TreeSupportLib::getTreeFeature(int treeId,TreeFeature& treeFeature)
{
    return handlerSupportHelper.getTreeFeature( treeId,treeFeature);
}

bool TreeSupportLib::setSupportScene(std::string& treeDataJsonIn)
{
    SceneOldIdToNew sceneOldIdToNew;
    return setSupportScene(true,treeDataJsonIn,sceneOldIdToNew);
}
bool  TreeSupportLib::setSupportScene(AnycubicSupport::TreeGroup& treeDataOut)
{
    SceneOldIdToNew sceneOldIdToNew;
    return setSupportScene(false,treeDataOut,sceneOldIdToNew);
}

bool TreeSupportLib::setSupportScene(bool isNeedIdMap,AnycubicSupport::TreeGroup& treeDataOut,SceneOldIdToNew& sceneOldIdToNew)
{
     start_timer();
    supportSceneHelper.initTreeSupportSceneHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                  &modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS,&modelPtr->modelMeshPtr->m_meshMap,&modelPtr->m_idToSupportTipMap,
                                                  &drawHelper,&modelPtr->modelMeshPtr->m_faceIDToTriIndexMapS, &m_modelProjectPts,&m_baseConfigId,&m_invertMatrix,&m_modeConfigId);
    clearTreeSupport();
    end_timer("setSupportScene clearTreeSupport ");

    supportSceneHelper.setSupportScene(isNeedIdMap,treeDataOut,sceneOldIdToNew);
    return true;
}
bool TreeSupportLib::setSupportScene(bool isNeedIdMap,std::string treeDataJsonIn,SceneOldIdToNew& sceneOldIdToNew)
{

     start_timer();
    supportSceneHelper.initTreeSupportSceneHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                  &modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS,&modelPtr->modelMeshPtr->m_meshMap,&modelPtr->m_idToSupportTipMap,
                                                  &drawHelper,&modelPtr->modelMeshPtr->m_faceIDToTriIndexMapS, &m_modelProjectPts,&m_baseConfigId,&m_invertMatrix,&m_modeConfigId);
    clearTreeSupport();
    end_timer("setSupportScene clearTreeSupport ");

    supportSceneHelper.setSupportScene(isNeedIdMap,treeDataJsonIn,sceneOldIdToNew);
    return true;
}
//客户端会不断的创建新的 支撑对象，这些支撑对象不用时会删除，后续操作时用户回退则又需要重新恢复之前的支撑对象，同时需要对恢复后的支撑对象能继续做撤销动作，所以之前的支撑对象的redoundo数据也需要导出给客户端保存场景。
//客户端不会去修改这个 undoRedoSceneOut 数据，原样导出，之后恢复支撑对象时再原样导入。
bool TreeSupportLib::getSupportSceneWithUndoRedo(AnycubicSupport::TreeGroup& treeDataOut,UndoRedoScene& undoRedoSceneOut)
{
     start_timer();
    EntityListImf supportTriOutImf;
    getSupportScene(treeDataOut, supportTriOutImf);
    redoUndoHelper.getUndoRedoScene(undoRedoSceneOut);
    end_timer("getSupportSceneWithUndoRedo:");
    return true;
}
bool TreeSupportLib::setSupportSceneWithUndoRedo(AnycubicSupport::TreeGroup& treeDataIn,UndoRedoScene& undoRedoSceneIn)
{
     start_timer();
    EntityListImf supportTriOutImf;
    SceneOldIdToNew sceneOldIdToNew;
    redoUndoHelper.clear();
     redoUndoHelper.initTreeSupportRedoUndoHelper(&drawHelper,&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,&m_baseConfigId,&m_baseConfigIdPre);
    setSupportScene(false,treeDataIn,sceneOldIdToNew);
    redoUndoHelper.setUndoRedoScene(undoRedoSceneIn);
    //sceneOldIdToNew 只携带了现有支撑场景下的id映射，躲在操作历史中的映射关系是没有的，所以不能用这种残缺不全的数据去做id更新
    //但幸好里面采用的是原样映射方法，并没有改变id，所以也就不用去做映射
    //redoUndoHelper.updateIdAfterSceneRecover(sceneOldIdToNew);
    redoUndoHelper.cleanAfterSceneRecover();
     end_timer("setSupportSceneWithUndoRedo:");
    return true;
}
int  TreeSupportLib::getModeId()
{
    if(modelPtr.get()==nullptr)
        return -1;
    return modelPtr->getModeId();
}
bool TreeSupportLib::getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut)
{
    AnycubicSupport::TreeGroup treeDataOut;
    EntityListImf supportTriOutImf;
    bool res = getSupportScene(treeDataJsonOut,supportTriOut,supportTriOutImf,treeDataOut);
    //start_timer();
    treeDataJsonOut = supportSceneHelper.generateJson(treeDataOut);
    //qDebug()<<"zyl treenum=="<<m_idToTreeMap.size();
    int countTime = end_timer("zyl  TreeSupportLib::getSupportScene");

    return res;

}
bool TreeSupportLib::getSupportScene(std::string& treeDataJsonOut,EntityListImf& supportTriOutImf)
{
    AnycubicSupport::TreeGroup treeDataOut;
    EntityList supportTriOut;
     bool res = getSupportScene(treeDataJsonOut,supportTriOut,supportTriOutImf,treeDataOut,false);
     start_timer();
    treeDataJsonOut = supportSceneHelper.generateJson(treeDataOut);
    qDebug()<<"zyl treenum=="<<m_idToTreeMap.size();
    end_timer("zyl  TreeSupportLib::getSupportScene");
    return res;

}
bool  TreeSupportLib::getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut,AnycubicSupport::TreeGroup& treeDataOut)
{
    EntityListImf supportTriOutImf;
     bool res = getSupportScene(treeDataJsonOut,supportTriOut,supportTriOutImf,treeDataOut);
     start_timer();
    treeDataJsonOut = supportSceneHelper.generateJson(treeDataOut);
    qDebug()<<"zyl treenum=="<<m_idToTreeMap.size();
    end_timer("zyl  TreeSupportLib::getSupportScene");

    return res;
}
bool  TreeSupportLib::getSupportScene(AnycubicSupport::TreeGroup& treeDataOut,EntityListImf& supportTriOutImf)
{
    EntityList supportTriOut;
    std::string treeDataJsonOut;
    return getSupportScene(treeDataJsonOut,supportTriOut,supportTriOutImf,treeDataOut,false);
}
bool  TreeSupportLib::getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut,EntityListImf& supportTriOutImf,AnycubicSupport::TreeGroup& treeDataOut,bool isNeedDrawTri)
{
    //qDebug()<<" getSupportScene this=="<<this;

    static int loopcnt = 0;
    loopcnt++;
    supportSceneHelper.initTreeSupportSceneHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                  &modelPtr->modelMeshPtr->m_triIndexToFaceIDMapS,&modelPtr->modelMeshPtr->m_meshMap,&modelPtr->m_idToSupportTipMap,
                                                  &drawHelper,&modelPtr->modelMeshPtr->m_faceIDToTriIndexMapS, &m_modelProjectPts,&m_baseConfigId,&m_invertMatrix,&m_modeConfigId);
    bool res =  supportSceneHelper.getSupportScene(treeDataJsonOut,supportTriOut,supportTriOutImf,treeDataOut,isNeedDrawTri);
#ifdef NEED_LOG
    QString path1 = "D:\\zyl\\modelData\\supportModelData\\outputData\\getSupportScene_treeEntityList_"+ QString::number(loopcnt)+".obj";
    QString path2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\getSupportScene_crossBarEntityList_"+ QString::number(loopcnt)+".obj";
    QString path3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\getSupportScene_baseTriGeo_"+ QString::number(loopcnt)+".obj";

    drawHelper.writeTreeEntityList(supportTriOut.treeEntityList,path1.toStdString());
    drawHelper.writeCrossBarEntityList(supportTriOut.crossBarEntityList,path2.toStdString());
    drawHelper.writeSupportBase(supportTriOut.baseTriGeo,path3.toStdString());

#endif
    return res;
}


bool TreeSupportLib::getTreeRelative(int coneNodeId,std::vector<int>& treeVec,std::vector<int>& crossbarVec){
    if( m_idToNodeMap.find(coneNodeId) == m_idToNodeMap.end() )
        return false;
    NodeMy* node =  m_idToNodeMap[coneNodeId];
    if(node == NULL)
        return false;
    int treeId = node->treeId;
    if( m_idToTreeMap.find(treeId) == m_idToTreeMap.end() )
        return false;
    TreeMy* tree = m_idToTreeMap[treeId];
    if(tree == NULL)
        return false;
    bool isMergeTree = false;
    if(!tree->isMergeFrom&& tree->isMergeTo )//归并树，，如果是树的分叉则传入的
    {
        if(node->attr == TRUNCK_UP_NODE || node->attr == TRUNCK_DOWN_NODE ) //node是 trunck 部分
        {
            isMergeTree = true;
        }
        else if(node->attr == STICK_NODE || node->attr == LINK_NODE)
        {
            return false;
        }
    }
    //crossbar
    if(isMergeTree || (!tree->isMergeFrom&& !tree->isMergeTo))
    {
        for(auto& ele: m_idToCrossBarMap)
        {
            if(ele.second == NULL)
                continue;
            if(ele.second->startTreeId==tree->treeId || ele.second->endTreeId==tree->treeId)
            {
                crossbarVec.push_back(ele.second->id);
            }
        }

    }

    if(isMergeTree)
    {
        for(auto& treeEle:m_idToTreeMap)//周围归并树
        {
            if(treeEle.second == NULL)
                continue;
            if(treeEle.second->mergeToTreeId == treeId )
            {
                treeVec.push_back(treeEle.second->treeId);
            }
        }
        treeVec.push_back(tree->treeId);
    }
    else
    {
        treeVec.push_back(tree->treeId);
    }
    return true;
}

bool TreeSupportLib::getTreeRelative(std::vector<int> coneNodeIdVec,std::vector<int>& treeVec,std::vector<int>& crossbarVec){
    for(auto& coneNodeId:coneNodeIdVec)
    {
        std::vector<int> deleteTreeVecTemp;
        std::vector<int> deleteCrossbarVecTemp;
        getTreeRelative(coneNodeId,deleteTreeVecTemp,deleteCrossbarVecTemp);
        for(auto& treeIdTemp:deleteTreeVecTemp)
        {
            if(std::find(treeVec.begin(),treeVec.end(),treeIdTemp) == treeVec.end())
            {
                treeVec.push_back(treeIdTemp);
            }
        }
        for(auto& crossbarIdTemp:deleteCrossbarVecTemp)
        {
            if(std::find(crossbarVec.begin(),crossbarVec.end(),crossbarIdTemp) == crossbarVec.end())
            {
                crossbarVec.push_back(crossbarIdTemp);
            }
        }
    }
    return true;
}

bool TreeSupportLib::getRelativeCross(int treeId, std::vector<int>& crossbarVec){
    TreeMy* tree = m_idToTreeMap[treeId];
    if(tree == NULL)
        return false;
    for(auto& ele: m_idToCrossBarMap)
    {
        if(ele.second == NULL)
            continue;
        if(ele.second->startTreeId==tree->treeId || ele.second->endTreeId==tree->treeId)
        {
            crossbarVec.push_back(ele.second->id);
        }
    }
    return true;
}

void TreeSupportLib::setInvertMatrix(std::array<float, 16> &mat){
    m_invertMatrix = mat;
}
void TreeSupportLib::getCurrentAllCrossID(std::vector<int>& crossIdV)
{
    for(auto& ele:m_idToCrossBarMap)
    {
        assert(ele.second!=nullptr);
        crossIdV.push_back(ele.first);
    }
}

void TreeSupportLib::getCurrentAllTreeID(std::vector<int>& treeIdV)
{
    for(auto& ele:m_idToTreeMap)
    {
        assert(ele.second!=nullptr);

        treeIdV.push_back(ele.first);
    }
}
void TreeSupportLib::getCurrentNodeID(std::vector<int>& nodeIdV)
{
    for(auto& ele:m_idToNodeMap)
    {
       assert(ele.second!=nullptr);
    }
    for(auto& ele:m_idToTreeMap)
    {
        TreeMy* tree = ele.second;
        if(ele.second->isHalfTree)
        {
            nodeIdV.push_back(tree->bottomPointVec[0]->nodeId);
            nodeIdV.push_back(tree->jointPointVec[0]->nodeId);
            //nodeIdV.push_back(tree->stickNode->nodeId);
        }
        else if(ele.second->isMergeFrom && !ele.second->isMergeTo )
        {
            nodeIdV.push_back(tree->stickNode->nodeId);
            nodeIdV.push_back(tree->stickNode->childNodeList[0]->nodeId);
            if(tree->isHasStick)
            {
                nodeIdV.push_back(tree->stickNode->childNodeList[0]->childNodeList[0]->nodeId);
            }
        }
        else
        {
            nodeIdV.push_back(tree->bottomPointVec[0]->nodeId);
            nodeIdV.push_back(tree->jointPointVec[0]->nodeId);
            nodeIdV.push_back(tree->stickNode->nodeId);
            nodeIdV.push_back(tree->stickNode->childNodeList[0]->nodeId);
            if(tree->isHasStick)
            {
                nodeIdV.push_back(tree->stickNode->childNodeList[0]->childNodeList[0]->nodeId);
            }
        }
    }

}
std::array<float, 16> TreeSupportLib::getInvertMatrix(){
    return m_invertMatrix;
}

bool TreeSupportLib::exchangeEntityImf2TopoForPreview(EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut)
{
    EntityListImf supportTri = supportTriIn;
    for(TreeEntityImf& entity:supportTri.treeEntityList) //cylinder 的构建
    {
        for(ConeEntityImf& cone:entity.cones)
        {

            TreeEntityTopo::Cylinder cylinder;
            cylinder.mCylinderConnectId = TreeSupportConfigHelper::getRecordID();
            cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;
            cylinder.mTreeConnectId = entity.treeId;
            cylinder.mEdgeNum = cone.mEdgeNum;
            TreeEntityTopo::TNodePoint parentNodeP;
            parentNodeP.mRadius = cone.parentNodeCircleR;
            parentNodeP.mNodeId = cone.nodeConnect.parentNodeId1;
            parentNodeP.mPoint = {cone.parentNodeCenterP[0],cone.parentNodeCenterP[1],cone.parentNodeCenterP[2]};
            cylinder.mPoints[0] = parentNodeP;
            TreeEntityTopo::TNodePoint childNodeP;
            childNodeP.mRadius = cone.childNodeCircleR;
            childNodeP.mNodeId = cone.nodeConnect.childNodeId2;
            childNodeP.mPoint = {cone.childNodeCenterP[0],cone.childNodeCenterP[1],cone.childNodeCenterP[2]};
            cylinder.mPoints[1] = childNodeP;
            if(cone.attibute == UpEmbed) //插入深度这种先不考虑，后面完善，插入深度不属于拓扑结构中的元素
            {
                cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
                //cone.nodeConnect.parentNodeId1 = cylinder.mCylinderId; // 必须修改下传入的数据，否则后面的 cylinderConnect逻辑走不通

            }
            else if(cone.attibute == DownEmbed)
            { //自下而上的关系
                cylinder.mCylinderId = TreeSupportConfigHelper::getNodeAndTreeID();//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = cone.nodeConnect.childNodeId2;
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
            }
            topoDataOut.mForest[cylinder.mCylinderId] = std::move(cylinder);
        }
    }
    for(TreeEntityImf& entity:supportTri.treeEntityList) //sphere 的构建
    {
        for(SphereEntityImf& sphere:entity.spheres)
        {
            TreeEntityTopo::Sphere topoSphere;
            if(sphere.nodeId != -1) // 上下 插入深度的那个sphere 暂时不导出给客户端，前期简化逻辑
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = sphere.nodeId;
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mNodeId = sphere.nodeId;
                topoSphere.mPoint.mRadius = sphere.sphereCircleR; //这个数值应该是客户端去计算得到
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
            else //插入深度的球体
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = TreeSupportConfigHelper::getNodeAndTreeID(); //临时分配 id,后面考虑分配 leafnode  的id
                sphere.nodeId = topoSphere.mSphereId; //必须修改下传入的值，否则后续的 sphereConnect 无法建立
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mRadius = sphere.sphereCircleR;
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
        }
    }
    for(CrossBarEntityImf& crossEntity:supportTri.crossBarEntityList) //crossbar 的数据转换
    {
        TreeEntityTopo::Cross crossTopo;
        //crossTopo.mCrossId = crossEntity.id;
        crossTopo.mCrossId = TreeSupportConfigHelper::getNodeAndTreeID();
        crossTopo.mEndTreeConnectId = crossEntity.endTreeId;
        crossTopo.mStartTreeConnectId = crossEntity.startTreeId;
        crossTopo.mEdgeNum = crossEntity.mEdgeNum;
        TreeEntityTopo::TNodePoint startP;
        startP.mNodeId = -1;
        startP.mRadius = crossEntity.startCircleR;
        startP.mPoint = {crossEntity.startPoint[0],crossEntity.startPoint[1],crossEntity.startPoint[2]};
        TreeEntityTopo::TNodePoint endP;
        endP.mNodeId = -1;
        endP.mRadius = crossEntity.endCircleR;
        endP.mPoint = {crossEntity.endPoint[0],crossEntity.endPoint[1],crossEntity.endPoint[2]};
        crossTopo.mPoints[0] = startP;
        crossTopo.mPoints[1] = endP;
        topoDataOut.mCrossS[crossTopo.mCrossId] = std::move(crossTopo);

        TreeEntityTopo::CrossConnect crossConnect;
        crossConnect.mEndTreeConnectId = crossEntity.endTreeId;
        crossConnect.mStartTreeConnectId = crossEntity.startTreeId;
        //crossConnect.mCrossId = crossEntity.id;
        crossConnect.mCrossId = crossTopo.mCrossId;
        crossConnect.mCrossConnectId = TreeSupportConfigHelper::getRecordID();
        topoDataOut.mCrossS[crossTopo.mCrossId].mCrossConnectId = crossConnect.mCrossConnectId;
    }
    for(TreeEntityImf& entity:supportTri.treeEntityList)//建立 cone 的拓扑关系，插入深度暂时没纳入考虑
    {
        TreeEntityTopo::TreeConnect treeConnect;
        treeConnect.mTreeConnectId = entity.treeId;
        for(ConeEntityImf& cone:entity.cones)
        {
            TreeEntityTopo::CylinderConnect cylinderConnect;
            TreeEntityTopo::Cylinder& cylinder = topoDataOut.mForest[cone.nodeConnect.parentNodeId1];
            cylinderConnect.mCylinderConnectId = cylinder.mCylinderConnectId; //cone.coneId 就是 cylinderID
            cylinderConnect.mCylinderId = cylinder.mCylinderId;
            cylinderConnect.mCylinderType = cone.attibute;
            treeConnect.mCylinderConnects[cylinderConnect.mCylinderConnectId] = std::move(cylinderConnect);

        }
        for(SphereEntityImf& sphere:entity.spheres)
        {
            //continue;/////////////////////////zyl
            TreeEntityTopo::SphereConnect sphereConnect;
            {
                TreeEntityTopo::Sphere& topoSphere = topoDataOut.mSpheres[sphere.nodeId];
                sphereConnect.mSphereConnectId =  topoSphere.mSphereConnectId;
                sphereConnect.mSphereId = topoSphere.mSphereId;
                sphereConnect.mSphereType = sphere.attribute;
            }
            treeConnect.mSphereConnects[sphereConnect.mSphereConnectId] = std::move(sphereConnect);
        }
        topoDataOut.mTreeConnects[treeConnect.mTreeConnectId] = std::move(treeConnect);
    }

    ///////////////////颠倒顺序
    for(auto& ele:topoDataOut.mForest)
    {
        TreeEntityTopo::Cylinder& cylinderTemp = ele.second;
        TreeEntityTopo::TNodePoint temp = cylinderTemp.mPoints[0];
        cylinderTemp.mPoints[0] = cylinderTemp.mPoints[1];
        cylinderTemp.mPoints[1] = temp;
    }
    for(auto& ele:topoDataOut.mTreeConnects)
    {
        for(auto& cylinderConnectEle:ele.second.mCylinderConnects)
        {
            TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
            if(cylinderConnect.mSphereIds.size() >1)
            {
                int temp = cylinderConnect.mSphereIds[0];
                cylinderConnect.mSphereIds[0] = cylinderConnect.mSphereIds[1];
                cylinderConnect.mSphereIds[1] = temp;
            }
        }
    }
    return true;
}
//我自己的顺序是： 自下而上，所以 cylinder的端点 0 点是parent，1点是child, 两个sphere时，0 是下sphere, 1是 上 sphere
//但刘鹏要的顺序和我的理解是反的，所以最终做一些颠倒。
bool TreeSupportLib::exchangeEntityImf2Topo(EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut,bool isPreview)
{
    if(isPreview)
    {
#ifdef UPDATE_TREE_CREATE_METHOD
    return exchangeEntityImf2TopoUpdateForPreview(true,supportTriIn,topoDataOut);
#else
    return exchangeEntityImf2TopoForPreview(supportTriIn,topoDataOut);
#endif
    }
    else
    {
#ifdef UPDATE_TREE_CREATE_METHOD
    return exchangeEntityImf2TopoUpdate(true,supportTriIn,topoDataOut);
#else
    return exchangeEntityImf2Topo(true,supportTriIn,topoDataOut);
#endif
    }

}
//不允许上半部分的单颗树这类数据不完备的局部数据输入进行转换，否则需要将将 isTest 设置为 false，否则会崩溃在 assert检查机制上。因为这种半颗树的下部 cylinder没有
bool TreeSupportLib::exchangeEntityImf2Topo(bool isTest,EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut)
{
    //exchangeEntityImf2TopoForPreview(supportTriIn,topoDataOut); //需要支持预览模式
    //return true;
    start_timer();
    EntityListImf supportTri = supportTriIn;
    for(TreeEntityImf& entity:supportTri.treeEntityList) //cylinder 的构建
    {
        for(ConeEntityImf& cone:entity.cones)
        {

            TreeEntityTopo::Cylinder cylinder;
            cylinder.mCylinderConnectId = TreeSupportConfigHelper::getRecordID();
            cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;
            cylinder.mTreeConnectId = entity.treeId;
            cylinder.mEdgeNum = cone.mEdgeNum;
            TreeEntityTopo::TNodePoint parentNodeP;
            parentNodeP.mRadius = cone.parentNodeCircleR;
            parentNodeP.mNodeId = cone.nodeConnect.parentNodeId1;
            parentNodeP.mPoint = {cone.parentNodeCenterP[0],cone.parentNodeCenterP[1],cone.parentNodeCenterP[2]};
            cylinder.mPoints[0] = parentNodeP;
            TreeEntityTopo::TNodePoint childNodeP;
            childNodeP.mRadius = cone.childNodeCircleR;
            childNodeP.mNodeId = cone.nodeConnect.childNodeId2;
            childNodeP.mPoint = {cone.childNodeCenterP[0],cone.childNodeCenterP[1],cone.childNodeCenterP[2]};
            cylinder.mPoints[1] = childNodeP;
            if(cone.attibute == UpEmbed) //插入深度这种先不考虑，后面完善，插入深度不属于拓扑结构中的元素
            {
                cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
                //cone.nodeConnect.parentNodeId1 = cylinder.mCylinderId; // 必须修改下传入的数据，否则后面的 cylinderConnect逻辑走不通

            }
            else if(cone.attibute == DownEmbed)
            { //自下而上的关系
                cylinder.mCylinderId = TreeSupportConfigHelper::getNodeAndTreeID();//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = cone.nodeConnect.childNodeId2;
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
            }
            topoDataOut.mForest[cylinder.mCylinderId] = std::move(cylinder);
        }
    }
    //end_timer("start exchangeEntityImf2Topo = 1");

    for(TreeEntityImf& entity:supportTri.treeEntityList) //sphere 的构建
    {
        for(SphereEntityImf& sphere:entity.spheres)
        {
            TreeEntityTopo::Sphere topoSphere;
            if(sphere.nodeId != -1) // 上下 插入深度的那个sphere 暂时不导出给客户端，前期简化逻辑
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = sphere.nodeId;
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mNodeId = sphere.nodeId;
                topoSphere.mPoint.mRadius = sphere.sphereCircleR; //这个数值应该是客户端去计算得到
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
            else //插入深度的球体
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = TreeSupportConfigHelper::getNodeAndTreeID(); //临时分配 id,后面考虑分配 leafnode  的id
                sphere.nodeId = topoSphere.mSphereId; //必须修改下传入的值，否则后续的 sphereConnect 无法建立
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mRadius = sphere.sphereCircleR;
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
        }
    }
    //end_timer("start exchangeEntityImf2Topo = 2");

    for(TreeEntityImf& entity:supportTri.treeEntityList)//建立 cone 的拓扑关系，插入深度暂时没纳入考虑
    {
        TreeEntityTopo::TreeConnect treeConnect;
        treeConnect.mTreeConnectId = entity.treeId;
        TreeMy* tree =  m_idToTreeMap[entity.treeId];
        for(ConeEntityImf& cone:entity.cones)
        {
            TreeEntityTopo::CylinderConnect cylinderConnect;
            TreeEntityTopo::Cylinder& cylinder = topoDataOut.mForest[cone.nodeConnect.parentNodeId1];
            cylinderConnect.mCylinderConnectId = cylinder.mCylinderConnectId; //cone.coneId 就是 cylinderID
            cylinderConnect.mCylinderId = cylinder.mCylinderId;
            cylinderConnect.mCylinderType = cone.attibute;
            if(cone.attibute == UpEmbed)
            {
                //拓扑关系内容 暂定为空
                //continue;/////////////zyl
                if(tree->isHasStick)
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                }
                else
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->stickNode->nodeId);
                }
            }
            else if(cone.attibute == DownEmbed)
            {
                cylinderConnect.mTopCylinderIds.push_back(tree->bottomPointVec[0]->nodeId);

            }
            else if(cone.attibute == DownLink)
            {
                for(ConeEntityImf& coneTemp:entity.cones) //DownLink 与 DownEmbed关联
                {
                    if(coneTemp.attibute == DownEmbed)
                    {
                        cylinderConnect.mBottCylinderIds.push_back(coneTemp.nodeConnect.parentNodeId1);
                        break;
                    }
                }
                cylinderConnect.mTopCylinderIds.push_back(tree->jointPointVec[0]->nodeId); //trunck的coneid就是 trunckDownNOdeId
                for(SphereEntityImf& sphereTemp:entity.spheres) //DownLink 与 BottEmbedSphere 关联, cylinder关联的 sphere 先存入下，再存入上
                {
                    if(sphereTemp.attribute == BottEmbedSphere)
                    {
                        cylinderConnect.mSphereIds.push_back(sphereTemp.nodeId);
                        break;
                    }
                }
                cylinderConnect.mSphereIds.push_back(tree->jointPointVec[0]->nodeId);//trunckDownNOdeId 同时也是 这个位置的 sphereid

            }
            else if(cone.attibute == Ground)
            {
                cylinderConnect.mTopCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                //zyl ground 支撑的 truncdown 位置没有sphere cylinderConnect.mSphereIds.push_back(tree->jointPointVec[0]->nodeId);
            }
            else if(cone.attibute == Trunk)// 出现分叉，遍历找出拓扑关系
            {

                for(auto& botNode:tree->bottomPointVec)
                {
                    cylinderConnect.mBottCylinderIds.push_back(botNode->nodeId);
                    if(botNode->nodeId == 166)
                    {
                        //assert(false);
                    }
                }
                if(!tree->isGroundTree) //ground Tree 的 trunckdown 位置 没有 sphere
                    cylinderConnect.mSphereIds.push_back(tree->jointPointVec[0]->nodeId);//順序是先加入 parentid,再加入 childid
                cylinderConnect.mSphereIds.push_back(tree->stickNode->nodeId);
                if(!tree->isHalfTree)//半树的 trunck 以上的区域是不显示的
                    cylinderConnect.mTopCylinderIds.push_back(tree->stickNode->nodeId);
                else
                {
                    int i=0;
                    i++;
                }
                if(!tree->isMergeFrom&& tree->isMergeTo)
                {
                    for(auto& treeEle:m_idToTreeMap)
                    {
                        if(treeEle.second ==nullptr)
                            continue;
                        if(treeEle.second->isMergeFrom && !treeEle.second->isMergeTo)
                        {
                            if(treeEle.second->mergeToTreeId == tree->treeId)
                            {
                                cylinderConnect.mTopCylinderIds.push_back(treeEle.second->stickNode->nodeId);
                            }
                        }
                    }
                }
            }
            else if(cone.attibute == Stick)
            {
                //就简化逻辑为 1段 stick 的情况, 简化逻辑为 trunck-->stick-->uplink,如果不简化则需要用 node中的pre指针获取父亲节点
                if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo)) //中央支撑或者单根树
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                }
                else
                {
                    TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                    cylinderConnect.mBottCylinderIds.push_back(mainCenterTree->jointPointVec[0]->nodeId);
                }
                if(tree->jointPointVec[0]->nodeId == 166)
                {
                    //assert(false);
                }
                cylinderConnect.mTopCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo)) //中央支撑或者单根树
                {
                    cylinderConnect.mSphereIds.push_back(tree->stickNode->nodeId);
                }
                else
                {
                    TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                    cylinderConnect.mSphereIds.push_back(mainCenterTree->stickNode->nodeId);

                }
                cylinderConnect.mSphereIds.push_back(tree->stickNode->childNodeList[0]->nodeId);

            }
            else if(cone.attibute == UpLink)
            {
                for(ConeEntityImf& coneTemp:entity.cones) //DownLink 与 DownEmbed关联
                {
                    if(coneTemp.attibute == UpEmbed)
                    {
                        cylinderConnect.mTopCylinderIds.push_back(coneTemp.nodeConnect.parentNodeId1);
                        break;
                    }
                }
                if(tree->isHasStick)
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->stickNode->nodeId);
                    if(tree->stickNode->childNodeList[0]->nodeId == 166)
                    {
                        //assert(false);
                    }
                }
                else //没有stick时有可能连接的是中央支撑的 trunck
                {
                    if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))
                    {
                        cylinderConnect.mBottCylinderIds.push_back(tree->jointPointVec[0]->nodeId);

                    }
                    else
                    {
                        TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                        cylinderConnect.mBottCylinderIds.push_back(mainCenterTree->jointPointVec[0]->nodeId);

                    }
                    if(tree->stickNode->nodeId == 166)
                    {
                        //assert(false);
                    }
                }
                if(tree->isHasStick)
                    cylinderConnect.mSphereIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                else
                {
                    if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))
                    {
                        cylinderConnect.mSphereIds.push_back(tree->stickNode->nodeId);
                    }
                    else
                    {
                        TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                        cylinderConnect.mSphereIds.push_back(mainCenterTree->stickNode->nodeId);

                    }
                }
                for(SphereEntityImf& sphereTemp:entity.spheres)
                {
                    if(sphereTemp.attribute == TopEmbedSphere)
                    {
                        cylinderConnect.mSphereIds.push_back(sphereTemp.nodeId);
                        break;
                    }
                }

            }

            treeConnect.mCylinderConnects[cylinderConnect.mCylinderConnectId] = std::move(cylinderConnect);
        }
        for(SphereEntityImf& sphere:entity.spheres)
        {
            //continue;/////////////////////////zyl
            TreeEntityTopo::SphereConnect sphereConnect;
            {
                TreeEntityTopo::Sphere& topoSphere = topoDataOut.mSpheres[sphere.nodeId];
                sphereConnect.mSphereConnectId =  topoSphere.mSphereConnectId;
                sphereConnect.mSphereId = topoSphere.mSphereId;
                sphereConnect.mSphereType = sphere.attribute;
                if(sphere.attribute == BottEmbedSphere )
                {
                    //拓扑关系内容 暂定为空
                    //continue;//////////////zyl
                    sphereConnect.mConnectCylinderIds.push_back(tree->bottomPointVec[0]->nodeId);

                }
                else if(sphere.attribute == TopEmbedSphere)
                {
                    if(tree->isHasStick)
                        sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                    else
                        sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->nodeId);

                }
                else if(sphereConnect.mSphereType == TrunckDownSphere)
                {
                    sphereConnect.mConnectCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                    for(auto& botEle:tree->bottomPointVec)
                        sphereConnect.mConnectCylinderIds.push_back(botEle->nodeId);
                }
                else if(sphereConnect.mSphereType == TrunckUpSphere) //出现分叉，需要遍历找到分叉的树,sphere 只属于独立树或者中央支撑树
                {
                    sphereConnect.mConnectCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                    if(!tree->isHalfTree)//半树的 trunck 以上的部分不会显示
                        sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->nodeId);
                    if(!tree->isMergeFrom&& tree->isMergeTo) //关联分叉树
                    {
                        for(auto& treeEle:m_idToTreeMap)
                        {
                            if(treeEle.second->isMergeFrom && !treeEle.second->isMergeTo)
                            {
                                if(treeEle.second->mergeToTreeId == tree->treeId)
                                {
                                    sphereConnect.mConnectCylinderIds.push_back(treeEle.second->stickNode->nodeId);
                                }
                            }
                        }
                    }

                }
                else if(sphereConnect.mSphereType == StickSphere) //多层 stick 暂时不考虑
                {

                }
                else if(sphereConnect.mSphereType == StickToLinkSphere)
                {
                    sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->nodeId);
                    sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                }

                treeConnect.mSphereConnects[sphereConnect.mSphereConnectId] = std::move(sphereConnect);
            }

        }
        topoDataOut.mTreeConnects[treeConnect.mTreeConnectId] = std::move(treeConnect);

    }
    //end_timer("start exchangeEntityImf2Topo = 3");

    //////////////crossbar 的数据加入新定义的结构体
    for(CrossBarEntityImf& crossEntity:supportTri.crossBarEntityList) //crossbar 的数据转换
    {
        TreeEntityTopo::Cross crossTopo;
        crossTopo.mCrossId = crossEntity.id;
        crossTopo.mEndTreeConnectId = crossEntity.endTreeId;
        crossTopo.mStartTreeConnectId = crossEntity.startTreeId;
        crossTopo.mEdgeNum = crossEntity.mEdgeNum;
        TreeEntityTopo::TNodePoint startP;
        startP.mNodeId = -1;
        startP.mRadius = crossEntity.startCircleR;
        startP.mPoint = {crossEntity.startPoint[0],crossEntity.startPoint[1],crossEntity.startPoint[2]};
        TreeEntityTopo::TNodePoint endP;
        endP.mNodeId = -1;
        endP.mRadius = crossEntity.endCircleR;
        endP.mPoint = {crossEntity.endPoint[0],crossEntity.endPoint[1],crossEntity.endPoint[2]};
        crossTopo.mPoints[0] = startP;
        crossTopo.mPoints[1] = endP;
        topoDataOut.mCrossS[crossTopo.mCrossId] = std::move(crossTopo);

        TreeEntityTopo::CrossConnect crossConnect;
        crossConnect.mEndTreeConnectId = crossEntity.endTreeId;
        crossConnect.mStartTreeConnectId = crossEntity.startTreeId;
        crossConnect.mCrossId = crossEntity.id;
        crossConnect.mCrossConnectId = TreeSupportConfigHelper::getRecordID();
        topoDataOut.mCrossS[crossEntity.id].mCrossConnectId = crossConnect.mCrossConnectId;

        /*
        if(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())
        { //考慮到有些情況只有 crossbar  数据，没有tree数据
            TreeEntityTopo::TreeConnect treeConnect;
            treeConnect.mTreeConnectId = crossConnect.mEndTreeConnectId;
            topoDataOut.mTreeConnects[crossConnect.mEndTreeConnectId] = std::move(treeConnect);
        }
        if(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end())
        {
            TreeEntityTopo::TreeConnect treeConnect;
            treeConnect.mTreeConnectId = crossConnect.mStartTreeConnectId;
            topoDataOut.mTreeConnects[crossConnect.mStartTreeConnectId] = std::move(treeConnect);
        }
        topoDataOut.mTreeConnects[crossConnect.mEndTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
        topoDataOut.mTreeConnects[crossConnect.mStartTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
        */
         if(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) != topoDataOut.mTreeConnects.end())
         {
             topoDataOut.mTreeConnects[crossConnect.mEndTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
         }
         if(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) != topoDataOut.mTreeConnects.end())
         {
             topoDataOut.mTreeConnects[crossConnect.mStartTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
         }


    }
    //end_timer("start exchangeEntityImf2Topo = 4");

    //////////////////////////////test
    if(isTest)
    {
        for(auto& ele:topoDataOut.mCrossS)
        {
            assert(ele.first >= 0);
            assert(ele.second.mCrossConnectId>=0);
            assert(ele.second.mCrossId>=0);
            assert(ele.second.mEndTreeConnectId>=0);
            assert(ele.second.mStartTreeConnectId>=0);
            //assert(ele.second.mPoints[0].mNodeId>=0); //可以为 -1
            //(ele.second.mPoints[1].mNodeId>=0);
            if( (topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) && (topoDataOut.mTreeConnects.find(ele.second.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())  )
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }

            if(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end())
            {
                assert(!(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end()));
            }
        }
        for(auto& ele:topoDataOut.mForest)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId>=0);
            assert(ele.second.mCylinderConnectId>=0);
            assert(ele.second.mCylinderId>=0);
            assert(ele.second.mPoints[0].mNodeId>=0);
            assert(ele.second.mPoints[1].mNodeId>=0);
            if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }
            auto& cylinderConnect = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mCylinderConnects;
            if(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end())
            {
                assert(!(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end()));
            }
            if(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end())
            {
                assert(!(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end()));
            }

        }
        for(auto& ele:topoDataOut.mSpheres)
        {
            assert(ele.first >= 0);
            assert(ele.second.mSphereConnectId >= 0);
            assert(ele.second.mSphereId >= 0);
            assert(ele.second.mTreeConnectId >= 0);
            if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }
            auto& sphereConnects = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mSphereConnects;
            if(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end())
            {
                assert(!(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end()));
            }
            if(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end())
            {
                assert(!(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end()));
            }
        }
        for(auto& ele:topoDataOut.mTreeConnects)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId >= 0);
            for(auto& crossConnectEle: ele.second.mCrossConnects)
            {
                TreeEntityTopo::CrossConnect& crossConnect = crossConnectEle.second;
                assert(crossConnect.mCrossConnectId >= 0);
                assert(crossConnectEle.first >= 0);
                if(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end())
                {
                    assert(!(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end()));
                }
                if(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end())
                {
                    assert(!(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
                if(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())
                {
                    assert(!(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
            }
            for(auto& sphereConnectEle: ele.second.mSphereConnects)
            {
                TreeEntityTopo::SphereConnect& sphereConnect = sphereConnectEle.second;
                assert(sphereConnect.mSphereConnectId >= 0);
                assert(sphereConnectEle.first >= 0);
                if(topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end())
                {
                    assert((topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end()));
                }
                for(auto& cylinderId: sphereConnect.mConnectCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
            }
            for(auto& cylinderConnectEle: ele.second.mCylinderConnects)
            {
                TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
                assert(cylinderConnect.mCylinderConnectId >= 0);
                assert(cylinderConnectEle.first >= 0);

                for(auto& cylinderId: cylinderConnect.mTopCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                for(auto& cylinderId: cylinderConnect.mBottCylinderIds)
                {
                    int type = cylinderConnect.mCylinderType;
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                for(auto& sphereId: cylinderConnect.mSphereIds)
                {
                    if(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end())
                    {
                        assert(!(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end()));
                    }
                }
                if(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end())
                {
                    assert(!(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end()));
                }


            }
        }

    }
    //end_timer("start exchangeEntityImf2Topo = 5");

    ///////////////////颠倒顺序
    for(auto& ele:topoDataOut.mForest)
    {
        TreeEntityTopo::Cylinder& cylinderTemp = ele.second;
        TreeEntityTopo::TNodePoint temp = cylinderTemp.mPoints[0];
        cylinderTemp.mPoints[0] = cylinderTemp.mPoints[1];
        cylinderTemp.mPoints[1] = temp;
    }
    for(auto& ele:topoDataOut.mTreeConnects)
    {
        for(auto& cylinderConnectEle:ele.second.mCylinderConnects)
        {
            TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
            if(cylinderConnect.mSphereIds.size() >1)
            {
                int temp = cylinderConnect.mSphereIds[0];
                cylinderConnect.mSphereIds[0] = cylinderConnect.mSphereIds[1];
                cylinderConnect.mSphereIds[1] = temp;
            }
        }
    }
    return true;
}
// 代码逻辑目前与 exchangeEntityImf2TopoForPreview 完全一致，后续需要考虑，结合联调效果再改。
bool TreeSupportLib::exchangeEntityImf2TopoUpdateForPreview(bool isTest,EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut)
{
    auto isSphereExistFun = [&](TreeEntityImf& entity,int sphereId)->bool{
        bool isExistSphere = false;
       for (auto& treeSphereEle : entity.spheres) //tree中存在对应的sphere,因为一截小柱子没有trunck 上的sphere
       {
           if (treeSphereEle.nodeId == sphereId)
           {
               isExistSphere = true;
               break;
           }
       }
       return isExistSphere;
    };
    EntityListImf supportTri = supportTriIn;
    for(TreeEntityImf& entity:supportTri.treeEntityList) //cylinder 的构建
    {
        for(ConeEntityImf& cone:entity.cones)
        {

            TreeEntityTopo::Cylinder cylinder;
            cylinder.mCylinderConnectId = TreeSupportConfigHelper::getRecordID();
            cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;
            cylinder.mTreeConnectId = entity.treeId;
            cylinder.mEdgeNum = cone.mEdgeNum;
            TreeEntityTopo::TNodePoint parentNodeP;
            parentNodeP.mRadius = cone.parentNodeCircleR;
            parentNodeP.mNodeId = cone.nodeConnect.parentNodeId1;
            parentNodeP.mPoint = {cone.parentNodeCenterP[0],cone.parentNodeCenterP[1],cone.parentNodeCenterP[2]};
            cylinder.mPoints[0] = parentNodeP;
            TreeEntityTopo::TNodePoint childNodeP;
            childNodeP.mRadius = cone.childNodeCircleR;
            childNodeP.mNodeId = cone.nodeConnect.childNodeId2;
            childNodeP.mPoint = {cone.childNodeCenterP[0],cone.childNodeCenterP[1],cone.childNodeCenterP[2]};
            cylinder.mPoints[1] = childNodeP;
            if(cone.attibute == UpEmbed) //插入深度这种先不考虑，后面完善，插入深度不属于拓扑结构中的元素
            {
                cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
                //cone.nodeConnect.parentNodeId1 = cylinder.mCylinderId; // 必须修改下传入的数据，否则后面的 cylinderConnect逻辑走不通

            }
            else if(cone.attibute == DownEmbed)
            { //自下而上的关系
                cylinder.mCylinderId = TreeSupportConfigHelper::getNodeAndTreeID();//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = cone.nodeConnect.childNodeId2;
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
            }
            topoDataOut.mForest[cylinder.mCylinderId] = std::move(cylinder);
        }
    }
    for(TreeEntityImf& entity:supportTri.treeEntityList) //sphere 的构建
    {
        for(SphereEntityImf& sphere:entity.spheres)
        {
            TreeEntityTopo::Sphere topoSphere;
            if(sphere.nodeId != -1) // 上下 插入深度的那个sphere 暂时不导出给客户端，前期简化逻辑
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = sphere.nodeId;
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mNodeId = sphere.nodeId;
                topoSphere.mPoint.mRadius = sphere.sphereCircleR; //这个数值应该是客户端去计算得到
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
            else //插入深度的球体
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = TreeSupportConfigHelper::getNodeAndTreeID(); //临时分配 id,后面考虑分配 leafnode  的id
                sphere.nodeId = topoSphere.mSphereId; //必须修改下传入的值，否则后续的 sphereConnect 无法建立
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mRadius = sphere.sphereCircleR;
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
        }
    }
    for(CrossBarEntityImf& crossEntity:supportTri.crossBarEntityList) //crossbar 的数据转换
    {
        TreeEntityTopo::Cross crossTopo;
        //crossTopo.mCrossId = crossEntity.id;
        crossTopo.mCrossId = TreeSupportConfigHelper::getNodeAndTreeID();
        crossTopo.mEndTreeConnectId = crossEntity.endTreeId;
        crossTopo.mStartTreeConnectId = crossEntity.startTreeId;
        crossTopo.mEdgeNum = crossEntity.mEdgeNum;
        TreeEntityTopo::TNodePoint startP;
        startP.mNodeId = -1;
        startP.mRadius = crossEntity.startCircleR;
        startP.mPoint = {crossEntity.startPoint[0],crossEntity.startPoint[1],crossEntity.startPoint[2]};
        TreeEntityTopo::TNodePoint endP;
        endP.mNodeId = -1;
        endP.mRadius = crossEntity.endCircleR;
        endP.mPoint = {crossEntity.endPoint[0],crossEntity.endPoint[1],crossEntity.endPoint[2]};
        crossTopo.mPoints[0] = startP;
        crossTopo.mPoints[1] = endP;
        topoDataOut.mCrossS[crossTopo.mCrossId] = std::move(crossTopo);

        TreeEntityTopo::CrossConnect crossConnect;
        crossConnect.mEndTreeConnectId = crossEntity.endTreeId;
        crossConnect.mStartTreeConnectId = crossEntity.startTreeId;
        //crossConnect.mCrossId = crossEntity.id;
        crossConnect.mCrossId = crossTopo.mCrossId;
        crossConnect.mCrossConnectId = TreeSupportConfigHelper::getRecordID();
        topoDataOut.mCrossS[crossTopo.mCrossId].mCrossConnectId = crossConnect.mCrossConnectId;
    }
    for(TreeEntityImf& entity:supportTri.treeEntityList)//建立 cone 的拓扑关系，插入深度暂时没纳入考虑
    {
        TreeEntityTopo::TreeConnect treeConnect;
        treeConnect.mTreeConnectId = entity.treeId;
        for(ConeEntityImf& cone:entity.cones)
        {
            TreeEntityTopo::CylinderConnect cylinderConnect;
            TreeEntityTopo::Cylinder& cylinder = topoDataOut.mForest[cone.nodeConnect.parentNodeId1];
            cylinderConnect.mCylinderConnectId = cylinder.mCylinderConnectId; //cone.coneId 就是 cylinderID
            cylinderConnect.mCylinderId = cylinder.mCylinderId;
            cylinderConnect.mCylinderType = cone.attibute;
            treeConnect.mCylinderConnects[cylinderConnect.mCylinderConnectId] = std::move(cylinderConnect);

        }
        for(SphereEntityImf& sphere:entity.spheres)
        {
            //continue;/////////////////////////zyl
            TreeEntityTopo::SphereConnect sphereConnect;
            {
                TreeEntityTopo::Sphere& topoSphere = topoDataOut.mSpheres[sphere.nodeId];
                sphereConnect.mSphereConnectId =  topoSphere.mSphereConnectId;
                sphereConnect.mSphereId = topoSphere.mSphereId;
                sphereConnect.mSphereType = sphere.attribute;
            }
            treeConnect.mSphereConnects[sphereConnect.mSphereConnectId] = std::move(sphereConnect);
        }
        topoDataOut.mTreeConnects[treeConnect.mTreeConnectId] = std::move(treeConnect);
    }

    ///////////////////颠倒顺序
    for(auto& ele:topoDataOut.mForest)
    {
        TreeEntityTopo::Cylinder& cylinderTemp = ele.second;
        TreeEntityTopo::TNodePoint temp = cylinderTemp.mPoints[0];
        cylinderTemp.mPoints[0] = cylinderTemp.mPoints[1];
        cylinderTemp.mPoints[1] = temp;
    }
    for(auto& ele:topoDataOut.mTreeConnects)
    {
        for(auto& cylinderConnectEle:ele.second.mCylinderConnects)
        {
            TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
            if(cylinderConnect.mSphereIds.size() >1)
            {
                int temp = cylinderConnect.mSphereIds[0];
                cylinderConnect.mSphereIds[0] = cylinderConnect.mSphereIds[1];
                cylinderConnect.mSphereIds[1] = temp;
            }
        }
    }
    return true;
}
bool TreeSupportLib::exchangeEntityImf2TopoUpdate(bool isTest,EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut)
{
    //exchangeEntityImf2TopoForPreview(supportTriIn,topoDataOut);//需要支持预览模式
    //return true;

    auto isSphereExistFun = [&](TreeEntityImf& entity,int sphereId)->bool{
        bool isExistSphere = false;
       for (auto& treeSphereEle : entity.spheres) //tree中存在对应的sphere,因为一截小柱子没有trunck 上的sphere
       {
           if (treeSphereEle.nodeId == sphereId)
           {
               isExistSphere = true;
               break;
           }
       }
       return isExistSphere;
    };
    start_timer();
    EntityListImf supportTri = supportTriIn;
    for(TreeEntityImf& entity:supportTri.treeEntityList) //cylinder 的构建
    {
        for(ConeEntityImf& cone:entity.cones)
        {

            TreeEntityTopo::Cylinder cylinder;
            cylinder.mCylinderConnectId = TreeSupportConfigHelper::getRecordID();
            cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;
            cylinder.mTreeConnectId = entity.treeId;
            cylinder.mEdgeNum = cone.mEdgeNum;
            TreeEntityTopo::TNodePoint parentNodeP;
            parentNodeP.mRadius = cone.parentNodeCircleR;
            parentNodeP.mNodeId = cone.nodeConnect.parentNodeId1;
            parentNodeP.mPoint = {cone.parentNodeCenterP[0],cone.parentNodeCenterP[1],cone.parentNodeCenterP[2]};
            cylinder.mPoints[0] = parentNodeP;
            TreeEntityTopo::TNodePoint childNodeP;
            childNodeP.mRadius = cone.childNodeCircleR;
            childNodeP.mNodeId = cone.nodeConnect.childNodeId2;
            childNodeP.mPoint = {cone.childNodeCenterP[0],cone.childNodeCenterP[1],cone.childNodeCenterP[2]};
            cylinder.mPoints[1] = childNodeP;
            if(cone.attibute == UpEmbed) //插入深度这种先不考虑，后面完善，插入深度不属于拓扑结构中的元素
            {
                cylinder.mCylinderId = cone.nodeConnect.parentNodeId1;//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = TreeSupportConfigHelper::getNodeAndTreeID();
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
                //cone.nodeConnect.parentNodeId1 = cylinder.mCylinderId; // 必须修改下传入的数据，否则后面的 cylinderConnect逻辑走不通

            }
            else if(cone.attibute == DownEmbed)
            { //自下而上的关系
                cylinder.mCylinderId = TreeSupportConfigHelper::getNodeAndTreeID();//后期考虑用 leafNode 的id ,此处修改为 leafNodce 的id,但connect拓扑数据中不要做关联
                cylinder.mPoints[0].mNodeId = cylinder.mCylinderId;
                cylinder.mPoints[1].mNodeId = cone.nodeConnect.childNodeId2;
                cone.nodeConnect.parentNodeId1 = cylinder.mPoints[0].mNodeId;
                cone.nodeConnect.childNodeId2 = cylinder.mPoints[1].mNodeId;
            }
            topoDataOut.mForest[cylinder.mCylinderId] = std::move(cylinder);
        }
    }
    //end_timer("start exchangeEntityImf2Topo = 1");

    for(TreeEntityImf& entity:supportTri.treeEntityList) //sphere 的构建
    {
        for(SphereEntityImf& sphere:entity.spheres)
        {
            TreeEntityTopo::Sphere topoSphere;
            if(sphere.nodeId != -1) // 上下 插入深度的那个sphere 暂时不导出给客户端，前期简化逻辑
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = sphere.nodeId;
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mNodeId = sphere.nodeId;
                topoSphere.mPoint.mRadius = sphere.sphereCircleR; //这个数值应该是客户端去计算得到
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
            else //插入深度的球体
            {
                topoSphere.mSphereConnectId = TreeSupportConfigHelper::getRecordID();
                topoSphere.mSphereId = TreeSupportConfigHelper::getNodeAndTreeID(); //临时分配 id,后面考虑分配 leafnode  的id
                sphere.nodeId = topoSphere.mSphereId; //必须修改下传入的值，否则后续的 sphereConnect 无法建立
                topoSphere.mTreeConnectId = entity.treeId;
                topoSphere.mPoint = {sphere.sphereCenterP[0],sphere.sphereCenterP[1],sphere.sphereCenterP[2]};
                topoSphere.mPoint.mRadius = sphere.sphereCircleR;
                topoDataOut.mSpheres[topoSphere.mSphereId] = std::move(topoSphere);
            }
        }
    }
    //end_timer("start exchangeEntityImf2Topo = 2");

    for(TreeEntityImf& entity:supportTri.treeEntityList)//建立 cone 的拓扑关系，插入深度暂时没纳入考虑
    {
        TreeEntityTopo::TreeConnect treeConnect;
        treeConnect.mTreeConnectId = entity.treeId;
        TreeMy* tree =  m_idToTreeMap[entity.treeId];
        for(ConeEntityImf& cone:entity.cones)
        {
            TreeEntityTopo::CylinderConnect cylinderConnect;
            TreeEntityTopo::Cylinder& cylinder = topoDataOut.mForest[cone.nodeConnect.parentNodeId1];
            cylinderConnect.mCylinderConnectId = cylinder.mCylinderConnectId; //cone.coneId 就是 cylinderID
            cylinderConnect.mCylinderId = cylinder.mCylinderId;
            cylinderConnect.mCylinderType = cone.attibute;
            if(cone.attibute == UpEmbed)
            {
                //拓扑关系内容 暂定为空
                //continue;/////////////zyl
                if(tree->isHasStick)
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                }
                else
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->stickNode->nodeId);
                }
            }
            else if(cone.attibute == DownEmbed)
            {
                cylinderConnect.mTopCylinderIds.push_back(tree->bottomPointVec[0]->nodeId);

            }
            else if(cone.attibute == DownLink)
            {
                for(ConeEntityImf& coneTemp:entity.cones) //DownLink 与 DownEmbed关联
                {
                    if(coneTemp.attibute == DownEmbed)
                    {
                        cylinderConnect.mBottCylinderIds.push_back(coneTemp.nodeConnect.parentNodeId1);
                        break;
                    }
                }
                cylinderConnect.mTopCylinderIds.push_back(tree->jointPointVec[0]->nodeId); //trunck的coneid就是 trunckDownNOdeId
                for(SphereEntityImf& sphereTemp:entity.spheres) //DownLink 与 BottEmbedSphere 关联, cylinder关联的 sphere 先存入下，再存入上
                {
                    if(sphereTemp.attribute == BottEmbedSphere)
                    {
                        cylinderConnect.mSphereIds.push_back(sphereTemp.nodeId);
                        break;
                    }
                }

               if (isSphereExistFun(entity,tree->jointPointVec[0]->nodeId))
                cylinderConnect.mSphereIds.push_back(tree->jointPointVec[0]->nodeId);//trunckDownNOdeId 同时也是 这个位置的 sphereid

            }
            else if(cone.attibute == Ground)
            {
                if (isSphereExistFun(entity,tree->jointPointVec[0]->nodeId))
                cylinderConnect.mTopCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                //zyl ground 支撑的 truncdown 位置没有sphere cylinderConnect.mSphereIds.push_back(tree->jointPointVec[0]->nodeId);
            }
            else if(cone.attibute == Trunk)// 出现分叉，遍历找出拓扑关系
            {

                for(auto& botNode:tree->bottomPointVec)
                {
                    cylinderConnect.mBottCylinderIds.push_back(botNode->nodeId);
                    if(botNode->nodeId == 166)
                    {
                        //assert(false);
                    }
                }
                if(!tree->isGroundTree) //ground Tree 的 trunckdown 位置 没有 sphere
                {

                    if (isSphereExistFun(entity,tree->jointPointVec[0]->nodeId))
                    cylinderConnect.mSphereIds.push_back(tree->jointPointVec[0]->nodeId);//順序是先加入 parentid,再加入 childid
                }
               if (isSphereExistFun(entity,tree->stickNode->nodeId))
                cylinderConnect.mSphereIds.push_back(tree->stickNode->nodeId);
                if(!tree->isHalfTree)//半树的 trunck 以上的区域是不显示的
                    cylinderConnect.mTopCylinderIds.push_back(tree->stickNode->nodeId);
                else
                {
                    int i=0;
                    i++;
                }
                if(!tree->isMergeFrom&& tree->isMergeTo)
                {
                    for(auto& treeEle:m_idToTreeMap)
                    {
                        if(treeEle.second ==nullptr)
                            continue;
                        if(treeEle.second->isMergeFrom && !treeEle.second->isMergeTo)
                        {
                            if(treeEle.second->mergeToTreeId == tree->treeId)
                            {
                                cylinderConnect.mTopCylinderIds.push_back(treeEle.second->stickNode->nodeId);
                            }
                        }
                    }
                }
            }
            else if(cone.attibute == Stick)
            {
                //就简化逻辑为 1段 stick 的情况, 简化逻辑为 trunck-->stick-->uplink,如果不简化则需要用 node中的pre指针获取父亲节点
                if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo)) //中央支撑或者单根树
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                }
                else
                {
                    TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                    cylinderConnect.mBottCylinderIds.push_back(mainCenterTree->jointPointVec[0]->nodeId);
                }
                if(tree->jointPointVec[0]->nodeId == 166)
                {
                    //assert(false);
                }
                cylinderConnect.mTopCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo)) //中央支撑或者单根树
                {

                   if (isSphereExistFun(entity,tree->stickNode->nodeId))
                    cylinderConnect.mSphereIds.push_back(tree->stickNode->nodeId);
                }
                else
                {
                    TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                    cylinderConnect.mSphereIds.push_back(mainCenterTree->stickNode->nodeId);

                }
               if (isSphereExistFun(entity,tree->stickNode->childNodeList[0]->nodeId))
                cylinderConnect.mSphereIds.push_back(tree->stickNode->childNodeList[0]->nodeId);

            }
            else if(cone.attibute == UpLink)
            {
                for(ConeEntityImf& coneTemp:entity.cones) //DownLink 与 DownEmbed关联
                {
                    if(coneTemp.attibute == UpEmbed)
                    {
                        cylinderConnect.mTopCylinderIds.push_back(coneTemp.nodeConnect.parentNodeId1);
                        break;
                    }
                }
                if(tree->isHasStick)
                {
                    cylinderConnect.mBottCylinderIds.push_back(tree->stickNode->nodeId);
                    if(tree->stickNode->childNodeList[0]->nodeId == 166)
                    {
                        //assert(false);
                    }
                }
                else //没有stick时有可能连接的是中央支撑的 trunck
                {
                    if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))
                    {
                        cylinderConnect.mBottCylinderIds.push_back(tree->jointPointVec[0]->nodeId);

                    }
                    else
                    {
                        TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                        cylinderConnect.mBottCylinderIds.push_back(mainCenterTree->jointPointVec[0]->nodeId);

                    }
                    if(tree->stickNode->nodeId == 166)
                    {
                        //assert(false);
                    }
                }
                if(tree->isHasStick)
                {
                    if (isSphereExistFun(entity,tree->stickNode->childNodeList[0]->nodeId))
                    cylinderConnect.mSphereIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                }
                else
                {
                    if((!tree->isMergeFrom&& tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))
                    {
                        if (isSphereExistFun(entity,tree->stickNode->nodeId))
                        cylinderConnect.mSphereIds.push_back(tree->stickNode->nodeId);
                    }
                    else
                    {
                        TreeMy* mainCenterTree =  m_idToTreeMap[tree->mergeToTreeId];
                        cylinderConnect.mSphereIds.push_back(mainCenterTree->stickNode->nodeId);

                    }
                }
                for(SphereEntityImf& sphereTemp:entity.spheres)
                {
                    if(sphereTemp.attribute == TopEmbedSphere)
                    {
                        cylinderConnect.mSphereIds.push_back(sphereTemp.nodeId);
                        break;
                    }
                }

            }

            treeConnect.mCylinderConnects[cylinderConnect.mCylinderConnectId] = std::move(cylinderConnect);
        }
        for(SphereEntityImf& sphere:entity.spheres)
        {
            //continue;/////////////////////////zyl
            TreeEntityTopo::SphereConnect sphereConnect;
            {
                TreeEntityTopo::Sphere& topoSphere = topoDataOut.mSpheres[sphere.nodeId];
                sphereConnect.mSphereConnectId =  topoSphere.mSphereConnectId;
                sphereConnect.mSphereId = topoSphere.mSphereId;
                sphereConnect.mSphereType = sphere.attribute;
                if(sphere.attribute == BottEmbedSphere )
                {
                    //拓扑关系内容 暂定为空
                    //continue;//////////////zyl
                    sphereConnect.mConnectCylinderIds.push_back(tree->bottomPointVec[0]->nodeId);

                }
                else if(sphere.attribute == TopEmbedSphere)
                {
                    if(tree->isHasStick)
                        sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                    else
                        sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->nodeId);

                }
                else if(sphereConnect.mSphereType == TrunckDownSphere)
                {
                    sphereConnect.mConnectCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                    for(auto& botEle:tree->bottomPointVec)
                        sphereConnect.mConnectCylinderIds.push_back(botEle->nodeId);
                }
                else if(sphereConnect.mSphereType == TrunckUpSphere) //出现分叉，需要遍历找到分叉的树,sphere 只属于独立树或者中央支撑树
                {
                    sphereConnect.mConnectCylinderIds.push_back(tree->jointPointVec[0]->nodeId);
                    if(!tree->isHalfTree)//半树的 trunck 以上的部分不会显示
                        sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->nodeId);
                    if(!tree->isMergeFrom&& tree->isMergeTo) //关联分叉树
                    {
                        for(auto& treeEle:m_idToTreeMap)
                        {
                            if(treeEle.second->isMergeFrom && !treeEle.second->isMergeTo)
                            {
                                if(treeEle.second->mergeToTreeId == tree->treeId)
                                {
                                    sphereConnect.mConnectCylinderIds.push_back(treeEle.second->stickNode->nodeId);
                                }
                            }
                        }
                    }

                }
                else if(sphereConnect.mSphereType == StickSphere) //多层 stick 暂时不考虑
                {

                }
                else if(sphereConnect.mSphereType == StickToLinkSphere)
                {
                    sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->nodeId);
                    sphereConnect.mConnectCylinderIds.push_back(tree->stickNode->childNodeList[0]->nodeId);
                }

                treeConnect.mSphereConnects[sphereConnect.mSphereConnectId] = std::move(sphereConnect);
            }

        }
        topoDataOut.mTreeConnects[treeConnect.mTreeConnectId] = std::move(treeConnect);

    }
    //end_timer("start exchangeEntityImf2Topo = 3");

    //////////////crossbar 的数据加入新定义的结构体
    for(CrossBarEntityImf& crossEntity:supportTri.crossBarEntityList) //crossbar 的数据转换
    {
        TreeEntityTopo::Cross crossTopo;
        crossTopo.mCrossId = crossEntity.id;
        crossTopo.mEndTreeConnectId = crossEntity.endTreeId;
        crossTopo.mStartTreeConnectId = crossEntity.startTreeId;
        crossTopo.mEdgeNum = crossEntity.mEdgeNum;
        TreeEntityTopo::TNodePoint startP;
        startP.mNodeId = -1;
        startP.mRadius = crossEntity.startCircleR;
        startP.mPoint = {crossEntity.startPoint[0],crossEntity.startPoint[1],crossEntity.startPoint[2]};
        TreeEntityTopo::TNodePoint endP;
        endP.mNodeId = -1;
        endP.mRadius = crossEntity.endCircleR;
        endP.mPoint = {crossEntity.endPoint[0],crossEntity.endPoint[1],crossEntity.endPoint[2]};
        crossTopo.mPoints[0] = startP;
        crossTopo.mPoints[1] = endP;
        topoDataOut.mCrossS[crossTopo.mCrossId] = std::move(crossTopo);

        TreeEntityTopo::CrossConnect crossConnect;
        crossConnect.mEndTreeConnectId = crossEntity.endTreeId;
        crossConnect.mStartTreeConnectId = crossEntity.startTreeId;
        crossConnect.mCrossId = crossEntity.id;
        crossConnect.mCrossConnectId = TreeSupportConfigHelper::getRecordID();
        topoDataOut.mCrossS[crossEntity.id].mCrossConnectId = crossConnect.mCrossConnectId;

        /*
        if(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())
        { //考慮到有些情況只有 crossbar  数据，没有tree数据
            TreeEntityTopo::TreeConnect treeConnect;
            treeConnect.mTreeConnectId = crossConnect.mEndTreeConnectId;
            topoDataOut.mTreeConnects[crossConnect.mEndTreeConnectId] = std::move(treeConnect);
        }
        if(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end())
        {
            TreeEntityTopo::TreeConnect treeConnect;
            treeConnect.mTreeConnectId = crossConnect.mStartTreeConnectId;
            topoDataOut.mTreeConnects[crossConnect.mStartTreeConnectId] = std::move(treeConnect);
        }
        topoDataOut.mTreeConnects[crossConnect.mEndTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
        topoDataOut.mTreeConnects[crossConnect.mStartTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
        */
         if(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) != topoDataOut.mTreeConnects.end())
         {
             topoDataOut.mTreeConnects[crossConnect.mEndTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
         }
         if(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) != topoDataOut.mTreeConnects.end())
         {
             topoDataOut.mTreeConnects[crossConnect.mStartTreeConnectId].mCrossConnects[crossConnect.mCrossConnectId] = crossConnect;
         }


    }
    //end_timer("start exchangeEntityImf2Topo = 4");

    //////////////////////////////test
    if(isTest)
    {
        for(auto& ele:topoDataOut.mCrossS)
        {
            assert(ele.first >= 0);
            assert(ele.second.mCrossConnectId>=0);
            assert(ele.second.mCrossId>=0);
            assert(ele.second.mEndTreeConnectId>=0);
            assert(ele.second.mStartTreeConnectId>=0);
            //assert(ele.second.mPoints[0].mNodeId>=0); //可以为 -1
            //(ele.second.mPoints[1].mNodeId>=0);
            if( (topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) && (topoDataOut.mTreeConnects.find(ele.second.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())  )
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }

            if(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end())
            {
                assert(!(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end()));
            }
        }
        for(auto& ele:topoDataOut.mForest)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId>=0);
            assert(ele.second.mCylinderConnectId>=0);
            assert(ele.second.mCylinderId>=0);
            assert(ele.second.mPoints[0].mNodeId>=0);
            assert(ele.second.mPoints[1].mNodeId>=0);
            if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }
            auto& cylinderConnect = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mCylinderConnects;
            if(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end())
            {
                assert(!(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end()));
            }
            if(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end())
            {
                assert(!(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end()));
            }

        }
        for(auto& ele:topoDataOut.mSpheres)
        {
            assert(ele.first >= 0);
            assert(ele.second.mSphereConnectId >= 0);
            assert(ele.second.mSphereId >= 0);
            assert(ele.second.mTreeConnectId >= 0);
            if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }
            auto& sphereConnects = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mSphereConnects;
            if(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end())
            {
                assert(!(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end()));
            }
            if(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end())
            {
                assert(!(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end()));
            }
        }
        for(auto& ele:topoDataOut.mTreeConnects)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId >= 0);
            for(auto& crossConnectEle: ele.second.mCrossConnects)
            {
                TreeEntityTopo::CrossConnect& crossConnect = crossConnectEle.second;
                assert(crossConnect.mCrossConnectId >= 0);
                assert(crossConnectEle.first >= 0);
                if(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end())
                {
                    assert(!(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end()));
                }
                if(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end())
                {
                    assert(!(topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
                if(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())
                {
                    assert(!(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
            }
            for(auto& sphereConnectEle: ele.second.mSphereConnects)
            {
                TreeEntityTopo::SphereConnect& sphereConnect = sphereConnectEle.second;
                assert(sphereConnect.mSphereConnectId >= 0);
                assert(sphereConnectEle.first >= 0);
                if(topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end())
                {
                    assert((topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end()));
                }
                for(auto& cylinderId: sphereConnect.mConnectCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
            }
            for(auto& cylinderConnectEle: ele.second.mCylinderConnects)
            {
                TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
                assert(cylinderConnect.mCylinderConnectId >= 0);
                assert(cylinderConnectEle.first >= 0);

                for(auto& cylinderId: cylinderConnect.mTopCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                for(auto& cylinderId: cylinderConnect.mBottCylinderIds)
                {
                    int type = cylinderConnect.mCylinderType;
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                for(auto& sphereId: cylinderConnect.mSphereIds)
                {
                    if(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end())
                    {
                        assert(!(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end()));
                    }
                }
                if(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end())
                {
                    assert(!(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end()));
                }


            }
        }

    }
    //end_timer("start exchangeEntityImf2Topo = 5");

    ///////////////////颠倒顺序
    for(auto& ele:topoDataOut.mForest)
    {
        TreeEntityTopo::Cylinder& cylinderTemp = ele.second;
        TreeEntityTopo::TNodePoint temp = cylinderTemp.mPoints[0];
        cylinderTemp.mPoints[0] = cylinderTemp.mPoints[1];
        cylinderTemp.mPoints[1] = temp;
    }
    for(auto& ele:topoDataOut.mTreeConnects)
    {
        for(auto& cylinderConnectEle:ele.second.mCylinderConnects)
        {
            TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
            if(cylinderConnect.mSphereIds.size() >1)
            {
                int temp = cylinderConnect.mSphereIds[0];
                cylinderConnect.mSphereIds[0] = cylinderConnect.mSphereIds[1];
                cylinderConnect.mSphereIds[1] = temp;
            }
        }
    }
    return true;
}

bool TreeSupportLib::exchangeOneTreeCreateHandleEntityImf2Topo(bool isPreview,OneTreeCreateHandleEntityImf& supportTri,TreeEntityTopo& topoDataOut)
{
    EntityListImf supportTriListIn;
    supportTriListIn.treeEntityList.push_back(supportTri.treeEntity);
    supportTriListIn.crossBarEntityList = supportTri.crossBarEntityList;
    //bool isPreview = true;
    if(isPreview)
    {
        exchangeEntityImf2TopoForPreview(supportTriListIn, topoDataOut);
    }
    else
    {
#ifdef UPDATE_TREE_CREATE_METHOD
        exchangeEntityImf2TopoUpdate(false,supportTriListIn, topoDataOut);
        //exchangeEntityImf2Topo(false,supportTriListIn, topoDataOut);

#else
        exchangeEntityImf2Topo(false,supportTriListIn, topoDataOut);
#endif
        if(true)
        {
            for(auto& ele:topoDataOut.mCrossS)
            {
                assert(ele.first >= 0);
                assert(ele.second.mCrossConnectId>=0);
                assert(ele.second.mCrossId>=0);
                assert(ele.second.mEndTreeConnectId>=0);
                assert(ele.second.mStartTreeConnectId>=0);
                //assert(ele.second.mPoints[0].mNodeId>=0); //可以为 -1
                //(ele.second.mPoints[1].mNodeId>=0);
                if( (topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) && (topoDataOut.mTreeConnects.find(ele.second.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())  )
                {
                    assert(!(topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }

                if(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end())
                {
                    assert(!(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end()));
                }
            }
            for(auto& ele:topoDataOut.mForest)
            {
                assert(ele.first >= 0);
                assert(ele.second.mTreeConnectId>=0);
                assert(ele.second.mCylinderConnectId>=0);
                assert(ele.second.mCylinderId>=0);
                assert(ele.second.mPoints[0].mNodeId>=0);
                assert(ele.second.mPoints[1].mNodeId>=0);
                if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
                {
                    assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
                auto& cylinderConnect = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mCylinderConnects;
                if(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end())
                {
                    assert(!(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end()));
                }
                if(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end())
                {
                    assert(!(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end()));
                }

            }
            for(auto& ele:topoDataOut.mSpheres)
            {
                assert(ele.first >= 0);
                assert(ele.second.mSphereConnectId >= 0);
                assert(ele.second.mSphereId >= 0);
                assert(ele.second.mTreeConnectId >= 0);
                if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
                {
                    assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
                auto& sphereConnects = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mSphereConnects;
                if(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end())
                {
                    assert(!(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end()));
                }
                if(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end())
                {
                    assert(!(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end()));
                }
            }
            for(auto& ele:topoDataOut.mTreeConnects)
            {
                assert(ele.first >= 0);
                assert(ele.second.mTreeConnectId >= 0);
                for(auto& crossConnectEle: ele.second.mCrossConnects)
                {
                    TreeEntityTopo::CrossConnect& crossConnect = crossConnectEle.second;
                    assert(crossConnect.mCrossConnectId >= 0);
                    assert(crossConnectEle.first >= 0);
                    if(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end())
                    {
                        assert(!(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end()));
                    }

                    if((topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()) &&
                            (topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) )
                    {
                        assert(!(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()));
                    }
                }
                for(auto& sphereConnectEle: ele.second.mSphereConnects)
                {
                    TreeEntityTopo::SphereConnect& sphereConnect = sphereConnectEle.second;
                    assert(sphereConnect.mSphereConnectId >= 0);
                    assert(sphereConnectEle.first >= 0);
                    if(topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end())
                    {
                        assert((topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end()));
                    }
                    for(auto& cylinderId: sphereConnect.mConnectCylinderIds)
                    {
                        if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                        {
                            assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                        }
                    }
                }
                for(auto& cylinderConnectEle: ele.second.mCylinderConnects)
                {
                    TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
                    assert(cylinderConnect.mCylinderConnectId >= 0);
                    assert(cylinderConnectEle.first >= 0);



                    if(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end()));
                    }


                }
            }

        }


    }

    return true;
}
bool TreeSupportLib::exchangeOneTreeMoveHandleEntityImf2Topo(OneTreeMoveHandleEntityImf& supportTri,TreeEntityTopo& topoDataOut)
{
    EntityListImf supportTriListIn;
    supportTriListIn.treeEntityList = supportTri.treeEntityList;
    supportTriListIn.crossBarEntityList = supportTri.crossBarEntityList;
#ifdef UPDATE_TREE_CREATE_METHOD
    exchangeEntityImf2TopoUpdate(false, supportTriListIn, topoDataOut);
#else
    exchangeEntityImf2Topo(false,supportTriListIn, topoDataOut);
#endif // DEBUG


    if(true)
    {
        for(auto& ele:topoDataOut.mCrossS)
        {
            assert(ele.first >= 0);
            assert(ele.second.mCrossConnectId>=0);
            assert(ele.second.mCrossId>=0);
            assert(ele.second.mEndTreeConnectId>=0);
            assert(ele.second.mStartTreeConnectId>=0);
            //assert(ele.second.mPoints[0].mNodeId>=0); //可以为 -1
            //(ele.second.mPoints[1].mNodeId>=0);
            if( (topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) && (topoDataOut.mTreeConnects.find(ele.second.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())  )
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }

            if(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end())
            {
                assert(!(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end()));
            }
        }
        for(auto& ele:topoDataOut.mForest)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId>=0);
            assert(ele.second.mCylinderConnectId>=0);
            assert(ele.second.mCylinderId>=0);
            assert(ele.second.mPoints[0].mNodeId>=0);
            assert(ele.second.mPoints[1].mNodeId>=0);
            if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }
            auto& cylinderConnect = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mCylinderConnects;
            if(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end())
            {
                assert(!(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end()));
            }
            if(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end())
            {
                assert(!(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end()));
            }

        }
        for(auto& ele:topoDataOut.mSpheres)
        {
            assert(ele.first >= 0);
            assert(ele.second.mSphereConnectId >= 0);
            assert(ele.second.mSphereId >= 0);
            assert(ele.second.mTreeConnectId >= 0);

            auto& sphereConnects = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mSphereConnects;
            if(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end())
            {
                assert(!(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end()));
            }
            if(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end())
            {
                assert(!(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end()));
            }
        }
        for(auto& ele:topoDataOut.mTreeConnects)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId >= 0);
            for(auto& crossConnectEle: ele.second.mCrossConnects)
            {
                TreeEntityTopo::CrossConnect& crossConnect = crossConnectEle.second;
                assert(crossConnect.mCrossConnectId >= 0);
                assert(crossConnectEle.first >= 0);
                if(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end())
                {
                    assert(!(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end()));
                }
                if((topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()) &&
                        (topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) )
                {
                    assert(!(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
            }
            for(auto& sphereConnectEle: ele.second.mSphereConnects)
            {
                TreeEntityTopo::SphereConnect& sphereConnect = sphereConnectEle.second;
                assert(sphereConnect.mSphereConnectId >= 0);
                assert(sphereConnectEle.first >= 0);
                if(topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end())
                {
                    assert((topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end()));
                }
                /*
                for(auto& cylinderId: sphereConnect.mConnectCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                */
            }
            for(auto& cylinderConnectEle: ele.second.mCylinderConnects)
            {
                TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
                assert(cylinderConnect.mCylinderConnectId >= 0);
                assert(cylinderConnectEle.first >= 0);
                /*
                for(auto& cylinderId: cylinderConnect.mTopCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                for(auto& cylinderId: cylinderConnect.mBottCylinderIds)
                {
                    int type = cylinderConnect.mCylinderType;
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }*/
                /*
                for(auto& sphereId: cylinderConnect.mSphereIds)
                {
                    if(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end())
                    {
                        assert(!(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end()));
                    }
                }
                */
                if(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end())
                {
                    assert(!(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end()));
                }


            }
        }

    }

    return true;
}
bool TreeSupportLib::exchangeCrossBarEntityListImf2Topo(bool isPreview,CrossBarEntityListImf& supportTri,TreeEntityTopo& topoDataOut)
{
    EntityListImf supportTriListIn;
    supportTriListIn.crossBarEntityList = supportTri;
    if(isPreview)
    {
        exchangeEntityImf2TopoForPreview(supportTriListIn, topoDataOut);
    }
    else
    {
        exchangeEntityImf2Topo(false,supportTriListIn, topoDataOut);

        if(true)
        {
            for(auto& ele:topoDataOut.mCrossS)
            {
                assert(ele.first >= 0);
                assert(ele.second.mCrossConnectId>=0);
                assert(ele.second.mCrossId>=0);
                assert(ele.second.mEndTreeConnectId>=0);
                assert(ele.second.mStartTreeConnectId>=0);


                if(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end())
                {
                    assert(!(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end()));
                }
            }
            for(auto& ele:topoDataOut.mForest)
            {
                assert(ele.first >= 0);
                assert(ele.second.mTreeConnectId>=0);
                assert(ele.second.mCylinderConnectId>=0);
                assert(ele.second.mCylinderId>=0);
                assert(ele.second.mPoints[0].mNodeId>=0);
                assert(ele.second.mPoints[1].mNodeId>=0);
                if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
                {
                    assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
                auto& cylinderConnect = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mCylinderConnects;
                if(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end())
                {
                    assert(!(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end()));
                }
                if(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end())
                {
                    assert(!(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end()));
                }

            }

            for(auto& ele:topoDataOut.mTreeConnects)
            {
                assert(ele.first >= 0);
                assert(ele.second.mTreeConnectId >= 0);
                for(auto& crossConnectEle: ele.second.mCrossConnects)
                {
                    TreeEntityTopo::CrossConnect& crossConnect = crossConnectEle.second;
                    assert(crossConnect.mCrossConnectId >= 0);
                    assert(crossConnectEle.first >= 0);
                    if(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end())
                    {
                        assert(!(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end()));
                    }

                }
                for(auto& sphereConnectEle: ele.second.mSphereConnects)
                {
                    TreeEntityTopo::SphereConnect& sphereConnect = sphereConnectEle.second;
                    assert(sphereConnect.mSphereConnectId >= 0);
                    assert(sphereConnectEle.first >= 0);
                    if(topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end())
                    {
                        assert((topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end()));
                    }
                    for(auto& cylinderId: sphereConnect.mConnectCylinderIds)
                    {
                        if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                        {
                            assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                        }
                    }
                }
                for(auto& cylinderConnectEle: ele.second.mCylinderConnects)
                {
                    TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
                    assert(cylinderConnect.mCylinderConnectId >= 0);
                    assert(cylinderConnectEle.first >= 0);

                    for(auto& cylinderId: cylinderConnect.mTopCylinderIds)
                    {
                        if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                        {
                            assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                        }
                    }
                    for(auto& cylinderId: cylinderConnect.mBottCylinderIds)
                    {
                        int type = cylinderConnect.mCylinderType;
                        if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                        {
                            assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                        }
                    }
                    for(auto& sphereId: cylinderConnect.mSphereIds)
                    {
                        if(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end())
                        {
                            assert(!(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end()));
                        }
                    }
                    if(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end()));
                    }


                }
            }

        }


    }
    return true;
}

bool TreeSupportLib::exchangeStyleEditEntityImf2Topo(EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut)
{

    exchangeEntityImf2Topo(false,supportTriIn, topoDataOut);
    /* //排查问题时，该段代码可以方便快速在QT 调试中观察到相关数值
    std::vector<TreeEntityTopo::Cylinder> cylinderV;
    std::vector<std::array<float, 3> > pointV;
    for(auto& ele:topoDataOut.mForest)
    {
        cylinderV.push_back(ele.second);
        pointV.push_back(ele.second.mPoints[0].mPoint);
        pointV.push_back(ele.second.mPoints[1].mPoint);

    }
    for(auto& ele:topoDataOut.mTreeConnects)
    {
        std::vector<TreeEntityTopo::CylinderConnect> cylinderConnectV;
        for(auto& cylinderConnectEle: ele.second.mCylinderConnects)
        {
            cylinderConnectV.push_back(cylinderConnectEle.second);
            TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
             ConeAttribute&                cylinderType = cylinderConnect.mCylinderType;
             int cylinderId = cylinderConnect.mCylinderId;
        }
    }
    */
    if(false)
    {
        for(auto& ele:topoDataOut.mCrossS)
        {
            assert(ele.first >= 0);
            assert(ele.second.mCrossConnectId>=0);
            assert(ele.second.mCrossId>=0);
            assert(ele.second.mEndTreeConnectId>=0);
            assert(ele.second.mStartTreeConnectId>=0);
            //assert(ele.second.mPoints[0].mNodeId>=0); //可以为 -1
            //(ele.second.mPoints[1].mNodeId>=0);
            if( (topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) && (topoDataOut.mTreeConnects.find(ele.second.mEndTreeConnectId) == topoDataOut.mTreeConnects.end())  )
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }

            if(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end())
            {
                assert(!(topoDataOut.mCrossS.find(ele.second.mCrossId) == topoDataOut.mCrossS.end()));
            }
        }
        for(auto& ele:topoDataOut.mForest)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId>=0);
            assert(ele.second.mCylinderConnectId>=0);
            assert(ele.second.mCylinderId>=0);
            assert(ele.second.mPoints[0].mNodeId>=0);
            assert(ele.second.mPoints[1].mNodeId>=0);
            if(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end())
            {
                assert(!(topoDataOut.mTreeConnects.find(ele.second.mTreeConnectId) == topoDataOut.mTreeConnects.end()));
            }
            auto& cylinderConnect = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mCylinderConnects;
            if(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end())
            {
                assert(!(cylinderConnect.find(ele.second.mCylinderConnectId) == cylinderConnect.end()));
            }
            if(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end())
            {
                assert(!(topoDataOut.mForest.find(ele.second.mCylinderId) == topoDataOut.mForest.end()));
            }

        }
        for(auto& ele:topoDataOut.mSpheres)
        {
            assert(ele.first >= 0);
            assert(ele.second.mSphereConnectId >= 0);
            assert(ele.second.mSphereId >= 0);
            assert(ele.second.mTreeConnectId >= 0);

            auto& sphereConnects = topoDataOut.mTreeConnects[ele.second.mTreeConnectId].mSphereConnects;
            if(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end())
            {
                assert(!(sphereConnects.find(ele.second.mSphereConnectId) == sphereConnects.end()));
            }
            if(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end())
            {
                assert(!(topoDataOut.mSpheres.find(ele.second.mSphereId) == topoDataOut.mSpheres.end()));
            }
        }
        for(auto& ele:topoDataOut.mTreeConnects)
        {
            assert(ele.first >= 0);
            assert(ele.second.mTreeConnectId >= 0);
            for(auto& crossConnectEle: ele.second.mCrossConnects)
            {
                TreeEntityTopo::CrossConnect& crossConnect = crossConnectEle.second;
                assert(crossConnect.mCrossConnectId >= 0);
                assert(crossConnectEle.first >= 0);
                if(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end())
                {
                    assert(!(topoDataOut.mCrossS.find(crossConnect.mCrossId) == topoDataOut.mCrossS.end()));
                }
                if((topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()) &&
                        (topoDataOut.mTreeConnects.find(crossConnect.mStartTreeConnectId) == topoDataOut.mTreeConnects.end()) )
                {
                    assert(!(topoDataOut.mTreeConnects.find(crossConnect.mEndTreeConnectId) == topoDataOut.mTreeConnects.end()));
                }
            }
            for(auto& sphereConnectEle: ele.second.mSphereConnects)
            {
                TreeEntityTopo::SphereConnect& sphereConnect = sphereConnectEle.second;
                assert(sphereConnect.mSphereConnectId >= 0);
                assert(sphereConnectEle.first >= 0);
                if(topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end())
                {
                    assert((topoDataOut.mSpheres.find(sphereConnect.mSphereId) == topoDataOut.mSpheres.end()));
                }
                /*
                for(auto& cylinderId: sphereConnect.mConnectCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                */
            }
            for(auto& cylinderConnectEle: ele.second.mCylinderConnects)
            {
                TreeEntityTopo::CylinderConnect& cylinderConnect = cylinderConnectEle.second;
                assert(cylinderConnect.mCylinderConnectId >= 0);
                assert(cylinderConnectEle.first >= 0);
                /*
                for(auto& cylinderId: cylinderConnect.mTopCylinderIds)
                {
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }
                for(auto& cylinderId: cylinderConnect.mBottCylinderIds)
                {
                    int type = cylinderConnect.mCylinderType;
                    if(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end())
                    {
                        assert(!(topoDataOut.mForest.find(cylinderId) == topoDataOut.mForest.end()));
                    }
                }*/
                /*
                for(auto& sphereId: cylinderConnect.mSphereIds)
                {
                    if(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end())
                    {
                        assert(!(topoDataOut.mSpheres.find(sphereId) == topoDataOut.mSpheres.end()));
                    }
                }
                */
                if(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end())
                {
                    assert(!(topoDataOut.mForest.find(cylinderConnect.mCylinderId) == topoDataOut.mForest.end()));
                }


            }
        }

    }

    return true;
}




int TreeSupportLib::getTreeConfigId(int treeId)
{
    if(m_idToTreeMap.find(treeId) == m_idToTreeMap.end())
        return -1;
    TreeMy* tree = m_idToTreeMap[treeId];
    if(tree == nullptr)
        return -1;
    return tree->configId;
}
int TreeSupportLib::getCrossBarConfigId(int crossBarId)
{
    auto itr = m_idToCrossBarMap.find(crossBarId);
    if(itr == m_idToCrossBarMap.end())
        return -1;
    if(m_idToCrossBarMap[crossBarId]==NULL)
        return -1;
    CrossBarMy* crossBar = itr->second;
    return  crossBar->configId;
}
int TreeSupportLib::getBaseConfigId()
{
    return TreeSupportConfigHelper::getCurConfigId();
}
///////手动编辑中的样式功能，样式的显示，样式的修改，撤销重做，等等
//treeFeatureOut 给客户端判断是小柱子，落地支撑，等等性质
bool TreeSupportLib::getTreeStyle(int treeId,TreeFeature& treeFeatureOut,TreeSupportConfigG& configOut)
{
    if(m_idToTreeMap.find(treeId) == m_idToTreeMap.end())
        return false;
    TreeMy* tree = m_idToTreeMap[treeId];
    if(tree == nullptr)
        return false;
    getTreeFeature(treeId,treeFeatureOut);
    DrawTreePara para;
    drawHelper.calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
    configOut  = TreeSupportConfigHelper::getChildConfig(tree->configId);
    // 将 para 回写到 configout中用于显示。
    //todo
    configOut.configOld.supportParaBar.structure.bar.polygonEdgeNumber =para.port;
    configOut.configOld.supportParaBar.structure.bar.brunch.topWidth =para.supportStickUpCircleR *2 ;
    configOut.configOld.supportParaBar.structure.bar.brunch.botWidth = para.supportStickDownCircleR*2 ;
    configOut.configOld.supportParaBar.structure.connect.top.topWidth = para.upEmbedWidthInPart ; //上方嵌入体的顶部的宽度
    configOut.configOld.supportParaBar.structure.connect.top.distanceInPart=para.upEmbedDistanceInPart; //上方嵌入体的顶部的插入深度
    configOut.configOld.supportParaBar.structure.connect.top.length=para.upLinkLength; //绘制中使用支撑点到uplink的底部点的距离即可
    configOut.configOld.supportParaBar.structure.connect.bottom.topWidth=para.downEmbedWidthInPart ;
    configOut.configOld.supportParaBar.structure.connect.bottom.distanceInPart=para.downEmbedDistanceInPart;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    configOut.configNew.supportUpLinkUpWidth = para.supportUpLinkUpCircleR *2 ;

    //para.supportUpLinkUpCircleR = para.supportUpLinkUpCircleRFromSet;
    configOut.configOld.supportParaBar.structure.bar.brunch.topWidth =para.supportUpLinkDownCircleR*2 ; //此处数值衔接stick 的上方宽度，需要修改
    configOut.configOld.supportParaBar.structure.bar.trunk.botWidth = para.supportDownLinkUpCircleR*2 ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    configOut.configOld.supportParaBar.structure.connect.bottom.length = para.supportDownLinkLen;
    if(!tree->isGroundTree)
    {
        //para.supportDownLinkLen = Math3DHelper::distance(tree->bottomPointVec[0]->point,tree->jointPointVec[0]->point);
    }
     configOut.configNew.supportDownLinkDownWidth = para.supportDownLinkDownCircleR*2 ;
    //para.supportDownLinkDownCircleRFromSet = para.supportDownLinkDownCircleR;
    configOut.configOld.supportParaBar.structure.bar.trunk.topWidth = para.trunckUpCircleR  *2 ;
    configOut.configOld.supportParaBar.structure.bar.trunk.botWidth =para.trunckDowmCircleR *2 ;
    configOut.configOld.supportParaBar.structure.connect.platform.radius = para.treeDowmBaseCircleR *2;
    configOut.configOld.supportParaBar.structure.connect.platform.slotAngle = para.bottomBaseSlotAngle;
    configOut.configOld.supportParaBar.structure.connect.platform.height = para.bottomBaseHeight;
    //para.bottomBaseUpR = para.treeDowmBaseCircleR + para.bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(para.bottomBaseSlotAngle));

    configOut.configOld.supportParaBar.structure.connect.top.ballContact = para.isUpLinkBallContact;
    configOut.configOld.supportParaBar.structure.connect.bottom.ballContact = para.isDownLinkBallContact;

    configOut.configOld.supportParaBar.structure.connect.top.ballDiameter=para.upEmbedBallDiameter ;
    configOut.configOld.supportParaBar.structure.connect.bottom.ballDiameter=para.downEmbedBallDiameter ;
    //configOut.configNew.isCanTreeAdpative = false; //这个设置由客户端设置传进支撑库，客户端操作可以将整个配置脚本参数应用到支撑设置， 这个配置如果用户要修改后再设置进来，则这个false会使得支撑库直接严格按照这个config 进行显示，而不做自适应
    return true;
}
bool TreeSupportLib::getCrossBarStyle(int crossBarId,TreeSupportConfigG& configOut)
{
    auto itr = m_idToCrossBarMap.find(crossBarId);
    if(itr == m_idToCrossBarMap.end())
        return false;
    if(m_idToCrossBarMap[crossBarId]==NULL)
        return false;
    CrossBarMy* crossBar = itr->second;
    int configId = crossBar->configId;
    configOut  = TreeSupportConfigHelper::getChildConfig(configId);
    //需要判断这个是否是 crossbar 的真实现实样式，有没有支撑库中自适应调整crossbar的样式, 由于crossbar 没有自适应功能，所以config中的数值就是显示的真实值
    return true;
}
bool TreeSupportLib::getBaseStyle(TreeSupportConfigG& configOut)
{
    //configOut  = TreeSupportConfigHelper::getCurConfig();
    if(m_baseConfigId <0)
        return false;
    configOut  = TreeSupportConfigHelper::getChildConfig(m_baseConfigId);
    return true;
}
// supportImfOut 调用 exchangeEntityImf2Topo 转换成 TreeEntityTopo
bool TreeSupportLib::setTreeStyle(int treeId,TreeSupportConfigG& configIn,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut)
{
    int configIdNew = TreeSupportConfigHelper::addConfig(configIn);
    return setTreeStyle(treeId,configIdNew,treeEntityListOut,supportImfOut);
}
bool TreeSupportLib::setTreeStyle(int treeId,int configIdNew,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut)
{
    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    //先创建加入config， 再tree替换configid, 再生成新的绘制para， 再用新的 para 生成新的 treeImf, 再转换成 topo 导出。
    if(m_idToTreeMap.find(treeId) == m_idToTreeMap.end())
        return false;
    TreeMy* tree = m_idToTreeMap[treeId];
    if(tree == nullptr)
        return false;
    tree->configId = configIdNew;
    DrawTreePara para;
    drawHelper.calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
    //TreeEntityList treeEntityListOut;
    TreeEntity supportTreeTri;
    TreeEntityImf supportTreeImf;
    drawHelper.drawTree(tree,para,supportTreeTri,supportTreeImf);
    treeEntityListImf.push_back(std::move(supportTreeImf));
    treeEntityListOut.push_back(std::move(supportTreeTri));


    return true;
}
bool TreeSupportLib::setCrossBarStyle(int crossBarId,TreeSupportConfigG& configIn,EntityListImf& supportImfOut)
{
    int configIdNew = TreeSupportConfigHelper::addConfig(configIn);
    return setCrossBarStyle(crossBarId,configIdNew,supportImfOut);
}
bool TreeSupportLib::setCrossBarStyle(int crossBarId,int configIdNew,EntityListImf& supportImfOut)
{
     //先创建加入config， 再crossbar替换configid, 再生成新的绘制参数， 再用新的 绘制参数 生成新的 crossimfImf, 再转换成 topo 导出。
    TreeEntityListImf& treeEntityListImf = supportImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportImfOut.crossBarEntityList;
    auto itr = m_idToCrossBarMap.find(crossBarId);
    if(itr == m_idToCrossBarMap.end())
        return false;
    if(m_idToCrossBarMap[crossBarId]==NULL)
        return false;
    CrossBarMy* crossBar = itr->second;
    crossBar->configId = configIdNew;
    std::map<int,CrossBarMy*> idToCrossBarMap;
    idToCrossBarMap[crossBar->id] = crossBar;
    CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(idToCrossBarMap, crossBarEntityList,crossBarEntityListImf,false);

    return true;
}
bool TreeSupportLib::setBaseStyle(TreeSupportConfigG& configIn,GeomTriangles& baseTriGeoImf)
{
    int configIdNew = TreeSupportConfigHelper::addConfig(configIn);
    return setBaseStyle(configIdNew,baseTriGeoImf);
}

bool TreeSupportLib::setBaseStyle(int configIdNew,GeomTriangles& baseTriGeoImf)
{
    if(modelPtr->modelMeshPtr->m_meshMap.find(MAIN_MESH) == modelPtr->modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelPtr->modelMeshPtr->m_meshMap[MAIN_MESH];
    if(configIdNew<0)
        return false;
    const TreeSupportConfigG& configIn = TreeSupportConfigHelper::getChildConfig(configIdNew);
    if(configIn.configOld.supportParaBase.enabled ){
        ACSlicer::SupportBase supportBase(configIn.configOld.supportParaBase, &modelPtr->modelMeshPtr->collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        m_treeConnectVec.clear();
        m_reinforceTreeV.clear();
        for(auto& ele:m_idToTreeMap) //更新 m_treeConnectVec  m_reinforceTreeV ，防止随后的底座更新崩溃。
        {
            TreeMy* tree = ele.second;
            if(tree ==NULL) continue;
            if(!tree->isReinForceSingleTree && ( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo) ) )//归并的支撑或者未做归并的独立支撑
            {
                m_treeConnectVec.push_back(tree);
            }
            if(tree->isReinForceSingleTree)
            {
                m_reinforceTreeV.push_back(tree);
            }
        }
        for(auto& tree:m_treeConnectVec) //撤销重做中不会去维护这个 m_treeConnectVec，这个变量是用的时候从 m_idToTreeMap临时计算得到
        {
            Traits::Point bot;
            bool isMainTree = false;
            if((!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))
            {
                isMainTree = true;
            }
            if(tree->isGroundTree && isMainTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }
        for(auto& tree:m_reinforceTreeV) //单根支撑加强需要融入底座
        {
            Traits::Point bot = tree->bottomPointVec[0]->point;
            bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
        }
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = configIdNew;//?? 是否需要更新影响自动支撑使用的 m_baseConfigId ，后面测试后看效果？？
        GeomTriangles baseTriGeo;
        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
        baseTriGeoImf = baseTriGeo;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeo;
        if(configIn.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
            m_modelProjectPts = supportBase.getModelProjectPoints();
        }

    }else{
        m_baseConfigIdPre = m_baseConfigId;
        m_baseConfigId = configIdNew;
        GeomTriangles baseTriGeo; //空的底阀
        baseTriGeoImf = baseTriGeo;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = baseTriGeo;
        //m_baseConfigId = -1; // -1 是没有支撑configID, 但如果是关闭底阀那么应该是 configID >0 ,但其内部的底阀开关是关闭状态。
    }
    return true;
}
bool TreeSupportLib::setComponentsStyle(std::map<int, std::tuple<std::vector<int>, std::vector<int>, TreeSupportConfigG>>&  selectedConfigIdsMap, std::pair<bool,TreeSupportConfigG>& baseNewConfig ,EntityListImf& supportImfOut)
{
    std::vector<std::tuple< std::vector<int>,std::vector<int>,bool ,TreeSupportConfigG> > configSetOperatorVIn;
    for(auto& ele:selectedConfigIdsMap)
    {
        configSetOperatorVIn.emplace_back(std::get<0>( ele.second),std::get<1>( ele.second),false,std::get<2>( ele.second));
    }
    if(baseNewConfig.first)
    {
        std::vector<int> emptyVec;
        configSetOperatorVIn.emplace_back(emptyVec,emptyVec,true,baseNewConfig.second);
    }

    bool res = setComponentsStyle(configSetOperatorVIn,supportImfOut);


    return res;
}
//std::tuple中的元素按照顺序为：  std::vector<int>& treeIdV,std::vector<int>& crossBarIdV,bool isNeedSetBaseStyle,TreeSupportConfigG& configIn
bool TreeSupportLib::setComponentsStyle(std::vector<std::tuple< std::vector<int>,std::vector<int>,bool ,TreeSupportConfigG> >& configSetOperatorVIn,EntityListImf& supportImfOut)
{
    static int cnt = 0;
    cnt++;
    OneStepRecord oneStepRecordMove;
    PreAfterDataRecord preAfterDataRecordMove;
    EntityListImf supportImfTemp;
    TreeEntityList treeEntityListTemp;
    int treeIdVNum = 0;
    int crossIdVNum = 0;
    bool isNeedSetBaseStyleValue = false;
    for(int i=0;i<configSetOperatorVIn.size();i++)
    {
        std::tuple< std::vector<int>,std::vector<int>,bool ,TreeSupportConfigG>& configSetOperatorEle = configSetOperatorVIn[i];
        std::vector<int>& treeIdV = std::get<0>(configSetOperatorEle);
        std::vector<int>& crossBarIdV = std::get<1>(configSetOperatorEle);
        bool isNeedSetBaseStyle = std::get<2>(configSetOperatorEle);
        treeIdVNum += treeIdV.size();
        crossIdVNum += crossBarIdV.size();
        isNeedSetBaseStyleValue = isNeedSetBaseStyleValue||isNeedSetBaseStyle;
        //isNeedSetBaseStyleValue |= isNeedSetBaseStyle;
        TreeSupportConfigG& configIn = std::get<3>(configSetOperatorEle);
        setComponentsStyle(treeIdV,crossBarIdV,isNeedSetBaseStyle,configIn,preAfterDataRecordMove,treeEntityListTemp,supportImfTemp); //前后如果有相同的支撑id，那么以后面的支撑id为准
    }
    if(treeIdVNum==0 && crossIdVNum==0 && !isNeedSetBaseStyleValue)
        return false;
    //去除重复组件id的 骨架数据，同一个组件以最后一份样式为准，每次写入样式的前提是先读取原先的样式再修改再写入，所以多次的修改会重复执行上述操作，这样就以最后一次样式为准。
    TreeEntityListImf& treeEntityListImfTemp = supportImfTemp.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImfTemp = supportImfTemp.crossBarEntityList;
    std::vector<int> treeIdV;
    std::vector<bool> crossIdV;
    for(int i=treeEntityListImfTemp.size()-1;i>=0;i--)
    {
        if(std::find(treeIdV.begin(),treeIdV.end(),treeEntityListImfTemp[i].treeId) == treeIdV.end()) //没有存入则有效的支撑
        {
            supportImfOut.treeEntityList.push_back(treeEntityListImfTemp[i]);
            treeIdV.push_back(treeEntityListImfTemp[i].treeId);
        }
    }
    for(int i=crossBarEntityListImfTemp.size()-1;i>=0;i--)
    {
        if(std::find(crossIdV.begin(),crossIdV.end(),crossBarEntityListImfTemp[i].id) == crossIdV.end()) //没有存入则有效的支撑
        {
            supportImfOut.crossBarEntityList.push_back(crossBarEntityListImfTemp[i]);
            crossIdV.push_back(crossBarEntityListImfTemp[i].id);
        }
    }
    supportImfOut.baseTriGeo = supportImfTemp.baseTriGeo;
    /* //方便测试看输出是否正常
    drawHelper.writeTreeEntityList(treeEntityListTemp,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTemp111.obj");
    drawHelper.writeSupportBase(supportImfOut.baseTriGeo,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTemp111baseTriGeo.obj");
    */

    oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
    redoUndoHelper.pushBackOneStep(oneStepRecordMove);


    #ifdef NEED_LOG
        QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\modifyTreeStyle_"+QString::number(cnt)+".obj";
        drawHelper.writeTreeEntityList(treeEntityListTemp,pathTemp.toStdString());
        //drawHelper.writeTreeEntityListToModel(treeEntityList,origin_supportModel);
        //MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");

        QList<GeomTriangle> origin_supportModel;
        QString pathTemp2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\modifyBaseStyle_"+QString::number(cnt)+".obj";
        drawHelper.writeSupportBaseToModel(supportImfOut.baseTriGeo,origin_supportModel);
        util::saveToObj(origin_supportModel,pathTemp2.toStdString().c_str());
    #endif


    return true;
}

bool TreeSupportLib::setComponentsStyle(std::vector<int>& treeIdV,std::vector<int>& crossBarIdV,bool isNeedSetBaseStyle,TreeSupportConfigG& configIn,PreAfterDataRecord& preAfterDataRecordMove,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut)
{

    int configIdNew = TreeSupportConfigHelper::addConfig(configIn);
    for(int treeIdtemp:treeIdV)
    {
        if(m_idToTreeMap.find(treeIdtemp) == m_idToTreeMap.end())
            continue;
        TreeMy* tree = m_idToTreeMap[treeIdtemp];
        if(tree == nullptr)
            continue;
        preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_MODIFY);
        setTreeStyle(treeIdtemp,configIdNew, treeEntityListOut,supportImfOut);
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_MODIFY);

    }
    for(int crossBarIdTemp:crossBarIdV)
    {
        auto itr = m_idToCrossBarMap.find(crossBarIdTemp);
        if(itr == m_idToCrossBarMap.end())
            continue;
        if(m_idToCrossBarMap[crossBarIdTemp]==NULL)
            continue;
        CrossBarMy* crossBar = itr->second;
        preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_MODIFY);
        setCrossBarStyle(crossBarIdTemp,configIdNew,supportImfOut);
        preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_MODIFY);

    }
    if(isNeedSetBaseStyle)
    {
        preAfterDataRecordMove.preData.baseGeo = m_curBaseGeo;
        setBaseStyle(configIdNew,supportImfOut.baseTriGeo);
        preAfterDataRecordMove.afterData.baseGeo = supportImfOut.baseTriGeo;
        preAfterDataRecordMove.preData.baseConfigId = m_baseConfigIdPre;
        preAfterDataRecordMove.afterData.baseConfigId = m_baseConfigId;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = supportImfOut.baseTriGeo;
        m_pushOperatorUseBaseId = -1; //将手动添加，手动删除界面下修改底阀参数的情况置空，以最后一次操作为准，当前的最后一次操作就是这个底阀样式编辑

    }
    return true;
}

bool TreeSupportLib::setComponentsStyle(std::vector<int>& treeIdV,std::vector<int>& crossBarIdV,bool isNeedSetBaseStyle,TreeSupportConfigG& configIn,TreeEntityList& treeEntityListOut,EntityListImf& supportImfOut)
{
    OneStepRecord oneStepRecordMove;
    PreAfterDataRecord preAfterDataRecordMove;
    int configIdNew = TreeSupportConfigHelper::addConfig(configIn);
    for(int treeIdtemp:treeIdV)
    {
        if(m_idToTreeMap.find(treeIdtemp) == m_idToTreeMap.end())
            continue;
        TreeMy* tree = m_idToTreeMap[treeIdtemp];
        if(tree == nullptr)
            continue;
        preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_MODIFY);
        setTreeStyle(treeIdtemp,configIdNew,treeEntityListOut,supportImfOut);
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelper.exchangeToTreeRecordData(tree),DATA_MODIFY);

    }
    for(int crossBarIdTemp:crossBarIdV)
    {
        auto itr = m_idToCrossBarMap.find(crossBarIdTemp);
        if(itr == m_idToCrossBarMap.end())
            continue;
        if(m_idToCrossBarMap[crossBarIdTemp]==NULL)
            continue;
        CrossBarMy* crossBar = itr->second;
        preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_MODIFY);
        setCrossBarStyle(crossBarIdTemp,configIdNew,supportImfOut);
        preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelper.exchangeToCrossBarRecordData(crossBar),DATA_MODIFY);

    }
    if(isNeedSetBaseStyle)
    {
        preAfterDataRecordMove.preData.baseGeo = m_curBaseGeo;
        setBaseStyle(configIdNew,supportImfOut.baseTriGeo);
        preAfterDataRecordMove.afterData.baseGeo = supportImfOut.baseTriGeo;
        preAfterDataRecordMove.preData.baseConfigId = m_baseConfigIdPre;
        preAfterDataRecordMove.afterData.baseConfigId = m_baseConfigId;
        m_preBaseGeo = m_curBaseGeo;
        m_curBaseGeo = supportImfOut.baseTriGeo;
        m_pushOperatorUseBaseId = -1; //将手动添加，手动删除界面下修改底阀参数的情况置空，以最后一次操作为准，当前的最后一次操作就是这个底阀样式编辑
    }
    oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
    redoUndoHelper.pushBackOneStep(oneStepRecordMove);
    return true;
}
