#include "TreeSupportModel.h"
#include "TreeSupportLibExport.h"
#include "TreeSupportConfigHelper.h"
#include <QMatrix4x4>
#include "Mesh/IO/IO.h"
#include "Utils/CustomUtils.h"
#include "Mesh/ProcessManager.h"
#include "StructImpTreeSupportDef.h"
#include "voxelGrid/VoxelGrid.h"


int TreeSupportModel::ms_modelId = -1;
std::mutex TreeSupportModel::modelIdMutex;

int TreeSupportModel::createModelID()
{
    std::lock_guard<std::mutex> locker(modelIdMutex);
    ms_modelId++;
    return ms_modelId;
}
int TreeSupportModel::getModeId()
{
    return m_modelId;
}
void TreeSupportModel::clearMode()
{
    modelMeshPtr->clearModeMesh();
    clearModeFeatrue();
}
void TreeSupportModel::clearModeFeatrue()
{
    tipSearchHelpler.clearTreeSupportTipSearch();

    m_supportAndLowestFaceVV.clear();
    m_supportFaceVV.clear();
    m_supportEdgeVV.clear();
    m_supportVertV.clear();
    m_supportLowestFaceVV.clear();
    m_lowestVertToRangeFaceMap.clear();
    m_lowestLinesToRangeFaceMap.clear();
    m_supportLowestFaceDesV.clear();

    m_supportTipDescV.clear();
    m_idToSupportTipMap.clear();
    m_supoortTipIdToNewFaceIndexMap.clear();
    m_spaceRelation.clear();

    m_belowMinAreaSupportFaceSet.clear();
    m_belowMinAreaLowestFaceSet.clear();
    m_lowestFaceAreaFilterLowestVertMap.clear();
}


bool TreeSupportModel::setProcessCallBack(ProgressCallback callbackFun)
{
    processManeger.init(callbackFun);
    modelMeshPtr->setProcessCallBack(callbackFun);
    return true;
}
bool TreeSupportModel::setProcessCallBack(ProgressCallbackWithReturn callbackFun)
{
    processManeger.init(callbackFun);
    modelMeshPtr->setProcessCallBack(callbackFun);
    return true;
}
bool TreeSupportModel::setProcessCallBack(ProgressCallback callbackFunOld,ProgressCallbackWithReturn callbackFun)
{
    setProcessCallBack(callbackFunOld);
    setProcessCallBack(callbackFun);
    return true;
}

void  TreeSupportModel::clearModeByCancelAddTree()
{
    m_supportAndLowestFaceVV.clear();
    m_supportFaceVV.clear();
    m_supportEdgeVV.clear();
    m_supportVertV.clear();
    m_supportLowestFaceVV.clear();
    m_supportLowestFaceDesV.clear();
    m_lowestVertToRangeFaceMap.clear();
    m_lowestLinesToRangeFaceMap.clear();
    m_spaceRelation.clear();
    tipSearchHelpler.clearTreeSupportTipSearchByCancelAddTree(); //  在追加又取消的过程中产生的临时数据该如何处理？？ 里面有追加前有效的数据，追加过程的作废的数据也遗留在里面是否问题严重？？
    m_belowMinAreaSupportFaceSet.clear();
    m_belowMinAreaLowestFaceSet.clear();
    m_lowestFaceAreaFilterLowestVertMap.clear();
}

bool  TreeSupportModel::updateSupportTipFaceId()
{
    for(auto& tempTip:m_idToSupportTipMap)
    {
        tempTip.second.faceId = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tempTip.second.faceIndex];
    }
    return true;
}
//更新锚点 信息
bool  TreeSupportModel::updateSupportTipAndDescImf(std::map<int,SupportTip>& idToSupportTipMapIn)
{

    if(idToSupportTipMapIn.size() >0 )
    {
        m_idToSupportTipMap = idToSupportTipMapIn;
        m_supportTipDescV.clear();
#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
        //updateSupportTipDescMerge(MAIN_MESH,idToSupportTipMapIn,m_supoortTipIdToNewFaceIndexMap); //这个函数不需要使用，因为锚点绑定到空间关系的过程对于悬垂点和最低面点仍旧是绑定到 悬垂区域和最低面区域，而不会绑定到合并后的支撑区域，合并的支撑区域只是用来合并采样，采样后的点仍旧继续绑定到分开的悬垂区域和最低面区域
        updateSupportTipDesc(MAIN_MESH,idToSupportTipMapIn,m_supoortTipIdToNewFaceIndexMap);
#else
        updateSupportTipDesc(MAIN_MESH,idToSupportTipMapIn,m_supoortTipIdToNewFaceIndexMap);
#endif
    }
    return true;

}

bool  TreeSupportModel::updateSupportTipImf(std::map<int,SupportTip>& idToSupportTipMapIn)
{

    if(idToSupportTipMapIn.size() >0 )
    {
        m_idToSupportTipMap = idToSupportTipMapIn;
        m_supportTipDescV.clear();
    }
    return true;

}

//只发生在追加支撑的时候，这时候有多个场景，比如刚更新了model，锚点信息与model特征信息不匹配，需要更新锚点信息。比如之前更新了model,后面进行了回退操作导致锚点信息与model 不匹配也需要更新锚点信息，所以追加支撑前统一更新锚点信息
//自动支撑--》旋转--》删除支撑并重新生成--》回退到最初自动支撑的状态--》点击追加支撑（需要setmode），或者点击手动支撑再退出进行自动支撑， setmode会得到一个新的 model对象，里面的锚点信息是空的， 所以需要在 setmode 时进行锚点信息恢复
//老的那套接口，不做悬垂区域，最低面区域归并的写法
bool  TreeSupportModel::caculateAddNewTip(MyMesh& mesh,GeomTrianglesType type,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipVFilter)
{

    //先自动支撑立即取消，再手动支撑添加一根，再追加支撑立即取消，再追加支撑，在追加支撑取消时会计算了部分 m_supportFaceVV，m_supportEdgeVV，m_supportVertV，导致再次追加支撑时不会再计算这类数据，但保留的之前的这个数据并不完整
    if(m_supportFaceVV.size()==0 &&m_supportEdgeVV.size()==0 && m_supportVertV.size()==0) //导入模型，直接手动支撑，再退出手动支撑直接自动支撑的追加生成模式下的逻辑
    {
        isDoSearchFeatureAgainWhenAddTree = true;
        tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
        //tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap);
        tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    }
    std::vector<SupportTip> supportTipV; //把支撑点抽取到类中做成员变量，其他使用地方用id索引，这样设计会更合理，目前是 m_supportTipDescV 做成员变量
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV; //新的锚点间距重新计算得到的描述信息
    VertLineFaceRelation spaceRelation;
    //自动支撑过程中 samplingTipsNew 会生成  m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap ，新优化的代码逻辑中 在  searchSupportArea 的新增加的函数中做了
    //为了维持和 自动支撑一样的流程，继续使用不大好的老的写法
    tipSearchHelpler.samplingTipsNew(mesh,true, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap,m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,supportTipDescV,spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap); //spaceRelation 与m_spaceRelatio 有着相同的数据

    //因为可能重新计算 模型特征信息，m_supportFaceVV，m_supportEdgeVV等等，所以对原先的锚点描述信息m_supportTipDescV需要重新计算
    updateSupportTipAndDescImf(idToSupportTipMapIn);

    std::vector<std::pair<SupportTipWithRelation,SupportTip>> m_supportTipDescVTemp;
    for(auto& ele:m_supportTipDescV) //追加支撑时再取消，可能已经有值写入了 m_supportTipDescV？？
    {
        if(tipIdSetIn.find(ele.second.tipId) != tipIdSetIn.end()) //得到当下现存的支撑锚点信息
        {
            m_supportTipDescVTemp.push_back(ele);
        }
    }
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVFilter;
    tipSearchHelpler.addNewTips(mesh, spaceRelation,m_supportTipDescVTemp,supportTipDescV,supportTipVFilter,supportTipDescVFilter);
    std::copy(supportTipDescVFilter.begin(),supportTipDescVFilter.end(), std::back_inserter(m_supportTipDescV) );
    for(auto& supportTipTemp:supportTipVFilter) //调整数据结构测是尝试性代码 ,后面可以去除 supportTipV，m_supportTipDescV数据结构
    {
        m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
    }

    return true;
}
bool  TreeSupportModel::filtePartAreaSamplingTip(std::map<int,std::vector<QVector3D>>& faceToSeedTipsMapIn,float error,std::vector<SupportTip>& faceSamplingPointV,std::map<int,std::vector<QVector3D>>& faceToValidSamplingTipsMapOut)
{

    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    int seedPNum = 0;
    for(auto& ele:faceToSeedTipsMapIn)
    {
        for_each(ele.second.begin(),ele.second.end(),[&](const QVector3D& p){
            seedPNum++;
            KdTree::Point kdp ;
            kdp.x = p[0];
            kdp.y = p[1];
            kdp.z = p[2];
            pointCloud.pts.push_back(kdp);
        });

    }

    int samplingPNum = 0;
    for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
        samplingPNum++;
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    kdtree.buildIndex(pointCloud);
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    std::set<int> remainAreaPIndexSet;
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {
        if(t>=seedPNum) //取客户端输入的种子点搜索半径范围内的插值点，这类插值点认为是支撑区域插值点，记录到 remainAreaPIndexSet
            break;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = error*error; // *1.5*1.5;

        Vector centerPTemp;
        centerPTemp[0] =pointCloud.pts[t].x;
        centerPTemp[1] = pointCloud.pts[t].y;
        centerPTemp[2] = pointCloud.pts[t].z;
        indexDistances.clear();
        kdtree.radiusSearch(centerPTemp,rSq,indexDistances);
        for(auto& j:indexDistances)
        {
            if(j.first >= seedPNum) //落在绘制区域中的点
            {
                remainAreaPIndexSet.insert(j.first);
            }
        }
    }
    for(auto& pIndexTemp:remainAreaPIndexSet)//将落在支撑区域的插值点构建 顶点与面片的索引关系
    {
        int pIndex = pIndexTemp - seedPNum;
        SupportTip& tipTemp = faceSamplingPointV[pIndex];
        if(faceToValidSamplingTipsMapOut.find(tipTemp.faceId) != faceToValidSamplingTipsMapOut.end())
        {
            faceToValidSamplingTipsMapOut[tipTemp.faceId].emplace_back(tipTemp.point[0],tipTemp.point[1],tipTemp.point[2]);
        }
        else
        {
            std::vector<QVector3D> tempV;
            tempV.emplace_back(tipTemp.point[0],tipTemp.point[1],tipTemp.point[2]);
            faceToValidSamplingTipsMapOut[tipTemp.faceId] = std::move(tempV);
        }
    }

    return true;
}
bool  TreeSupportModel::caculatePaintLineNewTip(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,float paintLineIntervalDis,std::vector<std::pair<int,QVector3D>>& partPaintLineTipV,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipVFilter,bool isPreview)
{
    bool isCancelWholeEelation = true;
    //先自动支撑立即取消，再手动支撑添加一根，再追加支撑立即取消，再追加支撑，在追加支撑取消时会计算了部分 m_supportFaceVV，m_supportEdgeVV，m_supportVertV，导致再次追加支撑时不会再计算这类数据，但保留的之前的这个数据并不完整
    if(!isCancelWholeEelation && m_supportFaceVV.size()==0 && m_supportAndLowestFaceVV.size()==0 &&m_supportEdgeVV.size()==0 && m_supportVertV.size()==0) //导入模型，直接手动支撑，再退出手动支撑直接自动支撑的追加生成模式下的逻辑
    {
        isDoSearchFeatureAgainWhenAddTree = true;
        tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
        //因为局部绘制的支撑最后还是要绑定到 全局的空间关系中去，，局部绘制的支撑只是利用局部空间关系计算支撑点，这些支撑点需要加入到全局空间中去，这样后续的追加支撑才能空间上避开之前局部绘制的支撑。
        tipSearchHelpler.searchSupportAreaMerge(mesh,type ,m_bigDegreeDownFaceVV,m_supportFaceVV,m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    }
    std::map<int,std::vector<QVector3D>> faceToSeedTipsMapIn;
    std::vector<int> areaFaceIndexV; //绘制的轨迹线经过的面片集合
    std::vector<OpenMesh::FaceHandle> areaFaceV;
    for(auto& ele:partPaintLineTipV) //客户端传入的种子点与所在面片的映射关系
    {
        //int faceIndex = ele.first;
        //int faceId = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][faceIndex];
        int faceId = ele.first;
        if(faceToSeedTipsMapIn.find(faceId) != faceToSeedTipsMapIn.end())
        {
            faceToSeedTipsMapIn[faceId].push_back(ele.second);
        }
        else
        {
            areaFaceIndexV.push_back(faceId);
            std::vector<QVector3D> tipVTemp;
            tipVTemp.push_back(ele.second);
            faceToSeedTipsMapIn[faceId] = std::move(tipVTemp);
        }
    }
    std::vector<SupportTip> faceSamplingPointV;
    std::map<int,std::vector<QVector3D>> faceToValidSamplingTipsMapOut; // 得到绘制线上的面片内包含的插值点
    for (auto& pTemp : partPaintLineTipV)
    {
        if (faceToValidSamplingTipsMapOut.find(pTemp.first) != faceToValidSamplingTipsMapOut.end())
        {
            faceToValidSamplingTipsMapOut[pTemp.first].push_back(pTemp.second);
        }
        else
        {
            std::vector<QVector3D> vTemp;
            vTemp.push_back(pTemp.second);
            faceToValidSamplingTipsMapOut[pTemp.first] = vTemp;
        }
    }


#ifdef NEED_MODELOUT
    std::vector<OpenMesh::FaceHandle> faceVec;
    for(auto& faceIdTemp: areaFaceIndexV)
    {
        faceVec.push_back(OpenMesh::FaceHandle(faceIdTemp));
    }
    QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\areaFaceIndexV.obj";
    MeshCommonArg::writeOutFaceSet(mesh,faceVec,path.toStdString());
#endif

    //对面片分类，及计算空间关系，再采样最低点，最低线，支撑区域点，再做归并。
    /*
    std::set<OpenMesh::FaceHandle> supportAndLowestFaceS;
    std::set<OpenMesh::FaceHandle> supportFaceS;
    std::set<OpenMesh::FaceHandle> lowestFaceS;
    std::set<OpenMesh::FaceHandle> bigDegreeDownFaceS;
    std::set<OpenMesh::FaceHandle> upFaceS;
*/
    std::vector<OpenMesh::FaceHandle> supportAndLowestFaceS;
    std::vector<OpenMesh::FaceHandle> supportFaceS;
    std::vector<OpenMesh::FaceHandle> lowestFaceS;
    std::vector<OpenMesh::FaceHandle> bigDegreeDownFaceS;
    std::vector<OpenMesh::FaceHandle> upFaceS;
    //此处是否考虑排序？？？
    /*
    std::sort(supportAndLowestFaceS.begin(),supportAndLowestFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(lowestFaceS.begin(),lowestFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(supportFaceS.begin(),supportFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(bigDegreeDownFaceS.begin(),bigDegreeDownFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(upFaceS.begin(),upFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
*/

    std::map<int,int> faceTextureMap;
    try{
        getPartAreaFeature(mesh,type,isAllAreaFaceNeedSupport,areaFaceIndexV,supportAndLowestFaceS,supportFaceS,lowestFaceS,bigDegreeDownFaceS,upFaceS,faceTextureMap);
    }
    catch (...) {
        for(auto& ele:faceTextureMap)
        {
            OpenMesh::FaceHandle face = mesh.face_handle(ele.first);
            mesh.set_texture_index(face,ele.second);
        }
        processManeger.setStopFlag(true);
        processManeger.isNeedInterupWithSave(); //捕捉完当前的中断后，将中断继续向后续传播
    }


    std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVVT;
    std::set<std::vector<OpenMesh::FaceHandle>> supportAndLowestFaceVVT;
    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVVT;
    std::vector<OpenMesh::VertexHandle> supportVertVT;
    std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVVT;
    std::vector<LowestFaceAreaDescribe> supportLowestFaceDesVT;
    std::set<OpenMesh::FaceHandle> belowMinAreaSupportFaceSetT;
    std::set<OpenMesh::FaceHandle> belowMinAreaSupportAndLowestFaceSetT;
    std::set<OpenMesh::FaceHandle> belowMinAreaLowestFaceSetT;
    std::map<int,std::vector<OpenMesh::VertexHandle>> lowestFaceAreaFilterLowestVertMapT;
    tipSearchHelpler.searchPartAreaMerge(mesh,type,supportAndLowestFaceS,supportFaceS,lowestFaceS,bigDegreeDownFaceS,upFaceS,supportFaceVVT,supportAndLowestFaceVVT,supportEdgeVVT,supportVertVT,supportLowestFaceVVT,supportLowestFaceDesVT,belowMinAreaSupportFaceSetT,belowMinAreaSupportAndLowestFaceSetT,belowMinAreaLowestFaceSetT,lowestFaceAreaFilterLowestVertMapT,false);

    std::vector<SupportTip> supportTipV; //把支撑点抽取到类中做成员变量，其他使用地方用id索引，这样设计会更合理，目前是 m_supportTipDescV 做成员变量
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV; //新的锚点间距重新计算得到的描述信息
    VertLineFaceRelation spaceRelation;
    //自动支撑过程中 samplingTipsNew 会生成  m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap ，新优化的代码逻辑中 在  searchSupportArea 的新增加的函数中做了
    //为了维持和 自动支撑一样的流程，继续使用不大好的老的写法
    //tipSearchHelpler.samplingTipsNew(mesh,true, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap,m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,supportTipDescV,spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap); //spaceRelation 与m_spaceRelatio 有着相同的数据

    std::vector<std::vector<OpenMesh::FaceHandle>> supportDunPaiFaceVVT;
    std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMapT;
    std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMapT;

    supportEdgeVVT.clear();
    supportVertVT.clear(); //画线支撑经过最低线位置时，与最低线的交点是线条上的最低点，按理需要做特殊处理，此处暂时将 supportEdgeVVT， supportVertVT 清空处理，这样就会严格沿着画线上得到支撑
    tipSearchHelpler.samplingPaintLineTipsNewMerge(mesh,paintLineIntervalDis,faceToValidSamplingTipsMapOut,true,supportFaceVVT, supportAndLowestFaceVVT,supportEdgeVVT,supportVertVT,supportLowestFaceVVT,supportLowestFaceDesVT,lowestFaceAreaFilterLowestVertMapT, supportDunPaiFaceVVT,belowMinAreaSupportFaceSetT,belowMinAreaSupportAndLowestFaceSetT,belowMinAreaLowestFaceSetT,supportTipV,supportTipDescV,spaceRelation,lowestVertToRangeFaceMapT,lowestLinesToRangeFaceMapT);

    //因为可能重新计算 模型特征信息，m_supportFaceVV，m_supportEdgeVV等等，所以对原先的锚点描述信息m_supportTipDescV需要重新计算
    if(!isPreview)
    {
        if(!isCancelWholeEelation)
            updateSupportTipAndDescImf(idToSupportTipMapIn);//更新原先已有的锚点 关于空间上的信息更新
    }

    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVTemp;
    /*
    //暂时把手动绘制得到的支撑或者画线支撑 与 原先的支撑不做 排斥处理，以后有这个需求时再加入这个功能，放开这段代码
    for(auto& ele:m_supportTipDescV) //追加支撑时再取消，可能已经有值写入了 m_supportTipDescV？？
    {
        if(tipIdSetIn.find(ele.second.tipId) != tipIdSetIn.end()) //得到当下现存的支撑锚点信息
        {
            supportTipDescVTemp.push_back(ele);
        }
    }
    */
    //新增加的支撑点需要汇总到 全局变量 m_idToSupportTipMap  m_supportTipDescV 中
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVFilterPart; //此处采用的是局部空间关系， 且传入的先前的支撑点集合supportTipDescVTemp 为 空集。
    //这里面有个i风险：局部区域的支撑点类型是悬垂，但对应到接下来的 updatePartSupportTipDescToWholeDesc修改为全局空间关系时，可能变成超出悬垂角度的大角度区域支撑，界面上显示的锚点会因此数据异常
    //需要特殊处理支撑点的互斥距离？？？？画线支撑的间距小，不同于其他的锚点间距，  画线支撑与原有的支撑不做互斥处理，在局部空间关系 spaceRelation 下做当前新增支撑点之间的互斥
    tipSearchHelpler.addNewTips(mesh, spaceRelation,supportTipDescVTemp,supportTipDescV,supportTipVFilter,supportTipDescVFilterPart,isPreview);

    //将局部区域得到的支撑点的信息 修正 为全局的空间关系绑定。
     if(!isPreview)
    {
        if(!isCancelWholeEelation)
         {
             std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVFilterWhole;//没有绑定到全局空间关系中的点不会参与支撑互斥机制
             updatePartSupportTipDescToWholeDescForPaintLineSupport(supportTipVFilter,supportTipDescVFilterWhole); //supportTipVFilter 是关于局部空间关系的， supportTipDescVFilterWhole 是关于全局空间关系，如果划线支撑的局部空间关系的点落在极小支撑区域上，那么无法绑定到全局的空间关系，这时supportTipDescVFilterWhole 会丢失这样的点，需要updatePartSupportTipDescToWholeDesc 内部处理保证不会丢失这样的支撑点。
             std::copy(supportTipDescVFilterWhole.begin(),supportTipDescVFilterWhole.end(), std::back_inserter(m_supportTipDescV) );
         }
        for(auto& supportTipTemp:supportTipVFilter) //调整数据结构测是尝试性代码 ,后面可以去除 supportTipV，m_supportTipDescV数据结构
        {
            m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
        }
    }

    for(auto& ele:faceTextureMap)
    {
        OpenMesh::FaceHandle face = mesh.face_handle(ele.first);
        mesh.set_texture_index(face,ele.second);
    }

    return true;
}

bool  TreeSupportModel::caculatePartAreaNewTip(MyMesh& mesh,GeomTrianglesType type,bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipVFilter)
{

    //先自动支撑立即取消，再手动支撑添加一根，再追加支撑立即取消，再追加支撑，在追加支撑取消时会计算了部分 m_supportFaceVV，m_supportEdgeVV，m_supportVertV，导致再次追加支撑时不会再计算这类数据，但保留的之前的这个数据并不完整
    if(m_supportFaceVV.size()==0 && m_supportAndLowestFaceVV.size()==0 &&m_supportEdgeVV.size()==0 && m_supportVertV.size()==0) //导入模型，直接手动支撑，再退出手动支撑直接自动支撑的追加生成模式下的逻辑
    {
        isDoSearchFeatureAgainWhenAddTree = true;
        tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
        //因为局部绘制的支撑最后还是要绑定到 全局的空间关系中去，，局部绘制的支撑只是利用局部空间关系计算支撑点，这些支撑点需要加入到全局空间中去，这样后续的追加支撑才能空间上避开之前局部绘制的支撑。
        tipSearchHelpler.searchSupportAreaMerge(mesh,type ,m_bigDegreeDownFaceVV,m_supportFaceVV,m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    }
    std::map<int,std::vector<QVector3D>> faceToSeedTipsMapIn;
    std::vector<int> areaFaceIndexV;
    std::vector<OpenMesh::FaceHandle> areaFaceV;
    for(auto& ele:partAreaTipV)//客户端传入的种子点与所在面片的映射关系
    {
        int faceIndex = ele.first;
        if(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH].find(faceIndex) != modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH].end() )
        {
            int faceId = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][faceIndex];
            if(faceToSeedTipsMapIn.find(faceId) != faceToSeedTipsMapIn.end())
            {
                faceToSeedTipsMapIn[faceId].push_back(ele.second);
            }
            else
            {
                // areaFaceIndexV.push_back(faceId);
                std::vector<QVector3D> tipVTemp;
                tipVTemp.push_back(ele.second);
                faceToSeedTipsMapIn[faceId] = std::move(tipVTemp);
            }
        }

    }
    for(auto& faceIndexTemp: allFaceIndexSetIn)
    {
        //int faceIdTemp = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][faceIndexTemp];
       // areaFaceIndexV.push_back(faceIdTemp);
    }
    //用生长法计算插值区域覆盖的所有面片， kdtree 用于约束生长程度
    std::set<OpenMesh::FaceHandle> seedFaceSet;
    std::set<OpenMesh::FaceHandle> visiteFaceSet;
    float rSq = 2*error*2*error;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    Vector kdCenterP;
    for(auto& ele:faceToSeedTipsMapIn) //种子生长得到连通的面片集合
    {
        seedFaceSet.insert(OpenMesh::FaceHandle(ele.first)); //得到种子所在的面片
        visiteFaceSet.insert(OpenMesh::FaceHandle(ele.first));
        for(auto& p:ele.second)
        {
            KdTree::Point kdp;
            kdp.x = p[0];
            kdp.y = p[1];
            kdp.z = p[2];
            pointCloud.pts.push_back(std::move(kdp));
        }
    }
    kdtree.buildIndex(pointCloud);
    while(seedFaceSet.size()>0) //种子点所在面片向四周生长
    {
        auto itr = seedFaceSet.begin();
        OpenMesh::FaceHandle seedFace = *itr;
        seedFaceSet.erase(itr);
        for(const auto& faceTemp:mesh.ff_range(seedFace))
        {
            if(visiteFaceSet.find(faceTemp) == visiteFaceSet.end()) //种子面片周围的面片只要有一个顶点落在其他客户端输入的种子点周围则需要纳入作为新的种子面片
            {
                bool isInKdArea = false;
                for(const auto& vertTemp: mesh.fv_range(faceTemp))
                {
                    Traits::Point p = mesh.point(vertTemp);
                    kdCenterP[0] = p[0];
                    kdCenterP[1] = p[1];
                    kdCenterP[2] = p[2];
                    kdtree.radiusSearch(kdCenterP,rSq,indexDistances);
                    if(indexDistances.size() !=0) //最低点的加强点没有落在绘制区域
                    {
                        isInKdArea = true;
                        break;
                    }
                }
                if(isInKdArea)
                {
                    seedFaceSet.insert(faceTemp);
                    visiteFaceSet.insert(faceTemp);
                }
            }
        }
    }
    for(auto& faceTemp: visiteFaceSet) //得到输入的种子面片生长完得到的区域
    {
        areaFaceIndexV.push_back(faceTemp.idx());
        areaFaceV.push_back(faceTemp);
    }
//// 对areaFaceIndexV 进行插值，得到的点用 客户端输入的种子点进行过滤，剩下落在种子点区域内部的点集合当做新的插值点。areaFaceIndexV中的插值点因为存在很多点会远离输入的种子点，把这类点过滤，剩余的点就认为只绘制区域的插值点
    std::vector<SupportTip> faceSamplingPointV;
    std::map<int,std::vector<QVector3D>> faceToValidSamplingTipsMapOut;

    tipSearchHelpler.samplingFaceTips(mesh, areaFaceV, faceSamplingPointV); //对生长得到的绘制区域采样
    filtePartAreaSamplingTip( faceToSeedTipsMapIn,error, faceSamplingPointV,faceToValidSamplingTipsMapOut); //过滤与其他点靠太近的点

#ifdef NEED_MODELOUT
    std::vector<OpenMesh::FaceHandle> faceVec;
    for(auto& faceIdTemp: areaFaceIndexV)
    {
        faceVec.push_back(OpenMesh::FaceHandle(faceIdTemp));
    }
    QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\areaFaceIndexV.obj";
    MeshCommonArg::writeOutFaceSet(mesh,faceVec,path.toStdString());
#endif

    //对面片分类，及计算空间关系，再采样最低点，最低线，支撑区域点，再做归并。
/*
    std::set<OpenMesh::FaceHandle> supportAndLowestFaceS;
    std::set<OpenMesh::FaceHandle> supportFaceS;
    std::set<OpenMesh::FaceHandle> lowestFaceS;
    std::set<OpenMesh::FaceHandle> bigDegreeDownFaceS;
    std::set<OpenMesh::FaceHandle> upFaceS;
*/
    std::vector<OpenMesh::FaceHandle> supportAndLowestFaceS;
    std::vector<OpenMesh::FaceHandle> supportFaceS;
    std::vector<OpenMesh::FaceHandle> lowestFaceS;
    std::vector<OpenMesh::FaceHandle> bigDegreeDownFaceS;
    std::vector<OpenMesh::FaceHandle> upFaceS;
    //此处是否考虑排序？？？
    /*
    std::sort(supportAndLowestFaceS.begin(),supportAndLowestFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(lowestFaceS.begin(),lowestFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(supportFaceS.begin(),supportFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(bigDegreeDownFaceS.begin(),bigDegreeDownFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(upFaceS.begin(),upFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
*/

    std::map<int,int> faceTextureMap;
    try{ //对绘制区域 areaFaceIndexV 计算悬垂区域，最低面区域，bigDegreeDownFaceS 区域
    getPartAreaFeature(mesh,type,isAllAreaFaceNeedSupport,areaFaceIndexV,supportAndLowestFaceS,supportFaceS,lowestFaceS,bigDegreeDownFaceS,upFaceS,faceTextureMap);
    }
    catch (...) {
        for(auto& ele:faceTextureMap)
        {
            OpenMesh::FaceHandle face = mesh.face_handle(ele.first);
            mesh.set_texture_index(face,ele.second);
        }
        processManeger.setStopFlag(true);
        processManeger.isNeedInterupWithSave(); //捕捉完当前的中断后，将中断继续向后续传播
    }


    std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVVT;
    std::set<std::vector<OpenMesh::FaceHandle>> supportAndLowestFaceVVT;
    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVVT;
    std::vector<OpenMesh::VertexHandle> supportVertVT;
    std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVVT;
       std::vector<LowestFaceAreaDescribe> supportLowestFaceDesVT;
    std::set<OpenMesh::FaceHandle> belowMinAreaSupportFaceSetT;
    std::set<OpenMesh::FaceHandle> belowMinAreaSupportAndLowestFaceSetT;
    std::set<OpenMesh::FaceHandle> belowMinAreaLowestFaceSetT;
    std::map<int,std::vector<OpenMesh::VertexHandle>> lowestFaceAreaFilterLowestVertMapT; //计算绘制区域中的 面片特征数据，比如最低点，最低线，等等特征
    tipSearchHelpler.searchPartAreaMerge(mesh,type,supportAndLowestFaceS,supportFaceS,lowestFaceS,bigDegreeDownFaceS,upFaceS,supportFaceVVT,supportAndLowestFaceVVT,supportEdgeVVT,supportVertVT,supportLowestFaceVVT,supportLowestFaceDesVT,belowMinAreaSupportFaceSetT,belowMinAreaSupportAndLowestFaceSetT,belowMinAreaLowestFaceSetT,lowestFaceAreaFilterLowestVertMapT);

    std::vector<SupportTip> supportTipV; //把支撑点抽取到类中做成员变量，其他使用地方用id索引，这样设计会更合理，目前是 m_supportTipDescV 做成员变量
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV; //新的锚点间距重新计算得到的描述信息
    VertLineFaceRelation spaceRelation;
    //自动支撑过程中 samplingTipsNew 会生成  m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap ，新优化的代码逻辑中 在  searchSupportArea 的新增加的函数中做了
    //为了维持和 自动支撑一样的流程，继续使用不大好的老的写法
    //tipSearchHelpler.samplingTipsNew(mesh,true, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap,m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,supportTipDescV,spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap); //spaceRelation 与m_spaceRelatio 有着相同的数据

    std::vector<std::vector<OpenMesh::FaceHandle>> supportDunPaiFaceVVT;
    std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMapT;
    std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMapT;
    //绘制区域的顶点综合采样，此处会找出绘制区域中的最低点，最低线点
    tipSearchHelpler.samplingPartAreaTipsNewMerge(mesh,faceToValidSamplingTipsMapOut,error,false,supportFaceVVT, supportAndLowestFaceVVT,supportEdgeVVT,supportVertVT,supportLowestFaceVVT,supportLowestFaceDesVT,lowestFaceAreaFilterLowestVertMapT, supportDunPaiFaceVVT,belowMinAreaSupportFaceSetT,belowMinAreaSupportAndLowestFaceSetT,belowMinAreaLowestFaceSetT,supportTipV,supportTipDescV,spaceRelation,lowestVertToRangeFaceMapT,lowestLinesToRangeFaceMapT);

    //因为可能重新计算 模型特征信息，m_supportFaceVV，m_supportEdgeVV等等，所以对原先的锚点描述信息m_supportTipDescV需要重新计算
    updateSupportTipAndDescImf(idToSupportTipMapIn);//更新原先已有的锚点 关于空间上的信息更新

    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVTemp;
    /*
    //暂时把手动绘制得到的支撑 与 原先的支撑不做 排斥处理，以后有这个需求时再加入这个功能，放开这段代码
    for(auto& ele:m_supportTipDescV) //追加支撑时再取消，可能已经有值写入了 m_supportTipDescV？？
    {
        if(tipIdSetIn.find(ele.second.tipId) != tipIdSetIn.end()) //得到当下现存的支撑锚点信息
        {
            supportTipDescVTemp.push_back(ele);
        }
    }
    */
    //新增加的支撑点需要汇总到 全局变量 m_idToSupportTipMap  m_supportTipDescV 中
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVFilterPart; //此处采用的是局部空间关系， 且传入的先前的支撑点集合supportTipDescVTemp 为 空集。
    //这里面有个i风险：局部区域的支撑点类型是悬垂，但对应到接下来的 updatePartSupportTipDescToWholeDesc修改为全局空间关系时，可能变成超出悬垂角度的大角度区域支撑，界面上显示的锚点会因此数据异常
    tipSearchHelpler.addNewTips(mesh, spaceRelation,supportTipDescVTemp,supportTipDescV,supportTipVFilter,supportTipDescVFilterPart);

    //将局部区域得到的支撑点的信息 修正 为全局的空间关系绑定。
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVFilterWhole;
    updatePartSupportTipDescToWholeDesc(supportTipVFilter,supportTipDescVFilterWhole);

    std::copy(supportTipDescVFilterWhole.begin(),supportTipDescVFilterWhole.end(), std::back_inserter(m_supportTipDescV) );
    for(auto& supportTipTemp:supportTipVFilter) //调整数据结构测是尝试性代码 ,后面可以去除 supportTipV，m_supportTipDescV数据结构
    {
        m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
    }
    for(auto& ele:faceTextureMap)
    {
        OpenMesh::FaceHandle face = mesh.face_handle(ele.first);
        mesh.set_texture_index(face,ele.second);
    }

    return true;
}
//将支撑点的局部空间关系更新成全局空间关系
bool TreeSupportModel::updatePartSupportTipDescToWholeDesc(std::vector<SupportTip>& supportTipVFilter,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescVFilterOut)
{
    MyMesh& mesh = modelMeshPtr->m_meshMap[MAIN_MESH];
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig(); //有待考虑，用的是什么时候的config,撤销时这种锚点信息还原按理要用当时的config才能准确的还原锚点描述信息？？？
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    int indexCnt = 0;
    for(auto& tipTemp:supportTipVFilter) //并不能保证每个tip 都能成功绑定到 空间关系上，哪怕这是个正常的黏连在模型表面的支撑，所以需要注意这个逻辑，后期可以不断完善这种空间绑定
    {
        indexCnt++;
        SupportTipWithRelation relationTemp;

        if(tipTemp.attr == SUPPORT_FACE_POINT)
        {
            bool isFind = false;
            for(auto itr=m_supportFaceVV.begin();itr!=m_supportFaceVV.end();itr++)
            {
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tempFaceID) ) != itr->end())
                {
                    relationTemp.supportAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
                    isFind = true;
                    break;
                }
                else//没能绑定到支撑区域的支撑点则记录映射信息，后续该支撑点不纳入排斥作用。
                {

                }
            }
            if(!isFind) //局部区域中 是悬垂支撑点，但对应到全局空间关系中，属于超出悬垂角的大角度区域支撑，合理的方法是新增大角度支撑类型，但目前并没有给出该类型的数据结构支持，后续需要考量这个优化？？？？？？
            {
                //没找到的情况需要处理，不在悬垂面上。需要考虑落在倾斜角很大的朝下的面片上，或者统一归为一类支撑点
                indexCnt = indexCnt;
                tipTemp.attr = INIT_SUPPORT_TIP_ARR;
                tipTemp.attrChild = INIT_SUPPORT_TIP_ARR;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp); //relationTemp 是初始化的空值，大角度类型的支撑 暂时用INIT_SUPPORT_TIP_ARR 代替

            }
        }
        else if(tipTemp.attr == LOWEST_VERT_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_supportVertV.begin();itr!=m_supportVertV.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = *itr;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < 1e-5)
                {
                    vertFind = vertTemp;
                    isFind = true;
                    break;

                }
            }
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                indexCnt = indexCnt;
            }
        }
        else if(tipTemp.attr ==  LOWEST_FACE_POINT) //归并后不会再走这套逻辑，但是可以保留用于后续对比效果
        {
            bool isFind = false;
            for(auto itr=m_supportLowestFaceVV.begin();itr!=m_supportLowestFaceVV.end();itr++)
            {
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tempFaceID)) != itr->end())
                {
                    relationTemp.lowestFaceAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
                    isFind = true;
                    break;
                }
                else
                {

                }
            }
            if(!isFind)
            {
                indexCnt = indexCnt;
            }
        }
        else if(tipTemp.attr == LOWEST_VERT_AROUND_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_lowestVertToRangeFaceMap.begin();itr!=m_lowestVertToRangeFaceMap.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = itr->first;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < reinforceBallR)
                {
                    std::set<OpenMesh::FaceHandle>& faceArea = itr->second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceArea.find(OpenMesh::FaceHandle(tempFaceID)) != faceArea.end())
                    {
                        vertFind = itr->first;
                        isFind = true;
                        break;
                    }
                }

            }
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                indexCnt = indexCnt;
            }
        }
        else if(tipTemp.attr == LOWEST_LINE_POINT) //最低线性质的点，通过faceid 找到所在的边，再通过这个边去索引m_supportEdgeVV
        {
            int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
            OpenMesh::FaceHandle face = mesh.face_handle(tempFaceID);
            OpenMesh::HalfedgeHandle hfFind;
            bool isFindEdg = false;
            for(const auto& hfe:mesh.fh_range(face))
            {
                OpenMesh::VertexHandle vertFrom = mesh.from_vertex_handle(hfe);
                OpenMesh::VertexHandle vertTo = mesh.to_vertex_handle(hfe);
                Traits::Point fromP = mesh.point(vertFrom);
                Traits::Point toP = mesh.point(vertTo);
                Traits::Point dir1 = fromP - tipTemp.point;
                Traits::Point dir2 = toP - tipTemp.point;
                dir1.normalize();
                dir2.normalize();
                float dotValue = Math3DHelper::dotProduct(dir1,dir2);
                if(std::abs(dotValue-(-1)) < 1e-5) //支撑点落在最低边上
                {
                    hfFind = hfe;
                    isFindEdg = true;
                    break;
                }
            }
            if(isFindEdg)
            {
                OpenMesh::VertexHandle vertFind;
                bool isFind = false;
                int lowestLineGroupIndexFind = -1;
                int lowestLineGroupIndex = -1;
                for( auto itr=m_supportEdgeVV.begin();itr!=m_supportEdgeVV.end();itr++)
                {
                    lowestLineGroupIndex++;
                    bool isBreak2 = false;
                    const std::set<std::vector<OpenMesh::HalfedgeHandle>>& hfVS = *itr;
                    for( auto& hfVEle: hfVS)
                    {
                        bool isBreak1 = false;
                        for(auto& hf:hfVEle) //通过上述找到的最低边去计算对应的索引
                        {
                            if(hf==hfFind)
                            {
                                lowestLineGroupIndexFind = lowestLineGroupIndex;
                                isBreak1 = true;
                                isFind = true;
                            }
                        }
                        if(isBreak1)
                        {
                            isBreak2 = true;
                            break;
                        }
                    }
                    if(isBreak2)
                    {
                        break;
                    }
                }
                if(isFind)
                {
                    relationTemp.lowestLineGroupIndex = lowestLineGroupIndexFind;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
                }
                else
                {
                    indexCnt = indexCnt;
                }
            }

        }
        else if(tipTemp.attr == LOWEST_LINE_AROUND_POINT) //最低线周围点，通过tip的faceid 去搜索 m_lowestLinesToRangeFaceMap
        {
            bool isFind = false;
            int lowestLineGroupIndex = -1;
            for( auto& ele:m_lowestLinesToRangeFaceMap)
            {
                std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& faceVV = ele.second;
                bool isBreak1 = false;
                for(auto& faceVVEle:faceVV)
                {
                    const std::set<OpenMesh::FaceHandle>& faceS = faceVVEle.second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceS.find(OpenMesh::FaceHandle(tempFaceID)) != faceS.end() )
                    {
                        OpenMesh::HalfedgeHandle hf = faceVVEle.first;
                        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                        Traits::Point fromP = mesh.point(vFrom);
                        Traits::Point toP = mesh.point(vTo);
                        Traits::Point hfDir = toP - fromP;
                        hfDir.normalize();
                        Traits::Point pCross;
                        Traits::Point fnTemp;
                        Math3DHelper::getVerticalPoint(fromP,toP, tipTemp.point, pCross);
                        if(Math3DHelper::distance(tipTemp.point,pCross) < reinforceBallR)
                        {
                            if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                            {
                                lowestLineGroupIndex = ele.first;
                                isBreak1 = true;
                                isFind = true;
                                break;
                            }
                        }

                    }
                }
                if(isBreak1)
                {
                    break;
                }
            }
            if(isFind)
            {
                relationTemp.lowestLineGroupIndex = lowestLineGroupIndex;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                indexCnt = indexCnt;
            }

        }
        else // INIT_SUPPORT_TIP_ARR 手动编辑生成支撑的支撑点暂时没有绑定到空间关系中，后面需要改进。
        {
            indexCnt = indexCnt;
        }
    }
    return true;
}

//对于划线支撑，等高线支撑，若没有全局空间关系，那么这类支撑点类似于手动支撑添加的支撑点，在追加支撑时会被重新绑定到空间关系上并对新追加的支撑产生互斥，而如果已经有空间关系，那么就会等高线支撑画线支撑就会此刻绑定到空间关系中。
bool TreeSupportModel::updatePartSupportTipDescToWholeDescForPaintLineSupport(std::vector<SupportTip>& supportTipVFilter,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescVFilterOut)
{
    MyMesh& mesh = modelMeshPtr->m_meshMap[MAIN_MESH];
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig(); //有待考虑，用的是什么时候的config,撤销时这种锚点信息还原按理要用当时的config才能准确的还原锚点描述信息？？？
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    int indexCnt = 0;
    for(auto& tipTemp:supportTipVFilter) //并不能保证每个tip 都能成功绑定到 空间关系上，哪怕这是个正常的黏连在模型表面的支撑，所以需要注意这个逻辑，后期可以不断完善这种空间绑定
    {
        indexCnt++;
        SupportTipWithRelation relationTemp;

        if(tipTemp.attr == SUPPORT_FACE_POINT)
        {
            bool isFind = false;
            for(auto itr=m_supportFaceVV.begin();itr!=m_supportFaceVV.end();itr++)
            {
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tempFaceID) ) != itr->end())
                {
                    relationTemp.supportAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
                    isFind = true;
                    break;
                }
                else//没能绑定到支撑区域的支撑点则记录映射信息，后续该支撑点不纳入排斥作用。
                {

                }
            }
            if(!isFind) //局部区域中 是悬垂支撑点，但对应到全局空间关系中，属于超出悬垂角的大角度区域支撑，合理的方法是新增大角度支撑类型，但目前并没有给出该类型的数据结构支持，后续需要考量这个优化？？？？？？
            {
                //没找到的情况需要处理，不在悬垂面上。需要考虑落在倾斜角很大的朝下的面片上，或者统一归为一类支撑点
                indexCnt = indexCnt;
                tipTemp.attr = INIT_SUPPORT_TIP_ARR;
                tipTemp.attrChild = INIT_SUPPORT_TIP_ARR;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp); //relationTemp 是初始化的空值，大角度类型的支撑 暂时用INIT_SUPPORT_TIP_ARR 代替

            }
        }
        else if(tipTemp.attr == LOWEST_VERT_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_supportVertV.begin();itr!=m_supportVertV.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = *itr;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < 1e-5)
                {
                    vertFind = vertTemp;
                    isFind = true;
                    break;

                }
            }
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                indexCnt = indexCnt;
            }
        }
        else if(tipTemp.attr ==  LOWEST_FACE_POINT) //归并后不会再走这套逻辑，但是可以保留用于后续对比效果
        {
            bool isFind = false;
            for(auto itr=m_supportLowestFaceVV.begin();itr!=m_supportLowestFaceVV.end();itr++)
            {
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tempFaceID)) != itr->end())
                {
                    relationTemp.lowestFaceAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
                    isFind = true;
                    break;
                }
                else
                {

                }
            }
            if(!isFind)
            {
                indexCnt = indexCnt;
                tipTemp.attr = INIT_SUPPORT_TIP_ARR; //这段代码是新增的，是否会影响到原有的支撑效果？？
                tipTemp.attrChild = INIT_SUPPORT_TIP_ARR;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp); //参照上方代码 SUPPORT_FACE_POINT 的处理，无法从局部空间绑定到全局空间时的情况怎么处理？？目前看这类更新空间关系失败的点会被剔除
            }
        }
        else if(tipTemp.attr == LOWEST_VERT_AROUND_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_lowestVertToRangeFaceMap.begin();itr!=m_lowestVertToRangeFaceMap.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = itr->first;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < reinforceBallR)
                {
                    std::set<OpenMesh::FaceHandle>& faceArea = itr->second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceArea.find(OpenMesh::FaceHandle(tempFaceID)) != faceArea.end())
                    {
                        vertFind = itr->first;
                        isFind = true;
                        break;
                    }
                }

            }
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                indexCnt = indexCnt;
            }
        }
        else if(tipTemp.attr == LOWEST_LINE_POINT) //最低线性质的点，通过faceid 找到所在的边，再通过这个边去索引m_supportEdgeVV
        {
            int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
            OpenMesh::FaceHandle face = mesh.face_handle(tempFaceID);
            OpenMesh::HalfedgeHandle hfFind;
            bool isFindEdg = false;
            for(const auto& hfe:mesh.fh_range(face))
            {
                OpenMesh::VertexHandle vertFrom = mesh.from_vertex_handle(hfe);
                OpenMesh::VertexHandle vertTo = mesh.to_vertex_handle(hfe);
                Traits::Point fromP = mesh.point(vertFrom);
                Traits::Point toP = mesh.point(vertTo);
                Traits::Point dir1 = fromP - tipTemp.point;
                Traits::Point dir2 = toP - tipTemp.point;
                dir1.normalize();
                dir2.normalize();
                float dotValue = Math3DHelper::dotProduct(dir1,dir2);
                if(std::abs(dotValue-(-1)) < 1e-5) //支撑点落在最低边上
                {
                    hfFind = hfe;
                    isFindEdg = true;
                    break;
                }
            }
            if(isFindEdg)
            {
                OpenMesh::VertexHandle vertFind;
                bool isFind = false;
                int lowestLineGroupIndexFind = -1;
                int lowestLineGroupIndex = -1;
                for( auto itr=m_supportEdgeVV.begin();itr!=m_supportEdgeVV.end();itr++)
                {
                    lowestLineGroupIndex++;
                    bool isBreak2 = false;
                    const std::set<std::vector<OpenMesh::HalfedgeHandle>>& hfVS = *itr;
                    for( auto& hfVEle: hfVS)
                    {
                        bool isBreak1 = false;
                        for(auto& hf:hfVEle) //通过上述找到的最低边去计算对应的索引
                        {
                            if(hf==hfFind)
                            {
                                lowestLineGroupIndexFind = lowestLineGroupIndex;
                                isBreak1 = true;
                                isFind = true;
                            }
                        }
                        if(isBreak1)
                        {
                            isBreak2 = true;
                            break;
                        }
                    }
                    if(isBreak2)
                    {
                        break;
                    }
                }
                if(isFind)
                {
                    relationTemp.lowestLineGroupIndex = lowestLineGroupIndexFind;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
                }
                else
                {
                    indexCnt = indexCnt;
                }
            }

        }
        else if(tipTemp.attr == LOWEST_LINE_AROUND_POINT) //最低线周围点，通过tip的faceid 去搜索 m_lowestLinesToRangeFaceMap
        {
            bool isFind = false;
            int lowestLineGroupIndex = -1;
            for( auto& ele:m_lowestLinesToRangeFaceMap)
            {
                std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& faceVV = ele.second;
                bool isBreak1 = false;
                for(auto& faceVVEle:faceVV)
                {
                    const std::set<OpenMesh::FaceHandle>& faceS = faceVVEle.second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceS.find(OpenMesh::FaceHandle(tempFaceID)) != faceS.end() )
                    {
                        OpenMesh::HalfedgeHandle hf = faceVVEle.first;
                        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                        Traits::Point fromP = mesh.point(vFrom);
                        Traits::Point toP = mesh.point(vTo);
                        Traits::Point hfDir = toP - fromP;
                        hfDir.normalize();
                        Traits::Point pCross;
                        Traits::Point fnTemp;
                        Math3DHelper::getVerticalPoint(fromP,toP, tipTemp.point, pCross);
                        if(Math3DHelper::distance(tipTemp.point,pCross) < reinforceBallR)
                        {
                            if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                            {
                                lowestLineGroupIndex = ele.first;
                                isBreak1 = true;
                                isFind = true;
                                break;
                            }
                        }

                    }
                }
                if(isBreak1)
                {
                    break;
                }
            }
            if(isFind)
            {
                relationTemp.lowestLineGroupIndex = lowestLineGroupIndex;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                supportTipDescVFilterOut.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                indexCnt = indexCnt;
            }

        }
        else // INIT_SUPPORT_TIP_ARR 手动编辑生成支撑的支撑点暂时没有绑定到全局空间关系中，所以不会参与互斥，后面需要改进。
        {
            indexCnt = indexCnt;
        }
    }
    return true;
}

//归并悬垂区域和最低区域后的写法
bool  TreeSupportModel::caculateAddNewTipMerge(MyMesh& mesh,GeomTrianglesType type,std::set<int>& tipIdSetIn,std::map<int,SupportTip>& idToSupportTipMapIn,std::map<int,int>& supoortTipIdToNewFaceIndexMap,std::vector<SupportTip>& supportTipVFilter)
{

    //先自动支撑立即取消，再手动支撑添加一根，再追加支撑立即取消，再追加支撑，在追加支撑取消时会计算了部分 m_supportFaceVV，m_supportEdgeVV，m_supportVertV，导致再次追加支撑时不会再计算这类数据，但保留的之前的这个数据并不完整
    if(m_supportFaceVV.size()==0 && m_supportAndLowestFaceVV.size()==0 &&m_supportEdgeVV.size()==0 && m_supportVertV.size()==0) //导入模型，直接手动支撑，再退出手动支撑直接自动支撑的追加生成模式下的逻辑
    {
        isDoSearchFeatureAgainWhenAddTree = true;
        tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
        tipSearchHelpler.searchSupportAreaMerge(mesh,type ,m_bigDegreeDownFaceVV,m_supportFaceVV,m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    }
    std::vector<SupportTip> supportTipV; //把支撑点抽取到类中做成员变量，其他使用地方用id索引，这样设计会更合理，目前是 m_supportTipDescV 做成员变量
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV; //新的锚点间距重新计算得到的描述信息
    VertLineFaceRelation spaceRelation;
    //自动支撑过程中 samplingTipsNew 会生成  m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap ，新优化的代码逻辑中 在  searchSupportArea 的新增加的函数中做了
    //为了维持和 自动支撑一样的流程，继续使用不大好的老的写法
    //tipSearchHelpler.samplingTipsNew(mesh,true, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap,m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,supportTipDescV,spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap); //spaceRelation 与m_spaceRelatio 有着相同的数据
    //tipSearchHelpler.samplingTipsNewMerge(mesh,false,m_supportFaceVV, m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap, m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,m_supportTipDescV,m_spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap);
    std::vector<std::vector<std::pair<Traits::Point,float>>> boudaryPointFilterDisVec;
    tipSearchHelpler.samplingTipsNewMerge(mesh,false,m_bigDegreeDownFaceVV,boudaryPointFilterDisVec,m_supportFaceVV, m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap, m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,supportTipDescV,spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap);



    //因为可能重新计算 模型特征信息，m_supportFaceVV，m_supportEdgeVV等等，所以对原先的锚点描述信息m_supportTipDescV需要重新计算
    updateSupportTipAndDescImf(idToSupportTipMapIn); //为何要做这个处理， setmode时处理更合适，重新计算 锚点及描述信息

    std::vector<std::pair<SupportTipWithRelation,SupportTip>> m_supportTipDescVTemp;
    for(auto& ele:m_supportTipDescV) //追加支撑时再取消，可能已经有值写入了 m_supportTipDescV？？
    {
        if(tipIdSetIn.find(ele.second.tipId) != tipIdSetIn.end()) //得到当下现存的支撑锚点信息
        {
            m_supportTipDescVTemp.push_back(ele);
        }
    }
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVFilter;
    tipSearchHelpler.addNewTips(mesh, spaceRelation,m_supportTipDescVTemp,supportTipDescV,supportTipVFilter,supportTipDescVFilter);
    std::copy(supportTipDescVFilter.begin(),supportTipDescVFilter.end(), std::back_inserter(m_supportTipDescV) );
    for(auto& supportTipTemp:supportTipVFilter) //调整数据结构测是尝试性代码 ,后面可以去除 supportTipV，m_supportTipDescV数据结构
    {
        m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
    }

    return true;
}

bool  TreeSupportModel::caculateTipNewMerge(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipV)
{
    tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
    //std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVV;
    //std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVV;
    // std::vector<OpenMesh::VertexHandle> supportVertV;
    //std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVV;
    //std::vector<LowestFaceAreaDescribe> supportLowestFaceDesV;

    //tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    //std::vector<std::vector<OpenMesh::FaceHandle>> bigDegreeDownFaceVV;

    //原先的写法
    //tipSearchHelpler.searchSupportAreaMerge(mesh,type ,m_bigDegreeDownFaceVV,m_supportFaceVV,m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);


    std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMapTemp;
    std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMapTemp;
    tipSearchHelpler.searchSupportAreaMerge(mesh,type ,m_bigDegreeDownFaceVV,m_supportFaceVV,m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,lowestVertToRangeFaceMapTemp,lowestLinesToRangeFaceMapTemp,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    std::vector<std::vector<OpenMesh::FaceHandle>> filterBigDegreeDownFaceVV;
    std::vector<std::vector<std::pair<Traits::Point,float>>> boudaryPointFilterDisVec;
#ifdef DEGREE_FACEAREA_SUPPORT
    tipSearchHelpler.filterBigDegreeDownFaceArea(mesh,type,m_bigDegreeDownFaceVV,m_supportAndLowestFaceVV,lowestVertToRangeFaceMapTemp,lowestLinesToRangeFaceMapTemp,filterBigDegreeDownFaceVV,boudaryPointFilterDisVec);
#endif

    if(processManeger.finishSearchSupportArea()) processManeger.setStopFlag(true);
    processManeger.isNeedInterupWithSave();
    //std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;
    //VertLineFaceRelation spaceRelation;
    //m_supportTipDescV 这个支撑点的描述信息在后期加支撑时不是每个点都能加上支撑，所以不能完全用这个数据去做追加支撑时的互斥处理

#ifdef NEED_DUNPAI_TEST
    for(int i=0;i<m_supportVertV.size();i++)
    {
        auto& vertTemp = m_supportVertV[i];
        std::vector<QVector3D> pointVec;
        Traits::Point p = mesh.point(vertTemp);
        pointVec.emplace_back(p[0],p[1],p[2]);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestPoint_"+QString::number(i) +".obj";
        MeshCommonArg::writePoints( pointVec,path.toStdString());
    }
    for(int i=0;i<m_supportVertV.size();i++)
    {
        auto& vertTemp = m_supportVertV[i];
        std::vector<QVector3D> pointVec;
        Traits::Point p = mesh.point(vertTemp);
        int lowestVoxelIndex = m_gridVoxel.pos2VoxelIndex(QVector3D(p[0],p[1],p[2]));
        QVector3D lowestVoxelPos = m_gridVoxel.voxelIndex2Pos(lowestVoxelIndex);
        pointVec.emplace_back(lowestVoxelPos[0],lowestVoxelPos[1],lowestVoxelPos[2]);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestPointVoxelPos_"+QString::number(i) +".obj";
        MeshCommonArg::writePoints( pointVec,path.toStdString());
    }
#endif
#ifdef NEED_DUNPAI

    //盾牌类型识别
    {
    std:vector<OpenMesh::VertexHandle> dunPaiVec;
        int lowestVertCntIndex = 0;
        for(auto& lowestVert: m_supportVertV)
        {
            std::vector<OpenMesh::FaceHandle> areaFaceV;
            float zPlaneH;
            bool isDunPaiRes = isDunPaiClass(mesh,lowestVert,lowestVertCntIndex,areaFaceV,zPlaneH);
            if(isDunPaiRes)
            {
                dunPaiVec.push_back(lowestVert);
                if(true)
                {
                    QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\dunpaiArea_"+QString::number(lowestVertCntIndex)+ ".obj";
                    MeshCommonArg::writeOutFaceSet(mesh,areaFaceV, path.toStdString());
                }
                std::vector<OpenMesh::FaceHandle> areaFaceVFilter;
                for(auto& faceTemp: areaFaceV)
                {
                    Traits::Point fn = mesh.calc_face_normal(faceTemp);
                    if(fn[2] <0)
                    {
                        areaFaceVFilter.push_back(faceTemp);
                    }
                }
                if(areaFaceVFilter.size()>0)
                    m_supportDunPaiFaceVV.push_back(std::move(areaFaceVFilter));
            }
            lowestVertCntIndex++;
        }
    }
#endif


    //tipSearchHelpler.samplingTipsNew(mesh,false, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap, m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,m_supportTipDescV,m_spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap);
    tipSearchHelpler.samplingTipsNewMerge(mesh,false,m_bigDegreeDownFaceVV,boudaryPointFilterDisVec,m_supportFaceVV, m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap, m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,m_supportTipDescV,m_spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap);
    processManeger.isNeedInterupWithSave();

    for(auto supportTipItr= supportTipV.begin();supportTipItr != supportTipV.end();) //配合贴底打印的需要
    {
        if(supportTipItr->point[2] < 1e-2)
        {
            supportTipItr = supportTipV.erase(supportTipItr);
        }
        else
        {
            supportTipItr++;
        }
    }

    for(auto& supportTipTemp:supportTipV) //调整数据结构测是尝试性代码
    {
        m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
    }
    if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true);
    return true;
}

bool  TreeSupportModel::caculateTipNew(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipV)
{
    tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
    //std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVV;
    //std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVV;
    // std::vector<OpenMesh::VertexHandle> supportVertV;
    //std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVV;
    //std::vector<LowestFaceAreaDescribe> supportLowestFaceDesV;

    tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    if(processManeger.finishSearchSupportArea()) processManeger.setStopFlag(true);
    processManeger.isNeedInterupWithSave();
    //std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;
    //VertLineFaceRelation spaceRelation;
    //m_supportTipDescV 这个支撑点的描述信息在后期加支撑时不是每个点都能加上支撑，所以不能完全用这个数据去做追加支撑时的互斥处理

#ifdef NEED_DUNPAI_TEST
    for(int i=0;i<m_supportVertV.size();i++)
    {
        auto& vertTemp = m_supportVertV[i];
        std::vector<QVector3D> pointVec;
        Traits::Point p = mesh.point(vertTemp);
        pointVec.emplace_back(p[0],p[1],p[2]);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestPoint_"+QString::number(i) +".obj";
        MeshCommonArg::writePoints( pointVec,path.toStdString());
    }
    for(int i=0;i<m_supportVertV.size();i++)
    {
        auto& vertTemp = m_supportVertV[i];
        std::vector<QVector3D> pointVec;
        Traits::Point p = mesh.point(vertTemp);
        int lowestVoxelIndex = m_gridVoxel.pos2VoxelIndex(QVector3D(p[0],p[1],p[2]));
        QVector3D lowestVoxelPos = m_gridVoxel.voxelIndex2Pos(lowestVoxelIndex);
        pointVec.emplace_back(lowestVoxelPos[0],lowestVoxelPos[1],lowestVoxelPos[2]);
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestPointVoxelPos_"+QString::number(i) +".obj";
        MeshCommonArg::writePoints( pointVec,path.toStdString());
    }
#endif
#ifdef NEED_DUNPAI

    //盾牌类型识别
    {
    std:vector<OpenMesh::VertexHandle> dunPaiVec;
        int lowestVertCntIndex = 0;
        for(auto& lowestVert: m_supportVertV)
        {
            std::vector<OpenMesh::FaceHandle> areaFaceV;
            float zPlaneH;
            bool isDunPaiRes = isDunPaiClass(mesh,lowestVert,lowestVertCntIndex,areaFaceV,zPlaneH);
            if(isDunPaiRes)
            {
                dunPaiVec.push_back(lowestVert);
                if(true)
                {
                    QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\dunpaiArea_"+QString::number(lowestVertCntIndex)+ ".obj";
                    MeshCommonArg::writeOutFaceSet(mesh,areaFaceV, path.toStdString());
                }
                std::vector<OpenMesh::FaceHandle> areaFaceVFilter;
                for(auto& faceTemp: areaFaceV)
                {
                    Traits::Point fn = mesh.calc_face_normal(faceTemp);
                    if(fn[2] <0)
                    {
                        areaFaceVFilter.push_back(faceTemp);
                    }
                }
                if(areaFaceVFilter.size()>0)
                    m_supportDunPaiFaceVV.push_back(std::move(areaFaceVFilter));
            }
            lowestVertCntIndex++;
        }
    }
#endif


    tipSearchHelpler.samplingTipsNew(mesh,false, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestFaceAreaFilterLowestVertMap, m_supportDunPaiFaceVV,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,supportTipV,m_supportTipDescV,m_spaceRelation,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap);
    processManeger.isNeedInterupWithSave();

    for(auto supportTipItr= supportTipV.begin();supportTipItr != supportTipV.end();) //配合贴底打印的需要
    {
        if(supportTipItr->point[2] < 1e-2)
        {
            supportTipItr = supportTipV.erase(supportTipItr);
        }
        else
        {
            supportTipItr++;
        }
    }

    for(auto& supportTipTemp:supportTipV) //调整数据结构测是尝试性代码
    {
        m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
    }
    if(processManeger.finishSamplingPoint()) processManeger.setStopFlag(true);
    return true;
}
//克隆时公用了 modelMeshPtr，需要把源对象中的 mesh 的特征数据在当前自身 TreeSupportModel 中重新计算得到
bool  TreeSupportModel::setCloneModelWithException()
{
    if(processManeger.enterAgr()) processManeger.setStopFlag(true);
    if(modelMeshPtr->m_meshMap.size()==0)
    {
        return false;
    }
    modelMeshPtr->collisionCheckHelpler.clearCollisionCheck();
    int loopCnt = -1;
    int stepProgress = (12 - 3)/modelMeshPtr->m_meshMap.size();
    for(auto& mesh:modelMeshPtr->m_meshMap )
    {
        loopCnt++;
        initSupportByMesh( mesh.second,mesh.first, loopCnt,stepProgress) ;

    }

    return true;
}

bool  TreeSupportModel::calcuModelFeatrueWithException(bool isNeedClearModelFeatrue,bool isRecoverScene)
{
    if(processManeger.enterAgr()) processManeger.setStopFlag(true);
    //clearTreeSupport();  需要斟酌下这行代码过去写的用途？？？
    if(isNeedClearModelFeatrue)
        clearModeFeatrue(); //存在复杂交互时，客户单端在当前支撑对象本身存在mode 时再次设置，也很正常，当前的mode和新传入的mode坐标系不一致，比如抬升高度不一致，所以需要先清空当前的mode
    int loopCnt = 1;
    int stepProgress = 9;
    MyMesh& mesh = modelMeshPtr->m_meshMap[MAIN_MESH];
    initSupportByMesh( mesh,MAIN_MESH,loopCnt,stepProgress) ;
    processManeger.isNeedInterupWithSave();
    if(processManeger.finishSetMode()) processManeger.setStopFlag(true);  //这个重构后会出问题？？？？？
    return true;
}
//这个函数成了 init的功能
bool  TreeSupportModel::setModelWithException(const AnycubicSupport::SupportModelType &modelVec,bool isNeedClearModel,bool isRecoverScene)
{


    if(processManeger.enterAgr()) processManeger.setStopFlag(true);
    //clearTreeSupport();  需要斟酌下这行代码过去写的用途？？？
    if(isNeedClearModel)
        clearMode(); //存在复杂交互时，客户单端在当前支撑对象本身存在mode 时再次设置，也很正常，当前的mode和新传入的mode坐标系不一致，比如抬升高度不一致，所以需要先清空当前的mode
    modelMeshPtr->setModelMesh(modelVec);
    //    TreeSupportConfigG config;
    //    initConfig(config);
    int loopCnt = 1;
    int stepProgress = (12 - 3)/modelVec.size();
    MyMesh& mesh = modelMeshPtr->m_meshMap[MAIN_MESH];

    initSupportByMesh( mesh,MAIN_MESH,loopCnt,stepProgress) ;
    processManeger.isNeedInterupWithSave();
    if(processManeger.finishSetMode()) processManeger.setStopFlag(true);  //这个重构后会出问题？？？？？
    return true;
}

//里面设置面片的属性，需要在手动绘制流程结束后恢复回去。
bool  TreeSupportModel::getPartAreaFeature(MyMesh& mesh,GeomTrianglesType meshType,bool isAllAreaFaceNeedSupport,std::vector<int>& areaFaceIndexV,std::vector<OpenMesh::FaceHandle>& supportAndLowestFaceS,std::vector<OpenMesh::FaceHandle>& supportFaceS,std::vector<OpenMesh::FaceHandle>& lowestFaceS,std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceS,std::vector<OpenMesh::FaceHandle>& upFaceS, std::map<int,int>& faceTextureMapOut)
{
    tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
    MeshCommonArg::requestStatus(modelMeshPtr->m_meshMap[meshType]);
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getChildConfig(m_modelConfigId);
    float maxFaceDegree = curConfig.configOld.supportParaBar.criticalAngle;
    if(isAllAreaFaceNeedSupport)
    {
        maxFaceDegree = 90.f; //如果客户端设置了对绘制的所有面片区域都进行加支撑，则简化理解为悬垂面的阈值角度为 90 度，这样竖直的面片也会当做悬垂面
    }
    float maxSupportFaceDegree = std::cos( Math3DHelper::angleToRadian(maxFaceDegree+0.1) ); //+0.1，使得 maxFaceDegree 取到等于号
    start_timer();

   // std::set<OpenMesh::FaceHandle> supportAndLowestFaceS;
    //std::set<OpenMesh::FaceHandle> supportFaceS;
   // std::set<OpenMesh::FaceHandle> lowestFaceS;
    //std::set<OpenMesh::FaceHandle> bigDegreeDownFaceS;
   // std::set<OpenMesh::FaceHandle> upFaceS;


    std::mutex mutex;
    //num_threads(2) 调试发现：用两个线程去做，线程数量并非越多越好，线程之间切换也消耗时间，
    //schedule(dynamic,30000) 一个线程一次执行取 循环次数索引值30000个，这30000个索引值执行时会在同一次线程中



    processManeger.isNeedInterupWithSave();
#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
        //  #pragma omp parallel for schedule(dynamic,100)
    //for(int index=0; index< mesh.n_faces();index++)
    for(int i=0;i<areaFaceIndexV.size();i++)
    {
        auto& faceId = areaFaceIndexV[i];
        if(processManeger.isNeedStop)
        {
            continue;
        }
#pragma omp critical(noConcurrentArea)
        {
            if(processManeger.setModel(3)) processManeger.setStopFlag(true);
        }


        // cout<<" setModel index == " <<index<<"omp_get_thread_num == "<<omp_get_thread_num() <<std::endl;

        OpenMesh::FaceHandle face = mesh.face_handle(faceId);
        Traits::Point fn = mesh.calc_face_normal(face);
        Traits::Point verticalN(0,0,-1);
        double dotValue = Math3DHelper::dotProduct(fn,verticalN);
        //std::lock_guard<std::mutex> locker(mutex); // 多个线程对容器做插入操作，加锁，但会影响效率，最好用无锁机制
        float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._lowestFaceAngle ));
#pragma omp critical(noConcurrentArea) //取消并发的区域，相当于加锁，效率调试发现比 传统锁机制要快
        {

            if(dotValue > maxSupportFaceDegree) //将悬垂区域和最低面区域融为一体，解决支撑简化专项中的  支撑简化-偏移.stl 问题
            {
                supportAndLowestFaceS.push_back(face);
            }


            if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue) //最低面
            {
                faceTextureMapOut[faceId] = mesh.texture_index(face);
                mesh.set_texture_index(face,LOWEST_FACE_INDEX); //标识为 1  LOWEST_FACE_INDEX
                lowestFaceS.push_back(face);

            }
            else if(dotValue > maxSupportFaceDegree) // 悬垂面   ，这其中不包括最低面
            {
                faceTextureMapOut[faceId] = mesh.texture_index(face);
                mesh.set_texture_index(face,SUPPORT_FACE_INDEX); //标识为 1 ，是需要加支撑的面片,这其中包括了局部最低面
                supportFaceS.push_back(face);
            }
            else if( dotValue > 0) //面片超出了加支撑的要求，但是仍旧朝向下方的面片，仍旧朝向下方的角度可以加入异常临界值考虑，比如与垂直向下放下夹角大于 89度定义为朝下
            {
                faceTextureMapOut[faceId] = mesh.texture_index(face);
                mesh.set_texture_index(face,MAX_DEGREE_DOWN_INDEX);
                bigDegreeDownFaceS.push_back(face);
            }
            else
            {
                faceTextureMapOut[faceId] = mesh.texture_index(face);
                mesh.set_texture_index(face,UP_FACE_INDEX);//朝向上方的面片
                upFaceS.push_back(face);
            }
        }
    }
    processManeger.isNeedInterupWithSave();
   // if(processManeger.setModel(3+loopCnt*stepProgress + stepProgress)) processManeger.setStopFlag(true);
    end_timer("setModel time=======");

    //tipSearchHelpler.m_supportAndLowestFaceSMap[meshType] = std::move(supportAndLowestFaceS);

    //tipSearchHelpler.m_lowestFaceSMap[meshType] = std::move(lowestFaceS);

    //tipSearchHelpler.m_supportFaceSMap[meshType] = std::move(supportFaceS);
    //tipSearchHelpler.m_bigDegreeDownFaceSMap[meshType] = std::move(bigDegreeDownFaceS);

    return true;
}


bool  TreeSupportModel::initSupportByMesh(MyMesh& mesh,GeomTrianglesType meshType,int loopCnt,int stepProgress)
{
    tipSearchHelpler.initTreeSupportSearchTip(&processManeger,&modelMeshPtr->collisionCheckHelpler,modelMeshPtr);
    MeshCommonArg::requestStatus(modelMeshPtr->m_meshMap[meshType]);
#ifdef MESH_LOG
    MeshCommonArg::write(mesh,"D:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh123.obj");
#endif

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getChildConfig(m_modelConfigId);
    float maxFaceDegree = curConfig.configOld.supportParaBar.criticalAngle;
    //float maxSupportFaceDegree = std::cos( Math3DHelper::angleToRadian(maxFaceDegree+0.1) ); //+0.1，使得 maxFaceDegree 取到等于号
    float maxSupportFaceDegree = std::cos( Math3DHelper::angleToRadian(maxFaceDegree) )-0.0001; //+0.1，使得 maxFaceDegree 取到等于号
    start_timer();
    /*
    std::set<OpenMesh::FaceHandle> supportAndLowestFaceS;
    std::set<OpenMesh::FaceHandle> supportFaceS;
    std::set<OpenMesh::FaceHandle> lowestFaceS;
    std::set<OpenMesh::FaceHandle> bigDegreeDownFaceS;
    std::set<OpenMesh::FaceHandle> upFaceS;
    */
    std::vector<OpenMesh::FaceHandle> supportAndLowestFaceS; //reserver 设置容量处理？？？
    std::vector<OpenMesh::FaceHandle> supportFaceS;
    std::vector<OpenMesh::FaceHandle> lowestFaceS;
    std::vector<OpenMesh::FaceHandle> bigDegreeDownFaceS;
    std::vector<OpenMesh::FaceHandle> upFaceS;
    std::mutex mutex;
    //num_threads(2) 调试发现：用两个线程去做，线程数量并非越多越好，线程之间切换也消耗时间，
    //schedule(dynamic,30000) 一个线程一次执行取 循环次数索引值30000个，这30000个索引值执行时会在同一次线程中
    int n =         mesh.n_faces();
    cout <<"nnnn== "<<n<<std::endl;
#ifdef NEED_DUNPAI
        Traits::Point boundMinPTemp(1e8,1e8,1e8);
        Traits::Point boundMaxPTemp(-1e8,-1e8,-1e8);
#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
        //  #pragma omp parallel for schedule(dynamic,100)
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
        start_timer();
        m_gridVoxel.init(&mesh,boundMinP,boundMaxP);
        m_gridVoxel.buildVoxels();
        end_timer("gridVoxel time");

#endif

    processManeger.isNeedInterupWithSave();
#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
        //  #pragma omp parallel for schedule(dynamic,100)
    for(int index=0; index< mesh.n_faces();index++)
    {

        if(processManeger.isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {
             if(processManeger.setModel(3)) processManeger.setStopFlag(true);
        }


        // cout<<" setModel index == " <<index<<"omp_get_thread_num == "<<omp_get_thread_num() <<std::endl;

        OpenMesh::FaceHandle face = mesh.face_handle(index);
        Traits::Point fn = mesh.calc_face_normal(face);
        Traits::Point verticalN(0,0,-1);
        double dotValue = Math3DHelper::dotProduct(fn,verticalN);
        //std::lock_guard<std::mutex> locker(mutex); // 多个线程对容器做插入操作，加锁，但会影响效率，最好用无锁机制
        float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._lowestFaceAngle ));
#pragma omp critical(noConcurrentArea) //取消并发的区域，相当于加锁，效率调试发现比 传统锁机制要快
        {

            if(dotValue >= maxSupportFaceDegree) //将悬垂区域和最低面区域融为一体，解决支撑简化专项中的  支撑简化-偏移.stl 问题
            {
                supportAndLowestFaceS.push_back(face);
            }


            if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue) //最低面
            {
                mesh.set_texture_index(face,LOWEST_FACE_INDEX); //标识为 1  LOWEST_FACE_INDEX
                lowestFaceS.push_back(face);

            }
            else if(dotValue >= maxSupportFaceDegree) // 悬垂面   ，这其中不包括最低面
            {
                mesh.set_texture_index(face,SUPPORT_FACE_INDEX); //标识为 1 ，是需要加支撑的面片,这其中包括了局部最低面
                supportFaceS.push_back(face);
            }
            else if( dotValue > 0) //面片超出了加支撑的要求，但是仍旧朝向下方的面片，仍旧朝向下方的角度可以加入异常临界值考虑，比如与垂直向下放下夹角大于 89度定义为朝下
            { //法向水平的面片也可以考虑定义为陡峭区域
                mesh.set_texture_index(face,MAX_DEGREE_DOWN_INDEX);
                bigDegreeDownFaceS.push_back(face);
            }
            else
            {
                mesh.set_texture_index(face,UP_FACE_INDEX);//朝向上方的面片
                upFaceS.push_back(face);
            }
        }
    }


    processManeger.isNeedInterupWithSave();

    if(processManeger.setModel(3+loopCnt*stepProgress + stepProgress)) processManeger.setStopFlag(true);

    end_timer("setModel time=======");

    #ifdef NEED_MODELOUT
    MeshCommonArg::writeOutFaceSet(mesh,bigDegreeDownFaceS,"D:\\zyl\\modelData\\supportModelData\\outputData\\bigDegreeDownFaceSet.stl");
    MeshCommonArg::writeOutFaceSet(mesh,upFaceS,"D:\\zyl\\modelData\\supportModelData\\outputData\\upFaceS.stl");
    MeshCommonArg::writeOutFaceSet(mesh,supportFaceS,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceS.stl");
    MeshCommonArg::writeOutFaceSet(mesh,lowestFaceS,"D:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceS.stl");



    #endif
    /*
    std::sort(supportAndLowestFaceS.begin(),supportAndLowestFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(lowestFaceS.begin(),lowestFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(supportFaceS.begin(),supportFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    std::sort(bigDegreeDownFaceS.begin(),bigDegreeDownFaceS.end(),[&](OpenMesh::FaceHandle& ele1,OpenMesh::FaceHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
*/
    tipSearchHelpler.m_supportAndLowestFaceSMap[meshType] = std::move(supportAndLowestFaceS);
    tipSearchHelpler.m_lowestFaceSMap[meshType] = std::move(lowestFaceS);
    tipSearchHelpler.m_supportFaceSMap[meshType] = std::move(supportFaceS);
    tipSearchHelpler.m_bigDegreeDownFaceSMap[meshType] = std::move(bigDegreeDownFaceS);
    //#ifdef MESH_LOG
    MeshCommonArg::write(mesh,"D:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh.obj");
    //#endif
    #ifdef NEED_DUNPAI_TEST
    MeshCommonArg::write(mesh,"D:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh.obj");
    #endif


    processManeger.isNeedInterupWithSave();

    //if(isRecoverScene)
    // 撤销回退操作也可能会需要重新setmode,需要将锚点信息重新构建绑定到模型上，需要怎么处理？？？
    //setmode 不会对 当前存有的 支撑tree中的 supportTip.faceid 进行更新，手动编辑时不会用到其他tree中的supportTip.faceid,自动支撑也不会用到，只有追加时会用到，所以追加支撑时进行更新。
    //导出场景时直接去支撑中的supportTip.faceIndex 导出，其实也就架空了 supportTip.faceid 的很多作用。
    if(m_idToSupportTipMap.size()>0) //进行初始化时支撑对象中就已经有了支撑点，所以这个支撑点只能是 场景恢复或者模型支撑克隆时就已经设置进来的，所以就需要重建数据上的关联关系
    // 也可能是连续撤销，模型和支撑不匹配后，重新设置进来的model
    {
        for(auto& ele:m_idToSupportTipMap)
        {
            ele.second.faceId = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second.faceIndex];
            //ele.second.faceId = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][ele.second.faceId]; //ele.second.faceId 最初是 faceindex 值，需要调整为 faceid值
        }
       // for(auto& ele:m_idToTreeMap) //后期需要优化这个数据冗余，全局保留一份 supportTip,用 id去映射
       // {
           // ele.second->supportTip.faceId = m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceId];
       // }
        m_supoortTipIdToNewFaceIndexMap.clear();
#ifdef NEED_MERGE_SUPPORT_AND_LOWEST_FACE
        buildSpaceRelationMerge(meshType,m_idToSupportTipMap,m_supoortTipIdToNewFaceIndexMap);
#else
        buildSpaceRelation(meshType,m_idToSupportTipMap,m_supoortTipIdToNewFaceIndexMap);
#endif
    }

    end_timer("initSupportByMesh=======");

    return true;
}
//归并悬垂和最地面后的新写法
bool TreeSupportModel::calSupportTipAtrrMerge(MyMesh& mesh,int faceId,SupportTip& tipInOut)
{
    //假定的是鼠标点击无论如何也不可能刚好点击到最低点或最低线上，只会落在它们的周围
    OpenMesh::FaceHandle faceSearch(faceId);
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._lowestFaceAngle ));

    if(tipInOut.attr==INIT_SUPPORT_TIP_ARR && tipInOut.attrChild==INIT_SUPPORT_TIP_ARR) //手动支撑产生的锚点，更新绑定到空间关系上的属性
    {
        for(auto& ele:m_lowestVertToRangeFaceMap) //tipInOut 落到局部最低点附近
        {
            for(auto& face:ele.second)
            {
                if(faceSearch == face)
                {

                    OpenMesh::VertexHandle vertTemp = ele.first;
                    Traits::Point p = mesh.point(vertTemp);
                    float dis = Math3DHelper::distance(p,tipInOut.point);
                    if(dis < reinforceBallR)
                    {
                        tipInOut.attr = LOWEST_VERT_AROUND_POINT;
                        tipInOut.attrChild = LOWEST_VERT_AROUND_POINT;
                        return true;
                    }


                }
            }
        }

        for(auto& ele:m_lowestLinesToRangeFaceMap) //
        {
            for(auto& vecEle:ele.second) //ele.second: std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>
            {
                for(auto& face:vecEle.second) //vecEle.second  std::set<OpenMesh::FaceHandle>
                {
                    if(faceSearch == face)
                    {


                        OpenMesh::HalfedgeHandle hf = vecEle.first;
                        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                        Traits::Point fromP = mesh.point(vFrom);
                        Traits::Point toP = mesh.point(vTo);
                        Traits::Point hfDir = toP - fromP;
                        hfDir.normalize();
                        Traits::Point pCross;
                        Traits::Point fnTemp;
                        Math3DHelper::getVerticalPoint(fromP,toP, tipInOut.point, pCross);
                        if(Math3DHelper::distance(tipInOut.point,pCross) < reinforceBallR)
                        {
                            if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                            {
                                tipInOut.attr = LOWEST_LINE_AROUND_POINT;
                                tipInOut.attrChild = LOWEST_LINE_AROUND_POINT;
                                return true;
                            }
                        }


                    }
                }

            }
        }
        for(auto& eleVec:m_supportAndLowestFaceVV)
        {
            for(auto& face:eleVec)
            {
                if(faceSearch == face)
                {
                    Traits::Point fn = mesh.calc_face_normal(faceSearch);
                    Traits::Point verticalN(0,0,-1);
                    double dotValue = Math3DHelper::dotProduct(fn,verticalN);
                    if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue) //最低面
                    {
                        tipInOut.attr = LOWEST_FACE_POINT;
                        tipInOut.attrChild = LOWEST_FACE_POINT_NoImpendency; //默认非悬空最低面
                    }
                    else
                    {
                        tipInOut.attr = SUPPORT_FACE_POINT;
                        tipInOut.attrChild = SUPPORT_FACE_POINT;
                    }
                    return true;
                }
            }
        }
    }

    return true;
}
//计算手动支撑添加的支撑锚点的属性，有的手动支撑加在 极小面积支撑区域，加在法向向下但超出了悬垂区域角度的大倾斜角度区域，这类支撑点的属性继续保持原样 INIT_SUPPORT_TIP_ARR，不参与锚点互斥
bool TreeSupportModel::calSupportTipAtrr(MyMesh& mesh,int faceId,SupportTip& tipInOut)
{
    //假定的是鼠标点击无论如何也不可能刚好点击到最低点或最低线上，只会落在它们的周围
    OpenMesh::FaceHandle faceSearch(faceId);
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;

    if(tipInOut.attr==INIT_SUPPORT_TIP_ARR && tipInOut.attrChild==INIT_SUPPORT_TIP_ARR) //手动支撑产生的锚点，更新绑定到空间关系上的属性
    {
        for(auto& ele:m_lowestVertToRangeFaceMap) //tipInOut 落到局部最低点附近
        {
            for(auto& face:ele.second)
            {
                if(faceSearch == face)
                {

                    OpenMesh::VertexHandle vertTemp = ele.first;
                    Traits::Point p = mesh.point(vertTemp);
                    float dis = Math3DHelper::distance(p,tipInOut.point);
                    if(dis < reinforceBallR)
                    {
                        tipInOut.attr = LOWEST_VERT_AROUND_POINT;
                        tipInOut.attrChild = LOWEST_VERT_AROUND_POINT;
                        return true;
                    }


                }
            }
        }

        for(auto& ele:m_lowestLinesToRangeFaceMap) //
        {
            for(auto& vecEle:ele.second) //ele.second: std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>
            {
                for(auto& face:vecEle.second) //vecEle.second  std::set<OpenMesh::FaceHandle>
                {
                    if(faceSearch == face)
                    {


                        OpenMesh::HalfedgeHandle hf = vecEle.first;
                        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                        Traits::Point fromP = mesh.point(vFrom);
                        Traits::Point toP = mesh.point(vTo);
                        Traits::Point hfDir = toP - fromP;
                        hfDir.normalize();
                        Traits::Point pCross;
                        Traits::Point fnTemp;
                        Math3DHelper::getVerticalPoint(fromP,toP, tipInOut.point, pCross);
                        if(Math3DHelper::distance(tipInOut.point,pCross) < reinforceBallR)
                        {
                            if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                            {
                                tipInOut.attr = LOWEST_LINE_AROUND_POINT;
                                tipInOut.attrChild = LOWEST_LINE_AROUND_POINT;
                                return true;
                            }
                        }


                    }
                }

            }
        }
        for(auto& eleVec:m_supportLowestFaceVV) //手动支撑点落到了最低面区域
        {
            for(auto& face:eleVec)
            {
                if(faceSearch == face)
                {
                    tipInOut.attr = LOWEST_FACE_POINT;
                    tipInOut.attrChild = LOWEST_FACE_POINT_NoImpendency; //默认非悬空最低面
                    return true;
                }
            }
        }
        for(auto& eleVec:m_supportFaceVV)
        {
            for(auto& face:eleVec)
            {
                if(faceSearch == face)
                {
                    tipInOut.attr = SUPPORT_FACE_POINT;
                    tipInOut.attrChild = SUPPORT_FACE_POINT;
                    return true;
                }
            }
        }
    }

    return true;
}
//抽壳后传入的模型faceIndex 发生了改变，更新模型时先采用客户端没有通知支撑库是否抽壳，每次射线求交方式更新faceindex,如果发生执行中断是否需要回退 idToSupportTipMap 的faceindex 的修改？？？
bool TreeSupportModel::updateSuppotTipFaceIndexOld(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap)
{

    //std::map<int,int> supoortTipIdToNewFaceIndexMap;
    int equalCnt = 0;
    int noEqualCnt = 0;


#ifdef NEED_MODELOUT
    std::vector<QVector3D> pointPathVec;
    for(auto& ele:idToSupportTipMap)
    {

        if(ele.second.faceIndex == -1 || ele.second.faceId == -1)
            continue; //单根加强支撑
        QVector3D ray_direction = {(float)ele.second.normnal[0],(float)ele.second.normnal[1],(float)ele.second.normnal[2]};
        QVector3D ray_origin = {(float)ele.second.point[0],(float)ele.second.point[1],(float)ele.second.point[2]};
        QVector3D ray_origin2 = ray_origin + 1.f *ray_direction;
        std::vector<QVector3D> linePointVec;
        Math3DHelper::getLinePoint(ray_origin,ray_origin2,linePointVec);
        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointPathVec) );

    }
    QString pathTemp2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\updateSuppotTipFaceIndex_";
    pathTemp2 += ".obj";
    MeshCommonArg::writePoints( pointPathVec,pathTemp2.toStdString());
#endif
    std::vector<QVector3D> failPointOutDesVec;
    std::vector<QVector3D> failPointNoIntersectVec;
    for(auto& ele:idToSupportTipMap)
    {
        //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex; //不做faceindex 的调整，先让手动绘制功能测试方便些，通过后再放开做faceindex的更新
       // continue;

        int atrr = ele.second.attr;
        int atrrChild = ele.second.attrChild;

        if(ele.second.faceIndex == -1 || ele.second.faceId == -1)
            continue; //单根加强支撑
        QVector3D ray_direction = {(float)ele.second.normnal[0],(float)ele.second.normnal[1],(float)ele.second.normnal[2]};
        //ray_direction.normalize(); //如果没有这行代码，手动绘制导出的自由女神模型会出现 mormal 数据错误的情况，需要检查
        QVector3D ray_origin = {(float)ele.second.point[0],(float)ele.second.point[1],(float)ele.second.point[2]};
        //ray_origin += 1e-4 *ray_direction;
        ray_origin = Math3DHelper::slightDirAddCacul(ray_origin,ray_origin,ray_direction,1e-4);

        size_t intersect_id;
        QVector3D intersect_pt;
        bool isHitFront;
        bool res = modelMeshPtr->collisionCheckHelpler.intersect(ray_origin, -ray_direction, intersect_id, intersect_pt,isHitFront);
        if(res)
        {
            float dis = Math3DHelper::distance(ray_origin,intersect_pt);
            if(dis< 1e-3)
            {
                int faceIndexNew = modelMeshPtr->m_faceIDToTriIndexMapS[type][intersect_id];
                supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                if(ele.second.faceIndex == faceIndexNew)
                {
                    equalCnt++;
                }
                else
                {
                    noEqualCnt++;
                }
                ele.second.faceIndex = faceIndexNew;
            }
            else
            {
                //出现挖洞的情形 ,锚点属性修改
                supoortTipIdToNewFaceIndexMap[ele.second.tipId] = -1;
                ele.second.faceIndex = -1;
                ele.second.attr = INIT_SUPPORT_TIP_ARR;
                ele.second.attrChild = INIT_SUPPORT_TIP_ARR;

                failPointOutDesVec.push_back(ray_origin);

            }

        }
        else
        {
            //执行到此处是一个bug，因为如果只是抽壳，faceindexNew 一定能有射线求交得到
            res = res;
            //出现挖洞的情形 ,锚点属性修改，  挖洞打穿了模型，导致整个射线射空了
            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = -1;
            ele.second.faceIndex = -1;
            ele.second.attr = INIT_SUPPORT_TIP_ARR;
            ele.second.attrChild = INIT_SUPPORT_TIP_ARR;

            failPointNoIntersectVec.push_back(ray_origin);
        }
    }
#ifdef NEED_MODELOUT
    QString pathTemp3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\failPointNoIntersectVec_";
    pathTemp3 += ".obj";
    MeshCommonArg::writePoints( failPointNoIntersectVec,pathTemp3.toStdString());

    QString pathTemp4 = "D:\\zyl\\modelData\\supportModelData\\outputData\\failPointOutDesVec_";
    pathTemp4 += ".obj";
    MeshCommonArg::writePoints( failPointOutDesVec,pathTemp4.toStdString());
#endif

    return true;
}
//即便引入 面片中心作为特征去挑选faceindex，但因为需要兼容老的数据，老的数据仍旧走 updateSuppotTipFaceIndex，再或者需要识别数据版本，老的数据就不兼容抽壳打孔的功能，但这样会把客户端搞得极其复杂，原理上就是需要能
//兼容好老的数据版本，做到 updateSuppotTipFaceIndex 至少要数据正常无bug，效果可以适当包容。
//如果 锥线找到的一组faceindex 中没有目标面片，那即便引入面片中心也没用，必须做到没被挖洞的区域锥线找到的faceindexVec一定存在目标面片。
bool TreeSupportModel::updateSuppotTipFaceIndex(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap)
{

   // start_timer();
    //std::map<int,int> supoortTipIdToNewFaceIndexMap;
    int equalCnt = 0;
    int noEqualCnt = 0;
    MyMesh& mesh = modelMeshPtr->m_meshMap[type];

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getChildConfig(m_modelConfigId);//拿到当前model使用的config,需要用到 最低点，最低线周围区域半径，用来从接下来找出的一组faceindex挑选合适的faceindex
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;


#ifdef NEED_MODELOUT
    std::vector<QVector3D> pointPathVec;
    for(auto& ele:idToSupportTipMap)
    {

        if(ele.second.faceIndex == -1 || ele.second.faceId == -1)
            continue; //单根加强支撑
        QVector3D ray_direction = {(float)ele.second.normnal[0],(float)ele.second.normnal[1],(float)ele.second.normnal[2]};
        QVector3D ray_origin = {(float)ele.second.point[0],(float)ele.second.point[1],(float)ele.second.point[2]};
        QVector3D ray_origin2 = ray_origin + 1.f *ray_direction;
        std::vector<QVector3D> linePointVec;
        Math3DHelper::getLinePoint(ray_origin,ray_origin2,linePointVec);
        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointPathVec) );

    }
    QString pathTemp2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\updateSuppotTipFaceIndex_";
    pathTemp2 += ".obj";
    MeshCommonArg::writePoints( pointPathVec,pathTemp2.toStdString());
#endif
    std::vector<QVector3D> failPointOutDesVec;
    std::vector<QVector3D> failPointNoIntersectVec;
    std::vector<int> newFaceIdV;
    std::vector<int> oldFaceIdV;
    std::vector<int> noHasFaceIdV;
    std::vector<int> noHasFaceNewFindFaceIdV;
    std::vector<int> noHasFaceNewFindIntersectBehindFaceIdV;
    std::vector<int> noHasFaceNewFindOppositeIntersectFaceIdV;
    int hasDesFaceIndexCnt = 0;
    int noHasDesFaceIndexCnt = 0;
    std::map<int,SupportTip> noHasFaceId_idToSupportTipMap;
    std::vector<int> supportTipIdVecTest;
    for(auto& ele:idToSupportTipMap)
    {
        //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex; //不做faceindex 的调整，先让手动绘制功能测试方便些，通过后再放开做faceindex的更新
        // continue;


        Traits::Point testP(-45.6656,   -3.60701,   43.5048);
        float disTest = Math3DHelper::distance( ele.second.point ,testP);
        if(disTest<1e-3)
        {
            disTest = disTest;
        }

        int oldFaceId = modelMeshPtr->m_triIndexToFaceIDMapS[type][ele.second.faceIndex];
        oldFaceIdV.push_back(oldFaceId);
        int atrr = ele.second.attr;
        int atrrChild = ele.second.attrChild;

        if(ele.second.faceIndex == -1 )
            continue; //单根加强支撑
        if(ele.second.faceId == -1)// 按理 faceIndex 有正常值就行
        {
            std::cout<<"zyl updateSuppotTipFaceIndex ele.second.faceId == -1" <<std::endl;
            //continue;
        }
        QVector3D tipFaceNormal = {(float)ele.second.normnal[0],(float)ele.second.normnal[1],(float)ele.second.normnal[2]};
        QVector3D zeroQ(0,0,0);
        float lenNormalTest = Math3DHelper::distance( tipFaceNormal ,zeroQ);
        if(lenNormalTest>(1.f+1e-3))
        {
            std::cout<<"zyl updateSuppotTipFaceIndex lenNormalTest>(1.f+1e-3)" <<std::endl;
            lenNormalTest = lenNormalTest;
        }
        tipFaceNormal.normalize(); //如果没有这行代码，手动绘制导出的自由女神模型会出现 mormal 数据错误的情况，需要检查
        Traits::Point verticalN(0,0,-1);
        QVector3D verticalNQ(0,0,-1);

        QVector3D supportPoint = {(float)ele.second.point[0],(float)ele.second.point[1],(float)ele.second.point[2]};
        QVector3D ray_origin = supportPoint + 1e-3 *tipFaceNormal;
        QVector3D verticalRayOrigin = supportPoint + 1e-3 *verticalNQ;

        QVector3D ray_originOpposite = supportPoint - 1e-3 *tipFaceNormal;
        std::vector<Traits::Point> roundPointVec;
        std::vector<Traits::Point> verticalRoundPointVec;
        float circleR = 1e-5; // 支撑点浮起  1e-4 的距离，再以半径 circleR = 1e-4 的锥线，这种情况锥线若相交到多个面片则支撑点必定处于 面片顶点或者两个面的交线上。因为手动添加支撑无法这么精细范围添加，自动支撑也只有采样到最低点和最低线时才有这种情况发生
        Traits::Point dirVec3d = {tipFaceNormal[0],tipFaceNormal[1],tipFaceNormal[2]};
        Math3DHelper::getRoundPointVec(ele.second.point,dirVec3d,circleR,360, roundPointVec);
        Math3DHelper::getRoundPointVec(ele.second.point,verticalN,circleR,360, verticalRoundPointVec);

        std::map<size_t,std::vector<QVector3D>> intersectResMap;
        std::map<size_t,std::vector<QVector3D>> behindFromFaceIntersectResMap;
        std::map<size_t,std::vector<QVector3D>> oppositeIntersectResMap;
        /*
        int oldFaceId_id2 = modelMeshPtr->m_triIndexToFaceIDMapS[type][ele.second.faceIndex];
        if(oldFaceId_id2 == 28271)
        {
            ele.second.faceIndex = ele.second.faceIndex;

        }
        */
        for(auto& rangeP:roundPointVec)
        {
            size_t intersect_id;
            QVector3D intersect_pt;
            bool isHitFront;
            QVector3D rangePQ = {(float)rangeP[0],(float)rangeP[1],(float)rangeP[2]};
            QVector3D ray_directionAround = rangePQ - ray_origin;
            ray_directionAround.normalize();
            bool res = modelMeshPtr->collisionCheckHelpler.intersect(ray_origin, ray_directionAround, intersect_id, intersect_pt,isHitFront);
            if(res && isHitFront) //调试自由女神模型时，发现导入的场景文件后出现支撑点所在的面片紧贴着下方有个法向朝上的面片，按理这种支撑没法生成，需要实际打印查看异常支撑的情景，但从逻辑上存在这种探测faceindex遇到锥线射中紧贴原先面片正下方的法向向上的面片
            {
                if(intersectResMap.find(intersect_id) != intersectResMap.end())
                {
                    intersectResMap[intersect_id].push_back(intersect_pt);
                }
                else
                {
                    std::vector<QVector3D> intersectVTemp;
                    intersectVTemp.push_back(intersect_pt);
                    intersectResMap[intersect_id] = intersectVTemp;
                }
            }
            else if(res && !isHitFront)
            {
                /*
                if(behindFromFaceIntersectResMap.find(intersect_id) != behindFromFaceIntersectResMap.end())
                {
                    behindFromFaceIntersectResMap[intersect_id].push_back(intersect_pt);
                }
                else
                {
                    std::vector<QVector3D> intersectVTemp;
                    intersectVTemp.push_back(intersect_pt);
                    behindFromFaceIntersectResMap[intersect_id] = intersectVTemp;
                }
                */
            }
        }
        for(auto& rangeP:verticalRoundPointVec)
        {
            size_t intersect_id;
            QVector3D intersect_pt;
            bool isHitFront;
            QVector3D rangePQ = {(float)rangeP[0],(float)rangeP[1],(float)rangeP[2]};
            QVector3D ray_directionAround = rangePQ - verticalRayOrigin;
            ray_directionAround.normalize();
            bool res = modelMeshPtr->collisionCheckHelpler.intersect(verticalRayOrigin, ray_directionAround, intersect_id, intersect_pt,isHitFront);
            if(res && isHitFront) //调试自由女神模型时，发现导入的场景文件后出现支撑点所在的面片紧贴着下方有个法向朝上的面片，按理这种支撑没法生成，需要实际打印查看异常支撑的情景，但从逻辑上存在这种探测faceindex遇到锥线射中紧贴原先面片正下方的法向向上的面片
            {
                if(intersectResMap.find(intersect_id) != intersectResMap.end())
                {
                    intersectResMap[intersect_id].push_back(intersect_pt);
                }
                else
                {
                    std::vector<QVector3D> intersectVTemp;
                    intersectVTemp.push_back(intersect_pt);
                    intersectResMap[intersect_id] = intersectVTemp;
                }
            }
            else if(res && !isHitFront)
            {
                /*
                if(behindFromFaceIntersectResMap.find(intersect_id) != behindFromFaceIntersectResMap.end())
                {
                    behindFromFaceIntersectResMap[intersect_id].push_back(intersect_pt);
                }
                else
                {
                    std::vector<QVector3D> intersectVTemp;
                    intersectVTemp.push_back(intersect_pt);
                    behindFromFaceIntersectResMap[intersect_id] = intersectVTemp;
                }
                */
            }
        }
        /*
        if((oldFaceId_id2 == 28271) && !intersectResMap.empty())
        {
            int intersectIdTemp = intersectResMap.begin()->first;
            intersectIdTemp = intersectIdTemp;
        }*/

        if(intersectResMap.empty()) //自由女神模型存在上下面片无缝重叠在一起的现象，正反面棉片堆叠
        {
            /*
            if((oldFaceId_id2 == 28271))
            {
                supportTipIdVecTest.push_back(ele.second.tipId);
            }
            */
            /*
            for(auto& rangeP:roundPointVec)
            {
                size_t intersect_id;
                QVector3D intersect_pt;
                bool isHitFront;
                QVector3D rangePQ = {(float)rangeP[0],(float)rangeP[1],(float)rangeP[2]};
                QVector3D ray_directionAround = rangePQ - ray_originOpposite;
                ray_directionAround.normalize();
                bool res = modelMeshPtr->collisionCheckHelpler.intersect(ray_originOpposite, ray_directionAround, intersect_id, intersect_pt,isHitFront);
                if(res && !isHitFront) //到支撑点所在面片的背面去照射求交
                {
                    if(oppositeIntersectResMap.find(intersect_id) != oppositeIntersectResMap.end())
                    {
                        //intersectResMap[intersect_id].push_back(intersect_pt);
                        oppositeIntersectResMap[intersect_id].push_back(intersect_pt);
                    }
                    else
                    {
                        std::vector<QVector3D> intersectVTemp;
                        intersectVTemp.push_back(intersect_pt);
                        //intersectResMap[intersect_id] = intersectVTemp;
                        oppositeIntersectResMap[intersect_id] = intersectVTemp;
                    }

                }
                else if(res && isHitFront)
                {

                }
            }
            */
        }
        for(auto& intersectEle:intersectResMap) //求交 信息进行排序，距离模型表面支撑点越近的排前面
        {
            std::sort(intersectEle.second.begin(),intersectEle.second.end(),[&](QVector3D p1,QVector3D p2){
                return Math3DHelper::distance(p1,supportPoint) < Math3DHelper::distance(p2,supportPoint);
            });
        }
        // 测试锥线找到的faceindexV 中一定存在 目标面片
        /*
        int oldFaceId_id = modelMeshPtr->m_triIndexToFaceIDMapS[type][ele.second.faceIndex];
        if(intersectResMap.find(oldFaceId_id) != intersectResMap.end())//搜索到的面片集合中存在 原先老的那个面片，这段测试前提是不做抽壳打孔，保持原样的模型输入
        {
            oldFaceId_id = oldFaceId_id;
            hasDesFaceIndexCnt++;
        }
        else // intersectResMap 没有找到原先面片id，有这几个原因： 1.intersectResMap为空（这个原因可能是两个面片上下堆叠），2.最低点搜寻中因为限定了只搜寻法向朝下的面片，老的面片是法向向上的， 3.最低点的加强点刚好在两个面的公共边上，而原先老的面片法向向上
        {
            Traits::Point oldFaceNormal =  mesh.calc_face_normal(OpenMesh::FaceHandle(oldFaceId_id));
            oldFaceId_id = oldFaceId_id;
            noHasDesFaceIndexCnt++;

            if(atrr==LOWEST_FACE_POINT)
            {
                noHasFaceIdV.push_back(oldFaceId_id);
                noHasFaceId_idToSupportTipMap[ele.first] = ele.second;
                for(auto& intersectEle:intersectResMap)
                {
                    noHasFaceNewFindFaceIdV.push_back(intersectEle.first);
                }
                for(auto& intersectEle:behindFromFaceIntersectResMap)
                {
                    noHasFaceNewFindIntersectBehindFaceIdV.push_back(intersectEle.first);
                }
                for(auto& intersectEle:oppositeIntersectResMap)
                {
                    noHasFaceNewFindOppositeIntersectFaceIdV.push_back(intersectEle.first);
                }

            }

        }*/


        if(intersectResMap.size()==1) //只相交到一个面片
        {

            float disTemp = Math3DHelper::distance(intersectResMap.begin()->second[0],supportPoint);

            if(disTemp < 1e-3) //锥线全部交到一个面片上，且距离中心点最近的交点的距离  足够近
            {
                int intersectResId = intersectResMap.begin()->first;
                int faceIndexNew = modelMeshPtr->m_faceIDToTriIndexMapS[type][intersectResMap.begin()->first];
                /*
                if(faceIndexNew != ele.second.faceIndex) //存在最低点，最低线上的支撑点进行faceindex挑选时可能挑选到的和原先的不一致，但这种不一致也需要前后faceindex关于支撑点相邻，另外支撑区域中边缘三角面片边上 的支撑点进行faceindex更新时也可能出现多个射中的面片，但有效的法向向下的面片就只有一个
                    faceIndexNew = faceIndexNew;
                if(intersectResMap.begin()->first== -1)
                    faceIndexNew = faceIndexNew;
                */
                //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                ele.second.faceIndex = faceIndexNew; //使用原先的faceindex
                newFaceIdV.push_back(intersectResMap.begin()->first);
            }
            else //
            {
                //出现挖洞的情形 ,锚点属性修改
                supoortTipIdToNewFaceIndexMap[ele.second.tipId] = -1;
                ele.second.faceIndex = -1;
                ele.second.attr = HOLLOW_REMAIN_SUPPORT_TIP;
                ele.second.attrChild = HOLLOW_REMAIN_SUPPORT_TIP;

                failPointOutDesVec.push_back(ray_origin);
            }
        }
        else if(intersectResMap.size()==0) //锥线交到 0 个面片上，悬空支撑，比如做过 挖洞，  或者有上下面片重合叠放，上面的是原先支撑点输入的面片，下面是射线求交的面片，即便射线求交跌倒到 原先面片的上方也一样射线交不到老的面片，这是调试发现的
        {
            //出现挖洞的情形 ,锚点属性修改
            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = -1;
            ele.second.faceIndex = -1;
            ele.second.attr = HOLLOW_REMAIN_SUPPORT_TIP;
            ele.second.attrChild = HOLLOW_REMAIN_SUPPORT_TIP;

            failPointOutDesVec.push_back(ray_origin);
        }
        else //锥线交到 多个 个面片上，
        {
            std::vector<size_t> validFaceIdV;
            std::vector<size_t> intersectResFaceIdV;
            for(auto& intersectEle:intersectResMap)
            {
                intersectResFaceIdV.push_back(intersectEle.first);
                float disToCenterTemp = Math3DHelper::distance(intersectEle.second[0],supportPoint); //相交到的面片上的一系列点中， 距离 支撑点最近的距离
                if(disToCenterTemp < 1e-3)
                {
                    int faceIdTemp = intersectEle.first;
                    Traits::Point fnTemp = mesh.calc_face_normal(mesh.face_handle(faceIdTemp));
                    //if(fnTemp[2] < 0 ) //面片朝下，但有的手动支撑可以对稍微朝上的法向的面片添加支撑，需要考虑这个细节？？？
                    if(fnTemp[2] < 1e-2 )
                    {
                        validFaceIdV.push_back(intersectEle.first);
                    }

                }
            }
            if(validFaceIdV.size()==1)
            {
                int faceIndexNew = modelMeshPtr->m_faceIDToTriIndexMapS[type][intersectResMap.begin()->first];
                /*
                if(faceIndexNew != ele.second.faceIndex)
                    faceIndexNew = faceIndexNew;
                if(intersectResMap.begin()->first== -1)
                    faceIndexNew = faceIndexNew;
                */
                //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                ele.second.faceIndex = faceIndexNew;
                newFaceIdV.push_back(intersectResMap.begin()->first);
            }
            else if(validFaceIdV.size()==0)
            {
                //执行到此处是一个bug，因为如果只是抽壳，faceindexNew 一定能有射线求交得到
                //出现挖洞的情形 ,锚点属性修改，  挖洞打穿了模型，导致整个射线射空了
                supoortTipIdToNewFaceIndexMap[ele.second.tipId] = -1;
                ele.second.faceIndex = -1;
                ele.second.attr = HOLLOW_REMAIN_SUPPORT_TIP;
                ele.second.attrChild = HOLLOW_REMAIN_SUPPORT_TIP;
                failPointNoIntersectVec.push_back(ray_origin);
            }
            else //多个有效的面片，从中挑选一个合理的面片，根据支撑属性，如果支撑点是顶点，还需要判断三角面片中是否包含该顶点？？？需要吗？？
            {
                bool isFindFaceIndexSuc = false;
                int findFaceIdRes = -1;
                for(auto& validFaceIdTemp:validFaceIdV)
                {
                    //m_supportAndLowestFaceVV 如果判断点落在m_supportAndLowestFaceVV范围内，支撑点因为不能进一步判断落在悬垂区域或者最低面区域，会导致悬垂与最低面交界处出现误判，原先的最低点误使用悬垂面上的faceindex, 但又因为悬垂区域，最低面区域存在最小面积过滤的情况，这会导致落在支撑区域的最低面点可能无法锁定最低面区域的faceindex
                    if(ele.second.attr == SUPPORT_FACE_POINT) //if(tipTemp.attr == SUPPORT_FACE_POINT) 这是最低面和悬垂面归并前的
                    {
                        for(auto itr=m_supportFaceVV.begin();itr!=m_supportFaceVV.end();itr++)
                        {
                            if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(validFaceIdTemp) ) != itr->end())
                            {
                                isFindFaceIndexSuc = true;
                                findFaceIdRes = validFaceIdTemp;
                                break;
                            }
                            else//没能绑定到支撑区域的支撑点则记录映射信息，后续该支撑点不纳入排斥作用。
                            {

                            }
                        }

                    }
                    else if( ele.second.attr ==  LOWEST_FACE_POINT) //if(tipTemp.attr == SUPPORT_FACE_POINT) 这是最低面和悬垂面归并前的
                    {
                        for(auto itr=m_supportLowestFaceVV.begin();itr!=m_supportLowestFaceVV.end();itr++)
                        {
                            if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(validFaceIdTemp) ) != itr->end())
                            {
                                isFindFaceIndexSuc = true;
                                findFaceIdRes = validFaceIdTemp;
                                break;
                            }
                            else//没能绑定到支撑区域的支撑点则记录映射信息，后续该支撑点不纳入排斥作用。
                            {

                            }
                        }

                    }
                    else if(ele.second.attr == LOWEST_VERT_POINT)
                    {
                        OpenMesh::VertexHandle vertFind;
                        bool isFind = false;
                        for(auto itr=m_supportVertV.begin();itr!=m_supportVertV.end();itr++)
                        {
                            OpenMesh::VertexHandle vertTemp = *itr;
                            Traits::Point p = mesh.point(vertTemp);
                            float dis = Math3DHelper::distance(p,ele.second.point);
                            if(dis < 1e-5)
                            {
                                vertFind = vertTemp;
                                isFind = true;
                                break;

                            }
                        }
                        if(isFind)
                        {
                            isFindFaceIndexSuc = true;
                            findFaceIdRes = validFaceIdTemp; //有可能这个面片法向会朝上方，注意？？？
                        }
                        else
                        {

                        }
                    }
                    else if(ele.second.attr == LOWEST_VERT_AROUND_POINT)
                    {
                        OpenMesh::VertexHandle vertFind;
                        bool isFind = false;
                        for(auto itr=m_lowestVertToRangeFaceMap.begin();itr!=m_lowestVertToRangeFaceMap.end();itr++)
                        {
                            OpenMesh::VertexHandle vertTemp = itr->first;
                            Traits::Point p = mesh.point(vertTemp);
                            float dis = Math3DHelper::distance(p,ele.second.point);
                            if(dis < reinforceBallR)
                            {
                                std::set<OpenMesh::FaceHandle>& faceArea = itr->second;
                                if(faceArea.find(OpenMesh::FaceHandle(validFaceIdTemp)) != faceArea.end())
                                {
                                    vertFind = itr->first;
                                    isFind = true;
                                    break;
                                }
                            }

                        }
                        if(isFind)
                        {
                            isFindFaceIndexSuc = true;
                            findFaceIdRes = validFaceIdTemp;
                        }
                        else
                        {
                        }
                    }
                    else if(ele.second.attr == LOWEST_LINE_POINT) //最低线性质的点，通过faceid 找到所在的边，再通过这个边去索引m_supportEdgeVV
                    {
                        OpenMesh::FaceHandle face = mesh.face_handle(validFaceIdTemp);
                        OpenMesh::HalfedgeHandle hfFind;
                        bool isFindEdg = false;
                        for(const auto& hfe:mesh.fh_range(face))
                        {
                            OpenMesh::VertexHandle vertFrom = mesh.from_vertex_handle(hfe);
                            OpenMesh::VertexHandle vertTo = mesh.to_vertex_handle(hfe);
                            Traits::Point fromP = mesh.point(vertFrom);
                            Traits::Point toP = mesh.point(vertTo);
                            Traits::Point dir1 = fromP - ele.second.point;
                            Traits::Point dir2 = toP - ele.second.point;
                            dir1.normalize();
                            dir2.normalize();
                            float dotValue = Math3DHelper::dotProduct(dir1,dir2);
                            if(std::abs(dotValue-(-1)) < 1e-5) //支撑点落在最低边上
                            {
                                hfFind = hfe;
                                isFindEdg = true;
                                break;
                            }
                        }
                        if(isFindEdg) //找到了支撑点所落在的边
                        {
                            OpenMesh::VertexHandle vertFind;
                            bool isFind = false;
                            int lowestLineGroupIndexFind = -1;
                            int lowestLineGroupIndex = -1;
                            for( auto itr=m_supportEdgeVV.begin();itr!=m_supportEdgeVV.end();itr++)
                            {
                                lowestLineGroupIndex++;
                                bool isBreak2 = false;
                                const std::set<std::vector<OpenMesh::HalfedgeHandle>>& hfVS = *itr;
                                for( auto& hfVEle: hfVS)
                                {
                                    bool isBreak1 = false;
                                    for(auto& hf:hfVEle) //通过上述找到的最低边去计算对应的索引
                                    {
                                        if(hf==hfFind)
                                        {
                                            lowestLineGroupIndexFind = lowestLineGroupIndex;
                                            isBreak1 = true;
                                            isFind = true;
                                        }
                                    }
                                    if(isBreak1)
                                    {
                                        isBreak2 = true;
                                        break;
                                    }
                                }
                                if(isBreak2)
                                {
                                    break;
                                }
                            }
                            if(isFind)
                            {
                                isFindFaceIndexSuc = true;
                                findFaceIdRes = validFaceIdTemp;
                            }
                            else
                            {

                            }
                        }

                    }
                    else if(ele.second.attr == LOWEST_LINE_AROUND_POINT) //最低线周围点，通过tip的faceid 去搜索 m_lowestLinesToRangeFaceMap
                    {
                        bool isFind = false;
                        int lowestLineGroupIndex = -1;
                        for( auto& eleTemp:m_lowestLinesToRangeFaceMap)
                        {
                            std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& faceVV = eleTemp.second;
                            bool isBreak1 = false;
                            for(auto& faceVVEle:faceVV)
                            {
                                const std::set<OpenMesh::FaceHandle>& faceS = faceVVEle.second;
                                if(faceS.find(OpenMesh::FaceHandle(validFaceIdTemp)) != faceS.end() )
                                {
                                    OpenMesh::HalfedgeHandle hf = faceVVEle.first;
                                    OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                                    OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                                    Traits::Point fromP = mesh.point(vFrom);
                                    Traits::Point toP = mesh.point(vTo);
                                    Traits::Point hfDir = toP - fromP;
                                    hfDir.normalize();
                                    Traits::Point pCross;
                                    Traits::Point fnTemp;
                                    Math3DHelper::getVerticalPoint(fromP,toP, ele.second.point, pCross);
                                    if(Math3DHelper::distance(ele.second.point,pCross) < reinforceBallR)
                                    {
                                        if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                                        {
                                            lowestLineGroupIndex = ele.first;
                                            isBreak1 = true;
                                            isFind = true;
                                            break;
                                        }
                                    }

                                }
                            }
                            if(isBreak1)
                            {
                                break;
                            }
                        }
                        if(isFind)
                        {
                            isFindFaceIndexSuc = true;
                            findFaceIdRes = validFaceIdTemp;
                        }
                        else
                        {

                        }

                    }

                    if(isFindFaceIndexSuc)
                    {
                        break;
                    }
                }


                if(isFindFaceIndexSuc)
                {
                    int faceIndexNew = modelMeshPtr->m_faceIDToTriIndexMapS[type][findFaceIdRes];
                    newFaceIdV.push_back(findFaceIdRes);
                    if(faceIndexNew != ele.second.faceIndex)
                    {
                        /*
                        if(ele.second.attr == SUPPORT_FACE_POINT)
                        {
                            //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                            ele.second.faceIndex = faceIndexNew;
                        }
                        else if(ele.second.attr == LOWEST_FACE_POINT)
                        {
                            //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                            ele.second.faceIndex = faceIndexNew;
                        }
                        else if(ele.second.attr == LOWEST_VERT_POINT)
                        {
                            //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                            ele.second.faceIndex = faceIndexNew;
                        }
                        else if(ele.second.attr == LOWEST_VERT_AROUND_POINT)
                        {
                            //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                            ele.second.faceIndex = faceIndexNew;
                        }
                        else if(ele.second.attr == LOWEST_LINE_POINT)
                        {
                            //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                            ele.second.faceIndex = faceIndexNew;
                        }
                        else if(ele.second.attr == LOWEST_LINE_AROUND_POINT)
                        {
                            //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                            supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                            ele.second.faceIndex = faceIndexNew;
                        }
                        */
                        supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                        ele.second.faceIndex = faceIndexNew;

                    }
                    else
                    {
                        supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                        ele.second.faceIndex = faceIndexNew;
                    }

                    //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = ele.second.faceIndex;
                    //supoortTipIdToNewFaceIndexMap[ele.second.tipId] = faceIndexNew;
                    //ele.second.faceIndex = faceIndexNew;
                }
                else
                {
                    supoortTipIdToNewFaceIndexMap[ele.second.tipId] = -1;
                    ele.second.faceIndex = -1;
                    ele.second.attr = FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP;
                    ele.second.attrChild = FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP;
                }

            }
        }
    }
    //end_timer("zyl updateSuppotTipFaceIndex time==");

#ifdef NEED_MODELOUT
    QString pathTemp3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\failPointNoIntersectVec_";
    pathTemp3 += ".obj";
    MeshCommonArg::writePoints( failPointNoIntersectVec,pathTemp3.toStdString());

    QString pathTemp4 = "D:\\zyl\\modelData\\supportModelData\\outputData\\failPointOutDesVec_";
    pathTemp4 += ".obj";
    MeshCommonArg::writePoints( failPointOutDesVec,pathTemp4.toStdString());
#endif
    #ifdef NEED_MODELOUT
    std::vector<OpenMesh::FaceHandle> faceTempV;
    for(auto& faceIdTemp: newFaceIdV)
    {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(faceIdTemp);
        if(faceTemp.is_valid())
        {
            faceTempV.push_back(faceTemp);
        }
        else
        {
            faceTemp = faceTemp;
        }

    }
    MeshCommonArg::writeOutFaceSet(mesh,faceTempV,"D:\\zyl\\modelData\\supportModelData\\outputData\\updateSupportTipFaceId.obj");
    std::vector<OpenMesh::FaceHandle> oldfaceTempV;
    for(auto& faceIdTemp: oldFaceIdV)
    {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(faceIdTemp);
        if(faceTemp.is_valid())
        {
            oldfaceTempV.push_back(faceTemp);
        }
        else
        {
            faceTemp = faceTemp;
        }

    }
    MeshCommonArg::writeOutFaceSet(mesh,oldfaceTempV,"D:\\zyl\\modelData\\supportModelData\\outputData\\oldSupportTipFaceId.obj");

    std::vector<OpenMesh::FaceHandle> noHasFaceIdVTempV;
    for(auto& faceIdTemp: noHasFaceIdV) // 15个元素，但只有 4个面片，一个面片多个支撑点
    {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(faceIdTemp);
        if(faceTemp.is_valid())
        {
            noHasFaceIdVTempV.push_back(faceTemp);
            std::vector<OpenMesh::FaceHandle> OneNoHasFaceIdVTempV;
            OneNoHasFaceIdVTempV.push_back(faceTemp);
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\OneNoHasFaceIdVTempV_";
            pathTemp+= QString::number(faceIdTemp) +".obj";
            MeshCommonArg::writeOutFaceSet(mesh,OneNoHasFaceIdVTempV,pathTemp.toStdString());

        }
        else
        {
            faceTemp = faceTemp;
        }

    }
    MeshCommonArg::writeOutFaceSet(mesh,noHasFaceIdVTempV,"D:\\zyl\\modelData\\supportModelData\\outputData\\noHasFaceIdV.obj");



    std::vector<OpenMesh::FaceHandle> noHasFaceNewFindFaceIdVTempV;
    for(auto& faceIdTemp: noHasFaceNewFindFaceIdV) // 15个元素，但只有 4个面片，一个面片多个支撑点
    {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(faceIdTemp);
        if(faceTemp.is_valid())
        {
            noHasFaceNewFindFaceIdVTempV.push_back(faceTemp);
        }
        else
        {
            faceTemp = faceTemp;
        }

    }
    MeshCommonArg::writeOutFaceSet(mesh,noHasFaceNewFindFaceIdVTempV,"D:\\zyl\\modelData\\supportModelData\\outputData\\noHasFaceNewFindFaceIdVTempV.obj");

    std::vector<OpenMesh::FaceHandle> noHasFaceNewFindIntersectBehindFaceIdVTempV;
    for(auto& faceIdTemp: noHasFaceNewFindIntersectBehindFaceIdV) // 15个元素，但只有 4个面片，一个面片多个支撑点
    {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(faceIdTemp);
        if(faceTemp.is_valid())
        {
            noHasFaceNewFindIntersectBehindFaceIdVTempV.push_back(faceTemp);
        }
        else
        {
            faceTemp = faceTemp;
        }

    }
    MeshCommonArg::writeOutFaceSet(mesh,noHasFaceNewFindIntersectBehindFaceIdVTempV,"D:\\zyl\\modelData\\supportModelData\\outputData\\noHasFaceNewFindIntersectBehindFaceIdVTempV.obj");

    std::vector<OpenMesh::FaceHandle> noHasFaceNewFindOppositeIntersectFaceIdVTempV;
    for(auto& faceIdTemp: noHasFaceNewFindOppositeIntersectFaceIdV)
    {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(faceIdTemp);
        if(faceTemp.is_valid())
        {
            noHasFaceNewFindOppositeIntersectFaceIdVTempV.push_back(faceTemp);
        }
        else
        {
            faceTemp = faceTemp;
        }

    }
    MeshCommonArg::writeOutFaceSet(mesh,noHasFaceNewFindOppositeIntersectFaceIdVTempV,"D:\\zyl\\modelData\\supportModelData\\outputData\\noHasFaceNewFindOppositeIntersectFaceIdV.obj");
     #endif

#ifdef NEED_MODELOUT
    std::vector<QVector3D> noHasFaceId_pointPathVec;
    for(auto& ele:noHasFaceId_idToSupportTipMap)
    {

        if(ele.second.faceIndex == -1 || ele.second.faceId == -1)
            continue; //单根加强支撑
        QVector3D ray_direction = {(float)ele.second.normnal[0],(float)ele.second.normnal[1],(float)ele.second.normnal[2]};
        QVector3D ray_origin = {(float)ele.second.point[0],(float)ele.second.point[1],(float)ele.second.point[2]};
        QVector3D ray_origin2 = ray_origin + 1.f *ray_direction;
        std::vector<QVector3D> linePointVec;
        Math3DHelper::getLinePoint(ray_origin,ray_origin2,linePointVec);
        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(noHasFaceId_pointPathVec) );

    }
    QString noHasFaceId_pointPathVec_pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\noHasFaceId_pointPathVec";
    noHasFaceId_pointPathVec_pathTemp += ".obj";
    MeshCommonArg::writePoints( noHasFaceId_pointPathVec,noHasFaceId_pointPathVec_pathTemp.toStdString());
#endif

    return true;
}

//除了最低点 没有使用到 faceid，另外加强支撑的锚点也用不到faceid ,但为了统一，最低点支撑点信息中也附带上 faceId,相应的 需要faceindex
// 把锚点信息idToSupportTipMap 绑定到当前模型特征信息上  ，比如导入的场景文件中的锚点信息绑定到构造的新mesh的特征上
//导入的场景文件中，支撑匹配的是抽壳前的模型，导入后先对模型抽壳，再进入支撑模块内部，这时需要根据支撑锚点属性重新找到并绑定抽壳后的模型的特征数据上。
bool TreeSupportModel::updateSupportTipDesc(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap)
{
     MyMesh& mesh = modelMeshPtr->m_meshMap[type];
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig(); //有待考虑，用的是什么时候的config,撤销时这种锚点信息还原按理要用当时的config才能准确的还原锚点描述信息？？？
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    int indexCnt = 0;
    m_supportTipDescV.clear();
    std::vector<OpenMesh::FaceHandle> failBindLowestVertAroundFaceV;
    std::vector<OpenMesh::FaceHandle> failBindLowestLineAroundFaceV;
    std::vector<OpenMesh::FaceHandle> failBindLowestVertFaceV;
    std::vector<OpenMesh::FaceHandle> failBindLowestLineFaceV;
    std::vector<OpenMesh::FaceHandle> failBindLowestFaceV;
    std::vector<OpenMesh::FaceHandle> failBindSupportFaceV;
    for(auto& ele:idToSupportTipMap) //并不能保证每个tip 都能成功绑定到 空间关系上，哪怕这是个正常的黏连在模型表面的支撑，所以需要注意这个逻辑，后期可以不断完善这种空间绑定
    {
        indexCnt++;
        SupportTip& tipTemp = ele.second;
        SupportTipWithRelation relationTemp;
        bool isBindToSpaceRelationSuc = true;
        if(tipTemp.faceIndex <0) //加强支撑的tip是否会到此处？  绑定空间关系失败，挖空位置的支撑点会走到此处
        {
            if(tipTemp.attr == HOLLOW_REMAIN_SUPPORT_TIP )
            {

            }
            else if(tipTemp.attr == FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP)
            {
                //考虑需要保留到空间关系中去用于互斥
            }
            else if(tipTemp.attr == REINFORCE_SINGLE_TREE_SUPPORTTIP) //这种可以认为就是加强支撑
            {

            }
            continue;
        }
        if(tipTemp.faceIndex >=0 ) //更新 idToSupportTipMap 中的faceid， 为-1 时是加强支撑的支撑点
        {
            tipTemp.faceId = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
        }
        if(tipTemp.faceIndex >=0 ) //手动支撑中会有属性值更新绑定到空间关系的过程
        {
            calSupportTipAtrr(mesh,tipTemp.faceId,tipTemp); // calSupportTipAtrr 只处理手动支撑点的属性计算
        }
        if(tipTemp.attr == SUPPORT_FACE_POINT)
        {
            bool isFind = false;
            int cntTemp = 0;
            for(auto itr=m_supportFaceVV.begin();itr!=m_supportFaceVV.end();itr++)
            {
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tempFaceID) ) != itr->end())
                {
                    relationTemp.supportAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                    isFind = true;
                    cntTemp++;
                    break;
                }
                else//没能绑定到支撑区域的支撑点则记录映射信息，后续该支撑点不纳入排斥作用。
                {

                }
            }
            if(cntTemp>1)
                cntTemp = cntTemp;
            if(!isFind)
            {
                //没找到的情况需要处理，不在悬垂面上。需要考虑落在倾斜角很大的朝下的面片上，或者统一归为一类支撑点
                isBindToSpaceRelationSuc = false;
            }
        }
        else if(tipTemp.attr == LOWEST_VERT_POINT) //因为支持非流行模型数据导入，导致可能两个重叠的最低点出现，因为非流行结构被拆分成两个最低点，评估这种情况产生的风险？？？
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            int cntTemp = 0;
            for(auto itr=m_supportVertV.begin();itr!=m_supportVertV.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = *itr;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < 1e-5)
                {
                    vertFind = vertTemp;
                    isFind = true;
                    cntTemp++;
                    break;

                }
            }
            if(cntTemp>1)
                cntTemp = cntTemp;
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                m_supportTipDescV.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                isBindToSpaceRelationSuc = false;
                failBindLowestVertFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));

                float minDis = 10000.f;
                int indexMIn = -1;
                for(auto itr=m_supportVertV.begin();itr!=m_supportVertV.end();itr++)
                {
                    OpenMesh::VertexHandle vertTemp = *itr;
                    Traits::Point p = mesh.point(vertTemp);
                    float dis = Math3DHelper::distance(p,tipTemp.point);
                    if(dis<minDis)
                    {
                        minDis = dis;
                    }
                }
                indexMIn++;
            }
        }
        else if(tipTemp.attr ==  LOWEST_FACE_POINT) //归并后不会再走这套逻辑，但是可以保留用于后续对比效果
        {
            bool isFind = false;
            int cntTemp = 0;
            for(auto itr=m_supportLowestFaceVV.begin();itr!=m_supportLowestFaceVV.end();itr++)
            {
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tempFaceID)) != itr->end())
                {
                    relationTemp.lowestFaceAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                    isFind = true;
                    cntTemp++;
                    break;
                }
                else
                {

                }
            }
            if(cntTemp>1)
                cntTemp = cntTemp;
            if(!isFind)
            {
                isBindToSpaceRelationSuc = false;
            }
        }
        else if(tipTemp.attr == LOWEST_VERT_AROUND_POINT) //调试发现 cape模型场景文件导入后追加支撑，有很多支撑点匹配到很多符合要求的最低点区域，那么到底应该归类哪个最低点？？即便导出它对应的最低点坐标，也可以因为挖洞挖去所属的最低点，如何解决这个问题，该问题直接导致导入场景文件的追加支撑会出现新增支撑。
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            int cntTemp = 0;
            for(auto itr=m_lowestVertToRangeFaceMap.begin();itr!=m_lowestVertToRangeFaceMap.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = itr->first;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < reinforceBallR)
                {
                    std::set<OpenMesh::FaceHandle>& faceArea = itr->second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceArea.find(OpenMesh::FaceHandle(tempFaceID)) != faceArea.end())
                    {
                        vertFind = itr->first;
                        isFind = true;
                        cntTemp++;
                        break;
                    }
                }

            }
            if(cntTemp>1)
                cntTemp = cntTemp;
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                m_supportTipDescV.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                isBindToSpaceRelationSuc = false;
                failBindLowestVertAroundFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));
            }
        }
        else if(tipTemp.attr == LOWEST_LINE_POINT) //最低线性质的点，通过faceid 找到所在的边，再通过这个边去索引m_supportEdgeVV
        {
            int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
            OpenMesh::FaceHandle face = mesh.face_handle(tempFaceID);
            OpenMesh::HalfedgeHandle hfFind;
            bool isFindEdg = false;
            for(const auto& hfe:mesh.fh_range(face))
            {
                OpenMesh::VertexHandle vertFrom = mesh.from_vertex_handle(hfe);
                OpenMesh::VertexHandle vertTo = mesh.to_vertex_handle(hfe);
                Traits::Point fromP = mesh.point(vertFrom);
                Traits::Point toP = mesh.point(vertTo);
                Traits::Point dir1 = fromP - tipTemp.point;
                Traits::Point dir2 = toP - tipTemp.point;
                dir1.normalize();
                dir2.normalize();
                float dotValue = Math3DHelper::dotProduct(dir1,dir2);
                if(std::abs(dotValue-(-1)) < 1e-5) //支撑点落在最低边上
                {
                    hfFind = hfe;
                    isFindEdg = true;
                    break;
                }
            }
            if(isFindEdg)
            {
                OpenMesh::VertexHandle vertFind;
                bool isFind = false;
                int lowestLineGroupIndexFind = -1;
                int lowestLineGroupIndex = -1;
                int cntTemp = 0;
                for( auto itr=m_supportEdgeVV.begin();itr!=m_supportEdgeVV.end();itr++)
                {
                    lowestLineGroupIndex++;
                    bool isBreak2 = false;
                    const std::set<std::vector<OpenMesh::HalfedgeHandle>>& hfVS = *itr;
                    for( auto& hfVEle: hfVS)
                    {
                        bool isBreak1 = false;
                        for(auto& hf:hfVEle) //通过上述找到的最低边去计算对应的索引
                        {
                            if(hf==hfFind)
                            {
                                lowestLineGroupIndexFind = lowestLineGroupIndex;
                                isBreak1 = true;
                                isFind = true;
                            }
                        }
                        if(isBreak1)
                        {
                            isBreak2 = true;
                            break;
                        }
                    }
                    if(isBreak2)
                    {
                        cntTemp++;
                        break;
                    }
                }
                if(cntTemp>1)
                    cntTemp = cntTemp;
                if(isFind)
                {
                    relationTemp.lowestLineGroupIndex = lowestLineGroupIndexFind;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                }
                else
                {
                    isBindToSpaceRelationSuc = false;
                }
            }

        }
        else if(tipTemp.attr == LOWEST_LINE_AROUND_POINT) //最低线周围点，通过tip的faceid 去搜索 m_lowestLinesToRangeFaceMap
        {
            bool isFind = false;
            int lowestLineGroupIndex = -1;
            int cntTemp = 0;
            for( auto& ele:m_lowestLinesToRangeFaceMap)
            {
                std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& faceVV = ele.second;
                bool isBreak1 = false;
                for(auto& faceVVEle:faceVV)
                {
                    const std::set<OpenMesh::FaceHandle>& faceS = faceVVEle.second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceS.find(OpenMesh::FaceHandle(tempFaceID)) != faceS.end() )
                    {
                        OpenMesh::HalfedgeHandle hf = faceVVEle.first;
                        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                        Traits::Point fromP = mesh.point(vFrom);
                        Traits::Point toP = mesh.point(vTo);
                        Traits::Point hfDir = toP - fromP;
                        hfDir.normalize();
                        Traits::Point pCross;
                        Traits::Point fnTemp;
                        Math3DHelper::getVerticalPoint(fromP,toP, tipTemp.point, pCross);
                        if(Math3DHelper::distance(tipTemp.point,pCross) < reinforceBallR)
                        {
                            if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                            {
                                lowestLineGroupIndex = ele.first;
                                isBreak1 = true;
                                isFind = true;
                                break;
                            }
                        }

                    }
                }
                if(isBreak1)
                {
                    cntTemp++;
                    break;
                }
            }
            if(cntTemp>1)
                cntTemp = cntTemp;
            if(isFind)
            {
                relationTemp.lowestLineGroupIndex = lowestLineGroupIndex;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                m_supportTipDescV.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                isBindToSpaceRelationSuc = false;
                failBindLowestLineAroundFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));

            }

        }
        else // INIT_SUPPORT_TIP_ARR 手动编辑生成支撑的支撑点暂时没有绑定到空间关系中，后面需要改进。
        {
            indexCnt = indexCnt;
        }

        if(!isBindToSpaceRelationSuc) //导入场景文件时，如果支撑点绑定到空间关系失败，则修改锚点中的属性值
        { // 划线支撑时，得到的支撑绑定到模型的空间关系中时，如果划线在极小面积区域，则也会执行到此处，把它当做一根绑定空间关系失败的支撑对待，不会参与支撑互斥。
            indexCnt = indexCnt;

            // 导入带支撑的场景文件，执行到此处时还没有计算 最低点，最低线周围的面片，导致无法绑定上去，这个问题有待解决？？？
            tipTemp.faceIndex = -1;
            tipTemp.faceId = -1;
            tipTemp.attr = FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP;
            tipTemp.attrChild = FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP;
            //supoortTipIdToNewFaceIndexMap 抽壳打孔后再次进入支撑，锚点需要更新faceindex,对于关联到空间关系失败的锚点考虑将 faceindex，faceid 设为 -1
            if(supoortTipIdToNewFaceIndexMap.find(tipTemp.tipId) != supoortTipIdToNewFaceIndexMap.end())
                supoortTipIdToNewFaceIndexMap[tipTemp.tipId] = -1;

           // int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
           // failBindFaceV.push_back(mesh.face_handle(tempFaceID));
        }
    }

    #ifdef NEED_MODELOUT
    MeshCommonArg::writeOutFaceSet(mesh,failBindLowestLineAroundFaceV,"D:\\zyl\\modelData\\supportModelData\\outputData\\failBindLowestLineAroundFaceV.obj");
    MeshCommonArg::writeOutFaceSet(mesh,failBindLowestVertAroundFaceV,"D:\\zyl\\modelData\\supportModelData\\outputData\\failBindLowestVertAroundFaceV.obj");
    MeshCommonArg::writeOutFaceSet(mesh,failBindLowestVertFaceV,"D:\\zyl\\modelData\\supportModelData\\outputData\\failBindLowestVertFaceV.obj");
     #endif
    return true;
}

//悬垂区域和最低区域归并后的写法,这个函数不需要使用，因为锚点绑定到空间关系的过程对于悬垂点和最低面点仍旧是绑定到 悬垂区域和最低面区域，而不会绑定到合并后的支撑区域，合并的支撑区域只是用来合并采样，采样后的点仍旧继续绑定到分开的悬垂区域和最低面区域
//这个函数不需要使用
bool TreeSupportModel::updateSupportTipDescMerge(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap)
{
    MyMesh& mesh = modelMeshPtr->m_meshMap[type];
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig(); //有待考虑，用的是什么时候的config,撤销时这种锚点信息还原按理要用当时的config才能准确的还原锚点描述信息？？？
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    int indexCnt = 0;
    m_supportTipDescV.clear();
    std::vector<OpenMesh::FaceHandle> failBindLowestVertAroundFaceV;
    std::vector<OpenMesh::FaceHandle> failBindLowestLineAroundFaceV;
    std::vector<OpenMesh::FaceHandle> failBindLowestVertFaceV;
    std::vector<OpenMesh::FaceHandle> failBindLowestLineFaceV;
    std::vector<OpenMesh::FaceHandle> failBindSupportAndLowestFaceV;
    bool isBindToSpaceRelationSuc = true;
    for(auto& ele:idToSupportTipMap) //并不能保证每个tip 都能成功绑定到 空间关系上，哪怕这是个正常的黏连在模型表面的支撑，所以需要注意这个逻辑，后期可以不断完善这种空间绑定
    {
        indexCnt++;
        SupportTip& tipTemp = ele.second;
        SupportTipWithRelation relationTemp;
        if(tipTemp.faceIndex >=0 ) //更新 idToSupportTipMap 中的faceid， 为-1 时是加强支撑的支撑点
        {
            tipTemp.faceId = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
        }
        if(tipTemp.faceIndex >=0 ) //手动支撑中会有属性值更新绑定到空间关系的过程
        {
            calSupportTipAtrrMerge(mesh,tipTemp.faceId,tipTemp);
        }
        if(tipTemp.attr == SUPPORT_FACE_POINT || tipTemp.attr ==  LOWEST_FACE_POINT) //if(tipTemp.attr == SUPPORT_FACE_POINT) 这是最低面和悬垂面归并前的
        {
            bool isFind = false;
            for(auto itr=m_supportAndLowestFaceVV.begin();itr!=m_supportAndLowestFaceVV.end();itr++)
            {
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tempFaceID) ) != itr->end())
                {
                    relationTemp.supportAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                    isFind = true;
                    break;
                }
                else//没能绑定到支撑区域的支撑点则记录映射信息，后续该支撑点不纳入排斥作用。
                {

                }
            }
            if(!isFind)
            {
                //没找到的情况需要处理，不在悬垂面上。需要考虑落在倾斜角很大的朝下的面片上，或者统一归为一类支撑点
                isBindToSpaceRelationSuc = false;
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                failBindSupportAndLowestFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));
            }
        }
        else if(tipTemp.attr == LOWEST_VERT_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_supportVertV.begin();itr!=m_supportVertV.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = *itr;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < 1e-5)
                {
                    vertFind = vertTemp;
                    isFind = true;
                    break;

                }
            }
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                m_supportTipDescV.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                isBindToSpaceRelationSuc = false;
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                failBindLowestVertFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));
            }
        }
        else if(tipTemp.attr == LOWEST_VERT_AROUND_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_lowestVertToRangeFaceMap.begin();itr!=m_lowestVertToRangeFaceMap.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = itr->first;
                Traits::Point p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < reinforceBallR)
                {
                    std::set<OpenMesh::FaceHandle>& faceArea = itr->second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceArea.find(OpenMesh::FaceHandle(tempFaceID)) != faceArea.end())
                    {
                        vertFind = itr->first;
                        isFind = true;
                        break;
                    }
                }

            }
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                m_supportTipDescV.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                isBindToSpaceRelationSuc = false;
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                failBindLowestVertAroundFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));
            }
        }
        else if(tipTemp.attr == LOWEST_LINE_POINT) //最低线性质的点，通过faceid 找到所在的边，再通过这个边去索引m_supportEdgeVV
        {
            int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
            OpenMesh::FaceHandle face = mesh.face_handle(tempFaceID);
            OpenMesh::HalfedgeHandle hfFind;
            bool isFindEdg = false;
            for(const auto& hfe:mesh.fh_range(face))
            {
                OpenMesh::VertexHandle vertFrom = mesh.from_vertex_handle(hfe);
                OpenMesh::VertexHandle vertTo = mesh.to_vertex_handle(hfe);
                Traits::Point fromP = mesh.point(vertFrom);
                Traits::Point toP = mesh.point(vertTo);
                Traits::Point dir1 = fromP - tipTemp.point;
                Traits::Point dir2 = toP - tipTemp.point;
                dir1.normalize();
                dir2.normalize();
                float dotValue = Math3DHelper::dotProduct(dir1,dir2);
                if(std::abs(dotValue-(-1)) < 1e-5) //支撑点落在最低边上
                {
                    hfFind = hfe;
                    isFindEdg = true;
                    break;
                }
            }
            if(isFindEdg)
            {
                OpenMesh::VertexHandle vertFind;
                bool isFind = false;
                int lowestLineGroupIndexFind = -1;
                int lowestLineGroupIndex = -1;
                for( auto itr=m_supportEdgeVV.begin();itr!=m_supportEdgeVV.end();itr++)
                {
                    lowestLineGroupIndex++;
                    bool isBreak2 = false;
                    const std::set<std::vector<OpenMesh::HalfedgeHandle>>& hfVS = *itr;
                    for( auto& hfVEle: hfVS)
                    {
                        bool isBreak1 = false;
                        for(auto& hf:hfVEle) //通过上述找到的最低边去计算对应的索引
                        {
                            if(hf==hfFind)
                            {
                                lowestLineGroupIndexFind = lowestLineGroupIndex;
                                isBreak1 = true;
                                isFind = true;
                            }
                        }
                        if(isBreak1)
                        {
                            isBreak2 = true;
                            break;
                        }
                    }
                    if(isBreak2)
                    {
                        break;
                    }
                }
                if(isFind)
                {
                    relationTemp.lowestLineGroupIndex = lowestLineGroupIndexFind;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                }
                else
                {
                    isBindToSpaceRelationSuc = false;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    failBindLowestLineFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));

                }
            }

        }
        else if(tipTemp.attr == LOWEST_LINE_AROUND_POINT) //最低线周围点，通过tip的faceid 去搜索 m_lowestLinesToRangeFaceMap
        {
            bool isFind = false;
            int lowestLineGroupIndex = -1;
            for( auto& ele:m_lowestLinesToRangeFaceMap)
            {
                std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& faceVV = ele.second;
                bool isBreak1 = false;
                for(auto& faceVVEle:faceVV)
                {
                    const std::set<OpenMesh::FaceHandle>& faceS = faceVVEle.second;
                    int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                    if(faceS.find(OpenMesh::FaceHandle(tempFaceID)) != faceS.end() )
                    {
                        OpenMesh::HalfedgeHandle hf = faceVVEle.first;
                        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                        Traits::Point fromP = mesh.point(vFrom);
                        Traits::Point toP = mesh.point(vTo);
                        Traits::Point hfDir = toP - fromP;
                        hfDir.normalize();
                        Traits::Point pCross;
                        Traits::Point fnTemp;
                        Math3DHelper::getVerticalPoint(fromP,toP, tipTemp.point, pCross);
                        if(Math3DHelper::distance(tipTemp.point,pCross) < reinforceBallR)
                        {
                            if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                            {
                                lowestLineGroupIndex = ele.first;
                                isBreak1 = true;
                                isFind = true;
                                break;
                            }
                        }

                    }
                }
                if(isBreak1)
                {
                    break;
                }
            }
            if(isFind)
            {
                relationTemp.lowestLineGroupIndex = lowestLineGroupIndex;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                m_supportTipDescV.emplace_back(relationTemp,tipTemp);
            }
            else
            {
                isBindToSpaceRelationSuc = false;
                int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
                failBindLowestLineAroundFaceV.push_back(OpenMesh::FaceHandle(modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex]));

            }

        }
        else // INIT_SUPPORT_TIP_ARR 手动编辑生成支撑的支撑点暂时没有绑定到空间关系中，后面需要改进。
        {
            indexCnt = indexCnt;
            /*
            // 导入带支撑的场景文件，执行到此处时还没有计算 最低点，最低线周围的面片，导致无法绑定上去，这个问题有待解决？？？
            tipTemp.faceIndex = -1;
            tipTemp.faceId = -1;
            tipTemp.attr = FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP;
            tipTemp.attrChild = FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP;
            //supoortTipIdToNewFaceIndexMap 抽壳打孔后再次进入支撑，锚点需要更新faceindex,对于关联到空间关系失败的锚点考虑将 faceindex，faceid 设为 -1
            if(supoortTipIdToNewFaceIndexMap.find(tipTemp.tipId) != supoortTipIdToNewFaceIndexMap.end())
                supoortTipIdToNewFaceIndexMap[tipTemp.tipId] = -1;
            */
            // int tempFaceID = modelMeshPtr->m_triIndexToFaceIDMapS[MAIN_MESH][tipTemp.faceIndex];
            // failBindFaceV.push_back(mesh.face_handle(tempFaceID));
        }
    }

#ifdef NEED_MODELOUT
    MeshCommonArg::writeOutFaceSet(mesh,failBindLowestLineAroundFaceV,"D:\\zyl\\modelData\\supportModelData\\outputData\\failBindLowestLineAroundFaceV.obj");
    MeshCommonArg::writeOutFaceSet(mesh,failBindLowestVertAroundFaceV,"D:\\zyl\\modelData\\supportModelData\\outputData\\failBindLowestVertAroundFaceV.obj");
    MeshCommonArg::writeOutFaceSet(mesh,failBindLowestVertFaceV,"D:\\zyl\\modelData\\supportModelData\\outputData\\failBindLowestVertFaceV.obj");
#endif
    return true;
}


//导入场景时，重新setmode过程中会执行 buildSpaceRelation，重新建立支撑点与空间区域的关联关系，以便追加支撑时能做去重处理
bool TreeSupportModel::buildSpaceRelation(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap)
{

    ///////////////////搜索支撑区域，建立空间关系
    if(modelMeshPtr->m_meshMap.find(type) == modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelMeshPtr->m_meshMap[type];
    tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    tipSearchHelpler.calSpaceRelation(mesh,m_supportFaceVV,m_supportEdgeVV, m_lowestLinesToRangeFaceMap, m_supportVertV, m_lowestVertToRangeFaceMap, m_supportLowestFaceVV,m_supportDunPaiFaceVV,m_spaceRelation);
    /////将支撑点关联到 支撑区域 上
    updateSuppotTipFaceIndex(type,idToSupportTipMap,supoortTipIdToNewFaceIndexMap);
    updateSupportTipDesc(type,idToSupportTipMap,supoortTipIdToNewFaceIndexMap);
    return true;
}
//归并最低面区域和 悬垂区域的写法
bool TreeSupportModel::buildSpaceRelationMerge(GeomTrianglesType type,std::map<int,SupportTip>& idToSupportTipMap,std::map<int,int>& supoortTipIdToNewFaceIndexMap)
{

    ///////////////////搜索支撑区域，建立空间关系
    if(modelMeshPtr->m_meshMap.find(type) == modelMeshPtr->m_meshMap.end())
        return false;
    MyMesh& mesh = modelMeshPtr->m_meshMap[type];
    //tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap,m_belowMinAreaSupportFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);

   // tipSearchHelpler.searchSupportAreaMerge(mesh,type ,m_supportFaceVV,m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    //需要 m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap，用于calSpaceRelation
    tipSearchHelpler.searchSupportAreaMerge(mesh,type ,m_bigDegreeDownFaceVV,m_supportFaceVV,m_supportAndLowestFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap,m_belowMinAreaSupportFaceSet,m_belowMinAreaSupportAndLowestFaceSet,m_belowMinAreaLowestFaceSet,m_lowestFaceAreaFilterLowestVertMap);
    tipSearchHelpler.calSpaceRelation(mesh,m_supportFaceVV,m_supportEdgeVV, m_lowestLinesToRangeFaceMap, m_supportVertV, m_lowestVertToRangeFaceMap, m_supportLowestFaceVV,m_supportDunPaiFaceVV,m_spaceRelation);
    /////将支撑点关联到 支撑区域 上
    updateSuppotTipFaceIndex(type,idToSupportTipMap,supoortTipIdToNewFaceIndexMap);
    //updateSupportTipDescMerge(type,idToSupportTipMap,supoortTipIdToNewFaceIndexMap); //这个函数不需要使用，因为锚点绑定到空间关系的过程对于悬垂点和最低面点仍旧是绑定到 悬垂区域和最低面区域，而不会绑定到合并后的支撑区域，合并的支撑区域只是用来合并采样，采样后的点仍旧继续绑定到分开的悬垂区域和最低面区域
    updateSupportTipDesc(type,idToSupportTipMap,supoortTipIdToNewFaceIndexMap);
    return true;
}
bool TreeSupportModel::calAreaBelowHorizontalLine(MyMesh& mesh,OpenMesh::VertexHandle lowestVert,int lowestVertIndex,int i,float zPlane,float& areaOut,float& maxDegreeDownAreaOut,std::vector<OpenMesh::FaceHandle>& areaFaceVOut)
{
    std::vector<OpenMesh::FaceHandle> areaFaceInnerV;
    std::vector<OpenMesh::FaceHandle> areaFaceBoundaryV;//得到最低点和截面之间的面片，areaFaceInnerV 是截面以下的面片， areaFaceBoundaryV 是被截面截到的边缘面片
    MeshCommonArg::findAreaBelowHorizontalLine(mesh,lowestVert,zPlane,areaFaceInnerV,areaFaceBoundaryV);
    std::copy(areaFaceInnerV.begin(),areaFaceInnerV.end(),std::back_inserter( areaFaceVOut));
    std::copy(areaFaceBoundaryV.begin(),areaFaceBoundaryV.end(),std::back_inserter( areaFaceVOut));
    if(false)
    {
        QString path =  "D:\\zyl\\modelData\\supportModelData\\outputData\\AreaBelowHorizontal_Inner"+QString::number(lowestVertIndex)+"_"+QString::number(i)+ ".obj";
        MeshCommonArg::writeOutFaceSet(mesh,areaFaceInnerV, path.toStdString());
        QString path2 =  "D:\\zyl\\modelData\\supportModelData\\outputData\\AreaBelowHorizontal_boundary"+QString::number(lowestVertIndex)+"_"+QString::number(i)+ ".obj";
        MeshCommonArg::writeOutFaceSet(mesh,areaFaceBoundaryV, path2.toStdString());
    }
    std::vector<Traits::Point> downZPlanePVec;
    std::vector<Traits::Point> upZPlanePVec;
    float boundaryAreaSum = 0;
    float InnerAreaSum = 0;
    for(auto faceTemp: areaFaceBoundaryV) //界面截取到的边缘面片的法向朝下的面片面积
    {
        if(mesh.texture_index(faceTemp)==SUPPORT_FACE_INDEX || mesh.texture_index(faceTemp)==MAX_DEGREE_DOWN_INDEX )
        {
            for(auto vert:mesh.fv_range(faceTemp))
            {
                Traits::Point vertP = mesh.point(vert);
                if(vertP[2] > zPlane)//面片在截面上方的顶点
                {
                    upZPlanePVec.push_back(vertP);
                }
                else
                {
                    downZPlanePVec.push_back(vertP);
                }
            }
            if(upZPlanePVec.size()>1)//两个点在平面上方，取平面下方的面积
            {
                Traits::Point fNor(0,0,1);
                Traits::Point pointOnFace(0,0,zPlane);
                Traits::Point lineNor = upZPlanePVec[0] - downZPlanePVec[0];
                lineNor.normalized();
                Traits::Point p = upZPlanePVec[0];
                Traits::Point pCross;
                Math3DHelper::getCrossPointOnFace(fNor,pointOnFace,lineNor,p,pCross);//得到面片一条边与截面的交点
                Traits::Point lineNor1 = upZPlanePVec[1] - downZPlanePVec[0];
                lineNor1.normalized();
                Traits::Point p1 = upZPlanePVec[1];
                Traits::Point pCross1;
                Math3DHelper::getCrossPointOnFace(fNor,pointOnFace,lineNor1,p1,pCross1); //另一条边与截面的交点
                float area = std::abs(Math3DHelper::calTriangleArea(downZPlanePVec[0],pCross,pCross1)); //面片在截面下方的面积
                if( mesh.texture_index(faceTemp)==MAX_DEGREE_DOWN_INDEX)
                {
                    maxDegreeDownAreaOut += area; //超出悬垂面角度的朝下的面片
                }
                else
                {
                    boundaryAreaSum += area;

                }
            }
            else  //一个点在面片上方，取下方多边形面积
            {
                Traits::Point fNor(0,0,1);
                Traits::Point pointOnFace(0,0,zPlane);
                Traits::Point lineNor = upZPlanePVec[0] - downZPlanePVec[0];
                lineNor.normalized();
                Traits::Point p = upZPlanePVec[0];
                Traits::Point pCross;
                Math3DHelper::getCrossPointOnFace(fNor,pointOnFace,lineNor,p,pCross);
                Traits::Point lineNor1 = upZPlanePVec[0] - downZPlanePVec[1];
                lineNor1.normalized();
                Traits::Point p1 = upZPlanePVec[0];
                Traits::Point pCross1;
                Math3DHelper::getCrossPointOnFace(fNor,pointOnFace,lineNor1,p1,pCross1);
                float areaBig = std::abs(Math3DHelper::calTriangleArea(downZPlanePVec[0],downZPlanePVec[1],upZPlanePVec[0]));
                float areaUp = std::abs(Math3DHelper::calTriangleArea(upZPlanePVec[0],pCross,pCross1));//三角面片在截面上方的面积
                float area = areaBig - areaUp;//界面下方的面积
                if( mesh.texture_index(faceTemp)==MAX_DEGREE_DOWN_INDEX)
                {
                    maxDegreeDownAreaOut += area;
                }
                else
                {
                    boundaryAreaSum += area;
                }
            }

        }
        else if( mesh.texture_index(faceTemp)==LOWEST_FACE_INDEX) //很难出现这种情况
        {
            boundaryAreaSum += mesh.calc_face_area(faceTemp);
        }
    }
    for(auto faceTemp: areaFaceInnerV) //
    {
        if(mesh.texture_index(faceTemp)==SUPPORT_FACE_INDEX || mesh.texture_index(faceTemp)==LOWEST_FACE_INDEX)
        {
            InnerAreaSum += mesh.calc_face_area(faceTemp);
        }
        else if(mesh.texture_index(faceTemp)== MAX_DEGREE_DOWN_INDEX)
        {
            maxDegreeDownAreaOut += mesh.calc_face_area(faceTemp);
        }
    }
    areaOut = boundaryAreaSum + InnerAreaSum; // InnerAreaSum包含了大于悬垂角度的朝下面片的面积
    return true;
}

bool TreeSupportModel::isDunPaiClass(MyMesh& mesh,OpenMesh::VertexHandle lowestVert,int vertCntIndex,std::vector<OpenMesh::FaceHandle>& areaFaceVOut,float& zPlaneHOut)
{
    static int lowestVertIndex = 0;
    lowestVertIndex++;
    const float PRESSURE_THRESHOLD = 100.f;
    Traits::Point lowestVertP = mesh.point(lowestVert);
    int lowestVoxelIndex = m_gridVoxel.pos2VoxelIndex(QVector3D(lowestVertP[0],lowestVertP[1],lowestVertP[2]));
    QVector3D lowestVoxelPos = m_gridVoxel.voxelIndex2Pos(lowestVoxelIndex);
    bool isOnLeft = false;
    bool isOnBehind = false;
    if(lowestVertP[0] <= lowestVoxelPos[0]) //在体素左边
        isOnLeft = true;
    if(lowestVertP[1] <= lowestVoxelPos[1]) //在体素左边
        isOnBehind = true;
    int step = 4;
    float stepH = step*m_gridVoxel.gridH;
    int lessThresholdCnt = 0;
    float maxDegreeDownAreaPre = 0;
    bool isDunpai = false;
    bool isLegal = true; //默认合法
    int dunPaiMaxH = 0;
    if(vertCntIndex == 42)
    {
        vertCntIndex = vertCntIndex;
    }
    //if(lowestVertIndex == 5)
        //m_gridVoxel.testGridVoxel(lowestVoxelIndex);
    for(int i=1;i<10;i++)
    {
        std::vector<int> volumeVec;
        bool res = m_gridVoxel.calVolume(lowestVoxelIndex,isOnLeft,isOnBehind,i*step,volumeVec,vertCntIndex);//从最低点往上增长，一次增长 step步伐高度，得到体素 volumVec
        if(res)
            std::cout<<"vertCntIndex:"<<vertCntIndex<<" i:"<<i<<"res: true"<<" volumeVec.size:"<<volumeVec.size()<<std::endl;
        else
            std::cout<<"vertCntIndex:"<<vertCntIndex<<" i:"<<i<<"res: false"<<" volumeVec.size:"<<volumeVec.size()<<std::endl;

        if(!res) //探测结束，因为非法，遇到了探测区域出现下方分叉,此处需要优化，如果分叉之处只是轻微分叉可以继续上涨
        {
            //isLegal = false;
            break;
        }
        else
        {
            //float zPlane = lowestVertP[2] + i*stepH; // stepH = step*m_gridVoxel.gridH;
            float zPlane = lowestVoxelPos[2] + i*stepH;
            float supportArea;
            float maxDegreeDownArea;// supportArea 是截面下方的 悬垂区域面积, maxDegreeDownArea 是截面下方的大于悬垂面角度的朝下的面片
            std::vector<OpenMesh::FaceHandle> areaFaceVTemp;
            calAreaBelowHorizontalLine( mesh, lowestVert,lowestVertIndex,i, zPlane,supportArea,maxDegreeDownArea,areaFaceVTemp);//计算增长所到平面之处以下的面片

            supportArea = std::max(supportArea,2.f*2.f); //最低点有个自己的作用面积，最低点处的加强半径作区域作为作用面积
            //maxDegreeDownAreaPre 一定要之前检测已经识别到底部部分盾牌区域，这个区域中的  axDegreeDownArea 会被加上支撑，面积才需要利用起来
            float pressureValue = volumeVec.size()/(supportArea+maxDegreeDownAreaPre); //maxDegreeDownAreaSum上一次补充添加支撑的面积，如果探测发现压强过大则这个面积会更新成新区域的面积    可以考虑修改为 投影面积
            std::cout<<"supportArea:"<<supportArea<<" maxDegreeDownAreaSum:"<<maxDegreeDownAreaPre<<" volumeVec.size:"<<volumeVec.size()<<" pressureValue:"<<pressureValue<<std::endl;
            if(isDunpai) //如果已经识别到了盾牌，那么之后连续三次遍历都在压强阈值内，那么就不再向上增长遍历
            {
                if(pressureValue < PRESSURE_THRESHOLD)//连续三次的增长没有超出压强阈值，那么就不属于盾牌类型
                {
                    lessThresholdCnt++;
                    if(lessThresholdCnt>3) //连续三次在阈值范围内, 探测可以结束,
                    {
                         break;//暂时注释
                    }
                    else
                        continue; //小于阈值的继续向上增长
                }
            }
            else
            {
                if(pressureValue < PRESSURE_THRESHOLD)
                {
                   //继续向上增长
                }
                else
                {
                    lessThresholdCnt = 0;
                    dunPaiMaxH = i;
                    isDunpai = true;
                    maxDegreeDownAreaPre = maxDegreeDownArea; //下次计算压强时需要把 maxDegreeDownAreaSum 面积纳入计算
                    areaFaceVOut = areaFaceVTemp;//找到的盾牌区域
                    zPlaneHOut = zPlane;
                }
            }
        }
    }

    if( isDunpai) //找到了盾牌区域
    {
        return true;
    }
    return false;
}

