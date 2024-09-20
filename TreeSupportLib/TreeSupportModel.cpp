#include "TreeSupportModel.h"
#include "TreeSupportLibExport.h"
#include "TreeSupportConfigHelper.h"
#include <QMatrix4x4>
#include "Mesh/IO/IO.h"
#include "Utils/CustomUtils.h"
#include "Mesh/ProcessManager.h"
#include "StructImpTreeSupportDef.h"
#include "VoxelGrid/VoxelGrid.h"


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
    return modelId;
}
void TreeSupportModel::clearMode()
{
    m_meshMatrixMap.clear(); //需要看具体需求，先清空
    m_meshMap.clear();
    m_upFaceSMap.clear();
    m_triIndexToFaceIDMapS.clear();
    m_faceIDToTriIndexMapS.clear();
    tipSearchHelpler.clearTreeSupportTipSearch();
    m_supportFaceVV.clear();
    m_supportEdgeVV.clear();
    m_supportVertV.clear();
    m_supportLowestFaceVV.clear();
    m_lowestVertToRangeFaceMap.clear();
    m_lowestLinesToRangeFaceMap.clear();
    m_supportLowestFaceDesV.clear();
    m_supportTipDescV.clear();
    m_idToSupportTipMap.clear();
    m_supportTipDesc2V.clear();
    m_spaceRelation.clear();
    /* //不要放这清空，而是每次设置modelData 时清空
    m_triVertsVec.clear();
    m_triFaceVec.clear();
    m_modelVec.clear();
    */
    //collisionCheckHelpler.clearCollisionCheck(); //内部的bvh 构建的数据考虑不要清空，留着下次使用？？？？？
    isNeedStop = false;
}

void TreeSupportModel::setStop(bool isNeedStopTemp)
{
    isNeedStop = isNeedStopTemp;
}
bool TreeSupportModel::setProcessCallBack(ProgressCallback callbackFun)
{
    processManeger.init(callbackFun);
    return true;
}
bool TreeSupportModel::setProcessCallBack(ProgressCallbackWithReturn callbackFun)
{
    processManeger.init(callbackFun);
    return true;
}

bool  TreeSupportModel::caculateAddNewTip(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipVFilter)
{
    if(m_supportFaceVV.size()==0 &&m_supportEdgeVV.size()==0 && m_supportVertV.size()==0) //导入模型，直接手动支撑，再退出手动支撑直接自动支撑的追加生成模式下的逻辑
    {
        tipSearchHelpler.initTreeSupportSearchTip(&collisionCheckHelpler);
        tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV);
    }
    std::vector<SupportTip> supportTipV; //把支撑点抽取到类中做成员变量，其他使用地方用id索引，这样设计会更合理，目前是 m_supportTipDescV 做成员变量
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;
    VertLineFaceRelation spaceRelation;
    tipSearchHelpler.samplingTips(mesh,true, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,supportTipV,supportTipDescV,spaceRelation); //spaceRelation 与m_spaceRelatio 有着相同的数据
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescVFilter;
    tipSearchHelpler.addNewTips(mesh, spaceRelation,m_supportTipDescV,supportTipDescV,supportTipVFilter,supportTipDescVFilter);
    std::copy(supportTipDescVFilter.begin(),supportTipDescVFilter.end(), std::back_inserter(m_supportTipDescV) );

    for(auto& supportTipTemp:supportTipVFilter) //调整数据结构测是尝试性代码 ,后面可以去除 supportTipV，m_supportTipDescV数据结构
    {
        m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
    }
    for(auto& supportTipDesc:supportTipDescVFilter)
    {
        m_supportTipDesc2V.emplace_back(supportTipDesc.first,supportTipDesc.second.tipId);
    }
    return true;
}
bool  TreeSupportModel::caculateTip(MyMesh& mesh,GeomTrianglesType type,std::vector<SupportTip>& supportTipV)
{
    tipSearchHelpler.initTreeSupportSearchTip(&collisionCheckHelpler);
    //std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVV;
    //std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVV;
    // std::vector<OpenMesh::VertexHandle> supportVertV;
    //std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVV;
    //std::vector<LowestFaceAreaDescribe> supportLowestFaceDesV;

    tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV);
    if(processManeger.finishSearchSupportArea()) setStop(true);
    std::cout<<"start sampling == " <<std::endl;
    isNeedInterupWithSave();
    //std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;
    //VertLineFaceRelation spaceRelation;
    tipSearchHelpler.samplingTips(mesh,false, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,supportTipV,m_supportTipDescV,m_spaceRelation);
    isNeedInterupWithSave();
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
    for(auto& supportTipDesc:m_supportTipDescV)
    {
        m_supportTipDesc2V.emplace_back(supportTipDesc.first,supportTipDesc.second.tipId);
    }
    if(processManeger.finishSamplingPoint()) setStop(true);
    return true;
}
bool  TreeSupportModel::setCloneModelWithException()
{
    if(processManeger.enterAgr()) setStop(true);
    if(m_meshMap.size()==0)
    {
        return false;
    }
    collisionCheckHelpler.clearCollisionCheck();
    int loopCnt = -1;
    int stepProgress = (12 - 3)/m_meshMap.size();
    for(auto& mesh:m_meshMap )
    {
        loopCnt++;
        initSupportByMesh( mesh.second,mesh.first, loopCnt,stepProgress) ;

    }

    return true;
}

void  TreeSupportModel::setModelTriData(const AnycubicSupport::SupportModelType &modelVec)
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
//这个函数成了 init的功能
bool  TreeSupportModel::setModelWithException(const AnycubicSupport::SupportModelType &modelVec,bool isRecoverScene)
{


    if(processManeger.enterAgr()) setStop(true);
    //clearTreeSupport();  需要斟酌下这行代码过去写的用途？？？
    clearMode(); //存在复杂交互时，客户单端在当前支撑对象本身存在mode 时再次设置，也很正常，当前的mode和新传入的mode坐标系不一致，比如抬升高度不一致，所以需要先清空当前的mode
    collisionCheckHelpler.clearCollisionCheck();

    //    TreeSupportConfigG config;
    //    initConfig(config);
    int loopCnt = -1;
    int stepProgress = (12 - 3)/modelVec.size();
    for(auto& model:modelVec )
    {
        loopCnt++;
        if(model.meshType != MAIN_MESH)//暂时只处理主体模型
            continue;

        std::map<int,int> triIndexToFaceIDMap;
        std::map<int,int> faceIDToTriIndexMap;
        MyMesh meshMain;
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

        MeshCommonArg::triToMesh(model,mat,meshMain,triIndexToFaceIDMap,faceIDToTriIndexMap);
        if(processManeger.setModel(3+loopCnt*stepProgress + stepProgress/2)) setStop(true);
        isNeedInterupWithSave();
        m_meshMatrixMap[model.meshType] = std::move(mat);
        m_triIndexToFaceIDMapS[model.meshType] = std::move(triIndexToFaceIDMap);
        m_faceIDToTriIndexMapS[model.meshType] = std::move(faceIDToTriIndexMap);
        m_meshMap[model.meshType] = std::move(meshMain);
        MyMesh& mesh = m_meshMap[model.meshType];
        initSupportByMesh( mesh,model.meshType, loopCnt,stepProgress) ;
    }
    isNeedInterupWithSave();
    if(processManeger.finishSetMode()) setStop(true);  //这个重构后会出问题？？？？？
    return true;
}
void TreeSupportModel::isNeedInterupWithSave()
{
    if(isNeedStop)
    {
        isNeedStop = false;
        processManeger.throwErrorWithSave("interup");
    }
}
bool  TreeSupportModel::initSupportByMesh(MyMesh& mesh,GeomTrianglesType meshType,int loopCnt,int stepProgress)
{
    collisionCheckHelpler.initCollisionCheck(m_meshMap[meshType]);
    tipSearchHelpler.initTreeSupportSearchTip(&collisionCheckHelpler);

    /*
    oneTreeHelper.initTreeSupportOneTreeHelper(&collisionCheckHelpler,&m_idToTreeMap,&m_idToNodeMap);
    tipSearchHelpler.initTreeSupportSearchTip(&collisionCheckHelpler);
    redoUndoHelper.initTreeSupportRedoUndoHelper(&drawHelper,&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap);
    handlerSupportHelper.initTreeSupportHandlerHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                      &m_triIndexToFaceIDMapS,&m_meshMap,&m_idToSupportTipMap,
                                                      &drawHelper,&collisionCheckHelpler,&oneTreeHelper,&redoUndoHelper);
    supportSceneHelper.initTreeSupportSceneHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                  &m_triIndexToFaceIDMapS,&m_meshMap,&m_idToSupportTipMap,
                                                  &drawHelper,&m_faceIDToTriIndexMapS, &m_modelProjectPts);
    */

    MeshCommonArg::requestStatus(m_meshMap[meshType]);


#ifdef NEED_LOG
    MeshCommonArg::write(mesh,"E:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh123.obj");
#endif

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float maxFaceDegree = curConfig.configOld.supportParaBar.criticalAngle;
    float maxSupportFaceDegree = std::cos( Math3DHelper::angleToRadian(maxFaceDegree) );
    start_timer();
    std::set<OpenMesh::FaceHandle> supportFaceS;
    std::set<OpenMesh::FaceHandle> lowestFaceS;
    std::set<OpenMesh::FaceHandle> bigDegreeDownFaceS;
    std::set<OpenMesh::FaceHandle> upFaceS;
    std::mutex mutex;
    //num_threads(2) 调试发现：用两个线程去做，线程数量并非越多越好，线程之间切换也消耗时间，
    //schedule(dynamic,30000) 一个线程一次执行取 循环次数索引值30000个，这30000个索引值执行时会在同一次线程中
    int n =         mesh.n_faces();
    cout <<"nnnn== "<<n<<std::endl;
    /*
        OpenMesh::Vec3d boundMinPTemp(1e8,1e8,1e8);
        OpenMesh::Vec3d boundMaxPTemp(-1e8,-1e8,-1e8);
#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
        //  #pragma omp parallel for schedule(dynamic,100)
        for(int index=0; index< mesh.n_vertices();index++)
        {
            #pragma omp critical(noConcurrentArea)
            {
                OpenMesh::VertexHandle vert = mesh.vertex_handle(index);
                OpenMesh::Vec3d p = mesh.point(vert);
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
        GridVoxel gridVoxel( mesh, boundMinP,boundMaxP);
        gridVoxel.buildVoxels();
        end_timer("gridVoxel time");
*/
    isNeedInterupWithSave();
    bool setNeedStopFlag = false;
#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
        //  #pragma omp parallel for schedule(dynamic,100)
    for(int index=0; index< mesh.n_faces();index++)
    {

        if(isNeedStop)
        {
            setNeedStopFlag = true;
            continue;
        }


        // cout<<" setModel index == " <<index<<"omp_get_thread_num == "<<omp_get_thread_num() <<std::endl;

        OpenMesh::FaceHandle face = mesh.face_handle(index);
        OpenMesh::Vec3d fn = mesh.calc_face_normal(face);
        OpenMesh::Vec3d verticalN(0,0,-1);
        double dotValue = Math3DHelper::dotProduct(fn,verticalN);
        //std::lock_guard<std::mutex> locker(mutex); // 多个线程对容器做插入操作，加锁，但会影响效率，最好用无锁机制
        float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._lowestFaceAngle ));
#pragma omp critical(noConcurrentArea) //取消并发的区域，相当于加锁，效率调试发现比 传统锁机制要快
        {
            if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue)
            {
                mesh.set_texture_index(face,SUPPORT_FACE_INDEX); //标识为 1
                lowestFaceS.insert(face);

            }
            else if(dotValue > maxSupportFaceDegree)
            {
                mesh.set_texture_index(face,SUPPORT_FACE_INDEX); //标识为 1 ，是需要加支撑的面片,这其中包括了局部最低面
                supportFaceS.insert(face);
            }
            else if( dotValue > 0) //面片超出了加支撑的要求，但是仍旧朝向下方的面片，仍旧朝向下方的角度可以加入异常临界值考虑，比如与垂直向下放下夹角大于 89度定义为朝下
            {
                mesh.set_texture_index(face,MAX_DEGREE_DOWN_INDEX);
                bigDegreeDownFaceS.insert(face);
            }
            else
            {
                mesh.set_texture_index(face,UP_FACE_INDEX);//朝向上方的面片
                upFaceS.insert(face);
            }
        }
    }

    if(setNeedStopFlag)
    {
        isNeedStop = false;
        processManeger.throwErrorWithSave("interup");
    }
    if(processManeger.setModel(3+loopCnt*stepProgress + stepProgress)) setStop(true);

    end_timer("setModel time=======");

    tipSearchHelpler.m_lowestFaceSMap[meshType] = std::move(lowestFaceS);
    tipSearchHelpler.m_supportFaceSMap[meshType] = std::move(supportFaceS);
    tipSearchHelpler.m_bigDegreeDownFaceSMap[meshType] = std::move(bigDegreeDownFaceS);
    m_upFaceSMap[meshType] = std::move(upFaceS);
    //#ifdef NEED_LOG
    MeshCommonArg::write(mesh,"E:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh.obj");
    //#endif


    //if(isRecoverScene)
    if(m_idToSupportTipMap.size()>0) //进行初始化时支撑对象中就已经有了支撑点，所以这个支撑点只能是 场景恢复或者模型支撑克隆时就已经设置进来的，所以就需要重建数据上的关联关系
    {
        for(auto& ele:m_idToSupportTipMap)
        {
            ele.second.faceId = m_triIndexToFaceIDMapS[MAIN_MESH][ele.second.faceId]; //ele.second.faceId 最初是 faceindex 值，需要调整为 faceid值
        }
       // for(auto& ele:m_idToTreeMap) //后期需要优化这个数据冗余，全局保留一份 supportTip,用 id去映射
       // {
           // ele.second->supportTip.faceId = m_triIndexToFaceIDMapS[MAIN_MESH][ele.second->supportTip.faceId];
       // }
        buildSpaceRelation(meshType);
    }

    return true;
}

//导入场景时，重新setmode过程中会执行 buildSpaceRelation，重新建立支撑点与空间区域的关联关系，以便追加支撑时能做去重处理
bool TreeSupportModel::buildSpaceRelation(GeomTrianglesType type)
{

    ///////////////////搜索支撑区域，建立空间关系
    if(m_meshMap.find(type) == m_meshMap.end())
        return false;
    MyMesh& mesh = m_meshMap[type];
    tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap);
    tipSearchHelpler.calSpaceRelation(mesh,m_supportFaceVV,m_supportEdgeVV, m_lowestLinesToRangeFaceMap, m_supportVertV, m_lowestVertToRangeFaceMap, m_supportLowestFaceVV,m_spaceRelation);
    /////将支撑点关联到 支撑区域 上

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    for(auto& ele:m_idToSupportTipMap)
    {
        SupportTip& tipTemp = ele.second;
        SupportTipWithRelation relationTemp;
        if(tipTemp.attr == SUPPORT_FACE_POINT)
        {
            for(auto itr=m_supportFaceVV.begin();itr!=m_supportFaceVV.end();itr++)
            {
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tipTemp.faceId) ) != itr->end())
                {
                    relationTemp.supportAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                    m_supportTipDesc2V.emplace_back(relationTemp,tipTemp.tipId);
                }
                else//没能绑定到支撑区域的支撑点则记录映射信息，后续该支撑点不纳入排斥作用。
                {
                    //没找到的情况需要处理，不在悬垂面上。需要考虑落在倾斜角很大的朝下的面片上，或者统一归为一类支撑点
                }
            }
        }
        else if(tipTemp.attr == LOWEST_FACE_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_supportVertV.begin();itr!=m_supportVertV.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = *itr;
                OpenMesh::Vec3d p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < 1e-6)
                {
                    vertFind = vertTemp;
                    isFind = true;

                }
            }
            if(isFind)
            {
                relationTemp.lowestVertH = vertFind;
                relationTemp.atrr = tipTemp.attr;
                relationTemp.atrrChild = tipTemp.attrChild;
                relationTemp.point = tipTemp.point;
                m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                m_supportTipDesc2V.emplace_back(relationTemp,tipTemp.tipId);
            }
            else
            {

            }
        }
        else if(tipTemp.attr == LOWEST_VERT_POINT)
        {
            for(auto itr=m_supportLowestFaceVV.begin();itr!=m_supportLowestFaceVV.end();itr++)
            {
                if(std::find(itr->begin(),itr->end(),OpenMesh::FaceHandle(tipTemp.faceId)) != itr->end())
                {
                    relationTemp.lowestFaceAreaItr = itr;
                    relationTemp.atrr = tipTemp.attr;
                    relationTemp.atrrChild = tipTemp.attrChild;
                    relationTemp.point = tipTemp.point;
                    m_supportTipDescV.emplace_back(relationTemp,tipTemp);
                    m_supportTipDesc2V.emplace_back(relationTemp,tipTemp.tipId);
                }
                else
                {
                }
            }
        }
        else if(tipTemp.attr == LOWEST_VERT_AROUND_POINT)
        {
            OpenMesh::VertexHandle vertFind;
            bool isFind = false;
            for(auto itr=m_lowestVertToRangeFaceMap.begin();itr!=m_lowestVertToRangeFaceMap.end();itr++)
            {
                OpenMesh::VertexHandle vertTemp = itr->first;
                OpenMesh::Vec3d p = mesh.point(vertTemp);
                float dis = Math3DHelper::distance(p,tipTemp.point);
                if(dis < reinforceBallR)
                {
                    std::set<OpenMesh::FaceHandle>& faceArea = itr->second;
                    if(faceArea.find(OpenMesh::FaceHandle(tipTemp.faceId)) != faceArea.end())
                    {
                        vertFind = itr->first;
                        isFind = true;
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
                m_supportTipDesc2V.emplace_back(relationTemp,tipTemp.tipId);
            }
            else
            {
            }
        }
        else if(tipTemp.attr == LOWEST_LINE_POINT)
        {
            OpenMesh::FaceHandle face = mesh.face_handle(tipTemp.faceId);
            OpenMesh::HalfedgeHandle hfFind;
            bool isFindEdg = false;
            for(const auto& hfe:mesh.fh_range(face))
            {
                OpenMesh::VertexHandle vertFrom = mesh.from_vertex_handle(hfe);
                OpenMesh::VertexHandle vertTo = mesh.to_vertex_handle(hfe);
                OpenMesh::Vec3d fromP = mesh.point(vertFrom);
                OpenMesh::Vec3d toP = mesh.point(vertTo);
                OpenMesh::Vec3d dir1 = fromP - tipTemp.point;
                OpenMesh::Vec3d dir2 = toP - tipTemp.point;
                dir1.normalize();
                dir2.normalize();
                float dotValue = Math3DHelper::dotProduct(dir1,dir2);
                if(std::abs(dotValue-(-1)) < 1e-6)
                {
                    hfFind = hfe;
                    isFindEdg = true;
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
                        for(auto& hf:hfVEle)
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
                    m_supportTipDesc2V.emplace_back(relationTemp,tipTemp.tipId);
                }
                else
                {
                }
            }

        }
        else if(tipTemp.attr == LOWEST_LINE_AROUND_POINT)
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
                    if(faceS.find(OpenMesh::FaceHandle(tipTemp.faceId)) != faceS.end() )
                    {
                        OpenMesh::HalfedgeHandle hf = faceVVEle.first;
                        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(hf);
                        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(hf);

                        OpenMesh::Vec3d fromP = mesh.point(vFrom);
                        OpenMesh::Vec3d toP = mesh.point(vTo);
                        OpenMesh::Vec3d hfDir = toP - fromP;
                        hfDir.normalize();
                        OpenMesh::Vec3d pCross;
                        OpenMesh::Vec3d fnTemp;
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
                m_supportTipDesc2V.emplace_back(relationTemp,tipTemp.tipId);
            }
            else
            {

            }

        }
    }
    return true;
}

