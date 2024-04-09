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
#include "Utils/log/BasicLogging.h"
#include "Utils/kdTree/KdTree.h"
#include "Utils/kdTree/Vector.h"
#include "Utils/kdTree/nanoflann.hpp"
#include "Utils/CustomUtils.h"
#include <omp.h>
#include <execution>
#include "SupportBase.h"

#include "Mesh/ProcessManager.h"
#include "StructImpTreeSupportDef.h"

#include "VoxelGrid/VoxelGrid.h"

#include <random> // std::default_random_engine
#include <chrono> // std::chrono::system_clock

#include "nlohmann/json.hpp"
using namespace HoleRecogniseLib_BasicLogging;




float TreeMergeSetComp::_distance = 6.f;


void TreeSupportLib::setTreeSupportConfig(TreeSupportConfigMy config)
{
    TreeSupportConfigHelper::treeSupportConfig = config;
}
bool TreeSupportLib::setProcessCallBack(ProgressCallback callbackFun)
{
    processManeger.init(callbackFun);
    return true;
}
bool TreeSupportLib::initConfig(const TreeSupportConfigG &config)
{
    TreeSupportConfigMy configMy;
    setTreeSupportConfig(configMy);
   // return TreeSupportConfigHelper::initConfig(config);
   // TreeSupportConfig configTemp;
    return TreeSupportConfigHelper::initConfig(config);
}
bool  TreeSupportLib::updateConfig(const TreeSupportConfigG &config)
{
    return TreeSupportConfigHelper::updateConfig(config);
}
bool TreeSupportLib::initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewConfigIDMap)
{
    return TreeSupportConfigHelper::initConfigGroup(configGroupIn,oldToNewConfigIDMap);
}
TreeSupportConfigMy TreeSupportLib::getTreeSupportConfig()
{
    return TreeSupportConfigHelper::treeSupportConfig;
}

//这个函数看着已经用不到了
void TreeSupportLib::initTreeSupport( MyMesh& mesh) //这个接口要导出，因为模型设置和配置设置完成后会做一些初始化计算工作,setModel ，initConfig 不能有接口的先后执行顺序
{
    collisionCheckHelpler.initCollisionCheck(mesh);
    oneTreeHelper.initTreeSupportOneTreeHelper(&collisionCheckHelpler,&m_idToTreeMap,&m_idToNodeMap);
    handlerSupportHelper.initTreeSupportHandlerHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                      &m_triIndexToFaceIDMapS,&m_meshMap,&m_idToSupportTipMap,
                                                      &drawHelper,&collisionCheckHelpler,&oneTreeHelper);
    //tipSearchHelpler.initTreeSupportSearchTip(&collisionCheckHelpler);
    MeshCommonArg::requestStatus(mesh);
}
//这个函数成了 init的功能
bool  TreeSupportLib::setModel(const AnycubicSupport::SupportModelType &modelVec,bool isRecoverScene)
{


    processManeger.enterAgr();
    clearTreeSupport();
//    TreeSupportConfigG config;
//    initConfig(config);
    for(auto& model:modelVec )
    {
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
        m_meshMatrixMap[model.meshType] = std::move(mat);
        m_triIndexToFaceIDMapS[model.meshType] = std::move(triIndexToFaceIDMap);
        m_faceIDToTriIndexMapS[model.meshType] = std::move(faceIDToTriIndexMap);
        m_meshMap[model.meshType] = std::move(meshMain);
        collisionCheckHelpler.initCollisionCheck(m_meshMap[model.meshType]);
        oneTreeHelper.initTreeSupportOneTreeHelper(&collisionCheckHelpler,&m_idToTreeMap,&m_idToNodeMap);
        //tipSearchHelpler.initTreeSupportSearchTip(&collisionCheckHelpler);
        handlerSupportHelper.initTreeSupportHandlerHelper(&m_idToTreeMap,&m_idToNodeMap,&m_idToCrossBarMap,
                                                          &m_triIndexToFaceIDMapS,&m_meshMap,&m_idToSupportTipMap,
                                                          &drawHelper,&collisionCheckHelpler,&oneTreeHelper);

        MeshCommonArg::requestStatus(m_meshMap[model.meshType]);

        MyMesh& mesh = m_meshMap[model.meshType];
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

#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
      //  #pragma omp parallel for schedule(dynamic,100)
         for(int index=0; index< mesh.n_faces();index++)
        {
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
        end_timer("setModel time=======");

        tipSearchHelpler.m_lowestFaceSMap[model.meshType] = std::move(lowestFaceS);
        tipSearchHelpler.m_supportFaceSMap[model.meshType] = std::move(supportFaceS);
        tipSearchHelpler.m_bigDegreeDownFaceSMap[model.meshType] = std::move(bigDegreeDownFaceS);
        m_upFaceSMap[model.meshType] = std::move(upFaceS);

        MeshCommonArg::write(mesh,"E:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh.obj");

        processManeger.finishSetMode();

        if(isRecoverScene)
        {
            buildSpaceRelation(model.meshType);
        }

    }





    return true;
}
TreeSupportLib::TreeSupportLib()
{

}
TreeSupportLib::~TreeSupportLib()
{
    clearTreeSupport();
}
void TreeSupportLib::clearTreeSupport()
{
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
    m_meshMatrixMap.clear(); //需要看具体需求，先清空
    m_upFaceSMap.clear();
    m_triIndexToFaceIDMapS.clear();
    m_faceIDToTriIndexMapS.clear();
    m_meshMap.clear();
    tipSearchHelpler.clearTreeSupportTipSearch();
    m_supportFaceVV.clear();
    m_supportEdgeVV.clear();
    m_supportVertV.clear();
    m_supportLowestFaceVV.clear();
    m_supportLowestFaceDesV.clear();
    m_supportTipDescV.clear();
    m_spaceRelation.clear();
    m_treeConnectVec.clear();

}
bool TreeSupportLib::clearSupportScene()
{

    TreeSupportConfigHelper::clearConfig();
    TreeSupportConfigHelper::resetId();
    return true;
}
void TreeSupportLib::cleanTreeSupport()
{
    /*
    for(auto& ele:m_idToNodeMap) //map里面存放的元素没必要清空，清空指针关联的堆资源即可
    {
        if(!ele.second->isValid)
        {
            delete ele.second;
            ele.second = NULL;
        }
    }
    for(auto& ele:m_idToTreeMap)
    {
        if(!ele.second->isValid)
        {
            delete ele.second;
            ele.second = NULL;
        }
    }
    for(auto& ele:m_idToCrossBarMap)
    {
        if(!ele.second->isValid)
        {
            delete ele.second;
            ele.second = NULL;
        }
    }
    */

    std::map<int,NodeMy*>::iterator itrDyn = m_idToNodeMap.begin();
    while(itrDyn != m_idToNodeMap.end()) //map里面存放的元素清空，并清空指针关联的堆资源，清空map中的元素方便做异常判断处理，map中索引不到的id就是不存在的元素，不用去判断元素中的指针是否为null
    {
        if(!itrDyn->second->isValid)
        {
            delete itrDyn->second;
            itrDyn = m_idToNodeMap.erase(itrDyn);
        }
        else
        {
            itrDyn++;
        }
    }
    std::map<int,TreeMy*>::iterator itrTreeDyn = m_idToTreeMap.begin();
    while(itrTreeDyn != m_idToTreeMap.end())
    {
        if(!itrTreeDyn->second->isValid)
        {
            delete itrTreeDyn->second;
            itrTreeDyn = m_idToTreeMap.erase(itrTreeDyn);
        }
        else
        {
            itrTreeDyn++;
        }
    }
    std::map<int,CrossBarMy*>::iterator itrCrossDyn = m_idToCrossBarMap.begin();
    while(itrCrossDyn != m_idToCrossBarMap.end())
    {
        if(!itrCrossDyn->second->isValid)
        {
            delete itrCrossDyn->second;
            itrCrossDyn = m_idToCrossBarMap.erase(itrCrossDyn);
        }
        else
        {
            itrCrossDyn++;
        }
    }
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

    /*
    float stickMaxAngleToVertical = curConfig.supportParaBar.structure.bar.trunk.maxBranchAngle;
    float trunckUpCircleR = curConfig.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth / 2;
    float treeDownBaseHeight = curConfig.supportParaBar.structure.connect.platform.height ;
    AnycubicSupport::TreeSupportConfig::ConnectTipType tipType = curConfig.supportParaBar.structure.connect.top.tipType;
    float biggerStickWidth = std::max(curConfig.supportParaBar.structure.bar.brunch.topWidth,curConfig.supportParaBar.structure.bar.brunch.botWidth);
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);
    float bottomBaseDownR = curConfig.supportParaBar.structure.connect.platform.radius;
    float bottomBaseSlotAngle = curConfig.supportParaBar.structure.connect.platform.slotAngle;
    float bottomBaseHeight = curConfig.supportParaBar.structure.connect.platform.height;
    float bottomBaseUpR = bottomBaseDownR - std::tan(Math3DHelper::angleToRadian(bottomBaseSlotAngle))*bottomBaseHeight;
    TreeSupportConfigMy::ConnectTipTypeMy connectType = (tipType==AnycubicSupport::TreeSupportConfig::VERTICAL) ?TreeSupportConfigMy::VERTICAL:TreeSupportConfigMy::PERPENDICULAR;
*/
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
            OpenMesh::Vec3d p1(pointCloud.pts[index].x,pointCloud.pts[index].y,pointCloud.pts[index].z);
            OpenMesh::Vec3d p2(pointCloud.pts[i].x,pointCloud.pts[i].y,pointCloud.pts[i].z);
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
        OpenMesh::Vec3d groupCenterP(0,0,0);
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
        std::vector<std::tuple<int,TreeMy*,OpenMesh::Vec3d>> mergeImfV;
        for(int k=0;k<indexDistances.size();k++)
        {



            int treeIndex = indexDistances[k].first;
            //int nearestTreeIndex = i;
            if(visitFlagVec[treeIndex])
                continue;
            TreeMy* & treeCur = treeVec[treeIndex];
            TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            OpenMesh::Vec3d mergePos;
            if(treeIndex == nearestTreeIndex)
            {
                mergePos = treeCenter->stickNode->point;
                mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //这个是中心支撑杆，支撑杆需要 stickNode 位置下移动
                continue;
            }


            OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
            float horizontalDis = Math3DHelper::distance(OpenMesh::Vec3d(upLinkDownP[0],upLinkDownP[1],0),OpenMesh::Vec3d(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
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
            bool isColl = collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePos,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
            if(isColl)
                continue;
            mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //多条支撑的 mergePos 可能是同一个位置，所以代码中需要做这种特殊考虑

        }
        if(mergeImfV.size() < 2) //只有当前中心支撑
            continue;
        //mergeImfV 从上到下排列
        std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele1,std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele2)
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
                OpenMesh::Vec3d mergePosTemp =  std::get<2>(mergeImfV[t]);
                OpenMesh::Vec3d upLinkDownP = treeTemp->leafNodeVec[0]->pre->point;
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
                bool isColl = collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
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
        OpenMesh::Vec3d centerTreeStickNodeP = treeCenter->stickNode->point;
        OpenMesh::Vec3d centerTreeTrunkDowmNodeP = treeCenter->jointPointVec[0]->point;
        for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
        {
            if(ele.second.size() >maxSizeTemp)
            {
                OpenMesh::Vec3d mergePosTemp = std::get<2>(mergeImfV[ ele.first] );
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
        OpenMesh::Vec3d supportTipCenter = treeCenter->leafNodeVec[0]->point;
        supportTipCenter[2] = 0;
        std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑

        std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
              {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                    TreeMy* & treeEle1 = std::get<1>(mergeImfV[ ele1] );
                    TreeMy* & treeEle2 = std::get<1>(mergeImfV[ ele2] );
                    OpenMesh::Vec3d supportTip1 = treeEle1->leafNodeVec[0]->point;
                    OpenMesh::Vec3d supportTip2 = treeEle2->leafNodeVec[0]->point;
                    supportTip1[2] = 0;
                    supportTip2[2] = 0;
                    return Math3DHelper::distance(supportTip1,supportTipCenter) < Math3DHelper::distance(supportTip2,supportTipCenter);
              });

        OpenMesh::Vec3d mergePos = std::get<2>(mergeImfV[ key ]);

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
                OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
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

//这个函数在release openMp 作用下哨岗模型运行这段函数运行了 24秒，需要优化性能。
bool TreeSupportLib::mergeTreeFast2(std::vector<TreeMy*>& treeVec)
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
    /*
    float stickMaxAngleToVertical = curConfig.supportParaBar.structure.bar.trunk.maxBranchAngle;
    float trunckUpCircleR = curConfig.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth / 2;
    float treeDownBaseHeight = curConfig.supportParaBar.structure.connect.platform.height ;
    AnycubicSupport::TreeSupportConfig::ConnectTipType tipType = curConfig.supportParaBar.structure.connect.top.tipType;
    float biggerStickWidth = std::max(curConfig.supportParaBar.structure.bar.brunch.topWidth,curConfig.supportParaBar.structure.bar.brunch.botWidth);
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);
    float bottomBaseDownR = curConfig.supportParaBar.structure.connect.platform.radius;
    float bottomBaseSlotAngle = curConfig.supportParaBar.structure.connect.platform.slotAngle;
    float bottomBaseHeight = curConfig.supportParaBar.structure.connect.platform.height;
    float bottomBaseUpR = bottomBaseDownR - std::tan(Math3DHelper::angleToRadian(bottomBaseSlotAngle))*bottomBaseHeight;
    TreeSupportConfigMy::ConnectTipTypeMy connectType = (tipType==AnycubicSupport::TreeSupportConfig::VERTICAL) ?TreeSupportConfigMy::VERTICAL:TreeSupportConfigMy::PERPENDICULAR;
*/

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
    std::vector<std::tuple<int,TreeMy*,OpenMesh::Vec3d>> mergeImfV;
    std::vector<int> sucTreeIndexV;
    //
    typedef struct _MergeData
    {
    public:
        int num;
        int nearestTreeIndex;
        OpenMesh::Vec3d mergePos;
        std::vector<int> treeIndexNeedMergeVec;
        std::vector<std::tuple<int,TreeMy*,OpenMesh::Vec3d>> mergeImfV;
    }MergeData;
    std::vector<MergeData> mergeDataVec;


    int cntIndex = 277;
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
            kdtree.radiusSearch(centerP,rSq,indexDistances);

            /*
            std::vector<double> disVec;
            for(int k=0;k<indexDistances.size();k++)
            {
                int index = (int)indexDistances[k].first;
                OpenMesh::Vec3d p1(pointCloud.pts[index].x,pointCloud.pts[index].y,pointCloud.pts[index].z);
                OpenMesh::Vec3d p2(pointCloud.pts[i].x,pointCloud.pts[i].y,pointCloud.pts[i].z);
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
            if(groupTemp.size() <2)
                continue;
            OpenMesh::Vec3d groupCenterP(0,0,0);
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
            mergeImfV.clear();
            for(int k=0;k<indexDistances.size();k++)
            {
                int treeIndex = indexDistances[k].first;
                //int nearestTreeIndex = i;
                if(visitFlagVec[treeIndex])
                    continue;
                TreeMy* & treeCur = treeVec[treeIndex];
                TreeMy* & treeCenter = treeVec[nearestTreeIndex];
                OpenMesh::Vec3d mergePos;
                if(treeIndex == nearestTreeIndex)
                {
                    mergePos = treeCenter->stickNode->point;
                    mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //这个是中心支撑杆，支撑杆需要 stickNode 位置下移动
                    continue;
                }
                if(mergeImfV.size() > 50)// indexDistances 存在容量为 1400多的数据量，严重影响速度，限定大小，但 nearestTreeIndex 需要加入到  mergeImfV
                //if(mergeImfV.size() > 100) //影响速度
                    continue;


                OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                float horizontalDis = Math3DHelper::distance(OpenMesh::Vec3d(upLinkDownP[0],upLinkDownP[1],0),OpenMesh::Vec3d(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
                float verticalOffset = std::tan(Math3DHelper::angleToRadian(45))*horizontalDis;
                if((upLinkDownP[2]- verticalOffset) <  treeCenter->jointPointVec[0]->point[2])//理想归并点在 中央支撑的trunck 下方
                    continue;
                mergePos = {treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],(upLinkDownP[2]- verticalOffset) };
                if((upLinkDownP[2]- verticalOffset) >  treeCenter->stickNode->point[2]) //理想归并点在 中央支撑的trunck 上方
                {
                    mergePos = treeCenter->stickNode->point;
                }
                //treeCur合并到中央支撑上去时对 stick进行碰撞检测
                float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
                float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
                float scale = treeCur->isAdaptivePara ? treeCur->upLinkScale : 1.f;
                bool isColl =  collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePos,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                if(isColl)
                    continue;
                mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //多条支撑的 mergePos 可能是同一个位置，所以代码中需要做这种特殊考虑，目前下述代码支持这种特殊情况

            }

            if(mergeImfV.size() < 2) //只有当前中心支撑
                continue;
            //以上获取到各个周围支撑合并到中央支撑时的  合并点 位置，接下来对合并点自上而下排序
            //mergeImfV 从上到下排列
            std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele1,std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele2)
                      {
                          return std::get<2>(ele1)[2] > std::get<2>(ele2)[2];
                      });
            std::map<int,std::vector<int>> mergePosMap;


            //mergeImfV排序过，按照归并点从上到下的顺序排序
            //mergeImfV 支持上下顺序中出现同一个位置重复的归并点
            for(int t=0;t<mergeImfV.size();t++) //找出每个关节点位置假定上方支撑都下移合并到同一个关节点，这个关节点上成功合并的支撑索引Vector
            {
                //std::vector<int> sucTreeIndexV;
                sucTreeIndexV.clear();
                bool isTryMergeSuc = true;
                for(int m=0;m<=t;m++)
                {
                    TreeMy* & treeTemp = std::get<1>(mergeImfV[m]);
                    OpenMesh::Vec3d mergePosTemp =  std::get<2>(mergeImfV[t]); //t序号是要合并的位置，m:[0,t]是要合并到t位置的树
                    OpenMesh::Vec3d upLinkDownP = treeTemp->leafNodeVec[0]->pre->point;
                    float scale = treeTemp->isAdaptivePara ? treeTemp->upLinkScale : 1.f;
                    if(nearestTreeId == treeTemp->treeId) //如果是当前中心支撑，且upLinkDownP 就是 mergePosTemp，即无需做进一步合并处理，则直接加入 sucTreeIndexV
                    {
                        //此处不能用 if(!treeTemp->isHasStick，因为这样的话每次外层循环重新一轮，即不论归并到哪个t位置，都会有 nearestTreeId == treeTemp->treeId的情况出现，然后nearestTreeId 支撑会被加入 sucTreeIndexV
                        //if(!treeTemp->isHasStick) //此处中心树可能是竖直的树，没有stick,所以 upLinkDownP，mergePosTemp是重合点，不需要计算，如果进入到 checkConeCollision，则会引起getAntiCollisionR 计算出 nan值。
                        if(std::abs(upLinkDownP[0]-mergePosTemp[0])<1e-6 && std::abs(upLinkDownP[1]-mergePosTemp[1])<1e-6  && std::abs(upLinkDownP[2]-mergePosTemp[2])<1e-6 )
                        {
                            //当 归并到 t=0 位置时，nearestTreeId支撑的 upLinkDownP如果刚巧是 mergePosTemp，即nearestTreeId树没有stick,且归并点就是 upLinkDownP位置，这时会引起后续的 checkConeCollision 异常，所以此处做这个处理
                            sucTreeIndexV.push_back(m);
                            continue;
                        }
                        // scale = treeTemp->isAdaptivePara ? treeTemp->wholeScale : 1.f;
                    }
                    //归并位置t>0时，nearestTreeId如果没有stick,那么会把 （upLinkDownP，mergePosTemp）变成 stick
                    bool isColl = collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);

                    if(!isColl)
                        sucTreeIndexV.push_back(m);
                    else if(nearestTreeId == treeTemp->treeId) //在当前归并到 t位置的尝试中，若中心支撑上下挪动 stick ，新的stick 与模型碰撞，则在这个 mergePosTemp位置不适合合并
                    {
                        isTryMergeSuc = false;
                        break;
                    }

                }
                if(isTryMergeSuc)
                {
                    int mergeTrunckNum = sucTreeIndexV.size();
                    mergePosMap[t] = std::move(sucTreeIndexV); //记录归并位置为t 时的归并结果,sucTreeIndexV中的值对应到 mergeImfV的索引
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
            TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            OpenMesh::Vec3d centerTreeStickNodeP = treeCenter->stickNode->point;
            OpenMesh::Vec3d centerTreeTrunkDowmNodeP = treeCenter->jointPointVec[0]->point;

            for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
            {
                if(ele.second.size() >maxSizeTemp)
                {
                    OpenMesh::Vec3d mergePosTemp = std::get<2>(mergeImfV[ ele.first] );
                    if(std::abs(centerTreeStickNodeP[0]-mergePosTemp[0])<1e-6 && std::abs(centerTreeStickNodeP[1]-mergePosTemp[1])<1e-6  && std::abs(centerTreeStickNodeP[2]-mergePosTemp[2])<1e-6 )
                    {
                        //可能存在周边树的理想归并点在中央树的trunck 上方，然后归并点下移到 中央树trunck 的上方点。
                        int treeIndexTemp = std::get<0>(mergeImfV[ele.first]);
                        if(treeIndexTemp != nearestTreeIndex)
                        {
                            TreeMy* & treeTemp = std::get<1>(mergeImfV[ele.first]);
                            DrawTreePara& paraTemp = drawTreeParaVec[ele.first];
                            DrawTreePara& paraCenter = drawTreeParaVec[nearestTreeIndex];
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR)
                            {
                                continue;
                            }
                            else
                            {
                                maxSizeTemp = ele.second.size();
                                key = ele.first;
                            }
                        }
                        else
                        {
                            maxSizeTemp = ele.second.size();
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
                            if(paraTemp.trunckUpCircleR > paraCenter.trunckUpCircleR)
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
            if(maxSizeTemp <= 0 ) //这个基本不会发生，因为其中至少有中央支撑，这根支撑使得 maxSizeTemp 至少为 1
            {
                std::cout<<"if(maxSizeTemp <= 0 ) i=="<<i <<std::endl;
                continue;
            }
            //TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            OpenMesh::Vec3d supportTipCenter = treeCenter->leafNodeVec[0]->point;
            supportTipCenter[2] = 0;
            std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑,   mergePosMap[key] 最合适的归并位置信息

            std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
                      {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                          TreeMy* & treeEle1 = std::get<1>(mergeImfV[ ele1] );
                          TreeMy* & treeEle2 = std::get<1>(mergeImfV[ ele2] );
                          OpenMesh::Vec3d supportTip1 = treeEle1->leafNodeVec[0]->point;
                          OpenMesh::Vec3d supportTip2 = treeEle2->leafNodeVec[0]->point;
                          supportTip1[2] = 0;
                          supportTip2[2] = 0;
                          return Math3DHelper::distance(supportTip1,supportTipCenter) < Math3DHelper::distance(supportTip2,supportTipCenter);
                      });

            OpenMesh::Vec3d mergePos = std::get<2>(mergeImfV[ key ]);         //mergeImfV排序过，按照归并点从上到下的顺序排序，key位置映射得到最初初始化时归并点在该位置的树的信息，从中得到归并点坐标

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
                OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                if(treeIndex == mergeData.nearestTreeIndex)
                {
                    if(std::abs(upLinkDownP[0]-mergeData.mergePos[0])<1e-6 && std::abs(upLinkDownP[1]-mergeData.mergePos[1])<1e-6  && std::abs(upLinkDownP[2]-mergeData.mergePos[2])<1e-6 )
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
            if(treeIndex != mergeData.nearestTreeIndex)
            {
                treeCur->mergeToTreeId = treeVec[mergeData.nearestTreeIndex]->treeId;
                treeCur->isMergeFrom = true;
                treeCur->isMergeTo= false;
                treeVec[mergeData.nearestTreeIndex]->isMergeFrom = false;
                treeVec[mergeData.nearestTreeIndex]->isMergeTo = true;
            }

            OpenMesh::Vec3d p1 = treeCur->stickNode->point;
            OpenMesh::Vec3d p2 = treeCur->stickNode->childNodeList[0]->point;
            if(std::abs(p1[0]-p2[0])<1e-6 && std::abs(p1[1]-p2[1])<1e-6  && std::abs(p1[2]-p2[2])<1e-6 )
            {
                p1 = p2;
                std::cout<<"zyl p1 p2 k=="<<k<<" i="<< i<<std::endl;
            }

        }

    }
    return true;

}

bool TreeSupportLib::mergeTreeFast(std::vector<TreeMy*>& treeVec)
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
    /*
    float stickMaxAngleToVertical = curConfig.supportParaBar.structure.bar.trunk.maxBranchAngle;
    float trunckUpCircleR = curConfig.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth / 2;
    float treeDownBaseHeight = curConfig.supportParaBar.structure.connect.platform.height ;
    AnycubicSupport::TreeSupportConfig::ConnectTipType tipType = curConfig.supportParaBar.structure.connect.top.tipType;
    float biggerStickWidth = std::max(curConfig.supportParaBar.structure.bar.brunch.topWidth,curConfig.supportParaBar.structure.bar.brunch.botWidth);
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);
    float bottomBaseDownR = curConfig.supportParaBar.structure.connect.platform.radius;
    float bottomBaseSlotAngle = curConfig.supportParaBar.structure.connect.platform.slotAngle;
    float bottomBaseHeight = curConfig.supportParaBar.structure.connect.platform.height;
    float bottomBaseUpR = bottomBaseDownR - std::tan(Math3DHelper::angleToRadian(bottomBaseSlotAngle))*bottomBaseHeight;
    TreeSupportConfigMy::ConnectTipTypeMy connectType = (tipType==AnycubicSupport::TreeSupportConfig::VERTICAL) ?TreeSupportConfigMy::VERTICAL:TreeSupportConfigMy::PERPENDICULAR;
*/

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
    std::vector<std::tuple<int,TreeMy*,OpenMesh::Vec3d>> mergeImfV;
    std::vector<int> sucTreeIndexV;
    //
    typedef struct _MergeData
    {
    public:
        int num;
        int nearestTreeIndex;
        OpenMesh::Vec3d mergePos;
        std::vector<int> treeIndexNeedMergeVec;
        std::vector<std::tuple<int,TreeMy*,OpenMesh::Vec3d>> mergeImfV;
    }MergeData;
    std::vector<MergeData> mergeDataVec;


    int cntIndex = 277;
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
            kdtree.radiusSearch(centerP,rSq,indexDistances);

            /*
            std::vector<double> disVec;
            for(int k=0;k<indexDistances.size();k++)
            {
                int index = (int)indexDistances[k].first;
                OpenMesh::Vec3d p1(pointCloud.pts[index].x,pointCloud.pts[index].y,pointCloud.pts[index].z);
                OpenMesh::Vec3d p2(pointCloud.pts[i].x,pointCloud.pts[i].y,pointCloud.pts[i].z);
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
            bool isGroundGroup = (groundTreeGroup.size()==0)?false:true;
            if(groupTemp.size() <2)
                continue;
            OpenMesh::Vec3d groupCenterP(0,0,0);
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
                OpenMesh::Vec3d mergePos;
                //中央支撑树自己合并到自己身上
                if(treeIndex == nearestTreeIndex)//周围树合并到中央支撑后，中央支撑的数据结构也需要做调整，改变内部的节点关系
                {
                    mergePos = treeCenter->stickNode->point;
                    mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //这个是中心支撑杆，支撑杆需要 stickNode 位置下移动
                    continue;
                }
                //if(mergeImfV.size() > 50)// indexDistances 存在容量为 1400多的数据量，严重影响速度，限定大小，但 nearestTreeIndex 需要加入到  mergeImfV
                   if(mergeImfV.size() > 50) //影响速度
                    continue;


                OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                float horizontalDis = Math3DHelper::distance(OpenMesh::Vec3d(upLinkDownP[0],upLinkDownP[1],0),OpenMesh::Vec3d(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
                float verticalOffset = std::tan(Math3DHelper::angleToRadian(45))*horizontalDis;
                if((upLinkDownP[2]- verticalOffset) <  treeCenter->jointPointVec[0]->point[2])//理想归并点在 中央支撑的trunck 下方
                    continue;
                mergePos = {treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],(upLinkDownP[2]- verticalOffset) };
                if((upLinkDownP[2]- verticalOffset) >  treeCenter->stickNode->point[2]) //理想归并点在 中央支撑的trunck 上方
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
            std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele1,std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele2)
                      {
                          return std::get<2>(ele1)[2] > std::get<2>(ele2)[2];
                      });
            std::map<int,std::vector<int>> mergePosMap;


            //mergeImfV排序过，按照归并点从上到下的顺序排序
            //mergeImfV 支持上下顺序中出现同一个位置重复的归并点
            for(int t=0;t<mergeImfV.size();t++) //找出每个关节点位置假定上方支撑都下移合并到同一个关节点，这个关节点上成功合并的支撑索引Vector
            {
                //std::vector<int> sucTreeIndexV;
                sucTreeIndexV.clear();
                bool isTryMergeSuc = true;
                for(int m=0;m<=t;m++)//想法是中央支撑也需要当做特殊的周围树进行归并操作
                {
                    TreeMy* & treeTemp = std::get<1>(mergeImfV[m]);
                    OpenMesh::Vec3d mergePosTemp =  std::get<2>(mergeImfV[t]); //t序号是要合并的位置，m:[0,t]是要合并到t位置的树
                    OpenMesh::Vec3d upLinkDownP = treeTemp->leafNodeVec[0]->pre->point;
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
                    bool isColl = collisionCheckHelpler.checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);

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
                        mergePosMap[t] = std::move(sucTreeIndexV); //记录归并位置为t 时的归并结果,sucTreeIndexV中的值对应到 mergeImfV的索引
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
            OpenMesh::Vec3d centerTreeStickNodeP = treeCenter->stickNode->point;
            OpenMesh::Vec3d centerTreeTrunkDowmNodeP = treeCenter->jointPointVec[0]->point;

            for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
            {
                if(ele.second.size() >maxSizeTemp)
                {
                    OpenMesh::Vec3d mergePosTemp = std::get<2>(mergeImfV[ ele.first] );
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
                std::cout<<"if(maxSizeTemp <= 0 ) i=="<<i<<" maxSizeTemp=="<<maxSizeTemp <<std::endl;
                continue;
            }
            //TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            OpenMesh::Vec3d supportTipCenter = treeCenter->leafNodeVec[0]->point;
            supportTipCenter[2] = 0;
            std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑,   mergePosMap[key] 最合适的归并位置信息
            //treeIndexNeedMergeVec 中存在粗合并到细的可能性？？？
            std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
                      {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                          TreeMy* & treeEle1 = std::get<1>(mergeImfV[ ele1] );
                          TreeMy* & treeEle2 = std::get<1>(mergeImfV[ ele2] );
                          OpenMesh::Vec3d supportTip1 = treeEle1->leafNodeVec[0]->point;
                          OpenMesh::Vec3d supportTip2 = treeEle2->leafNodeVec[0]->point;
                          supportTip1[2] = 0;
                          supportTip2[2] = 0;
                          return Math3DHelper::distance(supportTip1,supportTipCenter) < Math3DHelper::distance(supportTip2,supportTipCenter);
                      });

            OpenMesh::Vec3d mergePos = std::get<2>(mergeImfV[ key ]);         //mergeImfV排序过，按照归并点从上到下的顺序排序，key位置映射得到最初初始化时归并点在该位置的树的信息，从中得到归并点坐标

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
                OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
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
                treeVec[mergeData.nearestTreeIndex]->isMergeFrom = false;
                treeVec[mergeData.nearestTreeIndex]->isMergeTo = true;
            }

            OpenMesh::Vec3d p1 = treeCur->stickNode->point;
            OpenMesh::Vec3d p2 = treeCur->stickNode->childNodeList[0]->point;
            if(std::abs(p1[0]-p2[0])<1e-6 && std::abs(p1[1]-p2[1])<1e-6  && std::abs(p1[2]-p2[2])<1e-6 )
            {
                p1 = p2;
                std::cout<<"zyl p1 p2 k=="<<k<<" i="<< i<<std::endl;
            }

        }

    }
    return true;

}

bool TreeSupportLib::reinforceSingleTree(MyMesh& mesh,std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap,std::vector<TreeMy*>& reinforceTreeV)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceSingleTreeHeight = curConfig.configNew._reinforceSingleTreeHeight;
    std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>> crossBarDataVec;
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
    //std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>> crossBarDataVec;
    for(auto& tree:needReinforceTreeV)
    {
        TreeMy* reinforceTree;
        oneTreeHelper.reinforceSingleTree(mesh,tree,reinforceTree,crossBarDataVec);
        reinforceTreeV.push_back(reinforceTree);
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


    return true;
}
bool TreeSupportLib::connectTree(std::vector<TreeMy*>& treeVec,std::map<int,CrossBarMy*>& idToCrossBarMap)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort;
    float startHeight  = curConfig.configOld.supportParaBar.structure.cross.startHeight;
    float angle  = curConfig.configOld.supportParaBar.structure.cross.angle;
    float interval  = curConfig.configOld.supportParaBar.structure.cross.interval;
    float crossBarR  = curConfig.configOld.supportParaBar.structure.cross.width/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    float _connectTreeSearchR = TreeSupportConfigHelper::treeSupportConfig._connectTreeSearchR;

    std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>> crossBarDataVec;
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
            OpenMesh::Vec3d centerTrunckUpP = treeVec[centerTreeIndex]->stickNode->point;
            OpenMesh::Vec3d centerTrunckDowmP = treeVec[centerTreeIndex]->jointPointVec[0]->point;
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
                OpenMesh::Vec3d searchTrunckUpP = treeVec[searchIndex]->stickNode->point;
                OpenMesh::Vec3d searchTrunckDowmP = treeVec[searchIndex]->jointPointVec[0]->point;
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
                std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> crossLineVec;
                std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>> crossBarDataVecTemp;
                float curZ = downPosZ + startHeight;
                while(true)
                {//生成交叉crossbar
                    OpenMesh::Vec3d crossStartP1 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ};
                    OpenMesh::Vec3d crossEndP1 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ+crossBarHeight};
                    crossLineVec.emplace_back(crossStartP1,crossEndP1);
                    OpenMesh::Vec3d crossStartP2 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ+crossBarHeight};
                    OpenMesh::Vec3d crossEndP2 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ};
                    crossLineVec.emplace_back(crossStartP2,crossEndP2);
                    curZ += crossBarHeight + interval;
                    if( (curZ+crossBarHeight) > upPosZ)
                        break;

                }
                for(auto& line:crossLineVec)
                {//没有触碰模型的crossbar加入保存
                    bool isColl = collisionCheckHelpler.checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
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
            OpenMesh::Vec3d centerTrunckUpP = treeVec[centerTreeIndex]->stickNode->point;
            OpenMesh::Vec3d centerTrunckDowmP = treeVec[centerTreeIndex]->jointPointVec[0]->point;
            int cnt = 0;
            for(int k=0;k<indexDistances.size();k++)
            {
                int searchIndex = (int)indexDistances[k].first;
                if((searchIndex == centerTreeIndex) )
                {
                    cnt++;
                    continue;
                }
                if(connectNumVec[searchIndex] >=3) //一根支撑不超过 4次连接
                {
                    cnt++;
                    continue;
                }
                OpenMesh::Vec3d searchTrunckUpP = treeVec[searchIndex]->stickNode->point;
                OpenMesh::Vec3d searchTrunckDowmP = treeVec[searchIndex]->jointPointVec[0]->point;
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
                std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> crossLineVec;
                std::vector<std::tuple<int,OpenMesh::Vec3d,int,OpenMesh::Vec3d>> crossBarDataVecTemp;
                float curZ = downPosZ + startHeight;
                while(true)
                {
                    OpenMesh::Vec3d crossStartP1 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ};
                    OpenMesh::Vec3d crossEndP1 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ+crossBarHeight};
                    crossLineVec.emplace_back(crossStartP1,crossEndP1);
                    OpenMesh::Vec3d crossStartP2 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ+crossBarHeight};
                    OpenMesh::Vec3d crossEndP2 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ};
                    crossLineVec.emplace_back(crossStartP2,crossEndP2);
                    curZ += crossBarHeight + interval;
                    if( (curZ+crossBarHeight) > upPosZ)
                        break;
                }
                for(auto& line:crossLineVec)
                {
                    bool isColl = collisionCheckHelpler.checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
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
bool TreeSupportLib::getSupportPoint(std::vector<std::pair<QVector3D,int>>& lowestVertSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestVertAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceNoImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& supportAreaSupportPointV)
{
    lowestVertSupportPointV = tipSearchHelpler.m_lowestVertSupportPointV;
    lowestLineSupportPointV = tipSearchHelpler.m_lowestLineSupportPointV;
    lowestVertAroundSupportPointV = tipSearchHelpler.m_lowestVertAroundSupportPointV;
    lowestLineAroundSupportPointV = tipSearchHelpler.m_lowestLineAroundSupportPointV;
    lowestFaceImpendencySupportPointV = tipSearchHelpler.m_lowestFaceImpendencySupportPointV;
    lowestFaceNoImpendencySupportPointV = tipSearchHelpler.m_lowestFaceNoImpendencySupportPointV;
    supportAreaSupportPointV = tipSearchHelpler.m_supportAreaSupportPointV;
    return true;
}
bool TreeSupportLib::executeAutoSupport(AnycubicSupport::EntityList& supportTriOut)
{
    if(m_meshMap.find(MAIN_MESH) == m_meshMap.end())
        return false;
    MyMesh& mesh = m_meshMap[MAIN_MESH];
    return executeAutoSupport2(mesh, MAIN_MESH,supportTriOut);
}
bool TreeSupportLib::executeAutoAddSupport(EntityList& entityList)
{
    if(m_meshMap.find(MAIN_MESH) == m_meshMap.end())
        return false;
    MyMesh& mesh = m_meshMap[MAIN_MESH];
    return executeAutoAddSupport(mesh, MAIN_MESH,entityList);
}
bool TreeSupportLib::executeAutoAddSupport(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList)
{
    start_timer();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;

    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;


    std::vector<SupportTip> supportTipV; //把支撑点抽取到类中做成员变量，其他使用地方用id索引，这样设计会更合理，目前是 m_supportTipDescV 做成员变量
    std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;
    VertLineFaceRelation spaceRelation;
    tipSearchHelpler.samplingTips(mesh,true, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,supportTipV,supportTipDescV,spaceRelation); //spaceRelation 与m_spaceRelatio 有着相同的数据
    std::vector<SupportTip> supportTipVFilter;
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
    end_timer("executeAutoAddSupport addNewTips ===");

    TreeEntityList treeEntityListFilter;
    std::vector<TreeMy*> treeVec;
    std::vector<QVector3D> treeLinePoint;


#pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipVFilter.size();i++)
    {
        SupportTip& supportTip = supportTipVFilter[i];
        if(supportTip.tipId == 24
            )
        {
            supportTip.tipId = supportTip.tipId ;
        }
        TreeMy* tree;
        //if(i==1) continue;
        {
            TreeEntity supportTreeTri;
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;
            int res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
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
                OpenMesh::Vec3d newBottomPt;
                bool checkRes = false;
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
                if( !checkRes)
                {
#pragma omp critical(noConcurrentArea)
                    {
                        treeVec.push_back(tree);
                    }
                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
#pragma omp critical(noConcurrentArea)
                        {
                            treeVec.push_back(tree);
                        }
                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool adjustRes = adjustTrunck(mesh,tree,para);
                            if(adjustRes)
                            {
#pragma omp critical(noConcurrentArea)
                                {
                                    treeVec.push_back(tree);
                                }
                            }
                            else
                            {
                                tree->isValid = false;

                                drawHelper.drawTree(tree,para,supportTreeTri);
                                drawHelper.drawTreeLine(tree, treeLinePoint);
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                            }
                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTree(tree,para,supportTreeTri);
                            drawHelper.drawTreeLine(tree, treeLinePoint);
                            treeEntityListFilter.push_back(std::move(supportTreeTri));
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
    end_timer("executeAutoAddSupport create tree ===");

    mergeTreeFast(treeVec);

    end_timer("executeAutoAddSupport merge tree ===");

    //test
    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);
        drawHelper.drawTree(tree,para,supportTreeTri);
        drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
    }
    drawHelper.writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_add.obj");



    std::vector<TreeMy*> treeConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            treeConnectVec.push_back(tree);
        }
    }
    std::map<int,CrossBarMy*> idToCrossBarMap;
    connectTree(treeConnectVec,idToCrossBarMap);
    if(isReinforceSingleTreeEnable)
    {
        std::vector<TreeMy*> reinforceTreeV;
        reinforceSingleTree(mesh,m_treeConnectVec,m_idToCrossBarMap,reinforceTreeV);
        //std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
    }

    drawHelper.drawConnectBranch(idToCrossBarMap, crossBarEntityList);
    for(auto& ele:idToCrossBarMap)
    {
        m_idToCrossBarMap[ele.first] = ele.second;
    }
    end_timer("executeAutoAddSupport connect tree ===");

    drawHelper.writeCrossBarEntityList(crossBarEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList_add.obj");


    std::copy(treeConnectVec.begin(),treeConnectVec.end(), std::back_inserter(m_treeConnectVec) );
    if(curConfig.configOld.supportParaBase.enabled){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            OpenMesh::Vec3d bot;
            if(tree->isGroundTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
    }
    end_timer("executeAutoAddSupport generateSupportBase ===");

    drawHelper.writeSupportBase(baseTriGeo,"E:\\zyl\\modelData\\supportModelData\\outputData\\baseTrianglesEntity_add.obj");


    return true;
}


bool TreeSupportLib::isShortFilter(TreeMy* tree)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float shortSupportLength = curConfig.configOld.supportParaBar.structure.filter.shortSupportLength;
    bool filterShortFlag = curConfig.configOld.supportParaBar.structure.filter.filterShort;

    OpenMesh::Vec3d botP = tree->bottomPointVec[0]->point;
    OpenMesh::Vec3d upP = tree->supportTip.point;
    float height = upP[2] - botP[2];
    //落平台，非局部最低性质的点，太短的会被过滤
    if(filterShortFlag && height < shortSupportLength && !tree->isGroundTree && !( tree->supportTip.attr == LOWEST_VERT_POINT || tree->supportTip.attr == LOWEST_FACE_POINT || tree->supportTip.attr == LOWEST_LINE_POINT ))
    {
        return true;
    }
    return false;
}

bool TreeSupportLib::executeAutoSupport2(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList)
{
     //HoleRecogniseLib_BasicLogging::BasicLogging::instance();

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool isReinforceSingleTreeEnable = curConfig.configNew._isReinforceSingleTreeEnable;
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    bool isOnlyNeedGroundTree = curConfig.configNew._isOnlyNeedGroundTree;

    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    BasicLogging::instance();
    tipSearchHelpler.initTreeSupportSearchTip(&collisionCheckHelpler);
    drawHelper.initTreeSupportDrawHelper(&tipSearchHelpler);

    //std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVV;
    //std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVV;
   // std::vector<OpenMesh::VertexHandle> supportVertV;
    //std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVV;
    //std::vector<LowestFaceAreaDescribe> supportLowestFaceDesV;

    tipSearchHelpler.searchSupportArea(mesh,type ,m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV);
    processManeger.finishSearchSupportArea();
    std::vector<SupportTip> supportTipV;
    std::cout<<"start sampling == " <<std::endl;

    //std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;
    //VertLineFaceRelation spaceRelation;
    tipSearchHelpler.samplingTips(mesh,false, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,supportTipV,m_supportTipDescV,m_spaceRelation);

    for(auto& supportTipTemp:supportTipV) //调整数据结构测是尝试性代码
    {
        m_idToSupportTipMap[supportTipTemp.tipId] = supportTipTemp;
    }
    for(auto& supportTipDesc:m_supportTipDescV)
    {
        m_supportTipDesc2V.emplace_back(supportTipDesc.first,supportTipDesc.second.tipId);
    }
    processManeger.finishSamplingPoint();


    std::cout<<"supportTipV.size == "<< supportTipV.size() <<std::endl;


    //test
    /*
    std::vector<QVector3D> pointVec;

    for(auto& supportTip:supportTipV)
    {
        pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceTipPoint.obj");
    */


    std::vector<QVector3D> treeLinePoint;

    int cnt =0;
    int cntsuc = 0;
    int cntfail = 0;
    TreeEntityList treeEntityListFilter;
    std::vector<TreeMy*> treeVec;

    std::cout<<"supportTipV.size 22 == "<< supportTipV.size() <<std::endl;
    start_timer();

    #pragma omp parallel for num_threads(5) schedule(dynamic,100)
    for(int i=0;i<supportTipV.size();i++)
    {
        SupportTip& supportTip = supportTipV[i];
        if(supportTip.tipId == 127 || supportTip.tipId == 126 || supportTip.tipId == 129
            || supportTip.tipId == 160
            || supportTip.tipId == 159
            || supportTip.tipId == 162
            || supportTip.tipId == 167

            )
        {
            supportTip.tipId = supportTip.tipId ;
        }
        TreeMy* tree;
        //if(i==1) continue;
        cnt++;
        {
            TreeEntity supportTreeTri;
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            bool isDecreaseAntiCollision = false;
            int res = oneTreeHelper.createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale);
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
                tree->supportTip = supportTip; //成功了的支撑点存放入 tree中
                tree->supportId = supportTip.tipId;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                //treeVec.push_back(tree);

                cntsuc++;
                DrawTreePara para;
                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                OpenMesh::Vec3d newBottomPt;
                bool checkRes = false;
                checkRes = oneTreeHelper.checkVerticalTrunckCollision(mesh,isDecreaseAntiCollision,tree, para,filterType,newBottomPt) ;
                if( !checkRes)
                {
                    #pragma omp critical(noConcurrentArea)
                    {
                        OpenMesh::Vec3d tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                        tipNormal.normalize();
                        supportTip.normnal = tipNormal;
                        if(!isShortFilter(tree))
                        {
                            treeVec.push_back(tree);

                        }
                    }
                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        #pragma omp critical(noConcurrentArea)
                        {

                            OpenMesh::Vec3d tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                            tipNormal.normalize();
                            supportTip.normnal = tipNormal;
                            if(!isShortFilter(tree))
                                treeVec.push_back(tree);
                        }
                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool adjustRes = adjustTrunck(mesh,tree,para);
                            if(adjustRes)
                            {
                                #pragma omp critical(noConcurrentArea)
                                {

                                    OpenMesh::Vec3d tipNormal = tree->leafNodeVec[0]->pre->point - tree->leafNodeVec[0]->point;
                                    tipNormal.normalize();
                                    supportTip.normnal = tipNormal;
                                    if(!isShortFilter(tree))
                                        treeVec.push_back(tree);
                                }
                            }
                            else
                            {
                                tree->isValid = false;

                                drawHelper.drawTree(tree,para,supportTreeTri);
                                drawHelper.drawTreeLine(tree, treeLinePoint);
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                            }
                        }
                        else
                        {
                            tree->isValid = false;

                            drawHelper.drawTree(tree,para,supportTreeTri);
                            drawHelper.drawTreeLine(tree, treeLinePoint);
                            treeEntityListFilter.push_back(std::move(supportTreeTri));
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
    processManeger.finishSupportGenerate();

    end_timer("ctreat tree time ===");
    start_timer();
    if(isOnlyNeedGroundTree) //只生成落平台的支撑
    {
        std::vector<TreeMy*> treeVecTemp;
        for(auto& tree:treeVec)
        {
            if(tree->isGroundTree)
            {
                treeVecTemp.push_back(tree);
            }
        }
        treeVec = treeVecTemp;
    }

    mergeTreeFast(treeVec);
    //mergeTree(treeVec);//
    end_timer("mergeTree  time  ===");

    processManeger.finishMergeTree();


    tipSearchHelpler.calTipThickness(mesh,supportTipV);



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
    drawHelper.writeTreeEntityList(treeEntityListTest,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTest.obj");
*/

    start_timer();
    if(crossBarEnable)
    {
        connectTree(m_treeConnectVec,m_idToCrossBarMap);
    }
    end_timer("connectTree  time ===");
    if(isReinforceSingleTreeEnable)
    {
        std::vector<TreeMy*> reinforceTreeV;
        reinforceSingleTree(mesh,m_treeConnectVec,m_idToCrossBarMap,reinforceTreeV);
        std::copy(reinforceTreeV.begin(),reinforceTreeV.end(), std::back_inserter(treeVec) );
    }

    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
            drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTree(tree,para,supportTreeTri);
        drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));

    }


    drawHelper.writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    //MeshCommonArg::writePoints( treeLinePoint,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    end_timer("write supportMesh.obj  ===");



    processManeger.finishMergeTree();

    //CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(m_idToCrossBarMap, crossBarEntityList);
    drawHelper.writeCrossBarEntityList(crossBarEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");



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


    OpenMesh::Vec3d trunckPos = treeTest->jointPointVec[0]->point;
    QVector3D trunckPosQ(trunckPos[0] + 2,trunckPos[1] + 2,trunckPos[2]);
    OneTreeMoveHandleEntity entityOut;
    moveTreeConeNodeByHandle(MAIN_MESH,treeTest->treeId,nodeId,trunckPosQ,entityOut);
*/

/*
    int verticalMoveNodeId = treeTest->stickNode->nodeId;
    OpenMesh::Vec3d trunckPos = treeTest->stickNode->point;
    QVector3D trunckPosQ(trunckPos[0],trunckPos[1],trunckPos[2]-4);
    OneTreeMoveHandleEntity entityOut;
    moveTreeSphereNodeByHandle(treeTest->treeId,verticalMoveNodeId, trunckPosQ, entityOut);
*/

/*
    end_timer("deleteOneTree  time ===");
    std::map<int,TreeMy*> idToTreeMap;
    TreeEntityList treeEntityListTemp;
    drawHelper.drawAllTree(m_idToTreeMap,treeEntityListTemp);
    drawHelper.writeTreeEntityList(treeEntityListTemp,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshDeleOnetree.obj");
*/





    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    if(curConfig.configOld.supportParaBase.enabled){
        ACSlicer::SupportBase supportBase(curConfig.configOld.supportParaBase, &collisionCheckHelpler);
        vector<QVector3D> bottomPoints;
        for(auto& tree:m_treeConnectVec)
        {
            OpenMesh::Vec3d bot;
            if(tree->isGroundTree)
            {
                bot = tree->bottomPointVec[0]->point;
                bottomPoints.emplace_back(bot[0],bot[1],bot[2]);
            }
        }

        supportBase.generateSupportBase(mesh,bottomPoints,baseTriGeo);
    }
    processManeger.finishBaseGenerate();


    drawHelper.writeSupportBase(baseTriGeo,"E:\\zyl\\modelData\\supportModelData\\outputData\\baseTrianglesEntity.obj");




/*

    drawHelper.writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityList(treeEntityListFilter,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter.obj");

    MeshCommonArg::writePoints( treeLinePoint,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode3_PointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail33_errorCode3_PointVec.obj");

    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode1_PointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail11_errorCode1_PointVec.obj");
*/


/*  //test
    GeomTriangles coneTest;
    QList<GeomTriangle> originModelTest;
    MyMesh meshConeTestmesh;
    GeomTriangle geoTriTest;
    drawCone( 2,OpenMesh::Vec3d(1,5,2),1, OpenMesh::Vec3d(4,6,10),10,coneTest);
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
    MeshCommonArg::write(meshConeTestmesh,"E:\\zyl\\modelData\\supportModelData\\outputData\\meshConeTestMesh.stl");
*/



    processManeger.argSucessEnd();

    for(int i=0;i<oneTreeHelper.m_errcodeTipIdVec.size();i++)
    {
        //qDebug()<<"zyl failTip tipId=="<<oneTreeHelper.m_errcodeTipIdVec[i].first <<" errorCode=="<< oneTreeHelper.m_errcodeTipIdVec[i].second;
    }

    drawHelper.testDrawPartSphere();

    return true;
}

bool TreeSupportLib::executeAutoSupport3(MyMesh& mesh,GeomTrianglesType type,EntityList& entityList)
{
    BasicLogging::instance();
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVV;
    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVV;
    std::vector<OpenMesh::VertexHandle> supportVertV;
    std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVV;
    std::vector<LowestFaceAreaDescribe> supportLowestFaceDesV;
    tipSearchHelpler.searchSupportArea(mesh,type ,supportFaceVV,supportEdgeVV,supportVertV,supportLowestFaceVV,supportLowestFaceDesV);
    std::vector<SupportTip> supportTipV;

    tipSearchHelpler.samplingTips(mesh,false, m_supportFaceVV,m_supportEdgeVV,m_supportVertV,m_supportLowestFaceVV,m_supportLowestFaceDesV,supportTipV,m_supportTipDescV,m_spaceRelation);

    //test
    std::vector<QVector3D> pointVec;

    for(auto& supportTip:supportTipV)
    {
        pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }


    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceTipPoint.obj");



    std::vector<QVector3D> treeLinePoint;

    int cnt =0;
    int cntsuc = 0;
    int cntfail = 0;
    TreeEntityList treeEntityListFilter;
    std::vector<TreeMy*> treeVec;

    TreeMy* tree;
    for(auto& supportTip:supportTipV)
    {
        cnt++;
        if(cnt==3)
            cnt =cnt;
        // if(cnt > 0 && cnt <= 55)
        // if(cnt > 0 && cnt <= 10)
        // if(cnt > 0 && cnt <= 3) //序号cnt,关闭一些明显正常的支撑，集中暴露有问题的支撑
        // if(cnt > 0 && cnt <= 1)
        //  if(cnt > 1 && cnt <= 2)
        {
            TreeEntity supportTreeTri;
            bool isAdaptivePara = false;
            float scale = 1.f;
            float upLinkScale = 1.f;
            int res = oneTreeHelper.createOneTree(mesh,false,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(res == CREATETREE_SUC)
            {
                tree->supportTip = supportTip;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                treeVec.push_back(tree);
                float trunckHeight =  tree->stickNode->point[2] - tree->jointPointVec[0]->point[2];
                float trunckLen = Math3DHelper::distance( tree->stickNode->point, tree->jointPointVec[0]->point );

                cntsuc++;
                DrawTreePara para;
                drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);

                int filterType = -1;
                OpenMesh::Vec3d newBottomPt;
                if(!oneTreeHelper.checkVerticalTrunckCollision(mesh,false,tree, para,filterType,newBottomPt))
                {
                    drawHelper.drawTree(tree,para,supportTreeTri);
                    drawHelper.drawTreeLine(tree, treeLinePoint);
                    treeEntityList.push_back(std::move(supportTreeTri));

                    if(false && (cnt == 3387))
                    {
                        isAdaptivePara = false;
                        scale = 1.0f;
                        int res = oneTreeHelper.createOneTree(mesh,false,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                    }

                    TreeEntityList treeEntityListFilterTemp;
                    TreeEntityList treeEntityListFilterTemp2;
                    if( trunckHeight < 0.6f && trunckLen > 0.2f )
                    {
                        res = res;
                        //   createOneTree(mesh,supportTip,tree);
                        //  createOneTree(mesh,supportTip,tree);
                        //   createOneTree(mesh,supportTip,tree);
                        TreeEntity supportTreeTriTemp1;
                        drawHelper.drawTree(tree,para,supportTreeTriTemp1);
                        treeEntityListFilterTemp.push_back(std::move(supportTreeTriTemp1));
                        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportTreeTrunckHeightTooShort_";
                        pathTemp += QString::number(cnt);
                        pathTemp += ".obj";
                        //writeTreeEntityList(treeEntityListFilterTemp,pathTemp.toStdString());

                    }
                    OpenMesh::Vec3d dir = tree->stickNode->point - tree->jointPointVec[0]->point;
                    dir.normalize();
                    OpenMesh::Vec3d dirVertical(0,0,1);
                    float value = Math3DHelper::dotProduct(dirVertical,dir);
                    float cosValueTemp = std::cos(Math3DHelper::angleToRadian(8));
                    if(  (cnt == 2)||  (cnt == 4))
                    {
                        isAdaptivePara = false;
                        scale = 1.0f;
                        // int res = createOneTree(mesh,supportTip,tree,isAdaptivePara,scale);
                    }

                    if(value < cosValueTemp)
                    {
                        TreeEntity supportTreeTriTemp1;
                        drawHelper.drawTree(tree,para,supportTreeTriTemp1);
                        treeEntityListFilterTemp2.push_back(std::move(supportTreeTriTemp1));
                        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportTreeDownLink_NoVertical_";
                        pathTemp += QString::number(cnt);
                        pathTemp += ".obj";
                        drawHelper.writeTreeEntityList(treeEntityListFilterTemp2,pathTemp.toStdString());
                    }

                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        drawHelper.calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
                        drawHelper.drawTree(tree,para,supportTreeTri);
                        drawHelper.drawTreeLine(tree, treeLinePoint);
                        treeEntityList.push_back(std::move(supportTreeTri));
                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_VERT_AROUND_POINT || supportTip.attr == LOWEST_LINE_AROUND_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool adjustRes = adjustTrunck(mesh,tree,para);
                            if(adjustRes)
                            {
                                drawHelper.drawTree(tree,para,supportTreeTri);
                                drawHelper.drawTreeLine(tree, treeLinePoint);
                                treeEntityList.push_back(std::move(supportTreeTri));
                            }
                            else
                            {
                                drawHelper.drawTree(tree,para,supportTreeTri);
                                drawHelper.drawTreeLine(tree, treeLinePoint);
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                            }
                        }
                        else
                        {
                            drawHelper.drawTree(tree,para,supportTreeTri);
                            drawHelper.drawTreeLine(tree, treeLinePoint);
                            treeEntityListFilter.push_back(std::move(supportTreeTri));
                        }

                    }


                }



            }
            else
            {
                cntfail++;
                res = res;
                std::vector<QVector3D> pointVecTemp;
                pointVecTemp.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportTipFail_";
                pathTemp += QString::number(cnt);
                pathTemp += ".obj";
                //MeshCommonArg::writePoints( pointVecTemp,pathTemp.toStdString());

                BasicLogging::instance();
               // qDebug()<<"cnt=="<<cnt<<"res=="<<res;
                if(false && (cnt == 3))
                {
                    bool res1 = oneTreeHelper.createOneTree(mesh,false,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                    res1 = oneTreeHelper.createOneTree(mesh,false,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                    res1 = oneTreeHelper.createOneTree(mesh,false,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                    res1 = res1;

                }
            }
        }
    }



    drawHelper.writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    drawHelper.writeTreeEntityList(treeEntityListFilter,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter.obj");

    MeshCommonArg::writePoints( treeLinePoint,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode3_PointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail33_errorCode3_PointVec.obj");

    MeshCommonArg::writePoints( oneTreeHelper.m_CreateTreeFail_errorCode1_PointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail11_errorCode1_PointVec.obj");



    /*  //test
    GeomTriangles coneTest;
    QList<GeomTriangle> originModelTest;
    MyMesh meshConeTestmesh;
    GeomTriangle geoTriTest;
    drawCone( 2,OpenMesh::Vec3d(1,5,2),1, OpenMesh::Vec3d(4,6,10),10,coneTest);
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
    MeshCommonArg::write(meshConeTestmesh,"E:\\zyl\\modelData\\supportModelData\\outputData\\meshConeTestMesh.stl");
*/




    return true;
}



//寻找的线中可能包含最低点，需要后续做过滤


///////////////生成支撑

//改函数名字，不容易理解
bool TreeSupportLib::adjustTrunck(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para)
{
    if(tree->isGroundTree)
        return false;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;

    OpenMesh::Vec3d trunckUpPoint = tree->stickNode->point;
    OpenMesh::Vec3d  trunckDowmCenter{trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
    OpenMesh::Vec3d verticalDir(0,0,-1);
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> roundLineVec;
    int type = -1;
    OpenMesh::Vec3d newBottomPt;
    NodeMy* curNode = tree->stickNode;
    OpenMesh::Vec3d upLinkUpPos;
    OpenMesh::Vec3d linkDir;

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
    for(float r=0.1;r<1.0f;r+=0.1)
    {
        Math3DHelper::getRoundLine(tree->stickNode->point,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort,roundLineVec);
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
               bool isUpLinkCollision = collisionCheckHelpler.checkConeDoubleCollisionWithError(upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port);
               if(!isUpLinkCollision)
               {
                   return true; //微调成功，tree数据已经更新
               }
            }

        }

    }
    return false;
}


////////////////////////////手动支撑

bool TreeSupportLib::addTreeByHandle(bool isPreview, QVector3D point, int faceIndex, GeomTrianglesType meshType, AnycubicSupport::OneTreeCreateHandleEntity& oneTreeCreateHandleEntityOut)
{
    return handlerSupportHelper.addTreeByHandle( isPreview,  point,  faceIndex, meshType,  oneTreeCreateHandleEntityOut);
}
bool TreeSupportLib::addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList)
{
    return handlerSupportHelper.addCrossBarByHandle( isPreview, startTreeId, endTreeId, startPoint, endPoint, crossBarEntityList);

}
//批量删除支撑，底阀的接口
//newPos 水平方向的位置，水平方向上移动
//treeId 必须是中央支撑树
bool TreeSupportLib::moveTreeConeNodeByHandle(GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos, OneTreeMoveHandleEntity& entityOut)
{
    return handlerSupportHelper.moveTreeConeNodeByHandle( meshType, treeId, coneNodeId, newPos,  entityOut);
}

//需要检查移动没有超出 trunck 的高度范围
bool TreeSupportLib::moveCrossBarByHandle(int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList)
{
    return handlerSupportHelper.moveCrossBarByHandle( crossBarId, startPoint, endPoint, crossBarEntityList);

}
bool TreeSupportLib::deleteCrossBarByHandle(std::vector<int> crossBarId)
{
    return handlerSupportHelper.deleteCrossBarByHandle(crossBarId);

}
//移动link顶端的 支撑点位置，移动link 会影响到整颗树的粗细形态，从而间接导致crossbar 与树支撑的trunck 不协调，这个问题以后看情况优化，
//目前简单处理，只重新生成树，crossbar 保留以前一样的，所以不做更新，支撑锚点与支撑区域的空间关系也不做考虑，否则逻辑会非常复杂。
bool TreeSupportLib::moveSupportTipNodeByHandle(int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut)
{
    return handlerSupportHelper.moveSupportTipNodeByHandle( treeId,  newPos,  entityOut);
}
//只能上下方向移动,可以移动 trunck的up，dowm关节，stick与link的连接关节
bool TreeSupportLib::moveTreeSphereNodeByHandle(int treeId,int sphereNodeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut)
{
    return handlerSupportHelper.moveTreeSphereNodeByHandle( treeId, sphereNodeId,  newPos,  entityOut);

}
bool TreeSupportLib::deleteOneTree(TreeMy* tree)
{
    return handlerSupportHelper.deleteOneTree( tree);

}
bool TreeSupportLib::deleteOnePreviewTempTree(TreeMy* tree)
{
    return handlerSupportHelper.deleteOnePreviewTempTree( tree);

}
bool TreeSupportLib::delTreeByHandle(std::vector<int> coneNodeIdVec,std::vector<int>& deleteTreeVec,std::vector<int>& deleteCrossbarVec)
{
    return handlerSupportHelper.delTreeByHandle( coneNodeIdVec, deleteTreeVec,deleteCrossbarVec);

}
//合并树状态下，可能删除的是一个分叉，其余情况删除的是整颗树，或者整颗归并树
bool TreeSupportLib::delTreeByHandle(int coneNodeId,std::vector<int>& deleteTreeVec,std::vector<int>& deleteCrossbarVec)
{
    return handlerSupportHelper.delTreeByHandle( coneNodeId, deleteTreeVec,deleteCrossbarVec);

}
bool TreeSupportLib::getTreeFeature(int treeId,TreeFeature& treeFeature)
{
    return handlerSupportHelper.getTreeFeature( treeId,treeFeature);
}

using namespace nlohmann;
    struct TypeTest1
    {
    int t=5;
        int i=9;
    int m = 6;

    };
    enum EnumTest{
        atr1 = 10,
        atr2 = 1

    };
    struct TypeTest2
    {
        EnumTest enumTest1 = atr2;
        std::map<int,TypeTest1> test1V;
    };

    using namespace AnycubicSupport;

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfigNew,
                                                    _minLineLength,
                                                    _supportFacesMinArea,
                                                    _stickMaxHorizontalLength,
                                                    supportUpLinkUpWidth,
                                                    supportDownLinkDownWidth,
                                                    downLinkToFaceMinAngle,
                                                    _downLinkMaxDegrees,
                                                    _maxBranchNum,
                                                    _smallPillarHeight,
                                                    _smallPillarWidth,
                                                    _supportLowestFacesMinArea,
                                                    _upEmbDistanceScaleInDepth,
                                                    lowestFaceBorderOffset,
                                                    reinforceLowestLine,
                                                    _treeShrinkScale,
                                                    _minUpEmbDistanceInDepth,
                                                    reinforceSingleTreeMaxHorizontalDis,
                                                    _reinforceSingleTreeHeight,
                                                    _isReinforceSingleTreeEnable,
                                                    _isOnlyNeedGroundTree,
                                                    lowestFaceExpandOffset,
                                                    supportFaceExpandOffset,
                                                    minSupportUpLinkUpWidth
                                                    );
    namespace AnycubicSupport{

    NLOHMANN_JSON_SERIALIZE_ENUM( AnycubicSupport::TreeAttribute, {
                                                                  {NORMALTREE, 0},
                                                                  {RETROGRADE, 1},
                                                                  });

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(AnycubicSupport::TNode,
                                                    attribute,
                                                    id,
                                                    point
                                                    );


    NLOHMANN_JSON_SERIALIZE_ENUM( NodeArttibute, {
                                                 {LEAF_NODE, 0},
                                                 {LINK_NODE, 1},
                                                 {STICK_NODE, 2},
                                                 {TRUNCK_UP_NODE, 3},
                                                 {TRUNCK_DOWN_NODE, 4},
                                                 {BOTTOM_TO_GROUND_NODE, 5},
                                                 {BOTTOM_TO_MODEL_NODE, 6},
                                                 });
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(AnycubicSupport::TNodeConnect,
                                                    parentNodeId1,
                                                    childNodeId2
                                                    );


    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Tree,
                                                    id,
                                                    nodeMap,
                                                    connects,
                                                    treeAttribute,
                                                    configId,
                                                    isGroundTree,
                                                    isValid,
                                                    isAdaptivePara,
                                                    wholeScale,
                                                    retrogradeScale,
                                                    upLinkScale,
                                                    isHasStick,
                                                    isMergeFrom,
                                                    isMergeTo,
                                                    mergeToTreeId,
                                                    isSmallPillar,
                                                    isReinForceSingleTree,
                                                    lowestCrossBarH,
                                                    heighestCrossBarH,
                                                    supportTipId,
                                                    connectTreeSet,
                                                    upEmbedDistanceInPart);

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(CrossBar,
                                                    id,
                                                    startTreeId,
                                                    endTreeId,
                                                    startPoint,
                                                    endPoint,
                                                    configId
                                                   );

    NLOHMANN_JSON_SERIALIZE_ENUM( SupportTipAttr, {
                                                 {INIT_SUPPORT_TIP_ARR, 0},
                                                 {SUPPORT_FACE_POINT, 1},
                                                 {LOWEST_FACE_POINT, 2},
                                                 {LOWEST_LINE_POINT, 3},
                                                 {LOWEST_LINE_AROUND_POINT, 4},
                                                 {LOWEST_VERT_POINT, 5},
                                                 {LOWEST_VERT_AROUND_POINT, 6},
                                                 {LOWEST_FACE_POINT_Impendency, 7},
                                                 {LOWEST_FACE_POINT_NoImpendency, 8},
                                                 {REINFORCE_SINGLE_TREE_SUPPORTTIP, 9},
                                                 });
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(SupportTipImp,
                                                    point,
                                                    normnal,
                                                    faceIndex,
                                                    attr,
                                                    attrChild,
                                                    tipId
                                                    );





    NLOHMANN_JSON_SERIALIZE_ENUM( TreeSupportConfig::ConnectTipType, {
                                                                    {TreeSupportConfig::VERTICAL, 0},
                                                                    {TreeSupportConfig::PERPENDICULAR, 1},
                                                                    {TreeSupportConfig::PERPENDICULARASNEEDED, 2},
                                                                    });
    NLOHMANN_JSON_SERIALIZE_ENUM( TreeSupportConfig::CrossType, {
                                                                    {TreeSupportConfig::CROSSNONE, 0},
                                                                    {TreeSupportConfig::MST_METHOD, 1},
                                                                    {TreeSupportConfig::MIN2_METHOD, 2},
                                                                    {TreeSupportConfig::BORDER_METHOD, 3},
                                                                    });
    NLOHMANN_JSON_SERIALIZE_ENUM( TreeSupportConfig::CrossConnectType, {
                                                                    {TreeSupportConfig::CROSS_CONNECT, 0},
                                                                    {TreeSupportConfig::ALTERNATE_CONNECT, 1},
                                                                    });
    NLOHMANN_JSON_SERIALIZE_ENUM( TreeSupportConfig::LocateOnUpperSurfaceType, {
                                                                    {TreeSupportConfig::ALLOWLOCATE, 0},
                                                                    {TreeSupportConfig::AVOIDLOCATE, 1},
                                                                    });

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::BreakPoint,
                                                    enabled,
                                                    height,
                                                    width,
                                                    startHeight,
                                                    endHeight
                                                    );


    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::ConnectTop,
                                                    distanceInPart,
                                                    topWidth,
                                                    ballContact,
                                                    ballDiameter,
                                                    length,
                                                    tipType,
                                                    breakPoint
                                                    );


    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::ConnectBottom,
                                                    distanceInPart,
                                                    topWidth,
                                                    ballContact,
                                                    ballDiameter,
                                                    length,
                                                    breakPoint
                                                    );


    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::ConnectPlatform,
                                                    enabled,
                                                    height,
                                                    radius,
                                                    slotAngle
                                                    );


    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::Connection,
                                                    top,
                                                    bottom,
                                                    platform
                                                    );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::Brunch,
                                                    maxBrunchNum,
                                                    topWidth,
                                                    botWidth
                                                    );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::Trunk,
                                                    topWidth,
                                                    botWidth,
                                                    maxHeight,
                                                    heightType,
                                                    maxBranchAngle
                                                    );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::Bar,
                                                    polygonEdgeNumber,
                                                    brunch,
                                                    trunk
                                                    );


    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::CrossConnection,
                                                    enabled,
                                                    crossType,
                                                    connectType,
                                                    startHeight,
                                                    width,
                                                    angle,
                                                    interval
                                                    );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::BarFilter,
                                                    filterShort,
                                                    shortSupportLength,
                                                    scaleSupportOnMesh,
                                                    scaleSupportOnMeshMaxLength,
                                                    scale
                                                    );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::StructureBar,
                                                    connect,
                                                    bar,
                                                    cross,
                                                    locateSurfaceType,
                                                    filter
                                                    );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::SupportParaBar,
                                                    criticalAngle,
                                                    anchorDistance,
                                                    borderAnchorDistance,
                                                    borderOffset,
                                                    noSupportOffset,
                                                    reinforceLowestPts,
                                                    lowestAnchorDistance,
                                                    reinforceHeight,
                                                    structure
                                                    );
    NLOHMANN_JSON_SERIALIZE_ENUM( TreeSupportConfig::BasePlateType, {
                                                                       {TreeSupportConfig::RECTANGLE, 0},
                                                                       {TreeSupportConfig::CONVEX_HULL, 1},
                                                                       {TreeSupportConfig::MINIMUM_AREA, 2},
                                                                       {TreeSupportConfig::PROJECT_AREA, 3},
                                                      });

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig::SupportParaBase,
                                                    enabled,
                                                    offset,
                                                    height,
                                                    slotAngle,
                                                    type,
                                                    enableHoles,
                                                    holeRadius,
                                                    holeInterval,
                                                    holeEdgeNum,
                                                    projectHeight
                                                    );
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfig,
                                                    supportParaBar,
                                                    supportParaBar
                                                    );



    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeSupportConfigG,
                                                    configOld,
                                                    configNew
                                                        );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(SubConfigContainer,
                                                            configVec
                                                            );

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(SupportConfigGroup,
                                                        idToConfigMap,
                                                        configsContainer
                                                        );


    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TreeGroup,
                                                    treeMap,
                                                    crossBarMap,
                                                    supportTipMap,
                                                    config
                                                    );

    }


    //NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(AnycubicSupport::TreeGroup,treeMap,crossBarMap,supportTipMap);

    NLOHMANN_JSON_SERIALIZE_ENUM( EnumTest, {
                                             {atr1, 10},
                                             {atr2, 1},

                                             });
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TypeTest1,t,i,m);

    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(TypeTest2,enumTest1,test1V);

    std::string generateJson(AnycubicSupport::TreeGroup& treeDataOut)
    {

        json taskJson;
            //Tree test1 = treeDataOut.treeMap.begin()->second;

        taskJson["TreeGroup"] = treeDataOut;
        std::string jsonStr = taskJson.dump();
        int sizejson = jsonStr.length();
        std::cout << " generate json size ==" <<sizejson;
        return jsonStr;


    }
    void parseJson(std::string jsonStr, AnycubicSupport::TreeGroup& treeDataOut)
    {
        json taskJson;
        std::istringstream iss(jsonStr);
        iss >> taskJson;
        treeDataOut = taskJson["TreeGroup"];

    }

void generateJson4(AnycubicSupport::TreeGroup& treeDataOut)
{

    json taskJson;
        //Tree test1 = treeDataOut.treeMap.begin()->second;

    taskJson["TypeTest1"] = treeDataOut;
        std::string jsonStr = taskJson.dump();

    int sizejson = jsonStr.length();

        std::cout << " generate json size ==" <<sizejson;
     //std::string jsonStr = taskJson.template get<std::string>(); //这是要求json中的字段全是字符

        json taskJson2;
        /*
        std::istringstream iss(jsonStr);
        iss >> taskJson2;
        std::ofstream resultFiles("test.json",std::ios::trunc);
        resultFiles << std::setw(4) <<taskJson2 <<std::endl;
        */
       // std::istream istr();
        //istr << jsonStr;

        std::istringstream iss(jsonStr);
        iss >> taskJson2;
        //taskJson2.parse(jsonStr); //不能使用这个方法解析
        //taskJson2 = jsonStr; //不能使用这个方法解析
        //taskJson2.parse(jsonStr.begin(),jsonStr.end());
        std::ofstream resultFiles("test.json",std::ios::trunc);
        //resultFiles << std::setw(4) <<jsonStr <<std::endl;
        //resultFiles << std::setw(4) <<iss <<std::endl;
      resultFiles << std::setw(4) <<taskJson2 <<std::endl;

        AnycubicSupport::TreeGroup test22 = taskJson2["TypeTest1"];

        json taskJsonRead;
        std::ifstream readFile;
        readFile.open("test.json", ios::binary | ios::in);
        if (readFile.is_open())
        {
            readFile >> taskJsonRead;
             AnycubicSupport::TreeGroup test2 = taskJsonRead["TypeTest1"];
            test2 = test2;
        }
        readFile.close();

}

void generateJson3(AnycubicSupport::TreeGroup& treeDataOut)
{

        json taskJson;
        TypeTest2 test2;
        TypeTest1 test1;
        test2.test1V[2] = (test1);
        test2.test1V[4] = (test1);
        test2.test1V[1] = (test1);
        taskJson["TypeTest2"] = test2;
        std::string jsonStr = taskJson.dump();

        //std::string jsonStr = taskJson.template get<std::string>(); //这是要求json中的字段全是字符

        json taskJson2;
        /*
        std::istringstream iss(jsonStr);
        iss >> taskJson2;
        std::ofstream resultFiles("test.json",std::ios::trunc);
        resultFiles << std::setw(4) <<taskJson2 <<std::endl;
        */
        // std::istream istr();
        //istr << jsonStr;

        std::istringstream iss(jsonStr);
        iss >> taskJson2;
        //taskJson2.parse(jsonStr); //不能使用这个方法解析
        //taskJson2 = jsonStr; //不能使用这个方法解析
        //taskJson2.parse(jsonStr.begin(),jsonStr.end());
        std::ofstream resultFiles("test.json",std::ios::trunc);
        //resultFiles << std::setw(4) <<jsonStr <<std::endl;
        //resultFiles << std::setw(4) <<iss <<std::endl;
        resultFiles << std::setw(4) <<taskJson2 <<std::endl;

        TypeTest2 test22 = taskJson2["TypeTest2"];

        json taskJsonRead;
        std::ifstream readFile;
        readFile.open("test.json", ios::binary | ios::in);
        if (readFile.is_open())
        {
            readFile >> taskJsonRead;
            TypeTest2 test2 = taskJsonRead["TypeTest2"];
            test2 = test2;
        }
        readFile.close();

}
void generateJson2(AnycubicSupport::TreeGroup& treeDataOut)
{
        json taskJson;
        TypeTest2 test2;
        TypeTest1 test1;
        test2.test1V[2] = (test1);
        test2.test1V[4] = (test1);
        test2.test1V[1] = (test1);
        taskJson["TypeTest2"] = test2;

        std::ofstream resultFiles("test.json",std::ios::trunc);
        resultFiles << std::setw(4) <<taskJson <<std::endl;

        json taskJsonRead;
        std::ifstream readFile;
        readFile.open("test.json", ios::binary | ios::in);
        if (readFile.is_open())
        {
            readFile >> taskJsonRead;
            TypeTest2 test2 = taskJsonRead["TypeTest2"];
            test2 = test2;
        }
        readFile.close();

}


bool  TreeSupportLib::getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut)
{
    AnycubicSupport::TreeGroup treeDataOut;
    AnycubicSupport::SupportConfigGroup config;
    getTreeGroupsOld(treeDataOut,config);
    treeDataOut.config = config;
    TreeEntityList& treeEntityList = supportTriOut.treeEntityList;
    CrossBarEntityList& crossBarEntityList = supportTriOut.crossBarEntityList;
    GeomTriangles& baseTriGeo= supportTriOut.baseTriGeo;
    std::vector<TreeMy*> treeVec;
    for(auto& tree:m_idToTreeMap)
    {
        treeVec.push_back(tree.second);
    }
    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
        drawHelper.calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTree(tree,para,supportTreeTri);
        treeEntityList.push_back(std::move(supportTreeTri));

    }

    //CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(m_idToCrossBarMap, crossBarEntityList);

    treeDataJsonOut = generateJson(treeDataOut);

    return true;
}
bool TreeSupportLib::buildSpaceRelation(GeomTrianglesType type)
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
bool TreeSupportLib::setSupportScene(std::string& treeDataJsonIn)
{

    AnycubicSupport::TreeGroup treeDataIn;
    parseJson(treeDataJsonIn,treeDataIn);

    std::map<int,SupportTip>   supportTipMapTemp; //需要导入数据到其中？？？ std::map<int,SupportTipImp>   supportTipMap; 从此种转换

    clearTreeSupport();
    std::map<int,int> oldToNewConfigIDMap;
    initConfigGroup(treeDataIn.config,oldToNewConfigIDMap);//改成使用场景文件中的配置，而不是客户端当前的配置，所以配置也需要序列化
    std::map<int,int> oldToNewCrossBarIDMap;
    std::map<int,int> oldToNewNodeIDMap;
    std::map<int,int> oldToNewTreeIDMap;
    std::map<int,int> oldToNewSupportTipIDMap;

    int newId = 0;
    for(const auto& treeIn:treeDataIn.treeMap)
    {
        TreeMy* treeMy = new TreeMy();
        newId = TreeSupportConfigHelper::getNodeAndTreeID();
        m_idToTreeMap[newId] = treeMy;
        oldToNewTreeIDMap[treeIn.first] = newId;
    }
    for(const auto& supportTipIn:treeDataIn.supportTipMap) //单根过长支撑加强没做特殊考虑
    {
        newId = TreeSupportConfigHelper::getTipID();
        oldToNewSupportTipIDMap[supportTipIn.second.tipId] = newId;
        SupportTip SupportTipTemp;
        SupportTipTemp.attr = supportTipIn.second.attr;
        SupportTipTemp.attrChild = supportTipIn.second.attrChild;
        SupportTipTemp.faceId = m_triIndexToFaceIDMapS[MAIN_MESH][supportTipIn.second.faceIndex]; //??根据顶点去做射线求交找出面片id
        SupportTipTemp.tipId = newId;
        SupportTipTemp.point = {supportTipIn.second.point[0],supportTipIn.second.point[1],supportTipIn.second.point[2]};
        SupportTipTemp.normnal = {supportTipIn.second.normnal[0],supportTipIn.second.normnal[1],supportTipIn.second.normnal[2]};
        m_idToSupportTipMap[SupportTipTemp.tipId] = std::move(SupportTipTemp);
    }
    for(const auto& crossIn:treeDataIn.crossBarMap) //crossbar
    {
        CrossBarMy* crossBarMy = new CrossBarMy();
        newId = TreeSupportConfigHelper::getNodeAndTreeID();
        m_idToCrossBarMap[newId] = crossBarMy;
        oldToNewTreeIDMap[crossIn.first] = newId;
        crossBarMy->id = newId;
        //crossBarMy->configId = TreeSupportConfigHelper::getCurConfigId();
        crossBarMy->configId = oldToNewConfigIDMap[crossIn.second.configId];
        crossBarMy->endPoint = {crossIn.second.endPoint[0],crossIn.second.endPoint[1],crossIn.second.endPoint[2]};
        crossBarMy->endTreeId = oldToNewTreeIDMap[crossIn.second.endTreeId];
        crossBarMy->startPoint = {crossIn.second.startPoint[0],crossIn.second.startPoint[1],crossIn.second.startPoint[2]};
        crossBarMy->startTreeId = oldToNewTreeIDMap[crossIn.second.startTreeId];

    }

    for(const auto& treeIn:treeDataIn.treeMap)
    {
        int treeIdMy = oldToNewTreeIDMap[treeIn.first];
        TreeMy* treeMy = m_idToTreeMap[treeIdMy];
        treeMy->treeId = treeIdMy;
        //treeMy->configId = TreeSupportConfigHelper::getCurConfigId(); //使用当前用户的配置，所以一定要执行这个函数前库中已经传入了配置
        treeMy->configId = oldToNewConfigIDMap[treeIn.second.configId];

        treeMy->treeAttr = treeIn.second.treeAttribute;

        treeMy->isGroundTree = treeIn.second.isGroundTree;
        treeMy->isValid = treeIn.second.isValid;
        treeMy->isAdaptivePara = treeIn.second.isAdaptivePara;
        treeMy->wholeScale = treeIn.second.wholeScale;
        treeMy->retrogradeScale = treeIn.second.retrogradeScale;
        treeMy->upLinkScale = treeIn.second.upLinkScale;
        treeMy->isHasStick = treeIn.second.isHasStick;
        treeMy->isMergeFrom = treeIn.second.isMergeFrom;
        treeMy->isMergeTo = treeIn.second.isMergeTo;
        treeMy->mergeToTreeId = oldToNewTreeIDMap[treeIn.second.mergeToTreeId];
        treeMy->isSmallPillar = treeIn.second.isSmallPillar;
        treeMy->isReinForceSingleTree = treeIn.second.isReinForceSingleTree;
        treeMy->lowestCrossBarH = treeIn.second.lowestCrossBarH;
        treeMy->heighestCrossBarH = treeIn.second.heighestCrossBarH;
        for(auto& connectTreeIdOld:treeIn.second.connectTreeSet)
        {
            treeMy->connectTreeSet.insert(oldToNewTreeIDMap[connectTreeIdOld]);
        }
        treeMy->supportTip = supportTipMapTemp[oldToNewTreeIDMap[treeIn.second.supportTipId]];

        for(auto& nodeEle: treeIn.second.nodeMap)
        {
            NodeMy* nodeMy = new NodeMy();
            newId = TreeSupportConfigHelper::getNodeAndTreeID();
            m_idToNodeMap[newId] = nodeMy;
            oldToNewNodeIDMap[nodeEle.first] = newId;
            nodeMy->point = {nodeEle.second.point[0],nodeEle.second.point[1],nodeEle.second.point[2]};
            nodeMy->attr = nodeEle.second.attribute;
            nodeMy->nodeId = newId;
            nodeMy->treeId = treeIdMy;
            nodeMy->isValid = true;

        }
        for(auto& connEle: treeIn.second.connects)
        {
            int parentNodeId = oldToNewNodeIDMap[connEle.parentNodeId1];
            int childNodeId = oldToNewNodeIDMap[connEle.childNodeId2];
            NodeMy* nodeParent = m_idToNodeMap[parentNodeId];
            NodeMy* nodeChild = m_idToNodeMap[childNodeId];
            nodeChild->pre = nodeParent;
            //以下只考虑parent，因为childnode也会在之后的循环中成为 parent
            if(nodeParent->attr== TRUNCK_UP_NODE || nodeParent->attr== STICK_NODE || nodeParent->attr== LINK_NODE)
            {
               nodeParent->childNodeList.push_back(nodeChild);
            }
            if(nodeParent->attr== TRUNCK_UP_NODE )
            {
               treeMy->stickNode = nodeParent;
            }
            else if(nodeParent->attr == BOTTOM_TO_GROUND_NODE || nodeParent->attr == BOTTOM_TO_MODEL_NODE)
            {
               treeMy->bottomPointVec.push_back(nodeParent);
            }
            else if( nodeParent->attr == TRUNCK_DOWN_NODE  )
            {
               treeMy->jointPointVec.push_back(nodeParent);
            }
        }
        NodeMy* curNode = treeMy->stickNode;
        while(curNode->childNodeList.size()>0)
        {
            curNode = curNode->childNodeList[0];
        }
        treeMy->leafNodeVec.push_back(curNode);
    }


    ////////test
/*
    std::vector<QVector3D> treeLinePoint;
    TreeEntity supportTreeTri;
    TreeEntityList treeEntityList;
    int cnt =0;
    for(auto& treeEle:m_idToTreeMap)
    {
        DrawTreePara para;
        drawHelper.calDrawtreePara(treeEle.second,treeEle.second->configId,false,1.f,false,para);

        drawHelper.drawTree(treeEle.second,para,supportTreeTri);
        drawHelper.drawTreeLine(treeEle.second, treeLinePoint);
        treeEntityList.push_back(supportTreeTri);
        cnt++;

    }
    MyMesh meshSupport;
    QList<GeomTriangle> originModel;
    GeomTriangle geoTri;
    int cntCone = 0;
    for(auto& treeTemp:treeEntityList)
    {
        for(auto& coneEle :treeTemp.cones)
        {
            QList<GeomTriangle> originConeModel;
            MyMesh meshConeSupport;
            cntCone ++;
            for(auto& faceTemp: coneEle.triGeo.faces)
            {
               auto& vert0 = coneEle.triGeo.vertices[faceTemp[0]];

               auto& vert1 = coneEle.triGeo.vertices[faceTemp[1]];

               auto& vert2 =  coneEle.triGeo.vertices[faceTemp[2]];
               geoTri.vertex[0] = {vert0[0],vert0[1],vert0[2]};
               geoTri.vertex[1] = {vert1[0],vert1[1],vert1[2]};
               geoTri.vertex[2] = {vert2[0],vert2[1],vert2[2]};
               //if(cntCone !=1 && cntCone !=2 )
               originModel.push_back(geoTri);

               originConeModel.push_back(geoTri);
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\";
            pathTemp += QString::number(cntCone);
            pathTemp += "_SceneRecover.stl";
            //util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
        }

    }
    util::saveToBinaryStl(originModel,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_SceneRecover.stl");
    MeshCommonArg::writePoints( treeLinePoint,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint_SceneRecover.obj");

*/


    return true;
}
bool  TreeSupportLib::getTreeGroupsOld(AnycubicSupport::TreeGroup& treeDataOut,AnycubicSupport::SupportConfigGroup& config)
{
    MyMesh& mesh = m_meshMap[MAIN_MESH];
    std::map<int,SupportTipImp>   supportTipMapTemp; //id to supportTip

    config = TreeSupportConfigHelper::m_configGroup;
    for(auto& crossMyEle:m_idToCrossBarMap) //crossbar
    {
        CrossBar crossTemp;
        crossTemp.id = crossMyEle.second->id;
        crossTemp.startTreeId = crossMyEle.second->startTreeId;
        crossTemp.endTreeId = crossMyEle.second->endTreeId;
        crossTemp.startPoint[0] = crossMyEle.second->startPoint[0];
        crossTemp.startPoint[1] = crossMyEle.second->startPoint[1];
        crossTemp.startPoint[2] = crossMyEle.second->startPoint[2];
        crossTemp.endPoint[0] = crossMyEle.second->endPoint[0];
        crossTemp.endPoint[1] = crossMyEle.second->endPoint[1];
        crossTemp.endPoint[2] = crossMyEle.second->endPoint[2];
        crossTemp.configId = crossMyEle.second->configId;
        treeDataOut.crossBarMap[crossTemp.id] = std::move(crossTemp);
    }
    TreeMy* temp;
    for(auto& treeMyEle:m_idToTreeMap)
    {
        Tree treeTemp;
        treeTemp.id = treeMyEle.first;
        treeTemp.configId = treeMyEle.second->configId;
        treeTemp.treeAttribute = treeMyEle.second->treeAttr;
        treeTemp.isGroundTree = treeMyEle.second->isGroundTree;
        treeTemp.isValid = treeMyEle.second->isValid;
        treeTemp.isAdaptivePara = treeMyEle.second->isAdaptivePara;
        treeTemp.wholeScale = treeMyEle.second->wholeScale;
        treeTemp.retrogradeScale = treeMyEle.second->retrogradeScale;
        treeTemp.upLinkScale = treeMyEle.second->upLinkScale;
        treeTemp.isHasStick = treeMyEle.second->isHasStick;
        treeTemp.isMergeFrom = treeMyEle.second->isMergeFrom;
        treeTemp.isMergeTo = treeMyEle.second->isMergeTo;
        treeTemp.mergeToTreeId = treeMyEle.second->mergeToTreeId;
        treeTemp.isSmallPillar = treeMyEle.second->isSmallPillar;
        treeTemp.isReinForceSingleTree = treeMyEle.second->isReinForceSingleTree;
        treeTemp.lowestCrossBarH = treeMyEle.second->lowestCrossBarH;
        treeTemp.heighestCrossBarH = treeMyEle.second->heighestCrossBarH;
        treeTemp.connectTreeSet = treeMyEle.second->connectTreeSet;
        treeTemp.upEmbedDistanceInPart = treeMyEle.second->upEmbedDistanceInPart;

        treeTemp.supportTipId = treeMyEle.second->supportTip.tipId;
        if(!treeMyEle.second->isReinForceSingleTree) //单根过长支撑的锚点不是真的锚点
        {
           SupportTipImp supportTipTemp;
           supportTipTemp.attr = treeMyEle.second->supportTip.attr;
           supportTipTemp.attrChild = treeMyEle.second->supportTip.attrChild;
           supportTipTemp.tipId = treeMyEle.second->supportTip.tipId;
           supportTipTemp.faceIndex = m_faceIDToTriIndexMapS[MAIN_MESH][treeMyEle.second->supportTip.faceId]; //faceId转化为三个顶点的坐标导出
           supportTipTemp.normnal = {(float)treeMyEle.second->supportTip.normnal[0],(float)treeMyEle.second->supportTip.normnal[1],(float)treeMyEle.second->supportTip.normnal[2]};
           supportTipTemp.point = {(float)treeMyEle.second->supportTip.point[0],(float)treeMyEle.second->supportTip.point[1],(float)treeMyEle.second->supportTip.point[2]};
           supportTipMapTemp[supportTipTemp.tipId] = std::move(supportTipTemp);
        }

        //此处需要补充支撑点所在的面片信息。


        TNodeConnect connEnt;
        TNode nodeTemp;
        for(auto& botP:treeMyEle.second->bottomPointVec) //底部点连接到主干底端
        {
            connEnt.parentNodeId1 = botP->nodeId;
            connEnt.childNodeId2 = treeMyEle.second->jointPointVec[0]->nodeId;
            treeTemp.connects.push_back(connEnt);
            nodeTemp.id = botP->nodeId;
            nodeTemp.point[0] = (float)botP->point[0];
            nodeTemp.point[1] = (float)botP->point[1];
            nodeTemp.point[2] = (float)botP->point[2];
            nodeTemp.attribute = botP->attr;
            treeTemp.nodeMap[nodeTemp.id] = nodeTemp;

        }

        //绘制主干
        auto& upJoint = treeMyEle.second->stickNode;
        auto& downJoint = treeMyEle.second->jointPointVec[0];
        connEnt.parentNodeId1 = downJoint->nodeId;
        connEnt.childNodeId2 = upJoint->nodeId;
        treeTemp.connects.push_back(connEnt);
        nodeTemp.id = downJoint->nodeId;
        nodeTemp.point[0] = (float)downJoint->point[0];
        nodeTemp.point[1] = (float)downJoint->point[1];
        nodeTemp.point[2] = (float)downJoint->point[2];

        nodeTemp.attribute = downJoint->attr;
        treeTemp.nodeMap[nodeTemp.id] = nodeTemp;

        std::set<NodeMy*> drawNodeSet;
        drawNodeSet.insert(treeMyEle.second->stickNode);
        while(drawNodeSet.size()>0)
        {
            const auto& itr = drawNodeSet.begin();
            NodeMy* curNode = *itr;
            drawNodeSet.erase(itr);
            nodeTemp.id = curNode->nodeId;
            nodeTemp.point[0] = (float)curNode->point[0];
            nodeTemp.point[1] = (float)curNode->point[1];
            nodeTemp.point[2] = (float)curNode->point[2];
            nodeTemp.attribute = curNode->attr; //叶子节点也会加入其中
            treeTemp.nodeMap[nodeTemp.id] = nodeTemp;

            if(curNode->attr != LEAF_NODE ) //非叶子节点生成connect
            {
                for(auto& childNode : curNode->childNodeList)
                {
                   drawNodeSet.insert(childNode);
                   connEnt.parentNodeId1 = curNode->nodeId;
                   connEnt.childNodeId2 = childNode->nodeId;
                    treeTemp.connects.push_back(connEnt);
                }
            }

        }
        treeDataOut.treeMap[treeTemp.id] = std::move(treeTemp);
     }
    treeDataOut.supportTipMap = std::move(supportTipMapTemp);
    return true;
}

bool TreeSupportLib::recoverScene(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config,EntityList& entityList)
{
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    std::map<int,SupportTip> supportTipMapTemp;
    setTreeGroups(treeDataIn,config,supportTipMapTemp);
    std::vector<TreeMy*> treeVec;
    for(auto& tree:m_idToTreeMap)
    {
        treeVec.push_back(tree.second);
    }
    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
        drawHelper.calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelper.drawTree(tree,para,supportTreeTri);
        treeEntityList.push_back(std::move(supportTreeTri));

    }

    //CrossBarEntityList crossBarEntityList;
    drawHelper.drawConnectBranch(m_idToCrossBarMap, crossBarEntityList);


    return true;
}
bool  TreeSupportLib::setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config)
{
    std::map<int,SupportTip> supportTipMapTemp;
    return  setTreeGroups(treeDataIn,config,supportTipMapTemp);
}
bool  TreeSupportLib::setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config,std::map<int,SupportTip>& supportTipMapTemp)
{
    //std::map<int,SupportTip>   supportTipMapTemp;

    clearTreeSupport();
    std::map<int,int> oldToNewConfigIDMap;
    initConfigGroup(config,oldToNewConfigIDMap);
    std::map<int,int> oldToNewCrossBarIDMap;
    std::map<int,int> oldToNewNodeIDMap;
    std::map<int,int> oldToNewTreeIDMap;
    std::map<int,int> oldToNewSupportTipIDMap;

    int newId = 0;
    for(const auto& treeIn:treeDataIn.treeMap)
    {
        TreeMy* treeMy = new TreeMy();
        newId = TreeSupportConfigHelper::getNodeAndTreeID();
        m_idToTreeMap[newId] = treeMy;
        oldToNewTreeIDMap[treeIn.first] = newId;
    }
    for(const auto& supportTipIn:treeDataIn.supportTipMap) //单根过长支撑加强没做特殊考虑
    {
        newId = TreeSupportConfigHelper::getTipID();
        oldToNewSupportTipIDMap[supportTipIn.second.tipId] = newId;
        SupportTip SupportTipTemp;
        SupportTipTemp.attr = supportTipIn.second.attr;
        SupportTipTemp.attrChild = supportTipIn.second.attrChild;
        //SupportTipTemp.faceId = supportTipIn.second.attr; //??根据顶点去做射线求交找出面片id
        SupportTipTemp.tipId = newId;
        SupportTipTemp.point = {supportTipIn.second.point[0],supportTipIn.second.point[1],supportTipIn.second.point[2]};
        SupportTipTemp.normnal = {supportTipIn.second.normnal[0],supportTipIn.second.normnal[1],supportTipIn.second.normnal[2]};
    }
    for(const auto& crossIn:treeDataIn.crossBarMap) //crossbar
    {
        CrossBarMy* crossBarMy = new CrossBarMy();
        newId = TreeSupportConfigHelper::getNodeAndTreeID();
        m_idToCrossBarMap[newId] = crossBarMy;
        oldToNewTreeIDMap[crossIn.first] = newId;
        crossBarMy->id = newId;
        crossBarMy->configId = oldToNewConfigIDMap[crossIn.second.configId];
        crossBarMy->endPoint = {crossIn.second.endPoint[0],crossIn.second.endPoint[1],crossIn.second.endPoint[2]};
        crossBarMy->endTreeId = oldToNewTreeIDMap[crossIn.second.endTreeId];
        crossBarMy->startPoint = {crossIn.second.startPoint[0],crossIn.second.startPoint[1],crossIn.second.startPoint[2]};
        crossBarMy->startTreeId = oldToNewTreeIDMap[crossIn.second.startTreeId];

    }

    for(const auto& treeIn:treeDataIn.treeMap)
    {
        int treeIdMy = oldToNewTreeIDMap[treeIn.first];
        TreeMy* treeMy = m_idToTreeMap[treeIdMy];
        treeMy->treeId = treeIdMy;
        treeMy->configId = oldToNewConfigIDMap[treeIn.second.configId];
        treeMy->treeAttr = treeIn.second.treeAttribute;

        treeMy->isGroundTree = treeIn.second.isGroundTree;
        treeMy->isValid = treeIn.second.isValid;
        treeMy->isAdaptivePara = treeIn.second.isAdaptivePara;
        treeMy->wholeScale = treeIn.second.wholeScale;
        treeMy->retrogradeScale = treeIn.second.retrogradeScale;
        treeMy->upLinkScale = treeIn.second.upLinkScale;
        treeMy->isHasStick = treeIn.second.isHasStick;
        treeMy->isMergeFrom = treeIn.second.isMergeFrom;
        treeMy->isMergeTo = treeIn.second.isMergeTo;
        treeMy->mergeToTreeId = oldToNewTreeIDMap[treeIn.second.mergeToTreeId];
        treeMy->isSmallPillar = treeIn.second.isSmallPillar;
        treeMy->isReinForceSingleTree = treeIn.second.isReinForceSingleTree;
        treeMy->lowestCrossBarH = treeIn.second.lowestCrossBarH;
        treeMy->heighestCrossBarH = treeIn.second.heighestCrossBarH;
        for(auto& connectTreeIdOld:treeIn.second.connectTreeSet)
        {
            treeMy->connectTreeSet.insert(oldToNewTreeIDMap[connectTreeIdOld]);
        }
        treeMy->supportTip = supportTipMapTemp[oldToNewTreeIDMap[treeIn.second.supportTipId]];

        for(auto& nodeEle: treeIn.second.nodeMap)
        {
            NodeMy* nodeMy = new NodeMy();
            newId = TreeSupportConfigHelper::getNodeAndTreeID();
            m_idToNodeMap[newId] = nodeMy;
            oldToNewNodeIDMap[nodeEle.first] = newId;
            nodeMy->point = {nodeEle.second.point[0],nodeEle.second.point[1],nodeEle.second.point[2]};
            nodeMy->attr = nodeEle.second.attribute;
            nodeMy->nodeId = newId;
            nodeMy->treeId = treeIdMy;
            nodeMy->isValid = true;

        }
        for(auto& connEle: treeIn.second.connects)
        {
            int parentNodeId = oldToNewNodeIDMap[connEle.parentNodeId1];
            int childNodeId = oldToNewNodeIDMap[connEle.childNodeId2];
            NodeMy* nodeParent = m_idToNodeMap[parentNodeId];
            NodeMy* nodeChild = m_idToNodeMap[childNodeId];
            nodeChild->pre = nodeParent;
            //以下只考虑parent，因为childnode也会在之后的循环中成为 parent
            if(nodeParent->attr== TRUNCK_UP_NODE || nodeParent->attr== STICK_NODE || nodeParent->attr== LINK_NODE)
            {
                nodeParent->childNodeList.push_back(nodeChild);
            }
            if(nodeParent->attr== TRUNCK_UP_NODE )
            {
                treeMy->stickNode = nodeParent;
            }
            else if(nodeParent->attr == BOTTOM_TO_GROUND_NODE || nodeParent->attr == BOTTOM_TO_MODEL_NODE)
            {
                treeMy->bottomPointVec.push_back(nodeParent);
            }
            else if( nodeParent->attr == TRUNCK_DOWN_NODE  )
            {
                treeMy->jointPointVec.push_back(nodeParent);
            }
        }
        NodeMy* curNode = treeMy->stickNode;
        while(curNode->childNodeList.size()>0)
        {
            curNode = curNode->childNodeList[0];
        }
        treeMy->leafNodeVec.push_back(curNode);
    }


    ////////test

    std::vector<QVector3D> treeLinePoint;
    TreeEntity supportTreeTri;
    TreeEntityList treeEntityList;
    int cnt =0;
    for(auto& treeEle:m_idToTreeMap)
    {
        DrawTreePara para;
        drawHelper.calDrawtreePara(treeEle.second,treeEle.second->configId,false,1.f,false,para);

            drawHelper.drawTree(treeEle.second,para,supportTreeTri);
            drawHelper.drawTreeLine(treeEle.second, treeLinePoint);
            treeEntityList.push_back(supportTreeTri);


    }
    MyMesh meshSupport;
    QList<GeomTriangle> originModel;
    GeomTriangle geoTri;
    int cntCone = 0;
    for(auto& treeTemp:treeEntityList)
    {
        for(auto& coneEle :treeTemp.cones)
        {
            QList<GeomTriangle> originConeModel;
             MyMesh meshConeSupport;
             cntCone ++;
            for(auto& faceTemp: coneEle.triGeo.faces)
            {
                auto& vert0 = coneEle.triGeo.vertices[faceTemp[0]];

                auto& vert1 = coneEle.triGeo.vertices[faceTemp[1]];

                auto& vert2 =  coneEle.triGeo.vertices[faceTemp[2]];
                geoTri.vertex[0] = {vert0[0],vert0[1],vert0[2]};
                geoTri.vertex[1] = {vert1[0],vert1[1],vert1[2]};
                geoTri.vertex[2] = {vert2[0],vert2[1],vert2[2]};
                //if(cntCone !=1 && cntCone !=2 )
                    originModel.push_back(geoTri);

                originConeModel.push_back(geoTri);
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\";
            pathTemp += QString::number(cntCone);
            pathTemp += "_SceneRecover.stl";
            //util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
        }

    }
    util::saveToBinaryStl(originModel,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_SceneRecover.stl");
    MeshCommonArg::writePoints( treeLinePoint,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint_SceneRecover.obj");
    return true;
}

bool TreeSupportLib::getTreeRelative(int coneNodeId,std::vector<int>& treeVec,std::vector<int>& crossbarVec){
    NodeMy* node =  m_idToNodeMap[coneNodeId];
    if(node == NULL)
        return false;
    int treeId = node->treeId;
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

