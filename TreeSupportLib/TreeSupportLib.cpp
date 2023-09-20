#include "TreeSupportLib.h"
#include "TreeSupportLibExport.h"
#include "TreeSupportConfigIns.h"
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


#include <random> // std::default_random_engine
#include <chrono> // std::chrono::system_clock

using namespace HoleRecogniseLib_BasicLogging;

float SupportTipComparator::_distance = 0.f;
int  TreeSupportLib::ms_id = 0;
VertLineFaceRelation SupportTipComparatorWithRelation::relation;
float SupportTipComparatorWithRelation::_distance = 0.f;
float TreeMergeSetComp::_distance = 6.f;

// 帮助函数，生成一个符合UniformRandomBitGenerator要求的随机数生成器；
// std::random_device虽然符合要求但是只适合于生成seed及安全要求较高的场合，因为速度可能很慢。
// 所以我们选择std::mt19937算法，你可以自己选择其他合适的算法
auto get_URBG()
{
    std::random_device rd;
    // 使用random_device生成seed
    std::mt19937 g(rd());
    return g;
}

void TreeSupportLib::setTreeSupportConfig(TreeSupportConfigMy config)
{
    TreeSupportConfigIns::treeSupportConfig = config;
}
bool TreeSupportLib::initConfig(const TreeSupportConfig &config)
{
    TreeSupportConfigMy configMy;
    setTreeSupportConfig(configMy);
   // return TreeSupportConfigIns::initConfig(config);
    TreeSupportConfig configTemp;
    TreeSupportConfigIns::initConfig(configTemp);
    return true;
}
bool  TreeSupportLib::updateConfig(const TreeSupportConfig &config)
{
    return TreeSupportConfigIns::updateConfig(config);
}
bool TreeSupportLib::initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewConfigIDMap)
{
    return TreeSupportConfigIns::initConfigGroup(configGroupIn,oldToNewConfigIDMap);
}
TreeSupportConfigMy TreeSupportLib::getTreeSupportConfig()
{
    return TreeSupportConfigIns::treeSupportConfig;
}


void TreeSupportLib::initTreeSupport( MyMesh& mesh) //这个接口要导出，因为模型设置和配置设置完成后会做一些初始化计算工作,setModel ，initConfig 不能有接口的先后执行顺序
{
    m_meshBvh.build(mesh);
    MeshCommonArg::requestStatus(mesh);
}
bool  TreeSupportLib::setModel(const AnycubicSupport::SupportModelType &modelVec)
{
    clearTreeSupport();
    TreeSupportConfig config;
    initConfig(config);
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
        m_meshBvh.build(m_meshMap[model.meshType]);
        MeshCommonArg::requestStatus(m_meshMap[model.meshType]);

        MyMesh& mesh = m_meshMap[model.meshType];
        const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
        float maxFaceDegree = curConfig.supportParaBar.criticalAngle;
        float maxSupportFaceDegree = std::cos( Math3DHelper::angleToRadian(maxFaceDegree) );
        std::set<OpenMesh::FaceHandle> supportFaceS;
        std::set<OpenMesh::FaceHandle> bigDegreeDownFaceS;
        std::set<OpenMesh::FaceHandle> upFaceS;
        std::mutex mutex;
#pragma omp parallel for
        for(auto& face:mesh.faces())
        {
            OpenMesh::Vec3d fn = mesh.calc_face_normal(face);
            OpenMesh::Vec3d verticalN(0,0,-1);
            double dotValue = Math3DHelper::dotProduct(fn,verticalN);
            std::lock_guard<std::mutex> locker(mutex);
            if(dotValue > maxSupportFaceDegree)
            {
                mesh.set_texture_index(face,SUPPORT_FACE_INDEX); //标识为 1 ，是需要加支撑的面片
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
        m_supportFaceSMap[model.meshType] = std::move(supportFaceS);
        m_bigDegreeDownFaceSMap[model.meshType] = std::move(bigDegreeDownFaceS);
        m_upFaceSMap[model.meshType] = std::move(upFaceS);

        MeshCommonArg::write(mesh,"E:\\zyl\\modelData\\supportModelData\\outputData\\originalMesh.obj");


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
        delete ele.second;
    }
    for(auto& ele:m_idToTreeMap)
    {
        delete ele.second;
    }
    for(auto& ele:m_idToCrossBarMap)
    {
        delete ele.second;
    }

    m_idToNodeMap.clear();
    m_idToTreeMap.clear();
    m_idToCrossBarMap.clear();
    m_meshMatrixMap.clear(); //需要看具体需求，先清空
    m_supportFaceSMap.clear();
    m_upFaceSMap.clear();
    m_bigDegreeDownFaceSMap.clear();
    m_triIndexToFaceIDMapS.clear();
    m_faceIDToTriIndexMapS.clear();
    m_meshMap.clear();
}
bool TreeSupportLib::clearSupportScene()
{
    ms_id = 0;
    TreeSupportConfigIns::clearConfig();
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
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    int checkCollPort = TreeSupportConfigIns::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float supportUpLinkDownCircleR  = curConfig.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportStickDownCircleR = curConfig.supportParaBar.structure.bar.brunch.botWidth/2;
    float antiCollision = curConfig.supportParaBar.noSupportOffset;
    int maxBranchNum = TreeSupportConfigIns::treeSupportConfig._maxBranchNum;
    float mergeTreeSearchAroundR = TreeSupportConfigIns::treeSupportConfig._mergeTreeSearchAroundR;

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

            float supportUpLinkDownCircleR  = curConfig.supportParaBar.structure.bar.brunch.topWidth/2;
            float supportStickDownCircleR = curConfig.supportParaBar.structure.bar.brunch.botWidth/2;
            float scale = treeCur->isAdaptivePara ? treeCur->upLinkScale : 1.f;
            bool isColl = checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePos,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
            if(isColl)
                continue;
            mergeImfV.emplace_back(treeIndex,treeCur,mergePos); //多条支撑的 mergePos 可能是同一个位置，所以代码中需要做这种特殊考虑
/*
            if(treeCur->isHasStick)
            {
                treeCur->stickNode->point = mergePos;
                treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                treeCur->bottomPointVec.clear();
                treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                treeCur->isGroundTree = treeCenter->isGroundTree;
            }
            else
            {
                NodeMy* link = new NodeMy();
                link->childNodeList.push_back(treeCur->leafNodeVec[0]);
                treeCur->leafNodeVec[0]->pre = link;
                link->nodeId = getID();
                link->treeId = treeCur->treeId;
                link->attr = LINK_NODE;
                link->point = treeCur->stickNode->point;
                link->pre = treeCur->stickNode;
                treeCur->stickNode->childNodeList[0] = link;
                treeCur->stickNode->point = mergePos;
                treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                treeCur->bottomPointVec.clear();
                treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                treeCur->isHasStick = true;
                m_idToNodeMap[link->nodeId] = link;
                treeCur->isGroundTree = treeCenter->isGroundTree;
            }
            treeCur->isMergeFrom = true;
            treeCur->isMergeTo= false;
            treeVec[nearestTreeIndex]->isMergeFrom = false;
            treeVec[nearestTreeIndex]->isMergeTo = true;

            susCnt++;
            visitFlagVec[treeIndex] = true;
            visitFlagVec[nearestTreeIndex] = true;

            sumcnt++;
            if(susCnt >3)
                break;
*/
        }
        if(mergeImfV.size() < 2) //只有当前中心支撑
            continue;
        //mergeImfV 从上到下排列
        std::sort(mergeImfV.begin(),mergeImfV.end(),[&](std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele1,std::tuple<int,TreeMy*,OpenMesh::Vec3d>& ele2)
                  {
            return std::get<2>(ele1)[2] > std::get<2>(ele2)[2];
        });
        std::map<int,std::vector<int>> mergePosMap;

        qDebug()<<"point i=="<<i<<"  mergeImfV.size()== " <<mergeImfV.size();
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
                    if(!treeTemp->isHasStick) //此处中心树可能是竖直的树，没有stick,所以 upLinkDownP，mergePosTemp是重合点，不需要计算，如果进入到 checkConeCollision，则会引起getAntiCollisionR 计算出 nan值。
                    //if(std::abs(upLinkDownP[0]-mergePosTemp[0])<1e-6 && std::abs(upLinkDownP[1]-mergePosTemp[1])<1e-6  && std::abs(upLinkDownP[2]-mergePosTemp[2])<1e-6 )
                    {
                        sucTreeIndexV.push_back(m);
                        continue;
                    }
                   // scale = treeTemp->isAdaptivePara ? treeTemp->wholeScale : 1.f;
                }
                bool isColl = checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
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
        for(auto& ele:mergePosMap)//找出各种关节点合并成功合并支撑数最多的情况,这种查找会从各个合并点自上而下检查，得到一个最多的合并方案
        {
            if(ele.second.size() >maxSizeTemp)
            {
                maxSizeTemp = ele.second.size();
                key = ele.first;
            }
        }
        if(maxSizeTemp <= 0 )
            continue;
        TreeMy* & treeCenter = treeVec[nearestTreeIndex];
        OpenMesh::Vec3d supportTipCenter = treeCenter->leafNodeVec[0]->point;
        supportTipCenter[2] = 0;
        std::vector<int>& treeIndexNeedMergeVec = mergePosMap[key]; //treeIndexNeedMergeVec中一定存在 中心支撑

        std::sort(treeIndexNeedMergeVec.begin(),treeIndexNeedMergeVec.end(),[&]( int& ele1,int& ele2)
              {//按照距离中心支撑水平距离越近越优先合并，这样可以做到底部水平方向上支撑合并后不会靠得太近
                    TreeMy* & treeEle1 = std::get<1>(mergeImfV[ treeIndexNeedMergeVec[ele1]] );
                    TreeMy* & treeEle2 = std::get<1>(mergeImfV[ treeIndexNeedMergeVec[ele2]] );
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
                    treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->bottomPointVec.clear();
                    treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                    treeCur->isGroundTree = treeCenter->isGroundTree;
                }

            }
            else
            {
                OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
                if(treeIndex == nearestTreeIndex)
                {
                    if(std::abs(upLinkDownP[0]-mergePos[0])<1e-6 && std::abs(upLinkDownP[1]-mergePos[1])<1e-6  && std::abs(upLinkDownP[2]-mergePos[2])<1e-6 )
                    {
                        continue; //中心支撑，且 mergePos 就是原先的 upLinkDownP，这种情况不用处理
                    }
                }

                NodeMy* link = new NodeMy();
                link->childNodeList.push_back(treeCur->leafNodeVec[0]);
                treeCur->leafNodeVec[0]->pre = link;
                link->nodeId = getID();
                link->treeId = treeCur->treeId;
                link->attr = LINK_NODE;
                link->point = treeCur->stickNode->point;
                link->pre = treeCur->stickNode;
                treeCur->stickNode->childNodeList[0] = link;
                treeCur->stickNode->point = mergePos;
                treeCur->isHasStick = true;
                m_idToNodeMap[link->nodeId] = link;
                if(treeIndex != nearestTreeIndex)
                {
                    treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                    treeCur->bottomPointVec.clear();
                    treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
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

bool TreeSupportLib::mergeTree_old(std::vector<TreeMy*>& treeVec)
{
    std::unordered_set<TreeMyPtr,TreeMergeSetHashCal,TreeMergeSetComp> classifyTreeSet;
    TreeMergeSetComp::updateDistance(10.f);
    std::map<int,std::vector<int>> groupMap;
    std::map<int,int> idToIndexMap;
    for(int i=0;i<treeVec.size();i++)
    {
        auto res =  classifyTreeSet.insert(treeVec[i]);
        if(res.second)
        {
            std::vector<int> oneGroup;
            oneGroup.push_back(i);
            groupMap[i] = std::move(oneGroup);
            idToIndexMap[treeVec[i]->treeId] = i;
        }
        else
        {
            TreeMy* val = *res.first;
            int index = idToIndexMap[val->treeId];
            groupMap[index].push_back(i);
        }
    }
    std::vector<int> groundTreeGroup;
    for(auto& ele:groupMap)
    {
        if(ele.first==0 || ele.first==1 )
        {
            int j = 0;
            j=j;
        }
        std::vector<QVector3D> supportPV;
        for(auto& treeIndex:ele.second)
        {
            supportPV.push_back(QVector3D(treeVec[treeIndex]->leafNodeVec[0]->point[0],treeVec[treeIndex]->leafNodeVec[0]->point[1],treeVec[treeIndex]->leafNodeVec[0]->point[2]));
        }
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportTreeTipGroup_";
        pathTemp += QString::number(ele.first);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( supportPV,pathTemp.toStdString());

        //寻找分组中的中间支撑，中间支撑需要落地支撑优先
        groundTreeGroup.clear();
        std::vector<int>& oneGroup = ele.second;
        for(auto& treeIndex:oneGroup)
        {
            if(treeVec[treeIndex]->isGroundTree)
            {
                groundTreeGroup.push_back(treeIndex);
            }
        }
        std::vector<int>& groupTemp = (groundTreeGroup.size()==0)?oneGroup:groundTreeGroup;
        OpenMesh::Vec3d groupCenterP(0,0,0);
        for(auto& treeIndex:groupTemp)
        {
            groupCenterP += treeVec[treeIndex]->supportTip.point;
        }
        groupCenterP /= groupTemp.size();
        float maxDis = std::numeric_limits<float>::min();
        int nearestTreeIndex = -1;
        for(auto& treeIndex:groupTemp)
        {
            //float dis = Math3DHelper::distance(treeVec[treeIndex]->supportTip.point,groupCenterP);
            float dis = Math3DHelper::distance(treeVec[treeIndex]->stickNode->point,treeVec[treeIndex]->jointPointVec[0]->point);
            if(dis>maxDis)
            {
                maxDis = dis;
                nearestTreeIndex = treeIndex;
            }
        }
        //将其他支撑合并到中间支撑上
        for(auto& treeIndex:groupTemp)
        {
            if(treeIndex == nearestTreeIndex)
                continue;
            TreeMy* & treeCur = treeVec[treeIndex];
            TreeMy* & treeCenter = treeVec[nearestTreeIndex];
            OpenMesh::Vec3d upLinkDownP = treeCur->leafNodeVec[0]->pre->point;
            float horizontalDis = Math3DHelper::distance(OpenMesh::Vec3d(upLinkDownP[0],upLinkDownP[1],0),OpenMesh::Vec3d(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],0));
            float verticalOffset = std::tan(Math3DHelper::angleToRadian(45))*horizontalDis;
            if((upLinkDownP[2]- verticalOffset) <  treeCenter->jointPointVec[0]->point[2])
                continue;
            OpenMesh::Vec3d mergePos(treeCenter->stickNode->point[0],treeCenter->stickNode->point[1],(upLinkDownP[2]- verticalOffset));
            if((upLinkDownP[2]- verticalOffset) >  treeCenter->stickNode->point[2])
            {
                mergePos = treeCenter->stickNode->point;
            }

            if(treeCur->isHasStick)
            {
                treeCur->stickNode->point = mergePos;
                treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                treeCur->bottomPointVec.clear();
                treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                treeCur->isGroundTree = treeCenter->isGroundTree;
            }
            else
            {
                NodeMy* link = new NodeMy();
                link->childNodeList.push_back(treeCur->leafNodeVec[0]);
                treeCur->leafNodeVec[0]->pre = link;
                link->nodeId = getID();
                link->treeId = treeCur->treeId;
                link->attr = LINK_NODE;
                link->point = treeCur->stickNode->point;
                link->pre = treeCur->stickNode;
                treeCur->stickNode->childNodeList[0] = link;
                treeCur->stickNode->point = mergePos;
                treeCur->jointPointVec[0] = treeCenter->jointPointVec[0];
                treeCur->bottomPointVec.clear();
                treeCur->bottomPointVec.push_back(treeCenter->bottomPointVec[0]);
                treeCur->isHasStick = true;
                m_idToNodeMap[link->nodeId] = link;
                treeCur->isGroundTree = treeCenter->isGroundTree;
            }
            treeCur->isMergeFrom = true;
            treeCur->isMergeTo= false;
            treeVec[nearestTreeIndex]->isMergeFrom = false;
            treeVec[nearestTreeIndex]->isMergeTo = true;

        }


    }
    return true;
}


bool TreeSupportLib::connectTree(std::vector<TreeMy*>& treeVec)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    int checkCollPort = TreeSupportConfigIns::treeSupportConfig._trimTrunckPort;
    float startHeight  = curConfig.supportParaBar.structure.cross.startHeight;
    float angle  = curConfig.supportParaBar.structure.cross.angle;
    float interval  = curConfig.supportParaBar.structure.cross.interval;
    float crossBarR  = curConfig.supportParaBar.structure.cross.width/2;
    float antiCollision = curConfig.supportParaBar.noSupportOffset;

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
            float rSq = 16*16;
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
                    bool isColl = checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                    if(!isColl)
                    {
                        crossBarDataVecTemp.emplace_back(treeVec[centerTreeIndex]->treeId,line.first,treeVec[searchIndex]->treeId,line.second);
                    }
                }

                if(crossBarDataVecTemp.size()>0)
                {
                    std::copy(crossBarDataVecTemp.begin(),crossBarDataVecTemp.end(), std::back_inserter(crossBarDataVec) );
                    beConnectedFlagVec[searchIndex] = true;
                    seedIndex = searchIndex;
                    isLoopGoOn = true;
                    connectNumVec[searchIndex]++;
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
        if(false && connectNumVec[i]==0)
        {
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            Vector centerP;
            centerP[0] = pointCloud.pts[i].x;
            centerP[1] = pointCloud.pts[i].y;
            centerP[2] = pointCloud.pts[i].z;
            float rSq = 16*16;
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
                    bool isColl = checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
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
        crossBar->configId = TreeSupportConfigIns::getCurConfigId();
        crossBar->id = getID();
        crossBar->startTreeId = std::get<0>(ele);
        crossBar->startPoint = {(float)std::get<1>(ele)[0],(float)std::get<1>(ele)[1],(float)std::get<1>(ele)[2]};
        crossBar->endTreeId = std::get<2>(ele);
        crossBar->endPoint = {(float)std::get<3>(ele)[0],(float)std::get<3>(ele)[1],(float)std::get<3>(ele)[2]};
        crossBar->isValid = true;
        m_idToCrossBarMap[crossBar->id] = crossBar;
    }



    return true;
}
bool TreeSupportLib::executeAutoSupport(AnycubicSupport::TreeEntityList& supportTriOut)
{
    if(m_meshMap.find(MAIN_MESH) == m_meshMap.end())
        return false;
    MyMesh& mesh = m_meshMap[MAIN_MESH];
    return executeAutoSupport2(mesh, MAIN_MESH,supportTriOut);
}

bool TreeSupportLib::executeAutoSupport2(MyMesh& mesh,GeomTrianglesType type,TreeEntityList& treeEntityList)
{
    BasicLogging::instance();

    std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVV;
    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVV;
    std::vector<OpenMesh::VertexHandle> supportVertV;
    std::vector<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVV;
    searchSupportArea(mesh,type ,supportFaceVV,supportEdgeVV,supportVertV,supportLowestFaceVV);
    std::vector<SupportTip> supportTipV;

    samplingTips(mesh, supportFaceVV,supportEdgeVV,supportVertV,supportLowestFaceVV,supportTipV);
    //test
    std::vector<QVector3D> pointVec;

    for(auto& supportTip:supportTipV)
    {
        pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }


    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceTipPoint.obj");



    std::vector<QVector3D> treeLinePoint;
    TreeMy* tree;
    int cnt =0;
    int cntsuc = 0;
    int cntfail = 0;
    TreeEntityList treeEntityListFilter;
    std::vector<TreeMy*> treeVec;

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
            int res = createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
            if(res == CREATETREE_SUC)
            {
                tree->supportTip = supportTip;
                tree->isAdaptivePara = isAdaptivePara;
                tree->wholeScale = scale;
                tree->upLinkScale = upLinkScale;
                treeVec.push_back(tree);
            }
        }
    }

    mergeTree(treeVec);
    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        calDrawtreePara(tree,isAdaptivePara,scale,para);
        drawTree(tree,para,supportTreeTri);
        drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));
    }
    writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    MeshCommonArg::writePoints( treeLinePoint,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");

    std::vector<TreeMy*> treeConnectVec;
    for(auto& tree:treeVec)
    {
        if( (!tree->isMergeFrom && tree->isMergeTo) || (!tree->isMergeFrom && !tree->isMergeTo))//归并的支撑或者未做归并的独立支撑
        {
            treeConnectVec.push_back(tree);
        }
    }
    //test
    TreeEntityList treeEntityListTest;
    for(auto& tree:treeConnectVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        calDrawtreePara(tree,isAdaptivePara,scale,para);
        drawTree(tree,para,supportTreeTri);
        drawTreeLine(tree, treeLinePoint);
        treeEntityListTest.push_back(std::move(supportTreeTri));
    }
    writeTreeEntityList(treeEntityListTest,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeEntityListTest.obj");



    connectTree(treeConnectVec);
    CrossBarEntityList crossBarEntityList;
    drawConnectBranch(crossBarEntityList);
    writeCrossBarEntityList(crossBarEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");





    /*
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
            int res = createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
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
                calDrawtreePara(tree,isAdaptivePara,scale,para);

                int filterType = -1;
                OpenMesh::Vec3d newBottomPt;
                if(!checkVerticalTrunckCollision(mesh,tree, para,filterType,newBottomPt))
                {
                    drawTree(tree,para,supportTreeTri);
                    drawTreeLine(tree, treeLinePoint);
                    treeEntityList.push_back(std::move(supportTreeTri));

                    if(false && (cnt == 3387))
                    {
                        isAdaptivePara = false;
                        scale = 1.0f;
                        int res = createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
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
                        drawTree(tree,para,supportTreeTriTemp1);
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
                        drawTree(tree,para,supportTreeTriTemp1);
                        treeEntityListFilterTemp2.push_back(std::move(supportTreeTriTemp1));
                        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportTreeDownLink_NoVertical_";
                        pathTemp += QString::number(cnt);
                        pathTemp += ".obj";
                        writeTreeEntityList(treeEntityListFilterTemp2,pathTemp.toStdString());
                    }

                }
                else{

                    if(filterType == 1) //落模型支撑的底部link中心线出现穿模，因为之前的最高点探测区域中有竖直墙壁，此处穿的就是竖直墙壁，修正底部点即可。
                    {
                        tree->bottomPointVec[0]->point = newBottomPt;
                        tree->treeAttr = RETROGRADE;
                        calDrawtreePara(tree,isAdaptivePara,scale,para);
                        drawTree(tree,para,supportTreeTri);
                        drawTreeLine(tree, treeLinePoint);
                        treeEntityList.push_back(std::move(supportTreeTri));
                    }
                    else
                    {
                        if(supportTip.attr == LOWEST_VERT_POINT ||supportTip.attr == LOWEST_LINE_POINT )
                        {
                            bool trimRes = trimTrunck(mesh,tree,para);
                            if(trimRes)
                            {
                                drawTree(tree,para,supportTreeTri);
                                drawTreeLine(tree, treeLinePoint);
                                treeEntityList.push_back(std::move(supportTreeTri));
                            }
                            else
                            {
                                drawTree(tree,para,supportTreeTri);
                                drawTreeLine(tree, treeLinePoint);
                                treeEntityListFilter.push_back(std::move(supportTreeTri));
                            }
                        }
                        else
                        {
                            drawTree(tree,para,supportTreeTri);
                            drawTreeLine(tree, treeLinePoint);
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
                qDebug()<<"cnt=="<<cnt<<"res=="<<res;
                if(false && (cnt == 3))
                {
                    bool res1 = createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                     res1 = createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                     res1 = createOneTree(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
                    res1 = res1;

                }
            }
        }
    }



    writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");
    writeTreeEntityList(treeEntityListFilter,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMeshFilter.obj");

    MeshCommonArg::writePoints( treeLinePoint,"E:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint.obj");
    MeshCommonArg::writePoints( m_CreateTreeFail_errorCode3_PointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail33_errorCode3_PointVec.obj");

    MeshCommonArg::writePoints( m_CreateTreeFail_errorCode1_PointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\CreateTreeFail11_errorCode1_PointVec.obj");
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




    return true;
}
//第一步做简单一些，只考虑一片联通的元素和另一片联通的元素是否存在片与片的联通关系，有联通关系，则两个片内部的顶点需要考虑空间距离，没有联通关系则两个片的点不考虑空间关系。
//局部最低点虽然不在局部最低线上，但局部最低点的周围在局部最低线的周围，这种情况可以先不考虑，大不了这种情况下的点不做过滤，让支撑在这个位置密集些。
bool TreeSupportLib::calSpaceRelation(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMap,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,VertLineFaceRelation& relationOut)
{

    std::map<OpenMesh::VertexHandle,int >& lowestVertToLowestLineMap = relationOut.lowestVertToLowestLineMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToLowestFaceMap= relationOut.lowestVertToLowestFaceMap;
    std::map<int,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestLineToLowestFaceMap= relationOut.lowestLineToLowestFaceMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToSupportFaceMap= relationOut.lowestVertToSupportFaceMap;
    std::map<int,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestLineToSupportFaceMap= relationOut.lowestLineToSupportFaceMap;
    std::map<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> ,ItrCmp>& lowestFaceToSupportFaceMap= relationOut.lowestFaceToSupportFaceMap;

    //构建局部最低点与局部最低线的空间关系
    std::vector<std::set<OpenMesh::VertexHandle>> lowestLineVertSVec;
    for(auto& lowestEdgeV :lowestEdgeVV)
    {
        std::set<OpenMesh::VertexHandle> lowestLineVertSTemp;
        for(auto& lineTemp:lowestEdgeV)
        {
            for(auto& hf:lineTemp)
            {
                OpenMesh::VertexHandle toV = mesh.to_vertex_handle(hf);
                lowestLineVertSTemp.insert(toV);
            }
            lowestLineVertSTemp.insert(mesh.from_vertex_handle(lineTemp[0]));
        }
        lowestLineVertSVec.push_back(std::move(lowestLineVertSTemp));
    }
    for(auto& lowestVert :lowestVertV) //构建点线空间关系
    {
        for(int i=0;i<lowestLineVertSVec.size();i++)
        {
            if(lowestLineVertSVec[i].find(lowestVert) != lowestLineVertSVec[i].cend())
            {
                //lowestVertToLowestLineMap[lowestVert] = lowestEdgeVV.begin()+i;
                lowestVertToLowestLineMap[lowestVert] = i;
            }
        }
    }
    //构建最低点，最低线与最低面的关系
    auto supportLowestFaceVVItr = supportLowestFaceVV.begin();
    int groupId=1;
    std::map<OpenMesh::FaceHandle,int> oldfaceTextureMap;
    std::map<int,std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> idToLowestFaceVVItrMap;
    int oldTextureIndex = -1;
    while(supportLowestFaceVVItr != supportLowestFaceVV.end())
    {
        for(auto& faceTemp: *supportLowestFaceVVItr )
        {
            oldTextureIndex = mesh.texture_index(faceTemp);
            oldfaceTextureMap[faceTemp] = oldTextureIndex;
            mesh.set_texture_index(faceTemp,GROUP_NUM_RELEATION_INIT+groupId);
        }
        idToLowestFaceVVItrMap[groupId] = supportLowestFaceVVItr;
        supportLowestFaceVVItr++;
        groupId++;
    }
    int textureTemp = -1;
    for(auto& ele:lowestVertToRangeFaceMap)
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToLowestFaceGroupItrSet;
        for(auto& faceTemp:ele.second)
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToLowestFaceGroupItrSet.push_back(idToLowestFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToLowestFaceGroupItrSet.size()>0)
            lowestVertToLowestFaceMap[ele.first] = std::move(lowestVertRangeToLowestFaceGroupItrSet); //一个局部最低点周围 可以与多个局部最低面相邻

    }
    for(auto& ele:lowestLinesToRangeFaceMap)
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestLineRangeToLowestFaceGroupItrSet;

        for(auto& lineRangFacePairEle:ele.second)
        {
            for(auto& faceTemp:lineRangFacePairEle.second)
            {
                textureTemp = mesh.texture_index(faceTemp);
                if(textureTemp > GROUP_NUM_RELEATION_INIT)
                {
                    lowestLineRangeToLowestFaceGroupItrSet.push_back(idToLowestFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

                }
            }
        }
        if(lowestLineRangeToLowestFaceGroupItrSet.size()>0)
            lowestLineToLowestFaceMap[ele.first] = std::move(lowestLineRangeToLowestFaceGroupItrSet);//一个局部最低线联通体的周围 可以与多个局部最低面相邻
    }
    for(auto& ele:oldfaceTextureMap)
    {
        mesh.set_texture_index(ele.first,ele.second);
    }
    //构建局部最低点，局部最低线，局部最低面 与悬垂面之间的空间关系
    auto supportFaceVVItr = supportFaceVV.begin();
    int groupId2=1;
    std::map<OpenMesh::FaceHandle,int> oldfaceTextureMap2;
    std::map<int,std::set<std::vector<OpenMesh::FaceHandle>>::iterator> idToSupportFaceVVItrMap;
    int oldTextureIndex2 = -1;
    while(supportFaceVVItr != supportFaceVV.end())
    {
        for(auto& faceTemp: *supportFaceVVItr )
        {
            oldTextureIndex2 = mesh.texture_index(faceTemp);
            oldfaceTextureMap2[faceTemp] = oldTextureIndex2;
            mesh.set_texture_index(faceTemp,GROUP_NUM_RELEATION_INIT+groupId2);
        }
        idToSupportFaceVVItrMap[groupId2] = supportFaceVVItr;
        supportFaceVVItr++;
        groupId2++;
    }
    int textureTemp2 = -1;
    for(auto& ele:lowestVertToRangeFaceMap)
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToSupportFaceGroupItrSet;
        for(auto& faceTemp:ele.second)
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToSupportFaceGroupItrSet.size()>0)
            lowestVertToSupportFaceMap[ele.first] = std::move(lowestVertRangeToSupportFaceGroupItrSet); //一个局部最低点周围 可以与多个悬垂面相邻

    }
    for(auto& ele:lowestLinesToRangeFaceMap)
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestLineRangeToSupportFaceGroupItrSet;

        for(auto& lineRangFacePairEle:ele.second)
        {
            for(auto& faceTemp:lineRangFacePairEle.second)
            {
                textureTemp = mesh.texture_index(faceTemp);
                if(textureTemp > GROUP_NUM_RELEATION_INIT)
                {
                    lowestLineRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

                }
            }
        }
        if(lowestLineRangeToSupportFaceGroupItrSet.size()>0)
            lowestLineToSupportFaceMap[ele.first] = std::move(lowestLineRangeToSupportFaceGroupItrSet);//一个局部最低线联通体的周围 可以与多个悬垂面相邻
    }
    //for(auto& lowestFaceArea: supportLowestFaceVV)
    std::vector<std::vector<OpenMesh::FaceHandle>>::iterator supportLowestFaceVVItr2 = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr2 != supportLowestFaceVV.end())
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestFaceRangeToSupportFaceGroupItrSet;

        for(auto& faceTemp:*supportLowestFaceVVItr2)
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestFaceRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

            }
        }
        if(lowestFaceRangeToSupportFaceGroupItrSet.size()>0)
            lowestFaceToSupportFaceMap[supportLowestFaceVVItr2] = std::move(lowestFaceRangeToSupportFaceGroupItrSet);
        supportLowestFaceVVItr2++;
    }
    for(auto& ele:oldfaceTextureMap2)
    {
        mesh.set_texture_index(ele.first,ele.second);
    }

    return true;
}
//需要建立最低点，最低线，最低面，悬垂面之间的关联关系，在做set插入过程的点距离比较时，只有有关联关系的点才做距离比较，这样的过滤才有意义，不在一组中的点挨得再近也无关。
//对悬垂面的面片的textureIndex 设置特殊值，将分组信息加入其中，这样其他最低点，最低线，最低面就知道自己属于哪一组，同理操作点，线，最低面之间的关联关系的建立。
// std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap中的int 是 lowestEdgeVV中的index
bool TreeSupportLib::samplingTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<SupportTip>& supportTipV)
{

    std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> supportFaceTipV;
    samplingSupportFaceAreasTips(mesh, supportFaceVV,supportFaceTipV);
    std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> > vertAroundTipVec;
    std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMap;
    int lowestVertCnt = 0;
    for(auto& vertTemp:lowestVertV)
    {
        std::vector<SupportTip> vertAroundTip;
        std::set<OpenMesh::FaceHandle> faceInBallVec;
        samplingLowestVertTips(mesh, vertTemp,faceInBallVec,vertAroundTip);
        lowestVertToRangeFaceMap[vertTemp] = std::move(faceInBallVec);
        vertAroundTipVec.emplace_back(vertTemp,std::move(vertAroundTip));

        //test
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestVertAroundFaceSet";
        path+=QString::number(lowestVertCnt) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,lowestVertToRangeFaceMap[vertTemp],path.toStdString());
        lowestVertCnt++;

    }
    //test
    std::vector<QVector3D> pointVec;
    std::vector<QVector3D> lowestPointVec;
    for(auto& supportTipVec:vertAroundTipVec)
    {
        for(auto& supportTip:supportTipVec.second)
            pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert.obj");
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVertTipPoint.obj");
    ///////test end


    int lowestLineCnt = 0;
    std::vector<std::pair<int,std::vector<SupportTip>>> lowestLinesAroundTipVec;
    std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap;
    for(int i=0;i<lowestEdgeVV.size();i++)
    {
        auto& lineSetTemp = lowestEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        samplingLowestLineTips(mesh,lineSetTemp,lineRangeFaceV,lowestLinesAroundTip);
        lowestLinesToRangeFaceMap[i] = std::move(lineRangeFaceV);
        lowestLinesAroundTipVec.emplace_back(i,std::move(lowestLinesAroundTip));

        //test
        std::set<OpenMesh::FaceHandle> lineRangeFaceSet;
        for(auto& ele:lowestLinesToRangeFaceMap[i])
        {
            for(auto& faceTemp:ele.second)
            {
                lineRangeFaceSet.insert(faceTemp);
            }
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestLineAroundFaceSet";
        path+=QString::number(lowestLineCnt) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,lineRangeFaceSet,path.toStdString());
        lowestLineCnt++;
    }

    //test
    std::vector<QVector3D> lowestLineTipVec;
    for(auto& lowestLinesAroundTip:lowestLinesAroundTipVec)
    {
        for(auto& supportTip:lowestLinesAroundTip.second)
            lowestLineTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( lowestLineTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestLineTipVec.obj");
    ///////test end


    std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>> lowestFaceAreaTipVec;
    //for(auto& lowestFaceAreaTemp: supportLowestFaceVV)
    auto supportLowestFaceVVItr = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr != supportLowestFaceVV.end())
    {
        std::vector<SupportTip> lowestOneFaceAreaTip;
        samplingLowestFaceTips(mesh,*supportLowestFaceVVItr,lowestOneFaceAreaTip);
        lowestFaceAreaTipVec.emplace_back(supportLowestFaceVVItr,std::move(lowestOneFaceAreaTip));
        supportLowestFaceVVItr++;
    }
    VertLineFaceRelation spaceRelation;
    calSpaceRelation(mesh,supportFaceVV,lowestEdgeVV, lowestLinesToRangeFaceMap, lowestVertV, lowestVertToRangeFaceMap, supportLowestFaceVV,spaceRelation);

    //std::vector<SupportTip> supportTipV;
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float lowestAnchorDistance = curConfig.supportParaBar.lowestAnchorDistance;
    float anchorDistance = curConfig.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = TreeSupportConfigIns::treeSupportConfig.lowestFaceAnchorDistance;
    SupportTipComparatorWithRelation::updateSpaceRelation(spaceRelation);
    SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTipWithRelation,SupportRelationTipHashCal,SupportTipComparatorWithRelation> tempSet;
    for(auto& vertTemp:lowestVertV) //最低点
    {
        SupportTip supportTipTemp;
        supportTipTemp.point = mesh.point(vertTemp);
        supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);

        SupportTipWithRelation tipRelaTemp;
        tipRelaTemp.point = mesh.point(vertTemp);
        tipRelaTemp.atrr = LOWEST_VERT_POINT;
        tipRelaTemp.lowestVertH = vertTemp;

        const auto& res = tempSet.insert(tipRelaTemp);
        if(res.second)
        {
            supportTipTemp.attr = LOWEST_VERT_POINT;
            supportTipV.push_back(supportTipTemp);
        }


    }

    for(int i=0;i<lowestEdgeVV.size();i++) //最低线上的点
    {
        auto& lineSetTemp = lowestEdgeVV[i];
        for(auto& lineTemp:lineSetTemp)
        {
            for(int k=0;k<lineTemp.size();k++) //局部最低线要么避开线的端点，这个端点如果是局部最低点则会在最低点搜索中出现，避开最低线的端点则一定程度上避开了复杂的顶点周边面片地形。
            {
                auto& hfTemp = lineTemp[k];
                OpenMesh::VertexHandle vertToTemp = mesh.to_vertex_handle(hfTemp);
                OpenMesh::VertexHandle vertFromTemp = mesh.from_vertex_handle(hfTemp);
                OpenMesh::Vec3d pFrom = mesh.point(vertFromTemp);
                OpenMesh::Vec3d pTo = mesh.point(vertToTemp);
                OpenMesh::Vec3d hfDir = pTo-pFrom;
                hfDir.normalize();
                OpenMesh::FaceHandle face1 = mesh.face_handle(hfTemp);
                OpenMesh::FaceHandle face2 = mesh.face_handle(mesh.opposite_halfedge_handle( hfTemp));
                OpenMesh::Vec3d pDir = (mesh.calc_face_normal(face1)+mesh.calc_face_normal(face2))/2;
                float len = mesh.calc_edge_length(hfTemp);
                if(len < lowestAnchorDistance)
                {
                    OpenMesh::Vec3d pCenter = (pTo+pFrom)/2;
                    SupportTip supportTipTemp;
                    supportTipTemp.point = pCenter;
                    //supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);
                    supportTipTemp.normnal = pDir; //方向有待修正？？？


                    SupportTipWithRelation tipRelaTemp;
                    tipRelaTemp.point = pCenter;
                    tipRelaTemp.atrr = LOWEST_LINE_POINT;
                    tipRelaTemp.lowestLineGroupIndex = i;

                    const auto& res = tempSet.insert(tipRelaTemp);
                    if(res.second)
                    {
                        supportTipTemp.attr = LOWEST_LINE_POINT;
                        supportTipV.push_back(supportTipTemp);
                    }

                }
                else
                {
                    OpenMesh::Vec3d startP = pFrom + hfDir*0.5*lowestAnchorDistance;
                    OpenMesh::Vec3d endP = pTo - hfDir*0.5*lowestAnchorDistance;
                    float insertLen = Math3DHelper::distance(startP,endP);
                    int insertPCnt = std::floor(insertLen/(0.3*lowestAnchorDistance))+1;
                    std::vector<OpenMesh::Vec3d> pv;
                    for(int t=0;t<=insertPCnt;t++) //插入
                    {
                        OpenMesh::Vec3d pTemp = startP + (endP-startP)*float(t)/float(insertPCnt);
                        pv.push_back(pTemp);
                    }
                    for(auto& p:pv)
                    {
                        SupportTip supportTipTemp;
                        supportTipTemp.point = p;
                        //supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);
                        supportTipTemp.normnal = pDir; //方向有待修正？？？


                        SupportTipWithRelation tipRelaTemp;
                        tipRelaTemp.point = p;
                        tipRelaTemp.atrr = LOWEST_LINE_POINT;
                        tipRelaTemp.lowestLineGroupIndex = i;

                        const auto& res = tempSet.insert(tipRelaTemp);
                        if(res.second)
                        {
                            supportTipTemp.attr = LOWEST_LINE_POINT;
                            supportTipV.push_back(supportTipTemp);
                        }

                    }
                }

            }
        }
        /* //带端点的局部最低线采样
        for(auto& lineTemp:lineSetTemp)
        {
            for(auto& hfTemp:lineTemp)
            {
                OpenMesh::VertexHandle vertToTemp = mesh.to_vertex_handle(hfTemp);
                OpenMesh::VertexHandle vertFromTemp = mesh.from_vertex_handle(hfTemp);
                OpenMesh::Vec3d pFrom = mesh.point(vertFromTemp);
                OpenMesh::Vec3d pTo = mesh.point(vertToTemp);
                OpenMesh::Vec3d pDir = mesh.calc_vertex_normal(vertToTemp) + mesh.calc_vertex_normal(vertFromTemp);
                pDir = pDir.normalize();
                float len = mesh.calc_edge_length(hfTemp);
                int insertPCnt = -1;
                if(len > lowestAnchorDistance*1.5 )
                {
                    insertPCnt = std::floor(len/lowestAnchorDistance)-1;
                }
                std::vector<OpenMesh::Vec3d> pv;
                for(int t=0;t<insertPCnt;t++) //插入
                {
                    OpenMesh::Vec3d pTemp = pFrom + (pTo-pFrom)*float(t+1)/float(insertPCnt+1);
                    pv.push_back(pTemp);
                }
                for(auto& p:pv)
                {
                    SupportTip supportTipTemp;
                    supportTipTemp.point = p;
                    //supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);
                    supportTipTemp.normnal = pDir; //方向有待修正？？？

                    SupportTipWithRelation tipRelaTemp;
                    tipRelaTemp.point = p;
                    tipRelaTemp.atrr = LOWEST_LINE_POINT;
                    tipRelaTemp.lowestLineGroupIndex = i;
                    const auto& res = tempSet.insert(tipRelaTemp);
                    if(res.second)
                    {
                        supportTipV.push_back(supportTipTemp);
                    }
                }
                SupportTip supportTipTemp;
                supportTipTemp.point = pTo;
                supportTipTemp.normnal = mesh.calc_vertex_normal(vertToTemp);
                supportTipTemp.normnal = pDir; //方向有待修正？？？
                SupportTipWithRelation tipRelaTemp;
                tipRelaTemp.point = pTo;
                tipRelaTemp.atrr = LOWEST_LINE_POINT;
                tipRelaTemp.lowestLineGroupIndex = i;
                const auto& res = tempSet.insert(tipRelaTemp);
                if(res.second)
                {
                    supportTipV.push_back(supportTipTemp);
                }
            }
            if(lineTemp.size() >0)
            {
                OpenMesh::VertexHandle vertTemp = mesh.from_vertex_handle(lineTemp[0]);
                SupportTip supportTipTemp;
                supportTipTemp.point = mesh.point(vertTemp);
                supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);

                SupportTipWithRelation tipRelaTemp;
                tipRelaTemp.point = mesh.point(vertTemp);
                tipRelaTemp.atrr = LOWEST_LINE_POINT;
                tipRelaTemp.lowestLineGroupIndex = i;

                const auto& res = tempSet.insert(tipRelaTemp);
                if(res.second)
                {
                    supportTipV.push_back(supportTipTemp);
                }

            }

        }*/
    }
    for(auto& vertAroundTipTemp:vertAroundTipVec)
    {
        for(auto& tipTemp:vertAroundTipTemp.second)
        {
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_VERT_POINT;
            tipRelaTemp.lowestVertH = vertAroundTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = LOWEST_VERT_POINT;
                supportTipV.push_back(tipTemp);
            }


        }
    }

    for(auto& lowestLinesAroundTipTemp:lowestLinesAroundTipVec)
    {
        for(auto& tipTemp:lowestLinesAroundTipTemp.second)
        {
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_LINE_POINT;
            tipRelaTemp.lowestLineGroupIndex = lowestLinesAroundTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = LOWEST_LINE_POINT;
                supportTipV.push_back(tipTemp);
            }


        }
    }

    SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
    for(auto& lowestFaceAreaTipTemp:lowestFaceAreaTipVec)
    {
        for(auto& tipTemp:lowestFaceAreaTipTemp.second)
        {
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_FACE_POINT;
            tipRelaTemp.lowestFaceAreaItr = lowestFaceAreaTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = LOWEST_FACE_POINT;
                supportTipV.push_back(tipTemp);
            }


        }
    }
    SupportTipComparator::updateDistance(anchorDistance);
    for(auto& supportFaceTipTemp:supportFaceTipV)  //这种简单叠加的距离比较方式会导致不在同一个区域，本无关联的支撑点，单纯因为距离靠得近导致被过滤，需要考虑解决这种问题。
    {
        for(auto& tipTemp:supportFaceTipTemp.second)
        {
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = SUPPORT_FACE_POINT;
            tipRelaTemp.supportAreaItr = supportFaceTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = SUPPORT_FACE_POINT;
                supportTipV.push_back(tipTemp);
            }

        }
    }


    //test
    std::vector<QVector3D> supportTipVTipVec;
    for(auto& supportTip:supportTipV)
    {
            supportTipVTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( supportTipVTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportTipVec.obj");
    ///////test end

    return true;

}

bool TreeSupportLib::samplingSupportFaceAreasTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.supportParaBar.borderOffset;
    float anchorDistance = curConfig.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1e4f;
    std::vector<SupportTip> oneAreaTip;
  //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域
    auto supportFaceVVItr = supportFaceVV.begin();
    while(supportFaceVVItr != supportFaceVV.end())
    {
         oneAreaTip.clear();
         std::vector<SupportTip> faceSamplingPointV;
         const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
         samplingFaceTips(mesh, supportArea, faceSamplingPointV);


         /* 偏置，边缘加强采样功能暂时关闭。
         std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
         MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);
         std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
         for(auto& line:boundaryLineResVec)
         {
             std::vector<QVector3D> contourTemp;
             MeshCommonArg::convertHfeBoundary2Contour(mesh,line,contourTemp);
             contourVec.push_back(std::move(contourTemp));
         }
         std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
         MeshCommonArg::offset_contours(contourVec, supportAreaBoundaryOffsetDis + TreeSupportConfigIns::treeSupportConfig._areaRoudDensity,offsetFilterContours);
         std::vector<std::vector<PointInPolygon::Point>> contoursPolygen;
         MeshCommonArg::exchangeContourFromQvec2PolygonPoint(offsetFilterContours,contoursPolygen );
         std::vector<std::vector<std::vector<PointInPolygon::Point>>> classifyContoursPolygonVec;
         MeshCommonArg::classifyContours(contoursPolygen,classifyContoursPolygonVec); //对偏置后的轮廓线完成了分组，每组中的0序号是外层轮廓线
         std::vector<OpenMesh::Vec3d> faceSamplingPointOffetFilterV;
         faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
         for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const OpenMesh::Vec3d& p){
                PointInPolygon::Point polygonP(static_cast<long long>(p[0]*kScale),static_cast<long long>(p[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                }
         });
         std::vector<std::vector<QVector2D>> offsetBoundaryContours;
         MeshCommonArg::offset_contours(contourVec, supportAreaBoundaryOffsetDis,offsetBoundaryContours);
         std::vector<std::vector<QVector2D>> boundaryInterpolationContours;
         boundary2DInterpolation(offsetBoundaryContours,boundaryInterpolationContours);
         QVector3D up_direction(0,0,1);
         size_t intersect_id;
         QVector3D intersect_pt;
         std::vector<OpenMesh::FaceHandle> faceArea;
         bool isHitFront;
         for(auto& line:boundaryInterpolationContours)//边缘加强采样的点
         {
            for(auto& p:line)
            {

                bool res = m_meshBvh.intersect(p, up_direction,intersect_id, intersect_pt,supportArea,isHitFront);
                if(res&&isHitFront)
                {
                    faceSamplingPointOffetFilterV.emplace_back(intersect_pt[0],intersect_pt[1],intersect_pt[2]);
                }
            }
         }*/

       // SupportTipComparator::updateDistance(50);
       //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);


         //方便调试，暂时不做随机处理
         unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
         //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
            SupportTipComparator::updateDistance(anchorDistance);
         std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;
         for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
         {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

         }

         supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
         supportFaceVVItr++;
    }


    //});
    return true;
}
//此处对于小区域内每个线段都很短，但弯曲又很厉害的情况，插值可以考虑更好的方法？？
void TreeSupportLib::boundary2DInterpolation(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<QVector2D>>& contoursOut)
{
    std::vector<QVector2D> lineNew;
    float dis = 0.f;
    QVector2D insertP;
    int index = 1;
    for(auto& line:contoursInput)
    {
        lineNew.clear();
        QVector2D cur = line[0];
        lineNew.push_back(cur);
        for(int i=1;i<=line.size();i++)
        {
            index = i%line.size();
            dis = cur.distanceToPoint(line[index]);
            if(dis < TreeSupportConfigIns::treeSupportConfig._areaRoudDensity)
            {
                continue;
            }
            else
            {
                if(dis > 1.5*TreeSupportConfigIns::treeSupportConfig._areaRoudDensity)
                {
                    int seg = std::ceil(dis/TreeSupportConfigIns::treeSupportConfig._areaRoudDensity)-1; //插入 seg 个点
                    for(int j=0;j<seg;j++)
                    {
                        insertP = cur + (line[index]-cur)*(float(j+1)/(seg+1));
                        lineNew.push_back(insertP);
                    }
                }
                cur = line[index];
               lineNew.push_back(cur);
            }
        }
        lineNew.pop_back(); //去除最后一次重复添加的起始点
        contoursOut.push_back(lineNew);
    }

}

bool TreeSupportLib::samplingLowestVertTips(MyMesh& mesh,OpenMesh::VertexHandle centerVert,std::set<OpenMesh::FaceHandle>& faceInBallVecOut,std::vector<SupportTip>& vertAroundTip)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float reinforceBallR = curConfig.supportParaBar.reinforceHeight;
    float lowestAnchorDistance = curConfig.supportParaBar.lowestAnchorDistance;
    //std::set<OpenMesh::FaceHandle> faceInBallVecOut;
    OpenMesh::Vec3d centerVertP = mesh.point(centerVert);
    MeshCommonArg::getBallRegionFacesByVertHandle(mesh,centerVert,reinforceBallR, faceInBallVecOut); //有一种情况，球体半径范围内内环朝下，中环朝上，外环再朝下，这样外环也会被搜索出来加支撑，这种情况认为是合理的。
    std::vector<SupportTip> faceSamplingPointV;
    for(auto& faceTemp:faceInBallVecOut)
    {
        if(mesh.texture_index(faceTemp) == UP_FACE_INDEX)
            continue;
        samplingOneFaceTips(mesh,faceTemp, faceSamplingPointV);
    }

    unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
     //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));

    SupportTipComparator::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;

    for(auto& supportPTemp: faceSamplingPointV)
    {
        if(Math3DHelper::distance(supportPTemp.point,centerVertP) > reinforceBallR)
            continue;
        const auto& res = tempSet.insert(supportPTemp);
        if(res.second)
        {
            vertAroundTip.push_back(supportPTemp);
        }

    }

    return true;
}
bool TreeSupportLib::samplingLowestFaceTips(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,std::vector<SupportTip>& lowestOneFaceAreaTip)
{
     const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float lowestAnchorDistance = TreeSupportConfigIns::treeSupportConfig.lowestFaceAnchorDistance;
    std::vector<SupportTip> faceSamplingPointV;
    samplingFaceTips(mesh, supportLowestFaceV,faceSamplingPointV);
    SupportTipComparator::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;
    for(auto& supportPTemp:faceSamplingPointV)
    {
       const auto& res = tempSet.insert(supportPTemp);
       if(res.second)
       {
            lowestOneFaceAreaTip.push_back(supportPTemp);
       }
    }
    return true;
}
//一簇最低线的周围采样，多簇需要多次循环调用
bool TreeSupportLib::samplingLowestLineTips(MyMesh& mesh,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& lineRangeFaceVOut,std::vector<SupportTip>& lowestLinesAroundTip)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float reinforceBallR = curConfig.supportParaBar.reinforceHeight;
    float lowestAnchorDistance = curConfig.supportParaBar.lowestAnchorDistance;

    //std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceVOut;
    for(auto& line:supportEdgeVV)
    {
        for(auto& hfe:line)
        {
            std::set<OpenMesh::FaceHandle> faceInCylinderVec;
            //MeshCommonArg::getCylinderRegionFacesByHalfedgFilterUpFace(mesh, hfe,reinforceBallR,faceInCylinderVec);
            MeshCommonArg::getCylinderRegionFacesByHalfedg(mesh, hfe,reinforceBallR,faceInCylinderVec); //这个函数不过滤边周围的朝上的面片，这样方便检查最低线是否查找正确，不正确的区域导入程序运行即可跟踪调试。
            lineRangeFaceVOut.emplace_back(hfe,faceInCylinderVec);
        }
    }
    std::vector<SupportTip> faceSamplingPointV;
    SupportTipComparator::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;
    for(auto& aroundFaceSetP:lineRangeFaceVOut)
    {
        OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(aroundFaceSetP.first);
        OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(aroundFaceSetP.first);

        OpenMesh::Vec3d fromP = mesh.point(vFrom);
        OpenMesh::Vec3d toP = mesh.point(vTo);
        OpenMesh::Vec3d hfDir = toP - fromP;
        hfDir.normalize();
        OpenMesh::Vec3d pCross;
        OpenMesh::Vec3d fnTemp;
        for(auto& faceTemp:aroundFaceSetP.second)
        {
            if(mesh.texture_index(faceTemp) == UP_FACE_INDEX)
               continue;
            fnTemp = mesh.calc_face_normal(faceTemp);
            if(std::abs(Math3DHelper::dotProduct(fnTemp,hfDir)) > std::cos(Math3DHelper::angleToRadian(70)))//这类面片通常不在该边的两侧，而是顶点附近的面片，角度上不需要加强支撑的区域
               continue;
            samplingOneFaceTips(mesh,faceTemp, faceSamplingPointV);
            for(auto& supportPTemp:faceSamplingPointV)
            {
               Math3DHelper::getVerticalPoint(fromP,toP, supportPTemp.point, pCross);
               if(Math3DHelper::distance(supportPTemp.point,pCross) < reinforceBallR)
               {
                    if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                    {
                        const auto& res = tempSet.insert(supportPTemp);
                        if(res.second)
                        {
                            lowestLinesAroundTip.push_back(supportPTemp);
                        }
                    }
               }
            }

        }
    }
    unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
    //std::shuffle(lowestLinesAroundTip.begin(), lowestLinesAroundTip.end(), std::default_random_engine (seed)); //因为需要在最低线的两侧均匀插入支撑点，所以需要打乱，这样后续存入set时才可以随机存入。

    return true;
}
bool TreeSupportLib::samplingOneFaceTips(MyMesh& mesh,OpenMesh::FaceHandle face, std::vector<SupportTip>& faceSamplingPointV)
{
    std::vector<SupportTip> tipv; //存放面片顶点
    OpenMesh::Vec3d pTemp;
    OpenMesh::Vec3d normalTemp;
    OpenMesh::Vec3d seg1P;
    OpenMesh::Vec3d seg2P;
    for(const auto& vertTemp : mesh.fv_range(face))
    {
        pTemp = mesh.point(vertTemp);
        normalTemp = mesh.calc_face_normal(face);

        tipv.push_back({pTemp,normalTemp});
        faceSamplingPointV.push_back(tipv[tipv.size()-1]);
    }
    double edgeLen = Math3DHelper::distance(tipv[0].point,tipv[1].point);
    int seg1 = std::ceil(edgeLen/TreeSupportConfigIns::treeSupportConfig._areaInsideDensity);
    for(int i=0;i<seg1;i++) //面片内部插点
    {
        seg1P = (tipv[1].point-tipv[0].point)*(float(i+1)/(seg1+1)) + tipv[0].point;
        double seg1pToV2Len = Math3DHelper::distance(tipv[2].point,seg1P);
        int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigIns::treeSupportConfig._areaInsideDensity);
        for(int j=0;j<seg2;j++)
        {
            seg2P = (seg1P-tipv[2].point)*(float(j+1)/(seg2+1)) + tipv[2].point;
            normalTemp = mesh.calc_face_normal(face);
            faceSamplingPointV.push_back({seg2P,normalTemp});
        }
    }
    return true;

}
//面片支撑点的初步采样，顶点会作为采样点。
bool TreeSupportLib::samplingFaceTips(MyMesh& mesh, const std::vector<OpenMesh::FaceHandle>& supportArea, std::vector<SupportTip>& faceSamplingPointV)
{

    std::vector<SupportTip> tipv; //存放面片顶点
    OpenMesh::Vec3d seg1P;
    OpenMesh::Vec3d seg2P;

    faceSamplingPointV.clear();
    OpenMesh::Vec3d pTemp;
    OpenMesh::Vec3d normalTemp;

    int faceIndextest = -1;
    int testCnt = 0;
    QVector3D pTest ;
    for(auto& faceTemp:supportArea)
    {
        tipv.clear();
        for(const auto& vertTemp : mesh.fv_range(faceTemp))
        {
            pTemp = mesh.point(vertTemp);
            normalTemp = mesh.calc_face_normal(faceTemp);

            tipv.push_back({pTemp,normalTemp});
            faceSamplingPointV.push_back(tipv[tipv.size()-1]);
        }
        double edgeLen = Math3DHelper::distance(tipv[0].point,tipv[1].point);
        int seg1 = std::ceil(edgeLen/TreeSupportConfigIns::treeSupportConfig._areaInsideDensity);
        for(int i=0;i<seg1;i++) //面片内部插点
        {
            seg1P = (tipv[1].point-tipv[0].point)*(float(i+1)/(seg1+1)) + tipv[0].point;
            double seg1pToV2Len = Math3DHelper::distance(tipv[2].point,seg1P);
             int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigIns::treeSupportConfig._areaInsideDensity);
             for(int j=0;j<seg2;j++)
             {
                 seg2P = (seg1P-tipv[2].point)*(float(j+1)/(seg2+1)) + tipv[2].point;
                 normalTemp = mesh.calc_face_normal(faceTemp);
                 faceSamplingPointV.push_back({seg2P,normalTemp});
                 /* //test 手动支撑
                 if(testCnt==0)
                 {
                    pTest = {(float)seg2P[0],(float)seg2P[1],(float)seg2P[2]};
                    faceIndextest = m_faceIDToTriIndexMapS[MAIN_MESH][faceTemp.idx()];
                    testCnt++;
                 }
                 */

             }
        }
    }
    if(testCnt==1) //test 手动支撑
    {
        AnycubicSupport::TreeEntity supportTreeTriOut;
        addTreeByHandle(pTest,faceIndextest,MAIN_MESH,supportTreeTriOut);
        MyMesh meshSupport;
        QList<GeomTriangle> originModel;
        GeomTriangle geoTri;
        int cntCone = 0;
        TreeEntityList treeEntityList;
        treeEntityList.push_back(supportTreeTriOut);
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
                pathTemp += ".stl";
                util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
            }

        }
        //util::saveToBinaryStl(originModel,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_addSupportByHandle.stl");

    }

    return true;
}

bool TreeSupportLib::searchSupportArea( MyMesh& mesh, GeomTrianglesType type,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV)
{



    seperatorFaces(mesh,m_supportFaceSMap[type],supportFaceVV); //得到各个需要支撑的面片区域
    findLowestVert(mesh, m_bigDegreeDownFaceSMap[type],m_supportFaceSMap[type],supportVertV);
    findSupportLine(mesh,m_bigDegreeDownFaceSMap[type], m_supportFaceSMap[type],supportEdgeVVV);
    findLowestFace(mesh,m_supportFaceSMap[type], supportLowestFaceVV);

   // supportVertV.clear();
   // supportEdgeVVV.clear();
   // supportLowestFaceVV.clear();


    //test
    std::set<OpenMesh::FaceHandle> supportLowestFaceSet;
    for(auto& area:supportLowestFaceVV)
    {
        for(auto& faceTemp:area)
        {
            supportLowestFaceSet.insert(faceTemp);
        }
    }
    MeshCommonArg::writeOutFaceSet(mesh,supportLowestFaceSet,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestFaceSet.stl");
    std::set<OpenMesh::FaceHandle> supportFaceSet;
    for(auto& area:supportFaceVV)
    {
        for(auto& faceTemp:area)
        {
            supportFaceSet.insert(faceTemp);
        }
    }
    MeshCommonArg::writeOutFaceSet(mesh,supportFaceSet,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceSet.stl");
    std::vector<QVector3D> pointVec;
    for(auto& vertTemp:supportVertV)
    {
        OpenMesh::Vec3d p = mesh.point(vertTemp);
        pointVec.emplace_back(p[0],p[1],p[2]);
    }
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestPoint.obj");
    std::vector<QVector3D> lineVec;
    for(auto& oneClusterEle: supportEdgeVVV)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                 OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                 OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVec.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVec.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    MeshCommonArg::writePoints( lineVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLine.obj");

    //过滤线
     std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>::iterator oneClusterItr = supportEdgeVVV.begin();
    while(oneClusterItr != supportEdgeVVV.end())
    {
        std::set<std::vector<OpenMesh::HalfedgeHandle>>::iterator oneLineItr = (*oneClusterItr).begin();
        while(oneLineItr != (*oneClusterItr).end())
        {
            double lineLen = MeshCommonArg::calLineLen(mesh,*oneLineItr);
            if( lineLen < TreeSupportConfigIns::treeSupportConfig._minLineLength)
            {
                oneLineItr = oneClusterItr->erase(oneLineItr); //暂时不过滤，测试用
            }
            else
            {
                oneLineItr++;
            }
        }
        //if(oneLineItr != (*oneClusterItr).end() && oneLineItr->size() == 0)
        if( oneClusterItr->size() == 0)
        {
            oneClusterItr = supportEdgeVVV.erase(oneClusterItr);
        }
        else
        {
            oneClusterItr++;
        }
    }

    std::vector<QVector3D> lineVecFilter;
    for(auto& oneClusterEle: supportEdgeVVV)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                 OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                 OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVecFilter.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVecFilter.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVecFilter.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    //MeshCommonArg::writePoints( lineVecFilter,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLineFilter.obj");


    /*
    std::set<OpenMesh::VertexHandle> lineVertSet; //所有线的点
    for(auto& line:supportEdgeVV)
    {
        for(auto& hfe: line)
        {
            lineVertSet.insert(mesh.to_vertex_handle(hfe));
        }
        lineVertSet.insert(mesh.from_vertex_handle(line[0]));
    }
    std::vector<OpenMesh::VertexHandle>::iterator lowestVertItr = supportVertV.begin();
    while(lowestVertItr != supportVertV.end()) //过滤局部最低点已经包含在 支撑线 中的 局部最低点。
    {
        if(lineVertSet.find(*lowestVertItr) != lineVertSet.end())
        {
            lowestVertItr = supportVertV.erase(lowestVertItr);
        }
        else
        {
            lowestVertItr++;
        }
    }
    */


    return true;
}

//找出的支撑线是网状的，一个探测种子半边可以反向探测，每次探测到的线都是独立的线，所以这些独立线之间可能有公共的点。
bool TreeSupportLib::findSupportLine(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV)
{
    std::set<OpenMesh::HalfedgeHandle> hfEdgeSet;
    std::set<OpenMesh::HalfedgeHandle> visitHfEdgeSet;
    for(auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& hfe:mesh.fh_range(face))
        {
            hfEdgeSet.insert(hfe);
        }
    }
    for(auto& face:supportFaceSet)
    {
        for(const auto& hfe:mesh.fh_range(face))
        {
            hfEdgeSet.insert(hfe);
        }
    }
    auto isSupportLowestLine = [&](OpenMesh::HalfedgeHandle hfeSeed)->bool{
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfeSeed);
        OpenMesh::FaceHandle oppositFace = mesh.face_handle(oppositHf);
        OpenMesh::Vec3d hfeDir = mesh.calc_edge_vector(hfeSeed).normalize();
        float lineDotValue = Math3DHelper::dotProduct(hfeDir,OpenMesh::Vec3d(0,0,-1) );
        if(std::abs(lineDotValue) > std::cos( Math3DHelper::angleToRadian(90-TreeSupportConfigIns::treeSupportConfig._supportLineSlantingAngle)) ) //超出阈值不是支撑线
        {
            return false;
        }
        OpenMesh::FaceHandle hfeSeedFace = mesh.face_handle(hfeSeed);
        if(!hfeSeedFace.is_valid())
            return false; // 边界边不认为是局部最低线
        float seedArea = mesh.calc_face_area(hfeSeedFace);
        if(seedArea < 1e-2)
            return false;
        OpenMesh::Vec3d hfeSeedFaceNormal = mesh.calc_face_normal(hfeSeedFace);
        OpenMesh::Vec3d hfeCrossDown = Math3DHelper::crossProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1));

        if(Math3DHelper::dotProduct(hfeCrossDown,hfeDir) <= 1e-4 || !oppositFace.is_valid())//hfeSeed的面片位于该半边下方，或者 hfeSeed 是边界边，对于边界边直接避开，不作为支撑线
        {
            return false;
        }
        float seedOppositeArea = mesh.calc_face_area(oppositFace);
        if(seedOppositeArea < 1e-2) //有的面片是异常面片，没有面积，三点几乎共线的面片
            return false;
        OpenMesh::Vec3d oppositFaceNormal = mesh.calc_face_normal(oppositFace);

        OpenMesh::Vec3d oppositHfeCrossDown = Math3DHelper::crossProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1));
        if(Math3DHelper::dotProduct(oppositHfeCrossDown,hfeDir) >= -1e-4 )//hfeSeed的对向面片位于该半边下方
        {
           return false;
        }
        if(mesh.texture_index(hfeSeedFace)==UP_FACE_INDEX && mesh.texture_index(oppositFace)==UP_FACE_INDEX )
        {
            return false;
        }
        OpenMesh::Vec3d hfeCrossOpposite = Math3DHelper::crossProduct(hfeSeedFaceNormal,oppositFaceNormal);
        if(Math3DHelper::dotProduct(hfeCrossOpposite,hfeDir) < 0 )//两张纸片挨着，两个面片的正向在内侧，相对着，这种情况舍弃，需要两个正向背对着的面片
        {
            return false;
        }

        if(Math3DHelper::dotProduct(hfeSeedFaceNormal,oppositFaceNormal) > std::cos(Math3DHelper::angleToRadian(10)) ) //5 两个面夹角太小，接近平整展开的形态
        {
            return false;
        }
        if(Math3DHelper::dotProduct(hfeSeedFaceNormal,oppositFaceNormal) < std::cos(Math3DHelper::angleToRadian(172)) ) //两个近乎竖直的面片挨着，太薄了，这种情况直接认定为异常情况，即便加支撑也没法添加到这么薄的区域。
        {
            return false;
        }


         OpenMesh::Vec3d planeDir = Math3DHelper::crossProduct(Math3DHelper::crossProduct(hfeDir,OpenMesh::Vec3d(0,0,-1)) , hfeDir);
         planeDir = planeDir.normalize();
         if( std::abs(Math3DHelper::dotProduct(planeDir,hfeSeedFaceNormal) ) > std::cos( Math3DHelper::angleToRadian( TreeSupportConfigIns::treeSupportConfig._supportFaceBesidelineSlantingAngle)) || std::abs(Math3DHelper::dotProduct(planeDir,oppositFaceNormal) ) > std::cos( Math3DHelper::angleToRadian(TreeSupportConfigIns::treeSupportConfig._supportFaceBesidelineSlantingAngle))  ) //局部最低线两侧面片必须与顺着中间边的平面有一定的张角，否则认为不构成最低线
         {
             return false;
         }

         //有一个面片是接近水平的
         if(
              Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(10))
             )
         {
             return false;
         }
         if(
              ( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(10)) ))
         {
             return false;
         }
/*
         if(( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) < std::cos(Math3DHelper::angleToRadian(85)) )
             && Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(5))
            )
         {
             return false;
         }
         if(Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) < std::cos(Math3DHelper::angleToRadian(85))
             && ( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(5)) ))
         {
              return false;
         }
*/

         if(std::abs( hfeSeedFaceNormal[2]-(1)) < 1e-2)
         {
             hfeSeedFaceNormal = hfeSeedFaceNormal;
         }
         if(std::abs( hfeSeedFaceNormal[2]-(-1)) < 1e-2)
         {
             hfeSeedFaceNormal = hfeSeedFaceNormal;
         }
         if(std::abs( oppositFaceNormal[2]-(1)) < 1e-2)
         {
             oppositFaceNormal = oppositFaceNormal;
         }
         if(std::abs( oppositFaceNormal[2]-(-1)) < 1e-2)
         {
             oppositFaceNormal = oppositFaceNormal;
         }
        return true;
    };
    auto setVisit = [&](OpenMesh::HalfedgeHandle hfe){
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfe);
        mesh.status(hfe).set_selected(true);
        visitHfEdgeSet.insert(hfe);
        mesh.status(oppositHf).set_selected(true);//不做 oppositFace.is_valid() && mesh.texture_index(oppositFace) != UP_FACE_INDEX 判断
        visitHfEdgeSet.insert(oppositHf);// 去除这种逻辑判断，对于边界半边，朝向上方的面片半边也去设置，只要其他地方不会对这类半边设置 select属性即可，这样做简化逻辑
    };
    //test
    /*
    for(auto& edge:hfEdgeSet)
    {
       bool isSupportLowestLine1 = isSupportLowestLine(edge);
       OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(edge);
        bool isSupportLowestLine2 = isSupportLowestLine(edge);
        if( isSupportLowestLine1 != isSupportLowestLine2 )
        {
                isSupportLowestLine1 = isSupportLowestLine1;
        }
        else
        {
             isSupportLowestLine1 = isSupportLowestLine1;
        }
    }
    */


     std::set<std::vector<OpenMesh::HalfedgeHandle>> supportEdgeVV;
    while(hfEdgeSet.size()>0)//此处可考虑改成并发
    {
        auto itr = hfEdgeSet.begin();
        OpenMesh::HalfedgeHandle hfeSeed = *itr;
        hfEdgeSet.erase(itr);
        if(mesh.status(hfeSeed).selected())
            continue;
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfeSeed);
        if(!isSupportLowestLine(hfeSeed))
        {
            setVisit(hfeSeed);
            continue;
        }
        else
        {
            isSupportLowestLine(hfeSeed);
        }
        //这条种子边两侧是 （UP_FACE_INDEX,MAX_DEGREE_DOWN_INDEX） 或者  （ MAX_DEGREE_DOWN_INDEX,MAX_DEGREE_DOWN_INDEX ）
         std::set<OpenMesh::HalfedgeHandle> childSeedSet;
         childSeedSet.insert(hfeSeed);
         supportEdgeVV.clear(); //一簇支撑线，一簇中有很多条支撑线，这些支撑线是联通的
        while(childSeedSet.size()>0)
        {
            auto itr = childSeedSet.begin();
            OpenMesh::HalfedgeHandle hfeChildSeed = *itr;
            childSeedSet.erase(itr);
            if(mesh.status(hfeChildSeed).selected())//有可能之前的探测出现环状，导致之前的子种子半边不再需要探测
                continue;
             OpenMesh::VertexHandle fromVert = mesh.from_vertex_handle(hfeChildSeed);
             for(const auto& hfTemp: mesh.voh_range(fromVert))//检测探测半边的起点的其他方向是否也符合探测条件
             {
                if(hfTemp == hfeChildSeed)
                    continue;
                if(mesh.status(hfTemp).selected())//不去重复探测
                    continue;
                if(isSupportLowestLine(hfTemp))
                {
                    isSupportLowestLine(hfTemp);
                    childSeedSet.insert(hfTemp); //这是要探测的种子的其他方向
                }
                else
                {
                    setVisit(hfTemp);
                }
             }
             std::vector<OpenMesh::HalfedgeHandle> searchLine;
             OpenMesh::HalfedgeHandle curHf = hfeChildSeed;
             OpenMesh::HalfedgeHandle nextHf = curHf;
            while(true)
            {
                searchLine.push_back(curHf);
                setVisit(curHf);
                OpenMesh::VertexHandle toVert = mesh.to_vertex_handle(curHf);
                int cnt = 0;
                for(const auto& hfTemp: mesh.voh_range(toVert)) //探测下一条边
                {
                    if(mesh.status(hfTemp).selected())//不去重复探测
                        continue;
                   if(hfTemp == mesh.opposite_halfedge_handle(curHf)) //探测到和自己的逆向边
                   {
                       mesh.status(hfTemp).set_selected(true);
                       visitHfEdgeSet.insert(hfTemp);
                       continue;
                   }
                   if(isSupportLowestLine(hfTemp))
                   {
                       isSupportLowestLine(hfTemp);
                        if(cnt==0)
                        {
                            nextHf = hfTemp; //下一次的探测
                            cnt++;
                        }
                        else
                        {
                            childSeedSet.insert(hfTemp); //探测到分叉口，作为下次路线探测的子种子
                        }
                   }
                   else
                   {
                       setVisit(hfTemp);
                   }

                }
                if(cnt==0) //当前次的探测结束，没有探测到有效的下一条半边
                {
                   break;
                }
                else
                {
                    curHf = nextHf;

                }

            }
             supportEdgeVV.insert(searchLine); //探测到的一条线
        }
        if(supportEdgeVV.size()>0)
            supportEdgeVVV.push_back(supportEdgeVV);
    }
    for(auto& hfe:visitHfEdgeSet)
    {
        mesh.status(hfe).set_selected(false);
    }

    return true;
}

bool TreeSupportLib::findLowestFace(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& allSupportFaceSet,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV)
{

    std::set<OpenMesh::FaceHandle> allLowstFaceSet;
    OpenMesh::Vec3d fn;
    OpenMesh::Vec3d verticalN(0,0,-1);
    float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigIns::treeSupportConfig._lowestFaceAngle ));
    for(auto& faceTemp:allSupportFaceSet)
    {
        OpenMesh::Vec3d fn = mesh.calc_face_normal(faceTemp);
        if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue)
        {
             allLowstFaceSet.insert(faceTemp);
        }
    }
    std::set<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVS;
    seperatorFaces(mesh,allLowstFaceSet,supportLowestFaceVS);
    for(auto& area:supportLowestFaceVS)
    {
        supportLowestFaceVV.push_back(area);
    }
    return true;
}

//寻找的线中可能包含最低点，需要后续做过滤
bool TreeSupportLib::findLowestVert(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut)
{

    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    std::set<OpenMesh::VertexHandle> allVert;
    for(const auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVert.insert(vert);
        }
    }
    for(const auto& face:supportFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVert.insert(vert);
        }
    }
     std::set<OpenMesh::VertexHandle> nextNeighborVertSetTemp;
     std::set<OpenMesh::VertexHandle> nextNeighborVertSet;
      std::set<OpenMesh::VertexHandle> visitVertSet;
      std::set<OpenMesh::FaceHandle> visitFaceSet;
    for(const auto& vert:allVert)  //此处可以想想如何改成可独立并发，不会相互影响
    {

        faceTextrueMap.clear();
        int neighborNum = TreeSupportConfigIns::treeSupportConfig._neighborSearchNum;
        float neighborArea = 0.f;  //TreeSupportConfigIns::treeSupportConfig._neighborSearchArea;

        nextNeighborVertSet.clear();
        nextNeighborVertSet.insert(vert);
        visitVertSet.clear();
        mesh.status(vert).set_selected(true); //当前领域点设置为已遍历
        visitVertSet.insert(vert);
        visitFaceSet.clear();

         OpenMesh::Vec3d centerVertP = mesh.point(vert);
         bool isLowestVert = true;
        for(int i=0; i<neighborNum; i++) //周围领域遍历,一个个领域依序遍历
        {
            nextNeighborVertSetTemp.clear();
            for(auto& vertTemp:nextNeighborVertSet )//下一个领域的点，通过下一领域的点寻找下一领域的面片，面片中再找出下下一领域的点
            {

                for(const auto& faceTemp: mesh.vf_range(vertTemp))
                {
                    if(mesh.texture_index(faceTemp) != VISIT_FLAG)//顶点的扩增一领域面片
                    {
                          neighborArea += mesh.calc_face_area(faceTemp);
                          faceTextrueMap[faceTemp] = mesh.texture_index(faceTemp);
                          mesh.set_texture_index(faceTemp,VISIT_FLAG);
                          visitFaceSet.insert(faceTemp);
                          for(const auto& fvTemp:mesh.fv_range(faceTemp))
                          {
                              if(!mesh.status(fvTemp).selected())
                              {
                                    visitVertSet.insert(fvTemp);
                                    mesh.status(fvTemp).set_selected(true);
                                    nextNeighborVertSetTemp.insert(fvTemp); //下下一个领域的顶点
                              }
                          }

                    }
                }
            }
            for(auto& neigVert:nextNeighborVertSetTemp)
            {
                OpenMesh::Vec3d neigVertP = mesh.point(neigVert);
                if(neigVertP[2] < (centerVertP[2] + 1e-3) ) //有点落在中心点下方，那么中心点就不是局部最低点
                {
                    isLowestVert = false;
                    break;
                }
            }
            if(!isLowestVert)
            {
                break;
            }
            if(i>0) //局部最低点扩增超出了面积范围，则继续作为最低点，结束判断
            {
                if(neighborArea > TreeSupportConfigIns::treeSupportConfig._neighborSearchArea) //中心点周围领域面积超出要求范围，那么不用再扩增，这个就是最低点
                {
                    isLowestVert = true;
                    break;
                }
            }
            nextNeighborVertSet = nextNeighborVertSetTemp;
        }
        for(auto& visitVert:visitVertSet)
        {
            mesh.status(visitVert).set_selected(false);
        }
        for(auto& faceTemp: visitFaceSet)
        {
            mesh.set_texture_index(faceTemp,faceTextrueMap[faceTemp]);
        }

        if(!isLowestVert) //不是局部最低，则遍历下一个点
        {
            continue;
        }
        else
        {
            supportVertVOut.push_back(vert);
        }
        /*
        for(auto& ele:faceTextrueMap) //函数处理结束，恢复texttrue
        {
            mesh.set_texture_index(ele.first,ele.second);

        }*/
    }

    return true;
}

bool TreeSupportLib::seperatorFaces(MyMesh& mesh,std::set<OpenMesh::FaceHandle> allFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& faceAreaSet)
{
    //分类 allFaceSet
    int groupNumInit  = GROUP_NUM_INIT;
    int groupNum = groupNumInit;
   std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
#pragma omp parallel for
    for(auto& facetemp:allFaceSet)
    {
       faceTextrueMap[facetemp] = mesh.texture_index(facetemp);
       mesh.set_texture_index(facetemp,groupNumInit);
    }
    std::set<OpenMesh::FaceHandle> searchFaceSet;
    std::vector<OpenMesh::FaceHandle> oneAreaFaceVec;
    while(allFaceSet.size()>0)
    {
        auto itr = allFaceSet.begin();
        OpenMesh::FaceHandle faceSeed = *itr;
        allFaceSet.erase(itr);
        if(mesh.texture_index(faceSeed) >  groupNumInit) //被遍历过
        {
            continue;
        }
        groupNum++;
        searchFaceSet.clear();
        oneAreaFaceVec.clear();
        searchFaceSet.insert(faceSeed);
        oneAreaFaceVec.push_back(faceSeed);
        while(searchFaceSet.size()>0)
        {
            auto itr = searchFaceSet.begin();
            OpenMesh::FaceHandle faceCenterTemp = *itr;
            searchFaceSet.erase(itr);
           for(const auto& faceTemp:mesh.ff_range(faceCenterTemp))
           {
               if(mesh.texture_index(faceTemp) != groupNumInit) //不属于当前区域,或者已经遍历过的
               {
                   continue;
               }

               oneAreaFaceVec.push_back(faceTemp);
               searchFaceSet.insert(faceTemp);
               mesh.set_texture_index(faceTemp,groupNum);//被遍历过
           }
        }
        float sumArea = 0.f;
        for(auto& faceTemp:oneAreaFaceVec)
        {
             sumArea += mesh.calc_face_area(faceTemp);
        }
        if(sumArea > TreeSupportConfigIns::treeSupportConfig._supportFacesMinArea)
            faceAreaSet.insert(oneAreaFaceVec);
    }
     #pragma omp parallel for
    for(auto& facetemp:faceTextrueMap)
    {
       mesh.set_texture_index(facetemp.first,facetemp.second);
    }
    return true;
}


///////////////生成支撑
//上下底面半径不相等的圆柱体两侧防碰撞距离，根据这个距离计算出上下底面半径要扩大的数值
float TreeSupportLib::getAntiCollisionR(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,float antiCollision)
{
    float height = Math3DHelper::distance(centerp1,centerp2);
    float angleRadius = std::atan(height/std::abs(r1-r2));
    float increaseR = antiCollision/std::sin(angleRadius);
    return increaseR;
}
bool TreeSupportLib::checkConeCollisionWithError(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float criticalAngle = curConfig.supportParaBar.criticalAngle;
    float linkSearchAngle = TreeSupportConfigIns::treeSupportConfig._linkSearchAngle;
    float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision);
    if(std::isnan(increaseR))
       return false;
    float coneCollErrorScal = TreeSupportConfigIns::treeSupportConfig._coneCollErrorScal;
    float firstInsectError  = 1.f*coneCollErrorScal;

    if(isUplink ) //这个误差值会导致link 与模型接触的挨紧程度。需要调试出一个好的参数值，挨太近可以缩小支撑进行探测。
    {
       if(connectType==TreeSupportConfigMy::VERTICAL)
       {
           firstInsectError = std::tan(Math3DHelper::angleToRadian(criticalAngle))*(r1+increaseR) *2*coneCollErrorScal;
       }
       else if(connectType==TreeSupportConfigMy::ROLATION_PERPENDICULAR_45)
       {
           firstInsectError = std::tan(Math3DHelper::angleToRadian(linkSearchAngle))*(r1+increaseR) *2*coneCollErrorScal; //从模型内部射出的射线距离第一个交点的距离容忍误差，在误差范围内则继续前进与模型碰撞检测
       }
    }
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> roundLineVec;
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> crossLineVec;
    OpenMesh::Vec3d coneDir = centerp2 - centerp1;
    coneDir = coneDir.normalized();
    Math3DHelper::getRoundAndCrossLine(centerp1,r1+increaseR,centerp2,r2+increaseR,coneDir, port,roundLineVec,crossLineVec);
/*
    std::vector<QVector3D> pointVec;
    for(auto& line:roundLineVec)
    {
       for(int i=0;i<5;i++)
       {
           OpenMesh::Vec3d p = line.first + (line.second - line.first)*float(i)/4;
           pointVec.emplace_back(p[0],p[1],p[2]);
       }
    }
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\checkConeCollisionCross.obj");
    pointVec.clear();
    for(int j=0;j<roundLineVec.size()/3;j++)
    {
       auto& line = roundLineVec[j];
       for(int i=0;i<5;i++)
       {
           OpenMesh::Vec3d p = line.first + (line.second - line.first)*float(i)/4;
           pointVec.emplace_back(p[0],p[1],p[2]);
       }
    }
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\checkConeCollisionStrait.obj");
*/

    bool isConeCollision = checkSegmentGroupCollision(roundLineVec,firstInsectError,isSomeSegInModel);
    return isConeCollision;
}

bool TreeSupportLib::checkConeCollision(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel)
{
    float firstInsectError  = 0.f;
    float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision);
    if(std::isnan(increaseR))
       return false;

    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> roundLineVec;
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> crossLineVec;
    OpenMesh::Vec3d coneDir = centerp2 - centerp1;
    coneDir = coneDir.normalized();
    Math3DHelper::getRoundAndCrossLine(centerp1,r1+increaseR,centerp2,r2+increaseR,coneDir, port,roundLineVec,crossLineVec);

    bool isConeCollision = checkSegmentGroupCollision(roundLineVec,firstInsectError,isSomeSegInModel);
    return isConeCollision;
}

bool TreeSupportLib::checkConeCollision(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port)
{
    bool isSomeSegInModel;
    return checkConeCollision(centerp1,  r1,centerp2, r2, isUplink,connectType,antiCollision, port, isSomeSegInModel);
}
bool TreeSupportLib::checkConeCollisionWithError(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port)
{
    bool isSomeSegInModel;
    return checkConeCollisionWithError(centerp1,  r1,centerp2, r2, isUplink,connectType,antiCollision, port, isSomeSegInModel);
}
//自由女神这个模型中存在边缘上下两层很薄的缝隙中躲藏者支撑点，生成支撑判断link碰撞检测时会出问题，需要同时满足去除防碰撞距离的检测。
//这种情况需要优化更好的方案。
bool TreeSupportLib::checkConeDoubleCollisionWithError(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port)
{
    bool isSomeSegInModel;
    bool isColl1 = checkConeCollisionWithError(centerp1,  r1,centerp2, r2, isUplink,connectType,0, port, isSomeSegInModel);
    if(isColl1)
       return true;
    else
    {
       bool isColl2 = checkConeCollisionWithError(centerp1,  r1,centerp2, r2, isUplink,connectType,antiCollision, port, isSomeSegInModel);
       if(isColl2)
           return true;

    }
    return false ;

}
bool TreeSupportLib::checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,OpenMesh::Vec3d& intersect_pt, bool& isSomeSegInModel)
{
    size_t intersect_id;
    return checkSegmentCollision(seg,intersect_pt,intersect_id,  isSomeSegInModel);

}
bool TreeSupportLib::checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel)
{
    QVector3D original;
    QVector3D target;
    QVector3D dir;
    //size_t intersect_id;
    QVector3D intersect_ptQ;
    bool isHit = false;
    bool isHitFront = true;

    original[0] = seg.first[0];
    original[1] = seg.first[1];
    original[2] = seg.first[2];
    target[0] = seg.second[0];
    target[1] = seg.second[1];
    target[2] = seg.second[2];
    dir = target - original;
    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_ptQ,isHitFront);
    intersect_pt = {intersect_ptQ[0],intersect_ptQ[1],intersect_ptQ[2]};
    if(isHit)
    {
       if(!isHitFront)
       {
           isSomeSegInModel = true;
           //return true;
       }
       if( Math3DHelper::distance(original,intersect_ptQ) < Math3DHelper::distance(original,target) ) //发生了碰撞
           return true;

    }
    return false;
}

bool TreeSupportLib::checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r, bool& isSomeSegInModel)
{

    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float criticalAngle = curConfig.supportParaBar.criticalAngle;
    float linkSearchAngle = TreeSupportConfigIns::treeSupportConfig._linkSearchAngle;
    float coneCollErrorScal = TreeSupportConfigIns::treeSupportConfig._coneCollErrorScal;
    float firstInsectError  = 1.f*coneCollErrorScal;
    if(isUplink )
    {
       if(connectType==TreeSupportConfigMy::VERTICAL)
       {
           firstInsectError = std::tan(Math3DHelper::angleToRadian(criticalAngle))*(r) *2*coneCollErrorScal;
       }
       else if(connectType==TreeSupportConfigMy::ROLATION_PERPENDICULAR_45)
       {
           firstInsectError = std::tan(Math3DHelper::angleToRadian(linkSearchAngle))*(r) *2*coneCollErrorScal;
       }
    }

    QVector3D original;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
    QVector3D intersect_pt;
    bool isHit = false;
    bool isHitFront = true;

       original[0] = seg.first[0];
       original[1] = seg.first[1];
       original[2] = seg.first[2];
       target[0] = seg.second[0];
       target[1] = seg.second[1];
       target[2] = seg.second[2];
       dir = target - original;
       dir = dir.normalized();
       isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
       if(isHit)
       {
           if(!isHitFront) //面片背面相交
           {
               if(Math3DHelper::distance(original,intersect_pt) < firstInsectError) //此处的阈值有待研究，如何解决支撑点出的柱子发生偏转后，做线段碰撞检测的问题???
               {
                   original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                   isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
                   if(isHit)
                   {
                       if(!isHitFront) //这种情况基本不会发生，连续穿透两个面片的反面情况
                       {
                              isSomeSegInModel = true;
                              return true;
                       }
                       else if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞
                              return true;
                   }

               }
               else
               {
                   isSomeSegInModel = true;
                   return true; //从模型里面发出的射线，相交到比较远的面片反面，也认为是线段与模型相交，因为整个线段有部分落在模型里面
               }
           }
           else
           {
               if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞
                   return true;
           }

       }
    return false;
}

//线段碰撞的检测
//线段的求交有方向性，std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>，第一个点作为射线起始方向。
bool TreeSupportLib::checkSegmentGroupCollision(std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& segmentVec,float firstInsectError, bool& isSomeSegInModel)
{

    QVector3D original;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
     QVector3D intersect_pt;
     bool isHit = false;
     bool isHitFront = true;
    for(auto& seg:segmentVec)
    {
        original[0] = seg.first[0];
        original[1] = seg.first[1];
        original[2] = seg.first[2];
        target[0] = seg.second[0];
        target[1] = seg.second[1];
        target[2] = seg.second[2];
        dir = target - original;
        isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
        if(isHit)
        {
            if(!isHitFront) //面片背面相交
            {
               if(Math3DHelper::distance(original,intersect_pt) < firstInsectError) //此处的阈值有待研究，如何解决支撑点出的柱子发生偏转后，做线段碰撞检测的问题???
               {
                   original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                   isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
                   if(isHit)
                   {
                      if(!isHitFront) //这种情况基本不会发生，连续穿透两个面片的反面情况
                      {
                              isSomeSegInModel = true;
                              return true;
                      }
                       if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞
                            return true;
                   }

               }
               else
               {
                   isSomeSegInModel = true;
                   return true; //从模型里面发出的射线，相交到比较远的面片反面，也认为是线段与模型相交，因为整个线段有部分落在模型里面
               }
            }
            else
            {
               if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞
                   return true;
            }

        }

    }
    return false;

}
bool TreeSupportLib::checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir)
{

    OpenMesh::Vec3d intersect_pt;
    bool isHit = false;
    isHit = checkRayCollision(originalPoint,dir,intersect_pt);
    return isHit;
}
bool TreeSupportLib::checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,OpenMesh::Vec3d& intersect_pt)
{
    size_t intersect_id;
    bool isFront;
    return checkRayCollision(originalPoint,dir,intersect_pt,intersect_id,isFront);

}
bool TreeSupportLib::checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id,bool& isFront)
{
    QVector3D original;
    QVector3D dirq;
    //size_t intersect_id;
    bool isHit = false;
    QVector3D qIntersect_pt;
    dir = dir.normalized();
    original[0] = originalPoint[0];
    original[1] = originalPoint[1];
    original[2] = originalPoint[2];
    dirq[0] = dir[0];
    dirq[1] = dir[1];
    dirq[2] = dir[2];
    isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isFront);
    intersect_pt = {qIntersect_pt[0],qIntersect_pt[1],qIntersect_pt[2]};

    return isHit;

}


bool TreeSupportLib::checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r,OpenMesh::Vec3d& intersect_pt)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float criticalAngle = curConfig.supportParaBar.criticalAngle;
    float linkSearchAngle = TreeSupportConfigIns::treeSupportConfig._linkSearchAngle;
    float coneCollErrorScal = TreeSupportConfigIns::treeSupportConfig._coneCollErrorScal;
    float firstInsectError  = 1.f*coneCollErrorScal;

    if(isUplink )
    {
        if(connectType==TreeSupportConfigMy::VERTICAL)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(criticalAngle))*(r) *2*coneCollErrorScal;
        }
        else if(connectType==TreeSupportConfigMy::ROLATION_PERPENDICULAR_45)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(linkSearchAngle))*(r) *2*coneCollErrorScal;
        }
    }


    QVector3D original;
    QVector3D dirq;
    size_t intersect_id;
    bool isHit = false;
    QVector3D qIntersect_pt;
     bool isHitFront = true;
    dir = dir.normalized();

    original[0] = originalPoint[0];
    original[1] = originalPoint[1];
    original[2] = originalPoint[2];
    dirq[0] = dir[0];
    dirq[1] = dir[1];
    dirq[2] = dir[2];
    isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isHitFront);
    if(isHit)
    {
        if(!isHitFront) //面片背面相交
        {
            if(Math3DHelper::distance(original,qIntersect_pt) < firstInsectError) //此处的阈值有待研究，如何解决支撑点出的柱子发生偏转后，做线段碰撞检测的问题???
            {
               original = qIntersect_pt + 0.01*dirq; //极小的距离认为此刻 original在模型外面
               isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isHitFront);

            }

        }
    }
    intersect_pt = {qIntersect_pt[0],qIntersect_pt[1],qIntersect_pt[2]};

    return isHit;

}

bool TreeSupportLib::checkRayGroupCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,float r)
{
    if(checkRayCollision(originalPoint,dir))
    {
        return true;
    }
    std::vector<OpenMesh::Vec3d> pointAroundDirVec; //pointAroundVerticalVec 与
    Math3DHelper::getRoundPointVec(originalPoint,dir, r , TreeSupportConfigIns::treeSupportConfig._stickSearchPort ,pointAroundDirVec);
    for(auto& pOrig:pointAroundDirVec)
    {
        if(checkRayCollision(pOrig,dir))
        {
            return true;
        }

    }
    return false;
}

int TreeSupportLib::getID()
{
    ms_id++;
    return ms_id;
}

bool TreeSupportLib::trimTrunck(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para)
{
    if(tree->isGroundTree)
        return false;
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float antiCollision = curConfig.supportParaBar.noSupportOffset;
    int port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;

    OpenMesh::Vec3d trunckUpPoint = tree->stickNode->point;
    OpenMesh::Vec3d  trunckDowmCenter{trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
    OpenMesh::Vec3d verticalDir(0,0,-1);
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> roundLineVec;
    int type = -1;
    OpenMesh::Vec3d newBottomPt;
    NodeMy* curNode = tree->stickNode;
    OpenMesh::Vec3d upLinkUpPos;
    OpenMesh::Vec3d linkDir;

    while(true)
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
        Math3DHelper::getRoundLine(tree->stickNode->point,r,trunckDowmCenter,r,verticalDir,TreeSupportConfigIns::treeSupportConfig._trimTrunckPort,roundLineVec);
        for(auto& seg:roundLineVec)
        {
            tree->stickNode->point = seg.first;
            tree->jointPointVec[0]->point = seg.second;
            calDrawtreePara(tree,false,1.0,para);
            bool resCheck = checkVerticalTrunckCollision(mesh,tree, para,type,newBottomPt);
            if(!resCheck)
            {
               linkDir = seg.first - upLinkUpPos;
               linkDir.normalize();
               bool isUpLinkCollision = checkConeDoubleCollisionWithError(upLinkUpPos+ 1e-3*linkDir, para.supportUpLinkUpCircleR ,seg.first,para.supportUpLinkDownCircleR ,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port);
               if(!isUpLinkCollision)
               {
                   return true; //微调成功，tree数据已经更新
               }
            }

        }

    }
    return false;
}

bool TreeSupportLib::checkVerticalTrunckCollision(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para,int& type,OpenMesh::Vec3d& newBottomPt)
{

    if(!tree->isGroundTree) //防止竖直杆周围有垂直墙壁，在之前的寻找最高点时无法与垂直墙壁相交，存在无法避障风险，此处补充碰撞检测
    {
        const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();

        bool isHitTemp;
        std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> roundLineVec;
        std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> crossLineVec;
        OpenMesh::Vec3d trunckUpPoint = tree->stickNode->point;
        OpenMesh::Vec3d bottomPoint = tree->bottomPointVec[0]->point;//1e-1 这个数值导致了不合理的支撑过滤，需要检查？？？？
//存在斜坡，1e-3抬升这些微小距离后仍然会有碰撞。
        //OpenMesh::Vec3d  highestBottomCenter{trunckUpPoint[0],trunckUpPoint[1],bottomPoint[2]+1e-3}; //1e-1 这个数值是在之前生成verticlTrunck时探测最高点写的误差，
        // OpenMesh::Vec3d  highestBottomCenter{trunckUpPoint[0],trunckUpPoint[1],bottomPoint[2]};
        OpenMesh::Vec3d  trunckDowmCenter{trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
        OpenMesh::Vec3d verticalDir(0,0,-1);
        OpenMesh::Vec3d intersect_pt;
        bool isSomeSegInModelTemp;
        //对生成的trunck 和底部的 downLink 做碰撞检测，对于退化型的碰撞检测的参数需要动态计算。
        roundLineVec.clear();
        crossLineVec.clear();
        float collR = std::max(para.trunckDowmCircleR,para.trunckUpCircleR) + curConfig.supportParaBar.noSupportOffset;
        Math3DHelper::getRoundAndCrossLine(tree->stickNode->point,collR,trunckDowmCenter,collR,verticalDir,TreeSupportConfigIns::treeSupportConfig._stickSearchPort,roundLineVec,crossLineVec);

        //test
        std::vector<QVector3D> pointVec;
        std::vector<QVector3D> centerLineVec;
        for(auto& line:roundLineVec)
        {
            for(int i=0;i<5;i++)
            {
               OpenMesh::Vec3d p = line.first + (line.second - line.first)*float(i)/4;
               pointVec.emplace_back(p[0],p[1],p[2]);
            }
        }
        for(int i=0;i<10;i++)
        {
            OpenMesh::Vec3d p = trunckDowmCenter + (tree->stickNode->point - trunckDowmCenter)*float(i)/9;
            centerLineVec.emplace_back(p[0],p[1],p[2]);
        }
        //MeshCommonArg::writePoints( centerLineVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\checkVerticalTrunckCollision_centerLine.obj");
        //MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\checkVerticalTrunckCollision_checkCone.obj");


        for (auto& seg : roundLineVec) {
            isHitTemp = checkSegmentCollision(seg, intersect_pt,isSomeSegInModelTemp);
            if(isHitTemp)//因为模型有退化的情况，所以不能用默认的参数设置去做碰撞检测
            {
               type = 0;
               return true;
            }
        }
        roundLineVec.clear();
        crossLineVec.clear();
        OpenMesh::Vec3d downLinkDir = tree->bottomPointVec[0]->point - tree->jointPointVec[0]->point;
        downLinkDir = downLinkDir.normalize();
        OpenMesh::Vec3d bottomPointTemp = tree->bottomPointVec[0]->point - 1e-3*downLinkDir;

        std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg = {tree->jointPointVec[0]->point,bottomPointTemp};
        isHitTemp = checkSegmentCollision(seg, intersect_pt,isSomeSegInModelTemp);
        if(isHitTemp)
        {
            type = 1;
            newBottomPt = intersect_pt;
            return true;
        }
    }

    return false;
}

bool TreeSupportLib::createDownLink(MyMesh& mesh,OpenMesh::Vec3d trunckDownP,float trunckLen,bool& isAdaptivePara,float& scale,OpenMesh::Vec3d& bottomP)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.supportParaBar.noSupportOffset;
    int port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;
    float downLinkLen = curConfig.supportParaBar.structure.connect.bottom.length;
    float downLinkToFnMaxAngle = 90 - TreeSupportConfigIns::treeSupportConfig.downLinkToFaceMinAngle ;

    float supportDownLinkDownR = TreeSupportConfigIns::treeSupportConfig.supportDownLinkDownWidth/2;
    float supportDownLinkUpCircleR  = curConfig.supportParaBar.structure.bar.brunch.botWidth/2;
    float createDownLinkToFaceMinAngle = TreeSupportConfigIns::treeSupportConfig._createDownLinkToFaceMinAngle;

    float scaleTemp = 1.0f;
    if(false && (trunckDowmCircleR*scale > trunckLen/2) ) //此处的缩小并不能和绘制时的宽度对应上，需要考虑解决这种问题，绘制是有结果后再反向自适应计算出一个宽度，但此刻只能计算出一个大概的宽度，这个宽度要比绘制时的要求更加严格，也就是稍微粗些，这样碰撞检测才能正常
    {
        isAdaptivePara = true;
        scaleTemp = (trunckLen/2)/(trunckDowmCircleR);
        if(scaleTemp < scale)
            scale = scaleTemp;
    }

    OpenMesh::Vec3d dirSearchDowmP = {trunckDownP[0],trunckDownP[1],trunckDownP[2]-1};
    OpenMesh::Vec3d verticalDir(0,0,-1);
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> roundLineVec;
    bool isHitTemp;
    OpenMesh::Vec3d intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    std::vector<std::pair<OpenMesh::Vec3d,int>> tipVec;
    float localScal = 1.f;
    for(int k=0;k<4;k++) //自适应调整
    {
        tipVec.clear();
        int angle = 45; //探测射线与竖直方向的夹角，从45度逐渐缩小探测圆周的半径
        while(angle > 0)
        {
            float aroundR = std::tan(Math3DHelper::angleToRadian(angle));
            roundLineVec.clear();
            Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigIns::treeSupportConfig._stickSearchPort,roundLineVec);
            for (auto& seg : roundLineVec) {
               //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
               OpenMesh::Vec3d segDir = seg.second - seg.first;
               segDir.normalize();
               isFront = false;
               isHitTemp = checkRayCollision(seg.first,segDir, intersect_pt,intersect_id,isFront);

               if(isHitTemp)
               {
                   if(!isFront) //射中模型面片背面
                   {
                       continue;
                   }
                   else
                   {
                       OpenMesh::FaceHandle intersectFace = mesh.face_handle(intersect_id);
                       OpenMesh::Vec3d fn = mesh.calc_face_normal(intersectFace);
                       OpenMesh::Vec3d segDirOpposite = -segDir;
                       if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
                       {
                            continue;
                       }
                       float dis = Math3DHelper::distance(seg.first,intersect_pt);
                       if(dis < downLinkLen)
                       {
                            bool isDownLinkCollision = checkConeDoubleCollisionWithError(intersect_pt+ 1e-3*segDirOpposite, supportDownLinkDownR*scale*localScal,seg.first,supportDownLinkUpCircleR*scale*localScal,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
                            if(!isDownLinkCollision)
                            {
                                    bottomP = intersect_pt;
                                    if(k>0)
                                    {
                                        isAdaptivePara = true;
                                        scale = scale*localScal;

                                    }
                                    return true;
                            }
                            else
                            {
                                    continue;
                            }

                       }
                       else
                       {
                            tipVec.emplace_back(intersect_pt,intersect_id);
                            continue; //暂时不去做downlink 过长的逻辑
                       }
                   }
               }
            }
            angle--;
        }
        /*
         //考虑放弃那种很长的downlink 的支撑
        //以上45度不断收缩探测不到downLink，这时从之前太长的求交线段中找出一个 downlink
        std::sort(tipVec.begin(),tipVec.end(),[&](const auto& ele1,const auto& ele2){
            return Math3DHelper::distance(ele1.first,trunckDownP) < Math3DHelper::distance(ele2.first,trunckDownP);
        });
        for(auto& tip: tipVec)
        {
            OpenMesh::FaceHandle intersectFace = mesh.face_handle(tip.second);
            OpenMesh::Vec3d fn = mesh.calc_face_normal(intersectFace);
            OpenMesh::Vec3d segDirOpposite = trunckDownP - tip.first;
            segDirOpposite.normalize();
            if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
            {
               continue;
            }
            bool isDownLinkCollision = checkConeDoubleCollisionWithError(tip.first+ 1e-3*segDirOpposite, supportDownLinkDownR*scale*localScal,trunckDownP,supportDownLinkUpCircleR*scale*localScal,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
            if(!isDownLinkCollision)
            {
               bottomP = intersect_pt;
               if(k>0)
               {
                   isAdaptivePara = true;
                   scale = scale*localScal;

               }
               return true;
            }
        }

        localScal /= 2.f;
*/
    }

    return false;

}

//垂直落地，或者垂直落模型，不发生底部downlink折弯,所以trunckDownPointOut无效
int TreeSupportLib::createVerticalTrunck(MyMesh& mesh,bool isFromUpLinkUp,OpenMesh::Vec3d trunckUpPoint,OpenMesh::Vec3d& trunckDownPointOut,OpenMesh::Vec3d& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.supportParaBar.noSupportOffset;
    int port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;
    float downLinkLen = curConfig.supportParaBar.structure.connect.bottom.length;
    float downLinkToFnMaxAngle = 90 - TreeSupportConfigIns::treeSupportConfig.downLinkToFaceMinAngle ;
    OpenMesh::Vec3d verticalDir(0,0,-1);

    scale = 1.f;
    upLinkScale = 1.f;
    isAdaptivePara = false;

    if(isFromUpLinkUp)
    {
        trunckUpPoint += 1e-3*verticalDir;
    }


    OpenMesh::Vec3d trunckDowmGroudPoint(trunckUpPoint[0],trunckUpPoint[1],0);
    bool isSomeSegInModel  =false;
    bool isTrunckCollision ;
    if(isFromUpLinkUp)
    {
       isTrunckCollision = checkConeCollisionWithError(trunckUpPoint,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
    }
    else
    {
       isTrunckCollision = checkConeCollision(trunckUpPoint,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);

    }
    if(!isTrunckCollision) //trunck 直接落地
    {
        bottomPointOut = trunckDowmGroudPoint;
        isVertical = true;
        isGroud = true;
        return CREATEVT_SUC;
    }
    if(isTrunckCollision && isSomeSegInModel) //这种情况需要解决，探测一个合适的trunck,这个trunck 的上顶点可能是 uplink 的上顶点
    {
        for(int i=0;i<3;i++) //尝试自适应比例缩小修正。
        {
            scale /= 2;
            isSomeSegInModel  =false;
            isTrunckCollision = checkConeCollision(trunckUpPoint,trunckUpCircleR*scale,trunckDowmGroudPoint,trunckDowmCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
            if( !(isTrunckCollision && isSomeSegInModel))
            {
               isAdaptivePara = true;
               break;
            }

        }
        if(isFromUpLinkUp)
            upLinkScale = scale;
        if(!isTrunckCollision) //trunck 直接落地
        {
            bottomPointOut = trunckDowmGroudPoint;
            isVertical = true;
            isGroud = true;
            return CREATEVT_SUC;
        }
        if(isTrunckCollision && isSomeSegInModel)
        {
            if(isFromUpLinkUp)
            {
               return CREATEVT_UPLINK_COLL_ISINSEGMENT;
            }
            else
            {
               return CREATEVT_TRUNCK_COLL_ISINSEGMENT;
            }
            //return false; //cone挨着模型太近，不能生成trunck
        }
    }
    //有可能防碰撞距离作用下，不能垂直落地，但做折弯落模型又出现模型上的落点找不到，不在搜索半径内，所以需要解决这个问题，搜索半径要能覆盖防碰撞距离。这个问题后面考虑优化。

    std::vector<OpenMesh::Vec3d> pointAroundDirVec;
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> roundLineVec;
    //此处的旋转搜索半径有待优化。
    //此处存在 downLinkMaxRolationR 比 fun_widdth（trunckUpCircleR，trunckDowmCircleR，antiCollision）小的问题，如此会导致可能支撑杆触碰模型。
    float downLinkMaxRolationR = std::sin(Math3DHelper::angleToRadian(TreeSupportConfigIns::treeSupportConfig._downLinkMaxDegrees)) * curConfig.supportParaBar.structure.connect.bottom.length;
    // 如果downlink 太长，那么搜索范围只需要不发生模型碰撞即可，尽量做到支撑点能添加上的都添加上支撑，如果搜索范围太大，那么downLink的上方可能超出到 trunck的上顶点
    //可以按照downLink 的默认长度，但是不能固定底部的45的保障。
    downLinkMaxRolationR = std::min( downLinkMaxRolationR, biggerTrunckWidth+antiCollision );
    bool isHitTemp = false;
    OpenMesh::Vec3d intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    OpenMesh::Vec3d straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    OpenMesh::Vec3d highestBottom = straightBottom;
    float highestRadius = 0.f;
    isHitTemp = checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
    if(isHitTemp)
    {
        straightBottom = intersect_pt;
        highestBottom = straightBottom;
    }
    bool isFindOtherHighest = false;
    float increaseR = 0.5;
    bool isSomeSegInModelTemp; //解决避开垂直方向的模型区域的方法，让射线倾斜，倾斜后底部中央会有 increaseR的半径区域无法在倾斜方式探测中覆盖，需要补充探测
    std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>> crossLineVec;
    OpenMesh::Vec3d highestBottomPre = straightBottom;
    while(true) //应对竖直的面片区域，通过不断的水涨船高计算得到竖直墙壁上的最高点。
    {
        bool isFindNewHighestTemp = false;
        for (auto r = downLinkMaxRolationR; r > 0; r -= TreeSupportConfigIns::treeSupportConfig._bottomLinkSearchUnit) { //通过半径的不断收缩，圆柱光线与模型不断求交，找到下方交点最高处的位置
            roundLineVec.clear();
            crossLineVec.clear();
            Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigIns::treeSupportConfig._stickSearchPort,roundLineVec);
            //Math3DHelper::getRoundAndCrossLine(trunckUpPoint,r,highestBottomPre,r,verticalDir,TreeSupportConfigIns::treeSupportConfig._stickSearchPort,roundLineVec,crossLineVec);
            for (auto& seg : roundLineVec) { //此处需要改进，要注意trunckUpPoint特殊情况下实际上可以是 uplink点
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                isHitTemp = checkSegmentCollision(seg, intersect_pt,intersect_id,isSomeSegInModelTemp);

                if (isHitTemp && intersect_pt[2] > highestBottom[2]
                    && intersect_pt[2] > highestBottomPre[2] + 0.1f) { // 0.1f 需要和原先笔直下落的落点产生一些高度差，那才有更换最高点的价值 ？？？0.1需要研究下这个参数值
                   OpenMesh::Vec3d dir = (intersect_pt - trunckUpPoint).normalized();
                   //这种情况会导致探测到的link斜向上相交超出到 trunck 的 trunckUpPoint点之上方，不允许
                   if(Math3DHelper::dotProduct(dir,  OpenMesh::Vec3d(0,0,-1)) < cos(Math3DHelper::angleToRadian(TreeSupportConfigIns::treeSupportConfig._downLinkMaxDegrees)))
                       continue;

                   highestBottom = intersect_pt;
                   highestBotIntersectId = intersect_id;
                   highestRadius = r;
                   isFindOtherHighest = true;
                   isFindNewHighestTemp = true;
                }
            }
        }
        //关闭掉不断迭代，水涨船高的方式
        if(false && isFindNewHighestTemp) //发现这种方法会导致支撑底部连接在竖直墙壁上，不美观，更好的方法是 垂直的射线方向上探测最高点，然后最后再做碰撞检测过滤掉穿模的情况，但碰撞检测不能按照默认的参数计算，因为会有退化型支撑。
        {
            if( (highestBottom[2] - highestBottomPre[2] ) > 0.5)
            {
                highestBottomPre = {straightBottom[0],straightBottom[1], highestBottom[2]+1e-3} ;
            }
            else
            {
                break;
            }
        }
        else
        {
            break;
        }
    }


    if(!isFindOtherHighest) //竖直方向即可
    {
        bottomPointOut = highestBottom;
        isVertical = true;
        isGroud = false;
        return CREATEVT_SUC;
    }
    else
    {

        float trunckBottomJointZ45 = highestBottom[2] + highestRadius*std::tan(Math3DHelper::angleToRadian(45));
        float trunckBottomJointZ;
        bool needNextTry = false;
        //if(trunckBottomJointZ45 > (trunckUpPoint[2]-0.1)) //
        if(trunckBottomJointZ45 > (trunckUpPoint[2]-0.5)) //会导致一些支撑被过滤，慎重，考虑不改动此处。 此处后续需要考虑优化，当 downlink太长超出设置长度时该如何挽救让这种支撑生成。
        {
            float z ;
            if((trunckUpPoint[2] - highestBottom[2]) > 3.f)
                z= highestBottom[2] + 1.f;
            else
                z =  (trunckUpPoint[2] + highestBottom[2]-0.1 )/2;
            trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], z};
            OpenMesh::Vec3d bottomP;
            float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
            bool res = createDownLink(mesh,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP);
            if(res)
            {
                bottomPointOut = bottomP;
                isVertical = false;
                isGroud = false;
                return CREATEVT_SUC;
            }
            else
            {
                if(trunckBottomJointZ45 > (trunckUpPoint[2]-0.1)) //此处可以注释，测试允许downlink 很长超出参数设定长度的版本。
                {
                   if(isFromUpLinkUp)
                   {
                       return CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK;
                   }
                   else
                   {
                       return CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK; //这种情况下的柱子后续可以考虑好些的处理方法，目前先舍弃，从 upLinkeDowmP 位置竖直向下探测，这种策略是合理的，没必要再去探测stick再去探测一个不会trunck半路与模型碰撞的状态。

                   }
                }
                else
                {
                   needNextTry = true;
                }

            }
        }
        if( (trunckBottomJointZ45 < (trunckUpPoint[2]-0.5))|| needNextTry)
        {
            auto bottomJointUseDefaultLinkZ = highestBottom[2] + std::sqrt(std::pow(downLinkLen, 2.0f) - pow(highestRadius, 2.0f));
            if( bottomJointUseDefaultLinkZ >trunckBottomJointZ45 && bottomJointUseDefaultLinkZ < (trunckUpPoint[2]-0.1) )//使用默认的Downlink
            {
                OpenMesh::FaceHandle faceIntersect =  mesh.face_handle(highestBotIntersectId);
                OpenMesh::Vec3d fn = mesh.calc_face_normal(faceIntersect);
                OpenMesh::Vec3d trunckDownPointTemp = {trunckUpPoint[0], trunckUpPoint[1], bottomJointUseDefaultLinkZ };
                OpenMesh::Vec3d downLinkDir = trunckDownPointTemp - highestBottom;
                downLinkDir = downLinkDir.normalize();
                if(Math3DHelper::dotProduct(downLinkDir,fn) < std::cos(Math3DHelper::angleToRadian(downLinkToFnMaxAngle)))
                {
                   //超出了 60度
                   trunckBottomJointZ = trunckBottomJointZ45;
                   //trunckBottomJointZ = bottomJointUseDefaultLinkZ;
                }
                else
                {
                   trunckBottomJointZ = bottomJointUseDefaultLinkZ;

                }
            }
            else
            {
                trunckBottomJointZ = trunckBottomJointZ45; //自适应的 45度的 downlink
            }
            //自适应微调
            if( (trunckUpPoint[2]-trunckBottomJointZ) <0.5f )// 在上述 if(trunckBottomJointZ45 > (trunckUpPoint[2]-0.5)) 后，此处的自适应加粗可能不再需要
            {
                OpenMesh::Vec3d trunckDownPointTemp = {trunckUpPoint[0], trunckUpPoint[1], trunckBottomJointZ};
                float disTemp = Math3DHelper::distance(trunckDownPointTemp,highestBottom);
                float cosValue = (trunckBottomJointZ-highestBottom[2])/disTemp;
                float angleTemp1 = std::acos(cosValue)*180;
                float sinValue1 = std::sin(Math3DHelper::angleToRadian(angleTemp1));
                float angleSet = 3;
                float angleTemp2 = 180 - angleTemp1 - angleSet;
                float sinValue2 = std::sin(Math3DHelper::angleToRadian(angleTemp2));
                float sinValue3 = std::sin(Math3DHelper::angleToRadian(angleSet));
                float height =  (disTemp/sinValue2)*sinValue3;
                trunckBottomJointZ = trunckBottomJointZ - height;

            }
            trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], trunckBottomJointZ};
            isVertical = false;
            isGroud = false;
            bottomPointOut = highestBottom;
            return CREATEVT_SUC;
        }
    }
    return CREATEVT_OTHER_FAILERROR;

}
// 垂直的杆子，则传入的数据中trunckDownPoint 是无效的，这个需要根据平台连接的高度去计算得到
// isVertical true时
bool TreeSupportLib::getOriginalTreeDataAfterLinkCal(SupportTip& supportTip, OpenMesh::Vec3d upLinkUpP,OpenMesh::Vec3d upLinkDownP,OpenMesh::Vec3d bottomPoint,OpenMesh::Vec3d trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeData)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float supportUpLinkLength = curConfig.supportParaBar.structure.connect.top.length;
    float supportDownLinkLength = curConfig.supportParaBar.structure.connect.bottom.length;
    float treeDownBaseHeight = curConfig.supportParaBar.structure.connect.platform.height ;
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);

    treeData.tipNormal = supportTip.normnal;
    if(isGround)
    {
        if(upLinkDownP[2] > (treeDownBaseHeight+ biggerTrunckWidth/2))//biggerTrunckWidth/2 用来预留一个关节球体
        {
            treeData.treeAttr = NORMALTREE;
            treeData.isGroundTree = true;
            treeData.isHasStick = false;
            treeData.bottomP = bottomPoint;
            treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1],treeDownBaseHeight};
            treeData.trunckUpP = {upLinkUpP[0],upLinkUpP[1],upLinkDownP[2]};
            treeData.upLinkDownP = treeData.trunckUpP;
            treeData.upLinkUpP = upLinkUpP;
            if(Math3DHelper::distance(treeData.bottomP,treeData.trunckDowmP) < (supportDownLinkLength-0.01))
            {
               treeData.treeAttr = RETROGRADE;
            }
        }
        else
        {
            //简单的将 link，trunck，底座三等分
            treeData.treeAttr = RETROGRADE;
            treeData.isGroundTree = true;
            treeData.isHasStick = false;
            treeData.bottomP = bottomPoint;
            treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1],upLinkDownP[2]/2};
            treeData.trunckUpP = {upLinkDownP[0],upLinkDownP[1],upLinkDownP[2]};
            treeData.upLinkDownP = upLinkDownP;
            treeData.upLinkUpP = upLinkUpP;
        }

    }
    else if(!isVertical) //落模型，底部downLink发生折弯
    {
        if( (upLinkDownP[2] - trunckDownPoint[2]) > (biggerTrunckWidth/2)  )
        {
            treeData.treeAttr = NORMALTREE;
            treeData.isGroundTree = false;
            treeData.isHasStick = false;
            treeData.bottomP = bottomPoint;
            treeData.trunckDowmP =trunckDownPoint;
            treeData.trunckUpP = upLinkDownP;
            treeData.upLinkDownP = upLinkDownP;
            treeData.upLinkUpP = upLinkUpP;
            if(Math3DHelper::distance(treeData.bottomP,treeData.trunckDowmP) < (supportDownLinkLength-0.01))
            {
               treeData.treeAttr = RETROGRADE;
            }
        }
        else //这种情况原则上最好别发生，要不然trunck 太短，不足以添加其中的关节球体，很难掌控trunck 位置的绘制形态，此处需要优化
        {
            treeData.treeAttr = RETROGRADE;
            treeData.isGroundTree = false;
            treeData.isHasStick = false;
            treeData.bottomP = bottomPoint;
            treeData.trunckDowmP =trunckDownPoint;
            treeData.trunckUpP = upLinkDownP;  //uplink 和 trunck 长度均分
            treeData.upLinkDownP = upLinkDownP;
            treeData.upLinkUpP = upLinkUpP;
        }

    }
    else //落模型，底部downLink没有发生折弯
    {
        if( (upLinkDownP[2] - bottomPoint[2]) > (supportDownLinkLength+ biggerTrunckWidth/2)  ) //trunck 的最小长度可能需要设置为两个球体长度，因为 uplink不一定是竖直放在 trunck 上
        {
            treeData.treeAttr = NORMALTREE;
            treeData.isGroundTree = false;
            treeData.isHasStick = false;
            treeData.bottomP = bottomPoint;
            treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1],bottomPoint[2]+supportDownLinkLength};
            treeData.trunckUpP = upLinkDownP;
            treeData.upLinkDownP = upLinkDownP;
            treeData.upLinkUpP = upLinkUpP;
            if(Math3DHelper::distance(treeData.bottomP,treeData.trunckDowmP) < (supportDownLinkLength-0.01))
            {
               treeData.treeAttr = RETROGRADE;
            }
        }
        else //三等分
        {
            treeData.treeAttr = RETROGRADE;
            treeData.isGroundTree = false;
            treeData.isHasStick = false;
            treeData.bottomP = bottomPoint;
            treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1], bottomPoint[2]+(upLinkDownP[2]-bottomPoint[2])/2};
            treeData.trunckUpP = upLinkDownP;
            treeData.upLinkDownP = upLinkDownP;
            treeData.upLinkUpP = upLinkUpP;
        }
    }
    return true;
}
//从 upLinkUpP 位置直接生成竖直向下的支撑，
bool TreeSupportLib::getOriginalTreeDataBeforeLinkCal( SupportTip& supportTip,OpenMesh::Vec3d upLinkUpP,OpenMesh::Vec3d bottomPoint,OpenMesh::Vec3d trunckDownPoint, bool isGround, bool isVertical,OriginalTreeDataMy& treeData)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    float supportUpLinkLength = curConfig.supportParaBar.structure.connect.top.length;
    float supportDownLinkLength = curConfig.supportParaBar.structure.connect.bottom.length;
    float treeDownBaseHeight = curConfig.supportParaBar.structure.connect.platform.height ;
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);

    treeData.tipNormal = supportTip.normnal;
    if(isGround)
    {
        if(upLinkUpP[2] > (supportUpLinkLength+treeDownBaseHeight+ biggerTrunckWidth/2))//biggerTrunckWidth/2 用来预留一个关节球体
        {
           treeData.treeAttr = NORMALTREE;
           treeData.isGroundTree = true;
           treeData.isHasStick = false;
           treeData.bottomP = bottomPoint;
           treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1],treeDownBaseHeight};
           treeData.trunckUpP = {upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]-supportUpLinkLength};
           treeData.upLinkDownP = treeData.trunckUpP;
           treeData.upLinkUpP = upLinkUpP;
           if(Math3DHelper::distance(treeData.bottomP,treeData.trunckDowmP) < (supportDownLinkLength-0.01))
           {
               treeData.treeAttr = RETROGRADE;
           }
        }
        else
        {
           //简单的将 link，trunck，底座三等分
           treeData.treeAttr = RETROGRADE;
           treeData.isGroundTree = true;
           treeData.isHasStick = false;
           treeData.bottomP = bottomPoint;
           treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1],upLinkUpP[2]/3};
           treeData.trunckUpP = {upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]*2.f/3};
           treeData.upLinkDownP = treeData.trunckUpP;
           treeData.upLinkUpP = upLinkUpP;
        }

    }
    else if(!isVertical) //落模型，底部downLink发生折弯
    {
        if( (upLinkUpP[2] - trunckDownPoint[2]) > (supportUpLinkLength+ biggerTrunckWidth/2)  )
        {
           treeData.treeAttr = NORMALTREE;
           treeData.isGroundTree = false;
           treeData.isHasStick = false;
           treeData.bottomP = bottomPoint;
           treeData.trunckDowmP =trunckDownPoint;
           treeData.trunckUpP = {upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]-supportUpLinkLength};
           treeData.upLinkDownP = treeData.trunckUpP;
           treeData.upLinkUpP = upLinkUpP;
           if(Math3DHelper::distance(treeData.bottomP,treeData.trunckDowmP) < (supportDownLinkLength-0.01))
           {
               treeData.treeAttr = RETROGRADE;
           }
        }
        else
        {
           treeData.treeAttr = RETROGRADE;
           treeData.isGroundTree = false;
           treeData.isHasStick = false;
           treeData.bottomP = bottomPoint;
           treeData.trunckDowmP =trunckDownPoint;
           treeData.trunckUpP = {upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]-(upLinkUpP[2]-trunckDownPoint[2])/2  };  //uplink 和 trunck 长度均分，人为的给定trunck，link的分比，后续做trunck补充碰撞检测时可能因为触碰到模型被舍弃。
           treeData.upLinkDownP = treeData.trunckUpP;
           treeData.upLinkUpP = upLinkUpP;
        }

    }
    else //落模型，底部downLink没有发生折弯
    {
        if( (upLinkUpP[2] - bottomPoint[2]) > (supportUpLinkLength+supportDownLinkLength+ biggerTrunckWidth/2)  )
        {
           treeData.treeAttr = NORMALTREE;
           treeData.isGroundTree = false;
           treeData.isHasStick = false;
           treeData.bottomP = bottomPoint;
           treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1],bottomPoint[2]+supportDownLinkLength};
           treeData.trunckUpP = {upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]-supportUpLinkLength};
           treeData.upLinkDownP = treeData.trunckUpP;
           treeData.upLinkUpP = upLinkUpP;
           if(Math3DHelper::distance(treeData.bottomP,treeData.trunckDowmP) < (supportDownLinkLength-0.01))
           {
               treeData.treeAttr = RETROGRADE;
           }
        }
        else //三等分
        {
           treeData.treeAttr = RETROGRADE;
           treeData.isGroundTree = false;
           treeData.isHasStick = false;
           treeData.bottomP = bottomPoint;
           treeData.trunckDowmP ={bottomPoint[0],bottomPoint[1], bottomPoint[2]+(upLinkUpP[2]-bottomPoint[2])/3};
           treeData.trunckUpP = {bottomPoint[0],bottomPoint[1], bottomPoint[2]+(upLinkUpP[2]-bottomPoint[2])*2.f/3};
           treeData.upLinkDownP = treeData.trunckUpP;
           treeData.upLinkUpP = upLinkUpP;
        }

    }


    return true;
}

bool TreeSupportLib::allocationTreeMemory(OriginalTreeDataMy& treeDataOut,TreeMy*& tree)
{
    if(treeDataOut.isHasStick)
    {
        NodeMy* leaf = new NodeMy(); //暂时不考虑内存申请失败，失败则直接抛出异常即可
        NodeMy* link = new NodeMy();
        NodeMy* jointStart = new NodeMy();
        NodeMy* jointEnd = new NodeMy();
        NodeMy* bottom = new NodeMy();
        //TreeMy* tree = new TreeMy();
        tree = new TreeMy();
        leaf->pre = link;
        link->pre = jointStart;
        jointStart->childNodeList.push_back(link);
        link->childNodeList.push_back(leaf);
        link->point = treeDataOut.upLinkDownP;
        leaf->point = treeDataOut.upLinkUpP;
        jointStart->point = treeDataOut.trunckUpP;
        leaf->normal = treeDataOut.tipNormal; //外面传入数据时，模型可能发生了旋转，需要做到数据与模型的位置关系的匹配

        tree->stickNode = jointStart;
        jointEnd->point = treeDataOut.trunckDowmP;
        tree->jointPointVec.push_back(jointEnd);
        bottom->point = treeDataOut.bottomP;
        tree->bottomPointVec.push_back(bottom);
        tree->isGroundTree = treeDataOut.isGroundTree;
        tree->isValid = true;
        tree->treeAttr = treeDataOut.treeAttr;

        leaf->nodeId = getID();
        link->nodeId = getID();
        jointStart->nodeId = getID();
        jointEnd->nodeId = getID();
        bottom->nodeId = getID();
        tree->treeId = getID();

        leaf->treeId = tree->treeId;
        link->treeId = tree->treeId;
        jointStart->treeId = tree->treeId;
        jointEnd->treeId = tree->treeId;
        bottom->treeId = tree->treeId;
        tree->leafNodeVec.push_back(leaf);
        tree->isHasStick = true;

        leaf->attr = LEAF_NODE;
        link->attr = LINK_NODE;
        jointStart->attr = TRUNCK_UP_NODE;
        jointEnd->attr = TRUNCK_DOWN_NODE;
        bottom->attr = BOTTOM_TO_GROUND_NODE;

        m_idToNodeMap[leaf->nodeId] = leaf;
        m_idToNodeMap[link->nodeId] = link;
        m_idToNodeMap[jointStart->nodeId] = jointStart;
        m_idToNodeMap[jointEnd->nodeId] = jointEnd;
        m_idToNodeMap[bottom->nodeId] = bottom;
        m_idToTreeMap[tree->treeId] = tree;
    }
    else
    {
        NodeMy* leaf = new NodeMy();
        NodeMy* jointStart = new NodeMy(); //jointStart 可以直接关联leaf，没有树枝的情况
        NodeMy* jointEnd = new NodeMy();
        NodeMy* bottom = new NodeMy();
        //TreeMy* tree = new TreeMy();
        tree = new TreeMy();
        leaf->pre = jointStart;
        jointStart->childNodeList.push_back(leaf);
        leaf->point = treeDataOut.upLinkUpP;
        jointStart->point = treeDataOut.trunckUpP;
        leaf->normal = treeDataOut.tipNormal; //外面传入数据时，模型可能发生了旋转，需要做到数据与模型的位置关系的匹配

        tree->stickNode = jointStart;
        jointEnd->point = treeDataOut.trunckDowmP;
        tree->jointPointVec.push_back(jointEnd);
        bottom->point = treeDataOut.bottomP;
        tree->bottomPointVec.push_back(bottom);
        tree->isGroundTree = treeDataOut.isGroundTree;
        tree->isValid = true;
        tree->treeAttr = treeDataOut.treeAttr;

        leaf->nodeId = getID();
        jointStart->nodeId = getID();
        jointEnd->nodeId = getID();
        bottom->nodeId = getID();
        tree->treeId = getID();
        tree->leafNodeVec.push_back(leaf);
        tree->isHasStick = false;


        leaf->treeId = tree->treeId;
        jointStart->treeId = tree->treeId;
        jointEnd->treeId = tree->treeId;
        bottom->treeId = tree->treeId;

        leaf->attr = LEAF_NODE;
        jointStart->attr = TRUNCK_UP_NODE;
        jointEnd->attr = TRUNCK_DOWN_NODE;
        bottom->attr = BOTTOM_TO_GROUND_NODE;

        m_idToNodeMap[leaf->nodeId] = leaf;
        m_idToNodeMap[jointStart->nodeId] = jointStart;
        m_idToNodeMap[jointEnd->nodeId] = jointEnd;
        m_idToNodeMap[bottom->nodeId] = bottom;
        m_idToTreeMap[tree->treeId] = tree;
    }


    return true;
}
//此处只写垂直向下的支撑？？，垂直的link 也一样有树枝分叉
int TreeSupportLib::createOneTree(MyMesh& mesh,SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale)
{
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    int checkCollPort = TreeSupportConfigIns::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    //int port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;
    float supportUpLinkLength = curConfig.supportParaBar.structure.connect.top.length;
    float supportUpLinkUpCircleR = TreeSupportConfigIns::treeSupportConfig.supportUpLinkUpWidth/2;
    float supportUpLinkDownCircleR  = curConfig.supportParaBar.structure.bar.brunch.topWidth/2;
    float stickMaxAngleToVertical = curConfig.supportParaBar.structure.bar.trunk.maxBranchAngle;
    float trunckUpCircleR = curConfig.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth / 2;
    float treeDownBaseHeight = curConfig.supportParaBar.structure.connect.platform.height ;
    AnycubicSupport::TreeSupportConfig::ConnectTipType tipType = curConfig.supportParaBar.structure.connect.top.tipType;
    float antiCollision = curConfig.supportParaBar.noSupportOffset;
    float biggerStickWidth = std::max(curConfig.supportParaBar.structure.bar.brunch.topWidth,curConfig.supportParaBar.structure.bar.brunch.botWidth);
    float biggerTrunckWidth = std::max(curConfig.supportParaBar.structure.bar.trunk.topWidth,curConfig.supportParaBar.structure.bar.trunk.botWidth);
    float bottomBaseDownR = curConfig.supportParaBar.structure.connect.platform.radius;
    float bottomBaseSlotAngle = curConfig.supportParaBar.structure.connect.platform.slotAngle;
    float bottomBaseHeight = curConfig.supportParaBar.structure.connect.platform.height;
    float bottomBaseUpR = bottomBaseDownR - std::tan(Math3DHelper::angleToRadian(bottomBaseSlotAngle))*bottomBaseHeight;
    TreeSupportConfigMy::ConnectTipTypeMy connectType = (tipType==AnycubicSupport::TreeSupportConfig::VERTICAL) ?TreeSupportConfigMy::VERTICAL:TreeSupportConfigMy::PERPENDICULAR;

    isAdaptivePara = false;
    scale = 1.f;


    OpenMesh::Vec3d upLinkDowmP;
    OpenMesh::Vec3d upLinkUpP;
    OpenMesh::Vec3d verticalDownDir(0,0,-1);
    OpenMesh::Vec3d linkDir;
    if(tipType == AnycubicSupport::TreeSupportConfig::PERPENDICULAR) //垂直面片的link
    {
        upLinkDowmP = supportTip.point + supportUpLinkLength *supportTip.normnal;//此处当心 _supportUpLinkLength < 1e-2,可能有bug
       // upLinkUpP = supportTip.point + 1e-2*supportTip.normnal; //将顶部衔接控件的上底面轻微抬升，用于做碰撞检测，否则稍微一倾斜上底面就会碰撞到模型，这个抬升高度是可以根据接触位置的直径计算出来的
        upLinkUpP = supportTip.point;
    }
    else
    {
         upLinkDowmP = supportTip.point + supportUpLinkLength *verticalDownDir;
        upLinkUpP = supportTip.point ;
    }
    if(upLinkDowmP[2] < 0 || upLinkDowmP[2] < trunckUpCircleR*2) //退化成垂直向下的柱子，关节位置会放置球体，球体半径通常要求等于 trunckUpCircleR
    {
        //add code
        //退化成竖直的支撑杆
        OpenMesh::Vec3d trunckDownPoint;
        OpenMesh::Vec3d bottomPoint;
        bool isVertical;
        bool isGround;
        int res = createVerticalTrunck(mesh,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res != CREATEVT_SUC)
        {
           if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
           {
               Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);

           }
           if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
           {
               //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
               m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);

           }

           return res;
        }
        OriginalTreeDataMy treeData;
        getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
        allocationTreeMemory( treeData,tree);
        return CREATETREE_SUC;
    }
    linkDir = upLinkDowmP - upLinkUpP;
    linkDir = linkDir.normalized();
    bool isUpLinkCollision = checkConeDoubleCollisionWithError(upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。

    if(isUpLinkCollision && tipType == AnycubicSupport::TreeSupportConfig::VERTICAL) //上接触垂直link与模型发生了碰撞，改换成垂直面片的方式
    {

        upLinkDowmP = supportTip.point + supportUpLinkLength *supportTip.normnal;
        upLinkUpP = supportTip.point;
        linkDir = upLinkDowmP - upLinkUpP;
        linkDir = linkDir.normalized();
        connectType = TreeSupportConfigMy::PERPENDICULAR;
       if(upLinkDowmP[2] < 0 || upLinkDowmP[2] < trunckUpCircleR*2) //退化成垂直向下的柱子，关节位置会放置球体，球体半径通常要求等于 trunckUpCircleR
       {
           //add code
           //退化成竖直的支撑杆
           OpenMesh::Vec3d trunckDownPoint;
           OpenMesh::Vec3d bottomPoint;
           bool isVertical;
           bool isGround;
           int res = createVerticalTrunck(mesh,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
           if(res != CREATEVT_SUC)
           {
               if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
               {
                   Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);

               }
               if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
               {
                   //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                   m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);

               }

               return res;
           }
           OriginalTreeDataMy treeData;
           getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
           allocationTreeMemory( treeData,tree);
           return CREATETREE_SUC;
       }
       isUpLinkCollision = checkConeDoubleCollisionWithError(upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
    }

    if(isUpLinkCollision) //上接触link与模型发生了碰撞
    {
       /*
        if(tipType == AnycubicSupport::TreeSupportConfig::VERTICAL)
        {
            //退化成垂直的杆子，从支撑点垂直下落到模型
            OpenMesh::Vec3d trunckDownPoint;
            OpenMesh::Vec3d bottomPoint;
            bool isVertical;
            bool isGround;
            int res = createVerticalTrunck(mesh,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
            if(res != CREATEVT_SUC) return res;
            OriginalTreeDataMy treeDataOut;
            getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeDataOut);
        }
        else */
        {
            // 旋转 link，探测一个可行的link,这个link的最低点要距离地面一定高度，道理同上
            std::vector<OpenMesh::Vec3d> pointAroundLinkDirVec; //pointAroundVerticalVec 与
            //OpenMesh::Vec3d linkDir = upLinkDowmP - upLinkUpP;
            //linkDir = linkDir.normalized();
            Math3DHelper::getRoundPointVec(upLinkDowmP,linkDir, supportUpLinkLength*std::tan(Math3DHelper::angleToRadian(TreeSupportConfigIns::treeSupportConfig._linkSearchAngle)) , TreeSupportConfigIns::treeSupportConfig._stickSearchPort ,pointAroundLinkDirVec);
            OpenMesh::Vec3d linkDirTemp;
            for(auto& linkDownTemp:pointAroundLinkDirVec)
            {
               linkDirTemp = linkDownTemp - upLinkUpP;
               linkDirTemp = linkDirTemp.normalized();
               linkDownTemp = upLinkUpP + supportUpLinkLength*linkDirTemp;
            }
            float linkSearchMinZ = std::numeric_limits<float>::max();
            OpenMesh::Vec3d linkDownSearchRes;
            bool isFindLink = false;
            connectType = TreeSupportConfigMy::ROLATION_PERPENDICULAR_45;
            for(auto& upLinkDownTemp:pointAroundLinkDirVec)
            {
               linkDirTemp = upLinkDownTemp - upLinkUpP;
               linkDirTemp = linkDirTemp.normalized();


               std::vector<QVector3D> pointVec;
               pointVec.push_back(QVector3D(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]));

                   for(int i=0;i<20;i++)
                   {
                       OpenMesh::Vec3d p = upLinkUpP+ 0.2*linkDirTemp;
                       pointVec.emplace_back(p[0],p[1],p[2]);
                   }

              // MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\checkConeCollision_upLinkUpPDir.obj");


               bool isSearchUpLinkCollision = checkConeDoubleCollisionWithError(upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort);
               if(!isSearchUpLinkCollision)
               {

                  // bool isSearchUpLinkCollision2 = checkConeDoubleCollisionWithError(upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,port);
                 //  bool isSearchUpLinkCollision3 = checkConeDoubleCollisionWithError(upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,port);

                   if(upLinkDownTemp[2] < linkSearchMinZ && upLinkDownTemp[2] > trunckUpCircleR*2)
                   {
                       linkDownSearchRes = upLinkDownTemp;
                       isFindLink = true;
                   }
               }
            }
            if(!isFindLink) //没有探测到符合要求的link
            {
               //退化成垂直支撑杆
               // add code
               OpenMesh::Vec3d trunckDownPoint;
               OpenMesh::Vec3d bottomPoint;
               bool isVertical;
               bool isGround;
               int res = createVerticalTrunck(mesh,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
               if(res != CREATEVT_SUC)
               {
                   if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
                   {
                       Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);

                   }
                   if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
                   {
                       //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                       m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);

                   }

                   return res;//竖直杆的侧边嵌入到了模型内部，这种情况不生成支撑
               }

               OriginalTreeDataMy treeData;
               getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint,isGround, isVertical,treeData);
               allocationTreeMemory( treeData,tree);
               return CREATETREE_SUC;
            }
            else
            {
               upLinkDowmP = linkDownSearchRes;
            }
        }
    }
    //得到了可用的上接触link
    //先判断能否从linkDown 位置直接向下生成trunck,不行的话再生成stick
    //add code
    if( !checkRayGroupCollision(upLinkDowmP,verticalDownDir,biggerTrunckWidth/2+antiCollision) )
    {
        OriginalTreeDataMy treeData;
        treeData.isGroundTree =true;
        treeData.treeAttr = NORMALTREE;
        treeData.bottomP = {upLinkDowmP[0],upLinkDowmP[1],0};
        treeData.trunckDowmP = {upLinkDowmP[0],upLinkDowmP[1],treeDownBaseHeight};
        treeData.trunckUpP = upLinkDowmP;
        treeData.upLinkDownP = upLinkDowmP;
        treeData.upLinkUpP = upLinkUpP;
        treeData.isHasStick = false;
        allocationTreeMemory( treeData,tree);
        return CREATETREE_SUC;
    }
    //探测stick
    OpenMesh::Vec3d centerPForStickSearch = upLinkDowmP + OpenMesh::Vec3d(0,0,-1);
    std::vector<OpenMesh::Vec3d> pointAroundVerticalVec; //pointAroundVerticalVec 与
    Math3DHelper::getRoundPointVec(centerPForStickSearch,OpenMesh::Vec3d(0,0,-1), std::tan(Math3DHelper::angleToRadian(stickMaxAngleToVertical)) , TreeSupportConfigIns::treeSupportConfig._stickSearchPort ,pointAroundVerticalVec);
    float stickMaxLength =  TreeSupportConfigIns::treeSupportConfig._stickMaxHorizontalLength /(std::sin(Math3DHelper::angleToRadian(stickMaxAngleToVertical))); //允许的树枝的最大长度
    int maxStep = std::ceil(stickMaxLength/TreeSupportConfigIns::treeSupportConfig._stickGrowStepLength);
    OpenMesh::Vec3d searchTrunckStartP;
    OpenMesh::Vec3d searchTrunckEndP;
    float stickLength = std::numeric_limits<float>::max();
    bool isFindTrunck = false;
    static int stickSearchFailCnt = 0;
   // std::vector<QVector3D> linePoint;
    for(auto& stickPoint:pointAroundVerticalVec) // (upLinkDowmP, stickPoint) 生成一根用于探测的 stick,探测所有可能的树枝，尝试从中找到树枝最短的落地trunck的情况，若找不到则是落在模型上的支撑
    {
        OpenMesh::Vec3d searchTrunckStartPTemp;
        OpenMesh::Vec3d searchTrunckEndPTemp;
        if(checkRayGroupCollision(upLinkDowmP,(stickPoint-upLinkDowmP),biggerStickWidth/2 +antiCollision )) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
        { //探测的树枝会交模型，取消
          //  Math3DHelper::getLinePoint(upLinkDowmP,stickPoint,linePoint);
            continue;
        }
        OpenMesh::Vec3d stickDir = stickPoint - upLinkDowmP;
        stickDir = stickDir.normalize();
        int step = 1;
        bool isFindTrunckCur = true;
        while(true) //沿着 stick 方向逐步探测主干
        {
            searchTrunckStartPTemp = upLinkDowmP + stickDir*step*TreeSupportConfigIns::treeSupportConfig._stickGrowStepLength;
            if(step > maxStep)
            {
                isFindTrunckCur = false;
                break;
            }
            step++;
            if( checkRayCollision(searchTrunckStartPTemp,(stickPoint-upLinkDowmP)) ) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
            {
                continue;
            }
            else //开始
            {
                if(searchTrunckStartPTemp[2] <treeDownBaseHeight ) //走 落地距离太短的支撑 的流程
                {
                   isFindTrunckCur = false;
                   break;
                }
                else
                {
                   searchTrunckEndPTemp = {searchTrunckStartPTemp[0],searchTrunckStartPTemp[1],treeDownBaseHeight};//此处可能trunck高度比底座的还小，需要做特殊考虑
                   bool isTrunckCollision = checkConeCollision(searchTrunckStartPTemp, trunckUpCircleR,searchTrunckEndPTemp,trunckDowmCircleR,false,connectType, antiCollision,checkCollPort);
                   if(isTrunckCollision) //继续做延申探测 ，线段的柱体触碰到模型
                   {
                       continue;
                   }
                   else
                   {
                       //再检测此刻的底座是否碰撞模型
                       float bottomBaseColR = std::max(bottomBaseUpR,bottomBaseDownR);  // bottomBaseUpR std::max(biggerTrunckWidth/2,bottomBaseDownR);
                       OpenMesh::Vec3d bottomCenter(searchTrunckEndPTemp[0],searchTrunckEndPTemp[1],0);
                       bool isBottomBaseCollision = checkConeCollision(searchTrunckEndPTemp, bottomBaseColR,bottomCenter,bottomBaseColR,false,connectType,antiCollision,checkCollPort);
                       if(isBottomBaseCollision)
                       {
                            continue;
                       }
                       else
                       {
                            //test
                                /*
                            {
                                    bool iscool1 = checkRayCollision(searchTrunckStartPTemp, searchTrunckEndPTemp-searchTrunckStartPTemp);
                                    bool iscool2 = checkRayCollision(searchTrunckStartPTemp, searchTrunckEndPTemp-searchTrunckStartPTemp);
                                    bool isTrunckCollision2 = checkConeCollision(searchTrunckStartPTemp, trunckUpCircleR,searchTrunckEndPTemp,trunckDowmCircleR,antiCollision,port);
                                    bool isTrunckCollision3 = checkConeCollision(searchTrunckStartPTemp, trunckUpCircleR,searchTrunckEndPTemp,trunckDowmCircleR,antiCollision,port);


                                    std::vector<QVector3D> linePoint;

                                    Math3DHelper::getLinePoint(searchTrunckStartPTemp,searchTrunckEndPTemp,linePoint);

                                    QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\trunckSearchFail";
                                    path += QString::number(1)+".obj";
                                    MeshCommonArg::writePoints( linePoint,path.toStdString());
                            }
*/

                            isFindTrunckCur = true;
                            break;
                       }

                   }
                }

            }
        }
        if(isFindTrunckCur)
        {
            isFindTrunck = true;
            float stickLenTemp = Math3DHelper::distance(searchTrunckStartPTemp,upLinkDowmP);
            if(stickLenTemp < stickLength) //找到树枝长度最小的情况
            {
                stickLength = stickLenTemp;
                searchTrunckStartP = searchTrunckStartPTemp;
                searchTrunckEndP = searchTrunckEndPTemp;
            }

        }

    }
    //test
    /*
    if(!isFindTrunck)
    {
        stickSearchFailCnt++;
        std::vector<QVector3D> linePoint;
        for(auto& stickPoint:pointAroundVerticalVec)
        {
            Math3DHelper::getLinePoint(upLinkDowmP,stickPoint,linePoint);
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\stickLengthSearchFail";
        path += QString::number(stickSearchFailCnt)+".obj";
        MeshCommonArg::writePoints( linePoint,path.toStdString());
    }
*/
    //test
    //QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\stickDirSearchFail";
    //path += QString::number(1)+".obj";
    //MeshCommonArg::writePoints( linePoint,path.toStdString());


    if(isFindTrunck)//生成一颗支撑树 ,一些字段的值暂时没有设置
    {
        OriginalTreeDataMy treeData;
        treeData.isGroundTree =true;
        treeData.treeAttr = NORMALTREE;
        treeData.bottomP = {searchTrunckEndP[0],searchTrunckEndP[1],0};
        treeData.trunckDowmP = searchTrunckEndP;
        treeData.trunckUpP = searchTrunckStartP;
        treeData.upLinkDownP = upLinkDowmP;
        treeData.upLinkUpP = supportTip.point;
        treeData.isHasStick = true;
        allocationTreeMemory( treeData,tree);
        return CREATETREE_SUC;
    }
    else //落在模型上的支撑，或者落地距离太短的支撑
    {
          //从uplink 的下端点位置，垂直下落到模型上。
       OpenMesh::Vec3d trunckDownPoint;
       OpenMesh::Vec3d bottomPoint;
       bool isVertical;
       bool isGround;
       int res = createVerticalTrunck(mesh,false,upLinkDowmP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
       if(res != CREATEVT_SUC)
       {
            if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                Math3DHelper::getLinePoint(upLinkUpP,upLinkDowmP, m_CreateTreeFail_errorCode3_PointVec);
                Math3DHelper::getLinePoint(upLinkDowmP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
            }
            if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
            {
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);

            }

            return res;
       }
       OriginalTreeDataMy treeData;
       getOriginalTreeDataAfterLinkCal(supportTip,upLinkUpP,upLinkDowmP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
       allocationTreeMemory( treeData,tree);
       return CREATETREE_SUC;
    }
    return CREATETREE_SUC;
}


bool TreeSupportLib::drawTreeLine(TreeMy* tree,std::vector<QVector3D>& linePoint)
{
    for(auto& botP:tree->bottomPointVec) //底部点连接到主干底端
    {
        Math3DHelper::getLinePoint(botP->point,tree->jointPointVec[0]->point,linePoint);

    }
    auto& upJoint = tree->stickNode;
    auto& downJoint = tree->jointPointVec[0];
    Math3DHelper::getLinePoint(downJoint->point,upJoint->point,linePoint);

    std::set<NodeMy*> drawNodeSet;
    drawNodeSet.insert(tree->stickNode);
    while(drawNodeSet.size()>0)
    {
        const auto& itr = drawNodeSet.begin();
        NodeMy* curNode = *itr;
        drawNodeSet.erase(itr);
        if(curNode->attr != LEAF_NODE )
        {
            for(auto& childNode : curNode->childNodeList)
            {
                drawNodeSet.insert(childNode);
                ConeAttribute coneType;
                if(curNode->attr == STICK_NODE)
                {
                    Math3DHelper::getLinePoint(curNode->point,childNode->point,linePoint);


                }
                else if(curNode->attr == LINK_NODE)
                {
                     Math3DHelper::getLinePoint(curNode->point,childNode->point,linePoint);

                }
                else if( curNode->attr == TRUNCK_UP_NODE )
                {
                    Math3DHelper::getLinePoint(curNode->point,childNode->point,linePoint);
                }

            }
        }

    }
    return true;
}

bool TreeSupportLib::writeCrossBarEntityList(CrossBarEntityList& crossBarEntityList,std::string path)
{
    MyMesh meshSupport;
    QList<GeomTriangle> originModel;
    GeomTriangle geoTri;
    int cntCone = 0;
    int drawConeCntTest = 0;
    for(auto& crossBarEntity:crossBarEntityList)
    {
        for(auto& faceTemp: crossBarEntity.triGeo.faces)
        {
            auto& vert0 = crossBarEntity.triGeo.vertices[faceTemp[0]];

            auto& vert1 = crossBarEntity.triGeo.vertices[faceTemp[1]];

            auto& vert2 =  crossBarEntity.triGeo.vertices[faceTemp[2]];
            geoTri.vertex[0] = {vert0[0],vert0[1],vert0[2]};
            geoTri.vertex[1] = {vert1[0],vert1[1],vert1[2]};
            geoTri.vertex[2] = {vert2[0],vert2[1],vert2[2]};
            //if(cntCone !=1 && cntCone !=2 )
            originModel.push_back(geoTri);
        }
        drawConeCntTest++;
    }
    util::saveToObj(originModel,path.c_str());
    return true;
}

bool TreeSupportLib::writeTreeEntityList(TreeEntityList& treeEntityList,std::string path)
{
    MyMesh meshSupport;
    QList<GeomTriangle> originModel;
    GeomTriangle geoTri;
    int cntCone = 0;
    int drawConeCntTest = 0;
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
            pathTemp += "_cone.stl";
            if(drawConeCntTest==0)
            {
               // util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());

            }

        }

        for(auto& sphere :treeTemp.spheres)
        {
            QList<GeomTriangle> originConeModel;
            MyMesh meshConeSupport;
            cntCone ++;
            for(auto& faceTemp: sphere.triGeo.faces)
            {
                auto& vert0 = sphere.triGeo.vertices[faceTemp[0]];

                auto& vert1 = sphere.triGeo.vertices[faceTemp[1]];

                auto& vert2 =  sphere.triGeo.vertices[faceTemp[2]];
                geoTri.vertex[0] = {vert0[0],vert0[1],vert0[2]};
                geoTri.vertex[1] = {vert1[0],vert1[1],vert1[2]};
                geoTri.vertex[2] = {vert2[0],vert2[1],vert2[2]};
                //if(cntCone !=1 && cntCone !=2 )
                originModel.push_back(geoTri);

                originConeModel.push_back(geoTri);
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\";
            pathTemp += QString::number(cntCone);
            pathTemp += "_sphere.stl";
            if(drawConeCntTest==0)
            {
                //util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
            }
        }
        drawConeCntTest++;
    }
    //util::saveToBinaryStl(originModel,path.c_str());
    util::saveToObj(originModel,path.c_str());



    return true;
}
//合并支撑会带来参数计算的紊乱，需要想清楚这块的逻辑
bool TreeSupportLib::calDrawtreePara(TreeMy* tree,bool isAdaptivePara,float scaleIn,DrawTreePara& para)
{
    if(!isAdaptivePara || scaleIn >1.0f)
        scaleIn = 1.0f;
    float scale = scaleIn;
    if(tree->isMergeFrom && !tree->isMergeTo)
    {
        scale = tree->upLinkScale;
    }
    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();
    para.port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;
    para.supportStickUpCircleR = curConfig.supportParaBar.structure.bar.brunch.topWidth /2 *scale;
    para.supportStickDownCircleR = curConfig.supportParaBar.structure.bar.brunch.botWidth /2 *scale;
    para.upEmbedWidthInDepth = curConfig.supportParaBar.structure.connect.top.topWidth *scale; //上方嵌入体的顶部的宽度
    para.upEmbedDistanceInPart = curConfig.supportParaBar.structure.connect.top.distanceInPart; //上方嵌入体的顶部的插入深度
    para.upLinkLength = curConfig.supportParaBar.structure.connect.top.length; //绘制中使用支撑点到uplink的底部点的距离即可
    para.downEmbedWidthInDepth = curConfig.supportParaBar.structure.connect.bottom.topWidth *scale;
    para.downEmbedDistanceInPart = curConfig.supportParaBar.structure.connect.bottom.distanceInPart;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInDepth + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    para.supportUpLinkUpCircleR = TreeSupportConfigIns::treeSupportConfig.supportUpLinkUpWidth /2 *scale;
    para.supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleR ;
    para.supportUpLinkDownCircleR  = curConfig.supportParaBar.structure.bar.brunch.topWidth/2 *scale; //此处数值衔接stick 的上方宽度，需要修改
    para.supportDownLinkUpCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth/2 *scale; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    para.supportDownLinkLen = curConfig.supportParaBar.structure.connect.bottom.length;
    if(!tree->isGroundTree)
    {
       para.supportDownLinkLen = Math3DHelper::distance(tree->bottomPointVec[0]->point,tree->jointPointVec[0]->point);
    }
    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInDepth + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
    para.supportDownLinkDownCircleR  = TreeSupportConfigIns::treeSupportConfig.supportDownLinkDownWidth /2 *scale;
    para.supportDownLinkDownCircleRFromSet = para.supportDownLinkDownCircleR;
    para.trunckUpCircleR = curConfig.supportParaBar.structure.bar.trunk.topWidth / 2 *scale;
    para.trunckDowmCircleR = curConfig.supportParaBar.structure.bar.trunk.botWidth / 2 *scale;
    para.treeDowmBaseCircleR = curConfig.supportParaBar.structure.connect.platform.radius;
    para.bottomBaseSlotAngle = curConfig.supportParaBar.structure.connect.platform.slotAngle;
    para.bottomBaseHeight = curConfig.supportParaBar.structure.connect.platform.height;
    para.bottomBaseUpR = para.treeDowmBaseCircleR - std::tan(Math3DHelper::angleToRadian(para.bottomBaseSlotAngle))*para.bottomBaseHeight;

    para.isUpLinkBallContact = curConfig.supportParaBar.structure.connect.top.ballContact *scale;
    para.isDownLinkBallContact = curConfig.supportParaBar.structure.connect.bottom.ballContact *scale;

    para.upEmbedBallDiameter = curConfig.supportParaBar.structure.connect.top.ballDiameter *scale;
    para.downEmbedBallDiameter = curConfig.supportParaBar.structure.connect.bottom.ballDiameter *scale;

    if(tree->isMergeFrom && !tree->isMergeTo) //合并的支撑只需要用到上述参数，不需要考虑自适应退化的问题。
    {
       return true;
    }

    float trunckLen;
    float minLen;
    float stickMinLen = std::numeric_limits<float>::max();
    float stickLenTemp = 0.f;
    float botMinLen = std::numeric_limits<float>::max();
    float botLenTemp = 0.f;

    //退化型支撑的自适应参数修改
    if(tree->treeAttr == RETROGRADE  )//暂时只考虑柱状支撑，多层树状先不考虑,且默认 tree->jointPointVec中只有一个关节点, 底座位置是垂直方向放置trunck,衔接处不用添加圆球
    { //退化支撑的配置自适应修改
         stickMinLen = std::numeric_limits<float>::max();
         stickLenTemp = 0.f;
        for(const auto& linkNodeTemp:tree->stickNode->childNodeList) //最短的树枝 长度
        {
            stickLenTemp = Math3DHelper::distance(linkNodeTemp->point,tree->stickNode->point);
            if(stickLenTemp < stickMinLen)
            {
                stickMinLen = stickLenTemp;
            }
        }

        if(!tree->isGroundTree)
        {
            for(const auto& botNodeTemp:tree->bottomPointVec) //最短的底座长度
            {
                botLenTemp = Math3DHelper::distance(botNodeTemp->point,tree->jointPointVec[0]->point);
                if(botLenTemp < botMinLen)
                {
                    botMinLen = botLenTemp;
                }
            }
        }

         trunckLen = Math3DHelper::distance(tree->stickNode->point,tree->jointPointVec[0]->point);
         minLen = std::min( std::min(stickMinLen,trunckLen), std::min(para.trunckDowmCircleR*2,para.trunckUpCircleR*2) );
        if(!tree->isGroundTree)
        {
            minLen = std::min(minLen,botMinLen); //下接触的长度
        }
        //para.trunckDowmCircleR = minLen/3; //这样衔接位置可以绘制 minLen/2 半径的球体衔接
        para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤，
        para.treeDowmBaseCircleR = para.trunckDowmCircleR;
        para.bottomBaseUpR = para.treeDowmBaseCircleR;
        para.trunckUpCircleR = para.trunckDowmCircleR;
        para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
        para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
        para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
        //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
        float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
        float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
        para.upLinkLength = upLinkLengthReal;
        para.upEmbedDistanceInPart = upEmbedDistanceInPartReal;

        para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
        para.upEmbedWidthInDepth = 0.6*para.supportUpLinkUpCircleR;
        para.downEmbedWidthInDepth = para.upEmbedWidthInDepth;

        para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
        para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;

        float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;

        float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;

        para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR,upEmbedBallDiameterScale );
        para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR,downEmbedBallDiameterScale) ;


    }
//后面需要删除这段代码
    para.trunckLen = trunckLen;
    para.minLen = minLen;
    para.stickMinLen = stickMinLen ;
    para.stickLenTemp = stickLenTemp;
    para.botMinLen = botMinLen ;
    para.botLenTemp = botLenTemp ;
    return true;
}
bool TreeSupportLib::drawConnectBranch(CrossBarEntityList& crossBarEntityList)
{
    for(auto& ele:m_idToCrossBarMap)
    {
        CrossBarEntity crossBarEntity;
        CrossBarMy*& crossBar = ele.second;
        crossBarEntity.id = crossBar->id;
        const TreeSupportConfig& configTemp = TreeSupportConfigIns::getChildConfig(crossBar->configId);
        float crossBarR  = configTemp.supportParaBar.structure.cross.width/2;
        int port = configTemp.supportParaBar.structure.bar.polygonEdgeNumber;
        drawCone(crossBarR,{crossBar->startPoint[0],crossBar->startPoint[1],crossBar->startPoint[2]}, crossBarR, {crossBar->endPoint[0],crossBar->endPoint[1],crossBar->endPoint[2]},port,crossBarEntity.triGeo);
        crossBarEntityList.push_back(std::move(crossBarEntity));
    }
    return true;
}
bool TreeSupportLib::drawTree(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut)
{

    const TreeSupportConfig& curConfig = TreeSupportConfigIns::getCurConfig();

    int &port = para.port;
    float& supportStickUpCircleR = para.supportStickUpCircleR;
    float &supportStickDownCircleR = para.supportStickDownCircleR;
    float &upEmbedWidthInDepth = para.upEmbedWidthInDepth; //上方嵌入体的顶部的宽度
    float &upEmbedDistanceInPart = para.upEmbedDistanceInPart; //上方嵌入体的顶部的插入深度
    float &upLinkLength = para.upLinkLength ; //绘制中使用支撑点到uplink的底部点的距离即可
    float &downEmbedWidthInDepth = para.downEmbedWidthInDepth;
    float &downEmbedDistanceInPart = para.downEmbedDistanceInPart ;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInDepth + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    float &supportUpLinkUpCircleR = para.supportUpLinkUpCircleR ;
    float &supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleRFromSet ;
    float &supportUpLinkDownCircleR  = para.supportUpLinkDownCircleR ; //此处数值衔接stick 的上方宽度，需要修改
    float &supportDownLinkUpCircleR = para.supportDownLinkUpCircleR ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    float &supportDownLinkLen = para.supportDownLinkLen ;

    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInDepth + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
    float &supportDownLinkDownCircleR  =para.supportDownLinkDownCircleR ;
    float &supportDownLinkDownCircleRFromSet = para.supportDownLinkDownCircleRFromSet ;
    float &trunckUpCircleR = para.trunckUpCircleR ;
    float &trunckDowmCircleR = para.trunckDowmCircleR ;
    float &treeDowmBaseCircleR = para.treeDowmBaseCircleR ;
    float &bottomBaseSlotAngle = para.bottomBaseSlotAngle ;
    float &bottomBaseHeight = para.bottomBaseHeight ;
    float &bottomBaseUpR = para.bottomBaseUpR ;

    bool  &isUpLinkBallContact = para.isUpLinkBallContact ;
    bool  &isDownLinkBallContact = para.isDownLinkBallContact ;

    float &upEmbedBallDiameter = para.upEmbedBallDiameter ;
    float &downEmbedBallDiameter = para.downEmbedBallDiameter ;



    supportTreeTriOut.treeId = tree->treeId;
    ConeEntity coneEnt;
    SphereEntity sphereEnt;
    if( !(tree->isMergeFrom && !tree->isMergeTo))
    {
        if(tree->isGroundTree)
        {
            for(auto& botP:tree->bottomPointVec) //底部点连接到主干底端
            {
                drawCone(  treeDowmBaseCircleR,botP->point, bottomBaseUpR,tree->jointPointVec[0]->point,port,coneEnt.triGeo);
                coneEnt.nodeConnect.parentNodeId1 = botP->nodeId;
                coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                coneEnt.attibute = Ground;
                supportTreeTriOut.cones.push_back(std::move(coneEnt));
            }
        }
        else //落模型上的支撑
        {
            //绘制插入深度，断点，球形接触等等
            //绘制插入的DownEmbed
            ConeAttribute coneType;
            if(isDownLinkBallContact) //下接触 顶尖球形接触
            {
                OpenMesh::Vec3d downPoint =  tree->bottomPointVec[0]->point;//下接触的点
                drawSphere(downPoint,downEmbedBallDiameter,sphereEnt.triGeo);
                sphereEnt.attribute = BottEmbedSphere;
                sphereEnt.nodeId = -1;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

            }
            else //无球形接触，就正常的插入深度  ,底部插入深度的自适应设置处理不完善，后续需要补充
            {
                coneType = DownEmbed;
                OpenMesh::Vec3d normal = tree->jointPointVec[0]->point - tree->bottomPointVec[0]->point;
                normal = normal.normalize();
                OpenMesh::Vec3d downEmbedEndPoint =  tree->bottomPointVec[0]->point - normal*downEmbedDistanceInPart;
                drawCone(  downEmbedWidthInDepth/2,downEmbedEndPoint,supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, port,coneEnt.triGeo);
                coneEnt.nodeConnect.parentNodeId1 = -1;//没有为 embed 控件分配nodeid ，
                coneEnt.nodeConnect.childNodeId2 = tree->bottomPointVec[0]->nodeId;
                coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                supportTreeTriOut.cones.push_back(std::move(coneEnt));

            }
            //绘制 DownLink
            drawCone(  supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, trunckDowmCircleR,tree->jointPointVec[0]->point,port,coneEnt.triGeo);
            coneEnt.nodeConnect.parentNodeId1 = tree->bottomPointVec[0]->nodeId;
            coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
            coneEnt.attibute = DownLink;
            supportTreeTriOut.cones.push_back(std::move(coneEnt));


        }
        if(!tree->isGroundTree)
        {
            //绘制trunckDown 位置处的关节球
            OpenMesh::Vec3d trunckDownPoint =  tree->jointPointVec[0]->point;//下接触的点
            drawSphere(trunckDownPoint,trunckDowmCircleR,sphereEnt.triGeo);
            sphereEnt.attribute = TrunckDownSphere;
            sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
            supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
        }



        //绘制主干
        auto& upJoint = tree->stickNode;
        auto& downJoint = tree->jointPointVec[0];
        drawCone(  trunckDowmCircleR,downJoint->point,trunckUpCircleR,upJoint->point, port,coneEnt.triGeo);
        coneEnt.nodeConnect.parentNodeId1 = downJoint->nodeId;
        coneEnt.nodeConnect.childNodeId2 = upJoint->nodeId;
        coneEnt.attibute = Trunk;
        supportTreeTriOut.cones.push_back(std::move(coneEnt));

        //绘制trunckUp 位置处的关节球 ,最好确定是否存在拐弯，拐弯才绘制关节球

        OpenMesh::Vec3d trunckUpPoint =  tree->stickNode->point;//下接触的点
        drawSphere(trunckUpPoint,trunckUpCircleR,sphereEnt.triGeo);
        sphereEnt.attribute = TrunckUpSphere;
        sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

    }


    std::set<NodeMy*> drawNodeSet;
    drawNodeSet.insert(tree->stickNode);
    while(drawNodeSet.size()>0)
    {
        const auto& itr = drawNodeSet.begin();
        NodeMy* curNode = *itr;
        drawNodeSet.erase(itr);
        if(curNode->attr != LEAF_NODE )
        {
            for(auto& childNode : curNode->childNodeList)
            {
                drawNodeSet.insert(childNode);
                ConeAttribute coneType;
                if(curNode->attr == STICK_NODE) //多层树枝stick时会出现这类节点
                {
                    coneType = Stick;
                    drawCone( supportStickDownCircleR,curNode->point, supportStickUpCircleR,childNode->point,port,coneEnt.triGeo);
                    OpenMesh::Vec3d curPoint =  curNode->point;//Stick关节球
                    drawSphere(curPoint,supportStickDownCircleR,sphereEnt.triGeo);
                    sphereEnt.attribute = StickToLinkSphere;
                    sphereEnt.nodeId = curNode->nodeId;
                    supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

                }
                else if(curNode->attr == LINK_NODE) //curNode的preNode一定是 stickNode
                {
                     coneType = UpLink;
                    drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point,port,coneEnt.triGeo);
                     OpenMesh::Vec3d curPoint =  curNode->point;//link底部的关节球
                     drawSphere(curPoint,supportStickDownCircleR,sphereEnt.triGeo);
                     sphereEnt.attribute = StickToLinkSphere;
                     sphereEnt.nodeId = curNode->nodeId;
                     supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

                }
                else if(curNode->attr == TRUNCK_UP_NODE) //绘制树枝
                {
                    if(childNode->attr == LEAF_NODE ) // TRUNCK_UP_NODE 可以连接 STICK_NODE（多层树枝），或者 LINK_NODE（一层树枝），或者 LEAF_NODE（没有树枝，直接link末端与TRUNCK_UP_NODE重合 ）
                    {
                       coneType = UpLink;
                       drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point, port,coneEnt.triGeo);
                       //此处要出现拐弯才需要绘制关节球 ,此处在 trunck 绘制过程中已经绘制，不需要重复绘制
                      // OpenMesh::Vec3d curPoint =  curNode->point;//trunck 上部的关节球
                      // drawSphere(curPoint,supportUpLinkDownCircleR,sphereEnt.triGeo);
                      // sphereEnt.attribute = TrunckToLinkSphere;
                      // sphereEnt.nodeId = curNode->nodeId;
                     //  supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                    }
                    else
                    {

                        coneType = Stick;
                        drawCone(  supportStickDownCircleR,curNode->point,supportStickUpCircleR,childNode->point, port,coneEnt.triGeo);
                        //此处要出现拐弯才需要绘制关节球
                        OpenMesh::Vec3d curPoint =  curNode->point;//trunck 上部的关节球
                        drawSphere(curPoint,supportStickDownCircleR,sphereEnt.triGeo);
                        sphereEnt.attribute = TrunckUpSphere;
                        sphereEnt.nodeId = curNode->nodeId;
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                    }
                }
                coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                coneEnt.nodeConnect.childNodeId2 = childNode->nodeId;
                coneEnt.attibute = coneType;
                supportTreeTriOut.cones.push_back(std::move(coneEnt));


            }
        }
        else //绘制插入深度，断点，球形接触  等等
        {
            ConeAttribute coneType;
            if(isUpLinkBallContact) //顶尖球形接触
            {
                coneType = UpEmbed;
                OpenMesh::Vec3d tipPoint =  curNode->point;//支撑点为中心绘制球体
                drawSphere(tipPoint,upEmbedBallDiameter,sphereEnt.triGeo);
                sphereEnt.attribute = TopEmbedSphere;
                sphereEnt.nodeId = -1;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

            }
            else //无球形接触，就正常的插入深度
            {
                coneType = UpEmbed;
                OpenMesh::Vec3d embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                drawCone(  supportUpLinkUpCircleR,curNode->point,upEmbedWidthInDepth/2,embedEndPoint, port,coneEnt.triGeo);
                coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                coneEnt.nodeConnect.childNodeId2 = -1; //没有为 embed 控件分配nodeid ，
                coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                supportTreeTriOut.cones.push_back(std::move(coneEnt));

            }
        }

    }
    return true;
}
bool TreeSupportLib::drawCone(float downR,OpenMesh::Vec3d downCenter,float upR,OpenMesh::Vec3d upCenter,int port,GeomTriangles& cone)
{
    std::vector<OpenMesh::Vec3d> downRoundPointVec;
    std::vector<OpenMesh::Vec3d> upRoundPointVec;
    float height = Math3DHelper::distance(upCenter,downCenter);
    float decreaseAngle = 360.0f/port;
    float angle = 0.f;
    OpenMesh::Vec3d p;
     OpenMesh::Vec3d pUp;
    for(int i=0;i<port;i++)
    {
        angle = decreaseAngle*i;
        p[0] = std::cos(Math3DHelper::angleToRadian(angle))*downR;
        p[1] = std::sin(Math3DHelper::angleToRadian(angle))*downR;
        p[2] = 0;
        downRoundPointVec.emplace_back(std::move(p));
        pUp[0] = std::cos(Math3DHelper::angleToRadian(angle))*upR;
        pUp[1] = std::sin(Math3DHelper::angleToRadian(angle))*upR;
        pUp[2] = height;
        upRoundPointVec.emplace_back(std::move(pUp));

    }
    OpenMesh::Vec3d dir = upCenter - downCenter;
    QMatrix4x4 trans;
    auto rotationQua = QQuaternion::rotationTo(QVector3D(0,0,1),QVector3D(dir[0],dir[1],dir[2]));
    QMatrix4x4 transRotation;
    transRotation.rotate(rotationQua);
    QMatrix4x4 transMove;
    transMove.translate(QVector3D(downCenter[0],downCenter[1],downCenter[2]));
    trans = transMove*transRotation;
    QVector3D tempQp;

    for(int i=0;i<downRoundPointVec.size();i++) //下圈点
    {
        OpenMesh::Vec3d& pTemp = downRoundPointVec[i];
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        cone.vertices.push_back(std::array<float, 3>{(float)tempQp[0],(float)tempQp[1],(float)tempQp[2]});
    }
    for(int i=0;i<upRoundPointVec.size();i++) //上圈点
    {
        OpenMesh::Vec3d& pTemp = upRoundPointVec[i];
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        cone.vertices.push_back(std::array<float, 3>{(float)tempQp[0],(float)tempQp[1],(float)tempQp[2]});
    }
    OpenMesh::Vec3d downCenterTemp = {0,0,0}; //下中心
    tempQp = trans*QVector3D(downCenterTemp[0],downCenterTemp[1],downCenterTemp[2]);
    cone.vertices.push_back(std::array<float, 3>{(float)tempQp[0],(float)tempQp[1],(float)tempQp[2]});
    OpenMesh::Vec3d upCenterTemp = {0,0,height}; //上中心
    tempQp = trans*QVector3D(upCenterTemp[0],upCenterTemp[1],upCenterTemp[2]);
    cone.vertices.push_back(std::array<float, 3>{(float)tempQp[0],(float)tempQp[1],(float)tempQp[2]});


    int downPSize = downRoundPointVec.size();
    for(int i=0;i<upRoundPointVec.size();i++)
    {
        cone.faces.push_back(std::array<int, 3>{i,(i+1)%downPSize,i+downPSize}); //下，下，上
        cone.faces.push_back(std::array<int, 3>{(i+1)%downPSize,(i+1)%downPSize+downPSize,i+downPSize}); //下，上，上
        cone.faces.push_back(std::array<int, 3>{(i+1)%downPSize,i,downPSize*2}); //下，下，中
        cone.faces.push_back(std::array<int, 3>{i+downPSize,(i+1)%downPSize+downPSize,1+downPSize*2}); //上，上，中
    }
    cone.facecount = cone.faces.size();
    cone.vertcount = cone.vertices.size();

    return true;
}
bool TreeSupportLib::drawSphere(OpenMesh::Vec3d center, float radius,GeomTriangles& sphere)
{
    QList<GeomTriangle> unitCirleTriangles;
    int spherePort = 16;
    float zPortions = spherePort;
    float xyPortions = spherePort;
    float zAngleUnit = M_PI / zPortions, zyAngleUnit = 2.0 * M_PI / (xyPortions - 1);

    auto normal_ = [](QVector3D v0, QVector3D v1, QVector3D v2) {
        return QVector3D::normal(v1 - v0, v2 - v1);
    };
    int index0 = -1;
    for (int z = 1; z < (zPortions-1); ++z) { //绘制单位球体  ,此处单位圆可以提前绘制好，减少计算量
        for (int x = 0; x < xyPortions; ++x) { //球面上从上到下的经度顺序，截取上下两个个纬度，纬度方向逆时针顺序

            QList<QVector3D> quad;

            float z_ = cos(z * zAngleUnit);
            float r_ = sqrt(1.0 - z_ * z_);
            float x_ = r_ * cos(x * zyAngleUnit);
            float y_ = r_ * sin(x * zyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});
            index0 = sphere.vertices.size()-1;

            z_ = cos((z + 1) * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos(x * zyAngleUnit);
            y_ = r_ * sin(x * zyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            z_ = cos((z + 1) * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos((x + 1) * zyAngleUnit);
            y_ = r_ * sin((x + 1) * zyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            z_ = cos(z * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos((x + 1) * zyAngleUnit);
            y_ = r_ * sin((x + 1) * zyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            sphere.faces.push_back({index0,index0+1,index0+2});
            sphere.faces.push_back({index0,index0+2,index0+3});

            if(z==(zPortions-2))
            {
                z_ = -1;
                x_ = 0;
                y_ = 0;
                 sphere.vertices.push_back({x_, y_, z_});
                sphere.faces.push_back({index0+1,index0+4,index0+2});

            }
            else if(z== 1)
            {
                z_ = 1;
                x_ = 0;
                y_ = 0;
                sphere.vertices.push_back({x_, y_, z_});
                sphere.faces.push_back({index0+4,index0,index0+3});

            }
        }
    }
    sphere.facecount = sphere.faces.size();
    sphere.vertcount = sphere.vertices.size();

    QList<GeomTriangle> triangles = unitCirleTriangles;

    QMatrix4x4 transform;
    QVector3D centerQ(center[0],center[1],center[2]);
    transform.translate(centerQ);
    transform.scale(radius);
    for (auto& v : sphere.vertices) {
        QVector3D vTr = transform * QVector3D(v[0],v[1],v[2]);
        v = {vTr[0],vTr[1],vTr[2]};
    }
    return true;

}
bool TreeSupportLib::addTreeByHandle(QVector3D point, int faceIndex, GeomTrianglesType meshType, AnycubicSupport::TreeEntity& supportTreeTriOut)
{

    if(m_triIndexToFaceIDMapS.find(meshType) == m_triIndexToFaceIDMapS.end())
    {
        return false;
    }
    if(m_triIndexToFaceIDMapS[meshType].find(faceIndex) == m_triIndexToFaceIDMapS[meshType].end())
    {
        return false;
    }
     MyMesh& mesh = m_meshMap[meshType];
    int faceId = m_triIndexToFaceIDMapS[meshType][faceIndex];
    OpenMesh::FaceHandle face = mesh.face_handle(faceId);
/*
    if(mesh.texture_index(face) == UP_FACE_INDEX) //点击了朝上的面片
    {
        return false;
    }

    if(!face.is_valid())
        return false;
*/
    OpenMesh::Vec3d fn = mesh.calc_face_normal(face);
    OpenMesh::Vec3d verticalN(0,0,-1);
    double dotValue = Math3DHelper::dotProduct(fn,verticalN);
    if(dotValue < 0)
    {
        return false;
    }




    SupportTip tip;
    tip.point = OpenMesh::Vec3d{point[0],point[1],point[2]};
    tip.normnal = fn;
    TreeMy* tree;
    bool isAdaptivePara;
    float scale;
    float upLinkScale;
    int res = createOneTree(mesh,tip,tree,isAdaptivePara,scale,upLinkScale);
    if(res == CREATETREE_SUC)
    {
        DrawTreePara para;
        calDrawtreePara(tree,isAdaptivePara,scale,para);
        int filterType = -1;
        OpenMesh::Vec3d newBottomPt;
        if(!checkVerticalTrunckCollision(mesh,tree, para,filterType,newBottomPt))
        {
            drawTree(tree,para,supportTreeTriOut);
            TreeEntityList treeEntityList;
            treeEntityList.push_back(supportTreeTriOut);
            writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\addTreeByHandle.obj");
                //createOneTree(mesh,tip,tree);
        }
        else
        {
            if(filterType == 1)
            {
                tree->bottomPointVec[0]->point = newBottomPt;
                tree->treeAttr = RETROGRADE;
                calDrawtreePara(tree,isAdaptivePara,scale,para);
                drawTree(tree,para,supportTreeTriOut);
                TreeEntityList treeEntityList;
                treeEntityList.push_back(supportTreeTriOut);
                writeTreeEntityList(treeEntityList,"E:\\zyl\\modelData\\supportModelData\\outputData\\addTreeByHandle.obj");
            }
        }
    }





    return true;
}

bool  TreeSupportLib::getTreeGroups(AnycubicSupport::TreeGroup& treeDataOut,AnycubicSupport::SupportConfigGroup& config)const
{
    config = TreeSupportConfigIns::m_configGroup;
    for(auto& crossMyEle:m_idToCrossBarMap) //crossbar
    {
        CrossBar crossTemp;
        crossTemp.id = crossMyEle.second->id;
        crossTemp.startTreeId = crossMyEle.second->startTreeId;
        crossTemp.endTreeId = crossMyEle.second->endTreeId;
        crossTemp.startPoint = crossMyEle.second->startPoint;
        crossTemp.endPoint = crossMyEle.second->endPoint;
        crossTemp.configId = crossMyEle.second->configId;
        treeDataOut.crossBarMap[crossTemp.id] = std::move(crossTemp);
    }
    for(auto& treeMyEle:m_idToTreeMap)
     {
        Tree treeTemp;
        treeTemp.id = treeMyEle.first;
        treeTemp.configId = treeMyEle.second->configId;
        treeTemp.treeAttribute = treeMyEle.second->treeAttr;

        TNodeConnect connEnt;
        TNode nodeTemp;
        for(auto& botP:treeMyEle.second->bottomPointVec) //底部点连接到主干底端
        {
            connEnt.parentNodeId1 = botP->nodeId;
            connEnt.childNodeId2 = treeMyEle.second->jointPointVec[0]->nodeId;
            treeTemp.connects.push_back(connEnt);
            nodeTemp.id = botP->nodeId;
            nodeTemp.point = QVector3D(botP->point[0],botP->point[1],botP->point[2]);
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
        nodeTemp.point = QVector3D(downJoint->point[0],downJoint->point[1],downJoint->point[2]);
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
            nodeTemp.point = QVector3D(curNode->point[0],curNode->point[1],curNode->point[2]);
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

    return true;
}


bool  TreeSupportLib::setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config)
{
    clearTreeSupport();
    std::map<int,int> oldToNewConfigIDMap;
    initConfigGroup(config,oldToNewConfigIDMap);
    std::map<int,int> oldToNewCrossBarIDMap;
    std::map<int,int> oldToNewNodeIDMap;
    std::map<int,int> oldToNewTreeIDMap;
    int newId = 0;
    for(const auto& treeIn:treeDataIn.treeMap)
    {
        TreeMy* treeMy = new TreeMy();
        newId = getID();
        m_idToTreeMap[newId] = treeMy;
        oldToNewTreeIDMap[treeIn.first] = newId;
    }
    for(const auto& crossIn:treeDataIn.crossBarMap) //crossbar
    {
        CrossBarMy* crossBarMy = new CrossBarMy();
        newId = getID();
        m_idToCrossBarMap[newId] = crossBarMy;
        oldToNewTreeIDMap[crossIn.first] = newId;
        crossBarMy->id = newId;
        crossBarMy->configId = oldToNewConfigIDMap[crossIn.second.configId];
        crossBarMy->endPoint = crossIn.second.endPoint;
        crossBarMy->endTreeId = oldToNewTreeIDMap[crossIn.second.endTreeId];
        crossBarMy->startPoint = crossIn.second.startPoint;
        crossBarMy->startTreeId = oldToNewTreeIDMap[crossIn.second.startTreeId];

    }

    for(const auto& treeIn:treeDataIn.treeMap)
    {
        int treeIdMy = oldToNewTreeIDMap[treeIn.first];
        TreeMy* treeMy = m_idToTreeMap[treeIdMy];
        treeMy->treeId = treeIdMy;
        treeMy->configId = oldToNewConfigIDMap[treeIn.second.configId];
        treeMy->treeAttr = treeIn.second.treeAttribute;
        for(auto& nodeEle: treeIn.second.nodeMap)
        {
            NodeMy* nodeMy = new NodeMy();
            newId = getID();
            m_idToNodeMap[newId] = nodeMy;
            oldToNewNodeIDMap[nodeEle.first] = newId;
            const QVector3D& nodePointIn = nodeEle.second.point;
            nodeMy->point = {nodePointIn[0],nodePointIn[1],nodePointIn[2]};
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
    }


    ////////test

    std::vector<QVector3D> treeLinePoint;
    TreeEntity supportTreeTri;
    TreeEntityList treeEntityList;
    int cnt =0;
    for(auto& treeEle:m_idToTreeMap)
    {
        DrawTreePara para;
        calDrawtreePara(treeEle.second,false,1.f,para);

            drawTree(treeEle.second,para,supportTreeTri);
            drawTreeLine(treeEle.second, treeLinePoint);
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





