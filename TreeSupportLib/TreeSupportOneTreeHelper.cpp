#include "TreeSupportOneTreeHelper.h"
#include "TreeSupportConfigHelper.h"
#include <QMutexLocker>

void TreeSupportOneTreeHelper::initTreeSupportOneTreeHelper(TreeSupportCollisionHelper* collisionCheckHelplerTemp,std::map<int,TreeMy*>* idToTreeMapPtr,std::map<int,NodeMy*>* idToNodeMapPtr,std::mutex* supportLibMutexPtr)
{
    collisionCheckHelpler = collisionCheckHelplerTemp;
    m_idToNodeMapPtr = idToNodeMapPtr;
    m_idToTreeMapPtr = idToTreeMapPtr;
    m_supportLibMutexPtr = supportLibMutexPtr;
}

bool TreeSupportOneTreeHelper::connectReinforceTree(MyMesh& mesh,TreeMy* treeIn,TreeMy* reinforceTree,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVec)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float angle  = curConfig.configOld.supportParaBar.structure.cross.angle;
    float startHeight  = curConfig.configOld.supportParaBar.structure.cross.startHeight;
    float reinforceSingleTreeMaxHorizontalDis = curConfig.configNew.reinforceSingleTreeMaxHorizontalDis;
    float interval  = curConfig.configOld.supportParaBar.structure.cross.interval;
    float crossBarR  = curConfig.configOld.supportParaBar.structure.cross.width/2;
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;

    //std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;

    Traits::Point centerTrunckUpP = treeIn->stickNode->point;
    Traits::Point centerTrunckDowmP = treeIn->jointPointVec[0]->point;
    Traits::Point searchTrunckUpP = reinforceTree->stickNode->point;
    Traits::Point searchTrunckDowmP = reinforceTree->jointPointVec[0]->point;
    int cnt=0;

    float upPosZ = std::min(centerTrunckUpP[2],searchTrunckUpP[2]);
    float downPosZ = std::max(centerTrunckDowmP[2],searchTrunckDowmP[2]);
    float crossBarHeight = std::tan(Math3DHelper::angleToRadian(angle))*reinforceSingleTreeMaxHorizontalDis;
    if((upPosZ - downPosZ) < (crossBarHeight+startHeight) )
    {//能进行连接的区间发现一层 crossbar都没法添加
        cnt++;
    }
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVecTemp;
    float curZ = downPosZ + startHeight;
    while((curZ+crossBarHeight) < upPosZ)
    {//生成交叉crossbar
        Traits::Point crossStartP1 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ};
        Traits::Point crossEndP1 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ+crossBarHeight};
        crossLineVec.emplace_back(crossStartP1,crossEndP1);
        Traits::Point crossStartP2 ={centerTrunckDowmP[0],centerTrunckDowmP[1],curZ+crossBarHeight};
        Traits::Point crossEndP2 ={searchTrunckUpP[0],searchTrunckUpP[1],curZ};
        crossLineVec.emplace_back(crossStartP2,crossEndP2);
        curZ += crossBarHeight + interval;
        //if( (curZ+crossBarHeight) > upPosZ)
          //  break;

    }
    for(auto& line:crossLineVec)
    {//没有触碰模型的crossbar加入保存
        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        bool isColl = collisionCheckHelpler->checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
        if(!isColl)
        {
            crossBarDataVecTemp.emplace_back(treeIn->treeId,line.first,reinforceTree->treeId,line.second);
        }
    }
    if(crossBarDataVecTemp.size()>0)
    {//准备连接下一个树的位置，不断扩散进行connnet
        std::copy(crossBarDataVecTemp.begin(),crossBarDataVecTemp.end(), std::back_inserter(crossBarDataVec) );
    }

    /*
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
    */
    return true;
}

bool TreeSupportOneTreeHelper::doubleReinforceSingleTree(MyMesh& mesh,TreeMy* treeIn,std::vector<TreeMy*>& reinforceTreeV,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVec,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceSingleTreeMaxHorizontalDis = curConfig.configNew.reinforceSingleTreeMaxHorizontalDis;
    float reinforceSingleTreeMaxHorizontalDisInit = reinforceSingleTreeMaxHorizontalDis;
    float supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2;
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDownCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float reinforceSingleTreeHorizontalDisMin = std::max(trunckUpCircleR,trunckDownCircleR)+0.2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    TreeSupportConfigMy::ConnectTipTypeMy connectType = TreeSupportConfigMy::VERTICAL;


    Traits::Point treeInTrunckUpP = treeIn->stickNode->point;
    Traits::Point treeInTrunckUpChildP = treeIn->stickNode->childNodeList[0]->point;
    Traits::Point initLinkDir = treeInTrunckUpP - treeInTrunckUpChildP;
    initLinkDir.normalized();
    Traits::Point downDir(0,0,-1);
    Traits::Point groundP(0,0,0);

    bool isFindSuc = false;
    Traits::Point reinforceTreeStickNodeP;
    Traits::Point treeCenterXy = {treeInTrunckUpP[0],treeInTrunckUpP[1],0};
    for(int k=0;k<3;k++)
    {
        if(k>0)
        {
            reinforceSingleTreeMaxHorizontalDis *= 0.5;
            reinforceSingleTreeMaxHorizontalDis  = std::max(reinforceSingleTreeHorizontalDisMin, reinforceSingleTreeMaxHorizontalDis);
        }
        Traits::Point trunckUpPDown = treeInTrunckUpP + downDir*reinforceSingleTreeMaxHorizontalDisInit; //treeInTrunckUpP位置下降一定距离作为坚强支撑的trunckUp高度位置
        std::vector<Traits::Point> roundPointVec;
        //Math3DHelper::getRoundPointVec(trunckUpPDown,downDir,reinforceSingleTreeMaxHorizontalDis,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort, roundPointVec);
        Math3DHelper::getRoundPointVec(trunckUpPDown,downDir,reinforceSingleTreeMaxHorizontalDis,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum, roundPointVec);
        for(int i=0;i<roundPointVec.size();i++)
        {
            Traits::Point& reinforceTreeStickNodePTemp = roundPointVec[i];



            bool isSomeSegInModel;
            //bool isReinforceTreeLinkHit = collisionCheckHelpler->checkConeCollision(treeInTrunckUpP, supportUpLinkUpCircleR,reinforceTreeStickNodePTemp,trunckUpCircleR,true,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,isSomeSegInModel);
            bool isReinforceTreeLinkHit = collisionCheckHelpler->checkConeCollision(treeInTrunckUpP, supportUpLinkUpCircleR,reinforceTreeStickNodePTemp,trunckUpCircleR,true,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,isSomeSegInModel);
            if(isReinforceTreeLinkHit)
                continue;
            groundP = reinforceTreeStickNodePTemp;
            groundP[2] = 0;
            //bool isReinforceTreeTrunckHit = collisionCheckHelpler->checkConeCollision(reinforceTreeStickNodePTemp, trunckUpCircleR,groundP,trunckDownCircleR,false,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,isSomeSegInModel);
            bool isReinforceTreeTrunckHit = collisionCheckHelpler->checkConeCollision(reinforceTreeStickNodePTemp, trunckUpCircleR,groundP,trunckDownCircleR,false,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,isSomeSegInModel);
            if(isReinforceTreeTrunckHit)
                continue;
            else
            {
                reinforceTreeStickNodeP = reinforceTreeStickNodePTemp;
                isFindSuc = true;
                break;
            }
        }
        if(!isFindSuc)
            continue;
        else
            break;
    }
    if(!isFindSuc)
        return false;
    bool isFindSuc2 = false;
    Traits::Point tree1Xy = {reinforceTreeStickNodeP[0],reinforceTreeStickNodeP[1],0};
    reinforceSingleTreeMaxHorizontalDis = curConfig.configNew.reinforceSingleTreeMaxHorizontalDis;
    Traits::Point reinforceTreeStickNodeP2;
    for(int k=0;k<3;k++)
    {
        if(k>0)
        {
            reinforceSingleTreeMaxHorizontalDis *= 0.5;
            reinforceSingleTreeMaxHorizontalDis  = std::max(reinforceSingleTreeHorizontalDisMin, reinforceSingleTreeMaxHorizontalDis);
        }
        Traits::Point trunckUpPDown = treeInTrunckUpP + downDir*reinforceSingleTreeMaxHorizontalDisInit; //treeInTrunckUpP位置下降一定距离作为坚强支撑的trunckUp高度位置
        std::vector<Traits::Point> roundPointVec;
        //Math3DHelper::getRoundPointVec(trunckUpPDown,downDir,reinforceSingleTreeMaxHorizontalDis,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort, roundPointVec);
        Math3DHelper::getRoundPointVec(trunckUpPDown,downDir,reinforceSingleTreeMaxHorizontalDis,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum, roundPointVec);
        for(int i=0;i<roundPointVec.size();i++)
        {
            Traits::Point& reinforceTreeStickNodePTemp = roundPointVec[i];

             Traits::Point tree2Xy = {reinforceTreeStickNodePTemp[0],reinforceTreeStickNodePTemp[1],0};
             Traits::Point dir2 = tree2Xy - treeCenterXy;
             Traits::Point dir1 = tree1Xy - treeCenterXy;
             dir2.normalized();
             dir1.normalized();
             float dotValueTemp = Math3DHelper::dotProduct(dir1,dir2);
             if( dotValueTemp > std::cos(Math3DHelper::angleToRadian(30)) || dotValueTemp < std::cos(Math3DHelper::angleToRadian(150)))
             {
                continue; // 两根加强支撑靠太近了，或则两个加强支撑分布在对向，中间主干支撑的两对向侧
             }

            bool isSomeSegInModel;
            //bool isReinforceTreeLinkHit = collisionCheckHelpler->checkConeCollision(treeInTrunckUpP, supportUpLinkUpCircleR,reinforceTreeStickNodePTemp,trunckUpCircleR,true,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,isSomeSegInModel);
            bool isReinforceTreeLinkHit = collisionCheckHelpler->checkConeCollision(treeInTrunckUpP, supportUpLinkUpCircleR,reinforceTreeStickNodePTemp,trunckUpCircleR,true,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,isSomeSegInModel);
            if(isReinforceTreeLinkHit)
                continue;
            groundP = reinforceTreeStickNodePTemp;
            groundP[2] = 0;
            //bool isReinforceTreeTrunckHit = collisionCheckHelpler->checkConeCollision(reinforceTreeStickNodePTemp, trunckUpCircleR,groundP,trunckDownCircleR,false,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,isSomeSegInModel);
            bool isReinforceTreeTrunckHit = collisionCheckHelpler->checkConeCollision(reinforceTreeStickNodePTemp, trunckUpCircleR,groundP,trunckDownCircleR,false,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,isSomeSegInModel);
            if(isReinforceTreeTrunckHit)
                continue;
            else
            {
                reinforceTreeStickNodeP2 = reinforceTreeStickNodePTemp;
                isFindSuc2 = true;
                break;
            }
        }
        if(!isFindSuc2)
            continue;
        else
            break;
    }
    if(!isFindSuc2)
        return false;

    OriginalTreeDataMy treeData;
    SupportTip supportTip;
    Traits::Point trunckDownPointTemp(0,0,0);
    //getOriginalTreeDataBeforeLinkCal(supportTip,treeInTrunckUpP,groundP,trunckDownPointTemp,true, false,treeData);
    getOriginalTreeDataAfterLinkCal(supportTip,treeInTrunckUpP,reinforceTreeStickNodeP,groundP,trunckDownPointTemp, true,false,treeData);

    SupportTip supportTip2;
    OriginalTreeDataMy treeData2;
    getOriginalTreeDataAfterLinkCal(supportTip2,treeInTrunckUpP,reinforceTreeStickNodeP2,groundP,trunckDownPointTemp, true,false,treeData2);

    TreeMy* reinforceTree = NULL;
    allocationTreeMemory( treeData,reinforceTree,!isPreview);
    reinforceTree->isReinForceSingleTree = true;
    //此处如果需要增加 tree中的一些数据初始化，可以在此补充，比如 supportTip
    reinforceTree->supportTip.attr = REINFORCE_SINGLE_TREE_SUPPORTTIP;
    reinforceTree->supportTip.point = treeInTrunckUpP;
    reinforceTree->supportTip.normnal = reinforceTreeStickNodeP - treeInTrunckUpP;
    reinforceTree->supportTip.normnal.normalized();
    reinforceTree->supportTip.tipId = TreeSupportConfigHelper::getTipID();
    reinforceTree->supportTip.faceId = -1; //加强支撑没有faceindex faceid
    reinforceTree->supportTip.faceIndex = -1;
    //reinforceTree->supportId = reinforceTree->supportTip.tipId; //单根加强支撑暂时不考虑把末端点加入到 全局的支撑点Map 中
    connectReinforceTree(mesh,treeIn,reinforceTree,crossBarDataVec);

    TreeMy* reinforceTree2 = NULL;
    allocationTreeMemory( treeData2,reinforceTree2,!isPreview);
    reinforceTree2->isReinForceSingleTree = true;
    //此处如果需要增加 tree中的一些数据初始化，可以在此补充，比如 supportTip
    reinforceTree2->supportTip.attr = REINFORCE_SINGLE_TREE_SUPPORTTIP;
    reinforceTree2->supportTip.point = treeInTrunckUpP;
    reinforceTree2->supportTip.normnal = reinforceTreeStickNodeP2 - treeInTrunckUpP;
    reinforceTree2->supportTip.normnal.normalized();
    reinforceTree2->supportTip.tipId = TreeSupportConfigHelper::getTipID();
    reinforceTree2->supportTip.faceId = -1; //加强支撑没有faceindex faceid
    reinforceTree2->supportTip.faceIndex = -1;
    //reinforceTree->supportId = reinforceTree->supportTip.tipId; //单根加强支撑暂时不考虑把末端点加入到 全局的支撑点Map 中
    connectReinforceTree(mesh,treeIn,reinforceTree2,crossBarDataVec);

    reinforceTreeV.push_back(reinforceTree);
    reinforceTreeV.push_back(reinforceTree2);

    return true;
}
//存在单根加强的主支撑与周围支撑有crossbar连接，所以需要避开加强的支撑与 cropssbar连接的周围支撑出现靠太近的现象
bool TreeSupportOneTreeHelper::reinforceSingleTree(MyMesh& mesh,TreeMy* treeIn,TreeMy*& reinforceTree,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVec,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceSingleTreeMaxHorizontalDis = curConfig.configNew.reinforceSingleTreeMaxHorizontalDis;
    float reinforceSingleTreeMaxHorizontalDisInit = reinforceSingleTreeMaxHorizontalDis;
    float supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2;
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDownCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float reinforceSingleTreeHorizontalDisMin = std::max(trunckUpCircleR,trunckDownCircleR)+0.2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    TreeSupportConfigMy::ConnectTipTypeMy connectType = TreeSupportConfigMy::VERTICAL;


    Traits::Point treeInTrunckUpP = treeIn->stickNode->point;
    Traits::Point treeInTrunckUpChildP = treeIn->stickNode->childNodeList[0]->point;
    Traits::Point initLinkDir = treeInTrunckUpP - treeInTrunckUpChildP;
    initLinkDir.normalized();
    Traits::Point downDir(0,0,-1);
    Traits::Point groundP(0,0,0);

    bool isFindSuc = false;
    Traits::Point reinforceTreeStickNodeP;
    for(int k=0;k<3;k++)
    {
        if(k>0)
        {
            reinforceSingleTreeMaxHorizontalDis *= 0.5;
            reinforceSingleTreeMaxHorizontalDis  = std::max(reinforceSingleTreeHorizontalDisMin, reinforceSingleTreeMaxHorizontalDis);
        }
        Traits::Point trunckUpPDown = treeInTrunckUpP + downDir*reinforceSingleTreeMaxHorizontalDisInit; //treeInTrunckUpP位置下降一定距离作为坚强支撑的trunckUp高度位置
        std::vector<Traits::Point> roundPointVec;
        //Math3DHelper::getRoundPointVec(trunckUpPDown,downDir,reinforceSingleTreeMaxHorizontalDis,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort, roundPointVec);
        Math3DHelper::getRoundPointVec(trunckUpPDown,downDir,reinforceSingleTreeMaxHorizontalDis,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum, roundPointVec);
        for(int i=0;i<roundPointVec.size();i++)
        {
            Traits::Point& reinforceTreeStickNodePTemp = roundPointVec[i];
            bool isSomeSegInModel;
            //bool isReinforceTreeLinkHit = collisionCheckHelpler->checkConeCollision(treeInTrunckUpP, supportUpLinkUpCircleR,reinforceTreeStickNodePTemp,trunckUpCircleR,true,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,isSomeSegInModel);
            bool isReinforceTreeLinkHit = collisionCheckHelpler->checkConeCollision(treeInTrunckUpP, supportUpLinkUpCircleR,reinforceTreeStickNodePTemp,trunckUpCircleR,true,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,isSomeSegInModel);
            if(isReinforceTreeLinkHit)
                continue;
            groundP = reinforceTreeStickNodePTemp;
            groundP[2] = 0;
            //bool isReinforceTreeTrunckHit = collisionCheckHelpler->checkConeCollision(reinforceTreeStickNodePTemp, trunckUpCircleR,groundP,trunckDownCircleR,false,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,isSomeSegInModel);
            bool isReinforceTreeTrunckHit = collisionCheckHelpler->checkConeCollision(reinforceTreeStickNodePTemp, trunckUpCircleR,groundP,trunckDownCircleR,false,connectType,antiCollision,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,isSomeSegInModel);
            if(isReinforceTreeTrunckHit)
                continue;
            else
            {
                reinforceTreeStickNodeP = reinforceTreeStickNodePTemp;
                isFindSuc = true;
                break;
            }
        }
        if(!isFindSuc)
            continue;
        else
            break;
    }
    if(!isFindSuc)
        return false;



    OriginalTreeDataMy treeData;
    SupportTip supportTip;
    Traits::Point trunckDownPointTemp(0,0,0);
    //getOriginalTreeDataBeforeLinkCal(supportTip,treeInTrunckUpP,groundP,trunckDownPointTemp,true, false,treeData);

    getOriginalTreeDataAfterLinkCal(supportTip,treeInTrunckUpP,reinforceTreeStickNodeP,groundP,trunckDownPointTemp, true,false,treeData);


    allocationTreeMemory( treeData,reinforceTree,!isPreview);
    reinforceTree->isReinForceSingleTree = true;
    //此处如果需要增加 tree中的一些数据初始化，可以在此补充，比如 supportTip
    reinforceTree->supportTip.attr = REINFORCE_SINGLE_TREE_SUPPORTTIP;
    reinforceTree->supportTip.point = treeInTrunckUpP;
    reinforceTree->supportTip.normnal = reinforceTreeStickNodeP - treeInTrunckUpP;
    reinforceTree->supportTip.normnal.normalized();
    reinforceTree->supportTip.tipId = TreeSupportConfigHelper::getTipID();
    reinforceTree->supportTip.faceId = -1; //加强支撑没有faceindex faceid
    reinforceTree->supportTip.faceIndex = -1;
    //reinforceTree->supportId = reinforceTree->supportTip.tipId; //单根加强支撑暂时不考虑把末端点加入到 全局的支撑点Map 中
    connectReinforceTree(mesh,treeIn,reinforceTree,crossBarDataVec);


    return true;
}
// const 在并发逻辑中很有用，可以防止子函数中对变量修改而引起并发多线程竞争修改同一个变量
int TreeSupportOneTreeHelper::createOneTree(MyMesh& mesh,bool isDecreaseAntiCollision,const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float maxLinkAngleToHorizontal = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm;
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float searchLinkVerticalError = TreeSupportConfigHelper::treeSupportConfig.searchLinkVerticalError;
    //int port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;
    float supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length;
    float supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2;
    float supportDownLinkDownWidth = curConfig.configNew.supportDownLinkDownWidth/2;
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportDownLinkUpCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;

    float stickMaxAngleToVertical = 90- curConfig.configOld.supportParaBar.structure.bar.trunk.maxBranchAngle; //maxBranchAngle 是与水平方向的最小角
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float treeDownBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height ;
    AnycubicSupport::TreeSupportConfig::ConnectTipType tipType = curConfig.configOld.supportParaBar.structure.connect.top.tipType;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    //antiCollision += 0.1;// 支撑生成完后还会做二次碰撞检测，但前后两次检测使用到的圆的分割段可能参数值不大一样，所以用于碰撞检测的线会多少有些不一样，
    //所以可以考虑加大些误差保证后期的二次检测能通过，但这样会影响支撑生成，所以最好也还需要做到前后用于碰撞检测的圆分割段数保持一致。以免二次碰撞检测因为这样的误差导致支撑被过滤,也可以二次检测不通过时挪动支撑
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    float biggerStickWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth,curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth);
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float bottomBaseDownR = curConfig.configOld.supportParaBar.structure.connect.platform.radius/2;
    float bottomBaseSlotAngle = curConfig.configOld.supportParaBar.structure.connect.platform.slotAngle;
    float bottomBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height;
    float bottomBaseUpR = bottomBaseDownR + bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(bottomBaseSlotAngle));
    TreeSupportConfigMy::ConnectTipTypeMy connectType = (tipType==AnycubicSupport::TreeSupportConfig::VERTICAL) ?TreeSupportConfigMy::VERTICAL:TreeSupportConfigMy::PERPENDICULAR;

    isAdaptivePara = false;
    scale = 1.f;


    Traits::Point upLinkDowmP;
    Traits::Point upLinkUpP;
    Traits::Point verticalDownDir(0,0,-1);
    Traits::Point linkDir;

    {//支撑点竖直向下距离模型太近，也就是缝隙中的点，这种点舍弃不需要添加支撑
        Traits::Point segDir(0,0,-1);
        //Traits::Point originalP = supportTip.point + segDir*1e-3 ;
        Traits::Point originalP = supportTip.point + supportTip.normnal*1e-3 ;//不要朝着竖直向下方向，因为支撑点如果落在接近竖直区域上时，刚巧手动支撑，划线支撑，或者等高线支撑会需要展示该支撑，这时会误判为狭缝支撑
        segDir.normalize();
        bool isFront = false;
        Traits::Point intersect_pt;
        size_t intersect_id;
        bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
        if(isHitTemp && !isFront) //originalP发出的竖直向下的射线相交到模型内侧反面的面片
        {
            Traits::Point fn = mesh.calc_face_normal(OpenMesh::FaceHandle(supportTip.faceId)); //不能用 supportTip中的fn，因为可能是针对面片法向作为支撑uplink方向不合理时进行方向调整过的
            float dotValueTemp = Math3DHelper::dotProduct(segDir,fn);
            if( std::abs(dotValueTemp) < 1e-4) //手动支撑时的锚点落在竖直面片上，竖直面片上的一个点向下做射线,
            {

            }
            else
            {
                return CREATEVT_OTHER_FAILERROR;
            }
        }
        else if(isHitTemp) //或者相交的点距离 originalP 太近，所以 originalP 是躲在缝隙中的点
        {
             Traits::Point fn = mesh.calc_face_normal(OpenMesh::FaceHandle(supportTip.faceId));
            Traits::Point fnIntersect = mesh.calc_face_normal(OpenMesh::FaceHandle(int(intersect_id)));

            float dis = Math3DHelper::distance(intersect_pt,supportTip.point);
            if(dis < 1e-1)
            {
                float dotValueTemp = Math3DHelper::dotProduct(segDir,fn);
                if(dotValueTemp > std::cos(Math3DHelper::angleToRadian(80))) //法向与竖直向下方向超出80度的面片，不去做是否为缝隙的判断，此条件下小于80度，认为是缝隙，不去生成支撑
                {
                    return CREATEVT_OTHER_FAILERROR;
                }
            }
        }
    }
    if(tipType == AnycubicSupport::TreeSupportConfig::PERPENDICULAR) //垂直面片的link
    {
        upLinkDowmP = supportTip.point + supportUpLinkLength *supportTip.normnal;//此处当心 _supportUpLinkLength < 1e-2,可能有bug
        // upLinkUpP = supportTip.point + 1e-2*supportTip.normnal; //将顶部衔接控件的上底面轻微抬升，用于做碰撞检测，否则稍微一倾斜上底面就会碰撞到模型，这个抬升高度是可以根据接触位置的直径计算出来的
        upLinkUpP = supportTip.point;
    }
    else //竖直方向的link
    {
        upLinkDowmP = supportTip.point + supportUpLinkLength *verticalDownDir;
        upLinkUpP = supportTip.point ;
    }
    if(upLinkDowmP[2] < 0 || upLinkDowmP[2] < trunckUpCircleR*2) //退化成垂直向下的柱子，关节位置会放置球体，球体半径通常要求等于 trunckUpCircleR
    { // 放置不下 uplink，或者 放置不下 最短的trunck（长度是trunckUpCircleR*2 ）则  退化成短小支撑
        //add code
        //退化成竖直的支撑杆
        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isVertical;
        bool isGround;
        int res = createVerticalTrunck(mesh,isDecreaseAntiCollision,supportTip.attr,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res != CREATEVT_VERTICAL_TRUNK_SUC)
        {
            //暂时注释
            if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }
            if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }


            return res;
        }
        OriginalTreeDataMy treeData;
        getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    //以下是 非退化支撑  的情况
    linkDir = upLinkDowmP - upLinkUpP;
    linkDir = linkDir.normalized();
    //探测uplink 时，link的linkDown位置可能距离下方的模型表面太近，导致后期生成主干trunck时会太短，甚至linkdown 位置刚好就落在下方的模型表面上，所以需要给出linkdown位置距离下方模型表面距离的误差，误差范围内则也认为触碰到模型
    //bool isUpLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
    bool isUpLinkCollision = collisionCheckHelpler->checkUplinkCollisionWithError(upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError,TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal*0.5f); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。

    //以下不是退化的短小支撑，是正常的支撑
    // 前面处理的如果是 竖直方式的uplink 且uplink与模型碰撞，则此处修改为 垂直面片的uplink 方式

    if(isUpLinkCollision && tipType == AnycubicSupport::TreeSupportConfig::VERTICAL) //上接触竖直link与模型发生了碰撞，改换成垂直面片的方式
    {

        upLinkDowmP = supportTip.point + supportUpLinkLength *supportTip.normnal; //upLinkDowmP 相比之前的 upLinkDowmP = supportTip.point + supportUpLinkLength *verticalDownDir; 抬高了
        upLinkUpP = supportTip.point;
        linkDir = upLinkDowmP - upLinkUpP;
        linkDir = linkDir.normalized();
        connectType = TreeSupportConfigMy::PERPENDICULAR;
        // 但此情况下再次做 判读，应该不会成立，因为之前按照 verticlal 方式都不成立，那么uplink 发生倾斜为垂直面片方向就更不会成立
        //此处需要考虑代码优化，简化流程？？？？？？
        /*
        if(upLinkDowmP[2] < 0 || upLinkDowmP[2] < trunckUpCircleR*2) //退化成垂直向下的柱子，关节位置会放置球体，球体半径通常要求等于 trunckUpCircleR
        {
            //add code
            //退化成竖直的支撑杆
            Traits::Point trunckDownPoint;
            Traits::Point bottomPoint;
            bool isVertical;
            bool isGround;
            int res = createVerticalTrunck(mesh,isDecreaseAntiCollision,supportTip.attr,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
            if(res != CREATEVT_VERTICAL_TRUNK_SUC)
            {
                //暂时注释
                if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
                {
                    //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);

                }
                if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
                {
                    std::lock_guard<std::mutex> locker(mutex);
                    //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                    m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);

                }


                return res;
            }
            OriginalTreeDataMy treeData;
            getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
            allocationTreeMemory( treeData,tree,isNeedSave);
            return CREATETREE_SUC;
        }
        */
        //为何垂直面片方向的uplink 的探测可以 不使用cone的底部误差 searchLinkVerticalError？？？
        //isUpLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isUpLinkCollision = collisionCheckHelpler->checkUplinkCollisionWithError(upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,0.f,TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal*0.5f); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。


}

    if(isUpLinkCollision) //上接触link与模型发生了碰撞
    {
        /*
        if(tipType == AnycubicSupport::TreeSupportConfig::VERTICAL)
        {
            //退化成垂直的杆子，从支撑点垂直下落到模型
            Traits::Point trunckDownPoint;
            Traits::Point bottomPoint;
            bool isVertical;
            bool isGround;
            int res = createVerticalTrunck(mesh,isDecreaseAntiCollision,supportTip.attr,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
            if(res != CREATEVT_VERTICAL_TRUNK_SUC) return res;
            OriginalTreeDataMy treeDataOut;
            getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeDataOut);
        }
        else */
        {
            // 旋转 link，探测一个可行的link,这个link的最低点要距离地面一定高度，道理同上
            std::vector<Traits::Point> pointAroundLinkDirVec; //pointAroundVerticalVec 与
            //Traits::Point linkDir = upLinkDowmP - upLinkUpP;
            //linkDir = linkDir.normalized();
            //绕着 linkDir 倾斜45度旋转一周的点作为要探测 的 linkDownTemp
            //Math3DHelper::getRoundPointVec(upLinkDowmP,linkDir, supportUpLinkLength*std::tan(Math3DHelper::angleToRadian(TreeSupportConfigHelper::treeSupportConfig._linkSearchAngle)) , TreeSupportConfigHelper::treeSupportConfig._stickSearchPort ,pointAroundLinkDirVec);
            Math3DHelper::getRoundPointVec(upLinkDowmP,linkDir, supportUpLinkLength*std::tan(Math3DHelper::angleToRadian(TreeSupportConfigHelper::treeSupportConfig._linkSearchAngle)) , TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum ,pointAroundLinkDirVec);
            Traits::Point linkDirTemp;
            for(auto& linkDownTemp:pointAroundLinkDirVec) //
            {
                linkDirTemp = linkDownTemp - upLinkUpP;
                linkDirTemp = linkDirTemp.normalized();
                linkDownTemp = upLinkUpP + supportUpLinkLength*linkDirTemp;
            }
            float linkSearchMinZ = std::numeric_limits<float>::max();
            Traits::Point linkDownSearchRes;
            bool isFindLink = false;
            connectType = TreeSupportConfigMy::ROLATION_PERPENDICULAR_45;
            for(int t=0;t<3;t++) //对uplink 上接触与模型的穿模误差从严格要求到逐步放宽的处理，严格要求能找到则按照严格要求找到的uplink处理
            {
                float scale = 0.3f; //严格要求的uplink 穿模误差比例
                if(t==1)
                    scale = 0.7f;
                if(t==2)
                    scale = 1.f;
                for(auto& upLinkDownTemp:pointAroundLinkDirVec)
                {
                    linkDirTemp = upLinkDownTemp - upLinkUpP;
                    linkDirTemp = linkDirTemp.normalized();
                    float cosValueTemp = Math3DHelper::dotProduct(linkDirTemp,verticalDownDir);
                    if(cosValueTemp < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToHorizontal))) //link朝上的无效支撑,85度用户看起来还是会觉得接近水平
                        continue;
                    /* //test
                std::vector<QVector3D> pointVec;
                pointVec.push_back(QVector3D(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]));
                for(int i=0;i<20;i++)
                {
                    Traits::Point p = upLinkUpP+ 0.2*linkDirTemp;
                    pointVec.emplace_back(p[0],p[1],p[2]);
                }
                MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\checkConeCollision_upLinkUpPDir.obj");
                */

                    // bool isSearchUpLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError);
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isSearchUpLinkCollision = collisionCheckHelpler->checkUplinkCollisionWithError(upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError,TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal*scale);
                    if(!isSearchUpLinkCollision)
                    {

                        // bool isSearchUpLinkCollision2 = checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,port);
                        //  bool isSearchUpLinkCollision3 = checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,port);

                        if(upLinkDownTemp[2] < linkSearchMinZ && upLinkDownTemp[2] > trunckUpCircleR*2) //找到距离 地面高度在  trunckUpCircleR*2之上且 最低位置的 点作为 uplinkDowm  的位置
                        {
                            linkDownSearchRes = upLinkDownTemp;
                            linkSearchMinZ = upLinkDownTemp[2];
                            isFindLink = true;
                        }
                    }
                }
                if(isFindLink)
                    break;

            }
             //完成探测，用户设置的可能是vertiacl link，也可能是 PERPENDICULAR 方式，如果是vertical 方式，则此处的补充处理就是多余的，PERPENDICULAR方式则可以补充处理。
            if(!isFindLink) //没有探测到符合要求的link， 尝试生成竖直支撑
            {
                //退化成垂直支撑杆,此处的支撑杆不是前面的那种 upLinkDowmP[2] < trunckUpCircleR*2 类型，所以是需要的流程
                // add code
                Traits::Point trunckDownPoint;
                Traits::Point bottomPoint;
                bool isVertical;
                bool isGround;
                int res = createVerticalTrunck(mesh,isDecreaseAntiCollision,supportTip.attr,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
                if(res != CREATEVT_VERTICAL_TRUNK_SUC)
                {
                    //暂时注释
                    if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
                    {
                        std::lock_guard<std::mutex> locker(mutex);
                        //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                        m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

                    }
                    if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
                    {
                        std::lock_guard<std::mutex> locker(mutex);
                        //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                        m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                        m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);
                    }


                    return res;//竖直杆的侧边嵌入到了模型内部，这种情况不生成支撑
                }

                OriginalTreeDataMy treeData;
                getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint,isGround, isVertical,treeData);
                allocationTreeMemory( treeData,tree,isNeedSave);
                return CREATETREE_SUC;
            }
            else //找到了 uplink
            {
                upLinkDowmP = linkDownSearchRes;
            }
        }
    }
    //得到了可用的上接触link
    //先判断能否从linkDown 位置直接向下生成trunck,不行的话再生成stick
    //add code
    //biggerTrunckWidth/2+antiCollision 这种检测半径可能会有模型局部从trunckUp 的上部分插入一点点，这一点点刚好又可以绕开trunck的碰撞检测
    //暂时增加 biggerTrunckWidth/2 同时做无碰撞检测距离的检测，防止模型从 trunck 顶部插入一点点，但这个方法不完备，并不能完全杜绝这种情况
    if( !collisionCheckHelpler->checkRayGroupCollision(upLinkDowmP,verticalDownDir,biggerTrunckWidth/2) && !collisionCheckHelpler->checkRayGroupCollision(upLinkDowmP,verticalDownDir,biggerTrunckWidth/2+antiCollision) )
    {
        OriginalTreeDataMy treeData;  //需要考虑把 treedata的构建放入函数中，以便统一管理
        treeData.isGroundTree =true;
        treeData.treeAttr = NORMALTREE;
        treeData.bottomP = {upLinkDowmP[0],upLinkDowmP[1],0};
        treeData.trunckDowmP = {upLinkDowmP[0],upLinkDowmP[1],treeDownBaseHeight};
        treeData.trunckUpP = upLinkDowmP;
        treeData.upLinkDownP = upLinkDowmP;
        treeData.upLinkUpP = upLinkUpP;
        treeData.isHasStick = false;
        treeData.tipNormal = supportTip.normnal;
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    //探测stick
    Traits::Point centerPForStickSearch = upLinkDowmP + Traits::Point(0,0,-1);
    std::vector<Traits::Point> pointAroundVerticalVec; //pointAroundVerticalVec 与
    //Math3DHelper::getRoundPointVec(centerPForStickSearch,Traits::Point(0,0,-1), std::tan(Math3DHelper::angleToRadian(stickMaxAngleToVertical)) , TreeSupportConfigHelper::treeSupportConfig._stickSearchPort ,pointAroundVerticalVec);
    Math3DHelper::getRoundPointVec(centerPForStickSearch,Traits::Point(0,0,-1), std::tan(Math3DHelper::angleToRadian(stickMaxAngleToVertical)) , TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum ,pointAroundVerticalVec);
    float stickMaxLength =  curConfig.configNew._stickMaxHorizontalLength /(std::sin(Math3DHelper::angleToRadian(stickMaxAngleToVertical))); //允许的树枝的最大长度
    //stickMaxLength = 0.f; //界面设置 _stickMaxHorizontalLength 为0 时，可以让stick 消失，直接uplink连接trunck
    int maxStep = std::ceil(stickMaxLength/TreeSupportConfigHelper::treeSupportConfig._stickGrowStepLength);
    Traits::Point searchTrunckStartP;
    Traits::Point searchTrunckEndP;
    float stickLength = std::numeric_limits<float>::max();
    bool isFindTrunck = false;
    static int stickSearchFailCnt = 0;
    // std::vector<QVector3D> linePoint;
    // pointAroundVerticalVec 是 uplinkDown 位置下方1单位 centerPForStickSearch 的周围点，(upLinkDowmP, stickPoint) 构成可能得stick 方向
    for(auto& stickPoint:pointAroundVerticalVec) // (upLinkDowmP, stickPoint) 生成一根用于探测的 stick,探测所有可能的树枝，尝试从中找到树枝最短的落地trunck的情况，若找不到则是落在模型上的支撑
    {
        Traits::Point searchTrunckStartPTemp;
        Traits::Point searchTrunckEndPTemp;
        if(collisionCheckHelpler->checkRayGroupCollision(upLinkDowmP,(stickPoint-upLinkDowmP),biggerStickWidth/2 +antiCollision )) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
        { //用于探测的树枝会交模型，取消
            //  Math3DHelper::getLinePoint(upLinkDowmP,stickPoint,linePoint);
            continue;
        }
        Traits::Point stickDir = stickPoint - upLinkDowmP;
        stickDir = stickDir.normalize();
        int step = 1;
        bool isFindTrunckCur = true;
        while(true) //沿着 stick 方向逐步探测主干
        {
            searchTrunckStartPTemp = upLinkDowmP + stickDir*step*TreeSupportConfigHelper::treeSupportConfig._stickGrowStepLength;
            if(step > maxStep)
            {
                isFindTrunckCur = false;
                break;
            }
            step++;
            //此处的射线检测感觉可以省略，因为 前面已经做了 (upLinkDowmP,(stickPoint-upLinkDowmP)) 的射线检测，和次数的射线是一条射线，且之前的射线起点更原始，之前的不会相交模型此处就更不会？？？？？？
            if( collisionCheckHelpler->checkRayCollision(searchTrunckStartPTemp,(stickPoint-upLinkDowmP)) ) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
            {
                continue;
            }
            else //开始
            {
                if(searchTrunckStartPTemp[2] <treeDownBaseHeight ) //达不到容纳 trunck的高度，走 落地距离太短的支撑 的流程
                {
                    isFindTrunckCur = false;
                    break;
                }
                else
                {
                    searchTrunckEndPTemp = {searchTrunckStartPTemp[0],searchTrunckStartPTemp[1],treeDownBaseHeight};//此处可能trunck高度比底座的还小，需要做特殊考虑
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isTrunckCollision = collisionCheckHelpler->checkConeCollision(searchTrunckStartPTemp, trunckUpCircleR,searchTrunckEndPTemp,trunckDowmCircleR,false,connectType, antiCollision,checkCollPort);
                    if(isTrunckCollision) //继续做延申探测 ，线段的柱体触碰到模型 ，探测的可能trunck 穿模
                    {
                        continue;
                    }
                    else
                    {
                        //再检测此刻的底座是否碰撞模型
                        float bottomBaseColR = std::max(bottomBaseUpR,bottomBaseDownR);  // bottomBaseUpR std::max(biggerTrunckWidth/2,bottomBaseDownR);
                        Traits::Point bottomCenter(searchTrunckEndPTemp[0],searchTrunckEndPTemp[1],0);
                        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                        bool isBottomBaseCollision = collisionCheckHelpler->checkConeCollision(searchTrunckEndPTemp, bottomBaseColR,bottomCenter,bottomBaseColR,false,connectType,antiCollision,checkCollPort);
                        if(isBottomBaseCollision)
                        {
                            continue;
                        }
                        else // 底座也没有穿模则探测成功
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

                                    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\trunckSearchFail";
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
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\stickLengthSearchFail";
        path += QString::number(stickSearchFailCnt)+".obj";
        MeshCommonArg::writePoints( linePoint,path.toStdString());
    }
*/
    //test
    //QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\stickDirSearchFail";
    //path += QString::number(1)+".obj";
    //MeshCommonArg::writePoints( linePoint,path.toStdString());


    if(isFindTrunck)//生成一颗支撑树 ,一些字段的值暂时没有设置
    {
        OriginalTreeDataMy treeData;  //需要考虑把 treedata的构建放入函数中，以便统一管理
        treeData.isGroundTree =true;
        treeData.treeAttr = NORMALTREE;
        treeData.bottomP = {searchTrunckEndP[0],searchTrunckEndP[1],0};
        treeData.trunckDowmP = searchTrunckEndP;
        treeData.trunckUpP = searchTrunckStartP;
        treeData.upLinkDownP = upLinkDowmP;
        treeData.upLinkUpP = supportTip.point;
        treeData.isHasStick = true;
        treeData.tipNormal = supportTip.normnal;
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    else //落在模型上的支撑，或者落地距离太短的支撑
    {
        //从uplink 的下端点位置，垂直下落到模型上。
        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isVertical;
        bool isGround;
        int res = createVerticalTrunck(mesh,isDecreaseAntiCollision,supportTip.attr,false,upLinkDowmP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res != CREATEVT_VERTICAL_TRUNK_SUC)
        {
            //暂时注释
            if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,upLinkDowmP, m_CreateTreeFail_errorCode3_PointVec);
                //Math3DHelper::getLinePoint(upLinkDowmP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }
            if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }

            return res;
        }
        OriginalTreeDataMy treeData;
        getOriginalTreeDataAfterLinkCal(supportTip,upLinkUpP,upLinkDowmP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    return CREATETREE_SUC;
}
int TreeSupportOneTreeHelper::createOneTree_OneLine(MyMesh& mesh,int searchTreeTye,bool isDecreaseAntiCollision,const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave)
{
    Traits::Point upLinkUpP = supportTip.point;
    Traits::Point bottomPoint;
    bool isVertical;
    bool isGround;
    scale = 1.f;
    upLinkScale = 1.f;
    bool resTemp =searchOneLineUplinkDownLink2(mesh,isDecreaseAntiCollision,supportTip,supportTip.attr,true,upLinkUpP,bottomPoint,isGround,isVertical);
    if(resTemp)
    {
        //分配内存，创建tree
        OriginalTreeDataMy treeData;
        getOneLineUplinkDownLink(supportTip,upLinkUpP,bottomPoint, isGround,isVertical,treeData);
        treeData.treeAttr = RETROGRADE;
        allocationTreeMemory( treeData,tree,isNeedSave);
        tree->treeChildAttr = RETROGRADE_LINE;
        return CREATETREE_SUC;
    }
    return CREATEVT_OTHER_FAILERROR;
}
int TreeSupportOneTreeHelper::createSingleTreeStrategy(MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTipIn,TreeMy*& tree,    bool& isAdaptivePara,float& scale,float& upLinkScale,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    //TreeMy* tree;
    //if(i==1) continue;

    TreeEntity supportTreeTri;
    TreeEntityImf supportTreeImf;

    //bool isAdaptivePara = false;
    //float scale = 1.f;
    //float upLinkScale = 1.f;
    bool isDecreaseAntiCollision = false;// 这种create 一旦成功，涉及到向全局map 中添加数据，这种是否涉及抢占资源
    int res;
    SupportTip supportTip(supportTipIn);
    res = createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
    if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
    {
        if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
        {
             isAdaptivePara = false;
             scale = 1.f;
             upLinkScale = 1.f;
             isDecreaseAntiCollision = true;
            {
             res = createOneTree(mesh,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
             }
        }
    }
    if(res == CREATETREE_SUC)
    {
        return res;
    }

    return res;
}
void TreeSupportOneTreeHelper::oneTreeHelperClear()
{
    m_CreateTreeFail_errorCode3_PointVec.clear();
    m_CreateTreeFail_errorCode1_PointVec.clear();
    m_errcodeTipIdVec.clear();
}
int TreeSupportOneTreeHelper::createSingleTreeStrategyUpdate(MyMesh& mesh,GeomTrianglesType type,SupportTip& supportTipIn,TreeMy*& tree,    bool& isAdaptivePara,float& scale,float& upLinkScale,bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    //TreeMy* tree;
    //if (supportTip.tipId == 189180)

    SupportTip supportTip = supportTipIn;
    TreeEntity supportTreeTri;
    TreeEntityImf supportTreeImf;
    //bool isAdaptivePara = false;
    //float scale = 1.f;
    //float upLinkScale = 1.f;
    bool isDecreaseAntiCollision = false;// 这种create 一旦成功，涉及到向全局map 中添加数据，这种是否涉及抢占资源
    int res;
    //#pragma omp critical(noConcurrentArea) //注释会崩溃
    {
        //std::lock_guard<std::mutex> locker(m_supportLibMutex);

    SupportTip supportTipPre = supportTip;
    //res = createOneTreeUpdate(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
    res = createOneTreeUpdateNew(mesh,SEARCH_NORMAL_TREE,false,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);

    if(res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑  LiuMangXing.stl NiuMoWang.stl 发现需要这个策略才能不丢支撑
    {
        if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
        {
             isAdaptivePara = false;
             scale = 1.f;
             upLinkScale = 1.f;
             isDecreaseAntiCollision = true;
            {
             SupportTip supportTipPre = supportTip;
             //res = createOneTreeUpdate(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
             res = createOneTreeUpdateNew(mesh,SEARCH_NORMAL_TREE,false,isDecreaseAntiCollision,supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);

             }
        }
    }
    if(res == CREATEVT_UPLINK_SEARCH_COLLSION || res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK|| res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK ||res==CREATEVT_UPLINK_COLL_ISINSEGMENT)
     {
         isAdaptivePara = false;
         scale = 1.f;
         upLinkScale = 1.f;
         isDecreaseAntiCollision = false;
         if (res == CREATEVT_UPLINK_SEARCH_COLLSION || res == CREATEVT_UPLINK_COLL_ISINSEGMENT)
         {
             SupportTip supportTipPre = supportTip;
             //res = createOneTreeUpdate(mesh,SEATCH_HALFUPLINK_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
             res = createOneTreeUpdateNew(mesh, SEATCH_HALFUPLINK_TREE,false, isDecreaseAntiCollision, supportTipPre, tree, isAdaptivePara, scale, upLinkScale, !isPreview);
             if (res == CREATETREE_SUC) //关闭0.5*uplink
             {
                 //tree->isSmallPillar = true;
                 tree->treeAttr = RETROGRADE;
                 tree->treeChildAttr = RETROGRADE_HALF_UPLINK;
             }
         }
         if (res != CREATETREE_SUC)
         {

             isAdaptivePara = false;
             scale = 1.f;
             upLinkScale = 1.f;
             isDecreaseAntiCollision = false;
             SupportTip supportTipPre = supportTip;
             res = createOneTree_OneLine(mesh,SEARCH_SMALL_PILLAR_TREE,isDecreaseAntiCollision, supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
             if(res == CREATETREE_SUC)
             {
                 tree->treeAttr = RETROGRADE;
                 tree->treeChildAttr = RETROGRADE_LINE;
             }
         }

     }
    }
    // int res = oneTreeHelper.createOneTree_old(mesh,supportTip,tree,isAdaptivePara,scale,upLinkScale);
    if( res != CREATETREE_SUC) //去除避障距离，保证最低点一定有支撑
    {
        if(supportTip.attr == LOWEST_VERT_POINT || supportTip.attr == LOWEST_FACE_POINT || supportTip.attr == LOWEST_LINE_POINT)
        {
             isAdaptivePara = false;
             scale = 1.f;
             upLinkScale = 1.f;
             isDecreaseAntiCollision = true;
            {
                 SupportTip supportTipPre = supportTip;
                 //res = createOneTreeUpdate(mesh,SEARCH_NORMAL_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                 res = createOneTreeUpdateNew(mesh,SEARCH_NORMAL_TREE,false,isDecreaseAntiCollision, supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);

                 if(res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK|| res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK ||res==CREATEVT_UPLINK_COLL_ISINSEGMENT)
                 {
                     isAdaptivePara = false;
                     scale = 1.f;
                     upLinkScale = 1.f;
                     isDecreaseAntiCollision = true;
                     SupportTip supportTipPre = supportTip;
                     //res = createOneTreeUpdate(mesh,SEATCH_HALFUPLINK_TREE,isDecreaseAntiCollision,supportTip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                     res = createOneTreeUpdateNew(mesh,SEATCH_HALFUPLINK_TREE,false,isDecreaseAntiCollision, supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);

                     if(res == CREATETREE_SUC)
                     {
                         //tree->isSmallPillar = true;
                         tree->treeAttr = RETROGRADE;
                         tree->treeChildAttr = RETROGRADE_HALF_UPLINK;
                     }
                     else
                     {
                         isAdaptivePara = false;
                         scale = 1.f;
                         upLinkScale = 1.f;
                         isDecreaseAntiCollision = false;
                         SupportTip supportTipPre = supportTip;
                         res = createOneTree_OneLine(mesh,SEARCH_SMALL_PILLAR_TREE,isDecreaseAntiCollision, supportTipPre,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
                         if(res == CREATETREE_SUC)
                         {
                             tree->treeAttr = RETROGRADE;
                             tree->treeChildAttr = RETROGRADE_LINE;
                         }
                         else//实在不行用最后的 老的支撑方案去做补救
                         {
                             SupportTip supportTipPre = supportTip;
                             res = createSingleTreeStrategy(mesh,type, supportTipPre,tree,isAdaptivePara,scale,upLinkScale,isPreview);
                         }

                     }
                 }
             }
        }
        else
        {
            SupportTip supportTipPre = supportTip;
            res = createSingleTreeStrategy(mesh,type, supportTipPre,tree,isAdaptivePara,scale,upLinkScale,isPreview);
        }
    }
    if(res == CREATETREE_SUC)
    {
        return res;
    }

    return res;
}
int TreeSupportOneTreeHelper::createOneTreeUpdateNew(MyMesh& mesh,int searchTreeTye,bool isDecreaseMinDownLinkEnableLen,bool isDecreaseAntiCollision,const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float treeShrinkScale = curConfig.configNew._treeShrinkScale;
    float maxLinkAngleToHorizontal = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm;
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float searchLinkVerticalError = TreeSupportConfigHelper::treeSupportConfig.searchLinkVerticalError;
    //int port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;
    float supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length;

    float supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2;
    float supportDownLinkDownWidth = curConfig.configNew.supportDownLinkDownWidth/2;
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportDownLinkUpCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;

    float stickMaxAngleToVertical = 90- curConfig.configOld.supportParaBar.structure.bar.trunk.maxBranchAngle; //maxBranchAngle 是与水平方向的最小角
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float treeDownBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height ;

    float stickUpWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth;
    float stickDownWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth;
    float trunckTopWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth;
     float trunckBotWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth;
     float smallPillarEnlargeScale = TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale;
     float enableMinDownLinkLen = 1.5f;
     if(isDecreaseMinDownLinkEnableLen)
         enableMinDownLinkLen = 0.5f;
    if(searchTreeTye==SEARCH_SMALL_PILLAR_TREE)
    {
        supportUpLinkLength = curConfig.configNew._smallPillarWidth;
        supportUpLinkUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportDownLinkDownWidth = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportUpLinkDownCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportDownLinkUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        trunckUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        trunckDowmCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        stickUpWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        stickDownWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        trunckTopWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        trunckBotWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
    }
    else if(searchTreeTye==SEATCH_HALFUPLINK_TREE)
    {
        //treeShrinkScale = 0.7;
        supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length * treeShrinkScale;
        supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2 * treeShrinkScale;
        supportDownLinkDownWidth = curConfig.configNew.supportDownLinkDownWidth/2 * treeShrinkScale;
        supportUpLinkDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2 * treeShrinkScale;
        supportDownLinkUpCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2 * treeShrinkScale;
        trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 * treeShrinkScale;
        trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 * treeShrinkScale;
        stickUpWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth * treeShrinkScale;
        stickDownWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth * treeShrinkScale;
        trunckTopWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth * treeShrinkScale;
        trunckBotWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth * treeShrinkScale;
    }
    AnycubicSupport::TreeSupportConfig::ConnectTipType tipType = curConfig.configOld.supportParaBar.structure.connect.top.tipType;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    //antiCollision += 0.1;// 支撑生成完后还会做二次碰撞检测，但前后两次检测使用到的圆的分割段可能参数值不大一样，所以用于碰撞检测的线会多少有些不一样，
    //所以可以考虑加大些误差保证后期的二次检测能通过，但这样会影响支撑生成，所以最好也还需要做到前后用于碰撞检测的圆分割段数保持一致。以免二次碰撞检测因为这样的误差导致支撑被过滤,也可以二次检测不通过时挪动支撑
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    float biggerStickWidth = std::max(stickUpWidth,stickDownWidth);
    float biggerTrunckWidth = std::max(trunckTopWidth,trunckBotWidth);
    float bottomBaseDownR = curConfig.configOld.supportParaBar.structure.connect.platform.radius/2;
    float bottomBaseSlotAngle = curConfig.configOld.supportParaBar.structure.connect.platform.slotAngle;
    float bottomBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height;
    float bottomBaseUpR = bottomBaseDownR + bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(bottomBaseSlotAngle));
    TreeSupportConfigMy::ConnectTipTypeMy connectType = (tipType==AnycubicSupport::TreeSupportConfig::VERTICAL) ?TreeSupportConfigMy::VERTICAL:TreeSupportConfigMy::PERPENDICULAR;

    isAdaptivePara = false;
    scale = 1.f;
    Traits::Point upLinkDowmPInit;
    Traits::Point upLinkUpP;
    Traits::Point verticalDownDir(0,0,-1);
    Traits::Point linkDir;

    {//支撑点竖直向下距离模型太近，也就是缝隙中的点，这种点舍弃不需要添加支撑
        Traits::Point segDir(0,0,-1);
        //Traits::Point originalP = supportTip.point + segDir*1e-3 ;
        Traits::Point originalP = supportTip.point + supportTip.normnal*1e-3 ;//不要朝着竖直向下方向，因为支撑点如果落在接近竖直区域上时，刚巧手动支撑，划线支撑，或者等高线支撑会需要展示该支撑，这时会误判为狭缝支撑
        segDir.normalize();
        bool isFront = false;
        Traits::Point intersect_pt;
        size_t intersect_id;
        bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
        if(isHitTemp && !isFront) //originalP发出的竖直向下的射线相交到模型内侧反面的面片
        {
            Traits::Point fn = mesh.calc_face_normal(OpenMesh::FaceHandle(supportTip.faceId)); //不能用 supportTip中的fn，因为可能是针对面片法向作为支撑uplink方向不合理时进行方向调整过的
            float dotValueTemp = Math3DHelper::dotProduct(segDir,fn);
            if( std::abs(dotValueTemp) < 1e-4) //手动支撑时的锚点落在竖直面片上，竖直面片上的一个点向下做射线,
            {

            }
            else
            {
                return CREATEVT_OTHER_FAILERROR;
            }
        }
        else if(isHitTemp) //或者相交的点距离 originalP 太近，所以 originalP 是躲在缝隙中的点
        {
            Traits::Point fn = mesh.calc_face_normal(OpenMesh::FaceHandle(supportTip.faceId));
            Traits::Point fnIntersect = mesh.calc_face_normal(OpenMesh::FaceHandle(int(intersect_id)));

            float dis = Math3DHelper::distance(intersect_pt,supportTip.point);
            if(dis < 1e-1)
            {
                float dotValueTemp = Math3DHelper::dotProduct(segDir,fn);
                if(dotValueTemp > std::cos(Math3DHelper::angleToRadian(80))) //法向与竖直向下方向超出80度的面片，不去做是否为缝隙的判断，此条件下小于80度，认为是缝隙，不去生成支撑
                {
                    return CREATEVT_OTHER_FAILERROR;
                }
            }
        }
    }
    if(tipType == AnycubicSupport::TreeSupportConfig::PERPENDICULAR) //垂直面片的link
    {
        upLinkDowmPInit = supportTip.point + supportUpLinkLength *supportTip.normnal;//此处当心 _supportUpLinkLength < 1e-2,可能有bug
        // upLinkUpP = supportTip.point + 1e-2*supportTip.normnal; //将顶部衔接控件的上底面轻微抬升，用于做碰撞检测，否则稍微一倾斜上底面就会碰撞到模型，这个抬升高度是可以根据接触位置的直径计算出来的
        upLinkUpP = supportTip.point;
    }
    else //竖直方向的link
    {
        upLinkDowmPInit = supportTip.point + supportUpLinkLength *verticalDownDir;
        upLinkUpP = supportTip.point ;
    }
    if(upLinkDowmPInit[2] < 0 || upLinkDowmPInit[2] < trunckUpCircleR*2) //退化成垂直向下的柱子，关节位置会放置球体，球体半径通常要求等于 trunckUpCircleR
    { // 放置不下 uplink，或者 放置不下 最短的trunck（长度是trunckUpCircleR*2 ）则  退化成短小支撑
        //add code
        //退化成竖直的支撑杆
        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isVertical;
        bool isGround;
        int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res != CREATEVT_VERTICAL_TRUNK_SUC)
        {
            //第二次探测时，按照小柱子形态探测，这时需要连接成一截的形态
            /*
            if(res == CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT ||res == CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK || res == CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)//二次探测时失败后转为一截小柱子探测
                {
                    scale = 1.f;
                    upLinkScale = 1.f;
                    bool resTemp =searchOneLineUplinkDownLink2(mesh,isDecreaseAntiCollision,supportTip,supportTip.attr,true,upLinkUpP,bottomPoint,isGround,isVertical);
                    if(resTemp)
                    {
                        //分配内存，创建tree
                        OriginalTreeDataMy treeData;
                        getOneLineUplinkDownLink(supportTip,upLinkUpP,bottomPoint, isGround,isVertical,treeData);
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            treeData.treeAttr = RETROGRADE;
                        }
                        allocationTreeMemory( treeData,tree,isNeedSave);
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            tree->treeChildAttr = RETROGRADE_LINE;
                        }
                        return CREATETREE_SUC;
                    }
                }

            }
            */

            //暂时注释
            if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }
            if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }


            return res;
        }
        OriginalTreeDataMy treeData;
        getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
        float downlinkLen = Math3DHelper::distance(treeData.trunckDowmP,treeData.bottomP);
        if(downlinkLen < enableMinDownLinkLen) //禁止生成downlink太短的正常支撑， 过去会存在uplinnk 正常倾斜生成，trunck与downlink太短，或者干脆竖直支撑整个从uplinkUp位置生成但最终整个支撑太短的现象，这类现象统一用iplink*0.5 或者一截支撑去探测。
            return CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT;
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    //探测uplink
    std::vector<Traits::Point> noTrunckCheckLowestUplinkDownV;
    std::vector<Traits::Point> allNoTrunckCheckLowestUplinkDownV;
    Traits::Point upLinkDowmPSearch; //searchUplink 执行完可能返回的 upLinkDowmPSearch 为无效值，没有初始化的值，可能因此带来异常，使用时要注意这个问题
    int  searchUplinkRes = searchUplink(mesh,tipType,supportUpLinkUpCircleR ,supportUpLinkDownCircleR,biggerTrunckWidth/2,supportTip,supportUpLinkLength,upLinkDowmPSearch,noTrunckCheckLowestUplinkDownV,allNoTrunckCheckLowestUplinkDownV);
    if(searchUplinkRes ==2 ) //探测失败，退出后续用一截支撑生成
    {
        return CREATEVT_UPLINK_SEARCH_COLLSION;
    }
    if(searchUplinkRes==0)
    {

    }
    else if(searchUplinkRes==1)
    {

    }
    // searchUplinkRes==0, 探测成功
    //得到了可用的上接触link
    //先判断能否从linkDown 位置直接向下生成trunck,不行的话再生成stick
    //add code
    //biggerTrunckWidth/2+antiCollision 这种检测半径可能会有模型局部从trunckUp 的上部分插入一点点，这一点点刚好又可以绕开trunck的碰撞检测
    //暂时增加 biggerTrunckWidth/2 同时做无碰撞检测距离的检测，防止模型从 trunck 顶部插入一点点，但这个方法不完备，并不能完全杜绝这种情况
    if ( searchUplinkRes == 0)//探测得到一个最佳的 upLinkDowmPSearch  
    {
        if (!collisionCheckHelpler->checkRayGroupCollision(upLinkDowmPSearch, verticalDownDir, biggerTrunckWidth / 2) && !collisionCheckHelpler->checkRayGroupCollision(upLinkDowmPSearch, verticalDownDir, biggerTrunckWidth / 2 + antiCollision))
        {
            if (isBadNumber(upLinkDowmPSearch[0]))
                tipType = tipType;
            if (isBadNumber(upLinkDowmPSearch[1]))
                tipType = tipType;
            if (isBadNumber(upLinkDowmPSearch[2]))
                tipType = tipType;

            OriginalTreeDataMy treeData;  //需要考虑把 treedata的构建放入函数中，以便统一管理  
            treeData.isGroundTree = true;
            treeData.treeAttr = NORMALTREE;
            treeData.bottomP = { upLinkDowmPSearch[0],upLinkDowmPSearch[1],0 };
            treeData.trunckDowmP = { upLinkDowmPSearch[0],upLinkDowmPSearch[1],treeDownBaseHeight };
            treeData.trunckUpP = upLinkDowmPSearch;
            treeData.upLinkDownP = upLinkDowmPSearch;
            treeData.upLinkUpP = upLinkUpP;
            treeData.isHasStick = false;
            treeData.tipNormal = supportTip.normnal;
            allocationTreeMemory(treeData, tree, isNeedSave);
            return CREATETREE_SUC;
        }
    }
    else if (searchUplinkRes == 1) //探测得到多个可能的 upLinkDowmPSearch
    {
        for (int m = 0; m < noTrunckCheckLowestUplinkDownV.size(); m++)
        {
            upLinkDowmPSearch = noTrunckCheckLowestUplinkDownV[m];
            //if (!collisionCheckHelpler->checkRayGroupCollision(upLinkDowmPSearch, verticalDownDir, biggerTrunckWidth / 2) && !collisionCheckHelpler->checkRayGroupCollision(upLinkDowmPSearch, verticalDownDir, biggerTrunckWidth / 2 + antiCollision))
            if (!collisionCheckHelpler->checkRayGroupCollisionWithCrossLine(upLinkDowmPSearch, verticalDownDir, biggerTrunckWidth / 2) && !collisionCheckHelpler->checkRayGroupCollisionWithCrossLine(upLinkDowmPSearch, verticalDownDir, biggerTrunckWidth / 2 + antiCollision))
            {
                OriginalTreeDataMy treeData;  //需要考虑把 treedata的构建放入函数中，以便统一管理
                treeData.isGroundTree = true;
                treeData.treeAttr = NORMALTREE;
                treeData.bottomP = { upLinkDowmPSearch[0],upLinkDowmPSearch[1],0 };
                treeData.trunckDowmP = { upLinkDowmPSearch[0],upLinkDowmPSearch[1],treeDownBaseHeight };
                treeData.trunckUpP = upLinkDowmPSearch;
                treeData.upLinkDownP = upLinkDowmPSearch;
                treeData.upLinkUpP = upLinkUpP;
                treeData.isHasStick = false;
                treeData.tipNormal = supportTip.normnal;
                allocationTreeMemory(treeData, tree, isNeedSave);
                return CREATETREE_SUC;
            }
        }
    }
   
    //优先探测落地支撑
    //for(int m=0;m<noTrunckCheckLowestUplinkDownV.size();m++) // noTrunckCheckLowestUplinkDownV 已经包含了所有探测到的uplink 方向，包括探测时挂的短小trunck不穿模情况下的uplink
    for(int m=0;m<noTrunckCheckLowestUplinkDownV.size();m++)
    {
        Traits::Point upLinkDowmP = noTrunckCheckLowestUplinkDownV[m];
    //for(int m=0;m<allNoTrunckCheckLowestUplinkDownV.size();m++)
    //{
      //  Traits::Point upLinkDowmP = allNoTrunckCheckLowestUplinkDownV[m];

        //探测stick
        Traits::Point centerPForStickSearch = upLinkDowmP + Traits::Point(0,0,-1);
        std::vector<Traits::Point> pointAroundVerticalVec; //pointAroundVerticalVec 与
        //Math3DHelper::getRoundPointVec(centerPForStickSearch,Traits::Point(0,0,-1), std::tan(Math3DHelper::angleToRadian(stickMaxAngleToVertical)) , TreeSupportConfigHelper::treeSupportConfig._stickSearchPort ,pointAroundVerticalVec);
        Math3DHelper::getRoundPointVec(centerPForStickSearch,Traits::Point(0,0,-1), std::tan(Math3DHelper::angleToRadian(stickMaxAngleToVertical)) , TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum ,pointAroundVerticalVec);
        float stickMaxLength =  curConfig.configNew._stickMaxHorizontalLength /(std::sin(Math3DHelper::angleToRadian(stickMaxAngleToVertical))); //允许的树枝的最大长度
        int maxStep = std::ceil(stickMaxLength/TreeSupportConfigHelper::treeSupportConfig._stickGrowStepLength);
        Traits::Point searchTrunckStartP;
        Traits::Point searchTrunckEndP;
        float stickLength = std::numeric_limits<float>::max();
        bool isFindTrunck = false;
        static int stickSearchFailCnt = 0;
        // std::vector<QVector3D> linePoint;
        // pointAroundVerticalVec 是 uplinkDown 位置下方1单位 centerPForStickSearch 的周围点，(upLinkDowmP, stickPoint) 构成可能得stick 方向
        for(auto& stickPoint:pointAroundVerticalVec) // (upLinkDowmP, stickPoint) 生成一根用于探测的 stick,探测所有可能的树枝，尝试从中找到树枝最短的落地trunck的情况，若找不到则是落在模型上的支撑
        {
            Traits::Point searchTrunckStartPTemp;
            Traits::Point searchTrunckEndPTemp;
            if(collisionCheckHelpler->checkRayGroupCollision(upLinkDowmP,(stickPoint-upLinkDowmP),biggerStickWidth/2 +antiCollision)) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
            { //用于探测的树枝会交模型，取消
                //  Math3DHelper::getLinePoint(upLinkDowmP,stickPoint,linePoint);
                continue;
            }
            Traits::Point stickDir = stickPoint - upLinkDowmP;
            stickDir = stickDir.normalize();
            int step = 1;
            bool isFindTrunckCur = true;
            while(true) //沿着 stick 方向逐步探测主干
            {
                searchTrunckStartPTemp = upLinkDowmP + stickDir*step*TreeSupportConfigHelper::treeSupportConfig._stickGrowStepLength;
                if(step > maxStep)
                {
                    isFindTrunckCur = false;
                    break;
                }
                step++;
                //此处的射线检测感觉可以省略，因为 前面已经做了 (upLinkDowmP,(stickPoint-upLinkDowmP)) 的射线检测，和次数的射线是一条射线，且之前的射线起点更原始，之前的不会相交模型此处就更不会？？？？？？
                if( collisionCheckHelpler->checkRayCollision(searchTrunckStartPTemp,(stickPoint-upLinkDowmP)) ) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
                {
                    continue;
                }
                else //开始
                {
                    if(searchTrunckStartPTemp[2] <treeDownBaseHeight ) //达不到容纳 trunck的高度，走 落地距离太短的支撑 的流程
                    {
                        isFindTrunckCur = false;
                        break;
                    }
                    else
                    {
                        searchTrunckEndPTemp = {searchTrunckStartPTemp[0],searchTrunckStartPTemp[1],treeDownBaseHeight};//此处可能trunck高度比底座的还小，需要做特殊考虑
                        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                        bool isTrunckCollision = collisionCheckHelpler->checkConeCollision(searchTrunckStartPTemp, trunckUpCircleR,searchTrunckEndPTemp,trunckDowmCircleR,false,connectType, antiCollision,checkCollPort);
                        bool isTrunckCollisionWithNoError = collisionCheckHelpler->checkConeCollision(searchTrunckStartPTemp, trunckUpCircleR,searchTrunckEndPTemp,trunckDowmCircleR,false,connectType, 1e-4,checkCollPort);
                        if(isTrunckCollision || isTrunckCollisionWithNoError) //继续做延申探测 ，线段的柱体触碰到模型 ，探测的可能trunck 穿模
                        { //isTrunckCollisionWithNoError 三头龙模型isTrunckCollision 不穿模，但后续二次穿模检测时出现穿模，且穿模的类型是无误差情况下的检查穿模，这个穿模检测需要优化，先做初步穿模检测，如果没穿模就进行更细的划分加测，多层细化，让射线逐层递进细化检测。
                            continue;
                        }
                        else
                        {
                            //再检测此刻的底座是否碰撞模型
                            float bottomBaseColR = std::max(bottomBaseUpR,bottomBaseDownR);  // bottomBaseUpR std::max(biggerTrunckWidth/2,bottomBaseDownR);
                            Traits::Point bottomCenter(searchTrunckEndPTemp[0],searchTrunckEndPTemp[1],0);
                            checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                            bool isBottomBaseCollision = collisionCheckHelpler->checkConeCollision(searchTrunckEndPTemp, bottomBaseColR,bottomCenter,bottomBaseColR,false,connectType,antiCollision,checkCollPort);
                            if(isBottomBaseCollision)
                            {
                                continue;
                            }
                            else // 底座也没有穿模则探测成功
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

                                        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\trunckSearchFail";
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
                if(stickLenTemp < stickLength) //找到树枝长度最小的情况,继续外层循环遍历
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
            QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\stickLengthSearchFail";
            path += QString::number(stickSearchFailCnt)+".obj";
            MeshCommonArg::writePoints( linePoint,path.toStdString());
        }
    */
        //test
        //QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\stickDirSearchFail";
        //path += QString::number(1)+".obj";
        //MeshCommonArg::writePoints( linePoint,path.toStdString());


        if(isFindTrunck)//生成一颗支撑树 ,一些字段的值暂时没有设置
        {
            OriginalTreeDataMy treeData;  //需要考虑把 treedata的构建放入函数中，以便统一管理
            treeData.isGroundTree =true;
            treeData.treeAttr = NORMALTREE;
            treeData.bottomP = {searchTrunckEndP[0],searchTrunckEndP[1],0};
            treeData.trunckDowmP = searchTrunckEndP;
            treeData.trunckUpP = searchTrunckStartP;
            treeData.upLinkDownP = upLinkDowmP;
            treeData.upLinkUpP = supportTip.point;
            treeData.isHasStick = true;
            treeData.tipNormal = supportTip.normnal;
            allocationTreeMemory( treeData,tree,isNeedSave);
            return CREATETREE_SUC;
        }
    }

    //此处没必要把 searchUplinkRes==1 的情况考虑进来，因为这种状态已经说明没有探测到悬挂的短小trunck不穿模的uplink，所以落模型的支撑一定会有trunck 穿模
    if(searchUplinkRes==0 )//落在模型上的支撑，          或者落地距离太短的支撑???
    {
        //从uplink 的下端点位置，垂直下落到模型上。
        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isVertical;
        bool isGround;
        int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,false,upLinkDowmPSearch, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res != CREATEVT_VERTICAL_TRUNK_SUC)
        {
            /*
            if(res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT ||res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                {
                    bool resTemp =searchOneLineUplinkDownLink2(mesh,isDecreaseAntiCollision,supportTip,supportTip.attr,true,upLinkUpP,bottomPoint,isGround,isVertical);
                    if(resTemp)
                    {
                        //分配内存，创建tree
                        OriginalTreeDataMy treeData;
                        getOneLineUplinkDownLink(supportTip,upLinkUpP,bottomPoint, isGround,isVertical,treeData); //isGround,isVertical 这两个变量没用到，需要考虑下
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            treeData.treeAttr = RETROGRADE;
                        }
                        allocationTreeMemory( treeData,tree,isNeedSave);
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            tree->treeChildAttr = RETROGRADE_LINE;
                        }
                        return CREATETREE_SUC;
                    }
                }
            }
            */
            //暂时注释
            if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,upLinkDowmPSearch, m_CreateTreeFail_errorCode3_PointVec);
                //Math3DHelper::getLinePoint(upLinkDowmPSearch,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }
            if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }

            return res;
        }
        OriginalTreeDataMy treeData;
        getOriginalTreeDataAfterLinkCal(supportTip,upLinkUpP,upLinkDowmPSearch,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
        float downlinkLen = Math3DHelper::distance(treeData.trunckDowmP,treeData.bottomP);
        if(downlinkLen < enableMinDownLinkLen) //禁止生成downlink太短的正常支撑，
            return CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT;
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
     /*
    else if(searchUplinkRes==1) //只在一截小柱子探测失败后，放开minDownlinkLen 缩小时的二次探测时才放开该流程进行支撑生成优化， chiguotianwang 模型手指位置打印失败，手指最低点对应的加强点支撑生成失败，放开此段代码可以成功生成
    {
        bool isDownLinkShort = false;
        for(int m=0;m<noTrunckCheckLowestUplinkDownV.size();m++)
        {
            Traits::Point upLinkDowmP = noTrunckCheckLowestUplinkDownV[m];
            //从uplink 的下端点位置，垂直下落到模型上。
            Traits::Point trunckDownPoint;
            Traits::Point bottomPoint;
            bool isVertical;
            bool isGround;
            int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,false,upLinkDowmP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
            if(res != CREATEVT_VERTICAL_TRUNK_SUC)
            {

                if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
                {
                    std::lock_guard<std::mutex> locker(mutex);
                    //Math3DHelper::getLinePoint(upLinkUpP,upLinkDowmP, m_CreateTreeFail_errorCode3_PointVec);
                    //Math3DHelper::getLinePoint(upLinkDowmP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                    m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

                }
                if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
                {
                    std::lock_guard<std::mutex> locker(mutex);
                    //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                    m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                    m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

                }

                return res;
            }
            OriginalTreeDataMy treeData;
            getOriginalTreeDataAfterLinkCal(supportTip,upLinkUpP,upLinkDowmP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
            float downlinkLen = Math3DHelper::distance(treeData.trunckDowmP,treeData.bottomP);
            if(downlinkLen < enableMinDownLinkLen) //禁止生成downlink太短的正常支撑，
            {
                isDownLinkShort = true;
                continue;
            }
            else
            {
                allocationTreeMemory( treeData,tree,isNeedSave);
                return CREATETREE_SUC;
            }
        }
        if(isDownLinkShort)
        {
            return CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT;
        }
    }
    */
    else
    {
        return CREATEVT_UPLINK_SEARCH_COLLSION;
    }
    return CREATETREE_SUC; //不会走到此处

}
//uplink 的探测如果能用射线探测地形，再从探测到的地形中计算得到uplink 的位置，这样是最高效的。目前这个效率不是最好的，甚至有些慢。
int TreeSupportOneTreeHelper::searchUplink(MyMesh& mesh,AnycubicSupport::TreeSupportConfig::ConnectTipType tipType,float supportUpLinkUpCircleR ,float supportUpLinkDownCircleR, float trunckMaxCircleR,const SupportTip& supportTip,float supportUpLinkLength,Traits::Point& upLinkDowmPRes,std::vector<Traits::Point>& noTrunckCheckLowestUplinkDownVOut,std::vector<Traits::Point>& allNoTrunckCheckLowestUplinkDownVOut)
{

    /*
                    if(!isSearchUpLinkCollision)
                    {

                        if(upLinkDownTemp[2] < linkSearchMinZ && upLinkDownTemp[2] > trunckUpCircleR*2)
                        {
                            linkDownSearchRes = upLinkDownTemp;
                            linkSearchMinZ = upLinkDownTemp[2];
                            isFindLink = true;
                        }
                    }
     */
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort;
    Traits::Point upLinkDowmP;
    Traits::Point upLinkUpP;
    Traits::Point verticalDownDir(0,0,-1);

    bool isPrint = false;
    Traits::Point testP1(6.08285, -6.684, 83.4959 );// 6.08285 -6.684 83.4959
    if(Math3DHelper::distance(supportTip.point,testP1) < 0.01)
    {
        testP1 = testP1;
        isPrint = true;
    }

    if(tipType == AnycubicSupport::TreeSupportConfig::PERPENDICULAR) //垂直面片的link
    {
        upLinkDowmP = supportTip.point + supportUpLinkLength *supportTip.normnal;//此处当心 _supportUpLinkLength < 1e-2,可能有bug
        // upLinkUpP = supportTip.point + 1e-2*supportTip.normnal; //将顶部衔接控件的上底面轻微抬升，用于做碰撞检测，否则稍微一倾斜上底面就会碰撞到模型，这个抬升高度是可以根据接触位置的直径计算出来的
        upLinkUpP = supportTip.point;
    }
    else //竖直方向的link
    {
        upLinkDowmP = supportTip.point + supportUpLinkLength *verticalDownDir;
        upLinkUpP = supportTip.point ;
    }
    int maxAngle = 70; //
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    std::vector<std::pair<Traits::Point,int>> tipVec;
    bool isFront;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;

    bool isFindUpLinkWithTrunckCheck = false;
    std::vector<QVector3D> trunckInserctPV;
    //std::vector<Traits::Point> noTrunckCheckLowestUplinkDownV;
    QVector3D intersectQPPre(-100000,-10000,-10000);
    {
        float  linkSearchMinZ = std::numeric_limits<float>::max();
        Traits::Point dirSearchDowmP = upLinkDowmP;
        Traits::Point dirTemp = verticalDownDir;
       if(tipType == AnycubicSupport::TreeSupportConfig::PERPENDICULAR)
       {
            dirSearchDowmP = upLinkDowmP;
            dirTemp = supportTip.normnal;
       }
       else
       {
           dirSearchDowmP = upLinkDowmP;
           dirTemp = verticalDownDir;
       }
        tipVec.clear();
        //int angle = 45; //探测射线与竖直方向的夹角，从45度逐渐缩小探测圆周的半径
         //while(angle >=0)

        int angle = 0;
        while(angle <=maxAngle) //以 dirTemp 为中轴，逐步向四周展开，每展开一次角度，就做一次四周的扫描探测

        {

            float aroundR = std::tan(Math3DHelper::angleToRadian(angle));
            roundLineVec.clear();
            //Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            //angle 45度开始收缩， roundLineVec 是 dirSearchDowmP 水平方向周围的点，与 upLinkUpP连接构成探测方向
           // Math3DHelper::getRoundLine(upLinkUpP,0,dirSearchDowmP,aroundR,dirTemp,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            Math3DHelper::getRoundLine(upLinkUpP, 0, dirSearchDowmP, aroundR, dirTemp, 60, roundLineVec);
            Traits::Point findUplinkDownPos;
            std::vector<Traits::Point> findUplinkDownPosVec;
            bool isfindUplinkDownPos = false;
            for (auto& seg : roundLineVec) {
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                Traits::Point segDir = seg.second - seg.first;
                segDir.normalize();
                float dotValueTemp = Math3DHelper::dotProduct(verticalDownDir,segDir);
                if(dotValueTemp < std::cos(Math3DHelper::angleToRadian(80)))
                    continue;
                if(seg.second[2] < trunckMaxCircleR*2)//uplink 末端太接近平台也舍弃
                    continue;

                isFront = false;
                Traits::Point originalP = seg.first + segDir*0.001f;
                isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
                bool uplinkAxisCollision = true;
                if(isHitTemp)
                {
                    float interesectDis = Math3DHelper::distance(originalP,intersect_pt);
                    if(interesectDis > supportUpLinkLength) //uplink 的延伸线撞击到模型，但本身长度并没有撞击到模型
                        uplinkAxisCollision = false;
                }
                else
                {
                    uplinkAxisCollision = false;
                }
                if(!uplinkAxisCollision)
                {
                    float disIntoModelError = 0.3f; //bitshop 模型腰部会出现0.3f误差范围内看着像穿模的支撑，设置成0.2f后这种uplink穿模支撑又消失出现丢失支撑现象，但0.3f的误差看着可以认为是少量能容许的穿模，后期看产品和测试如何评估？？
                    float midPartLen = 0.5f;
                    bool uplinkCollision = collisionCheckHelpler->checkLinkCollisionWithError(seg.first, supportUpLinkUpCircleR,seg.second,supportUpLinkDownCircleR,checkCollPort,disIntoModelError,midPartLen,antiCollision,isPrint);
                    if(!uplinkCollision)
                    {
                       // isFindUpLinkWithTrunckCheck = true;
                       // upLinkDowmPRes = seg.second;
                       // break;
                        ///////////////////
                        if(seg.second[2] < linkSearchMinZ ) //一边寻找带短小竖直trunck不穿模的uplink，一边记录不带这种trunck的合法的uplinkDown位置，这个位置至少可以尝试用来生成落地支撑，不一定非得用于落模型支撑，当然优先使用带trunck探测的uplinkDowm位置
                        {
                            findUplinkDownPos = seg.second;
                            isfindUplinkDownPos = true; //只要找到一个 不穿模的uplink 后续就进行保存，导出函数外，虽然挂接的2.f长度的trunck可能穿模，但也需要导出，因为可能会生成带stick的落地支撑
                            linkSearchMinZ = seg.second[2];
                        }
                        //findUplinkDownPosVec.push_back(seg.second); //暂时不去存储所有探测的uplink 方向，只在测试uplink探测失败时放开测试使用

                        int port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                        bool isSomeSegInModel = false;
                        Traits::Point minTrunckDowmPoint(seg.second[0],seg.second[1],seg.second[2]-2.f);//预留2.f，这个数值是根据关节球体半径可以计算得到，放置两个关节球体
                        /*
                        bool isBestPreInserctPInTrunck = false;
                        if(intersectQPPre[2] >= minTrunckDowmPoint[2] && intersectQPPre[2] <= seg.second[2])
                        {
                            float disTemp = Math3DHelper::distanceInXY(intersectQPPre,QVector3D( seg.first[0], seg.first[1], seg.first[2]));
                            if(disTemp < trunckMaxCircleR)
                            {
                                isBestPreInserctPInTrunck = true;
                                break;
                            }
                        }
                        if(isBestPreInserctPInTrunck)
                            continue;
                            */

                        bool isPreInserctPInTrunck = false;
                        for(auto& pTemp:trunckInserctPV) //优化trunck碰撞检测用的，同理可以让uplink的碰撞检测也参照改方法，可以减少碰撞检测次数
                        { //过去探测uplink时，末端挂接的 2.f高度的trunck与模型的其中一个交点存入在 trunckInserctPV 中，现在用 trunckInserctPV记录的交点判断这交点有没有存在落在 当前uplink探测挂接的短小trunck内部
                            if(pTemp[2] >= minTrunckDowmPoint[2] && pTemp[2] <= seg.second[2])
                            {
                                float disTemp = Math3DHelper::distanceInXY(pTemp,QVector3D( seg.first[0], seg.first[1], seg.first[2]));
                                if(disTemp < trunckMaxCircleR) //高度上落在当前挂接的trunck高度范围内，水平距离也落在trunck的半径范围内
                                {
                                    isPreInserctPInTrunck = true;
                                    break;
                                }
                            }

                        }
                        if(isPreInserctPInTrunck) //当次uplink 探测取消，进入下一次探测
                            continue;

                        QVector3D intersectQP;
                        bool isTrunckCollision = collisionCheckHelpler->checkConeCollision(seg.second,trunckMaxCircleR,minTrunckDowmPoint,trunckMaxCircleR,false, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel,intersectQP);
                        if(!isTrunckCollision)
                        {
                            isFindUpLinkWithTrunckCheck = true;
                            upLinkDowmPRes = seg.second;
                            break;
                        }
                        else
                        {
                            intersectQPPre = intersectQP;
                            trunckInserctPV.push_back(intersectQP); //把trunck 撞击到模型上的交点记录，让后续的遍历寻找的trunck 可以直接判断该点是否落在下一次的trunck内。
                        }

                    }
                }
            }
            if(isfindUplinkDownPos) //不论探测uplink携带的 短小trunck 有没有穿模，都会记录到 noTrunckCheckLowestUplinkDownVOut 中，如果 找到了 短小 trunck不穿模的Uplink,那么会返回 return 0;
            {
                noTrunckCheckLowestUplinkDownVOut.push_back(findUplinkDownPos);
                std::copy(findUplinkDownPosVec.begin(),findUplinkDownPosVec.end(),std::back_inserter(allNoTrunckCheckLowestUplinkDownVOut));
            }
            if(isFindUpLinkWithTrunckCheck)
            {
                break;
            }
            //angle++;
            angle += 10;
        }
    }
    if(!isFindUpLinkWithTrunckCheck && tipType == AnycubicSupport::TreeSupportConfig::PERPENDICULAR)
    {
        Traits::Point dirSearchDowmP = upLinkDowmP;
        Traits::Point dirTemp = verticalDownDir;
        upLinkDowmP = supportTip.point + supportUpLinkLength *verticalDownDir;
        dirSearchDowmP = upLinkDowmP;
        dirTemp = verticalDownDir;
        tipVec.clear();
        //int angle = 45; //探测射线与竖直方向的夹角，从45度逐渐缩小探测圆周的半径
         //while(angle >=0)
        float  linkSearchMinZ = std::numeric_limits<float>::max();

        int angle = 70;
        while(angle >= 0) // 以 verticalDownDir 为中轴，以最大展开角度70 度，逐步内缩角度，每内缩一次角度就向四周展开探测一轮
        {
            Traits::Point findUplinkDownPos;
            std::vector<Traits::Point> findUplinkDownPosVec;
            bool isfindUplinkDownPos = false;
            float aroundR = std::tan(Math3DHelper::angleToRadian(angle));
            roundLineVec.clear();
            //Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            //angle 45度开始收缩， roundLineVec 是 dirSearchDowmP 水平方向周围的点，与 upLinkUpP连接构成探测方向
           // Math3DHelper::getRoundLine(upLinkUpP,0,dirSearchDowmP,aroundR,dirTemp,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            Math3DHelper::getRoundLine(upLinkUpP, 0, dirSearchDowmP, aroundR, dirTemp, 60, roundLineVec);
            for (auto& seg : roundLineVec) {
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                Traits::Point segDir = seg.second - seg.first;
                segDir.normalize();
                float dotValueTemp = Math3DHelper::dotProduct(verticalDownDir,segDir);
                if(dotValueTemp < std::cos(Math3DHelper::angleToRadian(80)))
                    continue;
                if(seg.second[2] < trunckMaxCircleR*2)
                    continue;
                isFront = false;
                Traits::Point originalP = seg.first + segDir*0.001f;
                isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
                bool uplinkAxisCollision = true;
                if(isHitTemp)
                {
                    float interesectDis = Math3DHelper::distance(originalP,intersect_pt);
                    if(interesectDis > supportUpLinkLength)
                        uplinkAxisCollision = false;
                }
                else
                {
                    uplinkAxisCollision = false;
                }
                if(!uplinkAxisCollision)
                {
                    float disIntoModelError = 0.3f;
                    float midPartLen = 0.5f;
                    bool uplinkCollision = collisionCheckHelpler->checkLinkCollisionWithError(seg.first, supportUpLinkUpCircleR,seg.second,supportUpLinkDownCircleR,checkCollPort,disIntoModelError,midPartLen,antiCollision);
                    if(!uplinkCollision)
                    {
                        //isFindUpLinkWithTrunckCheck = true;
                        //upLinkDowmPRes = seg.second;
                        //break;
                        ////////////////

                        if(seg.second[2] < linkSearchMinZ ) //一边寻找带短小竖直trunck不穿模的uplink，一边记录不带这种trunck的合法的uplinkDown位置，这个位置至少可以尝试用来生成落地支撑，不一定非得用于落模型支撑，当然优先使用带trunck探测的uplinkDowm位置
                        {
                            findUplinkDownPos = seg.second;
                            isfindUplinkDownPos = true;
                            linkSearchMinZ = seg.second[2];
                        }
                        //findUplinkDownPosVec.push_back(seg.second);
                        int port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                        bool isSomeSegInModel = false;
                        Traits::Point minTrunckDowmPoint(seg.second[0],seg.second[1],seg.second[2]-2.f);//预留2.f，这个数值是根据关节球体半径可以计算得到，放置两个关节球体
                        /*
                        bool isBestPreInserctPInTrunck = false;
                        if(intersectQPPre[2] >= minTrunckDowmPoint[2] && intersectQPPre[2] <= seg.second[2])
                        {
                            float disTemp = Math3DHelper::distanceInXY(intersectQPPre,QVector3D( seg.first[0], seg.first[1], seg.first[2]));
                            if(disTemp < trunckMaxCircleR)
                            {
                                isBestPreInserctPInTrunck = true;
                                break;
                            }
                        }
                        if(isBestPreInserctPInTrunck)
                            continue;
                            */

                        bool isPreInserctPInTrunck = false;
                        for(auto& pTemp:trunckInserctPV) //优化trunck碰撞检测用的，同理可以让uplink的碰撞检测也参照改方法，可以减少碰撞检测次数
                        {//过去探测uplink时，末端挂接的 2.f高度的trunck与模型的其中一个交点存入在 trunckInserctPV 中，现在用 trunckInserctPV记录的交点判断这交点有没有存在落在 当前uplink探测挂接的短小trunck内部
                            if(pTemp[2] >= minTrunckDowmPoint[2] && pTemp[2] <= seg.second[2])
                            {
                                float disTemp = Math3DHelper::distanceInXY(pTemp,QVector3D( seg.first[0], seg.first[1], seg.first[2]));
                                if(disTemp < trunckMaxCircleR)
                                {
                                    isPreInserctPInTrunck = true;
                                    break;
                                }
                            }

                        }
                        if(isPreInserctPInTrunck)
                            continue;

                        QVector3D intersectQP;
                        bool isTrunckCollision = collisionCheckHelpler->checkConeCollision(seg.second,trunckMaxCircleR,minTrunckDowmPoint,trunckMaxCircleR,false, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel,intersectQP);
                        if(!isTrunckCollision)
                        {
                            isFindUpLinkWithTrunckCheck = true;
                            upLinkDowmPRes = seg.second;
                            break;
                        }
                        else
                        {
                            intersectQPPre = intersectQP;
                            trunckInserctPV.push_back(intersectQP);
                        }
                    }
                }
            }
            if(isfindUplinkDownPos) //不论探测uplink携带的 短小trunck 有没有穿模，都会记录到 noTrunckCheckLowestUplinkDownVOut 中，如果 找到了 短小 trunck不穿模的Uplink,那么会返回 return 0;
            {
                noTrunckCheckLowestUplinkDownVOut.push_back(findUplinkDownPos);
                std::copy(findUplinkDownPosVec.begin(),findUplinkDownPosVec.end(),std::back_inserter(allNoTrunckCheckLowestUplinkDownVOut));
            }
            if(isFindUpLinkWithTrunckCheck)
            {
                break;
            }
            //angle--;
            angle -= 10; //考虑到uplink 有一定的宽度，可以加大探测的step 幅度，加大幅度还探测不到，则考虑直接用一截支撑
        }

    }
    if(isFindUpLinkWithTrunckCheck)
        return 0;
    else if(noTrunckCheckLowestUplinkDownVOut.size() >0)
    {
        return 1;
    }
    return 2;

}
int TreeSupportOneTreeHelper::createOneTreeUpdate(MyMesh& mesh,int searchTreeTye,bool isDecreaseAntiCollision,const SupportTip& supportTip,TreeMy*& tree,bool& isAdaptivePara,float& scale,float& upLinkScale,bool isNeedSave)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float treeShrinkScale = curConfig.configNew._treeShrinkScale;
    float maxLinkAngleToHorizontal = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm;
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float searchLinkVerticalError = TreeSupportConfigHelper::treeSupportConfig.searchLinkVerticalError;
    //int port = curConfig.supportParaBar.structure.bar.polygonEdgeNumber;
    float supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length;

    float supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2;
    float supportDownLinkDownWidth = curConfig.configNew.supportDownLinkDownWidth/2;
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportDownLinkUpCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;

    float stickMaxAngleToVertical = 90- curConfig.configOld.supportParaBar.structure.bar.trunk.maxBranchAngle; //maxBranchAngle 是与水平方向的最小角
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float treeDownBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height ;

    float stickUpWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth;
    float stickDownWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth;
    float trunckTopWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth;
     float trunckBotWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth;
     float smallPillarEnlargeScale = TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale;
    if(searchTreeTye==SEARCH_SMALL_PILLAR_TREE)
    {
        supportUpLinkLength = curConfig.configNew._smallPillarWidth;
        supportUpLinkUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportDownLinkDownWidth = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportUpLinkDownCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportDownLinkUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        trunckUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        trunckDowmCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        stickUpWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        stickDownWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        trunckTopWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        trunckBotWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
    }
    else if(searchTreeTye==SEATCH_HALFUPLINK_TREE)
    {
        //treeShrinkScale = 0.7;
        supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length * treeShrinkScale;
        supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2 * treeShrinkScale;
        supportDownLinkDownWidth = curConfig.configNew.supportDownLinkDownWidth/2 * treeShrinkScale;
        supportUpLinkDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2 * treeShrinkScale;
        supportDownLinkUpCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2 * treeShrinkScale;
        trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 * treeShrinkScale;
        trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 * treeShrinkScale;
        stickUpWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth * treeShrinkScale;
        stickDownWidth = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth * treeShrinkScale;
        trunckTopWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth * treeShrinkScale;
        trunckBotWidth = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth * treeShrinkScale;
    }
    AnycubicSupport::TreeSupportConfig::ConnectTipType tipType = curConfig.configOld.supportParaBar.structure.connect.top.tipType;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    //antiCollision += 0.1;// 支撑生成完后还会做二次碰撞检测，但前后两次检测使用到的圆的分割段可能参数值不大一样，所以用于碰撞检测的线会多少有些不一样，
    //所以可以考虑加大些误差保证后期的二次检测能通过，但这样会影响支撑生成，所以最好也还需要做到前后用于碰撞检测的圆分割段数保持一致。以免二次碰撞检测因为这样的误差导致支撑被过滤,也可以二次检测不通过时挪动支撑
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    float biggerStickWidth = std::max(stickUpWidth,stickDownWidth);
    float biggerTrunckWidth = std::max(trunckTopWidth,trunckBotWidth);
    float bottomBaseDownR = curConfig.configOld.supportParaBar.structure.connect.platform.radius/2;
    float bottomBaseSlotAngle = curConfig.configOld.supportParaBar.structure.connect.platform.slotAngle;
    float bottomBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height;
    float bottomBaseUpR = bottomBaseDownR + bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(bottomBaseSlotAngle));
    TreeSupportConfigMy::ConnectTipTypeMy connectType = (tipType==AnycubicSupport::TreeSupportConfig::VERTICAL) ?TreeSupportConfigMy::VERTICAL:TreeSupportConfigMy::PERPENDICULAR;

    isAdaptivePara = false;
    scale = 1.f;


    Traits::Point upLinkDowmP;
    Traits::Point upLinkUpP;
    Traits::Point verticalDownDir(0,0,-1);
    Traits::Point linkDir;

    {//支撑点竖直向下距离模型太近，也就是缝隙中的点，这种点舍弃不需要添加支撑
        Traits::Point segDir(0,0,-1);
        //Traits::Point originalP = supportTip.point + segDir*1e-3 ;
        Traits::Point originalP = supportTip.point + supportTip.normnal*1e-3 ;//不要朝着竖直向下方向，因为支撑点如果落在接近竖直区域上时，刚巧手动支撑，划线支撑，或者等高线支撑会需要展示该支撑，这时会误判为狭缝支撑
        segDir.normalize();
        bool isFront = false;
        Traits::Point intersect_pt;
        size_t intersect_id;
        bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
        if(isHitTemp && !isFront) //originalP发出的竖直向下的射线相交到模型内侧反面的面片
        {
            Traits::Point fn = mesh.calc_face_normal(OpenMesh::FaceHandle(supportTip.faceId)); //不能用 supportTip中的fn，因为可能是针对面片法向作为支撑uplink方向不合理时进行方向调整过的
            float dotValueTemp = Math3DHelper::dotProduct(segDir,fn);
            if( std::abs(dotValueTemp) < 1e-4) //手动支撑时的锚点落在竖直面片上，竖直面片上的一个点向下做射线,
            {

            }
            else
            {
                return CREATEVT_OTHER_FAILERROR;
            }
        }
        else if(isHitTemp) //或者相交的点距离 originalP 太近，所以 originalP 是躲在缝隙中的点
        {
            Traits::Point fn = mesh.calc_face_normal(OpenMesh::FaceHandle(supportTip.faceId));
            Traits::Point fnIntersect = mesh.calc_face_normal(OpenMesh::FaceHandle(int(intersect_id)));

            float dis = Math3DHelper::distance(intersect_pt,supportTip.point);
            if(dis < 1e-1)
            {
                float dotValueTemp = Math3DHelper::dotProduct(segDir,fn);
                if(dotValueTemp > std::cos(Math3DHelper::angleToRadian(80))) //法向与竖直向下方向超出80度的面片，不去做是否为缝隙的判断，此条件下小于80度，认为是缝隙，不去生成支撑
                {
                    return CREATEVT_OTHER_FAILERROR;
                }
            }
        }
    }
    if(tipType == AnycubicSupport::TreeSupportConfig::PERPENDICULAR) //垂直面片的link
    {
        upLinkDowmP = supportTip.point + supportUpLinkLength *supportTip.normnal;//此处当心 _supportUpLinkLength < 1e-2,可能有bug
        // upLinkUpP = supportTip.point + 1e-2*supportTip.normnal; //将顶部衔接控件的上底面轻微抬升，用于做碰撞检测，否则稍微一倾斜上底面就会碰撞到模型，这个抬升高度是可以根据接触位置的直径计算出来的
        upLinkUpP = supportTip.point;
    }
    else //竖直方向的link
    {
        upLinkDowmP = supportTip.point + supportUpLinkLength *verticalDownDir;
        upLinkUpP = supportTip.point ;
    }
    if(upLinkDowmP[2] < 0 || upLinkDowmP[2] < trunckUpCircleR*2) //退化成垂直向下的柱子，关节位置会放置球体，球体半径通常要求等于 trunckUpCircleR
    { // 放置不下 uplink，或者 放置不下 最短的trunck（长度是trunckUpCircleR*2 ）则  退化成短小支撑
        //add code
        //退化成竖直的支撑杆
        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isVertical;
        bool isGround;
        int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res != CREATEVT_VERTICAL_TRUNK_SUC)
        {
            //第二次探测时，按照小柱子形态探测，这时需要连接成一截的形态
            /*
            if(res == CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT ||res == CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK || res == CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)//二次探测时失败后转为一截小柱子探测
                {
                    scale = 1.f;
                    upLinkScale = 1.f;
                    bool resTemp =searchOneLineUplinkDownLink2(mesh,isDecreaseAntiCollision,supportTip,supportTip.attr,true,upLinkUpP,bottomPoint,isGround,isVertical);
                    if(resTemp)
                    {
                        //分配内存，创建tree
                        OriginalTreeDataMy treeData;
                        getOneLineUplinkDownLink(supportTip,upLinkUpP,bottomPoint, isGround,isVertical,treeData);
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            treeData.treeAttr = RETROGRADE;
                        }
                        allocationTreeMemory( treeData,tree,isNeedSave);
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            tree->treeChildAttr = RETROGRADE_LINE;
                        }
                        return CREATETREE_SUC;
                    }
                }

            }
            */

            //暂时注释
            if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }
            if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }


            return res;
        }
        OriginalTreeDataMy treeData;
        getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
        float downlinkLen = Math3DHelper::distance(treeData.trunckDowmP,treeData.bottomP);
        if(downlinkLen < 1.5f) //禁止生成downlink太短的正常支撑， 过去会存在uplinnk 正常倾斜生成，trunck与downlink太短，或者干脆竖直支撑整个从uplinkUp位置生成但最终整个支撑太短的现象，这类现象统一用iplink*0.5 或者一截支撑去探测。
            return CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT;
        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
            treeData.treeAttr = RETROGRADE;
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    //以下是 非退化支撑  的情况
    linkDir = upLinkDowmP - upLinkUpP;
    linkDir = linkDir.normalized();
    //探测uplink 时，link的linkDown位置可能距离下方的模型表面太近，导致后期生成主干trunck时会太短，甚至linkdown 位置刚好就落在下方的模型表面上，所以需要给出linkdown位置距离下方模型表面距离的误差，误差范围内则也认为触碰到模型
    //bool isUpLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
    bool isUpLinkCollision = collisionCheckHelpler->checkUplinkCollisionWithError(upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError,TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal*0.5f); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。

    //以下不是退化的短小支撑，是正常的支撑
    // 前面处理的如果是 竖直方式的uplink 且uplink与模型碰撞，则此处修改为 垂直面片的uplink 方式

    if(isUpLinkCollision && tipType == AnycubicSupport::TreeSupportConfig::VERTICAL) //上接触竖直link与模型发生了碰撞，改换成垂直面片的方式
    {

        upLinkDowmP = supportTip.point + supportUpLinkLength *supportTip.normnal; //upLinkDowmP 相比之前的 upLinkDowmP = supportTip.point + supportUpLinkLength *verticalDownDir; 抬高了
        upLinkUpP = supportTip.point;
        linkDir = upLinkDowmP - upLinkUpP;
        linkDir = linkDir.normalized();
        connectType = TreeSupportConfigMy::PERPENDICULAR;
        // 但此情况下再次做 判读，应该不会成立，因为之前按照 verticlal 方式都不成立，那么uplink 发生倾斜为垂直面片方向就更不会成立
        //此处需要考虑代码优化，简化流程？？？？？？
        /*
        if(upLinkDowmP[2] < 0 || upLinkDowmP[2] < trunckUpCircleR*2) //退化成垂直向下的柱子，关节位置会放置球体，球体半径通常要求等于 trunckUpCircleR
        {
            //add code
            //退化成竖直的支撑杆
            Traits::Point trunckDownPoint;
            Traits::Point bottomPoint;
            bool isVertical;
            bool isGround;
            int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
            if(res != CREATEVT_VERTICAL_TRUNK_SUC)
            {
                if(CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK || CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK)
                {
                    if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                    {
                        scale = 1.f;
                        upLinkScale = 1.f;
                        bool resTemp =searchOneLineUplinkDownLink2(mesh,isDecreaseAntiCollision,supportTip,supportTip.attr,true,upLinkUpP,bottomPoint,isGround,isVertical);
                        if(resTemp)
                        {
                            //分配内存，创建tree
                            OriginalTreeDataMy treeData;
                            getOneLineUplinkDownLink(supportTip,upLinkUpP,bottomPoint, isGround,isVertical,treeData);
                            if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                                treeData.treeAttr = RETROGRADE;
                            allocationTreeMemory( treeData,tree,isNeedSave);
                            return CREATETREE_SUC;
                        }
                    }
                }
                //暂时注释
                if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
                {
                    //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);

                }
                if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
                {
                    std::lock_guard<std::mutex> locker(mutex);
                    //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                    m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);

                }


                return res;
            }
            OriginalTreeDataMy treeData;
            getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
            if(searchTreeTye)
                treeData.treeAttr = RETROGRADE;
            allocationTreeMemory( treeData,tree,isNeedSave);
            return CREATETREE_SUC;
        }
        */
        //为何垂直面片方向的uplink 的探测可以 不使用cone的底部误差 searchLinkVerticalError？？？
        //isUpLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isUpLinkCollision = collisionCheckHelpler->checkUplinkCollisionWithError(upLinkUpP+ 1e-3*linkDir, supportUpLinkUpCircleR,upLinkDowmP,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,0.f,TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal*0.5f); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。


    }

    if(isUpLinkCollision) //上接触link与模型发生了碰撞
    {
        /*
        if(tipType == AnycubicSupport::TreeSupportConfig::VERTICAL)
        {
            //退化成垂直的杆子，从支撑点垂直下落到模型
            Traits::Point trunckDownPoint;
            Traits::Point bottomPoint;
            bool isVertical;
            bool isGround;
            int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
            if(res != CREATEVT_VERTICAL_TRUNK_SUC) return res;
            OriginalTreeDataMy treeDataOut;
            getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint, isGround,isVertical,treeDataOut);
        }
        else */
        {
            // 旋转 link，探测一个可行的link,这个link的最低点要距离地面一定高度，道理同上
            std::vector<Traits::Point> pointAroundLinkDirVec; //pointAroundVerticalVec 与
            //Traits::Point linkDir = upLinkDowmP - upLinkUpP;
            //linkDir = linkDir.normalized();
            //绕着 linkDir 倾斜45度旋转一周的点作为要探测 的 linkDownTemp
            //Math3DHelper::getRoundPointVec(upLinkDowmP,linkDir, supportUpLinkLength*std::tan(Math3DHelper::angleToRadian(TreeSupportConfigHelper::treeSupportConfig._linkSearchAngle)) , TreeSupportConfigHelper::treeSupportConfig._stickSearchPort ,pointAroundLinkDirVec);
            Math3DHelper::getRoundPointVec(upLinkDowmP,linkDir, supportUpLinkLength*std::tan(Math3DHelper::angleToRadian(TreeSupportConfigHelper::treeSupportConfig._linkSearchAngle)) , TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum ,pointAroundLinkDirVec);
            Traits::Point linkDirTemp;
            for(auto& linkDownTemp:pointAroundLinkDirVec) //
            {
                linkDirTemp = linkDownTemp - upLinkUpP;
                linkDirTemp = linkDirTemp.normalized();
                linkDownTemp = upLinkUpP + supportUpLinkLength*linkDirTemp;
            }
            float linkSearchMinZ = std::numeric_limits<float>::max();
            Traits::Point linkDownSearchRes;
            bool isFindLink = false;
            connectType = TreeSupportConfigMy::ROLATION_PERPENDICULAR_45;
            for(int t=0;t<3;t++) //对uplink 上接触与模型的穿模误差从严格要求到逐步放宽的处理，严格要求能找到则按照严格要求找到的uplink处理
            {
                float scale = 0.3f; //严格要求的uplink 穿模误差比例
                if(t==1)
                    scale = 0.7f;
                if(t==2)
                    scale = 1.f;
                for(auto& upLinkDownTemp:pointAroundLinkDirVec)
                {
                    linkDirTemp = upLinkDownTemp - upLinkUpP;
                    linkDirTemp = linkDirTemp.normalized();
                    float cosValueTemp = Math3DHelper::dotProduct(linkDirTemp,verticalDownDir);
                    if(cosValueTemp < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToHorizontal))) //link朝上的无效支撑,85度用户看起来还是会觉得接近水平
                        continue;
                    /* //test
                std::vector<QVector3D> pointVec;
                pointVec.push_back(QVector3D(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]));
                for(int i=0;i<20;i++)
                {
                    Traits::Point p = upLinkUpP+ 0.2*linkDirTemp;
                    pointVec.emplace_back(p[0],p[1],p[2]);
                }
                MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\checkConeCollision_upLinkUpPDir.obj");
                */

                    // bool isSearchUpLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError);
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isSearchUpLinkCollision = collisionCheckHelpler->checkUplinkCollisionWithError(upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,checkCollPort,searchLinkVerticalError,TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal*scale);
                    if(!isSearchUpLinkCollision)
                    {

                        // bool isSearchUpLinkCollision2 = checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,port);
                        //  bool isSearchUpLinkCollision3 = checkConeDoubleCollisionWithError(true,upLinkUpP+ 1e-3*linkDirTemp, supportUpLinkUpCircleR,upLinkDownTemp,supportUpLinkDownCircleR,true,connectType,antiCollision,port);

                        if(upLinkDownTemp[2] < linkSearchMinZ && upLinkDownTemp[2] > trunckUpCircleR*2) //找到距离 地面高度在  trunckUpCircleR*2之上且 最低位置的 点作为 uplinkDowm  的位置
                        {
                            linkDownSearchRes = upLinkDownTemp;
                            linkSearchMinZ = upLinkDownTemp[2];
                            isFindLink = true;
                        }
                    }
                }
                if(isFindLink)
                    break;

            }
            //完成探测，用户设置的可能是vertiacl link，也可能是 PERPENDICULAR 方式，如果是vertical 方式，则此处的补充处理就是多余的，PERPENDICULAR方式则可以补充处理。
            if(!isFindLink) //没有探测到符合要求的link， 尝试生成竖直支撑
            {
                //退化成垂直支撑杆,此处的支撑杆不是前面的那种 upLinkDowmP[2] < trunckUpCircleR*2 类型，所以是需要的流程
                // add code
                Traits::Point trunckDownPoint;
                Traits::Point bottomPoint;
                bool isVertical;
                bool isGround;
                int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,true,upLinkUpP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
                if(res != CREATEVT_VERTICAL_TRUNK_SUC)
                {
                    /*
                    if(res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT ||res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
                    {
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            scale = 1.f;
                            upLinkScale = 1.f;
                            bool resTemp =searchOneLineUplinkDownLink2(mesh,isDecreaseAntiCollision,supportTip,supportTip.attr,true,upLinkUpP,bottomPoint,isGround,isVertical);
                            if(resTemp)
                            {
                                //分配内存，创建tree
                                OriginalTreeDataMy treeData;
                                getOneLineUplinkDownLink(supportTip,upLinkUpP,bottomPoint, isGround,isVertical,treeData);
                                if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                                {
                                    treeData.treeAttr = RETROGRADE;
                                }
                                allocationTreeMemory( treeData,tree,isNeedSave);
                                if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                                {
                                    tree->treeChildAttr = RETROGRADE_LINE;
                                }
                                return CREATETREE_SUC;
                            }
                        }
                    }
                    */
                    //暂时注释
                    if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
                    {
                        std::lock_guard<std::mutex> locker(mutex);
                        //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                        m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

                    }
                    if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
                    {
                        std::lock_guard<std::mutex> locker(mutex);
                        //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                        m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                        m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);
                    }


                    return res;//竖直杆的侧边嵌入到了模型内部，这种情况不生成支撑
                }

                OriginalTreeDataMy treeData;
                getOriginalTreeDataBeforeLinkCal(supportTip,upLinkUpP,bottomPoint,trunckDownPoint,isGround, isVertical,treeData);
                float downlinkLen = Math3DHelper::distance(treeData.trunckDowmP,treeData.bottomP);
                if(downlinkLen < 1.5f) //禁止生成downlink太短的正常支撑
                    return  CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT;
                if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                    treeData.treeAttr = RETROGRADE;
                allocationTreeMemory( treeData,tree,isNeedSave);
                return CREATETREE_SUC;
            }
            else //找到了 uplink
            {
                upLinkDowmP = linkDownSearchRes;
            }
        }
    }
    //得到了可用的上接触link
    //先判断能否从linkDown 位置直接向下生成trunck,不行的话再生成stick
    //add code
    //biggerTrunckWidth/2+antiCollision 这种检测半径可能会有模型局部从trunckUp 的上部分插入一点点，这一点点刚好又可以绕开trunck的碰撞检测
    //暂时增加 biggerTrunckWidth/2 同时做无碰撞检测距离的检测，防止模型从 trunck 顶部插入一点点，但这个方法不完备，并不能完全杜绝这种情况
    if( !collisionCheckHelpler->checkRayGroupCollision(upLinkDowmP,verticalDownDir,biggerTrunckWidth/2) && !collisionCheckHelpler->checkRayGroupCollision(upLinkDowmP,verticalDownDir,biggerTrunckWidth/2+antiCollision) )
    {
        OriginalTreeDataMy treeData;  //需要考虑把 treedata的构建放入函数中，以便统一管理
        treeData.isGroundTree =true;
        treeData.treeAttr = NORMALTREE;
        treeData.bottomP = {upLinkDowmP[0],upLinkDowmP[1],0};
        treeData.trunckDowmP = {upLinkDowmP[0],upLinkDowmP[1],treeDownBaseHeight};
        treeData.trunckUpP = upLinkDowmP;
        treeData.upLinkDownP = upLinkDowmP;
        treeData.upLinkUpP = upLinkUpP;
        treeData.isHasStick = false;
        treeData.tipNormal = supportTip.normnal;
        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
            treeData.treeAttr = RETROGRADE;
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    //探测stick
    Traits::Point centerPForStickSearch = upLinkDowmP + Traits::Point(0,0,-1);
    std::vector<Traits::Point> pointAroundVerticalVec; //pointAroundVerticalVec 与
    //Math3DHelper::getRoundPointVec(centerPForStickSearch,Traits::Point(0,0,-1), std::tan(Math3DHelper::angleToRadian(stickMaxAngleToVertical)) , TreeSupportConfigHelper::treeSupportConfig._stickSearchPort ,pointAroundVerticalVec);
    Math3DHelper::getRoundPointVec(centerPForStickSearch,Traits::Point(0,0,-1), std::tan(Math3DHelper::angleToRadian(stickMaxAngleToVertical)) , TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum ,pointAroundVerticalVec);
    float stickMaxLength =  curConfig.configNew._stickMaxHorizontalLength /(std::sin(Math3DHelper::angleToRadian(stickMaxAngleToVertical))); //允许的树枝的最大长度
    int maxStep = std::ceil(stickMaxLength/TreeSupportConfigHelper::treeSupportConfig._stickGrowStepLength);
    Traits::Point searchTrunckStartP;
    Traits::Point searchTrunckEndP;
    float stickLength = std::numeric_limits<float>::max();
    bool isFindTrunck = false;
    static int stickSearchFailCnt = 0;
    // std::vector<QVector3D> linePoint;
    // pointAroundVerticalVec 是 uplinkDown 位置下方1单位 centerPForStickSearch 的周围点，(upLinkDowmP, stickPoint) 构成可能得stick 方向
    for(auto& stickPoint:pointAroundVerticalVec) // (upLinkDowmP, stickPoint) 生成一根用于探测的 stick,探测所有可能的树枝，尝试从中找到树枝最短的落地trunck的情况，若找不到则是落在模型上的支撑
    {
        Traits::Point searchTrunckStartPTemp;
        Traits::Point searchTrunckEndPTemp;
        if(collisionCheckHelpler->checkRayGroupCollision(upLinkDowmP,(stickPoint-upLinkDowmP),biggerStickWidth/2 +antiCollision )) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
        { //用于探测的树枝会交模型，取消
            //  Math3DHelper::getLinePoint(upLinkDowmP,stickPoint,linePoint);
            continue;
        }
        Traits::Point stickDir = stickPoint - upLinkDowmP;
        stickDir = stickDir.normalize();
        int step = 1;
        bool isFindTrunckCur = true;
        while(true) //沿着 stick 方向逐步探测主干
        {
            searchTrunckStartPTemp = upLinkDowmP + stickDir*step*TreeSupportConfigHelper::treeSupportConfig._stickGrowStepLength;
            if(step > maxStep)
            {
                isFindTrunckCur = false;
                break;
            }
            step++;
            //此处的射线检测感觉可以省略，因为 前面已经做了 (upLinkDowmP,(stickPoint-upLinkDowmP)) 的射线检测，和次数的射线是一条射线，且之前的射线起点更原始，之前的不会相交模型此处就更不会？？？？？？
            if( collisionCheckHelpler->checkRayCollision(searchTrunckStartPTemp,(stickPoint-upLinkDowmP)) ) //这种情况就不要去考虑寻找一个能落地的 trunck，虽然特殊情况下可能落地。
            {
                continue;
            }
            else //开始
            {
                if(searchTrunckStartPTemp[2] <treeDownBaseHeight ) //达不到容纳 trunck的高度，走 落地距离太短的支撑 的流程
                {
                    isFindTrunckCur = false;
                    break;
                }
                else
                {
                    searchTrunckEndPTemp = {searchTrunckStartPTemp[0],searchTrunckStartPTemp[1],treeDownBaseHeight};//此处可能trunck高度比底座的还小，需要做特殊考虑
                    checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                    bool isTrunckCollision = collisionCheckHelpler->checkConeCollision(searchTrunckStartPTemp, trunckUpCircleR,searchTrunckEndPTemp,trunckDowmCircleR,false,connectType, antiCollision,checkCollPort);
                    if(isTrunckCollision) //继续做延申探测 ，线段的柱体触碰到模型 ，探测的可能trunck 穿模
                    {
                        continue;
                    }
                    else
                    {
                        //再检测此刻的底座是否碰撞模型
                        float bottomBaseColR = std::max(bottomBaseUpR,bottomBaseDownR);  // bottomBaseUpR std::max(biggerTrunckWidth/2,bottomBaseDownR);
                        Traits::Point bottomCenter(searchTrunckEndPTemp[0],searchTrunckEndPTemp[1],0);
                        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                        bool isBottomBaseCollision = collisionCheckHelpler->checkConeCollision(searchTrunckEndPTemp, bottomBaseColR,bottomCenter,bottomBaseColR,false,connectType,antiCollision,checkCollPort);
                        if(isBottomBaseCollision)
                        {
                            continue;
                        }
                        else // 底座也没有穿模则探测成功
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

                                    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\trunckSearchFail";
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
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\stickLengthSearchFail";
        path += QString::number(stickSearchFailCnt)+".obj";
        MeshCommonArg::writePoints( linePoint,path.toStdString());
    }
*/
    //test
    //QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\stickDirSearchFail";
    //path += QString::number(1)+".obj";
    //MeshCommonArg::writePoints( linePoint,path.toStdString());


    if(isFindTrunck)//生成一颗支撑树 ,一些字段的值暂时没有设置
    {
        OriginalTreeDataMy treeData;  //需要考虑把 treedata的构建放入函数中，以便统一管理
        treeData.isGroundTree =true;
        treeData.treeAttr = NORMALTREE;
        treeData.bottomP = {searchTrunckEndP[0],searchTrunckEndP[1],0};
        treeData.trunckDowmP = searchTrunckEndP;
        treeData.trunckUpP = searchTrunckStartP;
        treeData.upLinkDownP = upLinkDowmP;
        treeData.upLinkUpP = supportTip.point;
        treeData.isHasStick = true;
        treeData.tipNormal = supportTip.normnal;
        allocationTreeMemory( treeData,tree,isNeedSave);
        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
            treeData.treeAttr = RETROGRADE;
        return CREATETREE_SUC;
    }
    else //落在模型上的支撑，或者落地距离太短的支撑
    {
        //从uplink 的下端点位置，垂直下落到模型上。
        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isVertical;
        bool isGround;
        int res = createVerticalTrunckUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,supportTip.attr,false,upLinkDowmP, trunckDownPoint, bottomPoint, isGround,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res != CREATEVT_VERTICAL_TRUNK_SUC)
        {
            /*
            if(res==CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT ||res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK || res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                {
                    bool resTemp =searchOneLineUplinkDownLink2(mesh,isDecreaseAntiCollision,supportTip,supportTip.attr,true,upLinkUpP,bottomPoint,isGround,isVertical);
                    if(resTemp)
                    {
                        //分配内存，创建tree
                        OriginalTreeDataMy treeData;
                        getOneLineUplinkDownLink(supportTip,upLinkUpP,bottomPoint, isGround,isVertical,treeData); //isGround,isVertical 这两个变量没用到，需要考虑下
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            treeData.treeAttr = RETROGRADE;
                        }
                        allocationTreeMemory( treeData,tree,isNeedSave);
                        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
                        {
                            tree->treeChildAttr = RETROGRADE_LINE;
                        }
                        return CREATETREE_SUC;
                    }
                }
            }
            */
            //暂时注释
            if(res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK ||  res==CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,upLinkDowmP, m_CreateTreeFail_errorCode3_PointVec);
                //Math3DHelper::getLinePoint(upLinkDowmP,trunckDownPoint, m_CreateTreeFail_errorCode3_PointVec);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }
            if(res==CREATEVT_UPLINK_COLL_ISINSEGMENT ||  res==CREATEVT_TRUNCK_COLL_ISINSEGMENT)
            {
                std::lock_guard<std::mutex> locker(mutex);
                //Math3DHelper::getLinePoint(upLinkUpP,trunckDownPoint, m_CreateTreeFail_errorCode1_PointVec);
                m_CreateTreeFail_errorCode1_PointVec.emplace_back(upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]);
                m_errcodeTipIdVec.emplace_back(supportTip.tipId,res);

            }

            return res;
        }
        OriginalTreeDataMy treeData;
        getOriginalTreeDataAfterLinkCal(supportTip,upLinkUpP,upLinkDowmP,bottomPoint,trunckDownPoint, isGround,isVertical,treeData);
        float downlinkLen = Math3DHelper::distance(treeData.trunckDowmP,treeData.bottomP);
        if(downlinkLen < 1.5f) //禁止生成downlink太短的正常支撑，
            return CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT;
        if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
            treeData.treeAttr = RETROGRADE;
        allocationTreeMemory( treeData,tree,isNeedSave);
        return CREATETREE_SUC;
    }
    return CREATETREE_SUC;
}

bool TreeSupportOneTreeHelper::createDownLink(MyMesh& mesh,bool isDecreaseAntiCollision,Traits::Point trunckDownP,float trunckLen,bool& isAdaptivePara,float& scale,Traits::Point& bottomP)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    //int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    int port = TreeSupportConfigHelper::treeSupportConfig._createVerticalTrunckPort;

    float downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    float downLinkToFnMaxAngle = 90 - curConfig.configNew.downLinkToFaceMinAngle ;

    float supportDownLinkDownR = curConfig.configNew.supportDownLinkDownWidth/2;
    float supportDownLinkUpCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
    float createDownLinkToFaceMinAngle = TreeSupportConfigHelper::treeSupportConfig._createDownLinkToFaceMinAngle;

    float scaleTemp = 1.0f;
    if(false && (trunckDowmCircleR*scale > trunckLen/2) ) //此处的缩小并不能和绘制时的宽度对应上，需要考虑解决这种问题，绘制是有结果后再反向自适应计算出一个宽度，但此刻只能计算出一个大概的宽度，这个宽度要比绘制时的要求更加严格，也就是稍微粗些，这样碰撞检测才能正常
    {
        isAdaptivePara = true;
        scaleTemp = (trunckLen/2)/(trunckDowmCircleR);
        if(scaleTemp < scale)
            scale = scaleTemp;
    }

    Traits::Point dirSearchDowmP = {trunckDownP[0],trunckDownP[1],trunckDownP[2]-1};
    Traits::Point verticalDir(0,0,-1);
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    std::vector<std::pair<Traits::Point,int>> tipVec;
    float localScal = 1.f;
    for(int k=0;k<4;k++) //自适应调整
    {
        tipVec.clear();
        int angle = 45; //探测射线与竖直方向的夹角，从45度逐渐缩小探测圆周的半径
        while(angle > 0)
        {
            float aroundR = std::tan(Math3DHelper::angleToRadian(angle)); //(trunckDownP,dirSearchDowmP) 长度为1， 以竖直线参照的角度
            roundLineVec.clear();
            //Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            for (auto& seg : roundLineVec) {
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                Traits::Point segDir = seg.second - seg.first;
                segDir.normalize();
                isFront = false;
                isHitTemp = collisionCheckHelpler->checkRayCollision(seg.first,segDir, intersect_pt,intersect_id,isFront);

                if(isHitTemp)
                {
                    if(!isFront) //射中模型面片背面
                    {
                        continue;
                    }
                    else
                    {
                        OpenMesh::FaceHandle intersectFace = mesh.face_handle(intersect_id);
                        Traits::Point fn = mesh.calc_face_normal(intersectFace);
                        Traits::Point segDirOpposite = -segDir;
                        if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
                        {
                            continue;
                        }
                        float dis = Math3DHelper::distance(seg.first,intersect_pt);
                        if(dis < downLinkLen)
                        {
                            port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                            bool isDownLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(false,intersect_pt+ 1e-3*segDirOpposite, supportDownLinkDownR*scale*localScal,seg.first,supportDownLinkUpCircleR*scale*localScal,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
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
            Traits::Point fn = mesh.calc_face_normal(intersectFace);
            Traits::Point segDirOpposite = trunckDownP - tip.first;
            segDirOpposite.normalize();
            if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
            {
               continue;
            }
            bool isDownLinkCollision = checkConeDoubleCollisionWithError(false,tip.first+ 1e-3*segDirOpposite, supportDownLinkDownR*scale*localScal,trunckDownP,supportDownLinkUpCircleR*scale*localScal,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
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
*/
        localScal /= 2.f;

    }

    return false;

}

bool TreeSupportOneTreeHelper::createDownLinkUpdate(MyMesh& mesh,int searchTreeTye, bool isDecreaseAntiCollision,Traits::Point trunckDownP,float trunckLen,bool& isAdaptivePara,float& scale,Traits::Point& bottomP)
{
   // if(searchTreeTye)
     //   return false; //小柱子不支持探测 downlink,需要使用一截支撑的形态作为小柱子的形态，探测一截支撑
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    //int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    int port = TreeSupportConfigHelper::treeSupportConfig._createVerticalTrunckPort;

    float downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length; //界面上是允许的最长的downlink长度
    float minDownlinkLen = 2.f;
    float downLinkToFnMaxAngle = 90 - curConfig.configNew.downLinkToFaceMinAngle ;

    float supportDownLinkDownR = curConfig.configNew.supportDownLinkDownWidth/2;
    float supportDownLinkUpCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
    float createDownLinkToFaceMinAngle = TreeSupportConfigHelper::treeSupportConfig._createDownLinkToFaceMinAngle;
    float smallPillarEnlargeScale = TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale;

    float scaleTemp = 1.0f;
    if(searchTreeTye== SEATCH_HALFUPLINK_TREE || searchTreeTye== SEARCH_SMALL_PILLAR_TREE)
    {
        downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
        minDownlinkLen = curConfig.configNew._smallPillarWidth;//允许的最小的downlink 长度
        biggerTrunckWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        trunckUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        trunckDowmCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportDownLinkDownR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        supportDownLinkUpCircleR =  curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
    }
    if(false && (trunckDowmCircleR*scale > trunckLen/2) ) //此处的缩小并不能和绘制时的宽度对应上，需要考虑解决这种问题，绘制是有结果后再反向自适应计算出一个宽度，但此刻只能计算出一个大概的宽度，这个宽度要比绘制时的要求更加严格，也就是稍微粗些，这样碰撞检测才能正常
    {
        isAdaptivePara = true;
        scaleTemp = (trunckLen/2)/(trunckDowmCircleR);
        if(scaleTemp < scale)
            scale = scaleTemp;
    }

    Traits::Point dirSearchDowmP = {trunckDownP[0],trunckDownP[1],trunckDownP[2]-1};
    Traits::Point verticalDir(0,0,-1);
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    std::vector<std::pair<Traits::Point,int>> tipVec;
    float localScal = 1.f;
    //for(int k=0;k<4;k++) //自适应调整  取消自适应缩小downlink 因为会引起最终的scale比例不可控，比如缩小为0.125的数值
    {
        tipVec.clear();
        int angle = 45; //探测射线与竖直方向的夹角，从45度逐渐缩小探测圆周的半径
        while(angle > 0)
        {
            float aroundR = std::tan(Math3DHelper::angleToRadian(angle));
            roundLineVec.clear();
            //Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            for (auto& seg : roundLineVec) {
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                Traits::Point segDir = seg.second - seg.first;
                segDir.normalize();
                isFront = false;
                isHitTemp = collisionCheckHelpler->checkRayCollision(seg.first,segDir, intersect_pt,intersect_id,isFront);

                if(isHitTemp)
                {
                    if(!isFront) //射中模型面片背面
                    {
                        continue;
                    }
                    else
                    {
                        OpenMesh::FaceHandle intersectFace = mesh.face_handle(intersect_id);
                        Traits::Point fn = mesh.calc_face_normal(intersectFace);
                        Traits::Point segDirOpposite = -segDir;
                        if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
                        {
                            continue;
                        }
                        float dis = Math3DHelper::distance(seg.first,intersect_pt);
                        if(dis < downLinkLen) // downLinkLen 这个长度怎么设置，允许的最大长度的downlink 吗？？  过去downlink 界面值是允许的最大长度。修改后成为允许的最小长度。为了兼容过去版本，最好增加downlink允许的最小和最大长度值。这个需要后续考虑清楚，做到兼容？？？
                       // if(dis >= minDownlinkLen && dis < downLinkLen) //downlink 的最小长度，和最大长度之间的长度被允许
                        {
                            port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                            bool isDownLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(false,intersect_pt+ 1e-3*segDirOpposite, supportDownLinkDownR*scale*localScal,seg.first,supportDownLinkUpCircleR*scale*localScal,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
                            if(!isDownLinkCollision)
                            {
                                bottomP = intersect_pt;
                                /*
                                if(k>0)
                                {
                                    isAdaptivePara = true;
                                    scale = scale*localScal;

                                }
                                */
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
            Traits::Point fn = mesh.calc_face_normal(intersectFace);
            Traits::Point segDirOpposite = trunckDownP - tip.first;
            segDirOpposite.normalize();
            if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
            {
               continue;
            }
            bool isDownLinkCollision = checkConeDoubleCollisionWithError(false,tip.first+ 1e-3*segDirOpposite, supportDownLinkDownR*scale*localScal,trunckDownP,supportDownLinkUpCircleR*scale*localScal,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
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
*/
        localScal /= 2.f;

    }

    return false;

}

//垂直落地，或者垂直落模型，不发生底部downlink折弯,所以trunckDownPointOut无效
//createVerticalTrunck 的处理需要区别对待，分为退化型短小支撑，和正常支撑
//这个版本不会引起穿模
int TreeSupportOneTreeHelper::createVerticalTrunck_old(MyMesh& mesh,bool isDecreaseAntiCollision,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& trunckDownPointOut,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    float downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    float downLinkToFnMaxAngle = 90 - curConfig.configNew.downLinkToFaceMinAngle ;
    Traits::Point verticalDir(0,0,-1);

    scale = 1.f;
    upLinkScale = 1.f;
    isAdaptivePara = false;

    if(isFromUpLinkUp)
    {
        trunckUpPoint += 1e-3*verticalDir;
    }


    Traits::Point trunckDowmGroudPoint(trunckUpPoint[0],trunckUpPoint[1],0);
    bool isSomeSegInModel  =false;
    bool isTrunckCollision ;
    if(isFromUpLinkUp)  //这两个  if else 没啥区别？？？，如果是 uplink 则需要其他检测方法
    {
        port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isTrunckCollision = collisionCheckHelpler->checkConeCollisionWithError(false,trunckUpPoint,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
    }
    else
    {
        port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isTrunckCollision = collisionCheckHelpler->checkConeCollision(trunckUpPoint,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);

    }
    if(!isTrunckCollision) //trunck 直接落地
    {
        bottomPointOut = trunckDowmGroudPoint;
        isVertical = true;
        isGroud = true;
        return CREATEVT_VERTICAL_TRUNK_SUC;
    }
    if(isTrunckCollision && isSomeSegInModel) //这种情况需要解决，探测一个合适的trunck,这个trunck 的上顶点可能是 uplink 的上顶点
    {
        //如果对于 不是从uplink顶部位置开始的，前面已经产生了 uplink，从这个uplinkDown 位置产生竖直trunck,这时缩小trunck比例，但实际上使用stick拐弯就不用缩小了。
        for(int i=0;i<3;i++) //尝试自适应比例缩小修正。  当心这个scale 影响到的是 uplink ，但却会影响整个竖直落地支撑，导致支撑主干细小
        {
            scale /= 2;
            isSomeSegInModel  =false;
            port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
            isTrunckCollision = collisionCheckHelpler->checkConeCollision(trunckUpPoint,trunckUpCircleR*scale,trunckDowmGroudPoint,trunckDowmCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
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
            return CREATEVT_VERTICAL_TRUNK_SUC;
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

    std::vector<Traits::Point> pointAroundDirVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    //此处的旋转搜索半径有待优化。
    //此处存在 downLinkMaxRolationR 比 fun_widdth（trunckUpCircleR，trunckDowmCircleR，antiCollision）小的问题，如此会导致可能支撑杆触碰模型。
    float downLinkMaxRolationR = std::sin(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)) * curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    // 如果downlink 太长，那么搜索范围只需要不发生模型碰撞即可，尽量做到支撑点能添加上的都添加上支撑，如果搜索范围太大，那么downLink的上方可能超出到 trunck的上顶点
    //可以按照downLink 的默认长度，但是不能固定底部的45的保障。
    downLinkMaxRolationR = std::min( downLinkMaxRolationR, biggerTrunckWidth+antiCollision );
    bool isHitTemp = false;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    Traits::Point straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    Traits::Point highestBottom = straightBottom;
    float highestRadius = 0.f;
    isHitTemp = collisionCheckHelpler->checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
    if(isHitTemp)
    {
        straightBottom = intersect_pt;
        highestBottom = straightBottom;
    }
    bool isFindOtherHighest = false;
    float increaseR = 0.5;
    bool isSomeSegInModelTemp; //解决避开垂直方向的模型区域的方法，让射线倾斜，倾斜后底部中央会有 increaseR的半径区域无法在倾斜方式探测中覆盖，需要补充探测
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    Traits::Point highestBottomPre = straightBottom;
    while(true) //应对竖直的面片区域，通过不断的水涨船高计算得到竖直墙壁上的最高点。
    {
        bool isFindNewHighestTemp = false;
        for (auto r = downLinkMaxRolationR; r > 0; r -= TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit) { //通过半径的不断收缩，圆柱光线与模型不断求交，找到下方交点最高处的位置
            roundLineVec.clear();
            crossLineVec.clear();
            //Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            //Math3DHelper::getRoundAndCrossLine(trunckUpPoint,r,highestBottomPre,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec,crossLineVec);
            for (auto& seg : roundLineVec) { //此处需要改进，要注意trunckUpPoint特殊情况下实际上可以是 uplink点
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                isHitTemp = collisionCheckHelpler->checkSegmentCollision(seg, intersect_pt,intersect_id,isSomeSegInModelTemp);

                if (isHitTemp && intersect_pt[2] > highestBottom[2]
                    && intersect_pt[2] > highestBottomPre[2] + 0.1f) { // 0.1f 需要和原先笔直下落的落点产生一些高度差，那才有更换最高点的价值 ？？？0.1需要研究下这个参数值
                    Traits::Point dir = (intersect_pt - trunckUpPoint).normalized();
                    //这种情况会导致探测到的link斜向上相交超出到 trunck 的 trunckUpPoint点之上方，不允许
                    if(Math3DHelper::dotProduct(dir,  Traits::Point(0,0,-1)) < cos(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)))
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
        return CREATEVT_VERTICAL_TRUNK_SUC;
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
            Traits::Point bottomP;
            float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
            bool res = createDownLink(mesh,isDecreaseAntiCollision,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP); //探测一个 downlink
            if(res)
            {
                bottomPointOut = bottomP;
                isVertical = false;
                isGroud = false;
                return CREATEVT_VERTICAL_TRUNK_SUC;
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
                Traits::Point fn = mesh.calc_face_normal(faceIntersect);
                Traits::Point trunckDownPointTemp = {trunckUpPoint[0], trunckUpPoint[1], bottomJointUseDefaultLinkZ };
                Traits::Point downLinkDir = trunckDownPointTemp - highestBottom;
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
                Traits::Point trunckDownPointTemp = {trunckUpPoint[0], trunckUpPoint[1], trunckBottomJointZ};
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
            return CREATEVT_VERTICAL_TRUNK_SUC;
        }
    }
    return CREATEVT_OTHER_FAILERROR;

}


//垂直落地，或者垂直落模型，不发生底部downlink折弯,所以trunckDownPointOut无效
//createVerticalTrunck 的处理需要区别对待，分为退化型短小支撑，和正常支撑
//trunckDownPointOut 的返回值没有做到统一，这会导致数据管理混乱，需要做优化。
//link 探测时距离地面太近的需要退化成短小支撑，link探测时全部探测方向都穿模的需要调用此函数，trunck+stick 探测失败的需要调用此函数（共三种情况）
int TreeSupportOneTreeHelper::createVerticalTrunck(MyMesh& mesh,bool isDecreaseAntiCollision,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& trunckDownPointOut,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    //int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    int port = TreeSupportConfigHelper::treeSupportConfig._createVerticalTrunckPort;
    float downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    float downLinkToFnMaxAngle = 90 - curConfig.configNew.downLinkToFaceMinAngle ;
    float supportUpLinkUpWidth = curConfig.configNew.supportUpLinkUpWidth;
    float supportUpLinkUpCircleR = supportUpLinkUpWidth * 0.5f;
    float uplinkLenPara = curConfig.configOld.supportParaBar.structure.connect.top.length;
    int autoAdjustNum3 = TreeSupportConfigHelper::treeSupportConfig._autoAdjustNum3;
    int autoAdjustNum1 = TreeSupportConfigHelper::treeSupportConfig._autoAdjustNum1;
    float treeShrinkScale = curConfig.configNew._treeShrinkScale;

    float supportDownLinkDownCircleR = curConfig.configNew.supportDownLinkDownWidth/2;

    Traits::Point verticalDir(0,0,-1);

    scale = 1.f;
    upLinkScale = 1.f;
    isAdaptivePara = false;

    if(isFromUpLinkUp)
    {
        trunckUpPoint += 1e-3*verticalDir;
    }
    bool isHitTemp = false;
    Traits::Point intersect_pt;
    isHitTemp = collisionCheckHelpler->checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
    Traits::Point straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    Traits::Point highestBottom = straightBottom;
    if(isHitTemp)
    {
        straightBottom = intersect_pt;
        highestBottom = straightBottom;
    }

    Traits::Point trunckDowmGroudPoint(trunckUpPoint[0],trunckUpPoint[1],0);
    bool isSomeSegInModel  =false;
    bool isTrunckCollision ;
    bool isUplinkCollision ;
    if(isFromUpLinkUp)  //这两个  if else 没啥区别？？？，如果是 uplink 则需要其他检测方法,方法不准确会导致不合理的自适应缩小
    {
        //用最严格的方式但又能比使用直筒 trunckUpCircleR做uplink判断带来的误差小。
        float len1 = (float)trunckUpPoint[2]/3; //初始化假设为落地支撑，trunckUpPoint到地面高度的1/3 作为uplinklen，isHitTemp为true 则射中模型，取Math3DHelper::distance(intersect_pt,trunckUpPoint)/3作为uplinkDowm位置
        if(isHitTemp)
        {
            len1 = Math3DHelper::distance(intersect_pt,trunckUpPoint)/3; //到模型交点的距离的 1/3 作为 uplinklen
        }
        float minUplinkLen = std::min(uplinkLenPara,len1);
        Traits::Point heighestUplinkDownPos(trunckUpPoint[0],trunckUpPoint[1],trunckUpPoint[2]-minUplinkLen);
        port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isUplinkCollision = collisionCheckHelpler->checkConeCollisionWithError(true,trunckUpPoint, supportUpLinkUpCircleR,heighestUplinkDownPos,trunckUpCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
        isTrunckCollision = collisionCheckHelpler->checkConeCollision(heighestUplinkDownPos,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
        if(!isUplinkCollision && !isTrunckCollision) //trunck 直接落地
        {
            bottomPointOut = trunckDowmGroudPoint;
            isVertical = true;
            isGroud = true;
            return CREATEVT_VERTICAL_TRUNK_SUC;
        }
        //如果 isUplinkCollision==true,或者 trunck部分侧边嵌入模型，则需要自适应
        if(isUplinkCollision || isSomeSegInModel ) //这种情况需要解决，探测一个合适的trunck,这个trunck 的上顶点可能是 uplink 的上顶点
        {
            int autoAdjustNumTemp = autoAdjustNum1;
            if(supportTipAttr == LOWEST_VERT_POINT ) //局部最低点宁可多缩小几次也要保证尽可能产生支撑
            {
                autoAdjustNumTemp = autoAdjustNum1;
            }
            //如果对于 不是从uplink顶部位置开始的，前面已经产生了 uplink，从这个uplinkDown 位置产生竖直trunck,这时缩小trunck比例，但实际上使用stick拐弯就不用缩小了。
            for(int i=0;i<autoAdjustNumTemp;i++) //尝试自适应比例缩小修正。  当心这个scale 影响到的是 uplink ，但却会影响整个竖直落地支撑，导致支撑主干细小
            {
                scale *= treeShrinkScale;
                isSomeSegInModel  =false;
                port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                isUplinkCollision = collisionCheckHelpler->checkConeCollisionWithError(true,trunckUpPoint, supportUpLinkUpCircleR *scale,heighestUplinkDownPos,trunckUpCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
                isTrunckCollision = collisionCheckHelpler->checkConeCollision(heighestUplinkDownPos,trunckUpCircleR*scale,trunckDowmGroudPoint,trunckDowmCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);

                if( !isUplinkCollision && !isSomeSegInModel )
                {
                    isAdaptivePara = true;
                    break;
                }

            }
            upLinkScale = scale;
            if(!isTrunckCollision && !isUplinkCollision) //trunck 直接落地
            {
                bottomPointOut = trunckDowmGroudPoint;
                isVertical = true;
                isGroud = true;
                return CREATEVT_VERTICAL_TRUNK_SUC;
            }
            //这段逻辑需要推敲？？？海盗船上的螺旋小区域出现执行到此处添加支撑失败的问题
            //此处不做处理则会添加穿模支撑，如果是最低点那么createTree结束后的二次穿模检测会不做对最低点的检测，所以这类最低点穿模支撑会被加入。
            if(isSomeSegInModel || isUplinkCollision ) //trunck 的侧边 仍旧嵌入模型 ，或者uplink碰撞模型
            {
               // return CREATEVT_UPLINK_COLL_ISINSEGMENT;
            }
            //剩下的情况就是 !isUplinkCollision && !isSomeSegInModel && isTrunckCollision  ，因为 uplink 的缩小需要保留到后续的支撑生成中，所以 scale 需要保留

            //if(isTrunckCollision || isUplinkCollision ) //isSomeSegInModel 不能用于判断 heighestUplinkDownPos 点，因为这个点落入模型内部是允许的
            {
              //  return CREATEVT_UPLINK_COLL_ISINSEGMENT;
                //return false; //cone挨着模型太近，不能生成trunck
            }
        }
    }
    else //从 uplinkDown位置添加 verticalTrunck
    {
        port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isTrunckCollision = collisionCheckHelpler->checkConeCollision(trunckUpPoint,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
        if(!isTrunckCollision) //trunck 直接落地
        {
            bottomPointOut = trunckDowmGroudPoint;
            isVertical = true;
            isGroud = true;
            return CREATEVT_VERTICAL_TRUNK_SUC;
        }
        //比如竖直 trunck 挨着竖直墙壁很近时，自适应缩小后尝试能否直接落地，但这种缩小比例有限，太细小落地也不稳定，自适应缩小次数不能太多
        //碰撞模型，且圆筒侧边嵌入到了模型内部
        if(isTrunckCollision && isSomeSegInModel) //这种情况需要解决，探测一个合适的trunck,这个trunck 的上顶点可能是 uplink 的上顶点
        {
            //如果对于 不是从uplink顶部位置开始的，前面已经产生了 uplink，从这个uplinkDown 位置产生竖直trunck,这时缩小trunck比例，但实际上使用stick拐弯就不用缩小了。
            for(int i=0;i<autoAdjustNum1;i++) //尝试自适应比例缩小修正。  当心这个scale 影响到的是 uplink ，但却会影响整个竖直落地支撑，导致支撑主干细小
            {
                scale *= treeShrinkScale;
                isSomeSegInModel  =false;
                port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                isTrunckCollision = collisionCheckHelpler->checkConeCollision(trunckUpPoint,trunckUpCircleR*scale,trunckDowmGroudPoint,trunckDowmCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
                if( !(isTrunckCollision && isSomeSegInModel)) //使用交叉线段做碰撞检测后，isTrunckCollision==false，则一定有 isSomeSegInModel==false
                {
                    isAdaptivePara = true;
                    break;
                }

            }
            if(!isTrunckCollision) //trunck 直接落地
            {
                bottomPointOut = trunckDowmGroudPoint;
                isVertical = true;
                isGroud = true;
                return CREATEVT_VERTICAL_TRUNK_SUC;
            }
            else
            {
                scale  = 1.f; //自适应探测失败，后续探测底部最高点用不到这个scale，所以scale比列值恢复
            }
            if(isTrunckCollision && isSomeSegInModel) //如果碰撞，但仍旧嵌入模型侧边则作废这个支撑，否则如果没有嵌入侧边模型，只是圆筒底部碰撞模型，则进入后续流程生成支撑
            {
                return CREATEVT_TRUNCK_COLL_ISINSEGMENT;
                //return false; //cone挨着模型太近，不能生成trunck
            }
        }
    }


    //有可能防碰撞距离作用下，不能垂直落地，但做折弯落模型又出现模型上的落点找不到，不在搜索半径内，所以需要解决这个问题，搜索半径要能覆盖防碰撞距离。这个问题后面考虑优化。

    std::vector<Traits::Point> pointAroundDirVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    //此处的旋转搜索半径有待优化。
    //此处存在 downLinkMaxRolationR 比 fun_widdth（trunckUpCircleR，trunckDowmCircleR，antiCollision）小的问题，如此会导致可能支撑杆触碰模型。
    float downLinkMaxRolationR = std::sin(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)) * curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    // 如果downlink 太长，那么搜索范围只需要不发生模型碰撞即可，尽量做到支撑点能添加上的都添加上支撑，如果搜索范围太大，那么downLink的上方可能超出到 trunck的上顶点
    //可以按照downLink 的默认长度，但是不能固定底部的45的保障。
    downLinkMaxRolationR = std::min( downLinkMaxRolationR, biggerTrunckWidth+antiCollision );
    size_t intersect_id;
    size_t highestBotIntersectId;
    //Traits::Point straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    //Traits::Point highestBottom = straightBottom;
    float highestRadius = 0.f;
    //isHitTemp = collisionCheckHelpler->checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
   // if(isHitTemp)
    //{
       // straightBottom = intersect_pt;
       // highestBottom = straightBottom;
   // }
    bool isFindOtherHighest = false;
    float increaseR = 0.5;
    bool isSomeSegInModelTemp; //解决避开垂直方向的模型区域的方法，让射线倾斜，倾斜后底部中央会有 increaseR的半径区域无法在倾斜方式探测中覆盖，需要补充探测
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    Traits::Point highestBottomPre = straightBottom;
    //找出一个圆筒范围内的最高点，则认为这个圆筒不会与模型发生碰撞，除非是与竖直墙壁碰撞，这点会在后续做检测。
    while(true) //应对竖直的面片区域，通过不断的水涨船高计算得到竖直墙壁上的最高点。
    {
        bool isFindNewHighestTemp = false;
        for (auto r = downLinkMaxRolationR+TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit; r > 0; ) { //通过半径的不断收缩，圆柱光线与模型不断求交，找到下方交点最高处的位置
            if(r>2*TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit)
            {
                r -= TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit;
            }
            else
            {
                r -= 0.02f; //细节位置进行细微的变化，这样可以解决海贼王旗帜的缝隙位置的因为探测到错误的最高点而引起穿模的问题，同时细节宽度才进行细微探测可以不至于严重耽误速速
            }
            roundLineVec.clear();
            crossLineVec.clear();
            //Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            //Math3DHelper::getRoundAndCrossLine(trunckUpPoint,r,highestBottomPre,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec,crossLineVec);
            for (auto& seg : roundLineVec) { //此处需要改进，要注意trunckUpPoint特殊情况下实际上可以是 uplink点
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                //isHitTemp = collisionCheckHelpler->checkSegmentCollision(seg, intersect_pt,intersect_id,isSomeSegInModelTemp);
                isHitTemp = collisionCheckHelpler->checkSegmentCollisionFront(seg, intersect_pt,intersect_id); //这个函数因为缺乏误差控制，导致可能实际上在误差范围内实际没有射中正面，

                if (isHitTemp && intersect_pt[2] > highestBottom[2]
                    && intersect_pt[2] > highestBottomPre[2] + 0.1f) { // 0.1f 需要和原先笔直下落的落点产生一些高度差，那才有更换最高点的价值 ？？？0.1需要研究下这个参数值
                    Traits::Point dir = (intersect_pt - trunckUpPoint).normalized();
                    //这种情况会导致探测到的link斜向上相交超出到 trunck 的 trunckUpPoint点之上方，不允许
                    if(Math3DHelper::dotProduct(dir,  Traits::Point(0,0,-1)) < cos(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)))
                        continue;

                    highestBottom = intersect_pt;
                    highestBotIntersectId = intersect_id;
                    highestRadius = r;
                    isFindOtherHighest = true; //存在一种可能性： roundLineVec探测其他底部更高点时，从 uplink顶端生成圆环，顶端位置是模型的一个薄片，圆环起点向下打在薄片面片正面，再穿出薄片区域，这时因为首先相交面片正面，被误判为交点是更高的downlink落脚点，于是会引起后续出现 CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK 错误。当然也可能通过已经修正的uplink探测使得不会进入当前 downlink流程，后续再改进？？？？？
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


    if(!isFindOtherHighest) //没有找到其他更高的位置，则竖直方向落下的交点就是最高位置
    {
        bottomPointOut = highestBottom;
        isVertical = true;
        if(highestBottom[2] < 1e-4)
            isGroud = true;
        else
            isGroud = false;
        return CREATEVT_VERTICAL_TRUNK_SUC;
    }
    /*
    else //生成downlink
    {

        float trunckBottomJointZ45 = highestBottom[2] + highestRadius*std::tan(Math3DHelper::angleToRadian(45)); //highestBottom斜向上45度发出射线相交 trunck线
        float trunckBottomJointZ;
        bool needNextTry = false;
        //if(trunckBottomJointZ45 > (trunckUpPoint[2]-0.1)) //
        if(trunckBottomJointZ45 > (trunckUpPoint[2]-0.5)) //会导致一些支撑被过滤，慎重，考虑不改动此处。 此处后续需要考虑优化，当 downlink太长超出设置长度时该如何挽救让这种支撑生成。
        {
            float z ;
            {  //此处代码需要调整梳理
                if((trunckUpPoint[2] - highestBottom[2]) > 3.f)
                {
                    z= highestBottom[2] + 1.f;
                    trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], z};
                    Traits::Point bottomP;
                    float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
                    bool res = createDownLink(mesh,isDecreaseAntiCollision,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP); //探测一个 downlink
                    if(res)
                    {
                        bottomPointOut = bottomP;
                        isVertical = false;
                        isGroud = false;
                        return CREATEVT_VERTICAL_TRUNK_SUC;
                    }
                    else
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
                }
                else
                {
                    z =  (trunckUpPoint[2] + highestBottom[2]-0.1 )/2;
                    trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], z};
                    Traits::Point bottomP;
                    float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
                    bool res = createDownLink(mesh,isDecreaseAntiCollision,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP); //探测一个 downlink
                    if(res)
                    {
                        bottomPointOut = bottomP;
                        isVertical = false;
                        isGroud = false;
                        return CREATEVT_VERTICAL_TRUNK_SUC;
                    }
                    else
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
                }
            }

        }
        else
        {
            float z = trunckBottomJointZ45;
            bool isFindDownLink = false;
            while(z< (trunckUpPoint[2]-0.5))
            {
                Traits::Point downLinkUpP = {trunckUpPoint[0], trunckUpPoint[1], z};
                Traits::Point downLinkDir = downLinkUpP - highestBottom;
                downLinkDir = downLinkDir.normalized();
                bool isUpLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(true,highestBottom+ 1e-3*downLinkDir, supportDownLinkDownCircleR,downLinkUpP,trunckDowmCircleR,true,TreeSupportConfigMy::VERTICAL,antiCollision,TreeSupportConfigHelper::treeSupportConfig._createVerticalTrunckPort,0); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
                if(isUpLinkCollision)
                {
                    z += 1.f;
                }
                else
                {
                    isFindDownLink = true;
                    break;
                }

            }
            if(isFindDownLink)
            {
                trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], z};
                isVertical = false;
                isGroud = false;
                bottomPointOut = highestBottom;
                return CREATEVT_VERTICAL_TRUNK_SUC;
            }
            else //探测 downlink
            {
                z =  trunckBottomJointZ45;
                trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], z};
                Traits::Point bottomP;
                float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
                bool res = createDownLink(mesh,isDecreaseAntiCollision,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP); //探测一个 downlink
                if(res)
                {
                    bottomPointOut = bottomP;
                    isVertical = false;
                    isGroud = false;
                    return CREATEVT_VERTICAL_TRUNK_SUC;
                }
                else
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
            }
        }
    }

    */

    else //生成downlink
    {

        float trunckBottomJointZ45 = highestBottom[2] + highestRadius*std::tan(Math3DHelper::angleToRadian(45)); //highestBottom斜向上45度发出射线相交 trunck线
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
            Traits::Point bottomP;
            float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
            bool res = createDownLink(mesh,isDecreaseAntiCollision,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP); //探测一个 downlink
            if(res)
            {
                bottomPointOut = bottomP;
                isVertical = false;
                isGroud = false;
                return CREATEVT_VERTICAL_TRUNK_SUC;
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
                else //探测 downlink 失败后，可以改变 bottom斜向上的角度，45度可以改成更大的角度  （ trunckBottomJointZ45 <(trunckUpPoint[2]-0.1)  && trunckBottomJointZ45 > (trunckUpPoint[2]-0.5) ），这种情况再给一次尝试的机会
                {
                    needNextTry = true;
                }

            }
        }
        if( (trunckBottomJointZ45 < (trunckUpPoint[2]-0.5))|| needNextTry) // 至少有  （ trunckBottomJointZ45 <(trunckUpPoint[2]-0.1)
        {
            auto bottomJointUseDefaultLinkZ = highestBottom[2] + std::sqrt(std::pow(downLinkLen, 2.0f) - pow(highestRadius, 2.0f));
            if( bottomJointUseDefaultLinkZ >trunckBottomJointZ45 && bottomJointUseDefaultLinkZ < (trunckUpPoint[2]-0.1) )//使用默认的Downlink
            {
                OpenMesh::FaceHandle faceIntersect =  mesh.face_handle(highestBotIntersectId);
                Traits::Point fn = mesh.calc_face_normal(faceIntersect);
                Traits::Point trunckDownPointTemp = {trunckUpPoint[0], trunckUpPoint[1], bottomJointUseDefaultLinkZ };
                Traits::Point downLinkDir = trunckDownPointTemp - highestBottom;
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
                Traits::Point trunckDownPointTemp = {trunckUpPoint[0], trunckUpPoint[1], trunckBottomJointZ};
                float disTemp = Math3DHelper::distance(trunckDownPointTemp,highestBottom);
                float cosValue = (trunckBottomJointZ-highestBottom[2])/disTemp;
                float angleTemp1 = std::acos(cosValue)*180;
                float sinValue1 = std::sin(Math3DHelper::angleToRadian(angleTemp1));
                float angleSet = 3; //为何是 3角度？？  （highestBottom，trunckDownPointTemp）这个线段方向绕着 highestBottom 这个点下降 3个角度，达到微调效果，下降的高度就是 计算得到的height
                float angleTemp2 = 180 - angleTemp1 - angleSet;
                float sinValue2 = std::sin(Math3DHelper::angleToRadian(angleTemp2));
                float sinValue3 = std::sin(Math3DHelper::angleToRadian(angleSet));
                float height =  (disTemp/sinValue2)*sinValue3; //下降3度围成的三角形中，边长/对向角度正玄   保持三个边的这种值相同
                trunckBottomJointZ = trunckBottomJointZ - height;

            }
            trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], trunckBottomJointZ};
            isVertical = false;
            isGroud = false;
            bottomPointOut = highestBottom;
            return CREATEVT_VERTICAL_TRUNK_SUC;
        }
    }

    return CREATEVT_OTHER_FAILERROR;

}

int TreeSupportOneTreeHelper::createVerticalTrunckUpdate(MyMesh& mesh,int searchTreeTye,bool isDecreaseAntiCollision,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& trunckDownPointOut,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical,bool& isAdaptivePara,float& scale,float& upLinkScale)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    //int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    int port = TreeSupportConfigHelper::treeSupportConfig._createVerticalTrunckPort;
    float downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    float downLinkToFnMaxAngle = 90 - curConfig.configNew.downLinkToFaceMinAngle ;
    float supportUpLinkUpWidth = curConfig.configNew.supportUpLinkUpWidth;
    float supportUpLinkUpCircleR = supportUpLinkUpWidth * 0.5f;
    float uplinkLenPara = curConfig.configOld.supportParaBar.structure.connect.top.length;

    int autoAdjustNum3 = TreeSupportConfigHelper::treeSupportConfig._autoAdjustNum3;
    int autoAdjustNum1 = TreeSupportConfigHelper::treeSupportConfig._autoAdjustNum1;
    float treeShrinkScale = curConfig.configNew._treeShrinkScale;

    float supportDownLinkDownCircleR = curConfig.configNew.supportDownLinkDownWidth/2;
    float smallPillarEnlargeScale = TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale;
    float minDownlinkLen = 2.f;
    if(searchTreeTye==SEARCH_SMALL_PILLAR_TREE)
    {
        uplinkLenPara = curConfig.configNew._smallPillarWidth;
        biggerTrunckWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        trunckUpCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        trunckDowmCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
        minDownlinkLen =  curConfig.configNew._smallPillarWidth; //允许的最小downlink长度，该函数中没有用到这个变量
        downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;//允许的最大downlink长度
        supportUpLinkUpWidth = curConfig.configNew._smallPillarWidth *smallPillarEnlargeScale;
        supportUpLinkUpCircleR = supportUpLinkUpWidth * 0.5f;
        supportDownLinkDownCircleR = curConfig.configNew._smallPillarWidth/2 *smallPillarEnlargeScale;
    }
    else if(searchTreeTye==SEATCH_HALFUPLINK_TREE)
    {
        //treeShrinkScale = 0.7;
        uplinkLenPara = curConfig.configOld.supportParaBar.structure.connect.top.length *treeShrinkScale;
        biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth) *treeShrinkScale;
        trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 *treeShrinkScale;
        trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 *treeShrinkScale;
        minDownlinkLen =  2.f; //允许的最小downlink长度，该函数中没有用到这个变量
        downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;//允许的最大downlink长度
        supportUpLinkUpWidth = curConfig.configNew.supportUpLinkUpWidth *treeShrinkScale;
        supportUpLinkUpCircleR = supportUpLinkUpWidth * treeShrinkScale;
        supportDownLinkDownCircleR = curConfig.configNew.supportDownLinkDownWidth/2 *treeShrinkScale;
    }
    Traits::Point verticalDir(0,0,-1);

    scale = 1.f;
    upLinkScale = 1.f;
    isAdaptivePara = false;

    if(isFromUpLinkUp)
    {
        trunckUpPoint += 1e-3*verticalDir;
    }
    bool isHitTemp = false;
    Traits::Point intersect_pt;
    isHitTemp = collisionCheckHelpler->checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
    Traits::Point straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    Traits::Point highestBottom = straightBottom;
    if(isHitTemp)
    {
        straightBottom = intersect_pt;
        highestBottom = straightBottom;
    }

    Traits::Point trunckDowmGroudPoint(trunckUpPoint[0],trunckUpPoint[1],0);
    bool isSomeSegInModel  =false;
    bool isTrunckCollision ;
    bool isUplinkCollision ;
    if(isFromUpLinkUp)  //这两个  if else 没啥区别？？？，如果是 uplink 则需要其他检测方法,方法不准确会导致不合理的自适应缩小
    {
        //用最严格的方式但又能比使用直筒 trunckUpCircleR做uplink判断带来的误差小。
        float len1 = (float)trunckUpPoint[2]/3; //初始化假设为落地支撑，trunckUpPoint到地面高度的1/3 作为uplinklen
        if(isHitTemp)
        {
            len1 = Math3DHelper::distance(intersect_pt,trunckUpPoint)/3; //到模型交点的距离的 1/3 作为 uplinklen
        }
        float minUplinkLen = std::min(uplinkLenPara,len1);
        Traits::Point heighestUplinkDownPos(trunckUpPoint[0],trunckUpPoint[1],trunckUpPoint[2]-minUplinkLen);
        port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isUplinkCollision = collisionCheckHelpler->checkConeCollisionWithError(true,trunckUpPoint, supportUpLinkUpCircleR,heighestUplinkDownPos,trunckUpCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
        isTrunckCollision = collisionCheckHelpler->checkConeCollision(heighestUplinkDownPos,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
        if(!isUplinkCollision && !isTrunckCollision) //trunck 直接落地
        {
            bottomPointOut = trunckDowmGroudPoint;
            isVertical = true;
            isGroud = true;
            return CREATEVT_VERTICAL_TRUNK_SUC;
        }
        //如果 isUplinkCollision==true,或者 trunck部分侧边嵌入模型，则需要自适应
        if(isUplinkCollision || isSomeSegInModel ) //这种情况需要解决，探测一个合适的trunck,这个trunck 的上顶点可能是 uplink 的上顶点
        {
            int autoAdjustNumTemp = autoAdjustNum1; //小柱子可以考虑取消收缩功能
            if(supportTipAttr == LOWEST_VERT_POINT ) //局部最低点宁可多缩小几次也要保证尽可能产生支撑
            {
                autoAdjustNumTemp = autoAdjustNum1;
            }
            //如果对于 不是从uplink顶部位置开始的，前面已经产生了 uplink，从这个uplinkDown 位置产生竖直trunck,这时缩小trunck比例，但实际上使用stick拐弯就不用缩小了。
            for(int i=0;i<autoAdjustNumTemp;i++) //尝试自适应比例缩小修正。  当心这个scale 影响到的是 uplink ，但却会影响整个竖直落地支撑，导致支撑主干细小
            {
                scale *= treeShrinkScale;
                isSomeSegInModel  =false;
                port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                isUplinkCollision = collisionCheckHelpler->checkConeCollisionWithError(true,trunckUpPoint, supportUpLinkUpCircleR *scale,heighestUplinkDownPos,trunckUpCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
                isTrunckCollision = collisionCheckHelpler->checkConeCollision(heighestUplinkDownPos,trunckUpCircleR*scale,trunckDowmGroudPoint,trunckDowmCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);

                if( !isUplinkCollision && !isSomeSegInModel )
                {
                    isAdaptivePara = true;
                    break;
                }

            }
            upLinkScale = scale;
            if(!isTrunckCollision && !isUplinkCollision) //trunck 直接落地
            {
                bottomPointOut = trunckDowmGroudPoint;
                isVertical = true;
                isGroud = true;
                return CREATEVT_VERTICAL_TRUNK_SUC;
            }
            //这段逻辑需要推敲？？？海盗船上的螺旋小区域出现执行到此处添加支撑失败的问题
            //此处不做处理则会添加穿模支撑，如果是最低点那么createTree结束后的二次穿模检测会不做对最低点的检测，所以这类最低点穿模支撑会被加入。
            if(isSomeSegInModel || isUplinkCollision ) //trunck 的侧边 仍旧嵌入模型 ，或者uplink碰撞模型
            {
                // return CREATEVT_UPLINK_COLL_ISINSEGMENT;
            }
            //剩下的情况就是 !isUplinkCollision && !isSomeSegInModel && isTrunckCollision  ，因为 uplink 的缩小需要保留到后续的支撑生成中，所以 scale 需要保留

            //if(isTrunckCollision || isUplinkCollision ) //isSomeSegInModel 不能用于判断 heighestUplinkDownPos 点，因为这个点落入模型内部是允许的
            {
                //  return CREATEVT_UPLINK_COLL_ISINSEGMENT;
                //return false; //cone挨着模型太近，不能生成trunck
            }
        }
    }
    else //从 uplinkDown位置添加 verticalTrunck
    {
        port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        isTrunckCollision = collisionCheckHelpler->checkConeCollision(trunckUpPoint,trunckUpCircleR,trunckDowmGroudPoint,trunckDowmCircleR,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
        if(!isTrunckCollision) //trunck 直接落地
        {
            bottomPointOut = trunckDowmGroudPoint;
            isVertical = true;
            isGroud = true;
            return CREATEVT_VERTICAL_TRUNK_SUC;
        }
        //比如竖直 trunck 挨着竖直墙壁很近时，自适应缩小后尝试能否直接落地，但这种缩小比例有限，太细小落地也不稳定，自适应缩小次数不能太多
        //碰撞模型，且圆筒侧边嵌入到了模型内部
        if(isTrunckCollision && isSomeSegInModel) //这种情况需要解决，探测一个合适的trunck,这个trunck 的上顶点可能是 uplink 的上顶点
        {
            //如果对于 不是从uplink顶部位置开始的，前面已经产生了 uplink，从这个uplinkDown 位置产生竖直trunck,这时缩小trunck比例，但实际上使用stick拐弯就不用缩小了。
            for(int i=0;i<autoAdjustNum1;i++) //尝试自适应比例缩小修正。  当心这个scale 影响到的是 uplink ，但却会影响整个竖直落地支撑，导致支撑主干细小
            {
                scale *= treeShrinkScale;
                isSomeSegInModel  =false;
                port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                isTrunckCollision = collisionCheckHelpler->checkConeCollision(trunckUpPoint,trunckUpCircleR*scale,trunckDowmGroudPoint,trunckDowmCircleR*scale,isFromUpLinkUp, TreeSupportConfigMy::VERTICAL, antiCollision,port,isSomeSegInModel);
                if( !(isTrunckCollision && isSomeSegInModel)) //使用交叉线段做碰撞检测后，isTrunckCollision==false，则一定有 isSomeSegInModel==false
                {
                    isAdaptivePara = true;
                    break;
                }

            }
            if(!isTrunckCollision) //trunck 直接落地
            {
                bottomPointOut = trunckDowmGroudPoint;
                isVertical = true;
                isGroud = true;
                return CREATEVT_VERTICAL_TRUNK_SUC;
            }
            else
            {
                scale  = 1.f; //自适应探测失败，后续探测底部最高点用不到这个scale，所以scale比列值恢复
            }
            if(isTrunckCollision && isSomeSegInModel) //如果碰撞，但仍旧嵌入模型侧边则作废这个支撑，否则如果没有嵌入侧边模型，只是圆筒底部碰撞模型，则进入后续流程生成支撑
            {
                return CREATEVT_TRUNCK_COLL_ISINSEGMENT;
                //return false; //cone挨着模型太近，不能生成trunck
            }
        }
    }


    //有可能防碰撞距离作用下，不能垂直落地，但做折弯落模型又出现模型上的落点找不到，不在搜索半径内，所以需要解决这个问题，搜索半径要能覆盖防碰撞距离。这个问题后面考虑优化。

    std::vector<Traits::Point> pointAroundDirVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    //此处的旋转搜索半径有待优化。
    //此处存在 downLinkMaxRolationR 比 fun_widdth（trunckUpCircleR，trunckDowmCircleR，antiCollision）小的问题，如此会导致可能支撑杆触碰模型。
    float downLinkMaxRolationR = std::sin(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)) * curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    // 如果downlink 太长，那么搜索范围只需要不发生模型碰撞即可，尽量做到支撑点能添加上的都添加上支撑，如果搜索范围太大，那么downLink的上方可能超出到 trunck的上顶点
    //可以按照downLink 的默认长度，但是不能固定底部的45的保障。
    downLinkMaxRolationR = std::min( downLinkMaxRolationR, biggerTrunckWidth+antiCollision );
    size_t intersect_id;
    size_t highestBotIntersectId;
    //Traits::Point straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    //Traits::Point highestBottom = straightBottom;
    float highestRadius = 0.f;
    //isHitTemp = collisionCheckHelpler->checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
    // if(isHitTemp)
    //{
    // straightBottom = intersect_pt;
    // highestBottom = straightBottom;
    // }
    bool isFindOtherHighest = false;
    float increaseR = 0.5;
    bool isSomeSegInModelTemp; //解决避开垂直方向的模型区域的方法，让射线倾斜，倾斜后底部中央会有 increaseR的半径区域无法在倾斜方式探测中覆盖，需要补充探测
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    Traits::Point highestBottomPre = straightBottom;
    //找出一个圆筒范围内的最高点，则认为这个圆筒不会与模型发生碰撞，除非是与竖直墙壁碰撞，这点会在后续做检测。
    while(true) //应对竖直的面片区域，通过不断的水涨船高计算得到竖直墙壁上的最高点。
    {
        bool isFindNewHighestTemp = false;
        for (auto r = downLinkMaxRolationR+TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit; r > 0; ) { //通过半径的不断收缩，圆柱光线与模型不断求交，找到下方交点最高处的位置
            if(r>2*TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit)
            {
                r -= TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit;
            }
            else
            {
                r -= 0.02f; //细节位置进行细微的变化，这样可以解决海贼王旗帜的缝隙位置的因为探测到错误的最高点而引起穿模的问题，同时细节宽度才进行细微探测可以不至于严重耽误速速
            }
            roundLineVec.clear();
            crossLineVec.clear();
            //Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            //Math3DHelper::getRoundAndCrossLine(trunckUpPoint,r,highestBottomPre,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec,crossLineVec);
            for (auto& seg : roundLineVec) { //此处需要改进，要注意trunckUpPoint特殊情况下实际上可以是 uplink点
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                //isHitTemp = collisionCheckHelpler->checkSegmentCollision(seg, intersect_pt,intersect_id,isSomeSegInModelTemp);
                isHitTemp = collisionCheckHelpler->checkSegmentCollisionFront(seg, intersect_pt,intersect_id);

                if (isHitTemp && intersect_pt[2] > highestBottom[2]
                    && intersect_pt[2] > highestBottomPre[2] + 0.1f) { // 0.1f 需要和原先笔直下落的落点产生一些高度差，那才有更换最高点的价值 ？？？0.1需要研究下这个参数值
                    Traits::Point dir = (intersect_pt - trunckUpPoint).normalized();
                    //这种情况会导致探测到的link斜向上相交超出到 trunck 的 trunckUpPoint点之上方，不允许
                    if(Math3DHelper::dotProduct(dir,  Traits::Point(0,0,-1)) < cos(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)))
                        continue;

                    highestBottom = intersect_pt;
                    highestBotIntersectId = intersect_id;
                    highestRadius = r;
                    isFindOtherHighest = true; //存在一种可能性： roundLineVec探测其他底部更高点时，从 uplink顶端生成圆环，顶端位置是模型的一个薄片，圆环起点向下打在薄片面片正面，再穿出薄片区域，这时因为首先相交面片正面，被误判为交点是更高的downlink落脚点，于是会引起后续出现 CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK 错误。当然也可能通过已经修正的uplink探测使得不会进入当前 downlink流程，后续再改进？？？？？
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


    if(!isFindOtherHighest) //没有找到其他更高的位置，则竖直方向落下的交点就是最高位置
    {
        bottomPointOut = highestBottom;
        isVertical = true; //返回竖直的 vericalTrunk
        if(highestBottom[2] < 1e-4)
            isGroud = true;
        else
            isGroud = false;
        return CREATEVT_VERTICAL_TRUNK_SUC; //18913 tipid 运行到此处
    }

    else //生成downlink
    {

        float trunckBottomJointZ45 = highestBottom[2] + highestRadius*std::tan(Math3DHelper::angleToRadian(45)); //highestBottom斜向上45度发出射线相交 trunck线
        Traits::Point trunckBottomJointP45(trunckUpPoint[0],trunckUpPoint[1],trunckBottomJointZ45);
        float downLinkSeach45 = Math3DHelper::distance(highestBottom,trunckBottomJointP45);
        if(downLinkSeach45 < minDownlinkLen) //需要downlink 的 up点沿着 trunck 向上移动，移动到符合最小的 minDownLinkLen 长度
        {
            auto bottomJointUseDefaultLinkZ = highestBottom[2] + std::sqrt(std::pow(minDownlinkLen, 2.0f) - pow(highestRadius, 2.0f));
            if(bottomJointUseDefaultLinkZ > (trunckUpPoint[2]-0.5))
            {
                float z ;

                if((trunckUpPoint[2] - highestBottom[2]) > 3.f)
                    z= trunckUpPoint[2] - 1.f;
                else
                    z =  (trunckUpPoint[2] + highestBottom[2]-0.1 )/2;
                /*
                if ((trunckUpPoint[2] - highestBottom[2]) > 3.f)
                    z = trunckUpPoint[2] - 2.f;
                else
                    //z = trunckUpPoint[2] - (trunckUpPoint[2] - highestBottom[2]) * 3/4;
                    z = highestBottom[2];
                    */
                trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], z};
                Traits::Point bottomP;
                float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
                bool res = createDownLinkUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP); //探测一个 downlink
                if(res)
                {
                    bottomPointOut = bottomP;
                    isVertical = false;
                    isGroud = false;
                    return CREATEVT_VERTICAL_TRUNK_SUC;
                }
                else
                {
                    if(isFromUpLinkUp)
                    {
                        return CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK;
                    }
                    else
                    {
                        return CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK;

                    }
                }
            }
            else
            {
                //合理的downlink  此处可以再检测downlink的下接触与模型面片法向的 夹角是否在允许的阈值范围内，超出范围则也认为不合理
                trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], bottomJointUseDefaultLinkZ};
                isVertical = false;
                isGroud = false;
                bottomPointOut = highestBottom;
                return CREATEVT_VERTICAL_TRUNK_SUC;
            }
        }
        else
        {
            if(trunckBottomJointZ45 > (trunckUpPoint[2]-0.5))
            {
                float z ;
                if((trunckUpPoint[2] - highestBottom[2]) > 3.f)
                    z= trunckUpPoint[2] - 1.f;
                else
                    z =  (trunckUpPoint[2] + highestBottom[2]-0.1 )/2;
                trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], z};
                Traits::Point bottomP;
                float trunckLen = trunckUpPoint[2] - trunckDownPointOut[2];
                bool res = createDownLinkUpdate(mesh,searchTreeTye,isDecreaseAntiCollision,trunckDownPointOut,trunckLen,isAdaptivePara,scale,bottomP); //探测一个 downlink
                if(res)
                {
                    bottomPointOut = bottomP;
                    isVertical = false;
                    isGroud = false;
                    return CREATEVT_VERTICAL_TRUNK_SUC;
                }
                else
                {
                    if(isFromUpLinkUp)
                    {
                        return CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK;
                    }
                    else
                    {
                        return CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK;

                    }
                }
            }
            else
            {
                //合理的downlink
                trunckDownPointOut = {trunckUpPoint[0], trunckUpPoint[1], trunckBottomJointZ45};
                isVertical = false;
                isGroud = false;
                bottomPointOut = highestBottom;
                return CREATEVT_VERTICAL_TRUNK_SUC;
            }
        }



         }

    return CREATEVT_OTHER_FAILERROR;

}

bool TreeSupportOneTreeHelper::searchOneLineUplinkDownLink2(MyMesh& mesh,bool isDecreaseAntiCollision,const SupportTip& supportTip,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point upLinkUpP,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;


    Traits::Point verticalDir(0,0,-1);


    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    //int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    int port = TreeSupportConfigHelper::treeSupportConfig._createVerticalTrunckPort;
    float smallPillarHeight = curConfig.configNew._smallPillarHeight;
    float smallPillarWidth = curConfig.configNew._smallPillarWidth;
    float downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length; //界面上是允许的最长的downlink长度
    float minDownlinkLen = 2.f;
    float downLinkToFnMaxAngle = 90 - curConfig.configNew.downLinkToFaceMinAngle ;

    float supportDownLinkDownR = smallPillarWidth/2;
    float supportDownLinkUpCircleR  = smallPillarWidth/2;
    float supportUpLinkDownR = smallPillarWidth/2;
    float supportUpLinkUpCircleR  = smallPillarWidth/2;
    float createDownLinkToFaceMinAngle = TreeSupportConfigHelper::treeSupportConfig._createDownLinkToFaceMinAngle;
    float smallPillarEnlargeScale = TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale;

    float scaleTemp = 1.0f;

    Traits::Point verticalDown{0,0,-1};
    Traits::Point tipFn = mesh.calc_face_normal(mesh.face_handle(supportTip.faceId));
    Traits::Point dirSearchDowmP0 = upLinkUpP + tipFn*1.f;
    Traits::Point dirSearchDowmP1 = {upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]-1};

    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    std::vector<std::pair<Traits::Point,int>> tipVec;
    float localScal = 1.f;
    int maxAngle = 45; //75 丢失 高达.stl 丢失一根支撑，85时没有丢失;
    for(int k=0;k<2;k++) //自适应调整
    {
        //if(k==0)
          //  continue;
        Traits::Point dirSearchDowmP = dirSearchDowmP0;
        Traits::Point dirTemp = tipFn;
        if(k==0)
        {
            dirSearchDowmP = dirSearchDowmP0;
            dirTemp = tipFn;
        }
        else if(k==1)
        {
            dirSearchDowmP = dirSearchDowmP1;
            dirTemp = verticalDir;
        }
        tipVec.clear();
        //int angle = 45; //探测射线与竖直方向的夹角，从45度逐渐缩小探测圆周的半径
         //while(angle >=0)

        int angle = 0;
        while(angle <=maxAngle)

        {
            float aroundR = std::tan(Math3DHelper::angleToRadian(angle));
            roundLineVec.clear();
            //Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            //angle 45度开始收缩， roundLineVec 是 dirSearchDowmP 水平方向周围的点，与 upLinkUpP连接构成探测方向
           // Math3DHelper::getRoundLine(upLinkUpP,0,dirSearchDowmP,aroundR,dirTemp,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            Math3DHelper::getRoundLine(upLinkUpP, 0, dirSearchDowmP, aroundR, dirTemp, 60, roundLineVec);
            for (auto& seg : roundLineVec) {
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                Traits::Point segDir = seg.second - seg.first;
                segDir.normalize();
                float dotValueTemp = Math3DHelper::dotProduct(verticalDown,segDir);
                //if(dotValueTemp < std::cos(Math3DHelper::angleToRadian(80)))
                  //  continue;
                isFront = false;
                Traits::Point originalP = seg.first + segDir*0.001f;
                isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);

                if(isHitTemp)
                {
                    if(!isFront) //射中模型面片背面
                    {
                        Traits::Point intersect_ptSecond;
                        size_t intersect_idSecond;
                        float dis = Math3DHelper::distance(seg.first,intersect_pt);
                        if(dis<0.5f)
                        {
                            Traits::Point newOriginalP = intersect_pt + segDir*0.001f;
                            bool isFrontSecond = false;
                            bool isHitSecondTemp = collisionCheckHelpler->checkRayCollision(newOriginalP,segDir, intersect_ptSecond,intersect_idSecond,isFrontSecond);
                            if(isHitSecondTemp)
                            {
                                if(isFrontSecond) //这样上述的 射中模型背面且if(dis<0.5f) 的情况就认为是误差允许范围内的上接触性穿模
                                {
                                    OpenMesh::FaceHandle intersectFace = mesh.face_handle(intersect_idSecond);
                                    Traits::Point fn = mesh.calc_face_normal(intersectFace);
                                    Traits::Point segDirOpposite = -segDir;
                                    if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
                                    {
                                        //continue;
                                    }
                                    if(Math3DHelper::dotProduct(verticalDown,segDir) < std::cos(Math3DHelper::angleToRadian(75)))
                                    { //一截柱子的倾斜程度
                                        continue;
                                    }
                                    float dis = Math3DHelper::distance(seg.first,intersect_ptSecond);
                                    //if(dis < downLinkLen) // downLinkLen 这个长度怎么设置，允许的最大长度的downlink 吗？？  过去downlink 界面值是允许的最大长度。修改后成为允许的最小长度。为了兼容过去版本，最好增加downlink允许的最小和最大长度值。这个需要后续考虑清楚，做到兼容？？？
                                    if( dis < smallPillarHeight) //downlink 的最小长度，和最大长度之间的长度被允许   smallPillarHeight*2
                                    {
                                        port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                                        float smallPillarLen = Math3DHelper::distance(newOriginalP,intersect_ptSecond);
                                        Traits::Point uplinkDownP = newOriginalP + smallPillarLen*segDir/3;
                                        Traits::Point trunckDownP = newOriginalP + smallPillarLen*segDir/3*2;
                                        Traits::Point downLinkDownP = intersect_ptSecond - segDir*0.001f;
                                        bool res = collisionCheckHelpler->checkOneLineSupportCollisionWithError(newOriginalP, supportUpLinkUpCircleR,downLinkDownP,supportUpLinkUpCircleR,port,1.f,1.f,antiCollision);
                                        if(!res)
                                        {
                                            if(intersect_pt[2] < smallPillarWidth/2*1.1f) //贴底打印时防止一截支撑落在模型太接近平台的位置，那样会出现一截支撑有一点掉落在平台下方，比如 wangzuo.stl模型
                                                continue;
                                            bottomPointOut = intersect_pt;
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
                        else
                        {
                            continue;
                        }

                    }
                    else
                    {
                        OpenMesh::FaceHandle intersectFace = mesh.face_handle(intersect_id);
                        Traits::Point fn = mesh.calc_face_normal(intersectFace);
                        Traits::Point segDirOpposite = -segDir;
                        if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
                        {
                            //continue;
                        }
                        if(Math3DHelper::dotProduct(verticalDown,segDir) < std::cos(Math3DHelper::angleToRadian(75)))
                        { //一截柱子的倾斜程度
                            continue;
                        }
                        float dis = Math3DHelper::distance(seg.first,intersect_pt);
                        //if(dis < downLinkLen) // downLinkLen 这个长度怎么设置，允许的最大长度的downlink 吗？？  过去downlink 界面值是允许的最大长度。修改后成为允许的最小长度。为了兼容过去版本，最好增加downlink允许的最小和最大长度值。这个需要后续考虑清楚，做到兼容？？？
                        //dis > 0.001f * 3 实际调试发现存在 dis == 0.002f ，这样originalP与 downLinkDownP 会完全相同，导致checkOneLineSupportCollisionWithError中计算得到的方向向量为异常的0向量
                        if(  dis < smallPillarHeight) //downlink 的最小长度，和最大长度之间的长度被允许  高达.stl  这个模型丢失了这个支撑   smallPillarHeight*2
                        {
                            port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                            float smallPillarLen = Math3DHelper::distance(seg.first,intersect_pt);
                            Traits::Point uplinkDownP = seg.first + smallPillarLen*segDir/3;
                            Traits::Point trunckDownP = seg.first + smallPillarLen*segDir/3*2;
                            Traits::Point downLinkDownP = intersect_pt - segDir*0.001f;//originalP与 downLinkDownP 会完全相同，这种可以认为输入的两个端点重合，那么直接简单判定为穿模，不允许这种事情发生即可。
                            bool res = collisionCheckHelpler->checkOneLineSupportCollisionWithError(originalP, supportUpLinkUpCircleR,downLinkDownP,supportUpLinkUpCircleR,port,1.f,1.f,antiCollision);
                            if(!res )
                            {
                                if(intersect_pt[2] < smallPillarWidth/2*1.1f) //贴底打印时防止一截支撑落在模型太接近平台的位置，那样会出现一截支撑有一点掉落在平台下方，比如 wangzuo.stl模型
                                    continue;
                                bottomPointOut = intersect_pt;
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
            angle++;
            //angle--;
        }

        localScal /= 2.f;

    }

    return false;
}


bool TreeSupportOneTreeHelper::searchOneLineUplinkDownLink2Test(MyMesh& mesh,bool isDecreaseAntiCollision,const SupportTip& supportTip,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point upLinkUpP,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;


    Traits::Point verticalDir(0,0,-1);


    if(isDecreaseAntiCollision)
        antiCollision = 0.1;
    //int port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    int port = TreeSupportConfigHelper::treeSupportConfig._createVerticalTrunckPort;
    float smallPillarHeight = curConfig.configNew._smallPillarHeight;
    float smallPillarWidth = curConfig.configNew._smallPillarWidth;
    float downLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length; //界面上是允许的最长的downlink长度
    float minDownlinkLen = 2.f;
    float downLinkToFnMaxAngle = 90 - curConfig.configNew.downLinkToFaceMinAngle ;

    float supportDownLinkDownR = smallPillarWidth/2;
    float supportDownLinkUpCircleR  = smallPillarWidth/2;
    float createDownLinkToFaceMinAngle = TreeSupportConfigHelper::treeSupportConfig._createDownLinkToFaceMinAngle;
    float smallPillarEnlargeScale = TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale;

    float scaleTemp = 1.0f;

    Traits::Point verticalDown{0,0,-1};
    Traits::Point tipFn = mesh.calc_face_normal(mesh.face_handle(supportTip.faceId));
    Traits::Point dirSearchDowmP0 = upLinkUpP + tipFn*1.f;
    Traits::Point dirSearchDowmP1 = {upLinkUpP[0],upLinkUpP[1],upLinkUpP[2]-1};

    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    std::vector<std::pair<Traits::Point,int>> tipVec;
    float localScal = 1.f;
    for(int k=0;k<2;k++) //自适应调整
    {
        if(k==0)
            continue;
        Traits::Point dirSearchDowmP = dirSearchDowmP0;
        Traits::Point dirTemp = tipFn;
        if(k==0)
        {
            dirSearchDowmP = dirSearchDowmP0;
            dirTemp = tipFn;
        }
        else if(k==1)
        {
            dirSearchDowmP = dirSearchDowmP1;
            dirTemp = verticalDir;
        }
        tipVec.clear();
        int angle = 45; //探测射线与竖直方向的夹角，从45度逐渐缩小探测圆周的半径
         while(angle >=0)

        //int angle = 0;
        //while(angle <=45)

        {
            float aroundR = std::tan(Math3DHelper::angleToRadian(angle));
            roundLineVec.clear();
            //Math3DHelper::getRoundLine(trunckDownP,0,dirSearchDowmP,aroundR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            //angle 45度开始收缩， roundLineVec 是 dirSearchDowmP 水平方向周围的点，与 upLinkUpP连接构成探测方向
            Math3DHelper::getRoundLine(upLinkUpP,0,dirSearchDowmP,aroundR,dirTemp,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            for (auto& seg : roundLineVec) {
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                Traits::Point segDir = seg.second - seg.first;
                segDir.normalize();
                float dotValueTemp = Math3DHelper::dotProduct(verticalDown,segDir);
                //if(dotValueTemp < std::cos(Math3DHelper::angleToRadian(80)))
                  //  continue;
                isFront = false;
                isHitTemp = collisionCheckHelpler->checkRayCollision(seg.first,segDir, intersect_pt,intersect_id,isFront);

                if(isHitTemp)
                {
                    if(!isFront) //射中模型面片背面
                    {
                        continue;
                    }
                    else
                    {
                        OpenMesh::FaceHandle intersectFace = mesh.face_handle(intersect_id);
                        Traits::Point fn = mesh.calc_face_normal(intersectFace);
                        Traits::Point segDirOpposite = -segDir;
                        if(Math3DHelper::dotProduct(fn,segDirOpposite) < std::cos(Math3DHelper::angleToRadian(createDownLinkToFaceMinAngle))) //？？这个变量可调，法向与射线夹角超出 70度
                        {
                            continue;
                        }
                        float dis = Math3DHelper::distance(seg.first,intersect_pt);
                        //if(dis < downLinkLen) // downLinkLen 这个长度怎么设置，允许的最大长度的downlink 吗？？  过去downlink 界面值是允许的最大长度。修改后成为允许的最小长度。为了兼容过去版本，最好增加downlink允许的最小和最大长度值。这个需要后续考虑清楚，做到兼容？？？
                        if( dis < smallPillarHeight) //downlink 的最小长度，和最大长度之间的长度被允许
                        {
                            port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                            bool isDownLinkCollision = collisionCheckHelpler->checkConeDoubleCollisionWithError(false,intersect_pt+ 1e-3*segDirOpposite, supportDownLinkDownR*localScal,seg.first,supportDownLinkUpCircleR*localScal,true,TreeSupportConfigMy::ROLATION_PERPENDICULAR_45,antiCollision,port); //upLinkUpP+ 1e-3*linkDir 防止upLinkUpP周围点落在面片上，那样就成了正面相交到模型上。
                            if(true || !isDownLinkCollision)
                            {
                                bottomPointOut = intersect_pt;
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
            //angle++;
            angle--;
        }

        localScal /= 2.f;

    }

    return false;
}

//探测一条线形式的小柱子支撑
bool TreeSupportOneTreeHelper::searchOneLineUplinkDownLink(MyMesh& mesh,bool isDecreaseAntiCollision,SupportTipAttr supportTipAttr,bool isFromUpLinkUp,Traits::Point trunckUpPoint,Traits::Point& bottomPointOut,bool& isGroud, bool& isVertical)
{
    return false;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);
    float trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2;
    float trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    if(isDecreaseAntiCollision)
        antiCollision = 0.1;


    Traits::Point verticalDir(0,0,-1);

    if(isFromUpLinkUp)
    {
        trunckUpPoint += 1e-3*verticalDir;
    }
    bool isHitTemp = false;
    Traits::Point intersect_pt;
    isHitTemp = collisionCheckHelpler->checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
    Traits::Point straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    Traits::Point highestBottom = straightBottom;
    if(isHitTemp)
    {
        straightBottom = intersect_pt;
        highestBottom = straightBottom;
    }

    //有可能防碰撞距离作用下，不能垂直落地，但做折弯落模型又出现模型上的落点找不到，不在搜索半径内，所以需要解决这个问题，搜索半径要能覆盖防碰撞距离。这个问题后面考虑优化。

    std::vector<Traits::Point> pointAroundDirVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    //此处的旋转搜索半径有待优化。
    //此处存在 downLinkMaxRolationR 比 fun_widdth（trunckUpCircleR，trunckDowmCircleR，antiCollision）小的问题，如此会导致可能支撑杆触碰模型。
    float downLinkMaxRolationR = std::sin(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)) * curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    // 如果downlink 太长，那么搜索范围只需要不发生模型碰撞即可，尽量做到支撑点能添加上的都添加上支撑，如果搜索范围太大，那么downLink的上方可能超出到 trunck的上顶点
    //可以按照downLink 的默认长度，但是不能固定底部的45的保障。
    downLinkMaxRolationR = std::min( downLinkMaxRolationR, biggerTrunckWidth+antiCollision );
    size_t intersect_id;
    size_t highestBotIntersectId;
    //Traits::Point straightBottom(trunckUpPoint[0],trunckUpPoint[1],0);
    //Traits::Point highestBottom = straightBottom;
    float highestRadius = 0.f;
    //isHitTemp = collisionCheckHelpler->checkRayCollision(trunckUpPoint,verticalDir,intersect_pt);
    // if(isHitTemp)
    //{
    // straightBottom = intersect_pt;
    // highestBottom = straightBottom;
    // }
    bool isFindOtherHighest = false;
    float increaseR = 0.5;
    bool isSomeSegInModelTemp; //解决避开垂直方向的模型区域的方法，让射线倾斜，倾斜后底部中央会有 increaseR的半径区域无法在倾斜方式探测中覆盖，需要补充探测
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    Traits::Point highestBottomPre = straightBottom;
    //找出一个圆筒范围内的最高点，则认为这个圆筒不会与模型发生碰撞，除非是与竖直墙壁碰撞，这点会在后续做检测。
    while(true) //应对竖直的面片区域，通过不断的水涨船高计算得到竖直墙壁上的最高点。
    {
        bool isFindNewHighestTemp = false;
        for (auto r = downLinkMaxRolationR+TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit; r > 0; ) { //通过半径的不断收缩，圆柱光线与模型不断求交，找到下方交点最高处的位置
            if(r>2*TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit)
            {
                r -= TreeSupportConfigHelper::treeSupportConfig._bottomLinkSearchUnit;
            }
            else
            {
                r -= 0.02f; //细节位置进行细微的变化，这样可以解决海贼王旗帜的缝隙位置的因为探测到错误的最高点而引起穿模的问题，同时细节宽度才进行细微探测可以不至于严重耽误速速
            }
            roundLineVec.clear();
            crossLineVec.clear();
            //Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
            Math3DHelper::getRoundLine(trunckUpPoint,r,straightBottom,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum,roundLineVec);
            //Math3DHelper::getRoundAndCrossLine(trunckUpPoint,r,highestBottomPre,r,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec,crossLineVec);
            for (auto& seg : roundLineVec) { //此处需要改进，要注意trunckUpPoint特殊情况下实际上可以是 uplink点
                //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                //isHitTemp = collisionCheckHelpler->checkSegmentCollision(seg, intersect_pt,intersect_id,isSomeSegInModelTemp);
                isHitTemp = collisionCheckHelpler->checkSegmentCollisionFront(seg, intersect_pt,intersect_id);

                if (isHitTemp && intersect_pt[2] > highestBottom[2]
                    && intersect_pt[2] > highestBottomPre[2] + 0.1f) { // 0.1f 需要和原先笔直下落的落点产生一些高度差，那才有更换最高点的价值 ？？？0.1需要研究下这个参数值
                    Traits::Point dir = (intersect_pt - trunckUpPoint).normalized();
                    //这种情况会导致探测到的link斜向上相交超出到 trunck 的 trunckUpPoint点之上方，不允许
                    if(Math3DHelper::dotProduct(dir,  Traits::Point(0,0,-1)) < cos(Math3DHelper::angleToRadian(curConfig.configNew._downLinkMaxDegrees)))
                        continue;

                    highestBottom = intersect_pt;
                    highestBotIntersectId = intersect_id;
                    highestRadius = r;
                    isFindOtherHighest = true; //存在一种可能性： roundLineVec探测其他底部更高点时，从 uplink顶端生成圆环，顶端位置是模型的一个薄片，圆环起点向下打在薄片面片正面，再穿出薄片区域，这时因为首先相交面片正面，被误判为交点是更高的downlink落脚点，于是会引起后续出现 CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK 错误。当然也可能通过已经修正的uplink探测使得不会进入当前 downlink流程，后续再改进？？？？？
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


    if(!isFindOtherHighest) //没有找到其他更高的位置，则竖直方向落下的交点就是最高位置
    {
        bottomPointOut = highestBottom;
        isVertical = true; //返回竖直的 vericalTrunk
        if(highestBottom[2] < 1e-4)
            isGroud = true;
        else
            isGroud = false;

    }

    else //生成downlink
    {
        bottomPointOut = highestBottom;
        isVertical = false;
        if(highestBottom[2] < 1e-4)
            isGroud = true;
        else
            isGroud = false;
    }
    return true;

}
//需要考虑如何分配部件的策略.
bool TreeSupportOneTreeHelper::getOneLineUplinkDownLink(const SupportTip& supportTip,Traits::Point upLinkUpP,Traits::Point bottomPoint, bool isGround, bool isVertical,OriginalTreeDataMy& treeData)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length;
    float supportDownLinkLength = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    float treeDownBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height ;
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);

    treeData.tipNormal = supportTip.normnal;
    isGround = false;
    if(isGround)
    {
        Traits::Point middleP = (upLinkUpP + bottomPoint) / 2;
        treeData.treeAttr = RETROGRADE;
        treeData.isGroundTree = true;
        treeData.isHasStick = false;
        treeData.bottomP = bottomPoint;
        treeData.trunckDowmP = middleP;
        treeData.trunckUpP = treeData.trunckDowmP;
        treeData.upLinkDownP = treeData.trunckUpP;
        treeData.upLinkUpP = upLinkUpP;
    }
    else if(!isVertical) //落模型，底部downLink发生折弯
    {
        Traits::Point middleP = (upLinkUpP+bottomPoint)/2;
        treeData.treeAttr = RETROGRADE;
        treeData.isGroundTree = false;
        treeData.isHasStick = false;
        treeData.bottomP = bottomPoint;
        treeData.trunckDowmP = middleP;
        treeData.trunckUpP = treeData.trunckDowmP;
        treeData.upLinkDownP = treeData.trunckUpP;
        treeData.upLinkUpP = upLinkUpP;
    }
    else //落模型，底部downLink没有发生折弯
    {
        Traits::Point middleP = (upLinkUpP+bottomPoint)/2;
        treeData.treeAttr = RETROGRADE;
        treeData.isGroundTree = false;
        treeData.isHasStick = false;
        treeData.bottomP = bottomPoint;
        treeData.trunckDowmP = middleP;
        treeData.trunckUpP = treeData.trunckDowmP;
        treeData.upLinkDownP = treeData.trunckUpP;
        treeData.upLinkUpP = upLinkUpP;

    }


    return true;
}

//从 upLinkUpP 位置直接生成竖直向下的支撑，
bool TreeSupportOneTreeHelper::getOriginalTreeDataBeforeLinkCal(const SupportTip& supportTip,Traits::Point upLinkUpP,Traits::Point bottomPoint,Traits::Point trunckDownPoint, bool isGround, bool isVertical,OriginalTreeDataMy& treeData)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length;
    float supportDownLinkLength = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    float treeDownBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height ;
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);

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
                //落地面支撑没有downlink，不需要与 supportDownLinkLength 做比较
                //解决 车底电控箱.STL 模型对于落地手动支撑出现退化现象的bug 解决
                //treeData.treeAttr = RETROGRADE;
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
            treeData.bottomP = bottomPoint; //此处有可能导致uplink 太短，从而uplinkDowm 位置的关节球体穿模风险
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

// 垂直的杆子，则传入的数据中trunckDownPoint 是无效的，这个需要根据平台连接的高度去计算得到
// isVertical true时
bool TreeSupportOneTreeHelper::getOriginalTreeDataAfterLinkCal(const SupportTip& supportTip, Traits::Point upLinkUpP,Traits::Point upLinkDownP,Traits::Point bottomPoint,Traits::Point trunckDownPoint,bool isGround, bool isVertical,OriginalTreeDataMy& treeData)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportUpLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length;
    float supportDownLinkLength = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    float treeDownBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height ;
    float biggerTrunckWidth = std::max(curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth,curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth);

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
            //treeData.trunckUpP = {upLinkUpP[0],upLinkUpP[1],upLinkDownP[2]}; //这是老的写法，代码上看着有错误，需要后期调试验证
            treeData.trunckUpP = {upLinkDownP[0],upLinkDownP[1],upLinkDownP[2]};
            treeData.upLinkDownP = treeData.trunckUpP;
            treeData.upLinkUpP = upLinkUpP;
            if(Math3DHelper::distance(treeData.bottomP,treeData.trunckDowmP) < (supportDownLinkLength-0.01))
            {
                //落地面支撑没有downlink，不需要与 supportDownLinkLength 做比较
                //解决 车底电控箱.STL 模型对于落地手动支撑出现退化现象的bug 解决
                //treeData.treeAttr = RETROGRADE;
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
void TreeSupportOneTreeHelper::testIdNode()
{
    return ;
    std::lock_guard<std::mutex> locker(*m_supportLibMutexPtr);
    int s=0;
    int size = (*m_idToNodeMapPtr).size();
    int sizeUpdate = size;
    for(auto& nodeEle:(*m_idToNodeMapPtr))
    {
        if(nodeEle.second == nullptr)
            s++;
    }

    for(auto& treeTempTEle:(*m_idToTreeMapPtr) )
    {
        {
            //test
            int s=0;
            TreeMy* treeTempT = treeTempTEle.second;  //在线程不安全的情况下，treeTempT 此行代码可以值为 0x0,但调试器中可以看到不为0
            //if(res == CREATETREE_SUC)
            {
                if((*m_idToNodeMapPtr).find( treeTempT->bottomPointVec[0]->nodeId) == (*m_idToNodeMapPtr).end()  )
                {
                    s++;
                }
                //else if((*m_idToNodeMapPtr)[treeTempT->bottomPointVec[0]->nodeId] == NULL) // 存在一种可能，执行到此处时，m_idToNodeMapPtr 中在其他地方写入了元素，key值已经有了，但value值还是默认的0x0，这是执行 (*m_idToNodeMapPtr)[treeTempT->bottomPointVec[0]->nodeId] 则会向其中写入 0x0,然后导致其他地方写入失败，最终导致 (*m_idToNodeMapPtr)[treeTempT->bottomPointVec[0]->nodeId] 存放的值最终为 0x0
                {
                    s++;
                }
                sizeUpdate = (*m_idToNodeMapPtr).size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if((*m_idToNodeMapPtr).find( treeTempT->jointPointVec[0]->nodeId) == (*m_idToNodeMapPtr).end()  )
                {
                    s++;
                }
                //else if((*m_idToNodeMapPtr)[treeTempT->jointPointVec[0]->nodeId] == NULL)
                {
                    s++;
                }
                sizeUpdate = (*m_idToNodeMapPtr).size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if((*m_idToNodeMapPtr).find( treeTempT->stickNode->nodeId) == (*m_idToNodeMapPtr).end()  )
                {
                    s++;
                }
                //else if((*m_idToNodeMapPtr)[treeTempT->stickNode->nodeId] == NULL)
                {
                    s++;
                }
                sizeUpdate = (*m_idToNodeMapPtr).size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if((*m_idToNodeMapPtr).find( treeTempT->stickNode->childNodeList[0]->nodeId) == (*m_idToNodeMapPtr).end()  )
                {
                    s++;
                }
                //else if((*m_idToNodeMapPtr)[treeTempT->stickNode->childNodeList[0]->nodeId] == NULL)
                {
                    s++;
                }
                sizeUpdate = (*m_idToNodeMapPtr).size();
                if(sizeUpdate != size)
                {
                    size = size;
                }
                if(treeTempT->isHasStick)
                {
                    if((*m_idToNodeMapPtr).find( treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId) == (*m_idToNodeMapPtr).end()  )
                    {
                        s++;
                    }
                    //else if((*m_idToNodeMapPtr)[treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId] == NULL)
                    {
                        s++;
                    }
                    sizeUpdate = (*m_idToNodeMapPtr).size();
                    if(sizeUpdate != size)
                    {
                        size = size;
                    }
                }
            }
        }
    }

/*
    for(auto& nodeEle:(*m_idToNodeMapLibTestPtr))
    {
        if(nodeEle.second == nullptr)
            s++;
    }

    for(auto& treeTempTEle:(*m_idToTreeMapPtr) )
    {
        {
            //test
            int s=0;
            TreeMy* treeTempT = treeTempTEle.second;
            //if(res == CREATETREE_SUC)
            {
                if((*m_idToNodeMapLibTestPtr).find( treeTempT->bottomPointVec[0]->nodeId) == (*m_idToNodeMapLibTestPtr).end()  )
                {
                    s++;
                }
                else if((*m_idToNodeMapLibTestPtr)[treeTempT->bottomPointVec[0]->nodeId] == NULL)
                {
                    s++;
                }
                if((*m_idToNodeMapLibTestPtr).find( treeTempT->jointPointVec[0]->nodeId) == (*m_idToNodeMapLibTestPtr).end()  )
                {
                    s++;
                }
                else if((*m_idToNodeMapLibTestPtr)[treeTempT->jointPointVec[0]->nodeId] == NULL)
                {
                    s++;
                }
                if((*m_idToNodeMapLibTestPtr).find( treeTempT->stickNode->nodeId) == (*m_idToNodeMapLibTestPtr).end()  )
                {
                    s++;
                }
                else if((*m_idToNodeMapLibTestPtr)[treeTempT->stickNode->nodeId] == NULL)
                {
                    s++;
                }
                if((*m_idToNodeMapLibTestPtr).find( treeTempT->stickNode->childNodeList[0]->nodeId) == (*m_idToNodeMapLibTestPtr).end()  )
                {
                    s++;
                }
                else if((*m_idToNodeMapLibTestPtr)[treeTempT->stickNode->childNodeList[0]->nodeId] == NULL)
                {
                    s++;
                }
                if(treeTempT->isHasStick)
                {
                    if((*m_idToNodeMapLibTestPtr).find( treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId) == (*m_idToNodeMapLibTestPtr).end()  )
                    {
                        s++;
                    }
                    else if((*m_idToNodeMapLibTestPtr)[treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId] == NULL)
                    {
                        s++;
                    }
                }
            }
        }
    }


    for(auto& nodeEle:(m_idToNodeMapTest2))
    {
        if(nodeEle.second == nullptr)
            s++;
    }

    for(auto& treeTempTEle:(*m_idToTreeMapPtr) )
    {
        {
            //test
            int s=0;
            TreeMy* treeTempT = treeTempTEle.second;
            //if(res == CREATETREE_SUC)
            {
                if((m_idToNodeMapTest2).find( treeTempT->bottomPointVec[0]->nodeId) == (m_idToNodeMapTest2).end()  )
                {
                    s++;
                }
                else if((m_idToNodeMapTest2)[treeTempT->bottomPointVec[0]->nodeId] == NULL)
                {
                    s++;
                }
                if((m_idToNodeMapTest2).find( treeTempT->jointPointVec[0]->nodeId) == (m_idToNodeMapTest2).end()  )
                {
                    s++;
                }
                else if((m_idToNodeMapTest2)[treeTempT->jointPointVec[0]->nodeId] == NULL)
                {
                    s++;
                }
                if((m_idToNodeMapTest2).find( treeTempT->stickNode->nodeId) == (m_idToNodeMapTest2).end()  )
                {
                    s++;
                }
                else if((m_idToNodeMapTest2)[treeTempT->stickNode->nodeId] == NULL)
                {
                    s++;
                }
                if((m_idToNodeMapTest2).find( treeTempT->stickNode->childNodeList[0]->nodeId) == (m_idToNodeMapTest2).end()  )
                {
                    s++;
                }
                else if((m_idToNodeMapTest2)[treeTempT->stickNode->childNodeList[0]->nodeId] == NULL)
                {
                    s++;
                }
                if(treeTempT->isHasStick)
                {
                    if((m_idToNodeMapTest2).find( treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId) == (m_idToNodeMapTest2).end()  )
                    {
                        s++;
                    }
                    else if((m_idToNodeMapTest2)[treeTempT->stickNode->childNodeList[0]->childNodeList[0]->nodeId] == NULL)
                    {
                        s++;
                    }
                }
            }
        }
    }
*/

}

bool TreeSupportOneTreeHelper::allocationTreeMemory(OriginalTreeDataMy& treeDataOut,TreeMy*& tree,bool isNeedSave)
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
        tree->configId = TreeSupportConfigHelper::getCurConfigId();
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
        if(isNeedSave)
        {
            leaf->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            jointStart->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            jointEnd->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            bottom->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            tree->treeId = TreeSupportConfigHelper::getNodeAndTreeID();
        }
        else
        {
            leaf->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            link->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            jointStart->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            jointEnd->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            bottom->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            tree->treeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
        }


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
        {

            if(isNeedSave)
            {
                std::lock_guard<std::mutex> locker(*m_supportLibMutexPtr);
                (*m_idToNodeMapPtr)[leaf->nodeId] = leaf;
                 (*m_idToNodeMapPtr)[link->nodeId] = link;
                (*m_idToNodeMapPtr)[jointStart->nodeId] = jointStart;
                (*m_idToNodeMapPtr)[jointEnd->nodeId] = jointEnd;
                (*m_idToNodeMapPtr)[bottom->nodeId] = bottom;
                (*m_idToTreeMapPtr)[tree->treeId] = tree;
            }

        }
    }
    else
    {
        NodeMy* leaf = new NodeMy();
        NodeMy* jointStart = new NodeMy(); //jointStart 可以直接关联leaf，没有树枝的情况
        NodeMy* jointEnd = new NodeMy();
        NodeMy* bottom = new NodeMy();
        //TreeMy* tree = new TreeMy();
        tree = new TreeMy();
        tree->configId = TreeSupportConfigHelper::getCurConfigId();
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
        if(isNeedSave)
        {
            leaf->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            jointStart->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            jointEnd->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            bottom->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            tree->treeId = TreeSupportConfigHelper::getNodeAndTreeID();
        }
        else
        {
            leaf->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            jointStart->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            jointEnd->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            bottom->nodeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
            tree->treeId = TreeSupportConfigHelper::getNodeAndTreeTempID();
        }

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
        {
            if(isNeedSave)
            {
                std::lock_guard<std::mutex> locker(*m_supportLibMutexPtr);
                (*m_idToNodeMapPtr)[leaf->nodeId] = leaf;
                (*m_idToNodeMapPtr)[jointStart->nodeId] = jointStart;
                (*m_idToNodeMapPtr)[jointEnd->nodeId] = jointEnd;
                (*m_idToNodeMapPtr)[bottom->nodeId] = bottom;
                (*m_idToTreeMapPtr)[tree->treeId] = tree;
            }

        }
    }

    return true;
}


bool TreeSupportOneTreeHelper::checkVerticalTrunckCollision(MyMesh& mesh,bool isDecreaseAntiCollision,TreeMy*& tree,DrawTreePara& para,int& type,Traits::Point& newBottomPt)
{
    if(tree->treeAttr == RETROGRADE && tree->treeChildAttr == RETROGRADE_LINE) //一截支撑不做二次检测，直接认为二次检测没有穿模
        return false;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    float treeHeight = tree->leafNodeVec[0]->point[2] - tree->bottomPointVec[0]->point[2];
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //用于碰撞检测的圆分割没有做到统一，这样会有误差上引起的错误
    int stickSearchPort = TreeSupportConfigHelper::treeSupportConfig._stickSearchPort;
    if(isDecreaseAntiCollision)
    {
        antiCollision = 0.1;
    }
    if(tree->supportTip.attr== LOWEST_VERT_POINT)
    {
        std::vector<Traits::Point> pointAroundVerticalVec;
        Traits::Point verticalDownP(0,0,-1);
        Traits::Point tipPoint = tree->supportTip.point + 1e-3*verticalDownP;
        float lengthShort = 0.02f; //0.1f //修改缝隙的参数阈值，解决 Klee_torso.stl 模型头发位置最低点的支撑在此处被过滤的问题
        Traits::Point tipPointDown = tipPoint+ lengthShort*verticalDownP;
        /*
        bool isFront = false;
        Traits::Point intersect_pt;
        size_t intersect_id; //TreeSupportConfigHelper::treeSupportConfig._stickSearchPort
        Math3DHelper::getRoundPointVec(tipPoint,Traits::Point(0,0,-1), 0.1 , 360 ,pointAroundVerticalVec);
        for(auto& originalPTemp:pointAroundVerticalVec)
        {
            bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalPTemp,Traits::Point(0,0,-1), intersect_pt,intersect_id,isFront);
            if(isHitTemp)
            {
                if(!isFront)  //接近躲在模型内部的最低点
                {
                    return true;
                }
                else
                {
                    float dis = Math3DHelper::distance(intersect_pt,originalPTemp);
                    if(dis<0.1)
                    {
                        return true; //缝隙中的最低点
                    }
                }
            }

        }
*/
        bool isSomeSegInModel = false;
        float widthError = 0.05f; //修改缝隙的参数阈值，解决 Klee_torso.stl 模型头发位置最低点的支撑在此处被过滤的问题
        //bool isColl = collisionCheckHelpler->checkConeCollisionWithError(true,tipPoint,  widthError,tipPointDown, widthError, false,TreeSupportConfigMy::VERTICAL,0, TreeSupportConfigHelper::treeSupportConfig._stickSearchPort, isSomeSegInModel,0);
        bool isColl = collisionCheckHelpler->checkConeCollisionWithError(true,tipPoint,  widthError,tipPointDown, widthError, false,TreeSupportConfigMy::VERTICAL,0, TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum, isSomeSegInModel,0);
        if(isColl)//躲在缝隙中的最低点支撑，舍弃，不是缝隙中的则即便穿模也保留，但这不是最佳处理效果，最好是可以挪动，或者重新生成tree并让最低点的uplink探测误差加大。
            return true;
    }
    else
    {
        /*  //最低性质的小柱子 也做穿模检测，后期自适应调整形态
        if(tree->isSmallPillar && (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) //局部最低性质的小柱子直接不做二次检测，悬垂区域的小柱子会做二次检测
        {
            return false;
        }
        */
    }

    //if(!tree->isGroundTree) //防止竖直杆周围有垂直墙壁，在之前的寻找最高点时无法与垂直墙壁相交，存在无法避障风险，此处补充碰撞检测
    if(true) //修改为  落地支撑和非落地支撑都做这个校验
    {


        bool isHitTemp;
        std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
        std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
        std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVecWithNoErr;
        std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVecWithNoErr;
        Traits::Point trunckUpPoint = tree->stickNode->point;
        Traits::Point bottomPoint = tree->bottomPointVec[0]->point;//1e-1 这个数值导致了不合理的支撑过滤，需要检查？？？？
        //存在斜坡，1e-3抬升这些微小距离后仍然会有碰撞。
        //Traits::Point  highestBottomCenter{trunckUpPoint[0],trunckUpPoint[1],bottomPoint[2]+1e-3}; //1e-1 这个数值是在之前生成verticlTrunck时探测最高点写的误差，
        // Traits::Point  highestBottomCenter{trunckUpPoint[0],trunckUpPoint[1],bottomPoint[2]};
        Traits::Point  trunckDowmCenter{trunckUpPoint[0],trunckUpPoint[1],tree->jointPointVec[0]->point[2]};
        Traits::Point verticalDir(0,0,-1);
        Traits::Point intersect_pt;
        bool isSomeSegInModelTemp;
        //对生成的trunck 和底部的 downLink 做碰撞检测，对于退化型的碰撞检测的参数需要动态计算。
        roundLineVec.clear();
        crossLineVec.clear();
        roundLineVecWithNoErr.clear();
        crossLineVecWithNoErr.clear(); //求交线全部在roundLineVec roundLineVecWithNoErr 中
        /* //以前为何要用 std::max(para.trunckDowmCircleR,para.trunckUpCircleR)？？
        float collR = std::max(para.trunckDowmCircleR,para.trunckUpCircleR) + antiCollision; //trunck的碰撞检测，带防碰撞距离的
        //Math3DHelper::getRoundAndCrossLine(tree->stickNode->point,collR,trunckDowmCenter,collR,verticalDir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec,crossLineVec);
        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        Math3DHelper::getRoundAndCrossLine(tree->stickNode->point,collR,trunckDowmCenter,collR,verticalDir,checkCollPort,roundLineVec,crossLineVec);
        float collRWithNoErr = std::max(para.trunckDowmCircleR,para.trunckUpCircleR);//trunck的碰撞检测，没有防碰撞距离的
        Math3DHelper::getRoundAndCrossLine(tree->stickNode->point,collRWithNoErr,trunckDowmCenter,collRWithNoErr,verticalDir,checkCollPort,roundLineVecWithNoErr,crossLineVecWithNoErr);
        */
        //采用以下方案后需要留意会不会引发穿模，目前逻辑上看着是不会的。
        //para.trunckDowmCircleR 设置得比较大，用以下方法不会穿模，但用std::max(para.trunckDowmCircleR,para.trunckUpCircleR) 会穿模，为何以前取最大值？？
        float trunckUpCollR = para.trunckUpCircleR + antiCollision;
        float trunckDownCollR = para.trunckDowmCircleR + antiCollision;
        checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
        Math3DHelper::getRoundAndCrossLine(tree->stickNode->point,trunckUpCollR,trunckDowmCenter,trunckDownCollR,verticalDir,checkCollPort,roundLineVec,crossLineVec);
        float trunckUpCollRWithNoErr = para.trunckUpCircleR;//trunck的碰撞检测，没有防碰撞距离的
        float trunckDownCollRWithNoErr = para.trunckDowmCircleR;//trunck的碰撞检测，没有防碰撞距离的
        Math3DHelper::getRoundAndCrossLine(tree->stickNode->point,trunckUpCollRWithNoErr,trunckDowmCenter,trunckDownCollRWithNoErr,verticalDir,checkCollPort,roundLineVecWithNoErr,crossLineVecWithNoErr);

        //test
        /*
        std::vector<QVector3D> pointVec;
        std::vector<QVector3D> centerLineVec;
        for(auto& line:roundLineVec)
        {
            for(int i=0;i<5;i++)
            {
                Traits::Point p = line.first + (line.second - line.first)*float(i)/4;
                pointVec.emplace_back(p[0],p[1],p[2]);
            }
        }
        for(int i=0;i<10;i++)
        {
            Traits::Point p = trunckDowmCenter + (tree->stickNode->point - trunckDowmCenter)*float(i)/9;
            centerLineVec.emplace_back(p[0],p[1],p[2]);
        }
        //MeshCommonArg::writePoints( centerLineVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\checkVerticalTrunckCollision_centerLine.obj");
        //MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\checkVerticalTrunckCollision_checkCone.obj");
        */

        if(tree->isGroundTree) //落地支撑不做误差范围内的碰撞检测，检测到trunck碰撞立即退出，落地支撑的这类穿模也不用对支撑调整位置，直接过滤掉
        {
            for (auto& seg : roundLineVecWithNoErr) {
                isHitTemp = collisionCheckHelpler->checkSegmentCollisionWithError(seg,1e-4, intersect_pt,isSomeSegInModelTemp);
                if(isHitTemp)//因为模型有退化的情况，所以不能用默认的参数设置去做碰撞检测
                {
                    type = 12; //落地支撑，且不带防碰撞的trunck 检测出现穿模
                    return true;
                }
            }
        }
        if(treeHeight>2.0f && !tree->isGroundTree) //短小支撑可能是落在海贼王的缝隙中，treeHeight <2.f 的情况则不用做这种无防撞距离的穿模检测
        {
            for (auto& seg : roundLineVecWithNoErr) {
                isHitTemp = collisionCheckHelpler->checkSegmentCollisionWithError(seg,1e-4, intersect_pt,isSomeSegInModelTemp);
                if(isHitTemp)
                {
                    type = 2; //落模型支撑，且不带防碰撞的trunck 检测出现穿模
                    return true;
                }
            }
        }
        for (auto& seg : roundLineVec) {
             isHitTemp = collisionCheckHelpler->checkSegmentCollisionWithError(seg,antiCollision, intersect_pt,isSomeSegInModelTemp);
            if(isHitTemp)//因为模型有退化的情况，所以不能用默认的参数设置去做碰撞检测
            {
                type = 0; //落模型支撑，带防碰撞的trunck 检测出现穿模
                if(tree->isGroundTree)
                {
                    type = 10; //落地支撑，带防碰撞的trunck 检测出现穿模
                }
                return true;
            }
        }
        roundLineVec.clear();
        crossLineVec.clear();
        roundLineVecWithNoErr.clear();
        crossLineVecWithNoErr.clear();
        Traits::Point downLinkDir = tree->bottomPointVec[0]->point - tree->jointPointVec[0]->point;
        downLinkDir = downLinkDir.normalize();
        Traits::Point bottomPointTemp = tree->bottomPointVec[0]->point - 1e-3*downLinkDir; //tree->bottomPointVec[0]->point 落在模型表面，需要上抬一点距离

        std::pair<Traits::Point,Traits::Point> seg = {tree->jointPointVec[0]->point,bottomPointTemp};
        isHitTemp = collisionCheckHelpler->checkSegmentCollision(seg, intersect_pt,isSomeSegInModelTemp); //底座或者downlink 的检测，为何是线段检测而不是柱体检测？？？这段的检测目的认为只要拿到新的downlink的落脚点即可以避开downlin穿模，当时参照自由女神模型中出现的downlink插入到模型内部比较深的位置
        if(isHitTemp)
        {
            type = 1; //落模型支撑的 downlink 穿模
            if(tree->isGroundTree)
            {
                type = 11; //落低支撑的 底座穿模，底座挨到了旁边的模型
            }
            newBottomPt = intersect_pt;
            return true;
        }
    }

    return false;
}

