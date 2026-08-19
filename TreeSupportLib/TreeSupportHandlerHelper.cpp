
#include "TreeSupportHandlerHelper.h"
#include "TreeSupportConfigHelper.h"
#include "Utils/CustomUtils.h"
//#include <Qt3DCore/QQuaternion>
#include "qquaternion.h"
///////////////生成支撑

void writePoint(QVector3D p)
{

    std::vector<QVector3D> pointVec;
    pointVec.push_back(p);
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\Point.obj";
    MeshCommonArg::writePoints( pointVec,path.toStdString());

}

//预览模式需要加入，变量保存方面需要特殊处理？？？
bool TreeSupportHandlerHelper::oneTreeMergeByHandle(TreeMy* oneTree,OneStepRecord& oneStepRecord,TreeMy*& mergeToTreeSearch,  bool isPreview)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort; //此处会引起自由女生支撑缺少，在第一层位置处，后续需要鼠标点击支撑得到支撑ID 打印输出的功能。
    float supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2;
    float supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    int maxBranchNum = curConfig.configOld.supportParaBar.structure.bar.brunch.maxBrunchNum;
    float mergeTreeSearchAroundR = TreeSupportConfigHelper::treeSupportConfig._mergeTreeSearchAroundR;
    float _connectTreeSearchR = TreeSupportConfigHelper::treeSupportConfig._connectTreeSearchR;
    float stickMaxHorizontalLength = curConfig.configNew._stickMaxHorizontalLength;
    float groundTreeMinMergeTrunckHight = curConfig.configNew.groundTreeMinMergeTrunckHight;
    //groundTreeMinMergeTrunckHight = 5.f; //调试的高度

    mergeTreeSearchAroundR *= 2;

    Traits::Point newSupportTip =  oneTree->leafNodeVec[0]->point;

    float mergePosOffsetDis = TreeSupportConfigHelper::treeSupportConfig._mergePosOffsetDis;

    std::vector<TreeMy*> treeVec;
    for(auto& treeTemp:(*m_idToTreeMapPtr))
    {
        if(treeTemp.second == NULL)
            continue;
        if(treeTemp.second->isValid && !treeTemp.second->isReinForceSingleTree && !treeTemp.second->isHalfTree) //半树因为没有上半部分的支撑点，所以也不能用于排斥作用
        {
            treeVec.push_back(treeTemp.second);
        }
    }

    std::vector<DrawTreePara> drawTreeParaVec;
    for(auto& tree:treeVec)
    {
        DrawTreePara para;
        //drawHelperPtr->calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,true,para);
        drawHelperPtr->calDrawtreeParaUpdate(tree, tree->configId, tree->isAdaptivePara, tree->wholeScale, true, para);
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

    Vector centerP;
    centerP[0] =newSupportTip[0];
    centerP[1] = newSupportTip[1];
    centerP[2] = newSupportTip[2];
    float rSq = _connectTreeSearchR*_connectTreeSearchR; //这个值不该写死
    kdtree.radiusSearch(centerP,rSq,indexDistances);
    Traits::Point centerTrunckUpP = oneTree->stickNode->point;
    Traits::Point centerTrunckDowmP = oneTree->jointPointVec[0]->point;
    int cnt = 0;
    //寻找一颗条件允许归并上去的树
    std::vector<TreeMy*> groundTreeVec;
    std::vector<TreeMy*> modelTreeVec;
    for(int k=0;k<indexDistances.size();k++)
    {
        if(treeVec[indexDistances[k].first]->treeId == oneTree->treeId)
            continue;
        if(treeVec[indexDistances[k].first]->isGroundTree)
        {
            if(treeVec[indexDistances[k].first]->stickNode->point[2] < groundTreeMinMergeTrunckHight)
            {
                continue;
            }
            else
            {
                groundTreeVec.push_back(treeVec[indexDistances[k].first]);

            }
        }
        else
            modelTreeVec.push_back(treeVec[indexDistances[k].first]);
    }
    bool isFindMergeTree = false;
    //TreeMy* mergeToTreeSearch = nullptr; //寻找要归并的树
    mergeToTreeSearch = nullptr; //寻找要归并的树
    Traits::Point oneTreeStickNodeP = oneTree->stickNode->point;
    Traits::Point verticlUpDir(0,0,1);
    DrawTreePara centerTreePara;
    drawHelperPtr->calDrawtreeParaUpdate(oneTree,oneTree->configId,oneTree->isAdaptivePara,oneTree->wholeScale,true,centerTreePara);

    for(auto& groundTreeTemp:groundTreeVec) //优先归并到周围的落平台的树上，归并到落模型树上的情况可以不考虑
    {
        Traits::Point searchTreeStickNodeP = groundTreeTemp->stickNode->point;
        Traits::Point dir = oneTreeStickNodeP - searchTreeStickNodeP;
        dir.normalize();
        float cosTemp = Math3DHelper::dotProduct(dir,verticlUpDir);
        if(cosTemp < std::cos(Math3DHelper::angleToRadian(45))) //不能归并到这个树上，角度不允许
        {
            continue;
        }
        double horizontalDis = Math3DHelper::distanceInXY( oneTree->leafNodeVec[0]->pre->point,groundTreeTemp->jointPointVec[0]->point);
        if(horizontalDis > stickMaxHorizontalLength)//水平方向到支撑杆的距离超出了允许的stick的最大长度，这个变量作为阈值不合理，存在问题，需求上是锚点到主干的水平距离而不是stick的水平距离
        {
            continue;
        }
        DrawTreePara paraTemp;
        drawHelperPtr->calDrawtreeParaUpdate(groundTreeTemp,groundTreeTemp->configId,groundTreeTemp->isAdaptivePara,groundTreeTemp->wholeScale,true,paraTemp);
        if(paraTemp.trunckUpCircleR < centerTreePara.trunckUpCircleR) // paraTemp 模型上的支撑， centerTreePara 手动添加的新支撑
        {
            continue;
        }
        if(!groundTreeTemp->isMergeFrom && !groundTreeTemp->isMergeTo)//独立支撑
        {
            if(maxBranchNum>1) //最大允许归并数量至少要为 1，否则如果设置值是 1 ，那么不允许做归并
                mergeToTreeSearch = groundTreeTemp;
        }
        else
        {

            if(groundTreeTemp->isMergeFrom) //周围归并树，找到中央支撑树，判断中央支撑树的分叉数量有没有到达阈值
            {
                int mergeToTreeId = groundTreeTemp->mergeToTreeId;
                int brunchNum=0;
                for(auto& treeTemp:treeVec)
                {
                    if(treeTemp->mergeToTreeId == mergeToTreeId)
                        brunchNum++;
                }
                brunchNum++; //中央支撑的分叉也要统计一次
                if(brunchNum < maxBranchNum)
                    mergeToTreeSearch = (*m_idToTreeMapPtr)[groundTreeTemp->mergeToTreeId];
            }
            else if(groundTreeTemp->isMergeTo) //中央支撑树
            {
                int brunchNum=0;
                for(auto& treeTemp:treeVec)
                {
                    if(treeTemp->mergeToTreeId == groundTreeTemp->treeId)
                        brunchNum++;
                }
                brunchNum++; //中央支撑的分叉也要统计一次
                if(brunchNum < maxBranchNum)
                    mergeToTreeSearch = groundTreeTemp;
            }
        }
        if(mergeToTreeSearch !=nullptr) //可能上述找到的 groundTree的允许归并的树已经数量上满额了，不能再归并了
        {
            //找到可以承载归并的树 mergeToTreeSearch，尝试做归并，并做碰撞检测
            Traits::Point upLinkDownP = oneTree->leafNodeVec[0]->pre->point;
            Traits::Point mergePosTemp = mergeToTreeSearch->stickNode->point;
            float scale = oneTree->isAdaptivePara ? oneTree->upLinkScale : 1.f;
            checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
            bool isColl = collisionCheckHelplerPtr->checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
            if(isColl)
            {
                continue;
            }
            isFindMergeTree = true;
            break;
        }

    }
    if(!isFindMergeTree)
    {
        for(auto& modelTreeTemp:modelTreeVec) //从落模型上的支撑中查找
        {
            Traits::Point searchTreeStickNodeP = modelTreeTemp->stickNode->point;
            Traits::Point dir = oneTreeStickNodeP - searchTreeStickNodeP;
            dir.normalize();
            float cosTemp = Math3DHelper::dotProduct(dir,verticlUpDir);
            if(cosTemp < std::cos(Math3DHelper::angleToRadian(45))) //不能归并到这个树上，角度不允许
            {
                continue;
            }
            double horizontalDis = Math3DHelper::distanceInXY( oneTree->leafNodeVec[0]->pre->point,modelTreeTemp->jointPointVec[0]->point);
            if(horizontalDis > stickMaxHorizontalLength)//水平方向到支撑杆的距离超出了允许的stick的最大长度，这个变量作为阈值不合理，存在问题，需求上是锚点到主干的水平距离而不是stick的水平距离
                continue;
            DrawTreePara paraTemp;
            drawHelperPtr->calDrawtreeParaUpdate(modelTreeTemp,modelTreeTemp->configId,modelTreeTemp->isAdaptivePara,modelTreeTemp->wholeScale,true,paraTemp);
            if(paraTemp.trunckUpCircleR < centerTreePara.trunckUpCircleR) // paraTemp 模型上的支撑， centerTreePara 手动添加的新支撑
            {
                continue;
            }
            if(!modelTreeTemp->isMergeFrom && !modelTreeTemp->isMergeTo)//独立支撑
            {
                mergeToTreeSearch = modelTreeTemp;
            }
            else
            {

                if(modelTreeTemp->isMergeFrom) //周围归并树，找到中央支撑树，判断中央支撑树的分叉数量有没有到达阈值
                {
                    int mergeToTreeId = modelTreeTemp->mergeToTreeId;
                    int brunchNum=0;
                    for(auto& treeTemp:treeVec)
                    {
                        if(treeTemp->mergeToTreeId == mergeToTreeId)
                            brunchNum++;
                    }
                    brunchNum++; //中央支撑的分叉也要统计一次
                    if(brunchNum < maxBranchNum)
                        mergeToTreeSearch = (*m_idToTreeMapPtr)[modelTreeTemp->mergeToTreeId];
                }
                else if(modelTreeTemp->isMergeTo) //中央支撑树
                {
                    int brunchNum=0;
                    for(auto& treeTemp:treeVec)
                    {
                        if(treeTemp->mergeToTreeId == modelTreeTemp->treeId)
                            brunchNum++;
                    }
                    brunchNum++; //中央支撑的分叉也要统计一次
                    if(brunchNum < maxBranchNum)
                        mergeToTreeSearch = modelTreeTemp;
                }
            }
            if(mergeToTreeSearch !=nullptr) //可能上述找到的 groundTree的允许归并的树已经数量上满额了，不能再归并了
            {
                //找到可以承载归并的树 mergeToTreeSearch，尝试做归并，并做碰撞检测
                Traits::Point upLinkDownP = oneTree->leafNodeVec[0]->pre->point;
                Traits::Point mergePosTemp = mergeToTreeSearch->stickNode->point;
                float scale = oneTree->isAdaptivePara ? oneTree->upLinkScale : 1.f;
                checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
                bool isColl = collisionCheckHelplerPtr->checkConeCollision(upLinkDownP, supportUpLinkDownCircleR*scale,mergePosTemp,supportStickDownCircleR*scale,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                if(isColl)
                {
                    continue;
                }
                isFindMergeTree = true;
                break;
            }

        }

    }
    if(isFindMergeTree)
    {
        Traits::Point mergePos = mergeToTreeSearch->stickNode->point;
        if(oneTree->isHasStick)
        {
            oneTree->stickNode->point = mergePos;
            oneTree->jointPointVec[0]->point = mergeToTreeSearch->jointPointVec[0]->point;
            oneTree->bottomPointVec[0]->point = mergeToTreeSearch->bottomPointVec[0]->point;
            oneTree->isGroundTree = mergeToTreeSearch->isGroundTree;
        }
        else
        {
            Traits::Point upLinkDownP = oneTree->leafNodeVec[0]->pre->point;
            NodeMy* link = new NodeMy();
            link->childNodeList.push_back(oneTree->leafNodeVec[0]);
            oneTree->leafNodeVec[0]->pre = link;
            link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            link->treeId = oneTree->treeId;
            link->attr = LINK_NODE;
            link->point = oneTree->stickNode->point;
            link->pre = oneTree->stickNode;
            oneTree->stickNode->childNodeList[0] = link; //sticknode 到 linknode 之间就是 stick
            oneTree->stickNode->point = mergePos;
            oneTree->isHasStick = true;
            if(!isPreview)
            {
                (*m_idToNodeMapPtr)[link->nodeId] = link;
            }
            oneTree->jointPointVec[0]->point = mergeToTreeSearch->jointPointVec[0]->point;
            oneTree->bottomPointVec[0]->point = mergeToTreeSearch->bottomPointVec[0]->point;
            oneTree->isGroundTree = mergeToTreeSearch->isGroundTree;

        }
        oneTree->mergeToTreeId = mergeToTreeSearch->treeId;
        oneTree->isMergeFrom = true;
        oneTree->isMergeTo= false;
        if(!isPreview)
        {
            TreeRecord* mergeToTreeSearchPreRecord  = redoUndoHelperPtr->exchangeToTreeRecordData(mergeToTreeSearch);
            oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(mergeToTreeSearchPreRecord,DATA_MODIFY);
            mergeToTreeSearch->isMergeFrom = false;
            mergeToTreeSearch->isMergeTo = true;
        }
    }
    else
    {
        return false; //没有进行归并，后续onetree当做独立的树
    }
    return true;
}
//先不做出预览效果，预览效果对速度要求太快，可以点点击生成，不合适再调整或者删除，预览效果需要用到临时存储
//这个函数没有更新 tree中的 connnet 连接关系，需要维护这个 connect ,另外不要搞混淆 connect 与merge
bool TreeSupportHandlerHelper::oneTreeConnectByHandle(TreeMy* oneTree,std::vector<std::tuple<int,Traits::Point,int,Traits::Point>>& crossBarDataVec)
{
    std::vector<TreeMy*> treeVec;
    std::map<int,int> connectNumMap;
    for(auto& ele:(*m_idToTreeMapPtr))
    {
        if(ele.second == NULL)
            continue;
        connectNumMap[ele.second->treeId] = 0;
    }
    //此处统计merge归并数量没有任何意义，是需要计算支撑之间的连接关系，而不是归并关系
    //此处需要重写？？？？？
    for(auto& ele:(*m_idToTreeMapPtr)) //耽误速度，可以预先准备这个数据
    {
        if(ele.second == NULL)
            continue;
        if(ele.second->isReinForceSingleTree)
            continue; //暂时不支持与单根支撑加强支撑做 connnet连接
        if(ele.second->isValid && ele.second->treeId != oneTree->treeId) //oneTree创建时已经加入到了 idToTreeMap 中
        {
            if(ele.second->isMergeFrom && !ele.second->isMergeTo)//归并树中的mergefrom树
            {
                //connectNumMap[ele.second->mergeToTreeId]++; //统计中央支撑树的归并数量
            }
            else
            {
                connectNumMap[ele.second->treeId] = ele.second->connectTreeSet.size();
                treeVec.push_back(ele.second);
            }
        }
    }
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._trimTrunckPort;
    float startHeight  = curConfig.configOld.supportParaBar.structure.cross.startHeight;
    float angle  = curConfig.configOld.supportParaBar.structure.cross.angle;
    float interval  = curConfig.configOld.supportParaBar.structure.cross.interval;
    float crossBarR  = curConfig.configOld.supportParaBar.structure.cross.width/2;
    float antiCollision = curConfig.configOld.supportParaBar.noSupportOffset;
    float _connectTreeSearchR = TreeSupportConfigHelper::treeSupportConfig._connectTreeSearchR;
    int maxConnectNum = TreeSupportConfigHelper::treeSupportConfig._maxConnectNum;

    //std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    for(int i=0;i<treeVec.size();i++) //需要动态新增节点，更新 KD 树
    {
        KdTree::Point kdp ;
        kdp.x = treeVec[i]->stickNode->point[0];
        kdp.y = treeVec[i]->stickNode->point[1];
        kdp.z = 0;
        pointCloud.pts.push_back(kdp);
    }
    KdTree::PointCloud pointCloudCopy = pointCloud; //可以对 pointCloudCopy做随机处理
    std::vector<bool> beConnectedFlagVec;
    beConnectedFlagVec.resize(pointCloud.pts.size(),false);
    kdtree.buildIndex(pointCloud);

    {
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] = oneTree->stickNode->point[0];
        centerP[1] = oneTree->stickNode->point[1];
        centerP[2] = 0;
        float rSq = _connectTreeSearchR*_connectTreeSearchR;
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        Traits::Point centerTrunckUpP = oneTree->stickNode->point;
        Traits::Point centerTrunckDowmP = oneTree->jointPointVec[0]->point;
        int cnt = 0;
        for(int k=0;k<indexDistances.size();k++)
        {
            int searchIndex = (int)indexDistances[k].first;
            int connectCnt = connectNumMap[ treeVec[searchIndex]->treeId];
            if( connectCnt >=maxConnectNum) //一根支撑不超过 4次连接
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
            //std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVecTemp;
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
                bool isColl = collisionCheckHelplerPtr->checkConeCollision(line.first, crossBarR,line.second,crossBarR,false,TreeSupportConfigMy::PERPENDICULAR,antiCollision,checkCollPort);
                if(!isColl)
                {
                    crossBarDataVec.emplace_back(oneTree->treeId,line.first,treeVec[searchIndex]->treeId,line.second);
                }
            }

            //if(crossBarDataVecTemp.size()>0)
            {
                // std::copy(crossBarDataVecTemp.begin(),crossBarDataVecTemp.end(), std::back_inserter(crossBarDataVec) );
                //connectNumVec[searchIndex]++;
                //connectNumVec[centerTreeIndex]++;
                break; //走到这要么加上了 cross,要么没法加creoss，都退出
            }
        }
    }




    return true;
}
bool TreeSupportHandlerHelper::addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList,CrossBarEntityListImf& crossBarEntityListImf)
{

    //start_timer();
    if(!isPreview)
    {
        isPreview = isPreview;
    }
    if((*m_idToTreeMapPtr).find(startTreeId) == (*m_idToTreeMapPtr).end())
        return false;
    if((*m_idToTreeMapPtr).find(endTreeId) == (*m_idToTreeMapPtr).end())
        return false;
    TreeMy* startTree = (*m_idToTreeMapPtr)[startTreeId];
    TreeMy* endTree = (*m_idToTreeMapPtr)[endTreeId];
    if(startTree==NULL)
        return false;
    if(endTree==NULL)
        return false;
    Traits::Point startTreeTrunckDownP = startTree->jointPointVec[0]->point;
    Traits::Point endTreeTrunckDownP = endTree->jointPointVec[0]->point;
    CrossBarMy* crossBar = new CrossBarMy();
    std::map<int,CrossBarMy*> idToCrossBarMapTemp;
    OneStepRecord oneStepRecord;
    PreAfterDataRecord preAfterDataRecord;

    crossBar->configId = TreeSupportConfigHelper::getCurConfigId();
    if(isPreview)
    {
        crossBar->id = TreeSupportConfigHelper::getNodeAndTreeTempID();
    }
    else
    {
        crossBar->id = TreeSupportConfigHelper::getNodeAndTreeID();
    }
    crossBar->startTreeId =startTreeId;
    crossBar->startPoint = {(float)startTreeTrunckDownP[0],(float)startTreeTrunckDownP[1],startPoint[2]};
    crossBar->endTreeId = endTreeId;
    crossBar->endPoint ={(float)endTreeTrunckDownP[0],(float)endTreeTrunckDownP[1],endPoint[2]};
    crossBar->isValid = true;
    if(isPreview)
    {
        idToCrossBarMapTemp[crossBar->id] = crossBar;
    }
    else
    {
        idToCrossBarMapTemp[crossBar->id] = crossBar;
        (*m_idToCrossBarMapPtr)[crossBar->id] = crossBar;
        preAfterDataRecord.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
        preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));
        redoUndoHelperPtr->pushBackOneStep(oneStepRecord);
    }
    drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
    //drawHelperPtr->writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");
    if(isPreview)
    {
        //释放内存
        for(auto& ele:idToCrossBarMapTemp)
        {
            delete ele.second;
        }
    }
    //end_timer("TreeSupportHandlerHelper::addCrossBarByHandle");
    return true;
}

bool TreeSupportHandlerHelper::calSupportTipAtrr(int faceId,SupportTipAttr& attr,SupportTipAttr& childAttr)
{
    //假定的是鼠标点击无论如何也不可能刚好点击到最低点或最低线上，只会落在它们的周围
    OpenMesh::FaceHandle faceSearch(faceId);
    for(auto& faceSet:m_modelPtr->m_lowestVertToRangeFaceMap)
    {
        for(auto& face:faceSet.second)
        {
            if(faceSearch == face)
            {
                attr = LOWEST_VERT_AROUND_POINT;
                childAttr = LOWEST_VERT_AROUND_POINT;
                return true;
            }
        }
    }
    for(auto& ele:m_modelPtr->m_lowestLinesToRangeFaceMap)
    {
        for(auto& vecEle:ele.second)
        {
            for(auto& face:vecEle.second)
            {
                if(faceSearch == face)
                {
                    attr = LOWEST_LINE_AROUND_POINT;
                    childAttr = LOWEST_LINE_AROUND_POINT;
                    return true;
                }
            }

        }
    }
    for(auto& eleVec:m_modelPtr->m_supportLowestFaceVV)
    {
        for(auto& face:eleVec)
        {
            if(faceSearch == face)
            {
                attr = LOWEST_FACE_POINT;
                childAttr = LOWEST_FACE_POINT_NoImpendency; //默认非悬空最低面
                return true;
            }
        }
    }
    for(auto& eleVec:m_modelPtr->m_supportFaceVV)
    {
        for(auto& face:eleVec)
        {
            if(faceSearch == face)
            {
                attr = SUPPORT_FACE_POINT;
                childAttr = SUPPORT_FACE_POINT;
                return true;
            }
        }
    }
    attr = INIT_SUPPORT_TIP_ARR;
    childAttr = INIT_SUPPORT_TIP_ARR;
    return false;
}

bool TreeSupportHandlerHelper::addTreeByHandleUpdate(bool isPreview, QVector3D point, int faceIndex, GeomTrianglesType meshType, AnycubicSupport::OneTreeCreateHandleEntity& oneTreeCreateHandleEntityOut,OneTreeCreateHandleEntityImf& oneTreeCreateHandleEntityImfOut)
{
    //start_timer();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;

    TreeEntity& supportTreeTriOut = oneTreeCreateHandleEntityOut.treeEntity;
    CrossBarEntityList& crossBarEntityList = oneTreeCreateHandleEntityOut.crossBarEntityList;
    TreeEntityImf& supportTreeTriImfOut = oneTreeCreateHandleEntityImfOut.treeEntity;
    CrossBarEntityListImf& crossBarEntityListImf = oneTreeCreateHandleEntityImfOut.crossBarEntityList;

    OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));
    if(!isPreview)
    {
        isPreview = isPreview;
    }
    if((*m_triIndexToFaceIDMapSPtr).find(meshType) == (*m_triIndexToFaceIDMapSPtr).end())
    {
        return false;
    }
    if((*m_triIndexToFaceIDMapSPtr)[meshType].find(faceIndex) == (*m_triIndexToFaceIDMapSPtr)[meshType].end())
    {
        return false;
    }
    std::map<int,CrossBarMy*> idToCrossBarMapTemp;
    MyMesh& mesh = (*m_meshMapPtr)[meshType];
    int faceId = (*m_triIndexToFaceIDMapSPtr)[meshType][faceIndex];
    OpenMesh::FaceHandle face = mesh.face_handle(faceId);
    /*
    if(mesh.texture_index(face) == UP_FACE_INDEX) //点击了朝上的面片
    {
        return false;
    }

    if(!face.is_valid())
        return false;
*/
    Traits::Point fn = mesh.calc_face_normal(face);
    Traits::Point verticalN(0,0,-1);
    double dotValue = Math3DHelper::dotProduct(fn,verticalN);
    if(dotValue < -0.01) // 这个数值与客户端提供的误差保持一致，以前是 <0 ,但竖直面片可能用户看着竖直，但实际上面片可能轻微朝向上方，这种误差容许
    {
        return false;
    }

    SupportTip tip;
    tip.point = Traits::Point{point[0],point[1],point[2]};
    tip.normnal = fn;
    if(!isPreview)
        tip.tipId = TreeSupportConfigHelper::getTipID();
    else
        tip.tipId = -1; //-1 留给预览添加支撑使用
    tip.faceId = faceId;
    tip.faceIndex = faceIndex;
    tip.attr = INIT_SUPPORT_TIP_ARR; //目前暂时： 手动支撑并没有绑定到空间关系，不参与追加支撑的互斥效果
    tip.attrChild = INIT_SUPPORT_TIP_ARR;
    //if(!isPreview) //导入模型直接进入手动编辑，发现model中发现没有计算得到特征数据，考虑把这个手动支撑绑定到空间关系中的过程放到追加支撑过程中去做
    // calSupportTipAtrr(tip.faceId,tip.attr,tip.attrChild);

    { // 对手动支撑点中的面片产生的支撑方向进行调整
        if(isnan(tip.normnal[2]) ||isnan(tip.normnal[1])|| isnan(tip.normnal[0]))
        {
            tip.normnal = {0,0,-1};
        }
        Traits::Point vertical(0,0,-1);
        QVector3D verticalQ(0,0,-1);
        float dotValue = Math3DHelper::dotProduct(tip.normnal,vertical);
        //TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm = 75;
        float maxLinkAngleToVerticalDowm = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm;
        if(dotValue < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToVerticalDowm))) //85  //面片法向与竖直向下方向的夹角 大于 maxLinkAngleToHorizontal
        {
            Traits::Point crossDir =  Math3DHelper::crossProduct(tip.normnal,vertical);
            crossDir.normalize();
            QVector3D dir(crossDir[0],crossDir[1],crossDir[2]);
            //float angle = (80.f/180.f)*3.1415926;
            float angle = maxLinkAngleToVerticalDowm-1; // 80.0;
            QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,-angle);//-angle 绕着dir 逆时针旋转
            QVector3D normalNew =  qua*verticalQ;
            tip.normnal = {normalNew[0],normalNew[1],normalNew[2]};
            tip.normnal.normalize();
        }
    }
    TreeMy* tree;
    bool isAdaptivePara;
    float scale;
    float upLinkScale;
    bool isDecreaseAntiCollision = false;// 这种create 一旦成功，涉及到向全局map 中添加数据，这种是否涉及抢占资源
    //是预览模式则创建tree时不用缓存到map,非预览模式则需要保存
    int res;
    res =oneTreeHelperPtr->createSingleTreeStrategyUpdate(mesh,meshType,tip,tree,isAdaptivePara,scale,upLinkScale,isPreview);
    //int res =oneTreeHelperPtr->createSingleTreeStrategy(mesh,meshType,tip,tree,isAdaptivePara,scale,upLinkScale,isPreview);
    //res = oneTreeHelperPtr->createOneTree(mesh,false,tip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
    bool creatTreeSuc = false;
    if(res == CREATETREE_SUC)
    {
        tree->isValid = true;
        tree->supportTip = tip; //成功了的支撑点存放入 tree中
        tree->supportId = tip.tipId;
        tree->isAdaptivePara = isAdaptivePara;
        tree->wholeScale = scale;
        tree->upLinkScale = upLinkScale;
        //if(!isPreview) //不是预览模式，则计算当前点所在的模型厚度，用于计算tree的插入深度
        {
            std::vector<SupportTip> supportTipV;
            supportTipV.push_back(tip);
            m_tipSearchHelplerPtr->calTipThickness(mesh,supportTipV);  //-1 留给预览添加支撑使用，预览模式也需要这个计算深度，否则预览和 实际确定生成支撑的前后形态不一样。
        }
        DrawTreePara para;
        //drawHelperPtr->calDrawtreeParaUpdate(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
        drawHelperPtr->calDrawtreeParaUpdate(tree,tree->configId,isAdaptivePara,scale,true,para);

        int filterType = -1;
        Traits::Point newBottomPt;
        if(!oneTreeHelperPtr->checkVerticalTrunckCollision(mesh,false,tree, para,filterType,newBottomPt))
        {
            /*
            drawHelperPtr->drawTree(tree,para,supportTreeTriOut);
            TreeEntityList treeEntityList;
            treeEntityList.push_back(supportTreeTriOut);
            drawHelperPtr->writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\addTreeByHandle.obj");
            */
            creatTreeSuc = true;
        }
        else
        {
            if(filterType == 1)
            {
                tree->bottomPointVec[0]->point = newBottomPt;
                tree->treeAttr = RETROGRADE;
                /*
                drawHelperPtr->calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
                drawHelperPtr->drawTree(tree,para,supportTreeTriOut);
                TreeEntityList treeEntityList;
                treeEntityList.push_back(supportTreeTriOut);
                drawHelperPtr->writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\addTreeByHandle.obj");
                */
                creatTreeSuc = true;
            }
            else
            {
                tree->isValid = false;

            }
        }
    }
    else{
        if(tree != NULL){
            tree = NULL;
        }
        return false;
    }
    if(!isPreview)
    {
        (*m_idToSupportTipMapPtr)[tip.tipId] = tip;
    }
    //加入归并，将手动生成的树归并到周围树上去，不能归并的再生成 crossbar
    TreeMy* mergeToTreeSearch=nullptr;
    bool isMergeSuc = false;
    if(TreeSupportConfigHelper::treeSupportGlobalConfig.isSingleTreeNeedMerge)
        isMergeSuc = oneTreeMergeByHandle(tree,oneStepRecord,mergeToTreeSearch,isPreview);
    DrawTreePara para;
    //drawHelperPtr->calDrawtreeParaUpdate(tree, TreeSupportConfigHelper::getCurConfigId(), isAdaptivePara, scale, true, para);
    drawHelperPtr->calDrawtreeParaUpdate(tree, tree->configId, isAdaptivePara, scale, true, para);
    drawHelperPtr->drawTreeUpdate(tree,para,supportTreeTriOut,supportTreeTriImfOut); //要用归并前的参数进行绘制，不能用归并后的参数

    //drawHelperPtr->calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
    //drawHelperPtr->drawTree(tree,para,supportTreeTriOut,supportTreeTriImfOut);

    //TreeEntityList treeEntityList;
    //treeEntityList.push_back(supportTreeTriOut);


    if(!isMergeSuc && crossBarEnable) //没有归并则需要尝试生成 crossbar
    {
        //生成连接 crossbar
        std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
        oneTreeConnectByHandle(tree, crossBarDataVec);
        int crossBarCnt = 0;
        for(auto& ele:crossBarDataVec)
        {
            crossBarCnt++;
            CrossBarMy* crossBar = new CrossBarMy();
            crossBar->configId = TreeSupportConfigHelper::getCurConfigId();
            if(isPreview)
            {
                crossBar->id = TreeSupportConfigHelper::getNodeAndTreeTempID();
            }
            else
            {
                crossBar->id = TreeSupportConfigHelper::getNodeAndTreeID();
            }
            crossBar->startTreeId = std::get<0>(ele);
            crossBar->startPoint = {(float)std::get<1>(ele)[0],(float)std::get<1>(ele)[1],(float)std::get<1>(ele)[2]};
            crossBar->endTreeId = std::get<2>(ele);
            crossBar->endPoint = {(float)std::get<3>(ele)[0],(float)std::get<3>(ele)[1],(float)std::get<3>(ele)[2]};
            crossBar->isValid = true;
            if(isPreview)
            {
                idToCrossBarMapTemp[crossBar->id + crossBarCnt] = crossBar;
            }
            else
            {
                idToCrossBarMapTemp[crossBar->id] = crossBar;
                (*m_idToCrossBarMapPtr)[crossBar->id] = crossBar;
                oneStepRecord.PreAfterDataVecRecord[0].preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
                oneStepRecord.PreAfterDataVecRecord[0].afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);

            }

        }
        drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
        //drawHelperPtr->writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");
        if(!isPreview)
        {
            if(crossBarDataVec.size()>0) //生成的 cross 只会在两颗树之间
            {
                int startTreeId = std::get<0>(crossBarDataVec[0]);
                int endTreeId = std::get<2>(crossBarDataVec[0]);
                TreeMy* treeStart = (*m_idToTreeMapPtr)[startTreeId];
                TreeMy* treeEnd = (*m_idToTreeMapPtr)[endTreeId];
                preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
                preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
                treeStart->connectTreeSet.insert(endTreeId);
                treeEnd->connectTreeSet.insert(startTreeId);
                preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
                preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
            }

        }
    }
    if(isPreview)
    {
        //释放内存
        for(auto& ele:idToCrossBarMapTemp)
        {
            delete ele.second;
        }
        if(tree!=NULL){
            deleteOnePreviewTempTree(tree);
        }
    }
    else
    {
        if(mergeToTreeSearch !=NULL)
        {
            TreeRecord* mergeToTreeSearchAfterRecord = redoUndoHelperPtr->exchangeToTreeRecordData(mergeToTreeSearch);
            oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(mergeToTreeSearchAfterRecord,DATA_MODIFY);
        }
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_ADD);
        redoUndoHelperPtr->pushBackOneStep(oneStepRecord);
    }
    //end_timer("TreeSupportHandlerHelper::addTreeByHandle");
    return true;
}

bool TreeSupportHandlerHelper::addTreeByHandle(bool isPreview, QVector3D point, int faceIndex, GeomTrianglesType meshType, AnycubicSupport::OneTreeCreateHandleEntity& oneTreeCreateHandleEntityOut,OneTreeCreateHandleEntityImf& oneTreeCreateHandleEntityImfOut)
{
    //start_timer();
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;

    TreeEntity& supportTreeTriOut = oneTreeCreateHandleEntityOut.treeEntity;
    CrossBarEntityList& crossBarEntityList = oneTreeCreateHandleEntityOut.crossBarEntityList;
    TreeEntityImf& supportTreeTriImfOut = oneTreeCreateHandleEntityImfOut.treeEntity;
    CrossBarEntityListImf& crossBarEntityListImf = oneTreeCreateHandleEntityImfOut.crossBarEntityList;

    OneStepRecord oneStepRecord;
    oneStepRecord.operatorType = OPERATOR_ADD;
    PreAfterDataRecord preAfterDataRecord;
    oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));
    if(!isPreview)
    {
        isPreview = isPreview;
    }
    if((*m_triIndexToFaceIDMapSPtr).find(meshType) == (*m_triIndexToFaceIDMapSPtr).end())
    {
        return false;
    }
    if((*m_triIndexToFaceIDMapSPtr)[meshType].find(faceIndex) == (*m_triIndexToFaceIDMapSPtr)[meshType].end())
    {
        return false;
    }
    std::map<int,CrossBarMy*> idToCrossBarMapTemp;
    MyMesh& mesh = (*m_meshMapPtr)[meshType];
    int faceId = (*m_triIndexToFaceIDMapSPtr)[meshType][faceIndex];
    OpenMesh::FaceHandle face = mesh.face_handle(faceId);
    /*
    if(mesh.texture_index(face) == UP_FACE_INDEX) //点击了朝上的面片
    {
        return false;
    }

    if(!face.is_valid())
        return false;
*/
    Traits::Point fn = mesh.calc_face_normal(face);
    Traits::Point verticalN(0,0,-1);
    double dotValue = Math3DHelper::dotProduct(fn,verticalN);
    if(dotValue < -0.01) // 这个数值与客户端提供的误差保持一致，以前是 <0 ,但竖直面片可能用户看着竖直，但实际上面片可能轻微朝向上方，这种误差容许
    {
        return false;
    }

    SupportTip tip;
    tip.point = Traits::Point{point[0],point[1],point[2]};
    tip.normnal = fn;
    if(!isPreview)
        tip.tipId = TreeSupportConfigHelper::getTipID();
    else
        tip.tipId = -1; //-1 留给预览添加支撑使用
    tip.faceId = faceId;
    tip.faceIndex = faceIndex;
    tip.attr = INIT_SUPPORT_TIP_ARR; //目前暂时： 手动支撑并没有绑定到空间关系，不参与追加支撑的互斥效果
    tip.attrChild = INIT_SUPPORT_TIP_ARR;
    //if(!isPreview) //导入模型直接进入手动编辑，发现model中发现没有计算得到特征数据，考虑把这个手动支撑绑定到空间关系中的过程放到追加支撑过程中去做
       // calSupportTipAtrr(tip.faceId,tip.attr,tip.attrChild);

    { // 对手动支撑点中的面片产生的支撑方向进行调整
        if(isnan(tip.normnal[2]) ||isnan(tip.normnal[1])|| isnan(tip.normnal[0]))
        {
            tip.normnal = {0,0,-1};
        }
        Traits::Point vertical(0,0,-1);
        QVector3D verticalQ(0,0,-1);
        float dotValue = Math3DHelper::dotProduct(tip.normnal,vertical);
        //TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm = 75;
        float maxLinkAngleToVerticalDowm = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm;
        if(dotValue < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToVerticalDowm))) //85  //面片法向与竖直向下方向的夹角 大于 maxLinkAngleToHorizontal
        {
            Traits::Point crossDir =  Math3DHelper::crossProduct(tip.normnal,vertical);
            crossDir.normalize();
            QVector3D dir(crossDir[0],crossDir[1],crossDir[2]);
            //float angle = (80.f/180.f)*3.1415926;
            float angle = maxLinkAngleToVerticalDowm-1; // 80.0;
            QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,-angle);//-angle 绕着dir 逆时针旋转
            QVector3D normalNew =  qua*verticalQ;
            tip.normnal = {normalNew[0],normalNew[1],normalNew[2]};
            tip.normnal.normalize();
        }
    }
    TreeMy* tree;
    bool isAdaptivePara;
    float scale;
    float upLinkScale;
    //是预览模式则创建tree时不用缓存到map,非预览模式则需要保存
    int res = oneTreeHelperPtr->createOneTree(mesh,false,tip,tree,isAdaptivePara,scale,upLinkScale,!isPreview);
    bool creatTreeSuc = false;
    if(res == CREATETREE_SUC)
    {
        tree->isValid = true;
        tree->supportTip = tip; //成功了的支撑点存放入 tree中
        tree->supportId = tip.tipId;
        tree->isAdaptivePara = isAdaptivePara;
        tree->wholeScale = scale;
        tree->upLinkScale = upLinkScale;
        //if(!isPreview) //不是预览模式，则计算当前点所在的模型厚度，用于计算tree的插入深度
        {
            std::vector<SupportTip> supportTipV;
            supportTipV.push_back(tip);
            m_tipSearchHelplerPtr->calTipThickness(mesh,supportTipV);  //-1 留给预览添加支撑使用，预览模式也需要这个计算深度，否则预览和 实际确定生成支撑的前后形态不一样。
        }
        DrawTreePara para;
        drawHelperPtr->calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
        int filterType = -1;
        Traits::Point newBottomPt;
        if(!oneTreeHelperPtr->checkVerticalTrunckCollision(mesh,false,tree, para,filterType,newBottomPt))
        {
            /*
            drawHelperPtr->drawTree(tree,para,supportTreeTriOut);
            TreeEntityList treeEntityList;
            treeEntityList.push_back(supportTreeTriOut);
            drawHelperPtr->writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\addTreeByHandle.obj");
            */
            creatTreeSuc = true;
        }
        else
        {
            if(filterType == 1)
            {
                tree->bottomPointVec[0]->point = newBottomPt;
                tree->treeAttr = RETROGRADE;
                /*
                drawHelperPtr->calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
                drawHelperPtr->drawTree(tree,para,supportTreeTriOut);
                TreeEntityList treeEntityList;
                treeEntityList.push_back(supportTreeTriOut);
                drawHelperPtr->writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\addTreeByHandle.obj");
                */
                creatTreeSuc = true;
            }
            else
            {
                tree->isValid = false;

            }
        }
    }
    else{
        if(tree != NULL){
            tree = NULL;
        }
        return false;
    }
    if(!isPreview)
    {
        (*m_idToSupportTipMapPtr)[tip.tipId] = tip;
    }
    //加入归并，将手动生成的树归并到周围树上去，不能归并的再生成 crossbar
    TreeMy* mergeToTreeSearch=nullptr;
    bool isMergeSuc = false;
    if(TreeSupportConfigHelper::treeSupportGlobalConfig.isSingleTreeNeedMerge)
        isMergeSuc = oneTreeMergeByHandle(tree,oneStepRecord,mergeToTreeSearch,isPreview);
    DrawTreePara para;
    drawHelperPtr->calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),isAdaptivePara,scale,true,para);
    drawHelperPtr->drawTree(tree,para,supportTreeTriOut,supportTreeTriImfOut);
    //TreeEntityList treeEntityList;
    //treeEntityList.push_back(supportTreeTriOut);


    if(!isMergeSuc && crossBarEnable) //没有归并则需要尝试生成 crossbar
    {
        //生成连接 crossbar
        std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
        oneTreeConnectByHandle(tree, crossBarDataVec);
        int crossBarCnt = 0;
        for(auto& ele:crossBarDataVec)
        {
            crossBarCnt++;
            CrossBarMy* crossBar = new CrossBarMy();
            crossBar->configId = TreeSupportConfigHelper::getCurConfigId();
            if(isPreview)
            {
                crossBar->id = TreeSupportConfigHelper::getNodeAndTreeTempID();
            }
            else
            {
                crossBar->id = TreeSupportConfigHelper::getNodeAndTreeID();
            }
            crossBar->startTreeId = std::get<0>(ele);
            crossBar->startPoint = {(float)std::get<1>(ele)[0],(float)std::get<1>(ele)[1],(float)std::get<1>(ele)[2]};
            crossBar->endTreeId = std::get<2>(ele);
            crossBar->endPoint = {(float)std::get<3>(ele)[0],(float)std::get<3>(ele)[1],(float)std::get<3>(ele)[2]};
            crossBar->isValid = true;
            if(isPreview)
            {
                idToCrossBarMapTemp[crossBar->id + crossBarCnt] = crossBar;
            }
            else
            {
                idToCrossBarMapTemp[crossBar->id] = crossBar;
                (*m_idToCrossBarMapPtr)[crossBar->id] = crossBar;
                oneStepRecord.PreAfterDataVecRecord[0].preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
                oneStepRecord.PreAfterDataVecRecord[0].afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);

            }

        }
        drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
        //drawHelperPtr->writeCrossBarEntityList(crossBarEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\crossBarEntityList.obj");
        if(!isPreview)
        {
            if(crossBarDataVec.size()>0) //生成的 cross 只会在两颗树之间
            {
                int startTreeId = std::get<0>(crossBarDataVec[0]);
                int endTreeId = std::get<2>(crossBarDataVec[0]);
                TreeMy* treeStart = (*m_idToTreeMapPtr)[startTreeId];
                TreeMy* treeEnd = (*m_idToTreeMapPtr)[endTreeId];
                preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
                preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
                treeStart->connectTreeSet.insert(endTreeId);
                treeEnd->connectTreeSet.insert(startTreeId);
                preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
                preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
            }

        }
    }
    if(isPreview)
    {
        //释放内存
        for(auto& ele:idToCrossBarMapTemp)
        {
            delete ele.second;
        }
        if(tree!=NULL){
            deleteOnePreviewTempTree(tree);
        }
    }
    else
    {
        if(mergeToTreeSearch !=NULL)
        {
            TreeRecord* mergeToTreeSearchAfterRecord = redoUndoHelperPtr->exchangeToTreeRecordData(mergeToTreeSearch);
            oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(mergeToTreeSearchAfterRecord,DATA_MODIFY);
        }
        oneStepRecord.PreAfterDataVecRecord[0].preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_ADD);
        oneStepRecord.PreAfterDataVecRecord[0].afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_ADD);
        redoUndoHelperPtr->pushBackOneStep(oneStepRecord);
    }
    //end_timer("TreeSupportHandlerHelper::addTreeByHandle");
    return true;
}
//批量删除支撑，底阀的接口
//newPos 水平方向的位置，水平方向上移动
//treeId 必须是中央支撑树
//对 trunck 的操作，水平方向移动
 bool TreeSupportHandlerHelper::moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityImfOut)
{
    int moveFlagInt = (int)moveFlag;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityOut.crossBarEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityImfOut.crossBarEntityList;
    MyMesh& mesh = (*m_meshMapPtr)[meshType];

    //OneStepRecord oneStepRecord;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
        return false;
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)  //最后一次移动鼠标坐标作为 end标识，而不是单独发送一次end标志，这点后面需要修改。
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }

        return true;
    }
    //PreAfterDataRecord preAfterDataRecord;
    //移动trunck上下点
    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;
    //qDebug()<<"moveTreeConeNodeByHandle: "<<"moveFlag=="<<moveFlag<<"newPos= "<<tree->supportTip.point[0]<<" "<<tree->supportTip.point[1]<<" "<<tree->supportTip.point[2]<<" treeId=="<<treeId<<" tipId=="<<tree->supportTip.tipId;
    //qDebug()<<"moveTreeConeNodeByHandle: "<<"moveFlag=="<<moveFlag<<"leafNode= "<<tree->leafNodeVec[0]->point[0]<<" "<<tree->leafNodeVec[0]->point[1]<<" "<<tree->leafNodeVec[0]->point[2]<<" treeId=="<<treeId<<" tipId=="<<tree->supportTip.tipId<<" attr=="<<tree->supportTip.attr<<" attrChild=="<<tree->supportTip.attrChild;

    if(tree->isReinForceSingleTree)
        return false; //单根加强支撑的挪动暂时关闭，因为会影响到正常的逻辑，比如这种支撑移动会和其他支撑产生cross连接，后期可以考虑统一兼容这种特殊逻辑

    int configId = tree->configId;
    //此处不一定是采用当前配置，使用之前支撑的老的配置
    const TreeSupportConfigG& curTreeConfig = TreeSupportConfigHelper::getChildConfig(configId);
    float treeDownBaseHeight = curTreeConfig.configOld.supportParaBar.structure.connect.platform.height ;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;

    NodeMy* trunckDownNode = tree->jointPointVec[0];
    NodeMy* trunckUpNode = tree->stickNode;
    Traits::Point oldStickNodeP = trunckUpNode->point;
    Traits::Point newTrunckUpNodeP = {newPos[0],newPos[1],trunckUpNode->point[2]};
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    DrawTreePara para;
    if(trunckDownNode->nodeId != coneNodeId)
    {
        return false;
    }
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);//即便这个数据最终没有发生 modify 也没关系，redoundo模块内部会处理好这种情况。这样做的好处是简化逻辑，不用去关心是否真的发生过修改。

    if(trunckDownNode->nodeId == coneNodeId) //以上逻辑发现此处一定会执行
    {


        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isGroud;
        bool isVertical;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        int res = oneTreeHelperPtr->createVerticalTrunck(mesh,false,INIT_SUPPORT_TIP_ARR,false,newTrunckUpNodeP, trunckDownPoint, bottomPoint, isGroud,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res!=CREATEVT_VERTICAL_TRUNK_SUC)
        {
            return false;
        }
        else
        {
            trunckDownNode->point[0] = newPos[0];
            trunckDownNode->point[1] = newPos[1];
            trunckUpNode->point[0] = newPos[0];
            trunckUpNode->point[1] = newPos[1];

            tree->isGroundTree = isGroud;
            tree->isAdaptivePara = isAdaptivePara;
            tree->wholeScale = scale;

        }
        if(isVertical && isGroud)//竖直落地的支撑
        {
            trunckDownPoint ={bottomPoint[0],bottomPoint[1],treeDownBaseHeight};

        }
        else if(isVertical && !isGroud)
        {
            trunckDownPoint ={bottomPoint[0],bottomPoint[1], bottomPoint[2]+(trunckUpNode->point[2]-bottomPoint[2])/3};

        }
        //isericlal==false && isGround==false 的情况createVerticalTrunck函数会输出 trunckDownPoint 的值
        if(tree->isHasStick) //先做没有碰撞检测的，用户目测避障， 中央支撑树有stick
        {
            tree->bottomPointVec[0]->point = bottomPoint;
            tree->jointPointVec[0]->point = trunckDownPoint;
        }
        else //这种无stick 的情况会发生在 单根支撑情况下,也会发生在归并树的中央支撑树的 情况下
        {
            NodeMy* link = new NodeMy();
            link->childNodeList.push_back(tree->leafNodeVec[0]);
            tree->leafNodeVec[0]->pre = link;
            link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            link->treeId = tree->treeId;
            link->attr = LINK_NODE;
            link->point = oldStickNodeP;
            link->pre = tree->stickNode;
            tree->stickNode->childNodeList[0] = link;
            //此处的  tree->stickNode 的坐标已经在前面进行了更新
            tree->isHasStick = true;
            (*m_idToNodeMapPtr)[link->nodeId] = link;
            tree->jointPointVec[0]->point = trunckDownPoint;
            tree->bottomPointVec[0]->point = bottomPoint;

        }

        /*
        Traits::Point botP = trunckDownNode->point;
        Traits::Point dir = trunckUpNode->point - botP;
        dir.normalize();
        drawHelperPtr->calDrawtreePara(tree,tree->isAdaptivePara,tree->wholeScale,para);
        roundLineVec.clear();
        Math3DHelper::getRoundLine(botP,para.supportDownLinkDownCircleR,trunckDownNode->point,para.supportDownLinkUpCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
*/
    }

    /*
    // 碰撞检测
    bool isHit = false;
    for (auto& seg : roundLineVec) {
        //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
        Traits::Point segDir = seg.second - seg.first;
        segDir.normalize();
        isFront = false;
        Traits::Point intersect_pt;
        bool isHitTemp = ccollisionCheckHelplerPtr->checkRayCollision(seg.first,segDir,true,TreeSupportConfigMy::VERTICAL,para.supportDownLinkDownCircleR,intersect_pt);
        if(isHitTemp)
        {
            isHit = true;
            break;
        }
    }
    if(isHit)
    {
        return false;
    }
*/
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
    std::vector<int> updateTreeVec;
    for(auto& treeEle:(*m_idToTreeMapPtr))//更新树
    {
        if(treeEle.second!=NULL && treeEle.second->mergeToTreeId == treeId )//更新归并树数据
        {
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);
            NodeMy* trunckDownNode = treeEle.second->jointPointVec[0];
            NodeMy* trunckUpNode = treeEle.second->stickNode;
            trunckDownNode->point = tree->bottomPointVec[0]->point;
            trunckUpNode->point = tree->stickNode->point;
            treeEle.second->bottomPointVec[0]->point = tree->bottomPointVec[0]->point;
            treeEle.second->isGroundTree = tree->isGroundTree;
            treeEle.second->isAdaptivePara = tree->isAdaptivePara;
            treeEle.second->wholeScale = tree->wholeScale;
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);

            updateTreeVec.push_back(treeEle.second->treeId);
        }
    }
    updateTreeVec.push_back(tree->treeId);
    for(auto& treeId:updateTreeVec)//重新生成树，客户端更新treeid 对应的数据
    {
        TreeMy* treeTemp = (*m_idToTreeMapPtr)[treeId];
        DrawTreePara para; //TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreePara(treeTemp,treeTemp->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;
        drawHelperPtr->drawTree(treeTemp,para,supportTreeTri,supportTreeTriImf);
        supportTreeTriOut.push_back(std::move(supportTreeTri));
        supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));

    }
    //删除crossbar，重新生成 crossbar
    //std::vector<CrossBarMy*> needDeleCrossBarVec;
    //std::vector<int> deleteCrossbarVec;
    std::vector<int> needDeleCrossBarIdVec;
    std::set<int> rangeTree;
    for(auto& ele: (*m_idToCrossBarMapPtr))
    {
        if(ele.second == NULL)
            continue;
        if(ele.second->startTreeId==tree->treeId || ele.second->endTreeId==tree->treeId)
        {
            if(ele.second->startTreeId==tree->treeId)
            {
                rangeTree.insert(ele.second->endTreeId);
            }
            else
            {
                rangeTree.insert(ele.second->startTreeId);
            }
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);

            deleteCrossbarVec.push_back(ele.second->id);
            needDeleCrossBarIdVec.push_back(ele.second->id);
            //needDeleCrossBarVec.push_back(ele.second);
            delete ele.second;
            ele.second = NULL;
        }
    }
    for(auto& crossbarIdTemp:needDeleCrossBarIdVec)
    {
        (*m_idToCrossBarMapPtr).erase(crossbarIdTemp);
    }
//更新 connect
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
    for(auto& rangeTreeId:rangeTree)
    {
        TreeMy* treeRang = (*m_idToTreeMapPtr)[rangeTreeId];
        preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        treeRang->connectTreeSet.erase(treeId);
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        tree->connectTreeSet.erase(rangeTreeId);
    }
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);


    if(crossBarEnable)
    {
        //生成连接 crossbar
        std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
        oneTreeConnectByHandle(tree, crossBarDataVec);
        std::map<int,CrossBarMy*> idToCrossBarMapTemp;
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
            (*m_idToCrossBarMapPtr)[crossBar->id] = crossBar;
            idToCrossBarMapTemp[crossBar->id] = crossBar;
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);

        }
        drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
        if(crossBarDataVec.size()>0) //生成的 cross 只会在两颗树之间
        {
            int startTreeId = std::get<0>(crossBarDataVec[0]);
            int endTreeId = std::get<2>(crossBarDataVec[0]);
            TreeMy* treeStart = (*m_idToTreeMapPtr)[startTreeId];
            TreeMy* treeEnd = (*m_idToTreeMapPtr)[endTreeId];
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
            treeStart->connectTreeSet.insert(endTreeId);
            treeEnd->connectTreeSet.insert(startTreeId);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
        }
    }


    //qDebug()<<"moveTreeConeNodeByHandle: "<<"moveFlag=="<< moveFlagInt <<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId<<" coneNodeId=="<<coneNodeId;
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }

    return true;
}

bool TreeSupportHandlerHelper::moveTreeConeNodeByHandleUpdate(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneNodeId,QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityImfOut)
{
    int moveFlagInt = (int)moveFlag;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityOut.crossBarEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityImfOut.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityImfOut.crossBarEntityList;
    MyMesh& mesh = (*m_meshMapPtr)[meshType];

    //OneStepRecord oneStepRecord;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
        return false;
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)  //最后一次移动鼠标坐标作为 end标识，而不是单独发送一次end标志，这点后面需要修改。
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }

        return true;
    }
    //PreAfterDataRecord preAfterDataRecord;
    //移动trunck上下点
    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;
    //qDebug()<<"moveTreeConeNodeByHandle: "<<"moveFlag=="<<moveFlag<<"newPos= "<<tree->supportTip.point[0]<<" "<<tree->supportTip.point[1]<<" "<<tree->supportTip.point[2]<<" treeId=="<<treeId<<" tipId=="<<tree->supportTip.tipId;
    //qDebug()<<"moveTreeConeNodeByHandle: "<<"moveFlag=="<<moveFlag<<"leafNode= "<<tree->leafNodeVec[0]->point[0]<<" "<<tree->leafNodeVec[0]->point[1]<<" "<<tree->leafNodeVec[0]->point[2]<<" treeId=="<<treeId<<" tipId=="<<tree->supportTip.tipId<<" attr=="<<tree->supportTip.attr<<" attrChild=="<<tree->supportTip.attrChild;

    if(tree->isReinForceSingleTree)
        return false; //单根加强支撑的挪动暂时关闭，因为会影响到正常的逻辑，比如这种支撑移动会和其他支撑产生cross连接，后期可以考虑统一兼容这种特殊逻辑

    int configId = tree->configId;
    //此处不一定是采用当前配置，使用之前支撑的老的配置
    const TreeSupportConfigG& curTreeConfig = TreeSupportConfigHelper::getChildConfig(configId);
    float treeDownBaseHeight = curTreeConfig.configOld.supportParaBar.structure.connect.platform.height ;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;

    NodeMy* trunckDownNode = tree->jointPointVec[0];
    NodeMy* trunckUpNode = tree->stickNode;
    Traits::Point oldStickNodeP = trunckUpNode->point;
    Traits::Point newTrunckUpNodeP = {newPos[0],newPos[1],trunckUpNode->point[2]};
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    DrawTreePara para;
    if(trunckDownNode->nodeId != coneNodeId)
    {
        return false;
    }
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);//即便这个数据最终没有发生 modify 也没关系，redoundo模块内部会处理好这种情况。这样做的好处是简化逻辑，不用去关心是否真的发生过修改。

    if(trunckDownNode->nodeId == coneNodeId) //以上逻辑发现此处一定会执行
    {


        Traits::Point trunckDownPoint;
        Traits::Point bottomPoint;
        bool isGroud;
        bool isVertical;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        int searchType = -1;
        if(tree->treeAttr == RETROGRADE && tree->treeChildAttr == RETROGRADE_HALF_UPLINK)
            searchType = SEATCH_HALFUPLINK_TREE;
        int res = oneTreeHelperPtr->createVerticalTrunckUpdate(mesh,searchType,false,INIT_SUPPORT_TIP_ARR,false,newTrunckUpNodeP, trunckDownPoint, bottomPoint, isGroud,isVertical, isAdaptivePara,scale,upLinkScale);
        if(res!=CREATEVT_VERTICAL_TRUNK_SUC)
        {
            return false;
        }
        else
        {
            trunckDownNode->point[0] = newPos[0];
            trunckDownNode->point[1] = newPos[1];
            trunckUpNode->point[0] = newPos[0];
            trunckUpNode->point[1] = newPos[1];

            tree->isGroundTree = isGroud;
            tree->isAdaptivePara = isAdaptivePara;
            tree->wholeScale = scale;

        }
        if(isVertical && isGroud)//竖直落地的支撑
        {
            trunckDownPoint ={bottomPoint[0],bottomPoint[1],treeDownBaseHeight};

        }
        else if(isVertical && !isGroud)
        {
            trunckDownPoint ={bottomPoint[0],bottomPoint[1], bottomPoint[2]+(trunckUpNode->point[2]-bottomPoint[2])/3};

        }
        //isericlal==false && isGround==false 的情况createVerticalTrunck函数会输出 trunckDownPoint 的值
        if(tree->isHasStick) //先做没有碰撞检测的，用户目测避障， 中央支撑树有stick
        {
            tree->bottomPointVec[0]->point = bottomPoint;
            tree->jointPointVec[0]->point = trunckDownPoint;
        }
        else //这种无stick 的情况会发生在 单根支撑情况下,也会发生在归并树的中央支撑树的 情况下
        {
            NodeMy* link = new NodeMy();
            link->childNodeList.push_back(tree->leafNodeVec[0]);
            tree->leafNodeVec[0]->pre = link;
            link->nodeId = TreeSupportConfigHelper::getNodeAndTreeID();
            link->treeId = tree->treeId;
            link->attr = LINK_NODE;
            link->point = oldStickNodeP;
            link->pre = tree->stickNode;
            tree->stickNode->childNodeList[0] = link;
            //此处的  tree->stickNode 的坐标已经在前面进行了更新
            tree->isHasStick = true;
            (*m_idToNodeMapPtr)[link->nodeId] = link;
            tree->jointPointVec[0]->point = trunckDownPoint;
            tree->bottomPointVec[0]->point = bottomPoint;

        }

        /*
        Traits::Point botP = trunckDownNode->point;
        Traits::Point dir = trunckUpNode->point - botP;
        dir.normalize();
        drawHelperPtr->calDrawtreePara(tree,tree->isAdaptivePara,tree->wholeScale,para);
        roundLineVec.clear();
        Math3DHelper::getRoundLine(botP,para.supportDownLinkDownCircleR,trunckDownNode->point,para.supportDownLinkUpCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
*/
    }

    /*
    // 碰撞检测
    bool isHit = false;
    for (auto& seg : roundLineVec) {
        //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
        Traits::Point segDir = seg.second - seg.first;
        segDir.normalize();
        isFront = false;
        Traits::Point intersect_pt;
        bool isHitTemp = ccollisionCheckHelplerPtr->checkRayCollision(seg.first,segDir,true,TreeSupportConfigMy::VERTICAL,para.supportDownLinkDownCircleR,intersect_pt);
        if(isHitTemp)
        {
            isHit = true;
            break;
        }
    }
    if(isHit)
    {
        return false;
    }
*/
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
    std::vector<int> updateTreeVec;
    for(auto& treeEle:(*m_idToTreeMapPtr))//更新树
    {
        if(treeEle.second!=NULL && treeEle.second->mergeToTreeId == treeId )//更新归并树数据
        {
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);
            NodeMy* trunckDownNode = treeEle.second->jointPointVec[0];
            NodeMy* trunckUpNode = treeEle.second->stickNode;
            trunckDownNode->point = tree->bottomPointVec[0]->point;
            trunckUpNode->point = tree->stickNode->point;
            treeEle.second->bottomPointVec[0]->point = tree->bottomPointVec[0]->point;
            treeEle.second->isGroundTree = tree->isGroundTree;
            treeEle.second->isAdaptivePara = tree->isAdaptivePara;
            treeEle.second->wholeScale = tree->wholeScale;
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);

            updateTreeVec.push_back(treeEle.second->treeId);
        }
    }
    updateTreeVec.push_back(tree->treeId);
    for(auto& treeId:updateTreeVec)//重新生成树，客户端更新treeid 对应的数据
    {
        TreeMy* treeTemp = (*m_idToTreeMapPtr)[treeId];
        DrawTreePara para; //TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreeParaUpdate(treeTemp,treeTemp->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;
        drawHelperPtr->drawTreeUpdate(treeTemp,para,supportTreeTri,supportTreeTriImf);
        supportTreeTriOut.push_back(std::move(supportTreeTri));
        supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));

    }
    //删除crossbar，重新生成 crossbar
    //std::vector<CrossBarMy*> needDeleCrossBarVec;
    //std::vector<int> deleteCrossbarVec;
    std::vector<int> needDeleCrossBarIdVec;
    std::set<int> rangeTree;
    for(auto& ele: (*m_idToCrossBarMapPtr))
    {
        if(ele.second == NULL)
            continue;
        if(ele.second->startTreeId==tree->treeId || ele.second->endTreeId==tree->treeId)
        {
            if(ele.second->startTreeId==tree->treeId)
            {
                rangeTree.insert(ele.second->endTreeId);
            }
            else
            {
                rangeTree.insert(ele.second->startTreeId);
            }
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);

            deleteCrossbarVec.push_back(ele.second->id);
            needDeleCrossBarIdVec.push_back(ele.second->id);
            //needDeleCrossBarVec.push_back(ele.second);
            delete ele.second;
            ele.second = NULL;
        }
    }
    for(auto& crossbarIdTemp:needDeleCrossBarIdVec)
    {
        (*m_idToCrossBarMapPtr).erase(crossbarIdTemp);
    }
    //更新 connect
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
    for(auto& rangeTreeId:rangeTree)
    {
        TreeMy* treeRang = (*m_idToTreeMapPtr)[rangeTreeId];
        preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        treeRang->connectTreeSet.erase(treeId);
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        tree->connectTreeSet.erase(rangeTreeId);
    }
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);


    if(crossBarEnable)
    {
        //生成连接 crossbar
        std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
        oneTreeConnectByHandle(tree, crossBarDataVec);
        std::map<int,CrossBarMy*> idToCrossBarMapTemp;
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
            (*m_idToCrossBarMapPtr)[crossBar->id] = crossBar;
            idToCrossBarMapTemp[crossBar->id] = crossBar;
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);

        }
        drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
        if(crossBarDataVec.size()>0) //生成的 cross 只会在两颗树之间
        {
            int startTreeId = std::get<0>(crossBarDataVec[0]);
            int endTreeId = std::get<2>(crossBarDataVec[0]);
            TreeMy* treeStart = (*m_idToTreeMapPtr)[startTreeId];
            TreeMy* treeEnd = (*m_idToTreeMapPtr)[endTreeId];
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
            treeStart->connectTreeSet.insert(endTreeId);
            treeEnd->connectTreeSet.insert(startTreeId);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
        }
    }


    //qDebug()<<"moveTreeConeNodeByHandle: "<<"moveFlag=="<< moveFlagInt <<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId<<" coneNodeId=="<<coneNodeId;
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }

    return true;
}


//需要检查移动没有超出 trunck 的高度范围
bool TreeSupportHandlerHelper::moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList,CrossBarEntityListImf& crossBarEntityListImf)
{

    //OneStepRecord oneStepRecord;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
        return false;
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }
        return true;
    }
    //PreAfterDataRecord preAfterDataRecord;

    auto itr = (*m_idToCrossBarMapPtr).find(crossBarId);
    if(itr == (*m_idToCrossBarMapPtr).end())
        return false;
    if((*m_idToCrossBarMapPtr)[crossBarId]==NULL)
        return false;
    CrossBarMy* crossBar = itr->second;
    if((*m_idToTreeMapPtr).find(crossBar->startTreeId) == (*m_idToTreeMapPtr).end())
        return false;
    if((*m_idToTreeMapPtr).find(crossBar->endTreeId) == (*m_idToTreeMapPtr).end())
        return false;
    TreeMy* startTree = (*m_idToTreeMapPtr)[crossBar->startTreeId];
    TreeMy* endTree = (*m_idToTreeMapPtr)[crossBar->endTreeId];
    float treeStartTrunckDownHp = startTree->jointPointVec[0]->point[2];
    float treeStartTrunckUpHp = startTree->stickNode->point[2];
    float treeEndTrunckDownHp = endTree->jointPointVec[0]->point[2];
    float treeEndTrunckUpHp = endTree->stickNode->point[2];
    if( (startPoint[2] < treeStartTrunckDownHp || startPoint[2] > treeStartTrunckUpHp) ||
        (endPoint[2] < treeEndTrunckDownHp || endPoint[2] > treeEndTrunckUpHp)
        )
        return false;
    //qDebug()<<"moveCrossBarByHandle: "<<" crossbarId=="<<crossBar->id;

    preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_MODIFY);

    std::map<int,CrossBarMy*> idToCrossBarMapTemp;
    //crossBar->startPoint = {startPoint[0],startPoint[1],startPoint[2]};
    //crossBar->endPoint = {endPoint[0],endPoint[1],endPoint[2]};
    crossBar->startPoint = {crossBar->startPoint[0],crossBar->startPoint[1],startPoint[2]};
    crossBar->endPoint = {crossBar->endPoint[0],crossBar->endPoint[1],endPoint[2]};
    idToCrossBarMapTemp[crossBar->id] = crossBar;
    drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
    preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_MODIFY);
    //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }
    return true;
}
bool TreeSupportHandlerHelper::deleteCrossBarByHandle(std::vector<int> crossBarId, std::vector<int>& sucessDelCrossBarIdVec,PreAfterDataRecord& preAfterDataRecord)
{

    std::vector<std::pair<int,int>> crossStartEndTreeVec;
    for(auto& crossBarId:crossBarId)
    {
        //qDebug()<<"deleteCrossBarByHandle crossBarId=="<<crossBarId;

        auto itr = (*m_idToCrossBarMapPtr).find(crossBarId);
        if(itr == (*m_idToCrossBarMapPtr).end()) //之前被删除过的cross 此处不用处理
            continue;
        if((*m_idToCrossBarMapPtr)[crossBarId]==NULL)
            continue;
        CrossBarMy* cross = (*m_idToCrossBarMapPtr)[crossBarId];
        int startTreeId = cross->startTreeId;
        int endTreeId = cross->endTreeId;
        startTreeId = std::min(startTreeId,endTreeId);
        endTreeId = std::max(startTreeId,endTreeId);
        bool isFind = false;
        for(auto& ele: crossStartEndTreeVec)
        {
            if(ele.first==startTreeId && ele.second==endTreeId)
            {
                isFind = true;
                break;
            }
        }
        if(!isFind)  //crossStartEndTreeVec 没有记录过这个起始结束 的tree对，做入记录，后面更新startTreeId ，endTreeId 之间的 connnect 关系
            crossStartEndTreeVec.emplace_back(startTreeId,endTreeId);
        preAfterDataRecord.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData((*m_idToCrossBarMapPtr)[crossBarId]),DATA_DELETE);
        preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData((*m_idToCrossBarMapPtr)[crossBarId]),DATA_DELETE);
        delete (*m_idToCrossBarMapPtr)[crossBarId];
        (*m_idToCrossBarMapPtr).erase(crossBarId);
        sucessDelCrossBarIdVec.push_back(crossBarId);
    }
    for(auto ele:crossStartEndTreeVec)
    {
        bool isHas = false;
        for(auto& crossTemp:(*m_idToCrossBarMapPtr)) //上述删除cross 结束后，需要判断startTreeId endTreeId之间是否还剩下 cross 的连接，没有了cross的连接才需要更新connect 关系
        {
            if( (ele.first==crossTemp.second->endTreeId&&ele.second==crossTemp.second->startTreeId) ||
                (ele.second==crossTemp.second->endTreeId&&ele.first==crossTemp.second->startTreeId) )
            {
                isHas = true;
                break;
            }
        }
        if(!isHas)
        {
            TreeMy* treeStart = (*m_idToTreeMapPtr)[ele.first];
            TreeMy* treeEnd = (*m_idToTreeMapPtr)[ele.second];
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
            treeStart->connectTreeSet.erase(ele.second);
            treeEnd->connectTreeSet.erase(ele.first);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
        }
    }
    return true;
}
bool TreeSupportHandlerHelper::deleteCrossBarByHandle(std::vector<int> crossBarIdVec)
{
    OneStepRecord oneStepRecord;
    PreAfterDataRecord preAfterDataRecord;
    std::vector<int> sucCrossBarIdVec;
    deleteCrossBarByHandle( crossBarIdVec,sucCrossBarIdVec, preAfterDataRecord);
    if(preAfterDataRecord.afterData.crossBarRecordVec.size()>0)
    {
        oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));
        redoUndoHelperPtr->pushBackOneStep(oneStepRecord);
    }

    return true;
}
//移动link顶端的 支撑点位置，移动link 会影响到整颗树的粗细形态，从而间接导致crossbar 与树支撑的trunck 不协调，这个问题以后看情况优化，
//目前简单处理，只重新生成树，crossbar 保留以前一样的，所以不做更新，支撑锚点与支撑区域的空间关系也不做考虑，否则逻辑会非常复杂。
//不会影响到 crossbar
//移动uplink 没有去更新锚点的属性，比如最低点，悬垂点，锚点落在的faceid ，只是单纯修改锚点的坐标，这种修改简化了逻辑，会造成一些支撑追加互斥时的异常，但这种异常是小问题。
bool TreeSupportHandlerHelper::moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf)
{
    //start_timer();
    //qDebug()<<"moveSupportTipNodeByHandle: "<<"moveFlag=="<< moveFlag <<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId;
    //OneStepRecord oneStepRecord;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }
        return true;
    }
    //PreAfterDataRecord preAfterDataRecord;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityOutImf.treeEntityList;
    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;
    if(tree->isReinForceSingleTree) //单根加强支撑目前不支持uplink 的移动
        return false;
    //qDebug()<<"before treeId=="<<tree->treeId<<"treeTrunckPos:"<<tree->stickNode->point[0]<<","<<tree->stickNode->point[1]<<","<<tree->stickNode->point[2];

    //qDebug()<<"deleteOneTree treeId=="<<tree->treeId<<" tipId=="<<tree->supportTip.tipId<<"tipArr=="<<tree->supportTip.attr<<"tipChildArr=="<<tree->supportTip.attrChild;

    qDebug()<<"moveSupportTipNodeByHandle: "<<"moveFlag=="<<moveFlag<<"leafNode= "<<tree->leafNodeVec[0]->point[0]<<" "<<tree->leafNodeVec[0]->point[1]<<" "<<tree->leafNodeVec[0]->point[2]<<" treeId=="<<treeId<<" tipId=="<<tree->supportTip.tipId<<" attr=="<<tree->supportTip.attr<<" attrChild=="<<tree->supportTip.attrChild;

    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    //单纯的改变m_idToSupportTipMapPtr中支撑点的坐标，并没有同步修改支撑点所在的面片信息，同时撤销重做中也没有去做这块的数据备份与同步，支撑点的移动涉及一个大面积的修改？？？？？？？？？
    SupportTip& supportTip = (*m_idToSupportTipMapPtr)[tree->supportId];
    supportTip.point = {newPos[0],newPos[1],newPos[2]};
    tree->leafNodeVec[0]->point = supportTip.point;
    tree->supportTip.point = supportTip.point;
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    //faceid 求交获取
    DrawTreePara para;//TreeSupportConfigHelper::getCurConfigId()
    drawHelperPtr->calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
    TreeEntity supportTreeTri;
    TreeEntityImf supportTreeTriImf;
    drawHelperPtr->drawTree(tree,para,supportTreeTri,supportTreeTriImf);
    supportTreeTriOut.push_back(std::move(supportTreeTri));
    supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
    //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));

    //qDebug()<<"after treeId=="<<tree->treeId<<"treeTrunckPos:"<<tree->stickNode->point[0]<<","<<tree->stickNode->point[1]<<","<<tree->stickNode->point[2];


    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
       // redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }
    //end_timer("TreeSupportHandlerHelper::moveSupportTipNodeByHandle");
    return true;
}

bool TreeSupportHandlerHelper::moveSupportTipNodeByHandleUpdate(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf)
{
    //start_timer();
    //qDebug()<<"moveSupportTipNodeByHandle: "<<"moveFlag=="<< moveFlag <<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId;
    //OneStepRecord oneStepRecord;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }
        return true;
    }
    //PreAfterDataRecord preAfterDataRecord;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityOutImf.treeEntityList;
    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;
    if(tree->isReinForceSingleTree) //单根加强支撑目前不支持uplink 的移动
        return false;
    //qDebug()<<"before treeId=="<<tree->treeId<<"treeTrunckPos:"<<tree->stickNode->point[0]<<","<<tree->stickNode->point[1]<<","<<tree->stickNode->point[2];

    //qDebug()<<"deleteOneTree treeId=="<<tree->treeId<<" tipId=="<<tree->supportTip.tipId<<"tipArr=="<<tree->supportTip.attr<<"tipChildArr=="<<tree->supportTip.attrChild;

    qDebug()<<"moveSupportTipNodeByHandle: "<<"moveFlag=="<<moveFlag<<"leafNode= "<<tree->leafNodeVec[0]->point[0]<<" "<<tree->leafNodeVec[0]->point[1]<<" "<<tree->leafNodeVec[0]->point[2]<<" treeId=="<<treeId<<" tipId=="<<tree->supportTip.tipId<<" attr=="<<tree->supportTip.attr<<" attrChild=="<<tree->supportTip.attrChild;

    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    //单纯的改变m_idToSupportTipMapPtr中支撑点的坐标，并没有同步修改支撑点所在的面片信息，同时撤销重做中也没有去做这块的数据备份与同步，支撑点的移动涉及一个大面积的修改？？？？？？？？？
    SupportTip& supportTip = (*m_idToSupportTipMapPtr)[tree->supportId];
    supportTip.point = {newPos[0],newPos[1],newPos[2]};
    tree->leafNodeVec[0]->point = supportTip.point;
    tree->supportTip.point = supportTip.point;
    if(tree->treeAttr==RETROGRADE && tree->treeChildAttr==RETROGRADE_LINE)
    {

        Traits::Point midP = (tree->bottomPointVec[0]->point + tree->supportTip.point)/2;
        tree->stickNode->point = midP;
        tree->jointPointVec[0]->point = midP;
    }
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    //faceid 求交获取
    DrawTreePara para;//TreeSupportConfigHelper::getCurConfigId()
    drawHelperPtr->calDrawtreeParaUpdate(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
    TreeEntity supportTreeTri;
    TreeEntityImf supportTreeTriImf;
    drawHelperPtr->drawTreeUpdate(tree,para,supportTreeTri,supportTreeTriImf);
    supportTreeTriOut.push_back(std::move(supportTreeTri));
    supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
    //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));

    //qDebug()<<"after treeId=="<<tree->treeId<<"treeTrunckPos:"<<tree->stickNode->point[0]<<","<<tree->stickNode->point[1]<<","<<tree->stickNode->point[2];


    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        // redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }
    //end_timer("TreeSupportHandlerHelper::moveSupportTipNodeByHandle");
    return true;
}

//不会影响到 crossbar
bool TreeSupportHandlerHelper::moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf)
{
    //start_timer();
    qDebug()<<"moveDownLinkTipNodeByHandle: "<<"moveFlag=="<< moveFlag <<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }
        return true;
    }
    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    //PreAfterDataRecord preAfterDataRecord;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityOutImf.treeEntityList;
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;
    if(tree->isGroundTree)
        return false;
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    tree->bottomPointVec[0]->point = {newPos[0],newPos[1],newPos[2]};
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    //faceid 求交获取
    DrawTreePara para;//TreeSupportConfigHelper::getCurConfigId()
    drawHelperPtr->calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
    TreeEntity supportTreeTri;
    TreeEntityImf supportTreeTriImf;
    drawHelperPtr->drawTree(tree,para,supportTreeTri,supportTreeTriImf);
    supportTreeTriOut.push_back(std::move(supportTreeTri));
    supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
    //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }
    //end_timer("TreeSupportHandlerHelper::moveDownLinkTipNodeByHandle");
    return true;
}

bool TreeSupportHandlerHelper::moveDownLinkTipNodeByHandleUpdate(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut, OneTreeMoveHandleEntityImf& entityOutImf)
{
    //start_timer();
    qDebug()<<"moveDownLinkTipNodeByHandle: "<<"moveFlag=="<< moveFlag <<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }
        return true;
    }
    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    //PreAfterDataRecord preAfterDataRecord;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityOutImf.treeEntityList;
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;
    if(tree->isGroundTree)
        return false;
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    tree->bottomPointVec[0]->point = {newPos[0],newPos[1],newPos[2]};
    if(tree->treeAttr==RETROGRADE && tree->treeChildAttr==RETROGRADE_LINE)
    {
        Traits::Point midP = (tree->bottomPointVec[0]->point + tree->supportTip.point)/2;
        tree->stickNode->point = midP;
        tree->jointPointVec[0]->point = midP;
    }
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    //faceid 求交获取
    DrawTreePara para;//TreeSupportConfigHelper::getCurConfigId()
    drawHelperPtr->calDrawtreeParaUpdate(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
    TreeEntity supportTreeTri;
    TreeEntityImf supportTreeTriImf;
    drawHelperPtr->drawTreeUpdate(tree,para,supportTreeTri,supportTreeTriImf);
    supportTreeTriOut.push_back(std::move(supportTreeTri));
    supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
    //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }
    //end_timer("TreeSupportHandlerHelper::moveDownLinkTipNodeByHandle");
    return true;
}

//只能上下方向移动,可以移动 trunck的up，dowm关节，stick与link的连接关节
//会影响到 crossbar
bool TreeSupportHandlerHelper::moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int sphereNodeId, QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityOutImf)
{
    //start_timer();
    //qDebug()<<"moveTreeSphereNodeByHandle: "<<"moveFlag=="<<moveFlag<<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId<<" sphereNodeId=="<<sphereNodeId;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }

        return true;
    }
    //PreAfterDataRecord preAfterDataRecord;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityOut.crossBarEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityOutImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityOutImf.crossBarEntityList;

    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    //移动trunck上下关节点
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;

    if(tree->isReinForceSingleTree) //单根加强支撑目前不支持移动
        return false;
    NodeMy* trunckDownNode = tree->jointPointVec[0];
    NodeMy* trunckUpNode = tree->stickNode;
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    DrawTreePara para;
    int operatorType = -1;
    if(trunckDownNode->nodeId == sphereNodeId) //移动的是 trunck 底部关节
    {
        if(tree->isGroundTree)
            return false;
        operatorType = 0;
    }
    else if(trunckUpNode->nodeId == sphereNodeId && trunckUpNode->childNodeList[0]->attr == LINK_NODE)//移动的没有stick的树的trunckUp关节
    {
        operatorType = 1;
    }
    else if(trunckUpNode->nodeId == sphereNodeId && trunckUpNode->childNodeList[0]->attr == LEAF_NODE) //没有stick的支撑，拖动trunckUp关节没有意义。
    {
        operatorType = 1;
    }
    else if(trunckUpNode->childNodeList[0]->attr == LINK_NODE && trunckUpNode->childNodeList[0]->nodeId == sphereNodeId)//移动 stick link之间的关节
    {
        operatorType = 2;
    }
    else
    {
        return false;
    }
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    if(operatorType==2)//会出现移动该关节点导致trunck部位变细的可能，比如移动中央支撑的stick就会产生这种问题。
    {
        trunckUpNode->childNodeList[0]->point = {newPos[0],newPos[1],newPos[2]}; //TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;
        drawHelperPtr->drawTree(tree,para,supportTreeTri,supportTreeTriImf);
        supportTreeTriOut.push_back(std::move(supportTreeTri));
        supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
        //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
        if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
        {
            //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }
        if(crossBarEntityList.size()>0)
        {
            operatorType = operatorType;
        }
        return true;
    }
    else if(operatorType==0) //移动trunckDown 位置后，做 downLink 的碰撞检测
    {
        //        trunckDownNode->point = {newPos[0],newPos[1],newPos[2]};
        //trunckDownNode->point[2] = newPos[2];
        Traits::Point newTrunckDownNodePos = trunckDownNode->point;
        newTrunckDownNodePos[2] = newPos[2];
        Traits::Point botP = tree->bottomPointVec[0]->point;
        Traits::Point dir = newTrunckDownNodePos - botP;
        dir.normalize();//TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        roundLineVec.clear();
        Math3DHelper::getRoundLine(botP,para.supportDownLinkDownCircleR,newTrunckDownNodePos,para.supportDownLinkUpCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);

        // 碰撞检测
        bool isHit = false;
        for (auto& seg : roundLineVec) {
            Traits::Point segDir = seg.second - seg.first;
            segDir.normalize();
            isFront = false;
            Traits::Point intersect_pt;
            bool isSomeSegInModel = false;
            bool isHitTemp = collisionCheckHelplerPtr->checkSegmentCollision(seg, intersect_pt,isSomeSegInModel);
            //bool isHitTemp = collisionCheckHelplerPtr->checkRayCollision(seg.first,segDir,true,TreeSupportConfigMy::VERTICAL,para.supportDownLinkDownCircleR,intersect_pt);
            if(isHitTemp)
            {
                isHit = true;
                break;
            }
        }
        if(isHit)
        {
            return false;
        }
        else
        {
            trunckDownNode->point[2] = newPos[2];
        }
    }
    else if(operatorType == 1) //树不论有无stick，移动trunckUp 位置有无stick 的性质不变
    {
        for(auto& treeEle:(*m_idToTreeMapPtr))
        {
            if(treeEle.second == NULL){
                continue;
            }
            if(treeEle.second->mergeToTreeId == treeId || treeEle.second->treeId == treeId)
            {
                bool isUpLink = false;
                //                trunckUpNode->point = {newPos[0],newPos[1],newPos[2]};
                //trunckUpNode->point[2] = newPos[2];
                Traits::Point newTrunckUpNodePos = trunckUpNode->point;
                newTrunckUpNodePos[2] = newPos[2];
                preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

                Traits::Point trunckUChildNodeP = trunckUpNode->childNodeList[0]->point;
                if(trunckUpNode->childNodeList[0]->attr == LEAF_NODE)
                {
                    isUpLink = true;
                }
                Traits::Point dir =  newTrunckUpNodePos - trunckUChildNodeP ;
                dir.normalize(); //TreeSupportConfigHelper::getCurConfigId()
                drawHelperPtr->calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
                roundLineVec.clear();
                if(isUpLink)
                {
                    Math3DHelper::getRoundLine(trunckUChildNodeP ,para.supportUpLinkUpCircleR,newTrunckUpNodePos,para.supportUpLinkDownCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
                }
                else
                {
                    Math3DHelper::getRoundLine(trunckUChildNodeP ,para.supportStickDownCircleR,newTrunckUpNodePos,para.supportStickUpCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
                }

                // 碰撞检测
                bool isHit = false;
                for (auto& seg : roundLineVec) {
                    //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                    Traits::Point segDir = seg.second - seg.first;
                    segDir.normalize();
                    isFront = false;
                    Traits::Point intersect_pt;
                    bool isSomeSegInModel = false;
                    bool isHitTemp = false;
                    if(isUpLink)//trunck 直接连接 link 段的 碰撞检测
                    {
                        isHitTemp = collisionCheckHelplerPtr->checkSegmentCollision(seg,isUpLink,TreeSupportConfigMy::VERTICAL,para.supportUpLinkUpCircleR, isSomeSegInModel); // supportDownLinkDownCircleR ,   para.supportDownLinkDownCircleR控制误差范围的参数，改用 supportUpLinkUpCircleR 会更合理？？？

                    }
                    else //有stick 的树的stick 段的碰撞检测
                    {
                        isHitTemp = collisionCheckHelplerPtr->checkSegmentCollision(seg, intersect_pt,isSomeSegInModel);

                    }
                    if(isHitTemp)
                    {
                        isHit = true;
                        break;
                    }
                }
                if(isHit)
                {
                    return false;
                }
                else
                {
                    trunckUpNode->point[2] = newPos[2];
                }

            }
        }
    }
    //以下只针对 operator 为 0， 1 的情况的处理
    std::vector<int> updateTreeVec;
    for(auto& treeEle:(*m_idToTreeMapPtr))//更新树
    {
        if(treeEle.second == NULL){
            continue;
        }
        if(treeEle.second->mergeToTreeId == treeId ) //归并到 treeId的树进行数据更新
        {
            NodeMy* trunckDownNode = treeEle.second->jointPointVec[0];
            NodeMy* trunckUpNode = treeEle.second->stickNode;
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);

            if(operatorType == 0)
            {
                //                trunckDownNode->point = {newPos[0],newPos[1],newPos[2]};
                trunckDownNode->point[2] = newPos[2];
            }
            else if(operatorType == 1)
            {
                //                trunckUpNode->point = {newPos[0],newPos[1],newPos[2]};
                trunckUpNode->point[2] = newPos[2];
            }
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);

            updateTreeVec.push_back(treeEle.second->treeId);
        }
    }
    updateTreeVec.push_back(tree->treeId); //当前选中的中央支撑树数据更新
    for(auto& treeId:updateTreeVec)//重新生成树，客户端更新treeid 对应的数据
    {
        TreeMy* treeTemp = (*m_idToTreeMapPtr)[treeId];
        DrawTreePara para;//TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreePara(treeTemp,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;
        drawHelperPtr->drawTree(treeTemp,para,supportTreeTri,supportTreeTriImf);
        supportTreeTriOut.push_back(std::move(supportTreeTri));
        supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
    }
    //    drawHelperPtr->writeTreeEntityList(supportTreeTriOut,"D:\\models\\treeEntityList_move.obj");

    //删除crossbar，重新生成 crossbar

    //std::vector<CrossBarMy*> needDeleCrossBarVec;
    //std::vector<int> deleteCrossbarVec;
    std::set<int> rangeTree;
    std::vector<int> needDeleCrossBarIdVecTemp;
    for(auto& ele: (*m_idToCrossBarMapPtr))
    {
        if(ele.second == NULL){
            continue;
        }
        if(ele.second->startTreeId==tree->treeId || ele.second->endTreeId==tree->treeId)
        {
            if(ele.second->startTreeId==tree->treeId)
            {
                rangeTree.insert(ele.second->endTreeId);
            }
            else
            {
                rangeTree.insert(ele.second->startTreeId);
            }
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);

            deleteCrossbarVec.push_back(ele.second->id);
            needDeleCrossBarIdVecTemp.push_back(ele.second->id);
            //needDeleCrossBarVec.push_back(ele.second);
            delete ele.second;
            ele.second = NULL; //删除数据最好在容器中直接删除掉，这样对容器的后期操作逻辑可以简化,不需要担心遗忘处理null 的情况。需要改进的地?????
        }
    }
    for(auto& crossbarIdTemp:needDeleCrossBarIdVecTemp)
    {
        (*m_idToCrossBarMapPtr).erase(crossbarIdTemp);
    }
    //更新 connect
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
    for(auto& rangeTreeId:rangeTree)
    {
        TreeMy* treeRang = (*m_idToTreeMapPtr)[rangeTreeId];
        preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        treeRang->connectTreeSet.erase(treeId);
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        tree->connectTreeSet.erase(rangeTreeId);
    }
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    if(crossBarEnable)
    {
        //生成连接 crossbar
        std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
        oneTreeConnectByHandle(tree, crossBarDataVec);
        std::map<int,CrossBarMy*> idToCrossBarMapTemp;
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
            (*m_idToCrossBarMapPtr)[crossBar->id] = crossBar;
            idToCrossBarMapTemp[crossBar->id] = crossBar;
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);


        }
        drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
        //    drawHelperPtr->writeCrossBarEntityList(crossBarEntityList,"D:\\models\\crossBarEntityList_move.obj");
        //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
        if(crossBarDataVec.size()>0) //生成的 cross 只会在两颗树之间
        {
            int startTreeId = std::get<0>(crossBarDataVec[0]);
            int endTreeId = std::get<2>(crossBarDataVec[0]);
            TreeMy* treeStart = (*m_idToTreeMapPtr)[startTreeId];
            TreeMy* treeEnd = (*m_idToTreeMapPtr)[endTreeId];
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
            treeStart->connectTreeSet.insert(endTreeId);
            treeEnd->connectTreeSet.insert(startTreeId);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
        }

    }

    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }
    //end_timer("TreeSupportHandlerHelper::moveTreeSphereNodeByHandle");
    return true;
}

bool TreeSupportHandlerHelper::moveTreeSphereNodeByHandleUpdate(MoveFlag moveFlag,int treeId,int sphereNodeId, QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntity& entityOut,OneTreeMoveHandleEntityImf& entityOutImf)
{
    //start_timer();
    //qDebug()<<"moveTreeSphereNodeByHandle: "<<"moveFlag=="<<moveFlag<<"newPos= "<<newPos[0]<<" "<<newPos[1]<<" "<<newPos[2]<<" treeId=="<<treeId<<" sphereNodeId=="<<sphereNodeId;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    bool crossBarEnable = curConfig.configOld.supportParaBar.structure.cross.enabled;
    if(moveFlag==MOVE_FLAG_START)
    {
        oneStepRecordMove.clear();
        preAfterDataRecordMove.clear();
    }
    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        if(!preAfterDataRecordMove.empty())
        {
            oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
            redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }

        return true;
    }
    //PreAfterDataRecord preAfterDataRecord;
    TreeEntityList& supportTreeTriOut = entityOut.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityOut.crossBarEntityList;
    TreeEntityListImf& supportTreeTriOutImf = entityOutImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityOutImf.crossBarEntityList;

    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    //移动trunck上下关节点
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;

    if(tree->isReinForceSingleTree) //单根加强支撑目前不支持移动
        return false;
    NodeMy* trunckDownNode = tree->jointPointVec[0];
    NodeMy* trunckUpNode = tree->stickNode;
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    bool isHitTemp;
    Traits::Point intersect_pt;
    size_t intersect_id;
    size_t highestBotIntersectId;
    bool isFront = false; // 一定初始化为 false
    DrawTreePara para;
    int operatorType = -1;
    if(trunckDownNode->nodeId == sphereNodeId) //移动的是 trunck 底部关节
    {
        if(tree->isGroundTree)
            return false;
        operatorType = 0;
    }
    else if(trunckUpNode->nodeId == sphereNodeId && trunckUpNode->childNodeList[0]->attr == LINK_NODE)//移动的没有stick的树的trunckUp关节
    {
        operatorType = 1;
    }
    else if(trunckUpNode->nodeId == sphereNodeId && trunckUpNode->childNodeList[0]->attr == LEAF_NODE) //没有stick的支撑，拖动trunckUp关节没有意义。
    {
        operatorType = 1;
    }
    else if(trunckUpNode->childNodeList[0]->attr == LINK_NODE && trunckUpNode->childNodeList[0]->nodeId == sphereNodeId)//移动 stick link之间的关节
    {
        operatorType = 2;
    }
    else
    {
        return false;
    }
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    if(operatorType==2)//会出现移动该关节点导致trunck部位变细的可能，比如移动中央支撑的stick就会产生这种问题。
    {
        trunckUpNode->childNodeList[0]->point = {newPos[0],newPos[1],newPos[2]}; //TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreeParaUpdate(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;
        drawHelperPtr->drawTreeUpdate(tree,para,supportTreeTri,supportTreeTriImf);
        supportTreeTriOut.push_back(std::move(supportTreeTri));
        supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
        //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
        if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
        {
            //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
        }
        if(crossBarEntityList.size()>0)
        {
            operatorType = operatorType;
        }
        return true;
    }
    else if(operatorType==0) //移动trunckDown 位置后，做 downLink 的碰撞检测
    {
        //        trunckDownNode->point = {newPos[0],newPos[1],newPos[2]};
        //trunckDownNode->point[2] = newPos[2];
        Traits::Point newTrunckDownNodePos = trunckDownNode->point;
        newTrunckDownNodePos[2] = newPos[2];
        Traits::Point botP = tree->bottomPointVec[0]->point;
        Traits::Point dir = newTrunckDownNodePos - botP;
        dir.normalize();//TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreeParaUpdate(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        roundLineVec.clear();
        Math3DHelper::getRoundLine(botP,para.supportDownLinkDownCircleR,newTrunckDownNodePos,para.supportDownLinkUpCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);

        // 碰撞检测
        bool isHit = false;
        for (auto& seg : roundLineVec) {
            Traits::Point segDir = seg.second - seg.first;
            segDir.normalize();
            isFront = false;
            Traits::Point intersect_pt;
            bool isSomeSegInModel = false;
            bool isHitTemp = collisionCheckHelplerPtr->checkSegmentCollision(seg, intersect_pt,isSomeSegInModel);
            //bool isHitTemp = collisionCheckHelplerPtr->checkRayCollision(seg.first,segDir,true,TreeSupportConfigMy::VERTICAL,para.supportDownLinkDownCircleR,intersect_pt);
            if(isHitTemp)
            {
                isHit = true;
                break;
            }
        }
        if(isHit)
        {
            return false;
        }
        else
        {
            trunckDownNode->point[2] = newPos[2];
        }
    }
    else if(operatorType == 1) //树不论有无stick，移动trunckUp 位置有无stick 的性质不变
    {
        for(auto& treeEle:(*m_idToTreeMapPtr))
        {
            if(treeEle.second == NULL){
                continue;
            }
            if(treeEle.second->mergeToTreeId == treeId || treeEle.second->treeId == treeId)
            {
                bool isUpLink = false;
                //                trunckUpNode->point = {newPos[0],newPos[1],newPos[2]};
                //trunckUpNode->point[2] = newPos[2];
                Traits::Point newTrunckUpNodePos = trunckUpNode->point;
                newTrunckUpNodePos[2] = newPos[2];
                preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

                Traits::Point trunckUChildNodeP = trunckUpNode->childNodeList[0]->point;
                if(trunckUpNode->childNodeList[0]->attr == LEAF_NODE)
                {
                    isUpLink = true;
                }
                Traits::Point dir =  newTrunckUpNodePos - trunckUChildNodeP ;
                dir.normalize(); //TreeSupportConfigHelper::getCurConfigId()
                drawHelperPtr->calDrawtreeParaUpdate(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
                roundLineVec.clear();
                if(isUpLink)
                {
                    Math3DHelper::getRoundLine(trunckUChildNodeP ,para.supportUpLinkUpCircleR,newTrunckUpNodePos,para.supportUpLinkDownCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
                }
                else
                {
                    Math3DHelper::getRoundLine(trunckUChildNodeP ,para.supportStickDownCircleR,newTrunckUpNodePos,para.supportStickUpCircleR,dir,TreeSupportConfigHelper::treeSupportConfig._stickSearchPort,roundLineVec);
                }

                // 碰撞检测
                bool isHit = false;
                for (auto& seg : roundLineVec) {
                    //isHitTemp = checkSegmentCollision(seg,isFromUpLinkUp,TreeSupportConfigMy::VERTICAL,r, isSomeSegInModelTemp);
                    Traits::Point segDir = seg.second - seg.first;
                    segDir.normalize();
                    isFront = false;
                    Traits::Point intersect_pt;
                    bool isSomeSegInModel = false;
                    bool isHitTemp = false;
                    if(isUpLink)//trunck 直接连接 link 段的 碰撞检测
                    {
                        isHitTemp = collisionCheckHelplerPtr->checkSegmentCollision(seg,isUpLink,TreeSupportConfigMy::VERTICAL,para.supportUpLinkUpCircleR, isSomeSegInModel); // supportDownLinkDownCircleR ,   para.supportDownLinkDownCircleR控制误差范围的参数，改用 supportUpLinkUpCircleR 会更合理？？？

                    }
                    else //有stick 的树的stick 段的碰撞检测
                    {
                        isHitTemp = collisionCheckHelplerPtr->checkSegmentCollision(seg, intersect_pt,isSomeSegInModel);

                    }
                    if(isHitTemp)
                    {
                        isHit = true;
                        break;
                    }
                }
                if(isHit)
                {
                    return false;
                }
                else
                {
                    trunckUpNode->point[2] = newPos[2];
                }

            }
        }
    }
    //以下只针对 operator 为 0， 1 的情况的处理
    std::vector<int> updateTreeVec;
    for(auto& treeEle:(*m_idToTreeMapPtr))//更新树
    {
        if(treeEle.second == NULL){
            continue;
        }
        if(treeEle.second->mergeToTreeId == treeId ) //归并到 treeId的树进行数据更新
        {
            NodeMy* trunckDownNode = treeEle.second->jointPointVec[0];
            NodeMy* trunckUpNode = treeEle.second->stickNode;
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);

            if(operatorType == 0)
            {
                //                trunckDownNode->point = {newPos[0],newPos[1],newPos[2]};
                trunckDownNode->point[2] = newPos[2];
            }
            else if(operatorType == 1)
            {
                //                trunckUpNode->point = {newPos[0],newPos[1],newPos[2]};
                trunckUpNode->point[2] = newPos[2];
            }
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEle.second),DATA_MODIFY);

            updateTreeVec.push_back(treeEle.second->treeId);
        }
    }
    updateTreeVec.push_back(tree->treeId); //当前选中的中央支撑树数据更新
    for(auto& treeId:updateTreeVec)//重新生成树，客户端更新treeid 对应的数据
    {
        TreeMy* treeTemp = (*m_idToTreeMapPtr)[treeId];
        DrawTreePara para;//TreeSupportConfigHelper::getCurConfigId()
        drawHelperPtr->calDrawtreeParaUpdate(treeTemp,tree->configId,tree->isAdaptivePara,tree->wholeScale,true,para);
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;
        drawHelperPtr->drawTreeUpdate(treeTemp,para,supportTreeTri,supportTreeTriImf);
        supportTreeTriOut.push_back(std::move(supportTreeTri));
        supportTreeTriOutImf.push_back(std::move(supportTreeTriImf));
    }
    //    drawHelperPtr->writeTreeEntityList(supportTreeTriOut,"D:\\models\\treeEntityList_move.obj");

    //删除crossbar，重新生成 crossbar

    //std::vector<CrossBarMy*> needDeleCrossBarVec;
    //std::vector<int> deleteCrossbarVec;
    std::set<int> rangeTree;
    std::vector<int> needDeleCrossBarIdVecTemp;
    for(auto& ele: (*m_idToCrossBarMapPtr))
    {
        if(ele.second == NULL){
            continue;
        }
        if(ele.second->startTreeId==tree->treeId || ele.second->endTreeId==tree->treeId)
        {
            if(ele.second->startTreeId==tree->treeId)
            {
                rangeTree.insert(ele.second->endTreeId);
            }
            else
            {
                rangeTree.insert(ele.second->startTreeId);
            }
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);

            deleteCrossbarVec.push_back(ele.second->id);
            needDeleCrossBarIdVecTemp.push_back(ele.second->id);
            //needDeleCrossBarVec.push_back(ele.second);
            delete ele.second;
            ele.second = NULL; //删除数据最好在容器中直接删除掉，这样对容器的后期操作逻辑可以简化,不需要担心遗忘处理null 的情况。需要改进的地?????
        }
    }
    for(auto& crossbarIdTemp:needDeleCrossBarIdVecTemp)
    {
        (*m_idToCrossBarMapPtr).erase(crossbarIdTemp);
    }
    //更新 connect
    preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
    for(auto& rangeTreeId:rangeTree)
    {
        TreeMy* treeRang = (*m_idToTreeMapPtr)[rangeTreeId];
        preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        treeRang->connectTreeSet.erase(treeId);
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRang),DATA_MODIFY);
        tree->connectTreeSet.erase(rangeTreeId);
    }
    preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);

    if(crossBarEnable)
    {
        //生成连接 crossbar
        std::vector<std::tuple<int,Traits::Point,int,Traits::Point>> crossBarDataVec;
        oneTreeConnectByHandle(tree, crossBarDataVec);
        std::map<int,CrossBarMy*> idToCrossBarMapTemp;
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
            (*m_idToCrossBarMapPtr)[crossBar->id] = crossBar;
            idToCrossBarMapTemp[crossBar->id] = crossBar;
            preAfterDataRecordMove.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);
            preAfterDataRecordMove.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(crossBar),DATA_ADD);


        }
        drawHelperPtr->drawConnectBranch(idToCrossBarMapTemp, crossBarEntityList,crossBarEntityListImf);
        //    drawHelperPtr->writeCrossBarEntityList(crossBarEntityList,"D:\\models\\crossBarEntityList_move.obj");
        //oneStepRecordMove.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordMove));
        if(crossBarDataVec.size()>0) //生成的 cross 只会在两颗树之间
        {
            int startTreeId = std::get<0>(crossBarDataVec[0]);
            int endTreeId = std::get<2>(crossBarDataVec[0]);
            TreeMy* treeStart = (*m_idToTreeMapPtr)[startTreeId];
            TreeMy* treeEnd = (*m_idToTreeMapPtr)[endTreeId];
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
            treeStart->connectTreeSet.insert(endTreeId);
            treeEnd->connectTreeSet.insert(startTreeId);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeStart),DATA_MODIFY);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeEnd),DATA_MODIFY);
        }

    }

    if(moveFlag==AnycubicSupport::MOVE_FLAG_END)
    {
        //redoUndoHelperPtr->pushBackOneStep(oneStepRecordMove);
    }
    //end_timer("TreeSupportHandlerHelper::moveTreeSphereNodeByHandle");
    return true;
}

int TreeSupportHandlerHelper::deleteOneTree(TreeMy* tree,PreAfterDataRecord& preAfterDataRecord)
{
    //qDebug()<<"deleteOneTree treeId=="<<tree->treeId<<" tipId=="<<tree->supportTip.tipId<<"tipArr=="<<tree->supportTip.attr<<"tipChildArr=="<<tree->supportTip.attrChild;

    int needDelHalfTreeId = -1;
    //整理与其他树之间的关联数据。归并树中的非中央支撑树与周围的树并没有形成 connect关系？？但删除了中央支撑树的 上半部分，但中央支撑树实际上还在。
    for(auto& connectTreeId:tree->connectTreeSet) //只有中央支撑树和单根树存在 connect 关系， 但是如果是在删除过程中使得中央支撑树退化成了单颗树，那么此时 connectTreeSet 会保留在暂时性的单颗树中，且这颗树是半树，紧接着会自动被删除的树
    {
        if(m_idToTreeMapPtr->find(connectTreeId) != m_idToTreeMapPtr->end())
        {//在实际测试中，luthos模型导入自动支撑后，进入手动支撑直接删除某个特定位置的支撑，会进入到此处的异常情况，但随后又没有再出现，偶发性，在生成支撑的过程中去监测数据却又正常，之后就一直正常，暂时不知道原因，只好先加上这条数据异常处理逻辑
            TreeMy* connectTree = (*m_idToTreeMapPtr)[connectTreeId];
            preAfterDataRecord.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(connectTree),DATA_MODIFY);
            connectTree->connectTreeSet.erase(tree->treeId);
            preAfterDataRecord.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(connectTree),DATA_MODIFY);
        }
        else
        {
            int i = connectTreeId;
            i++;
        }
    }
    if(tree->isMergeFrom && !tree->isMergeTo) //中央支撑树退化成单颗树，这个中央支撑树可能是半树，也可能是完成的树，半树就需要随后使用者继续删除
    {
        int cnt = 0;
        for(auto& ele:(*m_idToTreeMapPtr))
        {
            if(ele.second != nullptr)
            {
                TreeMy* treeTemp = ele.second;
                if((tree->isMergeFrom && !tree->isMergeTo) && (treeTemp->mergeToTreeId == tree->mergeToTreeId) )
                {
                    cnt++;
                }
            }
        }
        if(cnt < 2) //删除完中央支撑树的分叉树后，中央支撑变为单根支撑，不存再删除中央支撑树后，分叉树变成单颗树的逻辑，因为中央支撑树的上半部分删除时只是做隐藏处理
        {
            TreeMy* mergeToTree = (*m_idToTreeMapPtr)[tree->mergeToTreeId];
            preAfterDataRecord.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(mergeToTree),DATA_MODIFY);

            mergeToTree->isMergeFrom = false;
            mergeToTree->isMergeTo = false;
            if(mergeToTree->isHalfTree) //删除归并树的分支时，如果删除完后剩余的树是残缺半树，也就是只有 trunck 显示，那么返回需要继续删除的半树id
            {
                needDelHalfTreeId = mergeToTree->treeId; //是否需要继续紧接着通过 needDelHalfTreeId 去删除 剩余的半树由调用者决定，也可能调用地方本身就会再去执行删除 剩余的中央支撑树
            }
            preAfterDataRecord.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(mergeToTree),DATA_MODIFY);

        }
    }
    preAfterDataRecord.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_DELETE);
    preAfterDataRecord.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_DELETE);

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
    for(auto& nodePtr:tree->jointPointVec)
    {
        (*m_idToNodeMapPtr).erase(nodePtr->nodeId);
        delete nodePtr;
    }
    for(auto& nodePtr:tree->bottomPointVec)
    {
        (*m_idToNodeMapPtr).erase(nodePtr->nodeId);
        delete nodePtr;
    }
    for(auto& nodePtr:nodeVec)
    {
        (*m_idToNodeMapPtr).erase(nodePtr->nodeId);

        delete nodePtr;
    }
    (*m_idToTreeMapPtr).erase(tree->treeId);
    delete tree;
    return needDelHalfTreeId;
}
bool TreeSupportHandlerHelper::deleteOnePreviewTempTree(TreeMy*& tree)
{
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
        for(auto& nodePtr:tree->jointPointVec)
        {
            delete nodePtr;
            nodePtr = NULL;
        }
        for(auto& nodePtr:tree->bottomPointVec)
        {
            delete nodePtr;
            nodePtr = NULL;
        }
        for(auto& nodePtr:nodeVec)
        {
            delete nodePtr;
            nodePtr = NULL;
        }
        delete tree;
        tree = NULL;
    }
    return true;
}
/* 这个接口作废，原先误以为 手动绘制中有 区域删除的功能，后面确认没有这个功能
bool TreeSupportHandlerHelper::delTreeByHandle(const std::vector<int>& treeIdVecIn,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteConnectTreeCrossbarVecOut,std::vector<int>& deleteDisConnectTreeCrossbarVecOut,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::vector<PartTreeDele>&  deletePartTreeVecOut,std::vector<int>& deleteConeVecOut,std::vector<int>&  deleteSphereVecOut)
{
    //treeId 相关的coneid, 以及关联的 加强支撑
    std::vector<int> coneNodeIdVec;
    for(auto& treeIdTemp:treeIdVecIn)
    {
        if((*m_idToTreeMapPtr).find(treeIdTemp) == (*m_idToTreeMapPtr).end())
            continue;
        TreeMy* tree = (*m_idToTreeMapPtr)[treeIdTemp];
        if(tree == NULL)
            continue;
        coneNodeIdVec.push_back(tree->stickNode->nodeId);
    }

    // tree关联的 crossbar
    return true;
}
*/
// deleteConnectTreeCrossbarVecOut 因为删除tree 引起的crossbar 的删除
bool TreeSupportHandlerHelper::delTreeByHandle(const std::vector<int>& coneNodeIdVec,const std::vector<int>& crossIdVecIn,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteConnectTreeCrossbarVecOut,std::vector<int>& deleteDisConnectTreeCrossbarVecOut,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::vector<PartTreeDele>&  deletePartTreeVecOut,std::vector<int>& deleteConeVecOut,std::vector<int>&  deleteSphereVecOut)
{
    std::set<int> deleteConeSet;
    std::set<int>  deleteSphereSet;
    std::vector<int> deleteUpHalfCenterTreeVec;
    OneStepRecord oneStepRecord;
    PreAfterDataRecord preAfterRecord;

    for(auto& coneNodeId:coneNodeIdVec)
    {
        std::vector<int> deleteTreeVecTemp;
        std::vector<int> deleteCrossbarVecTemp;
        std::vector<int> deleteUpHalfCenterTreeVecTemp;
        std::vector<int> deleteDownHalfCenterTreeVecTemp;
        delTreeByHandle(coneNodeId,deleteTreeVecTemp,deleteCrossbarVecTemp,deleteUpHalfCenterTreeVecTemp,deleteDownHalfCenterTreeVecTemp,preAfterRecord,deleteConeSet,deleteSphereSet);
        for(auto& treeIdTemp:deleteTreeVecTemp)
        {
            if(std::find(deleteTreeVecOut.begin(),deleteTreeVecOut.end(),treeIdTemp) == deleteTreeVecOut.end())
            {
                deleteTreeVecOut.push_back(treeIdTemp);
            }
        }
        for(auto& treeIdTemp:deleteDownHalfCenterTreeVecTemp)
        {
            if(std::find(deleteTreeVecOut.begin(),deleteTreeVecOut.end(),treeIdTemp) == deleteTreeVecOut.end())
            {
                deleteTreeVecOut.push_back(treeIdTemp);
            }
        }
        for(auto& treeIdTemp:deleteUpHalfCenterTreeVecTemp)
        {
            if(std::find(deleteUpHalfCenterTreeVec.begin(),deleteUpHalfCenterTreeVec.end(),treeIdTemp) == deleteUpHalfCenterTreeVec.end())
            {
                deleteUpHalfCenterTreeVec.push_back(treeIdTemp);
            }
        }
        for(auto& crossbarIdTemp:deleteCrossbarVecTemp)
        {
            if(std::find(deleteConnectTreeCrossbarVecOut.begin(),deleteConnectTreeCrossbarVecOut.end(),crossbarIdTemp) == deleteConnectTreeCrossbarVecOut.end())
            {
                deleteConnectTreeCrossbarVecOut.push_back(crossbarIdTemp);
            }
        }
    }
    for(auto& treeIdTemp:deleteUpHalfCenterTreeVec) //保证最后deleteUpHalfCenterTreeVecOut中的tree一定不是被其他情况完全删除的，一定需要留下下半部分的trunck
    {
        if(std::find(deleteTreeVecOut.begin(),deleteTreeVecOut.end(),treeIdTemp) == deleteTreeVecOut.end()) //deleteTreeVecOut 存放完全删除的tree,里面没有那么才是半删除
        {
            deleteUpHalfCenterTreeVecOut.push_back(treeIdTemp);
        }
    }
    //局部删除指定局部被删除的 coneid sphereid
    for(auto& halfTreeId: deleteUpHalfCenterTreeVecOut)
    {
        PartTreeDele treeDel;
        treeDel.treeId = halfTreeId;
        TreeMy* tree = (*m_idToTreeMapPtr)[halfTreeId];
        if(tree == nullptr)
            continue;
        if(!tree->isHalfTree)
            continue;
        if(tree->isHasStick)
        {
            treeDel.coneIdVec.push_back(tree->stickNode->nodeId);
            treeDel.coneIdVec.push_back(tree->stickNode->childNodeList[0]->nodeId);
            treeDel.sphereIdVec.push_back(tree->stickNode->childNodeList[0]->nodeId);
        }
        else
        {
            treeDel.coneIdVec.push_back(tree->stickNode->nodeId);
        }
        deletePartTreeVecOut.push_back(std::move(treeDel));

    }
    deleteCrossBarByHandle( crossIdVecIn,deleteDisConnectTreeCrossbarVecOut, preAfterRecord); //因为之前删除 tree时已经删除过crossbar ，所以此时再删除能删除成功的肯定是独立于之前被删除的 tree。 独立的crossbar 被删除
    oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterRecord));
    redoUndoHelperPtr->pushBackOneStep(oneStepRecord);

    //////test
    /*
    std::cout<<"deleteTreeVec:";
    for(auto& ele:deleteTreeVec)
    {
        std::cout<<ele<<"  ";
    }
    std::cout<<std::endl;
    std::cout<<"deleteUpHalfCenterTreeVecOut:";
    for(auto& ele:deleteTreeVec)
    {
        std::cout<<ele<<"  ";
    }
    std::cout<<std::endl;
    std::cout<<"deletePartTreeVecOut:";
    for(auto& ele:deletePartTreeVecOut)
    {
        std::cout<<ele.treeId<<"  ";
    }
    std::cout<<std::endl;
    */

    return true;
}
void TreeSupportHandlerHelper::testConnectData() //先采用临时解决方案，解决崩溃connet中的支撑id在数据缓存中找不到的现象，做数据是否存在的检测处理，后续再探究为何connet中会出现这种数据异常？？？
{
    return;
    for(auto& ele:(*m_idToTreeMapPtr))
    {
        for(auto& connectTreeId:ele.second->connectTreeSet) //只有中央支撑树和单根树存在 connect 关系， 但是如果是在删除过程中使得中央支撑树退化成了单颗树，那么此时 connectTreeSet 会保留在暂时性的单颗树中，且这颗树是半树，紧接着会自动被删除的树
        {            if(m_idToTreeMapPtr->find(connectTreeId) != m_idToTreeMapPtr->end())
            {
            }
            else
            {
            }
        }
    }

}
void TreeSupportHandlerHelper::testCrossbarData()
{
    return;
    int cnt = 0;
    for(auto& ele :(*m_idToCrossBarMapPtr))
    {
        if(ele.second == NULL)
            continue;
        if ((*m_idToTreeMapPtr).find(ele.second->startTreeId) == m_idToTreeMapPtr->end())
        {
            cnt++;
            assert(false);
        }
        if ((*m_idToTreeMapPtr).find(ele.second->endTreeId) == m_idToTreeMapPtr->end())
        {
            cnt++;
            assert(false);
        }
    }
    for (auto& ele : (*m_idToTreeMapPtr))
    {
        if (ele.second == NULL)
            continue;
        if (ele.second->isMergeFrom && !ele.second->isMergeTo)
        {
            if ((*m_idToTreeMapPtr).find(ele.second->mergeToTreeId) == m_idToTreeMapPtr->end())
            {
                cnt++;
                assert(false);
            }
        }
    }
     
}
//合并树状态下，可能删除的是一个分叉，其余情况删除的是整颗树，或者整颗归并树
//deleteUpHalfCenterTreeVecOut 中央支撑的上半部分
//deleteDownHalfCenterTreeVecOut 中央支撑的下半部分
//// 删除的树中如果有单根加强树该如何处理？？？？
bool TreeSupportHandlerHelper::delTreeByHandle(int coneDownNodeId,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteCrossbarVecOut,std::vector<int>& deleteUpHalfCenterTreeVecOut,std::vector<int>& deleteDownHalfCenterTreeVecOut,PreAfterDataRecord& preAfterDataRecord,std::set<int>& deleteConeSetOut,std::set<int>& deleteSphereSet)
{
    testCrossbarData();
    //PreAfterDataRecord preAfterDataRecord;
    if((*m_idToNodeMapPtr).find(coneDownNodeId) == (*m_idToNodeMapPtr).end())
        return false;
    NodeMy* node =  (*m_idToNodeMapPtr)[coneDownNodeId];
    if(node == NULL)
        return false;
    int treeId = node->treeId; //如果node是中央支撑树的trunck，那么treeid 就是中央支撑树。
    if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
        return false;
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == NULL)
        return false;
    std::cout<<"delTreeByHandle: "<<"moveFlag=="<<"leafNode= "<<tree->leafNodeVec[0]->point[0]<<" "<<tree->leafNodeVec[0]->point[1]<<" "<<tree->leafNodeVec[0]->point[2]<<" treeAtrr=="<< tree->treeAttr<<" treeChildTree=="<< tree->treeChildAttr<<" isSmallPillar=="<< tree->isSmallPillar<<" treeId=="<<treeId<<" tipId=="<<tree->supportTip.tipId<<" attr=="<<tree->supportTip.attr<<" attrChild=="<<tree->supportTip.attrChild<<" attrChild=="<<tree->supportTip.attrChild<<std::endl;

    if(tree->isMergeFrom&& !tree->isMergeTo)
    {
        if( node->attr == TRUNCK_DOWN_NODE ) //如果传入的是归并树中的周围树的trunckID，则进行转换为中央支撑，将整个归并树删除
        {
            treeId = tree->mergeToTreeId;
            if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
                return false;
            tree = (*m_idToTreeMapPtr)[treeId];
            if(tree == NULL)
                return false;
            node =  tree->jointPointVec[0]; //转换为中央支撑树的trunck
        }
    }
    bool isDeleteMergeTree = false;
    bool isDeleteMainTreeBranch = false;
    if(!tree->isMergeFrom&& tree->isMergeTo )//中央支撑树，，如果是树的分叉则传入的
    {
        if( node->attr == TRUNCK_DOWN_NODE || node->attr == BOTTOM_TO_GROUND_NODE || node->attr == BOTTOM_TO_MODEL_NODE) //node是 trunck 部分
        {
            isDeleteMergeTree = true; //需要删除整颗归并树
        }
        else if(node->attr == TRUNCK_UP_NODE || node->attr == LINK_NODE)
        {
            if(tree->isHalfTree) //中央支撑树已经是半树了，没法再删除上半部分
                return false;
            else
                isDeleteMainTreeBranch = true; //删除的是中央树的 stick 和uplink，  这种删除可以简化逻辑，让中央支撑的stick link 不要绘制即可
        }
    }
    else if(tree->isMergeFrom&& !tree->isMergeTo) //删除的是分叉树，但分叉树所在的中央支撑树已经变成了半树，且只剩下一颗分叉树，那么用户原理上看到的其实就是一颗树的删除效果，但代码处理中是删除两颗树
    {
        TreeMy* mainCenterTree = (*m_idToTreeMapPtr)[tree->mergeToTreeId];
        if(mainCenterTree->isHalfTree)
        {
            int cnt = 0;
            for(auto& ele:(*m_idToTreeMapPtr)) //只有当前输入要删除的树作为唯一的分叉树，中央支撑树的上半部分没有显示使用，那么需要删除这两颗树
            {
                if(ele.second != nullptr)
                {
                    TreeMy* treeTemp = ele.second;
                    if((treeTemp->isMergeFrom && !treeTemp->isMergeTo) && (treeTemp->mergeToTreeId == mainCenterTree->treeId) )
                    {
                        cnt++;
                    }
                }
            }
            if(cnt==1)
            {
                isDeleteMergeTree = true; //需要删除整颗归并树 ，转换为删除中央支撑树
                treeId = tree->mergeToTreeId;
                if((*m_idToTreeMapPtr).find(treeId) == (*m_idToTreeMapPtr).end())
                    return false;
                tree = (*m_idToTreeMapPtr)[treeId];
                if(tree == NULL)
                    return false;
                node =  tree->jointPointVec[0]; //转换为中央支撑树的trunck
            }
        }
    }
    if(isDeleteMainTreeBranch) //中央支撑树肯定存在分叉，否则会退化成单颗树(退化逻辑写在deleteOneTree中 )，此处删除中央支撑树的 上半部分
    {
        preAfterDataRecord.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
        deleteUpHalfCenterTreeVecOut.push_back(treeId);
        tree->isHalfTree = true;
        preAfterDataRecord.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
        testConnectData();
        testCrossbarData();
        return true;
    }
    //删除crossbar  删除归并树或者单根树，则关联的 crossbar需要删除,且需要更新 connect关系
    if(isDeleteMergeTree || (!tree->isMergeFrom&& !tree->isMergeTo))// (!tree->isMergeFrom&& !tree->isMergeTo) 单根树，随便删除stick 或者 trunck
    {
        //std::vector<CrossBarMy*> needDeleCrossBarVec;
        std::set<int> rangeTree;
        std::vector<int> needDeleCrossBarIdVec;
        for(auto& ele: (*m_idToCrossBarMapPtr))
        {
            if(ele.second == NULL)
                continue;
            if(ele.second->startTreeId==tree->treeId || ele.second->endTreeId==tree->treeId) //tree 黏连的 cross , rangeTree 与tree 有connnect 关系的 支撑
            {
                if(ele.second->startTreeId==tree->treeId)
                {
                    rangeTree.insert(ele.second->endTreeId);
                }
                else
                {
                    rangeTree.insert(ele.second->startTreeId);
                }
                deleteCrossbarVecOut.push_back(ele.second->id);
                needDeleCrossBarIdVec.push_back(ele.second->id);
                //needDeleCrossBarVec.push_back(ele.second);
                preAfterDataRecord.preData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);
                preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(redoUndoHelperPtr->exchangeToCrossBarRecordData(ele.second),DATA_DELETE);

                //deleteUpHalfCenterTreeVecOut.push_back(treeId);
                delete ele.second;
                ele.second = NULL;
            }
        }
        for(auto& crossDeleId:needDeleCrossBarIdVec)
        {
            (*m_idToCrossBarMapPtr).erase(crossDeleId);
        }
        testConnectData();
        testCrossbarData();
        //更新 connect
        preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
        for(auto& rangeTreeId:rangeTree)
        {
            TreeMy* treeRange = (*m_idToTreeMapPtr)[rangeTreeId];
            preAfterDataRecordMove.preData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRange),DATA_MODIFY);
            treeRange->connectTreeSet.erase(treeId);
            preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(treeRange),DATA_MODIFY);
            tree->connectTreeSet.erase(rangeTreeId);
        }
        preAfterDataRecordMove.afterData.treeRecordVec.emplace_back(redoUndoHelperPtr->exchangeToTreeRecordData(tree),DATA_MODIFY);
        testConnectData();
        testCrossbarData();

    }

    if(isDeleteMergeTree) //选中的是中央支撑树的trunck,删除一群树
    {
        std::vector<int> needDelTreeVec;
        for(auto& treeEle:(*m_idToTreeMapPtr))//删除中央树的周围归并树
        {
            if(treeEle.second == NULL)
                continue;
            if(treeEle.second->mergeToTreeId == treeId )
            {
                needDelTreeVec.push_back(treeEle.second->treeId);

            }
        }
        needDelTreeVec.push_back(tree->treeId);//中央树删除， 这个中央支撑树可能是半树
        for(auto& treeIdTemp:needDelTreeVec)
        {
            TreeMy* treeTemp = (*m_idToTreeMapPtr)[treeIdTemp];
            deleteTreeVecOut.push_back(treeIdTemp);
            (*m_idToSupportTipMapPtr).erase(tree->supportTip.tipId); // 删除的树中如果有单根加强树该如何处理？？？？
            deleteOneTree(treeTemp,preAfterDataRecord);
            testConnectData();
            testCrossbarData();
        }


    }
    else // 不是删除整颗归并树，则要么是归并树的分叉树枝，要么是单根支撑树
    {// 删除归并树的分支时，主干如果是半树则可能在删除最后一个分支时需要删除中央半树, 这种特殊逻辑在上述代码中会转换为删除中央支撑树的trunck部分引起的归并树删除
        deleteTreeVecOut.push_back(tree->treeId);
        int needDelHalfTreeId = deleteOneTree(tree,preAfterDataRecord);
        testConnectData();
        testCrossbarData();
        if(needDelHalfTreeId > 0) //逻辑上讲，不可能再跑如这个区域，这种情况已经转换为 if(isDeleteMergeTree){}的处理情况
        {
            TreeMy* needDelHalfTree = (*m_idToTreeMapPtr)[needDelHalfTreeId];
            deleteOneTree(needDelHalfTree,preAfterDataRecord);
            deleteDownHalfCenterTreeVecOut.push_back(needDelHalfTreeId); //deleteDownHalfCenterTreeVecOut  一颗树，trunck的上半部分是 tree1, tree1 嫁接在 中央支撑tree2上，但tree2的上半部分已经删除，删除，只剩下 下半部分，所以这个剩下下半部分的tree2 在 tree1 被删除时也要跟随被删除。
            testConnectData();
            testCrossbarData();
        }
    }
    testCrossbarData();
    return true;
}

bool TreeSupportHandlerHelper::getTreeFeature(int treeId,TreeFeature& treeFeature)
{
    TreeMy* tree = (*m_idToTreeMapPtr)[treeId];
    if(tree == nullptr)
        return false;
    treeFeature.treeAttr = tree->treeAttr;
    treeFeature.isGroundTree = tree->isGroundTree;
    treeFeature.isValid = tree->isValid;
    treeFeature.treeId = tree->treeId;
    treeFeature.supportId = tree->supportId;
    treeFeature.isAdaptivePara = tree->isAdaptivePara;
    treeFeature.wholeScale = tree->wholeScale;
    treeFeature.retrogradeScale = tree->retrogradeScale;
    treeFeature.upLinkScale = tree->upLinkScale;
    treeFeature.isHasStick = tree->isHasStick;
    treeFeature.isMergeFrom = tree->isMergeFrom;
    treeFeature.isMergeTo = tree->isMergeTo;
    treeFeature.mergeToTreeId = tree->mergeToTreeId;
    treeFeature.isSmallPillar = tree->isSmallPillar;
    treeFeature.isReinForceSingleTree = tree->isReinForceSingleTree;
    treeFeature.connectTreeSet = tree->connectTreeSet;
    treeFeature.lowestCrossBarH = tree->lowestCrossBarH;
    treeFeature.heighestCrossBarH = tree->heighestCrossBarH;



    return true;
}
/*
//得到显示中的 coneid, sphereid,这些会被删除
bool TreeSupportHandlerHelper::treeNeedDelConeAndSphere(int treeId,std::set<int>& coneIdSet,std::set<int>& sphereIdSet)
{
    if()
}
//得到中央树转变成半树时需要删除的cone 和shpere
bool TreeSupportHandlerHelper::treeToHalfNeedDeleConeAndSphere(int treeId,std::set<int>& coneIdSet,std::set<int>& sphereIdSet)
{

}
*/
