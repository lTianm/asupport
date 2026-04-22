
#include "TreeSupportRedoUndoHelper.h"
#include "TreeSupportConfigHelper.h"
#include "Mesh/IO/IO.h"

void TreeSupportRedoUndoHelper::initTreeSupportRedoUndoHelper(TreeSupportDrawHelper* drawHelperTemp,std::map<int,TreeMy*>* idToTreeMapPtr,std::map<int,NodeMy*>* idToNodeMapPtr,std::map<int,CrossBarMy*>* idToCrossBarMapPtr,int* baseConfigIdPtr,int* baseConfigIdPrePtr)
{
    drawHelper = drawHelperTemp;
    m_idToNodeMapPtr = idToNodeMapPtr;
    m_idToTreeMapPtr = idToTreeMapPtr;
    m_idToCrossBarMapPtr = idToCrossBarMapPtr;
    m_baseConfigIdPtr = baseConfigIdPtr;
    m_baseConfigIdPrePtr = baseConfigIdPrePtr;
}

bool TreeSupportRedoUndoHelper::copyNodeMyToNodeRecord(NodeMy* nodeMy,std::map<int,int>& nodeMyIdToRecordIdMap,NodeRecord* nodeRecord)
{
    if(nodeMy->pre != nullptr)
        nodeRecord->pre = m_idToRecordNodeMap[nodeMyIdToRecordIdMap[nodeMy->pre->nodeId]];
    else
        nodeRecord->pre = nullptr;
    nodeRecord->point = nodeMy->point;
    nodeRecord->normal = nodeMy->normal;
    nodeRecord->nodeId = nodeMy->nodeId;
    nodeRecord->treeId = nodeMy->treeId;
    nodeRecord->attr = nodeMy->attr;
    nodeRecord->isValid = nodeMy->isValid;
    for(auto& nodeChild:nodeMy->childNodeList)
    {
        nodeRecord->childNodeList.push_back(m_idToRecordNodeMap[nodeMyIdToRecordIdMap[nodeChild->nodeId]]);
    }
    return true;
}
bool TreeSupportRedoUndoHelper::copyNodeRecordToNodeRecord(NodeRecord* nodeRecordIn,std::map<int,int>& nodeRecordInIdToRecordIdMap,NodeRecord* nodeRecord)
{
    if(nodeRecordIn->pre != nullptr)
        nodeRecord->pre = m_idToRecordNodeMap[nodeRecordInIdToRecordIdMap[nodeRecordIn->pre->nodeIdRecord]];
    else
        nodeRecord->pre = nullptr;
    nodeRecord->point = nodeRecordIn->point;
    nodeRecord->normal = nodeRecordIn->normal;
    nodeRecord->nodeId = nodeRecordIn->nodeId;
    nodeRecord->treeId = nodeRecordIn->treeId;
    nodeRecord->attr = nodeRecordIn->attr;
    nodeRecord->isValid = nodeRecordIn->isValid;
    for(auto& nodeChild:nodeRecordIn->childNodeList)
    {
        nodeRecord->childNodeList.push_back(m_idToRecordNodeMap[nodeRecordInIdToRecordIdMap[nodeChild->nodeIdRecord]]);
    }
    return true;
}
bool TreeSupportRedoUndoHelper::copyNodeRecordToNodeMy(NodeRecord* nodeRecord,std::map<int,int>& recordIdToNodeMyIdMap,NodeMy* nodeMy)
{
    if(nodeRecord->pre != nullptr)
        nodeMy->pre = (*m_idToNodeMapPtr)[recordIdToNodeMyIdMap[nodeRecord->pre->nodeIdRecord]];
    else
        nodeMy->pre = nullptr;
    nodeMy->point = nodeRecord->point;
    nodeMy->normal = nodeRecord->normal;
    nodeMy->nodeId = nodeRecord->nodeId;
    nodeMy->treeId = nodeRecord->treeId;
    nodeMy->attr = nodeRecord->attr;
    nodeMy->isValid = nodeRecord->isValid;
    for(auto& nodeRecordChild:nodeRecord->childNodeList)
    {
        nodeMy->childNodeList.push_back((*m_idToNodeMapPtr)[recordIdToNodeMyIdMap[nodeRecordChild->nodeIdRecord]]);
    }
    return true;
}

bool TreeSupportRedoUndoHelper::createNodeRecord(NodeMy* nodeMy,std::map<int,int>& nodeMyIdToRecordIdMap,NodeRecord*& nodeRecord)
{
    int nodeMyId = nodeMy->nodeId;
    auto itr =  nodeMyIdToRecordIdMap.find(nodeMyId);
    if(itr != nodeMyIdToRecordIdMap.end())
        return false;
    nodeRecord = new NodeRecord();
    nodeRecord->nodeIdRecord = TreeSupportConfigHelper::getRecordID();
    nodeMyIdToRecordIdMap[nodeMyId] = nodeRecord->nodeIdRecord;
    m_idToRecordNodeMap[nodeRecord->nodeIdRecord] =  nodeRecord;
    return true;
}

bool TreeSupportRedoUndoHelper::createNodeRecord(NodeRecord* nodeRecordIn,std::map<int,int>& nodeRecordInIdToRecordIdMap,NodeRecord*& nodeRecord)
{
    int nodeRecordInId = nodeRecordIn->nodeIdRecord;
    auto itr =  nodeRecordInIdToRecordIdMap.find(nodeRecordInId);
    if(itr != nodeRecordInIdToRecordIdMap.end())
        return false;
    nodeRecord = new NodeRecord();
    nodeRecord->nodeIdRecord = TreeSupportConfigHelper::getRecordID();
    nodeRecordInIdToRecordIdMap[nodeRecordInId] = nodeRecord->nodeIdRecord;
    m_idToRecordNodeMap[nodeRecord->nodeIdRecord] =  nodeRecord;
    return true;
}
bool TreeSupportRedoUndoHelper::createNodeMy(NodeRecord*& nodeRecord,std::map<int,int>& recordIdToNodeMyIdMap,NodeMy*& nodeMy)
{
    int nodeIdRecord = nodeRecord->nodeIdRecord;
    auto itr =  recordIdToNodeMyIdMap.find(nodeIdRecord);
    if(itr != recordIdToNodeMyIdMap.end())
        return false;
    nodeMy = new NodeMy();
    nodeMy->nodeId = nodeRecord->nodeId;
    recordIdToNodeMyIdMap[nodeRecord->nodeIdRecord] = nodeMy->nodeId;
    (*m_idToNodeMapPtr)[nodeMy->nodeId] =  nodeMy;
    return true;
}

//一定要保持自下而上的关系进行建立node,否则链接关系会出错
bool TreeSupportRedoUndoHelper::createNodeRecordWithLinkRelation(NodeMy* nodeMy,std::map<int,int>& nodeMyIdToRecordIdMap,NodeRecord*& nodeRecord)
{
    int nodeMyId = nodeMy->nodeId;
    auto itr =  nodeMyIdToRecordIdMap.find(nodeMyId);
    if(itr != nodeMyIdToRecordIdMap.end())
        return false;
    createNodeRecord(nodeMy,nodeMyIdToRecordIdMap,nodeRecord);
    if(nodeMy->pre == nullptr)
        nodeRecord->pre = nullptr;
    else
        nodeRecord->pre = m_idToRecordNodeMap[nodeMyIdToRecordIdMap[nodeMy->pre->nodeId]];

    for(auto& childNodeMy:nodeMy->childNodeList)
    {
        NodeRecord* nodeRecordChild = nullptr;
        createNodeRecordWithLinkRelation(childNodeMy, nodeMyIdToRecordIdMap,nodeRecordChild);
    }

    return true;
}
bool TreeSupportRedoUndoHelper::createNodeRecordWithLinkRelation(NodeRecord* nodeRecordIn,std::map<int,int>& nodeRecordIdToRecordIdMap,NodeRecord*& nodeRecord)
{
    int nodeRecordId = nodeRecordIn->nodeIdRecord;
    auto itr =  nodeRecordIdToRecordIdMap.find(nodeRecordId);
    if(itr != nodeRecordIdToRecordIdMap.end())
        return false;
    createNodeRecord(nodeRecordIn,nodeRecordIdToRecordIdMap,nodeRecord);
    if(nodeRecordIn->pre == nullptr)
        nodeRecord->pre = nullptr;
    else
        nodeRecord->pre = m_idToRecordNodeMap[nodeRecordIdToRecordIdMap[nodeRecordIn->pre->nodeIdRecord]];

    for(auto& childNodeMy:nodeRecordIn->childNodeList)
    {
        NodeRecord* nodeRecordChild = nullptr;
        createNodeRecordWithLinkRelation(childNodeMy, nodeRecordIdToRecordIdMap,nodeRecordChild);
    }

    return true;
}
bool TreeSupportRedoUndoHelper::createNodeMyWithLinkRelation(NodeRecord*  nodeRecord,std::map<int,int>& recordIdToNodeMyIdMap,NodeMy* nodeMy)
{
    int nodeRecordId = nodeRecord->nodeIdRecord;
    auto itr =  recordIdToNodeMyIdMap.find(nodeRecordId);
    if(itr != recordIdToNodeMyIdMap.end())
        return false;
    createNodeMy( nodeRecord,recordIdToNodeMyIdMap,nodeMy);
    if(nodeRecord->pre == nullptr)
        nodeMy->pre = NULL;
    else
        nodeMy->pre = (*m_idToNodeMapPtr)[recordIdToNodeMyIdMap[nodeRecord->pre->nodeIdRecord]];

    for(auto& childNodeRecord:nodeRecord->childNodeList)
    {
        NodeMy* nodeMyChild = nullptr;
        createNodeMyWithLinkRelation(childNodeRecord, recordIdToNodeMyIdMap,nodeMyChild);
    }

    return true;
}
TreeMy* TreeSupportRedoUndoHelper::exchangeToTreeMyData(TreeRecord* treeRecord)
{
    TreeMy* treeMy = new TreeMy();
    treeMy->treeId = treeRecord->treeId;
    (*m_idToTreeMapPtr)[treeMy->treeId] = treeMy;
    treeMy->treeAttr =treeRecord->treeAttr;
    treeMy->treeChildAttr =treeRecord->treeChildAttr;
    treeMy->isGroundTree =treeRecord->isGroundTree;
    treeMy->isValid =treeRecord->isValid;
    treeMy->configId =treeRecord->configId;
    treeMy->supportTip =treeRecord->supportTip;
    treeMy->supportId =treeRecord->supportId;
    treeMy->isAdaptivePara =treeRecord->isAdaptivePara;
    treeMy->wholeScale =treeRecord->wholeScale;
    treeMy->retrogradeScale =treeRecord->retrogradeScale;
    treeMy->upLinkScale =treeRecord->upLinkScale;
    treeMy->isHasStick =treeRecord->isHasStick;
    treeMy->isMergeFrom =treeRecord->isMergeFrom;
    treeMy->isMergeTo =treeRecord->isMergeTo;
    treeMy->mergeToTreeId =treeRecord->mergeToTreeId;
    treeMy->isSmallPillar =treeRecord->isSmallPillar;
    treeMy->isReinForceSingleTree =treeRecord->isReinForceSingleTree;
    //treeMy->connectTreeSet =treeRecord->connectTreeSet;
    for(auto& ele:treeRecord->connectTreeSet)
    {
        treeMy->connectTreeSet.insert(ele);
    }
    treeMy->lowestCrossBarH =treeRecord->lowestCrossBarH;
    treeMy->heighestCrossBarH =treeRecord->heighestCrossBarH;
    treeMy->upEmbedDistanceInPart =treeRecord->upEmbedDistanceInPart;
    treeMy->isHalfTree =treeRecord->isHalfTree;
    //完成  nodeRecord 到 nodeMy  的创建与映射
    std::map<int,int> recordIdToNodeMyIdMap;
    for(auto& bottomEle:treeRecord->bottomPointVec)
    {
        NodeMy* nodeMy;
        createNodeMyWithLinkRelation(bottomEle,recordIdToNodeMyIdMap, nodeMy);
    }
    for(auto& jointPointEle:treeRecord->jointPointVec)
    {
        NodeMy* nodeMy;
        createNodeMyWithLinkRelation(jointPointEle,recordIdToNodeMyIdMap, nodeMy);
    }
    NodeMy* nodeMy;
    createNodeMyWithLinkRelation(treeRecord->stickNode,recordIdToNodeMyIdMap, nodeMy);
    for(auto& nodeEle:recordIdToNodeMyIdMap)
    {
        copyNodeRecordToNodeMy(m_idToRecordNodeMap[nodeEle.first] ,recordIdToNodeMyIdMap,(*m_idToNodeMapPtr)[nodeEle.second]);
    }
    //指针关系维护
    treeMy->stickNode = (*m_idToNodeMapPtr)[recordIdToNodeMyIdMap[treeRecord->stickNode->nodeIdRecord]];
    for(auto& bottomEle:treeRecord->bottomPointVec)
    {
        treeMy->bottomPointVec.push_back((*m_idToNodeMapPtr)[recordIdToNodeMyIdMap[bottomEle->nodeIdRecord]]);
    }
    for(auto& jointPointEle:treeRecord->jointPointVec)
    {
        treeMy->jointPointVec.push_back((*m_idToNodeMapPtr)[recordIdToNodeMyIdMap[jointPointEle->nodeIdRecord]]);
    }
    for(auto& leafNodeEle:treeRecord->leafNodeVec)
    {
        treeMy->leafNodeVec.push_back((*m_idToNodeMapPtr)[recordIdToNodeMyIdMap[leafNodeEle->nodeIdRecord]]);
    }
    return treeMy;
}
//深拷贝，及node的链接关系，指针关系的维护
TreeRecord* TreeSupportRedoUndoHelper::exchangeToTreeRecordData(TreeMy* treeMy)
{
    TreeRecord* treeRecord = new TreeRecord();
    treeRecord->treeIdRecord = TreeSupportConfigHelper::getRecordID();
    m_idToRecordTreeMap[treeRecord->treeIdRecord] = treeRecord;
    treeRecord->treeAttr =treeMy->treeAttr;
    treeRecord->treeChildAttr =treeMy->treeChildAttr;
    treeRecord->isGroundTree =treeMy->isGroundTree;
    treeRecord->isValid =treeMy->isValid;
    treeRecord->treeId =treeMy->treeId;
    treeRecord->configId =treeMy->configId;
    treeRecord->supportTip =treeMy->supportTip;
    treeRecord->supportId =treeMy->supportId;
    treeRecord->isAdaptivePara =treeMy->isAdaptivePara;
    treeRecord->wholeScale =treeMy->wholeScale;
    treeRecord->retrogradeScale =treeMy->retrogradeScale;
    treeRecord->upLinkScale =treeMy->upLinkScale;
    treeRecord->isHasStick =treeMy->isHasStick;
    treeRecord->isMergeFrom =treeMy->isMergeFrom;
    treeRecord->isMergeTo =treeMy->isMergeTo;
    treeRecord->mergeToTreeId =treeMy->mergeToTreeId;
    treeRecord->isSmallPillar =treeMy->isSmallPillar;
    treeRecord->isReinForceSingleTree =treeMy->isReinForceSingleTree;
    //treeRecord->connectTreeSet =treeMy->connectTreeSet;
    for(auto& ele:treeMy->connectTreeSet)
    {
        treeRecord->connectTreeSet.insert(ele);
    }
    treeRecord->lowestCrossBarH =treeMy->lowestCrossBarH;
    treeRecord->heighestCrossBarH =treeMy->heighestCrossBarH;
    treeRecord->upEmbedDistanceInPart =treeMy->upEmbedDistanceInPart;
    treeRecord->isHalfTree =treeMy->isHalfTree;

    //完成 nodeMy 到 nodeRecord  的创建与映射
    std::map<int,int> nodeMyIdToRecordIdMap;
    for(auto& bottomEle:treeMy->bottomPointVec)
    {
        NodeRecord* nodeRecord;
        createNodeRecordWithLinkRelation(bottomEle,nodeMyIdToRecordIdMap, nodeRecord);
    }
    for(auto& jointPointEle:treeMy->jointPointVec)
    {
        NodeRecord* nodeRecord;
        createNodeRecordWithLinkRelation(jointPointEle,nodeMyIdToRecordIdMap, nodeRecord);
    }
    NodeRecord* nodeRecord;
    createNodeRecordWithLinkRelation(treeMy->stickNode,nodeMyIdToRecordIdMap, nodeRecord);

    for(auto& nodeEle:nodeMyIdToRecordIdMap)
    {
        copyNodeMyToNodeRecord((*m_idToNodeMapPtr)[nodeEle.first],nodeMyIdToRecordIdMap,m_idToRecordNodeMap[nodeEle.second]);
    }
    //指针关系维护
    treeRecord->stickNode = m_idToRecordNodeMap[nodeMyIdToRecordIdMap[treeMy->stickNode->nodeId]];
    for(auto& bottomEle:treeMy->bottomPointVec)
    {
        treeRecord->bottomPointVec.push_back(m_idToRecordNodeMap[nodeMyIdToRecordIdMap[bottomEle->nodeId]]);
    }
    for(auto& jointPointEle:treeMy->jointPointVec)
    {
        treeRecord->jointPointVec.push_back(m_idToRecordNodeMap[nodeMyIdToRecordIdMap[jointPointEle->nodeId]]);
    }
    for(auto& leafNodeEle:treeMy->leafNodeVec)
    {
        treeRecord->leafNodeVec.push_back(m_idToRecordNodeMap[nodeMyIdToRecordIdMap[leafNodeEle->nodeId]]);
    }

    return treeRecord;
}

CrossBarRecord* TreeSupportRedoUndoHelper::exchangeToCrossBarRecordData(CrossBarMy* crossBarMy)
{
    CrossBarRecord* crossBarRecord = new CrossBarRecord();
    crossBarRecord->idRecord = TreeSupportConfigHelper::getRecordID();
    m_idToRecordCrossBarMap[crossBarRecord->idRecord] = crossBarRecord;
    crossBarRecord->id = crossBarMy->id;
    crossBarRecord->startTreeId = crossBarMy->startTreeId;
    crossBarRecord->endTreeId = crossBarMy->endTreeId;
    crossBarRecord->startPoint = crossBarMy->startPoint;
    crossBarRecord->endPoint = crossBarMy->endPoint;
    crossBarRecord->configId = crossBarMy->configId;
    crossBarRecord->isValid = crossBarMy->isValid;
    return crossBarRecord;
}
CrossBarMy* TreeSupportRedoUndoHelper::exchangeToCrossBarMyData(CrossBarRecord* crossBarRecord)
{
    CrossBarMy* crossBarMy = new CrossBarMy();
    crossBarMy->id = crossBarRecord->id;
    (*m_idToCrossBarMapPtr)[crossBarMy->id] = crossBarMy;

    crossBarMy->startTreeId = crossBarRecord->startTreeId;
    crossBarMy->endTreeId = crossBarRecord->endTreeId;
    crossBarMy->startPoint = crossBarRecord->startPoint;
    crossBarMy->endPoint = crossBarRecord->endPoint;
    crossBarMy->configId = crossBarRecord->configId;
    crossBarMy->isValid = crossBarRecord->isValid;
    return crossBarMy;
}

bool TreeSupportRedoUndoHelper::pushBackOneStep(OneStepRecord& oneStep)
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base pushBackOneStep to tempStack"<<std::endl;
#endif

     visiteConfigRedoUndo();
    filterOneStepRecord(oneStep);
    operatorRecord.push_back(std::move(oneStep));
    clearRedoRecord();
    if(operatorRecord.size() > m_maxRollbackNum)
    {
        operatorBufferRecord.push_back(operatorRecord[0]); //浅拷贝就行
        operatorRecord.erase(operatorRecord.begin());
    }
    clearRedoHistoryRecord();
     visiteConfigRedoUndo();
    return true;
}
bool TreeSupportRedoUndoHelper::pushOneStepToHistory(OneStepRecord& oneStep)
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base pushOneStepToHistory"<<std::endl;
#endif

     visiteConfigRedoUndo();
    filterOneStepRecord(oneStep);
    operatorHistoryRecord.push_back(std::move(oneStep));
    clearRedoRecord();
    clearRedoHistoryRecord();
     visiteConfigRedoUndo();
    return true;
}
bool TreeSupportRedoUndoHelper::deleteTreeRecord(TreeRecord* treeRecord)
{
    std::vector<NodeRecord*> nodeVec;
    std::set<NodeRecord*> drawNodeSet;
    drawNodeSet.insert(treeRecord->stickNode);
    nodeVec.push_back(treeRecord->stickNode);
    while(drawNodeSet.size())
    {
        const auto& itr = drawNodeSet.begin();
        NodeRecord* curNode = *itr;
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
    for(auto& nodePtr:treeRecord->jointPointVec)
    {
        //m_idToRecordNodeMap[nodePtr->nodeIdRecord] = NULL;
        m_idToRecordNodeMap.erase(nodePtr->nodeIdRecord);

        delete nodePtr;
    }
    for(auto& nodePtr:treeRecord->bottomPointVec)
    {
        //m_idToRecordNodeMap[nodePtr->nodeIdRecord] = NULL;
        m_idToRecordNodeMap.erase(nodePtr->nodeIdRecord);

        delete nodePtr;
    }
    for(auto& nodePtr:nodeVec)
    {
        //m_idToRecordNodeMap[nodePtr->nodeIdRecord] = NULL;
        m_idToRecordNodeMap.erase(nodePtr->nodeIdRecord);
        delete nodePtr;
    }
    //m_idToRecordTreeMap[treeRecord->treeIdRecord] = NULL;
    m_idToRecordTreeMap.erase(treeRecord->treeIdRecord);
    delete treeRecord;
    return true;
}
bool TreeSupportRedoUndoHelper::deleteCrossBarRecord(CrossBarRecord* treeRecord)
{
    //m_idToRecordCrossBarMap[treeRecord->idRecord] = NULL;
    m_idToRecordCrossBarMap.erase(treeRecord->idRecord);
    delete treeRecord;
    return true;
}
bool TreeSupportRedoUndoHelper::filterOneStepRecord(OneStepRecord& oneStepRecord)
{
    for(auto& preAfterDataRecord:oneStepRecord.PreAfterDataVecRecord )//代码调整后，这个数组中就一个元素
    {
        filterPreAfterDataRecord(preAfterDataRecord); // preAfterDataRecord 作为输入又作为输出，作为输入又很多操作序列，作为输出是压缩后作为一条操作记录
    }

    return true;
}
//这种过滤后会存在数据变化类型的归并，比如 pre 是modify,
//早期经过大量测试验证通过的写法
bool TreeSupportRedoUndoHelper::filterPreAfterDataRecord2(PreAfterDataRecord& preAfterDataRecord)
{
    int curIndex = 0;
    while(preAfterDataRecord.preData.treeRecordVec.size())
    {
        TreeRecord* treeRecordCur = preAfterDataRecord.preData.treeRecordVec[curIndex].first;
        for(int i=curIndex+1;i<preAfterDataRecord.preData.treeRecordVec.size();i++)
        {
            int size = preAfterDataRecord.preData.treeRecordVec.size();
            TreeRecord* treeRecordI = preAfterDataRecord.preData.treeRecordVec[i].first;
            if(treeRecordI->treeId == treeRecordCur->treeId)
            {
                deleteTreeRecord(treeRecordI);
                preAfterDataRecord.preData.treeRecordVec.erase(preAfterDataRecord.preData.treeRecordVec.begin()+i);
                i--;
            }
        }
        curIndex++;
        if(curIndex >= preAfterDataRecord.preData.treeRecordVec.size())
            break;
    }
    curIndex = 0;
    while(preAfterDataRecord.preData.crossBarRecordVec.size())
    {
        CrossBarRecord* crossBarRecordCur = preAfterDataRecord.preData.crossBarRecordVec[curIndex].first;
        for(int i=curIndex+1;i<preAfterDataRecord.preData.crossBarRecordVec.size();i++)
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.preData.crossBarRecordVec[i].first;
            if(crossBarRecordI->id == crossBarRecordCur->id)
            {
                deleteCrossBarRecord(crossBarRecordI);
                preAfterDataRecord.preData.crossBarRecordVec.erase(preAfterDataRecord.preData.crossBarRecordVec.begin()+i);
                i--;
            }
        }
        curIndex++;
        if(curIndex >= preAfterDataRecord.preData.crossBarRecordVec.size())
            break;
    }
    curIndex = preAfterDataRecord.afterData.treeRecordVec.size()-1;
    int loopCnt = 0;
    while(preAfterDataRecord.afterData.treeRecordVec.size())
    {
        TreeRecord* treeRecordCur = preAfterDataRecord.afterData.treeRecordVec[curIndex].first; //随着删除
        for(int i=curIndex-1;i>=0;i--)
        {
            TreeRecord* treeRecordI = preAfterDataRecord.afterData.treeRecordVec[i].first;
            if(treeRecordI->treeId == treeRecordCur->treeId)
            {
                deleteTreeRecord(treeRecordI);
                preAfterDataRecord.afterData.treeRecordVec.erase(preAfterDataRecord.afterData.treeRecordVec.begin()+i);
                //i++; 此处不用++， 照常在for循环中 -- 到前一个序号即可，删除不会影响到前面的序号
            }
        }
        loopCnt++;
        curIndex = preAfterDataRecord.afterData.treeRecordVec.size()-1;
        curIndex -= loopCnt;
        if(curIndex < 0)
            break;
    }
    curIndex = preAfterDataRecord.afterData.crossBarRecordVec.size()-1;
    loopCnt = 0;
    while(preAfterDataRecord.afterData.crossBarRecordVec.size())
    {
        CrossBarRecord* crossBarRecordCur = preAfterDataRecord.afterData.crossBarRecordVec[curIndex].first;
        for(int i=curIndex-1;i>=0;i--)
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.afterData.crossBarRecordVec[i].first;
            if(crossBarRecordCur->id == crossBarRecordI->id)
            {
                deleteCrossBarRecord(crossBarRecordI);
                preAfterDataRecord.afterData.crossBarRecordVec.erase(preAfterDataRecord.afterData.crossBarRecordVec.begin()+i);
                //i++;
            }
        }
        loopCnt++;
        curIndex--;
        curIndex = preAfterDataRecord.afterData.crossBarRecordVec.size()-1;
        curIndex -= loopCnt;
        if(curIndex < 0)
            break;
    }
    //crossbar 在trunck拖动编辑中会不断的自动添加删除，这种中和效果的半途crossbar可以过滤掉
    //tree的拖动原则上也会有不断地modify 操作，但在上述的首尾操作保留的处理下中间操作会被过滤掉。
    for(auto itrPre =preAfterDataRecord.preData.crossBarRecordVec.begin();itrPre != preAfterDataRecord.preData.crossBarRecordVec.end(); )
    {
        if(itrPre->second == OPERATOR_ADD )
        {
            bool isDelete = false;
            for(auto itrAfter =preAfterDataRecord.afterData.crossBarRecordVec.begin();itrAfter != preAfterDataRecord.afterData.crossBarRecordVec.end(); )
            {
                if(itrPre->first->id==itrAfter->first->id && itrAfter->second == OPERATOR_DELETE )
                {
                    CrossBarRecord* crossBarRecordAfter = itrAfter->first;
                    deleteCrossBarRecord(crossBarRecordAfter);
                    preAfterDataRecord.afterData.crossBarRecordVec.erase(itrAfter);
                    isDelete = true;
                    break;
                }
                itrAfter++;
            }
            if(isDelete)
            {
                CrossBarRecord* crossBarRecordPre = itrPre->first;
                deleteCrossBarRecord(crossBarRecordPre);
                itrPre = preAfterDataRecord.preData.crossBarRecordVec.erase(itrPre);

            }
            else
            {
                itrPre++;
            }
        }
        else
        {
            itrPre++;
        }
    }
    return true;
}

bool TreeSupportRedoUndoHelper::filterPreAfterDataRecord3(PreAfterDataRecord& preAfterDataRecord)
{
    PreAfterDataRecord preAfterDataRecordNew;
    preAfterDataRecordNew.afterData.baseGeo = preAfterDataRecord.afterData.baseGeo;
    preAfterDataRecordNew.preData.baseGeo = preAfterDataRecord.preData.baseGeo;
    preAfterDataRecordNew.afterData.baseConfigId = preAfterDataRecord.afterData.baseConfigId;
    preAfterDataRecordNew.preData.baseConfigId = preAfterDataRecord.preData.baseConfigId;
    int curIndex = 0;
    std::vector<bool> deleteIndexPreTreeFlagV;
    std::vector<bool> deleteIndexPreCrossFlagV;
    std::vector<bool> deleteIndexAfterTreeFlagV;
    std::vector<bool> deleteIndexAfterCrossFlagV;
    deleteIndexPreTreeFlagV.resize(preAfterDataRecord.preData.treeRecordVec.size(),false);
    while(curIndex < preAfterDataRecord.preData.treeRecordVec.size())
    {
        if(deleteIndexPreTreeFlagV[curIndex])
        {
            curIndex++;
            continue;
        }
        TreeRecord* treeRecordCur = preAfterDataRecord.preData.treeRecordVec[curIndex].first;
        for(int i=curIndex+1;i<preAfterDataRecord.preData.treeRecordVec.size();i++)
        {
            int size = preAfterDataRecord.preData.treeRecordVec.size();
            TreeRecord* treeRecordI = preAfterDataRecord.preData.treeRecordVec[i].first;
            if(treeRecordI->treeId == treeRecordCur->treeId)
            {
                deleteIndexPreTreeFlagV[i] = true;
            }
        }
        curIndex++;
    }
    curIndex = 0;
    deleteIndexPreCrossFlagV.resize(preAfterDataRecord.preData.crossBarRecordVec.size(),false);
    while(curIndex < preAfterDataRecord.preData.crossBarRecordVec.size())
    {
        if(deleteIndexPreCrossFlagV[curIndex])
        {
            curIndex++;
            continue;
        }
        CrossBarRecord* crossBarRecordCur = preAfterDataRecord.preData.crossBarRecordVec[curIndex].first;
        for(int i=curIndex+1;i<preAfterDataRecord.preData.crossBarRecordVec.size();i++)
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.preData.crossBarRecordVec[i].first;
            if(crossBarRecordI->id == crossBarRecordCur->id)
            {
                deleteIndexPreCrossFlagV[i] = true;

            }
        }
        curIndex++;

    }
    deleteIndexAfterTreeFlagV.resize(preAfterDataRecord.afterData.treeRecordVec.size(),false);
    curIndex = preAfterDataRecord.afterData.treeRecordVec.size()-1;
    while(curIndex >= 0 )
    {
        TreeRecord* treeRecordCur = preAfterDataRecord.afterData.treeRecordVec[curIndex].first; //随着删除
        for(int i=curIndex-1;i>=0;i--)
        {
            TreeRecord* treeRecordI = preAfterDataRecord.afterData.treeRecordVec[i].first;
            if(treeRecordI->treeId == treeRecordCur->treeId)
            {
                deleteIndexAfterTreeFlagV[i] = true;
            }
        }
        curIndex--;
    }
    deleteIndexAfterCrossFlagV.resize(preAfterDataRecord.afterData.crossBarRecordVec.size(),false);
    curIndex = preAfterDataRecord.afterData.crossBarRecordVec.size()-1;
    while(curIndex >= 0)
    {
        CrossBarRecord* crossBarRecordCur = preAfterDataRecord.afterData.crossBarRecordVec[curIndex].first;
        for(int i=curIndex-1;i>=0;i--)
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.afterData.crossBarRecordVec[i].first;
            if(crossBarRecordCur->id == crossBarRecordI->id)
            {
                 deleteIndexAfterCrossFlagV[i] = true;
            }
        }
        curIndex--;
    }
    //crossbar 在trunck拖动编辑中会不断的自动添加删除，这种中和效果的半途crossbar可以过滤掉
    //tree的拖动原则上也会有不断地modify 操作，但在上述的首尾操作保留的处理下中间操作会被过滤掉。
    int itrPreIndex = 0;
    for(auto itrPre =preAfterDataRecord.preData.crossBarRecordVec.begin();itrPre != preAfterDataRecord.preData.crossBarRecordVec.end(); )
    {
        if(itrPre->second == OPERATOR_ADD )
        {
            bool isDelete = false;
            int itrAfterIndex = 0;
            for(auto itrAfter =preAfterDataRecord.afterData.crossBarRecordVec.begin();itrAfter != preAfterDataRecord.afterData.crossBarRecordVec.end(); )
            {
                if(itrPre->first->id==itrAfter->first->id && itrAfter->second == OPERATOR_DELETE )
                {
                    //CrossBarRecord* crossBarRecordAfter = itrAfter->first;
                    //deleteCrossBarRecord(crossBarRecordAfter);
                   // preAfterDataRecord.afterData.crossBarRecordVec.erase(itrAfter);
                    deleteIndexAfterCrossFlagV[itrAfterIndex] = true;
                    isDelete = true;
                    break;
                }
                itrAfterIndex++;
                itrAfter++;
            }
            if(isDelete)
            {
                //CrossBarRecord* crossBarRecordPre = itrPre->first;
                //deleteCrossBarRecord(crossBarRecordPre);
                //itrPre = preAfterDataRecord.preData.crossBarRecordVec.erase(itrPre);
                deleteIndexPreCrossFlagV[itrPreIndex] = true;

            }
            else
            {
                itrPreIndex++;
                itrPre++;
            }
        }
        else
        {
            itrPreIndex++;
            itrPre++;
        }
    }


    for(int j=0;j<preAfterDataRecord.preData.treeRecordVec.size();j++)
    {
        if(deleteIndexPreTreeFlagV[j])
        {
            TreeRecord* treeRecordI = preAfterDataRecord.preData.treeRecordVec[j].first;
            deleteTreeRecord(treeRecordI);
        }
        else
        {
            preAfterDataRecordNew.preData.treeRecordVec.push_back(preAfterDataRecord.preData.treeRecordVec[j]);
        }
    }
    for(int j=0;j<preAfterDataRecord.preData.crossBarRecordVec.size();j++)
    {
        if(deleteIndexPreCrossFlagV[j])
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.preData.crossBarRecordVec[j].first;
            deleteCrossBarRecord(crossBarRecordI);
        }
        else
        {
            preAfterDataRecordNew.preData.crossBarRecordVec.push_back(preAfterDataRecord.preData.crossBarRecordVec[j]);
        }
    }
    for(int j=0;j<preAfterDataRecord.afterData.treeRecordVec.size();j++)
    {
        if(deleteIndexAfterTreeFlagV[j])
        {
            TreeRecord* treeRecordI = preAfterDataRecord.afterData.treeRecordVec[j].first;
            deleteTreeRecord(treeRecordI);
        }
        else
        {
            preAfterDataRecordNew.afterData.treeRecordVec.push_back(preAfterDataRecord.afterData.treeRecordVec[j]);
        }
    }
    for(int j=0;j<preAfterDataRecord.afterData.crossBarRecordVec.size();j++)
    {
        if(deleteIndexAfterCrossFlagV[j])
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.afterData.crossBarRecordVec[j].first;
            deleteCrossBarRecord(crossBarRecordI);
        }
        else
        {
            preAfterDataRecordNew.afterData.crossBarRecordVec.push_back(preAfterDataRecord.afterData.crossBarRecordVec[j]);
        }
    }

    preAfterDataRecord = preAfterDataRecordNew;
    return true;
}


bool TreeSupportRedoUndoHelper::filterPreAfterDataRecord(PreAfterDataRecord& preAfterDataRecord)
{
    auto sortArray = [&](std::vector<std::pair<int,int>>& array){
        std::sort(array.begin(),array.end(),[&](std::pair<int,int>& ele1,std::pair<int,int>& ele2){
            return ele1.first <ele2.first;
        });
    };
    //array 需要是排序好的数组
    auto findIdInArray = [&](int id,const std::vector<std::pair<int,int>>& array,std::vector<int>& indexVOut){
        std::pair<int,int> ele(id,0);
        auto itr = std::lower_bound(array.begin(),array.end(),ele,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
            return ele1.first < ele2.first;
        });
        auto itr2 = std::upper_bound(array.begin(),array.end(),ele,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
            return ele1.first < ele2.first;
        }); //itr2 是最后一个 id搜索到的位置的下一个位置
        if(itr != array.end())
        {
            while (itr != itr2) {
                indexVOut.push_back(itr->second);
                itr++;
            }

        }
    };
    PreAfterDataRecord preAfterDataRecordNew;
    preAfterDataRecordNew.afterData.baseGeo = preAfterDataRecord.afterData.baseGeo; //此处出现循环赋值的逻辑问题，逻辑上就是处理完压缩后保持底阀不变，但底阀也可以出现变化序列，此处是早先需求是底阀在手动编辑中没有变化序列
    preAfterDataRecordNew.preData.baseGeo = preAfterDataRecord.preData.baseGeo;
    preAfterDataRecordNew.afterData.baseConfigId = preAfterDataRecord.afterData.baseConfigId;
    preAfterDataRecordNew.preData.baseConfigId = preAfterDataRecord.preData.baseConfigId;
    int curIndex = 0;
    std::vector<bool> deleteIndexPreTreeFlagV;
    std::vector<bool> deleteIndexPreCrossFlagV;
    std::vector<bool> deleteIndexAfterTreeFlagV;
    std::vector<bool> deleteIndexAfterCrossFlagV;

    std::vector<std::pair<int,int>> idIndexPreTreeV;
    std::vector<std::pair<int,int>> idIndexPreCrossV;
    std::vector<std::pair<int,int>> idIndexAfterTreeV;
    std::vector<std::pair<int,int>> idIndexAfterCrossV;
    std::vector<int> indexFindV;

    deleteIndexPreTreeFlagV.resize(preAfterDataRecord.preData.treeRecordVec.size(),false);
    idIndexPreTreeV.reserve(preAfterDataRecord.preData.treeRecordVec.size());
    for(int i =0;i<preAfterDataRecord.preData.treeRecordVec.size();i++)
    {
        idIndexPreTreeV.emplace_back(preAfterDataRecord.preData.treeRecordVec[i].first->treeId,i);
    }
    sortArray(idIndexPreTreeV);
    while(curIndex < preAfterDataRecord.preData.treeRecordVec.size())
    {
        if(deleteIndexPreTreeFlagV[curIndex])
        {
            curIndex++;
            continue;
        }
        TreeRecord* treeRecordCur = preAfterDataRecord.preData.treeRecordVec[curIndex].first;
        indexFindV.clear();
        findIdInArray(treeRecordCur->treeId,idIndexPreTreeV,indexFindV);
        if(indexFindV.size() < 2) //没有重复id 的元素
        {
            curIndex++;
            continue;
        }
        else
        {
            for(auto& indexTemp:indexFindV)
            {
                if(indexTemp != curIndex) //排除自身种子，其他元素需要删除
                {
                    deleteIndexPreTreeFlagV[indexTemp] = true;
                }
            }
        }
        curIndex++;
    }
    curIndex = 0;
    deleteIndexPreCrossFlagV.resize(preAfterDataRecord.preData.crossBarRecordVec.size(),false);
    idIndexPreCrossV.reserve(preAfterDataRecord.preData.crossBarRecordVec.size());
    for(int i =0;i<preAfterDataRecord.preData.crossBarRecordVec.size();i++)
    {
        idIndexPreCrossV.emplace_back(preAfterDataRecord.preData.crossBarRecordVec[i].first->id,i);
    }
    sortArray(idIndexPreCrossV);
    while(curIndex < preAfterDataRecord.preData.crossBarRecordVec.size())
    {
        if(deleteIndexPreCrossFlagV[curIndex])
        {
            curIndex++;
            continue;
        }
        CrossBarRecord* crossBarRecordCur = preAfterDataRecord.preData.crossBarRecordVec[curIndex].first;
        indexFindV.clear();
        findIdInArray(crossBarRecordCur->id,idIndexPreCrossV,indexFindV);
        if(indexFindV.size() < 2) //没有重复id 的元素
        {
            curIndex++;
            continue;
        }
        else
        {
            for(auto& indexTemp:indexFindV)
            {
                if(indexTemp != curIndex) //排除自身种子，其他元素需要删除
                {
                    deleteIndexPreCrossFlagV[indexTemp] = true;
                }
            }
        }
        curIndex++;

    }
    deleteIndexAfterTreeFlagV.resize(preAfterDataRecord.afterData.treeRecordVec.size(),false);
    curIndex = preAfterDataRecord.afterData.treeRecordVec.size()-1;
    idIndexAfterTreeV.reserve(preAfterDataRecord.afterData.treeRecordVec.size());
    for(int i =0;i<preAfterDataRecord.afterData.treeRecordVec.size();i++)
    {
        idIndexAfterTreeV.emplace_back(preAfterDataRecord.afterData.treeRecordVec[i].first->treeId,i);
    }
    sortArray(idIndexAfterTreeV);
    while(curIndex >= 0 )
    {
        if(deleteIndexAfterTreeFlagV[curIndex])
        {
            curIndex--;
            continue;
        }
        TreeRecord* treeRecordCur = preAfterDataRecord.afterData.treeRecordVec[curIndex].first; //随着删除
        indexFindV.clear();
        findIdInArray(treeRecordCur->treeId,idIndexAfterTreeV,indexFindV);
        if(indexFindV.size() < 2) //没有重复id 的元素
        {
            curIndex--;
            continue;
        }
        else
        {
            for(auto& indexTemp:indexFindV)
            {
                if(indexTemp != curIndex) //排除自身种子，其他元素需要删除
                {
                    deleteIndexAfterTreeFlagV[indexTemp] = true;
                }
            }
        }
        curIndex--;
    }
    deleteIndexAfterCrossFlagV.resize(preAfterDataRecord.afterData.crossBarRecordVec.size(),false);
    curIndex = preAfterDataRecord.afterData.crossBarRecordVec.size()-1;
    idIndexAfterCrossV.reserve(preAfterDataRecord.afterData.crossBarRecordVec.size());
    for(int i =0;i<preAfterDataRecord.afterData.crossBarRecordVec.size();i++)
    {
        idIndexAfterCrossV.emplace_back(preAfterDataRecord.afterData.crossBarRecordVec[i].first->id,i);
    }
    sortArray(idIndexAfterCrossV);
    while(curIndex >= 0)
    {
        if(deleteIndexAfterCrossFlagV[curIndex])
        {
            curIndex--;
            continue;
        }
        CrossBarRecord* crossBarRecordCur = preAfterDataRecord.afterData.crossBarRecordVec[curIndex].first;
        indexFindV.clear();
        findIdInArray(crossBarRecordCur->id,idIndexAfterCrossV,indexFindV);
        if(indexFindV.size() < 2) //没有重复id 的元素
        {
            curIndex--;
            continue;
        }
        else
        {
            for(auto& indexTemp:indexFindV)
            {
                if(indexTemp != curIndex) //排除自身种子，其他元素需要删除
                {
                    deleteIndexAfterCrossFlagV[indexTemp] = true;
                }
            }
        }
        curIndex--;
    }
    //crossbar 在trunck拖动编辑中会不断的自动添加删除，这种中和效果的半途crossbar可以过滤掉
    //tree的拖动原则上也会有不断地modify 操作，但在上述的首尾操作保留的处理下中间操作会被过滤掉。

    int itrPreIndex = 0;
    for(auto itrPre =preAfterDataRecord.preData.crossBarRecordVec.begin();itrPre != preAfterDataRecord.preData.crossBarRecordVec.end(); )
    {
        if(itrPre->second == OPERATOR_ADD )
        {
            bool isDelete = false;
            int itrAfterIndex = 0;
            indexFindV.clear();
            findIdInArray(itrPre->first->id,idIndexAfterCrossV,indexFindV);
            for(auto& indexTemp:indexFindV)
            {
                if(preAfterDataRecord.afterData.crossBarRecordVec[indexTemp].second == OPERATOR_DELETE)
                {
                    deleteIndexAfterCrossFlagV[indexTemp] = true;
                    isDelete = true;
                    break;
                }
            }
            if(isDelete)
            {
                deleteIndexPreCrossFlagV[itrPreIndex] = true;
            }
        }
        itrPreIndex++;
        itrPre++;
    }


    for(int j=0;j<preAfterDataRecord.preData.treeRecordVec.size();j++)
    {
        if(deleteIndexPreTreeFlagV[j])
        {
            TreeRecord* treeRecordI = preAfterDataRecord.preData.treeRecordVec[j].first;
            deleteTreeRecord(treeRecordI);
        }
        else
        {
            preAfterDataRecordNew.preData.treeRecordVec.push_back(preAfterDataRecord.preData.treeRecordVec[j]);
        }
    }
    for(int j=0;j<preAfterDataRecord.preData.crossBarRecordVec.size();j++)
    {
        if(deleteIndexPreCrossFlagV[j])
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.preData.crossBarRecordVec[j].first;
            deleteCrossBarRecord(crossBarRecordI);
        }
        else
        {
            preAfterDataRecordNew.preData.crossBarRecordVec.push_back(preAfterDataRecord.preData.crossBarRecordVec[j]);
        }
    }
    for(int j=0;j<preAfterDataRecord.afterData.treeRecordVec.size();j++)
    {
        if(deleteIndexAfterTreeFlagV[j])
        {
            TreeRecord* treeRecordI = preAfterDataRecord.afterData.treeRecordVec[j].first;
            deleteTreeRecord(treeRecordI);
        }
        else
        {
            preAfterDataRecordNew.afterData.treeRecordVec.push_back(preAfterDataRecord.afterData.treeRecordVec[j]);
        }
    }
    for(int j=0;j<preAfterDataRecord.afterData.crossBarRecordVec.size();j++)
    {
        if(deleteIndexAfterCrossFlagV[j])
        {
            CrossBarRecord* crossBarRecordI = preAfterDataRecord.afterData.crossBarRecordVec[j].first;
            deleteCrossBarRecord(crossBarRecordI);
        }
        else
        {
            preAfterDataRecordNew.afterData.crossBarRecordVec.push_back(preAfterDataRecord.afterData.crossBarRecordVec[j]);
        }
    }

    preAfterDataRecord = preAfterDataRecordNew;
    return true;
}

void TreeSupportRedoUndoHelper::deleteOneTree(TreeMy* tree)
{
    std::vector<NodeMy*> nodeVec;
    std::set<NodeMy*> drawNodeSet;
    drawNodeSet.insert(tree->stickNode);
    nodeVec.push_back(tree->stickNode);
    while(drawNodeSet.size()) //树的 trunck的up顶点以上的绘制，所有树都会绘制这个区域，但 这个顶点以下区域只会对单根支撑或者 合并后的中央支撑绘制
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
}
void TreeSupportRedoUndoHelper::deleteCrossBar(CrossBarMy* crossBarMy)
{
    (*m_idToCrossBarMapPtr).erase(crossBarMy->id);
    delete crossBarMy;
}
void TreeSupportRedoUndoHelper::cleanAfterSceneRecover()
{
    clearRedoRecord();
    clearUndoRecord();
    clearUndoBuffRecord();

}
void TreeSupportRedoUndoHelper::clear()
{
    std::copy( operatorBufferRecord.begin(),operatorBufferRecord.end(), std::inserter(operatorRecord,operatorRecord.begin()));
    operatorBufferRecord.clear();
    while(operatorRecord.size()) //此处代码整理优化下
    {
        OneStepRecord& oneStepRecord = operatorRecord.back();
        DataRecord& preData = oneStepRecord.PreAfterDataVecRecord[0].preData;
        DataRecord& afterData = oneStepRecord.PreAfterDataVecRecord[0].afterData;
        for(auto& oneChangePre :preData.treeRecordVec)
        {
            TreeRecord*& treeRecord = oneChangePre.first;
            deleteTreeRecord(treeRecord);
        }
        for(auto& oneChangePre :preData.crossBarRecordVec)
        {
            CrossBarRecord*& crossBarRecord = oneChangePre.first;
            deleteCrossBarRecord(crossBarRecord);
        }
        for(auto& oneChangePre :afterData.treeRecordVec)
        {
            TreeRecord*& treeRecord = oneChangePre.first;
            deleteTreeRecord(treeRecord);
        }
        for(auto& oneChangePre :afterData.crossBarRecordVec)
        {
            CrossBarRecord*& crossBarRecord = oneChangePre.first;
            deleteCrossBarRecord(crossBarRecord);
        }
        operatorRecord.pop_back();
    }
    clearRedoRecord();
    clearRedoHistoryRecord();
    clearUndoHistoryRecord();
    for(auto& ele:m_idToRecordNodeMap)
    {
        if(ele.second != NULL)
        {
            delete ele.second;

        }
    }
    for(auto& ele:m_idToRecordTreeMap)
    {
        if(ele.second != NULL)
        {
            delete ele.second;
        }
    }
    for(auto& ele:m_idToRecordCrossBarMap)
    {
        if(ele.second != NULL)
        {
            delete ele.second;
        }
    }
    m_idToRecordNodeMap.clear();
    m_idToRecordTreeMap.clear();
    m_idToRecordCrossBarMap.clear();
}
void TreeSupportRedoUndoHelper::deepClearRecordVec(std::vector<OneStepRecord>& recordVec)
{
    while(recordVec.size())
    {
        OneStepRecord& oneStepRecord = recordVec.back();
        DataRecord& preData = oneStepRecord.PreAfterDataVecRecord[0].preData;
        DataRecord& afterData = oneStepRecord.PreAfterDataVecRecord[0].afterData;
        for(auto& oneChangePre :preData.treeRecordVec)
        {
            TreeRecord*& treeRecord = oneChangePre.first;
            deleteTreeRecord(treeRecord);
        }
        for(auto& oneChangePre :preData.crossBarRecordVec)
        {
            CrossBarRecord*& crossBarRecord = oneChangePre.first;
            deleteCrossBarRecord(crossBarRecord);
        }
        for(auto& oneChangePre :afterData.treeRecordVec)
        {
            TreeRecord*& treeRecord = oneChangePre.first;
            deleteTreeRecord(treeRecord);
        }
        for(auto& oneChangePre :afterData.crossBarRecordVec)
        {
            CrossBarRecord*& crossBarRecord = oneChangePre.first;
            deleteCrossBarRecord(crossBarRecord);
        }
        recordVec.pop_back();
    }
}
void TreeSupportRedoUndoHelper::clearRedoRecord()
{
    deepClearRecordVec(redoRecord);
}
void TreeSupportRedoUndoHelper::clearRedoHistoryRecord()
{
    deepClearRecordVec(redoHistoryRecord);
}
void TreeSupportRedoUndoHelper::clearUndoHistoryRecord()
{
    deepClearRecordVec(operatorHistoryRecord);
}
void TreeSupportRedoUndoHelper::clearUndoRecord()
{
    deepClearRecordVec(operatorRecord);
}
void TreeSupportRedoUndoHelper::clearUndoBuffRecord()
{
    deepClearRecordVec(operatorBufferRecord);
}
CrossBarRecord* TreeSupportRedoUndoHelper::copyCrossBarRecord(CrossBarRecord* crossBarRecord)
{
    CrossBarRecord* crossBarRecordOut = new CrossBarRecord();
    crossBarRecordOut->idRecord = TreeSupportConfigHelper::getRecordID();
    m_idToRecordCrossBarMap[crossBarRecordOut->idRecord] = crossBarRecordOut;
    crossBarRecordOut->id = crossBarRecord->id;
    crossBarRecordOut->startTreeId = crossBarRecord->startTreeId;
    crossBarRecordOut->endTreeId = crossBarRecord->endTreeId;
    crossBarRecordOut->startPoint = crossBarRecord->startPoint;
    crossBarRecordOut->endPoint = crossBarRecord->endPoint;
    crossBarRecordOut->configId = crossBarRecord->configId;
    crossBarRecordOut->isValid = crossBarRecord->isValid;
    return crossBarRecordOut;
}
TreeRecord* TreeSupportRedoUndoHelper::copyTreeRecord(TreeRecord* treeRecord)
{
    TreeRecord* treeRecordOut = new TreeRecord();
    treeRecordOut->treeIdRecord = TreeSupportConfigHelper::getRecordID();
    m_idToRecordTreeMap[treeRecordOut->treeIdRecord] = treeRecordOut;
    treeRecordOut->treeAttr =treeRecord->treeAttr;
    treeRecordOut->treeChildAttr =treeRecord->treeChildAttr;
    treeRecordOut->isGroundTree =treeRecord->isGroundTree;
    treeRecordOut->isValid =treeRecord->isValid;
    treeRecordOut->treeId =treeRecord->treeId;
    treeRecordOut->configId =treeRecord->configId;
    treeRecordOut->supportTip =treeRecord->supportTip;
    treeRecordOut->supportId =treeRecord->supportId;
    treeRecordOut->isAdaptivePara =treeRecord->isAdaptivePara;
    treeRecordOut->wholeScale =treeRecord->wholeScale;
    treeRecordOut->retrogradeScale =treeRecord->retrogradeScale;
    treeRecordOut->upLinkScale =treeRecord->upLinkScale;
    treeRecordOut->isHasStick =treeRecord->isHasStick;
    treeRecordOut->isMergeFrom =treeRecord->isMergeFrom;
    treeRecordOut->isMergeTo =treeRecord->isMergeTo;
    treeRecordOut->mergeToTreeId =treeRecord->mergeToTreeId;
    treeRecordOut->isSmallPillar =treeRecord->isSmallPillar;
    treeRecordOut->isReinForceSingleTree =treeRecord->isReinForceSingleTree;
    //treeRecordOut->connectTreeSet =treeRecord->connectTreeSet;
    if(treeRecord->connectTreeSet.size())
        for(auto& ele:treeRecord->connectTreeSet)
        {
            treeRecordOut->connectTreeSet.insert(ele);
        }

    treeRecordOut->lowestCrossBarH =treeRecord->lowestCrossBarH;
    treeRecordOut->heighestCrossBarH =treeRecord->heighestCrossBarH;
    treeRecordOut->upEmbedDistanceInPart =treeRecord->upEmbedDistanceInPart;
    treeRecordOut->isHalfTree =treeRecord->isHalfTree;

    //完成 nodeMy 到 nodeRecord  的创建与映射
    std::map<int,int> nodeRecordIdToRecordIdMap;
    for(auto& bottomEle:treeRecord->bottomPointVec)
    {
        NodeRecord* nodeRecord;
        createNodeRecordWithLinkRelation(bottomEle,nodeRecordIdToRecordIdMap, nodeRecord);
    }
    for(auto& jointPointEle:treeRecord->jointPointVec)
    {
        NodeRecord* nodeRecord;
        createNodeRecordWithLinkRelation(jointPointEle,nodeRecordIdToRecordIdMap, nodeRecord);
    }
    NodeRecord* nodeRecord;
    createNodeRecordWithLinkRelation(treeRecord->stickNode,nodeRecordIdToRecordIdMap, nodeRecord);
    for(auto& nodeEle:nodeRecordIdToRecordIdMap)
    {
        copyNodeRecordToNodeRecord(m_idToRecordNodeMap[nodeEle.first],nodeRecordIdToRecordIdMap,m_idToRecordNodeMap[nodeEle.second]);
    }
    //指针关系维护
    treeRecordOut->stickNode = m_idToRecordNodeMap[nodeRecordIdToRecordIdMap[treeRecord->stickNode->nodeIdRecord]];
    for(auto& bottomEle:treeRecord->bottomPointVec)
    {
        treeRecordOut->bottomPointVec.push_back(m_idToRecordNodeMap[nodeRecordIdToRecordIdMap[bottomEle->nodeIdRecord]]);
    }
    for(auto& jointPointEle:treeRecord->jointPointVec)
    {
        treeRecordOut->jointPointVec.push_back(m_idToRecordNodeMap[nodeRecordIdToRecordIdMap[jointPointEle->nodeIdRecord]]);
    }
    for(auto& leafNodeEle:treeRecord->leafNodeVec)
    {
        treeRecordOut->leafNodeVec.push_back(m_idToRecordNodeMap[nodeRecordIdToRecordIdMap[leafNodeEle->nodeIdRecord]]);
    }

    return treeRecordOut;
}
bool TreeSupportRedoUndoHelper::copyOneStepRecord(OneStepRecord& oneStepRecord,OneStepRecord& oneStepRecordOut)
{
    oneStepRecordOut.operatorType = oneStepRecord.operatorType;
    for(auto& preAfterDataRecord:oneStepRecord.PreAfterDataVecRecord)
    {
         PreAfterDataRecord preAfterDataRecordNew;
         for(auto& treeRecord : preAfterDataRecord.preData.treeRecordVec)
         {
            TreeRecord* treeRecordCopy = copyTreeRecord( treeRecord.first);
            preAfterDataRecordNew.preData.treeRecordVec.emplace_back(treeRecordCopy,treeRecord.second);
         }
         for(auto& crossBarRecord : preAfterDataRecord.preData.crossBarRecordVec)
         {
            CrossBarRecord* crossBarRecordCopy = copyCrossBarRecord( crossBarRecord.first);
            preAfterDataRecordNew.preData.crossBarRecordVec.emplace_back(crossBarRecordCopy,crossBarRecord.second);

         }
         for(auto& treeRecord : preAfterDataRecord.afterData.treeRecordVec)
         {
            TreeRecord* treeRecordCopy = copyTreeRecord( treeRecord.first);
            preAfterDataRecordNew.afterData.treeRecordVec.emplace_back(treeRecordCopy,treeRecord.second);
         }
         for(auto& crossBarRecord : preAfterDataRecord.afterData.crossBarRecordVec)
         {
            CrossBarRecord* crossBarRecordCopy = copyCrossBarRecord( crossBarRecord.first);
            preAfterDataRecordNew.afterData.crossBarRecordVec.emplace_back(crossBarRecordCopy,crossBarRecord.second);

         }
         preAfterDataRecordNew.preData.baseGeo = preAfterDataRecord.preData.baseGeo;
         preAfterDataRecordNew.afterData.baseGeo = preAfterDataRecord.afterData.baseGeo;
         preAfterDataRecordNew.preData.baseConfigId = preAfterDataRecord.preData.baseConfigId;
         preAfterDataRecordNew.afterData.baseConfigId = preAfterDataRecord.afterData.baseConfigId;
         oneStepRecordOut.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordNew));
    }
    return true;
}
bool TreeSupportRedoUndoHelper::copyToRedo(OneStepRecord& oneStepRecord)
{
    OneStepRecord oneStepRecordRedo;
    copyOneStepRecord(oneStepRecord,oneStepRecordRedo);
    redoRecord.push_back(std::move(oneStepRecordRedo));
    return true;
}
bool TreeSupportRedoUndoHelper::copyToRedoHistory(OneStepRecord& oneStepRecord)
{
    OneStepRecord oneStepRecordRedo;
    copyOneStepRecord(oneStepRecord,oneStepRecordRedo);
    redoHistoryRecord.push_back(std::move(oneStepRecordRedo));
    return true;
}
bool TreeSupportRedoUndoHelper::copyToUndo(OneStepRecord& oneStepRecord)
{
    OneStepRecord oneStepRecordUndo;
    copyOneStepRecord(oneStepRecord,oneStepRecordUndo);
    operatorRecord.push_back(std::move(oneStepRecordUndo));
    if(operatorRecord.size() > m_maxRollbackNum)
    {
        operatorBufferRecord.push_back(operatorRecord[0]); //浅拷贝就行
        operatorRecord.erase(operatorRecord.begin());
    }
    return true;
}
bool TreeSupportRedoUndoHelper::copyToUndoHistory(OneStepRecord& oneStepRecord)
{
    OneStepRecord oneStepRecordUndo;
    copyOneStepRecord(oneStepRecord,oneStepRecordUndo);
    operatorHistoryRecord.push_back(std::move(oneStepRecordUndo));
    return true;
}
bool TreeSupportRedoUndoHelper::redoOneStepRecord(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw)
{
    auto sortArray = [&](std::vector<std::pair<int,int>>& array){
        std::sort(array.begin(),array.end(),[&](std::pair<int,int>& ele1,std::pair<int,int>& ele2){
            return ele1.first <ele2.first;
        });
    };
    //array 需要是排序好的数组
    auto findIdInArray = [&](int id,const std::vector<std::pair<int,int>>& array,std::vector<int>& indexVOut){
        std::pair<int,int> ele(id,0);
        auto itr = std::lower_bound(array.begin(),array.end(),ele,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
            return ele1.first < ele2.first;
        });
        auto itr2 = std::upper_bound(array.begin(),array.end(),ele,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
            return ele1.first < ele2.first;
        }); //itr2 是最后一个 id搜索到的位置的下一个位置
        if(itr != array.end())
        {
            while (itr != itr2) {
                indexVOut.push_back(itr->second);
                itr++;
            }

        }
    };

    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    TreeEntityListImf& treeEntityListImf = entityListImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityListImf.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= entityListImf.baseTriGeo;

    DataRecord& preData = oneStepRecord.PreAfterDataVecRecord[0].preData;
    DataRecord& afterData = oneStepRecord.PreAfterDataVecRecord[0].afterData;
    if(oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId != UN_CHANGE_CONFIGTYPE)
    {
        baseTriGeoImf = oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo; //redo 手动编辑中的一步操作，这个操作不一定会有底阀的变更，如果没有变更则不会有底阀数据，但此处有赋值，逻辑上存在疑点？？？
        baseTriGeo = oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo;
    }
    if(oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId != UN_CHANGE_CONFIGTYPE) //一组操作的前后变化数据中的 baseConfigId 同时为 UN_CHANGE_CONFIGTYPE，或者同时不为 UN_CHANGE_CONFIGTYPE，否则就是异常
    {
        *m_baseConfigIdPrePtr = oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId; // 重做时，用当前组的baseconfig 进行还原
        *m_baseConfigIdPtr = oneStepRecord.PreAfterDataVecRecord[0].afterData.baseConfigId;
    }
    std::vector<TreeMy*> treeMyVec;

    std::vector<std::pair<int,int>> idIndexAfterTreeV;
    std::vector<std::pair<int,int>> idIndexAfterCrossV;
    std::vector<int> indexFindV;
    for(int i =0;i<afterData.treeRecordVec.size();i++)
    {
        idIndexAfterTreeV.emplace_back(afterData.treeRecordVec[i].first->treeId,i);
    }
    sortArray(idIndexAfterTreeV);
    for(int i =0;i<afterData.crossBarRecordVec.size();i++)
    {
        idIndexAfterCrossV.emplace_back(afterData.crossBarRecordVec[i].first->id,i);
    }
    sortArray(idIndexAfterCrossV);



    for(auto& oneChangePre :preData.treeRecordVec)
    {
        TreeRecord*& treeRecord = oneChangePre.first;
        if(oneChangePre.second == DATA_DELETE) //先删除，之后也就做不了其他操作
        {
            //回退则删除原先中的 对应的tree 这是单纯数据上的删除
            deleteOneTree( (*m_idToTreeMapPtr)[treeRecord->treeId]);
            treeIdDeleteVec.push_back(treeRecord->treeId);
        }
        else if(oneChangePre.second ==  DATA_ADD) //add 之后的终结步可以是 delete，modify
        {
            indexFindV.clear();
            findIdInArray(oneChangePre.first->treeId,idIndexAfterTreeV,indexFindV);
            if(indexFindV.size()>0)
            //for(auto& oneChangeAfter :afterData.treeRecordVec)
            {
                auto& oneChangeAfter = afterData.treeRecordVec[indexFindV[0]];
                //if(oneChangeAfter.first->treeId == oneChangePre.first->treeId)
                {
                    TreeRecord*& treeRecordAfter = oneChangeAfter.first;
                    if(oneChangeAfter.second == DATA_DELETE) //相当于空操作
                    {

                    }
                    else if(oneChangeAfter.second == DATA_MODIFY)
                    {
                        TreeMy* treeMy = exchangeToTreeMyData(treeRecordAfter);
                        TreeEntity supportTreeTri;
                        TreeEntityImf supportTreeTriImf;
                        DrawTreePara para;
                        //drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        //drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        drawHelper->calDrawtreeParaUpdate(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        drawHelper->drawTreeUpdate(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        treeEntityList.push_back(std::move(supportTreeTri));
                        treeEntityListImf.push_back(std::move(supportTreeTriImf));
                        treeMyVec.push_back(treeMy);
                    }
                    else //就是一步add操作
                    {
                        //回退则向原先中添加 对应的tree
                        TreeMy* treeMy = exchangeToTreeMyData(treeRecord);
                        TreeEntity supportTreeTri;
                        TreeEntityImf supportTreeTriImf;
                        DrawTreePara para;
                        //drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        //drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        drawHelper->calDrawtreeParaUpdate(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        drawHelper->drawTreeUpdate(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        treeEntityList.push_back(std::move(supportTreeTri));
                        treeEntityListImf.push_back(std::move(supportTreeTriImf));
                        treeMyVec.push_back(treeMy);
                    }

                }
            }



        }
        else if(oneChangePre.second == DATA_MODIFY)
        {
            //先删除原先中的tree，再添加 pre中的备份的数据到原先的体系数据中
            indexFindV.clear();
            findIdInArray(oneChangePre.first->treeId,idIndexAfterTreeV,indexFindV);
            if(indexFindV.size()>0)
            //for(auto& oneChangeAfter :afterData.treeRecordVec)
            {
                auto& oneChangeAfter = afterData.treeRecordVec[indexFindV[0]];
                //if(oneChangeAfter.first->treeId == oneChangePre.first->treeId) //有可能pre中的modify类型的数据在 after中没有对应，因为在发生modify之前手动编辑函数提前终止了
                {
                    TreeRecord*& treeRecordAfter = oneChangeAfter.first;
                    deleteOneTree( (*m_idToTreeMapPtr)[oneChangePre.first->treeId]); //不管终结是否delete或者modify 都需要delete原先的
                    treeIdDeleteVec.push_back(oneChangePre.first->treeId);
                    if(oneChangeAfter.second != DATA_DELETE) //终结步也是 modify，终结步的支撑添加回场景，否则就是 delete作为终结
                    {
                        TreeMy* treeMy = exchangeToTreeMyData(treeRecordAfter);
                        TreeEntity supportTreeTri;
                        TreeEntityImf supportTreeTriImf;
                        DrawTreePara para;
                        //drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        //drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        drawHelper->calDrawtreeParaUpdate(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        drawHelper->drawTreeUpdate(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        treeEntityList.push_back(std::move(supportTreeTri));
                        treeEntityListImf.push_back(std::move(supportTreeTriImf));
                        treeMyVec.push_back(treeMy);
                    }


                }
            }
        }
        deleteTreeRecord(treeRecord);
    }
    for(auto& oneChangePre :preData.crossBarRecordVec)
    {
        CrossBarRecord*& crossBarRecord = oneChangePre.first;
        if(oneChangePre.second ==  DATA_DELETE)
        {
            //回退则删除原先中的 对应的 crossbar
            deleteCrossBar((*m_idToCrossBarMapPtr)[crossBarRecord->id]);
            crossBarIdDeleteVec.push_back(crossBarRecord->id);
        }
        else if(oneChangePre.second == DATA_ADD)
        {
            indexFindV.clear();
            findIdInArray(oneChangePre.first->id,idIndexAfterCrossV,indexFindV);
            if(indexFindV.size()>0)
            //for(auto& oneChangeAfter :afterData.crossBarRecordVec)
            {
                auto& oneChangeAfter = afterData.crossBarRecordVec[indexFindV[0]];
                //if(oneChangeAfter.first->id == oneChangePre.first->id)
                {
                    CrossBarRecord*& crossBarRecordAfter = oneChangeAfter.first;
                    if(oneChangeAfter.second == DATA_DELETE) //空操作
                    {

                    }
                    else if(oneChangeAfter.second == DATA_MODIFY)
                    {
                        CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecordAfter);
                        drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
                    }
                    else if(oneChangeAfter.second == DATA_ADD)
                    {
                        //回退则向原先中添加 对应的 crossbar
                        CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecord);
                        drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
                    }

                }
            }


        }
        else if(oneChangePre.second == DATA_MODIFY)
        {
            //先删除原先中的 crossbar，则添加 pre中的备份的数据到原先的体系数据中
            indexFindV.clear();
            findIdInArray(oneChangePre.first->id,idIndexAfterCrossV,indexFindV);
            if(indexFindV.size()>0)
            //for(auto& oneChangeAfter :afterData.crossBarRecordVec)
            {
                auto& oneChangeAfter = afterData.crossBarRecordVec[indexFindV[0]];
                //if(oneChangeAfter.first->id == oneChangePre.first->id)
                {
                    CrossBarRecord*& crossBarRecordAfter = oneChangeAfter.first;
                    deleteCrossBar( (*m_idToCrossBarMapPtr)[oneChangePre.first->id]);
                    crossBarIdDeleteVec.push_back(oneChangePre.first->id);
                    if(oneChangeAfter.second != DATA_DELETE) // 起始操作是 modify， 终结操作也是 modify
                    {
                        CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecordAfter);
                        drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
                    }

                }
            }
        }
        deleteCrossBarRecord(crossBarRecord);

    }
    for(auto& oneChangeAfter :afterData.crossBarRecordVec)
    {
        CrossBarRecord*& crossBarRecord = oneChangeAfter.first;
        deleteCrossBarRecord(crossBarRecord);
    }
    for(auto& oneChangeAfter :afterData.treeRecordVec)
    {
        TreeRecord*& treeRecord = oneChangeAfter.first;
        deleteTreeRecord(treeRecord);
    }
    //test out
#ifdef TEST_BASE_REDO_UNDO
    if(oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId == UN_CHANGE_CONFIGTYPE)
    {
        std::cout<<"zyl base redoOneStepRecord base nochange"<<std::endl;
    }
    else
    {
        std::cout<<"zyl base redoOneStepRecord base new faceSize=="<<baseTriGeoImf.facecount<<std::endl;
    }
#endif
    return true;
}

bool TreeSupportRedoUndoHelper::redoOneStepRecordOld(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw)
{
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    TreeEntityListImf& treeEntityListImf = entityListImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityListImf.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= entityListImf.baseTriGeo;

    DataRecord& preData = oneStepRecord.PreAfterDataVecRecord[0].preData;
    DataRecord& afterData = oneStepRecord.PreAfterDataVecRecord[0].afterData;
    baseTriGeoImf = oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo;
    baseTriGeo = oneStepRecord.PreAfterDataVecRecord[0].afterData.baseGeo;
    if(oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId != UN_CHANGE_CONFIGTYPE) //一组操作的前后变化数据中的 baseConfigId 同时为 UN_CHANGE_CONFIGTYPE，或者同时不为 UN_CHANGE_CONFIGTYPE，否则就是异常
    {
        *m_baseConfigIdPrePtr = oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId; // 重做时，用当前组的baseconfig 进行还原
        *m_baseConfigIdPtr = oneStepRecord.PreAfterDataVecRecord[0].afterData.baseConfigId;
    }
    std::vector<TreeMy*> treeMyVec;
    for(auto& oneChangePre :preData.treeRecordVec)
    {
        TreeRecord*& treeRecord = oneChangePre.first;
        if(oneChangePre.second == DATA_DELETE) //先删除，之后也就做不了其他操作
        {
            //回退则删除原先中的 对应的tree 这是单纯数据上的删除
            deleteOneTree( (*m_idToTreeMapPtr)[treeRecord->treeId]);
            treeIdDeleteVec.push_back(treeRecord->treeId);
        }
        else if(oneChangePre.second ==  DATA_ADD) //add 之后的终结步可以是 delete，modify
        {
            for(auto& oneChangeAfter :afterData.treeRecordVec)
            {
                if(oneChangeAfter.first->treeId == oneChangePre.first->treeId)
                {
                    TreeRecord*& treeRecordAfter = oneChangeAfter.first;
                    if(oneChangeAfter.second == DATA_DELETE) //相当于空操作
                    {

                    }
                    else if(oneChangeAfter.second == DATA_MODIFY)
                    {
                        TreeMy* treeMy = exchangeToTreeMyData(treeRecordAfter);
                        TreeEntity supportTreeTri;
                        TreeEntityImf supportTreeTriImf;
                        DrawTreePara para;
                        drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        treeEntityList.push_back(std::move(supportTreeTri));
                        treeEntityListImf.push_back(std::move(supportTreeTriImf));
                        treeMyVec.push_back(treeMy);
                    }
                    else //就是一步add操作
                    {
                        //回退则向原先中添加 对应的tree
                        TreeMy* treeMy = exchangeToTreeMyData(treeRecord);
                        TreeEntity supportTreeTri;
                        TreeEntityImf supportTreeTriImf;
                        DrawTreePara para;
                        drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        treeEntityList.push_back(std::move(supportTreeTri));
                        treeEntityListImf.push_back(std::move(supportTreeTriImf));
                        treeMyVec.push_back(treeMy);
                    }
                    break;
                }
            }



        }
        else if(oneChangePre.second == DATA_MODIFY)
        {
            //先删除原先中的tree，再添加 pre中的备份的数据到原先的体系数据中

            for(auto& oneChangeAfter :afterData.treeRecordVec)
            {
                if(oneChangeAfter.first->treeId == oneChangePre.first->treeId) //有可能pre中的modify类型的数据在 after中没有对应，因为在发生modify之前手动编辑函数提前终止了
                {
                    TreeRecord*& treeRecordAfter = oneChangeAfter.first;
                    deleteOneTree( (*m_idToTreeMapPtr)[oneChangePre.first->treeId]); //不管终结是否delete或者modify 都需要delete原先的
                    treeIdDeleteVec.push_back(oneChangePre.first->treeId);
                    if(oneChangeAfter.second != DATA_DELETE) //终结步也是 modify，终结步的支撑添加回场景，否则就是 delete作为终结
                    {
                        TreeMy* treeMy = exchangeToTreeMyData(treeRecordAfter);
                        TreeEntity supportTreeTri;
                        TreeEntityImf supportTreeTriImf;
                        DrawTreePara para;
                        drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                        drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                        treeEntityList.push_back(std::move(supportTreeTri));
                        treeEntityListImf.push_back(std::move(supportTreeTriImf));
                        treeMyVec.push_back(treeMy);
                    }

                    break;
                }
            }
        }
        deleteTreeRecord(treeRecord);
    }
    for(auto& oneChangePre :preData.crossBarRecordVec)
    {
        CrossBarRecord*& crossBarRecord = oneChangePre.first;
        if(oneChangePre.second ==  DATA_DELETE)
        {
            //回退则删除原先中的 对应的 crossbar
            deleteCrossBar((*m_idToCrossBarMapPtr)[crossBarRecord->id]);
            crossBarIdDeleteVec.push_back(crossBarRecord->id);
        }
        else if(oneChangePre.second == DATA_ADD)
        {
            for(auto& oneChangeAfter :afterData.crossBarRecordVec)
            {
                if(oneChangeAfter.first->id == oneChangePre.first->id)
                {
                    CrossBarRecord*& crossBarRecordAfter = oneChangeAfter.first;
                    if(oneChangeAfter.second == DATA_DELETE) //空操作
                    {

                    }
                    else if(oneChangeAfter.second == DATA_MODIFY)
                    {
                        CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecordAfter);
                        drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
                    }
                    else if(oneChangeAfter.second == DATA_ADD)
                    {
                        //回退则向原先中添加 对应的 crossbar
                        CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecord);
                        drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
                    }
                    break;
                }
            }


        }
        else if(oneChangePre.second == DATA_MODIFY)
        {
            //先删除原先中的 crossbar，则添加 pre中的备份的数据到原先的体系数据中
            for(auto& oneChangeAfter :afterData.crossBarRecordVec)
            {
                if(oneChangeAfter.first->id == oneChangePre.first->id)
                {
                    CrossBarRecord*& crossBarRecordAfter = oneChangeAfter.first;
                    deleteCrossBar( (*m_idToCrossBarMapPtr)[oneChangePre.first->id]);
                    crossBarIdDeleteVec.push_back(oneChangePre.first->id);
                    if(oneChangeAfter.second != DATA_DELETE) // 起始操作是 modify， 终结操作也是 modify
                    {
                        CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecordAfter);
                        drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);
                    }
                    break;
                }
            }
        }
        deleteCrossBarRecord(crossBarRecord);

    }
    for(auto& oneChangeAfter :afterData.crossBarRecordVec)
    {
        CrossBarRecord*& crossBarRecord = oneChangeAfter.first;
        deleteCrossBarRecord(crossBarRecord);
    }
    for(auto& oneChangeAfter :afterData.treeRecordVec)
    {
        TreeRecord*& treeRecord = oneChangeAfter.first;
        deleteTreeRecord(treeRecord);
    }
    return true;
}
bool TreeSupportRedoUndoHelper::redo(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base redo"<<std::endl;
#endif
     visiteConfigRedoUndo();
    //copyToUndo
    if(redoRecord.size()==0)
         return false;
    OneStepRecord& oneStepRecord = redoRecord.back();
    //filterOneStepRecord(oneStepRecord);
    //拷贝一份到重做栈中
    copyToUndo( oneStepRecord);
    redoOneStepRecord(oneStepRecord,entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);

    redoRecord.pop_back();
     visiteConfigRedoUndo();
    return true;
}
//将当前的手动编辑的所有操作压入历史，发生在 退出手动编辑时的操作
bool TreeSupportRedoUndoHelper::pushOperatorToHistory(GeomTriangles& baseTriGeoOld,GeomTriangles& baseTriGeoNew)
{
     visiteConfigRedoUndo();
    OneStepRecord allStep;
    allStep.operatorType = OPERATOR_ALL_KIND;
    PreAfterDataRecord preAfterData;
    std::copy( operatorBufferRecord.begin(),operatorBufferRecord.end(), std::inserter(operatorRecord,operatorRecord.begin()));
    operatorBufferRecord.clear();
    if(operatorRecord.size()<1)
    {
        clearRedoRecord();
        redoRecord.clear();
        return false;
    }

    int configIdPreSearch = -2;
    int configIdCurSearch = -2;
    GeomTriangles baseTriGeoPreSearch;
    GeomTriangles baseTriGeoCurSearch;
    bool isSearchPreBaseSuc = false;
    for(int i=0;i<operatorRecord.size();i++) //此处需要找出底阀变化序列压缩成一条记录的过程，并将结果存入 allStep
    {
        auto& oneStep = operatorRecord[i];
        if(!oneStep.PreAfterDataVecRecord.empty())
        {

            if(oneStep.PreAfterDataVecRecord[0].preData.baseConfigId != UN_CHANGE_CONFIGTYPE && !isSearchPreBaseSuc) //找到第一个不为 UN_CHANGE_CONFIGTYPE 的preData,里面有当次序列操作需要的preBase
            { //第一个 UN_CHANGE_CONFIGTYPE 的 preData.baseConfigId 肯定是当次序列操作的 preBase
                configIdPreSearch = oneStep.PreAfterDataVecRecord[0].preData.baseConfigId;
                baseTriGeoPreSearch = oneStep.PreAfterDataVecRecord[0].preData.baseGeo;
                isSearchPreBaseSuc = true;
            }
            if(oneStep.PreAfterDataVecRecord[0].afterData.baseConfigId != UN_CHANGE_CONFIGTYPE) //一直寻找，直到找到最后一个,最后那个base就是当次序列操作的 curBase
            {
                configIdCurSearch = oneStep.PreAfterDataVecRecord[0].afterData.baseConfigId;
                baseTriGeoCurSearch = oneStep.PreAfterDataVecRecord[0].afterData.baseGeo;
            }
        }

        for(auto& preAfterDataTemp:oneStep.PreAfterDataVecRecord) // PreAfterDataVecRecord中最多存放一个元素
        {

            if(preAfterDataTemp.preData.treeRecordVec.size())
                std::copy( preAfterDataTemp.preData.treeRecordVec.begin(),preAfterDataTemp.preData.treeRecordVec.end(),std::back_inserter(preAfterData.preData.treeRecordVec) );
            if(preAfterDataTemp.preData.crossBarRecordVec.size())
                std::copy( preAfterDataTemp.preData.crossBarRecordVec.begin(),preAfterDataTemp.preData.crossBarRecordVec.end(),std::back_inserter(preAfterData.preData.crossBarRecordVec) );
            if(preAfterDataTemp.afterData.treeRecordVec.size())
                std::copy( preAfterDataTemp.afterData.treeRecordVec.begin(),preAfterDataTemp.afterData.treeRecordVec.end(),std::back_inserter(preAfterData.afterData.treeRecordVec) );
            if(preAfterDataTemp.afterData.crossBarRecordVec.size())
                std::copy( preAfterDataTemp.afterData.crossBarRecordVec.begin(),preAfterDataTemp.afterData.crossBarRecordVec.end(),std::back_inserter(preAfterData.afterData.crossBarRecordVec) );

        }
    }
    allStep.PreAfterDataVecRecord.push_back(std::move(preAfterData));
    filterOneStepRecord(allStep); //压缩成了一步历史记录
    //allStep.PreAfterDataVecRecord[0].preData.baseGeo = baseTriGeoOld; //原先的写法
    //allStep.PreAfterDataVecRecord[0].afterData.baseGeo = baseTriGeoNew;
    if(!isSearchPreBaseSuc)
    {
        //这种情况则当次操作的序列中的底阀全都没有发生变化，所以需要从historyUndo 找到最后存放有 base 的数据。但也不用那么麻烦，这种情况说明当前的 m_configIdPre,m_configId 在整个序列操作中没有发生改变。
        allStep.PreAfterDataVecRecord[0].preData.baseGeo = baseTriGeoOld;
        allStep.PreAfterDataVecRecord[0].afterData.baseGeo = baseTriGeoNew; //需要使用手动编辑支撑后重新生成的底阀
        allStep.PreAfterDataVecRecord[0].preData.baseConfigId = *m_baseConfigIdPrePtr;
        allStep.PreAfterDataVecRecord[0].afterData.baseConfigId = *m_baseConfigIdPtr;
    }
    else
    {
        allStep.PreAfterDataVecRecord[0].preData.baseGeo = baseTriGeoPreSearch; //手动编辑中多次操作底阀样式，取最初的样子作为 pre,最后的样子作为 after
        allStep.PreAfterDataVecRecord[0].afterData.baseGeo = baseTriGeoNew;
        allStep.PreAfterDataVecRecord[0].preData.baseConfigId = configIdPreSearch; //必定有 configIdPreSearch >= -1 的整数值，否则是异常
        allStep.PreAfterDataVecRecord[0].afterData.baseConfigId = configIdCurSearch;
    }
    operatorHistoryRecord.push_back(std::move(allStep));
    clearRedoRecord();
    redoRecord.clear();
    //clearUndoRecord(); //undoRecord 中的数据已经过滤压缩到 operatorHistoryRecord，不需要对 operatorRecord做深度清空
    operatorRecord.clear();
     visiteConfigRedoUndo();
    return true;
}
/*
bool TreeSupportRedoUndoHelper::rollBackAll(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    OneStepRecord allStep;
    allStep.operatorType = OPERATOR_ALL_KIND;
    PreAfterDataRecord preAfterData;
    // 将 operatorBufferRecord  合并进 operatorRecord
    std::copy( operatorBufferRecord.begin(),operatorBufferRecord.end(), std::inserter(operatorRecord,operatorRecord.begin()));
    operatorBufferRecord.clear();

    for(auto& oneStep:operatorRecord)
    {
         for(auto& preAfterDataTemp:oneStep.PreAfterDataVecRecord)
         {
            if(preAfterDataTemp.preData.treeRecordVec.size())
                std::copy( preAfterDataTemp.preData.treeRecordVec.begin(),preAfterDataTemp.preData.treeRecordVec.end(),std::back_inserter(preAfterData.preData.treeRecordVec) );
            if(preAfterDataTemp.preData.crossBarRecordVec.size())
                std::copy( preAfterDataTemp.preData.crossBarRecordVec.begin(),preAfterDataTemp.preData.crossBarRecordVec.end(),std::back_inserter(preAfterData.preData.crossBarRecordVec) );
            if(preAfterDataTemp.afterData.treeRecordVec.size())
                std::copy( preAfterDataTemp.afterData.treeRecordVec.begin(),preAfterDataTemp.afterData.treeRecordVec.end(),std::back_inserter(preAfterData.afterData.treeRecordVec) );
            if(preAfterDataTemp.afterData.crossBarRecordVec.size())
                std::copy( preAfterDataTemp.afterData.crossBarRecordVec.begin(),preAfterDataTemp.afterData.crossBarRecordVec.end(),std::back_inserter(preAfterData.afterData.crossBarRecordVec) );

         }
    }
    allStep.PreAfterDataVecRecord.push_back(std::move(preAfterData));

    filterOneStepRecord(allStep);
    clearRedoRecord();
    redoRecord.clear();
    copyToRedo(allStep);
    rollBackOneStepRecord( allStep,entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);
    operatorRecord.clear();

    //clear();

    return true;
}

*/
bool TreeSupportRedoUndoHelper::rollBackAll(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw)
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base rollBackAll"<<std::endl;
#endif
    visiteConfigRedoUndo();
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    if(operatorRecord.size() >0 || operatorBufferRecord.size() >0) //为了兼容老版本客户端
    {
        GeomTriangles baseTriGeoOld;
        GeomTriangles baseTriGeoNew;
        pushOperatorToHistory(baseTriGeoOld,baseTriGeoNew); //手动编辑一组操作压入成一条历史记录
    }
    if(operatorHistoryRecord.size()>0)
    {
        OneStepRecord& preHistoryStep = operatorHistoryRecord[operatorHistoryRecord.size()-1];
        copyToRedoHistory(preHistoryStep);
        rollBackOneStepRecord( preHistoryStep,entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec,isNeedDraw);
        operatorHistoryRecord.pop_back();
    }
     visiteConfigRedoUndo();
    return true;
}
bool TreeSupportRedoUndoHelper::redoAll(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw)
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base redoAll"<<std::endl;
#endif

     visiteConfigRedoUndo();
    if(redoHistoryRecord.size()==0)
        return false;
    OneStepRecord& oneStepRecord = redoHistoryRecord.back();
    //filterOneStepRecord(oneStepRecord);
    //拷贝一份到重做栈中
    copyToUndoHistory( oneStepRecord);
    redoOneStepRecord(oneStepRecord,entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec,isNeedDraw);
    redoHistoryRecord.pop_back();
    visiteConfigRedoUndo();
    return true;
}
bool TreeSupportRedoUndoHelper::rollBackOneStepRecord(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw)
{

    auto sortArray = [&](std::vector<std::pair<int,int>>& array){
        std::sort(array.begin(),array.end(),[&](std::pair<int,int>& ele1,std::pair<int,int>& ele2){
            return ele1.first <ele2.first;
        });
    };
    //array 需要是排序好的数组
    auto findIdInArray = [&](int id,const std::vector<std::pair<int,int>>& array,std::vector<int>& indexVOut){
        std::pair<int,int> ele(id,0);
        auto itr = std::lower_bound(array.begin(),array.end(),ele,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
            return ele1.first < ele2.first;
        });
        auto itr2 = std::upper_bound(array.begin(),array.end(),ele,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
            return ele1.first < ele2.first;
        }); //itr2 是最后一个 id搜索到的位置的下一个位置
        if(itr != array.end())
        {
            while (itr != itr2) {
                indexVOut.push_back(itr->second);
                itr++;
            }

        }
    };

    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    TreeEntityListImf& treeEntityListImf = entityListImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityListImf.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= entityListImf.baseTriGeo;

    DataRecord& preData = oneStepRecord.PreAfterDataVecRecord[0].preData;
    DataRecord& afterData = oneStepRecord.PreAfterDataVecRecord[0].afterData;


    if(preData.baseConfigId == UN_CHANGE_CONFIGTYPE) //最后的当次操作没有引起底阀变化，treeSupportLib 中的 preconfigid，和 curConfigid 保持不变，且当前回退操作不会引起底阀变更
    {
      //不用做什么
    }
    else
    {
        baseTriGeoImf = preData.baseGeo; //回退，所以用当前正在回退步骤的predata底座作为新底座。
        baseTriGeo = preData.baseGeo;
        *m_baseConfigIdPtr = preData.baseConfigId;
        /*
         //此处有个思维误区，其实不需要还原 m_baseConfigIdPre ，因为还原也用不到，绘制使用 m_baseConfigId 绘制，若继续连续做回退或者前进操作也用不着关心这个 m_baseConfigIdPre ，若用户回退后直接做其他操作，比如修改了底阀，则会把m_baseConfigId先暂存进 m_baseConfigIdPre，之后（m_baseConfigIdPre，新的m_baseConfigId）存入undo或者undohistory 中
        //寻找 configIdPre,从局部的undo栈中优先查找，找不到再去undohistory 中查找，有没有简单些的方法？？
        //operatorRecord 中该函数执行区域还没有对当次操作从其中移除。
        std::vector<int> configIdPreSearchV; //以下处理方法同时能使用从 undohistory 和undo  堆栈中回退的情况，从history 回退则 operatorBufferRecord operatorRecord 都为空
        for(auto& ele:operatorHistoryRecord)
        {
            configIdPreSearchV.push_back(ele.PreAfterDataVecRecord[0].preData.baseConfigId);
            configIdPreSearchV.push_back(ele.PreAfterDataVecRecord[0].afterData.baseConfigId);
        }
        for(auto& ele:operatorBufferRecord)
        {
            configIdPreSearchV.push_back(ele.PreAfterDataVecRecord[0].preData.baseConfigId);
            configIdPreSearchV.push_back(ele.PreAfterDataVecRecord[0].afterData.baseConfigId);
        }
        for(auto& ele:operatorRecord)
        {
            configIdPreSearchV.push_back(ele.PreAfterDataVecRecord[0].preData.baseConfigId);
            configIdPreSearchV.push_back(ele.PreAfterDataVecRecord[0].afterData.baseConfigId);
        }
        if(configIdPreSearchV.size()<=2) //只有一次操作
        {
            *m_baseConfigIdPrePtr = -1; // 还原为默认值
        }
        else
        {
            bool isFind = false;
            for(int t=(configIdPreSearchV.size()-1-3);t>=0;t--)
            {
                int configIdTemp = configIdPreSearchV[t];
                if(configIdTemp != UN_CHANGE_CONFIGTYPE)
                {
                    *m_baseConfigIdPrePtr = configIdTemp;
                    isFind = true;
                    break;
                }
            }
            if(!isFind)
            {
                *m_baseConfigIdPrePtr = -1; //这种情况按理是不会发生的，发生了就是bug，用这种写法当做是处理下异常
            }
        }
        */
    }


    std::vector<std::pair<int,int>> idIndexAfterTreeV;
    std::vector<std::pair<int,int>> idIndexAfterCrossV;
    std::vector<int> indexFindV;
    for(int i =0;i<afterData.treeRecordVec.size();i++)
    {
        idIndexAfterTreeV.emplace_back(afterData.treeRecordVec[i].first->treeId,i);
    }
    sortArray(idIndexAfterTreeV);
    for(int i =0;i<afterData.crossBarRecordVec.size();i++)
    {
        idIndexAfterCrossV.emplace_back(afterData.crossBarRecordVec[i].first->id,i);
    }
    sortArray(idIndexAfterCrossV);


    for(auto& oneChangePre :preData.treeRecordVec)
    {
        TreeRecord*& treeRecord = oneChangePre.first;
        if(oneChangePre.second == DATA_ADD) //先添加，后修改，那么这组操作的回退就直接删除掉这根支撑即可 ，但如果是先添加后删除，那么就相当于本身什么也没做
        {
            indexFindV.clear();
            findIdInArray(oneChangePre.first->treeId,idIndexAfterTreeV,indexFindV);
            if(indexFindV.size()>0)
            //for(auto& oneChangeAfter :afterData.treeRecordVec)
            {
                auto& oneChangeAfter = afterData.treeRecordVec[indexFindV[0]];
                if(oneChangeAfter.first->treeId == oneChangePre.first->treeId)
                {
                    if(oneChangeAfter.second != DATA_DELETE) //一组操作中先添加，后删除，那么相当于什么也没做，空操作
                    {
                        //回退则删除原先中的 对应的tree 这是单纯数据上的删除
                        deleteOneTree( (*m_idToTreeMapPtr)[treeRecord->treeId]);
                        treeIdDeleteVec.push_back(treeRecord->treeId);
                    }
                }
            }

        }
        else if(oneChangePre.second == DATA_DELETE)
        {

            //回退则向原先中添加 对应的tree
            TreeMy* treeMy = exchangeToTreeMyData(treeRecord);
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeTriImf;
            DrawTreePara para;
            //drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
            //drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
            drawHelper->calDrawtreeParaUpdate(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
            drawHelper->drawTreeUpdate(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
            treeEntityList.push_back(std::move(supportTreeTri));
            treeEntityListImf.push_back(std::move(supportTreeTriImf));


        }
        else if(oneChangePre.second == DATA_MODIFY)
        {

            //先删除原先中的tree，再添加 pre中的备份的数据到原先的体系数据中

            indexFindV.clear();
            findIdInArray(oneChangePre.first->treeId,idIndexAfterTreeV,indexFindV);
            if(indexFindV.size()>0)
            //for(auto& oneChangeAfter :afterData.treeRecordVec)
            {
                auto& oneChangeAfter = afterData.treeRecordVec[indexFindV[0]];
                //if(oneChangeAfter.first->treeId == oneChangePre.first->treeId)
                {
                    if(oneChangeAfter.second != DATA_DELETE)//存在 pre： modify， after：DELETE 的情况，比如 删除归并支撑中内藏中央支撑，则先中央支撑modifu，再DELETE
                    {
                        deleteOneTree( (*m_idToTreeMapPtr)[oneChangeAfter.first->treeId]);
                        treeIdDeleteVec.push_back(oneChangeAfter.first->treeId);
                    }
                    TreeMy* treeMy = exchangeToTreeMyData(treeRecord);
                    TreeEntity supportTreeTri;
                    TreeEntityImf supportTreeTriImf;
                    DrawTreePara para;
                    //drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                    //drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                    drawHelper->calDrawtreeParaUpdate(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                    drawHelper->drawTreeUpdate(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                    treeEntityList.push_back(std::move(supportTreeTri));
                    treeEntityListImf.push_back(std::move(supportTreeTriImf));

                }
            }
        }
        deleteTreeRecord(treeRecord);
    }
    for(auto& oneChangePre :preData.crossBarRecordVec)
    {
        CrossBarRecord*& crossBarRecord = oneChangePre.first;
        if(oneChangePre.second == DATA_ADD)
        {
            //回退则删除原先中的 对应的 crossbar
            if((*m_idToCrossBarMapPtr)[crossBarRecord->id] !=NULL) // 会等于 NULL 就是一组操作中先添加，后删除，等于空操作，那么就不用处理
            {
                deleteCrossBar((*m_idToCrossBarMapPtr)[crossBarRecord->id]);
                crossBarIdDeleteVec.push_back(crossBarRecord->id);
            }

        }
        else if(oneChangePre.second == DATA_DELETE)
        {
            //回退则向原先中添加 对应的 crossbar
            CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecord);
            drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);

        }
        else if(oneChangePre.second == DATA_MODIFY)
        {
            //先删除原先中的 crossbar，则添加 pre中的备份的数据到原先的体系数据中
            indexFindV.clear();
            findIdInArray(oneChangePre.first->id,idIndexAfterCrossV,indexFindV);
            if(indexFindV.size()>0)
            //for(auto& oneChangeAfter :afterData.crossBarRecordVec)
            {
                auto& oneChangeAfter = afterData.crossBarRecordVec[indexFindV[0]];
                if(oneChangeAfter.first->id == oneChangePre.first->id)
                {
                    if((*m_idToCrossBarMapPtr)[oneChangeAfter.first->id] !=NULL)
                    {
                        deleteCrossBar( (*m_idToCrossBarMapPtr)[oneChangeAfter.first->id]);
                        crossBarIdDeleteVec.push_back(oneChangeAfter.first->id);
                    }
                    CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecord);
                    drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);


                }
            }
        }
        deleteCrossBarRecord(crossBarRecord);

    }
    for(auto& oneChangeAfter :afterData.crossBarRecordVec)  //清理内存
    {
        CrossBarRecord*& crossBarRecord = oneChangeAfter.first;
        deleteCrossBarRecord(crossBarRecord);
    }
    for(auto& oneChangeAfter :afterData.treeRecordVec)
    {
        TreeRecord*& treeRecord = oneChangeAfter.first;
        deleteTreeRecord(treeRecord);
    }

    //test out
#ifdef TEST_BASE_REDO_UNDO
    if(oneStepRecord.PreAfterDataVecRecord[0].preData.baseConfigId == UN_CHANGE_CONFIGTYPE)
    {
        std::cout<<"zyl base rollBackOneStepRecord base nochange"<<std::endl;
    }
    else
    {
        std::cout<<"zyl base rollBackOneStepRecord base new faceSize=="<<baseTriGeoImf.facecount<<std::endl;
    }
#endif
    return true;
}

//oneStepRecord 关联的深度数据会深度删除，指针关联的数据会深度删除，所以用完 oneStepRecord 后，直接把它栈上删除即可
bool TreeSupportRedoUndoHelper::rollBackOneStepRecordOld(OneStepRecord& oneStepRecord,EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec,bool isNeedDraw)
{
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    TreeEntityListImf& treeEntityListImf = entityListImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityListImf.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= entityListImf.baseTriGeo;

    DataRecord& preData = oneStepRecord.PreAfterDataVecRecord[0].preData;
    DataRecord& afterData = oneStepRecord.PreAfterDataVecRecord[0].afterData;
    baseTriGeoImf = preData.baseGeo; //回退，所以用先前的底座作为新底座。
    baseTriGeo = preData.baseGeo;
    for(auto& oneChangePre :preData.treeRecordVec)
    {
         TreeRecord*& treeRecord = oneChangePre.first;
         if(oneChangePre.second == DATA_ADD) //先添加，后修改，那么这组操作的回退就直接删除掉这根支撑即可 ，但如果是先添加后删除，那么就相当于本身什么也没做
         {
             for(auto& oneChangeAfter :afterData.treeRecordVec)
             {
                 if(oneChangeAfter.first->treeId == oneChangePre.first->treeId)
                 {
                    if(oneChangeAfter.second != DATA_DELETE) //一组操作中先添加，后删除，那么相当于什么也没做，空操作
                     {
                         //回退则删除原先中的 对应的tree 这是单纯数据上的删除
                         deleteOneTree( (*m_idToTreeMapPtr)[treeRecord->treeId]);
                         treeIdDeleteVec.push_back(treeRecord->treeId);
                     }
                    break;
                 }
             }

         }
         else if(oneChangePre.second == DATA_DELETE)
         {
            //回退则向原先中添加 对应的tree
            TreeMy* treeMy = exchangeToTreeMyData(treeRecord);
            TreeEntity supportTreeTri;
            TreeEntityImf supportTreeTriImf;
            DrawTreePara para;
            drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
            drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
            treeEntityList.push_back(std::move(supportTreeTri));
            treeEntityListImf.push_back(std::move(supportTreeTriImf));


         }
         else if(oneChangePre.second == DATA_MODIFY)
         {
            //先删除原先中的tree，再添加 pre中的备份的数据到原先的体系数据中

            for(auto& oneChangeAfter :afterData.treeRecordVec)
            {
                if(oneChangeAfter.first->treeId == oneChangePre.first->treeId)
                {
                    if(oneChangeAfter.second != DATA_DELETE)//存在 pre： modify， after：DELETE 的情况，比如 删除归并支撑中内藏中央支撑，则先中央支撑modifu，再DELETE
                    {
                        deleteOneTree( (*m_idToTreeMapPtr)[oneChangeAfter.first->treeId]);
                        treeIdDeleteVec.push_back(oneChangeAfter.first->treeId);
                    }
                    TreeMy* treeMy = exchangeToTreeMyData(treeRecord);
                    TreeEntity supportTreeTri;
                    TreeEntityImf supportTreeTriImf;
                    DrawTreePara para;
                    drawHelper->calDrawtreePara(treeMy,treeMy->configId,treeMy->isAdaptivePara,treeMy->wholeScale,true,para);
                    drawHelper->drawTree(treeMy,para,supportTreeTri,supportTreeTriImf,isNeedDraw);
                    treeEntityList.push_back(std::move(supportTreeTri));
                    treeEntityListImf.push_back(std::move(supportTreeTriImf));
                    break;
                }
            }
         }
         deleteTreeRecord(treeRecord);
    }
    for(auto& oneChangePre :preData.crossBarRecordVec)
    {
         CrossBarRecord*& crossBarRecord = oneChangePre.first;
         if(oneChangePre.second == DATA_ADD)
         {
            //回退则删除原先中的 对应的 crossbar
            if((*m_idToCrossBarMapPtr)[crossBarRecord->id] !=NULL) // 会等于 NULL 就是一组操作中先添加，后删除，等于空操作，那么就不用处理
            {
                deleteCrossBar((*m_idToCrossBarMapPtr)[crossBarRecord->id]);
                crossBarIdDeleteVec.push_back(crossBarRecord->id);
            }

         }
         else if(oneChangePre.second == DATA_DELETE)
         {
            //回退则向原先中添加 对应的 crossbar
            CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecord);
            drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);

         }
         else if(oneChangePre.second == DATA_MODIFY)
         {
            //先删除原先中的 crossbar，则添加 pre中的备份的数据到原先的体系数据中
            for(auto& oneChangeAfter :afterData.crossBarRecordVec)
            {
                if(oneChangeAfter.first->id == oneChangePre.first->id)
                {
                    if((*m_idToCrossBarMapPtr)[oneChangeAfter.first->id] !=NULL)
                    {
                        deleteCrossBar( (*m_idToCrossBarMapPtr)[oneChangeAfter.first->id]);
                        crossBarIdDeleteVec.push_back(oneChangeAfter.first->id);
                    }
                    CrossBarMy* crossBarMy = exchangeToCrossBarMyData( crossBarRecord);
                    drawHelper->drawConnectBranch(crossBarMy, crossBarEntityList,crossBarEntityListImf,isNeedDraw);

                    break;
                }
            }
         }
         deleteCrossBarRecord(crossBarRecord);

    }
    for(auto& oneChangeAfter :afterData.crossBarRecordVec)  //清理内存
    {
         CrossBarRecord*& crossBarRecord = oneChangeAfter.first;
         deleteCrossBarRecord(crossBarRecord);
    }
    for(auto& oneChangeAfter :afterData.treeRecordVec)
    {
         TreeRecord*& treeRecord = oneChangeAfter.first;
         deleteTreeRecord(treeRecord);
    }

    return true;
}
bool TreeSupportRedoUndoHelper::rollBack(EntityList& entityList,EntityListImf& entityListImf,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base rollBack"<<std::endl;
#endif

    visiteConfigRedoUndo();
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;
    GeomTriangles& baseTriGeoImf= entityListImf.baseTriGeo;
    TreeEntityListImf& treeEntityListImf = entityListImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = entityListImf.crossBarEntityList;

    if(operatorRecord.size()==0) //操作允许的最大20次存放在 operatorRecord，后退到这步就不允许再后退。
         return false;
    OneStepRecord& oneStepRecord = operatorRecord.back();
    //filterOneStepRecord(oneStepRecord);
    //拷贝一份到重做栈中
    copyToRedo( oneStepRecord);
    rollBackOneStepRecord( oneStepRecord,entityList,entityListImf,treeIdDeleteVec,crossBarIdDeleteVec);
    operatorRecord.pop_back();
     visiteConfigRedoUndo();
    return true;
}
bool TreeSupportRedoUndoHelper::setUndoLimit(int maxRecordNum)
{
    m_maxRollbackNum = maxRecordNum;
    //m_maxRollbackNum = 4;
    return true;
}
int TreeSupportRedoUndoHelper::getCanUndoNum()
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base getCanUndoNum == "<<operatorRecord.size()<<std::endl;
#endif

    return operatorRecord.size();
}
int TreeSupportRedoUndoHelper::getCanRedoNum()
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base getCanRedoNum == "<<redoRecord.size()<<std::endl;
#endif
    return redoRecord.size();
}
int TreeSupportRedoUndoHelper::getCanHistoryUndoNum()
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base getCanHistoryUndoNum == "<<operatorHistoryRecord.size()<<std::endl;
#endif
    return operatorHistoryRecord.size();
}
int TreeSupportRedoUndoHelper::getCanHistoryRedoNum()
{
#ifdef TEST_BASE_REDO_UNDO
    std::cout<<"zyl base getCanHistoryRedoNum == "<<redoHistoryRecord.size()<<std::endl;
#endif
    return redoHistoryRecord.size();
}
bool TreeSupportRedoUndoHelper::exchangeStepToScene(std::vector<OneStepRecord>& stepIn,std::vector<OneStepRecordScene>& stepSceneOut)
{
    for(auto& oneStepRecord:stepIn)
    {
        OneStepRecordScene oneStepRecordScene;
        oneStepRecordScene.operatorType = oneStepRecord.operatorType;
        for(auto& preAfterData:oneStepRecord.PreAfterDataVecRecord)
        {
            PreAfterDataRecordScene preAfterDataRecordScene;
            DataRecord& preData = preAfterData.preData;
            DataRecord& afterData = preAfterData.afterData;
            for(auto& item:preData.treeRecordVec)
            {
                preAfterDataRecordScene.preData.treeRecordVec.emplace_back(item.first->treeIdRecord,item.second);
            }
            for(auto& item:preData.crossBarRecordVec)
            {
                preAfterDataRecordScene.preData.crossBarRecordVec.emplace_back(item.first->idRecord,item.second);

            }
            for(auto& item:afterData.treeRecordVec)
            {
                preAfterDataRecordScene.afterData.treeRecordVec.emplace_back(item.first->treeIdRecord,item.second);

            }
            for(auto& item:afterData.crossBarRecordVec)
            {
                preAfterDataRecordScene.afterData.crossBarRecordVec.emplace_back(item.first->idRecord,item.second);

            }
            preAfterDataRecordScene.preData.baseGeo = preData.baseGeo;
            preAfterDataRecordScene.afterData.baseGeo = afterData.baseGeo;
            preAfterDataRecordScene.preData.baseConfigId = preData.baseConfigId;
            preAfterDataRecordScene.afterData.baseConfigId = afterData.baseConfigId;
            oneStepRecordScene.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecordScene));
        }
        stepSceneOut.push_back(std::move(oneStepRecordScene));
    }
    return true;
}
bool TreeSupportRedoUndoHelper::exchangeSceneToStep(std::vector<OneStepRecordScene>& stepSceneIn,std::vector<OneStepRecord>& stepOut)
{
    for(auto& oneStepRecordScene:stepSceneIn)
    {
        OneStepRecord oneStepRecord;
        oneStepRecord.operatorType = oneStepRecordScene.operatorType;
        for(auto& preAfterData:oneStepRecordScene.PreAfterDataVecRecord)
        {
            PreAfterDataRecord preAfterDataRecord;
            DataRecordScene& preData = preAfterData.preData;
            DataRecordScene& afterData = preAfterData.afterData;
            for(auto& item:preData.treeRecordVec)
            {
                preAfterDataRecord.preData.treeRecordVec.emplace_back(m_idToRecordTreeMap[item.first],item.second);
            }
            for(auto& item:preData.crossBarRecordVec)
            {
                preAfterDataRecord.preData.crossBarRecordVec.emplace_back(m_idToRecordCrossBarMap[item.first],item.second);

            }
            for(auto& item:afterData.treeRecordVec)
            {
                preAfterDataRecord.afterData.treeRecordVec.emplace_back(m_idToRecordTreeMap[item.first],item.second);

            }
            for(auto& item:afterData.crossBarRecordVec)
            {
                preAfterDataRecord.afterData.crossBarRecordVec.emplace_back(m_idToRecordCrossBarMap[item.first],item.second);

            }
            preAfterDataRecord.preData.baseGeo = preData.baseGeo;
            preAfterDataRecord.afterData.baseGeo = afterData.baseGeo;
            preAfterDataRecord.preData.baseConfigId = preData.baseConfigId;
            preAfterDataRecord.afterData.baseConfigId = afterData.baseConfigId;

            oneStepRecord.PreAfterDataVecRecord.push_back(std::move(preAfterDataRecord));
        }
        stepOut.push_back(std::move(oneStepRecord));
    }
    return true;
}
//客户端会不断的创建新的 支撑对象，这些支撑对象不用时会删除，后续操作时用户回退则又需要重新恢复之前的支撑对象，同时需要对恢复后的支撑对象能继续做撤销动作，所以之前的支撑对象的redoundo数据也需要导出给客户端保存场景。
//客户端不会去修改这个 undoRedoSceneOut 数据，原样导出，之后恢复支撑对象时再原样导入。
bool TreeSupportRedoUndoHelper::getUndoRedoScene(UndoRedoScene& undoRedoScene)
{
    for(auto& recordNodeEle :m_idToRecordNodeMap)
    {
        auto& recordNode = recordNodeEle.second;
        NodeRecordScene recordNodeScene;
        recordNodeScene.point = {(float)recordNode->point[0],(float)recordNode->point[1],(float)recordNode->point[2]};
        recordNodeScene.normal = {(float)recordNode->normal[0],(float)recordNode->normal[1],(float)recordNode->normal[2]};
        recordNodeScene.isValid = recordNode->isValid;
        recordNodeScene.attr = recordNode->attr;
        recordNodeScene.treeId = recordNode->treeId;
        recordNodeScene.nodeId = recordNode->nodeId;
        recordNodeScene.nodeIdRecord = recordNode->nodeIdRecord; //recordNodeScene.nodeIdRecord 就是 recordNodeEle.first
        if(recordNode->pre != nullptr)
            recordNodeScene.pre = recordNode->pre->nodeIdRecord;
        else
            recordNodeScene.pre = -1; //-1表示 nullptr
        for(auto& child:recordNode->childNodeList)
        {
            recordNodeScene.childNodeList.push_back(child->nodeIdRecord);
        }
        undoRedoScene.idToRecordNodeSceneMap[recordNodeEle.first] = std::move(recordNodeScene);
    }
    for(auto& recordCrossEle :m_idToRecordCrossBarMap)
    {
        auto& recordCross = recordCrossEle.second;
        CrossBarRecordScene crossBarRecordScene;
        crossBarRecordScene.idRecord = recordCross->idRecord;
        crossBarRecordScene.id = recordCross->id;
        crossBarRecordScene.startTreeId = recordCross->startTreeId;
        crossBarRecordScene.endTreeId = recordCross->endTreeId;
        crossBarRecordScene.configId = recordCross->configId;
        crossBarRecordScene.isValid = recordCross->isValid;
        crossBarRecordScene.startPoint = recordCross->startPoint;
        crossBarRecordScene.endPoint = recordCross->endPoint;
        undoRedoScene.idToRecordCrossBarSceneMap[recordCrossEle.first] = std::move(crossBarRecordScene);
    }
    for(auto& recordTreeEle :m_idToRecordTreeMap)
    {
        auto& recordTree = recordTreeEle.second;

        TreeRecordScene treeRecordScene;

        treeRecordScene.treeIdRecord = recordTree->treeIdRecord;
        treeRecordScene.configId = recordTree->configId;
        treeRecordScene.treeId = recordTree->treeId;
        treeRecordScene.treeAttr = recordTree->treeAttr;
        treeRecordScene.treeChildAttr = recordTree->treeChildAttr;
        treeRecordScene.isGroundTree = recordTree->isGroundTree;
        treeRecordScene.isValid = recordTree->isValid;
        treeRecordScene.isAdaptivePara = recordTree->isAdaptivePara;
        treeRecordScene.wholeScale = recordTree->wholeScale;
        treeRecordScene.retrogradeScale = recordTree->retrogradeScale;
        treeRecordScene.upLinkScale = recordTree->upLinkScale;
        treeRecordScene.isHasStick = recordTree->isHasStick;
        treeRecordScene.isMergeFrom = recordTree->isMergeFrom;
        treeRecordScene.isMergeTo = recordTree->isMergeTo;
        treeRecordScene.mergeToTreeId = recordTree->mergeToTreeId;
        treeRecordScene.isSmallPillar = recordTree->isSmallPillar;
        treeRecordScene.isReinForceSingleTree = recordTree->isReinForceSingleTree;
        treeRecordScene.lowestCrossBarH = recordTree->lowestCrossBarH;
        treeRecordScene.heighestCrossBarH = recordTree->heighestCrossBarH;
        treeRecordScene.connectTreeSet = recordTree->connectTreeSet;
        treeRecordScene.upEmbedDistanceInPart = recordTree->upEmbedDistanceInPart;
        treeRecordScene.supportId = recordTree->supportId;
        treeRecordScene.isHalfTree = recordTree->isHalfTree;
        treeRecordScene.stickNode = recordTree->stickNode->nodeIdRecord;
        for(auto& ele: recordTree->jointPointVec)
        {
            treeRecordScene.jointPointVec.push_back(ele->nodeIdRecord);
        }
        for(auto& ele: recordTree->bottomPointVec)
        {
            treeRecordScene.bottomPointVec.push_back(ele->nodeIdRecord);
        }
        for(auto& ele: recordTree->leafNodeVec)
        {
            treeRecordScene.leafNodeVec.push_back(ele->nodeIdRecord);
        }

        treeRecordScene.supportTip.attr = recordTree->supportTip.attr;
        treeRecordScene.supportTip.attrChild = recordTree->supportTip.attrChild;
        treeRecordScene.supportTip.tipId = recordTree->supportTip.tipId;
        treeRecordScene.supportTip.point = {(float)recordTree->supportTip.point[0],(float)recordTree->supportTip.point[1],(float)recordTree->supportTip.point[2]};
        treeRecordScene.supportTip.normnal = {(float)recordTree->supportTip.normnal[0],(float)recordTree->supportTip.normnal[1],(float)recordTree->supportTip.normnal[2]};
        treeRecordScene.supportTip.faceIndex = recordTree->supportTip.faceId; // 此处要小心，考虑优化参数对应关系????
        undoRedoScene.idToRecordTreeSceneMap[recordTreeEle.first] = std::move(treeRecordScene);
    }
    exchangeStepToScene(operatorBufferRecord,undoRedoScene.operatorBufferRecord);
    exchangeStepToScene(operatorHistoryRecord,undoRedoScene.operatorHistoryRecord);
    exchangeStepToScene(operatorRecord,undoRedoScene.operatorRecord);
    exchangeStepToScene(redoRecord,undoRedoScene.redoRecord);
    exchangeStepToScene(redoHistoryRecord,undoRedoScene.redoHistoryRecord);

    return true;
}
bool TreeSupportRedoUndoHelper::setUndoRedoScene(UndoRedoScene& undoRedoScene)
{
    for(auto& recordNodeEle :undoRedoScene.idToRecordNodeSceneMap )
    {
        auto& recordNodeScene = recordNodeEle.second;
        NodeRecord* recordNode = new NodeRecord;
        recordNode->point = {(float)recordNodeScene.point[0],(float)recordNodeScene.point[1],(float)recordNodeScene.point[2]};
        recordNode->normal = {(float)recordNodeScene.normal[0],(float)recordNodeScene.normal[1],(float)recordNodeScene.normal[2]};
        recordNode->isValid = recordNodeScene.isValid;
        recordNode->attr = recordNodeScene.attr;
        recordNode->treeId = recordNodeScene.treeId;
        recordNode->nodeId = recordNodeScene.nodeId;
        recordNode->nodeIdRecord = recordNodeScene.nodeIdRecord; //recordNodeScene.nodeIdRecord 就是 recordNodeEle.first
        //recordNode->pre = recordNodeScene.pre.nodeIdRecord; //数据准备齐全后更新
        for(auto& child:recordNode->childNodeList)
        {
            //recordNodeScene.childNodeList.push_back(child->nodeIdRecord); //数据准备齐全后更新
        }
        m_idToRecordNodeMap[recordNode->nodeIdRecord] = recordNode;
    }
    for(auto& recordNodeEle:m_idToRecordNodeMap)
    {
        NodeRecordScene& nodeRecordScene =  undoRedoScene.idToRecordNodeSceneMap[recordNodeEle.first];
        int preId = nodeRecordScene.pre;
        if(preId != -1)
            recordNodeEle.second->pre = m_idToRecordNodeMap[preId];
        else
            recordNodeEle.second->pre = nullptr;
        for(auto& childId:nodeRecordScene.childNodeList)
        {
            recordNodeEle.second->childNodeList.push_back( m_idToRecordNodeMap[childId] );
        }
    }
    for(auto& recordCrossSceneEle :undoRedoScene.idToRecordCrossBarSceneMap)
    {
        CrossBarRecord* crossRecord = new CrossBarRecord();
        auto& crossBarRecordScene = recordCrossSceneEle.second;
        crossRecord->idRecord = crossBarRecordScene.idRecord;
        crossRecord->id = crossBarRecordScene.id;
        crossRecord->startTreeId = crossBarRecordScene.startTreeId;
        crossRecord->endTreeId = crossBarRecordScene.endTreeId;
        crossRecord->configId = crossBarRecordScene.configId;
        crossRecord->isValid = crossBarRecordScene.isValid;
        crossRecord->startPoint = crossBarRecordScene.startPoint;
        crossRecord->endPoint = crossBarRecordScene.endPoint;
        m_idToRecordCrossBarMap[recordCrossSceneEle.first] = crossRecord;
    }
    for(auto& recordTreeSceneEle :undoRedoScene.idToRecordTreeSceneMap)
    {
        auto& recordTreeScene = recordTreeSceneEle.second;
        TreeRecord* treeRecord = new TreeRecord();

        treeRecord->treeIdRecord = recordTreeScene.treeIdRecord;
        treeRecord->configId = recordTreeScene.configId;
        treeRecord->treeId = recordTreeScene.treeId;
        treeRecord->treeAttr = recordTreeScene.treeAttr;
        treeRecord->treeChildAttr = recordTreeScene.treeChildAttr;
        treeRecord->isGroundTree = recordTreeScene.isGroundTree;
        treeRecord->isValid = recordTreeScene.isValid;
        treeRecord->isAdaptivePara = recordTreeScene.isAdaptivePara;
        treeRecord->wholeScale = recordTreeScene.wholeScale;
        treeRecord->retrogradeScale = recordTreeScene.retrogradeScale;
        treeRecord->upLinkScale = recordTreeScene.upLinkScale;
        treeRecord->isHasStick = recordTreeScene.isHasStick;
        treeRecord->isMergeFrom = recordTreeScene.isMergeFrom;
        treeRecord->isMergeTo = recordTreeScene.isMergeTo;
        treeRecord->mergeToTreeId = recordTreeScene.mergeToTreeId;
        treeRecord->isSmallPillar = recordTreeScene.isSmallPillar;
        treeRecord->isReinForceSingleTree = recordTreeScene.isReinForceSingleTree;
        treeRecord->lowestCrossBarH = recordTreeScene.lowestCrossBarH;
        treeRecord->heighestCrossBarH = recordTreeScene.heighestCrossBarH;
        treeRecord->connectTreeSet = recordTreeScene.connectTreeSet;
        treeRecord->upEmbedDistanceInPart = recordTreeScene.upEmbedDistanceInPart;
        treeRecord->supportId = recordTreeScene.supportId;
        treeRecord->isHalfTree = recordTreeScene.isHalfTree;
        treeRecord->stickNode = m_idToRecordNodeMap[recordTreeScene.stickNode];
        for(auto& id: recordTreeScene.jointPointVec)
        {
            treeRecord->jointPointVec.push_back(m_idToRecordNodeMap[id]);
        }
        for(auto& id: recordTreeScene.bottomPointVec)
        {
            treeRecord->bottomPointVec.push_back(m_idToRecordNodeMap[id]);
        }
        for(auto& id: recordTreeScene.leafNodeVec)
        {
            treeRecord->leafNodeVec.push_back(m_idToRecordNodeMap[id]);
        }

        treeRecord->supportTip.attr = recordTreeScene.supportTip.attr;
        treeRecord->supportTip.attrChild = recordTreeScene.supportTip.attrChild;
        treeRecord->supportTip.tipId = recordTreeScene.supportTip.tipId;
        treeRecord->supportTip.point = {(float)recordTreeScene.supportTip.point[0],(float)recordTreeScene.supportTip.point[1],(float)recordTreeScene.supportTip.point[2]};
        treeRecord->supportTip.normnal = {(float)recordTreeScene.supportTip.normnal[0],(float)recordTreeScene.supportTip.normnal[1],(float)recordTreeScene.supportTip.normnal[2]};
        treeRecord->supportTip.faceId = recordTreeScene.supportTip.faceIndex; // 此处要小心，考虑优化参数对应关系????? 由于同一个模型setmode时，faceindex 对应的faceid 是唯一的映射，且不用序列化到文件中，所以可以考虑两个变量表达同一个意思
        m_idToRecordTreeMap[recordTreeSceneEle.first] = treeRecord;
    }
    exchangeSceneToStep(undoRedoScene.operatorBufferRecord,operatorBufferRecord);
    exchangeSceneToStep(undoRedoScene.operatorHistoryRecord,operatorHistoryRecord);
    exchangeSceneToStep(undoRedoScene.operatorRecord,operatorRecord);
    exchangeSceneToStep(undoRedoScene.redoRecord,redoRecord);
    exchangeSceneToStep(undoRedoScene.redoHistoryRecord,redoHistoryRecord);

    return true;
}
//recordID因为在客户端使用的情况下的临时数据，不会备份到场景文件中，所以导入的场景数据的 recordid不会和当前的计数器发生冲突，所以不用做recordid的映射
bool TreeSupportRedoUndoHelper::updateIdAfterSceneRecover(SceneOldIdToNew& sceneOldIdToNew)
{
    for(auto& ele: m_idToRecordNodeMap)
    {
        ele.second->nodeId = sceneOldIdToNew.oldToNewNodeIDMap_[ele.second->nodeId];
        ele.second->treeId = sceneOldIdToNew.oldToNewTreeIDMap_[ele.second->treeId];
    }
    for(auto& ele: m_idToRecordTreeMap)
    {
        if(ele.second->isMergeFrom && !ele.second->isMergeTo)
            ele.second->mergeToTreeId = sceneOldIdToNew.oldToNewTreeIDMap_[ele.second->mergeToTreeId];
        else
            ele.second->mergeToTreeId = -1;
        ele.second->treeId = sceneOldIdToNew.oldToNewTreeIDMap_[ele.second->treeId];
        ele.second->configId = sceneOldIdToNew.oldToNewConfigIDMap_[ele.second->configId];
        ele.second->supportTip.tipId = sceneOldIdToNew.oldToNewSupportTipIDMap_[ele.second->supportTip.tipId];
        ele.second->supportId = sceneOldIdToNew.oldToNewSupportTipIDMap_[ele.second->supportId];
        std::set<int> connectTreeSetNew;
        for(auto& connectTreeId:ele.second->connectTreeSet)
        {
            connectTreeSetNew.insert(sceneOldIdToNew.oldToNewTreeIDMap_[connectTreeId]);
        }
        ele.second->connectTreeSet = connectTreeSetNew;
    }
    for(auto& ele: m_idToRecordCrossBarMap)
    {
        ele.second->configId = sceneOldIdToNew.oldToNewConfigIDMap_[ele.second->configId];
        ele.second->id = sceneOldIdToNew.oldToNewCrossBarIDMap_[ele.second->id];
        ele.second->startTreeId = sceneOldIdToNew.oldToNewTreeIDMap_[ele.second->startTreeId];
        ele.second->endTreeId = sceneOldIdToNew.oldToNewTreeIDMap_[ele.second->endTreeId];
    }
    return true;
}
//底阀id 监测,不需要监控时 return true;关闭掉
bool TreeSupportRedoUndoHelper::visiteConfigRedoUndo()
{
    return true;
    std::vector<std::pair<int ,float> > operatorRecordPre;
    std::vector<std::pair<int ,float> > operatorRecordAfter;
    for(auto& ele:operatorRecord)
    {
        int configIdPreTemp = ele.PreAfterDataVecRecord[0].preData.baseConfigId;
        const TreeSupportConfigG& configPreTemp = TreeSupportConfigHelper::getChildConfig( configIdPreTemp );
       // operatorRecordPre[configIdPreTemp] = configPreTemp.configOld.supportParaBase.height;
        operatorRecordPre.emplace_back(configIdPreTemp, configPreTemp.configOld.supportParaBase.height);
        int configIdTemp = ele.PreAfterDataVecRecord[0].afterData.baseConfigId;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig( configIdTemp );
        //operatorRecordAfter[configIdTemp] = configTemp.configOld.supportParaBase.height;
        operatorRecordAfter.emplace_back(configIdTemp, configTemp.configOld.supportParaBase.height);

    }
    std::vector<std::pair<int ,float> > operatorBufferRecordPre;
    std::vector<std::pair<int ,float> > operatorBufferRecordAfter;
    for(auto& ele:operatorBufferRecord)
    {
        int configIdPreTemp = ele.PreAfterDataVecRecord[0].preData.baseConfigId;
        const TreeSupportConfigG& configPreTemp = TreeSupportConfigHelper::getChildConfig( configIdPreTemp );
        //operatorBufferRecordPre[configIdPreTemp] = configPreTemp.configOld.supportParaBase.height;
        operatorBufferRecordPre.emplace_back(configIdPreTemp, configPreTemp.configOld.supportParaBase.height);

        int configIdTemp = ele.PreAfterDataVecRecord[0].afterData.baseConfigId;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig( configIdTemp );
        //operatorBufferRecordAfter[configIdTemp] = configTemp.configOld.supportParaBase.height;
        operatorBufferRecordAfter.emplace_back(configIdTemp, configTemp.configOld.supportParaBase.height);

    }
    std::vector<std::pair<int ,float> > redoRecordPre;
   std::vector<std::pair<int ,float> >redoRecordAfter;
    for(auto& ele:redoRecord)
    {
        int configIdPreTemp = ele.PreAfterDataVecRecord[0].preData.baseConfigId;
        const TreeSupportConfigG& configPreTemp = TreeSupportConfigHelper::getChildConfig( configIdPreTemp );
       // redoRecordPre[configIdPreTemp] = configPreTemp.configOld.supportParaBase.height;
        redoRecordPre.emplace_back(configIdPreTemp, configPreTemp.configOld.supportParaBase.height);

        int configIdTemp = ele.PreAfterDataVecRecord[0].afterData.baseConfigId;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig( configIdTemp );
       // redoRecordAfter[configIdTemp] = configTemp.configOld.supportParaBase.height;
        redoRecordAfter.emplace_back(configIdTemp, configTemp.configOld.supportParaBase.height);

    }
   std::vector<std::pair<int ,float> > operatorHistoryRecordPre;
    std::vector<std::pair<int ,float> > operatorHistoryRecordAfter;
    for(auto& ele:operatorHistoryRecord)
    {
        int configIdPreTemp = ele.PreAfterDataVecRecord[0].preData.baseConfigId;
        const TreeSupportConfigG& configPreTemp = TreeSupportConfigHelper::getChildConfig( configIdPreTemp );
       // operatorHistoryRecordPre[configIdPreTemp] = configPreTemp.configOld.supportParaBase.height;
        operatorHistoryRecordPre.emplace_back(configIdPreTemp, configPreTemp.configOld.supportParaBase.height);

        int configIdTemp = ele.PreAfterDataVecRecord[0].afterData.baseConfigId;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig( configIdTemp );
       // operatorHistoryRecordAfter[configIdTemp] = configTemp.configOld.supportParaBase.height;
        operatorHistoryRecordAfter.emplace_back(configIdTemp, configTemp.configOld.supportParaBase.height);

    }
    std::vector<std::pair<int ,float> > redoHistoryRecordPre;
    std::vector<std::pair<int ,float> > redoHistoryRecordAfter;
    for(auto& ele:redoHistoryRecord)
    {
        int configIdPreTemp = ele.PreAfterDataVecRecord[0].preData.baseConfigId;
        const TreeSupportConfigG& configPreTemp = TreeSupportConfigHelper::getChildConfig( configIdPreTemp );
        //redoHistoryRecordPre[configIdPreTemp] = configPreTemp.configOld.supportParaBase.height;
        redoHistoryRecordPre.emplace_back(configIdPreTemp, configPreTemp.configOld.supportParaBase.height);

        int configIdTemp = ele.PreAfterDataVecRecord[0].afterData.baseConfigId;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig( configIdTemp );
        //redoHistoryRecordAfter[configIdTemp] = configTemp.configOld.supportParaBase.height;
        redoHistoryRecordAfter.emplace_back(configIdTemp, configTemp.configOld.supportParaBase.height);

    }
    int configPre = *m_baseConfigIdPrePtr;
    int configCur = *m_baseConfigIdPtr;
    return true;
}
