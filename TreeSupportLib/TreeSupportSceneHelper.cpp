

#include "TreeSupportSceneHelper.h"
#include "nlohmann/json.hpp"
#include "Mesh/IO/IO.h"
#include "TreeSupportConfigHelper.h"
#include "SupportBase.h"
#include "Utils/CustomUtils.h"


using namespace nlohmann;
using namespace AnycubicSupport;
//需要设置如果新增字段兼容老的json,那么读取不到的字段初始值是多少，如何兼容这个？？？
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
                                                minSupportUpLinkUpWidth,
                                                mergePosDropDis,
                                                lowestFaceAnchorDistance,
                                                isCanTreeAdpative,
                                                lowestBorderReiforceDis
                                                );
namespace AnycubicSupport{

NLOHMANN_JSON_SERIALIZE_ENUM( AnycubicSupport::TreeAttribute, {
                                                              {NORMALTREE, 0},
                                                              {RETROGRADE, 1},
                                                              {INIT_TREE_ATRR, 2},
                                                              {RETROGRADE_HALF_UPLINK, 3},
                                                              {RETROGRADE_LINE, 4},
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
                                                treeChildAttr,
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
                                                upEmbedDistanceInPart,
                                                isHalfTree
                                                );
                                                //tipThickNess

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(CrossBar,
                                                id,
                                                startTreeId,
                                                endTreeId,
                                                startPoint,
                                                endPoint,
                                                configId
                                                );

NLOHMANN_JSON_SERIALIZE_ENUM( SupportTipAttr, {
                                              {DEGREE_FACE_POINT, -6},
                                              {DUNPAI_FACE_POINT, -5},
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
                                              {SUPPORTFACE_BOUNDARY_VERT, 10},
                                              {LOWESTFACE_BOUNDARY_VERT, 11},
                                              {SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT, 12},
                                              {HOLLOW_REMAIN_SUPPORT_TIP, 13},
                                              {FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP, 14},
                                              {LOWEST_FACE_BOUNDARY_REINFORCE_TIP, 15},
                                              {LOWEST_FACE_LOWESTVERT_CHILD_ATTR, 16},
                                              });//是否需要考虑兼容已经发布的版本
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
                                                supportParaBase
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
                                                config,
                                                baseConfig,
                                                projectPoints,
                                                invert_matrix,
                                                modelConfigfId,
                                                holeProjectPoints
                                                );

}



//NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(AnycubicSupport::TreeGroup,treeMap,crossBarMap,supportTipMap);




std::string TreeSupportSceneHelper::generateJson(AnycubicSupport::TreeGroup& treeDataOut)
{

    json taskJson;
        //Tree test1 = treeDataOut.treeMap.begin()->second;

    taskJson["TreeGroup"] = treeDataOut;
    std::string jsonStr = taskJson.dump();
    // int sizejson = jsonStr.length();
    // std::cout << " generate json size ==" <<sizejson;
#ifdef NEED_LOG
    //std::ofstream file("D:\\zyl\\modelData\\supportModelData\\outputData\\generateJson.json");
    //file << taskJson << std::endl;
#endif
    return jsonStr;


}
//TreeGroup  能否用结构体初始化的方法去赋值初始值.兼容 treeChildAttr 的新增变量
bool TreeSupportSceneHelper::parseJson(std::string jsonStr, AnycubicSupport::TreeGroup& treeDataOut)
{
/*
    std::cout<<"jsonStr=="<<jsonStr<<std::endl;
    std::ofstream file("D:\\zyl\\modelData\\supportModelData\\outputData\\generateJsonIn.json");
    file << jsonStr << std::endl;
    file.close();
*/
    json taskJson;
    std::istringstream iss(jsonStr);
    iss >> taskJson;
    treeDataOut = taskJson["TreeGroup"];

    auto itr = taskJson["TreeGroup"]["config"]["configsContainer"]["configVec"];
    bool resLowestFaceAnchorDistance = true;
    for(auto& ele:itr.items())
    {
        /*
        ele.key();
        ele.value();
        //566 : [61876,{"attr":1,"attrChild":1,"faceIndex":1022,"normnal":[0.2288401871919632,0.6351250410079956,-0.7377318739891052],"point":[14.81404972076416,0.08868999779224396,5.009149551391602],"tipId":61876}]
        std::cout << ele.key() << " : " << ele.value() << "\n"; //ele.key() 566 是json库自己带入的key值。
        std::ofstream file("D:\\zyl\\modelData\\supportModelData\\outputData\\generateJsonKeyValueIn.json");
        file << ele.value() << std::endl;
        file.close();
        */
        resLowestFaceAnchorDistance = ele.value()["configNew"].contains("lowestFaceAnchorDistance");
        break;
    }
    if(!resLowestFaceAnchorDistance)
    {
        for(auto& ele: treeDataOut.config.configsContainer.configVec)
        {
            ele.configNew.lowestFaceAnchorDistance = ele.configOld.supportParaBar.anchorDistance; //兼容新增字段 lowestFaceAnchorDistance，场景文件中没有这个字段的，导入后初始值设置为 悬垂区域的锚点间距
        }
    }
    bool isCanTreeAdpativeHas = true;
    for(auto& ele:itr.items())
    {
        isCanTreeAdpativeHas = ele.value()["configNew"].contains("isCanTreeAdpative"); //false 就是没有这个字段
        break;
    }
    if(!isCanTreeAdpativeHas)
    {
        for(auto& ele: treeDataOut.config.configsContainer.configVec)
        {
            ele.configNew.isCanTreeAdpative = true; //兼容新增字段 isCanTreeAdpative,没有这个字段，这默认值为 允许自适应
        }
    }
    bool isHasLowestBorderReiforceDis = true;
    for(auto& ele:itr.items())
    {
        isHasLowestBorderReiforceDis = ele.value()["configNew"].contains("lowestBorderReiforceDis"); //false 就是没有这个字段
        break;
    }
    if(!isHasLowestBorderReiforceDis)
    {
        for(auto& ele: treeDataOut.config.configsContainer.configVec)
        {
            ele.configNew.lowestBorderReiforceDis = 10.f; //兼容新增字段 lowestBorderReiforceDis, 设置很大的值则相当于取消了边缘加强功能
        }
    }

/* //将来做字段兼容时，用下面的代码规则进行字段检测是否是新增字段，是新增字段则对 treeDataOut 中的相应变量设置初值
    bool res2 = taskJson.contains("TreeGroup"); //true
    bool res0 = taskJson.contains("modelConfigfId"); //false
    bool res1 = taskJson.contains("config");//false
    bool res4 = taskJson["TreeGroup"].contains("modelConfigfId");//true
    bool res5 = taskJson["TreeGroup"].contains("config");//true
    bool res6 = taskJson["TreeGroup"].contains("supportTipMap");
    auto itr = taskJson["TreeGroup"]["supportTipMap"];
    for(auto& ele:itr.items())
    {
        ele.key();
        ele.value();
        //566 : [61876,{"attr":1,"attrChild":1,"faceIndex":1022,"normnal":[0.2288401871919632,0.6351250410079956,-0.7377318739891052],"point":[14.81404972076416,0.08868999779224396,5.009149551391602],"tipId":61876}]
        std::cout << ele.key() << " : " << ele.value() << "\n"; //ele.key() 566 是json库自己带入的key值。
        //bool res9 = ele.value().contains("SupportTipImp");
        ///bool res7 = ele.value()["SupportTipImp"].contains("faceIndex");
        bool res10 = ele.value().back().contains("faceIndex"); //true , ele.value().back() 得到自己的数据结构中的map 中的value，front位置是map 中key，
        //bool res8 = ele.value()["SupportTipImp"].contains("faceIndex2"); //错误
        //res9 = res9;
        res10 = res10;
    }
*/
/*
    bool isContainModelConfigfId = taskJson.contains("modelConfigfId"); //true
    if(!isContainModelConfigfId)
    {
        if(treeDataOut.treeMap.size()>0)
            treeDataOut.modelConfigfId = treeDataOut.treeMap.begin()->second.configId;
        else if(treeDataOut.config.idToConfigMap.size() >0)
        {
            treeDataOut.modelConfigfId = treeDataOut.config.idToConfigMap.begin()->first;
        }
        else
        {
            treeDataOut.modelConfigfId = -1;//无效值
            return false;
        }
    }
*/
    return true;


}

void TreeSupportSceneHelper::generateJson4(AnycubicSupport::TreeGroup& treeDataOut)
{

    json taskJson;
        //Tree test1 = treeDataOut.treeMap.begin()->second;

    taskJson["TypeTest1"] = treeDataOut;
    std::string jsonStr = taskJson.dump();

    int sizejson = jsonStr.length();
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

bool TreeSupportSceneHelper::getSupportScene(AnycubicSupport::TreeGroup& treeDataOut)
{

    end_timer("getSupportSceneWithUndoRedo getSupportScene 0:");
    AnycubicSupport::SupportConfigGroup config;
    getTreeGroupsOld(treeDataOut,config);
    //treeDataOut.config = config;//修改成只导出该支撑对象依赖的config，没用到的不导出

    std::vector<TreeMy*> treeVec;
    end_timer("getSupportSceneWithUndoRedo getSupportScene 1:");

    for(auto& tree:(*m_idToTreeMapPtr))
    {
        if(tree.second==NULL)
            continue;
        treeVec.push_back(tree.second);
    }

    // base by bhx
    treeDataOut.baseConfig = -1;
    //assert(*m_baseConfig != -1);
    if(*m_baseConfig != -1){
        auto baseConfig = TreeSupportConfigHelper::getChildConfig(*m_baseConfig);
        if(baseConfig.configOld.supportParaBase.enabled ){
            treeDataOut.baseConfig = *m_baseConfig;
            ACSlicer::SupportBase supportBase(baseConfig.configOld.supportParaBase);
            vector<QVector3D> bottomPoints;
            for(auto& tree:treeVec)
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

            if(baseConfig.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
                if(m_modelPrjPts == nullptr || (*m_modelPrjPts).empty())
                    return false;
            }
            supportBase.setModelProjectPoint(*m_modelPrjPts);
            supportBase.setHoleProjectPoint(*m_holePrjPts);
           // supportBase.generateSupportBase(bottomPoints,baseTriGeo);
          //  baseTriGeoImf = baseTriGeo;

        }

    }
    return true;
}


bool TreeSupportSceneHelper::getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut,EntityListImf& supportTriOutImf,AnycubicSupport::TreeGroup& treeDataOut,bool isNeedDrawTri)
{

    end_timer("getSupportSceneWithUndoRedo getSupportScene 0:");
    AnycubicSupport::SupportConfigGroup config;
    getTreeGroupsOld(treeDataOut,config);
    //treeDataOut.config = config;//修改成只导出该支撑对象依赖的config，没用到的不导出
    TreeEntityList& treeEntityList = supportTriOut.treeEntityList;
    CrossBarEntityList& crossBarEntityList = supportTriOut.crossBarEntityList;
    GeomTriangles& baseTriGeo= supportTriOut.baseTriGeo;
    TreeEntityListImf& treeEntityListImf = supportTriOutImf.treeEntityList;
    CrossBarEntityListImf& crossBarEntityListImf = supportTriOutImf.crossBarEntityList;
    GeomTriangles& baseTriGeoImf= supportTriOutImf.baseTriGeo;
    std::vector<TreeMy*> treeVec;
    end_timer("getSupportSceneWithUndoRedo getSupportScene 1:");

    for(auto& tree:(*m_idToTreeMapPtr))
    {
        if(tree.second==NULL)
            continue;
        treeVec.push_back(tree.second);
    }
    DrawTreePara para;
    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        TreeEntityImf supportTreeTriImf;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;

        //if(tree->isReinForceSingleTree)
        //drawHelperPtr->calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,false,para);
        //drawHelperPtr->drawTree(tree,para,supportTreeTri,supportTreeTriImf,isNeedDrawTri);
        drawHelperPtr->calDrawtreeParaUpdate(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,false,para);
        drawHelperPtr->drawTreeUpdate(tree,para,supportTreeTri,supportTreeTriImf,isNeedDrawTri);
        treeEntityList.push_back(std::move(supportTreeTri));
        treeEntityListImf.push_back(std::move(supportTreeTriImf));

    }
    end_timer("getSupportSceneWithUndoRedo getSupportScene 2:");

    drawHelperPtr->drawConnectBranch((*m_idToCrossBarMapPtr), crossBarEntityList,crossBarEntityListImf);
    end_timer("getSupportSceneWithUndoRedo getSupportScene 3:");


    // base by bhx
    treeDataOut.baseConfig = -1;
    //assert(*m_baseConfig != -1);
    if(*m_baseConfig != -1){
        auto baseConfig = TreeSupportConfigHelper::getChildConfig(*m_baseConfig);
        if(baseConfig.configOld.supportParaBase.enabled ){
            treeDataOut.baseConfig = *m_baseConfig;
            ACSlicer::SupportBase supportBase(baseConfig.configOld.supportParaBase);
            vector<QVector3D> bottomPoints;
            for(auto& tree:treeVec)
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

            if(baseConfig.configOld.supportParaBase.type == TreeSupportConfig::PROJECT_AREA){
                if(m_modelPrjPts == nullptr || (*m_modelPrjPts).empty())
                    return false;
            }
            supportBase.setModelProjectPoint(*m_modelPrjPts);
            supportBase.setHoleProjectPoint(*m_holePrjPts);
            supportBase.generateSupportBase(bottomPoints,baseTriGeo);
            baseTriGeoImf = baseTriGeo;
            //drawHelperPtr->writeSupportBase(baseTriGeo,"D:\\testModels\\Log\\baseTrianglesEntity1.obj");

        }

    }
    //修改成只导出该支撑对象依赖的config，没用到的不导出
    std::unordered_set<int> configUseSet;
    configUseSet.insert(treeDataOut.modelConfigfId);
    configUseSet.insert(treeDataOut.baseConfig); //存在 -1 的可能性，没有底阀时为 -1
    for(auto& treeEle:treeDataOut.treeMap)
    {
        const TreeSupportConfigG& curConfig  = TreeSupportConfigHelper::getChildConfig(treeEle.second.configId);   //这个函数内部会执行异常检查，利用这个功能监测异常
        configUseSet.insert(treeEle.second.configId);
    }
    for(auto& crossEle:treeDataOut.crossBarMap)
    {
        const TreeSupportConfigG& curConfig  = TreeSupportConfigHelper::getChildConfig(crossEle.second.configId);
        configUseSet.insert(crossEle.second.configId);
    }
    AnycubicSupport::SupportConfigGroup configFilter;
    int indexTemp = 0;
    for(auto& configIdTemp:configUseSet)
    {
        if(configIdTemp !=-1)
        {
            indexTemp = config.idToConfigMap[configIdTemp];
            configFilter.configsContainer.configVec.push_back(config.configsContainer.configVec[indexTemp]);
            configFilter.idToConfigMap[configIdTemp] = configFilter.configsContainer.configVec.size()-1;
        }
    }
    treeDataOut.config = configFilter;

    end_timer("getSupportSceneWithUndoRedo getSupportScene 4:");

    // end
    /*
    //1000个config的导入导出测试debug模式下是 8秒完成，release模式大概就一秒完成
    TreeSupportConfigG configTempTest = treeDataOut.config.configsContainer.configVec[0];
    for(int i=0;i<10000;i++)
    {
        treeDataOut.config.configsContainer.configVec.push_back(configTempTest);
    }
    treeDataJsonOut = generateJson(treeDataOut);  //需要时再转换
    AnycubicSupport::TreeGroup treeDataIn;
    bool parseRes = parseJson(treeDataJsonOut,treeDataIn);
    if(!parseRes)
        return false;
    */
    end_timer("getSupportSceneWithUndoRedo getSupportScene 5:");

    return true;
}

bool TreeSupportSceneHelper::getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut)
{
    AnycubicSupport::TreeGroup treeDataOut;
    EntityListImf supportTriOutImf;
    return getSupportScene(treeDataJsonOut,supportTriOut,supportTriOutImf, treeDataOut);
}
bool TreeSupportSceneHelper::getSupportScene(std::string& treeDataJsonOut,EntityListImf& supportTriOutImf)
{
    AnycubicSupport::TreeGroup treeDataOut;
    EntityList supportTriOut;
    return getSupportScene(treeDataJsonOut,supportTriOut,supportTriOutImf, treeDataOut);
}

bool TreeSupportSceneHelper::setSupportScene(AnycubicSupport::TreeGroup& treeDataIn)
{
    int newId = 0;
    for(const auto& treeIn:treeDataIn.treeMap)
    {
        TreeMy* treeMy = new TreeMy();
        newId = treeIn.first;
        (*m_idToTreeMapPtr)[newId] = treeMy;
    }
    /*
    for(const auto& supportTipIn:treeDataIn.supportTipMap) //单根过长支撑加强没做特殊考虑
    {
        newId = supportTipIn.first;
        SupportTip SupportTipTemp;
        SupportTipTemp.attr = supportTipIn.second.attr;
        SupportTipTemp.attrChild = supportTipIn.second.attrChild;//???m_triIndexToFaceIDMapSPtr如果支撑对象此刻还没有设置模型进入，此map中为空，这种情况可以使用老的faceIndex值，等初始化 m_triIndexToFaceIDMapSPtr后再更换新值
        SupportTipTemp.faceId = supportTipIn.second.faceIndex;
        SupportTipTemp.tipId = newId;
        SupportTipTemp.point = {supportTipIn.second.point[0],supportTipIn.second.point[1],supportTipIn.second.point[2]};
        SupportTipTemp.normnal = {supportTipIn.second.normnal[0],supportTipIn.second.normnal[1],supportTipIn.second.normnal[2]};
        (*m_idToSupportTipMapPtr)[SupportTipTemp.tipId] = std::move(SupportTipTemp);
    }
    */

    for(const auto& crossIn:treeDataIn.crossBarMap) //crossbar
    {
        CrossBarMy* crossBarMy = new CrossBarMy();
        newId = crossIn.first;
        (*m_idToCrossBarMapPtr)[newId] = crossBarMy;
        crossBarMy->id = newId;
        //crossBarMy->configId = TreeSupportConfigHelper::getCurConfigId();
        crossBarMy->configId = crossIn.second.configId;
        crossBarMy->endPoint = {crossIn.second.endPoint[0],crossIn.second.endPoint[1],crossIn.second.endPoint[2]};
        crossBarMy->endTreeId = crossIn.second.endTreeId;
        crossBarMy->startPoint = {crossIn.second.startPoint[0],crossIn.second.startPoint[1],crossIn.second.startPoint[2]};
        crossBarMy->startTreeId = crossIn.second.startTreeId;

    }

    for(const auto& treeIn:treeDataIn.treeMap)
    {
        int treeIdMy = treeIn.first;
        TreeMy* treeMy = (*m_idToTreeMapPtr)[treeIdMy];
        treeMy->treeId = treeIdMy;
        //treeMy->configId = TreeSupportConfigHelper::getCurConfigId(); //使用当前用户的配置，所以一定要执行这个函数前库中已经传入了配置
        treeMy->configId = treeIn.second.configId;

        treeMy->treeAttr = treeIn.second.treeAttribute;
        treeMy->treeChildAttr = treeIn.second.treeChildAttr;


        treeMy->isGroundTree = treeIn.second.isGroundTree;
        treeMy->isValid = treeIn.second.isValid;
        treeMy->isAdaptivePara = treeIn.second.isAdaptivePara;
        treeMy->wholeScale = treeIn.second.wholeScale;
        treeMy->retrogradeScale = treeIn.second.retrogradeScale;
        treeMy->upLinkScale = treeIn.second.upLinkScale;
        treeMy->isHasStick = treeIn.second.isHasStick;
        treeMy->isMergeFrom = treeIn.second.isMergeFrom;
        treeMy->isMergeTo = treeIn.second.isMergeTo;
        if(treeIn.second.isMergeFrom && !treeIn.second.isMergeTo)
            treeMy->mergeToTreeId = treeIn.second.mergeToTreeId;
        else
            treeMy->mergeToTreeId = -1;
        treeMy->isSmallPillar = treeIn.second.isSmallPillar;
        treeMy->isReinForceSingleTree = treeIn.second.isReinForceSingleTree;
        treeMy->lowestCrossBarH = treeIn.second.lowestCrossBarH;
        treeMy->heighestCrossBarH = treeIn.second.heighestCrossBarH;
        for(auto& connectTreeIdOld:treeIn.second.connectTreeSet)
        {
            treeMy->connectTreeSet.insert(connectTreeIdOld);
        }
        //treeMy->supportTip = supportTipMapTemp[oldToNewTreeIDMap[treeIn.second.supportTipId]]; //此处为何是空？？？？
        if(!treeMy->isReinForceSingleTree)
             treeMy->supportTip = (*m_idToSupportTipMapPtr)[treeIn.second.supportTipId]; //此处为何是空？？？？
        else
        {
            //加强支撑的锚点信息是否可以去除不要？？
        }
        treeMy->upEmbedDistanceInPart = treeIn.second.upEmbedDistanceInPart;
        treeMy->isHalfTree = treeIn.second.isHalfTree;
        //treeMy->tipThickNess = treeIn.second.tipThickNess;

        for(auto& nodeEle: treeIn.second.nodeMap)
        {
            NodeMy* nodeMy = new NodeMy();

            newId = nodeEle.first;
            (*m_idToNodeMapPtr)[newId] = nodeMy;
            nodeMy->point = {nodeEle.second.point[0],nodeEle.second.point[1],nodeEle.second.point[2]};
            nodeMy->attr = nodeEle.second.attribute;
            nodeMy->nodeId = newId;
            nodeMy->treeId = treeIdMy;
            nodeMy->isValid = true;

        }
        for(auto& connEle: treeIn.second.connects)
        {
            int parentNodeId = connEle.parentNodeId1;
            int childNodeId = connEle.childNodeId2;
            NodeMy* nodeParent = (*m_idToNodeMapPtr)[parentNodeId];
            NodeMy* nodeChild = (*m_idToNodeMapPtr)[childNodeId];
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
    *m_modelConfigIdPtr = treeDataIn.modelConfigfId;

    if(treeDataIn.baseConfig != -1){
        *m_baseConfig = treeDataIn.baseConfig;
    }

    for(auto pt:treeDataIn.projectPoints){
        m_modelPrjPts->push_back(QVector3D(pt[0], pt[1], pt[2]));
    }
    for(auto pt:treeDataIn.holeProjectPoints){
        m_holePrjPts->push_back(QVector3D(pt[0], pt[1], pt[2]));
    }

    *m_invertMat = treeDataIn.invert_matrix;
    ////////test
#ifdef NEED_MODELOUT
    std::vector<QVector3D> treeLinePoint;

    TreeEntityList treeEntityList;
    int cnt =0;
    for(auto& treeEle:(*m_idToTreeMapPtr))
    {
        if(treeEle.second==NULL)
            continue;
        TreeEntity supportTreeTri;
        DrawTreePara para;
        drawHelperPtr->calDrawtreePara(treeEle.second,treeEle.second->configId,false,1.f,false,para);

        drawHelperPtr->drawTree(treeEle.second,para,supportTreeTri);
        drawHelperPtr->drawTreeLine(treeEle.second, treeLinePoint);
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
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\";
            pathTemp += QString::number(cntCone);
            pathTemp += "_SceneRecover.stl";
            //util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
        }

    }
    util::saveToBinaryStl(originModel,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_setSupportScene.stl");
    MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint_setSupportScene.obj");
#endif
    return true;
}


bool TreeSupportSceneHelper::setSupportScene(bool isNeedIdMap,AnycubicSupport::TreeGroup& treeDataIn,SceneOldIdToNew& sceneOldIdToNew)
{
    std::map<int,SupportTip>   supportTipMapTemp; //需要导入数据到其中？？？ std::map<int,SupportTipImp>   supportTipMap; 从此种转换
    std::map<int,int>& oldToNewConfigIDMap = sceneOldIdToNew.oldToNewConfigIDMap_;
    TreeSupportConfigHelper::initConfigGroup(isNeedIdMap,treeDataIn.config,oldToNewConfigIDMap);//改成使用场景文件中的配置，而不是客户端当前的配置，所以配置也需要序列化
    std::map<int,int>& oldToNewCrossBarIDMap = sceneOldIdToNew.oldToNewCrossBarIDMap_;
    std::map<int,int>& oldToNewNodeIDMap = sceneOldIdToNew.oldToNewNodeIDMap_;
    std::map<int,int>& oldToNewTreeIDMap = sceneOldIdToNew.oldToNewTreeIDMap_;
    std::map<int,int>& oldToNewSupportTipIDMap = sceneOldIdToNew.oldToNewSupportTipIDMap_;

    int newId = 0;
    for(const auto& treeIn:treeDataIn.treeMap)
    {
        TreeMy* treeMy = new TreeMy();
        if(isNeedIdMap)
            newId = TreeSupportConfigHelper::getNodeAndTreeID();
        else
            newId = treeIn.first;
        (*m_idToTreeMapPtr)[newId] = treeMy;
        oldToNewTreeIDMap[treeIn.first] = newId;
    }
    end_timer("setSupportScene 1 ");
    for(const auto& supportTipIn:treeDataIn.supportTipMap) //单根过长支撑加强没做特殊考虑
    {
        if(isNeedIdMap)
            newId = TreeSupportConfigHelper::getTipID();
        else
            newId = supportTipIn.first;
        oldToNewSupportTipIDMap[supportTipIn.second.tipId] = newId;
        SupportTip SupportTipTemp;
        SupportTipTemp.attr = supportTipIn.second.attr;
        SupportTipTemp.attrChild = supportTipIn.second.attrChild;//???m_triIndexToFaceIDMapSPtr如果支撑对象此刻还没有设置模型进入，此map中为空，这种情况可以使用老的faceIndex值，等初始化 m_triIndexToFaceIDMapSPtr后再更换新值
        if((*m_triIndexToFaceIDMapSPtr).size()>0 && (*m_triIndexToFaceIDMapSPtr)[MAIN_MESH].size()>0) //支撑对象完成了setmode初始化过程，需要faceIndex 映射到 faceid
        {
            SupportTipTemp.faceId = (*m_triIndexToFaceIDMapSPtr)[MAIN_MESH][supportTipIn.second.faceIndex]; //??根据顶点去做射线求交找出面片id
        }
        else//支撑对象没有做setmode初始化过程，不需要faceIndex 映射到 faceid，比如刚导入场景数据得到支撑数据，或者刚完成模型连同支撑的拷贝，等到进入手动支撑时再 将 faceIndex 映射到 faceid
        {
            SupportTipTemp.faceId = supportTipIn.second.faceIndex;
        }
        SupportTipTemp.faceIndex = supportTipIn.second.faceIndex;
        SupportTipTemp.tipId = newId;
        SupportTipTemp.point = {supportTipIn.second.point[0],supportTipIn.second.point[1],supportTipIn.second.point[2]};
        SupportTipTemp.normnal = {supportTipIn.second.normnal[0],supportTipIn.second.normnal[1],supportTipIn.second.normnal[2]};
        (*m_idToSupportTipMapPtr)[SupportTipTemp.tipId] = std::move(SupportTipTemp);
    }
    end_timer("setSupportScene 2 ");

    for(const auto& crossIn:treeDataIn.crossBarMap) //crossbar
    {
        CrossBarMy* crossBarMy = new CrossBarMy();
        if(isNeedIdMap)
            newId = TreeSupportConfigHelper::getNodeAndTreeID();
        else
            newId = crossIn.first;
        (*m_idToCrossBarMapPtr)[newId] = crossBarMy;
        oldToNewCrossBarIDMap[crossIn.first] = newId;
        crossBarMy->id = newId;
        //crossBarMy->configId = TreeSupportConfigHelper::getCurConfigId();
        crossBarMy->configId = oldToNewConfigIDMap[crossIn.second.configId];
        crossBarMy->endPoint = {crossIn.second.endPoint[0],crossIn.second.endPoint[1],crossIn.second.endPoint[2]};
        crossBarMy->endTreeId = oldToNewTreeIDMap[crossIn.second.endTreeId];
        crossBarMy->startPoint = {crossIn.second.startPoint[0],crossIn.second.startPoint[1],crossIn.second.startPoint[2]};
        crossBarMy->startTreeId = oldToNewTreeIDMap[crossIn.second.startTreeId];

    }
    end_timer("setSupportScene 3 ");

    for(const auto& treeIn:treeDataIn.treeMap)
    {
        int treeIdMy = oldToNewTreeIDMap[treeIn.first];
        TreeMy* treeMy = (*m_idToTreeMapPtr)[treeIdMy];
        treeMy->treeId = treeIdMy;
        //treeMy->configId = TreeSupportConfigHelper::getCurConfigId(); //使用当前用户的配置，所以一定要执行这个函数前库中已经传入了配置
        treeMy->configId = oldToNewConfigIDMap[treeIn.second.configId];

        treeMy->treeAttr = treeIn.second.treeAttribute;
        treeMy->treeChildAttr = treeIn.second.treeChildAttr;

        treeMy->isGroundTree = treeIn.second.isGroundTree;
        treeMy->isValid = treeIn.second.isValid;
        treeMy->isAdaptivePara = treeIn.second.isAdaptivePara;
        treeMy->wholeScale = treeIn.second.wholeScale;
        treeMy->retrogradeScale = treeIn.second.retrogradeScale;
        treeMy->upLinkScale = treeIn.second.upLinkScale;
        treeMy->isHasStick = treeIn.second.isHasStick;
        treeMy->isMergeFrom = treeIn.second.isMergeFrom;
        treeMy->isMergeTo = treeIn.second.isMergeTo;
        if(treeIn.second.isMergeFrom && !treeIn.second.isMergeTo)
            treeMy->mergeToTreeId = oldToNewTreeIDMap[treeIn.second.mergeToTreeId];
        else
            treeMy->mergeToTreeId = -1;
        treeMy->isSmallPillar = treeIn.second.isSmallPillar;
        treeMy->isReinForceSingleTree = treeIn.second.isReinForceSingleTree;
        treeMy->lowestCrossBarH = treeIn.second.lowestCrossBarH;
        treeMy->heighestCrossBarH = treeIn.second.heighestCrossBarH;
        for(auto& connectTreeIdOld:treeIn.second.connectTreeSet) //由于存在异常，导致可能connectTreeSet中的treeid并不在 oldToNewTreeIDMap 中？？？？
        {
            treeMy->connectTreeSet.insert(oldToNewTreeIDMap[connectTreeIdOld]);
        }
        //treeMy->supportTip = supportTipMapTemp[oldToNewTreeIDMap[treeIn.second.supportTipId]]; //此处为何是空？？？？
        //if(!treeMy->isReinForceSingleTree)
            treeMy->supportTip = (*m_idToSupportTipMapPtr)[oldToNewSupportTipIDMap[treeIn.second.supportTipId]]; //此处为何是空？？？？
        //else //单根支撑加强
        {

        }
        treeMy->upEmbedDistanceInPart = treeIn.second.upEmbedDistanceInPart;
        treeMy->isHalfTree = treeIn.second.isHalfTree;
        //treeMy->tipThickNess = treeIn.second.tipThickNess;


        for(auto& nodeEle: treeIn.second.nodeMap)
        {
            NodeMy* nodeMy = new NodeMy();
            if(isNeedIdMap)
                newId = TreeSupportConfigHelper::getNodeAndTreeID();
            else
                newId = nodeEle.first;
            (*m_idToNodeMapPtr)[newId] = nodeMy;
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
            NodeMy* nodeParent = (*m_idToNodeMapPtr)[parentNodeId];
            NodeMy* nodeChild = (*m_idToNodeMapPtr)[childNodeId];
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
    if(treeDataIn.modelConfigfId != -1){
        *m_modelConfigIdPtr = oldToNewConfigIDMap[treeDataIn.modelConfigfId];
    }
    end_timer("setSupportScene 4 ");

    if(treeDataIn.baseConfig != -1){
        *m_baseConfig = oldToNewConfigIDMap[treeDataIn.baseConfig];
    }

    for(auto pt:treeDataIn.projectPoints){
        m_modelPrjPts->push_back(QVector3D(pt[0], pt[1], pt[2]));
    }
    for(auto pt:treeDataIn.holeProjectPoints){
        m_holePrjPts->push_back(QVector3D(pt[0], pt[1], pt[2]));
    }
    end_timer("setSupportScene 5 ");

    *m_invertMat = treeDataIn.invert_matrix;
    ////////test
#ifdef NEED_MODELOUT
    std::vector<QVector3D> treeLinePoint;

    TreeEntityList treeEntityList;
    int cnt =0;
    for(auto& treeEle:(*m_idToTreeMapPtr))
    {
        if(treeEle.second==NULL)
            continue;
        TreeEntity supportTreeTri;
        DrawTreePara para;
        drawHelperPtr->calDrawtreePara(treeEle.second,treeEle.second->configId,false,1.f,false,para);

        drawHelperPtr->drawTree(treeEle.second,para,supportTreeTri);
        drawHelperPtr->drawTreeLine(treeEle.second, treeLinePoint);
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
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\";
            pathTemp += QString::number(cntCone);
            pathTemp += "_SceneRecover.stl";
            //util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
        }

    }
    util::saveToBinaryStl(originModel,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_setSupportScene.stl");
    MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint_setSupportScene.obj");
#endif
     return true;
}

bool TreeSupportSceneHelper::setSupportScene(bool isNeedIdMap,std::string& treeDataJsonIn,SceneOldIdToNew& sceneOldIdToNew)
{

    start_timer();
    AnycubicSupport::TreeGroup treeDataIn;
    bool parseRes = parseJson(treeDataJsonIn,treeDataIn);
    if(!parseRes) return false;
    end_timer("setSupportScene 0 ");
    return setSupportScene( isNeedIdMap, treeDataIn, sceneOldIdToNew);
}
bool  TreeSupportSceneHelper::getTreeGroupsOld(AnycubicSupport::TreeGroup& treeDataOut,AnycubicSupport::SupportConfigGroup& config)
{
    MyMesh& mesh = (*m_meshMapPtr)[MAIN_MESH];
    std::map<int,SupportTipImp>   supportTipMapTemp; //id to supportTip

    config = TreeSupportConfigHelper::m_configGroup;
    for(auto& crossMyEle:(*m_idToCrossBarMapPtr)) //crossbar
    {
        if(crossMyEle.second==NULL)
            continue;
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
    for(auto& treeMyEle:(*m_idToTreeMapPtr))
    {
        if(treeMyEle.second==NULL)
            continue;
        Tree treeTemp;
        treeTemp.id = treeMyEle.first;
        treeTemp.configId = treeMyEle.second->configId;
        treeTemp.treeAttribute = treeMyEle.second->treeAttr;
        treeTemp.treeChildAttr = treeMyEle.second->treeChildAttr;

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
        treeTemp.isHalfTree = treeMyEle.second->isHalfTree;
        //treeTemp.tipThickNess = treeMyEle.second->tipThickNess;


        treeTemp.supportTipId = treeMyEle.second->supportTip.tipId; //单根加强支撑的tipid 照常赋值，但恢复场景时，不能使用tipid去索引supportTip 数据，暂时没有做到这种单根加强支撑的tip和正常的tip的数据统一
        if(!treeMyEle.second->isReinForceSingleTree) //单根过长支撑的锚点不是真的锚点
        {
            SupportTipImp supportTipTemp;
            supportTipTemp.attr = treeMyEle.second->supportTip.attr;
            supportTipTemp.attrChild = treeMyEle.second->supportTip.attrChild;
            supportTipTemp.tipId = treeMyEle.second->supportTip.tipId;
            if((*m_faceIDToTriIndexMapSPtr).size()>0 && (*m_faceIDToTriIndexMapSPtr)[MAIN_MESH].size()>0)
            {
               // supportTipTemp.faceIndex = (*m_faceIDToTriIndexMapSPtr)[MAIN_MESH][treeMyEle.second->supportTip.faceId]; //faceId转化为三个顶点的坐标导出
                 supportTipTemp.faceIndex = treeMyEle.second->supportTip.faceIndex; //撤销后，treeMyEle.second->supportTip 中的faceid 可能是老的faceid ，与当前的m_faceIDToTriIndexMapSPtr并不构成映射关系，所以直接用 faceindex
            }
            else //存在刚导入场景数据得到支撑数据，但还没有对模型进行setmode，或者刚克隆一个模型连同支撑，但还没有对新复制的模型进行 setmode，此时进行场景备份，或者去做拷贝。这时 supportTip.faceId 就是 faceIndex 值
            {
                //supportTipTemp.faceIndex = treeMyEle.second->supportTip.faceId;
                supportTipTemp.faceIndex = treeMyEle.second->supportTip.faceIndex;

            }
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
    treeDataOut.modelConfigfId = *m_modelConfigIdPtr;
    // base by bhx
    for (auto pt : *m_modelPrjPts) {
        treeDataOut.projectPoints.push_back({pt.x(), pt.y(), pt.z()});
    }
    for (auto pt : *m_holePrjPts) {
        treeDataOut.holeProjectPoints.push_back({pt.x(), pt.y(), pt.z()});
    }
    treeDataOut.baseConfig = *m_baseConfig;
    treeDataOut.invert_matrix = *m_invertMat;
    // end
    return true;
}

bool TreeSupportSceneHelper::recoverScene(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config,EntityList& entityList)
{
    TreeEntityList& treeEntityList = entityList.treeEntityList;
    CrossBarEntityList& crossBarEntityList = entityList.crossBarEntityList;
    GeomTriangles& baseTriGeo= entityList.baseTriGeo;

    std::map<int,SupportTip> supportTipMapTemp;
    setTreeGroups(treeDataIn,config,supportTipMapTemp);
    std::vector<TreeMy*> treeVec;
    for(auto& tree:(*m_idToTreeMapPtr))
    {
        if(tree.second==NULL)
            continue;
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
        drawHelperPtr->calDrawtreePara(tree,tree->configId,tree->isAdaptivePara,tree->wholeScale,false,para);

        drawHelperPtr->drawTree(tree,para,supportTreeTri);
        treeEntityList.push_back(std::move(supportTreeTri));

    }

    //CrossBarEntityList crossBarEntityList;
    drawHelperPtr->drawConnectBranch((*m_idToCrossBarMapPtr), crossBarEntityList);


    return true;
}
bool  TreeSupportSceneHelper::setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config)
{
    std::map<int,SupportTip> supportTipMapTemp;
    return  setTreeGroups(treeDataIn,config,supportTipMapTemp);
}
bool  TreeSupportSceneHelper::setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config,std::map<int,SupportTip>& supportTipMapTemp)
{
    //std::map<int,SupportTip>   supportTipMapTemp;

    //clearTreeSupport();
    SceneOldIdToNew sceneOldIdToNew;
    std::map<int,int>& oldToNewConfigIDMap = sceneOldIdToNew.oldToNewConfigIDMap_;
    TreeSupportConfigHelper::initConfigGroup(true,config,oldToNewConfigIDMap);

    std::map<int,int>& oldToNewCrossBarIDMap= sceneOldIdToNew.oldToNewCrossBarIDMap_;;
    std::map<int,int>& oldToNewNodeIDMap= sceneOldIdToNew.oldToNewNodeIDMap_;
    std::map<int,int>& oldToNewTreeIDMap= sceneOldIdToNew.oldToNewTreeIDMap_;
    std::map<int,int>& oldToNewSupportTipIDMap= sceneOldIdToNew.oldToNewSupportTipIDMap_;

    int newId = 0;
    for(const auto& treeIn:treeDataIn.treeMap)
    {
        TreeMy* treeMy = new TreeMy();
        newId = TreeSupportConfigHelper::getNodeAndTreeID();
        (*m_idToTreeMapPtr)[newId] = treeMy;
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
        (*m_idToCrossBarMapPtr)[newId] = crossBarMy;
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
        TreeMy* treeMy = (*m_idToTreeMapPtr)[treeIdMy];
        treeMy->treeId = treeIdMy;
        treeMy->configId = oldToNewConfigIDMap[treeIn.second.configId];
        treeMy->treeAttr = treeIn.second.treeAttribute;
        treeMy->treeChildAttr = treeIn.second.treeChildAttr;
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
            (*m_idToNodeMapPtr)[newId] = nodeMy;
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
            NodeMy* nodeParent = (*m_idToNodeMapPtr)[parentNodeId];
            NodeMy* nodeChild = (*m_idToNodeMapPtr)[childNodeId];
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
    for(auto& treeEle:(*m_idToTreeMapPtr))
    {
        if(treeEle.second==NULL)
            continue;
        DrawTreePara para;
        drawHelperPtr->calDrawtreePara(treeEle.second,treeEle.second->configId,false,1.f,false,para);

        drawHelperPtr->drawTree(treeEle.second,para,supportTreeTri);
        drawHelperPtr->drawTreeLine(treeEle.second, treeLinePoint);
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
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\";
            pathTemp += QString::number(cntCone);
            pathTemp += "_SceneRecover.stl";
            //util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
        }

    }
    util::saveToBinaryStl(originModel,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh_SceneRecover.stl");
    MeshCommonArg::writePoints( treeLinePoint,"D:\\zyl\\modelData\\supportModelData\\outputData\\treeLinePoint_SceneRecover.obj");
    return true;
}

