
#include "TreeSupportDrawHelper.h"
#include "TreeSupportConfigHelper.h"
#include "Mesh/IO/IO.h"
#include "qquaternion.h"

void TreeSupportDrawHelper::initTreeSupportDrawHelper(TreeSupportSearchTip* tipSearchHelplerTemp)
{
    tipSearchHelpler = tipSearchHelplerTemp;
}

//合并支撑会带来参数计算的紊乱，需要想清楚这块的逻辑
//原理上计算支撑显示参数不能影响到 tree中的数据，由使用位置根据实际情况来定夺。原理上需要按这种思路，但需要大量改动？？？
//最好这个函数拆分成两类，一类会动态生成自适应的一些参数值，比如 tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart， tree->retrogradeScale = retrogradeScale，
//还有一类是单纯只生成 绘制参数，不会去更新上述的两个值。会更新的则使用该函数后更新tree，不会生成这两个参数值的则直接拿这个绘制参数去绘制即可。
//tree->upEmbedDistanceInPart 如果有计算插入深度的数值，那么每次都会用原先计算出的值进行赋值，相当于没有改变tree中的数值。
//isSaveRetrogradeScale 这个变量需要注意使用，因为可能会改变 tree 中的数值
bool TreeSupportDrawHelper::calDrawtreePara(TreeMy* tree,int configId,bool isAdaptivePara,float scaleIn,bool isSaveRetrogradeScale,DrawTreePara& para)
{
     auto getThicknessValue = [&](SupportTip& supportTip)->float{

        if(tipSearchHelpler != nullptr && tipSearchHelpler->m_tipThicknessMap.size()>0)
        {
            auto itr = tipSearchHelpler->m_tipThicknessMap.find(supportTip.tipId);
            if(itr != tipSearchHelpler->m_tipThicknessMap.end())
            {
                return itr->second.second; //薄片厚度
            }
        }

        return tree->upEmbedDistanceInPart; //单根支撑做加强时，或者手动添加支撑时的预览模式下的计算插入深度， 会出现m_tipThicknessMap中不存在这个 supportTip，所以需要额外赋值,这时会使用构造函数中的默认值

        //tree->tipThickNess;  //单根支撑加强时，会使用TreeMy构造时的默认的值 0.2
    };



    if(!isAdaptivePara || scaleIn >1.0f)
        scaleIn = 1.0f;
    float scale = scaleIn;
    if(tree->isMergeFrom && !tree->isMergeTo)//怀疑这个引起了自由女神存在单根落模型的支撑uplink 在merge处理后突然变大？？？？
    {
        scale = tree->wholeScale*tree->retrogradeScale; //需要嫁接的树的比例值
        //scale = tree->wholeScale; //????????该如何初始化这个scale 值
        //scale = tree->upLinkScale;
    }
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    const TreeSupportConfigG& curConfig  = TreeSupportConfigHelper::getChildConfig(configId);
    para.port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    para.supportStickUpCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth /2 *scale;
    para.supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth /2 *scale;
    para.upEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.top.topWidth *scale; //上方嵌入体的顶部的宽度
    para.upEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.top.distanceInPart; //上方嵌入体的顶部的插入深度
    para.upLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length; //绘制中使用支撑点到uplink的底部点的距离即可
    para.downEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.topWidth *scale;
    para.downEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.distanceInPart;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    para.supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth /2 *scale;

    para.supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleR ;
    para.supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2 *scale; //此处数值衔接stick 的上方宽度，需要修改
    para.supportDownLinkUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth/2 *scale; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    para.supportDownLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    if(!tree->isGroundTree)
    {
        para.supportDownLinkLen = Math3DHelper::distance(tree->bottomPointVec[0]->point,tree->jointPointVec[0]->point);
    }
    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
    para.supportDownLinkDownCircleR  = curConfig.configNew.supportDownLinkDownWidth /2 *scale;
    para.supportDownLinkDownCircleRFromSet = para.supportDownLinkDownCircleR;
    para.trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 *scale;
    para.trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 *scale;
    para.treeDowmBaseCircleR = curConfig.configOld.supportParaBar.structure.connect.platform.radius/2;
    para.bottomBaseSlotAngle = curConfig.configOld.supportParaBar.structure.connect.platform.slotAngle;
    para.bottomBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height;
    para.bottomBaseUpR = para.treeDowmBaseCircleR + para.bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(para.bottomBaseSlotAngle));

    para.isUpLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.top.ballContact;
    para.isDownLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.bottom.ballContact;

    para.upEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.top.ballDiameter *scale;
    para.downEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.bottom.ballDiameter *scale;

    if(!curConfig.configNew.isCanTreeAdpative) //强行按照 curConfig 中的参数值进行设置，这个参数值是之前编辑样式时从支撑实际的数据中提取出的数据存入在config中，再在客户端上编辑后重新转回支撑库的。
    {
        //不允许使用自适应方式，那么就需要严格按照参数进行tree的显示参数
        para.port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
        para.supportStickUpCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth /2 ;
        para.supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth /2 ;
        para.upEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.top.topWidth ; //上方嵌入体的顶部的宽度
        para.upEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.top.distanceInPart; //上方嵌入体的顶部的插入深度
        para.upLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length; //绘制中使用支撑点到uplink的底部点的距离即可
        para.downEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.topWidth ;
        para.downEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.distanceInPart;

        //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
        para.supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth /2 ;

        para.supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleR ;
        para.supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2 ; //此处数值衔接stick 的上方宽度，需要修改
        para.supportDownLinkUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth/2 ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
        para.supportDownLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
        if(!tree->isGroundTree)
        {
            para.supportDownLinkLen = Math3DHelper::distance(tree->bottomPointVec[0]->point,tree->jointPointVec[0]->point);
        }
        //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
        para.supportDownLinkDownCircleR  = curConfig.configNew.supportDownLinkDownWidth /2 ;
        para.supportDownLinkDownCircleRFromSet = para.supportDownLinkDownCircleR;
        para.trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 ;
        para.trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 ;
        para.treeDowmBaseCircleR = curConfig.configOld.supportParaBar.structure.connect.platform.radius/2;
        para.bottomBaseSlotAngle = curConfig.configOld.supportParaBar.structure.connect.platform.slotAngle;
        para.bottomBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height;
        para.bottomBaseUpR = para.treeDowmBaseCircleR + para.bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(para.bottomBaseSlotAngle));

        para.isUpLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.top.ballContact;
        para.isDownLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.bottom.ballContact;

        para.upEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.top.ballDiameter ;
        para.downEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.bottom.ballDiameter ;

        tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
        float smallPillarWidth = curConfig.configNew._smallPillarWidth;
        if(tree->isSmallPillar) //小柱子的设置需要根据小柱子宽度调整各项参数
        {
            float minLen = smallPillarWidth;
            para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤，
            //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
            //para.bottomBaseUpR = para.treeDowmBaseCircleR;
            //para.trunckUpCircleR = para.trunckDowmCircleR;
            para.trunckUpCircleR = para.trunckDowmCircleR;
            //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
            para.supportStickDownCircleR = para.trunckDowmCircleR;
            //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
            para.supportStickUpCircleR =  para.trunckDowmCircleR;
            //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
            para.supportUpLinkDownCircleR = para.trunckDowmCircleR;

            para.supportUpLinkUpCircleR = para.trunckDowmCircleR;
            para.upEmbedWidthInPart = para.supportUpLinkUpCircleR; //*2 是因为supportUpLinkUpCircleR 是半径，upEmbedWidthInPart定义是直径   0.2*para.supportUpLinkUpCircleR; //小柱子样式需要要求直接固定为小柱子的宽度
            para.downEmbedWidthInPart = para.upEmbedWidthInPart;
            //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
            para.supportDownLinkUpCircleR = para.trunckDowmCircleR;
            //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
            para.supportDownLinkDownCircleR = para.trunckDowmCircleR;
            float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;
            float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;
            para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
            para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

            para.upEmbedBallDiameter =  smallPillarWidth;
            para.downEmbedBallDiameter = smallPillarWidth;

            //para.isUpLinkBallContact = true; //小柱子样式需要要求直接固定为球形接触
            //para.isDownLinkBallContact = true;

        }
        return true;
    }

    float smallPillarHeight = curConfig.configNew._smallPillarHeight;
    float smallPillarWidth = curConfig.configNew._smallPillarWidth;
    float upEmbDistanceScaleInDepth = curConfig.configNew._upEmbDistanceScaleInDepth;
    float minUpEmbDistanceInDepth = curConfig.configNew._minUpEmbDistanceInDepth;

    if(tree->isMergeFrom && !tree->isMergeTo && !tree->isReinForceSingleTree) //,!tree->isReinForceSingleTree不是单根加强支撑， 合并的支撑只需要用到上述参数，不需要考虑自适应退化的问题。
    {//这会带来原先一个落模型的细小支撑在合并到周围树上去后变粗。而中央支撑又是自适应细小的支撑。此处这么做的原因是去共享中央树的trunck，合并树只需要绘制trunck以上的部分，trunck及以下的部分共享中央支撑的
        //此处需要增加插入深度的自适应？？？
        if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
        { //para.upEmbedDistanceInPart 默认的参数结合实际的薄片厚度，得到最终实际的插入深度
            float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth;
            para.upEmbedDistanceInPart = std::min( para.upEmbedDistanceInPart,thicknessCal );
            para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart);
            tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
        }
        else//手动添加支撑，再自动支撑，在setmode时取消，再回退，此时回退绘制上一步的支撑，支撑库中 tipSearchHelpler==nullptr,沿用以前的数据
        { // 这种情况是原先就有的 tree数据直接还原绘制，tree中存放的 upEmbedDistanceInPart 就是之前实际的插入深度
            para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
        }
        if(para.supportUpLinkUpCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
       {
           para.supportUpLinkUpCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
       }
       if(para.supportDownLinkDownCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
       {
           para.supportDownLinkDownCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
       }

        return true;
    }

    float trunckLen;
    float minLen;
    float stickMinLen = std::numeric_limits<float>::max();
    float stickLenTemp = 0.f;
    float botMinLen = std::numeric_limits<float>::max();
    float botLenTemp = 0.f;

    float retrogradeScale = 1.f;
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
        //退化成小柱子   tree->isSmallPillar 之前计算已经发生退化的则维持退化，否则会进入 else层的逻辑
        float treeHeight = std::abs(tree->supportTip.point[2] - tree->bottomPointVec[0]->point[2] );
        //float treeHeight = 1.f; //此处小柱子宽度， tree 的高度不要写死。  treeHeight<2.f && minLen < 0.4
        // 落平台的支撑且小于smallPillarHeight高度的， 或者 最低性质支撑且小于smallPillarHeight高度的 则需要退化成小柱子
        if(tree->isSmallPillar || ( treeHeight<smallPillarHeight && !tree->isGroundTree ) || ( treeHeight<smallPillarHeight  &&  (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) )
        // if(tree->isSmallPillar || ( treeHeight<smallPillarHeight  &&  (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) )
        {

            minLen = smallPillarWidth;
            tree->isSmallPillar = true;
            retrogradeScale = minLen*0.5/para.trunckDowmCircleR;
            para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤，
            //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
            //para.bottomBaseUpR = para.treeDowmBaseCircleR;
            //para.trunckUpCircleR = para.trunckDowmCircleR;
            para.trunckUpCircleR = para.trunckDowmCircleR;
            //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
            para.supportStickDownCircleR = para.trunckDowmCircleR;
            //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
            para.supportStickUpCircleR =  para.trunckDowmCircleR;
            //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
            para.supportUpLinkDownCircleR = para.trunckDowmCircleR;

            para.upEmbedDistanceInPart = smallPillarWidth*0.5f; //小柱子的插入深度是小柱子宽度的一半
            para.downEmbedDistanceInPart = smallPillarWidth*0.5f; //下接触的插入深度没有做自适应处理
            //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
            float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
            //float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
            if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
            {
                float upEmbedDistanceInPartReal = para.upEmbedDistanceInPart; //等比例缩小,不要轻易改变插入深度
    //            para.upLinkLength = upLinkLengthReal;
                float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth; // upEmbDistanceScaleInDepth 插入深度占厚度的比例
                para.upEmbedDistanceInPart = std::min( upEmbedDistanceInPartReal,thicknessCal );
                para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart); // minUpEmbDistanceInDepth 最小的插入深度，与 计算得到的插入深度 中选取最大的值，再小不能低于 minUpEmbDistanceInDepth
                tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
            }
            else
            {
                para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
            }

            //para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
            para.supportUpLinkUpCircleR = para.trunckDowmCircleR;
            para.upEmbedWidthInPart = para.supportUpLinkUpCircleR; //*2 是因为supportUpLinkUpCircleR 是半径，upEmbedWidthInPart定义是直径， 0.2*para.supportUpLinkUpCircleR;  小柱子的插入深度的宽度直接固定为 小柱子的宽度
            para.downEmbedWidthInPart = para.upEmbedWidthInPart;

            //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
            para.supportDownLinkUpCircleR = para.trunckDowmCircleR;
            //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
            para.supportDownLinkDownCircleR = para.trunckDowmCircleR;

            float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;

            float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;

            //para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
            //para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

            para.upEmbedBallDiameter =  smallPillarWidth; //小柱子的上下接触球体的半径固定为 小柱子的宽度
            para.downEmbedBallDiameter = smallPillarWidth;

            //para.isUpLinkBallContact = true; //小柱子样式需要要求直接固定为球形接触
            //para.isDownLinkBallContact = true;
        }
        else //退化但不会退出成小柱子
        {
            float trunckR = std::min(para.trunckDowmCircleR,para.trunckUpCircleR);
            retrogradeScale = minLen*0.5/para.trunckDowmCircleR;
            if(retrogradeScale < 0.5) //允许退化，但退化需要有个度，不会退化得太细小
            {
                retrogradeScale = 0.5;
                para.trunckDowmCircleR *= 0.5;
            }
            else
            {
                para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤， 按照retrogradeScale比例退化，退化后的 trunckDowmCircleR 就是  minLen*0.5

            }
            //retrogradeScale =  1.f;



            //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
            //para.bottomBaseUpR = para.treeDowmBaseCircleR;
            //para.trunckUpCircleR = para.trunckDowmCircleR;
            para.trunckUpCircleR *= retrogradeScale;
            //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
            para.supportStickDownCircleR *= retrogradeScale;
            //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
            para.supportStickUpCircleR *=  retrogradeScale;
            //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
            para.supportUpLinkDownCircleR *= retrogradeScale;
            //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
            float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
            if(tree->isHasStick)
            {
                upLinkLengthReal = Math3DHelper::distance(tree->stickNode->childNodeList[0]->point,tree->stickNode->childNodeList[0]->childNodeList[0]->point);//计算自适应link 的长度。
            }
            para.upLinkLength = upLinkLengthReal;

            if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
            {
                //float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
                float upEmbedDistanceInPartReal = para.upEmbedDistanceInPart; //等比例缩小, 插入深度不要轻易改变，除非遇到薄片
                float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth;
                para.upEmbedDistanceInPart = std::min( upEmbedDistanceInPartReal,thicknessCal );
                para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart);
                tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
            }
            else
            {
                para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
            }

            //para.upEmbedDistanceInPart = upEmbedDistanceInPartReal;

            //para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
            para.supportUpLinkUpCircleR *= retrogradeScale;
            if(para.supportUpLinkUpCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
            {
                para.supportUpLinkUpCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
            }
            para.upEmbedWidthInPart = 0.6*para.supportUpLinkUpCircleR;
            para.downEmbedWidthInPart = para.upEmbedWidthInPart;

            //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
            para.supportDownLinkUpCircleR *= retrogradeScale;
            //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
            para.supportDownLinkDownCircleR *= retrogradeScale;
            if(para.supportDownLinkDownCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
            {
                para.supportDownLinkDownCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
            }

            float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;

            float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;

            para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
            para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

        }
    }
    else
    { //非退化型的支撑则使用用户设置的参数，插入深度需要计算下
        if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
        {
            float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth;
            para.upEmbedDistanceInPart = std::min( para.upEmbedDistanceInPart,thicknessCal );
            para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart);
            tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
        }
        else
        {
            para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
        }
        if(!tree->isReinForceSingleTree)
       {
           if(para.supportUpLinkUpCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
           {
               para.supportUpLinkUpCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
           }
           if(para.supportDownLinkDownCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
           {
               para.supportDownLinkDownCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
           }
       }

    }
    if(isSaveRetrogradeScale) //要防止tree->retrogradeScale = retrogradeScale 与上述scale = tree->wholeScale*tree->retrogradeScale;的不断累乘叠加，因为多次调用当前函数有可能发生，此处的修改可以保证每次 retrogradeScale 都是重新计算得到的，不会累加
        tree->retrogradeScale = retrogradeScale;// scale*retrogradeScale;//此处是否写  tree->retrogradeScale = retrogradeScale; 更合适？？？
    //后面需要删除这段代码
    para.trunckLen = trunckLen;
    para.minLen = minLen;
    para.stickMinLen = stickMinLen ;
    para.stickLenTemp = stickLenTemp;
    para.botMinLen = botMinLen ;
    para.botLenTemp = botLenTemp ;
    return true;
}


bool TreeSupportDrawHelper::calDrawtreeParaUpdate(TreeMy* tree,int configId,bool isAdaptivePara,float scaleIn,bool isSaveRetrogradeScale,DrawTreePara& para)
{
    auto getThicknessValue = [&](SupportTip& supportTip)->float{

        if(tipSearchHelpler != nullptr && tipSearchHelpler->m_tipThicknessMap.size()>0)
        {
            auto itr = tipSearchHelpler->m_tipThicknessMap.find(supportTip.tipId);
            if(itr != tipSearchHelpler->m_tipThicknessMap.end())
            {
                return itr->second.second; //薄片厚度
            }
        }

        return tree->upEmbedDistanceInPart; //单根支撑做加强时，或者手动添加支撑时的预览模式下的计算插入深度， 会出现m_tipThicknessMap中不存在这个 supportTip，所以需要额外赋值,这时会使用构造函数中的默认值

        //tree->tipThickNess;  //单根支撑加强时，会使用TreeMy构造时的默认的值 0.2
    };



    if(!isAdaptivePara || scaleIn >1.0f)
        scaleIn = 1.0f;
    float scale = scaleIn;
    if(tree->isMergeFrom && !tree->isMergeTo)//怀疑这个引起了自由女神存在单根落模型的支撑uplink 在merge处理后突然变大？？？？
    {
        scale = tree->wholeScale*tree->retrogradeScale; //需要嫁接的树的比例值  // 
        //scale = tree->wholeScale; //????????该如何初始化这个scale 值
        //scale = tree->upLinkScale;
    }
    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    const TreeSupportConfigG& curConfig  = TreeSupportConfigHelper::getChildConfig(configId);
    float treeShrinkScale = curConfig.configNew._treeShrinkScale;
    para.port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
    para.supportStickUpCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth /2 *scale;
    para.supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth /2 *scale;
    para.upEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.top.topWidth *scale; //上方嵌入体的顶部的宽度
    para.upEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.top.distanceInPart; //上方嵌入体的顶部的插入深度
    para.upLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length; //绘制中使用支撑点到uplink的底部点的距离即可
    para.downEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.topWidth *scale;
    para.downEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.distanceInPart;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    para.supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth /2 *scale;

    para.supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleR ;
    para.supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2 *scale; //此处数值衔接stick 的上方宽度，需要修改
    para.supportDownLinkUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth/2 *scale; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    para.supportDownLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
    if(!tree->isGroundTree)
    {
        para.supportDownLinkLen = Math3DHelper::distance(tree->bottomPointVec[0]->point,tree->jointPointVec[0]->point);
    }
    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
    para.supportDownLinkDownCircleR  = curConfig.configNew.supportDownLinkDownWidth /2 *scale;
    para.supportDownLinkDownCircleRFromSet = para.supportDownLinkDownCircleR;
    para.trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 *scale;
    para.trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 *scale;
    para.treeDowmBaseCircleR = curConfig.configOld.supportParaBar.structure.connect.platform.radius/2;
    para.bottomBaseSlotAngle = curConfig.configOld.supportParaBar.structure.connect.platform.slotAngle;
    para.bottomBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height;
    para.bottomBaseUpR = para.treeDowmBaseCircleR + para.bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(para.bottomBaseSlotAngle));

    para.isUpLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.top.ballContact;
    para.isDownLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.bottom.ballContact;

    para.upEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.top.ballDiameter *scale;
    para.downEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.bottom.ballDiameter *scale;

    if(!curConfig.configNew.isCanTreeAdpative) //强行按照 curConfig 中的参数值进行设置，这个参数值是之前编辑样式时从支撑实际的数据中提取出的数据存入在config中，再在客户端上编辑后重新转回支撑库的。
    {
        //不允许使用自适应方式，那么就需要严格按照参数进行tree的显示参数
        para.port = curConfig.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
        para.supportStickUpCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth /2 ;
        para.supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth /2 ;
        para.upEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.top.topWidth ; //上方嵌入体的顶部的宽度
        para.upEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.top.distanceInPart; //上方嵌入体的顶部的插入深度
        para.upLinkLength = curConfig.configOld.supportParaBar.structure.connect.top.length; //绘制中使用支撑点到uplink的底部点的距离即可
        para.downEmbedWidthInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.topWidth ;
        para.downEmbedDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.distanceInPart;

        //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
        para.supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth /2 ;

        para.supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleR ;
        para.supportUpLinkDownCircleR  = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2 ; //此处数值衔接stick 的上方宽度，需要修改
        para.supportDownLinkUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth/2 ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
        para.supportDownLinkLen = curConfig.configOld.supportParaBar.structure.connect.bottom.length;
        if(!tree->isGroundTree)
        {
            para.supportDownLinkLen = Math3DHelper::distance(tree->bottomPointVec[0]->point,tree->jointPointVec[0]->point);
        }
        //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
        para.supportDownLinkDownCircleR  = curConfig.configNew.supportDownLinkDownWidth /2 ;
        para.supportDownLinkDownCircleRFromSet = para.supportDownLinkDownCircleR;
        para.trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 ;
        para.trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 ;
        para.treeDowmBaseCircleR = curConfig.configOld.supportParaBar.structure.connect.platform.radius/2;
        para.bottomBaseSlotAngle = curConfig.configOld.supportParaBar.structure.connect.platform.slotAngle;
        para.bottomBaseHeight = curConfig.configOld.supportParaBar.structure.connect.platform.height;
        para.bottomBaseUpR = para.treeDowmBaseCircleR + para.bottomBaseHeight/std::tan(Math3DHelper::angleToRadian(para.bottomBaseSlotAngle));

        para.isUpLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.top.ballContact;
        para.isDownLinkBallContact = curConfig.configOld.supportParaBar.structure.connect.bottom.ballContact;

        para.upEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.top.ballDiameter ;
        para.downEmbedBallDiameter = curConfig.configOld.supportParaBar.structure.connect.bottom.ballDiameter ;

        tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
        float smallPillarWidth = curConfig.configNew._smallPillarWidth;
        if(tree->isSmallPillar) //小柱子的设置需要根据小柱子宽度调整各项参数
        {
            float minLen = smallPillarWidth;
            para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤，
            //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
            //para.bottomBaseUpR = para.treeDowmBaseCircleR;
            //para.trunckUpCircleR = para.trunckDowmCircleR;
            para.trunckUpCircleR = para.trunckDowmCircleR;
            //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
            para.supportStickDownCircleR = para.trunckDowmCircleR;
            //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
            para.supportStickUpCircleR =  para.trunckDowmCircleR;
            //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
            para.supportUpLinkDownCircleR = para.trunckDowmCircleR;

            para.supportUpLinkUpCircleR = para.trunckDowmCircleR;
            para.upEmbedWidthInPart = para.supportUpLinkUpCircleR; //*2 是因为supportUpLinkUpCircleR 是半径，upEmbedWidthInPart定义是直径   0.2*para.supportUpLinkUpCircleR; //小柱子样式需要要求直接固定为小柱子的宽度
            para.downEmbedWidthInPart = para.upEmbedWidthInPart;
            //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
            para.supportDownLinkUpCircleR = para.trunckDowmCircleR;
            //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
            para.supportDownLinkDownCircleR = para.trunckDowmCircleR;
            float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;
            float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;
            para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
            para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

            para.upEmbedBallDiameter =  smallPillarWidth;
            para.downEmbedBallDiameter = smallPillarWidth;

            //para.isUpLinkBallContact = true; //小柱子样式需要要求直接固定为球形接触
            //para.isDownLinkBallContact = true;

        }
        return true;
    }

    float smallPillarHeight = curConfig.configNew._smallPillarHeight;
    float smallPillarWidth = curConfig.configNew._smallPillarWidth;
    float smallPillarEnlargeScale = TreeSupportConfigHelper::treeSupportConfig._smallPillarEnlargeScale;
    float upEmbDistanceScaleInDepth = curConfig.configNew._upEmbDistanceScaleInDepth;
    float minUpEmbDistanceInDepth = curConfig.configNew._minUpEmbDistanceInDepth;
    //被归并的支撑不能是 中间态支撑，否则uplink的长度和正常的支撑的uplink长度不一致，会引起难看及难操控
    if(tree->isMergeFrom && !tree->isMergeTo && !tree->isReinForceSingleTree) //,!tree->isReinForceSingleTree不是单根加强支撑， 合并的支撑只需要用到上述参数，不需要考虑自适应退化的问题。
    {//这会带来原先一个落模型的细小支撑在合并到周围树上去后变粗。而中央支撑又是自适应细小的支撑。此处这么做的原因是去共享中央树的trunck，合并树只需要绘制trunck以上的部分，trunck及以下的部分共享中央支撑的
        //此处需要增加插入深度的自适应？？？
        if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
        { //para.upEmbedDistanceInPart 默认的参数结合实际的薄片厚度，得到最终实际的插入深度
            float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth;
            para.upEmbedDistanceInPart = std::min( para.upEmbedDistanceInPart,thicknessCal );
            para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart);
            tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
        }
        else//手动添加支撑，再自动支撑，在setmode时取消，再回退，此时回退绘制上一步的支撑，支撑库中 tipSearchHelpler==nullptr,沿用以前的数据
        { // 这种情况是原先就有的 tree数据直接还原绘制，tree中存放的 upEmbedDistanceInPart 就是之前实际的插入深度
            para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
        }
        if(para.supportUpLinkUpCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
        {
            para.supportUpLinkUpCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
        }
        if(para.supportDownLinkDownCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
        {
            para.supportDownLinkDownCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
        }
        return true;
    }

    float trunckLen;
    float minLen;
    float stickMinLen = std::numeric_limits<float>::max();
    float stickLenTemp = 0.f;
    float botMinLen = std::numeric_limits<float>::max();
    float botLenTemp = 0.f;

    float retrogradeScale = 1.f;
    //退化型支撑的自适应参数修改
    if(tree->treeAttr == RETROGRADE  )//暂时只考虑柱状支撑，多层树状先不考虑,且默认 tree->jointPointVec中只有一个关节点, 底座位置是垂直方向放置trunck,衔接处不用添加圆球
    {
        if(tree->treeChildAttr == INIT_TREE_ATRR)
        {
            //退化支撑的配置自适应修改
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
            //退化成小柱子   tree->isSmallPillar 之前计算已经发生退化的则维持退化，否则会进入 else层的逻辑
            float treeHeight = std::abs(tree->supportTip.point[2] - tree->bottomPointVec[0]->point[2] );
            //float treeHeight = 1.f; //此处小柱子宽度， tree 的高度不要写死。  treeHeight<2.f && minLen < 0.4
            // 落平台的支撑且小于smallPillarHeight高度的， 或者 最低性质支撑且小于smallPillarHeight高度的 则需要退化成小柱子
            if(tree->isSmallPillar || ( treeHeight<smallPillarHeight && !tree->isGroundTree ) || ( treeHeight<smallPillarHeight  &&  (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) )
            // if(tree->isSmallPillar || ( treeHeight<smallPillarHeight  &&  (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) )
            {

                minLen = smallPillarWidth;
                tree->isSmallPillar = true;
                retrogradeScale = minLen*0.5/para.trunckDowmCircleR;
                para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤，
                //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
                //para.bottomBaseUpR = para.treeDowmBaseCircleR;
                //para.trunckUpCircleR = para.trunckDowmCircleR;
                para.trunckUpCircleR = para.trunckDowmCircleR;
                //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
                para.supportStickDownCircleR = para.trunckDowmCircleR;
                //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
                para.supportStickUpCircleR =  para.trunckDowmCircleR;
                //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
                para.supportUpLinkDownCircleR = para.trunckDowmCircleR;

                para.upEmbedDistanceInPart = smallPillarWidth*0.5f; //小柱子的插入深度是小柱子宽度的一半
                para.downEmbedDistanceInPart = smallPillarWidth*0.5f; //下接触的插入深度没有做自适应处理
                //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
                float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
                //float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
                if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
                {
                    float upEmbedDistanceInPartReal = para.upEmbedDistanceInPart; //等比例缩小,不要轻易改变插入深度
                    //            para.upLinkLength = upLinkLengthReal;
                    float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth; // upEmbDistanceScaleInDepth 插入深度占厚度的比例
                    para.upEmbedDistanceInPart = std::min( upEmbedDistanceInPartReal,thicknessCal );
                    para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart); // minUpEmbDistanceInDepth 最小的插入深度，与 计算得到的插入深度 中选取最大的值，再小不能低于 minUpEmbDistanceInDepth
                    tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
                }
                else
                {
                    para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
                }

                //para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
                para.supportUpLinkUpCircleR = para.trunckDowmCircleR;
                para.upEmbedWidthInPart = para.supportUpLinkUpCircleR; //*2 是因为supportUpLinkUpCircleR 是半径，upEmbedWidthInPart定义是直径， 0.2*para.supportUpLinkUpCircleR;  小柱子的插入深度的宽度直接固定为 小柱子的宽度
                para.downEmbedWidthInPart = para.upEmbedWidthInPart;

                //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
                para.supportDownLinkUpCircleR = para.trunckDowmCircleR;
                //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
                para.supportDownLinkDownCircleR = para.trunckDowmCircleR;

                float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;

                float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;

                //para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
                //para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

                para.upEmbedBallDiameter =  smallPillarWidth; //小柱子的上下接触球体的半径固定为 小柱子的宽度
                para.downEmbedBallDiameter = smallPillarWidth;

                //para.isUpLinkBallContact = true; //小柱子样式需要要求直接固定为球形接触
                //para.isDownLinkBallContact = true;
            }
            else //退化但不会退出成小柱子
            {
                float trunckR = std::min(para.trunckDowmCircleR,para.trunckUpCircleR);
                retrogradeScale = minLen*0.5/para.trunckDowmCircleR;
                if(retrogradeScale < 0.5) //允许退化，但退化需要有个度，不会退化得太细小
                {
                    retrogradeScale = 0.5;
                    para.trunckDowmCircleR *= 0.5;
                }
                else
                {
                    para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤， 按照retrogradeScale比例退化，退化后的 trunckDowmCircleR 就是  minLen*0.5

                }
                //retrogradeScale =  1.f;



                //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
                //para.bottomBaseUpR = para.treeDowmBaseCircleR;
                //para.trunckUpCircleR = para.trunckDowmCircleR;
                para.trunckUpCircleR *= retrogradeScale;
                //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
                para.supportStickDownCircleR *= retrogradeScale;
                //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
                para.supportStickUpCircleR *=  retrogradeScale;
                //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
                para.supportUpLinkDownCircleR *= retrogradeScale;
                //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
                float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
                if(tree->isHasStick)
                {
                    upLinkLengthReal = Math3DHelper::distance(tree->stickNode->childNodeList[0]->point,tree->stickNode->childNodeList[0]->childNodeList[0]->point);//计算自适应link 的长度。
                }
                para.upLinkLength = upLinkLengthReal;

                if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
                {
                    //float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
                    float upEmbedDistanceInPartReal = para.upEmbedDistanceInPart; //等比例缩小, 插入深度不要轻易改变，除非遇到薄片
                    float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth;
                    para.upEmbedDistanceInPart = std::min( upEmbedDistanceInPartReal,thicknessCal );
                    para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart);
                    tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
                }
                else
                {
                    para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
                }

                //para.upEmbedDistanceInPart = upEmbedDistanceInPartReal;

                //para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
                para.supportUpLinkUpCircleR *= retrogradeScale;
                if(para.supportUpLinkUpCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
                {
                    para.supportUpLinkUpCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
                }
                para.upEmbedWidthInPart = 0.6*para.supportUpLinkUpCircleR;
                para.downEmbedWidthInPart = para.upEmbedWidthInPart;

                //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
                para.supportDownLinkUpCircleR *= retrogradeScale;
                //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
                para.supportDownLinkDownCircleR *= retrogradeScale;
                if(para.supportDownLinkDownCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
                {
                    para.supportDownLinkDownCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
                }

                float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;

                float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;

                para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
                para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

            }
        }

        else if(tree->treeChildAttr == RETROGRADE_HALF_UPLINK) //可能退化成小柱子，不会退化成小柱子那么就是放大一些的小柱子
        {
            float treeHeight = std::abs(tree->supportTip.point[2] - tree->bottomPointVec[0]->point[2] );
            if(tree->isSmallPillar || ( treeHeight<smallPillarHeight && !tree->isGroundTree ) || ( treeHeight<smallPillarHeight  &&  (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) )
            // if(tree->isSmallPillar || ( treeHeight<smallPillarHeight  &&  (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) )
            {

                minLen = smallPillarWidth;
                tree->isSmallPillar = true;
                retrogradeScale = minLen*0.5/para.trunckDowmCircleR; //0.5 此处是直径转半径
                para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤，  //0.5 此处是直径转半径
                //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
                //para.bottomBaseUpR = para.treeDowmBaseCircleR;
                //para.trunckUpCircleR = para.trunckDowmCircleR;
                para.trunckUpCircleR = para.trunckDowmCircleR;
                //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
                para.supportStickDownCircleR = para.trunckDowmCircleR;
                //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
                para.supportStickUpCircleR =  para.trunckDowmCircleR;
                //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
                para.supportUpLinkDownCircleR = para.trunckDowmCircleR;

                para.upEmbedDistanceInPart = smallPillarWidth*0.5f; //小柱子的插入深度是小柱子宽度的一半
                para.downEmbedDistanceInPart = smallPillarWidth*0.5f; //下接触的插入深度没有做自适应处理
                //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
                float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
                //float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
                if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
                {
                    float upEmbedDistanceInPartReal = para.upEmbedDistanceInPart; //等比例缩小,不要轻易改变插入深度
                    //            para.upLinkLength = upLinkLengthReal;
                    float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth; // upEmbDistanceScaleInDepth 插入深度占厚度的比例
                    para.upEmbedDistanceInPart = std::min( upEmbedDistanceInPartReal,thicknessCal );
                    para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart); // minUpEmbDistanceInDepth 最小的插入深度，与 计算得到的插入深度 中选取最大的值，再小不能低于 minUpEmbDistanceInDepth
                    tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
                }
                else
                {
                    para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
                }

                //para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
                para.supportUpLinkUpCircleR = para.trunckDowmCircleR;
                para.upEmbedWidthInPart = para.supportUpLinkUpCircleR; //*2 是因为supportUpLinkUpCircleR 是半径，upEmbedWidthInPart定义是直径， 0.2*para.supportUpLinkUpCircleR;  小柱子的插入深度的宽度直接固定为 小柱子的宽度
                para.downEmbedWidthInPart = para.upEmbedWidthInPart;

                //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
                para.supportDownLinkUpCircleR = para.trunckDowmCircleR;
                //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
                para.supportDownLinkDownCircleR = para.trunckDowmCircleR;

                float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;

                float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;

                //para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
                //para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

                para.upEmbedBallDiameter =  smallPillarWidth; //小柱子的上下接触球体的半径固定为 小柱子的宽度
                para.downEmbedBallDiameter = smallPillarWidth;

                //para.isUpLinkBallContact = true; //小柱子样式需要要求直接固定为球形接触
                //para.isDownLinkBallContact = true;
            }
            else
            {
                //treeShrinkScale = 0.7;
                retrogradeScale = treeShrinkScale;//支撑发生归并后，再次执行该函数计算支撑样式时，会用到这个 retrogradeScale
                float trunckR = smallPillarWidth/2*smallPillarEnlargeScale;
                para.trunckDowmCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.botWidth / 2 * treeShrinkScale *scale;

                para.trunckUpCircleR = curConfig.configOld.supportParaBar.structure.bar.trunk.topWidth / 2 * treeShrinkScale *scale;
                para.supportStickDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth /2 * treeShrinkScale *scale;
                para.supportStickUpCircleR =  curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth /2 * treeShrinkScale *scale;
                para.supportUpLinkDownCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.topWidth/2 * treeShrinkScale *scale;
                //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
                float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
                if(tree->isHasStick)
                {
                    upLinkLengthReal = Math3DHelper::distance(tree->stickNode->childNodeList[0]->point,tree->stickNode->childNodeList[0]->childNodeList[0]->point);//计算自适应link 的长度。
                }
                para.upLinkLength = upLinkLengthReal;

                if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
                {
                    //float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
                    float upEmbedDistanceInPartReal = para.upEmbedDistanceInPart; //等比例缩小, 插入深度不要轻易改变，除非遇到薄片
                    float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth;
                    para.upEmbedDistanceInPart = std::min( upEmbedDistanceInPartReal,thicknessCal );
                    para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart);
                    tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
                }
                else
                {
                    para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
                }

                //para.upEmbedDistanceInPart = upEmbedDistanceInPartReal;

                //para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
                para.supportUpLinkUpCircleR = curConfig.configNew.supportUpLinkUpWidth/2 * treeShrinkScale *scale; //
                para.upEmbedWidthInPart = 0.6*para.supportUpLinkUpCircleR;
                para.downEmbedWidthInPart = para.upEmbedWidthInPart;

                para.supportDownLinkUpCircleR = curConfig.configOld.supportParaBar.structure.bar.brunch.botWidth/2 * treeShrinkScale *scale;
                para.supportDownLinkDownCircleR = curConfig.configNew.supportDownLinkDownWidth /2 * treeShrinkScale *scale;

                float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;
                para.supportDownLinkDownCircleRFromSet = curConfig.configNew.supportDownLinkDownWidth /2 * treeShrinkScale ;
                float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;
                para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
                para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;
            }

        }
        else if(tree->treeChildAttr == RETROGRADE_LINE) //一定是小柱子
        {
            float treeHeight = std::abs(tree->supportTip.point[2] - tree->bottomPointVec[0]->point[2] );
            //if(tree->isSmallPillar || ( treeHeight<smallPillarHeight && !tree->isGroundTree ) || ( treeHeight<smallPillarHeight  &&  (tree->supportTip.attr== LOWEST_VERT_POINT||tree->supportTip.attr== LOWEST_FACE_POINT||tree->supportTip.attr== LOWEST_LINE_POINT )) )
            {

                minLen = smallPillarWidth;
                tree->isSmallPillar = true;
                retrogradeScale = minLen*0.5/para.trunckDowmCircleR;
                para.trunckDowmCircleR = minLen*0.5; //1.0会导致补充碰撞检测中会有支撑被过滤，
                //para.treeDowmBaseCircleR = para.trunckDowmCircleR; //再如何退化，落地支撑不能影响到底座的上下宽度
                //para.bottomBaseUpR = para.treeDowmBaseCircleR;
                //para.trunckUpCircleR = para.trunckDowmCircleR;
                para.trunckUpCircleR = para.trunckDowmCircleR;
                //para.supportStickDownCircleR = 1.0*para.trunckUpCircleR;
                para.supportStickDownCircleR = para.trunckDowmCircleR;
                //para.supportStickUpCircleR = 0.7*para.trunckUpCircleR; //0.7
                para.supportStickUpCircleR =  para.trunckDowmCircleR;
                //para.supportUpLinkDownCircleR = para.supportStickUpCircleR;
                para.supportUpLinkDownCircleR = para.trunckDowmCircleR;

                para.upEmbedDistanceInPart = smallPillarWidth*0.5f; //小柱子的插入深度是小柱子宽度的一半
                para.downEmbedDistanceInPart = smallPillarWidth*0.5f; //下接触的插入深度没有做自适应处理
                //退化型的树没有树枝stick，直接 trunck 链接到支撑点 leaf
                float upLinkLengthReal = Math3DHelper::distance(tree->stickNode->point,tree->stickNode->childNodeList[0]->point);//计算自适应link 的长度。
                //float upEmbedDistanceInPartReal = (upLinkLengthReal/para.upLinkLength)*para.upEmbedDistanceInPart; //等比例缩小
                if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
                {
                    float upEmbedDistanceInPartReal = para.upEmbedDistanceInPart; //等比例缩小,不要轻易改变插入深度
                    //            para.upLinkLength = upLinkLengthReal;
                    float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth; // upEmbDistanceScaleInDepth 插入深度占厚度的比例
                    para.upEmbedDistanceInPart = std::min( upEmbedDistanceInPartReal,thicknessCal );
                    para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart); // minUpEmbDistanceInDepth 最小的插入深度，与 计算得到的插入深度 中选取最大的值，再小不能低于 minUpEmbDistanceInDepth
                    tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
                }
                else
                {
                    para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
                }

                //para.supportUpLinkUpCircleR = 0.8*para.supportUpLinkDownCircleR; //0.8
                para.supportUpLinkUpCircleR = para.trunckDowmCircleR;
                para.upEmbedWidthInPart = para.supportUpLinkUpCircleR; //*2 是因为supportUpLinkUpCircleR 是半径，upEmbedWidthInPart定义是直径， 0.2*para.supportUpLinkUpCircleR;  小柱子的插入深度的宽度直接固定为 小柱子的宽度
                para.downEmbedWidthInPart = para.upEmbedWidthInPart;

                //para.supportDownLinkUpCircleR = para.supportUpLinkDownCircleR;  //暂时沿用上方link的宽度，后期需要自适应计算
                para.supportDownLinkUpCircleR = para.trunckDowmCircleR;
                //para.supportDownLinkDownCircleR = para.supportUpLinkUpCircleR;
                para.supportDownLinkDownCircleR = para.trunckDowmCircleR;

                float upEmbedBallDiameterScale =  (para.supportUpLinkUpCircleR/para.supportUpLinkUpCircleRFromSet)* para.upEmbedBallDiameter;

                float downEmbedBallDiameterScale = (para.supportDownLinkDownCircleR/para.supportDownLinkDownCircleRFromSet)* para.downEmbedBallDiameter;

                //para.upEmbedBallDiameter =  std::min( para.trunckDowmCircleR*2.f,upEmbedBallDiameterScale );
                //para.downEmbedBallDiameter = std::min( para.trunckDowmCircleR*2.f,downEmbedBallDiameterScale) ;

                para.upEmbedBallDiameter =  smallPillarWidth; //小柱子的上下接触球体的半径固定为 小柱子的宽度
                para.downEmbedBallDiameter = smallPillarWidth;

                //para.isUpLinkBallContact = true; //小柱子样式需要要求直接固定为球形接触
                //para.isDownLinkBallContact = true;
            }
        }
    }
    else
    { //非退化型的支撑则使用用户设置的参数，插入深度需要计算下
        if(tipSearchHelpler != nullptr  && tipSearchHelpler->m_tipThicknessMap.size()>0)
        {
            float thicknessCal = getThicknessValue(tree->supportTip) * upEmbDistanceScaleInDepth;
            para.upEmbedDistanceInPart = std::min( para.upEmbedDistanceInPart,thicknessCal );
            para.upEmbedDistanceInPart = std::max(minUpEmbDistanceInDepth,para.upEmbedDistanceInPart);
            tree->upEmbedDistanceInPart = para.upEmbedDistanceInPart;
        }
        else
        {
            para.upEmbedDistanceInPart = tree->upEmbedDistanceInPart;
        }
          if(!tree->isReinForceSingleTree)
          {
              if(para.supportUpLinkUpCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
              {
                  para.supportUpLinkUpCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
              }
              if(para.supportDownLinkDownCircleR < curConfig.configNew.minSupportUpLinkUpWidth/2)
              {
                  para.supportDownLinkDownCircleR = curConfig.configNew.minSupportUpLinkUpWidth/2;
              }
          }

    }
    if(isSaveRetrogradeScale) //要防止tree->retrogradeScale = retrogradeScale 与上述scale = tree->wholeScale*tree->retrogradeScale;的不断累乘叠加，因为多次调用当前函数有可能发生，此处的修改可以保证每次 retrogradeScale 都是重新计算得到的，不会累加
        tree->retrogradeScale = retrogradeScale;// scale*retrogradeScale;//此处是否写  tree->retrogradeScale = retrogradeScale; 更合适？？？
    //后面需要删除这段代码
    para.trunckLen = trunckLen;
    para.minLen = minLen;
    para.stickMinLen = stickMinLen ;
    para.stickLenTemp = stickLenTemp;
    para.botMinLen = botMinLen ;
    para.botLenTemp = botLenTemp ;
    return true;
}

bool TreeSupportDrawHelper::drawConnectBranch(std::map<int,CrossBarMy*>& idToCrossBarMap, CrossBarEntityList& crossBarEntityListOut,CrossBarEntityListImf& crossBarEntityListImfOut,bool isNeedDraw)
{
    for(auto& ele:idToCrossBarMap)
    {
        if(ele.second==NULL)
            continue;
        CrossBarEntity crossBarEntity;
        CrossBarEntityImf crossBarEntityImf;

        CrossBarMy*& crossBar = ele.second;
        crossBarEntity.id = crossBar->id;
        crossBarEntity.startTreeId = crossBar->startTreeId;
        crossBarEntity.endTreeId = crossBar->endTreeId;
        crossBarEntity.startPoint = crossBar->startPoint;
        crossBarEntity.endPoint = crossBar->endPoint;
        crossBarEntity.configId = crossBar->configId;

        crossBarEntityImf.id = crossBar->id;
        crossBarEntityImf.startTreeId = crossBar->startTreeId;
        crossBarEntityImf.endTreeId = crossBar->endTreeId;
        crossBarEntityImf.startPoint = crossBar->startPoint;
        crossBarEntityImf.endPoint = crossBar->endPoint;
        crossBarEntityImf.configId = crossBar->configId;
        //crossBarEntity.isValid = crossBar->isValid;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig(crossBar->configId);
        float crossBarR  = configTemp.configOld.supportParaBar.structure.cross.width/2;
        int port = configTemp.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
        drawCone(crossBarR,{crossBar->startPoint[0],crossBar->startPoint[1],crossBar->startPoint[2]}, crossBarR, {crossBar->endPoint[0],crossBar->endPoint[1],crossBar->endPoint[2]},port,crossBarEntity.triGeo,isNeedDraw);
        crossBarEntityImf.startCircleR = crossBarR;
        crossBarEntityImf.endCircleR = crossBarR;
        crossBarEntityImf.mEdgeNum = port;
        crossBarEntityListOut.push_back(std::move(crossBarEntity));
        crossBarEntityListImfOut.push_back(std::move(crossBarEntityImf));
    }
    return true;
}
bool TreeSupportDrawHelper::drawConnectBranch(std::map<int,CrossBarMy*>& idToCrossBarMap, CrossBarEntityList& crossBarEntityListOut)
{
    for(auto& ele:idToCrossBarMap)
    {
        if(ele.second==NULL)
            continue;
        CrossBarEntity crossBarEntity;
        CrossBarMy*& crossBar = ele.second;
        crossBarEntity.id = crossBar->id;
        crossBarEntity.startTreeId = crossBar->startTreeId;
        crossBarEntity.endTreeId = crossBar->endTreeId;
        crossBarEntity.startPoint = crossBar->startPoint;
        crossBarEntity.endPoint = crossBar->endPoint;
        crossBarEntity.configId = crossBar->configId;
        //crossBarEntity.isValid = crossBar->isValid;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig(crossBar->configId);
        float crossBarR  = configTemp.configOld.supportParaBar.structure.cross.width/2;
        int port = configTemp.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
        drawCone(crossBarR,{crossBar->startPoint[0],crossBar->startPoint[1],crossBar->startPoint[2]}, crossBarR, {crossBar->endPoint[0],crossBar->endPoint[1],crossBar->endPoint[2]},port,crossBarEntity.triGeo);
        crossBarEntityListOut.push_back(std::move(crossBarEntity));
    }
    return true;
}
bool TreeSupportDrawHelper::drawConnectBranch(CrossBarMy* crossBar, CrossBarEntityList& crossBarEntityListOut,CrossBarEntityListImf& crossBarEntityListOutImf,bool isNeedDraw)
{
    {
        CrossBarEntity crossBarEntity;
        crossBarEntity.id = crossBar->id;
        crossBarEntity.startTreeId = crossBar->startTreeId;
        crossBarEntity.endTreeId = crossBar->endTreeId;
        crossBarEntity.startPoint = crossBar->startPoint;
        crossBarEntity.endPoint = crossBar->endPoint;
        crossBarEntity.configId = crossBar->configId;
        //crossBarEntity.isValid = crossBar->isValid;
        const TreeSupportConfigG& configTemp = TreeSupportConfigHelper::getChildConfig(crossBar->configId);
        float crossBarR  = configTemp.configOld.supportParaBar.structure.cross.width/2;
        int port = configTemp.configOld.supportParaBar.structure.bar.polygonEdgeNumber;
        drawCone(crossBarR,{crossBar->startPoint[0],crossBar->startPoint[1],crossBar->startPoint[2]}, crossBarR, {crossBar->endPoint[0],crossBar->endPoint[1],crossBar->endPoint[2]},port,crossBarEntity.triGeo,isNeedDraw);
        crossBarEntityListOut.push_back(std::move(crossBarEntity));
        {
            CrossBarEntityImf crossBarEntityImf;
            crossBarEntityImf.id = crossBar->id;
            crossBarEntityImf.startTreeId = crossBar->startTreeId;
            crossBarEntityImf.endTreeId = crossBar->endTreeId;
            crossBarEntityImf.startPoint = crossBar->startPoint;
            crossBarEntityImf.endPoint = crossBar->endPoint;
            crossBarEntityImf.configId = crossBar->configId;
            crossBarEntityImf.startCircleR = crossBarR;
            crossBarEntityImf.endCircleR = crossBarR;
            crossBarEntityImf.mEdgeNum = port;
            crossBarEntityListOutImf.push_back(std::move(crossBarEntityImf));

        }
    }
    return true;
}
bool TreeSupportDrawHelper::drawConnectBranch(CrossBarMy* crossBar, CrossBarEntityList& crossBarEntityListOut)
{
    CrossBarEntityListImf crossBarEntityListOutImf;
    return drawConnectBranch(crossBar, crossBarEntityListOut,crossBarEntityListOutImf);
}

bool TreeSupportDrawHelper::drawTreeLine(TreeMy* tree,std::vector<QVector3D>& linePoint)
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

bool TreeSupportDrawHelper::drawTree_old(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    int &port = para.port;
    float& supportStickUpCircleR = para.supportStickUpCircleR;
    float &supportStickDownCircleR = para.supportStickDownCircleR;
    float &upEmbedWidthInPart = para.upEmbedWidthInPart; //上方嵌入体的顶部的宽度
    float &upEmbedDistanceInPart = para.upEmbedDistanceInPart; //上方嵌入体的顶部的插入深度
    float &upLinkLength = para.upLinkLength ; //绘制中使用支撑点到uplink的底部点的距离即可
    float &downEmbedWidthInPart = para.downEmbedWidthInPart;
    float &downEmbedDistanceInPart = para.downEmbedDistanceInPart ;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    float &supportUpLinkUpCircleR = para.supportUpLinkUpCircleR ;
    float &supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleRFromSet ;
    float &supportUpLinkDownCircleR  = para.supportUpLinkDownCircleR ; //此处数值衔接stick 的上方宽度，需要修改
    float &supportDownLinkUpCircleR = para.supportDownLinkUpCircleR ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    float &supportDownLinkLen = para.supportDownLinkLen ;

    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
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
    if( !(tree->isMergeFrom && !tree->isMergeTo)) //单根支撑，或者主干中央支撑
    {
        if(tree->isGroundTree)
        {
            for(auto& botP:tree->bottomPointVec) //底部点连接到主干底端 ,绘制底座
            {

                // if(std::abs(treeDowmBaseCircleR-bottomBaseUpR)<0.2)
                {
                    //  bottomBaseUpR = bottomBaseUpR;
                }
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
                Traits::Point downPoint =  tree->bottomPointVec[0]->point;//下接触的点
                drawSphere(downPoint,downEmbedBallDiameter,sphereEnt.triGeo);
                sphereEnt.attribute = BottEmbedSphere;
                sphereEnt.nodeId = -1;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

            }
            else //无球形接触，就正常的插入深度  ,底部插入深度的自适应设置处理不完善，后续需要补充
            {
                coneType = DownEmbed;
                Traits::Point normal = tree->jointPointVec[0]->point - tree->bottomPointVec[0]->point;
                normal = normal.normalize();
                Traits::Point downEmbedEndPoint =  tree->bottomPointVec[0]->point - normal*downEmbedDistanceInPart;
                drawCone(  downEmbedWidthInPart/2,downEmbedEndPoint,supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, port,coneEnt.triGeo);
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
            Traits::Point trunckDownPoint =  tree->jointPointVec[0]->point;//下接触的点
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

        Traits::Point trunckUpPoint =  tree->stickNode->point;//下接触的点
        drawSphere(trunckUpPoint,trunckUpCircleR,sphereEnt.triGeo);
        sphereEnt.attribute = TrunckUpSphere;
        sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

    }


    std::set<NodeMy*> drawNodeSet;
    drawNodeSet.insert(tree->stickNode);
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
                ConeAttribute coneType;
                if(curNode->attr == STICK_NODE) //多层树枝stick时会出现这类节点
                {
                    coneType = Stick;
                    drawCone( supportStickDownCircleR,curNode->point, supportStickUpCircleR,childNode->point,port,coneEnt.triGeo);
                    Traits::Point curPoint =  curNode->point;//Stick关节球
                    drawSphere(curPoint,supportStickDownCircleR,sphereEnt.triGeo);
                    sphereEnt.attribute = StickToLinkSphere;
                    sphereEnt.nodeId = curNode->nodeId;
                    supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

                }
                else if(curNode->attr == LINK_NODE) //curNode的preNode一定是 stickNode,stick你衔接link的关节
                {
                    coneType = UpLink;
                    drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point,port,coneEnt.triGeo);
                    Traits::Point curPoint =  curNode->point;//link底部的关节球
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
                        // Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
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
                        // TrunckUpSphere 关节球已经在前面绘制过。
                        /*
                        Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                        drawSphere(curPoint,supportStickDownCircleR,sphereEnt.triGeo);
                        sphereEnt.attribute = TrunckUpSphere;
                        sphereEnt.nodeId = curNode->nodeId;
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        */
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
                Traits::Point tipPoint =  curNode->point;//支撑点为中心绘制球体
                drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo);
                sphereEnt.attribute = TopEmbedSphere;
                sphereEnt.nodeId = -1;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

            }
            else //无球形接触，就正常的插入深度
            {
                coneType = UpEmbed;
                Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                drawCone(  supportUpLinkUpCircleR,curNode->point,upEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo);
                coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                coneEnt.nodeConnect.childNodeId2 = -1; //没有为 embed 控件分配nodeid ，
                coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                supportTreeTriOut.cones.push_back(std::move(coneEnt));

            }
        }

    }
    return true;
}

bool TreeSupportDrawHelper::drawTree(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut,TreeEntityImf& supportTreeImfOut, bool isNeedDrawTri)
{

    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    const TreeSupportConfigG& curConfig  = TreeSupportConfigHelper::getChildConfig(tree->configId);

    int &port = para.port;
    float& supportStickUpCircleR = para.supportStickUpCircleR;
    float &supportStickDownCircleR = para.supportStickDownCircleR;
    float &upEmbedWidthInPart = para.upEmbedWidthInPart; //上方嵌入体的顶部的宽度
    float &upEmbedDistanceInPart = para.upEmbedDistanceInPart; //上方嵌入体的顶部的插入深度
    float &upLinkLength = para.upLinkLength ; //绘制中使用支撑点到uplink的底部点的距离即可
    float &downEmbedWidthInPart = para.downEmbedWidthInPart;
    float &downEmbedDistanceInPart = para.downEmbedDistanceInPart ;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    float &supportUpLinkUpCircleR = para.supportUpLinkUpCircleR ;
    float &supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleRFromSet ;
    float &supportUpLinkDownCircleR  = para.supportUpLinkDownCircleR ; //此处数值衔接stick 的上方宽度，需要修改
    float &supportDownLinkUpCircleR = para.supportDownLinkUpCircleR ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    float &supportDownLinkLen = para.supportDownLinkLen ;

    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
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

    float sphereScale = 0.01;


    bool connectPlatformEnabledFlag = curConfig.configOld.supportParaBar.structure.connect.platform.enabled;



    supportTreeTriOut.treeId = tree->treeId;
    supportTreeTriOut.isMergeFrom = tree->isMergeFrom;
    supportTreeTriOut.isMergeTo = tree->isMergeTo;
    supportTreeTriOut.mergeToTreeId = tree->mergeToTreeId;
    supportTreeTriOut.supportTipPos = {(float)tree->supportTip.point[0],(float)tree->supportTip.point[1],(float)tree->supportTip.point[2]};
    {
        supportTreeImfOut.treeId = tree->treeId;
        supportTreeImfOut.isMergeFrom = tree->isMergeFrom;
        supportTreeImfOut.isMergeTo = tree->isMergeTo;
        supportTreeImfOut.mergeToTreeId = tree->mergeToTreeId;
        supportTreeImfOut.supportTipPos = {(float)tree->supportTip.point[0],(float)tree->supportTip.point[1],(float)tree->supportTip.point[2]};
    }
    ConeEntity coneEnt;
    SphereEntity sphereEnt;
    ConeEntityImf coneEntImf;
    SphereEntityImf sphereEntImf;

    if( !(tree->isMergeFrom && !tree->isMergeTo)) //单根支撑，或者主干中央支撑， 绘制树的下半部分，trunkUp 以下的的部分。
    {
        if(tree->isGroundTree)
        {
            for(auto& botP:tree->bottomPointVec) //底部点连接到主干底端 ,绘制底座
            {

                // if(std::abs(treeDowmBaseCircleR-bottomBaseUpR)<0.2)
                {
                    //  bottomBaseUpR = bottomBaseUpR;
                }
                if(connectPlatformEnabledFlag)
                {
                    drawCone(  treeDowmBaseCircleR,botP->point, bottomBaseUpR,tree->jointPointVec[0]->point,port,coneEnt.triGeo,isNeedDrawTri);
                    coneEnt.nodeConnect.parentNodeId1 = botP->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                    coneEnt.attibute = Ground;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = botP->nodeId;
                        coneEntImf.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                        coneEntImf.attibute = Ground;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)botP->point[0],(float)botP->point[1],(float)botP->point[2]};
                        coneEntImf.childNodeCenterP = {(float)tree->jointPointVec[0]->point[0],(float)tree->jointPointVec[0]->point[1],(float)tree->jointPointVec[0]->point[2]};
                        coneEntImf.parentNodeCircleR = treeDowmBaseCircleR;
                        coneEntImf.childNodeCircleR = bottomBaseUpR;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));

                    }
                }
                else
                {
                    drawCone(  trunckDowmCircleR,botP->point, trunckDowmCircleR,tree->jointPointVec[0]->point,port,coneEnt.triGeo,isNeedDrawTri);
                    coneEnt.nodeConnect.parentNodeId1 = botP->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                    coneEnt.attibute = Ground;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = botP->nodeId;
                        coneEntImf.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                        coneEntImf.attibute = Ground;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)botP->point[0],(float)botP->point[1],(float)botP->point[2]};
                        coneEntImf.childNodeCenterP = {(float)tree->jointPointVec[0]->point[0],(float)tree->jointPointVec[0]->point[1],(float)tree->jointPointVec[0]->point[2]};
                        coneEntImf.parentNodeCircleR = trunckDowmCircleR;
                        coneEntImf.childNodeCircleR = trunckDowmCircleR;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));

                    }
                }


            }
        }
        else //落模型上的支撑
        {
            //绘制插入深度，断点，球形接触等等
            //绘制插入的DownEmbed
            ConeAttribute coneType;
            /*
            if(isDownLinkBallContact) //下接触 顶尖球形接触
            {
                Traits::Point downPoint =  tree->bottomPointVec[0]->point;//下接触的点
                drawSphere(downPoint,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri); //downEmbedBallDiameter 是直径，但实际上需要输入的是半径

                sphereEnt.attribute = BottEmbedSphere;
                sphereEnt.nodeId = -1;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                {
                    sphereEntImf.sphereCenterP = {(float)downPoint[0],(float)downPoint[1],(float)downPoint[2]};
                    sphereEntImf.attribute =BottEmbedSphere;
                    sphereEntImf.nodeId = -1;
                    sphereEntImf.sphereCircleR = downEmbedBallDiameter*0.5f;
                    supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                }

            }
*/

            if(isDownLinkBallContact) //下接触的顶尖球形接触， 4.1.1 的小柱子样式修改需求
            {

                coneType = UpEmbed;
                if(downEmbedDistanceInPart <= downEmbedBallDiameter*0.5f)
                {
                    Traits::Point dirDownLinkTemp =  tree->jointPointVec[0]->point - tree->bottomPointVec[0]->point;
                    dirDownLinkTemp = dirDownLinkTemp.normalized();
                    Traits::Point leafNewP = tree->bottomPointVec[0]->point + dirDownLinkTemp *(downEmbedBallDiameter*0.5f - downEmbedDistanceInPart);

                    Traits::Point tipPoint =  tree->bottomPointVec[0]->point;//支撑点为中心绘制球体
                    //drawSphere(tipPoint,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    drawSphere(leafNewP,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    sphereEnt.attribute = BottEmbedSphere;
                    sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                    supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                    {
                        //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                        sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                        sphereEntImf.attribute = BottEmbedSphere;
                        sphereEntImf.nodeId = -1;
                        sphereEntImf.sphereCircleR = downEmbedBallDiameter*0.5f;
                        supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                    }
                }
                else
                {
                    Traits::Point dirDownLinkTemp = tree->bottomPointVec[0]->point - tree->jointPointVec[0]->point;
                    dirDownLinkTemp = dirDownLinkTemp.normalized();
                    Traits::Point leafNewP = tree->bottomPointVec[0]->point + dirDownLinkTemp*(downEmbedDistanceInPart - downEmbedBallDiameter*0.5f);

                    Traits::Point tipPoint =  tree->bottomPointVec[0]->point;//支撑点为中心绘制球体
                    //drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    drawSphere(leafNewP,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    sphereEnt.attribute = BottEmbedSphere;
                    sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                    supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                    {
                        //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                        sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                        sphereEntImf.attribute = BottEmbedSphere;
                        sphereEntImf.nodeId = -1;
                        sphereEntImf.sphereCircleR = downEmbedBallDiameter*0.5f;
                        supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                    }
                    { //补充插入深度的 圆柱体，衔接球体的那个小部件
                        coneType = DownEmbed;
                        Traits::Point embedNormal = dirDownLinkTemp;
                        embedNormal.normalize();
                        //Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                        Traits::Point embedEndPoint =  tree->bottomPointVec[0]->point + embedNormal*(downEmbedDistanceInPart - downEmbedBallDiameter*0.5f);

                        drawCone(  supportDownLinkDownCircleR,tree->bottomPointVec[0]->point,downEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo,isNeedDrawTri);
                        coneEnt.nodeConnect.parentNodeId1 = -1; //没有为 embed 控件分配nodeid
                        coneEnt.nodeConnect.childNodeId2 =  tree->bottomPointVec[0]->nodeId;
                        coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                        supportTreeTriOut.cones.push_back(std::move(coneEnt));
                        {
                            coneEntImf.nodeConnect.parentNodeId1 = -1;
                            coneEntImf.nodeConnect.childNodeId2  = tree->bottomPointVec[0]->nodeId;
                            coneEntImf.attibute = coneType;
                            coneEntImf.mEdgeNum = port;
                            coneEntImf.parentNodeCenterP = {(float)embedEndPoint[0],(float)embedEndPoint[1],(float)embedEndPoint[2]};
                            coneEntImf.childNodeCenterP = {(float)tree->bottomPointVec[0]->point[0],(float)tree->bottomPointVec[0]->point[1],(float)tree->bottomPointVec[0]->point[2]};
                            coneEntImf.parentNodeCircleR = downEmbedWidthInPart/2;
                            coneEntImf.childNodeCircleR = supportDownLinkDownCircleR  ;
                            supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                        }

                    }
                }


            }

            else //无球形接触，就正常的插入深度  ,底部插入深度的自适应设置处理不完善，后续需要补充
            {
                coneType = DownEmbed;
                Traits::Point normal = tree->jointPointVec[0]->point - tree->bottomPointVec[0]->point;
                normal = normal.normalize();
                Traits::Point downEmbedEndPoint =  tree->bottomPointVec[0]->point - normal*downEmbedDistanceInPart;
                drawCone(  downEmbedWidthInPart/2,downEmbedEndPoint,supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, port,coneEnt.triGeo,isNeedDrawTri);
                coneEnt.nodeConnect.parentNodeId1 = -1;//没有为 embed 控件分配nodeid ，
                coneEnt.nodeConnect.childNodeId2 = tree->bottomPointVec[0]->nodeId;
                coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                supportTreeTriOut.cones.push_back(std::move(coneEnt));
                {
                    coneEntImf.nodeConnect.parentNodeId1 = -1;
                    coneEntImf.nodeConnect.childNodeId2 = tree->bottomPointVec[0]->nodeId;
                    coneEntImf.attibute = coneType;
                    coneEntImf.mEdgeNum = port;
                    coneEntImf.parentNodeCenterP = {(float)downEmbedEndPoint[0],(float)downEmbedEndPoint[1],(float)downEmbedEndPoint[2]};
                    coneEntImf.childNodeCenterP = {(float)tree->bottomPointVec[0]->point[0],(float)tree->bottomPointVec[0]->point[1],(float)tree->bottomPointVec[0]->point[2]};
                    coneEntImf.parentNodeCircleR = downEmbedWidthInPart/2;
                    coneEntImf.childNodeCircleR = supportDownLinkDownCircleR;
                    supportTreeImfOut.cones.push_back(std::move(coneEntImf));

                }

            }
            //绘制 DownLink
            drawCone(  supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, trunckDowmCircleR,tree->jointPointVec[0]->point,port,coneEnt.triGeo,isNeedDrawTri);
            coneEnt.nodeConnect.parentNodeId1 = tree->bottomPointVec[0]->nodeId;
            coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
            coneEnt.attibute = DownLink;
            supportTreeTriOut.cones.push_back(std::move(coneEnt));
            {
                coneEntImf.nodeConnect.parentNodeId1 = tree->bottomPointVec[0]->nodeId;;
                coneEntImf.nodeConnect.childNodeId2  = tree->jointPointVec[0]->nodeId;
                coneEntImf.attibute = DownLink;
                coneEntImf.mEdgeNum = port;
                coneEntImf.parentNodeCenterP = {(float)tree->bottomPointVec[0]->point[0],(float)tree->bottomPointVec[0]->point[1],(float)tree->bottomPointVec[0]->point[2]};
                coneEntImf.childNodeCenterP = {(float)tree->jointPointVec[0]->point[0],(float)tree->jointPointVec[0]->point[1],(float)tree->jointPointVec[0]->point[2]};
                coneEntImf.parentNodeCircleR = supportDownLinkDownCircleR;
                coneEntImf.childNodeCircleR = trunckDowmCircleR;
                supportTreeImfOut.cones.push_back(std::move(coneEntImf));

            }



        }
        if(!tree->isGroundTree)
        {
            //绘制trunckDown 位置处的关节球
            Traits::Point trunckDownPoint =  tree->jointPointVec[0]->point;//下接触的点
            // drawSphere(trunckDownPoint,trunckDowmCircleR*sphereScale,sphereEnt.triGeo);

            Traits::Point fn1 = trunckDownPoint - tree->bottomPointVec[0]->point;
            fn1 = fn1.normalize();
            Traits::Point fn2 = trunckDownPoint - tree->stickNode->point;
            fn2 = fn2.normalize();
            float radius1 = trunckDowmCircleR;
            float radius2 = trunckDowmCircleR;
            Traits::Point center = trunckDownPoint;
            drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);

            sphereEnt.attribute = TrunckDownSphere;
            sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
            supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
            {
                sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                sphereEntImf.attribute = TrunckDownSphere;
                sphereEntImf.nodeId = tree->jointPointVec[0]->nodeId;
                sphereEntImf.sphereCircleR = radius1;
                supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
            }
        }



        //绘制主干
        auto& upJoint = tree->stickNode;
        auto& downJoint = tree->jointPointVec[0];
        drawCone(  trunckDowmCircleR,downJoint->point,trunckUpCircleR,upJoint->point, port,coneEnt.triGeo,isNeedDrawTri);
        coneEnt.nodeConnect.parentNodeId1 = downJoint->nodeId;
        coneEnt.nodeConnect.childNodeId2 = upJoint->nodeId;
        coneEnt.attibute = Trunk;
        supportTreeTriOut.cones.push_back(std::move(coneEnt));
        {
            coneEntImf.nodeConnect.parentNodeId1 = downJoint->nodeId;
            coneEntImf.nodeConnect.childNodeId2  = upJoint->nodeId;
            coneEntImf.attibute = Trunk;
            coneEntImf.mEdgeNum = port;
            coneEntImf.parentNodeCenterP = {(float)downJoint->point[0],(float)downJoint->point[1],(float)downJoint->point[2]};
            coneEntImf.childNodeCenterP = {(float)upJoint->point[0],(float)upJoint->point[1],(float)upJoint->point[2]};
            coneEntImf.parentNodeCircleR = trunckDowmCircleR;
            coneEntImf.childNodeCircleR = trunckUpCircleR;
            supportTreeImfOut.cones.push_back(std::move(coneEntImf));

        }

        //绘制trunckUp 位置处的关节球 ,最好确定是否存在拐弯，拐弯才绘制关节球

        Traits::Point trunckUpPoint =  tree->stickNode->point;//下接触的点
        //drawSphere(trunckUpPoint,trunckUpCircleR*sphereScale,sphereEnt.triGeo);

        if(!(tree->isMergeFrom&&!tree->isMergeTo)) //除了归并树中 from 树不用绘制这个sphere，其他情况都需要绘制这个sphere,但需要保证一个归并树只会在 trunckUP位置绘制一个sphere
        { //哪怕中央支撑树是halfTree,也照样绘制trunckUp 位置处的 sphere，halftree 不会绘制trunckUP以上的部分
            Traits::Point fn1 = trunckUpPoint - tree->jointPointVec[0]->point;
            fn1 = fn1.normalize();
            Traits::Point fn2 = trunckUpPoint - tree->stickNode->childNodeList[0]->point;
            fn2 = fn2.normalize();
            float radius1 = trunckUpCircleR;
            float radius2 = trunckUpCircleR;
            Traits::Point center = trunckUpPoint;
            drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);// trunckUp 位置处的关节球，中央支撑树绘制一个即可

            sphereEnt.attribute = TrunckUpSphere;
            //sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
            sphereEnt.nodeId = tree->stickNode->nodeId;
            supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
            {
                sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                sphereEntImf.attribute = TrunckUpSphere;
                sphereEntImf.nodeId = tree->stickNode->nodeId;
                sphereEntImf.sphereCircleR = radius1;
                supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
            }
        }


    }

    if(!tree->isHalfTree) //不是半树，只有trunkUP以下的部分则为半树，有下半部分没有上半部分， 此处表示存在上半部分的树，则绘制上半部分
    {
        Traits::Point dirUpLinkTemp;
        std::set<NodeMy*> drawNodeSet;
        drawNodeSet.insert(tree->stickNode);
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
                    ConeAttribute coneType;
                    Traits::Point parentNodeCenterP;
                    Traits::Point childNodeCenterP;
                    float parentNodeCircleR;
                    float childNodeCircleR;
                    if(curNode->attr == STICK_NODE) //多层树枝stick时会出现这类节点,  这段逻辑因为目前不会运行到此处，所以没有管理此处代码
                    {
                        coneType = Stick;
                        drawCone( supportStickDownCircleR,curNode->point, supportStickUpCircleR,childNode->point,port,coneEnt.triGeo,isNeedDrawTri);
                        {
                            parentNodeCenterP = curNode->point;
                            childNodeCenterP = childNode->point;
                            parentNodeCircleR = supportStickDownCircleR;
                            childNodeCircleR = supportStickUpCircleR;
                        }
                        Traits::Point curPoint =  curNode->point;//Stick关节球
                        //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                        Traits::Point fn1 = curNode->point - curNode->pre->point;
                        fn1 = fn1.normalize();
                        Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                        fn2 = fn2.normalize();
                        float radius1 = supportStickDownCircleR;
                        float radius2 = supportStickDownCircleR;
                        Traits::Point center = curNode->point;
                        drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);//stick与stick之间的关节

                        sphereEnt.attribute = StickSphere;
                        sphereEnt.nodeId = curNode->nodeId;
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                            sphereEntImf.attribute = StickSphere;
                            sphereEntImf.nodeId = curNode->nodeId;
                            sphereEntImf.sphereCircleR = radius1;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }

                    }
                    else if(curNode->attr == LINK_NODE) //curNode的preNode一定是 stickNode，因为没有stick的话则是 trunckUpNode 直接连接到leafNode
                    {
                        coneType = UpLink;
                        if(isUpLinkBallContact &&(upEmbedDistanceInPart <= upEmbedBallDiameter*0.5f) ) //插入深度小于球体半径
                        {
                            Traits::Point dirTemp = curNode->point - childNode->point;
                            dirTemp = dirTemp.normalized();
                            dirUpLinkTemp = dirTemp;
                            Traits::Point leafNewP = childNode->point + dirTemp*(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);
                            drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,leafNewP,port,coneEnt.triGeo,isNeedDrawTri);
                            {
                                parentNodeCenterP = curNode->point;
                                childNodeCenterP = leafNewP;
                                parentNodeCircleR = supportUpLinkDownCircleR;
                                childNodeCircleR = supportUpLinkUpCircleR;
                            }
                        }
                        else
                        {
                            drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point,port,coneEnt.triGeo,isNeedDrawTri);
                            {
                                parentNodeCenterP = curNode->point;
                                childNodeCenterP = childNode->point;
                                parentNodeCircleR = supportUpLinkDownCircleR;
                                childNodeCircleR = supportUpLinkUpCircleR;
                            }
                        }

                        Traits::Point curPoint =  curNode->point;//link底部的关节球
                        //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                        Traits::Point fn1 = curNode->point - curNode->pre->point;
                        fn1 = fn1.normalize();
                        Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                        fn2 = fn2.normalize();
                        float radius1 = supportUpLinkDownCircleR;
                        float radius2 = supportUpLinkDownCircleR;
                        Traits::Point center = curNode->point;
                        drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);// stick与 link 之间的关节

                        sphereEnt.attribute = StickToLinkSphere;
                        sphereEnt.nodeId = curNode->nodeId;
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                            sphereEntImf.attribute = StickToLinkSphere;
                            sphereEntImf.nodeId = curNode->nodeId;
                            sphereEntImf.sphereCircleR = radius1;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }

                    }
                    else if(curNode->attr == TRUNCK_UP_NODE) //绘制树枝
                    {
                        if(childNode->attr == LEAF_NODE ) // TRUNCK_UP_NODE 可以连接 STICK_NODE（多层树枝），或者 LINK_NODE（一层树枝），或者 LEAF_NODE（没有树枝，直接link末端与TRUNCK_UP_NODE重合 ）
                        {
                            coneType = UpLink;

                            if(isUpLinkBallContact &&(upEmbedDistanceInPart <= upEmbedBallDiameter*0.5f) ) //插入深度小于球体半径
                            {
                                Traits::Point dirTemp = curNode->point - childNode->point;
                                dirTemp = dirTemp.normalized();
                                dirUpLinkTemp = dirTemp;
                                Traits::Point leafNewP = childNode->point + dirTemp*(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);
                                //drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point, port,coneEnt.triGeo,isNeedDrawTri);
                                drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,leafNewP, port,coneEnt.triGeo,isNeedDrawTri);
                                {
                                    parentNodeCenterP = curNode->point;
                                    //childNodeCenterP = childNode->point;
                                    childNodeCenterP = leafNewP;
                                    parentNodeCircleR = supportUpLinkDownCircleR;
                                    childNodeCircleR = supportUpLinkUpCircleR;
                                }
                                //此处要出现拐弯才需要绘制关节球 ,此处在 trunck 绘制过程中已经绘制，不需要重复绘制
                                // Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                                // drawSphere(curPoint,supportUpLinkDownCircleR,sphereEnt.triGeo);
                                // sphereEnt.attribute = TrunckToLinkSphere;
                                // sphereEnt.nodeId = curNode->nodeId;
                                //  supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                            }
                            else
                            {
                                Traits::Point dirTemp = curNode->point - childNode->point;
                                dirTemp = dirTemp.normalized();
                                Traits::Point leafNewP = childNode->point + dirTemp*(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);
                                drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point, port,coneEnt.triGeo,isNeedDrawTri);
                                {
                                    parentNodeCenterP = curNode->point;
                                    childNodeCenterP = childNode->point;
                                    parentNodeCircleR = supportUpLinkDownCircleR;
                                    childNodeCircleR = supportUpLinkUpCircleR;
                                }
                                //此处要出现拐弯才需要绘制关节球 ,此处在 trunck 绘制过程中已经绘制，不需要重复绘制
                                // Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                                // drawSphere(curPoint,supportUpLinkDownCircleR,sphereEnt.triGeo);
                                // sphereEnt.attribute = TrunckToLinkSphere;
                                // sphereEnt.nodeId = curNode->nodeId;
                                //  supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                            }



                        }
                        else
                        {

                            coneType = Stick;
                            drawCone(  supportStickDownCircleR,curNode->point,supportStickUpCircleR,childNode->point, port,coneEnt.triGeo,isNeedDrawTri);
                            {
                                parentNodeCenterP = curNode->point;
                                childNodeCenterP = childNode->point;
                                parentNodeCircleR = supportStickDownCircleR;
                                childNodeCircleR = supportStickUpCircleR;
                            }
                            //此处要出现拐弯才需要绘制关节球
                            Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                            //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                            /* //trunckUp 与 stick 之间的 sphere 已经绘制，不用重复绘制
                            Traits::Point fn1 = curNode->point - tree->jointPointVec[0]->point;
                            fn1 = fn1.normalize();
                            Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                            fn2 = fn2.normalize();
                            float radius1 = trunckUpCircleR;
                            float radius2 = trunckUpCircleR;
                            Traits::Point center = curNode->point;
                            drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo);
                            sphereEnt.attribute = TrunckUpSphere;
                            sphereEnt.nodeId = curNode->nodeId;
                            supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                            */
                        }
                    }
                    coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = childNode->nodeId;
                    coneEnt.attibute = coneType;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = curNode->nodeId;
                        coneEntImf.nodeConnect.childNodeId2  = childNode->nodeId;
                        coneEntImf.attibute = coneType;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)parentNodeCenterP[0],(float)parentNodeCenterP[1],(float)parentNodeCenterP[2]};
                        coneEntImf.childNodeCenterP = {(float)childNodeCenterP[0],(float)childNodeCenterP[1],(float)childNodeCenterP[2]};
                        coneEntImf.parentNodeCircleR = parentNodeCircleR;
                        coneEntImf.childNodeCircleR = childNodeCircleR;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                    }

                }
            }
            else //绘制插入深度，断点，球形接触  等等
            {
                if(tree->isReinForceSingleTree) //单根加强树，不需要绘制插入深度组件
                {
                    continue;
                }
                ConeAttribute coneType;
                if(isUpLinkBallContact) //顶尖球形接触
                {

                    coneType = UpEmbed;
                    if(upEmbedDistanceInPart <= upEmbedBallDiameter*0.5f)
                    {
                        Traits::Point dirTemp = curNode->pre->point - curNode->point;
                        dirTemp = dirTemp.normalized();
                        Traits::Point leafNewP = curNode->point + dirUpLinkTemp *(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);

                        Traits::Point tipPoint =  curNode->point;//支撑点为中心绘制球体
                        //drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        drawSphere(leafNewP,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        sphereEnt.attribute = TopEmbedSphere;
                        sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                            sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                            sphereEntImf.attribute = TopEmbedSphere;
                            sphereEntImf.nodeId = -1;
                            sphereEntImf.sphereCircleR = upEmbedBallDiameter*0.5f;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }
                    }
                    else
                    {
                        Traits::Point dirTemp = curNode->point - curNode->pre->point;
                        dirTemp = dirTemp.normalized();
                        Traits::Point leafNewP = curNode->point + dirTemp*(upEmbedDistanceInPart - upEmbedBallDiameter*0.5f);

                        Traits::Point tipPoint =  curNode->point;//支撑点为中心绘制球体
                        //drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        drawSphere(leafNewP,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        sphereEnt.attribute = TopEmbedSphere;
                        sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                            sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                            sphereEntImf.attribute = TopEmbedSphere;
                            sphereEntImf.nodeId = -1;
                            sphereEntImf.sphereCircleR = upEmbedBallDiameter*0.5f;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }
                        { //补充插入深度的 圆柱体，衔接球体的那个小部件
                            coneType = UpEmbed;
                            Traits::Point embedNormal = curNode->pre->point - curNode->point;
                            embedNormal.normalize();
                            //Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                            Traits::Point embedEndPoint =  curNode->point - embedNormal*(upEmbedDistanceInPart - upEmbedBallDiameter*0.5f);

                            drawCone(  supportUpLinkUpCircleR,curNode->point,upEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo,isNeedDrawTri);
                            coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                            coneEnt.nodeConnect.childNodeId2 = -1; //没有为 embed 控件分配nodeid ，
                            coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                            supportTreeTriOut.cones.push_back(std::move(coneEnt));
                            {
                                coneEntImf.nodeConnect.parentNodeId1 = curNode->nodeId;
                                coneEntImf.nodeConnect.childNodeId2  = -1;
                                coneEntImf.attibute = coneType;
                                coneEntImf.mEdgeNum = port;
                                coneEntImf.parentNodeCenterP = {(float)curNode->point[0],(float)curNode->point[1],(float)curNode->point[2]};
                                coneEntImf.childNodeCenterP = {(float)embedEndPoint[0],(float)embedEndPoint[1],(float)embedEndPoint[2]};
                                coneEntImf.parentNodeCircleR = supportUpLinkUpCircleR;
                                coneEntImf.childNodeCircleR = upEmbedWidthInPart/2;
                                supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                            }

                        }
                    }


                }
                else //无球形接触，就正常的插入深度
                {
                    coneType = UpEmbed;
                    Traits::Point embedNormal = curNode->pre->point - curNode->point;
                    embedNormal.normalize();
                    //Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                    Traits::Point embedEndPoint =  curNode->point - embedNormal*upEmbedDistanceInPart;

                    drawCone(  supportUpLinkUpCircleR,curNode->point,upEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo,isNeedDrawTri);
                    coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = -1; //没有为 embed 控件分配nodeid ，
                    coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = curNode->nodeId;
                        coneEntImf.nodeConnect.childNodeId2  = -1;
                        coneEntImf.attibute = coneType;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)curNode->point[0],(float)curNode->point[1],(float)curNode->point[2]};
                        coneEntImf.childNodeCenterP = {(float)embedEndPoint[0],(float)embedEndPoint[1],(float)embedEndPoint[2]};
                        coneEntImf.parentNodeCircleR = supportUpLinkUpCircleR;
                        coneEntImf.childNodeCircleR = upEmbedWidthInPart/2;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                    }

                }
            }

        }

    }


    return true;
}

bool TreeSupportDrawHelper::drawTreeUpdate(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut,TreeEntityImf& supportTreeImfOut, bool isNeedDrawTri)
{

    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    const TreeSupportConfigG& curConfig  = TreeSupportConfigHelper::getChildConfig(tree->configId);

    int &port = para.port;
    float& supportStickUpCircleR = para.supportStickUpCircleR;
    float &supportStickDownCircleR = para.supportStickDownCircleR;
    float &upEmbedWidthInPart = para.upEmbedWidthInPart; //上方嵌入体的顶部的宽度
    float &upEmbedDistanceInPart = para.upEmbedDistanceInPart; //上方嵌入体的顶部的插入深度
    float &upLinkLength = para.upLinkLength ; //绘制中使用支撑点到uplink的底部点的距离即可
    float &downEmbedWidthInPart = para.downEmbedWidthInPart;
    float &downEmbedDistanceInPart = para.downEmbedDistanceInPart ;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    float &supportUpLinkUpCircleR = para.supportUpLinkUpCircleR ;
    float &supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleRFromSet ;
    float &supportUpLinkDownCircleR  = para.supportUpLinkDownCircleR ; //此处数值衔接stick 的上方宽度，需要修改
    float &supportDownLinkUpCircleR = para.supportDownLinkUpCircleR ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    float &supportDownLinkLen = para.supportDownLinkLen ;

    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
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

    float sphereScale = 0.01;


    bool connectPlatformEnabledFlag = curConfig.configOld.supportParaBar.structure.connect.platform.enabled;

    float trunckLen = Math3DHelper::distance(tree->jointPointVec[0]->point,tree->stickNode->point);
    bool isOnLineTree = trunckLen<1e-2 ? true:false;

    supportTreeTriOut.treeId = tree->treeId;
    supportTreeTriOut.isMergeFrom = tree->isMergeFrom;
    supportTreeTriOut.isMergeTo = tree->isMergeTo;
    supportTreeTriOut.mergeToTreeId = tree->mergeToTreeId;
    supportTreeTriOut.supportTipPos = {(float)tree->supportTip.point[0],(float)tree->supportTip.point[1],(float)tree->supportTip.point[2]};
    {
        supportTreeImfOut.treeId = tree->treeId;
        supportTreeImfOut.isMergeFrom = tree->isMergeFrom;
        supportTreeImfOut.isMergeTo = tree->isMergeTo;
        supportTreeImfOut.mergeToTreeId = tree->mergeToTreeId;
        supportTreeImfOut.supportTipPos = {(float)tree->supportTip.point[0],(float)tree->supportTip.point[1],(float)tree->supportTip.point[2]};
    }
    ConeEntity coneEnt;
    SphereEntity sphereEnt;
    ConeEntityImf coneEntImf;
    SphereEntityImf sphereEntImf;

    if( !(tree->isMergeFrom && !tree->isMergeTo)) //单根支撑，或者主干中央支撑， 绘制树的下半部分，trunkUp 以下的的部分。
    {
        if(tree->isGroundTree)
        {
            for(auto& botP:tree->bottomPointVec) //底部点连接到主干底端 ,绘制底座
            {

                // if(std::abs(treeDowmBaseCircleR-bottomBaseUpR)<0.2)
                {
                    //  bottomBaseUpR = bottomBaseUpR;
                }
                if(connectPlatformEnabledFlag)
                {
                    drawCone(  treeDowmBaseCircleR,botP->point, bottomBaseUpR,tree->jointPointVec[0]->point,port,coneEnt.triGeo,isNeedDrawTri);
                    coneEnt.nodeConnect.parentNodeId1 = botP->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                    coneEnt.attibute = Ground;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = botP->nodeId;
                        coneEntImf.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                        coneEntImf.attibute = Ground;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)botP->point[0],(float)botP->point[1],(float)botP->point[2]};
                        coneEntImf.childNodeCenterP = {(float)tree->jointPointVec[0]->point[0],(float)tree->jointPointVec[0]->point[1],(float)tree->jointPointVec[0]->point[2]};
                        coneEntImf.parentNodeCircleR = treeDowmBaseCircleR;
                        coneEntImf.childNodeCircleR = bottomBaseUpR;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));

                    }
                }
                else
                {
                    drawCone(  trunckDowmCircleR,botP->point, trunckDowmCircleR,tree->jointPointVec[0]->point,port,coneEnt.triGeo,isNeedDrawTri);
                    coneEnt.nodeConnect.parentNodeId1 = botP->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                    coneEnt.attibute = Ground;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = botP->nodeId;
                        coneEntImf.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                        coneEntImf.attibute = Ground;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)botP->point[0],(float)botP->point[1],(float)botP->point[2]};
                        coneEntImf.childNodeCenterP = {(float)tree->jointPointVec[0]->point[0],(float)tree->jointPointVec[0]->point[1],(float)tree->jointPointVec[0]->point[2]};
                        coneEntImf.parentNodeCircleR = trunckDowmCircleR;
                        coneEntImf.childNodeCircleR = trunckDowmCircleR;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));

                    }
                }


            }
        }
        else //落模型上的支撑
        {
            //绘制插入深度，断点，球形接触等等
            //绘制插入的DownEmbed
            ConeAttribute coneType;
            /*
            if(isDownLinkBallContact) //下接触 顶尖球形接触
            {
                Traits::Point downPoint =  tree->bottomPointVec[0]->point;//下接触的点
                drawSphere(downPoint,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri); //downEmbedBallDiameter 是直径，但实际上需要输入的是半径

                sphereEnt.attribute = BottEmbedSphere;
                sphereEnt.nodeId = -1;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                {
                    sphereEntImf.sphereCenterP = {(float)downPoint[0],(float)downPoint[1],(float)downPoint[2]};
                    sphereEntImf.attribute =BottEmbedSphere;
                    sphereEntImf.nodeId = -1;
                    sphereEntImf.sphereCircleR = downEmbedBallDiameter*0.5f;
                    supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                }

            }
*/

            if(isDownLinkBallContact) //下接触的顶尖球形接触， 4.1.1 的小柱子样式修改需求
            {

                coneType = UpEmbed;
                if(downEmbedDistanceInPart <= downEmbedBallDiameter*0.5f)
                {
                    Traits::Point dirDownLinkTemp =  tree->jointPointVec[0]->point - tree->bottomPointVec[0]->point;
                    dirDownLinkTemp = dirDownLinkTemp.normalized();
                    Traits::Point leafNewP = tree->bottomPointVec[0]->point + dirDownLinkTemp *(downEmbedBallDiameter*0.5f - downEmbedDistanceInPart);

                    Traits::Point tipPoint =  tree->bottomPointVec[0]->point;//支撑点为中心绘制球体
                    //drawSphere(tipPoint,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    drawSphere(leafNewP,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    sphereEnt.attribute = BottEmbedSphere;
                    sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                    supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                    {
                        //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                        sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                        sphereEntImf.attribute = BottEmbedSphere;
                        sphereEntImf.nodeId = -1;
                        sphereEntImf.sphereCircleR = downEmbedBallDiameter*0.5f;
                        supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                    }
                }
                else
                {
                    Traits::Point dirDownLinkTemp = tree->bottomPointVec[0]->point - tree->jointPointVec[0]->point;
                    dirDownLinkTemp = dirDownLinkTemp.normalized();
                    Traits::Point leafNewP = tree->bottomPointVec[0]->point + dirDownLinkTemp*(downEmbedDistanceInPart - downEmbedBallDiameter*0.5f);

                    Traits::Point tipPoint =  tree->bottomPointVec[0]->point;//支撑点为中心绘制球体
                    //drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    drawSphere(leafNewP,downEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                    sphereEnt.attribute = BottEmbedSphere;
                    sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                    supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                    {
                        //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                        sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                        sphereEntImf.attribute = BottEmbedSphere;
                        sphereEntImf.nodeId = -1;
                        sphereEntImf.sphereCircleR = downEmbedBallDiameter*0.5f;
                        supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                    }
                    { //补充插入深度的 圆柱体，衔接球体的那个小部件
                        coneType = DownEmbed;
                        Traits::Point embedNormal = dirDownLinkTemp;
                        embedNormal.normalize();
                        //Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                        Traits::Point embedEndPoint =  tree->bottomPointVec[0]->point + embedNormal*(downEmbedDistanceInPart - downEmbedBallDiameter*0.5f);

                        drawCone(  supportDownLinkDownCircleR,tree->bottomPointVec[0]->point,downEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo,isNeedDrawTri);
                        coneEnt.nodeConnect.parentNodeId1 = -1; //没有为 embed 控件分配nodeid
                        coneEnt.nodeConnect.childNodeId2 =  tree->bottomPointVec[0]->nodeId;
                        coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                        supportTreeTriOut.cones.push_back(std::move(coneEnt));
                        {
                            coneEntImf.nodeConnect.parentNodeId1 = -1;
                            coneEntImf.nodeConnect.childNodeId2  = tree->bottomPointVec[0]->nodeId;
                            coneEntImf.attibute = coneType;
                            coneEntImf.mEdgeNum = port;
                            coneEntImf.parentNodeCenterP = {(float)embedEndPoint[0],(float)embedEndPoint[1],(float)embedEndPoint[2]};
                            coneEntImf.childNodeCenterP = {(float)tree->bottomPointVec[0]->point[0],(float)tree->bottomPointVec[0]->point[1],(float)tree->bottomPointVec[0]->point[2]};
                            coneEntImf.parentNodeCircleR = downEmbedWidthInPart/2;
                            coneEntImf.childNodeCircleR = supportDownLinkDownCircleR  ;
                            supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                        }

                    }
                }


            }

            else //无球形接触，就正常的插入深度  ,底部插入深度的自适应设置处理不完善，后续需要补充
            {
                coneType = DownEmbed;
                Traits::Point normal = tree->jointPointVec[0]->point - tree->bottomPointVec[0]->point;
                normal = normal.normalize();
                Traits::Point downEmbedEndPoint =  tree->bottomPointVec[0]->point - normal*downEmbedDistanceInPart;
                drawCone(  downEmbedWidthInPart/2,downEmbedEndPoint,supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, port,coneEnt.triGeo,isNeedDrawTri);
                coneEnt.nodeConnect.parentNodeId1 = -1;//没有为 embed 控件分配nodeid ，
                coneEnt.nodeConnect.childNodeId2 = tree->bottomPointVec[0]->nodeId;
                coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                supportTreeTriOut.cones.push_back(std::move(coneEnt));
                {
                    coneEntImf.nodeConnect.parentNodeId1 = -1;
                    coneEntImf.nodeConnect.childNodeId2 = tree->bottomPointVec[0]->nodeId;
                    coneEntImf.attibute = coneType;
                    coneEntImf.mEdgeNum = port;
                    coneEntImf.parentNodeCenterP = {(float)downEmbedEndPoint[0],(float)downEmbedEndPoint[1],(float)downEmbedEndPoint[2]};
                    coneEntImf.childNodeCenterP = {(float)tree->bottomPointVec[0]->point[0],(float)tree->bottomPointVec[0]->point[1],(float)tree->bottomPointVec[0]->point[2]};
                    coneEntImf.parentNodeCircleR = downEmbedWidthInPart/2;
                    coneEntImf.childNodeCircleR = supportDownLinkDownCircleR;
                    supportTreeImfOut.cones.push_back(std::move(coneEntImf));

                }

            }
            //绘制 DownLink
            drawCone(  supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, trunckDowmCircleR,tree->jointPointVec[0]->point,port,coneEnt.triGeo,isNeedDrawTri);
            coneEnt.nodeConnect.parentNodeId1 = tree->bottomPointVec[0]->nodeId;
            coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
            coneEnt.attibute = DownLink;
            supportTreeTriOut.cones.push_back(std::move(coneEnt));
            {
                coneEntImf.nodeConnect.parentNodeId1 = tree->bottomPointVec[0]->nodeId;;
                coneEntImf.nodeConnect.childNodeId2  = tree->jointPointVec[0]->nodeId;
                coneEntImf.attibute = DownLink;
                coneEntImf.mEdgeNum = port;
                coneEntImf.parentNodeCenterP = {(float)tree->bottomPointVec[0]->point[0],(float)tree->bottomPointVec[0]->point[1],(float)tree->bottomPointVec[0]->point[2]};
                coneEntImf.childNodeCenterP = {(float)tree->jointPointVec[0]->point[0],(float)tree->jointPointVec[0]->point[1],(float)tree->jointPointVec[0]->point[2]};
                coneEntImf.parentNodeCircleR = supportDownLinkDownCircleR;
                coneEntImf.childNodeCircleR = trunckDowmCircleR;
                supportTreeImfOut.cones.push_back(std::move(coneEntImf));

            }



        }
        if(!tree->isGroundTree)
        {
            if(tree->treeChildAttr != RETROGRADE_LINE || false) //一截小柱子不用绘制trunckdown 关节球
            {
                //绘制trunckDown 位置处的关节球
                Traits::Point trunckDownPoint =  tree->jointPointVec[0]->point;//下接触的点
                // drawSphere(trunckDownPoint,trunckDowmCircleR*sphereScale,sphereEnt.triGeo);

                Traits::Point fn1 = trunckDownPoint - tree->bottomPointVec[0]->point;
                fn1 = fn1.normalize();
                Traits::Point fn2 = trunckDownPoint - tree->stickNode->point;
                fn2 = fn2.normalize();
                float radius1 = trunckDowmCircleR;
                float radius2 = trunckDowmCircleR;
                Traits::Point center = trunckDownPoint;
                drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);

                sphereEnt.attribute = TrunckDownSphere;
                sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                {
                    sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                    sphereEntImf.attribute = TrunckDownSphere;
                    sphereEntImf.nodeId = tree->jointPointVec[0]->nodeId;
                    sphereEntImf.sphereCircleR = radius1;
                    supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                }
            }

        }



        //绘制主干
        auto& upJoint = tree->stickNode;
        auto& downJoint = tree->jointPointVec[0];
        Traits::Point trunckUpPont = upJoint->point;
         Traits::Point trunckDownPont = downJoint->point;
        if(isOnLineTree) //此处
        {
             trunckUpPont[2] += 1e-2;
        }

        drawCone(  trunckDowmCircleR,trunckDownPont,trunckUpCircleR,trunckUpPont, port,coneEnt.triGeo,isNeedDrawTri);
        coneEnt.nodeConnect.parentNodeId1 = downJoint->nodeId;
        coneEnt.nodeConnect.childNodeId2 = upJoint->nodeId;
        coneEnt.attibute = Trunk;
        supportTreeTriOut.cones.push_back(std::move(coneEnt));
        {
            coneEntImf.nodeConnect.parentNodeId1 = downJoint->nodeId;
            coneEntImf.nodeConnect.childNodeId2  = upJoint->nodeId;
            coneEntImf.attibute = Trunk;
            coneEntImf.mEdgeNum = port;
            coneEntImf.parentNodeCenterP = {(float)trunckDownPont[0],(float)trunckDownPont[1],(float)trunckDownPont[2]};
            coneEntImf.childNodeCenterP = {(float)trunckUpPont[0],(float)trunckUpPont[1],(float)trunckUpPont[2]};
            coneEntImf.parentNodeCircleR = trunckDowmCircleR;
            coneEntImf.childNodeCircleR = trunckUpCircleR;
            supportTreeImfOut.cones.push_back(std::move(coneEntImf));

        }

        //绘制trunckUp 位置处的关节球 ,最好确定是否存在拐弯，拐弯才绘制关节球

        Traits::Point trunckUpPoint =  tree->stickNode->point;//下接触的点
        //drawSphere(trunckUpPoint,trunckUpCircleR*sphereScale,sphereEnt.triGeo);

        if(!(tree->isMergeFrom&&!tree->isMergeTo)) //除了归并树中 from 树不用绘制这个sphere，其他情况都需要绘制这个sphere,但需要保证一个归并树只会在 trunckUP位置绘制一个sphere
        { //哪怕中央支撑树是halfTree,也照样绘制trunckUp 位置处的 sphere，halftree 不会绘制trunckUP以上的部分
             if(tree->treeChildAttr != RETROGRADE_LINE || false) //一截小柱子不用绘制trunckup 关节球
             {
                 Traits::Point fn1 = trunckUpPoint - tree->jointPointVec[0]->point;
                 fn1 = fn1.normalize();
                 Traits::Point fn2 = trunckUpPoint - tree->stickNode->childNodeList[0]->point;
                 fn2 = fn2.normalize();
                 float radius1 = trunckUpCircleR;
                 float radius2 = trunckUpCircleR;
                 Traits::Point center = trunckUpPoint;
                 drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);// trunckUp 位置处的关节球，中央支撑树绘制一个即可

                 sphereEnt.attribute = TrunckUpSphere;
                 //sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
                 sphereEnt.nodeId = tree->stickNode->nodeId;
                 supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                 {
                     sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                     sphereEntImf.attribute = TrunckUpSphere;
                     sphereEntImf.nodeId = tree->stickNode->nodeId;
                     sphereEntImf.sphereCircleR = radius1;
                     supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                 }
             }

        }


    }

    if(!tree->isHalfTree) //不是半树，只有trunkUP以下的部分则为半树，有下半部分没有上半部分， 此处表示存在上半部分的树，则绘制上半部分
    {
        Traits::Point dirUpLinkTemp;
        std::set<NodeMy*> drawNodeSet;
        drawNodeSet.insert(tree->stickNode);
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
                    ConeAttribute coneType;
                    Traits::Point parentNodeCenterP;
                    Traits::Point childNodeCenterP;
                    float parentNodeCircleR;
                    float childNodeCircleR;
                    if(curNode->attr == STICK_NODE) //多层树枝stick时会出现这类节点,  这段逻辑因为目前不会运行到此处，所以没有管理此处代码
                    {
                        coneType = Stick;
                        drawCone( supportStickDownCircleR,curNode->point, supportStickUpCircleR,childNode->point,port,coneEnt.triGeo,isNeedDrawTri);
                        {
                            parentNodeCenterP = curNode->point;
                            childNodeCenterP = childNode->point;
                            parentNodeCircleR = supportStickDownCircleR;
                            childNodeCircleR = supportStickUpCircleR;
                        }
                        Traits::Point curPoint =  curNode->point;//Stick关节球
                        //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                        Traits::Point fn1 = curNode->point - curNode->pre->point;
                        fn1 = fn1.normalize();
                        Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                        fn2 = fn2.normalize();
                        float radius1 = supportStickDownCircleR;
                        float radius2 = supportStickDownCircleR;
                        Traits::Point center = curNode->point;
                        drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);//stick与stick之间的关节

                        sphereEnt.attribute = StickSphere;
                        sphereEnt.nodeId = curNode->nodeId;
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                            sphereEntImf.attribute = StickSphere;
                            sphereEntImf.nodeId = curNode->nodeId;
                            sphereEntImf.sphereCircleR = radius1;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }

                    }
                    else if(curNode->attr == LINK_NODE) //curNode的preNode一定是 stickNode，因为没有stick的话则是 trunckUpNode 直接连接到leafNode
                    {
                        coneType = UpLink;
                        if(isUpLinkBallContact &&(upEmbedDistanceInPart <= upEmbedBallDiameter*0.5f) ) //插入深度小于球体半径
                        {
                            Traits::Point dirTemp = curNode->point - childNode->point;
                            dirTemp = dirTemp.normalized();
                            dirUpLinkTemp = dirTemp;
                            Traits::Point leafNewP = childNode->point + dirTemp*(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);
                            drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,leafNewP,port,coneEnt.triGeo,isNeedDrawTri);
                            {
                                parentNodeCenterP = curNode->point;
                                childNodeCenterP = leafNewP;
                                parentNodeCircleR = supportUpLinkDownCircleR;
                                childNodeCircleR = supportUpLinkUpCircleR;
                            }
                        }
                        else
                        {
                            drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point,port,coneEnt.triGeo,isNeedDrawTri);
                            {
                                parentNodeCenterP = curNode->point;
                                childNodeCenterP = childNode->point;
                                parentNodeCircleR = supportUpLinkDownCircleR;
                                childNodeCircleR = supportUpLinkUpCircleR;
                            }
                        }

                        Traits::Point curPoint =  curNode->point;//link底部的关节球
                        //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                        Traits::Point fn1 = curNode->point - curNode->pre->point;
                        fn1 = fn1.normalize();
                        Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                        fn2 = fn2.normalize();
                        float radius1 = supportUpLinkDownCircleR;
                        float radius2 = supportUpLinkDownCircleR;
                        Traits::Point center = curNode->point;
                        drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo,isNeedDrawTri);// stick与 link 之间的关节

                        sphereEnt.attribute = StickToLinkSphere;
                        sphereEnt.nodeId = curNode->nodeId;
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            sphereEntImf.sphereCenterP = {(float)center[0],(float)center[1],(float)center[2]};
                            sphereEntImf.attribute = StickToLinkSphere;
                            sphereEntImf.nodeId = curNode->nodeId;
                            sphereEntImf.sphereCircleR = radius1;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }

                    }
                    else if(curNode->attr == TRUNCK_UP_NODE) //绘制树枝
                    {
                        if(childNode->attr == LEAF_NODE ) // TRUNCK_UP_NODE 可以连接 STICK_NODE（多层树枝），或者 LINK_NODE（一层树枝），或者 LEAF_NODE（没有树枝，直接link末端与TRUNCK_UP_NODE重合 ）
                        {
                            coneType = UpLink;

                            if(isUpLinkBallContact &&(upEmbedDistanceInPart <= upEmbedBallDiameter*0.5f) ) //插入深度小于球体半径
                            {
                                Traits::Point dirTemp = curNode->point - childNode->point;
                                dirTemp = dirTemp.normalized();
                                dirUpLinkTemp = dirTemp;
                                Traits::Point leafNewP = childNode->point + dirTemp*(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);
                                //drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point, port,coneEnt.triGeo,isNeedDrawTri);
                                drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,leafNewP, port,coneEnt.triGeo,isNeedDrawTri);
                                {
                                    parentNodeCenterP = curNode->point;
                                    //childNodeCenterP = childNode->point;
                                    childNodeCenterP = leafNewP;
                                    parentNodeCircleR = supportUpLinkDownCircleR;
                                    childNodeCircleR = supportUpLinkUpCircleR;
                                }
                                //此处要出现拐弯才需要绘制关节球 ,此处在 trunck 绘制过程中已经绘制，不需要重复绘制
                                // Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                                // drawSphere(curPoint,supportUpLinkDownCircleR,sphereEnt.triGeo);
                                // sphereEnt.attribute = TrunckToLinkSphere;
                                // sphereEnt.nodeId = curNode->nodeId;
                                //  supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                            }
                            else
                            {
                                Traits::Point dirTemp = curNode->point - childNode->point;
                                dirTemp = dirTemp.normalized();
                                Traits::Point leafNewP = childNode->point + dirTemp*(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);
                                drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point, port,coneEnt.triGeo,isNeedDrawTri);
                                {
                                    parentNodeCenterP = curNode->point;
                                    childNodeCenterP = childNode->point;
                                    parentNodeCircleR = supportUpLinkDownCircleR;
                                    childNodeCircleR = supportUpLinkUpCircleR;
                                }
                                //此处要出现拐弯才需要绘制关节球 ,此处在 trunck 绘制过程中已经绘制，不需要重复绘制
                                // Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                                // drawSphere(curPoint,supportUpLinkDownCircleR,sphereEnt.triGeo);
                                // sphereEnt.attribute = TrunckToLinkSphere;
                                // sphereEnt.nodeId = curNode->nodeId;
                                //  supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                            }



                        }
                        else
                        {

                            coneType = Stick;
                            drawCone(  supportStickDownCircleR,curNode->point,supportStickUpCircleR,childNode->point, port,coneEnt.triGeo,isNeedDrawTri);
                            {
                                parentNodeCenterP = curNode->point;
                                childNodeCenterP = childNode->point;
                                parentNodeCircleR = supportStickDownCircleR;
                                childNodeCircleR = supportStickUpCircleR;
                            }
                            //此处要出现拐弯才需要绘制关节球
                            Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                            //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                            /* //trunckUp 与 stick 之间的 sphere 已经绘制，不用重复绘制
                            Traits::Point fn1 = curNode->point - tree->jointPointVec[0]->point;
                            fn1 = fn1.normalize();
                            Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                            fn2 = fn2.normalize();
                            float radius1 = trunckUpCircleR;
                            float radius2 = trunckUpCircleR;
                            Traits::Point center = curNode->point;
                            drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo);
                            sphereEnt.attribute = TrunckUpSphere;
                            sphereEnt.nodeId = curNode->nodeId;
                            supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                            */
                        }
                    }
                    coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = childNode->nodeId;
                    coneEnt.attibute = coneType;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = curNode->nodeId;
                        coneEntImf.nodeConnect.childNodeId2  = childNode->nodeId;
                        coneEntImf.attibute = coneType;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)parentNodeCenterP[0],(float)parentNodeCenterP[1],(float)parentNodeCenterP[2]};
                        coneEntImf.childNodeCenterP = {(float)childNodeCenterP[0],(float)childNodeCenterP[1],(float)childNodeCenterP[2]};
                        coneEntImf.parentNodeCircleR = parentNodeCircleR;
                        coneEntImf.childNodeCircleR = childNodeCircleR;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                    }

                }
            }
            else //绘制插入深度，断点，球形接触  等等
            {
                if(tree->isReinForceSingleTree) //单根加强树，不需要绘制插入深度组件
                {
                    continue;
                }
                ConeAttribute coneType;
                if(isUpLinkBallContact) //顶尖球形接触
                {

                    coneType = UpEmbed;
                    if(upEmbedDistanceInPart <= upEmbedBallDiameter*0.5f)
                    {
                        Traits::Point dirTemp = curNode->pre->point - curNode->point;
                        dirTemp = dirTemp.normalized();
                        Traits::Point leafNewP = curNode->point + dirUpLinkTemp *(upEmbedBallDiameter*0.5f - upEmbedDistanceInPart);

                        Traits::Point tipPoint =  curNode->point;//支撑点为中心绘制球体
                        //drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        drawSphere(leafNewP,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        sphereEnt.attribute = TopEmbedSphere;
                        sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                            sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                            sphereEntImf.attribute = TopEmbedSphere;
                            sphereEntImf.nodeId = -1;
                            sphereEntImf.sphereCircleR = upEmbedBallDiameter*0.5f;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }
                    }
                    else
                    {
                        Traits::Point dirTemp = curNode->point - curNode->pre->point;
                        dirTemp = dirTemp.normalized();
                        Traits::Point leafNewP = curNode->point + dirTemp*(upEmbedDistanceInPart - upEmbedBallDiameter*0.5f);

                        Traits::Point tipPoint =  curNode->point;//支撑点为中心绘制球体
                        //drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        drawSphere(leafNewP,upEmbedBallDiameter*0.5f,sphereEnt.triGeo,isNeedDrawTri);
                        sphereEnt.attribute = TopEmbedSphere;
                        sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                        {
                            //sphereEntImf.sphereCenterP = {(float)tipPoint[0],(float)tipPoint[1],(float)tipPoint[2]};
                            sphereEntImf.sphereCenterP = {(float)leafNewP[0],(float)leafNewP[1],(float)leafNewP[2]};
                            sphereEntImf.attribute = TopEmbedSphere;
                            sphereEntImf.nodeId = -1;
                            sphereEntImf.sphereCircleR = upEmbedBallDiameter*0.5f;
                            supportTreeImfOut.spheres.push_back(std::move(sphereEntImf));
                        }
                        { //补充插入深度的 圆柱体，衔接球体的那个小部件
                            coneType = UpEmbed;
                            Traits::Point embedNormal = curNode->pre->point - curNode->point;
                            embedNormal.normalize();
                            //Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                            Traits::Point embedEndPoint =  curNode->point - embedNormal*(upEmbedDistanceInPart - upEmbedBallDiameter*0.5f);

                            drawCone(  supportUpLinkUpCircleR,curNode->point,upEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo,isNeedDrawTri);
                            coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                            coneEnt.nodeConnect.childNodeId2 = -1; //没有为 embed 控件分配nodeid ，
                            coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                            supportTreeTriOut.cones.push_back(std::move(coneEnt));
                            {
                                coneEntImf.nodeConnect.parentNodeId1 = curNode->nodeId;
                                coneEntImf.nodeConnect.childNodeId2  = -1;
                                coneEntImf.attibute = coneType;
                                coneEntImf.mEdgeNum = port;
                                coneEntImf.parentNodeCenterP = {(float)curNode->point[0],(float)curNode->point[1],(float)curNode->point[2]};
                                coneEntImf.childNodeCenterP = {(float)embedEndPoint[0],(float)embedEndPoint[1],(float)embedEndPoint[2]};
                                coneEntImf.parentNodeCircleR = supportUpLinkUpCircleR;
                                coneEntImf.childNodeCircleR = upEmbedWidthInPart/2;
                                supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                            }

                        }
                    }


                }
                else //无球形接触，就正常的插入深度
                {
                    coneType = UpEmbed;
                    Traits::Point embedNormal = curNode->pre->point - curNode->point;
                    embedNormal.normalize();
                    //Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                    Traits::Point embedEndPoint =  curNode->point - embedNormal*upEmbedDistanceInPart;

                    drawCone(  supportUpLinkUpCircleR,curNode->point,upEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo,isNeedDrawTri);
                    coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = -1; //没有为 embed 控件分配nodeid ，
                    coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                    {
                        coneEntImf.nodeConnect.parentNodeId1 = curNode->nodeId;
                        coneEntImf.nodeConnect.childNodeId2  = -1;
                        coneEntImf.attibute = coneType;
                        coneEntImf.mEdgeNum = port;
                        coneEntImf.parentNodeCenterP = {(float)curNode->point[0],(float)curNode->point[1],(float)curNode->point[2]};
                        coneEntImf.childNodeCenterP = {(float)embedEndPoint[0],(float)embedEndPoint[1],(float)embedEndPoint[2]};
                        coneEntImf.parentNodeCircleR = supportUpLinkUpCircleR;
                        coneEntImf.childNodeCircleR = upEmbedWidthInPart/2;
                        supportTreeImfOut.cones.push_back(std::move(coneEntImf));
                    }

                }
            }

        }

    }


    return true;
}

bool TreeSupportDrawHelper::drawTree(TreeMy* tree,DrawTreePara& para,TreeEntity& supportTreeTriOut)
{

    //const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    const TreeSupportConfigG& curConfig  = TreeSupportConfigHelper::getChildConfig(tree->configId);

    int &port = para.port;
    float& supportStickUpCircleR = para.supportStickUpCircleR;
    float &supportStickDownCircleR = para.supportStickDownCircleR;
    float &upEmbedWidthInPart = para.upEmbedWidthInPart; //上方嵌入体的顶部的宽度
    float &upEmbedDistanceInPart = para.upEmbedDistanceInPart; //上方嵌入体的顶部的插入深度
    float &upLinkLength = para.upLinkLength ; //绘制中使用支撑点到uplink的底部点的距离即可
    float &downEmbedWidthInPart = para.downEmbedWidthInPart;
    float &downEmbedDistanceInPart = para.downEmbedDistanceInPart ;

    //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
    float &supportUpLinkUpCircleR = para.supportUpLinkUpCircleR ;
    float &supportUpLinkUpCircleRFromSet = para.supportUpLinkUpCircleRFromSet ;
    float &supportUpLinkDownCircleR  = para.supportUpLinkDownCircleR ; //此处数值衔接stick 的上方宽度，需要修改
    float &supportDownLinkUpCircleR = para.supportDownLinkUpCircleR ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
    float &supportDownLinkLen = para.supportDownLinkLen ;

    //float supportDownLinkDownCircleR  = 0.5*(supportDownLinkLen*downEmbedWidthInPart + downEmbedDistanceInPart*supportDownLinkUpCircleR)/(supportDownLinkLen+downEmbedDistanceInPart)  ;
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

    float sphereScale = 0.01;


    bool connectPlatformEnabledFlag = curConfig.configOld.supportParaBar.structure.connect.platform.enabled;



    supportTreeTriOut.treeId = tree->treeId;
    supportTreeTriOut.isMergeFrom = tree->isMergeFrom;
    supportTreeTriOut.isMergeTo = tree->isMergeTo;
    supportTreeTriOut.mergeToTreeId = tree->mergeToTreeId;
    supportTreeTriOut.supportTipPos = {(float)tree->supportTip.point[0],(float)tree->supportTip.point[1],(float)tree->supportTip.point[2]};
    ConeEntity coneEnt;
    SphereEntity sphereEnt;
    if( !(tree->isMergeFrom && !tree->isMergeTo)) //单根支撑，或者主干中央支撑
    {
        if(tree->isGroundTree)
        {
            for(auto& botP:tree->bottomPointVec) //底部点连接到主干底端 ,绘制底座
            {

               // if(std::abs(treeDowmBaseCircleR-bottomBaseUpR)<0.2)
                {
                  //  bottomBaseUpR = bottomBaseUpR;
                }
                if(connectPlatformEnabledFlag)
                {
                    drawCone(  treeDowmBaseCircleR,botP->point, bottomBaseUpR,tree->jointPointVec[0]->point,port,coneEnt.triGeo);
                    coneEnt.nodeConnect.parentNodeId1 = botP->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                    coneEnt.attibute = Ground;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                }
                else
                {
                    drawCone(  trunckDowmCircleR,botP->point, trunckDowmCircleR,tree->jointPointVec[0]->point,port,coneEnt.triGeo);
                    coneEnt.nodeConnect.parentNodeId1 = botP->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = tree->jointPointVec[0]->nodeId;
                    coneEnt.attibute = Ground;
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));
                }


            }
        }
        else //落模型上的支撑
        {
            //绘制插入深度，断点，球形接触等等
            //绘制插入的DownEmbed
            ConeAttribute coneType;
            if(isDownLinkBallContact) //下接触 顶尖球形接触
            {
                Traits::Point downPoint =  tree->bottomPointVec[0]->point;//下接触的点
                drawSphere(downPoint,downEmbedBallDiameter,sphereEnt.triGeo);

                sphereEnt.attribute = BottEmbedSphere;
                sphereEnt.nodeId = -1;
                supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

            }
            else //无球形接触，就正常的插入深度  ,底部插入深度的自适应设置处理不完善，后续需要补充
            {
                coneType = DownEmbed;
                Traits::Point normal = tree->jointPointVec[0]->point - tree->bottomPointVec[0]->point;
                normal = normal.normalize();
                Traits::Point downEmbedEndPoint =  tree->bottomPointVec[0]->point - normal*downEmbedDistanceInPart;
                drawCone(  downEmbedWidthInPart/2,downEmbedEndPoint,supportDownLinkDownCircleR,tree->bottomPointVec[0]->point, port,coneEnt.triGeo);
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
            Traits::Point trunckDownPoint =  tree->jointPointVec[0]->point;//下接触的点
           // drawSphere(trunckDownPoint,trunckDowmCircleR*sphereScale,sphereEnt.triGeo);

            Traits::Point fn1 = trunckDownPoint - tree->bottomPointVec[0]->point;
            fn1 = fn1.normalize();
            Traits::Point fn2 = trunckDownPoint - tree->stickNode->point;
            fn2 = fn2.normalize();
            float radius1 = trunckDowmCircleR;
            float radius2 = trunckDowmCircleR;
            Traits::Point center = trunckDownPoint;
            drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo);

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

        Traits::Point trunckUpPoint =  tree->stickNode->point;//下接触的点
        //drawSphere(trunckUpPoint,trunckUpCircleR*sphereScale,sphereEnt.triGeo);

        if(!(tree->isMergeFrom&&!tree->isMergeTo)) //除了归并树中 from 树不用绘制这个sphere，其他情况都需要绘制这个sphere,但需要保证一个归并树只会在 trunckUP位置绘制一个sphere
        { //哪怕中央支撑树是halfTree,也照样绘制trunckUp 位置处的 sphere，halftree 不会绘制trunckUP以上的部分
            Traits::Point fn1 = trunckUpPoint - tree->jointPointVec[0]->point;
            fn1 = fn1.normalize();
            Traits::Point fn2 = trunckUpPoint - tree->stickNode->childNodeList[0]->point;
            fn2 = fn2.normalize();
            float radius1 = trunckUpCircleR;
            float radius2 = trunckUpCircleR;
            Traits::Point center = trunckUpPoint;
            drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo);// trunckUp 位置处的关节球，中央支撑树绘制一个即可

            sphereEnt.attribute = TrunckUpSphere;
            //sphereEnt.nodeId = tree->jointPointVec[0]->nodeId;
            sphereEnt.nodeId = tree->stickNode->nodeId;
            supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
        }


    }

    if(!tree->isHalfTree) //半树
    {
        std::set<NodeMy*> drawNodeSet;
        drawNodeSet.insert(tree->stickNode);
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
                    ConeAttribute coneType;
                    if(curNode->attr == STICK_NODE) //多层树枝stick时会出现这类节点
                    {
                        coneType = Stick;
                        drawCone( supportStickDownCircleR,curNode->point, supportStickUpCircleR,childNode->point,port,coneEnt.triGeo);
                        Traits::Point curPoint =  curNode->point;//Stick关节球
                        //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                        Traits::Point fn1 = curNode->point - curNode->pre->point;
                        fn1 = fn1.normalize();
                        Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                        fn2 = fn2.normalize();
                        float radius1 = supportStickDownCircleR;
                        float radius2 = supportStickDownCircleR;
                        Traits::Point center = curNode->point;
                        drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo);//stick与stick之间的关节

                        sphereEnt.attribute = StickSphere;
                        sphereEnt.nodeId = curNode->nodeId;
                        supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

                    }
                    else if(curNode->attr == LINK_NODE) //curNode的preNode一定是 stickNode，因为没有stick的话则是 trunckUpNode 直接连接到leafNode
                    {
                        coneType = UpLink;
                        drawCone(  supportUpLinkDownCircleR,curNode->point,supportUpLinkUpCircleR,childNode->point,port,coneEnt.triGeo);
                        Traits::Point curPoint =  curNode->point;//link底部的关节球
                        //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                        Traits::Point fn1 = curNode->point - curNode->pre->point;
                        fn1 = fn1.normalize();
                        Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                        fn2 = fn2.normalize();
                        float radius1 = supportUpLinkDownCircleR;
                        float radius2 = supportUpLinkDownCircleR;
                        Traits::Point center = curNode->point;
                        drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo);// stick与 link 之间的关节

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
                            // Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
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
                            Traits::Point curPoint =  curNode->point;//trunck 上部的关节球
                            //drawSphere(curPoint,supportStickDownCircleR*sphereScale,sphereEnt.triGeo);

                            /* //trunckUp 与 stick 之间的 sphere 已经绘制，不用重复绘制
                            Traits::Point fn1 = curNode->point - tree->jointPointVec[0]->point;
                            fn1 = fn1.normalize();
                            Traits::Point fn2 = curNode->point - curNode->childNodeList[0]->point;
                            fn2 = fn2.normalize();
                            float radius1 = trunckUpCircleR;
                            float radius2 = trunckUpCircleR;
                            Traits::Point center = curNode->point;
                            drawPartSphere(fn1,fn2, radius1,radius2, center,port,sphereEnt.triGeo);
                            sphereEnt.attribute = TrunckUpSphere;
                            sphereEnt.nodeId = curNode->nodeId;
                            supportTreeTriOut.spheres.push_back(std::move(sphereEnt));
                            */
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
                    Traits::Point tipPoint =  curNode->point;//支撑点为中心绘制球体
                    drawSphere(tipPoint,upEmbedBallDiameter*0.5f,sphereEnt.triGeo);
                    sphereEnt.attribute = TopEmbedSphere;
                    sphereEnt.nodeId = -1; //这种sphere 是不用考虑sphere的链接关系的
                    supportTreeTriOut.spheres.push_back(std::move(sphereEnt));

                }
                else //无球形接触，就正常的插入深度
                {
                    coneType = UpEmbed;
                    Traits::Point embedNormal = curNode->pre->point - curNode->point;
                    embedNormal.normalize();
                    //Traits::Point embedEndPoint =  curNode->point - curNode->normal*upEmbedDistanceInPart;
                    Traits::Point embedEndPoint =  curNode->point - embedNormal*upEmbedDistanceInPart;

                    drawCone(  supportUpLinkUpCircleR,curNode->point,upEmbedWidthInPart/2,embedEndPoint, port,coneEnt.triGeo);
                    coneEnt.nodeConnect.parentNodeId1 = curNode->nodeId;
                    coneEnt.nodeConnect.childNodeId2 = -1; //没有为 embed 控件分配nodeid ，
                    coneEnt.attibute = coneType;  // embed 就是嵌入模型的尖端控件
                    supportTreeTriOut.cones.push_back(std::move(coneEnt));

                }
            }

        }

    }


    return true;
}

bool TreeSupportDrawHelper::drawCone(float downR,Traits::Point downCenter,float upR,Traits::Point upCenter,int port,GeomTriangles& cone,bool isNeedDrawTri)
{
    if(!isNeedDrawTri)
        return true;
    std::vector<Traits::Point> downRoundPointVec;
    std::vector<Traits::Point> upRoundPointVec;
    float height = Math3DHelper::distance(upCenter,downCenter);
    float decreaseAngle = 360.0f/port;
    float angle = 0.f;
    Traits::Point p;
    Traits::Point pUp;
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
    Traits::Point dir = upCenter - downCenter;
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
        Traits::Point& pTemp = downRoundPointVec[i];
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        cone.vertices.push_back(std::array<float, 3>{(float)tempQp[0],(float)tempQp[1],(float)tempQp[2]});
    }
    for(int i=0;i<upRoundPointVec.size();i++) //上圈点
    {
        Traits::Point& pTemp = upRoundPointVec[i];
        tempQp = trans*QVector3D(pTemp[0],pTemp[1],pTemp[2]);
        cone.vertices.push_back(std::array<float, 3>{(float)tempQp[0],(float)tempQp[1],(float)tempQp[2]});
    }
    Traits::Point downCenterTemp = {0,0,0}; //下中心
    tempQp = trans*QVector3D(downCenterTemp[0],downCenterTemp[1],downCenterTemp[2]);
    cone.vertices.push_back(std::array<float, 3>{(float)tempQp[0],(float)tempQp[1],(float)tempQp[2]});
    Traits::Point upCenterTemp = {0,0,height}; //上中心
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

bool TreeSupportDrawHelper::drawSphere(Traits::Point center, float radius,GeomTriangles& sphere,bool isNeedDrawTri)
{
    if(!isNeedDrawTri)
        return true;
    QList<GeomTriangle> unitCirleTriangles;
    int spherePort = 16;
    float zPortions = spherePort;
    float xyPortions = spherePort;
    float zAngleUnit = M_PI / zPortions, xyAngleUnit = 2.0 * M_PI / (xyPortions - 1);

    auto normal_ = [](QVector3D v0, QVector3D v1, QVector3D v2) {
        return QVector3D::normal(v1 - v0, v2 - v1);
    };
    int index0 = -1;
    for (int z = 1; z < (zPortions-1); ++z) { //绘制单位球体  ,此处单位圆可以提前绘制好，减少计算量
        for (int x = 0; x < xyPortions; ++x) { //球面上从上到下的经度顺序，截取上下两个个纬度，纬度方向逆时针顺序

            QList<QVector3D> quad;

            float z_ = cos(z * zAngleUnit); //z * zAngleUnit 是球体半径线段与 z轴正方向的夹角
            float r_ = sqrt(1.0 - z_ * z_);
            float x_ = r_ * cos(x * xyAngleUnit);
            float y_ = r_ * sin(x * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});
            index0 = sphere.vertices.size()-1;

            z_ = cos((z + 1) * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos(x * xyAngleUnit);
            y_ = r_ * sin(x * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            z_ = cos((z + 1) * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos((x + 1) * xyAngleUnit);
            y_ = r_ * sin((x + 1) * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            z_ = cos(z * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos((x + 1) * xyAngleUnit);
            y_ = r_ * sin((x + 1) * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            sphere.faces.push_back({index0,index0+1,index0+2});
            sphere.faces.push_back({index0,index0+2,index0+3});

            if(z==(zPortions-2)) //补充球体上下极点处的最后一层 和第一层的面片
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

    QMatrix4x4 transform;
    QVector3D centerQ(center[0],center[1],center[2]);
    transform.translate(centerQ);
    transform.scale(radius);
    bool isDownHorizontal0 = false;
    for (auto& v : sphere.vertices) {
        QVector3D vTr = transform * QVector3D(v[0],v[1],v[2]);
        v = {vTr[0],vTr[1],vTr[2]};
        if(vTr[2]<0)
        {
            isDownHorizontal0 = true;
            break;
        }
    }
    if(isDownHorizontal0) //存在垫片在贴底打印时
    {
        sphere.faces.clear();
        sphere.vertices.clear();
        sphere.facecount = 0;
        sphere.vertcount = 0;
    }
    return true;

}

bool TreeSupportDrawHelper::testDrawPartSphere()
{
    Traits::Point center(0,0,0);
    Traits::Point fn1(0,1,0);
    Traits::Point fn2(1,0,0);
    float radius = 5;
    float dotValue =  Math3DHelper::dotProduct(fn1,fn2);
    float angle = std::acos(dotValue);

    GeomTriangles sphere;
    SphereEntity sphereEnt;
    drawPartSphere(fn1, fn2,center, radius, angle, 32, sphereEnt.triGeo);

    TreeEntityList treeEntityListTest;
    TreeEntity supportTreeTri;


    sphereEnt.attribute = TrunckDownSphere;
    sphereEnt.nodeId = -1;
    supportTreeTri.spheres.push_back(std::move(sphereEnt));

    treeEntityListTest.push_back(std::move(supportTreeTri));

    writeTreeEntityList(treeEntityListTest,"D:\\zyl\\modelData\\supportModelData\\outputData\\testDrawPartSphere.obj");


    return true;
}
//fn1 圆面的法向
bool TreeSupportDrawHelper::drawPartSphere(Traits::Point fn1,Traits::Point fn2, float radius1,float radius2,Traits::Point center,int port,GeomTriangles& sphere,bool isNeedDrawTri)
{
    if(!isNeedDrawTri)
        return true;
    float dotValue =  Math3DHelper::dotProduct(fn1,fn2);
    float angle = M_PI - std::acos(dotValue); //180度 - 法向量的夹角 得到两个平面的夹角
    //float angle = std::acos(dotValue);
    float radius = std::max(radius1,radius2);
    Traits::Point dir = fn1;

    drawPartSphere(dir, fn2,center, radius, angle,port, sphere);
    return true;
}

//球体上下被截去一部分的图形  angle 两个圆形的夹角  ， dir 是第一序号，也就是底部的面片的法向
bool TreeSupportDrawHelper::drawPartSphere(Traits::Point dir, Traits::Point fn2,Traits::Point center, float radius, float angle,int port,GeomTriangles& sphere)
{
    port = 32;
    QList<GeomTriangle> unitCirleTriangles;
    int spherePort = port;// 32;
    float zPortions = spherePort;
    float xyPortions = spherePort;
    float zAngleUnit = M_PI / zPortions, xyAngleUnit = 2.0 * M_PI / (xyPortions - 1);


    int startZ = std::floor((M_PI/2 - angle/2)/zAngleUnit);
    int endZ = zPortions - startZ ;

   // startZ = 7; // 1-->6    9-->15
   // endZ = 9;
    bool isStrait = false;
    if(startZ>=(port/2-1))  // spherePort==16  if(startZ>=7)    spherePort==32  if(startZ>=15)
    {
        if(angle < Math3DHelper::angleToRadian(4))
        {
            isStrait = true;
        }
        startZ = (port/2-1); //15;
        endZ = zPortions - startZ ;
    }


    auto normal_ = [](QVector3D v0, QVector3D v1, QVector3D v2) {
        return QVector3D::normal(v1 - v0, v2 - v1);
    };
    int index0 = -1;
    for (int z = startZ; z < (endZ); ++z) { //第startZ 到 endz 层  绘制单位球体  ,此处单位圆可以提前绘制好，减少计算量
        for (int x = 0; x < xyPortions; ++x) { //球面上从上到下的经度顺序，截取上下两个个纬度，纬度方向逆时针顺序

            QList<QVector3D> quad;

            float z_ = cos(z * zAngleUnit); //z * zAngleUnit 是球体半径线段与 z轴正方向的夹角
            float r_ = sqrt(1.0 - z_ * z_);
            float x_ = r_ * cos(x * xyAngleUnit);
            float y_ = r_ * sin(x * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});
            index0 = sphere.vertices.size()-1;

            z_ = cos((z + 1) * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos(x * xyAngleUnit);
            y_ = r_ * sin(x * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            z_ = cos((z + 1) * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos((x + 1) * xyAngleUnit);
            y_ = r_ * sin((x + 1) * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            z_ = cos(z * zAngleUnit);
            r_ = sqrt(1.0 - z_ * z_);
            x_ = r_ * cos((x + 1) * xyAngleUnit);
            y_ = r_ * sin((x + 1) * xyAngleUnit);
            sphere.vertices.push_back({x_, y_, z_});

            sphere.faces.push_back({index0,index0+1,index0+2});
            sphere.faces.push_back({index0,index0+2,index0+3});

            if(z==(endZ-1)) //补充半球体 最后一层 和第一层的面片
            {
                z_ = cos((z+1) * zAngleUnit);
                x_ = 0;
                y_ = 0;
                sphere.vertices.push_back({x_, y_, z_});
                sphere.faces.push_back({index0+1,index0+4,index0+2});

            }
            if(z== startZ)
            {
                z_ = cos(z * zAngleUnit);
                x_ = 0;
                y_ = 0;
                sphere.vertices.push_back({x_, y_, z_});
                sphere.faces.push_back({index0+4,index0,index0+3});

            }
        }
    }
    sphere.facecount = sphere.faces.size();
    sphere.vertcount = sphere.vertices.size();

    QMatrix4x4 transRotation;
    if(!isStrait)
    {
        Traits::Point fn1CrossFn2Axis = Math3DHelper::crossProduct(dir,fn2);
        fn1CrossFn2Axis.normalize();
        Traits::Point tangleOneEdgeDir = Math3DHelper::crossProduct(fn2,fn1CrossFn2Axis);
        tangleOneEdgeDir.normalize();
        Traits::Point tangleOneVertP = center + tangleOneEdgeDir*radius;
        float secondEdgeLen = std::atan(angle/2)*radius;
        Traits::Point tangleSecondVertP = tangleOneVertP + fn2*secondEdgeLen;
        Traits::Point midleDirBetFn1AndFn2 = tangleSecondVertP - center;
        Traits::Point midelAxis = Math3DHelper::crossProduct(midleDirBetFn1AndFn2,fn1CrossFn2Axis);
        midelAxis.normalize();
        QVector3D  upDir(0,0,1);
        auto rotationQua = QQuaternion::rotationTo(upDir,QVector3D(midelAxis[0],midelAxis[1],midelAxis[2]));
        transRotation.rotate(rotationQua);
    }
    else
    {
        QVector3D  upDir(0,0,1);
        Traits::Point midelAxis = dir;
        auto rotationQua = QQuaternion::rotationTo(upDir,QVector3D(midelAxis[0],midelAxis[1],midelAxis[2]));
        transRotation.rotate(rotationQua);
    }

    QMatrix4x4 scaleMatrix;
    scaleMatrix.scale(radius);
    QMatrix4x4 transform;
    QVector3D centerQ(center[0],center[1],center[2]);
    transform.translate(centerQ);

    bool isDownHorizontal0 = false;
    QMatrix4x4 transformLast = transform*transRotation* scaleMatrix;
    for (auto& v : sphere.vertices) {
        QVector3D vTr = transformLast*QVector3D(v[0],v[1],v[2]);
        v = {vTr[0],vTr[1],vTr[2]};
        if(v[2]<0)
        {
            isDownHorizontal0 = true;
            break;
        }
    }
    if(isDownHorizontal0) //存在垫片在贴底打印时
    {
        sphere.faces.clear();
        sphere.vertices.clear();
        sphere.facecount = 0;
        sphere.vertcount = 0;
    }
    return true;
}
bool TreeSupportDrawHelper::writeTreeEntityList(TreeEntityList& treeEntityList,std::string path)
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
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\";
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
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\";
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
bool TreeSupportDrawHelper::writeTreeEntityListToModel(TreeEntityList& treeEntityList,QList<GeomTriangle>& originModel)
{
    MyMesh meshSupport;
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
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\";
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
            QString pathTemp = "D:\\zyl\\modelData\\supportModelData\\outputData\\";
            pathTemp += QString::number(cntCone);
            pathTemp += "_sphere.stl";
            if(drawConeCntTest==0)
            {
                //util::saveToBinaryStl(originConeModel,pathTemp.toStdString().c_str());
            }
        }
        drawConeCntTest++;
    }

    return true;
}
bool TreeSupportDrawHelper::writeCrossBarEntityList(CrossBarEntityList& crossBarEntityList,std::string path)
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
bool TreeSupportDrawHelper::writeCrossBarEntityListToModel(CrossBarEntityList& crossBarEntityList,QList<GeomTriangle>& originModel)
{
    MyMesh meshSupport;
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
    return true;
}
bool TreeSupportDrawHelper::writeSupportBase(GeomTriangles& geoTriList,std::string path)
{
    MyMesh meshSupport;
    QList<GeomTriangle> originModel;
    GeomTriangle geoTri;
    int cntCone = 0;
    int drawConeCntTest = 0;
    //for(auto& crossBarEntity:crossBarEntityList)
    {
        for(auto& faceTemp: geoTriList.faces)
        {
            auto& vert0 = geoTriList.vertices[faceTemp[0]];

            auto& vert1 = geoTriList.vertices[faceTemp[1]];

            auto& vert2 =  geoTriList.vertices[faceTemp[2]];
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
bool TreeSupportDrawHelper::writeSupportBaseToModel(GeomTriangles& geoTriList, QList<GeomTriangle>& originModel)
{
    MyMesh meshSupport;
    //QList<GeomTriangle> originModel;
    GeomTriangle geoTri;
    int cntCone = 0;
    int drawConeCntTest = 0;
    //for(auto& crossBarEntity:crossBarEntityList)
    {
        for(auto& faceTemp: geoTriList.faces)
        {
            auto& vert0 = geoTriList.vertices[faceTemp[0]];

            auto& vert1 = geoTriList.vertices[faceTemp[1]];

            auto& vert2 =  geoTriList.vertices[faceTemp[2]];
            geoTri.vertex[0] = {vert0[0],vert0[1],vert0[2]};
            geoTri.vertex[1] = {vert1[0],vert1[1],vert1[2]};
            geoTri.vertex[2] = {vert2[0],vert2[1],vert2[2]};
            //if(cntCone !=1 && cntCone !=2 )
            originModel.push_back(geoTri);
        }
        drawConeCntTest++;
    }
    return true;
}

bool TreeSupportDrawHelper::drawAllTree(std::map<int,TreeMy*>& idToTreeMap,TreeEntityList& treeEntityList)
{
    std::vector<TreeMy*> treeVec;
    for(auto& ele: idToTreeMap)
    {
        if(ele.second !=NULL && ele.second->isValid)
        {
            treeVec.push_back(ele.second);
        }
    }
    for(auto& tree:treeVec)
    {
        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;

        calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,true,para);
        drawTree(tree,para,supportTreeTri);
        treeEntityList.push_back(std::move(supportTreeTri));
    }
   // writeTreeEntityList(treeEntityList,"D:\\zyl\\modelData\\supportModelData\\outputData\\supportMesh.obj");

    return true;
}
bool TreeSupportDrawHelper::drawTreeVec(std::vector<TreeMy*>& treeVec,TreeEntityList& treeEntityList)
{
    for(auto& tree:treeVec)
    {

        TreeEntity supportTreeTri;
        bool isAdaptivePara = false;
        float scale = 1.f;
        float upLinkScale = 1.f;
        DrawTreePara para;
        //if(tree->isReinForceSingleTree)
        calDrawtreePara(tree,TreeSupportConfigHelper::getCurConfigId(),tree->isAdaptivePara,tree->wholeScale,false,para);

        drawTree(tree,para,supportTreeTri);
        //drawHelper.drawTreeLine(tree, treeLinePoint);
        treeEntityList.push_back(std::move(supportTreeTri));

    }
    return true;
}

