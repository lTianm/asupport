#pragma once

#include <QVector3D>
#include <QString>

//#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include "Utils/clipper.hpp"
#include <QList>
#include <unordered_set>
#include <QMatrix4x4>
#include "Utils/kdTree/KdTree.h"
#include "Mesh/meshDef.h"
#include "Utils/CustomUtils.h"

using namespace  AnycubicSupport;

/*
class SupportTriangle
{
public:
	float normal[3];
	float vertexs[3][3];
};
*/

namespace TreeSupportDef{
    typedef struct tagGeomTriangle
    {
        QVector3D normal;
        QVector3D vertex[3];
        /*
        tagGeomTriangle()
        {

        }
        tagGeomTriangle(QVector3D normalTemp,QVector3D vertexTemp0,QVector3D vertexTemp1,QVector3D vertexTemp2)
        {
            normal = normalTemp;
            vertex[0] = vertexTemp0;
            vertex[1] = vertexTemp1;
            vertex[2] = vertexTemp2;
        }*/
    }GeomTriangle;


    typedef void(*ProgressCallback)(int, int,QString); //进度值，返回码，描述信息
    typedef bool(*ProgressCallbackWithReturn)(int, int,QString);

}




enum TextureIndex{
    SUPPORT_FACE_INDEX = 1,    //悬垂面
    MAX_DEGREE_DOWN_INDEX = 2, //朝下，但是倾斜很大，不符合悬垂面角度范围的面片
    UP_FACE_INDEX = 3,  //朝上的面片
    GROUP_NUM_INIT = 6,
    VISIT_FLAG = 7,
    LOWEST_FACE_INDEX = 8, //局部最低面
    BELOW_MIN_AREA_FACE_INDEX = 9, //小于最小面积阈值的区域中的面片
    MAX_DEGREE_DOWN_INDEX_VISIT_FALSE = 10,
    MAX_DEGREE_DOWN_INDEX_VISIT_TRUE = 11,
    GROUP_NUM_RELEATION_INIT = 100


};
enum SearchTreeType
{
    SEARCH_NORMAL_TREE = 1,
    SEATCH_HALFUPLINK_TREE = 2,
    SEARCH_SMALL_PILLAR_TREE = 3
};

struct SceneOldIdToNew{
    std::map<int,int> oldToNewConfigIDMap_;
    std::map<int,int> oldToNewCrossBarIDMap_;
    std::map<int,int> oldToNewNodeIDMap_;
    std::map<int,int> oldToNewTreeIDMap_;
    std::map<int,int> oldToNewSupportTipIDMap_;
};
    struct SupportTip
    {
    public:
        Traits::Point point;
        Traits::Point normnal;
        int faceId; //为了解决场景恢复时支撑点与支撑区域的关联关系，定义的变量，后面需要再多考虑下？？？方法不是那么好
        SupportTipAttr attr;
        SupportTipAttr attrChild; //子属性
        int tipId;
        int faceIndex; //在多次撤销操作中，重新setmodel，支撑锚点需要绑定到新的model空间关系上，但因为 mesh构建采用并发方式，faceid不规律，与构建时的faceid不一致，所以需要利用faceindex去绑定新的空间关系
/*
        SupportTip(const SupportTip& ele)
        {
            point = ele.point;
            normnal = ele.normnal;
            faceId = ele.faceId;
            attr = ele.attr;
            attrChild = ele.attrChild;
             tipId = ele.tipId;
             faceIndex = ele.faceIndex;
        }


        SupportTip& operator=(const SupportTip& ele)
        {
            if(&ele == this)
                return *this;
            normnal = ele.normnal;
            faceId = ele.faceId;
            attr = ele.attr;
            attrChild = ele.attrChild;
            tipId = ele.tipId;
            faceIndex = ele.faceIndex;
            return *this;
        }
*/
        SupportTip(Traits::Point pointT,Traits::Point normnalT,int faceIdT,SupportTipAttr attrT)
        {
            point = pointT;
            normnal = normnalT;
            faceId = faceIdT;
            attr = attrT;
        }
        /*
        SupportTip(Traits::Point pointT,Traits::Point normnalT,SupportTipAttr attrT,int faceIdT)
        {
            point = pointT;
            normnal = normnalT;
            faceId = faceIdT;
            attr = attrT;
        }
        */

        SupportTip(Traits::Point pointT,Traits::Point normnalT,SupportTipAttr attrT,int faceIdT,int faceIndexT)
        {
            point = pointT;
            normnal = normnalT;
            faceId = faceIdT;
            attr = attrT;
            faceIndex = faceIndexT;
        }
        SupportTip(Traits::Point pointT,Traits::Point normnalT,SupportTipAttr attrT)
        {
            point = pointT;
            normnal = normnalT;
            attr = attrT;
        }
        SupportTip()
        {
            attr = INIT_SUPPORT_TIP_ARR;
            attrChild = INIT_SUPPORT_TIP_ARR;

        }
    };
    class ItrCmp
    {
        // FLT_MIN
    public:

        bool operator()( const std::vector<std::vector<OpenMesh::FaceHandle>>::iterator& v0,const  std::vector<std::vector<OpenMesh::FaceHandle>>::iterator& v1 ) const
        {
            int dis = v0-v1;
            if(dis>0) //两个迭代器距离为0，那么相等
                return true;
            return false;
        }

    };
    class SupportFaceItrCmp
    {
        // FLT_MIN
    public:

        bool operator()( const std::set<std::vector<OpenMesh::FaceHandle>>::iterator& v0,const  std::set<std::vector<OpenMesh::FaceHandle>>::iterator& v1 ) const
        {

            if(v0 != v1) //只要不相等就认为 v0 > v1,相等则会两次调用都返回 false，从而认为 v0 == v1
                return true;
            return false;
        }

    };

    typedef struct _VertLineFaceRelation
    {
        //有没有必要提供 最低线与 最低面 悬垂面 的严格的空间关系，类似于 最低点提供的严格空间关系？？？
        std::map<OpenMesh::VertexHandle,int > lowestVertToLowestLineMap;
        std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToLowestFaceMap;//最低点的加强区域与最低的关系
        std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToLowestFaceStrictMap;//最低点的加强区域与最低的关系
        std::map<int,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestLineToLowestFaceMap;
        std::map<OpenMesh::VertexHandle,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToSupportFaceMap; //最低点的加强区域与悬垂面的关系,  一个局部最低点周围可以相邻很多悬垂面区域
        std::map<OpenMesh::VertexHandle,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToSupportFaceStrictMap;
        std::map<int,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestLineToSupportFaceMap;
        std::map<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator>,ItrCmp > lowestFaceToSupportFaceMap;

        std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToDunpaiFaceMap;
        std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestVertToDunpaiFaceStrictMap;
        std::map<int,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> > lowestLineToDunpaiFaceMap;
        std::map<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator>,ItrCmp > lowestFaceToDunpaiFaceMap;
        std::map<std::set<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator>,SupportFaceItrCmp > supportFaceToDunpaiFaceMap;
        void clear()
        {
            lowestVertToLowestLineMap.clear();
            lowestVertToLowestFaceMap.clear();
            lowestVertToLowestFaceStrictMap.clear();
            lowestLineToLowestFaceMap.clear();
            lowestVertToSupportFaceMap.clear();
            lowestVertToSupportFaceStrictMap.clear();
            lowestLineToSupportFaceMap.clear();
            lowestFaceToSupportFaceMap.clear();

            lowestVertToDunpaiFaceMap.clear();
            lowestVertToDunpaiFaceStrictMap.clear();
            lowestLineToDunpaiFaceMap.clear();
            lowestFaceToDunpaiFaceMap.clear();
            supportFaceToDunpaiFaceMap.clear();

        }

    } VertLineFaceRelation;

    //支撑生成相关
    class CrossBarMy
    {
    public:
        int        id;
        int        startTreeId;
        int        endTreeId;
        QVector3D  startPoint;
        QVector3D  endPoint;
        int        configId;
        bool       isValid;
    };

    class NodeMy{
    public:
        NodeMy* pre;
        QList<NodeMy*> childNodeList; //树枝的分叉节点
        Traits::Point point;
        Traits::Point normal; //不是每种node类型都存入normal，或者 childNodeList，pre数据 ,normal暂时设定给锚点使用
        int nodeId; //通过id 与 当前node的地址建立map映射关系。 通过node*得到QList迭代器进行删除修改操作。  这种id值需要具备自增功能。外界传入数据时需要重新修改id值，并将这个id值告诉给客户端，这个id值不用存入文件中
        int treeId; //node所属的tree
        NodeArttibute attr;
        bool isValid; //是否还有用，没用了的内存管理中会被删除
        NodeMy()
        {
            pre = nullptr;
        }
    };

    //主干的最上方关节点不加入 jointPointVec，而是作为 stickNode，从这个最上方关节点开始分叉树枝。这样调整是为了减少数据冗余
    class TreeMy{
    public:
        NodeMy* stickNode; //此处进行树枝分叉
        //关节点和底部点也需要nodeid，这样跟外界方便实现手动操控，需要补上这个数据。。。考虑关节和底部点也改成node指针形式，方便map统一管理
        // std::vector<Traits::Point> jointPointVec;//主干的关节点，垂直方向从上到下顺序存放
        // std::vector<Traits::Point> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个

        std::vector<NodeMy*> jointPointVec;  //主干的关节点，垂直方向从 下到上 顺序存放, 主干最上方的关节点是 stickNode
        std::vector<NodeMy*> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个
        TreeAttribute treeAttr; //短小需要退化的支撑,等等各种树的属性
        TreeAttribute treeChildAttr; //退化支撑处于何种状态，第一次探测是Normal态，第二次探测按照小柱子比例放大些的形态探测，若失败则按照小柱子线段方式探测。
        bool isGroundTree; //是否是落地支撑
        bool isValid; //是否还有用，没用了的内存管理中会被删除
        int treeId;
        int configId;// 暂时定义一颗树中的节点全部采用相同配置，后期手动支撑发生配置变更，手动生成的支撑会吸附在原有的树中，那么这种情况的配置该如何应对？？？？
        SupportTip supportTip;
        int supportId;
        bool isAdaptivePara;
        float wholeScale;  //每个部位在做tree生成过程中自适应产生的各个比例值累乘得到的结果
        float retrogradeScale; // 在 wholeScale 基础上因为支撑退化原因发生的第二次自适应的比例值
        float upLinkScale; //uplink在做生成时产生的收缩比例，这个比例值会用于tree的合并后的绘制中。
        std::vector<NodeMy*> leafNodeVec; // leafNodeVec中目前实际存储的就一个节点，且该节点可以在 stickNode 的不断深入遍历中获得
        bool isHasStick;
        bool isMergeFrom;
        bool isMergeTo;
        int mergeToTreeId;
        bool isSmallPillar; //当前这个机制暂时还没纳入， 退化成小柱子,存在缝隙中的局部最低点，如果这个点生成的支撑太细小则不具备好的支撑能力，按照以往的逻辑进行等比例退化不合适，修改成退化为小柱子。
        bool isReinForceSingleTree;
        std::set<int> connectTreeSet; //与哪些树相连接，crossbar连接的树是中央支撑树，这些树都是落地的,connectTreeSet 不会记录和当前树的reinforceTree的 链接关系，以免牵扯不必要的逻辑。
        float lowestCrossBarH; // 该树中crossbar的最低位置的高度值
        float heighestCrossBarH; //该树中crossbar的最高位置的高度值
        float upEmbedDistanceInPart; //与模型做支撑衔接模型的插入深度因为涉及到与模型表面的求交计算薄片厚度，所以这个值需要保存，这样场景恢复时不需要依赖模型重新计算。

        bool isHalfTree; //在手动编辑中可能删除主干上的分支，此时中央树并没有删除，只是显示tree的下半部分，这个在绘制时也需要注意，只能绘制下半部分，stick，link 不能绘制。
        //float tipThickNess; //支撑锚点所在位置的薄片厚度，按理这个数据不需要保存到文件，因为支撑已经有了upEmbedDistanceInPart，   新增支撑锚点的插入深度，这个数值因为会影响到整个tree的绘制，不应该放置在 supportTip结构体 中，不能简单从表面上的从属关系将其放入 supportTip
    public:
        TreeMy()
        {
            isMergeFrom = false;
            isMergeTo = false;
            mergeToTreeId = -1;
            wholeScale = 1.f;
            retrogradeScale = 1.f;
            upLinkScale = 1.f;
            isSmallPillar = false;
            isReinForceSingleTree = false;
            lowestCrossBarH = std::numeric_limits<float>::max();
            heighestCrossBarH = -std::numeric_limits<float>::max();
            upEmbedDistanceInPart = 0.5;
            isHalfTree = false;
            treeChildAttr = INIT_TREE_ATRR;
            //tipThickNess = 0.2;
        }
    };


    //支撑绘制相关
    typedef struct _DrawTreePara
    {

        int port ;
        float supportStickUpCircleR ;
        float supportStickDownCircleR ;
        float upEmbedWidthInPart ; //上方嵌入体的顶部的宽度
        float upEmbedDistanceInPart ; //上方嵌入体的顶部的插入深度
        float upLinkLength ; //绘制中使用支撑点到uplink的底部点的距离即可
        float downEmbedWidthInPart ;
        float downEmbedDistanceInPart ;

        //float supportUpLinkUpCircleR = 0.5*(upLinkLength*upEmbedWidthInPart + upEmbedDistanceInPart*supportStickUpCircleR)/(upLinkLength+upEmbedDistanceInPart)  ; //这个量需要计算得到,使得link 和 embed在衔接处可以保持光滑衔接
        float supportUpLinkUpCircleR ;
        float supportUpLinkUpCircleRFromSet ;
        float supportUpLinkDownCircleR  ; //此处数值衔接stick 的上方宽度，需要修改
        float supportDownLinkUpCircleR ; // supportDownLinkUpCircleR 是实际空间位置中的 下方link的上方
        float supportDownLinkLen ;

        float supportDownLinkDownCircleR  ;
        float supportDownLinkDownCircleRFromSet ;
        float trunckUpCircleR ;
        float trunckDowmCircleR ;
        float treeDowmBaseCircleR ;
        float bottomBaseSlotAngle ;
        float bottomBaseHeight ;
        float bottomBaseUpR ;

        bool  isUpLinkBallContact ;
        bool  isDownLinkBallContact ;

        float upEmbedBallDiameter ;
        float downEmbedBallDiameter ;
        //后面需要删除以下字段
        float trunckLen;
        float minLen;
        float stickMinLen ;
        float stickLenTemp;
        float botMinLen ;
        float botLenTemp ;
    }DrawTreePara;


    class OriginalTreeDataMy{
    public:
        TreeAttribute treeAttr;
        bool isHasStick;
        bool isGroundTree;
        Traits::Point bottomP;
        Traits::Point trunckDowmP;
        Traits::Point trunckUpP;
        Traits::Point upLinkDownP; //当 isHasStick为false,没有树枝时， linkDownP == trunckUpP
        Traits::Point upLinkUpP;
        Traits::Point tipNormal;
    };
    enum CreateTreeFailCode
    {
        CREATETREE_SUC = 0,
        CREATEVT_UPLINK_COLL_ISINSEGMENT = 1,
        CREATEVT_TRUNCK_COLL_ISINSEGMENT = 2,
        CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_UPLINK = 3,
        CREATEVT_DOWNLINK_UP_TRUNCK_STARTFROM_TRUNCK = 4,
        CREATEVT_SUC_BUT_DOWNLINK_TOO_SHORT = 5,
        CREATEVT_OTHER_FAILERROR = 6,
        CREATEVT_VERTICAL_TRUNK_SUC = 7,
        CREATEVT_UPLINK_SEARCH_COLLSION = 8,
    };
    enum BaseConfigIdType
    {
        UN_CHANGE_CONFIGTYPE = -2,
        NO_BASE_TYPE = -1  //与TreeSupportLib 中使用的baseconfigid 初始值保持一致
    };

    /////////////////redo  undo

    //支撑生成相关
    class CrossBarRecord
    {
    public:
        int        idRecord;
        int        id;
        int        startTreeId;
        int        endTreeId;
        QVector3D  startPoint;
        QVector3D  endPoint;
        int        configId;
        bool       isValid;
    };

    class NodeRecord{
    public:
        NodeRecord* pre;
        QList<NodeRecord*> childNodeList; //树枝的分叉节点
        Traits::Point point;
        Traits::Point normal; //不是每种node类型都存入normal，或者 childNodeList，pre数据 ,normal暂时设定给锚点使用
        int nodeId; //通过id 与 当前node的地址建立map映射关系。 通过node*得到QList迭代器进行删除修改操作。  这种id值需要具备自增功能。外界传入数据时需要重新修改id值，并将这个id值告诉给客户端，这个id值不用存入文件中
        int treeId; //node所属的tree
        NodeArttibute attr;
        bool isValid; //是否还有用，没用了的内存管理中会被删除

        int        nodeIdRecord;

    public:
        ~NodeRecord(){}

    };

    //主干的最上方关节点不加入 jointPointVec，而是作为 stickNode，从这个最上方关节点开始分叉树枝。这样调整是为了减少数据冗余
    class TreeRecord{
    public:
        NodeRecord* stickNode; //此处进行树枝分叉
        //关节点和底部点也需要nodeid，这样跟外界方便实现手动操控，需要补上这个数据。。。考虑关节和底部点也改成node指针形式，方便map统一管理
        // std::vector<Traits::Point> jointPointVec;//主干的关节点，垂直方向从上到下顺序存放
        // std::vector<Traits::Point> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个

        std::vector<NodeRecord*> jointPointVec;  //主干的关节点，垂直方向从 下到上 顺序存放, 主干最上方的关节点是 stickNode
        std::vector<NodeRecord*> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个
        TreeAttribute treeAttr; //短小需要退化的支撑,等等各种树的属性
        TreeAttribute treeChildAttr;
        bool isGroundTree; //是否是落地支撑
        bool isValid; //是否还有用，没用了的内存管理中会被删除
        int treeId;
        int configId;// 暂时定义一颗树中的节点全部采用相同配置，后期手动支撑发生配置变更，手动生成的支撑会吸附在原有的树中，那么这种情况的配置该如何应对？？？？
        SupportTip supportTip;
        int supportId;
        bool isAdaptivePara;
        float wholeScale;  //每个部位在做tree生成过程中自适应产生的各个比例值累乘得到的结果
        float retrogradeScale; // 在 wholeScale 基础上因为支撑退化原因发生的第二次自适应的比例值
        float upLinkScale; //uplink在做生成时产生的收缩比例，这个比例值会用于tree的合并后的绘制中。
        std::vector<NodeRecord*> leafNodeVec; // leafNodeVec中目前实际存储的就一个节点，且该节点可以在 stickNode 的不断深入遍历中获得
        bool isHasStick;
        bool isMergeFrom;
        bool isMergeTo;
        int mergeToTreeId;
        bool isSmallPillar; //当前这个机制暂时还没纳入， 退化成小柱子,存在缝隙中的局部最低点，如果这个点生成的支撑太细小则不具备好的支撑能力，按照以往的逻辑进行等比例退化不合适，修改成退化为小柱子。
        bool isReinForceSingleTree;
        std::set<int> connectTreeSet; //与哪些树相连接，crossbar连接的树是中央支撑树，这些树都是落地的,connectTreeSet 不会记录和当前树的reinforceTree的 链接关系，以免牵扯不必要的逻辑。
        float lowestCrossBarH; // 该树中crossbar的最低位置的高度值
        float heighestCrossBarH; //该树中crossbar的最高位置的高度值
        float upEmbedDistanceInPart; //与模型做支撑衔接模型的插入深度因为涉及到与模型表面的求交计算薄片厚度，所以这个值需要保存，这样场景恢复时不需要依赖模型重新计算。

        bool isHalfTree; //在手动编辑中可能删除主干上的分支，此时中央树并没有删除，只是显示tree的下半部分，这个在绘制时也需要注意，只能绘制下半部分，stick，link 不能绘制。

        int treeIdRecord;
    public:
        TreeRecord()
        {
        }

        ~TreeRecord(){}
    };

    struct DataRecord
    {
        std::vector<std::pair<TreeRecord*,DataChangeType>> treeRecordVec;
        std::vector<std::pair<CrossBarRecord*,DataChangeType>> crossBarRecordVec;
        GeomTriangles baseGeo;
        int baseConfigId; //1.没有发生底阀的变动则不能存入 baseGeo，和 baseConfigId， 这样 baseConfigID 值为 UN_CHANGE_CONFIGTYPE，2. baseConfigID 为 -1，发生了变动，底阀消失，baseGeo为空，3.若底阀为空且 baseConfigID 不为-1，则底阀绘制的数据不足以生成支撑。
        DataRecord()
        {
            baseConfigId = UN_CHANGE_CONFIGTYPE;
        }

    };


    struct PreAfterDataRecord
    {
        //存在modify 数据，有pre时的数据，但没有after 的数据，因为最终并没有发生修改，注意这种数据的处理，如果after中没有对应的数据，那么pre中的这种数据就作废处理。
        DataRecord preData; //在一次操作中同一颗树可以多次被影响发生变更，需要做这种变化的叠加效果。preData中可以多次出现同一颗树，同理 afterData 中也可以多次出现
        DataRecord afterData;//preData中同一颗树的变化的最初状态取最前面的，变化后的最终状态取 afterData中最后面的，同理 crossbar,所以可以根据这个原理做初步过滤数据
        void clear()
        {
            preData.crossBarRecordVec.clear();
            preData.treeRecordVec.clear();
            afterData.crossBarRecordVec.clear();
            afterData.treeRecordVec.clear();
        }
        bool empty()
        {
            if(preData.treeRecordVec.empty() && preData.crossBarRecordVec.empty())
                return true;
            return false;
        }
    };

    struct OneStepRecord
    {
        //也存在一些一开始被modify的树在后续操作中被删除，所以需要做modify和 delete 的叠加效果处理
        std::vector<PreAfterDataRecord> PreAfterDataVecRecord;//PreAfterDataVecRecord目前的逻辑中最多存放一个元素，  PreAfterDataVecRecord 在这个数组中的前后元素会出现同一个tree多次发生修改的情况，修改需要做变化叠加的归并效果
        OperatorType operatorType;//同一颗树变化前取 PreAfterDataVecRecord中最前面的，变化后取 PreAfterDataVecRecord中最后面的为准。
        void clear()
        {
            PreAfterDataVecRecord.clear();
        }
        bool isEmpty()
        {
            if(PreAfterDataVecRecord.size()==0)
                return true;
            else if(PreAfterDataVecRecord[0].preData.treeRecordVec.size()==0 &&
                     PreAfterDataVecRecord[0].preData.crossBarRecordVec.size()==0 &&
                     PreAfterDataVecRecord[0].afterData.treeRecordVec.size()==0 &&
                     PreAfterDataVecRecord[0].afterData.treeRecordVec.size()==0 )
                return true;
            return false;

        }
    };

    class MapVec
    {
    public:

        const int operator[](int key) const
        {
             std::pair<int,int> keyValue{key,0};
            auto itr = std::lower_bound(m_pairV.begin(), m_pairV.end(), keyValue,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
                return ele1.first < ele2.first;
            });
            int index = itr - m_pairV.begin();
            bool isFind = true;
            if(index == m_pairV.size())
                isFind = false;
            else if(itr == m_pairV.end())
                isFind = false;
            else if(m_pairV[index].first != key)
                isFind = false;
            /*
            if(!isFind)
            {
                m_pairV.emplace_back(key ,-1);
                this->sort();
                auto itr = std::lower_bound(m_pairV.begin(), m_pairV.end(), keyValue,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
                    return ele1.first < ele2.first;
                });
                index = itr - m_pairV.begin();
            }
            */
            if(!isFind)
            {
                //MY_ASSERT(false); //代码中目前存在执行到此处的情况，比如不断自动支撑并删除支撑，然后回退多次再进入手动支撑就会有这个问题。返回-1 可以正常。
                return -1;
            }
            return m_pairV[index].second;
        }
        void clear()
        {
            m_pairV.clear();
        }
        void insert(int key,int value)
        {
            m_pairV.emplace_back(key,value);
        }
        int size()
        {
            return m_pairV.size();
        }
        bool sort()//从小到大的排序
        {
            std::sort(m_pairV.begin(),m_pairV.end(),[&](std::pair<int,int>& ele1,std::pair<int,int>& ele2){
                return ele1.first < ele2.first;
            });
            return true;
        }
        std::vector<std::pair<int,int>>::iterator end()
        {
            return m_pairV.end();
        }
        std::vector<std::pair<int,int>>::iterator find(int key)
        {
            /*
            std::pair<int,int> keyValue{key,0};
            bool res = std::binary_search(m_pairV.begin(), m_pairV.end(), keyValue,[&](const std::pair<int,int>& ele1,const std::pair<int,int>& ele2){
                return ele1.first < ele2.first;
            });
            if (res)
            {
                //return m_pairV.begin();
                auto itr = std::lower_bound(m_pairV.begin(), m_pairV.end(), keyValue, [&](const std::pair<int, int>& ele1, const std::pair<int, int>& ele2) {
                    return ele1.first < ele2.first;
                    });
                return itr;
                
            }
            return m_pairV.end();
            */
            std::pair<int, int> keyValue{ key,0 };
            auto itr = std::lower_bound(m_pairV.begin(), m_pairV.end(), keyValue, [&](const std::pair<int, int>& ele1, const std::pair<int, int>& ele2) {
                return ele1.first < ele2.first;
                });
            if (itr != m_pairV.end())
            {
                if (itr->first == key)
                    return itr;
                else
                {
                    return m_pairV.end();
                }
            }
            return m_pairV.end();
        }
    private:
        std::vector<std::pair<int,int>> m_pairV;
    };

