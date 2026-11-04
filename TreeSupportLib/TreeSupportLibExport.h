#ifndef  TREE_SUPPORT_INTERFACE_H_
#define  TREE_SUPPORT_INTERFACE_H_

#include <vector>
//#include <function>
#include <QVector3D>
#include <set>
#include <array>
#include <QList>
#include <memory>
#include<map>

#if defined(TreeSupport_LIBRARY)
#  define TreeSupport_EXPORT Q_DECL_EXPORT
#else
#  define TreeSupport_EXPORT Q_DECL_IMPORT
#endif


//这个后面要删除掉
//这是配置文件中不开放给用户的设置
typedef struct _TreeSupportConfigMy
{
   // float  _antiCollision = 0.5f; //--->noSupportOffset //防止材料过分曝光导致的碰撞，防碰撞处理
   // int _port = 6; //--->polygonEdgeNumber  //将圆周分成port段,绘制柱体时使用的

    //悬垂面，最低点，线
  //  float _maxFaceDegree = 60.0f; //---->criticalAngle   //与垂直向下方向夹角小于 _maxFaceDegree的添加支撑
   int _neighborSearchNum = 10;//5;//3;// 5;  //判断局部最低点时，最多根据周围 _neighborSearchNum 领域做判断
   float _neighborSearchArea = 1;// 0.5; //1;  //判断局部最低点时，最多根据周围面积 _neighborSearchArea 区域做判断
   float _neighborSearchR = 2.f;
    //float _minLineLength = 1;   //OP 寻找线时，低于这个值的线条会被过滤
   float _areaInsideDensity = 0.5f;// 0.5f;//2.f;//2;//0.2; // 悬垂面支撑区域内部的支撑点采样密度，保持点之间距离 areaInsideDensity  ，这个参数可能不用对外公布
     float _areaRoudDensity = 0.1f;  // 悬垂面支撑区域边缘的支撑点采样密度，保持点之间距离 areaRoudDensity
     //float _supportAreaBoundaryOffsetDis = 1.f; //--->borderOffset  //悬垂面联通区域边缘向内偏置 _supportAreaBoundaryOffsetDis距离后开始加支撑
     float _supportLineSlantingAngle = 10.0f; // 以前是20 局部最低线的倾斜角度阈值，超出这个值就不是局部最低线
     float _supportFaceBesidelineSlantingAngle = 10.f ;//暂时改成 5度 3度 //原先的值10.f; // 5.0f;//局部最低线的两侧面片相对于最低线所在相对水平面的夹角
     //float _supportFacesMinArea = 1.f; //OP  4.f //一个悬垂面支撑区域的面积至少要达到 _supportFacesMinArea，否则被过滤

     //float _supportUpLinkLenght = 1.f; //---> ConnectTop.length //上接触link的长度
     //float _supportUpLinkUpCircleR = 0.2f; //----> supportParaBar.structure.connect.top.topWidth // 上接触的上底面半径
     //float _supportUpLinkDownCircleR = 0.5f; //----> supportParaBar.structure.connect.top.topWidth // 上接触的下底面半径

     int _stickSearchPort =  10; //100; // 树枝绕着垂线旋转探测，一周的探测方向等分成 _stickSearchPort个方向
     //float _stickMaxHorizontalLength = 50.f; //OP  40.f; // 5.f; //树枝在水平方向的长度最大值
     //float _stickMaxAngleToVertical = 45.f; //---> maxBranchAngle // 树枝与垂直向下的方向最大的夹角，默认情况下以这个角度进行探测树枝，合并树枝时可能导致树枝与垂直向下方向夹角小于这个角度
     float _stickGrowStepLength = 1.f; // 0.5f; //树枝探测向树枝方向延伸的步长 参数如何设置合适？？
     //float _supportStickUpCircleR = 0.3f; //---> supportParaBar.structure.bar.brunch.topWidth /2// 树枝stick 上底面半径
     //float _supportStickDownCircleR = 0.5f; //---> supportParaBar.structure.bar.brunch.botWidth /2 // 树枝stick 的下底面半径
     float _linkSearchAngle = 45;// 45;  //link探测时的旋转角度

     //float _trunckUpCircleR = 0.7f; //---> supportParaBar.structure.bar.trunk.topWidth / 2   //树干的上底面的半径
     //float _trunckDowmCircleR = 0.9f; //----> supportParaBar.structure.bar.trunk.botWidth / 2//树干的下底面的半径
     //float _treeDowmBaseHeight = 0.5f; //----> supportParaBar.structure.connect.platform.height //底座高度
     //float _treeDowmBaseCircleR = 0.5f; //--->supportParaBar.structure.connect.platform.radius // 底座半径

     //float supportUpLinkUpWidth = 0.4f; //OP   上方link 的顶部宽度
     //float supportDownLinkDownWidth = 0.4f; //OP  下方link的底部宽度
     //float downLinkToFaceMinAngle = 60; //OP   底部连接downlink与面片的夹角至少为 downLinkToFaceMinAngle度
     float _createDownLinkToFaceMinAngle = 70; //??是否导出 60

     //float _downLinkMaxDegrees = 45.f; //OP  底部link 相对垂线方向的最大倾斜角度
     float _bottomLinkSearchUnit = 0.2f; // 探测底部link时的不断收缩的step步伐值,海贼王旗帜缝隙中很狭窄，用早期的0.2不够

     float _lowestFaceAngle = 5; //最低面的倾斜角度

     float _coneCollErrorScal = 1; //计算误差的设置
     int _trimTrunckPort = 15; //到底多少次合适，能保证效果，又可以保证速度，少做射线求交次数 30;
     int _createVerticalTrunckPort = 6;
     //int _maxBranchNum = 6;  //OP 合并支撑时主干最多的分支数量
     float _mergeTreeSearchAroundR = 4.f; //10.f;

     float _connectTreeSearchR = 16.f;
     float _autoAdjustNum1 = 1; //自适应时缩小一半的次数
     float _autoAdjustNum2 = 2; //自适应时缩小一半的次数
     float _autoAdjustNum3 = 3; //自适应时缩小一半的次数
     float _mergePosOffsetDis = 1.f;

     float filterNoImdepencyLineSpacing = 4.f; // 4.f //支撑线的端点距离阈值，用于过滤靠太近的支撑线,距离小于这个阈值时支撑线会产生排斥过滤，这个值越大被过滤掉的支撑线就越多，扩张过滤的效果就越差。
     float filterNoImdepencyLineLen = 4.f;//4.f 支撑线的长度阈值，大于这个长度的直接保留用于扩张过滤
     float searchLinkVerticalError = 0.5f; //探测uplink 时，link的linkDown位置可能距离下方的模型表面太近，导致后期生成主干trunck时会太短，甚至linkdown 位置刚好就落在下方的模型表面上，所以需要给出linkdown位置距离下方模型表面距离的误差，误差范围内则也认为触碰到模型
     float _maxLinkAngleToVerticalDowm = 75.f; //link 与竖直向下方向的最大夹角
     int   _maxConnectNum = 3;    //主干之间的交叉杆连接，一根主干最多与 _maxConnectNum 根主干连接
     int _unionCollideCheckNum = 10; //所有的碰撞检测统一为一个参数，逻辑上的参数和界面显示的分割参数独立对待
     float  innerPToBoundayDisScale =  0.5; //悬垂及最低面区域边缘内部的点距离边缘的距离 相对于 悬垂区域锚点间距的 比例值。
     float  reforcePToRoundPDisScale =  0.95f;  // 加强点距离周围点的距离 相对 悬垂区域锚点间距的 比例值
     float  supportAreaRepelDisScale = 0.5f; //以前0.6f足够是因为水平区域锚点间距设置得更小，后面统一了锚点间距出现“车底电控箱.STL 丢失了必要的支撑”的问题， 0.6f; //悬垂区域，最低面区域的排斥间距比例，这个值是根据锚点做综合挑选过滤时的原理中的精度得到的。
     float  canNotReinforceFaceAngleThreshold = 90; // 最低点，最低线周围的加强面片超出 canNotReinforceFaceAngleThreshold则不做加强
     float _smallPillarEnlargeScale = 0.5f; //1.5f
     enum ConnectTipTypeMy
     {
         VERTICAL = 0, //竖直向下
         PERPENDICULAR = 1, //垂直面片
         ROLATION_PERPENDICULAR_45 = 2  //绕着面片法向旋转 45度
     };

}TreeSupportConfigMy;

//这是新增用户设置项
typedef struct _TreeSupportConfigNew
{
     float _minLineLength = 1.f; //原先的值 1.f   //OP 寻找线时，低于这个值的线条会被过滤
     float _supportFacesMinArea = 1.f; //OP  4.f //一个悬垂面支撑区域的面积至少要达到 _supportFacesMinArea，否则被过滤
     float _stickMaxHorizontalLength = 15.f;//50.f; //OP  40.f; // 5.f; //树枝在水平方向的长度最大值
     float supportUpLinkUpWidth = 0.4f; //OP   上方link 的顶部宽度
     float supportDownLinkDownWidth = 0.4f; //OP  下方link的底部宽度
     float downLinkToFaceMinAngle = 60; //OP   底部连接downlink与面片的夹角至少为 downLinkToFaceMinAngle度
     float _downLinkMaxDegrees = 45.f; //OP  底部link 相对垂线方向的最大倾斜角度
     int _maxBranchNum = 20;  //OP 合并支撑时主干最多的分支数量,参数作废，删除
     float _smallPillarHeight = 3.f;// 3.f; //支撑高度小于 _smallPillarHeight的局部最低性质的支撑会退化成小柱子
     float _smallPillarWidth = 0.4f; //小柱子的宽度
     float _supportLowestFacesMinArea = 1.0f; //0.f; //一个局部最低面区域的最小面积,这个面积以下的区域可能会在其中确定局部最低点，如果没有最低点，也不是最低面，那么不会被添加支撑
     float _upEmbDistanceScaleInDepth = 0.4; // 薄片位置上方衔接处插入薄片深度 占 薄片厚度的比例
     float lowestFaceBorderOffset = 2.0f;// 1.5f;  //边缘偏置 0.5
     bool reinforceLowestLine = true; //最低线的加强
     float _treeShrinkScale = 0.5; //link或者trunck 穿模时会尝试按照该比例缩小一次。
     float _minUpEmbDistanceInDepth = 0.2; //最小的插入深度
     float reinforceSingleTreeMaxHorizontalDis = 8.f; //过长单根支撑做侧边增加新支撑提供加强时，新支撑与该单根支撑的最大间距，最大间距优先。
     float _reinforceSingleTreeHeight = 20.f; //单根支撑过长则加强，或者支撑最上部分或者最下部分过长，过长的阈值reinforceSingleTreeHeight
     bool _isReinforceSingleTreeEnable = false; //单根支撑加强开关
     bool _isOnlyNeedGroundTree = false; //是否只生成落在平台上的支撑，这方便用户手动添加支撑
     float lowestFaceExpandOffset = 2.0f;// 1.5f;  //局部最低面的支撑线扩张过滤偏置 0.5
     float supportFaceExpandOffset = 2.0f;// 1.5f;  //悬垂面的支撑线扩张过滤偏置 0.5
     float minSupportUpLinkUpWidth = 0.3f; //上方和下方link 的衔接模型位置处的最小宽度,因为存在自适应缩小，所以最小也不能比这个值小。
     float mergePosDropDis = 5.f;//归并点下落的最大间距，超出这个距离探测到的归并点会无效，这样支撑的归并位置会更靠近上端。
    float lowestFaceAnchorDistance = 3.f; //最低面区域的锚点间距

     float lowestPointSearchHorizontalError = 0.1f; //0.05,  0.1局部最低点探测是，竖直方向的精度， 周围点在探测点上方且高度差小于 lowestPointSearchHorizontalError 则视为同一个水平面上的点
    bool isCanTreeAdpative = true; //是否允许支撑绘制时自适应，若不允许则需要严格按照config中的要求显示 tree
     float lowestBorderReiforceDis = 1.5f; //水平边缘支撑加强
    float groundTreeMinMergeTrunckHight = 5.f; //最小的落地支撑的trunck 归并高度，只要发生了归并的支撑，trunck 位置最低不能少于这个高度
}TreeSupportConfigNew;





// 1. SupportConfigJson结构体;
// 2. 单纯的锚点;
// 3. 树枝骨架, 针对每棵树的不同; 并且考虑退化;
// 4. 链接；
// 5. 底阀;
// 6. mesh场景树;
namespace AnycubicSupport{
//--------------------------------------------------------------------------------------
//1. SupportConfig 建议使用VD现有的的结构体;
//   这个也会单独进行序列化;
// -------------------------------------------------------------------------------------
struct  TreeSupportConfig
{
//---------------- VoxApiSupportParaBar ------------------------------------------------
    enum ConnectTipType
    {
        VERTICAL = 0, //竖直向下
        PERPENDICULAR = 1, //垂直面片
        PERPENDICULARASNEEDED = 2
    };

    enum CrossType
    {
        CROSSNONE = 0,
        MST_METHOD = 1,
        MIN2_METHOD = 2,
        BORDER_METHOD = 3
    };

    enum CrossConnectType
    {
        CROSS_CONNECT = 0, //交叉连接
        ALTERNATE_CONNECT = 1  //交替连接
    };

    enum LocateOnUpperSurfaceType
    {
        ALLOWLOCATE = 0,
        AVOIDLOCATE
    };

    struct BreakPoint //作废不再使用
    {
        bool  enabled = false; //是否启用断点
        float height = 0.1f; //断点高度
        float width = 0.3f;  //断点宽度
        float startHeight = 0.1f; //起始高度
        float endHeight = 0.1f;  //终止高度
    } ;

    struct ConnectTop
    {
        float distanceInPart =0.2f;//0.1f //插入模型距离
        float topWidth = 0.3f;  //顶部宽度
        bool  ballContact = true; //球形接触
        float ballDiameter = 0.15f;//球形直径
        float length = 2.0f;
        ConnectTipType tipType = VERTICAL; // PERPENDICULAR; //顶点类型
        BreakPoint breakPoint; //作废不使用
    } ;

    struct ConnectBottom
    {
        float distanceInPart = 0.2f;//0.1f;//同上
        float topWidth = 0.3f;
        bool  ballContact = true;
        float ballDiameter = 0.15f;
        float length = 3.0f; //6.0f; //2.f 时，出现下部link 探测的碰撞检测范围小于杆子早期的碰撞检测，导致穿模。
        BreakPoint breakPoint;  //作废不使用
    } ;

    struct ConnectPlatform
    {
        bool  enabled = true;
        float	height = 0.5; //1.0;
        float	radius = 2.f;//1.0; //半径,  修改成直径的意义，这个是和产品经理沟通过的。
        float	slotAngle = 45; //90 倾斜角  与水平方向的夹角
    } ;

    struct Connection
    {
        ConnectTop top;
        ConnectBottom bottom;
        ConnectPlatform platform;
    } ;

    struct Brunch
    {
        int maxBrunchNum = 20; //最大分支数
        float topWidth = 1.2;//分支顶部宽度
        float botWidth = 1.2;//分支底部宽度
    } ;

    struct Trunk
    {
        float topWidth = 1.2;//主杆顶部宽度
        float botWidth = 1.2;//主杆底部宽度
        float maxHeight = 5;//主杆最大高度 作废参数不再用
        int heightType = 0; //主杆高度类型，有自动高度，最大高度，最大分支角度， 没用上？？？？作废参数不再用
        float maxBranchAngle = 45; //最大分支角度  ， 是与水平方向的最小角，不要被max这个名字糊弄，后面需要修改成min
    } ;

    struct Bar
    {
        int polygonEdgeNumber = 6; //柱子的多边形边数
        Brunch brunch;
        Trunk trunk;
    } ;

    struct CrossConnection
    {
        bool  enabled = true; //是否启用交叉连接
        CrossType crossType = MST_METHOD; //交叉类型 该参数作废不再使用
        CrossConnectType connectType = CROSS_CONNECT;//交叉类型 该参数作废不再使用
        float startHeight = 3.0f; //起始高度
        float width = 0.6f; //连接杆宽度
        float angle = 45.0f; //连接杆角度
        float interval = 5.0f;  //间隔高度
    } ;

    struct BarFilter
    {
        bool filterShort = false; //是否过滤短小支撑
        float shortSupportLength = 3.0;//短小支撑移除的长度阈值
        bool scaleSupportOnMesh = true; //是否改变支撑宽度，用于支撑太短的退化 该参数作废没有使用
        float scaleSupportOnMeshMaxLength = 3.0; //支撑小于这个值就会退化，改变宽度  该参数作废没有使用

        float scale = 0.3; //宽度变成原先的比例  该参数作废没有使用
    } ;

    struct StructureBar
    {
        Connection	connect;
        Bar bar;
        CrossConnection cross;
        LocateOnUpperSurfaceType locateSurfaceType = ALLOWLOCATE;
        BarFilter filter;
    } ;

    struct SupportParaBar
    {
        float criticalAngle = 50.f; //60.f;// 45.0f; // degree   支撑角度  面片法向与竖直向下的夹角（也是面片与水平的夹角） 小于criticalAngle 的视为最低面
        float anchorDistance = 2.3f;//2.5f;   //锚点间距
        float borderAnchorDistance = 2.5f; //边界锚点间距
        float borderOffset = 2.0f;// 1.5f;  //悬垂面的边缘偏置 0.5
        float noSupportOffset = 0.5;// 0.001f;//0.5f; //2.0f; //无支撑偏置 防止碰撞距离

        bool  reinforceLowestPts = true; //是否加强最低点区域
        float lowestAnchorDistance = 1.2f;//1.5f //最低点区域锚点间距
        float reinforceHeight = 1.5f;//2.0f;  //加强高度

        StructureBar structure;
    } supportParaBar;
//--------------VoxApiSupportParaBase ----------------------------------
    enum BasePlateType
    {
        RECTANGLE = 0,
        CONVEX_HULL,
        MINIMUM_AREA,
        PROJECT_AREA
    };

    struct SupportParaBase
    {
        bool  enabled = true;//是否启用底板
        float offset = 1.0f; //底板偏置
        float height = 0.5f; //底板高度
        float slotAngle = 90.0f; //底板槽角
        BasePlateType type = MINIMUM_AREA; //底部类型
        bool enableHoles = false; //是否打洞
        float holeRadius = 1.0f;
        float holeInterval = 3.0f;//洞的间距
        int holeEdgeNum = 6; //洞的多边形边数
        float projectHeight = 1; //投影高度，投影类型底座中，从模型的投影高度位置夹取以下部分进行投影 这个参数据说作废了
    } supportParaBase;
};


typedef struct _TreeSupportConfigG
{
    TreeSupportConfig configOld;
    TreeSupportConfigNew configNew;
}TreeSupportConfigG;
typedef struct _TreeSupportConfigGlobal
{
    bool isSingleTreeNeedMerge = true; //true：打开单根吸附开关，false:关闭单根吸附开关
}TreeSupportConfigGlobal;
//----------- 以下为节约内存， 通过 idToConfigMap 索引还原一份 TreeSupportConfig 整体配置;
typedef struct SubConfigContainer_
{
    std::vector<TreeSupportConfigG> configVec;

}SubConfigContainer;

typedef struct SupportConfigGroup_    //TODO: Typeid ==> std::map<int, int>
{
    //std::map<int, std::map<const type_info*,int>>  idToConfigMap;    // 一种condfig: std::map<const type_info*,int> ,const type_info* 是childConfig的类，例如“” 某个局部config类型 采用 某个序号版本状态的局部congfig,   std::map<config索引,一种config >
    std::map<int, int>  idToConfigMap;  //(configId,  configVec中的序号）
    SubConfigContainer                configsContainer;
}SupportConfigGroup;
//如何使用反射机制，直接序号映射到不同类型的对象
//--------------------------------------------------------------------------------------
// 2. 锚点
//    代表的是模型表面锚点;
//--------------------------------------------------------------------------------------
class Point3
{
public:
    union {
        struct {
            float x, y, z;
        };
        float v[3];
    };
    Point3(){x = 0; y = 0; z = 0;}
    Point3(const Point3 &other):x(other.x),y(other.y),z(other.z){}
    Point3(float _x, float _y, float _z):x(_x),y(_y),z(_z){}
};

static inline bool operator < (const Point3 & v1, const Point3 &v2){
    for(auto i = 0; i < 3; i++){
        if(v1.v[i] < v2.v[i]){
            return true;
        }else if(v1.v[i] != v2.v[i]){
            return false;
        }
    }
    return false;
}

class AnchorPoint: public Point3
{
public:
    int triId = -1;		   // Associated triangle id

    AnchorPoint():triId(-1){}
    AnchorPoint(const Point3& p, int id):Point3(p),triId(id){}
    ~AnchorPoint(){}

    Point3 getPoint()const{return Point3(x, y, z);}
};
static inline bool operator < (const AnchorPoint & v1, const AnchorPoint &v2){
    if(v1.getPoint() < v2.getPoint()){
        return true;
    }else if(v1.triId < v2.triId){
        return true;
    }
    return false;
}

using TopAnchorPoint = AnchorPoint;
using BottAnchorPoint = AnchorPoint;
//-----------------------------------------------------------------------------------------------------
// 3. 树枝骨架, 针对每棵树的不同; 并且考虑退化;
// ---------------------------------------------------------------------------------------------------
enum NodeArttibute
{
    LEAF_NODE = 0,  // 支撑点（叶子），树枝点，主干关节点，落地点，落于模型表面的点
    LINK_NODE = 1,
    STICK_NODE = 2, //两层是 trunkUp连接LInknode，一层是trunckup连接leafNode,出现三层以上才会出现该性质的节点，当前版本中没有这个性质的节点，节点的属性判断标准从下往上判断，bottomNode（落地与落模型）-->jointDownNode（主干的下方点，该点连接bottom点）-->jointUpNode(主干的上方点，该点不定义为树枝点)-->stickNode（树枝多层分叉时会出现这个性质的node,两层则直接jointUpNode连接到LinkNode） --->LinkNode（link的下方点）--->leafNode（支撑点位置）
    TRUNCK_UP_NODE = 3, //规定 TRUNCK_UP_NODE 可以连接 STICK_NODE（多层树枝），或者 LINK_NODE（一层树枝），或者 LEAF_NODE（没有树枝，直接link末端与TRUNCK_UP_NODE重合 ）
    TRUNCK_DOWN_NODE = 4,
    BOTTOM_TO_GROUND_NODE = 5,
    BOTTOM_TO_MODEL_NODE = 6

};

typedef struct TNode_
{
    NodeArttibute attribute;
    int           id;
    std::array<float, 3>         point;
    //int           configId;   //同一颗树上的节点可能因为之前合并走到一起，它们的配置可能不一样,但这种情况可以先不考虑，不同配置的树默认为不能合并，这样更符合需求，绘制过程也免去大量的搜索config对象耽误的时间
} TNode;

 struct TNodeConnect
{
    int parentNodeId1; //需要按照父子节点关系
    int childNodeId2;
} ;

enum TreeAttribute //兼容需要新增
{
    NORMALTREE = 0,  //正常的支撑树
    RETROGRADE = 1, //退化型的
    INIT_TREE_ATRR = 2,
    RETROGRADE_HALF_UPLINK = 3,
    RETROGRADE_LINE = 4
};


struct Tree
{
    int                         id;
    std::map<int,TNode>         nodeMap;// nodeid 映射 node
     std::vector<TNodeConnect>   connects;
    TreeAttribute               treeAttribute;
    TreeAttribute               treeChildAttr;
    //这个参数需要考虑作废
   int                         configId;  //默认一个树上的所有绘制来自同一个config版本

    //树的特征会有很多，有些可以代码中计算得到的则不导出到场景文件，目前先尽量多的特征参数导出，后面可以简化参数。
    bool isGroundTree; //是否是落地支撑
   bool isValid; //是否还有用，没用了的内存管理中会被删除
    bool isAdaptivePara;
    float wholeScale;  //每个部位在做tree生成过程中自适应产生的各个比例值累乘得到的结果
    float retrogradeScale; // 在 wholeScale 基础上因为支撑退化原因发生的第二次自适应的比例值
    float upLinkScale; //uplink在做生成时产生的收缩比例，这个比例值会用于tree的合并后的绘制中。
    bool isHasStick;
    bool isMergeFrom;
    bool isMergeTo;
    int mergeToTreeId;
    bool isSmallPillar; //当前这个机制暂时还没纳入， 退化成小柱子,存在缝隙中的局部最低点，如果这个点生成的支撑太细小则不具备好的支撑能力，按照以往的逻辑进行等比例退化不合适，修改成退化为小柱子。
    bool isReinForceSingleTree;
    float lowestCrossBarH; // 该树中crossbar的最低位置的高度值
    float heighestCrossBarH; //该树中crossbar的最高位置的高度值
    int supportTipId;
    std::set<int> connectTreeSet; //与哪些树相连接，crossbar连接的树是中央支撑树，这些树都是落地的,connectTreeSet 不会记录和当前树的reinforceTree的 链接关系，以免牵扯不必要的逻辑。
    float upEmbedDistanceInPart;

    bool isHalfTree; //在手动编辑中可能删除主干上的分支，此时中央树并没有删除，只是显示tree的下半部分，这个在绘制时也需要注意，只能绘制下半部分，stick，link 不能绘制。
    //float tipThickNess; //新增支撑锚点的插入深度，这个数值因为会影响到整个tree的绘制，不应该放置在 supportTip结构体 中，不能简单从表面上的从属关系将其放入 supportTip
    Tree()
    {
        treeChildAttr = INIT_TREE_ATRR;
    }
};

struct TreeFeature
{
    TreeAttribute treeAttr; //短小需要退化的支撑,等等各种树的属性
    TreeAttribute treeChildAttr;
    bool isGroundTree; //是否是落地支撑
    bool isValid; //是否还有用，没用了的内存管理中会被删除
    int treeId;
    int supportId;
    bool isAdaptivePara;
    float wholeScale;  //每个部位在做tree生成过程中自适应产生的各个比例值累乘得到的结果
    float retrogradeScale; // 在 wholeScale 基础上因为支撑退化原因发生的第二次自适应的比例值
    float upLinkScale; //uplink在做生成时产生的收缩比例，这个比例值会用于tree的合并后的绘制中。
    bool isHasStick;
    bool isMergeFrom;
    bool isMergeTo;
    int mergeToTreeId;
    bool isSmallPillar; //当前这个机制暂时还没纳入， 退化成小柱子,存在缝隙中的局部最低点，如果这个点生成的支撑太细小则不具备好的支撑能力，按照以往的逻辑进行等比例退化不合适，修改成退化为小柱子。
    bool isReinForceSingleTree;
    std::set<int> connectTreeSet; //与哪些树相连接，crossbar连接的树是中央支撑树，这些树都是落地的,connectTreeSet 不会记录和当前树的reinforceTree的 链接关系，以免牵扯不必要的逻辑。
    float lowestCrossBarH; // 该树中crossbar的最低位置的高度值
    float heighestCrossBarH; //该树中crossbar的最高位置的高度值
};


typedef struct CrossBar
{
    int        id;
    int        startTreeId;
    int        endTreeId;
    std::array<float, 3>      startPoint;
    std::array<float, 3>      endPoint;
    int        configId;
} CrossBar;

//支撑点相关
enum SupportTipAttr //结构体变量的值不要轻易修改，要注意与线上老版本的兼容
{ // 枚举值发布版本后不能再改取值，否则不能兼容老版本
    DEGREE_FACE_POINT = -6,
    DUNPAI_FACE_POINT = -5,
    INIT_SUPPORT_TIP_ARR = 0,
    SUPPORT_FACE_POINT = 1,
    LOWEST_FACE_POINT = 2,
    LOWEST_LINE_POINT = 3,
    LOWEST_LINE_AROUND_POINT = 4,
    LOWEST_VERT_POINT = 5,
    LOWEST_VERT_AROUND_POINT = 6,
    LOWEST_FACE_POINT_Impendency = 7,
    LOWEST_FACE_POINT_NoImpendency = 8,
    REINFORCE_SINGLE_TREE_SUPPORTTIP = 9,  //加强支撑的tip类型
    SUPPORTFACE_BOUNDARY_VERT = 10,
    LOWESTFACE_BOUNDARY_VERT = 11,
    SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT = 12,
    HOLLOW_REMAIN_SUPPORT_TIP = 13, //挖洞后，挖洞位置遗留的支撑
    FAIL_BIND_TO_SPACE_RELATION_SUPPORT_TIP = 14,
    LOWEST_FACE_BOUNDARY_REINFORCE_TIP = 15,     //水平区域边缘加强点，水平与悬垂区域交界处的加强点，两类都是 LOWEST_FACE_POINT，子属性是 LOWEST_FACE_BOUNDARY_REINFORCE_TIP
    LOWEST_FACE_LOWESTVERT_CHILD_ATTR = 16  //最低面上的最低点，这类最低点属性是最低面点，子属性是 LOWEST_FACE_LOWESTVERT_CHILD_ATTR
};
enum MoveFlag
{
    MOVE_FLAG_START = 0,
    MOVE_FLAG_DRAGING = 1,
    MOVE_FLAG_END = 2

};



//----------------------------------------------------------------------------------------------------
// 6. mesh场景树;
// ---------------------------------------------------------------------------------------------------
struct GeomTriangles{
    std::vector<std::array<float, 3>> vertices;
     int                         vertcount;
    std::vector<std::array<int, 3>>   faces;
     int                         facecount;
    GeomTriangles()
    {
        facecount = 0;
        vertcount = 0;
    }
    void clear()
     {
        vertices.clear();
         faces.clear();
        facecount = 0;
         vertcount = 0;
    }
};

enum GeomTrianglesType{
    MAIN_MESH = 0,
    HOLLOW_MESH,
    TEXT_MESH,
    UNKNOW_MESH = 255

};

struct GeomTrianglesPtr{
    const GeomTrianglesType          meshType;
    const std::array<float,16> meshMatrix; //暂时定义逐行读取
    const float *     vertsPtr;  //三个数据作为一个点
    const int         vertsCount;
    const int  *      facesPtr; //三个数据作为一个面片,三个数据是三个顶点，顶点在 vertsPtr 中的第几个序号顶点
    const int         faceCount;
};

typedef  std::vector<GeomTrianglesPtr>    SupportModelType;  //输入的模型数据

// ---------------------- 支撑Mesh / node Id 对应关系 ------------------------------------------------------------
typedef  std::vector<GeomTriangles>       SupportMeshList;  //输出的模型列表;

enum SphereAttribute{  //自下而上的位置关系定义sphere,根据属性就能判断绝大多数sphere所处在tree中的哪个关节位置，除了多层stick之间需要结合id去识别
    BottEmbedSphere = 1,  //下方插入到模型中的圆形嵌入控件  这个sphere 不分配nodeid
    TrunckDownSphere = 2,    //底部衔接trunck位置处的关节
    TrunckUpSphere = 3, //trunck衔接stick位置处的关节,此关节也允许直接连接到支撑点leaf
    StickSphere = 4,   //StickJoint 出现两层以上树枝时会用上这种属性， stick 衔接stick之间的sphere
    StickToLinkSphere = 5, //stick 衔接link 处的关节
    TrunckToLinkSphere = 6, // trunck 衔接link 处的关节
    TopEmbedSphere = 7 // 上方插入模型中的圆形嵌入控件   这个sphere 不分配nodeid
};

struct SphereEntity{
    SphereAttribute     attribute;
    int                 nodeId; //占据位置处的nodeId ,值为 -1 时，
    GeomTriangles             triGeo;
};

enum  ConeAttribute{
    UpLink = 1, //这是对一根连接杆的属性，区别于节点属性
    DownLink = 2,
    Stick = 3,
    Trunk = 4,
    Ground = 5,
    Cross = 6,
    UpEmbed = 7,  //插入模型的嵌套，这个控件只需要显示，不需要在数据结构和程序逻辑上对它管理，所以嵌入模型中的末端端点没有分配nodeId，界面上也不需要对 embed 控件进行操作
    DownEmbed = 8
};

struct ConeEntity{
    ConeAttribute    attibute;
    TNodeConnect     nodeConnect;
    GeomTriangles          triGeo;
};

struct TreeEntity{ //这个结构体数据会用于二进制序列化，里面的内容不能再改变，其中的字段可以考虑缩减，另外新增一个接口，通过treeid拿到树的特征信息。特征信息不再通过
    int treeId;
    bool isMergeFrom;
    bool isMergeTo;
    int mergeToTreeId;
    std::vector<ConeEntity>     cones;
    std::vector<SphereEntity>   spheres;
    QVector3D supportTipPos;

};

typedef  std::vector<TreeEntity>          TreeEntityList;

//目前规定 crosbar不允许调节，只有手动支撑中发生支撑调整时，自动增加或者删除操作
struct CrossBarEntity{
    int        id;

    QVector3D  startPoint;
    QVector3D  endPoint;
    int        configId;
    //bool       isValid;
    int        startTreeId;
    int        endTreeId;
    GeomTriangles     triGeo;
};
typedef  std::vector<CrossBarEntity>          CrossBarEntityList;

struct EntityList{
    TreeEntityList treeEntityList;
    CrossBarEntityList crossBarEntityList;
    GeomTriangles    baseTriGeo;
    void clear()
    {
        treeEntityList.clear();
        crossBarEntityList.clear();
        baseTriGeo.clear();
    }
};
//手动创建一根支撑，连带生成crossbar，底阀需要最终确定后再更新
struct OneTreeCreateHandleEntity{
    TreeEntity treeEntity;
    CrossBarEntityList crossBarEntityList;
};
//移动一颗树，移动成功后，客户端将原先的树及关联的crossbar删除，使用返回值 OneTreeMoveHandleEntity进行更新
//一颗树可能是多根树的合并，所以TreeEntityList
//可移动 trunck的上下点，不可移动uplink的部分 ,这是输出结构体
struct OneTreeMoveHandleEntity{
    TreeEntityList treeEntityList;
    CrossBarEntityList crossBarEntityList;
};
//鼠标选中一个node进行删除，合并树的情况下，删除trunck位置则删除所有归并树，删除树枝则删除对应树，单根树时删除任意node都会删除该单根树
//底座不能做删除操作，衔接位置处的uplink,downlink不做操作，删除stick，或者trunck位置
/*
struct OneNodeDeleteHandle
{
    int coneNodeId;
};*/

typedef void(*ProgressCallback)(int, int,QString); //进度值，返回码，描述信息
typedef bool(*ProgressCallbackWithReturn)(int, int,QString); //进度值，返回码，描述信息,返回值如果是用户手动终止运行，那么就是取消正在运行的支撑功能

typedef struct SupportTipImp
{
public:
    std::array<float, 3> point;
    std::array<float, 3> normnal;
    //std::vector<QVector3D> face3VertV; //需要兼顾最低点，线，面上的支撑点，比如最低点就不是用面片去判断与支撑区域的连接关系，这个需要进一步考虑???
    int faceIndex; //faceIndex 是客户端传入的模型数据中的面片的 faceindex，如果支撑点是最低点最低线，则落在面片顶点或者边上，需要计算确定支撑点与支撑区域的链接关系。
    SupportTipAttr attr;
    SupportTipAttr attrChild; //子属性
    int tipId;

} SupportTipImp;
//////////////////undo redo 场景数据的导入导出接口
enum OperatorType
{
    OPERATOR_ADD=0,
    OPERATOR_DELETE=1,
    OPERATOR_MOVE=2,
    OPERATOR_ALL_KIND=3
};
enum DataChangeType
{
    DATA_ADD = 0,
    DATA_DELETE = 1,
    DATA_MODIFY = 2
};
struct NodeRecordScene
{
    int pre; //前一个nodeRecord
    QList<int> childNodeList; //树枝的分叉节点，  孩子全是 nodeRecord
    QVector3D point;
    QVector3D normal; //不是每种node类型都存入normal，或者 childNodeList，pre数据 ,normal暂时设定给锚点使用
    int nodeId; //通过id 与 当前node的地址建立map映射关系。 通过node*得到QList迭代器进行删除修改操作。  这种id值需要具备自增功能。外界传入数据时需要重新修改id值，并将这个id值告诉给客户端，这个id值不用存入文件中
    int treeId; //node所属的tree
    NodeArttibute attr;
    bool isValid; //是否还有用，没用了的内存管理中会被删除

    int        nodeIdRecord;
};
struct TreeRecordScene
{
    int stickNode; //此处进行树枝分叉
    //关节点和底部点也需要nodeid，这样跟外界方便实现手动操控，需要补上这个数据。。。考虑关节和底部点也改成node指针形式，方便map统一管理
    // std::vector<Traits::Point> jointPointVec;//主干的关节点，垂直方向从上到下顺序存放
    // std::vector<Traits::Point> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个

    std::vector<int> jointPointVec;  //主干的关节点，垂直方向从 下到上 顺序存放, 主干最上方的关节点是 stickNode
    std::vector<int> bottomPointVec; //底部接触点，可以是落地点，也可以是落在模型表面的点，甚至落地点可以支持多个
    TreeAttribute treeAttr;//短小需要退化的支撑,等等各种树的属性
    TreeAttribute treeChildAttr;
    bool isGroundTree; //是否是落地支撑
    bool isValid; //是否还有用，没用了的内存管理中会被删除
    int treeId;
    int configId;// 暂时定义一颗树中的节点全部采用相同配置，后期手动支撑发生配置变更，手动生成的支撑会吸附在原有的树中，那么这种情况的配置该如何应对？？？？
    SupportTipImp supportTip;
    int supportId;
    bool isAdaptivePara;
    float wholeScale; //每个部位在做tree生成过程中自适应产生的各个比例值累乘得到的结果
    float retrogradeScale; // 在 wholeScale 基础上因为支撑退化原因发生的第二次自适应的比例值
    float upLinkScale;//uplink在做生成时产生的收缩比例，这个比例值会用于tree的合并后的绘制中。
    std::vector<int> leafNodeVec; // leafNodeVec中目前实际存储的就一个节点，且该节点可以在 stickNode 的不断深入遍历中获得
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
};
struct CrossBarRecordScene
{
    int        idRecord;
    int        id;
    int        startTreeId;
    int        endTreeId;
    QVector3D  startPoint;
    QVector3D  endPoint;
    int        configId;
    bool       isValid;
};
struct DataRecordScene
{
    std::vector<std::pair<int,DataChangeType>> treeRecordVec; //TreeRecordSceneId  DataChangeType
    std::vector<std::pair<int,DataChangeType>> crossBarRecordVec; //CrossBarRecordSceneId DataChangeType
    GeomTriangles    baseGeo;
    int baseConfigId;
};


struct PreAfterDataRecordScene
{
    //存在modify 数据，有pre时的数据，但没有after 的数据，因为最终并没有发生修改，注意这种数据的处理，如果after中没有对应的数据，那么pre中的这种数据就作废处理。
    DataRecordScene preData; //在一次操作中同一颗树可以多次被影响发生变更，需要做这种变化的叠加效果。preData中可以多次出现同一颗树，同理 afterData 中也可以多次出现
    DataRecordScene afterData;//preData中同一颗树的变化的最初状态取最前面的，变化后的最终状态取 afterData中最后面的，同理 crossbar,所以可以根据这个原理做初步过滤数据

};

struct OneStepRecordScene
{
    //也存在一些一开始被modify的树在后续操作中被删除，所以需要做modify和 delete 的叠加效果处理
    std::vector<PreAfterDataRecordScene> PreAfterDataVecRecord;//PreAfterDataVecRecord 在这个数组中的前后元素会出现同一个tree多次发生修改的情况，修改需要做变化叠加的归并效果
    OperatorType operatorType;//同一颗树变化前取 PreAfterDataVecRecord中最前面的，变化后取 PreAfterDataVecRecord中最后面的为准。

};

struct UndoRedoScene{
    std::map<int,NodeRecordScene> idToRecordNodeSceneMap; //通过id 快速找到对应node地址
    std::map<int,TreeRecordScene> idToRecordTreeSceneMap;
    std::map<int,CrossBarRecordScene> idToRecordCrossBarSceneMap;
    std::vector<OneStepRecordScene> operatorBufferRecord;
    std::vector<OneStepRecordScene> operatorHistoryRecord;

    std::vector<OneStepRecordScene> operatorRecord;
    std::vector<OneStepRecordScene> redoRecord;
    std::vector<OneStepRecordScene> redoHistoryRecord;
};

 //新的接口，接口不再是面片，而是骨架信息，骨架每个部分对应的半径。
////////////////////////////////////////////////////////////

struct SphereEntityImf{
    SphereAttribute     attribute;
    int                 nodeId; //占据位置处的nodeId ,值为 -1 时，
    //GeomTriangles             triGeo;
    QVector3D sphereCenterP;
    float sphereCircleR;
};
struct ConeEntityImf{
    ConeAttribute    attibute;
    TNodeConnect     nodeConnect;
    //GeomTriangles          triGeo;
    QVector3D parentNodeCenterP;
    QVector3D childNodeCenterP;
    float parentNodeCircleR;
    float childNodeCircleR;
    int mEdgeNum;
    //可以用 parentNodeid 作为 coneid,即便在分叉处也因为两侧的cone实际底端连接的是两个独立的node，并不是共用一个nodeid
    // int coneId; // (这个想法错误)不能用parentNOdeId,否则在分叉处会出现分叉的两个 cone公用了同一个id。
};
struct TreeEntityImf{ //这个结构体数据会用于二进制序列化，里面的内容不能再改变，其中的字段可以考虑缩减，另外新增一个接口，通过treeid拿到树的特征信息。特征信息不再通过
    int treeId;
    bool isMergeFrom;
    bool isMergeTo;
    int mergeToTreeId;
    std::vector<ConeEntityImf>     cones;
    std::vector<SphereEntityImf>   spheres;
    QVector3D supportTipPos;

};
struct CrossBarEntityImf{
    int        id;

    QVector3D  startPoint;
    QVector3D  endPoint;
    int        configId;
    //bool       isValid;
    int        startTreeId;
    int        endTreeId;
    //GeomTriangles     triGeo;
    float startCircleR;
    float endCircleR;
    int   mEdgeNum;
};
typedef  std::vector<TreeEntityImf>          TreeEntityListImf;
typedef  std::vector<CrossBarEntityImf>          CrossBarEntityListImf;

struct EntityListImf{
    TreeEntityListImf treeEntityList;
    CrossBarEntityListImf crossBarEntityList;
    GeomTriangles    baseTriGeo; //最好此处加入一个bool ，告诉客户端是否需要拿这个底阀更新，因为有时不用更新底阀返回的也是空底阀数据，有时返回的需要刷新为空底阀时也是这个空数据，需要区分开来。
    void clear()
    {
        treeEntityList.clear();
        crossBarEntityList.clear();
        baseTriGeo.clear();
    }
};

struct OneTreeCreateHandleEntityImf{
    TreeEntityImf treeEntity;
    CrossBarEntityListImf crossBarEntityList;
};
struct OneTreeMoveHandleEntityImf{
    TreeEntityListImf treeEntityList;
    CrossBarEntityListImf crossBarEntityList;
};


//每个crossbar 和 tree都有自己的configID
typedef struct TreeGroup_
{
    //std::vector<AnchorPoint>      anchorPoints; //不传，就遍历 treeMap.nodeMap->LEAF_NODE;
    std::map<int,Tree>            treeMap; //id to tree
    std::map<int,CrossBar>        crossBarMap; //id to crossbar
    std::map<int,SupportTipImp>   supportTipMap; //id to supportTip
    SupportConfigGroup config;
    int baseConfig = -1;
    std::vector<std::array<float, 3>>        projectPoints;
    std::array<float, 16> invert_matrix;
    int modelConfigfId; //这是新增的变量，可以用这个变量去做兼容，老的版本去生成场景文件导入新版本中进行检验
    std::vector<std::array<float, 3>>        holeProjectPoints;
} TreeGroup;


class TreeEntityTopo //支撑库返回增量，客户端维护增量插入总量的过程。
{
public:
    struct TNodePoint{
        std::array<float, 3>         mPoint;
        float                        mRadius;
        int                          mNodeId;
    };
    struct Cylinder{
        std::array<TNodePoint,2>     mPoints;         //0: 顶部,对应childId; 1: 底部,对应parentId;
        int                          mEdgeNum;        //Cylinder的边数, 后面客户端会根据边数重排Cylinders创建geometries.
        int                          mTreeConnectId;         //标识在std::set<>中的那个TreeConnect的Id, 用于在当前TreeConnect中查找对应的Cylinder.
        int                          mCylinderConnectId; //当前cylinder向四周蔓延的连接关系的id？？？         //CylinderConnect的Id, 通过CylinderConnect的Id找到相邻的拓扑Cylinder.
        int                          mCylinderId;             //CylinderConnect的Id, 通过CylinderConnect的Id找到相邻的拓扑Cylinder.
        ConeAttribute                attibute;

    };
    struct CylinderConnect{
        std::vector<int>             mTopCylinderIds;  //当前连接的顶部Cylinder的id, 顶部Cylinder可能有多个childs, 往上生长;
        std::vector<int>             mBottCylinderIds; //当前连接的底部Cylinder的id, 底部Cylinder可能也有多个, 往下生长, 参考赤兔多根分叉;
        std::vector<int>             mSphereIds; //当前连接的Sphere的id, 一个Cylinder一般最多连接2个sphere。
        ConeAttribute                mCylinderType;           //当前Cylinder的类型; Cone/Stick/CrossBar/Trunck
        int                          mCylinderId;
        int                          mCylinderConnectId;
    };
    struct Cross{
        std::array<TNodePoint,2>     mPoints;         //0: 顶部,对应start; 1: 底部,对应end;
        int                          mEdgeNum;
        int                          mStartTreeConnectId; //当成属性对待
        int                          mEndTreeConnectId;
        int                          mCrossConnectId; // 一个cross产生的crossConnect同时存入在 startTreeConnect,endTreeConnect中的 mCrossConnects中
        int                          mCrossId;
    };
    struct CrossConnect{
        int                          mStartTreeConnectId; //拓扑关系
        int                          mEndTreeConnectId;
        int                          mCrossId;
        int                          mCrossConnectId;
    };
    /* 选中Cylinder之后:
    * (1) 根据mId, 得到CylinderConnect的结构体;
    * (2) 根据CylinderConnect的结构体, 查看mType类型, 如果是顶部, 做顶部相关操作;
    *     可以搜索所有的ConnectIds, 把所有的Cylinders都标记出来，得到一颗完整树的选中;
    * (3) CrossBar是相似的逻辑.
    */
    struct Sphere{
        TNodePoint                  mPoint;            //球心
        int                         mSphereConnectId;               //SphereConnect的Id, 通过SphereConnect的Id找到所有的拓扑Cylinder.
        int                         mSphereId;
        int                         mTreeConnectId;
    };
    struct SphereConnect{
        std::vector<int>            mConnectCylinderIds;        //当前连接的Cylinder的id, 一个球可能连接多个Cylinder;
        SphereAttribute             mSphereType;              //当前Sphere的类型; Joint/EndSite/Tip
        int                         mSphereId;
        int                         mSphereConnectId;
    };
    /* 选中Sphere之后:
    * (1) 根据mId, 得到SphereConnect的结构体;
    * (2) 根据SphereConnect的结构体, 查看mType类型, 如果是Joint, 做Joint相关操作;
    *     可以搜索所有的ConnectIds, 把所有的Cylinders都标记出来，得到一颗完整树的选中;
    */
    struct TreeConnect{
        int                                     mTreeConnectId;//当前的Tree的id，标识整颗树;
        std::map<int,CylinderConnect>            mCylinderConnects; //vector 改动成map 是不是更好， 当前Tree的所有Cylinder的连接信息;
        std::map<int,SphereConnect>              mSphereConnects;  //当前Sphere的连接信息;
        std::map<int,CrossConnect>               mCrossConnects;
    };
public:
    std::map<int,Cross>           mCrossS; //cross 的id 必须做到与 cone 的id 不会有相同的值，客户端渲染会将两者做合并
    std::map<int,Cylinder>           mForest;         //客户端渲染的森林，支撑库返回增量，增量插入到总量由客户端维护， 但总量维护过程会需要一些控制参数？？？
    std::map<int,Sphere>             mSpheres;        //客户端渲染的球体节点
    std::map<int,TreeConnect>           mTreeConnects;   //客户端渲染的树连接拓扑
};

typedef struct PartTreeDele
{
    int treeId;
    std::vector<int> coneIdVec;
    std::vector<int> sphereIdVec;
};

enum PAINT_PATH_POINT_TYPE
{
    INSIDE_FACE = 1,
    ON_EDGE = 2,
    ON_VERT = 3
};


////////////////////////////////////////////////////////////////////////////////////////////

///=================================================================================================================================
class TreeSupport_EXPORT TreeSupportLibExport
{

public:
    static std::shared_ptr<TreeSupportLibExport> Instance(); //一个支撑对象智能指针结束生命期时，会自动回收该支撑对象内部申请的堆资源
    //virtual void releaseTreeSupportObj()=0;
    virtual bool exchangeEntityImf2Topo(EntityListImf& supportTri,TreeEntityTopo& topoDataOut,bool isPreview=false)=0;
    virtual bool exchangeOneTreeCreateHandleEntityImf2Topo(bool isPreview,OneTreeCreateHandleEntityImf& supportTri,TreeEntityTopo& topoDataOut)=0;
    virtual bool exchangeOneTreeMoveHandleEntityImf2Topo(OneTreeMoveHandleEntityImf& supportTri,TreeEntityTopo& topoDataOut)=0;
    virtual bool exchangeCrossBarEntityListImf2Topo(bool isPreview, CrossBarEntityListImf& supportTri,TreeEntityTopo& topoDataOut)=0;
    virtual bool exchangeStyleEditEntityImf2Topo(EntityListImf& supportTriIn,TreeEntityTopo& topoDataOut)=0;

    virtual void setAvoidArea(const std::vector<int>& faceIndexV)=0;
    virtual bool  executeAutoSupport(EntityListImf& supportTriOut) = 0;  //id - GeomTriangles 映射表，适应手动支撑;
    virtual bool executeAutoAddSupport(EntityListImf& entityList) = 0;
    virtual bool executeAutoAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,AnycubicSupport::EntityListImf& supportTriOutImf)=0;
    virtual bool executeAutoAddSupportWithNoParaSetModel(AnycubicSupport::EntityListImf& supportTriOutImf)=0;

    virtual bool addTreeByHandle(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntityImf& supportTreeTriOut) = 0; //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分
    virtual bool addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityListImf& crossBarEntityList)=0;
    virtual bool delTreeByHandle(const std::vector<int>& coneIdVecIn,const std::vector<int>& crossBarIdVecIn,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteConnectTreeCrossVecOut,std::vector<int>& deleteDisconnectTreeCrossVecOut,std::vector<PartTreeDele>&  deletePartTreeVecOut)=0;
    virtual bool rollBack(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0;
    virtual bool redo(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0;
    virtual bool rollBackHistory(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0; // entityList中携带了新的底筏数据需要客户端更新
    virtual bool redoHistory(EntityListImf& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0;
    virtual bool pushOperatorToHistory(GeomTriangles& baseTriGeoNewOut)=0;
    virtual bool pushOperatorToHistory()=0;
    virtual bool setUndoLimit(int maxRecordNum)=0;
    virtual int getCanUndoNum()=0;
    virtual int getCanRedoNum()=0;
    virtual int getCanHistoryUndoNum()=0;
    virtual int getCanHistoryRedoNum()=0;
    virtual bool moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneDownPosNodeId,QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntityImf& entityOut) = 0;
    virtual bool moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int SphereNodeId, QVector3D newPos,std::vector<int>& deleteCrossbarVec, OneTreeMoveHandleEntityImf& entityOut) = 0;
    virtual bool moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityListImf& crossBarEntityList)=0;
    virtual bool moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntityImf& entityOut)=0;
    virtual bool moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntityImf& entityOut)=0;

    //无论函数执行成功与否，都需要生成一条操作记录，因为函数内部首先会做清空先前的支撑操作
    virtual bool  executeAgainAutoSupportClick(const AnycubicSupport::SupportModelType &modelVec,AnycubicSupport::EntityListImf& supportTriOutImf)= 0;
    //函数返回true则会添加一条操作记录，返回false则不会添加操作记录
    virtual bool  removeTreeSupportClick()= 0;
    virtual void clearTreeSupport() = 0; //清空支撑，清空模型，且不会留下操作记录
    virtual void clearUndoRedoAndTreeSupport()= 0; //清空undoredo，清空支撑，清空模型

    virtual void cloneSupportTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)=0;
    virtual void cloneSupportMeshAndTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)=0;
    virtual void shareSupportMeshData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)=0;

    /*
    //新的接口，接口不再是面片，而是骨架信息，骨架每个部分对应的半径。
    virtual bool setSupportScene(AnycubicSupport::TreeGroup& treeDataOut)=0;
    virtual bool  getSupportScene(AnycubicSupport::TreeGroup& treeDataOut,EntityListImf& supportTriOut) = 0;
*/

////////////////////////////////////////////////////////////////////////
    virtual bool setProcessCallBack(ProgressCallback callbackFun)=0;
    virtual bool setProcessCallBack(ProgressCallbackWithReturn callbackFun)=0;

    virtual ~TreeSupportLibExport() = 0;
    //treeDataJsonOut 是另一个支撑对象的数据，把它拷贝到当前支撑对象中，拷贝完成后生成当前支撑的面片
    virtual void cloneSupportTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn,std::string& treeDataJsonOut,EntityList& supportTriOut)=0;

    virtual void cloneSupportMeshData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn)=0;
    virtual void cloneSupportMeshAndTreeData(std::shared_ptr<TreeSupportLibExport> sourceTreeSupportLibObjIn,std::string& treeDataJsonOut,EntityList& supportTriOut)=0;

    //自动支撑;
    //场景恢复  模型的旋转矩阵如何做到算法库和客户端同步？？
    //做场景恢复时，需要先调用 setModel，传入模型数据，之后再调用场景恢复接口，需要注意场景中的支撑面片数据和传入的模型旋转矩阵或者镜像矩阵需要保持一致。
    virtual bool setSupportScene(std::string&  treeDataIn)=0;
    virtual bool getSupportScene(std::string& treeDataOut,EntityList& supportTriOut) = 0;
    virtual bool getSupportScene(std::string& treeDataJsonOut,EntityListImf& supportTriOutImf)=0;
    virtual bool getSupportScene(std::string& treeDataJsonOut,EntityList& supportTriOut,AnycubicSupport::TreeGroup& treeDataOut)=0;
    virtual bool getSupportScene(AnycubicSupport::TreeGroup& treeDataOut,EntityListImf& supportTriOutImf)=0;
    virtual bool getSupportSceneWithUndoRedo(AnycubicSupport::TreeGroup& treeDataOut,UndoRedoScene& undoRedoSceneOut)=0;
    virtual bool setSupportSceneWithUndoRedo(AnycubicSupport::TreeGroup& treeDataIn,UndoRedoScene& undoRedoSceneIn)=0;
    virtual int  getModeId()=0;


    //只有函数返回 true 才会添加一条操作历史
    virtual bool  executeAutoSupport(EntityList& supportTriOut) = 0;  //id - GeomTriangles 映射表，适应手动支撑;
    //只有函数返回 true 才会添加一条操作历史
    virtual bool executeAutoAddSupport(EntityList& entityList) = 0;
    virtual bool  setModel(const SupportModelType &model,bool isRecoverScene = false) = 0;
    virtual void  setModelTriData(const AnycubicSupport::SupportModelType &modelVec) =0;
    virtual bool  setModel()=0;
    virtual bool  setCloneModel()=0; //这可能是很老已经废弃的接口，客户端并没有找到调用地方，之后实际联调发现导入场景，克隆等操作都没有调用这个接口，这是很老的接口，可以作废。
    //virtual bool  setModelRecoverScene(const AnycubicSupport::SupportModelType &modelVec)=0;


    virtual bool  initConfig(const TreeSupportConfigG &config) = 0;
    virtual bool  updateConfig(const TreeSupportConfigG &config) = 0; //发生配置变更时，调用这个接口，该接口不会做前后diff判断，直接当做变更后新的配置
    static  bool setGlobalConfig(const TreeSupportConfigGlobal &globalConfig); //单根吸附开关这类的功能，这类设置不用加入参数列表中
    //virtual  bool setGlobalConfig(const TreeSupportConfigGlobal &globalConfig)=0; //单根吸附开关这类的功能，这类设置不用加入参数列表中

    //手动支撑;
    //point要求是在算法库内部的坐标系下，目前设定为点击朝上方的面片不会生成支撑，方向只要朝下的面片都会生成支撑，没做是否点击在悬垂面上的判断
    virtual bool addTreeByHandle(bool isPreview,QVector3D point, int faceIndex, GeomTrianglesType meshType, OneTreeCreateHandleEntity& supportTreeTriOut) = 0; //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分
    //newPos 水平方向的位置，水平方向上移动,用cone的下端位置的nodeid当作cone的标识
    virtual bool moveTreeConeNodeByHandle(MoveFlag moveFlag,GeomTrianglesType meshType,int treeId,int coneDownPosNodeId,QVector3D newPos, OneTreeMoveHandleEntity& entityOut) = 0;
    //只能上下方向移动,可以移动 trunck的up，dowm关节，stick与link的连接关节
    virtual bool moveTreeSphereNodeByHandle(MoveFlag moveFlag,int treeId,int SphereNodeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut) = 0;
    //合并树状态下，可能删除的是一个分叉，其余情况删除的是整颗树，或者整颗归并树，  ,用cone的下端位置的nodeid当作cone的标识
    virtual bool moveSupportTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut)=0;
    virtual bool moveDownLinkTipNodeByHandle(MoveFlag moveFlag,int treeId, QVector3D newPos, OneTreeMoveHandleEntity& entityOut)=0;
    virtual bool delTreeByHandle(std::vector<int> coneDownNodeIdVec,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteCrossbarVecOut)=0;
    virtual bool delTreeByHandle(std::vector<int> coneNodeIdVec,std::vector<int>& deleteTreeVecOut,std::vector<int>& deleteCrossbarVecOut,std::vector<int>&  deleteUpHalfCenterTreeVecOut)=0;
    //需要整合 crossbar ，cone 一起删除作为一组操作的接口，目前没有支持？？？？？？
    //从支撑场景切换到其他场景时，需要清理支撑场景，调用这个接口,这个接口会清理configID对应的计数器，支撑中的各个控件的ID计数器，如果不清空这些数据会一直保留在整个程序运行生命期，原理上不调用这个接口也可以
    static bool clearSupportScene();

    virtual bool moveCrossBarByHandle(MoveFlag moveFlag,int crossBarId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList)=0;
    virtual bool addCrossBarByHandle(bool isPreview,int startTreeId,int endTreeId,QVector3D startPoint,QVector3D endPoint,CrossBarEntityList& crossBarEntityList)=0;
    virtual bool deleteCrossBarByHandle(std::vector<int> crossBarId)=0;
    virtual bool getTreeFeature(int treeId,TreeFeature& treeFeature)=0;

    virtual bool rollBack(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0;
    virtual bool redo(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0;
    virtual bool rollBackAll(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0;
    virtual bool redoAll(EntityList& entityList,std::vector<int>& treeIdDeleteVec,std::vector<int>& crossBarIdDeleteVec)=0;
    virtual void  setStop(bool isNeedStopTemp)=0;
    virtual void setInvertMatrix(std::array<float, 16> &mat)=0;
    virtual std::array<float, 16> getInvertMatrix()=0;


    //testInerface
    virtual bool getSupportPoint(std::vector<std::pair<QVector3D,int>>& lowestVertSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestVertAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestLineAroundSupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& lowestFaceNoImpendencySupportPointV,std::vector<std::pair<QVector3D,int>>& supportAreaSupportPointV)=0;


    virtual bool getTreeRelative(int coneNodeId,std::vector<int>& treeVec,std::vector<int>& crossbarVec)=0;

    virtual bool getRelativeCross(int treeId, std::vector<int>& crossbarVec)=0;

    virtual bool getTreeRelative(std::vector<int> coneNodeIdVec,std::vector<int>& treeVec,std::vector<int>& crossbarVec)=0;
    virtual void getCurrentAllCrossID(std::vector<int>& crossIdV)=0;
    virtual void getCurrentAllTreeID(std::vector<int>& crossIdV)=0;
    virtual void getCurrentNodeID(std::vector<int>& nodeIdV)=0;

    /////////////手动支撑编辑样式功能
    virtual bool getTreeStyle(int treeId,TreeFeature& treeFeatureOut,TreeSupportConfigG& configOut)=0;
    virtual bool getCrossBarStyle(int crossBarId,TreeSupportConfigG& configOut)=0;
    virtual bool getBaseStyle(TreeSupportConfigG& configOut)=0;
    virtual int getTreeConfigId(int treeId)=0;
    virtual int getCrossBarConfigId(int crossBarId)=0;
    virtual int getBaseConfigId()=0;
    //supportImfOut 用 exchangeEntityImf2Topo 换成成topo 数据
    //std::tuple中的元素按照顺序为：  std::vector<int>& treeIdV,std::vector<int>& crossBarIdV,bool isNeedSetBaseStyle,TreeSupportConfigG& configIn
    virtual bool setComponentsStyle(std::vector<std::tuple< std::vector<int>,std::vector<int>,bool ,TreeSupportConfigG> >& configSetIn,EntityListImf& supportImfOut) = 0;
    //int 需要修改的原始的configid, std::vector<int>& treeIdV,std::vector<int>& crossBarIdV(使用了这个configid 的 tree, crossbar),TreeSupportConfigG& configIn 。   std::pair<bool,TreeSupportConfigG>& baseNewConfig: （是否需要修改底阀，修改的底阀变更样式）
    virtual bool setComponentsStyle(std::map<int, std::tuple<std::vector<int>, std::vector<int>, TreeSupportConfigG>>&  selectedConfigIdsMap, std::pair<bool,TreeSupportConfigG>& baseNewConfig ,EntityListImf& supportImfOut) = 0;


    //局部区域绘制  这个allFaceIndexSetIn参数要求是能包含红色区域覆盖到的所有面片
    virtual bool executePartAreaAddSupport(bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV, float error,std::set<int>& allFaceIndexSetIn,EntityListImf& supportImf)=0;
    virtual bool executePartAreaAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,AnycubicSupport::EntityListImf& supportTriOutImf)=0;
    virtual bool executePartAreaAddSupportWithNoParaSetModel(bool isAllAreaFaceNeedSupport,std::vector<std::pair<int,QVector3D>>& partAreaTipV,float error,std::set<int>& allFaceIndexSetIn,AnycubicSupport::EntityListImf& supportTriOutImf)=0;

    //划线支撑 std::vector<std::vector<QVector3D>>& drawPathV  ,std::vector<QVector3D> 一条线，这个线落在支撑库的坐标系下，从这个线上的点出发射到模型表面上，支撑库内部负责计算投射的点，用这些投射的点计算支撑。
    virtual bool executePaintLineAddSupport(bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut)=0;
    virtual bool executePaintLineAddSupportWithSetModel(const AnycubicSupport::SupportModelType &modelVec,bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut)=0;
    virtual bool executePaintLineAddSupportWithNoParaSetModel(bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D rayDir,std::vector<std::vector<QVector3D>>& drawPathV,EntityListImf& supportImfOut)=0;
    //等高线支撑，isPreview：是否为预览模式， hightP 鼠标在模型表面选中的位置，这个位置坐标系是支撑库内部的坐标系， intervalDis支撑锚点间距，isAllAreaFaceNeedSupport： 是否在开口向下的面片上加支撑，如果为false则只在符合悬垂角度的面片上加支撑，
    virtual bool executeEqualLineAddSupport(bool isPreview, bool isAllAreaFaceNeedSupport,float intervalDis,QVector3D hightP,EntityListImf& supportImfOut)=0;

};


}//namespace AnycubicSupport




#endif //TREE_SUPPORT_INTERFACE_H_
