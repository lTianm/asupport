#ifndef  TREE_SUPPORT_INTERFACE_H_
#define  TREE_SUPPORT_INTERFACE_H_

#include <vector>
//#include <function>
#include <QVector3D>
#include <array>


#if defined(TreeSupport_LIBRARY)
#  define TreeSupport_EXPORT Q_DECL_EXPORT
#else
#  define TreeSupport_EXPORT Q_DECL_IMPORT
#endif





//这个后面要删除掉
typedef struct _TreeSupportConfigMy
{
    float  _antiCollision = 0.5f; //防止材料过分曝光导致的碰撞，防碰撞处理
    int _port = 6; //将圆周分成port段,绘制柱体时使用的

    //悬垂面，最低点，线
    float _maxFaceDegree = 60.0f; //与垂直向下方向夹角小于 _maxFaceDegree的添加支撑
    int _neighborSearchNum = 5;  //判断局部最低点时，最多根据周围 _neighborSearchNum 领域做判断
    float _neighborSearchArea =2; //判断局部最低点时，最多根据周围面积 _neighborSearchArea 区域做判断
    float _minLineLength = 1;   //寻找线时，低于这个值的线条会被过滤
    float _areaInsideDensity = 0.2; // 悬垂面支撑区域内部的支撑点采样密度，保持点之间距离 areaInsideDensity  ，这个参数可能不用对外公布
     float _areaRoudDensity = 0.1;  // 悬垂面支撑区域边缘的支撑点采样密度，保持点之间距离 areaRoudDensity
     float _supportAreaBoundaryOffsetDis = 1.f; //悬垂面联通区域边缘向内偏置 _supportAreaBoundaryOffsetDis距离后开始加支撑
     float _supportLineSlantingAngle = 20.0f; // 局部最低线的倾斜角度阈值，超出这个值就不是局部最低线
     float _supportFaceBesidelineSlantingAngle = 5.0f;//局部最低线的两侧面片相对于最低线所在相对水平面的夹角
     float _supportFacesMinArea = 4.f; //一个悬垂面支撑区域的面积至少要达到 _supportFacesMinArea，否则被过滤

     float _supportUpLinkLenght = 1.f;//上接触link的长度
     float _supportUpLinkUpCircleR = 0.2f; // 上接触的上底面半径
     float _supportUpLinkDownCircleR = 0.5f; // 上接触的下底面半径

     int _stickSearchPort = 60; // 树枝绕着垂线旋转探测，一周的探测方向等分成 _stickSearchPort个方向
     float _stickMaxHorizontalLength = 20.f; //树枝在水平方向的长度最大值
     float _stickMaxAngleToVertical = 45.f; // 树枝与垂直向下的方向最大的夹角，默认情况下以这个角度进行探测树枝，合并树枝时可能导致树枝与垂直向下方向夹角小于这个角度
     float _stickGrowStepLength = 0.5f; //树枝探测向树枝方向延伸的步长
     float _supportStickUpCircleR = 0.3f; // 上接触的上底面半径
     float _supportStickDownCircleR = 0.5f; // 上接触的下底面半径

     float _trunckUpCircleR = 0.7f; //树干的上底面的半径
     float _trunckDowmCircleR = 0.9f; //树干的下底面的半径
     float _treeDowmBaseHeight = 0.5f; //底座高度
     float _treeDowmBaseCircleR = 0.5f; // 底座半径


}TreeSupportConfigMy;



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
        VERTICAL = 0,
        PERPENDICULAR = 1,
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
        CROSS_CONNECT = 0,
        ALTERNATE_CONNECT = 1
    };

    enum LocateOnUpperSurfaceType
    {
        ALLOWLOCATE = 0,
        AVOIDLOCATE
    };

    struct BreakPoint
    {
        bool  enabled = false;
        float height = 0.1f;
        float width = 0.28f;
        float startHeight = 0.1f;
        float endHeight = 0.1f;
    } breakPoint;

    struct ConnectTop
    {
        float distanceInPart = 0.1f;
        float topWidth = 0.3f;
        bool  ballContact = false;
        float ballDiameter = 0.5f;
        float length = 2.0f;
        ConnectTipType tipType = PERPENDICULAR;
        BreakPoint breakPoint;
    } connectTop;

    struct ConnectBottom
    {
        float distanceInPart = 0.1f;
        float topWidth = 0.3f;
        bool  ballContact = false;
        float ballDiameter = 0.5f;
        float length = 2.0f;
        BreakPoint breakPoint;
    } connectBottom;

    struct ConnectPlatform
    {
        bool  enabled = false;
        float	height = 1.0;
        float	radius = 1.0;
        float	slotAngle = 90;
    } connectPlatform;

    struct Connection
    {
        ConnectTop top;
        ConnectBottom bottom;
        ConnectPlatform platform;
    } connection;

    struct Brunch
    {
        int maxBrunchNum = 1;
        float topWidth = 1.2;
        float botWidth = 1.2;
    } brunch;

    struct Trunk
    {
        float topWidth = 1.2;
        float botWidth = 1.2;
        float maxHeight = 5;
        int heightType = 0;
        float maxBranchAngle = 45;
    } trunk;

    struct Bar
    {
        int polygonEdgeNumber = 6;
        Brunch brunch;
        Trunk trunk;
    } bar;

    struct CrossConnection
    {
        bool  enabled = false;
        CrossType crossType = MST_METHOD;
        CrossConnectType connectType = CROSS_CONNECT;
        float startHeight = 3.0f;
        float width = 0.3f;
        float angle = 45.0f;
        float interval = 5.0f;
    } crossConnection;

    struct BarFilter
    {
        bool filterShort = true;
        float shortSupportLength = 1.0;
        bool scaleSupportOnMesh = true;
        float scaleSupportOnMeshMaxLength = 3.0;
        float scale = 0.3;
    } barFilter;

    struct StructureBar
    {
        Connection	connect;
        Bar bar;
        CrossConnection cross;
        LocateOnUpperSurfaceType locateSurfaceType = ALLOWLOCATE;
        BarFilter filter;
    } structureBar;

    struct SupportParaBar
    {
        float criticalAngle = 45.0f; // degree
        float anchorDistance = 2.5f;
        float borderAnchorDistance = 2.5f;
        float borderOffset = 0.5f;
        float noSupportOffset = 2.0f;

        bool  reinforceLowestPts = false;
        float lowestAnchorDistance = 1.5f;
        float reinforceHeight = 2.0f;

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
        bool  enabled = false;
        float offset = 1.0f;
        float height = 0.5f;
        float slotAngle = 90.0f;
        BasePlateType type = RECTANGLE;
        bool enableHoles = false;
        float holeRadius = 1.0f;
        float holeInterval = 3.0f;
        int holeEdgeNum = 6;
        float projectHeight = 1;
    } supportParaBase;
};


//----------- 以下为节约内存， 通过 idToConfigMap 索引还原一份 TreeSupportConfig 整体配置;
typedef struct SubConfigContainer_
{
    std::vector<TreeSupportConfig::BreakPoint> breakPointConfigVec;
    std::vector<TreeSupportConfig::ConnectTop> connectTopConfigVec;
    std::vector<TreeSupportConfig::ConnectBottom> ConnectBottomConfigVec;
    std::vector<TreeSupportConfig::ConnectPlatform> ConnectPlatformConfigVec;
    std::vector<TreeSupportConfig::Brunch> BrunchConfigVec;
    std::vector<TreeSupportConfig::Trunk> TrunkConfigVec;
    std::vector<TreeSupportConfig::CrossConnection> CrossConnectionConfigVec;
    std::vector<TreeSupportConfig::BarFilter> BarFilterConfigVec;
    std::vector<TreeSupportConfig::SupportParaBar> SupportParaBarConfigVec;
}SubConfigContainer;

typedef struct SupportConfigGroup_    //TODO: Typeid ==> std::map<int, int>
{
    std::map<int, std::map<const type_info*,int>>  idToConfigMap;    // 一种condfig: std::map<const type_info*,int> ,const type_info* 是childConfig的类，例如“” 某个局部config类型 采用 某个序号版本状态的局部congfig,   std::map<config索引,一种config >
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
    STICK_NODE = 2, //节点的属性判断标准从下往上判断，bottomNode（落地与落模型）-->jointDownNode（主干的下方点，该点连接bottom点）-->jointUpNode(主干的上方点，该点不定义为树枝点)-->stickNode（树枝多层分叉时会出现这个性质的node,两层则直接jointUpNode连接到LinkNode） --->LinkNode（link的下方点）--->leafNode（支撑点位置）
    JOINT_UP_NODE = 3,
    JOINT_DOWN_NODE = 4,
    BOTTOM_TO_GROUND_NODE = 5,
    BOTTOM_TO_MODEL_NODE = 6

};


typedef struct TNode_
{
    NodeArttibute attribute;
    int           id;
    QVector3D     point;
    //int           configId;   //同一颗树上的节点可能因为之前合并走到一起，它们的配置可能不一样,但这种情况可以先不考虑，不同配置的树默认为不能合并，这样更符合需求，绘制过程也免去大量的搜索config对象耽误的时间
} TNode;

typedef struct TNodeConnect_
{
    int parentNodeId1; //需要按照父子节点关系
    int childNodeId2;
} TNodeConnect;

enum TreeAttribute
{
    NORMALTREE = 0,  //正常的支撑树
    RETROGRADE = 1 //退化型的
};

typedef struct Tree_
{
    int                         id;
    std::map<int,TNode>         nodeMap;
    std::vector<TNodeConnect>   connects;
    TreeAttribute               treeAttribute;
    int                         configId;  //默认一个树上的所有绘制来自同一个config版本
}Tree;

typedef struct CrossBar
{
    int        id;
    int        startTreeId;
    int        endTreeId;
    QVector3D  startPoint;
    QVector3D  endPoint;
    int        configId;
} CrossBar;


//每个crossbar 和 tree都有自己的configID
typedef struct TreeGroup_
{
    //std::vector<AnchorPoint>      anchorPoints; //不传，就遍历 treeMap.nodeMap->LEAF_NODE;
    std::map<int,Tree>            treeMap;
    std::map<int,CrossBar>        crossBarMap;
} TreeGroup;


//----------------------------------------------------------------------------------------------------
// 6. mesh场景树;
// ---------------------------------------------------------------------------------------------------
struct GeomTriangles{
    std::vector<std::array<float, 3>> vertices;
     int                         vertcount;
    std::vector<std::array<int, 3>>   faces;
     int                         facecount;
};

enum GeomTrianglesType{
    MAIN_MESH = 0,
    HOLLOW_MESH,
    TEXT_MESH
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

enum SphereAttribute{
    Top = 1,
    Bott = 2,
    Join = 3    //关节
};

struct SphereEntity{
    SphereAttribute     attribute;
    int                 nodeId;
    GeomTriangles             triGeo;
};

enum  ConeAttribute{
    UpLink = 1, //这是对一根连接杆的属性，区别于节点属性
    DownLink = 2,
    Stick = 3,
    Trunk = 4,
    Ground = 5,
    Cross = 6
};

struct ConeEntity{
    ConeAttribute    attibute;
    TNodeConnect     nodeConnect;
    GeomTriangles          triGeo;
};

struct TreeEntity{
    int treeId;
    std::vector<ConeEntity>     cones;
    std::vector<SphereEntity>   spheres;
};

typedef  std::vector<TreeEntity>          TreeEntityList;
///=================================================================================================================================
class TreeSupport_EXPORT TreeSupportLibExport
{
public:
    virtual ~TreeSupportLibExport() = 0;
    //自动支撑;
    virtual bool  setTreeGroups(const TreeGroup& treeDataIn,const SupportConfigGroup& config) = 0; //config id list
    virtual bool  getTreeGroups(TreeGroup& treeDataOut,SupportConfigGroup& config)const = 0;
    virtual bool  executeAutoSupport(TreeEntityList& supportTriOut) = 0;  //id - GeomTriangles 映射表，适应手动支撑;
    virtual bool  setModel(const SupportModelType &model) = 0;
    virtual bool  initConfig(const TreeSupportConfig &config) = 0;
    virtual bool  updateConfig(const TreeSupportConfig &config) = 0; //可以通过传入childconfig 的类型 typeInfo的指针来告诉内部修改哪组配置，免去算法内部的一个个值的比较，客户端通过界面操作知道配置值发生的变更

    //手动支撑;
    virtual bool addTreeByHandle(QVector3D point, int faceIndex, GeomTrianglesType meshType, TreeEntity& supportTreeTriOut) = 0; //id - GeomTriangles 映射表;  因为同一个操作对象中有主体，内壳，刻字标签，三份数据在TreeSupportLib需要靠 meshType区分
    virtual bool changeTreeByHandle() = 0;
    virtual bool delTreeByHandle() = 0;

};


}//namespace AnycubicSupport
#endif //TREE_SUPPORT_INTERFACE_H_
