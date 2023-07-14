#ifndef TREESUPPORTEXPORT_H
#define TREESUPPORTEXPORT_H

#include <QtCore/qglobal.h>
#include "StructImpTreeSupportDef.h"
#include <set>
#if defined(TreeSupport_LIBRARY)
#  define TreeSupport_EXPORT Q_DECL_EXPORT
#else
#  define TreeSupport_EXPORT Q_DECL_IMPORT
#endif

using namespace TreeSupportDef;

typedef struct _TreeSupportConfig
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

     float _supportUpLinkLenght = 2.f;//上接触link的长度
     float _supportUpLinkUpCircleR = 1.f; // 上接触的上底面半径
     float _supportUpLinkDownCircleR = 1.5f; // 上接触的下底面半径

     int _stickSearchPort = 60; // 树枝绕着垂线旋转探测，一周的探测方向等分成 _stickSearchPort个方向
     float _stickMaxHorizontalLength = 20.f; //树枝在水平方向的长度最大值
     float _stickMaxAngleToVertical = 45.f; // 树枝与垂直向下的方向最大的夹角，默认情况下以这个角度进行探测树枝，合并树枝时可能导致树枝与垂直向下方向夹角小于这个角度
     float _stickGrowStepLength = 0.5f; //树枝探测向树枝方向延伸的步长

     float _trunckUpCircleR = 1.5f; //树干的上底面的半径
     float _trunckDowmCircleR = 2.f; //树干的下底面的半径
     float _treeDowmBaseHeight = 0.5f; //底座高度


}TreeSupportConfig;


enum NodeArttibute
{
    LEAF_NODE = 0,  // 支撑点（叶子），树枝点，主干关节点，落地点，落于模型表面的点
    STICK_NODE = 1,
    JOINT_NODE = 2,
    BOTTOM_TO_GROUND_NODE = 3,
    BOTTOM_TO_MODEL_NODE = 4

};
//id在算法内部会有 map将其映射到各个控件的指针，用这个id快速查找控件，客户端传入初始化数据时，id不是算法库内部的id，算法库内部构建好数据后会为每个控件分配id，这个新id需要客户端做更新
//之后客户端做手动支撑操作时传入控件的id，算法内部即可知道对哪个控件做修改
typedef struct _TreeSupportNode
{
    int nodeId;
    QVector3D point;
    NodeArttibute attribute;
} TreeSupportNode;

typedef struct _TreeSupportNodeConnect
{
    int parentNodeId1; //需要按照父子节点关系
    int childNodeId2;
} TreeSupportNodeConnect;

typedef struct _SupportTree
{
    int treeId;
    std::vector<TreeSupportNodeConnect> treeNodeConnect;
} SupportTree;

typedef struct _SupportCrossBar
{
    int crossBarId;
    int startTreeId;
    int endTreeId;
    QVector3D startPoint;
    QVector3D endPoint;
} SupportCrossBar;

//配置，一个OneTreeGroup就是一种配置情况下产生的多个树状支撑，修改配置后再次新增的支撑是另外一组支撑,每组支撑的配置在算法库内部会有对应的id，每个节点会有采用哪个id的配置
//当多种配置状态的下树状支撑混合时，选中的控件中通过configID 便可以确定采用哪种配置
// configId 采用哪种类型的配置,这个字段目前感觉是在算法库内部的数据，一个nodeid，找到这个node所属的configID,从而找出绘制方法。

typedef struct _OneTreeGroup
{
    std::map<int,TreeSupportNode> SupportNodeMap;
    std::map<int,SupportTree> trunckMap;
    std::map<int,SupportCrossBar> crossBarMap;
    TreeSupportConfig config;
} OneTreeGroup;



class TreeSupport_EXPORT TreeSupportLibExport
{
public:
    static TreeSupportLibExport &instance();

    virtual ~TreeSupportLibExport();

    virtual bool  setTreeSupportData(std::vector<OneTreeGroup>& treeDataIn) = 0;
    virtual bool  getTreeSupportData(std::vector<OneTreeGroup>& treeDataOut) = 0;
    virtual bool executeAutoSupport(std::vector<GeomTriangle>& supportTriOut) = 0;
    virtual bool initAutoSupport(/* 补充输入参数*/) = 0;
    //鼠标点击的面片上的点，被点击的面片index，这个index是初始化传入模型数据中的面片数组中的索引，这个索引会在算法库内部映射到内部mesh中的faceID，supportTreeTriOut是手动生成的单根支撑
    virtual bool createOneTreeByHandle(QVector3D point,int faceIndex,std::vector<GeomTriangle>& supportTreeTriOut) = 0;

protected:
    TreeSupportLibExport();
public:

};

#endif
