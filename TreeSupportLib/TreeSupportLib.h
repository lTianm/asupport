#ifndef TREESUPPORTLIB_H
#define TREESUPPORTLIB_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include "Utils/clipper.hpp"
#include <QList>

#include <unordered_set>
#include <QMatrix4x4>
#include "Utils/kdTree/KdTree.h"
#include "TreeSupportSearchTip.h"
#include "TreeSupportCollisionHelper.h"
#include "TreeSupportDrawHelper.h"
#include "TreeSupportOneTreeHelper.h"

using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

class TreeMy;






///////////////////////////////
typedef TreeMy* TreeMyPtr;
class TreeMergeSetHashCal
{
 public:
     size_t operator()(const TreeMyPtr & v) const
 {
  return 1;
}
};
class TreeMergeSetComp
{
public:

    static void updateDistance(float distance) {
         _distance = distance;
    }
    bool operator()(const TreeMyPtr & ele1,const TreeMyPtr& ele2) const
    {
         float dis = Math3DHelper::distance(ele1->supportTip.point,ele2->supportTip.point);
         return dis < _distance;
    }
private:
    static float _distance;
};



class  TreeSupportLib :public AnycubicSupport::TreeSupportLibExport
{
public:

    void setTreeSupportConfig(TreeSupportConfigMy config);
    void initTreeSupport( MyMesh& mesh);
    void cleanTreeSupport(); //清除不需要再用的动态申请的内存
    static bool clearSupportScene();

     bool initConfig(const TreeSupportConfig &config);
     bool initConfigGroup(const AnycubicSupport::SupportConfigGroup& configGroupIn,std::map<int,int>& oldToNewIDMap);
     TreeSupportConfigMy getTreeSupportConfig();

     //自动支撑;
    bool  setTreeGroups(const AnycubicSupport::TreeGroup& treeDataIn,const AnycubicSupport::SupportConfigGroup& config); //config id list
     bool  getTreeGroups(AnycubicSupport::TreeGroup& treeDataOut,AnycubicSupport::SupportConfigGroup& config)const ;
     bool  executeAutoSupport(AnycubicSupport::TreeEntityList& supportTriOut); //id - GeomTriangles 映射表，适应手动支撑;
     bool  setModel(const AnycubicSupport::SupportModelType &model);
     bool  updateConfig(const TreeSupportConfig &config);

     //手动支撑;
     bool addTreeByHandle(QVector3D point, int faceIndex, GeomTrianglesType meshType, TreeEntity& supportTreeTriOut); //id - GeomTriangles 映射表;
     bool changeTreeByHandle()  {return true;}
     bool delTreeByHandle() {return true;}
     ~TreeSupportLib();
     TreeSupportLib();
public:
    void boundary2DInterpolation(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<QVector2D>>& contoursOut);
private:
    bool executeAutoSupport2(MyMesh& mesh,GeomTrianglesType type,TreeEntityList& treeEntityList);
    bool executeAutoSupport3(MyMesh& mesh,GeomTrianglesType type,TreeEntityList& treeEntityList);

       bool adjustTrunck(MyMesh& mesh,TreeMy*& tree,DrawTreePara& para);
    static int getID();
    void clearTreeSupport();  //清除所有动态申请的内存
    bool mergeTree(std::vector<TreeMy*>& treeVec);
    bool mergeTreeFast(std::vector<TreeMy*>& treeVec);

    bool mergeTree_old(std::vector<TreeMy*>& treeVec);
    bool connectTree(std::vector<TreeMy*>& treeVec);
private:
    TreeSupportCollisionHelper collisionCheckHelpler;
    TreeSupportOneTreeHelper oneTreeHelper;
    TreeSupportDrawHelper drawHelper;
    ////////////////生成树 start
   //QList<Node*> m_nodelis;  //存放节点链表
   //QList<Tree*> m_trunckList; //  存放树干列表
   std::map<int,NodeMy*> m_idToNodeMap; //通过id 快速找到对应node地址
   std::map<int,TreeMy*> m_idToTreeMap;
   std::map<int,CrossBarMy*> m_idToCrossBarMap;

   std::map<GeomTrianglesType,MyMesh> m_meshMap;
    std::map<GeomTrianglesType,QMatrix4x4> m_meshMatrixMap;
    std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle>> m_upFaceSMap;
   std::map<GeomTrianglesType, std::map<int,int>> m_triIndexToFaceIDMapS;
   std::map<GeomTrianglesType, std::map<int,int>> m_faceIDToTriIndexMapS;
   TreeSupportSearchTip tipSearchHelpler;

   int faceIdClick;  //测试手动支撑用的
   OpenMesh::Vec3d pointClick;

};

#endif //
