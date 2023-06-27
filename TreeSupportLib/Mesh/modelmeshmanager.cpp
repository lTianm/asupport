#include "Mesh/modelmeshmanager.h"
#include <QList>

ModelMeshManager &ModelMeshManager::instance()
{
    static ModelMeshManager mng;
    return mng;
}

//几何三角面片数据转化为 mesh 中的面片
void ModelMeshManager::addFaceWithModelImport(const GeomTriangle& trig, OpenMesh::FaceHandle& face)
{

    OpenMesh::VertexHandle handle[3];
    for(int i = 0; i < 3; ++i) { //三个点坐标加入 mesh，得出三个点
        divManager.tryAddPoint(mesh, trig.vertex[i], handle[i]);
    }
    if(handle[1].idx() == handle[2].idx() || handle[1].idx() == handle[0].idx() || handle[0].idx() == handle[2].idx())
    {
       // ModelMeshManager::throwErrorWithSave("mesh has novalid face");
    }
    face = mesh.add_face(handle[0], handle[1], handle[2]);


}
void ModelMeshManager::triToMesh(const QList<GeomTriangle>& triList)
{

   QList<GeomTriangle>::const_iterator itr =   triList.constBegin();
    OpenMesh::FaceHandle facetemp;
    for(;itr!= triList.constEnd();itr++)
    {
        ModelMeshManager::instance().addFaceWithModelImport(*itr,facetemp);
        if(facetemp.is_valid())
        {
           // meshFaceToTriIdMap[facetemp.idx()] = itr;
        }
    }

}
bool ModelMeshManager::copyMesh()
{
    meshPre = mesh;
    return true;
}


void ModelMeshManager::clear()
{
    mesh.clear();
    meshPre.clear();
    divManager.clear();
}


