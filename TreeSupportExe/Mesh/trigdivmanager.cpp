#include "trigdivmanager.h"
#include "Mesh/meshCommonArg.h"
#include "Mesh/modelmeshmanager.h"
#include <QDebug>
#include<qdebug.h>
//此处之前没有 vMapTemp(comp)，引起了一个bug,但这个bug按理应该很频繁的出现，但实际是偶尔出现，以至于难找出原因
TrigDivManager::TrigDivManager():comp(FLT_MIN), vMap(comp),vMapTemp(comp)
{
}

std::map<OpenMesh::Vec3d, OpenMesh::VertexHandle, CmpVec>& TrigDivManager::getVMap()
{
    return vMap;
}

//得到点坐标p对应的点V的关联的半边
//halfEdges 存入逆时针方向上，点p的对向边
void TrigDivManager::getEdges(MyMesh &mesh, const OpenMesh::Vec3d &p,
                              std::vector<OpenMesh::SmartHalfedgeHandle> &halfEdges)
{
    OpenMesh::VertexHandle v;
    if ((vMapIt=vMap.find(p)) == vMap.end()) {
        v = mesh.add_vertex(p);
        vMap[p] = v; // vMap 存放（点坐标，verthandle）的映射
    } else {
        v = vMapIt->second;
    }
    for(auto f : mesh.voh_range(v)) { //得到点坐标p对应的点V的关联的半边,这个半边的起点是 P点。openmesh文档中给出的是从v点 出发（outgoing）的半边，而半边结构体中蕴含的点是半边的终点
        halfEdges.push_back(f.next());
    }
}
//得到点坐标p 关联的 verhandle
bool TrigDivManager::getVertex(const OpenMesh::Vec3d &p,
               OpenMesh::VertexHandle &vhandle)
{
    if((vMapIt=vMap.find(p)) == vMap.end()) return false;
    vhandle = vMapIt->second;
    return true;
}

bool TrigDivManager::PointExist(const OpenMesh::Vec3d &point)
{
    return (vMapIt=vMap.find(point)) != vMap.end();
}
//将 mesh 中的点加入到 vMap中，构成（点坐标，点handle）的映射
void TrigDivManager::tryAddPointToList(MyMesh &mesh)
{
    for(auto v : mesh.vertices())
        if(!PointExist(mesh.point(v)))
            vMap[mesh.point(v)] = v;
}
//找到通过两点v1,v2的边的序号
bool TrigDivManager::getEdgeIndex(
        const MyMesh &mesh,
        const OpenMesh::VertexHandle &v1,
        const OpenMesh::VertexHandle &v2,
        int &index)
{
    for(auto e1 : mesh.ve_range(v1)) { //点关联的半边
        for(auto e2 : mesh.ve_range(v2)) {
            if(e1.idx() == e2.idx()) {  //两点关联的半边index相同，则找到两点的边
                index = e1.idx();
                return true;
            }
        }
    }
    return false;
}
//点v的坐标更新为 增加向量值nor
void TrigDivManager::updatePoint(MyMesh &mesh, const OpenMesh::VertexHandle &v,
                 const OpenMesh::Vec3d &nor)
{
    OpenMesh::Vec3d &p = mesh.point(v);
    p += nor;
}

//将半边e 的终点 坐标修改为 p+nor
void TrigDivManager::updatePointOfHalfEdge(MyMesh &mesh,
                           const OpenMesh::HalfedgeHandle &e,
                           const OpenMesh::Vec3d &p,
                           const OpenMesh::Vec3d &nor)
{
    OpenMesh::VertexHandle vv;
    tryAddPoint(mesh, p + nor, vv);
    mesh.set_vertex_handle(e, vv); //半边e中包含的点是终点
}

void TrigDivManager::clear()
{
    vMap.clear();
}

//尝试 坐标point生成点 加入 mesh
bool TrigDivManager::tryAddPoint(MyMesh &mesh, const QVector3D &point)
{
    OpenMesh::VertexHandle v;
    return tryAddPoint(mesh, point, v);
}

bool TrigDivManager::tryAddPoint(MyMesh &mesh, const QVector3D &point, OpenMesh::VertexHandle &v)
{
    return tryAddPoint(mesh, OpenMesh::Vec3d{point.x(), point.y(), point.z()}, v);
}
//尝试 坐标point生成点 加入 mesh
bool TrigDivManager::tryAddPoint(MyMesh &mesh, const OpenMesh::Vec3d &point)
{
    OpenMesh::VertexHandle v;
    return tryAddPoint(mesh, point, v);
}
//把坐标point 加入mesh，生成点 v，并同步更新vmap， 若vMap中已经有点point,那么说明mesh中已经有这个点，直接返回vmap中查找到的点v
bool TrigDivManager::tryAddPoint(MyMesh &mesh, const OpenMesh::Vec3d &point, OpenMesh::VertexHandle &v)
{
    if ((vMapIt=vMap.find(point)) == vMap.end()) {
        v = mesh.add_vertex(point);
        vMap[point] = v;
    }
    else {
        v = vMapIt->second;
        return false;
    }

    return true;
}
bool TrigDivManager::tryAddPointTemp(const OpenMesh::Vec3d &point, const OpenMesh::VertexHandle& v)
{
    if ((vMapItTemp=vMapTemp.find(point)) == vMapTemp.end()) {
        vMapTemp[point] = v;
    }
    else {
       // v = vMapItTemp->second;
        return false;
    }

    return true;
}
bool TrigDivManager::getVertexTemp(const OpenMesh::Vec3d &p,
               OpenMesh::VertexHandle &vhandle)
{
    if((vMapItTemp=vMapTemp.find(p)) == vMapTemp.end()) return false;
    vhandle = vMapItTemp->second;
    return true;
}
bool TrigDivManager::checkPointVertHandleValidTemp(MyMesh &mesh)
{
    for(auto& ele: vMapTemp)
    {
        OpenMesh::Vec3d p = mesh.point(ele.second);
        double len = Math3DHelper::distance(p,ele.first);
        if(len > 1e-14)
            return false;
    }

    for(auto& ele: vMapTemp)
    {
        OpenMesh::VertexHandle vhandle;
        getVertexTemp(ele.first,
                       vhandle);
        if(ele.second != vhandle)
            return false;
        OpenMesh::Vec3d p = mesh.point(vhandle);
        double len = Math3DHelper::distance(p,ele.first);
        if(len > 1e-14)
            return false;

    }
    return true;
}
bool TrigDivManager::checkPointVertHandleValidTemp(MyMesh &mesh,OpenMesh::Vec3d& p)
{
    bool res = checkPointVertHandleValidTemp(mesh);

    OpenMesh::VertexHandle vhandle;
    getVertexTemp(p,
                   vhandle);

    OpenMesh::Vec3d pNew = mesh.point(vhandle);
    double len = Math3DHelper::distance(p,pNew);

    OpenMesh::VertexHandle vhandle2;
    std::map<OpenMesh::Vec3d, OpenMesh::VertexHandle, CmpVec>::iterator vMapItTemp2;
    vMapItTemp2 = vMapTemp.find(p);
    OpenMesh::VertexHandle vhandle3 = vMapTemp[p];
    if(vMapItTemp2 == vMapTemp.end())
    {
        vMapItTemp2 = vMapItTemp2;
    }
    else
    {
        vhandle2 = vMapItTemp2->second;
    }

    bool qdebugBool = true;
    for(auto& ele: vMapTemp)
    {
        if(!comp(p,ele.first) && !comp(ele.first,p)) //相等
        {
            qdebugBool = false;
            p=p;
        }
        if(std::abs(p[0]-ele.first[0])<1e-12 && std::abs(p[1]-ele.first[1])<1e-12 &&std::abs(p[2]-ele.first[2])<1e-12)
        {
             qdebugBool = false;
            p=p;
        }
            double lenSame = Math3DHelper::distance(p,ele.first);
        if(lenSame < 1e-4)
        {
            OpenMesh::VertexHandle vhandle;
            getVertexTemp(ele.first,
                           vhandle);
            if(ele.second != vhandle)
            {
                vhandle = vhandle;
            }
            OpenMesh::Vec3d p = mesh.point(vhandle);
            double lenTemp = Math3DHelper::distance(p,ele.first);
            if(len > 1e-14)
                lenTemp = lenTemp;
        }


    }

    if(qdebugBool)
    {
        for(auto& ele: vMapTemp)
        {
          //  qDebug()<<"handle="<<ele.second.idx()<<" "<<ele.first[0]<<" "<<ele.first[1]<<" "<<ele.first[2];
        }
    }
    if(len > 1e-14)
        return false;
    return res;

}
OpenMesh::VertexHandle TrigDivManager::checkVertByReferPoint(MyMesh &mesh, const QVector3D &referPoint)
{
    bool isFindrefPoint = false;
    for(auto &p : mesh.all_vertices()) {
        const OpenMesh::Vec3d &pp = mesh.point(p);

        if(std::abs(pp[0] - referPoint[0]) > 0.0001f) continue;
        if(std::abs(pp[1] - referPoint[1]) > 0.0001f) continue;
        if(std::abs(pp[2] - referPoint[2]) > 0.0001f) continue;
        isFindrefPoint = true;
        return p;
    }
    MeshCommonArg::write(ModelMeshManager::instance().getMesh(),"D:\\gaussSmooth\\findFailGaussSmoothAddDecrease.obj");

    return OpenMesh::VertexHandle();
}
OpenMesh::VertexHandle TrigDivManager::checkVertByReferPoint(MyMesh &mesh, const OpenMesh::Vec3d &referPoint)
{
    bool isFindrefPoint = false;
    for(auto &p : mesh.all_vertices()) {
        const OpenMesh::Vec3d &pp = mesh.point(p);

        if(std::abs(pp[0] - referPoint[0]) > 0.0001f) continue;
        if(std::abs(pp[1] - referPoint[1]) > 0.0001f) continue;
        if(std::abs(pp[2] - referPoint[2]) > 0.0001f) continue;
        isFindrefPoint = true;
        return p;
    }
   // MeshCommonArg::write(ModelMeshManager::instance().getMesh(),"D:\\gaussSmooth\\findFailGaussSmoothAddDecrease.obj");

    return OpenMesh::VertexHandle();
}

bool TrigDivManager::addFace(std::vector<OpenMesh::VertexHandle> vhandles,
                             MyMesh &mesh, int pointIndex, const OpenMesh::VertexHandle &v)
{
    size_t p1Index, p2Index;
    p1Index = (pointIndex + 1) % 3;
    p2Index = (pointIndex + 2) % 3;

    std::vector<OpenMesh::VertexHandle>  vNewhandles;
    vNewhandles.clear();
    vNewhandles.reserve(3);
    vNewhandles.push_back(vhandles[p1Index]);
    vNewhandles.push_back(vhandles[p2Index]);
    vNewhandles.push_back(v);
    mesh.add_face(vNewhandles);

    return true;
}
