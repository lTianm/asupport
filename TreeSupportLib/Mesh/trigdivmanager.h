#ifndef TRIGDIVMANAGER_H
#define TRIGDIVMANAGER_H

#include "math3dhelper.h"
#include "meshDef.h"
#include <QVector3D>


class TrigDivManager;




class CmpVec
{
    // FLT_MIN
public:
    explicit CmpVec(double _eps = 1e-24) : eps_(_eps) {} //1e-15

    bool operator()( const Traits::Point& _v0, const Traits::Point& _v1 ) const
    {
        if (fabs(_v0[0] - _v1[0]) <= eps_)
        {
            if (fabs(_v0[1] - _v1[1]) <= eps_)
            {
                return (_v0[2] < _v1[2] - eps_);
            }
            else return (_v0[1] < _v1[1] - eps_);
        }
        else return (_v0[0] < _v1[0] - eps_);
    }

private:
  float eps_;
};

class TrigDivManager
{
public:
    TrigDivManager();
    void getEdges(MyMesh &mesh, const Traits::Point &p,
                   std::vector<OpenMesh::SmartHalfedgeHandle> &halfEdges);
    bool getVertex(const Traits::Point &p,
                   OpenMesh::VertexHandle &vhandle);
    OpenMesh::VertexHandle checkVertByReferPoint(MyMesh &mesh, const QVector3D &referPoint);
    OpenMesh::VertexHandle checkVertByReferPoint(MyMesh &mesh, const Traits::Point &referPoint);

    bool PointExist(const Traits::Point &point);

    void tryAddPointToList(MyMesh &mesh);

    bool tryAddPoint(MyMesh &mesh, const QVector3D &point);
    bool tryAddPoint(MyMesh &mesh, const QVector3D &point, OpenMesh::VertexHandle &v);
    bool tryAddPoint(MyMesh &mesh, const Traits::Point &point);
    bool tryAddPoint(MyMesh &mesh, const Traits::Point &point, OpenMesh::VertexHandle &v);

    bool addFace(std::vector<OpenMesh::VertexHandle> vhandles,
                 MyMesh &mesh, int pointIndex, const OpenMesh::VertexHandle &v);

    bool getEdgeIndex(const MyMesh &mesh,
                      const OpenMesh::VertexHandle &v1,
                      const OpenMesh::VertexHandle &v2,
                      int &index);

    void updatePoint(MyMesh &mesh, const OpenMesh::VertexHandle &v,
                     const Traits::Point &nor);

    void updatePointOfHalfEdge(MyMesh &mesh,
                               const OpenMesh::HalfedgeHandle &e,
                               const Traits::Point &p,
                               const Traits::Point &nor);

    void clear();
    bool tryAddPointTemp(const Traits::Point &point, const OpenMesh::VertexHandle& v);
    bool getVertexTemp(const Traits::Point &p,OpenMesh::VertexHandle &vhandle);
    bool checkPointVertHandleValidTemp(MyMesh &mesh);
    bool checkPointVertHandleValidTemp(MyMesh &mesh,Traits::Point& p);
    std::map<Traits::Point, OpenMesh::VertexHandle, CmpVec>& getVMap();




private:
    CmpVec comp;
    std::map<Traits::Point, OpenMesh::VertexHandle, CmpVec> vMap;
    std::map<Traits::Point, OpenMesh::VertexHandle, CmpVec>::iterator vMapIt;
    std::map<Traits::Point, OpenMesh::VertexHandle, CmpVec> vMapTemp;
    std::map<Traits::Point, OpenMesh::VertexHandle, CmpVec>::iterator vMapItTemp;
};

#endif // TRIGDIVMANAGER_H
