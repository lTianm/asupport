#ifndef CONCAVEHULL_H
#define CONCAVEHULL_H
#include "kdTree/KdTree.h"
#include "qvector3d.h"
//#include "SupportBase.h"
#include "Mesh/meshCommonArg.h"
#include <map>
using namespace std;
using Point = KdTree::Point;
using PointCloud = KdTree::PointCloud;
using Node = QVector3D;

struct Line{
    Node start;
    Node end;
    int id_s;
    int id_e;
    int tag;        //线段标志位
    Line(Node p1, Node p2, int id_s, int id_e, int tag){
        this->start = p1;
        this->end = p2;
        this->id_s = id_s;
        this->id_e = id_e;
        this->tag = tag;
    }

    float length(){
        return this->start.distanceToPoint(this->end);
    }

    bool operator==(Line l){
        return this->start == l.start&&this->end == l.end && this->id_s == l.id_s && this->id_e == l.id_e/* && this->tag == l.tag*/;
    }
};

class ConcaveHull {
public:
    ConcaveHull()=default;
    ConcaveHull(vector<QVector3D> points);
    ~ConcaveHull();
    void setPoint(vector<QVector3D> points);
    int generateConcaveHull(vector<QVector3D> points, vector<QVector3D> convex, vector<int> indices, float concavity, vector<QVector3D>& concaveHull);
    int generateConcaveHull(vector<QVector3D> points, vector<QVector3D> convex, vector<int> indices, float concavity, vector<pair<int,QVector3D>>& concaveHull);
    int expandConcaveHull(vector<pair<int,QVector3D>>& concaveHull, vector<QVector3D> convex, float offset, vector<QVector3D>& expand);
    static int expandPolyNoChangePSize(vector<QVector3D>& convex, float offset, vector<QVector3D>& expand);
    static vector<vector<QVector3D>> OffsetWithSameVertexCount( vector<vector<QVector3D>>& src_paths, double offset_distance);

private:
    QVector3D getFirstPoint(vector<QVector3D> points);
    vector<QVector3D> getNearestNeighbors(vector<QVector3D> points, QVector3D point, int k);
    vector<QVector3D> getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius, vector<QVector3D> exclusive);
    map<int, QVector3D> getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius);
    int sortByAngle(vector<QVector3D>&kNearestNeigbors, QVector3D currentPoint, QVector3D prePoint);
    bool boundingBoxIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    bool lineSegmentCross(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    bool lineIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    static QVector3D GetUnitNormal(const QVector3D& p1, const QVector3D& p2, bool is_outside = true);

private:
    KdTree* _kdtree;
    PointCloud *_pointCloud;
};

#endif // CONCAVEHULL_H
