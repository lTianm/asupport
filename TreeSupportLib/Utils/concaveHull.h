#ifndef CONCAVEHULL_H
#define CONCAVEHULL_H
#include "kdTree/KdTree.h"
#include "qvector3d.h"
#include "SupportBase.h"

using namespace std;
using Point = KdTree::Point;
using PointCloud = KdTree::PointCloud;
using Node = QVector3D;

//struct Node{
//    int id;
//    float cos;
//    QVector3D v;
//    Node():id(-1){}
//    Node(float x, float y, int id){
//        this->v.setX(x);
//        this->v.setY(y);
//        this->id = id;
////        this->selected = false;
//    }
//    Node(QVector3D v, int id){
//        this->v = v;
//        this->id = id;
////        this->selected = false;
//    }
//};

struct Line{
    Node start;
    Node end;
    int id_s;
    int id_e;
    Line(Node p1, Node p2, int id_s, int id_e){
        this->start = p1;
        this->end = p2;
        this->id_s = id_s;
        this->id_e = id_e;
    }

    float length(){
        return this->start.distanceToPoint(this->end);
    }

    bool operator==(Line l){
        return this->start == l.start&&this->end == l.end && this->id_s == l.id_s && this->id_e == l.id_e;
    }
};

class ConcaveHull {
public:
    ConcaveHull()=default;
    ConcaveHull(vector<QVector3D> points);
    ~ConcaveHull();
    void setPoint(vector<QVector3D> points);
    void setPoint(vector<Point> points);
    int generateConcaveHull();
    vector<QVector3D> concaveHullprocess(vector<QVector3D> points, int k);
//private:
    QVector3D getFirstPoint(vector<QVector3D> points);
    vector<QVector3D> getNearestNeighbors(vector<QVector3D> points, QVector3D point, int k);
//    vector<QVector3D> getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius);
    map<int, QVector3D> getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius);
    int sortByAngle(vector<QVector3D>&kNearestNeigbors, QVector3D currentPoint, QVector3D prePoint);

    bool boundingBoxIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    bool lineSegmentCross(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    bool lineIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);

    int gethull(vector<QVector3D> points, vector<QVector3D>& hull);


private:
    KdTree* _kdtree;
    PointCloud *_pointCloud;
};

#endif // CONCAVEHULL_H
