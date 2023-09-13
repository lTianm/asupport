#ifndef CONCAVEHULL_H
#define CONCAVEHULL_H
#include "kdTree/KdTree.h"
#include "qvector3d.h"

using namespace std;
using Point = KdTree::Point;
using PointCloud = KdTree::PointCloud;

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
    Point getFirstPoint();
    vector<Point> getNearestNeighbors(Point point, int k);
    int sortByAngle(vector<Point> kNearestNeigbors, Point currentPoint, Point prePoint);

    bool boundingBoxIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    bool lineSegmentCross(QVector3D a, QVector3D b, QVector3D c, QVector3D d);
    bool lineIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d);

private:
    vector<Point> _points;
    KdTree* _kdtree;
};

#endif // CONCAVEHULL_H
