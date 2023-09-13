#include "concaveHull.h"
static float crossproduct(QVector3D& v1, QVector3D& v2) {
    return v1.x() * v2.y() - v1.y() * v2.x();
}


ConcaveHull::ConcaveHull(vector<QVector3D> points){
    for (auto&p  : points) {
        Point newP;
        newP.x = p.x();
        newP.y = p.y();
        newP.z = p.z();
        _points.push_back(newP);
    }
    _kdtree = new KdTree();
    PointCloud pcloud;
    pcloud.pts = _points;
    _kdtree->buildIndex(pcloud);
}

ConcaveHull::~ConcaveHull(){

}

vector<QVector3D> ConcaveHull::concaveHullprocess(vector<QVector3D> points, int k){
    vector<QVector3D> hull;




    return hull;
}

Point ConcaveHull::getFirstPoint(){
    Point firstPoint = _points[0];
    for (int i = 1; i < _points.size(); i++) {//纵坐标最小的点
        Point compare_point = _points[i];
        if ((compare_point.y - firstPoint.y) < 1e-6)
        {
            firstPoint = compare_point;
        }
    }
    return firstPoint;
}

vector<Point> ConcaveHull::getNearestNeighbors(Point point, int k){
    Vector vp;
    vp[0] = point.x;
    vp[1] = point.y;
    vp[2] = point.z;
    vector<uint32_t> outputIndex;
    vector<Scalar> outputDisSq;
    _kdtree->knnSearch(vp,k,outputIndex,outputDisSq);

    vector<Point> neighors;
    for (int i = 0; i < outputIndex.size(); ++i) {
        uint32_t index = outputIndex[i];
        neighors.push_back(_points[index]);
    }
    return neighors;
}

int ConcaveHull::sortByAngle(vector<Point> kNearestNeighbors, Point currentPoint, Point prePoint){
    vector<QVector3D> neighbors;
    for (auto& p : kNearestNeighbors) {
        neighbors.push_back(QVector3D(p.x,p.y,p.z));
    }
    QVector3D current = QVector3D(currentPoint.x, currentPoint.y, currentPoint.z);
    QVector3D pre= QVector3D(prePoint.x, prePoint.y, prePoint.z);
    sort(neighbors.begin(), neighbors.end(), [current, pre](QVector3D& p1, QVector3D&p2){
        QVector3D v1 = pre - current;
        QVector3D v2 = p1 - current;
        QVector3D v3 = p2 - current;
        float angle1 = asin(crossproduct(v1,v2)/(v1.length()* v2.length()));
        float angle2 = asin(crossproduct(v1,v3)/(v1.length()* v3.length()));
        if(angle1>angle2){
            return true;
        }else if (angle1 == angle2 && v1.length()<v2.length()){
            return true;
        }
        return false;
    });
    kNearestNeighbors.clear();
    for (auto& p : neighbors) {
        Point point;
        point.x = p.x();
        point.y = p.y();
        point.z = p.z();
        kNearestNeighbors.push_back(point);
    }
    return 1;
}

bool ConcaveHull::boundingBoxIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d){
    return !(min(a.x(),b.x()) > max(c.x(),d.x())||
           max(a.x(),b.x()) < min(c.x(),d.x())||
           min(a.y(),b.y()) > max(c.y(),d.y())||
            max(a.y(),b.y()) < min(c.y(),d.y()));
}

bool ConcaveHull::lineSegmentCross(QVector3D a, QVector3D b, QVector3D c, QVector3D d){
    QVector3D ad = a-d;
    QVector3D bd = b-d;
    QVector3D cd = c-d;

    return crossproduct(ad,cd)*crossproduct(bd,cd)<=0;
}

bool ConcaveHull::lineIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d){

    return boundingBoxIntersect(a,b,c,d) && lineSegmentCross(a,b,c,d);
}
