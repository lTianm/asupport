#include "concaveHull.h"
#include <unordered_set>
#define PI acos(-1)
static float crossproduct(QVector3D& v1, QVector3D& v2) {
    return v1.x() * v2.y() - v1.y() * v2.x();
}
static int clamp(double x)
{
    if(fabs(x)<1e-6)
        return 0;
    else
        return x<0?-1:1;
}

static bool onSegment(const QVector3D& P1,const QVector3D& P2,const QVector3D& Q)
{
    QVector3D v1 = P1 - Q;
    QVector3D v2 = P2 - Q;
    return clamp(crossproduct(v1,v2))==0 && clamp(QVector3D::dotProduct(v1,v2))<=0;
}

static bool inPolygon(const vector<QVector3D> hull, const QVector3D point){
    bool flag = false;
    QVector3D P1,P2;
    int num = hull.size();
    for(int i=0,j=num-1;i<=num-1;j=i++)
    {
        P1 = hull[i];
        P2 = hull[j];
        if(onSegment(P1, P2, point))
            return true; //点在多边形一条边上
        if( (clamp(P1.y()-point.y())>0 != clamp(P2.y()-point.y())>0)
            && clamp(point.x() - (point.y()-P1.y())*(P1.x()-P2.x())/(P1.y()-P2.y())-P1.x())<0)
            flag = !flag;
    }
    return flag;
}

int convexHull(vector<QVector3D>&points, vector<QVector3D>& polygon, vector<int>& indices) {
    if(points.size()<3){
        return -1;
    }
    int key = 0;
    QVector3D original_point = points[key];
    for (int i = 1; i < points.size(); i++) {//定位横纵坐标都最小的点
        QVector3D compare_point = points[i];
        if ((compare_point.x() - original_point.x()) < 1e-6 ||
            (std::abs(compare_point.x() - original_point.x()) < 1e-6 && (compare_point.y() - original_point.y()) < 1e-6)) {
            original_point = compare_point;
            key = i;
        }
    }
    swap(points[key], points[0]);
    //根据极角排序
    sort(points.begin() + 1, points.end(), [original_point](QVector3D& p1, QVector3D& p2) {
        QVector3D vec1 = p1 - original_point;
        QVector3D vec2 = p2 - original_point;
        float cross = crossproduct(vec1, vec2);
        if (cross > 1e-6) { //  叉积大于0 则p2在p1逆时针方向，为左旋; p1排在p2的前面
            return true;
        }
        else if (std::abs(cross) < 1e-6) {// 叉积=0， 则两点在同一条线上，取距离较短的，小于是true,大于是false
            if (original_point.distanceToPoint(p1) < original_point.distanceToPoint(p2))
                return true;
        }
        return false;
    });

    polygon.push_back(points[0]);
    polygon.push_back(points[1]);
    indices.push_back(0);
    indices.push_back(1);

    for (int i = 2; i < points.size(); i++) {
        int len = polygon.size();
        QVector3D vec1 = polygon[len - 1] - polygon[len - 2];
        QVector3D vec2 = points[i] - polygon[len - 2];
        while (crossproduct(vec1, vec2) <= 1e-6) { // Vector(res[len - 2], pointList[i])  在 Vector(res[len - 2], res[len - 1])的右边
            polygon.pop_back();
            indices.pop_back();
            len = polygon.size();
            if (len < 2)
                break;
            vec1 = polygon[len - 1] - polygon[len - 2];
            vec2 = points[i] - polygon[len - 2];
        }
        polygon.push_back(points[i]);
        indices.push_back(i);
    }

    return 1;
}

ConcaveHull::ConcaveHull(vector<QVector3D> points){
    _kdtree = new KdTree();
    _pointCloud = new PointCloud;
//    for (auto&p  : points) {
//        Point newP;
//        newP.x = p.x();
//        newP.y = p.y();
//        newP.z = p.z();
//        _pointCloud->pts.push_back(newP);
//    }
//    _kdtree->buildIndex(*_pointCloud);
}

ConcaveHull::~ConcaveHull(){
    if(_pointCloud){
        delete _pointCloud;
    }
}

//int findLongstEdge(vector<Line> lines, Line& line){
//    float length = 0;
//    int index = -1;
//    for (int i = 0; i < lines.size(); ++i) {
//        float len = lines[i].length();
//        if(len>length){
//            index=i;
//            length = len;
//        }
//    }
//    line = lines[index];
//    return index;
//}

int ConcaveHull::gethull(vector<QVector3D> points, vector<QVector3D>& hull){
    vector<QVector3D> poly;
    vector<int> indices;
    int result = convexHull(points, poly, indices);

    for (auto&p  : points) {
        Point newP;
        newP.x = p.x();
        newP.y = p.y();
        newP.z = p.z();
        _pointCloud->pts.push_back(newP);
    }
    _kdtree->buildIndex(*_pointCloud);

    set<int> selectedId;
    for (auto&id : indices) {
        selectedId.insert(id);
    }

    vector<Line> initHull;
    for (int i = 0; i < poly.size(); ++i) {
        int next = (i+1)%poly.size();
        Node start(poly[i]);
        Node end(poly[next]);
        initHull.push_back(Line(start,end,i,next));
    }

    float concavity = -0.80;
    bool lineSplited = false;
    do{
        vector<Line> tempLines = initHull;
        sort(tempLines.begin(), tempLines.end(),[](Line&l1,Line&l2){
            if(l1.length()>l2.length()){
                return true;
            }
            return false;
        });
        lineSplited = false;
        for (int i=0;i<tempLines.size();i++) {
            Line splitLine = tempLines[i];
            QVector3D start = splitLine.start;
            QVector3D end = splitLine.end;

            QVector3D mid = (start+end)/2;
            vector<pair<int, QVector3D>> cands;
            map<int, QVector3D> neighbors = getNeighborsInRadius(points, mid, splitLine.length()*1.0);
            for (auto& p : neighbors) {
                if(selectedId.find(p.first)!=selectedId.end()){
                    continue;
                }

                QVector3D v1 = start - p.second;
                QVector3D v2 = end - p.second;
                double cos = QVector3D::dotProduct(v1,v2) / (v1.length()*v2.length());
                if(cos-concavity<1e-6){
                    cands.push_back(p);
                }
            }

            if(cands.size()<=0){
                continue;
            }
            sort(cands.begin(), cands.end(),[start,end](pair<int, QVector3D>&cand1, pair<int, QVector3D>&cand2){
                QVector3D v1 = start - cand1.second;
                QVector3D v2 = end - cand1.second;
                QVector3D v3 = start - cand2.second;
                QVector3D v4 = end - cand2.second;
                double cos1 = QVector3D::dotProduct(v1,v2) / (v1.length()*v2.length());
                double cos2 = QVector3D::dotProduct(v3,v4) / (v3.length()*v4.length());
                if(cos1 < cos2){
                    return true;
                }
                return false;
            });
            for (auto& p : cands) {
                bool intersect = false;
                for (auto& e : initHull) {
                    if(e == splitLine){
                        continue;
                    }
                    if(e.id_e != splitLine.id_s){
                        intersect = lineIntersect(start, p.second, e.start, e.end);
                    }
                    if(e.id_s != splitLine.id_e){
                        intersect |= lineIntersect(p.second, end, e.start, e.end);
                    }
                    if(intersect){
                        break;
                    }
                }
                if(!intersect){
                    lineSplited = true;
                    selectedId.insert(p.first);
                    QVector3D newPoint = p.second;
                    auto iter = find(initHull.begin(), initHull.end(),splitLine);
                    iter = initHull.erase(iter);

                    iter = initHull.emplace(iter,Line(start,newPoint,splitLine.id_s, p.first));
                    initHull.emplace(iter+1,Line(newPoint,end, p.first, splitLine.id_e));
                    break;
                }
            }
        }
    }while(lineSplited);

    hull.push_back(initHull[0].start);
    for (auto&e : initHull) {
        hull.push_back(e.end);
    }
    hull.pop_back();
    reverse(hull.begin(),hull.end());

    return 1;
}

vector<QVector3D> ConcaveHull::concaveHullprocess(vector<QVector3D> points, int k){
    vector<QVector3D> hull;
    vector<QVector3D> tempPoints(points);
    QVector3D firstpoint = getFirstPoint(tempPoints);
    hull.push_back(firstpoint);
    QVector3D currentPoint = firstpoint;
    QVector3D prePoint = QVector3D(currentPoint.x()-5.0,currentPoint.y(), currentPoint.z());

    int step =2;
    while ((firstpoint != currentPoint || step == 2)/*&&tempPoints.size()>0*/) {
        if(step == 5){
            //tempPoints.push_back(firstpoint);
        }
        vector<QVector3D> kNNeighbors = getNearestNeighbors(tempPoints, currentPoint, k);
        sortByAngle(kNNeighbors, currentPoint, prePoint);
        bool intersect = true;
        int i = 1;
//        while (intersect == true && i<kNNeighbors.size()) {
//            i++;
//            if(kNNeighbors[i-1] == prePoint){
//                continue;
//            }
//            int isLast = 0;
//            if(kNNeighbors[i-1] == firstpoint){
//                isLast = 1;
//            }
//            int j = 2;
//            intersect = false;
//            //while (intersect == false && j<(hull.size()-isLast)) {
//                //intersect = lineIntersect(hull[step-2], kNNeighbors[i-1], hull[step-2-j], hull[step-j-1]);
//                //j++;
//            //}
//        }

        if(intersect == true){
//            return concaveHullprocess(points,k+1);
        }
        printf("step:%d,k:%d\n", step, k);
        prePoint = currentPoint;
        currentPoint = kNNeighbors[i-1];
        hull.push_back(currentPoint);
        step++;
    }
    hull.pop_back();
    for (auto& p : points) {
        bool inHull = inPolygon(hull,p);
        if(!inHull){
            return concaveHullprocess(points,k+1);
        }
    }

    return hull;
}

QVector3D ConcaveHull::getFirstPoint(vector<QVector3D> points){
    QVector3D firstPoint = points[0];
    for (int i = 1; i < points.size(); i++) {//纵坐标最小的点
        QVector3D compare_point = points[i];
        if ((compare_point.y() - firstPoint.y()) < 1e-6)
        {
            firstPoint = compare_point;
        }
    }
    return firstPoint;
}

vector<QVector3D> ConcaveHull::getNearestNeighbors(vector<QVector3D> points, QVector3D point, int k){
    Point pt;
    pt.x = point.x();
    pt.y = point.y();
    pt.z = point.z();
    vector<uint32_t> outputIndex(k);
    vector<Scalar> outputDisSq(k);
    _kdtree->knnSearch(pt,k,outputIndex,outputDisSq);

    vector<QVector3D> neighors;
    for (int i = 0; i < outputIndex.size(); ++i) {
        uint32_t index = outputIndex[i];
        QVector3D neighnor = points[index];
        if(neighnor == point){
            continue;
        }
        neighors.push_back(neighnor);
    }
    return neighors;
}

//vector<QVector3D> ConcaveHull::getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius){
//    Point pt;
//    pt.x = point.x();
//    pt.y = point.y();
//    pt.z = point.z();
//    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
//    _kdtree->radiusSearch(pt,radius,indexDistances);

//    vector<QVector3D> neighors;
//    for (int i = 0; i < indexDistances.size(); ++i) {
//        uint32_t index = indexDistances[i].first;
//        QVector3D neighnor = points[index];
//        if(neighnor == point){
//            continue;
//        }
//        neighors.push_back(neighnor);
//    }
//    return neighors;
//}

map<int, QVector3D> ConcaveHull::getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius){
    Point pt;
    pt.x = point.x();
    pt.y = point.y();
    pt.z = point.z();
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    _kdtree->radiusSearch(pt,radius,indexDistances);

    map<int, QVector3D> neighors;
    for (int i = 0; i < indexDistances.size(); ++i) {
        uint32_t index = indexDistances[i].first;
        QVector3D neighnor = points[index];
        if(neighnor == point){
            continue;
        }
        neighors.insert(make_pair(index,neighnor));
    }
    return neighors;
}

int ConcaveHull::sortByAngle(vector<QVector3D> &kNearestNeighbors, QVector3D currentPoint, QVector3D prePoint){
    sort(kNearestNeighbors.begin(), kNearestNeighbors.end(), [currentPoint, prePoint](QVector3D& p1, QVector3D&p2){
        QVector3D v1 = prePoint - currentPoint;
        QVector3D v2 = p1 - currentPoint;
        QVector3D v3 = p2 - currentPoint;
        float angle1 = atan2(crossproduct(v1,v2), QVector3D::dotProduct(v1,v2));
        if(angle1<0){
            angle1 += 2*PI;
        }
        float angle2 = atan2(crossproduct(v1,v3), QVector3D::dotProduct(v1,v3));
        if(angle2<0){
            angle2 += 2*PI;
        }
        if(angle1>angle2){
            return false;
        }else if (angle1 == angle2 && v2.length()<=v3.length()){
            return false;
        }
        return true;
    });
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


