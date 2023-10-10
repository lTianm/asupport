#include "concaveHull.h"
#include <set>
#define PI acos(-1)
static float crossproduct(const QVector3D& v1, const QVector3D& v2) {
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
        if ((compare_point.y() - original_point.y()) < 1e-6) {
            original_point = compare_point;
            key = i;
        }
    }
    swap(points[key], points[0]);
    //根据极角排序
    sort(points.begin() + 1, points.end(), [original_point](QVector3D& p1, QVector3D& p2) {
        QVector3D vec1 = p1 - original_point;
        QVector3D vec2 = p2 - original_point;
        float cross = crossproduct(vec1.normalized(), vec2.normalized());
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
        while (crossproduct(vec1.normalized(), vec2.normalized()) <= 1e-6) { // Vector(res[len - 2], pointList[i])  在 Vector(res[len - 2], res[len - 1])的右边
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

int ConcaveHull::generateConcaveHull(vector<QVector3D> points, vector<QVector3D> convex, vector<int> indices, float concavity, vector<QVector3D>& concaveHull){
    _pointCloud->pts.clear();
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
    for (int i = 0; i < convex.size(); ++i) {
        int next = (i+1)%convex.size();
        Node start(convex[i]);
        Node end(convex[next]);
        initHull.push_back(Line(start,end,i,next,i));
    }

//    float concavity = 0.80;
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
        for (int i = 0;i < tempLines.size();i++) {
            Line splitLine = tempLines[i];
            if(splitLine.length() < 5){
                //continue;
            }
            QVector3D start = splitLine.start;
            QVector3D end = splitLine.end;

            QVector3D mid = (start+end)/2.0;
            vector<pair<int, QVector3D>> cands;
            map<int, QVector3D> neighbors = getNeighborsInRadius(points, mid, splitLine.length()/2.0);
            for (auto& p : neighbors) {
                if(selectedId.find(p.first)!=selectedId.end()){
                    continue;
                }

                QVector3D v1 = start - p.second;
                QVector3D v2 = end - p.second;
                double cos = QVector3D::dotProduct(v1.normalized(),v2.normalized());// / (v1.length()*v2.length());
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
                double cos1 = QVector3D::dotProduct(v1.normalized(),v2.normalized());// / (v1.length()*v2.length());
                double cos2 = QVector3D::dotProduct(v3.normalized(),v4.normalized());// / (v3.length()*v4.length());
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

                    iter = initHull.emplace(iter,Line(start,newPoint,splitLine.id_s, p.first, splitLine.tag));
                    initHull.emplace(iter+1,Line(newPoint,end, p.first, splitLine.id_e, splitLine.tag));
                    break;
                }
            }
        }
    }while(lineSplited);

    concaveHull.clear();
    concaveHull.push_back(initHull[0].start);
    for (auto&e : initHull) {
        concaveHull.push_back(e.end);
    }
    concaveHull.pop_back();

    return 1;
}

int ConcaveHull::generateConcaveHull(vector<QVector3D> points, vector<QVector3D> convex, vector<int> indices, float concavity, vector<pair<int,QVector3D>>& concaveHull){
    _pointCloud->pts.clear();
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
    for (int i = 0; i < convex.size(); ++i) {
        int next = (i+1)%convex.size();
        Node start(convex[i]);
        Node end(convex[next]);
        initHull.push_back(Line(start,end,i,next,i));
    }

    //    float concavity = 0.80;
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
        for (int i = 0;i < tempLines.size();i++) {
            Line splitLine = tempLines[i];
            if(splitLine.length() < 1.0){
                continue;
            }
            QVector3D start = splitLine.start;
            QVector3D end = splitLine.end;

            QVector3D mid = (start+end)/2.0;
            vector<pair<int, QVector3D>> cands;
            map<int, QVector3D> neighbors = getNeighborsInRadius(points, mid, splitLine.length()/2.0);
            for (auto& p : neighbors) {
                if(selectedId.find(p.first)!=selectedId.end()){
                    continue;
                }

                QVector3D v1 = start - p.second;
                QVector3D v2 = end - p.second;
                double cos = QVector3D::dotProduct(v1.normalized(),v2.normalized());// / (v1.length()*v2.length());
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
                double cos1 = QVector3D::dotProduct(v1.normalized(),v2.normalized());// / (v1.length()*v2.length());
                double cos2 = QVector3D::dotProduct(v3.normalized(),v4.normalized());// / (v3.length()*v4.length());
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

                    iter = initHull.emplace(iter,Line(start,newPoint,splitLine.id_s, p.first, splitLine.tag));
                    initHull.emplace(iter+1,Line(newPoint,end, p.first, splitLine.id_e, splitLine.tag));
                    break;
                }
            }
        }
    }while(lineSplited);

    concaveHull.clear();
    concaveHull.push_back(make_pair(initHull[0].tag, initHull[0].start));
    for (auto&e : initHull) {
        concaveHull.push_back(make_pair(e.tag,e.end));
    }
    concaveHull.pop_back();

    return 1;
}

vector<QVector3D> ConcaveHull::concaveHullprocess(vector<QVector3D> points, int k){
    vector<QVector3D> hull;
    vector<QVector3D> tempPoints(points);
    QVector3D firstpoint = getFirstPoint(tempPoints);
    hull.push_back(firstpoint);
    QVector3D currentPoint = firstpoint;
    auto iter = find(tempPoints.begin(), tempPoints.end(),firstpoint);
    tempPoints.erase(iter);

    QVector3D prePoint = QVector3D(currentPoint.x()+5.0,currentPoint.y(), currentPoint.z());

    int step =2;
    while ((firstpoint != currentPoint || step == 2)&&tempPoints.size()>0) {
        if(step == 5){
            tempPoints.push_back(firstpoint);
        }
        vector<QVector3D> kNNeighbors = getNearestNeighbors(tempPoints, currentPoint, k);
        sortByAngle(kNNeighbors, currentPoint, prePoint);
        bool intersect = true;
        int i = 1;
//        printf("k:%d\n",k);
//        printf("step:%d\n",step);
//        printf("size:%d\n",tempPoints.size());
        while (intersect == true && i<kNNeighbors.size()) {
            i++;
            if(kNNeighbors[i-1] == prePoint){
                continue;
            }
            int isLast = 0;
            if(kNNeighbors[i-1] == firstpoint){
                isLast = 1;
            }
            int j = 2;
            intersect = false;
            while (intersect == false && j<(hull.size()-isLast)) {
                intersect = lineIntersect(hull[step-2], kNNeighbors[i-1], hull[step-2-j], hull[step-j-1]);
                j++;
            }
        }

        if(intersect == true){
            //return concaveHullprocess(points,k+1);
        }
        prePoint = currentPoint;
        currentPoint = kNNeighbors[i-1];
        hull.push_back(currentPoint);
        auto iter = find(tempPoints.begin(), tempPoints.end(),currentPoint);
        tempPoints.erase(iter);
        step++;
    }

    for (auto& p : points) {
        bool inHull = inPolygon(hull,p);
        if(!inHull){
            return concaveHullprocess(points,k+1);
        }
    }
    hull.pop_back();
    return hull;
}

int ConcaveHull::generateConcaveHull(vector<QVector3D> points, float radius, vector<QVector3D>& concaveHull){
    QVector3D firstpoint = getFirstPoint(points);
    concaveHull.push_back(firstpoint);
    QVector3D currentPoint = firstpoint;

    _pointCloud->pts.clear();
    for (auto&p  : points) {
        Point newP;
        newP.x = p.x();
        newP.y = p.y();
        newP.z = p.z();
        _pointCloud->pts.push_back(newP);
    }
    _kdtree->buildIndex(*_pointCloud);

    vector<QVector3D> neighbors;
//    float radius = 1.0;
    //QVector3D prePoint = QVector3D(currentPoint.x()+5.0,currentPoint.y(), currentPoint.z());
    vector<QVector3D> exclusive;
    bool firstRound = true;
    while (firstpoint != currentPoint || firstRound == true) {
        firstRound = false;
        QVector3D p = currentPoint;
        exclusive.clear();
        neighbors = getNeighborsInRadius(points,p,radius,exclusive);
        //sortByAngle(neighbors, currentPoint, prePoint);
        sort(neighbors.begin(), neighbors.end(), [currentPoint](QVector3D& p1, QVector3D& p2) {
            QVector3D vec1 = p1 - currentPoint;
            QVector3D vec2 = p2 - currentPoint;
            float cross = crossproduct(vec1.normalized(), vec2.normalized());
            if (cross > 1e-6) {
                return true;
            }
            else if (std::abs(cross) < 1e-6) {
                if (currentPoint.distanceToPoint(p1) < currentPoint.distanceToPoint(p2))
                    return true;
            }
            return false;
        });

        for (auto& candidate : neighbors) {
            QVector3D temp = candidate;
            double s_2 = std::pow((p.x() - temp.x()), 2) +
                         std::pow((p.y() - temp.y()), 2);
            double h = std::pow((radius * radius / s_2 - 0.25), 0.5);
            double x2 = p.x() + 0.5 * (temp.x() - p.x()) - h * (temp.y() - p.y());
            double y2 = p.y() + 0.5 * (temp.y() - p.y()) - h * (p.x() - temp.x());
            double x3 = p.x() + 0.5 * (temp.x() - p.x()) + h * (temp.y() - p.y());
            double y3 = p.y() + 0.5 * (temp.y() - p.y()) + h * (p.x() - temp.x());
            QVector3D c1(x2,y2,0);
            QVector3D c2(x3,y3,0);
            exclusive.push_back(p);
            exclusive.push_back(temp);
            auto n1 = getNeighborsInRadius(points, c1, radius, exclusive);
            auto n2 = getNeighborsInRadius(points, c2, radius, exclusive);
            if(n1.size()==0 || n2.size()==0){
                concaveHull.push_back(temp);
                //prePoint = currentPoint;
                currentPoint = temp;
                break;
            }
        }
    }
    return 1;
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
    _pointCloud->pts.clear();
    for (auto&p  : points) {
        Point newP;
        newP.x = p.x();
        newP.y = p.y();
        newP.z = p.z();
        _pointCloud->pts.push_back(newP);
    }
    _kdtree->buildIndex(*_pointCloud);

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

vector<QVector3D> ConcaveHull::getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius, vector<QVector3D> exclusive){
    Point pt;
    pt.x = point.x();
    pt.y = point.y();
    pt.z = point.z();
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    float distance = radius;
    while(indexDistances.size()<=0 && distance<radius*100){
        distance*=2;
        _kdtree->radiusSearch(pt,distance,indexDistances);
    }

    vector<QVector3D> neighors;
    for (int i = 0; i < indexDistances.size(); ++i) {
        uint32_t index = indexDistances[i].first;
        QVector3D neighnor = points[index];
        if(neighnor == point || find(exclusive.begin(), exclusive.end(), neighnor) != exclusive.end()){
            continue;
        }
        neighors.push_back(neighnor);
    }
    return neighors;
}

map<int, QVector3D> ConcaveHull::getNeighborsInRadius(vector<QVector3D> points, QVector3D point, float radius){
    set<uint32_t> neigborIds;

    Point pt;
    pt.x = point.x();
    pt.y = point.y();
    pt.z = point.z();

    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    _kdtree->radiusSearch(pt,radius,indexDistances);
    for (auto&item : indexDistances) {
        neigborIds.insert(item.first);
    }
    float distance = radius;
    while(neigborIds.size()<=0 && distance<radius*100){
        _kdtree->radiusSearch(pt,distance,indexDistances);
        for (auto&item : indexDistances) {
            neigborIds.insert(item.first);
        }
        distance*=2;
    }

    map<int, QVector3D> neighors;
    for (uint32_t index : neigborIds) {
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
//        v1.normalize();
//        v2.normalize();
//        v3.normalize();
        float angle1 = atan2(crossproduct(v1.normalized(),v2.normalized()), QVector3D::dotProduct(v1.normalized(),v2.normalized()));
        if(angle1<0){
            angle1 += 2*PI;
        }
        float angle2 = atan2(crossproduct(v1.normalized(),v3.normalized()), QVector3D::dotProduct(v1.normalized(),v3.normalized()));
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

    return crossproduct(ad.normalized(),cd.normalized())*crossproduct(bd.normalized(),cd.normalized())<=0;
}

bool ConcaveHull::lineIntersect(QVector3D a, QVector3D b, QVector3D c, QVector3D d){

    return boundingBoxIntersect(a,b,c,d) && lineSegmentCross(a,b,c,d);
}

int ConcaveHull::expandConcaveHull(vector<pair<int,QVector3D>>& concaveHull, vector<QVector3D> convex, float offset, vector<QVector3D>& expand){
    vector<QVector3D> verNormals, expandConvex;
    int num = convex.size();
    QVector3D vec1,vec2;
    for (int i = 0; i < num; i++) {
        if (i == 0) {
            vec1 = convex[num - 1] - convex[i];
            vec2 = convex[i + 1] - convex[i];
        }
        else if (i == num - 1) {
            vec1 = convex[i - 1] - convex[i];
            vec2 = convex[0] - convex[i];
        }
        else
        {
            vec1 = convex[i - 1] - convex[i];
            vec2 = convex[i + 1] - convex[i];
        }

        double cross = crossproduct(vec1.normalized(), vec2.normalized());
        QVector3D expandPoint, dir;
        bool checkDirect;
        if (cross == 0){
            dir = QVector3D(vec1.y(),-vec1.x(),vec1.z());
            dir.normalize();
            expandPoint = convex[i] + offset * dir;
            checkDirect = inPolygon(convex,expandPoint);
            if(offset<0){
                checkDirect = !checkDirect;
            }
            if(checkDirect){
                expandPoint = convex[i] - offset * dir;
                dir = -dir;
            }
        }else{
            dir = vec1.normalized() + vec2.normalized();
            float length = offset / abs(cross);
            expandPoint = convex[i] + length * dir;
            checkDirect = inPolygon(convex,expandPoint);
            if(offset<0){
                checkDirect = !checkDirect;
            }
            if(checkDirect){
                expandPoint = convex[i] - length * dir;
                dir = -dir;
            }
        }
        verNormals.push_back(dir);
        expandConvex.push_back(expandPoint);
    }

    vector<QVector3D> edgeNormals;
    for (int i = 0; i < verNormals.size(); ++i) {
        int next = (i+1)%convex.size();
        edgeNormals.push_back((verNormals[i]+verNormals[next]).normalized());
    }

    for (auto&item : concaveHull) {
        int tag = item.first;
        QVector3D point = item.second;
        if(find(convex.begin(), convex.end(),point)!=convex.end()){
            //expand.push_back(expandConvex[tag]);
            continue;
        }
        QVector3D norm = edgeNormals[tag];
        expand.push_back(point+offset*norm);
    }

    return 1;
}


