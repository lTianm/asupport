#include "concaveHull.h"
#include <set>
#include <map>
#include <stdlib.h>
#include <iostream>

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
    int cnt = 0;
    _pointCloud->pts.clear();
    for (auto&p  : points) { //points 射中模型的投影点
        Point newP;
        newP.x = p.x();
        newP.y = p.y();
        newP.z = p.z();
        _pointCloud->pts.push_back(newP);
    }
    _kdtree->buildIndex(*_pointCloud); //投影点，xoy平面上的点

    set<int> selectedId;
    for (auto&id : indices) { //convex 凸包中的点 在 points 中的序号集合
        selectedId.insert(id);
    }

    vector<Line> initHull;
    for (int i = 0; i < convex.size(); ++i) { //用凸包 去初始化 凹包，由凸包向内凹陷得到凹包
        int next = (i+1)%convex.size();
        Node start(convex[i]);
        Node end(convex[next]);
        initHull.push_back(Line(start,end,i,next,i));
    }

    //    float concavity = 0.80;
    bool lineSplited = false;
    do{
        cnt++;
        vector<Line> tempLines = initHull;
        sort(tempLines.begin(), tempLines.end(),[](Line&l1,Line&l2){ //凹包tempLines的边长从大到小排序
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
            vector<pair<int, QVector3D>> cands; //splitLine 的中点进行附近点搜索
            map<int, QVector3D> neighbors = getNeighborsInRadius(points, mid, splitLine.length()/2.0);
            for (auto& p : neighbors) {
                if(selectedId.find(p.first)!=selectedId.end()){
                    continue;
                }

                QVector3D v1 = start - p.second;
                QVector3D v2 = end - p.second;
                double cos = QVector3D::dotProduct(v1.normalized(),v2.normalized());// / (v1.length()*v2.length());

                //if(false || (cos-concavity)<1e-6){ //钝角加入， 搜索到的点与 splitLine 两端构成钝角的保留
                if( cos < std::cos(Math3DHelper::angleToRadian(60))){ //允许向里面凹陷存在 60 夹角的凹陷角度
                    cands.push_back(p);
                }
            }

            if(cands.size()<=0){
                continue;
            }
            sort(cands.begin(), cands.end(),[start,end](pair<int, QVector3D>&cand1, pair<int, QVector3D>&cand2){
                QVector3D v1 = start - cand1.second; //与splitLine两端端点的 张角 从大到小排序,这样可以保证找到的种子点会优先找 splitLine轻微内陷的点，不至于内陷弯曲的折角太大导致嵌入到很里面去，这样内陷后不会超越跨过某些投影点，使得找到的种子点都在外围边缘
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
                    if(e.id_e != splitLine.id_s){ //找到的种子点即将产生的新的边（start, p.second）（p.second, end）不会和原有的假定的凹包相交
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
                    selectedId.insert(p.first); //p.first 作为凹陷过程被选中的凹陷落脚点
                    QVector3D newPoint = p.second;
                    auto iter = find(initHull.begin(), initHull.end(),splitLine);
                    iter = initHull.erase(iter); //原先凹包的那条种子边先删除，再插入内陷后新增的两条line

                    iter = initHull.emplace(iter,Line(start,newPoint,splitLine.id_s, p.first, splitLine.tag)); //原先的 splitLine 向内收缩塌陷成两个line
                    initHull.emplace(iter+1,Line(newPoint,end, p.first, splitLine.id_e, splitLine.tag));
                    break; //一条种子边进行一次凹陷成功后，for (auto& p : cands)  就算完成任务，结束退出
                }
                else
                {
                    lineSplited = lineSplited;
                }
            }
        }

        //test check
        /*
        vector<QVector3D> concavehullCopy;
        concaveHull.clear(); //导出 凹包, 0序号的点开始pushback
        concaveHull.push_back(make_pair(initHull[0].tag, initHull[0].start));
        for (auto&e : initHull) {
            concaveHull.push_back(make_pair(e.tag,e.end));
        }
        concaveHull.pop_back();
        QString pathTemp4 = "D:\\zyl\\modelData\\supportModelData\\outputData\\concaveHull_";
        pathTemp4 += QString::number(cnt)+".obj";
        for(auto& ele:concaveHull)
        {
            concavehullCopy.push_back(ele.second);
        }
        MeshCommonArg::writeClosePolygen(concavehullCopy,pathTemp4.toStdString());
        */



    }while(lineSplited);

    concaveHull.clear(); //导出 凹包, 0序号的点开始pushback
    concaveHull.push_back(make_pair(initHull[0].tag, initHull[0].start));
    for (auto&e : initHull) {
        concaveHull.push_back(make_pair(e.tag,e.end));
    }
    concaveHull.pop_back();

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
    float radiusSqr = radius * radius;  //半径的平方搜索
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    _kdtree->radiusSearch(pt,radiusSqr,indexDistances);
    for (auto&item : indexDistances) {
        neigborIds.insert(item.first);
    }
    float distance = radiusSqr;
    while(neigborIds.size()<=0 && distance<radiusSqr*100){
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
            dir.normalize();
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
        if(find(convex.begin(), convex.end(),point)!=convex.end()){ //凹包上的点如果在凸包中
            //expand.push_back(expandConvex[tag]);  //注释取消这行代码看着好像会让凹包的扩张线异常
            continue;
        }
        QVector3D norm = edgeNormals[tag];
        expand.push_back(point+offset*norm);
    }

    return 1;
}
//目前只剩下投影面积在调用这个函数
int ConcaveHull::expandPolyNoChangePSize(vector<QVector3D>& convex, float offset, vector<QVector3D>& expandConvexOut)
{
    vector<QVector3D> verNormals;
    vector<QVector3D> expandConvex;
    vector<QVector3D> expand;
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
            dir.normalize();
            //float length = offset / abs(cross); //cross数值可以很小，会造成非常大的length,需要考虑这个问题如何解决？？
            float length = offset ;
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
        /*  //test check
        QVector3D p = expandPoint;
        if(std::abs(p[0])>500.f ||std::abs(p[1])>500.f || std::abs(p[2])>500.f)
        {
            std::cout <<"zyl expandPolyNoChangePSize 22222222222222222222222221111  big 500"<<std::endl;
        }
        */

        verNormals.push_back(dir);
        expandConvex.push_back(expandPoint);
    }

    vector<QVector3D> edgeNormals;
    for (int i = 0; i < verNormals.size(); ++i) {
        int next = (i+1)%convex.size();
        edgeNormals.push_back((verNormals[i]+verNormals[next]).normalized());
    }

    for (int i=0; i<convex.size();i++) {
        QVector3D point = convex[i];
        //QVector3D norm = edgeNormals[i];
        QVector3D norm = verNormals[i];
        expand.push_back(point+offset*norm);
    }

    expandConvexOut = expandConvex;
    //expandConvexOut = expand;

    return 1;
}



// 计算两点组成的向量的单位法向量（向外膨胀为正方向） 用很大的整数 1e6 放大
QVector3D ConcaveHull::GetUnitNormal(const QVector3D& p1, const QVector3D& p2, bool is_outside)
{
    // 计算方向向量
    int64_t dx = p2[0] - p1[0];
    int64_t dy = p2[1] - p1[1];
    // 向量长度
    double len = sqrt(dx*dx + dy*dy);
    if (len < 1e-6) return QVector3D(0, 0,0); // 避免除零

    // 法向量（垂直于方向向量）：(dy, -dx) 为外法向，(-dy, dx) 为内法向
    QVector3D normal;
    if (is_outside) {
        normal[0] = static_cast<int64_t>(dy / len);
        normal[1] = static_cast<int64_t>(-dx / len);
    } else {
        normal[0] = static_cast<int64_t>(-dy / len);
        normal[1] = static_cast<int64_t>(dx / len);
    }
    return normal;
}

// 逐顶点偏移：保证顶点数与原始一致,该函数豆包搜索的，调试没通过
vector<vector<QVector3D>> ConcaveHull::OffsetWithSameVertexCount( vector<vector<QVector3D>>& src_paths, double offset_distance)
{

    constexpr float kScale = 1.0e6f;
    offset_distance *= kScale;
    for(auto& path:src_paths)
    {
        for(auto& p:path)
        {
            p[0] *= kScale;
            p[1] *= kScale;
            p[2] *= kScale;
        }
    }
    vector<vector<QVector3D>> result;
    for (const auto& path : src_paths) {
        vector<QVector3D> offset_path;
        size_t n = path.size();
        if (n < 3) { // 忽略非多边形（点/线）
            result.push_back(path);
            continue;
        }

        // 遍历每个顶点，计算偏移后的位置
        for (size_t i = 0; i < n; ++i) {
            // 获取当前顶点的前后相邻顶点（闭合多边形，最后一个顶点的下一个是第一个）
            size_t prev_idx = (i == 0) ? n-1 : i-1;
            size_t next_idx = (i == n-1) ? 0 : i+1;
            const QVector3D& p_prev = path[prev_idx];
            const QVector3D& p_curr = path[i];
            const QVector3D& p_next = path[next_idx];

            // 计算当前顶点两侧边的法向量
            QVector3D normal1 = GetUnitNormal(p_prev, p_curr);
            QVector3D normal2 = GetUnitNormal(p_curr, p_next);

            // 两个法向量的平均方向（避免顶点处偏移方向突变）
            double avg_nx = (normal1[0] + normal2[0]) / 2.0;
            double avg_ny = (normal1[1] + normal2[1]) / 2.0;
            // 归一化平均法向量
            double avg_len = sqrt(avg_nx*avg_nx + avg_ny*avg_ny);
            if (avg_len < 1e-6) {
                avg_nx = normal1[0];
                avg_ny = normal1[1];
            } else {
                avg_nx /= avg_len;
                avg_ny /= avg_len;
            }

            // 沿平均法向量偏移指定距离
            QVector3D offset_p;
            offset_p[0] = static_cast<int64_t>(p_curr[0] + avg_nx * offset_distance);
            offset_p[1] = static_cast<int64_t>(p_curr[1] + avg_ny * offset_distance);
            offset_path.push_back(offset_p);
        }
        result.push_back(offset_path);
    }

    for(auto& path:result)
    {
       for(auto& p:path)
        {
            p[0] /= kScale;
            p[1] /= kScale;
            p[2] /= kScale;
       }
    }
    return result;
}

