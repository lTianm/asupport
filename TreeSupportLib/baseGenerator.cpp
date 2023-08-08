#include "baseGenerator.h"

using namespace std;

//struct SupportParaBase
//{
//    bool  enabled = false;//是否启用底板
//    float offset = 1.0f; //底板偏置
//    float height = 0.5f; //底板高度
//    float slotAngle = 90.0f; //底板槽角
//    BasePlateType type = RECTANGLE; //底部类型
//    bool enableHoles = false; //是否打洞
//    float holeRadius = 1.0f;   // 孔洞半径
//    float holeInterval = 3.0f;//洞的间距
//    int holeEdgeNum = 6; //洞的多边形边数
//    float projectHeight = 1; //投影高度，投影类型底座中，从模型的投影高度位置夹取以下部分进行投影
//} supportParaBase;

typedef vector<QVector3D> Polygon;
QVector3D original_point;

static float crossproduct(QVector3D& v1, QVector3D& v2) {
    return v1.x() * v2.y() - v1.y() * v2.x();
}

Polygon convexHull(vector<QVector3D>& pointset) {
    int key = 0;
    QVector3D original_point = pointset[key];
    for (int i = 1; i < pointset.size(); i++) {//定位横纵坐标都最小的点
        QVector3D compare_point = pointset[i];
        if ((compare_point.x() - original_point.x()) < 1e-6 ||
            (std::abs(compare_point.x() - original_point.x()) < 1e-6 && (compare_point.y() - original_point.y()) < 1e-6)) {
            original_point = compare_point;
            key = i;
        }
    }
    swap(pointset[key], pointset[0]);
    //sort(pointset.begin() + 1, pointset.end(), compare_polar_angle);//根据极角排序
    sort(pointset.begin() + 1, pointset.end(), [original_point](QVector3D& p1, QVector3D& p2) {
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

    std::vector<QVector3D> res;
    res.push_back(pointset[0]);
    res.push_back(pointset[1]);

    for (int i = 2; i < pointset.size(); i++) {
        int len = res.size();
        QVector3D vec1 = res[len - 1] - res[len - 2];
        QVector3D vec2 = pointset[i] - res[len - 2];
        while (crossproduct(vec1, vec2) <= 1e-6) { // Vector(res[len - 2], pointList[i])  在 Vector(res[len - 2], res[len - 1])的右边
            res.pop_back();
            len = res.size();
            if (len < 2)
                break;
            vec1 = res[len - 1] - res[len - 2];
            vec2 = pointset[i] - res[len - 2];
        }
        res.push_back(pointset[i]);
    }

    return res;
}

Polygon minAreaBoundingRectangle(vector<QVector3D>& points)
{
    vector<pair<double, Polygon>> boundRec;

    Polygon boundary = convexHull(points);
    //boundary.push_back(boundary[0]);

    for (int i = 0; i < boundary.size() - 1; i++)
    {
        QVector3D p1 = boundary[i + 1] - boundary[i];

        //最上顶点
        QVector3D up = boundary[i];
        double uparea = DBL_MIN;
        for (int j = 0; j < boundary.size() - 1; j++)
        {
            QVector3D p2 = boundary[j] - boundary[i];
            double areaj = abs(p1.x() * p2.y() - p2.x() * p1.y());
            if (uparea < areaj)
            {
                up = boundary[j];
                uparea = areaj;
            }
        }

        //最右边顶点
        QVector3D right = boundary[i + 1];
        double rightshadow = DBL_MIN;
        for (int j = 0; j < boundary.size() - 1; j++)
        {
            QVector3D p3 = boundary[j] - boundary[i];
            double dot = (p1.x() * p3.x() + p1.y() * p3.y()) / p1.length();
            if (rightshadow < dot)
            {
                right = boundary[j];
                rightshadow = dot;
            }
        }

        //最左边顶点
        QVector3D left = boundary[i];
        double leftshadow = DBL_MIN;
        QVector3D p1Inv = boundary[i] - boundary[i + 1];
        for (int j = 0; j < boundary.size() - 1; j++)
        {
            QVector3D p4 = boundary[j] - boundary[i + 1];
            double dot = (p1Inv.x() * p4.x() + p1Inv.y() * p4.y()) / p1Inv.length();
            if (leftshadow < dot)
            {
                left = boundary[j];
                leftshadow = dot;
            }
        }

        double dis = p1.length();
        QVector3D Rvec = right - boundary[i];
        double R = (Rvec.x() * p1.x() + Rvec.y() * p1.y()) / dis;
        QVector3D Lvec = left - boundary[i + 1];
        double L = (Lvec.x() * p1Inv.x() + Lvec.y() * p1Inv.y()) / dis;
        double length = R + L - dis;

        QVector3D upvec = up - boundary[i];
        double height = (upvec.x() * p1.y() - upvec.y() * p1.x()) / dis;

        double rec_area = length * height;
        Polygon rec;
        QVector3D right_down = boundary[i] + p1 / dis * R;
        QVector3D left_down = boundary[i + 1] + p1Inv / dis * L;

        double upshadowlen = (upvec.x() * p1.x() + upvec.y() * p1.y()) / dis;
        QVector3D upshadow = (p1 / dis) * upshadowlen;
        QVector3D heightVec = upvec - upshadow;
        QVector3D right_up = right_down + (heightVec / heightVec.length()) * height;
        QVector3D left_up = left_down + (heightVec / heightVec.length()) * height;

        rec.push_back(left_up);
        rec.push_back(right_up);
        rec.push_back(right_down);
        rec.push_back(left_down);
        //rec.push_back(left_up);

        pair<double, Polygon> m_rec(rec_area, rec);
        boundRec.push_back(m_rec);

    }

    sort(boundRec.begin(), boundRec.end(), [](const pair<double, Polygon> a, const pair<double, Polygon> b) {
        return a.first < b.first;
        });

    return boundRec[0].second;
}

Polygon minArea(vector<QVector3D>& points) {

}

Polygon projectArea(vector<QVector3D>& points) {

}

Polygon AABBBox(vector<QVector3D>& points) {
    Polygon boundary = convexHull(points);
    double left = boundary[0].x();
    double right = boundary[0].x();
    double down = boundary[0].y();
    double up = boundary[0].y();

    for (size_t i = 1; i < boundary.size(); i++)
    {
        double x = boundary[i].x();
        double y = boundary[i].y();
        if (x > right)
        {
            right = x;
        }
        else if (x < left) 
        {
            left = x;
        }

        if (y > up)
        {
            up = y;
        }
        else if (y < down) {
            down = y;
        }
    }

    Polygon box;
    box.push_back(QVector3D(left, down, 0));
    //box.push_back()
}

Polygon innerPolgon(Polygon& outerPolygon, float offset) {
    int num = outerPolygon.size();
    Polygon innerPolygon;
    QVector3D vec1, vec2;
    for (size_t i = 0; i < num; i++)
    {
        if (i == 0) {
            vec1 = outerPolygon[num - 1] - outerPolygon[i];
            vec2 = outerPolygon[i + 1] - outerPolygon[i];
        }
        else if (i == num - 1) {
            vec1 = outerPolygon[i - 1] - outerPolygon[i];
            vec2 = outerPolygon[0] - outerPolygon[i];
        }
        else
        {
            vec1 = outerPolygon[i - 1] - outerPolygon[i];
            vec2 = outerPolygon[i + 1] - outerPolygon[i];
        }
        QVector3D innerPoint = outerPolygon[i] + offset * (vec1 / vec1.length() + vec2 / vec2.length());
        innerPolygon.push_back(innerPoint);
    }
}

vector<QVector3D> holeCenterGenerator(Polygon& polygon, float offset, float radius, float interval, int edgeNum) {
    // aabb bounding box
    // radius / interval  -> mesh -> center
    // reject -> support node / edge&offset 

}

