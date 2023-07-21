#include "Delaunay/delaunaytriangulation.h"
#include <QQuaternion>
#include <QtMath>
#include <iostream>
#include <fstream>
#include <vector>
#include <iterator>
#include <algorithm>
#include <array>
#include <random>
#include <chrono>
#include "Mesh/trigdivmanager.h"
#include "delaunay_new.hpp"
#include "Mesh/ProcessManager.h"
#include "Mesh/meshDef.h"

//#include <opencv2/imgproc.hpp>
//#include <opencv2/highgui.hpp>
//using namespace cv;
using namespace std;




bool saveToPointTxt(std::vector<dt::Vector2<double>>& pointVec, const char * filename)
{
   // std::string filename = "D:\pointLog.txt";
    if (pointVec.empty()) return false;
    ofstream file;
    file.open(filename, ios::out);
    if (file.is_open()) {

        file.precision(25);

        for (auto& point : pointVec) {
            file   << point.x << " " << point.y << " " << '\n';
        }
        file.close();
        return true;
    }
    return false;
}

bool readFromPointtxt(const char * filename, std::vector<dt::Vector2<double>>& pointTri,std::vector<dt::Vector2<double>>& pointInside)
{
    ifstream file;
    file.open(filename, ios::in);
    if (file.is_open()) {
        file.precision(25);
        vector<QVector3D> vertices;

        string line, key;
        int maxIndex = std::numeric_limits<int>().min();
        int cnt = 0;
        while (!file.eof()) {
            cnt++;
            getline(file, line);
            if (file.bad()) return false;

            if (0 == line.size() || isspace(line[0])) continue;
            istringstream iss(line);

                 dt::Vector2<double> v;
                iss >> v.x; iss >> v.y;
                if (!iss.fail())
                {
                    if(cnt<=3)
                        pointTri.push_back(std::move(v));
                    else
                    {
                        pointInside.push_back(std::move(v));
                    }
                }

            }
        }
}


class CmpVec2
{
public:
    explicit CmpVec2(double _eps = DBL_MIN) : eps_(_eps) {}

    bool operator()(const dt::Vector2<double>& _v0, const dt::Vector2<double>& _v1 ) const
    {
        if (std::abs(_v0.x - _v1.x) <= eps_) return (_v0.y < _v1.y - eps_);
        else return (_v0.x < _v1.x - eps_);
    }

private:
  double eps_;
};

double DelaunayTriangulation::judgePointLineRelation(dt::Vector2<double>& lineP1,dt::Vector2<double>& lineP2,dt::Vector2<double>& point)
{
    double b = lineP1.x-lineP2.x;
    double a = -(lineP1.y-lineP2.y);
    double c = -( a*lineP1.x+b*lineP1.y );
    double res = a*point.x +b*point.y+c;
    return res;

}

void DelaunayTriangulation::getTrigs(const std::set<OpenMesh::Vec3d> &inOrigin3DPoint,const std::vector<OpenMesh::Vec3d> &infaceVertx3DPoint,const std::vector<OpenMesh::Vec3d> &inLeadingDelauVertx3DPoint,
                                     const OpenMesh::Vec3d &normal,
                                     std::vector<std::vector<OpenMesh::Vec3d>> &faces)
{

    CmpVec2 c;
    size_t redDimIndex = get3DTo2DIndex(normal);
    std::map<dt::Vector2<double>, OpenMesh::Vec3d, CmpVec2> pointMap(c);
    std::vector<dt::Vector2<double> > pointVec;
    std::vector<dt::Vector2<double>> pointsInside;
    std::vector<dt::Vector2<double>> pointsTrigVert;
    std::vector<dt::Vector2<double>> facerVertexPoints;
    std::set<OpenMesh::Vec3d> origin3DPoint ;//= inOrigin3DPoint;
    CmpVec comp;
    std::map<OpenMesh::Vec3d, OpenMesh::Vec3d,CmpVec> origin3DPointChangeMap((comp));
    std::vector<OpenMesh::Vec3d> faceVertx3DPoint;
    pointsInside.reserve(inOrigin3DPoint.size());
    pointsTrigVert.reserve(3);
    OpenMesh::Vec3d centerP3f;
    centerP3f[0] = (infaceVertx3DPoint[0][0]+infaceVertx3DPoint[1][0]+infaceVertx3DPoint[2][0])/3;
    centerP3f[1] = (infaceVertx3DPoint[0][1]+infaceVertx3DPoint[1][1]+infaceVertx3DPoint[2][1])/3;
    centerP3f[2] = (infaceVertx3DPoint[0][2]+infaceVertx3DPoint[1][2]+infaceVertx3DPoint[2][2])/3;


    for(int i=0;i<infaceVertx3DPoint.size();++i)
    {
        OpenMesh::Vec3d  temp = infaceVertx3DPoint[i];
        dt::Vector2<double> p;
        tranPointTo2D(temp, redDimIndex, p);
        pointsTrigVert.push_back(p);
         pointMap[p] = temp; //三维映射为二维
    }

    for(auto& p: inOrigin3DPoint)
    {
        //&& std::find(inLeadingDelauVertx3DPoint.begin(),inLeadingDelauVertx3DPoint.end(),p) == inLeadingDelauVertx3DPoint.end()
        if(std::find(infaceVertx3DPoint.begin(),infaceVertx3DPoint.end(),p) == infaceVertx3DPoint.end() )
        {
            origin3DPoint.insert(p);
            dt::Vector2<double> p2d;
            tranPointTo2D(p, redDimIndex, p2d);
            pointMap[p2d] = p;
            pointsInside.push_back(p2d);

        }
    }
    /*
    for(auto& p:inLeadingDelauVertx3DPoint)
    {
        origin3DPoint.insert(p);
        dt::Vector2<double> p2d;
        tranPointTo2D(p, redDimIndex, p2d);
        pointMap[p2d] = p;
        pointsInside.push_back(p2d);
    }
    */

/*
    //test1
    std::vector<dt::Vector2<double>> vertexPV;
    for(auto & trig : infaceVertx3DPoint) {
        dt::Vector2<double> p;
        tranPointTo2D(trig, redDimIndex, p);
        //pointsVert.push_back(p);
        vertexPV.push_back(p);
    }
    dt::Vector2<double> centerP;
    centerP.x = (vertexPV[0].x+vertexPV[1].x +vertexPV[2].x)/3;
    centerP.y = (vertexPV[0].y+vertexPV[1].y +vertexPV[2].y)/3;
    int cnt1 = 0;
    int cnt2 = 0;
    int cnt3 = 0;
    int cnt11 = 0;
    int cnt22 = 0;
    int cnt33 = 0;
    for(int i=0; i<pointsInside.size();i++)
    {
        if(std::find(vertexPV.begin(),vertexPV.end(),pointsInside[i]) != vertexPV.end())
        {
            continue;
        }
        double res1 = judgePointLineRelation(vertexPV[0],vertexPV[1], pointsInside[i]);
        double res2 = judgePointLineRelation(vertexPV[0],vertexPV[1], centerP);

        double res3 = judgePointLineRelation(vertexPV[1],vertexPV[2], pointsInside[i]);
        double res4 = judgePointLineRelation(vertexPV[1],vertexPV[2], centerP);

        double res5 = judgePointLineRelation(vertexPV[2],vertexPV[0], pointsInside[i]);
        double res6 = judgePointLineRelation(vertexPV[2],vertexPV[0], centerP);

        double r1 = res1*res2;
        double r2 = res3*res4;
        double r3 = res5*res6;

        if(std::abs(res1) <1e-3 || std::abs(res3) <1e-3 || std::abs(res5) <1e-3)
        {
            res1 = res1;
        }

        if(r1 >0 && r2>0 && r3>0)
        {
            continue;
        }
        else
        {
            if(r1==0 )
                cnt1++;
            if(r2==0)
                cnt2++;
            if(r3==0)
                cnt3++;
            if(r1<0 )
                cnt11++;
            if(r2<0 )
                cnt22++;
            if(r3<0 )
                cnt33++;

        }


    }
    if(cnt1 !=0)
         cnt1=cnt1;
    if(cnt2 !=0)
         cnt2=cnt2;
    if(cnt3 !=0)
         cnt3=cnt3;
    if(cnt11>0)
        cnt11= cnt11;
    if(cnt22>0)
        cnt22= cnt22;
    if(cnt33>0)
        cnt33= cnt33;


    std::vector<dt::Vector2<double>> pointsAll;
    pointsAll = pointsInside;
     pointsAll.insert(pointsAll.end(),pointsTrigVert.begin(),pointsTrigVert.end());
     int equalcnt = 0;
     for(int i=0;i< (pointsAll.size()-1);i++)
     {
         for(int j=i+1;j<pointsAll.size();j++)
         {
             double v1 = std::abs(pointsAll[i].x - pointsAll[j].x);
             double v2 = std::abs(pointsAll[i].y - pointsAll[j].y);
             if(v1<1e-6 && v2<1e-6)
             {
                 equalcnt++;
             }

         }
     }

*/


/*
    dt::Delaunay<double> triangulation;
    std::vector<dt::Triangle<double>> triangles=
          triangulation.triangulate(pointsInside,pointsTrigVert); //二维delau剖分，将 空间中的点转成二维，直接去除 Z 坐标，这样是否会带来delau错误？？。
*/

    /*
    std::vector<delaunay_new::Point<double> > pointsInside2;
std::vector<delaunay_new::Point<double> > pointsTrigVert2;
for(auto& ele:pointsInside)
{
    delaunay_new::Point<double> point(ele.x,ele.y);
    pointsInside2.push_back(point);
}
for(auto& ele:pointsTrigVert)
{
    delaunay_new::Point<double> point(ele.x,ele.y);
    pointsTrigVert2.push_back(point);
}

    delaunay_new::Delaunay<double> trianglesnew=
          triangulate(pointsInside2,pointsTrigVert2); //二维delau剖分，将 空间中的点转成二维，直接去除 Z 坐标，这样是否会带来delau错误？？。
std::vector<delaunay_new::Triangle<double>>& triangles3 = trianglesnew.triangles;
*/


    /*
    double trigminx = std::numeric_limits<float>::max();
    double trigminy = std::numeric_limits<float>::max();
    double trigmaxx = std::numeric_limits<float>::min();
    double trigmaxy = std::numeric_limits<float>::min();
    for(auto& trigPoint:pointsTrigVert)
    {
        if(trigPoint.x < trigminx)
            trigminx = trigPoint.x;
        if(trigPoint.y < trigminy)
            trigminy = trigPoint.y;
        if(trigPoint.x > trigmaxx)
            trigmaxx = trigPoint.x;
        if(trigPoint.y > trigmaxy)
            trigmaxy = trigPoint.y;
    }

   // float eps = 1e10;
    // float eps = 1e20;
    // float diseps = 1e6;
    float eps = 1e2;
    float diseps = 1e2;
   // Rect2f rect(trigminx*eps-diseps*eps, trigminy*eps-diseps*eps, (trigmaxx-trigminx)*eps+2*diseps*eps, (trigmaxy-trigminy)*eps+2*diseps*eps);
      Rect rect(trigminx*eps-diseps*eps, trigminy*eps-diseps*eps, (trigmaxx-trigminx)*eps+2*diseps*eps, (trigmaxy-trigminy)*eps+2*diseps*eps);
     Subdiv2D subdiv(rect);
     for(auto& trigPoint:pointsTrigVert)
     {
         Point2f fp( trigPoint.x*eps,
                    trigPoint.y*eps);
         subdiv.insert(fp);

         vector<Vec6f> triangleList;
        subdiv.getTriangleList(triangleList);
        vector<vector<Point>> ptV;
        for( size_t i = 0; i < triangleList.size(); i++ )
        {
            vector<Point> pt(3);
            Vec6f t = triangleList[i];
            pt[0] = Point(cvRound(t[0]), cvRound(t[1]));
            pt[1] = Point(cvRound(t[2]), cvRound(t[3]));
            pt[2] = Point(cvRound(t[4]), cvRound(t[5]));
            ptV.push_back(std::move(pt));

        }
     }
     int pointcnt = 0;
     for(auto& trigPoint:pointsInside)
     {
         Point2f fp( trigPoint.x*eps,
                    trigPoint.y*eps);
         int insertRes = subdiv.insert(fp);

         vector<Vec6f> triangleList;
        subdiv.getTriangleList(triangleList);
        pointcnt++;
        if(triangleList.size() != (2*pointcnt+1))
        {
            pointcnt = pointcnt;
        }
        vector<vector<Point>> ptV;
        for( size_t i = 0; i < triangleList.size(); i++ )
        {
            vector<Point> pt(3);
            Vec6f t = triangleList[i];
            pt[0] = Point(cvRound(t[0]), cvRound(t[1]));
            pt[1] = Point(cvRound(t[2]), cvRound(t[3]));
            pt[2] = Point(cvRound(t[4]), cvRound(t[5]));
            ptV.push_back(std::move(pt));

        }
     }


      vector<Vec6f> triangleList;
     subdiv.getTriangleList(triangleList);
     vector<vector<Point>> ptV;

     for( size_t i = 0; i < triangleList.size(); i++ )
     {
         vector<Point> pt(3);
         Vec6f t = triangleList[i];
         pt[0] = Point(cvRound(t[0]), cvRound(t[1]));
         pt[1] = Point(cvRound(t[2]), cvRound(t[3]));
         pt[2] = Point(cvRound(t[4]), cvRound(t[5]));
         ptV.push_back(std::move(pt));

     }
*/


   /*

    if(false){
        for(int i=2;i<=18;i++)
        {
            QString filename = QString("D:\\pointLog\\pointLog")+QString::number(i)+".txt";
            std::vector<dt::Vector2<double>> pointsReadTri;
            std::vector<dt::Vector2<double>> pointsReadInside;
            readFromPointtxt(filename.toStdString().c_str(),pointsReadTri,pointsReadInside);
            double eps = 1e-12;  // 1e-12  1e-10  1e-8  1e-6
            for(auto& ele:pointsReadTri)
            {
                ele.x *= eps;
                ele.y *= eps;
            }
            for(auto& ele:pointsReadInside)
            {
                ele.x *= eps;
                ele.y *= eps;
            }
            dt::Delaunay<double> triangulation;
            const std::vector<dt::Triangle<double>> triangles =
                    triangulation.triangulate(pointsReadInside,pointsReadTri);
                if( triangles.size() != ((pointsReadInside.size())*2+1) )
                {
                    i=i;
                }
                else
                {
                    i=i;
                }
        }

    }
*/

dt::Delaunay<double> triangulation;
const std::vector<dt::Triangle<double>> triangles =
        triangulation.triangulate(pointsInside,pointsTrigVert);

    if( triangles.size() != ((pointsInside.size())*2+1) )
    {
        int i =0;
        i++;
        ProcessManager::instance().throwErrorWithSave( "delau error");
/*
        static int filecnt = 18;
        filecnt++;
        QString filename = QString("D:\\pointLog\\pointLog")+QString::number(filecnt)+".txt";
        std::vector<dt::Vector2<double>> pointsAll;
        pointsAll = pointsTrigVert;
         pointsAll.insert(pointsAll.end(),pointsInside.begin(),pointsInside.end());
        saveToPointTxt(pointsAll,filename.toStdString().c_str());
        std::vector<dt::Vector2<double>> pointsReadTri;
        std::vector<dt::Vector2<double>> pointsReadInside;
        readFromPointtxt(filename.toStdString().c_str(),pointsReadTri,pointsReadInside);

        if(pointsInside.size() < 10)
        {
            qDebug("Point--------------------------------");
             qDebug("pointsTrigVert:::::::");
            for(auto& trigPoint:pointsTrigVert)
            {
                qDebug("%lf  %lf  ",trigPoint.x,trigPoint.y);
            }
            qDebug("pointsInside:::::::");
           for(auto& trigPoint:pointsInside)
           {
              // saveToPointTxt(trigPoint.x);
               qDebug("%lf  %lf  ",trigPoint.x,trigPoint.y);
           }
            qDebug("Point--------------------------------");
        }
        */


/*
         centerP3f = centerP3f;

         for(auto ele: origin3DPoint)
         {
             int featrue = pointFeatrueMap[ele];
              qDebug("featrue pointMap222222222222 :     ");
              qDebug(" featrue %d                ",featrue);
              qDebug(" %lf %lf %lf                ",ele[0],ele[1], ele[2]);


         }
        centerP3f = centerP3f;
        // dt::Delaunay<double> triangulation2;
         //std::vector<dt::Triangle<double>> triangles2=
           //    triangulation2.triangulate(pointsInside,pointsTrigVert);
           */

    }

    faces.clear();
    faces.reserve(triangles.size());

    bool firstLoop = true;
    bool normalSame = false;
    for(const auto &trig : triangles) { //二维映射回三维的点
        std::vector<OpenMesh::Vec3d> face;
        face.reserve(3);
        dt::Vector2<double> p;
        p.x = static_cast<double>(trig.a->x);
        p.y = static_cast<double>(trig.a->y);

      //  p.x = static_cast<double>(trig.p0.x);
      //  p.y = static_cast<double>(trig.p0.y);



        face.push_back(pointMap[p]);

        p.x = static_cast<double>(trig.b->x);
        p.y = static_cast<double>(trig.b->y);
       //  p.x = static_cast<double>(trig.p1.x);
       //  p.y = static_cast<double>(trig.p1.y);
        face.push_back(pointMap[p]);

        p.x = static_cast<double>(trig.c->x);
        p.y = static_cast<double>(trig.c->y);
       // p.x = static_cast<double>(trig.p2.x);
       // p.y = static_cast<double>(trig.p2.y);
        face.push_back(pointMap[p]);


        if(firstLoop) {
            firstLoop = false;
            OpenMesh::Vec3d newNormal = Math3DHelper::getNormal(face[0], face[1], face[2]);
            normalSame = Math3DHelper::lengthSquared(OpenMesh::Vec3d(normal + newNormal))
                    > Math3DHelper::lengthSquared(OpenMesh::Vec3d(normal));

        }

        if(normalSame) { //delau处理得到的面片与原先面片的法向量方向，则调整点的排序
            OpenMesh::Vec3d tmpPoint = face[1];
            face[1] = face[2];
            face[2] = tmpPoint;
        }

        faces.push_back(std::move(face));
    }

}
/*
void DelaunayTriangulation::getTrigs_(const std::set<OpenMesh::Vec3d> &inOrigin3DPoint,const std::vector<OpenMesh::Vec3d> &infaceVertx3DPoint,
                                     const OpenMesh::Vec3d &normal,
                                     std::vector<std::vector<OpenMesh::Vec3d>> &faces)
{
    CmpVec2 c;
    size_t redDimIndex = get3DTo2DIndex(normal);
    std::map<dt::Vector2<double>, OpenMesh::Vec3d, CmpVec2> pointMap(c);
    std::vector<dt::Vector2<double> > pointVec;
    std::vector<dt::Vector2<double>> points;
    std::vector<dt::Vector2<double>> pointsVert;
    std::vector<dt::Vector2<double>> facerVertexPoints;
    std::set<OpenMesh::Vec3d> origin3DPoint ;//= inOrigin3DPoint;
    CmpVec comp;
    std::map<OpenMesh::Vec3d, OpenMesh::Vec3d,CmpVec> origin3DPointChangeMap((comp));
    std::vector<OpenMesh::Vec3d> faceVertx3DPoint;
    points.reserve(inOrigin3DPoint.size());
    pointsVert.reserve(3);
    OpenMesh::Vec3d centerP3f;
    centerP3f[0] = (infaceVertx3DPoint[0][0]+infaceVertx3DPoint[1][0]+infaceVertx3DPoint[2][0])/3;
    centerP3f[1] = (infaceVertx3DPoint[0][1]+infaceVertx3DPoint[1][1]+infaceVertx3DPoint[2][1])/3;
    centerP3f[2] = (infaceVertx3DPoint[0][2]+infaceVertx3DPoint[1][2]+infaceVertx3DPoint[2][2])/3;


    for(int i=0;i<infaceVertx3DPoint.size();i++)
    {
        OpenMesh::Vec3d  temp = infaceVertx3DPoint[i]+ (infaceVertx3DPoint[i]-centerP3f)*10 ;

        dt::Vector2<double> p;
        tranPointTo2D(temp, redDimIndex, p);
        pointsVert.push_back(p);
    }
    for(auto & trig : inOrigin3DPoint)
    {
        if(infaceVertx3DPoint.end() != std::find(infaceVertx3DPoint.begin(),infaceVertx3DPoint.end(),trig))
        {
            OpenMesh::Vec3d  temp = trig+ (trig-centerP3f)*10 ;
            origin3DPointChangeMap[temp] = trig;
            origin3DPoint.insert(temp);
            faceVertx3DPoint.push_back(temp);


        }
        else
        {

            origin3DPoint.insert(trig);
        }


    }


    qDebug("getTrigs origin3DPoint :     ");
    for(auto& temp: origin3DPoint)
    {
        qDebug(" %lf %lf %lf                ",temp[0],temp[1],temp[2]);
    }



    for(auto & trig : origin3DPoint) {
        dt::Vector2<double> p;
        tranPointTo2D(trig, redDimIndex, p);
        if(origin3DPointChangeMap.find(trig) == origin3DPointChangeMap.end())
        {
            pointMap[p] = trig; //三维映射为二维
            points.push_back(p);
        }
        else
        {
            pointMap[p] = origin3DPointChangeMap[trig]; //   origin3DPointChangeMap[trig] 拉伸前的坐标
        }

        pointVec.push_back(p);
    }

    //test2
    FaceExp faceExp;
    OpenMesh::Vec3d lineOnFace= faceVertx3DPoint[1]-faceVertx3DPoint[0];
    OpenMesh::Vec3d fNor = Math3DHelper::crossProduct(normal,lineOnFace);
    RayCasterHelper::instance().getFaceExp(fNor,faceVertx3DPoint[1], faceExp);


     int _cnt1 = 0;
     int _cnt2 = 0;
     int _cnt3 = 0;
     int _cnt11 = 0;
     int _cnt22 = 0;
     int _cnt33 = 0;
    for(auto& ele: origin3DPoint)
    {
        if(std::find(faceVertx3DPoint.begin(),faceVertx3DPoint.end(),ele) != faceVertx3DPoint.end())
        {
            continue;
        }

        OpenMesh::Vec3d lineOnFace= faceVertx3DPoint[1]-faceVertx3DPoint[0];
        OpenMesh::Vec3d fNor = Math3DHelper::crossProduct(normal,lineOnFace);
        RayCasterHelper::instance().getFaceExp(fNor,faceVertx3DPoint[0], faceExp);
        double res1 = RayCasterHelper::instance().judgePointToFace(faceExp,faceVertx3DPoint[0],centerP3f);
        double res2 = RayCasterHelper::instance().judgePointToFace(faceExp,faceVertx3DPoint[0],ele);

        OpenMesh::Vec3d lineOnFace2= faceVertx3DPoint[2]-faceVertx3DPoint[1];
        OpenMesh::Vec3d fNor2 = Math3DHelper::crossProduct(normal,lineOnFace2);
        RayCasterHelper::instance().getFaceExp(fNor2,faceVertx3DPoint[1], faceExp);
        double res3 = RayCasterHelper::instance().judgePointToFace(faceExp,faceVertx3DPoint[1],centerP3f);
        double res4 = RayCasterHelper::instance().judgePointToFace(faceExp,faceVertx3DPoint[1],ele);

        OpenMesh::Vec3d lineOnFace3= faceVertx3DPoint[0]-faceVertx3DPoint[2];
        OpenMesh::Vec3d fNor3 = Math3DHelper::crossProduct(normal,lineOnFace3);
        RayCasterHelper::instance().getFaceExp(fNor3,faceVertx3DPoint[2], faceExp);
        double res5 = RayCasterHelper::instance().judgePointToFace(faceExp,faceVertx3DPoint[2],centerP3f);
        double res6 = RayCasterHelper::instance().judgePointToFace(faceExp,faceVertx3DPoint[2],ele);

        double r1 = res1*res2;
        double r2 = res3*res4;
        double r3 = res5*res6;

        if(r1 >0 && r2>0 && r3>0)
        {
            continue;
        }
        else
        {
            if(r1==0 )
                _cnt1++;
            if(r2==0)
                _cnt2++;
            if(r3==0)
                _cnt3++;
            if(r1<0 )
                _cnt11++;
            if(r2<0 )
                _cnt22++;
            if(r3<0 )
                _cnt33++;

        }
    }
    if(_cnt1 !=0)
         _cnt1=_cnt1;
    if(_cnt2 !=0)
         _cnt2=_cnt2;
    if(_cnt3 !=0)
         _cnt3=_cnt3;
    if(_cnt11>0)
        _cnt11= _cnt11;
    if(_cnt22>0)
        _cnt22= _cnt22;
    if(_cnt33>0)
        _cnt33= _cnt33;


    //test1
    std::vector<dt::Vector2<double>> vertexPV;
    for(auto & trig : faceVertx3DPoint) {
        dt::Vector2<double> p;
        tranPointTo2D(trig, redDimIndex, p);
        //pointsVert.push_back(p);
        vertexPV.push_back(p);
    }
    dt::Vector2<double> centerP;
    centerP.x = (vertexPV[0].x+vertexPV[1].x +vertexPV[2].x)/3;
    centerP.y = (vertexPV[0].y+vertexPV[1].y +vertexPV[2].y)/3;
    int cnt1 = 0;
    int cnt2 = 0;
    int cnt3 = 0;
    int cnt11 = 0;
    int cnt22 = 0;
    int cnt33 = 0;
   for(int i=0; i<pointVec.size();i++)
   {
       if(std::find(vertexPV.begin(),vertexPV.end(),pointVec[i]) != vertexPV.end())
       {
           continue;
       }
       double res1 = judgePointLineRelation(vertexPV[0],vertexPV[1], pointVec[i]);
       double res2 = judgePointLineRelation(vertexPV[0],vertexPV[1], centerP);

       double res3 = judgePointLineRelation(vertexPV[1],vertexPV[2], pointVec[i]);
       double res4 = judgePointLineRelation(vertexPV[1],vertexPV[2], centerP);

       double res5 = judgePointLineRelation(vertexPV[2],vertexPV[0], pointVec[i]);
       double res6 = judgePointLineRelation(vertexPV[2],vertexPV[0], centerP);

       double r1 = res1*res2;
       double r2 = res3*res4;
       double r3 = res5*res6;

       if(r1 >0 && r2>0 && r3>0)
       {
           continue;
       }
       else
       {
           if(r1==0 )
               cnt1++;
           if(r2==0)
               cnt2++;
           if(r3==0)
               cnt3++;
           if(r1<0 )
               cnt11++;
           if(r2<0 )
               cnt22++;
           if(r3<0 )
               cnt33++;

       }


   }
   if(cnt1 !=0)
        cnt1=cnt1;
   if(cnt2 !=0)
        cnt2=cnt2;
   if(cnt3 !=0)
        cnt3=cnt3;
   if(cnt11>0)
       cnt11= cnt11;
   if(cnt22>0)
       cnt22= cnt22;
   if(cnt33>0)
       cnt33= cnt33;


   // for(auto pp : pointMap)
    //    points.push_back(pp.first);

    dt::Delaunay<double> triangulation;
    const std::vector<dt::Triangle<double>> triangles =
            triangulation.triangulate2(points,pointsVert); //二维delau剖分，将 空间中的点转成二维，直接去除 Z 坐标，这样是否会带来delau错误？？。

    if(triangles.size() < 3)
    {
        cnt33= cnt33;

    }
    if( triangles.size() != ((points.size()-3)*2+1) )
    {
         cnt33= cnt33;
    }
    faces.clear();
    faces.reserve(triangles.size());

    bool firstLoop = true;
    bool normalSame = false;
    for(const auto &trig : triangles) { //二维映射回三维的点
        std::vector<OpenMesh::Vec3d> face;
        face.reserve(3);
        dt::Vector2<double> p;
        p.x = static_cast<double>(trig.a->x);
        p.y = static_cast<double>(trig.a->y);
        face.push_back(pointMap[p]);
        p.x = static_cast<double>(trig.b->x);
        p.y = static_cast<double>(trig.b->y);
        face.push_back(pointMap[p]);
        p.x = static_cast<double>(trig.c->x);
        p.y = static_cast<double>(trig.c->y);
        face.push_back(pointMap[p]);

        if(firstLoop) {
            firstLoop = false;
            OpenMesh::Vec3d newNormal = Math3DHelper::getNormal(face[0], face[1], face[2]);
            normalSame = Math3DHelper::lengthSquared(OpenMesh::Vec3d(normal + newNormal))
                    > Math3DHelper::lengthSquared(OpenMesh::Vec3d(normal));

        }

        if(normalSame) { //delau处理得到的面片与原先面片的法向量方向，则调整点的排序
            OpenMesh::Vec3d tmpPoint = face[1];
            face[1] = face[2];
            face[2] = tmpPoint;
        }

        faces.push_back(std::move(face));
    }

}
*/



size_t DelaunayTriangulation::get3DTo2DIndex(const OpenMesh::Vec3d &nor)
{
    OpenMesh::Vec3d normal(std::abs(nor[0]), std::abs(nor[1]), std::abs(nor[2]));

    size_t index = 0;
    float max = normal[0];

    for(size_t i = 1; i < 3; ++i)
    if(max < normal[i]) {
        max = normal[i];
        index = i;
    }
    return index;
}

void DelaunayTriangulation::tranPointTo2D(const OpenMesh::Vec3d &p3D,
                                          size_t index, dt::Vector2<double> &p2D)
{
    size_t i = 0;
    if(i == index) ++i; //法向量中的最大分量的index，排除这个分量的映射
    p2D.x = static_cast<double>(p3D[i]*1e10);  //大量测试下，得出这个 1e10 是表现最好的参数
    ++i; if(i == index) ++i;
    p2D.y = static_cast<double>(p3D[i]*1e10);
}

