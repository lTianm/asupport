
#include "Mesh/meshDef.h"
#include "Mesh/meshCommonArg.h"
#include <QList>
#include "StructImpTreeSupportDef.h"
#include "Mesh/modelmeshmanager.h"
#include <math.h>
#include "TreeSupportLibExport.h"
#include "Utils/CustomUtils.h"
#include "TreeSupportLib.h"
#include <QMatrix4x4>
#include "SupportBase.h"
#include "Utils/concaveHull.h"

#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif

void progressCall(int progress,int errcode, QString str)
{
    progress = progress;
    std::cout<<"result:true=="<<progress<<std::endl;
    if(progress==100)
    {
        if(str=="Annotating...")//success
            std::cout<<"result:true"<<std::endl;
        else //fail
        {
            std::cout<<"result:"<<str.toStdString()<<std::endl;
        }
    }
}

std::vector<QVector3D>
readInputFromFile(const std::string& fileName)
{
    std::ifstream f(fileName);
    f.precision(std::numeric_limits<double>::digits10 + 1);
    int nVerts;
    f >> nVerts;
    // Read vertices
    std::vector<QVector3D> vv;
    vv.reserve(nVerts);
    for (std::size_t i = 0; i < nVerts; ++i)
    {
        double x, y;
        f >> x >> y;
        vv.push_back(QVector3D(x/10.0,y/10.0,0.0));
    }
    f.close();
    return vv;
}

void
writeToFile(const std::string& fileName, std::vector<QVector3D> points) {
    std::ofstream f(fileName);
    //    int sum = 0;
    //    for (int i = 0; i < edges.size(); i++)
    //    {
    //        sum += edges[i].size();
    //    }
    f << points.size()<< '\n';
    for (const auto& t : points)
    {
        const auto& x = t.x();
        const auto& y = t.y();
        f << x << ' ' << y <<  '\n';
    }
    //    for (const auto& e : edges) {
    //        for (const auto& p : e) {
    //            f << p.v1() << ' ' << p.v2() << '\n';
    //        }
    //    }
    f.close();
    return;
}


int main(int argc, char* argv[])
{


      std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\chaijian_tangzhe.stl";
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\box_qingxie.stl";

/*
     std::vector<QVector3D> contourQ;
     MyMesh partTemplate;
     QList<GeomTriangle> originModelTemplate;
     std::vector<QList<TreeSupportDef::GeomTriangle>> templateModelVec;
      if (MeshCommonArg::read(partTemplate,templateSourcePath))
      {

          MeshCommonArg::meshToTri(partTemplate,originModelTemplate);


         templateModelVec.push_back(originModelTemplate);
      }



      std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
      TreeSupportConfig config;
      lib->initConfig(config);

      std::vector<float> vertVec;
      std::vector<int> faceVec;
      MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
      GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
      SupportModelType modelVec;
      modelVec.push_back(geoTriPtr);
      lib->setModel(modelVec);

     // lib.initTreeSupport(partTemplate);
        AnycubicSupport::TreeEntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);

        AnycubicSupport::TreeGroup treeDataOut;
        AnycubicSupport::SupportConfigGroup configGroup;
       lib->getTreeGroups(treeDataOut,configGroup);

       lib->setTreeGroups(treeDataOut,configGroup);

       config = config;
*/

/*
      for(int modelIndex=0;modelIndex<modelSourcePathVec.size();modelIndex++)
      {
          MyMesh part;
          QList<GeomTriangle> originModelOut;
          std::vector<QList<TreeSupportDef::GeomTriangle>> modelVec;
           if (MeshCommonArg::read(part,modelSourcePathVec[modelIndex]))
           {
               MeshCommonArg::meshToTri(part,originModelOut);
              modelVec.push_back(originModelOut);
               TemplatePlaceLib lib;
               std::vector<QMatrix4x4> transformMatVecOut;
               std::vector<QQuaternion> rolatioMatVecOut;
               std::vector<QMatrix4x4> midTransformMatVecOut;
               std::vector<QQuaternion> midRolatioMatVecOut;
               // start_timer();
               lib.templatePlace(100,100, modelVec,templatePathVec,transformMatVecOut,rolatioMatVecOut,midTransformMatVecOut,midRolatioMatVecOut);
              // end_timer("templatePlace");
               std::vector<QList<TreeSupportDef::GeomTriangle>> modelVec1 = modelVec;
               for(int i=0; i<modelVec1.size();i++)
               {
                   for (auto& t : modelVec1[i]) {
                       t.normal = (rolatioMatVecOut[i] * t.normal).normalized();
                       for (auto& v : t.vertex) {
                           v = transformMatVecOut[i]* v;
                       }
                   }
               }
               for(int i=0;i<modelVec1.size();i++)
               {
                   MyMesh temp;
                  MeshCommonArg::triToMesh(modelVec1[i],temp);
                  std::string path = rootPath + QString::number(modelIndex).toStdString()+ "__"+ QString::number(i).toStdString()+"result.stl";
                  MeshCommonArg::write(temp,path);
               }

               std::vector<QList<TreeSupportDef::GeomTriangle>> modelVec2 = modelVec;
               for(int i=0; i<modelVec2.size();i++)
               {
                   for (auto& t : modelVec2[i]) {
                       t.normal = (midRolatioMatVecOut[i] * t.normal).normalized();
                       for (auto& v : t.vertex) {
                           v = midTransformMatVecOut[i]* v;
                       }
                   }
               }
               for(int i=0;i<modelVec2.size();i++)
               {
                   MyMesh temp;
                  MeshCommonArg::triToMesh(modelVec2[i],temp);
                  std::string path = rootPath + QString::number(modelIndex).toStdString()+ "__"+QString::number(i).toStdString()+"midResult.stl";
                  MeshCommonArg::write(temp,path);
               }

      }

     }

*/

      const std::string filePath = "C:\\Users\\baohongxin\\Documents\\support\\input\\10000.txt";
      const std::string modelPath = "D:\\models\\supportModelData\\bishop5.stl";
      const std::string testPath = "D:\\models\\supportModelData\\guanyu\\helmed.stl";

      vector<QVector3D> bottomPoints = readInputFromFile(filePath);
      MyMesh testmesh, templateMesh;

      TreeSupportConfig::SupportParaBase baseConfig;
      baseConfig.enabled = true;
      baseConfig.enableHoles = true;
      baseConfig.type = TreeSupportConfig::CONVEX_HULL;

      ACSlicer::SupportBase *base = new ACSlicer::SupportBase(baseConfig);
      GeomTriangles baseTriangles;
      //std::memset(baseTriangles, 0, sizeof(baseTriangles));
      baseTriangles.facecount = 0;
      baseTriangles.vertcount = 0;
//      int result = base->generateSupportBase(testmesh, bottomPoints, baseTriangles);

      QList<GeomTriangle> originModelTemplate;
      MeshCommonArg::read(templateMesh,modelPath);
//      MeshCommonArg::meshToTri(templateMesh,originModelTemplate);
      vector<QVector3D> points;
      vector<vector<QVector3D>> holes;
      for (auto& vert : templateMesh.all_vertices()) {
        OpenMesh::Vec3d p = templateMesh.point(vert);
        points.push_back(QVector3D(p[0],p[1],0.0));
      }
      const std::string file = "C:\\Users\\baohongxin\\Documents\\support\\input\\hull1.txt";


//      base->makeBaseTriangles(bottomPoints,holes,baseTriangles);
      ConcaveHull *hull = new ConcaveHull(points);
//      vector<QVector3D> polygon = hull->concaveHullprocess(bottomPoints,3);
      vector<QVector3D> polygon;
      hull->gethull(points,polygon);
      //base->makeBaseTriangles(polygon, holes, baseTriangles);
//      writeToFile(file, points);

      QList<GeomTriangle> originModelTest;
      GeomTriangle geoTriTest;
      for(auto& faceTemp: baseTriangles.faces)
      {
        auto& vert0 = baseTriangles.vertices[faceTemp[0]];

        auto& vert1 = baseTriangles.vertices[faceTemp[1]];

        auto& vert2 =  baseTriangles.vertices[faceTemp[2]];
        geoTriTest.vertex[0] = {vert0[0],vert0[1],vert0[2]};
        geoTriTest.vertex[1] = {vert1[0],vert1[1],vert1[2]};
        geoTriTest.vertex[2] = {vert2[0],vert2[1],vert2[2]};
        originModelTest.push_back(geoTriTest);
      }

      MeshCommonArg::triToMesh(originModelTest,testmesh);
      MeshCommonArg::write(testmesh,"C:\\Users\\baohongxin\\Documents\\support\\input\\bishop5.stl");
}
