
#include "Mesh/meshDef.h"
#include "Mesh/meshCommonArg.h"
#include <QList>
#include "StructImpTreeSupportDef.h"
#include "Mesh/modelmeshmanager.h"
#include <math.h>
#include "TreeSupportLibExport.h"
#include "Utils/CustomUtils.h"
#include <QMatrix4x4>
#include <QTime>
#include <QCoreApplication>

using namespace AnycubicSupport;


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

bool sleep(unsigned int msec)
{
    QTime dieTime = QTime::currentTime().addMSecs(msec);

    while (QTime::currentTime() < dieTime)
    {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 100);
    }

    return true;
}

int main(int argc, char* argv[])
{
   // sleep(20000);

    std::string rootPath = "D:\\templatePlaceModel\\";
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\threeHeadDragon\\threeHeadDragon.stl";
    //  std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\guanyu.stl";
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\chaijian.stl";
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\jianShen.stl";
    std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\chaijian_tangzhe.stl";
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\box_qingxie.stl";





    std::string sourcePath0 = "D:\\templatePlaceModel\\ZERO_Z.stl";
    std::string sourcePath1 = "D:\\templatePlaceModel\\test\\007.stl";
    std::string sourcePath2 = "D:\\templatePlaceModel\\test\\0ed56ac3-ce34-4cf2-9158-22b02b3b759a.stl";
    std::string sourcePath3 = "D:\\templatePlaceModel\\test\\0f233dc6-2b4e-4119-9c05-266c1e33f04f.stl";//??
    std::string sourcePath4 = "D:\\templatePlaceModel\\test\\1c66ff4c-5793-420d-881b-285e38b988a4.stl";
    std::string sourcePath5 = "D:\\templatePlaceModel\\test\\57ece04f-094c-42e9-bc7f-d365eb4805fc.stl";
    std::string sourcePath6 = "D:\\templatePlaceModel\\test\\740d456d-2fe7-49a0-ae94-c2000475456b.stl";//??
    std::string sourcePath7 = "D:\\templatePlaceModel\\test\\Bracket removal lower jaw.stl";
    std::string sourcePath8 = "D:\\templatePlaceModel\\test\\Bracket removal upper jaw.stl";
    std::string sourcePath9 = "D:\\templatePlaceModel\\test\\c6004ddc-2976-4b36-b4ee-ee3f8c9d4125.stl";
    std::string sourcePath10 = "D:\\templatePlaceModel\\test\\db5eb4b9-10b1-451e-9229-d84df68cea09.stl";
    std::string sourcePath11 = "D:\\templatePlaceModel\\test\\hollow.stl";
    std::string sourcePath12 = "D:\\templatePlaceModel\\test\\implant surgical guide (1).stl";//??
    std::string sourcePath13 = "D:\\templatePlaceModel\\test\\Nightguard.stl";
    std::string sourcePath14 = "D:\\templatePlaceModel\\test\\OBJ1.stl";

    std::vector<std::string> modelSourcePathVec;

    modelSourcePathVec.push_back(sourcePath0);
    /*  modelSourcePathVec.push_back(sourcePath1);
     modelSourcePathVec.push_back(sourcePath2);

     modelSourcePathVec.push_back(sourcePath3);

     modelSourcePathVec.push_back(sourcePath4);
     modelSourcePathVec.push_back(sourcePath5);
     modelSourcePathVec.push_back(sourcePath6);
     modelSourcePathVec.push_back(sourcePath7);
     modelSourcePathVec.push_back(sourcePath8);
     modelSourcePathVec.push_back(sourcePath9);
     modelSourcePathVec.push_back(sourcePath10);
     modelSourcePathVec.push_back(sourcePath11);
     modelSourcePathVec.push_back(sourcePath12);
     modelSourcePathVec.push_back(sourcePath13);
     modelSourcePathVec.push_back(sourcePath14);
*/

    std::vector<std::vector<QVector3D>> templatePathVec;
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

}
