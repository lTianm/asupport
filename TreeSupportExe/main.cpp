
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
#include <QRunnable>
#include <QThreadPool>

using namespace AnycubicSupport;


#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif


void progressCall(int progress,int errcode, QString str)
{
    progress = progress;
    //std::cout<<"result:true=="<<progress<<std::endl;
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
/*
bool sleep(unsigned int msec)
{
    QTime dieTime = QTime::currentTime().addMSecs(msec);

    while (QTime::currentTime() < dieTime)
    {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 100);
    }

    return true;
}
*/
#ifdef _WIN32
int main(int argc, char* argv[])
{

    /*
    std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\originalMesh.obj";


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
    QList<GeomTriangle> originModelTemplate2 = originModelTemplate;

    QList<GeomTriangle> originModelTemplate3 = originModelTemplate;

    QList<GeomTriangle> originModelTemplate4 = originModelTemplate;
    QList<GeomTriangle> originModelTemplate5 = originModelTemplate;

    QRunnable* pWork1 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
       // std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();


        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        lib->setProcessCallBack(progressCall);

        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);


        // lib.initTreeSupport(partTemplate);
        AnycubicSupport::EntityList supportTriOut;
        EntityListImf supportTriImf;
        lib->executeAutoSupport(supportTriImf);
        TreeEntityTopo topoDataOut;
        lib->exchangeEntityImf2Topo(supportTriImf,topoDataOut);



    });

    QRunnable* pWork2 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        // std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);

        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
        lib->clearTreeSupport();

    });
    QRunnable* pWork3 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        // std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
         std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
       lib->clearTreeSupport();

    });
    QRunnable* pWork4 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
        lib->clearTreeSupport();

    });
    QRunnable* pWork5 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
        lib->clearTreeSupport();

    });
    QRunnable* pWork6 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
        lib->clearTreeSupport();

    });
    QRunnable* pWork7 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
        lib->clearTreeSupport();

    });
    QRunnable* pWork8 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
        lib->clearTreeSupport();

    });
    QRunnable* pWork9 = QRunnable::create([&](){
        std::cout<<"1111122222222222222333333333333333334444444444444"<<std::endl;
        std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
        TreeSupportConfigG config;
        lib->initConfig(config);
        std::vector<float> vertVec;
        std::vector<int> faceVec;
        MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
        GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
        SupportModelType modelVec;
        modelVec.push_back(geoTriPtr);
        lib->setModel(modelVec);

        AnycubicSupport::EntityList supportTriOut;
        lib->executeAutoSupport(supportTriOut);
        lib->clearTreeSupport();

    });

    QThreadPool::globalInstance()->setMaxThreadCount(10);

    QThreadPool::globalInstance()->start(pWork1);
*/
/*
    QThreadPool::globalInstance()->start(pWork2);

    QThreadPool::globalInstance()->start(pWork3);
    QThreadPool::globalInstance()->start(pWork4);
    QThreadPool::globalInstance()->start(pWork5);

    QThreadPool::globalInstance()->start(pWork6);

    QThreadPool::globalInstance()->start(pWork7);
    QThreadPool::globalInstance()->start(pWork8);
    QThreadPool::globalInstance()->start(pWork9);
*/
    /*
    QThreadPool::globalInstance()->waitForDone(60000);


    QThreadPool::globalInstance()->start(pWork1);
    QThreadPool::globalInstance()->start(pWork1);
    QThreadPool::globalInstance()->start(pWork1);
    QThreadPool::globalInstance()->start(pWork1);
    QThreadPool::globalInstance()->start(pWork1);
    QThreadPool::globalInstance()->start(pWork1);
*/

/*
    std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
    TreeSupportConfigG config;
    lib->initConfig(config);
    lib->setProcessCallBack(progressCall);

    std::vector<float> vertVec;
    std::vector<int> faceVec;
    MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
    GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
    SupportModelType modelVec;
    modelVec.push_back(geoTriPtr);
    lib->setModel(modelVec);


    // lib.initTreeSupport(partTemplate);
    AnycubicSupport::EntityList supportTriOut;
    EntityListImf supportTriImf;
    lib->executeAutoSupport(supportTriImf);
    TreeEntityTopo topoDataOut;
    lib->exchangeEntityImf2Topo(supportTriImf,topoDataOut);
    */



    //SetUnhandledExceptionFilter(callBACk);
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\originalMesh.obj";
    std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\buddy.stl";





    std::vector<QVector3D> contourQ;
    MyMesh partTemplate;
    QList<GeomTriangle> originModelTemplate;
    std::vector<QList<TreeSupportDef::GeomTriangle>> templateModelVec;
    if (MeshCommonArg::read(partTemplate,templateSourcePath))
    {

        MeshCommonArg::meshToTri(partTemplate,originModelTemplate);
        float minZ = std::numeric_limits<float>::max();
        for(auto& geo:originModelTemplate)
        {
            if(minZ > geo.vertex[0][2])
            {
                minZ = geo.vertex[0][2];
            }
            if(minZ > geo.vertex[1][2])
            {
                minZ = geo.vertex[1][2];
            }
            if(minZ > geo.vertex[2][2])
            {
                minZ = geo.vertex[2][2];
            }
        }
        int dis = 50;
        if(minZ <2)
        {
            dis = std::abs(minZ) + 20;
        }
        minZ = std::numeric_limits<float>::max();

        for(auto& geo:originModelTemplate)
        {
            geo.vertex[0][2] += dis;
            geo.vertex[1][2] += dis;
            geo.vertex[2][2] += dis;
        }

        templateModelVec.push_back(originModelTemplate);
    }



    std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
    TreeSupportConfigG config;
    lib->initConfig(config);
    lib->setProcessCallBack(progressCall);

    std::vector<float> vertVec;
    std::vector<int> faceVec;
    MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
    GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
    SupportModelType modelVec;
    modelVec.push_back(geoTriPtr);
    lib->setModel(modelVec);


    // lib.initTreeSupport(partTemplate);
    AnycubicSupport::EntityList supportTriOut;
    EntityListImf supportTriImf;
    lib->executeAutoSupport(supportTriImf);
    TreeEntityTopo topoDataOut;
    lib->exchangeEntityImf2Topo(supportTriImf,topoDataOut);

/*
    std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
    TreeSupportConfigG config;
    lib->initConfig(config);

    std::vector<float> vertVec;
    std::vector<int> faceVec;
    MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate5,vertVec,faceVec);
    GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
    SupportModelType modelVec;
    modelVec.push_back(geoTriPtr);
    lib->setModel(modelVec);

    AnycubicSupport::EntityList supportTriOut;
    lib->executeAutoSupport(supportTriOut);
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

}

#endif

//#ifdef __APPLE__
int main(int argc, char* argv[])
{

    // HoleRecogniseLib_BasicLogging::BasicLogging::instance();




    //SetUnhandledExceptionFilter(callBACk);
    std::string templateSourcePath = "/Users/rnd/Desktop/zyl/TreeSupport/file/box_qingxie.stl";


    std::vector<QVector3D> contourQ;
    MyMesh partTemplate;
    QList<GeomTriangle> originModelTemplate;
    std::vector<QList<TreeSupportDef::GeomTriangle>> templateModelVec;
    if (MeshCommonArg::read(partTemplate,templateSourcePath))
    {

        MeshCommonArg::meshToTri(partTemplate,originModelTemplate);
        float minZ = std::numeric_limits<float>::max();
        for(auto& geo:originModelTemplate)
        {
            if(minZ > geo.vertex[0][2])
            {
                minZ = geo.vertex[0][2];
            }
            if(minZ > geo.vertex[1][2])
            {
                minZ = geo.vertex[1][2];
            }
            if(minZ > geo.vertex[2][2])
            {
                minZ = geo.vertex[2][2];
            }
        }
        int dis = 50;
        if(minZ <2)
        {
            dis = std::abs(minZ) + 20;
        }
        minZ = std::numeric_limits<float>::max();

        for(auto& geo:originModelTemplate)
        {
            geo.vertex[0][2] += dis;
            geo.vertex[1][2] += dis;
            geo.vertex[2][2] += dis;
        }

        templateModelVec.push_back(originModelTemplate);
    }
    std::shared_ptr<TreeSupportLibExport> lib =  TreeSupportLibExport::Instance();
    TreeSupportConfigG config;
    config.configOld.supportParaBase.type = AnycubicSupport::TreeSupportConfig::CONVEX_HULL;
    lib->initConfig(config);
    lib->setProcessCallBack(progressCall);

    std::vector<float> vertVec;
    std::vector<int> faceVec;
    MeshCommonArg::GeomTriangleToGeomTrianglesPtr(originModelTemplate,vertVec,faceVec);
    GeomTrianglesPtr geoTriPtr = {MAIN_MESH,std::array<float,16>{1,0,0,0, 0,1,0,0, 0,0,1,0,  0,0,0,1}, &vertVec[0], (int)vertVec.size()/3, &faceVec[0],  (int)faceVec.size()/3};
    SupportModelType modelVec;
    modelVec.push_back(geoTriPtr);
    lib->setModel(modelVec);


    // lib.initTreeSupport(partTemplate);
    AnycubicSupport::EntityList supportTriOut;
    EntityListImf supportTriImf;
    lib->executeAutoSupport(supportTriImf);
    TreeEntityTopo topoDataOut;
    lib->exchangeEntityImf2Topo(supportTriImf,topoDataOut);
}
//#endif
