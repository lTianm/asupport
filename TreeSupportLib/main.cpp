
#include "Mesh/meshDef.h"



#include <windows.h> //这个头文件的引入位置有讲究，放错的顺序会头文件内部出现冲突
#include <processthreadsapi.h>
#include <DbgHelp.h>


#include "Utils/CustomUtils.h"

#include "Mesh/meshCommonArg.h"
#include <QList>
#include "StructImpTreeSupportDef.h"
#include "Mesh/modelmeshmanager.h"
#include <math.h>
#include "TreeSupportLibExport.h"
#include "TreeSupportLib.h"
#include <QMatrix4x4>
#include <QtMessageHandler>
#include "Utils/log/BasicLogging.h"


#include <omp.h>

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

long __stdcall callBACk(_EXCEPTION_POINTERS* excp)
{

//创建Dump文件
    //QTime::currentTime().toString("HH时mm分ss秒zzz.dmp").utf16()
//QTime::currentTime().toString("HH时mm分ss秒zzz.dmp").utf16()
    HANDLE hDumpFile = CreateFile(L"zyl.dmp", GENERIC_WRITE, 0, NULL, CREATE_ALWAYS,FILE_ATTRIBUTE_NORMAL, NULL);
   // HANDLE hDumpFile=CreateFile(L"1.txt",GENERIC_WRITE,FILE_SHARE_READ,NULL,OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,NULL);
    if( hDumpFile != INVALID_HANDLE_VALUE){
        //Dump信息
        qDebug()<<"write dump";

        MINIDUMP_EXCEPTION_INFORMATION dumplnfo;
        dumplnfo.ExceptionPointers = excp;
        dumplnfo.ThreadId = GetCurrentThreadId();
        dumplnfo.ClientPointers = TRUE;
        //写入Dump文件内容
        bool res = MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), hDumpFile,MiniDumpNormal, &dumplnfo, NULL, NULL);
        if(res)
        {
            qDebug()<<"write dump suc";

        }
    }

    qDebug()<<"ong __stdcall callBACk(_EXCEPTION_POINTERS* ex";
    //QMessageBox::c(0,"Error","error",MB_OK);
    qDebug()<<"Error address "<<excp->ExceptionRecord->ExceptionAddress;
   qDebug()<< "eax %x ebx %x ecx %x edx %x/n"<<excp->ContextRecord->Rax<<excp->ContextRecord->Rbx<<excp->ContextRecord->Rcx<<excp->ContextRecord->Rdx;


    return EXCEPTION_EXECUTE_HANDLER;
}

int main(int argc, char* argv[])
{
   // HoleRecogniseLib_BasicLogging::BasicLogging::instance();


     SetUnhandledExceptionFilter(callBACk);

   // TreeSupportLib* a = new TreeSupportLib;
   //a = nullptr;
   // a->cleanTreeSupport();


    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\TEA_ZHICHENG.stl";

     //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\chaijian_tangzhe.stl";
     //关注 （2.1）
     //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\guanyu.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\XiaoChuan.stl";
      //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\LowestLineAroundFaceSet11.stl";

   //  std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\jianShen.stl";
     //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\ArmoredDragon_modify.stl";

     //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\my_model_baseLarge.stl";

    //以下提供给测试
    //Phoenix ArmoredDragon 出现 if(maxSizeTemp <= 0 ) 异常
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\Phoenix.stl";  //躺龙
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\ArmoredDragon.stl";
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\tanHuangTu.stl";
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\bitong.stl"; //偶发崩溃过，需要调查
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\Standalone_Gurun_Bow.stl"; //小恐龙

     //--------------测试组给到的模型
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\threeHeadDragon.stl";
    //丢掉了锁链位置的 局部最低点，并且出现怪异形态的支撑
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\ziYouNvSheng.stl"; //锁链位置 局部最低点丢失
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\wangZuo.stl"; //有时生成的支撑反向面片，存在问题
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\renTiGuGe.stl";

    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\LiuYueMang.stl"; //这个模型很漫长，且生成的支撑太密集，异常
     //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\chrismasTree.stl";

     //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\HONOR_GUARD_SHIELD.stl";

    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\bishop5.stl";
    //出现一根细小支撑
    //   std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\01-kg-f-greatsword-3-helmed-repaired-1.stl"; //崩溃了,已经解决

    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\YingXiongLianMengJinKeSiV1_toufa.stl";
   // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\YingXiongLianMengJinKeSiV1.stl";
   // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\YingXiongLianMengJinKeSiV1_yaodai.stl";

    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\ShaoGang_fushouTwo_first.stl";

     //关注 （0,1，9）
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\ShaoGang_fushouTwo_second.stl";
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\XiaoChuan_caijian2.stl";
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\XiaoChuan_caijian3.stl";
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\XiaoChuan.stl";

//////////////////调整后的模
   //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\01-kg-f-greatsword-3-helmed-repaired-1.stl"; //崩溃了,已经解决
   //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\bishop5.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\chiguotianwang.stl";

     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\CiBeiLong.stl";

     //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\HaiZeiWang.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\HONOR_GUARD_SHIELD.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\JianShen.stl";
      std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\LiuMangXing.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\LiWuShenDanShu.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\Luthumos.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\NiuMoWang.stl";
    //  std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\Phoenix.stl";
    //  std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\RenTiGuGe.stl";
    //  std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\SanTouLong.stl";
    // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\ShaoGang.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\SunWuKong.stl";
      //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\The_Green_Knight_Pose_3.stl";


     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\The_Little_Prince_and_the_Fox.stl";
    //  std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\WangZuo.stl";
   // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\ZiYouNvShen.stl";


   // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\originalMesh.stl";

     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\Link_Full.stl";
     // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\BaWangLong.stl";


   // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\CiBeiLong_modify.stl";

   // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\test1.stl";
    //std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\test1_modify.stl";
   // std::string templateSourcePath = "E:\\zyl\\modelData\\supportModelData\\guanyu\\secondVersionModel\\shell_08_of_sunny.stl";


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
        lib->executeAutoSupport(supportTriOut);

        /*
        //config.configOld.supportParaBar.anchorDistance /= 2;
        config.configOld.supportParaBar.lowestAnchorDistance *= 0.8 ;
        config.configOld.supportParaBar.structure.bar.polygonEdgeNumber *= 2;
        lib->initConfig(config);
        AnycubicSupport::EntityList supportTriOut2;
        lib->executeAutoAddSupport(supportTriOut2);
        */
        std::vector<int> coneNodeIdVec;
        coneNodeIdVec.push_back(685);
        //coneNodeIdVec.push_back(691);
        //coneNodeIdVec.push_back(697);
        //coneNodeIdVec.push_back(703);
        //coneNodeIdVec.push_back(709);
        //coneNodeIdVec.push_back(714);
        std::vector<int> deleteTreeVecOut;
        std::vector<int> deleteCrossbarVecOut;
        std::vector<int> deleteUpHalfCenterTreeVecOut;
        lib->delTreeByHandle(coneNodeIdVec,deleteTreeVecOut,deleteCrossbarVecOut,deleteUpHalfCenterTreeVecOut);
        //lib->drawSupport(0);

        coneNodeIdVec.clear();
        coneNodeIdVec.push_back(703);
        deleteTreeVecOut.clear();
        deleteCrossbarVecOut.clear();
        deleteUpHalfCenterTreeVecOut.clear();
        //lib->delTreeByHandle(coneNodeIdVec,deleteTreeVecOut,deleteCrossbarVecOut,deleteUpHalfCenterTreeVecOut);
//lib->drawSupport(1);
        coneNodeIdVec.clear();
        coneNodeIdVec.push_back(719);
        deleteTreeVecOut.clear();
        deleteCrossbarVecOut.clear();
        deleteUpHalfCenterTreeVecOut.clear();
        //lib->delTreeByHandle(coneNodeIdVec,deleteTreeVecOut,deleteCrossbarVecOut,deleteUpHalfCenterTreeVecOut);
//lib->drawSupport(2);
        EntityList entityList;
        std::vector<int> treeIdDeleteVec;
        std::vector<int> crossBarIdDeleteVec;

        //lib->rollBack(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
        //lib->drawSupport(3);

        //lib->rollBack(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
        // lib->drawSupport(4);
       // lib->rollBack(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
          //lib->drawSupport(5);
       // lib->redo(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
         //  lib->drawSupport(6);
        //lib->redo(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
          //  lib->drawSupport(7);
       // lib->redo(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
         //    lib->drawSupport(8);
       // lib->rollBack(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
            //  lib->drawSupport(9);
        //lib->rollBack(entityList,treeIdDeleteVec,crossBarIdDeleteVec);
         //lib->drawSupport(10);

        AnycubicSupport::TreeGroup treeDataOut;
        AnycubicSupport::SupportConfigGroup configGroup;
     //  lib->getTreeGroups(treeDataOut,configGroup);

      // lib->setTreeGroups(treeDataOut,configGroup);
        EntityList supportTriOut2;
        std::string treeDataJson;
        //lib->getSupportScene( treeDataJson, supportTriOut2);
        //lib->setSupportScene(treeDataJson);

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
