
#include "meshCommonArg.h"
#include "meshDef.h"
#include <unordered_set>
#include "StructImpTreeSupportDef.h"
#include <QList>
#include <queue>
#define _USE_MATH_DEFINES
#include <math.h>
#include "Mesh/raycasterhelper.h"
#include <qmath.h>
#include "Utils/clipper.hpp"
#include "Utils/PointInPolygon.h"
#include "TreeSupportLibExport.h"
#include "Utils/CustomUtils.h"
#include <omp.h>

using namespace TreeSupportLib_ClipperLib;
bool MeshCommonArg::isOpenWriteFile = true;
//openmesh 中自带的 calc_vertex_normal 函数存在问题，要么计算得到的法向为（0，0，0），要么是（nan，nan，nan）,踩过这个坑，也可能这个函数要正确运行需要做些预处理工作。
//提出提供自己写的方法,calc_vertex_normal 即便放开了 request_vertex_normal权限，计算的结果一样是错误的

Traits::Point MeshCommonArg::calVertNormal(MyMesh& mesh,OpenMesh::VertexHandle vert)
{
    Traits::Point fnSum(0,0,0); //初始化为
    for(const auto& face:mesh.vf_range(vert))
    {
        Traits::Point fn =  mesh.calc_face_normal(face);
        if(isnan(fn[0])|| isnan(fn[1]) || isnan(fn[2]))//加入这种异常处理，以最低点
        {
        }
        else if(fn[2]>0) //面片法向朝上的也不纳入计算
        {}
        else
        {
            fnSum += fn;
        }
    }
    if(Math3DHelper::distance(fnSum,Traits::Point(0,0,0)) < 1e-3)
    {
        fnSum = Traits::Point(0,0,-1);
    }
    fnSum.normalize();
    return std::move(fnSum);
}
//顶点周围面片对应的角的度数作为权重
//存在计算出的法向为 nan值的异常可能性，需要补充做这种排除处理
Traits::Point MeshCommonArg::calVertNormalByAvgAngle(MyMesh& mesh,OpenMesh::VertexHandle vert)
{
    Traits::Point fnSum(0,0,0);
    std::vector<Traits::Point> rangeVertPV;
    Traits::Point vertP = mesh.point(vert);
    Traits::Point dir1;
    Traits::Point dir2;
    float sumAngle = 0;
    for(const auto& face:mesh.vf_range(vert))
    {
        Traits::Point fn =  mesh.calc_face_normal(face);
        for(const auto& vertTemp:mesh.fv_range(face))
        {
            if(vertTemp != vert)
            {
                Traits::Point pTemp = mesh.point(vertTemp);
                rangeVertPV.push_back(std::move(pTemp));
            }
        }
        dir1 = rangeVertPV[0] - vertP;
        dir2 = rangeVertPV[1] - vertP;
        dir1 = dir1.normalize();
        dir2 = dir2.normalize();
        float cosV = Math3DHelper::dotProduct(dir1,dir2);
        float angle = std::acos(cosV);
        fnSum += angle*fn;
        sumAngle += angle;

    }
    fnSum /= sumAngle;
    fnSum = fnSum.normalize();
    return std::move(fnSum);
}
bool MeshCommonArg::getVertsToCircleDis(MyMesh& mesh,std::set<OpenMesh::VertexHandle>& originalVertInBallSet,OpenMesh::VertexHandle centerVertHandle,float ballR,Traits::Point moveDir,std::map<OpenMesh::VertexHandle,double> outVertToCircleDisMap)
{
    Traits::Point centerP = mesh.point(centerVertHandle);
    float maxDotValue = std::numeric_limits<float>::min();
    OpenMesh::VertexHandle topVert;
    OpenMesh::VertexHandle botVert;
    float minDotValue = std::numeric_limits<float>::max();
    //std::map<OpenMesh::VertexHandle,double> vertToCircleDisMap;
    for(auto& vert:originalVertInBallSet) //所有点到球面的底部的交点距离
    {
         Traits::Point p = mesh.point(vert);
         float dotValue = Math3DHelper::dotProduct( (p-centerP),moveDir);
         if(dotValue >0)
         {
             Traits::Point crossP;
             bool res = Math3DHelper::getCrossPointFromCrayToCircle(centerP,(double)ballR,p,moveDir,crossP);
             if(res)
             {
                 double h = Math3DHelper::distance(p,crossP);
                 outVertToCircleDisMap[vert] = h;
             }

         }
         if(dotValue>maxDotValue)
         {
             maxDotValue = dotValue;
             topVert = vert;
         }
         if(dotValue<minDotValue)
         {
             minDotValue = dotValue;
             botVert = vert;
         }
    }
    return true;
}
bool MeshCommonArg::writePoints(std::vector<QVector3D>& pointVec,const std::string &filename)
{
     if(isOpenWriteFile)
    {
         MyMesh mesh;
         for(auto pQ:pointVec)
         {
             Traits::Point p(pQ[0],pQ[1],pQ[2]);
             mesh.add_vertex(p);

         }
         MeshCommonArg::write(mesh,filename);
    }

     return true;
}
bool MeshCommonArg::writeOpenPolygen(std::vector<QVector3D>& pointVec,const std::string &filename)
{
    std::vector<QVector3D> pointPathVec;
    for(int i=0;i<(pointVec.size()-1);i++)
    {
        std::vector<QVector3D> linePointVec;
        Math3DHelper::getLinePoint(pointVec[i],pointVec[i+1],linePointVec);
        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointPathVec) );
    }
    writePoints(pointPathVec,filename);
    return true;
}
bool MeshCommonArg::writeClosePolygen(std::vector<QVector3D>& pointVec,const std::string &filename)
{
    std::vector<QVector3D> pointPathVec;
    for(int i=0;i<pointVec.size();i++)
    {
        std::vector<QVector3D> linePointVec;
        Math3DHelper::getLinePoint(pointVec[i],pointVec[(i+1)%pointVec.size()],linePointVec);
        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointPathVec) );
    }
    writePoints(pointPathVec,filename);
    return true;
}
bool MeshCommonArg::writeSegmentPoints(std::vector<std::pair<Traits::Point,Traits::Point>>& segmentVec,const std::string &filename)
{
    std::vector<Traits::Point> pointVec;
    for(auto& line:segmentVec)
    {
        Math3DHelper::getLinePoint(line.first,line.second,pointVec);
    }
    writePoints( pointVec,filename);
    return true;
}
bool MeshCommonArg::writePoints(std::vector<Traits::Point>& pointVec,const std::string &filename)
{
    if(isOpenWriteFile)
    {
        MyMesh mesh;
        for(auto pQ:pointVec)
        {
            Traits::Point p(pQ[0],pQ[1],pQ[2]);
            mesh.add_vertex(p);

        }
        MeshCommonArg::write(mesh,filename);
    }

    return true;
}
bool MeshCommonArg::writeOutFaceSet(MyMesh& mesh,std::vector<OpenMesh::FaceHandle>& faceVec,std::string wholePath)
{
   // return true;
     if(isOpenWriteFile)
     {
         std::set<OpenMesh::FaceHandle> faceSet;
         for(auto& face:faceVec)
         {
             faceSet.insert(face);
         }
         return writeOutFaceSet(mesh,faceSet,wholePath);
     }
     return true;

}

bool MeshCommonArg::writeOutFaceSet(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& faceInBallSet,std::string wholePath)
{
   // return true;
     if(isOpenWriteFile)
     {
         QList<GeomTriangle>  geolist;
         for(auto& face:faceInBallSet) // faceInBallSet中的面片转化为 regionMesh 输出
         {
             GeomTriangle geo;
             int i=0;
             for(const auto& vert:mesh.fv_range(face))
             {
                 Traits::Point p = mesh.point(vert);
                 geo.vertex[i].setX(p[0]);
                 geo.vertex[i].setY(p[1]);
                 geo.vertex[i].setZ(p[2]);
                 i++;
             }
             geolist.push_back(std::move(geo));
         }
         MyMesh meshTemp;
         MeshCommonArg::triToMesh(geolist,meshTemp);
         MeshCommonArg::write(meshTemp,wholePath);
     }

    return true;
}



bool MeshCommonArg::getCrossPointInsideFaces(MyMesh& mesh,OpenMesh::VertexHandle centerVert,Traits::Point dir,std::set<OpenMesh::FaceHandle>& faceInBallSetTemp,Traits::Point& crossPoint,OpenMesh::FaceHandle& outCrossface)
{
    Traits::Point centerPoint = mesh.point(centerVert);
    std::vector<std::pair<Traits::Point,OpenMesh::FaceHandle>> crossPointVec;
    std::vector<Traits::Point> vertPvec;
    for(auto& face:faceInBallSetTemp)
    {
        if(!face.is_valid())
            continue;
        Traits::Point  pFirstCrossPoint;
        vertPvec.clear();
        for(const auto& vert:mesh.fv_range(face))
        {
            Traits::Point vertP = mesh.point(vert);
            vertPvec.push_back(std::move(vertP));
        }
        FaceExp faceExp;
        Traits::Point fNor = mesh.calc_face_normal(face);
        RayCasterHelper::instance().getFaceExp(fNor,vertPvec[0], faceExp);
        RayCasterHelper::instance().getCrossPointOnFace(faceExp, dir, centerPoint, pFirstCrossPoint);
        bool isInside = Math3DHelper::IsPointInTriangle(pFirstCrossPoint,vertPvec[0],vertPvec[1],vertPvec[2]);
        if(isInside)
        {
            crossPointVec.emplace_back(pFirstCrossPoint,face);
        }

    }
    float lenMax = -1.f;
    Traits::Point centerPointFarest;
    OpenMesh::FaceHandle farestFace;
    bool isGetFarest = false;
    for(auto& p:crossPointVec)
    {
        Traits::Point crossMoveP = p.first-centerPoint;
        double len = crossMoveP.length();
        if(len>lenMax && len > 1e-4 && Math3DHelper::dotProduct(crossMoveP,dir) >0)
        {
            lenMax = len;
            centerPointFarest = p.first;
            farestFace = p.second;
            isGetFarest = true;
        }
    }
    if(isGetFarest)
    {
        crossPoint = centerPointFarest;
        outCrossface = farestFace;
        if(!outCrossface.is_valid())
        {
            outCrossface = outCrossface;
        }
        if((crossPoint-centerPoint).length()<1e-6) //到对岸的交点就自身
        {
            return false;
        }
    }
    else
    {
        return false;
    }
    return true;
}

bool MeshCommonArg::searchRegionFaceVertByVert(MyMesh& mesh, OpenMesh::VertexHandle vert,int regionNum,std::unordered_set<OpenMesh::FaceHandle>& allRegionFaceSetOut,std::unordered_set<OpenMesh::VertexHandle>& allRegionVertSetOut,std::vector<std::unordered_set<OpenMesh::VertexHandle>>& regionVertVec)
{
    //std::unordered_set<OpenMesh::FaceHandle> allRegionFaceSetOut;
    //std::unordered_set<OpenMesh::VertexHandle> allRegionVertSetOut;

   // std::vector<std::unordered_set<OpenMesh::VertexHandle>> regionVertVec;
    std::unordered_set<OpenMesh::VertexHandle> curRegionBorderVertSet;
    allRegionVertSetOut.insert(vert);
    curRegionBorderVertSet.insert(vert);
    for(int i=0;i<regionNum;++i)
    {
       // std::unordered_set<OpenMesh::FaceHandle> oneRegionFaceSet;
       // std::unordered_set<OpenMesh::VertexHandle> oneRegionVertSet;
        std::unordered_set<OpenMesh::VertexHandle> nextRegionBorderVertSet;

        while(curRegionBorderVertSet.size() >0)
        {

            OpenMesh::VertexHandle vertCur = *curRegionBorderVertSet.begin();
            for(auto face:mesh.vf_range(vertCur))
            {
                auto findItr = allRegionFaceSetOut.find(face);
                if(findItr==allRegionFaceSetOut.end())
                {
                    allRegionFaceSetOut.insert(face);
                    //oneRegionFaceSet.insert(face);
                    for(auto faceVert:mesh.fv_range(face))
                    {
                        if(faceVert == vertCur)
                            continue;
                        if(allRegionVertSetOut.find(faceVert) == allRegionVertSetOut.end())
                        {
                            allRegionVertSetOut.insert(faceVert);
                            nextRegionBorderVertSet.insert(faceVert);
                            //oneRegionVertSet.insert(faceVert);
                        }
                    }
                }
            }
            curRegionBorderVertSet.erase(curRegionBorderVertSet.begin());
        }
        //更新 regionBorderVertSet
        curRegionBorderVertSet = nextRegionBorderVertSet;
        regionVertVec.push_back(std::move(nextRegionBorderVertSet));
    }
    return true;
}
bool MeshCommonArg::meshToTri(MyMesh& mesh,QList<GeomTriangle> &originModelOut)
{
    start_timer();
    std::mutex mutex;
    std::vector<QList<GeomTriangle>> conOriginModelV;
    conOriginModelV.resize(4);
    conOriginModelV[0].clear();
    conOriginModelV[1].clear();
    conOriginModelV[2].clear();
    conOriginModelV[3].clear();
    //for (const auto &face : mesh.faces()) //partMesh 转成 partVec
    #pragma omp parallel for num_threads(4) schedule(dynamic,10000)
    for(int index=0;index<mesh.n_faces();index++)
    {
        int threadId = omp_get_thread_num();
        OpenMesh::FaceHandle face = mesh.face_handle(index);
        std::vector<OpenMesh::VertexHandle> top_vhs;
        std::vector<OpenMesh::VertexHandle> bot_vhs;
        const auto face_normal = mesh.calc_normal(face);
        GeomTriangle temp;
        temp.normal[0] = face_normal[0];
        temp.normal[1] = face_normal[1];
        temp.normal[2] = face_normal[2];
        int count = 0;

       // for (const auto &vertex : face.vertices()) //zyl 取一个面上的三个顶点，前后移动 half_thickness * face_normal
        for (const auto &vertex : mesh.fv_range(face))
        {

            const auto &point = mesh.point(vertex);
            temp.vertex[count][0] = point[0];
            temp.vertex[count][1] = point[1];
            temp.vertex[count][2] = point[2];//-minZ;// -minZ + 20; //
            //temp.vertexs[count][2] = point[2];
            ++count;

        }
        //std::lock_guard<std::mutex> locker(mutex);
        #pragma omp critical(noConcurrentArea)
        {
            originModelOut.push_back(std::move(temp));
           // conOriginModelV[threadId].push_back(std::move(temp)); //写成这种先分后合的方式，调试发现速度并没有什么提升，而且conOriginModelV[threadId]同样会带来异常，还是得对 conOriginModelV加锁
        }
    }
/*
    for(auto& conOriginModelTemp:conOriginModelV)
    {
        for(auto& ele: conOriginModelTemp)
        {
            originModelOut.push_back(std::move(ele));
        }
    }
*/
    end_timer("meshToTri time=======");

    return true;
}
bool MeshCommonArg::triToMesh(std::vector<std::vector<Traits::Point>> &originModel,MyMesh& mesh)
{
    QList<GeomTriangle> originModelList;
    for(auto& face: originModel)
    {
        Traits::Point face_normal = Math3DHelper::getNormal(face[0],face[1],face[2]);
        GeomTriangle temp;
        temp.normal[0] = face_normal[0];
        temp.normal[1] = face_normal[1];
        temp.normal[2] = face_normal[2];
        int count = 0;

        for (const auto &point : face) //zyl 取一个面上的三个顶点，前后移动 half_thickness * face_normal
        {
            temp.vertex[count][0] = point[0];
            temp.vertex[count][1] = point[1];
            temp.vertex[count][2] = point[2];
            ++count;

        }
        originModelList.push_back(std::move(temp));
    }
    return triToMesh(originModelList, mesh);
}
bool MeshCommonArg::triToMesh(QList<GeomTriangle> &originModel,MyMesh& mesh)
{
    CmpVec comp;
    std::map<Traits::Point, OpenMesh::VertexHandle, CmpVec> vMap;
    for (const auto partface : originModel) // part_supportsVec 转成 part_supportsMesh
    {
        std::vector<OpenMesh::VertexHandle> vhs;
        for (int i = 0; i < 3; ++i)
        {
            Traits::Point p(partface.vertex[i][0], partface.vertex[i][1], partface.vertex[i][2]);
            OpenMesh::VertexHandle v;
            if ((vMap.find(p)) == vMap.end()) {
                v = mesh.add_vertex(p);
                vMap[p] = v;
            }
            else
            {
                v = vMap[p];
                /*
                Traits::Point vp = mesh.point(v);
                double d0 = std::abs(vp[0]-p[0]);
                double d1 = std::abs(vp[1]-p[1]);
                double d2 = std::abs(vp[2]-p[2]);
                if(std::abs(vp[0]-p[0]) < 1e-23 && std::abs(vp[1]-p[1])<1e-23 && std::abs(vp[2]-p[2])<1e-23)
                {
                    v =v;
                }
                else
                {
                     v =v;
                }
                */
            }

            vhs.push_back(v);
        }
        if(vhs[0].idx()==vhs[1].idx() || vhs[0].idx()==vhs[2].idx() || vhs[2].idx()==vhs[1].idx())
        {
             return false;
        }
        OpenMesh::FaceHandle face =  mesh.add_face(vhs);
        if(!face.is_valid())
        {
            /*
             Traits::Point vp0 = mesh.point(vhs[0]);
             Traits::Point vp1 = mesh.point(vhs[1]);
             Traits::Point vp2 = mesh.point(vhs[2]);
             double vp00 = vp0[0];
             double vp01 = vp0[1];
             double vp02 = vp0[2];
             double vp10 = vp1[0];
             double vp11 = vp1[1];
             double vp12 = vp1[2];
             double vp20 = vp2[0];
             double vp21 = vp2[1];
             double vp22 = vp2[2];
             double vpv00 = partface.vertex[0][0];
             double vpv01 = partface.vertex[0][1];
             double vpv02 = partface.vertex[0][2];
             double vpv10 = partface.vertex[1][0];
             double vpv11 = partface.vertex[1][1];
             double vpv12 = partface.vertex[1][2];
             double vpv20 = partface.vertex[2][0];
             double vpv21 = partface.vertex[2][1];
             double vpv22 = partface.vertex[2][2];
           // face = face;
           */
            face = face;
           // return false;
        }
    }
    return true;
}
bool MeshCommonArg::GeomTriangleToGeomTrianglesPtr(QList<GeomTriangle> &originModel,std::vector<float>& vertVec,std::vector<int>& faceVec)
{
    CmpVec comp;
    std::map<Traits::Point, int, CmpVec> vMap;
    for (const auto partface : originModel) // part_supportsVec 转成 part_supportsMesh
    {
        std::vector<int> vhs;
        for (int i = 0; i < 3; ++i)
        {
            Traits::Point p(partface.vertex[i][0], partface.vertex[i][1], partface.vertex[i][2]);
            int v;
            if ((vMap.find(p)) == vMap.end()) {
                vertVec.push_back((float)p[0]);
                vertVec.push_back((float)p[1]);
                vertVec.push_back((float)p[2]);
                v = vertVec.size()/3 -1; //顶点序号
                vMap[p] = v;
            }
            else
            {
                v = vMap[p]; //得到顶点序号

            }

            vhs.push_back(v);
        }
        if(vhs[0]==vhs[1] || vhs[0]==vhs[2] || vhs[2]==vhs[1])
        {
             return false;
        }
        faceVec.push_back(vhs[0]);
        faceVec.push_back(vhs[1]);
        faceVec.push_back(vhs[2]);

    }
    return true;
}
bool MeshCommonArg::GeomTrianglesPtrToGeomTriangle(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,QList<GeomTriangle> &originModel)
{
    std::vector<QVector3D> vhVec;
    for(int vertIndexTemp=0;vertIndexTemp<meshTri.vertsCount;vertIndexTemp++)
    {
        QVector4D q(meshTri.vertsPtr[vertIndexTemp*3+0], meshTri.vertsPtr[vertIndexTemp*3+1], meshTri.vertsPtr[vertIndexTemp*3+2],0);
        q = mat*q;
        QVector3D p(q[0], q[1],q[2]);
        vhVec.push_back(p);

    }
    int vertIndex = -1;
    for (int faceCnt=0;faceCnt<meshTri.faceCount;faceCnt++) // part_supportsVec 转成 part_supportsMesh
    {
        std::vector<QVector3D> vhs;
        for (int i = 0; i < 3; ++i)
        {
             vertIndex = meshTri.facesPtr[faceCnt*3+i];
             vhs.push_back(vhVec[vertIndex]);
        }
        GeomTriangle geo;
        geo.vertex[0] = vhs[0];
        geo.vertex[1] = vhs[1];
        geo.vertex[2] = vhs[2];
        originModel.push_back(std::move(geo));
       // originModel.push_back((geo));
    }
    return true;
}
//调试发现 并没有达到多好的并发提速效果

//关闭 triIndexToFaceIDMap faceIDToTriIndexMap 存储，triToMesh 2G-->4.3G,放开则2G-->5G，说明两个变量每个占用内存350M , mesh 占用 2.3G
bool MeshCommonArg::triToMesh(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,MyMesh& mesh,MapVec& triIndexToFaceIDMap,MapVec& faceIDToTriIndexMap,std::function<bool()> isStopFun)
//bool MeshCommonArg::triToMesh(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,MyMesh& mesh,std::map<int,int>& triIndexToFaceIDMap,std::map<int,int>& faceIDToTriIndexMap,std::function<bool()> isStopFun)
{

    start_timer();
    size_t vertex_num = meshTri.vertsCount; // 假设2000万面片对应约1000万顶点
    size_t face_num = meshTri.faceCount;
    mesh.reserve(vertex_num, 6*face_num,face_num); // 预分配顶点+面片内存
    std::vector<OpenMesh::VertexHandle> vhGlobalVec; //按序存放顶点 vertHandle
    vhGlobalVec.resize(meshTri.vertsCount);
    MyMesh meshVert;
    //同样的模型数据传入，并发下，多次对同一个模型面片的index 会对应到 不同的faceid，导致顶点绑定到空间关系上的逻辑因为是根据 faceid去做计算，所以会导致失效
#pragma omp parallel for num_threads(2) schedule(dynamic,10000)
    for(int vertIndexTemp=0;vertIndexTemp<meshTri.vertsCount;vertIndexTemp++)
    {

        if(isStopFun != NULL && isStopFun())
        {
            continue;
        }
        QVector4D q(meshTri.vertsPtr[vertIndexTemp*3+0], meshTri.vertsPtr[vertIndexTemp*3+1], meshTri.vertsPtr[vertIndexTemp*3+2],0);
        q = mat*q;
        Traits::Point p(q[0], q[1],q[2]);
#pragma omp critical(noConcurrentArea)
        {
            OpenMesh::VertexHandle v = mesh.add_vertex(p);//mesh.add_vertex 不是线程安全
            vhGlobalVec[vertIndexTemp] = std::move(v);
        }

    }
    meshVert = mesh;
    std::vector< std::vector<int> > vhsFailVV;
    std::vector<int> faceIndexFailV;
#pragma omp parallel for num_threads(2) schedule(dynamic,10000)
    for (int faceCnt=0;faceCnt<meshTri.faceCount;faceCnt++) // part_supportsVec 转成 part_supportsMesh
    {
        if(faceCnt % (int)1e7 ==0)
        {
            #pragma omp critical(noConcurrentArea2)
            {
                #ifdef _WIN32
                CompactProcessMemory(GetCurrentProcessId()); // 紧缩当前进程
                #endif
            }
        }
        if(isStopFun != NULL && isStopFun())
            continue;
        int vertIndex = -1;
        std::vector<OpenMesh::VertexHandle> oneFaceVertHandleV;
        std::vector<int> oneFaceVertIndexV;
        std::vector<Traits::Point> faceVertPV;

        for (int i = 0; i < 3; ++i)
        {
            vertIndex = meshTri.facesPtr[faceCnt*3+i];
            oneFaceVertHandleV.push_back(vhGlobalVec[vertIndex]);
            oneFaceVertIndexV.push_back(vertIndex);
            faceVertPV.push_back(mesh.point(vhGlobalVec[vertIndex]));

        }
        Traits::Point edg0 = faceVertPV[0]-faceVertPV[1];
        Traits::Point edg1 = faceVertPV[0]-faceVertPV[2];
        Traits::Point crossdir =  Math3DHelper::crossProduct(edg0,edg1);
        float area = crossdir.length();
        if(area < 1e-6) //1e-6
            continue; //三点共线的面片，这种面片可能会引起add_face 崩溃
        if(oneFaceVertHandleV[0].idx()==oneFaceVertHandleV[1].idx()||oneFaceVertHandleV[2].idx()==oneFaceVertHandleV[1].idx()||oneFaceVertHandleV[0].idx()==oneFaceVertHandleV[2].idx()) //顶点相同的面片过滤，这个按理不该在支撑库中出现
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {
            OpenMesh::FaceHandle face =  mesh.add_face(oneFaceVertHandleV);
            if(!face.is_valid())
            {
                vhsFailVV.push_back(oneFaceVertIndexV);
                faceIndexFailV.push_back(faceCnt);
            }
            else
            {
                triIndexToFaceIDMap.insert(faceCnt,face.idx()); //关闭 triIndexToFaceIDMap faceIDToTriIndexMap 存储，triToMesh 2G-->4.3G,放开则2G-->5G，说明两个变量每个占用内存350M
                faceIDToTriIndexMap.insert(face.idx(), faceCnt);

                //triIndexToFaceIDMap.emplace_back(faceCnt,face.idx());
                //faceIDToTriIndexMap.emplace_back(face.idx(),faceCnt);
            }
        }

    }
   // vhsFailVV.clear();
    std::vector<int> flagV;
    flagV.resize(vhsFailVV.size(),false); // vhsFailVV 存放了失败的面片
    std::vector<MyMesh> meshV;
    std::vector<std::map<int,int>> triIndexToFaceSourIDMapV;
    std::vector<std::map<int,int>> sourFaceIDToTriIndexMapV;
    while(true)
    {
        int remainFaceNum = 0;
        for(int i=0;i<vhsFailVV.size();i++)
        {
            if(!flagV[i])
            {
                remainFaceNum++;
            }
        }
        if(remainFaceNum < 1) //剩余面片全部加入了mesh
            break;
        MyMesh meshTemp = meshVert;
        std::vector<OpenMesh::VertexHandle> vhGlobalTempVec;
        vhGlobalTempVec.resize(meshTri.vertsCount);
        vhGlobalTempVec = vhGlobalVec;
        std::map<int,int> triIndexToSourFaceIDMapTemp;
        std::map<int,int> sourFaceIDToTriIndexMapTemp;
        std::map<int,int> faceIDSourTofaceIdDesMapTemp;
        /*
        #pragma omp parallel for num_threads(2) schedule(dynamic,10000)
        for(int vertIndexTemp=0;vertIndexTemp<meshTri.vertsCount;vertIndexTemp++) //把所有点加入 meshTemp ,这样会有很多点实际上没利用上，但逻辑简化了些
        {

            if(isStopFun != NULL && isStopFun())
            {
                continue;
            }
            QVector4D q(meshTri.vertsPtr[vertIndexTemp*3+0], meshTri.vertsPtr[vertIndexTemp*3+1], meshTri.vertsPtr[vertIndexTemp*3+2],0);
            q = mat*q;
            Traits::Point p(q[0], q[1],q[2]);
            #pragma omp critical(noConcurrentArea)
            {
                OpenMesh::VertexHandle v = meshTemp.add_vertex(p);//mesh.add_vertex 不是线程安全
                vhTempVec[vertIndexTemp] = std::move(v);
            }

        }
*/
        for(int i=0;i<vhsFailVV.size();i++) // 把失败的面片加入 meshTemp，添加过进入其他mesh 的就不用重复添加
        {
            if(isStopFun != NULL && isStopFun())
            {
                continue;
            }
            if(!flagV[i])
            {
                std::vector<int>& failFaceVertIndexV = vhsFailVV[i];
                std::vector<OpenMesh::VertexHandle> failFaceVertHandleV;
                for (int indexTemp = 0; indexTemp < 3; ++indexTemp)
                {
                    OpenMesh::VertexHandle tempVert=  vhGlobalTempVec[ failFaceVertIndexV[indexTemp] ];
                    failFaceVertHandleV.push_back(vhGlobalTempVec[ failFaceVertIndexV[indexTemp] ]);//vertFailIndexV[indexTemp] 之前添加面片时失败的顶点序号，以此索引到当前新mesh中的顶点
                }
                OpenMesh::FaceHandle faceTemp =  meshTemp.add_face(failFaceVertHandleV);
                if(faceTemp.is_valid()) //无效面片后续继续加入其他 mesh 中
                {
                    flagV[i] = true;
                    triIndexToSourFaceIDMapTemp[faceIndexFailV[i]] = faceTemp.idx();
                    sourFaceIDToTriIndexMapTemp[faceTemp.idx()] = faceIndexFailV[i];
                }
            }
        }
        if(isStopFun != NULL && isStopFun())
        {
            break;
        }
        triIndexToFaceSourIDMapV.push_back(std::move(triIndexToSourFaceIDMapTemp));
        sourFaceIDToTriIndexMapV.push_back(std::move(sourFaceIDToTriIndexMapTemp));
        meshV.push_back(std::move(meshTemp));
    }

    #ifdef _WIN32
    CompactProcessMemory(GetCurrentProcessId()); // 紧缩当前进程
    #endif

    //meshV.clear(); //关闭非流形功能的支持
    for(int i=0;i< meshV.size();i++) // meshV 加入 mesh 中， 损失拓扑结构，但不至于丢失面片
    {
        auto& meshTemp = meshV[i];
        std::map<int,int> vertSour2DesMap;
        for(auto& vertTemp:meshTemp.vertices())
        {
            int vertSourceId = vertTemp.idx();
            Traits::Point pTemp = meshTemp.point(vertTemp);
            OpenMesh::VertexHandle desVert = mesh.add_vertex(pTemp);
            int vertDesId = desVert.idx();
            vertSour2DesMap[vertSourceId] = vertDesId;
        }
        for(auto& sourceFaceTemp:meshTemp.faces())
        {
            std::vector<OpenMesh::VertexHandle> vhsVDesTemp;
            for(const auto& vertTemp:meshTemp.fv_range(sourceFaceTemp))
            {
                OpenMesh::VertexHandle vertTempDes(vertSour2DesMap[vertTemp.idx()]); //得到 desMesh 中对应的 顶点
                vhsVDesTemp.push_back(vertTempDes);
            }
            OpenMesh::FaceHandle faceDesTemp = mesh.add_face(vhsVDesTemp);
            if(!faceDesTemp.is_valid())
            {
                faceDesTemp = faceDesTemp;
            }
            else
            {
                triIndexToFaceIDMap.insert( sourFaceIDToTriIndexMapV[i][sourceFaceTemp.idx()], faceDesTemp.idx());
                faceIDToTriIndexMap.insert( faceDesTemp.idx(), sourFaceIDToTriIndexMapV[i][sourceFaceTemp.idx()] );

                //triIndexToFaceIDMap.emplace_back(sourFaceIDToTriIndexMapV[i][sourceFaceTemp.idx()],faceDesTemp.idx());
                //faceIDToTriIndexMap.emplace_back(faceDesTemp.idx(),sourFaceIDToTriIndexMapV[i][sourceFaceTemp.idx()]);
            }
        }
    }

    /* //测试发现并发过程中triIndex 对应的 faceid的值会随机，不并发时 triIndex==faceid , 并发机制下不会等值对应，但faceid 的最大值是 triIndexToFaceIDMap.size()-1,说明映射关系只是打乱了
    int minFaceId = std::numeric_limits<int>::max();
    int maxFaceId = -1;
    for(auto& ele:triIndexToFaceIDMap)
    {
        if(ele.second > maxFaceId)
            maxFaceId = ele.second;
        if(ele.second < minFaceId)
            minFaceId = ele.second;

    }
    */

    triIndexToFaceIDMap.sort();
    faceIDToTriIndexMap.sort();
    /* //bitshop5 模型中 triIndexToFaceIDMap排序后并不是顺着序号从Key:0--》size-1 ,因为有些传入的 faceindex 被过滤没构造到mesh中，后续的所有输入faceindex的客户端操作都需要校验faceindex 是否在mesh中存在
    for(int i=0;i<triIndexToFaceIDMap.size();i++)
    {
        auto itr = triIndexToFaceIDMap.find(i);
        if(itr !=  triIndexToFaceIDMap.end())
        {
            int key = itr->first;
            int value = itr->second;
        }
        else
        {
            i=i;
        }
    }
    */
    end_timer("MeshCommonArg::triToMesh time== ");
    return true;
}

bool MeshCommonArg::triToMeshOld(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,MyMesh& mesh,std::map<int,int>& triIndexToFaceIDMap,std::map<int,int>& faceIDToTriIndexMap,std::function<bool()> isStopFun)
{

    start_timer();
    std::vector<OpenMesh::VertexHandle> vhVec;
    vhVec.resize(meshTri.vertsCount);
    //同样的模型数据传入，并发下，多次对同一个模型面片的index 会对应到 不同的faceid，导致顶点绑定到空间关系上的逻辑因为是根据 faceid去做计算，所以会导致失效
     #pragma omp parallel for num_threads(2) schedule(dynamic,10000)
    for(int vertIndexTemp=0;vertIndexTemp<meshTri.vertsCount;vertIndexTemp++)
    {

        if(isStopFun != NULL && isStopFun())
        {
            continue;
        }
        QVector4D q(meshTri.vertsPtr[vertIndexTemp*3+0], meshTri.vertsPtr[vertIndexTemp*3+1], meshTri.vertsPtr[vertIndexTemp*3+2],0);
        q = mat*q;
        Traits::Point p(q[0], q[1],q[2]);
        #pragma omp critical(noConcurrentArea)
        {
            OpenMesh::VertexHandle v = mesh.add_vertex(p);//mesh.add_vertex 不是线程安全
            //vhVec.push_back(v);
            vhVec[vertIndexTemp] = std::move(v);
        }

    }
    int vertIndex = -1;
    int noValidFaceNum = 0;
    int continueNum = 0;
     #pragma omp parallel for num_threads(2) schedule(dynamic,10000)
    for (int faceCnt=0;faceCnt<meshTri.faceCount;faceCnt++) // part_supportsVec 转成 part_supportsMesh
    {
        if(isStopFun != NULL && isStopFun())
            continue;
        std::vector<OpenMesh::VertexHandle> vhs;
        for (int i = 0; i < 3; ++i)
        {
            vertIndex = meshTri.facesPtr[faceCnt*3+i];
            vhs.push_back(vhVec[vertIndex]);
        }
        if(vhs[0].idx()==vhs[1].idx()||vhs[2].idx()==vhs[1].idx()||vhs[0].idx()==vhs[2].idx()) //顶点相同的面片过滤，这个按理不该在支撑库中出现
        {
            //continue;
            continueNum++;
        }
         #pragma omp critical(noConcurrentArea)
        {
            OpenMesh::FaceHandle face =  mesh.add_face(vhs);
            if(!face.is_valid())
            {
                std::vector<OpenMesh::VertexHandle> vhsCopy;
                vhsCopy.push_back(vhs[2]);
                vhsCopy.push_back(vhs[1]);
                vhsCopy.push_back(vhs[0]);
                OpenMesh::FaceHandle face =  mesh.add_face(vhsCopy);
                if(!face.is_valid())
                {
                    noValidFaceNum++;
                    Traits::Point v0p = mesh.point(vhs[2]);
                    Traits::Point v1p = mesh.point(vhs[1]);
                    Traits::Point v2p = mesh.point(vhs[0]);

                    int vertIndex0 = meshTri.facesPtr[faceCnt*3+0];
                    int vertIndex1 = meshTri.facesPtr[faceCnt*3+1];
                    int vertIndex2 = meshTri.facesPtr[faceCnt*3+2];

                    QVector4D q0(meshTri.vertsPtr[vertIndex0*3+0], meshTri.vertsPtr[vertIndex0*3+1], meshTri.vertsPtr[vertIndex0*3+2],0);
                    QVector4D q1(meshTri.vertsPtr[vertIndex1*3+0], meshTri.vertsPtr[vertIndex1*3+1], meshTri.vertsPtr[vertIndex1*3+2],0);
                    QVector4D q2(meshTri.vertsPtr[vertIndex2*3+0], meshTri.vertsPtr[vertIndex2*3+1], meshTri.vertsPtr[vertIndex2*3+2],0);
                    q0=q0;
                    q1=q1;
                    q2=q2;
                    v2p = v2p;
                }
                else
                {
                    triIndexToFaceIDMap[faceCnt] = face.idx();
                    faceIDToTriIndexMap[face.idx()] = faceCnt;
                }

            }
            else
            {
                triIndexToFaceIDMap[faceCnt] = face.idx();
                faceIDToTriIndexMap[face.idx()] = faceCnt;
            }
        }

    }
    int faceNum = mesh.n_faces();
    int faceNumIn =  meshTri.faceCount;
    noValidFaceNum = noValidFaceNum;
    continueNum = continueNum;
    /* //测试发现并发过程中triIndex 对应的 faceid的值会随机，不并发时 triIndex==faceid , 并发机制下不会等值对应，但faceid 的最大值是 triIndexToFaceIDMap.size()-1,说明映射关系只是打乱了
    int minFaceId = std::numeric_limits<int>::max();
    int maxFaceId = -1;
    for(auto& ele:triIndexToFaceIDMap)
    {
        if(ele.second > maxFaceId)
            maxFaceId = ele.second;
        if(ele.second < minFaceId)
            minFaceId = ele.second;

    }
    */
    end_timer("MeshCommonArg::triToMesh time== ");
    return true;
}
/*
bool MeshCommonArg::triToMesh_old(const AnycubicSupport::GeomTrianglesPtr& meshTri,MyMesh& mesh,std::map<int,int>& triIndexToFaceIDMap)
{
    CmpVec comp;
    std::map<Traits::Point, OpenMesh::VertexHandle, CmpVec> vMap;
    for (int faceCnt=0;faceCnt<meshTri.faceCount;faceCnt++) // part_supportsVec 转成 part_supportsMesh
    {
        std::vector<OpenMesh::VertexHandle> vhs;
        for (int i = 0; i < 3; ++i)
        {
            int vertIndex = meshTri.facesPtr[faceCnt*3+i];

            Traits::Point p(meshTri.vertsPtr[vertIndex*3+0], meshTri.vertsPtr[vertIndex*3+1], meshTri.vertsPtr[vertIndex*3+2]);
            OpenMesh::VertexHandle v;
            if ((vMap.find(p)) == vMap.end()) {
                v = mesh.add_vertex(p);
                vMap[p] = v;
            }
            else
            {
                v = vMap[p];

            }

            vhs.push_back(v);
        }
        if(vhs[0].idx()==vhs[1].idx() || vhs[0].idx()==vhs[2].idx() || vhs[2].idx()==vhs[1].idx())
        {
             return false;
        }
        OpenMesh::FaceHandle face =  mesh.add_face(vhs);
        if(!face.is_valid())
        {

        }
        else
        {
            triIndexToFaceIDMap[faceCnt] = face.idx();
        }
    }
    return true;
}
*/
bool MeshCommonArg::getChildMesh(MyMesh& sourceMesh,std::set<OpenMesh::FaceHandle>& childMeshfaceSet,MyMesh& outChildMesh)
{
    QList<GeomTriangle> originModel;

        for(auto& faceTemp:childMeshfaceSet)
        {
            GeomTriangle geo;
            int index = 0;

            for(const auto& vert:sourceMesh.fv_range(faceTemp))
            {
                Traits::Point vp = sourceMesh.point(vert);
                geo.vertex[index++] = QVector3D(vp[0],vp[1],vp[2]);
            }
            Traits::Point normal = sourceMesh.calc_face_normal(faceTemp);
            geo.normal = QVector3D(normal[0],normal[1],normal[2]);
            originModel.push_back(geo);
        }

    triToMesh(originModel,outChildMesh);
    return true;
}
bool MeshCommonArg::read(MyMesh& mesh,const std::string &filename)
{
    OpenMesh::IO::Options opt = OpenMesh::IO::Options::FaceNormal;
    return OpenMesh::IO::read_mesh(mesh, filename, opt);
}

bool MeshCommonArg::write(MyMesh& mesh,const std::string &filename)
{
   // return true;
   // mesh.garbage_collection();
    if(isOpenWriteFile)
        return OpenMesh::IO::write_mesh(mesh, filename, OpenMesh::IO::Options::Binary);
    return true;
}
void MeshCommonArg::delFace(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle> &faces)
{
  //requestStatus(mesh);
    for(auto &face : faces)
    {
        mesh.delete_face(face, false);
    }
   // mesh.garbage_collection();
   // releaseStatus(mesh);
}
void MeshCommonArg::delFaceTest(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle> &faces)
{
    int faceN1 = mesh.n_faces();
   // requestStatus(mesh);
    int cnt1=0;
    int cnt2=0;
    int deletecnt=0;
    for(auto &face : faces)
    {
       // mesh.delete_face(face, false);
        bool res0 = mesh.status(face).deleted();

        mesh.status(face).set_deleted(true);
        bool res1 = mesh.status(face).deleted();
        res1 = res1;

    }
    //mesh.garbage_collection();
   // releaseStatus(mesh);

   // requestStatus(mesh);
    for(auto &face : faces)
    {
       // mesh.delete_face(face, false);
        bool res = mesh.status(face).deleted();
        if(mesh.status(face).deleted())
        {
            int i=0;
            i++;
        }
    }

    int faceN2 = mesh.n_faces();

    int cnt00 = 0;
    int cnt01 =0;
    int cnt03 =0;
    for(auto& face:mesh.faces())
    {
        cnt03++;
        bool res = mesh.status(face).deleted();
        if(mesh.status(face).deleted())
        {
            cnt00++;
            int i=0;
            i++;
        }
        else
        {
            cnt01++;
        }
    }
    cnt01 = cnt01;
    //releaseStatus(mesh);

}


void MeshCommonArg::requestStatus(MyMesh& mesh)
{
    if(!mesh.has_vertex_status())
        mesh.request_vertex_status();
    if(!mesh.has_face_status())
        mesh.request_face_status();
    if(!mesh.has_edge_status())
        mesh.request_edge_status();

}

void MeshCommonArg::releaseStatus(MyMesh& mesh)
{
    if(mesh.has_vertex_status())
        mesh.release_vertex_status();
    if(mesh.has_face_status())
        mesh.release_face_status();
    if(mesh.has_edge_status())
        mesh.release_edge_status();

}

//一个连通的面集，中间可能有洞，这样边缘线就会有多条
bool MeshCommonArg::boundaries(MyMesh& mesh,std::vector<Boundary>& outBoundaries)
{
   // MyMesh mesh;
   // mesh.assign(inMesh,true);
    std::vector<Boundary> boundaries;
    int loopCnt=0;
    requestStatus(mesh);
    for (const auto &halfedge : mesh.halfedges())
    {
        if (!halfedge.is_boundary())
            continue;
        Boundary boundary;
        auto next_halfedge = halfedge;
        bool isLoopErr = false;
        do
        {
            boundary.push_back(next_halfedge.from());
            mesh.status(next_halfedge).set_deleted(true); //这样在 for (const auto &halfedge : mesh.halfedges())时就不会取到被删除的边 next_halfedge.next();也不会取到删除的边
            next_halfedge = next_halfedge.next();
            loopCnt++;
            if(loopCnt > 1000)
            {
                isLoopErr = true;
                break;
            }
        } while (next_halfedge != halfedge);
        if(isLoopErr)
        {
            break;
        }
        outBoundaries.push_back(std::move(boundary));
    }
    releaseStatus(mesh);
    return true;
}
std::pair<int,int> MeshCommonArg::getEdgeVertIdPair(int firstVertId,int secondVertId)
{
    if(firstVertId < secondVertId)
        return std::move(std::pair<int,int>(firstVertId,secondVertId));
    else
        return std::move(std::pair<int,int>(secondVertId,firstVertId));
}
//先考虑理想情况下的翻转，对于边缘，有洞 的各种情况先不做考虑
//vertSet 这些点是联通的。对这些点构成的边集合进行翻转
bool MeshCommonArg::flipEdges(MyMesh& mesh,std::set<OpenMesh::VertexHandle>& vertSet)
{

	if (vertSet.size() == 0)
		return true;
    int flipCnt = 0;
    OpenMesh::VertexHandle startEdgeFromVert = *vertSet.begin();
    OpenMesh::VertexHandle startEdgeToVert;
    for(const auto& vert:mesh.vv_range(startEdgeFromVert))
    {
        if(vertSet.find(vert) != vertSet.end())
        {
            startEdgeToVert = vert;
            break;
        }
    }
    OpenMesh::HalfedgeHandle startEdge = mesh.find_halfedge(startEdgeFromVert,startEdgeToVert);
    std::set<std::pair<int,int>> growEdgeSet;
    std::set<std::pair<int,int>> visitEdgeSet;
    growEdgeSet.insert(getEdgeVertIdPair(startEdgeFromVert.idx(),startEdgeToVert.idx()) );
    while(growEdgeSet.size() >0)
    {
        std::pair<int,int> oneEdge = *growEdgeSet.begin();
         growEdgeSet.erase(growEdgeSet.begin());
        if(visitEdgeSet.find(oneEdge) != visitEdgeSet.end())
        {
            continue;
        }
        visitEdgeSet.insert(oneEdge);

        OpenMesh::VertexHandle firstVert = mesh.vertex_handle( oneEdge.first);
        OpenMesh::VertexHandle secondVert = mesh.vertex_handle( oneEdge.second);
        if(!firstVert.is_valid())
        {
            continue;
        }
        if(!secondVert.is_valid())
        {
            continue;
        }
        OpenMesh::HalfedgeHandle publicEdge = mesh.find_halfedge(firstVert,secondVert);
        OpenMesh::FaceHandle curFace = mesh.face_handle(publicEdge);
        if(!curFace.is_valid())
        {
            continue;
        }
        if(!publicEdge.is_valid())
        {
            continue;
        }
        OpenMesh::HalfedgeHandle oppositePublicEdge = mesh.opposite_halfedge_handle( publicEdge);
        OpenMesh::FaceHandle oppositeFace = mesh.face_handle(oppositePublicEdge);
        if(!oppositeFace.is_valid())
        {
            continue;
        }
        if(!oppositePublicEdge.is_valid())
        {
            continue;
        }
        OpenMesh::VertexHandle curfaceThirdVert = mesh.to_vertex_handle(mesh.next_halfedge_handle(publicEdge));
        OpenMesh::VertexHandle oppositfaceThirdVert = mesh.to_vertex_handle(mesh.next_halfedge_handle(mesh.opposite_halfedge_handle( publicEdge) ));
        bool isFindFirstVert = vertSet.find(firstVert)!=vertSet.end()?true:false;
        bool isFindSecondVert = vertSet.find(secondVert)!=vertSet.end()?true:false;
        bool isFindCurfaceThirdVert = vertSet.find(curfaceThirdVert)!=vertSet.end()?true:false;
        bool isFindOppositfaceThirdVert = vertSet.find(oppositfaceThirdVert)!=vertSet.end()?true:false;
        if(isFindFirstVert || isFindCurfaceThirdVert)
        {
            std::pair<int,int> oneEdge = getEdgeVertIdPair(firstVert.idx(),curfaceThirdVert.idx());
            if(visitEdgeSet.find(oneEdge) == visitEdgeSet.end())
            {
                growEdgeSet.insert(std::move(oneEdge));

            }

        }
        if(isFindFirstVert || isFindOppositfaceThirdVert)
        {
            std::pair<int,int> oneEdge = getEdgeVertIdPair(firstVert.idx(),oppositfaceThirdVert.idx());
            if(visitEdgeSet.find(oneEdge) == visitEdgeSet.end())
            {
                growEdgeSet.insert(std::move(oneEdge));

            }

        }
        if(isFindSecondVert || isFindCurfaceThirdVert)
        {
            std::pair<int,int> oneEdge = getEdgeVertIdPair(secondVert.idx(),curfaceThirdVert.idx());
            if(visitEdgeSet.find(oneEdge) == visitEdgeSet.end())
            {
                growEdgeSet.insert(std::move(oneEdge));

            }

        }
        if(isFindSecondVert || isFindOppositfaceThirdVert)
        {
            std::pair<int,int> oneEdge = getEdgeVertIdPair(secondVert.idx(),oppositfaceThirdVert.idx());
            if(visitEdgeSet.find(oneEdge) == visitEdgeSet.end())
            {
                growEdgeSet.insert(std::move(oneEdge));

            }

        }
        //判断是否需要翻转 ，会失去细节，导致没必要的变形，也可以采用替代方法，防止变形，另外需要增加模型的顶点边的合并，
        //才能保证细小的三角形可以在变形中消失，单次变形一步只能前进一点点，每次前进中检查下一次能允许前进的距离，出现不合理的面片则简化去除。
        //或者有没有办法在变形处理结果后，一次性将模型修复。否则需要计算单次变形允许的程序，然后逐步变形，但如何得到单次变形的程度数据
        //设置三边的最小长度，不符合的则简化与翻转，根据允许的最小边的长度可以知道单次变形的最小量。
        Traits::Point triVp1 = mesh.point(firstVert);
        Traits::Point triVp2 = mesh.point(secondVert);
        Traits::Point triVp0 = mesh.point(curfaceThirdVert);
        Traits::Point oppositfaceThirdVp = mesh.point(oppositfaceThirdVert);
        bool isNeedFlip = Math3DHelper::isTriCircumcircleHasVert(triVp0,triVp1,triVp2,oppositfaceThirdVp);
        if(isNeedFlip)
        {
            visitEdgeSet.insert(getEdgeVertIdPair(curfaceThirdVert.idx(),oppositfaceThirdVert.idx()) );
            OpenMesh::EdgeHandle edgeH = mesh.edge_handle(publicEdge);
            Traits::Point curFaceNormal = mesh.calc_face_normal(curFace);
            Traits::Point oppositeFaceNormal = mesh.calc_face_normal(oppositeFace);
            double dotValue = Math3DHelper::dotProduct(curFaceNormal,oppositeFaceNormal);
            float angle = 20;
            double cos = std::cos(angle * M_PI / 180.0);
            if(edgeH.is_valid() && dotValue >cos)
            {
               bool flipRes =  mesh.is_flip_ok(edgeH);
               if(flipRes) //此处不设置这个条件会出现崩溃的现象
               {
                    mesh.flip(mesh.edge_handle(publicEdge));
                    flipCnt++;
                    //if(flipCnt > 2)
                      //  return true;
               }

            }

        }

    }
    return true;
}

bool MeshCommonArg::checkHasSameVert(MyMesh& mesh,std::map<OpenMesh::FaceHandle,Traits::Point>& faceNormalMap)
{
    //return true;
    CmpVec comp;
    std::map<Traits::Point, Traits::Point, CmpVec> vMap(comp);
    for(auto& vert:mesh.vertices())
    {
        Traits::Point p = mesh.point(vert);
        if(vMap.find(p) != vMap.end())
        {
            p=p;
        }
        else
        {
            vMap[p] = p;
        }
    }
    bool needSaveNoraml = false;
    if(faceNormalMap.size()==0)
        needSaveNoraml = true;
    for(auto& face:mesh.faces())
    {
        if(needSaveNoraml)
        {
            Traits::Point normal = mesh.calc_face_normal(face);
            faceNormalMap[face] = normal;
        }
        else
        {
            Traits::Point normal = mesh.calc_face_normal(face);
            if(Math3DHelper::dotProduct(normal,faceNormalMap[face]) < 0)
            {
                normal = normal;
            }
        }
        std::set<int> idSet;
        for(const auto& vert:mesh.fv_range(face))
        {
            int id = vert.idx();
            if(idSet.find(id) != idSet.end())
            {
                id = id;
            }
            else
            {
                idSet.insert(id);
            }
        }
    }
    return true;
}
bool MeshCommonArg::checkFaceEdgeValid(MyMesh& mesh,OpenMesh::HalfedgeHandle hf,double lenCritical)
{
    OpenMesh::FaceHandle curOppositface = mesh.face_handle(mesh.opposite_halfedge_handle(hf));
    if(curOppositface.is_valid())
    {
        for (const auto& hf : mesh.fh_range(curOppositface))
        {
            double edgeLen = mesh.calc_edge_length(hf);
            if(edgeLen < lenCritical)
                return false;

        }
    }

    OpenMesh::FaceHandle curface = mesh.face_handle(hf);
    if(curface.is_valid())
    {
        for (const auto& hf : mesh.fh_range(curface))
        {
            double edgeLen = mesh.calc_edge_length(hf);
            if(edgeLen < lenCritical)
                return false;

        }
    }
    return true;

}
bool MeshCommonArg::isCollapseOneEdgeOk(MyMesh& mesh,OpenMesh::HalfedgeHandle hf,OpenMesh::VertexHandle noMoveVert)
{
    OpenMesh::FaceHandle curFace = mesh.face_handle(hf);
    OpenMesh::HalfedgeHandle curOppositeHf = mesh.opposite_halfedge_handle(hf);
    OpenMesh::FaceHandle curOppositeFace = mesh.face_handle(curOppositeHf);

    std::vector<OpenMesh::FaceHandle> rangeFace;
    OpenMesh::VertexHandle fromVert  = mesh.from_vertex_handle(hf);
    OpenMesh::VertexHandle toVert  = mesh.to_vertex_handle(hf);
    if(noMoveVert.is_valid())
    {
        if(fromVert==noMoveVert)
        {
            return false;
        }
    }
    for(const auto& face:mesh.vf_range(fromVert))
    {
        rangeFace.push_back(face);
    }
    std::map<OpenMesh::FaceHandle,std::vector<OpenMesh::VertexHandle>> fvMap;
    std::map<OpenMesh::FaceHandle,std::vector<OpenMesh::VertexHandle>> fvNewMap;

    std::vector<OpenMesh::VertexHandle> fvVecTemp;
    for(auto& face:rangeFace) // fvMap ：fromvert 周围的面片
    {
        fvVecTemp.clear();
        for(const auto& vert:mesh.fv_range(face))
        {
            fvVecTemp.push_back(vert);
        }
        fvMap[face] = fvVecTemp;
    }
    for(auto& face:fvMap)
    {
        if(face.first==curFace || face.first==curOppositeFace) //fromvert 折叠到 tovert,面片curFace,curOppositeFace会被删除
        {
            continue;
        }
        /* openmesh 的面片点序一定是逆时针
		{//test
            Traits::Point vp0 = mesh.point(face.second[0]);
            Traits::Point vp1 = mesh.point(face.second[1]);
            Traits::Point vp2 = mesh.point(face.second[2]);
            Traits::Point normal = Math3DHelper::getNormal(vp0, vp1, vp2);
            Traits::Point normalOriginal = mesh.calc_face_normal(face.first);
			double crossvalue = Math3DHelper::dotProduct(normal, normalOriginal);
			if (crossvalue < std::cos(M_PI*5.0 / 180)) //手动计算的结果和openmmesh 计算的结果不一致
			{
				crossvalue = crossvalue;
			}
		}
        */
		std::vector<OpenMesh::VertexHandle> vertvec;
        for(const auto& vert:face.second) //折叠产生的新面片的三个端点
        {
            if(vert == fromVert)
            {
                vertvec.push_back(toVert);
            }
            else
            {
                vertvec.push_back(vert);
            }

        }
        fvNewMap[face.first] = vertvec;


    }

    for(auto& face:fvNewMap)
    {
        Traits::Point vp0 = mesh.point(face.second[0]);
        Traits::Point vp1 = mesh.point(face.second[1]);
        Traits::Point vp2 = mesh.point(face.second[2]);
        Traits::Point normal = Math3DHelper::getNormal(vp0,vp1,vp2);
        Traits::Point normalOriginal = mesh.calc_face_normal(face.first);
        double crossvalue = Math3DHelper::dotProduct(normal,normalOriginal);
        //if(crossvalue < 1e-2)
        if(crossvalue < std::cos(M_PI*85.0/180)) //折叠后法向变形超过 80 度则不允许 ,crossvalue若接近 -1，则说明折叠出现面片反向的问题
            return false;
    }


    return true;
}
bool MeshCommonArg::collapseOneEdge(MyMesh& mesh,OpenMesh::HalfedgeHandle hf,std::set<OpenMesh::FaceHandle>& regionFaceSet,std::vector<OpenMesh::HalfedgeHandle>& newAddHalfedgeVec,std::vector<OpenMesh::FaceHandle>& newAddFaceVec)
{
    OpenMesh::FaceHandle curFace = mesh.face_handle(hf);
    OpenMesh::HalfedgeHandle curOppositeHf = mesh.opposite_halfedge_handle(hf);
    OpenMesh::FaceHandle curOppositeFace = mesh.face_handle(curOppositeHf);

    std::vector<OpenMesh::FaceHandle> rangeFace;
    OpenMesh::VertexHandle fromVert  = mesh.from_vertex_handle(hf);
    OpenMesh::VertexHandle toVert  = mesh.to_vertex_handle(hf);
    for(const auto& face:mesh.vf_range(fromVert))
    {
        rangeFace.push_back(face);
    }
    std::map<OpenMesh::FaceHandle,std::vector<OpenMesh::VertexHandle>> fvMap;
    std::map<OpenMesh::FaceHandle,std::vector<OpenMesh::VertexHandle>> fvNewMap;
    std::vector<std::pair<OpenMesh::VertexHandle,std::vector<OpenMesh::VertexHandle>>> addNewHfData;
    std::vector<OpenMesh::VertexHandle> fvVecTemp;
    for(auto& face:rangeFace)//fvMap: 面片与其三个端点的map
    {
        fvVecTemp.clear();
        for(const auto& vert:mesh.fv_range(face))
        {
            fvVecTemp.push_back(vert);
        }
        fvMap[face] = fvVecTemp;
    }
    for(auto& face:fvMap)//fvNewMap 存放折叠后的新面片的顶点数据
    {
        if(face.first==curFace || face.first==curOppositeFace)
        {
            mesh.delete_face(face.first,false);
			continue;
        }
        std::vector<OpenMesh::VertexHandle> vertvec;
        for(const auto& vert:face.second)
        {
            if(vert == fromVert)
            {
                vertvec.push_back(toVert);
            }
            else
            {
                vertvec.push_back(vert);
            }

        }
        fvNewMap[face.first] = vertvec;
        addNewHfData.emplace_back(toVert,vertvec); //折叠产生的新半边



    }
    for(auto& face:fvNewMap)
    {
        mesh.delete_face(face.first,false);
    }
    for(auto& face:fvNewMap) //添加新面片
    {
        bool isRegionFace = mesh.status(face.first).selected(); //折叠前的面片如果怕标记是球体区域内的，则折叠对应结果的面片也继续打上标记，还有该新面片的三个边都打上标记
        OpenMesh::FaceHandle faceres = mesh.add_face(face.second);
        if(!faceres.is_valid())
        {
            faceres = faceres;
        }
        else
        {
            if(isRegionFace) //模型简化区域内的面片添加，则做上标记，并存入小堆中
            {
                newAddFaceVec.push_back(std::move(faceres));
                mesh.status(faceres).set_selected(true);
                for(const auto& hf:mesh.fh_range(faceres))
                {
                    mesh.status(hf).set_selected(true);

                }
            }
        }
    }
    for(auto& ele: addNewHfData)//导出新的半边,模型简化区域的边界上的半边不会导出添入小堆
    {
        for(auto& vertTemp:ele.second)
        {
            if(vertTemp!=ele.first) //新面片的端点不是 发生折叠移动的端点ele.first，则ele.first 与 vertTemp 构成半边， 底边未发生移动的两个端点构成的半边是否需要导出，毕竟之前的面片已经删除？？？
            {
                OpenMesh::HalfedgeHandle hf = mesh.find_halfedge(vertTemp,ele.first);
                OpenMesh::HalfedgeHandle hfopposite = mesh.opposite_halfedge_handle(hf);
                if(mesh.status(hf).selected()) //模型简化区域内的半边导出，需要加入小堆
                    newAddHalfedgeVec.push_back(hf);
                if(mesh.status(hfopposite).selected())
                    newAddHalfedgeVec.push_back(hfopposite);
            }
        }
    }


    mesh.delete_vertex(fromVert);

    return true;
}
bool MeshCommonArg::collapseEdges(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& faceSet)
{
   // MyMesh& mesh = ModelMeshManager::instance().getMesh();
   // std::set<OpenMesh::FaceHandle> faceInBallSet;
   // getBallRegionByVertHandle(centerVertHandle, ballR,faceInBallSet);
    std::set<OpenMesh::HalfedgeHandle> hfSet;
    std::set<OpenMesh::HalfedgeHandle> UnEnableColHfSet;
    std::set<OpenMesh::FaceHandle> regionFaceSet = faceSet;
    for(auto& face:faceSet)
    {
        for(const auto& hf:mesh.fh_range(face))
        {
            hfSet.insert(hf);
            mesh.status(face).set_selected(true);
            for(const auto& hf:mesh.fh_range(face))
            {
                mesh.status(hf).set_selected(true);

            }
        }
    }

    while(hfSet.size()>0)
    {
        auto edgeItr = hfSet.begin();
        OpenMesh::HalfedgeHandle edge = *edgeItr;
        bool isDel = mesh.status(edge).deleted();
        if(isDel )
        {
            hfSet.erase(edgeItr);
            continue;
        }
		if ( !edge.is_valid())
		{
			hfSet.erase(edgeItr);
			continue;
		}
        
        if(UnEnableColHfSet.find(edge) != UnEnableColHfSet.end())
        {
            hfSet.erase(edgeItr);
            continue;
        }
        
        double edgeLen = mesh.calc_edge_length(edge);


        if(edgeLen < 2)
        {

            std::vector<OpenMesh::HalfedgeHandle> curHfBeforeVec;
            OpenMesh::HalfedgeHandle nextEdg = mesh.next_halfedge_handle(edge);
            OpenMesh::HalfedgeHandle nextnextEdg = mesh.next_halfedge_handle(nextEdg);
            curHfBeforeVec.push_back(edge);
            curHfBeforeVec.push_back(nextEdg);
            curHfBeforeVec.push_back(nextnextEdg);

            std::vector<OpenMesh::HalfedgeHandle> oppositeHfBeforeVec;
            OpenMesh::HalfedgeHandle oppositeEdg = mesh.opposite_halfedge_handle(edge);
            OpenMesh::HalfedgeHandle oppositenextEdg = mesh.next_halfedge_handle(oppositeEdg);
            OpenMesh::HalfedgeHandle oppositenextnextEdg = mesh.next_halfedge_handle(oppositenextEdg);
            oppositeHfBeforeVec.push_back(oppositeEdg);
            oppositeHfBeforeVec.push_back(oppositenextEdg);
            oppositeHfBeforeVec.push_back(oppositenextnextEdg);



            OpenMesh::FaceHandle curFace = mesh.face_handle(edge);
            OpenMesh::FaceHandle OppositecurFace = mesh.face_handle(oppositeEdg);
            if(!curFace.is_valid() ||!OppositecurFace.is_valid() )
            {
                hfSet.erase(edgeItr);
                continue;
            }
            bool collapseRes2 = mesh.is_collapse_ok(edge);
            bool collapseRes1 = isCollapseOneEdgeOk(mesh,edge);
            if( collapseRes1 != collapseRes1)
            {
                collapseRes1 = collapseRes1;
            }
            if(collapseRes2 && !collapseRes1)
            {
                collapseRes1 = collapseRes1;

            }
            if(!collapseRes2 && collapseRes1)
            {
               collapseRes1 = collapseRes1;

            }
            if(!collapseRes1 || !collapseRes2)
            {

                hfSet.erase(edgeItr);
                continue;
            }
            {
                OpenMesh::VertexHandle verStart = mesh.from_vertex_handle(edge);
                OpenMesh::VertexHandle verEnd = mesh.to_vertex_handle(edge);
                for(const auto& hf:mesh.voh_range(verStart))
                {
                    UnEnableColHfSet.insert(hf);
                    OpenMesh::HalfedgeHandle oppositeEdg = mesh.opposite_halfedge_handle(edge);
                    UnEnableColHfSet.insert(oppositeEdg);

                }
                for(const auto& hf:mesh.voh_range(verEnd))
                {
                    UnEnableColHfSet.insert(hf);
                    OpenMesh::HalfedgeHandle oppositeEdg = mesh.opposite_halfedge_handle(edge);
                   // UnEnableColHfSet.insert(oppositeEdg);
                }
            }
            //mesh.collapse(edge);
            std::vector<OpenMesh::HalfedgeHandle> newAddHalfedgeVec;
            std::vector<OpenMesh::FaceHandle> newAddFaceVec;
            collapseOneEdge(mesh,edge,regionFaceSet,newAddHalfedgeVec,newAddFaceVec);
            bool isValid1 = edge.is_valid();
            bool isValid2 = nextEdg.is_valid();
            bool isValid3 = nextnextEdg.is_valid();
            bool isValid4 = oppositeEdg.is_valid();
            bool isValid5 = oppositenextEdg.is_valid();
            bool isValid6 = oppositenextnextEdg.is_valid();

            bool isDel1 = mesh.status(edge).deleted();
            bool isDel2 = mesh.status(nextEdg).deleted();
            bool isDel3 = mesh.status(nextnextEdg).deleted();
            bool isDel4 = mesh.status(oppositeEdg).deleted();
            bool isDel5 = mesh.status(oppositenextEdg).deleted();
            bool isDel6 = mesh.status(oppositenextnextEdg).deleted();

            if(!isValid1 || !isValid2 ||!isValid3 ||!isValid4 ||!isValid5 ||!isValid6)
            {
                isValid1 = isValid1;
            }
            if( !( isDel1&&!isDel2&&isDel3&&isDel4&&isDel5&&!isDel6 ))
            {
                isDel1 = isDel1;
            }
        }
        else
        {
            hfSet.erase(edgeItr);
        }
    }
    return true;

}
bool MeshCommonArg::findCollapseEdge(MyMesh& mesh, double criticalLen,std::priority_queue<EdgeLenEle, std::vector<EdgeLenEle>, EdgeLenEleCmpVec>& min_heap,EdgeLenEle& eleMinOut)
{
	EdgeLenEle eleMin;
	bool isFind = false;
	std::vector<EdgeLenEle> checkEleVec;
    while (min_heap.size()>0)  //从小到大
	{
		EdgeLenEle ele = min_heap.top();
		min_heap.pop();
        if(!ele.hf.is_valid())
            continue;
        if(mesh.status(ele.hf).deleted())
            continue;
        if (ele.length > criticalLen)
		{
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.length,vecEle.hf);
            }

            return false;
		}
        bool collapseResOpenMesh = mesh.is_collapse_ok(ele.hf);
        bool collapseResMy = isCollapseOneEdgeOk(mesh, ele.hf);
		if (collapseResOpenMesh && collapseResMy)
		{
            eleMinOut = ele;
			isFind = true;
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.length,vecEle.hf);
            }
            return true;

		}
        else
        {
            checkEleVec.emplace_back(ele.length,ele.hf);
        }

	}
    return false;
}
bool MeshCommonArg::findCollapseFaceByMinArea(MyMesh& mesh,double criticalArea, std::priority_queue<FaceAreaEle, std::vector<FaceAreaEle>, FaceAreaEleCmpVec>& min_heap, std::set<OpenMesh::FaceHandle>& regionFaceSet,FaceAreaEle& eleMinOut,OpenMesh::HalfedgeHandle& collapseEdgeOut,OpenMesh::VertexHandle noMoveVert)
{
    bool isFind = false;
    std::vector<FaceAreaEle> checkEleVec;
    std::vector<std::pair<double,OpenMesh::HalfedgeHandle>> lengthHfVec;

    while (min_heap.size()>0)  //从小到大
    {
        FaceAreaEle ele = min_heap.top();
        min_heap.pop();
        if(!ele.face.is_valid())
            continue;
        if(mesh.status(ele.face).deleted())
            continue;
        if (ele.area > criticalArea)
        {
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.area,vecEle.face);
            }

            return false;
        }
        lengthHfVec.clear();
        for(const auto& hf:mesh.fh_range(ele.face))
        {
            lengthHfVec.emplace_back(mesh.calc_edge_length(hf),hf);
        }
        std::sort(lengthHfVec.begin(),lengthHfVec.end(),[&](std::pair<double,OpenMesh::HalfedgeHandle>& ele0,std::pair<double,OpenMesh::HalfedgeHandle>& ele1){
                return ele0.first <ele1.first;
        });
        bool isCanCollapse =false;
        int index = -1;
        bool isopposite= false;
        OpenMesh::HalfedgeHandle oppositHf;
        OpenMesh::FaceHandle oppositFace;
        for(auto& ele:lengthHfVec) //从最短的边开始进行检测，找出允许折叠的边
        {
            index++;
            bool collapseResOpenMesh = mesh.is_collapse_ok(ele.second);
            bool collapseResMy = isCollapseOneEdgeOk(mesh, ele.second,noMoveVert);
            if (collapseResOpenMesh && collapseResMy)
			{
				isCanCollapse = true;
				break;
			}
            else //反向折叠
            {
                oppositHf = mesh.opposite_halfedge_handle(lengthHfVec[0].second);
                oppositFace = mesh.face_handle(oppositHf);
                if(oppositFace.is_valid())
                {
                    bool isRegionFace = mesh.status(oppositFace).selected();
                    if(isRegionFace)
                    {
                        bool collapseResOpenMesh = mesh.is_collapse_ok(oppositHf);
                        bool collapseResMy = isCollapseOneEdgeOk(mesh, oppositHf,noMoveVert);
                        if (collapseResOpenMesh && collapseResMy)
                        {
                            isCanCollapse = true;
                            isopposite = true;
                            break;
                        }
                    }
                }

            }
        }

        if (isCanCollapse)
        {
            if(!isopposite)
            {
                eleMinOut = ele;
                collapseEdgeOut = lengthHfVec[index].second;
            }
            else
            {
                eleMinOut.face = oppositFace;
                eleMinOut.area = mesh.calc_face_area(oppositFace);
                collapseEdgeOut = oppositHf;
            }


            isFind = true;
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.area,vecEle.face);
            }
            return true;

        }
        else
        {
            checkEleVec.emplace_back(ele.area,ele.face);
        }

    }
    return false;
}
bool MeshCommonArg::findCollapseFaceByMinArea2(MyMesh& mesh,double criticalArea,int areaFactor,double criticalEdgeFactor, double criticalEdgeLength,std::priority_queue<FaceAreaEle, std::vector<FaceAreaEle>, FaceAreaEleCmpVec>& min_heap, std::set<OpenMesh::FaceHandle>& regionFaceSet,FaceAreaEle& eleMinOut,OpenMesh::HalfedgeHandle& collapseEdgeOut,OpenMesh::VertexHandle noMoveVert)
{
    bool isFind = false;
    std::vector<FaceAreaEle> checkEleVec;
    std::vector<std::pair<double,OpenMesh::HalfedgeHandle>> lengthHfVec;

    while (min_heap.size()>0)  //从小到大
    {
        FaceAreaEle ele = min_heap.top();
        min_heap.pop();
        if(!ele.face.is_valid())
            continue;
        if(mesh.status(ele.face).deleted())
            continue;
        if (ele.area > areaFactor*criticalArea)
        {
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.area,vecEle.face);
            }

            return false;
        }
        lengthHfVec.clear();
        for(const auto& hf:mesh.fh_range(ele.face))
        {
            lengthHfVec.emplace_back(mesh.calc_edge_length(hf),hf);
        }
        std::sort(lengthHfVec.begin(),lengthHfVec.end(),[&](std::pair<double,OpenMesh::HalfedgeHandle>& ele0,std::pair<double,OpenMesh::HalfedgeHandle>& ele1){
                return ele0.first <ele1.first;
        });
        bool isCanCollapse =false;
        int index = -1;
        bool isopposite= false;
        OpenMesh::HalfedgeHandle oppositHf;
        OpenMesh::FaceHandle oppositFace;
        if(ele.area > criticalArea) //  ele.area > criticalArea && ele.area < 3*criticalArea
        {
            double edgeFactor = lengthHfVec[0].first /lengthHfVec[2].first;
            if(edgeFactor < criticalEdgeFactor && lengthHfVec[0].first < criticalEdgeLength)
            {
                bool collapseResOpenMesh = mesh.is_collapse_ok(lengthHfVec[0].second);
                bool collapseResMy = isCollapseOneEdgeOk(mesh, lengthHfVec[0].second,noMoveVert);
                if (collapseResOpenMesh && collapseResMy)
                {
                    index = 0;
                    isCanCollapse = true;
                }
                else //反向折叠
                {
                    oppositHf = mesh.opposite_halfedge_handle(lengthHfVec[0].second);
                    oppositFace = mesh.face_handle(oppositHf);
                    if(oppositFace.is_valid())
                    {
                        bool isRegionFace = mesh.status(oppositFace).selected();
                        if(isRegionFace)
                        {
                            bool collapseResOpenMesh = mesh.is_collapse_ok(oppositHf);
                            bool collapseResMy = isCollapseOneEdgeOk(mesh, oppositHf,noMoveVert);
                            if (collapseResOpenMesh && collapseResMy)
                            {
								index = 0;
                                isCanCollapse = true;
                                isopposite = true;
                            }
                        }
                    }

                }
            }
        }
        else  //ele.area <= criticalArea
        {
            for(auto& edgeEle:lengthHfVec) //从最短的边开始进行检测，找出允许折叠的边
            {
                index++;
                bool collapseResOpenMesh = mesh.is_collapse_ok(edgeEle.second);
                bool collapseResMy = isCollapseOneEdgeOk(mesh, edgeEle.second,noMoveVert);
                if (collapseResOpenMesh && collapseResMy)
                {
                    isCanCollapse = true;
                    break;
                }
                else //反向折叠
                {
                    oppositHf = mesh.opposite_halfedge_handle(edgeEle.second);
                    oppositFace = mesh.face_handle(oppositHf);
                    if(oppositFace.is_valid())
                    {
                        bool isRegionFace = mesh.status(oppositFace).selected();
                        if(isRegionFace)
                        {
                            bool collapseResOpenMesh = mesh.is_collapse_ok(oppositHf);
                            bool collapseResMy = isCollapseOneEdgeOk(mesh, oppositHf,noMoveVert);
                            if (collapseResOpenMesh && collapseResMy)
                            {
                                isCanCollapse = true;
                                isopposite = true;
                                break;
                            }
                        }
                    }

                }
            }
        }


        if (isCanCollapse)
        {
            if(!isopposite)
            {
                eleMinOut = ele;
                collapseEdgeOut = lengthHfVec[index].second;
            }
            else
            {
                eleMinOut.face = oppositFace;
                eleMinOut.area = mesh.calc_face_area(oppositFace);
                collapseEdgeOut = oppositHf;
            }

            isFind = true;
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.area,vecEle.face);
            }
            return true;

        }
        else
        {
            checkEleVec.emplace_back(ele.area,ele.face);
        }

    }
    return false;
}
bool MeshCommonArg::findCollapseFaceByEdgeFactor(MyMesh& mesh,double criticalEdgeFactor, std::priority_queue<FacToEdgeFactorEle, std::vector<FacToEdgeFactorEle>, EdgeFactorEleCmpVec>& min_heap, std::set<OpenMesh::FaceHandle>& regionFaceSet,FacToEdgeFactorEle& eleMinOut,OpenMesh::HalfedgeHandle& collapseEdgeOut,OpenMesh::VertexHandle noMoveVert)
{
    bool isFind = false;
    std::vector<FacToEdgeFactorEle> checkEleVec;
    std::vector<std::pair<double,OpenMesh::HalfedgeHandle>> lengthHfVec;
    std::vector<double> lengthVec;

/*
	std::vector<FacToEdgeFactorEle> vectemp;
	while (min_heap.size() > 0)
	{
		FacToEdgeFactorEle ele = min_heap.top();
		min_heap.pop();
		if (ele.face.is_valid() && !mesh.status(ele.face).deleted())
		{
			lengthVec.clear();
			for (const auto& hf : mesh.fh_range(ele.face))
			{
				lengthVec.emplace_back(mesh.calc_edge_length(hf));
			}
			std::sort(lengthVec.begin(), lengthVec.end(), [&](double& ele0, double& ele1) {
				return ele0 < ele1;
			});
			//double factor = lengthHfVec[2]/lengthHfVec[0];
			double factor = lengthVec[0] / lengthVec[2]; //小堆方式，越小的值越先取出处理，所以 小边/大边
			if (std::abs(ele.edgeFactor - factor) > 1e-3)
			{
				std::cout << "___" << ele.edgeFactor << " " << factor;

			}
		}
		vectemp.push_back(std::move(ele));
	}
	for (auto& ele : vectemp)
	{
		min_heap.emplace(ele.edgeFactor, ele.face);
	}
*/


    while (min_heap.size()>0)  //从小到大
    {
        FacToEdgeFactorEle ele = min_heap.top();
        min_heap.pop();
        if(!ele.face.is_valid())
            continue;
        if(mesh.status(ele.face).deleted())
            continue;
        if (ele.edgeFactor > criticalEdgeFactor) //到达阈值，将 checkEleVec放回 小堆
        {
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.edgeFactor,vecEle.face);
            }

            return false;
        }
        lengthHfVec.clear();
        for(const auto& hf:mesh.fh_range(ele.face))
        {
            lengthHfVec.emplace_back(mesh.calc_edge_length(hf),hf);
        }
        std::sort(lengthHfVec.begin(),lengthHfVec.end(),[&](std::pair<double,OpenMesh::HalfedgeHandle>& ele0,std::pair<double,OpenMesh::HalfedgeHandle>& ele1){
                return ele0.first <ele1.first;
        });
        bool isCanCollapse =false;
        int index = -1;
        int cnt = 0;
        bool isopposite= false;
        OpenMesh::HalfedgeHandle oppositHf;
        OpenMesh::FaceHandle oppositFace;
        for(auto& ele:lengthHfVec) //从最短的边开始进行检测，找出允许折叠的边
        {
            cnt++;
            if(cnt>1) //只折叠最短边即可
            {
                break;
            }
            if(ele.first > 0.3) //最短边太长的也不用进行折叠
            {
                break;
            }
            index++;
            bool collapseResOpenMesh = mesh.is_collapse_ok(ele.second);
            bool collapseResMy = isCollapseOneEdgeOk(mesh, ele.second,noMoveVert);
            if (collapseResOpenMesh && collapseResMy)
            {
                isCanCollapse = true;
                break;
            }
            else //反向折叠
            {
                oppositHf = mesh.opposite_halfedge_handle(lengthHfVec[0].second);
                oppositFace = mesh.face_handle(oppositHf);
                if(oppositFace.is_valid())
                {
                    bool isRegionFace = mesh.status(oppositFace).selected(); //球体范围内的反向面片
                    if(isRegionFace)
                    {
                        bool collapseResOpenMesh = mesh.is_collapse_ok(oppositHf);
                        bool collapseResMy = isCollapseOneEdgeOk(mesh, oppositHf,noMoveVert);
                        if (collapseResOpenMesh && collapseResMy)
                        {
                            isCanCollapse = true;
                            isopposite = true;
                            break;
                        }
                    }
                }

            }
        }

        if (isCanCollapse)
        {

            if(!isopposite)
            {
                eleMinOut = ele;
                collapseEdgeOut = lengthHfVec[index].second;
            }
            else
            {
                eleMinOut.face = oppositFace;
                lengthVec.clear();
                for (const auto& hf : mesh.fh_range(ele.face))
                {
                    lengthVec.emplace_back(mesh.calc_edge_length(hf));
                }
                std::sort(lengthVec.begin(), lengthVec.end(), [&](double& ele0, double& ele1) {
                    return ele0 < ele1;
                });
                double factor = lengthVec[0] / lengthVec[2]; //小堆方式，越小的值越先取出处理，所以 小边/大边
                eleMinOut.edgeFactor = factor;
                collapseEdgeOut = oppositHf;
            }

            isFind = true;
            for(auto& vecEle:checkEleVec)
            {
                min_heap.emplace(vecEle.edgeFactor,vecEle.face);
            }
            return true;

        }
        else
        {
            checkEleVec.emplace_back(ele.edgeFactor,ele.face);
        }

    }
    return false;
}
bool MeshCommonArg::collapseEdgesNew(MyMesh& mesh,double criticalLen,std::set<OpenMesh::FaceHandle>& faceSet)
{
    std::set<OpenMesh::FaceHandle> regionFaceSet = faceSet;

    EdgeLenEleCmpVec eleLenComp;
   std::priority_queue<EdgeLenEle, std::vector<EdgeLenEle>, EdgeLenEleCmpVec> min_heap;

    //std::map<OpenMesh::HalfedgeHandle,double> hfLenMap;
    for(auto& face:faceSet)
    {
        for(const auto& hf:mesh.fh_range(face))
        {
            double edgeLen = mesh.calc_edge_length(hf);
           // hfLenMap[hf] = edgeLen;
            min_heap.emplace(edgeLen,hf);
            mesh.status(face).set_selected(true);
            for(const auto& hf:mesh.fh_range(face))
            {
                mesh.status(hf).set_selected(true);

            }

        }
    }
    EdgeLenEle collapseEdge;
    while(true)
    {
        bool  findRes = findCollapseEdge(mesh,criticalLen,min_heap,collapseEdge);
        if(!findRes)
        {
			break;
        }
        std::vector<OpenMesh::HalfedgeHandle> newAddHalfedgeVec;
        std::vector<OpenMesh::FaceHandle> newAddFaceVec;
        collapseOneEdge( mesh, collapseEdge.hf,regionFaceSet,newAddHalfedgeVec,newAddFaceVec);
        for(auto& hf: newAddHalfedgeVec)
        {
            double len = mesh.calc_edge_length(hf);
            min_heap.emplace(len,hf);
        }
        for(auto& face: newAddFaceVec)
        {
            regionFaceSet.insert(face);
            mesh.status(face).set_selected(true);
            for(const auto& hf:mesh.fh_range(face))
            {
                mesh.status(hf).set_selected(true);

            }
        }
    }
    for(auto& face:regionFaceSet)
    {
        if(face.is_valid())
        {
            mesh.status(face).set_selected(false);
            if(!mesh.status(face).deleted())
            {
                for(const auto& hf:mesh.fh_range(face))
                {
                    mesh.status(hf).set_selected(false);

                }
            }

        }

    }

	

   return true;
}
bool MeshCommonArg::collapseFacesByMinArea(MyMesh& mesh,double criticalArea,std::set<OpenMesh::FaceHandle>& faceSet,OpenMesh::VertexHandle noMoveVert)
{
	std::set<OpenMesh::FaceHandle> regionFaceSet = faceSet;
    FaceAreaEleCmpVec eleLenComp;
    std::priority_queue<FaceAreaEle, std::vector<FaceAreaEle>, FaceAreaEleCmpVec> min_heap;
    for(auto& face:faceSet)
    {
        double area = mesh.calc_face_area(face);
        min_heap.emplace(area,face);
        mesh.status(face).set_selected(true);
        for(const auto& hf:mesh.fh_range(face))
        {
            mesh.status(hf).set_selected(true);

        }
    }

    OpenMesh::HalfedgeHandle collapseEdge;
    FaceAreaEle collapseFace;
    while(true)
    {
        bool  findRes = findCollapseFaceByMinArea(mesh,criticalArea,min_heap,regionFaceSet,collapseFace,collapseEdge,noMoveVert);
        if(!findRes)
        {
			break;
        }
        std::vector<OpenMesh::HalfedgeHandle> newAddHalfedgeVec;
        std::vector<OpenMesh::FaceHandle> newAddFaceVec;
        collapseOneEdge( mesh, collapseEdge,regionFaceSet,newAddHalfedgeVec,newAddFaceVec);
        for(auto& face: newAddFaceVec)
        {
            double area = mesh.calc_face_area(face);
            min_heap.emplace(area,face);
            regionFaceSet.insert(face);
            mesh.status(face).set_selected(true);
            for(const auto& hf:mesh.fh_range(face))
            {
                mesh.status(hf).set_selected(true);

            }
        }
    }

    for(auto& face:regionFaceSet)
    {
        if(face.is_valid())
        {
            mesh.status(face).set_selected(false);
            if(!mesh.status(face).deleted())
            {
                for(const auto& hf:mesh.fh_range(face))
                {
                    mesh.status(hf).set_selected(false);

                }
            }

        }

    }

	return true;

}
//
bool MeshCommonArg::collapseFacesByMinArea2(MyMesh& mesh,double criticalArea,int areaFactor,double criticalEdgeFactor,double criticalEdgeLength,std::set<OpenMesh::FaceHandle>& faceSet,OpenMesh::VertexHandle noMoveVert)
{
    areaFactor = std::max(areaFactor,2);
    std::set<OpenMesh::FaceHandle> regionFaceSet = faceSet;
    FaceAreaEleCmpVec eleLenComp;
    std::priority_queue<FaceAreaEle, std::vector<FaceAreaEle>, FaceAreaEleCmpVec> min_heap;
    for(auto& face:faceSet)
    {
        double area = mesh.calc_face_area(face);
        min_heap.emplace(area,face);
        mesh.status(face).set_selected(true);
        for(const auto& hf:mesh.fh_range(face))
        {
            mesh.status(hf).set_selected(true);

        }
    }

    OpenMesh::HalfedgeHandle collapseEdge;
    FaceAreaEle collapseFace;
    while(true)
    {
        bool  findRes = findCollapseFaceByMinArea2(mesh,criticalArea,areaFactor,criticalEdgeFactor,criticalEdgeLength,min_heap,regionFaceSet,collapseFace,collapseEdge,noMoveVert);
        if(!findRes)
        {
            break;
        }
        std::vector<OpenMesh::HalfedgeHandle> newAddHalfedgeVec;
        std::vector<OpenMesh::FaceHandle> newAddFaceVec;
        collapseOneEdge( mesh, collapseEdge,regionFaceSet,newAddHalfedgeVec,newAddFaceVec);
        for(auto& face: newAddFaceVec)
        {
            double area = mesh.calc_face_area(face);
            min_heap.emplace(area,face);
            regionFaceSet.insert(face);
            mesh.status(face).set_selected(true);
            for(const auto& hf:mesh.fh_range(face))
            {
                mesh.status(hf).set_selected(true);

            }
        }
    }

    for(auto& face:regionFaceSet)
    {
        if(face.is_valid())
        {
            mesh.status(face).set_selected(false);
            if(!mesh.status(face).deleted())
            {
                for(const auto& hf:mesh.fh_range(face))
                {
                    mesh.status(hf).set_selected(false);

                }
            }

        }

    }

    return true;

}

bool MeshCommonArg::collapseFacesByEgeFactor(MyMesh& mesh,double criticalEdgeFactor,std::set<OpenMesh::FaceHandle>& faceSet,OpenMesh::VertexHandle noMoveVert)
{
    std::set<OpenMesh::FaceHandle> regionFaceSet = faceSet;
    FaceAreaEleCmpVec eleLenComp;
    std::priority_queue<FacToEdgeFactorEle, std::vector<FacToEdgeFactorEle>, EdgeFactorEleCmpVec> min_heap;
    std::vector<double> lengthHfVec;
    for(auto& face:faceSet)
    {
        lengthHfVec.clear();
        for(const auto& hf:mesh.fh_range(face))
        {
            lengthHfVec.emplace_back(mesh.calc_edge_length(hf));
        }
        std::sort(lengthHfVec.begin(),lengthHfVec.end(),[&](double& ele0,double& ele1){
                return ele0 <ele1;
        });
        double factor = lengthHfVec[0]/lengthHfVec[2]; //小堆方式，越小的值越先取出处理，所以 小边/大边
        min_heap.emplace(factor,face);
        mesh.status(face).set_selected(true);
        for(const auto& hf:mesh.fh_range(face))
        {
            mesh.status(hf).set_selected(true);

        }
    }
    /*
    std::vector<FacToEdgeFactorEle> vectemp;
    while(min_heap.size() >0)
    {
        FacToEdgeFactorEle ele = min_heap.top();
        min_heap.pop();
        std::cout<<" "<<ele.edgeFactor;
        vectemp.push_back(std::move(ele));
    }
    for(auto& ele:vectemp)
    {
        min_heap.emplace(ele.edgeFactor,ele.face);
    }
    std::cout<<" "<<std::endl<<std::endl;
        */

    OpenMesh::HalfedgeHandle collapseEdge;
    FacToEdgeFactorEle collapseFace;
    int collCnt = 0;
    while(true)
    {
        bool  findRes = findCollapseFaceByEdgeFactor(mesh,criticalEdgeFactor,min_heap,regionFaceSet,collapseFace,collapseEdge,noMoveVert);
        if(!findRes)
        {
            break;
        }
        std::vector<OpenMesh::HalfedgeHandle> newAddHalfedgeVec;
        std::vector<OpenMesh::FaceHandle> newAddFaceVec;
        collCnt++;
        collapseOneEdge( mesh, collapseEdge,regionFaceSet,newAddHalfedgeVec,newAddFaceVec);
        for(auto& face: newAddFaceVec)
        {
            lengthHfVec.clear();
            for(const auto& hf:mesh.fh_range(face))
            {
                lengthHfVec.emplace_back(mesh.calc_edge_length(hf));
            }
            std::sort(lengthHfVec.begin(),lengthHfVec.end(),[&](double& ele0,double& ele1){
                    return ele0 <ele1;
            });
            //double factor = lengthHfVec[2]/lengthHfVec[0];
            double factor = lengthHfVec[0]/lengthHfVec[2];
            min_heap.emplace(factor,face);
            regionFaceSet.insert(face);
            mesh.status(face).set_selected(true);
            for(const auto& hf:mesh.fh_range(face))
            {
                mesh.status(hf).set_selected(true);

            }
        }
    }

    for(auto& face:regionFaceSet)
    {
        if(face.is_valid())
        {
            mesh.status(face).set_selected(false);
            if(!mesh.status(face).deleted())
            {
                for(const auto& hf:mesh.fh_range(face))
                {
                    mesh.status(hf).set_selected(false);

                }
            }

        }

    }

    return true;

}
double MeshCommonArg::calFacesArea( MyMesh& mesh, std::set<OpenMesh::FaceHandle>& faces)
{
    double area = 0;
    for(auto& face:faces)
    {
        area += mesh.calc_face_area(face);
    }
    return area;
}
double MeshCommonArg::calPolygenArea( std::vector<QVector3D>& poly)
{
    int size = (int)poly.size();
    if (size < 3) return 0;

    double a = 0;
    for (int i = 0, j = size -1; i < size; ++i)
    {
        a += ((double)poly[j][0] + poly[i][0]) * ((double)poly[j][1] - poly[i][1]);
        j = i;
    }
    return std::abs(a * 0.5);
}


double MeshCommonArg::calLineLen( MyMesh& mesh, const std::vector<OpenMesh::HalfedgeHandle>& line)
{
    double len = 0;
    for(auto& edge:line)
    {
        len += mesh.calc_edge_length(edge);
    }
    return len;
}


//texture_index: 6,7 被此函数占用
bool MeshCommonArg::seperatorFaces(MyMesh& mesh,std::set<OpenMesh::FaceHandle> allHoleFaceSetInput,std::vector<std::set<OpenMesh::FaceHandle>>& seperatorResVec)
{
    //分类allHoleFaceSet
    std::set<OpenMesh::FaceHandle> allHoleFaceSet = allHoleFaceSetInput;
   std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    for(auto& facetemp:allHoleFaceSet)
    {
       faceTextrueMap[facetemp] = mesh.texture_index(facetemp);
       mesh.set_texture_index(facetemp,6);
    }
    while(allHoleFaceSet.size()>0)
    {
        auto itr = allHoleFaceSet.begin();
        OpenMesh::FaceHandle faceSeed = *itr;
        allHoleFaceSet.erase(itr);
        if(mesh.texture_index(faceSeed) == 7) //被遍历过
        {
            continue;
        }
        std::set<OpenMesh::FaceHandle> searchFaceSet;
        std::set<OpenMesh::FaceHandle> oneHoleFaceSet;
        searchFaceSet.insert(faceSeed);
        oneHoleFaceSet.insert(faceSeed);
        while(searchFaceSet.size()>0) //找出一个联通区域作为 oneHoleFaceSet
        {
            auto itr = searchFaceSet.begin();
            OpenMesh::FaceHandle faceCenterTemp = *itr;
            searchFaceSet.erase(itr);
           for(const auto& faceTemp:mesh.ff_range(faceCenterTemp))
           {
               if(mesh.texture_index(faceTemp) != 6 && mesh.texture_index(faceTemp) != 7) //不属于当前孔洞
               {
                   continue;
               }
               if(oneHoleFaceSet.find(faceTemp) != oneHoleFaceSet.end()) //被纳入了孔洞
               {
                   continue;
               }
               oneHoleFaceSet.insert(faceTemp);
               searchFaceSet.insert(faceTemp);
               mesh.set_texture_index(faceTemp,7);
           }
        }
        seperatorResVec.push_back(oneHoleFaceSet);
    }
    for(auto& facetemp:allHoleFaceSetInput)
    {
       mesh.set_texture_index(facetemp,faceTextrueMap[facetemp]);
    }
    return true;
}

//textrue 的值faceSet外为1  ，faceSet上为 2,faceSet可理解为原先编写时的孔洞面片  faceSet允许是存在分离的多个簇，不必黏连为一体。
bool MeshCommonArg::findFaceSetBoundary(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& faceSet,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec)
{
    //水平边缘线可以获取到水平面片法向量，用来判断找回的面片分类，这样会准确些？？？？？
    std::set<OpenMesh::FaceHandle> searchFaceSet = faceSet;
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineVec;
     std::set<OpenMesh::FaceHandle> boundaryFaceSet;
    while(searchFaceSet.size()>0)
    {
        auto itr = searchFaceSet.begin();
        OpenMesh::FaceHandle faceSeed = *itr;
        searchFaceSet.erase(itr);
        if(boundaryFaceSet.find(faceSeed) != boundaryFaceSet.end()) //遍历过的边缘面片不会重复遍历
        {
            continue;
        }

        OpenMesh::HalfedgeHandle boundaryStartHf;
        for(const auto& hf:mesh.fh_range(faceSeed))
        {
            OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hf);
            if(mesh.is_boundary(oppositHf))
                continue;
            OpenMesh::FaceHandle oppositeFace = mesh.face_handle(oppositHf);
            if(mesh.texture_index(oppositeFace)==1)//孔洞外，找到边缘半边
            {
                boundaryStartHf = hf;
                break;
            }
        }
        if(!boundaryStartHf.is_valid())
        {
            continue;
        }
        std::vector<OpenMesh::HalfedgeHandle> boundaryLine;
        boundaryLine.push_back(boundaryStartHf);
        OpenMesh::HalfedgeHandle boundaryCurHf = boundaryStartHf;//需要考虑模型mesh 上有面片破损的适应
        bool isFindBoundary = true;
        while(mesh.to_vertex_handle(boundaryCurHf) != mesh.from_vertex_handle(boundaryStartHf))
        {
            std::vector<OpenMesh::HalfedgeHandle> validHfVec;
            for(const auto& nextHh:mesh.voh_range(mesh.to_vertex_handle(boundaryCurHf)))
            {

                if(mesh.to_vertex_handle(nextHh)==mesh.from_vertex_handle(boundaryCurHf))
                    continue;
                OpenMesh::FaceHandle nextHfFace = mesh.face_handle(nextHh);//nextHfFace 若属于hole，则一定是valid,若不是valid则只可能落在hole外的mesh破损区域
                if(!nextHfFace.is_valid())
                    continue;
                OpenMesh::FaceHandle nextOppositeHfFace = mesh.face_handle(mesh.opposite_halfedge_handle(nextHh));

                if(mesh.texture_index(nextHfFace)==2 &&(!nextOppositeHfFace.is_valid()||mesh.texture_index(nextOppositeHfFace)==1)) //已经被挑选出来的特征线，或者不具备特征线性质的边不考虑
                {
                    validHfVec.push_back(nextHh);
                }
                else
                {
                    continue;
                }
            }

            if(validHfVec.size()==0) //这种情况按理是不会发生的，属于异常
            {
                isFindBoundary = false;
                break;
            }
            else if(validHfVec.size()==1)
            {
                boundaryCurHf = validHfVec[0];
                boundaryLine.push_back(validHfVec[0]);
            }
            else//出现多个选择时，从能前后半边之间内侧或外侧完全夹着 hole外 面片的 下一条半边做选择
            {
                bool isnormal = false;
                for(auto& nextHfTemp:validHfVec)
                {
                    std::vector<OpenMesh::HalfedgeHandle> leftHfVec;
                    OpenMesh::HalfedgeHandle hfcurTemp = mesh.next_halfedge_handle(boundaryCurHf);
                    while(hfcurTemp != nextHfTemp)
                    {
                        int cntTemp = leftHfVec.size();
                        leftHfVec.push_back(hfcurTemp);
                        hfcurTemp = mesh.next_halfedge_handle(mesh.opposite_halfedge_handle(hfcurTemp));
                    }
                    leftHfVec.push_back(nextHfTemp);
                    bool isValidNextHf = true;
                    for(auto& hfTemp:leftHfVec)
                    {
                        OpenMesh::FaceHandle faceTemp = mesh.face_handle(hfTemp);
                        if(faceTemp.is_valid() && mesh.texture_index(faceTemp)==2)//前后boundary 上的半边之间左侧扫过了孔洞hole 上的面片
                        {
                            isValidNextHf = false;
                            break;
                        }
                    }
                    if(isValidNextHf)
                    {
                        boundaryCurHf = nextHfTemp;
                        boundaryLine.push_back(nextHfTemp);
                    }
                    else
                    {
                        std::vector<OpenMesh::HalfedgeHandle> rightHfVec;
                        OpenMesh::HalfedgeHandle hfcurTemp = mesh.next_halfedge_handle(mesh.opposite_halfedge_handle(nextHfTemp));
                        while(hfcurTemp != mesh.opposite_halfedge_handle(boundaryCurHf))
                        {
                            rightHfVec.push_back(hfcurTemp);
                            hfcurTemp = mesh.next_halfedge_handle(mesh.opposite_halfedge_handle(hfcurTemp));
                        }
                        rightHfVec.push_back(hfcurTemp);
                        isValidNextHf = true;
                        for(auto& hfTemp:rightHfVec)
                        {
                            OpenMesh::FaceHandle faceTemp = mesh.face_handle(hfTemp);
                            if(faceTemp.is_valid() && mesh.texture_index(faceTemp)==2)//前后boundary 上的半边之间左侧扫过了孔洞hole 上的面片
                            {
                                isValidNextHf = false;
                                break;
                            }
                        }
                        if(isValidNextHf)
                        {
                            boundaryCurHf = nextHfTemp;
                            boundaryLine.push_back(nextHfTemp);
                        }
                    }
                    if(isValidNextHf)//从多条可选择的下一条半边中找到了有效半边
                    {
                        isnormal = true;
                        break;
                    }
                }
                if(!isnormal) //找不到有效半边，这是不正常现象
                {
                    isFindBoundary = false;
                    break;
                }
            }

        }

        if(isFindBoundary)
        {
            for(auto& hf:boundaryLine)
            {
                boundaryFaceSet.insert(mesh.face_handle(hf));
            }
            boundaryLineResVec.push_back(std::move(boundaryLine));
        }
    }
    /*
    for(auto& line:boundaryLineVec)
    {
        if(line.size() > 20) //这类值最好不能写死，模型太密的情况会出问题？？？？
            boundaryLineResVec.push_back(line);
    }
    */


    return true;

}

bool MeshCommonArg::isCloseBoundaryTooLong(MyMesh& mesh,std::vector<OpenMesh::HalfedgeHandle>& boundaryLine,float areaThreshold)
{
    Traits::Point vertAvgP(0,0,0);
    float disThreshold = std::sqrt(areaThreshold/3.1415926f)*2;
    for(auto& hf:boundaryLine)
    {
        OpenMesh::VertexHandle vertTemp = mesh.from_vertex_handle(hf);
        Traits::Point vertTempP = mesh.point(vertTemp);
        vertAvgP += vertTempP;
    }
    vertAvgP /= boundaryLine.size();
    for(auto& hf:boundaryLine)
    {
        OpenMesh::VertexHandle vertTemp = mesh.from_vertex_handle(hf);
        Traits::Point vertTempP = mesh.point(vertTemp);
        float dis = Math3DHelper::distance(vertTempP,vertAvgP);
        if(dis > disThreshold)
            return true; //长条形的
    }
    return false;
}

//得到联通面片集合的轮廓线，联通区域内可能有环洞，所以有多条轮廓,边界线的方向是沿着faceArea的面片逆时针方向
//因为不同的支撑区域不联通，没有公共边，所以这个函数中对边使用属性标识是线程安全的
bool MeshCommonArg::getFaceAreaBoundary(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& faceArea,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec,std::vector<int>& needFilterAllNoImpencyBoundarIndexV)
{
    std::vector<OpenMesh::HalfedgeHandle> hfeSet;
    std::vector<OpenMesh::HalfedgeHandle> hfeBoundarySet;
    std::vector<OpenMesh::HalfedgeHandle> hfeInsideSet;
    for(auto& face:faceArea)
    {
        for(const auto& hfeTemp:mesh.fh_range(face))//区域面片包含的所有半边
        {
            hfeSet.push_back(hfeTemp);
            mesh.status(hfeTemp).set_selected(true);
        }
    }
    for(auto& hfe:hfeSet) //找出边缘边
    {
        OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hfe);
        if(mesh.status(oppositeHf).selected() == true) //为true ，则属于 hfeSet，且之前被设置成了 true,也就是有双向半边
        {
            //mesh.status(hfe).set_selected(false);
            //mesh.status(oppositeHf).set_selected(false);
            hfeInsideSet.push_back(hfe);
            hfeInsideSet.push_back(oppositeHf);
        }
        else
        {
            hfeBoundarySet.push_back(hfe);
        }
    }
    for(auto& hfe:hfeInsideSet)//区域内部的半边设置为 false
    {
        mesh.status(hfe).set_selected(false);
    }
    std::vector<OpenMesh::HalfedgeHandle> hfeBoundarySetCopy = hfeBoundarySet;
    std::sort(hfeBoundarySetCopy.begin(),hfeBoundarySetCopy.end(),[&](OpenMesh::HalfedgeHandle& ele1,OpenMesh::HalfedgeHandle& ele2){
        return ele1.idx() < ele2.idx();
    });
    auto itr = hfeBoundarySet.begin();
    while(itr != hfeBoundarySet.end())
    {
        if(!mesh.status(*itr).selected()) //hfeBoundarySet中的边初始化为 true，搜索纳入边缘线的半边设置为 false
        {
            itr++; //itr 纳入过边缘线，所以尝试下一条半边作为种子
            continue;
        }
        std::vector<OpenMesh::HalfedgeHandle> line;
        OpenMesh::HalfedgeHandle hfSeed = *itr;
        line.push_back(hfSeed);
        mesh.status(hfSeed).set_selected(false);

         OpenMesh::HalfedgeHandle curHfe = hfSeed;
         while(true)
         {
             OpenMesh::VertexHandle toVert = mesh.to_vertex_handle(curHfe);
             bool isfindNextHf = false;
             for(const auto& hfeNeig:mesh.voh_range(toVert))
             {

                 //if(mesh.status(hfeNeig).selected() && std::find(hfeBoundarySet.begin(),hfeBoundarySet.end(),hfeNeig) != hfeBoundarySet.end()) //向前进，只会出现一条有标志的边,但要注意并发情况下存在两个支撑区域的面片刚好有来自两个区域的面片顶点尖对着尖，这时可能遍历到其他支撑区域，需要避开这个现象。
                 if(mesh.status(hfeNeig).selected()) //向前进，只会出现一条有标志的边,但要注意并发情况下存在两个支撑区域的面片刚好有来自两个区域的面片顶点尖对着尖，这时可能遍历到其他支撑区域，需要避开这个现象。
                 {
                     bool findRes = std::binary_search(hfeBoundarySetCopy.begin(), hfeBoundarySetCopy.end(), hfeNeig,[&](const OpenMesh::HalfedgeHandle& ele1,const OpenMesh::HalfedgeHandle& ele2){
                         return ele1.idx() < ele2.idx();
                     });
                     if(findRes)
                     {
                         line.push_back(hfeNeig);
                         mesh.status(hfeNeig).set_selected(false);
                         curHfe = hfeNeig;
                         isfindNextHf = true;
                         break;
                     }

                 }
             }
             if(!isfindNextHf) //找完了一圈
             {
                  break;
             }

         }
         boundaryLineResVec.push_back(std::move(line));  //boundaryLineResVec 中的边保证是 逆时针方向的。如果中空的，那么内部中空边缘为顺时针方向
         itr++;
    }
    for(auto& hfe:hfeSet) //以防万一，还是全部恢复场景
    {
        mesh.status(hfe).set_selected(false);
    }
    //对boundary 排序，将最外层的边缘线放置在 0 序号位置。
    if(boundaryLineResVec.size()>1)
    {
        double maxArea = std::numeric_limits<double>::min();
        int maxIndex = -1;
        std::map<int,float> boundaryIndex2AreaMap;
        for(int i=0; i<boundaryLineResVec.size();i++)
        {
            auto& line = boundaryLineResVec[i];
            std::vector<QVector3D> poly;
            for(auto& hf:line)
            {
                OpenMesh::VertexHandle fromV = mesh.from_vertex_handle(hf);
                Traits::Point fromVP = mesh.point(fromV);
                poly.push_back(QVector3D(fromVP[0],fromVP[1],fromVP[2]));
            }
            double areaTemp = MeshCommonArg::calPolygenArea(poly);
            if(maxArea<areaTemp)
            {
                maxArea = areaTemp;
                maxIndex = i;
            }
            boundaryIndex2AreaMap[i] = areaTemp;

        }
        auto outsideLine = boundaryLineResVec[maxIndex];
        boundaryLineResVec[maxIndex] = boundaryLineResVec[0];
        boundaryLineResVec[0] = outsideLine;
        float areaTemp = boundaryIndex2AreaMap[maxIndex];
        boundaryIndex2AreaMap[maxIndex] = boundaryIndex2AreaMap[0];
        boundaryIndex2AreaMap[0] = areaTemp;
        for(int i=1;i<boundaryLineResVec.size();i++) //boundaryLineResVec 至少有两个，0 序号是最外层的
        {
            if(boundaryIndex2AreaMap[i] < 2.f) //这种小面积的中空区域直接过滤上面的所有自支撑线
            { //调试韶钢 对比发现 2.f 和 0.5f 并没有相差几根支撑，0.5f 就多出了两根支撑的样子。
                //多少小的碎片区域才值得被过滤，存在中空区域虽然面积小，但是确实支撑线是稳定的，比如韶钢模型，表面坑坑洼洼不规则，强行过滤会造成很多中空的支撑线被过滤，导致支撑变多。
                needFilterAllNoImpencyBoundarIndexV.push_back(i);
            }
        }



    }
    return true;
}

// contour存入轮廓线的（x,y）坐标点

bool MeshCommonArg::convertHfeBoundary2Contour(MyMesh& mesh,bool isClose,const std::vector<OpenMesh::HalfedgeHandle>& hfeBoundary,std::vector<QVector3D>& contour)
{
    Traits::Point vp;
    OpenMesh::VertexHandle vert;
    std::for_each(hfeBoundary.cbegin(), hfeBoundary.cend(), [&](const OpenMesh::HalfedgeHandle &hfHandle) {
        vert = mesh.from_vertex_handle(hfHandle);
        vp = mesh.point(vert);
        contour.emplace_back(vp[0],vp[1],vp[2]);
    });
    //if(!isClose)
    {
        vert = mesh.to_vertex_handle(hfeBoundary[hfeBoundary.size()-1]);
        vp = mesh.point(vert);
        contour.emplace_back(vp[0],vp[1],vp[2]);
    }

    return true;
}
bool MeshCommonArg::convertHfeBoundary2ContourWithOffset(MyMesh& mesh,bool isClose,const std::vector<OpenMesh::HalfedgeHandle>& hfeBoundary,std::vector<QVector3D>& contour)
{
    Traits::Point vp;
    OpenMesh::VertexHandle vert;
    std::for_each(hfeBoundary.cbegin(), hfeBoundary.cend(), [&](const OpenMesh::HalfedgeHandle &hfHandle) {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(hfHandle);
        Traits::Point fn = mesh.calc_face_normal(faceTemp);
        vert = mesh.from_vertex_handle(hfHandle);
        vp = mesh.point(vert) - fn*0.1;
        contour.emplace_back(vp[0],vp[1],vp[2]);
    });
    //if(!isClose)
    {
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(hfeBoundary[hfeBoundary.size()-1]);
        Traits::Point fn = mesh.calc_face_normal(faceTemp);
        vert = mesh.to_vertex_handle(hfeBoundary[hfeBoundary.size()-1]);
        vp = mesh.point(vert)- fn*0.1;;
        contour.emplace_back(vp[0],vp[1],vp[2]);
    }

    return true;
}

//偏移轮廓线，先放大，偏移，再缩小
void MeshCommonArg::offset_contours(std::vector<std::vector<QVector3D>> &contours, double offsetDis,std::vector<std::vector<QVector2D>> &offsetContours)
{
    constexpr float kScale = 1.0e6f;
    // contours -> input_paths
    TreeSupportLib_ClipperLib::Paths input_paths;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });
    // offset
    TreeSupportLib_ClipperLib::Paths output_paths;
    TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
    clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon);
    clipperOffset.Execute(output_paths, offsetDis * kScale);//负值内缩，正值外扩
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);
    // output_paths -> contours
    //contours.clear();
    std::for_each(output_paths.cbegin(), output_paths.cend(), [&](const TreeSupportLib_ClipperLib::Path &output_path) {
        std::vector<QVector2D> polyline;
        std::for_each(output_path.cbegin(), output_path.cend(), [&](const TreeSupportLib_ClipperLib::IntPoint &point) {
            polyline.emplace_back(QVector2D(point.X / kScale, point.Y / kScale));
        });
        offsetContours.push_back(std::move(polyline));
    });
}

bool MeshCommonArg::contoursADecreaseB(TreeSupportLib_ClipperLib::Paths& input_pathsA,TreeSupportLib_ClipperLib::Paths& input_pathsB,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    TreeSupportLib_ClipperLib::Clipper clipper;
    clipper.AddPaths(input_pathsA,TreeSupportLib_ClipperLib::ptSubject,true);
    clipper.AddPaths(input_pathsB,TreeSupportLib_ClipperLib::ptClip,true);
    //TreeSupportLib_ClipperLib::Paths output_paths;
    clipper.Execute(TreeSupportLib_ClipperLib::ctDifference, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    return true;
}
bool MeshCommonArg::contoursADecreaseB(std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursB,float offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    TreeSupportLib_ClipperLib::Paths input_pathsA;
    std::for_each(contoursA.cbegin(), contoursA.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_pathsA.push_back(std::move(input_path));
    });
    /*
    TreeSupportLib_ClipperLib::Paths input_pathsB;
    std::for_each(contoursB.cbegin(), contoursB.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_pathsB.push_back(std::move(input_path));
    });
    */
    if(contoursB.size() >0)
    {
        TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
        MeshCommonArg::offset_contours(contoursB, offsetDis,input_pathsBOffset);

        TreeSupportLib_ClipperLib::Clipper clipper;
        clipper.AddPaths(input_pathsA,TreeSupportLib_ClipperLib::ptSubject,true);
        clipper.AddPaths(input_pathsBOffset,TreeSupportLib_ClipperLib::ptClip,true);
        //TreeSupportLib_ClipperLib::Paths output_paths;
        clipper.Execute(TreeSupportLib_ClipperLib::ctDifference, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    }
    else
    {
        output_paths = input_pathsA;
    }

    return true;
}
//input_pathsBOffset 膨胀的结果   ，output_paths 整体减去非悬垂区域的结果
bool MeshCommonArg::contoursADecreaseOpenB(std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursB,float offsetDis,TreeSupportLib_ClipperLib::Paths& clip_pathsBOffset,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    TreeSupportLib_ClipperLib::Paths input_pathsA;
    std::for_each(contoursA.cbegin(), contoursA.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_pathsA.push_back(std::move(input_path));
    });
    /*
    TreeSupportLib_ClipperLib::Paths input_pathsB;
    std::for_each(contoursB.cbegin(), contoursB.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_pathsB.push_back(std::move(input_path));
    });
    */
    if(contoursB.size() >0)
    {
        /*
        TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
        MeshCommonArg::offset_openContours4(contoursB, offsetDis,input_pathsBOffset);
        clip_pathsBOffset = input_pathsBOffset;
        TreeSupportLib_ClipperLib::Clipper clipper;
        TreeSupportLib_ClipperLib::Paths supportOffsetpathsOffsetTemp;
        clipper.AddPaths(input_pathsA,TreeSupportLib_ClipperLib::ptSubject,true);
        clipper.AddPaths(input_pathsBOffset,TreeSupportLib_ClipperLib::ptClip,true);
        //TreeSupportLib_ClipperLib::Paths output_paths;
        clipper.Execute(TreeSupportLib_ClipperLib::ctIntersection, supportOffsetpathsOffsetTemp,TreeSupportLib_ClipperLib::pftNonZero);
        // clipper.Execute(TreeSupportLib_ClipperLib::ctDifference, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
        //TreeSupportLib_ClipperLib::Paths supportOffsetpathsOffset;
        */
    }
    else
    {
        output_paths = input_pathsA;
    }

    return true;
}

//内外层轮廓线收缩距离太大时，有些情况下会造成偏置后得到很细小区域的封闭曲线，这需要进一步调查？？？？，比如小船模型测试发现
void MeshCommonArg::offset_contours(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    // contours -> input_paths
    TreeSupportLib_ClipperLib::Paths input_paths;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });
    // offset
    TreeSupportLib_ClipperLib::Paths paths;
    TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
    clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon);
    //clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtRound, TreeSupportLib_ClipperLib::EndType::etOpenRound);
    clipperOffset.Execute(output_paths, offsetDis * kScale);//负值内缩，正值外扩
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative

}
void MeshCommonArg::offset_openContours(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    // contours -> input_paths
    TreeSupportLib_ClipperLib::Paths input_paths;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });
    TreeSupportLib_ClipperLib::Paths offset_paths;
    for(int i=0;i<input_paths.size();i++)
    {
        TreeSupportLib_ClipperLib::Path& path = input_paths[i];
        TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
        Paths solution;
        int myStartIndex;
        int myEndIndex;
        clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenRound);
        clipperOffset.MyExecute(solution, offsetDis * kScale,myStartIndex,myEndIndex);//负值内缩，正值外扩
        TreeSupportLib_ClipperLib::SimplifyPolygons(solution, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
        if(solution.size()==0)
        {
             //clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon);
             //clipperOffset.Execute(solution, offsetDis * kScale);//负值内缩，正值外扩
        }
        if(solution.size()==0)
        {
             continue;
        }
        Path res = solution[0];

        QVector3D dirStart = contours[i][1]-contours[i][0];
        dirStart[2] =0;
        dirStart.normalize();
        QVector3D dirEnd = contours[i][contours[i].size()-1]-contours[i][contours[i].size()-2];
        dirEnd[2] =0;
        dirEnd.normalize();
        float value1 = std::numeric_limits<float>::max();
        float value2 = -std::numeric_limits<float>::max();
        int startIndex = -1;
        int endIndex = -1;
        for(int t=0;t<res.size();t++)
        {
             QVector3D p(res[t].X/kScale,res[t].Y/kScale,0);
             QVector3D dirTemp1 = p - contours[i][0];
             dirTemp1[2] =0;
             dirTemp1.normalize();
             QVector3D dirTemp2 = p - contours[i][contours[i].size()-1];
             dirTemp2[2] =0;
             dirTemp2.normalize();
             float value1Temp = Math3DHelper::dotProduct(dirTemp1,dirStart);
             float value2Temp = Math3DHelper::dotProduct(dirTemp2,dirEnd);
             if(value1Temp < value1)
             {
                  startIndex = t;
                  value1 = value1Temp;
             }
             if(value2Temp > value2)
             {
                  endIndex = t;
                  value2 = value2Temp;
             }


        }






        if(res.size() != path.size()*2)
        {
             res = res;
        }
        int midIndex = res.size()/2;
        Path halfRes ;
        int step = 4;
        if(startIndex < endIndex)
        {
             for(int k=(startIndex);k<=(endIndex);k++)
             //for(int k=(0);k<=(midIndex+1);k++)
             {
                 halfRes.push_back(res[k]);
             }
        }
        else
        {
             for(int k=(endIndex );k<=(startIndex);k++)
             //for(int k=(0);k<=(midIndex+1);k++)
             {
                 //halfRes.push_back(res[k]);
             }

             for(int k=(startIndex );k<=(res.size()-1);k++)
             //for(int k=(0);k<=(midIndex+1);k++)
             {
                 halfRes.push_back(res[k]);
             }
             for(int k=(0 );k<=(endIndex);k++)
             //for(int k=(0);k<=(midIndex+1);k++)
             {
                 halfRes.push_back(res[k]);
             }
        }


        for(int k=(endIndex);k<=(res.size()-1);k++)
        {
            // halfRes.push_back(res[k]);
        }
        for(int k=(0);k<=(startIndex);k++)
        {
           //  halfRes.push_back(res[k]);
        }


        //halfRes.push_back(res[0]);
        for(int k=res.size()-2;k>(midIndex-2);k--)
        {
            // halfRes.push_back(res[k]);
        }


        for(int j=path.size()-1;j>=0;j--)
        {
             //halfRes.push_back(path[j]);
        }
        for(int j=0;j<path.size();j++)
        {
            // halfRes.push_back(path[j]);
        }
        offset_paths.push_back(halfRes);

        //offset_paths.push_back(res);

        //offset_paths = solution;
    }

    output_paths = offset_paths;
    /*
    // offset
    //TreeSupportLib_ClipperLib::Paths output_paths;
    TreeSupportLib_ClipperLib::Clipper clipper;
    clipper.AddPaths(offset_paths, TreeSupportLib_ClipperLib::ptSubject, true);
    clipper.Execute(TreeSupportLib_ClipperLib::ctUnion, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
      */

}

void MeshCommonArg::offset_openContours2(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    // contours -> input_paths
    TreeSupportLib_ClipperLib::Paths input_paths;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });

    for(int i=0;i<input_paths.size();i++)
    {

        TreeSupportLib_ClipperLib::Path& input_path = input_paths[i];
        int input_pathSize = input_path.size();
        for(int j=input_pathSize-1;j>=0;j--)
        {
             input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(input_path[j].X+1), static_cast<TreeSupportLib_ClipperLib::cInt>(input_path[j].Y+1)));

        }
    }
    TreeSupportLib_ClipperLib::Paths offset_paths;
    for(int i=0;i<input_paths.size();i++)
    {

        TreeSupportLib_ClipperLib::Path& path = input_paths[i];
        TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
        Paths solution;
        int myStartIndex;
        int myEndIndex;
        clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtRound, TreeSupportLib_ClipperLib::EndType::etClosedPolygon);
        //clipperOffset.MyExecute(solution, offsetDis * kScale,myStartIndex,myEndIndex);//负值内缩，正值外扩
        clipperOffset.MyExecute2(solution, offsetDis * kScale,myStartIndex,myEndIndex);//负值内缩，正值外扩
        //TreeSupportLib_ClipperLib::SimplifyPolygons(solution, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
        if(solution.size()==0)
        {
            //clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon);
            //clipperOffset.Execute(solution, offsetDis * kScale);//负值内缩，正值外扩
        }
        if(solution.size()==0)
        {
             continue;
        }
        Path res = solution[0];
        QVector3D dirStart = contours[i][1]-contours[i][0];
        dirStart[2] =0;
        dirStart.normalize();
        QVector3D dirEnd = contours[i][contours[i].size()-1]-contours[i][contours[i].size()-2];
        dirEnd[2] =0;
        dirEnd.normalize();
        float value1 = std::numeric_limits<float>::max();
        float value2 = -std::numeric_limits<float>::max();
        int startIndex = -1;
        int endIndex = -1;
        for(int t=0;t<res.size();t++)
        {
             QVector3D p(res[t].X/kScale,res[t].Y/kScale,0);
             QVector3D dirTemp1 = p - contours[i][0];
             dirTemp1[2] =0;
             dirTemp1.normalize();
             QVector3D dirTemp2 = p - contours[i][contours[i].size()-1];
             dirTemp2[2] =0;
             dirTemp2.normalize();
             float value1Temp = Math3DHelper::dotProduct(dirTemp1,dirStart);
             float value2Temp = Math3DHelper::dotProduct(dirTemp2,dirEnd);
             if(value1Temp < value1)
             {
                  startIndex = t;
                  value1 = value1Temp;
             }
             if(value2Temp > value2)
             {
                  endIndex = t;
                  value2 = value2Temp;
             }


        }


        if(res.size() != path.size()*2)
        {
             res = res;
        }
        int midIndex = res.size()/2;
        Path halfRes ;
        int step = 4;
        int sizeIndex = res.size();
        if(myEndIndex == sizeIndex)
        {
             TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
             solution.clear();
             clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenRound);
             //clipperOffset.MyExecute(solution, offsetDis * kScale,myStartIndex,myEndIndex);//负值内缩，正值外扩
             //clipperOffset.MyExecute2(solution, offsetDis * kScale,myStartIndex,myEndIndex);//负值内缩，正值外扩
             clipperOffset.Execute(solution, offsetDis * kScale);//负值内缩，正值外扩
             //会影响path中的元素个数
             TreeSupportLib_ClipperLib::SimplifyPolygons(solution, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative

        }
        for(int k=(startIndex);k<=(endIndex);k++)
        //for(int k=(0);k<=(midIndex+1);k++)
        {
             halfRes.push_back(res[k]);
        }
        //halfRes.push_back(res[0]);
        for(int k=res.size()-2;k>(midIndex-2);k--)
        {
            // halfRes.push_back(res[k]);
        }


        for(int j=path.size()-1;j>=0;j--)
        {
            //halfRes.push_back(path[j]);
        }
        for(int j=0;j<path.size();j++)
        {
            // halfRes.push_back(path[j]);
        }
        offset_paths.push_back(halfRes);

        //offset_paths.push_back(res);

        //offset_paths = solution;
    }

    output_paths = offset_paths;
    /*
    // offset
    //TreeSupportLib_ClipperLib::Paths output_paths;
    TreeSupportLib_ClipperLib::Clipper clipper;
    clipper.AddPaths(offset_paths, TreeSupportLib_ClipperLib::ptSubject, true);
    clipper.Execute(TreeSupportLib_ClipperLib::ctUnion, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
      */

}

void MeshCommonArg::offset_openContours3(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    // contours -> input_paths
    TreeSupportLib_ClipperLib::Paths input_paths;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });
    TreeSupportLib_ClipperLib::Paths offset_paths;
    for(int i=0;i<input_paths.size();i++)
    {
        TreeSupportLib_ClipperLib::Path& path = input_paths[i];
        TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
        Paths solution;
        int myStartIndex;
        int myEndIndex;
        clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenRound);
        clipperOffset.MyExecute(solution, offsetDis * kScale,myStartIndex,myEndIndex);//负值内缩，正值外扩
        TreeSupportLib_ClipperLib::SimplifyPolygons(solution, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative



        if(solution.size()==0)
        {
            //clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon);
            //clipperOffset.Execute(solution, offsetDis * kScale);//负值内缩，正值外扩
        }
        if(solution.size()==0)
        {
             continue;
        }
        Path res = solution[0];

        QVector3D startP = contours[i][0];
        startP[2] = 0;
        QVector3D endP = contours[i][contours[i].size()-1];
        endP[2] = 0;
        QVector3D dirContour = endP - startP;
        dirContour.normalize();
        QVector3D offsetStartP = startP -offsetDis*dirContour;
        QVector3D offsetEndP = endP + offsetDis*dirContour;
        QVector3D upDir(0,0,1);
        QVector3D offsetDir = Math3DHelper::crossProduct(dirContour,upDir);
        offsetDir.normalize();
        offsetDir = -offsetDir; //求交集时倒向面片那侧 ，line 的左侧

        QVector3D offsetStartP2 = offsetStartP + offsetDir*2*offsetDis;
        QVector3D offsetEndP2 = offsetEndP + offsetDir*2*offsetDis;
        TreeSupportLib_ClipperLib::Path pathNew = path;
        pathNew.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(offsetEndP[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(offsetEndP[1] * kScale)));
        pathNew.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(offsetEndP2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(offsetEndP2[1] * kScale)));
        pathNew.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(offsetStartP2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(offsetStartP2[1] * kScale)));
        pathNew.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(offsetStartP[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(offsetStartP[1] * kScale)));

        TreeSupportLib_ClipperLib::Clipper clipper;
        clipper.AddPath(res, TreeSupportLib_ClipperLib::ptSubject, true);
        clipper.AddPath(pathNew, TreeSupportLib_ClipperLib::ptClip, true);

        clipper.Execute(TreeSupportLib_ClipperLib::ctIntersection, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
        TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
        if(output_paths.size()>0)
            offset_paths.push_back(output_paths[0]);
        else
        {
        }

    }

    //output_paths = offset_paths;

    // offset
    //TreeSupportLib_ClipperLib::Paths output_paths;
    TreeSupportLib_ClipperLib::Clipper clipper;
    clipper.AddPaths(offset_paths, TreeSupportLib_ClipperLib::ptSubject, true);
    clipper.Execute(TreeSupportLib_ClipperLib::ctUnion, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative


}

void MeshCommonArg::offset_openContours4(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    // contours -> input_paths
    TreeSupportLib_ClipperLib::Paths input_paths;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });
    TreeSupportLib_ClipperLib::Paths offset_paths;
    TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
    Paths solution;

   // clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenRound);
    //clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon); //etOpenRound在需要做大量循环时会发现严重效率低下。
    //clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenButt); //etOpenButt 是线条端点不扩张的方式
    clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon); //etClosedPolygon 封闭曲线的扩张
    clipperOffset.Execute(solution, offsetDis * kScale);//负值内缩，正值外扩
    TreeSupportLib_ClipperLib::SimplifyPolygons(solution, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
    output_paths = solution;
    /*
    // offset
    //TreeSupportLib_ClipperLib::Paths output_paths;
    TreeSupportLib_ClipperLib::Clipper clipper;
    clipper.AddPaths(offset_paths, TreeSupportLib_ClipperLib::ptSubject, true);
    clipper.Execute(TreeSupportLib_ClipperLib::ctUnion, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
      */

}

void MeshCommonArg::offset_openContours5(TreeSupportLib_ClipperLib::Paths input_paths, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;

    TreeSupportLib_ClipperLib::Paths offset_paths;
    TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
    Paths solution;

    // clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenRound);
    //clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon); //etOpenRound在需要做大量循环时会发现严重效率低下。
    //clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenButt); //etOpenButt 是线条端点不扩张的方式
    clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon); //etClosedPolygon 封闭曲线的扩张
    clipperOffset.Execute(solution, offsetDis * kScale);//负值内缩，正值外扩
    TreeSupportLib_ClipperLib::SimplifyPolygons(solution, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
    output_paths = solution;
    /*
    // offset
    //TreeSupportLib_ClipperLib::Paths output_paths;
    TreeSupportLib_ClipperLib::Clipper clipper;
    clipper.AddPaths(offset_paths, TreeSupportLib_ClipperLib::ptSubject, true);
    clipper.Execute(TreeSupportLib_ClipperLib::ctUnion, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
      */

}
//contours 开放非封闭的线向单侧 ，侵入模型内部的那侧进行单侧扩张。所以如果 contours 是封闭线就可能出问题
void MeshCommonArg::offset_openContours6(std::function<bool(TreeSupportLib_ClipperLib::Path&,TreeSupportLib_ClipperLib::Path&,TreeSupportLib_ClipperLib::Path&,TreeSupportLib_ClipperLib::Path&)> filterSingleExpandRegionFunc,std::vector<std::vector<QVector3D>> &contours, std::vector<bool>& validIsLeftDirVec,double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths,std::vector<TreeSupportLib_ClipperLib::IntPoint>& addValuePIntVecInOut)
{
    constexpr float kScale = 1.0e6f;
    // contours -> input_paths
    TreeSupportLib_ClipperLib::Paths input_paths;
    int cnt = 0;
    int addValue = 1;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            cnt++;
            if(cnt%2==0)
                addValue = 0;
            else
            {
                addValue = 0;
                addValuePIntVecInOut.emplace_back(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale )+addValue, static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale )+addValue);
            }
            //input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale )+addValue, static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale )+addValue,static_cast<TreeSupportLib_ClipperLib::cInt>(addValue),static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale ), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale ) ));
            //input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale )+addValue, static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale )+addValue,static_cast<TreeSupportLib_ClipperLib::cInt>(addValue) ));
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale )+addValue, static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale )+addValue));

        });
        input_paths.push_back(std::move(input_path));
    });
    TreeSupportLib_ClipperLib::Paths offset_paths;
    TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
    Paths solution;

    // clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenRound);
    //clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon); //etOpenRound在需要做大量循环时会发现严重效率低下。
    //clipperOffset.AddPaths(input_paths, TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etOpenButt); //etOpenButt 是线条端点不扩张的方式
    clipperOffset.MyAddPaths(input_paths, validIsLeftDirVec,TreeSupportLib_ClipperLib::JoinType::jtSquare, TreeSupportLib_ClipperLib::EndType::etClosedPolygon); //etClosedPolygon 封闭曲线的扩张
    int myStartIndex;
    int myEndIndex;
    clipperOffset.MyExecute3(solution, offsetDis * kScale, myStartIndex,myEndIndex,filterSingleExpandRegionFunc);

    //clipperOffset.Execute(solution, offsetDis * kScale);//负值内缩，正值外扩
    TreeSupportLib_ClipperLib::SimplifyPolygons(solution, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
    output_paths = solution;
    /*
    // offset
    //TreeSupportLib_ClipperLib::Paths output_paths;
    TreeSupportLib_ClipperLib::Clipper clipper;
    clipper.AddPaths(offset_paths, TreeSupportLib_ClipperLib::ptSubject, true);
    clipper.Execute(TreeSupportLib_ClipperLib::ctUnion, output_paths,TreeSupportLib_ClipperLib::pftNonZero);
    TreeSupportLib_ClipperLib::SimplifyPolygons(output_paths, TreeSupportLib_ClipperLib::PolyFillType::pftNonZero);// 等效(pftNonZero pftPositive pftEvenOdd )  pftNegative
      */

}


// edited by bhx
void MeshCommonArg::offset_contours_BHX(std::vector<std::vector<QVector3D>> &contours, double offsetDis,PathLists& outputs)
{
    constexpr float kScale = 1.0e6f;
    TreeSupportLib_ClipperLib::Paths input_paths;
    std::for_each(contours.cbegin(), contours.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });
    // offset
    TreeSupportLib_ClipperLib::Paths paths;
    TreeSupportLib_ClipperLib::ClipperOffset clipperOffset;
    for(auto &path:input_paths){
        paths.clear();
        clipperOffset.Clear();
        clipperOffset.AddPath(path, TreeSupportLib_ClipperLib::JoinType::jtRound, TreeSupportLib_ClipperLib::EndType::etOpenButt);
        clipperOffset.Execute(paths, offsetDis * kScale);
        outputs.push_back(paths);
    }

}

void MeshCommonArg::exchangeContourFromQvec2PolygonPoint(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<PointInPolygon::Point>>& contoursOutput )
{
    constexpr float kScale = 1e6f;
    for_each(contoursInput.begin(),contoursInput.end(),[&](const std::vector<QVector2D>& contour){
        std::vector<PointInPolygon::Point> pathTemp;
        for_each(contour.begin(),contour.end(),[&](const QVector2D& qp){
                PointInPolygon::Point pTemp(static_cast<long long>(qp[0]*kScale),static_cast<long long>(qp[1]*kScale));
                pathTemp.push_back(std::move(pTemp));
        });
        contoursOutput.push_back(std::move(pathTemp));
    });
}

bool MeshCommonArg::checkPolyonPointInLineGroup(std::vector<std::vector<std::vector<PointInPolygon::Point>>>& classifyContoursPolygonVec,PointInPolygon::Point polygonP)
{
    bool isInsideRes = false;;
    for(auto& oneGroupLines: classifyContoursPolygonVec)
    {
        if(oneGroupLines.size()==1)//有一条封闭轮廓线包含该点
        {
            bool isInsideTemp = PointInPolygon::isInside(oneGroupLines[0],polygonP);
            if(isInsideTemp)
            {
                isInsideRes = true;
                break;
            }
        }
        else
        {
            std::vector<bool> isInsideTempVec;
            for(auto& oneLine:oneGroupLines)
            {
                 bool isInsideTemp = PointInPolygon::isInside(oneLine,polygonP);
                 isInsideTempVec.push_back(isInsideTemp);
            }
            if(!isInsideTempVec[0])//在该组的最外层轮廓线外，那么不可能在该组内部
                continue;
            bool isInsideThisOneGroup = false;
            for(int i=1;i<isInsideTempVec.size();i++)
            {
                if(!isInsideTempVec[i])
                {
                    isInsideThisOneGroup = true;
                    break;
                }
            }
            if(isInsideThisOneGroup)
            {
                isInsideRes = true;
                break;
            }
        }
    }
    return isInsideRes;
}

bool MeshCommonArg::checkPolyonPointInOrOnLineGroup(std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,TreeSupportLib_ClipperLib::IntPoint polygonP)
{
    bool isInsideRes = false;;
    for(auto& oneGroupLines: classifyContoursPolygonVec)
    {
        if(oneGroupLines.size()==1)//有一条封闭轮廓线包含该点
        {
            int isInsideTempFlag = TreeSupportLib_ClipperLib::PointInPolygon(polygonP,oneGroupLines[0]);
            if(isInsideTempFlag != 0)
            {
                isInsideRes = true;
                break;
            }
        }
        else
        {
            std::vector<int> isInsideTempVec;
            for(auto& oneLine:oneGroupLines)
            {
                int isInsideTempFlag = TreeSupportLib_ClipperLib::PointInPolygon(polygonP,oneLine);
                isInsideTempVec.push_back(isInsideTempFlag);
            }
            if(isInsideTempVec[0]==0)//在该组的最外层轮廓线外，那么不可能在该组内部 ， 0 序号对应最外层，最外层内在嵌套内层，内层可以有很多多个，但内层不可能再嵌套内层
                continue;
            bool isInsideThisOneGroup = false;
            for(int i=1;i<isInsideTempVec.size();i++)
            {
                if(isInsideTempVec[i]==0) //在最外层的内部，但又在内层的外部，那就是落在整体区域的内部
                {
                    isInsideThisOneGroup = true;
                    break;
                }
            }
            if(isInsideThisOneGroup)
            {
                isInsideRes = true;
                break;
            }
        }
    }
    return isInsideRes;
}

bool MeshCommonArg::checkPolyonPointInLineGroup(std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,TreeSupportLib_ClipperLib::IntPoint polygonP)
{
    bool isInsideRes = false;;
    for(auto& oneGroupLines: classifyContoursPolygonVec)
    {
        if(oneGroupLines.size()==1)//有一条封闭轮廓线包含该点
        {
            bool isInsideTemp = TreeSupportLib_ClipperLib::PointInPolygon(polygonP,oneGroupLines[0]);
            if(isInsideTemp)
            {
                isInsideRes = true;
                break;
            }
        }
        else
        {
            std::vector<bool> isInsideTempVec;
            for(auto& oneLine:oneGroupLines)
            {
                bool isInsideTemp = TreeSupportLib_ClipperLib::PointInPolygon(polygonP,oneLine);
                isInsideTempVec.push_back(isInsideTemp);
            }
            if(!isInsideTempVec[0])//在该组的最外层轮廓线外，那么不可能在该组内部
                continue;
            bool isInsideThisOneGroup = false;
            for(int i=1;i<isInsideTempVec.size();i++)
            {
                if(!isInsideTempVec[i])
                {
                    isInsideThisOneGroup = true;
                    break;
                }
            }
            if(isInsideThisOneGroup)
            {
                isInsideRes = true;
                break;
            }
        }
    }
    return isInsideRes;
}
void MeshCommonArg::getPathsOrient(int& cntDeep,int pathindex,std::vector<std::vector<int>>& belongToVec,std::vector<bool>& orientV,bool& resOutsideOrient  )
{
    cntDeep++;
    if(belongToVec[pathindex].size()==0)//最顶上的的为逆时针
    {
        resOutsideOrient = true;
        orientV[pathindex] = true;
        return ;
    }
    else
    {
        bool resOutsideOrientTemp;
        getPathsOrient(cntDeep,belongToVec[pathindex][0], belongToVec,orientV,resOutsideOrientTemp);
        resOutsideOrient = !resOutsideOrientTemp;
        orientV[pathindex] = resOutsideOrient;
    }

}
void MeshCommonArg::classifyContours(const TreeSupportLib_ClipperLib::Paths& contoursInput,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursVec)
{
    std::vector<bool> selectFlagVec;
    selectFlagVec.resize(contoursInput.size(),false);

    std::vector<bool> contoursOrientV;
    contoursOrientV.resize(contoursInput.size(),false);
    /*
    for(auto& pathTemp:contoursInput)
    {
        bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);

        contoursOrientV.push_back(pathDir);
    }
    */
    //获取 contoursOrientV
    std::vector<std::vector<int>> belongToVec;
    std::vector<std::vector<int>> belongToVecCopy;
    belongToVec.resize(contoursInput.size());
    std::vector<std::vector<int>> hasVec;
    hasVec.resize(contoursInput.size());
    for(int i=0;i<contoursInput.size();i++)
    {
        for(int j=0;j<contoursInput.size();j++)
        {
            if(i==j)
                continue;
            int pointIndexFind = 0;
            int cntFind=0;
            for(int pointIndex=0;pointIndex<contoursInput[j].size();pointIndex++) //从J 中找一个点不在 i曲线中 ，可能J 中所有的点都在i 中，完全包含于 的关系
            {
                if(std::find(contoursInput[i].begin(),contoursInput[i].end(),contoursInput[j][pointIndex]) != contoursInput[i].end()) //有相同的点，不能用交点去做判断
                {
                    cntFind++;
                    continue;
                }
                else
                {
                    pointIndexFind = pointIndex;
                    break;
                }
            }
            bool res = false;
            if(cntFind==contoursInput[j].size()) //j 的所有点遍历发现都在 i中
            {
                if(contoursInput[j].size() < contoursInput[i].size()) //j 完全包含于 i 中
                {
                    res = true;//j 包含于 i 中
                }
                else
                {
                    res = true;
                    //j 与 i 相同，完全相同，这是个极端异常情况，会导致后续的递归死循环，需要特殊考虑是否会发生
                }
            }
            else
            {
                res =TreeSupportLib_ClipperLib::PointInPolygon(contoursInput[j][pointIndexFind],contoursInput[i]); //j被 i曲线包含
            }
            if(res)
            {
                if(std::find(belongToVec[i].begin(),belongToVec[i].end(),j) == belongToVec[i].end()) //i 被包含于 j,那么不能再  j 包含于 i，否则后续的递归会死循环
                {
                    belongToVec[j].push_back(i);//j曲线包含于 i曲线
                    hasVec[i].push_back(j); //i曲线包含 j曲线
                }

            }
        }
    }
    belongToVecCopy = belongToVec;
    //过滤 belongToVec，让一个元素只被紧挨着的上一层包含
    for(int k=0;k<belongToVec.size();k++)
    {
        if(k==81)
            k=k;
        if(belongToVec[k].size()>1) // k 被 多个曲线包含
        {
            std:: vector<int> needDelete;
            for(auto& belongToEle:belongToVec[k]) //k包含于的所有的曲线，进行遍历
            {
                for(auto& hasEle:hasVec[belongToEle])//hasVec[belongToEle] 可能是最外层的曲线，这个循环可能导致 needDelete.push_back(belongToEle);重复执行多次
                {
                    if(hasEle==k) //k 被 belongToEle 包含， belongToEle 包含了 k ，这是必然的
                    {
                        continue;
                    }
                    else if(std::find(belongToVec[k].begin(),belongToVec[k].end(),hasEle) != belongToVec[k].end())
                    {
                        // hasVec包含哪些  和 belongToVec被包含于 的交集就是中间过渡的包含曲线
                       // k 与 belongToEle 之间还存在中间的过度曲线，并不是紧挨着的包含关系，所以这种包含关系需要断开
                        needDelete.push_back(belongToEle);
                    }
                }
            }
            for(int m=0;m<needDelete.size();m++) //needDelete 可能在上述循环中加入了多个重复的元素
            {
                int deleleEle = needDelete[m];
                auto itr1 = std::find(belongToVec[k].begin(),belongToVec[k].end(),deleleEle);
                if(itr1 != belongToVec[k].end())
                {
                    belongToVec[k].erase(itr1);
                }
                auto itr2 = std::find(hasVec[deleleEle].begin(),hasVec[deleleEle].end(),k);
                if(itr2 != hasVec[deleleEle].end())
                {
                    hasVec[deleleEle].erase(itr2);
                }
            }
        }
    }

    int cntDeep = 0;
    for(int i=0;i<contoursInput.size();i++)
    {
        bool resOutsideOrient;
        getPathsOrient(cntDeep,i,belongToVec,contoursOrientV,resOutsideOrient  );
    }

    for(int i=0;i<contoursInput.size();i++)
    {
        TreeSupportLib_ClipperLib::Paths polylineGroup;
        int cnt = 0;
        //因为最多两层嵌套，所以完成过嵌套分类的可以跳过
        if(selectFlagVec[i])
            continue;
        for(int j=0;j<contoursInput.size();j++)
        {
            if(i==j)
                continue;
            if(selectFlagVec[j])
                continue;
            if(contoursOrientV[j]) // if(contoursOrientV[j])//逆时针方向的path是悬垂区域的外边缘，contoursInput中可以有多处悬垂区域的外边缘
                continue;
            //bool res =TreeSupportLib_ClipperLib::PointInPolygon(contoursInput[j][0],contoursInput[i]);
            bool res = false;
            if(std::find(belongToVecCopy[j].begin(),belongToVecCopy[j].end(),i) != belongToVecCopy[j].end())
                res = true;
            if(res)
            {
                if(cnt==0)
                {
                    selectFlagVec[i] = true;
                    polylineGroup.push_back(contoursInput[i]);
                }
                selectFlagVec[j] = true;
                polylineGroup.push_back(contoursInput[j]);
                cnt++;
            }


        }
        if(polylineGroup.size() >0)
            classifyContoursVec.push_back(std::move(polylineGroup));
        else if(polylineGroup.size()==0 && contoursOrientV[i]) //&& contoursOrientV[i]
        {
            selectFlagVec[i] = true;
            polylineGroup.push_back(contoursInput[i]);
            classifyContoursVec.push_back(std::move(polylineGroup));

        }
    }
    for(int k=0;k<selectFlagVec .size();k++)
    {
        if(!selectFlagVec[k])
        {
            TreeSupportLib_ClipperLib::Paths  polylineGroup;
            polylineGroup.push_back(contoursInput[k]);
            classifyContoursVec.push_back(std::move(polylineGroup));
        }
    }
}

//分组存在逻辑问题
//输入的 contoursInput 需要保持外边缘 逆时针，内边缘顺时针规则，否则会出错
//但实际中因为 clip库中有时会内部自动调用 orient函数进行path的方向修正，导致paths的方向错乱不可控，不方便确定传入 classifyContours的paths何时应该进行逆转方向，所以需要该函数分组时与 方向无关
void MeshCommonArg::classifyContoursNeedPathsDir(const TreeSupportLib_ClipperLib::Paths& contoursInput,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursVec)
{
    std::vector<bool> selectFlagVec;
    selectFlagVec.resize(contoursInput.size(),false);

    std::vector<bool> contoursOrientV;
    for(auto& pathTemp:contoursInput)
    {
        bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);

        contoursOrientV.push_back(pathDir);
    }
    for(int i=0;i<contoursInput.size();i++)
    {
        TreeSupportLib_ClipperLib::Paths polylineGroup;
        int cnt = 0;
        //因为最多两层嵌套，所以完成过嵌套分类的可以跳过
        if(selectFlagVec[i])
            continue;
        for(int j=0;j<contoursInput.size();j++)
        {
            if(i==j)
                continue;
            if(selectFlagVec[j])
                continue;
            if(contoursOrientV[j]) // if(contoursOrientV[j])//逆时针方向的path是悬垂区域的外边缘，contoursInput中可以有多处悬垂区域的外边缘
                continue;
            bool res =TreeSupportLib_ClipperLib::PointInPolygon(contoursInput[j][0],contoursInput[i]);
            if(res)
            {
                if(cnt==0)
                {
                    selectFlagVec[i] = true;
                    polylineGroup.push_back(contoursInput[i]);
                }
                selectFlagVec[j] = true;
                polylineGroup.push_back(contoursInput[j]);
                cnt++;
            }


        }
        if(polylineGroup.size() >0)
            classifyContoursVec.push_back(std::move(polylineGroup));
        else if(polylineGroup.size()==0 && contoursOrientV[i]) //&& contoursOrientV[i]
        {
            selectFlagVec[i] = true;
            polylineGroup.push_back(contoursInput[i]);
            classifyContoursVec.push_back(std::move(polylineGroup));

        }
    }
    for(int k=0;k<selectFlagVec .size();k++)
    {
        if(!selectFlagVec[k])
        {
             TreeSupportLib_ClipperLib::Paths  polylineGroup;
            polylineGroup.push_back(contoursInput[k]);
            classifyContoursVec.push_back(std::move(polylineGroup));
        }
    }
}
//轮廓线嵌套关系最多两层，外层，内层，但是可能有多组轮廓线，一条外层轮廓线可以内含多条内部轮廓线，但内部轮廓线不存在嵌套关系。
void MeshCommonArg::classifyContours(std::vector<std::vector<PointInPolygon::Point>>& contoursInput,std::vector<std::vector<std::vector<PointInPolygon::Point>>>& classifyContoursVec)
{

    std::vector<bool> selectFlagVec;
    selectFlagVec.resize(contoursInput.size(),false);
    for(int i=0;i<contoursInput.size();i++)
    {
        std::vector<std::vector<PointInPolygon::Point>> polylineGroup;
        int cnt = 0;
        //因为最多两层嵌套，所以完成过嵌套分类的可以跳过
        if(selectFlagVec[i])
            continue;
        for(int j=0;j<contoursInput.size();j++)
        {
            if(i==j)
                continue;
            if(selectFlagVec[j])
                continue;
            bool res =PointInPolygon::isInside(contoursInput[i],contoursInput[j][0]);
            if(res)
            {
                if(cnt==0)
                {
                    selectFlagVec[i] = true;
                    polylineGroup.push_back(contoursInput[i]);
                }
                selectFlagVec[j] = true;
                polylineGroup.push_back(contoursInput[j]);
                cnt++;
            }

        }
        if(polylineGroup.size() >0)
            classifyContoursVec.push_back(std::move(polylineGroup));
    }
    for(int k=0;k<selectFlagVec .size();k++)
    {
        if(!selectFlagVec[k])
        {
            std::vector<std::vector<PointInPolygon::Point>> polylineGroup;
            polylineGroup.push_back(contoursInput[k]);
            classifyContoursVec.push_back(std::move(polylineGroup));
        }
    }
}
//圆柱相关的面片会有些在最低线的下方, 将面片高于 最低线的面片过滤掉，函数自测不正常，有必要可以再自测
bool MeshCommonArg::getCylinderRegionFacesByHalfedgFilterHightFace(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderSet)
{
    std::set<OpenMesh::FaceHandle> faceSeedSet;
    std::set<OpenMesh::FaceHandle> faceFilterSet;
    std::set<OpenMesh::FaceHandle> faceVisitSet;
    OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(halfEdeHandle);
    OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(halfEdeHandle);
    Traits::Point fromP = mesh.point(vFrom);
    Traits::Point toP = mesh.point(vTo);
    Traits::Point verticalN(0,0,-1);
    Traits::Point normalTemp;
    for(const auto& faceTemp:mesh.vf_range(vFrom))
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
        {
            //mesh.status(faceTemp).set_selected(true);
            //faceVisitSet.insert(faceTemp);
            //continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    for(const auto& faceTemp:mesh.vf_range(vTo)) //最低线两侧的面片肯定比最低线高，所以可以添加加强点，两侧面片向四周生长得到的面片则只要有一个顶点在最低线的下方
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
        {
           // mesh.status(faceTemp).set_selected(true);
            //faceVisitSet.insert(faceTemp);
            //continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    Traits::Point vertP;
    Traits::Point pCross;
    while(faceSeedSet.size() > 0)
    {
        auto seedItr = faceSeedSet.begin();
        OpenMesh::FaceHandle seedFace = *seedItr;
        faceSeedSet.erase(seedItr);
        for(const auto& faceTemp:mesh.ff_range(seedFace))
        {
            if(mesh.status(faceTemp).selected())
                continue;
            normalTemp = mesh.calc_face_normal(faceTemp);
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
            {
                //continue;
            }
            Traits::Point lineDir = toP - fromP;
            lineDir = lineDir.normalized();
            Traits::Point veritcalFaceN = Math3DHelper::crossProduct(lineDir,verticalN);
            veritcalFaceN = veritcalFaceN.normalized();
            for(const auto& vert:mesh.fv_range(faceTemp))
            {
                vertP = mesh.point(vert);
                Math3DHelper::getVerticalPoint(fromP,toP, vertP, pCross);
                if(Math3DHelper::distance(vertP,pCross) < cylinderR)
                {
                    if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //垂点落在(fromP,toP）内，半径又下于cylinderR，所以 落在圆柱内
                    {

                        Traits::Point verticalToLineDir = pCross - vertP;
                        verticalToLineDir = verticalToLineDir.normalized();
                        Traits::Point crossDir = Math3DHelper::crossProduct(verticalToLineDir,veritcalFaceN);
                        crossDir = crossDir.normalized();

                        float dotValueTemp = Math3DHelper::dotProduct(crossDir,lineDir);
                        float dotValueFlag = Math3DHelper::dotProduct(verticalToLineDir,crossDir);
                        if((dotValueFlag>0&&dotValueTemp < 0) || (dotValueFlag<0&&dotValueTemp > 0) ) //有一个顶点落在line 的下方 ,这个面片舍弃
                        {
                            faceFilterSet.insert(faceTemp);
                        }
                        faceSeedSet.insert(faceTemp);
                        faceInCylinderSet.insert(faceTemp);
                        break;
                    }
                }

            }
        }
    }
    for(auto& faceFilter:faceFilterSet)
    {
        faceInCylinderSet.erase(faceFilter);
    }
    for(auto& faceTemp:faceVisitSet)
    {
        mesh.status(faceTemp).set_selected(false);

    }
    return true;
}

bool MeshCommonArg::getSupportAreaCylinderRegionFacesByHalfedg(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& supportAreaFaceSet,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderSet)
{
    std::set<OpenMesh::FaceHandle> faceSeedSet;
    std::set<OpenMesh::FaceHandle> faceFilterSet;
    std::set<OpenMesh::FaceHandle> faceVisitSet;
    OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(halfEdeHandle);
    OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(halfEdeHandle);
    Traits::Point fromP = mesh.point(vFrom);
    Traits::Point toP = mesh.point(vTo);
    Traits::Point verticalN(0,0,-1);
    Traits::Point normalTemp;
    /*
    for(const auto& faceTemp:mesh.vf_range(vFrom)) //顶点紧挨着的面片并不是都在圆柱体内，用半边去生长得到圆柱体内的面片更合理
    {
        if(mesh.status(faceTemp).selected())
            continue;
        if(supportAreaFaceSet.find(faceTemp) == supportAreaFaceSet.end())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
        {
            //mesh.status(faceTemp).set_selected(true);
            //faceVisitSet.insert(faceTemp);
            //continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    for(const auto& faceTemp:mesh.vf_range(vTo)) //最低线两侧的面片肯定比最低线高，所以可以添加加强点，两侧面片向四周生长得到的面片则只要有一个顶点在最低线的下方
    {
        if(mesh.status(faceTemp).selected())
            continue;
        if(supportAreaFaceSet.find(faceTemp) == supportAreaFaceSet.end())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
        {
            // mesh.status(faceTemp).set_selected(true);
            //faceVisitSet.insert(faceTemp);
            //continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    */
    {
        OpenMesh::FaceHandle faceRangeSeed = mesh.face_handle(halfEdeHandle); //边缘线在支撑区域同侧的面片作为种子面片
        faceSeedSet.insert(faceRangeSeed);
        faceInCylinderSet.insert(faceRangeSeed);
        mesh.status(faceRangeSeed).set_selected(true);
        faceVisitSet.insert(faceRangeSeed);
    }
    Traits::Point vertP;
    Traits::Point pCross;
    while(faceSeedSet.size() > 0)
    {
        auto seedItr = faceSeedSet.begin();
        OpenMesh::FaceHandle seedFace = *seedItr;
        faceSeedSet.erase(seedItr);
        for(const auto& faceTemp:mesh.ff_range(seedFace))
        {
            if(mesh.status(faceTemp).selected())
                continue;
            if(supportAreaFaceSet.find(faceTemp) == supportAreaFaceSet.end())
                continue;
            normalTemp = mesh.calc_face_normal(faceTemp);
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
            {
                //continue;
            }
            Traits::Point lineDir = toP - fromP;
            lineDir = lineDir.normalized();
            Traits::Point veritcalFaceN = Math3DHelper::crossProduct(lineDir,verticalN);
            veritcalFaceN = veritcalFaceN.normalized();
            for(const auto& vert:mesh.fv_range(faceTemp))
            {
                vertP = mesh.point(vert);
                Math3DHelper::getVerticalPoint(fromP,toP, vertP, pCross);
                if(Math3DHelper::distance(vertP,pCross) < cylinderR)
                {
                    if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //垂点落在(fromP,toP）内，半径又小于cylinderR，所以 落在圆柱内
                    {

                        Traits::Point verticalToLineDir = pCross - vertP;
                        verticalToLineDir = verticalToLineDir.normalized();
                        Traits::Point crossDir = Math3DHelper::crossProduct(verticalToLineDir,veritcalFaceN);
                        crossDir = crossDir.normalized();

                        float dotValueTemp = Math3DHelper::dotProduct(crossDir,lineDir);
                        float dotValueFlag = Math3DHelper::dotProduct(verticalToLineDir,crossDir);
                        if((dotValueFlag>0&&dotValueTemp < 0) || (dotValueFlag<0&&dotValueTemp > 0) ) //有一个顶点落在line 的下方 ,这个面片舍弃
                        {
                            faceFilterSet.insert(faceTemp);
                        }
                        faceSeedSet.insert(faceTemp);
                        faceInCylinderSet.insert(faceTemp);
                        break;
                    }
                }

            }
        }
    }
    for(auto& faceFilter:faceFilterSet)
    {
        faceInCylinderSet.erase(faceFilter);
    }
    for(auto& faceTemp:faceVisitSet)
    {
        mesh.status(faceTemp).set_selected(false);

    }
    return true;
}


//目标优化成：边两侧的面片不能出现反向下降
//最低线周围面片的寻找过程使用了属性标识，原理上线程不安全，但因为最低线组与组之间通常会间距比较远，且即便挨着很近出现了抢占标识问题，最多也就是最低线周边丢失了几个可以加强的面片，影响不大，不因为这点小问题影响运行效率。
bool MeshCommonArg::getCylinderRegionFacesByHalfedg(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderSet,    std::set<OpenMesh::FaceHandle>& faceInCylinderSetNoFilter)
{
    //std::set<OpenMesh::FaceHandle> faceInCylinderSetNoFilter;
    std::set<OpenMesh::FaceHandle> faceSeedSet;
    std::set<OpenMesh::FaceHandle> faceFilterSet;
    std::set<OpenMesh::FaceHandle> faceVisitSet;
    OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(halfEdeHandle);
    OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(halfEdeHandle);
    Traits::Point fromP = mesh.point(vFrom);
    Traits::Point toP = mesh.point(vTo);
    Traits::Point lineDir = toP - fromP;
    lineDir = lineDir.normalize();
    Traits::Point verticalN(0,0,-1);
    Traits::Point normalTemp;

    OpenMesh::FaceHandle hfeFace = mesh.face_handle(halfEdeHandle);
    OpenMesh::FaceHandle hfeOppositeFace = mesh.face_handle(mesh.opposite_halfedge_handle(halfEdeHandle) );
    Traits::Point hfeFaceN = mesh.calc_face_normal(hfeFace);
    Traits::Point hfeOppositeFaceN = mesh.calc_face_normal(hfeOppositeFace);
    Traits::Point middleFaceN =  Math3DHelper::crossProduct(lineDir,verticalN);
    middleFaceN = middleFaceN.normalized();

    auto isFilterFace = [&](OpenMesh::FaceHandle faceIn)->bool{
        Traits::Point centerP = mesh.calc_face_centroid(faceIn); //重心点
        Traits::Point faceInN = mesh.calc_face_normal(faceIn);
        Traits::Point pCross;
        Math3DHelper::getVerticalPoint(fromP,toP, centerP, pCross); // centerP 到（fromp,toP）线的垂点pCross
        Traits::Point pVerticalToLine = pCross - centerP;
        pVerticalToLine = pVerticalToLine.normalized();
        float flagValue = Math3DHelper::dotProduct(pVerticalToLine,middleFaceN);//middleFaceN 竖直面的法向

        Traits::Point dirFlag =  Math3DHelper::crossProduct(faceInN,verticalN);




        if(std::abs(flagValue)<1e-6) //几乎水平的面片,这种面片直接认为可以在其上添加加强点，保留不过滤
            return false;
        else if(flagValue < 0 ) //在 middleFace 的 法向方向的一侧，这一侧与 hfeOppositeFace 做参照
        {
            if(hfeOppositeFaceN[2] >0) //这一侧的参照face是朝上的，不能种子扩张生长，它周围的面片无效，不用于支撑
                return true;
            //float sameDirfaceFalg = Math3DHelper::dotProduct(faceInN,hfeOppositeFaceN);
           // if(sameDirfaceFalg <0) //这种夹角有待更严格的要求，夹角90 要求比较低 ,这角度不合理，只要faceInN 弯向了 hfeOppositeFaceN 就该被过滤
             //   return true;
            float decreaseFaceFalg = Math3DHelper::dotProduct(dirFlag,lineDir);
            if(decreaseFaceFalg >0) //faceIn 弯向了 hfeOppositeFace，所以faceIn 上不需要添加加强点
                return true;

        }
        else//在 middleFace 的 法向方向的 反侧
        {
            if(hfeFaceN[2] >0) //这一侧的参照face是朝上的，不能种子扩张生长，它周围的面片无效，不用于支撑
                return true;
           // float sameDirfaceFalg = Math3DHelper::dotProduct(faceInN,hfeFaceN);
            //if(sameDirfaceFalg <0)
             //   return true;
            float decreaseFaceFalg = Math3DHelper::dotProduct(dirFlag,lineDir);
            if(decreaseFaceFalg <0)
                return true;

        }
        return false;

    };
    for(const auto& faceTemp:mesh.vf_range(vFrom))
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0 || isFilterFace(faceTemp)) //面片朝上则不作为种子
        {
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    for(const auto& faceTemp:mesh.vf_range(vTo)) //最低线两侧的面片肯定比最低线高，所以可以添加加强点，两侧面片向四周生长得到的面片则只要有一个顶点在最低线的下方
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0 || isFilterFace(faceTemp)) //法向朝上的面片不要作为种子去扩张
        {
             mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    Traits::Point vertP;
    Traits::Point pCross;
    std::set<OpenMesh::FaceHandle> faceSeedSetAroundNOFilter = faceSeedSet ;
    faceInCylinderSetNoFilter = faceSeedSet;  //初始包含的面片

    while(faceSeedSet.size() > 0)
    {
        auto seedItr = faceSeedSet.begin();
        OpenMesh::FaceHandle seedFace = *seedItr;
        faceSeedSet.erase(seedItr);
        for(const auto& faceTemp:mesh.ff_range(seedFace))
        {
            if(mesh.status(faceTemp).selected())
                continue;
            normalTemp = mesh.calc_face_normal(faceTemp);
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0) //朝上方的面片
            {
                continue;
            }
            if(isFilterFace(faceTemp))
            {
                continue;
            }
            OpenMesh::HalfedgeHandle upFaceHf;
            for(auto hfTemp:mesh.fh_range(seedFace))
            {
                OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hfTemp);
                OpenMesh::FaceHandle oppositeFace = mesh.face_handle(oppositeHf);
                if(oppositeFace == faceTemp )
                {
                    upFaceHf = hfTemp;
                    break;
                }
            }
            //if(!isDowmSupportFace(mesh,seedFace, upFaceHf)) //满足下方面片支撑上方面片的关系进行生长，实际调试效果这段代码并没有简化最低线的加强点
            {
                //continue;
            }
            Traits::Point lineDir = toP - fromP;
            lineDir = lineDir.normalized();
            Traits::Point veritcalFaceN = Math3DHelper::crossProduct(lineDir,verticalN);
            veritcalFaceN = veritcalFaceN.normalized();

            for(const auto& vert:mesh.fv_range(faceTemp))
            {
                vertP = mesh.point(vert);
                Math3DHelper::getVerticalPoint(fromP,toP, vertP, pCross);
                if(Math3DHelper::distance(vertP,pCross) < cylinderR)
                {
                    if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0 ) //垂点落在(fromP,toP）内，半径又下于cylinderR，所以 落在圆柱内
                    {
                        faceSeedSet.insert(faceTemp);
                        faceInCylinderSet.insert(faceTemp);
                        break;
                    }
                }

            }
        }
    }

    for(auto& faceTemp:faceVisitSet)
    {
        mesh.status(faceTemp).set_selected(false);
    }
    faceVisitSet.clear();
    while(faceSeedSetAroundNOFilter.size() > 0) //不带约束条件的生长找到的周围领域面片
    {
        auto seedItr = faceSeedSetAroundNOFilter.begin();
        OpenMesh::FaceHandle seedFace = *seedItr;
        faceSeedSetAroundNOFilter.erase(seedItr);
        for(const auto& faceTemp:mesh.ff_range(seedFace))
        {
            if(mesh.status(faceTemp).selected())
                continue;
            normalTemp = mesh.calc_face_normal(faceTemp);
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0) //朝上方的面片
            {
                continue;
            }


            Traits::Point lineDir = toP - fromP;
            lineDir = lineDir.normalized();
            Traits::Point veritcalFaceN = Math3DHelper::crossProduct(lineDir,verticalN);
            veritcalFaceN = veritcalFaceN.normalized();

            for(const auto& vert:mesh.fv_range(faceTemp))
            {
                vertP = mesh.point(vert);
                Math3DHelper::getVerticalPoint(fromP,toP, vertP, pCross);
                if(Math3DHelper::distance(vertP,pCross) < cylinderR)
                {
                    if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0 ) //垂点落在(fromP,toP）内，半径又下于cylinderR，所以 落在圆柱内
                    {
                        faceSeedSetAroundNOFilter.insert(faceTemp);
                        faceInCylinderSetNoFilter.insert(faceTemp);
                        break;
                    }
                }

            }
        }
    }

    for(auto& faceFilter:faceFilterSet)
    {
        faceInCylinderSet.erase(faceFilter);
    }
    for(auto& faceTemp:faceVisitSet)
    {
        mesh.status(faceTemp).set_selected(false);

    }
    return true;
}


bool MeshCommonArg::getCylinderRegionFacesByHalfedgOld(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderSet)
{
    std::set<OpenMesh::FaceHandle> faceSeedSet;
    std::set<OpenMesh::FaceHandle> faceFilterSet;
    std::set<OpenMesh::FaceHandle> faceVisitSet;
    OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(halfEdeHandle);
    OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(halfEdeHandle);
    Traits::Point fromP = mesh.point(vFrom);
    Traits::Point toP = mesh.point(vTo);
    Traits::Point verticalN(0,0,-1);
    Traits::Point normalTemp;
    for(const auto& faceTemp:mesh.vf_range(vFrom))
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
        {
            //mesh.status(faceTemp).set_selected(true);
            //faceVisitSet.insert(faceTemp);
            //continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    for(const auto& faceTemp:mesh.vf_range(vTo)) //最低线两侧的面片肯定比最低线高，所以可以添加加强点，两侧面片向四周生长得到的面片则只要有一个顶点在最低线的下方
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
        {
            // mesh.status(faceTemp).set_selected(true);
            //faceVisitSet.insert(faceTemp);
            //continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    Traits::Point vertP;
    Traits::Point pCross;
    while(faceSeedSet.size() > 0)
    {
        auto seedItr = faceSeedSet.begin();
        OpenMesh::FaceHandle seedFace = *seedItr;
        faceSeedSet.erase(seedItr);
        for(const auto& faceTemp:mesh.ff_range(seedFace))
        {
            if(mesh.status(faceTemp).selected())
                continue;
            normalTemp = mesh.calc_face_normal(faceTemp);
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            //if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0)
            {
                //continue;
            }
            Traits::Point lineDir = toP - fromP;
            lineDir = lineDir.normalized();
            Traits::Point veritcalFaceN = Math3DHelper::crossProduct(lineDir,verticalN);
            veritcalFaceN = veritcalFaceN.normalized();
            for(const auto& vert:mesh.fv_range(faceTemp))
            {
                vertP = mesh.point(vert);
                Math3DHelper::getVerticalPoint(fromP,toP, vertP, pCross);
                if(Math3DHelper::distance(vertP,pCross) < cylinderR)
                {
                    if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //垂点落在(fromP,toP）内，半径又下于cylinderR，所以 落在圆柱内
                    {

                        Traits::Point verticalToLineDir = pCross - vertP;
                        verticalToLineDir = verticalToLineDir.normalized();
                        Traits::Point crossDir = Math3DHelper::crossProduct(verticalToLineDir,veritcalFaceN);
                        crossDir = crossDir.normalized();

                        float dotValueTemp = Math3DHelper::dotProduct(crossDir,lineDir);
                        float dotValueFlag = Math3DHelper::dotProduct(verticalToLineDir,crossDir);
                        if((dotValueFlag>0&&dotValueTemp < 0) || (dotValueFlag<0&&dotValueTemp > 0) ) //有一个顶点落在line 的下方 ,这个面片舍弃
                        {
                            faceFilterSet.insert(faceTemp);
                        }
                        faceSeedSet.insert(faceTemp);
                        faceInCylinderSet.insert(faceTemp);
                        break;
                    }
                }

            }
        }
    }
    for(auto& faceFilter:faceFilterSet)
    {
        faceInCylinderSet.erase(faceFilter);
    }
    for(auto& faceTemp:faceVisitSet)
    {
        mesh.status(faceTemp).set_selected(false);

    }
    return true;
}

bool MeshCommonArg::getCylinderRegionFacesByHalfedgFilterUpFace(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderVec)
{
    std::set<OpenMesh::FaceHandle> faceSeedSet;
    std::set<OpenMesh::FaceHandle> faceVisitSet;
    OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(halfEdeHandle);
    OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(halfEdeHandle);
    Traits::Point fromP = mesh.point(vFrom);
    Traits::Point toP = mesh.point(vTo);
    Traits::Point hfDir = toP - fromP;
    hfDir.normalize();
    Traits::Point verticalN(0,0,-1);
    Traits::Point normalTemp;
    for(const auto& faceTemp:mesh.vf_range(vFrom))
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0 || std::abs(Math3DHelper::dotProduct(normalTemp,hfDir)) > std::cos(Math3DHelper::angleToRadian(70)))
        {
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderVec.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    for(const auto& faceTemp:mesh.vf_range(vTo))
    {
        if(mesh.status(faceTemp).selected())
            continue;
        normalTemp = mesh.calc_face_normal(faceTemp);
        if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0 || std::abs(Math3DHelper::dotProduct(normalTemp,hfDir)) > std::cos(Math3DHelper::angleToRadian(70)))
        {
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            continue;
        }
        faceSeedSet.insert(faceTemp);
        faceInCylinderVec.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true);
        faceVisitSet.insert(faceTemp);
    }
    Traits::Point vertP;
    Traits::Point pCross;
    while(faceSeedSet.size() > 0)
    {
        auto seedItr = faceSeedSet.begin();
        OpenMesh::FaceHandle seedFace = *seedItr;
        faceSeedSet.erase(seedItr);
        for(const auto& faceTemp:mesh.ff_range(seedFace))
        {
            if(mesh.status(faceTemp).selected())
                continue;
            normalTemp = mesh.calc_face_normal(faceTemp);
            mesh.status(faceTemp).set_selected(true);
            faceVisitSet.insert(faceTemp);
            if(Math3DHelper::dotProduct(normalTemp,verticalN ) < 0 || std::abs(Math3DHelper::dotProduct(normalTemp,hfDir)) > std::cos(Math3DHelper::angleToRadian(70)))
            {
                continue;
            }
            for(const auto& vert:mesh.fv_range(faceTemp))
            {
                vertP = mesh.point(vert);
                Math3DHelper::getVerticalPoint(fromP,toP, vertP, pCross);
                if(Math3DHelper::distance(vertP,pCross) < cylinderR)
                {
                    if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                    {
                        faceSeedSet.insert(faceTemp);
                        faceInCylinderVec.insert(faceTemp);
                        break;
                    }
                }

            }
        }
    }
    for(auto& faceTemp:faceVisitSet)
    {
        mesh.status(faceTemp).set_selected(false);

    }
    return true;
}

bool MeshCommonArg::isDowmFaceSupportUpFace(MyMesh& mesh,OpenMesh::FaceHandle downFace,OpenMesh::FaceHandle upFace)
{
    OpenMesh::HalfedgeHandle upFaceHf;
    bool isFindValidHf  = false;
    for(const auto hfTemp:mesh.fh_range(upFace))
    {
        OpenMesh::FaceHandle faceOpposite = mesh.face_handle(mesh.opposite_halfedge_handle(hfTemp));
        if(downFace == faceOpposite)
        {
            upFaceHf = hfTemp;
            isFindValidHf = true;
        }
    }
    if(isFindValidHf)
    {
        return isDowmSupportFace(mesh,upFace,upFaceHf);
    }
    return false;
}
//自支撐沿着模型表面去判断是否能自支撑，会涉及到误差。
bool MeshCommonArg::isDowmSupportFace(MyMesh& mesh,OpenMesh::FaceHandle upFace,OpenMesh::HalfedgeHandle upFaceHf)
{
    OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(upFaceHf);
    OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
    if(!opppositeFace.is_valid())
        return false;
    OpenMesh::HalfedgeHandle nextHf = mesh.next_halfedge_handle(upFaceHf);
    OpenMesh::VertexHandle thirdVert= mesh.to_vertex_handle(nextHf);
    OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(upFaceHf);
    OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(upFaceHf);

    Traits::Point firstVertP = mesh.point(firstVert);
    Traits::Point secondVertP = mesh.point(secondVert);
    Traits::Point thirdVertP = mesh.point(thirdVert);
    OpenMesh::FaceHandle supportFace = mesh.face_handle(upFaceHf);//悬垂区域的面片
    Traits::Point faceNormal = mesh.calc_face_normal(supportFace);

    OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
    OpenMesh::VertexHandle oppositeThirdVert = mesh.to_vertex_handle(oppositeNextHf);

    Traits::Point hfDir = secondVertP - firstVertP;
    Traits::Point hfH = Math3DHelper::crossProduct(faceNormal,hfDir);
    hfH.normalize();

    Traits::Point oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
    Traits::Point oppositeHfDir = -hfDir;
    Traits::Point oppositeHfH = Math3DHelper::crossProduct(oppositeFaceNormal,oppositeHfDir);
    oppositeHfH.normalize();
    Traits::Point vericalDowm(0,0,-1);

    float upDownFlag = Math3DHelper::dotProduct(hfH,vericalDowm);//upDownFlag<0 悬垂面片在上方
    float upDownFlagError = std::cos(Math3DHelper::angleToRadian(88)); //88 度就认为是水平
    float oppositeUpDownFlag = Math3DHelper::dotProduct(oppositeHfH,vericalDowm); //oppositeUpDownFlag>0 支撑面片在下方
    float oppositeUpDownFlagError = std::cos(Math3DHelper::angleToRadian(92)); // 92度的误差
    //if(oppositeUpDownFlag>oppositeUpDownFlagError && upDownFlag< upDownFlagError) // if(oppositeUpDownFlag>0 && upDownFlag< 0)
    if(oppositeUpDownFlag>0 && upDownFlag< 0)
    {
        Traits::Point oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
        float dotValue = Math3DHelper::dotProduct(faceNormal,oppositeFaceNormal);
        float valueTemp = std::cos(Math3DHelper::angleToRadian(80));
        float dotValueError = std::cos(Math3DHelper::angleToRadian(92));
        //if(dotValue > dotValueError) //if(dotValue > 0)
        if(dotValue > 0)
        {
            return true;
        }
    }
    return false;
}

//只要存在某个点落在球体内的面片都会找出来，且这些面片是联通的
//最低点的球体范围内的面片，寻找到的面片可能比最低点更低，因为加强半径设置得比较大，后续加支撑点时需要过滤掉比最低点更低的加强点
bool MeshCommonArg::getBallRegionFacesByVertHandleOld(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec)
{
    if (!centerVertHandle.is_valid())
        return false;
    Traits::Point centerVertP = mesh.point(centerVertHandle);
    std::set<OpenMesh::FaceHandle> growFaceInBallSet;
    std::set<OpenMesh::FaceHandle> visiteFaceInBallSet;
    std::set<OpenMesh::VertexHandle> inBallVertSet;
    std::set<OpenMesh::VertexHandle> outBallVertSet;
    Traits::Point  vertticalN(0,0,-1);
    //faceJudgeIn 的法向是朝下的
    auto isFilterFace = [&](OpenMesh::FaceHandle faceEnhanceIn,OpenMesh::FaceHandle faceJudgeIn)->bool{
        Traits::Point faceEnhanceN = mesh.calc_face_normal(faceEnhanceIn);
        Traits::Point faceJudgeN = mesh.calc_face_normal(faceJudgeIn);
        float angleCos = Math3DHelper::dotProduct(faceEnhanceN,faceJudgeN);
        Traits::Point crossDir = Math3DHelper::crossProduct(faceEnhanceN,faceJudgeN);
        float crossDirDotVertical = Math3DHelper::dotProduct(crossDir,vertticalN);
        /* //这种约束条件不如用 下述的 std::abs(crossDirDotVertical)进行约束更合理，而且这个约束会导致 bitshop5模型的盾牌位置没有了最低点的加强点
        if(angleCos > std::cos(Math3DHelper::angleToRadian(80))) //种子面片 faceEnhanceIn 生长的目标面片 faceJudgeIn 之间的夹角太大，则不去生长
        {
            return true;
        }
        */
        if(std::abs(crossDirDotVertical) > std::cos(Math3DHelper::angleToRadian(30))) //小于30 度,刻字位置会有垂直到模型表面的刻字区域的面片，这个面片有可能成为加强面片，它不能再生长到模型表面上去
        {
            return true;
        }
        Traits::Point dir1 = Math3DHelper::crossProduct(faceEnhanceN,vertticalN);
        dir1 = dir1.normalize();
        Traits::Point dir2 = Math3DHelper::crossProduct(faceJudgeN,vertticalN);
        dir2 = dir2.normalize();
        float flagValue = Math3DHelper::dotProduct(dir1,dir2);
        if(flagValue <0) //调试了很多模型，弱化这个约束条件并没有发现支撑有明显某个地方增多的情况，所以考虑注释这个约束条件
        {
            //return true; //原先的
        }
        OpenMesh::HalfedgeHandle upFaceHf;
        for(auto hfTemp:mesh.fh_range(faceEnhanceIn))
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hfTemp);
            OpenMesh::FaceHandle oppositeFace = mesh.face_handle(oppositeHf);
            if(oppositeFace == faceJudgeIn )
            {
                upFaceHf = hfTemp;
                break;
            }
        }
        //为了解决 01-kg-f-greatsword-3-helmed-repaired-1_caijian.stl 位置处出现的两个最低点的加强点位置重合的问题，第一步需要限制加强区域，加入下述约束，其次就是加强点不能靠太近，只要靠太近的加强点都可以排斥去除，因为确实没必要在相近挨着的区域出现重复的加强。
        if(!isDowmSupportFace(mesh,faceEnhanceIn,upFaceHf)) //   faceEnhanceIn 无法支撑住 faceJudgeIn 面片，则需要过滤 faceJudgeIn
            return true;
        return false;
    };

    inBallVertSet.insert(centerVertHandle);
    for(auto face:mesh.vf_range(centerVertHandle))
    {
        Traits::Point faceN = mesh.calc_face_normal(face);
        if(faceN[2]>0) //法向朝上的面片不作为种子
        {
            visiteFaceInBallSet.insert(face);
            continue;
        }
        faceInBallVec.insert(face);
        growFaceInBallSet.insert(face);
        visiteFaceInBallSet.insert(face);
        for(auto vert:mesh.fv_range(face))
        {
            if(inBallVertSet.find(vert)==inBallVertSet.end() && outBallVertSet.find(vert)==outBallVertSet.end())
            {
                Traits::Point p = mesh.point(vert);
                float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                if(disSquare < ballR*ballR)
                    inBallVertSet.insert(vert);
                else
                    outBallVertSet.insert(vert);

            }
        }
    }
    while(growFaceInBallSet.size()>0) //种子生长，找出球内部的面片
    {
        OpenMesh::FaceHandle oneFace = *growFaceInBallSet.begin();
        growFaceInBallSet.erase(growFaceInBallSet.begin());
        for(auto rangeFace:mesh.ff_range(oneFace))
        {
            if(visiteFaceInBallSet.find(rangeFace) == visiteFaceInBallSet.end())
            {
                Traits::Point rangeFaceN = mesh.calc_face_normal(rangeFace);
                if(rangeFaceN[2]>0)
                {
                    visiteFaceInBallSet.insert(rangeFace);
                    continue;
                }
                if(isFilterFace(oneFace,rangeFace)) //生长不过去的时候不要打标识，因为其他种子可能能生长过去。
                {
                    //visiteFaceInBallSet.insert(rangeFace);
                    continue; //这种情况不要加入到 visiteFaceInBallSet ，因为其他种子面片说不定可以合理的生长到这个 rangeFace
                }
                visiteFaceInBallSet.insert(rangeFace);
                int cntInBall = 0;
                for(auto vert:mesh.fv_range(rangeFace)) //对面片性质分析
                {
                     if(inBallVertSet.find(vert)!=inBallVertSet.end() )
                     {
                         cntInBall++;
                     }
                     else if(outBallVertSet.find(vert)!=outBallVertSet.end())
                     {

                     }
                     else
                     {
                         Traits::Point p = mesh.point(vert);
                         float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                         if(disSquare < ballR*ballR)//不取等于号，这样后续加密处理时不需要考虑点在球面上的情况
                         {
                             inBallVertSet.insert(vert);
                             cntInBall++;
                         }
                         else
                             outBallVertSet.insert(vert);

                     }

                }
                if(cntInBall==0) //存在面片边穿过球体，但三个顶点不在球体内的情况
                {
                    for(const auto& hfe:mesh.fh_range(rangeFace))
                    {
                        Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfe));
                        Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfe));
                        Traits::Point dir = endP-startP;
                        Traits::Point crossP;
                        crossP = Math3DHelper::getVerticalPoint(startP,dir, centerVertP);
                        if(Math3DHelper::distanceSquare(crossP,centerVertP)>=ballR*ballR)
                            continue;
                        Traits::Point seg1 = crossP - startP;
                        Traits::Point seg2 = crossP - endP;
                        if(Math3DHelper::dotProduct(seg1,seg2) < 0)
                        {

                            growFaceInBallSet.insert(rangeFace);
                            faceInBallVec.insert(rangeFace);
                        }


                    }
                }
                else  //rangeFace有顶点落在球内的新增面片
                {
                     growFaceInBallSet.insert(rangeFace);
                     faceInBallVec.insert(rangeFace);
                }

            }
        }

    }
    return true;
}
//调试发现使用 selectFlag，std::vector<OpenMesh::VertexHandle>& 代替 std::set 都没有达到效率提升的效果。所以这些修改进行还原
bool MeshCommonArg::getHorizontalAroundRegionVerts(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float xyBallR,std::set<Traits::Point>& pointInXYBallVec,std::set<OpenMesh::VertexHandle>& vertHorizontalAroundSetOut)
{

    //int vertNum = mesh.n_vertices();
    //std::vector<bool> selectFlag(vertNum,false);
    Traits::Point centerVertP = mesh.point(centerVertHandle);
    std::set<OpenMesh::VertexHandle> vertGrowSet;
    std::set<OpenMesh::VertexHandle> vertVisiteSet;
    //std::vector<OpenMesh::VertexHandle> vertVisiteSet;

    vertGrowSet.insert(centerVertHandle);
    vertVisiteSet.insert(centerVertHandle);
    //vertVisiteSet.push_back(centerVertHandle);
    //selectFlag[centerVertHandle.idx()] = true;
    while(vertGrowSet.size()>0)
    {
        auto itr = vertGrowSet.begin();
        OpenMesh::VertexHandle seedVert = *itr;
        vertGrowSet.erase(itr);
        Traits::Point seedVertPTemp = mesh.point(seedVert);
        for(const auto& vertRangTemp:mesh.vv_range(seedVert))
        {
            Traits::Point vertRangPTemp = mesh.point(vertRangTemp);
            if(std::abs(vertRangPTemp[2] - centerVertP[2]) > 0.05f) // 0.05f  0.1f
                continue;
            float disTemp = Math3DHelper::distanceInXY(centerVertP,vertRangPTemp);
            if(disTemp < xyBallR) //接近水平方向的生长，生长半径小于 xyBallR
            {
                if(vertVisiteSet.find(vertRangTemp) == vertVisiteSet.end()) //实际调试下来并没有提升性能效果，可以考虑回退这段修改
               // if(!selectFlag[vertRangTemp.idx()] )
                {
                    vertGrowSet.insert(vertRangTemp);
                    vertVisiteSet.insert(vertRangTemp);
                    //vertVisiteSet.push_back(vertRangTemp);
                    //selectFlag[vertRangTemp.idx()] = true;
                    pointInXYBallVec.insert(vertRangPTemp);
                }
            }
            else
            {
                //需要在 seedVert  到 vertRangTemp 之间不断插值点
                float step = 0.2f;
                int cnt = disTemp/step;
                for(int i=1;i<=cnt;i++)
                {
                   Traits::Point tempP = seedVertPTemp+ (vertRangPTemp-seedVertPTemp)*float(i)/cnt ;
                   float disTemp2 = Math3DHelper::distanceInXY(centerVertP,tempP);
                   if(disTemp2 < xyBallR)
                   {
                       pointInXYBallVec.insert(tempP);
                   }
                }
            }
        }

    }
    vertHorizontalAroundSetOut = vertVisiteSet;
    //std::sort(vertHorizontalAroundSetOut.begin(),vertHorizontalAroundSetOut.end());
    return true;
}
//对修改过的点的select 属性恢复，不能影响后续的使用，这个属性用完就恢复为 false, 使用这个性质需要做到前提是进入该函数时，所有点的select属性都是false
//使用属性标识机制线程不安全，但最低点采样是并发机制的。
bool MeshCommonArg::getXYBallBelowRegionPointsByVertHandle(MyMesh& mesh,float reinforceBallR,OpenMesh::VertexHandle centerVertHandle,float xyBallR,std::set<Traits::Point>& pointInXYBallVec)
{

    Traits::Point centerVertP = mesh.point(centerVertHandle);
    std::set<OpenMesh::VertexHandle> vertGrowSet;
    std::set<OpenMesh::VertexHandle> vertVisiteSet;
    vertGrowSet.insert(centerVertHandle);
    vertVisiteSet.insert(centerVertHandle);
    //mesh.status(centerVertHandle).set_selected(true);

    while(vertGrowSet.size()>0)
    {
        auto itr = vertGrowSet.begin();
        OpenMesh::VertexHandle seedVert = *itr;
        vertGrowSet.erase(itr);
        Traits::Point seedVertPTemp = mesh.point(seedVert);
        for(const auto& vertRangTemp:mesh.vv_range(seedVert))
        {
            Traits::Point vertRangPTemp = mesh.point(vertRangTemp);
            if(vertRangPTemp[2] > centerVertP[2])
                continue;
            float disTempE = Math3DHelper::distance(centerVertP,vertRangPTemp);
            if(disTempE > 2*reinforceBallR) //防止距离太远的生长
                continue;
            float disTemp = Math3DHelper::distanceInXY(centerVertP,vertRangPTemp);
            if(disTemp < xyBallR)
            {
                if(vertVisiteSet.find(vertRangTemp) == vertVisiteSet.end())
                //if(!mesh.status(vertRangTemp).selected())
                {
                    vertGrowSet.insert(vertRangTemp);
                    vertVisiteSet.insert(vertRangTemp);
                    //mesh.status(vertRangTemp).set_selected(true);
                    pointInXYBallVec.insert(vertRangPTemp);
                }
            }
            else
            {
                //需要在 seedVert  到 vertRangTemp 之间不断插值点
                float step = 0.2f;
                int cnt = disTemp/step;
                for(int i=1;i<=cnt;i++)
                {
                   Traits::Point tempP = seedVertPTemp+ (vertRangPTemp-seedVertPTemp)*float(i)/cnt ;
                   float disTemp2 = Math3DHelper::distanceInXY(centerVertP,tempP);
                   if(disTemp2 < xyBallR)
                   {
                       pointInXYBallVec.insert(tempP);
                   }
                }
            }
        }

    }
    /*
   for(auto& vert:vertVisiteSet) //对修改过的点的select 属性恢复，不能影响后续的使用，这个属性用完就恢复为 false
   {
        mesh.status(vert).set_selected(false);
   }
   */
    return true;
}

bool MeshCommonArg::getBallRegionFacesByVertHandleForFilter(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec,std::vector<OpenMesh::HalfedgeHandle>& downFlexBoundaryHfVOut)
{

    if (!centerVertHandle.is_valid())
        return false;
    Traits::Point centerVertP = mesh.point(centerVertHandle);
    std::set<OpenMesh::FaceHandle> growFaceInBallSet;
    std::set<OpenMesh::FaceHandle> visiteFaceInBallSet;
    std::set<OpenMesh::VertexHandle> inBallVertSet;
    std::set<OpenMesh::VertexHandle> outBallVertSet;
    Traits::Point  vertticalN(0,0,-1);

    inBallVertSet.insert(centerVertHandle);
    for(auto face:mesh.vf_range(centerVertHandle))
    {
        Traits::Point faceN = mesh.calc_face_normal(face);
        faceInBallVec.insert(face);
        growFaceInBallSet.insert(face);
        visiteFaceInBallSet.insert(face);
        for(auto vert:mesh.fv_range(face))
        {
            if(inBallVertSet.find(vert)==inBallVertSet.end() && outBallVertSet.find(vert)==outBallVertSet.end())
            {
                Traits::Point p = mesh.point(vert);
                float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                if(disSquare < ballR*ballR)
                    inBallVertSet.insert(vert);
                else
                    outBallVertSet.insert(vert);

            }
        }
    }
    //std::vector<OpenMesh::HalfedgeHandle> downFlexBoundaryHfVOut;
    while(growFaceInBallSet.size()>0) //种子生长，找出球内部的面片
    {
        OpenMesh::FaceHandle oneFace = *growFaceInBallSet.begin();
        growFaceInBallSet.erase(growFaceInBallSet.begin());
        for(auto rangeFace:mesh.ff_range(oneFace))
        {
            if(visiteFaceInBallSet.find(rangeFace) == visiteFaceInBallSet.end())
            {
                Traits::Point rangeFaceN = mesh.calc_face_normal(rangeFace);
                visiteFaceInBallSet.insert(rangeFace);
                int cntInBall = 0;
                for(auto vert:mesh.fv_range(rangeFace)) //对面片性质分析
                {
                    if(inBallVertSet.find(vert)!=inBallVertSet.end() )
                    {
                        cntInBall++;
                    }
                    else if(outBallVertSet.find(vert)!=outBallVertSet.end())
                    {

                    }
                    else
                    {
                        Traits::Point p = mesh.point(vert);
                        float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                        if(disSquare < ballR*ballR)//不取等于号，这样后续加密处理时不需要考虑点在球面上的情况
                        {
                            inBallVertSet.insert(vert);
                            cntInBall++;
                        }
                        else
                            outBallVertSet.insert(vert);

                    }

                }
                if(cntInBall==0) //存在面片边穿过球体，但三个顶点不在球体内的情况
                {
                    for(const auto& hfe:mesh.fh_range(rangeFace))
                    {
                        Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfe));
                        Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfe));
                        Traits::Point dir = endP-startP;
                        Traits::Point crossP;
                        crossP = Math3DHelper::getVerticalPoint(startP,dir, centerVertP);
                        if(Math3DHelper::distanceSquare(crossP,centerVertP)>=ballR*ballR) // <ballR*ballR 则边<startp,endp>直线（注意此处判定得到的是直线相割）与圈相割
                            continue;
                        Traits::Point seg1 = crossP - startP;
                        Traits::Point seg2 = crossP - endP;
                        if(Math3DHelper::dotProduct(seg1,seg2) < 0)//垂点落在圈内，则<startp,endp>线段与圆相割
                        {
                            growFaceInBallSet.insert(rangeFace);
                            faceInBallVec.insert(rangeFace);
                        }


                    }
                }
                else  //rangeFace有顶点落在球内的新增面片
                {
                    growFaceInBallSet.insert(rangeFace);
                    faceInBallVec.insert(rangeFace);
                }

            }
        }

    }
    return true;
}

bool MeshCommonArg::isRangeFaceToFace(MyMesh& mesh,OpenMesh::FaceHandle face1,OpenMesh::FaceHandle face2)
{
    std::vector<OpenMesh::VertexHandle> vertV1;
    std::vector<OpenMesh::VertexHandle> vertV2;
    std::vector<OpenMesh::HalfedgeHandle> hfV1;
    std::vector<OpenMesh::HalfedgeHandle> hfV2;
    for(const auto& vertTemp:mesh.fv_range(face1))
    {
        vertV1.push_back(vertTemp);
    }
    for(const auto& vertTemp:mesh.fv_range(face2))
    {
        vertV2.push_back(vertTemp);
    }
    for(const auto& hfTemp:mesh.fh_range(face1))
    {
        hfV1.push_back(hfTemp);
    }
    for(const auto& hfTemp:mesh.fh_range(face2))
    {
        hfV2.push_back(hfTemp);
    }
    bool isRange = false;
    for(auto& vertTemp1:vertV1) //存在顶点相邻
    {
        for(auto& vertTemp2:vertV2)
        {
            if(vertTemp1 == vertTemp2)
            {
                isRange = true;
                break;
            }
        }
    }
    if(isRange)
        return true;
    for(auto& hfTemp1:hfV1)
    {
        for(auto& hfTemp2:hfV2)
        {
            if(hfTemp1 == mesh.opposite_halfedge_handle(hfTemp2) ) //存在边相邻
            {
                isRange = true;
                break;
            }
        }
    }
    if(isRange)
        return true;
    return false;
}


bool MeshCommonArg::meshComSamplingOneFaceTips(MyMesh& mesh,OpenMesh::FaceHandle face, float samplingDensity,std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV)
{
    std::vector<QVector3D> tipv; //存放面片顶点
    Traits::Point pTemp;
    Traits::Point normalTemp;
    QVector3D seg1P;
    QVector3D seg2P;
    normalTemp = mesh.calc_face_normal(face);
    QVector3D normalq{normalTemp[0],normalTemp[1],normalTemp[2]};
    int faceId = face.idx();

    for(const auto& vertTemp : mesh.fv_range(face)) //当心最低点没有在体素值为1 的体素内部
    {
        pTemp = mesh.point(vertTemp);
        //tipv.push_back({pTemp,normalTemp});
        tipv.emplace_back(pTemp[0],pTemp[1],pTemp[2]);
        //faceSamplingPointV.emplace_back(tipv[tipv.size()-1],normalq); //端点就不应该作为插值点，否则会引起bug，比如最低点会被多个周围面片包含，也就会多次加入faceSamplingPointV，做体素化时这个同样的点会被多次运用到体素化过程中，这样无法判断这个体素是先进后出，还是先出后进。

        Traits::Point testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(pTemp, testP1) < 0.0001)
        {
            testP1 = testP1;
        }
    }

    for(const auto& hfTemp : mesh.fh_range(face)) //边也需要补充插值点，后面再补充
    {

    }
    for(int m=0;m<3;m++) //m<3
    {
        double edgeLen = Math3DHelper::distance(tipv[m],tipv[(m+1)%3]);
        //int seg1 = std::ceil(edgeLen/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
        int seg1 = std::ceil(edgeLen/samplingDensity);
        for(int i=0;i<seg1;i++) //面片内部插点
        {
            seg1P = (tipv[(m+1)%3]-tipv[m])*(float(i+1)/(seg1+1)) + tipv[m]; //边上的分割点
            double seg1pToV2Len = Math3DHelper::distance(tipv[(m+2)%3],seg1P);
            //int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
            int seg2 = std::ceil(seg1pToV2Len/samplingDensity);
            for(int j=0;j<seg2;j++)
            {
                if(m>0)
                    continue;
                seg2P = (seg1P-tipv[(m+2)%3])*(float(j+1)/(seg2+1)) + tipv[(m+2)%3];
                //faceSamplingPointV.push_back({seg2P,normalTemp});
                faceSamplingPointV.emplace_back(seg2P,normalq);
            }
            //faceSamplingPointV.emplace_back(seg1P,normalq); //边上的分割点也不能加入 faceSamplingPointV，否则该边两侧法向可以进出反向，做体素化时无法区分先进后出，还是先出后进。

        }
    }
    return true;

}

bool MeshCommonArg::meshComSamplingOneFaceTips2(MyMesh& mesh,OpenMesh::FaceHandle face, float samplingDensity,std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV)
{
    std::vector<QVector3D> tipv; //存放面片顶点
    Traits::Point pTemp;
    Traits::Point normalTemp;
    QVector3D seg1P;
    QVector3D seg2P;
    normalTemp = mesh.calc_face_normal(face);
    QVector3D normalq{normalTemp[0],normalTemp[1],normalTemp[2]};
    int faceId = face.idx();

    for(const auto& vertTemp : mesh.fv_range(face)) //当心最低点没有在体素值为1 的体素内部
    {
        pTemp = mesh.point(vertTemp);
        //tipv.push_back({pTemp,normalTemp});
        tipv.emplace_back(pTemp[0],pTemp[1],pTemp[2]);
        //faceSamplingPointV.emplace_back(tipv[tipv.size()-1],normalq); //端点就不应该作为插值点，否则会引起bug，比如最低点会被多个周围面片包含，也就会多次加入faceSamplingPointV，做体素化时这个同样的点会被多次运用到体素化过程中，这样无法判断这个体素是先进后出，还是先出后进。

        Traits::Point testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(pTemp, testP1) < 0.0001)
        {
            testP1 = testP1;
        }
    }
    float minEdgeLen = std::numeric_limits<float>::max();
    int minEdgeToVertIndex = -1;
    for(int m=0;m<3;m++)
    {
        float edgeLen = Math3DHelper::distance(tipv[m],tipv[(m+1)%3]);
        if(minEdgeLen > edgeLen)
        {
            minEdgeLen = edgeLen;
            minEdgeToVertIndex = (m+2)%3; //最短边对应到的顶点序号
        }
    }

    //for(int m=0;m<3;m++) //m<3
    int m = (minEdgeToVertIndex+1)%3; //最短边的第一个顶点
    {
        double edgeLen = Math3DHelper::distance(tipv[m],tipv[(m+1)%3]);
        //int seg1 = std::ceil(edgeLen/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
        int seg1 = std::ceil(edgeLen/samplingDensity);
        for(int i=0;i<seg1;i++) //面片内部插点
        {
            seg1P = (tipv[(m+1)%3]-tipv[m])*(float(i+1)/(seg1+1)) + tipv[m]; //边上的分割点
            double seg1pToV2Len = Math3DHelper::distance(tipv[(m+2)%3],seg1P);
            //int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
            int seg2 = std::ceil(seg1pToV2Len/samplingDensity);
            for(int j=0;j<seg2;j++)
            {
                seg2P = (seg1P-tipv[(m+2)%3])*(float(j+1)/(seg2+1)) + tipv[(m+2)%3];
                //faceSamplingPointV.push_back({seg2P,normalTemp});
                faceSamplingPointV.emplace_back(seg2P,normalq);
            }
            seg2P = (seg1P-tipv[(m+2)%3])*(float(seg2-0.5 +1)/(seg2+1)) + tipv[(m+2)%3]; //要做到和隔壁三角形就近的那个插值点能做到距离在 samplingDensity范围内
            faceSamplingPointV.emplace_back(seg2P,normalq);
            //faceSamplingPointV.emplace_back(seg1P,normalq); //边上的分割点也不能加入 faceSamplingPointV，否则该边两侧法向可以进出反向，做体素化时无法区分先进后出，还是先出后进。
        }
        if(true)
        {
            float i = 0.5f; //要做到和隔壁三角形就近的那个插值点能做到距离在 samplingDensity范围内
            seg1P = (tipv[(m+1)%3]-tipv[m])*(float(i+1)/(seg1+1)) + tipv[m]; //边上的分割点
            double seg1pToV2Len = Math3DHelper::distance(tipv[(m+2)%3],seg1P);
            //int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
            int seg2 = std::ceil(seg1pToV2Len/samplingDensity);
            for(int j=0;j<seg2;j++)
            {
                seg2P = (seg1P-tipv[(m+2)%3])*(float(j+1)/(seg2+1)) + tipv[(m+2)%3];
                //faceSamplingPointV.push_back({seg2P,normalTemp});
                faceSamplingPointV.emplace_back(seg2P,normalq);
            }
            seg2P = (seg1P-tipv[(m+2)%3])*(float(seg2-0.5 +1)/(seg2+1)) + tipv[(m+2)%3];
            faceSamplingPointV.emplace_back(seg2P,normalq);
        }
         if(true)
        {
            float i = seg1 - 0.5f; //要做到和隔壁三角形就近的那个插值点能做到距离在 samplingDensity范围内
            seg1P = (tipv[(m+1)%3]-tipv[m])*(float(i+1)/(seg1+1)) + tipv[m]; //边上的分割点
            double seg1pToV2Len = Math3DHelper::distance(tipv[(m+2)%3],seg1P);
            //int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
            int seg2 = std::ceil(seg1pToV2Len/samplingDensity);
            for(int j=0;j<seg2;j++)
            {
                seg2P = (seg1P-tipv[(m+2)%3])*(float(j+1)/(seg2+1)) + tipv[(m+2)%3];
                //faceSamplingPointV.push_back({seg2P,normalTemp});
                faceSamplingPointV.emplace_back(seg2P,normalq);
            }
            seg2P = (seg1P-tipv[(m+2)%3])*(float(seg2-0.5 +1)/(seg2+1)) + tipv[(m+2)%3];
            faceSamplingPointV.emplace_back(seg2P,normalq);
        }
    }
    return true;

}
//visiteFaceInBallSet 顶点周围的面片数量不多，所以set的find执行会很快，耽误不了多少时间，所以改用属性值标识也不一定能快多少。inBallVertSet，outBallVertSet 考虑引入自定义property标识可能可以提速一些
//最低点周围的面片，周围面片存在悬垂区域支撑点，如果用该最低点过滤悬垂点会存在bug，因为最低点在空间上与悬垂点之间可以存在弯折，这种弯折使得最低点无法支撑到 悬垂点。比如 Klee_torso.stl 模型的两个花球位置会因这种过滤逻辑导致支撑丢失
bool MeshCommonArg::getBallRegionFacesByVertHandle(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec,std::vector<OpenMesh::HalfedgeHandle>& downFlexBoundaryHfVOut)
{

    //开口向下的弯折，边缘线的两侧面片开口向下的弯折
    auto isDowmFlexFaceHfFun = [&](MyMesh& mesh,OpenMesh::FaceHandle seedFace,OpenMesh::HalfedgeHandle seedFaceHf)->bool
    {
        OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(seedFaceHf);
        OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
        if(!opppositeFace.is_valid())
            return false;
        OpenMesh::HalfedgeHandle nextHf = mesh.next_halfedge_handle(seedFaceHf);
        OpenMesh::VertexHandle thirdVert= mesh.to_vertex_handle(nextHf);
        OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(seedFaceHf);
        OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(seedFaceHf);

        Traits::Point firstVertP = mesh.point(firstVert);
        Traits::Point secondVertP = mesh.point(secondVert);
        Traits::Point thirdVertP = mesh.point(thirdVert);
        OpenMesh::FaceHandle supportFace = mesh.face_handle(seedFaceHf);//最低点生长的种子面片
        Traits::Point faceNormal = mesh.calc_face_normal(supportFace);

        OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
        OpenMesh::VertexHandle oppositeThirdVert = mesh.to_vertex_handle(oppositeNextHf);

        Traits::Point hfDir = secondVertP - firstVertP;
        hfDir.normalize();
        Traits::Point hfH = Math3DHelper::crossProduct(faceNormal,hfDir);
        hfH.normalize();

        Traits::Point oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
        Traits::Point oppositeHfDir = -hfDir;
        Traits::Point oppositeHfH = Math3DHelper::crossProduct(oppositeFaceNormal,oppositeHfDir);
        oppositeHfH.normalize();
        Traits::Point vericalDowm(0,0,-1);

        float upDownFlag = Math3DHelper::dotProduct(hfH,vericalDowm);//upDownFlag>0 seedFace面片在下方
        float upDownFlagError = std::cos(Math3DHelper::angleToRadian(88)); //88 度就认为是水平
        float oppositeUpDownFlag = Math3DHelper::dotProduct(oppositeHfH,vericalDowm); //oppositeUpDownFlag>0 seedFace领接面片弯折向下    float oppositeUpDownFlagError = std::cos(Math3DHelper::angleToRadian(92)); // 92度的误差
        //if(oppositeUpDownFlag>oppositeUpDownFlagError && upDownFlag< upDownFlagError) // if(oppositeUpDownFlag>0 && upDownFlag< 0)
        if(oppositeUpDownFlag>0 && upDownFlag> 0)
        //if(oppositeUpDownFlag<0 && upDownFlag< 0)
        {
            Traits::Point oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
            float dotValue = Math3DHelper::dotProduct(faceNormal,oppositeFaceNormal);
            float valueTemp = std::cos(Math3DHelper::angleToRadian(80));
            float dotValueError = std::cos(Math3DHelper::angleToRadian(92));
            //if(dotValue > dotValueError) //if(dotValue > 0)
            if(dotValue > 0)
            {
                return true;
            }
            float hfDirDotVertical = Math3DHelper::dotProduct(hfDir,vericalDowm);
            if(std::abs(hfDirDotVertical) > std::cos(Math3DHelper::angleToRadian(30)))
                return true;
            if(faceNormal[2] > 0)
                return true;
            if(oppositeFaceNormal[2] > 0)
                return true;

        }
        return false;
    };

    if (!centerVertHandle.is_valid())
        return false;
    Traits::Point centerVertP = mesh.point(centerVertHandle);
    std::set<OpenMesh::FaceHandle> growFaceInBallSet;
    std::set<OpenMesh::FaceHandle> visiteFaceInBallSet;
    std::set<OpenMesh::VertexHandle> inBallVertSet;
    std::set<OpenMesh::VertexHandle> outBallVertSet;
    Traits::Point  vertticalN(0,0,-1);
    //faceJudgeIn 的法向是朝下的
    auto isFilterFace = [&](OpenMesh::VertexHandle lowestVert, OpenMesh::FaceHandle faceEnhanceIn,OpenMesh::FaceHandle faceJudgeIn)->bool{
        Traits::Point lowestVertP = mesh.point(lowestVert);
        Traits::Point faceEnhanceN = mesh.calc_face_normal(faceEnhanceIn);
        Traits::Point faceJudgeN = mesh.calc_face_normal(faceJudgeIn);
        Traits::Point faceJudgeInCenterP; //面片中心
        mesh.calc_face_centroid(faceJudgeIn,faceJudgeInCenterP);
        float angleCos = Math3DHelper::dotProduct(faceEnhanceN,faceJudgeN);
        Traits::Point crossDir = Math3DHelper::crossProduct(faceEnhanceN,faceJudgeN);
        float crossDirDotVertical = Math3DHelper::dotProduct(crossDir,vertticalN);
        /* //这种约束条件不如用 下述的 std::abs(crossDirDotVertical)进行约束更合理，而且这个约束会导致 bitshop5模型的盾牌位置没有了最低点的加强点
        if(angleCos > std::cos(Math3DHelper::angleToRadian(80))) //种子面片 faceEnhanceIn 生长的目标面片 faceJudgeIn 之间的夹角太大，则不去生长
        {
            return true;
        }
        */
        if(std::abs(crossDirDotVertical) > std::cos(Math3DHelper::angleToRadian(30))) //小于30 度,刻字位置会有垂直到模型表面的刻字区域的面片，这个面片有可能成为加强面片，它不能再生长到模型表面上去
        {
            return true;
        }
        Traits::Point dir1 = Math3DHelper::crossProduct(faceEnhanceN,vertticalN);
        dir1 = dir1.normalize();
        Traits::Point dir2 = Math3DHelper::crossProduct(faceJudgeN,vertticalN);
        dir2 = dir2.normalize();
        float flagValue = Math3DHelper::dotProduct(dir1,dir2);
        if(flagValue <0) //调试了很多模型，弱化这个约束条件并没有发现支撑有明显某个地方增多的情况，所以考虑注释这个约束条件
        {
            //return true; //原先的
        }

        Traits::Point lowestToFaceCentrerDir = faceJudgeInCenterP - lowestVertP;
        float h = faceJudgeInCenterP[2]-lowestVertP[2];
        Traits::Point verticalUpDir(0,0,h);
        Traits::Point  horizontalDir = verticalUpDir - lowestToFaceCentrerDir;
        float flag = Math3DHelper::dotProduct(faceJudgeN,horizontalDir);
        if(flag > 0) //这段代码是在 splider模型丢失最低点时添加的代码，好像是要解决触角丢失加强支撑的问题，4.0版本再次调试注释这段代码发现不会再丢失加强支撑点
            return true; //重新考虑这段代码是否需要删除？？

        return false;
    };

    inBallVertSet.insert(centerVertHandle);
    for(auto face:mesh.vf_range(centerVertHandle))
    {
        Traits::Point faceN = mesh.calc_face_normal(face);
        if(faceN[2]>0) //法向朝上的面片不作为种子
        {
            visiteFaceInBallSet.insert(face);
            //growFaceInBallSet.insert(face); //关闭这行代码splider模型触角尖端继续有加强点，孙悟空.stl会卡死如果放开这行代码 修改为允许作为种子生长，但不能纳入球体加强点的面片范围，这种法向向上的面片是可能向上生长遇到能加支撑点的面片的
            continue;
        }
        faceInBallVec.insert(face);
        growFaceInBallSet.insert(face);
        visiteFaceInBallSet.insert(face);
        for(auto vert:mesh.fv_range(face))
        {
            if(inBallVertSet.find(vert)==inBallVertSet.end() && outBallVertSet.find(vert)==outBallVertSet.end())
            {
                Traits::Point p = mesh.point(vert);
                float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                if(disSquare < ballR*ballR)
                    inBallVertSet.insert(vert);
                else
                    outBallVertSet.insert(vert);

            }
        }
    }
    //std::vector<OpenMesh::HalfedgeHandle> downFlexBoundaryHfVOut;
    while(growFaceInBallSet.size()>0) //种子生长，找出球内部的面片
    {
        OpenMesh::FaceHandle oneFace = *growFaceInBallSet.begin();
        growFaceInBallSet.erase(growFaceInBallSet.begin());
        for(auto rangeFace:mesh.ff_range(oneFace))
        {
            if(visiteFaceInBallSet.find(rangeFace) == visiteFaceInBallSet.end())
            {
                Traits::Point rangeFaceN = mesh.calc_face_normal(rangeFace);
                //此处可以找出加强点不能超出的边缘线
                /*
                for(const auto& hfTemp:mesh.fh_range(oneFace)) //为解决 bitshop 出现不必要的加强点的问题添加的代码
                {
                    OpenMesh::FaceHandle rangFaceTemp = mesh.face_handle(mesh.opposite_halfedge_handle(hfTemp));
                    if(rangFaceTemp.is_valid() && rangFaceTemp==rangeFace)
                    {
                        bool isDowmFlexFaceHfFlag = isDowmFlexFaceHfFun(mesh,oneFace,hfTemp);
                        if(isDowmFlexFaceHfFlag)
                        {
                            downFlexBoundaryHfVOut.push_back(hfTemp);
                            break;
                        }

                    }
                }
                */
                if(rangeFaceN[2]>0)
                {
                    visiteFaceInBallSet.insert(rangeFace);
                    //growFaceInBallSet.insert(rangeFace); //关闭这行代码splider模型触角尖端继续有加强点，孙悟空.stl会卡死如果放开这行代码  修改为允许作为种子生长，但不能纳入球体加强点的面片范围，这种法向向上的面片是可能向上生长遇到能加支撑点的面片的
                    continue;
                }
                if(isFilterFace(centerVertHandle,oneFace,rangeFace)) //生长不过去的时候不要打标识，因为其他种子可能能生长过去。
                {
                    //visiteFaceInBallSet.insert(rangeFace);
                    continue; //这种情况不要加入到 visiteFaceInBallSet ，因为其他种子面片说不定可以合理的生长到这个 rangeFace
                }
                visiteFaceInBallSet.insert(rangeFace);
                int cntInBall = 0;
                for(auto vert:mesh.fv_range(rangeFace)) //对面片性质分析
                {
                    if(inBallVertSet.find(vert)!=inBallVertSet.end() )
                    {
                        cntInBall++;
                    }
                    else if(outBallVertSet.find(vert)!=outBallVertSet.end())
                    {

                    }
                    else
                    {
                        Traits::Point p = mesh.point(vert);
                        float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                        if(disSquare < ballR*ballR)//不取等于号，这样后续加密处理时不需要考虑点在球面上的情况
                        {
                            inBallVertSet.insert(vert);
                            cntInBall++;
                        }
                        else
                            outBallVertSet.insert(vert);

                    }

                }
                if(cntInBall==0) //存在面片边穿过球体，但三个顶点不在球体内的情况
                {
                    for(const auto& hfe:mesh.fh_range(rangeFace))
                    {
                        Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfe));
                        Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfe));
                        Traits::Point dir = endP-startP;
                        Traits::Point crossP;
                        crossP = Math3DHelper::getVerticalPoint(startP,dir, centerVertP);
                        if(Math3DHelper::distanceSquare(crossP,centerVertP)>=ballR*ballR)
                            continue;
                        Traits::Point seg1 = crossP - startP;
                        Traits::Point seg2 = crossP - endP;
                        if(Math3DHelper::dotProduct(seg1,seg2) < 0)
                        {

                            growFaceInBallSet.insert(rangeFace);
                            faceInBallVec.insert(rangeFace);
                        }


                    }
                }
                else  //rangeFace有顶点落在球内的新增面片
                {
                    growFaceInBallSet.insert(rangeFace);
                    faceInBallVec.insert(rangeFace);
                }

            }
        }

    }

/* //因为加强点区域和模型表面可能没有拓扑结构，这种寻找边界的方法不可取，需要改用射线探测地形的方式
    std::vector<OpenMesh::FaceHandle> faceInBallVecCopy;
    for(auto& faceTemp: faceInBallVec)
    {
        faceInBallVecCopy.push_back(faceTemp);
    }
    std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
    std::vector<int> needFilterAllNoImpencyBoundarIndexV;
    getFaceAreaBoundary(mesh,faceInBallVecCopy,boundaryLineResVec, needFilterAllNoImpencyBoundarIndexV);
    if(boundaryLineResVec.size()>0)
    {
        auto outsideBoundary = boundaryLineResVec[0];
        for(auto& hfTemp:outsideBoundary)
        {
            OpenMesh::FaceHandle faceTemp = mesh.face_handle(hfTemp);
            if(!faceTemp.is_valid())
                continue;
            bool isDowmFlexFaceHfFlag = isDowmFlexFaceHfFun(mesh,faceTemp,hfTemp);
            if(isDowmFlexFaceHfFlag)
            {
                downFlexBoundaryHfVOut.push_back(hfTemp);
                break;
            }
        }
    }
    */
    return true;
}


bool MeshCommonArg::getValidReinforceBallRegionFacesByVertHandle(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec)
{

    //开口向下的弯折，边缘线的两侧面片开口向下的弯折
    auto isDowmFlexFaceHfFun = [&](MyMesh& mesh,OpenMesh::FaceHandle seedFace,OpenMesh::HalfedgeHandle seedFaceHf)->bool
    {
        OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(seedFaceHf);
        OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
        if(!opppositeFace.is_valid())
            return false;
        OpenMesh::HalfedgeHandle nextHf = mesh.next_halfedge_handle(seedFaceHf);
        OpenMesh::VertexHandle thirdVert= mesh.to_vertex_handle(nextHf);
        OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(seedFaceHf);
        OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(seedFaceHf);

        Traits::Point firstVertP = mesh.point(firstVert);
        Traits::Point secondVertP = mesh.point(secondVert);
        Traits::Point thirdVertP = mesh.point(thirdVert);
        OpenMesh::FaceHandle supportFace = mesh.face_handle(seedFaceHf);//最低点生长的种子面片
        Traits::Point faceNormal = mesh.calc_face_normal(supportFace);

        OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
        OpenMesh::VertexHandle oppositeThirdVert = mesh.to_vertex_handle(oppositeNextHf);

        Traits::Point hfDir = secondVertP - firstVertP;
        hfDir.normalize();
        Traits::Point hfH = Math3DHelper::crossProduct(faceNormal,hfDir);
        hfH.normalize();

        Traits::Point oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
        Traits::Point oppositeHfDir = -hfDir;
        Traits::Point oppositeHfH = Math3DHelper::crossProduct(oppositeFaceNormal,oppositeHfDir);
        oppositeHfH.normalize();
        Traits::Point vericalDowm(0,0,-1);

        float upDownFlag = Math3DHelper::dotProduct(hfH,vericalDowm);//upDownFlag>0 seedFace面片在下方
        float upDownFlagError = std::cos(Math3DHelper::angleToRadian(88)); //88 度就认为是水平
        float oppositeUpDownFlag = Math3DHelper::dotProduct(oppositeHfH,vericalDowm); //oppositeUpDownFlag>0 seedFace领接面片弯折向下    float oppositeUpDownFlagError = std::cos(Math3DHelper::angleToRadian(92)); // 92度的误差
        //if(oppositeUpDownFlag>oppositeUpDownFlagError && upDownFlag< upDownFlagError) // if(oppositeUpDownFlag>0 && upDownFlag< 0)
        if(oppositeUpDownFlag>0 && upDownFlag> 0)
        //if(oppositeUpDownFlag<0 && upDownFlag< 0)
        {
            Traits::Point oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
            float dotValue = Math3DHelper::dotProduct(faceNormal,oppositeFaceNormal);
            float valueTemp = std::cos(Math3DHelper::angleToRadian(80));
            float dotValueError = std::cos(Math3DHelper::angleToRadian(92));
            //if(dotValue > dotValueError) //if(dotValue > 0)
            if(dotValue > 0)
            {
                return true;
            }
            float hfDirDotVertical = Math3DHelper::dotProduct(hfDir,vericalDowm);
            if(std::abs(hfDirDotVertical) > std::cos(Math3DHelper::angleToRadian(30)))
                return true;
            if(faceNormal[2] > 0)
                return true;
            if(oppositeFaceNormal[2] > 0)
                return true;

        }
        return false;
    };

    if (!centerVertHandle.is_valid())
        return false;
    Traits::Point centerVertP = mesh.point(centerVertHandle);
    std::set<OpenMesh::FaceHandle> growFaceInBallSet;
    std::set<OpenMesh::FaceHandle> visiteFaceInBallSet;
    std::set<OpenMesh::VertexHandle> inBallVertSet;
    std::set<OpenMesh::VertexHandle> outBallVertSet;
    Traits::Point  vertticalN(0,0,-1);
    //faceJudgeIn 的法向是朝下的
    auto isFilterFace = [&](OpenMesh::VertexHandle lowestVert, OpenMesh::FaceHandle faceEnhanceIn,OpenMesh::FaceHandle faceJudgeIn)->bool{
        Traits::Point lowestVertP = mesh.point(lowestVert);
        Traits::Point faceEnhanceN = mesh.calc_face_normal(faceEnhanceIn);
        Traits::Point faceJudgeN = mesh.calc_face_normal(faceJudgeIn);
        Traits::Point faceJudgeInCenterP; //面片中心
        mesh.calc_face_centroid(faceJudgeIn,faceJudgeInCenterP);
        float angleCos = Math3DHelper::dotProduct(faceEnhanceN,faceJudgeN);
        Traits::Point crossDir = Math3DHelper::crossProduct(faceEnhanceN,faceJudgeN);
        float crossDirDotVertical = Math3DHelper::dotProduct(crossDir,vertticalN);
        /* //这种约束条件不如用 下述的 std::abs(crossDirDotVertical)进行约束更合理，而且这个约束会导致 bitshop5模型的盾牌位置没有了最低点的加强点
        if(angleCos > std::cos(Math3DHelper::angleToRadian(80))) //种子面片 faceEnhanceIn 生长的目标面片 faceJudgeIn 之间的夹角太大，则不去生长
        {
            return true;
        }
        */
        if(std::abs(crossDirDotVertical) > std::cos(Math3DHelper::angleToRadian(30))) //小于30 度,刻字位置会有垂直到模型表面的刻字区域的面片，这个面片有可能成为加强面片，它不能再生长到模型表面上去
        {
            return true;
        }
        Traits::Point dir1 = Math3DHelper::crossProduct(faceEnhanceN,vertticalN);
        dir1 = dir1.normalize();
        Traits::Point dir2 = Math3DHelper::crossProduct(faceJudgeN,vertticalN);
        dir2 = dir2.normalize();
        float flagValue = Math3DHelper::dotProduct(dir1,dir2);
        if(flagValue <0) //调试了很多模型，弱化这个约束条件并没有发现支撑有明显某个地方增多的情况，所以考虑注释这个约束条件
        {
            //return true; //原先的
        }

        Traits::Point lowestToFaceCentrerDir = faceJudgeInCenterP - lowestVertP;
        float h = faceJudgeInCenterP[2]-lowestVertP[2];
        Traits::Point verticalUpDir(0,0,h);
        Traits::Point  horizontalDir = verticalUpDir - lowestToFaceCentrerDir;
        float flag = Math3DHelper::dotProduct(faceJudgeN,horizontalDir);
        if(flag > 0) //这段代码是在 splider模型丢失最低点时添加的代码，好像是要解决触角丢失加强支撑的问题，4.0版本再次调试注释这段代码发现不会再丢失加强支撑点
            return true; //重新考虑这段代码是否需要删除？？

        return false;
    };

    inBallVertSet.insert(centerVertHandle);
    for(auto face:mesh.vf_range(centerVertHandle))
    {
        Traits::Point faceN = mesh.calc_face_normal(face);
        if(faceN[2]>0) //法向朝上的面片不作为种子
        {
            visiteFaceInBallSet.insert(face);
            //growFaceInBallSet.insert(face); //关闭这行代码splider模型触角尖端继续有加强点，孙悟空.stl会卡死如果放开这行代码 修改为允许作为种子生长，但不能纳入球体加强点的面片范围，这种法向向上的面片是可能向上生长遇到能加支撑点的面片的
            continue;
        }
        faceInBallVec.insert(face);
        growFaceInBallSet.insert(face);
        visiteFaceInBallSet.insert(face);
        for(auto vert:mesh.fv_range(face))
        {
            if(inBallVertSet.find(vert)==inBallVertSet.end() && outBallVertSet.find(vert)==outBallVertSet.end())
            {
                Traits::Point p = mesh.point(vert);
                float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                if(disSquare < ballR*ballR)
                    inBallVertSet.insert(vert);
                else
                    outBallVertSet.insert(vert);

            }
        }
    }
    //std::vector<OpenMesh::HalfedgeHandle> downFlexBoundaryHfVOut;
    while(growFaceInBallSet.size()>0) //种子生长，找出球内部的面片
    {
        OpenMesh::FaceHandle oneFace = *growFaceInBallSet.begin();
        growFaceInBallSet.erase(growFaceInBallSet.begin());
        for(auto rangeFace:mesh.ff_range(oneFace))
        {
            if(visiteFaceInBallSet.find(rangeFace) == visiteFaceInBallSet.end())
            {
                Traits::Point rangeFaceN = mesh.calc_face_normal(rangeFace);
                //此处可以找出加强点不能超出的边缘线
                /*
                bool isDowmFlexFaceHfFlag = false;
                for(const auto& hfTemp:mesh.fh_range(oneFace))
                {
                    OpenMesh::FaceHandle rangFaceTemp = mesh.face_handle(mesh.opposite_halfedge_handle(hfTemp));
                    if(rangFaceTemp.is_valid() && rangFaceTemp==rangeFace) //找到 rangeFace对应的那个半边 hfTemp
                    {
                        bool isDowmFlexFaceHfFlag = isDowmFlexFaceHfFun(mesh,oneFace,hfTemp);
                        if(isDowmFlexFaceHfFlag)
                        {
                            isDowmFlexFaceHfFlag = true;
                            break;
                        }

                    }
                }
                if(isDowmFlexFaceHfFlag)
                {
                    //visiteFaceInBallSet.insert(rangeFace);//生长不过去的时候不要打标识，因为其他种子可能能生长过去。
                    continue;
                }
                */
                bool isCanSupport = MeshCommonArg::isDowmFaceSupportUpFace(mesh,oneFace,rangeFace);
                if(!isCanSupport)
                {
                    continue;
                }


                if(rangeFaceN[2]>0)
                {
                    visiteFaceInBallSet.insert(rangeFace);
                    //growFaceInBallSet.insert(rangeFace); //关闭这行代码splider模型触角尖端继续有加强点，孙悟空.stl会卡死如果放开这行代码  修改为允许作为种子生长，但不能纳入球体加强点的面片范围，这种法向向上的面片是可能向上生长遇到能加支撑点的面片的
                    continue;
                }
                if(isFilterFace(centerVertHandle,oneFace,rangeFace)) //生长不过去的时候不要打标识，因为其他种子可能能生长过去。
                {
                    //visiteFaceInBallSet.insert(rangeFace);
                    continue; //这种情况不要加入到 visiteFaceInBallSet ，因为其他种子面片说不定可以合理的生长到这个 rangeFace
                }
                visiteFaceInBallSet.insert(rangeFace);
                int cntInBall = 0;
                for(auto vert:mesh.fv_range(rangeFace)) //对面片性质分析
                {
                    if(inBallVertSet.find(vert)!=inBallVertSet.end() )
                    {
                        cntInBall++;
                    }
                    else if(outBallVertSet.find(vert)!=outBallVertSet.end())
                    {

                    }
                    else
                    {
                        Traits::Point p = mesh.point(vert);
                        float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                        if(disSquare < ballR*ballR)//不取等于号，这样后续加密处理时不需要考虑点在球面上的情况
                        {
                            inBallVertSet.insert(vert);
                            cntInBall++;
                        }
                        else
                            outBallVertSet.insert(vert);

                    }

                }
                if(cntInBall==0) //存在面片边穿过球体，但三个顶点不在球体内的情况
                {
                    for(const auto& hfe:mesh.fh_range(rangeFace))
                    {
                        Traits::Point startP = mesh.point(mesh.from_vertex_handle(hfe));
                        Traits::Point endP = mesh.point(mesh.to_vertex_handle(hfe));
                        Traits::Point dir = endP-startP;
                        Traits::Point crossP;
                        crossP = Math3DHelper::getVerticalPoint(startP,dir, centerVertP);
                        if(Math3DHelper::distanceSquare(crossP,centerVertP)>=ballR*ballR)
                            continue;
                        Traits::Point seg1 = crossP - startP;
                        Traits::Point seg2 = crossP - endP;
                        if(Math3DHelper::dotProduct(seg1,seg2) < 0)
                        {

                            growFaceInBallSet.insert(rangeFace);
                            faceInBallVec.insert(rangeFace);
                        }


                    }
                }
                else  //rangeFace有顶点落在球内的新增面片
                {
                    growFaceInBallSet.insert(rangeFace);
                    faceInBallVec.insert(rangeFace);
                }

            }
        }

    }

    return true;
}


//从 P 点上涨到 水平面位置，经历的模型表面的面积
bool MeshCommonArg::findAreaBelowHorizontalLine(MyMesh& mesh,OpenMesh::VertexHandle lowestVert,float zPlane,std::vector<OpenMesh::FaceHandle>& areaFaceInnerV,std::vector<OpenMesh::FaceHandle>& areaFaceBoundaryV)
{
    OpenMesh::FaceHandle startFace;
    for(auto face: mesh.vf_range(lowestVert))
    {
        startFace = face;
        break;
    }
    Traits::Point lowestVertP = mesh.point(lowestVert);

    std::set<OpenMesh::FaceHandle> faceSeedSet;
    std::set<OpenMesh::FaceHandle> visitFaceSet;
    faceSeedSet.insert(startFace);
    mesh.status(startFace).set_selected(true);
    visitFaceSet.insert(startFace);
    //std::vector<OpenMesh::FaceHandle> areaFaceInnerV;
    //std::vector<OpenMesh::FaceHandle> areaFaceBoundaryV;


    while(faceSeedSet.size()>0)
    {
        auto itr = faceSeedSet.begin();
        OpenMesh::FaceHandle faceSeed = *itr;
        faceSeedSet.erase(itr);
        for(auto faceTemp:mesh.ff_range(faceSeed))
        {
            if(mesh.status(faceTemp).selected())
                continue;
            bool isLegalFace = true;
            int upZPlaneCnt = 0;
            for(auto vertTemp:mesh.fv_range(faceTemp))
            {
                Traits::Point vertP = mesh.point(vertTemp);
                if((lowestVertP[2] - vertP[2]) > 1e-5)//有面片顶点比最低点更低的情况，这种面片不考虑，不属于盾牌类模型的情景
                {
                    isLegalFace = false;
                    break;
                }
                if(vertP[2] > zPlane)
                {
                    upZPlaneCnt++;
                }
            }
            if(upZPlaneCnt>=3)//面片全部在界面上方
                isLegalFace = false;
            if(!isLegalFace)//最低点和截面之间的面片
            {
                mesh.status(faceTemp).set_selected(true);
                visitFaceSet.insert(faceTemp);
            }
            else
            {
                mesh.status(faceTemp).set_selected(true);
                visitFaceSet.insert(faceTemp);
                faceSeedSet.insert(faceTemp);
                if(upZPlaneCnt >0)
                {
                    areaFaceBoundaryV.push_back(faceTemp);
                }
                else
                {
                    areaFaceInnerV.push_back(faceTemp);
                }
            }
        }
    }



    for(auto& faceTemp: visitFaceSet)
    {
        mesh.status(faceTemp).set_selected(false);
    }

    return true;
}



////////////////////////////////多边形骨架提取方法
// 检查像素点(p, q)是否满足删除条件
bool MeshCommonArg::shouldDelete(const vector<vector<int>>& image, int p, int q,bool isFirst) {
    int height = image.size();
    int width = image[0].size();

    if (p < 0 || p >= height || q < 0 || q >= width) {
        return false;
    }

    if (image[p][q] == 0) {
        return false;
    }

    int A = 0;
    int B = 0;
    int N1 = image[(p - 1 + height) % height][(q - 1 + width) % width]; //当前像素点的左下角开始逆时针计算
    int N2 = image[(p - 1 + height) % height][q];
    int N3 = image[(p - 1 + height) % height][(q + 1) % width];
    int N4 = image[p][(q + 1) % width];
    int N5 = image[(p + 1) % height][(q + 1) % width];
    int N6 = image[(p + 1) % height][q];
    int N7 = image[(p + 1) % height][(q - 1 + width) % width];
    int N8 = image[p][(q - 1 + width) % width];

    // 计算A值
    A += (N1 == 0 && N2 == 1);
    A += (N2 == 0 && N3 == 1);
    A += (N3 == 0 && N4 == 1);
    A += (N4 == 0 && N5 == 1);
    A += (N5 == 0 && N6 == 1);
    A += (N6 == 0 && N7 == 1);
    A += (N7 == 0 && N8 == 1);
    A += (N8 == 0 && N1 == 1);

    // 计算B值
    B = N1 + N2 + N3 + N4 + N5 + N6 + N7 + N8;
    if( A!=1)
        return false;
    if(B<2 || B>6)
        return false;
    if(isFirst)
    {
        if(N6*N4*N2==0 && N4*N2*N8==0)
        {
            return true;
        }
    }
    else
    {
        if(N6*N4*N8==0 && N6*N2*N8==0)
            return true;
    }
    return false;

    // 条件判断 这是AI 生成的代码，不准确
    //return (1 <= A && A <= 6) && (B >= 2 && B <= 6) && (N1 * N3 * N5 == 0) && (N3 * N5 * N7 == 0);
}

// Zhang-Suen细化算法实现
vector<vector<int>> MeshCommonArg::zhangSuenThinning(const vector<vector<int>>& inputImage)
{
    vector<vector<int>> image = inputImage;
    bool changed;
    do {
        changed = false;
        vector<vector<int>> tempImage = image;
        for (int i = 0; i < image.size(); ++i) {
            for (int j = 0; j < image[0].size(); ++j) {
                if (shouldDelete(tempImage, i, j,true)) {
                    image[i][j] = 0;
                    changed = true;
                }
            }
        }
        if(changed)
        {
            changed = false;
            for (int i = 0; i < image.size(); ++i) {
                for (int j = 0; j < image[0].size(); ++j) {
                    if (shouldDelete(tempImage, i, j,false)) {
                        image[i][j] = 0;
                        changed = true;
                    }
                }
            }
        }

    } while (changed);

    return image;
}

