#include "EmbreeInterface.h"

#include <bvh/single_ray_traverser.hpp>
#include <bvh/primitive_intersectors.hpp>
#include <QList>
#include "Mesh/meshDef.h"
#include "Mesh/math3dhelper.h"
#include "omp.h"
#include "Utils/CustomUtils.h"

bool EmbreeInterface::_isHitFront = true;
void EmbreeInterface::build(const QList<GeomTriangle> &triList)
{
    /*
	// update triangles
	_triangles.clear();
    for(auto itr:triList)
	{
		std::vector<Vector3> vertices;
        for(int i=0;i<3;i++)
        {
            vertices.emplace_back( itr.vertex[i][0], itr.vertex[i][1], itr.vertex[i][2]);
        }
		_triangles.emplace_back(vertices[0], vertices[1], vertices[2]);
	}
	// update builder
	auto [bboxes, centers] = bvh::compute_bounding_boxes_and_centers(_triangles.data(), _triangles.size());
	auto global_bbox = bvh::compute_bounding_boxes_union(bboxes.get(), _triangles.size());
	_builder.build(global_bbox, bboxes.get(), centers.get(), _triangles.size());


    */
}
    /*
// 全局变量：统计 BVH 构建的任务总数/完成数
std::atomic<int> totalTasks = 0;
std::atomic<int> completedTasks = 0;

// 任务调度回调（替代 Embree 内部线程池）
void embreeTaskSchedulerCallback(RTCDevice device, RTCThreadTask* task, void* userPtr) {
    // task->run: 待执行的 BVH 构建任务
    // task->cancel: 任务取消标记
    totalTasks++;
    // 用 Qt 线程池/自定义线程执行任务（异步）
    std::thread([task]() {
        task->run(task->arg); // 执行 BVH 构建子任务
        completedTasks++;
        // 计算进度（需在主线程更新 UI，Qt 需用信号槽）
        float progress = (float)completedTasks / totalTasks * 100;
        qDebug() << "BVH 构建进度: " << progress << "%";
    }).detach();
}
*/

//mesh 中的面片id  与 射线求交库中的faceindex 是 一致的数值
void EmbreeInterface::build(const MyMesh &mesh,std::function<bool()> isStopFun)
{


    if(device==nullptr)
    {
        device = rtcNewDevice(NULL);

    }
    if(scene == nullptr)
    {
        scene = rtcNewScene(device);

    }

    // update triangles
    _triangles.clear();
    _verticeVec.clear();
    _triIndexToFaceHandlerMap.clear();
    //_triangles.resize(mesh.n_faces());
    //_verticeVec.resize(mesh.n_vertices());

    RTCGeometry geom = rtcNewGeometry(device, RTC_GEOMETRY_TYPE_TRIANGLE);
    int vertNum = mesh.n_vertices();
    int faceNum =  mesh.n_faces();
    //Vertex* vertices = (Vertex*) rtcSetNewGeometryBuffer(geom, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, sizeof(Vertex), vertNum);
    //Triangle* triangles = (Triangle*) rtcSetNewGeometryBuffer(geom, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, sizeof(Triangle), faceNum);
    m_verticesPtr = (Vertex*) rtcSetNewGeometryBuffer(geom, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, sizeof(Vertex), vertNum);
    m_trianglesPtr = (Triangle*) rtcSetNewGeometryBuffer(geom, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, sizeof(Triangle), faceNum);

    std::mutex mutex;
    start_timer();
    #pragma omp parallel for num_threads(2) schedule(dynamic,30000)
    for ( int i = 0; i < vertNum; i++)
    {
        if(isStopFun != NULL && isStopFun())
        {
            continue;
        }
        OpenMesh::VertexHandle vert = mesh.vertex_handle(i);
        Traits::Point p = mesh.point(vert);
        #pragma omp critical(noConcurrentArea)
        {
            //_verticeVec[i] = p;
            m_verticesPtr[i].x = p[0];
            m_verticesPtr[i].y = p[1];
            m_verticesPtr[i].z = p[2];
        }

    }
    end_timer("EmbreeInterface::vert set");
#pragma omp parallel for num_threads(2) schedule(dynamic,30000)
    for ( int i = 0; i < (int)mesh.n_faces(); i++) //mesh 中的面片id  与 射线求交库中的faceindex 是 一致的数值
    {

        if(isStopFun != NULL && isStopFun())
        {
            continue;
        }
        auto f_h = mesh.face_handle(i);
        //std::vector<int> faceVertV;
        int cnt = 0;
        for (auto v_h : mesh.fv_range(f_h))
        {
            int vertId = v_h.idx();
            //faceVertV.emplace_back(vertId);
            if(cnt==0)
            {
                m_trianglesPtr[i].v0 = vertId;
                //_triangles[i].v0 = vertId;
            }
            else if(cnt==1)
            {
                m_trianglesPtr[i].v1 = vertId;
                 //_triangles[i].v1 = vertId;
            }
            else if(cnt==2)
            {
                m_trianglesPtr[i].v2 = vertId;
                  //_triangles[i].v2 = vertId;
            }
            cnt++;
        }
        //triangles[i].v0 = faceVertV[0];
        //triangles[i].v1 = faceVertV[1];
        //triangles[i].v2 = faceVertV[2];
        //std::lock_guard<std::mutex> locker(mutex);
        //_triangles[i] = {faceVertV[0], faceVertV[1], faceVertV[2]};
        #pragma omp critical(noConcurrentArea)
        {
            //这个变量用不到了
            //_triIndexToFaceHandlerMap[i] = f_h; //_triIndexToFaceHandlerMap 并发状态下，仍旧保持着  _triangles[i] 对应的faceid 是 i. BVH 中的faceindex 就是mesh的faceid
        }
    }
    /*
    //float* vertices = (float*)rtcSetNewGeometryBuffer(geom, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, 3 * sizeof(float), 3);
    //unsigned* indices = (unsigned*)rtcSetNewGeometryBuffer(geom, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, 3 * sizeof(unsigned), 1);
            vertices[0] = 0.f -t ; vertices[1] = 0.f+t ; vertices[2] = 0.f+2*t ;
            vertices[3] = 1.f+t ; vertices[4] = 0.f-t ; vertices[5] = 0.f+2*t ;
            vertices[6] = 0.f+t ; vertices[7] = 1.f+t ; vertices[8] = 0.f-2*t ;
    vertices[0] = 0.f ; vertices[1] = 0.f ; vertices[2] = 1.f ;
    vertices[3] = 0.f; vertices[4] = 1.f; vertices[5] = 0.f;
    vertices[6] = 1.f ; vertices[7] = 0.f ; vertices[8] = 0.f ;
    indices[0] = 0; indices[1] = 1; indices[2] = 2;
*/
   end_timer("EmbreeInterface::build set geodata  time=======");


   //rtcSetSceneBuildQuality(scene, RTC_BUILD_QUALITY_LOW); //优化内存时尝试写的代码，应该不需要这样设置，对比没有明显的内存变化。





/*
   // 初始化时设置任务调度回调  embree4 才有
   //rtcSetDeviceTaskSchedulerFunction(device, embreeTaskSchedulerCallback, NULL);

   // 2. 设置自定义任务调度函数（替代 Embree4 的 RTCThreadTask 逻辑）
   rtcSetDeviceLaunchFunction(device, NULL);  //embree3 》 3.5 版本以后的才有，极早期的embree3 无任务回调接口。

       rtcSetLaunchFunction(NULL);
*/

    rtcCommitGeometry(geom);
    rtcAttachGeometry(scene, geom);
    rtcReleaseGeometry(geom);
    rtcCommitScene(scene);
    end_timer("EmbreeInterface::build commit scene  time=======");
#ifdef USE_EMBREE4
#else
    rtcInitIntersectContext(&m_context);
#endif
}
//射线是否射中模型上指定的面片区域
bool EmbreeInterface:: intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<int>& faceArea,bool& isHitFront)
{
    QVector3D ray_origin2 = ray_origin;
    QVector3D ray_direction2 = ray_direction.normalized();
    QVector3D intersect_pt2;
    size_t intersect_id2;
    while(true)
    {
        bool res = intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2);
        if(!res)
        {
            return false;
        }
        else
        {
            int triIndex = (int)intersect_id2;
            if(faceArea.size() ==0)
            {
                intersect_id = intersect_id2;
                intersect_pt = intersect_pt2;
               return true;
            }
            else
            {
                if(std::binary_search(faceArea.begin(),faceArea.end(),triIndex)) //二分查找到了
                {
                    intersect_id = intersect_id2;
                    intersect_pt = intersect_pt2;
                    return  true;
                }
                else
                {
                    //ray_origin2 = intersect_pt2 + 1e-4*ray_direction2; //1e-4 的偏差是否精度上足够，又是否有必要？？？
                    ray_origin2 = Math3DHelper::slightDirAddCacul(intersect_pt2,intersect_pt2,ray_direction2,1e-4);
                }
            }
        }
    }
    return false;
}

bool EmbreeInterface:: intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, float enableLen,std::vector<std::tuple<bool,int,QVector3D>>& faceAreaInserct)
{
    QVector3D ray_origin2 = ray_origin;
    QVector3D ray_direction2 = ray_direction.normalized();
    QVector3D intersect_pt2;
    size_t intersect_id2;
    bool isFront = true;
    while(true)
    {
        bool res = intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2,isFront);
        if(!res)
        {
            break;
        }
        else
        {
            float dis = Math3DHelper::distance(ray_origin,intersect_pt2);
            if(dis >= enableLen)
                break;
            faceAreaInserct.emplace_back(isFront,intersect_id2,intersect_pt2);
           // ray_origin2 = intersect_pt2 + 1e-5*ray_direction2;
            //double scale = 1e-5;  //0.00001f;
            /* //float 加法，一个数值可能加上一个微小量后数值不会改变，这个微小量小于该数值的 步长/2，下列a,b,c都是步长
            float a = std::abs(std::nextafterf(ray_origin2[0], INFINITY) - ray_origin2[0]);
            float b = std::abs(std::nextafterf(ray_origin2[1], INFINITY) - ray_origin2[1]);
            float c = std::abs(std::nextafterf(ray_origin2[2], INFINITY) - ray_origin2[2]);
            float stepFloat = std::max(a, b );
            stepFloat = std::max(stepFloat, c);
            stepFloat = std::max(stepFloat/2, scale);
            stepFloat *= 1.1f;
            */
           // OpenMesh::Vec3d intersect_pt2_3d = {intersect_pt2[0],intersect_pt2[1],intersect_pt2[2]}; //转成double类型计算，计算结果再转回float，但这种转换会导致数据截断，仍旧存收数值步长原理进行截断，所以仍旧可能数值做完加法后没有改变
            //OpenMesh::Vec3d ray_origin2_3d = {ray_origin2[0],ray_origin2[1],ray_origin2[2]};
            //ray_origin2_3d = intersect_pt2_3d + scale * ray_direction2_3d;
            //ray_origin2 = {(float)ray_origin2_3d[0],(float)ray_origin2_3d[1],(float)ray_origin2_3d[2]};
            ray_origin2 = Math3DHelper::slightDirAddCacul(intersect_pt2,intersect_pt2,ray_direction2);

        }
    }
    if(faceAreaInserct.size() >0)
        return true;
    return false;
}
bool EmbreeInterface:: intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, std::vector<int>& faceAreaInserct)
{
    QVector3D ray_origin2 = ray_origin;
    QVector3D ray_direction2 = ray_direction.normalized();
    QVector3D intersect_pt2;
    size_t intersect_id2;
    while(true)
    {
        bool res = intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2);
        if(!res)
        {
            break;
        }
        else
        {
            faceAreaInserct.push_back(intersect_id2);
            //ray_origin2 = intersect_pt2 + 1e-4*ray_direction2;
            ray_origin2 = Math3DHelper::slightDirAddCacul(intersect_pt2,intersect_pt2,ray_direction2,1e-4);
        }
    }
    if(faceAreaInserct.size() >0)
        return true;
    return false;
}

//射线是否射中模型上指定的面片区域
bool EmbreeInterface:: intersect(MyMesh& mesh, const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,int faceAreaFlag,bool& isHitFront,int flag)
{
    QVector3D ray_origin2 = ray_origin;
    QVector3D ray_direction2 = ray_direction.normalized();
    QVector3D intersect_pt2;
    size_t intersect_id2;
/*  //一千万次射线求交，目前debug release 状态下耗时 1.5秒，达不到网上说的 20毫秒的性能，需要优先优化这个射线求交性能才适合去做 扩张过滤的优化。
    start_timer();
    for(int i=0;i<10000000;i++)
    {
        bool res = intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2);
    }
    end_timer("zyl intersect 10000000 ");
*/


    while(true)
    {
        bool res = intersect(ray_origin2,ray_direction2,intersect_id2,intersect_pt2,flag);
        if(!res)
        {
            return false;
        }
        else
        {
            int triIndex = (int)intersect_id2;
            if(faceAreaFlag == -1)
            {
                intersect_id = intersect_id2;
                intersect_pt = intersect_pt2;
                return true;
            }
            else
            {
                int faceFlag = mesh.texture_index(OpenMesh::FaceHandle(triIndex));
                //if(std::binary_search(faceArea.begin(),faceArea.end(),triIndex)) //二分查找到了
                if(faceFlag == faceAreaFlag)
                {
                    intersect_id = intersect_id2;
                    intersect_pt = intersect_pt2;
                    return  true;
                }
                else
                {
                    //ray_origin2 = intersect_pt2 + 1e-4*ray_direction2; //1e-4 的偏差是否精度上足够，又是否有必要？？？
                    ray_origin2 = Math3DHelper::slightDirAddCacul(intersect_pt2,intersect_pt2,ray_direction2,1e-4);
                }
            }
        }
    }
    return false;
}

bool EmbreeInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,int flag)
{
    static int singleIntersectCnt = 0;
    if(flag == 1)
        singleIntersectCnt++;
    if(singleIntersectCnt%10000 == 0 && flag==1)
    {
        std::cout<<"zyl singleIntersectCnt flag==1" << singleIntersectCnt <<std::endl;
    }
#ifdef USE_EMBREE4
    /*  豆包的 embree4 的 示例
    // 初始化 RTCRayHit 结构体（光线+相交结果）
    RTCRayHit rayhit;
    // 1. 初始化光线部分（RTCRay，输入参数）
    RTCRay& ray = rayhit.ray;
    ray.org_x = 0.5f; ray.org_y = 0.5f; ray.org_z = -1.0f; // 光线原点 (0.5, 0.5, -1.0)
    ray.dir_x = 0.0f; ray.dir_y = 0.0f; ray.dir_z = 1.0f;  // 光线方向（沿 z 轴正方向）
    ray.tnear = 0.0f;                                      // 近裁剪距离
    ray.tfar = 10.0f;                                      // 远裁剪距离（命中后更新为交点距离）
    ray.time = 0.0f;                                       // 时间参数（静态场景设为 0）
    ray.mask = 0xFFFFFFFF;                                 // 光线掩码（不过滤任何图元）
    ray.id = 0;                                            // 光线ID（自定义标识）
    // 2. 初始化相交结果部分（RTCHit，输出参数，先置为无效状态）
    RTCHit& hit = rayhit.hit;
    hit.geomID = RTC_INVALID_GEOMETRY_ID;                  // 无效几何ID，表示初始未命中
    hit.primID = 0xFFFFFFFF;                 // 无效图元ID  RTC_INVALID_PRIMITIVE_ID embree4 中无此值，用 0xFFFFFFFF 代替
    hit.instID[0] = RTC_INVALID_GEOMETRY_ID;                  // 无效实例ID   RTC_INVALID_GEOMETRY_ID embree4 中无此值，用 0xFFFFFFFF 代替
    */

    //////
    struct RTCRayHit rayhit;
    rayhit.ray.org_x =  ray_origin[0];
    rayhit.ray.org_y = ray_origin[1];
    rayhit.ray.org_z = ray_origin[2];
    rayhit.ray.dir_x = ray_direction[0];
    rayhit.ray.dir_y = ray_direction[1];
    rayhit.ray.dir_z = ray_direction[2];
    rayhit.ray.tnear = 0;
    rayhit.ray.tfar = std::numeric_limits<float>::infinity();
    rayhit.ray.mask = 0;
    rayhit.ray.flags = 0;
    rayhit.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    rayhit.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;

    rayhit.hit.primID = 0xFFFFFFFF;

    rayhit.ray.time = 0.0f;
    rayhit.ray.mask = 0xFFFFFFFF;
    rayhit.ray.id = 0;
    rayhit.ray.tnear = 0.0f;
    rayhit.ray.tfar = std::numeric_limits<float>::infinity();


    // 1. 声明并初始化 RTCIntersectArguments
    RTCIntersectArguments args;
    rtcInitIntersectArguments(&args); // 初始化默认配置
    // 2. 自定义配置（示例：设置掩码过滤）
    //args.mask = 0xFFFFFFFF; // 与光线掩码一致，不过滤任何图元
    // 其他配置：如绑定自定义过滤回调函数（可选）
    // args.filter = customFilterFunction;
    // 若无需自定义配置，直接使用 nullptr 即可
     //rtcIntersect1(scene, &rayhit, &args);

     rtcIntersect1(scene, &rayhit, nullptr);
     if (rayhit.hit.geomID != RTC_INVALID_GEOMETRY_ID)
     {
         intersect_id = rayhit.hit.primID;
         intersect_pt = ray_origin + rayhit.ray.tfar * ray_direction;
         return true;
         //cout << "光线与几何体发生碰撞了，几何体ID是： " << rayhit.hit.geomID  << " 发射碰撞的距离=" << rayhit.ray.tfar << endl;
     }
     else
     {

     }

#else
    //RTCIntersectContext context;
    //rtcInitIntersectContext(&context);
    struct RTCRayHit rayhit;
    rayhit.ray.org_x =  ray_origin[0];
    rayhit.ray.org_y = ray_origin[1];
    rayhit.ray.org_z = ray_origin[2];
    rayhit.ray.dir_x = ray_direction[0];
    rayhit.ray.dir_y = ray_direction[1];
    rayhit.ray.dir_z = ray_direction[2];
    rayhit.ray.tnear = 0;
    rayhit.ray.tfar = std::numeric_limits<float>::infinity();
    rayhit.ray.mask = 0;
    rayhit.ray.flags = 0;
    rayhit.hit.geomID = RTC_INVALID_GEOMETRY_ID;
    rayhit.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
    rtcIntersect1(scene, &m_context, &rayhit);
    if (rayhit.hit.geomID != RTC_INVALID_GEOMETRY_ID)
    {
        intersect_id = rayhit.hit.primID;
        intersect_pt = ray_origin + rayhit.ray.tfar * ray_direction;
        return true;
        //cout << "光线与几何体发生碰撞了，几何体ID是： " << rayhit.hit.geomID  << " 发射碰撞的距离=" << rayhit.ray.tfar << endl;
    }
    else
    {

    }
#endif






    return false;
}
//此处存在风险，先射中模型面片背面，再穿出射中正面，但是ray_origin 距离第一个射中的点距离有足够长，此处需要考虑增加误差控制。
bool EmbreeInterface::intersectFront(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt)
{
    bool isHitFront = false;
    bool isHit = intersect(ray_origin, ray_direction,intersect_id, intersect_pt,isHitFront);
    if(isHit)
    {
        if(isHitFront)
            return true;
        else
        {
            QVector3D ray_originNext = intersect_pt + ray_direction*1e-3;
            bool isHit2 = intersect(ray_originNext, ray_direction,intersect_id, intersect_pt,isHitFront);
            if(isHitFront)
                return true;
        }
    }
    return false;
}
bool EmbreeInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront)
{
    bool res = intersect(ray_origin, ray_direction, intersect_id, intersect_pt);
    if(res)
    {
        /*
        int v0 = _triangles[intersect_id].v0;
        int v1 = _triangles[intersect_id].v1;
        int v2 = _triangles[intersect_id].v2;
        QVector3D qp0( _verticeVec[v0][0],_verticeVec[v0][1],_verticeVec[v0][2]);
        QVector3D qp1( _verticeVec[v1][0],_verticeVec[v1][1],_verticeVec[v1][2]);
        QVector3D qp2( _verticeVec[v2][0],_verticeVec[v2][1],_verticeVec[v2][2]);
        */
        int v0 = m_trianglesPtr[intersect_id].v0;
        int v1 = m_trianglesPtr[intersect_id].v1;
        int v2 = m_trianglesPtr[intersect_id].v2;
        QVector3D qp0( m_verticesPtr[v0].x,m_verticesPtr[v0].y,m_verticesPtr[v0].z);
        QVector3D qp1( m_verticesPtr[v1].x,m_verticesPtr[v1].y,m_verticesPtr[v1].z);
        QVector3D qp2( m_verticesPtr[v2].x,m_verticesPtr[v2].y,m_verticesPtr[v2].z);
        QVector3D normal = Math3DHelper::getNormal(qp0,qp1,qp2);
        if(Math3DHelper::dotProduct(normal,ray_direction) < 0)
        {
            isHitFront = true;
        }
        else
        {
            isHitFront = false;
        }
    }
    return res;
}

bool EmbreeInterface::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, QVector3D &intersect_pt,bool& isHitFront)
{
	size_t intersect_id;
    bool res = intersect(ray_origin, ray_direction, intersect_id, intersect_pt);
    if(res)
    {
        /*
        int v0 = _triangles[intersect_id].v0;
        int v1 = _triangles[intersect_id].v1;
        int v2 = _triangles[intersect_id].v2;
        QVector3D qp0( _verticeVec[v0][0],_verticeVec[v0][1],_verticeVec[v0][2]);
        QVector3D qp1( _verticeVec[v1][0],_verticeVec[v1][1],_verticeVec[v1][2]);
        QVector3D qp2( _verticeVec[v2][0],_verticeVec[v2][1],_verticeVec[v2][2]);
        */
        int v0 = m_trianglesPtr[intersect_id].v0;
        int v1 = m_trianglesPtr[intersect_id].v1;
        int v2 = m_trianglesPtr[intersect_id].v2;
        QVector3D qp0( m_verticesPtr[v0].x,m_verticesPtr[v0].y,m_verticesPtr[v0].z);
        QVector3D qp1( m_verticesPtr[v1].x,m_verticesPtr[v1].y,m_verticesPtr[v1].z);
        QVector3D qp2( m_verticesPtr[v2].x,m_verticesPtr[v2].y,m_verticesPtr[v2].z);

        QVector3D normal = Math3DHelper::getNormal(qp0,qp1,qp2);
        if(Math3DHelper::dotProduct(normal,ray_direction) < 0)
        {
            isHitFront = true;
        }
        else
        {
            isHitFront = false;
        }
    }
    return res;

}

