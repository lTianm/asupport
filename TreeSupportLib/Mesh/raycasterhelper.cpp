#include "raycasterhelper.h"

RayCasterHelper &RayCasterHelper::instance()
{
    static RayCasterHelper helper;
    return helper;
}

RayCasterHelper::RayCasterHelper()
{

}

bool RayCasterHelper::getFaceExp(const MyMesh &mesh,
                const OpenMesh::FaceHandle &face, FaceExp &exp)
{
    if(!face.is_valid()) return false;

    auto fNor = mesh.calc_face_normal(face); //这个是单位向量

    std::vector<OpenMesh::VertexHandle> vs;
    Math3DHelper::getVertex(mesh, face, vs); //面片的三个顶点
    if(vs.size() != 3) return false;

    OpenMesh::Vec3d p = mesh.point(vs[0]);

    exp.a = fNor[0]; //面片法向量存入 exp
    exp.b = fNor[1];
    exp.c = fNor[2];
    exp.d = -fNor[0] * p[0] - fNor[1] * p[1] - fNor[2] * p[2]; //点p向量 在面片法向量上的投影长度，取反向，可认为是个负值

    return true;
}

bool RayCasterHelper::getFaceExp(OpenMesh::Vec3d fNor,
                const OpenMesh::Vec3d pointOnFace, FaceExp &exp)
{

    OpenMesh::Vec3d fNorCeil = fNor.normalized();
    exp.a = fNorCeil[0]; //面片法向量存入 exp
    exp.b = fNorCeil[1];
    exp.c = fNorCeil[2];
    exp.d = -fNorCeil[0] * pointOnFace[0] - fNorCeil[1] * pointOnFace[1] - fNorCeil[2] * pointOnFace[2]; //点p向量 在面片法向量上的投影长度，取反向，可认为是个负值

    return true;
}

//根据比例计算，得到 光线方向nor，经过点p1的光线交 面face于 点 p2
bool RayCasterHelper::getCrossPointOnFace(
        const FaceExp &face, const OpenMesh::Vec3d &nor,
        const OpenMesh::Vec3d &p1,
        OpenMesh::Vec3d &p2)
{
    //光线向量在面片法向量上的投影距离
    double temp = face.a * nor[0] + face.b * nor[1] + face.c * nor[2];

    //-face.d 正值  (face.a * p1[0] + face.b * p1[1] + face.c * p1[2]) > -face.d  ,num 负值，
    //temp 是负数值，因为光线朝着面片下方，与面片法向量不在一侧方向，
    //此处num  = (p1,p2)在面片法向量上的投影距离 ，最终计算出p2 点
    double num = -face.d - (face.a * p1[0] + face.b * p1[1] + face.c * p1[2]);
    num /= temp; //比例为正值
    p2 = p1 + (num * nor);

    return true;
}

double RayCasterHelper::judgePointToFace(
        const FaceExp &face, const OpenMesh::Vec3d &pointOnface,
        const OpenMesh::Vec3d &judgePoint)
{

    double d = -(face.a*pointOnface[0]+face.b*pointOnface[1]+face.c*pointOnface[2]);
    double temp = face.a*judgePoint[0]+face.b*judgePoint[1]+face.c*judgePoint[2] +d;
    return temp;
}
