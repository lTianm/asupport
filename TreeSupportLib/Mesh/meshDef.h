#ifndef MESHDEF_H
#define MESHDEF_H

#include <OpenMesh/Core/Mesh/Handles.hh>
#include <OpenMesh/Core/Mesh/Traits.hh>
#include <OpenMesh/Core/IO/MeshIO.hh>   //增加属性 的头文件
#include <OpenMesh/Core/Mesh/TriMesh_ArrayKernelT.hh>
//#include <OpenMesh/Core/Mesh/TriMesh_VectorKernelT.hh>
/*
struct PolyTraits : public OpenMesh::DefaultTraits {
    typedef OpenMesh::Vec3f Point;
    typedef OpenMesh::Vec3f Normal;
    typedef OpenMesh::Vec4f Color;
};
typedef OpenMesh::TriMesh_ArrayKernelT<PolyTraits>  MyMesh;  //修改为 double
*/


#include <OpenMesh/Core/Mesh/Traits.hh>

struct Traits : public OpenMesh::DefaultTraits
{
    typedef OpenMesh::Vec3f Point;
    typedef OpenMesh::Vec3f Normal;
    typedef OpenMesh::Vec4f Color;
 //原先的

     //2G-->5G  mesh占用 2.3G
    VertexAttributes(OpenMesh::Attributes::Status| OpenMesh::Attributes::TextureIndex);
    HalfedgeAttributes(OpenMesh::Attributes::PrevHalfedge | OpenMesh::Attributes::Status| OpenMesh::Attributes::TextureIndex);
    EdgeAttributes(OpenMesh::Attributes::Status);
    FaceAttributes(OpenMesh::Attributes::Normal | OpenMesh::Attributes::Status | OpenMesh::Attributes::TextureIndex);

/*
    //2G-->4.8G  mesh占用 2.1G
    VertexAttributes(OpenMesh::Attributes::Status);
    EdgeAttributes(OpenMesh::Attributes::Status);
    FaceAttributes( OpenMesh::Attributes::Status | OpenMesh::Attributes::TextureIndex);
*/
    /*
    VertexAttributes(OpenMesh::Attributes::None);  // 3.8
    EdgeAttributes(OpenMesh::Attributes::None);
    FaceAttributes( OpenMesh::Attributes::None);
    */
};
typedef OpenMesh::TriMesh_ArrayKernel_GeneratorT<Traits>::Mesh  MyMesh;  //修改为 double
//typedef OpenMesh::TriMesh_VectorKernelT<Traits>::Mesh  MyMesh;  //修改为 double

#endif
