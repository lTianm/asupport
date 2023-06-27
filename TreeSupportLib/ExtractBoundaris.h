#pragma once
/*
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif
*/
#include <OpenMesh/Core/Mesh/PolyMesh_ArrayKernelT.hh>
#include <OpenMesh/Core/IO/MeshIO.hh>
#include"Utils/clipper.hpp"
//#include "point.h"
#include "AutoPlaceMain.h"
#include "Utils/CustomUtils.h"

using namespace  BotRectCoverLib_ClipperLib;
constexpr int precision = 3;
constexpr int image_width = 10240;
constexpr int image_height = 10240;

using Mesh = OpenMesh::PolyMesh_ArrayKernelT<>;
using MPoint = Mesh::Point;
using Boundary = std::vector<MPoint>;

class CmpVec2
{
public:

    explicit CmpVec2(float _eps = FLT_MIN) : eps_(_eps) {}

	bool operator()(const OpenMesh::Vec3f& _v0, const OpenMesh::Vec3f& _v1) const
	{
		if (fabs(_v0[0] - _v1[0]) <= eps_)
		{
			if (fabs(_v0[1] - _v1[1]) <= eps_)
			{
				return (_v0[2] < _v1[2] - eps_);
			}
			else return (_v0[1] < _v1[1] - eps_);
		}
		else return (_v0[0] < _v1[0] - eps_);
	}

private:
	float eps_;
};

class ExtracpBound
{
public:
	Mesh convertTrianglesToMesh(const A_P::Model& model)
	{
		Mesh outputMesh;
		std::vector<OpenMesh::VertexHandle> vertexHandles;
        std::map<OpenMesh::Vec3f, OpenMesh::VertexHandle, CmpVec2> vertexHandleMap;
        std::map<OpenMesh::Vec3f, OpenMesh::VertexHandle, CmpVec2>::iterator vertexHandleMapIterator;
		for (auto const& triangle : model.triangles)
		{
			vertexHandles.clear();
			for (size_t i = 0; i < 3; i++)
			{
				const auto& vertex = triangle.p[i];
				OpenMesh::Vec3f point(vertex.x, vertex.y, vertex.z);
				if ((vertexHandleMapIterator = vertexHandleMap.find(point)) == vertexHandleMap.end())
				{
					vertexHandles.push_back(outputMesh.add_vertex(point));
					vertexHandleMap[point] = vertexHandles.back();
				}
				else
				{
					vertexHandles.push_back(vertexHandleMapIterator->second);
				}
			}
			if (vertexHandles[0] != vertexHandles[1] && vertexHandles[0] != vertexHandles[2] && vertexHandles[1] != vertexHandles[2])
			{
				outputMesh.add_face(vertexHandles);
			}
		}
		return std::move(outputMesh);
	}

	/*
	Mesh convertTrianglesToMesh(const A_P::Model& model)
	{
		Mesh outmesh;
		//inTriangles
		typedef std::vector<OpenMesh::VertexHandle> VHandles;
		VHandles                    vhandles;
		OpenMesh::Vec3f             v, n;
        std::map<OpenMesh::Vec3f, OpenMesh::VertexHandle, CmpVec2>  vMap;
        std::map<OpenMesh::Vec3f, OpenMesh::VertexHandle, CmpVec2>::iterator vMapIt;
		// read triangles
		for (auto const & trig : model.triangles)
		{
			vhandles.clear();
			// triangle's vertices
			for (int i = 0; i < 3; ++i)
			{
				A_P::Point3 P = trig.p[i];

				v[0] = P.x;
				v[1] = P.y;
				v[2] = P.z;
				// has vector been referenced before?
				vMapIt = vMap.find(v);
				if (vMapIt == vMap.end())
				{
					// No : add vertex and remember idx/vector mapping
					OpenMesh::VertexHandle handle = outmesh.add_vertex(v);
					vhandles.push_back(handle);
					vMap[v] = handle;
				}
				else {
					// Yes : get index from map
					vhandles.push_back(vMapIt->second);
				}
			}


			// Add face only if it is not degenerated
			if ((vhandles[0] != vhandles[1]) &&
				(vhandles[0] != vhandles[2]) &&
				(vhandles[1] != vhandles[2])) {
				OpenMesh::FaceHandle fh = outmesh.add_face(vhandles);
			}
		}
		return outmesh;
	}
	*/

    bool preprocess_mesh(const A_P::Model& model,Mesh&  mesh) //去除朝上的面片，这样可以得到垂直向下的轮廓线
	{
       // start_timer();
        mesh = convertTrianglesToMesh(model);
        //end_timer("preprocess_mesh==000");
       // start_timer();
		mesh.request_vertex_status();
		mesh.request_halfedge_status();
		mesh.request_edge_status();
		mesh.request_face_status();
		const MPoint standard_normal(0, 0, 1);
		//for (auto f_it = mesh.faces_begin(); f_it != mesh.faces_end(); f_it++)
        int cnt = mesh.n_faces();

		for(auto f:mesh.faces())
			if (mesh.calc_normal(f).dot(standard_normal) <= 0)
				mesh.delete_face(f);
        //end_timer("preprocess_mesh==111");
        //start_timer();
        mesh.garbage_collection();
        //end_timer("preprocess_mesh==222");
        return true;
	}

	void extract_boundaries(Mesh& mesh, std::vector<Boundary>& boundaries)
	{
		for (auto he_it = mesh.halfedges_begin(); he_it != mesh.halfedges_end(); he_it++)
			if (he_it->is_boundary() && !mesh.status(*he_it).locked())
			{
				Boundary boundary;
				Mesh::HalfedgeHandle heh_init = *he_it;
				Mesh::HalfedgeHandle heh_curr = *he_it;
				do
				{
					mesh.status(heh_curr).set_locked(true);
					boundary.push_back(mesh.point(mesh.from_vertex_handle(heh_curr)));
					heh_curr = mesh.next_halfedge_handle(heh_curr);
				} while (heh_curr != heh_init);
				boundaries.push_back(std::move(boundary));
			}
	}

    BotRectCoverLib_ClipperLib::Paths merge_boundaries(std::vector<Boundary>& boundaries)
	{
        BotRectCoverLib_ClipperLib::Paths paths;
		const double scale = std::pow(10, precision);
		for (const auto& boundary : boundaries)
		{
            BotRectCoverLib_ClipperLib::Path path;
			for (const auto& point : boundary)
                path.push_back(BotRectCoverLib_ClipperLib::IntPoint(static_cast<BotRectCoverLib_ClipperLib::cInt>(point[0] * scale), static_cast<BotRectCoverLib_ClipperLib::cInt>(point[1] * scale)));
			paths.push_back(std::move(path));
		}
        BotRectCoverLib_ClipperLib::SimplifyPolygons(paths, BotRectCoverLib_ClipperLib::PolyFillType::pftNonZero);
        BotRectCoverLib_ClipperLib::CleanPolygons(paths); //????
        BotRectCoverLib_ClipperLib::Paths lastPaths;
        for (auto& path : paths)
            if (path.size() > 2) lastPaths.push_back(path);
        return lastPaths;
	}

    BotRectCoverLib_ClipperLib::Paths process_mesh(const A_P::Model& model)
	{
		Mesh mesh;
		//auto start = std::chrono::steady_clock::now();
        preprocess_mesh(model,mesh);
		std::vector<Boundary> boundaries;
		extract_boundaries(mesh, boundaries);
		return merge_boundaries(boundaries);
	}
};
