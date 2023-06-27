#ifndef H_DELAUNAY
#define H_DELAUNAY

#include "Delaunay/include/vector2.h"
#include "Delaunay/include/edge.h"
#include "Delaunay/include/triangle.h"

#include <vector>
#include <algorithm>

namespace dt {

template<typename T>
class Delaunay
{
	using Type = T;
	using VertexType = Vector2<Type>;
	using EdgeType = Edge<Type>;
	using TriangleType = Triangle<Type>;

	static_assert(std::is_floating_point<Delaunay<T>::Type>::value,
		"Type must be floating-point");

	std::vector<TriangleType> _triangles;
	std::vector<EdgeType> _edges;
	std::vector<VertexType> _vertices;

public:

	Delaunay() = default;
	Delaunay(const Delaunay&) = delete;
	Delaunay(Delaunay&&) = delete;

    const std::vector<TriangleType>& triangulate(const std::vector<VertexType> &vertices,const std::vector<VertexType> &verticesTrig)
    {
        // Store the vertices locally
        _vertices = vertices;

        // Determinate the super triangle
        T minX = vertices[0].x;
        T minY = vertices[0].y;
        T maxX = minX;
        T maxY = minY;

        for(std::size_t i = 0; i < vertices.size(); ++i)
        {
            if (vertices[i].x < minX) minX = vertices[i].x;
            if (vertices[i].y < minY) minY = vertices[i].y;
            if (vertices[i].x > maxX) maxX = vertices[i].x;
            if (vertices[i].y > maxY) maxY = vertices[i].y;
        }

        const T dx = maxX - minX;
        const T dy = maxY - minY;
        const T deltaMax = std::max(dx, dy);
        const T midx = (minX + maxX) / 2;
        const T midy = (minY + maxY) / 2;

       // const VertexType p1(midx - 200 * deltaMax, midy - deltaMax);
       // const VertexType p2(midx, midy + 200 * deltaMax);
       // const VertexType p3(midx + 200 * deltaMax, midy - deltaMax);

         const VertexType& p1 = verticesTrig[0];  //此处不能内部创建，创建的值传递不出去？？
         const VertexType& p2 = verticesTrig[1];
         const VertexType& p3 = verticesTrig[2];

        // VertexType p1(verticesTrig[0].x,verticesTrig[0].y);
        // VertexType p2(verticesTrig[1].x,verticesTrig[1].y);
       //  VertexType p3(verticesTrig[2].x,verticesTrig[2].y);

        // Create a list of triangles, and add the supertriangle in it
        _triangles.push_back(TriangleType(p1, p2, p3));

        for(auto p = begin(vertices); p != end(vertices); p++)
        {
            std::vector<EdgeType> polygon;
            for(auto & t : _triangles)
            {
                /*
                bool is2 = t.circumCircleContains2(*p);
                bool is1 = t.circumCircleContains(*p);
                bool is3 = t.circumCircleContains3(*p);
                if( (is1 && is2 && is3) || (!is1 && !is2 && !is3) )
                {
                    is1 = is1;
                }
                else
                {
                    is1 = is1;

                }
                */
                if(t.circumCircleContains2(*p))
                //if(t.circumCircleContains(*p)) //这个函数计算会偶发性bug，遇到过一次，需要再验证
                {
                    t.isBad = true;
                    polygon.push_back(Edge<T>{*t.a, *t.b});
                    polygon.push_back(Edge<T>{*t.b, *t.c});
                    polygon.push_back(Edge<T>{*t.c, *t.a});
                }

            }

            /*
            _triangles.erase(std::remove_if(begin(_triangles), end(_triangles), [](TriangleType &t){
                return t.isBad;
            }), end(_triangles));
            */
            for(auto itr=_triangles.begin();itr!=_triangles.end();)
            {
                if(itr->isBad)
                {
                    itr = _triangles.erase(itr);
                }
                else
                {
                    itr++;
                }
            }



            for(auto e1 = begin(polygon); e1 != end(polygon); ++e1)
            {
                for(auto e2 = e1 + 1; e2 != end(polygon); ++e2)
                {
                    if(almost_equalEdg(*e1, *e2))
                    //if(*e1 == *e2)
                    {

                        e1->isBad = true;
                        e2->isBad = true;
                    }
                }
            }


/*
            polygon.erase(std::remove_if(begin(polygon), end(polygon), [](EdgeType &e){
                return e.isBad;
            }), end(polygon));
            */

            for(auto itr=polygon.begin();itr!=polygon.end();)
            {
                if(itr->isBad)
                {
                    itr = polygon.erase(itr);
                }
                else
                {
                    itr++;
                }
            }


            for(const auto e : polygon)
                _triangles.push_back(TriangleType(*e.v, *e.w, *p));

        }
/*
        _triangles.erase(std::remove_if(begin(_triangles), end(_triangles), [p1, p2, p3](TriangleType &t){
            return t.containsVertex(p1) || t.containsVertex(p2) || t.containsVertex(p3);
        }), end(_triangles));
*/
        for(const auto t : _triangles)
        {
            _edges.push_back(Edge<T>{*t.a, *t.b});
            _edges.push_back(Edge<T>{*t.b, *t.c});
            _edges.push_back(Edge<T>{*t.c, *t.a});
        }

        return _triangles;
    }
    const std::vector<TriangleType>& getTriangles() const
    {
        return _triangles;
    }
    const std::vector<EdgeType>& getEdges() const
    {
        return _edges;
    }
    const std::vector<VertexType>& getVertices() const
    {
        return _vertices;
    }

	Delaunay& operator=(const Delaunay&) = delete;
	Delaunay& operator=(Delaunay&&) = delete;
};

} // namespace dt

#endif
