#ifndef H_EDGE
#define H_EDGE

#include "Delaunay/include/vector2.h"

namespace dt {

template<typename T>
struct Edge
{
	using Type = T;
	using VertexType = Vector2<Type>;

	Edge() = default;
	Edge(const Edge&) = default;
	Edge(Edge&&) = default;
    Edge(const VertexType &v1, const VertexType &v2):
        v(&v1), w(&v2){}

	Edge &operator=(const Edge&) = default;
	Edge &operator=(Edge&&) = default;
    bool operator ==(const Edge &e) const
    {
       // return (*(this->v) == *e.v && *(this->w) == *e.w) ||
        //        (*(this->v) == *e.w && *(this->w) == *e.v);
       return almost_equalEdg(*this,e);
    }

	const VertexType *v;
	const VertexType *w;
	bool isBad = false;

	static_assert(std::is_floating_point<Edge<T>::Type>::value,
		"Type must be floating-point");
};

template<typename T>
bool
almost_equalEdg(const Edge<T> &e1, const Edge<T> &e2)
{
	return	(almost_equal(*e1.v, *e2.v) && almost_equal(*e1.w, *e2.w)) ||
			(almost_equal(*e1.v, *e2.w) && almost_equal(*e1.w, *e2.v));
}

template struct Edge<float>;
template struct Edge<double>;

} // namespace dt

#endif
