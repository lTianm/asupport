#ifndef H_TRIANGLE
#define H_TRIANGLE

#include "Delaunay/include/numeric.h"
#include "Delaunay/include/vector2.h"
#include "Delaunay/include/edge.h"

namespace dt {

template<typename T>
struct Triangle
{
	using Type = T;
	using VertexType = Vector2<Type>;
	using EdgeType = Edge<Type>;

	Triangle() = default;
	Triangle(const Triangle&) = default;
	Triangle(Triangle&&) = default;
    Triangle(const VertexType &v1, const VertexType &v2, const VertexType &v3) :
        a(&v1), b(&v2), c(&v3), isBad(false){}

    bool containsVertex(const VertexType &v) const
    {
        return almost_equal(*a, v) || almost_equal(*b, v) || almost_equal(*c, v);
    }

    bool circumCircleContains(const VertexType &v) const
    {
        const T ab = a->norm2();
        const T cd = b->norm2();
        const T ef = c->norm2();

        const T ax = a->x;
        const T ay = a->y;
        const T bx = b->x;
        const T by = b->y;
        const T cx = c->x;
        const T cy = c->y;

        const T circum_x = (ab * (cy - by) + cd * (ay - cy) + ef * (by - ay)) / (ax * (cy - by) + bx * (ay - cy) + cx * (by - ay));
        const T circum_y = (ab * (cx - bx) + cd * (ax - cx) + ef * (bx - ax)) / (ay * (cx - bx) + by * (ax - cx) + cy * (bx - ax));

        const VertexType circum(circum_x / 2, circum_y / 2);
        const T circum_radius = a->dist2(circum);
        const T dist = v.dist2(circum);
        return dist <= circum_radius;
    }

bool circumCircleContains3(const VertexType &v) const
{
            const VertexType p0 = *a;
            const VertexType p1 = *b;
            const VertexType p2 = *c;
            double mid1x = (p1.x+p0.x)/2.;
            double mid1y = (p1.y+p0.y)/2.;
            double mid2x = (p2.x+p0.x)/2.;
            double mid2y = (p2.y+p0.y)/2.;
             double circlex = 0;
             double circley = 0;
            if(std::abs(p1.y-p0.y) <1e-15)
            {


                 if(std::abs(p2.y-p0.y) <1e-15)
                 {

                 }

                else
                {
                    circlex = mid1x;
                    double k2 = -(p2.x-p0.x)/(p2.y-p0.y);
                    double c2 = mid2y - k2*mid2x;
                    circley = k2*circlex +c2;

                }


            }
               else
            {
                if(std::abs(p2.y-p0.y) <1e-15)
                {
                    circlex = mid2x;
                    double k1 = -(p1.x-p0.x) / (p1.y-p0.y) ;
                    double c1 = mid1y - k1*mid1x;
                    circley = k1*circlex+c1;
                }
                else
                {
                    double k1 = -(p1.x-p0.x) / (p1.y-p0.y) ;
                    double k2 = -(p2.x-p0.x)/(p2.y-p0.y);


                    double c1 = mid1y - k1*mid1x;
                    double c2 = mid2y - k2*mid2x;
                     circlex = (c2-c1)/(k1-k2);
                     circley = k1*circlex+c1;



                }
            }

         double circleVdis = (v.x-circlex)*(v.x-circlex) + (v.y-circley)*(v.y-circley);
         double circleR = (p0.x-circlex)*(p0.x-circlex) + (p0.y-circley)*(p0.y-circley);

             return circleVdis <= circleR;
             //return true;
}

bool circumCircleContains2(const VertexType &v) const
{

    {
        const VertexType p0 = *a;
        const VertexType p1 = *b;
        const VertexType p2 = *c;
        const auto ax = p1.x - p0.x;
        const auto ay = p1.y - p0.y;
        const auto bx = p2.x - p0.x;
        const auto by = p2.y - p0.y;


      const auto m = p1.x * p1.x - p0.x * p0.x + p1.y * p1.y - p0.y * p0.y;
      const auto u = p2.x * p2.x - p0.x * p0.x + p2.y * p2.y - p0.y * p0.y;
      const auto s = 1. / (2. * (ax * by - ay * bx));

      VertexType circle;
      circle.x = ((p2.y - p0.y) * m + (p0.y - p1.y) * u) * s;
      circle.y = ((p0.x - p2.x) * m + (p1.x - p0.x) * u) * s;

      const auto dx = p0.x - circle.x;
      const auto dy = p0.y - circle.y;
      T radius = dx * dx + dy * dy;

      //const T circum_radius = a->dist2(circle);
      const T dist = v.dist2(circle);
      return (dist - radius) < 1e-15;
    }

}
bool circumCircleContains2_1(const VertexType &v) const
{

    {
        const VertexType p0 = *a;
        const VertexType p1 = *b;
        const VertexType p2 = *c;
        const auto ax = p1.x - p0.x;
        const auto ay = p1.y - p0.y;
        const auto bx = p2.x - p0.x;
        const auto by = p2.y - p0.y;


      const auto m = p1.x * p1.x - p0.x * p0.x + p1.y * p1.y - p0.y * p0.y;
      const auto u = p2.x * p2.x - p0.x * p0.x + p2.y * p2.y - p0.y * p0.y;
      //const auto s = 1. / (2. * (ax * by - ay * bx));

      VertexType circle;
      circle.x = ((p2.y - p0.y) * m + (p0.y - p1.y) * u)  / (2. * (ax * by - ay * bx));
      circle.y = ((p0.x - p2.x) * m + (p1.x - p0.x) * u)  / (2. * (ax * by - ay * bx));

      const auto dx = p0.x - circle.x;
      const auto dy = p0.y - circle.y;
      T radius = dx * dx + dy * dy;

      //const T circum_radius = a->dist2(circle);
      const T dist = v.dist2(circle);
      return (dist - radius) < 1e-20;
    }

}
    double judgePointLineRelation(const VertexType* lineP1, const VertexType* lineP2, const VertexType & point) const
    {
        double bb = (double)lineP1->x-(double)lineP2->x;
        double aa = -((double)lineP1->y-(double)lineP2->y);
        double cc = -( aa*(double)lineP1->x+bb*(double)lineP1->y );
        double res = aa*(double)point.x +bb*(double)point.y+cc;
        return res;

    }

    bool circumCircleContains4(const VertexType &v) const
    {
        VertexType centerP;
        centerP.x = (a->x+b->x +c->x)/3;
        centerP.y = (a->y+b->y +c->y)/3;
        double res1 = judgePointLineRelation(a,b, v);
        double res2 = judgePointLineRelation(a,b, centerP);

        double res3 = judgePointLineRelation(b,c, v);
        double res4 = judgePointLineRelation(b,c, centerP);

        double res5 = judgePointLineRelation(c,a, v);
        double res6 = judgePointLineRelation(c,a, centerP);

        double r1 = res1*res2;
        double r2 = res3*res4;
        double r3 = res5*res6;

        if(r1 <0 || r2<0 || r3<0)
        {
            return false;
        }
        if(r1==0 ||r2==0 ||r3==0)
        {
            return true;
        }
        return true;

    }




	Triangle &operator=(const Triangle&) = default;
	Triangle &operator=(Triangle&&) = default;
    bool operator ==(const Triangle &t) const
    {
        return	(*this->a == *t.a || *this->a == *t.b || *this->a == *t.c) &&
                (*this->b == *t.a || *this->b == *t.b || *this->b == *t.c) &&
                (*this->c == *t.a || *this->c == *t.b || *this->c == *t.c);
    }

	const VertexType *a;
	const VertexType *b;
	const VertexType *c;
	bool isBad = false;

	static_assert(std::is_floating_point<Triangle<T>::Type>::value,
		"Type must be floating-point");
};

template<typename T>
bool almost_equal(const Triangle<T> &t1, const Triangle<T> &t2)
{
	return	(almost_equal(*t1.a , *t2.a) || almost_equal(*t1.a , *t2.b) || almost_equal(*t1.a , *t2.c)) &&
			(almost_equal(*t1.b , *t2.a) || almost_equal(*t1.b , *t2.b) || almost_equal(*t1.b , *t2.c)) &&
			(almost_equal(*t1.c , *t2.a) || almost_equal(*t1.c , *t2.b) || almost_equal(*t1.c , *t2.c));
}

template struct Triangle<float>;
template struct Triangle<double>;

} // namespace dt

#endif
