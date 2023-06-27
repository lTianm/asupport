#include <math.h>
#include <cmath>
#include <QVector3D>
class JSegment2Segment
{
public:
    ///theory based on:
    ///https://cp-algorithms.com/geometry/segments-intersection.html
    ///
    static constexpr double _eps = 1e-9;

    struct pt {
        double x, y;
        bool operator<(const pt& p) const
        {
            return x < p.x - _eps || (std::abs(x - p.x) < _eps && y < p.y - _eps);
        }
    };

    struct line {
        double a, b, c;

        line() {}
        line(pt p, pt q)
        {
            a = p.y - q.y;
            b = q.x - p.x;
            c = -a * p.x - b * p.y;
            norm();
        }
        void norm()
        {
            double z = std::sqrt(a * a + b * b);
            if (std::abs(z) > _eps)
                a /= z, b /= z, c /= z;
        }
        double dist(pt p) const { return a * p.x + b * p.y + c; }
    };

    double det(double a, double b, double c, double d)
    {
        return a * d - b * c;
    }

    inline bool betw(double l, double r, double x)
    {
        return std::min(l, r) <= x + _eps && x <= std::max(l, r) + _eps;
    }

    inline bool intersect_1d(double a, double b, double c, double d)
    {
        if (a > b)
            std::swap(a, b);
        if (c > d)
            std::swap(c, d);
        return std::max(a, c) <= std::min(b, d) + _eps;
    }

    bool intersect(pt a, pt b, pt c, pt d, pt& left, pt& right)
    {
        if (!intersect_1d(a.x, b.x, c.x, d.x) || !intersect_1d(a.y, b.y, c.y, d.y))
            return false;
        line m(a, b);
        line n(c, d);
        double zn = det(m.a, m.b, n.a, n.b);
        if (std::abs(zn) < _eps) {
            if (std::abs(m.dist(c)) > _eps || std::abs(n.dist(a)) > _eps)
                return false;
            if (b < a)
                std::swap(a, b);
            if (d < c)
                std::swap(c, d);
            left = std::max(a, c);
            right = std::min(b, d);
            return true;
        }
        else {
            left.x = right.x = -det(m.c, m.b, n.c, n.b) / zn;
            left.y = right.y = -det(m.a, m.c, n.a, n.c) / zn;
            return betw(a.x, b.x, left.x) && betw(a.y, b.y, left.y) &&
                betw(c.x, d.x, left.x) && betw(c.y, d.y, left.y);
        }
    }
};
