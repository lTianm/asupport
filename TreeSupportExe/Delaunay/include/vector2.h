#ifndef H_VECTOR2
#define H_VECTOR2

#include "numeric.h"

#include <iostream>
#include <cmath>
#include <type_traits>

namespace dt {

template<typename T>
struct Vector2
{
	using Type = T;
	Vector2() = default;
	Vector2(const Vector2<T> &v) = default;
	Vector2(Vector2<T>&&) = default;
    Vector2(const T vx, const T vy) :
        x(vx), y(vy) {}

    T dist2(const Vector2<T> &v) const
    {
        const T dx = x - v.x;
        const T dy = y - v.y;
        return dx * dx + dy * dy;
    }
    T dist(const Vector2<T> &v) const
    {
        return hypotf(x - v.x, y - v.y);
    }
    T norm2() const
    {
        return x * x + y * y;
    }

	Vector2 &operator=(const Vector2<T>&) = default;
	Vector2 &operator=(Vector2&&) = default;
    bool operator ==(const Vector2<T> &v) const
    {
        return (this->x == v.x) && (this->y == v.y);
    }

	T x;
	T y;

	static_assert(std::is_floating_point<Vector2<T>::Type>::value,
		"Type must be floating-point");
};

template<typename T>
bool almost_equal(const Vector2<T> &v1, const Vector2<T> &v2)
{
	return almost_equal(v1.x, v2.x) && almost_equal(v1.y, v2.y);
}

template struct Vector2<float>;
template struct Vector2<double>;

} // namespace dt

#endif
