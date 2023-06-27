#pragma once

#ifdef _WIN32
#ifdef AUTOPLACE_EXPORT
#define AUTOPLACE_API _declspec(dllexport)
#else
#define AUTOPLACE_API _declspec(dllimport)
#endif
#else
#ifdef AUTOPLACE_EXPORT
#define AUTOPLACE_API __attribute__((visibility("default")))
#else
#define AUTOPLACE_API __attribute__((visibility("default")))
#endif
#endif

#include <vector>
#include <array>
#include <memory>

namespace A_P
{
	struct Point2
	{
		double x;
		double y;
		Point2(double x_ = 0, double y_ = 0) : x(x_), y(y_) {}
	};

	struct Point3
	{
		double x;
		double y;
		double z;
	};

	struct Triangle
	{
		Point3 p[3];
	};

	struct Model
	{
		int index;
		std::vector<Triangle> triangles;
		bool fix = false;
	};

	struct ModelMatrix
	{
		int modelIndex;
		std::array<double, 16> transform;
	};

	struct Platform
	{
		std::vector<Point2> outPoly;
		std::vector<std::vector<Point2>> holePolys;
		static Platform RectPlatform(Point2 center, float width, float hight)
		{
			Platform pf;
			pf.outPoly = {Point2(center.x - width / 2, center.y - hight / 2),
						  Point2(center.x + width / 2, center.y - hight / 2),
						  Point2(center.x + width / 2, center.y + hight / 2),
						  Point2(center.x - width / 2, center.y + hight / 2)};
			return pf;
		}
	};

	enum class LocationPreference
	{
		CC = 0,
		LL,
		RL,
		RU,
		LU
	};

	struct Parameter
	{
		float collisionDistance = 0;
		float translatePecision = 20;
		float rotationPecision = 10;
        float judgePecision = 10;
		LocationPreference placePreference = LocationPreference::CC;
        bool isNested = true;
	};


}
