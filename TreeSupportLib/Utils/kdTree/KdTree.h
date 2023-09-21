#pragma once

#include <vector>

#include "nanoflann.hpp"

#include "Vector.h"

using namespace nanoflann;
using  Scalar =double;
//using  Scalar =float;
using  Vector = CVector;

constexpr size_t KDTREE_DIM = 3;
//constexpr size_t KDTREE_DIM = 2;
constexpr size_t KDTREE_MAX_LEAF = 10;
constexpr size_t KDTREE_NUM_CLOSEST = 4;

class KdTree
{
public:
	struct Point
	{
		Scalar x;
		Scalar y;
        Scalar z;
	};

	struct PointCloud
	{
		std::vector<Point> pts;

		// Must return the number of data points
		inline size_t kdtree_get_point_count() const { return pts.size(); }

		// Returns the dim'th component of the idx'th point in the class:
		// Since this is inlined and the "dim" argument is typically an immediate value, the
		//  "if/else's" are actually solved at compile time.
		inline Scalar kdtree_get_pt(const size_t &idx, const size_t &dim) const
		{
			if (dim == 0)
				return pts[idx].x;
            else if(dim==1)
                return pts[idx].y;
            else if(dim==2)
                return pts[idx].z;

		}

		// Optional bounding-box computation: return false to default to a standard bbox computation loop.
		//   Return true if the BBOX was already computed by the class and returned in "bb" so it can be avoided to redo it again.
		//   Look at bb.size() to find out the expected dimensionality (e.g. 2 or 3 for point clouds)
		template <class BBOX>
		bool kdtree_get_bbox(BBOX &/* bb */) const { return false; }

	};

	using KDTreeIndex = KDTreeSingleIndexAdaptor<L2_Simple_Adaptor<Scalar, PointCloud>, PointCloud, KDTREE_DIM>;

public:
	KdTree() :_kdTreeIndex(nullptr) {}
	~KdTree();

	void buildIndex(const PointCloud &pointCloud);

    size_t knnSearch(const Vector &point, size_t num, std::vector<uint32_t> &outputIndex, std::vector<Scalar> &outputDistanceSq) const;
    size_t knnSearch(const Point &point, size_t num, std::vector<uint32_t> &outputIndex, std::vector<Scalar> &outputDistanceSq) const;

    size_t radiusSearch(const Vector &point, Scalar radius, std::vector<std::pair<uint32_t, Scalar>> &indexDistances) const;

    size_t radiusSearch(const Point &point, Scalar radius, std::vector<std::pair<uint32_t, Scalar>> &indexDistances) const;

private:
	KDTreeIndex *_kdTreeIndex;

};
