#include "KdTree.h"

KdTree::~KdTree()
{
        if (!_kdTreeIndex)
                delete _kdTreeIndex;
}

void KdTree::buildIndex(const PointCloud &pointCloud)
{
	if (_kdTreeIndex)
		delete _kdTreeIndex;
	_kdTreeIndex = new KDTreeIndex(KDTREE_DIM, pointCloud, KDTreeSingleIndexAdaptorParams(KDTREE_MAX_LEAF));
	_kdTreeIndex->buildIndex();
}
// std::vector<size_t> &outputIndex
size_t KdTree::knnSearch(const Vector &point, size_t num, std::vector<uint32_t> &outputIndex, std::vector<Scalar> &outputDistanceSq) const
{
	if (!_kdTreeIndex)
		return 0;
    //Scalar query_point[KDTREE_DIM] = { point.x(), point.y() };
    //Scalar query_point[KDTREE_DIM] = { point[0], point[1] };
    Scalar query_point[KDTREE_DIM] = { point[0], point[1], point[2] };
	return _kdTreeIndex->knnSearch(query_point, num, &outputIndex[0], &outputDistanceSq[0]);
}
size_t KdTree::knnSearch(const Point &point, size_t num, std::vector<uint32_t> &outputIndex, std::vector<Scalar> &outputDistanceSq) const
{
    if (!_kdTreeIndex)
        return 0;
    Scalar query_point[KDTREE_DIM] = { point.x, point.y, point.z };
    return _kdTreeIndex->knnSearch(query_point, num, &outputIndex[0], &outputDistanceSq[0]);
}
//std::vector<std::pair<size_t, Scalar>> &indexDistances
size_t KdTree::radiusSearch(const Vector &point, Scalar radius, std::vector<std::pair<uint32_t, Scalar>> &indexDistances) const
{
	if (!_kdTreeIndex)
		return 0;
    //Scalar query_point[KDTREE_DIM] = { point.x(), point.y() };
    //Scalar query_point[KDTREE_DIM] = { point[0], point[1] };
    Scalar query_point[KDTREE_DIM] = { point[0], point[1], point[2] };
	SearchParams searchParams;
	return _kdTreeIndex->radiusSearch(query_point, radius, indexDistances, searchParams);
}
//自己新增的函数
//radius 是 实际半径的平方，
size_t KdTree::radiusSearch(const Point &point, Scalar radius, std::vector<std::pair<uint32_t, Scalar>> &indexDistances) const
{
    if (!_kdTreeIndex)
        return 0;
    //Scalar query_point[KDTREE_DIM] = { point.x(), point.y() };
    //Scalar query_point[KDTREE_DIM] = { point[0], point[1] };
    Scalar query_point[KDTREE_DIM] = { point.x, point.y, point.z };
    SearchParams searchParams;
    return _kdTreeIndex->radiusSearch(query_point, radius, indexDistances, searchParams);
}
