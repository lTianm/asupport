#pragma once
#include <iostream>
#include <vector>
using namespace std;
 
// Define Infinite (Using INT_MAX caused overflow problems)
#define INF 10000

class PointInPolygon
{
public:
    /*
    struct Point
    {
        int x;
        int y;
        Point(int xt,int yt)
        {
            x=xt;
            y = yt;
        }
    };
    */

    struct Point
    {
        long long x;
        long long y;
        Point(long long xt,long long yt)
        {
            x=xt;
            y = yt;
        }
    };
    static bool onSegment(Point p, Point q, Point r);
    static int orientation(Point p, Point q, Point r);
    static int doIntersect(Point p1, Point q1, Point p2, Point q2);
    static bool isInside(std::vector<PointInPolygon::Point>& polygon, PointInPolygon::Point p);
};

