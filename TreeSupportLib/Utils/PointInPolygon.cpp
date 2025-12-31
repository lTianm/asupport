#include <iostream>
#include <limits>
#include <math.h>
#include "PointInPolygon.h"
using namespace std;
 
// Define Infinite (Using INT_MAX caused overflow problems)
#define INF 10000
//static long long INF_STATIC = std::numeric_limits<int>::max()*1e2;
static long long INF_STATIC = std::numeric_limits<int>::max()*1e2;



// Given three collinear points p, q, r, the function checks if
// point q lies on line segment 'pr'
bool PointInPolygon::onSegment(PointInPolygon::Point p, PointInPolygon::Point q, PointInPolygon::Point r)
{
    if (q.x <= fmax(p.x, r.x) && q.x >= fmin(p.x, r.x) &&
            q.y <= fmax(p.y, r.y) && q.y >= fmin(p.y, r.y))
        return true;
    return false;
}
 
// To find orientation of ordered triplet (p, q, r).
// The function returns following values
// 0 --> p, q and r are collinear
// 1 --> Clockwise
// 2 --> Counterclockwise
int PointInPolygon::orientation(PointInPolygon::Point p, PointInPolygon::Point q, PointInPolygon::Point r)
{

    int val2 = (q.y - p.y) * (r.x - q.x) -
            (q.x - p.x) * (r.y - q.y);
    long long val3 = (q.y - p.y) * (r.x - q.x) -
            (q.x - p.x) * (r.y - q.y);
    long long val = (long long)(q.y - p.y) * (long long)(r.x - q.x) -
            (long long)(q.x - p.x) * (long long)(r.y - q.y);
    val2 = sizeof(long long);
 
    if (val == 0) return 0; // collinear
    return (val > 0)? 1: 2; // clock or counterclock wise
}
 
// The function that returns true if line segment 'p1q1'
// and 'p2q2' intersect.
int PointInPolygon::doIntersect(PointInPolygon::Point p1, PointInPolygon::Point q1, PointInPolygon::Point p2, PointInPolygon::Point q2)
{
    // Find the four orientations needed for general and
    // special cases
    int o1 = orientation(p1, q1, p2);
    int o2 = orientation(p1, q1, q2);
    int o3 = orientation(p2, q2, p1);
    int o4 = orientation(p2, q2, q1);
 
    // General case
    if (o1 != o2 && o3 != o4 && o1!=0 &&o2!=0 && o3!=0 && o4!=0) //常规的相交
    {
        int o1 = orientation(p1, q1, p2);
        int o2 = orientation(p1, q1, q2);
        int o3 = orientation(p2, q2, p1);
        int o4 = orientation(p2, q2, q1);
        return 0;
    }
    else if(o1==0 || o2==0 || o3==0 || o4==0)
    {
        if(o1==0)
        {
            if(onSegment(p1, p2, q1)) //p2落在 （p1，q1） 上
            {
                return 1;
            }
            else
            {
                if(o2==0) //(p1,q1) 包含于 （p2,q2） ,特殊的相交
                {
                    return 2;
                }
                else
                {
                    return -1; //不相交
                }
            }
        }
        else if(o2==0) // o1!=0 o2==0 ,由于 q2点 是很遥远的极限点，所以这种情况直接认为没有产生相交
        {
            return -1;
        }
        else if(o3==0) //o1!=0,o2!=0 o3==0
        {
            if(onSegment(p2, p1, q2)) //p1落在 （p2,q2）内
            {
                return 3;
            }
            else //路径线的p1点没有落在射线（p2,q2）内，而 q1 不可能再落在（p2,q2）内，否则与前面的逻辑冲突
            {
                return-1;
            }
        }
        else //o1!=0,o2!=0 o3!=0 o4==0
        {
            if(onSegment(p2, q1, q2)) //q1 落在 (p2,q2) 内
            {
                return 4;
            }
            else
            {
                return -1;
            }
        }

    }
    return -1; //无任何相交
}
 
// Returns true if the point p lies inside the polygon[] with n vertices
bool PointInPolygon::isInside(std::vector<PointInPolygon::Point>& polygon, PointInPolygon::Point p)
{
    // There must be at least 3 vertices in polygon[]
    int n = polygon.size();
    if (n < 3) return false;


 
    // Create a point for line segment from p to infinite
    PointInPolygon::Point extreme = {INF_STATIC, p.y};
    //PointInPolygon::Point extreme = {maxx, p.y};

    std::vector<PointInPolygon::Point> ppVec;
    std::vector<int> ppIndexVec;
 
    // Count intersections of the above line with sides of polygon
    int count = 0, i = 0;
    do
    {
        int next = (i+1)%n;
 
        // Check if the line segment from 'p' to 'extreme' intersects
        // with the line segment from 'polygon[i]' to 'polygon[next]'
        int inserctType = doIntersect(polygon[i], polygon[next], p, extreme);
        if (inserctType==0)
        {
            int inserctType = doIntersect(polygon[i], polygon[next], p, extreme);
            count++;

        }
        else if(inserctType==1 )
        {
            return true;
        }
        else if(inserctType==4 ) //( polygon[i], polygon[next]) 的终点落在 （p,extreme）
        {
            count++;
        }
        else if(inserctType==3 ) //( polygon[i], polygon[next]) 的起点点落在 （p,extreme）
        {
            int pre = i>0?(i-1):(n-1);
            int o1 = orientation(p, extreme, polygon[next]);
            int o2 = orientation(p, extreme, polygon[pre]);
            if(o1==o2 ) //同侧 再增1，不同侧则只在 inserctType==4 时自增 1,或者 （polygon[pre]，polygon[i]）包含于(p, extreme）
                count++;
            else if(o2==0) //去除 轮廓线上的线段连续落在 射线（p,extream）上的线段，找到第一个不落在（p,extream）上的 prepre
            {
                int prePre = pre>0?(pre-1):(n-1);
                while(true)
                {
                    int opp = orientation(p, extreme, polygon[prePre]);
                    if(opp !=0 )
                    {
                        if(o1 == opp)
                            count++;
                        break;
                    }
                    else
                    {
                        prePre = prePre>0?(prePre-1):(n-1);
                    }
                }
            }
        }
        else if(inserctType==2 )
        {
            count = count;
           //这种 情况必然会引起  inserctType==3 ，inserctType==4 两种情况，在这两种情况中有对应处理
        }
        i = next;
    } while (i != 0);
    if(count==1)
    {
        count = count;
    }
    else if(count ==2)
    {
       count = count;
    }
    else
    {
        count = count;
    }

 
    // Return true if count is odd, false otherwise
    return count&1; // Same as (count%2 == 1)
}
 
/*
// Driver program to test above functions
int maintest()
{
    PointInPolygon::Point polygon1[] = {{0, 0}, {10, 0}, {10, 10}, {0, 10}};
    int n = sizeof(polygon1)/sizeof(polygon1[0]);
    PointInPolygon::Point p = {20, 20};
    isInside(polygon1, n, p)? cout << "Yes \n": cout << "No \n";
 
    p = {5, 5};
    isInside(polygon1, n, p)? cout << "Yes \n": cout << "No \n";
 
    PointInPolygon::Point polygon2[] = {{0, 0}, {5, 5}, {5, 0}};
    p = {3, 3};
    n = sizeof(polygon2)/sizeof(polygon2[0]);
    isInside(polygon2, n, p)? cout << "Yes \n": cout << "No \n";
 
    p = {5, 1};
    isInside(polygon2, n, p)? cout << "Yes \n": cout << "No \n";
 
    p = {8, 1};
    isInside(polygon2, n, p)? cout << "Yes \n": cout << "No \n";
 
    PointInPolygon::Point polygon3[] = {{0, 0}, {10, 0}, {10, 10}, {0, 10}};
    p = {-1,10};
    n = sizeof(polygon3)/sizeof(polygon3[0]);
    isInside(polygon3, n, p)? cout << "Yes \n": cout << "No \n";
 
    return 0;
}
*/
