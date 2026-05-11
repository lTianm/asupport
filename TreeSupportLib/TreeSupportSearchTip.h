#ifndef TREESUPPORTSEARCHTIPLIB_H
#define TREESUPPORTSEARCHTIPLIB_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include "Utils/clipper.hpp"
#include <QList>
#include "Utils/Bvh/BvhInterface.h"
#include <unordered_set>
#include <QMatrix4x4>
#include "Utils/kdTree/KdTree.h"
#include "TreeSupportCollisionHelper.h"
#include "Mesh/ProcessManager.h"
#include "TreeSupportModelMesh.h"
#include "TreeSupportConfigHelper.h"

using namespace  TreeSupportDef;
using namespace  AnycubicSupport;

struct LowestFaceAreaDescribe
{
public:
    bool isBelowMinArea;
    bool isImpendency;
    bool isOffsetDisapear;
    //std::vector<OpenMesh::FaceHandle> faceArea;
    TreeSupportLib_ClipperLib::Paths offsetPaths;
};

class SupportTipWithRelation
{
public:
    Traits::Point point;
    SupportTipAttr atrr;
    SupportTipAttr atrrChild;
    //union BeyondEle{
    OpenMesh::VertexHandle lowestVertH;
    int lowestLineGroupIndex;
    std::vector<std::vector<OpenMesh::FaceHandle>>::iterator lowestFaceAreaItr;
    std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportAreaItr;
    std::vector<std::vector<OpenMesh::FaceHandle>>::iterator dunpaiAreaItr;

    // } beyondEle;

};

/*
class LowestFaceAreaData
{
public:
    bool isImpendency;
    bool isOffsetDisapear;
    std::vector<OpenMesh::FaceHandle> faceArea;
    TreeSupportLib_ClipperLib::Paths offsetPaths;
};
*/

class SupportTipHashCal
{
public:
    size_t operator()(const SupportTip& v) const
    {
        return 1;
    }
};
class SupportTipComparator
{
public:
    static void updateDistance(float distance) {
        _distance = distance;
    }
    bool operator()(const SupportTip& ele1,const SupportTip& ele2) const
    {
        return Math3DHelper::distance( ele1.point ,ele2.point) < _distance; //距离小于 _distance则认为是相等
    }
private:
    static float _distance; //此处没有去设置静态初值，导致set没法编译时匹配到操作重载函数，报错信息与实际错误不符。
};
class SupportRelationTipHashCal
{
public:
    size_t operator()(const SupportTipWithRelation& v) const
    {
        return 1;
    }
};
class SupportTipComparatorWithRelation
{

private:
    static float _distance; //此处没有去设置静态初值，导致set没法编译时匹配到操作重载函数，报错信息与实际错误不符。
    static VertLineFaceRelation relation;
    static float _supportFaceAnchDis;
    static float _lowestFaceAnchDis;
    static float _supportAndLowestFaceAnchDis;
    static float _lowestFaceBoundaryReinforceAnchDis;
public:

    static void updateDistance(float distance) {
        _distance = distance;
    }
    static void updateSupportFacTipAnchDis(float supportFaceAnchDis) {
        _supportFaceAnchDis = supportFaceAnchDis;
    }
    static void updateLowestFaceBoundaryReinforceAnchDis(float lowestFaceBoundaryReinforceAnchDis) {
        _lowestFaceBoundaryReinforceAnchDis = lowestFaceBoundaryReinforceAnchDis;
    }
    static void updateLowestFacTipAnchDis(float lowestFaceAnchDis) {
        _lowestFaceAnchDis = lowestFaceAnchDis;
    }
    static void updateSupportAndLowestFaceAnchDis(float supportAndLowestFaceAnchDis) {
        _supportAndLowestFaceAnchDis = supportAndLowestFaceAnchDis;
    }
    static float getDistance() {
        return _distance ;
    }
    static void updateSpaceRelation(VertLineFaceRelation& relationTemp) {
        relation = relationTemp;
    }

#ifdef OLD_FILTER
    bool operator()(const SupportTipWithRelation& ele1,const SupportTipWithRelation& ele2) const
    {

        Traits::Point pointCenter1(5.03065,5.03912,12.0669);
        Traits::Point pointTest2(3.522027,6.279874,12.761656);
        Traits::Point testP4(25.012962, 1.612942, 125.474144); //刺背龙  左边
        Traits::Point testP5(25.112644, 2.062984, 125.368507); //刺背龙  右边
        Traits::Point testP6(20.505314, 2.734534, 120.422424); //刺背龙侧边牙齿
        Traits::Point testP7(-5.37313,-9.06308,5.29102); //高达模型手指位置，简化支撑测试  悬垂点 需要检查这组数据中 最低点的  lowestVertToSupportFaceMap 中的数据为空，调查原因？？？
        Traits::Point testP8(-4.51495,-9.05308,5); // 高达模型手指位置，简化支撑测试  最低点
        Traits::Point testP9(-4.81374,-7.26517,5.39172 ); //最低面性质点
        Traits::Point testP10( -5.96888,-7.26517,5.39624); //悬垂区域性质点
         //Traits::Point testP11(-9.1603,   -9.08567,   9.99999 );//Blastoise_Head 底部最低点
         //Traits::Point testP12(-9.4172,   -8.89279,   9.99999 );//Blastoise_Head 底部最低点

         Traits::Point testP11(-5.81371 ,  13.056,   10); //Blastoise_Head 最低点
         Traits::Point testP12(-5.4367,   12.6326,   10); // Blastoise_Head 最低面上的点
        float disTest1 = Math3DHelper::distance( ele1.point ,testP7);
        float disTest3 = Math3DHelper::distance( ele1.point ,testP8);
        float disTest2 = Math3DHelper::distance( ele2.point ,testP7);
        float disTest4 = Math3DHelper::distance( ele2.point ,testP8);

        float disTest5 = Math3DHelper::distance( ele1.point ,testP9);
        float disTest6 = Math3DHelper::distance( ele1.point ,testP10);
        float disTest7 = Math3DHelper::distance( ele2.point ,testP9);
        float disTest8 = Math3DHelper::distance( ele2.point ,testP10);

        float disTest9 = Math3DHelper::distance( ele1.point ,testP11);
        float disTest10 = Math3DHelper::distance( ele1.point ,testP12);
        float disTest11 = Math3DHelper::distance( ele2.point ,testP11);
        float disTest12 = Math3DHelper::distance( ele2.point ,testP12);

        if(disTest1 < 1e-3)
            disTest1 = disTest1;
        if(disTest2 < 1e-3)
            disTest2 = disTest2;
        if(disTest3 < 1e-3)
            disTest2 = disTest2;
        if(disTest4 < 1e-3)
            disTest2 = disTest2;
        if(disTest1 < 1e-3 && disTest4 < 1e-3)
            disTest1 = disTest1;
        if(disTest3 < 1e-3 && disTest2 < 1e-3)
            disTest1 = disTest1;
        if(disTest5 < 1e-3 && disTest8 < 1e-3)
            disTest1 = disTest1;
        if(disTest6 < 1e-3 && disTest7 < 1e-3)
            disTest1 = disTest1;
        if(disTest9 < 1e-3 && disTest12 < 1e-3)
            disTest1 = disTest1;
        if(disTest10 < 1e-3 && disTest11 < 1e-3) // 修改过滤条件后，这两个点会被其他点过滤，不一定能聚在一块处理
            disTest1 = disTest1;

        const SupportTipWithRelation& eleLowerTest = (ele1.atrr > ele2.atrr)?ele2:ele1;
        const SupportTipWithRelation& eleHigherTest = (ele1.atrr > ele2.atrr)?ele1:ele2;
        Traits::Point testP13( 2.0506,   -21.1734,   6.9608 );
        Traits::Point testP14( 2.0349,   -20.6861,   6.9722  ); //最低线
        float disTest13 = Math3DHelper::distance( eleLowerTest.point ,testP13);
        float disTest14 = Math3DHelper::distance( eleHigherTest.point ,testP14);
        float disTest15 = Math3DHelper::distance( eleLowerTest.point ,testP14);
        float disTest16 = Math3DHelper::distance( eleHigherTest.point ,testP13);
        if(disTest13 < 1e-3 && disTest14 < 1e-3)
            disTest13 = disTest13;
        if(disTest15 < 1e-3 && disTest16 < 1e-3)
            disTest13 = disTest13;

        float dis = Math3DHelper::distance( ele1.point ,ele2.point);
        if(dis < 1e-3)
            return true; //靠太近直接过滤
        if(dis > _distance) //挨着很远，不用进行过滤，直接插入set
            return false;
        else //挨着近，判断是否过滤，过滤返回true
        {
            const SupportTipWithRelation& eleLower = (ele1.atrr > ele2.atrr)?ele2:ele1;
            const SupportTipWithRelation& eleHigher = (ele1.atrr > ele2.atrr)?ele1:ele2;


            // SupportTipWithRelation eleLower;
            //  SupportTipWithRelation eleHigher;

            //if(eleLower.atrr == eleHigher.atrr)
            if( ((eleLower.atrr==LOWEST_VERT_POINT||eleLower.atrr==LOWEST_VERT_AROUND_POINT) && (eleHigher.atrr==LOWEST_VERT_POINT||eleHigher.atrr==LOWEST_VERT_AROUND_POINT) ) ||
                ((eleLower.atrr==LOWEST_LINE_POINT||eleLower.atrr==LOWEST_LINE_AROUND_POINT) && (eleHigher.atrr==LOWEST_LINE_POINT||eleHigher.atrr==LOWEST_LINE_AROUND_POINT) ) ||
                ((eleLower.atrr==LOWEST_FACE_POINT) && (eleHigher.atrr==LOWEST_FACE_POINT) ) ||
                ((eleLower.atrr==SUPPORT_FACE_POINT) && (eleHigher.atrr==SUPPORT_FACE_POINT) ) ||
                ((eleLower.atrr==DUNPAI_FACE_POINT) && (eleHigher.atrr==DUNPAI_FACE_POINT) ) )
            {//两个点同时为 最低点，或者最低线，或者最低面，或者悬垂面，或者 盾牌点
                if(eleLower.atrr == LOWEST_VERT_POINT || eleLower.atrr == LOWEST_VERT_AROUND_POINT)
                {
                    if(eleLower.lowestVertH == eleHigher.lowestVertH) //来自同一个局部最低点周围的点，所以需要过滤
                    {// 同为最低点，若靠近同一个最低点，距离小于阈值则过滤
                        return true;
                    }
                    else
                    {
                        /*
                        //01-kg-f-greatsword-3-helmed-repaired-1_dangenShouzhi.stl 模型有两根手指的两个最低点周边面片共享到了同一个最低面区域，但这个两个点并不在这个最低面上，所以不能做互斥，除非是严格地落在最低面区域上。
                        if(relation.lowestVertToLowestFaceMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestFaceMap.end() && relation.lowestVertToLowestFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的最低面，那么此时因为距离太近也需要过滤掉
                            //if(relation.lowestVertToLowestFaceMap[eleLower.lowestVertH] == relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH])
                               // return true;

                            for(auto itrTemp:relation.lowestVertToLowestFaceMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].begin(),relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }

                        }
                        */
                        if(relation.lowestVertToLowestFaceStrictMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestFaceStrictMap.end() && relation.lowestVertToLowestFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceStrictMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的最低面，那么此时因为距离太近也需要过滤掉
                            /*
                            if(relation.lowestVertToLowestFaceStrictMap[eleLower.lowestVertH] == relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH])
                                return true;
                            */
                            for(auto itrTemp:relation.lowestVertToLowestFaceStrictMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }
                        }
                        if( !((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT))  || ((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT) && dis<1.f && std::abs(ele1.point[2]-ele2.point[2])<1e-5f) ) // 存在完全水平的最低线，上面也会有很多最低点，这些最低点可以密集并列，就像bitshop5模型腰部缝隙密集最低点的相同原理
                        {
                            if(relation.lowestVertToLowestLineMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestLineMap.end() && relation.lowestVertToLowestLineMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestLineMap.end())
                            {
                                //局部最低点（不包含最低点的加强点）来自于相同的最低线，那么此时因为距离太近也需要过滤掉， lowestVertToLowestLineMap 只是关于最低点与最低线的关系，最低点落在最低线上则记录该关系
                                if(relation.lowestVertToLowestLineMap[eleLower.lowestVertH] == relation.lowestVertToLowestLineMap[eleHigher.lowestVertH])
                                    return true;
                            }
                        }

                        /*
                        if(relation.lowestVertToSupportFaceMap.find(eleLower.lowestVertH) != relation.lowestVertToSupportFaceMap.end() && relation.lowestVertToSupportFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceMap.end())
                        {
                             //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                            for(auto itrTemp:relation.lowestVertToSupportFaceMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }
                        }
                        */
                        // 如果两个附近的最低点落在同一个悬垂区域上，其悬垂区域是U型弯曲，最低点落在U 型两端，这时若两端距离很小，且Z轴值几乎相等，那么也会进入以下逻辑被错误过滤，这种情况对于软件设计出的模型可能会出现
                        if( !((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT)) || ((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT) && dis<1.f && std::abs(ele1.point[2]-ele2.point[2])<1e-5f) ) //刺背龙模型口中的门牙右边牙齿，注释这行代码会最低点被过滤，但加上这行代码后又会导致 bitshop5 模型腰部出现大量同一个最低面区域的最密集最低点，bitshop5模型腰部缝隙中的密集最低点有个特点就是z轴值完全相等。
                        {//在两个点不同时为 最低点时，可以进行以下过滤，同时为最低点时则需要保留，虽然两个最低点挨得很近也需要保留
                            if(relation.lowestVertToSupportFaceStrictMap.find(eleLower.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end() && relation.lowestVertToSupportFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end())
                            {
                                //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                                //
                                for(auto itrTemp:relation.lowestVertToSupportFaceStrictMap[eleLower.lowestVertH])
                                {
                                    if(std::find(relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end() )
                                    {
                                        return true;
                                    }
                                }
                            }
                        }

                    }
                }
                else if(eleLower.atrr == LOWEST_LINE_POINT || eleLower.atrr == LOWEST_LINE_AROUND_POINT)
                {
                    if(eleLower.lowestLineGroupIndex == eleHigher.lowestLineGroupIndex)
                    { //两个点同属于相同的最低线
                        return true;
                    }
                }
                else if(eleLower.atrr == LOWEST_FACE_POINT)
                {// 两个点同属于相同的最低面
                    if(eleLower.lowestFaceAreaItr == eleHigher.lowestFaceAreaItr)
                    {
                        return true;
                    }
                }
                else if(eleLower.atrr == SUPPORT_FACE_POINT)
                {// 两个点同属于相同的悬垂面
                    if(eleLower.supportAreaItr == eleHigher.supportAreaItr)
                    {
                        return true;
                    }
                }
                else if(eleLower.atrr==DUNPAI_FACE_POINT)
                { //两个点 都属于盾牌 区域
                    if(eleLower.dunpaiAreaItr == eleHigher.dunpaiAreaItr)
                    {
                        return true;
                    }
                }
            }

            else // 两个点的性质不同的情况下
            {
                if(eleHigher.atrr==LOWEST_VERT_POINT || eleHigher.atrr == LOWEST_VERT_AROUND_POINT)
                {
                    if(eleLower.atrr==LOWEST_LINE_POINT || eleLower.atrr==LOWEST_LINE_AROUND_POINT)
                    {
                        if(relation.lowestVertToLowestLineMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestLineMap.end())
                        { // 局部最低点eleHigher.lowestVertH 落在 最低线eleLower.lowestLineGroupIndex 上
                            if(relation.lowestVertToLowestLineMap[eleHigher.lowestVertH]==eleLower.lowestLineGroupIndex)
                                return true;
                        }
                    }
                    else if(eleLower.atrr==LOWEST_FACE_POINT)
                    {

                        if(relation.lowestVertToLowestFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceMap.end())
                        {
                            auto& setTemp = relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }

                        //最低点的球体范围内衔接有 最低面，则认为该最低点邻接最低面，但实际中最低面有着与最低点同等的重要性，都不允许悬空加不上支撑，所以做空间排它性时不要对它们之间做排他处理。
                        return false;
                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {
                        //高达模型手指位置，简化支撑测试  悬垂点 需要检查这组数据中 最低点的  lowestVertToSupportFaceMap 中的数据为空，调查原因？？？
                        if(relation.lowestVertToSupportFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceMap.end())
                        { // 最低点  落在 悬垂面上
                            auto& setTemp = relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                        if( relation.lowestVertToSupportFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                            if(std::find(relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end(),eleLower.supportAreaItr) != relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end() )
                            {
                                return true;
                            }
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {
                        if(relation.lowestVertToDunpaiFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToDunpaiFaceMap.end())
                        { // 最低点  落在 盾牌区域上  最低点黏连的 盾牌区域 包含了  盾牌点所在的盾牌区域

                            auto& setTemp = relation.lowestVertToDunpaiFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;

                        }
                    }
                }
                else if(eleHigher.atrr==LOWEST_LINE_POINT || eleHigher.atrr==LOWEST_LINE_AROUND_POINT)
                {
                    if(eleLower.atrr==LOWEST_FACE_POINT)
                    {// 最低线上的点  落在 最低面上，
                        if(relation.lowestLineToLowestFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToLowestFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToLowestFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                            if(res!= setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {// 最低线上的点  落在 悬垂区域上
                        if(relation.lowestLineToSupportFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToSupportFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToSupportFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低线上的点  落在 悬垂区域上
                        if(relation.lowestLineToDunpaiFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToDunpaiFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
                else if(eleHigher.atrr==LOWEST_FACE_POINT)
                {
                    if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.lowestFaceToSupportFaceMap.find(eleHigher.lowestFaceAreaItr) != relation.lowestFaceToSupportFaceMap.end())
                        {
                            auto& setTemp = relation.lowestFaceToSupportFaceMap[eleHigher.lowestFaceAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.lowestFaceToDunpaiFaceMap.find(eleHigher.lowestFaceAreaItr) != relation.lowestFaceToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.lowestFaceToDunpaiFaceMap[eleHigher.lowestFaceAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
                else if(eleHigher.atrr==SUPPORT_FACE_POINT)
                {
                    if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.supportFaceToDunpaiFaceMap.find(eleHigher.supportAreaItr) != relation.supportFaceToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.supportFaceToDunpaiFaceMap[eleHigher.supportAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
            }


        }
        return false;
    }
#else
    //mesh中两个没有拓扑关系的部分紧挨着一起，目前的互斥逻辑可以应对这种情况，比如同一个位置的最低点处有两个重合的支撑点，最低线因为不会作为网格拓扑边缘，所以也就很难出现两个mesh部分公用最低线，支撑区域公用的边缘线因为存在缩进且存在距离靠太近的过滤，所以也不用考虑这种情况
    bool operator()(const SupportTipWithRelation& ele1,const SupportTipWithRelation& ele2) const
    {
        /*
        Traits::Point pointCenter1(5.03065,5.03912,12.0669);
        Traits::Point pointTest2(3.522027,6.279874,12.761656);
        Traits::Point testP4(25.012962, 1.612942, 125.474144); //刺背龙  左边
        Traits::Point testP5(25.112644, 2.062984, 125.368507); //刺背龙  右边
        Traits::Point testP6(20.505314, 2.734534, 120.422424); //刺背龙侧边牙齿
        Traits::Point testP7(-5.37313,-9.06308,5.29102); //高达模型手指位置，简化支撑测试  悬垂点 需要检查这组数据中 最低点的  lowestVertToSupportFaceMap 中的数据为空，调查原因？？？
        Traits::Point testP8(-4.51495,-9.05308,5); // 高达模型手指位置，简化支撑测试  最低点
        Traits::Point testP9(-4.81374,-7.26517,5.39172 ); //最低面性质点
        Traits::Point testP10( -5.96888,-7.26517,5.39624); //悬垂区域性质点
        //Traits::Point testP11(-9.1603,   -9.08567,   9.99999 );//Blastoise_Head 底部最低点
        //Traits::Point testP12(-9.4172,   -8.89279,   9.99999 );//Blastoise_Head 底部最低点

        Traits::Point testP11(-5.81371 ,  13.056,   10); //Blastoise_Head 最低点
        Traits::Point testP12(-5.4367,   12.6326,   10); // Blastoise_Head 最低面上的点
        float disTest1 = Math3DHelper::distance( ele1.point ,testP7);
        float disTest3 = Math3DHelper::distance( ele1.point ,testP8);
        float disTest2 = Math3DHelper::distance( ele2.point ,testP7);
        float disTest4 = Math3DHelper::distance( ele2.point ,testP8);

        float disTest5 = Math3DHelper::distance( ele1.point ,testP9);
        float disTest6 = Math3DHelper::distance( ele1.point ,testP10);
        float disTest7 = Math3DHelper::distance( ele2.point ,testP9);
        float disTest8 = Math3DHelper::distance( ele2.point ,testP10);

        float disTest9 = Math3DHelper::distance( ele1.point ,testP11);
        float disTest10 = Math3DHelper::distance( ele1.point ,testP12);
        float disTest11 = Math3DHelper::distance( ele2.point ,testP11);
        float disTest12 = Math3DHelper::distance( ele2.point ,testP12);

        if(disTest1 < 1e-3)
            disTest1 = disTest1;
        if(disTest2 < 1e-3)
            disTest2 = disTest2;
        if(disTest3 < 1e-3)
            disTest2 = disTest2;
        if(disTest4 < 1e-3)
            disTest2 = disTest2;
        if(disTest1 < 1e-3 && disTest4 < 1e-3)
            disTest1 = disTest1;
        if(disTest3 < 1e-3 && disTest2 < 1e-3)
            disTest1 = disTest1;
        if(disTest5 < 1e-3 && disTest8 < 1e-3)
            disTest1 = disTest1;
        if(disTest6 < 1e-3 && disTest7 < 1e-3)
            disTest1 = disTest1;
        if(disTest9 < 1e-3 && disTest12 < 1e-3)
            disTest1 = disTest1;
        if(disTest10 < 1e-3 && disTest11 < 1e-3) // 修改过滤条件后，这两个点会被其他点过滤，不一定能聚在一块处理
            disTest1 = disTest1;

        const SupportTipWithRelation& eleLowerTest = (ele1.atrr > ele2.atrr)?ele2:ele1;
        const SupportTipWithRelation& eleHigherTest = (ele1.atrr > ele2.atrr)?ele1:ele2;
        Traits::Point testP13(  6.67747,   -19.2359,   66.7196 );//最低面边缘上的点
        Traits::Point testP14(  15.3211 ,  25.1295 ,  15  ); //最地面边缘内的点
        float disTest13 = Math3DHelper::distance( eleLowerTest.point ,testP13);
        float disTest14 = Math3DHelper::distance( eleHigherTest.point ,testP14);
        float disTest15 = Math3DHelper::distance( eleLowerTest.point ,testP14);
        float disTest16 = Math3DHelper::distance( eleHigherTest.point ,testP13);
        if(disTest13 < 1e-3 && disTest16 < 1e-3)
            disTest13 = disTest13;
        if(disTest15 < 1e-3 && disTest16 < 1e-3)
            disTest13 = disTest13;
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;
        */
        float dis = Math3DHelper::distance( ele1.point ,ele2.point);
        const SupportTipWithRelation& eleLower = (ele1.atrr > ele2.atrr)?ele2:ele1;
        const SupportTipWithRelation& eleHigher = (ele1.atrr > ele2.atrr)?ele1:ele2;
        if(dis < 1e-3)
            return true; //靠太近直接过滤
        float supportAreaRepelDisScale =  TreeSupportConfigHelper::treeSupportConfig.supportAreaRepelDisScale;
        float distance = _distance*supportAreaRepelDisScale; //在添加锚点时就已经尽量做好间距控制，到这步做互斥时，反而要宽松

        if((eleLower.atrr==LOWEST_FACE_POINT && eleLower.atrrChild==LOWEST_FACE_BOUNDARY_REINFORCE_TIP )||
            (eleHigher.atrr==LOWEST_FACE_POINT && eleHigher.atrrChild==LOWEST_FACE_BOUNDARY_REINFORCE_TIP ))
        {
            distance = _lowestFaceBoundaryReinforceAnchDis;
        }

        if((eleLower.atrr==SUPPORT_FACE_POINT || eleLower.atrr==LOWEST_FACE_POINT )
            && (eleHigher.atrr==LOWEST_LINE_AROUND_POINT || eleHigher.atrr==LOWEST_LINE_POINT || eleHigher.atrr==LOWEST_VERT_POINT|| eleHigher.atrr==LOWEST_VERT_AROUND_POINT )
            )
        {
           // float reforcePToRoundPDisScale =  TreeSupportConfigHelper::treeSupportConfig.reforcePToRoundPDisScale;
           // distance = _supportFaceAnchDis * reforcePToRoundPDisScale; //加强点与周围点只要保持有这些距离则直接不做互斥，认为能接受，因为防止把周围悬垂点过滤后，过滤到了重要的悬垂点，使得打印失败
        }
        if(dis > distance) //挨着很远，不用进行过滤，直接插入set
            return false;
        else //挨着近，判断是否过滤，过滤返回true
        {
           // const SupportTipWithRelation& eleLower = (ele1.atrr > ele2.atrr)?ele2:ele1;
            //const SupportTipWithRelation& eleHigher = (ele1.atrr > ele2.atrr)?ele1:ele2;


            // SupportTipWithRelation eleLower;
            //  SupportTipWithRelation eleHigher;

            //if(eleLower.atrr == eleHigher.atrr)
            if( ((eleLower.atrr==LOWEST_VERT_POINT||eleLower.atrr==LOWEST_VERT_AROUND_POINT) && (eleHigher.atrr==LOWEST_VERT_POINT||eleHigher.atrr==LOWEST_VERT_AROUND_POINT) ) ||
                ((eleLower.atrr==LOWEST_LINE_POINT||eleLower.atrr==LOWEST_LINE_AROUND_POINT) && (eleHigher.atrr==LOWEST_LINE_POINT||eleHigher.atrr==LOWEST_LINE_AROUND_POINT) ) ||
                ((eleLower.atrr==LOWEST_FACE_POINT) && (eleHigher.atrr==LOWEST_FACE_POINT) ) ||
                ((eleLower.atrr==SUPPORT_FACE_POINT) && (eleHigher.atrr==SUPPORT_FACE_POINT) ) ||
                ((eleLower.atrr==DUNPAI_FACE_POINT) && (eleHigher.atrr==DUNPAI_FACE_POINT) ) )
            {//两个点同时为 最低点，或者最低线，或者最低面，或者悬垂面，或者 盾牌点
                if(eleLower.atrr == LOWEST_VERT_POINT || eleLower.atrr == LOWEST_VERT_AROUND_POINT)
                {
                    if(eleLower.lowestVertH == eleHigher.lowestVertH) //来自同一个局部最低点周围的点，所以需要过滤
                    {// 同为最低点，若靠近同一个最低点，距离小于阈值则过滤
                        return true;
                    }
                    else
                    {
                        /*
                        //01-kg-f-greatsword-3-helmed-repaired-1_dangenShouzhi.stl 模型有两根手指的两个最低点周边面片共享到了同一个最低面区域，但这个两个点并不在这个最低面上，所以不能做互斥，除非是严格地落在最低面区域上。
                        if(relation.lowestVertToLowestFaceMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestFaceMap.end() && relation.lowestVertToLowestFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的最低面，那么此时因为距离太近也需要过滤掉
                            //if(relation.lowestVertToLowestFaceMap[eleLower.lowestVertH] == relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH])
                               // return true;

                            for(auto itrTemp:relation.lowestVertToLowestFaceMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].begin(),relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }

                        }
                        */
                        if(relation.lowestVertToLowestFaceStrictMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestFaceStrictMap.end() && relation.lowestVertToLowestFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceStrictMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的最低面，那么此时因为距离太近也需要过滤掉
                            /*
                            if(relation.lowestVertToLowestFaceStrictMap[eleLower.lowestVertH] == relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH])
                                return true;
                            */
                            for(auto itrTemp:relation.lowestVertToLowestFaceStrictMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }
                        }
                        if( !((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT))  || ((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT) && dis<1.f && std::abs(ele1.point[2]-ele2.point[2])<1e-5f) ) // 存在完全水平的最低线，上面也会有很多最低点，这些最低点可以密集并列，就像bitshop5模型腰部缝隙密集最低点的相同原理
                        {
                            if(relation.lowestVertToLowestLineMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestLineMap.end() && relation.lowestVertToLowestLineMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestLineMap.end())
                            {
                                //局部最低点（不包含最低点的加强点）来自于相同的最低线，那么此时因为距离太近也需要过滤掉， lowestVertToLowestLineMap 只是关于最低点与最低线的关系，最低点落在最低线上则记录该关系
                                if(relation.lowestVertToLowestLineMap[eleLower.lowestVertH] == relation.lowestVertToLowestLineMap[eleHigher.lowestVertH])
                                    return true;
                            }
                        }

                        /* //此处为何是注释状态？？？
                        if(relation.lowestVertToSupportFaceMap.find(eleLower.lowestVertH) != relation.lowestVertToSupportFaceMap.end() && relation.lowestVertToSupportFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceMap.end())
                        {
                             //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                            for(auto itrTemp:relation.lowestVertToSupportFaceMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }
                        }
                        */

                        // 如果两个附近的最低点落在同一个悬垂区域上，其悬垂区域是U型弯曲，最低点落在U 型两端，这时若两端距离很小，且Z轴值几乎相等，那么也会进入以下逻辑被错误过滤，这种情况对于软件设计出的模型可能会出现
                        if( !((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT)) || ((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT) && dis<1.f && std::abs(ele1.point[2]-ele2.point[2])<1e-5f) ) //刺背龙模型口中的门牙右边牙齿，注释这行代码会最低点被过滤，但加上这行代码后又会导致 bitshop5 模型腰部出现大量同一个最低面区域的最密集最低点，bitshop5模型腰部缝隙中的密集最低点有个特点就是z轴值完全相等。
                        {//在两个点不同时为 最低点时，可以进行以下过滤，同时为最低点时则需要保留，虽然两个最低点挨得很近也需要保留
                            if(relation.lowestVertToSupportFaceStrictMap.find(eleLower.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end() && relation.lowestVertToSupportFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end())
                            {
                                //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                                //
                                for(auto itrTemp:relation.lowestVertToSupportFaceStrictMap[eleLower.lowestVertH])
                                {
                                    if(std::find(relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end() )
                                    {
                                        return true;
                                    }
                                }
                            }
                        }

                    }
                }
                else if(eleLower.atrr == LOWEST_LINE_POINT || eleLower.atrr == LOWEST_LINE_AROUND_POINT)
                {
                    if(eleLower.lowestLineGroupIndex == eleHigher.lowestLineGroupIndex)
                    { //两个点同属于相同的最低线
                        return true;
                    }
                    else
                    {
                        //return true; //最低线点如果挨着很近，且不在同一组最低线上，那么如何处理？？
                    }
                }
                else if(eleLower.atrr == LOWEST_FACE_POINT)
                {// 两个点同属于相同的最低面
                    if(eleLower.lowestFaceAreaItr == eleHigher.lowestFaceAreaItr)
                    {
                        return true;
                    }
                }
                else if(eleLower.atrr == SUPPORT_FACE_POINT)
                {// 两个点同属于相同的悬垂面
                    if(eleLower.supportAreaItr == eleHigher.supportAreaItr)
                    {
                        return true;
                    }
                }
                else if(eleLower.atrr==DUNPAI_FACE_POINT)
                { //两个点 都属于盾牌 区域
                    if(eleLower.dunpaiAreaItr == eleHigher.dunpaiAreaItr)
                    {
                        return true;
                    }
                }
            }

            else // 两个点的性质不同的情况下
            {
                if(eleHigher.atrr==LOWEST_VERT_POINT || eleHigher.atrr == LOWEST_VERT_AROUND_POINT)
                {
                    if(eleLower.atrr==LOWEST_LINE_POINT || eleLower.atrr==LOWEST_LINE_AROUND_POINT)
                    {
                        if(relation.lowestVertToLowestLineMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestLineMap.end())
                        { // 局部最低点eleHigher.lowestVertH 落在 最低线eleLower.lowestLineGroupIndex 上
                            if(relation.lowestVertToLowestLineMap[eleHigher.lowestVertH]==eleLower.lowestLineGroupIndex)
                                return true;
                        }
                    }
                    else if(eleLower.atrr==LOWEST_FACE_POINT)
                    {

                        if(relation.lowestVertToLowestFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceMap.end())
                        {
                            auto& setTemp = relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                            /* //test
                            std::vector<std::vector<OpenMesh::FaceHandle>> vecv;
                            for(auto& itrTemp:setTemp)
                            {
                                std::vector<OpenMesh::FaceHandle> vTemp = *itrTemp;
                                vecv.push_back(vTemp);
                            }
                            std::vector<OpenMesh::FaceHandle> lowestFaceAreaTemp = *eleLower.lowestFaceAreaItr;
                            */
                            #ifdef IMPROVE_EXCLUSIVE_TIP_WITH_PRINT_JUDGE
                            #else
                            if(res != setTemp.end())
                                return true;
                            #endif
                        }

                        //最低点的球体范围内衔接有 最低面，则认为该最低点邻接最低面，但实际中最低面有着与最低点同等的重要性，都不允许悬空加不上支撑，所以做空间排它性时不要对它们之间做排他处理。
                        return false;
                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {
                        //最低点周围的面片，周围面片存在悬垂区域支撑点，如果用该最低点过滤悬垂点会存在bug，因为最低点在空间上与悬垂点之间可以存在弯折，这种弯折使得最低点无法支撑到 悬垂点。比如 Klee_torso.stl 模型的两个花球位置会因这种过滤逻辑导致支撑丢失
                        /*
                        Traits::Point testP13(  6.67747,   -19.2359,   66.7196 );//悬垂区域点
                        Traits::Point testP14(  6.1916923, -19.84874, 67.319152  ); //最低点
                        float disTest13 = Math3DHelper::distance( eleLowerTest.point ,testP13);
                        float disTest14 = Math3DHelper::distance( eleHigherTest.point ,testP14);
                        */

                        //高达模型手指位置，简化支撑测试  悬垂点 需要检查这组数据中 最低点的  lowestVertToSupportFaceMap 中的数据为空，调查原因？？？
                        if(relation.lowestVertToSupportFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceMap.end())
                        { // 最低点  落在 悬垂面上
                            auto& setTemp = relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH];
                            /*
                            if(disTest13 < 1e-3 && disTest14 < 1e-3)
                            {
                                //test
                                std::vector<std::vector<OpenMesh::FaceHandle>> vecv;
                                std::vector<std::vector<int>> vecIdv;
                                for(auto& itrTemp:setTemp)
                                {
                                    std::vector<OpenMesh::FaceHandle> vTemp = *itrTemp;
                                    std::vector<int> vIdTemp;
                                    for(auto& temp:vTemp)
                                    {
                                        vIdTemp.push_back(temp.idx());
                                    }
                                    vecv.push_back(vTemp);
                                    vecIdv.push_back(vIdTemp);
                                }
                                std::vector<OpenMesh::FaceHandle> supportFaceAreaTemp = *eleLower.supportAreaItr;
                                std::vector<int> supportFaceAreaIdTemp;
                                for(auto& temp:supportFaceAreaTemp)
                                {
                                    supportFaceAreaIdTemp.push_back(temp.idx());
                                }
                                disTest13 = disTest13;

                            }
                            */
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            #ifdef IMPROVE_EXCLUSIVE_TIP_WITH_PRINT_JUDGE
                            #else
                            if(res != setTemp.end())
                                return true;
                            #endif
                        }
                        if( relation.lowestVertToSupportFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                            if(std::find(relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end(),eleLower.supportAreaItr) != relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end() )
                            {
                                return true;
                            }
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {
                        if(relation.lowestVertToDunpaiFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToDunpaiFaceMap.end())
                        { // 最低点  落在 盾牌区域上  最低点黏连的 盾牌区域 包含了  盾牌点所在的盾牌区域

                            auto& setTemp = relation.lowestVertToDunpaiFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;

                        }
                    }
                }
                else if(eleHigher.atrr==LOWEST_LINE_POINT || eleHigher.atrr==LOWEST_LINE_AROUND_POINT)
                {
                    if(eleLower.atrr==LOWEST_FACE_POINT)
                    {// 最低线上的点  落在 最低面上，

                        if(relation.lowestLineToLowestFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToLowestFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToLowestFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                            /*
                            if(disTest13 < 1e-3 || disTest16 < 1e-3)
                            {
                                //test
                                std::vector<std::vector<OpenMesh::FaceHandle>> vecv;
                                std::vector<std::vector<int>> vecIdv;
                                for(auto& itrTemp:setTemp)
                                {
                                    std::vector<OpenMesh::FaceHandle> vTemp = *itrTemp;
                                    std::vector<int> vIdTemp;
                                    for(auto& temp:vTemp)
                                    {
                                        vIdTemp.push_back(temp.idx());
                                    }
                                    vecv.push_back(vTemp);
                                    vecIdv.push_back(vIdTemp);
                                }
                                std::vector<OpenMesh::FaceHandle> lowestFaceAreaTemp = *eleLower.lowestFaceAreaItr;
                                std::vector<int> lowestFaceAreaIdTemp;
                                for(auto& temp:lowestFaceAreaTemp)
                                {
                                    lowestFaceAreaIdTemp.push_back(temp.idx());
                                }
                                disTest13 = disTest13;
                            }
                                */

                            if(res!= setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {// 最低线上的点  落在 悬垂区域上
                        if(relation.lowestLineToSupportFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToSupportFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToSupportFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低线上的点  落在 悬垂区域上
                        if(relation.lowestLineToDunpaiFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToDunpaiFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
                else if(eleHigher.atrr==LOWEST_FACE_POINT)
                {
                    if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.lowestFaceToSupportFaceMap.find(eleHigher.lowestFaceAreaItr) != relation.lowestFaceToSupportFaceMap.end())
                        {
                            auto& setTemp = relation.lowestFaceToSupportFaceMap[eleHigher.lowestFaceAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.lowestFaceToDunpaiFaceMap.find(eleHigher.lowestFaceAreaItr) != relation.lowestFaceToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.lowestFaceToDunpaiFaceMap[eleHigher.lowestFaceAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
                else if(eleHigher.atrr==SUPPORT_FACE_POINT)
                {
                    if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.supportFaceToDunpaiFaceMap.find(eleHigher.supportAreaItr) != relation.supportFaceToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.supportFaceToDunpaiFaceMap[eleHigher.supportAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
            }


        }
        return false;
    }

#endif
/*
修改逻辑：

if( 性质点相同)
{
    1. 都是 LOWEST_VERT_POINT 点
    1. 都是 LOWEST_VERT_AROUND_POINT点
    2. 都是 LOWEST_LINE_POINT  点
    2. 都是 LOWEST_LINE_AROUND_POINT点
    3. 都是  LOWEST_FACE_POINT
    4. 都是  SUPPORT_FACE_POINT
    5. 都是  DUNPAI_FACE_POINT
}
else 性质不同点
{
    low 点是 LOWEST_VERT_AROUND_POINT 点
        {
        high 是：LOWEST_VERT_POINT ， L ， LOWEST_FACE_POINT，SUPPORT_FACE_POINT，DUNPAI_FACE_POINT
        }
low 点是 LOWEST_VERT_POINT 点
        {
        high 是： L ， LOWEST_FACE_POINT，SUPPORT_FACE_POINT，DUNPAI_FACE_POINT
        }
    low 点是 LOWEST_LINE_AROUND_POINT 点:
        {
        high 是：LOWEST_LINE_POINT，   LOWEST_FACE_POINT，SUPPORT_FACE_POINT，DUNPAI_FACE_POINT
        }
low 点是  LOWEST_LINE_POINT 点:
        {
        high 是： LOWEST_FACE_POINT，SUPPORT_FACE_POINT，DUNPAI_FACE_POINT
        }
    low 点是 LOWEST_FACE_POINT 点:
        {
        high 是：SUPPORT_FACE_POINT，DUNPAI_FACE_POINT
        }
    low 点是 SUPPORT_FACE_POINT，点:
        {
        high 是：DUNPAI_FACE_POINT
        }


}
*/
    #ifdef avoidCode
    bool operator()(const SupportTipWithRelation& ele1,const SupportTipWithRelation& ele2) const
    {

        Traits::Point pointCenter1(5.03065,5.03912,12.0669);
        Traits::Point pointTest2(3.522027,6.279874,12.761656);
        Traits::Point testP4(25.012962, 1.612942, 125.474144); //刺背龙  左边
        Traits::Point testP5(25.112644, 2.062984, 125.368507); //刺背龙  右边
        Traits::Point testP6(20.505314, 2.734534, 120.422424); //刺背龙侧边牙齿
        Traits::Point testP7(-5.37313,-9.06308,5.29102); //高达模型手指位置，简化支撑测试  悬垂点 需要检查这组数据中 最低点的  lowestVertToSupportFaceMap 中的数据为空，调查原因？？？
        Traits::Point testP8(-4.51495,-9.05308,5); // 高达模型手指位置，简化支撑测试  最低点
        Traits::Point testP9(-4.81374,-7.26517,5.39172 ); //最低面性质点
        Traits::Point testP10( -5.96888,-7.26517,5.39624); //悬垂区域性质点
        //Traits::Point testP11(-9.1603,   -9.08567,   9.99999 );//Blastoise_Head 底部最低点
        //Traits::Point testP12(-9.4172,   -8.89279,   9.99999 );//Blastoise_Head 底部最低点

        Traits::Point testP11(-5.81371 ,  13.056,   10); //Blastoise_Head 最低点
        Traits::Point testP12(-5.4367,   12.6326,   10); // Blastoise_Head 最低面上的点
        float disTest1 = Math3DHelper::distance( ele1.point ,testP7);
        float disTest3 = Math3DHelper::distance( ele1.point ,testP8);
        float disTest2 = Math3DHelper::distance( ele2.point ,testP7);
        float disTest4 = Math3DHelper::distance( ele2.point ,testP8);

        float disTest5 = Math3DHelper::distance( ele1.point ,testP9);
        float disTest6 = Math3DHelper::distance( ele1.point ,testP10);
        float disTest7 = Math3DHelper::distance( ele2.point ,testP9);
        float disTest8 = Math3DHelper::distance( ele2.point ,testP10);

        float disTest9 = Math3DHelper::distance( ele1.point ,testP11);
        float disTest10 = Math3DHelper::distance( ele1.point ,testP12);
        float disTest11 = Math3DHelper::distance( ele2.point ,testP11);
        float disTest12 = Math3DHelper::distance( ele2.point ,testP12);

        if(disTest1 < 1e-3)
            disTest1 = disTest1;
        if(disTest2 < 1e-3)
            disTest2 = disTest2;
        if(disTest3 < 1e-3)
            disTest2 = disTest2;
        if(disTest4 < 1e-3)
            disTest2 = disTest2;
        if(disTest1 < 1e-3 && disTest4 < 1e-3)
            disTest1 = disTest1;
        if(disTest3 < 1e-3 && disTest2 < 1e-3)
            disTest1 = disTest1;
        if(disTest5 < 1e-3 && disTest8 < 1e-3)
            disTest1 = disTest1;
        if(disTest6 < 1e-3 && disTest7 < 1e-3)
            disTest1 = disTest1;
        if(disTest9 < 1e-3 && disTest12 < 1e-3)
            disTest1 = disTest1;
        if(disTest10 < 1e-3 && disTest11 < 1e-3) // 修改过滤条件后，这两个点会被其他点过滤，不一定能聚在一块处理
            disTest1 = disTest1;

        const SupportTipWithRelation& eleLowerTest = (ele1.atrr > ele2.atrr)?ele2:ele1;
        const SupportTipWithRelation& eleHigherTest = (ele1.atrr > ele2.atrr)?ele1:ele2;
        Traits::Point testP13( -4.70857,   -3.8674,   6.6958 );
        Traits::Point testP14( -4.54181,   -3.78282,   6.61123  ); //最低线
        float disTest13 = Math3DHelper::distance( eleLowerTest.point ,testP13);
        float disTest14 = Math3DHelper::distance( eleHigherTest.point ,testP14);
        if(disTest13 < 1e-3 && disTest14 < 1e-3)
            disTest13 = disTest13;

        float dis = Math3DHelper::distance( ele1.point ,ele2.point);
        if(dis < 1e-3)
            return true; //靠太近直接过滤
        if(dis > _distance) //挨着很远，不用进行过滤，直接插入set
            return false;
        else //挨着近，判断是否过滤，过滤返回true
        {
            const SupportTipWithRelation& eleLower = (ele1.atrr > ele2.atrr)?ele2:ele1;
            const SupportTipWithRelation& eleHigher = (ele1.atrr > ele2.atrr)?ele1:ele2;


            // SupportTipWithRelation eleLower;
            //  SupportTipWithRelation eleHigher;

            //if(eleLower.atrr == eleHigher.atrr)
            if( ((eleLower.atrr==LOWEST_VERT_POINT) && (eleHigher.atrr==LOWEST_VERT_POINT) ) ||
                ((eleLower.atrr==LOWEST_VERT_AROUND_POINT) && (eleHigher.atrr==LOWEST_VERT_AROUND_POINT) ) ||
                ((eleLower.atrr==LOWEST_LINE_POINT) && (eleHigher.atrr==LOWEST_LINE_POINT) ) ||
                ((eleLower.atrr==LOWEST_LINE_AROUND_POINT) && (eleHigher.atrr==LOWEST_LINE_AROUND_POINT) ) ||
                ((eleLower.atrr==LOWEST_FACE_POINT) && (eleHigher.atrr==LOWEST_FACE_POINT) ) ||
                ((eleLower.atrr==SUPPORT_FACE_POINT) && (eleHigher.atrr==SUPPORT_FACE_POINT) ) ||
                ((eleLower.atrr==DUNPAI_FACE_POINT) && (eleHigher.atrr==DUNPAI_FACE_POINT) ) )
            {//两个点同时为 最低点，或者最低线，或者最低面，或者悬垂面，或者 盾牌点
                if(eleLower.atrr == LOWEST_VERT_AROUND_POINT)
                {
                    if(eleLower.lowestVertH == eleHigher.lowestVertH) //来自同一个局部最低点周围的点，所以需要过滤
                    {
                        return true;
                    }
                    else
                    {
                        // todo  来自不同最低点的加强点， 这个加强点可能落在非悬垂区域，非最低面区域上，所以考虑用连通性判断是否需要过滤，若连通则说明靠得很近的两个加强点，需要过滤一个

                    }
                }
                else if(eleLower.atrr == LOWEST_VERT_POINT )//|| eleLower.atrr == LOWEST_VERT_AROUND_POINT
                {
                    if(eleLower.lowestVertH == eleHigher.lowestVertH) //来自同一个局部最低点周围的点，所以需要过滤
                    {// 同为最低点，若靠近同一个最低点，距离小于阈值则过滤
                        return true;
                    }
                    else
                    {
                        /*
                        //01-kg-f-greatsword-3-helmed-repaired-1_dangenShouzhi.stl 模型有两根手指的两个最低点周边面片共享到了同一个最低面区域，但这个两个点并不在这个最低面上，所以不能做互斥，除非是严格地落在最低面区域上。
                        if(relation.lowestVertToLowestFaceMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestFaceMap.end() && relation.lowestVertToLowestFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的最低面，那么此时因为距离太近也需要过滤掉
                            //if(relation.lowestVertToLowestFaceMap[eleLower.lowestVertH] == relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH])
                               // return true;

                            for(auto itrTemp:relation.lowestVertToLowestFaceMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].begin(),relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }

                        }
                        */
                        if(relation.lowestVertToLowestFaceStrictMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestFaceStrictMap.end() && relation.lowestVertToLowestFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceStrictMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的最低面，那么此时因为距离太近也需要过滤掉
                            /*
                            if(relation.lowestVertToLowestFaceStrictMap[eleLower.lowestVertH] == relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH])
                                return true;
                            */
                            for(auto itrTemp:relation.lowestVertToLowestFaceStrictMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToLowestFaceStrictMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }
                        }
                        if( !((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT))  || ((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT) && dis<1.f && std::abs(ele1.point[2]-ele2.point[2])<1e-5f) ) // 存在完全水平的最低线，上面也会有很多最低点，这些最低点可以密集并列，就像bitshop5模型腰部缝隙密集最低点的相同原理
                        {
                            if(relation.lowestVertToLowestLineMap.find(eleLower.lowestVertH) != relation.lowestVertToLowestLineMap.end() && relation.lowestVertToLowestLineMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestLineMap.end())
                            {
                                //局部最低点（不包含最低点的加强点）来自于相同的最低线，那么此时因为距离太近也需要过滤掉， lowestVertToLowestLineMap 只是关于最低点与最低线的关系，最低点落在最低线上则记录该关系
                                if(relation.lowestVertToLowestLineMap[eleLower.lowestVertH] == relation.lowestVertToLowestLineMap[eleHigher.lowestVertH])
                                    return true;
                            }
                        }

                        /*
                        if(relation.lowestVertToSupportFaceMap.find(eleLower.lowestVertH) != relation.lowestVertToSupportFaceMap.end() && relation.lowestVertToSupportFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceMap.end())
                        {
                             //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                            for(auto itrTemp:relation.lowestVertToSupportFaceMap[eleLower.lowestVertH])
                            {
                                if(std::find(relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH].end() )
                                {
                                    return true;
                                }
                            }
                        }
                        */
                        // 如果两个附近的最低点落在同一个悬垂区域上，其悬垂区域是U型弯曲，最低点落在U 型两端，这时若两端距离很小，且Z轴值几乎相等，那么也会进入以下逻辑被错误过滤，这种情况对于软件设计出的模型可能会出现
                        if( !((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT)) || ((eleLower.atrr==LOWEST_VERT_POINT)&&(eleHigher.atrr==LOWEST_VERT_POINT) && dis<1.f && std::abs(ele1.point[2]-ele2.point[2])<1e-5f) ) //刺背龙模型口中的门牙右边牙齿，注释这行代码会最低点被过滤，但加上这行代码后又会导致 bitshop5 模型腰部出现大量同一个最低面区域的最密集最低点，bitshop5模型腰部缝隙中的密集最低点有个特点就是z轴值完全相等。
                        {//在两个点不同时为 最低点时，可以进行以下过滤，同时为最低点时则需要保留，虽然两个最低点挨得很近也需要保留
                            if(relation.lowestVertToSupportFaceStrictMap.find(eleLower.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end() && relation.lowestVertToSupportFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end())
                            {
                                //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                                //
                                for(auto itrTemp:relation.lowestVertToSupportFaceStrictMap[eleLower.lowestVertH])
                                {
                                    if(std::find(relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end(),itrTemp) != relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end() )
                                    {
                                        return true;
                                    }
                                }
                            }
                        }

                    }
                }
                else if(eleLower.atrr == LOWEST_LINE_AROUND_POINT)
                {
                    if(eleLower.lowestLineGroupIndex == eleHigher.lowestLineGroupIndex)
                    { //两个最低线加强点 同属于相同的一组最低线
                        return true;
                    }
                    else
                    {
                        //todo 空间上如果联通则过滤

                    }
                }
                else if(eleLower.atrr == LOWEST_LINE_POINT )//  || eleLower.atrr == LOWEST_LINE_AROUND_POINT
                {
                    if(eleLower.lowestLineGroupIndex == eleHigher.lowestLineGroupIndex)
                    { //两个点同属于相同的最低线
                        return true;
                    }
                }
                else if(eleLower.atrr == LOWEST_FACE_POINT)
                {// 两个点同属于相同的最低面
                    if(eleLower.lowestFaceAreaItr == eleHigher.lowestFaceAreaItr)
                    {
                        return true;
                    }
                }
                else if(eleLower.atrr == SUPPORT_FACE_POINT)
                {// 两个点同属于相同的悬垂面
                    if(eleLower.supportAreaItr == eleHigher.supportAreaItr)
                    {
                        return true;
                    }
                }
                else if(eleLower.atrr==DUNPAI_FACE_POINT)
                { //两个点 都属于盾牌 区域
                    if(eleLower.dunpaiAreaItr == eleHigher.dunpaiAreaItr)
                    {
                        return true;
                    }
                }
            }

            else // 两个点的性质不同的情况下
            {
                if(eleHigher.atrr == LOWEST_VERT_AROUND_POINT)
                {
                    if( eleLower.atrr==LOWEST_VERT_POINT)
                    {
                        if(eleLower.lowestVertH == eleHigher.lowestVertH) //加强点是 最低点 的周围加强点，直接过滤 加强点
                        {
                            return true; //???? 注意此处是过滤  加强点，不能过滤最低点
                        }
                        else
                        {
                            // 考虑保留这个加强点
                            // todo  来自不同最低点的加强点， 这个加强点可能落在非悬垂区域，非最低面区域上，所以考虑用连通性判断是否需要过滤，若连通则说明靠得很近的两个加强点，需要过滤一个

                        }
                    }
                    else if(eleLower.atrr==LOWEST_LINE_AROUND_POINT)
                    {

                    }
                    else if(eleLower.atrr==LOWEST_LINE_POINT)
                    {

                    }
                    else if(eleLower.atrr==LOWEST_FACE_POINT)
                    {

                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {

                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {

                    }
                }
                else if(eleHigher.atrr==LOWEST_VERT_POINT ) // || eleHigher.atrr == LOWEST_VERT_AROUND_POINT
                {
                    if( eleLower.atrr==LOWEST_LINE_AROUND_POINT)
                    {

                    }
                    else if(eleLower.atrr==LOWEST_LINE_POINT ) // || eleLower.atrr==LOWEST_LINE_AROUND_POINT
                    {
                        if(relation.lowestVertToLowestLineMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestLineMap.end())
                        { // 局部最低点eleHigher.lowestVertH 落在 最低线eleLower.lowestLineGroupIndex 上
                            if(relation.lowestVertToLowestLineMap[eleHigher.lowestVertH]==eleLower.lowestLineGroupIndex)
                                return true;
                        }
                    }
                    else if(eleLower.atrr==LOWEST_FACE_POINT)
                    {

                        if(relation.lowestVertToLowestFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToLowestFaceMap.end())
                        {
                            auto& setTemp = relation.lowestVertToLowestFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }

                        //最低点的球体范围内衔接有 最低面，则认为该最低点邻接最低面，但实际中最低面有着与最低点同等的重要性，都不允许悬空加不上支撑，所以做空间排它性时不要对它们之间做排他处理。
                        return false;
                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {
                        //高达模型手指位置，简化支撑测试  悬垂点 需要检查这组数据中 最低点的  lowestVertToSupportFaceMap 中的数据为空，调查原因？？？
                        if(relation.lowestVertToSupportFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceMap.end())
                        { // 最低点  落在 悬垂面上
                            auto& setTemp = relation.lowestVertToSupportFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                        if( relation.lowestVertToSupportFaceStrictMap.find(eleHigher.lowestVertH) != relation.lowestVertToSupportFaceStrictMap.end())
                        {
                            //局部最低点或最低点的加强点来自于相同的悬垂面，那么此时因为距离太近也需要过滤掉
                            if(std::find(relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].begin(),relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end(),eleLower.supportAreaItr) != relation.lowestVertToSupportFaceStrictMap[eleHigher.lowestVertH].end() )
                            {
                                return true;
                            }
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {
                        if(relation.lowestVertToDunpaiFaceMap.find(eleHigher.lowestVertH) != relation.lowestVertToDunpaiFaceMap.end())
                        { // 最低点  落在 盾牌区域上  最低点黏连的 盾牌区域 包含了  盾牌点所在的盾牌区域

                            auto& setTemp = relation.lowestVertToDunpaiFaceMap[eleHigher.lowestVertH];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;

                        }
                    }
                }
                else if( eleHigher.atrr==LOWEST_LINE_AROUND_POINT)
                {
                    if(eleLower.atrr==LOWEST_LINE_POINT)
                    {

                    }
                    else if(eleLower.atrr==LOWEST_FACE_POINT)
                    {

                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {

                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {

                    }
                }
                else if(eleHigher.atrr==LOWEST_LINE_POINT ) // || eleHigher.atrr==LOWEST_LINE_AROUND_POINT
                {
                    if(eleLower.atrr==LOWEST_FACE_POINT)
                    {// 最低线上的点  落在 最低面上，
                        if(relation.lowestLineToLowestFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToLowestFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToLowestFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.lowestFaceAreaItr);
                            if(res!= setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {// 最低线上的点  落在 悬垂区域上
                        if(relation.lowestLineToSupportFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToSupportFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToSupportFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低线上的点  落在 悬垂区域上
                        if(relation.lowestLineToDunpaiFaceMap.find(eleHigher.lowestLineGroupIndex) != relation.lowestLineToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.lowestLineToDunpaiFaceMap[eleHigher.lowestLineGroupIndex];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
                else if(eleHigher.atrr==LOWEST_FACE_POINT)
                {
                    if(eleLower.atrr==SUPPORT_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.lowestFaceToSupportFaceMap.find(eleHigher.lowestFaceAreaItr) != relation.lowestFaceToSupportFaceMap.end())
                        {
                            auto& setTemp = relation.lowestFaceToSupportFaceMap[eleHigher.lowestFaceAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.supportAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                    else if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.lowestFaceToDunpaiFaceMap.find(eleHigher.lowestFaceAreaItr) != relation.lowestFaceToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.lowestFaceToDunpaiFaceMap[eleHigher.lowestFaceAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
                else if(eleHigher.atrr==SUPPORT_FACE_POINT)
                {
                    if(eleLower.atrr==DUNPAI_FACE_POINT)
                    {// 最低面上的点  落在 悬垂区域上
                        if(relation.supportFaceToDunpaiFaceMap.find(eleHigher.supportAreaItr) != relation.supportFaceToDunpaiFaceMap.end())
                        {
                            auto& setTemp = relation.supportFaceToDunpaiFaceMap[eleHigher.supportAreaItr];
                            auto res = std::find(setTemp.begin(),setTemp.end(),eleLower.dunpaiAreaItr);
                            if(res != setTemp.end())
                                return true;
                        }
                    }
                }
            }


        }
        return false;
    }
#endif



};

class NoDepencyEdgeHashCal
{
public:
    size_t operator()(const std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>& v) const
    {
        return 1;
    }
};
class NoDepencyEdgeComparator
{
public:

    bool operator()(const std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>& ele1,const std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>& ele2) const
    {
        //判断点是否在线段内部
        auto isPOnlineFun = [&](const std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>& line,const TreeSupportLib_ClipperLib::IntPoint& p)->bool{
            TreeSupportLib_ClipperLib::DoublePoint dir1 = {double(p.X-ele1.second.X) , double(p.Y-ele1.second.Y)};
            TreeSupportLib_ClipperLib::DoublePoint dir2 = {double(p.X-ele2.second.X) , double(p.Y-ele2.second.Y)};
            double cosValue = dir1.X*dir2.X + dir1.Y*dir2.Y;
            if(cosValue < 0) //若存在P 点与 线段的端点重合则 cosValue 的值会为 0
            {
                if( (std::abs(line.first.X-p.X )<10 &&
                     std::abs(line.first.Y-p.Y )<10 ) ||
                    (std::abs(line.second.X-p.X )<10 && std::abs(line.second.Y-p.Y )<10 ) )
                { //出现与端点接近重合的现象
                    return false;
                }
                else
                {
                    return true;
                }
            }
            else
            {
                return false;
            }
            return false;
        };

        if(std::abs(ele1.first.X-ele2.first.X )<10 &&
            std::abs(ele1.first.Y-ele2.first.Y )<10 &&
            std::abs(ele1.second.X-ele2.second.X )<10 &&
            std::abs(ele1.second.Y-ele2.second.Y )<10
            )
            return true;
        else
        {
            TreeSupportLib_ClipperLib::DoublePoint dir1 = {double(ele1.first.X-ele1.second.X) , double(ele1.first.Y-ele1.second.Y)};
            TreeSupportLib_ClipperLib::DoublePoint dir2 = {double(ele2.first.X-ele2.second.X) , double(ele2.first.Y-ele2.second.Y)};

            double f1 = 1 *1.0/ std::sqrt( dir1.X*dir1.X + dir1.Y*dir1.Y );
            double f2 = 1 *1.0/ std::sqrt( dir2.X*dir2.X + dir2.Y*dir2.Y );
            dir1.X = dir1.X*f1; //*std::abs(m_delta) ; //dir1 单位化
            dir1.Y = dir1.Y*f1;//*std::abs(m_delta);
            dir2.X = dir2.X*f2; //*std::abs(m_delta) ; //dir1 单位化
            dir2.Y = dir2.Y*f2;
            double cosValue = std::abs(dir1.X*dir2.X + dir1.Y*dir2.Y); //+1 或者 -1 则为平行
            if(std::abs( std::abs(cosValue)-1)< std::cos(Math3DHelper::angleToRadian(1))) //两个向量平行
            {
                // ele1 是输入set中需要比较的对象，ele2 是set中已经有的对象， 没有固定的谁是set中已有的元素
                if(isPOnlineFun(ele1,ele2.first) || isPOnlineFun(ele1,ele2.second) || isPOnlineFun(ele2,ele1.first) || isPOnlineFun(ele2,ele1.second) )
                {
                    return true; //ele1 与 ele2 存在交集
                }
                else
                {
                    return false;
                }
            }
            else
            {
                return false;
            }
        }
        return false;
    }
};

///////////////////////////////////////采样 end


class TreeSupportSearchTip
{

public:
    //需要最低点最低线周围面片的 searchSupportArea
    bool searchSupportArea( MyMesh& mesh, GeomTrianglesType type,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMap,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMap,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut);
    bool searchSupportArea( MyMesh& mesh,GeomTrianglesType type, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut);
     //需要最低点最低线周围面片的 searchSupportArea
    bool searchSupportAreaMerge( MyMesh& mesh, GeomTrianglesType type ,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut);
    bool searchSupportAreaMerge( MyMesh& mesh,GeomTrianglesType type, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut);

    bool searchPartAreaMerge( MyMesh& mesh,GeomTrianglesType type, std::vector<OpenMesh::FaceHandle>& supportAndLowestFaceS,std::vector<OpenMesh::FaceHandle>& supportFaceS,std::vector<OpenMesh::FaceHandle>& lowestFaceS,std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceS,std::vector<OpenMesh::FaceHandle>& upFaceS,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVVOut,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVVOut,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVVOut,std::vector<OpenMesh::VertexHandle>& supportVertVOut,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVVOut,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesVOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut,bool isNeedFilterMinArea=true);
    bool searchPartAreaMerge( MyMesh& mesh, GeomTrianglesType type,std::vector<OpenMesh::FaceHandle>& supportAndLowestFaceS,std::vector<OpenMesh::FaceHandle>& supportFaceS,std::vector<OpenMesh::FaceHandle>& lowestFaceS,std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceS,std::vector<OpenMesh::FaceHandle>& upFaceS,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVVOut,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVVOut,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVOut,std::vector<OpenMesh::VertexHandle>& supportVertVOut,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVVOut,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesVOut,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut);

    bool seperatorFaces(MyMesh& mesh,int type,std::vector<OpenMesh::FaceHandle> allFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& faceAreaSet);
    bool findSupportFacesArea(MyMesh& mesh,std::vector<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetIn,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut);
    bool findSupportAndLowestFacesArea(MyMesh& mesh,std::vector<OpenMesh::FaceHandle>& supportAndLowestFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,bool isNeedFilterMinArea=true);

    bool findLowestVert(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);
    bool findLowestVert_oldSuc(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);
    bool findLowestVertFast_normal(MyMesh& mesh, std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::vector<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);
    bool findLowestVertFast(MyMesh& mesh, std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::vector<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::FaceHandle>& lowestFaceSet,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<OpenMesh::VertexHandle>& supportVertVOut);

    bool findLowestVertFast_pre(MyMesh& mesh, std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::vector<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);


    bool findLowestVertFastOld1(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);
    bool findLowestVertFastOld2(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut);


    bool findSupportLine(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV);
    bool findSupportLineFast(MyMesh& mesh,std::vector<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::vector<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV);

    bool findLowestFace(MyMesh& mesh,std::vector<OpenMesh::FaceHandle>& allSupportFaceSet,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV, std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut);

    bool filterSelfStableLowestLine(MyMesh& mesh,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV, std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVVOut);
    bool filterSelfStableLowestLineOld(MyMesh& mesh,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV, std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVVOut);
    bool filterLowestPoint(MyMesh& mesh,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::vector<OpenMesh::VertexHandle>& supportVertVRemainOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut);

    bool filterLowestPointOld(MyMesh& mesh,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::vector<OpenMesh::VertexHandle>& supportVertVRemainOut);

    bool addNewTips(MyMesh& mesh,VertLineFaceRelation& spaceRelation,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& preSupportTipDescV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& newSupportTipDescV, std::vector<SupportTip>& supportTipVOut,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescVOut,bool isPreview=false);

    //bool samplingTipsNew(MyMesh& mesh,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::vector<OpenMesh::FaceHandle>>& m_supportDunPaiFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut);
    // m_lowestVertToRangeFaceMap,m_lowestLinesToRangeFaceMap 最低点，最低线周围的面片数据在 samplingTipsNewMerge 时才计算出来，但导入场景文件，构造mesh的setmode() 中就需要用到，所以会增加需要计算最低点最低线周围面片的  searchSupportArea 函数
    bool samplingTipsNewMerge(MyMesh& mesh,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut);
    bool samplingTipsNew(MyMesh& mesh,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut);
    bool samplingPartAreaTipsNewMerge(MyMesh& mesh,std::map<int,std::vector<QVector3D>>& faceToTipsMapIn,float error,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut);
    bool samplingPaintLineTipsNewMerge(MyMesh& mesh,float paintLineIntervalDis,std::map<int,std::vector<QVector3D>>& faceToTipsMapIn,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut);

    bool samplingFaceTips(MyMesh& mesh, const std::vector<OpenMesh::FaceHandle>& supportArea, std::vector<SupportTip>& faceSamplingPointV);
    bool samplingOneFaceTips(MyMesh& mesh,OpenMesh::FaceHandle face,float samplingDensity, std::vector<SupportTip>& faceSamplingPointV);

    bool searchLowestVertAroundFaces(MyMesh& mesh,OpenMesh::VertexHandle centerVert,std::set<OpenMesh::FaceHandle>& faceInBallVecOut);

    bool samplingLowestVertTips(MyMesh& mesh,OpenMesh::VertexHandle centerVert,std::set<OpenMesh::FaceHandle>& faceInBallVec,std::vector<SupportTip>& vertAroundTip);
    bool samplingSupportFaceAreasTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV);
    bool samplingSupportFaceAreasTipsFastNew(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV);
    bool samplingSupportFaceAreasTipsFastNewMerge(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipVOut,std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& lowestFaceTipVOut);
    bool bindTipToArea(MyMesh& mesh, std::map<int,std::vector<QVector3D>>& faceToTipsMapIn,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipVOut,std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& lowestFaceTipVOut);
    bool searchBoundaryBetweenSupportFaceAreaAndLowestFaceArea(MyMesh& mesh,std::vector<int>& lowestFaceIdAreaIn,std::vector<int>& supportFaceIdAreaIn,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& innerBoundaryV);

    bool searchLowestLineAroundFaces(MyMesh& mesh,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& lineRangeFaceVOut);

    bool isNeedSamplingLowestLineTips(MyMesh& mesh,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV);

    bool samplingLowestLineTips(MyMesh& mesh,int index,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineNoFilterRangeFaceVIn,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineRangeFaceV,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV,std::vector<SupportTip>& lowestLinesAroundTip);
    bool samplingLowestFaceTips(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,LowestFaceAreaDescribe& supportLowestFaceDes,std::vector<SupportTip>& lowestOneFaceAreaTip);
    bool samplingLowestFaceTipsNew(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,LowestFaceAreaDescribe& supportLowestFaceDes,std::vector<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<SupportTip>& lowestOneFaceAreaTip);
    bool samplingDunpaiFaceTipsNew(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportDunPaiFaceV,std::vector<SupportTip>& dunpaiOneFaceAreaTip);

    bool getLowestLineRangeFace(MyMesh& mesh,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineRangeFaceVOut,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineNoFilterRangeFaceVOut);

    bool calSpaceRelation(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMap,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,VertLineFaceRelation& relationOut);

    void clearTreeSupportTipSearch();
    void clearTreeSupportTipSearchByCancelAddTree();

    void initTreeSupportSearchTip(ProcessManager* processManegerPtr,TreeSupportCollisionHelper* collisionCheckHelplerTemp,std::shared_ptr<TreeSupportModelMesh> modelMeshPtr);

    void boundary2DInterpolation(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<QVector2D>>& contoursOut);

    bool calTipThickness(MyMesh& mesh,std::vector<SupportTip>& supportTipV);
private:
    bool isLowestFaceAreaImpendency(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec);
    bool getLowestFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVec,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle> >>& noImdepencyCloseLinePairVecOut, std::set<int>& insideNoImdepencyboundaryIndexSetOut);
    bool getSupportFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec, int& outsideBoundaryIndex,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVec,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut);
    bool getSupportFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec,std::vector<int>& needFilterAllNoImpencyBoundarIndexVIn, std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVec,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut, std::set<int>& insideBoundaryIndexSetOut);
    bool getSupportAndLowestFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec,std::vector<int>& needFilterAllNoImpencyBoundarIndexVIn, std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVec,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut, std::set<int>& insideBoundaryIndexSetOut);
    bool isReinforceVertSelfSupportStable(MyMesh& mesh,OpenMesh::VertexHandle lowestVertHandle,OpenMesh::VertexHandle reinforceVertHandle,std::set<Traits::Point>& pointCheckSet ,std::set<OpenMesh::FaceHandle>& filterFaceSet);
    bool isLowestVertSelfSupportStable(MyMesh& mesh,OpenMesh::VertexHandle lowestVertHandle,std::set<Traits::Point>& pointCheckSet);
    bool getOppositeNoImpendencyBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVecOut,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut);


    bool isDowmSupportFace(MyMesh& mesh,OpenMesh::FaceHandle upFace,OpenMesh::HalfedgeHandle upFaceHf);
    bool isDowmFlexFaceHf(MyMesh& mesh,OpenMesh::FaceHandle seedFace,OpenMesh::HalfedgeHandle seedFaceHf);
    bool filterSelfSupportOpenContour(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenboundaryResVec,std::set<int>& insideNoImdepencyboundaryIndexSet,std::vector<std::pair<int,int>>& validNoImdepencyOpenboundaryIndexV,int faceArea=-1);
    bool filterSelfSupportOpenContourForLowestFaceArea(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& faceArea,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenboundaryResVec,std::vector<int>& validNoImdepencyOpenboundaryIndexV);
    bool isInsideSelfSupportOpenContourByRayDetection(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceArea,int noImdepencyOpenboundaryIndex);
    bool isInsideSelfSupportOpenContourByRayDetectionNew(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceArea,int noImdepencyOpenboundaryIndex);

    bool isOutsideSelfSupportOpenContourByRayDetection(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceAreaIndex,int noImdepencyOpenboundaryIndex, std::vector<QVector3D>& rayOriginalPointVec);
    bool isOutsideSelfSupportOpenContourByRayDetectionNew(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceAreaIndex,int noImdepencyOpenboundaryIndex, std::vector<QVector3D>& rayOriginalPointVec);
    bool filterTwoSideOpenContour(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,int areaIndex,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenboundaryResVec,std::set<int>& insideNoImdepencyboundaryIndexSet,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenboundaryResVecOut,std::set<int>& insideNoImdepencyboundaryIndexSetOut);


    bool isSelfSupportOpenContour(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceArea,int noImdepencyOpenboundaryIndex);
    bool filterSingleExpandRegion(TreeSupportLib_ClipperLib::Path& pathTemp1,TreeSupportLib_ClipperLib::Path& srcPoly,TreeSupportLib_ClipperLib::Path& pathTemp2);
    bool contoursADecreaseOpenB(MyMesh& mesh, int faceAreaIndex,const std::vector<OpenMesh::FaceHandle>& supportArea,std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursB,std::vector<bool>& validIsLeftDirVec,const std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator>& nodepencyEdgeSet,float offsetDis,TreeSupportLib_ClipperLib::Paths& clip_pathsBOffset,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetOriginalPath,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetIntersectionPath ,TreeSupportLib_ClipperLib::Paths& output_paths);
    //bool contoursADecreaseOpenB(std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursB,int outsideBoundaryIndex,std::vector<std::vector<QVector3D>>& noImdepencyContourVec,int filterIndex,float offsetDis,TreeSupportLib_ClipperLib::Paths& clip_pathsBOffset,TreeSupportLib_ClipperLib::Paths& output_paths);
    bool filterNoImdepencyCurContour(std::vector<std::vector<QVector3D>> &contoursBIn,std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV );
    bool filterNoImdepencyCurContour(std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV );
    bool filterNoImdepencyCurContourNew(std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV,    std::vector<std::vector<QVector3D>>& noImdepencyContourVecCalOut);
    bool filterNoImdepencyCurContourBySortNew(std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV , std::vector<std::vector<QVector3D>>& noImdepencyContourVecCalOut);

    bool filterNoImdepencyCurContourOld(std::vector<std::vector<QVector3D>> &contoursBIn,std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV );
    bool getBoundarySamplingPoint(std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<Traits::Point>& pointVec);
    bool getBoundaryPathsSamplingPoint(TreeSupportLib_ClipperLib::Paths& paths,std::vector<std::vector<Traits::Point>>& contoursOut);

    void getBoundaryTip(MyMesh& mesh, std::vector<int>& faceIdArea,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec, std::vector<SupportTip>& boundarySupportTipVecOut,int faceAreaIndexTest,int cntTempTest,int typeTest);
    void getPreAfterBoundaryTip(MyMesh& mesh, std::vector<int>& faceIdArea,std::vector<std::tuple<bool,TreeSupportLib_ClipperLib::Paths,TreeSupportLib_ClipperLib::Paths,float,bool,TreeSupportLib_ClipperLib::Paths,std::vector<TreeSupportLib_ClipperLib::Paths>,TreeSupportLib_ClipperLib::Paths,std::vector<std::vector<TreeSupportLib_ClipperLib::Paths>> >>& classifyContoursPolygonPreAfterVec,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVecOut,int faceAreaIndexTest,int cntTempTest,int typeTest);
    void getOnePathsBoundaryTip(MyMesh& mesh,std::vector<int>& faceIdArea,TreeSupportLib_ClipperLib::Paths& paths,std::vector<SupportTip>& contoursSupportTipVecOut);

    bool filterAreaTips(std::vector<SupportTip>& boundarySupportTipVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut);

    bool filterAreaTipsForLowestFace(MyMesh& mesh, std::vector<int>& faceIdArea,std::vector<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<SupportTip>& boundarySupportTipVec,std::vector<SupportTip>& faceSamplingPointV,float kdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFace(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<SupportTip>& boundarySupportTipVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew6(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut);

    bool filterAreaTipsForSupportAndLowestFaceNew7(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew8(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew(MyMesh& mesh,int faceAreaIndex,bool isNeedBoundaryFilter,std::vector<int>& faceIdArea,std::vector<std::set<OpenMesh::FaceHandle>>& seperatorlowestFaceAreaVIn,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::vector<QVector3D>>& validNoImdepencyOpenContourThickVec,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew11(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut);

    bool filterAreaTipsForSupportAndLowestFaceNew10(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut);

    bool filterAreaTipsForSupportAndLowestFaceNew9(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew5(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew2(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew3(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut);
    bool filterAreaTipsForSupportAndLowestFaceNew4(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut);

    bool filterAreaTipsForSupportAndLowestFaceNewWithReiforeLowestArea(MyMesh& mesh,int faceAreaIndex,bool isNeedBoundaryFilter,std::vector<int>& faceIdArea,std::vector<std::set<OpenMesh::FaceHandle>>& seperatorlowestFaceAreaVIn,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::vector<QVector3D>>& validNoImdepencyOpenContourThickVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<Traits::Point>& lowestFaceAreaNoImdepencyBoundaryPointVec,std::vector<SupportTip>& supportAreaAndLowestAreaInnerBoundaryPointVec,std::vector<SupportTip>& areaFliterTipOut);


    void combineAllAreaTip(
        MyMesh& mesh,
        std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV,
        std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>>& lowestFaceAreaTipVec,
        std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,
        std::vector<OpenMesh::VertexHandle>& lowestVertV,
        std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> >& vertAroundTipVec,
        std::vector<std::pair<int,std::vector<SupportTip>>>& lowestLinesAroundTipVec,
        std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>>& dunpaiAreaTipVec,
        VertLineFaceRelation& spaceRelation,
        float lowestAnchorDistance,
        float lowestFaceAnchorDistance,
        float anchorDistance,
        bool isNewTipsAddSampling,
        std::vector<SupportTip>& supportTipV,
        std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV
        );

    void combineAllAreaTipForPartArea(
        MyMesh& mesh,
        std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV,
        std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>>& lowestFaceAreaTipVec,
        std::vector<SupportTip>& lowestEdgeSupportTipVCloud,
        std::vector<SupportTipWithRelation>& lowestEdgeVSupportTipWithRelationVCloud,
        std::vector<SupportTip>& lowestVertSupportTipVCloud,
        std::vector<SupportTipWithRelation>& lowestVertVSupportTipWithRelationVCloud,
        std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> >& vertAroundTipVec,
        std::vector<std::pair<int,std::vector<SupportTip>>>& lowestLinesAroundTipVec,
        std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>>& dunpaiAreaTipVec,
        VertLineFaceRelation& spaceRelation,
        float lowestAnchorDistance,
        float lowestFaceAnchorDistance,
        float anchorDistance,
        bool isNewTipsAddSampling,
        std::vector<SupportTip>& supportTipV,
        std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV
            );
    void selectTipFromAllAreaTip(MyMesh& mesh,std::vector<SupportTip>& supportTipVCloud,VertLineFaceRelation& spaceRelation, std::vector<SupportTipWithRelation>& supportTipWithRelationVCloud,       float lowestAnchorDistance,
                                                       float lowestFaceAnchorDistance,
                                                       float anchorDistance,
                                                       int lowestPSize,
                                                       int lowestEdgePSize,
                                                       int lowestVertAroudPSize,
                                                       int lowestLineAroudPSize,
                                                       int lowestFacePSize,
                                                       int supporFacePSize,
                                                       int dunpaiFacePSize,
                                 std::set<int>& remainSupportTipIndexVOut);
    void selectTipFromAllAreaTipWithPrintJudge(MyMesh& mesh,std::vector<SupportTip>& supportTipVCloud,VertLineFaceRelation& spaceRelation, std::vector<SupportTipWithRelation>& supportTipWithRelationVCloud,       float lowestAnchorDistance,
                                 float lowestFaceAnchorDistance,
                                 float anchorDistance,
                                 int lowestPSize,
                                 int lowestEdgePSize,
                                 int lowestVertAroudPSize,
                                 int lowestLineAroudPSize,
                                 int lowestFacePSize,
                                 int supporFacePSize,
                                 int dunpaiFacePSize,
                                 std::set<int>& remainSupportTipIndexVOut);
    bool judgeFilterRangeSupportTip(MyMesh& mesh,float distance, const SupportTipWithRelation& ele1,const SupportTip& supportEle1 ,const SupportTipWithRelation& ele2,const SupportTip& supportEle2, SupportTip& supportTipFilterOut);
    bool judgeFilterRangeSupportTipPlugWithPrintJudge(MyMesh& mesh,float lowestAnchorDistance,float lowestFaceAnchorDistance, float anchorDistance,const SupportTipWithRelation& ele1,const SupportTip& supportEle1In ,const SupportTipWithRelation& ele2,const SupportTip& supportEle2In, SupportTip& supportTipFilterOut);
    bool judgeFilterRangeSupportTipPlug(MyMesh& mesh,float lowestAnchorDistance,float lowestFaceAnchorDistance, float anchorDistance,const SupportTipWithRelation& ele1,const SupportTip& supportEle1In ,const SupportTipWithRelation& ele2,const SupportTip& supportEle2In, SupportTip& supportTipFilterOut);

    bool isTipAround(MyMesh& mesh,float ballR,const SupportTip& supportEle1, const SupportTip& supportEle2);
    bool judgeFilterRangeNoPologySupportTip(MyMesh& mesh,float lowestAnchorDistance,float lowestFaceAnchorDistance, float anchorDistance, const SupportTipWithRelation& ele1,const SupportTip& supportEle1In ,const SupportTipWithRelation& ele2,const SupportTip& supportEle2In, SupportTip& supportTipFilterOut);
    bool isTipCanSupportAnother(MyMesh& mesh,Traits::Point p1In,Traits::Point p2In);
    bool isTipCanSupportAnother(MyMesh& mesh,Traits::Point p1In,Traits::Point p2In,float heigth);
    bool isTipCanSupportAnother2(MyMesh& mesh,Traits::Point p1In,Traits::Point p2In,float heigth);

    bool simpleTip(std::vector<SupportTip>& tipPointVIn,std::vector<SupportTip>& tipPointVOut);


private:
    void isStopTipSearch();


public:
    /*
    std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle> > m_supportAndLowestFaceSMap; //为解决 支撑简化-偏移.stl 的临时添加字段
    std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle> > m_supportFaceSMap;
    std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle> > m_lowestFaceSMap;
    std::map<GeomTrianglesType,std::set<OpenMesh::FaceHandle>> m_bigDegreeDownFaceSMap;
*/

    // m_supportAndLowestFaceSMap 存放的是所有的 支撑区域的的面片，包含了极小面积支撑区域
    std::map<GeomTrianglesType,std::vector<OpenMesh::FaceHandle> > m_supportAndLowestFaceSMap; //为解决 支撑简化-偏移.stl 的临时添加字段
    std::map<GeomTrianglesType,std::vector<OpenMesh::FaceHandle> > m_supportFaceSMap;
    std::map<GeomTrianglesType,std::vector<OpenMesh::FaceHandle> > m_lowestFaceSMap;
    std::map<GeomTrianglesType,std::vector<OpenMesh::FaceHandle>> m_bigDegreeDownFaceSMap;

    TreeSupportCollisionHelper* collisionCheckHelpler;

    std::vector<std::pair<QVector3D,int>> m_lowestVertSupportPointV;  //这些是顶点用于输出到界面上 ，用于调试用的，用户不停地追加支撑停止再追加支撑，对这几个vector 产生的影响不去考虑。不会影响数据的有效性
    std::vector<std::pair<QVector3D,int>> m_lowestLineSupportPointV;
    std::vector<std::pair<QVector3D,int>> m_lowestVertAroundSupportPointV;
    std::vector<std::pair<QVector3D,int>> m_lowestLineAroundSupportPointV;
    std::vector<std::pair<QVector3D,int>> m_lowestFaceImpendencySupportPointV;
    std::vector<std::pair<QVector3D,int>> m_lowestFaceNoImpendencySupportPointV;
    std::vector<std::pair<QVector3D,int>> m_supportAreaSupportPointV;
    std::vector<std::pair<QVector3D,int>> m_dunpaiSupportPointV;


    std::map<int,std::pair<bool,float>> m_tipThicknessMap;  //tipId== -1 留给预览添加支撑使用，预览模式也需要这个计算深度，否则预览和 实际确定生成支撑的前后形态不一样。
    //一个悬垂面区域的迭代器 映射到 这个区域外边缘的非悬垂边的集合
   // std::map<std::set<std::vector<OpenMesh::FaceHandle>>::const_iterator,std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator>> m_supportAreaToNoDepencyBoundaryMap;
     std::map<int,std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator>> m_supportAreaToNoDepencyBoundaryMap;
    std::map<int,std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator>> m_LowestFaceAreaToNoDepencyBoundaryMap;


    ProcessManager* m_processManegerPtr;
    std::shared_ptr<TreeSupportModelMesh> m_modelMeshPtr;

};



#endif
