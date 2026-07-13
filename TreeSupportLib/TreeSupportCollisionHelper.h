#ifndef TREESUPPORTCOLLISIONHELPER_H
#define TREESUPPORTCOLLISIONHELPER_H

#include "Mesh/modelmeshmanager.h"
#include "Mesh/meshCommonArg.h"
#include "StructImpTreeSupportDef.h"
#include "TreeSupportLibExport.h"
#include "Utils/clipper.hpp"
#include <QList>
#include "Utils/Bvh/BvhInterface.h"
#include "Utils/Bvh/EmbreeInterface.h"
#include "Utils/Bvh/BVHCompInterface.h"

#include <unordered_set>
#include <QMatrix4x4>
#include "Utils/kdTree/KdTree.h"
#include "TreeSupportConfigHelper.h"


class TreeSupportCollisionHelper
{
public:
    bool checkSegmentGroupCollisionMerge(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,Traits::Point coneDir,int port,std::vector<std::pair<Traits::Point,Traits::Point>>& segmentVec,float firstInsectError, bool& isSomeSegInModel,float heightError=0.f);
    bool checkSegmentGroupCollision(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,Traits::Point coneDir,int port,std::vector<std::pair<Traits::Point,Traits::Point>>& segmentVec,float firstInsectError, bool& isSomeSegInModel,float heightError=0.f,QVector3D& intersect_pt=funParaInit);
    float getAntiCollisionR(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,float antiCollision);
    bool checkConeCollision(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel,QVector3D& intersect_pt=funParaInit);

    bool checkConeCollisionWithError(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel,float heightError=0.f,float coneCollErrorScal=TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal,QVector3D& intersect_pt=funParaInit);

    bool checkConeCollision(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port);

    bool checkConeCollisionWithError(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port);
    bool checkUplinkCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,float heightError=0.f,float coneCollErrorScal=TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal);
    bool checkUplinkTopPartCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,bool isprint=false);
    bool checkUplinkMidPartCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,float midPartLen,float antiCollision);
    bool checkUplinkMidPartCollisionWithError(Traits::Point errorLineCircleCenter, float errorLineCircle,Traits::Point midPartLineCircleCenter,float midLineCircle,int port);

    bool checkOneLineSupportCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,float midPartLen,float antiCollision);
    bool checkLinkCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,float midPartLen,float antiCollision,bool isprint=false);

    bool checkConeDoubleCollisionWithError(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,float heightError=0.f,float coneCollErrorScal=TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal);

    bool checkSegmentCollision(std::pair<Traits::Point,Traits::Point> seg,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r, bool& isSomeSegInModel);
    bool checkSegmentCollision(std::pair<Traits::Point,Traits::Point> seg, Traits::Point& intersect_pt,bool& isSomeSegInModel);
    bool checkSegmentCollisionWithError(std::pair<Traits::Point,Traits::Point> seg,float error,Traits::Point& intersect_pt, bool& isSomeSegInModel);

    bool checkSegmentCollision(std::pair<Traits::Point,Traits::Point> seg,Traits::Point& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel);
    bool checkSegmentCollisionWithError(std::pair<Traits::Point,Traits::Point> seg,float error,Traits::Point& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel);
    bool checkSegmentCollisionFront(std::pair<Traits::Point,Traits::Point> seg,Traits::Point& intersect_pt,size_t& intersect_id);
    bool checkSegmentInsideModel(std::pair<Traits::Point,Traits::Point> seg);


    bool checkRayCollision(Traits::Point originalPoint,Traits::Point dir);
    bool checkRayCollision(Traits::Point originalPoint,Traits::Point dir,Traits::Point& intersect_pt);
    bool checkRayCollision(Traits::Point originalPoint,Traits::Point dir,Traits::Point& intersect_pt,size_t& intersect_id,bool& isFront);
    bool checkRayCollision(Traits::Point originalPoint,Traits::Point dir,std::vector<int>& faceAreaInserct);
    bool checkRayCollision(Traits::Point originalPoint,Traits::Point dir,float enableLen,std::vector<std::tuple<bool,int,QVector3D>>& faceAreaInserct);


    bool checkRayCollision(Traits::Point originalPoint,Traits::Point dir,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r,Traits::Point& intersect_pt);

    bool checkRayGroupCollision(Traits::Point originalPoint,Traits::Point dir,float r);
    bool checkRayGroupCollisionWithCrossLine(Traits::Point originalPoint,Traits::Point dir,float r);

    void initCollisionCheck( MyMesh& mesh,std::function<bool()> isStopFun=NULL);
    void clearCollisionCheck();

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<int>& faceArea,bool& isHitFront) ;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) ;
    bool intersect(MyMesh& mesh, const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,int faceAreaFlag,bool& isHitFront,int flag=0) ;

public:
   // BvhInterface m_meshBvh;
    EmbreeInterface m_meshBvh;
    //BVHCompInterface m_meshBvh;
    static QVector3D funParaInit;
};
#endif
