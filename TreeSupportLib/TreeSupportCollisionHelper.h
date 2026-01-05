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
    bool checkSegmentGroupCollisionMerge(bool isSerachUpLinkTopPart,OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,OpenMesh::Vec3d coneDir,int port,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& segmentVec,float firstInsectError, bool& isSomeSegInModel,float heightError=0.f);
    bool checkSegmentGroupCollision(bool isSerachUpLinkTopPart,OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,OpenMesh::Vec3d coneDir,int port,std::vector<std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d>>& segmentVec,float firstInsectError, bool& isSomeSegInModel,float heightError=0.f);
    float getAntiCollisionR(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,float antiCollision);
    bool checkConeCollision(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel);

    bool checkConeCollisionWithError(bool isSerachUpLinkTopPart,OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel,float heightError=0.f,float coneCollErrorScal=TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal);

    bool checkConeCollision(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port);

    bool checkConeCollisionWithError(bool isSerachUpLinkTopPart,OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port);
    bool checkUplinkCollisionWithError(OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,float heightError=0.f,float coneCollErrorScal=TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal);

    bool checkConeDoubleCollisionWithError(bool isSerachUpLinkTopPart,OpenMesh::Vec3d centerp1, float r1,OpenMesh::Vec3d centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,float heightError=0.f,float coneCollErrorScal=TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal);

    bool checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r, bool& isSomeSegInModel);
    bool checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg, OpenMesh::Vec3d& intersect_pt,bool& isSomeSegInModel);
    bool checkSegmentCollisionWithError(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,float error,OpenMesh::Vec3d& intersect_pt, bool& isSomeSegInModel);

    bool checkSegmentCollision(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel);
    bool checkSegmentCollisionWithError(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,float error,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel);
    bool checkSegmentCollisionFront(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id);
    bool checkSegmentInsideModel(std::pair<OpenMesh::Vec3d,OpenMesh::Vec3d> seg);


    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir);
    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,OpenMesh::Vec3d& intersect_pt);
    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,OpenMesh::Vec3d& intersect_pt,size_t& intersect_id,bool& isFront);


    bool checkRayCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r,OpenMesh::Vec3d& intersect_pt);

    bool checkRayGroupCollision(OpenMesh::Vec3d originalPoint,OpenMesh::Vec3d dir,float r);

    void initCollisionCheck( MyMesh& mesh,std::function<bool()> isStopFun=NULL);
    void clearCollisionCheck();

    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<int>& faceArea,bool& isHitFront) ;
    bool intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront) ;
    bool intersect(MyMesh& mesh, const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,int faceAreaFlag,bool& isHitFront,int flag=0) ;

public:
   // BvhInterface m_meshBvh;
    EmbreeInterface m_meshBvh;
    //BVHCompInterface m_meshBvh;
};
#endif
