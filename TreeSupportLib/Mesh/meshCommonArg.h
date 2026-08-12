#ifndef MESHCOMMONARG_H
#define MESHCOMMONARG_H

#include "trigdivmanager.h"
#include <list>
#include "meshDef.h"
#include <unordered_set>
#include "StructImpTreeSupportDef.h"
#include <queue>
#include <qmath.h>
#include "Utils/PointInPolygon.h"
#include "TreeSupportLibExport.h"

using namespace  TreeSupportDef;
class MeshCommonArg
{
public:
    class CmpVec
    {
        // FLT_MIN
    public:
        explicit CmpVec(double _eps = 1e-24 ) : eps_(_eps) {} //float _eps = 1e-15    _eps = 1e-24     _eps = std::abs(std::numeric_limits<double>::min())    1e-24

        bool operator()( const Traits::Point& _v0, const Traits::Point& _v1 ) const
        {
            if (fabs(_v0[0] - _v1[0]) <= eps_)
            {
                if (fabs(_v0[1] - _v1[1]) <= eps_)
                {
                    return (_v0[2] < _v1[2] - eps_);
                }
                else return (_v0[1] < _v1[1] - eps_);
            }
            else return (_v0[0] < _v1[0] - eps_);
        }

    private:
      float eps_;
    };
private:
    class EdgeLenEle{
    public:
		double length;
        OpenMesh::HalfedgeHandle hf;
        EdgeLenEle(){}
        EdgeLenEle(double lengthTemp,OpenMesh::HalfedgeHandle hfTemp)
        {
            length = lengthTemp;
            hf = hfTemp;
        }
    } ;
    class FaceAreaEle{
    public:
        double area;
        OpenMesh::FaceHandle face;
        FaceAreaEle(){}
        FaceAreaEle(double areaTemp,OpenMesh::FaceHandle faceTemp)
        {
            area = areaTemp;
            face = faceTemp;
        }
    } ;
    class FacToEdgeFactorEle{
    public:
        double edgeFactor;
        OpenMesh::FaceHandle face;
        FacToEdgeFactorEle(){}
        FacToEdgeFactorEle(double edgeFactorTemp,OpenMesh::FaceHandle faceTemp)
        {
            edgeFactor = edgeFactorTemp;
            face = faceTemp;
        }
    } ;
    class EdgeLenEleCmpVec
    {
        // FLT_MIN
    public:
        explicit EdgeLenEleCmpVec(double _eps = 1e-8) : eps_(_eps) {} //float _eps = 1e-15

        bool operator()( const EdgeLenEle& _v0, const EdgeLenEle& _v1 ) const
        {
           // return (_v0.length < _v1.length - eps_);
            return (_v0.length > _v1.length + eps_);
        }

    private:
      float eps_;
    };
    class FaceAreaEleCmpVec
    {
        // FLT_MIN
    public:
        explicit FaceAreaEleCmpVec(double _eps = 1e-8) : eps_(_eps) {} //float _eps = 1e-15

        bool operator()( const FaceAreaEle& _v0, const FaceAreaEle& _v1 ) const
        {
           // return (_v0.length < _v1.length - eps_);
            return (_v0.area > _v1.area + eps_);
        }

    private:
      float eps_;
    };
    class EdgeFactorEleCmpVec
    {
        // FLT_MIN
    public:
        explicit EdgeFactorEleCmpVec(double _eps = 1e-8) : eps_(_eps) {} //float _eps = 1e-15

        bool operator()( const FacToEdgeFactorEle& _v0, const FacToEdgeFactorEle& _v1 ) const
        {
           // return (_v0.length < _v1.length - eps_);
            return (_v0.edgeFactor > _v1.edgeFactor + eps_);
        }

    private:
      float eps_;
    };

public:
    typedef bool (*IsStopFun)() ;
    using Boundary = std::list<OpenMesh::VertexHandle>;
    using PathLists = std::vector<TreeSupportLib_ClipperLib::Paths>;
    MeshCommonArg(){
    }
    static Traits::Point calVertNormal(MyMesh& mesh,OpenMesh::VertexHandle vert);
    static Traits::Point calVertNormalByAvgAngle(MyMesh& mesh,OpenMesh::VertexHandle vert);

    static bool searchRegionFaceVertByVert(MyMesh& mesh, OpenMesh::VertexHandle vert,int regionNum,std::unordered_set<OpenMesh::FaceHandle>& allRegionFaceSetOut,std::unordered_set<OpenMesh::VertexHandle>& allRegionVertSetOut,std::vector<std::unordered_set<OpenMesh::VertexHandle>>& regionVertVec);
    static bool meshToTri(MyMesh& mesh,QList<GeomTriangle> &originModelOut);
    static bool triToMesh(QList<GeomTriangle> &originModel,MyMesh& mesh);
    static bool triToMesh(std::vector<std::vector<Traits::Point>> &originModel,MyMesh& mesh);
    static bool getChildMesh(MyMesh& sourceMesh,std::set<OpenMesh::FaceHandle>& childMeshfaceSet,MyMesh& outChildMesh);
    static bool read(MyMesh& mesh,const std::string &filename);
    static bool write(MyMesh& mesh,const std::string &filename);
    static void delFace(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle> &faces);
    static void requestStatus(MyMesh& mesh);
    static void releaseStatus(MyMesh& mesh);
    static bool boundaries(MyMesh& inMesh,std::vector<Boundary>& outBoundaries);
    static bool flipEdges(MyMesh& mesh,std::set<OpenMesh::VertexHandle>& vertSet);
    static bool  writeOutFaceSet(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& faceInBallSet,std::string wholePath);
    static bool writeOutFaceSet(MyMesh& mesh,std::vector<OpenMesh::FaceHandle>& faceVec,std::string wholePath);
    static bool writePoints(std::vector<QVector3D>& pointVec,const std::string &filename);
    static bool writePoints(std::vector<Traits::Point>& pointVec,const std::string &filename);
    static bool writeSegmentPoints(std::vector<std::pair<Traits::Point,Traits::Point>>& segmentVec,const std::string &filename);
    static bool writeOpenPolygen(std::vector<QVector3D>& pointVec,const std::string &filename);
    static bool writeClosePolygen(std::vector<QVector3D>& pointVec,const std::string &filename);

    static bool getVertsToCircleDis(MyMesh& mesh,std::set<OpenMesh::VertexHandle>& originalVertInBallSet,OpenMesh::VertexHandle centerVertHandle,float ballR,Traits::Point moveDir,std::map<OpenMesh::VertexHandle,double> outVertToCircleDisMap);

    static bool checkHasSameVert(MyMesh& mesh,std::map<OpenMesh::FaceHandle,Traits::Point>& faceNormalMap);
    static bool collapseEdges(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& faceSet);
    static bool checkFaceEdgeValid(MyMesh& mesh,OpenMesh::HalfedgeHandle hf,double lenCritical);
    static bool collapseOneEdge(MyMesh& mesh,OpenMesh::HalfedgeHandle hf,std::set<OpenMesh::FaceHandle>& regionFaceSet,std::vector<OpenMesh::HalfedgeHandle>& newAddHalfedgeVec,std::vector<OpenMesh::FaceHandle>& newAddFaceVec);
    static bool isCollapseOneEdgeOk(MyMesh& mesh,OpenMesh::HalfedgeHandle hf,OpenMesh::VertexHandle noMoveVert=OpenMesh::VertexHandle());
    static bool collapseEdgesNew(MyMesh& mesh,double criticalLen,std::set<OpenMesh::FaceHandle>& faceSet);
    static bool collapseFacesByMinArea(MyMesh& mesh,double criticalArea,std::set<OpenMesh::FaceHandle>& faceSet,OpenMesh::VertexHandle noMoveVert=OpenMesh::VertexHandle());
    static bool collapseFacesByMinArea2(MyMesh& mesh,double criticalArea,int areaFactor,double criticalEdgeFactor,double criticalEdgeLength,std::set<OpenMesh::FaceHandle>& faceSet,OpenMesh::VertexHandle noMoveVert);

    static bool collapseFacesByEgeFactor(MyMesh& mesh,double criticalEdgeFactor,std::set<OpenMesh::FaceHandle>& faceSet,OpenMesh::VertexHandle noMoveVert);

    static bool getCrossPointInsideFaces(MyMesh& mesh,OpenMesh::VertexHandle centerVert,Traits::Point dir,std::set<OpenMesh::FaceHandle>& faceInBallSetTemp,Traits::Point& crossPoint,OpenMesh::FaceHandle& ouCrossface);
    static double calFacesArea( MyMesh& mesh, std::set<OpenMesh::FaceHandle>& faces);
    static double calLineLen( MyMesh& mesh, const std::vector<OpenMesh::HalfedgeHandle>& line);

    static double calPolygenArea( std::vector<QVector3D>& poly);


    static bool seperatorFaces(MyMesh& mesh,std::set<OpenMesh::FaceHandle> allHoleFaceSet,std::vector<std::set<OpenMesh::FaceHandle>>& seperatorResVec);

    static bool findFaceSetBoundary(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& faceSet,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec);

    static bool getFaceAreaBoundary(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& faceArea,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec,std::vector<int>& needFilterAllNoImpencyBoundarIndexV);
    static bool isCloseBoundaryTooLong(MyMesh& mesh,std::vector<OpenMesh::HalfedgeHandle>& boundaryLine,float areaThreshold);

    static bool convertHfeBoundary2Contour(MyMesh& mesh,bool isClose,const std::vector<OpenMesh::HalfedgeHandle>& hfeBoundary,std::vector<QVector3D>& contour);
    static bool convertHfeBoundary2ContourWithOffset(MyMesh& mesh,bool isClose,const std::vector<OpenMesh::HalfedgeHandle>& hfeBoundary,std::vector<QVector3D>& contour);

    static void offset_contours(std::vector<std::vector<QVector3D>> &contours, double offsetDis,std::vector<std::vector<QVector2D>> &offsetContours);
    static void offset_contours(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths);
    // edited by bhx
    static void offset_contours_BHX(std::vector<std::vector<QVector3D>> &contours, double offsetDis,PathLists& outputs);

    static void offset_openContours(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths);
    static void offset_openContours2(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths);
    static void offset_openContours3(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths);
    static void offset_openContours4(std::vector<std::vector<QVector3D>> &contours, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths);
    static void offset_openContours5(TreeSupportLib_ClipperLib::Paths input_paths, double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths);
    static void offset_openContours6(std::function<bool(TreeSupportLib_ClipperLib::Path&,TreeSupportLib_ClipperLib::Path&,TreeSupportLib_ClipperLib::Path&,TreeSupportLib_ClipperLib::Path&)> filterSingleExpandRegionFunc,std::vector<std::vector<QVector3D>> &contours, std::vector<bool>& validIsLeftDirVec,double offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths,std::vector<TreeSupportLib_ClipperLib::IntPoint>& addValuePIntVecInOut);



    static bool contoursADecreaseB(TreeSupportLib_ClipperLib::Paths& input_pathsA,TreeSupportLib_ClipperLib::Paths& input_pathsB,TreeSupportLib_ClipperLib::Paths& output_paths);

    static bool contoursADecreaseB(std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursB,float offsetDis,TreeSupportLib_ClipperLib::Paths& output_paths);
    static bool contoursADecreaseOpenB(std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursB,float offsetDis,TreeSupportLib_ClipperLib::Paths& clip_pathsBOffset,TreeSupportLib_ClipperLib::Paths& output_paths);

    static void classifyContours(const TreeSupportLib_ClipperLib::Paths& contoursInput,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursVec);

    static void classifyContoursNeedPathsDir(const TreeSupportLib_ClipperLib::Paths& contoursInput,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursVec);
    static void classifyContours(std::vector<std::vector<PointInPolygon::Point>>& contoursInput,std::vector<std::vector<std::vector<PointInPolygon::Point>>>& classifyContoursVec);
    static void exchangeContourFromQvec2PolygonPoint(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<PointInPolygon::Point>>& contoursOutput);
    static bool checkPolyonPointInLineGroup(std::vector<std::vector<std::vector<PointInPolygon::Point>>>& classifyContoursPolygonVec,PointInPolygon::Point polygonP);
    static bool checkPolyonPointInLineGroup(std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,TreeSupportLib_ClipperLib::IntPoint polygonP);
    static bool checkPolyonPointInOrOnLineGroup(std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,TreeSupportLib_ClipperLib::IntPoint polygonP);

    static bool getBallRegionFacesByVertHandleOld(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec);
    static bool getBallRegionFacesByVertHandle(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec,std::vector<OpenMesh::HalfedgeHandle>& downFlexBoundaryHfVOut);
    static bool getValidReinforceBallRegionFacesByVertHandle(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec);
    static bool getBallRegionFacesByVertHandleForFilter(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float ballR,std::set<OpenMesh::FaceHandle>& faceInBallVec,std::vector<OpenMesh::HalfedgeHandle>& downFlexBoundaryHfVOut);

    static bool getSupportAreaCylinderRegionFacesByHalfedg(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& supportAreaFaceSet,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderSet);
    static bool getCylinderRegionFacesByHalfedg(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderSet, std::set<OpenMesh::FaceHandle>& faceInCylinderSetNoFilter);
    static bool getCylinderRegionFacesByHalfedgOld(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderVec);
    static bool getXYBallBelowRegionPointsByVertHandle(MyMesh& mesh,float reinforceBallR,OpenMesh::VertexHandle centerVertHandle,float xyBallR,std::set<Traits::Point>& pointInXYBallVec);
    static bool getHorizontalAroundRegionVerts(MyMesh& mesh,OpenMesh::VertexHandle centerVertHandle,float xyBallR,std::set<Traits::Point>& pointInXYBallVec,std::set<OpenMesh::VertexHandle>& vertHorizontalAroundSetOut);

    static bool getCylinderRegionFacesByHalfedgFilterUpFace(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderVec);
    static bool getCylinderRegionFacesByHalfedgFilterHightFace(MyMesh& mesh,OpenMesh::HalfedgeHandle halfEdeHandle,float cylinderR,std::set<OpenMesh::FaceHandle>& faceInCylinderVec);
    static bool triToMeshOld(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,MyMesh& mesh,std::map<int,int>& triIndexToFaceIDMap,std::map<int,int>& faceIDToTriIndexMap,std::function<bool()> isStopFun=NULL);
    static bool triToMesh(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,MyMesh& mesh,MapVec& triIndexToFaceIDMap,MapVec& faceIDToTriIndexMap,std::function<bool()> isStopFun=NULL);
    //static bool triToMesh(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,MyMesh& mesh,std::map<int,int>& triIndexToFaceIDMap,std::map<int,int>& faceIDToTriIndexMap,std::function<bool()> isStopFun);

    static bool GeomTriangleToGeomTrianglesPtr(QList<GeomTriangle> &originModel,std::vector<float>& vertVec,std::vector<int>& faceVec);
    static bool GeomTrianglesPtrToGeomTriangle(const AnycubicSupport::GeomTrianglesPtr& meshTri,QMatrix4x4& mat,QList<GeomTriangle> &originModel);

    static bool findAreaBelowHorizontalLine(MyMesh& mesh,OpenMesh::VertexHandle lowestVert,float zLine,std::vector<OpenMesh::FaceHandle>& areaFaceInnerV,std::vector<OpenMesh::FaceHandle>& areaFaceBoundaryV);

    static bool isDowmSupportFace(MyMesh& mesh,OpenMesh::FaceHandle upFace,OpenMesh::HalfedgeHandle upFaceHf);
    static bool isDowmFaceSupportUpFace(MyMesh& mesh,OpenMesh::FaceHandle downFace,OpenMesh::FaceHandle upFace);

    static bool meshComSamplingOneFaceTips(MyMesh& mesh,OpenMesh::FaceHandle face, float samplingDensity,std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV);
    static bool meshComSamplingOneFaceTips2(MyMesh& mesh,OpenMesh::FaceHandle face, float samplingDensity,std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV);
    static bool isRangeFaceToFace(MyMesh& mesh,OpenMesh::FaceHandle face1,OpenMesh::FaceHandle face2);


private:
    static std::pair<int,int> getEdgeVertIdPair(int firstVertId,int secondVertId);
    static void delFaceTest(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle> &faces);
    static bool findCollapseEdge(MyMesh& mesh,double criticalLen, std::priority_queue<EdgeLenEle, std::vector<EdgeLenEle>, EdgeLenEleCmpVec>& min_heap,EdgeLenEle& eleMinOut);
    static bool findCollapseFaceByMinArea(MyMesh& mesh,double criticalArea, std::priority_queue<FaceAreaEle, std::vector<FaceAreaEle>, FaceAreaEleCmpVec>& min_heap, std::set<OpenMesh::FaceHandle>& regionFaceSet,FaceAreaEle& eleMinOut,OpenMesh::HalfedgeHandle& collapseEdgeOut,OpenMesh::VertexHandle noMoveVert=OpenMesh::VertexHandle());
    static bool findCollapseFaceByEdgeFactor(MyMesh& mesh,double criticalArea, std::priority_queue<FacToEdgeFactorEle, std::vector<FacToEdgeFactorEle>, EdgeFactorEleCmpVec>& min_heap, std::set<OpenMesh::FaceHandle>& regionFaceSet,FacToEdgeFactorEle& eleMinOut,OpenMesh::HalfedgeHandle& collapseEdgeOut,OpenMesh::VertexHandle noMoveVert=OpenMesh::VertexHandle());
    static bool findCollapseFaceByMinArea2(MyMesh& mesh,double criticalArea,int areaFactor,double criticalEdgeFactor,double criticalEdgeLength, std::priority_queue<FaceAreaEle, std::vector<FaceAreaEle>, FaceAreaEleCmpVec>& min_heap, std::set<OpenMesh::FaceHandle>& regionFaceSet,FaceAreaEle& eleMinOut,OpenMesh::HalfedgeHandle& collapseEdgeOut,OpenMesh::VertexHandle noMoveVert);
    static void getPathsOrient(int& cntDeep,int pathindex,std::vector<std::vector<int>>& belongToVec,std::vector<bool>& orientV,bool& resOutsideOrient  );


    static bool shouldDelete(const vector<vector<int>>& image, int p, int q,bool isFirst) ;
    static vector<vector<int>> zhangSuenThinning(const vector<vector<int>>& inputImage);



private:
    static bool isOpenWriteFile;


};

#endif // MODELMESHMANAGER_H
