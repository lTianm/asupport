#ifndef VOXELGRIDPART_H
#define VOXELGRIDPART_H

#include "Mesh/modelmeshmanager.h"
#include "TreeSupportCollisionHelper.h"
#include "Mesh/math3dhelper.h"

///////////////////////////////
class GridVoxelPart
{
    struct VoxelRayInfo
    {
        bool isSimpleVoxel; //true 为单进单出的简单体素，false 为同时有进出的体素
        QVector3D voxelq;
        std::vector<QVector3D> voxelqVec;
        int xInCnt;
        int xOutCnt;
        int yInCnt;
        int yOutCnt;
        int zInCnt;
        int zOutCnt;
        //遇到同一个体素存在同时进出时的情况.用上述的 xInCnt xOutCnt voxelq 作为默认的左边
        //QVector3D leftq;
        //int xInCntLeft;
        //int xOutCntLeft;
        QVector3D rightq;
        std::vector<QVector3D> rightqVec;
        int xInCntRight;
        int xOutCntRight;
        VoxelRayInfo()
        {
            xInCnt = 0;
            xOutCnt = 0;
            yInCnt = 0;
            yOutCnt = 0;
            zInCnt = 0;
            zOutCnt = 0;
            isSimpleVoxel = true;

        }
    };
    struct VoxelRayXInfo
    {
        int xInCnt;
        int xOutCnt;
        VoxelRayXInfo()
        {
            xInCnt = 0;
            xOutCnt = 0;
        }
    };

 public:
     void partGridVoxelInit(MyMesh* meshPtrTemp, TreeSupportCollisionHelper* collisionCheckHelplerTemp,  Traits::Point boundMinPTemp,Traits::Point boundMaxPTemp);
    bool buildPartVoxels();
     bool buildPartVoxels(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex);
    bool buildPartVoxels2(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex);
     bool buildPartVoxels3(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex);
    bool buildPartVoxels4(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,QVector3D avgDir,int vertIndex,QVector3D centerPoint,bool isPrint=false);
     bool buildPartVoxels5 (std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int axisFlag,int vertIndex,QVector3D centerPoint,bool isPrint=false);

    int pos2VoxelIndex(QVector3D pos);
    QVector3D voxelIndex2Pos(int index);
    int xLeftVoxel(int index);
    int xLeftVoxelForce(int index);
    int xRightVoxel(int index);
    int xRightVoxelForce(int index);

    int yBehindVoxel(int index);
    int yBehindVoxelForce(int index);

    int yFrontVoxel(int index);
    int yFrontVoxelForce(int index);

    int zDownVoxel(int index);
    int zUpVoxel(int index);
    int zUpVoxelForce(int index);

    int yAdd1XAdd1VoxelForce(int index);
    int yAdd1XDecr1VoxelForce(int index);
    int yDecr1XAdd1VoxelForce(int index);
    int yDecr1XDecr1VoxelForce(int index);

    bool isCanLeft(int startIndex,int endIndex);


    bool isXYBoundaryVoxel(int index);
    bool xYGrow(int index,std::vector<int>& voxelVecOut,int vertCntIndex = -1);
    bool xYGrowNew(int index,std::vector<int>& voxelVecOut,int vertCntIndex = -1);
    bool isLegalZGrow(std::vector<int>& upVoxelVec,std::vector<int>& downVoxelVec);
    bool calVolume(int startVoxelIndex,bool isOnLeft,bool isOnBehind,int upStep,std::vector<int>& volumeVec,int vertCntIndex);
    int adjustVoxelIndex(int startVoxelIndex,bool isOnLeft,bool isOnBehind);
    bool calVolumeNew(int startVoxelIndex,std::vector<int>& volumeVec,std::vector<std::vector<int>>& voxelVVOut,int vertCntIndex,int& resStatus);


    void  testGridVoxel(int startVoxelIndex);
private:
    bool buildPartVoxels_x(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex,QVector3D centerPoint,bool isPrint=false);
    bool buildPartVoxels_y(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex,QVector3D centerPoint,bool isPrint=false);
    bool buildPartVoxels_z(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex);

    inline bool pointInTriangle(std::vector<Traits::Point>& polyPts, float y, float z);
    inline bool pointInTriangle(std::vector<Traits::Point>&  polyPts, float pt[2]) ;
    inline bool pointInTriangleMyYz(std::vector<Traits::Point>& polyPts, float y, float z);
    inline bool pointInTriangleMyXz(std::vector<Traits::Point>& polyPts, float x, float z) ;
    inline bool pointInTriangleMyXy(std::vector<Traits::Point>& polyPts, float x, float y);
public:
    Traits::Point boundMinP;
    Traits::Point boundMaxP;
    int xSize; //模型的最左下端是 体素（0,0,0）位置
    int ySize;
    int zSize;
    float gridH;
    MyMesh* meshPtr;
    TreeSupportCollisionHelper* collisionCheckHelpler;
    std::vector<unsigned char> m_voxels;
    std::vector<unsigned char> voxelsXz;  //  1：进  2：出  3：进> 出  4: 进==出（有先进后出，先出后进之分） 5:进 < 出
    std::vector<unsigned char> voxelsXy;
    std::vector<unsigned char> voxelsYz;
    std::vector<VoxelRayInfo> m_voxelsInfo;


};


#endif //
