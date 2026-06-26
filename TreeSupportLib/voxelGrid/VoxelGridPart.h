#ifndef VOXELGRIDPART_H
#define VOXELGRIDPART_H

#include "Mesh/modelmeshmanager.h"
#include "TreeSupportCollisionHelper.h"

///////////////////////////////
class GridVoxelPart
{
    struct VoxelRayInfo
    {
        int xInCnt;
        int xOutCnt;
        int yInCnt;
        int yOutCnt;
        int zInCnt;
        int zOutCnt;
        VoxelRayInfo()
        {
            xInCnt = 0;
            xOutCnt = 0;
            yInCnt = 0;
            yOutCnt = 0;
            zInCnt = 0;
            zOutCnt = 0;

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
