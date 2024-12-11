#ifndef VOXELGRID_H
#define VOXELGRID_H

#include "Mesh/modelmeshmanager.h"


///////////////////////////////
class GridVoxel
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

 public:
    void init(MyMesh* meshPtrTemp,   OpenMesh::Vec3d boundMinPTemp,OpenMesh::Vec3d boundMaxPTemp);

    bool buildVoxels();
    bool buildVoxels2();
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
    bool isXYBoundaryVoxel(int index);
    bool xYGrow(int index,std::vector<int>& voxelVecOut,int vertCntIndex = -1);
    bool isLegalZGrow(std::vector<int>& upVoxelVec,std::vector<int>& downVoxelVec);
    bool calVolume(int startVoxelIndex,bool isOnLeft,bool isOnBehind,int upStep,std::vector<int>& volumeVec,int vertCntIndex);
    int adjustVoxelIndex(int startVoxelIndex,bool isOnLeft,bool isOnBehind);


    void  testGridVoxel(int startVoxelIndex);
public:
    OpenMesh::Vec3d boundMinP;
    OpenMesh::Vec3d boundMaxP;
    int xSize; //模型的最左下端是 体素（0,0,0）位置
    int ySize;
    int zSize;
    float gridH;
    MyMesh* meshPtr;
    std::vector<unsigned char> m_voxels;
    std::vector<unsigned char> voxelsXz;  //  1：进  2：出  3：进> 出  4: 进==出（有先进后出，先出后进之分） 5:进 < 出
    std::vector<unsigned char> voxelsXy;
    std::vector<unsigned char> voxelsYz;
    std::vector<VoxelRayInfo> m_voxelsInfo;


};


#endif //
