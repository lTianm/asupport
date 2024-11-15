#ifndef VOXELGRID_H
#define VOXELGRID_H

#include "Mesh/modelmeshmanager.h"


///////////////////////////////
class GridVoxel
{
 public:
    void init(MyMesh* meshPtrTemp,   OpenMesh::Vec3d boundMinPTemp,OpenMesh::Vec3d boundMaxPTemp);

    bool buildVoxels();
    bool buildVoxels2();
    int pos2VoxelIndex(QVector3D pos);
    QVector3D voxelIndex2Pos(int index);
    int xLeftVoxel(int index);
    int xRightVoxel(int index);
    int yBehindVoxel(int index);
    int yFrontVoxel(int index);
    int zDownVoxel(int index);
    int zUpVoxel(int index);
    bool isXYBoundaryVoxel(int index);
    bool xYGrow(int index,std::vector<int>& voxelVecOut);
    bool isLegalZGrow(std::vector<int>& upVoxelVec,std::vector<int>& downVoxelVec);
    bool calVolume(int startVoxelIndex,int upStep,std::vector<int>& volumeVec);


    void  testGridVoxel(int startVoxelIndex);
public:
    OpenMesh::Vec3d boundMinP;
    OpenMesh::Vec3d boundMaxP;
    int xSize;
    int ySize;
    int zSize;
    float gridH;
    MyMesh* meshPtr;
    std::vector<unsigned char> m_voxels;

};


#endif //
