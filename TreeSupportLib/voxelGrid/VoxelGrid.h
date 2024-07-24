#ifndef VOXELGRID_H
#define VOXELGRID_H

#include "Mesh/modelmeshmanager.h"


///////////////////////////////
class GridVoxel
{
 public:
    GridVoxel(MyMesh& mesh,   OpenMesh::Vec3d boundMinPTemp,OpenMesh::Vec3d boundMaxPTemp);
    bool buildVoxels();
    bool buildVoxels2();
    int pos2VoxelIndex(QVector3D pos);
    int xLeftVoxel(int index);
    int GridVoxel::xRightVoxel(int index);
    int GridVoxel::yBehindVoxel(int index);
    int GridVoxel::yFrontVoxel(int index);
    int GridVoxel::zDownVoxel(int index);
    int GridVoxel::zUpVoxel(int index);
    bool GridVoxel::isXYBoundaryVoxel(int index);
    bool GridVoxel::xYGrow(int index,std::vector<int>& voxelVecOut);
    bool GridVoxel::isLegalZGrow(std::vector<int>& upVoxelVec,std::vector<int>& downVoxelVec);
    bool GridVoxel::calVolume(int startVoxelIndex,int upStep,std::vector<int>& volumeVec);


    OpenMesh::Vec3d boundMinP;
    OpenMesh::Vec3d boundMaxP;
    int xSize;
    int ySize;
    int zSize;
    float gridH;
    MyMesh& mesh;
    std::vector<unsigned char> m_voxels;

};


#endif //
