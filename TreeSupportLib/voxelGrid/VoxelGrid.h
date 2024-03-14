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



    OpenMesh::Vec3d boundMinP;
    OpenMesh::Vec3d boundMaxP;
    int xSize;
    int ySize;
    int zSize;
    float gridH;
    MyMesh& mesh;
};


#endif //
