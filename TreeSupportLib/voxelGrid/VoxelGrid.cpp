#include "VoxelGrid.h"

#include "Mesh/meshCommonArg.h"

#include "Utils/CustomUtils.h"
#include <QVector3D>


inline bool pointInTriangle(std::vector<OpenMesh::Vec3d>& polyPts, float y, float z) {
    const int polySides = 3;
    int   i, j = polySides - 1;
    bool  oddNodes = false;

    for (i = 0; i<polySides; i++) {
        if ((polyPts[i][1]< y && polyPts[j][1] >= y
             || polyPts[j][1]<y && polyPts[i][1] >= y)
            && (polyPts[i][2] <= z || polyPts[j][2] <= z))
        {
            oddNodes ^= ( polyPts[i][2] + ((y - polyPts[i][1]) / (polyPts[j][1] - polyPts[i][1])) *(polyPts[j][2] - polyPts[i][2] )  <  z);
        }
        j = i;
    }

    return oddNodes;
}

inline bool pointInTriangle(std::vector<OpenMesh::Vec3d>&  polyPts, float pt[2]) {
    const int polySides = 3;
    int   i, j = polySides - 1;
    bool  oddNodes = false;

    for (i = 0; i<polySides; i++) {
        if ((polyPts[i][1]< pt[1] && polyPts[j][1] >= pt[1]
             || polyPts[j][1]<pt[1] && polyPts[i][1] >= pt[1])
            && (polyPts[i][0] <= pt[0] || polyPts[j][0] <= pt[0]))
        {
            oddNodes ^= (polyPts[i][0] + (pt[1] - polyPts[i][1]) / (polyPts[j][1] - polyPts[i][1])*(polyPts[j][0] - polyPts[i][0])<pt[0]);
        }
        j = i;
    }

    return oddNodes;
}
inline bool pointInTriangleMyYz(std::vector<OpenMesh::Vec3d>& polyPts, float y, float z) {
    OpenMesh::Vec3d p(0,y,z);
    OpenMesh::Vec3d a = polyPts[0];
    OpenMesh::Vec3d b = polyPts[1];
    OpenMesh::Vec3d c = polyPts[2];
    a[0] = 0;
    b[0] = 0;
    c[0] = 0;
    return Math3DHelper::IsPointInTriangle(p,a,b,c);
}
inline bool pointInTriangleMyXz(std::vector<OpenMesh::Vec3d>& polyPts, float x, float z) {
    OpenMesh::Vec3d p(x,0,z);
    OpenMesh::Vec3d a = polyPts[0];
    OpenMesh::Vec3d b = polyPts[1];
    OpenMesh::Vec3d c = polyPts[2];
    a[1] = 0;
    b[1] = 0;
    c[1] = 0;
    return Math3DHelper::IsPointInTriangle(p,a,b,c);
}
inline bool pointInTriangleMyXy(std::vector<OpenMesh::Vec3d>& polyPts, float x, float y) {
    OpenMesh::Vec3d p(x,y,0);
    OpenMesh::Vec3d a = polyPts[0];
    OpenMesh::Vec3d b = polyPts[1];
    OpenMesh::Vec3d c = polyPts[2];
    a[2] = 0;
    b[2] = 0;
    c[2] = 0;
    return Math3DHelper::IsPointInTriangle(p,a,b,c);
}

//boundMinPTemp ,boundMaxPTemp 模型实际的边框，映射成 带有体素效果的边框 boundMinP  boundMaxP
void GridVoxel::init(MyMesh* meshPtrTemp,   OpenMesh::Vec3d boundMinPTemp,OpenMesh::Vec3d boundMaxPTemp)
{
    meshPtr = meshPtrTemp;
    gridH = 1.f;
    boundMinP[0] = boundMinPTemp[0] - gridH; //如此体素网格不会死死地贴近模型表面，模型表面外围至少会有一个空的格子
    boundMinP[1] = boundMinPTemp[1] - gridH;
    boundMinP[2] = boundMinPTemp[2] - gridH; //方便射线求交时的进入穿出不至于在边缘面片产生错误
    float xLen = boundMaxPTemp[0] - boundMinP[0] + gridH;
    float yLen = boundMaxPTemp[1] - boundMinP[1]+ gridH;
    float zLen = boundMaxPTemp[2] - boundMinP[2]+ gridH;
    xSize = std::ceil(xLen/gridH);
    ySize = std::ceil(yLen/gridH);
    zSize = std::ceil(zLen/gridH);
    boundMaxP[0] = boundMinP[0] + xSize*gridH;
    boundMaxP[1] = boundMinP[1] + ySize*gridH;
    boundMaxP[2] = boundMinP[2] + zSize*gridH;


}

bool GridVoxel::buildVoxels2()
{
    //std::vector<unsigned char> voxels;
    long long voxelCount = xSize * ySize * zSize;
    m_voxels.clear();
    m_voxels.reserve(voxelCount);
    m_voxels.resize(voxelCount);

    if(m_voxels.size() < voxelCount)
        return false;        //内存分配不足

    //if(fCount <= 0) return false;
    for(auto f = 0; f < meshPtr->n_faces(); f++){
        //if(mCancelFunc()) return false;
        //mProgressFunc(29.0f*f/fCount);


        OpenMesh::FaceHandle face = meshPtr->face_handle(f);
        OpenMesh::Vec3d triBoundMinP(1e8,1e8,1e8);
        OpenMesh::Vec3d triboundMaxP(-1e8,-1e8,-1e8);
        std::vector<OpenMesh::Vec3d> triVertV;
        for(const auto& vert:meshPtr->fv_range(face))
        {
            OpenMesh::Vec3d p =  meshPtr->point(vert);
            if(p[0] < triBoundMinP[0])
                triBoundMinP[0] = p[0];
            if(p[1] < triBoundMinP[1])
                triBoundMinP[1] = p[1];
            if(p[2] < triBoundMinP[2])
                triBoundMinP[2] = p[2];
            if(p[0] > triboundMaxP[0])
                triboundMaxP[0] = p[0];
            if(p[1] > triboundMaxP[1])
                triboundMaxP[1] = p[1];
            if(p[2] > triboundMaxP[2])
                triboundMaxP[2] = p[2];
            triVertV.push_back(p);
        }
        OpenMesh::Vec3d fn = meshPtr->calc_face_normal(face);
        float triD = -Math3DHelper::dotProduct(triVertV[0],fn) ;

        int fromZi = std::floor(( triBoundMinP[2] - boundMinP[2])/gridH ); //此处注意索引问题
        int toZi = std::floor(( triboundMaxP[2] - boundMinP[2])/gridH );
        int fromYi = std::floor(( triBoundMinP[1] - boundMinP[1])/gridH ) ;
        int toYi = std::floor(( triboundMaxP[1] - boundMinP[1])/gridH );

        for(auto zi = fromZi; zi <= toZi; zi++){
            float zv = boundMinP[2] + gridH * (zi + 0.5);
            for(auto yi = fromYi; yi <= toYi; yi++){
                float yv = boundMinP[1] + gridH * (yi + 0.5);
                if(pointInTriangleMyYz(triVertV, yv, zv)){
                    float crossX = -(fn[1] * yv + fn[2] * zv + triD) / fn[0];        //TODO: bug triangle.normal[0]==0的情况
                    int xi = std::floor((crossX - boundMinP[0]) / gridH );
                    const char upValue = (char)-1;
                    const char downValue = (char)1;
                    int index = zi* xSize*ySize + yi * xSize + xi;
                    char tempValue = (fn[0] > 0 ? upValue : downValue);//穿入模型是1 ，穿出模型是 -1
                    m_voxels[index] = (char)(m_voxels[index]) + tempValue;
                }//if pointInTriangle
            }//for yi
        }//for zi
    }//for f

    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
       // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);

        for(auto yi = 0; yi < ySize; yi++){
            int openCount  = 0;
            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                unsigned char &voxel = m_voxels[index];
                char svoxel = (char)voxel;
                openCount += svoxel;
                if (openCount > 0) //穿入模型
                    voxel = (unsigned char)1;
                else //穿入穿出中和抵消，或者起初没有穿入，穿出的那个体素设置为 0
                    voxel = (unsigned char)0;
            }//for xi
        }//for yi
    }//for zi


    //test
    std::vector<QVector3D> pointVec;
    for(int i=0;i<m_voxels.size();i++)
    {
        if(m_voxels[i] == (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

    return true;
}
//test1 模型在 xz 一侧面片投影存在问题
bool GridVoxel::buildVoxels()
{
    //std::vector<unsigned char> voxelsYz; //yz    m_voxels 替代
    long long voxelCount = xSize * ySize * zSize;
    m_voxels.reserve(voxelCount);
    m_voxels.resize(voxelCount,0);
    std::vector<unsigned char> voxelsXz = m_voxels;
    std::vector<unsigned char> voxelsXy = m_voxels; //这三个容器中的体素按照相同的坐标对应关系存放


    if(m_voxels.size() < voxelCount)
        return false;        //内存分配不足

    //if(fCount <= 0) return false;
    for(auto f = 0; f < meshPtr->n_faces(); f++){//得到模型的边框大小，每个格子的宽度gridH，从而得到包围模型的矩体被分割的等分数，从 fromZi 到 toZi 是模型所占据的部分
        //if(mCancelFunc()) return false;
        //mProgressFunc(29.0f*f/fCount);


        OpenMesh::FaceHandle face = meshPtr->face_handle(f);
        OpenMesh::Vec3d triBoundMinP(1e8,1e8,1e8);
        OpenMesh::Vec3d triboundMaxP(-1e8,-1e8,-1e8);
        std::vector<OpenMesh::Vec3d> triVertV;
        for(const auto& vert:meshPtr->fv_range(face))
        {
            OpenMesh::Vec3d p =  meshPtr->point(vert);
            if(p[0] < triBoundMinP[0])
                triBoundMinP[0] = p[0];
            if(p[1] < triBoundMinP[1])
                triBoundMinP[1] = p[1];
            if(p[2] < triBoundMinP[2])
                triBoundMinP[2] = p[2];
            if(p[0] > triboundMaxP[0])
                triboundMaxP[0] = p[0];
            if(p[1] > triboundMaxP[1])
                triboundMaxP[1] = p[1];
            if(p[2] > triboundMaxP[2])
                triboundMaxP[2] = p[2];
            triVertV.push_back(p);
        }
        OpenMesh::Vec3d fn = meshPtr->calc_face_normal(face);
        float triD = -Math3DHelper::dotProduct(triVertV[0],fn) ;//点到面片的距离

        int fromZi = std::floor(( triBoundMinP[2] - boundMinP[2])/gridH ); //此处注意索引问题
        int toZi = std::floor(( triboundMaxP[2] - boundMinP[2])/gridH );
        int fromYi = std::floor(( triBoundMinP[1] - boundMinP[1])/gridH ) ;
        int toYi = std::floor(( triboundMaxP[1] - boundMinP[1])/gridH );
        int fromXi = std::floor(( triBoundMinP[0] - boundMinP[0])/gridH ) ;
        int toXi = std::floor(( triboundMaxP[0] - boundMinP[0])/gridH );

/*
        if(std::abs(fn[0]) > 1e-6)
        {
            for(auto zi = fromZi; zi <= toZi; zi++){
                float zv = boundMinP[2] + gridH * (zi + 0.5);
                for(auto yi = fromYi; yi <= toYi; yi++){
                    float yv = boundMinP[1] + gridH * (yi + 0.5);
                    if(pointInTriangleMyYz(triVertV, yv, zv)){
                        float crossX = -(fn[1] * yv + fn[2] * zv + triD) / fn[0];        //TODO: bug triangle.normal[0]==0的情况
                        int xi = std::floor((crossX - boundMinP[0]) / gridH );
                        const char upValue = (char)-1;
                        const char downValue = (char)1;
                        int index = zi* xSize*ySize + yi * xSize + xi;
                        char tempValue = (fn[0] > 0 ? upValue : downValue);//穿入模型是1 ，穿出模型是 -1
                        voxelsYz[index] = (char)(voxelsYz[index]) + tempValue;
                    }//if pointInTriangle
                }//for yi
            }//for zi
        } */

        if(std::abs(fn[1]) > 1e-3)
        {
            for(auto zi = fromZi; zi <= toZi; zi++){
                float zv = boundMinP[2] + gridH * (zi + 0.5);
                for(auto xi = fromXi; xi <= toXi; xi++){
                    float xv = boundMinP[0] + gridH * (xi + 0.5);
                    if(pointInTriangleMyXz(triVertV, xv, zv)){ //面片占据的体素区域，取 XZ一侧，将面片投影到 XZ，判断体素中心点是否落在面片内，落内部则出现射线相交
                        float crossY = -(fn[0] * xv + fn[2] * zv + triD) / fn[1];   //点到面片距离 triD = fn[0] * xv + fn[2] * zv+ crossY*fn[1]    //TODO: bug triangle.normal[0]==0的情况
                        int yi = std::floor((crossY - boundMinP[1]) / gridH );
                        const char upValue = (char)-1;
                        const char downValue = (char)1;
                        //int index = zi* xSize*ySize + xi * ySize + yi;
                        int index = zi* xSize*ySize + yi * xSize + xi; //voxelsXz数组中线性存放三维信息 ，一个面有xSize*ySize元素 ，一条线有 xSize个元素
                        char tempValue = (fn[1] > 0 ? upValue : downValue);//穿入模型是1 downValue ，穿出模型是 upValue -1
                        voxelsXz[index] = (char)(voxelsXz[index]) + tempValue; //穿入穿出 1和-1 会发生抵消
                    }//if pointInTriangle
                }//for yi
            }//for zi
        }
/*
        if(std::abs(fn[2]) > 1e-6)//破坏了穿入穿出的前后关系，平行射线的面片如何处理？？
        {
            for(auto xi = fromXi; xi <= toXi; xi++){
                float xv = boundMinP[0] + gridH * (xi + 0.5);
                for(auto yi = fromYi; yi <= toYi; yi++){
                    float yv = boundMinP[1] + gridH * (yi + 0.5);
                    if(pointInTriangleMyXy(triVertV, xv, yv)){
                        float crossZ = -(fn[1] * yv + fn[0] * xv + triD) / fn[2];        //TODO: bug triangle.normal[0]==0的情况
                        int zi = std::floor((crossZ - boundMinP[2]) / gridH );
                        const char upValue = (char)-1;
                        const char downValue = (char)1;
                        int index = zi* xSize*ySize + yi * xSize + xi;
                        char tempValue = (fn[2] > 0 ? upValue : downValue);//穿入模型是1 ，穿出模型是 -1
                        voxelsXy[index] = (char)(voxelsXy[index]) + tempValue;
                    }//if pointInTriangle
                }//for yi
            }//for zi
        }
*/



    }//for f

    /*
    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCount  = 0;

            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                unsigned char &voxel = voxelsYz[index];
                char svoxel = (char)voxel;
                openCount += svoxel;
                if (openCount > 0) //穿入模型
                    voxel = (unsigned char)1;
                else //穿入穿出中和抵消，或者起初没有穿入，穿出的那个体素设置为 0
                    voxel = (unsigned char)0;


            }//for xi
        }//for yi
    }//for zi
*/
    for(auto xi = 0; xi < xSize; xi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto zi = 0; zi < zSize; zi++){
            int openCountXz  = 0;
            for(auto yi = 0; yi < ySize; yi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                unsigned char &voxelXz = voxelsXz[index];
                char svoxelXz = (char)voxelXz;
                openCountXz += svoxelXz;
                if (openCountXz > 0) //穿入模型
                    voxelXz = (unsigned char)1;
                else //穿入穿出中和抵消，或者起初没有穿入，穿出的那个体素设置为 0
                    voxelXz = (unsigned char)0;

            }//for xi
        }//for yi
    }//for zi
    /*
    for(auto xi = 0; xi < xSize; xi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountXy  = 0;
            for(auto zi = 0; zi < zSize; zi++){
                int index = zi* xSize*ySize + yi * xSize + xi;


                unsigned char &voxelXy = voxelsXy[index];
                char svoxelXy = (char)voxelXy;
                openCountXy += svoxelXy;
                if (openCountXy > 0) //穿入模型
                    voxelXy = (unsigned char)1;
                else //穿入穿出中和抵消，或者起初没有穿入，穿出的那个体素设置为 0
                    voxelXy = (unsigned char)0;
            }//for xi
        }//for yi
    }//for zi
*/


    for(auto zi = 0; zi < zSize; zi++){ //综合三个方向做体素化得到的结果
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                unsigned char &voxelXz = voxelsXz[index];
                unsigned char &voxelXy = voxelsXy[index];
                unsigned char &voxel = m_voxels[index];

                if( (voxelXz==(unsigned char)1) || (voxelXy==(unsigned char)1) || (voxel==(unsigned char)1))
                {
                    voxel =  (unsigned char)1;
                }

            }
        }
    }



    //test
    std::vector<QVector3D> pointVec;
    for(int i=0;i<m_voxels.size();i++)
    {
        if(m_voxels[i] == (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

    return true;
}

int GridVoxel::pos2VoxelIndex(QVector3D pos)
{
    int zi = std::floor(( pos[2] - boundMinP[2])/gridH ); //此处注意索引问题
    int yi = std::floor(( pos[1] - boundMinP[1])/gridH ) ;
    int xi = std::floor(( pos[0] - boundMinP[0])/gridH ) ;
    int index = zi* xSize*ySize + yi * xSize + xi;
    return index;
}
bool GridVoxel::isXYBoundaryVoxel(int index)
{
    if(m_voxels[index]==0)
        return false; //不在模型上的体素没有边缘判断这种说法
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;

    int leftIndex = xLeftVoxel(index);
    int rightIndex = xRightVoxel(index);
    int yfrontIndex = yFrontVoxel(index);
    int yBehindIndex = yBehindVoxel(index);
    if(leftIndex==-1 || rightIndex==-1 || yfrontIndex==-1 || yBehindIndex==-1)
    {
        return true;
    }
    if(m_voxels[leftIndex]==0 ||m_voxels[rightIndex]==0 ||m_voxels[yfrontIndex]==0 ||m_voxels[yBehindIndex]==0 )
        return true;
    return false;

}
int GridVoxel::xLeftVoxel(int index)
{
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(xi>0)
    {
        xi -=1;
        return zi* xSize*ySize + yi * xSize + xi;
    }
    return -1;
}
int GridVoxel::xRightVoxel(int index)
{
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(xi < (xSize-1))
    {
        xi +=1;
        return zi* xSize*ySize + yi * xSize + xi;
    }
    return -1;
}
int GridVoxel::yBehindVoxel(int index)
{
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi>0)
    {
        yi -=1;
        return zi* xSize*ySize + yi * xSize + xi;
    }
    return -1;
}
int GridVoxel::yFrontVoxel(int index)
{
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi < (ySize-1))
    {
        yi +=1;
        return zi* xSize*ySize + yi * xSize + xi;
    }
    return -1;
}
int GridVoxel::zDownVoxel(int index)
{
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(zi>0)
    {
        zi -=1;
        return zi* xSize*ySize + yi * xSize + xi;
    }
    return -1;
}
int GridVoxel::zUpVoxel(int index)
{
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(zi < (zSize-1))
    {
        zi +=1;
        return zi* xSize*ySize + yi * xSize + xi;
    }
    return -1;
}
bool GridVoxel::xYGrow(int index,std::vector<int>& voxelVecOut)
{
    //std::vector<int> voxelVec;
    std::set<int> seedSet;
    std::set<int> visitSet;
    voxelVecOut.push_back(index);
    seedSet.insert(index);
    visitSet.insert(index);
    while (seedSet.size()) {
        auto itrSeed = seedSet.begin();
        int seedIndex = *itrSeed;
        seedSet.erase(itrSeed);
        int leftIndex = xLeftVoxel(index);
        int rightIndex = xRightVoxel(index);
        int yfrontIndex = yFrontVoxel(index);
        int yBehindIndex = yBehindVoxel(index);
        if(leftIndex >=0 && m_voxels[leftIndex]==1 && visitSet.find(leftIndex)==visitSet.end())
        {
            seedSet.insert(leftIndex);
            visitSet.insert(leftIndex);
            voxelVecOut.push_back(leftIndex);

        }
        if(rightIndex >=0 && m_voxels[rightIndex]==1 && visitSet.find(rightIndex)==visitSet.end())
        {
            seedSet.insert(rightIndex);
            visitSet.insert(rightIndex);
            voxelVecOut.push_back(rightIndex);

        }
        if(yfrontIndex >=0 && m_voxels[yfrontIndex]==1 && visitSet.find(yfrontIndex)==visitSet.end())
        {
            seedSet.insert(yfrontIndex);
            visitSet.insert(yfrontIndex);
            voxelVecOut.push_back(yfrontIndex);

        }
        if(yBehindIndex >=0 && m_voxels[yBehindIndex]==1 && visitSet.find(yBehindIndex)==visitSet.end())
        {
            seedSet.insert(yBehindIndex);
            visitSet.insert(yBehindIndex);
            voxelVecOut.push_back(yBehindIndex);

        }
    }
    return true;
}
bool GridVoxel::isLegalZGrow(std::vector<int>& upVoxelVec,std::vector<int>& downVoxelVec)
{
    //探测得到的上一层 upVoxelVec， 若upVoxelVec存在体素所对应的下一个层元素不在 downVoxelVec 中，则说明这个探测的模型区域出现下方分叉
    for(auto& upVoxelIndex:upVoxelVec)
    {
        int zDownVoxelIndex = zDownVoxel(upVoxelIndex);
        if(m_voxels[zDownVoxelIndex]==1 && !isXYBoundaryVoxel(zDownVoxelIndex) && std::find(downVoxelVec.begin(),downVoxelVec.end(),zDownVoxelIndex)== downVoxelVec.end())
        {
            return false;
        }
    }
    return true;
}
//upStep ，  向上增加 upStep 步骤
bool GridVoxel::calVolume(int startVoxelIndex,int upStep,std::vector<int>& volumeVec)
{
    //std::vector<int> volumeVec;
    volumeVec.push_back(startVoxelIndex);
    std::vector<int> downVoxelVec;
    std::vector<int> upVoxelVec;
    downVoxelVec.push_back(startVoxelIndex);
    for(int i=1;i<=upStep;i++)
    {
        bool isUpSucess = false;
        for(auto downOneVoxel:downVoxelVec) //最上方的一层，从中找到一个种子探测得到再上一层upVoxelVec
        {
            int upOneVoxelTemp = zUpVoxel(downOneVoxel);//种子向上方增长
            if(upOneVoxelTemp>=0)
            {
                xYGrow(upOneVoxelTemp,upVoxelVec); //向上增长成功后再水平方向生长
                if(isLegalZGrow(upVoxelVec,downVoxelVec))
                {
                    std::copy(upVoxelVec.begin(),upVoxelVec.end(),back_inserter(volumeVec));
                    downVoxelVec = upVoxelVec;
                    upVoxelVec.clear();
                    isUpSucess = true;
                    break;
                }
                else
                {
                    break; //探测到非法的向上增长，也就是该区域出现分叉
                }
            }
        }
        if(!isUpSucess)//遇到不合法的向上增长，体积计算取消。
        {
            return false;
        }
    }
    return true;
}
