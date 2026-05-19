#include "VoxelGridPart.h"

#include "Mesh/meshCommonArg.h"

#include "Utils/CustomUtils.h"
#include <QVector3D>

inline bool GridVoxelPart::pointInTriangle(std::vector<Traits::Point>& polyPts, float y, float z) {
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

inline bool GridVoxelPart::pointInTriangle(std::vector<Traits::Point>&  polyPts, float pt[2]) {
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
inline bool GridVoxelPart::pointInTriangleMyYz(std::vector<Traits::Point>& polyPts, float y, float z) {
    Traits::Point p(0,y,z);
    Traits::Point a = polyPts[0];
    Traits::Point b = polyPts[1];
    Traits::Point c = polyPts[2];
    a[0] = 0;
    b[0] = 0;
    c[0] = 0;
    return Math3DHelper::IsPointInTriangle(p,a,b,c);
}
inline bool GridVoxelPart::pointInTriangleMyXz(std::vector<Traits::Point>& polyPts, float x, float z) {
    Traits::Point p(x,0,z);
    Traits::Point a = polyPts[0];
    Traits::Point b = polyPts[1];
    Traits::Point c = polyPts[2];
    a[1] = 0;
    b[1] = 0;
    c[1] = 0;
    return Math3DHelper::IsPointInTriangle(p,a,b,c);
}
inline bool GridVoxelPart::pointInTriangleMyXy(std::vector<Traits::Point>& polyPts, float x, float y) {
    Traits::Point p(x,y,0);
    Traits::Point a = polyPts[0];
    Traits::Point b = polyPts[1];
    Traits::Point c = polyPts[2];
    a[2] = 0;
    b[2] = 0;
    c[2] = 0;
    return Math3DHelper::IsPointInTriangle(p,a,b,c);
}
//boundMinPTemp ,boundMaxPTemp 模型实际的边框，映射成 带有体素效果的边框 boundMinP  boundMaxP
void GridVoxelPart::partGridVoxelInit(MyMesh* meshPtrTemp, TreeSupportCollisionHelper* collisionCheckHelplerTemp,  Traits::Point boundMinPTemp,Traits::Point boundMaxPTemp)
{
    collisionCheckHelpler = collisionCheckHelplerTemp;
    meshPtr = meshPtrTemp;
    gridH = 0.1f;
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

//局部体素构建
bool GridVoxelPart::buildPartVoxels()
{
    long long voxelCount = xSize * ySize * zSize;
    m_voxels.reserve(voxelCount);
    m_voxels.resize(voxelCount,0);
    m_voxelsInfo.resize(voxelCount);
    voxelsXz = m_voxels;
    voxelsXy = m_voxels; //这三个容器中的体素按照相同的坐标对应关系存放
    voxelsYz = m_voxels;

    if(m_voxels.size() < voxelCount)
        return false;        //内存分配不足
    Traits::Point dir(0,0,1);
    float enableLen = boundMaxP[2] - boundMinP[2];
    for(int xIndex=0;xIndex<xSize;xIndex++)
    {
        for(int yIndex=0;yIndex<ySize;yIndex++)
        {
            Traits::Point rayOriginal = boundMinP;
            rayOriginal[0] += gridH * (xIndex + 0.5);
            rayOriginal[1] += gridH * (yIndex + 0.5);
            std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
            collisionCheckHelpler->checkRayCollision(rayOriginal,dir,enableLen,faceAreaInserct);
            for(auto& ele:faceAreaInserct)
            {
                int index =pos2VoxelIndex(std::get<2>(ele));
                bool isFront = std::get<0>(ele);
                if(isFront)
                {
                    m_voxelsInfo[index].zInCnt++;
                }
                else
                {
                    m_voxelsInfo[index].zOutCnt++;
                }
            }
        }
    }
    for(auto xi = 0; xi < xSize; xi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountXy  = 0;
            for(auto zi = 0; zi < zSize; zi++){
                int index = zi* xSize*ySize + yi * xSize + xi;


                unsigned char &voxelXy = voxelsXy[index];
                if(openCountXy==0)
                {
                    if(m_voxelsInfo[index].zInCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].zOutCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].zInCnt > m_voxelsInfo[index].zOutCnt)
                            {
                                voxelXy = (unsigned char)3; //进 》 出
                                openCountXy  =1;
                            }
                            else if(m_voxelsInfo[index].zInCnt == m_voxelsInfo[index].zOutCnt )//
                            {
                                voxelXy = (unsigned char)4; //进 == 出
                                openCountXy  = 0;
                            }
                            else
                            {
                                //不会发生的情况
                            }
                        }
                        else
                        {
                            voxelXy = (unsigned char)1; //进入
                            openCountXy  =1;
                        }
                    }
                    else
                    {

                    }
                }
                else //openCountXy==1 //之前是进入的状态
                {
                    if(m_voxelsInfo[index].zOutCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].zInCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].zOutCnt > m_voxelsInfo[index].zInCnt)
                            {
                                voxelXy = (unsigned char)5; //进 < 出
                                openCountXy  =0;
                            }
                            else if(m_voxelsInfo[index].zInCnt == m_voxelsInfo[index].zOutCnt )//
                            {
                                voxelXy = (unsigned char)4; //进 == 出
                                openCountXy  = 1; //又射进了模型新的地方
                            }
                            else
                            {
                                //不会发生的情况
                            }
                        }
                        else
                        {
                            voxelXy = (unsigned char)2; //射出
                            openCountXy  =0;
                        }
                    }
                    else
                    {
                        voxelXy = (unsigned char)1; //延续1
                        openCountXy  =1;
                    }
                }


                /*
                char svoxelXy = (char)voxelXy;
                openCountXy += svoxelXy;
                if (openCountXy > 0) //穿入模型
                    voxelXy = (unsigned char)1;
                else //穿入穿出中和抵消，或者起初没有穿入，穿出的那个体素设置为 0
                    voxelXy = (unsigned char)0;
                */
            }//for xi
        }//for yi
    }//for zi



    /*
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
*/

    m_voxels = voxelsXy;

    return true;
}
//test1 模型在 xz 一侧面片投影存在问题
bool GridVoxelPart::buildVoxels()
{
    //std::vector<unsigned char> voxelsYz; //yz    m_voxels 替代
    long long voxelCount = xSize * ySize * zSize;
    m_voxels.reserve(voxelCount);
    m_voxels.resize(voxelCount,0);
    m_voxelsInfo.resize(voxelCount);
    voxelsXz = m_voxels;
    voxelsXy = m_voxels; //这三个容器中的体素按照相同的坐标对应关系存放
    voxelsYz = m_voxels;

    if(m_voxels.size() < voxelCount)
        return false;        //内存分配不足

    //if(fCount <= 0) return false;
    for(auto f = 0; f < meshPtr->n_faces(); f++){//得到模型的边框大小，每个格子的宽度gridH，从而得到包围模型的矩体被分割的等分数，从 fromZi 到 toZi 是模型所占据的部分
        //if(mCancelFunc()) return false;
        //mProgressFunc(29.0f*f/fCount);


        OpenMesh::FaceHandle face = meshPtr->face_handle(f);
        Traits::Point triBoundMinP(1e8,1e8,1e8);
        Traits::Point triboundMaxP(-1e8,-1e8,-1e8);
        std::vector<Traits::Point> triVertV;
        for(const auto& vert:meshPtr->fv_range(face))
        {
            Traits::Point p =  meshPtr->point(vert);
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
        Traits::Point fn = meshPtr->calc_face_normal(face);
        float triD = -Math3DHelper::dotProduct(triVertV[0],fn) ;//原点（0,0,0）到面片的距离

        int fromZi = std::floor(( triBoundMinP[2] - boundMinP[2])/gridH ); //此处注意索引问题
        int toZi = std::floor(( triboundMaxP[2] - boundMinP[2])/gridH );
        int fromYi = std::floor(( triBoundMinP[1] - boundMinP[1])/gridH ) ;
        int toYi = std::floor(( triboundMaxP[1] - boundMinP[1])/gridH );
        int fromXi = std::floor(( triBoundMinP[0] - boundMinP[0])/gridH ) ;
        int toXi = std::floor(( triboundMaxP[0] - boundMinP[0])/gridH );


        if(std::abs(fn[0]) > 1e-3) //之前被注释
        {
            for(auto zi = fromZi; zi <= toZi; zi++){
                float zv = boundMinP[2] + gridH * (zi + 0.5);//体素投影到 zy 平面上的中心点坐标
                for(auto yi = fromYi; yi <= toYi; yi++){
                    float yv = boundMinP[1] + gridH * (yi + 0.5);
                    if(pointInTriangleMyYz(triVertV, yv, zv)){
                        float crossX = -(fn[1] * yv + fn[2] * zv + triD) / fn[0];        //TODO: bug triangle.normal[0]==0的情况
                        int xi = std::floor((crossX - boundMinP[0]) / gridH );
                        const char upValue = (char)-1;
                        const char downValue = (char)1;
                        int index = zi* xSize*ySize + yi * xSize + xi;
                        if(index==12356)
                            index = index;
                        if(index==12366)
                            index = index;
                        char tempValue = (fn[0] > 0 ? upValue : downValue);//穿入模型是1 ，穿出模型是 -1
                        if(tempValue < 0 )
                            m_voxelsInfo[index].xOutCnt++; //穿出
                        else
                            m_voxelsInfo[index].xInCnt++;//穿入
                        //voxelsYz[index] = (char)(voxelsYz[index]) + tempValue;
                    }//if pointInTriangle
                }//for yi
            }//for zi
        }

        if(std::abs(fn[1]) > 1e-3) //射线 是从 负 向 正的方向投射
        {
            for(auto zi = fromZi; zi <= toZi; zi++){
                float zv = boundMinP[2] + gridH * (zi + 0.5);
                for(auto xi = fromXi; xi <= toXi; xi++){
                    float xv = boundMinP[0] + gridH * (xi + 0.5); //穿过体素中心的射线
                    if(pointInTriangleMyXz(triVertV, xv, zv)){ //面片占据的体素区域，取 XZ一侧，将面片投影到 XZ，判断体素中心点是否落在面片内，落内部则出现射线相交
                        // （xv,crossY,zv）是射线交face 的交点，这个交点到法向的投影也就是 原点到 face的有向距离
                        float crossY = -(fn[0] * xv + fn[2] * zv + triD) / fn[1];   //点到面片距离 triD = fn[0] * xv + fn[2] * zv+ crossY*fn[1]    //TODO: bug triangle.normal[0]==0的情况
                        int yi = std::floor((crossY - boundMinP[1]) / gridH );
                        const char upValue = (char)-1;
                        const char downValue = (char)1;
                        //int index = zi* xSize*ySize + xi * ySize + yi;
                        int index = zi* xSize*ySize + yi * xSize + xi; //voxelsXz数组中线性存放三维信息 ，一个面有xSize*ySize元素 ，一条线有 xSize个元素
                        if(index==12356) // 2序号最低点
                            index = index;
                        if(index==12366)
                            index = index;
                        char tempValue = (fn[1] > 0 ? upValue : downValue);// fn[1] > 0 面片法向朝上，射线从底部发出，所以是穿出模型， 穿入模型是1 downValue ，穿出模型是 upValue -1

                        if(tempValue < 0 )
                            m_voxelsInfo[index].yOutCnt++; //穿出
                        else
                            m_voxelsInfo[index].yInCnt++;//穿入

                        //voxelsXz[index] = (char)(voxelsXz[index]) + tempValue; //穿入穿出 1和-1 会发生抵消
                        //当前面片占据的像素，传入则为 1， 穿出则为 -1，问题： 在一个体素内，出现模型的薄片，有射线进入与穿出，这种体素该如何设置？？
                        //或者一个体素内出现两个面片，两个面片是不关联的，射线先出，再进另一个面片
                        //目前这个写法 在同一个体素内先传入后穿出，或者先穿出 后穿入 都当做 voxelsXz[index] 0 值
                    }//if pointInTriangle
                }//for yi
            }//for zi
        }

        if(std::abs(fn[2]) > 1e-3)//之前被注释  //破坏了穿入穿出的前后关系，平行射线的面片如何处理？？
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
                        if(index==12356)
                            index = index;
                        if(index==12366)
                            index = index;
                        char tempValue = (fn[2] > 0 ? upValue : downValue);//穿入模型是1 ，穿出模型是 -1
                        if(tempValue < 0 )
                            m_voxelsInfo[index].zOutCnt++; //穿出
                        else
                            m_voxelsInfo[index].zInCnt++;//穿入
                        //voxelsXy[index] = (char)(voxelsXy[index]) + tempValue;
                    }//if pointInTriangle
                }//for yi
            }//for zi
        }




    }//for f


    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountYz  = 0;

            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                unsigned char &voxelYz = voxelsYz[index];
                if(openCountYz==0)
                {
                    if(m_voxelsInfo[index].xInCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].xOutCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].xInCnt > m_voxelsInfo[index].xOutCnt)
                            {
                                voxelYz = (unsigned char)3; //进 》 出
                                openCountYz  =1;
                            }
                            else if(m_voxelsInfo[index].xInCnt == m_voxelsInfo[index].xOutCnt )//
                            {
                                voxelYz = (unsigned char)4; //进 == 出
                                openCountYz  = 0;
                            }
                            else
                            {
                                //不会发生的情况
                            }
                        }
                        else
                        {
                            voxelYz = (unsigned char)1; //进入
                            openCountYz  =1;
                        }
                    }
                    else
                    {

                    }
                }
                else //openCountYz==1 //之前是进入的状态
                {
                    if(m_voxelsInfo[index].xOutCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].xInCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].xOutCnt > m_voxelsInfo[index].xInCnt)
                            {
                                voxelYz = (unsigned char)5; //进 < 出
                                openCountYz  =0;
                            }
                            else if(m_voxelsInfo[index].xInCnt == m_voxelsInfo[index].xOutCnt )//
                            {
                                voxelYz = (unsigned char)4; //进 == 出
                                openCountYz  = 1; //又射进了模型新的地方
                            }
                            else
                            {
                                //不会发生的情况
                            }
                        }
                        else
                        {
                            voxelYz = (unsigned char)2; //射出
                            openCountYz  =0;
                        }
                    }
                    else
                    {
                        voxelYz = (unsigned char)1; //延续1
                        openCountYz  =1;
                    }
                }

                /*
                char svoxel = (char)voxel;
                openCount += svoxel;
                if (openCount > 0) //穿入模型
                    voxel = (unsigned char)1;
                else //穿入穿出中和抵消，或者起初没有穿入，穿出的那个体素设置为 0
                    voxel = (unsigned char)0;
                */

            }//for xi
        }//for yi
    }//for zi

    for(auto xi = 0; xi < xSize; xi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto zi = 0; zi < zSize; zi++){
            int openCountXz  = 0;
            std::vector<VoxelRayInfo> voxelsLineInfo;
            for(auto yi = 0; yi < ySize; yi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                VoxelRayInfo& voxelRayInfo = m_voxelsInfo[index];
                voxelsLineInfo.push_back(voxelRayInfo);
            }
            for(auto yi = 0; yi < ySize; yi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                unsigned char &voxelXz = voxelsXz[index];
                VoxelRayInfo& voxelRayInfo = m_voxelsInfo[index];
                if(openCountXz==0)
                {
                    if(m_voxelsInfo[index].yInCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].yOutCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].yInCnt > m_voxelsInfo[index].yOutCnt)
                            {
                                voxelXz = (unsigned char)3; //进 》 出
                                openCountXz  =1;
                            }
                            else if(m_voxelsInfo[index].yInCnt == m_voxelsInfo[index].yOutCnt )//
                            {
                                voxelXz = (unsigned char)4; //进 == 出
                                openCountXz  = 0;
                            }
                            else //m_voxelsInfo[index].yInCnt < m_voxelsInfo[index].yOutCnt
                            {
                                voxelXz = (unsigned char)5; //进 < 出 //这种情况原理上是不会发生的
                                openCountXz  = 0 ;
                            }
                        }
                        else
                        {
                            voxelXz = (unsigned char)1; //进入
                            openCountXz  =1;
                        }
                    }
                    else //此时体素继续保持为 0
                    {
                        //voxelXz = (unsigned char)0;
                        //openCountXz  = 0;
                    }
                }
                else //openCountXz==1 //之前是进入的状态
                {
                    if(m_voxelsInfo[index].yOutCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].yInCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].yOutCnt > m_voxelsInfo[index].yInCnt)
                            {
                                voxelXz = (unsigned char)5; //进 < 出
                                openCountXz  =0;
                            }
                            else if(m_voxelsInfo[index].yInCnt == m_voxelsInfo[index].yOutCnt )//
                            {
                                voxelXz = (unsigned char)4; //进 == 出
                                openCountXz  = 1; //又射进了模型新的地方
                            }
                            else // m_voxelsInfo[index].yOutCnt < m_voxelsInfo[index].yInCnt
                            {
                                voxelXz = (unsigned char)3; // 出 < 进  原理上不会发生到这步
                                openCountXz  = 1;
                            }
                        }
                        else
                        {
                            voxelXz = (unsigned char)2; //射出
                            openCountXz  =0;
                        }
                    }
                    else
                    {
                        voxelXz = (unsigned char)1; //延续体素为 1
                        openCountXz  = 1;
                    }
                }

                /*
                char svoxelXz = (char)voxelXz;
                openCountXz += svoxelXz;
                if (openCountXz > 0) //穿入模型
                    voxelXz = (unsigned char)1;
                else //穿入为1， 穿入后没遇到穿出前也为1 ，遇到穿出时立即中和抵消改为 0， 或者一直没有经历穿入穿出的空白区域的体素设置为 0
                    voxelXz = (unsigned char)0;
                */

            }//for xi
        }//for yi
    }//for zi

    for(auto xi = 0; xi < xSize; xi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountXy  = 0;
            for(auto zi = 0; zi < zSize; zi++){
                int index = zi* xSize*ySize + yi * xSize + xi;


                unsigned char &voxelXy = voxelsXy[index];
                if(openCountXy==0)
                {
                    if(m_voxelsInfo[index].zInCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].zOutCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].zInCnt > m_voxelsInfo[index].zOutCnt)
                            {
                                voxelXy = (unsigned char)3; //进 》 出
                                openCountXy  =1;
                            }
                            else if(m_voxelsInfo[index].zInCnt == m_voxelsInfo[index].zOutCnt )//
                            {
                                voxelXy = (unsigned char)4; //进 == 出
                                openCountXy  = 0;
                            }
                            else
                            {
                                //不会发生的情况
                            }
                        }
                        else
                        {
                            voxelXy = (unsigned char)1; //进入
                            openCountXy  =1;
                        }
                    }
                    else
                    {

                    }
                }
                else //openCountXy==1 //之前是进入的状态
                {
                    if(m_voxelsInfo[index].zOutCnt >0) //这种一个体素有进有出的情况一定是  先进后出
                    {
                        if(m_voxelsInfo[index].zInCnt > 0) //交叉点
                        {
                            if(m_voxelsInfo[index].zOutCnt > m_voxelsInfo[index].zInCnt)
                            {
                                voxelXy = (unsigned char)5; //进 < 出
                                openCountXy  =0;
                            }
                            else if(m_voxelsInfo[index].zInCnt == m_voxelsInfo[index].zOutCnt )//
                            {
                                voxelXy = (unsigned char)4; //进 == 出
                                openCountXy  = 1; //又射进了模型新的地方
                            }
                            else
                            {
                                //不会发生的情况
                            }
                        }
                        else
                        {
                            voxelXy = (unsigned char)2; //射出
                            openCountXy  =0;
                        }
                    }
                    else
                    {
                        voxelXy = (unsigned char)1; //延续1
                        openCountXy  =1;
                    }
                }


                /*
                char svoxelXy = (char)voxelXy;
                openCountXy += svoxelXy;
                if (openCountXy > 0) //穿入模型
                    voxelXy = (unsigned char)1;
                else //穿入穿出中和抵消，或者起初没有穿入，穿出的那个体素设置为 0
                    voxelXy = (unsigned char)0;
                */
            }//for xi
        }//for yi
    }//for zi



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

    m_voxels = voxelsXz;



    //test
    std::vector<QVector3D> pointVec;
    for(int i=0;i<m_voxels.size();i++)
    {
        if(m_voxels[i] >= (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

    std::vector<QVector3D> pointVoxelsXzVec;
    for(int i=0;i<voxelsXz.size();i++)
    {
        if(voxelsXz[i] >= (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsXzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXzVec.obj");
    pointVoxelsXzVec.clear();
    for(int i=0;i<voxelsXz.size();i++)
    {
        if(voxelsXz[i] == (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsXzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXzVec_1.obj");
    pointVoxelsXzVec.clear();
    for(int i=0;i<voxelsXz.size();i++)
    {
        if(voxelsXz[i] == (unsigned char)2)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsXzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXzVec_2.obj");
    pointVoxelsXzVec.clear();
    for(int i=0;i<voxelsXz.size();i++)
    {
        if(voxelsXz[i] == (unsigned char)3)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsXzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXzVec_3.obj");
    pointVoxelsXzVec.clear();
    for(int i=0;i<voxelsXz.size();i++)
    {
        if(voxelsXz[i] == (unsigned char)4)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsXzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXzVec_4.obj");
    pointVoxelsXzVec.clear();
    for(int i=0;i<voxelsXz.size();i++)
    {
        if(voxelsXz[i] == (unsigned char)5)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsXzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXzVec_5.obj");






    std::vector<QVector3D> pointVoxelsXyVec;
    for(int i=0;i<voxelsXy.size();i++)
    {
        if(voxelsXy[i] >= (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXyVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsXyVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXyVec.obj");
    pointVoxelsXyVec.clear();
    for(int i=0;i<voxelsXy.size();i++)
    {
        if(voxelsXy[i] == (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXyVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }
    }
    MeshCommonArg::writePoints( pointVoxelsXyVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXyVec_1.obj");
    pointVoxelsXyVec.clear();
    for(int i=0;i<voxelsXy.size();i++)
    {
        if(voxelsXy[i] == (unsigned char)2)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXyVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }
    }
    MeshCommonArg::writePoints( pointVoxelsXyVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXyVec_2.obj");
    pointVoxelsXyVec.clear();
    for(int i=0;i<voxelsXy.size();i++)
    {
        if(voxelsXy[i] == (unsigned char)3)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXyVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }
    }
    MeshCommonArg::writePoints( pointVoxelsXyVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXyVec_3.obj");
    pointVoxelsXyVec.clear();
    for(int i=0;i<voxelsXy.size();i++)
    {
        if(voxelsXy[i] == (unsigned char)4)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXyVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }
    }
    MeshCommonArg::writePoints( pointVoxelsXyVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXyVec_4.obj");
    for(int i=0;i<voxelsXy.size();i++)
    {
        if(voxelsXy[i] == (unsigned char)5)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsXyVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }
    }
    MeshCommonArg::writePoints( pointVoxelsXyVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsXyVec_5.obj");





    std::vector<QVector3D> pointVoxelsYzVec;
    for(int i=0;i<voxelsYz.size();i++)
    {
        if(voxelsYz[i] == (unsigned char)1)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsYzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsYzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsYzVec_1.obj");
    pointVoxelsYzVec.clear();
    for(int i=0;i<voxelsYz.size();i++)
    {
        if(voxelsYz[i] == (unsigned char)2)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsYzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsYzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsYzVec_2.obj");

    pointVoxelsYzVec.clear();
    for(int i=0;i<voxelsYz.size();i++)
    {
        if(voxelsYz[i] == (unsigned char)3)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsYzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsYzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsYzVec_3.obj");
    pointVoxelsYzVec.clear();
    for(int i=0;i<voxelsYz.size();i++)
    {
        if(voxelsYz[i] == (unsigned char)4)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsYzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsYzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsYzVec_4.obj");
    pointVoxelsYzVec.clear();
    for(int i=0;i<voxelsYz.size();i++)
    {
        if(voxelsYz[i] == (unsigned char)5)
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVoxelsYzVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    MeshCommonArg::writePoints( pointVoxelsYzVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_pointVoxelsYzVec_5.obj");

    return true;
}

int GridVoxelPart::pos2VoxelIndex(QVector3D pos)
{
    int zi = std::floor(( pos[2] - boundMinP[2])/gridH ); //此处注意索引问题
    int yi = std::floor(( pos[1] - boundMinP[1])/gridH ) ;
    int xi = std::floor(( pos[0] - boundMinP[0])/gridH ) ;
    int index = zi* xSize*ySize + yi * xSize + xi;
    return index;
}
bool GridVoxelPart::isXYBoundaryVoxel(int index)
{
    if(m_voxels[index]>1 )
    {
        return true;
    }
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
    //if(m_voxels[leftIndex]>1 ||m_voxels[rightIndex]>1 ||m_voxels[yfrontIndex]>1 ||m_voxels[yBehindIndex]>1 )
       // return true;
    return false;

}
// x 减 1
int GridVoxelPart::xLeftVoxel(int index)
{
    if(index < 0 || index >= voxelsYz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(xi>0)
    {
        xi -=1;
        int leftIndex = zi* xSize*ySize + yi * xSize + xi;
        if(voxelsYz[leftIndex]>0)
            return leftIndex;
    }
    return -1;
}
int GridVoxelPart::xLeftVoxelForce(int index)
{
    if(index < 0 || index >= voxelsYz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(xi>0)
    {
        xi -=1;
        int leftIndex = zi* xSize*ySize + yi * xSize + xi;
        return leftIndex;
    }
    return -1;
}
int GridVoxelPart::xRightVoxel(int index)
{
    if(index < 0 || index >= voxelsYz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(xi < (xSize-1))
    {
        xi +=1;
        int rightIndex = zi* xSize*ySize + yi * xSize + xi;
        if(voxelsYz[rightIndex]>0)
            return rightIndex;
    }
    return -1;
}
int GridVoxelPart::xRightVoxelForce(int index)
{
    if(index < 0 || index >= voxelsYz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(xi < (xSize-1))
    {
        xi +=1;
        int rightIndex = zi* xSize*ySize + yi * xSize + xi;
            return rightIndex;
    }
    return -1;
}
// y 减去 1
int GridVoxelPart::yBehindVoxel(int index)
{
    if(index < 0 || index >= voxelsXz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi>0)
    {
        yi -=1;
        int behindIndex = zi* xSize*ySize + yi * xSize + xi;
        if(voxelsXz[behindIndex]>0)
            return behindIndex;
    }
    return -1;
}
int GridVoxelPart::yBehindVoxelForce(int index)
{
    if(index < 0 || index >= voxelsXz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi>0)
    {
        yi -=1;
        int behindIndex = zi* xSize*ySize + yi * xSize + xi;
        return behindIndex;
    }
    return -1;
}
int GridVoxelPart::yFrontVoxel(int index)
{
    if(index < 0 || index >= voxelsXz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi < (ySize-1))
    {
        yi +=1;
        int frontIndex = zi* xSize*ySize + yi * xSize + xi;
        if(voxelsXz[frontIndex]>0)
            return frontIndex;
    }
    return -1;
}
int GridVoxelPart::yFrontVoxelForce(int index)
{
    if(index < 0 || index >= voxelsXz.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi < (ySize-1))
    {
        yi +=1;
        int frontIndex = zi* xSize*ySize + yi * xSize + xi;
        return frontIndex;
    }
    return -1;
}
//z 减去 1
int GridVoxelPart::zDownVoxel(int index)
{
    if(index < 0 || index >= voxelsXy.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(zi>0)
    {
        zi -=1;
        int downIndex = zi* xSize*ySize + yi * xSize + xi;
        if(voxelsXy[downIndex]>0)
            return downIndex;
    }
    return -1;
}
int GridVoxelPart::zUpVoxel(int index)
{
    if(index < 0 || index >= voxelsXy.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;

    if(zi < (zSize-1))
    {
        zi +=1;
        int upIndex = zi* xSize*ySize + yi * xSize + xi;
        if(voxelsXy[upIndex]>0)
            return upIndex;
    }
    return -1;
}
int GridVoxelPart::zUpVoxelForce(int index)
{
    if(index < 0 || index >= voxelsXy.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;

    if(zi < (zSize-1))
    {
        zi +=1;
        int upIndex = zi* xSize*ySize + yi * xSize + xi;
        return upIndex;
    }
    return -1;
}
//目前除了第一层的种子可能会是 3,4,5 体素值，这种情况不会进行水平生长，其他情况不会有种子为 3,4,5
bool GridVoxelPart::xYGrow(int index,std::vector<int>& voxelVecOut,int vertCntIndex)
{
    static int xYGrowCnt = 0;
    xYGrowCnt++;
    if(xYGrowCnt==8 || xYGrowCnt==9 || xYGrowCnt==10)
    {
        xYGrowCnt = xYGrowCnt;
    }
    if(false)
    { //此处可以写出 zi 层面的所有体素情况，但没必要，因为体素化时已经输出了全局的体素化信息，用全局的数据去分析即可
        //if(index < 0 || index >= m_voxels.size())
            //return QVector3D(0,0,0);
        int zi = index/(xSize*ySize); //此处注意索引问题
        int yi = (index-(xSize*ySize)*zi)/(xSize);
        int xi = index-(xSize*ySize)*zi - yi*xSize ;
        for(int x=0;x<xSize;x++)
        {
            for(int y=0;y<ySize;y++) //遍历第 zi  层面的所有体素
            {
                int indexTemp = zi* xSize*ySize + y * xSize + x;
                //if()
            }
        }

    }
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
        int leftIndex = xLeftVoxel(seedIndex);
        int rightIndex = xRightVoxel(seedIndex);
        int yfrontIndex = yFrontVoxel(seedIndex);
        int yBehindIndex = yBehindVoxel(seedIndex);
        unsigned char valueLeft;
        unsigned char valueRight;
        unsigned char valueFront;
        unsigned char valueBehind;
        unsigned char valueSeedIndexYZ;
        unsigned char valueSeedIndexXZ;
        if(leftIndex >=0)
            valueLeft = voxelsYz[leftIndex];
        if(rightIndex >=0)
            valueRight = voxelsYz[rightIndex];
        if(yfrontIndex >=0)
            valueFront = voxelsXz[yfrontIndex];
        if(yBehindIndex >=0)
            valueBehind = voxelsXz[yBehindIndex];

        if(seedIndex >=0)
            valueSeedIndexYZ = voxelsYz[seedIndex];
        if(seedIndex >=0)
            valueSeedIndexXZ = voxelsXz[seedIndex];

        if(leftIndex >=0 && voxelsYz[leftIndex]>=(unsigned char)1 && visitSet.find(leftIndex)==visitSet.end())
        {
            if(voxelsYz[seedIndex] == (unsigned char)2) //体素    目前是2， 3,4,5    3：射线 出小于 进，4 出等于进，5 出大于进，  后期需要考虑优化成 出==进  分为 先进后出， 先出后进
            {
                if(voxelsYz[leftIndex]==(unsigned char)1)
                    seedSet.insert(leftIndex);
                visitSet.insert(leftIndex);
                voxelVecOut.push_back(leftIndex);
            }
            else if(voxelsYz[seedIndex] == (unsigned char)3) // 种子若为 3,4,5 则不进行生长，但最低点所在体素是有可能处于这种 3,4,5 状态的。这种情况不去生长，直接暂定认为最低点体素所在的 xy 层面就只有这一个体素
            {

            }
            else if(voxelsYz[seedIndex] == (unsigned char)4)//有先进后出，先出后进之分
            {

            }
            else if(voxelsYz[seedIndex] == (unsigned char)5)
            {

            }
            else if(voxelsYz[seedIndex] <= (unsigned char)0)
            {

            }
            else //种子为 1的体素周围的 非0 体素都需要纳入体积，但纳入作为新种子后，后续这个种子不一定能膨胀生长
            {
                if(voxelsYz[leftIndex]==(unsigned char)1)
                    seedSet.insert(leftIndex);

                visitSet.insert(leftIndex);
                voxelVecOut.push_back(leftIndex); //纳入体积引起稍微的压强误差是没有关系的，不要影响种子就行
            }


        }
        if(rightIndex >=0 && voxelsYz[rightIndex]>=(unsigned char)1 && visitSet.find(rightIndex)==visitSet.end())
        {
            if(voxelsYz[seedIndex] == (unsigned char)2) //体素    目前是2， 3,4,5    3：射线 出小于 进，4 出等于进，5 出大于进，  后期需要考虑优化成 出==进  分为 先进后出， 先出后进
            {

            }
            else if(voxelsYz[seedIndex] == (unsigned char)3)
            {

            }
            else if(voxelsYz[seedIndex] == (unsigned char)4)
            {

            }
            else if(voxelsYz[seedIndex] == (unsigned char)5)
            {

            }
            else if(voxelsYz[seedIndex] <= (unsigned char)0)
            {

            }
            else //种子为 1的体素周围的 非0 体素都需要纳入体积，但纳入作为新种子后，后续这个种子不一定能膨胀生长
            {
                if(voxelsYz[rightIndex]==(unsigned char)1 || voxelsYz[rightIndex]==(unsigned char)2) //此处 5值，出大于进的右侧体素没有考虑进来，逻辑上可能有风险
                    seedSet.insert(rightIndex);

                visitSet.insert(rightIndex);
                voxelVecOut.push_back(rightIndex); //纳入体积引起稍微的压强误差是没有关系的，不要影响种子就行
            }


        }
        if(yfrontIndex >=0 && voxelsXz[yfrontIndex]>=(unsigned char)1 && visitSet.find(yfrontIndex)==visitSet.end())
        {
            if(voxelsXz[seedIndex] == (unsigned char)2) //体素    目前是2， 3,4,5    3：射线 出小于 进，4 出等于进，5 出大于进，  后期需要考虑优化成 出==进  分为 先进后出， 先出后进
            {

            }
            else if(voxelsXz[seedIndex] == (unsigned char)3)
            {

            }
            else if(voxelsXz[seedIndex] == (unsigned char)4)
            {

            }
            else if(voxelsXz[seedIndex] == (unsigned char)5)
            {

            }
            else if(voxelsXz[seedIndex] <= (unsigned char)0)
            {

            }
            else //种子为 1的体素周围的 非0 体素都需要纳入体积，但纳入作为新种子后，后续这个种子不一定能膨胀生长
            {
                if(voxelsXz[yfrontIndex]==(unsigned char)1 || voxelsXz[yfrontIndex]==(unsigned char)2) //此处 5值，出大于进的右侧体素没有考虑进来，逻辑上可能有风险
                    seedSet.insert(yfrontIndex);

                visitSet.insert(yfrontIndex);
                voxelVecOut.push_back(yfrontIndex); //纳入体积引起稍微的压强误差是没有关系的，不要影响种子就行
            }


        }
        if(yBehindIndex >=0 && voxelsXz[yBehindIndex]>=(unsigned char)1 && visitSet.find(yBehindIndex)==visitSet.end())
        {
            if(voxelsXz[seedIndex] == (unsigned char)2) //体素    目前是2， 3,4,5    3：射线 出小于 进，4 出等于进，5 出大于进，  后期需要考虑优化成 出==进  分为 先进后出， 先出后进
            {
                if(voxelsXz[yBehindIndex]==(unsigned char)1)
                    seedSet.insert(yBehindIndex);
                visitSet.insert(yBehindIndex);
                voxelVecOut.push_back(yBehindIndex);
            }
            else if(voxelsXz[seedIndex] == (unsigned char)3)
            {

            }
            else if(voxelsXz[seedIndex] == (unsigned char)4)
            {

            }
            else if(voxelsXz[seedIndex] == (unsigned char)5)
            {

            }
            else if(voxelsXz[seedIndex] <= (unsigned char)0)
            {

            }
            else //种子为 1的体素周围的 非0 体素都需要纳入体积，但纳入作为新种子后，后续这个种子不一定能膨胀生长
            {
                if(voxelsXz[yBehindIndex]==(unsigned char)1)
                    seedSet.insert(yBehindIndex);

                visitSet.insert(yBehindIndex);
                voxelVecOut.push_back(yBehindIndex); //纳入体积引起稍微的压强误差是没有关系的，不要影响种子就行
            }



        }
    }

    //test
    std::vector<QVector3D> pointVec;
    for(int j=0;j<voxelVecOut.size();j++)
    {
        int i = voxelVecOut[j]; //voxelVecOut[i] 是 index体素序号值
        {
            int zi = i/(xSize*ySize) ;
            int yi = (i-xSize*ySize*zi)/xSize ;
            int xi = (i-xSize*ySize*zi - yi*xSize);
            pointVec.emplace_back((xi+0.5)*gridH + boundMinP[0],(yi+0.5)*gridH+ boundMinP[1],(zi+0.5)*gridH+ boundMinP[2]);
        }

    }
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\xyGrow_"+QString::number(vertCntIndex)+"_"+QString::number(xYGrowCnt) +".obj";
    MeshCommonArg::writePoints( pointVec,path.toStdString());

    return true;
}
//只要 upVoxelVec的下方存在体素不属于  前一层 downVoxelVec中，则认为遇到了分叉，暂且不考虑这个分叉所占的xyGrow 中的面积比例
//优化时可以将这个比例做下容许误差。
bool GridVoxelPart::isLegalZGrow(std::vector<int>& upVoxelVec,std::vector<int>& downVoxelVec)
{
    //探测得到的上一层 upVoxelVec， 若upVoxelVec存在体素所对应的下一个层元素不在 downVoxelVec 中，则说明这个探测的模型区域出现下方分叉
    for(auto& upVoxelIndex:upVoxelVec)
    {
        int zDownVoxelIndex = zDownVoxel(upVoxelIndex);
        if(zDownVoxelIndex <0)
            continue;
        bool isBoundaryVox = isXYBoundaryVoxel(zDownVoxelIndex);//逻辑上讲不需要这种边缘检测，边缘体素的下方点即便是另一个基础结构，一样是非法增长，而且薄壁模型一层的体素可能都是边缘点
        isBoundaryVox = false;//临时注释？？
        unsigned char value1 = m_voxels[zDownVoxelIndex];
        unsigned char value2 = voxelsXz[zDownVoxelIndex];
        unsigned char value3 = voxelsXy[zDownVoxelIndex];
        unsigned char value4 = voxelsYz[zDownVoxelIndex];

        unsigned char value5 = voxelsXz[upVoxelIndex];
        unsigned char value6 = voxelsXy[upVoxelIndex];
        unsigned char value7 = voxelsYz[upVoxelIndex];
        if( ((voxelsXz[zDownVoxelIndex] == (unsigned char)1)||(voxelsYz[zDownVoxelIndex] == (unsigned char)1) ) && !isBoundaryVox && std::find(downVoxelVec.begin(),downVoxelVec.end(),zDownVoxelIndex)== downVoxelVec.end())
        {
            /*
            int xLeft = xLeftVoxel(zDownVoxelIndex);
            int yBehind = yBehindVoxel(zDownVoxelIndex);
            if(xLeft >=0 && voxelsYz[xLeft] == (unsigned char)1)
                continue;
            if(yBehind >=0 && voxelsXz[yBehind] == (unsigned char)1)
                continue;
            */

            return false;
        }
    }
    return true;
}
QVector3D GridVoxelPart::voxelIndex2Pos(int index)
{
    if(index < 0 || index >= m_voxels.size())
        return QVector3D(0,0,0);
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(xi >= xSize || xi <0)
        return QVector3D(0,0,0);
    if(yi >= ySize || yi <0)
        return QVector3D(0,0,0);
    if(zi >= zSize || zi <0)
        return QVector3D(0,0,0);
    float x = xi*gridH + 0.5f*gridH + boundMinP[0];
    float y = yi*gridH + 0.5f*gridH + boundMinP[1];
    float z = zi*gridH + 0.5f*gridH + boundMinP[2];
    return QVector3D(x,y,z);

}
void  GridVoxelPart::testGridVoxel(int startVoxelIndex)
{
   int up1Index = zUpVoxel(startVoxelIndex);
    int up2Index = zUpVoxel(up1Index);
   int up3Index = zUpVoxel(up2Index);
    int up4Index = zUpVoxel(up3Index);
   std::vector<int> upIndexV;
    upIndexV.push_back(up1Index);
    upIndexV.push_back(up2Index);
    upIndexV.push_back(up3Index);
    upIndexV.push_back(up4Index);


    int left4_1 = xLeftVoxel(up4Index);
    int left4_2 = xLeftVoxel(left4_1);
    int left4_3 = xLeftVoxel(left4_2);
    int left4_4 = xLeftVoxel(left4_3);
    std::vector<int> leftIndexV;
    leftIndexV.push_back(left4_1);
    leftIndexV.push_back(left4_2);
    leftIndexV.push_back(left4_3);
    leftIndexV.push_back(left4_4);


    int right4_1 = xRightVoxel(up4Index);
    int right4_2 = xRightVoxel(right4_1);
    int right4_3 = xRightVoxel(right4_2);
    int right4_4 = xRightVoxel(right4_3);
    std::vector<int> rightIndexV;
    rightIndexV.push_back(right4_1);
    rightIndexV.push_back(right4_2);
    rightIndexV.push_back(right4_3);
    rightIndexV.push_back(right4_4);


    int dowm4_1 = zDownVoxel(up4Index);
    int dowm4_2 = zDownVoxel(dowm4_1);
    int dowm4_3 = zDownVoxel(dowm4_2);
    int dowm4_4 = zDownVoxel(dowm4_3);
    std::vector<int> downIndexV;
    downIndexV.push_back(dowm4_1);
    downIndexV.push_back(dowm4_2);
    downIndexV.push_back(dowm4_3);
    downIndexV.push_back(dowm4_4);


    int front4_1 = yFrontVoxel(up4Index);
    int front4_2 = yFrontVoxel(front4_1);
    int front4_3 = yFrontVoxel(front4_2);
    int front4_4 = yFrontVoxel(front4_3);
    std::vector<int> frontIndexV;
    frontIndexV.push_back(front4_1);
    frontIndexV.push_back(front4_2);
    frontIndexV.push_back(front4_3);
    frontIndexV.push_back(front4_4);


    int behind4_1 = yBehindVoxel(up4Index);
    int behind4_2 = yBehindVoxel(behind4_1);
    int behind4_3 = yBehindVoxel(behind4_2);
    int behind4_4 = yBehindVoxel(behind4_3);
    std::vector<int> behindIndexV;
    behindIndexV.push_back(behind4_1);
    behindIndexV.push_back(behind4_2);
    behindIndexV.push_back(behind4_3);
    behindIndexV.push_back(behind4_4);


    std::vector<int> up1IndexGrowVec;
    xYGrow(up1Index,up1IndexGrowVec);
    std::vector<int> up2IndexGrowVec;
    xYGrow(up2Index,up2IndexGrowVec);
    std::vector<int> up3IndexGrowVec;
    xYGrow(up3Index,up3IndexGrowVec);
    std::vector<int> up4IndexGrowVec;
    xYGrow(up4Index,up4IndexGrowVec);

    std::vector<QVector3D> qPVec;
    for(auto& index:upIndexV)
    {
        qPVec.push_back(voxelIndex2Pos(index));
    }
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_upIndexV"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec,path.toStdString());

    std::vector<QVector3D> qPVec1;
    for(auto& index:leftIndexV)
    {
        qPVec1.push_back(voxelIndex2Pos(index));
    }
    QString path1 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_leftIndexV"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec1,path1.toStdString());

    std::vector<QVector3D> qPVec2;
    for(auto& index:rightIndexV)
    {
        qPVec2.push_back(voxelIndex2Pos(index));
    }
    QString path2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_rightIndexV"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec2,path2.toStdString());

    std::vector<QVector3D> qPVec3;
    for(auto& index:downIndexV)
    {
        qPVec3.push_back(voxelIndex2Pos(index));
    }
    QString path3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_downIndexV"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec3,path3.toStdString());

    std::vector<QVector3D> qPVec4;
    for(auto& index:frontIndexV)
    {
        qPVec4.push_back(voxelIndex2Pos(index));
    }
    QString path4 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_frontIndexV"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec4,path4.toStdString());

    std::vector<QVector3D> qPVec5;
    for(auto& index:behindIndexV)
    {
        qPVec5.push_back(voxelIndex2Pos(index));
    }
    QString path5 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_behindIndexV"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec5,path5.toStdString());

    std::vector<QVector3D> qPVec6;
    for(auto& index:up1IndexGrowVec)
    {
        qPVec6.push_back(voxelIndex2Pos(index));
    }
    QString path6 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_up1IndexGrowVec"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec6,path6.toStdString());

    std::vector<QVector3D> qPVec7;
    for(auto& index:up2IndexGrowVec)
    {
        qPVec7.push_back(voxelIndex2Pos(index));
    }
    QString path7 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_up2IndexGrowVec"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec7,path7.toStdString());

    std::vector<QVector3D> qPVec8;
    for(auto& index:up3IndexGrowVec)
    {
        qPVec8.push_back(voxelIndex2Pos(index));
    }
    QString path8 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_up3IndexGrowVec"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec8,path8.toStdString());

    std::vector<QVector3D> qPVec9;
    for(auto& index:up4IndexGrowVec)
    {
        qPVec9.push_back(voxelIndex2Pos(index));
    }
    QString path9 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_up4IndexGrowVec"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec9,path9.toStdString());


    std::vector<QVector3D> qPVec10;
    {
        qPVec10.push_back(voxelIndex2Pos(startVoxelIndex));
    }
    QString path10 = "D:\\zyl\\modelData\\supportModelData\\outputData\\qP"+QString::number(startVoxelIndex)+"_startVoxelIndex"+QString::number(startVoxelIndex) +".obj" ;
    MeshCommonArg::writePoints( qPVec10,path10.toStdString());





}
//这个最低点的周边体素寻找，需要详细考虑，找到最合理的方式？？？？
int GridVoxelPart::adjustVoxelIndex(int startVoxelIndex,bool isOnLeft,bool isOnBehind)
{
    if(voxelsXy[startVoxelIndex]==0)
    {
        int upIndex = zUpVoxelForce(startVoxelIndex);
        if(voxelsXy[upIndex]>0)
            return upIndex;
        if(isOnLeft)
        {
            int leftIndex = xLeftVoxelForce(startVoxelIndex);
            int leftUpIndex = -1;
            if(leftIndex>=0)
            {
                if(voxelsXy[leftIndex]>0)
                    return leftIndex;
                else
                {
                    leftUpIndex = zUpVoxelForce(leftIndex);
                    if(voxelsXy[leftUpIndex]>0)
                        return leftUpIndex;
                }
            }
        }
        else
        {
            int rightIndex = xRightVoxelForce(startVoxelIndex);
            int rightUpIndex = -1;
            if(rightIndex>=0)
            {
                if(voxelsXy[rightIndex]>0)
                    return rightIndex;
                else
                {
                    rightUpIndex = zUpVoxelForce(rightIndex);
                    if(voxelsXy[rightUpIndex]>0)
                        return rightUpIndex;
                }

            }

        }
        if(isOnBehind)
        {
            int behindIndex = yBehindVoxelForce(startVoxelIndex);
            int behindUpIndex = -1;
            if(behindIndex>=0)
            {
                if(voxelsXy[behindIndex]>0)
                    return behindIndex;
                else
                {
                    behindUpIndex = zUpVoxelForce(behindIndex);
                    if(voxelsXy[behindUpIndex]>0)
                        return behindUpIndex;
                }
            }
        }
        else
        {
            int frontIndex = yFrontVoxelForce(startVoxelIndex);
            int frontUpIndex = -1;
            if(frontIndex>=0)
            {
                if(voxelsXy[frontIndex]>0)
                    return frontIndex;
                else
                {
                    frontUpIndex = zUpVoxelForce(frontIndex);
                    if(voxelsXy[frontUpIndex]>0)
                        return frontUpIndex;
                }

            }

        }
        return -1;

    }
    return startVoxelIndex ;
}

//upStep ，  向上增加 upStep 步骤
bool GridVoxelPart::calVolume(int startVoxelIndex,bool isOnLeft,bool isOnBehind,int upStep,std::vector<int>& volumeVec,int vertCntIndex)
{
    //std::vector<int> volumeVec;
    startVoxelIndex = adjustVoxelIndex(startVoxelIndex,isOnLeft,isOnBehind);
    if(startVoxelIndex < 0)
        return false;

    volumeVec.push_back(startVoxelIndex);
    std::vector<int> downVoxelVec;
    std::vector<int> upVoxelVec;
    std::vector<int> startVoxelGrowXyVec;
    xYGrow(startVoxelIndex,startVoxelGrowXyVec,vertCntIndex);//水平生长时存在两个相邻体素，但在模型角度看来是没有黏连的，只是靠得近，需要处理好这种逻辑。
    downVoxelVec.push_back(startVoxelIndex); //startVoxelIndex 可能是 z 方向体素为 0 的体素，如何兼容这种误差？？？
    for(int i=1;i<=upStep;i++)
    {
        bool isUpSucess = false;
        for(auto downOneVoxel:downVoxelVec) //最上方的一层，从中找到一个种子探测得到再上一层upVoxelVec
        {
            int upOneVoxelTemp = zUpVoxel(downOneVoxel);//种子向上方增长
            if(upOneVoxelTemp>=0)//upOneVoxelTemp 可能是边缘点，能否兼容这类情况？？？？
            {
                xYGrow(upOneVoxelTemp,upVoxelVec,vertCntIndex); //向上增长成功后再水平方向生长
                bool isLegal = true;
                if(i==1)
                {
                    isLegal = isLegalZGrow(upVoxelVec,startVoxelGrowXyVec); //最低点所在层，最低点体素旁边会有其他体素，这些体素可能与最低点体素在模型层面无拓扑关联，但体素却挨着，这会带来误差。
                }
                else
                {
                    isLegal = isLegalZGrow(upVoxelVec,downVoxelVec);
                }
                if(isLegal)
                {
                    std::copy(upVoxelVec.begin(),upVoxelVec.end(),back_inserter(volumeVec));
                    downVoxelVec = upVoxelVec;
                    upVoxelVec.clear();
                    isUpSucess = true;
                    break; //再去向上增长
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
