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
    //gridH = 0.025f; //0.05f  0.02f;
    gridH = 0.05f;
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
//只考虑两个轴向，只要有一个轴向可以判断出最低点的性质就可以，兼容两个轴向的判断。不需要z 轴体素化，因为切片层的支撑力判断发生在水平面，只需要x y 轴体素化即可
bool GridVoxelPart:: buildPartVoxels5 (std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int axisFlag,int vertIndex,QVector3D centerPoint,bool isPrint)
{
    //axisFlag = 2;
    if(axisFlag == 1)
    {
        buildPartVoxels_x(faceSamplingPointV, vertIndex,centerPoint, isPrint);
    }
    else if(axisFlag == 2)
    {
        buildPartVoxels_y(faceSamplingPointV, vertIndex,centerPoint, isPrint);
    }
    return true;
}
bool GridVoxelPart:: buildPartVoxels4 (std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,QVector3D avgDir,int vertIndex,QVector3D centerPoint,bool isPrint)
{
    QVector3D xDir(1,0,0);
    QVector3D yDir(0,1,0);
    QVector3D zDir(0,0,1);
    float dotx = std::abs(Math3DHelper::dotProduct(avgDir,xDir));
    float doty = std::abs(Math3DHelper::dotProduct(avgDir,yDir));
    float dotz = std::abs(Math3DHelper::dotProduct(avgDir,zDir));
    int dirFlag = 0;
    if(dotx >= std::max(doty,dotz)) //采用x轴射线方向
    {
        dirFlag = 1;
    }
    else if(doty >= std::max(dotx,dotz))//采用y轴射线方向
    {
        dirFlag = 2;
    }
    else //采用z轴射线方向
    {
        dirFlag = 3;
    }
    //dirFlag = 2;
    if(dirFlag == 1)
    {
        buildPartVoxels_x(faceSamplingPointV, vertIndex,centerPoint, isPrint);
    }
    else if(dirFlag == 2)
    {
        buildPartVoxels_y(faceSamplingPointV, vertIndex,centerPoint, isPrint);
    }
    else
    {
        buildPartVoxels_z(faceSamplingPointV, vertIndex);
    }
    return true;
}
//抽壳情形，体素化采取的射线方向 都需要考虑进去。默认抽壳情况下，外侧存在最低点，做体素化时因为抽壳的厚度足以提供支撑力，所以当做没有抽壳的效果处理，虽然最低点生长不到抽壳的内侧，但完全可以当做实心处理。
//如果是抽壳的内侧存在的最低点，也不会影响体素的进出状态，效果上相当于射线先射中出的面片，出这个体素前的所有体素都会认为是 进状态。
bool GridVoxelPart::buildPartVoxels_x(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex,QVector3D centerPoint,bool isPrint)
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
    for(auto& ele:faceSamplingPointV)
    {
        QVector3D testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(ele.first, testP1) < 0.0001)
        {
            testP1 = testP1;
        }

        int index = pos2VoxelIndex(ele.first);
        if (index == 312778 || index == 442746)
            index = index;
        if(index <0 )
            continue;
        //这种优化后的体素方法，对于同一个体素中有进有出的复杂情况覆盖并不完美，同一个体素可以有多个出，多个进，多个出点或者多个进点可以不在同一个曲面上，但遍历时可能多个出点被优先遍历，却误判为同一个曲面上的情景。
        if(ele.second[0] > 0) //面片法向朝x轴正向，出
        {
            m_voxelsInfo[index].rightqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新  以前有进有出，需要更新进出状态
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0) //以前是无出无进
            {
                m_voxelsInfo[index].xOutCnt++;
                m_voxelsInfo[index].voxelq = ele.first;


            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)//以前是 有进无出，现在改为 有进有出，需要却别进出的顺序
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //把原先的左点交换到右点，左点用来存放新的实际的左点
                    m_voxelsInfo[index].xInCntRight = m_voxelsInfo[index].xInCnt;
                    m_voxelsInfo[index].xOutCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0)
            {
                //继续维持过去的出状态即可，新的出点不需要更新老的出点
            }

        }
        else if(ele.second[0] < 0) //面片法向朝x轴负向，进
        {
            m_voxelsInfo[index].voxelqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight= 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0)
            {
                m_voxelsInfo[index].xInCnt++;
                m_voxelsInfo[index].voxelq = ele.first;
            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)
            {
                //继续维持过去的进状态即可，新的进点不需要更新老的出点
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0) //以前是出状态，现在改为有出有进
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight = 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //修改为左点进，右点出
                    m_voxelsInfo[index].xOutCntRight = m_voxelsInfo[index].xOutCnt;
                    m_voxelsInfo[index]. xInCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
        }
        else if(m_voxelsInfo[index].yInCnt == 0) // ele.second[0] == 0 与x轴平行的面片，无法被射中
        {//同一个体素内同时有平行 x轴和非平行x轴的情况，那么按照非平行x轴情况计算，所以此处只是改变yInCnt的值，仅用于标识体素内存在或局部存在平行x 轴的面片区域
            //
            m_voxelsInfo[index].yInCnt++;//用这个字段标识平行 x 轴方向的体表情景。
        }
    }
    //利用射线法修正一个体素内存在穿进穿出的情况
    int unSimpleVoxel = 0;
    int singleIntersectVoxel = 0;
    Traits::Point dirX(1,0,0);
    float enableLen = gridH;
    for(int indexTemp=0;indexTemp<m_voxelsInfo.size();indexTemp++)
    {
        VoxelRayInfo& infoTemp = m_voxelsInfo[indexTemp];
        if(!infoTemp.isSimpleVoxel)
        {
            if(false) //射线方法的补救，但实际调试发现devideGridNum = 300仍旧存在遗漏，这种补救方法不合理。
            {
                unSimpleVoxel++;
                QVector3D voxelTempenter = voxelIndex2Pos(indexTemp);
                voxelTempenter[0] -= 0.5f*gridH;
                Traits::Point rayOriginal = {infoTemp.voxelq[0],infoTemp.voxelq[1],infoTemp.voxelq[2]};
                rayOriginal[0] = voxelTempenter[0];
                std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                if(faceAreaInserct.size()>1) //第一次射中的是面片背面，那么起点所在的体素直接设置为 进入 标识
                {
                    bool isFront = std::get<0>( faceAreaInserct[0]);
                    if(!isFront) //voxelq位置对应的体素左侧 射出去，先射中背面 出-》进
                    {
                        infoTemp.xOutCnt = 1;  //点暂时不去纠正
                        infoTemp.xInCnt = 0;
                        infoTemp.xInCntRight = 1;
                        infoTemp.xOutCntRight = 0;
                    }
                    else //voxelq位置对应的体素左侧 射出去，先射中正面，那么就是 进-》出
                    {
                        infoTemp.xOutCnt = 0;  //点暂时不去纠正
                        infoTemp.xInCnt = 1;
                        infoTemp.xInCntRight = 0;
                        infoTemp.xOutCntRight = 1;
                    }
                }
                else
                {
                    Traits::Point rayOriginal = {infoTemp.rightq[0],infoTemp.rightq[1],infoTemp.rightq[2]};
                    rayOriginal[0] = voxelTempenter[0];
                    std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                    collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                    if(faceAreaInserct.size()>1)
                    {
                        bool isFront = std::get<0>( faceAreaInserct[0]);
                        if(!isFront) //rightq位置对应的体素左侧 射出去，先射中背面 出-》进
                        {
                            infoTemp.xOutCnt = 1;  //点暂时不去纠正
                            infoTemp.xInCnt = 0;
                            infoTemp.xInCntRight = 1;
                            infoTemp.xOutCntRight = 0;
                        }
                        else //rightq位置对应的体素左侧 射出去，先射中正面，那么就是 进-》出
                        {
                            infoTemp.xOutCnt = 0;  //点暂时不去纠正
                            infoTemp.xInCnt = 1;
                            infoTemp.xInCntRight = 0;
                            infoTemp.xOutCntRight = 1;
                        }
                    }
                    else
                    {
                        int devideGridNum = 300;
                        QVector3D voxelTempenter = voxelIndex2Pos(indexTemp);
                        voxelTempenter[0] -= 0.5f*gridH;
                        voxelTempenter[1] -= 0.5f*gridH;
                        voxelTempenter[2] -= 0.5f*gridH;
                        bool isIntersectSome = false;
                        for(int m = 1;m<devideGridNum;m++ )
                        {
                            for(int n=1;n<devideGridNum;n++)
                            {
                                Traits::Point rayOriginal={voxelTempenter[0],voxelTempenter[1],voxelTempenter[2]};
                                rayOriginal[1] += gridH * ( (float)m/devideGridNum);
                                rayOriginal[2] += gridH * ((float)n/devideGridNum);
                                std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                                collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                                if(faceAreaInserct.size()>1)
                                {
                                    bool isFront = std::get<0>( faceAreaInserct[0]);
                                    if(!isFront) //rightq位置对应的体素左侧 射出去，先射中背面 出-》进
                                    {
                                        infoTemp.xOutCnt = 1;  //点暂时不去纠正
                                        infoTemp.xInCnt = 0;
                                        infoTemp.xInCntRight = 1;
                                        infoTemp.xOutCntRight = 0;
                                    }
                                    else //rightq位置对应的体素左侧 射出去，先射中正面，那么就是 进-》出
                                    {
                                        infoTemp.xOutCnt = 0;  //点暂时不去纠正
                                        infoTemp.xInCnt = 1;
                                        infoTemp.xInCntRight = 0;
                                        infoTemp.xOutCntRight = 1;
                                    }
                                    isIntersectSome = true;
                                    break;
                                }
                            }
                            if(isIntersectSome)
                            {
                                break;
                            }
                        }
                        if(!isIntersectSome)
                        {
                            singleIntersectVoxel++;
                        }

                    }
                }
            }
            {
                QVector3D outAvg(0,0,0);
                for(auto& q:infoTemp.rightqVec)
                {
                    outAvg += q;
                }
                outAvg /= infoTemp.rightqVec.size();
                QVector3D inAvg(0,0,0);
                for(auto& q:infoTemp.voxelqVec)
                {
                    inAvg += q;
                }
                inAvg /= infoTemp.voxelqVec.size();
                if(inAvg[0] <= outAvg[0]) //先进后出
                {
                    infoTemp.xOutCnt = 0;  //点暂时不去纠正
                    infoTemp.xInCnt = 1;
                    infoTemp.xInCntRight = 0;
                    infoTemp.xOutCntRight = 1;
                }
                else // 先出后进
                {
                    infoTemp.xOutCnt = 1;  //点暂时不去纠正
                    infoTemp.xInCnt = 0;
                    infoTemp.xInCntRight = 1;
                    infoTemp.xOutCntRight = 0;
                }
            }

        }

    }
    //std::cout <<"unSimpleVoxel == "<<unSimpleVoxel<<std::endl;
    //std::cout << "singleIntersectVoxel == " << singleIntersectVoxel << std::endl;

    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountYz  = 0;
            int startXIndex =  0;
            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                if (index == 272280)
                    index = index;
                unsigned char &voxelYz = voxelsYz[index];
                VoxelRayInfo& info = m_voxelsInfo[index];
                if(info.isSimpleVoxel && info.xInCnt>0 && info.xOutCnt==0) //单纯进
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                    startXIndex = xi;
                }
                else if(info.isSimpleVoxel && info.xOutCnt >0 && info.xInCnt==0)//单纯出
                {
                    if(startXIndex >=0 )
                    {
                        if(startXIndex==0)//存在某个体素实际为先进后出，但由于插值点仍旧不能完全覆盖模型很小的区域，且这个区域刚好落在体素内部，导致可能存在该体素判断时只有出，没有进，随后做补充体素计算时会把index=0 到当前位置全部标记为 1， 为解决这个bug，采用射线法，取体素
                        //内已经存在点对应的体素最左侧的投影点引射线，如果先射中的是面片的正面，这样因为原先体素的状态是出，说明需要纠正体素状态。

                        {
                            QVector3D voxelTempenter = voxelIndex2Pos(index);
                            voxelTempenter[0] -= 0.5f*gridH;
                            Traits::Point rayOriginal = {info.voxelq[0],info.voxelq[1],info.voxelq[2]};
                            rayOriginal[0] = voxelTempenter[0];
                            std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                            collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                            if(faceAreaInserct.size()>1 )
                            {
                                bool isFront = std::get<0>( faceAreaInserct[0]);
                                if(isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                { //先进后出
                                    unsigned char &voxelYzTemp = voxelsYz[index];
                                    voxelYzTemp = 1;
                                    startXIndex = -1;
                                }
                                else // 先出后进
                                {
                                    for(int i=startXIndex;i<=xi;i++)
                                    {
                                        int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                        unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                        voxelYzTemp = 1;
                                    }
                                    startXIndex = xi;
                                }

                            }
                            else
                            {
                                for(int i=startXIndex;i<=xi;i++) //单纯出
                                {
                                    int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startXIndex = -1;
                            }
                        }
                        else
                        {
                            for(int i=startXIndex;i<=xi;i++) //单纯出
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                            startXIndex = -1;
                        }

                    }

                }
                else if(!info.isSimpleVoxel) //一个体素内，有进有出
                {
                    if(info.xInCnt>0 && info.xOutCntRight>0) //先进后出
                    {
                        startXIndex = -1;
                    }
                    else if(info.xOutCnt>0 && info.xInCntRight>0) //先出后进
                    {
                        if(startXIndex >=0)
                        {
                            if (startXIndex == 0)
                            {
                                QVector3D voxelTempenter = voxelIndex2Pos(index);
                                voxelTempenter[0] -= 0.5f * gridH;
                                Traits::Point rayOriginal = { info.voxelq[0],info.voxelq[1],info.voxelq[2] };
                                rayOriginal[0] = voxelTempenter[0];
                                std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                collisionCheckHelpler->checkRayCollision(rayOriginal, dirX, enableLen, faceAreaInserct);
                                if (faceAreaInserct.size() > 1)
                                {
                                    bool isFront = std::get<0>(faceAreaInserct[0]);
                                    if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                    { //index 体素 先进后出
                                        unsigned char& voxelYzTemp = voxelsYz[index];
                                        voxelYzTemp = 1;
                                        startXIndex = -1;
                                    }
                                    else
                                    { //先出后进
                                        for (int i = startXIndex; i <= xi; i++)
                                        {
                                            int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startXIndex = xi;
                                    }

                                }
                                else // 用rightq 点再试试
                                {
                                    QVector3D voxelTempenter = voxelIndex2Pos(index);
                                    voxelTempenter[0] -= 0.5f * gridH;
                                    Traits::Point rayOriginal = { info.rightq[0],info.rightq[1],info.rightq[2] };
                                    rayOriginal[0] = voxelTempenter[0];
                                    std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                    collisionCheckHelpler->checkRayCollision(rayOriginal, dirX, enableLen, faceAreaInserct);
                                    if (faceAreaInserct.size() > 1)
                                    {
                                        bool isFront = std::get<0>(faceAreaInserct[0]);
                                        if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                        { //index 体素 先进后出
                                            unsigned char& voxelYzTemp = voxelsYz[index];
                                            voxelYzTemp = 1;
                                            startXIndex = -1;
                                        }
                                        else
                                        { //先出后进
                                            for (int i = startXIndex; i <= xi; i++)
                                            {
                                                int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                                unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                                voxelYzTemp = 1;
                                            }
                                            startXIndex = xi;
                                        }

                                    }
                                    else //就按照正常的补点逻辑
                                    {
                                        for (int i = startXIndex; i <= xi; i++)
                                        {
                                            int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startXIndex = -1;
                                    }
                                }

                            }
                            else
                            {
                                for (int i = startXIndex; i <= xi; i++)
                                {
                                    int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                    unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startXIndex = -1;
                            }

                        }
                    }
                    else if(info.xInCnt>0 && info.xInCntRight>0) //维持进，这种情况是因为发生了 进--》出--》进
                    { //代码没有执行到此处
                        startXIndex = xi;
                    }
                    else if(info.xOutCnt>0 && info.xOutCntRight>0) //维持出，这种情况是因为发生了 出--》进--》出
                    {//代码没有执行到此处
                        if(startXIndex >=0)
                        {
                            for(int i=startXIndex;i<=xi;i++)
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                //voxelYzTemp = 1;
                            }
                        }
                        startXIndex = -1;
                    }
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;///////
                }
                else if( info.xInCnt==0 && info.xOutCnt ==0 && info.yInCnt>0 ) //与x 轴向平行的面片上的点进行体素化
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                     voxelYzTemp = 1;
                }

            }
            if(startXIndex>0) //只有进，没有出，那么补充体素
            {
                for(int i=startXIndex;i<xSize;i++)
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + i;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                }
                startXIndex = -1;
            }
        }
    }
    m_voxels = voxelsYz;
    voxelsXz = voxelsYz;
    voxelsXy = voxelsYz;


    //#ifdef TEST_LOWESTOINT_VOLUEM_FILTER
    if(isPrint)
    {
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
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_X_"+QString::number(vertIndex)+"_"+QString::number(centerPoint[0])+"_"+QString::number(centerPoint[1])+"_"+QString::number(centerPoint[2])+".obj";
        MeshCommonArg::writePoints( pointVec,path.toStdString());
        //MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

    }

    //#endif
    return true;
}
bool GridVoxelPart::buildPartVoxels_y(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex,QVector3D centerPoint,bool isPrint)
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
    for(auto& ele:faceSamplingPointV)
    {
        QVector3D testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(ele.first, testP1) < 0.0001)
        {
            testP1 = testP1;
        }

        int index = pos2VoxelIndex(ele.first);
        if (index == 312778 || index == 442746)
            index = index;
        if(index <0 )
            continue;
        //这种优化后的体素方法，对于同一个体素中有进有出的复杂情况覆盖并不完美，同一个体素可以有多个出，多个进，多个出点或者多个进点可以不在同一个曲面上，但遍历时可能多个出点被优先遍历，却误判为同一个曲面上的情景。
        if(ele.second[1] > 0) //面片法向朝x轴正向，出
        {
            m_voxelsInfo[index].rightqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新  以前有进有出，需要更新进出状态
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0) //以前是无出无进
            {
                m_voxelsInfo[index].xOutCnt++;
                m_voxelsInfo[index].voxelq = ele.first;


            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)//以前是 有进无出，现在改为 有进有出，需要却别进出的顺序
            {
                if(m_voxelsInfo[index].voxelq[1] <= ele.first[1]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //把原先的左点交换到右点，左点用来存放新的实际的左点
                    m_voxelsInfo[index].xInCntRight = m_voxelsInfo[index].xInCnt;
                    m_voxelsInfo[index].xOutCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0)
            {
                //继续维持过去的出状态即可，新的出点不需要更新老的出点
            }

        }
        else if(ele.second[1] < 0) //面片法向朝x轴负向，进
        {
            m_voxelsInfo[index].voxelqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight= 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0)
            {
                m_voxelsInfo[index].xInCnt++;
                m_voxelsInfo[index].voxelq = ele.first;
            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)
            {
                //继续维持过去的进状态即可，新的进点不需要更新老的出点
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0) //以前是出状态，现在改为有出有进
            {
                if(m_voxelsInfo[index].voxelq[1] <= ele.first[1]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight = 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //修改为左点进，右点出
                    m_voxelsInfo[index].xOutCntRight = m_voxelsInfo[index].xOutCnt;
                    m_voxelsInfo[index]. xInCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
        }
        else if(m_voxelsInfo[index].yInCnt == 0) // ele.second[0] == 0 与x轴平行的面片，无法被射中
        {//同一个体素内同时有平行 x轴和非平行x轴的情况，那么按照非平行x轴情况计算，所以此处只是改变yInCnt的值，仅用于标识体素内存在或局部存在平行x 轴的面片区域
            //
            m_voxelsInfo[index].yInCnt++;//用这个字段标识平行 x 轴方向的体表情景。
        }
    }
    //利用射线法修正一个体素内存在穿进穿出的情况
    int unSimpleVoxel = 0;
    int singleIntersectVoxel = 0;
    Traits::Point dirY(0,1,0);
    float enableLen = gridH;
    for(int indexTemp=0;indexTemp<m_voxelsInfo.size();indexTemp++)
    {
        VoxelRayInfo& infoTemp = m_voxelsInfo[indexTemp];
        if(!infoTemp.isSimpleVoxel)
        {

            {
                QVector3D outAvg(0,0,0);
                for(auto& q:infoTemp.rightqVec)
                {
                    outAvg += q;
                }
                outAvg /= infoTemp.rightqVec.size();
                QVector3D inAvg(0,0,0);
                for(auto& q:infoTemp.voxelqVec)
                {
                    inAvg += q;
                }
                inAvg /= infoTemp.voxelqVec.size();
                if(inAvg[1] <= outAvg[1]) //先进后出
                {
                    infoTemp.xOutCnt = 0;  //点暂时不去纠正
                    infoTemp.xInCnt = 1;
                    infoTemp.xInCntRight = 0;
                    infoTemp.xOutCntRight = 1;
                }
                else // 先出后进
                {
                    infoTemp.xOutCnt = 1;  //点暂时不去纠正
                    infoTemp.xInCnt = 0;
                    infoTemp.xInCntRight = 1;
                    infoTemp.xOutCntRight = 0;
                }
            }

        }

    }
    //std::cout <<"unSimpleVoxel == "<<unSimpleVoxel<<std::endl;
    //std::cout << "singleIntersectVoxel == " << singleIntersectVoxel << std::endl;

    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto xi = 0; xi < xSize; xi++){
            int openCountYz  = 0;
            int startIndex =  0;
            for(auto yi = 0; yi < ySize; yi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                if (index == 272280)
                    index = index;
                unsigned char &voxelYz = voxelsYz[index];
                VoxelRayInfo& info = m_voxelsInfo[index];
                if(info.isSimpleVoxel && info.xInCnt>0 && info.xOutCnt==0) //单纯进
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                    startIndex = yi;
                }
                else if(info.isSimpleVoxel && info.xOutCnt >0 && info.xInCnt==0)//单纯出
                {
                    if(startIndex >=0 )
                    {
                        if(startIndex==0)//存在某个体素实际为先进后出，但由于插值点仍旧不能完全覆盖模型很小的区域，且这个区域刚好落在体素内部，导致可能存在该体素判断时只有出，没有进，随后做补充体素计算时会把index=0 到当前位置全部标记为 1， 为解决这个bug，采用射线法，取体素
                        //内已经存在点对应的体素最左侧的投影点引射线，如果先射中的是面片的正面，这样因为原先体素的状态是出，说明需要纠正体素状态。

                        {
                            QVector3D voxelTempenter = voxelIndex2Pos(index);
                            voxelTempenter[1] -= 0.5f*gridH;
                            Traits::Point rayOriginal = {info.voxelq[0],info.voxelq[1],info.voxelq[2]};
                            rayOriginal[1] = voxelTempenter[1];
                            std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                            collisionCheckHelpler->checkRayCollision(rayOriginal,dirY,enableLen,faceAreaInserct);
                            if(faceAreaInserct.size()>1 )
                            {
                                bool isFront = std::get<0>( faceAreaInserct[0]);
                                if(isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                { //先进后出
                                    unsigned char &voxelYzTemp = voxelsYz[index];
                                    voxelYzTemp = 1;
                                    startIndex = -1;
                                }
                                else // 先出后进
                                {
                                    for(int i=startIndex;i<=yi;i++)
                                    {
                                        int indexTemp = zi* xSize*ySize + i * xSize + xi;
                                        unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                        voxelYzTemp = 1;
                                    }
                                    startIndex = yi;
                                }

                            }
                            else
                            {
                                for(int i=startIndex;i<=yi;i++) //单纯出
                                {
                                    int indexTemp = zi* xSize*ySize + i * xSize + xi;
                                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startIndex = -1;
                            }
                        }
                        else
                        {
                            for(int i=startIndex;i<=yi;i++) //单纯出
                            {
                                int indexTemp = zi* xSize*ySize + i * xSize + xi;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                            startIndex = -1;
                        }

                    }

                }
                else if(!info.isSimpleVoxel) //一个体素内，有进有出
                {
                    if(info.xInCnt>0 && info.xOutCntRight>0) //先进后出
                    {
                        startIndex = -1;
                    }
                    else if(info.xOutCnt>0 && info.xInCntRight>0) //先出后进
                    {
                        if(startIndex >=0)
                        {
                            if (startIndex == 0)
                            {
                                QVector3D voxelTempenter = voxelIndex2Pos(index);
                                voxelTempenter[1] -= 0.5f * gridH;
                                Traits::Point rayOriginal = { info.voxelq[0],info.voxelq[1],info.voxelq[2] };
                                rayOriginal[1] = voxelTempenter[1];
                                std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                collisionCheckHelpler->checkRayCollision(rayOriginal, dirY, enableLen, faceAreaInserct);
                                if (faceAreaInserct.size() > 1)
                                {
                                    bool isFront = std::get<0>(faceAreaInserct[0]);
                                    if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                    { //index 体素 先进后出
                                        unsigned char& voxelYzTemp = voxelsYz[index];
                                        voxelYzTemp = 1;
                                        startIndex = -1;
                                    }
                                    else
                                    { //先出后进
                                        for (int i = startIndex; i <= yi; i++)
                                        {
                                            int indexTemp = zi * xSize * ySize + i * xSize + xi;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startIndex = yi;
                                    }

                                }
                                else // 用rightq 点再试试
                                {
                                    QVector3D voxelTempenter = voxelIndex2Pos(index);
                                    voxelTempenter[1] -= 0.5f * gridH;
                                    Traits::Point rayOriginal = { info.rightq[0],info.rightq[1],info.rightq[2] };
                                    rayOriginal[1] = voxelTempenter[1];
                                    std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                    collisionCheckHelpler->checkRayCollision(rayOriginal, dirY, enableLen, faceAreaInserct);
                                    if (faceAreaInserct.size() > 1)
                                    {
                                        bool isFront = std::get<0>(faceAreaInserct[0]);
                                        if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                        { //index 体素 先进后出
                                            unsigned char& voxelYzTemp = voxelsYz[index];
                                            voxelYzTemp = 1;
                                            startIndex = -1;
                                        }
                                        else
                                        { //先出后进
                                            for (int i = startIndex; i <= yi; i++)
                                            {
                                                int indexTemp = zi * xSize * ySize + i * xSize + xi;
                                                unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                                voxelYzTemp = 1;
                                            }
                                            startIndex = yi;
                                        }

                                    }
                                    else //就按照正常的补点逻辑
                                    {
                                        for (int i = startIndex; i <= yi; i++)
                                        {
                                            int indexTemp = zi * xSize * ySize + i * xSize + xi;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startIndex = -1;
                                    }
                                }

                            }
                            else
                            {
                                for (int i = startIndex; i <= yi; i++)
                                {
                                    int indexTemp = zi * xSize * ySize + i * xSize + xi;
                                    unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startIndex = -1;
                            }

                        }
                    }
                    else if(info.xInCnt>0 && info.xInCntRight>0) //维持进，这种情况是因为发生了 进--》出--》进
                    { //代码没有执行到此处
                        startIndex = yi;
                    }
                    else if(info.xOutCnt>0 && info.xOutCntRight>0) //维持出，这种情况是因为发生了 出--》进--》出
                    {//代码没有执行到此处
                        if(startIndex >=0)
                        {
                            for(int i=startIndex;i<=yi;i++)
                            {
                                int indexTemp = zi* xSize*ySize + i * xSize + xi;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                //voxelYzTemp = 1;
                            }
                        }
                        startIndex = -1;
                    }
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;///////
                }
                else if( info.xInCnt==0 && info.xOutCnt ==0 && info.yInCnt>0 ) //与x 轴向平行的面片上的点进行体素化
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                     voxelYzTemp = 1;
                }

            }
            if(startIndex>0) //只有进，没有出，那么补充体素
            {
                for(int i=startIndex;i<ySize;i++)
                {
                    int indexTemp = zi* xSize*ySize + i * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                }
                startIndex = -1;
            }
        }
    }
    m_voxels = voxelsYz;
    voxelsXz = voxelsYz;
    voxelsXy = voxelsYz;


    //#ifdef TEST_LOWESTOINT_VOLUEM_FILTER
    if(isPrint)
    {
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
        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_Y_"+QString::number(vertIndex)+"_"+QString::number(centerPoint[0])+"_"+QString::number(centerPoint[1])+"_"+QString::number(centerPoint[2])+".obj";
        MeshCommonArg::writePoints( pointVec,path.toStdString());
        //MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

    }

    //#endif
    return true;
}

bool GridVoxelPart::buildPartVoxels_z(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex)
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
    for(auto& ele:faceSamplingPointV)
    {
        QVector3D testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(ele.first, testP1) < 0.0001)
        {
            testP1 = testP1;
        }

        int index = pos2VoxelIndex(ele.first);
        if (index == 312778 || index == 442746)
            index = index;
        if(index <0 )
            continue;
        //这种优化后的体素方法，对于同一个体素中有进有出的复杂情况覆盖并不完美，同一个体素可以有多个出，多个进，多个出点或者多个进点可以不在同一个曲面上，但遍历时可能多个出点被优先遍历，却误判为同一个曲面上的情景。
        if(ele.second[2] > 0) //面片法向朝x轴正向，出
        {
            m_voxelsInfo[index].rightqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新  以前有进有出，需要更新进出状态
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0) //以前是无出无进
            {
                m_voxelsInfo[index].xOutCnt++;
                m_voxelsInfo[index].voxelq = ele.first;


            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)//以前是 有进无出，现在改为 有进有出，需要却别进出的顺序
            {
                if(m_voxelsInfo[index].voxelq[2] <= ele.first[2]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //把原先的左点交换到右点，左点用来存放新的实际的左点
                    m_voxelsInfo[index].xInCntRight = m_voxelsInfo[index].xInCnt;
                    m_voxelsInfo[index].xOutCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0)
            {
                //继续维持过去的出状态即可，新的出点不需要更新老的出点
            }

        }
        else if(ele.second[2] < 0) //面片法向朝x轴负向，进
        {
            m_voxelsInfo[index].voxelqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight= 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0)
            {
                m_voxelsInfo[index].xInCnt++;
                m_voxelsInfo[index].voxelq = ele.first;
            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)
            {
                //继续维持过去的进状态即可，新的进点不需要更新老的出点
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0) //以前是出状态，现在改为有出有进
            {
                if(m_voxelsInfo[index].voxelq[2] <= ele.first[2]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight = 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //修改为左点进，右点出
                    m_voxelsInfo[index].xOutCntRight = m_voxelsInfo[index].xOutCnt;
                    m_voxelsInfo[index]. xInCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
        }
        else if(m_voxelsInfo[index].yInCnt == 0) // ele.second[0] == 0 与x轴平行的面片，无法被射中
        {//同一个体素内同时有平行 x轴和非平行x轴的情况，那么按照非平行x轴情况计算，所以此处只是改变yInCnt的值，仅用于标识体素内存在或局部存在平行x 轴的面片区域
            //
            m_voxelsInfo[index].yInCnt++;//用这个字段标识平行 x 轴方向的体表情景。
        }
    }
    //利用射线法修正一个体素内存在穿进穿出的情况
    int unSimpleVoxel = 0;
    int singleIntersectVoxel = 0;
    Traits::Point dirZ(0,0,1);
    float enableLen = gridH;
    for(int indexTemp=0;indexTemp<m_voxelsInfo.size();indexTemp++)
    {
        VoxelRayInfo& infoTemp = m_voxelsInfo[indexTemp];
        if(!infoTemp.isSimpleVoxel)
        {

            {
                QVector3D outAvg(0,0,0);
                for(auto& q:infoTemp.rightqVec)
                {
                    outAvg += q;
                }
                outAvg /= infoTemp.rightqVec.size();
                QVector3D inAvg(0,0,0);
                for(auto& q:infoTemp.voxelqVec)
                {
                    inAvg += q;
                }
                inAvg /= infoTemp.voxelqVec.size();
                if(inAvg[2] <= outAvg[2]) //先进后出
                {
                    infoTemp.xOutCnt = 0;  //点暂时不去纠正
                    infoTemp.xInCnt = 1;
                    infoTemp.xInCntRight = 0;
                    infoTemp.xOutCntRight = 1;
                }
                else // 先出后进
                {
                    infoTemp.xOutCnt = 1;  //点暂时不去纠正
                    infoTemp.xInCnt = 0;
                    infoTemp.xInCntRight = 1;
                    infoTemp.xOutCntRight = 0;
                }
            }

        }

    }
    //std::cout <<"unSimpleVoxel == "<<unSimpleVoxel<<std::endl;
    //std::cout << "singleIntersectVoxel == " << singleIntersectVoxel << std::endl;

    for(auto xi = 0; xi < xSize; xi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountYz  = 0;
            int startIndex =  0;
            for(auto zi = 0; zi < zSize; zi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                if (index == 272280)
                    index = index;
                unsigned char &voxelYz = voxelsYz[index];
                VoxelRayInfo& info = m_voxelsInfo[index];
                if(info.isSimpleVoxel && info.xInCnt>0 && info.xOutCnt==0) //单纯进
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                    startIndex = zi;
                }
                else if(info.isSimpleVoxel && info.xOutCnt >0 && info.xInCnt==0)//单纯出
                {
                    if(startIndex >=0 )
                    {
                        if(startIndex==0)//存在某个体素实际为先进后出，但由于插值点仍旧不能完全覆盖模型很小的区域，且这个区域刚好落在体素内部，导致可能存在该体素判断时只有出，没有进，随后做补充体素计算时会把index=0 到当前位置全部标记为 1， 为解决这个bug，采用射线法，取体素
                        //内已经存在点对应的体素最左侧的投影点引射线，如果先射中的是面片的正面，这样因为原先体素的状态是出，说明需要纠正体素状态。

                        {
                            QVector3D voxelTempenter = voxelIndex2Pos(index);
                            voxelTempenter[2] -= 0.5f*gridH;
                            Traits::Point rayOriginal = {info.voxelq[0],info.voxelq[1],info.voxelq[2]};
                            rayOriginal[2] = voxelTempenter[2];
                            std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                            collisionCheckHelpler->checkRayCollision(rayOriginal,dirZ,enableLen,faceAreaInserct);
                            if(faceAreaInserct.size()>1 )
                            {
                                bool isFront = std::get<0>( faceAreaInserct[0]);
                                if(isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                { //先进后出
                                    unsigned char &voxelYzTemp = voxelsYz[index];
                                    voxelYzTemp = 1;
                                    startIndex = -1;
                                }
                                else // 先出后进
                                {
                                    for(int i=startIndex;i<=zi;i++)
                                    {
                                        int indexTemp = i* xSize*ySize + yi * xSize + xi;
                                        unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                        voxelYzTemp = 1;
                                    }
                                    startIndex = zi;
                                }

                            }
                            else
                            {
                                for(int i=startIndex;i<=zi;i++) //单纯出
                                {
                                    int indexTemp = i* xSize*ySize + yi * xSize + xi;
                                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startIndex = -1;
                            }
                        }
                        else
                        {
                            for(int i=startIndex;i<=zi;i++) //单纯出
                            {
                                int indexTemp = i* xSize*ySize + yi * xSize + xi;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                            startIndex = -1;
                        }

                    }

                }
                else if(!info.isSimpleVoxel) //一个体素内，有进有出
                {
                    if(info.xInCnt>0 && info.xOutCntRight>0) //先进后出
                    {
                        startIndex = -1;
                    }
                    else if(info.xOutCnt>0 && info.xInCntRight>0) //先出后进
                    {
                        if(startIndex >=0)
                        {
                            if (startIndex == 0)
                            {
                                QVector3D voxelTempenter = voxelIndex2Pos(index);
                                voxelTempenter[2] -= 0.5f * gridH;
                                Traits::Point rayOriginal = { info.voxelq[0],info.voxelq[1],info.voxelq[2] };
                                rayOriginal[2] = voxelTempenter[2];
                                std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                collisionCheckHelpler->checkRayCollision(rayOriginal, dirZ, enableLen, faceAreaInserct);
                                if (faceAreaInserct.size() > 1)
                                {
                                    bool isFront = std::get<0>(faceAreaInserct[0]);
                                    if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                    { //index 体素 先进后出
                                        unsigned char& voxelYzTemp = voxelsYz[index];
                                        voxelYzTemp = 1;
                                        startIndex = -1;
                                    }
                                    else
                                    { //先出后进
                                        for (int i = startIndex; i <= zi; i++)
                                        {
                                            int indexTemp = i * xSize * ySize + yi * xSize + xi;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startIndex = zi;
                                    }

                                }
                                else // 用rightq 点再试试
                                {
                                    QVector3D voxelTempenter = voxelIndex2Pos(index);
                                    voxelTempenter[2] -= 0.5f * gridH;
                                    Traits::Point rayOriginal = { info.rightq[0],info.rightq[1],info.rightq[2] };
                                    rayOriginal[2] = voxelTempenter[2];
                                    std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                    collisionCheckHelpler->checkRayCollision(rayOriginal, dirZ, enableLen, faceAreaInserct);
                                    if (faceAreaInserct.size() > 1)
                                    {
                                        bool isFront = std::get<0>(faceAreaInserct[0]);
                                        if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                        { //index 体素 先进后出
                                            unsigned char& voxelYzTemp = voxelsYz[index];
                                            voxelYzTemp = 1;
                                            startIndex = -1;
                                        }
                                        else
                                        { //先出后进
                                            for (int i = startIndex; i <= zi; i++)
                                            {
                                                int indexTemp = i * xSize * ySize + yi * xSize + xi;
                                                unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                                voxelYzTemp = 1;
                                            }
                                            startIndex = zi;
                                        }

                                    }
                                    else //就按照正常的补点逻辑
                                    {
                                        for (int i = startIndex; i <= zi; i++)
                                        {
                                            int indexTemp = i * xSize * ySize + yi * xSize + xi;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startIndex = -1;
                                    }
                                }

                            }
                            else
                            {
                                for (int i = startIndex; i <= zi; i++)
                                {
                                    int indexTemp = i * xSize * ySize + yi * xSize + xi;
                                    unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startIndex = -1;
                            }

                        }
                    }
                    else if(info.xInCnt>0 && info.xInCntRight>0) //维持进，这种情况是因为发生了 进--》出--》进
                    { //代码没有执行到此处
                        startIndex = zi;
                    }
                    else if(info.xOutCnt>0 && info.xOutCntRight>0) //维持出，这种情况是因为发生了 出--》进--》出
                    {//代码没有执行到此处
                        if(startIndex >=0)
                        {
                            for(int i=startIndex;i<=zi;i++)
                            {
                                int indexTemp = i* xSize*ySize + yi * xSize + xi;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                //voxelYzTemp = 1;
                            }
                        }
                        startIndex = -1;
                    }
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;///////
                }
                else if( info.xInCnt==0 && info.xOutCnt ==0 && info.yInCnt>0 ) //与x 轴向平行的面片上的点进行体素化
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                     voxelYzTemp = 1;
                }

            }
            if(startIndex>0) //只有进，没有出，那么补充体素
            {
                for(int i=startIndex;i<zSize;i++)
                {
                    int indexTemp = i* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                }
                startIndex = -1;
            }
        }
    }
    m_voxels = voxelsYz;
    voxelsXz = voxelsYz;
    voxelsXy = voxelsYz;


    #ifdef TEST_LOWESTOINT_VOLUEM_FILTER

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
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_"+QString::number(vertIndex)+".obj";
    MeshCommonArg::writePoints( pointVec,path.toStdString());
    //MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

    #endif
    return true;
}



bool GridVoxelPart::buildPartVoxels3(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex)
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
    for(auto& ele:faceSamplingPointV)
    {
        QVector3D testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(ele.first, testP1) < 0.0001)
        {
            testP1 = testP1;
        }

        int index = pos2VoxelIndex(ele.first);
        if (index == 312778 || index == 442746)
            index = index;
        if(index <0 )
            continue;
        //这种优化后的体素方法，对于同一个体素中有进有出的复杂情况覆盖并不完美，同一个体素可以有多个出，多个进，多个出点或者多个进点可以不在同一个曲面上，但遍历时可能多个出点被优先遍历，却误判为同一个曲面上的情景。
        if(ele.second[0] > 0) //面片法向朝x轴正向，出
        {
            m_voxelsInfo[index].rightqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新  以前有进有出，需要更新进出状态
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0) //以前是无出无进
            {
                m_voxelsInfo[index].xOutCnt++;
                m_voxelsInfo[index].voxelq = ele.first;


            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)//以前是 有进无出，现在改为 有进有出，需要却别进出的顺序
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //把原先的左点交换到右点，左点用来存放新的实际的左点
                    m_voxelsInfo[index].xInCntRight = m_voxelsInfo[index].xInCnt;
                    m_voxelsInfo[index].xOutCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0)
            {
                //继续维持过去的出状态即可，新的出点不需要更新老的出点
            }

        }
        else if(ele.second[0] < 0) //面片法向朝x轴负向，进
        {
            m_voxelsInfo[index].voxelqVec.push_back(ele.first);
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight= 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0)
            {
                m_voxelsInfo[index].xInCnt++;
                m_voxelsInfo[index].voxelq = ele.first;
            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)
            {
                //继续维持过去的进状态即可，新的进点不需要更新老的出点
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0) //以前是出状态，现在改为有出有进
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight = 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //修改为左点进，右点出
                    m_voxelsInfo[index].xOutCntRight = m_voxelsInfo[index].xOutCnt;
                    m_voxelsInfo[index]. xInCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
        }
        else if(m_voxelsInfo[index].yInCnt == 0) // ele.second[0] == 0 与x轴平行的面片，无法被射中
        {//同一个体素内同时有平行 x轴和非平行x轴的情况，那么按照非平行x轴情况计算，所以此处只是改变yInCnt的值，仅用于标识体素内存在或局部存在平行x 轴的面片区域
            //
            m_voxelsInfo[index].yInCnt++;//用这个字段标识平行 x 轴方向的体表情景。
        }
    }
    //利用射线法修正一个体素内存在穿进穿出的情况
    int unSimpleVoxel = 0;
    int singleIntersectVoxel = 0;
    Traits::Point dirX(1,0,0);
    float enableLen = gridH;
    for(int indexTemp=0;indexTemp<m_voxelsInfo.size();indexTemp++)
    {
        VoxelRayInfo& infoTemp = m_voxelsInfo[indexTemp];
        if(!infoTemp.isSimpleVoxel)
        {
            if(false) //射线方法的补救，但实际调试发现devideGridNum = 300仍旧存在遗漏，这种补救方法不合理。
            {
                unSimpleVoxel++;
                QVector3D voxelTempenter = voxelIndex2Pos(indexTemp);
                voxelTempenter[0] -= 0.5f*gridH;
                Traits::Point rayOriginal = {infoTemp.voxelq[0],infoTemp.voxelq[1],infoTemp.voxelq[2]};
                rayOriginal[0] = voxelTempenter[0];
                std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                if(faceAreaInserct.size()>1) //第一次射中的是面片背面，那么起点所在的体素直接设置为 进入 标识
                {
                    bool isFront = std::get<0>( faceAreaInserct[0]);
                    if(!isFront) //voxelq位置对应的体素左侧 射出去，先射中背面 出-》进
                    {
                        infoTemp.xOutCnt = 1;  //点暂时不去纠正
                        infoTemp.xInCnt = 0;
                        infoTemp.xInCntRight = 1;
                        infoTemp.xOutCntRight = 0;
                    }
                    else //voxelq位置对应的体素左侧 射出去，先射中正面，那么就是 进-》出
                    {
                        infoTemp.xOutCnt = 0;  //点暂时不去纠正
                        infoTemp.xInCnt = 1;
                        infoTemp.xInCntRight = 0;
                        infoTemp.xOutCntRight = 1;
                    }
                }
                else
                {
                    Traits::Point rayOriginal = {infoTemp.rightq[0],infoTemp.rightq[1],infoTemp.rightq[2]};
                    rayOriginal[0] = voxelTempenter[0];
                    std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                    collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                    if(faceAreaInserct.size()>1)
                    {
                        bool isFront = std::get<0>( faceAreaInserct[0]);
                        if(!isFront) //rightq位置对应的体素左侧 射出去，先射中背面 出-》进
                        {
                            infoTemp.xOutCnt = 1;  //点暂时不去纠正
                            infoTemp.xInCnt = 0;
                            infoTemp.xInCntRight = 1;
                            infoTemp.xOutCntRight = 0;
                        }
                        else //rightq位置对应的体素左侧 射出去，先射中正面，那么就是 进-》出
                        {
                            infoTemp.xOutCnt = 0;  //点暂时不去纠正
                            infoTemp.xInCnt = 1;
                            infoTemp.xInCntRight = 0;
                            infoTemp.xOutCntRight = 1;
                        }
                    }
                    else
                    {
                        int devideGridNum = 300;
                        QVector3D voxelTempenter = voxelIndex2Pos(indexTemp);
                        voxelTempenter[0] -= 0.5f*gridH;
                        voxelTempenter[1] -= 0.5f*gridH;
                        voxelTempenter[2] -= 0.5f*gridH;
                        bool isIntersectSome = false;
                        for(int m = 1;m<devideGridNum;m++ )
                        {
                            for(int n=1;n<devideGridNum;n++)
                            {
                                Traits::Point rayOriginal={voxelTempenter[0],voxelTempenter[1],voxelTempenter[2]};
                                rayOriginal[1] += gridH * ( (float)m/devideGridNum);
                                rayOriginal[2] += gridH * ((float)n/devideGridNum);
                                std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                                collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                                if(faceAreaInserct.size()>1)
                                {
                                    bool isFront = std::get<0>( faceAreaInserct[0]);
                                    if(!isFront) //rightq位置对应的体素左侧 射出去，先射中背面 出-》进
                                    {
                                        infoTemp.xOutCnt = 1;  //点暂时不去纠正
                                        infoTemp.xInCnt = 0;
                                        infoTemp.xInCntRight = 1;
                                        infoTemp.xOutCntRight = 0;
                                    }
                                    else //rightq位置对应的体素左侧 射出去，先射中正面，那么就是 进-》出
                                    {
                                        infoTemp.xOutCnt = 0;  //点暂时不去纠正
                                        infoTemp.xInCnt = 1;
                                        infoTemp.xInCntRight = 0;
                                        infoTemp.xOutCntRight = 1;
                                    }
                                    isIntersectSome = true;
                                    break;
                                }
                            }
                            if(isIntersectSome)
                            {
                                break;
                            }
                        }
                        if(!isIntersectSome)
                        {
                            singleIntersectVoxel++;
                        }

                    }
                }
            }
            {
                QVector3D outAvg(0,0,0);
                for(auto& q:infoTemp.rightqVec)
                {
                    outAvg += q;
                }
                outAvg /= infoTemp.rightqVec.size();
                QVector3D inAvg(0,0,0);
                for(auto& q:infoTemp.voxelqVec)
                {
                    inAvg += q;
                }
                inAvg /= infoTemp.voxelqVec.size();
                if(inAvg[0] <= outAvg[0]) //先进后出
                {
                    infoTemp.xOutCnt = 0;  //点暂时不去纠正
                    infoTemp.xInCnt = 1;
                    infoTemp.xInCntRight = 0;
                    infoTemp.xOutCntRight = 1;
                }
                else // 先出后进
                {
                    infoTemp.xOutCnt = 1;  //点暂时不去纠正
                    infoTemp.xInCnt = 0;
                    infoTemp.xInCntRight = 1;
                    infoTemp.xOutCntRight = 0;
                }
            }

        }

    }
    //std::cout <<"unSimpleVoxel == "<<unSimpleVoxel<<std::endl;
    //std::cout << "singleIntersectVoxel == " << singleIntersectVoxel << std::endl;

    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountYz  = 0;
            int startXIndex =  0;
            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                if (index == 272280)
                    index = index;
                unsigned char &voxelYz = voxelsYz[index];
                VoxelRayInfo& info = m_voxelsInfo[index];
                if(info.isSimpleVoxel && info.xInCnt>0 && info.xOutCnt==0) //单纯进
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                    startXIndex = xi;
                }
                else if(info.isSimpleVoxel && info.xOutCnt >0 && info.xInCnt==0)//单纯出
                {
                    if(startXIndex >=0 )
                    {
                        if(startXIndex==0)//存在某个体素实际为先进后出，但由于插值点仍旧不能完全覆盖模型很小的区域，且这个区域刚好落在体素内部，导致可能存在该体素判断时只有出，没有进，随后做补充体素计算时会把index=0 到当前位置全部标记为 1， 为解决这个bug，采用射线法，取体素
                        //内已经存在点对应的体素最左侧的投影点引射线，如果先射中的是面片的正面，这样因为原先体素的状态是出，说明需要纠正体素状态。

                        {
                            QVector3D voxelTempenter = voxelIndex2Pos(index);
                            voxelTempenter[0] -= 0.5f*gridH;
                            Traits::Point rayOriginal = {info.voxelq[0],info.voxelq[1],info.voxelq[2]};
                            rayOriginal[0] = voxelTempenter[0];
                            std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                            collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                            if(faceAreaInserct.size()>1 )
                            {
                                bool isFront = std::get<0>( faceAreaInserct[0]);
                                if(isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                { //先进后出
                                    unsigned char &voxelYzTemp = voxelsYz[index];
                                    voxelYzTemp = 1;
                                    startXIndex = -1;
                                }
                                else // 先出后进
                                {
                                    for(int i=startXIndex;i<=xi;i++)
                                    {
                                        int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                        unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                        voxelYzTemp = 1;
                                    }
                                    startXIndex = xi;
                                }

                            }
                            else
                            {
                                for(int i=startXIndex;i<=xi;i++) //单纯出
                                {
                                    int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startXIndex = -1;
                            }
                        }
                        else
                        {
                            for(int i=startXIndex;i<=xi;i++) //单纯出
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                            startXIndex = -1;
                        }

                    }

                }
                else if(!info.isSimpleVoxel) //一个体素内，有进有出
                {
                    if(info.xInCnt>0 && info.xOutCntRight>0) //先进后出
                    {
                        startXIndex = -1;
                    }
                    else if(info.xOutCnt>0 && info.xInCntRight>0) //先出后进
                    {
                        if(startXIndex >=0)
                        {
                            if (startXIndex == 0)
                            {
                                QVector3D voxelTempenter = voxelIndex2Pos(index);
                                voxelTempenter[0] -= 0.5f * gridH;
                                Traits::Point rayOriginal = { info.voxelq[0],info.voxelq[1],info.voxelq[2] };
                                rayOriginal[0] = voxelTempenter[0];
                                std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                collisionCheckHelpler->checkRayCollision(rayOriginal, dirX, enableLen, faceAreaInserct);
                                if (faceAreaInserct.size() > 1)
                                {
                                    bool isFront = std::get<0>(faceAreaInserct[0]);
                                    if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                    { //index 体素 先进后出
                                        unsigned char& voxelYzTemp = voxelsYz[index];
                                        voxelYzTemp = 1;
                                        startXIndex = -1;
                                    }
                                    else
                                    { //先出后进
                                        for (int i = startXIndex; i <= xi; i++)
                                        {
                                            int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startXIndex = xi;
                                    }

                                }
                                else // 用rightq 点再试试
                                {
                                    QVector3D voxelTempenter = voxelIndex2Pos(index);
                                    voxelTempenter[0] -= 0.5f * gridH;
                                    Traits::Point rayOriginal = { info.rightq[0],info.rightq[1],info.rightq[2] };
                                    rayOriginal[0] = voxelTempenter[0];
                                    std::vector<std::tuple<bool, int, QVector3D>> faceAreaInserct;
                                    collisionCheckHelpler->checkRayCollision(rayOriginal, dirX, enableLen, faceAreaInserct);
                                    if (faceAreaInserct.size() > 1)
                                    {
                                        bool isFront = std::get<0>(faceAreaInserct[0]);
                                        if (isFront) //纠正体素状态，但实际上没有去做纠正，但确实是按照左进右出的逻辑去设置相关体素的值。
                                        { //index 体素 先进后出
                                            unsigned char& voxelYzTemp = voxelsYz[index];
                                            voxelYzTemp = 1;
                                            startXIndex = -1;
                                        }
                                        else
                                        { //先出后进
                                            for (int i = startXIndex; i <= xi; i++)
                                            {
                                                int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                                unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                                voxelYzTemp = 1;
                                            }
                                            startXIndex = xi;
                                        }

                                    }
                                    else //就按照正常的补点逻辑
                                    {
                                        for (int i = startXIndex; i <= xi; i++)
                                        {
                                            int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                            unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                            voxelYzTemp = 1;
                                        }
                                        startXIndex = -1;
                                    }
                                }
                            
                            }
                            else
                            {
                                for (int i = startXIndex; i <= xi; i++)
                                {
                                    int indexTemp = zi * xSize * ySize + yi * xSize + i;
                                    unsigned char& voxelYzTemp = voxelsYz[indexTemp];
                                    voxelYzTemp = 1;
                                }
                                startXIndex = -1;
                            }
                            
                        }
                    }
                    else if(info.xInCnt>0 && info.xInCntRight>0) //维持进，这种情况是因为发生了 进--》出--》进
                    { //代码没有执行到此处
                        startXIndex = xi;
                    }
                    else if(info.xOutCnt>0 && info.xOutCntRight>0) //维持出，这种情况是因为发生了 出--》进--》出
                    {//代码没有执行到此处
                        if(startXIndex >=0)
                        {
                            for(int i=startXIndex;i<=xi;i++)
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                //voxelYzTemp = 1;
                            }
                        }
                        startXIndex = -1;
                    }
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;///////
                }
                else if( info.xInCnt==0 && info.xOutCnt ==0 && info.yInCnt>0 ) //与x 轴向平行的面片上的点进行体素化
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                   // voxelYzTemp = 1;
                }

            }
            if(startXIndex>0) //只有进，没有出，那么补充体素
            {
                for(int i=startXIndex;i<xSize;i++)
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + i;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    //voxelYzTemp = 1;
                }
                startXIndex = -1;
            }
        }
    }
    m_voxels = voxelsYz;
    voxelsXz = voxelsYz;
    voxelsXy = voxelsYz;


//#ifdef TEST_LOWESTOINT_VOLUEM_FILTER
    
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
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_"+QString::number(vertIndex)+".obj";
    MeshCommonArg::writePoints( pointVec,path.toStdString());
    //MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

//#endif
}


bool GridVoxelPart::buildPartVoxels2(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex)
{
    std::sort(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](std::pair<QVector3D,QVector3D>& ele1,std::pair<QVector3D,QVector3D>& ele2){
        return ele1.first[0] < ele2.first[0]; //x轴正向，从小到大排序，这样可以帮助判断同一个体素内有进有出时的先后顺序，是先进后出，还是先出后进，目前不考虑太复杂的情况，不考虑一个体素内 进-》出-》进，或者 出-》进-》出，否则太复杂。
    });
    long long voxelCount = xSize * ySize * zSize;
    m_voxels.reserve(voxelCount);
    m_voxels.resize(voxelCount,0);
    m_voxelsInfo.resize(voxelCount);
    voxelsXz = m_voxels;
    voxelsXy = m_voxels; //这三个容器中的体素按照相同的坐标对应关系存放
    voxelsYz = m_voxels;

    if(m_voxels.size() < voxelCount)
        return false;        //内存分配不足
    for(auto& ele:faceSamplingPointV)
    {
        QVector3D testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(ele.first, testP1) < 0.0001)
        {
            testP1 = testP1;
        }

        int index = pos2VoxelIndex(ele.first);
        if (index == 312778 || index == 442746)
            index = index;
        if(index <0 )
            continue;
        //这种优化后的体素方法，对于同一个体素中有进有出的复杂情况覆盖并不完美，同一个体素可以有多个出，多个进，多个出点或者多个进点可以不在同一个曲面上，但遍历时可能多个出点被优先遍历，却误判为同一个曲面上的情景。
        if(ele.second[0] > 0) //面片法向朝x轴正向，出
        {
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新  以前有进有出，需要更新进出状态
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0) //以前是无出无进
            {
                m_voxelsInfo[index].xOutCnt++;
                m_voxelsInfo[index].voxelq = ele.first;


            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)//以前是 有进无出，现在改为 有进有出，需要却别进出的顺序
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //把原先的左点交换到右点，左点用来存放新的实际的左点
                    m_voxelsInfo[index].xInCntRight = m_voxelsInfo[index].xInCnt;
                    m_voxelsInfo[index].xOutCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0)
            {
                //继续维持过去的出状态即可，新的出点不需要更新老的出点
            }

        }
        else if(ele.second[0] < 0) //面片法向朝x轴负向，进
        {
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新
            {
                /*
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight= 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }
                */

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0)
            {
                m_voxelsInfo[index].xInCnt++;
                m_voxelsInfo[index].voxelq = ele.first;
            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)
            {
                //继续维持过去的进状态即可，新的进点不需要更新老的出点
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0) //以前是出状态，现在改为有出有进
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight = 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //修改为左点进，右点出
                    m_voxelsInfo[index].xOutCntRight = m_voxelsInfo[index].xOutCnt;
                    m_voxelsInfo[index]. xInCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
        }
        else if(m_voxelsInfo[index].yInCnt == 0) // ele.second[0] == 0 与x轴平行的面片，无法被射中
        {//同一个体素内同时有平行 x轴和非平行x轴的情况，那么按照非平行x轴情况计算，所以此处只是改变yInCnt的值，仅用于标识体素内存在或局部存在平行x 轴的面片区域
            //
            m_voxelsInfo[index].yInCnt++;//用这个字段标识平行 x 轴方向的体表情景。
        }
    }
    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountYz  = 0;
            int startXIndex =  0;
            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                if (index == 272280)
                    index = index;
                unsigned char &voxelYz = voxelsYz[index];
                VoxelRayInfo& info = m_voxelsInfo[index];
                if(info.isSimpleVoxel && info.xInCnt>0 && info.xOutCnt==0) //单纯进
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                    startXIndex = xi;
                }
                else if(info.isSimpleVoxel && info.xOutCnt >0 && info.xInCnt==0)//单纯出
                {
                    if(startXIndex >=0)
                    {
                        for(int i=startXIndex;i<=xi;i++)
                        {
                            int indexTemp = zi* xSize*ySize + yi * xSize + i;
                            unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                            voxelYzTemp = 1;
                        }
                        startXIndex = -1;
                    }

                }
                else if(!info.isSimpleVoxel) //一个体素内，有进有出
                {
                    if(info.xInCnt>0 && info.xOutCntRight>0) //先进后出
                    {
                        startXIndex = -1;
                    }
                    else if(info.xOutCnt>0 && info.xInCntRight>0) //先出后进
                    {
                        if(startXIndex >=0)
                        {

                            for(int i=startXIndex;i<=xi;i++)
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                        }
                        startXIndex = xi;
                    }
                    else if(info.xInCnt>0 && info.xInCntRight>0) //维持进，这种情况是因为发生了 进--》出--》进
                    {
                        startXIndex = xi;
                    }
                    else if(info.xOutCnt>0 && info.xOutCntRight>0) //维持出，这种情况是因为发生了 出--》进--》出
                    {
                        if(startXIndex >=0)
                        {
                            for(int i=startXIndex;i<=xi;i++)
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                        }
                        startXIndex = -1;
                    }
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;///////
                }
                else if( info.xInCnt==0 && info.xOutCnt ==0 && info.yInCnt>0 ) //与x 轴向平行的面片上的点进行体素化
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                }

            }
            if(startXIndex>0 && false)
            {
                for(int i=startXIndex;i<xSize;i++)
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + i;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                }
                startXIndex = -1;
            }
        }
    }
    m_voxels = voxelsYz;
    voxelsXz = voxelsYz;
    voxelsXy = voxelsYz;


    /*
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
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_"+QString::number(vertIndex)+".obj";
    MeshCommonArg::writePoints( pointVec,path.toStdString());
    //MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");
    */
}


bool GridVoxelPart::buildPartVoxels(std::vector<std::pair<QVector3D,QVector3D>>& faceSamplingPointV,int vertIndex)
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
    for(auto& ele:faceSamplingPointV)
    {
        QVector3D testP1(-26.8185, -12.1328, 10.2297);
        if (Math3DHelper::distance(ele.first, testP1) < 0.0001)
        {
            testP1 = testP1;
        }

        int index = pos2VoxelIndex(ele.first);
        if (index == 312778 || index == 442746)
            index = index;
        if(index <0 )
            continue;
        //这种优化后的体素方法，对于同一个体素中有进有出的复杂情况覆盖并不完美，同一个体素可以有多个出，多个进，多个出点或者多个进点可以不在同一个曲面上，但遍历时可能多个出点被优先遍历，却误判为同一个曲面上的情景。
        if(ele.second[0] > 0) //面片法向朝x轴正向，出
        {
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新  以前有进有出，需要更新进出状态
            {
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0) //以前是无出无进
            {
                m_voxelsInfo[index].xOutCnt++;
                m_voxelsInfo[index].voxelq = ele.first;


            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)//以前是 有进无出，现在改为 有进有出，需要却别进出的顺序
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xOutCntRight = 1;
                    m_voxelsInfo[index].xInCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //把原先的左点交换到右点，左点用来存放新的实际的左点
                    m_voxelsInfo[index].xInCntRight = m_voxelsInfo[index].xInCnt;
                    m_voxelsInfo[index].xOutCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xOutCnt = 1;
                    m_voxelsInfo[index].xInCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0)
            {
                //继续维持过去的出状态即可，新的出点不需要更新老的出点
            }

        }
        else if(ele.second[0] < 0) //面片法向朝x轴负向，进
        {
            if(!m_voxelsInfo[index].isSimpleVoxel)//更新
            {
                //一个体素同时有进有出，那么取该体素的最左边和最右边的进出状态作为整个体素的进出状态
                if(ele.first[0] >= m_voxelsInfo[index].rightq[0])
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight= 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else if(ele.first[0] <= m_voxelsInfo[index].voxelq[0])
                {
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                else
                {
                    //夹在中间的点简化为不会修改体素的进出状态，进出状态由左右点表示
                }

            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt ==0)
            {
                m_voxelsInfo[index].xInCnt++;
                m_voxelsInfo[index].voxelq = ele.first;
            }
            else if(m_voxelsInfo[index].xInCnt >0  && m_voxelsInfo[index].xOutCnt ==0)
            {
                //继续维持过去的进状态即可，新的进点不需要更新老的出点
            }
            else if(m_voxelsInfo[index].xInCnt ==0 && m_voxelsInfo[index].xOutCnt >0) //以前是出状态，现在改为有出有进
            {
                if(m_voxelsInfo[index].voxelq[0] <= ele.first[0]) //
                {
                    m_voxelsInfo[index].rightq = ele.first;
                    m_voxelsInfo[index].xInCntRight = 1;
                    m_voxelsInfo[index].xOutCntRight = 0;
                }
                else
                {
                    m_voxelsInfo[index].rightq = m_voxelsInfo[index].voxelq; //修改为左点进，右点出
                    m_voxelsInfo[index].xOutCntRight = m_voxelsInfo[index].xOutCnt;
                    m_voxelsInfo[index]. xInCntRight = 0;
                    m_voxelsInfo[index].voxelq = ele.first;
                    m_voxelsInfo[index].xInCnt = 1;
                    m_voxelsInfo[index].xOutCnt = 0;
                }
                m_voxelsInfo[index].isSimpleVoxel = false;
            }
        }
        else if(m_voxelsInfo[index].yInCnt == 0) // ele.second[0] == 0 与x轴平行的面片，无法被射中
        {//同一个体素内同时有平行 x轴和非平行x轴的情况，那么按照非平行x轴情况计算，所以此处只是改变yInCnt的值，仅用于标识体素内存在或局部存在平行x 轴的面片区域
            //
            m_voxelsInfo[index].yInCnt++;//用这个字段标识平行 x 轴方向的体表情景。
        }
    }
    for(auto zi = 0; zi < zSize; zi++){
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            int openCountYz  = 0;
            int startXIndex =  0;
            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                if (index == 272280)
                    index = index;
                unsigned char &voxelYz = voxelsYz[index];
                VoxelRayInfo& info = m_voxelsInfo[index];
                if(info.isSimpleVoxel && info.xInCnt>0 && info.xOutCnt==0) //单纯进
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                    startXIndex = xi;
                }
                else if(info.isSimpleVoxel && info.xOutCnt >0 && info.xInCnt==0)//单纯出
                {
                    if(startXIndex >=0)
                    {
                        for(int i=startXIndex;i<=xi;i++)
                        {
                            int indexTemp = zi* xSize*ySize + yi * xSize + i;
                            unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                            voxelYzTemp = 1;
                        }
                        startXIndex = -1;
                    }

                }
                else if(!info.isSimpleVoxel) //一个体素内，有进有出
                {
                    if(info.xInCnt>0 && info.xOutCntRight>0) //先进后出
                    {
                        startXIndex = -1;
                    }
                    else if(info.xOutCnt>0 && info.xInCntRight>0) //先出后进
                    {
                        if(startXIndex >=0)
                        {
                            
                            for(int i=startXIndex;i<=xi;i++)
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                        }
                        startXIndex = xi;
                    }
                    else if(info.xInCnt>0 && info.xInCntRight>0) //维持进，这种情况是因为发生了 进--》出--》进
                    {
                        startXIndex = xi;
                    }
                    else if(info.xOutCnt>0 && info.xOutCntRight>0) //维持出，这种情况是因为发生了 出--》进--》出
                    {
                        if(startXIndex >=0)
                        {
                            for(int i=startXIndex;i<=xi;i++)
                            {
                                int indexTemp = zi* xSize*ySize + yi * xSize + i;
                                unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                                voxelYzTemp = 1;
                            }
                        }
                        startXIndex = -1;
                    }
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;///////
                }
                else if( info.xInCnt==0 && info.xOutCnt ==0 && info.yInCnt>0 ) //与x 轴向平行的面片上的点进行体素化
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + xi;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                }

            }
            if(startXIndex>0 && false)
            {
                for(int i=startXIndex;i<xSize;i++)
                {
                    int indexTemp = zi* xSize*ySize + yi * xSize + i;
                    unsigned char &voxelYzTemp = voxelsYz[indexTemp];
                    voxelYzTemp = 1;
                }
                startXIndex = -1;
            }
        }
    }
    m_voxels = voxelsYz;
    voxelsXz = voxelsYz;
    voxelsXy = voxelsYz;


/*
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
    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec_"+QString::number(vertIndex)+".obj";
    MeshCommonArg::writePoints( pointVec,path.toStdString());
    //MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");
*/
}

//局部体素构建，需要从三个方向发出射线才能精确体素，因为一个方向，这个方向是体素中心，而模型表面的某个点在中心上方，这样单纯一个方向的射线会导致该点所在体素为 0 的状态。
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
    Traits::Point dirZ(0,0,1);
    Traits::Point dirY(0,1,0);
    Traits::Point dirX(1,0,0);
    float enableLen = boundMaxP[2] - boundMinP[2] -0.5f * gridH;  //之前引起崩溃的模型是哪个，这样改回去会引起崩溃,没必要减去 -0.5f * gridH ，因为rayOriginal的Z方向并没有抬升 -0.5f * gridH
    int devideGridNum = 10; // 取偶数，解决模型的细小局部穿过体素的边边角角，导致原先只用体素中心发出射线时射不到这类边角引起体素化丢失细节的问题，这种细化体素为devideGridNum*devideGridNum个小格子，只要其中一个小格子中心发出的射线能射中模型表面则认为该体素数值为 1，最好借助第三方开源高性能的体素化库
    for(int xIndex=0;xIndex<xSize;xIndex++)
    {
        for(int yIndex=0;yIndex<ySize;yIndex++)
        {
            for(int m = 1;m<devideGridNum;m++ )
                for(int n=1;n<devideGridNum;n++)
                {
                    Traits::Point rayOriginal = boundMinP;
                    rayOriginal[0] += gridH * (xIndex + (float)m/devideGridNum);
                    rayOriginal[1] += gridH * (yIndex + (float)n/devideGridNum);
                    std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                    collisionCheckHelpler->checkRayCollision(rayOriginal,dirZ,enableLen,faceAreaInserct);
                    if(faceAreaInserct.size()>0) //第一次射中的是面片背面，那么起点所在的体素直接设置为 进入 标识
                    {
                        bool isFront = std::get<0>( faceAreaInserct[0]);
                        if(!isFront)
                        {
                            int curIndex = yIndex*xSize + xIndex;
                            m_voxelsInfo[curIndex].zInCnt++;
                        }
                    }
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
                        //维持默认的 voxelXy为0 的状态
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
                            else // m_voxelsInfo[index].zOutCnt < m_voxelsInfo[index].zInCnt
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
    enableLen = boundMaxP[1] - boundMinP[1]-0.5f * gridH;
    for(int xIndex=0;xIndex<xSize;xIndex++)
    {
        for(int zIndex=0;zIndex<zSize;zIndex++)
        {
            for(int m = 1;m<devideGridNum;m++ )
                for(int n=1;n<devideGridNum;n++)
                {
                    Traits::Point rayOriginal = boundMinP;
                    rayOriginal[0] += gridH * (xIndex +(float)m/devideGridNum);
                    rayOriginal[2] += gridH * (zIndex + (float)n/devideGridNum);
                    std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                    collisionCheckHelpler->checkRayCollision(rayOriginal,dirY,enableLen,faceAreaInserct);
                    if(faceAreaInserct.size()>0) //第一次射中的是面片背面，那么起点所在的体素直接设置为 进入 标识
                    {
                        bool isFront = std::get<0>( faceAreaInserct[0]);
                        if(!isFront)
                        {
                            int curIndex = zIndex*ySize*xSize  + xIndex;
                            m_voxelsInfo[curIndex].yInCnt++;
                        }
                    }
                    for(auto& ele:faceAreaInserct)
                    {
                        int index =pos2VoxelIndex(std::get<2>(ele));
                        bool isFront = std::get<0>(ele);
                        if(isFront)
                        {
                            m_voxelsInfo[index].yInCnt++;
                        }
                        else
                        {
                            m_voxelsInfo[index].yOutCnt++;
                        }
                    }
                }

        }
    }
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



            }//for xi
        }//for yi
    }//for zi



    enableLen = boundMaxP[0] - boundMinP[0]-0.5f * gridH;
    for(int yIndex=0;yIndex<ySize;yIndex++)
    {
        for(int zIndex=0;zIndex<zSize;zIndex++)
        {
            for(int m = 1;m<devideGridNum;m++ )
                for(int n=1;n<devideGridNum;n++)
                {
                    Traits::Point rayOriginal = boundMinP;
                    rayOriginal[1] += gridH * (yIndex +(float)m/devideGridNum);
                    rayOriginal[2] += gridH * (zIndex + (float)n/devideGridNum);
                    std::vector<std::tuple<bool,int,QVector3D>> faceAreaInserct;
                    collisionCheckHelpler->checkRayCollision(rayOriginal,dirX,enableLen,faceAreaInserct);
                    if(faceAreaInserct.size()>0) //第一次射中的是面片背面，那么起点所在的体素直接设置为 进入 标识
                    {
                        bool isFront = std::get<0>( faceAreaInserct[0]);
                        if(!isFront)
                        {
                            int curIndex = zIndex*ySize*xSize +yIndex*xSize;
                            m_voxelsInfo[curIndex].xInCnt++;
                        }
                    }
                    for(auto& ele:faceAreaInserct)
                    {
                        QVector3D inserctPq = std::get<2>(ele);
                        Traits::Point inserctP(inserctPq[0],inserctPq[1],inserctPq[2]);
                        float dis = Math3DHelper::distance(inserctP,rayOriginal);
                        int index =pos2VoxelIndex(std::get<2>(ele));
                        if(index >= m_voxelsInfo.size())
                        {
                            index =pos2VoxelIndex(std::get<2>(ele));
                        }
                        bool isFront = std::get<0>(ele);
                        if(isFront)
                        {
                            m_voxelsInfo[index].xInCnt++;
                        }
                        else
                        {
                            m_voxelsInfo[index].xOutCnt++;
                        }
                    }
                }

        }
    }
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



            }//for xi
        }//for yi
    }//for zi

*/


  //综合三个方向，目前没有做综合,考虑到步长很小，打印时极小的空隙会直接黏连，所以可以简化体素的状态为 0，或者1， 连个挨着的体素为1 的体素哪怕存在间隙也会因为间隙很小而黏连
    for(auto zi = 0; zi < zSize; zi++){ //综合三个方向做体素化得到的结果
        //if(mCancelFunc()) return false;
        // mProgressFunc(29.0f + 4.0f*zi/voxelSize[2]);
        for(auto yi = 0; yi < ySize; yi++){
            for(auto xi = 0; xi < xSize; xi++){
                int index = zi* xSize*ySize + yi * xSize + xi;
                unsigned char &voxelXz = voxelsXz[index];
                unsigned char &voxelXy = voxelsXy[index];
                unsigned char &voxelYz = voxelsYz[index];
                unsigned char &voxel = m_voxels[index];

                if( (voxelXz !=(unsigned char)0) || (voxelXy!=(unsigned char)0) || (voxel!=(unsigned char)0))
                {
                    voxel =  (unsigned char)1;
                }

            }
        }
    }


    //m_voxels = voxelsXy;
    voxelsXz = m_voxels;
    voxelsXy = m_voxels;
    voxelsYz = m_voxels;



/*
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
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\gridPointVec.obj");

    std::vector<QVector3D> pointVoxelsXzVec;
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

    std::vector<QVector3D> pointVoxelsXyVec;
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
*/

    return true;
}

int GridVoxelPart::pos2VoxelIndex(QVector3D pos)
{
    int zi = std::floor(( pos[2] - boundMinP[2])/gridH ); //此处注意索引问题
    int yi = std::floor(( pos[1] - boundMinP[1])/gridH ) ;
    int xi = std::floor(( pos[0] - boundMinP[0])/gridH ) ;
    if(zi >=zSize || zi <0)
        return -1;
    if(yi >=ySize || yi <0)
        return -1;
    if(xi >=xSize || xi <0)
        return -1;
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
        if(leftIndex >= voxelsYz.size())
            return -1;
        if(voxelsYz[leftIndex]>0)
            return leftIndex;
    }
    return -1;
}
//endIndex 一定为>0的输入前提
bool GridVoxelPart::isCanLeft(int startIndex,int endIndex)
{
    //m_voxelsInfo[endIndex].
    return true;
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
        if(leftIndex >= voxelsYz.size())
            return -1;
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
        if(rightIndex >= voxelsYz.size())
            return -1;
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
        if(rightIndex >= voxelsYz.size())
            return -1;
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
        if(behindIndex >= voxelsXz.size())
            return -1;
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
        if(behindIndex >= voxelsXz.size())
            return -1;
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
        if(frontIndex >= voxelsXz.size())
            return -1;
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
        if(frontIndex >= voxelsXz.size())
            return -1;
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
        if(downIndex >= voxelsXy.size())
            return -1;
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
        if(upIndex >= voxelsXy.size())
            return -1;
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
        if(upIndex >= voxelsXy.size())
            return -1;
        return upIndex;
    }
    return -1;
}

int GridVoxelPart::yAdd1XAdd1VoxelForce(int index)
{
    if(index < 0 || index >= m_voxels.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi>0)
    {
        yi +=1;
        xi +=1;
        int indexRes = zi* xSize*ySize + yi * xSize + xi;
        if(indexRes >= m_voxels.size())
            return -1;
        if(m_voxels[indexRes]>0)
        {
            return indexRes;
        }
    }
    return -1;
}

int GridVoxelPart::yAdd1XDecr1VoxelForce(int index)
{
    if(index < 0 || index >= m_voxels.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi>0)
    {
        yi +=1;
        xi -=1;
        int indexRes = zi* xSize*ySize + yi * xSize + xi;
        if(indexRes >= m_voxels.size())
            return -1;
        if(m_voxels[indexRes]>0)
        {
            return indexRes;
        }
    }
    return -1;
}
int GridVoxelPart::yDecr1XAdd1VoxelForce(int index)
{
    if(index < 0 || index >= m_voxels.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi>0)
    {
        yi -=1;
        xi +=1;
        int indexRes = zi* xSize*ySize + yi * xSize + xi;
        if(indexRes >= m_voxels.size())
            return -1;
        if(m_voxels[indexRes]>0)
        {
            return indexRes;
        }
    }
    return -1;
}
int GridVoxelPart::yDecr1XDecr1VoxelForce(int index)
{
    if(index < 0 || index >= m_voxels.size())
        return -1;
    int zi = index/(xSize*ySize); //此处注意索引问题
    int yi = (index-(xSize*ySize)*zi)/(xSize);
    int xi = index-(xSize*ySize)*zi - yi*xSize ;
    if(yi>0)
    {
        yi -=1;
        xi -=1;
        int indexRes = zi* xSize*ySize + yi * xSize + xi;
        if(indexRes >= m_voxels.size())
            return -1;
        if(m_voxels[indexRes]>0)
        {
            return indexRes;
        }

    }
    return -1;
}

bool GridVoxelPart::xYGrowNew(int index,std::vector<int>& voxelVecOut,int vertCntIndex)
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
        int yAdd1XAdd1Index = yAdd1XAdd1VoxelForce(seedIndex);
        int yAdd1XDecr1Index = yAdd1XDecr1VoxelForce(seedIndex);
        int yDecr1XAdd1Index = yDecr1XAdd1VoxelForce(seedIndex);
        int yDecr1XDecr1Index = yDecr1XDecr1VoxelForce(seedIndex);
        /*
        unsigned char valueLeft;
        unsigned char valueRight;
        unsigned char valueFront;
        unsigned char valueBehind;
        unsigned char valueSeedIndexYZ;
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
        */
        if(leftIndex >=0 && voxelsYz[leftIndex]>=(unsigned char)1 && visitSet.find(leftIndex)==visitSet.end())
        {
            seedSet.insert(leftIndex);
            visitSet.insert(leftIndex);
            voxelVecOut.push_back(leftIndex);
        }
        if(rightIndex >=0 && voxelsYz[rightIndex]>=(unsigned char)1 && visitSet.find(rightIndex)==visitSet.end())
        {
            seedSet.insert(rightIndex);
            visitSet.insert(rightIndex);
            voxelVecOut.push_back(rightIndex); //纳入体积引起稍微的压强误差是没有关系的，不要影响种子就行
        }
        if(yfrontIndex >=0 && voxelsXz[yfrontIndex]>=(unsigned char)1 && visitSet.find(yfrontIndex)==visitSet.end())
        {
            seedSet.insert(yfrontIndex);
            visitSet.insert(yfrontIndex);
            voxelVecOut.push_back(yfrontIndex); //纳入体积引起稍微的压强误差是没有关系的，不要影响种子就行
        }
        if(yBehindIndex >=0 && voxelsXz[yBehindIndex]>=(unsigned char)1 && visitSet.find(yBehindIndex)==visitSet.end())
        {
            seedSet.insert(yBehindIndex);
            visitSet.insert(yBehindIndex);
            voxelVecOut.push_back(yBehindIndex);
        }
        if(yAdd1XAdd1Index >=0 && voxelsXz[yAdd1XAdd1Index]>=(unsigned char)1 && visitSet.find(yAdd1XAdd1Index)==visitSet.end())
        {
            seedSet.insert(yAdd1XAdd1Index);
            visitSet.insert(yAdd1XAdd1Index);
            voxelVecOut.push_back(yAdd1XAdd1Index);
        }
        if(yAdd1XDecr1Index >=0 && voxelsXz[yAdd1XDecr1Index]>=(unsigned char)1 && visitSet.find(yAdd1XDecr1Index)==visitSet.end())
        {
            seedSet.insert(yAdd1XDecr1Index);
            visitSet.insert(yAdd1XDecr1Index);
            voxelVecOut.push_back(yAdd1XDecr1Index);
        }
        if(yDecr1XAdd1Index >=0 && voxelsXz[yDecr1XAdd1Index]>=(unsigned char)1 && visitSet.find(yDecr1XAdd1Index)==visitSet.end())
        {
            seedSet.insert(yDecr1XAdd1Index);
            visitSet.insert(yDecr1XAdd1Index);
            voxelVecOut.push_back(yDecr1XAdd1Index);
        }
        if(yDecr1XDecr1Index >=0 && voxelsXz[yDecr1XDecr1Index]>=(unsigned char)1 && visitSet.find(yDecr1XDecr1Index)==visitSet.end())
        {
            seedSet.insert(yDecr1XDecr1Index);
            visitSet.insert(yDecr1XDecr1Index);
            voxelVecOut.push_back(yDecr1XDecr1Index);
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
    //QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\xyGrow_"+QString::number(vertCntIndex)+"_"+QString::number(xYGrowCnt) +".obj";
    //MeshCommonArg::writePoints( pointVec,path.toStdString());

    return true;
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
    int noLegalNum = 0;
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
            noLegalNum++;
            //return false;
        }
    }
    float noLegalArea = noLegalNum*gridH*gridH;//20*0.05*0.05 = 0.05,  40
    if(noLegalArea >= 0.005) //0.1 , 0.01  参数调太低，弱化周围区域对当前下落区域的支撑力强度，有可能只是稍微顺带的黏连支撑力度不够但却因此过滤当前下落区域的支撑，再者也需要精准的体素化函数来确保周围提供支撑效果的体素能正常数值为1，否则计算这个周围区域的体素值比例的意义也就丧失。
        return false;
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

//upStep ，  向上增加 upStep 步骤  ， 参照calVolumeNew 函数，这个calVolume逻辑存在问题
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

//upStep ，  向上增加 upStep 步骤
bool GridVoxelPart::calVolumeNew(int startVoxelIndex,std::vector<int>& volumeVec,std::vector<std::vector<int>>& voxelVVOut,int vertCntIndex,int& resStatus)
{
    //std::vector<int> volumeVec;
    if(startVoxelIndex < 0)
        return false;
    int voxelIndex = voxelsXy[startVoxelIndex];
    int cnt0 = 0;
    int cnt1 = 0;
    int cnt2 = 0;
    for (int i = 0; i < voxelsXy.size(); i++)
    {
        if (voxelsXy[i] > 0)
            cnt0++;
    }
    for (int i = 0; i < voxelsXy.size(); i++)
    {
        if (voxelsXy[i] > 0)
            cnt1++;
    }
    for (int i = 0; i < voxelsXy.size(); i++)
    {
        if (voxelsXy[i] > 0)
            cnt2++;
    }

    int zi = startVoxelIndex/(xSize*ySize); //此处注意索引问题
    int yi = (startVoxelIndex-(xSize*ySize)*zi)/(xSize);
    int xi = startVoxelIndex-(xSize*ySize)*zi - yi*xSize ;
    volumeVec.push_back(startVoxelIndex);
    std::vector<int> downVoxelVec;
    std::vector<int> upVoxelVec;
    //std::vector<std::vector<int>> voxelVVOut;
    std::vector<int> startVoxelGrowXyVec;
    xYGrowNew(startVoxelIndex,startVoxelGrowXyVec,vertCntIndex);//水平生长时存在两个相邻体素，但在模型角度看来是没有黏连的，只是靠得近，需要处理好这种逻辑。
    downVoxelVec.push_back(startVoxelIndex); //startVoxelIndex 可能是 z 方向体素为 0 的体素，如何兼容这种误差？？？
    for (auto& gridTemp : startVoxelGrowXyVec)
    {
        downVoxelVec.push_back(gridTemp);
    }
    voxelVVOut.push_back(startVoxelGrowXyVec); //upVoxelVec 包含了最低点体素所在的那一层体素
    for(int zIndex=zi;zIndex<zSize;zIndex++)//upstep可以取到最大允许的数值
    {
        bool isUpSucess = false;
        for(auto downOneVoxel:downVoxelVec) //最上方的一层，从中找到一个种子探测得到再上一层upVoxelVec
        {
            std::vector<int> upVoxelVecTemp;
            int upOneVoxelTemp = zUpVoxel(downOneVoxel);//种子向上方增长
            if(upOneVoxelTemp < 0 ) //&& downOneVoxel==startVoxelIndex
            {
                int upTemp = zUpVoxelForce(downOneVoxel);
                int t1 = yBehindVoxel(upTemp);
                int t2 = yFrontVoxel(upTemp);
                int t3 = xRightVoxel(upTemp);
                int t4 = xLeftVoxel(upTemp);
                int t5 = yDecr1XDecr1VoxelForce(upTemp);
                int t6 = yDecr1XAdd1VoxelForce(upTemp);
                int t7 = yAdd1XDecr1VoxelForce(upTemp);
                int t8 = yAdd1XAdd1VoxelForce(upTemp);
                if(t1>=0)
                    upOneVoxelTemp = t1;
                else if(t2>=0)
                    upOneVoxelTemp = t2;
                else if(t3>=0)
                    upOneVoxelTemp = t3;
                else if(t4>=0)
                    upOneVoxelTemp = t4;
                else if(t5>=0)
                    upOneVoxelTemp = t5;
                else if(t6>=0)
                    upOneVoxelTemp = t6;
                else if(t7>=0)
                    upOneVoxelTemp = t7;
                else if(t8>=0)
                    upOneVoxelTemp = t8;
            }
            if(upOneVoxelTemp>=0)//upOneVoxelTemp 可能是边缘点，能否兼容这类情况？？？？
            {
                if(std::find(upVoxelVec.begin(),upVoxelVec.end(),upOneVoxelTemp) != upVoxelVec.end())
                    continue; //downOneVoxel顶上的这个元素在先前已经生长得到过上一层的所有体素，不需要重复再做生长
                xYGrowNew(upOneVoxelTemp,upVoxelVecTemp,vertCntIndex); //向上增长成功后再水平方向生长
                bool isLegal = true;
                if(zIndex==zi)
                {
                    isLegal = isLegalZGrow(upVoxelVecTemp,startVoxelGrowXyVec); //最低点所在层，最低点体素旁边会有其他体素，这些体素可能与最低点体素在模型层面无拓扑关联，但体素却挨着，这会带来误差。
                }
                else
                {
                    isLegal = isLegalZGrow(upVoxelVecTemp,downVoxelVec);
                }
                if(isLegal)
                {
                    int multipleNum = 3;
                    int minAreaNum = xSize*ySize*0.3f; //若向上生长得到一个突然增大很多的面积区域，那么也停止继续向上生长，因为这种情况发生意味着最低点周围会有支撑且足够牢固，用不着这个最低点去做加强。
                    if(zIndex==zi)
                    {
                        float scaleIncrease = (float)(upVoxelVec.size()+ upVoxelVecTemp.size()) /startVoxelGrowXyVec.size();
                        if(scaleIncrease > multipleNum && (upVoxelVec.size() + upVoxelVecTemp.size()) >minAreaNum) //面积陡增 设置的倍数，则认为是向上生长突然遇到面积大增的切片层。
                        {
                            isUpSucess = false;
                            break;
                        }
                    }
                     else
                     {
                        float scaleIncrease = (float)(upVoxelVec.size() + upVoxelVecTemp.size()) /downVoxelVec.size();
                        if(scaleIncrease > multipleNum && (upVoxelVec.size() + upVoxelVecTemp.size()) >minAreaNum) //面积陡增 设置的倍数，则认为是向上生长突然遇到面积大增的切片层。
                        {
                            isUpSucess = false;
                            break;
                        }
                     }
                    std::copy(upVoxelVecTemp.begin(),upVoxelVecTemp.end(),back_inserter(upVoxelVec));
                    isUpSucess = true;
                    continue; //再去向上增长
                }
                else
                {
                    //探测到非法的向上增长，开始记录非法面积，非法面积需要累积向上叠加，最终叠加出的面积若足够大才认为具有对该最低点的支撑作用
                    isUpSucess = false;
                    break; //探测到非法的向上增长，也就是该区域出现分叉
                }
            }
        }
        if(isUpSucess)
        {
            voxelVVOut.push_back(upVoxelVec);
            downVoxelVec = upVoxelVec; //向上生长完一层
            std::copy(upVoxelVec.begin(), upVoxelVec.end(), back_inserter(volumeVec));
            upVoxelVec.clear();
        }
        else //遇到不合法的向上增长，体积计算取消。
        {
            if(zIndex == (zSize-1))//正常生长到局部体素化区域的顶端，所以是正常生长结束
                resStatus = 0;
            else
                 resStatus = 1;//停止向上增长的原因是生长所到达的层的下一层不属于之前遍历过的区域，也就是出现了分支
            return true; //退出后开始估算这个最低点是否需要过滤，是否需要加强
        }
    }
    resStatus = 0;//正常生长完结束
    return true;
}
