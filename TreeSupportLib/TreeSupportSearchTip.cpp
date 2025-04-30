
#include "TreeSupportSearchTip.h"
#include "TreeSupportConfigHelper.h"
#include "omp.h"
#include "Utils/CustomUtils.h"
#include <QQuaternion>
#include "Mesh/Math3DHelper.h"
#include "cmath"

float SupportTipComparator::_distance = 0.f;
VertLineFaceRelation SupportTipComparatorWithRelation::relation;
float SupportTipComparatorWithRelation::_distance = 0.f;
float SupportTipComparatorWithRelation::_supportFaceAnchDis= 0.f;
float SupportTipComparatorWithRelation::_lowestFaceAnchDis= 0.f;
float SupportTipComparatorWithRelation::_supportAndLowestFaceAnchDis= 0.f;

void TreeSupportSearchTip::clearTreeSupportTipSearchByCancelAddTree()
{
    m_supportAreaToNoDepencyBoundaryMap.clear();
    m_LowestFaceAreaToNoDepencyBoundaryMap.clear();
}
void TreeSupportSearchTip::clearTreeSupportTipSearch()
{
    m_supportFaceSMap.clear();
    m_lowestFaceSMap.clear();
    m_bigDegreeDownFaceSMap.clear();
    m_lowestVertSupportPointV.clear();
    m_lowestLineSupportPointV.clear();
    m_lowestVertAroundSupportPointV.clear();
    m_lowestLineAroundSupportPointV.clear();
    m_lowestFaceImpendencySupportPointV.clear();
    m_lowestFaceNoImpendencySupportPointV.clear();
    m_supportAreaSupportPointV.clear();
    m_tipThicknessMap.clear();
    m_supportAreaToNoDepencyBoundaryMap.clear();
    m_LowestFaceAreaToNoDepencyBoundaryMap.clear();

}

void TreeSupportSearchTip::initTreeSupportSearchTip(ProcessManager* processManegerPtr,TreeSupportCollisionHelper* collisionCheckHelplerTemp,std::shared_ptr<TreeSupportModelMesh> modelMeshPtr)
{
    m_processManegerPtr = processManegerPtr;
    collisionCheckHelpler = collisionCheckHelplerTemp;
    m_modelMeshPtr = modelMeshPtr;
}

//局部最低点如果落在局部最低面上，那么这个局部最低点会被过滤掉，如果局部最低面是小于允许的面积阈值，那么这种区域不会作为最低面，这时最低面上的最低点会被保留
bool TreeSupportSearchTip::filterLowestPointOld(MyMesh& mesh,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::vector<OpenMesh::VertexHandle>& supportVertVFilterOut)
{
    //分类 allFaceSet
    isStopTipSearch();
    std::vector<OpenMesh::VertexHandle> supportVertVFilter;
    int groupNumInit  = LOWEST_FACE_INDEX;
    const int groupBelowMinAreaImpendency = LOWEST_FACE_INDEX+1+100000; //小于阈值且悬空的
    const int groupBelowMinAreaNoImpendency = LOWEST_FACE_INDEX+2+100000;//小于阈值非悬空的
    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    for(int i=0;i<supportLowestFaceVV.size();i++)
    {
        LowestFaceAreaDescribe& des = supportLowestFaceDesV[i];
        //(暂时继续不用于过滤的写法)修改这段代码，非悬空且偏置消失的最低面区域上的最低点能被这个最地面区域的自支撑线扩张撑住，所以这个区域的最低点需要过滤掉
        //if(!des.isImpendency &&des.isOffsetDisapear) //非悬空且偏置消失的最低面不用于过滤最低点，也就是这种区域的最低点要保留下来
           // continue;
        std::vector<OpenMesh::FaceHandle>& faceV = supportLowestFaceVV[i];
        for(auto& facetemp:faceV)
        {
            faceTextrueMap[facetemp] = mesh.texture_index(facetemp);
            if(!supportLowestFaceDesV[i].isBelowMinArea) // 大于阈值的最低面上，不论悬空或者非悬空都不需要最低点，需要把最低点过滤掉
                mesh.set_texture_index(facetemp,groupNumInit);
            else if(supportLowestFaceDesV[i].isImpendency)
                mesh.set_texture_index(facetemp,groupBelowMinAreaImpendency);
            else
                mesh.set_texture_index(facetemp,groupBelowMinAreaNoImpendency);
        }
#ifdef NEED_LOG
        //test
        //test
        std::set<OpenMesh::FaceHandle> supportLowestFaceSet;
        for(auto& face:faceV)
        {

           supportLowestFaceSet.insert(face);

        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestFaceSet_area_";
        path+=QString::number(i) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,supportLowestFaceSet,path.toStdString());
#endif

    }
    std::vector<OpenMesh::VertexHandle> supportVertVTemp;
    int cnt1=0;
    int cnt2=0;
    int cnt3=0;
    int cnt4=0;
    int cnt5=0;
    for(auto& vert:supportVertV)
    {
        bool isNeedFilter = false;
        for(const auto& face: mesh.vf_range(vert))
        {
            if(mesh.texture_index(face)==groupNumInit)
            {
                cnt1++;
                supportVertVFilter.push_back(vert);
                isNeedFilter = true;
                break;
            }
            else if(mesh.texture_index(face)==groupBelowMinAreaNoImpendency) //最低点落在小于阈值且非悬空最低面，这种也需要过滤掉，如果落在悬空的比阈值小的区域则需要保留最低点
            {
                cnt2++;
                supportVertVFilter.push_back(vert);
                isNeedFilter = true;
                break;
            }
            else if(mesh.texture_index(face)==groupBelowMinAreaImpendency)
            {
                cnt3++;
            }
        }
        if(!isNeedFilter)
        {
            supportVertVTemp.push_back(vert);
        }
    }
    //supportVertV = supportVertVTemp;
    supportVertVFilterOut = supportVertVTemp;
    for(auto& facetemp:faceTextrueMap)
    {
        mesh.set_texture_index(facetemp.first,facetemp.second);
    }

#ifdef NEED_LOG

    std::vector<QVector3D> lowestPointVec;
    for(auto& vertTemp:supportVertVFilter)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_filterTest.obj");
#endif

    return true;
}

//为何这个函数会带来比较多支撑的增加，按理不至于如此？？？
//局部最低点如果落在局部最低面上，那么这个局部最低点会被过滤掉，如果局部最低面是小于允许的面积阈值，那么这种区域不会作为最低面，这时最低面上的最低点会被保留
//最低面和悬垂区域合并后的逻辑中：最低面面积大于最低面阈值但又没有大多少，导致上面的最低点被过滤，同时最低面的支撑密度沿用了悬垂区域的稀疏些的密度，导致这个最低面区域可能没有支撑，所以合并后的区域中的最低面局部位置需要支撑点采样加强
bool TreeSupportSearchTip::filterLowestPoint(MyMesh& mesh,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::vector<OpenMesh::VertexHandle>& supportVertVRemainOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut)
{
    //分类 allFaceSet
    isStopTipSearch();
    std::vector<OpenMesh::VertexHandle> supportVertVFilter;
    int increaseIndexNum =  supportLowestFaceVV.size();
    int groupNumInit  = LOWEST_FACE_INDEX+1+1000000;
    const int groupBelowMinAreaImpendency = LOWEST_FACE_INDEX+increaseIndexNum+1+1000000; //小于阈值且悬空的
    const int groupBelowMinAreaNoImpendency = LOWEST_FACE_INDEX+2*increaseIndexNum+1+1000000;//小于阈值非悬空的
    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    //std::map<int,std::vector<OpenMesh::VertexHandle>> lowestFaceAreaFilterLowestVertMapOut;
    for(int i=0;i<supportLowestFaceVV.size();i++)
    {
        std::vector<OpenMesh::VertexHandle> tempVec;
        lowestFaceAreaFilterLowestVertMapOut[i] = tempVec;
        LowestFaceAreaDescribe& des = supportLowestFaceDesV[i];
        //(暂时继续不用于过滤的写法)修改这段代码，非悬空且偏置消失的最低面区域上的最低点能被这个最地面区域的自支撑线扩张撑住，所以这个区域的最低点需要过滤掉
        //if(!des.isImpendency &&des.isOffsetDisapear) //非悬空且偏置消失的最低面不用于过滤最低点，也就是这种区域的最低点要保留下来
           // continue;
        std::vector<OpenMesh::FaceHandle>& faceV = supportLowestFaceVV[i];
        for(auto& facetemp:faceV)
        {
            faceTextrueMap[facetemp] = mesh.texture_index(facetemp);
            if(!supportLowestFaceDesV[i].isBelowMinArea) // 大于阈值的最低面上，不论悬空或者非悬空都不需要最低点，需要把最低点过滤掉
                mesh.set_texture_index(facetemp,groupNumInit+i);
            else
            { //小于最小面积的最低面，悬空 和 非悬空之分，非悬空的则过滤掉最低点，因为扩张过滤效果， 悬空的则保留最低点(因为小于阈值的悬空最低面需要最低点添加一个支撑)
                if(supportLowestFaceDesV[i].isImpendency)
                    mesh.set_texture_index(facetemp,groupBelowMinAreaImpendency+i);
                else
                    mesh.set_texture_index(facetemp,groupBelowMinAreaNoImpendency+i);
            }

        }
#ifdef NEED_LOG
        //test
        //test
        std::set<OpenMesh::FaceHandle> supportLowestFaceSet;
        for(auto& face:faceV)
        {

           supportLowestFaceSet.insert(face);

        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestFaceSet_area_";
        path+=QString::number(i) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,supportLowestFaceSet,path.toStdString());
#endif

    }

    std::vector<OpenMesh::VertexHandle> supportVertVTemp;
    std::vector<bool> flagV(supportLowestFaceVV.size(),false);
    int cnt1=0;
    int cnt2=0;
    int cnt3=0;
    int cnt4=0;
    int cnt5=0;
    for(auto& vert:supportVertV)//小于最小面积的最低面，悬空 和 非悬空之分，非悬空的则过滤掉最低点，因为扩张过滤效果， 悬空的则保留最低点
    {
        /*
        OpenMesh::Vec3d vertPTemp = mesh.point(vert);
        OpenMesh::Vec3d testP(0.782455, 30.471783, 19.385429);
        if(Math3DHelper::distance(vertPTemp,testP) < 0.01)
        {
            testP = testP;
            testP[2] = testP[2];
        }
        */
        bool isNeedFilter = false;
        int textureType = -1;
        for(const auto& face: mesh.vf_range(vert)) //计算顶点的面片综合属性
        {
            int textureIndexTemp = mesh.texture_index(face); //计算顶点领域面片face的属性，结合之前记忆的 textureType从而得到 顶点的综合属性
            if(textureIndexTemp>=groupNumInit && textureIndexTemp <groupBelowMinAreaImpendency)
            {
                if(textureType >= groupBelowMinAreaImpendency )//只要点的周围有 LOWEST_FACE_INDEX 则优先使用这个属性
                {
                    textureType = textureIndexTemp;
                }
                else
                {
                    textureType = textureIndexTemp;
                }
            }
            else if(  textureIndexTemp>= groupBelowMinAreaImpendency && textureIndexTemp < groupBelowMinAreaNoImpendency) // 之前探测到悬空，后面探测到非悬空，则修改为非悬空，若之前探测到非悬空，后面探测到悬空则继续保持非悬空
            {
                if(textureType >= groupBelowMinAreaNoImpendency)//之前探测到的是非悬空
                {
                    textureType = textureType; //继续保持非悬空
                }
                else if(textureType>=groupNumInit && textureType <groupBelowMinAreaImpendency)
                {
                    textureType = textureType; //继续保持为 LOWEST_FACE_INDEX
                }
                else
                {
                    textureType = textureIndexTemp;
                }
            }
            else if( textureIndexTemp >= groupBelowMinAreaNoImpendency ) // 新探测的是 非悬空
            {
                if(textureType>=groupNumInit && textureType <groupBelowMinAreaImpendency )
                {
                    textureType = textureType;
                }
                else if( textureType>= groupBelowMinAreaImpendency && textureType < groupBelowMinAreaNoImpendency)
                { //之前探测到的是 悬空
                    textureType = textureIndexTemp;
                }
                else
                {
                    textureType = textureIndexTemp;
                }
            }
            else // textureIndexTemp 为 悬垂，或者超出悬垂角度
            {
                if((textureType>=groupNumInit && textureType <groupBelowMinAreaImpendency) || ( textureType>groupBelowMinAreaImpendency))
                {
                    textureType = textureType;
                }
                else
                {
                    textureType = textureIndexTemp;
                }

            }
        }

        if(textureType>=groupNumInit && textureType <groupBelowMinAreaImpendency) //这是面积大于最低阈值的最低面，这个区域的最低点需要过滤
        {
            cnt1++;
            supportVertVFilter.push_back(vert);
            isNeedFilter = true;
            int areaIndex = textureType - groupNumInit;
            lowestFaceAreaFilterLowestVertMapOut[areaIndex].push_back(vert);
        }
        else if( textureType >= groupBelowMinAreaNoImpendency) //最低点落在小于阈值且非悬空最低面，这种也需要过滤掉，如果落在悬空的比阈值小的区域则需要保留最低点
        {
            cnt2++;
            supportVertVFilter.push_back(vert);
            isNeedFilter = true;
            int areaIndex = textureType - groupBelowMinAreaNoImpendency;
            lowestFaceAreaFilterLowestVertMapOut[areaIndex].push_back(vert);
        }
        else if(textureType >= groupBelowMinAreaImpendency) //悬空最低面且小于最小面积阈值的点，只能保留一个
        {
            cnt3++;
            int indexTemp = textureType - groupBelowMinAreaImpendency;
            if(flagV[indexTemp]) //这个区域已经添加过一个最低点了，只需要一个最低点，所以过滤掉
            {
                cnt5++;
                supportVertVFilter.push_back(vert);
                isNeedFilter = true;
                int areaIndex = textureType - groupBelowMinAreaImpendency;
                lowestFaceAreaFilterLowestVertMapOut[areaIndex].push_back(vert);
            }
            else
            {
                cnt4++;
                flagV[indexTemp] = true;
            }

        }

        if(!isNeedFilter)
        {
            supportVertVTemp.push_back(vert);
        }
    }
    //supportVertV = supportVertVTemp;
    supportVertVRemainOut = supportVertVTemp;

    for(auto& facetemp:faceTextrueMap)
    {
        mesh.set_texture_index(facetemp.first,facetemp.second);
    }

#ifdef NEED_LOG

    std::vector<QVector3D> lowestPointVec;
    for(auto& vertTemp:supportVertVFilter)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_filterTest.obj");
#endif

    return true;
}
//最低线存在本身周围有区域能自支撑住自己，也就是稳定的最低线，原理类似于自支撑最低面，把这类最低线区域过滤掉。
//过滤了最低线中自稳定性的部分，剩余的部分可以不用做 最短长度过滤
bool TreeSupportSearchTip::filterSelfStableLowestLine(MyMesh& mesh,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV, std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVVOut)
{
    for(auto& clusterLineS:supportEdgeVVV )
    {
        std::set<std::vector<OpenMesh::HalfedgeHandle>> clusterLineSFilter;
        for(auto& line: clusterLineS)
        {
            std::vector<OpenMesh::HalfedgeHandle> lineFilter;
            OpenMesh::VertexHandle startV = mesh.from_vertex_handle( line[0] );
            OpenMesh::Vec3d startVP = mesh.point(startV);
            OpenMesh::VertexHandle toV = mesh.to_vertex_handle( line[0] );
            std::vector<bool> deleteHfFlagV(line.size(),false);

            bool isStartStable = false;
            for(auto rangV : mesh.vv_range(startV))
            {
                if(rangV != toV)
                {
                    OpenMesh::Vec3d rangVP = mesh.point(rangV);
                    if(rangVP[2] < startVP[2]) //暂时用这种简单方法认为最低线一段是自稳定的
                    {
                        isStartStable = true;
                        break;
                    }

                }
            }
            if(isStartStable) //起始端是自稳定的
            {
                float filterLen = 0.f;
                for(int i=0;i<line.size();i++)
                {
                    OpenMesh::VertexHandle startVTemp = mesh.from_vertex_handle( line[i] );
                    OpenMesh::Vec3d startVPTemp = mesh.point(startVTemp);
                    OpenMesh::VertexHandle toVTemp = mesh.to_vertex_handle( line[i] );
                    OpenMesh::Vec3d toVPTemp = mesh.point(toVTemp);
                    filterLen += mesh.calc_edge_length(line[i]);
                    if(toVPTemp[2] >= startVPTemp[2]) //一层层向高处的最低线
                    {
                        if(filterLen < 2.f)
                        {
                            deleteHfFlagV[i] = true; //该边需要被过滤
                        }
                        else
                        {
                            break;
                        }

                    }
                    else
                    {
                        break;
                    }
                }
            }


            if(line.size()>=2) // 2条线段构成的最低线，也可能中间点有自稳定性
            {
                for(int i=1;i<(line.size());i++) //中间段的最低线段也存在自稳定的可能性
                {
                    OpenMesh::VertexHandle hfToVert = mesh.to_vertex_handle( line[i] );
                    OpenMesh::VertexHandle hfFromVert = mesh.from_vertex_handle( line[i] );
                    OpenMesh::VertexHandle preHfFromVert = mesh.from_vertex_handle( line[i-1] );
                    OpenMesh::Vec3d hfFromVertP = mesh.point(hfFromVert);
                    bool isMidHfStable = false;
                    for(auto rangV:mesh.vv_range(hfFromVert))
                    {
                        if(rangV != hfToVert && rangV != preHfFromVert)
                        {
                            OpenMesh::Vec3d rangVP = mesh.point(rangV);
                            if(rangVP[2] < hfFromVertP[2]) //line[i] 简单认为是自稳定的
                            {
                                isMidHfStable = true;
                            }
                        }

                    }
                    if(isMidHfStable)
                    {
                        float filterLen = 0.f;
                        for(int k=i;k<line.size();k++)
                        {
                            OpenMesh::VertexHandle startVTemp = mesh.from_vertex_handle( line[k] );
                            OpenMesh::Vec3d startVPTemp = mesh.point(startVTemp);
                            OpenMesh::VertexHandle toVTemp = mesh.to_vertex_handle( line[k] );
                            OpenMesh::Vec3d toVPTemp = mesh.point(toVTemp);
                            filterLen += mesh.calc_edge_length(line[k]);
                            if(toVPTemp[2] >= startVPTemp[2]) //一层层向高处的最低线
                            {
                                if(filterLen < 2.f)
                                {
                                    deleteHfFlagV[k] = true; //该边需要被过滤
                                }
                                else
                                {
                                    break;
                                }

                            }
                            else
                            {
                                break;
                            }
                        }
                        filterLen = 0.f;
                        for(int k=(i-1);k>=0;k--)
                        {
                            OpenMesh::VertexHandle startVTemp = mesh.from_vertex_handle( line[k] );
                            OpenMesh::Vec3d startVPTemp = mesh.point(startVTemp);
                            OpenMesh::VertexHandle toVTemp = mesh.to_vertex_handle( line[k] );
                            OpenMesh::Vec3d toVPTemp = mesh.point(toVTemp);
                            filterLen += mesh.calc_edge_length(line[k]);
                            if( startVPTemp[2] >= toVPTemp[2])
                            {
                                if(filterLen < 2.f)
                                {
                                    deleteHfFlagV[k] = true; //该边需要被过滤
                                }
                                else
                                {
                                    break;
                                }

                            }
                            else
                            {
                                break;
                            }
                        }
                    }
                }
            }

            bool isEndStable = false;
            OpenMesh::VertexHandle lastHfEndV = mesh.to_vertex_handle( line[line.size()-1] );
            OpenMesh::Vec3d lastHfEndVP = mesh.point(lastHfEndV);
            OpenMesh::VertexHandle lastHfFromV = mesh.from_vertex_handle( line[line.size()-1] );
            for(auto rangV : mesh.vv_range(lastHfEndV))
            {
                if(rangV != lastHfFromV)
                {
                    OpenMesh::Vec3d rangVP = mesh.point(rangV);
                    if(rangVP[2] < lastHfEndVP[2]) //暂时用这种简单方法认为最低线一段是自稳定的
                    {
                        isEndStable = true;
                        break;
                    }

                }
            }
            if(isEndStable) //最低线的末端是自稳定的
            {
                float filterLen = 0.f;
                for(int i=line.size()-1;i>=0;i--)
                {
                    OpenMesh::VertexHandle startVTemp = mesh.from_vertex_handle( line[i] );
                    OpenMesh::Vec3d startVPTemp = mesh.point(startVTemp);
                    OpenMesh::VertexHandle toVTemp = mesh.to_vertex_handle( line[i] );
                    OpenMesh::Vec3d toVPTemp = mesh.point(toVTemp);
                    filterLen += mesh.calc_edge_length(line[i]);
                    if( startVPTemp[2] >= toVPTemp[2])
                    {
                        if(filterLen < 2.f)
                        {
                            deleteHfFlagV[i] = true; //该边需要被过滤
                        }
                        else
                        {
                            break;
                        }

                    }
                    else
                    {
                        break;
                    }
                }
            }
            bool copyStart=false;
            for(int t=0;t<deleteHfFlagV.size();t++)
            {
                if(!deleteHfFlagV[t])
                {
                    copyStart = true;
                    lineFilter.push_back(line[t]);
                }
                else
                {
                    if(copyStart)
                    {
                        clusterLineSFilter.insert(lineFilter);
                        copyStart = false;
                        lineFilter.clear();
                    }
                }
            }
            if(lineFilter.size()>0) //for 循环结束时没有加入clusterLineSFilter 的 补充添加
            {
                clusterLineSFilter.insert(lineFilter);
            }
        }

        if(clusterLineSFilter.size()>0)
        {
            supportEdgeVVVOut.push_back(std::move(clusterLineSFilter));
        }
    }
    return true;
}

bool TreeSupportSearchTip::filterSelfStableLowestLineOld(MyMesh& mesh,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV, std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVVOut)
{
    for(auto& clusterLineS:supportEdgeVVV )
    {
        std::set<std::vector<OpenMesh::HalfedgeHandle>> clusterLineSFilter;
        for(auto& line: clusterLineS)
        {
            std::vector<OpenMesh::HalfedgeHandle> lineFilter;
            OpenMesh::VertexHandle startV = mesh.from_vertex_handle( line[0] );
            OpenMesh::Vec3d startVP = mesh.point(startV);
            OpenMesh::VertexHandle toV = mesh.to_vertex_handle( line[0] );
            std::vector<bool> deleteHfFlagV(line.size(),false);

            bool isStartStable = false;
            for(auto rangV : mesh.vv_range(startV))
            {
                if(rangV != toV)
                {
                    OpenMesh::Vec3d rangVP = mesh.point(rangV);
                    if(rangVP[2] < startVP[2]) //暂时用这种简单方法认为最低线一段是自稳定的
                    {
                        isStartStable = true;
                        break;
                    }

                }
            }
            if(isStartStable) //起始端是自稳定的
            {
                float filterLen = 0.f;
                for(int i=0;i<line.size();i++)
                {
                    OpenMesh::VertexHandle startVTemp = mesh.from_vertex_handle( line[i] );
                    OpenMesh::Vec3d startVPTemp = mesh.point(startVTemp);
                    OpenMesh::VertexHandle toVTemp = mesh.to_vertex_handle( line[i] );
                    OpenMesh::Vec3d toVPTemp = mesh.point(toVTemp);
                    filterLen += mesh.calc_edge_length(line[i]);
                    if(toVPTemp[2] >= startVPTemp[2]) //一层层向高处的最低线
                    {
                        if(filterLen < 2.f)
                        {
                            deleteHfFlagV[i] = true; //该边需要被过滤
                        }
                        else
                        {
                            break;
                        }

                    }
                    else
                    {
                        break;
                    }
                }
            }

            bool isEndStable = false;
            OpenMesh::VertexHandle lastHfEndV = mesh.to_vertex_handle( line[line.size()-1] );
            OpenMesh::Vec3d lastHfEndVP = mesh.point(lastHfEndV);
            OpenMesh::VertexHandle lastHfFromV = mesh.from_vertex_handle( line[line.size()-1] );
            for(auto rangV : mesh.vv_range(lastHfEndV))
            {
                if(rangV != lastHfFromV)
                {
                    OpenMesh::Vec3d rangVP = mesh.point(rangV);
                    if(rangVP[2] < lastHfEndVP[2]) //暂时用这种简单方法认为最低线一段是自稳定的
                    {
                        isEndStable = true;
                        break;
                    }

                }
            }
            if(isEndStable) //最低线的末端是自稳定的
            {
                float filterLen = 0.f;
                for(int i=line.size()-1;i>=0;i--)
                {
                    OpenMesh::VertexHandle startVTemp = mesh.from_vertex_handle( line[i] );
                    OpenMesh::Vec3d startVPTemp = mesh.point(startVTemp);
                    OpenMesh::VertexHandle toVTemp = mesh.to_vertex_handle( line[i] );
                    OpenMesh::Vec3d toVPTemp = mesh.point(toVTemp);
                    filterLen += mesh.calc_edge_length(line[i]);
                    if( startVPTemp[2] >= toVPTemp[2])
                    {
                        if(filterLen < 2.f)
                        {
                            deleteHfFlagV[i] = true; //该边需要被过滤
                        }
                        else
                        {
                            break;
                        }

                    }
                    else
                    {
                        break;
                    }
                }
            }
            bool copyStart=false;
            for(int t=0;t<deleteHfFlagV.size();t++)
            {
                if(!deleteHfFlagV[t])
                {
                    copyStart = true;
                    lineFilter.push_back(line[t]);
                }
                else
                {
                    if(copyStart)
                    {
                        break;
                    }
                }
            }
            if(lineFilter.size()>0)
            {
                clusterLineSFilter.insert(lineFilter);
            }
        }

        if(clusterLineSFilter.size()>0)
        {
            supportEdgeVVVOut.push_back(std::move(clusterLineSFilter));
        }
    }
    return true;
}

bool TreeSupportSearchTip::searchSupportAreaMerge( MyMesh& mesh, GeomTrianglesType type,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut)
{
    searchSupportAreaMerge( mesh,  type, supportFaceVV, supportAndLowestFaceVV,supportEdgeVV, supportVertV, supportLowestFaceVV, supportLowestFaceDesV,belowMinAreaSupportFaceSetOut,belowMinAreaSupportAndLowestFaceSetOut,belowMinAreaLowestFaceSetOut,lowestFaceAreaFilterLowestVertMapOut);

    for(int t=0;t<supportVertV.size();t++)
    //for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::VertexHandle& vertTemp = supportVertV[t];
        std::vector<SupportTip> vertAroundTip;
        std::set<OpenMesh::FaceHandle> faceInBallVec;
        searchLowestVertAroundFaces(mesh, vertTemp,faceInBallVec);
#pragma omp critical(noConcurrentArea)
        {
            lowestVertToRangeFaceMapOut[vertTemp] = std::move(faceInBallVec);
        }

    }
    isStopTipSearch();

#pragma omp parallel for
    for(int i=0;i<supportEdgeVV.size();i++)
    {
        auto& lineSetTemp = supportEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        searchLowestLineAroundFaces(mesh,lineSetTemp,lineRangeFaceV);
#pragma omp critical(noConcurrentArea)
        {
            lowestLinesToRangeFaceMapOut[i] = std::move(lineRangeFaceV);
        }
    }
    isStopTipSearch();
    return true;
}

bool TreeSupportSearchTip::searchSupportArea( MyMesh& mesh, GeomTrianglesType type,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut)
{
    searchSupportArea( mesh,  type, supportFaceVV, supportEdgeVV, supportVertV, supportLowestFaceVV, supportLowestFaceDesV,belowMinAreaSupportFaceSetOut,belowMinAreaLowestFaceSetOut,lowestFaceAreaFilterLowestVertMapOut);

    for(int t=0;t<supportVertV.size();t++)
    //for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::VertexHandle& vertTemp = supportVertV[t];
        std::vector<SupportTip> vertAroundTip;
        std::set<OpenMesh::FaceHandle> faceInBallVec;
        searchLowestVertAroundFaces(mesh, vertTemp,faceInBallVec);
#pragma omp critical(noConcurrentArea)
        {
            lowestVertToRangeFaceMapOut[vertTemp] = std::move(faceInBallVec);
        }

    }
    isStopTipSearch();

#pragma omp parallel for
    for(int i=0;i<supportEdgeVV.size();i++)
    {
        auto& lineSetTemp = supportEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        searchLowestLineAroundFaces(mesh,lineSetTemp,lineRangeFaceV);
#pragma omp critical(noConcurrentArea)
        {
            lowestLinesToRangeFaceMapOut[i] = std::move(lineRangeFaceV);
        }
    }
    isStopTipSearch();
    return true;
}

bool TreeSupportSearchTip::searchSupportArea( MyMesh& mesh,GeomTrianglesType type, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut)
{


    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    start_timer();

    //将最低面区域和 悬垂区域合并成一类区域，最低面区域接下来的寻找只是为了过滤最低点使用
    findSupportFacesArea(mesh,m_supportFaceSMap[type],supportFaceVV,belowMinAreaSupportFaceSetOut); //得到各个需要支撑的面片区域
    end_timer("searchSupportArea seperatorFaces time==");
    findLowestVertFast(mesh, m_bigDegreeDownFaceSMap[type],m_supportFaceSMap[type],m_lowestFaceSMap[type],supportVertV);
    //std::vector<OpenMesh::VertexHandle> supportVertV2;
    //findLowestVert(mesh, m_bigDegreeDownFaceSMap[type],m_supportFaceSMap[type],supportVertV2);
    end_timer("searchSupportArea findLowestVert time==");
    findSupportLineFast(mesh,m_bigDegreeDownFaceSMap[type], m_supportFaceSMap[type],m_lowestFaceSMap[type],supportEdgeVVV);

    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVVV2;
    filterSelfStableLowestLine(mesh,supportEdgeVVV,supportEdgeVVV2); //过滤有自稳定性的最低线
    supportEdgeVVV = supportEdgeVVV2;
    //findSupportLine(mesh,m_bigDegreeDownFaceSMap[type], m_supportFaceSMap[type],supportEdgeVVV2);

    end_timer("searchSupportArea findSupportLine time==");
    //findLowestFace_BHX(mesh,m_lowestFaceSMap[type], supportLowestFaceVV,supportLowestFaceDesV);
    findLowestFace(mesh,m_lowestFaceSMap[type], belowMinAreaSupportFaceSetOut,supportLowestFaceVV,supportLowestFaceDesV,belowMinAreaLowestFaceSetOut);
    end_timer("searchSupportArea findLowestFace time==");
    std::vector<OpenMesh::VertexHandle> supportVertVTemp1;
    filterLowestPoint(mesh,supportVertV, supportLowestFaceVV,supportLowestFaceDesV,supportVertVTemp1,lowestFaceAreaFilterLowestVertMapOut);
    supportVertV = supportVertVTemp1;
    end_timer("searchSupportArea filterLowestPoint time==");

   isStopTipSearch();

    // supportVertV.clear();
    // supportEdgeVVV.clear();
    // supportLowestFaceVV.clear();

#ifdef NEED_DUNPAI_TEST
   std::vector<QVector3D> pointVec;
   for(auto& vertTemp:supportVertV)
   {
       OpenMesh::Vec3d p = mesh.point(vertTemp);
       pointVec.emplace_back(p[0],p[1],p[2]);
   }
   MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestPoint.obj");
#endif

#ifdef NEED_SUPPORTFACE_LOWESTFACE_MODELOUT
    //test
    std::set<OpenMesh::FaceHandle> supportLowestFaceSet;
    for(auto& area:supportLowestFaceVV)
    {
        for(auto& faceTemp:area)
        {
            supportLowestFaceSet.insert(faceTemp);
        }
    }
    MeshCommonArg::writeOutFaceSet(mesh,supportLowestFaceSet,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestFaceSet.stl");
    int areaIndex = 0;
    for(auto& area:supportLowestFaceVV)
    {
        std::set<OpenMesh::FaceHandle> supportLowestFaceSetTemp;
        for(auto& faceTemp:area)
        {
            supportLowestFaceSetTemp.insert(faceTemp);
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestFaceSet"+QString::number(areaIndex)+ ".stl";
        MeshCommonArg::writeOutFaceSet(mesh,supportLowestFaceSetTemp,path.toStdString());
        areaIndex++;

    }
    std::set<OpenMesh::FaceHandle> supportFaceSet;
    for(auto& area:supportFaceVV)
    {
        for(auto& faceTemp:area)
        {
            supportFaceSet.insert(faceTemp);
        }
    }
    MeshCommonArg::writeOutFaceSet(mesh,supportFaceSet,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceSet.stl");
    areaIndex = 0;
    for(auto& area:supportFaceVV)
    {

        std::set<OpenMesh::FaceHandle> supportFaceSetTemp;
        for(auto& faceTemp:area)
        {
            supportFaceSetTemp.insert(faceTemp);
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceSet"+QString::number(areaIndex)+ ".stl";
        MeshCommonArg::writeOutFaceSet(mesh,supportFaceSetTemp,path.toStdString());
        areaIndex++;
    }

    std::vector<QVector3D> pointVecT;
    for(auto& vertTemp:supportVertV)
    {
        OpenMesh::Vec3d p = mesh.point(vertTemp);
        pointVecT.emplace_back(p[0],p[1],p[2]);
    }
//    MeshCommonArg::writePoints( pointVecT,"E:\\test_output\\supportLowestPoint.obj");
    std::vector<QVector3D> lineVec;
    for(auto& oneClusterEle: supportEdgeVVV)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVec.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVec.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    MeshCommonArg::writePoints( lineVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLine.obj");
    std::vector<QVector3D> lineVec2;
    for(auto& oneClusterEle: supportEdgeVVV2)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVec2.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVec2.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVec2.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    //MeshCommonArg::writePoints( lineVec2,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLine2.obj");
#endif
    //过滤线
    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>::iterator oneClusterItr = supportEdgeVVV.begin();
    while(oneClusterItr != supportEdgeVVV.end())
    {
        std::set<std::vector<OpenMesh::HalfedgeHandle>>::iterator oneLineItr = (*oneClusterItr).begin();
        while(oneLineItr != (*oneClusterItr).end())
        {
            double lineLen = MeshCommonArg::calLineLen(mesh,*oneLineItr);
            if( lineLen < curConfig.configNew._minLineLength)
            {
                oneLineItr = oneClusterItr->erase(oneLineItr); //暂时不过滤，测试用
            }
            else
            {
                oneLineItr++;
            }
        }
        //if(oneLineItr != (*oneClusterItr).end() && oneLineItr->size() == 0)
        if( oneClusterItr->size() == 0)
        {
            oneClusterItr = supportEdgeVVV.erase(oneClusterItr);
        }
        else
        {
            oneClusterItr++;
        }
    }
#ifdef NEED_LOG
    std::vector<QVector3D> lineVecFilter;
    for(auto& oneClusterEle: supportEdgeVVV)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVecFilter.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVecFilter.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVecFilter.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    MeshCommonArg::writePoints( lineVecFilter,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLineFilter.obj");
#endif

    /*
    std::set<OpenMesh::VertexHandle> lineVertSet; //所有线的点
    for(auto& line:supportEdgeVV)
    {
        for(auto& hfe: line)
        {
            lineVertSet.insert(mesh.to_vertex_handle(hfe));
        }
        lineVertSet.insert(mesh.from_vertex_handle(line[0]));
    }
    std::vector<OpenMesh::VertexHandle>::iterator lowestVertItr = supportVertV.begin();
    while(lowestVertItr != supportVertV.end()) //过滤局部最低点已经包含在 支撑线 中的 局部最低点。
    {
        if(lineVertSet.find(*lowestVertItr) != lineVertSet.end())
        {
            lowestVertItr = supportVertV.erase(lowestVertItr);
        }
        else
        {
            lowestVertItr++;
        }
    }
    */


    return true;
}

bool TreeSupportSearchTip::searchSupportAreaMerge( MyMesh& mesh,GeomTrianglesType type, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetOut,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapOut)
{


    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    start_timer();

    findSupportAndLowestFacesArea(mesh,m_supportAndLowestFaceSMap[type],supportAndLowestFaceVV,belowMinAreaSupportAndLowestFaceSetOut);
    std::set<OpenMesh::FaceHandle> belowMinAreaSupportAndLowestFaceSetOutTemp;
    findSupportFacesArea(mesh,m_supportFaceSMap[type],supportFaceVV,belowMinAreaSupportAndLowestFaceSetOutTemp); //得到各个需要支撑的面片区域


    //将最低面区域和 悬垂区域合并成一类区域，最低面区域接下来的寻找只是为了过滤最低点使用
    //findSupportFacesArea(mesh,m_supportFaceSMap[type],supportFaceVV,belowMinAreaSupportFaceSetOut); //得到各个需要支撑的面片区域
    end_timer("searchSupportArea seperatorFaces time==");
    std::set<OpenMesh::FaceHandle> lowestFaceSetEmpty;
    findLowestVertFast(mesh, m_bigDegreeDownFaceSMap[type],m_supportAndLowestFaceSMap[type],lowestFaceSetEmpty,supportVertV);
    //std::vector<OpenMesh::VertexHandle> supportVertV2;
    //findLowestVert(mesh, m_bigDegreeDownFaceSMap[type],m_supportFaceSMap[type],supportVertV2);
    end_timer("searchSupportArea findLowestVert time==");
    findSupportLineFast(mesh,m_bigDegreeDownFaceSMap[type], m_supportAndLowestFaceSMap[type],lowestFaceSetEmpty,supportEdgeVVV);

    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVVV2;
    filterSelfStableLowestLine(mesh,supportEdgeVVV,supportEdgeVVV2); //过滤有自稳定性的最低线
    supportEdgeVVV = supportEdgeVVV2;
    //findSupportLine(mesh,m_bigDegreeDownFaceSMap[type], m_supportFaceSMap[type],supportEdgeVVV2);

    end_timer("searchSupportArea findSupportLine time==");
    //findLowestFace_BHX(mesh,m_lowestFaceSMap[type], supportLowestFaceVV,supportLowestFaceDesV);
    //findLowestFace(mesh,m_lowestFaceSMap[type], belowMinAreaSupportFaceSetOut,supportLowestFaceVV,supportLowestFaceDesV,belowMinAreaLowestFaceSetOut);
    //合并最低面和悬垂区域的逻辑中， 一个面片可能属于 belowMinAreaLowestFaceSetOut，但不属于belowMinAreaSupportAndLowestFaceSetOut，因为这个最低面周围紧挨着 悬垂区域
    findLowestFace(mesh,m_lowestFaceSMap[type], belowMinAreaSupportAndLowestFaceSetOut,supportLowestFaceVV,supportLowestFaceDesV,belowMinAreaLowestFaceSetOut);
    end_timer("searchSupportArea findLowestFace time==");
    std::vector<OpenMesh::VertexHandle> supportVertVTemp1;
    filterLowestPoint(mesh,supportVertV, supportLowestFaceVV,supportLowestFaceDesV,supportVertVTemp1,lowestFaceAreaFilterLowestVertMapOut);
    supportVertV = supportVertVTemp1;
    end_timer("searchSupportArea filterLowestPoint time==");

   isStopTipSearch();

    // supportVertV.clear();
    // supportEdgeVVV.clear();
    // supportLowestFaceVV.clear();

#ifdef NEED_DUNPAI_TEST
   std::vector<QVector3D> pointVec;
   for(auto& vertTemp:supportVertV)
   {
       OpenMesh::Vec3d p = mesh.point(vertTemp);
       pointVec.emplace_back(p[0],p[1],p[2]);
   }
   MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestPoint.obj");
#endif

#ifdef NEED_SUPPORTFACE_LOWESTFACE_MODELOUT
    //test
    std::set<OpenMesh::FaceHandle> supportLowestFaceSet;
    for(auto& area:supportLowestFaceVV)
    {
        for(auto& faceTemp:area)
        {
            supportLowestFaceSet.insert(faceTemp);
        }
    }
    MeshCommonArg::writeOutFaceSet(mesh,supportLowestFaceSet,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestFaceSet.stl");
    int areaIndex = 0;
    for(auto& area:supportLowestFaceVV)
    {
        std::set<OpenMesh::FaceHandle> supportLowestFaceSetTemp;
        for(auto& faceTemp:area)
        {
            supportLowestFaceSetTemp.insert(faceTemp);
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestFaceSet"+QString::number(areaIndex)+ ".stl";
        MeshCommonArg::writeOutFaceSet(mesh,supportLowestFaceSetTemp,path.toStdString());
        areaIndex++;

    }
    std::set<OpenMesh::FaceHandle> supportFaceSet;
    for(auto& area:supportAndLowestFaceVV)
    {
        for(auto& faceTemp:area)
        {
            supportFaceSet.insert(faceTemp);
        }
    }
    MeshCommonArg::writeOutFaceSet(mesh,supportFaceSet,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportAndLowestFaceSet.stl");
    areaIndex = 0;
    for(auto& area:supportAndLowestFaceVV)
    {

        std::set<OpenMesh::FaceHandle> supportFaceSetTemp;
        for(auto& faceTemp:area)
        {
            supportFaceSetTemp.insert(faceTemp);
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportAndLowestFaceSet"+QString::number(areaIndex)+ ".stl";
        MeshCommonArg::writeOutFaceSet(mesh,supportFaceSetTemp,path.toStdString());
        areaIndex++;
    }

    std::vector<QVector3D> pointVecT;
    for(auto& vertTemp:supportVertV)
    {
        OpenMesh::Vec3d p = mesh.point(vertTemp);
        pointVecT.emplace_back(p[0],p[1],p[2]);
    }
//    MeshCommonArg::writePoints( pointVecT,"E:\\test_output\\supportLowestPoint.obj");
    std::vector<QVector3D> lineVec;
    for(auto& oneClusterEle: supportEdgeVVV)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVec.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVec.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVec.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    MeshCommonArg::writePoints( lineVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLine.obj");
    std::vector<QVector3D> lineVec2;
    for(auto& oneClusterEle: supportEdgeVVV2)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVec2.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVec2.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVec2.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    //MeshCommonArg::writePoints( lineVec2,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLine2.obj");
#endif
    //过滤线
    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>::iterator oneClusterItr = supportEdgeVVV.begin();
    while(oneClusterItr != supportEdgeVVV.end())
    {
        std::set<std::vector<OpenMesh::HalfedgeHandle>>::iterator oneLineItr = (*oneClusterItr).begin();
        while(oneLineItr != (*oneClusterItr).end())
        {
            double lineLen = MeshCommonArg::calLineLen(mesh,*oneLineItr);
            if( lineLen < curConfig.configNew._minLineLength)
            {
                oneLineItr = oneClusterItr->erase(oneLineItr); //暂时不过滤，测试用
            }
            else
            {
                oneLineItr++;
            }
        }
        //if(oneLineItr != (*oneClusterItr).end() && oneLineItr->size() == 0)
        if( oneClusterItr->size() == 0)
        {
            oneClusterItr = supportEdgeVVV.erase(oneClusterItr);
        }
        else
        {
            oneClusterItr++;
        }
    }
#ifdef NEED_LOG
    std::vector<QVector3D> lineVecFilter;
    for(auto& oneClusterEle: supportEdgeVVV)
    {
        for(auto& oneLine:oneClusterEle)
        {
            for(auto& hfEle:oneLine)
            {
                OpenMesh::Vec3d pFrom = mesh.point(mesh.from_vertex_handle(hfEle));
                OpenMesh::Vec3d pTo = mesh.point(mesh.to_vertex_handle(hfEle));

                float len = mesh.calc_edge_length(hfEle);
                int cnt = std::ceil(len/0.1f);
                lineVecFilter.emplace_back(pFrom[0],pFrom[1],pFrom[2]);
                lineVecFilter.emplace_back(pTo[0],pTo[1],pTo[2]);
                for(int i=1;i<=cnt;i++)
                {
                    OpenMesh::Vec3d midP = (pTo-pFrom)/float(cnt+1)*i  + pFrom;
                    lineVecFilter.emplace_back(midP[0],midP[1],midP[2]);
                }
            }
        }
    }
    MeshCommonArg::writePoints( lineVecFilter,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLineFilter.obj");
#endif

    /*
    std::set<OpenMesh::VertexHandle> lineVertSet; //所有线的点
    for(auto& line:supportEdgeVV)
    {
        for(auto& hfe: line)
        {
            lineVertSet.insert(mesh.to_vertex_handle(hfe));
        }
        lineVertSet.insert(mesh.from_vertex_handle(line[0]));
    }
    std::vector<OpenMesh::VertexHandle>::iterator lowestVertItr = supportVertV.begin();
    while(lowestVertItr != supportVertV.end()) //过滤局部最低点已经包含在 支撑线 中的 局部最低点。
    {
        if(lineVertSet.find(*lowestVertItr) != lineVertSet.end())
        {
            lowestVertItr = supportVertV.erase(lowestVertItr);
        }
        else
        {
            lowestVertItr++;
        }
    }
    */


    return true;
}

bool TreeSupportSearchTip::findSupportAndLowestFacesArea(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& supportAndLowestFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVVTemp;  //内部设置局部变量，释放set时会影响效率
    seperatorFaces(mesh,SUPPORT_FACE_INDEX,supportAndLowestFaceSet,supportFaceVVTemp); //得到各个需要支撑的面片区域
    isStopTipSearch();

    for(auto& area:supportFaceVVTemp)
    {
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if(sumArea > curConfig.configNew._supportFacesMinArea)
            supportAndLowestFaceVV.insert(area);
        else
        {
            for(auto& faceTemp:area)
            {
                belowMinAreaSupportAndLowestFaceSetOut.insert(faceTemp);
            }
        }
    }
    return true;
}
bool TreeSupportSearchTip::findSupportFacesArea(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVVTemp;  //内部设置局部变量，释放set时会影响效率
    seperatorFaces(mesh,SUPPORT_FACE_INDEX,supportFaceSet,supportFaceVVTemp); //得到各个需要支撑的面片区域
    isStopTipSearch();

    for(auto& area:supportFaceVVTemp)
    {
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if( sumArea > curConfig.configNew._supportFacesMinArea)
            supportFaceVV.insert(area);
        else
        {
            for(auto& faceTemp:area)
            {
                belowMinAreaSupportFaceSetOut.insert(faceTemp);
            }
        }
    }
    return true;
}

void TreeSupportSearchTip::isStopTipSearch()
{
    if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
    m_processManegerPtr->isNeedInterupWithSave();
}
bool TreeSupportSearchTip::seperatorFaces(MyMesh& mesh,int type,std::set<OpenMesh::FaceHandle> allFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& faceAreaSet)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    //分类 allFaceSet
    int groupNumInit  = GROUP_NUM_INIT;
    int groupNum = groupNumInit;
    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
//#pragma omp parallel for
    for(auto& facetemp:allFaceSet)
    {
        faceTextrueMap[facetemp] = mesh.texture_index(facetemp);
        mesh.set_texture_index(facetemp,groupNumInit);
    }
    std::set<OpenMesh::FaceHandle> searchFaceSet;
    std::vector<OpenMesh::FaceHandle> oneAreaFaceVec;
    while(allFaceSet.size()>0)
    {
        isStopTipSearch();
        auto itr = allFaceSet.begin();
        OpenMesh::FaceHandle faceSeed = *itr;
        allFaceSet.erase(itr);
        if(mesh.texture_index(faceSeed) >  groupNumInit) //被遍历过
        {
            continue;
        }
        groupNum++;
        searchFaceSet.clear();
        oneAreaFaceVec.clear();
        searchFaceSet.insert(faceSeed);
        oneAreaFaceVec.push_back(faceSeed);
        mesh.set_texture_index(faceSeed,groupNum);//种子标识为被遍历
        while(searchFaceSet.size()>0)
        {
            auto itr = searchFaceSet.begin();
            OpenMesh::FaceHandle faceCenterTemp = *itr;
            searchFaceSet.erase(itr);
            for(const auto& faceTemp:mesh.ff_range(faceCenterTemp))
            {
                if(mesh.texture_index(faceTemp) != groupNumInit) //不属于当前区域,或者已经遍历过的
                {
                    continue;
                }

                oneAreaFaceVec.push_back(faceTemp);
                searchFaceSet.insert(faceTemp);
                mesh.set_texture_index(faceTemp,groupNum);//被遍历过
            }
        }
        /*
        float sumArea = 0.f;
        for(auto& faceTemp:oneAreaFaceVec)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if(type==SUPPORT_FACE_INDEX)
        {
            if(sumArea > curConfig.configNew._supportFacesMinArea)
                faceAreaSet.insert(oneAreaFaceVec);
        }
        else if((type==LOWEST_FACE_INDEX))
        {
            if(sumArea > curConfig.configNew._supportLowestFacesMinArea)
                faceAreaSet.insert(oneAreaFaceVec);
        }
        */
        faceAreaSet.insert(oneAreaFaceVec);

    }
//#pragma omp parallel for
    for(auto& facetemp:faceTextrueMap)
    {
        mesh.set_texture_index(facetemp.first,facetemp.second);
    }
    return true;
}

bool TreeSupportSearchTip::findLowestVert_oldSuc(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut)
{

    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    std::set<OpenMesh::VertexHandle> allVert;
    for(const auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVert.insert(vert);
        }
    }
    for(const auto& face:supportFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVert.insert(vert);
        }
    }
    std::set<OpenMesh::VertexHandle> nextNeighborVertSetTemp;
    std::set<OpenMesh::VertexHandle> nextNeighborVertSet;
    std::set<OpenMesh::VertexHandle> visitVertSet;
    std::set<OpenMesh::FaceHandle> visitFaceSet;
    for(const auto& vert:allVert)  //此处可以想想如何改成可独立并发，不会相互影响
    {

        faceTextrueMap.clear();
        int neighborNum = TreeSupportConfigHelper::treeSupportConfig._neighborSearchNum;
        float neighborArea = 0.f;  //TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea;

        nextNeighborVertSet.clear();
        nextNeighborVertSet.insert(vert);
        visitVertSet.clear();
        mesh.status(vert).set_selected(true); //当前领域点设置为已遍历
        visitVertSet.insert(vert);
        visitFaceSet.clear();

        OpenMesh::Vec3d centerVertP = mesh.point(vert);
        bool isLowestVert = true;
        for(int i=0; i<neighborNum; i++) //周围领域遍历,一个个领域依序遍历
        {
            nextNeighborVertSetTemp.clear();
            for(auto& vertTemp:nextNeighborVertSet )//下一个领域的点，通过下一领域的点寻找下一领域的面片，面片中再找出下下一领域的点
            {

                for(const auto& faceTemp: mesh.vf_range(vertTemp))
                {
                    if(mesh.texture_index(faceTemp) != VISIT_FLAG)//顶点的扩增一领域面片
                    {
                        neighborArea += mesh.calc_face_area(faceTemp);
                        faceTextrueMap[faceTemp] = mesh.texture_index(faceTemp);
                        mesh.set_texture_index(faceTemp,VISIT_FLAG);
                        visitFaceSet.insert(faceTemp);
                        for(const auto& fvTemp:mesh.fv_range(faceTemp))
                        {
                            if(!mesh.status(fvTemp).selected())
                            {
                                visitVertSet.insert(fvTemp);
                                mesh.status(fvTemp).set_selected(true);
                                nextNeighborVertSetTemp.insert(fvTemp); //下下一个领域的顶点
                            }
                        }

                    }
                }
            }
            for(auto& neigVert:nextNeighborVertSetTemp)
            {
                OpenMesh::Vec3d neigVertP = mesh.point(neigVert);
                //很细小的面片，相邻顶点高度落差不大，很小，但面片又不是最低面，且因为这个区域很小，作为悬垂面会被过滤掉，所以需要解决这种特殊情况
                //假设某个点距离 centerVertP[2]  落差刚好在(centerVertP[2] + 1e-4)的下方，则该点误判为 非最低点，而它周围的点其实都比它高而不可能判定为最低点，于是这个最低点被丢失
                //if(neigVertP[2] < (centerVertP[2] ) )则最低面处的点都会被判定为最低点 ？？？？？？这个问题需要后续解决
                if(neigVertP[2] < (centerVertP[2] + 1e-3) ) //对于面片很密集的情况下，1e-3值可能不够，1e-4 差不多  有点落在中心点下方，那么中心点就不是局部最低点
                {
                    isLowestVert = false;
                    break;
                }
            }
            if(!isLowestVert)
            {
                break;
            }
            if(i>0) //局部最低点扩增超出了面积范围，则继续作为最低点，结束判断
            {
                if(neighborArea > TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea) //中心点周围领域面积超出要求范围，那么不用再扩增，这个就是最低点
                {
                    isLowestVert = true;
                    break;
                }
            }
            nextNeighborVertSet = nextNeighborVertSetTemp;
        }
        for(auto& visitVert:visitVertSet)
        {
            mesh.status(visitVert).set_selected(false);
        }
        for(auto& faceTemp: visitFaceSet)
        {
            mesh.set_texture_index(faceTemp,faceTextrueMap[faceTemp]);
        }

        if(!isLowestVert) //不是局部最低，则遍历下一个点
        {
            continue;
        }
        else
        {
            supportVertVOut.push_back(vert);
        }
        /*
        for(auto& ele:faceTextrueMap) //函数处理结束，恢复texttrue
        {
            mesh.set_texture_index(ele.first,ele.second);

        }*/
    }

    return true;
}

bool TreeSupportSearchTip::findLowestVert(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut)
{

    int size = sizeof(mesh);
    printf("findLowestVert meshsize== %d",size);
    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    std::set<OpenMesh::VertexHandle> allVert;
    for(const auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVert.insert(vert);
        }
    }
    for(const auto& face:supportFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVert.insert(vert);
        }
    }
    std::set<OpenMesh::VertexHandle> nextNeighborVertSetTemp;
    std::set<OpenMesh::VertexHandle> nextNeighborVertSet;
    std::set<OpenMesh::VertexHandle> visitVertSet;
    std::set<OpenMesh::FaceHandle> visitFaceSet;
    for(const auto& vert:allVert)  //此处可以想想如何改成可独立并发，不会相互影响
    {

        faceTextrueMap.clear();
        int neighborNum = TreeSupportConfigHelper::treeSupportConfig._neighborSearchNum;
        float neighborArea = 0.f;  //TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea;

        nextNeighborVertSet.clear();
        nextNeighborVertSet.insert(vert);
        visitVertSet.clear();
        mesh.status(vert).set_selected(true); //当前领域点设置为已遍历
        visitVertSet.insert(vert);
        visitFaceSet.clear();

        OpenMesh::Vec3d centerVertP = mesh.point(vert);
        bool isLowestVert = true;
        for(int i=0; i<neighborNum; i++) //周围领域遍历,一个个领域依序遍历
        {
            nextNeighborVertSetTemp.clear();
            for(auto& vertTemp:nextNeighborVertSet )//下一个领域的点，通过下一领域的点寻找下一领域的面片，面片中再找出下下一领域的点
            {

                for(const auto& faceTemp: mesh.vf_range(vertTemp))
                {
                    if(mesh.texture_index(faceTemp) != VISIT_FLAG)//顶点的扩增一领域面片
                    {
                        neighborArea += mesh.calc_face_area(faceTemp);
                        faceTextrueMap[faceTemp] = mesh.texture_index(faceTemp);
                        mesh.set_texture_index(faceTemp,VISIT_FLAG);
                        visitFaceSet.insert(faceTemp);
                        for(const auto& fvTemp:mesh.fv_range(faceTemp))
                        {
                            if(!mesh.status(fvTemp).selected())
                            {
                                visitVertSet.insert(fvTemp);
                                mesh.status(fvTemp).set_selected(true);
                                nextNeighborVertSetTemp.insert(fvTemp); //下下一个领域的顶点

                                OpenMesh::Vec3d neigVertP = mesh.point(fvTemp);
                                //很细小的面片，相邻顶点高度落差不大，很小，但面片又不是最低面，且因为这个区域很小，作为悬垂面会被过滤掉，所以需要解决这种特殊情况
                                //假设某个点距离 centerVertP[2]  落差刚好在(centerVertP[2] + 1e-4)的下方，则该点误判为 非最低点，而它周围的点其实都比它高而不可能判定为最低点，于是这个最低点被丢失
                                //if(neigVertP[2] < (centerVertP[2] ) )则最低面处的点都会被判定为最低点 ？？？？？？这个问题需要后续解决
                                if(neigVertP[2] < (centerVertP[2] + 1e-4) ) //对于面片很密集的情况下，1e-3值可能不够，1e-4 差不多  有点落在中心点下方，那么中心点就不是局部最低点
                                {
                                    isLowestVert = false;
                                    break;
                                }
                            }
                        }
                        if(!isLowestVert)
                            break;

                    }
                }
                if(!isLowestVert)
                    break;
            }
            /*
            for(auto& neigVert:nextNeighborVertSetTemp)
            {
                OpenMesh::Vec3d neigVertP = mesh.point(neigVert);
                if(neigVertP[2] < (centerVertP[2] + 1e-3) ) //有点落在中心点下方，那么中心点就不是局部最低点
                {
                    isLowestVert = false;
                    break;
                }
            }
            */
            if(!isLowestVert)
            {
                break;
            }
            if(i>0) //局部最低点扩增超出了面积范围，则继续作为最低点，结束判断
            {
                if(neighborArea > TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea) //中心点周围领域面积超出要求范围，那么不用再扩增，这个就是最低点
                {
                    isLowestVert = true;
                    break;
                }
            }
            nextNeighborVertSet = nextNeighborVertSetTemp;
        }
        for(auto& visitVert:visitVertSet)
        {
            mesh.status(visitVert).set_selected(false);
        }
        for(auto& faceTemp: visitFaceSet)
        {
            mesh.set_texture_index(faceTemp,faceTextrueMap[faceTemp]);
        }

        if(!isLowestVert) //不是局部最低，则遍历下一个点
        {
            continue;
        }
        else
        {
            supportVertVOut.push_back(vert);
        }
        /*
        for(auto& ele:faceTextrueMap) //函数处理结束，恢复texttrue
        {
            mesh.set_texture_index(ele.first,ele.second);

        }*/
    }

    return true;
}

bool TreeSupportSearchTip::findLowestVertFast(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    std::vector<OpenMesh::VertexHandle> supportVertTest;

    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    std::vector<OpenMesh::VertexHandle> allVertVec;
    std::set<OpenMesh::VertexHandle> allVertSet;
    for(const auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(const auto& face:supportFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(const auto& face:lowestFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(auto& vert:allVertSet)
    {
        allVertVec.push_back(vert);
    }
    #pragma omp parallel for num_threads(10) schedule(dynamic,3000)
    for(int t=0;t<allVertVec.size();t++)  //此处可以想想如何改成可独立并发，不会相互影响
    {
        if(m_processManegerPtr->isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }

        OpenMesh::VertexHandle vert =  allVertVec[t];
        int neighborNum = TreeSupportConfigHelper::treeSupportConfig._neighborSearchNum;
        //neighborNum = 20;
        float neighborSearchR = TreeSupportConfigHelper::treeSupportConfig._neighborSearchR;
        float lowestPointSearchHorizontalError = curConfig.configNew.lowestPointSearchHorizontalError;
        lowestPointSearchHorizontalError = 0.1f; // Klee_torso.stl 模型对 0.05可以找到充足的最低点，但 0.1 会丢失细节最低点
        //neighborSearchR = 2.f;// 2.f; // 0.2f; 在 neighborSearchR 的极小范围内，周围点都比当前点高，那么当前点就是最低点，以前这个参数是 2.f，后面 孙悟空.stl 模型发现有更细微的最低点，所以将半径进一步缩小


        OpenMesh::Vec3d centerVertP = mesh.point(vert);
        OpenMesh::Vec3d testP1(25.012962f, 1.612942f, 125.474144f);
        OpenMesh::Vec3d testP2(18.802700, -0.131758, 120.624138); //刺背龙牙齿侧面最低点
        bool isTest = false;
        if(Math3DHelper::distance(centerVertP,testP1) < 0.01f)
        {
            //testP1 = testP1;
            //isTest = true;
        }

        std::set<OpenMesh::VertexHandle> horizontalBoundaryGrowVertSet;
        std::set<OpenMesh::VertexHandle> allHorizontalGrowVertSet;
        horizontalBoundaryGrowVertSet.insert(vert);
        allHorizontalGrowVertSet.insert(vert);
        //继续水平方向生长，尝试寻找能支撑住 vertp 的更低点
        bool isLowestVertGetSupportFindNew = false;
        for(int i=0; i<neighborNum;i++)
        {
            std::set<OpenMesh::VertexHandle> nextHorizontalGrowVertSetTemp;
            for(auto& vertSeedTemp:horizontalBoundaryGrowVertSet)//最外层的水平方向生长边缘的点
            {
                OpenMesh::Vec3d vertSeedTempP = mesh.point(vertSeedTemp);
                double disTemp = Math3DHelper::distance(vertSeedTempP,centerVertP);
                if(disTemp > neighborSearchR)//距离中心点太远了，可以不用再继续生长了
                {

                }
                else
                {
                    for(const auto& vertRangeTemp:mesh.vv_range(vertSeedTemp))
                    {
                        if(allHorizontalGrowVertSet.find(vertRangeTemp)!=allHorizontalGrowVertSet.end())
                        {
                            continue;
                        }
                        else
                        {
                            OpenMesh::Vec3d vertRangeTempP = mesh.point(vertRangeTemp);
                            //刺背龙模型牙齿位置，10*1e-2 会导致丢失一个最低点，但 5*1e-2 又太精确会导致增加很多最低点
                            //chiguotianwang  模型 5*1e-2会引起大量最低点出现，10*1e-2 会相对好很多
                            float heightDis = vertRangeTempP[2]-centerVertP[2];
                            if(vertRangeTempP[2]>centerVertP[2] && std::abs(heightDis) < lowestPointSearchHorizontalError)
                            {

                                //增加这个0.5 --1.0 之间的陡峭点作为最低点，对韶钢模型的影响需要评估，会引入新增多少不必要的最低点。
                                if(std::abs(heightDis) > 0.5f*lowestPointSearchHorizontalError && Math3DHelper::distance(centerVertP,vertRangeTempP) > heightDis/(std::sin(Math3DHelper::angleToRadian(60))))
                                {
                                    //45度认为是陡峭的
                                    //遇到高度落差高于 0.5f*lowestPointSearchHorizontalError 且比较陡峭的点，则认为是曲率比较大的最低点，这种最低点虽然和周围高度落差不大，但比较陡峭，所以也保留作为最低点，这时候这个方向就不要向前继续生长比如 Klee_torso.stl中花束位置
                                }
                                else
                                {
                                    nextHorizontalGrowVertSetTemp.insert(vertRangeTemp);
                                    allHorizontalGrowVertSet.insert(vertRangeTemp);
                                }

                            }
                            else if(vertRangeTempP[2] < centerVertP[2]) //vertRangeTempP[2] <= centerVertP[2] bitshop5 模型腰部缝隙位置，取等号会不再出现最低点密集集中的现象，但这种做法不合理，因为存在最低面上的所有点的z轴坐标相等的情况，所以只能在后期做点综合处理时过滤这部分的最低点
                            {
                                // vertRangeTempP 能支撑住 当前的 centerVert,centerVert 不是最低点
                                isLowestVertGetSupportFindNew = true;
                                break;
                            }
                            else
                            {
                                // vertRangeTempP 在  centerVertP之上，停止这个种子点的继续扩张，不要纳入下一次的扩张边缘即可
                            }
                        }
                    }
                    if(isLowestVertGetSupportFindNew)
                        break;

                }
            }
            if(isLowestVertGetSupportFindNew)
                break;
            //还没找到支撑centerVert的点，所以继续水平扩张
            horizontalBoundaryGrowVertSet = nextHorizontalGrowVertSetTemp; //下一次的扩张边缘,nextHorizontalGrowVertSetTemp 可以为空，则不会再继续扩张


        }
        if(isTest)
        {
            #ifdef NEED_LOG
               std::vector<QVector3D> lowestPointVec2;
                for(auto& vertTemp : allHorizontalGrowVertSet)
                {
                    OpenMesh::Vec3d point = mesh.point(vertTemp);
                    lowestPointVec2.emplace_back(point[0],point[1],point[2]);
                    std::vector<QVector3D> lowestPointVecTemp;
                    lowestPointVecTemp.emplace_back(point[0],point[1],point[2]);
                }
                MeshCommonArg::writePoints( lowestPointVec2,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findOutManyanSearch.obj");
            #endif
            isTest = false;
        }
        if(isLowestVertGetSupportFindNew) //如果上述方法一直扩张，在水平方向扩张，扩张最大允许半径是 2.f，都没有找到一个更低点，那么这个centerVert点就是最低点
        {
            continue; //结束当前点，当前点不是最低点
        }

        if(!isLowestVertGetSupportFindNew)
        {
            #pragma omp critical(noConcurrentArea)
            {
                supportVertTest.push_back(vert);
            }
            OpenMesh::Vec3d vertN = MeshCommonArg::calVertNormalByAvgAngle(mesh,vert);
            //if(vertN[2] < 0 ) //存在顶点平均法向向上的最低点，比如头发末端位置，一些尖端顶点的领域面片向上，一些向下，平均可能就向上。但探测的顶点本身就是取朝向下的面片进行探测，所以不会去取到一大片向上的面片区域中的凹陷点，不用担心这种情况
            {
                //局部最低面可以是cad软件绘制出来的最低点，可以做到与周围点的z轴坐标完全一样，这种情况也需要考虑，其上会有很多最低点，这时 sumVeritcalDis/NeighborVertNum 几乎可以认为就是 0，
                //这种情况得到的最低点在最地面上会有很多，若最低面大于最小面积阈值则最低点全部过滤，若最低面小于阈值，则悬空的则保留最低点（这种情况中的最低点保留一个即可，其他点去除），非悬空的则过滤最低点。
                bool isFilter = false;
                {
                    OpenMesh::Vec3d vertP = mesh.point(vert);
                    OpenMesh::Vec3d segDir(0,0,-1);
                    OpenMesh::Vec3d originalP = vertP + segDir*1e-3 ;
                    segDir.normalize();
                    bool isFront = false;
                    OpenMesh::Vec3d intersect_pt;
                    size_t intersect_id;
                    bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
                    //射中模型内部，这种点不作为最低点，这会导致有些模型有缝隙的，射线刚好从缝隙射入模型内部，而射线的起点原本是局部最低点，如此最低点会丢失
                    //最好的逻辑是顶点周围面片朝内，或者朝外的几何关系判断。
                    if(isHitTemp && !isFront)
                    {
                        isFilter = true;
                    }
                    else if(isHitTemp)
                    {
                        float dis = Math3DHelper::distance(intersect_pt,vertP);//夹在缝隙中的最低点
                        if(dis < 1e-1)
                            isFilter = true;

                    }
                }
                if(!isFilter)//上述竖直方向缝隙的判断过滤没有被过滤，再水平方向进行过滤检测
                {
                    OpenMesh::Vec3d vertP = mesh.point(vert);
                    OpenMesh::Vec3d segDir(0,0,-1);
                    OpenMesh::Vec3d originalP = vertP + segDir*1e-3 ;
                    float circleR = 1.f;
                    int port = 360;
                    std::vector<OpenMesh::Vec3d> roundPointVec;
                    Math3DHelper::getRoundPointVec(vertP,segDir,circleR,port,roundPointVec);
                    for(auto& pTemp:roundPointVec)
                    {
                        OpenMesh::Vec3d dirTemp = pTemp - vertP;
                        dirTemp.normalized();
                        bool isFront = false;
                        OpenMesh::Vec3d intersect_pt;
                        size_t intersect_id;
                        bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,dirTemp, intersect_pt,intersect_id,isFront);
                        if(isHitTemp)
                        {
                            float dis = Math3DHelper::distance(intersect_pt,vertP);
                            if(dis < 0.05f) //水平方向靠模型表面太近，过滤
                            {
                                isFilter = true;
                                break;
                            }
                        }
                    }

                }
                if(!isFilter)
                {
                    #pragma omp critical(noConcurrentArea)
                    {
                        supportVertVOut.push_back(vert);
                    }
                }

            }

        }

    }
    isStopTipSearch();

#ifdef NEED_LOG
    std::vector<QVector3D> lowestPointVec;
    for(auto& vertTemp:supportVertTest)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findTest.obj");
    std::vector<QVector3D> lowestPointVec2;
    for(int indexTemp=0;indexTemp <supportVertVOut.size();indexTemp++)
    {
        auto& vertTemp = supportVertVOut[indexTemp];
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec2.emplace_back(point[0],point[1],point[2]);
        std::vector<QVector3D> lowestPointVecTemp;
        lowestPointVecTemp.emplace_back(point[0],point[1],point[2]);
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findOut_"+QString::number(indexTemp)+".obj" ;
        MeshCommonArg::writePoints( lowestPointVecTemp,path.toStdString());
    }
    MeshCommonArg::writePoints( lowestPointVec2,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findOut.obj");
#endif


    return true;
}
//结合领域，球体半径，周围面积，综合起来判断是否是最低点
bool TreeSupportSearchTip::findLowestVertFastOld1(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut)
{
    std::vector<OpenMesh::VertexHandle> supportVertTest;

    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    std::vector<OpenMesh::VertexHandle> allVertVec;
    std::set<OpenMesh::VertexHandle> allVertSet;
    for(const auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(const auto& face:supportFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(const auto& face:lowestFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(auto& vert:allVertSet)
    {
        allVertVec.push_back(vert);
    }
    #pragma omp parallel for num_threads(10) schedule(dynamic,3000)
    for(int t=0;t<allVertVec.size();t++)  //此处可以想想如何改成可独立并发，不会相互影响
    {
        if(m_processManegerPtr->isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }

        std::set<OpenMesh::VertexHandle> nextNeighborVertSetTemp;
        std::set<OpenMesh::VertexHandle> nextNeighborVertSet;
        std::set<OpenMesh::VertexHandle> visitVertSet;
        std::set<OpenMesh::FaceHandle> visitFaceSet;

        OpenMesh::VertexHandle vert =  allVertVec[t];
        //faceTextrueMap.clear();
        int neighborNum = TreeSupportConfigHelper::treeSupportConfig._neighborSearchNum;
        float neighborSearchR = TreeSupportConfigHelper::treeSupportConfig._neighborSearchR;
        float neighborArea = 0.f;  //TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea;

        nextNeighborVertSet.clear();
        nextNeighborVertSet.insert(vert);
        visitVertSet.clear();
        //mesh.status(vert).set_selected(true); //当前领域点设置为已遍历
        visitVertSet.insert(vert);
        visitFaceSet.clear();

        OpenMesh::Vec3d centerVertP = mesh.point(vert);
        OpenMesh::Vec3d testP1(-1.93635,3.08296,10.3);
        OpenMesh::Vec3d testP2(-2.92584,3.80802,10.2989);
        bool isTest = false;
        if(Math3DHelper::distance(centerVertP,testP1) < 0.01)
        {
            testP1 = testP1;
            isTest = true;
        }

        bool isLowestVert = true;
        float sumVeritcalDis = 0.f;
        int NeighborVertNum = 0;

        //neighborNum = 10;
        std::vector<std::set<OpenMesh::VertexHandle>> nextNeighborVertSetTempVec;
        for(int i=0; i<neighborNum; i++) //周围领域遍历,一个个领域依序遍历
        {
            nextNeighborVertSetTemp.clear();
            for(auto& vertTemp:nextNeighborVertSet )//下一个领域的点，通过下一领域的点寻找下一领域的面片，面片中再找出下下一领域的点
            {

                for(const auto& faceTemp: mesh.vf_range(vertTemp))
                {
                   // if(mesh.texture_index(faceTemp) != VISIT_FLAG)//顶点的扩增一领域面片
                    auto insertRes = visitFaceSet.insert(faceTemp);
                    //if(visitFaceSet.find(faceTemp) == visitFaceSet.end())
                    if(insertRes.second)//没有遍历过这个面片
                    {
                        neighborArea += mesh.calc_face_area(faceTemp);
                        //faceTextrueMap[faceTemp] = mesh.texture_index(faceTemp);
                        //mesh.set_texture_index(faceTemp,VISIT_FLAG);
                        //visitFaceSet.insert(faceTemp);
                        for(const auto& fvTemp:mesh.fv_range(faceTemp))
                        {
                            //if(!mesh.status(fvTemp).selected())
                            auto insertResTemp = visitVertSet.insert(fvTemp);
                            //if(visitVertSet.find(fvTemp) == visitVertSet.end())
                            if(insertResTemp.second) //没有遍历过这个点
                            {
                                visitVertSet.insert(fvTemp);
                                OpenMesh::Vec3d neigVertP = mesh.point(fvTemp);
                                float dis = Math3DHelper::distance(neigVertP,centerVertP);
                                if( (dis < neighborSearchR && i > 0) || (i==0)) //超出一领域时，球体范围内的领域点做比较, 一领域时直接进入比较
                                {
                                    //mesh.status(fvTemp).set_selected(true);
                                    nextNeighborVertSetTemp.insert(fvTemp); //下下一个领域的顶点

                                    //很细小的面片，相邻顶点高度落差不大，很小，但面片又不是最低面，且因为这个区域很小，作为悬垂面会被过滤掉，所以需要解决这种特殊情况
                                    //假设某个点距离 centerVertP[2]  落差刚好在(centerVertP[2] + 1e-4)的下方，则该点误判为 非最低点，而它周围的点其实都比它高而不可能判定为最低点，于是这个最低点被丢失
                                    //if(neigVertP[2] < (centerVertP[2] ) )则最低面处的点都会被判定为最低点 ？？？？？？这个问题需要后续解决
                                    //if(neigVertP[2] < (centerVertP[2] + 1e-4) ) //对于面片很密集的情况下，1e-3值可能不够，1e-4 差不多  有点落在中心点下方，那么中心点就不是局部最低点
                                    if(neigVertP[2] < (centerVertP[2]) ) //(centerVertP[2]+ 1e-4)
                                    {
                                        isLowestVert = false;
                                        break;
                                    }
                                    sumVeritcalDis += std::abs(neigVertP[2] - centerVertP[2]);
                                    NeighborVertNum++;
                                }


                            }
                        }
                        if(!isLowestVert)
                            break;

                    }
                }
                if(!isLowestVert)
                    break;
            }
            if(!isLowestVert)
            {
                break;
            }
            if(i>0) //局部最低点扩增超出了面积范围，则继续作为最低点，结束判断
            {
                if(neighborArea > TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea) //中心点周围领域面积超出要求范围，那么不用再扩增，这个就是最低点
                {
                    isLowestVert = true;
                    break;
                }
            }
            nextNeighborVertSet = nextNeighborVertSetTemp;
            nextNeighborVertSetTempVec.push_back(nextNeighborVertSetTemp);
        }
#ifdef NEED_MODELOUT
        if(isTest)
        {
            std::vector<QVector3D> lowestPointVec;
            lowestPointVec.emplace_back(centerVertP[0],centerVertP[1],centerVertP[2]);
            QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_aroundPointCenter.obj";
            MeshCommonArg::writePoints( lowestPointVec,path.toStdString());
            for(int k=0;k<nextNeighborVertSetTempVec.size();k++)
            {
                std::vector<QVector3D> lowestPointVec;
                for(auto& vertTemp:nextNeighborVertSetTempVec[k])
                {
                    OpenMesh::Vec3d point = mesh.point(vertTemp);
                    lowestPointVec.emplace_back(point[0],point[1],point[2]);
                }
                QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_aroundPoint"+QString::number(k)+   ".obj";
                MeshCommonArg::writePoints( lowestPointVec,path.toStdString());
            }

        }
#endif

        if(isLowestVert) //不是局部最低，则遍历下一个点
        {

            #pragma omp critical(noConcurrentArea)
            {
                supportVertTest.push_back(vert);
            }
            OpenMesh::Vec3d vertN = MeshCommonArg::calVertNormalByAvgAngle(mesh,vert);
            //if(vertN[2] < 0 ) //存在顶点平均法向向上的最低点，比如头发末端位置，一些尖端顶点的领域面片向上，一些向下，平均可能就向上。但探测的顶点本身就是取朝向下的面片进行探测，所以不会去取到一大片向上的面片区域中的凹陷点，不用担心这种情况
            {
                //局部最低面可以是cad软件绘制出来的最低点，可以做到与周围点的z轴坐标完全一样，这种情况也需要考虑，其上会有很多最低点，这时 sumVeritcalDis/NeighborVertNum 几乎可以认为就是 0，
                //这种情况得到的最低点在最地面上会有很多，若最低面大于最小面积阈值则最低点全部过滤，若最低面小于阈值，则悬空的则保留最低点（这种情况中的最低点保留一个即可，其他点去除），非悬空的则过滤最低点。
                //if((sumVeritcalDis/NeighborVertNum) > 1e-2) //？？？此处需要优化逻辑，过滤局部最低面中的误判为最低点的点,这个过滤方法并不完善，局部最低面中的某个点，它的周围点距离它的平均高度落差也可以小于 1e-2
                {
                    bool isFilter = false;
                    {
                        OpenMesh::Vec3d vertP = mesh.point(vert);
                        OpenMesh::Vec3d segDir(0,0,-1);
                        OpenMesh::Vec3d originalP = vertP + segDir*1e-3 ;
                        segDir.normalize();
                        bool isFront = false;
                        OpenMesh::Vec3d intersect_pt;
                        size_t intersect_id;
                        bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
                        //射中模型内部，这种点不作为最低点，这会导致有些模型有缝隙的，射线刚好从缝隙射入模型内部，而射线的起点原本是局部最低点，如此最低点会丢失
                        //最好的逻辑是顶点周围面片朝内，或者朝外的几何关系判断。
                        if(isHitTemp && !isFront)
                            isFilter = true;
                        else if(isHitTemp)
                        {
                            float dis = Math3DHelper::distance(intersect_pt,vertP);//夹在缝隙中的最低点
                            if(dis < 1e-1)
                                isFilter = true;

                        }
                    }
                    if(!isFilter)
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            supportVertVOut.push_back(vert);
                        }
                    }

                }

            }
        }
    }

    isStopTipSearch();
#ifdef NEED_LOG
    std::vector<QVector3D> lowestPointVec;
    for(auto& vertTemp:supportVertTest)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findTest.obj");
    std::vector<QVector3D> lowestPointVec2;
    for(int indexTemp=0;indexTemp <supportVertVOut.size();indexTemp++)
    {
        auto& vertTemp = supportVertVOut[indexTemp];
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec2.emplace_back(point[0],point[1],point[2]);
        std::vector<QVector3D> lowestPointVecTemp;
        lowestPointVecTemp.emplace_back(point[0],point[1],point[2]);
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findOut_"+QString::number(indexTemp)+".obj" ;
        MeshCommonArg::writePoints( lowestPointVecTemp,path.toStdString());
    }
    MeshCommonArg::writePoints( lowestPointVec2,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findOut.obj");
#endif
    return true;
}

//结合领域，周围面积，大球范围，小球范围，水平方向生长，综合起来判断是否是最低点，相比于 findLowestVertFastOld1 过程太复杂，找到了一种简化版的方案
bool TreeSupportSearchTip::findLowestVertFastOld2(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut)
{
    std::vector<OpenMesh::VertexHandle> supportVertTest;

    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    std::vector<OpenMesh::VertexHandle> allVertVec;
    std::set<OpenMesh::VertexHandle> allVertSet;
    for(const auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(const auto& face:supportFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(const auto& face:lowestFaceSet)
    {
        for(const auto& vert: mesh.fv_range(face))
        {
            allVertSet.insert(vert);
        }
    }
    for(auto& vert:allVertSet)
    {
        allVertVec.push_back(vert);
    }
    #pragma omp parallel for num_threads(10) schedule(dynamic,3000)
    for(int t=0;t<allVertVec.size();t++)  //此处可以想想如何改成可独立并发，不会相互影响
    {
        if(m_processManegerPtr->isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {

            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }

        std::set<OpenMesh::VertexHandle> nextNeighborVertSetTemp;
        std::set<OpenMesh::VertexHandle> nextNeighborVertSet;
        std::set<OpenMesh::VertexHandle> visitVertSet;
        std::set<OpenMesh::FaceHandle> visitFaceSet;

        OpenMesh::VertexHandle vert =  allVertVec[t];
        //faceTextrueMap.clear();
        int neighborNum = TreeSupportConfigHelper::treeSupportConfig._neighborSearchNum;
        float neighborSearchR = TreeSupportConfigHelper::treeSupportConfig._neighborSearchR;
        neighborSearchR = 2.f;// 2.f; // 0.2f; 在 neighborSearchR 的极小范围内，周围点都比当前点高，那么当前点就是最低点，以前这个参数是 2.f，后面 孙悟空.stl 模型发现有更细微的最低点，所以将半径进一步缩小
        float neighborSearchRSmall = 0.5f;
        float neighborArea = 0.f;  //TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea;

        nextNeighborVertSet.clear();
        nextNeighborVertSet.insert(vert);
        visitVertSet.clear();
        //mesh.status(vert).set_selected(true); //当前领域点设置为已遍历
        visitVertSet.insert(vert);
        visitFaceSet.clear();

        OpenMesh::Vec3d centerVertP = mesh.point(vert);
        OpenMesh::Vec3d testP1(5.35994,7.45139,59.8343);
        OpenMesh::Vec3d testP2(-2.92584,3.80802,10.2989);
        bool isTest = false;
        if(Math3DHelper::distance(centerVertP,testP1) < 0.1f)
        {
            testP1 = testP1;
            isTest = true;
        }
        if(Math3DHelper::distance(centerVertP,testP2) < 0.01f)
        {
            testP2 = testP2;
            isTest = true;
        }

        bool isLowestVert = true;
        float sumVeritcalDis = 0.f;
        int NeighborVertNum = 0;

        bool isLowestVertSmall = true;
        float sumVeritcalDisSmall = 0.f;
        float maxVeritcalDisSmall = std::numeric_limits<float>::min();
        int NeighborVertNumSmall = 0;

        bool smallBallGrowEnd = false;


        //neighborNum = 10;
        //neighborNum = 1; //需要精确，因为存在一些很细小的区域是最低点，向周围扩散太多圈会出现不精确，太精确会找到很多最低点，有些最低点会落在最低面区域，这种点会被过滤
        std::vector<std::set<OpenMesh::VertexHandle>> nextNeighborVertSetTempVec;
        std::set<OpenMesh::VertexHandle> horizontalGrowVertSet;
        std::set<OpenMesh::VertexHandle> allHorizontalGrowVertSet;
        std::vector<std::set<OpenMesh::VertexHandle>> horizontalGrowVertSetV;
        horizontalGrowVertSet.insert(vert);
        allHorizontalGrowVertSet.insert(vert);
        horizontalGrowVertSetV.push_back(horizontalGrowVertSet);
        OpenMesh::VertexHandle interrupLowestFindVert;
        int interrupNeighborFindLoopIndex = -1;
        for(int i=0; i<neighborNum; i++) //周围领域遍历,一个个领域依序遍历
        {
            nextNeighborVertSetTemp.clear();
            for(auto& vertTemp:nextNeighborVertSet )//下一个领域的点，通过下一领域的点寻找下一领域的面片，面片中再找出下下一领域的点
            {

                for(const auto& faceTemp: mesh.vf_range(vertTemp))
                {
                   // if(mesh.texture_index(faceTemp) != VISIT_FLAG)//顶点的扩增一领域面片
                    auto insertRes = visitFaceSet.insert(faceTemp);
                    //if(visitFaceSet.find(faceTemp) == visitFaceSet.end())
                    if(insertRes.second)//没有遍历过这个面片
                    {
                        neighborArea += mesh.calc_face_area(faceTemp);
                        //faceTextrueMap[faceTemp] = mesh.texture_index(faceTemp);
                        //mesh.set_texture_index(faceTemp,VISIT_FLAG);
                        //visitFaceSet.insert(faceTemp);
                        for(const auto& fvTemp:mesh.fv_range(faceTemp))
                        {
                            //if(!mesh.status(fvTemp).selected())
                            auto insertResTemp = visitVertSet.insert(fvTemp);
                            //if(visitVertSet.find(fvTemp) == visitVertSet.end())
                            if(insertResTemp.second) //没有遍历过这个点
                            {
                                visitVertSet.insert(fvTemp);
                                OpenMesh::Vec3d neigVertP = mesh.point(fvTemp);
                                float dis = Math3DHelper::distance(neigVertP,centerVertP);
                                if( (dis < neighborSearchR && i > 0) || (i==0)) //超出一领域时，球体范围内的领域点做比较, 一领域时直接进入比较
                                {
                                    //mesh.status(fvTemp).set_selected(true);
                                    nextNeighborVertSetTemp.insert(fvTemp); //下下一个领域的顶点

                                    //很细小的面片，相邻顶点高度落差不大，很小，但面片又不是最低面，且因为这个区域很小，作为悬垂面会被过滤掉，所以需要解决这种特殊情况
                                    //假设某个点距离 centerVertP[2]  落差刚好在(centerVertP[2] + 1e-4)的下方，则该点误判为 非最低点，而它周围的点其实都比它高而不可能判定为最低点，于是这个最低点被丢失
                                    //if(neigVertP[2] < (centerVertP[2] ) )则最低面处的点都会被判定为最低点 ？？？？？？这个问题需要后续解决
                                    //if(neigVertP[2] < (centerVertP[2] + 1e-4) ) //对于面片很密集的情况下，1e-3值可能不够，1e-4 差不多  有点落在中心点下方，那么中心点就不是局部最低点
                                    if(neigVertP[2] < (centerVertP[2]) ) //(centerVertP[2]+ 1e-4)
                                    {
                                        isLowestVert = false;
                                        interrupLowestFindVert = fvTemp;
                                        interrupNeighborFindLoopIndex = i;
                                        //break;
                                    }
                                    sumVeritcalDis += std::abs(neigVertP[2] - centerVertP[2]);
                                    NeighborVertNum++;
                                }

                                if(!smallBallGrowEnd && ((dis < neighborSearchRSmall && i > 0) || (i==0) ) )
                                {
                                    //这是欧式距离，不是模型表面距离，存在这种特俗情况： 一开始dis < neighborSearchRSmall，然后 再膨胀为 dis > neighborSearchRSmall ,再模型表面继续生长又得到 dis < neighborSearchRSmall
                                    //检测小范围内是不是最低点，需要 i==0，因为可能一领域的所有点都在 neighborSearchRSmall 外，当然也可能周围点分布不均匀，一部分一领域点在neighborSearchRSmall外，同时有多领域点在 neighborSearchRSmall 内
                                    if(neigVertP[2] < (centerVertP[2]) ) //(centerVertP[2]+ 1e-4)
                                    {
                                        isLowestVertSmall = false; //大球范围内周围生长不是最低，小球范围内同理也可能不是最低，不过可以通过调参将小球范围缩小到足够小，那么基本上小球范围就必定会是最低，否则大球范围内很早时的生长过程就可判定为不是最低点了。
                                    }
                                    float dis =  neigVertP[2] - centerVertP[2] ;
                                    sumVeritcalDisSmall += std::abs(neigVertP[2] - centerVertP[2]);
                                    NeighborVertNumSmall++;
                                    if(maxVeritcalDisSmall < dis)
                                    {
                                        maxVeritcalDisSmall = dis;
                                    }
                                }
                                else
                                {
                                    smallBallGrowEnd = true;
                                }

                                if(!isLowestVert)
                                {
                                    break;
                                }


                            }
                        }
                        if(!isLowestVert)
                            break;

                    }
                }
                if(!isLowestVert)
                    break;
            }
            if(!isLowestVert)
            {
                break;
            }
            if(i>0) //局部最低点扩增超出了面积范围，则继续作为最低点，结束判断
            {
                if(neighborArea > TreeSupportConfigHelper::treeSupportConfig._neighborSearchArea) //中心点周围领域面积超出要求范围，那么不用再扩增，这个就是最低点
                {
                    isLowestVert = true;
                    break;
                }
            }
            //找出水平方向生长，直到无法再生长，最后再判断向前是否就是下降到阈值以下的点，如果出现这类点，那么这个当前的vert就不是最低点，因为附近有区域能支撑住这个vert
            //运行到此处时，isLowestVert==true,当前领域生长暂时仍旧为 最低点，退出外层for 循环时，只需要判断引起不是最低点的那个点是否和这个水平生长的探测外层点是否构成相邻关系
            //构成了相邻关系则当前的 vert能被探测到的更低点所支撑，否则不能被探测到的最低点所支撑
            {
                std::set<OpenMesh::VertexHandle> nextHorizontalGrowVertSetTemp;
                for(auto& vertNeighTemp:nextNeighborVertSetTemp)
                {
                    OpenMesh::Vec3d vertNeighTempP = mesh.point(vertNeighTemp);
                    if(std::abs(vertNeighTempP[2]-centerVertP[2]) < 1e-2)//1e-2   上下浮动一点点作为接近水平的判断标准
                    {
                        for(auto& preHorizontalVertTemp:horizontalGrowVertSet)
                        {
                            for(const auto& hfTemp:mesh.voh_range(preHorizontalVertTemp))
                            {
                                OpenMesh::VertexHandle toVert = mesh.to_vertex_handle(hfTemp);
                                if(toVert==vertNeighTemp) //上一个水平扩散圈与下一个领域中的 vertNeighTemp点构成水平扩散关系
                                {
                                    nextHorizontalGrowVertSetTemp.insert(vertNeighTemp);
                                    allHorizontalGrowVertSet.insert(vertNeighTemp);
                                }
                            }
                        }
                    }
                }
                horizontalGrowVertSet = nextHorizontalGrowVertSetTemp;
                horizontalGrowVertSetV.push_back(std::move(nextHorizontalGrowVertSetTemp));
            }
            nextNeighborVertSet = nextNeighborVertSetTemp;
            nextNeighborVertSetTempVec.push_back(nextNeighborVertSetTemp);
        }
#ifdef NEED_MODELOUT
        if(isTest)
        {
            std::vector<QVector3D> lowestPointVec;
            lowestPointVec.emplace_back(centerVertP[0],centerVertP[1],centerVertP[2]);
            QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_aroundPointCenter.obj";
            MeshCommonArg::writePoints( lowestPointVec,path.toStdString());
            for(int k=0;k<nextNeighborVertSetTempVec.size();k++)
            {
                std::vector<QVector3D> lowestPointVec;
                for(auto& vertTemp:nextNeighborVertSetTempVec[k])
                {
                    OpenMesh::Vec3d point = mesh.point(vertTemp);
                    lowestPointVec.emplace_back(point[0],point[1],point[2]);
                }
                QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_aroundPoint"+QString::number(k)+   ".obj";
                MeshCommonArg::writePoints( lowestPointVec,path.toStdString());
            }

        }
#endif
        bool  isLowestVertGetSupport = false;
        if(!isLowestVert && isLowestVertSmall)
        {
            // 大球体范围不是最低点，小球体范围是最低点，这时再检测这个最低点是否能被周围更低区域支撑，从而排除这种极小范围的最低点。
            {
                OpenMesh::Vec3d interrupLowestFindVertP = mesh.point(interrupLowestFindVert);

                for(auto& preHorizontalVertTemp:horizontalGrowVertSet)
                {
                    for(const auto& hfTemp:mesh.voh_range(preHorizontalVertTemp))
                    {
                        OpenMesh::VertexHandle toVert = mesh.to_vertex_handle(hfTemp);
                        if(toVert==interrupLowestFindVert) //上一个水平扩散圈与interrupLowestFindVert 点构成领接关系
                        {
                            //这种情况确定 当前被检测的中心vert 不是最低点,因为受到了被探测到的更低点的支撑效果
                            isLowestVertGetSupport = true;
                        }
                    }
                }
                if(!isLowestVertGetSupport)
                {
                    //继续水平方向生长，尝试寻找能支撑住 vertp 的更低点
                    bool isLowestVertGetSupportFindNew = false;
                    for(int i=(interrupNeighborFindLoopIndex+1); i<neighborNum;i++)
                    {
                        std::set<OpenMesh::VertexHandle> nextHorizontalGrowVertSetTemp;
                        for(auto& vertSeedTemp:horizontalGrowVertSet)//最外层的水平方向生长边缘的点
                        {
                            OpenMesh::Vec3d vertSeedTempP = mesh.point(vertSeedTemp);
                            double disTemp = Math3DHelper::distance(vertSeedTempP,centerVertP);
                            if(disTemp > 2.f)//距离中心点太远了，可以不用再继续生长了
                            {

                            }
                            else
                            {
                                for(const auto& vertRangeTemp:mesh.vv_range(vertSeedTemp))
                                {
                                    if(allHorizontalGrowVertSet.find(vertRangeTemp)!=allHorizontalGrowVertSet.end())
                                    {
                                        continue;
                                    }
                                    else
                                    {
                                        OpenMesh::Vec3d vertRangeTempP = mesh.point(vertRangeTemp);
                                        if(std::abs(vertRangeTempP[2]-centerVertP[2]) < 1e-2)
                                        {
                                            nextHorizontalGrowVertSetTemp.insert(vertRangeTemp);
                                            allHorizontalGrowVertSet.insert(vertRangeTemp);
                                        }
                                        else if(vertRangeTempP[2] < centerVertP[2])
                                        {
                                            // vertRangeTempP 能支撑住 当前的 centerVert,centerVert 不是最低点
                                            isLowestVertGetSupportFindNew = true;
                                            break;
                                        }
                                        else
                                        {
                                            // vertRangeTempP 在  centerVertP之上，停止这个种子点的继续扩张，不要纳入下一次的扩张边缘即可
                                        }
                                    }
                                }
                                if(isLowestVertGetSupportFindNew)
                                    break;

                            }
                        }
                        if(isLowestVertGetSupportFindNew)
                            break;
                        horizontalGrowVertSet = nextHorizontalGrowVertSetTemp; //下一次的扩张边缘,nextHorizontalGrowVertSetTemp 可以为空，则不会再继续扩张
                        if(nextHorizontalGrowVertSetTemp.size()>0)
                            horizontalGrowVertSetV.push_back(nextHorizontalGrowVertSetTemp);

                    }
                    if(isLowestVertGetSupportFindNew) //如果上述方法一直扩张，在水平方向扩张，扩张最大允许半径是 2.f，都没有找到一个更低点，那么这个centerVert点就是最低点
                    {
                        isLowestVertGetSupport = true;
                    }
                }

            }
        }
        //isLowestVertGetSupport 若为true,也就是 vert找到了附近能撑住自己的更低点，那肯定不是最低点。
        if( !isLowestVertGetSupport &&(isLowestVert || (!isLowestVert && isLowestVertSmall))) //不是局部最低，则遍历下一个点
        { //要么大范围内最低点，或者 小范围内可能是最低点，如果大范围不是最低点且小范围内如果周围点起伏严重则也是最低点
            //大范围不是最低点，小范围太平整没有起伏的区域会被判断成最低面，这个最低面要么悬空，要么非悬空被扩张过滤，悬空本来可以依赖最低点，但目前这种情况的最低点当前的逻辑会丢失，如何解决？？

            #pragma omp critical(noConcurrentArea)
            {
                supportVertTest.push_back(vert);
            }
            OpenMesh::Vec3d vertN = MeshCommonArg::calVertNormalByAvgAngle(mesh,vert);
            //if(vertN[2] < 0 ) //存在顶点平均法向向上的最低点，比如头发末端位置，一些尖端顶点的领域面片向上，一些向下，平均可能就向上。但探测的顶点本身就是取朝向下的面片进行探测，所以不会去取到一大片向上的面片区域中的凹陷点，不用担心这种情况
            {
                //局部最低面可以是cad软件绘制出来的最低点，可以做到与周围点的z轴坐标完全一样，这种情况也需要考虑，其上会有很多最低点，这时 sumVeritcalDis/NeighborVertNum 几乎可以认为就是 0，
                //这种情况得到的最低点在最地面上会有很多，若最低面大于最小面积阈值则最低点全部过滤，若最低面小于阈值，则悬空的则保留最低点（这种情况中的最低点保留一个即可，其他点去除），非悬空的则过滤最低点。
                //if((sumVeritcalDis/NeighborVertNum) > 1e-2) //？？？此处需要优化逻辑，过滤局部最低面中的误判为最低点的点,这个过滤方法并不完善，局部最低面中的某个点，它的周围点距离它的平均高度落差也可以小于 1e-2
                if(isLowestVert ||(!isLowestVert && isLowestVertSmall && (maxVeritcalDisSmall) > 1e-1))
                //if(isLowestVert ||(!isLowestVert && isLowestVertSmall && (sumVeritcalDisSmall/NeighborVertNumSmall) > 1e-3 ))
                { //要么是大范围下的最低点，要么大范围不是最低点但是小范围内有一定颠簸起伏的最低点
                    bool isFilter = false;
                    {
                        OpenMesh::Vec3d vertP = mesh.point(vert);
                        OpenMesh::Vec3d segDir(0,0,-1);
                        OpenMesh::Vec3d originalP = vertP + segDir*1e-3 ;
                        segDir.normalize();
                        bool isFront = false;
                        OpenMesh::Vec3d intersect_pt;
                        size_t intersect_id;
                        bool isHitTemp = collisionCheckHelpler->checkRayCollision(originalP,segDir, intersect_pt,intersect_id,isFront);
                        //射中模型内部，这种点不作为最低点，这会导致有些模型有缝隙的，射线刚好从缝隙射入模型内部，而射线的起点原本是局部最低点，如此最低点会丢失
                        //最好的逻辑是顶点周围面片朝内，或者朝外的几何关系判断。
                        if(isHitTemp && !isFront)
                            isFilter = true;
                        else if(isHitTemp)
                        {
                            float dis = Math3DHelper::distance(intersect_pt,vertP);//夹在缝隙中的最低点
                            if(dis < 1e-1)
                                isFilter = true;

                        }
                    }
                    if(!isFilter)
                    {
                        #pragma omp critical(noConcurrentArea)
                        {
                            supportVertVOut.push_back(vert);
                        }
                    }

                }

            }
        }
    }

    isStopTipSearch();
#ifdef NEED_LOG
    std::vector<QVector3D> lowestPointVec;
    for(auto& vertTemp:supportVertTest)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findTest.obj");
    std::vector<QVector3D> lowestPointVec2;
    for(int indexTemp=0;indexTemp <supportVertVOut.size();indexTemp++)
    {
        auto& vertTemp = supportVertVOut[indexTemp];
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec2.emplace_back(point[0],point[1],point[2]);
        std::vector<QVector3D> lowestPointVecTemp;
        lowestPointVecTemp.emplace_back(point[0],point[1],point[2]);
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findOut_"+QString::number(indexTemp)+".obj" ;
        MeshCommonArg::writePoints( lowestPointVecTemp,path.toStdString());
    }
    MeshCommonArg::writePoints( lowestPointVec2,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findOut.obj");
#endif
    return true;
}

bool TreeSupportSearchTip::findSupportLine(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV)
{
    std::set<OpenMesh::HalfedgeHandle> hfEdgeSet;
    std::set<OpenMesh::HalfedgeHandle> visitHfEdgeSet;
    for(auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& hfe:mesh.fh_range(face))
        {
            hfEdgeSet.insert(hfe);
        }
    }
    for(auto& face:supportFaceSet)
    {
        for(const auto& hfe:mesh.fh_range(face))
        {
            hfEdgeSet.insert(hfe);
        }
    }
    auto isSupportLowestLine = [&](OpenMesh::HalfedgeHandle hfeSeed)->bool{
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfeSeed);
        OpenMesh::FaceHandle oppositFace = mesh.face_handle(oppositHf);
        OpenMesh::Vec3d hfeDir = mesh.calc_edge_vector(hfeSeed).normalize();
        float lineDotValue = Math3DHelper::dotProduct(hfeDir,OpenMesh::Vec3d(0,0,-1) );
        if(std::abs(lineDotValue) > std::cos( Math3DHelper::angleToRadian(90-TreeSupportConfigHelper::treeSupportConfig._supportLineSlantingAngle)) ) //超出阈值不是支撑线
        {
            return false;
        }
        OpenMesh::FaceHandle hfeSeedFace = mesh.face_handle(hfeSeed);
        if(!hfeSeedFace.is_valid())
            return false; // 边界边不认为是局部最低线
        float seedArea = mesh.calc_face_area(hfeSeedFace);
        if(seedArea < 1e-2)
            return false;
        OpenMesh::Vec3d hfeSeedFaceNormal = mesh.calc_face_normal(hfeSeedFace);
        OpenMesh::Vec3d hfeCrossDown = Math3DHelper::crossProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1));

        if(Math3DHelper::dotProduct(hfeCrossDown,hfeDir) <= 1e-4 || !oppositFace.is_valid())//hfeSeed的面片位于该半边下方，或者 hfeSeed 是边界边，对于边界边直接避开，不作为支撑线
        {
            return false;
        }
        float seedOppositeArea = mesh.calc_face_area(oppositFace);
        if(seedOppositeArea < 1e-2) //有的面片是异常面片，没有面积，三点几乎共线的面片
            return false;
        OpenMesh::Vec3d oppositFaceNormal = mesh.calc_face_normal(oppositFace);

        OpenMesh::Vec3d oppositHfeCrossDown = Math3DHelper::crossProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1));
        if(Math3DHelper::dotProduct(oppositHfeCrossDown,hfeDir) >= -1e-4 )//hfeSeed的对向面片位于该半边下方
        {
            return false;
        }
        if(mesh.texture_index(hfeSeedFace)==UP_FACE_INDEX && mesh.texture_index(oppositFace)==UP_FACE_INDEX )
        {
            return false;
        }
        OpenMesh::Vec3d hfeCrossOpposite = Math3DHelper::crossProduct(hfeSeedFaceNormal,oppositFaceNormal);
        if(Math3DHelper::dotProduct(hfeCrossOpposite,hfeDir) < 0 )//两张纸片挨着，两个面片的正向在内侧，相对着，这种情况舍弃，需要两个正向背对着的面片
        {
            return false;
        }

        if(Math3DHelper::dotProduct(hfeSeedFaceNormal,oppositFaceNormal) > std::cos(Math3DHelper::angleToRadian(10)) ) //5 两个面夹角太小，接近平整展开的形态
        {
            return false;
        }
        if(Math3DHelper::dotProduct(hfeSeedFaceNormal,oppositFaceNormal) < std::cos(Math3DHelper::angleToRadian(172)) ) //两个近乎竖直的面片挨着，太薄了，这种情况直接认定为异常情况，即便加支撑也没法添加到这么薄的区域。
        {
            return false;
        }


        OpenMesh::Vec3d planeDir = Math3DHelper::crossProduct(Math3DHelper::crossProduct(hfeDir,OpenMesh::Vec3d(0,0,-1)) , hfeDir);
        planeDir = planeDir.normalize();
        if( std::abs(Math3DHelper::dotProduct(planeDir,hfeSeedFaceNormal) ) > std::cos( Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._supportFaceBesidelineSlantingAngle)) || std::abs(Math3DHelper::dotProduct(planeDir,oppositFaceNormal) ) > std::cos( Math3DHelper::angleToRadian(TreeSupportConfigHelper::treeSupportConfig._supportFaceBesidelineSlantingAngle))  ) //局部最低线两侧面片必须与顺着中间边的平面有一定的张角，否则认为不构成最低线
        {
            return false;
        }

        //有一个面片是接近水平的
        if(
            Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(10))
            )
        {
            return false;
        }
        if(
            ( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(10)) ))
        {
            return false;
        }
        /*
         if(( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) < std::cos(Math3DHelper::angleToRadian(85)) )
             && Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(5))
            )
         {
             return false;
         }
         if(Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) < std::cos(Math3DHelper::angleToRadian(85))
             && ( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(5)) ))
         {
              return false;
         }
*/

        return true;
    };
    auto setVisit = [&](OpenMesh::HalfedgeHandle hfe){
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfe);
        mesh.status(hfe).set_selected(true);
        visitHfEdgeSet.insert(hfe);
        mesh.status(oppositHf).set_selected(true);//不做 oppositFace.is_valid() && mesh.texture_index(oppositFace) != UP_FACE_INDEX 判断
        visitHfEdgeSet.insert(oppositHf);// 去除这种逻辑判断，对于边界半边，朝向上方的面片半边也去设置，只要其他地方不会对这类半边设置 select属性即可，这样做简化逻辑
    };
    //test
    /*
    for(auto& edge:hfEdgeSet)
    {
       bool isSupportLowestLine1 = isSupportLowestLine(edge);
       OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(edge);
        bool isSupportLowestLine2 = isSupportLowestLine(edge);
        if( isSupportLowestLine1 != isSupportLowestLine2 )
        {
                isSupportLowestLine1 = isSupportLowestLine1;
        }
        else
        {
             isSupportLowestLine1 = isSupportLowestLine1;
        }
    }
    */


    std::set<std::vector<OpenMesh::HalfedgeHandle>> supportEdgeVV;
    while(hfEdgeSet.size()>0)//此处可考虑改成并发
    {
        auto itr = hfEdgeSet.begin();
        OpenMesh::HalfedgeHandle hfeSeed = *itr;
        hfEdgeSet.erase(itr);
        if(mesh.status(hfeSeed).selected())
            continue;
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfeSeed);
        if(!isSupportLowestLine(hfeSeed))
        {
            setVisit(hfeSeed);
            continue;
        }
        else
        {
            isSupportLowestLine(hfeSeed);
        }
        //这条种子边两侧是 （UP_FACE_INDEX,MAX_DEGREE_DOWN_INDEX） 或者  （ MAX_DEGREE_DOWN_INDEX,MAX_DEGREE_DOWN_INDEX ）
        std::set<OpenMesh::HalfedgeHandle> childSeedSet;
        childSeedSet.insert(hfeSeed);
        supportEdgeVV.clear(); //一簇支撑线，一簇中有很多条支撑线，这些支撑线是联通的
        while(childSeedSet.size()>0)
        {
            auto itr = childSeedSet.begin();
            OpenMesh::HalfedgeHandle hfeChildSeed = *itr;
            childSeedSet.erase(itr);
            if(mesh.status(hfeChildSeed).selected())//有可能之前的探测出现环状，导致之前的子种子半边不再需要探测
                continue;
            OpenMesh::VertexHandle fromVert = mesh.from_vertex_handle(hfeChildSeed);
            for(const auto& hfTemp: mesh.voh_range(fromVert))//检测探测半边的起点的其他方向是否也符合探测条件
            {
                if(hfTemp == hfeChildSeed)
                    continue;
                if(mesh.status(hfTemp).selected())//不去重复探测
                    continue;
                if(isSupportLowestLine(hfTemp))
                {
                    isSupportLowestLine(hfTemp);
                    childSeedSet.insert(hfTemp); //这是要探测的种子的其他方向
                }
                else
                {
                    setVisit(hfTemp);
                }
            }
            std::vector<OpenMesh::HalfedgeHandle> searchLine;
            OpenMesh::HalfedgeHandle curHf = hfeChildSeed;
            OpenMesh::HalfedgeHandle nextHf = curHf;
            while(true)
            {
                searchLine.push_back(curHf);
                setVisit(curHf);
                OpenMesh::VertexHandle toVert = mesh.to_vertex_handle(curHf);
                int cnt = 0;
                for(const auto& hfTemp: mesh.voh_range(toVert)) //探测下一条边
                {
                    if(mesh.status(hfTemp).selected())//不去重复探测
                        continue;
                    if(hfTemp == mesh.opposite_halfedge_handle(curHf)) //探测到和自己的逆向边
                    {
                        mesh.status(hfTemp).set_selected(true);
                        visitHfEdgeSet.insert(hfTemp);
                        continue;
                    }
                    if(isSupportLowestLine(hfTemp))
                    {
                        isSupportLowestLine(hfTemp);
                        if(cnt==0)
                        {
                            nextHf = hfTemp; //下一次的探测
                            cnt++;
                        }
                        else
                        {
                            childSeedSet.insert(hfTemp); //探测到分叉口，作为下次路线探测的子种子
                        }
                    }
                    else
                    {
                        setVisit(hfTemp);
                    }

                }
                if(cnt==0) //当前次的探测结束，没有探测到有效的下一条半边
                {
                    break;
                }
                else
                {
                    curHf = nextHf;

                }

            }
            supportEdgeVV.insert(searchLine); //探测到的一条线
        }
        if(supportEdgeVV.size()>0)
            supportEdgeVVV.push_back(supportEdgeVV);
    }
    for(auto& hfe:visitHfEdgeSet)
    {
        mesh.status(hfe).set_selected(false);
    }

    return true;
}

bool TreeSupportSearchTip::findSupportLineFast(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV)
{
    //start_timer();
    //std::unordered_set<OpenMesh::HalfedgeHandle> allHfEdgeSet; //比 std::set稍微快一点点，几乎忽略不计，比如一千万个元素快100毫秒
    std::unordered_set<OpenMesh::HalfedgeHandle> visitHfEdgeSet;
    std::vector<OpenMesh::HalfedgeHandle> allHfEdgeVec;
    for(auto& face:bigDegreeDownFaceSet)
    {
        for(const auto& hfe:mesh.fh_range(face))
        {
            //allHfEdgeSet.insert(hfe);
            allHfEdgeVec.push_back(hfe);
        }
    }
    for(auto& face:supportFaceSet)
    {
        for(const auto& hfe:mesh.fh_range(face))
        {
            //allHfEdgeSet.insert(hfe);
            allHfEdgeVec.push_back(hfe);
        }
    }
    for(auto& face:lowestFaceSet)
    {
        for(const auto& hfe:mesh.fh_range(face))
        {
            //allHfEdgeSet.insert(hfe);
            allHfEdgeVec.push_back(hfe);
        }
    }

    //for(auto& hf:allHfEdgeSet)
    {
       // allHfEdgeVec.push_back(hf);
    }
    //修改这个函数，即便是调整很多判断退出的顺序应该也可以减少很多不必要的计算，速度可以提升
    auto isSupportLowestLine = [&](OpenMesh::HalfedgeHandle hfeSeed)->bool{
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfeSeed);
        OpenMesh::FaceHandle oppositFace = mesh.face_handle(oppositHf);
        OpenMesh::Vec3d hfeDir = mesh.calc_edge_vector(hfeSeed).normalize();
        float lineDotValue = Math3DHelper::dotProduct(hfeDir,OpenMesh::Vec3d(0,0,-1) );
        if(std::abs(lineDotValue) > std::cos( Math3DHelper::angleToRadian(90-TreeSupportConfigHelper::treeSupportConfig._supportLineSlantingAngle)) ) //超出阈值不是支撑线
        {
            return false;
        }
        OpenMesh::FaceHandle hfeSeedFace = mesh.face_handle(hfeSeed);
        if(!hfeSeedFace.is_valid())
            return false; // 边界边不认为是局部最低线
        float seedArea = mesh.calc_face_area(hfeSeedFace);
        if(seedArea < 1e-2)
            return false;
        OpenMesh::Vec3d hfeSeedFaceNormal = mesh.calc_face_normal(hfeSeedFace);
        OpenMesh::Vec3d hfeCrossDown = Math3DHelper::crossProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1));

        if(Math3DHelper::dotProduct(hfeCrossDown,hfeDir) <= 1e-4 || !oppositFace.is_valid())//hfeSeed的面片位于该半边下方，或者 hfeSeed 是边界边，对于边界边直接避开，不作为支撑线
        {
            return false;
        }
        float seedOppositeArea = mesh.calc_face_area(oppositFace);
        if(seedOppositeArea < 1e-2) //有的面片是异常面片，没有面积，三点几乎共线的面片
            return false;
        OpenMesh::Vec3d oppositFaceNormal = mesh.calc_face_normal(oppositFace);

        OpenMesh::Vec3d oppositHfeCrossDown = Math3DHelper::crossProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1));
        if(Math3DHelper::dotProduct(oppositHfeCrossDown,hfeDir) >= -1e-4 )//hfeSeed的对向面片位于该半边下方
        {
            return false;
        }
        if(mesh.texture_index(hfeSeedFace)==UP_FACE_INDEX && mesh.texture_index(oppositFace)==UP_FACE_INDEX )
        {
            return false;
        }
        OpenMesh::Vec3d hfeCrossOpposite = Math3DHelper::crossProduct(hfeSeedFaceNormal,oppositFaceNormal);
        if(Math3DHelper::dotProduct(hfeCrossOpposite,hfeDir) < 0 )//两张纸片挨着，两个面片的正向在内侧，相对着，这种情况舍弃，需要两个正向背对着的面片
        {            return false;
        }

        if(Math3DHelper::dotProduct(hfeSeedFaceNormal,oppositFaceNormal) > std::cos(Math3DHelper::angleToRadian(10)) ) //5 两个面夹角太小，接近平整展开的形态
        {
            return false;
        }
        if(Math3DHelper::dotProduct(hfeSeedFaceNormal,oppositFaceNormal) < std::cos(Math3DHelper::angleToRadian(172)) ) //两个近乎竖直的面片挨着，太薄了，这种情况直接认定为异常情况，即便加支撑也没法添加到这么薄的区域。
        {
            return false;
        }


        OpenMesh::Vec3d planeDir = Math3DHelper::crossProduct(Math3DHelper::crossProduct(hfeDir,OpenMesh::Vec3d(0,0,-1)) , hfeDir);
        planeDir = planeDir.normalize(); //_supportFaceBesidelineSlantingAngle 原先的值是 10 度。
        if( std::abs(Math3DHelper::dotProduct(planeDir,hfeSeedFaceNormal) ) > std::cos( Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._supportFaceBesidelineSlantingAngle)) || std::abs(Math3DHelper::dotProduct(planeDir,oppositFaceNormal) ) > std::cos( Math3DHelper::angleToRadian(TreeSupportConfigHelper::treeSupportConfig._supportFaceBesidelineSlantingAngle))  ) //局部最低线两侧面片必须与顺着中间边的平面有一定的张角，否则认为不构成最低线
        {
            return false;
        }

        //有一个面片是接近水平的,这个接近水平的那个面片可能会是局部最低面，但最地面上的支撑点分布不一定沿着这条 正在判断的半边上，如果这条半边确实又是
        //最低线，那么这条半边就必须添加支撑点，否则会打印失败 ,这个需要自测，这会导致比较接近水平的平整的底座上会出现很多最低线。
        float angleHorizontalTemp = 3.f; //原先的值  10.f,改成 3 度，是因为出现过 test1_qinxie.stl 这个模型有接近水平的悬垂面，也可以认为是最低面，一侧是最低线，面的水平倾斜大概5度。
        if(
            Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(angleHorizontalTemp))
            )
        {
            return false;
        }
        if(
            ( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(angleHorizontalTemp)) ))
        {
            return false;
        }
        /*
         if(( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) < std::cos(Math3DHelper::angleToRadian(85)) )
             && Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(5))
            )
         {
             return false;
         }
         if(Math3DHelper::dotProduct(oppositFaceNormal,OpenMesh::Vec3d(0,0,-1)) < std::cos(Math3DHelper::angleToRadian(85))
             && ( Math3DHelper::dotProduct(hfeSeedFaceNormal,OpenMesh::Vec3d(0,0,-1)) > std::cos(Math3DHelper::angleToRadian(5)) ))
         {
              return false;
         }
*/

        return true;
    };
    auto setVisit = [&](OpenMesh::HalfedgeHandle hfe){
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfe);
        mesh.status(hfe).set_selected(true);
        visitHfEdgeSet.insert(hfe);
        mesh.status(oppositHf).set_selected(true);//不做 oppositFace.is_valid() && mesh.texture_index(oppositFace) != UP_FACE_INDEX 判断
        visitHfEdgeSet.insert(oppositHf);// 去除这种逻辑判断，对于边界半边，朝向上方的面片半边也去设置，只要其他地方不会对这类半边设置 select属性即可，这样做简化逻辑
    };

    //end_timer("init allHfEdgeVec");
    std::set<OpenMesh::HalfedgeHandle> hfEdgeSet;
    #pragma omp parallel for num_threads(3) schedule(dynamic,10000)
    for(int i=0;i<allHfEdgeVec.size();i++) //花去 1.5 秒，时间主要消耗在这
    {
        if(m_processManegerPtr->isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {
            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }
        OpenMesh::HalfedgeHandle& hfe = allHfEdgeVec[i];
        if(!mesh.status(hfe).selected())
        {
            if(!isSupportLowestLine(hfe))
            {
                #pragma omp critical(noConcurrentArea)
                {
                    setVisit(hfe); //加锁
                }
            }
            else
            {
                #pragma omp critical(noConcurrentArea)
                {
                    hfEdgeSet.insert(hfe); //加锁
                }
            }
        }
    }

    isStopTipSearch();
    //end_timer("init hfEdgeSet");

    std::set<std::vector<OpenMesh::HalfedgeHandle>> supportEdgeVV;
    while(hfEdgeSet.size()>0)// 全部处理最低线,计算最低线 200ms
    {
        auto itr = hfEdgeSet.begin();
        OpenMesh::HalfedgeHandle hfeSeed = *itr;
        hfEdgeSet.erase(itr);
        if(mesh.status(hfeSeed).selected())
            continue;
        OpenMesh::HalfedgeHandle oppositHf = mesh.opposite_halfedge_handle(hfeSeed);

        //这条种子边两侧是 （UP_FACE_INDEX,MAX_DEGREE_DOWN_INDEX） 或者  （ MAX_DEGREE_DOWN_INDEX,MAX_DEGREE_DOWN_INDEX ）
        std::set<OpenMesh::HalfedgeHandle> childSeedSet;
        childSeedSet.insert(hfeSeed);
        supportEdgeVV.clear(); //一簇支撑线，一簇中有很多条支撑线，这些支撑线是联通的
        while(childSeedSet.size()>0)
        {
            auto itr = childSeedSet.begin();
            OpenMesh::HalfedgeHandle hfeChildSeed = *itr;
            childSeedSet.erase(itr);
            if(mesh.status(hfeChildSeed).selected())//有可能之前的探测出现环状，导致之前的子种子半边不再需要探测
                continue;
            OpenMesh::VertexHandle fromVert = mesh.from_vertex_handle(hfeChildSeed);
            for(const auto& hfTemp: mesh.voh_range(fromVert))//检测探测半边的起点的其他方向是否也符合探测条件
            {
                if(hfTemp == hfeChildSeed)
                    continue;
                if(mesh.status(hfTemp).selected())//不去重复探测
                    continue;
                if(isSupportLowestLine(hfTemp))
                {
                    childSeedSet.insert(hfTemp); //这是要探测的种子的其他方向
                }
                else
                {
                    setVisit(hfTemp);
                }
            }
            std::vector<OpenMesh::HalfedgeHandle> searchLine;
            OpenMesh::HalfedgeHandle curHf = hfeChildSeed;
            OpenMesh::HalfedgeHandle nextHf = curHf;
            while(true)
            {
                searchLine.push_back(curHf);
                setVisit(curHf);
                OpenMesh::VertexHandle toVert = mesh.to_vertex_handle(curHf);
                int cnt = 0;
                for(const auto& hfTemp: mesh.voh_range(toVert)) //探测下一条边
                {
                    if(mesh.status(hfTemp).selected())//不去重复探测
                        continue;
                    if(hfTemp == mesh.opposite_halfedge_handle(curHf)) //探测到和自己的逆向边
                    {
                        mesh.status(hfTemp).set_selected(true);
                        visitHfEdgeSet.insert(hfTemp);
                        continue;
                    }
                    if(isSupportLowestLine(hfTemp))
                    {
                        if(cnt==0)
                        {
                            nextHf = hfTemp; //下一次的探测
                            cnt++;
                        }
                        else
                        {
                            childSeedSet.insert(hfTemp); //探测到分叉口，作为下次路线探测的子种子
                        }
                    }
                    else
                    {
                        setVisit(hfTemp);
                    }

                }
                if(cnt==0) //当前次的探测结束，没有探测到有效的下一条半边
                {
                    break;
                }
                else
                {
                    curHf = nextHf;

                }

            }
            supportEdgeVV.insert(searchLine); //探测到的一条线 ,supportEdgeVV 存放四周蔓延的线
        }
        if(supportEdgeVV.size()>0)
            supportEdgeVVV.push_back(supportEdgeVV);
    }
    for(auto& hfe:visitHfEdgeSet)
    {
        mesh.status(hfe).set_selected(false);
    }

   // end_timer("cal lowest line");
    {
        //std::unordered_set<OpenMesh::HalfedgeHandle>().swap(allHfEdgeSet);
    }
    {
        std::unordered_set<OpenMesh::HalfedgeHandle>().swap(visitHfEdgeSet); //305毫秒的释放时间

    }
    //end_timer("clear visitHfEdgeSet");
    {
        std::vector<OpenMesh::HalfedgeHandle>().swap(allHfEdgeVec); //25ms的释放时间，尽量少用 set，unorderset
    }
    //end_timer("clear allHfEdgeVec");
    //allHfEdgeSet.clear();
    //visitHfEdgeSet.clear();
    //allHfEdgeVec.clear();
    return true;
}
//不悬空则有那么些边的一侧是有力量支撑着它的
bool TreeSupportSearchTip::isLowestFaceAreaImpendency(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec)
{
    for(auto& line: boundaryLineResVec)
    {
        for(auto& hf:line)
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
            OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
            if(!opppositeFace.is_valid())
                continue;
            OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
            OpenMesh::VertexHandle thirdVert = mesh.to_vertex_handle(oppositeNextHf);
            OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(oppositeHf);
            OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(oppositeHf);
            OpenMesh::Vec3d thirdVertP = mesh.point(thirdVert);
            OpenMesh::Vec3d firstVertP = mesh.point(firstVert);
            OpenMesh::Vec3d secondVertP = mesh.point(secondVert);
            float d1 = (firstVertP[2]-thirdVertP[2]);
            float d2 = (secondVertP[2]-thirdVertP[2]);
            //if((firstVertP[2]-thirdVertP[2])>1e-2 && (secondVertP[2]-thirdVertP[2])>1e-2) //boundaryLineResVec 中有一条边的两个端点 高于 侧边第三点，说明该边对应的面片a的另一侧有更低洼的地方，所以 a 不是悬空的，旁边有支撑面片的
            if((firstVertP[2]-thirdVertP[2])>1e-5 && (secondVertP[2]-thirdVertP[2])>1e-5) //boundaryLineResVec 中有一条边的两个端点 高于 侧边第三点，说明该边对应的面片a的另一侧有更低洼的地方，所以 a 不是悬空的，旁边有支撑面片的
            {
                return false; //不是悬空最低面
            }
        }
    }
    return true;
}

//这个处理方法是否完全合理？ 哨岗手推车扶手位置，悬垂面被支撑面支撑，但支撑面又落在下方的悬垂面上，
//但因为这个支撑面最终肯定是能被支撑住的，所以照常扩张这条找到的特殊的非悬空线，
//扩张被减去的部分可能会损伤到支撑面下方的悬垂面的支撑添加，位置关系上分析是这样的，因为边缘线是向两侧扩张的，反向扩张的一侧有可能穿过下方的支撑面再渗入到支撑面的下方的悬垂面中。
//如何朝一侧而不是两侧扩张得到被减去的区域？？
bool TreeSupportSearchTip::getSupportFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec, int& outsideBoundaryIndexOut, std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVecOut,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut)
{
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryResVec;
    std::vector<OpenMesh::HalfedgeHandle> noImdepencyBoundaryLine;

    int outsideLineIndex = -1;
    int len = -1;
    float outsideBoudaryLen = 0;
    for(int i=0; i< boundaryLineResVec.size();i++) //只对最外层边缘做扩张过滤
    {
        int hfNum = boundaryLineResVec[i].size();
        if( hfNum > len)
        {
            len = hfNum;
            outsideLineIndex = i;
        }
    }
    outsideBoundaryIndexOut = outsideLineIndex;
    auto& line = boundaryLineResVec[outsideLineIndex]; //对悬垂区域的外围做这个缩进处理即可，内部可能会有一些小的碎洞，碎洞中的面片是非悬垂面片，无需做缩进

    //for(auto& line: boundaryLineResVec)
    {
        bool lineStart = false;
        for(auto& hf:line)
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
            OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
            if(!opppositeFace.is_valid()) //此处逻辑没处理好？？？
            {
                if(lineStart) //延续这条之前就判定为非悬空的线
                {
                    noImdepencyBoundaryLine.push_back(hf);
                }
                continue;
            }
            OpenMesh::HalfedgeHandle nextHf = mesh.next_halfedge_handle(hf);
            OpenMesh::VertexHandle thirdVert= mesh.to_vertex_handle(nextHf);
            OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(hf);
            OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(hf);

            OpenMesh::Vec3d firstVertP = mesh.point(firstVert);
            OpenMesh::Vec3d secondVertP = mesh.point(secondVert);
            OpenMesh::Vec3d thirdVertP = mesh.point(thirdVert);
            OpenMesh::FaceHandle supportFace = mesh.face_handle(hf);
            OpenMesh::Vec3d faceNormal = mesh.calc_face_normal(supportFace);

            OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
            OpenMesh::VertexHandle oppositeThirdVert = mesh.to_vertex_handle(oppositeNextHf);

            OpenMesh::Vec3d hfDir = secondVertP - firstVertP;
            OpenMesh::Vec3d hfH = Math3DHelper::crossProduct(faceNormal,hfDir);
            hfH.normalize();

            OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
            OpenMesh::Vec3d oppositeHfDir = -hfDir;
            OpenMesh::Vec3d oppositeHfH = Math3DHelper::crossProduct(oppositeFaceNormal,oppositeHfDir);
            oppositeHfH.normalize();
            OpenMesh::Vec3d vericalDowm(0,0,-1);

            float upDownFlag = Math3DHelper::dotProduct(hfH,vericalDowm);//upDownFlag<0 悬垂面片在上方
            float oppositeUpDownFlag = Math3DHelper::dotProduct(oppositeHfH,vericalDowm); //oppositeUpDownFlag>0 支撑面片在下方




            /*
            OpenMesh::Vec3d dir = thirdVertP - firstVertP;

            float upDownFlag = Math3DHelper::dotProduct(dir,faceNormal);
            if(upDownFlag > 0) // 邻接面对当前面支撑关系 上满足的第一个要求
            */
            if(oppositeUpDownFlag>0 && upDownFlag<0)
            {
                OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
                float dotValue = Math3DHelper::dotProduct(faceNormal,oppositeFaceNormal);
                float valueTemp = std::cos(Math3DHelper::angleToRadian(80));
                if(dotValue > 0)// && dotValue < valueTemp) // opppositeFace 对 face 起到了支撑作用，hf 是非悬空的边
                //if(dotValue > valueTemp)
                {
                    //不是悬空最低面
                    if(!lineStart)
                    {
                        lineStart = true;
                    }
                    noImdepencyBoundaryLine.push_back(hf); //hf是支撑边

                }
                else
                {
                    if(lineStart)//遍历到的hf不属于支撑线
                    {
                        noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                        noImdepencyBoundaryLine.clear();
                        lineStart = false;
                    }
                }
            }
            else
            {
                if(lineStart)//遍历到的hf不属于支撑线
                {
                    noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                    noImdepencyBoundaryLine.clear();
                    lineStart = false;
                }
            }
        }
        if(lineStart) //line的最后一段查找到的支撑线noImdepencyBoundaryLine 可能没有加入到 noImdepencyboundaryResVecOut
        {
            noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
            noImdepencyBoundaryLine.clear();
            lineStart = false;
        }

    }

    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyCloseLineResVec;
    for(auto& line: noImdepencyboundaryResVecOut)
    {
        std::vector<OpenMesh::HalfedgeHandle> oppositeNoImdepencyLine;
         //采用开放曲线，不适用闭合曲线，开放曲线单侧扩张

        for(auto& hf:line)
        {
            if(!mesh.is_boundary(hf))
            {
                OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
                OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
                OpenMesh::HalfedgeHandle oppositeNNHf = mesh.next_halfedge_handle(oppositeNextHf);
                oppositeNoImdepencyLine.push_back(oppositeNextHf);
                oppositeNoImdepencyLine.push_back(oppositeNNHf);
            }
            else
            {
                oppositeNoImdepencyLine.push_back(hf);

            }
        }

        for(int i=0; i<line.size();i++)
        {
           // oppositeNoImdepencyLine.push_back(line[i]);
        }
        for(int i=line.size()-1;i>=0;i--)
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(line[i]);
            oppositeNoImdepencyLine.push_back(oppositeHf);
        }
        oppositeNoImdepencyCloseLineResVecOut.push_back(oppositeNoImdepencyLine);
    }
    return true;
}
//自支撐沿着模型表面去判断是否能自支撑，会涉及到误差。
bool TreeSupportSearchTip::isDowmSupportFace(MyMesh& mesh,OpenMesh::FaceHandle upFace,OpenMesh::HalfedgeHandle upFaceHf)
{
    OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(upFaceHf);
    OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
    if(!opppositeFace.is_valid())
        return false;
    OpenMesh::HalfedgeHandle nextHf = mesh.next_halfedge_handle(upFaceHf);
    OpenMesh::VertexHandle thirdVert= mesh.to_vertex_handle(nextHf);
    OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(upFaceHf);
    OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(upFaceHf);

    OpenMesh::Vec3d firstVertP = mesh.point(firstVert);
    OpenMesh::Vec3d secondVertP = mesh.point(secondVert);
    OpenMesh::Vec3d thirdVertP = mesh.point(thirdVert);
    OpenMesh::FaceHandle supportFace = mesh.face_handle(upFaceHf);//悬垂区域的面片
    OpenMesh::Vec3d faceNormal = mesh.calc_face_normal(supportFace);

    OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
    OpenMesh::VertexHandle oppositeThirdVert = mesh.to_vertex_handle(oppositeNextHf);

    OpenMesh::Vec3d hfDir = secondVertP - firstVertP;
    OpenMesh::Vec3d hfH = Math3DHelper::crossProduct(faceNormal,hfDir);
    hfH.normalize();

    OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
    OpenMesh::Vec3d oppositeHfDir = -hfDir;
    OpenMesh::Vec3d oppositeHfH = Math3DHelper::crossProduct(oppositeFaceNormal,oppositeHfDir);
    oppositeHfH.normalize();
    OpenMesh::Vec3d vericalDowm(0,0,-1);

    float upDownFlag = Math3DHelper::dotProduct(hfH,vericalDowm);//upDownFlag<0 悬垂面片在上方
    float upDownFlagError = std::cos(Math3DHelper::angleToRadian(88)); //88 度就认为是水平
    float oppositeUpDownFlag = Math3DHelper::dotProduct(oppositeHfH,vericalDowm); //oppositeUpDownFlag>0 支撑面片在下方
    float oppositeUpDownFlagError = std::cos(Math3DHelper::angleToRadian(92)); // 92度的误差
    //if(oppositeUpDownFlag>oppositeUpDownFlagError && upDownFlag< upDownFlagError) // if(oppositeUpDownFlag>0 && upDownFlag< 0)
    if(oppositeUpDownFlag>0 && upDownFlag< 0)
    {
        OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
        float dotValue = Math3DHelper::dotProduct(faceNormal,oppositeFaceNormal);
        float valueTemp = std::cos(Math3DHelper::angleToRadian(80));
        float dotValueError = std::cos(Math3DHelper::angleToRadian(92));
        //if(dotValue > dotValueError) //if(dotValue > 0)
        if(dotValue > 0)
        {
            return true;
        }
    }
    return false;
}

bool TreeSupportSearchTip::getSupportAndLowestFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec, std::vector<int>& needFilterAllNoImpencyBoundarIndexVIn,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVecOut,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut, std::set<int>& insideNoImdepencyboundaryIndexSetOut)
{
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryResVec;
    std::vector<OpenMesh::HalfedgeHandle> noImdepencyBoundaryLine;

    int outsideLineIndex = -1;
    int len = -1;
    float outsideBoudaryLen = 0;
    if(boundaryLineResVec.size() <1)
        return true;

    //auto& line = boundaryLineResVec[outsideLineIndex]; //对悬垂区域的外围做这个缩进处理即可，内部可能会有一些小的碎洞，碎洞中的面片是非悬垂面片，无需做缩进
    for(int lineIndex=0;lineIndex< boundaryLineResVec.size();lineIndex++) //对所有边缘线都做这种支撑线的检测，以前是只寻找最外层的边缘线，但对于空心的悬垂区域不合理
    {
        if(std::find(needFilterAllNoImpencyBoundarIndexVIn.begin(),needFilterAllNoImpencyBoundarIndexVIn.end(),lineIndex) != needFilterAllNoImpencyBoundarIndexVIn.end())
        {
            continue; //这种碎片式的中空区域的边缘线上的所有自支撑线都不需要寻找，全部过滤
        }
        auto& line = boundaryLineResVec[lineIndex];
        {
            bool lineStart = false;
            for(auto& hf:line)
            {
                OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
                OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
                if(!opppositeFace.is_valid()) //修改为 中断这种边界线
                {
                    if(lineStart) //延续这条之前就判定为非悬空的线
                    {
                        //noImdepencyBoundaryLine.push_back(hf);
                        noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                        noImdepencyBoundaryLine.clear();
                        lineStart = false;
                        if(lineIndex>0) //
                            insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
                    }
                    continue;
                }
                OpenMesh::HalfedgeHandle nextHf = mesh.next_halfedge_handle(hf);
                OpenMesh::VertexHandle thirdVert= mesh.to_vertex_handle(nextHf);
                OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(hf);
                OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(hf);

                OpenMesh::Vec3d firstVertP = mesh.point(firstVert);
                OpenMesh::Vec3d secondVertP = mesh.point(secondVert);
                OpenMesh::Vec3d thirdVertP = mesh.point(thirdVert);
                OpenMesh::FaceHandle supportFace = mesh.face_handle(hf);//悬垂区域的面片
                OpenMesh::Vec3d faceNormal = mesh.calc_face_normal(supportFace);

                OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
                OpenMesh::VertexHandle oppositeThirdVert = mesh.to_vertex_handle(oppositeNextHf);
                OpenMesh::Vec3d oppositeThirdVertP = mesh.point(oppositeThirdVert);

                OpenMesh::Vec3d hfDir = secondVertP - firstVertP;
                OpenMesh::Vec3d hfH = Math3DHelper::crossProduct(faceNormal,hfDir);
                hfH.normalize();

                OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
                OpenMesh::Vec3d oppositeHfDir = -hfDir;
                OpenMesh::Vec3d oppositeHfH = Math3DHelper::crossProduct(oppositeFaceNormal,oppositeHfDir);
                oppositeHfH.normalize();
                OpenMesh::Vec3d vericalDowm(0,0,-1);

                float upDownFlag = Math3DHelper::dotProduct(hfH,vericalDowm);//upDownFlag<0 悬垂面片在上方， 两张面片沿着交线翻书一样翻开，面片内部逆时针，悬垂面在上方，hfH 是垂直面片交线的方向，该方向终止于 thirdVertP。
                float oppositeUpDownFlag = Math3DHelper::dotProduct(oppositeHfH,vericalDowm); //oppositeUpDownFlag>0 支撑面片在下方      oppositeHfH 该方向垂直交线，终止于 oppositeThirdVert
                bool isLowestFaceBoundary = false;
                if(Math3DHelper::dotProduct(faceNormal,vericalDowm) > std::cos(Math3DHelper::angleToRadian(5)) )
                {
                    isLowestFaceBoundary = true;
                }


                /*
                OpenMesh::Vec3d dir = thirdVertP - firstVertP;

                float upDownFlag = Math3DHelper::dotProduct(dir,faceNormal);
                if(upDownFlag > 0) // 邻接面对当前面支撑关系 上满足的第一个要求
                */
                if(isLowestFaceBoundary)//最低面边缘的自支撑线的获取
                {
                    if((firstVertP[2]-oppositeThirdVertP[2])>1e-6 && (secondVertP[2]-oppositeThirdVertP[2])>1e-6) //hf对应的面片受到了更低处的区域支撑，所以该线 hf 是非悬垂的 noImdepency
                    //if((firstVertP[2]-thirdVertP[2])>1e-2 && (secondVertP[2]-thirdVertP[2])>1e-2)
                    {
                         //不是悬空最低面
                        if(!lineStart)
                        {
                            lineStart = true;
                        }
                        noImdepencyBoundaryLine.push_back(hf); //此处可能是line 的最后一段，在for循环外需要补上加入到  noImdepencyOpenBoundaryResVecOut
                    }
                }
                else if(oppositeUpDownFlag>0 && upDownFlag<0) //oppositeUpDownFlag>0 保证了 opppositeFace不会超出到水平面上方，就在水平面下方摆动
                {
                    OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
                    float dotValue = Math3DHelper::dotProduct(faceNormal,oppositeFaceNormal);
                    float valueTemp = std::cos(Math3DHelper::angleToRadian(80));
                    if(true )//  || dotValue > 0 && dotValue < valueTemp) // opppositeFace 对 face 起到了支撑作用，hf 是非悬空的边
                    { //支撑简化过程中，body_2.stl 模型中头部位置的围巾紧贴头部，可以过滤头巾下的支撑，原理是：悬垂面的下方面片 opppositeFace 能撑住 supportFace 即可，
                        // opppositeFace只要在 supportFace的下方，至于夹角无所谓 ,所以修改为一定执行下述代码
                        //不是悬空最低面
                        if(!lineStart)
                        {
                            lineStart = true;
                        }
                        noImdepencyBoundaryLine.push_back(hf); //hf是支撑边

                    }
                    else
                    {
                        if(lineStart)//遍历到的hf不属于支撑线
                        {
                            noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                            noImdepencyBoundaryLine.clear();
                            lineStart = false;
                            if(lineIndex>0)
                                insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
                        }
                    }
                }
                else
                {
                    if(lineStart)//遍历到的hf不属于支撑线
                    {
                        noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                        noImdepencyBoundaryLine.clear();
                        lineStart = false;
                        if(lineIndex>0)
                            insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
                    }
                }
            }
            if(lineStart) //line的最后一段查找到的支撑线noImdepencyBoundaryLine 可能没有加入到 noImdepencyboundaryResVecOut
            {
                noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                noImdepencyBoundaryLine.clear();
                lineStart = false;
                if(lineIndex>0)
                    insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
            }

        }

    }

    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyCloseLineResVec;
    for(auto& line: noImdepencyboundaryResVecOut)
    {
        std::vector<OpenMesh::HalfedgeHandle> oppositeNoImdepencyLine;
        std::vector<OpenMesh::HalfedgeHandle> noImdepencyCloseLinePairFirst;
        std::vector<OpenMesh::HalfedgeHandle> noImdepencyCloseLinePairSecond;
            //采用开放曲线，不适用闭合曲线，开放曲线单侧扩张

        for(auto& hf:line)
        {
            if(!mesh.is_boundary(hf))
            {
                OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
                OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
                OpenMesh::HalfedgeHandle oppositeNNHf = mesh.next_halfedge_handle(oppositeNextHf);
                oppositeNoImdepencyLine.push_back(oppositeNextHf);
                oppositeNoImdepencyLine.push_back(oppositeNNHf);
            }
            else
            {
                oppositeNoImdepencyLine.push_back(hf);

            }
        }
        noImdepencyCloseLinePairFirst = oppositeNoImdepencyLine;

        for(int i=0; i<line.size();i++)
        {
            // oppositeNoImdepencyLine.push_back(line[i]);
        }
        for(int i=line.size()-1;i>=0;i--)
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(line[i]);
            oppositeNoImdepencyLine.push_back(oppositeHf);
            noImdepencyCloseLinePairSecond.push_back(oppositeHf);

        }
        oppositeNoImdepencyCloseLineResVecOut.push_back(oppositeNoImdepencyLine);
        noImdepencyCloseLinePairVecOut.emplace_back(noImdepencyCloseLinePairFirst,noImdepencyCloseLinePairSecond);

    }
    return true;
}

//boundaryLineResVec 是最外层的边缘在 0  序号位置
bool TreeSupportSearchTip::getSupportFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec, std::vector<int>& needFilterAllNoImpencyBoundarIndexVIn,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVecOut,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut, std::set<int>& insideNoImdepencyboundaryIndexSetOut)
{
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryResVec;
    std::vector<OpenMesh::HalfedgeHandle> noImdepencyBoundaryLine;

    int outsideLineIndex = -1;
    int len = -1;
    float outsideBoudaryLen = 0;
    if(boundaryLineResVec.size() <1)
        return true;

    //auto& line = boundaryLineResVec[outsideLineIndex]; //对悬垂区域的外围做这个缩进处理即可，内部可能会有一些小的碎洞，碎洞中的面片是非悬垂面片，无需做缩进
    for(int lineIndex=0;lineIndex< boundaryLineResVec.size();lineIndex++) //对所有边缘线都做这种支撑线的检测，以前是只寻找最外层的边缘线，但对于空心的悬垂区域不合理
    {
        if(std::find(needFilterAllNoImpencyBoundarIndexVIn.begin(),needFilterAllNoImpencyBoundarIndexVIn.end(),lineIndex) != needFilterAllNoImpencyBoundarIndexVIn.end())
        {
            continue; //这种碎片式的中空区域的边缘线上的所有自支撑线都不需要寻找，全部过滤
        }
        auto& line = boundaryLineResVec[lineIndex];
        {
            bool lineStart = false;
            for(auto& hf:line)
            {
                OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
                OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
                if(!opppositeFace.is_valid()) //修改为 中断这种边界线
                {
                    if(lineStart) //延续这条之前就判定为非悬空的线
                    {
                        //noImdepencyBoundaryLine.push_back(hf);
                        noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                        noImdepencyBoundaryLine.clear();
                        lineStart = false;
                        if(lineIndex>0) //
                            insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
                    }
                    continue;
                }
                OpenMesh::HalfedgeHandle nextHf = mesh.next_halfedge_handle(hf);
                OpenMesh::VertexHandle thirdVert= mesh.to_vertex_handle(nextHf);
                OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(hf);
                OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(hf);

                OpenMesh::Vec3d firstVertP = mesh.point(firstVert);
                OpenMesh::Vec3d secondVertP = mesh.point(secondVert);
                OpenMesh::Vec3d thirdVertP = mesh.point(thirdVert);
                OpenMesh::FaceHandle supportFace = mesh.face_handle(hf);//悬垂区域的面片
                OpenMesh::Vec3d faceNormal = mesh.calc_face_normal(supportFace);

                OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
                OpenMesh::VertexHandle oppositeThirdVert = mesh.to_vertex_handle(oppositeNextHf);

                OpenMesh::Vec3d hfDir = secondVertP - firstVertP;
                OpenMesh::Vec3d hfH = Math3DHelper::crossProduct(faceNormal,hfDir);
                hfH.normalize();

                OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
                OpenMesh::Vec3d oppositeHfDir = -hfDir;
                OpenMesh::Vec3d oppositeHfH = Math3DHelper::crossProduct(oppositeFaceNormal,oppositeHfDir);
                oppositeHfH.normalize();
                OpenMesh::Vec3d vericalDowm(0,0,-1);

                float upDownFlag = Math3DHelper::dotProduct(hfH,vericalDowm);//upDownFlag<0 悬垂面片在上方， 两张面片沿着交线翻书一样翻开，面片内部逆时针，悬垂面在上方，hfH 是垂直面片交线的方向，该方向终止于 thirdVertP。
                float oppositeUpDownFlag = Math3DHelper::dotProduct(oppositeHfH,vericalDowm); //oppositeUpDownFlag>0 支撑面片在下方      oppositeHfH 该方向垂直交线，终止于 oppositeThirdVert




                /*
                OpenMesh::Vec3d dir = thirdVertP - firstVertP;

                float upDownFlag = Math3DHelper::dotProduct(dir,faceNormal);
                if(upDownFlag > 0) // 邻接面对当前面支撑关系 上满足的第一个要求
                */
                if(oppositeUpDownFlag>0 && upDownFlag<0) //oppositeUpDownFlag>0 保证了 opppositeFace不会超出到水平面上方，就在水平面下方摆动
                {
                    OpenMesh::Vec3d oppositeFaceNormal = mesh.calc_face_normal(opppositeFace);
                    float dotValue = Math3DHelper::dotProduct(faceNormal,oppositeFaceNormal);
                    float valueTemp = std::cos(Math3DHelper::angleToRadian(80));
                    if(true || dotValue > 0)// && dotValue < valueTemp) // opppositeFace 对 face 起到了支撑作用，hf 是非悬空的边
                    { //支撑简化过程中，body_2.stl 模型中头部位置的围巾紧贴头部，可以过滤头巾下的支撑，原理是：悬垂面的下方面片 opppositeFace 能撑住 supportFace 即可，
                        // opppositeFace只要在 supportFace的下方，至于夹角无所谓
                        //不是悬空最低面
                        if(!lineStart)
                        {
                            lineStart = true;
                        }
                        noImdepencyBoundaryLine.push_back(hf); //hf是支撑边

                    }
                    else
                    {
                        if(lineStart)//遍历到的hf不属于支撑线
                        {
                            noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                            noImdepencyBoundaryLine.clear();
                            lineStart = false;
                            if(lineIndex>0)
                                insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
                        }
                    }
                }
                else
                {
                    if(lineStart)//遍历到的hf不属于支撑线
                    {
                        noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                        noImdepencyBoundaryLine.clear();
                        lineStart = false;
                        if(lineIndex>0)
                            insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
                    }
                }
            }
            if(lineStart) //line的最后一段查找到的支撑线noImdepencyBoundaryLine 可能没有加入到 noImdepencyboundaryResVecOut
            {
                noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                noImdepencyBoundaryLine.clear();
                lineStart = false;
                if(lineIndex>0)
                    insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyboundaryResVecOut.size()-1);
            }

        }

    }

    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyCloseLineResVec;
    for(auto& line: noImdepencyboundaryResVecOut)
    {
        std::vector<OpenMesh::HalfedgeHandle> oppositeNoImdepencyLine;
        std::vector<OpenMesh::HalfedgeHandle> noImdepencyCloseLinePairFirst;
        std::vector<OpenMesh::HalfedgeHandle> noImdepencyCloseLinePairSecond;
            //采用开放曲线，不适用闭合曲线，开放曲线单侧扩张

        for(auto& hf:line)
        {
            if(!mesh.is_boundary(hf))
            {
                OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
                OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
                OpenMesh::HalfedgeHandle oppositeNNHf = mesh.next_halfedge_handle(oppositeNextHf);
                oppositeNoImdepencyLine.push_back(oppositeNextHf);
                oppositeNoImdepencyLine.push_back(oppositeNNHf);
            }
            else
            {
                oppositeNoImdepencyLine.push_back(hf);

            }
        }
        noImdepencyCloseLinePairFirst = oppositeNoImdepencyLine;

        for(int i=0; i<line.size();i++)
        {
            // oppositeNoImdepencyLine.push_back(line[i]);
        }
        for(int i=line.size()-1;i>=0;i--)
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(line[i]);
            oppositeNoImdepencyLine.push_back(oppositeHf);
            noImdepencyCloseLinePairSecond.push_back(oppositeHf);

        }
        oppositeNoImdepencyCloseLineResVecOut.push_back(oppositeNoImdepencyLine);
        noImdepencyCloseLinePairVecOut.emplace_back(noImdepencyCloseLinePairFirst,noImdepencyCloseLinePairSecond);

    }
    return true;
}
//找出提供支撑力的边缘线，支持空心的最低面区域，不论支撑线落在空心区域内侧或者外侧都支持扩张过滤
//有没有必要对 noImdepencyBoundaryLine 线条长度进行阈值过滤？？？
bool TreeSupportSearchTip::getLowestFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenBoundaryResVecOut,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut, std::set<int>& insideNoImdepencyboundaryIndexSetOut )
{
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryResVec;
    std::vector<OpenMesh::HalfedgeHandle> noImdepencyBoundaryLine;
    for(int boundaryIndex=0;boundaryIndex< boundaryLineResVec.size();boundaryIndex++)
    {
        auto& line = boundaryLineResVec[boundaryIndex];
        bool lineStart = false;
        for(auto& hf:line)
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
            OpenMesh::FaceHandle opppositeFace = mesh.face_handle(oppositeHf);
            if(!opppositeFace.is_valid()) //边界线，终断一条线的查找
            {
                if(lineStart) //终断这条之前就判定为非悬空的线
                {
                    //noImdepencyBoundaryLine.push_back(hf); //边界线不会作为扩张线
                    noImdepencyOpenBoundaryResVecOut.push_back(noImdepencyBoundaryLine);
                    noImdepencyBoundaryLine.clear();
                    lineStart = false;
                    if(boundaryIndex>0)
                    {
                        insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyOpenBoundaryResVecOut.size()-1);
                    }
                }
                continue;
            }
            OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
            OpenMesh::VertexHandle thirdVert = mesh.to_vertex_handle(oppositeNextHf);
            OpenMesh::VertexHandle firstVert = mesh.from_vertex_handle(oppositeHf);
            OpenMesh::VertexHandle secondVert = mesh.to_vertex_handle(oppositeHf);
            OpenMesh::Vec3d thirdVertP = mesh.point(thirdVert);
            OpenMesh::Vec3d firstVertP = mesh.point(firstVert);
            OpenMesh::Vec3d secondVertP = mesh.point(secondVert);
            //可以取 1e-6, 原先写的是 1e-2, 精度改成 1e-6,因为bitshop5模型的
            if((firstVertP[2]-thirdVertP[2])>1e-6 && (secondVertP[2]-thirdVertP[2])>1e-6) //hf对应的面片受到了更低处的区域支撑，所以该线 hf 是非悬垂的 noImdepency
            //if((firstVertP[2]-thirdVertP[2])>1e-2 && (secondVertP[2]-thirdVertP[2])>1e-2)
            {
                 //不是悬空最低面
                if(!lineStart)
                {
                    lineStart = true;
                }
                noImdepencyBoundaryLine.push_back(hf); //此处可能是line 的最后一段，在for循环外需要补上加入到  noImdepencyOpenBoundaryResVecOut
            }
            else
            {
                if(lineStart)
                {
                    noImdepencyOpenBoundaryResVecOut.push_back(noImdepencyBoundaryLine);
                    noImdepencyBoundaryLine.clear();
                    lineStart = false;
                    if(boundaryIndex>0)
                    {
                        insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyOpenBoundaryResVecOut.size()-1);
                    }
                }
            }
        }
        if(lineStart) //line的最后一段查找可能没有加入到 noImdepencyOpenBoundaryResVecOut
        {
            noImdepencyOpenBoundaryResVecOut.push_back(noImdepencyBoundaryLine);
            noImdepencyBoundaryLine.clear();
            lineStart = false;
            if(boundaryIndex>0)
            {
                insideNoImdepencyboundaryIndexSetOut.insert(noImdepencyOpenBoundaryResVecOut.size()-1);
            }
        }
    }
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyCloseLineResVec;
    for(auto& line: noImdepencyOpenBoundaryResVecOut)
    {
        std::vector<OpenMesh::HalfedgeHandle> closeNoImdepencyLine;
        std::vector<OpenMesh::HalfedgeHandle> noImdepencyCloseLinePairFirst;
        std::vector<OpenMesh::HalfedgeHandle> noImdepencyCloseLinePairSecond;

        for(auto& hf:line)
        {
            //if(!mesh.is_boundary(hf)) //上述代码保证了边界边不会作为扩张过滤线
            {
                OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(hf);
                OpenMesh::HalfedgeHandle oppositeNextHf = mesh.next_halfedge_handle(oppositeHf);
                OpenMesh::HalfedgeHandle oppositeNNHf = mesh.next_halfedge_handle(oppositeNextHf);
                closeNoImdepencyLine.push_back(oppositeNextHf);
                closeNoImdepencyLine.push_back(oppositeNNHf);
            }
           // else
            {
              //  closeNoImdepencyLine.push_back(hf);

            }
        }
        noImdepencyCloseLinePairFirst = closeNoImdepencyLine;
        for(int i=line.size()-1;i>=0;i--)
        {
            OpenMesh::HalfedgeHandle oppositeHf = mesh.opposite_halfedge_handle(line[i]);
            closeNoImdepencyLine.push_back(oppositeHf);
            noImdepencyCloseLinePairSecond.push_back(oppositeHf);
        }
        noImdepencyCloseLineResVecOut.push_back(closeNoImdepencyLine);
        noImdepencyCloseLinePairVecOut.emplace_back(noImdepencyCloseLinePairFirst,noImdepencyCloseLinePairSecond);
    }
    return true;
}

bool TreeSupportSearchTip::findLowestFace(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV, std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetOut)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestFaceExpandOffset = curConfig.configNew.lowestFaceExpandOffset;
    constexpr float kScale = 1.0e6f;

    /*
    std::set<OpenMesh::FaceHandle> allLowstFaceSet;
    OpenMesh::Vec3d fn;
    OpenMesh::Vec3d verticalN(0,0,-1);
    float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._lowestFaceAngle ));
    for(auto& faceTemp:allSupportFaceSet)
    {
        OpenMesh::Vec3d fn = mesh.calc_face_normal(faceTemp);
        if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue)
        {
            allLowstFaceSet.insert(faceTemp);
        }
    }
*/
    std::set<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVS;
    seperatorFaces(mesh,LOWEST_FACE_INDEX,lowestFaceSet,supportLowestFaceVS);
    /*
    for(auto& area:supportLowestFaceVS)
    {
        supportLowestFaceVV.push_back(area);
    }
*/
    int faceAreaIndex = -1;
    std::vector<double> areaVec;
    for(auto& area:supportLowestFaceVS) //与后文做了重复计算，后期需要优化这段效率，减少重复计算
    {
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        areaVec.push_back(sumArea);
        /*
        bool isBelowAreaTooLong = false;
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        std::vector<int> needFilterAllNoImpencyBoundarIndexV;
        MeshCommonArg::getFaceAreaBoundary(mesh,area,boundaryLineResVec,needFilterAllNoImpencyBoundarIndexV);
        if(sumArea < curConfig.configNew._supportLowestFacesMinArea) //取最外层边缘线判断形状，长条形状的则不舍弃，当做普通最低面区域
        {
            isBelowAreaTooLong = MeshCommonArg::isCloseBoundaryTooLong(mesh,boundaryLineResVec[0],sumArea);
        }

        if(sumArea < curConfig.configNew._supportLowestFacesMinArea && !isBelowAreaTooLong) //小于最小面积，且非长条形
        */
        if(sumArea < curConfig.configNew._supportLowestFacesMinArea )
        {
            for(auto& faceTemp:area) //把低于最低面积区域被过滤的区域汇总
            {
                belowMinAreaLowestFaceSetOut.insert(faceTemp); // belowMinAreaLowestFaceSetOut很小面积的最低面区域在合并最低面和悬垂面的逻辑里面属于 悬垂区域最小值范畴
            }

        }
    }
    for(auto& area:supportLowestFaceVS)
    {

        {
            if(m_processManegerPtr->isNeedStop)
                continue;
            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }

        faceAreaIndex++;
        if(faceAreaIndex==1)
        {
            faceAreaIndex = faceAreaIndex;
        }


        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        std::vector<int> needFilterAllNoImpencyBoundarIndexV;
        MeshCommonArg::getFaceAreaBoundary(mesh,area,boundaryLineResVec,needFilterAllNoImpencyBoundarIndexV);//最低面区域的外围边缘线在 0 序号位置， supportArea 可能有洞，所以会有多条轮廓线
        bool isImpendency = isLowestFaceAreaImpendency(mesh,boundaryLineResVec); //是否悬空的性质
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        //  //尝试后，无法用最低面的形状去去除这种低于最小值的最低面区域，韶钢模型会多出很多细小支撑，最终继续沿用最小面积参数过滤的功能，考虑更合理的提升自支撑线稳定性的判断方法，判断出错则非稳定的判断为了稳定的，则可能带来支撑被过度过滤，比如丢失最低点
        /*
        bool isBelowAreaTooLong = false;
        if(sumArea < curConfig.configNew._supportLowestFacesMinArea)
        {
            isBelowAreaTooLong = MeshCommonArg::isCloseBoundaryTooLong(mesh,boundaryLineResVec[0],sumArea);
        }
        if(sumArea < curConfig.configNew._supportLowestFacesMinArea && !isBelowAreaTooLong)
        */
        if(sumArea < curConfig.configNew._supportLowestFacesMinArea )
        {
            //有一些很细小狭长的最低面，最低面边缘（若处于短的宽位置，而不是长位置）支撑线若是稳定的，那么目前逻辑会把整个最低面上的最低点过滤，但实际膨胀自支撑线又覆盖不到最低点位置，导致物理上需要保留的最低点被过滤掉了。
            //比如 spider_丢失最低点 模型背部盔甲位置
            //可以考虑 避开那种狭长的  最低面区域
            TreeSupportLib_ClipperLib::Paths remainAreaPaths;
            if(isImpendency)
            {
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({true,true,true,remainAreaPaths}); //此处最低面的悬空性质其实是待定的，取决于它的自支撑线是否会被过滤，若会过滤那么就是悬空的，因为存在一些不规则的自支撑线噪音产生干扰

            }
            else
            {
                //最低面是否悬空的的判断因为考虑到噪音干扰，可能导致本来是悬空的最低面被误判为非悬空的，但这个区域的面积又小于最低阈值，这样在后续的过滤最低点时会因为非悬空而去除上面的最低点，
                //如此就会引起这个区域没有支撑,要么改进是否悬空的判断方法，兼容噪音的处理，要么将最低面阈值设置很小很小，相当于去除这个参数的使用，这样也能避免这种bug.
                // supportLowestFaceVV.push_back(area);
                std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyBoundaryCloseLineResVec;
                std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryOpenResVec;
                std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVec;
                std::set<int> insideNoImdepencyboundaryIndexSet;
                getLowestFaceAreaNoImpendencyPartBoundary(mesh, boundaryLineResVec,noImdepencyboundaryOpenResVec,noImdepencyBoundaryCloseLineResVec,noImdepencyCloseLinePairVec,insideNoImdepencyboundaryIndexSet);

                //////////

                //这种向下蔓延，根据蔓延效果进行过滤自支撑线的处理方法因为支撑线实在太多，导致严重影响效率，这个方法可以用于处理最低面的情况，最低面的自支撑线相对会少很多。
                std::vector<int> validNoImdepencyOpenboundaryIndexV;
                //filterSelfSupportOpenContourForLowestFaceArea(mesh,noImdepencyboundaryOpenResVec,validNoImdepencyOpenboundaryIndexV);
                filterSelfSupportOpenContour(mesh,area,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetOut,noImdepencyboundaryOpenResVec,insideNoImdepencyboundaryIndexSet,validNoImdepencyOpenboundaryIndexV);

                std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryOpenResVecTemp;
                std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyBoundaryCloseLineResVecTemp;
                std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVecTemp;
                for(auto& index : validNoImdepencyOpenboundaryIndexV)
                {
                    noImdepencyboundaryOpenResVecTemp.push_back(noImdepencyboundaryOpenResVec[index]);
                    noImdepencyBoundaryCloseLineResVecTemp.push_back(noImdepencyBoundaryCloseLineResVec[index]);
                    noImdepencyCloseLinePairVecTemp.push_back(noImdepencyCloseLinePairVec[index]);
                }
                noImdepencyBoundaryCloseLineResVec = noImdepencyBoundaryCloseLineResVecTemp;
                noImdepencyboundaryOpenResVec = noImdepencyboundaryOpenResVecTemp;
                noImdepencyCloseLinePairVec = noImdepencyCloseLinePairVecTemp;
                if(noImdepencyboundaryOpenResVec.size() <1) //对最初误判为 非悬空做纠正，纠正为悬空
                {
                    supportLowestFaceVV.emplace_back(area);
                    supportLowestFaceDesV.push_back({true,true,true,remainAreaPaths}); //此处最低面的悬空性质其实是待定的，取决于它的自支撑线是否会被过滤，若会过滤那么就是悬空的，因为存在一些不规则的自支撑线噪音产生干扰
                }
                else
                {
                    supportLowestFaceVV.emplace_back(area);
                    supportLowestFaceDesV.push_back({true,false,true,remainAreaPaths}); //此处最低面的悬空性质其实是待定的，取决于它的自支撑线是否会被过滤，若会过滤那么就是悬空的，因为存在一些不规则的自支撑线噪音产生干扰

                }
            }

        }
        else //没有达到最低面面积的区域不处理，最多就是会在这个位置可能出现局部最低点，比如悬空的极小面积的局部最低面会被当作最低点处理
        {
            // supportLowestFaceVV.push_back(area);
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyBoundaryCloseLineResVec;
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryOpenResVec;
            std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVec;
            std::set<int> insideNoImdepencyboundaryIndexSet;
            getLowestFaceAreaNoImpendencyPartBoundary(mesh, boundaryLineResVec,noImdepencyboundaryOpenResVec,noImdepencyBoundaryCloseLineResVec,noImdepencyCloseLinePairVec,insideNoImdepencyboundaryIndexSet);


            //////////

            //这种向下蔓延，根据蔓延效果进行过滤自支撑线的处理方法因为支撑线实在太多，导致严重影响效率，这个方法可以用于处理最低面的情况，最低面的自支撑线相对会少很多。
            std::vector<int> validNoImdepencyOpenboundaryIndexV;
            //filterSelfSupportOpenContourForLowestFaceArea(mesh,noImdepencyboundaryOpenResVec,validNoImdepencyOpenboundaryIndexV);
            filterSelfSupportOpenContour(mesh,area,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetOut,noImdepencyboundaryOpenResVec,insideNoImdepencyboundaryIndexSet,validNoImdepencyOpenboundaryIndexV);

            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryOpenResVecTemp;
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyBoundaryCloseLineResVecTemp;
            std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVecTemp;
            for(auto& index : validNoImdepencyOpenboundaryIndexV)
            {
                noImdepencyboundaryOpenResVecTemp.push_back(noImdepencyboundaryOpenResVec[index]);
                noImdepencyBoundaryCloseLineResVecTemp.push_back(noImdepencyBoundaryCloseLineResVec[index]);
                noImdepencyCloseLinePairVecTemp.push_back(noImdepencyCloseLinePairVec[index]);
            }
            noImdepencyBoundaryCloseLineResVec = noImdepencyBoundaryCloseLineResVecTemp;
            noImdepencyboundaryOpenResVec = noImdepencyboundaryOpenResVecTemp;
            noImdepencyCloseLinePairVec = noImdepencyCloseLinePairVecTemp;

            ///

            int outsideBoundaryIndex;
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryResVec;
            //局部最低面的支撑线寻找使用悬垂面区域的支撑线寻找方式,暂时不用这种方法，自由女生中很多边缘的水平最低面上加上了支撑，不合理，需要继续找原因
            //getSupportFaceAreaNoImpendencyPartBoundary(mesh,boundaryLineResVec, outsideBoundaryIndex, noImdepencyboundaryResVec, noImdepencyBoundaryCloseLineResVec,noImdepencyCloseLinePairVec);



            //  偏置，边缘加强采样功能暂时关闭。
            std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
            for(auto& line:boundaryLineResVec)
            {
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                contourVec.push_back(std::move(contourTemp));
            }
            std::vector<std::vector<QVector3D>> noImdepencyPartOpenContourVec; //非悬垂部分的支撑线
            std::vector<bool> isLeftDirVec; //最低区域面片与 自支撑面片 构成的夹角 朝向 左侧标志，这决定了支撑线的扩张方向

            for(auto& line:noImdepencyboundaryOpenResVec)// 支撑线，没有补充为封闭的，单纯的支撑线
            {
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                noImdepencyPartOpenContourVec.push_back(std::move(contourTemp));
                isLeftDirVec.push_back(false);

            }
            std::vector<std::vector<QVector3D>> noImdepencyPartCloseContourVec; //非悬垂部分的支撑线的一领域封闭线
            /*
            for(auto& line:noImdepencyBoundaryCloseLineResVec)
            {
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                noImdepencyPartCloseContourVec.push_back(std::move(contourTemp));
            }*/
            for(auto& line:noImdepencyCloseLinePairVec) //解决支撑线一领域 落在 竖直区域上导致无法偏置的问题
            {
                std::vector<QVector3D> contourTempSecond;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line.second,contourTempSecond);
                std::vector<QVector3D> contourTempFirst;
                MeshCommonArg::convertHfeBoundary2ContourWithOffset(mesh,true,line.first,contourTempFirst);
                std::copy(contourTempFirst.begin(),contourTempFirst.end(),std::back_inserter(contourTempSecond));
                noImdepencyPartCloseContourVec.push_back(std::move(contourTempSecond));
            }



            std::vector<int> validContoursBIndexV;
            std::vector<std::vector<QVector3D>> contoursBInTemp;//无用参数
            filterNoImdepencyCurContour(contoursBInTemp,noImdepencyPartOpenContourVec,validContoursBIndexV );//过滤支撑线
            std::vector<std::vector<QVector3D>> validOppositeNoImdepencyCloseContourVec;
            std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec;
            std::vector<bool> validIsLeftDirVec; //这种方向机制作废，没必要的逻辑，数组中存入的全部会是 false
            for(int k=0;k<validContoursBIndexV.size();k++)
            {
                validNoImdepencyOpenContourVec.push_back(noImdepencyPartOpenContourVec[validContoursBIndexV[k]]);
                validIsLeftDirVec.push_back(isLeftDirVec[validContoursBIndexV[k]]);

            }
            for(int k=0;k<validContoursBIndexV.size();k++)
            {
                validOppositeNoImdepencyCloseContourVec.push_back(noImdepencyPartCloseContourVec[validContoursBIndexV[k]]);
            }
            for(auto& lineTemp:validNoImdepencyOpenContourVec)
            {
                if(lineTemp.size() > 2)
                {
                    auto& pLast = lineTemp[lineTemp.size()-1];
                    auto& pLastPre = lineTemp[lineTemp.size()-2];
                    QVector3D dirTemp = pLast - pLastPre;
                    dirTemp.normalized();

                    auto& p0 = lineTemp[0];
                    if(Math3DHelper::distance(pLast,p0) < 1e-5 ) //认为是首末两个点重合，这种情况会导致后续的单侧扩张异常，需要避免这种闭环曲线的单侧扩张
                    {
                        pLast -= dirTemp*1e-5;
                    }
                }
            }

            //validNoImdepencyOpenContourVec = noImdepencyPartOpenContourVec;
            //validOppositeNoImdepencyCloseContourVec = noImdepencyPartCloseContourVec;
            //这段数据在支持多脚本参数时可以避开重复计算，后期需要做调整,另外只需要计算入最外层边缘的区域数据，这个需要做调整
            if(m_LowestFaceAreaToNoDepencyBoundaryMap.find(faceAreaIndex) == m_LowestFaceAreaToNoDepencyBoundaryMap.end())
            {
                std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator> nodepencyEdgeSet; //点太多，考虑用kd 树替换
                for(int lineIndex=0;lineIndex<validNoImdepencyOpenContourVec.size();lineIndex++)
                {
                    std::vector<QVector3D>& line = validNoImdepencyOpenContourVec[lineIndex];
                    for(int pIndex=0;pIndex<(line.size()-1);pIndex++)
                    {
                        QVector3D& p1=line[pIndex];
                        QVector3D& p2=line[pIndex+1];
                        const auto& res1 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale)),
                                                                                  TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale))
                                                                                  ));
                        const auto& res2 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale)),
                                                                                  TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale))
                                                                                  ));

                    }
                }
                {
                    m_LowestFaceAreaToNoDepencyBoundaryMap[faceAreaIndex] = std::move(nodepencyEdgeSet);
                }
            }


            std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
            //在 xy 平面上进行偏置
            //lowestFaceExpandOffset + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity 这是面片采样的偏置
            TreeSupportLib_ClipperLib::Paths remainAreaPaths;
            //MeshCommonArg::offset_contours(contourVec, (lowestFaceExpandOffset),offsetPaths);

            TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetFilterPath;
            TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetOriginalPath;
            TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetIntersectionPath ;

            contoursADecreaseOpenB(contourVec,validNoImdepencyOpenContourVec,validIsLeftDirVec, m_LowestFaceAreaToNoDepencyBoundaryMap[faceAreaIndex],lowestFaceExpandOffset,clip_contoursBOffsetFilterPath,clip_contoursBOffsetOriginalPath,clip_contoursBOffsetIntersectionPath,remainAreaPaths);
            if(validNoImdepencyOpenContourVec.empty()) //自支撑线全部被判定为无效过滤掉了，那么这个最低面区域重新修改为悬空区域
            {
                isImpendency = true;
            }
            //局部最低面的周围即便有支撑面，这支撑面多少能撑住这个局部最低面的边缘一些地方，但为了简化逻辑，不做这种考虑，悬垂面区域的处理已经搞得很复杂，但不做
            //这种逻辑考虑则类似于自由女神那种模型的水平边缘就会加上支撑，这会不合理。

            //此处加入边缘缩进功能，缩进如果会导致区域最外层边缘线分裂成两个区域，或者缩进后虽然不会分裂但是外层边缘的投影面积太小，导致可能缩进后的区域中可能躲开了面片中的支撑插值点，以上两种情况则取消边缘缩进
            std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;


            std::vector<TreeSupportLib_ClipperLib::Paths> expandFilterclassifyContoursPolygonVec;
            MeshCommonArg::classifyContours(remainAreaPaths,classifyContoursPolygonVec);
            bool isOffsetDisapear = false;
            if(remainAreaPaths.size() > 0) //能单侧扩张保留的则作为最低面，单侧扩张消失的是否保持其中的局部最低点，这需要做悬空判断，有的局部最低面中没有最低点
            {
                // supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({false,isImpendency,isOffsetDisapear,remainAreaPaths});

            }
            else
            {
                isOffsetDisapear  =true;
                //supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({false,isImpendency,isOffsetDisapear,remainAreaPaths});

            }

            int cntTemp = 0;
            constexpr float kScale = 1.0e6f;
            cntTemp++;


#ifdef NEED_LOWESTFACE_MODELOUT
            {
                std::vector<QVector3D> pointVec;
                std::vector<QVector3D> pointxyVec;
                for(auto& line:contourVec)
                {
                    for(int index=0;index<line.size();index++)
                    {
                        QVector3D& p = line[index];
                        pointVec.emplace_back(p[0],p[1],p[2]);
                        OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                        QVector3D& pNext = line[(index+1)%line.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        pointVec.emplace_back(p[0],p[1],p[2]);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                        OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                        QVector3D& pNext2 = line[(index+1)%line.size()];
                        OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                        std::vector<QVector3D> linePointVec2;
                        Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                        pointxyVec.emplace_back(p[0],p[1],0);
                        std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_contourVec_";
                if(isOffsetDisapear)
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_disapear_contourVec_";
                }
                else
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_contourVec_";
                }
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_contourVecXY_";
                if(isOffsetDisapear)
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_disapear_contourVecXY_";
                }
                else
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_contourVecXY_";
                }
                pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
                pathTemp1 += ".obj";
                MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
            }


            {
                std::vector<QVector3D> pointVec;
                std::vector<QVector3D> pointxyVec;
                for(auto& line:validOppositeNoImdepencyCloseContourVec)
                {
                    for(int index=0;index<line.size();index++)
                    {
                        QVector3D& p = line[index];
                        pointVec.emplace_back(p[0],p[1],p[2]);
                        OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                        QVector3D& pNext = line[(index+1)%line.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        pointVec.emplace_back(p[0],p[1],p[2]);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                        OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                        QVector3D& pNext2 = line[(index+1)%line.size()];
                        OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                        std::vector<QVector3D> linePointVec2;
                        Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                        pointxyVec.emplace_back(p[0],p[1],0);
                        std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_contourVec_";
                if(isOffsetDisapear)
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_disapear_validNoImdepencyContourVec_";
                }
                else
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_validNoImdepencyContourVec_";
                }
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_validNoImdepencyContourVecXY_";
                if(isOffsetDisapear)
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_disapear_validNoImdepencyContourVecXY_";
                }
                else
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_lowestFaceArea_validNoImdepencyContourVecXY_";
                }
                pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
                pathTemp1 += ".obj";
                MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
            }
            if(!isOffsetDisapear)
            {
                std::vector<QVector3D> pointVec;
                for(auto& paths:classifyContoursPolygonVec)
                {
                    for(auto& path:paths)
                    {
                        for(int index=0;index<path.size();index++)
                        {
                            TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                            pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                            OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                            TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                            OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                            std::vector<QVector3D> linePointVec;
                            Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                            std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                        }
                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_afterExpandFilterANDInnerOffsetRes_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
                pathTemp += ".obj";
                //MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            }


        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            //for(auto& line:validNoImdepencyOpenContourVec) //  validNoImdepencyOpenContourVec   noImdepencyOpenContourVec
            for(auto& line:validNoImdepencyOpenContourVec)
            {
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_validNoImdepencyOpenContour_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_validNoImdepencyOpenContour_XY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
        }


        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:clip_contoursBOffsetFilterPath)//需要偏置的区域的偏置结果
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_supportLineExpandAndUnionAndFilterRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            {
                for(auto& path:clip_contoursBOffsetOriginalPath)//需要偏置的区域的偏置结果
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_supportLineExpandAndUnionRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:remainAreaPaths)//扩张过滤后剩余区域的边缘线
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_decreaseRemainAreaPath_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }


        { //test
            //if(faceAreaIndex==2)
            {
                for(int i=0;i<validNoImdepencyOpenContourVec.size();i++)
                {
                    std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec_inex;
                    validNoImdepencyOpenContourVec_inex.push_back(validNoImdepencyOpenContourVec[i]);
                    std::vector<bool> validIsLeftDirVec_index;
                    validIsLeftDirVec_index.push_back(validIsLeftDirVec[i]);
                    if(faceAreaIndex==0 && i==9)
                    {
                        i=i;
                    }
                    TreeSupportLib_ClipperLib::Paths openLineHalfExpandpathsTest;
                    MeshCommonArg::offset_openContours6(validNoImdepencyOpenContourVec_inex,validIsLeftDirVec_index, 2.0,openLineHalfExpandpathsTest);
                    {
                        std::vector<QVector3D> pointVec;
                        std::vector<QVector3D> pointxyVec;
                        std::vector<QVector3D> startPointxyVec;

                        {
                            auto& line = validNoImdepencyOpenContourVec_inex[0];
                            for(int index=0;index<line.size();index++)
                            {
                                if(index==(line.size()-1)) //不是封闭的
                                    continue;
                                QVector3D& p = line[index];
                                pointVec.emplace_back(p[0],p[1],p[2]);
                                OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                                QVector3D& pNext = line[(index+1)%line.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                pointVec.emplace_back(p[0],p[1],p[2]);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                                OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                                QVector3D& pNext2 = line[(index+1)%line.size()];
                                OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                                std::vector<QVector3D> linePointVec2;
                                Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                                pointxyVec.emplace_back(p[0],p[1],0);
                                std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                                if(index==0)
                                {
                                    startPointxyVec.emplace_back(p[0],p[1],0);
                                }
                            }
                        }
                        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_validNoImdepencyOpenContourVec_index";
                        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp += ".obj";
                        MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                        QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_validNoImdepencyOpenContourVec_XY_index";
                        pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp1 += ".obj";
                        MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());

                        QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_validNoImdepencyOpenContourStartP_XY_index";
                        pathTemp2 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp2 += ".obj";
                        MeshCommonArg::writePoints( startPointxyVec,pathTemp2.toStdString());
                    }


                    std::vector<QVector3D> pointVec;
                    //for(auto& paths:classifyContoursPolygonVec)
                    {
                        for(auto& path:openLineHalfExpandpathsTest)//需要偏置的区域的偏置结果
                        {
                            for(int index=0;index<path.size();index++)
                            {
                                TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                                pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                                OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                                TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                            }
                        }
                    }
                    QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\LF_validNoImdepencyOpenContourVecExpandpaths_";
                    pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                    pathTemp += ".obj";
                    MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                }
             }
        }
#endif




        }
    }


    isStopTipSearch();
    return true;
}

bool TreeSupportSearchTip::calTipThickness(MyMesh& mesh,std::vector<SupportTip>& supportTipV)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float upDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.top.distanceInPart;
    float downDistanceInPart = curConfig.configOld.supportParaBar.structure.connect.bottom.distanceInPart;
    float thickNessThinValue = std::max(upDistanceInPart,downDistanceInPart);

    size_t intersect_id;
    QVector3D intersect_pt;
    bool isHit = false;
    bool isHitFront = true;

    for(auto& supportTip: supportTipV)
    {
        OpenMesh::Vec3d startPoint = supportTip.point -supportTip.normnal*1e-4;
        QVector3D startPointQ(startPoint[0],startPoint[1],startPoint[2]);
        QVector3D dir(-supportTip.normnal[0],-supportTip.normnal[1],-supportTip.normnal[2]);
        isHit = collisionCheckHelpler->intersect(startPointQ, dir, intersect_id, intersect_pt,isHitFront);
        if(isHit)
        {
            float thickness = Math3DHelper::distance(supportTip.point,{intersect_pt[0],intersect_pt[1],intersect_pt[2]});
            if(thickness < thickNessThinValue) //thickness 薄片位置的厚度
            {
                m_tipThicknessMap[supportTip.tipId] = std::pair<bool,float>(true,thickness);
            }
            else
            {
                m_tipThicknessMap[supportTip.tipId] = std::pair<bool,float>(false,thickness); //非薄片位置的厚度

            }
        }
        else
        {
            m_tipThicknessMap[supportTip.tipId] = std::pair<bool,float>(false,10.f); //出现破洞的情况，手动赋值厚度为 10

        }

    }
    return true;
}


bool TreeSupportSearchTip::samplingTipsNewMerge(MyMesh& mesh,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut)
{

    std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> supportFaceTipV;
    std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> lowestFaceTipV;

    //std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> supportFaceTipVTemp;
    //std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> lowestFaceTipVTemp;

    /*
    int sfNum = 0;
    for(auto& eleV:supportFaceVV)
    {
        sfNum += eleV.size();
    }
    int lfNum = 0;
    for(auto& eleV:supportLowestFaceVV)
    {
        lfNum += eleV.size();
    }
    int sfNumMerge = 0;
    int lfNumMerge = 0;
    for(auto& supportAndLowestArea:supportAndLowestFaceVV)
    {
        std::vector<OpenMesh::FaceHandle> supportArea;
        std::vector<OpenMesh::FaceHandle> LowestFaceArea;
        float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._lowestFaceAngle ));
        for(auto& faceTemp:supportAndLowestArea)
        {
            OpenMesh::Vec3d fn = mesh.calc_face_normal(faceTemp);
            OpenMesh::Vec3d verticalN(0,0,-1);
            double dotValue = Math3DHelper::dotProduct(fn,verticalN);
            if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue) //最低面
            {
                LowestFaceArea.push_back(faceTemp);
            }
            else
            {
                supportArea.push_back(faceTemp);
            }
        }
        sfNumMerge += supportArea.size();
        lfNumMerge += LowestFaceArea.size();
    }
    */
    //samplingSupportFaceAreasTipsFastNew(mesh, supportFaceVV,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetIn,supportFaceTipVTemp);
    samplingSupportFaceAreasTipsFastNewMerge(mesh, supportAndLowestFaceVV,supportFaceVV,supportLowestFaceVV,belowMinAreaSupportAndLowestFaceSetIn,belowMinAreaLowestFaceSetIn,lowestFaceAreaFilterLowestVertMapIn,supportFaceTipV,lowestFaceTipV);

    std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> > vertAroundTipVec;
    //std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMap;
    int lowestVertCnt = 0;
    #pragma omp parallel for
    for(int t=0;t<lowestVertV.size();t++)
    //for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::VertexHandle& vertTemp = lowestVertV[t];
        std::vector<SupportTip> vertAroundTip;
        std::set<OpenMesh::FaceHandle> faceInBallVec;
        samplingLowestVertTips(mesh, vertTemp,faceInBallVec,vertAroundTip);
        #pragma omp critical(noConcurrentArea)
        {
            lowestVertToRangeFaceMapOut[vertTemp] = std::move(faceInBallVec);
            vertAroundTipVec.emplace_back(vertTemp,std::move(vertAroundTip));
        }

        //test
#ifdef NEED_LOG
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestVertAroundFaceSet";
        path+=QString::number(lowestVertCnt) + ".stl";
        MeshCommonArg::writeOutFaceSet(mesh,lowestVertToRangeFaceMapOut[vertTemp],path.toStdString());
#endif
        lowestVertCnt++;

    }

    isStopTipSearch();
    end_timer("samplingLowestVertTips time");
    //test
#ifdef NEED_LOG
    std::vector<QVector3D> pointVec;
    std::vector<QVector3D> lowestPointVec;
    for(auto& supportTipVec:vertAroundTipVec)
    {
        for(auto& supportTip:supportTipVec.second)
            pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert.obj");
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVertTipPoint.obj");
#endif
    ///////test end


    int lowestLineCnt = 0;
    std::vector<std::pair<int,std::vector<SupportTip>>> lowestLinesAroundTipVec;
    //std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap;

    std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >> lineRangeFaceV;
    std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >> lineNoFilterRangeFaceV;
    getLowestLineRangeFace(mesh,lowestEdgeVV, lineRangeFaceV,lineNoFilterRangeFaceV);

#pragma omp parallel for
    for(int i=0;i<lowestEdgeVV.size();i++)
    {
        auto& lineSetTemp = lowestEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        //std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        samplingLowestLineTips(mesh,i,lineNoFilterRangeFaceV,lineRangeFaceV,lineSetTemp,lowestLinesAroundTip);
        //bool isNeedSampling = isNeedSamplingLowestLineTips(mesh,lineSetTemp); //为了应对 出货模型-牛魔王.stl 模型盔甲位置内侧的很多最低线太密集，同时又做了最低线加强，导致支撑点很密集的问题，这类最低线可以判断出来不做最低线的加强
        #pragma omp critical(noConcurrentArea)
        {
            //lowestLinesToRangeFaceMapOut[i] = lineRangeFaceV[i].second;
            lowestLinesToRangeFaceMapOut[i] = lineNoFilterRangeFaceV[i].second; //使用未过滤的最低线边缘，这样可以更好的获取空间关系
            //if(isNeedSampling) //出货模型-牛魔王.stl  盔甲位置很难判断最低线是否要加强
                lowestLinesAroundTipVec.emplace_back(i,std::move(lowestLinesAroundTip));
        }

        //test
#ifdef NEED_LOG
        std::set<OpenMesh::FaceHandle> lineRangeFaceSet;
        for(auto& ele:lowestLinesToRangeFaceMapOut[i])
        {
            for(auto& faceTemp:ele.second)
            {
                lineRangeFaceSet.insert(faceTemp);
            }
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestLineAroundFaceSet";
        path+=QString::number(lowestLineCnt) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,lineRangeFaceSet,path.toStdString());
        lowestLineCnt++;
#endif
    }

    isStopTipSearch();
    end_timer("samplingLowestLineTips time");

    //test
#ifdef NEED_LOG
    std::vector<QVector3D> lowestLineTipVec;
    for(auto& lowestLinesAroundTip:lowestLinesAroundTipVec)
    {
        for(auto& supportTip:lowestLinesAroundTip.second)
            lowestLineTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
//    MeshCommonArg::writePoints( lowestLineTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestLineTipVec.obj");
#endif
    ///////test end

    // 局部最低面的支撑点属性，第一属性是悬垂区域支撑点，第二子属性才是 最地面区域，这样才能沿用原先老的逻辑，并在原先基础上稍作调整即可，并同时可以保留原有的老的那套逻辑作为对比，  目前还不需要，暂时不引入这个最低面区域子属性
    //std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>> lowestFaceTipVTemp;
    /*
    int lowestFaceAreaIndex = 0;
    auto supportLowestFaceVVItr = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr != supportLowestFaceVV.end())
    {
        std::vector<SupportTip> lowestOneFaceAreaTip;
        samplingLowestFaceTipsNew(mesh,belowMinAreaLowestFaceSetIn,*supportLowestFaceVVItr,supportLowestFaceDesV[supportLowestFaceVVItr-supportLowestFaceVV.begin()],lowestFaceAreaFilterLowestVertMapIn[lowestFaceAreaIndex], lowestOneFaceAreaTip);
        if(lowestOneFaceAreaTip.size() >0){
            lowestFaceTipVTemp.emplace_back(supportLowestFaceVVItr,std::move(lowestOneFaceAreaTip));
        }
        lowestFaceAreaIndex++;
        supportLowestFaceVVItr++;
    }
    */


    isStopTipSearch();

    std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>> dunpaiAreaTipVec;
    auto supportDunPaiFaceVVItr = supportDunPaiFaceVV.begin();
    while(supportDunPaiFaceVVItr != supportDunPaiFaceVV.end())
    {
        std::vector<SupportTip> dunpaiOneFaceAreaTip;
        samplingDunpaiFaceTipsNew(mesh,*supportDunPaiFaceVVItr,dunpaiOneFaceAreaTip);
        if(dunpaiOneFaceAreaTip.size() >0){ //是否会导致秩序错乱？？因为==0 的情况跳过去了
            dunpaiAreaTipVec.emplace_back(supportDunPaiFaceVVItr,std::move(dunpaiOneFaceAreaTip));
        }
        supportDunPaiFaceVVItr++;
    }

    isStopTipSearch();
    end_timer("samplingLowestFaceTips time");

    //VertLineFaceRelation spaceRelation;
    //calSpaceRelation(mesh,supportFaceVV,lowestEdgeVV, lowestLinesToRangeFaceMapOut, lowestVertV, lowestVertToRangeFaceMapOut, supportLowestFaceVV,supportDunPaiFaceVV,spaceRelation);
    calSpaceRelation(mesh,supportFaceVV,lowestEdgeVV, lowestLinesToRangeFaceMapOut, lowestVertV, lowestVertToRangeFaceMapOut, supportLowestFaceVV,supportDunPaiFaceVV,spaceRelation);
    end_timer("calSpaceRelation time");


    //std::vector<SupportTip> supportTipV;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = curConfig.configNew.lowestFaceAnchorDistance;
    combineAllAreaTip(
            mesh,
             supportFaceTipV,
            lowestFaceTipV,
            lowestEdgeVV,
             lowestVertV,
             vertAroundTipVec,
             lowestLinesAroundTipVec,
            dunpaiAreaTipVec,
            spaceRelation,
             lowestAnchorDistance,
             lowestFaceAnchorDistance,
             anchorDistance,
             isNewTipsAddSampling,
             supportTipV,
             supportTipDescV
            );


    for(auto& supportTip:supportTipV)
    {

        //if(supportTip.attr ==LOWEST_VERT_POINT || supportTip.attr ==LOWEST_LINE_POINT  ) //不光最低性质的点，所有类型的点都需要保证与水平线一定的夹角
        {
            if(isnan(supportTip.normnal[2]) ||isnan(supportTip.normnal[1])|| isnan(supportTip.normnal[0]))
            {
                supportTip.normnal = {0,0,-1};
            }
            OpenMesh::Vec3d vertical(0,0,-1);
            QVector3D verticalQ(0,0,-1);
            float dotValue = Math3DHelper::dotProduct(supportTip.normnal,vertical);
            //TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm = 75;
            float maxLinkAngleToVerticalDowm = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm;
            if(dotValue < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToVerticalDowm))) //85
            {
                 //高达模型 出现了 supportTip.normnal==（0,0,1） dotValue==-1  OpenMesh::Vec3d crossDir =  Math3DHelper::crossProduct(supportTip.normnal,vertical);  值为 nan  的异常
                OpenMesh::Vec3d crossDir =  Math3DHelper::crossProduct(supportTip.normnal,vertical);
                crossDir.normalize();
                QVector3D dir(crossDir[0],crossDir[1],crossDir[2]);
                //float angle = (80.f/180.f)*3.1415926;
                float angle = maxLinkAngleToVerticalDowm-1; // 80.0;
                //QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,angle);
                QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,-angle); //-angle 绕着dir 逆时针旋转
                QVector3D normalNew =  qua*verticalQ;
                if(isnan(normalNew[2]) ||isnan(normalNew[1])|| isnan(normalNew[0]))
                {
                    supportTip.normnal = supportTip.normnal;
                }
                supportTip.normnal = {normalNew[0],normalNew[1],normalNew[2]};
                supportTip.normnal.normalize();
                angle = angle;
            }
        }
    }
    isStopTipSearch();
    end_timer("get supportTipV time");


    //test
#ifdef NEED_LOG
    std::vector<QVector3D> supportTipVTipVec;
    for(auto& supportTip:supportTipV)
    {
        supportTipVTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( supportTipVTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportTipVec.obj");
#endif
    ///////test end

    return true;

}


//需要建立最低点，最低线，最低面，悬垂面之间的关联关系，在做set插入过程的点距离比较时，只有有关联关系的点才做距离比较，这样的过滤才有意义，不在一组中的点挨得再近也无关。
//对悬垂面的面片的textureIndex 设置特殊值，将分组信息加入其中，这样其他最低点，最低线，最低面就知道自己属于哪一组，同理操作点，线，最低面之间的关联关系的建立。
// std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap中的int 是 lowestEdgeVV中的index
bool TreeSupportSearchTip::samplingTipsNew(MyMesh& mesh,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMapOut,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMapOut)
{

    std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> supportFaceTipV;
    samplingSupportFaceAreasTipsFastNew(mesh, supportFaceVV,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetIn,supportFaceTipV);

    std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> > vertAroundTipVec;
    //std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMap;
    int lowestVertCnt = 0;
    #pragma omp parallel for
    for(int t=0;t<lowestVertV.size();t++)
    //for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::VertexHandle& vertTemp = lowestVertV[t];
        std::vector<SupportTip> vertAroundTip;
        std::set<OpenMesh::FaceHandle> faceInBallVec;
        samplingLowestVertTips(mesh, vertTemp,faceInBallVec,vertAroundTip);
        #pragma omp critical(noConcurrentArea)
        {
            lowestVertToRangeFaceMapOut[vertTemp] = std::move(faceInBallVec);
            vertAroundTipVec.emplace_back(vertTemp,std::move(vertAroundTip));
        }

        //test
#ifdef NEED_LOG
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestVertAroundFaceSet";
        path+=QString::number(lowestVertCnt) + ".stl";
        MeshCommonArg::writeOutFaceSet(mesh,lowestVertToRangeFaceMapOut[vertTemp],path.toStdString());
#endif
        lowestVertCnt++;

    }

    isStopTipSearch();
    end_timer("samplingLowestVertTips time");
    //test
#ifdef NEED_LOG
    std::vector<QVector3D> pointVec;
    std::vector<QVector3D> lowestPointVec;
    for(auto& supportTipVec:vertAroundTipVec)
    {
        for(auto& supportTip:supportTipVec.second)
            pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert.obj");
    MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVertTipPoint.obj");
#endif
    ///////test end


    int lowestLineCnt = 0;
    std::vector<std::pair<int,std::vector<SupportTip>>> lowestLinesAroundTipVec;
    //std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap;

    std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >> lineRangeFaceV;
    std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >> lineNoFilterRangeFaceV;
    getLowestLineRangeFace(mesh,lowestEdgeVV, lineRangeFaceV,lineNoFilterRangeFaceV);

#pragma omp parallel for
    for(int i=0;i<lowestEdgeVV.size();i++)
    {
        auto& lineSetTemp = lowestEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        //std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        samplingLowestLineTips(mesh,i,lineNoFilterRangeFaceV,lineRangeFaceV,lineSetTemp,lowestLinesAroundTip);
        //bool isNeedSampling = isNeedSamplingLowestLineTips(mesh,lineSetTemp); //为了应对 出货模型-牛魔王.stl 模型盔甲位置内侧的很多最低线太密集，同时又做了最低线加强，导致支撑点很密集的问题，这类最低线可以判断出来不做最低线的加强
        #pragma omp critical(noConcurrentArea)
        {
            //lowestLinesToRangeFaceMapOut[i] = lineRangeFaceV[i].second;
            lowestLinesToRangeFaceMapOut[i] = lineNoFilterRangeFaceV[i].second; //使用未过滤的最低线边缘，这样可以更好的获取空间关系
            //if(isNeedSampling) //出货模型-牛魔王.stl  盔甲位置很难判断最低线是否要加强
                lowestLinesAroundTipVec.emplace_back(i,std::move(lowestLinesAroundTip));
        }

        //test
#ifdef NEED_LOG
        std::set<OpenMesh::FaceHandle> lineRangeFaceSet;
        for(auto& ele:lowestLinesToRangeFaceMapOut[i])
        {
            for(auto& faceTemp:ele.second)
            {
                lineRangeFaceSet.insert(faceTemp);
            }
        }
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestLineAroundFaceSet";
        path+=QString::number(lowestLineCnt) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,lineRangeFaceSet,path.toStdString());
        lowestLineCnt++;
#endif
    }

    isStopTipSearch();
    end_timer("samplingLowestLineTips time");

    //test
#ifdef NEED_LOG
    std::vector<QVector3D> lowestLineTipVec;
    for(auto& lowestLinesAroundTip:lowestLinesAroundTipVec)
    {
        for(auto& supportTip:lowestLinesAroundTip.second)
            lowestLineTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
//    MeshCommonArg::writePoints( lowestLineTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestLineTipVec.obj");
#endif
    ///////test end


    std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>> lowestFaceAreaTipVec;
    int lowestFaceAreaIndex = 0;
    auto supportLowestFaceVVItr = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr != supportLowestFaceVV.end())
    {
        std::vector<SupportTip> lowestOneFaceAreaTip;
        samplingLowestFaceTipsNew(mesh,belowMinAreaLowestFaceSetIn,*supportLowestFaceVVItr,supportLowestFaceDesV[supportLowestFaceVVItr-supportLowestFaceVV.begin()],lowestFaceAreaFilterLowestVertMapIn[lowestFaceAreaIndex], lowestOneFaceAreaTip);
        if(lowestOneFaceAreaTip.size() >0){
            lowestFaceAreaTipVec.emplace_back(supportLowestFaceVVItr,std::move(lowestOneFaceAreaTip));
        }
        lowestFaceAreaIndex++;
        supportLowestFaceVVItr++;
    }

    isStopTipSearch();

    std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>> dunpaiAreaTipVec;
    auto supportDunPaiFaceVVItr = supportDunPaiFaceVV.begin();
    while(supportDunPaiFaceVVItr != supportDunPaiFaceVV.end())
    {
        std::vector<SupportTip> dunpaiOneFaceAreaTip;
        samplingDunpaiFaceTipsNew(mesh,*supportDunPaiFaceVVItr,dunpaiOneFaceAreaTip);
        if(dunpaiOneFaceAreaTip.size() >0){ //是否会导致秩序错乱？？因为==0 的情况跳过去了
            dunpaiAreaTipVec.emplace_back(supportDunPaiFaceVVItr,std::move(dunpaiOneFaceAreaTip));
        }
        supportDunPaiFaceVVItr++;
    }

    isStopTipSearch();
    end_timer("samplingLowestFaceTips time");

    //VertLineFaceRelation spaceRelation;
    calSpaceRelation(mesh,supportFaceVV,lowestEdgeVV, lowestLinesToRangeFaceMapOut, lowestVertV, lowestVertToRangeFaceMapOut, supportLowestFaceVV,supportDunPaiFaceVV,spaceRelation);
    end_timer("calSpaceRelation time");


    //std::vector<SupportTip> supportTipV;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = curConfig.configNew.lowestFaceAnchorDistance;
    combineAllAreaTip(
            mesh,
             supportFaceTipV,
            lowestFaceAreaTipVec,
            lowestEdgeVV,
             lowestVertV,
             vertAroundTipVec,
             lowestLinesAroundTipVec,
            dunpaiAreaTipVec,
            spaceRelation,
             lowestAnchorDistance,
             lowestFaceAnchorDistance,
             anchorDistance,
             isNewTipsAddSampling,
             supportTipV,
             supportTipDescV
            );


    for(auto& supportTip:supportTipV)
    {

        //if(supportTip.attr ==LOWEST_VERT_POINT || supportTip.attr ==LOWEST_LINE_POINT  ) //不光最低性质的点，所有类型的点都需要保证与水平线一定的夹角
        {
            if(isnan(supportTip.normnal[2]) ||isnan(supportTip.normnal[1])|| isnan(supportTip.normnal[0]))
            {
                supportTip.normnal = {0,0,-1};
            }
            OpenMesh::Vec3d vertical(0,0,-1);
            QVector3D verticalQ(0,0,-1);
            float dotValue = Math3DHelper::dotProduct(supportTip.normnal,vertical);
            //TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm = 75;
            float maxLinkAngleToVerticalDowm = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToVerticalDowm;
            if(dotValue < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToVerticalDowm))) //85
            {
                 //高达模型 出现了 supportTip.normnal==（0,0,1） dotValue==-1  OpenMesh::Vec3d crossDir =  Math3DHelper::crossProduct(supportTip.normnal,vertical);  值为 nan  的异常
                OpenMesh::Vec3d crossDir =  Math3DHelper::crossProduct(supportTip.normnal,vertical);
                crossDir.normalize();
                QVector3D dir(crossDir[0],crossDir[1],crossDir[2]);
                //float angle = (80.f/180.f)*3.1415926;
                float angle = maxLinkAngleToVerticalDowm-1; // 80.0;
                //QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,angle);
                QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,-angle); //-angle 绕着dir 逆时针旋转
                QVector3D normalNew =  qua*verticalQ;
                if(isnan(normalNew[2]) ||isnan(normalNew[1])|| isnan(normalNew[0]))
                {
                    supportTip.normnal = supportTip.normnal;
                }
                supportTip.normnal = {normalNew[0],normalNew[1],normalNew[2]};
                supportTip.normnal.normalize();
                angle = angle;
            }
        }
    }
    isStopTipSearch();
    end_timer("get supportTipV time");


    //test
#ifdef NEED_LOG
    std::vector<QVector3D> supportTipVTipVec;
    for(auto& supportTip:supportTipV)
    {
        supportTipVTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( supportTipVTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportTipVec.obj");
#endif
    ///////test end

    return true;

}
bool TreeSupportSearchTip::isTipAround(MyMesh& mesh,float ballR,const SupportTip& supportEleCenter, const SupportTip& supportEleAround)
{
       //float ballR = 2.f;
       OpenMesh::Vec3d centerVertP = supportEleCenter.point;
       OpenMesh::Vec3d aroundVertP = supportEleAround.point;
       std::set<OpenMesh::FaceHandle> growFaceInBallSet;
       std::set<OpenMesh::FaceHandle> visiteFaceInBallSet;
       std::set<OpenMesh::VertexHandle> inBallVertSet;
       std::set<OpenMesh::VertexHandle> outBallVertSet;
       OpenMesh::Vec3d  vertticalN(0,0,-1);

      // inBallVertSet.insert(centerVertHandle);
       OpenMesh::FaceHandle faceSeed(supportEleCenter.faceId);
       OpenMesh::FaceHandle faceComp(supportEleAround.faceId);
       std::set<OpenMesh::FaceHandle> faceInBallVec;
       if(faceSeed == faceComp)
       {
           if(Math3DHelper::distanceSquare(aroundVertP,centerVertP)< ballR*ballR)
               return true;
           else
               return false;
       }
       if(Math3DHelper::distanceSquare(aroundVertP,centerVertP) >=  ballR*ballR)
           return false;
       //for(auto face:mesh.vf_range(centerVertHandle))
       {

           faceInBallVec.insert(faceSeed);
           growFaceInBallSet.insert(faceSeed);
           visiteFaceInBallSet.insert(faceSeed);
           for(auto vert:mesh.fv_range(faceSeed))
           {
               if(inBallVertSet.find(vert)==inBallVertSet.end() && outBallVertSet.find(vert)==outBallVertSet.end())
               {
                   OpenMesh::Vec3d p = mesh.point(vert);
                   float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                   if(disSquare < ballR*ballR)
                       inBallVertSet.insert(vert);
                   else
                       outBallVertSet.insert(vert);

               }
           }
       }
       bool isMatchAroundFace = false;
       while(growFaceInBallSet.size()>0) //种子生长，找出球内部的面片
       {
           OpenMesh::FaceHandle oneFace = *growFaceInBallSet.begin();
           growFaceInBallSet.erase(growFaceInBallSet.begin());
           for(auto rangeFace:mesh.ff_range(oneFace))
           {
               if(visiteFaceInBallSet.find(rangeFace) == visiteFaceInBallSet.end())
               {
                   OpenMesh::Vec3d rangeFaceN = mesh.calc_face_normal(rangeFace);
                   if(rangeFaceN[2]>0)
                   {
                       visiteFaceInBallSet.insert(rangeFace);
                       //growFaceInBallSet.insert(rangeFace); //关闭这行代码splider模型触角尖端继续有加强点，孙悟空.stl会卡死如果放开这行代码  修改为允许作为种子生长，但不能纳入球体加强点的面片范围，这种法向向上的面片是可能向上生长遇到能加支撑点的面片的
                       continue;
                   }

                   visiteFaceInBallSet.insert(rangeFace);
                   int cntInBall = 0;
                   for(auto vert:mesh.fv_range(rangeFace)) //对面片性质分析
                   {
                       if(inBallVertSet.find(vert)!=inBallVertSet.end() )
                       {
                           cntInBall++;
                       }
                       else if(outBallVertSet.find(vert)!=outBallVertSet.end())
                       {

                       }
                       else
                       {
                           OpenMesh::Vec3d p = mesh.point(vert);
                           float disSquare = Math3DHelper::distanceSquare(p,centerVertP);
                           if(disSquare < ballR*ballR)//不取等于号，这样后续加密处理时不需要考虑点在球面上的情况
                           {
                               inBallVertSet.insert(vert);
                               cntInBall++;
                           }
                           else
                               outBallVertSet.insert(vert);

                       }

                   }
                   if(cntInBall==0) //存在面片边穿过球体，但三个顶点不在球体内的情况
                   {
                       for(const auto& hfe:mesh.fh_range(rangeFace))
                       {
                           OpenMesh::Vec3d startP = mesh.point(mesh.from_vertex_handle(hfe));
                           OpenMesh::Vec3d endP = mesh.point(mesh.to_vertex_handle(hfe));
                           OpenMesh::Vec3d dir = endP-startP;
                           OpenMesh::Vec3d crossP;
                           crossP = Math3DHelper::getVerticalPoint(startP,dir, centerVertP);
                           if(Math3DHelper::distanceSquare(crossP,centerVertP)>=ballR*ballR)
                               continue;
                           OpenMesh::Vec3d seg1 = crossP - startP;
                           OpenMesh::Vec3d seg2 = crossP - endP;
                           if(Math3DHelper::dotProduct(seg1,seg2) < 0)
                           {

                               growFaceInBallSet.insert(rangeFace);
                               if(faceComp==rangeFace)
                               {
                                   isMatchAroundFace = true;
                                   break;
                               }
                               //faceInBallVec.insert(rangeFace);
                           }


                       }
                   }
                   else  //rangeFace有顶点落在球内的新增面片
                   {
                       growFaceInBallSet.insert(rangeFace);
                       if(faceComp==rangeFace)
                       {
                           isMatchAroundFace = true;
                           break;
                       }
                       //faceInBallVec.insert(rangeFace);
                   }
                   if(isMatchAroundFace)
                       break;

               }
           }
           if(isMatchAroundFace)
               break;

       }

       if(isMatchAroundFace)
           return true;

       return false;
}
bool TreeSupportSearchTip::judgeFilterRangeSupportTip(MyMesh& mesh,float distance, const SupportTipWithRelation& ele1,const SupportTip& supportEle1In ,const SupportTipWithRelation& ele2,const SupportTip& supportEle2In, SupportTip& supportTipFilterOut)
{
    const SupportTipWithRelation& eleLower = (ele1.atrr > ele2.atrr)?ele2:ele1;
    const SupportTipWithRelation& eleHigher = (ele1.atrr > ele2.atrr)?ele1:ele2;
    const SupportTip& supportEleLower = (ele1.atrr > ele2.atrr)?supportEle2In:supportEle1In;
    const SupportTip& supportEleHigher = (ele1.atrr > ele2.atrr)?supportEle1In:supportEle2In;

    OpenMesh::Vec3d testP13( -1.09494,   0.900527,   10.9362 );//悬垂点
    OpenMesh::Vec3d testP14( -0.967634,   1.46011,   10.6288  ); //加强点
    float disTest13 = Math3DHelper::distance( eleLower.point ,testP13);
    float disTest14 = Math3DHelper::distance( eleHigher.point ,testP14);
    if(disTest13 < 1e-3  && disTest14 < 1e-3)
        disTest13 = disTest13;

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
     float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
     float reforcePToRoundPDisScale =  TreeSupportConfigHelper::treeSupportConfig.reforcePToRoundPDisScale;

    if((eleLower.atrr==SUPPORT_FACE_POINT || eleLower.atrr==LOWEST_FACE_POINT )
        && (eleHigher.atrr==LOWEST_LINE_AROUND_POINT  ||  eleHigher.atrr==LOWEST_VERT_AROUND_POINT )
        )
    {
        distance = anchorDistance * reforcePToRoundPDisScale; //加强点与 周围最地面和悬垂点的互斥距离调整，避免过滤了有一定距离的悬垂点，导致该悬垂点周围一大片空白区域
    }

    float dis = Math3DHelper::distance( ele1.point ,ele2.point);
    if(dis < 1e-3)
        return true; //靠太近直接过滤
    if(dis > distance) //挨着很远，不用进行过滤，直接插入set
        return false;

    //过滤加强点，将 supportEleHigher 点过滤掉
    bool isAround = false;
    if(eleHigher.atrr == LOWEST_VERT_AROUND_POINT) // 暂时定义为与周边任意一个点靠太近了，则加强点去除。
    {
         isAround = isTipAround(mesh,lowestAnchorDistance,supportEleHigher, supportEleLower);

    }
    else if(eleHigher.atrr == LOWEST_LINE_AROUND_POINT)
    {
         isAround = isTipAround(mesh,lowestAnchorDistance,supportEleHigher, supportEleLower);

    }

    if(isAround)
    {
        supportTipFilterOut = supportEleHigher;
        return true;
    }

    return false;
}

bool TreeSupportSearchTip::judgeFilterRangeSupportTipPlug(MyMesh& mesh,float lowestAnchorDistance,float lowestFaceAnchorDistance, float anchorDistance, const SupportTipWithRelation& ele1,const SupportTip& supportEle1In ,const SupportTipWithRelation& ele2,const SupportTip& supportEle2In, SupportTip& supportTipFilterOut)
{
    const SupportTipWithRelation& eleLower = (ele1.atrr > ele2.atrr)?ele2:ele1;
    const SupportTipWithRelation& eleHigher = (ele1.atrr > ele2.atrr)?ele1:ele2;
    const SupportTip& supportEleLower = (ele1.atrr > ele2.atrr)?supportEle2In:supportEle1In;
    const SupportTip& supportEleHigher = (ele1.atrr > ele2.atrr)?supportEle1In:supportEle2In;

    OpenMesh::Vec3d testP13( -4.70857,   -3.8674,   6.6958 );
    OpenMesh::Vec3d testP14( -4.54181,   -3.78282,   6.61123  ); //最低线
    float disTest13 = Math3DHelper::distance( eleLower.point ,testP13);
    float disTest14 = Math3DHelper::distance( eleHigher.point ,testP14);
    if(disTest13 < 1e-3 && disTest14 < 1e-3)
        disTest13 = disTest13;

    float dis = Math3DHelper::distance( ele1.point ,ele2.point);
    float distance = anchorDistance;
    if(dis < 1e-3)
        return true; //靠太近直接过滤
    if(dis > distance) //挨着很远，不用进行过滤，直接插入set
        return false;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reforcePToRoundPDisScale =  TreeSupportConfigHelper::treeSupportConfig.reforcePToRoundPDisScale;
    float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;



    //float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;

    //过滤加强点，将 supportEleHigher 点过滤掉
    bool isAround = false;
    isAround = isTipAround(mesh,distance,supportEleHigher, supportEleLower);
    bool isFilter = false;
    if(isAround)
    {
        if(eleHigher.atrr == LOWEST_VERT_POINT) // 暂时定义为与周边任意一个点靠太近了
        {
            if(eleLower.atrr != LOWEST_LINE_POINT && eleLower.atrr != LOWEST_VERT_POINT && eleLower.atrr != LOWEST_FACE_POINT)
            {
                if(dis<lowestAnchorDistance*reforcePToRoundPDisScale)
                {
                    supportTipFilterOut = supportEleLower;
                    isFilter = true;
                }

            }
            else if(eleLower.atrr == LOWEST_FACE_POINT)
            {

            }
            else if(eleLower.atrr == LOWEST_VERT_POINT)
            {

            }
            else if(eleLower.atrr == LOWEST_LINE_POINT)
            {

            }

        }
        else if(eleHigher.atrr == LOWEST_LINE_POINT)
        {
            if(eleLower.atrr != LOWEST_LINE_POINT && eleLower.atrr != LOWEST_VERT_POINT && eleLower.atrr != LOWEST_FACE_POINT)
            {
                if(dis<lowestAnchorDistance*reforcePToRoundPDisScale)
                {
                    supportTipFilterOut = supportEleLower;
                    isFilter = true;
                }

            }
            else if(eleLower.atrr == LOWEST_FACE_POINT)
            {

            }
            else if(eleLower.atrr == LOWEST_VERT_POINT)
            {

            }
            else if(eleLower.atrr == LOWEST_LINE_POINT)
            {

            }
        }
        else if(eleHigher.atrr == LOWEST_FACE_POINT)
        {
            if(eleLower.atrr != LOWEST_LINE_POINT && eleLower.atrr != LOWEST_VERT_POINT && eleLower.atrr != LOWEST_FACE_POINT)
            {
                if(dis<lowestFaceAnchorDistance*reforcePToRoundPDisScale)
                {
                    supportTipFilterOut = supportEleLower;
                    isFilter = true;
                }

            }
            else if(eleLower.atrr == LOWEST_FACE_POINT)
            {
                if(dis<lowestFaceAnchorDistance*reforcePToRoundPDisScale)
                {
                    if(supportEleLower.point[2] >= supportEleHigher.point[2] )
                    {
                        supportTipFilterOut = supportEleLower;
                    }
                    else
                    {
                         supportTipFilterOut = supportEleHigher;
                    }
                    isFilter = true;
                }

            }
            else if(eleLower.atrr == LOWEST_VERT_POINT)
            {

            }
            else if(eleLower.atrr == LOWEST_LINE_POINT)
            {

            }
        }
        else
        {
            if( eleLower.atrr == LOWEST_LINE_POINT)
            {
                if(eleHigher.atrr != LOWEST_LINE_POINT && eleHigher.atrr != LOWEST_VERT_POINT && eleLower.atrr != LOWEST_FACE_POINT)
                {
                    if(dis<lowestAnchorDistance*reforcePToRoundPDisScale)
                    {
                        supportTipFilterOut = supportEleHigher;
                        isFilter = true;
                    }
                }
                else if(eleHigher.atrr == LOWEST_FACE_POINT)
                {

                }
                else if(eleHigher.atrr == LOWEST_VERT_POINT)
                {

                }
                else if(eleHigher.atrr == LOWEST_LINE_POINT)
                {

                }
            }
            else if(eleLower.atrr == LOWEST_VERT_POINT)
            {
                if(eleHigher.atrr != LOWEST_LINE_POINT && eleHigher.atrr != LOWEST_VERT_POINT && eleLower.atrr != LOWEST_FACE_POINT)
                {
                    if(dis<lowestAnchorDistance*reforcePToRoundPDisScale)
                    {
                        supportTipFilterOut = supportEleHigher;
                        isFilter = true;
                    }
                }
                else if(eleHigher.atrr == LOWEST_FACE_POINT)
                {

                }
                else if(eleHigher.atrr == LOWEST_VERT_POINT)
                {

                }
                else if(eleHigher.atrr == LOWEST_LINE_POINT)
                {

                }
            }
            else if(eleLower.atrr == LOWEST_FACE_POINT)
            {
                if(eleHigher.atrr != LOWEST_LINE_POINT && eleHigher.atrr != LOWEST_VERT_POINT && eleLower.atrr != LOWEST_FACE_POINT)
                {
                    if(dis<lowestFaceAnchorDistance*reforcePToRoundPDisScale)
                    {
                        supportTipFilterOut = supportEleHigher;
                        isFilter = true;
                    }


                }
                else if(eleHigher.atrr == LOWEST_FACE_POINT)
                {

                }
                else if(eleHigher.atrr == LOWEST_VERT_POINT)
                {

                }
                else if(eleHigher.atrr == LOWEST_LINE_POINT)
                {

                }
            }
            else
            {
                if(eleLower.atrr == LOWEST_LINE_AROUND_POINT ||eleLower.atrr == LOWEST_VERT_AROUND_POINT ||eleHigher.atrr == LOWEST_LINE_AROUND_POINT ||eleHigher.atrr == LOWEST_VERT_AROUND_POINT)
                {
                    if(dis<lowestAnchorDistance*reforcePToRoundPDisScale)
                    {
                        //过滤高处位置的点  eleHigher  eleLower 都是非最低性质点
                        if(supportEleLower.point[2] >= supportEleHigher.point[2] )
                        {
                            supportTipFilterOut = supportEleLower;
                        }
                        else
                        {
                             supportTipFilterOut = supportEleHigher;
                        }
                        isFilter = true;
                    }

                }
                else
                {
                    if(dis<anchorDistance*reforcePToRoundPDisScale)
                    {
                        //过滤高处位置的点  eleHigher  eleLower 都是非最低性质点
                        if(supportEleLower.point[2] >= supportEleHigher.point[2] )
                        {
                            supportTipFilterOut = supportEleLower;
                        }
                        else
                        {
                             supportTipFilterOut = supportEleHigher;
                        }
                        isFilter = true;
                    }
                }


            }
        }

    }

    if(isFilter)
    {
       return true;
    }

    return false;
}

void TreeSupportSearchTip::combineAllAreaTip(
        MyMesh& mesh,
        std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV,
        std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>>& lowestFaceAreaTipVec,
        std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,
        std::vector<OpenMesh::VertexHandle>& lowestVertV,
        std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> >& vertAroundTipVec,
        std::vector<std::pair<int,std::vector<SupportTip>>>& lowestLinesAroundTipVec,
        std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>>& dunpaiAreaTipVec,
        VertLineFaceRelation& spaceRelation,
        float lowestAnchorDistance,
        float lowestFaceAnchorDistance,
        float anchorDistance,
        bool isNewTipsAddSampling,
        std::vector<SupportTip>& supportTipV,
        std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV
        )
{


    std::vector<SupportTip> supportTipVCloud;
    std::vector<SupportTipWithRelation> supportTipWithRelationVCloud;
    int pSize = 0;
    for(auto& supportFaceTipTemp:supportFaceTipV)
    {
        for(auto& tipTemp:supportFaceTipTemp.second)
        {
            pSize++;
        }
    }
    for(auto& lowestFaceAreaTipTemp:lowestFaceAreaTipVec)
    {
        for(auto& tipTemp:lowestFaceAreaTipTemp.second)
        {
            pSize++;
        }
    }
    for(auto& dunpaiAreaTipTemp:dunpaiAreaTipVec)
    {
        for(auto& tipTemp:dunpaiAreaTipTemp.second)
        {
            pSize++;
        }
    }
    supportTipVCloud.reserve(2*pSize);
    supportTipWithRelationVCloud.reserve(2*pSize); //估算出的分配内存的容量



    int lowestPSize = 0;
    int lowestEdgePSize = 0;
    int lowestVertAroudPSize = 0;
    int lowestLineAroudPSize=0;
    int lowestFacePSize = 0;
    int supporFacePSize = 0;
    int dunpaiFacePSize = 0;
    for(auto& vertTemp:lowestVertV) //最低点 ,在此之前并没有构造过最低点的 SupportTip
    {
        SupportTip supportTipTemp;
        supportTipTemp.point = mesh.point(vertTemp);
        supportTipTemp.normnal = MeshCommonArg::calVertNormal(mesh,vertTemp);
        supportTipTemp.faceId = mesh.vf_begin(vertTemp)->idx();
        supportTipTemp.faceIndex = m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][supportTipTemp.faceId];
        supportTipTemp.tipId = TreeSupportConfigHelper::getTipID();
        supportTipTemp.attr = LOWEST_VERT_POINT;

        SupportTipWithRelation tipRelaTemp;
        tipRelaTemp.point = mesh.point(vertTemp);
        tipRelaTemp.atrr = LOWEST_VERT_POINT;
        tipRelaTemp.lowestVertH = vertTemp;
        supportTipVCloud.push_back(std::move(supportTipTemp));
        supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
        lowestPSize++;
    }
    isStopTipSearch();
    for(int i=0;i<lowestEdgeVV.size();i++) //最低线上的点  ,在此之前并没有构造过最低线的 SupportTip
    {
        auto& lineSetTemp = lowestEdgeVV[i];
        for(auto& lineTemp:lineSetTemp)
        {
            for(int k=0;k<lineTemp.size();k++) //局部最低线要么避开线的端点，这个端点如果是局部最低点则会在最低点搜索中出现，避开最低线的端点则一定程度上避开了复杂的顶点周边面片地形。
            {
                auto& hfTemp = lineTemp[k];
                OpenMesh::FaceHandle faceTemp = mesh.face_handle(hfTemp); //最低线是否存在边界边的可能性，假定最低线一定不会是边界边 ？？？？
                OpenMesh::VertexHandle vertToTemp = mesh.to_vertex_handle(hfTemp);
                OpenMesh::VertexHandle vertFromTemp = mesh.from_vertex_handle(hfTemp);
                OpenMesh::Vec3d pFrom = mesh.point(vertFromTemp);
                OpenMesh::Vec3d pTo = mesh.point(vertToTemp);
                OpenMesh::Vec3d hfDir = pTo-pFrom;
                hfDir.normalize();
                OpenMesh::FaceHandle face1 = mesh.face_handle(hfTemp);
                OpenMesh::FaceHandle face2 = mesh.face_handle(mesh.opposite_halfedge_handle( hfTemp));
                OpenMesh::Vec3d pDir = (mesh.calc_face_normal(face1)+mesh.calc_face_normal(face2))/2;
                float len = mesh.calc_edge_length(hfTemp);
                if(len < lowestAnchorDistance)
                {
                    OpenMesh::Vec3d pCenter = (pTo+pFrom)/2;
                    SupportTip supportTipTemp;
                    supportTipTemp.point = pCenter;
                    //supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);
                    supportTipTemp.normnal = pDir; //方向有待修正？？？
                    supportTipTemp.faceId = faceTemp.idx();
                    supportTipTemp.faceIndex = m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][supportTipTemp.faceId];
                    supportTipTemp.attr = LOWEST_LINE_POINT;
                    supportTipTemp.tipId = TreeSupportConfigHelper::getTipID();


                    SupportTipWithRelation tipRelaTemp;
                    tipRelaTemp.point = pCenter;
                    tipRelaTemp.atrr = LOWEST_LINE_POINT;
                    tipRelaTemp.lowestLineGroupIndex = i;


                    supportTipVCloud.push_back(std::move(supportTipTemp));
                    supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
                    lowestEdgePSize++;
                }
                else
                {
                    OpenMesh::Vec3d startP = pFrom + hfDir*0.5*lowestAnchorDistance;
                    OpenMesh::Vec3d endP = pTo - hfDir*0.5*lowestAnchorDistance;
                    float insertLen = Math3DHelper::distance(startP,endP);
                    int insertPCnt = std::floor(insertLen/(0.3*lowestAnchorDistance))+1;
                    std::vector<OpenMesh::Vec3d> pv;
                    for(int t=0;t<=insertPCnt;t++) //插入
                    {
                        OpenMesh::Vec3d pTemp = startP + (endP-startP)*float(t)/float(insertPCnt);
                        pv.push_back(pTemp);
                    }
                    for(auto& p:pv)
                    {
                        SupportTip supportTipTemp;
                        supportTipTemp.point = p;
                        //supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);
                        supportTipTemp.normnal = pDir; //方向有待修正？？？
                        supportTipTemp.faceId = faceTemp.idx();
                        supportTipTemp.faceIndex = m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][supportTipTemp.faceId];
                        supportTipTemp.tipId = TreeSupportConfigHelper::getTipID();
                        supportTipTemp.attr = LOWEST_LINE_POINT;


                        SupportTipWithRelation tipRelaTemp;
                        tipRelaTemp.point = p;
                        tipRelaTemp.atrr = LOWEST_LINE_POINT;
                        tipRelaTemp.lowestLineGroupIndex = i;

                        supportTipVCloud.push_back(std::move(supportTipTemp));
                        supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
                        lowestEdgePSize++;
                    }
                }

            }
        }
    }
    isStopTipSearch();
    for(auto& vertAroundTipTemp:vertAroundTipVec) // vertAroundTipVec 中已经构建过 SupportTip的部分信息
    {
        for(auto& tipTemp:vertAroundTipTemp.second)
        {
            OpenMesh::Vec3d pointTest2(5.0317792,5.095228,12.0775966);
            OpenMesh::Vec3d pointTest3(3.836616,6.07748,12.62417);
            float disTest1 = Math3DHelper::distance( tipTemp.point ,pointTest2);
            float disTest2 = Math3DHelper::distance( tipTemp.point ,pointTest3);
            if(disTest1 <0.1f)
                disTest1 = disTest1;
            if(disTest2 <0.1f)
                disTest2 = disTest2;
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_VERT_AROUND_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;
            tipRelaTemp.lowestVertH = vertAroundTipTemp.first;

            tipTemp.attr = LOWEST_VERT_AROUND_POINT;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
            //supportTipVCloud.push_back(std::move(tipTemp));
            supportTipVCloud.push_back((tipTemp)); //把其他数组中的元素 std::move 进新的数组
            supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
            lowestVertAroudPSize++;
        }
    }
    isStopTipSearch();
    for(auto& lowestLinesAroundTipTemp:lowestLinesAroundTipVec)
    {
        for(auto& tipTemp:lowestLinesAroundTipTemp.second)
        {
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_LINE_AROUND_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;

            tipRelaTemp.lowestLineGroupIndex = lowestLinesAroundTipTemp.first;

            tipTemp.attr = LOWEST_LINE_AROUND_POINT;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
            supportTipVCloud.push_back((tipTemp));
            supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
            lowestLineAroudPSize++;
        }
    }
    isStopTipSearch();
    for(auto& lowestFaceAreaTipTemp:lowestFaceAreaTipVec) //悬垂区域和水平区域归并后，不会再有lowestFaceAreaTipVec支撑点，也就不会再有 LOWEST_FACE_POINT 生成，兼容老版本导入的场景文件时这类点会关联到 悬垂区域 上。
    {
        for(auto& tipTemp:lowestFaceAreaTipTemp.second)
        {

            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_FACE_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;
            tipRelaTemp.lowestFaceAreaItr = lowestFaceAreaTipTemp.first;

            tipTemp.attr = LOWEST_FACE_POINT;
            tipTemp.attrChild = tipTemp.attrChild;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
            supportTipVCloud.push_back((tipTemp));
            supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
            lowestFacePSize++;
        }
    }
    isStopTipSearch();
    for(auto& supportFaceTipTemp:supportFaceTipV)  //这种简单叠加的距离比较方式会导致不在同一个区域，本无关联的支撑点，单纯因为距离靠得近导致被过滤，需要考虑解决这种问题。
    {
        for(auto& tipTemp:supportFaceTipTemp.second)
        {

            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = SUPPORT_FACE_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;
            tipRelaTemp.supportAreaItr = supportFaceTipTemp.first;

            tipTemp.attr = SUPPORT_FACE_POINT;
            tipTemp.attrChild = tipTemp.attrChild;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
            supportTipVCloud.push_back((tipTemp));
            supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
            supporFacePSize++;
        }
    }
    isStopTipSearch();
    for(auto& dunpaiAreaTipTemp:dunpaiAreaTipVec)  //这种简单叠加的距离比较方式会导致不在同一个区域，本无关联的支撑点，单纯因为距离靠得近导致被过滤，需要考虑解决这种问题。
    {
        for(auto& tipTemp:dunpaiAreaTipTemp.second)
        {

            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = DUNPAI_FACE_POINT;
            tipRelaTemp.dunpaiAreaItr = dunpaiAreaTipTemp.first;

            tipTemp.attr = DUNPAI_FACE_POINT;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
            supportTipVCloud.push_back((tipTemp));
            supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
            dunpaiFacePSize++;
        }
    }
    isStopTipSearch();



    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    for_each(supportTipVCloud.begin(),supportTipVCloud.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(std::move(kdp));
    });
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);
    std::set<int> remainSupportTipIndexV;
    SupportTipComparatorWithRelation::updateSpaceRelation(spaceRelation);
    SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);
    SupportTipComparatorWithRelation comp;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    Vector centerP;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAndLowestFaceAnchDis = std::min(anchorDistance,lowestFaceAnchorDistance);
    SupportTipComparatorWithRelation::updateSupportAndLowestFaceAnchDis(supportAndLowestFaceAnchDis);
    SupportTipComparatorWithRelation::updateSupportFacTipAnchDis(anchorDistance);
    SupportTipComparatorWithRelation::updateLowestFacTipAnchDis(lowestFaceAnchorDistance);
    for(int t=0;t<pointCloud.pts.size();t++)
    {

        if(selectFlagV[t])
            continue;
        indexDistances.clear();
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float anchorDistanceTemp = 0.f;
        if(t<(lowestPSize+lowestEdgePSize+lowestVertAroudPSize+lowestLineAroudPSize)) //t 序号落在局部最低性质的点序号范围内
        {
            anchorDistanceTemp = lowestAnchorDistance;
            SupportTipComparatorWithRelation::updateDistance(anchorDistanceTemp);
        }
        else if(t<(lowestPSize+lowestEdgePSize+lowestVertAroudPSize+lowestLineAroudPSize+lowestFacePSize))
        {
            anchorDistanceTemp = lowestFaceAnchorDistance;
            SupportTipComparatorWithRelation::updateDistance(anchorDistanceTemp);
        }
        else if(t<(lowestPSize+lowestEdgePSize+lowestVertAroudPSize+lowestLineAroudPSize+lowestFacePSize+supporFacePSize))
        {
            anchorDistanceTemp = anchorDistance;
            SupportTipComparatorWithRelation::updateDistance(anchorDistanceTemp);
        }
        else //盾牌区域锚点
        {
            anchorDistanceTemp = anchorDistance;
            SupportTipComparatorWithRelation::updateDistance(anchorDistanceTemp);
        }
        float rSq = anchorDistanceTemp*anchorDistanceTemp; //这个值不该写死
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        std::vector<int> selectIndexTempV;
        bool isFilterCurCenterP = false;
        for(auto& j:indexDistances)
        {
            SupportTip supportTipFilter;
            bool isFilterRangSupportTip = false;
            if(selectFlagV[j.first]) //遇到周围已经之前要么被确定保留的点（这个点之前作为中心点筛选周围点），或者要么已经被互斥过滤的点，那么直接不重复处理互斥，防止最低点没能互斥去除悬垂面点，但悬垂面点却互斥去除了最低点，相同的两个点不做两次互斥
            {
                continue;
            }
            if(j.first != t )
            {
                isFilterRangSupportTip = judgeFilterRangeSupportTip(mesh,lowestAnchorDistance, supportTipWithRelationVCloud[j.first],supportTipVCloud[j.first] ,supportTipWithRelationVCloud[t],supportTipVCloud[t],supportTipFilter);
                if( false&&  isFilterRangSupportTip)//judgeFilterRangeSupportTip输出要删除的加强点
                {
                    if(Math3DHelper::dotProduct(supportTipFilter.point, supportTipVCloud[t].point) < 1e-3) //当前点需要过滤
                    {
                        isFilterCurCenterP = true; //过滤当前点
                        break;
                    }
                    else
                    {
                        selectIndexTempV.push_back(j.first); //过滤当前点的周边点
                    }
                }
            }
            bool setEleFilter = false;
            if(!isFilterRangSupportTip)
            {
                if(j.first != t ) //做排斥检测  j.first==t 时会comp为true 会把当前中心点给过滤掉
                {
                    setEleFilter = comp(supportTipWithRelationVCloud[j.first],supportTipWithRelationVCloud[t]);
                    if( false && setEleFilter)
                    {
                        if(remainSupportTipIndexV.find(j.first) != remainSupportTipIndexV.end()) //t 当前点，j.first 周围点，已经之前被保留，所以过滤当前点
                        {//过滤过程遇到当前点被周围已经确定的固定点过滤的情况
                            isFilterCurCenterP = true;
                            break;
                        }
                        else
                        {
                            selectIndexTempV.push_back(j.first); //过滤当前点的周边点
                        }
                    }

                }
            }

            bool  isFilterRangSupportTipPlug = false;
            if(!isFilterRangSupportTip && !setEleFilter &&j.first != t) // 再补充过滤，有些点仍旧靠得近
            {
                float reforcePToRoundPDisScale =  TreeSupportConfigHelper::treeSupportConfig.reforcePToRoundPDisScale;
                isFilterRangSupportTipPlug = judgeFilterRangeSupportTipPlug(mesh,lowestAnchorDistance,lowestFaceAnchorDistance, anchorDistance, supportTipWithRelationVCloud[j.first],supportTipVCloud[j.first] ,supportTipWithRelationVCloud[t],supportTipVCloud[t],supportTipFilter);
                if(false && isFilterRangSupportTipPlug)
                {
                    if(Math3DHelper::dotProduct(supportTipFilter.point, supportTipVCloud[t].point) < 1e-3) //当前点需要过滤
                    {
                        isFilterCurCenterP = true;
                        break;
                    }
                    else
                    {
                        selectIndexTempV.push_back(j.first); //过滤周围点
                    }
                }
            }


        }
        if(isFilterCurCenterP) //过滤当前点
        {
            selectFlagV[t] = true;
        }
        else // 过滤周围点，保留当前点
        {
            remainSupportTipIndexV.insert(t); //剩余点
            for(auto& indexTemp:selectIndexTempV)
            {
                 selectFlagV[indexTemp] = true;// selectFlagV[j.first] 被过滤
            }
            selectFlagV[t] = true; //当前点被保留后，不能再被其他点用于互斥
        }
    }
    isStopTipSearch();
    for(auto& index : remainSupportTipIndexV)
    {
        SupportTip& supportTipTemp = supportTipVCloud[index];
        SupportTipWithRelation& supportTipWithRelationTemp = supportTipWithRelationVCloud[index];
        if(supportTipTemp.attr == LOWEST_VERT_POINT)
        {
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(supportTipWithRelationTemp,supportTipTemp);
            if(!isNewTipsAddSampling)
                m_lowestVertSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
        }
        else if(supportTipTemp.attr ==LOWEST_LINE_POINT)
        {
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(supportTipWithRelationTemp,supportTipTemp);
            if(!isNewTipsAddSampling)
                m_lowestLineSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
        }
        else if(supportTipTemp.attr ==LOWEST_VERT_AROUND_POINT)
        {
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(supportTipWithRelationTemp,supportTipTemp);
            if(!isNewTipsAddSampling)
                m_lowestVertAroundSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
        }
        else if(supportTipTemp.attr ==LOWEST_LINE_AROUND_POINT)
        {
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(supportTipWithRelationTemp,supportTipTemp);
            if(!isNewTipsAddSampling)
                m_lowestLineAroundSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
        }
        else if(supportTipTemp.attr ==LOWEST_FACE_POINT)
        {
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(supportTipWithRelationTemp,supportTipTemp);
            if(supportTipTemp.attrChild == LOWEST_FACE_POINT_Impendency)
            {
                if(!isNewTipsAddSampling)
                    m_lowestFaceImpendencySupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
            }
            else if(supportTipTemp.attrChild == LOWEST_FACE_POINT_NoImpendency)
            {
                if(!isNewTipsAddSampling)
                    m_lowestFaceNoImpendencySupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
            }
        }
        else if(supportTipTemp.attr ==SUPPORT_FACE_POINT)
        {
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(supportTipWithRelationTemp,supportTipTemp);
            if(!isNewTipsAddSampling)
                m_supportAreaSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
        }
        else if(supportTipTemp.attr ==DUNPAI_FACE_POINT)
        {
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(supportTipWithRelationTemp,supportTipTemp);
            if(!isNewTipsAddSampling)
                m_dunpaiSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
        }

    }

    isStopTipSearch();
}


bool TreeSupportSearchTip::addNewTips(MyMesh& mesh,VertLineFaceRelation& spaceRelation,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& preSupportTipDescV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& newSupportTipDescV,std::vector<SupportTip>& supportTipVOut,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescVOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = curConfig.configNew.lowestFaceAnchorDistance;


    SupportTipComparatorWithRelation::updateSpaceRelation(spaceRelation);
    SupportTipComparatorWithRelation::updateDistance(0.001);
    std::unordered_set<SupportTipWithRelation,SupportRelationTipHashCal,SupportTipComparatorWithRelation> tempSet;
    for(auto& tip:preSupportTipDescV)//之前的支撑点绑定信息可以来自于场景导入，可以来自手动支撑的更新，手动支撑中如果只是移动支撑点则暂时不更新绑定信息，手动添加也不更新绑定信息，使用的全是自动支撑时添加的绑定信息。暂时逻辑做成这个样子，后面可以优化。
    {
        tempSet.insert(tip.first);
    }
    for(auto& tip:newSupportTipDescV)
    {
        if(m_processManegerPtr->isNeedStop)
        {
            break;
        }
        {
            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }
        if(tip.first.atrr == LOWEST_VERT_POINT)
        {
            SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);

        }
        else if(tip.first.atrr == LOWEST_VERT_AROUND_POINT)
        {
            SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);

        }
        else if(tip.first.atrr == LOWEST_LINE_POINT)
        {
            SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);

        }
        else if(tip.first.atrr == LOWEST_LINE_AROUND_POINT)
        {
            SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);

        }
        else if(tip.first.atrr == LOWEST_FACE_POINT)
        {
            SupportTipComparatorWithRelation::updateDistance(lowestFaceAnchorDistance);

        }
        else if(tip.first.atrr == SUPPORT_FACE_POINT)
        {
            SupportTipComparatorWithRelation::updateDistance(anchorDistance);

        }
        else
        {
        }
        const auto& res = tempSet.insert(tip.first);
        if(res.second)
        {
            tip.second.tipId = TreeSupportConfigHelper::getTipID();
            supportTipDescVOut.push_back(tip);
            supportTipVOut.push_back(tip.second);
            if(tip.first.atrr == LOWEST_VERT_POINT)
            {
                m_lowestVertSupportPointV.emplace_back(QVector3D((float)tip.second.point[0],(float)tip.second.point[1],(float)tip.second.point[2]),tip.second.tipId);

            }
            else if(tip.first.atrr == LOWEST_VERT_AROUND_POINT)
            {
                m_lowestVertAroundSupportPointV.emplace_back(QVector3D((float)tip.second.point[0],(float)tip.second.point[1],(float)tip.second.point[2]),tip.second.tipId);

            }
            else if(tip.first.atrr == LOWEST_LINE_POINT)
            {
                m_lowestLineSupportPointV.emplace_back(QVector3D((float)tip.second.point[0],(float)tip.second.point[1],(float)tip.second.point[2]),tip.second.tipId);

            }
            else if(tip.first.atrr == LOWEST_LINE_AROUND_POINT)
            {
                m_lowestLineAroundSupportPointV.emplace_back(QVector3D((float)tip.second.point[0],(float)tip.second.point[1],(float)tip.second.point[2]),tip.second.tipId);

            }
            else if(tip.first.atrr == LOWEST_FACE_POINT)
            {
                if(tip.first.atrrChild == LOWEST_FACE_POINT_Impendency)
                    m_lowestFaceImpendencySupportPointV.emplace_back(QVector3D((float)tip.second.point[0],(float)tip.second.point[1],(float)tip.second.point[2]),tip.second.tipId);
                else if(tip.first.atrrChild == LOWEST_FACE_POINT_NoImpendency)
                {
                    m_lowestFaceNoImpendencySupportPointV.emplace_back(QVector3D((float)tip.second.point[0],(float)tip.second.point[1],(float)tip.second.point[2]),tip.second.tipId);

                }
            }
            else if(tip.first.atrr == SUPPORT_FACE_POINT)
            {
                m_supportAreaSupportPointV.emplace_back(QVector3D((float)tip.second.point[0],(float)tip.second.point[1],(float)tip.second.point[2]),tip.second.tipId);

            }
        }
    }
    isStopTipSearch();
    return true;
}
//面片支撑点的初步采样，顶点会作为采样点。
bool TreeSupportSearchTip::samplingFaceTips(MyMesh& mesh, const std::vector<OpenMesh::FaceHandle>& supportArea, std::vector<SupportTip>& faceSamplingPointV)
{
    std::vector<SupportTip> tipv; //存放面片顶点
    OpenMesh::Vec3d seg1P;
    OpenMesh::Vec3d seg2P;

    faceSamplingPointV.clear();
    OpenMesh::Vec3d pTemp;
    OpenMesh::Vec3d normalTemp;

    int faceIndextest = -1;
    int testCnt = 0;
    QVector3D pTest ;
    /*
    OpenMesh::Vec3d dir0;
    OpenMesh::Vec3d val0 ;
    OpenMesh::Vec3d val1 ;
    OpenMesh::Vec3d dir01;
    OpenMesh::Vec3d val01 ;
    OpenMesh::Vec3d val11 ;
*/
    for(auto& faceTemp:supportArea)
    {
        int faceId  = faceTemp.idx();
        tipv.clear();
        normalTemp = mesh.calc_face_normal(faceTemp);
        for(const auto& vertTemp : mesh.fv_range(faceTemp))
        {
            pTemp = mesh.point(vertTemp);
            //tipv.push_back({pTemp,normalTemp,INIT_SUPPORT_TIP_ARR});
            //tipv.emplace_back(pTemp,normalTemp,INIT_SUPPORT_TIP_ARR,faceId);
            tipv.emplace_back(pTemp,normalTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);
            faceSamplingPointV.push_back(tipv[tipv.size()-1]);
        }
        double edgeLen = Math3DHelper::distance(tipv[0].point,tipv[1].point);
        int seg1 = std::ceil(edgeLen/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
       /* OpenMesh::Vec3d dir0 = (tipv[1].point-tipv[0].point);
        OpenMesh::Vec3d val0 = dir0/float(seg1+1);
        OpenMesh::Vec3d val1 = val0 + tipv[0].point;*/
        for(int i=0;i<seg1;i++) //面片内部插点
        {
            seg1P = (tipv[1].point-tipv[0].point)*(float(i+1)/(seg1+1)) + tipv[0].point;
            //seg1P = val1 + val0*i;
            double seg1pToV2Len = Math3DHelper::distance(tipv[2].point,seg1P);
            int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
            /*dir01 = (seg1P-tipv[2].point);
            val01 = dir0/float(seg2+1);
            val11 = val0 + tipv[2].point;*/
            for(int j=0;j<seg2;j++)
            {
                seg2P = (seg1P-tipv[2].point)*(float(j+1)/(seg2+1)) + tipv[2].point;
                //seg2P = val11 + val01*j;
                //faceSamplingPointV.push_back({seg2P,normalTemp,INIT_SUPPORT_TIP_ARR});
                faceSamplingPointV.emplace_back(seg2P,normalTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);
            }
        }
    }

    return true;
}

bool TreeSupportSearchTip::samplingOneFaceTips(MyMesh& mesh,OpenMesh::FaceHandle face, float samplingDensity,std::vector<SupportTip>& faceSamplingPointV)
{
    std::vector<SupportTip> tipv; //存放面片顶点
    OpenMesh::Vec3d pTemp;
    OpenMesh::Vec3d normalTemp;
    OpenMesh::Vec3d seg1P;
    OpenMesh::Vec3d seg2P;
    normalTemp = mesh.calc_face_normal(face);
    int faceId = face.idx();
    for(const auto& vertTemp : mesh.fv_range(face))
    {
        pTemp = mesh.point(vertTemp);
        //tipv.push_back({pTemp,normalTemp});
        tipv.emplace_back(pTemp,normalTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);
        faceSamplingPointV.push_back(tipv[tipv.size()-1]);
    }
    double edgeLen = Math3DHelper::distance(tipv[0].point,tipv[1].point);
    //int seg1 = std::ceil(edgeLen/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
    int seg1 = std::ceil(edgeLen/samplingDensity);
    for(int i=0;i<seg1;i++) //面片内部插点
    {
        seg1P = (tipv[1].point-tipv[0].point)*(float(i+1)/(seg1+1)) + tipv[0].point;
        double seg1pToV2Len = Math3DHelper::distance(tipv[2].point,seg1P);
        //int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
        int seg2 = std::ceil(seg1pToV2Len/samplingDensity);
        for(int j=0;j<seg2;j++)
        {
            seg2P = (seg1P-tipv[2].point)*(float(j+1)/(seg2+1)) + tipv[2].point;
            //faceSamplingPointV.push_back({seg2P,normalTemp});
            faceSamplingPointV.emplace_back(seg2P,normalTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

        }
    }
    return true;

}
bool TreeSupportSearchTip::searchLowestVertAroundFaces(MyMesh& mesh,OpenMesh::VertexHandle centerVert,std::set<OpenMesh::FaceHandle>& faceInBallVecOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    bool reinforceLowestPtsFlag = curConfig.configOld.supportParaBar.reinforceLowestPts;
    //std::set<OpenMesh::FaceHandle> faceInBallVecOut;
    OpenMesh::Vec3d centerVertP = mesh.point(centerVert);
    if(reinforceLowestPtsFlag)
    {
        MeshCommonArg::getBallRegionFacesByVertHandle(mesh,centerVert,reinforceBallR, faceInBallVecOut); //有一种情况，球体半径范围内内环朝下，中环朝上，外环再朝下，这样外环也会被搜索出来加支撑，这种情况认为是合理的。
    }

    return true;
}

bool TreeSupportSearchTip::samplingLowestVertTips(MyMesh& mesh,OpenMesh::VertexHandle centerVert,std::set<OpenMesh::FaceHandle>& faceInBallVecOut,std::vector<SupportTip>& vertAroundTip)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    bool reinforceLowestPtsFlag = curConfig.configOld.supportParaBar.reinforceLowestPts;
    //std::set<OpenMesh::FaceHandle> faceInBallVecOut;
    OpenMesh::Vec3d centerVertP = mesh.point(centerVert);
    //OpenMesh::Vec3d testP(25.5815 ,  -22.161,   25.9186);//splider 触角位置
    OpenMesh::Vec3d testP(-0.420001,   2.238,   8.288); //

    if(Math3DHelper::distance(centerVertP,testP)<0.01) //splider 触角位置的调试
    {
        testP = testP;
    }
    //if(reinforceLowestPtsFlag)
    { //可以参考最低线，也计算不带约束生长寻找的周围面片，这样与 其他性质的区域可以建立更准确的空间关系
        MeshCommonArg::getBallRegionFacesByVertHandle(mesh,centerVert,reinforceBallR, faceInBallVecOut); //有一种情况，球体半径范围内内环朝下，中环朝上，外环再朝下，这样外环也会被搜索出来加支撑，这种情况认为是合理的。
    }
    if(reinforceLowestPtsFlag)
    {
        std::vector<SupportTip> faceSamplingPointV;
        OpenMesh::Vec3d verticalDir(0,0,-1);
        for(auto& faceTemp:faceInBallVecOut)
        {
            if(mesh.texture_index(faceTemp) == UP_FACE_INDEX)
                continue;
            OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);
            if(Math3DHelper::dotProduct(fnTemp,verticalDir) < std::cos(Math3DHelper::angleToRadian(60)) ) //大于75 度的面片不添加加强点
            {
                continue;
            }
            samplingOneFaceTips(mesh,faceTemp,0.1f, faceSamplingPointV);
        }

        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
            //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));

        SupportTipComparator::updateDistance(lowestAnchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;

        SupportTip supportCenterTip(centerVertP,OpenMesh::Vec3d(0,0,0),INIT_SUPPORT_TIP_ARR,-1,-1);
        tempSet.insert(supportCenterTip); //暂时存入当前最低点，用于加强点的互斥
        bool isPrint = false;
        for(auto& supportPTemp: faceSamplingPointV)
        {
            if(Math3DHelper::distance(supportPTemp.point,centerVertP) > reinforceBallR)
                continue;
            if(supportPTemp.point[2] < centerVertP[2]) //中心点以下的点作为加强点没有意义
                continue;
            const auto& res = tempSet.insert(supportPTemp);
            if(res.second)
            {
                /* // 01-kg-f-greatsword-3-helmed-repaired-1_caijian.stl 最低点的加强点出现紧靠的问题调查
                OpenMesh::Vec3d testPTemp(-0.369,   3.359,   9.692 );
                if(Math3DHelper::distance(testPTemp,supportPTemp.point)<0.01)
                {
                    testPTemp = testPTemp;
                    isPrint = true;
                }
                */
                vertAroundTip.push_back(supportPTemp);
            }

        }
        if(isPrint)
        {
            std::vector<QVector3D> pointVec;
            for(auto& supportTip:vertAroundTip)
            {
                    pointVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
            }
            pointVec.emplace_back(centerVertP[0],centerVertP[1],centerVertP[2]);
            MeshCommonArg::writePoints( pointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVertAndAroundTest.obj");
        }
    }



    return true;
}
bool TreeSupportSearchTip::getBoundaryPathsSamplingPoint(TreeSupportLib_ClipperLib::Paths& paths,std::vector<std::vector<OpenMesh::Vec3d>>& contoursOut)
{
    std::vector<std::vector<std::vector<OpenMesh::Vec3d>> > classifyContoursVec;
    constexpr float kScale = 1.0e6f;

    std::vector<std::vector<OpenMesh::Vec3d>> contoursPath;
    for(auto& path:paths)
    {
        std::vector<OpenMesh::Vec3d> contour;
        for(auto& p:path)
        {
            OpenMesh::Vec3d point = {p.X/kScale,p.Y/kScale,0};
            contour.push_back(std::move(point));
        }
        contoursPath.push_back(std::move(contour));
    }
      //classifyContoursVec.push_back(std::move(contours));

    {
        //std::vector<std::vector<OpenMesh::Vec3d>> contoursOut;
        for(auto& path:contoursPath)
        {
            std::vector<OpenMesh::Vec3d> contour;
            for(int i=0;i<path.size();i++)
            {
                OpenMesh::Vec3d& pCur = path[i];
                OpenMesh::Vec3d& pNext = path[(i+1)%path.size()];
                std::vector<OpenMesh::Vec3d> linePointVec;
                Math3DHelper::getLinePoint(pCur,pNext,linePointVec);
                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(contour) );
            }
            contoursOut.push_back(std::move(contour));
        }
    }
    return true;

}

bool TreeSupportSearchTip::getBoundarySamplingPoint(std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<OpenMesh::Vec3d>& pointVec)
{
    std::vector<std::vector<std::vector<OpenMesh::Vec3d>> > classifyContoursVec;
    constexpr float kScale = 1.0e6f;
    for(auto& paths:classifyContoursPolygonVec)
    {
        std::vector<std::vector<OpenMesh::Vec3d>> contours;
        for(auto& path:paths)
        {
            std::vector<OpenMesh::Vec3d> contour;
            for(auto& p:path)
            {
                OpenMesh::Vec3d point = {p.X/kScale,p.Y/kScale,0};
                contour.push_back(std::move(point));
            }
            contours.push_back(std::move(contour));
        }
        classifyContoursVec.push_back(std::move(contours));
    }
    std::vector<std::vector<std::vector<OpenMesh::Vec3d>> > contoursVec;
    for(auto& paths:classifyContoursVec)
    {
        std::vector<std::vector<OpenMesh::Vec3d>> contours;
        for(auto& path:paths)
        {
            std::vector<OpenMesh::Vec3d> contour;
            for(int i=0;i<path.size();i++)
            {
                OpenMesh::Vec3d& pCur = path[i];
                OpenMesh::Vec3d& pNext = path[(i+1)%path.size()];
                std::vector<OpenMesh::Vec3d> linePointVec;
                Math3DHelper::getLinePoint(pCur,pNext,linePointVec);
                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(contour) );
                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
            }
            contours.push_back(std::move(contour));
        }
        contoursVec.push_back(std::move(contours));
    }
    return true;

}
//射线探测的方式再判断是否为 稳定的自支撑线 isInsideSelfSupportOpenContourByRayDetection
//中空内壁的支撑线判断稳定性，支撑线段中点向模型内部垂直该线段方向进行采样偏置，偏置的点向下向上做射线，探测内部环境以判断是否线段稳定
bool TreeSupportSearchTip::isInsideSelfSupportOpenContourByRayDetection(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceAreaIndex,int noImdepencyOpenboundaryIndex)
{
    if(faceAreaIndex==96)
        faceAreaIndex = faceAreaIndex;
    float thresholdValue = 2.f; // 0.2f; //2.f;
    int stableHfCnt = 0;
    std::vector<QVector3D> pointVec;
    std::set<OpenMesh::FaceHandle> frontFaceSet;
    std::set<OpenMesh::FaceHandle> backFaceSet;
    double wholeLen = MeshCommonArg::calLineLen( mesh, noImdepencyOpenboundary);
    double stableLenSum = 0.f;
    for(int i=0;i<noImdepencyOpenboundary.size();i++)
    {
        OpenMesh::HalfedgeHandle hf = noImdepencyOpenboundary[i];
        OpenMesh::VertexHandle fromV = mesh.from_vertex_handle(hf);
        OpenMesh::VertexHandle toV = mesh.to_vertex_handle(hf);
        OpenMesh::Vec3d fromVP = mesh.point(fromV);
        OpenMesh::Vec3d toVP = mesh.point(toV);
        OpenMesh::Vec3d middlePTemp = (fromVP+toVP)/2;
        OpenMesh::Vec3d hfDirTemp = toVP - fromVP;
        QVector3D middleP(middlePTemp[0],middlePTemp[1],middlePTemp[2]);
        QVector3D hfDir(hfDirTemp[0],hfDirTemp[1],hfDirTemp[2]);
        QVector3D upDir(0,0,1);
        QVector3D insideModelDir = Math3DHelper::crossProduct(upDir,hfDir);
        insideModelDir.normalize(); //insideModelDir 方向上获取射线起点的采样点，采样的深度为 2.f
        float length = 4.f;
        int rayNum = 40;
        float step = length/rayNum;
        bool isStableHf =false;
        for(int rayIndex=1;rayIndex<rayNum;rayIndex++) //自身当前出发点不要去探测
        {
            QVector3D ray_origin =middleP + insideModelDir*(step*rayIndex);
            ray_origin[2] -= 1e-1; //向下降一点点，否则可能计算得到的交面会是自身出发点所在的面片。
            QVector3D ray_direction(0,0,-1);
            QVector3D ray_Updirection(0,0,1);
            for(int t=0;t<10;t++)
            {
                QVector3D tempP = ray_origin + ray_direction* 0.2f*t;
                pointVec.push_back(tempP);
            }

            size_t intersect_id;
            QVector3D intersect_pt;
            bool isHitFront;
            bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,isHitFront);
            // （magic_2_full_figure 甲壳虫模型的四肢做例子）内环支撑线更需要考虑这种情况，因为有时候中空区域在悬垂区域偏上的位置，这是蔓延结束后返回false，紧接着会补充射线探测，射线探测则可能探测到悬垂区域比较深的位置。
            if(res) //内环支撑线可能探测延伸到中空区域对岸，打到自己当前的悬垂区域，这种情况发生之前如果还没有判断为稳定支撑线则直接判定为非稳定，结束探测
            {
                OpenMesh::FaceHandle faceIntersect(intersect_id);

                if(std::find(supportArea.begin(),supportArea.end(),faceIntersect) != supportArea.end() )
                { //支撑线被当前自身区域支撑着，自己区域向支撑线提供支撑效果肯定不行，因为可以通过锚点间距实现这种功效
                    isStableHf = false;
                    break;
                }
            }

            if(res && !isHitFront ) // 向下打在面片背面，计算高度，超出阈值的则说明这段厚度足以提供该支撑线的稳定性
            {
                backFaceSet.insert(OpenMesh::FaceHandle((int)intersect_id));

                float dis = Math3DHelper::distance(intersect_pt,ray_origin);
                if(dis > thresholdValue) //有一定的厚度区域则认为是稳定的支撑线 , 实际调试中发现中空区域可以是朝下的面片且又不属于悬垂面，且又有一定倾斜度，导致这个探测会深度大于 thresholdValue，而误判为合理的支撑线，可以考虑对中空区域做面积上的过滤，面积小于阈值的中空区域直接过滤上面的支撑线
                {
                    isStableHf = true;
                    break;
                }
                else //再或者 射线落在的区域是悬垂区域或者水平区域，因为悬垂区域或水平区域会有支撑，支撑能使得这个区域稳定
                {
                    // 面片的属性不代表这个面片就会是悬垂区域或者最低面区域，因为还涉及到过滤面片，过滤最小面积区域，这样会容易造成细节上的错误
                     //特别对于中空区域，不要宁可不指望落在最低区域去提供这种扩张，也不能因此带来bug。
                    OpenMesh::FaceHandle intersectFace(intersect_id);
                    int faceArr = mesh.texture_index(intersectFace);
                    if(faceArr == SUPPORT_FACE_INDEX || faceArr == LOWEST_FACE_INDEX) //此处可以进一步找到所在的悬垂区域或者最低面区域，判断这个区域的面积需要足够大，保证这个区域不会因为太小而过滤不加支撑？？？
                    {
                        if(belowMinAreaSupportFaceSetIn.find(intersectFace) ==belowMinAreaSupportFaceSetIn.end() &&
                                belowMinAreaLowestFaceSetIn.find(intersectFace) ==belowMinAreaLowestFaceSetIn.end() ) //没有落在被过滤的区域， 合并最低面悬垂面的逻辑后可能没落在 belowMinAreaSupportFaceSetIn，但落在了 belowMinAreaLowestFaceSetIn 中，这时最多也就是丧失一条自支撑线段的稳定性判断，错误判断为非稳定的，导致多几根支撑而已，评估下来影响不大
                        {
                            //实际调试韶钢模型中发现最低面上的中空内壁支撑线模块只有一次进入这个逻辑产生了支撑线判定为稳定，所以这类情况对最低面中空区域的内壁支撑线基本不起作用
                            //射线打到中空区域的 其他最低面，悬垂面，且该区域不是被过滤的最小面积区域，那么那么这个区域可以提供稳定支撑力量
                            isStableHf = true;
                            break;
                        }

                    }

                }
            }
            else if(res) //打在正面上 //自由女生模型自测中发现模型修复得不够好，导致存在射线向下打在面片法向朝上的面片上，需要兼容下这种从模型内部向下打射线打在模型正面面片上的异常情况。
            {
                frontFaceSet.insert(OpenMesh::FaceHandle((int)intersect_id));
                size_t intersect_idTemp;
                QVector3D intersect_ptTemp;
                bool isHitFrontTemp;
                bool resTemp = collisionCheckHelpler->intersect(ray_origin,ray_Updirection,intersect_idTemp,intersect_ptTemp,isHitFrontTemp);
                if(resTemp && !isHitFrontTemp)//向上打到面片背面 也能说明这个射线起始点在模型内部
                {
                    //射线起点从模型内部出发，向下打在正面面片上 的情况
                    float disTemp = Math3DHelper::distance(intersect_pt,ray_origin);//起点与向下打射线的交点
                    if(disTemp > thresholdValue) //探测得到的距离值最长的值 也还是 太短 的情况下，这个内环支撑线认为是不稳定的。
                    {
                        isStableHf = true;
                        break;
                    }
                }
                else
                {
                   // break; //已经穿出到模型外部去了,可以结束当次探测了  ,晚些考虑这个问题
                }
            }
        }
        if(isStableHf)
        {
            stableHfCnt++; //稳定的边 进行计数
            stableLenSum += mesh.calc_edge_length(hf);
        }
    }
    /*
    {
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContourByRayDetection_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(noImdepencyOpenboundaryIndex);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContourByRayDetectionFrontFace_";
        pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(noImdepencyOpenboundaryIndex);
        pathTemp1 += ".obj";
        MeshCommonArg::writeOutFaceSet(mesh,frontFaceSet,pathTemp1.toStdString());
        QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContourByRayDetectionBackFace_";
        pathTemp2 +=QString::number(faceAreaIndex) +"_"+ QString::number(noImdepencyOpenboundaryIndex);
        pathTemp2 += ".obj";
        MeshCommonArg::writeOutFaceSet(mesh,backFaceSet,pathTemp2.toStdString());
    }
    */


    float scaleValue = ((float)stableHfCnt) / noImdepencyOpenboundary.size();
    scaleValue = stableLenSum / wholeLen;
    //韶钢模型调参修改成 0.2, 发现几乎对支撑数量没有影响
    if(scaleValue> 0.4) // 稳定的半边数量所占比例满足即认为是稳定的 支撑线, 不稳定的支撑线有多大概率误判断为稳定？？取边上的顶点其实也就基本够了。
        return true;
    return false;
}

bool TreeSupportSearchTip::isOutsideSelfSupportOpenContourByRayDetection(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceAreaIndex,int noImdepencyOpenboundaryIndex)
{
    if(faceAreaIndex==96)
        faceAreaIndex = faceAreaIndex;
    float thresholdValue = 2.f;//0.2f; //1.f; //0.2f; // 2.f;
    int stableHfCnt = 0;
    std::vector<QVector3D> pointVec;
    std::set<OpenMesh::FaceHandle> frontFaceSet;
    std::set<OpenMesh::FaceHandle> backFaceSet;
    double wholeLen = MeshCommonArg::calLineLen( mesh, noImdepencyOpenboundary);
    double stableLenSum = 0.f;
    for(int i=0;i<noImdepencyOpenboundary.size();i++)
    {
        OpenMesh::HalfedgeHandle hf = noImdepencyOpenboundary[i];
        OpenMesh::VertexHandle fromV = mesh.from_vertex_handle(hf);
        OpenMesh::VertexHandle toV = mesh.to_vertex_handle(hf);
        OpenMesh::Vec3d fromVP = mesh.point(fromV);
        OpenMesh::Vec3d toVP = mesh.point(toV);
        OpenMesh::Vec3d middlePTemp = (fromVP+toVP)/2;
        OpenMesh::Vec3d hfDirTemp = toVP - fromVP;
        QVector3D middleP(middlePTemp[0],middlePTemp[1],middlePTemp[2]);
        QVector3D hfDir(hfDirTemp[0],hfDirTemp[1],hfDirTemp[2]);
        QVector3D upDir(0,0,1);
        QVector3D insideModelDir = Math3DHelper::crossProduct(upDir,hfDir); //insideModelDir 水平方向，朝模型内部一侧方向
        insideModelDir.normalize(); //insideModelDir 方向上获取射线起点的采样点，采样的深度为 2.f
        float length = 4.f; //外围支撑线探测周围远些，但需要连续在模型内部探测，这样解决韶钢模型探测范围不足导致增加很多支撑的问题。
        int rayNum = 40;
        float step = length/rayNum;
        bool isStableHf =false;
        for(int rayIndex=1;rayIndex<rayNum;rayIndex++) //自身当前出发点不要去探测
        {
            QVector3D ray_origin =middleP + insideModelDir*(step*rayIndex);
            ray_origin[2] -= 1e-2; //向下降一点点，否则可能计算得到的交面会是自身出发点所在的面片。
            QVector3D ray_direction(0,0,-1);
            QVector3D ray_Updirection(0,0,1);
            for(int t=0;t<10;t++)
            {
                QVector3D tempP = ray_origin + ray_direction* 0.2f*t;
                pointVec.push_back(tempP);
            }

            size_t intersect_id;
            QVector3D intersect_pt;
            bool isHitFront;
            bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,isHitFront);
            //在不规则的外边缘上，这种探测横跨到弯曲的自身悬垂区域会很正常，不需要像内侧支撑线那样做这种判断
            /*
            if(res)
            {
                OpenMesh::FaceHandle faceIntersect(intersect_id);

                if(std::find(supportArea.begin(),supportArea.end(),faceIntersect) != supportArea.end() )
                { //支撑线被当前自身区域支撑着，自己区域向支撑线提供支撑效果肯定不行，因为可以通过锚点间距实现这种功效
                    isStableHf = false;
                    break;
                }
            }
            */
            // 外环支撑线 探测得到的距离值最长的值 也还是 比较短 的情况下，这个外环支撑线可能是稳定的，需要详细再考量

            if(res && !isHitFront ) //自由女生模型自测中发现模型修复得不够好，导致存在射线向下打在面片法向朝上的面片上，需要兼容下这种从模型内部向下打射线打在模型正面面片上的异常情况。
            {
                backFaceSet.insert(OpenMesh::FaceHandle((int)intersect_id));

                float dis = Math3DHelper::distance(intersect_pt,ray_origin);
                if(dis > thresholdValue) //有一定的厚度区域则认为是稳定的支撑线
                {
                    isStableHf = true;
                    break;
                }
                else //再或者 射线落在的区域是悬垂区域或者水平区域，因为悬垂区域或水平区域会有支撑，支撑能使得这个区域稳定
                {
                     //将探测宽度延伸到 4.f， 指望着出现一个探测足够深的地方，若这样的地方都没有，就认为是不稳定的支撑线，不要报这种极端的希望，否则返回容易引入bug
                    int faceArr = mesh.texture_index(OpenMesh::FaceHandle(intersect_id));
                    OpenMesh::FaceHandle intersectFace(intersect_id);
                    if(faceArr == SUPPORT_FACE_INDEX || faceArr == LOWEST_FACE_INDEX) //此处可以进一步找到所在的悬垂区域或者最低面区域，判断这个区域的面积需要足够大，保证这个区域不会因为太小而过滤不加支撑？？？
                    { //悬垂区域也可能是被过滤的那种
                        if( belowMinAreaSupportFaceSetIn.find(intersectFace) ==belowMinAreaSupportFaceSetIn.end() &&
                                belowMinAreaLowestFaceSetIn.find(intersectFace) ==belowMinAreaLowestFaceSetIn.end()  ) //没有落在被过滤的区域
                        {//没有落在被过滤的区域，且也没有落在自己当前的支撑区域，那就说明周围有让当前支撑线稳定的区域
                            if( std::find(supportArea.begin(),supportArea.end(),intersectFace) == supportArea.end() ) //没有落在自己当前的支撑区域
                            {
                                //外环支撑线的向模型内部探测过程中，如果探测到落在非当前被探测区域的  悬垂或最低面区域，则认为这个被探测相交的区域有稳定性，能提供稳定的支撑效果。
                                if(dis>0.1f) //需要产生一定的高度落差才认为悬垂区域对当前的区域有一定的支撑效果，若高度差不够则认为是轻微的表面形态误差，并不能产生实质的支撑效果
                                {
                                     isStableHf = true;
                                     break;
                                }

                            }

                            //实际调试韶钢模型中发现最低面上的中空内壁支撑线模块只有一次进入这个逻辑产生了支撑线判定为稳定，所以这类情况对最低面中空区域的内壁支撑线基本不起作用
                            //射线打到中空区域的 其他最低面，悬垂面，且该区域不是被过滤的最小面积区域，那么那么这个区域可以提供稳定支撑力量
                            //isStableHf = true;
                           // break;
                        }
                    }

                }
            }
            else if(res) //打在正面上
            {
                frontFaceSet.insert(OpenMesh::FaceHandle((int)intersect_id));
                size_t intersect_idTemp;
                QVector3D intersect_ptTemp;
                bool isHitFrontTemp;
                bool resTemp = collisionCheckHelpler->intersect(ray_origin,ray_Updirection,intersect_idTemp,intersect_ptTemp,isHitFrontTemp);
                if(resTemp && !isHitFrontTemp) //向上打在模型的背面，说明是从模型内部射出的射线
                {
                    //射线起点从模型内部出发(因为向上打在反面)，向下打在正面面片上 的情况
                    float disTemp = Math3DHelper::distance(intersect_pt,ray_origin);
                    if(disTemp > thresholdValue)
                    {
                        isStableHf = true;
                        break;
                    }
                }
                else // resTemp false  或者 resTemp==true && isHitFrontTemp
                {

                    // splider_丢失最低点 模型可以在这个地方优化，但会影响到韶钢模型，准确原因将来可以继续深度调查，目前采取方案是 对最低面小于最小面积值时的形状做约束，长条形的则当成普通最低面处理，另外也可以考虑不再使用最低面的最小面积值这个变量
                    float disTemp = Math3DHelper::distance(intersect_pt,ray_origin);
                    //if(disTemp > 0.1f && rayIndex<rayNum/2)//0.1f   2*1e-2 // 上述有 ray_origin[2] -= 1e-2; ,如果ray_origin 向上打射线的交点 超出 2*1e-2 则遇到了不能支撑ray_origin 位置的区域，所以这段支撑线段不稳定
                    if(disTemp > 0.1f) //  spider 背部盔壳悬空的最低处位置，探测时探测点发生悬空
                    {
                        //这个细节逻辑暂时只考虑外侧自支撑线，内侧暂时不考虑
                        // rayIndex<rayNum/2 超出 rayNum/2  则认为这么远的距离会存在中间某个地方会加上支撑提供稳定性
                        break;
                    }
                    //放开 break 会导致 韶钢模型增多支撑
                   // break; //已经穿出到模型外部去了,可以停止当次探测了,,  spider_丢失最低点 模型的背部盔甲丢失了最低点支撑，最低面小于最小面积。
                    //探测到模型外面并不能说明当前支撑线段就不稳定，但至少在探测执行到这行代码之前没有被判定为稳定，否则就会退出for循环
                    //spider_丢失最低点 因为这个模型才放开的 break;,之前是注释掉的，这行代码放开最多就是原先稳定的自支撑线被修改为不稳定自支撑线，从而被过滤取消自支撑作用，这样最多就是多一些支撑。
                }

            }

        }
        if(isStableHf)
        {
            stableHfCnt++; //稳定的边 进行计数
            stableLenSum += mesh.calc_edge_length(hf);
        }
    }
    /*
    {
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContourByRayDetection_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(noImdepencyOpenboundaryIndex);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContourByRayDetectionFrontFace_";
        pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(noImdepencyOpenboundaryIndex);
        pathTemp1 += ".obj";
        MeshCommonArg::writeOutFaceSet(mesh,frontFaceSet,pathTemp1.toStdString());
        QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContourByRayDetectionBackFace_";
        pathTemp2 +=QString::number(faceAreaIndex) +"_"+ QString::number(noImdepencyOpenboundaryIndex);
        pathTemp2 += ".obj";
        MeshCommonArg::writeOutFaceSet(mesh,backFaceSet,pathTemp2.toStdString());
    }
    */


    float scaleValue = ((float)stableHfCnt) / noImdepencyOpenboundary.size();
    scaleValue = stableLenSum / wholeLen;
    if(scaleValue> 0.4) // 稳定的半边数量所占比例满足即认为是稳定的 支撑线, 不稳定的支撑线有多大概率误判断为稳定？？取边上的顶点其实也就基本够了。
        return true;
    return false;
}

//这个目前会被悬垂区域和 最低面区域共同使用，需要审视逻辑？？
//悬垂区域这个函数执行并不会增多太多支撑，但最低面区域执行会增多很多支撑，调查最低面的情况
bool TreeSupportSearchTip::filterSelfSupportOpenContour(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportArea,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenboundaryResVec,std::set<int>& insideNoImdepencyboundaryIndexSet,std::vector<int>& validNoImdepencyOpenboundaryIndexV,int faceAreaIndex)
{
    #ifdef NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR
    if(faceAreaIndex==1)
    {

        std::vector<QVector3D> noImdepencyOpenboundaryInfilterSelfSupportAll;
        for(int i=0;i<noImdepencyOpenboundaryResVec.size();i++)
        {
            std::vector<QVector3D> noImdepencyOpenboundaryInfilterSelfSupport;
            {//外侧支撑线打印
                std::vector<QVector3D> line;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,noImdepencyOpenboundaryResVec[i],line);
                {
                    //std::vector<QVector3D> pointVec;
                    std::vector<QVector3D> pointxyVec;
                    //auto& line = validNoImdepencyOpenContourVec[0];
                    for(int index=0;index<line.size();index++)
                    {
                        if(index==(line.size()-1)) //不是封闭的
                            continue;
                        QVector3D& p = line[index];
                        noImdepencyOpenboundaryInfilterSelfSupport.emplace_back(p[0],p[1],p[2]);
                        noImdepencyOpenboundaryInfilterSelfSupportAll.emplace_back(p[0],p[1],p[2]);
                        OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                        QVector3D& pNext = line[(index+1)%line.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        noImdepencyOpenboundaryInfilterSelfSupport.emplace_back(p[0],p[1],p[2]);
                        noImdepencyOpenboundaryInfilterSelfSupportAll.emplace_back(p[0],p[1],p[2]);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(noImdepencyOpenboundaryInfilterSelfSupport) );
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(noImdepencyOpenboundaryInfilterSelfSupportAll) );

                        OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                        QVector3D& pNext2 = line[(index+1)%line.size()];
                        OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                        std::vector<QVector3D> linePointVec2;
                        Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                        pointxyVec.emplace_back(p[0],p[1],0);
                        std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                    }
                    QString pathTemp3 = "E:\\zyl\\modelData\\supportModelData\\outputData\\noImdepencyOpenboundaryInfilterSelfSupport_";
                    pathTemp3 += QString::number(faceAreaIndex)+"_";
                    pathTemp3 += QString::number(i);
                    pathTemp3 += "_.obj";
                    MeshCommonArg::writePoints( noImdepencyOpenboundaryInfilterSelfSupport,pathTemp3.toStdString());

                }
            }
        }
        QString pathTemp3 = "E:\\zyl\\modelData\\supportModelData\\outputData\\noImdepencyOpenboundaryInfilterSelfSupportAll_";
        pathTemp3 += QString::number(faceAreaIndex);
        pathTemp3 += "_.obj";
        MeshCommonArg::writePoints( noImdepencyOpenboundaryInfilterSelfSupportAll,pathTemp3.toStdString());
    }
#endif
    std::vector<QVector3D> pointVecOutside;
    std::vector<QVector3D> pointVecInsideManyan;
    std::vector<QVector3D> pointVecInsideCray;
    for(int i=0;i<noImdepencyOpenboundaryResVec.size();i++)
    {
        //if(noImdepencyOpenboundaryResVec[i].size() <=1) //一条半边构成的自支撑线
         //   continue;
    /*
        if(faceAreaIndex==1 && (i==6 || i==2 || i==3 ||i==4 ||i==5 ||i==7 ||i==8 ||i==11))
        {
            continue;
        }
        if(faceAreaIndex==1 && (i==14 || i==17 || i==18 ||i==19 ||i==20 ||i==21 ||i==22 ||i==23))
         {
            continue;
        }
        if(faceAreaIndex==1 && (i==24 || i==25 || i==0  ))
        {
            continue;
        }
        if(faceAreaIndex==1 && (i==1 )) //i==9 || i==1
        {
            continue;
        }
        if(true && faceAreaIndex==1 && (i==10 ||i==13))
        {
            continue;
        }
        if(faceAreaIndex==1 && (i==9 )) //i==9 || i==1
        {
            //continue;
            i=i;
        }
        */
        float len = MeshCommonArg::calLineLen(mesh,noImdepencyOpenboundaryResVec[i]);
        if(len< 0.2f) //太短的线舍弃
            continue;
        if(insideNoImdepencyboundaryIndexSet.find(i) != insideNoImdepencyboundaryIndexSet.end()) //只悬垂区域内边缘处理
        {

            // 对悬垂区域中空内壁上的 支撑线进行生长，决定是否过滤这类支撑线
            bool res = isSelfSupportOpenContour( mesh,supportArea,noImdepencyOpenboundaryResVec[i],faceAreaIndex,i); //封闭退出的类型增加，若封闭退出则不需要补充探测？？？？
            if(res)
            {
                validNoImdepencyOpenboundaryIndexV.push_back(i); //向下蔓延有一定距离，所以是有效支撑线
#ifdef NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR

                {//外侧支撑线打印
                    std::vector<QVector3D> line;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,noImdepencyOpenboundaryResVec[i],line);
                    {
                        //std::vector<QVector3D> pointVec;
                        std::vector<QVector3D> pointxyVec;
                        //auto& line = validNoImdepencyOpenContourVec[0];
                        for(int index=0;index<line.size();index++)
                        {
                            if(index==(line.size()-1)) //不是封闭的
                                continue;
                            QVector3D& p = line[index];
                            pointVecInsideManyan.emplace_back(p[0],p[1],p[2]);
                            OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                            QVector3D& pNext = line[(index+1)%line.size()];
                            OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                            std::vector<QVector3D> linePointVec;
                            Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                            pointVecInsideManyan.emplace_back(p[0],p[1],p[2]);
                            std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVecInsideManyan) );
                            OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                            QVector3D& pNext2 = line[(index+1)%line.size()];
                            OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                            std::vector<QVector3D> linePointVec2;
                            Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                            pointxyVec.emplace_back(p[0],p[1],0);
                            std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                        }

                    }
                }
#endif
            }
            else
            {

                bool res2 = isInsideSelfSupportOpenContourByRayDetection(mesh,supportArea,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetIn,noImdepencyOpenboundaryResVec[i],faceAreaIndex,i);
                if(res2)
                {
                    validNoImdepencyOpenboundaryIndexV.push_back(i);
#ifdef NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR

                {//外侧支撑线打印
                    std::vector<QVector3D> line;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,noImdepencyOpenboundaryResVec[i],line);
                    {
                        //std::vector<QVector3D> pointVec;
                        std::vector<QVector3D> pointxyVec;
                        //auto& line = validNoImdepencyOpenContourVec[0];
                        for(int index=0;index<line.size();index++)
                        {
                            if(index==(line.size()-1)) //不是封闭的
                                continue;
                            QVector3D& p = line[index];
                            pointVecInsideCray.emplace_back(p[0],p[1],p[2]);
                            OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                            QVector3D& pNext = line[(index+1)%line.size()];
                            OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                            std::vector<QVector3D> linePointVec;
                            Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                            pointVecInsideCray.emplace_back(p[0],p[1],p[2]);
                            std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVecInsideCray) );
                            OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                            QVector3D& pNext2 = line[(index+1)%line.size()];
                            OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                            std::vector<QVector3D> linePointVec2;
                            Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                            pointxyVec.emplace_back(p[0],p[1],0);
                            std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                        }

                    }
                }
#endif
                }
            }
        }
        else
        {

#ifdef NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR

                {//外侧支撑线打印
                    std::vector<QVector3D> line;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,noImdepencyOpenboundaryResVec[i],line);
                    {
                        //std::vector<QVector3D> pointVec;
                        std::vector<QVector3D> pointxyVec;
                        //auto& line = validNoImdepencyOpenContourVec[0];
                        for(int index=0;index<line.size();index++)
                        {
                            if(index==(line.size()-1)) //不是封闭的
                                continue;
                            QVector3D& p = line[index];
                            pointVecOutside.emplace_back(p[0],p[1],p[2]);
                            OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                            QVector3D& pNext = line[(index+1)%line.size()];
                            OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                            std::vector<QVector3D> linePointVec;
                            Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                            pointVecOutside.emplace_back(p[0],p[1],p[2]);
                            std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVecOutside) );

                            OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                            QVector3D& pNext2 = line[(index+1)%line.size()];
                            OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                            std::vector<QVector3D> linePointVec2;
                            Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                            pointxyVec.emplace_back(p[0],p[1],0);
                            std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                        }

                    }
                }
#endif

            //外边缘也不是一定就是稳定支撑线
            bool res2 = isOutsideSelfSupportOpenContourByRayDetection(mesh,supportArea,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetIn,noImdepencyOpenboundaryResVec[i],faceAreaIndex,i);
            if(res2)
            {
                validNoImdepencyOpenboundaryIndexV.push_back(i);
            }

            //validNoImdepencyOpenboundaryIndexV.push_back(i);
        }

    }
#ifdef NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR
    QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\filterSelfSupportOpenContour_Outside";
    pathTemp += QString::number(faceAreaIndex);
    pathTemp += ".obj";
    MeshCommonArg::writePoints( pointVecOutside,pathTemp.toStdString());
    QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\filterSelfSupportOpenContour_InsideManyan";
    pathTemp2 += QString::number(faceAreaIndex);
    pathTemp2 += ".obj";
    MeshCommonArg::writePoints( pointVecInsideManyan,pathTemp2.toStdString());
    QString pathTemp3 = "E:\\zyl\\modelData\\supportModelData\\outputData\\filterSelfSupportOpenContour_InsideCray";
    pathTemp3 += QString::number(faceAreaIndex);
    pathTemp3 += ".obj";
    MeshCommonArg::writePoints( pointVecInsideCray,pathTemp3.toStdString());
#endif
    return true;
}
//这个函数暂时部分内外边缘上的支撑线，但因为基本作废不用
bool TreeSupportSearchTip::filterSelfSupportOpenContourForLowestFaceArea(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& faceArea,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenboundaryResVec,std::vector<int>& validNoImdepencyOpenboundaryIndexV)
{
    std::set<OpenMesh::FaceHandle> belowMinAreaSupportFaceSetIn;
    std::set<OpenMesh::FaceHandle> belowMinAreaLowestFaceSetIn;
    for(int i=0;i<noImdepencyOpenboundaryResVec.size();i++)
    {
        {
            bool res = isSelfSupportOpenContour( mesh,faceArea,noImdepencyOpenboundaryResVec[i],-1,i);
            if(res)
                validNoImdepencyOpenboundaryIndexV.push_back(i);
            else
            {
                bool res2 = isInsideSelfSupportOpenContourByRayDetection(mesh,faceArea,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetIn,noImdepencyOpenboundaryResVec[i],-1,i);
                if(res2)
                {
                    validNoImdepencyOpenboundaryIndexV.push_back(i);
                }
            }
        }

    }
    return true;
}
bool TreeSupportSearchTip::isSelfSupportOpenContour(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& faceArea,std::vector<OpenMesh::HalfedgeHandle>& noImdepencyOpenboundary,int faceAreaIndex,int noImdepencyOpenboundaryIndex)
{
    static int cnt = 0;
    cnt++;
    std::set<OpenMesh::FaceHandle> seedFaceSet;
    std::set<OpenMesh::FaceHandle> growFaceSet;
    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;



    std::vector<OpenMesh::FaceHandle> selectedTrueFaceSet;
    for(auto& faceTemp:faceArea)
    {
        mesh.status(faceTemp).set_selected(true);
        selectedTrueFaceSet.push_back(faceTemp);
    }
    double maxDoubleValue =  std::numeric_limits<double>::max();
    OpenMesh::Vec3d contourMinV(0,0,maxDoubleValue);
    for(auto& hfTemp:noImdepencyOpenboundary)
    {
        OpenMesh::VertexHandle fromV =  mesh.from_vertex_handle(hfTemp);
        OpenMesh::VertexHandle toV =  mesh.to_vertex_handle(hfTemp);
        OpenMesh::Vec3d fromVp = mesh.point(fromV);
        OpenMesh::Vec3d toVp = mesh.point(toV);
        if(contourMinV[2]>fromVp[2])
            contourMinV = fromVp;
        if(contourMinV[2]>toVp[2])
            contourMinV = toVp;
        OpenMesh::FaceHandle faceTemp = mesh.face_handle(hfTemp);
        growFaceSet.insert(faceTemp);
        mesh.status(faceTemp).set_selected(true); //拦住种子向上生长
        selectedTrueFaceSet.push_back(faceTemp);

        OpenMesh::HalfedgeHandle hfOpposite = mesh.opposite_halfedge_handle(hfTemp);
        OpenMesh::FaceHandle faceOpposite = mesh.face_handle(hfOpposite);
        if(faceOpposite.is_valid()) //对象面是悬垂面的支撑面，不能这个时候设置状态，否则无法向下生长
        {
            //mesh.status(faceOpposite).set_selected(true);
            seedFaceSet.insert(faceOpposite); // faceOpposite 一定能撑住 faceTemp，因为输入的line 就是自支撑线
            growFaceSet.insert(faceOpposite);
        }
    }
    OpenMesh::Vec3d growAreaMinV(0,0,maxDoubleValue);
    bool isGrowOutThreshold = false;

    while(seedFaceSet.size()) //向下蔓延到不能延伸时则可能是封闭的中空区域，也可能是复杂地形遇到需要短暂上升的区域，需要外层再借助射线探测方法
    {
        auto itr = seedFaceSet.begin();
        OpenMesh::FaceHandle faceSeed = *itr;
        seedFaceSet.erase(itr);
        if(mesh.status(faceSeed).selected())
            continue;
        mesh.status(faceSeed).set_selected(true);   //种子设置为访问状态，防止重复添加遍历
        selectedTrueFaceSet.push_back(faceSeed);
        for(auto hfTemp:mesh.fh_range(faceSeed))
        {
            OpenMesh::HalfedgeHandle hfOppositeTemp = mesh.opposite_halfedge_handle(hfTemp);
            OpenMesh::FaceHandle faceOppositeTemp = mesh.face_handle(hfOppositeTemp);
            if(faceOppositeTemp.is_valid())
            {
                if(!mesh.status(faceOppositeTemp).selected())
                {
                    bool flag = isDowmSupportFace(mesh,faceSeed,hfTemp);
                    if(flag)
                    {
                        seedFaceSet.insert(faceOppositeTemp);
                        growFaceSet.insert(faceOppositeTemp);

                        for(auto vTemp:mesh.fv_range(faceOppositeTemp))
                        {
                            OpenMesh::Vec3d vTempP = mesh.point(vTemp);
                            if(growAreaMinV[2]>vTempP[2])
                                growAreaMinV = vTempP;
                        }
                    }
                }

            }
        }
        //检测向下生长的 落差高度，达到阈值就退出。
        if( (contourMinV[2] -growAreaMinV[2]) > 2.f )
        {
            isGrowOutThreshold = true;
            break;
        }
    }
#ifdef NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR
    if(isGrowOutThreshold)
    {
        QString path =  "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContour_FaceDown_"+QString::number(faceAreaIndex)+"_"+QString::number(noImdepencyOpenboundaryIndex)+ ".obj";
        MeshCommonArg::writeOutFaceSet(mesh,growFaceSet, path.toStdString());
    }
#endif
#ifdef NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR
    if(isGrowOutThreshold)
    {

        {
            std::vector<QVector3D> line;
            MeshCommonArg::convertHfeBoundary2Contour(mesh,true,noImdepencyOpenboundary,line);
            {
                std::vector<QVector3D> pointVec;
                std::vector<QVector3D> pointxyVec;
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\isSelfSupportOpenContour_NoImdepencyOpenContour_";
                pathTemp += QString::number(faceAreaIndex);
                pathTemp += "_";
                pathTemp += QString::number(noImdepencyOpenboundaryIndex);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());
            }
        }
    }
#endif

    for(auto& faceTemp:selectedTrueFaceSet)
    {
        mesh.status(faceTemp).set_selected(false);
    }
    if(isGrowOutThreshold)
        return true;  //向下蔓延有足够的蔓延空间则假定为稳定的自支撑线

    return false; //向下蔓延的高度不足，则认为是缺少向下蔓延的空间，则这种支撑线假定为不稳定的,但是韶钢模型的顶部旗帜位置，因为旗帜高度不足，厚度不足，会引起很多本该生效的支撑线被过滤
}
//lowestFaceAreaFilterLowestVertMapIn 中的map 的key 值对应的是 lowestFaceVV 的索引，第几个序号的最低面区域
bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFastNewMerge(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportAndLowestFaceVV,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportAndLowestFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::map<int,std::vector<OpenMesh::VertexHandle>>& lowestFaceAreaFilterLowestVertMapIn,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipVOut,std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& lowestFaceTipVOut)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float supportFaceExpandOffset = curConfig.configNew.supportFaceExpandOffset;
    float areaInsideDensity = TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = curConfig.configNew.lowestFaceAnchorDistance;

    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1.0e6f;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域

    std::set<OpenMesh::VertexHandle> lowestFaceAreaFilterLowestVertSet;
    for(auto ele:lowestFaceAreaFilterLowestVertMapIn)
    {
        for(auto& vertTemp:ele.second)
        {
            lowestFaceAreaFilterLowestVertSet.insert(vertTemp);
        }
    }

    //SupportTipComparator::updateDistance(anchorDistance);
    std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> supportAndLowestFaceVVItrV;
    auto supportAndLowestFaceVVItrTemp = supportAndLowestFaceVV.begin();
    while(supportAndLowestFaceVVItrTemp != supportAndLowestFaceVV.end())
    {
        supportAndLowestFaceVVItrV.push_back(supportAndLowestFaceVVItrTemp);
        supportAndLowestFaceVVItrTemp++;
    }

    //auto supportFaceVVItr = supportFaceVV.begin();
    //while(supportFaceVVItr != supportFaceVV.end())

    start_timer();

#pragma omp parallel for   //num_threads(5) schedule(dynamic,100)
    for(int faceAreaIndex=0;faceAreaIndex<supportAndLowestFaceVVItrV.size();faceAreaIndex++)
    {

        if(m_processManegerPtr->isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {
            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }

        if(faceAreaIndex==6) //1 modify2
        {
            int kk=0;
        }

        std::vector<SupportTip> oneAreaTip;

        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportAndLowestFaceVVItr = supportAndLowestFaceVVItrV[faceAreaIndex];

        oneAreaTip.clear();
        std::vector<SupportTip> supportFaceSamplingPointV;
        std::vector<SupportTip> lowestFaceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportAndLowestArea = *supportAndLowestFaceVVItr;
        std::vector<OpenMesh::FaceHandle> supportArea;
        std::vector<OpenMesh::FaceHandle> LowestFaceArea;
        float angleCosValue = std::cos(Math3DHelper::angleToRadian( TreeSupportConfigHelper::treeSupportConfig._lowestFaceAngle ));
        for(auto& faceTemp:supportAndLowestArea)
        {
            OpenMesh::Vec3d fn = mesh.calc_face_normal(faceTemp);
            OpenMesh::Vec3d verticalN(0,0,-1);
            double dotValue = Math3DHelper::dotProduct(fn,verticalN);
            if(Math3DHelper::dotProduct(verticalN,fn) > angleCosValue) //最低面
            {
                LowestFaceArea.push_back(faceTemp);
            }
            else
            {
                supportArea.push_back(faceTemp);
            }
        }

        samplingFaceTips(mesh, supportArea, supportFaceSamplingPointV);
        samplingFaceTips(mesh, LowestFaceArea, lowestFaceSamplingPointV);
        std::vector<int> lowestFaceIdArea;
        for(auto& faceTemp:LowestFaceArea)
        {
            lowestFaceIdArea.push_back(faceTemp.idx());
        }
        std::sort(lowestFaceIdArea.begin(),lowestFaceIdArea.end());


        // 偏置，边缘加强采样功能暂时关闭。
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        std::vector<int> needFilterAllNoImpencyBoundarIndexV;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportAndLowestArea,boundaryLineResVec,needFilterAllNoImpencyBoundarIndexV);//supportAndLowestArea 可能有洞，所以会有多条轮廓线
        std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
        for(auto& line:boundaryLineResVec)
        {
            std::vector<QVector3D> contourTemp;
            MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
            contourVec.push_back(std::move(contourTemp));
        }

        std::vector<std::vector<OpenMesh::HalfedgeHandle>> oppositeNoImdepencyLineResVec;
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyOpenboundaryResVec;
        std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVec;

        std::set<int> insideNoImdepencyboundaryIndexSet;
        //NoImpendency 非悬空

        getSupportAndLowestFaceAreaNoImpendencyPartBoundary(mesh,boundaryLineResVec,needFilterAllNoImpencyBoundarIndexV,noImdepencyOpenboundaryResVec,oppositeNoImdepencyLineResVec,noImdepencyCloseLinePairVec,insideNoImdepencyboundaryIndexSet);

        //////////////////////////

         //这种向下蔓延，根据蔓延效果进行过滤自支撑线的处理方法因为支撑线实在太多，导致严重影响效率，这个方法可以用于处理最低面的情况，最低面的自支撑线相对会少很多。
        // 此处优化后发现运行速度已经足够快，也就不需要对中空区域挑选代表支撑线进行蔓延检测，直接对中空区域的所有支撑线蔓延检测，不合格的过滤掉。

        std::vector<int> validNoImdepencyOpenboundaryIndexV;
        filterSelfSupportOpenContour(mesh,supportAndLowestArea,belowMinAreaSupportAndLowestFaceSetIn,belowMinAreaLowestFaceSetIn,noImdepencyOpenboundaryResVec,insideNoImdepencyboundaryIndexSet,validNoImdepencyOpenboundaryIndexV,faceAreaIndex);
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyOpenboundaryResVecTemp;
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> oppositeNoImdepencyLineResVecTemp;
        std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVecTemp;
        for(auto& index : validNoImdepencyOpenboundaryIndexV)
        {
            noImdepencyOpenboundaryResVecTemp.push_back(noImdepencyOpenboundaryResVec[index]);
            oppositeNoImdepencyLineResVecTemp.push_back(oppositeNoImdepencyLineResVec[index]);
            noImdepencyCloseLinePairVecTemp.push_back(noImdepencyCloseLinePairVec[index]);
        }
        oppositeNoImdepencyLineResVec = oppositeNoImdepencyLineResVecTemp;
        noImdepencyOpenboundaryResVec = noImdepencyOpenboundaryResVecTemp;
        noImdepencyCloseLinePairVec = noImdepencyCloseLinePairVecTemp;

        //oppositeNoImdepencyLineResVec.clear();
        //noImdepencyOpenboundaryResVec.clear();
        //noImdepencyCloseLinePairVec.clear();

        ///


        std::vector<std::vector<QVector3D>> noImdepencyOpenContourVec; //一个悬垂联通区域的边缘线坐标线
        std::vector<bool> isLeftDirVec; //悬垂面片与 自支撑面片 构成的夹角 朝向 左侧标志，这决定了支撑线的扩张方向
        if(true|| faceAreaIndex!=2)
        {
            for(int m=0;m<noImdepencyOpenboundaryResVec.size();m++)
            {
                if(faceAreaIndex==0 && m==9)
                {
                    m = m;
                }
                auto& line = noImdepencyOpenboundaryResVec[m];
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                noImdepencyOpenContourVec.push_back(std::move(contourTemp));
                isLeftDirVec.push_back(false);
            }
        }
        else
        {
            for(int m=0;m<noImdepencyOpenboundaryResVec.size();m++) //支撑线的数据 测试用
            {
                if(m<20 && m>0)
                {
                    auto& line = noImdepencyOpenboundaryResVec[m];
                    std::vector<QVector3D> contourTemp;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                    noImdepencyOpenContourVec.push_back(std::move(contourTemp));
                }

            }
        }

        std::vector<std::vector<QVector3D>> oppositeNoImdepencyCloseContourVec; //一个悬垂联通区域的边缘线坐标线
        /*
        if( true||t!=2)
        {
            for(auto& line:oppositeNoImdepencyLineResVec)
            {
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTemp));
            }
        }
        else
        {
            for(int m=0;m<oppositeNoImdepencyLineResVec.size();m++) //支撑环的数据，需要和支撑线数据保持一致  测试用
            {
                if(m<20 && m>0)
                {
                    auto& line = oppositeNoImdepencyLineResVec[m];
                    std::vector<QVector3D> contourTemp;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                    oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTemp));
                }

            }
        }*/
        if( true||faceAreaIndex!=2)
        {
            for(auto& line:noImdepencyCloseLinePairVec)
            {
                std::vector<QVector3D> contourTempSecond;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line.second,contourTempSecond);
                std::vector<QVector3D> contourTempFirst;
                MeshCommonArg::convertHfeBoundary2ContourWithOffset(mesh,true,line.first,contourTempFirst);
                std::copy(contourTempFirst.begin(),contourTempFirst.end(),std::back_inserter(contourTempSecond));
                oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTempSecond));
            }
        }
        else
        {
            for(int m=0;m<noImdepencyCloseLinePairVec.size();m++) //支撑环的数据，需要和支撑线数据保持一致  测试用
            {
                if(m<20 && m>0)
                {
                    auto& line = noImdepencyCloseLinePairVec[m];
                    std::vector<QVector3D> contourTempSecond;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line.second,contourTempSecond);
                    std::vector<QVector3D> contourTempFirst;
                    MeshCommonArg::convertHfeBoundary2ContourWithOffset(mesh,true,line.first,contourTempFirst);
                    std::copy(contourTempFirst.begin(),contourTempFirst.end(),std::back_inserter(contourTempSecond));
                    oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTempSecond));
                }

            }
        }


        /*
        //这段数据在支持多脚本参数时可以避开重复计算，后期需要做调整,另外只需要计算入最外层边缘的区域数据，这个需要做调整
        if(m_supportAreaToNoDepencyBoundaryMap.find(t) == m_supportAreaToNoDepencyBoundaryMap.end())
        {
            std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator> nodepencyEdgeSet; //点太多，考虑用kd 树替换
            for(int lineIndex=0;lineIndex<noImdepencyContourVec.size();lineIndex++)
            {
                std::vector<QVector3D>& line = noImdepencyContourVec[lineIndex];
                for(int pIndex=0;pIndex<(line.size()-1);pIndex++)
                {
                    QVector3D& p1=line[pIndex];
                    QVector3D& p2=line[pIndex+1];
                    const auto& res1 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale)),
                                                           TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale))
                                                           ));
                    const auto& res2 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale)),
                                                           TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale))
                                                           ));

                }
            }
            #pragma omp critical(noConcurrentArea)
            {
                m_supportAreaToNoDepencyBoundaryMap[t] = std::move(nodepencyEdgeSet);
            }
        }
        */


        std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
        //在 xy 平面上进行偏置
        //supportFaceExpandOffset + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity 这是面片采样的偏置
        TreeSupportLib_ClipperLib::Paths remainAreaPaths;
        //MeshCommonArg::offset_contours(contourVec, -(supportFaceExpandOffset + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity),offsetPaths);
        TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetFilterPath;
        std::vector<int> validContoursBIndexV;
       // filterNoImdepencyCurContour(oppositeNoImdepencyCloseContourVec,noImdepencyOpenContourVec,validContoursBIndexV );
        //filterNoImdepencyCurContour(noImdepencyOpenContourVec,validContoursBIndexV );

        std::vector<std::vector<QVector3D>> noImdepencyContourVecCalOut;
        std::vector<std::vector<QVector3D>> noImdepencyOpenContourVecForTest = noImdepencyOpenContourVec;
        //filterNoImdepencyCurContourBySortNew     filterNoImdepencyCurContourNew

        filterNoImdepencyCurContourBySortNew(noImdepencyOpenContourVec,validContoursBIndexV,noImdepencyContourVecCalOut );
        noImdepencyOpenContourVec = noImdepencyContourVecCalOut;


        std::vector<std::vector<QVector3D>> validOppositeNoImdepencyCloseContourVec;
        std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec;
        std::vector<bool> validIsLeftDirVec;
        for(int k=0;k<validContoursBIndexV.size();k++)
        {
            validNoImdepencyOpenContourVec.push_back(noImdepencyOpenContourVec[validContoursBIndexV[k]]);
            validIsLeftDirVec.push_back(isLeftDirVec[validContoursBIndexV[k]]);
        }
        for(int k=0;k<validContoursBIndexV.size();k++)
        {
            validOppositeNoImdepencyCloseContourVec.push_back(oppositeNoImdepencyCloseContourVec[validContoursBIndexV[k]]);
        }
        for(auto& lineTemp:validNoImdepencyOpenContourVec)
        {
            if(lineTemp.size() > 2)
            {
                auto& pLast = lineTemp[lineTemp.size()-1];
                auto& pLastPre = lineTemp[lineTemp.size()-2];
                QVector3D dirTemp = pLast - pLastPre;
                dirTemp.normalized();
                auto& p0 = lineTemp[0];
                if(Math3DHelper::distance(pLast,p0) < 1e-5 ) //认为是首末两个点重合，这种情况会导致后续的单侧扩张异常，需要避免这种闭环曲线的单侧扩张
                {
                    pLast -= dirTemp*1e-5;
                }
            }
        }
        //validNoImdepencyContourVec = noImdepencyContourVec;
        //validOppositeNoImdepencyContourVec = oppositeNoImdepencyContourVec;
        //这段数据在支持多脚本参数时可以避开重复计算，后期需要做调整,另外只需要计算入最外层边缘的区域数据，这个需要做调整
        if(m_supportAreaToNoDepencyBoundaryMap.find(faceAreaIndex) == m_supportAreaToNoDepencyBoundaryMap.end())
        {
            std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator> nodepencyEdgeSet; //点太多，考虑用kd 树替换
            for(int lineIndex=0;lineIndex<validNoImdepencyOpenContourVec.size();lineIndex++)
            {
                std::vector<QVector3D>& line = validNoImdepencyOpenContourVec[lineIndex];
                for(int pIndex=0;pIndex<(line.size()-1);pIndex++)
                {
                    QVector3D& p1=line[pIndex];
                    QVector3D& p2=line[pIndex+1];
                    const auto& res1 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale)),
                                                                              TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale))
                                                                              ));
                    const auto& res2 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale)),
                                                                              TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale))
                                                                              ));

                }
            }
            #pragma omp critical(noConcurrentArea)
            {
                m_supportAreaToNoDepencyBoundaryMap[faceAreaIndex] = std::move(nodepencyEdgeSet);
            }
        }

        TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetOriginalPath;
        TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetIntersectionPath ;
        if(supportArea.size()==0 && LowestFaceArea.size()>0) //只有水平面区域时的扩张线， 混合或者只有悬垂区域时的扩张距离为 supportFaceExpandOffset
        {
            supportFaceExpandOffset = curConfig.configNew.lowestFaceExpandOffset;
        }


        contoursADecreaseOpenB(contourVec,validNoImdepencyOpenContourVec,validIsLeftDirVec, m_supportAreaToNoDepencyBoundaryMap[faceAreaIndex],supportFaceExpandOffset,clip_contoursBOffsetFilterPath,clip_contoursBOffsetOriginalPath,clip_contoursBOffsetIntersectionPath,remainAreaPaths);


        TreeSupportLib_ClipperLib::Paths openLineHalfExpandpathsTest;

        //老方法
        //std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        //MeshCommonArg::classifyContours(remainAreaPaths,classifyContoursPolygonVec);

        //新方法
       std::vector<bool> remainAreaPathOrientV;
       for(auto& pathTemp:remainAreaPaths)
       {
            bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);
            remainAreaPathOrientV.push_back(pathDir);
       }
        std::vector<TreeSupportLib_ClipperLib::Paths> expandFilterclassifyContoursPolygonVec;
        MeshCommonArg::classifyContours(remainAreaPaths,expandFilterclassifyContoursPolygonVec);

/*
        std::vector<std::vector<bool>> pathOrientVV;
        for(auto& pathV:expandFilterclassifyContoursPolygonVec)
        {
            std::vector<bool> pathOrientV;
            for(auto& pathTemp:pathV)
            {
                bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);
                pathOrientV.push_back(pathDir);
            }
            pathOrientVV.push_back(pathOrientV);
        }
*/
        if(faceAreaIndex==0)
        {
            int i=0;
            i++;

        }
        //此处加入边缘缩进功能，缩进如果会导致区域最外层边缘线分裂成两个区域，或者缩进后虽然不会分裂但是外层边缘的投影面积太小，导致可能缩进后的区域中可能躲开了面片中的支撑插值点，以上两种情况则取消边缘缩进
        std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        std::vector<TreeSupportLib_ClipperLib::Paths> allClasssifyLongNarrowAreaPolygonVec;

        std::vector<TreeSupportLib_ClipperLib::Paths> allClasssifyLongNarrowAreaPolygonVecLast;

        std::vector<std::tuple<bool,TreeSupportLib_ClipperLib::Paths,TreeSupportLib_ClipperLib::Paths,float,bool,TreeSupportLib_ClipperLib::Paths,std::vector<TreeSupportLib_ClipperLib::Paths> , TreeSupportLib_ClipperLib::Paths,std::vector<std::vector<TreeSupportLib_ClipperLib::Paths>>   >> classifyContoursPolygonPreAfterVec; //是否发生偏置，偏置前边缘，偏置后边缘，是否分裂成多个区域，自适应探测到的不会分裂的偏置边缘,各组狭长区域, 向内收缩offset距离后再外扩0.5*offset距离得到的线，狭长区域的偏置线(一个连通支撑区域有多个狭长区域VV，一个狭长区域缩进有三种缩进方式V，一个缩进方式对应一个paths,  std::vector<std::vector<TreeSupportLib_ClipperLib::Paths>>)
        TreeSupportLib_ClipperLib::Paths allLongNarrowPaths;
        std::vector<TreeSupportLib_ClipperLib::Paths> input_pathsShrinkOffsetHalfExpandVec;
        std::vector<TreeSupportLib_ClipperLib::Paths> input_pathsShrinkOffsetVec;
        float longNarrowAreaShrinkStep = 0.2f;
        for(auto& paths:expandFilterclassifyContoursPolygonVec) //expandFilterclassifyContoursPolygonVec 扩张过滤后的结果再进行缩进过滤
        {
            //paths 只围成了一个区域
            TreeSupportLib_ClipperLib::Paths input_pathsShrinkOffset;
            TreeSupportLib_ClipperLib::Paths input_pathsShrinkOffsetExpand;
            TreeSupportLib_ClipperLib::Paths input_pathsShrinkOffsetHalfExpand;
            TreeSupportLib_ClipperLib::Paths longNarrowPaths;
            MeshCommonArg::offset_openContours5(paths, (-1.f)*supportAreaBoundaryOffsetDis,input_pathsShrinkOffset);//做完支撑线扩张过滤后，再做边缘线内缩
            MeshCommonArg::offset_openContours5(input_pathsShrinkOffset, supportAreaBoundaryOffsetDis+ 0.2f,input_pathsShrinkOffsetExpand); //paths 收缩得到 input_pathsBOffset，input_pathsBOffset，再膨胀还原得到 input_pathsBOffsetExpand
            MeshCommonArg::contoursADecreaseB(paths,input_pathsShrinkOffsetExpand,longNarrowPaths); //得到狭长区域
            MeshCommonArg::offset_openContours5(input_pathsShrinkOffset, 0.5*supportAreaBoundaryOffsetDis+0.1f,input_pathsShrinkOffsetHalfExpand); //这条线需要用 0.5*supportAreaBoundaryOffsetDis+0.1f 的半径对周围点进行过滤

            input_pathsShrinkOffsetHalfExpandVec.push_back(input_pathsShrinkOffsetHalfExpand);
            input_pathsShrinkOffsetVec.push_back(input_pathsShrinkOffset);
            std::vector<TreeSupportLib_ClipperLib::Paths> longNarrowPathsClassifyTemp;
            std::vector<TreeSupportLib_ClipperLib::Paths> longNarrowPathsClassifyTemp2;
            MeshCommonArg::classifyContours(longNarrowPaths,longNarrowPathsClassifyTemp2); //longNarrowPathsClassifyTemp里面有多组
            for(auto& pathsEle:longNarrowPathsClassifyTemp2)
            {
                if(faceAreaIndex == 1)
                    faceAreaIndex = faceAreaIndex;

                constexpr float kScale = 1.0e6f;
                double areaValue = TreeSupportLib_ClipperLib::Area(pathsEle[0]) /(kScale*kScale);
                //std::cout<<"faceAreaIndec="<<faceAreaIndex <<"  areaValue: "<<areaValue<<std::endl;
                if(std::abs(areaValue) > 1.f) // 即便 此处收缩产生的狭长区域过滤了，也可能接下来的逻辑中存在本身就很狭小的区域，这类区域会被当做狭长区域，所以可能这类狭长区域存在边缘点添加，这种情况还是难免有支撑加入在模型表面边缘
                {
                    longNarrowPathsClassifyTemp.push_back(pathsEle);
                }
            }
            std::vector<std::vector<TreeSupportLib_ClipperLib::Paths>> longNarrowShrinkOffsetVV;
            for(auto& longNarrowPathsTemp:longNarrowPathsClassifyTemp) //如果没有狭长区域则  longNarrowShrinkOffsetVV为空
            {
                std::vector<TreeSupportLib_ClipperLib::Paths> longNarrowShrinkOffsetV;
                bool isShrinkToEnd = false;
                for(int m=0;m<=40;m++)
                {
                    if(m==0)
                    {
                        longNarrowShrinkOffsetV.push_back(longNarrowPathsTemp);
                        continue;
                    }
                    TreeSupportLib_ClipperLib::Paths longNarrowShrinkOffsetTemp;
                    if(isShrinkToEnd)
                    {
                        longNarrowShrinkOffsetV.push_back(std::move(longNarrowShrinkOffsetTemp));
                        continue;
                    }

                    MeshCommonArg::offset_openContours5(longNarrowPathsTemp, (-1.f)*longNarrowAreaShrinkStep*m,longNarrowShrinkOffsetTemp);
                    if(longNarrowShrinkOffsetTemp.size() ==0)
                        isShrinkToEnd = true;
                    longNarrowShrinkOffsetV.push_back(std::move(longNarrowShrinkOffsetTemp));
                }
                longNarrowShrinkOffsetVV.push_back(std::move(longNarrowShrinkOffsetV));
            }

            if(faceAreaIndex == 6)
                faceAreaIndex = faceAreaIndex;

            float offSetTemp = supportAreaBoundaryOffsetDis;
            if(input_pathsShrinkOffset.size()==0) //收缩导致消失的情况，区域太小，可以当成狭长区域对待，不需要寻找探测新的缩进距离，而且缩进距离如果太小范围反而不合理，相当于最终支撑偏置跟没有做偏置效果接近
            {
                int decreaseNum = 0; //不再探测更小的偏置距离，改为当做狭长区域处理
                for(int cnt=0;cnt<decreaseNum;cnt++) //偏置消失时则缩小偏置距离，知道偏置不会消失，可能偏置后还是一个区域，也可能裂变成多个区域，统一走后续流程
                {
                    offSetTemp /= 2.f;
                     MeshCommonArg::offset_openContours5(paths, (-1.f)*offSetTemp,input_pathsShrinkOffset);
                     if(input_pathsShrinkOffset.size()==0)
                         continue;
                     else
                     {
                        break;
                     }
                }
                 if(input_pathsShrinkOffset.size()==0)
                 {
                     //区域缩进消失，取消缩进,使用原先的区域
                     classifyContoursPolygonVec.push_back(paths);
                     longNarrowPathsClassifyTemp.clear();
                     longNarrowPathsClassifyTemp.push_back(paths);
                     if(longNarrowPathsClassifyTemp.size()>0)
                     {
                         std::copy(longNarrowPathsClassifyTemp.begin(),longNarrowPathsClassifyTemp.end(),std::back_inserter(allClasssifyLongNarrowAreaPolygonVec));
                     }
                     longNarrowShrinkOffsetVV.clear();
                     for(auto& longNarrowPathsTemp:longNarrowPathsClassifyTemp)
                     {
                         std::vector<TreeSupportLib_ClipperLib::Paths> longNarrowShrinkOffsetV;
                         bool isShrinkToEnd = false;
                         for(int m=0;m<=40;m++)
                         {
                             if(m==0)
                             {
                                 longNarrowShrinkOffsetV.push_back(longNarrowPathsTemp);
                                 continue;
                             }
                             TreeSupportLib_ClipperLib::Paths longNarrowShrinkOffsetTemp;
                             if(isShrinkToEnd)
                             {
                                 longNarrowShrinkOffsetV.push_back(std::move(longNarrowShrinkOffsetTemp));
                                 continue;
                             }

                             MeshCommonArg::offset_openContours5(longNarrowPathsTemp, (-1.f)*longNarrowAreaShrinkStep*m,longNarrowShrinkOffsetTemp);
                             if(longNarrowShrinkOffsetTemp.size() ==0)
                                 isShrinkToEnd = true;
                             longNarrowShrinkOffsetV.push_back(std::move(longNarrowShrinkOffsetTemp));
                         }
                         longNarrowShrinkOffsetVV.push_back(std::move(longNarrowShrinkOffsetV));

                     }

                     std::copy(paths.begin(),paths.end(),std::back_inserter(allLongNarrowPaths));

                     classifyContoursPolygonPreAfterVec.emplace_back(false,paths,paths,offSetTemp,false,paths,longNarrowPathsClassifyTemp,paths,longNarrowShrinkOffsetVV);
                 }

            }
            if(input_pathsShrinkOffset.size() > 0)
            {
                std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
                MeshCommonArg::classifyContours(input_pathsShrinkOffset,classifyContoursPolygonVecTemp);
                if(classifyContoursPolygonVecTemp.size() > 1)
                {
                    //探测一条不会导致分裂成多部分的 偏置线，取消探测 decreaseNum = 0
                    int decreaseNum = 0; //不要去探测使得不会偏置缩进分裂成过个区域的偏置距离，有可能会探测到很小的偏置距离，那么支撑相当于还是加在边缘上，轻微的偏置没有实际意义
                    float offSetTemp = supportAreaBoundaryOffsetDis;
                    bool isFindNoDivideOffset = false;
                    TreeSupportLib_ClipperLib::Paths areaNoDivideOffsetSearch;
                    std::vector<TreeSupportLib_ClipperLib::Paths> areaNoDivideOffsetClassifySearch;
                    for(int cnt=0;cnt<decreaseNum;cnt++)
                    {
                        offSetTemp /= 2.f;
                        areaNoDivideOffsetSearch.clear();
                        areaNoDivideOffsetClassifySearch.clear();
                         MeshCommonArg::offset_openContours5(paths, (-1.f)*offSetTemp,areaNoDivideOffsetSearch);
                         MeshCommonArg::classifyContours(areaNoDivideOffsetSearch,areaNoDivideOffsetClassifySearch);
                         if(areaNoDivideOffsetClassifySearch.size() > 1) //探测到的偏置仍旧会分裂成多个 区域
                             continue;
                         else
                         { //找到了偏置不至于分裂成多个区域的缩进距离
                            isFindNoDivideOffset = true;
                            break;
                         }
                    }
                    ////////////////

                    //缩进成两个区域，舍弃缩进,使用原先的区域
                   // classifyContoursPolygonVec.push_back(paths);
                    //classifyContoursPolygonPreAfterVec.emplace_back(false,paths,paths);

                    if(false && isFindNoDivideOffset)
                    {//不再走这条逻辑
                        std::vector<TreeSupportLib_ClipperLib::Paths> input_pathsBOffsetClassify;
                        for(auto& contourGroupTemp: areaNoDivideOffsetClassifySearch) //分裂成多个区域后，边缘线需要按区域重新分组，一组一个区域，后续需要判断支撑点是否分别落在每个区域内
                        {
                            classifyContoursPolygonVec.push_back(contourGroupTemp);
                        }
                        if(longNarrowPathsClassifyTemp.size()>0)
                        {
                            std::copy(longNarrowPathsClassifyTemp.begin(),longNarrowPathsClassifyTemp.end(),std::back_inserter(allClasssifyLongNarrowAreaPolygonVec));
                        }
                        std::copy(longNarrowPaths.begin(),longNarrowPaths.end(),std::back_inserter(allLongNarrowPaths));

                        classifyContoursPolygonPreAfterVec.emplace_back(true,paths,areaNoDivideOffsetSearch,offSetTemp,true,areaNoDivideOffsetSearch,longNarrowPathsClassifyTemp,input_pathsShrinkOffsetHalfExpand,longNarrowShrinkOffsetVV); //修改为缩进分裂成两部分时也照样缩进边缘加支撑
                    }
                    else
                    {
                        std::vector<TreeSupportLib_ClipperLib::Paths> input_pathsShrinkOffsetClassify;
                        MeshCommonArg::classifyContours(input_pathsShrinkOffset,input_pathsShrinkOffsetClassify);
                        for(auto& contourGroupTemp: input_pathsShrinkOffsetClassify) //分裂成多个区域后，边缘线需要按区域重新分组，一组一个区域，后续需要判断支撑点是否分别落在每个区域内
                        {
                            classifyContoursPolygonVec.push_back(contourGroupTemp); //添加一组
                        }
                        if(longNarrowPathsClassifyTemp.size()>0)
                        {
                            std::copy(longNarrowPathsClassifyTemp.begin(),longNarrowPathsClassifyTemp.end(),std::back_inserter(allClasssifyLongNarrowAreaPolygonVec));
                        }

                        if(longNarrowPaths.size()>0)
                            std::copy(longNarrowPaths.begin(),longNarrowPaths.end(),std::back_inserter(allLongNarrowPaths));

                        classifyContoursPolygonPreAfterVec.emplace_back(true,paths,input_pathsShrinkOffset,offSetTemp,false,paths,longNarrowPathsClassifyTemp,input_pathsShrinkOffsetHalfExpand,longNarrowShrinkOffsetVV);
                    }

                }
                else // classifyContoursPolygonVecTemp size 为 1 ，缩进后还是一个区域，但这个区域可能是中空的，有内外边缘线
                { //只有一个区域，所以只有一组轮廓线，但该组可能存在内外边缘线，一个外层线，多个内层线
                    //当有内外边缘线时，最外层围成的面积 areaTemp > (anchorDistance/2)*(anchorDistance/2)*3.14 ,则能保证这个环状区域内部有足够的间距容纳支撑点
                    //计算缩进后的外层区域的投影面积，投影面积太小的取消缩进,因为投影面积太小的可能导致缩进后的区域没有支撑点，毕竟支撑点之间也是有间距的。
                    TreeSupportLib_ClipperLib::Path path = classifyContoursPolygonVecTemp[0][0];
                    constexpr float kScale = 1.0e6f;
                    TreeSupportLib_ClipperLib::Path input_path;
                    std::vector<QVector3D> poly;
                    std::for_each(path.cbegin(), path.cend(), [&](const TreeSupportLib_ClipperLib::IntPoint &vertex) {
                        poly.push_back(QVector3D(vertex.X/kScale,vertex.Y/kScale,0));
                    });
                    float areaTemp = MeshCommonArg::calPolygenArea(poly);
                    //if(areaTemp < areaInsideDensity*areaInsideDensity*4) //采样密度的平方区域
                    if(areaTemp < (anchorDistance/2)*(anchorDistance/2)*3.14) //anchorDistance*anchorDistance  锚点间距围成的面积更合适，因为插值点会经历锚点间距的过滤处理，
                    {
                        classifyContoursPolygonVec.push_back(paths);
                        longNarrowPathsClassifyTemp.clear();
                        longNarrowPathsClassifyTemp.push_back(paths);
                        if(longNarrowPathsClassifyTemp.size()>0)
                        {
                            std::copy(longNarrowPathsClassifyTemp.begin(),longNarrowPathsClassifyTemp.end(),std::back_inserter(allClasssifyLongNarrowAreaPolygonVec));
                        }
                        longNarrowShrinkOffsetVV.clear();
                        for(auto& longNarrowPathsTemp:longNarrowPathsClassifyTemp)
                        {
                            std::vector<TreeSupportLib_ClipperLib::Paths> longNarrowShrinkOffsetV;
                            bool isShrinkToEnd = false;
                            for(int m=0;m<=40;m++)
                            {
                                if(m==0)
                                {
                                    longNarrowShrinkOffsetV.push_back(longNarrowPathsTemp);
                                    continue;
                                }

                                TreeSupportLib_ClipperLib::Paths longNarrowShrinkOffsetTemp;
                                if(isShrinkToEnd)
                                {
                                    longNarrowShrinkOffsetV.push_back(std::move(longNarrowShrinkOffsetTemp));
                                    continue;
                                }

                                MeshCommonArg::offset_openContours5(longNarrowPathsTemp, (-1.f)*longNarrowAreaShrinkStep*m,longNarrowShrinkOffsetTemp);
                                if(longNarrowShrinkOffsetTemp.size() ==0)
                                    isShrinkToEnd = true;
                                longNarrowShrinkOffsetV.push_back(std::move(longNarrowShrinkOffsetTemp));
                            }
                            longNarrowShrinkOffsetVV.push_back(std::move(longNarrowShrinkOffsetV));

                        }
                        std::copy(paths.begin(),paths.end(),std::back_inserter(allLongNarrowPaths));

                        classifyContoursPolygonPreAfterVec.emplace_back(false,paths,paths,offSetTemp,false,paths,longNarrowPathsClassifyTemp,paths,longNarrowShrinkOffsetVV);

                    }
                    else
                    {
                        //也就是classifyContoursPolygonVecTemp 只有一个元素，追加到classifyContoursPolygonVec
                        //std::copy(classifyContoursPolygonVecTemp.begin(),classifyContoursPolygonVecTemp.end(),std::back_inserter(classifyContoursPolygonVec));
                        classifyContoursPolygonVec.push_back(classifyContoursPolygonVecTemp[0]);
                        if(longNarrowPathsClassifyTemp.size()>0)
                        {
                            std::copy(longNarrowPathsClassifyTemp.begin(),longNarrowPathsClassifyTemp.end(),std::back_inserter(allClasssifyLongNarrowAreaPolygonVec));
                        }
                        if(longNarrowPathsClassifyTemp.size()>0)
                        {
                            std::copy(longNarrowPathsClassifyTemp[0].begin(),longNarrowPathsClassifyTemp[0].end(),std::back_inserter(allLongNarrowPaths));
                        }
                        classifyContoursPolygonPreAfterVec.emplace_back(true,paths,classifyContoursPolygonVecTemp[0],offSetTemp,false,paths,longNarrowPathsClassifyTemp,input_pathsShrinkOffsetHalfExpand,longNarrowShrinkOffsetVV);

                    }

                }
            }
        }

        MeshCommonArg::classifyContours(allLongNarrowPaths,allClasssifyLongNarrowAreaPolygonVecLast);

/*
        std::vector<std::vector<bool>> pathOrientVV2;
        for(auto& pathV:classifyContoursPolygonVec)
        {
            std::vector<bool> pathOrientV;
            for(auto& pathTemp:pathV)
            {
                bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);
                pathOrientV.push_back(pathDir);
            }
            pathOrientVV2.push_back(pathOrientV);
        }
*/
        if(faceAreaIndex==2)
        {
           // std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
            //classifyContoursPolygonVecTemp.push_back(classifyContoursPolygonVec[3]);
           // classifyContoursPolygonVec = classifyContoursPolygonVecTemp;

        }



        int cntTemp = 0;
        constexpr float kScale = 1.0e6f;
        cntTemp++;

#ifdef NEED_SUPPORTFACE_CONTOUR_MODELOUT_SUPPORTFACE
        // for(auto& contoursPolygen:classifyContoursPolygonVec) // 悬垂区域边缘线
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointPathVec;
            std::vector<QVector3D> pointxyVec;
            for(auto& line:contourVec)
            {
                for(int index=0;index<line.size();index++)
                {
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    pointPathVec.push_back(QVector3D(pFrom[0],pFrom[1],pFrom[2]));
                    pointPathVec.push_back(QVector3D(pTo[0],pTo[1],pTo[2]));

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVec_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourPathVec_";
            pathTemp2 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp2 += ".obj";
            MeshCommonArg::writePoints( pointPathVec,pathTemp2.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVecXY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
        }
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            //for(auto& line:validNoImdepencyOpenContourVec) //  validNoImdepencyOpenContourVec   noImdepencyOpenContourVec
            for(auto& line:noImdepencyOpenContourVecForTest) // 过滤剩余的自支撑线
            {
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\noImdepencyOpenContourVecForTest_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            for(int i=0;i<validContoursBIndexV.size();i++)
            {
                auto& line = noImdepencyContourVecCalOut[validContoursBIndexV[i]];
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\noImdepencyContourVecCalOut_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            //for(auto& line:validNoImdepencyOpenContourVec) //  validNoImdepencyOpenContourVec   noImdepencyOpenContourVec
            for(auto& line:validNoImdepencyOpenContourVec) // 过滤剩余的自支撑线
            {
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourInSLFun_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourInSLFun_XY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
        }

        {

            //for(auto& line:validNoImdepencyOpenContourVec) //  validNoImdepencyOpenContourVec   noImdepencyOpenContourVec
            for(int i=0;i<validNoImdepencyOpenContourVec.size();i++) // 过滤剩余的自支撑线
            {
                auto& line = validNoImdepencyOpenContourVec[i];
                std::vector<QVector3D> pointVec;
                std::vector<QVector3D> pointxyVec;
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContour_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContour_XY_";
                pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+ QString::number(i);
                pathTemp1 += ".obj";
                MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
            }

        }

        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            for(auto& line:oppositeNoImdepencyCloseContourVec) // 自支撑线所属于的封闭线
            {
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\oppositeNoImdepencyCloseContour_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\oppositeNoImdepencyCloseContour_XY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
        }

        {
            std::vector<QVector3D> pointVec;
            for(auto& paths:classifyContoursPolygonVec) //减去自支撑线单侧扩张区域后，再做内缩偏置后的结果
            {
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\afterExpandFilterANDInnerOffsetRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }

        {
            std::vector<QVector3D> pointVec;
            for(auto& ele:classifyContoursPolygonPreAfterVec)
            {
                auto VVPathsTemp = std::get<8>(ele);
                for(auto& vPathsTemp:VVPathsTemp)
                {
                    for(auto& pathsTemp:vPathsTemp)
                    {
                        for(auto& path:pathsTemp)
                        {
                            for(int index=0;index<path.size();index++)
                            {
                                TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                                pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                                //pointGroupVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                                OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                                TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                                //std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointGroupVec) );
                            }
                        }
                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\allLongNarrowShrinkOffsetV_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());
        }
        {
            std::vector<QVector3D> pointVec;
            int pathGroupIndex = -1;
            for(auto& paths:allClasssifyLongNarrowAreaPolygonVec) //狭长区域的显示
            {
                pathGroupIndex++;
                std::vector<QVector3D> pointGroupVec;
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        pointGroupVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointGroupVec) );


                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\allClasssifyLongNarrowAreaPolygonVecPathGroup_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(pathGroupIndex);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointGroupVec,pathTemp.toStdString());
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\allClasssifyLongNarrowAreaPolygonVecFaceArea_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            int pathGroupIndex = -1;
            for(auto& paths:input_pathsShrinkOffsetHalfExpandVec) //收缩后扩张一半的边缘线
            {
                pathGroupIndex++;
                std::vector<QVector3D> pointGroupVec;
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        pointGroupVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointGroupVec) );


                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\input_pathsShrinkOffsetHalfExpandVecPathGroup_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(pathGroupIndex);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointGroupVec,pathTemp.toStdString());
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\input_pathsShrinkOffsetHalfExpandVecFaceArea_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            int pathGroupIndex = -1;
            for(auto& paths:input_pathsShrinkOffsetVec) //收缩后扩张一半的边缘线
            {
                pathGroupIndex++;
                std::vector<QVector3D> pointGroupVec;
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        pointGroupVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointGroupVec) );


                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\input_pathsShrinkOffsetVecPathGroup_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(pathGroupIndex);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointGroupVec,pathTemp.toStdString());
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\input_pathsShrinkOffsetVecFaceArea_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:clip_contoursBOffsetFilterPath)//  自支撑线单侧膨胀后与 外围边缘线 contoursA做交集，交集结果中不包含自支撑线的区域过滤去除后得到的结果
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLineExpandAndUnionAndFilterRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            {
                for(auto& path:clip_contoursBOffsetOriginalPath)//需要偏置的区域的偏置结果， 自支撑线单侧扩张的结果，这个结果并没有做过滤
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLineExpandAndUnionRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            {
                for(auto& path:clip_contoursBOffsetIntersectionPath)//需要偏置的区域的偏置结果， 自支撑线单侧扩张的结果，这个结果并没有做过滤
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLineExpandAndIntersectionRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }


        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:remainAreaPaths)//扩张过滤后剩余区域的边缘线
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\decreaseRemainAreaPath_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            {
                if(faceAreaIndex==10)
                {
                    //for(auto& paths:classifyContoursPolygonVec)
                    {
                        for(int i=0;i<remainAreaPaths.size();i++)//扩张过滤后剩余区域的边缘线
                        {
                            auto& path = remainAreaPaths[i];
                            std::vector<QVector3D> pointVec;
                            for(int index=0;index<path.size();index++)
                            {
                                TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                                pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                                OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                                TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                            }
                            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\decreaseRemainAreaPath_";
                            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                            pathTemp += ".obj";
                            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());
                        }
                    }
                }
            }


        }
        {
             std::vector<QVector3D> allPointVec;
            for(int i=0;i<expandFilterclassifyContoursPolygonVec.size();i++)
            {
                std::vector<QVector3D> pointVec;
                auto& paths = expandFilterclassifyContoursPolygonVec[i];
                for(auto& path:paths)//扩张过滤后剩余区域的边缘线
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        allPointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(allPointVec) );


                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\expandFilterContoursPolygonClassify_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+ "_" + QString::number(i);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\expandFilterContoursPolygonClassifyAllPaths_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( allPointVec,pathTemp.toStdString());


        }


        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:openLineHalfExpandpathsTest)//需要偏置的区域的偏置结果
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\openLineHalfExpandpathsTest_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }

        { //test
            //if(faceAreaIndex==2)
            {
                for(int i=0;i<validNoImdepencyOpenContourVec.size();i++)
                {
                    std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec_inex;
                    validNoImdepencyOpenContourVec_inex.push_back(validNoImdepencyOpenContourVec[i]);
                    std::vector<bool> validIsLeftDirVec_index;
                    validIsLeftDirVec_index.push_back(validIsLeftDirVec[i]);
                    if(faceAreaIndex==0 && i==9)
                    {
                        i=i;
                    }
                    MeshCommonArg::offset_openContours6(validNoImdepencyOpenContourVec_inex,validIsLeftDirVec_index, 2.0,openLineHalfExpandpathsTest);
                    {
                        std::vector<QVector3D> pointVec;
                        std::vector<QVector3D> pointxyVec;
                        std::vector<QVector3D> startPointxyVec;

                        {
                            if(faceAreaIndex==1 && (i==18 || i==17|| i==14|| i==12) )
                                i=i;
                            auto& line = validNoImdepencyOpenContourVec_inex[0];
                            for(int index=0;index<line.size();index++)
                            {
                                //if(index==(line.size()-1)) //不是封闭的
                                   // continue;
                                QVector3D& p = line[index];
                                pointVec.emplace_back(p[0],p[1],p[2]);
                                OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                                QVector3D& pNext = line[(index+1)%line.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                pointVec.emplace_back(p[0],p[1],p[2]);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                                OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                                QVector3D& pNext2 = line[(index+1)%line.size()];
                                OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                                std::vector<QVector3D> linePointVec2;
                                Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                                pointxyVec.emplace_back(p[0],p[1],0);
                                std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                                if(index==0)
                                {
                                    startPointxyVec.emplace_back(p[0],p[1],0);
                                }
                            }
                        }
                        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourVec_index";
                        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp += ".obj";
                        MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                        QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourVec_XY_index";
                        pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp1 += ".obj";
                        MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());

                        QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourStartP_XY_index";
                        pathTemp2 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp2 += ".obj";
                        MeshCommonArg::writePoints( startPointxyVec,pathTemp2.toStdString());
                    }


                    std::vector<QVector3D> pointVec;
                    //for(auto& paths:classifyContoursPolygonVec)
                    {
                        for(auto& path:openLineHalfExpandpathsTest)//
                        {
                            for(int index=0;index<path.size();index++)
                            {
                                TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                                pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                                OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                                TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                            }
                        }
                    }
                    QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourVecExpandpaths_";
                    pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                    pathTemp += ".obj";
                    MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                }
             }
        }
#endif


        std::vector<SupportTip> faceSamplingPointOffetFilterV;
        faceSamplingPointOffetFilterV.reserve(supportFaceSamplingPointV.size()+ lowestFaceSamplingPointV.size());
        //在 xy 平面上判断是否包含在轮廓线中
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

       // std::vector<QVector3D> pointVecInsideArea;
        //std::vector<QVector3D> pointVecOutsideArea;
/*
        for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
            const auto& res = tempSet.insert(p);
            if(res.second)
            {
                TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                    oneAreaTip.push_back(p);
                   // pointVecInsideArea.push_back({(float)p.point[0],(float)p.point[1],0});

                }
                else
                {
                   // pointVecOutsideArea.push_back({(float)p.point[0],(float)p.point[1],0});

                    tempSet.erase(res.first);
                }
            }
        });
*/
        //构造边界上的支撑点
        std::vector<int> faceIdArea;
        for(auto& face:supportAndLowestArea)
        {
            faceIdArea.push_back(face.idx());
        }
        std::sort(faceIdArea.begin(),faceIdArea.end());
        std::vector<SupportTip> boundarySupportTipVec;
        //if(faceAreaIndex==0)
           // faceAreaIndex = faceAreaIndex;

        //getBoundaryTip(mesh,faceIdArea,classifyContoursPolygonVec,boundarySupportTipVec,faceAreaIndex,cntTemp,0); //原先的逻辑中只有悬垂区域才会边缘采样，需要考察最低面区域是否需要采样
        //filterAreaTipsForSupportAndLowestFace(mesh,faceAreaIndex,lowestFaceIdArea,lowestFaceAreaFilterLowestVertSet,boundarySupportTipVec,supportFaceSamplingPointV,anchorDistance,lowestFaceSamplingPointV,lowestFaceAnchorDistance,classifyContoursPolygonVec,oneAreaTip);

        // classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if(faceAreaIndex==0)
            faceAreaIndex = faceAreaIndex;
        std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >> classifyContoursSupportTipPreAfterVec;
        getPreAfterBoundaryTip( mesh, faceIdArea,classifyContoursPolygonPreAfterVec, classifyContoursSupportTipPreAfterVec,faceAreaIndex,cntTemp,0);
        filterAreaTipsForSupportAndLowestFaceNew(mesh,faceAreaIndex,lowestFaceIdArea,lowestFaceAreaFilterLowestVertSet,classifyContoursSupportTipPreAfterVec,supportFaceSamplingPointV,anchorDistance,lowestFaceSamplingPointV,lowestFaceAnchorDistance,classifyContoursPolygonVec, allClasssifyLongNarrowAreaPolygonVec, oneAreaTip);



#ifdef NEED_SUPPORTFACE_CONTOUR_MODELOUT
        std::vector<QVector3D> pointInAreaVec;
        for(auto& tipTemp:oneAreaTip)
        {
            pointInAreaVec.push_back(QVector3D(tipTemp.point[0],tipTemp.point[1],tipTemp.point[2]));
        }
        std::vector<QVector3D> boundarySupportTipQPVec;
        for(auto& tipTemp:boundarySupportTipVec)
        {
            boundarySupportTipQPVec.push_back(QVector3D(tipTemp.point[0],tipTemp.point[1],tipTemp.point[2]));
        }
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecInsideArea_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointInAreaVec,pathTemp.toStdString());
        pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecBoundarySupportTipQPVec";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( boundarySupportTipQPVec,pathTemp.toStdString());
#endif
        /*
         //supportAreaBoundaryOffsetDis 这是边缘采样的偏置，得到边缘轮廓线在 xy平面上的投影，从投影线向悬垂区域做射线，得到悬垂区域的内缩轮廓点
         std::vector<std::vector<QVector2D>> offsetBoundaryContours;
         MeshCommonArg::offset_contours(contourVec, -supportAreaBoundaryOffsetDis,offsetBoundaryContours);
         std::vector<std::vector<QVector2D>> boundaryInterpolationContours;
         //边缘插值
         boundary2DInterpolation(offsetBoundaryContours,boundaryInterpolationContours);
         QVector3D up_direction(0,0,1);
         size_t intersect_id;
         QVector3D intersect_pt;
         std::vector<OpenMesh::FaceHandle> faceArea;
         bool isHitFront;
         for(auto& line:boundaryInterpolationContours)//边缘加强采样的点
         {
            for(auto& p:line)
            {

                bool res = collisionCheckHelpler->intersect(p, up_direction,intersect_id, intersect_pt,supportArea,isHitFront);
                if(res&&isHitFront)
                {
                    //faceSamplingPointOffetFilterV.emplace_back(intersect_pt[0],intersect_pt[1],intersect_pt[2]);
                    OpenMesh::Vec3d pTemp = {intersect_pt[0],intersect_pt[1],intersect_pt[2]};
                    OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(mesh.face_handle(intersect_id));
                    faceSamplingPointOffetFilterV.emplace_back(pTemp,fnTemp,SUPPORT_FACE_POINT);

                }
            }
         }
        */
        //*/




//用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
        // std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV

        //std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> supportFaceTipVOut;
        //std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> lowestFaceTipVOut;

        std::vector<SupportTip> oneSupportFaceAreaTip;
        std::vector<SupportTip> oneLowestFaceAreaTip;
        for(auto& supportTipTemp:oneAreaTip) //将采样到的支撑点分化到 悬垂区域 和 最低区域中
        {
            OpenMesh::FaceHandle tipFace(supportTipTemp.faceId);
            int faceType = mesh.texture_index(tipFace);
            if(faceType == LOWEST_FACE_INDEX)
            {
                bool isFindBelongLowestFaceArea = false;
                for(auto supportLowestFaceVVItr = supportLowestFaceVV.begin();supportLowestFaceVVItr != supportLowestFaceVV.end();supportLowestFaceVVItr++)
                {
                    std::vector<OpenMesh::FaceHandle>& supportLowestFaceV = *supportLowestFaceVVItr;
                    if(std::find(supportLowestFaceV.begin(),supportLowestFaceV.end(),tipFace) != supportLowestFaceV.end() )
                    { //采样到的最低点落在 supportLowestFaceV 上
                        bool isFindEle = false;
                        for(auto& ele:lowestFaceTipVOut) //
                        {
                            if(ele.first == supportLowestFaceVVItr) // 之前 lowestFaceTipVOut 中已经有这个最低区域关联的存储vec
                            {
                                #pragma omp critical(noConcurrentArea)
                                {
                                    ele.second.push_back(supportTipTemp);
                                }
                                isFindEle = true;
                                break;
                            }
                        }
                        if(!isFindEle)
                        {
                            oneLowestFaceAreaTip.clear();
                            oneLowestFaceAreaTip.push_back(supportTipTemp);
                            #pragma omp critical(noConcurrentArea)
                            {
                                lowestFaceTipVOut.emplace_back(supportLowestFaceVVItr,oneLowestFaceAreaTip);
                            }
                        }
                        isFindBelongLowestFaceArea = true;
                    }
                    if(isFindBelongLowestFaceArea)
                        break;
                }
                if(!isFindBelongLowestFaceArea)
                    isFindBelongLowestFaceArea = isFindBelongLowestFaceArea;// 异常
            }
            else if(faceType == SUPPORT_FACE_INDEX)
            {
                bool isFindBelongSupportFaceArea = false;
                for(auto supportFaceVVItr = supportFaceVV.begin();supportFaceVVItr != supportFaceVV.end();supportFaceVVItr++)
                {
                    const std::vector<OpenMesh::FaceHandle>& supportFaceV = *supportFaceVVItr;
                    if(std::find(supportFaceV.begin(),supportFaceV.end(),tipFace) != supportFaceV.end() )
                    {

                        bool isFindEle = false;
                        for(auto& ele:supportFaceTipVOut)
                        {
                            if(ele.first == supportFaceVVItr)
                            {
                                #pragma omp critical(noConcurrentArea)
                                {
                                    ele.second.push_back(supportTipTemp);
                                }
                                isFindEle = true;
                                break;
                            }
                        }
                        if(!isFindEle)
                        {
                            oneSupportFaceAreaTip.clear();
                            oneSupportFaceAreaTip.push_back(supportTipTemp);
                            #pragma omp critical(noConcurrentArea)
                            {
                                supportFaceTipVOut.emplace_back(supportFaceVVItr,oneSupportFaceAreaTip);

                            }
                        }
                        isFindBelongSupportFaceArea = true;
                    }
                    if(isFindBelongSupportFaceArea)
                    {
                        break;
                    }
                }
                if(!isFindBelongSupportFaceArea)
                    isFindBelongSupportFaceArea = isFindBelongSupportFaceArea; //异常  chiguotianwang.stl 模型会到这，怀疑是悬垂面面积太小被过滤，但如果合并旁边的最低面又可以面积足够大，引起采样到的点无法对应到相应的悬垂区域。

            }
            else
            {
                //这是异常情况
                faceType = faceType;
            }
        }


        //#pragma omp critical(noConcurrentArea)
        {
            //supportFaceTipV.emplace_back(supportAndLowestFaceVVItr,oneAreaTip);
        }

    }

    isStopTipSearch();
    end_timer("samplingSupportFaceAreasTips time");
    return true;
}


//非悬空偏移减法做完后还可以再对结果做整体内缩处理，因为一个支撑能覆盖一定区域距离。
bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFastNew(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::set<OpenMesh::FaceHandle>& belowMinAreaSupportFaceSetIn,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float supportFaceExpandOffset = curConfig.configNew.supportFaceExpandOffset;
    float areaInsideDensity = TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1.0e6f;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域

    //SupportTipComparator::updateDistance(anchorDistance);
    std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> supportFaceVVItrV;
    auto supportFaceVVItrTemp = supportFaceVV.begin();
    while(supportFaceVVItrTemp != supportFaceVV.end())
    {
        supportFaceVVItrV.push_back(supportFaceVVItrTemp);
        supportFaceVVItrTemp++;
    }

    //auto supportFaceVVItr = supportFaceVV.begin();
    //while(supportFaceVVItr != supportFaceVV.end())

    start_timer();

#pragma omp parallel for   //num_threads(5) schedule(dynamic,100)
    for(int faceAreaIndex=0;faceAreaIndex<supportFaceVVItrV.size();faceAreaIndex++)
    {

        if(m_processManegerPtr->isNeedStop)
        {
            continue;
        }
        #pragma omp critical(noConcurrentArea)
        {
            if(m_processManegerPtr->tipSearchIng()) m_processManegerPtr->setStopFlag(true);
        }

        if(faceAreaIndex==0) //1 modify2
        {
            int kk=0;
        }

        std::vector<SupportTip> oneAreaTip;

        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr = supportFaceVVItrV[faceAreaIndex];

        oneAreaTip.clear();
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);


        // 偏置，边缘加强采样功能暂时关闭。
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        std::vector<int> needFilterAllNoImpencyBoundarIndexV;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec,needFilterAllNoImpencyBoundarIndexV);//supportArea 可能有洞，所以会有多条轮廓线
        std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
        for(auto& line:boundaryLineResVec)
        {
            std::vector<QVector3D> contourTemp;
            MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
            contourVec.push_back(std::move(contourTemp));
        }

        std::vector<std::vector<OpenMesh::HalfedgeHandle>> oppositeNoImdepencyLineResVec;
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyOpenboundaryResVec;
        std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVec;

        std::set<int> insideNoImdepencyboundaryIndexSet;
        //NoImpendency 非悬空
        getSupportFaceAreaNoImpendencyPartBoundary(mesh,boundaryLineResVec,needFilterAllNoImpencyBoundarIndexV,noImdepencyOpenboundaryResVec,oppositeNoImdepencyLineResVec,noImdepencyCloseLinePairVec,insideNoImdepencyboundaryIndexSet);

        //////////////////////////

         //这种向下蔓延，根据蔓延效果进行过滤自支撑线的处理方法因为支撑线实在太多，导致严重影响效率，这个方法可以用于处理最低面的情况，最低面的自支撑线相对会少很多。
        // 此处优化后发现运行速度已经足够快，也就不需要对中空区域挑选代表支撑线进行蔓延检测，直接对中空区域的所有支撑线蔓延检测，不合格的过滤掉。
        /*
        std::vector<int> validNoImdepencyOpenboundaryIndexV;
        filterSelfSupportOpenContour(mesh,supportArea,belowMinAreaSupportFaceSetIn,belowMinAreaLowestFaceSetIn,noImdepencyOpenboundaryResVec,insideNoImdepencyboundaryIndexSet,validNoImdepencyOpenboundaryIndexV,faceAreaIndex);
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyOpenboundaryResVecTemp;
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> oppositeNoImdepencyLineResVecTemp;
        std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVecTemp;
        for(auto& index : validNoImdepencyOpenboundaryIndexV)
        {
            noImdepencyOpenboundaryResVecTemp.push_back(noImdepencyOpenboundaryResVec[index]);
            oppositeNoImdepencyLineResVecTemp.push_back(oppositeNoImdepencyLineResVec[index]);
            noImdepencyCloseLinePairVecTemp.push_back(noImdepencyCloseLinePairVec[index]);
        }
        oppositeNoImdepencyLineResVec = oppositeNoImdepencyLineResVecTemp;
        noImdepencyOpenboundaryResVec = noImdepencyOpenboundaryResVecTemp;
        noImdepencyCloseLinePairVec = noImdepencyCloseLinePairVecTemp;
        */
        ///


        std::vector<std::vector<QVector3D>> noImdepencyOpenContourVec; //一个悬垂联通区域的边缘线坐标线
        std::vector<bool> isLeftDirVec; //悬垂面片与 自支撑面片 构成的夹角 朝向 左侧标志，这决定了支撑线的扩张方向
        if(true|| faceAreaIndex!=2)
        {
            for(int m=0;m<noImdepencyOpenboundaryResVec.size();m++)
            {
                if(faceAreaIndex==0 && m==9)
                {
                    m = m;
                }
                auto& line = noImdepencyOpenboundaryResVec[m];
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                noImdepencyOpenContourVec.push_back(std::move(contourTemp));
                isLeftDirVec.push_back(false);
            }
        }
        else
        {
            for(int m=0;m<noImdepencyOpenboundaryResVec.size();m++) //支撑线的数据 测试用
            {
                if(m<20 && m>0)
                {
                    auto& line = noImdepencyOpenboundaryResVec[m];
                    std::vector<QVector3D> contourTemp;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                    noImdepencyOpenContourVec.push_back(std::move(contourTemp));
                }

            }
        }

        std::vector<std::vector<QVector3D>> oppositeNoImdepencyCloseContourVec; //一个悬垂联通区域的边缘线坐标线
        /*
        if( true||t!=2)
        {
            for(auto& line:oppositeNoImdepencyLineResVec)
            {
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTemp));
            }
        }
        else
        {
            for(int m=0;m<oppositeNoImdepencyLineResVec.size();m++) //支撑环的数据，需要和支撑线数据保持一致  测试用
            {
                if(m<20 && m>0)
                {
                    auto& line = oppositeNoImdepencyLineResVec[m];
                    std::vector<QVector3D> contourTemp;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                    oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTemp));
                }

            }
        }*/
        if( true||faceAreaIndex!=2)
        {
            for(auto& line:noImdepencyCloseLinePairVec)
            {
                std::vector<QVector3D> contourTempSecond;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line.second,contourTempSecond);
                std::vector<QVector3D> contourTempFirst;
                MeshCommonArg::convertHfeBoundary2ContourWithOffset(mesh,true,line.first,contourTempFirst);
                std::copy(contourTempFirst.begin(),contourTempFirst.end(),std::back_inserter(contourTempSecond));
                oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTempSecond));
            }
        }
        else
        {
            for(int m=0;m<noImdepencyCloseLinePairVec.size();m++) //支撑环的数据，需要和支撑线数据保持一致  测试用
            {
                if(m<20 && m>0)
                {
                    auto& line = noImdepencyCloseLinePairVec[m];
                    std::vector<QVector3D> contourTempSecond;
                    MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line.second,contourTempSecond);
                    std::vector<QVector3D> contourTempFirst;
                    MeshCommonArg::convertHfeBoundary2ContourWithOffset(mesh,true,line.first,contourTempFirst);
                    std::copy(contourTempFirst.begin(),contourTempFirst.end(),std::back_inserter(contourTempSecond));
                    oppositeNoImdepencyCloseContourVec.push_back(std::move(contourTempSecond));
                }

            }
        }


        /*
        //这段数据在支持多脚本参数时可以避开重复计算，后期需要做调整,另外只需要计算入最外层边缘的区域数据，这个需要做调整
        if(m_supportAreaToNoDepencyBoundaryMap.find(t) == m_supportAreaToNoDepencyBoundaryMap.end())
        {
            std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator> nodepencyEdgeSet; //点太多，考虑用kd 树替换
            for(int lineIndex=0;lineIndex<noImdepencyContourVec.size();lineIndex++)
            {
                std::vector<QVector3D>& line = noImdepencyContourVec[lineIndex];
                for(int pIndex=0;pIndex<(line.size()-1);pIndex++)
                {
                    QVector3D& p1=line[pIndex];
                    QVector3D& p2=line[pIndex+1];
                    const auto& res1 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale)),
                                                           TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale))
                                                           ));
                    const auto& res2 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale)),
                                                           TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale))
                                                           ));

                }
            }
            #pragma omp critical(noConcurrentArea)
            {
                m_supportAreaToNoDepencyBoundaryMap[t] = std::move(nodepencyEdgeSet);
            }
        }
        */


        std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
        //在 xy 平面上进行偏置
        //supportFaceExpandOffset + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity 这是面片采样的偏置
        TreeSupportLib_ClipperLib::Paths remainAreaPaths;
        //MeshCommonArg::offset_contours(contourVec, -(supportFaceExpandOffset + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity),offsetPaths);
        TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetFilterPath;
        std::vector<int> validContoursBIndexV;
       // filterNoImdepencyCurContour(oppositeNoImdepencyCloseContourVec,noImdepencyOpenContourVec,validContoursBIndexV );
        //filterNoImdepencyCurContour(noImdepencyOpenContourVec,validContoursBIndexV );

        std::vector<std::vector<QVector3D>> noImdepencyContourVecCalOut;
        std::vector<std::vector<QVector3D>> noImdepencyOpenContourVecForTest = noImdepencyOpenContourVec;
        //filterNoImdepencyCurContourBySortNew     filterNoImdepencyCurContourNew
        filterNoImdepencyCurContourBySortNew(noImdepencyOpenContourVec,validContoursBIndexV,noImdepencyContourVecCalOut );
        noImdepencyOpenContourVec = noImdepencyContourVecCalOut;

        std::vector<std::vector<QVector3D>> validOppositeNoImdepencyCloseContourVec;
        std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec;
        std::vector<bool> validIsLeftDirVec;
        for(int k=0;k<validContoursBIndexV.size();k++)
        {
            validNoImdepencyOpenContourVec.push_back(noImdepencyOpenContourVec[validContoursBIndexV[k]]);
            validIsLeftDirVec.push_back(isLeftDirVec[validContoursBIndexV[k]]);
        }
        for(int k=0;k<validContoursBIndexV.size();k++)
        {
            validOppositeNoImdepencyCloseContourVec.push_back(oppositeNoImdepencyCloseContourVec[validContoursBIndexV[k]]);
        }
        for(auto& lineTemp:validNoImdepencyOpenContourVec)
        {
            if(lineTemp.size() > 2)
            {
                auto& pLast = lineTemp[lineTemp.size()-1];
                auto& pLastPre = lineTemp[lineTemp.size()-2];
                QVector3D dirTemp = pLast - pLastPre;
                dirTemp.normalized();
                auto& p0 = lineTemp[0];
                if(Math3DHelper::distance(pLast,p0) < 1e-5 ) //认为是首末两个点重合，这种情况会导致后续的单侧扩张异常，需要避免这种闭环曲线的单侧扩张
                {
                    pLast -= dirTemp*1e-5;
                }
            }
        }
        //validNoImdepencyContourVec = noImdepencyContourVec;
        //validOppositeNoImdepencyContourVec = oppositeNoImdepencyContourVec;
        //这段数据在支持多脚本参数时可以避开重复计算，后期需要做调整,另外只需要计算入最外层边缘的区域数据，这个需要做调整
        if(m_supportAreaToNoDepencyBoundaryMap.find(faceAreaIndex) == m_supportAreaToNoDepencyBoundaryMap.end())
        {
            std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator> nodepencyEdgeSet; //点太多，考虑用kd 树替换
            for(int lineIndex=0;lineIndex<validNoImdepencyOpenContourVec.size();lineIndex++)
            {
                std::vector<QVector3D>& line = validNoImdepencyOpenContourVec[lineIndex];
                for(int pIndex=0;pIndex<(line.size()-1);pIndex++)
                {
                    QVector3D& p1=line[pIndex];
                    QVector3D& p2=line[pIndex+1];
                    const auto& res1 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale)),
                                                                              TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale))
                                                                              ));
                    const auto& res2 = nodepencyEdgeSet.insert(std::make_pair( TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p2[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p2[1] * kScale)),
                                                                              TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(p1[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(p1[1] * kScale))
                                                                              ));

                }
            }
            #pragma omp critical(noConcurrentArea)
            {
                m_supportAreaToNoDepencyBoundaryMap[faceAreaIndex] = std::move(nodepencyEdgeSet);
            }
        }

        TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetOriginalPath;
        TreeSupportLib_ClipperLib::Paths clip_contoursBOffsetIntersectionPath ;
        contoursADecreaseOpenB(contourVec,validNoImdepencyOpenContourVec,validIsLeftDirVec, m_supportAreaToNoDepencyBoundaryMap[faceAreaIndex],supportFaceExpandOffset,clip_contoursBOffsetFilterPath,clip_contoursBOffsetOriginalPath,clip_contoursBOffsetIntersectionPath,remainAreaPaths);


        TreeSupportLib_ClipperLib::Paths openLineHalfExpandpathsTest;

        //老方法
        //std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        //MeshCommonArg::classifyContours(remainAreaPaths,classifyContoursPolygonVec);

        //新方法
       std::vector<bool> remainAreaPathOrientV;
       for(auto& pathTemp:remainAreaPaths)
       {
            bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);
            remainAreaPathOrientV.push_back(pathDir);
       }
        std::vector<TreeSupportLib_ClipperLib::Paths> expandFilterclassifyContoursPolygonVec;
        MeshCommonArg::classifyContours(remainAreaPaths,expandFilterclassifyContoursPolygonVec);

/*
        std::vector<std::vector<bool>> pathOrientVV;
        for(auto& pathV:expandFilterclassifyContoursPolygonVec)
        {
            std::vector<bool> pathOrientV;
            for(auto& pathTemp:pathV)
            {
                bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);
                pathOrientV.push_back(pathDir);
            }
            pathOrientVV.push_back(pathOrientV);
        }
*/

        //此处加入边缘缩进功能，缩进如果会导致区域最外层边缘线分裂成两个区域，或者缩进后虽然不会分裂但是外层边缘的投影面积太小，导致可能缩进后的区域中可能躲开了面片中的支撑插值点，以上两种情况则取消边缘缩进
        std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        for(auto& paths:expandFilterclassifyContoursPolygonVec) //expandFilterclassifyContoursPolygonVec 扩张过滤后的结果再进行缩进过滤
        {
            TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
            MeshCommonArg::offset_openContours5(paths, (-1.f)*supportAreaBoundaryOffsetDis,input_pathsBOffset);//做完支撑线扩张过滤后，再做边缘线内缩
            if(input_pathsBOffset.size()==0)
            {
                //区域缩进消失，取消缩进,使用原先的区域
                classifyContoursPolygonVec.push_back(paths);
            }
            else
            {
                std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
                MeshCommonArg::classifyContours(input_pathsBOffset,classifyContoursPolygonVecTemp);
                if(classifyContoursPolygonVecTemp.size() > 1)
                {
                    //缩进成两个区域，舍弃缩进,使用原先的区域
                    classifyContoursPolygonVec.push_back(paths);
                }
                else
                {
                    //计算缩进后的外层区域的投影面积，投影面积太小的取消缩进,因为投影面积太小的可能导致缩进后的区域没有支撑点，毕竟支撑点之间也是有间距的。
                    TreeSupportLib_ClipperLib::Path path = classifyContoursPolygonVecTemp[0][0];
                    constexpr float kScale = 1.0e6f;
                    TreeSupportLib_ClipperLib::Path input_path;
                    std::vector<QVector3D> poly;
                    std::for_each(path.cbegin(), path.cend(), [&](const TreeSupportLib_ClipperLib::IntPoint &vertex) {
                        poly.push_back(QVector3D(vertex.X/kScale,vertex.Y/kScale,0));
                    });
                    float areaTemp = MeshCommonArg::calPolygenArea(poly);
                    //if(areaTemp < areaInsideDensity*areaInsideDensity*4) //采样密度的平方区域
                    if(areaTemp < (anchorDistance/2)*(anchorDistance/2)*3.14) //anchorDistance*anchorDistance  锚点间距围成的面积更合适，因为插值点会经历锚点间距的过滤处理，
                    {
                        classifyContoursPolygonVec.push_back(paths);
                    }
                    else
                    {
                        std::copy(classifyContoursPolygonVecTemp.begin(),classifyContoursPolygonVecTemp.end(),std::back_inserter(classifyContoursPolygonVec));
                    }

                }
            }
        }

/*
        std::vector<std::vector<bool>> pathOrientVV2;
        for(auto& pathV:classifyContoursPolygonVec)
        {
            std::vector<bool> pathOrientV;
            for(auto& pathTemp:pathV)
            {
                bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);
                pathOrientV.push_back(pathDir);
            }
            pathOrientVV2.push_back(pathOrientV);
        }
*/
        if(faceAreaIndex==2)
        {
           // std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
            //classifyContoursPolygonVecTemp.push_back(classifyContoursPolygonVec[3]);
           // classifyContoursPolygonVec = classifyContoursPolygonVecTemp;

        }



        int cntTemp = 0;
        constexpr float kScale = 1.0e6f;
        cntTemp++;

#ifdef NEED_SUPPORTFACE_CONTOUR_MODELOUT_SUPPORTFACE
        // for(auto& contoursPolygen:classifyContoursPolygonVec) // 悬垂区域边缘线
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointPathVec;
            std::vector<QVector3D> pointxyVec;
            for(auto& line:contourVec)
            {
                for(int index=0;index<line.size();index++)
                {
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    pointPathVec.push_back(QVector3D(pFrom[0],pFrom[1],pFrom[2]));
                    pointPathVec.push_back(QVector3D(pTo[0],pTo[1],pTo[2]));

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVec_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourPathVec_";
            pathTemp2 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp2 += ".obj";
            MeshCommonArg::writePoints( pointPathVec,pathTemp2.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVecXY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
        }
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            //for(auto& line:validNoImdepencyOpenContourVec) //  validNoImdepencyOpenContourVec   noImdepencyOpenContourVec
            for(auto& line:noImdepencyOpenContourVecForTest) // 过滤剩余的自支撑线
            {
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\noImdepencyOpenContourVecForTest_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            for(int i=0;i<validContoursBIndexV.size();i++)
            {
                auto& line = noImdepencyContourVecCalOut[validContoursBIndexV[i]];
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\noImdepencyContourVecCalOut_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            //for(auto& line:validNoImdepencyOpenContourVec) //  validNoImdepencyOpenContourVec   noImdepencyOpenContourVec
            for(auto& line:validNoImdepencyOpenContourVec) // 过滤剩余的自支撑线
            {
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContour_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContour_XY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
        }

        {

            //for(auto& line:validNoImdepencyOpenContourVec) //  validNoImdepencyOpenContourVec   noImdepencyOpenContourVec
            for(int i=0;i<validNoImdepencyOpenContourVec.size();i++) // 过滤剩余的自支撑线
            {
                auto& line = validNoImdepencyOpenContourVec[i];
                std::vector<QVector3D> pointVec;
                std::vector<QVector3D> pointxyVec;
                //auto& line = validNoImdepencyOpenContourVec[0];
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContour_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContour_XY_";
                pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+ QString::number(i);
                pathTemp1 += ".obj";
                MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
            }

        }

        {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            for(auto& line:oppositeNoImdepencyCloseContourVec) // 自支撑线所属于的封闭线
            {
                for(int index=0;index<line.size();index++)
                {
                    if(index==(line.size()-1)) //不是封闭的
                        continue;
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\oppositeNoImdepencyCloseContour_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\oppositeNoImdepencyCloseContour_XY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
        }

        {
            std::vector<QVector3D> pointVec;
            for(auto& paths:classifyContoursPolygonVec) //减去自支撑线单侧扩张区域后，再做内缩偏置后的结果
            {
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\afterExpandFilterANDInnerOffsetRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:clip_contoursBOffsetFilterPath)//  自支撑线单侧膨胀后与 外围边缘线 contoursA做交集，交集结果中不包含自支撑线的区域过滤去除后得到的结果
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLineExpandAndUnionAndFilterRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            {
                for(auto& path:clip_contoursBOffsetOriginalPath)//需要偏置的区域的偏置结果， 自支撑线单侧扩张的结果，这个结果并没有做过滤
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLineExpandAndUnionRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        {
            std::vector<QVector3D> pointVec;
            {
                for(auto& path:clip_contoursBOffsetIntersectionPath)//需要偏置的区域的偏置结果， 自支撑线单侧扩张的结果，这个结果并没有做过滤
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\supportLineExpandAndIntersectionRes_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }


        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:remainAreaPaths)//扩张过滤后剩余区域的边缘线
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\decreaseRemainAreaPath_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            {
                if(faceAreaIndex==10)
                {
                    //for(auto& paths:classifyContoursPolygonVec)
                    {
                        for(int i=0;i<remainAreaPaths.size();i++)//扩张过滤后剩余区域的边缘线
                        {
                            auto& path = remainAreaPaths[i];
                            std::vector<QVector3D> pointVec;
                            for(int index=0;index<path.size();index++)
                            {
                                TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                                pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                                OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                                TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                            }
                            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\decreaseRemainAreaPath_";
                            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                            pathTemp += ".obj";
                            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());
                        }
                    }
                }
            }


        }
        {
            for(int i=0;i<expandFilterclassifyContoursPolygonVec.size();i++)
            {
                std::vector<QVector3D> pointVec;
                auto& paths = expandFilterclassifyContoursPolygonVec[i];
                for(auto& path:paths)//扩张过滤后剩余区域的边缘线
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


                    }
                }
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\expandFilterContoursPolygonClassify_";
                pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+ "_" + QString::number(i);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());
            }


        }


        {
            std::vector<QVector3D> pointVec;
            //for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:openLineHalfExpandpathsTest)//需要偏置的区域的偏置结果
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\openLineHalfExpandpathsTest_";
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }

        { //test
            //if(faceAreaIndex==2)
            {
                for(int i=0;i<validNoImdepencyOpenContourVec.size();i++)
                {
                    std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec_inex;
                    validNoImdepencyOpenContourVec_inex.push_back(validNoImdepencyOpenContourVec[i]);
                    std::vector<bool> validIsLeftDirVec_index;
                    validIsLeftDirVec_index.push_back(validIsLeftDirVec[i]);
                    if(faceAreaIndex==0 && i==9)
                    {
                        i=i;
                    }
                    MeshCommonArg::offset_openContours6(validNoImdepencyOpenContourVec_inex,validIsLeftDirVec_index, 2.0,openLineHalfExpandpathsTest);
                    {
                        std::vector<QVector3D> pointVec;
                        std::vector<QVector3D> pointxyVec;
                        std::vector<QVector3D> startPointxyVec;

                        {
                            auto& line = validNoImdepencyOpenContourVec_inex[0];
                            for(int index=0;index<line.size();index++)
                            {
                                if(index==(line.size()-1)) //不是封闭的
                                    continue;
                                QVector3D& p = line[index];
                                pointVec.emplace_back(p[0],p[1],p[2]);
                                OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                                QVector3D& pNext = line[(index+1)%line.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                pointVec.emplace_back(p[0],p[1],p[2]);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                                OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                                QVector3D& pNext2 = line[(index+1)%line.size()];
                                OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                                std::vector<QVector3D> linePointVec2;
                                Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                                pointxyVec.emplace_back(p[0],p[1],0);
                                std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                                if(index==0)
                                {
                                    startPointxyVec.emplace_back(p[0],p[1],0);
                                }
                            }
                        }
                        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourVec_index";
                        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp += ".obj";
                        MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                        QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourVec_XY_index";
                        pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp1 += ".obj";
                        MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());

                        QString pathTemp2 = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourStartP_XY_index";
                        pathTemp2 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                        pathTemp2 += ".obj";
                        MeshCommonArg::writePoints( startPointxyVec,pathTemp2.toStdString());
                    }


                    std::vector<QVector3D> pointVec;
                    //for(auto& paths:classifyContoursPolygonVec)
                    {
                        for(auto& path:openLineHalfExpandpathsTest)//
                        {
                            for(int index=0;index<path.size();index++)
                            {
                                TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                                pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                                OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                                TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                                OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                                std::vector<QVector3D> linePointVec;
                                Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                            }
                        }
                    }
                    QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\validNoImdepencyOpenContourVecExpandpaths_";
                    pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp)+"_"+ QString::number(i);
                    pathTemp += ".obj";
                    MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                }
             }
        }
#endif


        std::vector<SupportTip> faceSamplingPointOffetFilterV;
        faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
        //在 xy 平面上判断是否包含在轮廓线中
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

       // std::vector<QVector3D> pointVecInsideArea;
        //std::vector<QVector3D> pointVecOutsideArea;
/*
        for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
            const auto& res = tempSet.insert(p);
            if(res.second)
            {
                TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                    oneAreaTip.push_back(p);
                   // pointVecInsideArea.push_back({(float)p.point[0],(float)p.point[1],0});

                }
                else
                {
                   // pointVecOutsideArea.push_back({(float)p.point[0],(float)p.point[1],0});

                    tempSet.erase(res.first);
                }
            }
        });
*/
        //构造边界上的支撑点
        std::vector<int> faceIdArea;
        for(auto& face:supportArea)
        {
            faceIdArea.push_back(face.idx());
        }
        std::sort(faceIdArea.begin(),faceIdArea.end());
        std::vector<SupportTip> boundarySupportTipVec;
        //if(faceAreaIndex==0)
           // faceAreaIndex = faceAreaIndex;

        getBoundaryTip(mesh,faceIdArea,classifyContoursPolygonVec,boundarySupportTipVec,faceAreaIndex,cntTemp,0);
        filterAreaTips(boundarySupportTipVec,faceSamplingPointV,anchorDistance,classifyContoursPolygonVec,oneAreaTip);

#ifdef NEED_SUPPORTFACE_CONTOUR_MODELOUT
        std::vector<QVector3D> pointInAreaVec;
        for(auto& tipTemp:oneAreaTip)
        {
            pointInAreaVec.push_back(QVector3D(tipTemp.point[0],tipTemp.point[1],tipTemp.point[2]));
        }
        std::vector<QVector3D> boundarySupportTipQPVec;
        for(auto& tipTemp:boundarySupportTipVec)
        {
            boundarySupportTipQPVec.push_back(QVector3D(tipTemp.point[0],tipTemp.point[1],tipTemp.point[2]));
        }
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecInsideArea_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointInAreaVec,pathTemp.toStdString());
        pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecBoundarySupportTipQPVec";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( boundarySupportTipQPVec,pathTemp.toStdString());
#endif
        /*
         //supportAreaBoundaryOffsetDis 这是边缘采样的偏置，得到边缘轮廓线在 xy平面上的投影，从投影线向悬垂区域做射线，得到悬垂区域的内缩轮廓点
         std::vector<std::vector<QVector2D>> offsetBoundaryContours;
         MeshCommonArg::offset_contours(contourVec, -supportAreaBoundaryOffsetDis,offsetBoundaryContours);
         std::vector<std::vector<QVector2D>> boundaryInterpolationContours;
         //边缘插值
         boundary2DInterpolation(offsetBoundaryContours,boundaryInterpolationContours);
         QVector3D up_direction(0,0,1);
         size_t intersect_id;
         QVector3D intersect_pt;
         std::vector<OpenMesh::FaceHandle> faceArea;
         bool isHitFront;
         for(auto& line:boundaryInterpolationContours)//边缘加强采样的点
         {
            for(auto& p:line)
            {

                bool res = collisionCheckHelpler->intersect(p, up_direction,intersect_id, intersect_pt,supportArea,isHitFront);
                if(res&&isHitFront)
                {
                    //faceSamplingPointOffetFilterV.emplace_back(intersect_pt[0],intersect_pt[1],intersect_pt[2]);
                    OpenMesh::Vec3d pTemp = {intersect_pt[0],intersect_pt[1],intersect_pt[2]};
                    OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(mesh.face_handle(intersect_id));
                    faceSamplingPointOffetFilterV.emplace_back(pTemp,fnTemp,SUPPORT_FACE_POINT);

                }
            }
         }
        */
        //*/




//用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
        #pragma omp critical(noConcurrentArea)
        {
            supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        }

    }

    isStopTipSearch();
    end_timer("samplingSupportFaceAreasTips time");
    return true;
}

void TreeSupportSearchTip::getOnePathsBoundaryTip(MyMesh& mesh,std::vector<int>& faceIdArea,TreeSupportLib_ClipperLib::Paths& paths,std::vector<SupportTip>& contoursSupportTipVecOut)
{
    TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
    MeshCommonArg::offset_openContours5(paths, (-1.f)*0.01,input_pathsBOffset); //*0.01
    std::vector<std::vector<OpenMesh::Vec3d>> contours;
    getBoundaryPathsSamplingPoint(input_pathsBOffset,contours);
    int resFalsePointCnt = 0;
    int resFalsePointIndex = 0;
    std::vector<int> resFalsePointIndexVec;
    for(auto& line:contours)
    {
        for(auto& xyPoint:line)//采样到的点在 xoy 平面上向上做射线
        {
            resFalsePointIndex++;
            QVector3D ray_origin ={(float)xyPoint[0],(float)xyPoint[1],-1e-5};
            QVector3D ray_direction(0,0,1);
            size_t intersect_id;
            QVector3D intersect_pt;
            bool isHitFront;
            bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceIdArea,isHitFront);
            if(res )//&& isHitFront
            {
                SupportTip tipTemp;
                tipTemp.faceId = (int)intersect_id;
                tipTemp.faceIndex = m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][(int)intersect_id];
                tipTemp.point = {intersect_pt[0],intersect_pt[1],intersect_pt[2]};
                tipTemp.attr = SUPPORT_FACE_POINT;
                tipTemp.attrChild = SUPPORT_FACE_POINT;
                tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(intersect_id));
                contoursSupportTipVecOut.push_back(std::move(tipTemp));
            }
            else
            {

                //assert(res);
                resFalsePointIndexVec.push_back(resFalsePointIndex); //resFalsePointIndexVec 中的点是一个个紧挨着的，所以存在对支撑点的bug影响，可能有一条长边的边缘没有支撑点，因为这条长边上的边缘点并没有形成支撑点。
                resFalsePointCnt++;//从原理上看，不应该跑到此处，收缩一些距离后必须所有点都能射到模型上的悬垂区域的面片上 ,但实际调试中会跑到此处，后面再深究
                //bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceIdArea,isHitFront);

                res = res;
            }

        }

    }

}
void   TreeSupportSearchTip::getPreAfterBoundaryTip(MyMesh& mesh, std::vector<int>& faceIdArea,std::vector<std::tuple<bool,TreeSupportLib_ClipperLib::Paths,TreeSupportLib_ClipperLib::Paths,float,bool,TreeSupportLib_ClipperLib::Paths,std::vector<TreeSupportLib_ClipperLib::Paths>,TreeSupportLib_ClipperLib::Paths,std::vector<std::vector<TreeSupportLib_ClipperLib::Paths>> >>& classifyContoursPolygonPreAfterVec,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVecOut,int faceAreaIndexTest,int cntTempTest,int typeTest)

//void TreeSupportSearchTip::getPreAfterBoundaryTip(MyMesh& mesh, std::vector<int>& faceIdArea,std::vector<std::tuple<bool,TreeSupportLib_ClipperLib::Paths,TreeSupportLib_ClipperLib::Paths,float,bool,TreeSupportLib_ClipperLib::Paths,std::vector<TreeSupportLib_ClipperLib::Paths>, TreeSupportLib_ClipperLib::Paths>>& classifyContoursPolygonPreAfterVec,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVecOut,int faceAreaIndexTest,int cntTempTest,int typeTest)
{
    std::sort(faceIdArea.begin(),faceIdArea.end());
    std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonBoundaryVec;
    //std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip> >> classifyContoursSupportTipPreAfterVec;
    for(auto& classifyContoursEle: classifyContoursPolygonPreAfterVec)
    {
         //没有缩进的一组边缘线

            TreeSupportLib_ClipperLib::Paths& prePaths =  std::get<1>(classifyContoursEle);
            float offset = std::get<3>(classifyContoursEle);
            std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreas =  std::get<6>(classifyContoursEle);
            std::vector<std::vector<TreeSupportLib_ClipperLib::Paths>>& longNarrowOffsetPathsVV =  std::get<8>(classifyContoursEle);
            std::vector<SupportTip> preContoursSupportTipVec;
            getOnePathsBoundaryTip(mesh,faceIdArea,prePaths,preContoursSupportTipVec);
            bool isOffset = std::get<0>(classifyContoursEle);
            bool isDivideSomeArea = std::get<4>(classifyContoursEle);
            std::vector<SupportTip> noDivideOffsetSearchSupportTipVec;
            std::vector<std::vector<SupportTip>> longNarrowAreaSupportTipVV;
            for(auto& oneLongNarrowAreaPaths:longNarrowAreas)
            {
                std::vector<SupportTip> oneLongNarrowAreaSupportTipVec;
                getOnePathsBoundaryTip(mesh,faceIdArea,oneLongNarrowAreaPaths,oneLongNarrowAreaSupportTipVec);
                longNarrowAreaSupportTipVV.push_back(std::move(oneLongNarrowAreaSupportTipVec) );

            }
            std::vector<std::vector<std::vector<SupportTip>>> oneLongNarrowAreaTipVV;
            for(auto& longNarrowOffsetPathsV:longNarrowOffsetPathsVV)
            {
                std::vector<std::vector<SupportTip>> oneLongNarrowAreaTipV;
                for(auto& longNarrowOffsetPaths:longNarrowOffsetPathsV )
                {
                    std::vector<SupportTip> oneLongNarrowOffsetSupportTipVec;
                    if(longNarrowOffsetPaths.size()>0)
                        getOnePathsBoundaryTip(mesh,faceIdArea,longNarrowOffsetPaths,oneLongNarrowOffsetSupportTipVec);
                    oneLongNarrowAreaTipV.push_back(std::move(oneLongNarrowOffsetSupportTipVec));
                }
                oneLongNarrowAreaTipVV.push_back(std::move(oneLongNarrowAreaTipV));
            }
            if(isOffset && isDivideSomeArea)
            {
                TreeSupportLib_ClipperLib::Paths& noDivideOffsetSearchPaths =  std::get<5>(classifyContoursEle);
                getOnePathsBoundaryTip(mesh,faceIdArea,noDivideOffsetSearchPaths,noDivideOffsetSearchSupportTipVec);
            }
            if(!isOffset)
            {
                classifyContoursSupportTipPreAfterVecOut.emplace_back(false,preContoursSupportTipVec,preContoursSupportTipVec,offset,false,preContoursSupportTipVec,longNarrowAreaSupportTipVV,preContoursSupportTipVec,oneLongNarrowAreaTipVV);
            }
            else
            {
                std::vector<SupportTip> afterContoursSupportTipVec;
                TreeSupportLib_ClipperLib::Paths& afterPaths =  std::get<2>(classifyContoursEle);
                getOnePathsBoundaryTip(mesh,faceIdArea,afterPaths,afterContoursSupportTipVec);
                std::vector<SupportTip> halfExpendSupportTipVec;
                TreeSupportLib_ClipperLib::Paths& halfExpendPaths =  std::get<7>(classifyContoursEle);
                getOnePathsBoundaryTip(mesh,faceIdArea,halfExpendPaths,halfExpendSupportTipVec);
                if(isOffset && isDivideSomeArea)
                {
                    classifyContoursSupportTipPreAfterVecOut.emplace_back(true,preContoursSupportTipVec,afterContoursSupportTipVec,offset,true,noDivideOffsetSearchSupportTipVec,longNarrowAreaSupportTipVV,halfExpendSupportTipVec,oneLongNarrowAreaTipVV);

                }
                else //有偏置但没有分割成多个部分
                {
                    classifyContoursSupportTipPreAfterVecOut.emplace_back(true,preContoursSupportTipVec,afterContoursSupportTipVec,offset,false,preContoursSupportTipVec,longNarrowAreaSupportTipVV,halfExpendSupportTipVec,oneLongNarrowAreaTipVV);

                }

            }

    }

    if(false && typeTest == 0)
    //if(typeTest == 0)//悬垂面的边缘类型, 调试发现就这个地方并发时引起崩溃
    {
        std::vector<QVector3D> xyBoundaryPointQPVec;
        for(auto& ele:classifyContoursSupportTipPreAfterVecOut)
        {
            std::vector<SupportTip>& afterContours = std::get<2>(ele);
            for(auto& tip:afterContours)
            {
                xyBoundaryPointQPVec.push_back(QVector3D(tip.point[0],tip.point[1],tip.point[2]));

            }
        }

        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecXyBoundaryPointQPVec_";
        pathTemp +=QString::number(faceAreaIndexTest) +"_"+ QString::number(cntTempTest);
        pathTemp += ".obj";
        //MeshCommonArg::writePoints( xyBoundaryPointQPVec,pathTemp.toStdString());//写文件这种操作不支持并发是吗？？？？
        constexpr float kScale = 1.0e6f;

        {
            std::vector<QVector3D> pointVec;
            for(auto& paths:classifyContoursPolygonBoundaryVec) //减去自支撑线单侧扩张区域后，再做内缩偏置后的结果
            {
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecXyBoundaryClassifyContoursPolygonBoundaryVec_";
            pathTemp +=QString::number(faceAreaIndexTest) +"_"+ QString::number(cntTempTest);
            pathTemp += ".obj";
           // MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
    }

}
void TreeSupportSearchTip::getBoundaryTip(MyMesh& mesh, std::vector<int>& faceIdArea,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec, std::vector<SupportTip>& boundarySupportTipVecOut,int faceAreaIndexTest,int cntTempTest,int typeTest)
{

    std::sort(faceIdArea.begin(),faceIdArea.end());
    std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonBoundaryVec;
    for(auto& paths:classifyContoursPolygonVec) //expandFilterclassifyContoursPolygonVec 扩张过滤后的结果再进行缩进过滤
    {
        TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
        MeshCommonArg::offset_openContours5(paths, (-1.f)*0.01,input_pathsBOffset); //*0.01
        //std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
        //MeshCommonArg::classifyContours(input_pathsBOffset,classifyContoursPolygonVecTemp);
        //std::copy(classifyContoursPolygonVecTemp.begin(),classifyContoursPolygonVecTemp.end(),std::back_inserter(classifyContoursPolygonBoundaryVec));

        classifyContoursPolygonBoundaryVec.push_back(std::move(input_pathsBOffset));
    }
    std::vector<OpenMesh::Vec3d> xyBoundaryPointVec;//边缘上进行采样
    getBoundarySamplingPoint(classifyContoursPolygonBoundaryVec, xyBoundaryPointVec); //classifyContoursPolygonVec
   /* // test 测试代码
    if(xyBoundaryPointVec.size()<1)
    {
        if(classifyContoursPolygonBoundaryVec.size()>0)
        {
            int sumTemp = 0;
            for(auto& ele:classifyContoursPolygonBoundaryVec)
            {
                sumTemp += ele.size();
            }
            if(sumTemp >0)
            {
                assert(!(xyBoundaryPointVec.size()<1));
                getBoundarySamplingPoint(classifyContoursPolygonBoundaryVec, xyBoundaryPointVec); //classifyContoursPolygonVec
            }
        }
    }
    */
    int resFalsePointCnt = 0;
    int resFalsePointIndex = 0;
    std::vector<int> resFalsePointIndexVec;
    for(auto& xyPoint:xyBoundaryPointVec)//采样到的点在 xoy 平面上向上做射线
    {
        resFalsePointIndex++;
        QVector3D ray_origin ={(float)xyPoint[0],(float)xyPoint[1],-1e-5};
        QVector3D ray_direction(0,0,1);
        size_t intersect_id;
        QVector3D intersect_pt;
        bool isHitFront;
        bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceIdArea,isHitFront);
        if(res )//&& isHitFront
        {
            SupportTip tipTemp;
            tipTemp.faceId = (int)intersect_id;
            tipTemp.faceIndex = m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][(int)intersect_id];
            tipTemp.point = {intersect_pt[0],intersect_pt[1],intersect_pt[2]};
            tipTemp.attr = SUPPORT_FACE_POINT;
            tipTemp.attrChild = SUPPORT_FACE_POINT;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(intersect_id));
            boundarySupportTipVecOut.push_back(std::move(tipTemp));
        }
        else
        {

            //assert(res);
            resFalsePointIndexVec.push_back(resFalsePointIndex); //resFalsePointIndexVec 中的点是一个个紧挨着的，所以存在对支撑点的bug影响，可能有一条长边的边缘没有支撑点，因为这条长边上的边缘点并没有形成支撑点。
            resFalsePointCnt++;//从原理上看，不应该跑到此处，收缩一些距离后必须所有点都能射到模型上的悬垂区域的面片上 ,但实际调试中会跑到此处，后面再深究
            //bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceIdArea,isHitFront);

            res = res;
        }
    }
    if(resFalsePointCnt>0)
    {
        //assert(!(resFalsePointCnt>0));
    }

    if(false && typeTest == 0)
    //if(typeTest == 0)//悬垂面的边缘类型, 调试发现就这个地方并发时引起崩溃
    {
        std::vector<QVector3D> xyBoundaryPointQPVec;
        for(auto& tipTemp:xyBoundaryPointVec)
        {
            xyBoundaryPointQPVec.push_back(QVector3D(tipTemp[0],tipTemp[1],tipTemp[2]));
        }
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecXyBoundaryPointQPVec_";
        pathTemp +=QString::number(faceAreaIndexTest) +"_"+ QString::number(cntTempTest);
        pathTemp += ".obj";
        //MeshCommonArg::writePoints( xyBoundaryPointQPVec,pathTemp.toStdString());//写文件这种操作不支持并发是吗？？？？
        constexpr float kScale = 1.0e6f;

        {
            std::vector<QVector3D> pointVec;
            for(auto& paths:classifyContoursPolygonBoundaryVec) //减去自支撑线单侧扩张区域后，再做内缩偏置后的结果
            {
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecXyBoundaryClassifyContoursPolygonBoundaryVec_";
            pathTemp +=QString::number(faceAreaIndexTest) +"_"+ QString::number(cntTempTest);
            pathTemp += ".obj";
           // MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
    }

}

bool TreeSupportSearchTip::filterNoImdepencyCurContourOld(std::vector<std::vector<QVector3D>> &contoursBIn,std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV )
{
    //std::vector<std::vector<QVector3D>> validContoursB;
    //std::vector<int> validContoursBIndexV;
   // filterNoImdepencyLineSpacing //支撑线的端点距离阈值，用于过滤靠太近的支撑线
    // filterNoImdepencyLineLen //支撑线的长度阈值，大于这个长度的直接保留用于扩张过滤
    float filterNoImdepencyLineSpacing = TreeSupportConfigHelper::treeSupportConfig.filterNoImdepencyLineSpacing;
    float filterNoImdepencyLineLen = TreeSupportConfigHelper::treeSupportConfig.filterNoImdepencyLineLen;
    if(noImdepencyContourVec.size()>0)
    {
        if(noImdepencyContourVec.size() <= 3)
        {
            for(int t1=0;t1<noImdepencyContourVec.size();t1++)
            {
                validContoursBIndexV.push_back(t1);
            }
            return true;
        }
        float maxNoImdepencyContourLen = -std::numeric_limits<float>::max();
        int maxNoImdepencyContourIndex = -1;
        std::vector<float> noImdepencyContourLenVec;
        for(int i=0;i<noImdepencyContourVec.size();i++) //找出最长的 支撑线
        {
            auto noImdepencyCurContourTemp = noImdepencyContourVec[i]; //第一条支撑线的闭环线存入 validContoursB
            float noImdepencyCurContourLenTemp = 0;
            for(int i=0;i<(noImdepencyCurContourTemp.size()-1);i++)
            {
                noImdepencyCurContourLenTemp += Math3DHelper::distance(noImdepencyCurContourTemp[i],noImdepencyCurContourTemp[i+1]);
            }
            noImdepencyContourLenVec.push_back(noImdepencyCurContourLenTemp);
            if(noImdepencyCurContourLenTemp>maxNoImdepencyContourLen)
            {
                maxNoImdepencyContourLen = noImdepencyCurContourLenTemp;
                maxNoImdepencyContourIndex = i;
            }
        }
        std::vector<QVector3D> pointV;
        auto noImdepencyCurContour = noImdepencyContourVec[maxNoImdepencyContourIndex]; //第一条支撑线的闭环线存入 validContoursB
        float noImdepencyCurContourLen = noImdepencyContourLenVec[maxNoImdepencyContourIndex];

        //validContoursB.push_back(contoursBIn[0]);
        validContoursBIndexV.push_back(maxNoImdepencyContourIndex);
        pointV.push_back(noImdepencyContourVec[maxNoImdepencyContourIndex][0]); //支撑线的两端记录
        pointV.push_back(noImdepencyContourVec[maxNoImdepencyContourIndex][noImdepencyContourVec[maxNoImdepencyContourIndex].size()-1]);

        for(int t1=1;t1<noImdepencyContourVec.size();t1++)
        {
            int t = (maxNoImdepencyContourIndex+t1)%noImdepencyContourVec.size();
            auto noImdepencyNextContour = noImdepencyContourVec[t];
            float noImdepencyNextContourLen = noImdepencyContourLenVec[t];

            if(noImdepencyNextContourLen>filterNoImdepencyLineLen) //足够长度的支撑线，直接保留用于扩张, 加入后可以反向过滤之前的短支撑线
            {
                std::vector<int> contoursBInextVTemp;
                for(int k=0;k<validContoursBIndexV.size();k++) //反向更新 validContoursBIndexV
                {
                    std::vector<QVector3D>& noImdepencyContourTemp = noImdepencyContourVec[validContoursBIndexV[k]];

                    float dis1 = Math3DHelper::distanceInXY(noImdepencyContourTemp[0],noImdepencyNextContour[0]);
                    float dis2 = Math3DHelper::distanceInXY(noImdepencyContourTemp[noImdepencyContourTemp.size()-1],noImdepencyNextContour[0] );
                    float dis3 = Math3DHelper::distanceInXY(noImdepencyContourTemp[0],noImdepencyNextContour[noImdepencyNextContour.size()-1]);
                    float dis4 = Math3DHelper::distanceInXY(noImdepencyContourTemp[noImdepencyContourTemp.size()-1],noImdepencyNextContour[noImdepencyNextContour.size()-1]);
                    //noImdepencyNextContour 两端距离之前找到的支撑线太近的，且之前的支撑线不够长的则把之前的这类支撑线过滤
                    if( (dis1 <filterNoImdepencyLineSpacing || dis2<filterNoImdepencyLineSpacing ||dis4 <filterNoImdepencyLineSpacing || dis4<filterNoImdepencyLineSpacing) && noImdepencyContourLenVec[validContoursBIndexV[k]] < filterNoImdepencyLineLen)
                    {
                        //过滤不加入contoursBInextVTemp
                    }
                    else
                    {
                        contoursBInextVTemp.push_back(validContoursBIndexV[k]);//支撑线保留用于扩张过滤
                    }
                }
                validContoursBIndexV = contoursBInextVTemp;
                pointV.clear();
                for(int k=0;k<validContoursBIndexV.size();k++) //反向更新 pointV
                {
                    int index = validContoursBIndexV[k];
                    pointV.push_back(noImdepencyContourVec[index][0]);
                    pointV.push_back(noImdepencyContourVec[index][noImdepencyContourVec[index].size()-1]);

                }
                noImdepencyCurContour = noImdepencyNextContour;
                noImdepencyCurContourLen = noImdepencyNextContourLen;
                validContoursBIndexV.push_back(t); //t支撑线保留用于扩张过滤
                pointV.push_back(noImdepencyContourVec[t][0]);
                pointV.push_back(noImdepencyContourVec[t][noImdepencyContourVec[t].size()-1]);

            }
            else //短的支撑线检测间距,这个也需要像前述方法一样保持与以往支撑线的间距才能纳入扩张过滤的支撑线
            {
                //前后两条支撑线之间的末尾，起始 的空间距离

                float dis = Math3DHelper::distanceInXY(noImdepencyCurContour[noImdepencyCurContour.size()-1], noImdepencyNextContour[0]);
                if(dis > filterNoImdepencyLineSpacing) //dis 小于阈值的被过滤不纳入扩张过滤， 距离相隔比较大的进一步判断与之前的记录保留的支撑线的间距是否足够大
                {
                    float disP2P = std::numeric_limits<float>::max();
                    for(int pIndex=0;pIndex<pointV.size();pIndex++) //contoursBIn[t] 的两端与之前的支撑线端点距离不能靠太近，那样才允许用于扩张过滤
                    {
                        float dis1 = Math3DHelper::distanceInXY(noImdepencyNextContour[0],pointV[pIndex]);
                        if(dis1<disP2P)
                        {
                            disP2P = dis1;
                        }
                        float dis2 = Math3DHelper::distanceInXY(noImdepencyNextContour[noImdepencyNextContour.size()-1],pointV[pIndex]);
                        if(dis2<disP2P)
                        {
                            disP2P = dis2;
                        }
                    }
                    if(disP2P > filterNoImdepencyLineSpacing )
                    {
                        noImdepencyCurContour = noImdepencyNextContour;
                        noImdepencyCurContourLen = noImdepencyNextContourLen;
                        //validContoursB.push_back(contoursBIn[t]);
                        validContoursBIndexV.push_back(t);
                        pointV.push_back(noImdepencyNextContour[0]);
                        pointV.push_back(noImdepencyNextContour[noImdepencyNextContour.size()-1]);
                    }

                }

            }

        }
        if(validContoursBIndexV.size() < 5)
        {
            for(int i=2;i<10;i++)
            {
                bool endflag= false;
                for(int t1=0;t1<noImdepencyContourVec.size();t1++)
                {
                    int t = (t1*i)%noImdepencyContourVec.size();
                    if(std::find( validContoursBIndexV.begin(),validContoursBIndexV.end(),t) == validContoursBIndexV.end())
                    {
                        validContoursBIndexV.push_back(t1);
                        if(validContoursBIndexV.size() >= 5)
                        {
                            endflag = true;
                            break;
                        }
                    }
                }
                if(endflag)
                    break;
            }
        }
    }

    return true;
}

bool TreeSupportSearchTip::filterNoImdepencyCurContour(std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV )
{
    /*
    std::map<QVector3D,int> p2ContourMap;
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        for(auto& p:noImdepencyContourVec[i])
        {
            p2ContourMap[p] = i;
        }
    }
    */

    constexpr float kScale = 1.0e6f;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    float kdSearchR = 1.f;
    std::map<int,int> kdPointIndex2ContourMap;
    std::map<int,QVector3D> line2middlePMap;
    int index=0;
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        QVector3D middleP(0,0,0);
        for_each(noImdepencyContourVec[i].begin(),noImdepencyContourVec[i].end(),[&](const QVector3D& p){
            KdTree::Point kdp ;
            kdp.x = p[0];
            kdp.y = p[1];
            kdp.z = p[2];
            pointCloud.pts.push_back(kdp);
            kdPointIndex2ContourMap[index] = i;
            index++;
            middleP += p;
        });
        middleP /= noImdepencyContourVec[i].size();
        line2middlePMap[i] = middleP;

    }
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(noImdepencyContourVec.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> filterContourIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {
        if(selectFlagV[kdPointIndex2ContourMap[t]]) //被过滤了的contour
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = kdSearchR*kdSearchR; //这个值不该写死
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        //filterSupportTipIndexV.push_back(t);
        for(auto& j:indexDistances)
        {
            if(kdPointIndex2ContourMap[j.first] != kdPointIndex2ContourMap[t])
            {
                float heightDis = std::abs( line2middlePMap[kdPointIndex2ContourMap[t]][2] - line2middlePMap[kdPointIndex2ContourMap[j.first]][2] );
                //if(heightDis >1.f) //均值高度落差大于阈值的，进行互斥过滤，这样实现纵向上的支撑线互斥
                {
                    filterContourIndexV.push_back(kdPointIndex2ContourMap[j.first]);//被过滤的支撑线
                    selectFlagV[kdPointIndex2ContourMap[j.first]] = true; //过滤掉 kdPointIndex2ContourMap[j.first]
                }


            }
        }
    }
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        if(std::find(filterContourIndexV.begin(),filterContourIndexV.end(),i) == filterContourIndexV.end())
        {//没被过滤的支撑线导出为有效
            validContoursBIndexV.push_back(i);
        }
    }
    return true;

}

//得到新的扩张线需要和过去的数组元素序号保持一致，方便后续流程的处理。
//支撑简化中 body_2.stl 模型中的头巾位置会加入少量支撑，因为 filterNoImdepencyCurContourBySortNew 削弱了自支撑线的长度，从而减少了作用范围。
bool TreeSupportSearchTip::filterNoImdepencyCurContourBySortNew(std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexVOut , std::vector<std::vector<QVector3D>>& noImdepencyContourVecCalOut)
{
    /*
    noImdepencyContourVecCalOut = noImdepencyContourVec;
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        validContoursBIndexVOut.push_back(i);
    }
    return true;
    */


    std::vector<std::pair<int,double>> lineLengthVec;
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        auto& line = noImdepencyContourVec[i];
        double length = Math3DHelper::calOpenLineLen(line);
        lineLengthVec.emplace_back(i,length);
    }
    //线长的 放置在前面
    std::sort(lineLengthVec.begin(),lineLengthVec.end(),[&](std::pair<int,double>& ele1,std::pair<int,double>& ele2){
            return ele1.second >  ele2.second;
    });

    std::vector<std::vector<QVector3D>> noImdepencyContourVecSort;
    std::map<int,int> sortIndex2OldIndexMap;
    for(int i=0; i< lineLengthVec.size();i++)
    {
        noImdepencyContourVecSort.push_back(noImdepencyContourVec[lineLengthVec[i].first]); //转成排序后的数组
        sortIndex2OldIndexMap[i] = lineLengthVec[i].first;
    }
    std::vector<std::vector<QVector3D>> noImdepencyContourVecCalTemp;
    std::vector<int> validContoursBIndexVTemp;
    filterNoImdepencyCurContourNew(noImdepencyContourVecSort,validContoursBIndexVTemp, noImdepencyContourVecCalTemp);
    noImdepencyContourVecCalOut.resize(noImdepencyContourVecCalTemp.size());
    validContoursBIndexVOut.clear();
    for(int i=0;i<noImdepencyContourVecCalTemp.size();i++) //排序后的支撑线计算结果映射回原先的顺序
    {
        noImdepencyContourVecCalOut[sortIndex2OldIndexMap[i]] = noImdepencyContourVecCalTemp[i];
    }
    for(auto& validIndex:validContoursBIndexVTemp)
    {
        validContoursBIndexVOut.push_back(sortIndex2OldIndexMap[validIndex]);
    }
    /*
    std::cout<<"filterNoImdepencyCurContourBySortNew: ";

    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        std::cout<<" "<<noImdepencyContourVec[i].size()<<"_"<<noImdepencyContourVecCalOut[i].size();
    }
     std::cout<<std::endl;
     std::cout<<"filterNoImdepencyCurContourBySortNewLess22222222222222: ";

     for(int i=0;i<noImdepencyContourVec.size();i++)
     {
         if(noImdepencyContourVec[i].size() > noImdepencyContourVecCalOut[i].size())
         {
             std::cout<<" "<<noImdepencyContourVec[i].size()<<"_"<<noImdepencyContourVecCalOut[i].size();
         }
     }
    std::cout<<std::endl;
    */
    return true;
}
bool TreeSupportSearchTip::filterNoImdepencyCurContourNew(std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV , std::vector<std::vector<QVector3D>>& noImdepencyContourVecCalOut)
{
    /*
    std::map<QVector3D,int> p2ContourMap;
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        for(auto& p:noImdepencyContourVec[i])
        {
            p2ContourMap[p] = i;
        }
    }
    */

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportFaceExpandOffset = curConfig.configNew.supportFaceExpandOffset;
    //supportFaceExpandOffset = 0.01f;
    constexpr float kScale = 1.0e6f;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    float influenceR = supportFaceExpandOffset;// 1.f; // 0.5f 对赤背龙模型没什么用，很多附近的支撑线没有被纳入过滤  1.f 又会带来shaogang模型多出很多支撑，因为少了很多支撑线
    float ignorPointDis = supportFaceExpandOffset; //1.f; //忽略前后点的阈值距离
    float ignorHeightDis = 0.2f; //产生互斥需要一定的高度落差，如果几乎在水平面上的支撑线不要去过滤，这样减少对shaogang  模型的影响
    float kdSearchR = influenceR;
    std::map<int,int> kdPointIndex2ContourMap;
    std::map<int,QVector3D> line2middlePMap;

    int index=0;
    std::vector<std::vector<KdTree::Point>> noImdepencyContourKdPVec;
    std::map<int,int> lineIndex2StartPosMap;
    int  sizeSum = 0;
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        QVector3D middleP(0,0,0);
        std::vector<KdTree::Point> kdPLine;
        for_each(noImdepencyContourVec[i].begin(),noImdepencyContourVec[i].end(),[&](const QVector3D& p){
            KdTree::Point kdp ;
            kdp.x = p[0];
            kdp.y = p[1];
            kdp.z = p[2];
            pointCloud.pts.push_back(kdp);
            kdPLine.push_back(kdp);
            kdPointIndex2ContourMap[index] = i;
            index++;
            middleP += p;
        });
        middleP /= noImdepencyContourVec[i].size();
        line2middlePMap[i] = middleP;
        noImdepencyContourKdPVec.push_back(std::move(kdPLine));
        lineIndex2StartPosMap[i] = sizeSum;
        sizeSum += noImdepencyContourVec[i].size();

    }
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(kdPointIndex2ContourMap.size(),false);
    std::vector<int> filterContourIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {
        if(selectFlagV[t]) //被过滤了的点
            continue;
        int lineIndex = kdPointIndex2ContourMap[t];
        int lineStart = lineIndex2StartPosMap[lineIndex];
        int lineEnd = lineStart + noImdepencyContourVec[lineIndex].size() -1;
        int remainPointNum = 0;
        for(int k=lineStart;k<=lineEnd;k++)
        {
            if(!selectFlagV[k])
                remainPointNum++;
            if(remainPointNum > 1)
                break;
        }
        if(remainPointNum < 2) //一条线如果只剩下一个点，那么这个点不要用于搜寻范围，而应该优先考虑被周围支撑线搜寻
        {
            continue;
        }
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = kdSearchR*kdSearchR; //这个值不该写死
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        //filterSupportTipIndexV.push_back(t);
        for(auto& j:indexDistances)
        {
            if(kdPointIndex2ContourMap[j.first] != kdPointIndex2ContourMap[t]) //不属于当前线的点，标记过滤
            {
                float heightDis = std::abs( line2middlePMap[kdPointIndex2ContourMap[t]][2] - line2middlePMap[kdPointIndex2ContourMap[j.first]][2] );
                if(heightDis > ignorHeightDis) //有一定的高度落差的支撑线才进行互斥
                {
                    selectFlagV[j.first] = true; //过滤掉 的点
                }
            }
        }
    }
    for(int i=0;i<noImdepencyContourVec.size();i++)
    {
        //计算削弱扩张效果后的支撑线
        auto& line = noImdepencyContourVec[i];
        int startIndex=0;
        for(int t=0;t<i;t++)
        {
            startIndex += noImdepencyContourVec[t].size();
        }
        int endIndex = startIndex + noImdepencyContourVec[i].size() - 1;
        //selectFlagV 中，【startIndex, endIndex 】 之间没有被过滤的点
        int remainStart = startIndex;
        int remainEnd = endIndex;
        bool isFindFirstFalse = false;
        bool isFindLastFalse = false;
        for(int curIndex=startIndex;curIndex<=endIndex;curIndex++)
        {
            if(!selectFlagV[curIndex])//找出第一个 false，和紧接着它的最后一个 false,这就是剩余的线
            {
                if(!isFindFirstFalse)
                {
                    remainStart = curIndex;
                    isFindFirstFalse = true;
                }
            }
            else //遇到 true
            {
                if(isFindFirstFalse)
                {
                    remainEnd = curIndex-1;
                    isFindLastFalse = true;
                    break;
                }
            }
        }
        if(!isFindFirstFalse)
        {
            //支撑线上的点全部被过滤
            noImdepencyContourVecCalOut.push_back(line);
        }
        else
        {
            if(!isFindLastFalse)//遇到第一个false后，后面全是 false直到末端，或者第一个false后面没有元素了
            {
                remainEnd = endIndex;
                int linePStartIndex = remainStart - startIndex;
                int linePEndIndex = remainEnd - startIndex;
                int prePIndex = linePStartIndex -1;
                prePIndex = (prePIndex>=0)?prePIndex:0;

                float dis = Math3DHelper::distance(line[prePIndex],line[linePStartIndex]);
                std::vector<QVector3D> lineNew;
                if(remainStart==remainEnd) //线只有最后一个点没有被过滤
                {
                    if(dis > ignorPointDis)
                    {
                        lineNew.push_back(line[prePIndex]);
                        lineNew.push_back(line[linePStartIndex]);
                        noImdepencyContourVecCalOut.push_back(lineNew);
                        validContoursBIndexV.push_back(noImdepencyContourVecCalOut.size()-1);
                    }
                    else
                    {
                        noImdepencyContourVecCalOut.push_back(line);
                    }

                }
                else//[remainStart,remainEnd] 没重合的首末点  ,remainEnd 是线的末尾
                {
                    if(dis > ignorPointDis)
                    {
                        lineNew.push_back(line[prePIndex]);
                    }
                    else
                    {
                    }
                    for(int pIndexTemp =linePStartIndex;pIndexTemp<=linePEndIndex;pIndexTemp++ )
                    {
                        lineNew.push_back(line[pIndexTemp]);
                    }
                    noImdepencyContourVecCalOut.push_back(lineNew);
                    validContoursBIndexV.push_back(noImdepencyContourVecCalOut.size()-1);
                }

            }
            else //正常找到了首末端，且首末端点可能发生重合,这种情况找到的 remainEnd 不可能是线的最后一个点
            {
                if(remainStart == remainEnd)
                {
                    int linePStartIndex = remainStart - startIndex;
                    int linePEndIndex = remainEnd - startIndex;
                    int linePEndNextIndex = linePEndIndex+1;
                    int linePrePIndex = linePStartIndex -1;
                    linePrePIndex = (linePrePIndex>=0)?linePrePIndex:0;
                    linePEndNextIndex = (linePEndNextIndex>=line.size())?linePEndIndex:linePEndNextIndex;
                    float disPre = Math3DHelper::distance(line[linePrePIndex],line[linePStartIndex]);
                    float disAfter = Math3DHelper::distance(line[linePEndIndex],line[linePEndNextIndex]);
                    std::vector<QVector3D> lineNew;
                    if(disPre<ignorPointDis && disAfter< ignorPointDis)
                    {
                        noImdepencyContourVecCalOut.push_back(line); //无效支撑线

                    }
                    else
                    {
                        if(disPre>= ignorPointDis)
                        {
                            lineNew.push_back(line[linePrePIndex]);
                        }
                        for(int pIndexTemp =linePStartIndex;pIndexTemp<=linePEndIndex;pIndexTemp++ )
                        {
                            lineNew.push_back(line[pIndexTemp]);
                        }
                        if(disAfter>= ignorPointDis)
                        {
                            lineNew.push_back(line[linePEndNextIndex]);
                        }
                        noImdepencyContourVecCalOut.push_back(lineNew);
                        validContoursBIndexV.push_back(noImdepencyContourVecCalOut.size()-1);

                    }


                }
                else //正常的首末端，不重合的
                {
                    int linePStartIndex = remainStart - startIndex;
                    int linePEndIndex = remainEnd - startIndex;
                    int linePEndNextIndex = linePEndIndex+1;
                    linePEndNextIndex = (linePEndNextIndex>=line.size())?linePEndIndex:linePEndNextIndex;

                    int linePrePIndex = linePStartIndex -1;
                    linePrePIndex = (linePrePIndex>=0)?linePrePIndex:0;

                    float disPre = Math3DHelper::distance(line[linePrePIndex],line[linePStartIndex]);
                    float disAfter = Math3DHelper::distance(line[linePEndIndex],line[linePEndNextIndex]);
                    std::vector<QVector3D> lineNew;

                    if(disPre>= ignorPointDis)
                    {
                        lineNew.push_back(line[linePrePIndex]);
                    }
                    for(int pIndexTemp =linePStartIndex;pIndexTemp<=linePEndIndex;pIndexTemp++ )
                    {
                        lineNew.push_back(line[pIndexTemp]);
                    }
                    if(disAfter>= ignorPointDis)
                    {
                        lineNew.push_back(line[linePEndNextIndex]);
                    }
                    noImdepencyContourVecCalOut.push_back(lineNew);
                    validContoursBIndexV.push_back(noImdepencyContourVecCalOut.size()-1);

                }
            }
        }

    }

    return true;

}

//根据非悬空线（自支撑线）的端点之间的距离去过滤自支撑线
bool TreeSupportSearchTip::filterNoImdepencyCurContour(std::vector<std::vector<QVector3D>> &contoursBIn,std::vector<std::vector<QVector3D>>& noImdepencyContourVec,std::vector<int>& validContoursBIndexV )
{
    //std::vector<std::vector<QVector3D>> validContoursB;
    //std::vector<int> validContoursBIndexV;
    // filterNoImdepencyLineSpacing //支撑线的端点距离阈值，用于过滤靠太近的支撑线
    // filterNoImdepencyLineLen //支撑线的长度阈值，大于这个长度的直接保留用于扩张过滤
    float filterNoImdepencyLineSpacing = TreeSupportConfigHelper::treeSupportConfig.filterNoImdepencyLineSpacing;
    float filterNoImdepencyLineLen = TreeSupportConfigHelper::treeSupportConfig.filterNoImdepencyLineLen;
    if(noImdepencyContourVec.size()>0)
    {
        if(true || noImdepencyContourVec.size() <= 3)
        //if(noImdepencyContourVec.size() <= 3)
        {
            for(int t1=0;t1<noImdepencyContourVec.size();t1++)
            {
                validContoursBIndexV.push_back(t1);
            }
            return true;
        }
        float maxNoImdepencyContourLen = -std::numeric_limits<float>::max();
        int maxNoImdepencyContourIndex = -1;
        std::vector<float> noImdepencyContourLenVec;
        for(int i=0;i<noImdepencyContourVec.size();i++) //找出最长的 支撑线
        {
            auto noImdepencyCurContourTemp = noImdepencyContourVec[i]; //第一条支撑线的闭环线存入 validContoursB
            float noImdepencyCurContourLenTemp = 0;
            for(int i=0;i<(noImdepencyCurContourTemp.size()-1);i++)
            {
                noImdepencyCurContourLenTemp += Math3DHelper::distance(noImdepencyCurContourTemp[i],noImdepencyCurContourTemp[i+1]);
            }
            noImdepencyContourLenVec.push_back(noImdepencyCurContourLenTemp);
            if(noImdepencyCurContourLenTemp>maxNoImdepencyContourLen)
            {
                maxNoImdepencyContourLen = noImdepencyCurContourLenTemp;
                maxNoImdepencyContourIndex = i;
            }
        }
        std::vector<QVector3D> pointV;
        auto noImdepencyCurContour = noImdepencyContourVec[maxNoImdepencyContourIndex]; //第一条支撑线的闭环线存入 validContoursB
        float noImdepencyCurContourLen = noImdepencyContourLenVec[maxNoImdepencyContourIndex];

        //validContoursB.push_back(contoursBIn[0]);
        validContoursBIndexV.push_back(maxNoImdepencyContourIndex);
        pointV.push_back(noImdepencyContourVec[maxNoImdepencyContourIndex][0]); //支撑线的两端记录
        pointV.push_back(noImdepencyContourVec[maxNoImdepencyContourIndex][noImdepencyContourVec[maxNoImdepencyContourIndex].size()-1]);

        for(int t1=1;t1<noImdepencyContourVec.size();t1++)
        {
            int t = (maxNoImdepencyContourIndex+t1)%noImdepencyContourVec.size();
            auto noImdepencyNextContour = noImdepencyContourVec[t];
            float noImdepencyNextContourLen = noImdepencyContourLenVec[t];

            if(noImdepencyNextContourLen>filterNoImdepencyLineLen) //足够长度的支撑线，直接保留用于扩张, 加入后可以反向过滤之前的短支撑线
            {
                std::vector<int> contoursBInextVTemp;
                int indexTemp= validContoursBIndexV.size()-1;
                for(int k=validContoursBIndexV.size()-1;k>=0;k--) //反向更新 validContoursBIndexV,过滤之前的紧挨着当前要加入的支撑线的 前方支撑线
                {
                    std::vector<QVector3D>& noImdepencyContourTemp = noImdepencyContourVec[validContoursBIndexV[k]];

                    float dis1 = Math3DHelper::distanceInXY(noImdepencyContourTemp[0],noImdepencyNextContour[0]);
                    float dis2 = Math3DHelper::distanceInXY(noImdepencyContourTemp[noImdepencyContourTemp.size()-1],noImdepencyNextContour[0] );
                    float dis3 = Math3DHelper::distanceInXY(noImdepencyContourTemp[0],noImdepencyNextContour[noImdepencyNextContour.size()-1]);
                    float dis4 = Math3DHelper::distanceInXY(noImdepencyContourTemp[noImdepencyContourTemp.size()-1],noImdepencyNextContour[noImdepencyNextContour.size()-1]);
                    indexTemp = k;
                    //noImdepencyNextContour 两端距离之前找到的支撑线太近的，且之前的支撑线不够长的则把之前的这类支撑线过滤
                    if( (dis1 <filterNoImdepencyLineSpacing || dis2<filterNoImdepencyLineSpacing ||dis4 <filterNoImdepencyLineSpacing || dis4<filterNoImdepencyLineSpacing) && noImdepencyContourLenVec[validContoursBIndexV[k]] < filterNoImdepencyLineLen)
                    {
                        //过滤不加入contoursBInextVTemp
                    }
                    else
                    {
                        //break;
                        contoursBInextVTemp.push_back(validContoursBIndexV[k]);//支撑线保留用于扩张过滤
                    }
                }
                for(int i=0;i<=indexTemp;i++)
                {
                    //contoursBInextVTemp.push_back(validContoursBIndexV[i]);//支撑线保留用于扩张过滤
                }
                validContoursBIndexV = contoursBInextVTemp;
                pointV.clear();
                for(int k=0;k<validContoursBIndexV.size();k++) //反向更新 pointV
                {
                    int index = validContoursBIndexV[k];
                    pointV.push_back(noImdepencyContourVec[index][0]);
                    pointV.push_back(noImdepencyContourVec[index][noImdepencyContourVec[index].size()-1]);

                }
                noImdepencyCurContour = noImdepencyNextContour;
                noImdepencyCurContourLen = noImdepencyNextContourLen;
                validContoursBIndexV.push_back(t); //t支撑线保留用于扩张过滤
                pointV.push_back(noImdepencyContourVec[t][0]);
                pointV.push_back(noImdepencyContourVec[t][noImdepencyContourVec[t].size()-1]);

            }
            else //短的支撑线检测间距,这个也需要像前述方法一样保持与以往支撑线的间距才能纳入扩张过滤的支撑线
            {
                //前后两条支撑线之间的末尾，起始 的空间距离

                float dis = Math3DHelper::distanceInXY(noImdepencyCurContour[noImdepencyCurContour.size()-1], noImdepencyNextContour[0]);
                float dis2 = Math3DHelper::distanceInXY(noImdepencyCurContour[0], noImdepencyNextContour[0]);
                float dis3 = Math3DHelper::distanceInXY(noImdepencyCurContour[noImdepencyCurContour.size()-1], noImdepencyNextContour[noImdepencyNextContour.size()-1]);
                float dis4 = Math3DHelper::distanceInXY(noImdepencyCurContour[0], noImdepencyNextContour[noImdepencyNextContour.size()-1]);

                if(dis > filterNoImdepencyLineSpacing && dis2 > filterNoImdepencyLineSpacing && dis3 > filterNoImdepencyLineSpacing && dis4 > filterNoImdepencyLineSpacing) //dis 小于阈值的被过滤不纳入扩张过滤， 距离相隔比较大的进一步判断与之前的记录保留的支撑线的间距是否足够大
                //if(dis > filterNoImdepencyLineSpacing)
                {

                    noImdepencyCurContour = noImdepencyNextContour;
                    noImdepencyCurContourLen = noImdepencyNextContourLen;
                    //validContoursB.push_back(contoursBIn[t]);
                    validContoursBIndexV.push_back(t);
                    pointV.push_back(noImdepencyNextContour[0]);
                    pointV.push_back(noImdepencyNextContour[noImdepencyNextContour.size()-1]);


                }

            }

        }

        if(validContoursBIndexV.size() < 4)
        {
            for(int i=2;i<10;i++)
            {
                bool endflag= false;
                for(int t1=0;t1<noImdepencyContourVec.size();t1++)
                {
                    int t = (t1*i)%noImdepencyContourVec.size();
                    if(std::find( validContoursBIndexV.begin(),validContoursBIndexV.end(),t) == validContoursBIndexV.end())
                    {
                        validContoursBIndexV.push_back(t1);
                        if(validContoursBIndexV.size() >= 4)
                        {
                            endflag = true;
                            break;
                        }
                    }
                }
                if(endflag)
                    break;
            }
        }

    }

    return true;
}


//input_pathsBOffset 膨胀的结果   ，output_paths 整体减自支撑区域的结果  contoursBIn顺着支撑线外侧扩张一领域的区域边缘
// noImdepencyContourVec 支撑线,不再使用这个参数   outsideBoundaryIndex 不再使用该参数
// input_pathsBOffset 自支撑线单侧扩张的结果
//clip_contoursBOffsetFilterPath 自支撑线单侧膨胀后与 外围边缘线 contoursA做交集，交集结果中不包含自支撑线的区域过滤去除后得到的结果
//contoursA 减去 clip_contoursBOffsetIntersectionPath遗留有效的区域 =  output_paths区域
bool TreeSupportSearchTip::contoursADecreaseOpenB(std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursBIn,std::vector<bool>& validIsLeftDirVec, const std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator>& nodepencyEdgeSet,float offsetDis,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetFilterPath,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetOriginalPath,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetIntersectionPath ,TreeSupportLib_ClipperLib::Paths& output_paths)
{
    constexpr float kScale = 1.0e6f;
    TreeSupportLib_ClipperLib::Paths input_pathsA;
    std::for_each(contoursA.cbegin(), contoursA.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_pathsA.push_back(std::move(input_path));
    });

    //计算长度，准备做过滤
    std::vector<std::vector<QVector3D>> validContoursB;
     std::vector<int> validContoursBIndexV;

    if(contoursBIn.size() >0)
    {
        TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
        //contoursBIn支撑线与外层一领域区域围成的封闭曲线可能是竖直的，平行于Z轴的，这类线条无法水平方向扩张，所以input_pathsBOffset结果会为空，暂时忽略这种情况，简化逻辑。？？？？
        // contoursBIn支撑线的外层一领域的线条落在contoursA的那一侧，这种情况是否可能？？在寻找支撑线的逻辑判断中把这种情况的支撑线排除了，需要确定下寻找支撑线的逻辑中是否真不会出现这种情况，否则扩张过滤中减去支撑线膨胀区域的逻辑就错了，减去的会是外层一领域的膨胀区域
        //MeshCommonArg::offset_openContours4(contoursBIn, offsetDis,input_pathsBOffset);
        MeshCommonArg::offset_openContours6(contoursBIn, validIsLeftDirVec,offsetDis,input_pathsBOffset); //改用向模型内侧进行偏置
        clip_contoursBOffsetOriginalPath = input_pathsBOffset;
        TreeSupportLib_ClipperLib::Clipper clipper;
        TreeSupportLib_ClipperLib::Paths supportOffsetpathsOffsetTemp;
        clipper.AddPaths(input_pathsA,TreeSupportLib_ClipperLib::ptSubject,true);
        clipper.AddPaths(input_pathsBOffset,TreeSupportLib_ClipperLib::ptClip,true);

        //TreeSupportLib_ClipperLib::Paths output_paths;
        clipper.Execute(TreeSupportLib_ClipperLib::ctIntersection, supportOffsetpathsOffsetTemp,TreeSupportLib_ClipperLib::pftNonZero);

       // clip_pathsBOffset = input_pathsBOffset;
        //clipper.Execute(TreeSupportLib_ClipperLib::ctDifference, output_paths,TreeSupportLib_ClipperLib::pftNonZero);



        //TreeSupportLib_ClipperLib::Paths supportOffsetpathsOffset;
        clip_contoursBOffsetIntersectionPath = supportOffsetpathsOffsetTemp;

        std::vector<bool> pathOrientV;
        {
            for(auto& pathTemp:clip_contoursBOffsetIntersectionPath)
            {
                bool pathDir = TreeSupportLib_ClipperLib::Orientation(pathTemp);
                pathOrientV.push_back(pathDir);
            }
        }
        std::vector<TreeSupportLib_ClipperLib::Paths> supportOffsetpathsOffsetClssfyVTemp;
        MeshCommonArg::classifyContours(supportOffsetpathsOffsetTemp,supportOffsetpathsOffsetClssfyVTemp);


        TreeSupportLib_ClipperLib::Paths supportOffsetpathsOffset;
        if(supportOffsetpathsOffsetTemp.size() <2)
            supportOffsetpathsOffset = supportOffsetpathsOffsetTemp;
        else
        {
            for(auto& supportOffsetpathsOffsetClssfyTemp:supportOffsetpathsOffsetClssfyVTemp)//一组代表一个区域，一个区域可以是中空的，所以可能内部有多条边缘线，这个多条边缘线只要
            {
                    bool isfind = false;
                    for(int i=0;i<supportOffsetpathsOffsetClssfyTemp.size();i++)//分组后，一组中一条线上包含了 自支撑线则认为该分组有效的被扩张区域，但这个逻辑存在问题？？？ 为何该分组中不包含的部分为何不能略去？？
                    {
                        TreeSupportLib_ClipperLib::Path pathTemp = supportOffsetpathsOffsetClssfyTemp[i];
                        for(int j=0;j<pathTemp.size();j++)
                        {
                            TreeSupportLib_ClipperLib::IntPoint p1 = pathTemp[j];
                            TreeSupportLib_ClipperLib::IntPoint p2 = pathTemp[(j+1)%pathTemp.size()];
                            if( nodepencyEdgeSet.find(std::make_pair(p1,p2)) != nodepencyEdgeSet.end() )
                            {
                                //supportOffsetpathsOffset.push_back(pathTemp);
                                isfind = true;
                                break;
                            }
                        }
                        if(isfind)
                        {
                            break;
                        }
                        if(!isfind)
                        {
                            //过滤不要的path
                        }
                    }
                    if(isfind)
                    {
                        for(int i=0;i<supportOffsetpathsOffsetClssfyTemp.size();i++)
                        {
                            TreeSupportLib_ClipperLib::Path pathTemp = supportOffsetpathsOffsetClssfyTemp[i];
                            supportOffsetpathsOffset.push_back(pathTemp);
                        }
                    }

            }

        }

        ///temp
        clip_contoursBOffsetFilterPath = supportOffsetpathsOffset; //clip_pathsBOffset 是validContoursB膨胀后与模型区域的交集，该交集中进行过滤后剩余的部分
        clipper.Clear(); //必须清空以免受前面处理的干扰

        clipper.AddPaths(input_pathsA,TreeSupportLib_ClipperLib::ptSubject,true);
        clipper.AddPaths(supportOffsetpathsOffset,TreeSupportLib_ClipperLib::ptClip,true);
        //TreeSupportLib_ClipperLib::Paths output_paths;
        clipper.Execute(TreeSupportLib_ClipperLib::ctDifference, output_paths,TreeSupportLib_ClipperLib::pftNonZero);


    }
    else
    {
        output_paths = input_pathsA;
    }

    return true;
}

//此处对于小区域内每个线段都很短，但弯曲又很厉害的情况，插值可以考虑更好的方法？？
void TreeSupportSearchTip::boundary2DInterpolation(std::vector<std::vector<QVector2D>>& contoursInput,std::vector<std::vector<QVector2D>>& contoursOut)
{
    std::vector<QVector2D> lineNew;
    float dis = 0.f;
    QVector2D insertP;
    int index = 1;
    for(auto& line:contoursInput)
    {
        lineNew.clear();
        QVector2D cur = line[0];
        lineNew.push_back(cur);
        for(int i=1;i<=line.size();i++)
        {
            index = i%line.size();
            dis = cur.distanceToPoint(line[index]);
            if(dis < TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity)
            {
                continue;
            }
            else
            {
                if(dis > 1.5*TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity)
                {
                    int seg = std::ceil(dis/TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity)-1; //插入 seg 个点
                    for(int j=0;j<seg;j++)
                    {
                        insertP = cur + (line[index]-cur)*(float(j+1)/(seg+1));
                        lineNew.push_back(insertP);
                    }
                }
                cur = line[index];
                lineNew.push_back(cur);
            }
        }
        lineNew.pop_back(); //去除最后一次重复添加的起始点
        contoursOut.push_back(lineNew);
    }

}

bool TreeSupportSearchTip::samplingSupportFaceAreasTips(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1e4f;
    std::vector<SupportTip> oneAreaTip;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域



    auto supportFaceVVItr = supportFaceVV.begin();
    while(supportFaceVVItr != supportFaceVV.end())
    {
        oneAreaTip.clear();
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);


        /* 偏置，边缘加强采样功能暂时关闭。
         std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
         MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);
         std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
         for(auto& line:boundaryLineResVec)
         {
             std::vector<QVector3D> contourTemp;
             MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
             contourVec.push_back(std::move(contourTemp));
         }
         std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
         MeshCommonArg::offset_contours(contourVec, -(supportAreaBoundaryOffsetDis + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity),offsetFilterContours);
         std::vector<std::vector<PointInPolygon::Point>> contoursPolygen;
         MeshCommonArg::exchangeContourFromQvec2PolygonPoint(offsetFilterContours,contoursPolygen );
         std::vector<std::vector<std::vector<PointInPolygon::Point>>> classifyContoursPolygonVec;
         MeshCommonArg::classifyContours(contoursPolygen,classifyContoursPolygonVec); //对偏置后的轮廓线完成了分组，每组中的0序号是外层轮廓线
         std::vector<OpenMesh::Vec3d> faceSamplingPointOffetFilterV;
         faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
         for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const OpenMesh::Vec3d& p){
                PointInPolygon::Point polygonP(static_cast<long long>(p[0]*kScale),static_cast<long long>(p[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                }
         });
         std::vector<std::vector<QVector2D>> offsetBoundaryContours;
         MeshCommonArg::offset_contours(contourVec, -supportAreaBoundaryOffsetDis,offsetBoundaryContours);
         std::vector<std::vector<QVector2D>> boundaryInterpolationContours;
         boundary2DInterpolation(offsetBoundaryContours,boundaryInterpolationContours);
         QVector3D up_direction(0,0,1);
         size_t intersect_id;
         QVector3D intersect_pt;
         std::vector<OpenMesh::FaceHandle> faceArea;
         bool isHitFront;
         for(auto& line:boundaryInterpolationContours)//边缘加强采样的点
         {
            for(auto& p:line)
            {

                bool res = m_meshBvh.intersect(p, up_direction,intersect_id, intersect_pt,supportArea,isHitFront);
                if(res&&isHitFront)
                {
                    faceSamplingPointOffetFilterV.emplace_back(intersect_pt[0],intersect_pt[1],intersect_pt[2]);
                }
            }
         }*/

        // SupportTipComparator::updateDistance(50);
        //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);


        //方便调试，暂时不做随机处理
        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;
        for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
        {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

        }

        supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        supportFaceVVItr++;
    }

    end_timer("samplingSupportFaceAreasTips time");
    //});
    return true;
}
bool TreeSupportSearchTip::searchLowestLineAroundFaces(MyMesh& mesh,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& lineRangeFaceVOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    bool reinforceLowestLine = curConfig.configNew.reinforceLowestLine;
    //std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceVOut;
    if(reinforceLowestLine)
    {
        for(auto& line:supportEdgeVV)
        {
            for(auto& hfe:line)
            {
                std::set<OpenMesh::FaceHandle> faceInCylinderVec;
                std::set<OpenMesh::FaceHandle> faceInCylinderSetNoFilter;
                //MeshCommonArg::getCylinderRegionFacesByHalfedgFilterUpFace(mesh, hfe,reinforceBallR,faceInCylinderVec);
                MeshCommonArg::getCylinderRegionFacesByHalfedg(mesh, hfe,reinforceBallR,faceInCylinderVec,faceInCylinderSetNoFilter); //这个函数不过滤边周围的朝上的面片，这样方便检查最低线是否查找正确，不正确的区域导入程序运行即可跟踪调试。
                lineRangeFaceVOut.emplace_back(hfe,faceInCylinderVec);
            }
        }
    }

    return true;

}
bool TreeSupportSearchTip::isNeedSamplingLowestLineTips(MyMesh& mesh,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV)
{
    float noNeedReinfroceLen = 0.f;
    float wholeReinforceLen = 0.f;
    for(auto& line:supportEdgeVV)
    {
        for(auto& hf:line)
        {
            float hfLen = mesh.calc_edge_length(hf);
            wholeReinforceLen += hfLen;
            OpenMesh::VertexHandle fromV = mesh.from_vertex_handle(hf);
            OpenMesh::VertexHandle toV = mesh.to_vertex_handle(hf);
            OpenMesh::Vec3d fromVP = mesh.point(fromV);
            OpenMesh::Vec3d toVP = mesh.point(toV);
            OpenMesh::Vec3d centerP = (fromVP+toVP)/2;
            OpenMesh::Vec3d hfDir = toVP - fromVP;
            hfDir.normalized();
            OpenMesh::Vec3d downDir(0,0,-1);
            OpenMesh::Vec3d searchDir = Math3DHelper::crossProduct(hfDir,downDir);
            size_t intersect_id;
            QVector3D intersect_pt;
            bool isHitFront;
            QVector3D ray_origin(centerP[0],centerP[1],centerP[2]);
            QVector3D ray_direction(searchDir[0],searchDir[1],searchDir[2]);
            bool isNeedReinfore = true;
            bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,isHitFront);
            if(res && isHitFront)
            {
                float disTemp = Math3DHelper::distance(intersect_pt,ray_origin);
                if(disTemp < 1.f)
                {
                    isNeedReinfore = false;
                }
            }
            if(isNeedReinfore)
            {
                ray_direction = -ray_direction; // 取反方向则测试一次
                bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,isHitFront);
                if(res && isHitFront)
                {
                    float disTemp = Math3DHelper::distance(intersect_pt,ray_origin);
                    if(disTemp < 1.f)
                    {
                        isNeedReinfore = false;
                    }
                }
            }

            if(!isNeedReinfore) //不用加强的最低线的线段
            {
                noNeedReinfroceLen  += hfLen;
            }
        }
    }

    float scale = noNeedReinfroceLen / wholeReinforceLen;
    if(scale > 0.6) //不需要加强的线段总长度占比
        return false;
    return true;
}

bool TreeSupportSearchTip::getLowestLineRangeFace(MyMesh& mesh,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineRangeFaceVOut,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineNoFilterRangeFaceVOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    bool reinforceLowestLine = curConfig.configNew.reinforceLowestLine;

    //if(reinforceLowestLine) //加强关闭只是关闭加强点采样，加强区域还是要识别出来用于与 悬垂区域最低区域点的互斥效果
    #pragma omp parallel for
    for(int i=0;i< lowestEdgeVV.size();i++)
    {
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineNoFilterRangeFaceTemp;
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceVTemp;
        auto& supportEdgeVV = lowestEdgeVV[i];
        for(auto& line:supportEdgeVV)
        {
            for(auto& hfe:line)
            {
                std::set<OpenMesh::FaceHandle> faceInCylinderVec;
                std::set<OpenMesh::FaceHandle> faceInCylinderSetNoFilter;
                //MeshCommonArg::getCylinderRegionFacesByHalfedgFilterUpFace(mesh, hfe,reinforceBallR,faceInCylinderVec);
                MeshCommonArg::getCylinderRegionFacesByHalfedg(mesh, hfe,reinforceBallR,faceInCylinderVec,faceInCylinderSetNoFilter); //这个函数不过滤边周围的朝上的面片，这样方便检查最低线是否查找正确，不正确的区域导入程序运行即可跟踪调试。
                lineRangeFaceVTemp.emplace_back(hfe,faceInCylinderVec);
                lineNoFilterRangeFaceTemp.emplace_back(hfe,faceInCylinderSetNoFilter);
            }
        }
         #pragma omp critical(noConcurrentArea)
        {
            lineRangeFaceVOut.emplace_back(i,lineRangeFaceVTemp);
            lineNoFilterRangeFaceVOut.emplace_back(i,lineNoFilterRangeFaceTemp);
        }

    }

    return true;
}

//一簇最低线的周围采样，多簇需要多次循环调用
bool TreeSupportSearchTip::samplingLowestLineTips(MyMesh& mesh,int index,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineNoFilterRangeFaceVVIn,std::vector<std::pair<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> >>& lineRangeFaceV, std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV,std::vector<SupportTip>& lowestLinesAroundTip)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float reinforceBallR = curConfig.configOld.supportParaBar.reinforceHeight;
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    bool reinforceLowestLine = curConfig.configNew.reinforceLowestLine;
    std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& lineNoFilterRangeFaceVEle = lineNoFilterRangeFaceVVIn[index].second;
    std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& lineRangeFaceVEle = lineRangeFaceV[index].second;
    /*
    //std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceVOut;
    //if(reinforceLowestLine) //加强关闭只是关闭加强点采样，加强区域还是要识别出来用于与 悬垂区域最低区域点的互斥效果
    {
        for(auto& line:supportEdgeVV)
        {
            for(auto& hfe:line)
            {
                std::set<OpenMesh::FaceHandle> faceInCylinderVec;
                std::set<OpenMesh::FaceHandle> faceInCylinderSetNoFilter;
                //MeshCommonArg::getCylinderRegionFacesByHalfedgFilterUpFace(mesh, hfe,reinforceBallR,faceInCylinderVec);
                MeshCommonArg::getCylinderRegionFacesByHalfedg(mesh, hfe,reinforceBallR,faceInCylinderVec,faceInCylinderSetNoFilter); //这个函数不过滤边周围的朝上的面片，这样方便检查最低线是否查找正确，不正确的区域导入程序运行即可跟踪调试。
                lineRangeFaceVOut.emplace_back(hfe,faceInCylinderVec);
                lineNoFilterRangeFaceV.emplace_back(hfe,faceInCylinderSetNoFilter);
            }
        }
    }
    */

    OpenMesh::Vec3d verticalDir(0,0,-1);
    std::vector<SupportTip> faceSamplingPointV;
    SupportTipComparator::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; // tempSet 需要先放入最低线上的点，这样才能与加强点保持距离
    if(reinforceLowestLine) //初始化 tempSet，保证加强点距离最低线有一定间距
    {
        SupportTipComparator::updateDistance(0.001f);
        for(auto& line:supportEdgeVV)
        {
            for(auto& hfe:line)
            {
                OpenMesh::Vec3d pTemp = mesh.point(mesh.from_vertex_handle(hfe));
                SupportTip supportTipTemp(pTemp,OpenMesh::Vec3d(0,0,0),INIT_SUPPORT_TIP_ARR,-1,-1);
                tempSet.insert(supportTipTemp); //暂时存入当前最低线的点，用于加强点的互斥
            }
            if(line.size()>0)
            {
                OpenMesh::Vec3d pTemp = mesh.point(mesh.to_vertex_handle(line[line.size()-1]));
                SupportTip supportTipTemp(pTemp,OpenMesh::Vec3d(0,0,0),INIT_SUPPORT_TIP_ARR,-1,-1);
                tempSet.insert(supportTipTemp);
            }

        }
        SupportTipComparator::updateDistance(lowestAnchorDistance);
    }
    if(reinforceLowestLine)
    {
        for(int i =0; i<lineRangeFaceVEle.size();i++)
        {
            auto& aroundFaceSetP = lineRangeFaceVEle[i];
            OpenMesh::VertexHandle vFrom = mesh.from_vertex_handle(aroundFaceSetP.first);
            OpenMesh::VertexHandle vTo = mesh.to_vertex_handle(aroundFaceSetP.first);

            OpenMesh::Vec3d fromP = mesh.point(vFrom);
            OpenMesh::Vec3d toP = mesh.point(vTo);
            OpenMesh::Vec3d hfDir = toP - fromP;
            hfDir.normalize();
            OpenMesh::Vec3d pCross;
            OpenMesh::Vec3d fnTemp;
            for(auto& faceTemp:aroundFaceSetP.second)
            {
                if(mesh.texture_index(faceTemp) == UP_FACE_INDEX)
                    continue;
                fnTemp = mesh.calc_face_normal(faceTemp);
                if(std::abs(Math3DHelper::dotProduct(fnTemp,hfDir)) > std::cos(Math3DHelper::angleToRadian(70)))//这类面片不在该边的两侧，两侧面片的法向垂直hfDir，而是顶点附近的面片，角度上不需要加强支撑的区域
                    continue;
                if(Math3DHelper::dotProduct(fnTemp,verticalDir) < std::cos(Math3DHelper::angleToRadian(60)) ) //大于75 度的面片不添加加强点
                {
                    continue;
                }
                std::vector<int> rangeLineGroupIndexV;
                for(int k=0;k<lineNoFilterRangeFaceVVIn.size();k++) //找到面片同属于相邻其他组最低线的情况
                {
                    if(k!=index) // lineNoFilterRangeFaceVEle  lineRangeFaceVEle 的序号在添加数据时内部的序号就是一致的
                    {
                        auto& lineNoFilterRangeFaceVEle = lineNoFilterRangeFaceVVIn[k].second;
                        for(auto& aroundFaceSetPEle:  lineNoFilterRangeFaceVEle)
                        {
                            for(auto& lineRangeFaceTemp:aroundFaceSetPEle.second)
                            {
                                if(lineRangeFaceTemp == faceTemp) //找到了交接面片，说明加强点与相邻最低线组 存在相邻关系，记录相邻的最低线组的索引
                                {
                                    rangeLineGroupIndexV.push_back(k);
                                }
                            }
                        }

                    }
                }
                if(rangeLineGroupIndexV.size()) //存在和周围的最低线组  相邻的情况,这种最低线加强点也取消
                {
                    //continue;
                }
                faceSamplingPointV.clear();
                samplingOneFaceTips(mesh,faceTemp, 0.1f,faceSamplingPointV);
                for(auto& supportPTemp:faceSamplingPointV)
                {
                    Math3DHelper::getVerticalPoint(fromP,toP, supportPTemp.point, pCross);
                    if(Math3DHelper::distance(supportPTemp.point,pCross) < reinforceBallR)
                    {
                        if(Math3DHelper::dotProduct(pCross-fromP,pCross-toP) <0) //落在圆柱内
                        {
                            const auto& res = tempSet.insert(supportPTemp);
                            if(res.second)
                            {
                                bool isNearToOtherLineGroup = false;
                                if(rangeLineGroupIndexV.size()) //判断 supportPTemp 点距离周边相邻的最低线组 是否靠太近，靠太近则不纳入lowestLinesAroundTip ，同时需要从 tempSet 中去除
                                {
                                    for(auto& rangeLineGroupIndex:rangeLineGroupIndexV)
                                    {
                                        auto&  lineNoFilterRangeFaceV = lineNoFilterRangeFaceVVIn[rangeLineGroupIndex].second;
                                        for(auto& lineNoFilterRangeFaceEle: lineNoFilterRangeFaceV)
                                        {
                                            auto& hfTemp = lineNoFilterRangeFaceEle.first;
                                            OpenMesh::Vec3d fromPTemp = mesh.point( mesh.from_vertex_handle(hfTemp) );
                                            OpenMesh::Vec3d toPTemp = mesh.point( mesh.to_vertex_handle(hfTemp) );
                                            OpenMesh::Vec3d pCrossTemp;
                                            Math3DHelper::getVerticalPoint(fromPTemp,toPTemp, supportPTemp.point, pCrossTemp);
                                            if(Math3DHelper::distance(supportPTemp.point,pCrossTemp) < reinforceBallR)
                                            {
                                                isNearToOtherLineGroup = true;
                                                break;
                                            }
                                        }
                                        if(isNearToOtherLineGroup)
                                        {
                                            break;
                                        }
                                    }
                                }
                                if(isNearToOtherLineGroup) //加强采样点靠近了周边的最低线组 ，所以不能作为加强点
                                {
                                    tempSet.erase(res.first);
                                }
                                else
                                {
                                    lowestLinesAroundTip.push_back(supportPTemp);
                                }


                            }
                        }
                    }
                }

            }
        }

    }
   unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
    //std::shuffle(lowestLinesAroundTip.begin(), lowestLinesAroundTip.end(), std::default_random_engine (seed)); //因为需要在最低线的两侧均匀插入支撑点，所以需要打乱，这样后续存入set时才可以随机存入。

    return true;
}
bool TreeSupportSearchTip::samplingLowestFaceTips(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,LowestFaceAreaDescribe& supportLowestFaceDes,std::vector<SupportTip>& lowestOneFaceAreaTip)
{
    if(!supportLowestFaceDes.isImpendency &&supportLowestFaceDes.isOffsetDisapear)
        return true; //非悬空且缩进消失的局部最低面不做采样
    //if(supportLowestFaceDes.isOffsetDisapear)
       // return true;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestFaceAnchorDistance = curConfig.configNew.lowestFaceAnchorDistance;
    //float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;
    float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;
    float areaInsideDensity = TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity;


    std::vector<SupportTip> faceSamplingPointV;
    samplingFaceTips(mesh, supportLowestFaceV,faceSamplingPointV);
    SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;




    // 偏置，边缘加强采样功能暂时关闭。
     /*
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportLowestFaceV,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
        std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
        for(auto& line:boundaryLineResVec)
        {
            std::vector<QVector3D> contourTemp;
            MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
            contourVec.push_back(std::move(contourTemp));
        }
        std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
        //在 xy 平面上进行偏置
        //supportAreaBoundaryOffsetDis + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity 这是面片采样的偏置
        TreeSupportLib_ClipperLib::Paths offsetPaths;
        MeshCommonArg::offset_contours(contourVec, -(supportAreaBoundaryOffsetDis),offsetPaths);
        */
        std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        std::vector<TreeSupportLib_ClipperLib::Paths> expandFilterclassifyContoursPolygonVec;
        MeshCommonArg::classifyContours(supportLowestFaceDes.offsetPaths,expandFilterclassifyContoursPolygonVec);
        for(auto& paths:expandFilterclassifyContoursPolygonVec)
        {
            TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
            MeshCommonArg::offset_openContours5(paths, (-1.f)*supportAreaBoundaryOffsetDis,input_pathsBOffset);
            if(input_pathsBOffset.size()==0)
            {
                //区域缩进消失，取消缩进,使用原先的区域
                classifyContoursPolygonVec.push_back(paths);
            }
            else
            {
                std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
                MeshCommonArg::classifyContours(input_pathsBOffset,classifyContoursPolygonVecTemp);
                if(classifyContoursPolygonVecTemp.size() > 1)
                {
                    //缩进成两个区域，舍弃缩进,使用原先的区域
                    classifyContoursPolygonVec.push_back(paths);
                }
                else
                {
                    //计算缩进后的外层区域的投影面积，投影面积太小的取消缩进
                    TreeSupportLib_ClipperLib::Path path = classifyContoursPolygonVecTemp[0][0];
                    constexpr float kScale = 1.0e6f;
                    TreeSupportLib_ClipperLib::Path input_path;
                    std::vector<QVector3D> poly;
                    std::for_each(path.cbegin(), path.cend(), [&](const TreeSupportLib_ClipperLib::IntPoint &vertex) {
                        poly.push_back(QVector3D(vertex.X/kScale,vertex.Y/kScale,0));
                    });
                    float areaTemp = MeshCommonArg::calPolygenArea(poly);
                    if(areaTemp < areaInsideDensity*areaInsideDensity) //采样密度的平方区域
                    {
                        classifyContoursPolygonVec.push_back(paths);
                    }
                    else
                    {
                        std::copy(classifyContoursPolygonVecTemp.begin(),classifyContoursPolygonVecTemp.end(),std::back_inserter(classifyContoursPolygonVec));
                    }

                }
            }
        }




        int cntTemp = 0;
        constexpr float kScale = 1.0e6f;
        cntTemp++;

        /*
        if(false)
        {
            // for(auto& contoursPolygen:classifyContoursPolygonVec)
            {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            for(auto& line:contourVec)
            {
                for(int index=0;index<line.size();index++)
                {
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVec_";
            pathTemp +=QString::number(0) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVecXY_";
            pathTemp1 +=QString::number(0) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
            }
            {
            std::vector<QVector3D> pointVec;
            for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\offsetLineGroup_";
            pathTemp +=QString::number(0) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            }
        }
        */

        if(!supportLowestFaceDes.isImpendency && !supportLowestFaceDes.isOffsetDisapear)//不悬空 且 缩进没消失的区域
        {
            std::vector<SupportTip> faceSamplingPointOffetFilterV;
            faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
            //在 xy 平面上判断是否包含在轮廓线中
            //  SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
            //std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

            for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
                const auto& res = tempSet.insert(p);
                if(res.second)
                {
                    TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                    bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                    if(isInArea)
                    {
                        //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点

                        lowestOneFaceAreaTip.push_back(p);
                        lowestOneFaceAreaTip[lowestOneFaceAreaTip.size()-1].attrChild = LOWEST_FACE_POINT_NoImpendency;

                    }
                    else
                    {
                        tempSet.erase(res.first);
                    }
                }


            });
        }
        else if(supportLowestFaceDes.isImpendency )
        {
            /*
            //悬空 需要加支撑，悬空区域不考虑缩进，因为可能缩进导致细小的悬空最低面消失
            for(auto& supportPTemp:faceSamplingPointV)
            {
                const auto& res = tempSet.insert(supportPTemp);
                if(res.second)
                {
                    lowestOneFaceAreaTip.push_back(supportPTemp);
                    lowestOneFaceAreaTip[lowestOneFaceAreaTip.size()-1].attrChild = LOWEST_FACE_POINT_Impendency;
                }
            }
            */

            //处理流程修改为继续照常做缩进过滤，因为上述流程中缩进后区域太小的会取消缩进，不用担心这个问题。
            //此处流程修改后可以和上方if(!supportLowestFaceDes.isImpendency && !supportLowestFaceDes.isOffsetDisapear) 流程合并简化逻辑
            std::vector<SupportTip> faceSamplingPointOffetFilterV;
            faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
            //在 xy 平面上判断是否包含在轮廓线中
            //  SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
            //std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

            for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
                const auto& res = tempSet.insert(p);
                if(res.second)
                {
                    TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                    bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                    if(isInArea)
                    {
                        //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点

                        lowestOneFaceAreaTip.push_back(p);
                        lowestOneFaceAreaTip[lowestOneFaceAreaTip.size()-1].attrChild = LOWEST_FACE_POINT_Impendency;

                    }
                    else
                    {
                        tempSet.erase(res.first);
                    }
                }


            });

        }
/*
    for(auto& supportPTemp:faceSamplingPointV)
    {
        const auto& res = tempSet.insert(supportPTemp);
        if(res.second)
        {
            lowestOneFaceAreaTip.push_back(supportPTemp);
        }
    }
*/
    return true;
}

bool TreeSupportSearchTip::samplingDunpaiFaceTipsNew(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportDunPaiFaceV,std::vector<SupportTip>& dunpaiOneFaceAreaTip)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestFaceAnchorDistance = curConfig.configNew.lowestFaceAnchorDistance;
    //float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;
    float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;
    float areaInsideDensity = TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity;


    std::vector<SupportTip> faceSamplingPointV;
    samplingFaceTips(mesh, supportDunPaiFaceV,faceSamplingPointV);
    SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;

    constexpr float kScale = 1.0e6f;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    float kdSearchR = lowestFaceAnchorDistance;
    for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> filterSupportTipIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = kdSearchR*kdSearchR; //这个值不该写死
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        filterSupportTipIndexV.push_back(t);
        for(auto& j:indexDistances)
        {
            selectFlagV[j.first] = true;
        }
    }

    for(auto& supportTipIndex:filterSupportTipIndexV)
    {
        SupportTip& p =  faceSamplingPointV[supportTipIndex];
        dunpaiOneFaceAreaTip.push_back(p);
    }
    return true;
}

bool TreeSupportSearchTip::samplingLowestFaceTipsNew(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& belowMinAreaLowestFaceSetIn,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,LowestFaceAreaDescribe& supportLowestFaceDes,std::vector<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<SupportTip>& lowestOneFaceAreaTip)
{
    if(supportLowestFaceDes.isBelowMinArea) //被最低面面积阈值过滤的区域，不用加支撑点，只是用来判断该区域的最低点是否需要被保留，悬空性质的则最低点需要被保留
        return true;
    if(!supportLowestFaceDes.isImpendency &&supportLowestFaceDes.isOffsetDisapear)
        return true; //非悬空且缩进消失的局部最低面不做采样
    //if(supportLowestFaceDes.isOffsetDisapear)
       // return true;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestFaceAnchorDistance = curConfig.configNew.lowestFaceAnchorDistance;
    //float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;
    float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;
    float areaInsideDensity = TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity;


    std::vector<SupportTip> faceSamplingPointV;
    samplingFaceTips(mesh, supportLowestFaceV,faceSamplingPointV);
    SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;




    // 偏置，边缘加强采样功能暂时关闭。
     /*
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportLowestFaceV,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
        std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
        for(auto& line:boundaryLineResVec)
        {
            std::vector<QVector3D> contourTemp;
            MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
            contourVec.push_back(std::move(contourTemp));
        }
        std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
        //在 xy 平面上进行偏置
        //supportAreaBoundaryOffsetDis + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity 这是面片采样的偏置
        TreeSupportLib_ClipperLib::Paths offsetPaths;
        MeshCommonArg::offset_contours(contourVec, -(supportAreaBoundaryOffsetDis),offsetPaths);
        */
        std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        std::vector<TreeSupportLib_ClipperLib::Paths> expandFilterclassifyContoursPolygonVec;
        //supportLowestFaceDes.offsetPaths 这是模型区域的时针方向，是从下向上看的方向，而 classifyContours要求的是从上向下看的方向，所以做你序处理

        /*
        TreeSupportLib_ClipperLib::Paths offsetPathsOpposite = supportLowestFaceDes.offsetPaths;
        TreeSupportLib_ClipperLib::ReversePaths(offsetPathsOpposite);
        MeshCommonArg::classifyContours(offsetPathsOpposite,expandFilterclassifyContoursPolygonVec);
        */
        MeshCommonArg::classifyContours(supportLowestFaceDes.offsetPaths,expandFilterclassifyContoursPolygonVec);

        for(auto& paths:expandFilterclassifyContoursPolygonVec)
        {
            TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
            //这个函数内部会对 paths 中的线方向进行修正，有的时针方向不对的会被纠正，保持规则区域外边缘逆时针，内边缘顺时针
            MeshCommonArg::offset_openContours5(paths, (-1.f)*supportAreaBoundaryOffsetDis,input_pathsBOffset);
            if(input_pathsBOffset.size()==0)
            {
                //区域缩进消失，取消缩进,使用原先的区域
                classifyContoursPolygonVec.push_back(paths);
            }
            else
            {
                std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
                MeshCommonArg::classifyContours(input_pathsBOffset,classifyContoursPolygonVecTemp);
                if(classifyContoursPolygonVecTemp.size() > 1)
                {
                    //缩进成两个区域，舍弃缩进,使用原先的区域
                    classifyContoursPolygonVec.push_back(paths);
                }
                else
                {
                    //计算缩进后的外层区域的投影面积，投影面积太小的取消缩进
                    TreeSupportLib_ClipperLib::Path path = classifyContoursPolygonVecTemp[0][0];
                    constexpr float kScale = 1.0e6f;
                    TreeSupportLib_ClipperLib::Path input_path;
                    std::vector<QVector3D> poly;
                    std::for_each(path.cbegin(), path.cend(), [&](const TreeSupportLib_ClipperLib::IntPoint &vertex) {
                        poly.push_back(QVector3D(vertex.X/kScale,vertex.Y/kScale,0));
                    });
                    float areaTemp = MeshCommonArg::calPolygenArea(poly);
                    //if(areaTemp < areaInsideDensity*areaInsideDensity) //采样密度的平方区域
                    if(areaTemp < (lowestFaceAnchorDistance/2)*(lowestFaceAnchorDistance/2)*3.14) //lowestFaceAnchorDistance*lowestFaceAnchorDistance
                    {
                        classifyContoursPolygonVec.push_back(paths);
                    }
                    else
                    {
                        std::copy(classifyContoursPolygonVecTemp.begin(),classifyContoursPolygonVecTemp.end(),std::back_inserter(classifyContoursPolygonVec));
                    }

                }
            }
        }




        int cntTemp = 0;
        constexpr float kScale = 1.0e6f;
        cntTemp++;

#ifdef NEED_SUPPORTFACE_CONTOUR_MODELOUT_LOWESTFACE
        if(false)
        {
            /*
            // for(auto& contoursPolygen:classifyContoursPolygonVec)
            {
            std::vector<QVector3D> pointVec;
            std::vector<QVector3D> pointxyVec;
            for(auto& line:contourVec)
            {
                for(int index=0;index<line.size();index++)
                {
                    QVector3D& p = line[index];
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    OpenMesh::Vec3d pFrom = {p[0],p[1],p[2]};
                    QVector3D& pNext = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo = {(float)pNext[0],(float)pNext[1],pNext[2]};
                    std::vector<QVector3D> linePointVec;
                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                    pointVec.emplace_back(p[0],p[1],p[2]);
                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );

                    OpenMesh::Vec3d pFrom2 = {p[0],p[1],0};
                    QVector3D& pNext2 = line[(index+1)%line.size()];
                    OpenMesh::Vec3d pTo2= {(float)pNext2[0],(float)pNext2[1],0};
                    std::vector<QVector3D> linePointVec2;
                    Math3DHelper::getLinePoint(pFrom2,pTo2,linePointVec2);
                    pointxyVec.emplace_back(p[0],p[1],0);
                    std::copy(linePointVec2.begin(),linePointVec2.end(), std::back_inserter(pointxyVec) );
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVec_";
            pathTemp +=QString::number(0) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());


            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVecXY_";
            pathTemp1 +=QString::number(0) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
            }
             */

            {
            std::vector<QVector3D> pointVec;
            for(auto& paths:classifyContoursPolygonVec)
            {
                for(auto& path:paths)
                {
                    for(int index=0;index<path.size();index++)
                    {
                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
                        std::vector<QVector3D> linePointVec;
                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
                    }
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\offsetLineGroup_";
            pathTemp +=QString::number(0) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            }
        }
#endif

        if(!supportLowestFaceDes.isImpendency && !supportLowestFaceDes.isOffsetDisapear)//不悬空 且 缩进没消失的区域
        {
            std::vector<SupportTip> faceSamplingPointOffetFilterV;
            faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
            //在 xy 平面上判断是否包含在轮廓线中
            //  SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
            //std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
            /*
            for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
                const auto& res = tempSet.insert(p);
                if(res.second)
                {
                    TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                    bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                    if(isInArea)
                    {
                        //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点

                        lowestOneFaceAreaTip.push_back(p);
                        lowestOneFaceAreaTip[lowestOneFaceAreaTip.size()-1].attrChild = LOWEST_FACE_POINT_NoImpendency;

                    }
                    else
                    {
                        tempSet.erase(res.first);
                    }
                }
            });
            */

            //构造边界上的支撑点
            std::vector<int> faceIdArea;
            for(auto& face:supportLowestFaceV)
            {
                faceIdArea.push_back(face.idx());
            }
            std::sort(faceIdArea.begin(),faceIdArea.end());
            std::vector<SupportTip> boundarySupportTipVec;
            getBoundaryTip(mesh,faceIdArea,classifyContoursPolygonVec,boundarySupportTipVec,0,cntTemp,1);
            filterAreaTipsForLowestFace(mesh,faceIdArea,lowestFaceAreaFilterLowestVertVecIn,boundarySupportTipVec,faceSamplingPointV,lowestFaceAnchorDistance,classifyContoursPolygonVec,lowestOneFaceAreaTip);

        }
        else if(supportLowestFaceDes.isImpendency )
        {
            /*
            //悬空 需要加支撑，悬空区域不考虑缩进，因为可能缩进导致细小的悬空最低面消失
            for(auto& supportPTemp:faceSamplingPointV)
            {
                const auto& res = tempSet.insert(supportPTemp);
                if(res.second)
                {
                    lowestOneFaceAreaTip.push_back(supportPTemp);
                    lowestOneFaceAreaTip[lowestOneFaceAreaTip.size()-1].attrChild = LOWEST_FACE_POINT_Impendency;
                }
            }
            */

            //处理流程修改为继续照常做缩进过滤，因为上述流程中缩进后区域太小的会取消缩进，不用担心这个问题。
            //此处流程修改后可以和上方if(!supportLowestFaceDes.isImpendency && !supportLowestFaceDes.isOffsetDisapear) 流程合并简化逻辑
            std::vector<SupportTip> faceSamplingPointOffetFilterV;
            faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
            //在 xy 平面上判断是否包含在轮廓线中
            //  SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
            //std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
            /*
            for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
                const auto& res = tempSet.insert(p);
                if(res.second)
                {
                    TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                    bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                    if(isInArea)
                    {
                        //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点

                        lowestOneFaceAreaTip.push_back(p);
                        lowestOneFaceAreaTip[lowestOneFaceAreaTip.size()-1].attrChild = LOWEST_FACE_POINT_Impendency;

                    }
                    else
                    {
                        tempSet.erase(res.first);
                    }
                }

            });
            */


            //构造边界上的支撑点
            std::vector<int> faceIdArea;
            for(auto& face:supportLowestFaceV)
            {
                faceIdArea.push_back(face.idx());
            }
            std::sort(faceIdArea.begin(),faceIdArea.end());
            std::vector<SupportTip> boundarySupportTipVec;
            getBoundaryTip(mesh,faceIdArea,classifyContoursPolygonVec,boundarySupportTipVec,0,cntTemp,1);
            filterAreaTipsForLowestFace(mesh,faceIdArea,lowestFaceAreaFilterLowestVertVecIn,boundarySupportTipVec,faceSamplingPointV,lowestFaceAnchorDistance,classifyContoursPolygonVec,lowestOneFaceAreaTip);
        }
/*
    for(auto& supportPTemp:faceSamplingPointV)
    {
        const auto& res = tempSet.insert(supportPTemp);
        if(res.second)
        {
            lowestOneFaceAreaTip.push_back(supportPTemp);
        }
    }
*/
    return true;
}

bool TreeSupportSearchTip::filterAreaTipsForLowestFace(MyMesh& mesh,std::vector<int>& faceIdArea,std::vector<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<SupportTip>& boundarySupportTipVec,std::vector<SupportTip>& faceSamplingPointV,float kdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{

    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea)
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }





    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    //被过滤掉的局部最低点优先成为采样点
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //再保证边缘一定有支撑点
    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> filterSupportTipIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = kdSearchR*kdSearchR; //这个值不该写死
        kdtree.radiusSearch(centerP,rSq,indexDistances);


        filterSupportTipIndexV.push_back(t);
        for(auto& j:indexDistances)
        {
            selectFlagV[j.first] = true;
        }
    }

   for(auto& supportTipIndex:filterSupportTipIndexV)
    {
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : faceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
       SupportTip p;
       if(supportTipIndex<lowestFaceAreaFilterLowestVertSupportTipVec.size())
       {
           p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex];
       }
       else if(supportTipIndex<(lowestFaceAreaFilterLowestVertSupportTipVec.size() + boundarySupportTipVec.size()) )
       {
           p = boundarySupportTipVec[supportTipIndex - lowestFaceAreaFilterLowestVertSupportTipVec.size() ];
       }
       else if( supportTipIndex<(lowestFaceAreaFilterLowestVertSupportTipVec.size() + boundarySupportTipVec.size()+ faceSamplingPointV.size())  )
       {
           p = faceSamplingPointV[ supportTipIndex - lowestFaceAreaFilterLowestVertSupportTipVec.size() - boundarySupportTipVec.size() ];
       }

        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea)
        {
            //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
            areaFliterTipOut.push_back(p);
        }
    }

    return true;
}


bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFace(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<SupportTip>& boundarySupportTipVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    if(faceAreaIndex==3)
        faceAreaIndex = faceAreaIndex;
    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。
    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> filterSupportTipIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        if(t < lowestFaceAreaFilterLowestVertSupportTipVec.size() || ( t>=(lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size())&&t<(lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()))  )
        //if( t < (lowestFaceAreaFilterLowestVertSupportTipVec.size() + lowestFaceSamplingPointV.size()) )
        {
            rSq = lowestAreaKdSearchR*lowestAreaKdSearchR; //最低面子区域中的插点密度
        }
        if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0 &&
                (t >= lowestFaceAreaFilterLowestVertSupportTipVec.size() && t<(lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size())))
        {//最低面的边缘采样点密度
            rSq = lowestAreaKdSearchR*lowestAreaKdSearchR;
        }
        else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()>0)
        { //混合的则采用最小的锚点密度半径，兼容最地面和悬垂区域
            float r = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
            rSq = r*r;
        }

        kdtree.radiusSearch(centerP,rSq,indexDistances);
        filterSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
        for(auto& j:indexDistances)
        {
            selectFlagV[j.first] = true;
        }
    }

   for(auto& supportTipIndex:filterSupportTipIndexV)
    {
       SupportTip p;
        if(supportTipIndex < lowestFaceAreaFilterLowestVertSupportTipVec.size())
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex];
        }
        else if(supportTipIndex < (lowestFaceAreaFilterLowestVertSupportTipVec.size()+ boundarySupportTipVec.size()))
        {
            p = boundarySupportTipVec[supportTipIndex-lowestFaceAreaFilterLowestVertSupportTipVec.size()];
        }
        else if(supportTipIndex < (lowestFaceAreaFilterLowestVertSupportTipVec.size()+  boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-lowestFaceAreaFilterLowestVertSupportTipVec.size()-boundarySupportTipVec.size()];
        }
        else if(supportTipIndex < (lowestFaceAreaFilterLowestVertSupportTipVec.size()+ boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()+supportFaceSamplingPointV.size()))
        {
            p = supportFaceSamplingPointV[supportTipIndex-lowestFaceAreaFilterLowestVertSupportTipVec.size()-boundarySupportTipVec.size()-lowestFaceSamplingPointV.size()];
        }
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if( isInArea)
        {
            //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
            areaFliterTipOut.push_back(p);
        }
    }

    return true;
}

//只有一个区域，但该区域可以能有一条外层边缘和多个内层边缘
// 边缘有过有内缩，那么用缩进前的外边缘进行过滤边缘点，剩余的点再接着下述处理：
//悬垂区域的点和边缘点按照高低大小排序为S，最低面上的点优先筛选保留，之后再对S进行筛选
//classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew2(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec;
    std::vector<SupportTip> boundarySupportTipVec;
    std::map<int,float> shrinkPIndex2OffsetMap;
    for(auto& ele:classifyContoursSupportTipPreAfterVec)
    {
        bool isShrink = std::get<0>(ele);
        if(isShrink)
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<1>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));

        }
        else
        {
            //这种虽然没有发生偏置，但自支撑扩张过滤前的整体区域中的采样点存在一部分落在 边缘线外部，所以最终需要做采样到的支撑点是否落在边缘线内部的判断，否则会多出很多支撑
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));
        }
    }
    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    int size1 = shrinkPreBoundarySupportTipVec.size();
    int size2 = shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();

    int size4 = shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size();
    int size5 = shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()+supportFaceSamplingPointV.size();

    if(size1 == 0)
    {
        size1 = size1;
    }
    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });


    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
/*
    for_each(newSupportFaceSamplingPointV.begin(),newSupportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
*/
    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> remainSupportTipIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( 30.3774,   -0.170666,   5   ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;


        if(t==shrinkPreBoundarySupportTipVec.size())
        {
            //找回被外层边缘过滤后但需要找回的点
            /*
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
                else if(indexTemp >= (size3)
                        && indexTemp < (size4) )
                {
                    int indexInSupportFacePointVec = shrinkPreBoundaryFilterPointIndexV[i] - (size3);
                    int oldIndex = supportFacePointNew2OldIndexMap[indexInSupportFacePointVec];
                    if(oldIndex < boundarySupportTipVec.size())
                    {
                        selectFlagV[indexTemp] = false; //过滤到了 内边缘线上的点
                    }
                }
            }
            */
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
                else if(indexTemp >= (size2)
                        && indexTemp < (size3) )
                {
                    selectFlagV[indexTemp] = false; //过滤到了 内边缘线上的点
                }
            }
        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<shrinkPreBoundarySupportTipVec.size())
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            borderOffset = shrinkPIndex2OffsetMap[t]; //存在自适应缩小的偏置
            float r = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq = r*r; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSq = (scale2* boundarAanchDis)*(scale2* boundarAanchDis);
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        //if( t < (lowestFaceAreaFilterLowestVertSupportTipVec.size() + lowestFaceSamplingPointV.size()) )
        {
            rSq = lowestAreaKdSearchR*lowestAreaKdSearchR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSq = supportAreaKdSearchR*supportAreaKdSearchR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if(t<shrinkPreBoundarySupportTipVec.size())//外侧边缘过滤，当前点也需要过滤
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            bool isCrossInnerBoudary = false;
            std::vector<int> beyondDisPV;
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
                if(j.second > boundarAanchDis*boundarAanchDis) //距离当前中心点太远，一旦发现中心点处于狭长区域，那么这个太远的点 j.first 需要重新找回
                {
                    beyondDisPV.push_back(j.first);
                }
                shrinkPreBoundaryFilterPointIndexV.push_back(j.first);
                if(j.first!=t && !isCrossInnerBoudary)
                {
                    if(j.first >=size2 && j.first <size3)
                    {
                        isCrossInnerBoudary = true;
                    }
                }
            }
            if(!isCrossInnerBoudary) // 外边缘球体与内边缘无相交时，说明外边缘缩进分成了多个子区域，且遗失的子区域存在狭长部分，这个部分需要补充加支撑，否则这个区域打印可能失败
            {
                longNarrowSupportTipIndexV.push_back(t);
                for(auto& indexTemp:beyondDisPV)
                {
                    selectFlagV[indexTemp] = false;
                }
            }
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {

            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }*/
                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //此处有大小顺序，可以减少循环次数优化效率？？
                    if(j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    {
                        selectFlagV[j.first] = true;
                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //边缘线上的点保持锚点间距过滤
                }
            }
        }
        else
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances)
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }
                */

                selectFlagV[j.first] = true;
            }
        }

    }
    for(auto& supportTipIndex:longNarrowSupportTipIndexV)
    {
        SupportTip p;
         if(supportTipIndex < size1) //外边缘，且缩进导致丢失的狭长区域添加支撑
         {
             p = shrinkPreBoundarySupportTipVec[supportTipIndex];
            // areaFliterTipOut.push_back(p);
         }

    }
   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
        if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if(  supportTipIndex < size1)
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内

        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }

        //areaFliterTipOut.push_back(p);
    }

    return true;
}

bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew3(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec;
    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec;
    std::map<int,float> shrinkPIndex2OffsetMap;
    for(auto& ele:classifyContoursSupportTipPreAfterVec)
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink)
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<1>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));
            //if(isFindNoDivideOffset) //分割成过个区域的情况会探测得到一个不会分割成过个区域的偏置线
            {
                std::copy(oneNoDivideBoundarySupportTipVec.begin(),oneNoDivideBoundarySupportTipVec.end(),std::back_inserter(noDivideOffsetBoundarySupportTipVec));
            }
        }
        else//整个区域没有发生偏置，比如区域面积太小
        {
            //这种虽然没有发生偏置，但自支撑扩张过滤前的整体区域中的采样点存在一部分落在 边缘线外部，所以最终需要做采样到的支撑点是否落在边缘线内部的判断，否则会多出很多支撑
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));
        }
    }
    /* //暂时不排序
    std::sort(noDivideOffsetBoundarySupportTipVec.begin(),noDivideOffsetBoundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    */
    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();

    int size4 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size();
    int size5 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()+supportFaceSamplingPointV.size();

    if(size1 == 0)
    {
        size1 = size1;
    }
    for_each(noDivideOffsetBoundarySupportTipVec.begin(),noDivideOffsetBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });


    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
/*
    for_each(newSupportFaceSamplingPointV.begin(),newSupportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
*/
    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> remainSupportTipIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> noDivideOffsetBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV;

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( 30.3774,   -0.170666,   5   ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;


        if(t==size1)
        {
            //找回被外层边缘过滤后但需要找回的点
            /*
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
                else if(indexTemp >= (size3)
                        && indexTemp < (size4) )
                {
                    int indexInSupportFacePointVec = shrinkPreBoundaryFilterPointIndexV[i] - (size3);
                    int oldIndex = supportFacePointNew2OldIndexMap[indexInSupportFacePointVec];
                    if(oldIndex < boundarySupportTipVec.size())
                    {
                        selectFlagV[indexTemp] = false; //过滤到了 内边缘线上的点
                    }
                }
            }
            */
            for(int i=0;i<noDivideOffsetBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = noDivideOffsetBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
                else if(indexTemp >= (size2)
                        && indexTemp < (size3) )
                {
                    selectFlagV[indexTemp] = false; //过滤到了 内边缘线上的点
                }
            }
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
                else if(indexTemp >= (size2)
                        && indexTemp < (size3) )
                {
                    selectFlagV[indexTemp] = false; //过滤到了 内边缘线上的点
                }
            }

        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            borderOffset = curConfig.configOld.supportParaBar.borderOffset; //这里存在问题？？需要考量下如何找到合适的 borderoff值
            borderOffset = 0;
            float r = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq = r*r;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            float r = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq = r*r; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSq = (scale2* boundarAanchDis)*(scale2* boundarAanchDis);
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        //if( t < (lowestFaceAreaFilterLowestVertSupportTipVec.size() + lowestFaceSamplingPointV.size()) )
        {
            rSq = lowestAreaKdSearchR*lowestAreaKdSearchR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSq = supportAreaKdSearchR*supportAreaKdSearchR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0) // 用  noDivideOffsetBoundarySupportTipVec 计算偏置消失区域的 支撑点
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            bool isCrossInnerBoudary = false;
            std::vector<int> beyondDisPV;
            for(auto& j:indexDistances)
            {
                if(j.first <size0) //只对 kd球体内 noDivideOffsetBoundarySupportTipVec 上的点进行剔除设置
                    selectFlagV[j.first] = true;
                if(j.second > boundarAanchDis*boundarAanchDis) //距离当前中心点太远，一旦发现中心点处于狭长区域，那么这个太远的点 j.first 需要重新找回
                {
                   // beyondDisPV.push_back(j.first);
                }
                if(j.first!=t && !isCrossInnerBoudary)
                {
                    if(j.first >=size2 && j.first <size3)
                    {
                        isCrossInnerBoudary = true;
                    }
                }
            }
            if(!isCrossInnerBoudary) // 外边缘球体与内边缘无相交时，说明外边缘缩进分成了多个子区域，且遗失的子区域存在狭长部分，这个部分需要补充加支撑，否则这个区域打印可能失败
            {
                noDivedLongNarrowSupportTipIndexV.push_back(t); //会存在一些不能自适应寻找到合适的偏置线的情况，这时不得不支撑加到shrink边缘线上，所以这段逻辑还是需要保留。但可能和 寻找到的自适应偏置线的狭长区域冲突，使得出现重复的点，需要解决这个问题，解决方式就是这类没有自适应偏置线的情况使用 上述 < size0 的逻辑
                for(auto& indexTemp:beyondDisPV)
                {
                    selectFlagV[indexTemp] = false;
                }
            }
        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            bool isCrossInnerBoudary = false;
            std::vector<int> beyondDisPV;
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
                if(j.second > boundarAanchDis*boundarAanchDis) //距离当前中心点太远，一旦发现中心点处于狭长区域，那么这个太远的点 j.first 需要重新找回
                {
                    beyondDisPV.push_back(j.first);
                }
                shrinkPreBoundaryFilterPointIndexV.push_back(j.first);
                if(j.first!=t && !isCrossInnerBoudary)
                {
                    if(j.first >=size2 && j.first <size3)
                    {
                        isCrossInnerBoudary = true;
                    }
                }
            }
            if(!isCrossInnerBoudary)
            {
                for(auto& indexTemp:beyondDisPV)
                {
                    selectFlagV[indexTemp] = false;
                }
            }
            /*

            if(!isCrossInnerBoudary) // 外边缘球体与内边缘无相交时，说明外边缘缩进分成了多个子区域，且遗失的子区域存在狭长部分，这个部分需要补充加支撑，否则这个区域打印可能失败
            {
                longNarrowSupportTipIndexV.push_back(t); //会存在一些不能自适应寻找到合适的偏置线的情况，这时不得不支撑加到shrink边缘线上，所以这段逻辑还是需要保留。但可能和 寻找到的自适应偏置线的狭长区域冲突，使得出现重复的点，需要解决这个问题，解决方式就是这类没有自适应偏置线的情况使用 上述 < size0 的逻辑
                for(auto& indexTemp:beyondDisPV)
                {
                    selectFlagV[indexTemp] = false;
                }
            }
            */
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {

            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }*/
                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //此处有大小顺序，可以减少循环次数优化效率？？
                    if(j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    {
                        selectFlagV[j.first] = true;
                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //边缘线上的点保持锚点间距过滤
                }
            }
        }
        else
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances)
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }
                */

                selectFlagV[j.first] = true;
            }
        }

    }
    for(auto& supportTipIndex:longNarrowSupportTipIndexV)
    {
        SupportTip p;
         if(supportTipIndex>=0 && supportTipIndex < size1) //外边缘，且缩进导致丢失的狭长区域添加支撑
         {
             p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
            // areaFliterTipOut.push_back(p); //与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }
    for(auto& supportTipIndex:noDivedLongNarrowSupportTipIndexV)
    {
        SupportTip p;
         if(supportTipIndex < size0) //外边缘，且缩进导致丢失的狭长区域添加支撑
         {
             p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
             areaFliterTipOut.push_back(p);
         }

    }
   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( supportTipIndex>=size0 && supportTipIndex < size1)
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内

        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }

        //areaFliterTipOut.push_back(p);
    }

    return true;
}

bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew4(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec; //用于外层边缘偏置过滤周边点
    std::vector<SupportTip> shrinkPreBoundarySupportTipCopyVec; //用于狭长区域内部完成采样后，有些狭长区域内部没有插值点，所以需要补充采样狭长区域边缘上的点。

    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec; //用于找狭长区域边缘，目前的逻辑中 noDivideOffsetBoundarySupportTipVec 就是shrinkPreBoundarySupportTipVec的一个副本
    std::map<int,float> shrinkPIndex2OffsetMap;
    for(auto& ele:classifyContoursSupportTipPreAfterVec)
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink)
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<1>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            //std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<1>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));
            //if(isFindNoDivideOffset) //分割成过个区域的情况会探测得到一个不会分割成过个区域的偏置线
            {
                std::copy(oneNoDivideBoundarySupportTipVec.begin(),oneNoDivideBoundarySupportTipVec.end(),std::back_inserter(noDivideOffsetBoundarySupportTipVec));
            }
        }
        else//整个区域没有发生偏置，比如区域面积太小
        {
            //这种虽然没有发生偏置，但自支撑扩张过滤前的整体区域中的采样点存在一部分落在 边缘线外部，所以最终需要做采样到的支撑点是否落在边缘线内部的判断，否则会多出很多支撑
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));
        }
    }
    shrinkPreBoundarySupportTipCopyVec = shrinkPreBoundarySupportTipVec;
    /* //暂时不排序
    std::sort(noDivideOffsetBoundarySupportTipVec.begin(),noDivideOffsetBoundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    */
    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();

    int size4 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size();
    int size5 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()+supportFaceSamplingPointV.size();
    int size6 = size5+ shrinkPreBoundarySupportTipCopyVec.size();

    for_each(noDivideOffsetBoundarySupportTipVec.begin(),noDivideOffsetBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });


    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
/*
    for_each(newSupportFaceSamplingPointV.begin(),newSupportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
*/
    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    //用于最终检测偏置消失的过分狭窄区域内部是否找回支撑点，如果没有则通过 shrinkPreBoundarySupportTipCopyVec 找回，这种情况下的支撑会加在边缘
    for_each(shrinkPreBoundarySupportTipCopyVec.begin(),shrinkPreBoundarySupportTipCopyVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> remainSupportTipIndexV;
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> longNarrowSupportTipIndexAddV; //从狭长区域边缘补充增加的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV; //狭长区域边缘上的所有点的集合，通过这个边缘去过滤附近的采样点

    std::vector<int> noDivedLongNarrowAreaIndexV; //这其中可能会包含一些狭长区域附近靠的很近的非狭长区域的点，但没关系，因为这样的点本身也会被属于它自身的边缘线过滤掉，不会纳入采样得到的支撑点，所以不形象noDivedLongNarrowAreaIndexV作为狭长区域集合的使用

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( 30.3774,   -0.170666,   5   ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;

        if(t==size0) //找到了所有的狭长区域的边缘点，在此需要做狭长区域的边缘过滤
        {
            std::sort(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),[&](int& ele1,int& ele2){
                return ele1 < ele2;
            });
            std::sort(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),[&](int& ele1,int& ele2){
                return ele1 < ele2;
            });

            for(auto& indexTemp:noDivedLongNarrowSupportTipIndexV)
            {
                selectFlagV[indexTemp] = false;
            }
            for(auto& indexTemp:noDivedLongNarrowSupportTipIndexV)//noDivedLongNarrowSupportTipIndexV 里面有重复的点
            {
                if(selectFlagV[indexTemp])
                    continue;
                selectFlagV[indexTemp] = true;
                Vector centerPTemp;
                centerPTemp[0] =pointCloud.pts[indexTemp].x;
                centerPTemp[1] = pointCloud.pts[indexTemp].y;
                centerPTemp[2] = pointCloud.pts[indexTemp].z;
                float rSqTemp = 0.2f*0.2f; //0.3f*0.3f; //0.2f*0.2f; //0.2f*0.2f; //0.1f*0.1f;// 0.2f*0.2f;//过滤边缘0.2距离内的狭长区域的点
                std::vector<std::pair<uint32_t, Scalar>> indexDistancesTemp;
                kdtree.radiusSearch(centerPTemp,rSqTemp,indexDistancesTemp);
                selectFlagV[t] = true;
                for(auto& j:indexDistancesTemp) //过滤狭长区域附近的采样点
                {
                    if( (j.first>=size0&&j.first<size1) ||
                            (j.first>=size5&&j.first<size6) ||
                            (j.first < size0))//避开shrink偏置线 和 它的两个副本线条
                    {
                        continue;
                    }
                    else
                    {
                        selectFlagV[j.first] = true; //对附近的 区域内部的点做过滤，这个点一定不会落在偏置后的内部区域，因为noDivedLongNarrowSupportTipIndexV 中的点本身就是锚点间距范围内与周围内偏置线无交集的 点的集合
                    }
                }

            }
            for(auto& indexTemp:noDivedLongNarrowSupportTipIndexV)
            {
                selectFlagV[indexTemp] = true;
            }


        }
        if(t==size1)
        {

            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
                else if(indexTemp >= (size2)
                        && indexTemp < (size3) )
                {
                    selectFlagV[indexTemp] = false; //过滤到了 内边缘线上的点
                }
            }

        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float rSpR = 0.f;
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            borderOffset = shrinkPIndex2OffsetMap[t];
            //borderOffset = 0;///""""
             rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq =rSpR*rSpR;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq = rSpR*rSpR; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSpR = scale2*boundarAanchDis;
            rSq = rSpR*rSpR;
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        {
            rSpR = lowestAreaKdSearchR;
            rSq = rSpR*rSpR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }
        if(t>=size5 && t<size6)
        {
            rSpR = boundarAanchDis;
             rSq = rSpR*rSpR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0) // 用  noDivideOffsetBoundarySupportTipVec 计算偏置消失区域的 支撑点
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            bool isCrossInnerBoudary = false;
            std::vector<int> beyondDisPV;
            for(auto& j:indexDistances)
            {
                if(j.first!=t && !isCrossInnerBoudary)
                {
                    if(j.first >=size2 && j.first <size3)
                    {
                        isCrossInnerBoudary = true;
                    }
                }
            }
            if(!isCrossInnerBoudary) // 外边缘球体与内边缘无相交时，说明外边缘缩进分成了多个子区域，且遗失的子区域存在狭长部分，这个部分需要补充加支撑，否则这个区域打印可能失败
            {
                noDivedLongNarrowSupportTipIndexV.push_back(t);

                for(auto& j:indexDistances)//狭长区域附近的插值点集合，注意t点也可能是shrink 上曲线尖尖的地方内缩，导致内缩距离挺大，超出了偏置距离，这类点虽然不是狭长区域，但可以按照同样的逻辑等效处理
                {
                    noDivedLongNarrowAreaIndexV.push_back(j.first);
                }
            }
        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            if(std::find(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),(t-size0)) != noDivedLongNarrowSupportTipIndexV.end() )
                continue; // 遍历到了狭长边缘点，取消对周围的过滤
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            bool isCrossInnerBoudary = false;
            std::vector<int> beyondDisPV;
            for(auto& j:indexDistances)
            {
                if(std::find(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),(j.first-size0)) != noDivedLongNarrowSupportTipIndexV.end() )
                    continue; // 遍历到了狭长边缘点，取消对周围的过滤
                if(j.first<size0 || (j.first>=size2 && j.first<size3)  || (j.first>=size5 && j.first<size6)) //不去影响这三类偏置线上的点，当前偏置线shrinkPreBoundarySupportTipVec 可以过滤；邻近点
                    continue; //|| (j.first>=size2 && j.first<size3) 不影响内部偏置线 boundarySupportTipVec
                selectFlagV[j.first] = true;
                shrinkPreBoundaryFilterPointIndexV.push_back(j.first);
            }
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {

            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }*/
                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //此处有大小顺序，可以减少循环次数优化效率？？
                    //内偏置线周围点的过滤，注意尖角形态偏置缩进时，内偏置外仍旧会在尖角附近有支撑，这类支撑点按照狭长区域逻辑处理，此处能保证内偏置线外围一定距离不会有支撑
                    if(j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    {
                        if(j.first < size5) //不要去影响用于 补充找回狭长区域 的线条副本 （j.first >= size5 &&j.first < size5<size6） """"
                            selectFlagV[j.first] = true;
                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //内侧边缘线上的点保持锚点间距过滤
                }
            }
        }
        else if(t>=size3 && t<size5)
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances)
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }
                */
                selectFlagV[j.first] = true; //""""""
                /*
                if(j.first >= size5) //保留 shrinkPreBoundarySupportTipCopyVec 边缘线, 如果这样做的话， R_E_R_F-01 模型的 shrinkPreBoundarySupportTipCopyVec中 存在 十万多个点，会影响后期 combineAllAreaTip 的效率
                {
                    //不去触碰 shrinkPreBoundarySupportTipCopyVec，这样可以用于打印所有的
                }
                else
                {
                    selectFlagV[j.first] = true; //当遍历到狭长区域内部的采样点时，会半径范围过滤周边的所有点，包括shrinkPreBoundarySupportTipCopyVec中的点

                }
                */


            }
            float r = rSpR*1.5f; // rSpR*1.5;
            kdtree.radiusSearch(centerP,r*r,indexDistances);
            for(auto& j:indexDistances) //狭长区域边缘线上需要加大距离去过滤
            {
                if(j.first >= size5)
                {
                    selectFlagV[j.first] = true; //""""
                }
            }
        }
        else // 最后对狭长区域找回边缘上不得不补充添加的支撑
        {
            int indexInArray = t-size5;

            if(std::find(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),indexInArray) == noDivedLongNarrowSupportTipIndexV.end() )
            {
                //不属于 狭长区域边缘的点则直接不处理
                selectFlagV[t] = true;
                continue;
            }
            if(selectFlagV[t]) //被周围支撑区域内部的点过滤的  边缘点，这种边缘点也不考虑
                continue;
            //rSq = 0.4f*0.4f; // 控制缩小过滤半径可以更密集地观察到 狭长区域，但一定要有一定的间距，否则狭长边缘太多点 影响 后续的函数combineAllAreaTip效率
            kdtree.radiusSearch(centerP,rSq,indexDistances); //狭长区域边缘点
            longNarrowSupportTipIndexAddV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true; //""""""
            }


        }

    }
     ////""""""
    for(auto& supportTipIndex:longNarrowSupportTipIndexAddV)
    {
        SupportTip p;
         if(supportTipIndex>=size5 && supportTipIndex < size6) //外边缘，且缩进导致丢失的狭长区域边缘补充添加支撑，实在是狭长区域内部无法加上支撑，太窄了
         {
             p = shrinkPreBoundarySupportTipCopyVec[supportTipIndex-size5];
             areaFliterTipOut.push_back(p); //"""""  与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }

   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
       else if(supportTipIndex < (size6))
       {
           p = shrinkPreBoundarySupportTipCopyVec[supportTipIndex-(size5)];
       }
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),supportTipIndex) != noDivedLongNarrowAreaIndexV.end())
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内
        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }
    }

    return true;
}

bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew5(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec; //用于外层边缘偏置过滤周边点
    std::vector<SupportTip> shrinkPreBoundarySupportTipCopyVec; //用于狭长区域内部完成采样后，有些狭长区域内部没有插值点，所以需要补充采样狭长区域边缘上的点。

    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec; //用于找狭长区域边缘，目前的逻辑中 noDivideOffsetBoundarySupportTipVec 就是shrinkPreBoundarySupportTipVec的一个副本
    std::map<int,float> shrinkPIndex2OffsetMap;
    for(auto& ele:classifyContoursSupportTipPreAfterVec)
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink)
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<1>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            //std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<1>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));
            //if(isFindNoDivideOffset) //分割成过个区域的情况会探测得到一个不会分割成过个区域的偏置线
            {
                std::copy(oneNoDivideBoundarySupportTipVec.begin(),oneNoDivideBoundarySupportTipVec.end(),std::back_inserter(noDivideOffsetBoundarySupportTipVec));
            }
        }
        else//整个区域没有发生偏置，比如区域面积太小
        {
            //这种虽然没有发生偏置，但自支撑扩张过滤前的整体区域中的采样点存在一部分落在 边缘线外部，所以最终需要做采样到的支撑点是否落在边缘线内部的判断，否则会多出很多支撑
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));
        }
    }
    shrinkPreBoundarySupportTipCopyVec = shrinkPreBoundarySupportTipVec;
    /* //暂时不排序
    std::sort(noDivideOffsetBoundarySupportTipVec.begin(),noDivideOffsetBoundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    */
    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();

    int size4 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size();
    int size5 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()+supportFaceSamplingPointV.size();
    int size6 = size5+ shrinkPreBoundarySupportTipCopyVec.size();

    for_each(noDivideOffsetBoundarySupportTipVec.begin(),noDivideOffsetBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });


    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
/*
    for_each(newSupportFaceSamplingPointV.begin(),newSupportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
*/
    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    //用于最终检测偏置消失的过分狭窄区域内部是否找回支撑点，如果没有则通过 shrinkPreBoundarySupportTipCopyVec 找回，这种情况下的支撑会加在边缘
    for_each(shrinkPreBoundarySupportTipCopyVec.begin(),shrinkPreBoundarySupportTipCopyVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> remainSupportTipIndexV;
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
     std::vector<int> innerBoundaryAroundPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> longNarrowSupportTipIndexAddV; //从狭长区域边缘补充增加的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV; //狭长区域边缘上的所有点的集合，通过这个边缘去过滤附近的采样点

    std::vector<int> noDivedLongNarrowAreaIndexV; //这其中可能会包含一些狭长区域附近靠的很近的非狭长区域的点，但没关系，因为这样的点本身也会被属于它自身的边缘线过滤掉，不会纳入采样得到的支撑点，所以不形象noDivedLongNarrowAreaIndexV作为狭长区域集合的使用

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    bool isStartLongNarrowLine = false;
    std::vector<int> oneLongNarrowLine;
    std::vector<std::vector<int>> longNarrowLineVec;
    std::map<int,int> longNarrowPIndex2LineIndexMap;
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( 30.3774,   -0.170666,   5   ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;

        if(t==size0) //找到了所有的狭长区域的边缘点，在此需要做狭长区域的边缘过滤
        {



            std::sort(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),[&](int& ele1,int& ele2){
                return ele1 < ele2;
            });
            std::vector<int> noDivedLongNarrowAroundPIndexS;
            std::vector<bool> noDivedLongNarrowSupportTipFlagPreV(noDivedLongNarrowSupportTipIndexV.size());
            for(int t=0;t<noDivedLongNarrowSupportTipIndexV.size();t++)
            {
                noDivedLongNarrowSupportTipFlagPreV[t] = selectFlagV[noDivedLongNarrowSupportTipIndexV[t]];

                selectFlagV[noDivedLongNarrowSupportTipIndexV[t]] = false; //目的是减少 for(auto& indexTemp: noDivedLongNarrowSupportTipIndexV) 循环次数
            }
            borderOffset = curConfig.configOld.supportParaBar.borderOffset*1.5;
            for(auto& indexTemp: noDivedLongNarrowSupportTipIndexV)//遍历狭长区域边缘点,找出周围 borderOffset 范围内的点
            {
                if(selectFlagV[indexTemp])
                    continue;
                Vector centerPTemp;
                centerPTemp[0] =pointCloud.pts[indexTemp].x;
                centerPTemp[1] = pointCloud.pts[indexTemp].y;
                centerPTemp[2] = pointCloud.pts[indexTemp].z;
                float rSqTemp = borderOffset*borderOffset; //0.3f*0.3f; //0.2f*0.2f; //0.2f*0.2f; //0.1f*0.1f;// 0.2f*0.2f;//过滤边缘0.2距离内的狭长区域的点
                std::vector<std::pair<uint32_t, Scalar>> indexDistancesTemp;
                kdtree.radiusSearch(centerPTemp,rSqTemp,indexDistancesTemp);
                for(auto& j:indexDistancesTemp)
                {
                    if(j.first < size0)
                        selectFlagV[j.first] = true;
                    if( !(j.first >=size3 &&j.first <size5))
                        continue;
                    noDivedLongNarrowAroundPIndexS.push_back(j.first);
                }
            }
            for(int t=0;t<noDivedLongNarrowSupportTipIndexV.size();t++) //还原之前的状态标识
            {
                selectFlagV[noDivedLongNarrowSupportTipIndexV[t]] = noDivedLongNarrowSupportTipFlagPreV[t];
            }
            std::vector<bool> noDivedLongNarrowAroundPIndexSFlagPreV(noDivedLongNarrowAroundPIndexS.size());
            for(int t=0;t<noDivedLongNarrowAroundPIndexS.size();t++)
            {
                noDivedLongNarrowAroundPIndexSFlagPreV[t] = selectFlagV[noDivedLongNarrowAroundPIndexS[t]];

                selectFlagV[noDivedLongNarrowAroundPIndexS[t]] = false; //目的是减少 for(auto& jIndexTemp:noDivedLongNarrowAroundPIndexS) 循环次数
            }
            for(auto& jIndexTemp:noDivedLongNarrowAroundPIndexS)////遍历狭长区域边缘点a的周围点，如果a的周围与偏置内层相交，则该a点就不是落在狭长区域内部的点
            {
                if(selectFlagV[jIndexTemp])
                    continue;
                selectFlagV[jIndexTemp] = true; //标识为已经访问
                if( !(jIndexTemp >=size3 &&jIndexTemp <size5))
                    continue;

                /* //这段还需要再优化，找出 偏置内层线的附近点B， 狭长边缘点附近点A, 若一个点在A 中且不在B 中，则完全落在狭长区域内部，然后再利用该点过滤狭长边缘线。
                // 不需要做这段优化，因为完成 外层偏置线对内偏置过滤时，已经让内层偏置线稍微靠外些的采样点消失了。所以一个采样点如果会在 A 中，那么一定是在狭长区域内边缘内部，但要防止在内边缘的两端口子位置。
                //两端口子的点
                Vector centerPTemp2;
                centerPTemp2[0] =pointCloud.pts[jIndexTemp].x;
                centerPTemp2[1] = pointCloud.pts[jIndexTemp].y;
                centerPTemp2[2] = pointCloud.pts[jIndexTemp].z;
                std::vector<std::pair<uint32_t, Scalar>> indexDistancesTemp2;
                kdtree.radiusSearch(centerPTemp2,5*5,indexDistancesTemp2); //3*3 可能狭长区域外部的点原本 靠近 偏置内层点，但因为半径设置得比较小，导致被错误带入计算，或者狭长区域两端口子附近的点被错误带入计算。
                bool isCrossInnerBoundaryTemp = false;
                for(auto& jTemp2:indexDistancesTemp2)
                {
                    if(jTemp2.first>=size2 &&  jTemp2.first <size3)//centerPTemp2与偏置内层相交
                    {
                        isCrossInnerBoundaryTemp = true;
                        break;
                    }
                }
                if(!isCrossInnerBoundaryTemp)
                {
                    noDivedLongNarrowAreaIndexV.push_back(jIndexTemp);
                }
                */

                noDivedLongNarrowAreaIndexV.push_back(jIndexTemp);

            }
            for(int t=0;t<noDivedLongNarrowAroundPIndexS.size();t++) //还原之前的状态标识
            {
                selectFlagV[noDivedLongNarrowAroundPIndexS[t]] = noDivedLongNarrowAroundPIndexSFlagPreV[t];
            }

            std::sort(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),[&](int& ele1,int& ele2){
                return ele1 < ele2;
            });
            ////////////////////////

            for(auto& indexTemp:noDivedLongNarrowSupportTipIndexV)
            {
                selectFlagV[indexTemp] = false;
            }
            for(auto& indexTemp:noDivedLongNarrowSupportTipIndexV)//noDivedLongNarrowSupportTipIndexV 里面有重复的点
            {
                if(selectFlagV[indexTemp])
                    continue;
                selectFlagV[indexTemp] = true;
                Vector centerPTemp;
                centerPTemp[0] =pointCloud.pts[indexTemp].x;
                centerPTemp[1] = pointCloud.pts[indexTemp].y;
                centerPTemp[2] = pointCloud.pts[indexTemp].z;
                float rSqTemp = 0.2f*0.2f; //0.3f*0.3f; //0.2f*0.2f; //0.2f*0.2f; //0.1f*0.1f;// 0.2f*0.2f;//过滤边缘0.2距离内的狭长区域的点
                std::vector<std::pair<uint32_t, Scalar>> indexDistancesTemp;
                kdtree.radiusSearch(centerPTemp,rSqTemp,indexDistancesTemp);
                selectFlagV[t] = true;
                for(auto& j:indexDistancesTemp) //过滤狭长区域附近的采样点
                {
                    if( (j.first>=size0&&j.first<size1) ||
                            (j.first>=size5&&j.first<size6) ||
                            (j.first < size0))//避开shrink偏置线 和 它的两个副本线条
                    {
                        continue;
                    }
                    else
                    {
                        selectFlagV[j.first] = true; //对附近的 区域内部的点做过滤，这个点一定不会落在偏置后的内部区域，因为noDivedLongNarrowSupportTipIndexV 中的点本身就是锚点间距范围内与周围内偏置线无交集的 点的集合
                    }
                }

            }
            for(auto& indexTemp:noDivedLongNarrowSupportTipIndexV)
            {
                selectFlagV[indexTemp] = true;
            }


        }
        if(t==size1)
        {

            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
                else if(indexTemp >= (size2)
                        && indexTemp < (size3) )
                {
                    selectFlagV[indexTemp] = false; //过滤到了 内边缘线上的点
                }
            }

        }
        if(t==size3)
        {
            std::sort(innerBoundaryAroundPointIndexV.begin(),innerBoundaryAroundPointIndexV.end(),[&](int& ele1,int& ele2){
                return ele1 < ele2;
            });
        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float rSpR = 0.f;
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            borderOffset = shrinkPIndex2OffsetMap[t];
            //borderOffset = 0;///""""
             rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq =rSpR*rSpR;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq = rSpR*rSpR; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSpR = scale2*boundarAanchDis;
            rSq = rSpR*rSpR;
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        {
            rSpR = lowestAreaKdSearchR;
            rSq = rSpR*rSpR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }
        if(t>=size5 && t<size6)
        {
            rSpR = boundarAanchDis;
             rSq = rSpR*rSpR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0) // 用  noDivideOffsetBoundarySupportTipVec 计算偏置消失区域的 支撑点
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            bool isCrossInnerBoudary = false;
            std::vector<int> beyondDisPV;
            for(auto& j:indexDistances)
            {
                if(j.first!=t && !isCrossInnerBoudary)
                {
                    if(j.first >=size2 && j.first <size3)
                    {
                        isCrossInnerBoudary = true;
                    }
                }
            }
            if(!isCrossInnerBoudary)
            {
                if(!isStartLongNarrowLine) //开始生成一条退化的狭长边缘
                {
                    oneLongNarrowLine.clear();
                    oneLongNarrowLine.push_back(t);
                    isStartLongNarrowLine = true;
                }
                else //一定是退化狭长边缘线的下一个点，因为如果中间有异类点则会之前进入 if(isCrossInnerBoudary) 流程，从而使得isStartLongNarrowLine=false
                { //退化狭长线还在继续延伸则 isStartLongNarrowLine 为 true
                    oneLongNarrowLine.push_back(t);
                }
                if(t==(size0-1))//最后一个点
                {
                    if(isStartLongNarrowLine)
                    {
                        longNarrowLineVec.push_back(oneLongNarrowLine);
                        for(auto& indexTemp:oneLongNarrowLine)
                        {
                            longNarrowPIndex2LineIndexMap[indexTemp] = longNarrowLineVec.size()-1;
                        }
                        oneLongNarrowLine.clear();
                        isStartLongNarrowLine = false;
                    }
                }
            }
            else
            {
                if(isStartLongNarrowLine)
                {
                    longNarrowLineVec.push_back(oneLongNarrowLine);
                    for(auto& indexTemp:oneLongNarrowLine)
                    {
                        longNarrowPIndex2LineIndexMap[indexTemp] = longNarrowLineVec.size()-1;
                    }
                    oneLongNarrowLine.clear();
                    isStartLongNarrowLine = false;
                }
            }

            if(!isCrossInnerBoudary) // 外边缘球体与内边缘无相交时，说明外边缘缩进分成了多个子区域，且遗失的子区域存在狭长部分，这个部分需要补充加支撑，否则这个区域打印可能失败
            {
                noDivedLongNarrowSupportTipIndexV.push_back(t);

            }
        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            if(std::find(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),(t-size0)) != noDivedLongNarrowSupportTipIndexV.end() )
                continue; // 遍历到了狭长边缘点，取消对周围的过滤
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            bool isCrossInnerBoudary = false;
            std::vector<int> beyondDisPV;
            for(auto& j:indexDistances)
            {
                if(std::find(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),(j.first-size0)) != noDivedLongNarrowSupportTipIndexV.end() )
                    continue; // 遍历到了狭长边缘点，取消对周围的过滤
                if(j.first<size0 || (j.first>=size2 && j.first<size3)  || (j.first>=size5 && j.first<size6)) //不去影响这三类偏置线上的点，当前偏置线shrinkPreBoundarySupportTipVec 可以过滤；邻近点
                    continue; //|| (j.first>=size2 && j.first<size3) 不影响内部偏置线 boundarySupportTipVec
                selectFlagV[j.first] = true;
                shrinkPreBoundaryFilterPointIndexV.push_back(j.first);
            }
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {

            kdtree.radiusSearch(centerP,3*3,indexDistances); //内侧边缘点的周围点
            for(auto& j:indexDistances)
            {
                innerBoundaryAroundPointIndexV.push_back(j.first);
            }
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }*/
                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //此处有大小顺序，可以减少循环次数优化效率？？
                    //内偏置线周围点的过滤，注意尖角形态偏置缩进时，内偏置外仍旧会在尖角附近有支撑，这类支撑点按照狭长区域逻辑处理，此处能保证内偏置线外围一定距离不会有支撑
                    if(j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    {
                        if(j.first < size5) //不要去影响用于 补充找回狭长区域 的线条副本 （j.first >= size5 &&j.first < size5<size6） """"
                            selectFlagV[j.first] = true;
                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //内侧边缘线上的点保持锚点间距过滤
                }
            }
        }
        else if(t>=size3 && t<size5)
        {
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances)
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }
                */
                //selectFlagV[j.first] = true; //""""""

                if(j.first >= size5) //保留 shrinkPreBoundarySupportTipCopyVec 边缘线, 如果这样做的话， R_E_R_F-01 模型的 shrinkPreBoundarySupportTipCopyVec中 存在 十万多个点，会影响后期 combineAllAreaTip 的效率
                {
                    //不去触碰 shrinkPreBoundarySupportTipCopyVec，这样可以用于打印所有的
                }
                else
                {
                    selectFlagV[j.first] = true; //当遍历到狭长区域内部的采样点时，会半径范围过滤周边的所有点，包括shrinkPreBoundarySupportTipCopyVec中的点

                }



            }
            if(std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),(t)) == noDivedLongNarrowAreaIndexV.end())
            {//不在退化狭长边缘附近的点则不用做接下来的过滤附近边缘点的处理
                continue;
            }
            if(std::find(innerBoundaryAroundPointIndexV.begin(),innerBoundaryAroundPointIndexV.end(),(t)) != innerBoundaryAroundPointIndexV.end())
            { //如果在 内层边缘线周围 也不作为狭长区域范围内部的点
                continue;
            }
            //过滤狭长区域内部的点
            float r = curConfig.configOld.supportParaBar.borderOffset*2.f; // rSpR*1.5;
            kdtree.radiusSearch(centerP,r*r,indexDistances);
            std::set<int> aroundLongNarrowLineIndexS;
            std::vector<int> aroundLongNarrowPIndexV;
            bool isFindNearestLonfNarrowLine = false;
            int nearestLongNarrowLineIndex = -1;
            int nearestLongNarrowPIndex = -1;//noDivideOffsetBoundarySupportTipVec 中的序号，最近的也就可以认为是当前点所属的狭长区域的一条边缘线
            for(auto& j:indexDistances) //狭长区域边缘线上需要加大距离去过滤
            {
                if(j.first <size5) //不属于 shrinkPreBoundarySupportTipCopyVec 的点不处理，这段代码专门找出 shrinkPreBoundarySupportTipCopyVec上在 狭长区域内部点centerP 周围的点进行过滤掉
                    continue;
                if(std::find( noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),(j.first-size5)) == noDivedLongNarrowSupportTipIndexV.end())
                { //shrinkPreBoundarySupportTipCopyVec 中，没有落在狭长线上的shrinkPreBoundarySupportTipCopyVec 点进行过滤
                    selectFlagV[j.first] = true; //""""
                }
                else //落在 退化的狭长区域边缘线 上
                {
                    if(!isFindNearestLonfNarrowLine) //indexDistances 按照距离排序，第一个 退化狭长区域边缘点 就是最近的点，也就是centerP 点所属的 退化边缘线
                    {
                        nearestLongNarrowLineIndex = longNarrowPIndex2LineIndexMap[j.first-size5];
                        nearestLongNarrowPIndex = j.first-size5;
                        isFindNearestLonfNarrowLine = true;
                    }
                    //aroundLongNarrowLineIndexS.insert(longNarrowPIndex2LineIndexMap[j.first-size5]);
                    aroundLongNarrowPIndexV.push_back(j.first-size5); //(longNarrowPIndex2LineIndexMap[j.first-size5]);
                }
            }
            if(!isFindNearestLonfNarrowLine)
            {
                continue;
            }
            if(nearestLongNarrowPIndex == longNarrowLineVec[nearestLongNarrowLineIndex][0] ||
                    nearestLongNarrowPIndex == longNarrowLineVec[nearestLongNarrowLineIndex][longNarrowLineVec[nearestLongNarrowLineIndex].size()-1] )
            {
                continue; // 最近的点连接的是 线条的首末点，这种点不对狭长边缘线过滤
            }
            OpenMesh::Vec3d centerPoint(centerP[0],centerP[1],centerP[2]);
            OpenMesh::Vec3d nearestPoint = noDivideOffsetBoundarySupportTipVec[nearestLongNarrowPIndex].point;
            OpenMesh::Vec3d dir1 = nearestPoint - centerPoint;
            dir1.normalized();
            float oppositeLineDis = std::numeric_limits<float>::max();
            int oppositeLineIndex = -10;
            if(isFindNearestLonfNarrowLine)
            {
                //尝试寻找 nearestLongNarrowLineIndex 的配对的对向边缘，当然也可能实际中这条边缘不存在，什么原因引起可以再考虑？？
                for(auto& pIndex:aroundLongNarrowPIndexV)
                {
                    int lineIndex = longNarrowPIndex2LineIndexMap[pIndex];
                    if(lineIndex==nearestLongNarrowLineIndex)
                        continue;
                    OpenMesh::Vec3d pointTemp = noDivideOffsetBoundarySupportTipVec[pIndex].point;
                    OpenMesh::Vec3d dir2 = pointTemp-centerPoint;
                    float dotValueTemp = Math3DHelper::dotProduct(dir2,dir1);
                    if(dotValueTemp<0)
                    {
                        if(std::abs(dotValueTemp) < oppositeLineDis)
                        {
                            oppositeLineDis = std::abs(dotValueTemp);
                            oppositeLineIndex = lineIndex;
                        }
                    }

                }
                /*
                if(nearestLongNarrowPIndex == longNarrowLineVec[nearestLongNarrowLineIndex][0] ||
                        nearestLongNarrowPIndex == longNarrowLineVec[nearestLongNarrowLineIndex][longNarrowLineVec[nearestLongNarrowLineIndex].size()-1] )
                {
                    continue; // 最近的点连接的是 线条的首末点，这种点不对狭长边缘线过滤
                }
                */

                kdtree.radiusSearch(centerP,3*3,indexDistances); //3*3 ,rSq
                for(auto& j:indexDistances) //狭长区域边缘线上需要加大距离去过滤
                {
                    if(j.first >=size5 && j.first <size6)
                    {
                        if(std::find(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),(j.first-size5)) != noDivedLongNarrowSupportTipIndexV.end())
                        { //狭长消失区域的边缘线上的点，索引找出这条线的序号
                            int lineIndex =longNarrowPIndex2LineIndexMap[j.first-size5];
                            if(lineIndex==nearestLongNarrowLineIndex || lineIndex==oppositeLineIndex)
                            { //过滤狭长区域中 当前内部区域点附近的狭长边缘点
                                selectFlagV[j.first] = true;
                            }
                        }
                    }
                }

            }
        }
        else // 最后对狭长区域找回边缘上不得不补充添加的支撑
        {
            int indexInArray = t-size5;

            if(std::find(noDivedLongNarrowSupportTipIndexV.begin(),noDivedLongNarrowSupportTipIndexV.end(),indexInArray) == noDivedLongNarrowSupportTipIndexV.end() )
            {
                //不属于 狭长区域边缘的点则直接不处理
                selectFlagV[t] = true;
                continue;
            }
            if(selectFlagV[t]) //被周围支撑区域内部的点过滤的  边缘点，这种边缘点也不考虑
                continue;
            rSq = 0.2f*0.2f;
            kdtree.radiusSearch(centerP,rSq,indexDistances); //狭长区域边缘点
            longNarrowSupportTipIndexAddV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true; //""""""
            }


        }

    }
     ////""""""
    for(auto& supportTipIndex:longNarrowSupportTipIndexAddV)
    {
        SupportTip p;
         if(supportTipIndex>=size5 && supportTipIndex < size6) //外边缘，且缩进导致丢失的狭长区域边缘补充添加支撑，实在是狭长区域内部无法加上支撑，太窄了
         {
             p = shrinkPreBoundarySupportTipCopyVec[supportTipIndex-size5];
             areaFliterTipOut.push_back(p); //"""""  与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }

   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
       else if(supportTipIndex < (size6))
       {
           p = shrinkPreBoundarySupportTipCopyVec[supportTipIndex-(size5)];
       }
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),supportTipIndex) != noDivedLongNarrowAreaIndexV.end())
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内
        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }
    }

    return true;
}
bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec; //用于外层边缘偏置过滤周边点
    std::vector<SupportTip> shrinkPreBoundarySupportTipCopyVec; //用于狭长区域内部完成采样后，有些狭长区域内部没有插值点，所以需要补充采样狭长区域边缘上的点。
    std::vector<SupportTip> allLongNarrowSupportTipVec;
    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec; //用于找狭长区域边缘，目前的逻辑中 noDivideOffsetBoundarySupportTipVec 就是shrinkPreBoundarySupportTipVec的一个副本
    std::map<int,float> shrinkPIndex2OffsetMap;
    std::vector<std::pair<int,int>> longNarrowStartEndPIndexV;
    std::vector<std::vector<std::vector<SupportTip>> > longNarrowShrinkVGroupPre; //很多组，一组有20种偏置方式，一个偏置方式是std::vector<SupportTip>
    std::vector<std::vector<std::vector<SupportTip>> > longNarrowShrinkVGroup;
    for(auto& ele:classifyContoursSupportTipPreAfterVec)//ele 是一个连通的子区域
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink) //发生缩进的
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<7>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            //std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<1>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));

        }
        std::vector<std::vector<SupportTip>>& longNarrowSupportTipVec = std::get<6>(ele); // std::vector<SupportTip> 是一个区域的所有边缘线点，边缘线可能有多条，都存放在在同一个vector中
        for(auto& vTemp: longNarrowSupportTipVec)
        {
            if(vTemp.size()>0)
            {
                std::copy(vTemp.begin(),vTemp.end(),std::back_inserter(allLongNarrowSupportTipVec));
                longNarrowStartEndPIndexV.emplace_back(allLongNarrowSupportTipVec.size()-vTemp.size(), allLongNarrowSupportTipVec.size()-1);
            }

        }

        std::vector<std::vector<std::vector<SupportTip>> >& oneLongNarrowShrinkVGroup = std::get<8>(ele);
        std::copy(oneLongNarrowShrinkVGroup.begin(),oneLongNarrowShrinkVGroup.end(),std::back_inserter(longNarrowShrinkVGroupPre ));

    }
    for(auto& oneGroup: longNarrowShrinkVGroupPre)
    {
        std::vector<std::vector<SupportTip>> oneGroupNew;
        if(oneGroup.size()>3)
        {
            for(int i=0; i<3;i++)
            {
                auto& oneOffsetV =  oneGroup[i];
                oneGroupNew.push_back(oneOffsetV);
            }
            std::vector<SupportTip> mergeOffsetLine;
            for(int i=3;i<oneGroup.size();i++)
            {
                auto& oneOffsetV =  oneGroup[i];
                std::copy(oneOffsetV.begin(),oneOffsetV.end(),std::back_inserter(mergeOffsetLine ));
            }
            if(mergeOffsetLine.size()>0)
            {
                oneGroupNew.push_back(mergeOffsetLine);
            }
        }
        else if(oneGroup.size()>0)
        {
            for(int i=0; i<oneGroup.size();i++)
            {
                auto& oneOffsetV =  oneGroup[i];
                oneGroupNew.push_back(oneOffsetV);
            }
        }
        if(oneGroupNew.size()>0)
        {
            longNarrowShrinkVGroup.push_back(std::move(oneGroupNew));
        }

    }
    for(auto& oneGroup: longNarrowShrinkVGroup) //每条偏置线内部从低到高排序
    {
        for(auto& oneOffsetV: oneGroup)
        {
            std::sort(oneOffsetV.begin(),oneOffsetV.end(),[&](SupportTip& ele1,SupportTip& ele2){
                return ele1.point[2] < ele2.point[2];
            });
        }
    }

    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;



    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });



    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    for_each(allLongNarrowSupportTipVec.begin(),allLongNarrowSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    int longNarrowShrinkPSize = 0;
    std::vector<std::vector<std::pair<int,int>>> longNarrowShrinkOffStartEndPIndexVGroup;
    std::vector<std::pair<int,int>> longNarrowStartEndPIndexGroup;
    std::vector<SupportTip> longNarrowAllShrinkOffsetSupportTipVec;
    for(auto& oneGroup: longNarrowShrinkVGroup) //每条偏置线内部从低到高排序
    {
        int preSize = longNarrowShrinkPSize;
        std::vector<std::pair<int,int>> longNarrowShrinkOffStartEndPIndexV;
        for(int m=oneGroup.size()-1; m>=0;m--) //对于同一组线，从最内层开始逐级加入
        {
            int oneGroupPreSize = longNarrowShrinkPSize;
            std::vector<SupportTip>& paths = oneGroup[m];
            for_each(paths.begin(),paths.end(),[&](const SupportTip& p){
                KdTree::Point kdp ;
                kdp.x = p.point[0];
                kdp.y = p.point[1];
                kdp.z = p.point[2];
                pointCloud.pts.push_back(kdp);
            });
            longNarrowShrinkPSize += paths.size();
            std::copy(paths.begin(),paths.end(),std::back_inserter(longNarrowAllShrinkOffsetSupportTipVec));
            if(longNarrowShrinkPSize > oneGroupPreSize) //添加了元素，如果是第一次添加则时中心线
            {
                longNarrowShrinkOffStartEndPIndexV.emplace_back(oneGroupPreSize, longNarrowShrinkPSize-1);
            }

        }
        if(longNarrowShrinkPSize > preSize)
        {
            longNarrowShrinkOffStartEndPIndexVGroup.push_back(std::move(longNarrowShrinkOffStartEndPIndexV));
            longNarrowStartEndPIndexGroup.emplace_back(preSize, longNarrowShrinkPSize-1);
        }
    }


    kdtree.buildIndex(pointCloud);



    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();
    int size4 = size3 +lowestFaceSamplingPointV.size();
    int size5 = size4+supportFaceSamplingPointV.size();
    int size6 = size5+ allLongNarrowSupportTipVec.size(); //allLongNarrowSupportTipVec 这个点不再处理，因为longNarrowShrinkPSize里面已经包含狭长线作为最外层线

    int sizeLongNarrowShrink = size6+longNarrowShrinkPSize;





    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<bool> selectFlag07rV(pointCloud.pts.size(),false);
    std::vector<bool> selectFlag08rV(pointCloud.pts.size(),false);
    std::vector<bool> selectFlag09rV(pointCloud.pts.size(),false);
    std::vector<bool> isChildLongNarrowFlagV(pointCloud.pts.size(),true);
    std::vector<bool> longNarrowAroundPflagV(pointCloud.pts.size(),true);
    std::vector<std::vector<int>> longNarrowAroundPIndexVV;
    longNarrowAroundPIndexVV.resize(3);


    std::vector<int> remainSupportTipIndexV;
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> longNarrowSupportTipIndexAddV; //从狭长区域边缘补充增加的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV; //狭长区域边缘上的所有点的集合，通过这个边缘去过滤附近的采样点

    std::vector<int> noDivedLongNarrowAreaIndexV; //这其中可能会包含一些狭长区域附近靠的很近的非狭长区域的点，但没关系，因为这样的点本身也会被属于它自身的边缘线过滤掉，不会纳入采样得到的支撑点，所以不形象noDivedLongNarrowAreaIndexV作为狭长区域集合的使用

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    bool isStartLongNarrowLine = false;
    std::vector<int> oneLongNarrowLine;
    std::vector<std::vector<int>> longNarrowLineVec;
    std::map<int,int> longNarrowPIndex2LineIndexMap;
    std::vector<int> longNarrowInsideSupportSearchPV;
    std::vector<int> longNarrowInsideSupportSearchBoundaryPV;
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( -18.0082,   -1.44359,   25.254    ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;

        if(t==size1)
        {
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
            }

        }

        if(t==size3 ) //狭长区域过滤周围 0.2 偏置距离的点
        {
            float inKdRDisScale = 1.3f; //1.3f  1.0f; //0.7f; 用于判断一个点落在kd球体范围内的计数半径的放大比例
            float searchRScale = 1.5f; // kd 的搜索半径需要 需要等于 inKdRDisScale*r
            float influenceAroundBoundaryRScale = 1.0; //外层的一条线对更外层的线的影响半径

            std::vector<QVector3D> pointInLongNarrowAreaVec;
            std::vector<QVector3D> pointOutsideLongNarrowAreaVec;
            //找回狭长区域及其周边附近的点，按照一个个区域单独处理，防止区域之间的干扰，
            //对每个区域中的每个点判断是否落在狭长区域内，落内部则作为支撑点，并过滤附近点。附近点过滤时需要过滤该区域的狭长边缘点。
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;

            for(int m=0;m<longNarrowStartEndPIndexGroup.size();m++)//一组一组遍历，先找出一组中的最内层线的中心点开始采样支撑点
            {
                std::vector<int> cntV0;
                std::vector<int> cntV1;
                std::vector<int> cntV2;
                std::vector<std::vector<int>> belongToTipV2;
                std::vector<std::vector<int>> belongToTipV1;
                std::vector<std::vector<int>> belongToTipV0;
                std::vector<int> selfCoverPindexV2; //m=3线上的自体覆盖的点
                std::vector<int> selfCoverPindexV1;
                std::vector<int> selfCoverPindexV0;
                std::vector<bool> coverInCenterFlagV2;
                std::vector<bool> coverInCenterFlagV1;
                std::vector<bool> coverInCenterFlagV0;

                auto& oneLongNarrowAreaEle = longNarrowStartEndPIndexGroup[m];
                int startIndex = oneLongNarrowAreaEle.first+size6;
                int endIndex = oneLongNarrowAreaEle.second+size6;
                 auto& longNarrowShrinkOffStartEndPIndexV = longNarrowShrinkOffStartEndPIndexVGroup[m];
                std::vector<int> areaAoundPV;
                int start0C = -1; //最外层
                int end0C = -1;
                int start1C = -1; //次外层
                int end1C = -1;
                int start2C = -1;// 次次外层
                int end2C = -1;

                if(longNarrowShrinkOffStartEndPIndexV.size()>=3) //最外层三条线的支撑点去除，最外层也就是间距0.2
                {
                    start0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first+size6;
                    end0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second+size6;
                    start1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].first+size6;
                    end1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].second+size6;
                    start2C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].first+size6;
                    end2C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].second+size6;
                    cntV0.resize(end0C-start0C+1,0); //最外层
                    cntV1.resize(end1C-start1C+1,0);
                    cntV2.resize(end2C-start2C+1,0); //次次外层
                    belongToTipV0.resize(end0C-start0C+1);
                    belongToTipV1.resize(end1C-start1C+1);
                    belongToTipV2.resize(end2C-start2C+1);
                    coverInCenterFlagV2.resize(end2C-start2C+1,false);
                    coverInCenterFlagV1.resize(end1C-start1C+1,false);
                    coverInCenterFlagV0.resize(end0C-start0C+1,false);
                }
                else if(longNarrowShrinkOffStartEndPIndexV.size()==2)
                {
                    start0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first+size6;
                    end0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second+size6;
                    start1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].first+size6;
                    end1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].second+size6;
                    cntV0.resize(end0C-start0C+1,0);
                    cntV1.resize(end1C-start1C+1,0);
                    belongToTipV0.resize(end0C-start0C+1);
                    belongToTipV1.resize(end1C-start1C+1);
                    coverInCenterFlagV1.resize(end1C-start1C+1,false);
                    coverInCenterFlagV0.resize(end0C-start0C+1,false);
                }
                else if(longNarrowShrinkOffStartEndPIndexV.size()==1)
                {
                    start0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first+size6;
                    end0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second+size6;
                    cntV0.resize(end0C-start0C+1,0);
                    belongToTipV0.resize(end0C-start0C+1);
                    coverInCenterFlagV0.resize(end0C-start0C+1,false);
                }

                //检测狭长区域中的次狭长区域，次狭长区域中如果一个点被周围kd球体覆盖次数为0，那么这种次狭长区域也就需要加支撑。
                if(longNarrowShrinkOffStartEndPIndexV.size()>=3) //遍历后 selectFlagChildV[]为 false 的点属于次狭长区域的点
                {
                    //m=3 次次层边缘线上会加支撑，所以用 次次层去过滤 最外层和次层，过滤剩下的区域就是狭长区域中的 次狭长区域。
                    auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3]; //m==3 次次层边缘线
                    int oneShrinkLineCloundStart = ShrinkOffStartEndPIndex.first+size6;
                    int oneShrinkLineCloundEnd = ShrinkOffStartEndPIndex.second+size6;
                    int shrinkLineSize = oneShrinkLineCloundEnd - oneShrinkLineCloundStart +1;
                    for(int k=oneShrinkLineCloundStart;k<=oneShrinkLineCloundEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                    {
                        if(isChildLongNarrowFlagV[k])
                        {
                            continue;
                        }
                        else
                        {

                            isChildLongNarrowFlagV[k] = true;
                            Vector centerPTemp;
                            centerPTemp[0] =pointCloud.pts[k].x;
                            centerPTemp[1] = pointCloud.pts[k].y;
                            centerPTemp[2] = pointCloud.pts[k].z;
                            indexDistances.clear();
                            kdtree.radiusSearch(centerPTemp,0.5*0.5*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances); //搜索半径需要保证能覆盖到最外层，次次外层附近的点，这三条线间距最大的是 0.2间距，但次次层线的支撑覆盖范围是 0.5r,超出这个间距的外层点则视为 次狭长区域
                            for(auto& j:indexDistances)
                            {
                                if(j.first>=start0C && j.first <=end0C)
                                    isChildLongNarrowFlagV[k] = false;
                                else if(j.first>=start1C && j.first <=end1C)
                                    isChildLongNarrowFlagV[k] = false;
                                else if(j.first>=start2C && j.first <=end2C)
                                    isChildLongNarrowFlagV[k] = false;
                            }

                        }
                    }
                } //次狭长区域寻找结束

                if(longNarrowShrinkOffStartEndPIndexV.size()>3)//外层三层认为是边缘，三层以内的作为内层
                {
                    for(int m2=0; m2<(longNarrowShrinkOffStartEndPIndexV.size()-3);m2++) //一条条线遍历，从内层遍历到外层 第三条线
                    {
                        auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[m2];
                        int oneShrinkLineCloundStart = ShrinkOffStartEndPIndex.first+size6;
                        int oneShrinkLineCloundEnd = ShrinkOffStartEndPIndex.second+size6;
                        int shrinkLineSize = oneShrinkLineCloundEnd - oneShrinkLineCloundStart +1;
                        bool isNeedExpandFilter = false;

                        while (true) {
                            int trueCnt = 0;
                            for(int k=oneShrinkLineCloundStart;k<=oneShrinkLineCloundEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                            {
                                if(selectFlagV[k])
                                {
                                    trueCnt++;
                                    continue;
                                }
                                else
                                {
                                    {
                                        selectFlagV[k] = true;
                                        longNarrowInsideSupportSearchPV.push_back(k);
                                        Vector centerPTemp;
                                        centerPTemp[0] =pointCloud.pts[k].x;
                                        centerPTemp[1] = pointCloud.pts[k].y;
                                        centerPTemp[2] = pointCloud.pts[k].z;
                                        indexDistances.clear();
                                        kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                        for(auto& j:indexDistances)
                                        {
                                            if(j.first >=startIndex && j.first <=endIndex) //狭长区域
                                            {
                                                bool vb0 =(j.first>=start0C&&j.first<=end0C);
                                                bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                                bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                                if( vb0 || vb1 || vb2 )//边缘线上的点
                                                {
                                                    if(j.second <std::pow(0.7*supportAreaKdSearchR,2))
                                                    {
                                                        selectFlag07rV[j.first] = true;
                                                    }
                                                    if(j.second <std::pow(0.8*supportAreaKdSearchR,2))
                                                    {
                                                        selectFlag08rV[j.first] = true;
                                                    }
                                                    if(j.second <std::pow(0.9*supportAreaKdSearchR,2))
                                                    {
                                                        selectFlag09rV[j.first] = true;
                                                    }
                                                    if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                                    {
                                                        selectFlagV[j.first] = true;
                                                        if(vb2)
                                                        {
                                                            coverInCenterFlagV2[j.first-start2C] = true;
                                                        }
                                                        else if(vb1)
                                                        {
                                                            coverInCenterFlagV1[j.first-start1C] = true;
                                                        }
                                                        else if(vb0)
                                                        {
                                                            coverInCenterFlagV0[j.first-start0C] = true;
                                                        }
                                                    }
                                                    else if(j.second < std::pow(inKdRDisScale*supportAreaKdSearchR,2))//大于0.5r  小于 inKdRDisScale*supportAreaKdSearchR
                                                    {
                                                        if(vb0)
                                                        {
                                                            cntV0[j.first-start0C]++;
                                                            belongToTipV0[j.first-start0C].push_back(k);

                                                        }
                                                        else if(vb1)
                                                        {
                                                            cntV1[j.first-start1C]++;
                                                            belongToTipV1[j.first-start1C].push_back(k);

                                                        }
                                                        else if(vb2)
                                                        {
                                                            cntV2[j.first-start2C]++;
                                                            belongToTipV2[j.first-start2C].push_back(k);
                                                        }

                                                    }
                                                }
                                                 else if(j.second < std::pow(supportAreaKdSearchR,2))//狭长区域非边缘线上的点
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                            }
                                            else //非狭长区域
                                            {
                                                if(j.second <= std::pow(supportAreaKdSearchR,2))  //不在狭长区域，则限定距离 supportAreaKdSearchR
                                                {
                                                    if(j.first >=size3 && j.first < size5)
                                                    {
                                                        selectFlagV[j.first] = true;
                                                    }
                                                    if(j.first >=size5 && j.first < size6)
                                                    {
                                                        selectFlagV[j.first] = true;
                                                    }
                                                }

                                            }
                                        }
                                    }
                                }
                            }
                            if(trueCnt == shrinkLineSize) //遍历下一条线
                                break;
                            if(trueCnt == 0) //这种情况确实发生了，需要考虑原因？？？？
                                break;
                        }

                    }

                }
                //开始处理外层边缘线
                //if(longNarrowShrinkOffStartEndPIndexV.size()>3) //处理外层三层边缘
                {
                    for(int m2=(longNarrowShrinkOffStartEndPIndexV.size()-3); m2<(longNarrowShrinkOffStartEndPIndexV.size());m2++) //一条条线遍历，从内层遍历到外层 第三条线
                    {
                        if(m2 < 0)
                            continue;
                        /* //存在次狭长区域，不能人为之这样终止
                        if(longNarrowShrinkOffStartEndPIndexV.size() >=3 && m2==0 || m2==1)//边缘处理终止在m=3线
                            continue;
                        if(longNarrowShrinkOffStartEndPIndexV.size() ==2 && m2==0)//边缘处理终止在m=2线
                            continue;
                            */
                        auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[m2];
                        int oneShrinkLineStart = ShrinkOffStartEndPIndex.first+size6;
                        int oneShrinkLineEnd = ShrinkOffStartEndPIndex.second+size6;
                        int shrinkLineSize = oneShrinkLineEnd - oneShrinkLineStart +1;
                        bool isNeedExpandFilter = false;

                        while (true ) {
                            int trueCnt = 0;
                            for(int k=oneShrinkLineStart;k<=oneShrinkLineEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                            {
                                if(selectFlagV[k])//单根线上遍历设置的过滤周边的半径是 锚点间距，这样会存在两个在当前线上补充追加的点的过滤半径存在大的间距，需要 selfCoverPindexV2做补充
                                {
                                    trueCnt++;
                                    continue;
                                }
                                else
                                {
                                    if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-3)) //m==3线
                                    {
                                        if(cntV2[k-start2C] > 1) //两端已经有支撑点，所以是中间段的点
                                        {
                                            if(cntV2[k-start2C] == 2 )
                                            {
                                                int tip0 = belongToTipV2[k-start2C][0];
                                                int tip1 = belongToTipV2[k-start2C][1];
                                                OpenMesh::Vec3d p1 = {pointCloud.pts[tip0].x,pointCloud.pts[tip0].y,pointCloud.pts[tip0].z};
                                                OpenMesh::Vec3d p2 = {pointCloud.pts[tip1].x,pointCloud.pts[tip1].y,pointCloud.pts[tip1].z};
                                                float r1r2 = Math3DHelper::distance(p1,p2);
                                                if(r1r2> 1.5f*supportAreaKdSearchR) //1.5
                                                {
                                                    OpenMesh::Vec3d curP = {pointCloud.pts[k].x,pointCloud.pts[k].y,pointCloud.pts[k].z};
                                                    float curToR1 = Math3DHelper::distance(p1,curP);
                                                    float curToR2 = Math3DHelper::distance(curP,p2);
                                                    if(curToR1> 0.7f*supportAreaKdSearchR && curToR2> 0.7f*supportAreaKdSearchR)
                                                    {
                                                        //两侧支撑点间距大于1.5r,到两端支撑点间距大于 0.7r 就补充支撑点
                                                    }
                                                    else
                                                    {
                                                        selectFlagV[k] = true;
                                                        continue;
                                                    }

                                                }
                                                else
                                                {
                                                    selectFlagV[k] = true;
                                                    continue;
                                                }
                                            }
                                            else //周围被三个以上点覆盖
                                            {
                                                selectFlagV[k] = true;
                                                continue;
                                            }
                                        }
                                    }
                                    else if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-2)) //发生在 总共两条线的情况，或者次狭长区域
                                    {
                                        if(longNarrowShrinkOffStartEndPIndexV.size() >= 3) //三条以上线进入 外2 线
                                        {
                                            if(!isChildLongNarrowFlagV[k] ) // 非次狭长区域，则直接忽略，总线只有两条或者一条时，外层这两条线都是定义为次狭长线
                                            { //总线 >=3 时才会走到这，但 总线==2 的情况默认成了两条线全是 次狭长区域
                                                selectFlagV[k] = true;
                                                continue;
                                            }
                                            else if(cntV1[k-start1C] > 1) //次狭长区域  总线3 时的次外层线的次狭长区域，这种情况其实也可以补充点？？？
                                            { //总线3 以上，次外层，狭长区域，
                                                selectFlagV[k] = true;
                                                continue;
                                            }
                                            //总线3以上时，次外层是狭长，且末端区域的点则补充支撑
                                        }
                                        else //总线==2 的情况, 判断是否需要补充点？？？
                                        {

                                        }

                                    }
                                    else if((m2==(longNarrowShrinkOffStartEndPIndexV.size()-1)))//发生在 总共一条线的情况，或者次狭长区域
                                    {
                                        if(longNarrowShrinkOffStartEndPIndexV.size() >= 3)
                                        {
                                            if(!isChildLongNarrowFlagV[k]) //非次狭长区域，则直接忽略，以m=3 线上为终止线
                                            {
                                                selectFlagV[k] = true;
                                                continue;
                                            }
                                            else if(cntV0[k-start0C] > 1)//次狭长区域  这种情况其实也可以补充点？？？
                                            {
                                                selectFlagV[k] = true;
                                                continue;
                                            }
                                        }
                                        else //总线为 1，或者 2 的情况，  判断是否需要补充点
                                        {

                                        }

                                    }

                                    //以下基本就是对m=3线的处理，或者总线==2时对m2 m1 的处理， 或者总线==1 对m=1 的处理
                                    //if(selectFlagV[(k-oneShrinkLineStart+1)%shrinkLineSize+oneShrinkLineStart])// 暂时关闭  下一个点是true，当前点是false，那么当前点可以采样为支撑点
                                    {
                                        selectFlagV[k] = true;
                                        longNarrowInsideSupportSearchPV.push_back(k);
                                        //longNarrowInsideSupportSearchBoundaryPV.push_back(k);
                                        Vector centerPTemp;
                                        centerPTemp[0] =pointCloud.pts[k].x;
                                        centerPTemp[1] = pointCloud.pts[k].y;
                                        centerPTemp[2] = pointCloud.pts[k].z;
                                        indexDistances.clear();
                                        kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                        for(auto& j:indexDistances)
                                        {

                                            if(j.first >=startIndex && j.first <=endIndex)
                                            {
                                                bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                                                bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                                bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                                if(vb0 || vb1 || vb2)
                                                {
                                                    if(j.second <std::pow(0.7*supportAreaKdSearchR,2))
                                                    {
                                                        selectFlag07rV[j.first] = true;
                                                    }
                                                    if(j.second <std::pow(0.8*supportAreaKdSearchR,2))
                                                    {
                                                        selectFlag08rV[j.first] = true;
                                                    }
                                                    if(j.second <std::pow(0.9*supportAreaKdSearchR,2))
                                                    {
                                                        selectFlag09rV[j.first] = true;
                                                    }
                                                }
                                                if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-3)) //次次层
                                                {
                                                    if(vb0 || vb1) //最外 和 次外  过滤0.5
                                                    {
                                                        if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                                        {
                                                             selectFlagV[j.first] = true; //对周边外层线的 selectFlagV 设置半径按照边缘半径处理
                                                            if(vb0)
                                                            {
                                                                coverInCenterFlagV0[j.first-start0C] = true;
                                                            }
                                                            else if(vb1)
                                                            {
                                                                coverInCenterFlagV1[j.first-start1C] = true;
                                                            }
                                                        }
                                                        else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            if(vb0)
                                                            {
                                                                cntV0[j.first-start0C]++;
                                                                belongToTipV0[j.first-start0C].push_back(k);

                                                            }
                                                            else if(vb1)
                                                            {
                                                                cntV1[j.first-start1C]++;
                                                                belongToTipV1[j.first-start1C].push_back(k);

                                                            }

                                                        }

                                                    }
                                                    else if(vb2)
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                        {
                                                            selectFlagV[j.first] = true;
                                                        }
                                                        if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                                        {
                                                             coverInCenterFlagV2[j.first-start2C] = true;
                                                        }
                                                         else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            belongToTipV2[j.first-start2C].push_back(k);
                                                            cntV2[j.first-start2C]++;
                                                            selfCoverPindexV2.push_back(j.first);
                                                        }
                                                    }
                                                    else
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                        {
                                                            selectFlagV[j.first] = true;
                                                        }
                                                    }
                                                }
                                                else if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-2))//次层
                                                {
                                                    if(vb1)
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                        {
                                                            selectFlagV[j.first] = true;
                                                        }
                                                        if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                                        {
                                                             coverInCenterFlagV1[j.first-start1C] = true;
                                                        }
                                                         else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            belongToTipV1[j.first-start1C].push_back(k);
                                                            cntV1[j.first-start1C]++;
                                                            selfCoverPindexV1.push_back(j.first);
                                                        }
                                                    }
                                                    else if(vb0 ) //最外   过滤0.5
                                                    {
                                                        if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                                        {
                                                            selectFlagV[j.first] = true; //对周边外层线的 selectFlagV 设置半径按照边缘半径处理
                                                            coverInCenterFlagV0[j.first-start0C] = true;
                                                        }
                                                        else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            cntV0[j.first-start0C]++;
                                                            belongToTipV0[j.first-start0C].push_back(k);

                                                        }
                                                    }
                                                    else
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                            selectFlagV[j.first] = true;
                                                    }
                                                }
                                                else if((m2==(longNarrowShrinkOffStartEndPIndexV.size()-1)))//遍历到最外层
                                                {
                                                    if(j.second <std::pow(supportAreaKdSearchR,2))
                                                    {
                                                        selectFlagV[j.first] = true;
                                                    }
                                                    if(vb0)
                                                    {
                                                        if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                                        {
                                                             coverInCenterFlagV0[j.first-start0C] = true;
                                                        }
                                                         else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            belongToTipV0[j.first-start0C].push_back(k);
                                                            cntV0[j.first-start0C]++;
                                                            selfCoverPindexV0.push_back(j.first);
                                                        }
                                                    }

                                                }
                                            }
                                            else //不在狭长区域，
                                            {
                                                if(j.second <= std::pow(supportAreaKdSearchR,2)) //不在狭长区域，则限定距离 supportAreaKdSearchR
                                                {
                                                    if(j.first >=size3 && j.first < size5)
                                                    {
                                                        selectFlagV[j.first] = true;
                                                    }
                                                    if(j.first >=size5 && j.first < size6)
                                                    {
                                                        selectFlagV[j.first] = true;
                                                    }
                                                }

                                            }

                                        }
                                    }
                                }
                            }
                            if(trueCnt == shrinkLineSize) //遍历下一条线
                                break;
                            if(trueCnt == 0) //这种情况确实发生了，需要考虑原因？？？？
                                break;
                        }
                        //补充遍历外层线时出现的自体间距
                        if( m2==(longNarrowShrinkOffStartEndPIndexV.size()-3) )
                        {
                            for(auto& selfCoverP:selfCoverPindexV2)
                            {
                                if(cntV2[selfCoverP-start2C] > 2)
                                {
                                    selfCoverP = selfCoverP;
                                }
                                if(cntV2[selfCoverP-start2C] == 1)
                                {
                                    selfCoverP = selfCoverP;
                                }
                                if(cntV2[selfCoverP-start2C]==2 && !coverInCenterFlagV2[selfCoverP-start2C] )
                                {
                                    int tip0 = belongToTipV2[selfCoverP-start2C][0];
                                    int tip1 = belongToTipV2[selfCoverP-start2C][1];
                                    OpenMesh::Vec3d p1 = {pointCloud.pts[tip0].x,pointCloud.pts[tip0].y,pointCloud.pts[tip0].z};
                                    OpenMesh::Vec3d p2 = {pointCloud.pts[tip1].x,pointCloud.pts[tip1].y,pointCloud.pts[tip1].z};
                                    float r1r2 = Math3DHelper::distance(p1,p2);
                                    if(r1r2> 1.5f*supportAreaKdSearchR) //1.5
                                    {
                                        OpenMesh::Vec3d curP = {pointCloud.pts[selfCoverP].x,pointCloud.pts[selfCoverP].y,pointCloud.pts[selfCoverP].z};
                                        float curToR1 = Math3DHelper::distance(p1,curP);
                                        float curToR2 = Math3DHelper::distance(curP,p2);
                                        if(curToR1> 0.7f*supportAreaKdSearchR && curToR2> 0.7f*supportAreaKdSearchR)
                                        {
                                            longNarrowInsideSupportSearchPV.push_back(selfCoverP);
                                            //longNarrowInsideSupportSearchBoundaryPV.push_back(k);
                                            Vector centerPTemp;
                                            centerPTemp[0] =pointCloud.pts[selfCoverP].x;
                                            centerPTemp[1] = pointCloud.pts[selfCoverP].y;
                                            centerPTemp[2] = pointCloud.pts[selfCoverP].z;
                                            indexDistances.clear();
                                            kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                            for(auto& j:indexDistances)
                                            {

                                                if(j.first >=startIndex && j.first <=endIndex)
                                                {
                                                    bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                                                    bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                                    bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                                    if(vb0 || vb1 || vb2)
                                                    {
                                                        if(j.second <std::pow(0.7*supportAreaKdSearchR,2))
                                                        {
                                                            selectFlag07rV[j.first] = true;
                                                        }
                                                        if(j.second <std::pow(0.8*supportAreaKdSearchR,2))
                                                        {
                                                            selectFlag08rV[j.first] = true;
                                                        }
                                                        if(j.second <std::pow(0.9*supportAreaKdSearchR,2))
                                                        {
                                                            selectFlag09rV[j.first] = true;
                                                        }
                                                    }
                                                    if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-3)) //次次层
                                                    {
                                                        if(vb0 || vb1 ) //最外 和 次外  过滤0.5
                                                        {
                                                            if(j.second <std::pow(0.5*supportAreaKdSearchR,2)) //0.5*supportAreaKdSearchR
                                                            {
                                                                selectFlagV[j.first] = true;
                                                                if(vb0)
                                                                {
                                                                    coverInCenterFlagV0[j.first-start0C] = true;
                                                                }
                                                                else if(vb1)
                                                                {
                                                                    coverInCenterFlagV1[j.first-start1C] = true;
                                                                }

                                                            }
                                                            else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                            {
                                                                if(vb0)
                                                                {
                                                                    cntV0[j.first-start0C]++;
                                                                    belongToTipV0[j.first-start0C].push_back(selfCoverP);

                                                                }
                                                                else if(vb1)
                                                                {
                                                                    cntV1[j.first-start1C]++;
                                                                    belongToTipV1[j.first-start1C].push_back(selfCoverP);

                                                                }
                                                            }
                                                        }
                                                        else
                                                        {
                                                            if(j.second <std::pow(supportAreaKdSearchR,2))
                                                            {
                                                                selectFlagV[j.first] = true;
                                                                if(vb2)
                                                                {
                                                                    if(j.second > std::pow(0.5f*supportAreaKdSearchR,2))//m=3 线上遍历时对自己线上的点的状态设置
                                                                    {
                                                                        belongToTipV2[j.first-start2C].push_back(selfCoverP);
                                                                        cntV2[j.first-start2C]++;
                                                                        //selfCoverPindexV2.push_back(j.first); //本身就是在修复自覆盖找回丢掉的支撑点，不需要再加入 selfCoverPindexV2
                                                                    }
                                                                    else
                                                                    {
                                                                        coverInCenterFlagV2[j.first-start2C] = true;
                                                                    }
                                                                }

                                                            }

                                                        }
                                                    }
                                                    else if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-2))//次层
                                                    {
                                                        if(vb0 ) //最外   过滤0.5
                                                        {
                                                            if(j.second <std::pow(0.5*supportAreaKdSearchR,2)) //0.5
                                                                selectFlagV[j.first] = true;
                                                            else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                            {
                                                                cntV0[j.first-start0C]++;
                                                                belongToTipV0[j.first-start0C].push_back(selfCoverP);

                                                            }
                                                        }
                                                        else
                                                        {
                                                            if(j.second <std::pow(supportAreaKdSearchR,2))
                                                                selectFlagV[j.first] = true;
                                                            if(vb1)
                                                            {
                                                                if(j.second > std::pow(0.5f*supportAreaKdSearchR,2))//m=3 线上遍历时对自己线上的点的状态设置
                                                                {
                                                                    belongToTipV1[j.first-start1C].push_back(selfCoverP);
                                                                    cntV1[j.first-start1C]++;
                                                                    //selfCoverPindexV1.push_back(j.first); //本身就是在修复自覆盖找回丢掉的支撑点，不需要再加入 selfCoverPindexV2
                                                                }
                                                                else
                                                                {
                                                                    coverInCenterFlagV1[j.first-start1C] = true;
                                                                }
                                                            }
                                                        }
                                                    }
                                                    else if((m2==(longNarrowShrinkOffStartEndPIndexV.size()-1)))//最外层
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                            selectFlagV[j.first] = true;
                                                        if(vb0)
                                                        {
                                                            if(j.second > std::pow(0.5f*supportAreaKdSearchR,2))//m=3 线上遍历时对自己线上的点的状态设置
                                                            {
                                                                belongToTipV0[j.first-start0C].push_back(selfCoverP);
                                                                cntV0[j.first-start0C]++;
                                                                //selfCoverPindexV0.push_back(j.first); //本身就是在修复自覆盖找回丢掉的支撑点，不需要再加入 selfCoverPindexV2
                                                            }
                                                            else
                                                            {
                                                                coverInCenterFlagV0[j.first-start0C] = true;
                                                            }
                                                        }
                                                    }
                                                }
                                                else if(j.second <= std::pow(supportAreaKdSearchR,2)) //不在狭长区域，则限定距离 supportAreaKdSearchR
                                                {
                                                    if(j.first >=size3 && j.first < size5)
                                                    {
                                                        selectFlagV[j.first] = true;
                                                    }
                                                    if(j.first >=size5 && j.first < size6)
                                                    {
                                                        selectFlagV[j.first] = true;
                                                    }
                                                }
                                            }
                                        }

                                        else
                                        {

                                        }

                                    }
                                }
                            }
                        }
                        if( m2==(longNarrowShrinkOffStartEndPIndexV.size()-2) )
                        {//对次外层线的补充补点，可能发生在次狭长区域
                            m2 = m2;
                        }
                        if( m2==(longNarrowShrinkOffStartEndPIndexV.size()-1) )
                        { //对最外层线的补充补点，可能发生在次狭长区域
                            m2 = m2;
                        }
                        ///////0.7r 补充支撑点
                        if(  m2==(longNarrowShrinkOffStartEndPIndexV.size()-3) )
                        {
                            while(true)
                            {
                                int trueCnt1 = 0;
                                for(int k1=oneShrinkLineStart;k1<=oneShrinkLineEnd;k1++)
                                {
                                    if(selectFlag09rV[k1])
                                    {
                                        trueCnt1++;
                                        continue;
                                    }
                                    selectFlag09rV[k1] = true;
                                    longNarrowInsideSupportSearchPV.push_back(k1);
                                    //longNarrowInsideSupportSearchBoundaryPV.push_back(k);
                                    Vector centerPTemp;
                                    centerPTemp[0] =pointCloud.pts[k1].x;
                                    centerPTemp[1] = pointCloud.pts[k1].y;
                                    centerPTemp[2] = pointCloud.pts[k1].z;
                                    indexDistances.clear();
                                    kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                    for(auto& j:indexDistances)
                                    {

                                        if(j.first >=startIndex && j.first <=endIndex)
                                        {
                                            bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                                            bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                            bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                            if(vb0 || vb1 || vb2)
                                            {
                                               if(j.second <= std::pow(0.7*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag07rV[j.first] = true;
                                                }
                                               if(j.second <= std::pow(0.8*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag08rV[j.first] = true;
                                                }
                                               if(j.second <= std::pow(0.9*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag09rV[j.first] = true;
                                                }
                                            }

                                        }
                                    }
                                }
                                if(trueCnt1==(oneShrinkLineEnd-oneShrinkLineStart+1))
                                {
                                    break;
                                }
                                if(trueCnt1==0)
                                    break;

                            }
                            while(true)
                            {
                                int trueCnt1 = 0;
                                for(int k1=oneShrinkLineStart;k1<=oneShrinkLineEnd;k1++)
                                {
                                    if(selectFlag08rV[k1])
                                    {
                                        trueCnt1++;
                                        continue;
                                    }
                                    selectFlag08rV[k1] = true;
                                    longNarrowInsideSupportSearchPV.push_back(k1);
                                    //longNarrowInsideSupportSearchBoundaryPV.push_back(k);
                                    Vector centerPTemp;
                                    centerPTemp[0] =pointCloud.pts[k1].x;
                                    centerPTemp[1] = pointCloud.pts[k1].y;
                                    centerPTemp[2] = pointCloud.pts[k1].z;
                                    indexDistances.clear();
                                    kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                    for(auto& j:indexDistances)
                                    {

                                        if(j.first >=startIndex && j.first <=endIndex)
                                        {
                                            bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                                            bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                            bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                            if(vb0 || vb1 || vb2)
                                            {
                                               if(j.second <= std::pow(0.7*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag07rV[j.first] = true;
                                                }
                                               if(j.second <= std::pow(0.8*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag08rV[j.first] = true;
                                                }
                                               if(j.second <= std::pow(0.9*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag09rV[j.first] = true;
                                                }
                                            }

                                        }
                                    }
                                }
                                if(trueCnt1==(oneShrinkLineEnd-oneShrinkLineStart+1))
                                {
                                    break;
                                }
                                if(trueCnt1==0)
                                    break;

                            }
                            while(true)
                            {
                                int trueCnt1 = 0;
                                for(int k1=oneShrinkLineStart;k1<=oneShrinkLineEnd;k1++)
                                {
                                    if(selectFlag07rV[k1])
                                    {
                                        trueCnt1++;
                                        continue;
                                    }
                                    selectFlag07rV[k1] = true;
                                    longNarrowInsideSupportSearchPV.push_back(k1);
                                    //longNarrowInsideSupportSearchBoundaryPV.push_back(k);
                                    Vector centerPTemp;
                                    centerPTemp[0] =pointCloud.pts[k1].x;
                                    centerPTemp[1] = pointCloud.pts[k1].y;
                                    centerPTemp[2] = pointCloud.pts[k1].z;
                                    indexDistances.clear();
                                    kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                    for(auto& j:indexDistances)
                                    {

                                        if(j.first >=startIndex && j.first <=endIndex)
                                        {
                                            bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                                            bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                            bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                            if(vb0 || vb1 || vb2)
                                            {
                                               if(j.second <= std::pow(0.7*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag07rV[j.first] = true;
                                                }
                                               if(j.second <= std::pow(0.8*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag08rV[j.first] = true;
                                                }
                                               if(j.second <= std::pow(0.9*supportAreaKdSearchR,2))
                                                {
                                                    selectFlag09rV[j.first] = true;
                                                }
                                            }

                                        }
                                    }
                                }
                                if(trueCnt1==(oneShrinkLineEnd-oneShrinkLineStart+1))
                                {
                                    break;
                                }
                                if(trueCnt1==0)
                                    break;

                            }

                        }


                    }

                }
            }

        }

        if(t==size5)
        {

        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float rSpR = 0.f;
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            //borderOffset = shrinkPIndex2OffsetMap[t];
            //borderOffset = 0;///""""
             rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq =rSpR*rSpR;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            //borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            rSpR = borderOffset*0.5+0.2f; // +0.2f;    innerPToBoundayDisScale2* boundarAanchDis;
            rSq = rSpR*rSpR; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSpR = scale2*boundarAanchDis;
            rSq = rSpR*rSpR;
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        {
            rSpR = lowestAreaKdSearchR;
            rSq = rSpR*rSpR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }
        if(t>=size5 && t<size6)
        {
            rSpR = boundarAanchDis;
             rSq = rSpR*rSpR;
        }
        if(t>=size6 && t<sizeLongNarrowShrink)
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0)
        {

        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            for(auto& j:indexDistances)
            {
                if(j.first<size0 || (j.first>=size2 && j.first<size3)  || (j.first>=size5 && j.first<size6) ||  (j.first>=size6 && j.first<sizeLongNarrowShrink)) //不去影响这三类偏置线上的点，当前偏置线shrinkPreBoundarySupportTipVec 可以过滤；邻近点
                    continue; //|| (j.first>=size2 && j.first<size3) 不影响内部偏置线 boundarySupportTipVec
                selectFlagV[j.first] = true;

            }
        }
        else if(t>=size1 && t<size2) //必须有这种区间，可以什么也不做
        {
            //remainSupportTipIndexV.push_back(t);
            selectFlagV[t] = true;
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {

                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //内偏置线周围点的过滤，注意尖角形态偏置缩进时，内偏置外仍旧会在尖角附近有支撑，这类支撑点按照狭长区域逻辑处理，此处能保证内偏置线外围一定距离不会有支撑
                    if( j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    { //这个球体范围内不能影响到 狭长区域，否则会出逻辑错误？？？？
                        selectFlagV[j.first] = true;

                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //内侧边缘线上的点保持锚点间距过滤
                }
            }
        }
        else if(t>=size3 && t<size5)
        {
            if(selectFlagV[t])
                continue;
            float rsqTemp = borderOffset*borderOffset;
            kdtree.radiusSearch(centerP,rsqTemp,indexDistances); //偏置范围内存在 狭长边缘点，则属于 狭长区域内部的点，不排除存在狭长区域附近外围点，如何避免这类情况？？？
            bool isInAroundLongNarrowArea = false;
             for(auto& j:indexDistances)
             {
                 if(j.first >= size5)
                 {
                     isInAroundLongNarrowArea = true;
                     break;
                 }
             }
             if(false && isInAroundLongNarrowArea)
             {
                 // pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z
                 TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[t].x*kScale),static_cast<long long>(pointCloud.pts[t].y*kScale) );
                 bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                 if( isInLongNarrowArea) // 可能狭长区域周边是被扩张过滤的,有被扩张过滤的采样点，这类点也会进入这个判断。
                {
                     //longNarrowInsideSupportSearchPV.push_back(t);
                 }
                 else
                 {
                     bool isInNormalArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                     if(isInNormalArea)
                     {
                         remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点
                     }
                     else //被扩张过滤的区域
                     {
                         selectFlagV[t] = true;
                         continue;
                     }


                 }
             }
             else
             {
                 remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点，可能在扩张过滤区域，可能在 normalArea

             }

                 indexDistances.clear();
                 kdtree.radiusSearch(centerP,rSq,indexDistances);
                 for(auto& j:indexDistances)
                 {
                     if(j.first >= size5) //保留 allLongNarrowSupportTipVec 边缘线, 如果这样做的话， R_E_R_F-01 模型的 allLongNarrowSupportTipVec 存在 十万多个点，会影响后期 combineAllAreaTip 的效率
                     {
                         selectFlagV[j.first] = true; //简单处理
                     }
                     else
                     {
                         selectFlagV[j.first] = true; //当遍历到狭长区域内部的采样点时，会半径范围过滤周边的所有点，包括 allLongNarrowSupportTipVec 中的点

                     }
                 }


        }
        else  if(t>=size5 && t<size6)// 最后对狭长区域找回支撑点，找狭长区域内部的点。
        {
            selectFlagV[t] = true;
            /*

            if(selectFlagV[t]) //被周围支撑区域内部的点过滤的  边缘点，这种边缘点也不考虑
                continue;
             //rSq = 0.2f*0.2f;
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances); //狭长区域边缘点
            longNarrowSupportTipIndexAddV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
            }
            */


        }
        else
        {
            selectFlagV[t] = true;
        }

    }

    for(auto& supportTipIndex:longNarrowInsideSupportSearchPV)
    {
        //continue;
        SupportTip p;
         if(supportTipIndex>=size3 && supportTipIndex < size4)
         {
             p = lowestFaceSamplingPointV[supportTipIndex-size3];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex>=size4 && supportTipIndex < size5)
         {
             p = supportFaceSamplingPointV[supportTipIndex-size4];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex >=size6)
         {
             p = longNarrowAllShrinkOffsetSupportTipVec[supportTipIndex-size6];
             areaFliterTipOut.push_back(p);
         }

         OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );
         OpenMesh::Vec3d testP14( -18.0082,   -1.44359,   25.254    );
         OpenMesh::Vec3d centerPTemp(pointCloud.pts[supportTipIndex].x,pointCloud.pts[supportTipIndex].y,pointCloud.pts[supportTipIndex].z);
          float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
          float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
         if(disTest13 < 1e-3 || disTest14 < 1e-3)
             disTest13 = disTest13;


    }
    for(auto& supportTipIndex:longNarrowSupportTipIndexAddV)
    {
        continue;
        SupportTip p;
         if(supportTipIndex>=size5 && supportTipIndex < size6) //外边缘，且缩进导致丢失的狭长区域边缘补充添加支撑，实在是狭长区域内部无法加上支撑，太窄了
         {
             p = allLongNarrowSupportTipVec[supportTipIndex-size5];
             areaFliterTipOut.push_back(p); //"""""  与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }

   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
       //continue;
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
       else if(supportTipIndex < (size6))
       {
           p = allLongNarrowSupportTipVec[supportTipIndex-(size5)];
       }
       /*
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),supportTipIndex) != noDivedLongNarrowAreaIndexV.end())
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内
        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }
        */

       TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
       bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
       if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进仍旧没有消失，这种区域有内外边缘，扩张过滤的那块区域中也可能有采样点作为支撑点，所以需要判断是否落在多边形区域内。
       {
          // areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
       }
       else
       {
         isInArea = isInArea;
       }
       // areaFliterTipOut.push_back(p); //做过扩张过滤的区域，整个支撑区域有采样点，扩张后剩余的区域假定没能做缩进，那么会被当做狭长区域对待，这种区域采样到的支撑点要么在内部，要么在边缘，所以不用再像之前老版本那样判断支撑点是否落在多边形范围内
    }

    return true;
}

bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew9(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec; //用于外层边缘偏置过滤周边点
    std::vector<SupportTip> shrinkPreBoundarySupportTipCopyVec; //用于狭长区域内部完成采样后，有些狭长区域内部没有插值点，所以需要补充采样狭长区域边缘上的点。
    std::vector<SupportTip> allLongNarrowSupportTipVec;
    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec; //用于找狭长区域边缘，目前的逻辑中 noDivideOffsetBoundarySupportTipVec 就是shrinkPreBoundarySupportTipVec的一个副本
    std::map<int,float> shrinkPIndex2OffsetMap;
    std::vector<std::pair<int,int>> longNarrowStartEndPIndexV;
    std::vector<std::vector<std::vector<SupportTip>> > longNarrowShrinkVGroup; //很多组，一组有20种偏置方式，一个偏置方式是std::vector<SupportTip>
    for(auto& ele:classifyContoursSupportTipPreAfterVec)//ele 是一个连通的子区域
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink) //发生缩进的
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<7>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            //std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<1>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));

        }
        std::vector<std::vector<SupportTip>>& longNarrowSupportTipVec = std::get<6>(ele); // std::vector<SupportTip> 是一个区域的所有边缘线点，边缘线可能有多条，都存放在在同一个vector中
        for(auto& vTemp: longNarrowSupportTipVec)
        {
            if(vTemp.size()>0)
            {
                std::copy(vTemp.begin(),vTemp.end(),std::back_inserter(allLongNarrowSupportTipVec));
                longNarrowStartEndPIndexV.emplace_back(allLongNarrowSupportTipVec.size()-vTemp.size(), allLongNarrowSupportTipVec.size()-1);
            }

        }

        std::vector<std::vector<std::vector<SupportTip>> >& oneLongNarrowShrinkVGroup = std::get<8>(ele);
        std::copy(oneLongNarrowShrinkVGroup.begin(),oneLongNarrowShrinkVGroup.end(),std::back_inserter(longNarrowShrinkVGroup ));

    }
    for(auto& oneGroup: longNarrowShrinkVGroup) //每条偏置线内部从低到高排序
    {
        for(auto& oneOffsetV: oneGroup)
        {
            std::sort(oneOffsetV.begin(),oneOffsetV.end(),[&](SupportTip& ele1,SupportTip& ele2){
                return ele1.point[2] < ele2.point[2];
            });
        }
    }

    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;



    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });



    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    for_each(allLongNarrowSupportTipVec.begin(),allLongNarrowSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    int longNarrowShrinkPSize = 0;
    std::vector<std::vector<std::pair<int,int>>> longNarrowShrinkOffStartEndPIndexVGroup;
    std::vector<std::pair<int,int>> longNarrowStartEndPIndexGroup;
    std::vector<SupportTip> longNarrowAllShrinkOffsetSupportTipVec;
    for(auto& oneGroup: longNarrowShrinkVGroup) //每条偏置线内部从低到高排序
    {
        int preSize = longNarrowShrinkPSize;
        std::vector<std::pair<int,int>> longNarrowShrinkOffStartEndPIndexV;
        for(int m=oneGroup.size()-1; m>=0;m--) //对于同一组线，从最内层开始逐级加入
        {
            int oneGroupPreSize = longNarrowShrinkPSize;
            std::vector<SupportTip>& paths = oneGroup[m];
            for_each(paths.begin(),paths.end(),[&](const SupportTip& p){
                KdTree::Point kdp ;
                kdp.x = p.point[0];
                kdp.y = p.point[1];
                kdp.z = p.point[2];
                pointCloud.pts.push_back(kdp);
            });
            longNarrowShrinkPSize += paths.size();
            std::copy(paths.begin(),paths.end(),std::back_inserter(longNarrowAllShrinkOffsetSupportTipVec));
            if(longNarrowShrinkPSize > oneGroupPreSize) //添加了元素，如果是第一次添加则时中心线
            {
                longNarrowShrinkOffStartEndPIndexV.emplace_back(oneGroupPreSize, longNarrowShrinkPSize-1);
            }

        }
        if(longNarrowShrinkPSize > preSize)
        {
            longNarrowShrinkOffStartEndPIndexVGroup.push_back(std::move(longNarrowShrinkOffStartEndPIndexV));
            longNarrowStartEndPIndexGroup.emplace_back(preSize, longNarrowShrinkPSize-1);
        }
    }


    kdtree.buildIndex(pointCloud);



    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();
    int size4 = size3 +lowestFaceSamplingPointV.size();
    int size5 = size4+supportFaceSamplingPointV.size();
    int size6 = size5+ allLongNarrowSupportTipVec.size(); //allLongNarrowSupportTipVec 这个点不再处理，因为longNarrowShrinkPSize里面已经包含狭长线作为最外层线

    int sizeLongNarrowShrink = size6+longNarrowShrinkPSize;





    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<bool> selectFlagChildV(pointCloud.pts.size(),false);
    std::vector<bool> longNarrowAroundPflagV(pointCloud.pts.size(),true);
    std::vector<std::vector<int>> longNarrowAroundPIndexVV;
    longNarrowAroundPIndexVV.resize(3);


    std::vector<int> remainSupportTipIndexV;
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> longNarrowSupportTipIndexAddV; //从狭长区域边缘补充增加的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV; //狭长区域边缘上的所有点的集合，通过这个边缘去过滤附近的采样点

    std::vector<int> noDivedLongNarrowAreaIndexV; //这其中可能会包含一些狭长区域附近靠的很近的非狭长区域的点，但没关系，因为这样的点本身也会被属于它自身的边缘线过滤掉，不会纳入采样得到的支撑点，所以不形象noDivedLongNarrowAreaIndexV作为狭长区域集合的使用

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    bool isStartLongNarrowLine = false;
    std::vector<int> oneLongNarrowLine;
    std::vector<std::vector<int>> longNarrowLineVec;
    std::map<int,int> longNarrowPIndex2LineIndexMap;
    std::vector<int> longNarrowInsideSupportSearchPV;
    std::vector<int> longNarrowInsideSupportSearchBoundaryPV;
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( -18.0082,   -1.44359,   25.254    ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;

        if(t==size1)
        {
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
            }

        }

        if(t==size3 ) //狭长区域过滤周围 0.2 偏置距离的点
        {
            float inKdRDisScale = 1.3f; // 1.0f; //0.7f; 用于判断一个点落在kd球体范围内的计数半径的放大比例
            float searchRScale = 1.5f;
            float influenceAroundBoundaryRScale = 1.0; //外层的一条线对更外层的线的影响半径
            std::vector<int> cntV0;
            std::vector<int> cntV1;
            std::vector<int> cntV2;
            std::vector<QVector3D> pointInLongNarrowAreaVec;
            std::vector<QVector3D> pointOutsideLongNarrowAreaVec;
            //找回狭长区域及其周边附近的点，按照一个个区域单独处理，防止区域之间的干扰，
            //对每个区域中的每个点判断是否落在狭长区域内，落内部则作为支撑点，并过滤附近点。附近点过滤时需要过滤该区域的狭长边缘点。
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;

            for(int m=0;m<longNarrowStartEndPIndexGroup.size();m++)//一组一组遍历，先找出一组中的最内层线的中心点开始采样支撑点
            {

                auto& oneLongNarrowAreaEle = longNarrowStartEndPIndexGroup[m];
                int startIndex = oneLongNarrowAreaEle.first+size6;
                int endIndex = oneLongNarrowAreaEle.second+size6;
                 auto& longNarrowShrinkOffStartEndPIndexV = longNarrowShrinkOffStartEndPIndexVGroup[m];
                std::vector<int> areaAoundPV;
                int start0C = -1; //最外层
                int end0C = -1;
                int start1C = -1; //次外层
                int end1C = -1;
                int start2C = -1;// 次次外层
                int end2C = -1;

                if(longNarrowShrinkOffStartEndPIndexV.size()>=3) //最外层三条线的支撑点去除，最外层也就是间距0.2
                {
                    start0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first+size6;
                    end0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second+size6;
                    start1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].first+size6;
                    end1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].second+size6;
                    start2C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].first+size6;
                    end2C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].second+size6;
                    cntV0.resize(end0C-start0C+1,0); //最外层
                    cntV1.resize(end1C-start1C+1,0);
                    cntV2.resize(end2C-start2C+1,0); //次次外层
                }
                else if(longNarrowShrinkOffStartEndPIndexV.size()==2)
                {
                    start0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first+size6;
                    end0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second+size6;
                    start1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].first+size6;
                    end1C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].second+size6;
                    cntV0.resize(end0C-start0C+1,0);
                    cntV1.resize(end1C-start1C+1,0);
                }
                else if(longNarrowShrinkOffStartEndPIndexV.size()==1)
                {
                    start0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first+size6;
                    end0C = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second+size6;
                    cntV0.resize(end0C-start0C+1,0);
                }

                //检测狭长区域中的次狭长区域，次狭长区域中如果一个点被周围kd球体覆盖次数为0，那么这种次狭长区域也就需要加支撑。
                if(longNarrowShrinkOffStartEndPIndexV.size()>=3) //遍历后 selectFlagChildV[]为 false 的点属于次狭长区域的点
                {
                    //m=3 次次层边缘线上会加支撑，所以用 次次层去过滤 最外层和次层，过滤剩下的区域就是狭长区域中的 次狭长区域。
                    auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3]; //m==3 次次层边缘线
                    int oneShrinkLineCloundStart = ShrinkOffStartEndPIndex.first+size6;
                    int oneShrinkLineCloundEnd = ShrinkOffStartEndPIndex.second+size6;
                    int shrinkLineSize = oneShrinkLineCloundEnd - oneShrinkLineCloundStart +1;
                    for(int k=oneShrinkLineCloundStart;k<=oneShrinkLineCloundEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                    {
                        if(selectFlagChildV[k])
                        {
                            continue;
                        }
                        else
                        {

                            selectFlagChildV[k] = true;
                            Vector centerPTemp;
                            centerPTemp[0] =pointCloud.pts[k].x;
                            centerPTemp[1] = pointCloud.pts[k].y;
                            centerPTemp[2] = pointCloud.pts[k].z;
                            indexDistances.clear();
                            kdtree.radiusSearch(centerPTemp,0.5*0.5*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances); //搜索半径需要保证能覆盖到最外层，次次外层附近的点，这三条线间距最大的是 0.2间距，但次次层线的支撑覆盖范围是 0.5r,超出这个间距的外层点则视为 次狭长区域
                            for(auto& j:indexDistances)
                            {
                                if(j.first>=start0C && j.first <=end0C)
                                    selectFlagChildV[k] = true;
                                else if(j.first>=start1C && j.first <=end1C)
                                    selectFlagChildV[k] = true;
                                else if(j.first>=start2C && j.first <=end2C)
                                    selectFlagChildV[k] = true;
                            }

                        }
                    }
                }

                //寻找中心线的中心，并计算距离中心最近的点a，以该点开始做采样支撑点，这样就会尽量从狭长区域接近中心的地方开始做支撑

                auto&  oneLongNarrowCenterLineEle = longNarrowShrinkOffStartEndPIndexV[0]; // 中心线优先加入，位于0 序号
                KdTree::Point avgPoint= {0,0,0};
                for(int centerLineStartIndex=oneLongNarrowCenterLineEle.first;centerLineStartIndex<=oneLongNarrowCenterLineEle.second;centerLineStartIndex++)
                {
                    avgPoint.x += pointCloud.pts[centerLineStartIndex+size6].x;
                    avgPoint.y += pointCloud.pts[centerLineStartIndex+size6].y;
                    avgPoint.z += pointCloud.pts[centerLineStartIndex+size6].z;
                }
                int centerLineSize = oneLongNarrowCenterLineEle.second -oneLongNarrowCenterLineEle.first +1;
                avgPoint.x /= centerLineSize;
                avgPoint.y /= centerLineSize;
                avgPoint.z /= centerLineSize;
                OpenMesh::Vec3d centerPTemp(avgPoint.x,avgPoint.y,avgPoint.z);
                float searchDis = std::numeric_limits<float>::max();
                int searchPIndex = -1;
                for(int centerLineStartIndex=oneLongNarrowCenterLineEle.first;centerLineStartIndex<=oneLongNarrowCenterLineEle.second;centerLineStartIndex++)
                {
                    OpenMesh::Vec3d PTemp(pointCloud.pts[centerLineStartIndex+size6].x,pointCloud.pts[centerLineStartIndex+size6].y,pointCloud.pts[centerLineStartIndex+size6].z);
                     float disTemp = Math3DHelper::distance( PTemp ,centerPTemp);
                     if(disTemp<searchDis)
                     {
                         searchDis = disTemp;
                         searchPIndex = centerLineStartIndex+size6;
                     }
                }
                selectFlagV[searchPIndex] = true;
                longNarrowInsideSupportSearchPV.push_back(searchPIndex);//searchPIndex 当前组的最内层的线的中心点



                Vector searchPTemp;
                searchPTemp[0] =pointCloud.pts[searchPIndex].x;
                searchPTemp[1] = pointCloud.pts[searchPIndex].y;
                searchPTemp[2] = pointCloud.pts[searchPIndex].z;
                indexDistances.clear();

                kdtree.radiusSearch(searchPTemp,searchRScale*supportAreaKdSearchR*searchRScale*supportAreaKdSearchR,indexDistances);

                for(auto& j:indexDistances) //注意中心点可能直接就落在外层三层线上???需要优化这种情况
                {

                    if(j.first >=startIndex && j.first <=endIndex)
                    {
                        bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                        bool vb1 = (j.first>=start1C&&j.first<=end1C);
                        bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                        if(0==(longNarrowShrinkOffStartEndPIndexV.size()-3)) //次次层   最内的线刚好是 次次层
                        {
                            if(vb0 || vb1) //最外 和 次外  过滤0.5
                            {
                                if(j.second <std::pow( influenceAroundBoundaryRScale*supportAreaKdSearchR,2))
                                    selectFlagV[j.first] = true;
                                else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                {
                                    if(vb0)
                                        cntV0[j.first-start0C]++;
                                    else if(vb1)
                                        cntV1[j.first-start1C]++;
                                }
                            }
                            else
                            {
                                if(j.second <std::pow(supportAreaKdSearchR,2))
                                    selectFlagV[j.first] = true;
                            }
                        }
                        else if(0==(longNarrowShrinkOffStartEndPIndexV.size()-2))//次层
                        {
                            if(vb0 ) //最外   过滤0.5
                            {
                                if(j.second <std::pow(influenceAroundBoundaryRScale*supportAreaKdSearchR,2))
                                    selectFlagV[j.first] = true;
                                else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                {
                                    cntV0[j.first-start0C]++;

                                }
                            }
                            else
                            {
                                if(j.second <std::pow(supportAreaKdSearchR,2))
                                    selectFlagV[j.first] = true;
                            }
                        }
                        else if((0==(longNarrowShrinkOffStartEndPIndexV.size()-1)))//最外层
                        {
                            if(j.second <std::pow(supportAreaKdSearchR,2))
                                selectFlagV[j.first] = true;
                        }
                        else //最内一条线在  内层区域
                        {
                            if( vb0 || vb1 || vb2 )//边缘线上的点
                            {
                                if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                    selectFlagV[j.first] = true;
                                else if(j.second < std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                {
                                    if(vb0)
                                        cntV0[j.first-start0C]++;
                                    else if(vb1)
                                        cntV1[j.first-start1C]++;
                                    else if(vb2)
                                        cntV2[j.first-start2C]++;

                                }
                            }
                             else if(j.second < std::pow(supportAreaKdSearchR,2))//非边缘线上的点
                            {
                                selectFlagV[j.first] = true;
                            }
                        }
                    }
                    else if(j.second <= std::pow(supportAreaKdSearchR,2)) //不在狭长区域，则限定距离 supportAreaKdSearchR
                    {
                        if(j.first >=size3 && j.first < size5)
                        {
                            selectFlagV[j.first] = true;
                        }
                        if(j.first >=size5 && j.first < size6)
                        {
                            selectFlagV[j.first] = true;
                        }
                    }
                }


                if(longNarrowShrinkOffStartEndPIndexV.size()>3)//外层三层认为是边缘，三层以内的作为内层
                {
                    for(int m2=0; m2<(longNarrowShrinkOffStartEndPIndexV.size()-3);m2++) //一条条线遍历，从内层遍历到外层 第三条线
                    {
                        auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[m2];
                        int oneShrinkLineCloundStart = ShrinkOffStartEndPIndex.first+size6;
                        int oneShrinkLineCloundEnd = ShrinkOffStartEndPIndex.second+size6;
                        int shrinkLineSize = oneShrinkLineCloundEnd - oneShrinkLineCloundStart +1;
                        bool isNeedExpandFilter = false;

                        while (true) {
                            int trueCnt = 0;
                            for(int k=oneShrinkLineCloundStart;k<=oneShrinkLineCloundEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                            {
                                if(selectFlagV[k])
                                {
                                    trueCnt++;
                                    continue;
                                }
                                else
                                {
                                    if(selectFlagV[(k-oneShrinkLineCloundStart+1)%shrinkLineSize+oneShrinkLineCloundStart])//下一个点是true，当前点是false，那么当前点可以采样为支撑点
                                    {
                                        selectFlagV[k] = true;
                                        longNarrowInsideSupportSearchPV.push_back(k);
                                        Vector centerPTemp;
                                        centerPTemp[0] =pointCloud.pts[k].x;
                                        centerPTemp[1] = pointCloud.pts[k].y;
                                        centerPTemp[2] = pointCloud.pts[k].z;
                                        indexDistances.clear();
                                        kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                        for(auto& j:indexDistances)
                                        {
                                            if(j.first >=startIndex && j.first <=endIndex) //狭长区域
                                            {
                                                bool vb0 =(j.first>=start0C&&j.first<=end0C);
                                                bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                                bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                                if( vb0 || vb1 || vb2 )//边缘线上的点
                                                {
                                                    if(j.second <std::pow(0.5*supportAreaKdSearchR,2))
                                                        selectFlagV[j.first] = true;
                                                    else if(j.second < std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                    {
                                                        if(vb0)
                                                            cntV0[j.first-start0C]++;
                                                        else if(vb1)
                                                            cntV1[j.first-start1C]++;
                                                        else if(vb2)
                                                            cntV2[j.first-start2C]++;

                                                    }
                                                }
                                                 else if(j.second < std::pow(supportAreaKdSearchR,2))//狭长区域非边缘线上的点
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                            }
                                            else if(j.second <= std::pow(supportAreaKdSearchR,2)) //不在狭长区域，则限定距离 supportAreaKdSearchR
                                            {
                                                if(j.first >=size3 && j.first < size5)
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                                if(j.first >=size5 && j.first < size6)
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                            if(trueCnt == shrinkLineSize) //遍历下一条线
                                break;
                            if(trueCnt == 0) //这种情况确实发生了，需要考虑原因？？？？
                                break;
                        }

                    }

                }
                //开始处理外层边缘线
                if(longNarrowShrinkOffStartEndPIndexV.size()>3) //处理外层三层边缘
                {
                    for(int m2=(longNarrowShrinkOffStartEndPIndexV.size()-3); m2<(longNarrowShrinkOffStartEndPIndexV.size());m2++) //一条条线遍历，从内层遍历到外层 第三条线
                    {
                        auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[m2];
                        int oneShrinkLineStart = ShrinkOffStartEndPIndex.first+size6;
                        int oneShrinkLineEnd = ShrinkOffStartEndPIndex.second+size6;
                        int shrinkLineSize = oneShrinkLineEnd - oneShrinkLineStart +1;
                        bool isNeedExpandFilter = false;

                        while (true) {
                            int trueCnt = 0;
                            for(int k=oneShrinkLineStart;k<=oneShrinkLineEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                            {
                                if(selectFlagV[k])
                                {
                                    trueCnt++;
                                    continue;
                                }
                                else
                                {
                                    if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-3))
                                    {
                                        if(cntV2[k-start2C] > 1) //两端已经有支撑点，所以是中间段的点
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                    }
                                    else if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-2))
                                    {
                                        if(!selectFlagChildV[k]) //非次狭长区域，则直接忽略，以m=3 线上为终止线
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                        else if(cntV1[k-start1C] > 1)
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                    }
                                    else if((m2==(longNarrowShrinkOffStartEndPIndexV.size()-1)))
                                    {
                                        if(!selectFlagChildV[k]) //非次狭长区域，则直接忽略，以m=3 线上为终止线
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                        else if(cntV0[k-start0C] > 1)
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                    }
                                    if(selectFlagV[(k-oneShrinkLineStart+1)%shrinkLineSize+oneShrinkLineStart])//下一个点是true，当前点是false，那么当前点可以采样为支撑点
                                    {
                                        selectFlagV[k] = true;
                                        longNarrowInsideSupportSearchPV.push_back(k);
                                        Vector centerPTemp;
                                        centerPTemp[0] =pointCloud.pts[k].x;
                                        centerPTemp[1] = pointCloud.pts[k].y;
                                        centerPTemp[2] = pointCloud.pts[k].z;
                                        indexDistances.clear();
                                        kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                        for(auto& j:indexDistances)
                                        {

                                            if(j.first >=startIndex && j.first <=endIndex)
                                            {
                                                bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                                                bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                                bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                                if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-3)) //次次层
                                                {
                                                    if(vb0 || vb1) //最外 和 次外  过滤0.5
                                                    {
                                                        if(j.second <std::pow(influenceAroundBoundaryRScale*supportAreaKdSearchR,2)) //0.5*supportAreaKdSearchR
                                                            selectFlagV[j.first] = true;
                                                        else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            if(vb0)
                                                                cntV0[j.first-start0C]++;
                                                            else if(vb1)
                                                                cntV1[j.first-start1C]++;
                                                        }
                                                    }
                                                    else
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                            selectFlagV[j.first] = true;
                                                    }
                                                }
                                                else if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-2))//次层
                                                {
                                                    if(vb0 ) //最外   过滤0.5
                                                    {
                                                        if(j.second <std::pow(influenceAroundBoundaryRScale*supportAreaKdSearchR,2)) //0.5
                                                            selectFlagV[j.first] = true;
                                                        else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            cntV0[j.first-start0C]++;

                                                        }
                                                    }
                                                    else
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                            selectFlagV[j.first] = true;
                                                    }
                                                }
                                                else if((m2==(longNarrowShrinkOffStartEndPIndexV.size()-1)))//最外层
                                                {
                                                    if(j.second <std::pow(supportAreaKdSearchR,2))
                                                        selectFlagV[j.first] = true;
                                                }
                                            }
                                            else if(j.second <= std::pow(supportAreaKdSearchR,2)) //不在狭长区域，则限定距离 supportAreaKdSearchR
                                            {
                                                if(j.first >=size3 && j.first < size5)
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                                if(j.first >=size5 && j.first < size6)
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                            }

                                        }
                                    }
                                }
                            }
                            if(trueCnt == shrinkLineSize) //遍历下一条线
                                break;
                            if(trueCnt == 0) //这种情况确实发生了，需要考虑原因？？？？
                                break;
                        }

                    }

                }
                else
                { //总共不到三层内缩线的情况
                    for(int m2=(longNarrowShrinkOffStartEndPIndexV.size()-3); m2<(longNarrowShrinkOffStartEndPIndexV.size());m2++) //一条条线遍历，从内层遍历到外层 第三条线
                    {
                        if(m2 < 0)
                            continue;
                        auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[m2];
                        int oneShrinkLineStart = ShrinkOffStartEndPIndex.first+size6;
                        int oneShrinkLineEnd = ShrinkOffStartEndPIndex.second+size6;
                        int shrinkLineSize = oneShrinkLineEnd - oneShrinkLineStart +1;
                        bool isNeedExpandFilter = false;

                        while (true) {
                            int trueCnt = 0;
                            for(int k=oneShrinkLineStart;k<=oneShrinkLineEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                            {
                                if(selectFlagV[k])
                                {
                                    trueCnt++;
                                    continue;
                                }
                                else
                                {
                                    if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-3))
                                    {
                                        if(cntV2[k-start2C] > 1) //两端已经有支撑点，所以是中间段的点
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                    }
                                    else if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-2))
                                    {
                                        if(cntV1[k-start1C] > 1)
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                    }
                                    else if((m2==(longNarrowShrinkOffStartEndPIndexV.size()-1)))
                                    {
                                        if(cntV0[k-start0C] > 1)
                                        {
                                            selectFlagV[k] = true;
                                            continue;
                                        }
                                    }
                                    if(selectFlagV[(k-oneShrinkLineStart+1)%shrinkLineSize+oneShrinkLineStart])//下一个点是true，当前点是false，那么当前点可以采样为支撑点
                                    {
                                        selectFlagV[k] = true;
                                        longNarrowInsideSupportSearchPV.push_back(k);
                                        Vector centerPTemp;
                                        centerPTemp[0] =pointCloud.pts[k].x;
                                        centerPTemp[1] = pointCloud.pts[k].y;
                                        centerPTemp[2] = pointCloud.pts[k].z;
                                        indexDistances.clear();
                                        kdtree.radiusSearch(centerPTemp,searchRScale*searchRScale*supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                        for(auto& j:indexDistances)
                                        {
                                            if(j.first >=startIndex && j.first <=endIndex)
                                            {
                                                bool vb0 =(j.first>=start0C&&j.first<=end0C); //最外层
                                                bool vb1 = (j.first>=start1C&&j.first<=end1C);
                                                bool vb2 = (j.first>=start2C&&j.first<=end2C) ;
                                                if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-3)) //次次层
                                                {
                                                    if(vb0 || vb1) //最外 和 次外  过滤0.5
                                                    {
                                                        if(j.second <std::pow(influenceAroundBoundaryRScale*supportAreaKdSearchR,2))//1.0
                                                            selectFlagV[j.first] = true;
                                                        else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            if(vb0)
                                                                cntV0[j.first-start0C]++;
                                                            else if(vb1)
                                                                cntV1[j.first-start1C]++;
                                                        }
                                                    }
                                                    else
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                            selectFlagV[j.first] = true;
                                                    }
                                                }
                                                else if(m2==(longNarrowShrinkOffStartEndPIndexV.size()-2))//次层
                                                {
                                                    if(vb0 ) //最外   过滤0.5
                                                    {
                                                        if(j.second <std::pow(influenceAroundBoundaryRScale*supportAreaKdSearchR,2)) //0.5
                                                            selectFlagV[j.first] = true;
                                                        else if(j.second <std::pow(inKdRDisScale*supportAreaKdSearchR,2))
                                                        {
                                                            cntV0[j.first-start0C]++;

                                                        }
                                                    }
                                                    else
                                                    {
                                                        if(j.second <std::pow(supportAreaKdSearchR,2))
                                                            selectFlagV[j.first] = true;
                                                    }
                                                }
                                                else if((m2==(longNarrowShrinkOffStartEndPIndexV.size()-1)))//最外层
                                                {
                                                    if(j.second <std::pow(supportAreaKdSearchR,2))
                                                        selectFlagV[j.first] = true;
                                                }
                                            }
                                            else if(j.second <= std::pow(supportAreaKdSearchR,2))
                                            {
                                                if(j.first >=size3 && j.first < size5)
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                                if(j.first >=size5 && j.first < size6)
                                                {
                                                    selectFlagV[j.first] = true;
                                                }
                                            }

                                        }
                                    }
                                }
                            }
                            if(trueCnt == shrinkLineSize) //遍历下一条线
                                break;
                            if(trueCnt == 0) //这种情况确实发生了，需要考虑原因？？？？
                                break;
                        }

                    }

                }
            }

        }

        if(t==size5)
        {

        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float rSpR = 0.f;
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            //borderOffset = shrinkPIndex2OffsetMap[t];
            //borderOffset = 0;///""""
             rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq =rSpR*rSpR;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            //borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            rSpR = borderOffset*0.5+0.2f; // +0.2f;    innerPToBoundayDisScale2* boundarAanchDis;
            rSq = rSpR*rSpR; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSpR = scale2*boundarAanchDis;
            rSq = rSpR*rSpR;
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        {
            rSpR = lowestAreaKdSearchR;
            rSq = rSpR*rSpR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }
        if(t>=size5 && t<size6)
        {
            rSpR = boundarAanchDis;
             rSq = rSpR*rSpR;
        }
        if(t>=size6 && t<sizeLongNarrowShrink)
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0)
        {

        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            for(auto& j:indexDistances)
            {
                if(j.first<size0 || (j.first>=size2 && j.first<size3)  || (j.first>=size5 && j.first<size6) ||  (j.first>=size6 && j.first<sizeLongNarrowShrink)) //不去影响这三类偏置线上的点，当前偏置线shrinkPreBoundarySupportTipVec 可以过滤；邻近点
                    continue; //|| (j.first>=size2 && j.first<size3) 不影响内部偏置线 boundarySupportTipVec
                selectFlagV[j.first] = true;

            }
        }
        else if(t>=size1 && t<size2) //必须有这种区间，可以什么也不做
        {
            //remainSupportTipIndexV.push_back(t);
            selectFlagV[t] = true;
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {

                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //内偏置线周围点的过滤，注意尖角形态偏置缩进时，内偏置外仍旧会在尖角附近有支撑，这类支撑点按照狭长区域逻辑处理，此处能保证内偏置线外围一定距离不会有支撑
                    if( j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    { //这个球体范围内不能影响到 狭长区域，否则会出逻辑错误？？？？
                        selectFlagV[j.first] = true;

                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //内侧边缘线上的点保持锚点间距过滤
                }
            }
        }
        else if(t>=size3 && t<size5)
        {
            if(selectFlagV[t])
                continue;
            float rsqTemp = borderOffset*borderOffset;
            kdtree.radiusSearch(centerP,rsqTemp,indexDistances); //偏置范围内存在 狭长边缘点，则属于 狭长区域内部的点，不排除存在狭长区域附近外围点，如何避免这类情况？？？
            bool isInAroundLongNarrowArea = false;
             for(auto& j:indexDistances)
             {
                 if(j.first >= size5)
                 {
                     isInAroundLongNarrowArea = true;
                     break;
                 }
             }
             if(false && isInAroundLongNarrowArea)
             {
                 // pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z
                 TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[t].x*kScale),static_cast<long long>(pointCloud.pts[t].y*kScale) );
                 bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                 if( isInLongNarrowArea) // 可能狭长区域周边是被扩张过滤的,有被扩张过滤的采样点，这类点也会进入这个判断。
                {
                     //longNarrowInsideSupportSearchPV.push_back(t);
                 }
                 else
                 {
                     bool isInNormalArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                     if(isInNormalArea)
                     {
                         remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点
                     }
                     else //被扩张过滤的区域
                     {
                         selectFlagV[t] = true;
                         continue;
                     }


                 }
             }
             else
             {
                 remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点，可能在扩张过滤区域，可能在 normalArea

             }

                 indexDistances.clear();
                 kdtree.radiusSearch(centerP,rSq,indexDistances);
                 for(auto& j:indexDistances)
                 {
                     if(j.first >= size5) //保留 allLongNarrowSupportTipVec 边缘线, 如果这样做的话， R_E_R_F-01 模型的 allLongNarrowSupportTipVec 存在 十万多个点，会影响后期 combineAllAreaTip 的效率
                     {
                         selectFlagV[j.first] = true; //简单处理
                     }
                     else
                     {
                         selectFlagV[j.first] = true; //当遍历到狭长区域内部的采样点时，会半径范围过滤周边的所有点，包括 allLongNarrowSupportTipVec 中的点

                     }
                 }


        }
        else  if(t>=size5 && t<size6)// 最后对狭长区域找回支撑点，找狭长区域内部的点。
        {
            selectFlagV[t] = true;
            /*

            if(selectFlagV[t]) //被周围支撑区域内部的点过滤的  边缘点，这种边缘点也不考虑
                continue;
             //rSq = 0.2f*0.2f;
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances); //狭长区域边缘点
            longNarrowSupportTipIndexAddV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
            }
            */


        }
        else
        {
            selectFlagV[t] = true;
        }

    }

    for(auto& supportTipIndex:longNarrowInsideSupportSearchPV)
    {
        //continue;
        SupportTip p;
         if(supportTipIndex>=size3 && supportTipIndex < size4)
         {
             p = lowestFaceSamplingPointV[supportTipIndex-size3];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex>=size4 && supportTipIndex < size5)
         {
             p = supportFaceSamplingPointV[supportTipIndex-size4];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex >=size6)
         {
             p = longNarrowAllShrinkOffsetSupportTipVec[supportTipIndex-size6];
             areaFliterTipOut.push_back(p);
         }

         OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );
         OpenMesh::Vec3d testP14( -18.0082,   -1.44359,   25.254    );
         OpenMesh::Vec3d centerPTemp(pointCloud.pts[supportTipIndex].x,pointCloud.pts[supportTipIndex].y,pointCloud.pts[supportTipIndex].z);
          float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
          float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
         if(disTest13 < 1e-3 || disTest14 < 1e-3)
             disTest13 = disTest13;


    }
    for(auto& supportTipIndex:longNarrowSupportTipIndexAddV)
    {
        continue;
        SupportTip p;
         if(supportTipIndex>=size5 && supportTipIndex < size6) //外边缘，且缩进导致丢失的狭长区域边缘补充添加支撑，实在是狭长区域内部无法加上支撑，太窄了
         {
             p = allLongNarrowSupportTipVec[supportTipIndex-size5];
             areaFliterTipOut.push_back(p); //"""""  与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }

   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
       //continue;
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
       else if(supportTipIndex < (size6))
       {
           p = allLongNarrowSupportTipVec[supportTipIndex-(size5)];
       }
       /*
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),supportTipIndex) != noDivedLongNarrowAreaIndexV.end())
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内
        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }
        */

       TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
       bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
       if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进仍旧没有消失，这种区域有内外边缘，扩张过滤的那块区域中也可能有采样点作为支撑点，所以需要判断是否落在多边形区域内。
       {
          // areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
       }
       else
       {
         isInArea = isInArea;
       }
       // areaFliterTipOut.push_back(p); //做过扩张过滤的区域，整个支撑区域有采样点，扩张后剩余的区域假定没能做缩进，那么会被当做狭长区域对待，这种区域采样到的支撑点要么在内部，要么在边缘，所以不用再像之前老版本那样判断支撑点是否落在多边形范围内
    }

    return true;
}

// 狭长区域的偏置线(一个连通支撑区域有多个狭长区域VV，一个狭长区域缩进有三种缩进方式V，一个缩进方式对应一个paths,  std::vector<std::vector<TreeSupportLib_ClipperLib::Paths>>)
bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew8(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip>,std::vector<std::vector<std::vector<SupportTip>>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec; //用于外层边缘偏置过滤周边点
    std::vector<SupportTip> shrinkPreBoundarySupportTipCopyVec; //用于狭长区域内部完成采样后，有些狭长区域内部没有插值点，所以需要补充采样狭长区域边缘上的点。
    std::vector<SupportTip> allLongNarrowSupportTipVec;
    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec; //用于找狭长区域边缘，目前的逻辑中 noDivideOffsetBoundarySupportTipVec 就是shrinkPreBoundarySupportTipVec的一个副本
    std::map<int,float> shrinkPIndex2OffsetMap;
    std::vector<std::pair<int,int>> longNarrowStartEndPIndexV;
    std::vector<std::vector<std::vector<SupportTip>> > longNarrowShrinkVGroup; //很多组，一组有20种偏置方式，一个偏置方式是std::vector<SupportTip>
    for(auto& ele:classifyContoursSupportTipPreAfterVec)//ele 是一个连通的子区域
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink) //发生缩进的
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<7>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            //std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<1>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));

        }
        std::vector<std::vector<SupportTip>>& longNarrowSupportTipVec = std::get<6>(ele); // std::vector<SupportTip> 是一个区域的所有边缘线点，边缘线可能有多条，都存放在在同一个vector中
        for(auto& vTemp: longNarrowSupportTipVec)
        {
            if(vTemp.size()>0)
            {
                std::copy(vTemp.begin(),vTemp.end(),std::back_inserter(allLongNarrowSupportTipVec));
                longNarrowStartEndPIndexV.emplace_back(allLongNarrowSupportTipVec.size()-vTemp.size(), allLongNarrowSupportTipVec.size()-1);
            }

        }

        std::vector<std::vector<std::vector<SupportTip>> >& oneLongNarrowShrinkVGroup = std::get<8>(ele);
        std::copy(oneLongNarrowShrinkVGroup.begin(),oneLongNarrowShrinkVGroup.end(),std::back_inserter(longNarrowShrinkVGroup ));

    }
    for(auto& oneGroup: longNarrowShrinkVGroup) //每条偏置线内部从低到高排序
    {
        for(auto& oneOffsetV: oneGroup)
        {
            std::sort(oneOffsetV.begin(),oneOffsetV.end(),[&](SupportTip& ele1,SupportTip& ele2){
                return ele1.point[2] < ele2.point[2];
            });
        }
    }

    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;



    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });



    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    for_each(allLongNarrowSupportTipVec.begin(),allLongNarrowSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    int longNarrowShrinkPSize = 0;
    std::vector<std::vector<std::pair<int,int>>> longNarrowShrinkOffStartEndPIndexVGroup;
    std::vector<std::pair<int,int>> longNarrowGroupStartEndPIndexV;
    std::vector<std::pair<int,int>> longNarrowGroupCenterLineStartEndPIndexV;
    std::vector<SupportTip> longNarrowShrinkOffsetSupportTipVec; //与 longNarrowGroupCenterLineStartEndPIndexV有相同多的元素
    for(auto& oneGroup: longNarrowShrinkVGroup) //每条偏置线内部从低到高排序
    {
        int preSize = longNarrowShrinkPSize;
        std::vector<std::pair<int,int>> longNarrowShrinkOffStartEndPIndexV;
        for(int m=oneGroup.size()-1; m>=0;m--) //对于同一组线，从最内层开始逐级加入
        {
            std::vector<SupportTip>& paths = oneGroup[m];
            for_each(paths.begin(),paths.end(),[&](const SupportTip& p){
                KdTree::Point kdp ;
                kdp.x = p.point[0];
                kdp.y = p.point[1];
                kdp.z = p.point[2];
                pointCloud.pts.push_back(kdp);
            });
            longNarrowShrinkPSize += paths.size();
            std::copy(paths.begin(),paths.end(),std::back_inserter(longNarrowShrinkOffsetSupportTipVec));
            if(longNarrowShrinkPSize > preSize) //添加了元素，如果是第一次添加则时中心线
            {
                longNarrowShrinkOffStartEndPIndexV.emplace_back(preSize, longNarrowShrinkPSize-1);
            }

        }
        if(longNarrowShrinkPSize > preSize)
        {
            longNarrowShrinkOffStartEndPIndexVGroup.push_back(std::move(longNarrowShrinkOffStartEndPIndexV));
            longNarrowGroupStartEndPIndexV.emplace_back(preSize, longNarrowShrinkPSize-1);
        }
    }


    kdtree.buildIndex(pointCloud);



    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();
    int size4 = size3 +lowestFaceSamplingPointV.size();
    int size5 = size4+supportFaceSamplingPointV.size();
    int size6 = size5+ allLongNarrowSupportTipVec.size(); //allLongNarrowSupportTipVec 这个点不再处理，因为longNarrowShrinkPSize里面已经包含狭长线作为最外层线

    int sizeLongNarrowShrink = size6+longNarrowShrinkPSize;





    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<bool> longNarrowAroundPflagV(pointCloud.pts.size(),true);
    std::vector<std::vector<int>> longNarrowAroundPIndexVV;
    longNarrowAroundPIndexVV.resize(3);


    std::vector<int> remainSupportTipIndexV;
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> longNarrowSupportTipIndexAddV; //从狭长区域边缘补充增加的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV; //狭长区域边缘上的所有点的集合，通过这个边缘去过滤附近的采样点

    std::vector<int> noDivedLongNarrowAreaIndexV; //这其中可能会包含一些狭长区域附近靠的很近的非狭长区域的点，但没关系，因为这样的点本身也会被属于它自身的边缘线过滤掉，不会纳入采样得到的支撑点，所以不形象noDivedLongNarrowAreaIndexV作为狭长区域集合的使用

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    bool isStartLongNarrowLine = false;
    std::vector<int> oneLongNarrowLine;
    std::vector<std::vector<int>> longNarrowLineVec;
    std::map<int,int> longNarrowPIndex2LineIndexMap;
    std::vector<int> longNarrowInsideSupportSearchPV;
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( -18.0082,   -1.44359,   25.254    ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;

        if(t==size1)
        {
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
            }

        }

        if(t==size3 ) //狭长区域过滤周围 0.2 偏置距离的点
        {
            std::vector<QVector3D> pointInLongNarrowAreaVec;
            std::vector<QVector3D> pointOutsideLongNarrowAreaVec;
            //找回狭长区域及其周边附近的点，按照一个个区域单独处理，防止区域之间的干扰，
            //对每个区域中的每个点判断是否落在狭长区域内，落内部则作为支撑点，并过滤附近点。附近点过滤时需要过滤该区域的狭长边缘点。
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;

            for(int m=0;m<longNarrowGroupStartEndPIndexV.size();m++)
            {

                auto& oneLongNarrowAreaEle = longNarrowGroupStartEndPIndexV[m];
                int startIndex = oneLongNarrowAreaEle.first+size6;
                int endIndex = oneLongNarrowAreaEle.second+size6;
                std::vector<int> areaAoundPV;
                 std::vector<int> supportTipIndexSearchV;

                //寻找中心线的中心，并计算距离中心最近的点a，以该点开始做采样支撑点，这样就会尽量从狭长区域接近中心的地方开始做支撑
                auto& longNarrowShrinkOffStartEndPIndexV = longNarrowShrinkOffStartEndPIndexVGroup[m];
                auto&  oneLongNarrowCenterLineEle = longNarrowShrinkOffStartEndPIndexV[0]; // 中心线优先加入，位于0 序号
                KdTree::Point avgPoint= {0,0,0};
                for(int centerLineStartIndex=oneLongNarrowCenterLineEle.first;centerLineStartIndex<=oneLongNarrowCenterLineEle.second;centerLineStartIndex++)
                {
                    avgPoint.x += pointCloud.pts[centerLineStartIndex+size6].x;
                    avgPoint.y += pointCloud.pts[centerLineStartIndex+size6].y;
                    avgPoint.z += pointCloud.pts[centerLineStartIndex+size6].z;
                }
                int centerLineSize = oneLongNarrowCenterLineEle.second -oneLongNarrowCenterLineEle.first +1;
                avgPoint.x /= centerLineSize;
                avgPoint.y /= centerLineSize;
                avgPoint.z /= centerLineSize;
                OpenMesh::Vec3d centerPTemp(avgPoint.x,avgPoint.y,avgPoint.z);
                float searchDis = std::numeric_limits<float>::max();
                int searchPIndex = -1;
                for(int centerLineStartIndex=oneLongNarrowCenterLineEle.first;centerLineStartIndex<=oneLongNarrowCenterLineEle.second;centerLineStartIndex++)
                {
                    OpenMesh::Vec3d PTemp(pointCloud.pts[centerLineStartIndex+size6].x,pointCloud.pts[centerLineStartIndex+size6].y,pointCloud.pts[centerLineStartIndex+size6].z);
                     float disTemp = Math3DHelper::distance( PTemp ,centerPTemp);
                     if(disTemp<searchDis)
                     {
                         searchDis = disTemp;
                         searchPIndex = centerLineStartIndex+size6;
                     }
                }
                selectFlagV[searchPIndex] = true;
                longNarrowInsideSupportSearchPV.push_back(searchPIndex);
                int start0 = -1;
                int end0 = -1;
                int start1 = -1;
                int end1 = -1;
                int start2 = -1;
                int end2 = -1;
                bool isNeedExpandFilter = false;

                if(longNarrowShrinkOffStartEndPIndexV.size()>3 && 0 <(longNarrowShrinkOffStartEndPIndexV.size()-3)) //最外层三条线的支撑点去除，最外层也就是间距0.2
                {
                    supportTipIndexSearchV.push_back(searchPIndex);
                    isNeedExpandFilter = true;
                    isNeedExpandFilter = false; //关闭这个功能
                    start0 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first;
                    end0 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second;
                    start1 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].first;
                    end1 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].second;
                    start2 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].first;
                    end2 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].second;
                }

                Vector searchPTemp;
                searchPTemp[0] =pointCloud.pts[searchPIndex].x;
                searchPTemp[1] = pointCloud.pts[searchPIndex].y;
                searchPTemp[2] = pointCloud.pts[searchPIndex].z;
                indexDistances.clear();
                if(isNeedExpandFilter)
                {
                    kdtree.radiusSearch(searchPTemp,(supportAreaKdSearchR+0.3)*(supportAreaKdSearchR+0.3),indexDistances);
                }
                else
                {
                    kdtree.radiusSearch(searchPTemp,supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                }
                for(auto& j:indexDistances)
                {
                    if(j.second <= supportAreaKdSearchR)
                    {
                        if(j.first >=size3 && j.first < size5)
                        {
                            selectFlagV[j.first] = true;
                        }
                        if(j.first >=size5 && j.first < size6)
                        {
                            selectFlagV[j.first] = true;
                        }
                        if(j.first >=startIndex && j.first <=endIndex)
                        {
                            selectFlagV[j.first] = true;
                        }
                    }
                    else if(isNeedExpandFilter)
                    {
                        if( (j.first >=start0 && j.first <=end0) ||
                                (j.first >=start1 && j.first <=end1) ||
                                (j.first >=start2 && j.first <=end2))
                        {
                            selectFlagV[j.first] = true;
                        }
                    }

                }


                for(int m2=0; m2<longNarrowShrinkOffStartEndPIndexV.size();m2++) //一条条线遍历，从内层遍历到外层
                {
                    auto& ShrinkOffStartEndPIndex = longNarrowShrinkOffStartEndPIndexV[m2];
                    int oneShrinkLineStart = ShrinkOffStartEndPIndex.first+size6;
                    int oneShrinkLineEnd = ShrinkOffStartEndPIndex.second+size6;
                    int shrinkLineSize = oneShrinkLineEnd - oneShrinkLineStart +1;
                    bool isNeedSaveSupportTipIndex = false;
                    bool isNeedExpandFilter = false;
                    if(longNarrowShrinkOffStartEndPIndexV.size()>3 && m2<(longNarrowShrinkOffStartEndPIndexV.size()-3)) //最外层三条线的支撑点去除，最外层也就是间距0.2
                    {
                        isNeedSaveSupportTipIndex = true;
                    }
                    int start0 = -1;
                    int end0 = -1;
                    int start1 = -1;
                    int end1 = -1;
                    int start2 = -1;
                    int end2 = -1;
                    if(longNarrowShrinkOffStartEndPIndexV.size()>3 && (m2<(longNarrowShrinkOffStartEndPIndexV.size()-3)))
                    { //内层的shrink线条
                        isNeedExpandFilter = true;
                        isNeedExpandFilter = false; //关闭这个功能
                        start0 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].first;
                        end0 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-1].second;
                        start1 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].first;
                        end1 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-2].second;
                        start2 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].first;
                        end2 = longNarrowShrinkOffStartEndPIndexV[longNarrowShrinkOffStartEndPIndexV.size()-3].second;
                    }
                    while (true) {
                        int trueCnt = 0;
                        for(int k=oneShrinkLineStart;k<=oneShrinkLineEnd;k++) //不存在一条线全是 属性false的情况,但需要详细考究，否则可能出现死循环此处？？？？
                        {
                            if(selectFlagV[k])
                            {
                                trueCnt++;
                                continue;
                            }
                            else
                            {
                                if(selectFlagV[(k-oneShrinkLineStart+1)%shrinkLineSize+oneShrinkLineStart])
                                {
                                    /*
                                    if(!isNeedSaveSupportTipIndex)//最外层三条线上的采样点，找出最近的已经作为支撑点的点进行3+0.3进行容许的误差过滤。
                                    {
                                        Vector centerPTemp;
                                        centerPTemp[0] =pointCloud.pts[k].x;
                                        centerPTemp[1] = pointCloud.pts[k].y;
                                        centerPTemp[2] = pointCloud.pts[k].z;
                                        indexDistances.clear();
                                        kdtree.radiusSearch(centerPTemp,(supportAreaKdSearchR+0.3)*(supportAreaKdSearchR+0.3),indexDistances); //0.3还是0.2？？？
                                        for(auto& j:indexDistances)
                                        {
                                            if(j.first >=startIndex && j.first <=endIndex)
                                            {
                                                if(std::find(supportTipIndexSearchV.begin(),supportTipIndexSearchV.end(),j.first) != supportTipIndexSearchV.end())
                                                {
                                                    //周围有已经选中的支撑点

                                                }
                                            }
                                        }
                                    }
                                    */

                                    selectFlagV[k] = true;
                                    longNarrowInsideSupportSearchPV.push_back(k);
                                    supportTipIndexSearchV.push_back(k);
                                    Vector centerPTemp;
                                    centerPTemp[0] =pointCloud.pts[k].x;
                                    centerPTemp[1] = pointCloud.pts[k].y;
                                    centerPTemp[2] = pointCloud.pts[k].z;
                                    indexDistances.clear();
                                    if(isNeedExpandFilter)
                                    {
                                        kdtree.radiusSearch(centerPTemp,(supportAreaKdSearchR+0.3)*(supportAreaKdSearchR+0.3),indexDistances);
                                    }
                                    else
                                    {
                                        kdtree.radiusSearch(centerPTemp,supportAreaKdSearchR*supportAreaKdSearchR,indexDistances);
                                    }
                                    for(auto& j:indexDistances)
                                    {
                                        if(j.second <= supportAreaKdSearchR)
                                        {
                                            if(j.first >=size3 && j.first < size5)
                                            {
                                                selectFlagV[j.first] = true;
                                            }
                                            if(j.first >=size5 && j.first < size6)
                                            {
                                                selectFlagV[j.first] = true;
                                            }
                                            if(j.first >=startIndex && j.first <=endIndex)
                                            {
                                                selectFlagV[j.first] = true;
                                            }
                                        }
                                        else if(isNeedExpandFilter)
                                        {
                                            if( (j.first >=start0 && j.first <=end0) ||
                                                    (j.first >=start1 && j.first <=end1) ||
                                                    (j.first >=start2 && j.first <=end2))
                                            {
                                                selectFlagV[j.first] = true;
                                            }
                                        }

                                    }
                                }
                            }
                        }
                        if(trueCnt == shrinkLineSize) //遍历下一条线
                            break;
                    }

                }
            }

        }

        if(t==size5)
        {

        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float rSpR = 0.f;
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            //borderOffset = shrinkPIndex2OffsetMap[t];
            //borderOffset = 0;///""""
             rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq =rSpR*rSpR;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            //borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            rSpR = borderOffset*0.5+0.2f; // +0.2f;    innerPToBoundayDisScale2* boundarAanchDis;
            rSq = rSpR*rSpR; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSpR = scale2*boundarAanchDis;
            rSq = rSpR*rSpR;
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        {
            rSpR = lowestAreaKdSearchR;
            rSq = rSpR*rSpR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }
        if(t>=size5 && t<size6)
        {
            rSpR = boundarAanchDis;
             rSq = rSpR*rSpR;
        }
        if(t>=size6 && t<sizeLongNarrowShrink)
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0)
        {

        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            for(auto& j:indexDistances)
            {
                if(j.first<size0 || (j.first>=size2 && j.first<size3)  || (j.first>=size5 && j.first<size6) ||  (j.first>=size6 && j.first<sizeLongNarrowShrink)) //不去影响这三类偏置线上的点，当前偏置线shrinkPreBoundarySupportTipVec 可以过滤；邻近点
                    continue; //|| (j.first>=size2 && j.first<size3) 不影响内部偏置线 boundarySupportTipVec
                selectFlagV[j.first] = true;

            }
        }
        else if(t>=size1 && t<size2) //必须有这种区间，可以什么也不做
        {
            //remainSupportTipIndexV.push_back(t);
            selectFlagV[t] = true;
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {

                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //内偏置线周围点的过滤，注意尖角形态偏置缩进时，内偏置外仍旧会在尖角附近有支撑，这类支撑点按照狭长区域逻辑处理，此处能保证内偏置线外围一定距离不会有支撑
                    if( j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    { //这个球体范围内不能影响到 狭长区域，否则会出逻辑错误？？？？
                        selectFlagV[j.first] = true;

                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //内侧边缘线上的点保持锚点间距过滤
                }
            }
        }
        else if(t>=size3 && t<size5)
        {
            if(selectFlagV[t])
                continue;
            float rsqTemp = borderOffset*borderOffset;
            kdtree.radiusSearch(centerP,rsqTemp,indexDistances); //偏置范围内存在 狭长边缘点，则属于 狭长区域内部的点，不排除存在狭长区域附近外围点，如何避免这类情况？？？
            bool isInAroundLongNarrowArea = false;
             for(auto& j:indexDistances)
             {
                 if(j.first >= size5)
                 {
                     isInAroundLongNarrowArea = true;
                     break;
                 }
             }
             if(false && isInAroundLongNarrowArea)
             {
                 // pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z
                 TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[t].x*kScale),static_cast<long long>(pointCloud.pts[t].y*kScale) );
                 bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                 if( isInLongNarrowArea) // 可能狭长区域周边是被扩张过滤的,有被扩张过滤的采样点，这类点也会进入这个判断。
                {
                     //longNarrowInsideSupportSearchPV.push_back(t);
                 }
                 else
                 {
                     bool isInNormalArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                     if(isInNormalArea)
                     {
                         remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点
                     }
                     else //被扩张过滤的区域
                     {
                         selectFlagV[t] = true;
                         continue;
                     }


                 }
             }
             else
             {
                 remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点，可能在扩张过滤区域，可能在 normalArea

             }

                 indexDistances.clear();
                 kdtree.radiusSearch(centerP,rSq,indexDistances);
                 for(auto& j:indexDistances)
                 {
                     if(j.first >= size5) //保留 allLongNarrowSupportTipVec 边缘线, 如果这样做的话， R_E_R_F-01 模型的 allLongNarrowSupportTipVec 存在 十万多个点，会影响后期 combineAllAreaTip 的效率
                     {
                         selectFlagV[j.first] = true; //简单处理
                     }
                     else
                     {
                         selectFlagV[j.first] = true; //当遍历到狭长区域内部的采样点时，会半径范围过滤周边的所有点，包括 allLongNarrowSupportTipVec 中的点

                     }
                 }


        }
        else  if(t>=size5 && t<size6)// 最后对狭长区域找回支撑点，找狭长区域内部的点。
        {
            selectFlagV[t] = true;
            /*

            if(selectFlagV[t]) //被周围支撑区域内部的点过滤的  边缘点，这种边缘点也不考虑
                continue;
             //rSq = 0.2f*0.2f;
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances); //狭长区域边缘点
            longNarrowSupportTipIndexAddV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
            }
            */


        }
        else
        {
            selectFlagV[t] = true;
        }

    }

    for(auto& supportTipIndex:longNarrowInsideSupportSearchPV)
    {
        //continue;
        SupportTip p;
         if(supportTipIndex>=size3 && supportTipIndex < size4)
         {
             p = lowestFaceSamplingPointV[supportTipIndex-size3];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex>=size4 && supportTipIndex < size5)
         {
             p = supportFaceSamplingPointV[supportTipIndex-size4];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex >=size6)
         {
             p = longNarrowShrinkOffsetSupportTipVec[supportTipIndex-size6];
             areaFliterTipOut.push_back(p);
         }

         OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );
         OpenMesh::Vec3d testP14( -18.0082,   -1.44359,   25.254    );
         OpenMesh::Vec3d centerPTemp(pointCloud.pts[supportTipIndex].x,pointCloud.pts[supportTipIndex].y,pointCloud.pts[supportTipIndex].z);
          float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
          float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
         if(disTest13 < 1e-3 || disTest14 < 1e-3)
             disTest13 = disTest13;


    }
    for(auto& supportTipIndex:longNarrowSupportTipIndexAddV)
    {
        continue;
        SupportTip p;
         if(supportTipIndex>=size5 && supportTipIndex < size6) //外边缘，且缩进导致丢失的狭长区域边缘补充添加支撑，实在是狭长区域内部无法加上支撑，太窄了
         {
             p = allLongNarrowSupportTipVec[supportTipIndex-size5];
             areaFliterTipOut.push_back(p); //"""""  与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }

   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
       //continue;
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
       else if(supportTipIndex < (size6))
       {
           p = allLongNarrowSupportTipVec[supportTipIndex-(size5)];
       }
       /*
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),supportTipIndex) != noDivedLongNarrowAreaIndexV.end())
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内
        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }
        */

       TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
       bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
       if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进仍旧没有消失，这种区域有内外边缘，扩张过滤的那块区域中也可能有采样点作为支撑点，所以需要判断是否落在多边形区域内。
       {
           areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
       }
       else
       {
         isInArea = isInArea;
       }
       // areaFliterTipOut.push_back(p); //做过扩张过滤的区域，整个支撑区域有采样点，扩张后剩余的区域假定没能做缩进，那么会被当做狭长区域对待，这种区域采样到的支撑点要么在内部，要么在边缘，所以不用再像之前老版本那样判断支撑点是否落在多边形范围内
    }

    return true;
}


bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew7(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>>,std::vector<SupportTip> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec; //用于外层边缘偏置过滤周边点
    std::vector<SupportTip> shrinkPreBoundarySupportTipCopyVec; //用于狭长区域内部完成采样后，有些狭长区域内部没有插值点，所以需要补充采样狭长区域边缘上的点。
    std::vector<SupportTip> allLongNarrowSupportTipVec;
    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec; //用于找狭长区域边缘，目前的逻辑中 noDivideOffsetBoundarySupportTipVec 就是shrinkPreBoundarySupportTipVec的一个副本
    std::map<int,float> shrinkPIndex2OffsetMap;
    std::vector<std::pair<int,int>> longNarrowStartEndPIndexV;
    for(auto& ele:classifyContoursSupportTipPreAfterVec)
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink) //发生缩进的
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<7>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            //std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<1>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));

        }
        std::vector<std::vector<SupportTip>>& longNarrowSupportTipVec = std::get<6>(ele); // std::vector<SupportTip> 是一个区域的所有边缘线点，边缘线可能有多条，都存放在在同一个vector中
        for(auto& vTemp: longNarrowSupportTipVec)
        {
            if(vTemp.size()>0)
            {
                std::copy(vTemp.begin(),vTemp.end(),std::back_inserter(allLongNarrowSupportTipVec));
                longNarrowStartEndPIndexV.emplace_back(allLongNarrowSupportTipVec.size()-vTemp.size(), allLongNarrowSupportTipVec.size()-1);
            }

        }

    }

    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();

    int size4 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size();
    int size5 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()+supportFaceSamplingPointV.size();
    int size6 = size5+ allLongNarrowSupportTipVec.size();



    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });


    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    for_each(allLongNarrowSupportTipVec.begin(),allLongNarrowSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<bool> longNarrowAroundPflagV(pointCloud.pts.size(),true);
    std::vector<std::vector<int>> longNarrowAroundPIndexVV;
    longNarrowAroundPIndexVV.resize(3);


    std::vector<int> remainSupportTipIndexV;
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> longNarrowSupportTipIndexAddV; //从狭长区域边缘补充增加的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV; //狭长区域边缘上的所有点的集合，通过这个边缘去过滤附近的采样点

    std::vector<int> noDivedLongNarrowAreaIndexV; //这其中可能会包含一些狭长区域附近靠的很近的非狭长区域的点，但没关系，因为这样的点本身也会被属于它自身的边缘线过滤掉，不会纳入采样得到的支撑点，所以不形象noDivedLongNarrowAreaIndexV作为狭长区域集合的使用

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    bool isStartLongNarrowLine = false;
    std::vector<int> oneLongNarrowLine;
    std::vector<std::vector<int>> longNarrowLineVec;
    std::map<int,int> longNarrowPIndex2LineIndexMap;
    std::vector<int> longNarrowInsideSupportSearchPV;
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( 30.3774,   -0.170666,   5   ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;

        if(t==size1)
        {
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
            }

        }

        if(t==size3 ) //狭长区域过滤周围 0.2 偏置距离的点
        {
            std::vector<QVector3D> pointInLongNarrowAreaVec;
            std::vector<QVector3D> pointOutsideLongNarrowAreaVec;
            //找回狭长区域及其周边附近的点，按照一个个区域单独处理，防止区域之间的干扰，
            //对每个区域中的每个点判断是否落在狭长区域内，落内部则作为支撑点，并过滤附近点。附近点过滤时需要过滤该区域的狭长边缘点。
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;

            //for(auto& oneLongNarrowAreaEle:longNarrowStartEndPIndexV)
            if(longNarrowStartEndPIndexV.size()>0) //直接当成一个整体对待
            {
                int startIndex = longNarrowStartEndPIndexV[0].first+size5;
                int endIndex = longNarrowStartEndPIndexV[longNarrowStartEndPIndexV.size()-1].second+size5;
                std::vector<int> areaAoundPV;

                for(int k=startIndex;k<=endIndex;k++)
                {
                    if(selectFlagV[k])
                        continue;
                    Vector centerPTemp;
                    centerPTemp[0] =pointCloud.pts[k].x;
                    centerPTemp[1] = pointCloud.pts[k].y;
                    centerPTemp[2] = pointCloud.pts[k].z;
                    indexDistances.clear();
                    kdtree.radiusSearch(centerPTemp,0.3f*0.3f,indexDistances); //向内稍微过滤些点
                    for(auto& j:indexDistances)
                    {
                        if(j.first >=size3 && j.first < size5)
                        {
                            longNarrowAroundPflagV[j.first] = false; //救活一个点
                            selectFlagV[j.first] = true;
                            if(j.first >0.2f && j.first<=0.3f)
                                longNarrowAroundPIndexVV[2].push_back(j.first);
                            else if(j.first >0.1f && j.first<=0.2f)
                                longNarrowAroundPIndexVV[1].push_back(j.first);
                            else if( j.first<=0.1f)
                                longNarrowAroundPIndexVV[0].push_back(j.first);


                        }
                        if(j.first >=startIndex && j.first <endIndex)
                        {
                            selectFlagV[j.first] = true;
                        }
                    }
                }
                for(int k=startIndex;k<=endIndex;k++)
                {
                    selectFlagV[k] = false;
                }
                for(int i=0;i<3;i++)
                {
                    if(longNarrowAroundPIndexVV[i].size()>0)
                    {
                        std::sort(longNarrowAroundPIndexVV[i].begin(),longNarrowAroundPIndexVV[i].end());
                    }
                }

            }

        }

        if(t==size5)
        {
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            for(int i=longNarrowAroundPIndexVV.size()-1;i>=0;i--)
            {
                auto& longNarrowAroundPIndexV = longNarrowAroundPIndexVV[i];
                for(auto& indexP:longNarrowAroundPIndexV)
                {
                    if(!longNarrowAroundPflagV[indexP])
                    {
                        if(i==2)
                        {
                            if(std::find(longNarrowAroundPIndexVV[1].begin(),longNarrowAroundPIndexVV[1].end(),indexP) != longNarrowAroundPIndexVV[1].end() ||
                                    std::find(longNarrowAroundPIndexVV[0].begin(),longNarrowAroundPIndexVV[0].end(),indexP) != longNarrowAroundPIndexVV[0].end() )
                            {
                                continue;
                            }
                        }
                        if(i==1)
                        {
                            if(std::find(longNarrowAroundPIndexVV[0].begin(),longNarrowAroundPIndexVV[0].end(),indexP) != longNarrowAroundPIndexVV[0].end() )
                            {
                                continue;
                            }
                        }
                        longNarrowAroundPflagV[indexP] = true;
                        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[indexP].x*kScale),static_cast<long long>(pointCloud.pts[indexP].y*kScale) );
                        bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                        if( isInLongNarrowArea)
                        {
                            Vector centerPTemp;
                            centerPTemp[0] =pointCloud.pts[indexP].x;
                            centerPTemp[1] = pointCloud.pts[indexP].y;
                            centerPTemp[2] = pointCloud.pts[indexP].z;
                            indexDistances.clear();
                            kdtree.radiusSearch(centerPTemp,supportAreaKdSearchR*supportAreaKdSearchR,indexDistances); //向内稍微过滤些点
                            for(auto& j:indexDistances)
                            {
                                selectFlagV[j.first] = true;
                                longNarrowAroundPflagV[j.first] = true;
                            }
                            longNarrowInsideSupportSearchPV.push_back(indexP);
                        }
                    }
                }
            }
        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float rSpR = 0.f;
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            //borderOffset = shrinkPIndex2OffsetMap[t];
            //borderOffset = 0;///""""
             rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq =rSpR*rSpR;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            //borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            rSpR = borderOffset*0.5+0.2f; // +0.2f;    innerPToBoundayDisScale2* boundarAanchDis;
            rSq = rSpR*rSpR; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSpR = scale2*boundarAanchDis;
            rSq = rSpR*rSpR;
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        {
            rSpR = lowestAreaKdSearchR;
            rSq = rSpR*rSpR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }
        if(t>=size5 && t<size6)
        {
            rSpR = boundarAanchDis;
             rSq = rSpR*rSpR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0)
        {

        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            for(auto& j:indexDistances)
            {
                if(j.first<size0 || (j.first>=size2 && j.first<size3)  || (j.first>=size5 && j.first<size6)) //不去影响这三类偏置线上的点，当前偏置线shrinkPreBoundarySupportTipVec 可以过滤；邻近点
                    continue; //|| (j.first>=size2 && j.first<size3) 不影响内部偏置线 boundarySupportTipVec
                selectFlagV[j.first] = true;
                longNarrowAroundPflagV[j.first] = true;

            }
        }
        else if(t>=size1 && t<size2) //必须有这种区间，可以什么也不做
        {
            remainSupportTipIndexV.push_back(t);
            selectFlagV[t] = true;
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {

                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //内偏置线周围点的过滤，注意尖角形态偏置缩进时，内偏置外仍旧会在尖角附近有支撑，这类支撑点按照狭长区域逻辑处理，此处能保证内偏置线外围一定距离不会有支撑
                    if( j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    { //这个球体范围内不能影响到 狭长区域，否则会出逻辑错误？？？？
                        selectFlagV[j.first] = true;
                        longNarrowAroundPflagV[j.first] = true;

                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //内侧边缘线上的点保持锚点间距过滤
                }
            }
        }
        else if(t>=size3 && t<size5)
        {
            float rsqTemp = borderOffset*borderOffset;
            kdtree.radiusSearch(centerP,rsqTemp,indexDistances); //偏置范围内存在 狭长边缘点，则属于 狭长区域内部的点，不排除存在狭长区域附近外围点，如何避免这类情况？？？
            bool isInAroundLongNarrowArea = false;
             for(auto& j:indexDistances)
             {
                 if(j.first >= size5)
                 {
                     isInAroundLongNarrowArea = true;
                     break;
                 }
             }
             if(isInAroundLongNarrowArea)
             {
                 // pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z
                 TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[t].x*kScale),static_cast<long long>(pointCloud.pts[t].y*kScale) );
                 bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                 if( isInLongNarrowArea) // 可能狭长区域周边是被扩张过滤的,有被扩张过滤的采样点，这类点也会进入这个判断。
                    longNarrowInsideSupportSearchPV.push_back(t);
                 else
                 {
                     bool isInNormalArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                     if(isInNormalArea)
                     {
                         remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点
                     }
                     else //被扩张过滤的区域
                     {
                         selectFlagV[t] = true;
                         longNarrowAroundPflagV[t] = true;
                         continue;
                     }


                 }
             }
             else
             {
                 remainSupportTipIndexV.push_back(t); // 不在狭长区域中的点，可能在扩张过滤区域，可能在 normalArea

             }

                 indexDistances.clear();
                 kdtree.radiusSearch(centerP,rSq,indexDistances);
                 for(auto& j:indexDistances)
                 {
                     if(j.first >= size5) //保留 allLongNarrowSupportTipVec 边缘线, 如果这样做的话， R_E_R_F-01 模型的 allLongNarrowSupportTipVec 存在 十万多个点，会影响后期 combineAllAreaTip 的效率
                     {
                         selectFlagV[j.first] = true; //简单处理
                     }
                     else
                     {
                         longNarrowAroundPflagV[j.first] = true;
                         selectFlagV[j.first] = true; //当遍历到狭长区域内部的采样点时，会半径范围过滤周边的所有点，包括 allLongNarrowSupportTipVec 中的点

                     }
                 }


        }
        else // 最后对狭长区域找回支撑点，找狭长区域内部的点。
        {

            if(selectFlagV[t]) //被周围支撑区域内部的点过滤的  边缘点，这种边缘点也不考虑
                continue;
             //rSq = 0.2f*0.2f;
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances); //狭长区域边缘点
            longNarrowSupportTipIndexAddV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
            }


        }

    }

    for(auto& supportTipIndex:longNarrowInsideSupportSearchPV)
    {
        //continue;
        SupportTip p;
         if(supportTipIndex>=size3 && supportTipIndex < size4)
         {
             p = lowestFaceSamplingPointV[supportTipIndex-size3];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex>=size4 && supportTipIndex < size5)
         {
             p = supportFaceSamplingPointV[supportTipIndex-size4];
             areaFliterTipOut.push_back(p);
         }
    }
    for(auto& supportTipIndex:longNarrowSupportTipIndexAddV)
    {
       // continue;
        SupportTip p;
         if(supportTipIndex>=size5 && supportTipIndex < size6) //外边缘，且缩进导致丢失的狭长区域边缘补充添加支撑，实在是狭长区域内部无法加上支撑，太窄了
         {
             p = allLongNarrowSupportTipVec[supportTipIndex-size5];
             areaFliterTipOut.push_back(p); //"""""  与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }

   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
       else if(supportTipIndex < (size6))
       {
           p = allLongNarrowSupportTipVec[supportTipIndex-(size5)];
       }
       /*
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),supportTipIndex) != noDivedLongNarrowAreaIndexV.end())
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内
        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }
        */

       TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
       bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
       if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进仍旧没有消失，这种区域有内外边缘，扩张过滤的那块区域中也可能有采样点作为支撑点，所以需要判断是否落在多边形区域内。
       {
           areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
       }
       else
       {
         isInArea = isInArea;
       }
       // areaFliterTipOut.push_back(p); //做过扩张过滤的区域，整个支撑区域有采样点，扩张后剩余的区域假定没能做缩进，那么会被当做狭长区域对待，这种区域采样到的支撑点要么在内部，要么在边缘，所以不用再像之前老版本那样判断支撑点是否落在多边形范围内
    }

    return true;
}


bool TreeSupportSearchTip::filterAreaTipsForSupportAndLowestFaceNew6(MyMesh& mesh,int faceAreaIndex,std::vector<int>& faceIdArea,std::set<OpenMesh::VertexHandle>& lowestFaceAreaFilterLowestVertVecIn,std::vector<std::tuple<bool,std::vector<SupportTip>,std::vector<SupportTip>,float,bool,std::vector<SupportTip>,std::vector<std::vector<SupportTip>> >>& classifyContoursSupportTipPreAfterVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<SupportTip>& lowestFaceSamplingPointV,float lowestAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<TreeSupportLib_ClipperLib::Paths>& longNarrowAreaPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float borderOffset = curConfig.configOld.supportParaBar.borderOffset;

    if(faceAreaIndex==1) // faceAreaIndex==8 || faceAreaIndex==9 || faceAreaIndex==10
        faceAreaIndex = faceAreaIndex;
    std::vector<SupportTip> shrinkPreBoundarySupportTipVec; //用于外层边缘偏置过滤周边点
    std::vector<SupportTip> shrinkPreBoundarySupportTipCopyVec; //用于狭长区域内部完成采样后，有些狭长区域内部没有插值点，所以需要补充采样狭长区域边缘上的点。
    std::vector<SupportTip> allLongNarrowSupportTipVec;
    std::vector<SupportTip> boundarySupportTipVec;
    std::vector<SupportTip> noDivideOffsetBoundarySupportTipVec; //用于找狭长区域边缘，目前的逻辑中 noDivideOffsetBoundarySupportTipVec 就是shrinkPreBoundarySupportTipVec的一个副本
    std::map<int,float> shrinkPIndex2OffsetMap;
    std::vector<std::pair<int,int>> longNarrowStartEndPIndexV;
    for(auto& ele:classifyContoursSupportTipPreAfterVec)
    {
        bool isShrink = std::get<0>(ele);
        bool isFindNoDivideOffset = std::get<4>(ele);
        if(isShrink) //发生缩进的
        {
            std::vector<SupportTip>& oneShrinkPreBoundarySupportTipVec = std::get<1>(ele);
            std::vector<SupportTip>& oneBoundarySupportTipVec = std::get<2>(ele);
            //std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<5>(ele);
            std::vector<SupportTip>& oneNoDivideBoundarySupportTipVec = std::get<1>(ele);
            int shrinkPreBoundarySupportTipVecSize = shrinkPreBoundarySupportTipVec.size();
            for(int i=0;i<oneShrinkPreBoundarySupportTipVec.size();i++)
            {
                shrinkPIndex2OffsetMap[shrinkPreBoundarySupportTipVecSize+i] = std::get<3>(ele);
            }
            std::copy(oneShrinkPreBoundarySupportTipVec.begin(),oneShrinkPreBoundarySupportTipVec.end(),std::back_inserter(shrinkPreBoundarySupportTipVec));
            std::copy(oneBoundarySupportTipVec.begin(),oneBoundarySupportTipVec.end(),std::back_inserter(boundarySupportTipVec));

        }
        std::vector<std::vector<SupportTip>>& longNarrowSupportTipVec = std::get<6>(ele); // std::vector<SupportTip> 是一个区域的所有边缘线点，边缘线可能有多条，都存放在在同一个vector中
        for(auto& vTemp: longNarrowSupportTipVec)
        {
            if(vTemp.size()>0)
            {
                std::copy(vTemp.begin(),vTemp.end(),std::back_inserter(allLongNarrowSupportTipVec));
                longNarrowStartEndPIndexV.emplace_back(allLongNarrowSupportTipVec.size()-vTemp.size(), allLongNarrowSupportTipVec.size()-1);
            }

        }

    }

    //边缘线上的点，越下方越优先采样
    std::sort(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    std::sort(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](SupportTip& ele1,SupportTip& ele2){
        return ele1.point[2] < ele2.point[2];
    });
    constexpr float kScale = 1.0e6f;
    std::vector<SupportTip> lowestFaceAreaFilterLowestVertSupportTipVec;
    for(auto& vertTemp:lowestFaceAreaFilterLowestVertVecIn) //局部最低面 上过滤掉的局部最低点，虽然会保留其他的点支撑这个最低面，但肯定是当前这个最低点优先采样加支撑更加合理
    {
        OpenMesh::Vec3d pTemp = mesh.point(vertTemp);
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pTemp[0]*kScale),static_cast<long long>(pTemp[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea) //大力2002.STL 模型只有最低面区域，最低点也都在边缘，如果不做判断边缘最低点会被采集但又被classifyContoursPolygonVec 过滤掉，所以需要先把 classifyContoursPolygonVec 外的最低点去除
        {
            for(const auto& faceTemp: mesh.vf_range(vertTemp))
            {
                if(mesh.texture_index(faceTemp) == LOWEST_FACE_INDEX)
                {
                    int faceId = faceTemp.idx(); //存在最低点刚好是两个最低面区域衔接紧挨着的点，需要确定好这个点所属的面片id，否则错误的面片id在后续确定空间关系时会出错
                    if(std::find(faceIdArea.begin(),faceIdArea.end(),faceId) != faceIdArea.end())
                    {
                        OpenMesh::Vec3d fnTemp = mesh.calc_face_normal(faceTemp);

                        int faceId = faceTemp.idx();
                        lowestFaceAreaFilterLowestVertSupportTipVec.emplace_back(pTemp,fnTemp,INIT_SUPPORT_TIP_ARR,faceId,m_modelMeshPtr->m_faceIDToTriIndexMapS[MAIN_MESH][faceId]);

                    }
                }
            }
        }

    }

    //混合内边缘线 和悬垂区域，得到序号的映射关系，用于后续将外边缘线过滤掉的内边缘线点找回
    //实际调试发现不能混合，否则会造成边缘线内部的外层层点距离悬垂区域实际边缘太远，远到超出支撑力作用范围,修改为缩进后的边缘线以 0.5倍的锚点间距进行过滤，这样即便围成的区域内部没有锚点，至少区域内部最长距离小于锚点间距，能保证边缘线底端支撑点能作用范围能覆盖到
    /*
    std::vector<std::pair<SupportTip,int>> supportFaceSamplingPointMergeBoundaryV;
    for(int i=0;i<boundarySupportTipVec.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(boundarySupportTipVec[i],i);
    }
    for(int i=0;i<supportFaceSamplingPointV.size();i++)
    {
        supportFaceSamplingPointMergeBoundaryV.emplace_back(supportFaceSamplingPointV[i],i+boundarySupportTipVec.size());
    }
    std::sort(supportFaceSamplingPointMergeBoundaryV.begin(),supportFaceSamplingPointMergeBoundaryV.end(),[&](std::pair<SupportTip,int>& ele1,std::pair<SupportTip,int>& ele2){
        return ele1.first.point[2] < ele2.first.point[2];
    });
    std::map<int,int> supportFacePointNew2OldIndexMap;
    std::vector<SupportTip> newSupportFaceSamplingPointV;
    for(int i=0;i<supportFaceSamplingPointMergeBoundaryV.size();i++)
    {
        newSupportFaceSamplingPointV.push_back(supportFaceSamplingPointMergeBoundaryV[i].first);
        supportFacePointNew2OldIndexMap[i] = supportFaceSamplingPointMergeBoundaryV[i].second;
    }
    */


    KdTree kdtree;
    KdTree::PointCloud pointCloud;

    int size0 = noDivideOffsetBoundarySupportTipVec.size();
    int size1 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size();
    int size2 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size();
    int size3 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size() + lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size();

    int size4 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size();
    int size5 = noDivideOffsetBoundarySupportTipVec.size()+shrinkPreBoundarySupportTipVec.size()+lowestFaceAreaFilterLowestVertSupportTipVec.size()+boundarySupportTipVec.size()+lowestFaceSamplingPointV.size()+supportFaceSamplingPointV.size();
    int size6 = size5+ allLongNarrowSupportTipVec.size();



    //shrinkPreBoundarySupportTipVec 用于过滤边缘点，过滤完后需要将缩进后的边缘点找回。
    for_each(shrinkPreBoundarySupportTipVec.begin(),shrinkPreBoundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //被过滤掉的局部最低点优先成为采样点,这个点一定在内缩后的区域内 ，外边缘不允许过滤 lowestFaceAreaFilterLowestVertSupportTipVec 点，被过滤需要找回
    for_each(lowestFaceAreaFilterLowestVertSupportTipVec.begin(),lowestFaceAreaFilterLowestVertSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    //boundarySupportTipVec.clear();

    //先保证边缘一定有支撑点,边缘采样优先级很重要，可以使得精准保护边缘内部的支撑点不至于被边缘外面的支撑点给互斥掉。

    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });


    for_each(lowestFaceSamplingPointV.begin(),lowestFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    for_each(allLongNarrowSupportTipVec.begin(),allLongNarrowSupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });
    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<bool> flagV(pointCloud.pts.size(),false);
    std::vector<int> remainSupportTipIndexV;
    std::vector<int> shrinkPreBoundaryFilterPointIndexV;
    std::vector<int> longNarrowSupportTipIndexV; //存放狭长区域的支撑点
    std::vector<int> longNarrowSupportTipIndexAddV; //从狭长区域边缘补充增加的支撑点
    std::vector<int> noDivedLongNarrowSupportTipIndexV; //狭长区域边缘上的所有点的集合，通过这个边缘去过滤附近的采样点

    std::vector<int> noDivedLongNarrowAreaIndexV; //这其中可能会包含一些狭长区域附近靠的很近的非狭长区域的点，但没关系，因为这样的点本身也会被属于它自身的边缘线过滤掉，不会纳入采样得到的支撑点，所以不形象noDivedLongNarrowAreaIndexV作为狭长区域集合的使用

    float boundarAanchDis = 0.f;
    SupportTipAttr boundaryTipType;
    if(supportFaceSamplingPointV.size()==0 && lowestFaceSamplingPointV.size()>0)
    {
        boundarAanchDis = lowestAreaKdSearchR;
        boundaryTipType = LOWESTFACE_BOUNDARY_VERT;
    }
    else if(supportFaceSamplingPointV.size()>0 && lowestFaceSamplingPointV.size()==0)
    {
        boundarAanchDis = supportAreaKdSearchR;
        boundaryTipType = SUPPORTFACE_BOUNDARY_VERT;
    }
    else
    {
        boundarAanchDis = std::min(lowestAreaKdSearchR,supportAreaKdSearchR);
        boundaryTipType = SUPPORT_AND_LOWESTFACE_BOUNDARY_VERT;
    }

    bool isStartLongNarrowLine = false;
    std::vector<int> oneLongNarrowLine;
    std::vector<std::vector<int>> longNarrowLineVec;
    std::map<int,int> longNarrowPIndex2LineIndexMap;
    std::vector<int> longNarrowInsideSupportSearchPV;
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {

        OpenMesh::Vec3d testP13( -29.911,   0.432938,   5  );//最低面边缘上的点
        OpenMesh::Vec3d testP14( 30.3774,   -0.170666,   5   ); //最地面边缘内的点
        OpenMesh::Vec3d centerPTemp(pointCloud.pts[t].x,pointCloud.pts[t].y,pointCloud.pts[t].z);
         float disTest13 = Math3DHelper::distance( centerPTemp ,testP13);
         float disTest14 = Math3DHelper::distance( centerPTemp ,testP14);
        if(disTest13 < 1e-3 || disTest14 < 1e-3)
            disTest13 = disTest13;

        if(t==size1)
        {
            for(int i=0;i<shrinkPreBoundaryFilterPointIndexV.size();i++)
            {
                int indexTemp = shrinkPreBoundaryFilterPointIndexV[i];
                if(indexTemp >= size1
                        && indexTemp <  size2)
                {
                    selectFlagV[indexTemp] = false;//过滤到了 lowestFaceAreaFilterLowestVertSupportTipVec
                }
            }

        }
        if(t==size3)
        {

        }
        if(t==size5 )
        {
            std::vector<QVector3D> pointInLongNarrowAreaVec;
            std::vector<QVector3D> pointOutsideLongNarrowAreaVec;
            //找回狭长区域及其周边附近的点，按照一个个区域单独处理，防止区域之间的干扰，
            //对每个区域中的每个点判断是否落在狭长区域内，落内部则作为支撑点，并过滤附近点。附近点过滤时需要过滤该区域的狭长边缘点。
            float borderOffset = curConfig.configOld.supportParaBar.borderOffset;
            std::vector<std::pair<uint32_t, Scalar>> indexDistances;
            //狭长区域内分组处理，缺点是一个子区域的点对周围靠近的子区域没有影响，优点是当出现镂空表面时，一个子区域不会影响另一个子区域的边缘。另外这种子区域分块处理的性能会比整体处理慢些。
            /*
            for(auto& oneLongNarrowAreaEle:longNarrowStartEndPIndexV)
            {
                int startIndex = oneLongNarrowAreaEle.first+size5;
                int endIndex = oneLongNarrowAreaEle.second+size5;
                std::vector<int> areaAoundPV;
                for(int k=startIndex;k<=endIndex;k++) //取一个狭长区域，得到覆盖的所有点
                {
                    if(selectFlagV[k])
                        continue;
                    Vector centerPTemp;
                    centerPTemp[0] =pointCloud.pts[k].x;
                    centerPTemp[1] = pointCloud.pts[k].y;
                    centerPTemp[2] = pointCloud.pts[k].z;
                    float rTemp = 1.5f*borderOffset;
                    indexDistances.clear();
                    kdtree.radiusSearch(centerPTemp,rTemp*rTemp,indexDistances);
                    for(auto& j:indexDistances)
                    {
                        if(j.first >=size3 && j.first < size5)
                        {
                            areaAoundPV.push_back(j.first);
                        }
                        if(j.first >=startIndex && j.first <=endIndex)
                        {
                            selectFlagV[j.first] = true;
                        }
                    }
                }
                for(int k=startIndex;k<=endIndex;k++)
                {
                    selectFlagV[k] = false;
                }
                for(auto& pIndex:areaAoundPV)
                {
                    selectFlagV[pIndex] = false;
                }
                for(int k=startIndex;k<=endIndex;k++)
                {
                    if(selectFlagV[k])
                        continue;
                    Vector centerPTemp;
                    centerPTemp[0] =pointCloud.pts[k].x;
                    centerPTemp[1] = pointCloud.pts[k].y;
                    centerPTemp[2] = pointCloud.pts[k].z;
                    indexDistances.clear();
                    kdtree.radiusSearch(centerPTemp,0.2f*0.2f,indexDistances); //向内稍微过滤些点
                    for(auto& j:indexDistances)
                    {
                        if(j.first >=size3 && j.first < size5)
                        {
                            selectFlagV[j.first] = true;
                        }
                        if(j.first >=startIndex && j.first <endIndex)
                        {
                            selectFlagV[j.first] = true;
                        }
                    }
                }
                for(int k=startIndex;k<=endIndex;k++)
                {
                    selectFlagV[k] = false;
                }
                flagV.resize(pointCloud.pts.size(),false);
                for(auto& pIndex:areaAoundPV)
                {
                    flagV[pIndex] = true;
                }
                for(auto& pIndex:areaAoundPV)
                {
                    if(selectFlagV[pIndex])
                        continue;
                    selectFlagV[pIndex] = true;
                    TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[pIndex].x*kScale),static_cast<long long>(pointCloud.pts[pIndex].y*kScale) );
                    //bool isInLongNarrowArea = true;
                    bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);

                    if( isInLongNarrowArea)
                    {
                        longNarrowInsideSupportSearchPV.push_back(pIndex);
                        Vector centerPTemp;
                        centerPTemp[0] =pointCloud.pts[pIndex].x;
                        centerPTemp[1] = pointCloud.pts[pIndex].y;
                        centerPTemp[2] = pointCloud.pts[pIndex].z;
                        indexDistances.clear();
                        kdtree.radiusSearch(centerPTemp,supportAreaKdSearchR*supportAreaKdSearchR ,indexDistances); // 1*1  supportAreaKdSearchR*supportAreaKdSearchR
                        for(auto& j:indexDistances)
                        {
                            if(j.first <size5)
                            {
                                selectFlagV[j.first] = true;
                            }
                            else
                            {
                                if( (j.first)>=startIndex &&  (j.first)<=endIndex) //只能设置自己所在的狭长区域的边缘线的状态
                                {
                                    selectFlagV[j.first] = true;
                                }
                            }

                        }
                    }
                    else// 狭长区域周围外围的点，这个点作为种子点把周围同样是外围的点过滤掉，这样减少 是否落在多边形范围内的判断，优化性能
                    {
                        std::set<int> outsideRoundPSet;
                        outsideRoundPSet.insert(pIndex);
                        while(outsideRoundPSet.size()>0)
                        {
                            auto itr = outsideRoundPSet.begin();
                            int seedP = *itr;
                            outsideRoundPSet.erase(itr);
                            selectFlagV[seedP] = true; //已经被作为种子访问过，此后不会再纳入种子
                            Vector centerPTemp;
                            centerPTemp[0] =pointCloud.pts[seedP].x;
                            centerPTemp[1] = pointCloud.pts[seedP].y;
                            centerPTemp[2] = pointCloud.pts[seedP].z;
                            indexDistances.clear();
                            kdtree.radiusSearch(centerPTemp,supportAreaKdSearchR*supportAreaKdSearchR ,indexDistances); // 1*1  supportAreaKdSearchR*supportAreaKdSearchR
                            bool isFindNearestLongNarrowBoundary = false;
                            int nearestLongNarrowBoundaryIndex = -1;
                            for(auto& j:indexDistances)
                            {
                                if(j.first>=startIndex && j.first<=endIndex)
                                {
                                    isFindNearestLongNarrowBoundary = true;
                                    nearestLongNarrowBoundaryIndex = j.first;
                                    break;
                                }
                            }
                            if(isFindNearestLongNarrowBoundary)
                            {
                                OpenMesh::Vec3d centerPTemp1(pointCloud.pts[pIndex].x,pointCloud.pts[pIndex].y,pointCloud.pts[pIndex].z);
                                OpenMesh::Vec3d nearestPTemp1(pointCloud.pts[nearestLongNarrowBoundaryIndex].x,pointCloud.pts[nearestLongNarrowBoundaryIndex].y,pointCloud.pts[nearestLongNarrowBoundaryIndex].z);
                                float disTemp = Math3DHelper::distance(centerPTemp1,nearestPTemp1);
                                float dis = disTemp;
                                if(dis>0.2)
                                    dis -= 0.1f;
                                else
                                    dis *= 0.5f;
                                float disSqr = dis*dis; //保证disSqr 范围内不会出现 狭长区域边缘点
                                indexDistances.clear();
                                kdtree.radiusSearch(centerPTemp,disSqr ,indexDistances); // 1*1  supportAreaKdSearchR*supportAreaKdSearchR
                                for(auto& j:indexDistances)
                                {
                                    if(!selectFlagV[j.first]) //没有被纳入过种子的则纳入种子
                                    {
                                        if(flagV[j.first])
                                        {
                                            outsideRoundPSet.insert(j.first);
                                            TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[j.first].x*kScale),static_cast<long long>(pointCloud.pts[j.first].y*kScale) );
                                            //bool isInLongNarrowArea = true;
                                            bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                                            if(isInLongNarrowArea)
                                                isInLongNarrowArea = isInLongNarrowArea;
                                        }
                                    }
                                }

                            }
                            else
                            {
                                for(auto& j:indexDistances) //全是外围点
                                {
                                    if(!selectFlagV[j.first])
                                    {
                                        if(flagV[j.first])
                                        {
                                            outsideRoundPSet.insert(j.first);
                                            TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[j.first].x*kScale),static_cast<long long>(pointCloud.pts[j.first].y*kScale) );
                                            //bool isInLongNarrowArea = true;
                                            bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                                            if(isInLongNarrowArea)
                                                isInLongNarrowArea = isInLongNarrowArea;
                                        }
                                    }
                                }
                            }
                        }



                    }

                }
            }
        */



            //for(auto& oneLongNarrowAreaEle:longNarrowStartEndPIndexV)
            if(longNarrowStartEndPIndexV.size()>0) //直接当成一个整体对待
            {
                int startIndex = longNarrowStartEndPIndexV[0].first+size5;
                int endIndex = longNarrowStartEndPIndexV[longNarrowStartEndPIndexV.size()-1].second+size5;
                std::vector<int> areaAoundPV;
                for(int k=startIndex;k<=endIndex;k++) //取狭长区域覆盖的所有点
                {
                    if(selectFlagV[k])
                        continue;
                    Vector centerPTemp;
                    centerPTemp[0] =pointCloud.pts[k].x;
                    centerPTemp[1] = pointCloud.pts[k].y;
                    centerPTemp[2] = pointCloud.pts[k].z;
                    float rTemp = 1.5f*borderOffset;
                    indexDistances.clear();
                    kdtree.radiusSearch(centerPTemp,rTemp*rTemp,indexDistances);
                    for(auto& j:indexDistances)
                    {
                        if(j.first >=size3 && j.first < size5)
                        {
                            areaAoundPV.push_back(j.first);
                        }
                        if(j.first >=startIndex && j.first <=endIndex)
                        {
                            selectFlagV[j.first] = true;
                        }
                    }
                }
                for(int k=startIndex;k<=endIndex;k++)
                {
                    selectFlagV[k] = false;
                }
                for(auto& pIndex:areaAoundPV)
                {
                    selectFlagV[pIndex] = false;
                }
                for(int k=startIndex;k<=endIndex;k++)
                {
                    if(selectFlagV[k])
                        continue;
                    Vector centerPTemp;
                    centerPTemp[0] =pointCloud.pts[k].x;
                    centerPTemp[1] = pointCloud.pts[k].y;
                    centerPTemp[2] = pointCloud.pts[k].z;
                    indexDistances.clear();
                    kdtree.radiusSearch(centerPTemp,0.2f*0.2f,indexDistances); //向内稍微过滤些点
                    for(auto& j:indexDistances)
                    {
                        if(j.first >=size3 && j.first < size5)
                        {
                            selectFlagV[j.first] = true;
                        }
                        if(j.first >=startIndex && j.first <endIndex)
                        {
                            selectFlagV[j.first] = true;
                        }
                    }
                }
                for(int k=startIndex;k<=endIndex;k++)
                {
                    selectFlagV[k] = false;
                }
                flagV.resize(pointCloud.pts.size(),false);
                for(auto& pIndex:areaAoundPV)
                {
                    flagV[pIndex] = true;
                }
                for(auto& pIndex:areaAoundPV)
                {
                    if(selectFlagV[pIndex])
                        continue;
                    selectFlagV[pIndex] = true;
                    TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[pIndex].x*kScale),static_cast<long long>(pointCloud.pts[pIndex].y*kScale) );
                    //bool isInLongNarrowArea = true;
                    bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);

                    if( isInLongNarrowArea)
                    {

                        pointInLongNarrowAreaVec.emplace_back(pointCloud.pts[pIndex].x,pointCloud.pts[pIndex].y,0);


                        longNarrowInsideSupportSearchPV.push_back(pIndex);
                        Vector centerPTemp;
                        centerPTemp[0] =pointCloud.pts[pIndex].x;
                        centerPTemp[1] = pointCloud.pts[pIndex].y;
                        centerPTemp[2] = pointCloud.pts[pIndex].z;
                        indexDistances.clear();
                        kdtree.radiusSearch(centerPTemp,supportAreaKdSearchR*supportAreaKdSearchR ,indexDistances); // 1*1  supportAreaKdSearchR*supportAreaKdSearchR
                        for(auto& j:indexDistances)
                        {
                            if(j.first <size5)
                            {
                                selectFlagV[j.first] = true;
                            }
                            else
                            {
                                if( (j.first)>=startIndex &&  (j.first)<=endIndex) //只能设置自己所在的狭长区域的边缘线的状态
                                {
                                    selectFlagV[j.first] = true;
                                }
                            }

                        }


                    }
                    else// 狭长区域周围外围的点，这个点作为种子点把周围同样是外围的点过滤掉，这样减少 是否落在多边形范围内的判断，优化性能
                    {
                        pointOutsideLongNarrowAreaVec.emplace_back(pointCloud.pts[pIndex].x,pointCloud.pts[pIndex].y,0);

                        //这种优化方法存在一个问题，kd搜索到的点是 三维空间点，多边形判断是二维判断，可能三维的点并不在某个狭长区域，但空间投影判断成在多边形范围内，所以这种方法过滤狭长外围的点不合理
                        std::set<int> outsideRoundPSet;
                        outsideRoundPSet.insert(pIndex);
                        while(outsideRoundPSet.size()>0)
                        {
                            auto itr = outsideRoundPSet.begin();
                            int seedP = *itr;
                            outsideRoundPSet.erase(itr);
                            selectFlagV[seedP] = true; //已经被作为种子访问过，此后不会再纳入种子
                            Vector seedPTemp;
                            seedPTemp[0] =pointCloud.pts[seedP].x;
                            seedPTemp[1] = pointCloud.pts[seedP].y;
                            seedPTemp[2] = pointCloud.pts[seedP].z;
                            indexDistances.clear();
                            kdtree.radiusSearch(seedPTemp,supportAreaKdSearchR*supportAreaKdSearchR ,indexDistances); // 1*1  supportAreaKdSearchR*supportAreaKdSearchR
                            bool isFindNearestLongNarrowBoundary = false;
                            int nearestLongNarrowBoundaryIndex = -1;
                            float toNearestLongNarrowPDis = 0.f;
                            for(auto& j:indexDistances)
                            {
                                if(j.first>=startIndex && j.first<=endIndex)
                                {
                                    isFindNearestLongNarrowBoundary = true;
                                    nearestLongNarrowBoundaryIndex = j.first;
                                    toNearestLongNarrowPDis = j.second;
                                    break;
                                }
                            }
                           // if(toNearestLongNarrowPDis<0.1f*0.1f) //这种点可能落在狭长区域边缘上，调试发现这个现象，准确需要调查原因
                              //  continue;
                            if(isFindNearestLongNarrowBoundary)
                            {
                                OpenMesh::Vec3d seedPTemp1(pointCloud.pts[seedP].x,pointCloud.pts[seedP].y,pointCloud.pts[seedP].z);
                                OpenMesh::Vec3d nearestPTemp1(pointCloud.pts[nearestLongNarrowBoundaryIndex].x,pointCloud.pts[nearestLongNarrowBoundaryIndex].y,pointCloud.pts[nearestLongNarrowBoundaryIndex].z);
                                float disTemp = Math3DHelper::distance(seedPTemp1,nearestPTemp1);
                                float dis = disTemp;
                                if(dis>0.2)
                                    dis -= 0.1f;
                                else
                                    dis *= 0.5f;
                                float disSqr = dis*dis; //保证disSqr 范围内不会出现 狭长区域边缘点
                                indexDistances.clear();
                                kdtree.radiusSearch(seedPTemp,disSqr ,indexDistances); // 1*1  supportAreaKdSearchR*supportAreaKdSearchR
                                for(auto& j:indexDistances)
                                {
                                     if(j.first>=startIndex && j.first<=endIndex)
                                         continue;
                                    if(!selectFlagV[j.first]) //没有被纳入过种子的则纳入种子
                                    {
                                        if(flagV[j.first])
                                        {
                                            outsideRoundPSet.insert(j.first);
                                            TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[j.first].x*kScale),static_cast<long long>(pointCloud.pts[j.first].y*kScale) );
                                            //bool isInLongNarrowArea = true;
                                            bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                                            if(isInLongNarrowArea)
                                            {
                                                std::vector<QVector3D> pTempVec;
                                                pTempVec.emplace_back(pointCloud.pts[j.first].x,pointCloud.pts[j.first].y,0);
                                                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointInLongNarrowAreaTempP_";
                                                pathTemp +=QString::number(faceAreaIndex) ;
                                                pathTemp += ".obj";
                                                MeshCommonArg::writePoints( pTempVec,pathTemp.toStdString());
                                                isInLongNarrowArea = isInLongNarrowArea;
                                            }
                                        }
                                    }
                                }

                            }
                            else
                            {
                                for(auto& j:indexDistances) //全是外围点
                                {
                                    if(j.first>=startIndex && j.first<=endIndex)
                                        continue;
                                    if(!selectFlagV[j.first])
                                    {
                                        if(flagV[j.first])
                                        {
                                            outsideRoundPSet.insert(j.first);
                                            TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(pointCloud.pts[j.first].x*kScale),static_cast<long long>(pointCloud.pts[j.first].y*kScale) );
                                            //bool isInLongNarrowArea = true;
                                            bool isInLongNarrowArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(longNarrowAreaPolygonVec, polygonP);
                                            if(isInLongNarrowArea)
                                            {
                                                std::vector<QVector3D> pTempVec;
                                                pTempVec.emplace_back(pointCloud.pts[j.first].x,pointCloud.pts[j.first].y,pointCloud.pts[j.first].z);
                                                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointInLongNarrowAreaTempP_";
                                                pathTemp +=QString::number(faceAreaIndex) ;
                                                pathTemp += ".obj";
                                                MeshCommonArg::writePoints( pTempVec,pathTemp.toStdString());
                                                isInLongNarrowArea = isInLongNarrowArea;
                                            }
                                        }
                                    }
                                }
                            }
                        }





                    }

                }
            }






            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointInLongNarrowAreaVec_";
            pathTemp +=QString::number(faceAreaIndex) ;
            pathTemp += ".obj";
            //MeshCommonArg::writePoints( pointInLongNarrowAreaVec,pathTemp.toStdString());
            pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointOutsideLongNarrowAreaVec_";
            pathTemp +=QString::number(faceAreaIndex) ;
            pathTemp += ".obj";
            //MeshCommonArg::writePoints( pointOutsideLongNarrowAreaVec,pathTemp.toStdString());


        }
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        float rSpR = 0.f;
        float innerPToBoundayDisScale =  TreeSupportConfigHelper::treeSupportConfig.innerPToBoundayDisScale;  //0.5f; // 0.5;// 1.0;// 0.8;
        float innerPToBoundayDisScale2 = innerPToBoundayDisScale;
        if(t<size0)//寻找偏置消失的狭长区域中的支撑点
        {
            //borderOffset = shrinkPIndex2OffsetMap[t];
            //borderOffset = 0;///""""
             rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq =rSpR*rSpR;
        }
        if(t>=size0 && t<size1)
        {
            //rSq = (borderOffset*3)*(borderOffset*3);//???以多大的半径搜索可以合适地过滤外边缘点，同时还需要考虑最终还是否需要检测采样点是否落在多边形范围内？？？？
            //float r = borderOffset + innerPToBoundayDisScale* boundarAanchDis; //缩进距离，再加上内层边缘线按照0.5倍锚点间距过滤的距离
            //borderOffset = shrinkPIndex2OffsetMap[t-size0]; //存在自适应缩小的偏置 , shrinkPreBoundarySupportTipVec 目前没有对它做排序，所以map表可以正常使用
            rSpR = borderOffset + innerPToBoundayDisScale2* boundarAanchDis;
            rSq = rSpR*rSpR; //改成空间上的borderOffset 间距，再取消偏置后的边缘检测，否则这个最外层边缘的过滤搜索半径很难确定。

        }
        if( (t >= (size2) && t<(size3)) ) //内侧边缘线，如果没有缩进则内侧外侧是同一个边缘，用 0.5锚点间距进行过滤
        {
            float scale2 = 1.0 ;// 1.0; // 要保证边缘点之间不能太密集，边缘点之间保持 boundarAanchDis间距，但又允许内部点可以距离靠近为 0.5*boundarAanchDis
            rSpR = scale2*boundarAanchDis;
            rSq = rSpR*rSpR;
        }
        if((t>=size1&&t<(size2))  ||
               (t >= (size3) && t<(size4)) )
        {
            rSpR = lowestAreaKdSearchR;
            rSq = rSpR*rSpR; //最低面子区域中的插点密度
        }
        if( (t >= (size4) && t<(size5)) )
        {
            rSpR = supportAreaKdSearchR;
            rSq = rSpR*rSpR;
        }
        if(t>=size5 && t<size6)
        {
            rSpR = boundarAanchDis;
             rSq = rSpR*rSpR;
        }

        /*
        float distest = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.2728,   6.69827,   15.9443) );
        if(distest < 1e-3)
            distest = distest;
        float distest2 = Math3DHelper::distance(QVector3D(centerP[0],centerP[1],centerP[2]), QVector3D(-10.605983734,  9.015324,  16.658031) );
        if(distest2 < 1e-3)
            distest2 = distest2;
        float distest22Temp = Math3DHelper::distance(QVector3D(-10.2728,   6.69827,   15.9443), QVector3D(-10.605983734,  9.015324,  16.658031) );
*/
        if( t<size0)
        {

        }
        else if(t>=size0 && t<size1)//外侧边缘过滤，当前点也需要过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            selectFlagV[t] = true;
            shrinkPreBoundaryFilterPointIndexV.push_back(t);
            for(auto& j:indexDistances)
            {
                if(j.first<size0 || (j.first>=size2 && j.first<size3)  || (j.first>=size5 && j.first<size6)) //不去影响这三类偏置线上的点，当前偏置线shrinkPreBoundarySupportTipVec 可以过滤；邻近点
                    continue; //|| (j.first>=size2 && j.first<size3) 不影响内部偏置线 boundarySupportTipVec
                selectFlagV[j.first] = true;
            }
        }
        else if(t>=size1 && t<size2) //必须有这种区间，可以什么也不做
        {
            remainSupportTipIndexV.push_back(t);
            selectFlagV[t] = true;
        }
        else if( (t >= (size2) && t<(size3))  ) //边缘上的上点, 如果是边缘点，那么边缘点周围的点需要判断是否也是边缘点，如果周围点是边缘点则保持距离锚点半径进行过滤，如果是边缘内部的点则保持0.5倍锚点半径进行过滤
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances) //对于内侧边缘线内部的点，只要这个点没有被内侧边缘kd半径过滤，那么就一定会被遍历到，遍历这种点时，半径会可能搜索到内侧边缘线上的点，这时selectFlagV[j.first] = true;也没关系，因为内侧边缘点已经早前加入了 remainSupportTipIndexV
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }*/
                if(! (j.first >= (size2) && j.first<(size3)))//如果不是内侧边缘线
                {
                    //内偏置线周围点的过滤，注意尖角形态偏置缩进时，内偏置外仍旧会在尖角附近有支撑，这类支撑点按照狭长区域逻辑处理，此处能保证内偏置线外围一定距离不会有支撑
                    if(j.second < (innerPToBoundayDisScale* boundarAanchDis)*(innerPToBoundayDisScale* boundarAanchDis)) //靠近内侧边缘scale* boundarAanchDis 距离内的点过滤，超出这个距离的保留允许靠近
                    {
                        selectFlagV[j.first] = true;
                    }
                }
                else
                {
                     selectFlagV[j.first] = true; //内侧边缘线上的点保持锚点间距过滤
                }
            }
        }
        else if(t>=size3 && t<size5)
        {
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances);
            remainSupportTipIndexV.push_back(t); // filterSupportTipIndexV 被选中的点
            for(auto& j:indexDistances)
            {
                /*
                if(distest < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest3 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.605983734,  9.015324,  16.658031) );
                    if(distest3 < 1e-3)
                        distest3 = distest3;
                }
                else if(distest2 < 1e-3)
                {
                    KdTree::Point rangeP = pointCloud.pts[j.first];
                    float distest4 = Math3DHelper::distance(QVector3D(rangeP.x,rangeP.y,rangeP.z), QVector3D(-10.2728,   6.69827,   15.9443) );
                    if(distest4 < 1e-3)
                        distest4 = distest4;
                }
                */
                //selectFlagV[j.first] = true; //""""""

                if(j.first >= size5) //保留 allLongNarrowSupportTipVec 边缘线, 如果这样做的话， R_E_R_F-01 模型的 allLongNarrowSupportTipVec 存在 十万多个点，会影响后期 combineAllAreaTip 的效率
                {

                }
                else
                {
                    selectFlagV[j.first] = true; //当遍历到狭长区域内部的采样点时，会半径范围过滤周边的所有点，包括 allLongNarrowSupportTipVec 中的点

                }
            }
        }
        else // 最后对狭长区域找回支撑点，找狭长区域内部的点。
        {

            if(selectFlagV[t]) //被周围支撑区域内部的点过滤的  边缘点，这种边缘点也不考虑
                continue;
             //rSq = 0.2f*0.2f;
            indexDistances.clear();
            kdtree.radiusSearch(centerP,rSq,indexDistances); //狭长区域边缘点
            longNarrowSupportTipIndexAddV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
            }


        }

    }

    for(auto& supportTipIndex:longNarrowInsideSupportSearchPV)
    {
        //continue;
        SupportTip p;
         if(supportTipIndex>=size3 && supportTipIndex < size4)
         {
             p = lowestFaceSamplingPointV[supportTipIndex-size3];
             areaFliterTipOut.push_back(p);
         }
         if(supportTipIndex>=size4 && supportTipIndex < size5)
         {
             p = supportFaceSamplingPointV[supportTipIndex-size4];
             areaFliterTipOut.push_back(p);
         }
    }
    for(auto& supportTipIndex:longNarrowSupportTipIndexAddV)
    {
        //continue;
        SupportTip p;
         if(supportTipIndex>=size5 && supportTipIndex < size6) //外边缘，且缩进导致丢失的狭长区域边缘补充添加支撑，实在是狭长区域内部无法加上支撑，太窄了
         {
             p = allLongNarrowSupportTipVec[supportTipIndex-size5];
             areaFliterTipOut.push_back(p); //"""""  与 noDivedLongNarrowSupportTipIndexV 有重复采样，暂时关闭这个
         }

    }

   for(auto& supportTipIndex:remainSupportTipIndexV)
    {
      // if(supportTipIndex==1353)
         //  supportTipIndex = supportTipIndex;
       SupportTip p;
       if(supportTipIndex < size0)
       {
           p = noDivideOffsetBoundarySupportTipVec[supportTipIndex];
       }
        else if(supportTipIndex < size1)
        {
            p = shrinkPreBoundarySupportTipVec[supportTipIndex-size0];
        }
        else if(supportTipIndex < (size2))
        {
            p = lowestFaceAreaFilterLowestVertSupportTipVec[supportTipIndex-size1];
        }
        else if(supportTipIndex < (size3))
        {

            p = boundarySupportTipVec[supportTipIndex-(size2)];
            p.attrChild = boundaryTipType; //标记边缘点类型，用于后续流程做互斥处理时，通过这个属性调节互斥半径
        }
        else if(supportTipIndex < (size4))
        {
            p = lowestFaceSamplingPointV[supportTipIndex-(size3)];
        }
        else if(supportTipIndex < (size5))
        {
            p = supportFaceSamplingPointV[supportTipIndex-(size4)];
        }
       else if(supportTipIndex < (size6))
       {
           p = allLongNarrowSupportTipVec[supportTipIndex-(size5)];
       }
       /*
        //SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : supportFaceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        //classifyContoursPolygonVec 若果存在缩进则是缩进后的边缘线
        if( std::find(noDivedLongNarrowAreaIndexV.begin(),noDivedLongNarrowAreaIndexV.end(),supportTipIndex) != noDivedLongNarrowAreaIndexV.end())
        {
            areaFliterTipOut.push_back(p); //不能对所有点都考虑用落在多边形内部检测，因为狭长区域原本丢失的区域重新添加了支撑点，这类支撑点不会落在多边形内
        }
        else
        {
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进导致消失，这种区域只有一层外边缘，这种区域上的采样点落在扩张后得到的边缘外的点比较多，需要做点落在多边形区域内的判断。
            {
                areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
            }
        }
        */

       TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
       bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
       if( isInArea) //存在支撑区域完成扩张后比较小，继续缩进仍旧没有消失，这种区域有内外边缘，扩张过滤的那块区域中也可能有采样点作为支撑点，所以需要判断是否落在多边形区域内。
       {
           areaFliterTipOut.push_back(p);//偏置过滤剩下的悬垂面支撑点
       }
       else
       {
         isInArea = isInArea;
       }
       // areaFliterTipOut.push_back(p); //做过扩张过滤的区域，整个支撑区域有采样点，扩张后剩余的区域假定没能做缩进，那么会被当做狭长区域对待，这种区域采样到的支撑点要么在内部，要么在边缘，所以不用再像之前老版本那样判断支撑点是否落在多边形范围内
    }

    return true;
}


bool TreeSupportSearchTip::filterAreaTips(std::vector<SupportTip>& boundarySupportTipVec,std::vector<SupportTip>& supportFaceSamplingPointV,float supportAreaKdSearchR,std::vector<TreeSupportLib_ClipperLib::Paths>& classifyContoursPolygonVec,std::vector<SupportTip>& areaFliterTipOut)
{
    constexpr float kScale = 1.0e6f;
    KdTree kdtree;
    KdTree::PointCloud pointCloud;
    //先保证边缘一定有支撑点
    for_each(boundarySupportTipVec.begin(),boundarySupportTipVec.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    for_each(supportFaceSamplingPointV.begin(),supportFaceSamplingPointV.end(),[&](const SupportTip& p){
        KdTree::Point kdp ;
        kdp.x = p.point[0];
        kdp.y = p.point[1];
        kdp.z = p.point[2];
        pointCloud.pts.push_back(kdp);
    });

    kdtree.buildIndex(pointCloud);
    std::vector<bool> selectFlagV(pointCloud.pts.size(),false);//插值密度自动设置成 锚点间距的一半即可。
    std::vector<int> filterSupportTipIndexV; //需要插入边缘点，这样才能提速，六月芒星，插值密度是0.1 ，60秒生成支撑点。
    for(int t=0;t<pointCloud.pts.size();t++) //这种写法对于边缘外的采样点计算效率慢，所以速度上并没有充分提升，需要在边缘优先插入点，优先进行kdtree过滤，就会优先被保留下来。
    {
        if(selectFlagV[t])
            continue;
        std::vector<std::pair<uint32_t, Scalar>> indexDistances;
        Vector centerP;
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float rSq = supportAreaKdSearchR*supportAreaKdSearchR; //这个值不该写死
        kdtree.radiusSearch(centerP,rSq,indexDistances);


        filterSupportTipIndexV.push_back(t);
        for(auto& j:indexDistances)
        {
            selectFlagV[j.first] = true;
        }
    }

   for(auto& supportTipIndex:filterSupportTipIndexV)
    {
        SupportTip p;
        if(supportTipIndex<(boundarySupportTipVec.size()) )
        {
            p = boundarySupportTipVec[supportTipIndex ];
        }
        else if( supportTipIndex<(boundarySupportTipVec.size()+ supportFaceSamplingPointV.size())  )
        {
            p = supportFaceSamplingPointV[ supportTipIndex- boundarySupportTipVec.size() ];
        }
        TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
        bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
        if(isInArea)
        {
            //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
            areaFliterTipOut.push_back(p);
        }
    }

    return true;
}
//找出的支撑线是网状的，一个探测种子半边可以反向探测，每次探测到的线都是独立的线，所以这些独立线之间可能有公共的点。

//第一步做简单一些，只考虑一片联通的元素和另一片联通的元素是否存在片与片的联通关系，有联通关系，则两个片内部的顶点需要考虑空间距离，没有联通关系则两个片的点不考虑空间关系。
//局部最低点虽然不在局部最低线上，但局部最低点的周围在局部最低线的周围，这种情况可以先不考虑，大不了这种情况下的点不做过滤，让支撑在这个位置密集些。

bool TreeSupportSearchTip::calSpaceRelation(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMap,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportDunPaiFaceVV,VertLineFaceRelation& relationOut)
{

    std::map<OpenMesh::VertexHandle,int >& lowestVertToLowestLineMap = relationOut.lowestVertToLowestLineMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToLowestFaceMap= relationOut.lowestVertToLowestFaceMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToLowestFaceStrictMap= relationOut.lowestVertToLowestFaceStrictMap;
    std::map<int,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestLineToLowestFaceMap= relationOut.lowestLineToLowestFaceMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToSupportFaceMap= relationOut.lowestVertToSupportFaceMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToSupportFaceStrictMap= relationOut.lowestVertToSupportFaceStrictMap;
    std::map<int,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestLineToSupportFaceMap= relationOut.lowestLineToSupportFaceMap;
    std::map<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> ,ItrCmp>& lowestFaceToSupportFaceMap= relationOut.lowestFaceToSupportFaceMap;

    std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToDunpaiFaceMap= relationOut.lowestVertToDunpaiFaceMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToDunpaiFaceStrictMap= relationOut.lowestVertToDunpaiFaceStrictMap;
    std::map<int,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestLineToDunpaiFaceMap= relationOut.lowestLineToDunpaiFaceMap;
    std::map<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator>,ItrCmp >& lowestFaceToDunpaiFaceMap= relationOut.lowestFaceToDunpaiFaceMap;
    std::map<std::set<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator>,SupportFaceItrCmp >& supportFaceToDunpaiFaceMap= relationOut.supportFaceToDunpaiFaceMap;

    //构建局部最低点与局部最低线的空间关系
    std::vector<std::set<OpenMesh::VertexHandle>> lowestLineVertSVec;
    for(auto& lowestEdgeV :lowestEdgeVV) //lowestLineVertSVec的元素 对应 lowestEdgeVV 中的一组线的点
    {
        std::set<OpenMesh::VertexHandle> lowestLineVertSTemp;
        for(auto& lineTemp:lowestEdgeV)
        {
            for(auto& hf:lineTemp)
            {
                OpenMesh::VertexHandle toV = mesh.to_vertex_handle(hf);
                lowestLineVertSTemp.insert(toV);
            }
            lowestLineVertSTemp.insert(mesh.from_vertex_handle(lineTemp[0]));
        }
        lowestLineVertSVec.push_back(std::move(lowestLineVertSTemp));
    }
    for(auto& lowestVert :lowestVertV) //构建点线空间关系  , 最低点完全落在最低线上的情况
    {
        for(int i=0;i<lowestLineVertSVec.size();i++)
        {
            if(lowestLineVertSVec[i].find(lowestVert) != lowestLineVertSVec[i].cend())
            {
                //lowestVertToLowestLineMap[lowestVert] = lowestEdgeVV.begin()+i;
                lowestVertToLowestLineMap[lowestVert] = i;
            }
        }
    }
    isStopTipSearch();
    //构建最低点，最低线与最低面的关系
    auto supportLowestFaceVVItr = supportLowestFaceVV.begin();
    int groupId=1;
    std::map<OpenMesh::FaceHandle,int> oldfaceTextureMap;
    std::map<int,std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> idToLowestFaceVVItrMap;
    int oldTextureIndex = -1;
    while(supportLowestFaceVVItr != supportLowestFaceVV.end())//对最低面打上标识
    {
        for(auto& faceTemp: *supportLowestFaceVVItr )
        {
            oldTextureIndex = mesh.texture_index(faceTemp);
            oldfaceTextureMap[faceTemp] = oldTextureIndex;
            mesh.set_texture_index(faceTemp,GROUP_NUM_RELEATION_INIT+groupId);
        }
        idToLowestFaceVVItrMap[groupId] = supportLowestFaceVVItr;
        supportLowestFaceVVItr++;
        groupId++;
    }
    int textureTemp = -1;
    for(auto& ele:lowestVertToRangeFaceMap)// 最低点与最低面关系，
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToLowestFaceGroupItrSet;
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToLowestFaceGroupStrictItrSet;

        for(auto& faceTemp:ele.second) //最低点的球体范围内衔接有 最低面，则认为该最低点邻接最低面，但实际中最低面有着与最低点同等的重要性，都不允许悬空加不上支撑，所以做空间排它性时不要对它们之间做排他处理。
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToLowestFaceGroupItrSet.push_back(idToLowestFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToLowestFaceGroupItrSet.size()>0)
            lowestVertToLowestFaceMap[ele.first] = std::move(lowestVertRangeToLowestFaceGroupItrSet); //一个局部最低点周围 可以与多个局部最低面相邻
        for(auto faceTemp:mesh.vf_range(ele.first)) //严格的最低点与 最低面的关系, 最低点落在最低面上
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToLowestFaceGroupStrictItrSet.push_back(idToLowestFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToLowestFaceGroupStrictItrSet.size()>0)
            lowestVertToLowestFaceStrictMap[ele.first] = std::move(lowestVertRangeToLowestFaceGroupStrictItrSet); //一个局部最低点周围 可以与多个局部最低面相邻


    }
    for(auto& ele:lowestLinesToRangeFaceMap)// 最低线周围区域  与 最低面的关系
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestLineRangeToLowestFaceGroupItrSet;

        for(auto& lineRangFacePairEle:ele.second)
        {
            for(auto& faceTemp:lineRangFacePairEle.second)
            {
                textureTemp = mesh.texture_index(faceTemp);
                if(textureTemp > GROUP_NUM_RELEATION_INIT)
                {
                    lowestLineRangeToLowestFaceGroupItrSet.push_back(idToLowestFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

                }
            }
        }
        if(lowestLineRangeToLowestFaceGroupItrSet.size()>0)
            lowestLineToLowestFaceMap[ele.first] = std::move(lowestLineRangeToLowestFaceGroupItrSet);//一个局部最低线联通体的周围 可以与多个局部最低面相邻
    }
    isStopTipSearch();
    for(auto& ele:oldfaceTextureMap)
    {
        mesh.set_texture_index(ele.first,ele.second);
    }
    //构建局部最低点，局部最低线，局部最低面 与悬垂面之间的空间关系
    auto supportFaceVVItr = supportFaceVV.begin();
    int groupId2=1;
    std::map<OpenMesh::FaceHandle,int> oldfaceTextureMap2;
    std::map<int,std::set<std::vector<OpenMesh::FaceHandle>>::iterator> idToSupportFaceVVItrMap;
    int oldTextureIndex2 = -1;
    while(supportFaceVVItr != supportFaceVV.end()) //悬垂面初始化
    {
        for(auto& faceTemp: *supportFaceVVItr )
        {
            oldTextureIndex2 = mesh.texture_index(faceTemp);
            oldfaceTextureMap2[faceTemp] = oldTextureIndex2;
            mesh.set_texture_index(faceTemp,GROUP_NUM_RELEATION_INIT+groupId2);
        }
        idToSupportFaceVVItrMap[groupId2] = supportFaceVVItr;
        supportFaceVVItr++;
        groupId2++;
    }
    isStopTipSearch();
    int textureTemp2 = -1;
    for(auto& ele:lowestVertToRangeFaceMap) // 最低点周围（或严格的最低点）  与 悬垂面 关系
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToSupportFaceGroupItrSet;
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToSupportFaceGroupStrictItrSet;

        for(auto& faceTemp:ele.second)// 最低点周围  与 悬垂面 关系
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToSupportFaceGroupItrSet.size()>0)
            lowestVertToSupportFaceMap[ele.first] = std::move(lowestVertRangeToSupportFaceGroupItrSet); //一个局部最低点周围 可以与多个悬垂面相邻

        for(auto faceTemp:mesh.vf_range(ele.first)) //严格的最低点与 悬垂区域的关系
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToSupportFaceGroupStrictItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToSupportFaceGroupStrictItrSet.size()>0)
            lowestVertToSupportFaceStrictMap[ele.first] = std::move(lowestVertRangeToSupportFaceGroupStrictItrSet); //一个局部最低点周围 可以与多个局部最低面相邻

    }
    for(auto& ele:lowestLinesToRangeFaceMap)// 最低线周围与  悬垂区域关系
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestLineRangeToSupportFaceGroupItrSet;

        for(auto& lineRangFacePairEle:ele.second)
        {
            for(auto& faceTemp:lineRangFacePairEle.second)
            {
                textureTemp = mesh.texture_index(faceTemp);
                if(textureTemp > GROUP_NUM_RELEATION_INIT)
                {
                    lowestLineRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

                }
            }
        }
        if(lowestLineRangeToSupportFaceGroupItrSet.size()>0)
            lowestLineToSupportFaceMap[ele.first] = std::move(lowestLineRangeToSupportFaceGroupItrSet);//一个局部最低线联通体的周围 可以与多个悬垂面相邻
    }
    isStopTipSearch();
    //for(auto& lowestFaceArea: supportLowestFaceVV)
    std::vector<std::vector<OpenMesh::FaceHandle>>::iterator supportLowestFaceVVItr2 = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr2 != supportLowestFaceVV.end())
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestFaceRangeToSupportFaceGroupItrSet;
        std::set<int> idToSupportFaceVVItrMapKeySet;
        for(auto& faceTemp:*supportLowestFaceVVItr2) //最低面区域邻接面片区域
        {
            for(const auto& fRange:mesh.ff_range(faceTemp))
            {
                textureTemp = mesh.texture_index(fRange);
                if(textureTemp > GROUP_NUM_RELEATION_INIT)
                {
                    idToSupportFaceVVItrMapKeySet.insert(textureTemp - GROUP_NUM_RELEATION_INIT);
                }
            }

        }
        for(auto& indexTemp:idToSupportFaceVVItrMapKeySet)
        {
            lowestFaceRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[indexTemp] );
        }
        if(lowestFaceRangeToSupportFaceGroupItrSet.size()>0)
            lowestFaceToSupportFaceMap[supportLowestFaceVVItr2] = std::move(lowestFaceRangeToSupportFaceGroupItrSet);
        supportLowestFaceVVItr2++;
    }
    for(auto& ele:oldfaceTextureMap2)
    {
        mesh.set_texture_index(ele.first,ele.second);
    }
    isStopTipSearch();


    ////////******************************
    ///     //构建局部最低点，局部最低线，局部最低面 ,悬垂面 与 盾牌区域之间的空间关系
    auto supportDunpaiFaceVVItr = supportDunPaiFaceVV.begin();
    int groupId3=1;
    std::map<OpenMesh::FaceHandle,int> oldfaceTextureMap3;
    std::map<int,std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> idToSupportDunpaiFaceVVItrMap;
    int oldTextureIndex3 = -1;
    while(supportDunpaiFaceVVItr != supportDunPaiFaceVV.end()) //盾牌初始化
    {
        for(auto& faceTemp: *supportDunpaiFaceVVItr )
        {
            oldTextureIndex3 = mesh.texture_index(faceTemp);
            oldfaceTextureMap3[faceTemp] = oldTextureIndex3;
            mesh.set_texture_index(faceTemp,GROUP_NUM_RELEATION_INIT+groupId3);
        }
        idToSupportDunpaiFaceVVItrMap[groupId3] = supportDunpaiFaceVVItr;
        supportDunpaiFaceVVItr++;
        groupId3++;
    }
    isStopTipSearch();
    int textureTemp3 = -1;
    for(auto& ele:lowestVertToRangeFaceMap) // 最低点周围（或严格的最低点）  与 悬垂面 关系
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToSupportDunpaiGroupItrSet;
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToSupportDunpaiGroupStrictItrSet;

        for(auto& faceTemp:ele.second)// 最低点周围  与 悬垂面 关系
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToSupportDunpaiGroupItrSet.push_back(idToSupportDunpaiFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToSupportDunpaiGroupItrSet.size()>0)
            lowestVertToDunpaiFaceMap[ele.first] = std::move(lowestVertRangeToSupportDunpaiGroupItrSet); //一个局部最低点周围 可以与多个悬垂面相邻

        for(auto faceTemp:mesh.vf_range(ele.first)) //严格的最低点与 悬垂区域的关系
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToSupportDunpaiGroupStrictItrSet.push_back(idToSupportDunpaiFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToSupportDunpaiGroupStrictItrSet.size()>0)
            lowestVertToDunpaiFaceStrictMap[ele.first] = std::move(lowestVertRangeToSupportDunpaiGroupStrictItrSet); //一个局部最低点周围 可以与多个局部最低面相邻

    }
    for(auto& ele:lowestLinesToRangeFaceMap)// 最低线周围与 盾牌区域关系
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestLineRangeToSupportDunpaiGroupItrSet;

        for(auto& lineRangFacePairEle:ele.second)
        {
            for(auto& faceTemp:lineRangFacePairEle.second)
            {
                textureTemp = mesh.texture_index(faceTemp);
                if(textureTemp > GROUP_NUM_RELEATION_INIT)
                {
                    lowestLineRangeToSupportDunpaiGroupItrSet.push_back(idToSupportDunpaiFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

                }
            }
        }
        if(lowestLineRangeToSupportDunpaiGroupItrSet.size()>0)
            lowestLineToDunpaiFaceMap[ele.first] = std::move(lowestLineRangeToSupportDunpaiGroupItrSet);//一个局部最低线联通体的周围 可以与多个悬垂面相邻
    }
    isStopTipSearch();
    //for(auto& lowestFaceArea: supportLowestFaceVV)
    std::vector<std::vector<OpenMesh::FaceHandle>>::iterator supportLowestFaceVVItr3 = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr3 != supportLowestFaceVV.end()) //最低面 与 盾牌区域的关系
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestFaceRangeToSupportFaceGroupItrSet;

        for(auto& faceTemp:*supportLowestFaceVVItr3) // 此处存在不合理，最低面的周围面片如果是 悬垂面那么才有领接关系，这段代码没有体现最低面的周围面片性质
        {
            textureTemp = mesh.texture_index(faceTemp); //最低面区域有面片包含于 盾牌区域，而不是考虑那种最低面边缘衔接盾牌区域的情形
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestFaceRangeToSupportFaceGroupItrSet.push_back(idToSupportDunpaiFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

            }
        }
        if(lowestFaceRangeToSupportFaceGroupItrSet.size()>0)
            lowestFaceToDunpaiFaceMap[supportLowestFaceVVItr3] = std::move(lowestFaceRangeToSupportFaceGroupItrSet);
        supportLowestFaceVVItr3++;
    }
    std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr3 = supportFaceVV.begin();
    while(supportFaceVVItr3 != supportFaceVV.end()) //最低面 与 盾牌区域的关系
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> supportFaceRangeToDunpaiFaceGroupItrSet;

        for(auto& faceTemp:*supportFaceVVItr3)
        {
            textureTemp = mesh.texture_index(faceTemp); //悬垂面区域有面片包含于 盾牌区域，而不是考虑那种最低面边缘衔接盾牌区域的情形
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                supportFaceRangeToDunpaiFaceGroupItrSet.push_back(idToSupportDunpaiFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

            }
        }
        if(supportFaceRangeToDunpaiFaceGroupItrSet.size()>0)
            supportFaceToDunpaiFaceMap[supportFaceVVItr3] = std::move(supportFaceRangeToDunpaiFaceGroupItrSet);
        supportFaceVVItr3++;
    }


    for(auto& ele:oldfaceTextureMap3)
    {
        mesh.set_texture_index(ele.first,ele.second);
    }
    isStopTipSearch();

    return true;
}

