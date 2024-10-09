
#include "TreeSupportSearchTip.h"
#include "TreeSupportConfigHelper.h"
#include "omp.h"
#include "Utils/CustomUtils.h"
#include <QQuaternion>

float SupportTipComparator::_distance = 0.f;
VertLineFaceRelation SupportTipComparatorWithRelation::relation;
float SupportTipComparatorWithRelation::_distance = 0.f;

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
void TreeSupportSearchTip::initTreeSupportSearchTip(TreeSupportCollisionHelper* collisionCheckHelplerTemp)
{
    collisionCheckHelpler = collisionCheckHelplerTemp;
}

bool TreeSupportSearchTip::filterLowestPoint(MyMesh& mesh,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV)
{
    //分类 allFaceSet
    std::vector<OpenMesh::VertexHandle> supportVertVFilter;
    int groupNumInit  = LOWEST_FACE_INDEX;
    int groupNum = groupNumInit;
    std::map<OpenMesh::FaceHandle,int> faceTextrueMap;
    for(int i=0;i<supportLowestFaceVV.size();i++)
    {
        LowestFaceAreaDescribe& des = supportLowestFaceDesV[i];
        //这是鲍工改动我的代码
//        if(!des.isImpendency &&des.isOffsetDisapear) //非悬空且偏置消失的最低面不用于过滤最低点，也就是这种区域的最低点要保留下来
//            continue;
        //这是我写的
        if(!des.isImpendency &&des.isOffsetDisapear) //非悬空且偏置消失的最低面不用于过滤最低点，也就是这种区域的最低点要保留下来
            continue;
        std::vector<OpenMesh::FaceHandle>& faceV = supportLowestFaceVV[i];
        for(auto& facetemp:faceV)
        {
            faceTextrueMap[facetemp] = mesh.texture_index(facetemp);
            mesh.set_texture_index(facetemp,groupNumInit);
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
    for(auto& vert:supportVertV)
    {
        bool isOnLowestFace = false;
        for(const auto& face: mesh.vf_range(vert))
        {
            if(mesh.texture_index(face)==LOWEST_FACE_INDEX)
            {
                supportVertVFilter.push_back(vert);
                isOnLowestFace = true;
                break;
            }
        }
        if(!isOnLowestFace)
        {
            supportVertVTemp.push_back(vert);
        }
    }
    supportVertV = supportVertVTemp;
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

bool TreeSupportSearchTip::searchSupportArea( MyMesh& mesh, GeomTrianglesType type,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMap,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>>& lowestLinesToRangeFaceMap)
{
    searchSupportArea( mesh,  type, supportFaceVV, supportEdgeVV, supportVertV, supportLowestFaceVV, supportLowestFaceDesV);

    for(int t=0;t<supportVertV.size();t++)
    //for(auto& vertTemp:lowestVertV)
    {
        OpenMesh::VertexHandle& vertTemp = supportVertV[t];
        std::vector<SupportTip> vertAroundTip;
        std::set<OpenMesh::FaceHandle> faceInBallVec;
        searchLowestVertAroundFaces(mesh, vertTemp,faceInBallVec);
#pragma omp critical(noConcurrentArea)
        {
            lowestVertToRangeFaceMap[vertTemp] = std::move(faceInBallVec);
        }

    }

#pragma omp parallel for
    for(int i=0;i<supportEdgeVV.size();i++)
    {
        auto& lineSetTemp = supportEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        searchLowestLineAroundFaces(mesh,lineSetTemp,lineRangeFaceV);
#pragma omp critical(noConcurrentArea)
        {
            lowestLinesToRangeFaceMap[i] = std::move(lineRangeFaceV);
        }


    }
    return true;
}

bool TreeSupportSearchTip::searchSupportArea( MyMesh& mesh, GeomTrianglesType type,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& supportEdgeVVV,std::vector<OpenMesh::VertexHandle>& supportVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV)
{


    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();

    start_timer();
    findSupportFacesArea(mesh,m_supportFaceSMap[type],supportFaceVV); //得到各个需要支撑的面片区域
    end_timer("searchSupportArea seperatorFaces time==");
    findLowestVertFast(mesh, m_bigDegreeDownFaceSMap[type],m_supportFaceSMap[type],m_lowestFaceSMap[type],supportVertV);
    //std::vector<OpenMesh::VertexHandle> supportVertV2;
    //findLowestVert(mesh, m_bigDegreeDownFaceSMap[type],m_supportFaceSMap[type],supportVertV2);
    //std::cout<<"size1 size2=="<< supportVertV.size() <<"  "<<supportVertV2.size()<<std::endl;
    end_timer("searchSupportArea findLowestVert time==");
    findSupportLineFast(mesh,m_bigDegreeDownFaceSMap[type], m_supportFaceSMap[type],m_lowestFaceSMap[type],supportEdgeVVV);
    std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>> supportEdgeVVV2;
    //findSupportLine(mesh,m_bigDegreeDownFaceSMap[type], m_supportFaceSMap[type],supportEdgeVVV2);

    end_timer("searchSupportArea findSupportLine time==");
    //findLowestFace_BHX(mesh,m_lowestFaceSMap[type], supportLowestFaceVV,supportLowestFaceDesV);
    findLowestFace(mesh,m_lowestFaceSMap[type], supportLowestFaceVV,supportLowestFaceDesV);
    end_timer("searchSupportArea findLowestFace time==");
    filterLowestPoint(mesh,supportVertV, supportLowestFaceVV,supportLowestFaceDesV);
    end_timer("searchSupportArea filterLowestPoint time==");


    // supportVertV.clear();
    // supportEdgeVVV.clear();
    // supportLowestFaceVV.clear();

#ifdef NEED_LOG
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
    std::set<OpenMesh::FaceHandle> supportFaceSet;
    for(auto& area:supportFaceVV)
    {
        for(auto& faceTemp:area)
        {
            supportFaceSet.insert(faceTemp);
        }
    }
    MeshCommonArg::writeOutFaceSet(mesh,supportFaceSet,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportFaceSet.stl");
    std::vector<QVector3D> pointVec;
    for(auto& vertTemp:supportVertV)
    {
        OpenMesh::Vec3d p = mesh.point(vertTemp);
        pointVec.emplace_back(p[0],p[1],p[2]);
    }
//    MeshCommonArg::writePoints( pointVec,"E:\\test_output\\supportLowestPoint.obj");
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
//    MeshCommonArg::writePoints( lineVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLine.obj");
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
//    MeshCommonArg::writePoints( lineVec2,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLine2.obj");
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
    //MeshCommonArg::writePoints( lineVecFilter,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportLowestLineFilter.obj");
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

bool TreeSupportSearchTip::findSupportFacesArea(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVVTemp;  //内部设置局部变量，释放set时会影响效率
    seperatorFaces(mesh,SUPPORT_FACE_INDEX,supportFaceSet,supportFaceVVTemp); //得到各个需要支撑的面片区域


    for(auto& area:supportFaceVVTemp)
    {
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if(sumArea > curConfig.configNew._supportFacesMinArea)
            supportFaceVV.insert(area);
    }
    return true;
}

// edited by bhx
inline QVector3D convertToQVec(OpenMesh::VectorT<double, 3> point){
    return QVector3D(point[0], point[1], point[2]);
}

// edited by bhx
void TreeSupportSearchTip::searchNoSupportEdges(MyMesh& mesh,
                                                GeomTrianglesType type,
                                                std::vector<OpenMesh::FaceHandle> supportFaceArea,
                                                std::vector<vector<QVector3D>> &edgeLines,
                                                int t){
//    std::set<int> candidateFaceIndex;
//    for (auto face : m_bigDegreeDownFaceSMap[type]) {
//        candidateFaceIndex.insert(mesh.texture_index(face));
//    }
//    for(auto face: m_upFaceSMap[type]){
//        candidateFaceIndex.insert(mesh.texture_index(face));
//    }
    std::set<OpenMesh::FaceHandle> supportFaces;
    std::map<OpenMesh::HalfedgeHandle, int> edges;// <悬垂面边缘半边, 遍历标志>
    std::map<int, OpenMesh::HalfedgeHandle> fromheMap; // <from_vertex_idx, halfedge>
    std::map<int, OpenMesh::HalfedgeHandle> toheMap;// <to_vertex_idx, halfedge>
    for (auto face : supportFaceArea) {
        auto heIters = mesh.fh_iter(face);
        for(;heIters.is_valid();heIters++){
            auto op_face = mesh.opposite_face_handle(*heIters);
//            int idx = mesh.texture_index(op_face);
//            if(candidateFaceIndex.find(idx) != candidateFaceIndex.end()){
            if(std::find(supportFaceArea.begin(), supportFaceArea.end(), op_face) == supportFaceArea.end()){
                auto op_vert = mesh.opposite_vh(*heIters);
                auto from_vert = mesh.from_vertex_handle(*heIters);
                auto to_vert = mesh.to_vertex_handle(*heIters);
                auto opf_opv = mesh.opposite_vh(mesh.opposite_halfedge_handle(*heIters));
                if(mesh.point(opf_opv)[2] < min(mesh.point(from_vert)[2], mesh.point(to_vert)[2])
                    && mesh.point(op_vert)[2] >= min(mesh.point(from_vert)[2], mesh.point(to_vert)[2])){
                    auto face_vec = (mesh.point(op_vert)-mesh.point(from_vert)).normalize();
                    auto op_norm = mesh.calc_face_normal(op_face);
                    if(Math3DHelper::dotProduct(face_vec, op_norm)>0){
                        edges[*heIters] = 0;
//                        supportFaces.insert(op_face);
                        int from_idx = from_vert.idx();
                        int to_idx = to_vert.idx();
                        fromheMap[from_idx] = *heIters;
                        toheMap[to_idx] = *heIters;
                    }
                }
            }
        }
    }
    for (auto &he : edges) {
        if(he.second)
            continue;
        auto from_vertex = mesh.from_vertex_handle(he.first);
        auto to_vertex = mesh.to_vertex_handle(he.first);
        int from_idx = from_vertex.idx();
        int to_idx = to_vertex.idx();
        vector<QVector3D> line;
        line.push_back(convertToQVec(mesh.point(from_vertex)));
        line.push_back(convertToQVec(mesh.point(to_vertex)));
        while(fromheMap.find(to_idx)!=fromheMap.end()){
            auto nexthe = fromheMap[to_idx];
            to_vertex = mesh.to_vertex_handle(nexthe);
            to_idx = to_vertex.idx();
            if(edges[nexthe] == 1){
                break;
            }else{
                edges[nexthe] = 1;
            }
            line.push_back(convertToQVec(mesh.point(to_vertex)));
        }
        while(toheMap.find(from_idx) != toheMap.end()) {
            auto nexthe = toheMap[from_idx];
            from_vertex = mesh.from_vertex_handle(nexthe);
            from_idx = from_vertex.idx();
            if(edges[nexthe] == 1){
                break;
            }else{
                edges[nexthe] = 1;
            }
            line.insert(line.begin(), convertToQVec(mesh.point(from_vertex)));
        }
        edgeLines.push_back(line);
    }
//    QString pathTemp = "E:\\test_output\\supportFaces_";
//    pathTemp +=QString::number(t) + ".stl";
//    MeshCommonArg::writeOutFaceSet(mesh,supportFaces,pathTemp.toStdString());
}
// edited by bhx
void TreeSupportSearchTip::searchNoSupportEdges(MyMesh& mesh,
                                                GeomTrianglesType type,
                                                std::set<std::vector<OpenMesh::FaceHandle>> supportFaceVV,
                                                std::vector<vector<QVector3D>> &edgeLines){
    std::set<int> bigDegreeDownFaceIndex;
    for (auto face : m_bigDegreeDownFaceSMap[type]) {
        bigDegreeDownFaceIndex.insert(mesh.texture_index(face));
    }
    std::set<OpenMesh::FaceHandle> supportFaces;
    for (auto faceArea : supportFaceVV) {
        std::map<OpenMesh::HalfedgeHandle, int> edges;// <悬垂面边缘半边, 遍历标志>
        for (auto face : faceArea) {
            auto heIters = mesh.fh_iter(face);
            for(;heIters.is_valid();heIters++){
                auto op_face = mesh.opposite_face_handle(*heIters);
                int idx = mesh.texture_index(op_face);
                if(bigDegreeDownFaceIndex.find(idx) != bigDegreeDownFaceIndex.end()){
                    auto op_vert = mesh.opposite_vh(*heIters);
                    auto from_vert = mesh.from_vertex_handle(*heIters);
                    auto to_vert = mesh.to_vertex_handle(*heIters);
                    bool isLowestVert = true;
                    if(mesh.point(op_vert)[2] > min(mesh.point(from_vert)[2], mesh.point(to_vert)[2])){
                        isLowestVert = false;
                    }
                    auto face_vec = (mesh.point(op_vert)-mesh.point(from_vert)).normalize();
                    auto op_norm = mesh.calc_face_normal(op_face);
                    if(!isLowestVert && Math3DHelper::dotProduct(face_vec, op_norm)>0){
                        edges[*heIters] = 0;
//                        supportFaces.insert(op_face);
                    }
                }
            }
        }

        std::map<int, OpenMesh::HalfedgeHandle> fromheMap; // <from_vertex_idx, halfedge>
        std::map<int, OpenMesh::HalfedgeHandle> toheMap;// <to_vertex_idx, halfedge>
        vector<QVector3D> line;
        for (auto he : edges) {
            auto from_vertex = mesh.from_vertex_handle(he.first);
            auto to_vertex = mesh.to_vertex_handle(he.first);
            int from_idx = from_vertex.idx();
            int to_idx = to_vertex.idx();
            fromheMap[from_idx] = he.first;
            toheMap[to_idx] = he.first;
        }
        for (auto &he : edges) {
            if(he.second)
                continue;

            auto from_vertex = mesh.from_vertex_handle(he.first);
            auto to_vertex = mesh.to_vertex_handle(he.first);
            int from_idx = from_vertex.idx();
            int to_idx = to_vertex.idx();
            line.clear();
            line.push_back(convertToQVec(mesh.point(from_vertex)));
            line.push_back(convertToQVec(mesh.point(to_vertex)));

            while(fromheMap.find(to_idx)!=fromheMap.end()){
                auto nexthe = fromheMap[to_idx];
                to_vertex = mesh.to_vertex_handle(nexthe);
                to_idx = to_vertex.idx();
                line.push_back(convertToQVec(mesh.point(to_vertex)));
                edges[nexthe] = 1;
            }
            while(toheMap.find(from_idx) != toheMap.end()) {
                auto nexthe = toheMap[from_idx];
                from_vertex = mesh.from_vertex_handle(nexthe);
                from_idx = from_vertex.idx();
                line.insert(line.begin(), convertToQVec(mesh.point(from_vertex)));
                edges[nexthe] = 1;
            }
            edgeLines.push_back(line);
        }
    }


//    MeshCommonArg::writeOutFaceSet(mesh,supportFaces,"E:\\test_output\\supportFaces.stl");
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
//结合领域，球体半径，周围面积，综合起来判断是否是最低点
bool TreeSupportSearchTip::findLowestVertFast(MyMesh& mesh, std::set<OpenMesh::FaceHandle>& bigDegreeDownFaceSet,std::set<OpenMesh::FaceHandle>& supportFaceSet,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<OpenMesh::VertexHandle>& supportVertVOut)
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
        if(Math3DHelper::distance(centerVertP,testP2) < 0.01)
        {
            testP2 = testP2;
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
                                    if(neigVertP[2] < (centerVertP[2]) )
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

        if(isLowestVert) //不是局部最低，则遍历下一个点
        {

            #pragma omp critical(noConcurrentArea)
            {
                supportVertTest.push_back(vert);
            }
            OpenMesh::Vec3d vertN = MeshCommonArg::calVertNormalByAvgAngle(mesh,vert);
            //if(vertN[2] < 0 ) //存在顶点平均法向向上的最低点，比如头发末端位置，一些尖端顶点的领域面片向上，一些向下，平均可能就向上。但探测的顶点本身就是取朝向下的面片进行探测，所以不会去取到一大片向上的面片区域中的凹陷点，不用担心这种情况
            {
                if((sumVeritcalDis/NeighborVertNum) > 1e-2) //？？？此处需要优化逻辑，过滤局部最低面中的误判为最低点的点,这个过滤方法并不完善，局部最低面中的某个点，它的周围点距离它的平均高度落差也可以小于 1e-2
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
#ifdef NEED_LOG
    std::vector<QVector3D> lowestPointVec;
    for(auto& vertTemp:supportVertTest)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec.emplace_back(point[0],point[1],point[2]);
    }
    MeshCommonArg::writePoints( lowestPointVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestVert_findTest.obj");
    std::vector<QVector3D> lowestPointVec2;
    for(auto& vertTemp:supportVertVOut)
    {
        OpenMesh::Vec3d point = mesh.point(vertTemp);
        lowestPointVec2.emplace_back(point[0],point[1],point[2]);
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
            supportEdgeVV.insert(searchLine); //探测到的一条线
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
            if((firstVertP[2]-thirdVertP[2])>1e-2 && (secondVertP[2]-thirdVertP[2])>1e-2) //boundaryLineResVec 中有一条边的两个端点 高于 侧边第三点，说明该边对应的面片a的另一侧有更低洼的地方，所以 a 不是悬空的，旁边有支撑面片的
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

bool TreeSupportSearchTip::getSupportFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec, int& outsideBoundaryIndexOut, std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyboundaryResVecOut,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& oppositeNoImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut)
{
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryResVec;
    std::vector<OpenMesh::HalfedgeHandle> noImdepencyBoundaryLine;

    int outsideLineIndex = -1;
    int len = -1;
    float outsideBoudaryLen = 0;
    if(boundaryLineResVec.size() <1)
        return true;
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
            if(!opppositeFace.is_valid()) //修改为 中断这种边界线
            {
                if(lineStart) //延续这条之前就判定为非悬空的线
                {
                    //noImdepencyBoundaryLine.push_back(hf);
                    noImdepencyboundaryResVecOut.push_back(noImdepencyBoundaryLine);
                    noImdepencyBoundaryLine.clear();
                    lineStart = false;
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
//找出提供支撑力的边缘线
bool TreeSupportSearchTip::getLowestFaceAreaNoImpendencyPartBoundary(MyMesh& mesh,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& boundaryLineResVec,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyOpenBoundaryResVecOut,std::vector<std::vector<OpenMesh::HalfedgeHandle>>& noImdepencyCloseLineResVecOut,std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> >& noImdepencyCloseLinePairVecOut )
{
    //std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryResVec;
    std::vector<OpenMesh::HalfedgeHandle> noImdepencyBoundaryLine;
    for(auto& line: boundaryLineResVec)
    {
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
            if((firstVertP[2]-thirdVertP[2])>1e-2 && (secondVertP[2]-thirdVertP[2])>1e-2) //hf对应的面片受到了更低处的区域支撑，所以该线 hf 是非悬垂的 noImdepency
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
                }
            }
        }
        if(lineStart) //line的最后一段查找可能没有加入到 noImdepencyOpenBoundaryResVecOut
        {
            noImdepencyOpenBoundaryResVecOut.push_back(noImdepencyBoundaryLine);
            noImdepencyBoundaryLine.clear();
            lineStart = false;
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

bool TreeSupportSearchTip::findLowestFace(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV)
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
    for(auto& area:supportLowestFaceVS)
    {
        faceAreaIndex++;
        if(faceAreaIndex==1)
        {
            faceAreaIndex = faceAreaIndex;
        }

        LowestFaceAreaDescribe areaDes;

        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,area,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
        bool isImpendency = isLowestFaceAreaImpendency(mesh,boundaryLineResVec); //是否悬空的性质
        areaDes.isImpendency = isImpendency;
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if(sumArea > curConfig.configNew._supportLowestFacesMinArea) //没有达到最低面面积的区域不处理，最多就是会在这个位置可能出现局部最低点，比如悬空的极小面积的局部最低面会被当作最低点处理
        {
            // supportLowestFaceVV.push_back(area);
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyBoundaryCloseLineResVec;
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryOpenResVec;
            std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVec;

            getLowestFaceAreaNoImpendencyPartBoundary(mesh, boundaryLineResVec,noImdepencyboundaryOpenResVec,noImdepencyBoundaryCloseLineResVec,noImdepencyCloseLinePairVec);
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

            contoursADecreaseOpenB(contourVec,validNoImdepencyOpenContourVec,validIsLeftDirVec,0, m_LowestFaceAreaToNoDepencyBoundaryMap[faceAreaIndex],lowestFaceExpandOffset,clip_contoursBOffsetFilterPath,clip_contoursBOffsetOriginalPath,clip_contoursBOffsetIntersectionPath,remainAreaPaths);
            //局部最低面的周围即便有支撑面，这支撑面多少能撑住这个局部最低面的边缘一些地方，但为了简化逻辑，不做这种考虑，悬垂面区域的处理已经搞得很复杂，但不做
            //这种逻辑考虑则类似于自由女神那种模型的水平边缘就会加上支撑，这会不合理。

            //此处加入边缘缩进功能，缩进如果会导致区域最外层边缘线分裂成两个区域，或者缩进后虽然不会分裂但是外层边缘的投影面积太小，导致可能缩进后的区域中可能躲开了面片中的支撑插值点，以上两种情况则取消边缘缩进
            std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;


            std::vector<TreeSupportLib_ClipperLib::Paths> expandFilterclassifyContoursPolygonVec;
            MeshCommonArg::classifyContours(remainAreaPaths,classifyContoursPolygonVec);
            bool isOffsetDisapear = false;
            if(remainAreaPaths.size() > 0) //能缩进成功的则作为最低面，缩进消失的是否保持其中的局部最低点，这需要做悬空判断，有的局部最低面中没有最低点
            {
                // supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({isImpendency,isOffsetDisapear,remainAreaPaths});

            }
            else
            {
                isOffsetDisapear  =true;
                //supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({isImpendency,isOffsetDisapear,remainAreaPaths});

            }

            int cntTemp = 0;
            constexpr float kScale = 1.0e6f;
            cntTemp++;


///*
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
//*/




        }
    }

    return true;
}

//修改为参照悬垂面处理方式前的备份
bool TreeSupportSearchTip::findLowestFaceOld2(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestFaceExpandOffset = curConfig.configNew.lowestFaceExpandOffset;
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
    int t = -1;
    for(auto& area:supportLowestFaceVS)
    {
        t++;
        LowestFaceAreaDescribe areaDes;

        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,area,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
        bool isImpendency = isLowestFaceAreaImpendency(mesh,boundaryLineResVec); //是否悬空的性质
        areaDes.isImpendency = isImpendency;
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if(sumArea > curConfig.configNew._supportLowestFacesMinArea) //没有达到最低面面积的区域不处理，最多就是会在这个位置可能出现局部最低点，比如悬空的极小面积的局部最低面会被当作最低点处理
        {
            // supportLowestFaceVV.push_back(area);
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyBoundaryCloseLineResVec;
            std::vector<std::vector<OpenMesh::HalfedgeHandle>> noImdepencyboundaryOpenResVec;
            std::vector<std::pair<std::vector<OpenMesh::HalfedgeHandle>,std::vector<OpenMesh::HalfedgeHandle>> > noImdepencyCloseLinePairVec;

            getLowestFaceAreaNoImpendencyPartBoundary(mesh, boundaryLineResVec,noImdepencyboundaryOpenResVec,noImdepencyBoundaryCloseLineResVec,noImdepencyCloseLinePairVec);


            //  偏置，边缘加强采样功能暂时关闭。
            std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
            for(auto& line:boundaryLineResVec)
            {
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                contourVec.push_back(std::move(contourTemp));
            }
            std::vector<std::vector<QVector3D>> noImdepencyPartContourVec; //非悬垂部分的局部轮廓线，
            for(auto& line:noImdepencyBoundaryCloseLineResVec)
            {
                std::vector<QVector3D> contourTemp;
                MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
                noImdepencyPartContourVec.push_back(std::move(contourTemp));
            }

            std::vector<std::vector<QVector2D>> offsetFilterContours;//向内偏置后，原先最外层轮廓线可能分裂成两条外层轮廓线，需要重新分组，得到嵌套关系
            //在 xy 平面上进行偏置
            //lowestFaceExpandOffset + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity 这是面片采样的偏置
            TreeSupportLib_ClipperLib::Paths offsetPaths;
            //MeshCommonArg::offset_contours(contourVec, (lowestFaceExpandOffset),offsetPaths);

            MeshCommonArg::contoursADecreaseB(contourVec,noImdepencyPartContourVec,lowestFaceExpandOffset,offsetPaths);


            std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
            MeshCommonArg::classifyContours(offsetPaths,classifyContoursPolygonVec);

            bool isOffsetDisapear = false;
            if(offsetPaths.size() > 0) //能缩进成功的则作为最低面，缩进消失的是否保持其中的局部最低点，这需要做悬空判断，有的局部最低面中没有最低点
            {
                // supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({isImpendency,isOffsetDisapear,offsetPaths});

            }
            else
            {
                isOffsetDisapear  =true;
                //supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({isImpendency,isOffsetDisapear,offsetPaths});

            }

            int cntTemp = 0;
            constexpr float kScale = 1.0e6f;
            cntTemp++;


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
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVec_";
                if(isOffsetDisapear)
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_disapear_contourVec_";
                }
                else
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVec_";
                }
                pathTemp +=QString::number(t) +"_"+ QString::number(cntTemp);
                pathTemp += ".obj";
                //MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVecXY_";
                if(isOffsetDisapear)
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_disapear_contourVecXY_";
                }
                else
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVecXY_";
                }
                pathTemp1 +=QString::number(t) +"_"+ QString::number(cntTemp);
                pathTemp1 += ".obj";
                //MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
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
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_offsetLineGroup_";
                pathTemp +=QString::number(t) +"_"+ QString::number(cntTemp);
                pathTemp += ".obj";
                //MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            }


        }
    }

    return true;
}

bool TreeSupportSearchTip::findLowestFaceOld(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& allSupportFaceSet,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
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
    std::set<std::vector<OpenMesh::FaceHandle>> supportLowestFaceVS;
    seperatorFaces(mesh,LOWEST_FACE_INDEX,allLowstFaceSet,supportLowestFaceVS);
    /*
    for(auto& area:supportLowestFaceVS)
    {
        supportLowestFaceVV.push_back(area);
    }
*/
    int t = -1;
    for(auto& area:supportLowestFaceVS)
    {
        t++;
        LowestFaceAreaDescribe areaDes;

        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,area,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
        bool isImpendency = isLowestFaceAreaImpendency(mesh,boundaryLineResVec); //是否悬空的性质
        areaDes.isImpendency = isImpendency;
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if(sumArea > curConfig.configNew._supportLowestFacesMinArea) //没有达到最低面面积的区域不处理，最多就是会在这个位置可能出现局部最低点，比如悬空的极小面积的局部最低面会被当作最低点处理
        {
           // supportLowestFaceVV.push_back(area);


               //  偏置，边缘加强采样功能暂时关闭。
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
            MeshCommonArg::offset_contours(contourVec, (-supportAreaBoundaryOffsetDis),offsetPaths);
            std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
            MeshCommonArg::classifyContours(offsetPaths,classifyContoursPolygonVec);

            bool isOffsetDisapear = false;
            if(offsetPaths.size() > 0) //能缩进成功的则作为最低面，缩进消失的是否保持其中的局部最低点，这需要做悬空判断，有的局部最低面中没有最低点
            {
               // supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                 supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({isImpendency,isOffsetDisapear,offsetPaths});

            }
            else
            {
                isOffsetDisapear  =true;
                //supportLowestFaceVV.emplace_back(isImpendency,isOffsetDisapear,area,offsetPaths);
                supportLowestFaceVV.emplace_back(area);
                supportLowestFaceDesV.push_back({isImpendency,isOffsetDisapear,offsetPaths});

            }

            int cntTemp = 0;
            constexpr float kScale = 1.0e6f;
            cntTemp++;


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
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVec_";
                if(isOffsetDisapear)
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_disapear_contourVec_";
                }
                else
                {
                    pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVec_";
                }
                pathTemp +=QString::number(t) +"_"+ QString::number(cntTemp);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

                QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVecXY_";
                if(isOffsetDisapear)
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_disapear_contourVecXY_";
                }
                else
                {
                    pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_contourVecXY_";
                }
                pathTemp1 +=QString::number(t) +"_"+ QString::number(cntTemp);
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
                QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\lowestFaceArea_offsetLineGroup_";
                pathTemp +=QString::number(t) +"_"+ QString::number(cntTemp);
                pathTemp += ".obj";
                MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            }


        }
    }

    return true;
}

// edited by bhx
bool TreeSupportSearchTip::findLowestFace_BHX(MyMesh& mesh,std::set<OpenMesh::FaceHandle>& lowestFaceSet,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;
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
    for(auto& area:supportLowestFaceVS)
    {
        float sumArea = 0.f;
        for(auto& faceTemp:area)
        {
            sumArea += mesh.calc_face_area(faceTemp);
        }
        if(sumArea > curConfig.configNew._supportLowestFacesMinArea) //没有达到最低面面积的区域不处理，最多就是会在这个位置可能出现局部最低点，比如悬空的极小面积的局部最低面会被当作最低点处理
        {
            supportLowestFaceVV.push_back(area);
        }
    }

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
            if(thickness < thickNessThinValue)
            {
                m_tipThicknessMap[supportTip.tipId] = std::pair<bool,float>(true,thickness);
            }
            else
            {
                m_tipThicknessMap[supportTip.tipId] = std::pair<bool,float>(false,thickness);

            }
        }
        else
        {
            m_tipThicknessMap[supportTip.tipId] = std::pair<bool,float>(false,10.f); //出现破洞的情况，手动赋值厚度为 10

        }

    }
    return true;
}

//需要建立最低点，最低线，最低面，悬垂面之间的关联关系，在做set插入过程的点距离比较时，只有有关联关系的点才做距离比较，这样的过滤才有意义，不在一组中的点挨得再近也无关。
//对悬垂面的面片的textureIndex 设置特殊值，将分组信息加入其中，这样其他最低点，最低线，最低面就知道自己属于哪一组，同理操作点，线，最低面之间的关联关系的建立。
// std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap中的int 是 lowestEdgeVV中的index
bool TreeSupportSearchTip::samplingTipsNew(MyMesh& mesh,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation)
{

    std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> supportFaceTipV;
    //samplingSupportFaceAreasTipsFast_BHX(mesh, supportFaceVV,supportFaceTipV);
    samplingSupportFaceAreasTipsFastNew(mesh, supportFaceVV,supportFaceTipV);
    std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> > vertAroundTipVec;
    std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMap;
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
            lowestVertToRangeFaceMap[vertTemp] = std::move(faceInBallVec);
            vertAroundTipVec.emplace_back(vertTemp,std::move(vertAroundTip));
        }

        //test
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestVertAroundFaceSet";
        path+=QString::number(lowestVertCnt) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,lowestVertToRangeFaceMap[vertTemp],path.toStdString());
        lowestVertCnt++;

    }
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
    std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap;
    #pragma omp parallel for
    for(int i=0;i<lowestEdgeVV.size();i++)
    {
        auto& lineSetTemp = lowestEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        samplingLowestLineTips(mesh,lineSetTemp,lineRangeFaceV,lowestLinesAroundTip);
        #pragma omp critical(noConcurrentArea)
        {
            lowestLinesToRangeFaceMap[i] = std::move(lineRangeFaceV);
            lowestLinesAroundTipVec.emplace_back(i,std::move(lowestLinesAroundTip));
        }

        //test
#ifdef NEED_LOG
        std::set<OpenMesh::FaceHandle> lineRangeFaceSet;
        for(auto& ele:lowestLinesToRangeFaceMap[i])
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
    int tipcnt = 0;
    auto supportLowestFaceVVItr = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr != supportLowestFaceVV.end())
    {
        std::vector<SupportTip> lowestOneFaceAreaTip;
        //samplingLowestFaceTips_BHX(mesh,*supportLowestFaceVVItr,supportLowestFaceDesV[supportLowestFaceVVItr-supportLowestFaceVV.begin()],lowestOneFaceAreaTip, tipcnt);
        samplingLowestFaceTipsNew(mesh,*supportLowestFaceVVItr,supportLowestFaceDesV[supportLowestFaceVVItr-supportLowestFaceVV.begin()],lowestOneFaceAreaTip);
        if(lowestOneFaceAreaTip.size() >0){
            lowestFaceAreaTipVec.emplace_back(supportLowestFaceVVItr,std::move(lowestOneFaceAreaTip));
        }
        tipcnt++;
        supportLowestFaceVVItr++;
    }
//    std::cout<<"lowestOneFaceAreaTip Num:"<<tipcnt<<std::endl;
    end_timer("samplingLowestFaceTips time");

    //VertLineFaceRelation spaceRelation;
    calSpaceRelation(mesh,supportFaceVV,lowestEdgeVV, lowestLinesToRangeFaceMap, lowestVertV, lowestVertToRangeFaceMap, supportLowestFaceVV,spaceRelation);
    end_timer("calSpaceRelation time");

    //std::vector<SupportTip> supportTipV;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = TreeSupportConfigHelper::treeSupportConfig.lowestFaceAnchorDistance;
    lowestFaceAnchorDistance = curConfig.configOld.supportParaBar.anchorDistance /2; //局部最低面的密度参照 悬垂面密度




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
    supportTipVCloud.reserve(2*pSize);
    supportTipWithRelationVCloud.reserve(2*pSize); //估算出的分配内存的容量



    int lowestPSize = 0;
    int lowestEdgePSize = 0;
    int lowestVertAroudPSize = 0;
    int lowestLineAroudPSize=0;
    int lowestFacePSize = 0;
    int supporFacePSize = 0;
    for(auto& vertTemp:lowestVertV) //最低点
    {
        SupportTip supportTipTemp;
        supportTipTemp.point = mesh.point(vertTemp);
        supportTipTemp.normnal = MeshCommonArg::calVertNormal(mesh,vertTemp);
        supportTipTemp.faceId = mesh.vf_begin(vertTemp)->idx();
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
    for(int i=0;i<lowestEdgeVV.size();i++) //最低线上的点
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
    for(auto& vertAroundTipTemp:vertAroundTipVec)
    {
        for(auto& tipTemp:vertAroundTipTemp.second)
        {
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
    for(auto& lowestFaceAreaTipTemp:lowestFaceAreaTipVec)
    {
        for(auto& tipTemp:lowestFaceAreaTipTemp.second)
        {

            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_FACE_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;
            tipRelaTemp.lowestFaceAreaItr = lowestFaceAreaTipTemp.first;

            tipTemp.attr = LOWEST_FACE_POINT;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
            supportTipVCloud.push_back((tipTemp));
            supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
            lowestFacePSize++;
        }
    }
    for(auto& supportFaceTipTemp:supportFaceTipV)  //这种简单叠加的距离比较方式会导致不在同一个区域，本无关联的支撑点，单纯因为距离靠得近导致被过滤，需要考虑解决这种问题。
    {
        for(auto& tipTemp:supportFaceTipTemp.second)
        {

            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = SUPPORT_FACE_POINT;
            tipRelaTemp.supportAreaItr = supportFaceTipTemp.first;

            tipTemp.attr = SUPPORT_FACE_POINT;
            tipTemp.tipId = TreeSupportConfigHelper::getTipID();
            tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
            supportTipVCloud.push_back((tipTemp));
            supportTipWithRelationVCloud.push_back(std::move(tipRelaTemp));
            supporFacePSize++;
        }
    }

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
    std::vector<int> filterSupportTipIndexV;
    SupportTipComparatorWithRelation::updateSpaceRelation(spaceRelation);
    SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);
    SupportTipComparatorWithRelation comp;
    std::vector<std::pair<uint32_t, Scalar>> indexDistances;
    Vector centerP;
    for(int t=0;t<pointCloud.pts.size();t++)
    {
        if(selectFlagV[t])
            continue;
        indexDistances.clear();
        centerP[0] =pointCloud.pts[t].x;
        centerP[1] = pointCloud.pts[t].y;
        centerP[2] = pointCloud.pts[t].z;
        float anchorDistanceTemp = 0.f;
        if(t<(lowestPSize+lowestEdgePSize+lowestVertAroudPSize+lowestLineAroudPSize))
        {
            anchorDistanceTemp = lowestAnchorDistance;
            SupportTipComparatorWithRelation::updateDistance(anchorDistanceTemp);
        }
        else if(t<(lowestPSize+lowestEdgePSize+lowestVertAroudPSize+lowestLineAroudPSize+lowestFacePSize))
        {
            anchorDistanceTemp = lowestFaceAnchorDistance;
            SupportTipComparatorWithRelation::updateDistance(anchorDistanceTemp);
        }
        else
        {
            anchorDistanceTemp = anchorDistance;
            SupportTipComparatorWithRelation::updateDistance(anchorDistanceTemp);
        }
        float rSq = anchorDistanceTemp*anchorDistanceTemp; //这个值不该写死
        kdtree.radiusSearch(centerP,rSq,indexDistances);
        filterSupportTipIndexV.push_back(t);
        for(auto& j:indexDistances)
        {
            if(comp(supportTipWithRelationVCloud[j.first],supportTipWithRelationVCloud[t])) //做排斥检测  j.first==t 时会comp为true
            {
                selectFlagV[j.first] = true;
            }

        }
    }
    for(auto& index : filterSupportTipIndexV)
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

    }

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
            //TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToHorizontal = 75;
            float maxLinkAngleToHorizontal = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToHorizontal;

            if(dotValue < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToHorizontal))) //85
            {
                OpenMesh::Vec3d crossDir =  Math3DHelper::crossProduct(supportTip.normnal,vertical);
                crossDir.normalize();
                QVector3D dir(crossDir[0],crossDir[1],crossDir[2]);
                //float angle = (80.f/180.f)*3.1415926;
                float angle = maxLinkAngleToHorizontal-1; // 80.0;
                QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,angle);
                QVector3D normalNew =  qua*verticalQ;
                supportTip.normnal = {normalNew[0],normalNew[1],normalNew[2]};
                supportTip.normnal.normalize();
                angle = angle;
            }
        }
    }
//std::cout<<"supportTipV supportFaceTipTemp Num:"<<supportTipV.size()<<std::endl;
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
bool TreeSupportSearchTip::samplingTips(MyMesh& mesh,bool isNewTipsAddSampling, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,std::vector<LowestFaceAreaDescribe>& supportLowestFaceDesV,std::vector<SupportTip>& supportTipV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescV,VertLineFaceRelation& spaceRelation)
{

    std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>> supportFaceTipV;
    //samplingSupportFaceAreasTipsFast_BHX(mesh, supportFaceVV,supportFaceTipV);
    samplingSupportFaceAreasTipsFast(mesh, supportFaceVV,supportFaceTipV);
    std::vector<std::pair<OpenMesh::VertexHandle,std::vector<SupportTip>> > vertAroundTipVec;
    std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>> lowestVertToRangeFaceMap;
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
            lowestVertToRangeFaceMap[vertTemp] = std::move(faceInBallVec);
            vertAroundTipVec.emplace_back(vertTemp,std::move(vertAroundTip));
        }

        //test
        QString path = "E:\\zyl\\modelData\\supportModelData\\outputData\\LowestVertAroundFaceSet";
        path+=QString::number(lowestVertCnt) + ".stl";
        //MeshCommonArg::writeOutFaceSet(mesh,lowestVertToRangeFaceMap[vertTemp],path.toStdString());
        lowestVertCnt++;

    }
    end_timer("samplingLowestVertTips time");
    //test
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
    ///////test end


    int lowestLineCnt = 0;
    std::vector<std::pair<int,std::vector<SupportTip>>> lowestLinesAroundTipVec;
    std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap;
    #pragma omp parallel for
    for(int i=0;i<lowestEdgeVV.size();i++)
    {
        auto& lineSetTemp = lowestEdgeVV[i];
        std::vector<SupportTip> lowestLinesAroundTip;
        std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>> lineRangeFaceV;
        samplingLowestLineTips(mesh,lineSetTemp,lineRangeFaceV,lowestLinesAroundTip);
        #pragma omp critical(noConcurrentArea)
        {
            lowestLinesToRangeFaceMap[i] = std::move(lineRangeFaceV);
            lowestLinesAroundTipVec.emplace_back(i,std::move(lowestLinesAroundTip));
        }

        //test
        std::set<OpenMesh::FaceHandle> lineRangeFaceSet;
        for(auto& ele:lowestLinesToRangeFaceMap[i])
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
    }
    end_timer("samplingLowestLineTips time");

    //test
    std::vector<QVector3D> lowestLineTipVec;
    for(auto& lowestLinesAroundTip:lowestLinesAroundTipVec)
    {
        for(auto& supportTip:lowestLinesAroundTip.second)
            lowestLineTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
//    MeshCommonArg::writePoints( lowestLineTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\lowestLineTipVec.obj");
    ///////test end


    std::vector<std::pair<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<SupportTip>>> lowestFaceAreaTipVec;
    int tipcnt = 0;
    auto supportLowestFaceVVItr = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr != supportLowestFaceVV.end())
    {
        std::vector<SupportTip> lowestOneFaceAreaTip;
        //samplingLowestFaceTips_BHX(mesh,*supportLowestFaceVVItr,supportLowestFaceDesV[supportLowestFaceVVItr-supportLowestFaceVV.begin()],lowestOneFaceAreaTip, tipcnt);
        samplingLowestFaceTips(mesh,*supportLowestFaceVVItr,supportLowestFaceDesV[supportLowestFaceVVItr-supportLowestFaceVV.begin()],lowestOneFaceAreaTip);
        if(lowestOneFaceAreaTip.size() >0){
            lowestFaceAreaTipVec.emplace_back(supportLowestFaceVVItr,std::move(lowestOneFaceAreaTip));
        }
        tipcnt++;
        supportLowestFaceVVItr++;
    }
//    std::cout<<"lowestOneFaceAreaTip Num:"<<tipcnt<<std::endl;
    end_timer("samplingLowestFaceTips time");

    //VertLineFaceRelation spaceRelation;
    calSpaceRelation(mesh,supportFaceVV,lowestEdgeVV, lowestLinesToRangeFaceMap, lowestVertV, lowestVertToRangeFaceMap, supportLowestFaceVV,spaceRelation);
    end_timer("calSpaceRelation time");

    //std::vector<SupportTip> supportTipV;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = TreeSupportConfigHelper::treeSupportConfig.lowestFaceAnchorDistance;
    lowestFaceAnchorDistance = curConfig.configOld.supportParaBar.anchorDistance /2; //局部最低面的密度参照 悬垂面密度


    //std::vector<std::pair<SupportTipWithRelation,SupportTip>> supportTipDescV;

    SupportTipComparatorWithRelation::updateSpaceRelation(spaceRelation);
    SupportTipComparatorWithRelation::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTipWithRelation,SupportRelationTipHashCal,SupportTipComparatorWithRelation> tempSet;
    //支撑点的法向规则： 最低点采用顶点法向，最低点的周围点使用面法向，最低线使用两侧法向的均值法向，最低线周围使用两侧面的均值法向，最低面和悬垂面使用面法向，
    //以上法向若出现斜向上方向则纠正为斜向下。
    for(auto& vertTemp:lowestVertV) //最低点
    {
        SupportTip supportTipTemp;
        supportTipTemp.point = mesh.point(vertTemp);
        supportTipTemp.normnal = MeshCommonArg::calVertNormal(mesh,vertTemp);
        supportTipTemp.faceId = mesh.vf_begin(vertTemp)->idx();
        SupportTipWithRelation tipRelaTemp;
        tipRelaTemp.point = mesh.point(vertTemp);
        tipRelaTemp.atrr = LOWEST_VERT_POINT;
        tipRelaTemp.lowestVertH = vertTemp;

        const auto& res = tempSet.insert(tipRelaTemp);
        if(res.second)
        {
            supportTipTemp.attr = LOWEST_VERT_POINT;
            supportTipTemp.tipId = TreeSupportConfigHelper::getTipID();
            supportTipV.push_back(supportTipTemp);
            supportTipDescV.emplace_back(tipRelaTemp,supportTipTemp);
            if(!isNewTipsAddSampling)
                m_lowestVertSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);
        }
    }
//    std::cout<<"supportTipV lowestVertV Num:"<<supportTipV.size()<<std::endl;
    for(int i=0;i<lowestEdgeVV.size();i++) //最低线上的点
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


                    SupportTipWithRelation tipRelaTemp;
                    tipRelaTemp.point = pCenter;
                    tipRelaTemp.atrr = LOWEST_LINE_POINT;
                    tipRelaTemp.lowestLineGroupIndex = i;

                    const auto& res = tempSet.insert(tipRelaTemp);
                    if(res.second)
                    {
                        supportTipTemp.attr = LOWEST_LINE_POINT;
                        supportTipTemp.tipId = TreeSupportConfigHelper::getTipID();
                        supportTipV.push_back(supportTipTemp);
                        supportTipDescV.emplace_back(tipRelaTemp,supportTipTemp);
                        if(!isNewTipsAddSampling)
                            m_lowestLineSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);

                    }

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


                        SupportTipWithRelation tipRelaTemp;
                        tipRelaTemp.point = p;
                        tipRelaTemp.atrr = LOWEST_LINE_POINT;
                        tipRelaTemp.lowestLineGroupIndex = i;

                        const auto& res = tempSet.insert(tipRelaTemp);
                        if(res.second)
                        {
                            supportTipTemp.attr = LOWEST_LINE_POINT;
                            supportTipTemp.tipId = TreeSupportConfigHelper::getTipID();
                            supportTipV.push_back(supportTipTemp);
                            supportTipDescV.emplace_back(tipRelaTemp,supportTipTemp);
                            if(!isNewTipsAddSampling)
                                m_lowestLineSupportPointV.emplace_back(QVector3D((float)supportTipTemp.point[0],(float)supportTipTemp.point[1],(float)supportTipTemp.point[2]),supportTipTemp.tipId);

                        }

                    }
                }

            }
        }
        /* //带端点的局部最低线采样
        for(auto& lineTemp:lineSetTemp)
        {
            for(auto& hfTemp:lineTemp)
            {
                OpenMesh::VertexHandle vertToTemp = mesh.to_vertex_handle(hfTemp);
                OpenMesh::VertexHandle vertFromTemp = mesh.from_vertex_handle(hfTemp);
                OpenMesh::Vec3d pFrom = mesh.point(vertFromTemp);
                OpenMesh::Vec3d pTo = mesh.point(vertToTemp);
                OpenMesh::Vec3d pDir = mesh.calc_vertex_normal(vertToTemp) + mesh.calc_vertex_normal(vertFromTemp);
                pDir = pDir.normalize();
                float len = mesh.calc_edge_length(hfTemp);
                int insertPCnt = -1;
                if(len > lowestAnchorDistance*1.5 )
                {
                    insertPCnt = std::floor(len/lowestAnchorDistance)-1;
                }
                std::vector<OpenMesh::Vec3d> pv;
                for(int t=0;t<insertPCnt;t++) //插入
                {
                    OpenMesh::Vec3d pTemp = pFrom + (pTo-pFrom)*float(t+1)/float(insertPCnt+1);
                    pv.push_back(pTemp);
                }
                for(auto& p:pv)
                {
                    SupportTip supportTipTemp;
                    supportTipTemp.point = p;
                    //supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);
                    supportTipTemp.normnal = pDir; //方向有待修正？？？

                    SupportTipWithRelation tipRelaTemp;
                    tipRelaTemp.point = p;
                    tipRelaTemp.atrr = LOWEST_LINE_POINT;
                    tipRelaTemp.lowestLineGroupIndex = i;
                    const auto& res = tempSet.insert(tipRelaTemp);
                    if(res.second)
                    {
                        supportTipV.push_back(supportTipTemp);
                    }
                }
                SupportTip supportTipTemp;
                supportTipTemp.point = pTo;
                supportTipTemp.normnal = mesh.calc_vertex_normal(vertToTemp);
                supportTipTemp.normnal = pDir; //方向有待修正？？？
                SupportTipWithRelation tipRelaTemp;
                tipRelaTemp.point = pTo;
                tipRelaTemp.atrr = LOWEST_LINE_POINT;
                tipRelaTemp.lowestLineGroupIndex = i;
                const auto& res = tempSet.insert(tipRelaTemp);
                if(res.second)
                {
                    supportTipV.push_back(supportTipTemp);
                }
            }
            if(lineTemp.size() >0)
            {
                OpenMesh::VertexHandle vertTemp = mesh.from_vertex_handle(lineTemp[0]);
                SupportTip supportTipTemp;
                supportTipTemp.point = mesh.point(vertTemp);
                supportTipTemp.normnal = mesh.calc_vertex_normal(vertTemp);

                SupportTipWithRelation tipRelaTemp;
                tipRelaTemp.point = mesh.point(vertTemp);
                tipRelaTemp.atrr = LOWEST_LINE_POINT;
                tipRelaTemp.lowestLineGroupIndex = i;

                const auto& res = tempSet.insert(tipRelaTemp);
                if(res.second)
                {
                    supportTipV.push_back(supportTipTemp);
                }

            }

        }*/
    }
//    std::cout<<"supportTipV lowestEdgeVV Num:"<<supportTipV.size()<<std::endl;
    for(auto& vertAroundTipTemp:vertAroundTipVec)
    {
        for(auto& tipTemp:vertAroundTipTemp.second)
        {
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_VERT_AROUND_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;

            tipRelaTemp.lowestVertH = vertAroundTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = LOWEST_VERT_AROUND_POINT;
                tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
                if(tipTemp.tipId==483 || tipTemp.tipId==486)
                    tipTemp.tipId = tipTemp.tipId;
                supportTipV.push_back(tipTemp);
                supportTipDescV.emplace_back(tipRelaTemp,tipTemp);
                if(!isNewTipsAddSampling)
                    m_lowestVertAroundSupportPointV.emplace_back(QVector3D((float)tipTemp.point[0],(float)tipTemp.point[1],(float)tipTemp.point[2]),tipTemp.tipId);

            }


        }
    }
//std::cout<<"supportTipV vertAroundTipTemp Num:"<<supportTipV.size()<<std::endl;
    for(auto& lowestLinesAroundTipTemp:lowestLinesAroundTipVec)
    {
        for(auto& tipTemp:lowestLinesAroundTipTemp.second)
        {
            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_LINE_AROUND_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;

            tipRelaTemp.lowestLineGroupIndex = lowestLinesAroundTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = LOWEST_LINE_AROUND_POINT;
                tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
                supportTipV.push_back(tipTemp);
                supportTipDescV.emplace_back(tipRelaTemp,tipTemp);
                if(!isNewTipsAddSampling)
                    m_lowestLineAroundSupportPointV.emplace_back(QVector3D((float)tipTemp.point[0],(float)tipTemp.point[1],(float)tipTemp.point[2]),tipTemp.tipId);

            }


        }
    }
//std::cout<<"supportTipV lowestLinesAroundTipTemp Num:"<<supportTipV.size()<<std::endl;
    std::vector<QVector3D> outTip;
    SupportTipComparatorWithRelation::updateDistance(lowestFaceAnchorDistance);
    for(auto& lowestFaceAreaTipTemp:lowestFaceAreaTipVec)
    {
        for(auto& tipTemp:lowestFaceAreaTipTemp.second)
        {

            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = LOWEST_FACE_POINT;
            tipRelaTemp.atrrChild = tipTemp.attrChild;
            tipRelaTemp.lowestFaceAreaItr = lowestFaceAreaTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = LOWEST_FACE_POINT;
                tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
                supportTipV.push_back(tipTemp);
                outTip.push_back(QVector3D(tipTemp.point[0],tipTemp.point[1],tipTemp.point[2]));
                supportTipDescV.emplace_back(tipRelaTemp,tipTemp);
                if(tipTemp.attrChild == LOWEST_FACE_POINT_Impendency)
                {
                    if(!isNewTipsAddSampling)
                        m_lowestFaceImpendencySupportPointV.emplace_back(QVector3D((float)tipTemp.point[0],(float)tipTemp.point[1],(float)tipTemp.point[2]),tipTemp.tipId);

                }
                else if(tipTemp.attrChild == LOWEST_FACE_POINT_NoImpendency)
                {
                    if(!isNewTipsAddSampling)
                        m_lowestFaceNoImpendencySupportPointV.emplace_back(QVector3D((float)tipTemp.point[0],(float)tipTemp.point[1],(float)tipTemp.point[2]),tipTemp.tipId);

                }

            }
        }
    }
    MeshCommonArg::writePoints( outTip,"E:\\test_output\\lowestFaceTipPoints.obj");
//    std::cout<<"supportTipV lowestFaceAreaTipTemp Num:"<<supportTipV.size()<<std::endl;
    SupportTipComparatorWithRelation::updateDistance(anchorDistance);
    for(auto& supportFaceTipTemp:supportFaceTipV)  //这种简单叠加的距离比较方式会导致不在同一个区域，本无关联的支撑点，单纯因为距离靠得近导致被过滤，需要考虑解决这种问题。
    {
        for(auto& tipTemp:supportFaceTipTemp.second)
        {

            SupportTipWithRelation tipRelaTemp;
            tipRelaTemp.point = tipTemp.point;
            tipRelaTemp.atrr = SUPPORT_FACE_POINT;
            tipRelaTemp.supportAreaItr = supportFaceTipTemp.first;

            const auto& res = tempSet.insert(tipRelaTemp);
            if(res.second)
            {
                tipTemp.attr = SUPPORT_FACE_POINT;
                tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(tipTemp.faceId));
                supportTipV.push_back(tipTemp);
                supportTipDescV.emplace_back(tipRelaTemp,tipTemp);
                if(!isNewTipsAddSampling)
                    m_supportAreaSupportPointV.emplace_back(QVector3D((float)tipTemp.point[0],(float)tipTemp.point[1],(float)tipTemp.point[2]),tipTemp.tipId);

            }

        }
    }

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
            //TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToHorizontal = 75;
            float maxLinkAngleToHorizontal = TreeSupportConfigHelper::treeSupportConfig._maxLinkAngleToHorizontal;

            if(dotValue < std::cos(Math3DHelper::angleToRadian(maxLinkAngleToHorizontal))) //85
            {
                OpenMesh::Vec3d crossDir =  Math3DHelper::crossProduct(supportTip.normnal,vertical);
                crossDir.normalize();
                QVector3D dir(crossDir[0],crossDir[1],crossDir[2]);
                //float angle = (80.f/180.f)*3.1415926;
                float angle = maxLinkAngleToHorizontal-1; // 80.0;
                QQuaternion qua = QQuaternion::fromAxisAndAngle(dir,angle);
                QVector3D normalNew =  qua*verticalQ;
                supportTip.normnal = {normalNew[0],normalNew[1],normalNew[2]};
                supportTip.normnal.normalize();
                angle = angle;
            }
        }
    }
//std::cout<<"supportTipV supportFaceTipTemp Num:"<<supportTipV.size()<<std::endl;
    end_timer("get supportTipV time");

    //test
    std::vector<QVector3D> supportTipVTipVec;
    for(auto& supportTip:supportTipV)
    {
        supportTipVTipVec.emplace_back(supportTip.point[0],supportTip.point[1],supportTip.point[2]);
    }
    MeshCommonArg::writePoints( supportTipVTipVec,"E:\\zyl\\modelData\\supportModelData\\outputData\\supportTipVec.obj");
    ///////test end

    return true;

}

bool TreeSupportSearchTip::addNewTips(MyMesh& mesh,VertLineFaceRelation& spaceRelation,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& preSupportTipDescV,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& newSupportTipDescV,std::vector<SupportTip>& supportTipVOut,std::vector<std::pair<SupportTipWithRelation,SupportTip>>& supportTipDescVOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestAnchorDistance = curConfig.configOld.supportParaBar.lowestAnchorDistance;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    float lowestFaceAnchorDistance = TreeSupportConfigHelper::treeSupportConfig.lowestFaceAnchorDistance;
    lowestFaceAnchorDistance = curConfig.configOld.supportParaBar.anchorDistance /2; //局部最低面的密度参照 悬垂面密度


    SupportTipComparatorWithRelation::updateSpaceRelation(spaceRelation);
    SupportTipComparatorWithRelation::updateDistance(0.001);
    std::unordered_set<SupportTipWithRelation,SupportRelationTipHashCal,SupportTipComparatorWithRelation> tempSet;
    for(auto& tip:preSupportTipDescV)//之前的支撑点绑定信息可以来自于场景导入，可以来自手动支撑的更新，手动支撑中如果只是移动支撑点则暂时不更新绑定信息，手动添加也不更新绑定信息，使用的全是自动支撑时添加的绑定信息。暂时逻辑做成这个样子，后面可以优化。
    {
        tempSet.insert(tip.first);
    }
    for(auto& tip:newSupportTipDescV)
    {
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
            tipv.emplace_back(pTemp,normalTemp,INIT_SUPPORT_TIP_ARR,faceId);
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
                faceSamplingPointV.emplace_back(seg2P,normalTemp,INIT_SUPPORT_TIP_ARR,faceId);
            }
        }
    }

    return true;
}

bool TreeSupportSearchTip::samplingOneFaceTips(MyMesh& mesh,OpenMesh::FaceHandle face, std::vector<SupportTip>& faceSamplingPointV)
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
        tipv.emplace_back(pTemp,normalTemp,INIT_SUPPORT_TIP_ARR,faceId);
        faceSamplingPointV.push_back(tipv[tipv.size()-1]);
    }
    double edgeLen = Math3DHelper::distance(tipv[0].point,tipv[1].point);
    int seg1 = std::ceil(edgeLen/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
    for(int i=0;i<seg1;i++) //面片内部插点
    {
        seg1P = (tipv[1].point-tipv[0].point)*(float(i+1)/(seg1+1)) + tipv[0].point;
        double seg1pToV2Len = Math3DHelper::distance(tipv[2].point,seg1P);
        int seg2 = std::ceil(seg1pToV2Len/TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity);
        for(int j=0;j<seg2;j++)
        {
            seg2P = (seg1P-tipv[2].point)*(float(j+1)/(seg2+1)) + tipv[2].point;
            //faceSamplingPointV.push_back({seg2P,normalTemp});
            faceSamplingPointV.emplace_back(seg2P,normalTemp,INIT_SUPPORT_TIP_ARR,faceId);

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
    if(reinforceLowestPtsFlag)
    {
        MeshCommonArg::getBallRegionFacesByVertHandle(mesh,centerVert,reinforceBallR, faceInBallVecOut); //有一种情况，球体半径范围内内环朝下，中环朝上，外环再朝下，这样外环也会被搜索出来加支撑，这种情况认为是合理的。
    }
    std::vector<SupportTip> faceSamplingPointV;
    for(auto& faceTemp:faceInBallVecOut)
    {
        if(mesh.texture_index(faceTemp) == UP_FACE_INDEX)
            continue;
        samplingOneFaceTips(mesh,faceTemp, faceSamplingPointV);
    }

    unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));

    SupportTipComparator::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;

    for(auto& supportPTemp: faceSamplingPointV)
    {
        if(Math3DHelper::distance(supportPTemp.point,centerVertP) > reinforceBallR)
            continue;
        if(supportPTemp.point[2] < centerVertP[2]) //中心点以下的点作为加强点没有意义
            continue;
        const auto& res = tempSet.insert(supportPTemp);
        if(res.second)
        {
            vertAroundTip.push_back(supportPTemp);
        }

    }

    return true;
}

bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFast_old(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1e4f;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域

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
    for(int t=0;t<supportFaceVVItrV.size();t++)
    {
        std::vector<SupportTip> oneAreaTip;

        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr = supportFaceVVItrV[t];
        oneAreaTip.clear();
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);


          // 偏置，边缘加强采样功能暂时关闭。
         std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
         MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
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
         MeshCommonArg::offset_contours(contourVec, -(supportAreaBoundaryOffsetDis + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity),offsetFilterContours);
         std::vector<std::vector<PointInPolygon::Point>> contoursPolygen;
         MeshCommonArg::exchangeContourFromQvec2PolygonPoint(offsetFilterContours,contoursPolygen );
         std::vector<std::vector<std::vector<PointInPolygon::Point>>> classifyContoursPolygonVec;
         MeshCommonArg::classifyContours(contoursPolygen,classifyContoursPolygonVec); //对偏置后的轮廓线完成了分组，每组中的0序号是外层轮廓线

         /*
         int cntTemp = 0;
         constexpr float kScale = 1e4f;
         // for(auto& contoursPolygen:classifyContoursPolygonVec)
         {
             std::vector<QVector3D> pointVec;
             for(auto& line:contourVec)
             {
                for(auto& p:line)
                {
                    pointVec.emplace_back(p[0],p[1],p[2]);
                }
             }
             QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVec_";
             pathTemp += QString::number(cntTemp);
             pathTemp += ".obj";
             MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

         }

        // for(auto& contoursPolygen:classifyContoursPolygonVec)
         {
             cntTemp++;
             std::vector<QVector3D> pointVec;
             for(auto& line:contoursPolygen)
             {
                for(auto& p:line)
                {
                    pointVec.emplace_back((float)p.x/kScale,(float)p.y/kScale,0);
                }
             }
             QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\offsetLineGroup_";
             pathTemp += QString::number(cntTemp);
             pathTemp += ".obj";
             MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

         }
    */



         std::vector<SupportTip> faceSamplingPointOffetFilterV;
         faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
         //在 xy 平面上判断是否包含在轮廓线中
         for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
                PointInPolygon::Point polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                }
         });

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

        // SupportTipComparator::updateDistance(50);
        //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);


        //方便调试，暂时不做随机处理
        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
        for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
       // for(const auto& pTemp:faceSamplingPointOffetFilterV)
        {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

        }
        //用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
        #pragma omp critical(noConcurrentArea)
        {
            supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        }

        //supportFaceVVItr++;
    }

    end_timer("samplingSupportFaceAreasTips time");
    //});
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
                OpenMesh::Vec3d& pNext = path[i];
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
bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFast(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float supportFaceExpandOffset = curConfig.configNew.supportFaceExpandOffset;
    float areaInsideDensity = TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1.0e6f;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域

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
        if(faceAreaIndex<11 &&faceAreaIndex>9) //1 modify2
        {
            //faceAreaIndex = faceAreaIndex;
        }

        std::vector<SupportTip> oneAreaTip;

        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr = supportFaceVVItrV[faceAreaIndex];

        oneAreaTip.clear();
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);


        // 偏置，边缘加强采样功能暂时关闭。
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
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

        int outsideBoundaryIndex; //NoImpendency 非悬空
        getSupportFaceAreaNoImpendencyPartBoundary(mesh,boundaryLineResVec,outsideBoundaryIndex,noImdepencyOpenboundaryResVec,oppositeNoImdepencyLineResVec,noImdepencyCloseLinePairVec);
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
        filterNoImdepencyCurContour(oppositeNoImdepencyCloseContourVec,noImdepencyOpenContourVec,validContoursBIndexV );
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
        contoursADecreaseOpenB(contourVec,validNoImdepencyOpenContourVec,validIsLeftDirVec,outsideBoundaryIndex, m_supportAreaToNoDepencyBoundaryMap[faceAreaIndex],supportFaceExpandOffset,clip_contoursBOffsetFilterPath,clip_contoursBOffsetOriginalPath,clip_contoursBOffsetIntersectionPath,remainAreaPaths);


        TreeSupportLib_ClipperLib::Paths openLineHalfExpandpathsTest;
        { //test
            /*
            if(faceAreaIndex==1)
            {
                std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec_inex0;
                validNoImdepencyOpenContourVec_inex0.push_back(validNoImdepencyOpenContourVec[0]);
                MeshCommonArg::offset_openContours6(validNoImdepencyOpenContourVec_inex0, 2.0,openLineHalfExpandpathsTest);

            }
*/
           }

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
                    if(areaTemp < areaInsideDensity*areaInsideDensity*4) //采样密度的平方区域
                    //if(areaTemp < anchorDistance*anchorDistance*3.14) //anchorDistance*anchorDistance  锚点间距围成的面积更合适，因为插值点会经历锚点间距的过滤处理，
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

/*
        // for(auto& contoursPolygen:classifyContoursPolygonVec) // 悬垂区域边缘线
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
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVecXY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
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
                if(faceAreaIndex != 10)
                    continue;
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
*/


        std::vector<SupportTip> faceSamplingPointOffetFilterV;
        faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
        //在 xy 平面上判断是否包含在轮廓线中
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

       // std::vector<QVector3D> pointVecInsideArea;
        //std::vector<QVector3D> pointVecOutsideArea;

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




        /*
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecInsideArea_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointVecInsideArea,pathTemp.toStdString());
        pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecOutsideArea_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointVecOutsideArea,pathTemp.toStdString());
*/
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

        // SupportTipComparator::updateDistance(50);
        //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);



        /*
        //方便调试，暂时不做随机处理
        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
          for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
       // for(const auto& pTemp:faceSamplingPointOffetFilterV)
        {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

        }
        */


//用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
        #pragma omp critical(noConcurrentArea)
        {
            supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        }

        //supportFaceVVItr++;
    }

    end_timer("samplingSupportFaceAreasTips time");
    //});
    return true;
}

//非悬空偏移减法做完后还可以再对结果做整体内缩处理，因为一个支撑能覆盖一定区域距离。
bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFastNew(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float supportFaceExpandOffset = curConfig.configNew.supportFaceExpandOffset;
    float areaInsideDensity = TreeSupportConfigHelper::treeSupportConfig._areaInsideDensity;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1.0e6f;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域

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
        if(faceAreaIndex<11 &&faceAreaIndex>9) //1 modify2
        {
            //faceAreaIndex = faceAreaIndex;
        }

        std::vector<SupportTip> oneAreaTip;

        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr = supportFaceVVItrV[faceAreaIndex];

        oneAreaTip.clear();
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);


        // 偏置，边缘加强采样功能暂时关闭。
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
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

        int outsideBoundaryIndex; //NoImpendency 非悬空
        getSupportFaceAreaNoImpendencyPartBoundary(mesh,boundaryLineResVec,outsideBoundaryIndex,noImdepencyOpenboundaryResVec,oppositeNoImdepencyLineResVec,noImdepencyCloseLinePairVec);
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
        filterNoImdepencyCurContour(oppositeNoImdepencyCloseContourVec,noImdepencyOpenContourVec,validContoursBIndexV );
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
        contoursADecreaseOpenB(contourVec,validNoImdepencyOpenContourVec,validIsLeftDirVec,outsideBoundaryIndex, m_supportAreaToNoDepencyBoundaryMap[faceAreaIndex],supportFaceExpandOffset,clip_contoursBOffsetFilterPath,clip_contoursBOffsetOriginalPath,clip_contoursBOffsetIntersectionPath,remainAreaPaths);


        TreeSupportLib_ClipperLib::Paths openLineHalfExpandpathsTest;
        { //test
            /*
            if(faceAreaIndex==1)
            {
                std::vector<std::vector<QVector3D>> validNoImdepencyOpenContourVec_inex0;
                validNoImdepencyOpenContourVec_inex0.push_back(validNoImdepencyOpenContourVec[0]);
                MeshCommonArg::offset_openContours6(validNoImdepencyOpenContourVec_inex0, 2.0,openLineHalfExpandpathsTest);

            }
*/
           }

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

/*
        // for(auto& contoursPolygen:classifyContoursPolygonVec) // 悬垂区域边缘线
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
            pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVecXY_";
            pathTemp1 +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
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
                if(faceAreaIndex != 10)
                    continue;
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
*/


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
        std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonBoundaryVec;
        for(auto& paths:classifyContoursPolygonVec) //expandFilterclassifyContoursPolygonVec 扩张过滤后的结果再进行缩进过滤
        {
            TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
            MeshCommonArg::offset_openContours5(paths, (-1.f)*0.01,input_pathsBOffset);
            //std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVecTemp;
            //MeshCommonArg::classifyContours(input_pathsBOffset,classifyContoursPolygonVecTemp);
            //std::copy(classifyContoursPolygonVecTemp.begin(),classifyContoursPolygonVecTemp.end(),std::back_inserter(classifyContoursPolygonBoundaryVec));

            classifyContoursPolygonBoundaryVec.push_back(std::move(input_pathsBOffset));
        }
        std::vector<SupportTip> boundarySupportTipVec;
        std::vector<OpenMesh::Vec3d> xyBoundaryPointVec;
        getBoundarySamplingPoint(classifyContoursPolygonBoundaryVec, xyBoundaryPointVec); //classifyContoursPolygonVec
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
        int resFalsePointCnt = 0;
        int resFalsePointIndex = 0;
        std::vector<int> resFalsePointIndexVec;
        for(auto& xyPoint:xyBoundaryPointVec)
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
                tipTemp.point = {intersect_pt[0],intersect_pt[1],intersect_pt[2]};
                tipTemp.attr = SUPPORT_FACE_POINT;
                tipTemp.attrChild = SUPPORT_FACE_POINT;
                tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(intersect_id));
                boundarySupportTipVec.push_back(std::move(tipTemp));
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
        std::cout<< "resFalsePointCnt=="<<resFalsePointCnt <<" xyBoundaryPointVec.size()=="<<xyBoundaryPointVec.size()<<std::endl;
        if(resFalsePointCnt>0)
        {
            //assert(!(resFalsePointCnt>0));
        }

        /////////////test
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
            float rSq = anchorDistance*anchorDistance; //这个值不该写死
            kdtree.radiusSearch(centerP,rSq,indexDistances);


            filterSupportTipIndexV.push_back(t);
            for(auto& j:indexDistances)
            {
                selectFlagV[j.first] = true;
            }

            // SupportTip& p = faceSamplingPointV[t];
            // TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
            // bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            // if(isInArea)
            // {
            //     //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
            //     oneAreaTip.push_back(p);
            //     filterSupportTipIndexV.push_back(t);
            //     for(auto& j:indexDistances)
            //     {
            //         selectFlagV[j.first] = true;
            //     }
            // }
            // else
            // {
            //     selectFlagV[t] = true;
            // }


        }

       for(auto& supportTipIndex:filterSupportTipIndexV)
        {
            SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : faceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
            TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
            bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
            if(isInArea)
            {
                //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                oneAreaTip.push_back(p);
            }
        }



        /*
        QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecInsideArea_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointVecInsideArea,pathTemp.toStdString());
        pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\pointVecOutsideArea_";
        pathTemp +=QString::number(faceAreaIndex) +"_"+ QString::number(cntTemp);
        pathTemp += ".obj";
        MeshCommonArg::writePoints( pointVecOutsideArea,pathTemp.toStdString());
*/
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

        // SupportTipComparator::updateDistance(50);
        //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);



        /*
        //方便调试，暂时不做随机处理
        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
          for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
       // for(const auto& pTemp:faceSamplingPointOffetFilterV)
        {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

        }
        */


//用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
        #pragma omp critical(noConcurrentArea)
        {
            supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        }

        //supportFaceVVItr++;
    }

    end_timer("samplingSupportFaceAreasTips time");
    //});
    return true;
}

// edited by bhx
bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFast_BHX(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> supportFaceVVItrV;
    auto supportFaceVVItrTemp = supportFaceVV.begin();
    while(supportFaceVVItrTemp != supportFaceVV.end())
    {
        supportFaceVVItrV.push_back(supportFaceVVItrTemp);
        supportFaceVVItrTemp++;
    }

    start_timer();
#pragma omp parallel for   //num_threads(5) schedule(dynamic,100)
    for(int t=0;t<supportFaceVVItrV.size();t++)
    {
        std::vector<SupportTip> oneAreaTip;
        oneAreaTip.clear();
        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr = supportFaceVVItrV[t];        
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);

         // 偏置，边缘加强采样功能暂时关闭。
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
//        end_timer("getFaceAreaBoundary");
        std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
        for(auto& line:boundaryLineResVec)
        {
            std::vector<QVector3D> contourTemp;
            MeshCommonArg::convertHfeBoundary2Contour(mesh, true, line,contourTemp);
            contourVec.push_back(std::move(contourTemp));
        }

        std::vector<vector<QVector3D>> edgeLines;
        searchNoSupportEdges(mesh, MAIN_MESH, supportArea, edgeLines, t);
//        end_timer("searchNoSupportEdges");
        int cntTemp = 0;
        cntTemp++;
        // 悬垂面边缘线和投影
        {
//            int i = 0;
//            for(auto& line:edgeLines)
//            {
//                std::vector<QVector3D> edgeVecXY;
//                for (auto iter : line) {
//                    edgeVecXY.push_back(QVector3D(iter.x(), iter.y(),0));
//                }
//                QString path = "E:\\test_output\\edgeLines_";
//                path +=QString::number(t) +"_"+ QString::number(cntTemp) + "_" + QString::number(i);
//                path += ".obj";
////                MeshCommonArg::writePoints( line, path.toStdString());

//                QString path2 = "E:\\test_output\\edgeLinesxy_";
//                path2 +=QString::number(t) +"_"+ QString::number(cntTemp) + "_" + QString::number(i);
//                path2 += ".obj";
//                MeshCommonArg::writePoints( edgeVecXY, path2.toStdString());
//                i++;
//            }
        }

        constexpr float kScale = 1.0e6f;
        TreeSupportLib_ClipperLib::Paths input_paths;
        TreeSupportLib_ClipperLib::Paths offsetPaths;
        MeshCommonArg::PathLists outputs;
        MeshCommonArg::offset_contours_BHX(edgeLines, supportAreaBoundaryOffsetDis, outputs);
        {
//        std::vector<QVector3D> pointVec;
//        int id = 0;
//        for(auto& pathgroup:outputs){
//            id++;
//            int gid = 0;
//            for (auto path : pathgroup) {
//                gid++;
//                for(int index=0;index<path.size();index++)
//                {
//                    TreeSupportLib_ClipperLib::IntPoint& p = path[index];
//                    pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
//                    OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
//                    TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
//                    OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
//                    std::vector<QVector3D> linePointVec;
//                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
//                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );
//                }
//                if(t==87){
//                    QString path1 = "E:\\test_output\\offsetpath_";
//                    path1 +=QString::number(t) +"_"+ QString::number(id) + "_"+ QString::number(gid);
//                    path1 += ".obj";
//                    MeshCommonArg::writePoints( pointVec, path1.toStdString());
//                }
//            }
//        }
        }
        std::for_each(contourVec.cbegin(), contourVec.cend(), [&](const std::vector<QVector3D> &contour) {
            TreeSupportLib_ClipperLib::Path input_path;
            std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
                input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
            });
            input_paths.push_back(std::move(input_path));
        });
//        end_timer("offset_contours");
        TreeSupportLib_ClipperLib::Clipper clipper;
        TreeSupportLib_ClipperLib::Paths clipped_paths, vaild_paths, output_paths;
        for (int i=0; i<outputs.size();i++) {
            auto checkPt = TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(edgeLines[i][0].x() * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(edgeLines[i][0].y() * kScale));
            clipper.Clear();
            clipped_paths.clear();
            clipper.AddPaths(input_paths, TreeSupportLib_ClipperLib::ptSubject, true);
            clipper.AddPaths(outputs[i], TreeSupportLib_ClipperLib::ptClip, true);
            clipper.Execute(TreeSupportLib_ClipperLib::ctIntersection, clipped_paths, TreeSupportLib_ClipperLib::pftNonZero);
            if(clipped_paths.size()>1){
                int res = 0;
                for (auto path : clipped_paths) {
                    res = TreeSupportLib_ClipperLib::PointInPolygon(checkPt, path);
                    if(res != 0){
                        vaild_paths.push_back(path);
                        break;
                    }
                }
            }else if(clipped_paths.size() == 1){
                vaild_paths.push_back(clipped_paths[0]);
            }

        }
//        end_timer("valid paths");
        clipper.Clear();
        clipper.AddPaths(input_paths, TreeSupportLib_ClipperLib::ptSubject, true);
        clipper.AddPaths(vaild_paths, TreeSupportLib_ClipperLib::ptClip, true);
        clipper.Execute(TreeSupportLib_ClipperLib::ctDifference, output_paths, TreeSupportLib_ClipperLib::pftNonZero);
        std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        MeshCommonArg::classifyContours(output_paths,classifyContoursPolygonVec);
//        end_timer("clipper path");

        // 被裁剪区域和裁剪区域
        {
//            std::vector<QVector3D> input_pathsVec, offsetPathsVec;
//            for(auto& path:input_paths)
//            {
//                for(int index=0;index<path.size();index++)
//                {
//                    TreeSupportLib_ClipperLib::IntPoint& p = path[index];
//                    input_pathsVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
//                    OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
//                    TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
//                    OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
//                    std::vector<QVector3D> linePointVec;
//                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
//                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(input_pathsVec) );
//                }
//            }
//            for(auto& path:offsetPaths)
//            {
//                for(int index=0;index<path.size();index++)
//                {
//                    TreeSupportLib_ClipperLib::IntPoint& p = path[index];
//                    offsetPathsVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
//                    OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
//                    TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
//                    OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
//                    std::vector<QVector3D> linePointVec;
//                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
//                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(offsetPathsVec) );
//                }
//            }
//            QString path = "E:\\test_output\\input_paths_";
//            path +=QString::number(t) +"_"+ QString::number(cntTemp);
//            path += ".obj";
//            MeshCommonArg::writePoints( input_pathsVec, path.toStdString());
//            QString path1 = "E:\\test_output\\offset_paths_";
//            path1 +=QString::number(t) +"_"+ QString::number(cntTemp);
//            path1 += ".obj";
//            MeshCommonArg::writePoints( offsetPathsVec, path1.toStdString());
        }

        // 有效裁剪区域
        {
//            std::vector<QVector3D> valid_pathsVec;
//            for(auto& path:vaild_paths)
//            {
//                for(int index=0;index<path.size();index++)
//                {
//                    TreeSupportLib_ClipperLib::IntPoint& p = path[index];
//                    valid_pathsVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
//                    OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
//                    TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
//                    OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
//                    std::vector<QVector3D> linePointVec;
//                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
//                    std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(valid_pathsVec) );
//                }
//            }
//            QString path1 = "E:\\test_output\\valid_paths_";
//            path1 +=QString::number(t) +"_"+ QString::number(cntTemp);
//            path1 += ".obj";
//            MeshCommonArg::writePoints( valid_pathsVec, path1.toStdString());
        }

        // 裁剪后区域
        {
//            std::vector<QVector3D> pointVec;
//            for(auto& paths:classifyContoursPolygonVec)
//            {
//                for(auto& path:paths)
//                {
//                    for(int index=0;index<path.size();index++)
//                    {
//                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
//                        pointVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
//                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
//                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
//                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
//                        std::vector<QVector3D> linePointVec;
//                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
//                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(pointVec) );


//                    }
//                }
//            }
//            QString pathTemp = "E:\\test_output\\offsetLineGroup_";
//            pathTemp +=QString::number(t) +"_"+ QString::number(cntTemp);
//            pathTemp += ".obj";
//            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }

        std::vector<SupportTip> faceSamplingPointOffetFilterV;
        faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
        //在 xy 平面上判断是否包含在轮廓线中
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

        for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
            const auto& res = tempSet.insert(p);
            if(res.second)
            {
                TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea){
                    //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                    oneAreaTip.push_back(p);
                }else{
                    tempSet.erase(res.first);
                }
            }


        });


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

        // SupportTipComparator::updateDistance(50);
        //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);



        /*
        //方便调试，暂时不做随机处理
        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
          for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
       // for(const auto& pTemp:faceSamplingPointOffetFilterV)
        {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

        }
        */


//用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
#pragma omp critical(noConcurrentArea)
        {
            supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        }

        //supportFaceVVItr++;
    }

    end_timer("samplingSupportFaceAreasTips time");
    return true;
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
bool TreeSupportSearchTip::contoursADecreaseOpenB(std::vector<std::vector<QVector3D>> &contoursA,std::vector<std::vector<QVector3D>> &contoursBIn,std::vector<bool>& validIsLeftDirVec,int outsideBoundaryIndex, const std::unordered_set<std::pair<TreeSupportLib_ClipperLib::IntPoint,TreeSupportLib_ClipperLib::IntPoint>,NoDepencyEdgeHashCal,NoDepencyEdgeComparator>& nodepencyEdgeSet,float offsetDis,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetFilterPath,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetOriginalPath,TreeSupportLib_ClipperLib::Paths& clip_contoursBOffsetIntersectionPath ,TreeSupportLib_ClipperLib::Paths& output_paths)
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
    float outsideBoundaryLen = 0;
    auto& outsideLine = contoursA[outsideBoundaryIndex];
    for(int i=0;i<(outsideLine.size()-1);i++)
    {
        outsideBoundaryLen += Math3DHelper::distance(outsideLine[i],outsideLine[i+1]);
    }
    outsideBoundaryLen += Math3DHelper::distance(outsideLine[0],outsideLine[outsideLine.size()-1]); //封闭曲线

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
            for(auto& supportOffsetpathsOffsetClssfyTemp:supportOffsetpathsOffsetClssfyVTemp)
            {
                    bool isfind = false;
                    for(int i=0;i<supportOffsetpathsOffsetClssfyTemp.size();i++)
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

bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFast_old3(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1e4f;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域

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
    for(int t=0;t<supportFaceVVItrV.size();t++)
    {
        std::vector<SupportTip> oneAreaTip;
        oneAreaTip.clear();
        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr = supportFaceVVItrV[t];        
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);

         // 偏置，边缘加强采样功能暂时关闭。
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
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
        MeshCommonArg::offset_contours(contourVec, -(supportAreaBoundaryOffsetDis + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity),offsetPaths);
        std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
        MeshCommonArg::classifyContours(offsetPaths,classifyContoursPolygonVec);


        int cntTemp = 0;
        constexpr float kScale = 1.0e6f;
        cntTemp++;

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
            pathTemp +=QString::number(t) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            //MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

            QString pathTemp1 = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVecXY_";
            pathTemp1 +=QString::number(t) +"_"+ QString::number(cntTemp);
            pathTemp1 += ".obj";
            //MeshCommonArg::writePoints( pointxyVec,pathTemp1.toStdString());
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
            pathTemp +=QString::number(t) +"_"+ QString::number(cntTemp);
            pathTemp += ".obj";
            //MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }

        std::vector<SupportTip> faceSamplingPointOffetFilterV;
        faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
        //在 xy 平面上判断是否包含在轮廓线中
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

        for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
            const auto& res = tempSet.insert(p);
            if(res.second)
            {
                TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                    oneAreaTip.push_back(p);

                }
                else
                {
                    tempSet.erase(res.first);
                }
            }


        });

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

        // SupportTipComparator::updateDistance(50);
        //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);



        /*
        //方便调试，暂时不做随机处理
        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
          for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
       // for(const auto& pTemp:faceSamplingPointOffetFilterV)
        {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

        }
        */


//用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
#pragma omp critical(noConcurrentArea)
        {
            supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        }

        //supportFaceVVItr++;
    }

    end_timer("samplingSupportFaceAreasTips time");
    //});
    return true;
}

bool TreeSupportSearchTip::samplingSupportFaceAreasTipsFast_old2(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::pair<std::set<std::vector<OpenMesh::FaceHandle>>::iterator, std::vector<SupportTip>>>& supportFaceTipV)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float supportAreaBoundaryOffsetDis = curConfig.configOld.supportParaBar.borderOffset;
    float anchorDistance = curConfig.configOld.supportParaBar.anchorDistance;
    //最外层轮廓线内缩 距离 A,进行过滤，再将内缩后的线外扩 A/2 ,外扩后的轮廓线上进行插值，这样可以保证边缘轮廓点与内部轮廓点保持一定间距，不会偶尔有些点靠太近
    constexpr float kScale = 1e4f;
    //  for_each(supportFaceVV.begin(),supportFaceVV.end(),[&]( const std::vector<OpenMesh::FaceHandle>& supportArea){ //每次处理一个悬垂面联通区域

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
    for(int t=0;t<supportFaceVVItrV.size();t++)
    {
        std::vector<SupportTip> oneAreaTip;

        std::set<std::vector<OpenMesh::FaceHandle>>::iterator supportFaceVVItr = supportFaceVVItrV[t];
        oneAreaTip.clear();
        std::vector<SupportTip> faceSamplingPointV;
        const std::vector<OpenMesh::FaceHandle>& supportArea = *supportFaceVVItr;
        samplingFaceTips(mesh, supportArea, faceSamplingPointV);


        // /* 偏置，边缘加强采样功能暂时关闭。
        std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
        MeshCommonArg::getFaceAreaBoundary(mesh,supportArea,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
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
        MeshCommonArg::offset_contours(contourVec, -(supportAreaBoundaryOffsetDis + TreeSupportConfigHelper::treeSupportConfig._areaRoudDensity),offsetFilterContours);
        std::vector<std::vector<PointInPolygon::Point>> contoursPolygen;
        MeshCommonArg::exchangeContourFromQvec2PolygonPoint(offsetFilterContours,contoursPolygen );
        std::vector<std::vector<std::vector<PointInPolygon::Point>>> classifyContoursPolygonVec;
        MeshCommonArg::classifyContours(contoursPolygen,classifyContoursPolygonVec); //对偏置后的轮廓线完成了分组，每组中的0序号是外层轮廓线

        /*
        int cntTemp = 0;
        constexpr float kScale = 1e4f;
        // for(auto& contoursPolygen:classifyContoursPolygonVec)
        {
            std::vector<QVector3D> pointVec;
            for(auto& line:contourVec)
            {
                for(auto& p:line)
                {
                    pointVec.emplace_back(p[0],p[1],p[2]);
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\contourVec_";
            pathTemp += QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }

        // for(auto& contoursPolygen:classifyContoursPolygonVec)
        {
            cntTemp++;
            std::vector<QVector3D> pointVec;
            for(auto& line:contoursPolygen)
            {
                for(auto& p:line)
                {
                    pointVec.emplace_back((float)p.x/kScale,(float)p.y/kScale,0);
                }
            }
            QString pathTemp = "E:\\zyl\\modelData\\supportModelData\\outputData\\offsetLineGroup_";
            pathTemp += QString::number(cntTemp);
            pathTemp += ".obj";
            MeshCommonArg::writePoints( pointVec,pathTemp.toStdString());

        }
        */




        std::vector<SupportTip> faceSamplingPointOffetFilterV;
        faceSamplingPointOffetFilterV.reserve(faceSamplingPointV.size());
        //在 xy 平面上判断是否包含在轮廓线中
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

        for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
            const auto& res = tempSet.insert(p);
            if(res.second)
            {
                PointInPolygon::Point polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                    oneAreaTip.push_back(p);

                }
                else
                {
                    tempSet.erase(res.first);
                }
            }


        });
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

        // SupportTipComparator::updateDistance(50);
        //  SupportTipComparator::updateDistance(200);
        //   SupportTipComparator::updateDistance(400);


        /*
        //方便调试，暂时不做随机处理
        unsigned seed = std::chrono::system_clock::now ().time_since_epoch ().count ();
        //std::shuffle(faceSamplingPointV.begin(), faceSamplingPointV.end(), std::default_random_engine (seed));
        SupportTipComparator::updateDistance(anchorDistance);
        std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换
        //  for(const auto& pTemp:faceSamplingPointV) //采用的是与set中元素逐个比较的方法，136528个点做比较，真正插入oneAreaTip的点是200个样子，速度还行，调试状态0.8秒完成，考虑是否有必要用点云去重方法，这个方法的弊端是支撑点间距要足够大，否则要过滤及插入oneAreaTip的点会很多，效率就会明显慢下来
        for(const auto& pTemp:faceSamplingPointOffetFilterV)
        {

            const auto& res = tempSet.insert(pTemp);
            if(res.second)
            {
                oneAreaTip.push_back(pTemp);
            }

        }
        */
//用kd树去重方法可以减少set插入的匹对，但应该也没什么明显效果提速，因为tempSet中的元素不会有多少个，间距摆在那。
#pragma omp critical(noConcurrentArea)
        {
            supportFaceTipV.emplace_back(supportFaceVVItr,oneAreaTip);
        }

        //supportFaceVVItr++;
    }

    end_timer("samplingSupportFaceAreasTips time");
    //});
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
                //MeshCommonArg::getCylinderRegionFacesByHalfedgFilterUpFace(mesh, hfe,reinforceBallR,faceInCylinderVec);
                MeshCommonArg::getCylinderRegionFacesByHalfedg(mesh, hfe,reinforceBallR,faceInCylinderVec); //这个函数不过滤边周围的朝上的面片，这样方便检查最低线是否查找正确，不正确的区域导入程序运行即可跟踪调试。
                lineRangeFaceVOut.emplace_back(hfe,faceInCylinderVec);
            }
        }
    }

    return true;

}
//一簇最低线的周围采样，多簇需要多次循环调用
bool TreeSupportSearchTip::samplingLowestLineTips(MyMesh& mesh,std::set<std::vector<OpenMesh::HalfedgeHandle>>& supportEdgeVV,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>& lineRangeFaceVOut,std::vector<SupportTip>& lowestLinesAroundTip)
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
                //MeshCommonArg::getCylinderRegionFacesByHalfedgFilterUpFace(mesh, hfe,reinforceBallR,faceInCylinderVec);
                MeshCommonArg::getCylinderRegionFacesByHalfedg(mesh, hfe,reinforceBallR,faceInCylinderVec); //这个函数不过滤边周围的朝上的面片，这样方便检查最低线是否查找正确，不正确的区域导入程序运行即可跟踪调试。
                lineRangeFaceVOut.emplace_back(hfe,faceInCylinderVec);
            }
        }
    }

    std::vector<SupportTip> faceSamplingPointV;
    SupportTipComparator::updateDistance(lowestAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet;
    for(auto& aroundFaceSetP:lineRangeFaceVOut)
    {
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
            if(std::abs(Math3DHelper::dotProduct(fnTemp,hfDir)) > std::cos(Math3DHelper::angleToRadian(70)))//这类面片通常不在该边的两侧，而是顶点附近的面片，角度上不需要加强支撑的区域
                continue;
            samplingOneFaceTips(mesh,faceTemp, faceSamplingPointV);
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
                            lowestLinesAroundTip.push_back(supportPTemp);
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
    float lowestFaceAnchorDistance = TreeSupportConfigHelper::treeSupportConfig.lowestFaceAnchorDistance;
    lowestFaceAnchorDistance = curConfig.configOld.supportParaBar.anchorDistance /2; //局部最低面的密度参照 悬垂面密度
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

bool TreeSupportSearchTip::samplingLowestFaceTipsNew(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,LowestFaceAreaDescribe& supportLowestFaceDes,std::vector<SupportTip>& lowestOneFaceAreaTip)
{
    if(!supportLowestFaceDes.isImpendency &&supportLowestFaceDes.isOffsetDisapear)
        return true; //非悬空且缩进消失的局部最低面不做采样
    //if(supportLowestFaceDes.isOffsetDisapear)
       // return true;
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestFaceAnchorDistance = TreeSupportConfigHelper::treeSupportConfig.lowestFaceAnchorDistance;
    lowestFaceAnchorDistance = curConfig.configOld.supportParaBar.anchorDistance /2; //局部最低面的密度参照 悬垂面密度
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
            std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonBoundaryVec;
            for(auto& paths:classifyContoursPolygonVec) //expandFilterclassifyContoursPolygonVec 扩张过滤后的结果再进行缩进过滤
            {
                TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
                MeshCommonArg::offset_openContours5(paths, (-1.f)*0.01,input_pathsBOffset);
                classifyContoursPolygonBoundaryVec.push_back(std::move(input_pathsBOffset));
            }
            std::vector<SupportTip> boundarySupportTipVec;
            std::vector<OpenMesh::Vec3d> xyBoundaryPointVec;
            getBoundarySamplingPoint( classifyContoursPolygonBoundaryVec, xyBoundaryPointVec); //classifyContoursPolygonVec
            for(auto& xyPoint:xyBoundaryPointVec)
            {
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
                    tipTemp.point = {intersect_pt[0],intersect_pt[1],intersect_pt[2]};
                    tipTemp.attr = LOWEST_FACE_POINT;
                    tipTemp.attrChild = LOWEST_FACE_POINT_NoImpendency;
                    tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                    tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(intersect_id));
                    boundarySupportTipVec.push_back(std::move(tipTemp));
                }
                else
                {
                    //assert(res);
                    //bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceIdArea,isHitFront);

                    res = res;
                }

            }

            /////////////test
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
                float rSq = lowestFaceAnchorDistance*lowestFaceAnchorDistance; //这个值不该写死
                kdtree.radiusSearch(centerP,rSq,indexDistances);


                filterSupportTipIndexV.push_back(t);
                for(auto& j:indexDistances)
                {
                    selectFlagV[j.first] = true;
                }
            }

           for(auto& supportTipIndex:filterSupportTipIndexV)
            {
                SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : faceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
                TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                    lowestOneFaceAreaTip.push_back(p);
                }
            }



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
            std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonBoundaryVec;
            for(auto& paths:classifyContoursPolygonVec) //expandFilterclassifyContoursPolygonVec 扩张过滤后的结果再进行缩进过滤
            {
                TreeSupportLib_ClipperLib::Paths input_pathsBOffset;
                MeshCommonArg::offset_openContours5(paths, (-1.f)*0.01,input_pathsBOffset);
                classifyContoursPolygonBoundaryVec.push_back(std::move(input_pathsBOffset));
            }
            std::vector<SupportTip> boundarySupportTipVec;
            std::vector<OpenMesh::Vec3d> xyBoundaryPointVec;
            getBoundarySamplingPoint(classifyContoursPolygonVec, xyBoundaryPointVec);
            for(auto& xyPoint:xyBoundaryPointVec)
            {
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
                    tipTemp.point = {intersect_pt[0],intersect_pt[1],intersect_pt[2]};
                    tipTemp.attr = LOWEST_FACE_POINT;
                    tipTemp.attrChild = LOWEST_FACE_POINT_Impendency;
                    tipTemp.tipId = TreeSupportConfigHelper::getTipID();
                    tipTemp.normnal = mesh.calc_face_normal(OpenMesh::FaceHandle(intersect_id));
                    boundarySupportTipVec.push_back(std::move(tipTemp));
                }
                else
                {
                    //assert(res);
                    //bool res = collisionCheckHelpler->intersect(ray_origin,ray_direction,intersect_id,intersect_pt,faceIdArea,isHitFront);

                    res = res;
                }

            }

            /////////////test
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
                float rSq = lowestFaceAnchorDistance*lowestFaceAnchorDistance; //这个值不该写死
                kdtree.radiusSearch(centerP,rSq,indexDistances);


                filterSupportTipIndexV.push_back(t);
                for(auto& j:indexDistances)
                {
                    selectFlagV[j.first] = true;
                }
            }

           for(auto& supportTipIndex:filterSupportTipIndexV)
            {
                SupportTip& p = supportTipIndex<boundarySupportTipVec.size()?boundarySupportTipVec[supportTipIndex] : faceSamplingPointV[supportTipIndex-boundarySupportTipVec.size()];
                TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
                bool isInArea = MeshCommonArg::checkPolyonPointInOrOnLineGroup(classifyContoursPolygonVec, polygonP);
                if(isInArea)
                {
                    //faceSamplingPointOffetFilterV.push_back(p); //偏置过滤剩下的悬垂面支撑点
                    lowestOneFaceAreaTip.push_back(p);
                }
            }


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

// edited by bhx
bool TreeSupportSearchTip::samplingLowestFaceTips_BHX(MyMesh& mesh,const std::vector<OpenMesh::FaceHandle>& supportLowestFaceV,LowestFaceAreaDescribe& supportLowestFaceDes,std::vector<SupportTip>& lowestOneFaceAreaTip, int t)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float lowestFaceAnchorDistance = TreeSupportConfigHelper::treeSupportConfig.lowestFaceAnchorDistance;
    lowestFaceAnchorDistance = curConfig.configOld.supportParaBar.anchorDistance /2; //局部最低面的密度参照 悬垂面密度
    float supportAreaBoundaryOffsetDis = curConfig.configNew.lowestFaceBorderOffset;

    std::vector<SupportTip> faceSamplingPointV;
    samplingFaceTips(mesh, supportLowestFaceV,faceSamplingPointV);
    std::vector<std::vector<OpenMesh::HalfedgeHandle>> boundaryLineResVec;
    MeshCommonArg::getFaceAreaBoundary(mesh,supportLowestFaceV,boundaryLineResVec);//supportArea 可能有洞，所以会有多条轮廓线
    std::vector<std::vector<QVector3D>> contourVec; //一个悬垂联通区域的边缘线坐标线
    for(auto& line:boundaryLineResVec)
    {
        std::vector<QVector3D> contourTemp;
        MeshCommonArg::convertHfeBoundary2Contour(mesh,true,line,contourTemp);
        contourVec.push_back(std::move(contourTemp));
    }
    std::vector<vector<QVector3D>> edgeLines;
    searchNoSupportEdges(mesh, MAIN_MESH, supportLowestFaceV, edgeLines, t + 1000);
    {
//        std::vector<QVector3D> edge_pathsVec;
//        for(auto& path:edgeLines)
//        {
//            edge_pathsVec.insert(edge_pathsVec.end(),path.begin(), path.end());
//        }
//        QString path = "E:\\test_output\\edge_paths_";
//        path +=QString::number(t) +"_";
//        path += ".obj";
//        MeshCommonArg::writePoints( edge_pathsVec, path.toStdString());
    }
    constexpr float kScale = 1.0e6f;
    TreeSupportLib_ClipperLib::Paths input_paths;
    TreeSupportLib_ClipperLib::Paths offsetPaths;
    MeshCommonArg::PathLists outputs;
    MeshCommonArg::offset_contours_BHX(edgeLines, supportAreaBoundaryOffsetDis, outputs);
    std::for_each(contourVec.cbegin(), contourVec.cend(), [&](const std::vector<QVector3D> &contour) {
        TreeSupportLib_ClipperLib::Path input_path;
        std::for_each(contour.cbegin(), contour.cend(), [&](const QVector3D &vertex) {
            input_path.push_back(TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[0] * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(vertex[1] * kScale)));
        });
        input_paths.push_back(std::move(input_path));
    });

    {
//        std::vector<QVector3D> offset_pathsVec;
//        for (auto& gp : outputs) {
//            for(auto& path:gp)
//            {
//                for(int index=0;index<path.size();index++)
//                {
//                        TreeSupportLib_ClipperLib::IntPoint& p = path[index];
//                        offset_pathsVec.emplace_back((float)p.X/kScale,(float)p.Y/kScale,0);
//                        OpenMesh::Vec3d pFrom = {(float)p.X/kScale,(float)p.Y/kScale,0};
//                        TreeSupportLib_ClipperLib::IntPoint& pNext = path[(index+1)%path.size()];
//                        OpenMesh::Vec3d pTo = {(float)pNext.X/kScale,(float)pNext.Y/kScale,0};
//                        std::vector<QVector3D> linePointVec;
//                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
//                        std::copy(linePointVec.begin(),linePointVec.end(), std::back_inserter(offset_pathsVec) );
//                }
//            }
//        }

//        QString path1 = "E:\\test_output\\offset_paths_";
//        path1 +=QString::number(t) +"_";
//        path1 += ".obj";
//        MeshCommonArg::writePoints( offset_pathsVec, path1.toStdString());
    }

    TreeSupportLib_ClipperLib::Clipper clipper;
    TreeSupportLib_ClipperLib::Paths clipped_paths, vaild_paths, output_paths;
    for (int i=0; i<outputs.size();i++) {
        auto checkPt = TreeSupportLib_ClipperLib::IntPoint(static_cast<TreeSupportLib_ClipperLib::cInt>(edgeLines[i][0].x() * kScale), static_cast<TreeSupportLib_ClipperLib::cInt>(edgeLines[i][0].y() * kScale));
        clipper.Clear();
        clipped_paths.clear();
        clipper.AddPaths(input_paths, TreeSupportLib_ClipperLib::ptSubject, true);
        clipper.AddPaths(outputs[i], TreeSupportLib_ClipperLib::ptClip, true);
        clipper.Execute(TreeSupportLib_ClipperLib::ctIntersection, clipped_paths, TreeSupportLib_ClipperLib::pftNonZero);
        if(clipped_paths.size()>1){
                int res = 0;
                for (auto path : clipped_paths) {
                    res = TreeSupportLib_ClipperLib::PointInPolygon(checkPt, path);
                    if(res != 0){
                    vaild_paths.push_back(path);
                    break;
                    }
                }
        }else if(clipped_paths.size() == 1){
                vaild_paths.push_back(clipped_paths[0]);
        }

    }
    //        end_timer("valid paths");
    clipper.Clear();
    clipper.AddPaths(input_paths, TreeSupportLib_ClipperLib::ptSubject, true);
    clipper.AddPaths(vaild_paths, TreeSupportLib_ClipperLib::ptClip, true);
    clipper.Execute(TreeSupportLib_ClipperLib::ctDifference, output_paths, TreeSupportLib_ClipperLib::pftNonZero);
    std::vector<TreeSupportLib_ClipperLib::Paths> classifyContoursPolygonVec;
    MeshCommonArg::classifyContours(output_paths,classifyContoursPolygonVec);
    int cntTemp = 0;
    cntTemp++;

    //在 xy 平面上判断是否包含在轮廓线中
    SupportTipComparator::updateDistance(lowestFaceAnchorDistance);
    std::unordered_set<SupportTip,SupportTipHashCal,SupportTipComparator> tempSet; //点太多，考虑用kd 树替换

    for_each(faceSamplingPointV.begin(),faceSamplingPointV.end(),[&](const SupportTip& p){
        const auto& res = tempSet.insert(p);
        if(res.second)
        {
            TreeSupportLib_ClipperLib::IntPoint polygonP(static_cast<long long>(p.point[0]*kScale),static_cast<long long>(p.point[1]*kScale) );
            bool isInArea = MeshCommonArg::checkPolyonPointInLineGroup(classifyContoursPolygonVec, polygonP);
            if(isInArea){
                lowestOneFaceAreaTip.push_back(p);
            }else{
                tempSet.erase(res.first);
            }
        }
    });
    return true;
}

//找出的支撑线是网状的，一个探测种子半边可以反向探测，每次探测到的线都是独立的线，所以这些独立线之间可能有公共的点。

//第一步做简单一些，只考虑一片联通的元素和另一片联通的元素是否存在片与片的联通关系，有联通关系，则两个片内部的顶点需要考虑空间距离，没有联通关系则两个片的点不考虑空间关系。
//局部最低点虽然不在局部最低线上，但局部最低点的周围在局部最低线的周围，这种情况可以先不考虑，大不了这种情况下的点不做过滤，让支撑在这个位置密集些。
bool TreeSupportSearchTip::calSpaceRelation(MyMesh& mesh, std::set<std::vector<OpenMesh::FaceHandle>>& supportFaceVV,std::vector<std::set<std::vector<OpenMesh::HalfedgeHandle>>>& lowestEdgeVV,std::map<int,std::vector<std::pair<OpenMesh::HalfedgeHandle,std::set<OpenMesh::FaceHandle>>>> lowestLinesToRangeFaceMap,std::vector<OpenMesh::VertexHandle>& lowestVertV,std::map<OpenMesh::VertexHandle,std::set<OpenMesh::FaceHandle>>& lowestVertToRangeFaceMap,std::vector<std::vector<OpenMesh::FaceHandle>>& supportLowestFaceVV,VertLineFaceRelation& relationOut)
{

    std::map<OpenMesh::VertexHandle,int >& lowestVertToLowestLineMap = relationOut.lowestVertToLowestLineMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToLowestFaceMap= relationOut.lowestVertToLowestFaceMap;
    std::map<int,std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestLineToLowestFaceMap= relationOut.lowestLineToLowestFaceMap;
    std::map<OpenMesh::VertexHandle,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestVertToSupportFaceMap= relationOut.lowestVertToSupportFaceMap;
    std::map<int,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> >& lowestLineToSupportFaceMap= relationOut.lowestLineToSupportFaceMap;
    std::map<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator,std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> ,ItrCmp>& lowestFaceToSupportFaceMap= relationOut.lowestFaceToSupportFaceMap;

    //构建局部最低点与局部最低线的空间关系
    std::vector<std::set<OpenMesh::VertexHandle>> lowestLineVertSVec;
    for(auto& lowestEdgeV :lowestEdgeVV)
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
    for(auto& lowestVert :lowestVertV) //构建点线空间关系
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
    for(auto& ele:lowestVertToRangeFaceMap)
    {
        std::vector<std::vector<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToLowestFaceGroupItrSet;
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

    }
    for(auto& ele:lowestLinesToRangeFaceMap)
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
    while(supportFaceVVItr != supportFaceVV.end())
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
    int textureTemp2 = -1;
    for(auto& ele:lowestVertToRangeFaceMap)
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestVertRangeToSupportFaceGroupItrSet;
        for(auto& faceTemp:ele.second)
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestVertRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );
            }
        }
        if(lowestVertRangeToSupportFaceGroupItrSet.size()>0)
            lowestVertToSupportFaceMap[ele.first] = std::move(lowestVertRangeToSupportFaceGroupItrSet); //一个局部最低点周围 可以与多个悬垂面相邻

    }
    for(auto& ele:lowestLinesToRangeFaceMap)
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
    //for(auto& lowestFaceArea: supportLowestFaceVV)
    std::vector<std::vector<OpenMesh::FaceHandle>>::iterator supportLowestFaceVVItr2 = supportLowestFaceVV.begin();
    while(supportLowestFaceVVItr2 != supportLowestFaceVV.end())
    {
        std::vector<std::set<std::vector<OpenMesh::FaceHandle>>::iterator> lowestFaceRangeToSupportFaceGroupItrSet;

        for(auto& faceTemp:*supportLowestFaceVVItr2)
        {
            textureTemp = mesh.texture_index(faceTemp);
            if(textureTemp > GROUP_NUM_RELEATION_INIT)
            {
                lowestFaceRangeToSupportFaceGroupItrSet.push_back(idToSupportFaceVVItrMap[textureTemp - GROUP_NUM_RELEATION_INIT] );

            }
        }
        if(lowestFaceRangeToSupportFaceGroupItrSet.size()>0)
            lowestFaceToSupportFaceMap[supportLowestFaceVVItr2] = std::move(lowestFaceRangeToSupportFaceGroupItrSet);
        supportLowestFaceVVItr2++;
    }
    for(auto& ele:oldfaceTextureMap2)
    {
        mesh.set_texture_index(ele.first,ele.second);
    }

    return true;
}
