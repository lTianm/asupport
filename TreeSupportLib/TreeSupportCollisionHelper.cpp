
#include "TreeSupportCollisionHelper.h"
#include "TreeSupportConfigHelper.h"


QVector3D TreeSupportCollisionHelper::funParaInit = QVector3D(0,0,0);

void TreeSupportCollisionHelper::initCollisionCheck( MyMesh& mesh,std::function<bool()> isStopFun)
{
    m_meshBvh.build(mesh,isStopFun);
}
void TreeSupportCollisionHelper::clearCollisionCheck()
{
    m_meshBvh.clearEmbreeInterface();
}
//上下底面半径不相等的圆柱体两侧防碰撞距离，根据这个距离计算出上下底面半径要扩大的数值
float TreeSupportCollisionHelper::getAntiCollisionR(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,float antiCollision)
{
    float height = Math3DHelper::distance(centerp1,centerp2);
    float angleRadius = std::atan(height/std::abs(r1-r2));
    float increaseR = antiCollision/std::sin(angleRadius);
    return increaseR;
}
//heightError 是底部误差 ,默认为0，不做底部误差考虑，只有在探测uplink 时才做这种考虑
bool TreeSupportCollisionHelper::checkConeCollisionWithError(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel,float heightError,float coneCollErrorScal,QVector3D& intersect_ptOut)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float criticalAngle = curConfig.configOld.supportParaBar.criticalAngle;
    float linkSearchAngle = TreeSupportConfigHelper::treeSupportConfig._linkSearchAngle;
    float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision);
    //increaseR = antiCollision;
    if(std::isnan(increaseR))
        return false;
    //float coneCollErrorScal = TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal;
    float firstInsectError  = 1.f*coneCollErrorScal; //cone 的顶部误差 firstInsectError

    if(isUplink ) //这个误差值会导致link 与模型接触的挨紧程度。需要调试出一个好的参数值，挨太近可以缩小支撑进行探测。
    {
        if(connectType==TreeSupportConfigMy::VERTICAL)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(criticalAngle))*(r1+increaseR) *2*coneCollErrorScal;
        }
        else if(connectType==TreeSupportConfigMy::ROLATION_PERPENDICULAR_45)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(linkSearchAngle))*(r1+increaseR) *2*coneCollErrorScal; //从模型内部射出的射线距离第一个交点的距离容忍误差，在误差范围内则继续前进与模型碰撞检测
        }
    }
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    Traits::Point coneDir = centerp2 - centerp1;
    coneDir = coneDir.normalized();
    port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
    Math3DHelper::getRoundAndCrossLine(centerp1,r1+increaseR,centerp2,r2+increaseR,coneDir, port,roundLineVec,crossLineVec);
    /*
    std::vector<QVector3D> pointVec;
    for(auto& line:roundLineVec)
    {
       for(int i=0;i<5;i++)
       {
           Traits::Point p = line.first + (line.second - line.first)*float(i)/4;
           pointVec.emplace_back(p[0],p[1],p[2]);
       }
    }
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\checkConeCollisionCross.obj");
    pointVec.clear();
    for(int j=0;j<roundLineVec.size()/3;j++)
    {
       auto& line = roundLineVec[j];
       for(int i=0;i<5;i++)
       {
           Traits::Point p = line.first + (line.second - line.first)*float(i)/4;
           pointVec.emplace_back(p[0],p[1],p[2]);
       }
    }
    MeshCommonArg::writePoints( pointVec,"D:\\zyl\\modelData\\supportModelData\\outputData\\checkConeCollisionStrait.obj");
*/

    bool isConeCollision = checkSegmentGroupCollision(isSerachUpLinkTopPart, centerp1,  r1+increaseR, centerp2, r2+increaseR,coneDir,port,roundLineVec,firstInsectError,isSomeSegInModel,heightError,intersect_ptOut);
    return isConeCollision;
}

bool TreeSupportCollisionHelper::checkConeCollision(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,bool& isSomeSegInModel,QVector3D& intersect_ptOut)
{
    float firstInsectError  = 0.f;
    float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision);
    if(std::isnan(increaseR))
    {
        return false;
    }

    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    Traits::Point coneDir = centerp2 - centerp1;
    coneDir = coneDir.normalized();
    port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
    Math3DHelper::getRoundAndCrossLine(centerp1,r1+increaseR,centerp2,r2+increaseR,coneDir, port,roundLineVec,crossLineVec);

    bool isConeCollision = checkSegmentGroupCollision( isUplink,centerp1,  r1+increaseR, centerp2, r2+increaseR, coneDir,port,roundLineVec,firstInsectError,isSomeSegInModel,0.f,intersect_ptOut);
    return isConeCollision;
}

bool TreeSupportCollisionHelper::checkConeCollision(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port)
{
    bool isSomeSegInModel;
    return checkConeCollision(centerp1,  r1,centerp2, r2, isUplink,connectType,antiCollision, port, isSomeSegInModel);
}
bool TreeSupportCollisionHelper::checkConeCollisionWithError(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port)
{
    bool isSomeSegInModel;
    return checkConeCollisionWithError(isSerachUpLinkTopPart,centerp1,  r1,centerp2, r2, isUplink,connectType,antiCollision, port, isSomeSegInModel);
}
//centerp1 顶端 ，centerp2 下方,判断 uplink 的顶端部分的底线圆有没有穿模，底线圆距离点断的距离是 disIntoModelError
bool TreeSupportCollisionHelper::checkUplinkTopPartCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,bool isprint)
{
    static int cnt = 0;
    float disTemp = Math3DHelper::distance(centerp1, centerp2);
    if (disTemp < 1e-5)
        return true; //这种可以认为输入的两个端点重合，那么直接简单判定为穿模，不允许这种事情发生即可。
    float uplinkLen = Math3DHelper::distance(centerp1,centerp2);
    float halfWidthOnErrorLine = (disIntoModelError/uplinkLen)*(r2-r1)+r1;
    Traits::Point uplinkDir = centerp1 - centerp2;
    uplinkDir.normalize();
    Traits::Point errorLineCircleCenter = centerp1 - uplinkDir*disIntoModelError; //uplinkDir 从末端指向顶端的方向
    Traits::Point errorLineCircleCenterRange = errorLineCircleCenter + uplinkDir*0.001f; //0.001f// errorLineCircleCenterRange 是在 errorLineCircleCenter 的上方
    //判断 这条errorline位置是否有穿模现象，没有则说明没有穿模
    //std::vector<OpenMesh::Vec3f> roundPointVec;
   // Math3DHelper::getRoundPointVec(errorLineCircleCenter,uplinkDir,widthOnErrorLine/2,port, roundPointVec);

    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum; //(errorLineCircleCenter,errorLineCircleCenterRange)是厚度为0.001f 的垫片，判断这个垫片有没有跟模型碰撞
    //port = 100;
    Math3DHelper::getRoundAndCrossLine(errorLineCircleCenter,halfWidthOnErrorLine,errorLineCircleCenterRange,halfWidthOnErrorLine,uplinkDir, port,roundLineVec,crossLineVec);
    if(isprint && false)
    {
        cnt++;
        std::vector<QVector3D> linePointVec;
        std::vector<QVector3D> pointVec;
        for(int lineCnt=0;lineCnt <roundLineVec.size();lineCnt++)
        {
            auto& seg = roundLineVec[lineCnt];
            Math3DHelper::getLinePoint(seg.first,seg.second,0.005f,linePointVec);
            pointVec.push_back({seg.first[0],seg.first[1],seg.first[2]});
            pointVec.push_back({seg.second[0],seg.second[1],seg.second[2]});
        }
        QString path2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\checkUplinkTopPartCollisionWithError_"+QString::number(cnt) + ".obj";
        MeshCommonArg::writePoints(linePointVec,path2.toStdString());
        QString path3 = "D:\\zyl\\modelData\\supportModelData\\outputData\\checkUplinkTopPartCollisionWithError_pointVec_"+QString::number(cnt) + ".obj";
        MeshCommonArg::writePoints(pointVec,path3.toStdString());
    }

    QVector3D original;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
    Traits::Point intersect_pt;
    bool isHit = false;
    bool isHitFront = true;
    bool isSomeSegInModel = false;
    float coneLength = Math3DHelper::distance(centerp1,centerp2);
    for(int lineCnt=0;lineCnt <roundLineVec.size();lineCnt++)
    {
        auto& seg = roundLineVec[lineCnt];
        //bool segRes =checkSegmentCollisionFront(seg,intersect_pt,intersect_id); //穿模判断为何要指定从面片正面射中，从背面射中也可以认为是穿模的,bitshop模型腰部位置出现穿模，打印输出发现从面片正面射中的情况没有，但是有从背面射中的情况，需要考虑以前为何会写成要求这种正面撞击的碰撞检测要求
        bool segRes =checkSegmentCollision(seg,intersect_pt,intersect_id,isSomeSegInModel);
        if(segRes)
        {
            return true;
        }
    }
    return false;
}
bool TreeSupportCollisionHelper::checkUplinkMidPartCollisionWithError(Traits::Point errorLineCircleCenter, float errorLineCircle,Traits::Point midPartLineCircleCenter,float midLineCircle,int port)
{
    float disTemp = Math3DHelper::distance(errorLineCircleCenter,midPartLineCircleCenter);
    if(disTemp < 1e-5)
        return true; //这种可以认为输入的两个端点重合，那么直接简单判定为穿模，不允许这种事情发生即可。
    Traits::Point uplinkDir = errorLineCircleCenter - midPartLineCircleCenter;
    uplinkDir.normalize();
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
    Math3DHelper::getRoundAndCrossLine(errorLineCircleCenter,errorLineCircle ,midPartLineCircleCenter,midLineCircle,uplinkDir, port,roundLineVec,crossLineVec);

    QVector3D original;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
    Traits::Point intersect_pt;
    bool isHit = false;
    bool isHitFront = true;
    bool isSomeSegInModel = false;
    for(int lineCnt=0;lineCnt <roundLineVec.size();lineCnt++)
    {
        auto& seg = roundLineVec[lineCnt];

        //bool segRes =checkSegmentCollisionFront(seg,intersect_pt,intersect_id);//穿模判断为何要指定从面片正面射中，从背面射中也可以认为是穿模的
        bool segRes =checkSegmentCollision(seg,intersect_pt,intersect_id,isSomeSegInModel);

        if(segRes)
        {
            return true;
        }
    }
    return false;
}

bool TreeSupportCollisionHelper::checkUplinkMidPartCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,float midPartLen,float antiCollision)
{
    float uplinkLen = Math3DHelper::distance(centerp1,centerp2);
    float widthOnErrorLine = (disIntoModelError/uplinkLen)*(r2-r1)+r1;
    float midPartLineWidth = ((disIntoModelError+midPartLen)/uplinkLen)*(r2-r1)+r1;
    Traits::Point uplinkDir = centerp1 - centerp2;
    uplinkDir.normalize();
    Traits::Point errorLineCircleCenter = centerp1 - uplinkDir*disIntoModelError;
    Traits::Point midPartLineCircleCenter = centerp1 - uplinkDir*(disIntoModelError+midPartLen);

    float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision*0.4);
    //increaseR = antiCollision;
    if(std::isnan(increaseR))
        return false;

    //判断 这条errorline位置是否有穿模现象，没有则说明没有穿模
    //std::vector<OpenMesh::Vec3f> roundPointVec;
    // Math3DHelper::getRoundPointVec(errorLineCircleCenter,uplinkDir,widthOnErrorLine/2,port, roundPointVec);

    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    port = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
    Math3DHelper::getRoundAndCrossLine(errorLineCircleCenter,widthOnErrorLine/2+increaseR,midPartLineCircleCenter,midPartLineWidth/2+increaseR,uplinkDir, port,roundLineVec,crossLineVec);

    QVector3D original;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
    Traits::Point intersect_pt;
    bool isHit = false;
    bool isHitFront = true;

    float coneLength = Math3DHelper::distance(centerp1,centerp2);
    for(int lineCnt=0;lineCnt <roundLineVec.size();lineCnt++)
    {
        auto& seg = roundLineVec[lineCnt];

        bool segRes =checkSegmentCollisionFront(seg,intersect_pt,intersect_id);
        if(segRes)
        {
            return true;
        }
    }
    return false;
}
bool TreeSupportCollisionHelper::checkOneLineSupportCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,float midPartLen,float antiCollision)
{
    float disTemp = Math3DHelper::distance(centerp1,centerp2);
    if(disTemp < 1e-5)
        return true; //这种可以认为输入的两个端点重合，那么直接简单判定为穿模，不允许这种事情发生即可。

    disIntoModelError = 0.2f; //这个值目前采用写死的方法，将来加入到头文件中的固定参数中。
    midPartLen = 0.3f;
    float oneLineSupportLen = Math3DHelper::distance(centerp1,centerp2);
    if(oneLineSupportLen >(2*disIntoModelError+2*midPartLen))
    {
        Traits::Point uplinkDir = centerp1 - centerp2;
        uplinkDir.normalize();
        Traits::Point uplinkDisIntoModelLineCenter = centerp1 - uplinkDir*disIntoModelError;
        Traits::Point downlinkDisIntoModelLineCenter = centerp2 + uplinkDir*disIntoModelError;
        //Traits::Point uplinkMidLineCenter = centerp1 - uplinkDir*disIntoModelError;
        //Traits::Point downlinkDisIntoModelLineCenter = centerp2 + uplinkDir*disIntoModelError;

        float uplinkLen = Math3DHelper::distance(centerp1,centerp2);
        float halfWidthOnErrorLine = (disIntoModelError/uplinkLen)*(r2-r1)+r1;
        float halfMidPartLineWidth = ((disIntoModelError+midPartLen)/uplinkLen)*(r2-r1)+r1;

        Traits::Point uplinkErrorLineCircleCenter = centerp1 - uplinkDir*disIntoModelError;
        Traits::Point uplinkMidPartLineCircleCenter = centerp1 - uplinkDir*(disIntoModelError+midPartLen);
        Traits::Point downlinkErrorLineCircleCenter = centerp2 + uplinkDir*disIntoModelError;
        Traits::Point downlinkMidPartLineCircleCenter = centerp2 + uplinkDir*(disIntoModelError+midPartLen);

        float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision*0.4);
        if(std::isnan(increaseR))
            return false;
        float increaseR2 = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision);
        if(std::isnan(increaseR2))
            return false;

        bool res1 = checkUplinkTopPartCollisionWithError(centerp1, r1,centerp2,r1,port,disIntoModelError); //上接触插入模型的穿模误差检测
        if(!res1)
        {
            bool res2 = checkUplinkTopPartCollisionWithError(centerp2, r2,centerp1,r1,port,disIntoModelError);//下接触插入模型的穿模误差检测
            if(!res2)
            {
                bool res3 = checkUplinkMidPartCollisionWithError(uplinkDisIntoModelLineCenter, r1+increaseR,uplinkMidPartLineCircleCenter,r1+increaseR, port); //上半部分中紧挨着 topPart的下方一点的midPart 的穿模检测，避障距离是 antiCollision*0.4
                if(!res3)
                {
                    bool res4 = checkUplinkMidPartCollisionWithError(downlinkDisIntoModelLineCenter, r1+increaseR,downlinkMidPartLineCircleCenter,r1+increaseR, port);//下半部分中紧挨着 topPart的上方一点的midPart 的穿模检测，避障距离是 antiCollision*0.4
                    if(!res4)
                    {
                        bool res4 = checkUplinkMidPartCollisionWithError(uplinkMidPartLineCircleCenter, r1+increaseR2,downlinkMidPartLineCircleCenter,r1+increaseR2, port); //上下部分中的两个midPart 之间的剩余部分的穿模检测，这个区域的检测按照界面设置的进行
                        if(!res4)
                            return false;
                    }
                }
            }

        }
    }
    else if(oneLineSupportLen >(2*disIntoModelError))
    {
        Traits::Point uplinkDir = centerp1 - centerp2;
        uplinkDir.normalize();
        Traits::Point uplinkDisIntoModelLineCenter = centerp1 - uplinkDir*disIntoModelError;
        Traits::Point downlinkDisIntoModelLineCenter = centerp2 + uplinkDir*disIntoModelError;
        //Traits::Point uplinkMidLineCenter = centerp1 - uplinkDir*disIntoModelError;
        //Traits::Point downlinkDisIntoModelLineCenter = centerp2 + uplinkDir*disIntoModelError;

        float uplinkLen = Math3DHelper::distance(centerp1,centerp2);
        float halfWidthOnErrorLine = (disIntoModelError/uplinkLen)*(r2-r1)+r1;
        float halfMidPartLineWidth = ((disIntoModelError+midPartLen)/uplinkLen)*(r2-r1)+r1;

        Traits::Point errorLineCircleCenter = centerp1 - uplinkDir*disIntoModelError;
        Traits::Point midPartLineCircleCenter = centerp1 - uplinkDir*(disIntoModelError+midPartLen);

        float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision*0.4);
        if(std::isnan(increaseR))
            return false;

        bool res1 = checkUplinkTopPartCollisionWithError(centerp1, r1,centerp2,r1,port,disIntoModelError);
        if(!res1)
        {
            bool res2 = checkUplinkTopPartCollisionWithError(centerp2, r2,centerp1,r1,port,disIntoModelError);
            if(!res2)
            {
                bool res3 = checkUplinkMidPartCollisionWithError(uplinkDisIntoModelLineCenter, r1+increaseR,downlinkDisIntoModelLineCenter,r1+increaseR, port);
                if(!res3)
                    return false;
            }

        }
    }
    else
    {
        Traits::Point midPoint = (centerp1+centerp2)/2;
        float disIntoModelError = Math3DHelper::distance(centerp1,midPoint);
        bool res1 = checkUplinkTopPartCollisionWithError(centerp1, r1,centerp2,r1,port,disIntoModelError);
        if(!res1)
        {
            bool res2 = checkUplinkTopPartCollisionWithError(centerp2, r2,centerp1,r1,port,disIntoModelError);
            if(!res2)
            {
                return false;
            }

        }

    }
    return true;
}

//centerp1 是挨着模型的接触点位置，centerp2是Link从接触点开始的延伸位置，这个函数可以同时校验uplink 和downlink
bool TreeSupportCollisionHelper::checkLinkCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,int port,float disIntoModelError,float midPartLen,float antiCollision,bool isprint)
{
    //disIntoModelError = 0.2f; //这个值目前采用写死的方法，将来加入到头文件中的固定参数中。
   // midPartLen = 0.3f;
    float oneLineSupportLen = Math3DHelper::distance(centerp1,centerp2);
    if(oneLineSupportLen >(disIntoModelError+midPartLen))
    {
        Traits::Point uplinkDir = centerp1 - centerp2;
        uplinkDir.normalize();
        Traits::Point uplinkDisIntoModelLineCenter = centerp1 - uplinkDir*disIntoModelError;
        Traits::Point downlinkDisIntoModelLineCenter = centerp2 + uplinkDir*disIntoModelError;
        //Traits::Point uplinkMidLineCenter = centerp1 - uplinkDir*disIntoModelError;
        //Traits::Point downlinkDisIntoModelLineCenter = centerp2 + uplinkDir*disIntoModelError;

        float uplinkLen = Math3DHelper::distance(centerp1,centerp2);
        float halfWidthOnErrorLine = (disIntoModelError/uplinkLen)*(r2-r1)+r1;
        float halfMidPartLineWidth = ((disIntoModelError+midPartLen)/uplinkLen)*(r2-r1)+r1; //halfMidPartLine 从uplink顶端到(disIntoModelError+midPartLen) 长度位置处的横截面的宽度

        Traits::Point uplinkErrorLineCircleCenter = centerp1 - uplinkDir*disIntoModelError;
        Traits::Point uplinkMidPartLineCircleCenter = centerp1 - uplinkDir*(disIntoModelError+midPartLen);

        float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision*0.4);
        if(std::isnan(increaseR))
            return false;
        float increaseR2 = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision);
        if(std::isnan(increaseR2))
            return false;

        bool res1 = checkUplinkTopPartCollisionWithError(centerp1, r1,centerp2,r1,port,disIntoModelError, isprint); //上接触插入模型的穿模误差检测
        if(!res1)
        {
            {
                bool res3 = checkUplinkMidPartCollisionWithError(uplinkDisIntoModelLineCenter, r1+increaseR,uplinkMidPartLineCircleCenter,r1+increaseR, port);//上接触插入模型的误差位置uplinkDisIntoModelLineCenter 到 uplinkMidPartLineCircleCenter 位置的穿模检测
                if(!res3)
                {
                    {
                        bool res4 = checkUplinkMidPartCollisionWithError(uplinkMidPartLineCircleCenter, r1+increaseR2,centerp2,r2+increaseR2, port);//uplinkMidPartLineCircleCenter 到 uplink 底部的误差检测
                        if(!res4)
                            return false;
                    }
                }
            }

        }
    }
    else if(oneLineSupportLen >(disIntoModelError))
    {
        Traits::Point uplinkDir = centerp1 - centerp2;
        uplinkDir.normalize();
        Traits::Point uplinkDisIntoModelLineCenter = centerp1 - uplinkDir*disIntoModelError;
        float uplinkLen = Math3DHelper::distance(centerp1,centerp2);
        Traits::Point errorLineCircleCenter = centerp1 - uplinkDir*disIntoModelError;
        Traits::Point midPartLineCircleCenter = centerp1 - uplinkDir*(disIntoModelError+midPartLen);

        float increaseR = getAntiCollisionR(centerp1, r1, centerp2, r2, antiCollision*0.4);
        if(std::isnan(increaseR))
            return false;
        bool res1 = checkUplinkTopPartCollisionWithError(centerp1, r1,centerp2,r1,port,disIntoModelError);
        if(!res1)
        {
            {
                bool res3 = checkUplinkMidPartCollisionWithError(uplinkDisIntoModelLineCenter, r1+increaseR,centerp2,r2+increaseR, port);
                if(!res3)
                    return false;
            }

        }
    }
    else
    {
        return false;

    }
    return true;
}

bool TreeSupportCollisionHelper::checkUplinkCollisionWithError(Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,float heightError,float coneCollErrorScal)
{
    float uplinkLen = Math3DHelper::distance(centerp1,centerp2);
    Traits::Point uplinkDir = centerp2 - centerp1;
    float connectLen = 2.f;
    uplinkDir.normalize();
    if(uplinkLen < connectLen)
    {
        float antiCollisionConnect = std::min(0.5f,antiCollision); //如果设置的避障距离比 0.5还小，那么就用设置的距离
        bool res = checkConeDoubleCollisionWithError(true,centerp1,  r1, centerp2, r2, isUplink,connectType, antiCollisionConnect, port, heightError,coneCollErrorScal);
        return res;
    }
    else
    {
        Traits::Point centerMiddle = centerp1 + connectLen*uplinkDir;
        float rMiddle = (connectLen/uplinkLen)*r2 + ((uplinkLen-connectLen)/uplinkLen)*r1;
        float antiCollisionConnect = std::min(0.5f,antiCollision);
        bool res1 = checkConeDoubleCollisionWithError(true,centerp1,  r1, centerMiddle, rMiddle, isUplink,connectType, antiCollisionConnect, port, heightError,coneCollErrorScal);
        bool res2 = checkConeDoubleCollisionWithError(false,centerMiddle,  rMiddle, centerp2, r2, isUplink,connectType, antiCollision, port, heightError,coneCollErrorScal);
        if(res1 || res2)
            return true;
        else
            return false;

    }
    return false;
}
//自由女神这个模型中存在边缘上下两层很薄的缝隙中躲藏者支撑点，生成支撑判断link碰撞检测时会出问题，需要同时满足去除防碰撞距离的检测。
//这种情况需要优化更好的方案。
// heightError 是cone的下方点在cone 的延长方向上的误差，cone的底部误差，
// antiCollision 是膨胀避障误差
//firstInsectError  是顶部误差
bool TreeSupportCollisionHelper::checkConeDoubleCollisionWithError(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float antiCollision,int port,float heightError,float coneCollErrorScal)
{
    bool isSomeSegInModel;
    bool isColl1 = checkConeCollisionWithError(isSerachUpLinkTopPart,centerp1,  r1,centerp2, r2, isUplink,connectType,0, port, isSomeSegInModel,heightError,coneCollErrorScal);
    if(isColl1)
        return true;
    else
    {
        bool isColl2 = checkConeCollisionWithError(isSerachUpLinkTopPart,centerp1,  r1,centerp2, r2, isUplink,connectType,antiCollision, port, isSomeSegInModel,heightError,coneCollErrorScal);
        if(isColl2)
            return true;

    }
    return false ;

}
bool TreeSupportCollisionHelper::checkSegmentCollision(std::pair<Traits::Point,Traits::Point> seg,Traits::Point& intersect_pt, bool& isSomeSegInModel)
{
    size_t intersect_id;
    return checkSegmentCollision(seg,intersect_pt,intersect_id,  isSomeSegInModel);

}

bool TreeSupportCollisionHelper::checkSegmentCollisionWithError(std::pair<Traits::Point,Traits::Point> seg,float error,Traits::Point& intersect_pt, bool& isSomeSegInModel)
{
    size_t intersect_id;
    return checkSegmentCollisionWithError(seg,error,intersect_pt,intersect_id,  isSomeSegInModel);

}
bool TreeSupportCollisionHelper::checkSegmentCollisionWithError(std::pair<Traits::Point,Traits::Point> seg,float error,Traits::Point& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel)
{
    QVector3D original;
    QVector3D target;
    QVector3D dir;
    //size_t intersect_id;
    QVector3D intersect_ptQ;
    bool isHit = false;
    bool isHitFront = true;

    original[0] = seg.first[0];
    original[1] = seg.first[1];
    original[2] = seg.first[2];
    target[0] = seg.second[0];
    target[1] = seg.second[1];
    target[2] = seg.second[2];
    dir = target - original;
    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_ptQ,isHitFront);
    intersect_pt = {intersect_ptQ[0],intersect_ptQ[1],intersect_ptQ[2]};

    size_t intersect_id2;
    QVector3D intersect_ptQ2;
    bool isHitFront2 = true;
    bool isHit2 = m_meshBvh.intersect(target, -dir, intersect_id2, intersect_ptQ2,isHitFront2);

    intersect_pt = {intersect_ptQ[0],intersect_ptQ[1],intersect_ptQ[2]};

    isSomeSegInModel = false;

    float l1 = Math3DHelper::distance(original,intersect_ptQ);
    float l2 = Math3DHelper::distance(target,intersect_ptQ2);
    float l = Math3DHelper::distance(original,target);
    if(isHit&&isHit2&&!isHitFront&&!isHitFront2) //seg两端相向做射线
    {
        if(l1 > l && l2 > l)
        {
            isSomeSegInModel = true; //判断嵌入到模型的方法 ，这种判断同时可以适应 海贼王螺旋缝隙中丢失支撑的bug
            return true;
        }
    }

    if(isHit)
    {
        if(!isHitFront)
        {
            isSomeSegInModel = true;  //此处代码可以考虑删除？？？？
            //return true;
        }
        if( l1 < l ) //发生了碰撞
        {
            //海贼王模型螺旋部分添加支撑，非局部最低点的情况下，trunck 与模型的交点，交点到 trunckDown 位置的距离会下于 error，所以会保留这类支撑，螺旋位置也就能打印成功
            if(std::abs(intersect_ptQ[2]-target[2]) > error) //因为这个功能用于二次碰撞检测中的 trunck竖直部位的检测，所以只考虑垂直上的误差，针对模型 海贼王螺旋位置处的bug 修复
            {
                return true;
            }
        }

    }
    return false;
}
//这个函数因为缺乏误差控制，导致可能实际上在误差范围内实际没有射中正面，
bool TreeSupportCollisionHelper::checkSegmentCollisionFront(std::pair<Traits::Point,Traits::Point> seg,Traits::Point& intersect_pt,size_t& intersect_id)
{
    QVector3D original;
    QVector3D target;
    QVector3D dir;
    //size_t intersect_id;
    QVector3D intersect_ptQ;
    bool isHit = false;
    bool isHitFront = true;

    original[0] = seg.first[0];
    original[1] = seg.first[1];
    original[2] = seg.first[2];
    target[0] = seg.second[0];
    target[1] = seg.second[1];
    target[2] = seg.second[2];
    dir = target - original;
    isHit = m_meshBvh.intersectFront(original, dir, intersect_id, intersect_ptQ); //这个函数因为缺乏误差控制，导致可能实际上在误差范围内实际没有射中正面，
    intersect_pt = {intersect_ptQ[0],intersect_ptQ[1],intersect_ptQ[2]};

    if(isHit)
    {
        //return true;
        if( Math3DHelper::distance(original,intersect_ptQ) < Math3DHelper::distance(original,target) ) //发生了与模型正面的碰撞
            return true;
    }
    return false;
}
bool TreeSupportCollisionHelper::checkSegmentCollision(std::pair<Traits::Point,Traits::Point> seg,Traits::Point& intersect_pt,size_t& intersect_id, bool& isSomeSegInModel)
{
    QVector3D original;
    QVector3D target;
    QVector3D dir;
    //size_t intersect_id;
    QVector3D intersect_ptQ;
    bool isHit = false;
    bool isHitFront = true;

    original[0] = seg.first[0];
    original[1] = seg.first[1];
    original[2] = seg.first[2];
    target[0] = seg.second[0];
    target[1] = seg.second[1];
    target[2] = seg.second[2];
    dir = target - original;
    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_ptQ,isHitFront);
    intersect_pt = {intersect_ptQ[0],intersect_ptQ[1],intersect_ptQ[2]};
    isSomeSegInModel = false;

    if(isHit)
    {
        if(!isHitFront)
        {
            isSomeSegInModel = true;
            //return true;
        }
        if( Math3DHelper::distance(original,intersect_ptQ) < Math3DHelper::distance(original,target) ) //发生了碰撞
            return true;

    }
    return false;
}

bool TreeSupportCollisionHelper::checkSegmentCollision(std::pair<Traits::Point,Traits::Point> seg,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r, bool& isSomeSegInModel)
{

    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float criticalAngle = curConfig.configOld.supportParaBar.criticalAngle;
    float linkSearchAngle = TreeSupportConfigHelper::treeSupportConfig._linkSearchAngle;
    float coneCollErrorScal = TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal;
    float firstInsectError  = 1.f*coneCollErrorScal;
    if(isUplink )
    {
        if(connectType==TreeSupportConfigMy::VERTICAL)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(criticalAngle))*(r) *2*coneCollErrorScal;
        }
        else if(connectType==TreeSupportConfigMy::ROLATION_PERPENDICULAR_45)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(linkSearchAngle))*(r) *2*coneCollErrorScal;
        }
    }

    QVector3D original;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
    QVector3D intersect_pt;
    bool isHit = false;
    bool isHitFront = true;
    isSomeSegInModel = false;


    original[0] = seg.first[0];
    original[1] = seg.first[1];
    original[2] = seg.first[2];
    target[0] = seg.second[0];
    target[1] = seg.second[1];
    target[2] = seg.second[2];
    dir = target - original;
    dir = dir.normalized();
    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
    if(isHit)
    {
        if(!isHitFront) //面片背面相交
        {
            if(Math3DHelper::distance(original,intersect_pt) < firstInsectError) //此处的阈值有待研究，如何解决支撑点出的柱子发生偏转后，做线段碰撞检测的问题???
            {
                original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
                if(isHit)
                {
                    if(!isHitFront) //这种情况基本不会发生，连续穿透两个面片的反面情况
                    {
                        isSomeSegInModel = true;
                        return true;
                    }
                    else if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞
                        return true;
                }

            }
            else
            {
                isSomeSegInModel = true;
                return true; //从模型里面发出的射线，相交到比较远的面片反面，也认为是线段与模型相交，因为整个线段有部分落在模型里面
            }
        }
        else
        {
            if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞
                return true;
        }

    }
    return false;
}

//线段碰撞的检测
//线段的求交有方向性，std::pair<Traits::Point,Traits::Point>，第一个点作为射线起始方向。
// firstInsectError 是cone 的顶部误差，heightError 是底部误差
//cone 的上顶点
bool TreeSupportCollisionHelper::checkSegmentGroupCollisionMerge(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,Traits::Point coneDir,int port,std::vector<std::pair<Traits::Point,Traits::Point>>& segmentVec,float firstInsectError, bool& isSomeSegInModel,float heightError)
{
    static int cnt = 0;
    cnt++;
    if(cnt==11250)
    {
        cnt==cnt;
        int jj=0;
        jj++;
    }
    std::vector<std::pair<Traits::Point,Traits::Point>> segmentVecCopy;
    if(isSerachUpLinkTopPart)
    {
        //使用同心收缩圆去探测
        //std::vector<std::pair<Traits::Point,Traits::Point>> concentricRoundLineVec;
        for(int i=0;i<10;i++)
        {
            float scaleTemp = 0.1*(i+1);
            Math3DHelper::getRoundLine(centerp1,r1*scaleTemp,centerp2,r2*scaleTemp,coneDir, port,segmentVecCopy);
        }

    }
    int concentricCircleLineNum = segmentVecCopy.size();
    std::copy(segmentVec.begin(),segmentVec.end(),std::back_inserter(segmentVecCopy));
    QVector3D original;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
    QVector3D intersect_pt;
    bool isHit = false;
    bool isHitFront = true;
    isSomeSegInModel = false;
    float coneLength = Math3DHelper::distance(centerp1,centerp2);
    for(int lineCnt=0;lineCnt <segmentVecCopy.size();lineCnt++)
    {
        auto& seg = segmentVecCopy[lineCnt];
        original[0] = seg.first[0];
        original[1] = seg.first[1];
        original[2] = seg.first[2];
        target[0] = seg.second[0];
        target[1] = seg.second[1];
        target[2] = seg.second[2];
        dir = target - original;
        float length = Math3DHelper::distance(original,target);
        Traits::Point dirVec3d = {dir[0],dir[1],dir[2]};
        float dis0 = std::abs(Math3DHelper::dotProduct(dirVec3d,coneDir) ); //target 到上圆的距离
        isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
        if(isHit)
        {
            if(!isHitFront) //面片背面相交
            {
                if(isSerachUpLinkTopPart && lineCnt < concentricCircleLineNum) //同心圆线段这种情况不用考虑，lineCnt 》= concentricCircleLineNum 的线段处理这种情况就够了
                    continue;
                float dis1_1 = Math3DHelper::distance(original,intersect_pt);
                float h_1 = dis1_1/length *dis0; // intersect_pt到上圆的距离
                if(h_1 < firstInsectError) //此处的阈值有待研究，如何解决支撑点处的cone发生偏转后，做线段碰撞检测的问题???此处代码是一种解决方案
                {
                    original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
                    if(isHit)
                    {
                        if(!isHitFront) //这种情况基本不会发生，连续穿透两个面片的反面情况
                        {
                            isSomeSegInModel = true;
                            return true;
                        }
                        if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞, 上述先交背面，再射出交正面，
                            return true;
                    }

                }
                else
                {
                    isSomeSegInModel = true;
                    return true; //从模型里面发出的射线，相交到比较远的面片反面，也认为是线段与模型相交，因为整个线段有部分落在模型里面
                }
            }
            else
            {
                //薄片情况的处理  zyl薄片.stl 中存在 uplink顶端的周边圆区域起点，起点向下射中面片正面，再穿出这个薄片位置，再向下射中其他区域，穿过薄片需要给定误差，但这种做法有个风险： 可能一个与upink顶端不连通的薄片恰好
                //在uplink顶端下方，确实是出现穿模，结果因为误差允许误判为正常没穿模。
                float dis1_2 = Math3DHelper::distance(original,intersect_pt);
                float h_2 = dis1_2/length *dis0;
                if( dis1_2 > (Math3DHelper::distance(original,target)) )//线段范围内没有穿模
                {
                    continue; //当前这条线段没有穿模
                }
                if( h_2 < firstInsectError)
                {
                    original = intersect_pt + 0.01*dir;
                    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront); //这次应该射中模型面片的反面
                    if(isHit)
                    {
                        if(!isHitFront)
                        {
                            float dis1_3 = Math3DHelper::distance(original,intersect_pt);
                            float h_3 = dis1_3/length *dis0;
                            if(h_3 < firstInsectError)
                            {
                                //此处判断与模型的相交是薄片类型，还是非薄片类型，薄片类型则纳入误差考虑，非薄片则视为穿模
                                //薄片位置以下方法肯定能判断准确，非薄片位置假定下述方法存在一定可能性判断为薄片则会出现轻微穿模的支撑，不至于支撑丢失。非薄片形态误判为薄片的情形很难出现，这类地形逻辑上很奇怪。
                                bool isThickArea = false;
                               // if(isSerachUpLinkTopPart&& coneLength>1.f)
                                if(isSerachUpLinkTopPart&& lineCnt<concentricCircleLineNum) //同心圆线段
                                {
                                    //判断方法：
                                    float hitFrontHeighest = std::numeric_limits<float>::min();
                                    float hitBehindLowest = std::numeric_limits<float>::max();
                                    QVector3D hitFrontHeighestP;
                                    QVector3D originalHeighestP;
                                    QVector3D hitBehindLowestP;
                                    size_t intersect_idTemp;
                                    QVector3D intersect_ptTemp;
                                    bool isHitTemp = false;
                                    bool isHitFrontTemp = true;
                                    std::vector<QVector3D> linePointVecTemp;
                                    QVector3D endQp = {(float)seg.first[0],(float)seg.first[1],(float)seg.first[2]};
                                    QVector3D startQp =  {(float)centerp1[0],(float)centerp1[1],(float)centerp1[2]};
                                    Math3DHelper::getLinePoint(startQp, endQp,linePointVecTemp);
                                    for(auto& originalTemp:linePointVecTemp)
                                    {
                                        isHitTemp = m_meshBvh.intersect(originalTemp, dir, intersect_idTemp, intersect_ptTemp,isHitFrontTemp);
                                        if(isHitTemp)
                                        {
                                            if(isHitFrontTemp)
                                            {
                                                if(intersect_ptTemp[2]>hitFrontHeighest)
                                                {
                                                    hitFrontHeighest = intersect_ptTemp[2];
                                                    hitFrontHeighestP = intersect_ptTemp;
                                                    originalHeighestP = originalTemp;
                                                }
                                            }
                                            else
                                            {
                                                if(intersect_ptTemp[2]<hitBehindLowest)
                                                {
                                                    hitBehindLowest = intersect_ptTemp[2];
                                                    hitBehindLowestP = intersect_ptTemp;
                                                }
                                            }
                                        }
                                    }
                                    /*
                                    QVector3D dir1Temp = endQp - hitFrontHeighestP;
                                    QVector3D dir2Temp = startQp - hitFrontHeighestP;
                                    dir1Temp.normalized();
                                    dir2Temp.normalized();
                                    float dotValueTemp = Math3DHelper::dotProduct(dir1Temp,dir2Temp); //hitFrontHeighestP 接近落在 （startQp,endQp）线段上，这是薄片位置会出现的特征，加上这个特征可以减少误判
                                    */
                                    float disTemp = Math3DHelper::distance(originalHeighestP,hitFrontHeighestP); //对非薄片没有影响
                                    if(hitFrontHeighest >= hitBehindLowest && disTemp < 0.2f)
                                    {
                                        isThickArea = true;
                                    }
                                    else // [hitFrontHeighest,hitBehindLowest] 之间属于空隙位置，这个空隙区域没有模型面片与其相交，所以视为 非薄片
                                    {

                                    }


                                }
                                //isThickArea = true; //关闭这段新增的约束，自测还未通过
                                //if(isSerachUpLinkTopPart && !isThickArea && coneLength>1.f)//不是薄片则这种射线探测的地形结果认为是穿模，否则如果是薄片则按照老的逻辑继续向下执行
                                if(isSerachUpLinkTopPart && !isThickArea && lineCnt<concentricCircleLineNum)
                                {
                                    if(cnt==11250)
                                    {
                                        int jj=0;
                                        jj++;
                                    }
                                    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\uplinkSearchSegment_"+QString::number(cnt)+".obj";
                                    MeshCommonArg::writeSegmentPoints(segmentVec,path.toStdString());
                                    Traits::Point pFrom = seg.first;
                                    Traits::Point pTo = seg.second;
                                    std::vector<QVector3D> linePointVec;
                                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                    QString path2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\uplinkSearchSegment_"+QString::number(cnt)+"_JudgeLine"+".obj";

                                    MeshCommonArg::writePoints(linePointVec,path2.toStdString());
                                    //打印 segment
                                    /*
                                    bool resTemp = false;
                                    original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                                    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);//从反面穿出后，继续相交模型表面的正面
                                    if(isHit)
                                    {
                                        if(isHitFront)
                                        {
                                            float dis1_4 = Math3DHelper::distance(original,intersect_pt);
                                            float h_4 = dis1_4/length *dis0;
                                            if(h_4 < firstInsectError) //仍然属于误差范围
                                            {

                                            }
                                            else
                                            {
                                                if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)+heightError) )
                                                    resTemp = true;
                                            }

                                        }
                                    }
                                    if(resTemp)//上述逻辑没有产生实质影响
                                    {
                                        resTemp = resTemp;
                                    }
                                    else
                                    {
                                        resTemp = resTemp;
                                    }
                                    */
                                    return true;
                                }

                                original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                                isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);//从反面穿出后，继续相交模型表面的正面
                                if(isHit)
                                {
                                    if(isHitFront)
                                    {
                                        float dis1_4 = Math3DHelper::distance(original,intersect_pt);
                                        float h_4 = dis1_4/length *dis0;
                                        if(h_4 < firstInsectError) //仍然属于误差范围
                                        {

                                        }
                                        else
                                        {
                                            if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)+heightError) )
                                                return true;
                                        }

                                    }
                                }
                            }
                            else //射中模型反面，但交点超出允许的误差范围
                            {
                                isSomeSegInModel = true;
                                return true;
                            }
                        }
                    }
                } //  heightError即   float searchLinkVerticalError = 0.5f; //探测uplink 时，link的linkDown位置可能距离下方的模型表面太近，导致后期生成主干trunck时会太短，甚至linkdown 位置刚好就落在下方的模型表面上，所以需要给出linkdown位置距离下方模型表面距离的误差，误差范围内则也认为触碰到模型
                else if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)+heightError) ) //发生了碰撞  这个误差约束的想法没有问题，问题是uplink 探测失败后，后续的补救措施需要保证支撑能找回。
                //else if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)) ) //发生了碰撞 , 取消这个误差，韶钢扶手位置丢失了支撑，但取消这个误差对 海贼王模型螺旋位置的影响需要探讨？？？
                    return true;
            }

        }

    }
    return false;

}

bool TreeSupportCollisionHelper::checkSegmentGroupCollision(bool isSerachUpLinkTopPart,Traits::Point centerp1, float r1,Traits::Point centerp2,float r2,Traits::Point coneDir,int port,std::vector<std::pair<Traits::Point,Traits::Point>>& segmentVec,float firstInsectError, bool& isSomeSegInModel,float heightError,QVector3D& intersect_ptOut)
{
    static int cnt = 0;
    cnt++;
    if(cnt==11250)
    {
        cnt==cnt;
        int jj=0;
        jj++;
    }
    std::vector<std::pair<Traits::Point,Traits::Point>> concentricRoundLineVec;
    isSerachUpLinkTopPart = false;
    if(isSerachUpLinkTopPart)
    {
        //使用同心收缩圆去探测
        //std::vector<std::pair<Traits::Point,Traits::Point>> concentricRoundLineVec;
        for(int i=0;i<10;i++)
        {
            float scaleTemp = 0.1*(i+1);
            Math3DHelper::getRoundLine(centerp1,r1*scaleTemp,centerp2,r2*scaleTemp,coneDir, port,concentricRoundLineVec);
        }
        QVector3D original;
        QVector3D target;
        QVector3D dir;
        size_t intersect_id;
        QVector3D intersect_pt;
        bool isHit = false;
        bool isHitFront = true;
        isSomeSegInModel = false;
        float coneLength = Math3DHelper::distance(centerp1,centerp2);
        for(int lineCnt=0;lineCnt <concentricRoundLineVec.size();lineCnt++)
        {
            auto& seg = concentricRoundLineVec[lineCnt];
            original[0] = seg.first[0];
            original[1] = seg.first[1];
            original[2] = seg.first[2];
            target[0] = seg.second[0];
            target[1] = seg.second[1];
            target[2] = seg.second[2];
            dir = target - original;
            float length = Math3DHelper::distance(original,target);
            Traits::Point dirVec3d = {dir[0],dir[1],dir[2]};
            float dis0 = std::abs(Math3DHelper::dotProduct(dirVec3d,coneDir) ); //target 到上圆的距离
            isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
            if(isHit)
            {
                if(!isHitFront) //面片背面相交
                {

                }
                else
                {
                    //薄片情况的处理  zyl薄片.stl 中存在 uplink顶端的周边圆区域起点，起点向下射中面片正面，再穿出这个薄片位置，再向下射中其他区域，穿过薄片需要给定误差，但这种做法有个风险： 可能一个与upink顶端不连通的薄片恰好
                    //在uplink顶端下方，确实是出现穿模，结果因为误差允许误判为正常没穿模。
                    float dis1_2 = Math3DHelper::distance(original,intersect_pt);
                    float h_2 = dis1_2/length *dis0;
                    if( dis1_2 > (Math3DHelper::distance(original,target)) )//线段范围内没有穿模
                    {
                        continue; //当前这条线段没有穿模
                    }
                    if( h_2 < firstInsectError)
                    {
                        original = intersect_pt + 0.01*dir;
                        isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront); //这次应该射中模型面片的反面
                        if(isHit)
                        {
                            if(!isHitFront)
                            {
                                float dis1_3 = Math3DHelper::distance(original,intersect_pt);
                                float h_3 = dis1_3/length *dis0;
                                if(h_3 < firstInsectError)
                                {
                                    //此处判断与模型的相交是薄片类型，还是非薄片类型，薄片类型则纳入误差考虑，非薄片则视为穿模
                                    //薄片位置以下方法肯定能判断准确，非薄片位置假定下述方法存在一定可能性判断为薄片则会出现轻微穿模的支撑，不至于支撑丢失。非薄片形态误判为薄片的情形很难出现，这类地形逻辑上很奇怪。
                                    bool isThickArea = false;
                                    // if(isSerachUpLinkTopPart&& coneLength>1.f)
                                    if(isSerachUpLinkTopPart) //同心圆线段
                                    {
                                        //判断方法：
                                        float hitFrontHeighest = std::numeric_limits<float>::min();
                                        float hitBehindLowest = std::numeric_limits<float>::max();
                                        QVector3D hitFrontHeighestP;
                                        QVector3D originalHeighestP;
                                        QVector3D hitBehindLowestP;
                                        size_t intersect_idTemp;
                                        QVector3D intersect_ptTemp;
                                        bool isHitTemp = false;
                                        bool isHitFrontTemp = true;
                                        std::vector<QVector3D> linePointVecTemp;
                                        QVector3D endQp = {(float)seg.first[0],(float)seg.first[1],(float)seg.first[2]};
                                        QVector3D startQp =  {(float)centerp1[0],(float)centerp1[1],(float)centerp1[2]};
                                        Math3DHelper::getLinePoint(startQp, endQp,linePointVecTemp);
                                        for(auto& originalTemp:linePointVecTemp)
                                        {
                                            isHitTemp = m_meshBvh.intersect(originalTemp, dir, intersect_idTemp, intersect_ptTemp,isHitFrontTemp);
                                            if(isHitTemp)
                                            {
                                                if(isHitFrontTemp)
                                                {
                                                    if(intersect_ptTemp[2]>hitFrontHeighest)
                                                    {
                                                        hitFrontHeighest = intersect_ptTemp[2];
                                                        hitFrontHeighestP = intersect_ptTemp;
                                                        originalHeighestP = originalTemp;
                                                    }
                                                }
                                                else
                                                {
                                                    if(intersect_ptTemp[2]<hitBehindLowest)
                                                    {
                                                        hitBehindLowest = intersect_ptTemp[2];
                                                        hitBehindLowestP = intersect_ptTemp;
                                                    }
                                                }
                                            }
                                        }
                                        /*
                                    QVector3D dir1Temp = endQp - hitFrontHeighestP;
                                    QVector3D dir2Temp = startQp - hitFrontHeighestP;
                                    dir1Temp.normalized();
                                    dir2Temp.normalized();
                                    float dotValueTemp = Math3DHelper::dotProduct(dir1Temp,dir2Temp); //hitFrontHeighestP 接近落在 （startQp,endQp）线段上，这是薄片位置会出现的特征，加上这个特征可以减少误判
                                    */
                                        float disTemp = Math3DHelper::distance(originalHeighestP,hitFrontHeighestP); //对非薄片没有影响
                                        if(hitFrontHeighest >= hitBehindLowest && disTemp < 0.2f)
                                        {
                                            isThickArea = true;
                                        }
                                        else // [hitFrontHeighest,hitBehindLowest] 之间属于空隙位置，这个空隙区域没有模型面片与其相交，所以视为 非薄片
                                        {

                                        }


                                    }
                                    //isThickArea = true; //关闭这段新增的约束，自测还未通过
                                    //if(isSerachUpLinkTopPart && !isThickArea && coneLength>1.f)//不是薄片则这种射线探测的地形结果认为是穿模，否则如果是薄片则按照老的逻辑继续向下执行
                                    if(isSerachUpLinkTopPart && !isThickArea)
                                    {
                                        if(cnt==11250)
                                        {
                                            int jj=0;
                                            jj++;
                                        }
                                        /*
                                        QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\uplinkSearchSegment_"+QString::number(cnt)+".obj";
                                        MeshCommonArg::writeSegmentPoints(segmentVec,path.toStdString());
                                        Traits::Point pFrom = seg.first;
                                        Traits::Point pTo = seg.second;
                                        std::vector<QVector3D> linePointVec;
                                        Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                        QString path2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\uplinkSearchSegment_"+QString::number(cnt)+"_JudgeLine"+".obj";
                                        MeshCommonArg::writePoints(linePointVec,path2.toStdString());
                                        */
                                        //打印 segment
                                        /*
                                    bool resTemp = false;
                                    original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                                    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);//从反面穿出后，继续相交模型表面的正面
                                    if(isHit)
                                    {
                                        if(isHitFront)
                                        {
                                            float dis1_4 = Math3DHelper::distance(original,intersect_pt);
                                            float h_4 = dis1_4/length *dis0;
                                            if(h_4 < firstInsectError) //仍然属于误差范围
                                            {

                                            }
                                            else
                                            {
                                                if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)+heightError) )
                                                    resTemp = true;
                                            }

                                        }
                                    }
                                    if(resTemp)//上述逻辑没有产生实质影响
                                    {
                                        resTemp = resTemp;
                                    }
                                    else
                                    {
                                        resTemp = resTemp;
                                    }
                                    */
                                        return true;
                                    }


                                }
                                else //射中模型反面，但交点超出允许的误差范围
                                {

                                }
                            }
                        }
                    } //  heightError即   float searchLinkVerticalError = 0.5f; //探测uplink 时，link的linkDown位置可能距离下方的模型表面太近，导致后期生成主干trunck时会太短，甚至linkdown 位置刚好就落在下方的模型表面上，所以需要给出linkdown位置距离下方模型表面距离的误差，误差范围内则也认为触碰到模型
                    else if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)+heightError) ) //发生了碰撞  这个误差约束的想法没有问题，问题是uplink 探测失败后，后续的补救措施需要保证支撑能找回。
                    {

                    }
                }

            }

        }


    }
    int concentricCircleLineNum = concentricRoundLineVec.size();
    QVector3D original;
    QVector3D priOriginal;
    QVector3D target;
    QVector3D dir;
    size_t intersect_id;
    QVector3D intersect_pt;
    bool isHit = false;
    bool isHitFront = true;
    isSomeSegInModel = false;
    float coneLength = Math3DHelper::distance(centerp1,centerp2);
    for(int lineCnt=0;lineCnt <segmentVec.size();lineCnt++)
    {
        auto& seg = segmentVec[lineCnt];
        original[0] = seg.first[0];
        original[1] = seg.first[1];
        original[2] = seg.first[2];
        priOriginal = original;
        target[0] = seg.second[0];
        target[1] = seg.second[1];
        target[2] = seg.second[2];
        dir = target - original;
        float length = Math3DHelper::distance(original,target);
        Traits::Point dirVec3d = {dir[0],dir[1],dir[2]};
        float dis0 = std::abs(Math3DHelper::dotProduct(dirVec3d,coneDir) ); //target 到上圆的距离
        isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
        if(isHit)
        {
            if(!isHitFront) //面片背面相交
            {

                float dis1_1 = Math3DHelper::distance(priOriginal,intersect_pt);
                float h_1 = dis1_1/length *dis0; // intersect_pt到上圆的距离
                if(h_1 < firstInsectError) //此处的阈值有待研究，如何解决支撑点处的cone发生偏转后，做线段碰撞检测的问题???此处代码是一种解决方案
                {
                    original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);
                    if(isHit)
                    {
                        if(!isHitFront) //这种情况基本不会发生，连续穿透两个面片的反面情况
                        {
                            isSomeSegInModel = true;
                            intersect_ptOut = intersect_pt;
                            return true;
                        }
                        if( Math3DHelper::distance(original,intersect_pt) < Math3DHelper::distance(original,target) ) //发生了碰撞, 上述先交背面，再射出交正面，
                        {
                            intersect_ptOut = intersect_pt;
                            return true;
                        }
                    }

                }
                else
                {
                    isSomeSegInModel = true;
                    intersect_ptOut = intersect_pt;
                    return true; //从模型里面发出的射线，相交到比较远的面片反面，也认为是线段与模型相交，因为整个线段有部分落在模型里面
                }
            }
            else
            {
                //薄片情况的处理  zyl薄片.stl 中存在 uplink顶端的周边圆区域起点，起点向下射中面片正面，再穿出这个薄片位置，再向下射中其他区域，穿过薄片需要给定误差，但这种做法有个风险： 可能一个与upink顶端不连通的薄片恰好
                //在uplink顶端下方，确实是出现穿模，结果因为误差允许误判为正常没穿模。
                float dis1_2 = Math3DHelper::distance(original,intersect_pt);
                float h_2 = dis1_2/length *dis0;
                if( dis1_2 > (Math3DHelper::distance(original,target)) )//线段范围内没有穿模
                {
                    continue; //当前这条线段没有穿模
                }
                if( h_2 < firstInsectError)
                {
                    original = intersect_pt + 0.01*dir;
                    QVector3D intersect_pt2;

                    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt2,isHitFront); //这次应该射中模型面片的反面
                    if(isHit)
                    {
                        if(!isHitFront)
                        {
                            // //优化为 priOriginal 后，haizeiwang模型螺旋位置确实因为穿模更严格的判断导致丢失了些几乎或者已经穿模的支撑，这种支撑丢失是合理的，但如果这类支撑又重要不可丢失那怎么办？大量自测下来发现只是改变了支撑的形态，支撑点正常生成了支撑，极端情况穿模或者几乎要传媒 的支撑会被过滤。
                            // 不能用(intersect_pt,intersect_pt3)，调试发现sangonomiya-kokomi-genshin-impact 手指位置刚好这段距离是被穿模区域
                            float dis1_3 = Math3DHelper::distance(priOriginal,intersect_pt2); //优化为 priOriginal 后，haizeiwang模型螺旋位置确实因为穿模更严格的判断导致丢失了些几乎或者已经穿模的支撑，这种支撑丢失是合理的，但如果这类支撑又重要不可丢失那怎么办？
                            float h_3 = dis1_3/length *dis0;
                            if(h_3 < firstInsectError)
                            {
                                //此处判断与模型的相交是薄片类型，还是非薄片类型，薄片类型则纳入误差考虑，非薄片则视为穿模
                                //薄片位置以下方法肯定能判断准确，非薄片位置假定下述方法存在一定可能性判断为薄片则会出现轻微穿模的支撑，不至于支撑丢失。非薄片形态误判为薄片的情形很难出现，这类地形逻辑上很奇怪。
                                bool isThickArea = false;
                                // if(isSerachUpLinkTopPart&& coneLength>1.f)
                                if(isSerachUpLinkTopPart&& lineCnt<concentricCircleLineNum &&false) //同心圆线段
                                {
                                    //判断方法：
                                    float hitFrontHeighest = std::numeric_limits<float>::min();
                                    float hitBehindLowest = std::numeric_limits<float>::max();
                                    QVector3D hitFrontHeighestP;
                                    QVector3D originalHeighestP;
                                    QVector3D hitBehindLowestP;
                                    size_t intersect_idTemp;
                                    QVector3D intersect_ptTemp;
                                    bool isHitTemp = false;
                                    bool isHitFrontTemp = true;
                                    std::vector<QVector3D> linePointVecTemp;
                                    QVector3D endQp = {(float)seg.first[0],(float)seg.first[1],(float)seg.first[2]};
                                    QVector3D startQp =  {(float)centerp1[0],(float)centerp1[1],(float)centerp1[2]};
                                    Math3DHelper::getLinePoint(startQp, endQp,linePointVecTemp);
                                    for(auto& originalTemp:linePointVecTemp)
                                    {
                                        isHitTemp = m_meshBvh.intersect(originalTemp, dir, intersect_idTemp, intersect_ptTemp,isHitFrontTemp);
                                        if(isHitTemp)
                                        {
                                            if(isHitFrontTemp)
                                            {
                                                if(intersect_ptTemp[2]>hitFrontHeighest)
                                                {
                                                    hitFrontHeighest = intersect_ptTemp[2];
                                                    hitFrontHeighestP = intersect_ptTemp;
                                                    originalHeighestP = originalTemp;
                                                }
                                            }
                                            else
                                            {
                                                if(intersect_ptTemp[2]<hitBehindLowest)
                                                {
                                                    hitBehindLowest = intersect_ptTemp[2];
                                                    hitBehindLowestP = intersect_ptTemp;
                                                }
                                            }
                                        }
                                    }
                                    /*
                                    QVector3D dir1Temp = endQp - hitFrontHeighestP;
                                    QVector3D dir2Temp = startQp - hitFrontHeighestP;
                                    dir1Temp.normalized();
                                    dir2Temp.normalized();
                                    float dotValueTemp = Math3DHelper::dotProduct(dir1Temp,dir2Temp); //hitFrontHeighestP 接近落在 （startQp,endQp）线段上，这是薄片位置会出现的特征，加上这个特征可以减少误判
                                    */
                                    float disTemp = Math3DHelper::distance(originalHeighestP,hitFrontHeighestP); //对非薄片没有影响
                                    if(hitFrontHeighest >= hitBehindLowest && disTemp < 0.2f)
                                    {
                                        isThickArea = true;
                                    }
                                    else // [hitFrontHeighest,hitBehindLowest] 之间属于空隙位置，这个空隙区域没有模型面片与其相交，所以视为 非薄片
                                    {

                                    }


                                }
                                //isThickArea = true; //关闭这段新增的约束，自测还未通过
                                //if(isSerachUpLinkTopPart && !isThickArea && coneLength>1.f)//不是薄片则这种射线探测的地形结果认为是穿模，否则如果是薄片则按照老的逻辑继续向下执行
                                if(isSerachUpLinkTopPart && !isThickArea && lineCnt<concentricCircleLineNum  &&false)
                                {
                                    if(cnt==11250)
                                    {
                                        int jj=0;
                                        jj++;
                                    }
                                    QString path = "D:\\zyl\\modelData\\supportModelData\\outputData\\uplinkSearchSegment_"+QString::number(cnt)+".obj";
                                    MeshCommonArg::writeSegmentPoints(segmentVec,path.toStdString());
                                    Traits::Point pFrom = seg.first;
                                    Traits::Point pTo = seg.second;
                                    std::vector<QVector3D> linePointVec;
                                    Math3DHelper::getLinePoint(pFrom,pTo,linePointVec);
                                    QString path2 = "D:\\zyl\\modelData\\supportModelData\\outputData\\uplinkSearchSegment_"+QString::number(cnt)+"_JudgeLine"+".obj";

                                    MeshCommonArg::writePoints(linePointVec,path2.toStdString());
                                    //打印 segment
                                    /*
                                    bool resTemp = false;
                                    original = intersect_pt + 0.01*dir; //极小的距离认为此刻 original在模型外面
                                    isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt,isHitFront);//从反面穿出后，继续相交模型表面的正面
                                    if(isHit)
                                    {
                                        if(isHitFront)
                                        {
                                            float dis1_4 = Math3DHelper::distance(original,intersect_pt);
                                            float h_4 = dis1_4/length *dis0;
                                            if(h_4 < firstInsectError) //仍然属于误差范围
                                            {

                                            }
                                            else
                                            {
                                                if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)+heightError) )
                                                    resTemp = true;
                                            }

                                        }
                                    }
                                    if(resTemp)//上述逻辑没有产生实质影响
                                    {
                                        resTemp = resTemp;
                                    }
                                    else
                                    {
                                        resTemp = resTemp;
                                    }
                                    */
                                    return true;
                                }

                                original = intersect_pt2 + 0.01*dir; //极小的距离认为此刻 original在模型外面
                                QVector3D intersect_pt3;
                                isHit = m_meshBvh.intersect(original, dir, intersect_id, intersect_pt3,isHitFront);//从反面穿出后，继续相交模型表面的正面
                                if(isHit)
                                {
                                    if(isHitFront)
                                    {
                                        float dis1_4 = Math3DHelper::distance(priOriginal,intersect_pt3);// 不能用(intersect_pt,intersect_pt3)，调试发现sangonomiya-kokomi-genshin-impact 手指位置刚好这段距离是被穿模区域
                                        float h_4 = dis1_4/length *dis0;
                                        if(h_4 < firstInsectError) //仍然属于误差范围
                                        {

                                        }
                                        else
                                        {//一直运行到此处没有进入 true，所有的穿模射线应该都如此，sangonomiya-kokomi-genshin-impact 手指位置的穿模调查到此处
                                            if( Math3DHelper::distance(original,intersect_pt3) < (Math3DHelper::distance(original,target)+heightError) )
                                            {
                                                intersect_ptOut = intersect_pt3;
                                                return true;
                                            }
                                        }

                                    }
                                }
                            }
                            else //射中模型反面，但交点超出允许的误差范围
                            {
                                intersect_ptOut = intersect_pt;
                                isSomeSegInModel = true;
                                return true;
                            }
                        }
                    }
                } //  heightError即   float searchLinkVerticalError = 0.5f; //探测uplink 时，link的linkDown位置可能距离下方的模型表面太近，导致后期生成主干trunck时会太短，甚至linkdown 位置刚好就落在下方的模型表面上，所以需要给出linkdown位置距离下方模型表面距离的误差，误差范围内则也认为触碰到模型
                else if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)+heightError) ) //发生了碰撞  这个误差约束的想法没有问题，问题是uplink 探测失败后，后续的补救措施需要保证支撑能找回。
                    //else if( Math3DHelper::distance(original,intersect_pt) < (Math3DHelper::distance(original,target)) ) //发生了碰撞 , 取消这个误差，韶钢扶手位置丢失了支撑，但取消这个误差对 海贼王模型螺旋位置的影响需要探讨？？？
                {
                    intersect_ptOut = intersect_pt;
                    return true;
                }
            }

        }

    }
    return false;

}

bool TreeSupportCollisionHelper::checkRayCollision(Traits::Point originalPoint,Traits::Point dir)
{

    Traits::Point intersect_pt;
    bool isHit = false;
    isHit = checkRayCollision(originalPoint,dir,intersect_pt);
    return isHit;
}
bool TreeSupportCollisionHelper::checkRayCollision(Traits::Point originalPoint,Traits::Point dir,Traits::Point& intersect_pt)
{
    size_t intersect_id;
    bool isFront;
    return checkRayCollision(originalPoint,dir,intersect_pt,intersect_id,isFront);

}
bool TreeSupportCollisionHelper::checkRayCollision(Traits::Point originalPoint,Traits::Point dir,Traits::Point& intersect_pt,size_t& intersect_id,bool& isFront)
{
    QVector3D original;
    QVector3D dirq;
    //size_t intersect_id;
    bool isHit = false;
    QVector3D qIntersect_pt;
    dir = dir.normalized();
    original[0] = originalPoint[0];
    original[1] = originalPoint[1];
    original[2] = originalPoint[2];
    dirq[0] = dir[0];
    dirq[1] = dir[1];
    dirq[2] = dir[2];
    isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isFront);
    intersect_pt = {qIntersect_pt[0],qIntersect_pt[1],qIntersect_pt[2]};

    return isHit;

}

bool TreeSupportCollisionHelper::checkRayCollision(Traits::Point originalPoint,Traits::Point dir,std::vector<int>& faceAreaInserct)
{
    QVector3D original;
    QVector3D dirq;
    //size_t intersect_id;
    bool isHit = false;
    QVector3D qIntersect_pt;
    dir = dir.normalized();
    original[0] = originalPoint[0];
    original[1] = originalPoint[1];
    original[2] = originalPoint[2];
    dirq[0] = dir[0];
    dirq[1] = dir[1];
    dirq[2] = dir[2];

    bool res = m_meshBvh.intersect(original, dirq, faceAreaInserct);
    return res;
}

bool TreeSupportCollisionHelper::checkRayCollision(Traits::Point originalPoint,Traits::Point dir,float enableLen,std::vector<std::tuple<bool,int,QVector3D>>& faceAreaInserct)
{
    QVector3D original;
    QVector3D dirq;
    //size_t intersect_id;
    bool isHit = false;
    QVector3D qIntersect_pt;
    dir = dir.normalized();
    original[0] = originalPoint[0];
    original[1] = originalPoint[1];
    original[2] = originalPoint[2];
    dirq[0] = dir[0];
    dirq[1] = dir[1];
    dirq[2] = dir[2];

    bool res = m_meshBvh.intersect(original, dirq,enableLen, faceAreaInserct);
    return res;
}


bool TreeSupportCollisionHelper::checkRayCollision(Traits::Point originalPoint,Traits::Point dir,bool isUplink,TreeSupportConfigMy::ConnectTipTypeMy connectType,float r,Traits::Point& intersect_pt)
{
    const TreeSupportConfigG& curConfig = TreeSupportConfigHelper::getCurConfig();
    float criticalAngle = curConfig.configOld.supportParaBar.criticalAngle;
    float linkSearchAngle = TreeSupportConfigHelper::treeSupportConfig._linkSearchAngle;
    float coneCollErrorScal = TreeSupportConfigHelper::treeSupportConfig._coneCollErrorScal;
    float firstInsectError  = 1.f*coneCollErrorScal;

    if(isUplink )
    {
        if(connectType==TreeSupportConfigMy::VERTICAL)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(criticalAngle))*(r) *2*coneCollErrorScal;
        }
        else if(connectType==TreeSupportConfigMy::ROLATION_PERPENDICULAR_45)
        {
            firstInsectError = std::tan(Math3DHelper::angleToRadian(linkSearchAngle))*(r) *2*coneCollErrorScal;
        }
    }


    QVector3D original;
    QVector3D dirq;
    size_t intersect_id;
    bool isHit = false;
    QVector3D qIntersect_pt;
    bool isHitFront = true;
    dir = dir.normalized();

    original[0] = originalPoint[0];
    original[1] = originalPoint[1];
    original[2] = originalPoint[2];
    dirq[0] = dir[0];
    dirq[1] = dir[1];
    dirq[2] = dir[2];
    isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isHitFront);
    if(isHit)
    {
        if(!isHitFront) //面片背面相交
        {
            if(Math3DHelper::distance(original,qIntersect_pt) < firstInsectError) //此处的阈值有待研究，如何解决支撑点出的柱子发生偏转后，做线段碰撞检测的问题???
            {
                original = qIntersect_pt + 0.01*dirq; //极小的距离认为此刻 original在模型外面
                isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isHitFront);

            }

        }
    }
    intersect_pt = {qIntersect_pt[0],qIntersect_pt[1],qIntersect_pt[2]};

    return isHit;

}

bool TreeSupportCollisionHelper::checkRayGroupCollisionWithCrossLine(Traits::Point originalPoint,Traits::Point dir,float r)
{
    if(checkRayCollision(originalPoint,dir))
    {
        return true;
    }
    Traits::Point endPoint = originalPoint;
    endPoint[2] = 0.f;
    Traits::Point verticalDir(0,0,-1);
    int checkCollPort = TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum;
    std::vector<std::pair<Traits::Point,Traits::Point>> roundLineVec;
    std::vector<std::pair<Traits::Point,Traits::Point>> crossLineVec;
    Math3DHelper::getRoundAndCrossLine(originalPoint,r,endPoint,r,verticalDir,checkCollPort,roundLineVec,crossLineVec);
    float  antiCollision = 1e-4;
    Traits::Point intersect_pt;
    bool  isSomeSegInModelTemp;
    for (auto& seg : roundLineVec) {
        bool isHitTemp = checkSegmentCollisionWithError(seg,antiCollision, intersect_pt,isSomeSegInModelTemp);
        if(isHitTemp)
        {
            return true;
        }
    }

}

bool TreeSupportCollisionHelper::checkRayGroupCollision(Traits::Point originalPoint,Traits::Point dir,float r)
{
    if(checkRayCollision(originalPoint,dir))
    {
        return true;
    }
    std::vector<Traits::Point> pointAroundDirVec; //pointAroundVerticalVec 与
    //Math3DHelper::getRoundPointVec(originalPoint,dir, r , TreeSupportConfigHelper::treeSupportConfig._stickSearchPort ,pointAroundDirVec);
    Math3DHelper::getRoundPointVec(originalPoint,dir, r , TreeSupportConfigHelper::treeSupportConfig._unionCollideCheckNum ,pointAroundDirVec);
    for(auto& pOrig:pointAroundDirVec)
    {
        if(checkRayCollision(pOrig,dir))
        {
            return true;
        }

    }
    return false;
}
//判断线段是否在模型内部，包含点落在模型表面的情况，不做轻微内缩的误差处理效率
bool TreeSupportCollisionHelper::checkSegmentInsideModel(std::pair<Traits::Point,Traits::Point> seg)
{

    QVector3D original;
    QVector3D dirq;
    size_t intersect_id;
    bool isHit = false;
    QVector3D qIntersect_pt;
    bool isHitFront1 = true;
    bool isHitFront2 = true;
    Traits::Point dir = seg.first - seg.second;
    dir.normalize();
    original[0] = seg.second[0];
    original[1] = seg.second[1];
    original[2] = seg.second[2];
    dirq[0] = dir[0];
    dirq[1] = dir[1];
    dirq[2] = dir[2];
    float segLen = Math3DHelper::distance(seg.second,seg.first);
    segLen -= 1e-4;
    isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isHitFront1);
    if(isHit )
    {
        float dis1 = Math3DHelper::distance(original,qIntersect_pt);
        if(dis1 >=segLen)
        {
            original[0] = seg.first[0];
            original[1] = seg.first[1];
            original[2] = seg.first[2];
            dirq = -dirq;
            isHit = m_meshBvh.intersect(original, dirq, intersect_id, qIntersect_pt,isHitFront2);
            if(isHit )
            {
                float dis2 = Math3DHelper::distance(original,qIntersect_pt);
                if( dis2 >=segLen)
                {
                    //if(!(isHitFront1 && isHitFront2)) //至少有一个是false 打在背面。 因为 seg 的起点和终点一定在模型内部，所以无所谓两端射线交到模型的正面还是背面，因为模型毕竟可以不同区域相交融合但拓扑却无关联的情况，单纯用相交的正反面无意义。
                        return true;
                }
                else
                {
                    dis2 = dis2;
                }
            }
        }
        else
        {
            dis1 = dis1;
        }


    }
    return false;
}

bool TreeSupportCollisionHelper::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,const std::vector<int>& faceArea,bool& isHitFront)
{
    return m_meshBvh.intersect(ray_origin, ray_direction,intersect_id, intersect_pt, faceArea,isHitFront);

}
bool TreeSupportCollisionHelper::intersect(MyMesh& mesh, const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,int faceAreaFlag,bool& isHitFront,int flag)
{
    /*
    static int intersectCnt = 0;
    intersectCnt++;
    if(intersectCnt%10000 == 0)
       std::cout<<"zyl intersectCnt= "<<intersectCnt<<std::endl;
*/
    bool res ;
    res = m_meshBvh.intersect(mesh,ray_origin, ray_direction,intersect_id, intersect_pt, faceAreaFlag,isHitFront,flag);
    //res = false;
    return res;

}
bool TreeSupportCollisionHelper::intersect(const QVector3D &ray_origin, const QVector3D &ray_direction, size_t &intersect_id, QVector3D &intersect_pt,bool& isHitFront)
{
    return m_meshBvh.intersect(ray_origin, ray_direction,intersect_id, intersect_pt,isHitFront);

}
