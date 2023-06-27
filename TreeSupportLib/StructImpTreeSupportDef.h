#pragma once

#include <QVector3D>
#include <QString>


/*
class SupportTriangle
{
public:
	float normal[3];
	float vertexs[3][3];
};
*/

namespace TreeSupportDef{
    typedef struct tagGeomTriangle
    {
        QVector3D normal;
        QVector3D vertex[3];
        /*
        tagGeomTriangle()
        {

        }
        tagGeomTriangle(QVector3D normalTemp,QVector3D vertexTemp0,QVector3D vertexTemp1,QVector3D vertexTemp2)
        {
            normal = normalTemp;
            vertex[0] = vertexTemp0;
            vertex[1] = vertexTemp1;
            vertex[2] = vertexTemp2;
        }*/
    }GeomTriangle;


    typedef void(*ProgressCallback)(int, int,QString); //进度值，返回码，描述信息

}
