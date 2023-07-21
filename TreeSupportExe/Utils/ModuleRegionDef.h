#pragma once

#include <QVector3D>




enum class Strategy
{
    Standard,
    Expanded
};
static float TESSLATE_VALUE = 0.25;
typedef void(*ModuleRegionProgressCallback)(int, int,QString); //进度值，返回码，描述信息
