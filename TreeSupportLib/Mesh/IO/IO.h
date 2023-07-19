#pragma once
#include <iostream>
#include <fstream>
#include <sstream>
#include <cmath>
#include <QDebug>
#include "StructImpTreeSupportDef.h"
using namespace TreeSupportDef;
using namespace std;

namespace util
{
class VertexLess
{
public:
    const double eps_ = std::numeric_limits<float>().epsilon();

    bool operator()(const QVector3D& v1, const QVector3D& v2) const
    {
        if (fabs(static_cast<double>(v1[0]) - v2[0]) <= eps_) {
            if (fabs(static_cast<double>(v1[1]) - v2[1]) <= eps_) {
                return (v1[2] < v2[2] - eps_);
            }
            else return (v1[1] < v2[1] - eps_);
        }
        else return (v1[0] < v2[0] - eps_);
    }
};

void trimString(string& _string);

bool readFromBinaryStl(const char* filename, QList<GeomTriangle>& triangles);

bool saveToBinaryStl(QList<GeomTriangle>& triangles, const char* filename);

bool readFromObj(const char* filename, QList<GeomTriangle>& triangles);

bool saveToObj(QList<GeomTriangle>& triangles, const char* filename);

}
