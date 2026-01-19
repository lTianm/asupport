#ifndef RAYCASTERHELPER_H
#define RAYCASTERHELPER_H

#include "trigdivmanager.h"
#include <QMatrix4x4>

typedef struct faceExp_ {
    double a;
    double b;
    double c;
    double d;
} FaceExp;

class RayCasterHelper
{
public:
    static RayCasterHelper &instance();
    void setMatrix(const QMatrix4x4 &mat) { mat44 = mat; }
    bool getFaceExp(const MyMesh &mesh,
                    const OpenMesh::FaceHandle &face, FaceExp &exp);

    bool getFaceExp(Traits::Point fNor,
                    const Traits::Point pointOnFace, FaceExp &exp);
    bool getCrossPointOnFace(const FaceExp &face,
                        const Traits::Point &nor,
                        const Traits::Point &p1,
                        Traits::Point &p2);
    double judgePointToFace(
            const FaceExp &face, const Traits::Point &pointOnface,
            const Traits::Point &judgePoint);
private:
    RayCasterHelper();

private:
    QMatrix4x4 mat44;
};

#endif // RAYCASTERHELPER_H
