#ifndef MODELMESHMANAGER_H
#define MODELMESHMANAGER_H

#include "StructImpTreeSupportDef.h"
#include "trigdivmanager.h"


#include <unordered_map>
#include <list>
#include <chrono>
#include "meshDef.h"


using namespace  TreeSupportDef;
class ModelMeshManager
{
public:
    static ModelMeshManager &instance();
    void triToMesh(const QList<GeomTriangle>& triList);

    void clear();

    bool copyMesh();
    MyMesh& getMesh(){ return  mesh;}
    TrigDivManager& getDivManager(){ return  divManager;}

private:
    ModelMeshManager(){
    }
    void addFaceWithModelImport(const GeomTriangle& trig,OpenMesh::FaceHandle& face);



private:
    MyMesh mesh;
    MyMesh meshPre;
    TrigDivManager divManager;

};

#endif // MODELMESHMANAGER_H
