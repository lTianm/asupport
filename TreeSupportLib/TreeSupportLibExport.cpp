#include "TreeSupportLib.h"
#include<QDebug>
#include "TreeSupportLibExport.h"






TreeSupportLibExport::~TreeSupportLibExport()
{

}

std::shared_ptr<TreeSupportLibExport> TreeSupportLibExport::Instance()
{
    std::shared_ptr<TreeSupportLib> libPtr2 = std::make_shared<TreeSupportLib>();
    //std::shared_ptr<TreeSupportLibExport> libPtr = std::make_shared<TreeSupportLib>();
    std::shared_ptr<TreeSupportLibExport> libPtr = libPtr2;
    //TreeSupportLib::treeSupportLibPtrVec.push_back(libPtr2);
    return libPtr;
}

bool TreeSupportLibExport::clearSupportScene()
{
    return TreeSupportLib::clearSupportScene();
}

bool TreeSupportLibExport::setGlobalConfig(const TreeSupportConfigGlobal &globalConfig)
{
     return TreeSupportLib::setGlobalConfig(globalConfig);
}

