#include "TreeSupportLib.h"
#include<QDebug>
#include "TreeSupportLibExport.h"






TreeSupportLibExport::~TreeSupportLibExport()
{

}

std::shared_ptr<TreeSupportLibExport> TreeSupportLibExport::Instance()
{
    std::shared_ptr<TreeSupportLibExport> libPtr = std::make_shared<TreeSupportLib>();
    return libPtr;
}

bool TreeSupportLibExport::clearSupportScene()
{
    return TreeSupportLib::clearSupportScene();
}
