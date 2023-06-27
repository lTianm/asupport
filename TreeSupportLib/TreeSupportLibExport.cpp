#include "TreeSupportLib.h"
#include<QDebug>
#include "TreeSupportLibExport.h"

TreeSupportLibExport &TreeSupportLibExport::instance()
{
    static TreeSupportLib libExport;
    return libExport;
}

TreeSupportLibExport::TreeSupportLibExport()
{

}


TreeSupportLibExport::~TreeSupportLibExport()
{
}
