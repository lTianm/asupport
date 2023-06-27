#ifndef TREESUPPORTEXPORT_H
#define TREESUPPORTEXPORT_H

#include <QtCore/qglobal.h>
#include "StructImpTreeSupportDef.h"
#include <set>
#if defined(TreeSupport_LIBRARY)
#  define TreeSupport_EXPORT Q_DECL_EXPORT
#else
#  define TreeSupport_EXPORT Q_DECL_IMPORT
#endif

class TreeSupport_EXPORT TreeSupportLibExport
{
public:
    static TreeSupportLibExport &instance();

    virtual ~TreeSupportLibExport();
    TreeSupportLibExport(const TreeSupportLibExport&) = delete;
    TreeSupportLibExport(TreeSupportLibExport&&) = delete;
    TreeSupportLibExport& operator=(const TreeSupportLibExport&) = delete;
    TreeSupportLibExport& operator=(TreeSupportLibExport&&) = delete;

protected:
    TreeSupportLibExport();
public:

};

#endif
