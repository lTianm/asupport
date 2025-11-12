#QT += gui core

TARGET = TreeSupportExe
#TEMPLATE = lib
DEFINES += _USE_MATH_DEFINES
CONFIG -= app_bundle
CONFIG += c++17

#QT += quick core gui widgets network concurrent xml
#QT += webengine
#CONFIG += force_debug_info
#CONFIG += separate_debug_info

DEFINES += NEW_LIB_VER




#Application version
VERSION_MAJOR = 1
VERSION_MINOR = 1
VERSION_REVISION = 1
VERSION_BUILD = 1
#Target version
#VERSION = $${VERSION_MAJOR}.$${VERSION_MINOR}.$${VERSION_REVISION}.$${VERSION_BUILD}

INSTALLS+= target

# The following define makes your compiler emit warnings if you use
# any Qt feature that has been marked deprecated (the exact warnings
# depend on your compiler). Please consult the documentation of the
# deprecated API in order to know how to port your code away from it.
DEFINES += QT_DEPRECATED_WARNINGS

# You can also make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
# You can also select to disable deprecated APIs only up to a certain version of Qt.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    Delaunay/delaunaytriangulation.cpp \
    Mesh/IO/IO.cpp \
    Mesh/PointInPolyline.cpp \
    Mesh/ProcessManager.cpp \
    Mesh/math3dhelper.cpp \
    Mesh/meshCommonArg.cpp \
    Mesh/modelmeshmanager.cpp \
    Mesh/raycasterhelper.cpp \
    Mesh/trigdivmanager.cpp \
    Utils/Bvh/BvhInterface.cpp \
    Utils/CustomUtils.cpp \
    Utils/Graham/Graham.cpp \
    Utils/PointInPolygon.cpp \
    Utils/clipper.cpp \
    Utils/kdTree/KdTree.cpp \
    Utils/log/basiclogging.cpp \
    main.cpp


HEADERS += \
    AutoPlaceMain.h \
    Delaunay/delaunay_new.hpp \
    Delaunay/delaunaytriangulation.h \
    Delaunay/include/delaunay.h \
    Delaunay/include/edge.h \
    Delaunay/include/numeric.h \
    Delaunay/include/triangle.h \
    Delaunay/include/vector2.h \
    ExtractBoundaris.h \
    Mesh/IO/IO.h \
    Mesh/PointInPolyline.h \
    Mesh/ProcessManager.h \
    Mesh/math3dhelper.h \
    Mesh/meshCommonArg.h \
    Mesh/meshDef.h \
    Mesh/modelmeshmanager.h \
    Mesh/raycasterhelper.h \
    Mesh/trigdivmanager.h \
    StructImpTreeSupportDef.h \
    TreeSupportLibExport.h \
    Utils/Bvh/BvhInterface.h \
    Utils/Bvh/bvh/binned_sah_builder.hpp \
    Utils/Bvh/bvh/bottom_up_algorithm.hpp \
    Utils/Bvh/bvh/bounding_box.hpp \
    Utils/Bvh/bvh/bvh.hpp \
    Utils/Bvh/bvh/heuristic_primitive_splitter.hpp \
    Utils/Bvh/bvh/hierarchy_refitter.hpp \
    Utils/Bvh/bvh/leaf_collapser.hpp \
    Utils/Bvh/bvh/linear_bvh_builder.hpp \
    Utils/Bvh/bvh/locally_ordered_clustering_builder.hpp \
    Utils/Bvh/bvh/morton.hpp \
    Utils/Bvh/bvh/morton_code_based_builder.hpp \
    Utils/Bvh/bvh/node_intersectors.hpp \
    Utils/Bvh/bvh/node_layout_optimizer.hpp \
    Utils/Bvh/bvh/parallel_reinsertion_optimizer.hpp \
    Utils/Bvh/bvh/platform.hpp \
    Utils/Bvh/bvh/prefix_sum.hpp \
    Utils/Bvh/bvh/primitive_intersectors.hpp \
    Utils/Bvh/bvh/radix_sort.hpp \
    Utils/Bvh/bvh/ray.hpp \
    Utils/Bvh/bvh/sah_based_algorithm.hpp \
    Utils/Bvh/bvh/single_ray_traverser.hpp \
    Utils/Bvh/bvh/spatial_split_bvh_builder.hpp \
    Utils/Bvh/bvh/sphere.hpp \
    Utils/Bvh/bvh/sweep_sah_builder.hpp \
    Utils/Bvh/bvh/top_down_builder.hpp \
    Utils/Bvh/bvh/triangle.hpp \
    Utils/Bvh/bvh/utilities.hpp \
    Utils/Bvh/bvh/vector.hpp \
    Utils/CustomUtils.h \
    Utils/Graham/Graham.h \
    Utils/Graham/Pointbase.h \
    Utils/ModuleRegionDef.h \
    Utils/PointInPolygon.h \
    Utils/ThreadIndices.h \
    Utils/clipper.hpp \
    Utils/homeyraft.h \
    Utils/kdTree/KdTree.h \
    Utils/kdTree/Vector.h \
    Utils/kdTree/nanoflann.hpp \
    Utils/log/basiclogging.h \
    modelmeshmanager.h

INCLUDEPATH += Utils/Bvh

macx {

#mac debug info
#QMAKE_CXXFLAGS_RELEASE += /Zi
#QMAKE_CXXFLAGS_RELEASE += /Od
#QMAKE_LFLAGS_RELEASE += /DEBUG
#QMAKE_CXXFLAGS_RELEASE = $$QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO
#QMAKE_LFLAGS_RELEASE = $$QMAKE_LFLAGS_RELEASE_WITH_DEBUGINFO

INCLUDEPATH +=EmbreeLib/includeEmbree3
INCLUDEPATH +=openMpLib/include

QMAKE_CXXFLAGS +=  -Xpreprocessor # must item
QMAKE_CXXFLAGS +=  -fopenmp

QMAKE_CXXFLAGS +=  -lstdc++
INCLUDEPATH +=/Users/anycubic/Desktop/ZYL/openMpFile/OpenMp_x86_64Ver/libomp/13.0.0/include
INCLUDEPATH +=lib/lib_macs/include
    CONFIG(release,release|debug){
    LIBS += -L$$PWD/lib/lib_macs/lib/ -lOpenMeshCore -lOpenMeshTools
    LIBS += -L$$PWD/ThirdpartyMac/ -lomp
    LIBS += -L$$PWD/ThirdpartyMac/ -lembree3 -ltbb
    LIBS += -L$$PWD/../TreeSupportExe/treeSupportLib/macs/debug/ -lTreeSupportLib_d
        message(mac release)
        #target.path = /home/allen/qtprojects/MR/Moonray-development/AutoPlace/lib
    }else{
    LIBS += -L$$PWD/lib/lib_macs/lib/ -lOpenMeshCore -lOpenMeshTools
    LIBS += -L$$PWD/ThirdpartyMac/ -lomp
    LIBS += -L$$PWD/ThirdpartyMac/ -lembree3 -ltbb
    LIBS +=  -L$$PWD/../TreeSupportExe/treeSupportLib/macs/release/ -lTreeSupportLib_r
        message(mac debug)
        #target.path = /home/allen/qtprojects/MR/Moonray-development/AutoPlace/lib
    }

    #DESTDIR=/Users/rnd/soda/AnycubicPhotonWorkshop/package/mac/mac_release/AnycubicPhotonWorkshop.app/Contents/Frameworks/plugins

}


win32{

INCLUDEPATH +=lib/lib_windows/include
    CONFIG += debug_and_release
    CONFIG(debug, debug|release){  #//处理debug
    LIBS += -L$$PWD/../TreeSupportExe/lib/lib_windows/lib/ -lOpenMeshCored -lOpenMeshToolsd
    LIBS += -L$$PWD/../TreeSupportExe/treeSupportLib/windows/debug/ -lTreeSupportLibd

    }else{  #//处理release
    LIBS += -L$$PWD/../TreeSupportExe/lib/lib_windows/lib/ -lOpenMeshCore -lOpenMeshTools
    LIBS +=  -L$$PWD/../TreeSupportExe/treeSupportLib/windows/release/ -lTreeSupportLib
    }
}

unix:!macx{
INCLUDEPATH +=lib/lib_unix/include
    CONFIG += debug_and_release
    CONFIG(debug, debug|release){  #//处理debug
 message(unix debug)
    LIBS += -L$$PWD/lib/lib_unix/lib -lOpenMeshCored -lOpenMeshToolsd
    }else{  #//处理release
message(unix release)
    LIBS += -L$$PWD/lib/lib_unix/lib -lOpenMeshCore -lOpenMeshTools
    }
}


#QMAKE_LFLAGS_RELEASE=/INCREMENTAL:NO/DEBUG
#QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO += -Od -ZI -MD  #关闭编译器优化，从而release可以查看所有观察值
#QMAKE_CXXFLAGS_RELEASE = $$QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO
#QMAKE_LFLAGS_RELEASE = $$QMAKE_LFLAGS_RELEASE_WITH_DEBUGINFO



#QMAKE_CXXFLAGS_RELEASE = $$QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO
#QMAKE_LFLAGS_RELEASE = $$QMAKE_LFLAGS_RELEASE_WITH_DEBUGINFO

