QT += gui core

TEMPLATE = lib
DEFINES += _USE_MATH_DEFINES
DEFINES += TreeSupport_LIBRARY
#DEFINES += _OPENMPMY
DEFINES += NEED_MERGE_SUPPORT_AND_LOWEST_FACE

#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x050F00

#DEFINES += OPENMESH_NO_DEPRECATED  #openmesh 减少内存的一个配置，需要测试是否需要

DEFINES += NEED_LOWEST_FACE_AREA_BOUNDARY_REIFORCE

#DEFINES += DEGREE_FACEAREA_SUPPORT   #陡峭区域补充支撑功能 的开关
#DEFINES += IMPROVE_SELF_SUPPORT_LINE
DEFINES += UPDATE_TREE_CREATE_METHOD  # 小柱子形态优化

#DEFINES += TEST_LOWESTOINT_VOLUEM_FILTER
#DEFINES += MESH_LOG

#DEFINES += NEED_LOG

#DEFINES += NEED_MODELOUT
#DEFINES += NEED_LOWESTFACE_MODELOUT

#DEFINES += NEED_SUPPORTFACE_LOWESTFACE_MODELOUT

#DEFINES += NEED_SUPPORTFACE_CONTOUR_MODELOUT
#DEFINES += NEED_SUPPORTFACE_CONTOUR_MODELOUT_SUPPORTFACE #悬垂面区域的输出
#DEFINES += NEED_SUPPORTFACE_CONTOUR_MODELOUT_LOWESTFACE
#DEFINES += NEED_SUPPORTFACE_SELFSUPPORT_CONTOUR

#DEFINES += NEED_SUPPORTFACE_SELFSUPPORT_SINGLE_OUT  # 单条支撑线的扩张效果





#DEFINES += NEED_DUNPAI

#DEFINES += NEED_DUNPAI_TEST
#DEFINES += TEST_BASE_REDO_UNDO
#DEFINES += IMPROVE_EXCLUSIVE_TIP_WITH_PRINT_JUDGE  #打印层面上理解一个点是否能撑住另一个点

DEFINES += DUMP_CONFIG_CHECK

DEFINES += NEW_LIB_VER
CONFIG -= app_bundle
CONFIG += c++17

CONFIG += force_debug_info
CONFIG += separate_debug_info




win32{
    CONFIG(debug, debug|release){
        TARGET = TreeSupportLibd
    }
    else{
        TARGET = TreeSupportLib
    }
}else{
    CONFIG(debug, debug|release){
        TARGET = TreeSupportLib_d#
    }
    else{
        TARGET = TreeSupportLib_r
    }
}



#Application version
VERSION_MAJOR = 1
VERSION_MINOR = 1
VERSION_REVISION = 1
VERSION_BUILD = 2
#Target version
#加入版本信息时dll 文件会出现后缀，怎么改配置代码都无法消除这个数字后缀，之后手动去除，结果引起客户端奇怪的崩溃问题。
#VERSION = $${VERSION_MAJOR}.$${VERSION_MINOR}.$${VERSION_REVISION}.$${VERSION_BUILD}

INSTALLS+= target

# The following define makes your compiler emit warnings if you use
# any Qt feature that has been marked deprecated (the exact warnings
# depend on your compiler). Please consult the documentation of the
# deprecated API in order to know how to port your code away from it.
DEFINES += QT_DEPRECATED_WARNINGS
#DEFINES += _OPENMPMY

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
    SupportBase.cpp \
    TreeSupportCollisionHelper.cpp \
    TreeSupportConfigHelper.cpp \
    TreeSupportDrawHelper.cpp \
    TreeSupportHandlerHelper.cpp \
    TreeSupportLibExport.cpp \
    TreeSupportLib.cpp \
    TreeSupportModel.cpp \
    TreeSupportModelMesh.cpp \
    TreeSupportOneTreeHelper.cpp \
    TreeSupportRedoUndoHelper.cpp \
    TreeSupportSceneHelper.cpp \
    TreeSupportSearchTip.cpp \
    Utils/Bvh/BVHCompInterface.cpp \
    Utils/Bvh/BvhInterface.cpp \
    Utils/Bvh/EmbreeInterface.cpp \
    Utils/CustomUtils.cpp \
    Utils/Graham/Graham.cpp \
    Utils/PointInPolygon.cpp \
    Utils/clipper.cpp \
    Utils/concaveHull.cpp \
    Utils/kdTree/KdTree.cpp \
    Utils/kdTree/Vector.cpp \
    Utils/kdTree/matrix.cpp \
    Utils/log/basiclogging.cpp \
    main.cpp \
    voxelGrid/VoxelGrid.cpp \
    voxelGrid/VoxelGridPart.cpp


HEADERS += \
    AutoPlaceMain.h \
    CDT/CDT.h \
    CDT/CDT.hpp \
    CDT/CDTUtils.h \
    CDT/CDTUtils.hpp \
    CDT/KDTree.h \
    CDT/LocatorKDTree.h \
    CDT/Triangulation.h \
    CDT/Triangulation.hpp \
    CDT/portable_nth_element.hpp \
    CDT/predicates.h \
    CDT/remove_at.hpp \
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
    SupportBase.h \
    TreeSupportCollisionHelper.h \
    TreeSupportConfigHelper.h \
    TreeSupportDrawHelper.h \
    TreeSupportHandlerHelper.h \
    TreeSupportLibExport.h \
    TreeSupportLib.h \
    TreeSupportModel.h \
    TreeSupportModelMesh.h \
    TreeSupportOneTreeHelper.h \
    TreeSupportRedoUndoHelper.h \
    TreeSupportSceneHelper.h \
    TreeSupportSearchTip.h \
    Utils/Bvh/BVHCompInterface.h \
    Utils/Bvh/BvhInterface.h \
    Utils/Bvh/EmbreeInterface.h \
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
    Utils/clipper.hpp \
    Utils/concaveHull.h \
    Utils/homeyraft.h \
    Utils/kdTree/KdTree.h \
    Utils/kdTree/Vector.h \
    Utils/kdTree/matrix.h \
    Utils/kdTree/nanoflann.hpp \
    Utils/log/basiclogging.h \
    modelmeshmanager.h \
    voxelGrid/VoxelGrid.h \
    voxelGrid/VoxelGridPart.h

INCLUDEPATH += Utils/Bvh
INCLUDEPATH +=  nlohmann

#关闭并发可以使得每次采集获取的支撑点都相同，方便调试

ARMVALUE = 1
macx {
    equals(ARMVALUE,"1"){
        DEFINES += USE_EMBREE4
        # 强制架构为x86_64
            #QMAKE_APPLE_DEVICE_ARCHS = x86_64
            # 可选：指定最小MacOS版本
            QMAKE_MACOSX_DEPLOYMENT_TARGET =  11.0 # 老的支持的最低版本号是 10.15，后面说支持到11.0 即可

        #mac debug info
        #QMAKE_CXXFLAGS_RELEASE += /Zi
        #QMAKE_CXXFLAGS_RELEASE += /Od
        #QMAKE_LFLAGS_RELEASE += /DEBUG
        #QMAKE_CXXFLAGS_RELEASE = $$QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO
        #QMAKE_LFLAGS_RELEASE = $$QMAKE_LFLAGS_RELEASE_WITH_DEBUGINFO

        #OMP_PATH = /opt/homebrew/opt/libomp

        #INCLUDEPATH +=EmbreeLib/includeEmbree3  #old
        #INCLUDEPATH +=openMpLib/include  #old

        INCLUDEPATH +=lib/lib_macs_arm/embree4/embree/include  # embree4  include
        #INCLUDEPATH +=lib/lib_macs_arm/embree3/embree3/include # embree3  include
        INCLUDEPATH +=lib/lib_macs_arm/omp/include


        #INCLUDEPATH +=/usr/local/opt/libomp/include
        #INCLUDEPATH += $$OMP_PATH/include

        QMAKE_CXXFLAGS +=  -Xpreprocessor # must item #注释这两行，解决编译不通过问题，但omp并发需要解决
        #QMAKE_CXXFLAGS +=  -Xclang #Xpreprocessor 会链接时优先链接动态库，哪怕设置的是静态链接， Xclang据说是不会这样子，需要做实验(实验发现没有影响，两种设置都可以，系统路径下的omp库也用不着删除)
        QMAKE_CXXFLAGS +=  -fopenmp

        #QMAKE_CXXFLAGS += -Xclang -fopenmp
        #QMAKE_CFLAGS   += -Xclang -fopenmp

        #QMAKE_CXXFLAGS += -Xclang  -fopenmp

        #QMAKE_CFLAGS += -Xclang -fopenmp

        OMP_ROOT = /usr/local/opt/libomp  #ibrew  安装器安装的 x86_64 版本的omp库


#QMAKE_RPATHDIR += /Users/anycubic/workShop/WorkshopQt6SDK/2026/lib/arm64-release
        #QMAKE_CXXFLAGS +=  -lstdc++ #old
        #QMAKE_CXXFLAGS +=  -lc++
        QMAKE_CXX_FLAGS += -stdlib=libc++
        #INCLUDEPATH +=/Users/anycubic/Desktop/ZYL/openMpFile/OpenMp_x86_64Ver/libomp/13.0.0/include
        #INCLUDEPATH +=lib/lib_macs/include  #old
        INCLUDEPATH +=lib/lib_macs_arm/openMesh/include
            CONFIG(release,release|debug){
            #LIBS += -L$$PWD/lib/lib_macs/lib/ -lOpenMeshCore -lOpenMeshTools #old
            LIBS += -L$$PWD/lib/lib_macs_arm/openMesh/lib/ -lOpenMeshCore -lOpenMeshTools   #openmesh 11 版本
            #LIBS += -L$$PWD/ThirdpartyMac/  -lomp
            #LIBS += $$PWD/ThirdpartyMac/libomp.dylib
            #LIBS += $$OMP_PATH/lib/libomp.a
            #LIBS += $$OMP_ROOT/lib/libomp.a -lpthread
            #LIBS += $$PWD/ThirdpartyMac/libomp.a -lpthread #old
            #LIBS += $$PWD/lib/lib_macs_arm/omp/lib/libomp.a -lpthread
            LIBS += -L$$PWD/lib/lib_macs_arm/omp/lib/ -lomp -lpthread
            #LIBS += -L$$OMP_PATH/lib -lomp
            #LIBS += -L$$PWD/ThirdpartyMac/ -lembree3 -ltbb   #old

            LIBS += -L$$PWD/lib/lib_macs_arm/embree4/embree/lib/ -lembree4  # embree4 dylib
           #LIBS += -L$$PWD/lib/lib_macs_arm/embree3/embree3/lib/ -lembree3
           #LIBS += -L$$PWD/lib/lib_macs_arm/embree3/tbb/2023.1.0/lib/  -ltbb
           #LIBS += -L/Users/anycubic/workShop/WorkshopQt6SDK/2026/lib/arm64-release  -ltbb
          #LIBS += /Users/anycubic/workShop/WorkshopQt6SDK/2026/lib/arm64-release/libtbb.dylib
           LIBS += -L$$PWD/lib/lib_macs_arm/tbbInSdk/lib/  -ltbb
           #LIBS += -L$$PWD/lib/lib_macs_arm/embree4/tbb/lib/  -ltbb


            #LIBS += -L$$PWD/lib/lib_macs_arm/embree4/tbb/lib/  -ltbb  # hwloc??
                message(mac release)
                #target.path = /home/allen/qtprojects/MR/Moonray-development/AutoPlace/lib

        #QMAKE_LFLAGS += -lomp # 这行代码会导致去链接动态库 omp.dylib ,而不是去执行上述的静态库
            }else{
            #LIBS += -L$$PWD/lib/lib_macs/lib/ -lOpenMeshCore -lOpenMeshTools #old
            LIBS += -L$$PWD/lib/lib_macs_arm/openMesh/lib/ -lOpenMeshCore -lOpenMeshTools
            #LIBS += -L$$PWD/ThirdpartyMac/ -lomp
            #LIBS += $$PWD/ThirdpartyMac/libomp.dylib
            #LIBS += $$OMP_PATH/lib/libomp.a
            #LIBS += $$OMP_ROOT/lib/libomp.a -lpthread
            # LIBS += $$PWD/ThirdpartyMac/libomp.a -lpthread #old
            #LIBS += $$PWD/lib/lib_macs_arm/omp/lib/libomp.a -lpthread
            LIBS += -L$$PWD/lib/lib_macs_arm/omp/lib/ -lomp -lpthread

            #LIBS += -L$$OMP_PATH/lib -lomp
            #LIBS += -L$$PWD/ThirdpartyMac/ -lembree3 -ltbb #old
            LIBS += -L$$PWD/lib/lib_macs_arm/embree4/embree/lib/ -lembree4  # embree4 dylib
            #LIBS += -L$$PWD/lib/lib_macs_arm/embree3/embree3/lib/ -lembree3
             #LIBS += -L$$PWD/lib/lib_macs_arm/embree3/tbb/2023.1.0/lib/  -ltbb
             #LIBS += /Users/anycubic/workShop/WorkshopQt6SDK/2026/lib/arm64-release/libtbb.dylib
             #LIBS += -L/Users/anycubic/workShop/WorkshopQt6SDK/2026/lib/arm64-release  -ltbb
             LIBS += -L$$PWD/lib/lib_macs_arm/tbbInSdk/lib/  -ltbb
            #LIBS += -L$$PWD/lib/lib_macs_arm/embree4/tbb/lib/  -ltbb  # hwloc??
                message(mac debug)
                #target.path = /home/allen/qtprojects/MR/Moonray-development/AutoPlace/lib

        }
    } else {
        #DEFINES += USE_EMBREE4
        # 强制架构为x86_64
            QMAKE_APPLE_DEVICE_ARCHS = x86_64
            # 可选：指定最小MacOS版本
            QMAKE_MACOSX_DEPLOYMENT_TARGET =  11.0 # 老的支持的最低版本号是 10.15，后面说支持到11.0 即可

        #mac debug info
        #QMAKE_CXXFLAGS_RELEASE += /Zi
        #QMAKE_CXXFLAGS_RELEASE += /Od
        #QMAKE_LFLAGS_RELEASE += /DEBUG
        #QMAKE_CXXFLAGS_RELEASE = $$QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO
        #QMAKE_LFLAGS_RELEASE = $$QMAKE_LFLAGS_RELEASE_WITH_DEBUGINFO

        #OMP_PATH = /opt/homebrew/opt/libomp

        INCLUDEPATH +=EmbreeLib/includeEmbree3
        INCLUDEPATH +=openMpLib/include
        #INCLUDEPATH +=/usr/local/opt/libomp/include
        #INCLUDEPATH += $$OMP_PATH/include

        QMAKE_CXXFLAGS +=  -Xpreprocessor # must item #注释这两行，解决编译不通过问题，但omp并发需要解决
        #QMAKE_CXXFLAGS +=  -Xclang #Xpreprocessor 会链接时优先链接动态库，哪怕设置的是静态链接， Xclang据说是不会这样子，需要做实验(实验发现没有影响，两种设置都可以，系统路径下的omp库也用不着删除)
        QMAKE_CXXFLAGS +=  -fopenmp

        #QMAKE_CXXFLAGS += -Xclang -fopenmp
        #QMAKE_CFLAGS   += -Xclang -fopenmp

        #QMAKE_CXXFLAGS += -Xclang  -fopenmp

        #QMAKE_CFLAGS += -Xclang -fopenmp

        OMP_ROOT = /usr/local/opt/libomp  #ibrew  安装器安装的 x86_64 版本的omp库


        QMAKE_CXXFLAGS +=  -lstdc++
        #INCLUDEPATH +=/Users/anycubic/Desktop/ZYL/openMpFile/OpenMp_x86_64Ver/libomp/13.0.0/include
        INCLUDEPATH +=lib/lib_macs/include
            CONFIG(release,release|debug){
            LIBS += -L$$PWD/lib/lib_macs/lib/ -lOpenMeshCore -lOpenMeshTools
            LIBS += -L$$PWD/ThirdpartyMac/  -lomp
            #LIBS += $$PWD/ThirdpartyMac/libomp.dylib
            #LIBS += $$OMP_PATH/lib/libomp.a
            #LIBS += $$OMP_ROOT/lib/libomp.a -lpthread
            #LIBS += $$PWD/ThirdpartyMac/libomp.a -lpthread
            #LIBS += -L$$OMP_PATH/lib -lomp
            LIBS += -L$$PWD/ThirdpartyMac/ -lembree3 -ltbb
                message(mac release)
                #target.path = /home/allen/qtprojects/MR/Moonray-development/AutoPlace/lib

        #QMAKE_LFLAGS += -lomp # 这行代码会导致去链接动态库 omp.dylib ,而不是去执行上述的静态库
            }else{
            LIBS += -L$$PWD/lib/lib_macs/lib/ -lOpenMeshCore -lOpenMeshTools
            LIBS += -L$$PWD/ThirdpartyMac/ -lomp
            #LIBS += $$PWD/ThirdpartyMac/libomp.dylib
            #LIBS += $$OMP_PATH/lib/libomp.a
            #LIBS += $$OMP_ROOT/lib/libomp.a -lpthread
            #LIBS += $$PWD/ThirdpartyMac/libomp.a -lpthread
            #LIBS += -L$$OMP_PATH/lib -lomp
            LIBS += -L$$PWD/ThirdpartyMac/ -lembree3 -ltbb
                message(mac debug)
                #target.path = /home/allen/qtprojects/MR/Moonray-development/AutoPlace/lib

            }
    }


}



win32{
#DEFINES += USE_EMBREE4
#并发开关
QMAKE_CXXFLAGS+=/openmp

INCLUDEPATH +=lib/lib_windows/include
#embree3 头文件
INCLUDEPATH +=EmbreeLib/includeEmbree3   #线上使用的 embree3
#INCLUDEPATH +=EmbreeLib/embree4/embree4Include/     #使用的 embree4
    CONFIG += debug_and_release
    CONFIG(debug, debug|release){  #//处理debug
    LIBS += -L$$PWD/../TreeSupportLib/lib/lib_windows/lib/ -lOpenMeshCored -lOpenMeshToolsd
    #LIBS += -L$$PWD/../TreeSupportLib/EmbreeLib/libEmbree3/debug/ -lembree3Copy -ltbb_debug
    #debug模式使用 release模式下的第三方库
    #embree库不支持改名字，只能使用这个名字
    #LIBS += -L$$PWD/../TreeSupportLib/EmbreeLib/libEmbree3/release/ -lembree3_v3.13.5 -ltbb

    LIBS += -L$$PWD/../TreeSupportLib/EmbreeLib/libEmbree3/release/ -lembree3 -ltbb  #线上使用的 embree3
    #LIBS += -L$$PWD/../TreeSupportLib/EmbreeLib/embree4/embree4Dll/ -lembree4 -ltbb12  #使用的 embree4
    LIBS += -lDbgHelp

    }else{  #//处理release
    LIBS += -L$$PWD/../TreeSupportLib/lib/lib_windows/lib/ -lOpenMeshCore -lOpenMeshTools
    #embree库不支持改名字，只能使用这个名字，客户端对接时，使用客户端自带的embree库即可，目前客户端对接支撑库用到的应该就是自带的embree
    #LIBS += -L$$PWD/../TreeSupportLib/EmbreeLib/libEmbree3/release/ -lembree3_v3.13.5 -ltbb
    LIBS += -L$$PWD/../TreeSupportLib/EmbreeLib/libEmbree3/release/ -lembree3 -ltbb  #线上使用的 embree3
    #LIBS += -L$$PWD/../TreeSupportLib/EmbreeLib/embree4/embree4Dll/ -lembree4 -ltbb12 #使用的 embree4
    LIBS += -lDbgHelp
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

win32{
#release 的pdb 生成后，得到的dll 运行速度会比没有生成pdb的性能慢一倍，调试发现如此。
#release的崩溃调试方法
#QMAKE_LFLAGS_RELEASE=/INCREMENTAL:NO/DEBUG
#QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO += -Od -ZI -MD  #关闭编译器优化，从而release可以查看所有观察值
#QMAKE_CXXFLAGS_RELEASE = $$QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO
#QMAKE_LFLAGS_RELEASE = $$QMAKE_LFLAGS_RELEASE_WITH_DEBUGINFO
}

