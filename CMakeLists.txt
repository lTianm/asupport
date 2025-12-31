cmake_minimum_required(VERSION 3.20)
project(supports_module_v4)

set(CMAKE_CXX_STANDARD 17)
SET(QtVer   Qt5)
SET(QtBuildVersion   5.15.2)
if(WIN32)
SET(QtVer   Qt5)
SET(QtFindVersion    5.15.2)
elseif(UNIX)
SET(QtVer   Qt6)
SET(QtFindVersion    6.10)
set(CMAKE_THREAD_LIBS_INIT "-lpthread")
set(THREADS_PREFER_PTHREAD_FLAG ON)
endif()

# Prefer GLVND
if(POLICY CMP0072)
    cmake_policy(SET CMP0072 NEW)
endif()

### OpenMP 
OPTION(USE_OPENMP "Use OpenMP" ON) 
if(USE_OPENMP)
    find_package(OpenMP) 
    if(OPENMP_FOUND)
        # set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
        # set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
        # set(CMAKE_EXE_LINKER_FLAGS "{CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
        message(STATUS "${OpenMP_CXX_INCLUDE_DIRS} cmake configure openmp flags--------------" )
    endif(OPENMP_FOUND)
endif(USE_OPENMP)

### build settings.
SET(CMAKE_DEBUG_POSTFIX "_d"   CACHE STRING "add a debug postfix")
SET(CMAKE_RELEASE_POSTFIX "_r" CACHE STRING "add a release postfix")
SET(CMAKE_RELWITHDEBINFO_POSTFIX "_r" CACHE STRING "add a release with debug info postfix")
### Settings needed for both "external" and internal code
SET(CMAKE_POSITION_INDEPENDENT_CODE ON)
set_property(GLOBAL PROPERTY USE_FOLDERS ON)

find_package(${QtVer} ${QtFindVersion} COMPONENTS Core Gui REQUIRED)
if(UNIX)
find_package(embree 4 REQUIRED)
find_package(TBB REQUIRED)
endif()
### QT RESOURCES GENERATOR
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(AUTOGEN_OUTPUT_PATH ${PROJECT_BINARY_DIR}/AutoGen)
set(LIBRARY_OUTPUT_PATH  ${PROJECT_BINARY_DIR}/lib)

if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(BUILD_BITS    x86_64)
else()
    #message("cmake detect x86 --------------")
    set(BUILD_BITS    x86)
endif()

if(CMAKE_BUILD_TYPE  STREQUAL "Debug")
    set(BUILD_SUFFIX  _d)
    set(LINKER_SUFFIX  d)
else()
    set(BUILD_SUFFIX  _r)
    set(LINKER_SUFFIX  )
endif()

SET(PARENT_PROJECT_LIBSOURCE)
SET(PARENT_PROJECT_LIBHEADER) 

# Add tree support module 
add_subdirectory("TreeSupportLib") 

add_library(${PROJECT_NAME} 
${PARENT_PROJECT_LIBSOURCE} 
${PARENT_PROJECT_LIBHEADER}
)

target_include_directories(${PROJECT_NAME}
PUBLIC 
    TreeSupportLib 
PRIVATE 
    TreeSupportLib/Utils/Bvh 
    TreeSupportLib/nlohmann
    TreeSupportLib/Mesh 
)
target_compile_definitions(${PROJECT_NAME} 
PUBLIC 
    TreeSupport_LIBRARY
    NEW_LIB_VER
PRIVATE 
    _USE_MATH_DEFINES    
    NEED_MERGE_SUPPORT_AND_LOWEST_FACE
)

if(APPLE)
target_link_libraries(${PROJECT_NAME}
    ${QtVer}::Core   
    ${QtVer}::Gui 
    OpenMP::OpenMP_CXX   
)
elseif(WIN32)
target_include_directories(${PROJECT_NAME} 
PRIVATE 
    TreeSupportLib/lib/lib_windows/include
    TreeSupportLib/EmbreeLib/includeEmbree3
)
# OpenMeshCore 和 OpenMeshTools是OpenMesh官方的静态库
add_library(OpenMeshCore${LINKER_SUFFIX} STATIC IMPORTED)
set_target_properties(OpenMeshCore${LINKER_SUFFIX} PROPERTIES
    IMPORTED_LOCATION     
    ${CMAKE_CURRENT_SOURCE_DIR}/TreeSupportLib/lib/lib_windows/lib/OpenMeshCore${LINKER_SUFFIX}.lib
)
add_library(OpenMeshTools${LINKER_SUFFIX} STATIC IMPORTED)
set_target_properties(OpenMeshTools${LINKER_SUFFIX} PROPERTIES
    IMPORTED_LOCATION     
    ${CMAKE_CURRENT_SOURCE_DIR}/TreeSupportLib/lib/lib_windows/lib/OpenMeshTools${LINKER_SUFFIX}.lib
)
# Embree是Intel官方的动态库
add_library(Embree3${LINKER_SUFFIX} SHARED IMPORTED)
set_target_properties(Embree3${LINKER_SUFFIX} PROPERTIES
    IMPORTED_LOCATION     
    ${CMAKE_CURRENT_SOURCE_DIR}/TreeSupportLib/EmbreeLib/libEmbree3/release/embree3.dll
    IMPORTED_IMPLIB
    ${CMAKE_CURRENT_SOURCE_DIR}/TreeSupportLib/EmbreeLib/libEmbree3/release/embree3.lib
)
# TBB 是Intel官方的动态库
add_library(TBB${LINKER_SUFFIX} SHARED IMPORTED)
set_target_properties(TBB${LINKER_SUFFIX} PROPERTIES
    IMPORTED_LOCATION     
    ${CMAKE_CURRENT_SOURCE_DIR}/TreeSupportLib/EmbreeLib/libEmbree3/release/tbb12.dll
    IMPORTED_IMPLIB
    ${CMAKE_CURRENT_SOURCE_DIR}/TreeSupportLib/EmbreeLib/libEmbree3/release/tbb.lib
)
target_link_libraries(${PROJECT_NAME}    
PUBLIC 
    ${QtVer}::Core
    ${QtVer}::Gui 
PRIVATE    
    OpenMeshCore${LINKER_SUFFIX}  
    OpenMeshTools${LINKER_SUFFIX}
    Embree3${LINKER_SUFFIX} 
    TBB${LINKER_SUFFIX}
)
elseif(UNIX)
target_link_libraries(${PROJECT_NAME}        
    ${QtVer}::Core
    ${QtVer}::Gui 
    OpenMeshCore
    OpenMeshTools
    ${EMBREE_LIBRARIES}
    TBB::tbb 
)

target_compile_definitions(${PROJECT_NAME} PRIVATE QT_NO_KEYWORDS)
endif(APPLE)