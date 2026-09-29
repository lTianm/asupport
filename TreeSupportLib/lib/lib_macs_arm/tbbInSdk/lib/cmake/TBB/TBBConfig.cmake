get_filename_component(_IMPORT_PREFIX "${CMAKE_CURRENT_LIST_DIR}" PATH)
get_filename_component(_IMPORT_PREFIX "${_IMPORT_PREFIX}" PATH)

set(TBB_INCLUDE_DIRS "${_IMPORT_PREFIX}/include")

include(${CMAKE_CURRENT_LIST_DIR}/TBBTargets.cmake)

set_target_properties(TBB::tbb PROPERTIES
  INTERFACE_INCLUDE_DIRECTORIES "${TBB_INCLUDE_DIRS}"
)
set_target_properties(TBB::tbbmalloc PROPERTIES
  INTERFACE_INCLUDE_DIRECTORIES "${TBB_INCLUDE_DIRS}"
)