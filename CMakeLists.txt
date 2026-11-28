cmake_minimum_required(VERSION 3.16.3)
project(simICP)

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_MACOSX_RPATH 1)

if(NOT COPPELIASIM_INCLUDE_DIR)
    if(DEFINED ENV{COPPELIASIM_ROOT_DIR})
        set(COPPELIASIM_INCLUDE_DIR $ENV{COPPELIASIM_ROOT_DIR}/programming/include)
    else()
        set(COPPELIASIM_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../include)
    endif()
endif()
list(APPEND CMAKE_MODULE_PATH
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/modules
    ${COPPELIASIM_INCLUDE_DIR}/cmake)
find_package(CoppeliaSim 4.5.1.7 REQUIRED COMPONENTS simLib-2 simPlusPlus-2)

include_directories(${CMAKE_CURRENT_BINARY_DIR}/generated)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/external/libicp/src)

coppeliasim_generate_stubs(${CMAKE_CURRENT_BINARY_DIR}/generated XML_FILE ${CMAKE_CURRENT_SOURCE_DIR}/sourceCode/callbacks.xml LUA_FILE ${CMAKE_CURRENT_SOURCE_DIR}/lua/simICP.lua)

configure_file(${CMAKE_CURRENT_SOURCE_DIR}/sourceCode/config.h.in ${CMAKE_CURRENT_BINARY_DIR}/config.h)

# libicp's kdtree.cpp declares KDTreeNode::check_query_in_bound() in kdtree.h and
# calls it from process_terminal_node(), but never defines it, so linking fails
# with LNK2001/LNK1120.  external/ is vendored code that is refreshed by
# "git pull", so the definition is injected into a copy generated in the build
# tree instead of patching the vendored file: the working tree stays clean and,
# if upstream ever adds the definition, it is used as-is.
set(LIBICP_KDTREE_CPP external/libicp/src/kdtree.cpp)
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/${LIBICP_KDTREE_CPP}" LIBICP_KDTREE_CONTENT)
if(LIBICP_KDTREE_CONTENT MATCHES "KDTreeNode::check_query_in_bound")
    message(STATUS "libicp: kdtree.cpp already defines check_query_in_bound()")
else()
    message(STATUS "libicp: adding missing check_query_in_bound() definition")
    string(REPLACE [=[  void KDTreeNode::process_terminal_node(SearchRecord& sr) {]=]
        [=[  void KDTreeNode::check_query_in_bound(SearchRecord& sr) {
    // debugging routine: only reached when 'debug' is true in
    // process_terminal_node(), but it must exist in order to link.
    for (int i=0; i<sr.dim; i++) {
      if ((sr.qv[i] < box[i].lower) || (sr.qv[i] > box[i].upper)) {
        printf("Query vector out of bound in dimension %d: %f not in [%f,%f]\n",
                i, sr.qv[i], box[i].lower, box[i].upper);
        return;
      }
    }
  }

  void KDTreeNode::process_terminal_node(SearchRecord& sr) {]=]
        LIBICP_KDTREE_CONTENT "${LIBICP_KDTREE_CONTENT}")
endif()
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/generated/kdtree.cpp" "${LIBICP_KDTREE_CONTENT}")
set(LIBICP_KDTREE_SOURCE "${CMAKE_CURRENT_BINARY_DIR}/generated/kdtree.cpp")

set(SOURCES
    sourceCode/plugin.cpp
    external/libicp/src/icp.cpp
    external/libicp/src/icpPointToPlane.cpp
    external/libicp/src/icpPointToPoint.cpp
    ${LIBICP_KDTREE_SOURCE}
    external/libicp/src/matrix.cpp
)
coppeliasim_add_plugin(simICP SOURCES ${SOURCES})
