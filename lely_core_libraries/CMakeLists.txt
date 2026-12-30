cmake_minimum_required(VERSION 3.10)
project(lely_core_libraries)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
set(python_version "python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}")

include(ExternalProject)
ExternalProject_Add(upstr_lely_core_libraries    # Name for custom target
  #--Download step--------------
  SOURCE_DIR ${CMAKE_CURRENT_BINARY_DIR}/upstream
  INSTALL_DIR "${CMAKE_INSTALL_PREFIX}"  # Installation prefix
  BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR}/build
  GIT_REPOSITORY https://gitlab.com/lely_industries/lely-core.git
  GIT_TAG 9e3267d26018f6f6babd50786f6ae2af89cc57ea
  TIMEOUT 60
  # Pinned commit, so never re-run the update step
  # (it has no stamp and would otherwise trigger patch/configure/build on every invocation)
  UPDATE_DISCONNECTED TRUE
  #PATCH step apply patch to fix dcf-tools install and C23/GCC14 compat
  PATCH_COMMAND git reset --hard
  COMMAND git apply --whitespace=fix --reject ${CMAKE_CURRENT_SOURCE_DIR}/patches/0001-Fix-dcf-tools.patch
  # Crash when the NMT master is destroyed or reset during the boot of a node
  COMMAND git apply --whitespace=fix --reject ${CMAKE_CURRENT_SOURCE_DIR}/patches/0004-Fix-destroy-with-open-boot.patch
  # Awaiting upstream fix https://gitlab.com/lely_industries/lely-core/-/merge_requests/149
  COMMAND git apply --whitespace=fix --reject ${CMAKE_CURRENT_SOURCE_DIR}/patches/0002-Allow-base16-values-for-SupportedObjects.patch
  COMMAND git apply --whitespace=fix --reject ${CMAKE_CURRENT_SOURCE_DIR}/patches/0002-Fix-C23-compat.patch
  # Awaiting upstream fix https://gitlab.com/lely_industries/lely-core/-/merge_requests/150
  COMMAND git apply --whitespace=fix --reject ${CMAKE_CURRENT_SOURCE_DIR}/patches/0003-Fix-deprecated-pkg-resources.patch
  #CONFIGURE step execute autoreconf and configure
  CONFIGURE_COMMAND autoreconf -i <SOURCE_DIR>
  COMMAND <SOURCE_DIR>/configure --prefix=<INSTALL_DIR> --disable-cython --disable-doc --disable-tests --disable-static --disable-diag
    # Lely would pick "python" first, and RPM builds reject that name in the installed scripts
    PYTHON=${Python3_EXECUTABLE}
    # Keeps libtool from writing an rpath into the libraries, which RPM builds on RHEL 10 reject.
    # They are found through LD_LIBRARY_PATH, like all ROS libraries.
    LT_SYS_LIBRARY_PATH=<INSTALL_DIR>/lib
  #BUILD STEP default: $(MAKE) for Makefile generators, make otherwise (Ninja in pixi-build)
  #INSTALL STEP only re-runs when the build step did, avoiding needless relinks
  # Stage with DESTDIR and install from there with CMake, so the files are in install_manifest.txt (used by pixi-build)
  INSTALL_COMMAND make install DESTDIR=${CMAKE_CURRENT_BINARY_DIR}/stage
)

install(
  DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/stage${CMAKE_INSTALL_PREFIX}/
  DESTINATION .
  USE_SOURCE_PERMISSIONS
)

set(lely_core_cmake_DIR "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include("cmake/lely_core_libraries-extras.cmake" NO_POLICY_SCOPE)


install(
  DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(cogen SCRIPTS_DESTINATION lib/cogen)

# install entry-point script(s) in bin as well
install(
    DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_python/cogen/scripts/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/bin/
    USE_SOURCE_PERMISSIONS)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_cogen test/test_cogen.py)
endif()

ament_export_include_directories(include)
ament_export_libraries(lely-can lely-co lely-coapp lely-ev lely-io2 lely-libc lely-tap lely-util)
ament_package(
  CONFIG_EXTRAS
  "cmake/lely_core_libraries-extras.cmake"
)
