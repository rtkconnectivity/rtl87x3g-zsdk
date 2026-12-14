#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

# Internal: generate_version() is called by cmake/modules/modules.cmake for
# every application with an mp.ini. Applications must not call it.

include_guard(GLOBAL)

set(VERSION_GEN_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/../script/rtk_build/version.py")

option(ENABLE_GENERATE_VERSION "Enable version generation" ON)
set(RTK_VERSION_TAG_MATCH "" CACHE STRING
  "Glob for 'git describe --match' to select version tags, empty means any annotated tag")
set(RTK_VERSION_EXTRA "master" CACHE STRING "EXTRAVERSION written to VERSION")
set(RTK_VERSION_OVERRIDE "" CACHE STRING
  "MAJOR.MINOR.PATCH.TWEAK used instead of git describe, e.g. for CI without tags")
option(RTK_VERSION_STRIP_ZEROS "Drop leading zeros of version numbers, e.g. 01 -> 1" OFF)

function(generate_version)
  get_property(done GLOBAL PROPERTY RTK_VERSION_GENERATED)
  if(done)
    return()
  endif()
  set_property(GLOBAL PROPERTY RTK_VERSION_GENERATED TRUE)

  # APPLICATION_SOURCE_DIR is only defined once find_package(Zephyr) runs
  if(DEFINED APPLICATION_SOURCE_DIR)
    set(app_dir "${APPLICATION_SOURCE_DIR}")
  else()
    message(WARNING "[VERSION] generate_version() is called automatically for "
      "applications with an mp.ini, remove the call from ${CMAKE_SOURCE_DIR}/CMakeLists.txt")
    set(app_dir "${CMAKE_SOURCE_DIR}")
  endif()

  if(NOT ENABLE_GENERATE_VERSION)
    message(STATUS "[VERSION] skip generate version")
    return()
  endif()

  set(depends_file "${CMAKE_BINARY_DIR}/rtk_version_depends.txt")
  if(RTK_VERSION_STRIP_ZEROS)
    set(strip_zeros --strip-zeros)
  endif()
  # Zephyr reads VERSION from the application source directory
  execute_process(
    COMMAND ${PYTHON_EXECUTABLE} ${VERSION_GEN_SCRIPT}
      --source-dir ${app_dir}
      --version-file ${app_dir}/VERSION
      --depends-file ${depends_file}
      --tag-match "${RTK_VERSION_TAG_MATCH}"
      --extra "${RTK_VERSION_EXTRA}"
      --override "${RTK_VERSION_OVERRIDE}"
      ${strip_zeros}
    OUTPUT_VARIABLE out
    ERROR_VARIABLE err
    RESULT_VARIABLE result
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_STRIP_TRAILING_WHITESPACE
  )
  if(out)
    message(STATUS "${out}")
  endif()
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "${err}")
  elseif(err)
    message(WARNING "${err}")
  endif()

  # A new commit or tag re-runs cmake on the next build, which regenerates VERSION
  if(EXISTS "${depends_file}")
    file(STRINGS "${depends_file}" depends)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${depends})
  endif()
endfunction(generate_version)
