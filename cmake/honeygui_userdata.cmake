#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

# HoneyGUI userdata image, included by the realtek-app module CMakeLists.txt.
#
# rtk_honeygui_userdata(DEMO <demo> | BIN <file>)
#   DEMO : package HoneyGUI's example/application/screen_<demo> resources,
#          e.g. 410_502. The image is based at the partition_userdata1
#          address plus the image header. guiLib is built after it, because
#          the regenerated ui_resource.h is written back to that demo.
#   BIN  : copy a prebuilt userdata image instead, path relative to the
#          application source directory
#
# The output goes to <application>/honeygui_userdata/, which then holds a single
# image. It is rebuilt only when its inputs change. The work is done by
# script/rtk_build/honeygui_userdata.py.

include_guard(GLOBAL)

# Called from the application directory, which does not see variables set
# in the realtek-app module scope, so paths are derived from this file.
function(rtk_honeygui_userdata)
  cmake_parse_arguments(UI "" "DEMO;BIN" "" ${ARGN})
  if((UI_DEMO AND UI_BIN) OR (NOT UI_DEMO AND NOT UI_BIN))
    message(FATAL_ERROR "rtk_honeygui_userdata() needs exactly one of DEMO or BIN")
  endif()

  set(rtk_build_dir "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../script/rtk_build")
  set(ui_script "${rtk_build_dir}/honeygui_userdata.py")
  set(out_dir "${APPLICATION_SOURCE_DIR}/honeygui_userdata")
  set(stamp "${CMAKE_BINARY_DIR}/honeygui_userdata.stamp")

  if(UI_BIN)
    get_filename_component(input "${UI_BIN}" ABSOLUTE BASE_DIR "${APPLICATION_SOURCE_DIR}")
    if(NOT EXISTS "${input}")
      message(FATAL_ERROR "[PreBuild][UI Copy] ${input} not found")
    endif()
    get_filename_component(name "${input}" NAME)
    add_custom_command(
      OUTPUT "${out_dir}/${name}"
      COMMAND ${PYTHON_EXECUTABLE} "${ui_script}" bin
              --input "${input}"
              --output "${out_dir}"
      DEPENDS "${input}" "${ui_script}"
      COMMENT "[PreBuild][UI Copy] ${name} -> ${out_dir}"
      VERBATIM
    )
    add_custom_target(rtk_honeygui_userdata ALL DEPENDS "${out_dir}/${name}")
    return()
  endif()

  if(NOT ZEPHYR_HONEYGUI_MODULE_DIR)
    message(FATAL_ERROR "[PreBuild][UI Process] HoneyGUI module not found")
  endif()
  set(demo_dir "${ZEPHYR_HONEYGUI_MODULE_DIR}/example/application/screen_${UI_DEMO}")
  if(NOT IS_DIRECTORY "${demo_dir}/root_image/root")
    message(FATAL_ERROR "[PreBuild][UI Process] ${demo_dir}/root_image/root not found")
  endif()

  # Image base: flash base + partition_userdata1 offset + image header
  dt_nodelabel(flash_node NODELABEL "flash")
  dt_nodelabel(userdata1_node NODELABEL "partition_userdata1")
  if(NOT userdata1_node)
    message(FATAL_ERROR "[PreBuild][UI Process] devicetree has no partition_userdata1")
  endif()
  dt_prop(flash_base PATH ${flash_node} PROPERTY "reg" INDEX 0)
  dt_prop(userdata1_offset PATH ${userdata1_node} PROPERTY "reg" INDEX 0)
  math(EXPR base_addr "${flash_base} + ${userdata1_offset} + 0x400" OUTPUT_FORMAT HEXADECIMAL)
  message(STATUS "[PreBuild][UI Process] screen_${UI_DEMO} at ${base_addr}")

  file(GLOB_RECURSE resources CONFIGURE_DEPENDS "${demo_dir}/root_image/root/*")
  file(GLOB data_files CONFIGURE_DEPENDS "${rtk_build_dir}/honeygui/*")

  add_custom_command(
    OUTPUT "${stamp}"
    COMMAND ${PYTHON_EXECUTABLE} "${ui_script}" demo
            --honeygui-dir "${ZEPHYR_HONEYGUI_MODULE_DIR}"
            --demo "${UI_DEMO}"
            --base-addr "${base_addr}"
            --work-dir "${CMAKE_BINARY_DIR}/honeygui_userdata"
            --output "${out_dir}"
    COMMAND ${CMAKE_COMMAND} -E touch "${stamp}"
    DEPENDS ${resources} ${data_files} "${ui_script}" "${rtk_build_dir}/common.py"
    COMMENT "[PreBuild][UI Process] screen_${UI_DEMO} -> ${out_dir}"
    VERBATIM
  )
  add_custom_target(rtk_honeygui_userdata ALL DEPENDS "${stamp}")
  add_dependencies(guiLib rtk_honeygui_userdata)
endfunction()
