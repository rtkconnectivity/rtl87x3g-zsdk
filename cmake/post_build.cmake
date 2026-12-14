#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

# Internal: rtk_post_build_auto() is called by the realtek-app module
# CMakeLists.txt for every application with an mp.ini, before
# zephyr/CMakeLists.txt reads extra_post_build_commands.
# Applications must not call rtk_post_build().
# The packaging itself is done by script/rtk_build/post_build.py.

include_guard(GLOBAL)

set(RTK_POST_BUILD_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/../script/rtk_build/post_build.py")

# Kept so applications that still call it build, with a warning.
# Packaging is configured by CONFIG_RTK_POST_BUILD* only, the arguments are ignored.
function(rtk_post_build)
  message(WARNING "[POST BUILD] rtk_post_build(${ARGN}) is ignored, packaging runs "
    "automatically for applications with an mp.ini. Remove the call from "
    "${CMAKE_SOURCE_DIR}/CMakeLists.txt and set CONFIG_RTK_POST_BUILD_APP_NAME "
    "if the image name is not \"app\".")
endfunction()

# Register post build for the current application from Kconfig and snippets:
#   APP_NAME : CONFIG_RTK_POST_BUILD_APP_NAME
#   BANK     : "bankN" taken from the first snippet whose name contains it,
#              e.g. -S flash_4M_bank0 -> bank0. The image goes to bin/bankN/,
#              which is cleaned entirely; without bank only the files in bin/
#              are removed, so bin/bankN/ is kept.
function(rtk_post_build_auto)
  if(NOT CONFIG_RTK_POST_BUILD)
    return()
  endif()
  set(app_dir "${APPLICATION_SOURCE_DIR}")
  if(NOT EXISTS "${app_dir}/mp.ini")
    return()
  endif()

  # Empty means the SDK default key, chosen by post_build.py
  set(key_args "")
  if(NOT CONFIG_RTK_POST_BUILD_ECDSA_KEY STREQUAL "")
    get_filename_component(key "${CONFIG_RTK_POST_BUILD_ECDSA_KEY}" ABSOLUTE BASE_DIR "${app_dir}")
    set(key_args --ecdsa-key ${key})
    message(STATUS "[POST BUILD] signing with ${key}")
    # The post build commands only run when zephyr_final relinks; a newer key
    # file re-runs cmake, which relinks it, so the image is re-signed
    if(EXISTS "${key}")
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${key})
    endif()
  endif()

  # Fail at configure time rather than after linking, e.g. arm64-only tool on an
  # Intel Mac or a missing key
  execute_process(COMMAND ${PYTHON_EXECUTABLE} ${RTK_POST_BUILD_SCRIPT} check ${key_args}
    RESULT_VARIABLE result ERROR_VARIABLE err ERROR_STRIP_TRAILING_WHITESPACE)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "${err}")
  endif()

  set(bank "")
  foreach(snippet ${SNIPPET})
    if(snippet MATCHES "bank[0-9]+")
      set(bank "${CMAKE_MATCH_0}")
      break()
    endif()
  endforeach()

  set(name "${CONFIG_RTK_POST_BUILD_APP_NAME}")
  if(bank)
    set(out_dir "${app_dir}/bin/${bank}")
    set(name "${name}_${bank}")
    set(clean_all --clean-all)
  else()
    set(out_dir "${app_dir}/bin")
  endif()
  message(STATUS "[POST BUILD] ${out_dir}/${name}_MP-*.bin")

  set_property(GLOBAL APPEND PROPERTY extra_post_build_commands
    COMMAND ${PYTHON_EXECUTABLE} ${RTK_POST_BUILD_SCRIPT} package
      --build-dir ${CMAKE_BINARY_DIR}/zephyr
      --out-dir ${out_dir}
      --name ${name}
      --mp-ini ${app_dir}/mp.ini
      --version-file ${app_dir}/VERSION
      ${key_args}
      ${clean_all}
  )
endfunction()
