#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

# Loaded by Zephyr through "module_ext_root: cmake" in zephyr/module.yml.
# This runs inside find_package(Zephyr), before Zephyr checks whether
# <application>/VERSION exists, so the VERSION generated here is used for
# app_version.h and the image header.

if(EXISTS "${APPLICATION_SOURCE_DIR}/mp.ini")
  include(${CMAKE_CURRENT_LIST_DIR}/../version_generate.cmake)
  generate_version()
  # Zephyr's version module already read the previous VERSION; reload it so
  # the APP_VERSION_* values passed to Kconfig match the new one.
  set(NO_PRINT_VERSION True)
  include(version)
  unset(NO_PRINT_VERSION)
endif()
