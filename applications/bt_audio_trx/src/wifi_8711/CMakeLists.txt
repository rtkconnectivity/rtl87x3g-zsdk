#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

message(STATUS "CMAKELIST FOLDER: ${CMAKE_CURRENT_SOURCE_DIR}")

if(CONFIG_WIFI_8711)
    target_sources(app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/wifi_8711_app.c
    )
    target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

    # SPI master role (drive the external 8711 slave).
    if(CONFIG_WIFI_8711_ROLE_MASTER)
        target_sources(app PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/app_spi_master_zephyr.c
            ${CMAKE_CURRENT_SOURCE_DIR}/app_spi_common.c
        )
    endif()

    # AT-command / TCP throughput test path (enlarges SPI_XMIT_SIZE to 16K).
    # wifi_transport_spi.c (g_spi_transport vtable) calls the AT engine.
    if(CONFIG_WIFI_8711_CMD)
        target_sources(app PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/wifi_transport_spi.c
            ${CMAKE_CURRENT_SOURCE_DIR}/app_spi_atcmd.c
            ${CMAKE_CURRENT_SOURCE_DIR}/spi_atcmd_bulk.c
            ${CMAKE_CURRENT_SOURCE_DIR}/spi_atcmd_demo.c
            ${CMAKE_CURRENT_SOURCE_DIR}/spi_tcp_tp_test.c
            ${CMAKE_CURRENT_SOURCE_DIR}/app_spi_sd_source.c
            ${CMAKE_CURRENT_SOURCE_DIR}/spi_file_upload.c
        )
    endif()
endif()
