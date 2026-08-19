cmake_minimum_required(VERSION 3.28.3)

# 引入核心构建系统
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# 开启最小化构建
idf_build_set_property(MINIMAL_BUILD ON)

project(audio-visualizer)


add_custom_target(generate_merged_bin ALL
    COMMAND python -m esptool --chip esp32c3 merge-bin
        -o ${CMAKE_SOURCE_DIR}/merged-flash.bin
        --flash-mode dio
        --flash-size 2MB
        --flash-freq 80m
        --pad-to-size 2MB
        0x0 ${CMAKE_BINARY_DIR}/bootloader/bootloader.bin
        0x8000 ${CMAKE_BINARY_DIR}/partition_table/partition-table.bin
        0x10000 ${CMAKE_BINARY_DIR}/audio-visualizer.bin

    DEPENDS app bootloader partition_table

    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}

    COMMENT "Auto-merging bin files into ${CMAKE_SOURCE_DIR}/merged-flash.bin..."
)