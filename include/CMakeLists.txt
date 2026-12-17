# C++20 template-based HAL abstractions with reusable embedded drivers and utilities.
# Defines `templateHal::templateHal` alias target.

set(TEMPLATE_HAL_TARGET_NAME "templateHal")
add_library(${TEMPLATE_HAL_TARGET_NAME} INTERFACE)
add_library("${TEMPLATE_HAL_TARGET_NAME}::${TEMPLATE_HAL_TARGET_NAME}" ALIAS ${TEMPLATE_HAL_TARGET_NAME})

target_include_directories(${TEMPLATE_HAL_TARGET_NAME} INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}"
)
target_compile_features(${TEMPLATE_HAL_TARGET_NAME} INTERFACE cxx_std_20)
