# 源文件
set(COMPONENT_SRCS
    "main.c"
)

# 公开头文件目录
set(COMPONENT_INCLUDES
    ""
)

# 私有头文件目录
set(COMPONENT_PRIV_INCLUDES
    "include"
)

idf_component_register(
    SRCS ${COMPONENT_SRCS}
    INCLUDE_DIRS ${COMPONENT_INCLUDES}
    PRIV_INCLUDE_DIRS ${COMPONENT_PRIV_INCLUDES}
    PRIV_REQUIRES spi_flash esp_driver_gpio ws2812_matrix msm261s4030h0r
)