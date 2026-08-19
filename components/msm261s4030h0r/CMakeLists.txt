# 源文件
set(COMPONENT_SRCS
    "msm261s4030h0r.c"
)

# 公开头文件目录
set(COMPONENT_INCLUDES
    "include"
)

# 私有头文件目录
set(COMPONENT_PRIV_INCLUDES
    ""
)

idf_component_register(
    SRCS ${COMPONENT_SRCS}
    INCLUDE_DIRS ${COMPONENT_INCLUDES}
    PRIV_INCLUDE_DIRS ${COMPONENT_PRIV_INCLUDES}
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2s
)