# NMEA 0183 解析器：移植自 Zephyr 的 drivers/gnss（Apache-2.0，2023 Trackunit），
# 上游版本与移植差异见 nmea0183.c 文件头。纯解析、零平台依赖，没有 port 层。
# 使用方是 main/gps/（gps.c、gps.h include 本目录的 nmea0183.h）。
idf_component_register(SRCS "nmea0183.c"
                       INCLUDE_DIRS ".")
