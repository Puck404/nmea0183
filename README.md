# nmea0183

NMEA 0183 sentence parser for ESP-IDF, ported from Zephyr's GNSS subsystem.

ESP-IDF 组件：NMEA 0183 语句（GGA / RMC / GSV）解析器，移植自 Zephyr 的
`drivers/gnss`（Apache-2.0，© 2023 Trackunit Corporation）。纯解析、零平台依赖
（只含标准 C 头），自带语句切分、校验和检查与 GSV 组拼装，不依赖 modem_chat
或 Zephyr 内核。

## 来源与上游版本

- 上游：[Zephyr](https://github.com/zephyrproject-rtos/zephyr) `drivers/gnss` 的
  `gnss_nmea0183.c`、`gnss_parse.c`、`gnss_nmea0183_match.c`，Apache-2.0
- 上游版本：Zephyr v4.4.0（NCS v3.4.1）
- 相对上游的修改逐条记录在 `nmea0183.c` 文件头（内核依赖去除、校验和检查、
  GLONASS/北斗编号偏移条件化、RMC 未定位时仍取时间、GSV 组发布条件适配等）

## 用法

在工程的 `idf_component.yml` 里：

```yaml
dependencies:
  nmea0183:
    git: "https://github.com/Puck404/nmea0183.git"
    version: "v0.1.0"
```

或放入工程的 `components/` 目录。组件导出 `nmea0183.h`；入口是
`nmea0183_init()`（传入卫星表缓冲与回调）和 `nmea0183_input()`（喂串口字节流）。
数据结构与解析函数的说明见 `nmea0183.h` / `nmea0183.c`。

## License

Apache-2.0（见 [LICENSE](LICENSE)）。移植部分沿用上游的
Copyright (c) 2023 Trackunit Corporation，修改内容按 Apache-2.0 第 4(b) 条
在源文件头中声明。
