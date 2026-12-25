#ifndef __NMEA0183_H__
#define __NMEA0183_H__

/*
 * NMEA 0183 语句解析：GGA（定位质量 / 海拔 / HDOP）、RMC（时间 / 经纬度 / 速度 / 航向）、
 * GSV（可视卫星表）。全整数定点运算，不用浮点，不用动态内存。
 *
 * 移植自 Zephyr（Apache-2.0）：
 *   drivers/gnss/gnss_nmea0183.c        各语句的解析函数
 *   drivers/gnss/gnss_parse.c           数值解析辅助函数
 *   drivers/gnss/gnss_nmea0183_match.c  GGA/RMC 按 UTC 对齐合并、GSV 多包拼接
 *   include/zephyr/drivers/gnss.h、include/zephyr/data/navigation.h  数据类型
 * 类型名、函数名与上游一致，便于对照上游；与上游的差异见 nmea0183.c 文件头。
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- 数据类型（与 Zephyr 一致） ---- */

/** 星座（位掩码值） */
enum gnss_system {
    GNSS_SYSTEM_GPS     = 1 << 0,
    GNSS_SYSTEM_GLONASS = 1 << 1,
    GNSS_SYSTEM_GALILEO = 1 << 2,
    GNSS_SYSTEM_BEIDOU  = 1 << 3,
    GNSS_SYSTEM_QZSS    = 1 << 4,
    GNSS_SYSTEM_IRNSS   = 1 << 5,
    GNSS_SYSTEM_SBAS    = 1 << 6,
    GNSS_SYSTEM_IMES    = 1 << 7,
};

/** 定位状态 */
enum gnss_fix_status {
    GNSS_FIX_STATUS_NO_FIX = 0,         /* 未定位 */
    GNSS_FIX_STATUS_GNSS_FIX = 1,       /* 已定位 */
    GNSS_FIX_STATUS_DGNSS_FIX = 2,      /* 差分定位 */
    GNSS_FIX_STATUS_ESTIMATED_FIX = 3,  /* 估算（航位推算） */
};

/** 定位质量：GGA 第 7 字段 */
enum gnss_fix_quality {
    GNSS_FIX_QUALITY_INVALID = 0,
    GNSS_FIX_QUALITY_GNSS_SPS = 1,
    GNSS_FIX_QUALITY_DGNSS = 2,
    GNSS_FIX_QUALITY_GNSS_PPS = 3,
    GNSS_FIX_QUALITY_RTK = 4,
    GNSS_FIX_QUALITY_FLOAT_RTK = 5,
    GNSS_FIX_QUALITY_ESTIMATED = 6,
};

/** 导航数据，全部为定点整数 */
struct navigation_data {
    int64_t latitude;       /* 纬度，纳度（1e-9 度），北正 */
    int64_t longitude;      /* 经度，纳度，东正 */
    uint32_t bearing;       /* 航向，毫度 */
    uint32_t speed;         /* 速度，毫米/秒 */
    int32_t altitude;       /* 海拔（平均海面以上），毫米 */
};

struct gnss_info {
    uint16_t satellites_cnt;        /* 参与定位的卫星数 */
    uint32_t hdop;                  /* 水平精度因子，千分之一 */
    int32_t geoid_separation;       /* 大地水准面高差，毫米 */
    enum gnss_fix_status fix_status;
    enum gnss_fix_quality fix_quality;
};

struct gnss_time {
    uint8_t hour;                   /* [0, 23] */
    uint8_t minute;                 /* [0, 59] */
    uint16_t millisecond;           /* 秒嵌在此字段：秒×1000 + 毫秒 */
    uint8_t month_day;              /* [1, 31] */
    uint8_t month;                  /* [1, 12] */
    uint8_t century_year;           /* 年份后两位 [0, 99] */
};

/** 一批定位数据：RMC 与 GGA 的字段合并存放 */
struct gnss_data {
    struct navigation_data nav_data;
    struct gnss_info info;
    struct gnss_time utc;
};

struct gnss_satellite {
    uint8_t prn;                    /* 卫星编号，已按星座归一 */
    uint8_t snr;                    /* 信噪比 dB */
    uint8_t elevation;              /* 仰角 [0, 90] */
    uint16_t azimuth;               /* 方位角 [0, 359] */
    enum gnss_system system;
    uint8_t is_tracked : 1;         /* 正在跟踪（有信噪比） */
    uint8_t is_corrected : 1;
};

/** GSV 包头 */
struct gnss_nmea0183_gsv_header {
    enum gnss_system system;        /* 本包卫星所属星座 */
    uint16_t number_of_messages;    /* 本组 GSV 包总数 */
    uint16_t message_number;        /* 本包在本组中的序号，从 1 起 */
    uint16_t number_of_svs;         /* 本组报告的可视卫星总数 */
};

/* ---- 单条语句的解析（与 Zephyr 一致）----
 * argv 为按 ',' 切开的字段数组：argv[0] 是语句标识（如 "$GNGGA"），最后一项是校验和
 * （不含 '*'）。成功返回 0，字段非法返回 -EINVAL */

/** "ddmm.mmmm" → 纳度 */
int gnss_nmea0183_ddmm_mmmm_to_ndeg(const char *ddmm_mmmm, int64_t *ndeg);
/** 节 → 毫米/秒 */
int gnss_nmea0183_knots_to_mms(const char *str, int64_t *mms);
/** "hhmmss.sss" → 时刻 */
int gnss_nmea0183_parse_hhmmss(const char *hhmmss, struct gnss_time *utc);
/** "ddmmyy" → 日期 */
int gnss_nmea0183_parse_ddmmyy(const char *ddmmyy, struct gnss_time *utc);

/** 解析 RMC：时间、日期、经纬度、速度、航向。状态为 V（未定位）时只取时间和日期（两个字段都
 *  合法才更新 data->utc），其余字段不改；字段非法返回 -EINVAL */
int gnss_nmea0183_parse_rmc(const char **argv, uint16_t argc, struct gnss_data *data);
/** 解析 GGA：定位质量与状态、定位卫星数、HDOP、海拔、大地水准面高差 */
int gnss_nmea0183_parse_gga(const char **argv, uint16_t argc, struct gnss_data *data);
/** 解析 GSV 包头 */
int gnss_nmea0183_parse_gsv_header(const char **argv, uint16_t argc,
                                   struct gnss_nmea0183_gsv_header *header);
/** 解析 GSV 包头之后的卫星（最多 4 颗），返回写入的颗数 */
int gnss_nmea0183_parse_gsv_svs(const char **argv, uint16_t argc,
                                struct gnss_satellite *satellites, uint16_t size);

/* ---- 数值解析辅助（与 Zephyr 一致） ---- */

/** 十进制字符串 → 纳（1e-9）为单位的定点数："-1231.3512" → -1231351200000 */
int gnss_parse_dec_to_nano(const char *str, int64_t *nano);
/** 十进制字符串 → 毫（1e-3）为单位的定点数："-1231.3512" → -1231351 */
int gnss_parse_dec_to_milli(const char *str, int64_t *milli);
/** 指定进制的整数字符串 → int32；空串按 0 处理 */
int gnss_parse_atoi(const char *str, uint8_t base, int32_t *integer);

/* ---- 解析器实例：送入接收字节流，解析完整后回调 ---- */

typedef enum {
    NMEA0183_PARSED = 0,        /* GGA/RMC/GSV，解析成功 */
    NMEA0183_IGNORED,           /* 其它类型的语句（GSA、TXT 等），与解析无关 */
    NMEA0183_BAD_CHECKSUM,      /* 校验和不符 */
    NMEA0183_INVALID,           /* 缺校验和，或字段非法 */
} nmea0183_result_t;

/** 一条语句解析完（传入的是切分改写之前的原文）——用于原始语句的调试日志 */
typedef void (*nmea0183_line_cb_t)(const char *line, nmea0183_result_t result, void *user);
/** 一批定位数据就绪（GGA 与 RMC 的 UTC 对齐后，约 1Hz） */
typedef void (*nmea0183_data_cb_t)(const struct gnss_data *data, void *user);
/** 某星座的一组 GSV 拼接完整后 */
typedef void (*nmea0183_sats_cb_t)(const struct gnss_satellite *satellites, uint16_t count,
                                    void *user);

typedef struct {
    nmea0183_line_cb_t on_line;         /* 每条完整语句一次，可为 NULL */
    nmea0183_data_cb_t on_data;         /* 可为 NULL */
    nmea0183_sats_cb_t on_satellites;   /* 可为 NULL */
    void *user;
} nmea0183_cbs_t;

/** 累计的语句计数 */
typedef struct {
    uint32_t parsed;        /* GGA/RMC/GSV 解析成功 */
    uint32_t ignored;       /* 其它类型的语句 */
    uint32_t bad_checksum;  /* 校验和不符 */
    uint32_t invalid;       /* 缺校验和，或字段非法 */
    uint32_t too_long;      /* 超过长度上限被丢弃 */
} nmea0183_stats_t;

/* 单条语句的长度上限：NMEA 规定最长 82 字节。芯与物的 $AIDINFO 应答有 9 个字段，模组若把位图
   按 64 位打印会到 180 字节上下，所以放宽到 192 */
#define NMEA0183_LINE_MAX (192)

typedef struct {
    nmea0183_cbs_t cbs;
    struct gnss_data data;              /* GGA 与 RMC 的字段合并存放 */
    struct gnss_satellite *satellites;  /* GSV 拼接缓冲，调用方提供 */
    uint16_t satellites_size;
    uint16_t satellites_length;
    uint32_t gga_utc;                   /* 最近一条 GGA 的 UTC（毫秒），用来与 RMC 对齐 */
    uint32_t rmc_utc;
    bool gga_has_time;                  /* 最近一条 GGA 带时间；不带时 RMC 一到就交出数据 */
    uint8_t gsv_message_number;         /* 下一包期望的 GSV 序号 */
    char line[NMEA0183_LINE_MAX];       /* 正在拼的语句 */
    uint16_t line_len;
    bool in_line;
    nmea0183_stats_t stats;
} nmea0183_t;

/* 初始化解析器。satellites 为 GSV 拼接缓冲，容量不足时整组丢弃 */
void nmea0183_init(nmea0183_t *parser, struct gnss_satellite *satellites, uint16_t satellites_size,
                   const nmea0183_cbs_t *cbs);

/* 送入接收到的字节流，长度任意（不必按语句对齐）。内部按 '$' 起始、CR/LF 结束切出
 * 完整语句，逐条检查校验和并解析，回调在解析过程中被调用。返回本次调用里解析成功的
 * 语句数。解析器不做互斥，同一实例只能由一个任务使用 */
uint32_t nmea0183_input(nmea0183_t *parser, const uint8_t *data, size_t len);

/* 丢掉拼了一半的语句：接收缓冲溢出后调用，下一个 '$' 重新同步 */
void nmea0183_reset(nmea0183_t *parser);

/* 解析一条完整语句（不含 CR/LF），不计入统计。line 会被就地切分改写 */
nmea0183_result_t nmea0183_feed(nmea0183_t *parser, char *line);

#endif
