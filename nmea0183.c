/*
 * NMEA 0183 解析，移植自 Zephyr（Apache-2.0）的 drivers/gnss：
 *   gnss_nmea0183.c、gnss_parse.c、gnss_nmea0183_match.c
 *   Copyright (c) 2023 Trackunit Corporation
 *   SPDX-License-Identifier: Apache-2.0
 *   上游版本：Zephyr v4.4.0（NCS v3.4.1 的 zephyr 树）
 *
 * 各解析函数与上游一一对应，算法未改。相对上游的调整：
 *  - 去掉对 Zephyr 内核的依赖（__ASSERT、vsnprintk/snprintk）；只移植解析用得到的部分，
 *    指令格式化（snprintk）、按 argv 校验（validate_message）、十进制转微（dec_to_micro）
 *    未移植；navigation_data 也只保留用到的字段（经纬度/航向/速度/海拔）；
 *  - 上游经 modem_chat 匹配 "$??GGA/$??RMC/$??GSV" 并切分字段，这里由 nmea0183_feed()
 *    自己做：检查校验和、按 ',' 和 '*' 切分、按语句类型分发。上游的 match 回调不检查
 *    校验和，这里补上；
 *  - GSV 的星座判断和包头字段改为直接按 argv 下标取（上游把 argv 强转成结构体再取）；
 *  - GSV 尾部的空字段（有的模组以 ",," 收尾）不算作卫星，在计数里裁掉（上游无此处理）；
 *  - GSV 组的发布条件不同：上游凑够包头给的颗数才发布，本移植收到组内最后一包即发布——
 *    芯与物模组按频点分组发 GSV，同星座一秒两组，包头给的颗数是全系统可见数，单一频点
 *    的一组凑不齐这个数，按颗数等就永远发布不了（见 match_gsv 的注释）；
 *  - 星座枚举裁剪：上游的 GPS_L5/GALILEO_L5/BEIDOU_B1C/B2A/QZSS_L5/L1S 变体并入基础星座
 *    （枚举里没有变体，卫星的 system 一律是基础星座；对话者映射本身不变）；
 *  - GLONASS、北斗的卫星编号只在落在偏移区间时才减偏移。上游是无条件减（隐含假设接收机
 *    按"偏移 + 卫星号"输出），接收机直接输出卫星号时会下溢回绕；北斗另补了 200 段偏移。
 *  - RMC 状态为 V（未定位）时仍取时间和日期字段（上游此时不动 data）：离线星历要在拿到定位
 *    之前就知道当前时刻。
 *  - GGA 没带时间时（有的模组未定位时留空），RMC 一到就交出数据，不等两条语句的 UTC 对上
 *    （上游总是要对上）：否则 RMC 里的时间到不了上层，见 publish()。
 */

#include "nmea0183.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#define GNSS_PARSE_NANO  (1000000000LL)
#define GNSS_PARSE_MICRO (1000000LL)
#define GNSS_PARSE_MILLI (1000LL)

#define GNSS_NMEA0183_PICO_DEGREES_IN_DEGREE      (1000000000000ULL)
#define GNSS_NMEA0183_PICO_DEGREES_IN_MINUTE      (GNSS_NMEA0183_PICO_DEGREES_IN_DEGREE / 60ULL)
#define GNSS_NMEA0183_PICO_DEGREES_IN_NANO_DEGREE (1000ULL)
#define GNSS_NMEA0183_NANO_KNOTS_IN_MMS           (1943861LL)

#define GNSS_NMEA0183_GSV_HDR_ARG_CNT (4)
#define GNSS_NMEA0183_GSV_SV_ARG_CNT  (4)

/* GSV 里的卫星编号按星座编码：GPS 1..32，超出的是 SBAS（编号加偏移）；GLONASS、北斗的
   编号通常带星座偏移（64、100 或 200），换算时按区间减回去 */
#define GNSS_NMEA0183_GSV_PRN_GPS_RANGE      (32)
#define GNSS_NMEA0183_GSV_PRN_SBAS_OFFSET    (87)
#define GNSS_NMEA0183_GSV_PRN_GLONASS_OFFSET (64)
#define GNSS_NMEA0183_GSV_PRN_BEIDOU_OFFSET  (100)

/* 一条语句切分后的字段数上限：GSV 满包为 包头 4 + 卫星 4×4 + 校验和 1 */
#define NMEA0183_ARGV_MAX (32)

/* ---- 数值解析（gnss_parse.c） ---- */

int gnss_parse_dec_to_nano(const char *str, int64_t *nano)
{
    int64_t sum = 0;
    int8_t decimal = -1;
    int8_t pos = 0;
    int8_t start;
    int64_t increment;

    /* 找小数点 */
    while (str[pos] != '\0') {
        if (str[pos] == '.') {
            decimal = pos;
            break;
        }
        pos++;
    }

    /* 整数部分的最低位：没有小数点时是串尾 */
    pos = decimal < 0 ? pos - 1 : decimal - 1;

    /* 跳过符号 */
    start = str[0] == '-' ? 1 : 0;

    /* 累加整数部分 */
    increment = GNSS_PARSE_NANO;
    while (start <= pos) {
        if (str[pos] < '0' || str[pos] > '9') {
            return -EINVAL;
        }
        sum += (str[pos] - '0') * increment;
        increment *= 10;
        pos--;
    }

    /* 没有小数点：到这里就完了 */
    if (decimal < 0) {
        *nano = start == 1 ? -sum : sum;
        return 0;
    }

    /* 累加小数部分 */
    pos = decimal + 1;
    increment = GNSS_PARSE_NANO / 10LL;
    while (str[pos] != '\0') {
        if (str[pos] < '0' || str[pos] > '9') {
            return -EINVAL;
        }
        sum += (str[pos] - '0') * increment;
        increment /= 10;
        pos++;
    }

    *nano = start == 1 ? -sum : sum;
    return 0;
}

int gnss_parse_dec_to_milli(const char *str, int64_t *milli)
{
    int ret = gnss_parse_dec_to_nano(str, milli);

    if (ret < 0) {
        return ret;
    }
    *milli = *milli / GNSS_PARSE_MICRO;
    return 0;
}

int gnss_parse_atoi(const char *str, uint8_t base, int32_t *integer)
{
    char *end;

    *integer = (int32_t)strtol(str, &end, (int)base);
    if (*end != '\0') {
        return -EINVAL;
    }
    return 0;
}

/* ---- 语句解析（gnss_nmea0183.c） ---- */

int gnss_nmea0183_ddmm_mmmm_to_ndeg(const char *ddmm_mmmm, int64_t *ndeg)
{
    uint64_t pico_degrees = 0;
    int8_t decimal = -1;
    int8_t pos = 0;
    uint64_t increment;

    /* 找小数点 */
    while (ddmm_mmmm[pos] != '\0') {
        if (ddmm_mmmm[pos] == '.') {
            decimal = pos;
            break;
        }
        pos++;
    }

    /* 必须有小数点，且前面至少有一位分钟 */
    if (decimal < 1) {
        return -EINVAL;
    }

    /* 分钟的十位不能超过 5 */
    if (decimal > 1 && ddmm_mmmm[decimal - 2] > '5') {
        return -EINVAL;
    }

    /* 小数部分：分钟的分数，换成皮度（1e-12 度） */
    pos = decimal + 1;
    increment = GNSS_NMEA0183_PICO_DEGREES_IN_MINUTE / 10;
    while (ddmm_mmmm[pos] != '\0') {
        if (ddmm_mmmm[pos] < '0' || ddmm_mmmm[pos] > '9') {
            return -EINVAL;
        }
        pico_degrees += (uint64_t)(ddmm_mmmm[pos] - '0') * increment;
        increment /= 10;
        pos++;
    }

    /* 整数部分：从右往左两位是分钟，再往左是度 */
    pos = decimal - 1;
    increment = GNSS_NMEA0183_PICO_DEGREES_IN_MINUTE;
    while (pos >= 0) {
        if ((decimal - pos) == 3) {
            increment = GNSS_NMEA0183_PICO_DEGREES_IN_DEGREE;
        }
        if (ddmm_mmmm[pos] < '0' || ddmm_mmmm[pos] > '9') {
            return -EINVAL;
        }
        pico_degrees += (uint64_t)(ddmm_mmmm[pos] - '0') * increment;
        increment *= 10;
        pos--;
    }

    *ndeg = (int64_t)(pico_degrees / GNSS_NMEA0183_PICO_DEGREES_IN_NANO_DEGREE);
    return 0;
}

int gnss_nmea0183_knots_to_mms(const char *str, int64_t *mms)
{
    int ret = gnss_parse_dec_to_nano(str, mms);

    if (ret < 0) {
        return ret;
    }
    *mms = *mms / GNSS_NMEA0183_NANO_KNOTS_IN_MMS;
    return 0;
}

int gnss_nmea0183_parse_hhmmss(const char *hhmmss, struct gnss_time *utc)
{
    int64_t i64;
    int32_t i32;
    char part[3] = {0};

    if (strlen(hhmmss) < 6) {
        return -EINVAL;
    }

    memcpy(part, hhmmss, 2);
    if (gnss_parse_atoi(part, 10, &i32) < 0 || i32 < 0 || i32 > 23) {
        return -EINVAL;
    }
    utc->hour = (uint8_t)i32;

    memcpy(part, &hhmmss[2], 2);
    if (gnss_parse_atoi(part, 10, &i32) < 0 || i32 < 0 || i32 > 59) {
        return -EINVAL;
    }
    utc->minute = (uint8_t)i32;

    /* 秒连同小数一起解析，换算成毫秒 */
    if (gnss_parse_dec_to_milli(&hhmmss[4], &i64) < 0 || i64 < 0 || i64 > 59999) {
        return -EINVAL;
    }
    utc->millisecond = (uint16_t)i64;
    return 0;
}

int gnss_nmea0183_parse_ddmmyy(const char *ddmmyy, struct gnss_time *utc)
{
    int32_t i32;
    char part[3] = {0};

    if (strlen(ddmmyy) != 6) {
        return -EINVAL;
    }

    memcpy(part, ddmmyy, 2);
    if (gnss_parse_atoi(part, 10, &i32) < 0 || i32 < 1 || i32 > 31) {
        return -EINVAL;
    }
    utc->month_day = (uint8_t)i32;

    memcpy(part, &ddmmyy[2], 2);
    if (gnss_parse_atoi(part, 10, &i32) < 0 || i32 < 1 || i32 > 12) {
        return -EINVAL;
    }
    utc->month = (uint8_t)i32;

    memcpy(part, &ddmmyy[4], 2);
    if (gnss_parse_atoi(part, 10, &i32) < 0 || i32 < 0 || i32 > 99) {
        return -EINVAL;
    }
    utc->century_year = (uint8_t)i32;
    return 0;
}

int gnss_nmea0183_parse_rmc(const char **argv, uint16_t argc, struct gnss_data *data)
{
    int64_t tmp;

    if (argc < 10) {
        return -EINVAL;
    }

    /* 未定位：位置、速度、航向没有可解析的内容，不动。时间和日期模组若给了则照取（离线星历
       要在拿到定位之前就知道当前时刻）：两个字段都合法才更新，否则保留上一次的 */
    if (argv[2][0] == 'V') {
        struct gnss_time utc;

        memset(&utc, 0, sizeof(utc));
        if (gnss_nmea0183_parse_hhmmss(argv[1], &utc) == 0) {
            if (gnss_nmea0183_parse_ddmmyy(argv[9], &utc) == 0) {
                data->utc = utc;
            }
        }
        return 0;
    }
    if (argv[2][0] != 'A') {
        return -EINVAL;
    }

    /* UTC 时间 */
    if (gnss_nmea0183_parse_hhmmss(argv[1], &data->utc) < 0) {
        return -EINVAL;
    }

    /* 半球 */
    if (((argv[4][0] != 'N') && (argv[4][0] != 'S')) ||
        ((argv[6][0] != 'E') && (argv[6][0] != 'W'))) {
        return -EINVAL;
    }

    /* 经纬度，南纬、西经取负 */
    if (gnss_nmea0183_ddmm_mmmm_to_ndeg(argv[3], &data->nav_data.latitude) < 0 ||
        gnss_nmea0183_ddmm_mmmm_to_ndeg(argv[5], &data->nav_data.longitude) < 0) {
        return -EINVAL;
    }
    data->nav_data.latitude = argv[4][0] == 'N' ? data->nav_data.latitude
                                                : -data->nav_data.latitude;
    data->nav_data.longitude = argv[6][0] == 'E' ? data->nav_data.longitude
                                                 : -data->nav_data.longitude;

    /* 速度 */
    if (gnss_nmea0183_knots_to_mms(argv[7], &tmp) < 0 || tmp > UINT32_MAX) {
        return -EINVAL;
    }
    data->nav_data.speed = (uint32_t)tmp;

    /* 航向 */
    if (gnss_parse_dec_to_milli(argv[8], &tmp) < 0 || tmp > 359999 || tmp < 0) {
        return -EINVAL;
    }
    data->nav_data.bearing = (uint32_t)tmp;

    /* 日期 */
    if (gnss_nmea0183_parse_ddmmyy(argv[9], &data->utc) < 0) {
        return -EINVAL;
    }

    return 0;
}

static int parse_gga_fix_quality(const char *str, enum gnss_fix_quality *fix_quality)
{
    /* 单个字符 '0'..'6' */
    if (str[1] != '\0' || str[0] < '0' || '6' < str[0]) {
        return -EINVAL;
    }
    *fix_quality = (enum gnss_fix_quality)(str[0] - '0');
    return 0;
}

static enum gnss_fix_status fix_status_from_fix_quality(enum gnss_fix_quality fix_quality)
{
    enum gnss_fix_status fix_status = GNSS_FIX_STATUS_NO_FIX;

    switch (fix_quality) {
    case GNSS_FIX_QUALITY_GNSS_SPS:
    case GNSS_FIX_QUALITY_GNSS_PPS:
        fix_status = GNSS_FIX_STATUS_GNSS_FIX;
        break;
    case GNSS_FIX_QUALITY_DGNSS:
    case GNSS_FIX_QUALITY_RTK:
    case GNSS_FIX_QUALITY_FLOAT_RTK:
        fix_status = GNSS_FIX_STATUS_DGNSS_FIX;
        break;
    case GNSS_FIX_QUALITY_ESTIMATED:
        fix_status = GNSS_FIX_STATUS_ESTIMATED_FIX;
        break;
    default:
        break;
    }
    return fix_status;
}

int gnss_nmea0183_parse_gga(const char **argv, uint16_t argc, struct gnss_data *data)
{
    int32_t tmp32;
    int64_t tmp64;

    if (argc < 12) {
        return -EINVAL;
    }

    /* 定位质量决定定位状态 */
    if (parse_gga_fix_quality(argv[6], &data->info.fix_quality) < 0) {
        return -EINVAL;
    }
    data->info.fix_status = fix_status_from_fix_quality(data->info.fix_quality);

    /* 未定位：后面的字段是空的 */
    if (data->info.fix_status == GNSS_FIX_STATUS_NO_FIX) {
        return 0;
    }

    if (gnss_parse_atoi(argv[7], 10, &tmp32) < 0 || tmp32 > UINT16_MAX || tmp32 < 0) {
        return -EINVAL;
    }
    data->info.satellites_cnt = (uint16_t)tmp32;

    if (gnss_parse_dec_to_milli(argv[8], &tmp64) < 0 || tmp64 > UINT32_MAX || tmp64 < 0) {
        return -EINVAL;
    }
    data->info.hdop = (uint16_t)tmp64;

    if (gnss_parse_dec_to_milli(argv[9], &tmp64) < 0 || tmp64 > INT32_MAX || tmp64 < INT32_MIN) {
        return -EINVAL;
    }
    data->nav_data.altitude = (int32_t)tmp64;

    if (gnss_parse_dec_to_milli(argv[11], &tmp64) < 0 || tmp64 > INT32_MAX || tmp64 < INT32_MIN) {
        return -EINVAL;
    }
    data->info.geoid_separation = (int32_t)tmp64;

    return 0;
}

/* GSV 包的语句标识第 3 个字符区分星座：GP=GPS、GL=GLONASS、GA=Galileo、GB=北斗、GQ=QZSS */
static int gnss_system_from_gsv_header_args(const char **argv, enum gnss_system *sv_system)
{
    switch (argv[0][2]) {
    case 'A':
        *sv_system = GNSS_SYSTEM_GALILEO;
        break;
    case 'B':
        *sv_system = GNSS_SYSTEM_BEIDOU;
        break;
    case 'P':
        *sv_system = GNSS_SYSTEM_GPS;
        break;
    case 'L':
        *sv_system = GNSS_SYSTEM_GLONASS;
        break;
    case 'Q':
        *sv_system = GNSS_SYSTEM_QZSS;
        break;
    default:
        return -EINVAL;
    }
    return 0;
}

static void align_satellite_with_gnss_system(enum gnss_system sv_system,
                                             struct gnss_satellite *satellite)
{
    switch (sv_system) {
    case GNSS_SYSTEM_GPS:
        if (satellite->prn > GNSS_NMEA0183_GSV_PRN_GPS_RANGE) {
            satellite->system = GNSS_SYSTEM_SBAS;
            satellite->prn += GNSS_NMEA0183_GSV_PRN_SBAS_OFFSET;
            break;
        }
        satellite->system = GNSS_SYSTEM_GPS;
        break;
    case GNSS_SYSTEM_GLONASS:
        satellite->system = GNSS_SYSTEM_GLONASS;
        /* 编号带偏移（64 + 时隙号）时换回时隙号；接收机直接给时隙号的保持原值 */
        if (satellite->prn >= GNSS_NMEA0183_GSV_PRN_GLONASS_OFFSET) {
            satellite->prn -= GNSS_NMEA0183_GSV_PRN_GLONASS_OFFSET;
        }
        break;
    case GNSS_SYSTEM_GALILEO:
        satellite->system = GNSS_SYSTEM_GALILEO;
        break;
    case GNSS_SYSTEM_BEIDOU:
        satellite->system = GNSS_SYSTEM_BEIDOU;
        /* 北斗编号的偏移各接收机不统一：常见 100 或 200 + 卫星号，也有直接给卫星号的。
           卫星号不超过 63，按所在区间减去偏移 */
        if (satellite->prn >= GNSS_NMEA0183_GSV_PRN_BEIDOU_OFFSET * 2) {
            satellite->prn -= GNSS_NMEA0183_GSV_PRN_BEIDOU_OFFSET * 2;
        }
        else if (satellite->prn >= GNSS_NMEA0183_GSV_PRN_BEIDOU_OFFSET) {
            satellite->prn -= GNSS_NMEA0183_GSV_PRN_BEIDOU_OFFSET;
        }
        break;
    case GNSS_SYSTEM_QZSS:
        satellite->system = GNSS_SYSTEM_QZSS;
        break;
    case GNSS_SYSTEM_IRNSS:
    case GNSS_SYSTEM_IMES:
    case GNSS_SYSTEM_SBAS:
        break;
    }
}

static int parse_gsv_svs(struct gnss_satellite *satellites, const char **svs, uint16_t svs_size)
{
    int32_t i32;

    for (uint16_t i = 0; i < svs_size; i++) {
        /* 编号 */
        if (gnss_parse_atoi(svs[i * GNSS_NMEA0183_GSV_SV_ARG_CNT], 10, &i32) < 0 ||
            i32 < 0 || i32 > UINT16_MAX) {
            return -EINVAL;
        }
        satellites[i].prn = (uint8_t)i32;

        /* 仰角 */
        if (gnss_parse_atoi(svs[i * GNSS_NMEA0183_GSV_SV_ARG_CNT + 1], 10, &i32) < 0 ||
            i32 < 0 || i32 > 90) {
            return -EINVAL;
        }
        satellites[i].elevation = (uint8_t)i32;

        /* 方位角 */
        if (gnss_parse_atoi(svs[i * GNSS_NMEA0183_GSV_SV_ARG_CNT + 2], 10, &i32) < 0 ||
            i32 < 0 || i32 > 359) {
            return -EINVAL;
        }
        satellites[i].azimuth = (uint16_t)i32;

        /* 信噪比：空表示尚未跟踪 */
        if (strlen(svs[i * GNSS_NMEA0183_GSV_SV_ARG_CNT + 3]) == 0) {
            satellites[i].snr = 0;
            satellites[i].is_tracked = false;
            continue;
        }
        if (gnss_parse_atoi(svs[i * GNSS_NMEA0183_GSV_SV_ARG_CNT + 3], 10, &i32) < 0 ||
            i32 < 0 || i32 > 99) {
            return -EINVAL;
        }
        satellites[i].snr = (uint8_t)i32;
        satellites[i].is_tracked = true;
    }

    return 0;
}

int gnss_nmea0183_parse_gsv_header(const char **argv, uint16_t argc,
                                   struct gnss_nmea0183_gsv_header *header)
{
    int32_t i32;

    if (argc < 4) {
        return -EINVAL;
    }

    if (gnss_system_from_gsv_header_args(argv, &header->system) < 0) {
        return -EINVAL;
    }

    if (gnss_parse_atoi(argv[1], 10, &i32) < 0 || i32 < 0 || i32 > UINT16_MAX) {
        return -EINVAL;
    }
    header->number_of_messages = (uint16_t)i32;

    if (gnss_parse_atoi(argv[2], 10, &i32) < 0 || i32 < 0 || i32 > UINT16_MAX) {
        return -EINVAL;
    }
    header->message_number = (uint16_t)i32;

    if (gnss_parse_atoi(argv[3], 10, &i32) < 0 || i32 < 0 || i32 > UINT16_MAX) {
        return -EINVAL;
    }
    header->number_of_svs = (uint16_t)i32;
    return 0;
}

int gnss_nmea0183_parse_gsv_svs(const char **argv, uint16_t argc,
                                struct gnss_satellite *satellites, uint16_t size)
{
    const char **sv_args = (const char **)(argv + GNSS_NMEA0183_GSV_HDR_ARG_CNT);
    uint16_t sv_args_size;
    enum gnss_system sv_system;

    /* 不足一颗卫星的字段数：没有卫星 */
    if (argc < 9) {
        return 0;
    }

    /* 字段数按 4 取整即卫星颗数（校验和那一项被整除丢掉） */
    sv_args_size = (argc - GNSS_NMEA0183_GSV_HDR_ARG_CNT) / GNSS_NMEA0183_GSV_SV_ARG_CNT;

    /* 有的接收机把最后一包的空位也填成空字段，去掉 */
    while (sv_args_size > 0 && sv_args[(sv_args_size - 1) * GNSS_NMEA0183_GSV_SV_ARG_CNT][0] == '\0') {
        sv_args_size--;
    }

    if (size < sv_args_size) {
        return -ENOMEM;
    }
    if (parse_gsv_svs(satellites, sv_args, sv_args_size) < 0) {
        return -EINVAL;
    }

    if (gnss_system_from_gsv_header_args(argv, &sv_system) < 0) {
        return -EINVAL;
    }
    for (uint16_t i = 0; i < sv_args_size; i++) {
        align_satellite_with_gnss_system(sv_system, &satellites[i]);
    }

    return (int)sv_args_size;
}

/* ---- 整行语句的切分与分发（对应上游的 gnss_nmea0183_match.c） ---- */

static int hex_value(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

/* GGA 与 RMC 的 UTC 相同才交出：保证一批数据是同一时刻的。UTC 为 0（还没有时间，通常是没有
   定位）时同样交出：上游此时不交，界面就分不清"模组没输出"和"模组在输出但没有定位"。
   GGA 没带时间时（有的模组未定位时把它留空）RMC 一到就交出，不再等两条语句的 UTC 对上：
   这时 RMC 里的时间（见 gnss_nmea0183_parse_rmc）是模组报出的唯一时刻，离线星历要靠它 */
static void publish(nmea0183_t *parser)
{
    if ((parser->gga_utc == parser->rmc_utc || !parser->gga_has_time) && parser->cbs.on_data != NULL) {
        parser->cbs.on_data(&parser->data, parser->cbs.user);
    }
}

static int match_parse_utc(const char **argv, uint32_t *utc)
{
    int64_t i64;

    if (gnss_parse_dec_to_milli(argv[1], &i64) < 0 || i64 < 0 || i64 > UINT32_MAX) {
        return -EINVAL;
    }
    *utc = (uint32_t)i64;
    return 0;
}

static nmea0183_result_t match_gga(nmea0183_t *parser, const char **argv, uint16_t argc)
{
    if (gnss_nmea0183_parse_gga(argv, argc, &parser->data) < 0) {
        return NMEA0183_INVALID;
    }
    /* 定位状态已经写进 data；没有时间就只差对齐，后面带时间的 RMC 到了会交出 */
    parser->gga_has_time = match_parse_utc(argv, &parser->gga_utc) == 0;
    if (!parser->gga_has_time) {
        return NMEA0183_INVALID;
    }
    publish(parser);
    return NMEA0183_PARSED;
}

static nmea0183_result_t match_rmc(nmea0183_t *parser, const char **argv, uint16_t argc)
{
    if (gnss_nmea0183_parse_rmc(argv, argc, &parser->data) < 0 ||
        match_parse_utc(argv, &parser->rmc_utc) < 0) {
        return NMEA0183_INVALID;
    }
    publish(parser);
    return NMEA0183_PARSED;
}

static void reset_gsv(nmea0183_t *parser)
{
    parser->satellites_length = 0;
    parser->gsv_message_number = 1;
}

static nmea0183_result_t match_gsv(nmea0183_t *parser, const char **argv, uint16_t argc)
{
    struct gnss_nmea0183_gsv_header header;
    int ret;

    if (gnss_nmea0183_parse_gsv_header(argv, argc, &header) < 0) {
        return NMEA0183_INVALID;
    }
    if (header.number_of_svs == 0) {
        return NMEA0183_PARSED;
    }

    /* 序号不连续说明中途丢了包：这一组作废，从下一组的第 1 包重新拼 */
    if (header.message_number != parser->gsv_message_number) {
        reset_gsv(parser);
        return NMEA0183_PARSED;
    }
    parser->gsv_message_number++;

    ret = gnss_nmea0183_parse_gsv_svs(argv, argc,
                                      &parser->satellites[parser->satellites_length],
                                      parser->satellites_size - parser->satellites_length);
    if (ret < 0) {
        reset_gsv(parser);
        return ret == -ENOMEM ? NMEA0183_PARSED : NMEA0183_INVALID;
    }
    parser->satellites_length += (uint16_t)ret;

    /* 本组的最后一包到了即一组完整。上游是"颗数凑齐"，但芯与物模组按频点分组发 GSV：同一星座
       每秒发两组（信号编号在末字段），而 NoSv 给的是本系统可见卫星总数，某一频点的一组未必列得
       满这个数——凑不齐就不发布，残留的状态还会让下一组整组作废 */
    if (header.message_number == header.number_of_messages) {
        if (parser->cbs.on_satellites != NULL) {
            parser->cbs.on_satellites(parser->satellites, parser->satellites_length,
                                      parser->cbs.user);
        }
        reset_gsv(parser);
    }
    return NMEA0183_PARSED;
}

void nmea0183_init(nmea0183_t *parser, struct gnss_satellite *satellites, uint16_t satellites_size,
                   const nmea0183_cbs_t *cbs)
{
    memset(parser, 0, sizeof(*parser));
    parser->cbs = *cbs;
    parser->satellites = satellites;
    parser->satellites_size = satellites_size;
    reset_gsv(parser);
}

/* 解析一条已拼好的语句（parser->line，保持原文不动）：在栈上的副本里切分解析并计数，
 * 完成后把原文和结果交给调试回调 */
static void parse_line(nmea0183_t *parser)
{
    char work[NMEA0183_LINE_MAX];
    nmea0183_result_t result;

    memcpy(work, parser->line, (size_t)parser->line_len + 1);
    result = nmea0183_feed(parser, work);
    if (parser->cbs.on_line != NULL) {
        parser->cbs.on_line(parser->line, result, parser->cbs.user);
    }

    switch (result) {
    case NMEA0183_PARSED:
        parser->stats.parsed++;
        break;
    case NMEA0183_IGNORED:
        parser->stats.ignored++;
        break;
    case NMEA0183_BAD_CHECKSUM:
        parser->stats.bad_checksum++;
        break;
    default:
        parser->stats.invalid++;
        break;
    }
}

uint32_t nmea0183_input(nmea0183_t *parser, const uint8_t *data, size_t len)
{
    uint32_t parsed_before = parser->stats.parsed;

    if (parser == NULL || data == NULL) {
        return 0;
    }

    for (size_t i = 0; i < len; i++) {
        uint8_t c = data[i];

        if (c == '$') {
            /* 语句起点：上一条没收完的内容作废 */
            parser->in_line = true;
            parser->line_len = 0;
        }
        if (!parser->in_line) {
            continue;   /* 语句之间的 CR/LF 与噪声 */
        }
        if (c == '\r' || c == '\n') {
            if (parser->line_len > 0) {
                parser->line[parser->line_len] = '\0';
                parse_line(parser);
            }
            parser->in_line = false;
            parser->line_len = 0;
        }
        else if (parser->line_len < NMEA0183_LINE_MAX - 1) {
            parser->line[parser->line_len++] = (char)c;
        }
        else {
            /* 超长：整条丢弃，等下一个 '$' */
            parser->in_line = false;
            parser->line_len = 0;
            parser->stats.too_long++;
        }
    }
    return parser->stats.parsed - parsed_before;
}

void nmea0183_reset(nmea0183_t *parser)
{
    parser->in_line = false;
    parser->line_len = 0;
}

nmea0183_result_t nmea0183_feed(nmea0183_t *parser, char *line)
{
    const char *argv[NMEA0183_ARGV_MAX];
    uint16_t argc = 0;
    uint8_t checksum = 0;
    char *star = NULL;
    char *c;
    size_t id_len;
    int high;
    int low;

    if (parser == NULL || line == NULL || line[0] != '$') {
        return NMEA0183_INVALID;
    }

    /* 校验和：'$' 与 '*' 之间全部字符的异或，跟在 '*' 后的两位十六进制比较 */
    for (c = line + 1; *c != '\0'; c++) {
        if (*c == '*') {
            star = c;
            break;
        }
        checksum ^= (uint8_t)*c;
    }
    high = star != NULL ? hex_value(star[1]) : -1;
    low = high >= 0 ? hex_value(star[2]) : -1;
    if (high < 0 || low < 0) {
        return NMEA0183_INVALID;
    }
    if (high * 16 + low != checksum) {
        return NMEA0183_BAD_CHECKSUM;
    }

    /* 以 ',' 和 '*' 为界就地切分，校验和落在最后一项 */
    argv[argc++] = line;
    for (c = line + 1; ; c++) {
        if (*c == ',' || *c == '*') {
            *c = '\0';
            if (argc < NMEA0183_ARGV_MAX) {
                argv[argc++] = c + 1;
            }
        }
        else if (*c == '\0') {
            break;
        }
    }
    if (argc < 2) {
        return NMEA0183_INVALID;
    }

    /* 只认 "$xxGGA/RMC/GSV"：两位谈话者标识 + 语句类型 */
    id_len = strlen(argv[0]);
    if (id_len != 6) {
        return NMEA0183_IGNORED;
    }
    if (strncmp(&argv[0][3], "GGA", 3) == 0) {
        return match_gga(parser, argv, argc);
    }
    if (strncmp(&argv[0][3], "RMC", 3) == 0) {
        return match_rmc(parser, argv, argc);
    }
    if (strncmp(&argv[0][3], "GSV", 3) == 0) {
        return match_gsv(parser, argv, argc);
    }
    return NMEA0183_IGNORED;
}
