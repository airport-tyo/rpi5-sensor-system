#ifndef RPI5_SHM_PROTOCOL_H
#define RPI5_SHM_PROTOCOL_H

#include <stdint.h>

/* 共有メモリの識別子（"RPI5"）とプロトコルバージョン */
#define RPI5_SHM_MAGIC   0x52504935u
#define RPI5_SHM_VERSION 1u

/* 共有メモリ先頭ヘッダ（24バイト） */
typedef struct {
    uint32_t magic;        /* マジックナンバー */
    uint32_t version;      /* プロトコルバージョン */
    uint32_t seq;          /* 更新シーケンス番号 */
    uint32_t reserved;     /* アライメント調整用予約領域 */
    uint64_t timestamp_ms; /* 更新時刻（ミリ秒） */
} ShmHeader;

/* BME280 などの計測データ領域（256バイト） */
typedef struct {
    float temperature_c;   /* 温度 [℃] */
    float humidity_pct;    /* 湿度 [%RH] */
    float pressure_hpa;    /* 気圧 [hPa] */
    uint8_t reserved[244]; /* 将来拡張用の予約領域 */
} SensorData;

/* WS2812B 制御状態領域（128バイト） */
typedef struct {
    uint8_t r;             /* 赤輝度 */
    uint8_t g;             /* 緑輝度 */
    uint8_t b;             /* 青輝度 */
    uint8_t mode;          /* 点灯モード */
    uint8_t reserved[124]; /* 将来拡張用の予約領域 */
} LedData;

/* GPIO16 タクトスイッチ状態領域（140バイト） */
typedef struct {
    uint8_t pressed;       /* 押下状態（0: 未押下, 1: 押下） */
    uint8_t reserved[139]; /* 将来拡張用の予約領域 */
} SwitchData;

/* 3コンテナ間で共有する全体構造体（8バイト境界パディング込みで 552バイト） */
typedef struct {
    ShmHeader  header;      /* 24バイト（オフセット 0） */
    SensorData sensor;      /* 256バイト（オフセット 24） */
    LedData    led;         /* 128バイト（オフセット 280） */
    SwitchData switch_data; /* 140バイト（オフセット 408） */
} RpiSensorShm;

/* ビルド時に各構造体および全体サイズを厳密検証 */
_Static_assert(sizeof(ShmHeader) == 24, "ShmHeader must be 24 bytes");
_Static_assert(sizeof(SensorData) == 256, "SensorData must be 256 bytes");
_Static_assert(sizeof(LedData) == 128, "LedData must be 128 bytes");
_Static_assert(sizeof(SwitchData) == 140, "SwitchData must be 140 bytes");
_Static_assert(sizeof(RpiSensorShm) == 552, "RpiSensorShm must be 552 bytes");

#endif /* RPI5_SHM_PROTOCOL_H */