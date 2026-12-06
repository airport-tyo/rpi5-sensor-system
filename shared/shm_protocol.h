#ifndef RPI5_SHM_PROTOCOL_H
#define RPI5_SHM_PROTOCOL_H

#include <stdint.h>

#define RPI5_SHM_PATH "/dev/shm/rpi_sensor_shm"
#define RPI5_SHM_MAGIC 0x52504935u /* "RPI5" */
#define RPI5_SHM_VERSION 1u
#define RPI5_SHM_TOTAL_SIZE 548u

#pragma pack(push, 1)

/* 16 bytes */
typedef struct {
    uint32_t magic;        /* 0..3:   マジックナンバー */
    uint16_t version;      /* 4..5:   プロトコルバージョン */
    uint16_t flags;        /* 6..7:   状態フラグ */
    uint64_t timestamp_us; /* 8..15:  更新タイムスタンプ (us) - ポーリング監視用 */
} ShmHeader;

/* 32 bytes (BME280 計測値) */
typedef struct {
    float temperature_c;   /* 0..3:   温度 [℃] */
    float humidity_rh;     /* 4..7:   湿度 [%RH] */
    float pressure_hpa;    /* 8..11:  気圧 [hPa] */
    uint32_t sample_seq;   /* 12..15: サンプル連番 */
    uint64_t updated_us;   /* 16..23: センサー更新時刻 (us) */
    uint8_t valid;         /* 24:     有効フラグ (1=有効, 0=無効) */
    uint8_t pad[7];        /* 25..31: パディング */
} SensorData;

/* 16 bytes (WS2812B 制御状態) */
typedef struct {
    uint8_t mode;          /* 0:      点灯モード */
    uint8_t brightness;    /* 1:      輝度 (0..255) */
    uint8_t r;             /* 2:      赤 */
    uint8_t g;             /* 3:      緑 */
    uint8_t b;             /* 4:      青 */
    uint8_t led_count;     /* 5:      対象LED数 */
    uint16_t reserved16;   /* 6..7:   予約 */
    uint64_t updated_us;   /* 8..15:  LED状態更新時刻 (us) */
} LedData;

/* 16 bytes (GPIO16 タクトスイッチ状態) */
typedef struct {
    uint8_t pressed;       /* 0:      現在の押下状態 (1=押下中, 0=非押下) */
    uint8_t event_edge;    /* 1:      エッジイベント (1=押下立下り等) */
    uint16_t press_count;  /* 2..3:   押下カウンタ */
    uint32_t reserved32;   /* 4..7:   予約 */
    uint64_t updated_us;   /* 8..15:  スイッチ更新時刻 (us) */
} SwitchData;

/* 合計 548 bytes 固定レイアウト */
typedef struct {
    ShmHeader header;      /* 16 bytes */
    SensorData sensor;     /* 32 bytes */
    LedData led;           /* 16 bytes */
    SwitchData sw;         /* 16 bytes */
    uint8_t reserved[468]; /* 468 bytes (16 + 32 + 16 + 16 + 468 = 548) */
} RpiSensorShm;

#pragma pack(pop)

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(ShmHeader) == 16u, "ShmHeader must be 16 bytes");
_Static_assert(sizeof(SensorData) == 32u, "SensorData must be 32 bytes");
_Static_assert(sizeof(LedData) == 16u, "LedData must be 16 bytes");
_Static_assert(sizeof(SwitchData) == 16u, "SwitchData must be 16 bytes");
_Static_assert(sizeof(RpiSensorShm) == RPI5_SHM_TOTAL_SIZE, "RpiSensorShm must be 548 bytes");
#endif

#endif /* RPI5_SHM_PROTOCOL_H */