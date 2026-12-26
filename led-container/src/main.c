#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include "shm_protocol.h"

#define SHM_PATH        "/dev/shm/rpi_sensor_shm"
#define SPI_DEV_PATH    "/dev/spidev0.0"
#define SPI_SPEED_HZ    2500000U
#define LED_COUNT       8          /* 接続している WS2812B の数に合わせて変更 */
#define LED_BRIGHTNESS  0.15f      /* 消費電流・眩しさ抑制用の輝度上限 */

static volatile sig_atomic_t g_running = 1;

/* SIGINT / SIGTERM 受信時にループを停止するハンドラ */
static void on_signal(int sig) {
    (void)sig;
    g_running = 0;
}

/* POSIX nanosleep によるミリ秒スリープ */
static void sleep_ms(long ms) {
    struct timespec ts = {
        .tv_sec = ms / 1000,
        .tv_nsec = (ms % 1000) * 1000000L
    };
    while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {
        if (!g_running) {
            break;
        }
    }
}

/* SPI デバイスを WS2812B 送信向けに初期化 */
static int spi_init(int fd) {
    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;
    uint32_t speed = SPI_SPEED_HZ;

    if (ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0) {
        perror("SPI_IOC_WR_MODE");
        return -1;
    }
    if (ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) {
        perror("SPI_IOC_WR_BITS_PER_WORD");
        return -1;
    }
    if (ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
        perror("SPI_IOC_WR_MAX_SPEED_HZ");
        return -1;
    }
    return 0;
}

/* 1 バイト (MSB first) を 4 バイトの SPI 波形データへ変換 */
static void encode_byte_to_spi(uint8_t val, uint8_t *out4) {
    for (int b = 0; b < 4; b++) {
        uint8_t hi_bit = (val & (1U << (7 - (b * 2)))) ? 0xE0U : 0x80U;
        uint8_t lo_bit = (val & (1U << (6 - (b * 2)))) ? 0x0EU : 0x08U;
        out4[b] = (uint8_t)(hi_bit | lo_bit);
    }
}

/* RGB 配列を WS2812B (GRB) へ変換して SPI 送信（末尾にリセット用 0x00 を付与） */
static int ws2812_send(int fd, const uint8_t (*rgb)[3], size_t count) {
    const size_t bytes_per_led = 12; /* 3色 * 4バイト */
    const size_t reset_bytes = 64;    /* 50us 以上の LOW リセット確保 */
    size_t buf_len = count * bytes_per_led + reset_bytes;

    uint8_t *tx = calloc(1, buf_len);
    if (!tx) {
        perror("calloc spi tx");
        return -1;
    }

    for (size_t i = 0; i < count; i++) {
        uint8_t r = (uint8_t)(rgb[i][0] * LED_BRIGHTNESS);
        uint8_t g = (uint8_t)(rgb[i][1] * LED_BRIGHTNESS);
        uint8_t b = (uint8_t)(rgb[i][2] * LED_BRIGHTNESS);

        encode_byte_to_spi(g, &tx[i * bytes_per_led + 0]);
        encode_byte_to_spi(r, &tx[i * bytes_per_led + 4]);
        encode_byte_to_spi(b, &tx[i * bytes_per_led + 8]);
    }

    struct spi_ioc_transfer tr = {
        .tx_buf = (uintptr_t)tx,
        .rx_buf = 0,
        .len = (uint32_t)buf_len,
        .speed_hz = SPI_SPEED_HZ,
        .bits_per_word = 8,
        .delay_usecs = 0
    };

    int ret = ioctl(fd, SPI_IOC_MESSAGE(1), &tr);
    free(tx);
    if (ret < 0) {
        perror("SPI_IOC_MESSAGE");
        return -1;
    }
    return 0;
}

/* 温度とスイッチ状態から LED 色を決定 */
static void compute_color(float temp_c, uint8_t sw_pressed, uint8_t *r, uint8_t *g, uint8_t *b) {
    if (sw_pressed) {
        /* スイッチ押下中は視認性の高い白系アクセント */
        *r = 255;
        *g = 255;
        *b = 255;
        return;
    }

    if (temp_c < 20.0f) {
        *r = 0;   *g = 120; *b = 255; /* 低温: 青系 */
    } else if (temp_c <= 26.0f) {
        *r = 0;   *g = 220; *b = 90;  /* 快適域: 緑系 */
    } else {
        *r = 255; *g = 60;  *b = 0;   /* 高温: オレンジ〜赤系 */
    }
}

int main(void) {
    /* 共有メモリプロトコルサイズ（552 バイト）をビルド時に検証 */
    _Static_assert(sizeof(RpiSensorShm) == 552, "RpiSensorShm must be 552 bytes");

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* 共有メモリが開けるまで待機 */
    int shm_fd = -1;
    while (g_running) {
        shm_fd = open(SHM_PATH, O_RDWR);
        if (shm_fd >= 0) {
            break;
        }
        fprintf(stderr, "[led] waiting for %s...\n", SHM_PATH);
        sleep_ms(500);
    }
    if (!g_running) {
        return 0;
    }

    void *addr = mmap(NULL, sizeof(RpiSensorShm), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (addr == MAP_FAILED) {
        perror("mmap shm");
        return 1;
    }

    RpiSensorShm *shm = (RpiSensorShm *)addr;

    /* SPI バスを初期化 */
    int spi_fd = open(SPI_DEV_PATH, O_RDWR);
    if (spi_fd < 0) {
        perror("open /dev/spidev0.0");
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }
    if (spi_init(spi_fd) != 0) {
        close(spi_fd);
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }

    uint32_t last_seq = 0;
    uint8_t rgb[LED_COUNT][3];
    memset(rgb, 0, sizeof(rgb));

    printf("[led] WS2812B ready (count=%d, spi=%s)\n", LED_COUNT, SPI_DEV_PATH);

    while (g_running) {
        uint32_t seq = __atomic_load_n(&shm->header.seq, __ATOMIC_ACQUIRE);
        if (seq != 0 && seq != last_seq) {
            float temp_c = shm->sensor.temperature_c;
            uint8_t sw_pressed = shm->switch_data.pressed;

            uint32_t seq_after = __atomic_load_n(&shm->header.seq, __ATOMIC_ACQUIRE);
            if (seq == seq_after) {
                last_seq = seq;

                uint8_t r = 0, g = 0, b = 0;
                compute_color(temp_c, sw_pressed, &r, &g, &b);

                for (size_t i = 0; i < LED_COUNT; i++) {
                    rgb[i][0] = r;
                    rgb[i][1] = g;
                    rgb[i][2] = b;
                }

                if (ws2812_send(spi_fd, rgb, LED_COUNT) == 0) {
                    printf("[led] seq=%u temp=%.2fC sw=%u rgb=(%u,%u,%u)\n",
                           seq, temp_c, sw_pressed, r, g, b);
                    fflush(stdout);
                }
            }
        }
        sleep_ms(200);
    }

    /* 終了時は全消灯してクリーンアップ */
    memset(rgb, 0, sizeof(rgb));
    ws2812_send(spi_fd, rgb, LED_COUNT);

    close(spi_fd);
    munmap(addr, sizeof(RpiSensorShm));
    printf("[led] stopped\n");
    return 0;
}
