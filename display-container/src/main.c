#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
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

#define SHM_PATH         "/dev/shm/rpi_sensor_shm"
#define I2C_DEV_PATH     "/dev/i2c-1"
#define SSD1306_ADDR     0x3C
#define SSD1306_WIDTH    128
#define SSD1306_HEIGHT   64
#define SSD1306_PAGES    (SSD1306_HEIGHT / 8)
#define SSD1306_BUF_SIZE (SSD1306_WIDTH * SSD1306_PAGES)

static volatile sig_atomic_t g_running = 1;

/* SIGINT / SIGTERM 受信時に描画ループを終了する */
static void on_signal(int sig) {
    (void)sig;
    g_running = 0;
}

/* ミリ秒単位でスリープする（POSIX nanosleep 使用） */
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

/* SSD1306 へコマンド 1 バイトを送信（コントロールバイト 0x00） */
static int ssd1306_cmd(int fd, uint8_t cmd) {
    uint8_t pkt[2] = { 0x00, cmd };
    if (write(fd, pkt, sizeof(pkt)) != (ssize_t)sizeof(pkt)) {
        perror("ssd1306 cmd");
        return -1;
    }
    return 0;
}

/* SSD1306 初期化シーケンス（128x64 内蔵チャージポンプ有効） */
static int ssd1306_init(int fd) {
    static const uint8_t init_cmds[] = {
        0xAE,       /* 表示 OFF */
        0xD5, 0x80, /* クロック分周比設定 */
        0xA8, 0x3F, /* マルチプレクス比 64 (0x3F) */
        0xD3, 0x00, /* 表示オフセット 0 */
        0x40,       /* 開始行 0 */
        0x8D, 0x14, /* チャージポンプ有効 */
        0x20, 0x00, /* 水平アドレッシングモード */
        0xA1,       /* 左右反転 (SEG remap) */
        0xC8,       /* 上下反転 (COM scan dec) */
        0xDA, 0x12, /* COM ピン構成 */
        0x81, 0x7F, /* コントラスト設定 */
        0xD9, 0xF1, /* プリチャージ期間 */
        0xDB, 0x40, /* VCOMH 脱結合レベル */
        0xA4,       /* RAM 内容を表示に反映 */
        0xA6,       /* 通常表示（反転なし） */
        0xAF        /* 表示 ON */
    };

    for (size_t i = 0; i < sizeof(init_cmds); i++) {
        if (ssd1306_cmd(fd, init_cmds[i]) != 0) {
            return -1;
        }
    }
    return 0;
}

/* 5x7 最小 ASCII グリフ定義（表示に必要な文字を中心に収録） */
typedef struct {
    char ch;
    uint8_t col[5];
} Glyph5x7;

static const uint8_t *find_glyph(char ch) {
    static const Glyph5x7 table[] = {
        { ' ', { 0x00, 0x00, 0x00, 0x00, 0x00 } },
        { '-', { 0x08, 0x08, 0x08, 0x08, 0x08 } },
        { '.', { 0x00, 0x60, 0x60, 0x00, 0x00 } },
        { '/', { 0x20, 0x10, 0x08, 0x04, 0x02 } },
        { ':', { 0x00, 0x36, 0x36, 0x00, 0x00 } },
        { '%', { 0x62, 0x64, 0x08, 0x13, 0x23 } },
        { '0', { 0x3E, 0x51, 0x49, 0x45, 0x3E } },
        { '1', { 0x00, 0x42, 0x7F, 0x40, 0x00 } },
        { '2', { 0x42, 0x61, 0x51, 0x49, 0x46 } },
        { '3', { 0x21, 0x41, 0x45, 0x4B, 0x31 } },
        { '4', { 0x18, 0x14, 0x12, 0x7F, 0x10 } },
        { '5', { 0x27, 0x45, 0x45, 0x45, 0x39 } },
        { '6', { 0x3C, 0x4A, 0x49, 0x49, 0x30 } },
        { '7', { 0x01, 0x71, 0x09, 0x05, 0x03 } },
        { '8', { 0x36, 0x49, 0x49, 0x49, 0x36 } },
        { '9', { 0x06, 0x49, 0x49, 0x29, 0x1E } },
        { 'A', { 0x7E, 0x11, 0x11, 0x11, 0x7E } },
        { 'C', { 0x3E, 0x41, 0x41, 0x41, 0x22 } },
        { 'H', { 0x7F, 0x08, 0x08, 0x08, 0x7F } },
        { 'N', { 0x7F, 0x04, 0x08, 0x10, 0x7F } },
        { 'O', { 0x3E, 0x41, 0x41, 0x41, 0x3E } },
        { 'P', { 0x7F, 0x09, 0x09, 0x09, 0x06 } },
        { 'R', { 0x7F, 0x09, 0x19, 0x29, 0x46 } },
        { 'S', { 0x46, 0x49, 0x49, 0x49, 0x31 } },
        { 'T', { 0x01, 0x01, 0x7F, 0x01, 0x01 } },
        { 'a', { 0x20, 0x54, 0x54, 0x54, 0x78 } },
        { 'e', { 0x38, 0x54, 0x54, 0x54, 0x18 } },
        { 'h', { 0x7F, 0x08, 0x04, 0x04, 0x78 } },
        { 'p', { 0x7C, 0x14, 0x14, 0x14, 0x08 } },
        { 'q', { 0x08, 0x14, 0x14, 0x18, 0x7C } },
    };
    static const uint8_t fallback[5] = { 0x7E, 0x42, 0x42, 0x42, 0x7E };

    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        if (table[i].ch == ch) {
            return table[i].col;
        }
    }
    return fallback;
}

/* フレームバッファへ文字列を描画（1倍角 6px/文字） */
static void fb_draw_text(uint8_t *fb, int x, int y, const char *text) {
    int page = y / 8;
    if (page < 0 || page >= SSD1306_PAGES) {
        return;
    }

    int cursor_x = x;
    for (size_t i = 0; text[i] != '\0'; i++) {
        if (cursor_x + 5 >= SSD1306_WIDTH) {
            break;
        }
        const uint8_t *glyph = find_glyph(text[i]);
        for (int c = 0; c < 5; c++) {
            if (cursor_x + c >= 0) {
                fb[page * SSD1306_WIDTH + cursor_x + c] |= glyph[c];
            }
        }
        cursor_x += 6;
    }
}

/* フレームバッファ全体を SSD1306 へ転送 */
static int ssd1306_flush(int fd, const uint8_t *fb) {
    if (ssd1306_cmd(fd, 0x21) != 0 || ssd1306_cmd(fd, 0x00) != 0 || ssd1306_cmd(fd, 127) != 0) {
        return -1;
    }
    if (ssd1306_cmd(fd, 0x22) != 0 || ssd1306_cmd(fd, 0x00) != 0 || ssd1306_cmd(fd, 7) != 0) {
        return -1;
    }

    /* 16バイト単位で分割送信し、I2C バッファ制約を回避 */
    for (size_t offset = 0; offset < SSD1306_BUF_SIZE; offset += 16) {
        uint8_t pkt[17];
        pkt[0] = 0x40; /* データストリーム指定 */
        memcpy(&pkt[1], &fb[offset], 16);
        if (write(fd, pkt, sizeof(pkt)) != (ssize_t)sizeof(pkt)) {
            perror("ssd1306 flush");
            return -1;
        }
    }
    return 0;
}

int main(void) {
    /* 共有メモリプロトコルサイズ（552バイト）の整合性をコンパイル時に検証 */
    _Static_assert(sizeof(RpiSensorShm) == 552, "RpiSensorShm must be 552 bytes");

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* sensor-container が作成した共有メモリをマッピング */
    int shm_fd = -1;
    while (g_running) {
        shm_fd = open(SHM_PATH, O_RDWR);
        if (shm_fd >= 0) {
            break;
        }
        fprintf(stderr, "[display] waiting for %s...\n", SHM_PATH);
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

    /* I2C バスを開き SSD1306 (0x3C) を初期化 */
    int i2c_fd = open(I2C_DEV_PATH, O_RDWR);
    if (i2c_fd < 0) {
        perror("open /dev/i2c-1");
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }
    if (ioctl(i2c_fd, I2C_SLAVE, SSD1306_ADDR) < 0) {
        perror("ioctl I2C_SLAVE");
        close(i2c_fd);
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }
    if (ssd1306_init(i2c_fd) != 0) {
        fprintf(stderr, "[display] failed to init SSD1306\n");
        close(i2c_fd);
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }

    uint32_t last_seq = 0;
    uint8_t fb[SSD1306_BUF_SIZE];

    printf("[display] SSD1306 (0x3C) ready\n");

    while (g_running) {
        uint32_t seq = __atomic_load_n(&shm->header.seq, __ATOMIC_ACQUIRE);
        if (seq != 0 && seq != last_seq) {
            float temp_c = shm->sensor.temperature_c;
            float hum_pct = shm->sensor.humidity_pct;
            float press_hpa = shm->sensor.pressure_hpa;
            uint8_t sw_pressed = shm->switch_data.pressed;

            /* 変更検知後に再度 seq を確認し、更新中の読み取りを除外 */
            uint32_t seq_after = __atomic_load_n(&shm->header.seq, __ATOMIC_ACQUIRE);
            if (seq == seq_after) {
                last_seq = seq;

                memset(fb, 0, sizeof(fb));
                char line1[32], line2[32], line3[32], line4[32];

                snprintf(line1, sizeof(line1), "SEQ:%u SW:%s", seq, sw_pressed ? "ON" : "OFF");
                snprintf(line2, sizeof(line2), "T:%.2f C", temp_c);
                snprintf(line3, sizeof(line3), "H:%.2f %%", hum_pct);
                snprintf(line4, sizeof(line4), "P:%.1f hPa", press_hpa);

                fb_draw_text(fb, 0, 0,  line1);
                fb_draw_text(fb, 0, 16, line2);
                fb_draw_text(fb, 0, 32, line3);
                fb_draw_text(fb, 0, 48, line4);

                if (ssd1306_flush(i2c_fd, fb) == 0) {
                    printf("[display] updated seq=%u\n", seq);
                    fflush(stdout);
                }
            }
        }
        sleep_ms(200);
    }

    close(i2c_fd);
    munmap(addr, sizeof(RpiSensorShm));
    printf("[display] stopped\n");
    return 0;
}
