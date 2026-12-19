#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>

#include "shm_protocol.h"

/* 共有メモリファイルのパス */
#define SHM_PATH "/dev/shm/rpi_sensor_shm"

/* シグナル受信時にメインループを停止するためのフラグ */
static volatile sig_atomic_t g_running = 1;

/* SIGINT / SIGTERM を受け取ったときの終了ハンドラ */
static void on_signal(int sig) {
    (void)sig;
    g_running = 0;
}

int main(void) {
    /* 共有メモリ構造体が固定548バイトであることをコンパイル時に検証 */
    _Static_assert(sizeof(RpiSensorShm) == 548, "RpiSensorShm must be 548 bytes");

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* sensor-container が共有メモリを作成するまで最大30秒待機 */
    int fd = -1;
    for (int i = 0; i < 30 && g_running; i++) {
        fd = open(SHM_PATH, O_RDWR);
        if (fd >= 0) break;
        sleep(1);
    }
    if (fd < 0) {
        perror("open shm");
        return 1;
    }

    /* LED状態（shm->led）を書き込むため読み書きモードでマップ */
    void *addr = mmap(NULL, sizeof(RpiSensorShm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (addr == MAP_FAILED) {
        perror("mmap shm");
        return 1;
    }

    RpiSensorShm *shm = (RpiSensorShm *)addr;
    uint32_t last_seq = 0;

    printf("[led] attached %s\n", SHM_PATH);
    while (g_running) {
        /* 最新のセンサ更新を検知して LED 色を決定 */
        uint32_t seq = shm->header.seq;
        if (seq != last_seq) {
            last_seq = seq;
            /* TODO: GPIO10 の WS2812B へ RGB 出力を反映 */
            uint8_t r = (shm->sensor.temperature_c >= 25.0f) ? 255 : 0;
            uint8_t g = (shm->sensor.temperature_c < 25.0f) ? 128 : 0;
            uint8_t b = 32;
            shm->led.r = r;
            shm->led.g = g;
            shm->led.b = b;
            printf("[led] seq=%u rgb=(%u,%u,%u) sw=%u\n",
                   seq, r, g, b, (unsigned)shm->switch_data.pressed);
            fflush(stdout);
        }
        /* ポーリング間隔（200ms） */
        usleep(200000);
    }

    munmap(addr, sizeof(RpiSensorShm));
    printf("[led] stopped\n");
    return 0;
}