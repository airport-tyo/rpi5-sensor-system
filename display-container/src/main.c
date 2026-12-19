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
        fd = open(SHM_PATH, O_RDONLY);
        if (fd >= 0) break;
        sleep(1);
    }
    if (fd < 0) {
        perror("open shm");
        return 1;
    }

    /* 表示コンテナは読み取り専用で共有メモリをマップ */
    void *addr = mmap(NULL, sizeof(RpiSensorShm), PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (addr == MAP_FAILED) {
        perror("mmap shm");
        return 1;
    }

    const RpiSensorShm *shm = (const RpiSensorShm *)addr;
    uint32_t last_seq = 0;

    printf("[display] attached %s\n", SHM_PATH);
    while (g_running) {
        /* シーケンス番号の変化を検知して新しい計測値のみ処理 */
        uint32_t seq = shm->header.seq;
        if (seq != last_seq) {
            last_seq = seq;
            /* TODO: SSD1306 (0x3c) へ温度・湿度・気圧を描画 */
            printf("[display] seq=%u temp=%.2f hum=%.2f press=%.2f\n",
                   seq,
                   shm->sensor.temperature_c,
                   shm->sensor.humidity_pct,
                   shm->sensor.pressure_hpa);
            fflush(stdout);
        }
        /* ポーリング間隔（200ms） */
        usleep(200000);
    }

    munmap(addr, sizeof(RpiSensorShm));
    printf("[display] stopped\n");
    return 0;
}