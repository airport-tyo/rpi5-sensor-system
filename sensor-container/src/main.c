#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "shm_protocol.h"

/* 共有メモリファイルのパス（3コンテナ間で共通利用） */
#define SHM_PATH "/dev/shm/rpi_sensor_shm"

/* シグナル受信時にメインループを停止するためのフラグ */
static volatile sig_atomic_t g_running = 1;

/* SIGINT / SIGTERM を受け取ったときの終了ハンドラ */
static void on_signal(int sig) {
    (void)sig;
    g_running = 0;
}

/* 現在時刻をミリ秒（UNIXエポック基準）で取得 */
static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

int main(void) {
    /* 共有メモリ構造体が固定548バイトであることをコンパイル時に検証 */
    _Static_assert(sizeof(RpiSensorShm) == 548, "RpiSensorShm must be 548 bytes");

    /* Ctrl+C や Docker 停止時のグレースフルシャットダウンを登録 */
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* 共有メモリ領域を作成（または既存領域を）読み書きモードで開く */
    int fd = open(SHM_PATH, O_CREAT | O_RDWR, 0666);
    if (fd < 0) {
        perror("open shm");
        return 1;
    }

    /* 共有メモリサイズを構造体サイズ（548バイト）に合わせる */
    if (ftruncate(fd, (off_t)sizeof(RpiSensorShm)) != 0) {
        perror("ftruncate shm");
        close(fd);
        return 1;
    }

    /* プロセス空間へ共有メモリをマップ */
    void *addr = mmap(NULL, sizeof(RpiSensorShm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (addr == MAP_FAILED) {
        perror("mmap shm");
        return 1;
    }

    /* ヘッダのマジックナンバーとプロトコルバージョンを初期化 */
    RpiSensorShm *shm = (RpiSensorShm *)addr;
    memset(shm, 0, sizeof(*shm));
    shm->header.magic = 0x52504935u; /* "RPI5" */
    shm->header.version = 1u;

    printf("[sensor] initialized %s (%zu bytes)\n", SHM_PATH, sizeof(*shm));

    uint32_t seq = 0;
    while (g_running) {
        /* 更新シーケンス番号とタイムスタンプを更新 */
        seq++;
        shm->header.seq = seq;
        shm->header.timestamp_ms = now_ms();

        /* TODO: BME280 (0x76) の温湿度・気圧と GPIO16 スイッチ状態の実測値へ置換 */
        shm->sensor.temperature_c = 22.5f;
        shm->sensor.humidity_pct = 48.0f;
        shm->sensor.pressure_hpa = 1013.25f;
        shm->switch_data.pressed = 0;

        printf("[sensor] seq=%u temp=%.2f\n", seq, shm->sensor.temperature_c);
        fflush(stdout);
        sleep(2);
    }

    /* マッピングを解除して終了 */
    munmap(addr, sizeof(RpiSensorShm));
    printf("[sensor] stopped\n");
    return 0;
}