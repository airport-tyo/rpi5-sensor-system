#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/gpio.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "shm_protocol.h"

#define SHM_PATH        "/dev/shm/rpi_sensor_shm"
#define I2C_DEV_PATH    "/dev/i2c-1"
#define BME280_ADDR     0x76
#define BME280_REG_ID   0xD0
#define BME280_CHIP_ID  0x60

static volatile sig_atomic_t g_running = 1;

/* SIGINT / SIGTERM 受信時にループを停止するハンドラ */
static void on_signal(int sig) {
    (void)sig;
    g_running = 0;
}

/* 現在時刻をミリ秒単位で取得 */
static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

/* GPIO16 入力ハンドルの初期化（内蔵プルアップ想定・押下時 LOW） */
static int gpio16_open(int *chip_fd_out, int *line_fd_out) {
    static const char *chips[] = { "/dev/gpiochip4", "/dev/gpiochip0" };
    int chip_fd = -1;

    for (size_t i = 0; i < sizeof(chips) / sizeof(chips[0]); i++) {
        chip_fd = open(chips[i], O_RDONLY);
        if (chip_fd >= 0) {
            break;
        }
    }
    if (chip_fd < 0) {
        perror("open gpiochip");
        return -1;
    }

    struct gpiohandle_request req = {0};
    req.lineoffsets[0] = 16;
    req.flags = GPIOHANDLE_REQUEST_INPUT | GPIOHANDLE_REQUEST_BIAS_PULL_UP;
    req.lines = 1;
    snprintf(req.consumer_label, sizeof(req.consumer_label), "rpi5-sensor-sw16");

    if (ioctl(chip_fd, GPIO_GET_LINEHANDLE_IOCTL, &req) < 0) {
        perror("GPIO_GET_LINEHANDLE_IOCTL");
        close(chip_fd);
        return -1;
    }

    *chip_fd_out = chip_fd;
    *line_fd_out = req.fd;
    return 0;
}

/* 現在の押下状態を返す（押下中: 1, 非押下: 0, 失敗時: -1） */
static int gpio16_read_pressed(int line_fd) {
    struct gpiohandle_data data = {0};
    if (ioctl(line_fd, GPIOHANDLE_GET_LINE_VALUES_IOCTL, &data) < 0) {
        perror("GPIOHANDLE_GET_LINE_VALUES_IOCTL");
        return -1;
    }
    /* プルアップ構成のため、論理 0 を押下と判定 */
    return (data.values[0] == 0) ? 1 : 0;
}

/* I2C レジスタへ 1 バイト書き込む */
static int i2c_write_reg(int fd, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    if (write(fd, buf, sizeof(buf)) != (ssize_t)sizeof(buf)) {
        perror("i2c write");
        return -1;
    }
    return 0;
}

/* I2C レジスタから連続 len バイト読み出す */
static int i2c_read_regs(int fd, uint8_t reg, uint8_t *buf, size_t len) {
    if (write(fd, &reg, 1) != 1) {
        perror("i2c set reg");
        return -1;
    }
    size_t total = 0;
    while (total < len) {
        ssize_t n = read(fd, buf + total, len - total);
        if (n <= 0) {
            perror("i2c read");
            return -1;
        }
        total += (size_t)n;
    }
    return 0;
}

/* BME280 補正係数を保持する構造体 */
typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;
    int32_t  t_fine;
} Bme280Calib;

/* キャリブレーション係数の読み出しと強制測定モード設定 */
static int bme280_init(int fd, Bme280Calib *cal) {
    uint8_t chip_id = 0;
    if (i2c_read_regs(fd, BME280_REG_ID, &chip_id, 1) != 0) {
        return -1;
    }
    if (chip_id != BME280_CHIP_ID) {
        fprintf(stderr, "[sensor] unexpected BME280 chip id: 0x%02x\n", chip_id);
        return -1;
    }

    uint8_t calib1[26] = {0};
    uint8_t calib2[7] = {0};
    if (i2c_read_regs(fd, 0x88, calib1, sizeof(calib1)) != 0) {
        return -1;
    }
    if (i2c_read_regs(fd, 0xE1, calib2, sizeof(calib2)) != 0) {
        return -1;
    }

    cal->dig_T1 = (uint16_t)(calib1[0] | (calib1[1] << 8));
    cal->dig_T2 = (int16_t)(calib1[2] | (calib1[3] << 8));
    cal->dig_T3 = (int16_t)(calib1[4] | (calib1[5] << 8));

    cal->dig_P1 = (uint16_t)(calib1[6] | (calib1[7] << 8));
    cal->dig_P2 = (int16_t)(calib1[8] | (calib1[9] << 8));
    cal->dig_P3 = (int16_t)(calib1[10] | (calib1[11] << 8));
    cal->dig_P4 = (int16_t)(calib1[12] | (calib1[13] << 8));
    cal->dig_P5 = (int16_t)(calib1[14] | (calib1[15] << 8));
    cal->dig_P6 = (int16_t)(calib1[16] | (calib1[17] << 8));
    cal->dig_P7 = (int16_t)(calib1[18] | (calib1[19] << 8));
    cal->dig_P8 = (int16_t)(calib1[20] | (calib1[21] << 8));
    cal->dig_P9 = (int16_t)(calib1[22] | (calib1[23] << 8));

    cal->dig_H1 = calib1[25];
    cal->dig_H2 = (int16_t)(calib2[0] | (calib2[1] << 8));
    cal->dig_H3 = calib2[2];
    cal->dig_H4 = (int16_t)((calib2[3] << 4) | (calib2[4] & 0x0F));
    cal->dig_H5 = (int16_t)((calib2[5] << 4) | ((calib2[4] >> 4) & 0x0F));
    cal->dig_H6 = (int8_t)calib2[6];

    /* 湿度オーバーサンプリング x1 */
    if (i2c_write_reg(fd, 0xF2, 0x01) != 0) {
        return -1;
    }
    return 0;
}

/* 1回分の強制測定を実行し、温湿度・気圧（℃ / %RH / hPa）を取得 */
static int bme280_read_once(int fd, Bme280Calib *cal,
                            float *temp_c, float *hum_pct, float *press_hpa) {
    /* osrs_t=x1 (001), osrs_p=x1 (001), mode=forced (01) => 0x25 */
    if (i2c_write_reg(fd, 0xF4, 0x25) != 0) {
        return -1;
    }
    /* 測定完了待ち（約 15ms） */
    usleep(20000);

    uint8_t data[8] = {0};
    if (i2c_read_regs(fd, 0xF7, data, sizeof(data)) != 0) {
        return -1;
    }

    int32_t adc_P = (int32_t)((((uint32_t)data[0]) << 12) | (((uint32_t)data[1]) << 4) | (((uint32_t)data[2]) >> 4));
    int32_t adc_T = (int32_t)((((uint32_t)data[3]) << 12) | (((uint32_t)data[4]) << 4) | (((uint32_t)data[5]) >> 4));
    int32_t adc_H = (int32_t)((((uint32_t)data[6]) << 8) | ((uint32_t)data[7]));

    /* 温度補正（Bosch データシート準拠） */
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)cal->dig_T1 << 1))) * ((int32_t)cal->dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)cal->dig_T1)) * ((adc_T >> 4) - ((int32_t)cal->dig_T1))) >> 12) *
                    ((int32_t)cal->dig_T3)) >> 14;
    cal->t_fine = var1 + var2;
    *temp_c = (float)(((cal->t_fine * 5 + 128) >> 8) / 100.0);

    /* 気圧補正（Pa -> hPa） */
    int64_t p_var1 = ((int64_t)cal->t_fine) - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)cal->dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)cal->dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)cal->dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)cal->dig_P3) >> 8) + ((p_var1 * (int64_t)cal->dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1)) * ((int64_t)cal->dig_P1) >> 33;
    if (p_var1 == 0) {
        *press_hpa = 0.0f;
    } else {
        int64_t p = 1048576 - adc_P;
        p = (((p << 31) - p_var2) * 3125) / p_var1;
        p_var1 = (((int64_t)cal->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
        p_var2 = (((int64_t)cal->dig_P8) * p) >> 19;
        p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)cal->dig_P7) << 4);
        *press_hpa = (float)((p / 256.0) / 100.0);
    }

    /* 湿度補正（%RH） */
    int32_t v_x1_u32r = cal->t_fine - 76800;
    v_x1_u32r = (((((adc_H << 14) - (((int32_t)cal->dig_H4) << 20) - (((int32_t)cal->dig_H5) * v_x1_u32r)) + 16384) >> 15) *
                 (((((((v_x1_u32r * ((int32_t)cal->dig_H6)) >> 10) *
                     (((v_x1_u32r * ((int32_t)cal->dig_H3)) >> 11) + 32768)) >> 10) + 2097152) *
                   ((int32_t)cal->dig_H2) + 8192) >> 14));
    v_x1_u32r = v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * ((int32_t)cal->dig_H1)) >> 4);
    v_x1_u32r = (v_x1_u32r < 0) ? 0 : v_x1_u32r;
    v_x1_u32r = (v_x1_u32r > 419430400) ? 419430400 : v_x1_u32r;
    *hum_pct = (float)((v_x1_u32r >> 12) / 1024.0);

    return 0;
}

int main(void) {
    /* 共有メモリ構造体サイズが直近確認の 552 バイトと一致することを保証 */
    _Static_assert(sizeof(RpiSensorShm) == 552, "RpiSensorShm must be 552 bytes");

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* 共有メモリの作成・初期化 */
    int shm_fd = open(SHM_PATH, O_CREAT | O_RDWR, 0666);
    if (shm_fd < 0) {
        perror("open shm");
        return 1;
    }
    if (ftruncate(shm_fd, (off_t)sizeof(RpiSensorShm)) != 0) {
        perror("ftruncate shm");
        close(shm_fd);
        return 1;
    }
    void *addr = mmap(NULL, sizeof(RpiSensorShm), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (addr == MAP_FAILED) {
        perror("mmap shm");
        return 1;
    }

    RpiSensorShm *shm = (RpiSensorShm *)addr;
    memset(shm, 0, sizeof(*shm));
    shm->header.magic = RPI5_SHM_MAGIC;
    shm->header.version = RPI5_SHM_VERSION;

    /* I2C バスを開き BME280 (0x76) を初期化 */
    int i2c_fd = open(I2C_DEV_PATH, O_RDWR);
    if (i2c_fd < 0) {
        perror("open /dev/i2c-1");
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }
    if (ioctl(i2c_fd, I2C_SLAVE, BME280_ADDR) < 0) {
        perror("ioctl I2C_SLAVE");
        close(i2c_fd);
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }

    Bme280Calib cal;
    memset(&cal, 0, sizeof(cal));
    if (bme280_init(i2c_fd, &cal) != 0) {
        fprintf(stderr, "[sensor] failed to initialize BME280\n");
        close(i2c_fd);
        munmap(addr, sizeof(RpiSensorShm));
        return 1;
    }

    printf("[sensor] BME280 (0x76) ready, shm=%zu bytes\n", sizeof(*shm));

    uint32_t seq = 0;
    while (g_running) {
        float temp_c = 0.0f;
        float hum_pct = 0.0f;
        float press_hpa = 0.0f;

        if (bme280_read_once(i2c_fd, &cal, &temp_c, &hum_pct, &press_hpa) == 0) {
            seq++;
            shm->sensor.temperature_c = temp_c;
            shm->sensor.humidity_pct = hum_pct;
            shm->sensor.pressure_hpa = press_hpa;
            shm->header.timestamp_ms = now_ms();
            /* データ更新完了後に seq を進めて他コンテナへ可視化 */
            __atomic_store_n(&shm->header.seq, seq, __ATOMIC_RELEASE);

            printf("[sensor] seq=%u T=%.2fC H=%.2f%% P=%.2fhPa\n",
                   seq, temp_c, hum_pct, press_hpa);
            fflush(stdout);
        }
        sleep(2);
    }

    close(i2c_fd);
    munmap(addr, sizeof(RpiSensorShm));
    printf("[sensor] stopped\n");
    return 0;
}