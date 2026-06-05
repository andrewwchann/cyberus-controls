#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <time.h>
#include <sys/time.h>
#include <linux/i2c-dev.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <stdint.h>

#define I2C_BUS "/dev/i2c-7"
#define ICM20948_ADDR 0x68
#define ACCEL_SCALE 16384.0f

#define REG_BANK_SEL    0x7F
#define PWR_MGMT_1      0x06
#define ACCEL_XOUT_H    0x2D

volatile int running = 1;

void handle_sigint(int sig) { running = 0; }

long get_timestamp_ms() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long)(tv.tv_sec * 1000L + tv.tv_usec / 1000L);
}

char* get_session_filename() {
    static char filename[256];
    char stamp[64];
    const char *base_dir = getenv("IMU_LOG_DIR");
    time_t now = time(NULL);
    struct tm *t = localtime(&now);

    if (!base_dir || base_dir[0] == '\0') {
        base_dir = "/home/cyberus/Andrew/master/imu_data";
    }

    strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", t);
    snprintf(filename, sizeof(filename), "%s/session_%s.csv", base_dir, stamp);
    return filename;
}

void write_reg(int fd, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    write(fd, buf, 2);
}

void read_bytes(int fd, uint8_t reg, uint8_t *buf, int len) {
    write(fd, &reg, 1);
    read(fd, buf, len);
}

int16_t combine(uint8_t h, uint8_t l) {
    return (int16_t)((h << 8) | l);
}

int main() {
    signal(SIGINT, handle_sigint);

    int fd = open(I2C_BUS, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "ERROR: cannot open %s\n", I2C_BUS);
        return 1;
    }

    if (ioctl(fd, I2C_SLAVE, ICM20948_ADDR) < 0) {
        fprintf(stderr, "ERROR: cannot connect to ICM-20948\n");
        return 1;
    }

    write_reg(fd, REG_BANK_SEL, 0x00);
    write_reg(fd, PWR_MGMT_1, 0x01);
    usleep(100000);

    write_reg(fd, REG_BANK_SEL, 0x20);
    write_reg(fd, 0x10, 0x00);
    write_reg(fd, 0x11, 0x00);
    write_reg(fd, 0x14, 0x01);
    write_reg(fd, REG_BANK_SEL, 0x00);

    char *filename = get_session_filename();
    FILE *fp = fopen(filename, "w");
    if (!fp) {
        fprintf(stderr, "ERROR: cannot open file %s\n", filename);
        return 1;
    }

    fprintf(fp, "timestamp_ms,aX_g,aY_g,aZ_g\n");

    long sample_count = 0;
    long start_time = get_timestamp_ms();
    uint8_t buf[6];

    while (running) {
        read_bytes(fd, ACCEL_XOUT_H, buf, 6);

        int16_t ax = combine(buf[0], buf[1]);
        int16_t ay = combine(buf[2], buf[3]);
        int16_t az = combine(buf[4], buf[5]);

        long ts = get_timestamp_ms();

        fprintf(fp, "%ld,%.6f,%.6f,%.6f\n",
            ts,
            ax / ACCEL_SCALE,
            ay / ACCEL_SCALE,
            az / ACCEL_SCALE);

        sample_count++;
    }

    fclose(fp);
    close(fd);

    long elapsed = (get_timestamp_ms() - start_time) / 1000L;
    fprintf(stderr, "\nStopped.\n");
    fprintf(stderr, "Samples collected: %ld\n", sample_count);
    fprintf(stderr, "Elapsed time: %ld seconds\n", elapsed);
    fprintf(stderr, "Average rate: %ld Hz\n", elapsed > 0 ? sample_count / elapsed : 0);
    fprintf(stderr, "Saved to: %s\n", filename);

    return 0;
}