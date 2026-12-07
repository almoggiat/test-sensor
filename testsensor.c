#include <endian.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static int i2c_fd = -1;

static int transfer(struct i2c_msg *messages, unsigned int count)
{
    struct i2c_rdwr_ioctl_data request = { messages, count };
    int result = ioctl(i2c_fd, I2C_RDWR, &request);

    if (result == (int)count)
        return 0;
    if (result >= 0)
        errno = EIO;
    return -1;
}

static int BME280_I2C_bus_read(uint8_t addr, uint8_t reg,
                               uint8_t *data, uint8_t count)
{
    struct i2c_msg messages[] = {
        { .addr = addr, .len = 1, .buf = &reg },
        { .addr = addr, .flags = I2C_M_RD, .len = count, .buf = data }
    };
    return transfer(messages, 2);
}

static int BME280_I2C_bus_write(uint8_t addr, uint8_t reg, uint8_t value)
{
    uint8_t data[] = { reg, value };
    struct i2c_msg message = { .addr = addr, .len = sizeof(data), .buf = data };
    return transfer(&message, 1);
}

static int BME280_delay_msec(uint16_t msec)
{
    struct timespec delay = { msec / 1000, (msec % 1000) * 1000000L };
    int result;

    do {
        result = nanosleep(&delay, &delay);
    } while (result < 0 && errno == EINTR);
    return result;
}

static uint16_t read_le16(const uint8_t *bytes)
{
    uint16_t word;
    memcpy(&word, bytes, sizeof(word));
    return le16toh(word);
}

static uint16_t read_be16(const uint8_t *bytes)
{
    uint16_t word;
    memcpy(&word, bytes, sizeof(word));
    return be16toh(word);
}

static int signed_bits(unsigned int value, unsigned int width)
{
    unsigned int sign = 1u << (width - 1);
    return (value & sign) ? (int)value - (int)(sign * 2u) : (int)value;
}

static int read_measurements(uint8_t addr)
{
    uint8_t id, status;
    uint8_t calib[26], hum_calib[7], data[8];

    if (BME280_I2C_bus_read(addr, 0xD0, &id, 1) < 0)
        return -1;
    if (id != 0x60) {
        fprintf(stderr, "Expected BME280 chip ID 0x60, got 0x%02X\n",
                (unsigned)id);
        return 1;
    }

    if (BME280_I2C_bus_write(addr, 0xF4, 0x00) < 0)
        return -1;
    for (int attempt = 0; ; ++attempt) {
        if (BME280_I2C_bus_read(addr, 0xF3, &status, 1) < 0)
            return -1;
        if ((status & 0x09) == 0)
            break;
        if (attempt == 49) {
            errno = ETIMEDOUT;
            return -1;
        }
        if (BME280_delay_msec(10) < 0)
            return -1;
    }

    if (BME280_I2C_bus_read(addr, 0x88, calib, sizeof(calib)) < 0 ||
        BME280_I2C_bus_read(addr, 0xE1, hum_calib, sizeof(hum_calib)) < 0)
        return -1;

    double t1 = read_le16(calib);
    double t2 = signed_bits(read_le16(calib + 2), 16);
    double t3 = signed_bits(read_le16(calib + 4), 16);
    double p1 = read_le16(calib + 6);
    double p2 = signed_bits(read_le16(calib + 8), 16);
    double p3 = signed_bits(read_le16(calib + 10), 16);
    double p4 = signed_bits(read_le16(calib + 12), 16);
    double p5 = signed_bits(read_le16(calib + 14), 16);
    double p6 = signed_bits(read_le16(calib + 16), 16);
    double p7 = signed_bits(read_le16(calib + 18), 16);
    double p8 = signed_bits(read_le16(calib + 20), 16);
    double p9 = signed_bits(read_le16(calib + 22), 16);

    double h1 = calib[25];
    double h2 = signed_bits(read_le16(hum_calib), 16);
    double h3 = hum_calib[2];
    double h4 = signed_bits((hum_calib[3] << 4) | (hum_calib[4] & 0x0F), 12);
    double h5 = signed_bits((hum_calib[5] << 4) | (hum_calib[4] >> 4), 12);
    double h6 = signed_bits(hum_calib[6], 8);

    if (BME280_I2C_bus_write(addr, 0xF2, 0x01) < 0 ||
        BME280_I2C_bus_write(addr, 0xF4, 0x25) < 0 ||
        BME280_delay_msec(20) < 0 ||
        BME280_I2C_bus_read(addr, 0xF7, data, sizeof(data)) < 0)
        return -1;

    double raw_p = ((uint32_t)read_be16(data) << 4) | (data[2] >> 4);
    double raw_t = ((uint32_t)read_be16(data + 3) << 4) | (data[5] >> 4);
    double raw_h = read_be16(data + 6);
    if (raw_p == 0x80000 || raw_t == 0x80000 || raw_h == 0x8000) {
        fprintf(stderr, "Sensor returned a skipped measurement\n");
        return 1;
    }

    double delta = raw_t / 131072.0 - t1 / 8192.0;
    double fine = (raw_t / 16384.0 - t1 / 1024.0) * t2
                + delta * delta * t3;
    double temperature = fine / 5120.0;

    double a = fine / 2.0 - 64000.0;
    double b = a * a * p6 / 32768.0 + a * p5 * 2.0;
    b = b / 4.0 + p4 * 65536.0;
    a = (p3 * a * a / 524288.0 + p2 * a) / 524288.0;
    a = (1.0 + a / 32768.0) * p1;
    if (a == 0.0) {
        fprintf(stderr, "Invalid pressure calibration\n");
        return 1;
    }
    double pressure = (1048576.0 - raw_p - b / 4096.0) * 6250.0 / a;
    pressure += (p9 * pressure * pressure / 2147483648.0
              + p8 * pressure / 32768.0 + p7) / 16.0;

    double humidity = fine - 76800.0;
    humidity = (raw_h - (h4 * 64.0 + h5 / 16384.0 * humidity))
             * (h2 / 65536.0 * (1.0 + h6 / 67108864.0 * humidity
             * (1.0 + h3 / 67108864.0 * humidity)));
    humidity *= 1.0 - h1 * humidity / 524288.0;
    if (humidity < 0.0)
        humidity = 0.0;
    if (humidity > 100.0)
        humidity = 100.0;

    printf("Chip ID:     0x%02X\n", (unsigned)id);
    printf("Temperature: %.2f C\n", temperature);
    printf("Pressure:    %.2f hPa\n", pressure / 100.0);
    printf("Humidity:    %.2f %%RH\n", humidity);
    return 0;
}

int main(int argc, char **argv)
{
    uint8_t addr = 0x76;

    if (argc > 2 || (argc == 2 && strcmp(argv[1], "0x76") != 0 &&
                     strcmp(argv[1], "0x77") != 0)) {
        fprintf(stderr, "Usage: %s [0x76|0x77]\n", argv[0]);
        return 1;
    }
    if (argc == 2 && strcmp(argv[1], "0x77") == 0)
        addr = 0x77;

    i2c_fd = open("/dev/i2c-1", O_RDWR);
    if (i2c_fd < 0) {
        perror("/dev/i2c-1");
        return 1;
    }

    int result = read_measurements(addr);
    if (result < 0)
        perror("BME280 measurement");
    close(i2c_fd);
    return result == 0 ? 0 : 1;
}
