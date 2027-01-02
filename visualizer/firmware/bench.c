// FRDM-K64F SRAM-only calibration firmware, launched after an OpenSDA debug reset.
#include <stdint.h>
#include <stddef.h>
#include "attitude.h"
#include "frames.h"
#include "../../Development/K64Probe/quadrature.h"

typedef uint8_t u8;
typedef uint32_t u32;
#define REG(a) (*(volatile u32 *)(a))
#define CY REG(0xe0001004)
#define GPIOC REG(0x400ff090)
#define GPIOB REG(0x400ff050)
#define UART ((volatile u8 *)0x4006a000)
#define CLOCK_HZ 20971520u  // Reset FEI clock, same assumption as K64Probe.
#define MS (CLOCK_HZ / 1000u)
#define BOOT_FLAGS REG(0x20008000)
#define JOG_KEY 0x4a4f4731u
#define MAX_DUTY 30
#define JOG_MS 350u
#define COOLDOWN_MS 250u
#define AXIS_MASK 12u

enum {
    POSE = 1, FRESH = 2, JOG_ENABLED = 4, SHIELD = 8, DRIVE_FAULT = 16,
    UPRIGHT = 32, LEFT_POSITIVE = 64, RIGHT_POSITIVE = 128, ACK_CAPABLE = 256,
};

enum {
    ACCEPTED = 1, STOPPED, DISABLED, INVALID, BUSY, EXPIRED, IMU_FAULT, TILTED, SHIELD_FAULT,
};

typedef struct {
    u32 magic, ms, counts[2], invalid[2], max_gap, imu_errors;
    Quat orientation;
    int16_t raw_accel[3], raw_gyro[3];
    uint16_t flags;
    int8_t applied[2];
    uint16_t reserved, check;
} Telemetry;
_Static_assert(sizeof(Telemetry) == 68 && offsetof(Telemetry, check) == 66,
               "Telemetry layout changed");

typedef struct {
    u32 magic, ms;
    uint16_t id;
    u8 result, reserved;
    uint16_t check;
} Ack;
enum { ACK_BYTES = 14, ACK_QUEUE_SIZE = 4 };
_Static_assert(offsetof(Ack, check) == ACK_BYTES - 2, "Acknowledgement layout changed");

static Telemetry sample;
static Ack acknowledgements[ACK_QUEUE_SIZE];
static unsigned ack_head, ack_count, ack_sent;
static unsigned wheel[2][4];
static u32 last_poll, max_gap, last_accel, last_gyro, last_pose;
static u32 jog_started, stopped, retry_stop, now_ms;
static u32 bias_count;
static Vec bias_sum, bias;
static int jog_enabled, shield_ready, drive_fault, moving;
static int8_t applied[2];
static int uart_ready, tx_remaining, rx_length;
static u8 command[14];
static int command_ready;

static unsigned checksum(const u8 *data, unsigned length) {
    unsigned a = 0, b = 0;
    while (length--) {
        a = (a + *data++) % 255u;
        b = (b + a) % 255u;
    }
    return a | (b << 8);
}

static void poll_inputs(void) {
    u32 now = CY, gap = now - last_poll;
    last_poll = now;
    if (gap > max_gap) max_gap = gap;
    decode(wheel[0], (GPIOC >> 2) & 3);
    decode(wheel[1], (GPIOB >> 2) & 3);
    if (!uart_ready) return;
    u8 status = UART[4];
    if (status & 0x2f) {
        u8 byte = UART[7];
        if (status & 15) {
            rx_length = command_ready = 0;
        } else if ((status & 32) && !command_ready) {
            static const u8 prefix[] = {'J', 'O', 'G'};
            if ((rx_length < 3 && byte != prefix[rx_length])
                || (rx_length == 3 && byte != '1' && byte != '2')) {
                rx_length = byte == 'J' ? 1 : 0;
                command[0] = 'J';
            } else {
                command[rx_length++] = byte;
                command_ready = rx_length == (command[3] == '2' ? 14 : 12);
            }
        }
    }
    if (status & 0x80) {
        if (tx_remaining) {
            UART[7] = ((const u8 *)&sample)[sizeof(sample) - tx_remaining];
            tx_remaining--;
        } else if (ack_count) {
            UART[7] = ((const u8 *)&acknowledgements[ack_head])[ack_sent++];
            if (ack_sent == ACK_BYTES) {
                ack_sent = 0;
                ack_head = (ack_head + 1) % ACK_QUEUE_SIZE;
                ack_count--;
            }
        }
    }
}

#include "../../Development/K64Probe/i2c.h"

static int write_reg(unsigned bus, u8 address, u8 reg, u8 value) {
    return transfer(bus, address, reg, &value, 1, 1);
}

static int read_id(u8 address, u8 reg, u8 expected) {
    u8 value;
    return !transfer(1, address, reg, &value, 1, 0) && value == expected;
}

static int sensors_init(void) {
    return read_id(0x1e, 13, 0xc7) && read_id(0x20, 12, 0xd7)
        && !write_reg(1, 0x1e, 0x2a, 0) && !write_reg(1, 0x1e, 0x0e, 0)
        && !write_reg(1, 0x1e, 0x5b, 0) && !write_reg(1, 0x1e, 0x2a, 0x19)
        && !write_reg(1, 0x20, 0x13, 0) && !write_reg(1, 0x20, 0x0d, 0)
        && !write_reg(1, 0x20, 0x13, 0x0e);
}

static int read_sensor(u8 address, int16_t axes[3], int divisor) {
    u8 data[7];
    if (transfer(1, address, 0, data, sizeof(data), 0)) return -1;
    if (!(data[0] & 8)) return 0;
    for (int i = 0; i < 3; ++i)
        axes[i] = (int16_t)((data[2*i + 1] << 8) | data[2*i + 2]) / divisor;
    return 1;
}

static float axis(const int16_t raw[3], int index, float scale) {
    return index > 0 ? raw[index - 1]*scale : -raw[-index - 1]*scale;
}

static Vec mapped(const int16_t raw[3], const int map[3], float scale) {
    return (Vec){axis(raw, map[0], scale), axis(raw, map[1], scale), axis(raw, map[2], scale)};
}

static int fresh(void) {
    return last_gyro && last_accel && now_ms-last_gyro <= 60 && now_ms-last_accel <= 60;
}

static int upright(void) {
    return bias_count == 100 && body_up(sample.orientation).z > .9063f; // within 25°
}

static void read_imu(int ready) {
    if (!ready) return;
    int a = read_sensor(0x1e, sample.raw_accel, 4);
    int g = read_sensor(0x20, sample.raw_gyro, 1);
    if (a < 0 || g < 0) {
        sample.imu_errors++;
        last_accel = last_gyro = 0;
    }
    if (a > 0) last_accel = now_ms;
    if (g > 0) last_gyro = now_ms;
    if (a < 0 || g <= 0 || !fresh()) return;

    Vec acc = mapped(sample.raw_accel, accel_to_body, 1.f / 4096);
    Vec gyro = mapped(sample.raw_gyro, gyro_to_body, .0625f * .01745329252f);
    if (bias_count < 100) {
        float g2 = norm2(gyro), a2 = norm2(acc);
        if (g2 > .00762f || a2 < .9025f || a2 > 1.1025f) {
            bias_count = 0;
            bias_sum = (Vec){0, 0, 0};
            return;
        }
        bias_sum.x += gyro.x;
        bias_sum.y += gyro.y;
        bias_sum.z += gyro.z;
        if (++bias_count == 100) {
            bias = (Vec){bias_sum.x*.01f, bias_sum.y*.01f, bias_sum.z*.01f};
            sample.orientation = align_up(acc);
        }
    } else {
        u32 elapsed = now_ms - last_pose;
        if (elapsed <= 60) {
            gyro = (Vec){gyro.x-bias.x, gyro.y-bias.y, gyro.z-bias.z};
            sample.orientation = update_pose(sample.orientation, gyro, acc, elapsed*.001f);
        } else {
            // A long outage requires a new stationary calibration.
            bias_count = 0;
            bias_sum = (Vec){0, 0, 0};
        }
    }
    last_pose = now_ms;
}

/* The Adafruit v2 shield's M1 and M2 channel order is PWM, IN1, IN2. */
static const u8 channels[2][3] = {{8, 10, 9}, {13, 11, 12}};

static int pwm(u8 channel, unsigned value) {
    u8 data[4] = {0, value == 4096 ? 0x10 : 0, value & 255,
                  value == 0 ? 0x10 : (value >> 8) & 15};
    return transfer(0, 0x60, 6 + 4*channel, data, 4, 1);
}

static void stop_drive(void) {
    /* Attempt every off write even if another fails. Do not report off
       on a channel whose enable write was not acknowledged. */
    int error = 0;
    for (int i = 0; i < 2; ++i) {
        int result = pwm(channels[i][0], 0);
        if (!result) applied[i] = 0;
        error |= result;
    }
    for (int i = 0; i < 2; ++i) {
        error |= pwm(channels[i][1], 0);
        error |= pwm(channels[i][2], 0);
    }
    moving = 0;
    stopped = retry_stop = now_ms;
    if (error) drive_fault = 1;
}

static void run_jog(unsigned motors, int percent) {
    const int polarity[2] = {LEFT_MOTOR_SIGN, RIGHT_MOTOR_SIGN};
    jog_started = now_ms;
    moving = 1;
    for (int i = 0; i < 2; ++i) {
        if (!(motors & (1u << i))) continue;
        int electrical = percent * polarity[i];
        unsigned duty = (electrical > 0 ? electrical : -electrical) * 4095 / 100;
        applied[i] = percent;  // Retain the request if an enable transaction is ambiguous.
        if (pwm(channels[i][1], electrical > 0 ? 4096 : 0)
            || pwm(channels[i][2], electrical < 0 ? 4096 : 0)
            || pwm(channels[i][0], duty)) {
            drive_fault = 1;
            stop_drive();
            return;
        }
    }
}

static u8 execute_command(unsigned motors, int percent, u32 age) {
    if (!jog_enabled) return DISABLED;
    if (!shield_ready) return SHIELD_FAULT;
    if (!motors && !percent) {
        stop_drive();
        return drive_fault ? SHIELD_FAULT : STOPPED;
    }
    if (motors < 1 || motors > 3 || !percent || percent < -MAX_DUTY || percent > MAX_DUTY)
        return INVALID;
    if (drive_fault) return SHIELD_FAULT;
    if (moving || now_ms-stopped < COOLDOWN_MS) return BUSY;
    if (age > 250) return EXPIRED;
    if (!fresh() || sample.imu_errors || bias_count != 100) return IMU_FAULT;
    if (!upright()) return TILTED;
    run_jog(motors, percent);
    return drive_fault ? SHIELD_FAULT : ACCEPTED;
}

static void service_drive(void) {
    if (jog_enabled && shield_ready &&
        ((moving && (now_ms-jog_started >= JOG_MS || !fresh() || !upright() || sample.imu_errors))
         || (drive_fault && now_ms-retry_stop >= 100))) stop_drive();
    if (!command_ready) return;

    int version2 = command[3] == '2';
    unsigned payload = version2 ? 12 : 10;
    if (checksum(command, payload) == (unsigned)(command[payload] | command[payload + 1]<<8)) {
        u32 stamp = (u32)command[4] | (u32)command[5]<<8 | (u32)command[6]<<16 | (u32)command[7]<<24;
        u8 result = execute_command(command[payload - 2], (int8_t)command[payload - 1], now_ms - stamp);
        if (version2 && ack_count < ACK_QUEUE_SIZE) {
            Ack *ack = &acknowledgements[(ack_head + ack_count) % ACK_QUEUE_SIZE];
            *ack = (Ack){0x324b4341, now_ms, command[8] | command[9]<<8, result, 0, 0}; // "ACK2"
            ack->check = checksum((const u8 *)ack, offsetof(Ack, check));
            ack_count++;
        }
    }
    command_ready = rx_length = 0;
}

static void send_sample(void) {
    if (tx_remaining || ack_count) return;
    sample.ms = now_ms;
    sample.max_gap = max_gap;

    for (int i = 0; i < 2; ++i) {
        sample.counts[i] = wheel[i][1];
        sample.invalid[i] = wheel[i][3];
        sample.applied[i] = applied[i];
    }
    sample.flags = ACK_CAPABLE | (bias_count == 100 ? POSE : 0) | (fresh() ? FRESH : 0)
        | (jog_enabled ? JOG_ENABLED : 0) | (shield_ready ? SHIELD : 0)
        | (drive_fault ? DRIVE_FAULT : 0) | (upright() ? UPRIGHT : 0)
        | (LEFT_ENCODER_SIGN > 0 ? LEFT_POSITIVE : 0)
        | (RIGHT_ENCODER_SIGN > 0 ? RIGHT_POSITIVE : 0);
    sample.check = checksum((const u8 *)&sample, offsetof(Telemetry, check));
    tx_remaining = sizeof(sample);
}

__attribute__((section(".text.start"), used)) void start(void) {
    __asm volatile("cpsid i");
    /* Bench RAM image inherits the reset clock. A reset cannot clear a
       latched PCA9685 output. The fixture must have a physical VM cutoff. */
    volatile uint16_t *wd = (void *)0x40052000;
    wd[7] = 0xc520;
    wd[7] = 0xd928;
    wd[0] = 0x1d2;
    REG(0xe000ed88) |= 0xfu << 20; // Hardware floating point.
    __asm volatile("dsb; isb");
    REG(0xe000edfc) |= 1u<<24;
    REG(0xe0001000) |= 1;
    extern u32 __bss_start__, __bss_end__;
    for (volatile u32 *p = &__bss_start__; p < &__bss_end__; ++p) *p = 0;
    sample.magic = 0x31484342; // "BCH1"
    sample.orientation.w = 1;
    jog_enabled = BOOT_FLAGS == JOG_KEY;
    REG(0x40048038) |= (1u<<10) | (1u<<11) | (1u<<13);
    REG(0x40048034) |= (3u<<6) | (1u<<10);
    REG(0x4004d060) = REG(0x4004d064) = 0x520;
    REG(0x4004b028) = REG(0x4004b02c) = 0x223;
    REG(0x400ff094) &= ~AXIS_MASK;
    REG(0x400ff054) &= ~AXIS_MASK;
    REG(0x4004b008) = REG(0x4004b00c) = 0x100;
    REG(0x4004a008) = REG(0x4004a00c) = 0x100;
    REG(0x4004a040) = REG(0x4004a044) = 0x300; // PTB16/17 ALT3
    UART[3] = 0;
    UART[0] = 0;
    UART[1] = 11; // 20.971 MHz / (16 * 11.375) ≈115200
    UART[2] = 0;
    UART[10] = 12; // C4 BRFA, units of 1/32
    UART[3] = 12;
    uart_ready = 1;
    for (unsigned bus = 0; bus < 2; ++bus) {
        C = 0; I[1] = 0x16; S = 0x12; C = 0x80;
    }
    wheel[0][0] = (GPIOC>>2)&3;
    wheel[1][0] = (GPIOB>>2)&3;
    last_poll = CY;
    if (jog_enabled) {
        // Clear output enables before changing the oscillator prescale.
        if (!write_reg(0, 0x60, 0, 0x21)) {
            stop_drive();
            shield_ready = 1;
            if (write_reg(0, 0x60, 0, 0x31) || write_reg(0, 0x60, 0xfe, 3)
                || write_reg(0, 0x60, 0, 0x21)) drive_fault = 1;
        } else {
            drive_fault = 1;
        }
    }
    u32 clock = CY;
    while (CY-clock < 200*MS) poll_inputs();
    int imu_ready = sensors_init();
    if (!imu_ready) sample.imu_errors++;
    u32 next_imu = 0, next_sample = 0;
    for (;;) {
        poll_inputs();
        while (CY-clock >= MS) {
            clock += MS;
            now_ms++;
        }
        service_drive();
        if ((int32_t)(now_ms-next_imu) >= 0 && !tx_remaining) {
            next_imu = now_ms + 8; // Poll faster than the independent 100 Hz sensors.
            read_imu(imu_ready);
        }
        if ((int32_t)(now_ms-next_sample) >= 0) {
            next_sample = now_ms + 20;
            send_sample();
        }
    }
}
