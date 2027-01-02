#ifndef BENCH_FRAMES_H
#define BENCH_FRAMES_H

/* Body +X forward, +Y left, +Z up. Each row is a signed sensor axis
   (1 X, 2 Y, 3 Z). Defaults assume the fitted chips follow the CAD
   board axes. Verify them independently against the raw telemetry. */
static const int accel_to_body[3] = {3, -1, -2};
static const int gyro_to_body[3] = {3, -1, -2};

/* M1 left, M2 right. Forward signs are bench starting assumptions. */
#define LEFT_ENCODER_SIGN   1
#define RIGHT_ENCODER_SIGN -1
#define LEFT_MOTOR_SIGN     1
#define RIGHT_MOTOR_SIGN    1

#endif
