#include <Arduino.h>

#include "Motor.h"
#include "AutoMode.h"
#include "EncoderHW.h"

// ========================================================
// MOTOR PIN
// ========================================================

#define L_IN1 32
#define L_IN2 33
#define L_PWM 27

#define R_IN1 25
#define R_IN2 26
#define R_PWM 14

#define CH_L 0
#define CH_R 1

// ========================================================
// ENCODER PIN
// ========================================================

#define ENC_L 34
#define ENC_R 35

// ========================================================
// MOTOR
// ========================================================

Motor motor(
    L_IN1,
    L_IN2,
    L_PWM,

    R_IN1,
    R_IN2,
    R_PWM,

    CH_L,
    CH_R
);

// ========================================================
// AUTO MODE
// ========================================================

/*
 * Dùng cổng USB Serial của ESP32 để:
 *
 * Raspberry Pi gửi:
 * CMD,left,right
 *
 * ESP32 gửi:
 * RUN
 * ENC,left,right
 *
 * Không được in thêm log debug lên Serial vì sẽ trộn
 * với dữ liệu UART gửi về Raspberry Pi.
 */
AutoMode autoMode(
    Serial,
    0,
    0
);

// ========================================================
// ENCODER
// ========================================================

EncoderHW leftEncoder(
    PCNT_UNIT_0,
    ENC_L
);

EncoderHW rightEncoder(
    PCNT_UNIT_1,
    ENC_R
);

// ========================================================
// SETUP
// ========================================================

void setup() {

    // ====================================================
    // UART BUFFER
    // ====================================================

    /*
     * Phải cấu hình buffer trước Serial.begin().
     */
    Serial.setRxBufferSize(512);
    Serial.setTxBufferSize(256);

    Serial.begin(115200);

    // ====================================================
    // MOTOR
    // ====================================================

    motor.begin();

    /*
     * Bảo đảm động cơ dừng khi vừa khởi động.
     */
    motor.set(0, 0);

    // ====================================================
    // ENCODER
    // ====================================================

    leftEncoder.begin();
    rightEncoder.begin();

    // ====================================================
    // AUTO MODE
    // ====================================================

    autoMode.setEncoder(
        &leftEncoder,
        &rightEncoder
    );

    /*
     * Khởi động trực tiếp vào AUTO.
     * Không cần chuyển chế độ.
     */
    autoMode.begin();
}

// ========================================================
// LOOP
// ========================================================

void loop() {

    // ====================================================
    // UPDATE ENCODER
    // ====================================================

    leftEncoder.update();
    rightEncoder.update();

    // ====================================================
    // AUTO MODE
    // ====================================================

    /*
     * Nhận CMD từ Raspberry Pi.
     * Gửi ENC về Raspberry Pi.
     * Kiểm tra timeout UART.
     */
    autoMode.run();

    // ====================================================
    // GET AUTO COMMAND
    // ====================================================

    int leftCmd =
        autoMode.getLeftCmd();

    int rightCmd =
        autoMode.getRightCmd();

    // ====================================================
    // OUTPUT MOTOR
    // ====================================================

    motor.set(
        leftCmd,
        rightCmd
    );
}