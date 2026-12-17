#pragma once
#include <stdint.h>

// ============================================================
// Wybór wariantu płytki
// Dokładnie jeden wariant ma być aktywny
// ============================================================

//#define BOARD_VARIANT_NECK
#define BOARD_VARIANT_EYE


// ============================================================
// Bypass kontrolera, do testów. Załącza bezpośrednie przekazywanie celów do wyjść, bez żadnej logiki sterowania.
// ============================================================

//#define CONTROL_BYPASS

// ============================================================
// Dezaktywacja serwomechanizmu PCA9685. 
// Wyłancza obsługę jej tasków i pozwala na testowanie reszty systemu bez tej części hardware'u.
// ============================================================

#define ENABLE_PCA9685_SERVO


#if defined(BOARD_VARIANT_NECK) && defined(BOARD_VARIANT_EYE)
#error "Wybierz tylko jeden wariant: BOARD_VARIANT_NECK albo BOARD_VARIANT_EYE"
#endif

#if !defined(BOARD_VARIANT_NECK) && !defined(BOARD_VARIANT_EYE)
#error "Musisz zdefiniować wariant: BOARD_VARIANT_NECK albo BOARD_VARIANT_EYE"
#endif


constexpr int APP_CONTROL_AXIS_COUNT = 8;
constexpr int APP_ENCODER_COUNT      = 6;
constexpr int APP_ANALOG_COUNT       = 2;
constexpr int APP_LED_COUNT          = 4;
constexpr int APP_SERVO_COUNT        = 8;
constexpr double APP_CONTROL_DT      = 0.02; // 20ms
constexpr uint32_t TLC_UPDATE_PERIOD_MS = 40;
// After a latched error the controller outputs are zeroed first; the PCA (relay)
// is reset once the TLC has written zero outputs, i.e. after two TLC periods.
constexpr uint32_t ERROR_RELAY_OFF_DELAY_MS = 2 * TLC_UPDATE_PERIOD_MS;

// ============================================================
// Safety checks on the ESP (the PC checks the same; keep consistent with
// esp_safety.hpp limit()/jumpFactor() and max_speed in config.csv on the PC).
// ============================================================
constexpr uint32_t COMM_TIMEOUT_MS  = 500;   // no valid frame for longer: communication error
constexpr uint32_t WARNING_HOLD_MS  = 1000;  // a transient warning stays visible this long
constexpr double   JUMP_MIN_DT_S    = 0.05;  // dt floor for jump limits (PC cycle jitter)
constexpr double   POSITION_JUMP_FACTOR = 10.0; // encoder reading jump: factor x max speed

enum class AxisMode { Rigid, Cable };




// ============================================================
// Identyfikacja wariantu
// ============================================================

#if defined(BOARD_VARIANT_NECK)
    #define BOARD_NAME "NECK"
#elif defined(BOARD_VARIANT_EYE)
    #define BOARD_NAME "EYE"
#endif

// ============================================================
// I2C / PCA9685
// ============================================================

#define PIN_I2C_SDA 4
#define PIN_I2C_SCL 16

#define PCA9685_I2C_ADDR 0x40
#define PCA9685_SERVO_FREQ_HZ 50

#define PCA9685_SERVO_MIN_US 600
#define PCA9685_SERVO_MAX_US 2400


// ============================================================
// SPI
// ============================================================

#define PIN_SPI_MOSI 23
#define PIN_SPI_MISO 19
#define PIN_SPI_SCLK 18
#define PIN_SPI_CS    5

// ============================================================
// TLC5947
// ============================================================

#define PIN_TLC_SIN    1
#define PIN_TLC_XLAT   3
#define PIN_TLC_SCLK  17
//#define PIN_TLC_OE    16 // PORZUCONE, TRZA BYŁO PRZEROBIĆ HARDWARE, ŻEBY TO MIEĆ PINY POD I2C

// ============================================================
// Encoders
// ============================================================

#if defined(BOARD_VARIANT_NECK)

    #define PIN_ENC_1_A 34
    #define PIN_ENC_1_B 35

    #define PIN_ENC_2_A 32
    #define PIN_ENC_2_B 33

    #define PIN_ENC_3_A 25
    #define PIN_ENC_3_B 26

    #define PIN_ENC_4_A 27
    #define PIN_ENC_4_B 14

    #define PIN_ENC_5_A 12
    #define PIN_ENC_5_B 13

    #define PIN_ENC_6_A 22
    #define PIN_ENC_6_B 21

#elif defined(BOARD_VARIANT_EYE)

    #define PIN_ENC_1_B 12
    #define PIN_ENC_1_A 13

    #define PIN_ENC_2_B 27
    #define PIN_ENC_2_A 14

    #define PIN_ENC_3_B 25
    #define PIN_ENC_3_A 26

    #define PIN_ENC_4_B 32
    #define PIN_ENC_4_A 33

    #define PIN_ENC_5_B 34
    #define PIN_ENC_5_A 35

    #define PIN_ENC_6_B 22
    #define PIN_ENC_6_A 21

#endif



// ============================================================
// Rozmiary logiczne
// ============================================================

constexpr int SERVO_COUNT   = 8;
constexpr int MOTOR_COUNT   = 8;
constexpr int ENCODER_COUNT = 6;
constexpr int ANALOG_COUNT  = 2;
constexpr int FLAGS_COUNT   = 8;
constexpr int LED_COUNT     = 4;

constexpr int TLC_TOTAL_CHANNELS  = 24;
constexpr int TLC_SERVO_COUNT     = 8;
constexpr int TLC_MOTOR_AB_ROWS   = 2;

// ============================================================
// Mapowanie fizycznych kanałów TLC
//
// kanały 0..3   -> LED (EYE) albo motory 6,7 (NECK)
// kanały 4..11  -> serwa 0..7
// kanały 12..23 -> motory 0..5
//
// Tabele poniżej są źródłem prawdy.
// Kod ma korzystać z nich, a nie liczyć kanałów z palca.
// ============================================================

// servo i -> fizyczny kanał TLC
constexpr int TLC_CH_SERVO[SERVO_COUNT] = {
    4, 5, 6, 7, 8, 9, 10, 11
};

// [0][i] = kanał A silnika i
// [1][i] = kanał B silnika i
constexpr int TLC_CH_MOTOR[TLC_MOTOR_AB_ROWS][MOTOR_COUNT] = {
    // A
    { 12, 14, 16, 18, 20, 22, 0, 2 },
    // B
    { 13, 15, 17, 19, 21, 23, 1, 3 }
};

// led i -> fizyczny kanał TLC
constexpr int TLC_CH_LED[LED_COUNT] = {
    0, 1, 2, 3
};

// ============================================================
// Wariantowe właściwości wyjść
// ============================================================

#if defined(BOARD_VARIANT_NECK)

#define BOARD_HAS_LED_OUTPUTS 0
#define BOARD_USES_LAST4_FOR_MOTORS 1
#define BOARD_ACTIVE_MOTOR_COUNT 8
#define BOARD_ACTIVE_LED_COUNT 0

constexpr float ANALOG_ANGLE_OFFSET[ANALOG_COUNT] = {
    90.0f, 90.0f
};

// Safety limits: cables 0-5 [mm], jaw pitch 6-7 [deg from 90].
constexpr float AXIS_COMMAND_LIMIT[MOTOR_COUNT] = {
    200.0f, 200.0f, 200.0f, 200.0f, 200.0f, 200.0f, 90.0f, 90.0f
};
constexpr float AXIS_MAX_SPEED[MOTOR_COUNT] = {        // units / s
    10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f, 10.0f
};
constexpr float AXIS_JUMP_FACTOR[MOTOR_COUNT] = {      // command jump: factor x max speed
    3.0f, 3.0f, 3.0f, 3.0f, 3.0f, 3.0f, 100.0f, 100.0f
};

constexpr float ANALOG_ANGLE_SCALE[ANALOG_COUNT] = {
    180.0f / 3.3f,
    180.0f / 3.3f
};

constexpr bool invert_encoder_array[ENCODER_COUNT] = {
    false, false, false, false, false, false
};

constexpr int motor_direction_array[MOTOR_COUNT] = {
    -1, -1, -1, -1, -1, -1, -1, -1
};

constexpr float PI_OUTPUT_MAX_DUTYCYCLE[MOTOR_COUNT] = {
    4095.0f, 4095.0f, 4095.0f, 4095.0f,
    4095.0f, 4095.0f, 512.0f, 512.0f
};

constexpr float PI_OUTPUT_MIN_DUTYCYCLE[MOTOR_COUNT] = {
    -4095.0f, -4095.0f, -4095.0f, -4095.0f,
    -4095.0f, -4095.0f, -512.0f, -512.0f
};

static double g_pi_kp[MOTOR_COUNT] = {
    35.0, 35.0, 35.0, 35.0,
    35.0, 35.0, 22.50, 22.50
};

static double g_pi_ki[MOTOR_COUNT] = {
    35.0, 35.0, 35.0, 35.0,
    35.0, 35.0, 10.0, 10.0
};

constexpr double HYSTERESIS[MOTOR_COUNT] = {
    1.0, 1.0, 1.0, 1.0,
    1.0, 1.0, 2.0, 2.0
};
constexpr double DEAD_ZONE[MOTOR_COUNT] = {
    700.0, 700.0, 700.0, 700.0,
    700.0, 700.0, 200.0, 200.0
};

constexpr AxisMode AXIS_MODE[MOTOR_COUNT] = {
    AxisMode::Cable, AxisMode::Cable, AxisMode::Cable,
    AxisMode::Cable, AxisMode::Cable, AxisMode::Cable,
    AxisMode::Rigid, AxisMode::Rigid
};

#elif defined(BOARD_VARIANT_EYE)

#define BOARD_HAS_LED_OUTPUTS 1
#define BOARD_USES_LAST4_FOR_MOTORS 0
#define BOARD_ACTIVE_MOTOR_COUNT 6
#define BOARD_ACTIVE_LED_COUNT 4

constexpr float ANALOG_ANGLE_OFFSET[ANALOG_COUNT] = {
    0.0f, 0.0f
};

// Safety limits, motors as labelled on the cables: 1 left horizontal, 2 left vertical,
// 3 right horizontal, 4 right vertical, 5 right jaw slide, 6 left jaw slide, 7-8 unused.
constexpr float AXIS_COMMAND_LIMIT[MOTOR_COUNT] = {
    25.0f, 60.0f, 25.0f, 60.0f, 25.0f, 25.0f, 0.0f, 0.0f   // 2, 4: +/-60 deg of the ring
};
constexpr float AXIS_MAX_SPEED[MOTOR_COUNT] = {        // units / s
    15.0f, 10.0f, 15.0f, 10.0f, 15.0f, 15.0f, 10.0f, 10.0f
};
constexpr float AXIS_JUMP_FACTOR[MOTOR_COUNT] = {      // command jump: factor x max speed
    3.0f, 3.0f, 3.0f, 3.0f, 3.0f, 3.0f, 3.0f, 3.0f
};

constexpr float ANALOG_ANGLE_SCALE[ANALOG_COUNT] = {
    180.0f / 3.3f,
    180.0f / 3.3f
};

constexpr bool invert_encoder_array[ENCODER_COUNT] = {
    false, false, false, false, false, false
};

constexpr int motor_direction_array[MOTOR_COUNT] = {
    1, 1, 1, 1, 1, 1, 1, 1
};

constexpr float PI_OUTPUT_MAX_DUTYCYCLE[MOTOR_COUNT] = {
    4095.0f, 4095.0f, 4095.0f, 4095.0f,
    4095.0f, 4095.0f, 4095.0f, 4095.0f
};

constexpr float PI_OUTPUT_MIN_DUTYCYCLE[MOTOR_COUNT] = {
    -4095.0f, -4095.0f, -4095.0f, -4095.0f,
    -4095.0f, -4095.0f, -4095.0f, -4095.0f
};


static double g_pi_kp[MOTOR_COUNT] = {
    30.0, 30.0, 30.0, 30.0,
    75.0, 75.0, 20.0, 20.0
};

static double g_pi_ki[MOTOR_COUNT] = {
    30.0, 30.0, 30.0, 30.0,
    75.0, 75.0, 20.0, 20.0
};

constexpr double HYSTERESIS[MOTOR_COUNT] = {
    0.05, 0.5, 0.05, 0.5,
    0.05, 0.05, 0.1, 0.1
};
constexpr double DEAD_ZONE[MOTOR_COUNT] = {
    1200.0, 1200.0, 1200.0, 1200.0,
    1200.0, 1200.0, 600.0, 600.0
};

constexpr AxisMode AXIS_MODE[MOTOR_COUNT] = {
    AxisMode::Rigid, AxisMode::Rigid, AxisMode::Rigid,
    AxisMode::Rigid, AxisMode::Rigid, AxisMode::Rigid,
    AxisMode::Rigid, AxisMode::Rigid
};

#endif

// ============================================================
// Pomocnicze makra / inline helpery
// ============================================================

#define TLC_MOTOR_CH_A(motor_idx) (TLC_CH_MOTOR[0][(motor_idx)])
#define TLC_MOTOR_CH_B(motor_idx) (TLC_CH_MOTOR[1][(motor_idx)])
#define TLC_SERVO_CH(servo_idx)   (TLC_CH_SERVO[(servo_idx)])
#define TLC_LED_CH(led_idx)       (TLC_CH_LED[(led_idx)])


// ============================================================
// Encoder scaling
// ============================================================

// ============================================================

#if defined(BOARD_VARIANT_EYE)

// Motors 2 and 4 (vertical): Pimoroni MMME encoder, 6-pole disc -> 12 counts/rev (x4).
constexpr float ENCODER_COUNTS_PER_MOTOR_REV[MOTOR_COUNT] = {
    28.0f, 12.0f, 28.0f,
    12.0f, 28.0f, 28.0f
};

// Vertical eye axes (motors 2 and 4): gearbox 118:1, then pinion 12T -> ring 144T (12:1).
// Units = degrees of the ring. All other motors unchanged.
constexpr float EYE_V_RATIO = 118.0f * (144.0f / 12.0f) / 360.0f;
constexpr float MOTOR_GEAR_RATIO[MOTOR_COUNT] = {
    118.0f / 2.0f,   // 1 left horizontal
    EYE_V_RATIO,     // 2 left vertical
    118.0f / 2.0f,   // 3 right horizontal
    EYE_V_RATIO,     // 4 right vertical
    118.0f / 2.0f,   // 5 right jaw slide
    118.0f / 2.0f    // 6 left jaw slide
};

constexpr float SERVO_OFFSET[SERVO_COUNT] = {
    90.0f, 90.0f, 90.0f, 90.0f,
    90.0f, 90.0f, 90.0f, 90.0f
};

#elif defined(BOARD_VARIANT_NECK)

constexpr float ENCODER_COUNTS_PER_MOTOR_REV[MOTOR_COUNT] = {
    44.0f, 44.0f, 44.0f, 44.0f,
    44.0f, 44.0f, 44.0f, 44.0f
};

constexpr float MOTOR_GEAR_RATIO[MOTOR_COUNT] = {
    161.0f / (2* 6.8f * 3.14f),
    161.0f / (2* 6.8f * 3.14f),
    161.0f / (2* 6.8f * 3.14f),
    161.0f / (2* 6.8f * 3.14f),
    161.0f / (2* 6.8f * 3.14f),
    161.0f / (2* 6.8f * 3.14f),
    161.0f / (2* 6.8f * 3.14f),
    161.0f / (2* 6.8f * 3.14f)
};

constexpr float SERVO_OFFSET[SERVO_COUNT] = {
    90.0f, 90.0f, 90.0f, 90.0f,
    90.0f, 90.0f, 90.0f, 90.0f
};

#endif


static inline float encoder_units_per_pulse(int i)
{
    return 1.0f /
           (ENCODER_COUNTS_PER_MOTOR_REV[i] * MOTOR_GEAR_RATIO[i]);
}


// ============================================================
//  Adres przekaźnika dla wariantu płytki EYE i NECK
// ============================================================

#if defined(BOARD_VARIANT_EYE)
#define PCA9685_RELAY_CHANNEL 15
#define PCA9685_SENTINEL_CHANNEL 0    // unused channel, must stay full OFF
#elif defined(BOARD_VARIANT_NECK)
#define PCA9685_RELAY_CHANNEL 0
#define PCA9685_SENTINEL_CHANNEL 15   // unused channel, must stay full OFF
#endif

// Periodic PCA register check (latch-up detection), in PCA task cycles of 20 ms.
constexpr int PCA_CHECK_PERIOD_CYCLES = 5;

// ============================================================
// Szablon dokumentacyjny
// ============================================================

/*

============================================================
DOKUMENTACJA MAPOWANIA KANAŁÓW / PAKIETU SPI
============================================================

Wariant płytki:
- NECK / EYE

-------------------------
SERWA (SPI RX only)
-------------------------
servo_cmd[0]  -> nazwa napędu: __________________
servo_cmd[1]  -> nazwa napędu: __________________
servo_cmd[2]  -> nazwa napędu: __________________
servo_cmd[3]  -> nazwa napędu: __________________
servo_cmd[4]  -> nazwa napędu: __________________
servo_cmd[5]  -> nazwa napędu: __________________
servo_cmd[6]  -> nazwa napędu: __________________
servo_cmd[7]  -> nazwa napędu: __________________

Uwaga:
- serwa są tylko w pakiecie przychodzącym
- nie mają odpowiadającej pozycji w pakiecie wychodzącym

-------------------------
SILNIKI LOGICZNE (SPI RX)
-------------------------
motor_cmd[0]  -> nazwa napędu: __________________
motor_cmd[1]  -> nazwa napędu: __________________
motor_cmd[2]  -> nazwa napędu: __________________
motor_cmd[3]  -> nazwa napędu: __________________
motor_cmd[4]  -> nazwa napędu: __________________
motor_cmd[5]  -> nazwa napędu: __________________
motor_cmd[6]  -> nazwa napędu: __________________
motor_cmd[7]  -> nazwa napędu: __________________

-------------------------
LED (SPI RX only)
-------------------------
led_cmd[0] -> __________________
led_cmd[1] -> __________________
led_cmd[2] -> __________________
led_cmd[3] -> __________________

-------------------------
POMIARY WYCHODZĄCE (SPI TX)
-------------------------
encoder_pos[0] -> nazwa pomiaru: __________________
encoder_pos[1] -> nazwa pomiaru: __________________
encoder_pos[2] -> nazwa pomiaru: __________________
encoder_pos[3] -> nazwa pomiaru: __________________
encoder_pos[4] -> nazwa pomiaru: __________________
encoder_pos[5] -> nazwa pomiaru: __________________

analog_angle[0] -> nazwa pomiaru: _________________
analog_angle[1] -> nazwa pomiaru: _________________

-------------------------
FLAGS / bajty pomocnicze
-------------------------
flags_in[0]  -> __________________________________
flags_in[1]  -> __________________________________
flags_in[2]  -> __________________________________
flags_in[3]  -> __________________________________
flags_in[4]  -> __________________________________
flags_in[5]  -> __________________________________
flags_in[6]  -> __________________________________
flags_in[7]  -> __________________________________

flags_out[0] -> __________________________________
flags_out[1] -> __________________________________
flags_out[2] -> __________________________________
flags_out[3] -> __________________________________
flags_out[4] -> __________________________________
flags_out[5] -> __________________________________
flags_out[6] -> __________________________________
flags_out[7] -> __________________________________

-------------------------
MAPOWANIE TLC
-------------------------

Kanały motorów TLC:
TLC_CH_MOTOR[A][0] -> __________________
TLC_CH_MOTOR[B][0] -> __________________
TLC_CH_MOTOR[A][1] -> __________________
TLC_CH_MOTOR[B][1] -> __________________
TLC_CH_MOTOR[A][2] -> __________________
TLC_CH_MOTOR[B][2] -> __________________
TLC_CH_MOTOR[A][3] -> __________________
TLC_CH_MOTOR[B][3] -> __________________
TLC_CH_MOTOR[A][4] -> __________________
TLC_CH_MOTOR[B][4] -> __________________
TLC_CH_MOTOR[A][5] -> __________________
TLC_CH_MOTOR[B][5] -> __________________
TLC_CH_MOTOR[A][6] -> __________________
TLC_CH_MOTOR[B][6] -> __________________
TLC_CH_MOTOR[A][7] -> __________________
TLC_CH_MOTOR[B][7] -> __________________

Kanały LED TLC:
TLC_CH_LED[0] -> __________________
TLC_CH_LED[1] -> __________________
TLC_CH_LED[2] -> __________________
TLC_CH_LED[3] -> __________________

*/