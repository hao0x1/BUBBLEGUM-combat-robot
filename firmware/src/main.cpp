// =====================================================================
// BUBBLEGUM - iBUS receiver, MPU6050 gyro, two BTS7960 drivers, servo arm
// =====================================================================
//
// ONE source file for BOTH bots. Only the motor pins differ.
//   pio run -e bot1 -t upload   -> BOT 1 (default, most likely)
//   pio run -e bot2 -t upload   -> BOT 2
// Which bot is it? Look at the ESP32 pins:
//   wires on GPIO14 + GPIO15 -> BOT 1
//   wires on GPIO5  + GPIO6  -> BOT 2
// Wrong build = one wheel never moves. Then flash the other one.
//
// Controls:
//   CH1 right stick horizontal -> steering
//   CH2 right stick vertical   -> throttle
//   CH3 left stick vertical    -> servo arm on GPIO13
//   CH4 left stick horizontal  -> AUTO SELF-RIGHT switch, set with the CH4 TRIM:
//                                   CH4 trim centered          = self-right ON
//                                   CH4 trim pushed far L or R = self-right OFF
//   CH5 / CH6                  -> live servo endpoint angles, 1000=0 deg, 1500=90 deg, 2000=180 deg
//
// Auto self-right (when ON): upside down for 3 s with CH3 untouched ->
// arm pushes to the CH3-fully-UP end, pulls back, pushes again (up to 5x)
// until the bot is upright. Moving CH3 at any time gives you the arm back.
//
// Safety:
//   - Motors stay disabled until iBUS is valid and sticks are centered.
//   - True signal loss stops PWM and disables both BTS7960 drivers.
//   - Very short iBUS noise hits are ridden through while armed.
//   - Gyro heading hold only runs while driving straight forward/backward.
//   - Steering input disables gyro correction immediately.
//
// Wiring (BOT 1 / BOT 2):
//   RIGHT BTS7960:
//     R_EN + L_EN -> GPIO10 / GPIO6
//     RPWM        -> GPIO11 / GPIO5
//     LPWM        -> GPIO12 / GPIO7
//
//   LEFT BTS7960:
//     R_EN + L_EN -> GPIO15 / GPIO10
//     RPWM        -> GPIO14 / GPIO11
//     LPWM        -> GPIO7  / GPIO12
//
//   MPU6050:
//     SDA -> GPIO8
//     SCL -> GPIO9
//     VCC -> 3.3V
//     GND -> common GND
//
//   FS-IA6B iBUS:
//     Signal -> GPIO47
//     GND    -> common GND
//
//   Optional ESP32-controlled servo:
//     Signal -> GPIO13
//     VCC    -> external 5V-6V BEC / receiver 5V rail
//     GND    -> common GND
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include <ESP32Servo.h>
#include <math.h>
#include <string.h>

// =============================================================
// PIN MAP
// =============================================================

// Set by platformio.ini ([env:bot1] / [env:bot2]). Defaults to BOT 1.
#ifndef BOT_PROFILE
#define BOT_PROFILE 1
#endif

#if BOT_PROFILE == 1
// BOT 1 - the one in data/tuning-capture.csv
static const int RIGHT_EN_PIN   = 10;
static const int RIGHT_RPWM_PIN = 11;
static const int RIGHT_LPWM_PIN = 12;

static const int LEFT_EN_PIN    = 15;
static const int LEFT_RPWM_PIN  = 14;
static const int LEFT_LPWM_PIN  = 7;
#elif BOT_PROFILE == 2
// BOT 2 - older wiring
static const int RIGHT_EN_PIN   = 6;
static const int RIGHT_RPWM_PIN = 5;
static const int RIGHT_LPWM_PIN = 7;

static const int LEFT_EN_PIN    = 10;
static const int LEFT_RPWM_PIN  = 11;
static const int LEFT_LPWM_PIN  = 12;
#else
#error "BOT_PROFILE must be 1 or 2"
#endif

static const int I2C_SDA_PIN    = 8;
static const int I2C_SCL_PIN    = 9;
static const int IBUS_RX_PIN    = 47;

static const bool SERVO_ENABLED = true;
static const int SERVO_PIN      = 13;

// Flip either one if a motor moves backward for a positive command.
static const bool LEFT_MOTOR_INVERTED  = false;
static const bool RIGHT_MOTOR_INVERTED = false;

// =============================================================
// RECEIVER CALIBRATION
// =============================================================

static const int CH1_MIN    = 1000;
static const int CH1_CENTER = 1499;
static const int CH1_MAX    = 2000;

static const int CH2_MIN    = 1000;
static const int CH2_CENTER = 1500;
static const int CH2_MAX    = 1999;

static const int CH3_MIN    = 1000;
static const int CH3_CENTER = 1500;
static const int CH3_MAX    = 2000;

static const int CH4_CENTER = 1501;

static const int CH5_MIN    = 1000;
static const int CH5_CENTER = 1500;
static const int CH5_MAX    = 2000;

static const int CH6_MIN    = 1000;
static const int CH6_CENTER = 1500;
static const int CH6_MAX    = 2000;

// =============================================================
// TUNING
// =============================================================

static const int PWM_MAX = 255;
static const int PWM_MIN_MOVING = 45;       // helps overcome motor stiction
static const int MOTOR_PWM_FREQ_HZ = 1000;
static const int MOTOR_PWM_RESOLUTION_BITS = 8;

static const int LEFT_RPWM_CHANNEL = 0;
static const int LEFT_LPWM_CHANNEL = 1;
static const int RIGHT_RPWM_CHANNEL = 2;
static const int RIGHT_LPWM_CHANNEL = 3;

static const int DRIVE_DEADBAND_US = 55;
static const int STEER_DEADBAND_US = 45;
static const int ARM_DEADBAND_US = 80;

// Throttle is linear (was 0.20 expo, which made half stick ~43%).
static const float THROTTLE_EXPO = 0.00f;
static const float STEER_EXPO = 0.35f;           // keeps small steering gentle, full stick = full spin
static const float MAX_DRIVE_OUTPUT = 1.00f;
// Full power before the stick hits the very end, so you always get 100%.
static const float THROTTLE_FULL_STICK = 0.92f;
static const float STEER_FULL_STICK = 0.95f;

static const float COMMAND_DEADBAND = 0.025f;
// Was 4.0 / 8.0 (250 ms to full, ~370 ms to reverse).
static const float RAMP_UP_PER_SEC = 10.0f;      // 0 -> full in about 100 ms
static const float RAMP_DOWN_PER_SEC = 20.0f;    // full -> 0 in about 50 ms, also used when reversing

static const uint32_t IBUS_TIMEOUT_MS = 120;
static const uint32_t DRIVE_RX_GLITCH_HOLD_MS = 350;
static const uint32_t IBUS_FRAME_GAP_RESET_MS = 4;
static const uint32_t IBUS_RECOVERY_RESTART_MS = 1000;
// Disabled for battle driving: iBUS receivers can repeat the last command
// when signal is lost, but a real full-stick endpoint command also repeats.
// Use receiver failsafe/no-output config or true iBUS timeout for radio loss.
static const bool IBUS_HELD_COMMAND_FAILSAFE_ENABLED = false;
static const uint32_t IBUS_HELD_COMMAND_FAILSAFE_MS = 750;
static const uint32_t ARM_CENTER_HOLD_MS = 200;
static const uint32_t SETUP_BOOT_DELAY_MS = 100;
static const uint16_t GYRO_CALIBRATION_SAMPLES = 160;
static const uint16_t GYRO_CALIBRATION_SETTLE_MS = 120;
static const uint8_t GYRO_CALIBRATION_SAMPLE_DELAY_MS = 2;
// 20 Hz keeps enough detail for straight-drive tuning without flooding 115200 baud.
static const uint32_t TELEMETRY_INTERVAL_MS = 50;
static const uint32_t SERVO_INTERVAL_MS = 20;
static const uint32_t STRAIGHT_ASSIST_LAUNCH_MS = 250;
static const uint32_t CALIBRATION_STRAIGHT_CAPTURE_MS = 5000;
static const uint32_t CALIBRATION_TURN_CAPTURE_MS = 2500;
static const uint32_t CALIBRATION_SAMPLE_INTERVAL_MS = 100;
static const uint32_t CALIBRATION_PROMPT_INTERVAL_MS = 1000;
static const float CALIBRATION_MIN_STRAIGHT_THROTTLE = 0.22f;
static const float CALIBRATION_MIN_TURN_STEER = 0.22f;
static const float CALIBRATION_MAX_STRAIGHT_STEER = 0.15f;
static const float CALIBRATION_MAX_TURN_THROTTLE = 0.15f;

static const float ACCEL_RAW_PER_G = 16384.0f;
static const float ACCEL_FILTER_ALPHA = 0.12f;
static const float ACCEL_RELIABLE_MIN_G = 0.55f;
static const float ACCEL_RELIABLE_MAX_G = 2.20f;
static const float UPSIDE_DOWN_ON_G = -0.55f;
static const float UPSIDE_DOWN_OFF_G = -0.20f;
static const float ORIENTATION_ASSIST_MIN_ABS_Z_G = 0.35f;
static const bool ADAPT_CONTROLS_WHEN_UPSIDE_DOWN = true;
static const bool UPSIDE_DOWN_REVERSE_THROTTLE = true;
static const bool UPSIDE_DOWN_REVERSE_STEER = false;

// MPU6050 gyro: +-1000 deg/s. The old +-250 range clipped at about +176 deg/s
// on this chip (big zero offset), so fast turns and hits read wrong.
static const uint8_t GYRO_FULL_SCALE = MPU6050_GYRO_FS_1000;
static const float GYRO_LSB_PER_DPS = 32.8f;
// 42 Hz on-chip filter removes motor/caster vibration spikes that used to
// trip the jam detector and reset heading hold (mostly in reverse).
static const uint8_t MPU_DLPF_MODE = MPU6050_DLPF_BW_42;

static const float STRAIGHT_THROTTLE_MIN = 0.22f;
// Gyro only holds heading when steering is centered (was 0.10,
// which let the gyro "eat" small steering corrections).
static const float STRAIGHT_STEER_MAX = 0.03f;
static const float GYRO_RATE_GAIN = 0.0075f;
static const float GYRO_HEADING_GAIN = 0.060f;
static const float GYRO_RATE_GAIN_LAUNCH = 0.006f;
static const float GYRO_HEADING_GAIN_LAUNCH = 0.018f;
static const float GYRO_CORRECTION_LIMIT = 0.20f;
static const float GYRO_CORRECTION_LIMIT_LAUNCH = 0.10f;
static const float GYRO_CORRECTION_FILTER_ALPHA = 0.26f;
static const float GYRO_CORRECTION_SLEW_PER_SEC = 1.25f;
// Added to the turn command while driving straight. Positive turns the nose RIGHT.
// FORWARD: positive corrects a drift to the left; negative corrects a drift to the right.
static const float STRAIGHT_DRIFT_TRIM_FWD = 0.024f;
// REVERSE: old code used -0.024 here (mirrored forward trim). The reverse run in
// data/tuning-capture.csv shows the gyro fighting that the whole run: with the trim removed
// the bot needs ~0.000. If the nose still swings RIGHT while reversing, go
// -0.005; if it swings LEFT, go +0.005.
static const float STRAIGHT_DRIFT_TRIM_REV = 0.000f;
static const float STRAIGHT_ASSIST_THROTTLE_RESET_DELTA = 0.45f;
static const float ASSIST_JAM_YAW_RATE_DPS = 150.0f;
static const float ASSIST_JAM_ERROR_DEG = 14.0f;
static const float ASSIST_JAM_CORRECTION_RATIO = 0.92f;
static const uint32_t ASSIST_JAM_COOLDOWN_MS = 140;
static const float YAW_ERROR_LIMIT_DEG = 18.0f;
static const float STOP_INPUT_DEADBAND = 0.03f;
static const float FAILSAFE_DRIVE_ACTIVE_MIN = 0.08f;
static const int HARD_STOP_DEADBAND_US = 60;   // was 90: big dead zone around center

static const int SERVO_MIN_US = 500;
static const int SERVO_MAX_US = 2500;
static const int SERVO_MIN_ANGLE = 0;
static const int SERVO_MAX_ANGLE = 180;
static const int SERVO_SAFE_ANGLE = 90;
static const int SERVO_CENTER_DEADBAND_US = 35;
// ---- AUTO SELF-RIGHT, switched ON/OFF by the CH4 trim ----
static const bool AUTO_SELF_RIGHT_ENABLED = true;          // false = feature removed entirely
static const int CH4_SELF_RIGHT_ON_WITHIN_US = 30;         // |CH4 - 1501| <= 30 us -> ON
static const int CH4_SELF_RIGHT_OFF_BEYOND_US = 45;        // |CH4 - 1501| >= 45 us -> OFF
static const uint32_t CH4_SWITCH_DEBOUNCE_MS = 200;
static const uint32_t AUTO_SELF_RIGHT_DELAY_MS = 3000;     // upside down this long (CH3 untouched) -> fire
static const uint32_t AUTO_SELF_RIGHT_PUSH_MS = 1200;      // arm held at the flip end
static const uint32_t AUTO_SELF_RIGHT_RETRACT_MS = 600;    // then pulled back, then pushes again
static const uint8_t AUTO_SELF_RIGHT_MAX_PUSHES = 5;       // then waits DELAY again before retrying
static const int AUTO_SELF_RIGHT_RELEASE_CH3_DELTA_US = 80; // moving CH3 this much = you take the arm back
// true  = arm goes to the CH3-fully-UP end (same as before).
// false = arm goes to the CH3-fully-DOWN end. Flip this if it swings the wrong way.
static const bool AUTO_SELF_RIGHT_USES_CH3_UP_END = true;

// =============================================================
// iBUS STATE
// =============================================================

static const uint8_t IBUS_FRAME_LENGTH = 32;
static const uint8_t IBUS_COMMAND = 0x40;
static const uint8_t IBUS_MAX_CHANNELS = 14;

HardwareSerial iBusSerial(1);
uint8_t ibusBuffer[IBUS_FRAME_LENGTH];
uint8_t ibusIndex = 0;
uint32_t lastIbusByteMs = 0;
uint32_t lastIbusFrameMs = 0;
uint32_t lastIbusRestartMs = 0;
uint32_t validFrameCount = 0;
uint32_t rawIbusByteCount = 0;
uint32_t ibusCandidateFrames = 0;
uint32_t ibusChecksumFails = 0;
uint32_t ibusHeaderResets = 0;
uint32_t ibusSerialRestarts = 0;
uint32_t ibusHeldFailsafeCount = 0;
uint16_t channels[IBUS_MAX_CHANNELS];
uint16_t lastChangingChannels[IBUS_MAX_CHANNELS];
uint32_t lastIbusCommandChangeMs = 0;
bool ibusHeldFailsafe = false;

// =============================================================
// MPU / SERVO / DRIVE STATE
// =============================================================

MPU6050 mpu;
Servo weaponServo;
bool servoAttached = false;

bool mpuHealthy = false;
float gyroZOffset = 0.0f;
float gyroZDps = 0.0f;
float driveYawDps = 0.0f;
float yawErrorDeg = 0.0f;
float gyroTurnCorrection = 0.0f;
float straightTrimCorrection = 0.0f;
float lastStraightAssistThrottle = 0.0f;
float uprightAccelZG = 1.0f;
float accelMagnitudeG = 1.0f;
uint32_t lastGyroUs = 0;
uint32_t lastDriveComputeMs = 0;
uint32_t straightAssistStartedMs = 0;
uint32_t straightAssistCooldownUntilMs = 0;
uint32_t straightAssistJamRecoveries = 0;
bool straightAssistActive = false;
bool botUpsideDown = false;
bool mpuMotionReliable = true;
int accelUprightSign = 1;

bool armed = false;
uint32_t centeredSinceMs = 0;
bool driversEnabled = false;

float targetLeft = 0.0f;
float targetRight = 0.0f;
float currentLeft = 0.0f;
float currentRight = 0.0f;
uint32_t lastMotorUpdateUs = 0;
uint32_t lastTelemetryMs = 0;
uint32_t lastServoMs = 0;
uint32_t lastDriveRxOkMs = 0;
uint32_t driveRxFaultCount = 0;
bool driveRxFaultActive = false;
enum SelfRightState : uint8_t {
    SR_IDLE,     // servo follows CH3, upside-down timer running
    SR_PUSH,     // arm at the flip end
    SR_RETRACT,  // arm pulled back before the next push
    SR_HOLD      // upright again: arm held where it was until CH3 moves
};

SelfRightState selfRightState = SR_IDLE;
bool selfRightSwitchOn = AUTO_SELF_RIGHT_ENABLED;
uint32_t selfRightSwitchCandidateSinceMs = 0;
uint32_t selfRightTimerStartMs = 0;
uint32_t selfRightStateSinceMs = 0;
uint16_t selfRightRefCh3 = CH3_CENTER;
uint8_t selfRightPushCount = 0;
int selfRightHoldAngle = 90;
uint32_t autoSelfRightTriggerCount = 0;
int lastServoAngle = -1;
bool statusLineEnabled = true;
uint32_t lastStatusMs = 0;

enum CalibrationMode : uint8_t {
    CAL_NONE,
    CAL_FORWARD,
    CAL_REVERSE,
    CAL_TURN_LEFT,
    CAL_TURN_RIGHT
};

bool blackboxEnabled = false;
bool blackboxHeaderPrinted = false;
uint32_t blackboxRow = 0;

float driveThrottleRaw = 0.0f;
float driveSteerRaw = 0.0f;
float driveThrottleCmd = 0.0f;
float driveSteerCmd = 0.0f;
float driveTurnCmd = 0.0f;
float driveDesiredCorrection = 0.0f;
float driveMixScale = 1.0f;
float driveComputeDt = 0.0f;
bool driveWantsStraight = false;
bool driveAssistAllowed = false;
bool driveLaunchAssist = false;
bool driveAssistCutout = false;

CalibrationMode calibrationMode = CAL_NONE;
bool calibrationRecording = false;
uint32_t calibrationStartMs = 0;
uint32_t calibrationLastPromptMs = 0;
uint32_t calibrationLastPrintMs = 0;
uint32_t calibrationStartJamCount = 0;
uint32_t calibrationSamples = 0;
uint32_t calibrationAssistSamples = 0;
uint32_t calibrationMpuStableSamples = 0;
float calibrationSumThrottle = 0.0f;
float calibrationSumSteer = 0.0f;
float calibrationSumYawRate = 0.0f;
float calibrationSumAbsYawRate = 0.0f;
float calibrationSumYawError = 0.0f;
float calibrationSumCorrWanted = 0.0f;
float calibrationSumCorrApplied = 0.0f;
float calibrationSumTargetLeft = 0.0f;
float calibrationSumTargetRight = 0.0f;
float calibrationSumCurrentLeft = 0.0f;
float calibrationSumCurrentRight = 0.0f;
float calibrationSumPwmLeft = 0.0f;
float calibrationSumPwmRight = 0.0f;
float calibrationPeakAbsYawRate = 0.0f;
float calibrationPeakAbsYawError = 0.0f;
float calibrationPeakAbsCorrection = 0.0f;
float calibrationFinalYawError = 0.0f;

// =============================================================
// SMALL HELPERS
// =============================================================

float clampFloat(float value, float low, float high) {
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

float applyExpo(float value, float expo) {
    return value * (1.0f - expo) + value * value * value * expo;
}

bool channelInSafeRange(uint16_t value) {
    return value >= 880 && value <= 2120;
}

bool sticksCenteredForArm() {
    return abs((int)channels[0] - CH1_CENTER) <= ARM_DEADBAND_US &&
           abs((int)channels[1] - CH2_CENTER) <= ARM_DEADBAND_US;
}

bool driveSticksHardCentered() {
    return abs((int)channels[0] - CH1_CENTER) <= HARD_STOP_DEADBAND_US &&
           abs((int)channels[1] - CH2_CENTER) <= HARD_STOP_DEADBAND_US;
}

float normalizeChannel(uint16_t raw, int minValue, int centerValue, int maxValue, int deadbandUs) {
    int centered = (int)raw - centerValue;
    if (abs(centered) <= deadbandUs) return 0.0f;

    float value = 0.0f;
    if (centered > 0) {
        int span = maxValue - centerValue - deadbandUs;
        value = span > 0 ? (float)(centered - deadbandUs) / (float)span : 0.0f;
    } else {
        int span = centerValue - minValue - deadbandUs;
        value = span > 0 ? (float)(centered + deadbandUs) / (float)span : 0.0f;
    }

    return clampFloat(value, -1.0f, 1.0f);
}

void clearDriveDebugState() {
    driveThrottleRaw = 0.0f;
    driveSteerRaw = 0.0f;
    driveThrottleCmd = 0.0f;
    driveSteerCmd = 0.0f;
    driveTurnCmd = 0.0f;
    driveDesiredCorrection = 0.0f;
    driveMixScale = 1.0f;
    driveComputeDt = 0.0f;
    driveWantsStraight = false;
    driveAssistAllowed = false;
    driveLaunchAssist = false;
    driveAssistCutout = false;
}

// =============================================================
// iBUS
// =============================================================

bool parseIbusFrame() {
    if (ibusBuffer[0] != IBUS_FRAME_LENGTH || ibusBuffer[1] != IBUS_COMMAND) return false;
    ibusCandidateFrames++;

    uint16_t checksum = 0xFFFF;
    for (uint8_t i = 0; i < IBUS_FRAME_LENGTH - 2; i++) {
        checksum -= ibusBuffer[i];
    }

    uint16_t received = ibusBuffer[IBUS_FRAME_LENGTH - 2] |
                        (ibusBuffer[IBUS_FRAME_LENGTH - 1] << 8);
    if (checksum != received) {
        ibusChecksumFails++;
        return false;
    }

    for (uint8_t i = 0; i < IBUS_MAX_CHANNELS; i++) {
        uint8_t offset = 2 + (i * 2);
        channels[i] = ibusBuffer[offset] | (ibusBuffer[offset + 1] << 8);
    }

    return true;
}

bool driveChannelsActiveForFailsafe() {
    float throttle = normalizeChannel(channels[1], CH2_MIN, CH2_CENTER, CH2_MAX, DRIVE_DEADBAND_US);
    float steer = normalizeChannel(channels[0], CH1_MIN, CH1_CENTER, CH1_MAX, STEER_DEADBAND_US);
    return fabsf(throttle) >= FAILSAFE_DRIVE_ACTIVE_MIN ||
           fabsf(steer) >= FAILSAFE_DRIVE_ACTIVE_MIN;
}

bool ibusChannelsChanged() {
    for (uint8_t i = 0; i < IBUS_MAX_CHANNELS; i++) {
        if (channels[i] != lastChangingChannels[i]) return true;
    }
    return false;
}

void rememberChangingIbusChannels(uint32_t now) {
    memcpy(lastChangingChannels, channels, sizeof(channels));
    lastIbusCommandChangeMs = now;
    ibusHeldFailsafe = false;
}

void updateHeldCommandFailsafe(uint32_t now) {
    if (!IBUS_HELD_COMMAND_FAILSAFE_ENABLED) {
        lastIbusCommandChangeMs = now;
        ibusHeldFailsafe = false;
        return;
    }

    if (validFrameCount == 0 || lastIbusCommandChangeMs == 0 || ibusChannelsChanged()) {
        rememberChangingIbusChannels(now);
        return;
    }

    if (!driveChannelsActiveForFailsafe()) {
        lastIbusCommandChangeMs = now;
        ibusHeldFailsafe = false;
        return;
    }

    if (now - lastIbusCommandChangeMs >= IBUS_HELD_COMMAND_FAILSAFE_MS) {
        if (!ibusHeldFailsafe) ibusHeldFailsafeCount++;
        ibusHeldFailsafe = true;
    }
}

void keepPossibleIbusHeaderAfterBadFrame() {
    for (uint8_t i = 1; i < IBUS_FRAME_LENGTH; i++) {
        if (ibusBuffer[i] != IBUS_FRAME_LENGTH) continue;
        if (i + 1 < IBUS_FRAME_LENGTH && ibusBuffer[i + 1] != IBUS_COMMAND) continue;

        uint8_t remaining = IBUS_FRAME_LENGTH - i;
        memmove(ibusBuffer, ibusBuffer + i, remaining);
        ibusIndex = remaining;
        return;
    }

    ibusIndex = 0;
}

void resetIbusParser(bool flushRx) {
    ibusIndex = 0;
    lastIbusByteMs = 0;

    if (flushRx) {
        while (iBusSerial.available()) {
            iBusSerial.read();
        }
    }
}

void restartIbusSerial() {
    iBusSerial.end();
    delay(5);

    pinMode(IBUS_RX_PIN, INPUT_PULLUP);
    iBusSerial.setRxBufferSize(1024);
    iBusSerial.begin(115200, SERIAL_8N1, IBUS_RX_PIN, -1);

    resetIbusParser(true);
    lastIbusRestartMs = millis();
    ibusSerialRestarts++;
}

void recoverIbusIfNeeded() {
    uint32_t now = millis();
    if (now - lastIbusRestartMs < IBUS_RECOVERY_RESTART_MS) return;

    bool neverSynced = validFrameCount == 0;
    bool stale = validFrameCount > 0 && now - lastIbusFrameMs > IBUS_RECOVERY_RESTART_MS;
    if (neverSynced || stale) {
        restartIbusSerial();
    }
}

void readIbus() {
    while (iBusSerial.available()) {
        uint8_t b = iBusSerial.read();
        uint32_t now = millis();
        rawIbusByteCount++;

        if (lastIbusByteMs != 0 && now - lastIbusByteMs > IBUS_FRAME_GAP_RESET_MS) {
            ibusIndex = 0;
        }
        lastIbusByteMs = now;

        if (ibusIndex == 0) {
            if (b == IBUS_FRAME_LENGTH) {
                ibusBuffer[0] = b;
                ibusIndex = 1;
            }
        } else if (ibusIndex == 1) {
            if (b == IBUS_COMMAND) {
                ibusBuffer[1] = b;
                ibusIndex = 2;
            } else {
                ibusHeaderResets++;
                if (b == IBUS_FRAME_LENGTH) {
                    ibusBuffer[0] = b;
                    ibusIndex = 1;
                } else {
                    ibusIndex = 0;
                }
            }
        } else {
            ibusBuffer[ibusIndex++] = b;
            if (ibusIndex >= IBUS_FRAME_LENGTH) {
                if (parseIbusFrame()) {
                    lastIbusFrameMs = now;
                    validFrameCount++;
                    if (IBUS_HELD_COMMAND_FAILSAFE_ENABLED) {
                        updateHeldCommandFailsafe(now);
                    } else {
                        lastIbusCommandChangeMs = now;
                        ibusHeldFailsafe = false;
                    }
                    ibusIndex = 0;
                } else {
                    keepPossibleIbusHeaderAfterBadFrame();
                }
            }
        }
    }

    recoverIbusIfNeeded();
}

void initIbus() {
    pinMode(IBUS_RX_PIN, INPUT_PULLUP);
    iBusSerial.setRxBufferSize(1024);
    iBusSerial.begin(115200, SERIAL_8N1, IBUS_RX_PIN, -1);
    resetIbusParser(true);
    lastIbusRestartMs = millis();
}

bool ibusSignalFresh() {
    if (validFrameCount == 0) return false;
    if (millis() - lastIbusFrameMs > IBUS_TIMEOUT_MS) return false;
    if (IBUS_HELD_COMMAND_FAILSAFE_ENABLED && ibusHeldFailsafe) return false;
    return true;
}

bool receiverHealthy() {
    if (!ibusSignalFresh()) return false;
    // Drive should not drop out just because the servo channel jitters under load.
    return channelInSafeRange(channels[0]) &&
           channelInSafeRange(channels[1]);
}

bool servoReceiverHealthy() {
    if (!ibusSignalFresh()) return false;
    return channelInSafeRange(channels[2]) &&
           channelInSafeRange(channels[4]) &&
           channelInSafeRange(channels[5]);
}

// =============================================================
// MOTOR OUTPUT
// =============================================================

int motorPwmChannelForPin(int pin) {
    if (pin == LEFT_RPWM_PIN) return LEFT_RPWM_CHANNEL;
    if (pin == LEFT_LPWM_PIN) return LEFT_LPWM_CHANNEL;
    if (pin == RIGHT_RPWM_PIN) return RIGHT_RPWM_CHANNEL;
    if (pin == RIGHT_LPWM_PIN) return RIGHT_LPWM_CHANNEL;
    return -1;
}

void setupMotorPwmPin(int pin, int channel) {
    ledcSetup(channel, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RESOLUTION_BITS);
    ledcAttachPin(pin, channel);
    ledcWrite(channel, 0);
}

void setupMotorPwm() {
    setupMotorPwmPin(LEFT_RPWM_PIN, LEFT_RPWM_CHANNEL);
    setupMotorPwmPin(LEFT_LPWM_PIN, LEFT_LPWM_CHANNEL);
    setupMotorPwmPin(RIGHT_RPWM_PIN, RIGHT_RPWM_CHANNEL);
    setupMotorPwmPin(RIGHT_LPWM_PIN, RIGHT_LPWM_CHANNEL);
}

void writeRawMotorPins(int rpwmPin, int lpwmPin, int rpwmDuty, int lpwmDuty) {
    int rpwmChannel = motorPwmChannelForPin(rpwmPin);
    int lpwmChannel = motorPwmChannelForPin(lpwmPin);

    if (rpwmChannel >= 0) ledcWrite(rpwmChannel, constrain(rpwmDuty, 0, PWM_MAX));
    if (lpwmChannel >= 0) ledcWrite(lpwmChannel, constrain(lpwmDuty, 0, PWM_MAX));
}

void stopPwmPins() {
    writeRawMotorPins(LEFT_RPWM_PIN, LEFT_LPWM_PIN, 0, 0);
    writeRawMotorPins(RIGHT_RPWM_PIN, RIGHT_LPWM_PIN, 0, 0);
}

void resetStraightAssist() {
    straightAssistActive = false;
    straightAssistStartedMs = 0;
    yawErrorDeg = 0.0f;
    gyroTurnCorrection = 0.0f;
    straightTrimCorrection = 0.0f;
    lastStraightAssistThrottle = 0.0f;
    lastDriveComputeMs = 0;
    driveDesiredCorrection = 0.0f;
    driveComputeDt = 0.0f;
    driveLaunchAssist = false;
    driveAssistCutout = false;
}

void stopDriveNow() {
    targetLeft = 0.0f;
    targetRight = 0.0f;
    currentLeft = 0.0f;
    currentRight = 0.0f;
    resetStraightAssist();
    clearDriveDebugState();
    stopPwmPins();
}

void setDriversEnabled(bool enabled) {
    if (driversEnabled == enabled) return;
    driversEnabled = enabled;

    if (!enabled) {
        stopPwmPins();
    }

    digitalWrite(LEFT_EN_PIN, enabled ? HIGH : LOW);
    digitalWrite(RIGHT_EN_PIN, enabled ? HIGH : LOW);
}

int commandToDuty(float command) {
    float magnitude = fabsf(command);
    if (magnitude < COMMAND_DEADBAND) return 0;

    float scaled = PWM_MIN_MOVING + (magnitude * (PWM_MAX - PWM_MIN_MOVING));
    return constrain((int)(scaled + 0.5f), 0, PWM_MAX);
}

int signedDutyForCommand(float command, bool inverted) {
    if (!driversEnabled) return 0;
    if (inverted) command = -command;
    command = clampFloat(command, -1.0f, 1.0f);

    int duty = commandToDuty(command);
    if (duty == 0) return 0;
    return command > 0.0f ? duty : -duty;
}

void writeMotorCommand(int rpwmPin, int lpwmPin, float command, bool inverted) {
    if (!driversEnabled) {
        writeRawMotorPins(rpwmPin, lpwmPin, 0, 0);
        return;
    }

    if (inverted) command = -command;
    command = clampFloat(command, -1.0f, 1.0f);

    int duty = commandToDuty(command);
    if (duty == 0) {
        writeRawMotorPins(rpwmPin, lpwmPin, 0, 0);
    } else if (command > 0.0f) {
        writeRawMotorPins(rpwmPin, lpwmPin, duty, 0);
    } else {
        writeRawMotorPins(rpwmPin, lpwmPin, 0, duty);
    }
}

float stepToward(float current, float target, float dt) {
    // Slowing down (including the first half of a forward<->reverse flip) uses
    // the fast rate; speeding up away from zero uses the launch rate. The old
    // code used the slow rate for most of a reversal.
    bool slowingDown = (current > 0.0f && target < current) ||
                       (current < 0.0f && target > current);
    float rate = slowingDown ? RAMP_DOWN_PER_SEC : RAMP_UP_PER_SEC;
    float maxStep = rate * dt;
    float delta = target - current;

    if (fabsf(delta) <= maxStep) return target;
    return current + (delta > 0.0f ? maxStep : -maxStep);
}

void updateMotorOutputs(bool allowDrive) {
    uint32_t now = micros();
    float dt = lastMotorUpdateUs == 0 ? 0.01f : (float)(now - lastMotorUpdateUs) / 1000000.0f;
    lastMotorUpdateUs = now;
    dt = clampFloat(dt, 0.001f, 0.050f);

    if (!allowDrive) {
        targetLeft = 0.0f;
        targetRight = 0.0f;
    }

    currentLeft = stepToward(currentLeft, targetLeft, dt);
    currentRight = stepToward(currentRight, targetRight, dt);

    writeMotorCommand(LEFT_RPWM_PIN, LEFT_LPWM_PIN, currentLeft, LEFT_MOTOR_INVERTED);
    writeMotorCommand(RIGHT_RPWM_PIN, RIGHT_LPWM_PIN, currentRight, RIGHT_MOTOR_INVERTED);
}

void emergencyStopMotors() {
    stopDriveNow();
    setDriversEnabled(false);
}

// =============================================================
// MPU6050
// =============================================================

void calibrateGyro() {
    if (!mpuHealthy) return;

    Serial.println("Calibrating gyro. Keep the bot still.");
    long sumZ = 0;
    long sumAz = 0;
    int16_t ax, ay, az, gx, gy, gz;

    delay(GYRO_CALIBRATION_SETTLE_MS);
    for (uint16_t i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        sumZ += gz;
        sumAz += az;
        delay(GYRO_CALIBRATION_SAMPLE_DELAY_MS);
    }

    gyroZOffset = (float)sumZ / (float)GYRO_CALIBRATION_SAMPLES;
    gyroZDps = 0.0f;
    driveYawDps = 0.0f;
    yawErrorDeg = 0.0f;
    lastGyroUs = micros();

    float startupAzG = ((float)sumAz / (float)GYRO_CALIBRATION_SAMPLES) / ACCEL_RAW_PER_G;
    if (fabsf(startupAzG) > 0.25f) {
        accelUprightSign = startupAzG >= 0.0f ? 1 : -1;
    }
    uprightAccelZG = fabsf(startupAzG) > 0.25f ? startupAzG * accelUprightSign : 1.0f;
    botUpsideDown = false;

    Serial.print("Gyro Z offset: ");
    Serial.println(gyroZOffset);
    Serial.print("Upright accel Z sign: ");
    Serial.println(accelUprightSign);
}

void initMpu() {
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setTimeOut(10);   // an I2C glitch costs 10 ms instead of 50 ms of frozen control
    mpu.initialize();

    if (!mpu.testConnection()) {
        mpuHealthy = false;
        Serial.println("MPU6050 not found. Drive still works, gyro assist + auto self-right disabled.");
        return;
    }

    mpuHealthy = true;
    mpu.setFullScaleGyroRange(GYRO_FULL_SCALE);
    mpu.setDLPFMode(MPU_DLPF_MODE);
    calibrateGyro();
    Serial.println("MPU6050 ready. Straight-drive assist enabled.");
}

void updateFlipState(float rawAccelZG) {
    float orientedAccelZG = rawAccelZG * accelUprightSign;
    uprightAccelZG += (orientedAccelZG - uprightAccelZG) * ACCEL_FILTER_ALPHA;

    bool wasUpsideDown = botUpsideDown;
    if (!botUpsideDown && uprightAccelZG <= UPSIDE_DOWN_ON_G) {
        botUpsideDown = true;
    } else if (botUpsideDown && uprightAccelZG >= UPSIDE_DOWN_OFF_G) {
        botUpsideDown = false;
    }

    if (botUpsideDown != wasUpsideDown) {
        resetStraightAssist();
    }
}

void updateGyro() {
    if (!mpuHealthy) return;

    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    uint32_t now = micros();
    float dt = lastGyroUs == 0 ? 0.01f : (float)(now - lastGyroUs) / 1000000.0f;
    lastGyroUs = now;
    dt = clampFloat(dt, 0.001f, 0.050f);

    float axG = (float)ax / ACCEL_RAW_PER_G;
    float ayG = (float)ay / ACCEL_RAW_PER_G;
    float azG = (float)az / ACCEL_RAW_PER_G;
    accelMagnitudeG = sqrtf((axG * axG) + (ayG * ayG) + (azG * azG));
    mpuMotionReliable = accelMagnitudeG >= ACCEL_RELIABLE_MIN_G &&
                        accelMagnitudeG <= ACCEL_RELIABLE_MAX_G;

    // A bump makes the accelerometer unreliable for a moment, but the gyro is
    // still fine. Only skip the flip check; do not throw away heading hold
    // (the old reset here made the bot lose its line after every bump).
    if (mpuMotionReliable) {
        updateFlipState(azG);
    }

    gyroZDps = ((float)gz - gyroZOffset) / GYRO_LSB_PER_DPS;
    driveYawDps = botUpsideDown ? -gyroZDps : gyroZDps;

    if (straightAssistActive) {
        yawErrorDeg += driveYawDps * dt;
        yawErrorDeg = clampFloat(yawErrorDeg, -YAW_ERROR_LIMIT_DEG, YAW_ERROR_LIMIT_DEG);
    } else {
        yawErrorDeg = 0.0f;
    }
}

// =============================================================
// SERVO
// =============================================================

int servoEndpointAngleFromChannel(uint16_t raw, int minValue, int maxValue) {
    raw = constrain(raw, minValue, maxValue);
    long angle = map(raw, minValue, maxValue, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
    return constrain((int)angle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
}

int servoCh5EndpointAngle() {
    return servoEndpointAngleFromChannel(channels[4], CH5_MIN, CH5_MAX);
}

int servoCh6EndpointAngle() {
    return servoEndpointAngleFromChannel(channels[5], CH6_MIN, CH6_MAX);
}

int servoLowerLimitAngle() {
    return min(servoCh5EndpointAngle(), servoCh6EndpointAngle());
}

int servoUpperLimitAngle() {
    return max(servoCh5EndpointAngle(), servoCh6EndpointAngle());
}

int servoAngleFromChannel(uint16_t raw) {
    int lowerLimit = servoLowerLimitAngle();
    int upperLimit = servoUpperLimitAngle();

    raw = constrain(raw, CH3_MIN, CH3_MAX);
    if (abs((int)raw - CH3_CENTER) <= SERVO_CENTER_DEADBAND_US) {
        return constrain(SERVO_SAFE_ANGLE, lowerLimit, upperLimit);
    }

    long angle = map(raw, CH3_MIN, CH3_MAX, upperLimit, lowerLimit);
    return constrain((int)angle, lowerLimit, upperLimit);
}

int servoSafeAngle() {
    return constrain(SERVO_SAFE_ANGLE, servoLowerLimitAngle(), servoUpperLimitAngle());
}

// ---- AUTO SELF-RIGHT ----------------------------------------------------

int selfRightFlipAngle() {
    // CH3 fully UP maps to the lower endpoint angle (see servoAngleFromChannel).
    return AUTO_SELF_RIGHT_USES_CH3_UP_END ? servoLowerLimitAngle() : servoUpperLimitAngle();
}

int selfRightRetractAngle() {
    return AUTO_SELF_RIGHT_USES_CH3_UP_END ? servoUpperLimitAngle() : servoLowerLimitAngle();
}

const char *selfRightStateLabel() {
    if (!selfRightSwitchOn) return "OFF";
    switch (selfRightState) {
        case SR_PUSH:    return "PUSH";
        case SR_RETRACT: return "RETRACT";
        case SR_HOLD:    return "HOLD";
        default:         return selfRightTimerStartMs != 0 ? "COUNTDOWN" : "ON";
    }
}

// CH4 trim acts as the switch: near center = ON, trimmed far left/right = OFF.
// Between the two windows the last state is kept, so trim jitter cannot flicker it.
void updateSelfRightSwitch(bool rxOk) {
    if (!AUTO_SELF_RIGHT_ENABLED) {
        selfRightSwitchOn = false;
        return;
    }
    if (!rxOk) return;  // keep the last setting through a signal dropout

    bool wantOn = selfRightSwitchOn;
    if (!channelInSafeRange(channels[3])) {
        wantOn = false;
    } else {
        int offsetUs = abs((int)channels[3] - CH4_CENTER);
        if (offsetUs <= CH4_SELF_RIGHT_ON_WITHIN_US) wantOn = true;
        else if (offsetUs >= CH4_SELF_RIGHT_OFF_BEYOND_US) wantOn = false;
    }

    if (wantOn == selfRightSwitchOn) {
        selfRightSwitchCandidateSinceMs = 0;
        return;
    }

    uint32_t nowMs = millis();
    if (selfRightSwitchCandidateSinceMs == 0) selfRightSwitchCandidateSinceMs = nowMs;
    if (nowMs - selfRightSwitchCandidateSinceMs < CH4_SWITCH_DEBOUNCE_MS) return;

    selfRightSwitchOn = wantOn;
    selfRightSwitchCandidateSinceMs = 0;
    Serial.print("SELF-RIGHT ");
    Serial.print(wantOn ? "ON" : "OFF");
    Serial.print("  (CH4=");
    Serial.print(channels[3]);
    Serial.println(")");
}

void resetAutoSelfRight() {
    selfRightState = SR_IDLE;
    selfRightTimerStartMs = 0;
    selfRightPushCount = 0;
}

void enterSelfRightState(SelfRightState state) {
    selfRightState = state;
    selfRightStateSinceMs = millis();
}

bool ch3MovedFrom(uint16_t reference) {
    return abs((int)channels[2] - (int)reference) >= AUTO_SELF_RIGHT_RELEASE_CH3_DELTA_US;
}

// Returns true while auto self-right owns the servo; angleOut is the angle to write.
bool updateAutoSelfRightState(bool rxOk, int &angleOut) {
    uint32_t nowMs = millis();

    if (!rxOk || !selfRightSwitchOn || !mpuHealthy) {
        resetAutoSelfRight();
        return false;
    }

    if (selfRightState == SR_PUSH || selfRightState == SR_RETRACT) {
        if (ch3MovedFrom(selfRightRefCh3)) {
            // Driver grabbed the arm. Hand it back; timer restarts if still flipped.
            resetAutoSelfRight();
            Serial.println("SELF-RIGHT: CH3 moved, arm back to driver.");
            return false;
        }

        if (!botUpsideDown) {
            // It worked. Keep the arm where it is until the driver moves CH3,
            // so it does not snap back and bounce the bot over again.
            selfRightHoldAngle = selfRightState == SR_PUSH ? selfRightFlipAngle() : selfRightRetractAngle();
            selfRightRefCh3 = channels[2];
            selfRightTimerStartMs = 0;
            selfRightPushCount = 0;
            enterSelfRightState(SR_HOLD);
            Serial.println("SELF-RIGHT: upright.");
            angleOut = selfRightHoldAngle;
            return true;
        }

        if (selfRightState == SR_PUSH) {
            if (nowMs - selfRightStateSinceMs >= AUTO_SELF_RIGHT_PUSH_MS) {
                if (selfRightPushCount >= AUTO_SELF_RIGHT_MAX_PUSHES) {
                    // Stuck (wall, opponent). Give the arm back and try again after DELAY.
                    resetAutoSelfRight();
                    Serial.println("SELF-RIGHT: still flipped after max pushes, waiting to retry.");
                    return false;
                }
                enterSelfRightState(SR_RETRACT);
            }
        } else if (nowMs - selfRightStateSinceMs >= AUTO_SELF_RIGHT_RETRACT_MS) {
            selfRightPushCount++;
            enterSelfRightState(SR_PUSH);
        }

        angleOut = selfRightState == SR_PUSH ? selfRightFlipAngle() : selfRightRetractAngle();
        return true;
    }

    if (selfRightState == SR_HOLD && ch3MovedFrom(selfRightRefCh3)) {
        resetAutoSelfRight();
        return false;
    }

    // SR_IDLE or SR_HOLD: count how long we have been upside down with CH3 untouched.
    if (!botUpsideDown) {
        selfRightTimerStartMs = 0;
    } else {
        if (selfRightTimerStartMs == 0 || ch3MovedFrom(selfRightRefCh3)) {
            selfRightTimerStartMs = nowMs;
            selfRightRefCh3 = channels[2];
        }

        if (nowMs - selfRightTimerStartMs >= AUTO_SELF_RIGHT_DELAY_MS) {
            autoSelfRightTriggerCount++;
            selfRightPushCount = 1;
            selfRightTimerStartMs = 0;
            selfRightRefCh3 = channels[2];
            enterSelfRightState(SR_PUSH);
            Serial.print("SELF-RIGHT FIRE #");
            Serial.println(autoSelfRightTriggerCount);
            angleOut = selfRightFlipAngle();
            return true;
        }
    }

    if (selfRightState == SR_HOLD) {
        angleOut = selfRightHoldAngle;
        return true;
    }
    return false;
}

void initServo() {
    if (!SERVO_ENABLED) return;

    ESP32PWM::allocateTimer(2);
    weaponServo.setPeriodHertz(50);
    weaponServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
    lastServoAngle = servoSafeAngle();
    weaponServo.write(lastServoAngle);
    servoAttached = true;
}

void updateServo(bool rxOk) {
    if (!servoAttached) return;
    updateSelfRightSwitch(rxOk);
    if (!rxOk) {
        resetAutoSelfRight();
        return;
    }
    if (millis() - lastServoMs < SERVO_INTERVAL_MS) return;
    lastServoMs = millis();

    int angle = 0;
    if (!updateAutoSelfRightState(rxOk, angle)) {
        angle = servoAngleFromChannel(channels[2]);
    }
    weaponServo.write(angle);
    lastServoAngle = angle;
}

// =============================================================
// CONTROL
// =============================================================

void updateArming(bool rxOk) {
    if (!rxOk) {
        centeredSinceMs = 0;
        return;
    }

    if (armed) return;

    if (sticksCenteredForArm()) {
        if (centeredSinceMs == 0) centeredSinceMs = millis();
        if (millis() - centeredSinceMs >= ARM_CENTER_HOLD_MS) {
            armed = true;
            Serial.println("ARMED: receiver valid and sticks centered.");
        }
    } else {
        centeredSinceMs = 0;
    }
}

void setStraightAssistWanted(bool wanted, float throttle) {
    uint32_t nowMs = millis();
    if (!wanted || nowMs < straightAssistCooldownUntilMs) {
        resetStraightAssist();
        return;
    }

    bool throttleReversed = straightAssistActive &&
                            ((throttle > 0.0f && lastStraightAssistThrottle < 0.0f) ||
                             (throttle < 0.0f && lastStraightAssistThrottle > 0.0f));
    bool throttleJumped = straightAssistActive &&
                          fabsf(throttle - lastStraightAssistThrottle) >= STRAIGHT_ASSIST_THROTTLE_RESET_DELTA;
    if (throttleReversed || throttleJumped) {
        resetStraightAssist();
    }

    if (!straightAssistActive) {
        straightAssistActive = true;
        straightAssistStartedMs = nowMs;
        yawErrorDeg = 0.0f;
        gyroTurnCorrection = 0.0f;
        lastDriveComputeMs = 0;
    }

    lastStraightAssistThrottle = throttle;
}

void computeDriveTargets(bool rxOk) {
    if (!rxOk || !armed) {
        targetLeft = 0.0f;
        targetRight = 0.0f;
        clearDriveDebugState();
        resetStraightAssist();
        return;
    }

    if (driveSticksHardCentered()) {
        stopDriveNow();
        return;
    }

    float throttle = normalizeChannel(channels[1], CH2_MIN, CH2_CENTER, CH2_MAX, DRIVE_DEADBAND_US);
    float steer = normalizeChannel(channels[0], CH1_MIN, CH1_CENTER, CH1_MAX, STEER_DEADBAND_US);
    throttle = clampFloat(throttle / THROTTLE_FULL_STICK, -1.0f, 1.0f);
    steer = clampFloat(steer / STEER_FULL_STICK, -1.0f, 1.0f);
    driveThrottleRaw = throttle;
    driveSteerRaw = steer;

    if (fabsf(throttle) < STOP_INPUT_DEADBAND && fabsf(steer) < STOP_INPUT_DEADBAND) {
        stopDriveNow();
        return;
    }

    if (ADAPT_CONTROLS_WHEN_UPSIDE_DOWN && mpuHealthy && botUpsideDown) {
        if (UPSIDE_DOWN_REVERSE_THROTTLE) throttle = -throttle;
        if (UPSIDE_DOWN_REVERSE_STEER) steer = -steer;
    }

    throttle = applyExpo(throttle, THROTTLE_EXPO);
    steer = applyExpo(steer, STEER_EXPO);
    driveThrottleCmd = throttle;
    driveSteerCmd = steer;

    bool wantsStraight = fabsf(throttle) >= STRAIGHT_THROTTLE_MIN &&
                         fabsf(steer) <= STRAIGHT_STEER_MAX;
    // Filtered Z only: one bumpy sample no longer cancels heading hold.
    bool orientationStableForAssist = fabsf(uprightAccelZG) >= ORIENTATION_ASSIST_MIN_ABS_Z_G;
    driveWantsStraight = wantsStraight;
    driveAssistAllowed = mpuHealthy &&
                         orientationStableForAssist &&
                         millis() >= straightAssistCooldownUntilMs;
    driveDesiredCorrection = 0.0f;
    driveComputeDt = 0.0f;
    driveLaunchAssist = false;
    driveAssistCutout = false;

    float turn = steer;
    setStraightAssistWanted(wantsStraight && mpuHealthy && orientationStableForAssist, throttle);

    straightTrimCorrection = 0.0f;
    if (wantsStraight) {
        straightTrimCorrection = throttle >= 0.0f ? STRAIGHT_DRIFT_TRIM_FWD : STRAIGHT_DRIFT_TRIM_REV;
        turn += straightTrimCorrection;
    }

    if (straightAssistActive) {
        uint32_t nowMs = millis();
        float driveDt = lastDriveComputeMs == 0 ? 0.02f : (float)(nowMs - lastDriveComputeMs) / 1000.0f;
        lastDriveComputeMs = nowMs;
        driveDt = clampFloat(driveDt, 0.001f, 0.050f);
        driveComputeDt = driveDt;

        bool launchAssist = nowMs - straightAssistStartedMs <= STRAIGHT_ASSIST_LAUNCH_MS;
        driveLaunchAssist = launchAssist;
        float rateGain = launchAssist ? GYRO_RATE_GAIN_LAUNCH : GYRO_RATE_GAIN;
        float headingGain = launchAssist ? GYRO_HEADING_GAIN_LAUNCH : GYRO_HEADING_GAIN;
        float correctionLimit = launchAssist ? GYRO_CORRECTION_LIMIT_LAUNCH : GYRO_CORRECTION_LIMIT;
        float desiredCorrection = (-driveYawDps * rateGain) +
                                  (-yawErrorDeg * headingGain);
        desiredCorrection = clampFloat(desiredCorrection, -correctionLimit, correctionLimit);
        driveDesiredCorrection = desiredCorrection;

        bool jamSpin = fabsf(driveYawDps) >= ASSIST_JAM_YAW_RATE_DPS;
        bool jamSaturated = !launchAssist &&
                            fabsf(yawErrorDeg) >= ASSIST_JAM_ERROR_DEG &&
                            fabsf(desiredCorrection) >= correctionLimit * ASSIST_JAM_CORRECTION_RATIO;
        if (jamSpin || jamSaturated) {
            straightAssistCooldownUntilMs = nowMs + ASSIST_JAM_COOLDOWN_MS;
            straightAssistJamRecoveries++;
            resetStraightAssist();
            driveDesiredCorrection = desiredCorrection;
            driveAssistCutout = true;
        } else {
            float filteredCorrection = gyroTurnCorrection +
                                       ((desiredCorrection - gyroTurnCorrection) * GYRO_CORRECTION_FILTER_ALPHA);
            float maxCorrectionStep = GYRO_CORRECTION_SLEW_PER_SEC * driveDt;
            gyroTurnCorrection = clampFloat(filteredCorrection,
                                            gyroTurnCorrection - maxCorrectionStep,
                                            gyroTurnCorrection + maxCorrectionStep);
            turn += gyroTurnCorrection;
        }
    }

    driveTurnCmd = turn;

    float left = throttle + turn;
    float right = throttle - turn;

    float largest = fmaxf(fabsf(left), fabsf(right));
    driveMixScale = largest > 1.0f ? 1.0f / largest : 1.0f;
    if (largest > 1.0f) {
        left /= largest;
        right /= largest;
    }

    targetLeft = clampFloat(left * MAX_DRIVE_OUTPUT, -1.0f, 1.0f);
    targetRight = clampFloat(right * MAX_DRIVE_OUTPUT, -1.0f, 1.0f);
}

void updateDrive(bool rxOk) {
    uint32_t nowMs = millis();
    if (!rxOk) {
        bool holdLastCommandForGlitch = armed &&
                                        lastDriveRxOkMs > 0 &&
                                        nowMs - lastDriveRxOkMs <= DRIVE_RX_GLITCH_HOLD_MS &&
                                        validFrameCount > 0 &&
                                        !(IBUS_HELD_COMMAND_FAILSAFE_ENABLED && ibusHeldFailsafe);
        if (holdLastCommandForGlitch) {
            if (!driveRxFaultActive) {
                Serial.println("RX GLITCH: holding last drive command briefly.");
                driveRxFaultCount++;
            }
            driveRxFaultActive = true;
            setDriversEnabled(true);
            updateMotorOutputs(true);
            return;
        }

        bool hadDriveControl = armed || lastDriveRxOkMs > 0;
        if (hadDriveControl && !driveRxFaultActive) {
            Serial.println("FAILSAFE: iBUS lost or invalid. Motors disabled until signal returns.");
            driveRxFaultCount++;
        }
        driveRxFaultActive = hadDriveControl;
        centeredSinceMs = 0;
        emergencyStopMotors();
        return;
    }

    lastDriveRxOkMs = nowMs;
    if (driveRxFaultActive) {
        Serial.println("RX OK: motors re-enabled without re-arming.");
    }
    driveRxFaultActive = false;
    updateArming(rxOk);

    if (armed) {
        setDriversEnabled(true);
    } else {
        setDriversEnabled(false);
    }

    computeDriveTargets(rxOk);
    updateMotorOutputs(armed);
}

// =============================================================
// DEBUG / SERIAL
// =============================================================

void printPinTriple(const char *label, int enPin, int rpwmPin, int lpwmPin) {
    Serial.print(label);
    Serial.print(" EN=GPIO");
    Serial.print(enPin);
    Serial.print(" RPWM=GPIO");
    Serial.print(rpwmPin);
    Serial.print(" LPWM=GPIO");
    Serial.println(lpwmPin);
}

void printConfig() {
    Serial.println();
    Serial.println("=== Battlebot Pin Config ===");
    Serial.print(">>> FIRMWARE FOR BOT ");
    Serial.print(BOT_PROFILE);
    Serial.println(" <<<  (one wheel dead? flash the other bot's build)");
    printPinTriple("Right BTS7960:", RIGHT_EN_PIN, RIGHT_RPWM_PIN, RIGHT_LPWM_PIN);
    printPinTriple("Left  BTS7960:", LEFT_EN_PIN, LEFT_RPWM_PIN, LEFT_LPWM_PIN);
    Serial.println("MPU6050: SDA=GPIO8 SCL=GPIO9");
    Serial.println("iBUS RX: GPIO47");
    Serial.println("Servo signal: GPIO13 controlled by CH3, endpoints by CH5/CH6");
    Serial.println("Servo endpoint knobs: 1000=0 deg, 1500=90 deg, 2000=180 deg");
    Serial.print("Auto self-right: CH4 trim centered = ON, trimmed past +-");
    Serial.print(CH4_SELF_RIGHT_OFF_BEYOND_US);
    Serial.print("us = OFF. Fires after ");
    Serial.print(AUTO_SELF_RIGHT_DELAY_MS);
    Serial.println(" ms upside down.");
    Serial.println("Commands: g=cal guide, f=forward, v=reverse, l=left, r=right, q=cancel, b=raw log");
    Serial.println("Also: p=config, i=iBUS debug, h=raw header, t=tuning, c=recal gyro, x=stop, s=status line on/off");
    Serial.println("============================");
    Serial.println();
}

// One short line per second so you can see the CH4 switch, flip state and
// motor output without the full blackbox log.
void printStatusLine(bool rxOk) {
    if (!statusLineEnabled || blackboxEnabled) return;
    if (calibrationMode != CAL_NONE) return;

    uint32_t nowMs = millis();
    if (nowMs - lastStatusMs < 1000) return;
    lastStatusMs = nowMs;

    Serial.print("STATUS bot=");
    Serial.print(BOT_PROFILE);
    Serial.print(" rx=");
    Serial.print(rxOk ? 1 : 0);
    Serial.print(" armed=");
    Serial.print(armed ? 1 : 0);
    Serial.print(" ch1=");
    Serial.print(channels[0]);
    Serial.print(" ch2=");
    Serial.print(channels[1]);
    Serial.print(" ch3=");
    Serial.print(channels[2]);
    Serial.print(" ch4=");
    Serial.print(channels[3]);
    Serial.print(" selfRight=");
    Serial.print(selfRightStateLabel());
    Serial.print(" flip=");
    Serial.print(!mpuHealthy ? "NO_MPU" : (botUpsideDown ? "UPSIDE_DOWN" : "UP"));
    Serial.print(" servo=");
    Serial.print(lastServoAngle);
    Serial.print(" lim=");
    Serial.print(servoLowerLimitAngle());
    Serial.print("-");
    Serial.print(servoUpperLimitAngle());
    Serial.print(" pwmL=");
    Serial.print(signedDutyForCommand(currentLeft, LEFT_MOTOR_INVERTED));
    Serial.print(" pwmR=");
    Serial.print(signedDutyForCommand(currentRight, RIGHT_MOTOR_INVERTED));
    Serial.print(" yaw=");
    Serial.println(driveYawDps, 1);
}

void printCsvInt(int32_t value) {
    Serial.print(',');
    Serial.print(value);
}

void printCsvUint(uint32_t value) {
    Serial.print(',');
    Serial.print(value);
}

void printCsvFloat(float value, uint8_t digits) {
    Serial.print(',');
    Serial.print(value, digits);
}

void printCsvText(const char *value) {
    Serial.print(',');
    Serial.print(value);
}

const char *driveModeLabel() {
    if (fabsf(driveThrottleCmd) < STOP_INPUT_DEADBAND &&
        fabsf(driveSteerCmd) < STOP_INPUT_DEADBAND) {
        return "STOP";
    }

    if (fabsf(driveThrottleCmd) >= STRAIGHT_THROTTLE_MIN &&
        fabsf(driveSteerCmd) <= STRAIGHT_STEER_MAX) {
        return driveThrottleCmd >= 0.0f ? "FWD" : "REV";
    }

    if (fabsf(driveThrottleCmd) < STRAIGHT_THROTTLE_MIN) {
        return driveSteerCmd >= 0.0f ? "TURN_R" : "TURN_L";
    }

    if (driveThrottleCmd >= 0.0f) {
        return driveSteerCmd >= 0.0f ? "FWD_R" : "FWD_L";
    }

    return driveSteerCmd >= 0.0f ? "REV_R" : "REV_L";
}

void printBlackboxHeader() {
    Serial.println("BBH,seq,ms,rx,armed,drivers,mode,ch1,ch2,ch3,ch5,ch6,servoLow,servoHigh,servoAngle,thrRaw,steerRaw,thrCmd,steerCmd,turnCmd,mixScale,targetL,targetR,currentL,currentR,pwmL,pwmR,gyroZ,yawRate,yawErr,corrWanted,corrApplied,trim,wantStraight,assist,assistAllowed,launch,assistCut,jamCount,dt,azG,aMag,mpuOk,mpuStable,flip,ibusAge,frames,rxFault");
    blackboxHeaderPrinted = true;
}

void printBlackboxTuning() {
    Serial.print("# BBTUNE,pwmMin=");
    Serial.print(PWM_MIN_MOVING);
    Serial.print(",rampUp=");
    Serial.print(RAMP_UP_PER_SEC, 3);
    Serial.print(",rampDown=");
    Serial.print(RAMP_DOWN_PER_SEC, 3);
    Serial.print(",straightThrottleMin=");
    Serial.print(STRAIGHT_THROTTLE_MIN, 3);
    Serial.print(",straightSteerMax=");
    Serial.print(STRAIGHT_STEER_MAX, 3);
    Serial.print(",rateGain=");
    Serial.print(GYRO_RATE_GAIN, 5);
    Serial.print(",headingGain=");
    Serial.print(GYRO_HEADING_GAIN, 5);
    Serial.print(",rateGainLaunch=");
    Serial.print(GYRO_RATE_GAIN_LAUNCH, 5);
    Serial.print(",headingGainLaunch=");
    Serial.print(GYRO_HEADING_GAIN_LAUNCH, 5);
    Serial.print(",corrLimit=");
    Serial.print(GYRO_CORRECTION_LIMIT, 3);
    Serial.print(",corrLimitLaunch=");
    Serial.print(GYRO_CORRECTION_LIMIT_LAUNCH, 3);
    Serial.print(",corrFilter=");
    Serial.print(GYRO_CORRECTION_FILTER_ALPHA, 3);
    Serial.print(",corrSlew=");
    Serial.print(GYRO_CORRECTION_SLEW_PER_SEC, 3);
    Serial.print(",trim=");
    Serial.print(STRAIGHT_DRIFT_TRIM_FWD, 5);
    Serial.print(",trimRev=");
    Serial.println(STRAIGHT_DRIFT_TRIM_REV, 5);
}

void printIbusDebug() {
    Serial.println();
    Serial.println("=== iBUS Debug ===");
    Serial.print("RX pin GPIO");
    Serial.println(IBUS_RX_PIN);
    Serial.print("raw bytes=");
    Serial.println(rawIbusByteCount);
    Serial.print("candidate frames=");
    Serial.println(ibusCandidateFrames);
    Serial.print("valid frames=");
    Serial.println(validFrameCount);
    Serial.print("checksum fails=");
    Serial.println(ibusChecksumFails);
    Serial.print("header resets=");
    Serial.println(ibusHeaderResets);
    Serial.print("serial restarts=");
    Serial.println(ibusSerialRestarts);
    Serial.print("held failsafe=");
    Serial.println(ibusHeldFailsafe ? "YES" : "NO");
    Serial.print("held failsafe count=");
    Serial.println(ibusHeldFailsafeCount);
    Serial.print("held command age ms=");
    Serial.println(lastIbusCommandChangeMs > 0 ? millis() - lastIbusCommandChangeMs : 0);
    Serial.print("drive rx faults=");
    Serial.println(driveRxFaultCount);
    Serial.print("last frame age ms=");
    Serial.println(validFrameCount > 0 ? millis() - lastIbusFrameMs : 999999UL);
    Serial.print("CH1=");
    Serial.print(channels[0]);
    Serial.print(" CH2=");
    Serial.print(channels[1]);
    Serial.print(" CH3=");
    Serial.print(channels[2]);
    Serial.print(" CH5=");
    Serial.print(channels[4]);
    Serial.print(" CH6=");
    Serial.println(channels[5]);
    Serial.print("servo endpoints: CH5=");
    Serial.print(servoCh5EndpointAngle());
    Serial.print("deg CH6=");
    Serial.print(servoCh6EndpointAngle());
    Serial.print("deg range=");
    Serial.print(servoLowerLimitAngle());
    Serial.print("-");
    Serial.print(servoUpperLimitAngle());
    Serial.print("deg last=");
    Serial.print(lastServoAngle);
    Serial.println("deg");
    Serial.println("==================");
    Serial.println();
}

const char *calibrationModeName(CalibrationMode mode) {
    switch (mode) {
        case CAL_FORWARD: return "FWD";
        case CAL_REVERSE: return "REV";
        case CAL_TURN_LEFT: return "TURN_L";
        case CAL_TURN_RIGHT: return "TURN_R";
        default: return "NONE";
    }
}

uint32_t calibrationCaptureDurationMs(CalibrationMode mode) {
    if (mode == CAL_TURN_LEFT || mode == CAL_TURN_RIGHT) return CALIBRATION_TURN_CAPTURE_MS;
    return CALIBRATION_STRAIGHT_CAPTURE_MS;
}

void printCalibrationGuide() {
    Serial.println();
    Serial.println("=== Guided Calibration ===");
    Serial.println("Raw BB logging is OFF by default. Use it only if we need full detail.");
    Serial.println("Type one command, then move the stick when prompted:");
    Serial.println("  f = forward straight capture, 5 seconds");
    Serial.println("  v = reverse straight capture, 5 seconds");
    Serial.println("  l = left turn capture, 2.5 seconds");
    Serial.println("  r = right turn capture, 2.5 seconds");
    Serial.println("  q = cancel capture, b = toggle raw BB log");
    Serial.println("For f/v: keep steering centered and use about 50-80% throttle.");
    Serial.println("Send me all CALTUNE/CALH/CALD/CALS lines plus what the bot physically did.");
    Serial.println("==========================");
    Serial.println();
}

void printCalibrationTuning() {
    Serial.print("# CALTUNE,pwmMin=");
    Serial.print(PWM_MIN_MOVING);
    Serial.print(",rampUp=");
    Serial.print(RAMP_UP_PER_SEC, 3);
    Serial.print(",rampDown=");
    Serial.print(RAMP_DOWN_PER_SEC, 3);
    Serial.print(",straightThrottleMin=");
    Serial.print(STRAIGHT_THROTTLE_MIN, 3);
    Serial.print(",straightSteerMax=");
    Serial.print(STRAIGHT_STEER_MAX, 3);
    Serial.print(",rateGain=");
    Serial.print(GYRO_RATE_GAIN, 5);
    Serial.print(",headingGain=");
    Serial.print(GYRO_HEADING_GAIN, 5);
    Serial.print(",rateGainLaunch=");
    Serial.print(GYRO_RATE_GAIN_LAUNCH, 5);
    Serial.print(",headingGainLaunch=");
    Serial.print(GYRO_HEADING_GAIN_LAUNCH, 5);
    Serial.print(",corrLimit=");
    Serial.print(GYRO_CORRECTION_LIMIT, 3);
    Serial.print(",corrLimitLaunch=");
    Serial.print(GYRO_CORRECTION_LIMIT_LAUNCH, 3);
    Serial.print(",corrFilter=");
    Serial.print(GYRO_CORRECTION_FILTER_ALPHA, 3);
    Serial.print(",corrSlew=");
    Serial.print(GYRO_CORRECTION_SLEW_PER_SEC, 3);
    Serial.print(",trim=");
    Serial.print(STRAIGHT_DRIFT_TRIM_FWD, 5);
    Serial.print(",trimRev=");
    Serial.println(STRAIGHT_DRIFT_TRIM_REV, 5);
}

void resetCalibrationStats() {
    calibrationSamples = 0;
    calibrationAssistSamples = 0;
    calibrationMpuStableSamples = 0;
    calibrationSumThrottle = 0.0f;
    calibrationSumSteer = 0.0f;
    calibrationSumYawRate = 0.0f;
    calibrationSumAbsYawRate = 0.0f;
    calibrationSumYawError = 0.0f;
    calibrationSumCorrWanted = 0.0f;
    calibrationSumCorrApplied = 0.0f;
    calibrationSumTargetLeft = 0.0f;
    calibrationSumTargetRight = 0.0f;
    calibrationSumCurrentLeft = 0.0f;
    calibrationSumCurrentRight = 0.0f;
    calibrationSumPwmLeft = 0.0f;
    calibrationSumPwmRight = 0.0f;
    calibrationPeakAbsYawRate = 0.0f;
    calibrationPeakAbsYawError = 0.0f;
    calibrationPeakAbsCorrection = 0.0f;
    calibrationFinalYawError = 0.0f;
}

bool calibrationInputMatches(CalibrationMode mode) {
    switch (mode) {
        case CAL_FORWARD:
            return driveThrottleCmd >= CALIBRATION_MIN_STRAIGHT_THROTTLE &&
                   fabsf(driveSteerCmd) <= CALIBRATION_MAX_STRAIGHT_STEER;
        case CAL_REVERSE:
            return driveThrottleCmd <= -CALIBRATION_MIN_STRAIGHT_THROTTLE &&
                   fabsf(driveSteerCmd) <= CALIBRATION_MAX_STRAIGHT_STEER;
        case CAL_TURN_LEFT:
            return driveSteerCmd <= -CALIBRATION_MIN_TURN_STEER &&
                   fabsf(driveThrottleCmd) <= CALIBRATION_MAX_TURN_THROTTLE;
        case CAL_TURN_RIGHT:
            return driveSteerCmd >= CALIBRATION_MIN_TURN_STEER &&
                   fabsf(driveThrottleCmd) <= CALIBRATION_MAX_TURN_THROTTLE;
        default:
            return false;
    }
}

void printCalibrationPrompt() {
    Serial.print("# CAL WAIT mode=");
    Serial.print(calibrationModeName(calibrationMode));
    Serial.print(" armed=");
    Serial.print(armed ? 1 : 0);
    Serial.print(" rx=");
    Serial.print(receiverHealthy() ? 1 : 0);
    Serial.print(" thr=");
    Serial.print(driveThrottleCmd, 3);
    Serial.print(" steer=");
    Serial.print(driveSteerCmd, 3);
    Serial.println(" move stick now");
}

void beginCalibration(CalibrationMode mode) {
    blackboxEnabled = false;
    calibrationMode = mode;
    calibrationRecording = false;
    calibrationStartMs = 0;
    calibrationLastPromptMs = 0;
    calibrationLastPrintMs = 0;
    calibrationStartJamCount = straightAssistJamRecoveries;
    resetCalibrationStats();

    Serial.println();
    Serial.print("# CAL READY mode=");
    Serial.print(calibrationModeName(mode));
    Serial.print(" durationMs=");
    Serial.print(calibrationCaptureDurationMs(mode));
    Serial.println(" rawBB=0");
    if (mode == CAL_FORWARD) {
        Serial.println("# CAL ACTION center steering, push FORWARD 50-80%, hold until done");
    } else if (mode == CAL_REVERSE) {
        Serial.println("# CAL ACTION center steering, pull BACKWARD 50-80%, hold until done");
    } else if (mode == CAL_TURN_LEFT) {
        Serial.println("# CAL ACTION throttle centered, steer LEFT, hold until done");
    } else if (mode == CAL_TURN_RIGHT) {
        Serial.println("# CAL ACTION throttle centered, steer RIGHT, hold until done");
    }
}

void cancelCalibration() {
    if (calibrationMode == CAL_NONE) {
        Serial.println("# CAL no active capture");
        return;
    }

    Serial.print("# CAL CANCEL mode=");
    Serial.println(calibrationModeName(calibrationMode));
    calibrationMode = CAL_NONE;
    calibrationRecording = false;
}

void startCalibrationRecording() {
    calibrationRecording = true;
    calibrationStartMs = millis();
    calibrationLastPrintMs = 0;
    calibrationStartJamCount = straightAssistJamRecoveries;
    resetCalibrationStats();

    printCalibrationTuning();
    Serial.print("# CAL START mode=");
    Serial.print(calibrationModeName(calibrationMode));
    Serial.print(" durationMs=");
    Serial.println(calibrationCaptureDurationMs(calibrationMode));
    Serial.println("CALH,mode,tMs,thr,steer,yawRate,yawErr,corrWanted,corrApplied,targetL,targetR,currentL,currentR,pwmL,pwmR,assist,azG,aMag,mpuStable,jam");
}

void addCalibrationSample() {
    int leftDuty = signedDutyForCommand(currentLeft, LEFT_MOTOR_INVERTED);
    int rightDuty = signedDutyForCommand(currentRight, RIGHT_MOTOR_INVERTED);

    calibrationSamples++;
    calibrationSumThrottle += driveThrottleCmd;
    calibrationSumSteer += driveSteerCmd;
    calibrationSumYawRate += driveYawDps;
    calibrationSumAbsYawRate += fabsf(driveYawDps);
    calibrationSumYawError += yawErrorDeg;
    calibrationSumCorrWanted += driveDesiredCorrection;
    calibrationSumCorrApplied += gyroTurnCorrection;
    calibrationSumTargetLeft += targetLeft;
    calibrationSumTargetRight += targetRight;
    calibrationSumCurrentLeft += currentLeft;
    calibrationSumCurrentRight += currentRight;
    calibrationSumPwmLeft += (float)leftDuty;
    calibrationSumPwmRight += (float)rightDuty;
    calibrationPeakAbsYawRate = fmaxf(calibrationPeakAbsYawRate, fabsf(driveYawDps));
    calibrationPeakAbsYawError = fmaxf(calibrationPeakAbsYawError, fabsf(yawErrorDeg));
    calibrationPeakAbsCorrection = fmaxf(calibrationPeakAbsCorrection, fabsf(gyroTurnCorrection));
    calibrationFinalYawError = yawErrorDeg;
    if (straightAssistActive) calibrationAssistSamples++;
    if (mpuMotionReliable) calibrationMpuStableSamples++;
}

void printCalibrationSample(uint32_t elapsedMs) {
    int leftDuty = signedDutyForCommand(currentLeft, LEFT_MOTOR_INVERTED);
    int rightDuty = signedDutyForCommand(currentRight, RIGHT_MOTOR_INVERTED);

    Serial.print("CALD,");
    Serial.print(calibrationModeName(calibrationMode));
    Serial.print(',');
    Serial.print(elapsedMs);
    Serial.print(',');
    Serial.print(driveThrottleCmd, 3);
    Serial.print(',');
    Serial.print(driveSteerCmd, 3);
    Serial.print(',');
    Serial.print(driveYawDps, 2);
    Serial.print(',');
    Serial.print(yawErrorDeg, 2);
    Serial.print(',');
    Serial.print(driveDesiredCorrection, 4);
    Serial.print(',');
    Serial.print(gyroTurnCorrection, 4);
    Serial.print(',');
    Serial.print(targetLeft, 3);
    Serial.print(',');
    Serial.print(targetRight, 3);
    Serial.print(',');
    Serial.print(currentLeft, 3);
    Serial.print(',');
    Serial.print(currentRight, 3);
    Serial.print(',');
    Serial.print(leftDuty);
    Serial.print(',');
    Serial.print(rightDuty);
    Serial.print(',');
    Serial.print(straightAssistActive ? 1 : 0);
    Serial.print(',');
    Serial.print(uprightAccelZG, 3);
    Serial.print(',');
    Serial.print(accelMagnitudeG, 3);
    Serial.print(',');
    Serial.print(mpuMotionReliable ? 1 : 0);
    Serial.print(',');
    Serial.println(straightAssistJamRecoveries - calibrationStartJamCount);
}

void finishCalibration() {
    float samples = calibrationSamples > 0 ? (float)calibrationSamples : 1.0f;

    Serial.print("CALS,mode=");
    Serial.print(calibrationModeName(calibrationMode));
    Serial.print(",samples=");
    Serial.print(calibrationSamples);
    Serial.print(",durationMs=");
    Serial.print(millis() - calibrationStartMs);
    Serial.print(",avgThr=");
    Serial.print(calibrationSumThrottle / samples, 4);
    Serial.print(",avgSteer=");
    Serial.print(calibrationSumSteer / samples, 4);
    Serial.print(",avgYawRate=");
    Serial.print(calibrationSumYawRate / samples, 4);
    Serial.print(",avgAbsYawRate=");
    Serial.print(calibrationSumAbsYawRate / samples, 4);
    Serial.print(",finalYawErr=");
    Serial.print(calibrationFinalYawError, 4);
    Serial.print(",avgYawErr=");
    Serial.print(calibrationSumYawError / samples, 4);
    Serial.print(",peakAbsYawErr=");
    Serial.print(calibrationPeakAbsYawError, 4);
    Serial.print(",avgCorrWanted=");
    Serial.print(calibrationSumCorrWanted / samples, 5);
    Serial.print(",avgCorrApplied=");
    Serial.print(calibrationSumCorrApplied / samples, 5);
    Serial.print(",peakAbsCorr=");
    Serial.print(calibrationPeakAbsCorrection, 5);
    Serial.print(",avgTargetL=");
    Serial.print(calibrationSumTargetLeft / samples, 4);
    Serial.print(",avgTargetR=");
    Serial.print(calibrationSumTargetRight / samples, 4);
    Serial.print(",avgCurrentL=");
    Serial.print(calibrationSumCurrentLeft / samples, 4);
    Serial.print(",avgCurrentR=");
    Serial.print(calibrationSumCurrentRight / samples, 4);
    Serial.print(",avgPwmL=");
    Serial.print(calibrationSumPwmLeft / samples, 2);
    Serial.print(",avgPwmR=");
    Serial.print(calibrationSumPwmRight / samples, 2);
    Serial.print(",assistPct=");
    Serial.print((100.0f * (float)calibrationAssistSamples) / samples, 1);
    Serial.print(",mpuStablePct=");
    Serial.print((100.0f * (float)calibrationMpuStableSamples) / samples, 1);
    Serial.print(",jamDelta=");
    Serial.println(straightAssistJamRecoveries - calibrationStartJamCount);
    Serial.println("# CAL DONE send CALTUNE/CALH/CALD/CALS lines and note physical drift left/right");

    calibrationMode = CAL_NONE;
    calibrationRecording = false;
}

void updateCalibration(bool rxOk) {
    if (calibrationMode == CAL_NONE) return;

    uint32_t nowMs = millis();
    if (!rxOk || !armed) {
        if (nowMs - calibrationLastPromptMs >= CALIBRATION_PROMPT_INTERVAL_MS) {
            calibrationLastPromptMs = nowMs;
            Serial.println("# CAL WAIT receiver valid and CH1/CH2 centered/armed first");
        }
        return;
    }

    if (!calibrationRecording) {
        if (calibrationInputMatches(calibrationMode)) {
            startCalibrationRecording();
            return;
        }

        if (nowMs - calibrationLastPromptMs >= CALIBRATION_PROMPT_INTERVAL_MS) {
            calibrationLastPromptMs = nowMs;
            printCalibrationPrompt();
        }
        return;
    }

    uint32_t elapsedMs = nowMs - calibrationStartMs;
    addCalibrationSample();

    if (calibrationLastPrintMs == 0 ||
        nowMs - calibrationLastPrintMs >= CALIBRATION_SAMPLE_INTERVAL_MS) {
        calibrationLastPrintMs = nowMs;
        printCalibrationSample(elapsedMs);
    }

    if (elapsedMs >= calibrationCaptureDurationMs(calibrationMode)) {
        finishCalibration();
    }
}

void handleSerial() {
    while (Serial.available()) {
        char cmd = Serial.read();
        if (cmd == '\n' || cmd == '\r') continue;

        switch (cmd) {
            case 'g':
                printCalibrationGuide();
                break;
            case 'f':
                beginCalibration(CAL_FORWARD);
                break;
            case 'v':
                beginCalibration(CAL_REVERSE);
                break;
            case 'l':
                beginCalibration(CAL_TURN_LEFT);
                break;
            case 'r':
                beginCalibration(CAL_TURN_RIGHT);
                break;
            case 'q':
                cancelCalibration();
                break;
            case 'p':
                printConfig();
                break;
            case 'i':
                printIbusDebug();
                break;
            case 'b':
                blackboxEnabled = !blackboxEnabled;
                Serial.print("# BLACKBOX enabled=");
                Serial.println(blackboxEnabled ? 1 : 0);
                if (blackboxEnabled) printBlackboxHeader();
                break;
            case 'h':
                printBlackboxHeader();
                break;
            case 't':
                printBlackboxTuning();
                break;
            case 'c':
                emergencyStopMotors();
                armed = false;
                centeredSinceMs = 0;
                calibrateGyro();
                Serial.println("Re-arm by centering CH1/CH2.");
                break;
            case 's':
                statusLineEnabled = !statusLineEnabled;
                Serial.print("# STATUS line enabled=");
                Serial.println(statusLineEnabled ? 1 : 0);
                break;
            case 'x':
                emergencyStopMotors();
                armed = false;
                centeredSinceMs = 0;
                Serial.println("Emergency stop. Re-arm by centering CH1/CH2.");
                break;
            default:
                break;
        }
    }
}

void printTelemetry(bool rxOk) {
    if (!blackboxEnabled) return;
    if (calibrationMode != CAL_NONE) return;

    uint32_t nowMs = millis();
    if (nowMs - lastTelemetryMs < TELEMETRY_INTERVAL_MS) return;
    lastTelemetryMs = nowMs;

    if (!blackboxHeaderPrinted) printBlackboxHeader();

    uint32_t ibusAge = validFrameCount > 0 ? nowMs - lastIbusFrameMs : 999999UL;
    int leftDuty = signedDutyForCommand(currentLeft, LEFT_MOTOR_INVERTED);
    int rightDuty = signedDutyForCommand(currentRight, RIGHT_MOTOR_INVERTED);

    Serial.print("BB");
    printCsvUint(blackboxRow++);
    printCsvUint(nowMs);
    printCsvInt(rxOk ? 1 : 0);
    printCsvInt(armed ? 1 : 0);
    printCsvInt(driversEnabled ? 1 : 0);
    printCsvText(driveModeLabel());
    printCsvInt(channels[0]);
    printCsvInt(channels[1]);
    printCsvInt(channels[2]);
    printCsvInt(channels[4]);
    printCsvInt(channels[5]);
    printCsvInt(servoLowerLimitAngle());
    printCsvInt(servoUpperLimitAngle());
    printCsvInt(lastServoAngle);
    printCsvFloat(driveThrottleRaw, 3);
    printCsvFloat(driveSteerRaw, 3);
    printCsvFloat(driveThrottleCmd, 3);
    printCsvFloat(driveSteerCmd, 3);
    printCsvFloat(driveTurnCmd, 3);
    printCsvFloat(driveMixScale, 3);
    printCsvFloat(targetLeft, 3);
    printCsvFloat(targetRight, 3);
    printCsvFloat(currentLeft, 3);
    printCsvFloat(currentRight, 3);
    printCsvInt(leftDuty);
    printCsvInt(rightDuty);
    printCsvFloat(gyroZDps, 2);
    printCsvFloat(driveYawDps, 2);
    printCsvFloat(yawErrorDeg, 2);
    printCsvFloat(driveDesiredCorrection, 4);
    printCsvFloat(gyroTurnCorrection, 4);
    printCsvFloat(straightTrimCorrection, 4);
    printCsvInt(driveWantsStraight ? 1 : 0);
    printCsvInt(straightAssistActive ? 1 : 0);
    printCsvInt(driveAssistAllowed ? 1 : 0);
    printCsvInt(driveLaunchAssist ? 1 : 0);
    printCsvInt(driveAssistCutout ? 1 : 0);
    printCsvUint(straightAssistJamRecoveries);
    printCsvFloat(driveComputeDt, 4);
    printCsvFloat(uprightAccelZG, 3);
    printCsvFloat(accelMagnitudeG, 3);
    printCsvInt(mpuHealthy ? 1 : 0);
    printCsvInt(mpuMotionReliable ? 1 : 0);
    printCsvText(botUpsideDown ? "INV" : "UP");
    printCsvUint(ibusAge);
    printCsvUint(validFrameCount);
    printCsvInt(driveRxFaultActive ? 1 : 0);
    Serial.println();
}

// =============================================================
// SETUP / LOOP
// =============================================================

void setupPins() {
    pinMode(LEFT_RPWM_PIN, OUTPUT);
    pinMode(LEFT_LPWM_PIN, OUTPUT);
    pinMode(RIGHT_RPWM_PIN, OUTPUT);
    pinMode(RIGHT_LPWM_PIN, OUTPUT);
    pinMode(LEFT_EN_PIN, OUTPUT);
    pinMode(RIGHT_EN_PIN, OUTPUT);

    setupMotorPwm();
    stopPwmPins();
    digitalWrite(LEFT_EN_PIN, LOW);
    digitalWrite(RIGHT_EN_PIN, LOW);
    driversEnabled = false;
}

void setup() {
    Serial.setTxBufferSize(1024);  // logging no longer stalls the control loop
    Serial.begin(115200);
    delay(SETUP_BOOT_DELAY_MS);

    for (uint8_t i = 0; i < IBUS_MAX_CHANNELS; i++) channels[i] = 1500;

    setupPins();
    initIbus();
    initServo();
    initMpu();

    printConfig();
    printCalibrationGuide();
    Serial.println("Waiting for receiver. Center CH1/CH2 to arm motors.");
}

void loop() {
    readIbus();
    handleSerial();
    updateGyro();

    bool rxOk = receiverHealthy();
    bool servoRxOk = servoReceiverHealthy();
    updateServo(servoRxOk);
    updateDrive(rxOk);
    updateCalibration(rxOk);
    printTelemetry(rxOk);
    printStatusLine(rxOk);
}
