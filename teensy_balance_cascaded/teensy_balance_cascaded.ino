/*
 * BALANCE ROBOT - CASCADED VELOCITY CONTROL (Phase 1)
 * 
 * ARCHITECTURE: Cascaded PID (Velocity → Angle → Motor Current)
 * - Phase 1: Velocity control loop added to working single-loop balance
 * - Velocity PID output adjusts angle setpoint
 * - Angle PID maintains balance (inherited from single-loop)
 * 
 * CONTROL FLOW:
 * 1. Read IMU roll angle
 * 2. Read VESC encoder RPM → convert to velocity (m/s)
 * 3. Velocity PID: velocity error → angle setpoint offset
 * 4. Angle PID: (baseSetpoint + angleSetpointFromVel) → motor current
 * 5. Send current to motors
 * 
 * When velocitySetpoint = 0.0: Robot balances in place (like single-loop)
 * When velocitySetpoint > 0.0: Robot tilts forward and moves forward
 *
 * === CHANGED ===
 * FORCE_SINGLE_LOOP_MODE: set to 1 to disable velocity loop at compile time (pure angle PID = single-loop).
 * useVelocityLoop: runtime flag (default false); 'v' toggles. When false, angleSetpoint = baseSetpoint exactly.
 */

// Set to 1 to behave exactly like single-loop (velocity loop never active)
#define FORCE_SINGLE_LOOP_MODE 0

#include <Wire.h>
#include <string.h>
#include <Adafruit_BNO08x.h>
#include <VescUart.h>
#include <PID_v1.h>
#include <EEPROM.h>
#include "balance_state_logic.h"
#include "fast_recorder.h"
#include "drive_link.h"

// Never auto-pulse RST on timeout; capture passive state after motor stop.
#define IMU_DIAG_PULSE_RST_ON_TIMEOUT 0

// Global objects
const int8_t BNO085_RST_PIN = 17;  // Teensy pin 17 → BNO085 RST (active-low). Set to -1 if not wired.
const int8_t BNO085_INT_PIN = 20;  // H_INTN: active-low, 10kΩ pull-up to 3.3V
Adafruit_BNO08x bno08x(BNO085_RST_PIN);
sh2_SensorValue_t sensorValue;
VescUart vescLeft;
VescUart vescRight;
IntervalTimer anglePIDTimer;

// IMU data
bool imuWorking = false;
unsigned long startupResetGraceUntilMs = 0;
bool imuSettledSinceBoot = false;
bool firstImuDataReceived = false;
unsigned long firstImuDataTime = 0;
// IMU_SETTLE_MS now defined in balance_state_logic.h
const unsigned long IMU_DATA_TIMEOUT_MS = 100;
volatile bool imuDataFresh = false;
bool imuTimeoutActive = false;
float pitch = 0.0;
volatile float yaw = 0.0f;
volatile float roll = 0.0f;
volatile bool newImuData = false;
volatile float gyroYawRaw = 0.0f;     // rad/s, straight from the sensor. Logged to check its sign, not used for control
volatile float gyroRollRate = 0.0f;   // rad/s, same sign as increasing roll (angle-loop D)
// Gyro X = sensor-frame roll axis (matches quaternion roll). Upside-down mount
// adds +180° to roll (offset only) and negates pitch/gyro Y; it does not flip gyro X.
const float GYRO_ROLL_RATE_SIGN = 1.0f;
// Adafruit BNO085 STEMMA QT mount is rotated 180° in yaw relative to the earlier GY-BNO085;
// negating both roll/pitch and gyro X/Y restores the original robot body frame so Kp, gyro Kd,
// motor direction signs, and wheel velocity signs stay consistent.
const float IMU_MOUNT_YAW180_SIGN = -1.0f;

// VESC communication tracking (for diagnostics)
unsigned long vescFailCount = 0;
unsigned long vescSuccessCount = 0;

// VELOCITY CONTROL LOOP (Outer Loop - Phase 1)
double velocitySetpoint = 0.0;        // Target velocity (m/s)
double velocityInput;                  // Current velocity from encoders (m/s)
double angleSetpointFromVel = 0.0;    // Output: angle setpoint offset (degrees)

// Velocity PID Gains - Start conservative (P only for tuning, no integral, no derivative)
double Kp_vel = 1.0;    // Proportional gain (increased significantly - start at 1.0, then 2.0, 3.0)
double Ki_vel = 0.0;    // Integral gain (KEEP AT 0 for initial tuning)
double Kd_vel = 0.0;    // Derivative gain (ALWAYS 0 - PI only)

// Velocity PID: Input=velocity, Output=angleSetpointFromVel, Setpoint=velocitySetpoint
// DIRECT mode (Phase 0 verified in robot_log_20261228_132651.txt): moving in +Roll gives +velocity.
// To brake +velocity drift (setpoint=0, error<0), DIRECT outputs negative angleFromVel (-Roll braking lean);
// to drive +velocitySetpoint (error>0), DIRECT outputs positive angleFromVel (+Roll forward lean).
PID velocityPID(&velocityInput, &angleSetpointFromVel, &velocitySetpoint, Kp_vel, Ki_vel, Kd_vel, DIRECT);

// Velocity filtering and control
// === CHANGED === Stronger filtering and wider deadband so standstill stays in deadband (VESC ERPM noise).
float filteredVelocity = 0.0;           // EMA + moving-average filtered velocity (m/s)
const float VELOCITY_FILTER_TAU_S = 0.04f; // Smoothing time constant; independent of the VESC reply rate
const float VELOCITY_DEADBAND = 0.02;      // Standstill VESC signal is genuine zero
const float VELOCITY_OUTPUT_MAX = 1.5;    // Maximum velocity PID output (±degrees). Position hold uses POS_HOLD_LEAN_MAX_DEG
const float VELOCITY_SLEW_RATE = 0.15;    // Maximum change per update (degrees)
float lastAngleSetpointFromVel = 0.0;     // For slew rate limiting
// Moving-average buffer (MA=1 eliminates extra phase lag now that VESC ERPM is isolated & clean)
const int VELOCITY_MA_SIZE = 1;
float velocityEmaBuffer[VELOCITY_MA_SIZE];
int velocityEmaIndex = 0;
bool velocityMaFilled = false;

// === CHANGED === Runtime flag: when false, velocity loop is off and angle setpoint = baseSetpoint exactly.
bool useVelocityLoop = false;  // Default false for testing; 'v' toggles. Match single-loop first.

// ANGLE CONTROL LOOP (Inner Loop - from single-loop)
double baseSetpoint = -0.84;  // Field-validated CG lean (robot_log_20260416_232745.txt); EEPROM overrides if saved
volatile float angleSetpoint = 0.0f;   // Active setpoint = baseSetpoint + angleSetpointFromVel (or baseSetpoint when vel loop off)
volatile float angleInput = 0.0f;      // Current roll angle (degrees)
volatile float motorCurrent = 0.0f;    // PID output: motor current (Amps)
volatile float leftMotorCurrent = 0.0f;
volatile float rightMotorCurrent = 0.0f;
volatile bool motorCommandPending = false;
volatile bool safetyCutoffActive = true;
volatile bool pidFrozen = false;

// PID_v1 uses double pointers; keep dedicated PID backing variables and mirror to volatile floats.
double pidAngleSetpoint = 0.0;
double pidAngleInput = 0.0;
double pidMotorCurrent = 0.0;      // PID output plus gyro damping (Amps)
double pidAngleOutput = 0.0;       // PID_v1 output only (P + I); damping is never written back here

// Angle PID defaults tuned to match the filtered single-loop controller.
double Kp = 1.5;    // Field default after PID latch fix (232745); tune on your floor
double Ki = 0.0;    // Integral gain (start 0, add small later if needed)
double Kd = 0.06;   // Gyro-rate D (A per deg/s). PID_v1 Kd is always 0 (4-9).

// Angle input low-pass filter for derivative-noise suppression.
// Alpha = 0.3 gives roughly a 24 Hz cutoff at the 500 Hz angle PID rate.
float angleFilterAlpha = 0.25f;  // Field default: less lag than 0.15 during pushes (232745)

PID balancePID(&pidAngleInput, &pidAngleOutput, &pidAngleSetpoint, Kp, Ki, 0.0, DIRECT);

// YAW CONTROL: Prevents unwanted rotation (from single-loop)
double yawSetpoint = 0.0;    // Target yaw angle (degrees) - initialized when balancing starts
double yawInput;             // Current yaw angle (degrees)
double pidYawOutput = 0.0;   // Raw yaw PID output before gyro rate damping (Amps)
volatile float yawOutput = 0.0f;  // Final yaw differential current after damping & clamp (Amps, atomic 32-bit)
const float YAW_RATE_DAMPING_A_PER_DPS = 0.020f;  // Gyro yaw-rate damping (~zeta 0.85)

// Yaw PID Gains - DISABLED BY DEFAULT
double Kp_yaw = 0.0;   // Proportional gain for yaw (0 = disabled)
double Ki_yaw = 0.0;   // Integral gain for yaw (0 = disabled)
double Kd_yaw = 0.0;   // Derivative gain for yaw (0 = disabled)

PID yawPID(&yawInput, &pidYawOutput, &yawSetpoint, Kp_yaw, Ki_yaw, Kd_yaw, DIRECT);
bool yawControlEnabled = false;  // DISABLED BY DEFAULT

// Velocity measurement from encoders
float leftVelocity = 0.0;   // m/s (persists between VESC reads)
float rightVelocity = 0.0;  // m/s (persists between VESC reads)
float avgVelocity = 0.0;    // m/s
const float WHEEL_DIAMETER = 0.165;  // meters (from VESC XML: si_wheel_diameter=0.165)
const float WHEEL_RADIUS = WHEEL_DIAMETER * 0.5f;
const int MOTOR_POLES = 30;          // Total motor poles (from VESC XML: si_motor_poles=30)
const int POLE_PAIRS = 15;           // Pole pairs (MOTOR_POLES / 2 = 15)
const float GEAR_RATIO = 1.0;        // Gear ratio (from VESC XML: gear_ratio=1, direct drive)
// Convert mechanical RPM to m/s: mps = mech_rpm * pi * wheel_diameter / 60
const float RPM_TO_MPS = (WHEEL_DIAMETER * PI) / 60.0;

// Motor control parameters
// Boot conservative; raise with GUI 'M' / fine 'M' toward the proven hold authority (~2.0 A).
float maxCurrent = 0.5f;

// Stiction (static friction) compensation
// Motors need ~0.55A to overcome static friction and start moving.
// Without this, small PID corrections produce no motion, destabilizing velocity control.
const float MIN_DRIVE_CURRENT = 0.55f;  // Stiction breakaway current (Amps)
const float DRIVE_ZERO_EPS = 0.01f;     // Treat commands below this as true zero (Amps)

// Single-loop parity mode for algorithm A/B isolation:
// when velocity+yaw are OFF, emulate single-loop actuator behavior.
const bool SINGLE_LOOP_PARITY_WHEN_VEL_OFF = false;
const float PARITY_MIN_CURRENT = 0.1f;
// Stage 4A bench safety locks (immutable on Teensy 4.1; overridable only in PC sim tests).
#ifndef BENCH_LOCK_CONST
#define BENCH_LOCK_CONST const
#endif
// True = require both Left and Right VESC UART replies before #ARM/#CLEAR is accepted.
BENCH_LOCK_CONST bool REQUIRE_VESC_LINK_TO_ARM = true;
// Stage 4A Step 2 active: motor output enabled with 0.5 A hard ceiling enforced
// (wheels raised, restrained). Set to false for Step 1 monitor-only (forces 0.0 A).
BENCH_LOCK_CONST bool ALLOW_MOTOR_OUTPUT = true;
// Hard dispatch/EEPROM/tuning ceiling independent of interactive commands.
BENCH_LOCK_CONST float BENCH_HARD_CURRENT_CEILING_A = 5.0f;

// Fine adjust mode (for smaller tuning steps)
bool fineAdjust = false;
// Dry-run mode: keep computing/logging commanded currents but suppress motor commands.
bool motorOutputEnabled = false;
// MOTOR_ARM_MAX_ERROR_DEG and MOTOR_ARM_RAMP_MS now defined in balance_state_logic.h
unsigned long motorArmStartTime = 0;
TipOverLatchState tipoverLatchState;
RemoteKillState remoteKillState;
FaultLatchState faultLatchState;
MotorStopState motorStopState;
LineParserState lineParserState;
CommandTimeoutState cmdTimeoutState;
MotorLinkState motorLinkState;
VescRxParser vescLeftRx;
VescRxParser vescRightRx;
unsigned long lastLeftRxByteMs = 0;
bool leftRxByteSeen = false;
unsigned long lastRightRxByteMs = 0;
bool rightRxByteSeen = false;
VescStatus vescLeftStatus = {0.0f, 0.0f, 0u};
VescStatus vescRightStatus = {0.0f, 0.0f, 0u};
// A GET_VALUES reply is ~79 bytes; the Teensy 4.1 default UART RX buffer is 64.
static BatteryState battery = {};
// Low-battery buzzer: an ACTIVE buzzer module with its own transistor. A bare buzzer draws too much for a Teensy pin.
// Do not use tone() here, because it takes a hardware timer alongside the 500 Hz balance step.
const int8_t BUZZER_PIN = 30;
const uint8_t BUZZER_ON = HIGH;  // LOW for modules marked "low level trigger"
const uint8_t BUZZER_OFF = (BUZZER_ON == HIGH) ? LOW : HIGH;
// Serial7 to the ESP32. Battery status out: Teensy pin 29 (TX7) -> ESP32 GPIO 16 (RX).
// Phone driving in: ESP32 GPIO 17 (TX) -> Teensy pin 28 (RX7), see drive_link.h. Harmless with nothing connected.
#define BATTERY_LINK_SERIAL Serial7
static uint8_t phoneRxMem[256];
static DriveLink phoneDrive = {};
// Whoever drives first after arming keeps the wheel until the motors stop, so the phone and USB #VEL never mix.
enum DriveOwner : uint8_t { DRIVER_NONE = 0, DRIVER_PHONE, DRIVER_USB };
static DriveOwner driveOwner = DRIVER_NONE;
static float driveSpeed = 0.0f;     // m/s asked of position hold right now, after the ramp
static volatile float driveTurnRate = 0.0f;  // rad/s, + left. Phone only: STEER= on USB is still ignored
static bool driveBrakingToStop = false;
static float driveBrakeDir = 0.0f;
static uint8_t vescLeftRxMem[256];
static uint8_t vescRightRxMem[256];
static VescPollState vescLeftPoll = {}, vescRightPoll = {};
static unsigned int vescLeftReplies = 0, vescRightReplies = 0;  // since the last WHEELS: line
// Learns and cancels the left/right drag difference. Key '9' toggles, '5' forgets, 'k' saves.
static WheelMatchState wheelMatch = {};
static bool wheelMatchEnabled = false;
// Position hold: returns to where it was armed. Key '4' toggles; not saved, OFF at boot.
static bool positionHoldEnabled = false;
static PositionHold positionHold = {};
static WheelOdometer leftOdometer = {}, rightOdometer = {};
static inline float robotPositionM() { return 0.5f * (leftOdometer.distance_m + rightOdometer.distance_m); }
uint8_t activeImuAddress = 0x4A;
HostSessionGuard hostSessionGuard;
unsigned long prevLoopStartMs = 0;
unsigned long lastRxCharMs = 0;
unsigned long setupDoneMs = 0;
static char pendingImuDiag[320] = {0};
static bool hasPendingImuDiag = false;
float lastTxLeftA = 0.0f;
float lastTxRightA = 0.0f;
unsigned long lastMotorTxMs = 0;
const float KP_STEP_COARSE = 0.5;
const float KP_STEP_FINE = 0.1;
const float KI_STEP_COARSE = 0.05;
const float KI_STEP_FINE = 0.01;
const float KD_STEP_COARSE = 0.01;   // Kd is sensitive at 500 Hz; coarse 0.01, fine 0.002
const float KD_STEP_FINE = 0.002;
const float SETPOINT_STEP_COARSE = 0.1;
const float SETPOINT_STEP_FINE = 0.02;
const float MAXCURRENT_STEP_COARSE = 0.5;
const float MAXCURRENT_STEP_FINE = 0.1;
const float VELOCITY_STEP_COARSE = 0.1;
const float VELOCITY_STEP_FINE = 0.02;
const float VELOCITY_MAX = 1.0;  // Maximum velocity setpoint (m/s) for safety

// Velocity PID tuning steps
const float KP_YAW_STEP_COARSE = 0.05;  // A per deg of heading error (output clamped by turn_current_cap)
const float KP_YAW_STEP_FINE = 0.01;
const float KP_VEL_STEP_COARSE = 0.05;
const float KP_VEL_STEP_FINE = 0.01;
const float KI_VEL_STEP_COARSE = 0.05;  // Ki_vel is deg of trim per metre rolled; useful range ~0.2-1.0
const float KI_VEL_STEP_FINE = 0.01;
const float KD_VEL_STEP_COARSE = 0.01;
const float KD_VEL_STEP_FINE = 0.002;

// Persistent settings (EEPROM)
struct SavedSettings {
  uint32_t magic;
  float kp;
  float ki;
  float kd;
  float baseSetpoint;
  float maxCurrent;
  float unusedMinCurrent;  // control removed; kept so gains already saved still load
  float kp_vel;
  float ki_vel;
  float kd_vel;
  float kp_yaw;
  float ki_yaw;
  float kd_yaw;
  bool yawControlEnabled;
  float angleFilterAlpha;
};
struct SavedWheelMatch {
  uint32_t magic;
  float trimA;
  uint32_t enabled;
};
const int WHEEL_MATCH_EEPROM_ADDR = 256;
const uint32_t WHEEL_MATCH_MAGIC = 0x57484C31;  // "WHL1"
static void loadWheelMatch();
struct SavedVelLoop {
  uint32_t magic;
  uint32_t enabled;
};
const int VEL_LOOP_EEPROM_ADDR = 288;
const uint32_t VEL_LOOP_MAGIC = 0x56454C31;  // "VEL1"
static_assert(WHEEL_MATCH_EEPROM_ADDR + sizeof(SavedWheelMatch) <= VEL_LOOP_EEPROM_ADDR, "EEPROM slots overlap");
struct SavedPosHold {
  uint32_t magic;
  uint32_t enabled;
};
const int POS_HOLD_EEPROM_ADDR = 304;
const uint32_t POS_HOLD_MAGIC = 0x504F5331;  // "POS1"
static_assert(VEL_LOOP_EEPROM_ADDR + sizeof(SavedVelLoop) <= POS_HOLD_EEPROM_ADDR, "EEPROM slots overlap");
static void setVelocityLoop(bool on);
static bool loadVelocityLoopEnabled();
static bool loadPositionHoldEnabled();
static_assert(sizeof(SavedSettings) <= 256, "SavedSettings overlaps the wheel match slot");
// Bump invalidates EEPROM so flash loads source defaults (not a prior MaxI=2.0 save).
// SETTINGS_MAGIC now defined in balance_state_logic.h: 0xC45C4DF1 (Kp=1.5,Kd=0.06,base=-0.84,Filt=0.25,maxI=0.5 safe ramp)

bool loadSettings();
void saveSettings();
void runAngleControlISR();

// Control mode
enum ControlMode {
  MODE_DIAGNOSTIC,  // Direct angle → current mapping (no PID) - for testing
  MODE_PID          // Normal PID control
};
ControlMode controlMode = MODE_PID;

// Motor direction configuration
// Per-motor direction compensation (for VESC config inversion or wiring differences)
//
// BEST PRACTICES:
// 1. Motor direction signs compensate for VESC inversion or wiring differences
// 2. Velocity signs MUST match motor direction signs (if motor inverted, velocity also inverted)
// 3. Signs are applied AFTER computing control currents (balance, velocity, yaw)
// 4. This ensures correct behavior for all control modes: balance, velocity, and position
//
// CONFIGURATION:
// - If left motor spins backward with positive current: LEFT_MOTOR_DIRECTION_SIGN = -1.0
// - If right motor spins backward with positive current: RIGHT_MOTOR_DIRECTION_SIGN = -1.0
// - Velocity signs must match: LEFT_VELOCITY_SIGN = LEFT_MOTOR_DIRECTION_SIGN (same for right)
//
// See docs/hardware/motor_direction_configuration.md for detailed configuration guide
// Right motor inverted so both wheels spin same direction for balance (per hardware/VESC config).
const float LEFT_MOTOR_DIRECTION_SIGN = 1.0;   // -1.0 if left motor is inverted, 1.0 if normal
const float RIGHT_MOTOR_DIRECTION_SIGN = -1.0; // -1.0: right motor inverted (wheels were opposite; fix for balance)
const float LEFT_VELOCITY_SIGN = 1.0;          // Must match LEFT_MOTOR_DIRECTION_SIGN
const float RIGHT_VELOCITY_SIGN = 1.0;        // Phase 0 (robot_log_20261228_132651.txt): both VESCs report +ERPM in +Roll, -ERPM in -Roll

// I2C Configuration
// Boots at 400 kHz (clean on the floor in robot_log_20261228_172850 to 173023).
// Key '8' switches to 100 kHz while disarmed; a power cycle returns to 400 kHz.
// 400 kHz is the BNO085's I2C maximum, so nothing faster is offered.
const uint32_t I2C_CLOCK_STANDARD_HZ = 100000;
const uint32_t I2C_CLOCK_FAST_HZ = 400000;
static uint32_t imuBusClockHz = I2C_CLOCK_FAST_HZ;

// IMU bus health, reported once per second on the "I2C:" line.
struct ImuBusStats {
  unsigned long rv, gyro;        // valid samples this window
  unsigned long reads, readUs;   // HINT-gated reads this window and time spent in them
  unsigned long maxReadUs;
  float maxStepDeg;              // largest roll change between consecutive samples
};
static ImuBusStats imuBusStats = {};
// Totals since the last speed change (I2C has no checksum, so compare 400 vs 100 kHz).
static unsigned long imuBusEmptyTotal = 0;   // HINT was low but no sensor report came back
static unsigned long imuBusBadTotal = 0;     // failed quaternion/gyro validation
static unsigned long imuBusResetTotal = 0;   // BNO085 resets
static unsigned long imuBusTimeoutTotal = 0; // RV or gyro went stale
static bool imuBusHaveLastRoll = false;
static float imuBusLastRoll = 0.0f;
const uint8_t BNO085_PRIMARY_ADDRESS = 0x4B;
const uint8_t BNO085_ALTERNATE_ADDRESS = 0x4A;
const uint32_t IMU_UPDATE_RATE_HZ = 200;  // 200Hz rotation vector
const uint32_t IMU_REPORT_INTERVAL_US = 5000;  // 5000 µs = 200Hz
const uint32_t GYRO_REPORT_INTERVAL_US = 5000;       // 5000 µs = 200Hz: fresher data for the angle-loop D term
const uint32_t GYRO_REPORT_INTERVAL_SLOW_US = 10000; // 100Hz while the bus runs at 100 kHz
// A read takes ~2.8 ms at 100 kHz, so 200Hz RV + 200Hz gyro would need more time than
// there is and the tilt data would fall behind. At 400 kHz a read takes ~0.8 ms.
static inline uint32_t gyroReportIntervalUs() {
  return (imuBusClockHz == I2C_CLOCK_FAST_HZ) ? GYRO_REPORT_INTERVAL_US : GYRO_REPORT_INTERVAL_SLOW_US;
}
// Cap SH2 drain so a FIFO backlog cannot stall loop() for seconds (4-11 Phase B:
// skip=0/room=6144 but Ms deltas ~0.5–13 s and loopUs max ~13 s → main-loop block).
const int IMU_MAX_EVENTS_PER_LOOP = 12;
const unsigned long IMU_MAX_DRAIN_US = 2000;  // 2 ms soft budget per loop()
// Split enableReport across loop() passes. Never call both RV+gyro enables in one pass.
const unsigned long IMU_RECOVER_STEP_MS = 20;

// PID Update Rates
const uint32_t PID_SAMPLE_TIME_MS = 2;  // 2ms = 500Hz (angle loop - fast)
const uint32_t VELOCITY_PID_SAMPLE_TIME_MS = 50;  // 50ms = 20Hz (velocity loop - slower, stable)

// VESC Communication Rate Limiting (CRITICAL: Prevents serial buffer overflow)
const uint32_t VESC_UPDATE_INTERVAL_MS = 15;  // 15ms = 67Hz (prevents buffer overflow)
// While armed, every 500 Hz control step is sent as soon as it is ready (10 bytes, 0.87 ms at 115200 baud).
// Waiting for a 200 Hz slot added delay near the 50 Hz shaking. 1 ms only stops a repeat of the same step.
const uint32_t MOTOR_COMMAND_UPDATE_INTERVAL_MS = 1;
const uint32_t MOTOR_STOPPED_UPDATE_INTERVAL_MS = 5;  // spacing of the zero-current repeats after a stop

// Logging control
bool loggingEnabled = false;
// Off until GUI sends '!' (or SPACE). Leaving this true fills the USB TX buffer
// while no host is reading, so the first ~30s after Connect is sparse/corrupt R: lines.
bool streamData = false;
unsigned long lastPrint = 0;
unsigned long logStartTime = 0;
unsigned long lastLogTime = 0;
const unsigned long LOG_INTERVAL = 20; // 50Hz logging

// Temporary Phase B USB telemetry diagnostics (4-11). Safe to leave until
// the sparse-stream root cause is confirmed; does not weaken motor gating.
static unsigned long telemetryAttemptCount = 0;
static unsigned long telemetrySentCount = 0;
static unsigned long telemetrySkipCount = 0;
static unsigned long telemetrySeq = 0;
static unsigned long telemetryZeroRoomStreak = 0;
static unsigned long telemetryMaxZeroRoomStreak = 0;
static unsigned long telemetryMaxLoopUs = 0;
static unsigned long telemetryMaxImuDrainUs = 0;
static unsigned long telemetryMaxImuDrainEvents = 0;
static unsigned long lastTelemetryDiagMs = 0;
static unsigned long hintHighCount = 0;  // Times we skipped because INT was HIGH
static unsigned long hintLowCount = 0;   // Times INT was LOW and we entered drain
static unsigned long maxLoopUs = 0;

// Non-blocking, bounded SH2 report re-enable (loop() must not call enableIMUReports()).
// NEVER call sh2_getProdIds() synchronously in loop() — Adafruit_BNO08x/src/sh2.c:747
// leaves getProdIdOp.timeout_us == 0 and hangs forever on a wedged IMU.
// Preserve the 100 kHz BusIO clock baseline until SCL is measured on the bench.
static ImuRecoveryState imuRecoveryState;
static ImuFreshnessState imuFreshness;
static unsigned long lastLoopUs = 0;

// Data arrays for analysis
struct LogData {
  unsigned long timestamp;
  float roll;
  float pitch;
  float yaw;
  double pidOutput;
  float leftCurrent;
  float rightCurrent;
  bool motorsActive;
  float velocity;
  float velocitySetpoint;
};

LogData logBuffer[1000]; // 20 seconds at 50Hz
int logIndex = 0;
bool bufferFull = false;
bool logBufferFullNotified = false;

// Anti-stiction dither: add a small zero-mean sinusoidal current so the motor
// never sits at exactly zero. Replaces the old piecewise stiction comp which
// created a 0.55 A step at zero-crossing and produced a limit cycle.
// Zero DC bias, no discontinuity, no reliance on knowing the exact stiction
// breakaway current (which varies with motor temperature and wear).
static const float DITHER_AMPLITUDE = 0.08f;   // Peak dither current (Amps)
static const float DITHER_FREQ_HZ   = 40.0f;   // Dither frequency (Hz); no gearbox, so resonance is not a concern

static volatile bool ditherEnabled = true;  // key '7'; not saved, always ON at boot

// Wobble filter: stops Kd from feeding the 21-23 Hz shake of the frame, mast and tires
// (the robot rings at ~20 Hz after the motors cut out). Damping only; tilt is untouched.
// Re-measure WOBBLE_FILTER_HZ from a 500 Hz recording after any change to the mast or its load.
static const float WOBBLE_FILTER_HZ = 22.0f;
static const float WOBBLE_FILTER_Q = 1.0f;     // wide: about 14-36 Hz
static volatile bool wobbleFilterEnabled = true;  // key 'n'; not saved, always ON at boot
static NotchFilter wobbleFilter = {};

// Shake filter: a gentle low-pass on the damping signal, after the wobble filter. It lowers the
// loop gain near 50 Hz, where Kd 0.150 burst into shaking. It adds about 6 ms of delay to damping.
// Always on, with no switch: without it, on 2026-12-29, a push set off 53 Hz shaking at the 3 A limit
// that lasted until disarm (fast_20261229_194202). With it at 40 Hz the shaking did not appear (194342).
// 25 Hz instead of 40: simulated Kd margin before shaking goes from about 1.25x to 1.5x
// (tests/firmware/measured_robot/check.py). Not yet floor tested.
static const float SHAKE_FILTER_HZ = 25.0f;
static float shakeFilterAlpha = 0.0f, shakeFilterState = 0.0f;

float applyDither(float cmdA) {
  if (!ditherEnabled) return cmdA;
  float t_sec = micros() * 1.0e-6f;
  float dither = DITHER_AMPLITUDE * sinf(2.0f * PI * DITHER_FREQ_HZ * t_sec);
  return cmdA + dither;
}

// Send current commands unless dry-run mode is active.
// When forceZero is true, always transmit 0 A to both sides unconditionally so
// bounded stop retries are never swallowed by dryRunZeroSent.
void sendMotorCurrents(float leftA, float rightA, bool forceZero = false) {
  static bool dryRunZeroSent = false;
  if (isnan(leftA) || isinf(leftA) || isnan(rightA) || isinf(rightA)) {
    fault_latch_set(&faultLatchState, FAULT_IMU_INVALID_SAMPLE);
    motorOutputEnabled = false;
    vescLeft.setCurrent(0.0f);
    vescRight.setCurrent(0.0f);
    lastTxLeftA = 0.0f;
    lastTxRightA = 0.0f;
    lastMotorTxMs = millis();
    dryRunZeroSent = true;
    return;
  }
  if (!ALLOW_MOTOR_OUTPUT || forceZero) {
    vescLeft.setCurrent(0.0f);
    vescRight.setCurrent(0.0f);
    lastTxLeftA = 0.0f;
    lastTxRightA = 0.0f;
    lastMotorTxMs = millis();
    dryRunZeroSent = true;
    return;
  }
  if (motorOutputEnabled) {
    dryRunZeroSent = false;
    const float clampedLeftA = constrain(leftA, -BENCH_HARD_CURRENT_CEILING_A, BENCH_HARD_CURRENT_CEILING_A);
    const float clampedRightA = constrain(rightA, -BENCH_HARD_CURRENT_CEILING_A, BENCH_HARD_CURRENT_CEILING_A);
    vescLeft.setCurrent(clampedLeftA);
    vescRight.setCurrent(clampedRightA);
    lastTxLeftA = clampedLeftA;
    lastTxRightA = clampedRightA;
    lastMotorTxMs = millis();
  } else if (!dryRunZeroSent) {
    // Send a single zero command on transition to dry-run, then suppress further writes.
    vescLeft.setCurrent(0.0f);
    vescRight.setCurrent(0.0f);
    lastTxLeftA = 0.0f;
    lastTxRightA = 0.0f;
    lastMotorTxMs = millis();
    dryRunZeroSent = true;
  }
}

// Stop-before-diagnostics: latch fault, revoke authorization, zero ISR outputs,
// arm bounded zero retries, and immediately send 0 A to both motors BEFORE any
// serial print, passive diagnostic read, or recovery call.
static void forceImmediateMotorStop(uint32_t faultReason) {
  if (faultReason != FAULT_NONE) {
    fault_latch_set(&faultLatchState, faultReason);
    if (faultReason == FAULT_TIPOVER) {
      tipoverLatchState.latch_active = true;
    }
  }
  motorOutputEnabled = false;
  motorArmStartTime = 0;
  safetyCutoffActive = true;
  // Clear any pending travel requests on every stop/fault so re-arming cannot
  // resume a stale velocity command.
  velocitySetpoint = 0.0;
  angleSetpointFromVel = 0.0;
  lastAngleSetpointFromVel = 0.0f;
  yawSetpoint = yaw;
  cmd_timeout_init(&cmdTimeoutState);
  drive_link_stop(&phoneDrive);
  driveOwner = DRIVER_NONE;
  driveSpeed = driveTurnRate = 0.0f;
  driveBrakingToStop = false;
  driveBrakeDir = 0.0f;
  noInterrupts();
  leftMotorCurrent = 0.0f;
  rightMotorCurrent = 0.0f;
  motorCurrent = 0.0f;
  pidMotorCurrent = 0.0;
  pidYawOutput = 0.0;
  yawOutput = 0.0f;
  motorCommandPending = false;
  interrupts();
  motor_stop_request_retries(&motorStopState);
  sendMotorCurrents(0.0f, 0.0f, true);
}

// === PID state-reset helpers (4-8) ===
// PID_v1.Initialize() snapshots *myOutput into outputSum on every
// MANUAL -> AUTOMATIC transition. With Ki=0 and P_ON_E, outputSum is
// never updated inside Compute(), so any non-zero value latched at
// Initialize() becomes a permanent DC bias on the output until another
// mode transition. These helpers zero the output double *before*
// SetMode(AUTOMATIC) so Initialize() always snapshots a clean zero.
// They also snap the input pointer to the current live value so the
// first post-rearm Compute() sees dInput == 0 (no spurious D kick).
static inline void rearmBalancePID() {
  pidMotorCurrent = 0.0;
  pidAngleOutput = 0.0;
  pidAngleInput = angleInput;
  pidAngleSetpoint = angleSetpoint;
  balancePID.SetMode(AUTOMATIC);
}

// 4-9: angle Kd is applied as gyro-rate D in the ISR. PID_v1 must keep Kd=0
// or filtered-AI dInput double-counts and rails MaxI on 2 ms angle steps.
static inline void applyBalanceTunings() {
  balancePID.SetTunings(Kp, Ki, 0.0);
}

static inline void rearmVelocityPID() {
  angleSetpointFromVel = 0.0;
  lastAngleSetpointFromVel = 0.0f;
  pos_hold_reset(&positionHold, robotPositionM());
  driveSpeed = 0.0f;
  driveBrakingToStop = false;
  driveBrakeDir = 0.0f;
  velocityInput = velocitySetpoint;
  // PID_v1 only re-initializes its integrator on a MANUAL -> AUTOMATIC transition.
  velocityPID.SetMode(MANUAL);
  velocityPID.SetMode(AUTOMATIC);
}

static inline void rearmYawPID() {
  pidYawOutput = 0.0;
  yawOutput = 0.0f;
  yawSetpoint = yaw;  // hold current yaw as new target after rearm
  yawInput = yaw;
  // PID_v1 only clears its history on a MANUAL -> AUTOMATIC transition.
  yawPID.SetMode(MANUAL);
  yawPID.SetMode(AUTOMATIC);
}

void runAngleControlISR() {
  // Runs even when off or disarmed, so switching it on never starts from stale state.
  const float rollRateRaw = gyroRollRate * GYRO_ROLL_RATE_SIGN * (180.0f / PI);
  const float rollRateNotched = notch_step(&wobbleFilter, rollRateRaw);
  const float rollRateFiltered = wobbleFilterEnabled ? rollRateNotched : rollRateRaw;
  if (isfinite(rollRateFiltered)) shakeFilterState += shakeFilterAlpha * (rollRateFiltered - shakeFilterState);
  if (!imuWorking || safetyCutoffActive || !motorOutputEnabled) {
    if (!pidFrozen) {
      balancePID.SetMode(MANUAL);
      pidFrozen = true;
    }
    motorCurrent = 0.0f;
    pidMotorCurrent = 0.0;  // belt-and-braces: keep PID output double clean
    pidAngleOutput = 0.0;
    leftMotorCurrent = 0.0f;
    rightMotorCurrent = 0.0f;
    motorCommandPending = true;
    return;
  }

  if (pidFrozen) {
    rearmBalancePID();
    rearmYawPID();
    pidFrozen = false;
  }

  float outputCurrent = 0.0f;
  if (controlMode == MODE_DIAGNOSTIC) {
    float angleError = roll - angleSetpoint;
    if (fabs(angleError) >= 0.2f) {
      outputCurrent = constrain(angleError * 2.0f, -maxCurrent, maxCurrent);
    }
    motorCurrent = outputCurrent;
  } else {
    pidAngleInput = angleInput;
    pidAngleSetpoint = angleSetpoint;
    balancePID.Compute();
    {
      const float rollRateDegS = shakeFilterState;
      // Compute() skips a step that lands under 2 ms after the last one and leaves its output alone.
      // Damping starts from that output each time, so a skipped step cannot apply it twice.
      pidMotorCurrent = pidAngleOutput - Kd * (double)rollRateDegS;
      if (pidMotorCurrent > (double)maxCurrent) pidMotorCurrent = (double)maxCurrent;
      if (pidMotorCurrent < -(double)maxCurrent) pidMotorCurrent = -(double)maxCurrent;
    }
    motorCurrent = (float)pidMotorCurrent;
    outputCurrent = motorCurrent;
  }

  float yawCorr = 0.0f;
  if (yawControlEnabled) {
    static bool yawSetpointInitialized = false;
    if (!yawSetpointInitialized) yawSetpoint = yaw;
    yawSetpointInitialized = true;

    float yawErr = (float)yawSetpoint - yaw;
    while (yawErr > 180.0f) yawErr -= 360.0f;
    while (yawErr < -180.0f) yawErr += 360.0f;
    yawInput = yawSetpoint - yawErr;
    yawPID.Compute();
    // BNO085 is mounted upside down: -gyroYawRaw matches +d(yaw)/dt (CCW positive).
    const float yawRateDegS = -gyroYawRaw * (180.0f / PI);
    const float yawRateTargetDegS = driveTurnRate * (180.0f / PI);
    const float yawDamp = (Kp_yaw > 0.0) ? (YAW_RATE_DAMPING_A_PER_DPS * (yawRateTargetDegS - yawRateDegS)) : 0.0f;
    yawCorr = (float)pidYawOutput + yawDamp;
    if (isnan(yawCorr) || isinf(yawCorr)) yawCorr = 0.0f;
    float maxYawOutput = turn_current_cap(maxCurrent);
    yawCorr = constrain(yawCorr, -maxYawOutput, maxYawOutput);
    yawOutput = yawCorr;
  } else {
    pidYawOutput = 0.0;
    yawOutput = 0.0f;
  }

  // Apply motor direction signs to balance output FIRST, then add true
  // differential yaw steering (-yawCorr on Left, +yawCorr on Right so vR > vL
  // increases yaw, matching robot_log_20261228_135617.txt).
  // Wheel match uses the same polarity: slow the left wheel, help the right.
  const float turnCmd = limit_turn_current(yawCorr + (wheelMatchEnabled ? wheelMatch.diff_a : 0.0f),
                                           outputCurrent, ditherEnabled ? DITHER_AMPLITUDE : 0.0f, maxCurrent);
  float leftCmd = (-outputCurrent * LEFT_MOTOR_DIRECTION_SIGN) - turnCmd;
  float rightCmd = (outputCurrent * RIGHT_MOTOR_DIRECTION_SIGN) + turnCmd;

  bool velocityLoopActive = useVelocityLoop && !FORCE_SINGLE_LOOP_MODE;
  bool parityModeActive = SINGLE_LOOP_PARITY_WHEN_VEL_OFF && !velocityLoopActive && !yawControlEnabled;
  if (parityModeActive) {
    if (fabs(leftCmd) < PARITY_MIN_CURRENT) leftCmd = 0.0f;
    if (fabs(rightCmd) < PARITY_MIN_CURRENT) rightCmd = 0.0f;
  } else {
    leftCmd = applyDither(leftCmd);
    rightCmd = applyDither(rightCmd);
  }

  leftMotorCurrent = constrain(leftCmd, -maxCurrent, maxCurrent);
  rightMotorCurrent = constrain(rightCmd, -maxCurrent, maxCurrent);
  motorCommandPending = true;
  newImuData = false;
}

// === 500 Hz recorder (see fast_recorder.h) ===
DMAMEM static RecSample recBuffer[REC_CAPACITY];
static FastRecorder recorder = {};
static volatile bool recDownloading = false;
static uint32_t recSendIndex = 0;
static unsigned long recLastSendMs = 0;
const unsigned long REC_SEND_TIMEOUT_MS = 3000;  // host stopped reading: give up, keep the data
static char recInfo[400] = {0};  // settings, captured the moment the motors stop or HOLD is pressed
static volatile uint8_t recRvSeq = 0, recGyroSeq = 0;
static uint8_t recLeftSeq = 0, recRightSeq = 0;

static void recordFastSample() {
  if (!rec_tick(&recorder, motorOutputEnabled, recDownloading)) return;
  RecSample s;
  s.t_us = micros();
  s.roll = rec_scale(roll, 200.0f);
  s.angle_in = rec_scale(angleInput, 200.0f);
  s.setpoint = rec_scale(angleSetpoint, 200.0f);
  s.gyro = rec_scale(gyroRollRate * GYRO_ROLL_RATE_SIGN * (float)(180.0 / PI), 10.0f);
  s.yaw = rec_scale(yaw, 100.0f);
  s.cmd_left = rec_scale(lastTxLeftA, 1000.0f);
  s.cmd_right = rec_scale(lastTxRightA, 1000.0f);
  s.meas_left = rec_scale(vescLeftStatus.motor_a, 1000.0f);
  s.meas_right = rec_scale(vescRightStatus.motor_a, 1000.0f);
  s.vel_left = rec_scale(leftVelocity, 1000.0f);
  s.vel_right = rec_scale(rightVelocity, 1000.0f);
  s.rv_seq = recRvSeq;
  s.gyro_seq = recGyroSeq;
  s.left_seq = recLeftSeq;
  s.right_seq = recRightSeq;
  s.flags = (motorOutputEnabled ? REC_FLAG_ARMED : 0u) | (useVelocityLoop ? REC_FLAG_VEL_LOOP : 0u) |
            (yawControlEnabled ? REC_FLAG_YAW : 0u) | (wheelMatchEnabled ? REC_FLAG_MATCH : 0u) |
            (ditherEnabled ? REC_FLAG_DITHER : 0u) | (wobbleFilterEnabled ? REC_FLAG_NOTCH : 0u) |
            (positionHoldEnabled ? REC_FLAG_POS_HOLD : 0u) | REC_FLAG_SHAKE;
  s.reserved = 0;
  rec_push(&recorder, recBuffer, &s);
}

// 500 Hz timer entry point. Control runs first, so recording can never delay it.
void angleTimerISR() {
  runAngleControlISR();
  recordFastSample();
}

static void captureRecInfo() {
  snprintf(recInfo, sizeof(recInfo),
           "ver=%d,hz=%d,Kp=%.2f,Ki=%.2f,Kd=%.3f,setpt=%.2f,maxI=%.1f,filt=%.2f,velLoop=%d,velKp=%.2f,velKi=%.2f,"
           "yaw=%d,yawKp=%.2f,dither=%d,notch=%d,shake=%d,posHold=%d,match=%d,trim=%.3f,imuKhz=%lu,fault=0x%lX",
           REC_FORMAT_VERSION, REC_RATE_HZ, Kp, Ki, Kd, baseSetpoint, maxCurrent, angleFilterAlpha,
           useVelocityLoop ? 1 : 0, Kp_vel, Ki_vel, yawControlEnabled ? 1 : 0, Kp_yaw,
           ditherEnabled ? 1 : 0, wobbleFilterEnabled ? 1 : 0, 1 /* shake filter */, positionHoldEnabled ? 1 : 0, wheelMatchEnabled ? 1 : 0, wheelMatch.trim_a,
           (unsigned long)(imuBusClockHz / 1000), (unsigned long)faultLatchState.active_faults);
}

static void handleRecorderCommand(LineCommandType type) {
  if (type == LINE_CMD_REC_HOLD) {
    if (recorder.state != REC_RUNNING && recorder.state != REC_STOPPED) {
      Serial.println("REC: nothing new to hold");
      return;
    }
    if (recorder.state == REC_RUNNING) captureRecInfo();
    recorder.state = REC_HELD;
    Serial.printf("REC: HELD n=%lu\n", (unsigned long)recorder.count);
  } else if (type == LINE_CMD_REC_CLEAR) {
    noInterrupts();
    recDownloading = false;
    recorder.head = recorder.count = recorder.tail = 0;
    recorder.state = REC_EMPTY;
    interrupts();
    Serial.println("REC: CLEARED");
  } else if (motorOutputEnabled) {
    Serial.println("REC: download REJECTED while armed");
  } else if (recorder.state == REC_RUNNING) {
    Serial.println("REC: still recording, try again in a second");
  } else if (recorder.count == 0) {
    Serial.println("REC: EMPTY");
  } else {
    recSendIndex = 0;
    recLastSendMs = millis();
    recDownloading = true;
    Serial.printf("REC_BEGIN:n=%lu,%s\n", (unsigned long)recorder.count, recInfo);
  }
}

// One line per pass and only when USB has spare room, so loop() never blocks.
// Pauses while armed; a run started during a download is not recorded.
static void serviceRecorder() {
  static bool wasArmed = false;
  static bool announce = false;  // a finished recording has not been reported yet
  const uint8_t state = recorder.state;
  if (motorOutputEnabled != wasArmed) {
    wasArmed = motorOutputEnabled;
    announce = !wasArmed && (state == REC_RUNNING || state == REC_HELD);
    // Before the user can clear the fault or change a gain
    if (!wasArmed && state == REC_RUNNING) captureRecInfo();
    if (wasArmed && (recDownloading || state == REC_HELD) && Serial.availableForWrite() >= 2048) {
      Serial.println("REC: this run is NOT recorded, the last one is still being kept");
    }
  }
  if (motorOutputEnabled) {
    recLastSendMs = millis();
    return;
  }
  if (announce && (state == REC_STOPPED || state == REC_HELD) && Serial.availableForWrite() >= 2048) {
    announce = false;
    if (!recDownloading) Serial.printf("REC: READY n=%lu\n", (unsigned long)recorder.count);
  }
  if (!recDownloading) return;
  if (Serial.availableForWrite() < 4096) {
    // A closed GUI must not block later recordings
    if (millis() - recLastSendMs > REC_SEND_TIMEOUT_MS) recDownloading = false;
    return;
  }
  recLastSendMs = millis();

  if (recSendIndex >= recorder.count) {
    Serial.printf("REC_END:n=%lu\n", (unsigned long)recorder.count);
    recorder.state = REC_STOPPED;
    recDownloading = false;
    return;
  }
  RecSample chunk[REC_SAMPLES_PER_LINE];
  uint32_t n = 0;
  while (n < REC_SAMPLES_PER_LINE && recSendIndex + n < recorder.count) {
    chunk[n] = *rec_get(&recorder, recBuffer, recSendIndex + n);
    n++;
  }
  char hex[REC_SAMPLES_PER_LINE * sizeof(RecSample) * 2 + 1];
  const uint8_t* bytes = (const uint8_t*)chunk;
  rec_to_hex(bytes, n * sizeof(RecSample), hex);
  Serial.printf("REC_D:%lu,%04X,%s\n", (unsigned long)recSendIndex,
                (unsigned)vesc_crc16(bytes, n * sizeof(RecSample)), hex);
  recSendIndex += n;
}

bool enableIMUReports() {
  bool ok = true;
  if (!bno08x.enableReport(SH2_ROTATION_VECTOR, IMU_REPORT_INTERVAL_US)) {
    Serial.println("   ❌ Could not enable rotation vector");
    ok = false;
  } else {
    Serial.printf("   ✅ Rotation vector enabled at %d Hz\n", IMU_UPDATE_RATE_HZ);
  }
  if (!bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, gyroReportIntervalUs())) {
    Serial.println("   ❌ Could not enable gyroscope calibrated report");
  } else {
    Serial.printf("   ✅ Gyroscope calibrated report enabled at %lu Hz\n", (unsigned long)(1000000UL / gyroReportIntervalUs()));
  }
  return ok;
}

static inline bool bnoHintAsserted() {
  return digitalRead(BNO085_INT_PIN) == LOW;
}

static void printImuRecoverStatus(const char* what, bool ok) {
  if (streamData && Serial.availableForWrite() < 64) return;
  Serial.printf("   IMU recover %s: %s\n", what, ok ? "ok" : "fail");
}

// SH2_RESET clears subscriptions. Queue a split, bounded re-enable; never call
// enableIMUReports() from loop() (that pair of I2C writes stalled ~100 ms
// and coincided with BNO resets in robot_log_20260816_162244.txt).
// NEVER call sh2_getProdIds() synchronously here (timeout_us == 0 hang in sh2.c:747).
static void requestImuReportRecover(bool restart) {
  imu_recovery_request(&imuRecoveryState, restart, millis());
}

static void serviceImuReportRecover() {
  const unsigned long now = millis();
  // Never I2C-write while H_INTN is low (cargo pending), and enforce bounded
  // attempt count / elapsed time so a stuck I2C bus cannot trap loop().
  if (!imu_recovery_can_step(&imuRecoveryState, now, bnoHintAsserted())) {
    return;
  }

  if (imuRecoveryState.step == IMU_RECOVERY_ENABLE_RV) {
    bool ok = bno08x.enableReport(SH2_ROTATION_VECTOR, IMU_REPORT_INTERVAL_US);
    printImuRecoverStatus("RV", ok);
    imu_recovery_record_result(&imuRecoveryState, ok, now);
    return;
  }

  if (imuRecoveryState.step == IMU_RECOVERY_ENABLE_GYRO) {
    bool ok = bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, gyroReportIntervalUs());
    printImuRecoverStatus("gyro", ok);
    imu_recovery_record_result(&imuRecoveryState, ok, now);
  }
}

// Bus speed read back from the Teensy's I2C registers (0 if unavailable). The
// real rate is a little lower because it excludes the wires' rise time.
static unsigned long readImuBusKhz() {
#if defined(__IMXRT1062__)
  const uint32_t mccr0 = LPI2C1_MCCR0;
  const uint32_t ticks = ((mccr0 & 0x3FUL) + ((mccr0 >> 8) & 0x3FUL) + 2UL) << (LPI2C1_MCFGR1 & 0x7UL);
  return 24000UL / ticks;
#else
  return 0UL;
#endif
}

// begin_I2C() calls Wire.begin(), which silently resets the bus to 100 kHz.
// Call this after EVERY successful begin_I2C().
static void applyImuBusClock() {
  Wire.setClock(imuBusClockHz);
  imuBusStats = {};
  imuBusHaveLastRoll = false;
}

bool initializeIMUAtAddress(uint8_t address) {
  if (!bno08x.begin_I2C(address)) return false;
  applyImuBusClock();

  activeImuAddress = address;
  Serial.printf("   ✅ IMU initialized at 0x%02X\n", address);
  if (!enableIMUReports()) return false;

  imuWorking = true;
  // BNO085 internal sensor engine needs extra time after SHTP init.
  // Perform a second reset + re-enable after 500ms to ensure reports start.
  Serial.println("   Waiting for BNO085 sensor engine...");
  delay(500);
  digitalWrite(BNO085_RST_PIN, LOW);
  delay(10);
  digitalWrite(BNO085_RST_PIN, HIGH);
  delay(500);
  if (!enableIMUReports()) {
    Serial.println("   ❌ Second enable failed");
    imuWorking = false;
    return false;
  }

  Serial.println("   ✅ BNO085 sensor engine ready");
  return true;
}

// Nonblocking independent Left/Right VESC link health monitor & velocity reader.
// Sends staggered 6-byte COMM_GET_VALUES requests and drains replies byte-by-byte
// with zero blocking wait — safe to run in BOTH single-loop and cascaded modes.
static void sendVescGetValuesRequest(bool isLeft) {
  static const uint8_t reqPayload[1] = { VESC_COMM_GET_VALUES };
  static uint8_t reqPacket[6];
  static bool reqInitialized = false;
  if (!reqInitialized) {
    const uint16_t crc = vesc_crc16(reqPayload, 1u);
    reqPacket[0] = 0x02u;
    reqPacket[1] = 0x01u;
    reqPacket[2] = VESC_COMM_GET_VALUES;
    reqPacket[3] = (uint8_t)(crc >> 8);
    reqPacket[4] = (uint8_t)(crc & 0xFFu);
    reqPacket[5] = 0x03u;
    reqInitialized = true;
  }
  if (isLeft) {
    if (Serial1.availableForWrite() >= (int)sizeof(reqPacket)) {
      Serial1.write(reqPacket, sizeof(reqPacket));
    }
  } else {
    if (Serial2.availableForWrite() >= (int)sizeof(reqPacket)) {
      Serial2.write(reqPacket, sizeof(reqPacket));
    }
  }
}

static void recordVescStatus(bool isLeft, const uint8_t* payload, size_t payLen) {
  VescStatus& st = isLeft ? vescLeftStatus : vescRightStatus;
  if (!vesc_parse_get_values_status(payload, payLen, &st)) {
    return;
  }
  motor_link_record_fault(&motorLinkState, isLeft, st.fault);
  if (st.fault != 0u && motorOutputEnabled) {
    // One VESC has shut itself down but still answers: stop the other wheel too.
    forceImmediateMotorStop(FAULT_VESC_REPORTED);
    Serial.printf("⚠️  %s VESC FAULT code=%u — BOTH motors latched OFF\n",
                  isLeft ? "LEFT" : "RIGHT", (unsigned)st.fault);
  }
}

static void printVescDiagLine(unsigned long nowMs) {
  if (Serial.availableForWrite() < 180) {
    return;
  }
  Serial.printf("VESC_DIAG: L[bAge=%ld rx=%lu ok=%lu crc=%lu len=%lu rst=%lu] | R[bAge=%ld rx=%lu ok=%lu crc=%lu len=%lu rst=%lu] vL=%.2f vR=%.2f\n",
                leftRxByteSeen ? (long)(nowMs - lastLeftRxByteMs) : -1L,
                (unsigned long)vescLeftRx.rx_bytes,
                (unsigned long)vescLeftRx.valid_frames,
                (unsigned long)vescLeftRx.crc_errors,
                (unsigned long)vescLeftRx.len_errors,
                (unsigned long)vescLeftRx.frame_resets,
                rightRxByteSeen ? (long)(nowMs - lastRightRxByteMs) : -1L,
                (unsigned long)vescRightRx.rx_bytes,
                (unsigned long)vescRightRx.valid_frames,
                (unsigned long)vescRightRx.crc_errors,
                (unsigned long)vescRightRx.len_errors,
                (unsigned long)vescRightRx.frame_resets,
                leftVelocity,
                rightVelocity);
}

// Position hold lost its distance reading mid-run. Pass the learned lean to the velocity loop, so
// the robot still stops itself and does not lose the lean a slope needs.
static void handOverPositionHold() {
  const double lean = angleSetpointFromVel;
  velocityInput = velocitySetpoint;
  angleSetpointFromVel = pos_hold_learned(&positionHold, VELOCITY_OUTPUT_MAX);  // PID_v1 starts its integrator from its output
  velocityPID.SetMode(MANUAL);
  velocityPID.SetMode(AUTOMATIC);
  angleSetpointFromVel = lean;                   // the slew limit eases from here
  positionHoldEnabled = false;
}

static void updateWheelOdometer(bool isLeft, const uint8_t* payload, size_t payLen, float speedMps) {
  static const float METRES_PER_COUNT = (WHEEL_DIAMETER * PI) / (6.0f * POLE_PAIRS);
  int32_t count = 0;
  if (!vesc_parse_get_values_tachometer(payload, payLen, &count)) return;
  const float sign = isLeft ? LEFT_VELOCITY_SIGN : RIGHT_VELOCITY_SIGN;
  const bool ok = wheel_odometer_update(isLeft ? &leftOdometer : &rightOdometer, count,
                                        METRES_PER_COUNT * sign, speedMps, millis());
  // Disarmed, it just starts again from here: arming sets a new spot anyway.
  if (!ok && positionHoldEnabled && motorOutputEnabled) {
    handOverPositionHold();
    Serial.printf("⚠️  POSITION HOLD OFF: %s wheel count restarted or disagrees with its speed\n", isLeft ? "LEFT" : "RIGHT");
  }
}

static void checkWheelOverspeed(bool isLeft, float speedMps) {
  static uint8_t leftCount = 0, rightCount = 0;
  uint8_t* count = isLeft ? &leftCount : &rightCount;
  if (wheel_overspeed_update(count, speedMps, motorOutputEnabled)) {
    *count = 0;
    forceImmediateMotorStop(FAULT_OVERSPEED);
    Serial.printf("⚠️  OVERSPEED: %s wheel %.2f m/s (limit %.1f) — BOTH motors latched OFF\n",
                  isLeft ? "LEFT" : "RIGHT", speedMps, WHEEL_OVERSPEED_LIMIT_MPS);
  }
}

static void serviceNonblockingVescLink(bool feedVelocity) {
  const unsigned long nowMs = millis();
  static float lastLeftERPM = 0.0f, lastRightERPM = 0.0f;
  static float lastLeftMechRPM = 0.0f, lastRightMechRPM = 0.0f;
  static int velocityDebugCounter = 0;

  // Check link timeouts BEFORE draining new RX bytes so a late reply arriving
  // after >= MOTOR_LINK_TIMEOUT_MS cannot overwrite last_rx_ms and hide a gap.
  const uint32_t newLinkFault = motor_link_check_timeout(&motorLinkState, nowMs, MOTOR_LINK_TIMEOUT_MS);
  if (newLinkFault != FAULT_NONE) {
    forceImmediateMotorStop(newLinkFault);
    if (newLinkFault & FAULT_MOTOR_LINK_LEFT) {
      Serial.println("⚠️  LEFT VESC LINK LOST — BOTH motors latched OFF");
    }
    if (newLinkFault & FAULT_MOTOR_LINK_RIGHT) {
      Serial.println("⚠️  RIGHT VESC LINK LOST — BOTH motors latched OFF");
    }
    printVescDiagLine(nowMs);
  }

  // Start each reply with a clean frame state while preserving cumulative RX diagnostics.
  if (vesc_poll_due(&vescLeftPoll, nowMs)) {
    vesc_rx_reset_frame(&vescLeftRx);
    sendVescGetValuesRequest(true);
  }
  if (vesc_poll_due(&vescRightPoll, nowMs)) {
    vesc_rx_reset_frame(&vescRightRx);
    sendVescGetValuesRequest(false);
  }

  // Drain up to 64 bytes per side per loop pass (nonblocking).
  bool updatedVelocity = false;
  for (int i = 0; i < 64 && Serial1.available() > 0; ++i) {
    const uint8_t b = (uint8_t)Serial1.read();
    leftRxByteSeen = true;
    lastLeftRxByteMs = nowMs;
    size_t payLen = 0;
    if (vesc_rx_feed_byte(&vescLeftRx, b, &payLen)) {
      float erpm = 0.0f;
      if (vesc_parse_get_values_erpm(vescLeftRx.payload, payLen, &erpm)) {
        motor_link_record_rx(&motorLinkState, true, nowMs);
        recordVescStatus(true, vescLeftRx.payload, payLen);
        vescLeftPoll.awaiting_reply = false;
        vescLeftReplies++;
        recLeftSeq++;
        vescSuccessCount++;
        if (feedVelocity) {
          const float leftMechRPM = erpm / POLE_PAIRS;
          leftVelocity = leftMechRPM * RPM_TO_MPS * LEFT_VELOCITY_SIGN;
          lastLeftERPM = erpm;
          lastLeftMechRPM = leftMechRPM;
          checkWheelOverspeed(true, leftVelocity);
          updateWheelOdometer(true, vescLeftRx.payload, payLen, leftVelocity);
          updatedVelocity = true;
        }
      }
    }
  }
  for (int i = 0; i < 64 && Serial2.available() > 0; ++i) {
    const uint8_t b = (uint8_t)Serial2.read();
    rightRxByteSeen = true;
    lastRightRxByteMs = nowMs;
    size_t payLen = 0;
    if (vesc_rx_feed_byte(&vescRightRx, b, &payLen)) {
      float erpm = 0.0f;
      if (vesc_parse_get_values_erpm(vescRightRx.payload, payLen, &erpm)) {
        motor_link_record_rx(&motorLinkState, false, nowMs);
        recordVescStatus(false, vescRightRx.payload, payLen);
        vescRightPoll.awaiting_reply = false;
        vescRightReplies++;
        recRightSeq++;
        vescSuccessCount++;
        if (feedVelocity) {
          const float rightMechRPM = erpm / POLE_PAIRS;
          rightVelocity = rightMechRPM * RPM_TO_MPS * RIGHT_VELOCITY_SIGN;
          lastRightERPM = erpm;
          lastRightMechRPM = rightMechRPM;
          checkWheelOverspeed(false, rightVelocity);
          updateWheelOdometer(false, vescRightRx.payload, payLen, rightVelocity);
          updatedVelocity = true;
        }
      }
    }
  }

  if (feedVelocity && updatedVelocity) {
    // Opposite wheel speeds mean the robot is turning. The average is still its
    // true forward speed, so never replace it with 0.
    avgVelocity = (leftVelocity + rightVelocity) / 2.0;

    static unsigned long lastVelocityUpdateMs = 0;
    const float dtS = constrain((float)(nowMs - lastVelocityUpdateMs) / 1000.0f, 0.001f, 0.1f);
    lastVelocityUpdateMs = nowMs;
    if (wheelMatchEnabled && motorOutputEnabled) {
      // Learn only when nothing is steering and the balance output is not saturated.
      const bool allowLearn = !yawControlEnabled && fabs(motorCurrent) < 0.9f * maxCurrent;
      wheel_match_update(&wheelMatch, leftVelocity, rightVelocity, dtS, allowLearn);
    }
    velocityDebugCounter++;
    if (!streamData && velocityDebugCounter >= 50) {
      velocityDebugCounter = 0;
      Serial.printf("🔍 VEL_COMP: L_rawRPM=%.1f L_mechRPM=%.2f L_mps=%.4f | R_rawRPM=%.1f R_mechRPM=%.2f R_mps=%.4f | Avg=%.4f m/s\n",
                    lastLeftERPM, lastLeftMechRPM, leftVelocity,
                    lastRightERPM, lastRightMechRPM, rightVelocity, avgVelocity);
    }
    // EMA then moving-average for reliable deadband at standstill (VESC noise).
    const float alpha = 1.0f - expf(-dtS / VELOCITY_FILTER_TAU_S);
    float emaOut = alpha * avgVelocity + (1.0f - alpha) * filteredVelocity;
    velocityEmaBuffer[velocityEmaIndex] = emaOut;
    velocityEmaIndex = (velocityEmaIndex + 1) % VELOCITY_MA_SIZE;
    if (velocityEmaIndex == 0) velocityMaFilled = true;
    float sum = 0.0f;
    int n = velocityMaFilled ? VELOCITY_MA_SIZE : (velocityEmaIndex == 0 ? 1 : velocityEmaIndex);
    for (int i = 0; i < n; i++) sum += velocityEmaBuffer[i];
    filteredVelocity = sum / (float)n;
  } else if (!feedVelocity) {
    // True angle-only mode: bypass velocity feedback path entirely.
    leftVelocity = 0.0f;
    rightVelocity = 0.0f;
    avgVelocity = 0.0f;
    filteredVelocity = 0.0f;
  }
}

// Passive post-stop IMU fault snapshot. Call strictly AFTER forceImmediateMotorStop()
// and BEFORE any recovery attempt. Never remuxes SDA/SCL (Wire keeps SION enabled),
// performs zero I2C transactions, and buffers one pending snapshot so USB TX
// backpressure cannot discard fault evidence.
static void flushPendingImuDiag() {
  if (!hasPendingImuDiag) {
    return;
  }
  const int needed = (int)strlen(pendingImuDiag);
  if (Serial.availableForWrite() >= needed) {
    Serial.print(pendingImuDiag);
    hasPendingImuDiag = false;
  }
}

static void captureAndLogImuFaultDiag(uint32_t faultReason,
                                      bool preFaultArmed,
                                      float reqLeftA,
                                      float reqRightA,
                                      float preTxLeftA,
                                      float preTxRightA,
                                      int i2cProbeResult = -1,
                                      int i2cAck = -1,
                                      int preInt = -1,
                                      long preRvAge = -999L,
                                      long preGyroAge = -999L) {
  // Preserve the FIRST fault snapshot under USB backpressure.
  if (hasPendingImuDiag) {
    flushPendingImuDiag();
    return;
  }
  const unsigned long nowMs = millis();
  const int intLv = (preInt >= 0) ? preInt : digitalRead(BNO085_INT_PIN);
  const long rvAgeMs = (preRvAge != -999L) ? preRvAge :
    (imuFreshness.rv_received ? (long)(nowMs - imuFreshness.last_rv_arrival_ms) : -1L);
  const long gyroAgeMs = (preGyroAge != -999L) ? preGyroAge :
    (imuFreshness.gyro_received ? (long)(nowMs - imuFreshness.last_gyro_arrival_ms) : -1L);
  const unsigned bootRst = (bno08x.prodIds.numEntries > 0)
    ? (unsigned)bno08x.prodIds.entry[0].resetCause : 0u;
  snprintf(
    pendingImuDiag, sizeof(pendingImuDiag),
    "IMU_DIAG: ms=%lu preArmed=%d fault=0x%lx int=%d rvAge=%ld gyroAge=%ld recStep=%u recAtt=%u bootRst=%u reqL=%.2f reqR=%.2f txL=%.2f txR=%.2f lastTxMs=%lu replayed=%lu invalid=%lu i2cProbe=%d i2cAck=%d\n",
    nowMs, preFaultArmed ? 1 : 0, (unsigned long)faultReason,
    intLv, rvAgeMs, gyroAgeMs,
    (unsigned)imuRecoveryState.step, (unsigned)imuRecoveryState.attempts,
    bootRst, reqLeftA, reqRightA, preTxLeftA, preTxRightA, lastMotorTxMs,
    (unsigned long)imuFreshness.replayed_sample_count,
    (unsigned long)imuFreshness.invalid_sample_count,
    i2cProbeResult, i2cAck);
  hasPendingImuDiag = true;
  flushPendingImuDiag();
}

// Lower of the two controllers' readings. A controller that has gone quiet is ignored, so switching the battery off
// does not leave an old reading beeping.
static float batteryVolts() {
  const unsigned long now = millis();
  const bool leftStale = motorLinkState.left_ok_seen && now - motorLinkState.left_last_rx_ms >= BATTERY_STALE_MS;
  const bool rightStale = motorLinkState.right_ok_seen && now - motorLinkState.right_last_rx_ms >= BATTERY_STALE_MS;
  return battery_lower_reading(leftStale ? 0.0f : vescLeftStatus.vin_v, rightStale ? 0.0f : vescRightStatus.vin_v);
}

void setup() {
  // Zero-initialize persistent sensor event buffer (getSensorEvent retains its pointer).
  memset(&sensorValue, 0, sizeof(sensorValue));
  // Assert BNO085 reset IMMEDIATELY — before oscillator can start in noisy environment
  pinMode(BNO085_RST_PIN, OUTPUT);
  digitalWrite(BNO085_RST_PIN, LOW);  // Oscillator cannot start while RST is LOW

  // H_INTN: external 10kΩ pull-up to 3.3V. Do not use INPUT_PULLUP.
  pinMode(BNO085_INT_PIN, INPUT);

  // Pull up unused pin near I2C lines to reduce floating wire antenna effect
  pinMode(15, INPUT_PULLUP);

  Serial.begin(2000000);
  delay(2000);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  // One chirp at power-up, so a dead or unplugged buzzer is noticed
  digitalWrite(BUZZER_PIN, BUZZER_OFF);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, BUZZER_ON);
  delay(80);
  digitalWrite(BUZZER_PIN, BUZZER_OFF);
  BATTERY_LINK_SERIAL.begin(115200);
  BATTERY_LINK_SERIAL.addMemoryForRead(phoneRxMem, sizeof(phoneRxMem));
  drive_link_init(&phoneDrive);

  Serial.println("╔════════════════════════════════════════════════════╗");
  Serial.println("║  BALANCE ROBOT - CASCADED VELOCITY CONTROL       ║");
  Serial.println("║  Phase 1: Velocity Control Loop                    ║");
  Serial.println("╚════════════════════════════════════════════════════╝");
  Serial.println();

  Serial.println("🚀 SYSTEM CONFIGURATION:");
  Serial.printf("   • I2C Clock Speed: %lu kHz\n", (unsigned long)(imuBusClockHz / 1000));
  Serial.printf("   • IMU Update Rate: %d Hz\n", IMU_UPDATE_RATE_HZ);
  Serial.printf("   • Angle PID Rate: %d Hz\n", 1000 / PID_SAMPLE_TIME_MS);
  Serial.printf("   • Velocity PID Rate: %d Hz\n", 1000 / VELOCITY_PID_SAMPLE_TIME_MS);
  Serial.printf("   • VESC Update Rate: %d Hz (limited)\n", 1000 / VESC_UPDATE_INTERVAL_MS);
  Serial.println();

  // Initialize I2C
  Serial.println("📡 Initializing I2C bus...");
  Wire.begin();
  Wire.setClock(imuBusClockHz);
  Serial.printf("   ✓ I2C initialized at %lu kHz\n", (unsigned long)(imuBusClockHz / 1000));
  Serial.printf("   ✓ BNO085 RST pin: %d (held LOW since power-on)\n", BNO085_RST_PIN);
  Serial.printf("   ✓ BNO085 INT pin: %d (H_INTN active-low, external 10kΩ pull-up)\n", BNO085_INT_PIN);
  Serial.println();

  // Initialize VESCs (while BNO085 is still held in reset)
  Serial.println("⚙️  Initializing VESC motor controllers...");
  Serial1.begin(115200);
  Serial2.begin(115200);
  Serial1.addMemoryForRead(vescLeftRxMem, sizeof(vescLeftRxMem));
  Serial2.addMemoryForRead(vescRightRxMem, sizeof(vescRightRxMem));
  vesc_rx_init(&vescLeftRx);
  vesc_rx_init(&vescRightRx);
  leftRxByteSeen = false;
  rightRxByteSeen = false;
  vescLeft.setSerialPort(&Serial1);
  vescRight.setSerialPort(&Serial2);
  Serial.println("   ✅ VESCs initialized");
  delay(200);

  // Release BNO085 reset — oscillator starts NOW in a settled environment
  Serial.println("   Releasing BNO085 RST...");
  digitalWrite(BNO085_RST_PIN, HIGH);
  delay(500);  // Full oscillator startup + SHTP boot time
  Serial.println("   ✅ BNO085 released from reset");
  Serial.println();

  // Initialize IMU — try 0x4B first (matches working baseline), then 0x4A
  Serial.println("🔧 Initializing IMU...");
  for (int attempt = 1; attempt <= 3; attempt++) {
    Serial.printf("   IMU init attempt %d/3...\n", attempt);
    if (initializeIMUAtAddress(BNO085_PRIMARY_ADDRESS)) break;

    Serial.println("   Trying alternate address 0x4A...");
    if (initializeIMUAtAddress(BNO085_ALTERNATE_ADDRESS)) break;

    if (attempt < 3) {
      Serial.println("   Retrying in 500ms...");
      delay(500);
      // Re-pulse RST before retry
      digitalWrite(BNO085_RST_PIN, LOW);
      delay(10);
      digitalWrite(BNO085_RST_PIN, HIGH);
      delay(500);
    } else {
      Serial.println("   ❌ IMU failed to initialize at both addresses");
      Serial.println();
      Serial.println("   🔧 TROUBLESHOOTING:");
      Serial.println("      • Verify I2C wiring: SDA→Pin18, SCL→Pin19");
      Serial.println("      • Check PS0/PS1: Should be floating or GND for I2C");
      Serial.println("      • Power cycle: Disconnect power, wait 30s, reconnect");
      Serial.println("      • Try slower I2C speed: May need 100kHz initially");
    }
  }
  Serial.printf("   ℹ️  I2C bus after IMU init: set %lu kHz, registers ~%lu kHz\n",
                (unsigned long)(imuBusClockHz / 1000), readImuBusKhz());
  Serial.println();

  // Load saved settings (if available)
  if (loadSettings()) {
    useVelocityLoop = loadVelocityLoopEnabled();  // PID mode is set below, once its limits are
    positionHoldEnabled = loadPositionHoldEnabled();
    Serial.println("💾 Loaded saved settings from EEPROM");
    Serial.printf("💾 Start-up settings: Kp=%.2f Kd=%.3f, max current %.1f A, position hold %s, heading hold %s\n",
                  Kp, Kd, maxCurrent, positionHoldEnabled ? "ON" : "OFF", yawControlEnabled ? "ON" : "OFF");
  } else {
    Serial.println("💾 No saved settings found (using defaults)");
    Serial.println("⚠️  EEPROM INVALID — running from SOURCE DEFAULTS. Press 'k' to save once tuned.");
  }
  loadWheelMatch();
  if (FORCE_SINGLE_LOOP_MODE) {
    useVelocityLoop = false;
  }
  memset(velocityEmaBuffer, 0, sizeof(velocityEmaBuffer));
  velocityEmaIndex = 0;
  velocityMaFilled = false;

  // Validate yaw PID gains and reset if corrupted
  if (isnan(Kp_yaw) || isinf(Kp_yaw) || Kp_yaw < 0 || Kp_yaw > 10.0) {
    Kp_yaw = 0.0;
  }
  if (isnan(Ki_yaw) || isinf(Ki_yaw) || Ki_yaw < 0 || Ki_yaw > 5.0) {
    Ki_yaw = 0.0;
  }
  if (isnan(Kd_yaw) || isinf(Kd_yaw) || Kd_yaw < 0 || Kd_yaw > 5.0) {
    Kd_yaw = 0.0;
  }

  yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);

  // Ensure velocity PID is PI only (Kd always 0)
  Kd_vel = 0.0;
  velocityPID.SetTunings(Kp_vel, Ki_vel, Kd_vel);

  // Initialize angle PID controller (inner loop - fast)
  Serial.println("🎛️  Initializing PID controllers...");
  balancePID.SetOutputLimits(-maxCurrent, maxCurrent);
  balancePID.SetSampleTime(PID_SAMPLE_TIME_MS);  // 500Hz update rate
  applyBalanceTunings();
  rearmBalancePID();  // Clean initial Initialize() (see 4-8 state-reset helpers)

  // === CHANGED === Velocity PID: start in MANUAL when velocity loop disabled (useVelocityLoop false).
  velocityPID.SetOutputLimits(-VELOCITY_OUTPUT_MAX, VELOCITY_OUTPUT_MAX);
  velocityPID.SetSampleTime(VELOCITY_PID_SAMPLE_TIME_MS);
  if (useVelocityLoop && !FORCE_SINGLE_LOOP_MODE) {
    rearmVelocityPID();
  } else {
    velocityPID.SetMode(MANUAL);
    angleSetpointFromVel = 0.0;
    lastAngleSetpointFromVel = 0.0;
  }

  // Initialize yaw PID controller
  yawPID.SetOutputLimits(-maxCurrent, maxCurrent);
  yawPID.SetSampleTime(PID_SAMPLE_TIME_MS);  // 500Hz update rate
  rearmYawPID();

  Serial.printf("   ✅ Angle PID: %d Hz update rate\n", 1000 / PID_SAMPLE_TIME_MS);
  Serial.printf("   ✅ Velocity PID: %d Hz update rate\n", 1000 / VELOCITY_PID_SAMPLE_TIME_MS);
  Serial.printf("   ✅ Angle Gains: Kp=%.2f, Ki=%.2f, Kd=%.3f (gyro-rate D)\n", Kp, Ki, Kd);
  Serial.printf("   ✅ Velocity Gains: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", Kp_vel, Ki_vel, Kd_vel);
  Serial.printf("   ✅ Max Current: %.1fA\n", maxCurrent);
  // Initialize safety containment latches before enabling ISR
  tipover_latch_init(&tipoverLatchState);
  remote_kill_init(&remoteKillState);
  fault_latch_init(&faultLatchState);
  motor_stop_init(&motorStopState);
  imu_freshness_init(&imuFreshness);
  imu_recovery_init(&imuRecoveryState);
  line_parser_init(&lineParserState);
  cmd_timeout_init(&cmdTimeoutState);
  motor_link_init(&motorLinkState);
  motorLinkState.require_link_to_arm = REQUIRE_VESC_LINK_TO_ARM;
  vesc_rx_init(&vescLeftRx);
  vesc_rx_init(&vescRightRx);
  vescLeftPoll = {millis(), false};
  vescRightPoll = {millis(), false};
  host_guard_init(&hostSessionGuard, millis());
  // Discard any queued startup bytes before entering loop()
  while (Serial.available()) {
    Serial.read();
  }

  notch_init(&wobbleFilter, WOBBLE_FILTER_HZ, WOBBLE_FILTER_Q, (float)REC_RATE_HZ);
  shakeFilterAlpha = 1.0f - expf(-2.0f * PI * SHAKE_FILTER_HZ / (float)REC_RATE_HZ);
  anglePIDTimer.begin(angleTimerISR, 2000);  // 500 Hz hardware timer ISR
  Serial.println("   ✅ Angle PID ISR timer: 500 Hz (2000 us)");
  Serial.println();

  Serial.println("════════════════════════════════════════════════════");
  Serial.println("✅ SYSTEM READY - Cascaded Velocity Control");
  Serial.println("════════════════════════════════════════════════════");
  Serial.println();
  Serial.println("📊 CONTROL ARCHITECTURE:");
  Serial.println("   • Cascaded PID: Velocity → Angle → Motor Current");
  Serial.printf("   • IMU: %dHz RV @ %lukHz I2C (HINT-gated)\n", IMU_UPDATE_RATE_HZ, (unsigned long)(imuBusClockHz / 1000));
  Serial.println("   • Angle PID: 500Hz (inner loop)");
  Serial.println("   • Velocity PID: 20Hz (outer loop)");
  Serial.println();
  Serial.println("=== CONTROL MODES ===");
  Serial.println("d - Toggle Diagnostic Mode (direct angle→current, no PID)");
  Serial.println();
  Serial.println("=== VELOCITY CONTROL ===");
  Serial.println("v - Toggle velocity loop ON/OFF ('k' saves it)");
  Serial.println("6/V - Decrease/Increase velocity setpoint (when velocity loop ON)");
  Serial.println("0 - Set velocity setpoint to 0.0 (stop and balance)");
  Serial.printf("  useVelocityLoop=%d (0=single-loop mode)\n", useVelocityLoop ? 1 : 0);
  if (FORCE_SINGLE_LOOP_MODE) Serial.println("  FORCE_SINGLE_LOOP_MODE=1 at compile time");
  Serial.println();
  Serial.println("=== VELOCITY PID TUNING ===");
  Serial.println("w/W - Decrease/Increase velocity Kp");
  Serial.println("e/E - Decrease/Increase velocity Ki");
  Serial.println("r/R - Decrease/Increase velocity Kd");
  Serial.println();
  Serial.println("=== ANGLE PID TUNING ===");
  Serial.println("p/P - Decrease/Increase angle Kp");
  Serial.println("i/I - Decrease/Increase angle Ki");
  Serial.println("j - Decrease angle Kd");
  Serial.println("D - Increase angle Kd (NOTE: 'd' toggles diagnostic mode)");
  Serial.println("z/Z - Decrease/Increase Angle Setpoint");
  Serial.println("m/M - Decrease/Increase Max Current");
  Serial.println();
  Serial.println("=== OTHER COMMANDS ===");
  Serial.println("x - Show current tuning values");
  Serial.println("@ - Sync parameters to GUI (machine-readable format)");
  Serial.println("7 - Toggle dither ON/OFF (ON at boot)");
  Serial.println("8 - Switch IMU bus 100/400 kHz (disarmed only; 400 at boot)");
  Serial.println("9 - Toggle wheel match (disarmed only; 'k' saves it)");
  Serial.println("5 - Forget the learned wheel match (disarmed only)");
  Serial.println("k - Save tuning values to EEPROM");
  Serial.println("g - Load tuning values from EEPROM");
  Serial.println("t - Toggle fine adjust (smaller step sizes)");
  Serial.println("o - Toggle motor output ON/OFF (dry-run keeps commanded amps in logs)");
  Serial.println();
  Serial.println("=== LOGGING COMMANDS ===");
  Serial.println("l - Start logging");
  Serial.println("s - Stop logging");
  Serial.println("b/B - Download logged data (when logging enabled)");
  Serial.println("c/C - Clear log buffer");
  Serial.println("SPACE - Pause/Resume data stream (stream starts OFF; GUI sends '!' on connect)");
  Serial.println();
  Serial.println("Ready! Motors DISARMED — send #ARM when robot is upright (single 'o' disarms only).");
  Serial.println("Motor Output: DISABLED");
  Serial.println("USB stream idle until '!' or SPACE — prevents TX backlog before GUI connects.");
  setupDoneMs = millis();
  startupResetGraceUntilMs = setupDoneMs + 3000UL;
  imuSettledSinceBoot = false;
}

static bool performManualImuHardwareReset() {
  Wire.beginTransmission(activeImuAddress);
  const int preAck = (Wire.endTransmission() == 0) ? 1 : 0;

  digitalWrite(BNO085_RST_PIN, LOW);
  delay(20);
  digitalWrite(BNO085_RST_PIN, HIGH);
  delay(250);

  const uint8_t altAddr = (activeImuAddress == BNO085_ALTERNATE_ADDRESS)
    ? BNO085_PRIMARY_ADDRESS : BNO085_ALTERNATE_ADDRESS;
  bool ok = false;
  if (bno08x.begin_I2C(activeImuAddress)) {
    applyImuBusClock();
    ok = enableIMUReports();
  } else if (bno08x.begin_I2C(altAddr)) {
    applyImuBusClock();
    activeImuAddress = altAddr;
    ok = enableIMUReports();
  }

  Wire.beginTransmission(activeImuAddress);
  const int postAck = (Wire.endTransmission() == 0) ? 1 : 0;

  imu_freshness_invalidate(&imuFreshness);
  imu_recovery_init(&imuRecoveryState);
  imuTimeoutActive = false;
  imuDataFresh = false;
  firstImuDataReceived = false;
  firstImuDataTime = 0;
  imuWorking = ok;
  gyroRollRate = 0.0f;
  gyroYawRaw = 0.0f;
  prevLoopStartMs = millis();
  startupResetGraceUntilMs = prevLoopStartMs + 3000UL;
  imuSettledSinceBoot = false;

  Serial.printf("🔄 IMU_RESET: preAck=%d postAck=%d ok=%d addr=0x%02X (motors remain DISARMED — wait 500 ms then #CLEAR)\n",
                preAck, postAck, ok ? 1 : 0, activeImuAddress);
  return ok;
}

static void handleLineCommand(const ParsedLineCommand& parsed) {
  const unsigned long nowMs = millis();
  switch (parsed.type) {
    case LINE_CMD_KILL:
      remote_kill_update(&remoteKillState, true);
      forceImmediateMotorStop(FAULT_REMOTE_KILL);
      Serial.println("⚠️  REMOTE KILL (#KILL): Motors latched OFF");
      break;

    case LINE_CMD_DISARM:
      forceImmediateMotorStop(FAULT_NONE);
      Serial.println("Motor Output: DISABLED (#DISARM)");
      break;

    case LINE_CMD_IMU_RESET:
      if (motorOutputEnabled) {
        Serial.println("⚠️  #IMU_RESET REJECTED — disarm first");
        break;
      }
      performManualImuHardwareReset();
      break;

    case LINE_CMD_CLEAR: {
      if (motorOutputEnabled) {
        Serial.println("⚠️  #CLEAR REJECTED — disarm first");
        break;
      }
      BalanceState clearState = {
        .imu_working = imuWorking,
        .imu_data_fresh = imu_is_rv_fresh(&imuFreshness, nowMs, IMU_DATA_TIMEOUT_MS),
        .first_imu_data_received = firstImuDataReceived,
        .first_imu_data_time = firstImuDataTime,
        .current_time = nowMs,
        .roll = roll,
        .angle_input = angleInput,
        .angle_setpoint = angleSetpoint,
        .safety_cutoff_active = safetyCutoffActive,
        .motor_output_enabled = motorOutputEnabled,
        .motor_arm_start_time = motorArmStartTime,
        .pid_frozen = pidFrozen
      };
      bool gyroFresh = imu_is_gyro_fresh(&imuFreshness, nowMs, IMU_DATA_TIMEOUT_MS);
      const bool nonLinkClearReady =
        clearState.imu_working && imu_is_settled(&clearState) &&
        !should_safety_cutoff(&clearState) && gyroFresh &&
        !motor_link_has_vesc_fault(&motorLinkState) &&
        motor_link_is_fresh(&motorLinkState, nowMs, MOTOR_LINK_TIMEOUT_MS);
      const bool linkRecoverable = !motor_link_is_faulted(&motorLinkState) ||
        motor_link_can_recover(&motorLinkState, nowMs, MOTOR_LINK_TIMEOUT_MS);
      if (nonLinkClearReady && linkRecoverable) {
        if (motor_link_is_faulted(&motorLinkState)) {
          motor_link_try_recover(&motorLinkState, nowMs, MOTOR_LINK_TIMEOUT_MS);
        }
        if (try_clear_fault_latches(&clearState, gyroFresh, &tipoverLatchState,
                                    &remoteKillState, &faultLatchState, &motorLinkState)) {
          velocitySetpoint = 0.0;
          angleSetpointFromVel = 0.0;
          lastAngleSetpointFromVel = 0.0f;
          yawSetpoint = yaw;
          cmd_timeout_init(&cmdTimeoutState);
          Serial.println("✅ Fault latches cleared (motors remain DISARMED — send #ARM to arm)");
        } else {
          Serial.println("⚠️  #CLEAR REJECTED — conditions not upright/fresh/healthy");
        }
      } else {
        Serial.println("⚠️  #CLEAR REJECTED — conditions not upright/fresh/healthy");
      }
      break;
    }

    case LINE_CMD_ARM: {
      if (motorOutputEnabled) {
        // Never restart the ramp or report a fake rejection while already armed.
        Serial.println("Motor Output: ENABLED (already armed, #ARM ignored)");
        break;
      }
      BalanceState armState = {
        .imu_working = imuWorking,
        .imu_data_fresh = imu_is_rv_fresh(&imuFreshness, nowMs, IMU_DATA_TIMEOUT_MS),
        .first_imu_data_received = firstImuDataReceived,
        .first_imu_data_time = firstImuDataTime,
        .current_time = nowMs,
        .roll = roll,
        .angle_input = angleInput,
        .angle_setpoint = angleSetpoint,
        .safety_cutoff_active = safetyCutoffActive,
        .motor_output_enabled = motorOutputEnabled,
        .motor_arm_start_time = motorArmStartTime,
        .pid_frozen = pidFrozen
      };
      bool gyroFresh = imu_is_gyro_fresh(&imuFreshness, nowMs, IMU_DATA_TIMEOUT_MS);
      FullArmRejectionReason reason = check_full_arm_authorization(
        &armState, gyroFresh, &tipoverLatchState, &remoteKillState,
        &faultLatchState, &motorLinkState, &hostSessionGuard
      );
      const float armPackV = batteryVolts();
      if (reason == FULL_ARM_OK && battery_blocks_arm(armPackV)) {
        Serial.printf("Motor Output: ARM REJECTED — BATTERY LOW %.1f V (needs %.1f V, charge first)\n",
                      armPackV, BATTERY_ARM_MIN_V);
      } else if (reason == FULL_ARM_OK) {
        yawSetpoint = yaw;
        // Before the next wheel reply is judged, or an old bad verdict switches position hold off again.
        wheel_odometer_clear_check(&leftOdometer, millis());
        wheel_odometer_clear_check(&rightOdometer, millis());
        motorOutputEnabled = true;
        motorArmStartTime = nowMs;
        motorCommandPending = true;
        Serial.printf("Motor Output: ENABLED (#ARM) — current ramp %lu ms\n",
                      MOTOR_ARM_RAMP_MS);
        if (!useVelocityLoop) {
          Serial.println("⚠️  ARMED WITH VELOCITY LOOP OFF — it will balance but not stop itself rolling");
        }
      } else {
        Serial.printf("Motor Output: ARM REJECTED (#ARM reason=%d)\n", (int)reason);
      }
      break;
    }

    case LINE_CMD_VEL:
      if (!motorOutputEnabled) {
        break;  // Ignore remote travel requests while disarmed
      }
      if (driveOwner == DRIVER_PHONE) break;  // the phone drove first in this run
      if (driveOwner == DRIVER_NONE && parsed.vel_mps != 0.0f) driveOwner = DRIVER_USB;
      cmd_timeout_feed(&cmdTimeoutState, nowMs);
      velocitySetpoint = constrain(parsed.vel_mps, -VELOCITY_MAX, VELOCITY_MAX);
      break;

    case LINE_CMD_REC_HOLD:
    case LINE_CMD_REC_GET:
    case LINE_CMD_REC_CLEAR:
      handleRecorderCommand(parsed.type);
      break;

    case LINE_CMD_INVALID:
      Serial.println("⚠️  Ignored invalid/overflow # command frame");
      break;

    default:
      break;
  }
}

// Driving needs the whole of Gain Set C: position hold to move the spot, heading hold to turn, and the arming ramp finished.
static bool phoneMayDrive() {
  return motorOutputEnabled && !safetyCutoffActive && useVelocityLoop && positionHoldEnabled && yawControlEnabled &&
         driveOwner != DRIVER_USB && millis() - motorArmStartTime >= MOTOR_ARM_RAMP_MS;
}

static void phoneNote(const char* text) {
  if (Serial.availableForWrite() >= 120) Serial.println(text);
}

// Bounded: at most 64 bytes a pass, and it never waits.
static void servicePhoneDrive() {
  int budget = 64;
  while (budget-- > 0 && BATTERY_LINK_SERIAL.available()) {
    if (drive_link_feed(&phoneDrive, (char)BATTERY_LINK_SERIAL.read(), millis(), phoneMayDrive()) == DRIVE_KILL) {
      ParsedLineCommand kill = {};
      kill.type = LINE_CMD_KILL;
      handleLineCommand(kill);
      phoneNote("PHONE: motors off");
    }
  }
  drive_link_tick(&phoneDrive, millis(), phoneMayDrive());

  static bool wasDriving = false;
  const bool driving = phoneDrive.v_mps != 0.0f || phoneDrive.w_radps != 0.0f;
  if (driving) driveOwner = DRIVER_PHONE;
  if (driveOwner == DRIVER_PHONE) velocitySetpoint = phoneDrive.v_mps;
  if (driveTurnRate != 0.0f && phoneDrive.w_radps == 0.0f) {
    noInterrupts();
    yawSetpoint = yaw;  // let go: hold the heading it has now
    interrupts();
  }
  driveTurnRate = phoneDrive.w_radps;
  if (driving != wasDriving) {
    wasDriving = driving;
    phoneNote(driving ? "PHONE: driving" : (phoneDrive.lost ? "PHONE: signal lost, stopping" : "PHONE: stopping"));
  }
}

void loop() {
  static unsigned long lastIMUUpdate = 0;
  static unsigned long imuReadCount = 0;
  static unsigned long imuFailCount = 0;
  static unsigned long lastIMUStats = 0;
  static unsigned long prevIMUReadCount = 0;
  static unsigned long prevIMUStatsTime = 0;
  const unsigned long loopStartUs = micros();
  const unsigned long loopStartMs = millis();
  bool loopStalledNow = false;
  // Measure start-to-start so time spent INSIDE the previous pass is counted.
  if (motorOutputEnabled && prevLoopStartMs != 0 &&
      (loopStartMs - prevLoopStartMs) >= LOOP_STALL_THRESHOLD_MS) {
    loopStalledNow = true;
    forceImmediateMotorStop(FAULT_LOOP_STALL);
    Serial.printf("⚠️  LOOP STALL: %lu ms gap while armed — motors latched OFF\n",
                  loopStartMs - prevLoopStartMs);
  }
  prevLoopStartMs = loopStartMs;

  // Flush any buffered post-stop IMU_DIAG snapshot non-blockingly when TX has room.
  flushPendingImuDiag();

  // Bounded nonblocking serial command processing (max 64 bytes per loop pass)
  if (lineParserState.in_frame && (loopStartMs - lastRxCharMs) > LINE_FRAME_TIMEOUT_MS) {
    line_parser_init(&lineParserState);  // drop truncated partial frame
  }
  int rxBudget = 64;
  while (rxBudget-- > 0 && Serial.available()) {
    char cmd = Serial.read();
    lastRxCharMs = millis();
    if (lineParserState.in_frame || cmd == '#') {
      ParsedLineCommand parsed;
      if (line_parser_feed_char(&lineParserState, cmd, &parsed)) {
        handleLineCommand(parsed);
      }
    } else {
      handleCommand(cmd);
    }
  }
  if (cmd_timeout_update(&cmdTimeoutState, millis(), motorOutputEnabled)) {
    if (driveOwner != DRIVER_PHONE && cmd_timeout_should_zero_setpoints(&cmdTimeoutState)) {
      velocitySetpoint = 0.0;
      noInterrupts();
      yawSetpoint = yaw;
      interrupts();
      Serial.println("⚠️  COMMAND TIMEOUT: No #VEL for 250ms, zeroing travel setpoints (balance preserved)");
    }
  }
  servicePhoneDrive();
  bool velocityLoopActive = useVelocityLoop && !FORCE_SINGLE_LOOP_MODE;
  
  // Get IMU data with failure tracking
  bool imuDataReceived = false;
  if (imuWorking) {
    // Per-read HINT gate: Adafruit getSensorEvent() always does an I2C header
    // read. The last false-return in a while(getSensorEvent()) empty-polls and
    // can clock-stretch on i.MX RT1062. Never call it unless H_INTN is LOW.
    if (bnoHintAsserted()) {
      hintLowCount++;
      const unsigned long drainStartUs = micros();
      int drainEvents = 0;
      while (drainEvents < IMU_MAX_EVENTS_PER_LOOP &&
             (micros() - drainStartUs) < IMU_MAX_DRAIN_US) {
        if (!bnoHintAsserted()) break;
        drainEvents++;
        if (!bno08x.getSensorEvent(&sensorValue)) {
          imuBusEmptyTotal++;
          continue;
        }
        if (sensorValue.sensorId == SH2_ROTATION_VECTOR) {
          // Get quaternion
          float qw = sensorValue.un.rotationVector.real;
          float qx = sensorValue.un.rotationVector.i;
          float qy = sensorValue.un.rotationVector.j;
          float qz = sensorValue.un.rotationVector.k;

          if (!imu_validate_quaternion(qw, qx, qy, qz)) {
            imuFreshness.invalid_sample_count++;
            imuBusBadTotal++;
            if (motorOutputEnabled) {
              const bool preArmed = motorOutputEnabled;
              const float reqL = leftMotorCurrent;
              const float reqR = rightMotorCurrent;
              const float preTxL = lastTxLeftA;
              const float preTxR = lastTxRightA;
              forceImmediateMotorStop(FAULT_IMU_INVALID_SAMPLE);
              captureAndLogImuFaultDiag(FAULT_IMU_INVALID_SAMPLE, preArmed, reqL, reqR, preTxL, preTxR);
            }
            continue;
          }
          if (!imu_record_rv_sample(&imuFreshness, millis(), sensorValue.timestamp)) {
            continue;  // reject replayed/backwards non-zero sensor timestamp
          }

          imuDataReceived = true;
          imuReadCount++;
          lastIMUUpdate = millis();
          imuDataFresh = true;
          if (imuTimeoutActive) {
            imuTimeoutActive = false;
            // Require a complete settle interval before safety can clear.
            firstImuDataReceived = false;
            firstImuDataTime = 0;
          }
          if (!firstImuDataReceived) {
            firstImuDataReceived = true;
            firstImuDataTime = millis();
          } else if (!imuSettledSinceBoot && (millis() - firstImuDataTime >= IMU_SETTLE_MS)) {
            imuSettledSinceBoot = true;
          }

          // Convert to Euler angles
          float sinp = 2.0f * (qw * qy - qz * qx);
          if (abs(sinp) >= 1)
            pitch = copysign(PI / 2, sinp);
          else
            pitch = asin(sinp);

          // The 500 Hz interrupt reads roll and yaw at any moment, so work in locals and
          // publish each finished value with a single write.
          float newRoll = atan2(2.0f * (qw * qx + qy * qz), 1.0f - 2.0f * (qx * qx + qy * qy));
          float newYaw = atan2(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz));

          pitch *= 180.0f / PI;
          newRoll *= 180.0f / PI;
          newYaw *= 180.0f / PI;

          // IMU orientation correction (mounted upside down) - matches working baseline
          pitch = -pitch;
          newRoll += 180.0f;
          if (newRoll > 180.0f) newRoll -= 360.0f;
          if (newRoll < -180.0f) newRoll += 360.0f;
          newRoll *= IMU_MOUNT_YAW180_SIGN;
          pitch *= IMU_MOUNT_YAW180_SIGN;
          roll = newRoll;
          yaw = newYaw;

          imuBusStats.rv++;
          recRvSeq = recRvSeq + 1;
          if (imuBusHaveLastRoll) {
            const float stepDeg = fabsf(roll - imuBusLastRoll);
            if (stepDeg > imuBusStats.maxStepDeg) imuBusStats.maxStepDeg = stepDeg;
          }
          imuBusLastRoll = roll;
          imuBusHaveLastRoll = true;

          // Latch tip-over on EVERY queued RV sample while armed so a later
          // upright sample in the same drain pass cannot mask an excursion.
          if (motorOutputEnabled && !angle_is_balanceable(roll)) {
            safetyCutoffActive = true;
            tipover_latch_update(&tipoverLatchState, true, true);
            forceImmediateMotorStop(FAULT_TIPOVER);
            Serial.println("⚠️  TIP-OVER LATCH: Robot tipped past 25° while armed — motors latched OFF");
          }

          // Low-pass filter remains in loop; angle ISR consumes angleInput at fixed 500 Hz.
          static float angleFiltered = 0.0f;
          static bool angleFilterInitialized = false;
          if (!angleFilterInitialized) {
            angleFiltered = roll;
            angleFilterInitialized = true;
          }
          angleFiltered = angleFilterAlpha * roll + (1.0f - angleFilterAlpha) * angleFiltered;
          angleInput = angleFiltered;
          newImuData = true;
        } else if (sensorValue.sensorId == SH2_GYROSCOPE_CALIBRATED) {
          float gx = sensorValue.un.gyroscope.x;
          float gy = sensorValue.un.gyroscope.y;
          float gz = sensorValue.un.gyroscope.z;
          if (!imu_validate_gyro(gx, gy, gz)) {
            imuFreshness.invalid_sample_count++;
            imuBusBadTotal++;
            if (motorOutputEnabled) {
              const bool preArmed = motorOutputEnabled;
              const float reqL = leftMotorCurrent;
              const float reqR = rightMotorCurrent;
              const float preTxL = lastTxLeftA;
              const float preTxR = lastTxRightA;
              forceImmediateMotorStop(FAULT_IMU_INVALID_SAMPLE);
              captureAndLogImuFaultDiag(FAULT_IMU_INVALID_SAMPLE, preArmed, reqL, reqR, preTxL, preTxR);
            }
            continue;
          }
          if (!imu_record_gyro_sample(&imuFreshness, millis(), sensorValue.timestamp)) {
            continue;  // reject replayed/backwards non-zero sensor timestamp
          }

          gyroRollRate = gx * IMU_MOUNT_YAW180_SIGN;
          gyroYawRaw = gz;
          imuBusStats.gyro++;
          recGyroSeq = recGyroSeq + 1;

        }
      }
      const unsigned long drainUs = micros() - drainStartUs;
      if (drainUs > telemetryMaxImuDrainUs) telemetryMaxImuDrainUs = drainUs;
      imuBusStats.reads += (unsigned long)drainEvents;
      imuBusStats.readUs += drainUs;
      if (drainUs > imuBusStats.maxReadUs) imuBusStats.maxReadUs = drainUs;
      if ((unsigned long)drainEvents > telemetryMaxImuDrainEvents) {
        telemetryMaxImuDrainEvents = (unsigned long)drainEvents;
      }
    } else {
      hintHighCount++;
    }

    // Evaluate RV and gyro freshness independently on every loop pass so a
    // healthy RV stream can never mask a stale gyroscope report.
    const unsigned long imuNowMs = millis();
    bool rvFreshNow = imu_is_rv_fresh(&imuFreshness, imuNowMs, IMU_DATA_TIMEOUT_MS);
    bool gyroFreshNow = imu_is_gyro_fresh(&imuFreshness, imuNowMs, IMU_DATA_TIMEOUT_MS);
    bool rvLost = imuFreshness.rv_received && !rvFreshNow;
    bool gyroLost = imuFreshness.gyro_received && !gyroFreshNow;
    bool neverSent = (imuReadCount == 0) && (imuNowMs - setupDoneMs > 3000);
    static bool gyroOnlyLoss = false;

    if (!imuDataReceived) {
      imuFailCount++;
    }

    if (rvLost || gyroLost || neverSent || imuTimeoutActive) {
      if (!imuTimeoutActive) {
        // Gyro (100 Hz) crosses the timeout limit up to 10 ms before RV when both
        // stop, so classify as gyro-only only if RV is still arriving.
        const bool rvStillFlowing = imuFreshness.rv_received &&
          (imuNowMs - imuFreshness.last_rv_arrival_ms) <= 25UL;
        gyroOnlyLoss = gyroLost && rvStillFlowing;
        imuBusTimeoutTotal++;
        const uint32_t staleReason = gyroOnlyLoss ? FAULT_IMU_STALE_GYRO : FAULT_IMU_STALE_RV;
        const bool preArmed = motorOutputEnabled;
        const float reqL = leftMotorCurrent;
        const float reqR = rightMotorCurrent;
        const float preTxL = lastTxLeftA;
        const float preTxR = lastTxRightA;
        // Stop-before-diagnostics: revoke authorization and transmit 0 A to
        // both sides BEFORE any passive diagnostic capture, probe, print, or recovery.
        const int preIntLv = digitalRead(BNO085_INT_PIN);
        const long preRvAgeMs = imuFreshness.rv_received
          ? (long)(imuNowMs - imuFreshness.last_rv_arrival_ms) : -1L;
        const long preGyroAgeMs = imuFreshness.gyro_received
          ? (long)(imuNowMs - imuFreshness.last_gyro_arrival_ms) : -1L;
        forceImmediateMotorStop(staleReason);
        // Fast post-stop address ACK check (armed or disarmed) to separate a dead bus/chip
        // from a live BNO085 that simply stopped sending reports.
        Wire.beginTransmission(activeImuAddress);
        const int i2cAck = (Wire.endTransmission() == 0) ? 1 : 0;
        int i2cProbeResult = -1;
        if (!preArmed && preIntLv == HIGH) {
          // On a disarmed int=1 timeout, attempt one bounded direct I2C read using
          // persistent storage (Adafruit_BNO08x::getSensorEvent retains its pointer).
          static sh2_SensorValue_t probeEvt;
          memset(&probeEvt, 0, sizeof(probeEvt));
          i2cProbeResult = bno08x.getSensorEvent(&probeEvt) ? 1 : 0;
        }
        captureAndLogImuFaultDiag(staleReason, preArmed, reqL, reqR, preTxL, preTxR,
                                  i2cProbeResult, i2cAck, preIntLv, preRvAgeMs, preGyroAgeMs);
        imu_freshness_invalidate(&imuFreshness);
        imuTimeoutActive = true;
        imuDataFresh = false;
        firstImuDataReceived = false;
        firstImuDataTime = 0;
        // Timeout: fail-closed and keep HINT-gated polling. Do not
        // enableReport — that write stalled ~100 ms on a sick bus.
      }

      static unsigned long lastIMUWarning = 0;
      if ((neverSent || imuReadCount > 0) && (millis() - lastIMUWarning > 2000)) {
        if (neverSent) {
          Serial.printf("\n⚠️  IMU NEVER SENT DATA! Init looked OK but no rotation vectors after %lu ms\n", millis());
          Serial.println("   Likely cause: I2C bus marginal — init ACKs but sensor can't sustain transfer");
        } else if (gyroOnlyLoss) {
          Serial.printf("\n⚠️  IMU GYROSCOPE STALE! Last gyro update exceeded %lu ms\n", IMU_DATA_TIMEOUT_MS);
        } else {
          Serial.printf("\n⚠️  IMU COMMUNICATION LOST! Last update: %lu ms ago\n", millis() - lastIMUUpdate);
        }
        Serial.printf("   Rotation-vector events: %lu, Loop passes without new event: %lu\n", imuReadCount, imuFailCount);
        Serial.println("   Note: 'without new event' is a loop-level metric, not direct I2C transaction failures.");
        Serial.println("   Possible causes: Loose wiring, I2C speed too high, weak pull-ups");
        printTuningValues();
        lastIMUWarning = millis();
      }
    }

    // wasReset() is a flag from the last sh2_service(), not an I2C call.
    // Handle it after drain so this pass's reset cargo is visible, then
    // re-enable reports one sensor per loop() (no blocking enableIMUReports).
    if (bno08x.wasReset()) {
      imuBusResetTotal++;
      imuBusHaveLastRoll = false;
      const bool preArmed = motorOutputEnabled;
      const float reqL = leftMotorCurrent;
      const float reqR = rightMotorCurrent;
      const float preTxL = lastTxLeftA;
      const float preTxR = lastTxRightA;
      // Expected resets during the disarmed boot-recovery window (before the first
      // full settle completes) are absorbed without latching, even if a reset arrives
      // in the same loop pass as initial RV/gyro packets. Any reset while armed,
      // after initial settle, or after the 3 s startup grace window latches FAULT_IMU_RESET.
      const bool expectedStartupReset = !preArmed && !imuSettledSinceBoot &&
        ((long)(millis() - startupResetGraceUntilMs) <= 0);
      if (!expectedStartupReset) {
        // Stop-before-diagnostics: revoke authorization and transmit 0 A first.
        forceImmediateMotorStop(FAULT_IMU_RESET);
        captureAndLogImuFaultDiag(FAULT_IMU_RESET, preArmed, reqL, reqR, preTxL, preTxR);
      }
      imu_freshness_invalidate(&imuFreshness);
      imuDataFresh = false;
      imuTimeoutActive = true;
      firstImuDataReceived = false;
      firstImuDataTime = 0;
      gyroRollRate = 0.0f;
      gyroYawRaw = 0.0f;
      if (expectedStartupReset) {
        Serial.println("\nℹ️  BNO085 startup reset acknowledged — queuing report re-enable...");
      } else {
        Serial.println("\n⚠️  BNO085 SPONTANEOUS RESET DETECTED — queuing report re-enable...");
      }
      requestImuReportRecover(true);
    }

    serviceImuReportRecover();
 
    // Print I2C statistics every 5 seconds — never while live-streaming.
    // These ungated prints compete with R: frames, fill CDC TX, and delay settle.
    if (!streamData && (millis() - lastIMUStats > 5000)) {
      unsigned long nowMs = millis();
      unsigned long totalLoops = imuReadCount + imuFailCount;
      float loopHitRate = (totalLoops > 0) ? (100.0f * imuReadCount / totalLoops) : 0.0f;
      unsigned long deltaEvents = imuReadCount - prevIMUReadCount;
      unsigned long deltaMs = (prevIMUStatsTime > 0) ? (nowMs - prevIMUStatsTime) : 0;
      float eventRateHz = (deltaMs > 0) ? (1000.0f * deltaEvents / deltaMs) : 0.0f;

      if (lastIMUUpdate > 0) {
        Serial.printf("📊 IMU Stats: RV events=%lu (+%lu, %.1f Hz), Last update=%lu ms ago\n",
                      imuReadCount, deltaEvents, eventRateHz, nowMs - lastIMUUpdate);
      } else {
        Serial.printf("📊 IMU Stats: RV events=%lu (+%lu, %.1f Hz), Last update=never\n",
                      imuReadCount, deltaEvents, eventRateHz);
      }
      Serial.printf("📊 IMU Loop Metric: no-new-event loops=%lu (hit=%.1f%%, diagnostic only)\n",
                    imuFailCount, loopHitRate);
      Serial.printf("📊 HINT: low=%lu (entered) high=%lu (skipped) ratio=%.1f%%\n",
                    hintLowCount, hintHighCount,
                    (hintLowCount + hintHighCount > 0) ?
                      100.0f * hintLowCount / (hintLowCount + hintHighCount) : 0.0f);
      maxLoopUs = 0;

      Serial.printf("📊 VESC Link: L=%s R=%s RX_ok=%lu\n",
                    motorLinkState.left_ok_seen ? (motorLinkState.left_faulted ? "LOST" : "OK") : "NO",
                    motorLinkState.right_ok_seen ? (motorLinkState.right_faulted ? "LOST" : "OK") : "NO",
                    vescSuccessCount);
      
      prevIMUReadCount = imuReadCount;
      prevIMUStatsTime = nowMs;
      lastIMUStats = millis();
    }
  }
  
  // Nonblocking independent L/R VESC link health monitor & velocity reader.
  // Always compute wheel velocity from existing nonblocking ERPM replies (zero extra UART traffic)
  // so vL/vR and R: Vel/RawVel are live even while disarmed for sign verification.
  serviceNonblockingVescLink(true);
  
  // === CHANGED === Use real nonblocking VESC encoder velocity for the speed loop.
  float velocityFeedback = motor_link_is_fresh(&motorLinkState, millis(), MOTOR_LINK_TIMEOUT_MS)
    ? constrain(filteredVelocity, -2.0f, 2.0f) : 0.0f;
  if (!wheelMatchEnabled || !motorOutputEnabled ||
      !motor_link_is_fresh(&motorLinkState, millis(), MOTOR_LINK_TIMEOUT_MS)) {
    wheel_match_rest(&wheelMatch);  // no correction, but keep what was learned
  }
  bool inDeadband = (fabs(velocitySetpoint) < 0.01f) && (fabs(velocityFeedback) < VELOCITY_DEADBAND);
  // The velocity loop may only build lean trim while armed. Rolling the robot by
  // hand while disarmed must not leave trim behind for the next #ARM.
  bool velocityOutputActive = velocityLoopActive && motorOutputEnabled;

  static bool velocityPidHeldAtZero = true;
  static unsigned long lastVelocityPIDUpdate = 0;
  if (!velocityOutputActive) {
    // Loop off or disarmed: exactly baseSetpoint, integrator cleared.
    if (!velocityPidHeldAtZero) {
      velocityPidHeldAtZero = true;
      velocityPID.SetMode(MANUAL);
    }
    angleSetpointFromVel = 0.0;
    lastAngleSetpointFromVel = 0.0f;
    angleSetpoint = baseSetpoint;
  } else {
    if (velocityPidHeldAtZero) {
      velocityPidHeldAtZero = false;
      rearmVelocityPID();
    }
    angleSetpoint = baseSetpoint + angleSetpointFromVel;
  }

  if (millis() - lastVelocityPIDUpdate >= VELOCITY_PID_SAMPLE_TIME_MS) {
    lastVelocityPIDUpdate = millis();

    if (velocityOutputActive) {
      // In the standstill deadband feed zero error: P drops out and the integrator
      // HOLDS its trim. (Zeroing it here discarded the lean needed on a slope and
      // caused creep -> catch -> zero trim -> creep.)
      velocityInput = inDeadband ? velocitySetpoint : (double)velocityFeedback;
      if (positionHoldEnabled) {
        const float before = driveSpeed;
        driveSpeed = drive_ramp(driveSpeed, (float)velocitySetpoint, velocityFeedback, VELOCITY_PID_SAMPLE_TIME_MS / 1000.0f);
        if (before != 0.0f && driveSpeed == 0.0f) {
          pos_hold_stop_here(&positionHold, robotPositionM());
          driveBrakingToStop = (fabsf(velocityFeedback) >= VELOCITY_DEADBAND);
          driveBrakeDir = (before > 0.0f) ? 1.0f : -1.0f;
        } else if (driveSpeed != 0.0f) {
          driveBrakingToStop = false;
        } else if (driveBrakingToStop && velocityFeedback * driveBrakeDir <= VELOCITY_DEADBAND) {
          pos_hold_stop_here(&positionHold, robotPositionM());
          driveBrakingToStop = false;
        }
        angleSetpointFromVel = pos_hold_step(&positionHold, robotPositionM(), driveSpeed,
                                             (float)velocityInput, (float)Kp_vel,
                                             VELOCITY_PID_SAMPLE_TIME_MS / 1000.0f, POS_HOLD_LEAN_MAX_DEG);
      } else {
        velocityPID.Compute();
      }
      const float leanMax = positionHoldEnabled ? POS_HOLD_LEAN_MAX_DEG : VELOCITY_OUTPUT_MAX;
      angleSetpointFromVel = constrain(angleSetpointFromVel, -leanMax, leanMax);
      float desiredChange = angleSetpointFromVel - lastAngleSetpointFromVel;
      if (fabs(desiredChange) > VELOCITY_SLEW_RATE) {
        angleSetpointFromVel = lastAngleSetpointFromVel + copysign(VELOCITY_SLEW_RATE, desiredChange);
      }
      lastAngleSetpointFromVel = angleSetpointFromVel;
      if (driveTurnRate != 0.0f && yawControlEnabled) {
        const float target = drive_turn_target((float)yawSetpoint, yaw, driveTurnRate, VELOCITY_PID_SAMPLE_TIME_MS / 1000.0f);
        noInterrupts();
        yawSetpoint = target;
        interrupts();
      }
    }

    // Debug at ~4 Hz only when stream is off (avoid starving USB CDC / GUI R: lines)
    static int velocityDebugCounter = 0;
    velocityDebugCounter++;
    if (!streamData && velocityDebugCounter >= 5) {
      velocityDebugCounter = 0;
      float velocityError = velocitySetpoint - velocityFeedback;
      Serial.printf("🔍 VEL: imu=%.3f vescRaw=%.3f vescFilt=%.3f err=%.3f angleFromVel=%.4f° setpt=%.3f totalSetpt=%.2f°\n",
                   velocityFeedback, avgVelocity, filteredVelocity, velocityError, angleSetpointFromVel,
                   velocitySetpoint, baseSetpoint + angleSetpointFromVel);
    }
    static int signVerificationCounter = 0;
    signVerificationCounter++;
    if (!streamData && signVerificationCounter >= 20) {
      signVerificationCounter = 0;
      Serial.printf("✅ SIGN CHECK: setpt=%.3f m/s, vel=%.3f m/s, angleFromVel=%.4f° | Expected: +setpt with 0 vel -> +angleFromVel (+Roll lean); +vel with 0 setpt -> -angleFromVel (-Roll brake)\n",
                   velocitySetpoint, velocityFeedback, angleSetpointFromVel);
    }
  }

  if (imuWorking) {
    // Use shared balance state logic
    BalanceState state = {
      .imu_working = imuWorking,
      .imu_data_fresh = imuDataFresh,
      .first_imu_data_received = firstImuDataReceived,
      .first_imu_data_time = firstImuDataTime,
      .current_time = millis(),
      .roll = roll,
      .angle_input = angleInput,
      .angle_setpoint = angleSetpoint,
      .safety_cutoff_active = safetyCutoffActive,
      .motor_output_enabled = motorOutputEnabled,
      .motor_arm_start_time = motorArmStartTime,
      .pid_frozen = pidFrozen
    };
    safetyCutoffActive = should_safety_cutoff(&state);

    // Immediate tilt latch & stop BEFORE any safety print or 5 ms dispatch wait.
    if (motorOutputEnabled && !angle_is_balanceable(roll)) {
      forceImmediateMotorStop(FAULT_TIPOVER);
      Serial.println("⚠️  TIP-OVER LATCH: Robot tipped past 25° while armed — motors latched OFF");
    }

    // Track balance state transitions to prevent continuous PID rearming.
    // Without this guard, rearmVelocityPID()/rearmYawPID() would zero their
    // outputs every loop() pass (~500 Hz), making the velocity loop a no-op.
    static BalanceStateTransition transition = {.was_not_balanceable = true};

    if (!is_balanceable(&state)) {
      transition.was_not_balanceable = true;
      velocityPID.SetMode(MANUAL);
      yawPID.SetMode(MANUAL);
      motorCurrent = 0.0f;
      pidMotorCurrent = 0.0;  // keep PID output double clean for next rearm (4-8)
      leftMotorCurrent = 0.0f;
      rightMotorCurrent = 0.0f;
      angleSetpointFromVel = 0.0;  // Reset velocity PID output
      pidYawOutput = 0.0;          // keep yaw PID output double clean for next rearm (4-8)
      yawOutput = 0.0f;

      static unsigned long lastSafetyDebug = 0;
      if (millis() - lastSafetyDebug > 1000) {
        if (!imu_is_settled(&state)) {
          Serial.printf("⏳ IMU settling... firstData=%s, elapsed=%lu ms (need %lu ms)\n",
                       firstImuDataReceived ? "yes" : "no",
                       firstImuDataReceived ? (millis() - firstImuDataTime) : 0UL,
                       IMU_SETTLE_MS);
        } else {
          Serial.printf("⚠️  SAFETY: Roll=%.2f° exceeds limit (25°) - Motors DISABLED\n", roll);
        }
        lastSafetyDebug = millis();
      }
    } else {
      // Only rearm velocity/yaw PIDs once on the transition from
      // not-balanceable → balanceable (mirrors the pidFrozen guard
      // used for balancePID in the ISR).
      if (is_balance_state_rising_edge(&state, &transition)) {
        if (velocityLoopActive && !FORCE_SINGLE_LOOP_MODE) rearmVelocityPID();
        rearmYawPID();
      }

      // Rich debug only when stream is OFF (GUI needs the R: line bandwidth).
      // When loggingEnabled, prefer DBG100; otherwise a slow DEBUG line.
      static unsigned long lastDebug = 0;
      if (!streamData && loggingEnabled && (millis() - lastDebug >= 100)) {
        lastDebug = millis();
        Serial.printf("DBG100: angleIn=%.3f setpt=%.3f fromVel=%.3f filtVel=%.3f inDB=%d useVel=%d motor=%.3f\n",
                     angleInput, angleSetpoint, angleSetpointFromVel, filteredVelocity,
                     inDeadband ? 1 : 0, useVelocityLoop ? 1 : 0, motorCurrent);
      } else if (!streamData && !loggingEnabled && (millis() - lastDebug > 500)) {
        lastDebug = millis();
        Serial.printf("🔧 DEBUG: Roll=%.2f°, Vel=%.3f/%.3f, VelPID=%.3f°, Out=%.4fA, Left=%.4fA, Right=%.4fA\n",
                     roll, filteredVelocity, velocitySetpoint, angleSetpointFromVel, motorCurrent,
                     leftMotorCurrent, rightMotorCurrent);
      }
      
      // Log data if enabled
      if (loggingEnabled && (millis() - lastLogTime >= LOG_INTERVAL)) {
        logData(motorCurrent, leftMotorCurrent, rightMotorCurrent, yawOutput);
        lastLogTime = millis();
      }
    }
  } else {
    // IMU not working - stop immediately and hold motors at zero.
    if (motorOutputEnabled) {
      forceImmediateMotorStop(FAULT_IMU_STALE_RV);
    } else {
      safetyCutoffActive = true;
    }
    motorCurrent = 0.0f;
    pidMotorCurrent = 0.0;  // keep PID output double clean for next rearm (4-8)
    leftMotorCurrent = 0.0f;
    rightMotorCurrent = 0.0f;
    pidYawOutput = 0.0;
    yawOutput = 0.0f;
    angleSetpointFromVel = 0.0;
  }

  // Dispatch motor commands from loop() only (never from ISR).
  // Single authoritative authorization gate handles cutoff, tip-over latch,
  // remote kill, fault latches, and bounded zero-current stop retries.
  static unsigned long lastMotorCommandWrite = 0;
  bool pendingMotorCommand = false;
  float pendingLeftCurrent = 0.0f;
  float pendingRightCurrent = 0.0f;
  noInterrupts();
  if (motorCommandPending) {
    pendingMotorCommand = true;
    pendingLeftCurrent = leftMotorCurrent;
    pendingRightCurrent = rightMotorCurrent;
  }
  interrupts();
  // Check elapsed loop execution time RIGHT BEFORE motor dispatch so a slow
  // pass cannot dispatch stale output before the next iteration starts.
  if (motorOutputEnabled && (millis() - loopStartMs) >= LOOP_STALL_THRESHOLD_MS) {
    loopStalledNow = true;
    forceImmediateMotorStop(FAULT_LOOP_STALL);
    Serial.printf("⚠️  LOOP STALL: %lu ms inside loop while armed — motors latched OFF\n",
                  millis() - loopStartMs);
  }

  const uint32_t motorSendIntervalMs = motorOutputEnabled ? MOTOR_COMMAND_UPDATE_INTERVAL_MS : MOTOR_STOPPED_UPDATE_INTERVAL_MS;
  if (pendingMotorCommand && (millis() - lastMotorCommandWrite >= motorSendIntervalMs)) {
    const unsigned long dispatchNowMs = millis();
    const uint32_t dispatchLinkFault = motor_link_check_timeout(&motorLinkState, dispatchNowMs, MOTOR_LINK_TIMEOUT_MS);
    if (dispatchLinkFault != FAULT_NONE) {
      forceImmediateMotorStop(dispatchLinkFault);
    }
    const bool rvFreshAtDispatch = imu_is_rv_fresh(&imuFreshness, dispatchNowMs, IMU_DATA_TIMEOUT_MS);
    BalanceState authState = {
      .imu_working = imuWorking,
      .imu_data_fresh = rvFreshAtDispatch,
      .first_imu_data_received = firstImuDataReceived,
      .first_imu_data_time = firstImuDataTime,
      .current_time = dispatchNowMs,
      .roll = roll,
      .angle_input = angleInput,
      .angle_setpoint = angleSetpoint,
      .safety_cutoff_active = safetyCutoffActive,
      .motor_output_enabled = motorOutputEnabled,
      .motor_arm_start_time = motorArmStartTime,
      .pid_frozen = pidFrozen
    };
    MotorAuthInput authIn = {
      .balance = &authState,
      .gyro_data_fresh = imu_is_gyro_fresh(&imuFreshness, dispatchNowMs, IMU_DATA_TIMEOUT_MS),
      .motor_link_faulted = motor_link_is_faulted(&motorLinkState) || motor_link_has_vesc_fault(&motorLinkState),
      .loop_stalled = loopStalledNow,
      .requested_left_a = pendingLeftCurrent,
      .requested_right_a = pendingRightCurrent
    };
    MotorAuthDecision decision = evaluate_motor_output_authorization(
      &authIn,
      &motorOutputEnabled,
      &tipoverLatchState,
      &remoteKillState,
      &faultLatchState,
      &motorStopState
    );
    safetyCutoffActive = decision.safety_cutoff_active;
    if (decision.should_transmit) {
      sendMotorCurrents(decision.tx_left_a, decision.tx_right_a, !decision.allow_motor_output);
    }
    if (decision.tipover_newly_latched) {
      Serial.println("⚠️  TIP-OVER LATCH: Robot tipped past 25° while armed — motors latched OFF");
    }
    lastMotorCommandWrite = millis();
    noInterrupts();
    motorCommandPending = false;
    interrupts();
  }
  
  // Telemetry at ~20 Hz. MUST stay non-blocking: if CDC TX is full,
  // Serial.printf() waits/partial-writes, which (1) corrupts lines into RRRR:...
  // and (2) starves this loop so VESC setCurrent() stops — motors freeze at
  // the last commanded current. Skip the whole frame when there isn't room.
  if (streamData && (millis() - lastPrint >= 50)) {
    lastPrint = millis();  // drop frame under backpressure; never backlog
    const int usbRoom = Serial.availableForWrite();
    telemetryAttemptCount++;

    if (imuWorking) {
      // One R: line is ~200-220 bytes; require headroom so the write is atomic.
      // On Teensy 4 USB, availableForWrite() returns free 2048-byte transfer
      // slots (0/2048/4096/6144), so >=240 is effectively "at least one free".
      if (usbRoom >= 240) {
        if (telemetryZeroRoomStreak > telemetryMaxZeroRoomStreak) {
          telemetryMaxZeroRoomStreak = telemetryZeroRoomStreak;
        }
        const unsigned long recoveredStreak = telemetryZeroRoomStreak;
        telemetryZeroRoomStreak = 0;
        telemetrySentCount++;
        telemetrySeq++;
        float angleError = roll - angleSetpoint;
        float yawError = yaw - (float)yawSetpoint;
        while (yawError > 180.0f) yawError -= 360.0f;
        while (yawError < -180.0f) yawError += 360.0f;
        const char* modeStr = (controlMode == MODE_DIAGNOSTIC) ? "DIAG" : "PID";
        // Seq/ms distinguish "firmware never generated" vs "host delivered late".
        Serial.printf("R:%.2f,P:%.2f,Y:%.2f,AI:%.2f,Err:%.2f,YawErr:%.2f,Vel:%.3f,RawVel:%.3f,VelSet:%.3f,VelPID:%.3f,RollOut:%.2f,YawOut:%.2f,Left:%.2f,Right:%.2f,Setpt:%.2f,Mode:%s,Yaw:%s,Log:%s,GyroRate:%.4f,Seq:%lu,Ms:%lu,LoopUs:%lu,MaxLoopUs:%lu,Arm:%d\n",
                     roll, pitch, yaw, angleInput, angleError, yawError, filteredVelocity, avgVelocity, velocitySetpoint, angleSetpointFromVel,
                     motorCurrent, yawOutput, leftMotorCurrent, rightMotorCurrent, angleSetpoint,
                     modeStr, yawControlEnabled ? "ON" : "OFF", loggingEnabled ? "ON" : "OFF", gyroRollRate,
                     telemetrySeq, millis(), lastLoopUs, maxLoopUs, motorOutputEnabled ? 1 : 0);

        // After a long TX starvation streak, emit one compact recovery line.
        if (recoveredStreak >= 10 && Serial.availableForWrite() >= 120) {
          Serial.printf("TEL: sent=%lu skip=%lu streak=%lu maxStreak=%lu room=%d loopUs=%lu drainUs=%lu drainN=%lu\n",
                        telemetrySentCount, telemetrySkipCount, recoveredStreak,
                        telemetryMaxZeroRoomStreak, usbRoom, telemetryMaxLoopUs,
                        telemetryMaxImuDrainUs, telemetryMaxImuDrainEvents);
        }

        static unsigned long lastGainsPrint = 0;
        if (millis() - lastGainsPrint >= 1000 && Serial.availableForWrite() >= 100) {
          lastGainsPrint = millis();
          Serial.printf("GAINS:Kp=%.2f,Ki=%.2f,Kd=%.3f,Dsrc=gyro,Setpt:%.2f,MaxI=%.1f,Filt=%.2f,VelLoop=%d,Notch=%d,Shake=%d,Dither=%.2f@%.0fHz\n",
                        Kp, Ki, Kd, baseSetpoint, maxCurrent, angleFilterAlpha,
                        useVelocityLoop ? 1 : 0, wobbleFilterEnabled ? 1 : 0, 1 /* shake filter */, ditherEnabled ? DITHER_AMPLITUDE : 0.0f, DITHER_FREQ_HZ);
        }
      } else {
        telemetrySkipCount++;
        telemetryZeroRoomStreak++;
        if (telemetryZeroRoomStreak > telemetryMaxZeroRoomStreak) {
          telemetryMaxZeroRoomStreak = telemetryZeroRoomStreak;
        }
      }
    } else {
      static unsigned long lastIMUWarning = 0;
      if (millis() - lastIMUWarning > 2000 && usbRoom >= 64) {
        Serial.println("⚠️  IMU NOT WORKING - Motors DISABLED");
        lastIMUWarning = millis();
      }
    }
  }

  // Warn only. Cutting the motors here would make the robot fall.
  if (battery_update(&battery, batteryVolts(), millis()) &&
      Serial.availableForWrite() >= 120) {
    battery_warned(&battery, millis());
    Serial.printf("⚠️  BATTERY LOW: %.1f V — support the robot, disarm and charge\n", battery.volts);
  }
  digitalWrite(BUZZER_PIN, battery_buzzer_on(battery_level(&battery), millis()) ? BUZZER_ON : BUZZER_OFF);
  static unsigned long lastBatteryLine = 0;
  if (millis() - lastBatteryLine >= 1000) {
    char line[32];
    const int n = battery_format_line(line, sizeof(line), &battery, motorOutputEnabled);
    if (n > 0 && BATTERY_LINK_SERIAL.availableForWrite() >= n) {
      lastBatteryLine = millis();
      BATTERY_LINK_SERIAL.write((const uint8_t*)line, (size_t)n);
    }
  }

  // Link health at 1 Hz while streaming, so GUI logs prove both VESCs were answering.
  static unsigned long lastVescLinePrint = 0;
  if (streamData && (millis() - lastVescLinePrint >= 1000) && Serial.availableForWrite() >= 240) {
    lastVescLinePrint = millis();
    const unsigned long n = millis();
    Serial.printf("VESC: reqLink=%d L=%s age=%ld V=%.1f I=%.2f F=%u | R=%s age=%ld V=%.1f I=%.2f F=%u\n",
                  motorLinkState.require_link_to_arm ? 1 : 0,
                  !motorLinkState.left_ok_seen ? "NO" : (motorLinkState.left_faulted ? "LOST" : "OK"),
                  motorLinkState.left_ok_seen ? (long)(n - motorLinkState.left_last_rx_ms) : -1L,
                  vescLeftStatus.vin_v, vescLeftStatus.motor_a, (unsigned)vescLeftStatus.fault,
                  !motorLinkState.right_ok_seen ? "NO" : (motorLinkState.right_faulted ? "LOST" : "OK"),
                  motorLinkState.right_ok_seen ? (long)(n - motorLinkState.right_last_rx_ms) : -1L,
                  vescRightStatus.vin_v, vescRightStatus.motor_a, (unsigned)vescRightStatus.fault);
    printVescDiagLine(n);
  }

  // IMU bus health at 1 Hz while streaming. busy = share of time spent reading the IMU.
  static unsigned long lastI2cLinePrint = 0;
  const unsigned long i2cWindowMs = millis() - lastI2cLinePrint;
  if (streamData && i2cWindowMs >= 1000 && Serial.availableForWrite() >= 200) {
    lastI2cLinePrint = millis();
    const float perSec = 1000.0f / (float)i2cWindowMs;
    Serial.printf("I2C:khz=%lu,rv=%.0f,gyro=%.0f,readUs=%lu,maxReadUs=%lu,busy=%.0f,step=%.2f,empty=%lu,bad=%lu,resets=%lu,timeouts=%lu\n",
                  (unsigned long)(imuBusClockHz / 1000),
                  imuBusStats.rv * perSec, imuBusStats.gyro * perSec,
                  imuBusStats.reads ? imuBusStats.readUs / imuBusStats.reads : 0UL,
                  imuBusStats.maxReadUs,
                  imuBusStats.readUs * perSec / 10000.0f, imuBusStats.maxStepDeg,
                  imuBusEmptyTotal, imuBusBadTotal, imuBusResetTotal, imuBusTimeoutTotal);
    imuBusStats = {};
  }

  // Wheel feedback, wheel match and outer-loop gains at 1 Hz while streaming.
  static unsigned long lastWheelsLinePrint = 0;
  const unsigned long wheelsWindowMs = millis() - lastWheelsLinePrint;
  if (streamData && wheelsWindowMs >= 1000 && Serial.availableForWrite() >= 280) {
    lastWheelsLinePrint = millis();
    const float perSec = 1000.0f / (float)wheelsWindowMs;
    Serial.printf("WHEELS:hzL=%.0f,hzR=%.0f,match=%d,trim=%.3f,diff=%.3f,velKp=%.2f,velKi=%.2f,yawKp=%.2f,hold=%d,pos=%.3f,posErr=%.3f,posTrim=%.2f,phone=%d,drive=%.3f,turn=%.2f,badLines=%lu,gyroZ=%.1f\n",
                  vescLeftReplies * perSec, vescRightReplies * perSec,
                  wheelMatchEnabled ? 1 : 0, wheelMatch.trim_a, wheelMatch.diff_a,
                  Kp_vel, Ki_vel, Kp_yaw, positionHoldEnabled ? 1 : 0, robotPositionM(),
                  positionHoldEnabled ? positionHold.error_m : 0.0f, positionHoldEnabled ? positionHold.trim_deg : 0.0f,
                  drive_link_present(&phoneDrive, millis()) ? 1 : 0, driveSpeed, driveTurnRate,
                  (unsigned long)phoneDrive.bad_lines, gyroYawRaw * (float)(180.0 / PI));
    vescLeftReplies = vescRightReplies = 0;
  }

  // Periodic TEL summary while streaming (only when TX has room).
  if (streamData && (millis() - lastTelemetryDiagMs >= 5000)) {
    lastTelemetryDiagMs = millis();
    const int room = Serial.availableForWrite();
    if (room >= 120) {
      Serial.printf("TEL: att=%lu sent=%lu skip=%lu maxStreak=%lu room=%d loopUs=%lu drainUs=%lu drainN=%lu\n",
                    telemetryAttemptCount, telemetrySentCount, telemetrySkipCount,
                    telemetryMaxZeroRoomStreak, room, telemetryMaxLoopUs,
                    telemetryMaxImuDrainUs, telemetryMaxImuDrainEvents);
    }
    maxLoopUs = 0;
  }

  serviceRecorder();

  unsigned long thisLoopUs = micros() - loopStartUs;
  if (thisLoopUs > maxLoopUs) maxLoopUs = thisLoopUs;
  if (thisLoopUs > telemetryMaxLoopUs) telemetryMaxLoopUs = thisLoopUs;
  lastLoopUs = thisLoopUs;

  // Heartbeat LED
  static unsigned long lastHeartbeat = 0;
  unsigned long heartbeatTime = millis() - lastHeartbeat;
  if (heartbeatTime >= 5000) {
    lastHeartbeat = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }
}

// Loads a complete set of balance gains in one step. Setpoint, current limit and yaw stay as they are (key '3' then sets the last two).
static void loadGainSet(const char* name, double kp, double kd, double kpVel, double kiVel) {
  if (motorOutputEnabled) {
    Serial.printf("⚠️  Gain Set %s REJECTED while armed — disarm first\n", name);
    return;
  }
  Kp = kp;
  Ki = 0.0;
  Kd = kd;
  Kp_vel = kpVel;
  Ki_vel = kiVel;
  Kd_vel = 0.0;
  applyBalanceTunings();
  velocityPID.SetTunings(Kp_vel, Ki_vel, Kd_vel);
  wobbleFilterEnabled = true;  // these gains rely on it
  positionHoldEnabled = false;
  setVelocityLoop(true);
  Serial.printf("Gain Set %s: Kp=%.2f Ki=%.2f Kd=%.3f VelKp=%.2f VelKi=%.2f, velocity loop ON, wobble filter ON (not saved)\n",
                name, Kp, Ki, Kd, Kp_vel, Ki_vel);
}

void handleCommand(char cmd) {
  if (motorOutputEnabled && is_gain_key(cmd)) {
    Serial.printf("⚠️  Gain or filter change ('%c') REJECTED while armed — disarm first\n", cmd);
    return;
  }
  if (motorOutputEnabled && (cmd == '6' || cmd == 'V')) {
    // These had no timeout: the robot kept driving if the cable came out.
    Serial.println("⚠️  Speed keys ('6', 'V') REJECTED while armed — use the phone or #VEL");
    return;
  }
  switch (cmd) {
    case 'l':
    case 'L':
      startLogging();
      break;
      
    case 's':
    case 'S':
      stopLogging();
      break;
      
    case 'w':
    case 'W':
      // Velocity Kp tuning (always available, regardless of logging status)
      if (cmd == 'w') {
        // Decrease velocity Kp
        Kp_vel -= (fineAdjust ? KP_VEL_STEP_FINE : KP_VEL_STEP_COARSE);
        if (Kp_vel < 0) Kp_vel = 0;
      } else {
        // Increase velocity Kp
        Kp_vel += (fineAdjust ? KP_VEL_STEP_FINE : KP_VEL_STEP_COARSE);
      }
      velocityPID.SetTunings(Kp_vel, Ki_vel, Kd_vel);
      Serial.printf("Velocity Kp = %.3f (%s)\n", Kp_vel, (cmd == 'w') ? "decreased" : "increased");
      break;
      
    case 'c':
    case 'C':
      clearLogBuffer();
      break;
      
    case 'b':
    case 'B':
      // Download logged data (moved from 'w'/'W' to avoid conflict with Velocity Kp tuning)
      if (loggingEnabled || logIndex > 0 || bufferFull) {
        downloadLogData();
      } else {
        Serial.println("No log data available. Use 'l' to start logging first.");
      }
      break;
      
    case ' ':
      streamData = !streamData;
      if (streamData) {
        Serial.println("\n✅ Data streaming RESUMED");
      } else {
        Serial.println("\n⏸️  Data streaming PAUSED");
      }
      break;

    case '!':
      // Force stream ON (GUI connect handshake). Avoids unreliable double-SPACE toggle.
      // Do not Serial.flush() here — on Teensy 4 CDC that can stall loop() while TX drains.
      streamData = true;
      lastPrint = 0;  // emit first frame ASAP
      telemetryAttemptCount = 0;
      telemetrySentCount = 0;
      telemetrySkipCount = 0;
      telemetrySeq = 0;
      telemetryZeroRoomStreak = 0;
      telemetryMaxZeroRoomStreak = 0;
      telemetryMaxLoopUs = 0;
      telemetryMaxImuDrainUs = 0;
      telemetryMaxImuDrainEvents = 0;
      lastTelemetryDiagMs = 0;
      line_parser_init(&lineParserState);
      velocitySetpoint = 0.0;
      angleSetpointFromVel = 0.0;
      lastAngleSetpointFromVel = 0.0f;
      yawSetpoint = yaw;
      cmd_timeout_init(&cmdTimeoutState);
      host_guard_on_connect(&hostSessionGuard, millis());
      Serial.println("\n✅ Data streaming FORCED ON");
      break;
    
    // DIAGNOSTIC MODE
    case 'd':
      if (motorOutputEnabled) {
        Serial.println("⚠️  Mode switch ('d') REJECTED while armed — disarm first");
        break;
      }
      controlMode = (controlMode == MODE_DIAGNOSTIC) ? MODE_PID : MODE_DIAGNOSTIC;
      if (controlMode == MODE_DIAGNOSTIC) {
        Serial.println("🔧 DIAGNOSTIC MODE: Direct angle→current mapping (no PID)");
      } else {
        Serial.println("✅ PID MODE: Normal cascaded control enabled");
      }
      break;
    
    // === CHANGED === v = toggle velocity loop (single-loop mode when off). 6/V = decrease/increase setpoint.
    case 'v':
      if (motorOutputEnabled) {
        Serial.println("⚠️  Mode switch ('v') REJECTED while armed — disarm first");
        break;
      }
      if (FORCE_SINGLE_LOOP_MODE) {
        Serial.println("Velocity loop disabled by FORCE_SINGLE_LOOP_MODE (compile-time)");
      } else {
        setVelocityLoop(!useVelocityLoop);
        Serial.println(useVelocityLoop ? "Velocity loop ENABLED ('k' saves this)"
                                       : "Velocity loop DISABLED (single-loop mode)");
      }
      break;

    case '6':
      velocitySetpoint -= (fineAdjust ? VELOCITY_STEP_FINE : VELOCITY_STEP_COARSE);
      if (velocitySetpoint < -VELOCITY_MAX) velocitySetpoint = -VELOCITY_MAX;
      Serial.printf("Velocity Setpoint = %.3f m/s (decreased)\n", velocitySetpoint);
      break;

    case 'V':
      velocitySetpoint += (fineAdjust ? VELOCITY_STEP_FINE : VELOCITY_STEP_COARSE);
      if (velocitySetpoint > VELOCITY_MAX) velocitySetpoint = VELOCITY_MAX;
      Serial.printf("Velocity Setpoint = %.3f m/s (increased)\n", velocitySetpoint);
      break;

    case '0':
      velocitySetpoint = 0.0;
      drive_link_stop(&phoneDrive);
      Serial.println("Velocity Setpoint = 0.000 m/s (stop and balance)");
      break;

    case 'o':
    case 'O':
      if (motorOutputEnabled) {
        forceImmediateMotorStop(FAULT_NONE);
        Serial.println("Motor Output: DISABLED");
      } else {
        Serial.println("Motor Output: ARM REJECTED — single-key 'o' disabled for arming; send #ARM (or #CLEAR then #ARM if latched)");
      }
      break;
    
    // VELOCITY PID TUNING (PI only - Kd always 0)
    case 'e':
    case 'E':
      if (cmd == 'e') {
        Ki_vel -= (fineAdjust ? KI_VEL_STEP_FINE : KI_VEL_STEP_COARSE);
        if (Ki_vel < 0) Ki_vel = 0;
      } else {
        Ki_vel += (fineAdjust ? KI_VEL_STEP_FINE : KI_VEL_STEP_COARSE);
      }
      Kd_vel = 0.0;  // Always keep Kd = 0 (PI only)
      velocityPID.SetTunings(Kp_vel, Ki_vel, Kd_vel);
      Serial.printf("Velocity Ki = %.3f (%s)\n", Ki_vel, (cmd == 'e') ? "decreased" : "increased");
      break;
    
    case 'r':
    case 'R':
      // Kd tuning disabled - velocity loop is PI only
      Serial.println("Velocity Kd is always 0 (PI only controller)");
      break;

    // ANGLE PID TUNING
    case 'p':
      Kp -= (fineAdjust ? KP_STEP_FINE : KP_STEP_COARSE); if (Kp < 0) Kp = 0;
      applyBalanceTunings();
      Serial.printf("Angle Kp = %.2f (decreased)\n", Kp);
      break;
      
    case 'P':
      Kp += (fineAdjust ? KP_STEP_FINE : KP_STEP_COARSE);
      applyBalanceTunings();
      Serial.printf("Angle Kp = %.2f (increased)\n", Kp);
      break;
    
    case 'i':
      Ki -= (fineAdjust ? KI_STEP_FINE : KI_STEP_COARSE); if (Ki < 0) Ki = 0;
      applyBalanceTunings();
      Serial.printf("Angle Ki = %.2f (decreased)\n", Ki);
      break;
      
    case 'I':
      Ki += (fineAdjust ? KI_STEP_FINE : KI_STEP_COARSE);
      applyBalanceTunings();
      Serial.printf("Angle Ki = %.2f (increased)\n", Ki);
      break;
    
    case 'j':
    case 'J':
      Kd -= (fineAdjust ? KD_STEP_FINE : KD_STEP_COARSE); if (Kd < 0) Kd = 0;
      applyBalanceTunings();
      Serial.printf("Angle Kd = %.3f (decreased, gyro-rate D)\n", Kd);
      break;
      
    case 'D':
      Kd += (fineAdjust ? KD_STEP_FINE : KD_STEP_COARSE);
      applyBalanceTunings();
      Serial.printf("Angle Kd = %.3f (increased, gyro-rate D)\n", Kd);
      break;

    case 'a':
      angleFilterAlpha -= (fineAdjust ? 0.01f : 0.05f);
      if (angleFilterAlpha < ANGLE_FILTER_ALPHA_MIN) angleFilterAlpha = ANGLE_FILTER_ALPHA_MIN;
      Serial.printf("Angle Filter Alpha = %.2f (decreased, more smoothing)\n", angleFilterAlpha);
      break;

    case 'A':
      angleFilterAlpha += (fineAdjust ? 0.01f : 0.05f);
      if (angleFilterAlpha > 1.0f) angleFilterAlpha = 1.0f;
      Serial.printf("Angle Filter Alpha = %.2f (increased, less smoothing)\n", angleFilterAlpha);
      break;
    
    // ANGLE SETPOINT tuning
    case 'z':
      baseSetpoint -= (fineAdjust ? SETPOINT_STEP_FINE : SETPOINT_STEP_COARSE);
      Serial.printf("Base Angle Setpoint = %.2f° (decreased)\n", baseSetpoint);
      Serial.printf("Current roll: %.2f°, Error: %.2f°\n", roll, roll - angleSetpoint);
      break;
      
    case 'Z':
      baseSetpoint += (fineAdjust ? SETPOINT_STEP_FINE : SETPOINT_STEP_COARSE);
      Serial.printf("Base Angle Setpoint = %.2f° (increased)\n", baseSetpoint);
      Serial.printf("Current roll: %.2f°, Error: %.2f°\n", roll, roll - angleSetpoint);
      break;
    
    // MAX CURRENT tuning
    case 'm':
      // Floor 0.0 so we can A/B: arm + continuous VESC setCurrent(0) with no torque.
      maxCurrent -= (fineAdjust ? MAXCURRENT_STEP_FINE : MAXCURRENT_STEP_COARSE); if (maxCurrent < 0.0) maxCurrent = 0.0;
      balancePID.SetOutputLimits(-maxCurrent, maxCurrent);
      yawPID.SetOutputLimits(-maxCurrent, maxCurrent);
      Serial.printf("Max Current = %.1fA (decreased)\n", maxCurrent);
      break;
      
    case 'M':
      if (motorOutputEnabled) {
        Serial.println("⚠️  Max current increase ('M') REJECTED while armed — disarm first");
        break;
      }
      maxCurrent += (fineAdjust ? MAXCURRENT_STEP_FINE : MAXCURRENT_STEP_COARSE);
      if (maxCurrent > BENCH_HARD_CURRENT_CEILING_A) maxCurrent = BENCH_HARD_CURRENT_CEILING_A;
      balancePID.SetOutputLimits(-maxCurrent, maxCurrent);
      yawPID.SetOutputLimits(-maxCurrent, maxCurrent);
      Serial.printf("Max Current = %.1fA (ceiling %.1fA)\n", maxCurrent, BENCH_HARD_CURRENT_CEILING_A);
      break;
    
    // MIN CURRENT (deadzone) CONTROL
    // SAVE SETTINGS
    case 'k':
    case 'K':
      if (motorOutputEnabled) {
        Serial.println("⚠️  EEPROM save ('k') REJECTED while armed — disarm first");
        break;
      }
      saveSettings();
      Serial.printf("✅ Settings saved to EEPROM (max current %.1f A, position hold %s, heading hold %s)\n", maxCurrent,
                    positionHoldEnabled ? "ON" : "OFF", yawControlEnabled ? "ON" : "OFF");
      break;
    
    // LOAD SETTINGS
    case 'g':
    case 'G':
      if (motorOutputEnabled) {
        Serial.println("⚠️  EEPROM load ('g') REJECTED while armed — disarm first");
        break;
      }
      if (loadSettings()) {
        loadWheelMatch();
        positionHoldEnabled = loadPositionHoldEnabled();
        setVelocityLoop(loadVelocityLoopEnabled());
        applyBalanceTunings();
        balancePID.SetOutputLimits(-maxCurrent, maxCurrent);
        velocityPID.SetTunings(Kp_vel, Ki_vel, Kd_vel);
        yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
        yawPID.SetOutputLimits(-maxCurrent, maxCurrent);
        Serial.println("✅ Settings loaded from EEPROM");
        printTuningValues();
      } else {
        Serial.println("⚠️  No saved settings found");
      }
      break;
    
    case 't':
    case 'T':
      fineAdjust = !fineAdjust;
      Serial.printf("Fine Adjust: %s\n", fineAdjust ? "ON" : "OFF");
      break;
    
    // YAW PID TUNING (from single-loop, kept for compatibility)
    case 'y':
      if (isnan(Kp_yaw) || isinf(Kp_yaw)) Kp_yaw = 0.5;
      Kp_yaw -= (fineAdjust ? KP_YAW_STEP_FINE : KP_YAW_STEP_COARSE); if (Kp_yaw < 0) Kp_yaw = 0;
      yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
      Serial.printf("Yaw Kp = %.2f (decreased)\n", Kp_yaw);
      break;
      
    case 'Y':
      if (isnan(Kp_yaw) || isinf(Kp_yaw)) Kp_yaw = 0.5;
      Kp_yaw += (fineAdjust ? KP_YAW_STEP_FINE : KP_YAW_STEP_COARSE);
      yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
      Serial.printf("Yaw Kp = %.2f (increased)\n", Kp_yaw);
      break;
    
    case 'u':
      if (isnan(Ki_yaw) || isinf(Ki_yaw)) Ki_yaw = 0.0;
      Ki_yaw -= (fineAdjust ? KI_STEP_FINE : KI_STEP_COARSE); if (Ki_yaw < 0) Ki_yaw = 0;
      if (isnan(Kp_yaw) || isinf(Kp_yaw)) Kp_yaw = 0.5;
      if (isnan(Kd_yaw) || isinf(Kd_yaw)) Kd_yaw = 0.1;
      yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
      Serial.printf("Yaw Ki = %.2f (decreased)\n", Ki_yaw);
      break;
      
    case 'U':
      if (isnan(Ki_yaw) || isinf(Ki_yaw)) Ki_yaw = 0.0;
      Ki_yaw += (fineAdjust ? KI_STEP_FINE : KI_STEP_COARSE);
      if (isnan(Kp_yaw) || isinf(Kp_yaw)) Kp_yaw = 0.5;
      if (isnan(Kd_yaw) || isinf(Kd_yaw)) Kd_yaw = 0.1;
      yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
      Serial.printf("Yaw Ki = %.2f (increased)\n", Ki_yaw);
      break;
    
    case 'h':
      if (isnan(Kd_yaw) || isinf(Kd_yaw)) Kd_yaw = 0.1;
      Kd_yaw -= (fineAdjust ? KD_STEP_FINE : KD_STEP_COARSE); if (Kd_yaw < 0) Kd_yaw = 0;
      if (isnan(Kp_yaw) || isinf(Kp_yaw)) Kp_yaw = 0.5;
      if (isnan(Ki_yaw) || isinf(Ki_yaw)) Ki_yaw = 0.0;
      yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
      Serial.printf("Yaw Kd = %.3f (decreased)\n", Kd_yaw);
      break;
      
    case 'H':
      if (isnan(Kd_yaw) || isinf(Kd_yaw)) Kd_yaw = 0.1;
      Kd_yaw += (fineAdjust ? KD_STEP_FINE : KD_STEP_COARSE);
      if (isnan(Kp_yaw) || isinf(Kp_yaw)) Kp_yaw = 0.5;
      if (isnan(Ki_yaw) || isinf(Ki_yaw)) Ki_yaw = 0.0;
      yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
      Serial.printf("Yaw Kd = %.3f (increased)\n", Kd_yaw);
      break;
    
    case 'f':
    case 'F':
      // Heading target is only snapped to the current yaw at #ARM, so enabling
      // yaw mid-run could command a full-clamp spin toward a stale heading.
      if (motorOutputEnabled) {
        Serial.println("⚠️  Mode switch ('f') REJECTED while armed — disarm first");
        break;
      }
      yawControlEnabled = !yawControlEnabled;
      if (yawControlEnabled) rearmYawPID();
      Serial.printf("Yaw Control: %s\n", yawControlEnabled ? "ENABLED" : "DISABLED");
      break;
    
    // Dither only adds 0.08 A, so it may be toggled while armed for a direct comparison.
    case '7':
      ditherEnabled = !ditherEnabled;
      Serial.printf("Dither: %s\n", ditherEnabled ? "ON" : "OFF");
      break;

    // Gain sets calculated together offline (see BALANCE_TUNING_ROADMAP.md). Loading one does not save it:
    // press 'k' afterwards to start up in it.
    case '1':
      loadGainSet("A", 1.5, 0.120, 3.0, 0.60);
      break;
    // Set B ('2': Kp 2.0, Kd 0.150) was removed: it burst into 50 Hz shaking at the 3 A limit
    // in fast_20261229_154134.csv and fast_20261229_154151.csv.
    // Set C is A's balance gains plus position hold and heading hold.
    case '3':
      if (motorOutputEnabled) {
        Serial.println("⚠️  Gain Set C REJECTED while armed — disarm first");
        break;
      }
      loadGainSet("C", 1.5, 0.120, 6.0, 0.60);
      Kp_yaw = 0.05;
      Ki_yaw = 0.0;
      Kd_yaw = 0.0;
      yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
      yawControlEnabled = true;
      rearmYawPID();
      positionHoldEnabled = true;
      // 3 A could not catch a firm push. Simulated with these gains, 4 A survives harder ones and shakes no more easily.
      maxCurrent = constrain(4.0f, 0.0f, BENCH_HARD_CURRENT_CEILING_A);
      balancePID.SetOutputLimits(-maxCurrent, maxCurrent);
      yawPID.SetOutputLimits(-maxCurrent, maxCurrent);
      Serial.printf("Gain Set C: position hold ON, heading hold ON (Yaw Kp=0.05), max current %.1f A\n", maxCurrent);
      break;

    case '4':
      if (motorOutputEnabled) {
        Serial.println("⚠️  Position hold ('4') REJECTED while armed — disarm first");
        break;
      }
      positionHoldEnabled = !positionHoldEnabled;
      Serial.printf("Position Hold: %s%s\n", positionHoldEnabled ? "ON" : "OFF",
                    positionHoldEnabled && !useVelocityLoop ? " (needs the velocity loop ON)" : "");
      break;

    case 'q':
      Serial.printf("Shake Filter: always ON (%.0f Hz, damping only)\n", SHAKE_FILTER_HZ);
      break;

    case 'n':
      wobbleFilterEnabled = !wobbleFilterEnabled;
      Serial.printf("Wobble Filter: %s (%.0f Hz, damping only)\n",
                    wobbleFilterEnabled ? "ON" : "OFF", WOBBLE_FILTER_HZ);
      break;

    // Wheel match changes how the wheels are driven, so disarmed only.
    case '9':
      if (motorOutputEnabled) {
        Serial.println("⚠️  Wheel match ('9') REJECTED while armed — disarm first");
        break;
      }
      wheelMatchEnabled = !wheelMatchEnabled;
      wheel_match_rest(&wheelMatch);
      Serial.printf("Wheel Match: %s (learned %.3f A)\n", wheelMatchEnabled ? "ON" : "OFF", wheelMatch.trim_a);
      break;

    // Start learning again, for example after a rebuild.
    case '5':
      if (motorOutputEnabled) {
        Serial.println("⚠️  Wheel match forget ('5') REJECTED while armed — disarm first");
        break;
      }
      wheelMatch = {};
      Serial.println("Wheel Match: learned value cleared (press 'k' to save)");
      break;

    // IMU bus speed: 100 <-> 400 kHz. Disarmed only, since a bad link drops the IMU.
    case '8':
      if (motorOutputEnabled) {
        Serial.println("⚠️  IMU bus speed ('8') REJECTED while armed — disarm first");
        break;
      }
      imuBusClockHz = (imuBusClockHz == I2C_CLOCK_FAST_HZ) ? I2C_CLOCK_STANDARD_HZ : I2C_CLOCK_FAST_HZ;
      applyImuBusClock();
      imu_recovery_request_gyro(&imuRecoveryState, millis());  // gyro rate follows the bus speed
      imuBusEmptyTotal = imuBusBadTotal = imuBusResetTotal = imuBusTimeoutTotal = 0;
      Serial.printf("IMU Bus: %lu kHz (registers ~%lu kHz)\n",
                    (unsigned long)(imuBusClockHz / 1000), readImuBusKhz());
      break;

    // Show current settings
    case 'x':
    case 'X':
      printTuningValues();
      Serial.println("CURRENT STATE:");
      Serial.printf("  Roll: %.2f° (target: %.2f°, error: %.2f°)\n", roll, angleSetpoint, roll - angleSetpoint);
      Serial.printf("  Velocity: %.3f m/s (raw) / %.3f m/s (filtered) (target: %.3f m/s, error: %.3f m/s)\n", 
                   avgVelocity, filteredVelocity, velocitySetpoint, filteredVelocity - velocitySetpoint);
      Serial.printf("  Velocity PID Output: %.2f° (angle offset)\n", angleSetpointFromVel);
      Serial.printf("  Yaw: %.2f° (target: %.2f°, error: %.2f°)\n", yaw, yawSetpoint, yaw - yawSetpoint);
      Serial.printf("  Base Setpoint: %.2f°  Velocity Offset: %.2f°\n", baseSetpoint, angleSetpointFromVel);
      Serial.printf("  Motor Current: %.2fA  Yaw Output: %.2fA\n", motorCurrent, yawOutput);
      Serial.printf("  Control Mode: %s  Yaw Control: %s\n", 
                    (controlMode == MODE_DIAGNOSTIC) ? "DIAGNOSTIC" : "PID",
                    yawControlEnabled ? "ENABLED" : "DISABLED");
      Serial.printf("  INT pin %d: %s  HINT low=%lu high=%lu  loopUs=%lu  maxLoopUs=%lu  RV=%lu Hz\n",
                    BNO085_INT_PIN,
                    digitalRead(BNO085_INT_PIN) == LOW ? "LOW (ready)" : "HIGH (idle)",
                    hintLowCount, hintHighCount, lastLoopUs, maxLoopUs,
                    (unsigned long)IMU_UPDATE_RATE_HZ);
      Serial.println("════════════════════════════════════════════════════\n");
      break;
      
    case '@':
      // SYNC command - outputs all parameters in machine-readable format for GUI sync
      // Format: SYNC:key=value,key=value,...
      sendSyncData();
      break;
  }
}

// Send all tuning parameters in machine-readable format for GUI synchronization
void sendSyncData() {
  Serial.printf("SYNC:Kp=%.3f,Ki=%.3f,Kd=%.3f,Kp_vel=%.3f,Ki_vel=%.3f,Kd_vel=%.3f,"
                "Kp_yaw=%.3f,Ki_yaw=%.3f,Kd_yaw=%.3f,setpoint=%.3f,maxCurrent=%.2f,"
                "angleFilterAlpha=%.3f,"
                "velSetpoint=%.3f,yawEnabled=%d,fineAdjust=%d,useVelLoop=%d,"
                "leftMotorSign=%.1f,rightMotorSign=%.1f,leftVelSign=%.1f,rightVelSign=%.1f\n",
                Kp, Ki, Kd,
                Kp_vel, Ki_vel, Kd_vel,
                Kp_yaw, Ki_yaw, Kd_yaw,
                baseSetpoint, maxCurrent,
                angleFilterAlpha,
                velocitySetpoint, yawControlEnabled ? 1 : 0, fineAdjust ? 1 : 0, useVelocityLoop ? 1 : 0,
                LEFT_MOTOR_DIRECTION_SIGN, RIGHT_MOTOR_DIRECTION_SIGN,
                LEFT_VELOCITY_SIGN, RIGHT_VELOCITY_SIGN);
}

void printTuningValues() {
  // Full multi-line dump floods USB CDC while streaming and stalls VESC UART
  // (motors freeze). Keep a one-liner when the live stream is on; use '@' SYNC
  // for machine-readable params.
  if (streamData) {
    if (Serial.availableForWrite() < 160) {
      return;
    }
    Serial.printf(
      "TUNE: mot=%s velLoop=%d Kp=%.2f Ki=%.2f Kd=%.3f set=%.2f maxI=%.1f "
      "KpV=%.2f KiV=%.2f velSet=%.3f fine=%d mode=%s\n",
      motorOutputEnabled ? "ON" : "OFF",
      useVelocityLoop ? 1 : 0,
      Kp, Ki, Kd, baseSetpoint, maxCurrent,
      Kp_vel, Ki_vel, velocitySetpoint,
      fineAdjust ? 1 : 0,
      (controlMode == MODE_DIAGNOSTIC) ? "DIAG" : "PID");
    return;
  }

  Serial.println("\n╔════════════════════════════════════════════════════╗");
  Serial.println("║         CURRENT TUNING VALUES                      ║");
  Serial.println("╚════════════════════════════════════════════════════╝");
  Serial.println("VELOCITY PID CONTROL (Outer Loop - PI only):");
  Serial.printf("  useVelocityLoop: %s  (v to toggle, OFF = single-loop mode)\n", useVelocityLoop ? "ON" : "OFF");
  Serial.printf("  Motor Output: %s (o to toggle dry-run)\n", motorOutputEnabled ? "ENABLED" : "DISABLED");
  Serial.printf("  Velocity Kp: %.3f  Velocity Ki: %.3f  Velocity Kd: %.3f (always 0)\n", Kp_vel, Ki_vel, Kd_vel);
  Serial.printf("  Velocity Setpoint: %.3f m/s  VESC Filt: %.3f m/s  VESC Raw: %.3f m/s\n",
                velocitySetpoint, filteredVelocity, avgVelocity);
  Serial.printf("  Velocity PID Output: %.3f° (angle offset, clamped to ±%.1f°, slew limited)\n", angleSetpointFromVel,
                positionHoldEnabled ? POS_HOLD_LEAN_MAX_DEG : VELOCITY_OUTPUT_MAX);
  Serial.printf("  Velocity Deadband: ±%.3f m/s (wheel speed)  Filter time constant: %.3f s\n",
                VELOCITY_DEADBAND, VELOCITY_FILTER_TAU_S);
  Serial.println("ANGLE PID CONTROL (Inner Loop - Balance):");
  Serial.printf("  Angle Kp: %.2f  Angle Ki: %.2f  Angle Kd: %.3f (gyro-rate D, A per deg/s)\n", Kp, Ki, Kd);
  Serial.printf("  Angle Filter Alpha: %.2f (~%.0f Hz cutoff)\n", angleFilterAlpha, -logf(1.0f - angleFilterAlpha) / (2.0f * PI * IMU_REPORT_INTERVAL_US * 1.0e-6f));
  Serial.printf("  Base Angle Setpoint: %.2f°\n", baseSetpoint);
  Serial.printf("  Active Setpoint: %.2f° (base + velocity offset)\n", angleSetpoint);
  Serial.println("YAW PID CONTROL (Rotation):");
  Serial.printf("  Kp_yaw: %.2f  Ki_yaw: %.2f  Kd_yaw: %.3f\n", Kp_yaw, Ki_yaw, Kd_yaw);
  Serial.printf("  Yaw Setpoint: %.2f°  Yaw Control: %s\n", yawSetpoint, yawControlEnabled ? "ENABLED" : "DISABLED");
  Serial.println("MOTOR CONTROL:");
  Serial.printf("  Max Current: %.2fA\n", maxCurrent);
  Serial.printf("  Wobble Filter: %s (%.0f Hz)\n", wobbleFilterEnabled ? "ON" : "OFF", WOBBLE_FILTER_HZ);
  Serial.printf("  Dither: %s (±%.2fA @ %.0f Hz)\n", ditherEnabled ? "ON" : "OFF", DITHER_AMPLITUDE, DITHER_FREQ_HZ);
  Serial.printf("  Motor Direction Signs: Left=%.1f, Right=%.1f\n", LEFT_MOTOR_DIRECTION_SIGN, RIGHT_MOTOR_DIRECTION_SIGN);
  Serial.printf("  Velocity Signs: Left=%.1f, Right=%.1f\n", LEFT_VELOCITY_SIGN, RIGHT_VELOCITY_SIGN);
  Serial.println("SYSTEM CONFIG:");
  Serial.printf("  I2C Clock: %lu kHz  IMU Rate: %d Hz\n", (unsigned long)(imuBusClockHz / 1000), IMU_UPDATE_RATE_HZ);
  Serial.printf("  Angle PID Rate: %d Hz  Velocity PID Rate: %d Hz (PI only)\n", 
                1000 / PID_SAMPLE_TIME_MS, 1000 / VELOCITY_PID_SAMPLE_TIME_MS);
  Serial.printf("  Control Mode: %s\n", (controlMode == MODE_DIAGNOSTIC) ? "DIAGNOSTIC" : "PID");
  Serial.printf("  Fine Adjust: %s\n", fineAdjust ? "ON" : "OFF");
  Serial.printf("  Wheel Diameter: %.3f m\n", WHEEL_DIAMETER);
  Serial.println("════════════════════════════════════════════════════");
}

void startLogging() {
  if (!loggingEnabled) {
    loggingEnabled = true;
    logStartTime = millis();
    logIndex = 0;
    bufferFull = false;
    logBufferFullNotified = false;
    Serial.println("\n📊 LOGGING STARTED");
    Serial.println("Data will be logged at 50Hz");
    Serial.println("Press 's' to stop, 'b' to download");
  } else {
    Serial.println("\n⚠️  Logging already active");
  }
}

void stopLogging() {
  if (loggingEnabled) {
    loggingEnabled = false;
    unsigned long logDuration = millis() - logStartTime;
    Serial.printf("\n📊 LOGGING STOPPED\n");
    Serial.printf("Duration: %.1f seconds\n", logDuration / 1000.0);
    Serial.printf("Samples: %d\n", bufferFull ? 1000 : logIndex);
    Serial.println("Press 'b' to download data");
  } else {
    Serial.println("\n⚠️  No active logging session");
  }
}

void logData(float rollPIDOutput, float leftMotorCurrent, float rightMotorCurrent, float yawPIDOutput) {
  if (logIndex < 1000) {
    logBuffer[logIndex].timestamp = millis() - logStartTime;
    logBuffer[logIndex].roll = roll;
    logBuffer[logIndex].pitch = pitch;
    logBuffer[logIndex].yaw = yaw;
    logBuffer[logIndex].pidOutput = rollPIDOutput;
    logBuffer[logIndex].leftCurrent = leftMotorCurrent;
    logBuffer[logIndex].rightCurrent = rightMotorCurrent;
    logBuffer[logIndex].motorsActive = (abs(leftMotorCurrent) > 0.1 || abs(rightMotorCurrent) > 0.1);
    logBuffer[logIndex].velocity = filteredVelocity;  // Log filtered velocity
    logBuffer[logIndex].velocitySetpoint = velocitySetpoint;
    logIndex++;
  } else {
    bufferFull = true;
    if (!logBufferFullNotified) {
      logBufferFullNotified = true;
      Serial.println("\n⚠️  Log buffer full! Logging stopped. Press 'b' to download data.");
      stopLogging();
    }
  }
}

void downloadLogData() {
  if (logIndex == 0 && !bufferFull) {
    Serial.println("\n⚠️  No data to download");
    return;
  }
  
  Serial.println("\n📊 DOWNLOADING LOG DATA");
  Serial.println("Format: timestamp_ms,roll_deg,pitch_deg,yaw_deg,pid_output,left_current_A,right_current_A,motors_active,velocity_mps,velocity_setpoint_mps");
  Serial.println("--- START DATA ---");
  
  int samplesToSend = bufferFull ? 1000 : logIndex;
  
  for (int i = 0; i < samplesToSend; i++) {
    Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%.3f\n",
                 logBuffer[i].timestamp,
                 logBuffer[i].roll,
                 logBuffer[i].pitch,
                 logBuffer[i].yaw,
                 logBuffer[i].pidOutput,
                 logBuffer[i].leftCurrent,
                 logBuffer[i].rightCurrent,
                 logBuffer[i].motorsActive ? 1 : 0,
                 logBuffer[i].velocity,
                 logBuffer[i].velocitySetpoint);
  }
  
  Serial.println("--- END DATA ---");
  Serial.printf("Downloaded %d samples\n", samplesToSend);
  
  // Print control settings for record keeping
  Serial.println("\n=== CONTROL SETTINGS (for records) ===");
  Serial.println("CASCADED PID CONTROL:");
  Serial.printf("  Velocity Kp: %.3f\n", Kp_vel);
  Serial.printf("  Velocity Ki: %.3f\n", Ki_vel);
  Serial.printf("  Velocity Kd: %.3f\n", Kd_vel);
  Serial.printf("  Angle Kp: %.2f\n", Kp);
  Serial.printf("  Angle Ki: %.2f\n", Ki);
  Serial.printf("  Angle Kd: %.3f\n", Kd);
  Serial.printf("  Base Angle Setpoint: %.2f degrees\n", baseSetpoint);
  Serial.println("MOTOR SETTINGS:");
  Serial.printf("  Max Current: %.1f A\n", maxCurrent);
  Serial.printf("  Motor Direction Signs: Left=%.1f, Right=%.1f\n", LEFT_MOTOR_DIRECTION_SIGN, RIGHT_MOTOR_DIRECTION_SIGN);
  Serial.printf("  Velocity Signs: Left=%.1f, Right=%.1f\n", LEFT_VELOCITY_SIGN, RIGHT_VELOCITY_SIGN);
  Serial.println("SYSTEM INFO:");
  Serial.printf("  IMU Update Rate: %d Hz\n", IMU_UPDATE_RATE_HZ);
  Serial.printf("  I2C Clock: %lu kHz\n", (unsigned long)(imuBusClockHz / 1000));
  Serial.printf("  Control Architecture: CASCADED (Velocity→Angle→Current)\n");
  Serial.printf("  Control Mode: %s\n", (controlMode == MODE_DIAGNOSTIC) ? "DIAGNOSTIC" : "PID");
  Serial.printf("  Wheel Diameter: %.3f m\n", WHEEL_DIAMETER);
}

bool loadSettings() {
  SavedSettings settings;
  EEPROM.get(0, settings);
  if (settings.magic != SETTINGS_MAGIC) {
    return false;
  }
  Kp = settings.kp;
  Ki = settings.ki;
  Kd = settings.kd;
  baseSetpoint = settings.baseSetpoint;
  maxCurrent = settings.maxCurrent;
  if (isnan(maxCurrent) || isinf(maxCurrent) || maxCurrent < 0.0f) {
    maxCurrent = 0.0f;
  } else if (maxCurrent > BENCH_HARD_CURRENT_CEILING_A) {
    maxCurrent = BENCH_HARD_CURRENT_CEILING_A;
  }
  Kp_vel = settings.kp_vel;
  Ki_vel = settings.ki_vel;
  Kd_vel = settings.kd_vel;
  Kp_yaw = settings.kp_yaw;
  Ki_yaw = settings.ki_yaw;
  Kd_yaw = settings.kd_yaw;
  yawControlEnabled = settings.yawControlEnabled;
  angleFilterAlpha = settings.angleFilterAlpha;
  
  // Validate and reset if corrupted (PI only - Kd always 0)
  if (isnan(Kp_vel) || isinf(Kp_vel) || Kp_vel < 0 || Kp_vel > 10.0) {
    Kp_vel = 1.0;  // Start at 1.0, then increase to 2.0, 3.0 while keeping clamp/slew limits
  }
  if (isnan(Ki_vel) || isinf(Ki_vel) || Ki_vel < 0 || Ki_vel > 5.0) {
    Ki_vel = 0.0;  // Keep at 0 for initial tuning
  }
  Kd_vel = 0.0;  // Always 0 - PI only controller
  if (isnan(Kp_yaw) || isinf(Kp_yaw) || Kp_yaw < 0 || Kp_yaw > 10.0) {
    Kp_yaw = 0.0;
  }
  if (isnan(Ki_yaw) || isinf(Ki_yaw) || Ki_yaw < 0 || Ki_yaw > 5.0) {
    Ki_yaw = 0.0;
  }
  if (isnan(Kd_yaw) || isinf(Kd_yaw) || Kd_yaw < 0 || Kd_yaw > 5.0) {
    Kd_yaw = 0.0;
  }
  if (isnan(angleFilterAlpha) || isinf(angleFilterAlpha) || angleFilterAlpha < ANGLE_FILTER_ALPHA_MIN || angleFilterAlpha > 1.0f) {
    angleFilterAlpha = 0.25f;
  }
  
  velocityPID.SetTunings(Kp_vel, Ki_vel, Kd_vel);
  applyBalanceTunings();
  yawPID.SetTunings(Kp_yaw, Ki_yaw, Kd_yaw);
  if (!useVelocityLoop || FORCE_SINGLE_LOOP_MODE) {
    angleSetpointFromVel = 0.0;
    angleSetpoint = baseSetpoint;
  } else {
    angleSetpoint = baseSetpoint + angleSetpointFromVel;
  }
  return true;
}

void saveSettings() {
  SavedSettings settings;
  settings.magic = SETTINGS_MAGIC;
  settings.kp = Kp;
  settings.ki = Ki;
  settings.kd = Kd;
  settings.baseSetpoint = baseSetpoint;
  settings.maxCurrent = maxCurrent;
  settings.unusedMinCurrent = 0.0f;
  settings.kp_vel = Kp_vel;
  settings.ki_vel = Ki_vel;
  settings.kd_vel = Kd_vel;
  settings.kp_yaw = Kp_yaw;
  settings.ki_yaw = Ki_yaw;
  settings.kd_yaw = Kd_yaw;
  settings.yawControlEnabled = yawControlEnabled;
  settings.angleFilterAlpha = angleFilterAlpha;
  EEPROM.put(0, settings);

  // Separate slot, so adding it did not invalidate the saved gains above.
  SavedWheelMatch match;
  match.magic = WHEEL_MATCH_MAGIC;
  match.trimA = wheelMatch.trim_a;
  match.enabled = wheelMatchEnabled ? 1u : 0u;
  EEPROM.put(WHEEL_MATCH_EEPROM_ADDR, match);

  SavedVelLoop velLoop;
  velLoop.magic = VEL_LOOP_MAGIC;
  velLoop.enabled = useVelocityLoop ? 1u : 0u;
  EEPROM.put(VEL_LOOP_EEPROM_ADDR, velLoop);

  SavedPosHold posHold;
  posHold.magic = POS_HOLD_MAGIC;
  posHold.enabled = positionHoldEnabled ? 1u : 0u;
  EEPROM.put(POS_HOLD_EEPROM_ADDR, posHold);
}

// Off unless it was saved on, as for the velocity loop below.
static bool loadPositionHoldEnabled() {
  SavedPosHold saved;
  EEPROM.get(POS_HOLD_EEPROM_ADDR, saved);
  return saved.magic == POS_HOLD_MAGIC && saved.enabled == 1u;
}

// Off unless it was saved on. Settings saved by older firmware have no such slot.
static bool loadVelocityLoopEnabled() {
  SavedVelLoop saved;
  EEPROM.get(VEL_LOOP_EEPROM_ADDR, saved);
  return saved.magic == VEL_LOOP_MAGIC && saved.enabled == 1u;
}

static void setVelocityLoop(bool on) {
  useVelocityLoop = on && !FORCE_SINGLE_LOOP_MODE;
  if (useVelocityLoop) {
    rearmVelocityPID();
  } else {
    velocityPID.SetMode(MANUAL);
    angleSetpointFromVel = 0.0;
    lastAngleSetpointFromVel = 0.0;
  }
}

static void loadWheelMatch() {
  SavedWheelMatch match;
  EEPROM.get(WHEEL_MATCH_EEPROM_ADDR, match);
  wheelMatch = {};
  wheelMatchEnabled = false;
  if (match.magic != WHEEL_MATCH_MAGIC) return;
  wheelMatch.trim_a = wheel_match_clamp(match.trimA, WHEEL_MATCH_TRIM_MAX);
  wheelMatchEnabled = (match.enabled == 1u);
}

void clearLogBuffer() {
  logIndex = 0;
  bufferFull = false;
  logBufferFullNotified = false;
  Serial.println("\n🗑️  Log buffer cleared");
}
