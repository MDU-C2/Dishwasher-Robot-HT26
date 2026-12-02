// Dishwasher Robot HT26 - PCA9685 servo + FSR + PAA5100JE optical + VL53L4CD LiDAR controller.
// Board: Arduino UNO R4 WiFi; PCA9685 I2C (Wire): 0x40; VL53L4CD LiDAR I2C (Wire1 / Qwiic).
// FSR inputs (Joy-It SEN-Pressure10): A0 (Finger 1 / ch 5), A1 (Finger 2 / ch 6), A2 (Finger 3 / ch 7).
// Optical flow (PAA5100JE SPI): CS=D10, MOSI=D11, MISO=D12, SCK=D13.
// USB serial protocol at 115200 baud:
//   HELLO / PING
//   SET,<channel>,<angle>     channel 0..7, angle 0..180
//   CAL,<channel>,<min_us>,<center_us>,<max_us>
//   MOTION,<channel>,<enabled>,<max_speed_deg_s>,<acceleration_deg_s2>
//   FSRCAL,<finger_idx>,<contact_thr>,<grip_thr>,<max_thr>,<invert_close>
//   FSRGUARD,<0|1>
//   FSRTARE
//   GRIP,<START|ARM|RELEASE_HOLD|RELEASE|CLOSE_HOLD|OPEN_HOLD|STOP|RESET>
//     STOP latches an auto-grip lockout; RESET clears it so palm-LiDAR auto-grip can trigger again.
//   OPTCAL,<motion_thr>,<squal_thr>[,<window_1_24>,<divisor_1_50>,<smoothing_0_95>[,<creep_counts_0_2000>]]
//   OPTLED,<0|1>
//   OPTZERO
//   LOOPCAL,<trigger_mm>,<dwell_ms>,<slip_vel_mm_s>,<release_ms>,<boost_step>,<hold_deadband>[,<grip_timeout_ms>,<slip_speed_pct>,<slip_confirm_ms>,<palm_zone_mm>]
//   SLIPCAL,<evidence_mode_0_2>,<required_hits_1_20>,<window_ms_150_5000>,<lidar_slip_0_1>[,<opt_min_trust_pct_10_100>]
//   BOOSTCAL,<boost_interval_ms_150_5000>,<max_total_boost_adc_0_1000>[,<decay_step_0_200>,<decay_interval_ms_100_10000>,<decay_delay_ms_0_60000>[,<fast_slip_max_mult_1_5>,<repeat_bonus_pct_0_200>[,<relock_move_deg_0_90>[,<arm_pause_resume_ms_0_5000>]]]]
//     arm_pause_resume_ms: slip while wrist/arm is moving pauses the motion until the grip has
//     reached the boosted force and no slip was seen for this long (0 = never pause).
//     relock_move_deg: a slip after a decrease locks further decreases until any wrist/arm
//     servo moves this many degrees (0 = never lock).
//     fast_slip_max_mult 1 = off (fixed step, no fast path); repeat_bonus 0 = off.
//     max_total 0 = capped only by Max Safety Thr; decay_step 0 = boost never decays.
//   AUTOMODE,<auto_lidar_grip>,<slip_enabled>[,<force_hold_enabled>,<slip_sensor_mode>]
//   CENTER
// Telemetry emitted:
//   FSR,<net0..2>,<raw0..2>,<state0..2>
//   OPT,<dx>,<dy>,<mag>,<total_x>,<total_y>,<state>,<squal>
//   LIDAR,<dist_mm>,<signed_vel_mm_s>,<lidar_state>,<ctrl_state>,<slip_boost>
//   SLIP,<confidence_0_100>,<slip_state>,<opt_active>,<lidar_active>,<opt_trust_pct>
//   STALL,<finger_idx>,<fsr_net>
//   GRIPSTOP,<finger_idx>,<fsr_net>
//   GRIPSTATE,<state>
//   DECAYLOCK,<0|1>  (1 = boost decrease locked at the force where slip happened)
//   ARMPAUSE,<0|1>   (1 = wrist/arm motion paused because of slip while moving)
//   AUTOLOCK,<0|1>   (1 = auto-grip locked by STOP until GRIP,RESET)

#include <SPI.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "Optical_Flow_Sensor.h"
#include <vl53l4cd_class.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

constexpr uint8_t PCA9685_ADDRESS = 0x40;
constexpr uint32_t PCA9685_OSCILLATOR_HZ = 25000000UL;
constexpr uint8_t SERVO_PWM_FREQUENCY_HZ = 50;
constexpr uint8_t SERVO_COUNT = 8;
constexpr uint8_t SERVO_CHANNELS[SERVO_COUNT] = {0, 1, 2, 3, 4, 5, 6, 7};
constexpr uint8_t CONTINUOUS_SERVO_FIRST_CHANNEL = 5;
constexpr int DEFAULT_ANGLE = 90;
constexpr unsigned long MOTION_UPDATE_MS = 20;
constexpr unsigned long SERIAL_LINE_TIMEOUT_MS = 500;
constexpr unsigned long HOST_INACTIVITY_TIMEOUT_MS = 5000;
constexpr int PULSE_MIN_ALLOWED_US = 600;
constexpr int PULSE_MAX_ALLOWED_US = 2400;
constexpr uint16_t PULSE_UNSET = 0;
constexpr uint16_t PULSE_FULL_OFF = 0xFFFF;

constexpr uint8_t FSR_COUNT = 3;
constexpr uint8_t FSR_PINS[FSR_COUNT] = {A0, A1, A2};
constexpr unsigned long FSR_SAMPLE_MS = 10;
constexpr unsigned long TELEMETRY_REPORT_MS = 100;
constexpr uint16_t DEFAULT_AUTO_GRIP_TIMEOUT_MS = 2200;
constexpr uint16_t MIN_AUTO_GRIP_TIMEOUT_MS = 1000;
constexpr uint16_t MAX_AUTO_GRIP_TIMEOUT_MS = 15000;
constexpr int32_t CLOSING_EQUALIZE_BAND_ADC = 90;
constexpr int32_t CLOSING_EQUALIZE_RESUME_ADC = 50;
constexpr unsigned long MOTOR_SETTLE_QUIET_MS = 260UL;
constexpr unsigned long ARM_MOVE_SLIP_SETTLE_MS = 260UL;
constexpr unsigned long MICRO_PULSE_SETTLE_MS = 40UL;
constexpr uint16_t DEFAULT_SLIP_CONFIRM_MS = 350;
constexpr uint16_t MIN_SLIP_CONFIRM_MS = 100;
constexpr uint16_t MAX_SLIP_CONFIRM_MS = 2000;
constexpr uint8_t DEFAULT_SLIP_REQUIRED_HITS = 3;
constexpr uint8_t MIN_SLIP_REQUIRED_HITS = 1;
constexpr uint8_t MAX_SLIP_REQUIRED_HITS = 20;
constexpr uint16_t DEFAULT_SLIP_EVIDENCE_WINDOW_MS = 600;
constexpr uint16_t MIN_SLIP_EVIDENCE_WINDOW_MS = 150;
constexpr uint16_t MAX_SLIP_EVIDENCE_WINDOW_MS = 5000;
constexpr uint8_t DEFAULT_OPT_MIN_TRUST_PCT = 100;  // 100 = FSR never raises the optical slip threshold
constexpr uint8_t MIN_OPT_MIN_TRUST_PCT = 10;
constexpr uint8_t MAX_OPT_MIN_TRUST_PCT = 100;
constexpr uint16_t DEFAULT_SLIP_BOOST_INTERVAL_MS = 550;
constexpr uint16_t MIN_SLIP_BOOST_INTERVAL_MS = 150;
constexpr uint16_t MAX_SLIP_BOOST_INTERVAL_MS = 5000;
constexpr uint16_t DEFAULT_SLIP_MAX_TOTAL_BOOST = 0;  // 0 = only Max Safety Thr caps the boost
constexpr uint16_t MAX_SLIP_MAX_TOTAL_BOOST = 1000;
constexpr uint16_t MIN_SLIP_BOOST_STEP_ADC = 5;
// A pending boost blocks the next one until the fingers reach it, unless they fail to within this time.
constexpr unsigned long SLIP_BOOST_PENDING_TIMEOUT_MS = 1500UL;
// Boost decay: after <delay> ms without slip, lower the boost by <step> every <interval> ms
// until the grip is back at its base target. Any new slip pauses decay and restarts the delay.
constexpr uint16_t DEFAULT_SLIP_DECAY_STEP = 20;
constexpr uint16_t MAX_SLIP_DECAY_STEP = 200;
constexpr uint16_t DEFAULT_SLIP_DECAY_INTERVAL_MS = 1000;
constexpr uint16_t MIN_SLIP_DECAY_INTERVAL_MS = 100;
constexpr uint16_t MAX_SLIP_DECAY_INTERVAL_MS = 10000;
constexpr uint16_t DEFAULT_SLIP_DECAY_DELAY_MS = 8000;
constexpr uint16_t MAX_SLIP_DECAY_DELAY_MS = 60000;
// Fast-slip response: step scales with how far Mag exceeds the threshold (up to N x step),
// severe slips get a quick detection path and faster/stronger tightening pulses.
constexpr uint8_t DEFAULT_SLIP_SEVERITY_MAX_MULT = 3;
constexpr uint8_t MAX_SLIP_SEVERITY_MAX_MULT = 5;
constexpr float SLIP_FAST_PATH_RATIO = 2.0f;  // unsmoothed Mag >= 2x threshold triggers at once
constexpr unsigned long SLIP_URGENT_HOLD_MS = 700UL;
constexpr unsigned long SLIP_URGENT_PERIOD_MS = 150UL;
// Repeat escalation: each extra slip within the window adds this % of a step (streak capped at 4).
constexpr uint8_t DEFAULT_SLIP_REPEAT_BONUS_PCT = 50;
constexpr uint8_t MAX_SLIP_REPEAT_BONUS_PCT = 200;
constexpr unsigned long SLIP_REPEAT_WINDOW_MS = 1500UL;
constexpr uint8_t SLIP_REPEAT_MAX_STREAK = 4;
// Found-force lock: slip after a decrease means the previous force was the minimum needed,
// so stop decreasing until the wrist/arm orientation changes by this many degrees.
constexpr uint8_t DEFAULT_DECAY_RELOCK_MOVE_DEG = 10;
constexpr uint8_t MAX_DECAY_RELOCK_MOVE_DEG = 90;
// Pause wrist/arm motion on slip: hold position until the grip is re-established.
constexpr uint16_t DEFAULT_ARM_PAUSE_RESUME_MS = 400;
constexpr uint16_t MAX_ARM_PAUSE_RESUME_MS = 5000;
constexpr unsigned long ARM_PAUSE_MAX_MS = 4000UL;  // never hold the arm longer than this
constexpr float ARM_PAUSE_DECEL_FACTOR = 2.0f;      // brake at 2x the profile acceleration
constexpr unsigned long SLIP_CONFIRMED_HOLD_MS = 450UL;
constexpr uint8_t DEFAULT_SLIP_TIGHTEN_SPEED_PCT = 14;
constexpr uint8_t MIN_SLIP_TIGHTEN_SPEED_PCT = 8;
constexpr uint8_t MAX_SLIP_TIGHTEN_SPEED_PCT = 60;
constexpr unsigned long CONTACT_CATCHUP_MAX_MS = 1500;
constexpr uint16_t STALL_ARM_MIN_FSR_ADC = 18;
constexpr uint16_t STALL_WINDOW_ACTIVE_MS = 420;
constexpr int32_t STALL_MIN_DELTA_ADC = 12;
constexpr uint16_t HOLD_BLOCKED_PAUSE_ACTIVE_MS = 900;
constexpr uint32_t MAX_FINGER_STROKE_MS = 4500;
constexpr unsigned long POST_CONTACT_PERIOD_MS = 260;
constexpr unsigned long OVER_RELEASE_PERIOD_MS = 260;
constexpr uint16_t OVER_RELEASE_STEP_MS = 90;
constexpr int32_t OVER_RELEASE_MIN_DROP_ADC = 6;
constexpr unsigned long REG_DIRECTION_REVERSE_COOLDOWN_MS = 280;
constexpr unsigned long POST_SLIP_RELEASE_LOCKOUT_MS = 800;
constexpr float FSR_EMA_ALPHA = 0.25f;
constexpr int FSR_HYSTERESIS = 30;
constexpr int FSR_MIN_THR = 10;
constexpr int FSR_MAX_THR = 4000;

enum FsrState : uint8_t {
  FSR_NO_CONTACT = 0,
  FSR_CONTACT = 1,
  FSR_TARGET_REACHED = 2,
  FSR_HIGH_PRESSURE = 3,
  FSR_SENSOR_ERROR = 4,
  FSR_DISABLED = 5,
};

constexpr uint8_t PAA5100_CS_PIN = 10;
constexpr unsigned long OPTICAL_SAMPLE_MS = 25;
constexpr unsigned long OPTICAL_HOLD_MS = 250;
constexpr uint8_t MAX_OPTICAL_HIST_LEN = 24;
constexpr uint8_t DEFAULT_OPTICAL_WINDOW_SAMPLES = 8;
constexpr uint8_t MIN_OPTICAL_WINDOW_SAMPLES = 1;
constexpr uint8_t MAX_OPTICAL_WINDOW_SAMPLES = 24;
constexpr uint8_t DEFAULT_OPTICAL_DIVISOR = 4;
constexpr uint8_t MIN_OPTICAL_DIVISOR = 1;
constexpr uint8_t MAX_OPTICAL_DIVISOR = 50;
constexpr uint8_t DEFAULT_OPTICAL_SMOOTHING_PCT = 75;
// Creep (slow-slip) detector: leaky integral of optical counts while holding. 0 = off.
constexpr uint16_t DEFAULT_OPTICAL_CREEP_COUNTS = 0;
constexpr uint16_t MAX_OPTICAL_CREEP_COUNTS = 2000;
constexpr float OPTICAL_CREEP_LEAK = 0.97f;  // per 25 ms sample (~0.8 s time constant)
// Keep slip detection live while the arm/wrist moves during HOLDING (the palm sensor moves with
// the object, so only real object-vs-palm motion is seen). Lifting is when cups usually slip.
constexpr bool SLIP_DETECT_DURING_ARM_MOTION = true;
constexpr uint8_t MIN_OPTICAL_SMOOTHING_PCT = 0;
constexpr uint8_t MAX_OPTICAL_SMOOTHING_PCT = 95;
constexpr int OPTICAL_MIN_MOTION_THR = 1;
constexpr int OPTICAL_MAX_MOTION_THR = 500;
constexpr int OPTICAL_MAX_SQUAL_THR = 255;

enum OpticalState : uint8_t {
  OPT_STILL = 0,
  OPT_MOVEMENT = 1,
  OPT_LOW_SQUAL = 2,
  OPT_OFFLINE = 3,
};

constexpr unsigned long LIDAR_POLL_MS = 15;
constexpr unsigned long LIDAR_SLIP_HOLD_MS = 300;
constexpr uint8_t LIDAR_SPEED_WINDOW = 8;
constexpr float LIDAR_SPEED_EMA_ALPHA = 0.35f;
constexpr float LIDAR_SPEED_DEADBAND_MM_S = 4.0f;
constexpr uint16_t LIDAR_MIN_VALID_MM = 5;
constexpr uint16_t LIDAR_MAX_VALID_MM = 1200;
constexpr int LIDAR_SLIP_MIN_DISP_MM = 5;
constexpr int LIDAR_REMOVAL_HYST_MM = 25;
constexpr uint16_t DEFAULT_PALM_ZONE_MAX_MM = 45;
constexpr uint16_t MIN_PALM_ZONE_MAX_MM = 15;
constexpr uint16_t MAX_PALM_ZONE_MAX_MM = 200;

enum SlipSensorMode : uint8_t {
  SLIP_MODE_AUTO = 0,
  SLIP_MODE_PALM_OPTICAL = 1,
  SLIP_MODE_FINGERTIP_LIDAR = 2,
};

enum SlipEvidenceMode : uint8_t {
  SLIP_EVIDENCE_COMBINED = 0,
  SLIP_EVIDENCE_HITS_WINDOW = 1,
  SLIP_EVIDENCE_DURATION = 2,
};

enum LidarState : uint8_t {
  LIDAR_CLEAR = 0,
  LIDAR_IN_RANGE = 1,
  LIDAR_SLIP = 2,
  LIDAR_OFFLINE = 3,
};

enum SlipState : uint8_t {
  SLIP_UNAVAILABLE = 0,
  SLIP_STABLE = 1,
  SLIP_SUSPECTED = 2,
  SLIP_CORROBORATED = 3,
  SLIP_OPTICAL_CONFIRMED = 4,
  SLIP_LIDAR_CONFIRMED = 5,
  SLIP_UNLOADED_MOTION = 6,
  SLIP_DISABLED = 7,
  SLIP_WAITING_FOR_FSR = 8,
};

enum GripControllerState : uint8_t {
  GRIP_IDLE = 0,
  GRIP_DWELL = 1,
  GRIP_CLOSING = 2,
  GRIP_HOLDING = 3,
  GRIP_RELEASING = 4,
};

const SPISettings paaSpiSettings(2000000, MSBFIRST, SPI_MODE3);
Optical_Flow_Sensor flow(PAA5100_CS_PIN, PAA5100);
Adafruit_PWMServoDriver pca(PCA9685_ADDRESS);
VL53L4CD lidar(&Wire1, -1);

struct ServoConfig {
  uint16_t minUs;
  uint16_t centerUs;
  uint16_t maxUs;
};

ServoConfig servoConfig[SERVO_COUNT] = {
  {1000, 1500, 2000}, {1000, 1500, 2000}, {1000, 1500, 2000},
  {1000, 1500, 2000}, {1000, 1500, 2000},
  {900, 1500, 2100}, {900, 1500, 2100}, {900, 1500, 2100},
};
int targets[SERVO_COUNT] = {90, 90, 90, 90, 90, 90, 90, 90};
float currentAngles[SERVO_COUNT] = {90, 90, 90, 90, 90, 90, 90, 90};
float currentVelocities[SERVO_COUNT] = {0, 0, 0, 0, 0, 0, 0, 0};
bool servoPositionValid[SERVO_COUNT] = {false, false, false, false, false, false, false, false};
bool motionProfileEnabled[SERVO_COUNT] = {true, true, true, true, true, true, true, true};
int maxSpeedDegPerSecond[SERVO_COUNT] = {60, 60, 60, 60, 60, 60, 60, 60};
int accelerationDegPerSecondSquared[SERVO_COUNT] = {120, 120, 120, 120, 120, 120, 120, 120};
uint16_t lastPulseUs[SERVO_COUNT] = {
  PULSE_UNSET, PULSE_UNSET, PULSE_UNSET, PULSE_UNSET,
  PULSE_UNSET, PULSE_UNSET, PULSE_UNSET, PULSE_UNSET,
};

uint16_t fsrRaw[FSR_COUNT] = {0, 0, 0};
float fsrFiltered[FSR_COUNT] = {0, 0, 0};
bool fsrInitialized[FSR_COUNT] = {false, false, false};
uint16_t fsrZeroOffset[FSR_COUNT] = {0, 0, 0};
uint16_t fsrNet[FSR_COUNT] = {0, 0, 0};
uint8_t fsrState[FSR_COUNT] = {FSR_NO_CONTACT, FSR_NO_CONTACT, FSR_NO_CONTACT};
uint16_t fsrContactThreshold[FSR_COUNT] = {150, 150, 150};
uint16_t fsrGripThreshold[FSR_COUNT] = {600, 600, 600};
uint16_t fsrMaxThreshold[FSR_COUNT] = {1800, 1800, 1800};
bool fingerInvertClose[FSR_COUNT] = {false, false, false};
bool fsrEnabled[FSR_COUNT] = {true, true, true};
bool fsrGuardEnabled = true;

bool opticalSensorOnline = false;
bool opticalLedEnabled = true;
int32_t optAccumX = 0;
int32_t optAccumY = 0;
long optTotalX = 0;
long optTotalY = 0;
float optFilteredMag = 0.0f;
float optPrevRawMag = 0.0f;
bool optHasPendingSpike = false;
float optPendingDx = 0.0f;
float optPendingDy = 0.0f;
uint16_t optMag = 0;
uint8_t optSqual = 0;
uint8_t optState = OPT_OFFLINE;
uint16_t optMotionThreshold = 3;
uint8_t optSqualThreshold = 0;
uint8_t optWindowSamples = DEFAULT_OPTICAL_WINDOW_SAMPLES;
uint8_t optDivisor = DEFAULT_OPTICAL_DIVISOR;
uint8_t optSmoothingPct = DEFAULT_OPTICAL_SMOOTHING_PCT;
uint16_t optCreepThreshold = DEFAULT_OPTICAL_CREEP_COUNTS;
float optCreepX = 0.0f;
float optCreepY = 0.0f;
int16_t optHistDx[MAX_OPTICAL_HIST_LEN] = {0};
int16_t optHistDy[MAX_OPTICAL_HIST_LEN] = {0};
uint8_t optHistHead = 0;
uint8_t optHistCount = 0;
bool optMotionActiveNow = false;
unsigned long lastOpticalSampleAt = 0;
unsigned long lastOpticalMotionAt = 0;

bool lidarOnline = false;
bool lidarValid = false;
uint16_t lidarDistanceMm = 0;
float lidarFilteredMm = 0.0f;
float lidarVelEmaSignedMmS = 0.0f;
int16_t lidarSignedVelMmS = 0;
uint16_t lidarVelocityMmS = 0;
uint8_t lidarState = LIDAR_OFFLINE;
float lidarHistDist[LIDAR_SPEED_WINDOW] = {0};
unsigned long lidarHistTime[LIDAR_SPEED_WINDOW] = {0};
uint8_t lidarHistHead = 0;
uint8_t lidarHistCount = 0;
uint8_t lidarActiveFrames = 0;
unsigned long lastLidarSlipFrameAt = 0;
unsigned long lastLidarPollAt = 0;
unsigned long lastLidarSampleAt = 0;
unsigned long lastLidarSlipAt = 0;

// Slip sensor fusion state.
uint8_t slipConfidence = 0;
uint8_t slipState = SLIP_UNAVAILABLE;
bool slipOpticalActive = false;
bool slipLidarActive = false;
bool slipArmed = false;
unsigned long holdZeroContactSince = 0;
bool wasInSlipSettle = false;

uint32_t optFrameSeq = 0;
bool optLatestFrameMoved = false;

uint32_t lidarFrameSeq = 0;
bool lidarLatestFrameMoved = false;

bool lidarSlipEnabled = false;  // Optical-only slip by default; LiDAR slip is opt-in (top-grasp)
uint8_t slipEvidenceMode = SLIP_EVIDENCE_COMBINED;
uint8_t slipRequiredHits = DEFAULT_SLIP_REQUIRED_HITS;
uint16_t slipEvidenceWindowMs = DEFAULT_SLIP_EVIDENCE_WINDOW_MS;
float fsrOpticalTrust = 1.0f;
uint8_t optTrustPct = 100;
uint8_t optMinTrustPct = DEFAULT_OPT_MIN_TRUST_PCT;
bool slipFreshlyConfirmed = false;
unsigned long lastConfirmedSlipAt = 0;
uint8_t latchedConfirmedSlipState = SLIP_OPTICAL_CONFIRMED;
bool latchedSlipOptActive = false;
bool latchedSlipLidarActive = false;

// Cascaded Two-Loop Smart Grip Controller state.
uint8_t gripControllerState = GRIP_IDLE;
bool autoLidarGripEnabled = false;
bool slipDetectionEnabled = true;
bool forceHoldEnabled = true;
uint8_t slipSensorMode = SLIP_MODE_AUTO;
uint16_t palmZoneMaxMm = DEFAULT_PALM_ZONE_MAX_MM;
bool waitForObjectRemoval = false;
bool autoGripLockedByStop = false;  // Set by GRIP,STOP; cleared only by GRIP,RESET.
uint16_t lidarTriggerMm = 60;
uint16_t lidarDwellMs = 400;
uint16_t lidarSlipVelocityThr = 25;
uint16_t releaseDurationMs = 1200;
uint16_t slipBoostStep = 25;
uint16_t slipBoostIntervalMs = DEFAULT_SLIP_BOOST_INTERVAL_MS;
uint16_t slipMaxTotalBoost = DEFAULT_SLIP_MAX_TOTAL_BOOST;
uint16_t slipDecayStep = DEFAULT_SLIP_DECAY_STEP;
uint16_t slipDecayIntervalMs = DEFAULT_SLIP_DECAY_INTERVAL_MS;
uint16_t slipDecayDelayMs = DEFAULT_SLIP_DECAY_DELAY_MS;
unsigned long lastSlipSeenAt = 0;
unsigned long lastBoostDecayAt = 0;
unsigned long boostReachedAt = 0;  // when the fingers last reached the boosted target
uint8_t decayRelockMoveDeg = DEFAULT_DECAY_RELOCK_MOVE_DEG;
bool decayLocked = false;
int decayLockArmTargets[SERVO_COUNT] = {0};
uint16_t armPauseResumeMs = DEFAULT_ARM_PAUSE_RESUME_MS;
bool armPausedBySlip = false;
unsigned long armPauseStartedAt = 0;
uint8_t slipSeverityMaxMult = DEFAULT_SLIP_SEVERITY_MAX_MULT;
uint8_t slipRepeatBonusPct = DEFAULT_SLIP_REPEAT_BONUS_PCT;
uint8_t slipStreak = 0;
float slipSeverityPeak = 0.0f;
unsigned long slipUrgentUntil = 0;
float optInstantMag = 0.0f;  // window-averaged Mag before EMA smoothing (fast-reacting)
uint32_t optSampleSeq = 0;        // counts optical samples actually used (not frozen by pulses)
uint32_t slipBoostSampleSeq = 0;  // optSampleSeq at the last boost
constexpr uint32_t SLIP_MIN_FRESH_SAMPLES = 3;  // ~75 ms of new optical data between boosts
uint8_t slipTightenSpeedPct = DEFAULT_SLIP_TIGHTEN_SPEED_PCT;
uint16_t slipConfirmMs = DEFAULT_SLIP_CONFIRM_MS;
uint16_t forceHoldDeadband = 25;
uint16_t slipForceBoost = 0;
uint16_t gripHoldLidarMm = 0;
uint16_t autoGripTimeoutMs = DEFAULT_AUTO_GRIP_TIMEOUT_MS;
unsigned long lidarDwellStartedAt = 0;
unsigned long autoGripStartedAt = 0;
unsigned long firstContactAt = 0;
unsigned long releaseStartedAt = 0;
unsigned long lastTightenAt = 0;
unsigned long lastSlipBoostAt = 0;
unsigned long lastAnyMotorActiveAt = 0;
unsigned long lastHeavyMotorActiveAt = 0;
unsigned long lastArmServoMoveAt = 0;
unsigned long lastMicroPulsePwmOffAt = 0;
bool boostPendingTighten = false;
bool closingContactStage = true;
bool fingerAtTarget[FSR_COUNT] = {false, false, false};
bool fingerParticipating[FSR_COUNT] = {true, true, true};
bool fingerEqualizePaused[FSR_COUNT] = {false, false, false};
uint16_t gripHoldBaseTarget[FSR_COUNT] = {600, 600, 600};
uint32_t fingerStrokeMs[FSR_COUNT] = {0, 0, 0};
uint16_t stallRefFsr[FSR_COUNT] = {0, 0, 0};
uint16_t activePullAccumMs[FSR_COUNT] = {0, 0, 0};
bool fingerStalled[FSR_COUNT] = {false, false, false};
bool fingerRegulating[FSR_COUNT] = {false, false, false};
bool fingerMicroPulsing[FSR_COUNT] = {false, false, false};
bool manualFingerClosing[FSR_COUNT] = {false, false, false};
bool fingerReleasingOver[FSR_COUNT] = {false, false, false};
uint16_t overReleaseRefFsr[FSR_COUNT] = {0, 0, 0};
uint16_t activeReleaseAccumMs[FSR_COUNT] = {0, 0, 0};
bool fingerReleaseStalled[FSR_COUNT] = {false, false, false};
uint8_t releaseStictionBoostDeg[FSR_COUNT] = {0, 0, 0};
uint16_t releasePausedAtFsr[FSR_COUNT] = {0, 0, 0};
bool fingerHoldBlockedPause[FSR_COUNT] = {false, false, false};
uint16_t holdNoProgressMs[FSR_COUNT] = {0, 0, 0};
uint16_t holdProgressRefFsr[FSR_COUNT] = {0, 0, 0};
uint16_t holdBlockedFsr[FSR_COUNT] = {0, 0, 0};
bool fingerHadHoldContact[FSR_COUNT] = {false, false, false};
uint16_t emptyAirCatchupMs[FSR_COUNT] = {0, 0, 0};
unsigned long fingerPulseOrigin[FSR_COUNT] = {0, 0, 0};
int8_t fingerPulseDir[FSR_COUNT] = {0, 0, 0};
bool fingerPulseAcked[FSR_COUNT] = {false, false, false};
bool fingerMicroPulsePwmOn[FSR_COUNT] = {false, false, false};
unsigned long lastRegTightenAt[FSR_COUNT] = {0, 0, 0};
unsigned long lastRegReleaseAt[FSR_COUNT] = {0, 0, 0};

unsigned long lastMotionUpdateAt = 0;
unsigned long lastFsrSampleAt = 0;
unsigned long lastTelemetryReportAt = 0;
unsigned long lastSerialByteAt = 0;
bool hostConnected = false;
unsigned long lastHostActivityAt = 0;
char commandBuffer[128];
uint8_t bufferIndex = 0;

bool parseNumber(const char* text, long& value) {
  if (!text || !*text) return false;
  char* end = nullptr;
  value = strtol(text, &end, 10);
  return *end == '\0';
}

int findServoIndex(long channel) {
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (channel == SERVO_CHANNELS[i]) return i;
  }
  return -1;
}

bool isContinuousServo(int index) {
  return index >= 0 && index < SERVO_COUNT &&
         SERVO_CHANNELS[index] >= CONTINUOUS_SERVO_FIRST_CHANNEL;
}

int fingerIndexForServo(int servoIndex) {
  if (!isContinuousServo(servoIndex)) return -1;
  const int f = (int)SERVO_CHANNELS[servoIndex] - (int)CONTINUOUS_SERVO_FIRST_CHANNEL;
  return (f >= 0 && f < FSR_COUNT) ? f : -1;
}

int closingAngleForFinger(int f) {
  return fingerInvertClose[f] ? 0 : 180;
}

int openingAngleForFinger(int f) {
  return fingerInvertClose[f] ? 180 : 0;
}

bool isFingerClosing(int f, int angle) {
  if (angle == DEFAULT_ANGLE) return false;
  return fingerInvertClose[f] ? (angle < DEFAULT_ANGLE) : (angle > DEFAULT_ANGLE);
}

uint16_t closingTargetForceForFinger(uint8_t f) {
  return slipDetectionEnabled ? fsrContactThreshold[f] : fsrGripThreshold[f];
}

uint16_t activeTargetForceForFinger(uint8_t f) {
  const uint16_t base = (gripControllerState == GRIP_HOLDING)
                            ? gripHoldBaseTarget[f]
                            : closingTargetForceForFinger(f);
  uint32_t target = (uint32_t)base + (uint32_t)slipForceBoost;
  if (target > fsrMaxThreshold[f]) target = fsrMaxThreshold[f];
  return (uint16_t)target;
}

int approachContactAngleForFinger(int f) {
  const uint16_t preTouch =
      (fsrContactThreshold[f] / 3 > 12) ? (fsrContactThreshold[f] / 3) : 12;
  if (slipDetectionEnabled && fsrNet[f] >= preTouch) {
    const int softOffset = 24;
    return fingerInvertClose[f] ? (DEFAULT_ANGLE - softOffset) : (DEFAULT_ANGLE + softOffset);
  }
  if (fsrContactThreshold[f] <= 120) {
    const int lowThrOffset = 48;
    return fingerInvertClose[f] ? (DEFAULT_ANGLE - lowThrOffset) : (DEFAULT_ANGLE + lowThrOffset);
  }
  return closingAngleForFinger(f);
}

int calmSlipClosingAngleForFinger(int f, int32_t error, uint16_t refForce) {
  const float baseOffset = 9.0f + 0.38f * (float)slipTightenSpeedPct;
  float ratio = (refForce > 0) ? ((float)error / (float)refForce) : 0.3f;
  if (ratio < 0.0f) ratio = 0.0f;
  if (ratio > 1.0f) ratio = 1.0f;
  int offset = (int)lroundf(baseOffset + 6.0f * ratio);
  if (offset < 12) offset = 12;
  if (offset > 34) offset = 34;
  return fingerInvertClose[f] ? (DEFAULT_ANGLE - offset) : (DEFAULT_ANGLE + offset);
}

int calmOpeningAngleForFinger(int f, int32_t overAmount, uint16_t refForce) {
  (void)refForce;
  int32_t overBeyondBand = overAmount - (int32_t)forceHoldDeadband;
  if (overBeyondBand < 1) overBeyondBand = 1;
  int32_t span = (int32_t)forceHoldDeadband * 2;
  if (span < 25) span = 25;
  float normOver = (float)overBeyondBand / (float)span;
  if (normOver > 1.0f) normOver = 1.0f;
  const float baseOffset = 13.0f + 0.28f * (float)slipTightenSpeedPct;
  int offset = (int)lroundf(baseOffset + 8.0f * normOver) + (int)releaseStictionBoostDeg[f];
  if (offset < 15) offset = 15;
  if (offset > 46) offset = 46;
  return fingerInvertClose[f] ? (DEFAULT_ANGLE + offset) : (DEFAULT_ANGLE - offset);
}

int proportionalClosingAngleForFinger(int f, int32_t error, uint16_t refForce) {
  if (gripControllerState == GRIP_CLOSING && fsrNet[f] < fsrContactThreshold[f]) {
    return approachContactAngleForFinger(f);
  }
  float ratio = (refForce > 0) ? ((float)error / (float)refForce) : 1.0f;
  if (ratio < 0.0f) ratio = 0.0f;
  if (ratio > 1.0f) ratio = 1.0f;
  int offset = (int)lroundf(20.0f + 70.0f * ratio);
  if (offset < 22) offset = 22;
  if (offset > 90) offset = 90;
  return fingerInvertClose[f] ? (DEFAULT_ANGLE - offset) : (DEFAULT_ANGLE + offset);
}

bool isFingerAtGripLimit(int f) {
  if (!fsrEnabled[f]) return false;
  const uint16_t targetForce = (gripControllerState == GRIP_IDLE)
                                   ? fsrGripThreshold[f]
                                   : activeTargetForceForFinger((uint8_t)f);
  return fsrNet[f] >= targetForce ||
         fsrState[f] == FSR_HIGH_PRESSURE ||
         fsrState[f] == FSR_SENSOR_ERROR;
}

void recoverI2CBus() {
#if defined(SDA) && defined(SCL)
  // Clock out any stuck slave transaction before Wire takes over the pins.
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  if (digitalRead(SDA) == LOW) {
    for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; ++i) {
      pinMode(SCL, OUTPUT);
      digitalWrite(SCL, LOW);
      delayMicroseconds(10);
      pinMode(SCL, INPUT_PULLUP);
      delayMicroseconds(10);
    }
    pinMode(SDA, OUTPUT);
    digitalWrite(SDA, LOW);
    delayMicroseconds(10);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(10);
    pinMode(SDA, INPUT_PULLUP);
    delayMicroseconds(10);
  }
#endif
}

void stopContinuousServo(int index) {
  // Full-off stops the continuous rotation servos without a center pulse.
  if (lastPulseUs[index] == PULSE_FULL_OFF) return;
  pca.setPWM(SERVO_CHANNELS[index], 0, 4096);
  lastPulseUs[index] = PULSE_FULL_OFF;
}

void writePulseForAngle(int index, float angle) {
  const ServoConfig& cal = servoConfig[index];
  float pulseUs;
  if (angle <= DEFAULT_ANGLE) {
    pulseUs = cal.minUs + ((float)(cal.centerUs - cal.minUs) * angle / 90.0f);
  } else {
    pulseUs = cal.centerUs +
              ((float)(cal.maxUs - cal.centerUs) * (angle - DEFAULT_ANGLE) / 90.0f);
  }
  const uint16_t targetUs = (uint16_t)lroundf(pulseUs);
  if (lastPulseUs[index] == targetUs) return;
  pca.writeMicroseconds(SERVO_CHANNELS[index], targetUs);
  lastPulseUs[index] = targetUs;
}

void writeTargetImmediately(int index) {
  currentAngles[index] = targets[index];
  currentVelocities[index] = 0;
  if (isContinuousServo(index) && targets[index] == DEFAULT_ANGLE) {
    stopContinuousServo(index);
  } else {
    writePulseForAngle(index, targets[index]);
  }
}

void printPosition(const char* prefix, int index) {
  Serial.print(prefix);
  Serial.print(',');
  Serial.print(SERVO_CHANNELS[index]);
  Serial.print(',');
  Serial.println(targets[index]);
}

void resetOpticalMotionWindow() {
  for (uint8_t i = 0; i < MAX_OPTICAL_HIST_LEN; ++i) {
    optHistDx[i] = 0;
    optHistDy[i] = 0;
  }
  optHistHead = 0;
  optHistCount = 0;
  optFilteredMag = 0.0f;
  optPrevRawMag = 0.0f;
  optHasPendingSpike = false;
  optPendingDx = 0.0f;
  optPendingDy = 0.0f;
  optMag = 0;
  optMotionActiveNow = false;
  lastOpticalMotionAt = 0;
  optLatestFrameMoved = false;
  optCreepX = 0.0f;
  optCreepY = 0.0f;
  optInstantMag = 0.0f;
}

void resetHoldBlockedState() {
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerHoldBlockedPause[f] = false;
    holdNoProgressMs[f] = 0;
    holdProgressRefFsr[f] = 0;
    holdBlockedFsr[f] = 0;
    fingerHadHoldContact[f] = false;
    emptyAirCatchupMs[f] = 0;
  }
}

void resetReleasePauseState() {
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerReleaseStalled[f] = false;
    releaseStictionBoostDeg[f] = 0;
    releasePausedAtFsr[f] = 0;
    activeReleaseAccumMs[f] = 0;
  }
}

void resetLidarSlipWindow() {
  lidarActiveFrames = 0;
  lastLidarSlipFrameAt = 0;
  lidarVelEmaSignedMmS = 0.0f;
  lidarSignedVelMmS = 0;
  lidarVelocityMmS = 0;
  lidarHistCount = 0;
  lidarHistHead = 0;
  lidarLatestFrameMoved = false;
}

void resetSlipEvidenceWindow() {
  optLatestFrameMoved = false;
  lidarLatestFrameMoved = false;
}

void clearConfirmedSlipLatch() {
  slipFreshlyConfirmed = false;
  lastConfirmedSlipAt = 0;
  latchedConfirmedSlipState = SLIP_OPTICAL_CONFIRMED;
  latchedSlipOptActive = false;
  latchedSlipLidarActive = false;
}

float computeFsrOpticalTrust() {
  const float minFloor = (float)optMinTrustPct / 100.0f;
  if (!slipDetectionEnabled || optMinTrustPct >= 100) {
    fsrOpticalTrust = 1.0f;
    optTrustPct = 100;
    return 1.0f;
  }
  uint8_t count = 0;
  float sumTrust = 0.0f;
  float minTrust = 1.0f;
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (!fsrEnabled[f] || fsrState[f] == FSR_SENSOR_ERROR) continue;
    if (gripControllerState == GRIP_HOLDING) {
      if (!fingerParticipating[f]) continue;
    } else if (fsrNet[f] == 0) {
      continue;
    }
    const uint16_t refForce =
        (gripControllerState == GRIP_HOLDING)
            ? activeTargetForceForFinger(f)
            : closingTargetForceForFinger(f);
    int32_t tol = (int32_t)forceHoldDeadband;
    if (tol < 10) tol = 10;
    float fTrust = 1.0f;
    if ((int32_t)fsrNet[f] >= (int32_t)refForce) {
      fTrust = 1.0f;
    } else if ((int32_t)fsrNet[f] >= (int32_t)refForce - tol) {
      const int32_t under = (int32_t)refForce - (int32_t)fsrNet[f];
      fTrust = 1.0f - 0.10f * ((float)under / (float)tol);
    } else {
      const int32_t lowEdge = (int32_t)refForce - tol;
      const int32_t deficit = lowEdge - (int32_t)fsrNet[f];
      const int32_t falloff = (lowEdge > 25) ? lowEdge : 25;
      float frac = (float)deficit / (float)falloff;
      if (frac > 1.0f) frac = 1.0f;
      const float startTrust = (minFloor > 0.90f) ? minFloor : 0.90f;
      fTrust = startTrust - (startTrust - minFloor) * frac;
    }
    if (fTrust < minFloor) fTrust = minFloor;
    if (fTrust > 1.0f) fTrust = 1.0f;
    sumTrust += fTrust;
    if (count == 0 || fTrust < minTrust) minTrust = fTrust;
    ++count;
  }
  if (count == 0) {
    fsrOpticalTrust = 1.0f;
    optTrustPct = 100;
    return 1.0f;
  }
  float combined = 0.45f * (sumTrust / (float)count) + 0.55f * minTrust;
  if (combined < minFloor) combined = minFloor;
  if (combined > 1.0f) combined = 1.0f;
  fsrOpticalTrust = combined;
  optTrustPct = (uint8_t)lroundf(combined * 100.0f);
  return combined;
}

bool areHeavyMotorsOrArmBusyNow() {
  if (gripControllerState == GRIP_CLOSING ||
      gripControllerState == GRIP_RELEASING) {
    return true;
  }
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (manualFingerClosing[f]) {
      return true;
    }
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (!fingerMicroPulsing[f] && servoIdx >= 0 &&
        (targets[servoIdx] != DEFAULT_ANGLE ||
         (int)lroundf(currentAngles[servoIdx]) != DEFAULT_ANGLE ||
         (lastPulseUs[servoIdx] != PULSE_FULL_OFF && lastPulseUs[servoIdx] != PULSE_UNSET))) {
      return true;
    }
  }
  const bool ignoreArmMotion =
      SLIP_DETECT_DURING_ARM_MOTION && gripControllerState == GRIP_HOLDING;
  for (int i = 0; i < (int)SERVO_COUNT; ++i) {
    if (ignoreArmMotion) break;
    if (isContinuousServo(i) || !servoPositionValid[i]) continue;
    if (fabsf((float)targets[i] - currentAngles[i]) >= 0.05f ||
        fabsf(currentVelocities[i]) >= 0.2f) {
      return true;
    }
  }
  return false;
}

bool areHeavyMotorsOrArmBusyOrSettling(unsigned long now) {
  if (areHeavyMotorsOrArmBusyNow()) {
    lastHeavyMotorActiveAt = now;
    return true;
  }
  if (lastHeavyMotorActiveAt != 0 && (now - lastHeavyMotorActiveAt < MOTOR_SETTLE_QUIET_MS)) {
    return true;
  }
  if (lastArmServoMoveAt != 0 && (now - lastArmServoMoveAt < ARM_MOVE_SLIP_SETTLE_MS) &&
      !(SLIP_DETECT_DURING_ARM_MOTION && gripControllerState == GRIP_HOLDING)) {
    return true;
  }
  return false;
}

bool isMicroPulseActiveOrRinging(unsigned long now) {
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (fingerMicroPulsePwmOn[f]) {
      return true;
    }
  }
  if (lastMicroPulsePwmOffAt != 0 && (now - lastMicroPulsePwmOffAt < MICRO_PULSE_SETTLE_MS)) {
    return true;
  }
  return false;
}

void setTarget(int index, int angle) {
  const int f = fingerIndexForServo(index);
  if (f >= 0 && fsrGuardEnabled && isFingerClosing(f, angle) && isFingerAtGripLimit(f)) {
    angle = DEFAULT_ANGLE;
    manualFingerClosing[f] = false;
    Serial.print("GRIPSTOP,");
    Serial.print(f);
    Serial.print(',');
    Serial.println(fsrNet[f]);
  }
  const bool firstPositionalSet = !isContinuousServo(index) && !servoPositionValid[index];
  const bool armMoved = !isContinuousServo(index) && !firstPositionalSet && (targets[index] != angle);
  const bool continuousFingerStopped =
      (f >= 0) && (angle == DEFAULT_ANGLE) && !fingerMicroPulsing[f] && (targets[index] != DEFAULT_ANGLE);
  if (!isContinuousServo(index)) {
    servoPositionValid[index] = true;
  }
  targets[index] = angle;
  if (armMoved) {
    lastArmServoMoveAt = millis();
  }
  if (f >= 0 && (angle != DEFAULT_ANGLE || continuousFingerStopped)) {
    const unsigned long now = millis();
    lastAnyMotorActiveAt = now;
    if (!fingerMicroPulsing[f]) {
      lastHeavyMotorActiveAt = now;
    }
  }
  // Write immediately on first positional sync/boot command, continuous stops, or unprofiled servos.
  if (firstPositionalSet ||
      (isContinuousServo(index) && angle == DEFAULT_ANGLE) ||
      !motionProfileEnabled[index]) {
    writeTargetImmediately(index);
  }
}

void resetAllFingerPulseOrigins() {
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerPulseOrigin[f] = 0;
    fingerPulseDir[f] = 0;
    fingerPulseAcked[f] = false;
    fingerMicroPulsePwmOn[f] = false;
  }
}

void stopFingerPostContact(uint8_t f, int servoIdx, unsigned long now) {
  if (f >= FSR_COUNT || servoIdx < 0) return;
  const bool wasMicroPulsing = fingerMicroPulsing[f];
  const bool wasMicroPulsePwmOn = fingerMicroPulsePwmOn[f];
  fingerMicroPulsing[f] = false;
  fingerMicroPulsePwmOn[f] = false;
  fingerReleasingOver[f] = false;
  manualFingerClosing[f] = false;
  activePullAccumMs[f] = 0;
  activeReleaseAccumMs[f] = 0;
  releaseStictionBoostDeg[f] = 0;
  fingerPulseOrigin[f] = 0;
  fingerPulseDir[f] = 0;
  fingerPulseAcked[f] = false;
  if (wasMicroPulsePwmOn) {
    lastMicroPulsePwmOffAt = now;
  }
  if (wasMicroPulsing ||
      targets[servoIdx] != DEFAULT_ANGLE ||
      (lastPulseUs[servoIdx] != PULSE_FULL_OFF && lastPulseUs[servoIdx] != PULSE_UNSET)) {
    targets[servoIdx] = DEFAULT_ANGLE;
    writeTargetImmediately(servoIdx);
    printPosition("ACK", servoIdx);
    lastAnyMotorActiveAt = now;
    if (!wasMicroPulsing) {
      lastHeavyMotorActiveAt = now;
    }
  }
}

void applyMicroPulseWindow(uint8_t f, int servoIdx, int desiredAngle, unsigned long periodMs,
                           unsigned long onMs, bool checkGripLimit, unsigned long now) {
  if (f >= FSR_COUNT || servoIdx < 0) return;
  if (desiredAngle == DEFAULT_ANGLE) {
    stopFingerPostContact(f, servoIdx, now);
    return;
  }
  const int8_t dir = isFingerClosing(f, desiredAngle) ? 1 : -1;
  if (!fingerMicroPulsing[f] || fingerPulseDir[f] != dir || fingerPulseOrigin[f] == 0) {
    fingerPulseOrigin[f] = now;
    fingerPulseDir[f] = dir;
    fingerPulseAcked[f] = false;
  }
  const unsigned long phaseMs = (now - fingerPulseOrigin[f]) % periodMs;
  if (phaseMs < onMs) {
    if (checkGripLimit && fsrGuardEnabled && isFingerAtGripLimit(f)) {
      stopFingerPostContact(f, servoIdx, now);
      return;
    }
    const bool emitAck = !fingerPulseAcked[f];
    fingerMicroPulsing[f] = true;
    fingerMicroPulsePwmOn[f] = true;
    targets[servoIdx] = desiredAngle;
    currentAngles[servoIdx] = (float)desiredAngle;
    currentVelocities[servoIdx] = 0.0f;
    writePulseForAngle(servoIdx, (float)desiredAngle);
    lastAnyMotorActiveAt = now;
    if (emitAck) {
      fingerPulseAcked[f] = true;
      printPosition("ACK", servoIdx);
    }
  } else {
    const bool wasOff = fingerMicroPulsing[f] || (targets[servoIdx] == DEFAULT_ANGLE);
    fingerMicroPulsing[f] = true;
    if (fingerMicroPulsePwmOn[f]) {
      fingerMicroPulsePwmOn[f] = false;
      lastMicroPulsePwmOffAt = now;
    }
    targets[servoIdx] = DEFAULT_ANGLE;
    currentAngles[servoIdx] = DEFAULT_ANGLE;
    currentVelocities[servoIdx] = 0.0f;
    stopContinuousServo(servoIdx);
    if (!wasOff) {
      printPosition("ACK", servoIdx);
    }
  }
}

void applyPostContactMicroPulse(uint8_t f, int servoIdx, int desiredAngle, unsigned long now) {
  int onMsInt = 36 + (int)slipTightenSpeedPct;
  if (onMsInt < 38) onMsInt = 38;
  if (onMsInt > 75) onMsInt = 75;
  if (gripControllerState == GRIP_HOLDING && fsrEnabled[f]) {
    if (fsrNet[f] < 12) {
      onMsInt = 58 + ((int)slipTightenSpeedPct / 3);
      if (onMsInt < 58) onMsInt = 58;
      if (onMsInt > 74) onMsInt = 74;
      if (desiredAngle != DEFAULT_ANGLE) {
        int offset = abs(desiredAngle - DEFAULT_ANGLE) + 4;
        if (offset > 36) offset = 36;
        desiredAngle = fingerInvertClose[f] ? (DEFAULT_ANGLE - offset) : (DEFAULT_ANGLE + offset);
      }
    } else {
      int32_t underAmount = (int32_t)activeTargetForceForFinger(f) -
                            (boostPendingTighten ? 0 : (int32_t)forceHoldDeadband) -
                            (int32_t)fsrNet[f];
      if (underAmount < 1) underAmount = 1;
      int32_t span = (int32_t)forceHoldDeadband * 2;
      if (span < 25) span = 25;
      float normUnder = (float)underAmount / (float)span;
      if (normUnder > 1.0f) normUnder = 1.0f;
      onMsInt = 28 + ((int)slipTightenSpeedPct / 2) + (int)lroundf(18.0f * normUnder);
      if (onMsInt < 30) onMsInt = 30;
      if (onMsInt > 66) onMsInt = 66;
    }
  }
  unsigned long periodMs = POST_CONTACT_PERIOD_MS;
  if (gripControllerState == GRIP_HOLDING && boostPendingTighten &&
      slipUrgentUntil != 0 && (long)(slipUrgentUntil - now) > 0 &&
      desiredAngle != DEFAULT_ANGLE) {
    // Severe slip: shorter cycle, longer and stronger pulses (~60 % duty instead of ~25 %).
    periodMs = SLIP_URGENT_PERIOD_MS;
    onMsInt = 90;
    int offset = abs(desiredAngle - DEFAULT_ANGLE) + 8;
    if (offset > 42) offset = 42;
    desiredAngle = fingerInvertClose[f] ? (DEFAULT_ANGLE - offset) : (DEFAULT_ANGLE + offset);
  }
  applyMicroPulseWindow(
      f, servoIdx, desiredAngle, periodMs, (unsigned long)onMsInt, true, now);
}

void applyOverTargetReleaseMicroPulse(uint8_t f, int servoIdx, int desiredOpenAngle, unsigned long now) {
  int32_t overBeyondBand = (int32_t)fsrNet[f] -
                           (int32_t)activeTargetForceForFinger(f) -
                           (int32_t)forceHoldDeadband;
  if (overBeyondBand < 1) overBeyondBand = 1;
  int32_t span = (int32_t)forceHoldDeadband * 2;
  if (span < 25) span = 25;
  float normOver = (float)overBeyondBand / (float)span;
  if (normOver > 1.0f) normOver = 1.0f;
  int onMsInt = 28 + ((int)slipTightenSpeedPct / 4) +
                (int)lroundf(14.0f * normOver) +
                (int)releaseStictionBoostDeg[f];
  if (onMsInt < 28) onMsInt = 28;
  if (onMsInt > 64) onMsInt = 64;
  applyMicroPulseWindow(
      f, servoIdx, desiredOpenAngle, OVER_RELEASE_PERIOD_MS, (unsigned long)onMsInt, false, now);
}

void driveFingerTowardContact(uint8_t f, int servoIdx, int continuousAngle, bool forceAck,
                              unsigned long now) {
  const uint16_t softPreTouch =
      (fsrContactThreshold[f] <= 80)
          ? 10
          : ((fsrContactThreshold[f] / 4 > 18) ? (fsrContactThreshold[f] / 4) : 18);
  if (fsrNet[f] >= softPreTouch) {
    const int cmd = calmSlipClosingAngleForFinger(
        f, (int32_t)fsrContactThreshold[f] - (int32_t)fsrNet[f], fsrContactThreshold[f]);
    applyPostContactMicroPulse(f, servoIdx, cmd, now);
  } else {
    fingerMicroPulsing[f] = false;
    fingerMicroPulsePwmOn[f] = false;
    fingerPulseOrigin[f] = 0;
    fingerPulseDir[f] = 0;
    fingerPulseAcked[f] = false;
    if (forceAck || targets[servoIdx] != continuousAngle) {
      setTarget(servoIdx, continuousAngle);
      printPosition("ACK", servoIdx);
    }
  }
}

void stopAllContinuousServosWithAck(unsigned long now) {
  resetAllFingerPulseOrigins();
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerMicroPulsing[f] = false;
    fingerMicroPulsePwmOn[f] = false;
    fingerRegulating[f] = false;
    fingerReleasingOver[f] = false;
    manualFingerClosing[f] = false;
    activePullAccumMs[f] = 0;
    activeReleaseAccumMs[f] = 0;
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx < 0) continue;
    targets[servoIdx] = DEFAULT_ANGLE;
    writeTargetImmediately(servoIdx);
    printPosition("ACK", servoIdx);
  }
  lastAnyMotorActiveAt = now;
  lastHeavyMotorActiveAt = now;
}

void stopAllFingerPostContact(unsigned long now) {
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx >= 0) {
      stopFingerPostContact(f, servoIdx, now);
    }
  }
}

void setDecayLocked(bool locked) {
  if (decayLocked == locked) return;
  decayLocked = locked;
  if (locked) {
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) decayLockArmTargets[i] = targets[i];
  }
  Serial.print("DECAYLOCK,");
  Serial.println(locked ? 1 : 0);
}

// Unlock once any positional (wrist/arm) servo target moved far enough from the lock snapshot.
void checkDecayUnlockByOrientation() {
  if (!decayLocked || decayRelockMoveDeg == 0) return;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (isContinuousServo(i) || !servoPositionValid[i]) continue;
    if (abs(targets[i] - decayLockArmTargets[i]) >= (int)decayRelockMoveDeg) {
      setDecayLocked(false);
      return;
    }
  }
}

bool isAnyArmServoMoving() {
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (isContinuousServo(i) || !servoPositionValid[i] || !motionProfileEnabled[i]) continue;
    if (fabsf((float)targets[i] - currentAngles[i]) >= 0.5f ||
        fabsf(currentVelocities[i]) >= 0.5f) {
      return true;
    }
  }
  return false;
}

void setArmPausedBySlip(bool paused, unsigned long now) {
  if (armPausedBySlip == paused) return;
  armPausedBySlip = paused;
  armPauseStartedAt = paused ? now : 0;
  Serial.print("ARMPAUSE,");
  Serial.println(paused ? 1 : 0);
}

void cancelSmartController() {
  gripControllerState = GRIP_IDLE;
  slipForceBoost = 0;
  lastSlipBoostAt = 0;
  lastSlipSeenAt = 0;
  lastBoostDecayAt = 0;
  slipStreak = 0;
  slipSeverityPeak = 0.0f;
  slipUrgentUntil = 0;
  boostReachedAt = 0;
  setDecayLocked(false);
  setArmPausedBySlip(false, millis());
  gripHoldLidarMm = 0;
  holdZeroContactSince = 0;
  slipArmed = false;
  wasInSlipSettle = false;
  lidarActiveFrames = 0;
  lastLidarSlipFrameAt = 0;
  firstContactAt = 0;
  closingContactStage = true;
  boostPendingTighten = false;
  resetAllFingerPulseOrigins();
  resetHoldBlockedState();
  resetReleasePauseState();
  resetSlipEvidenceWindow();
  clearConfirmedSlipLatch();
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerAtTarget[f] = false;
    fingerParticipating[f] = true;
    fingerEqualizePaused[f] = false;
    gripHoldBaseTarget[f] = closingTargetForceForFinger(f);
    fingerRegulating[f] = false;
    fingerMicroPulsing[f] = false;
    manualFingerClosing[f] = false;
    activePullAccumMs[f] = 0;
    stallRefFsr[f] = 0;
    fingerReleasingOver[f] = false;
    overReleaseRefFsr[f] = 0;
    lastRegTightenAt[f] = 0;
    lastRegReleaseAt[f] = 0;
  }
}

void recomputeFsrNet(uint8_t f) {
  if (fsrZeroOffset[f] > 2500) {
    fsrNet[f] = (fsrFiltered[f] < (float)fsrZeroOffset[f])
                    ? (uint16_t)lroundf((float)fsrZeroOffset[f] - fsrFiltered[f])
                    : 0;
  } else {
    fsrNet[f] = (fsrFiltered[f] > (float)fsrZeroOffset[f])
                    ? (uint16_t)lroundf(fsrFiltered[f] - (float)fsrZeroOffset[f])
                    : 0;
  }
}

void updateFsrState(uint8_t f) {
  if (!fsrEnabled[f]) {
    fsrState[f] = FSR_DISABLED;
    return;
  }
  const bool pullUpMode = fsrZeroOffset[f] > 2500;
  const bool invalidThresholds =
      fsrContactThreshold[f] >= fsrGripThreshold[f] ||
      fsrGripThreshold[f] >= fsrMaxThreshold[f];
  const bool railFault =
      fsrZeroOffset[f] >= 4090 ||
      (!pullUpMode && fsrRaw[f] >= 4090) ||
      (pullUpMode && fsrRaw[f] <= 5);
  if (invalidThresholds || railFault) {
    fsrState[f] = FSR_SENSOR_ERROR;
    return;
  }

  const int32_t net = fsrNet[f];
  const uint8_t prev = fsrState[f];
  const uint16_t gripThr = activeTargetForceForFinger(f);
  const int32_t targetEnter =
      (gripControllerState == GRIP_HOLDING && forceHoldEnabled &&
       (int32_t)gripThr > (int32_t)forceHoldDeadband)
          ? ((int32_t)gripThr - (int32_t)forceHoldDeadband)
          : (int32_t)gripThr;
  const int32_t contactLow = (int32_t)fsrContactThreshold[f] - FSR_HYSTERESIS;
  int32_t gripLow = targetEnter - FSR_HYSTERESIS;
  if (gripLow < contactLow) gripLow = contactLow;
  const int32_t maxLow = (int32_t)fsrMaxThreshold[f] - FSR_HYSTERESIS;

  if (net >= fsrMaxThreshold[f] || (prev == FSR_HIGH_PRESSURE && net >= maxLow)) {
    fsrState[f] = FSR_HIGH_PRESSURE;
  } else if (net >= targetEnter ||
             (prev >= FSR_TARGET_REACHED && prev != FSR_SENSOR_ERROR && net >= gripLow)) {
    fsrState[f] = FSR_TARGET_REACHED;
  } else if (net >= fsrContactThreshold[f] ||
             (prev >= FSR_CONTACT && prev != FSR_SENSOR_ERROR && net >= contactLow)) {
    fsrState[f] = FSR_CONTACT;
  } else {
    fsrState[f] = FSR_NO_CONTACT;
  }
}

void sampleFsrSensors(unsigned long now, bool forceImmediate) {
  if (!forceImmediate && (now - lastFsrSampleAt < FSR_SAMPLE_MS)) return;
  lastFsrSampleAt = now;

  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (!fsrEnabled[f]) {
      fsrRaw[f] = 0;
      fsrFiltered[f] = 0.0f;
      fsrInitialized[f] = false;
      fsrNet[f] = 0;
      fsrState[f] = FSR_DISABLED;
      continue;
    }
    const uint16_t raw = (uint16_t)analogRead(FSR_PINS[f]);
    fsrRaw[f] = raw;
    if (!fsrInitialized[f]) {
      fsrFiltered[f] = (float)raw;
      fsrInitialized[f] = true;
    } else {
      fsrFiltered[f] = (FSR_EMA_ALPHA * (float)raw) +
                       ((1.0f - FSR_EMA_ALPHA) * fsrFiltered[f]);
    }
    recomputeFsrNet(f);
    updateFsrState(f);
  }

  if (forceImmediate) return;

  // In manual modes (IDLE), still enforce per-finger FSR safety stop when closing.
  if (gripControllerState == GRIP_IDLE && fsrGuardEnabled) {
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;
      if (isFingerClosing(f, targets[servoIdx]) && isFingerAtGripLimit(f)) {
        targets[servoIdx] = DEFAULT_ANGLE;
        manualFingerClosing[f] = false;
        writeTargetImmediately(servoIdx);
        printPosition("ACK", servoIdx);
        activePullAccumMs[f] = 0;
        Serial.print("GRIPSTOP,");
        Serial.print(f);
        Serial.print(',');
        Serial.println(fsrNet[f]);
      }
    }
  }

  // (A) Virtual Tendon Stroke Cap across all continuous finger servos.
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx < 0) continue;
    const int curAngle = (int)lroundf(currentAngles[servoIdx]);
    const bool servoOutputActive =
        (lastPulseUs[servoIdx] != PULSE_FULL_OFF) &&
        (lastPulseUs[servoIdx] != PULSE_UNSET) &&
        (curAngle != DEFAULT_ANGLE);
    if (!servoOutputActive) continue;

    int w = (abs(curAngle - DEFAULT_ANGLE) * 100) / 90;
    if (w < 20) w = 20;
    if (isFingerClosing(f, curAngle)) {
      const uint32_t inc = (FSR_SAMPLE_MS * (uint32_t)w) / 100UL;
      if (fingerStrokeMs[f] + inc >= MAX_FINGER_STROKE_MS) {
        fingerStrokeMs[f] = MAX_FINGER_STROKE_MS;
      } else {
        fingerStrokeMs[f] += inc;
      }
      // Real pad pressure present: never let the virtual stroke cap fire a false STALL.
      if (fsrEnabled[f] && fsrState[f] != FSR_SENSOR_ERROR &&
          fsrNet[f] >= STALL_ARM_MIN_FSR_ADC &&
          fingerStrokeMs[f] > MAX_FINGER_STROKE_MS - 600UL) {
        fingerStrokeMs[f] = MAX_FINGER_STROKE_MS - 600UL;
      }
      if ((fsrGuardEnabled || gripControllerState != GRIP_IDLE) &&
          fingerStrokeMs[f] >= MAX_FINGER_STROKE_MS) {
        stopFingerPostContact(f, servoIdx, now);
        fingerStalled[f] = true;
        fingerAtTarget[f] = true;
        fingerRegulating[f] = false;
        Serial.print("STALL,");
        Serial.print(f);
        Serial.print(',');
        Serial.println(fsrNet[f]);
      }
    } else {
      const uint32_t dec = (FSR_SAMPLE_MS * (uint32_t)w * 250UL) / 10000UL;
      fingerStrokeMs[f] = (fingerStrokeMs[f] > dec) ? (fingerStrokeMs[f] - dec) : 0;
      if (fingerStrokeMs[f] < MAX_FINGER_STROKE_MS) {
        fingerStalled[f] = false;
      }
    }
  }

  // (B) Force-Progress / Stall Watchdog for enabled FSR fingers (disabled during GRIP_HOLDING).
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (gripControllerState == GRIP_HOLDING) {
      activePullAccumMs[f] = 0;
      // Mechanical bottom-out / empty-air pause for a regulating finger in GRIP_HOLDING.
      if (fsrEnabled[f]) {
        const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
        if (servoIdx < 0) continue;
        const int curAngle = (int)lroundf(currentAngles[servoIdx]);
        const bool pwmActive =
            (lastPulseUs[servoIdx] != PULSE_FULL_OFF) &&
            (lastPulseUs[servoIdx] != PULSE_UNSET);
        if (fingerHoldBlockedPause[f]) {
          if ((!fingerHadHoldContact[f] && fsrNet[f] >= STALL_ARM_MIN_FSR_ADC) ||
              (fingerHadHoldContact[f] && fsrNet[f] < STALL_ARM_MIN_FSR_ADC) ||
              ((int32_t)holdBlockedFsr[f] - (int32_t)fsrNet[f] >= 12) ||
              ((int32_t)fsrNet[f] - (int32_t)holdBlockedFsr[f] >= 25)) {
            fingerHoldBlockedPause[f] = false;
            holdNoProgressMs[f] = 0;
            emptyAirCatchupMs[f] = 0;
          }
        } else if (!fingerRegulating[f]) {
          holdNoProgressMs[f] = 0;
          emptyAirCatchupMs[f] = 0;
        } else if (fsrNet[f] < STALL_ARM_MIN_FSR_ADC) {
          holdNoProgressMs[f] = 0;
          if (pwmActive && isFingerClosing(f, curAngle)) {
            emptyAirCatchupMs[f] += (uint16_t)FSR_SAMPLE_MS;
            const uint16_t maxEmptyMs = fingerHadHoldContact[f] ? 2200 : 1100;
            if (emptyAirCatchupMs[f] >= maxEmptyMs) {
              fingerHoldBlockedPause[f] = true;
              holdBlockedFsr[f] = fsrNet[f];
              emptyAirCatchupMs[f] = 0;
              fingerRegulating[f] = false;
              stopFingerPostContact(f, servoIdx, now);
            }
          }
        } else {
          fingerHadHoldContact[f] = true;
          emptyAirCatchupMs[f] = 0;
          if (pwmActive && isFingerClosing(f, curAngle)) {
            if (holdNoProgressMs[f] == 0) {
              holdProgressRefFsr[f] = fsrNet[f];
            }
            holdNoProgressMs[f] += (uint16_t)FSR_SAMPLE_MS;
            if ((int32_t)fsrNet[f] - (int32_t)holdProgressRefFsr[f] >= STALL_MIN_DELTA_ADC) {
              holdProgressRefFsr[f] = fsrNet[f];
              holdNoProgressMs[f] = 0;
            } else if (holdNoProgressMs[f] >= HOLD_BLOCKED_PAUSE_ACTIVE_MS) {
              fingerHoldBlockedPause[f] = true;
              holdBlockedFsr[f] = fsrNet[f];
              holdNoProgressMs[f] = 0;
              fingerRegulating[f] = false;
              stopFingerPostContact(f, servoIdx, now);
            }
          } else if (holdNoProgressMs[f] > 0 &&
                     (int32_t)fsrNet[f] - (int32_t)holdProgressRefFsr[f] >= STALL_MIN_DELTA_ADC) {
            holdProgressRefFsr[f] = fsrNet[f];
            holdNoProgressMs[f] = 0;
          }
        }
      }
      continue;
    }
    if (!fsrEnabled[f]) {
      activePullAccumMs[f] = 0;
      continue;
    }
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx < 0) {
      activePullAccumMs[f] = 0;
      continue;
    }
    const int curAngle = (int)lroundf(currentAngles[servoIdx]);
    const bool pwmActive =
        (lastPulseUs[servoIdx] != PULSE_FULL_OFF) &&
        (lastPulseUs[servoIdx] != PULSE_UNSET);
    const bool activelyClosing = pwmActive && isFingerClosing(f, curAngle);
    const bool activelyOpening = pwmActive && (curAngle != DEFAULT_ANGLE) && !isFingerClosing(f, curAngle);
    const bool guardActive = (fsrGuardEnabled || gripControllerState != GRIP_IDLE);
    if (!guardActive || fingerReleasingOver[f] || activelyOpening || (!activelyClosing && !fingerMicroPulsing[f])) {
      activePullAccumMs[f] = 0;
      continue;
    }
    const bool armed =
        (fsrNet[f] >= STALL_ARM_MIN_FSR_ADC) ||
        (gripControllerState == GRIP_CLOSING && !closingContactStage);
    if (!armed) {
      activePullAccumMs[f] = 0;
      continue;
    }
    if (!activelyClosing) {
      if (activePullAccumMs[f] > 0 &&
          (int32_t)fsrNet[f] - (int32_t)stallRefFsr[f] >= STALL_MIN_DELTA_ADC) {
        stallRefFsr[f] = fsrNet[f];
        activePullAccumMs[f] = 0;
      }
      continue;
    }
    if (activePullAccumMs[f] == 0) {
      stallRefFsr[f] = fsrNet[f];
    }
    activePullAccumMs[f] += (uint16_t)FSR_SAMPLE_MS;
    if ((int32_t)fsrNet[f] - (int32_t)stallRefFsr[f] >= STALL_MIN_DELTA_ADC) {
      stallRefFsr[f] = fsrNet[f];
      activePullAccumMs[f] = 0;
    } else if (activePullAccumMs[f] >= STALL_WINDOW_ACTIVE_MS) {
      stopFingerPostContact(f, servoIdx, now);
      fingerStalled[f] = true;
      activePullAccumMs[f] = 0;
      fingerRegulating[f] = false;
      fingerAtTarget[f] = true;
      Serial.print("STALL,");
      Serial.print(f);
      Serial.print(',');
      Serial.println(fsrNet[f]);
    }
  }

  // (C) Over-Release Progress Guard for enabled FSR fingers.
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (!fsrEnabled[f] || gripControllerState != GRIP_HOLDING) {
      fingerReleasingOver[f] = false;
      activeReleaseAccumMs[f] = 0;
      releaseStictionBoostDeg[f] = 0;
      continue;
    }
    if (!fingerReleasingOver[f]) {
      activeReleaseAccumMs[f] = 0;
      releaseStictionBoostDeg[f] = 0;
      if (fingerReleaseStalled[f] &&
          abs((int)fsrNet[f] - (int)releasePausedAtFsr[f]) >= 15) {
        fingerReleaseStalled[f] = false;
      }
      continue;
    }
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx < 0) {
      fingerReleasingOver[f] = false;
      activeReleaseAccumMs[f] = 0;
      releaseStictionBoostDeg[f] = 0;
      continue;
    }
    if ((int32_t)overReleaseRefFsr[f] - (int32_t)fsrNet[f] >= OVER_RELEASE_MIN_DROP_ADC) {
      overReleaseRefFsr[f] = fsrNet[f];
      activeReleaseAccumMs[f] = 0;
      releaseStictionBoostDeg[f] = 0;
      continue;
    }
    const int curAngle = (int)lroundf(currentAngles[servoIdx]);
    const bool activelyOpening =
        (lastPulseUs[servoIdx] != PULSE_FULL_OFF) &&
        (lastPulseUs[servoIdx] != PULSE_UNSET) &&
        (curAngle != DEFAULT_ANGLE) &&
        !isFingerClosing(f, curAngle);
    if (!activelyOpening) continue;

    activeReleaseAccumMs[f] += (uint16_t)FSR_SAMPLE_MS;
    if (activeReleaseAccumMs[f] >= OVER_RELEASE_STEP_MS) {
      if (releaseStictionBoostDeg[f] < 20) {
        releaseStictionBoostDeg[f] += 5;
        if (releaseStictionBoostDeg[f] > 20) releaseStictionBoostDeg[f] = 20;
        activeReleaseAccumMs[f] = 0;
      } else {
        stopFingerPostContact(f, servoIdx, now);
        fingerReleasingOver[f] = false;
        fingerReleaseStalled[f] = true;
        releasePausedAtFsr[f] = fsrNet[f];
        activeReleaseAccumMs[f] = 0;
        releaseStictionBoostDeg[f] = 0;
      }
    }
  }
}

void paaWriteReg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(paaSpiSettings);
  digitalWrite(PAA5100_CS_PIN, LOW);
  delayMicroseconds(50);
  SPI.transfer(reg | 0x80);
  SPI.transfer(val);
  delayMicroseconds(50);
  digitalWrite(PAA5100_CS_PIN, HIGH);
  SPI.endTransaction();
  delayMicroseconds(50);
}

uint8_t paaReadReg(uint8_t reg) {
  SPI.beginTransaction(paaSpiSettings);
  digitalWrite(PAA5100_CS_PIN, LOW);
  delayMicroseconds(50);
  SPI.transfer(reg & 0x7F);
  delayMicroseconds(50);
  uint8_t val = SPI.transfer(0x00);
  delayMicroseconds(50);
  digitalWrite(PAA5100_CS_PIN, HIGH);
  SPI.endTransaction();
  delayMicroseconds(50);
  return val;
}

uint8_t readOpticalSqual() {
  // SQUAL (0x07) lives in register bank 0; force the bank before reading.
  paaWriteReg(0x7F, 0x00);
  return paaReadReg(0x07);
}

void setOpticalLed(bool enabled) {
  if (!opticalSensorOnline) return;
  paaWriteReg(0x7F, 0x14);
  paaWriteReg(0x6F, enabled ? 0x1C : 0x00);
  paaWriteReg(0x7F, 0x00);
}

bool initOpticalSensor() {
  opticalSensorOnline = flow.begin();
  resetOpticalMotionWindow();
  if (!opticalSensorOnline) {
    optState = OPT_OFFLINE;
    optAccumX = 0;
    optAccumY = 0;
    optSqual = 0;
    return false;
  }
  if (!opticalLedEnabled) {
    setOpticalLed(false);
  }
  optState = OPT_STILL;
  return true;
}

void evaluateOpticalState(unsigned long now) {
  if (!opticalSensorOnline) {
    optState = OPT_OFFLINE;
    optMotionActiveNow = false;
    optLatestFrameMoved = false;
    ++optFrameSeq;
    return;
  }
  if (optSqualThreshold > 0 && optSqual < optSqualThreshold) {
    optState = OPT_LOW_SQUAL;
    optMotionActiveNow = false;
    optLatestFrameMoved = false;
    ++optFrameSeq;
    return;
  }
  const float trust =
      (gripControllerState == GRIP_HOLDING || slipArmed) ? fsrOpticalTrust : 1.0f;
  const float effOptThr = (float)optMotionThreshold * (1.0f + 0.90f * (1.0f - trust));
  const bool overThr = (optFilteredMag >= effOptThr);
  optLatestFrameMoved = overThr;
  optMotionActiveNow = overThr;
  ++optFrameSeq;
  if (overThr) {
    lastOpticalMotionAt = now;
    optState = OPT_MOVEMENT;
  } else {
    // OPTICAL_HOLD_MS is ONLY for the visual badge, NEVER for slip detection.
    optState = (lastOpticalMotionAt != 0 && (now - lastOpticalMotionAt < OPTICAL_HOLD_MS))
                   ? OPT_MOVEMENT
                   : OPT_STILL;
  }
}

void sampleOpticalSensor(unsigned long now) {
  if (now - lastOpticalSampleAt < OPTICAL_SAMPLE_MS) return;
  lastOpticalSampleAt = now;
  computeFsrOpticalTrust();
  if (!opticalSensorOnline) {
    optState = OPT_OFFLINE;
    optMotionActiveNow = false;
    optLatestFrameMoved = false;
    optMag = 0;
    optSqual = 0;
    return;
  }

  int16_t dx = 0;
  int16_t dy = 0;
  // Always read to flush motion registers and read live SQUAL, even while motors run/settle.
  flow.readMotionCount(&dx, &dy);
  optSqual = readOpticalSqual();

  if (areHeavyMotorsOrArmBusyOrSettling(now)) {
    resetOpticalMotionWindow();
    optState = (optSqualThreshold > 0 && optSqual < optSqualThreshold) ? OPT_LOW_SQUAL : OPT_STILL;
    optMag = 0;
    optAccumX = 0;
    optAccumY = 0;
    return;
  }

  if (isMicroPulseActiveOrRinging(now)) {
    // Drop this frame's counts (finger-servo vibration) but FREEZE the window, filtered Mag and
    // creep integral. Previously Mag decayed here, and since the force loop micro-pulses exactly
    // when a slipping object unloads the FSRs, real slip was erased before it could trigger.
    optAccumX = 0;
    optAccumY = 0;
    optPrevRawMag = 0.0f;
    optHasPendingSpike = false;
    optPendingDx = 0.0f;
    optPendingDy = 0.0f;
    optMag = (uint16_t)lroundf(optFilteredMag);
    evaluateOpticalState(now);
    return;
  }

  auto pushOptSample = [](int16_t sx, int16_t sy) {
    optHistDx[optHistHead] = sx;
    optHistDy[optHistHead] = sy;
    optHistHead = (optHistHead + 1) % MAX_OPTICAL_HIST_LEN;
    if (optHistCount < MAX_OPTICAL_HIST_LEN) ++optHistCount;
    ++optSampleSeq;
    optCreepX = (optCreepX * OPTICAL_CREEP_LEAK) + (float)sx;
    optCreepY = (optCreepY * OPTICAL_CREEP_LEAK) + (float)sy;
  };

  const bool lowSqual = (optSqualThreshold > 0 && optSqual < optSqualThreshold);
  const float effDx = lowSqual ? 0.0f : (float)dx;
  const float effDy = lowSqual ? 0.0f : (float)dy;
  const float rawStepMag = sqrtf(effDx * effDx + effDy * effDy);

  if (optHasPendingSpike) {
    optHasPendingSpike = false;
    const float dot = (optPendingDx * effDx) + (optPendingDy * effDy);
    if (!lowSqual && rawStepMag >= 3.0f && dot > 0.0f) {
      const int16_t px = (int16_t)lroundf(optPendingDx);
      const int16_t py = (int16_t)lroundf(optPendingDy);
      optAccumX += px + dx;
      optAccumY += py + dy;
      optTotalX += px + dx;
      optTotalY += py + dy;
      pushOptSample(px, py);
      pushOptSample((int16_t)lroundf(effDx), (int16_t)lroundf(effDy));
    } else if (!lowSqual && rawStepMag >= 3.0f && dot <= 0.0f) {
      // Opposite-direction rebound spike (e.g. +60 then -60): keep net cancellation only.
      const int16_t netX = (int16_t)lroundf(optPendingDx + effDx);
      const int16_t netY = (int16_t)lroundf(optPendingDy + effDy);
      optAccumX += netX;
      optAccumY += netY;
      optTotalX += netX;
      optTotalY += netY;
      pushOptSample(netX, netY);
    } else {
      // Isolated single-frame flicker (e.g. 0 -> 60 -> 0): drop spike and push current calm sample.
      if (!lowSqual) {
        optAccumX += dx;
        optAccumY += dy;
        optTotalX += dx;
        optTotalY += dy;
      }
      pushOptSample((int16_t)lroundf(effDx), (int16_t)lroundf(effDy));
    }
    optPendingDx = 0.0f;
    optPendingDy = 0.0f;
  } else if (!lowSqual && optWindowSamples >= 2 && optPrevRawMag < 3.0f &&
             optFilteredMag < 1.5f && rawStepMag > 10.0f) {
    // Hold sudden large single-frame jump for 1 sample (25 ms) to confirm it isn't stationary flicker.
    optHasPendingSpike = true;
    optPendingDx = effDx;
    optPendingDy = effDy;
    pushOptSample(0, 0);
  } else {
    if (!lowSqual) {
      optAccumX += dx;
      optAccumY += dy;
      optTotalX += dx;
      optTotalY += dy;
    }
    pushOptSample((int16_t)lroundf(effDx), (int16_t)lroundf(effDy));
  }
  optPrevRawMag = rawStepMag;

  uint8_t winLen = optWindowSamples;
  if (winLen < MIN_OPTICAL_WINDOW_SAMPLES) winLen = MIN_OPTICAL_WINDOW_SAMPLES;
  if (winLen > MAX_OPTICAL_HIST_LEN) winLen = MAX_OPTICAL_HIST_LEN;
  const uint8_t available = (optHistCount < winLen) ? optHistCount : winLen;

  long sumX = 0;
  long sumY = 0;
  for (uint8_t i = 0; i < available; ++i) {
    const uint8_t idx = (optHistHead + MAX_OPTICAL_HIST_LEN - 1 - i) % MAX_OPTICAL_HIST_LEN;
    sumX += optHistDx[idx];
    sumY += optHistDy[idx];
  }

  const float meanX = (float)sumX / (float)winLen;
  const float meanY = (float)sumY / (float)winLen;
  const uint8_t divScale = (optDivisor >= MIN_OPTICAL_DIVISOR) ? optDivisor : MIN_OPTICAL_DIVISOR;
  const float scaledMag = sqrtf(meanX * meanX + meanY * meanY) / (float)divScale;
  optInstantMag = scaledMag;

  uint8_t smoothPct = optSmoothingPct;
  if (smoothPct > MAX_OPTICAL_SMOOTHING_PCT) smoothPct = MAX_OPTICAL_SMOOTHING_PCT;
  const float alpha = 1.0f - ((float)smoothPct / 100.0f);
  optFilteredMag = (alpha * scaledMag) + ((1.0f - alpha) * optFilteredMag);
  if (optFilteredMag < 0.40f && scaledMag < 0.40f) {
    optFilteredMag = 0.0f;
  }
  optMag = (uint16_t)lroundf(optFilteredMag);
  evaluateOpticalState(now);
}

bool initLidarSensor() {
  Wire1.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire1.setWireTimeout(3000, true);
#endif
  lidar.begin();
  lidar.VL53L4CD_Off();
  if (lidar.InitSensor() != 0) {
    lidarOnline = false;
    lidarValid = false;
    lidarDistanceMm = 0;
    resetLidarSlipWindow();
    lidarState = LIDAR_OFFLINE;
    return false;
  }
  lidar.VL53L4CD_SetRangeTiming(50, 0);
  lidar.VL53L4CD_StartRanging();
  lidarOnline = true;
  lidarValid = false;
  lidarDistanceMm = 0;
  lidarFilteredMm = 0.0f;
  resetLidarSlipWindow();
  lidarState = LIDAR_CLEAR;
  return true;
}

float lidarSlopeMmPerSecond() {
  if (lidarHistCount < 3) return 0.0f;
  const uint8_t newest = (lidarHistHead + LIDAR_SPEED_WINDOW - 1) % LIDAR_SPEED_WINDOW;
  const unsigned long newestT = lidarHistTime[newest];

  float sumT = 0.0f;
  float sumD = 0.0f;
  for (uint8_t i = 0; i < lidarHistCount; ++i) {
    const uint8_t idx = (newest + LIDAR_SPEED_WINDOW - i) % LIDAR_SPEED_WINDOW;
    sumT += -((float)(newestT - lidarHistTime[idx])) / 1000.0f;
    sumD += lidarHistDist[idx];
  }
  const float meanT = sumT / (float)lidarHistCount;
  const float meanD = sumD / (float)lidarHistCount;

  float num = 0.0f;
  float den = 0.0f;
  for (uint8_t i = 0; i < lidarHistCount; ++i) {
    const uint8_t idx = (newest + LIDAR_SPEED_WINDOW - i) % LIDAR_SPEED_WINDOW;
    const float t = -((float)(newestT - lidarHistTime[idx])) / 1000.0f;
    num += (t - meanT) * (lidarHistDist[idx] - meanD);
    den += (t - meanT) * (t - meanT);
  }
  return (den > 1e-6f) ? (num / den) : 0.0f;
}

void sampleLidarSensor(unsigned long now) {
  if (!lidarOnline) {
    lidarState = LIDAR_OFFLINE;
    return;
  }
  if (now - lastLidarPollAt < LIDAR_POLL_MS) return;
  lastLidarPollAt = now;

  uint8_t dataReady = 0;
  const uint8_t status = lidar.VL53L4CD_CheckForDataReady(&dataReady);
  if (status != 0 || !dataReady) return;

  VL53L4CD_Result_t results;
  lidar.VL53L4CD_ClearInterrupt();
  lidar.VL53L4CD_GetResult(&results);

  const bool ok = (results.range_status == 0) &&
                  (results.distance_mm >= LIDAR_MIN_VALID_MM) &&
                  (results.distance_mm <= LIDAR_MAX_VALID_MM);
  if (ok) {
    const float rawDist = (float)results.distance_mm;
    if (!lidarValid || lastLidarSampleAt == 0) {
      lidarFilteredMm = rawDist;
      resetLidarSlipWindow();
    } else {
      lidarFilteredMm = (0.45f * rawDist) + (0.55f * lidarFilteredMm);
    }

    lidarValid = true;
    lidarDistanceMm = (uint16_t)lroundf(lidarFilteredMm);
    lastLidarSampleAt = now;

    if (areHeavyMotorsOrArmBusyOrSettling(now)) {
      resetLidarSlipWindow();
      if (gripControllerState == GRIP_HOLDING) {
        gripHoldLidarMm = lidarDistanceMm;
      }
    } else if (isMicroPulseActiveOrRinging(now)) {
      lidarLatestFrameMoved = false;
    } else {
      lidarHistDist[lidarHistHead] = rawDist;
      lidarHistTime[lidarHistHead] = now;
      lidarHistHead = (lidarHistHead + 1) % LIDAR_SPEED_WINDOW;
      if (lidarHistCount < LIDAR_SPEED_WINDOW) ++lidarHistCount;

      const float slope = lidarSlopeMmPerSecond();
      lidarVelEmaSignedMmS = (LIDAR_SPEED_EMA_ALPHA * slope) +
                             ((1.0f - LIDAR_SPEED_EMA_ALPHA) * lidarVelEmaSignedMmS);
      if (fabsf(lidarVelEmaSignedMmS) < LIDAR_SPEED_DEADBAND_MM_S) {
        lidarSignedVelMmS = 0;
      } else {
        lidarSignedVelMmS = (int16_t)lroundf(lidarVelEmaSignedMmS);
      }
      lidarVelocityMmS = (uint16_t)abs((int)lidarSignedVelMmS);

      if (gripControllerState == GRIP_HOLDING && gripHoldLidarMm > 0) {
        if (lastLidarSlipFrameAt != 0 && (now - lastLidarSlipFrameAt > 150UL)) {
          lidarActiveFrames = 0;
        }
        const int disp = abs((int)lidarDistanceMm - (int)gripHoldLidarMm);
        const bool lidarMoved =
            (lidarVelocityMmS >= lidarSlipVelocityThr && disp >= LIDAR_SLIP_MIN_DISP_MM) ||
            (disp >= 9 && lidarVelocityMmS >= 12);
        lidarLatestFrameMoved = lidarMoved;
        ++lidarFrameSeq;
        if (lidarMoved) {
          if (lidarActiveFrames < 20) ++lidarActiveFrames;
          lastLidarSlipFrameAt = now;
        } else if (lastLidarSlipFrameAt != 0 && (now - lastLidarSlipFrameAt > 150UL)) {
          lidarActiveFrames = 0;
          lastLidarSlipFrameAt = 0;
        }
      } else {
        lidarActiveFrames = 0;
        lastLidarSlipFrameAt = 0;
        lidarLatestFrameMoved = (lidarVelocityMmS >= lidarSlipVelocityThr);
        ++lidarFrameSeq;
      }
    }
  } else {
    lidarValid = false;
    lidarVelEmaSignedMmS *= 0.5f;
    lidarSignedVelMmS = 0;
    lidarVelocityMmS = 0;
    lidarHistCount = 0;
    lidarHistHead = 0;
    lidarActiveFrames = 0;
    lastLidarSlipFrameAt = 0;
    lidarLatestFrameMoved = false;
    ++lidarFrameSeq;
  }

  if (lastLidarSlipAt != 0 && (now - lastLidarSlipAt < LIDAR_SLIP_HOLD_MS)) {
    lidarState = LIDAR_SLIP;
  } else if (lidarValid && lidarDistanceMm <= lidarTriggerMm) {
    lidarState = LIDAR_IN_RANGE;
  } else {
    lidarState = LIDAR_CLEAR;
  }
}

void updateSlipDetection(unsigned long now) {
  computeFsrOpticalTrust();

  if (!slipDetectionEnabled) {
    resetSlipEvidenceWindow();
    clearConfirmedSlipLatch();
    slipArmed = false;
    slipOpticalActive = false;
    slipLidarActive = false;
    slipConfidence = 0;
    slipState = SLIP_DISABLED;
    holdZeroContactSince = 0;
    wasInSlipSettle = false;
    lidarActiveFrames = 0;
    lastLidarSlipFrameAt = 0;
    return;
  }

  const bool heavyBusy = areHeavyMotorsOrArmBusyOrSettling(now);
  const bool motorsBusyOrSettling = heavyBusy;

  uint8_t enabledFsrCount = 0;
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (fsrEnabled[f]) ++enabledFsrCount;
  }

  if (enabledFsrCount == 0) {
    slipArmed = false;
    holdZeroContactSince = 0;
  } else if (gripControllerState == GRIP_HOLDING) {
    bool anyParticipatingAboveZero = false;
    uint8_t participatingEnabledCount = 0;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f] || !fingerParticipating[f]) continue;
      ++participatingEnabledCount;
      if (fsrState[f] != FSR_SENSOR_ERROR && fsrNet[f] >= 8) {
        anyParticipatingAboveZero = true;
        break;
      }
    }
    if (participatingEnabledCount == 0 || anyParticipatingAboveZero) {
      holdZeroContactSince = 0;
      slipArmed = true;
    } else {
      if (holdZeroContactSince == 0) {
        holdZeroContactSince = now;
      }
      slipArmed = (now - holdZeroContactSince < 1500UL);
    }
  } else if (gripControllerState == GRIP_IDLE) {
    holdZeroContactSince = 0;
    bool anyIdleContact = false;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f] || fsrState[f] == FSR_SENSOR_ERROR) continue;
      const int32_t releaseFloor =
          ((int32_t)fsrContactThreshold[f] - FSR_HYSTERESIS > 10)
              ? ((int32_t)fsrContactThreshold[f] - FSR_HYSTERESIS)
              : 10;
      const int32_t thr = slipArmed ? releaseFloor : (int32_t)fsrContactThreshold[f];
      if ((int32_t)fsrNet[f] >= thr) {
        anyIdleContact = true;
        break;
      }
    }
    slipArmed = anyIdleContact;
  } else {
    holdZeroContactSince = 0;
    slipArmed = false;
  }

  const bool opticalAvailable = opticalSensorOnline && (optState != OPT_LOW_SQUAL) && (optState != OPT_OFFLINE);
  const bool lidarAvailable = lidarOnline && lidarValid;

  bool allowOptical = false;
  bool allowLidar = false;
  if (!lidarSlipEnabled) {
    allowOptical = true;
    allowLidar = false;
  } else if (slipSensorMode == SLIP_MODE_PALM_OPTICAL) {
    allowOptical = true;
    allowLidar = false;
  } else if (slipSensorMode == SLIP_MODE_FINGERTIP_LIDAR) {
    allowOptical = false;
    allowLidar = true;
  } else {
    const uint16_t zoneRefMm =
        (gripControllerState == GRIP_HOLDING && gripHoldLidarMm > 0)
            ? gripHoldLidarMm
            : lidarDistanceMm;
    allowOptical = true;
    allowLidar = (lidarOnline && lidarValid && zoneRefMm > palmZoneMaxMm);
  }

  if (!(allowOptical && opticalAvailable) && !(allowLidar && lidarAvailable)) {
    if (motorsBusyOrSettling) {
      wasInSlipSettle = true;
    } else if (wasInSlipSettle) {
      wasInSlipSettle = false;
      resetOpticalMotionWindow();
      resetLidarSlipWindow();
    }
    resetSlipEvidenceWindow();
    slipOpticalActive = false;
    slipLidarActive = false;
    slipConfidence = 0;
    slipState = SLIP_UNAVAILABLE;
    return;
  }

  if (motorsBusyOrSettling) {
    wasInSlipSettle = true;
    if (lidarAvailable && gripControllerState == GRIP_HOLDING) {
      gripHoldLidarMm = lidarDistanceMm;
    }
    resetSlipEvidenceWindow();
    slipOpticalActive = false;
    slipLidarActive = false;
    slipConfidence = 0;
    slipState = slipArmed ? SLIP_STABLE : SLIP_WAITING_FOR_FSR;
    return;
  }

  if (wasInSlipSettle) {
    wasInSlipSettle = false;
    resetOpticalMotionWindow();
    resetLidarSlipWindow();
    resetSlipEvidenceWindow();
    if (lidarAvailable && gripControllerState == GRIP_HOLDING) {
      gripHoldLidarMm = lidarDistanceMm;
    }
  }

  const float effOptThr = (float)optMotionThreshold * (1.0f + 0.90f * (1.0f - fsrOpticalTrust));
  const bool creepSlipNow =
      (optCreepThreshold > 0) &&
      (sqrtf(optCreepX * optCreepX + optCreepY * optCreepY) >= (float)optCreepThreshold);
  const bool fastPathNow =
      (slipSeverityMaxMult > 1) && (optInstantMag >= SLIP_FAST_PATH_RATIO * effOptThr);
  const bool optSlipNow =
      allowOptical && opticalAvailable &&
      ((optFilteredMag >= effOptThr) || fastPathNow || creepSlipNow);
  if (optSlipNow && slipArmed) {
    const float magNow = (optInstantMag > optFilteredMag) ? optInstantMag : optFilteredMag;
    const float ratio = magNow / fmaxf(0.5f, effOptThr);
    if (ratio > slipSeverityPeak) slipSeverityPeak = ratio;
  }
  const bool lidarSlipNow =
      allowLidar && lidarAvailable && (lidarActiveFrames >= 2) &&
      (lastLidarSlipFrameAt != 0 && (now - lastLidarSlipFrameAt <= 160UL));

  if (!slipArmed) {
    slipOpticalActive = optSlipNow;
    slipLidarActive = lidarSlipNow;
    slipConfidence = 0;
    slipState = (slipOpticalActive || slipLidarActive)
                    ? SLIP_UNLOADED_MOTION
                    : SLIP_WAITING_FOR_FSR;
    return;
  }

  if (optSlipNow || lidarSlipNow) {
    lastSlipSeenAt = now;
    if (armPauseResumeMs > 0 && gripControllerState == GRIP_HOLDING && !armPausedBySlip &&
        isAnyArmServoMoving()) {
      setArmPausedBySlip(true, now);
    }
    slipConfidence = 100;
    slipOpticalActive = optSlipNow;
    slipLidarActive = lidarSlipNow;
    if (optSlipNow && lidarSlipNow) {
      slipState = SLIP_CORROBORATED;
    } else if (lidarSlipNow) {
      slipState = SLIP_LIDAR_CONFIRMED;
    } else {
      slipState = SLIP_OPTICAL_CONFIRMED;
    }
    slipFreshlyConfirmed = true;
    lastConfirmedSlipAt = now;
    latchedConfirmedSlipState = slipState;
    latchedSlipOptActive = slipOpticalActive;
    latchedSlipLidarActive = slipLidarActive;
  } else if (lastConfirmedSlipAt != 0 &&
             (now - lastConfirmedSlipAt < SLIP_CONFIRMED_HOLD_MS)) {
    slipState = latchedConfirmedSlipState;
    slipConfidence = 100;
    slipOpticalActive = latchedSlipOptActive;
    slipLidarActive = latchedSlipLidarActive;
  } else {
    lastConfirmedSlipAt = 0;
    slipOpticalActive = false;
    slipLidarActive = false;
    if (allowOptical && opticalAvailable && optFilteredMag >= 0.65f * effOptThr) {
      uint32_t pct = (uint32_t)lroundf((optFilteredMag / fmaxf(0.5f, effOptThr)) * 90.0f);
      if (pct < 10UL) pct = 10UL;
      if (pct > 92UL) pct = 92UL;
      slipConfidence = (uint8_t)pct;
      slipState = SLIP_SUSPECTED;
    } else {
      slipConfidence = 0;
      slipState = SLIP_STABLE;
    }
  }
}

void finalizeGripHoldingTransition(unsigned long now) {
  closingContactStage = false;
  slipForceBoost = 0;
  boostPendingTighten = false;
  holdZeroContactSince = 0;
  slipArmed = slipDetectionEnabled;
  wasInSlipSettle = true;
  lastTightenAt = now;
  lastSlipBoostAt = 0;
  lastSlipSeenAt = 0;
  lastBoostDecayAt = 0;
  slipStreak = 0;
  slipSeverityPeak = 0.0f;
  slipUrgentUntil = 0;
  boostReachedAt = 0;
  setDecayLocked(false);
  setArmPausedBySlip(false, millis());
  lastAnyMotorActiveAt = now;
  lastHeavyMotorActiveAt = now;
  resetAllFingerPulseOrigins();
  resetHoldBlockedState();
  resetReleasePauseState();
  resetSlipEvidenceWindow();
  clearConfirmedSlipLatch();
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerReleasingOver[f] = false;
    overReleaseRefFsr[f] = 0;
    lastRegTightenAt[f] = 0;
    lastRegReleaseAt[f] = 0;
    fingerHadHoldContact[f] = (fsrEnabled[f] && fsrNet[f] >= STALL_ARM_MIN_FSR_ADC);
  }
  resetOpticalMotionWindow();
  resetLidarSlipWindow();
  gripHoldLidarMm = lidarValid ? lidarDistanceMm : 0;
  gripControllerState = GRIP_HOLDING;
  Serial.println("GRIPSTATE,HOLDING");
}

void enterForceHoldFromStage2(unsigned long now, const bool hasContact[FSR_COUNT], bool fromAllDone) {
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (fsrEnabled[f]) {
      if (fingerStalled[f]) {
        uint16_t clamped = fsrNet[f];
        if (clamped < fsrContactThreshold[f]) clamped = fsrContactThreshold[f];
        if (clamped > fsrGripThreshold[f]) clamped = fsrGripThreshold[f];
        gripHoldBaseTarget[f] = clamped;
      } else {
        gripHoldBaseTarget[f] = fsrGripThreshold[f];
      }
      fingerParticipating[f] = fromAllDone
                                   ? (fingerParticipating[f] && (hasContact[f] || !fingerStalled[f]))
                                   : hasContact[f];
    } else {
      fingerParticipating[f] = true;
      gripHoldBaseTarget[f] = fsrGripThreshold[f];
    }
    fingerAtTarget[f] = true;
    fingerEqualizePaused[f] = false;
    fingerRegulating[f] = false;
    fingerMicroPulsing[f] = false;
  }
  finalizeGripHoldingTransition(now);
}

bool tryArmHoldingFromCurrentContact(unsigned long now, bool explicitArm) {
  uint8_t enabledFsrCount = 0;
  uint8_t contactCount = 0;
  bool fingerHasContact[FSR_COUNT] = {false, false, false};

  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    if (!fsrEnabled[f]) continue;
    ++enabledFsrCount;
    const int halfThr = (int)fsrContactThreshold[f] / 2;
    const uint16_t armThr = explicitArm
                                ? (uint16_t)((halfThr > 15) ? halfThr : 15)
                                : fsrContactThreshold[f];
    if (fsrState[f] != FSR_SENSOR_ERROR && fsrNet[f] >= armThr) {
      fingerHasContact[f] = true;
      ++contactCount;
    }
  }

  if (enabledFsrCount == 0 || contactCount == 0) {
    return false;
  }
  if (!explicitArm && !slipDetectionEnabled && !forceHoldEnabled) {
    return false;
  }

  if (explicitArm && !slipDetectionEnabled && !forceHoldEnabled) {
    forceHoldEnabled = true;
  }

  cancelSmartController();
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerParticipating[f] = fsrEnabled[f] ? fingerHasContact[f] : true;
    gripHoldBaseTarget[f] = closingTargetForceForFinger(f);
    fingerStalled[f] = false;
    fingerRegulating[f] = false;
    fingerMicroPulsing[f] = false;
    fingerAtTarget[f] = true;
    fingerEqualizePaused[f] = false;
    activePullAccumMs[f] = 0;
  }
  finalizeGripHoldingTransition(now);
  return true;
}

void startClosingCycle(unsigned long now) {
  gripControllerState = GRIP_CLOSING;
  slipForceBoost = 0;
  lastSlipBoostAt = 0;
  lastSlipSeenAt = 0;
  lastBoostDecayAt = 0;
  slipStreak = 0;
  slipSeverityPeak = 0.0f;
  slipUrgentUntil = 0;
  boostReachedAt = 0;
  setDecayLocked(false);
  setArmPausedBySlip(false, millis());
  boostPendingTighten = false;
  holdZeroContactSince = 0;
  slipArmed = false;
  wasInSlipSettle = false;
  resetOpticalMotionWindow();
  resetLidarSlipWindow();
  autoGripStartedAt = now;
  firstContactAt = 0;
  closingContactStage = true;
  resetAllFingerPulseOrigins();
  lastAnyMotorActiveAt = now;
  lastHeavyMotorActiveAt = now;
  resetHoldBlockedState();
  resetReleasePauseState();
  resetSlipEvidenceWindow();
  clearConfirmedSlipLatch();
  bool anyActive = false;

  bool hasContact[FSR_COUNT] = {false, false, false};
  bool anyContact = false;
  bool allEnabledContact = true;
  uint8_t enabledFsrCount = 0;
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    fingerParticipating[f] = true;
    fingerEqualizePaused[f] = false;
    gripHoldBaseTarget[f] = closingTargetForceForFinger(f);
    fingerStalled[f] = false;
    fingerRegulating[f] = false;
    fingerMicroPulsing[f] = false;
    manualFingerClosing[f] = false;
    activePullAccumMs[f] = 0;
    stallRefFsr[f] = fsrNet[f];
    fingerReleasingOver[f] = false;
    overReleaseRefFsr[f] = 0;
    lastRegTightenAt[f] = 0;
    lastRegReleaseAt[f] = 0;
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx < 0 || !fsrEnabled[f]) continue;
    ++enabledFsrCount;
    hasContact[f] = (fsrState[f] != FSR_SENSOR_ERROR && fsrNet[f] >= fsrContactThreshold[f]);
    if (hasContact[f]) {
      anyContact = true;
    } else {
      allEnabledContact = false;
    }
  }
  if (enabledFsrCount == 0) allEnabledContact = false;
  if (anyContact) firstContactAt = now;
  if (allEnabledContact && enabledFsrCount > 0) closingContactStage = false;

  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx < 0) {
      fingerAtTarget[f] = true;
      continue;
    }
    if (!fsrEnabled[f]) {
      if (enabledFsrCount == 0 || !allEnabledContact) {
        fingerAtTarget[f] = false;
        anyActive = true;
        setTarget(servoIdx, closingAngleForFinger(f));
      } else {
        fingerAtTarget[f] = true;
        setTarget(servoIdx, DEFAULT_ANGLE);
      }
      printPosition("ACK", servoIdx);
      continue;
    }
    const uint16_t refForce = activeTargetForceForFinger(f);
    if (fsrNet[f] >= refForce ||
        fsrState[f] == FSR_HIGH_PRESSURE ||
        fsrState[f] == FSR_SENSOR_ERROR) {
      fingerAtTarget[f] = true;
      setTarget(servoIdx, DEFAULT_ANGLE);
      printPosition("ACK", servoIdx);
    } else if (closingContactStage && hasContact[f]) {
      // Wait at contact threshold until other fingers catch up or contact timeout elapses.
      fingerAtTarget[f] = false;
      anyActive = true;
      setTarget(servoIdx, DEFAULT_ANGLE);
      printPosition("ACK", servoIdx);
    } else {
      fingerAtTarget[f] = false;
      anyActive = true;
      if (!closingContactStage && !slipDetectionEnabled) {
        const int cmdAngle = calmSlipClosingAngleForFinger(
            f, (int32_t)refForce - (int32_t)fsrNet[f], refForce);
        applyPostContactMicroPulse(f, servoIdx, cmdAngle, now);
      } else {
        driveFingerTowardContact(f, servoIdx, approachContactAngleForFinger(f), true, now);
      }
    }
  }

  if (!anyActive) {
    if (anyContact && (slipDetectionEnabled || forceHoldEnabled) && enabledFsrCount > 0) {
      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        fingerParticipating[f] = fsrEnabled[f] ? hasContact[f] : true;
        fingerAtTarget[f] = true;
      }
      finalizeGripHoldingTransition(now);
    } else {
      cancelSmartController();
      Serial.println("GRIPSTATE,DONE");
    }
  } else {
    Serial.println("GRIPSTATE,CLOSING");
  }
}

void startTimedRelease(unsigned long now) {
  cancelSmartController();
  resetAllFingerPulseOrigins();
  clearConfirmedSlipLatch();
  gripControllerState = GRIP_RELEASING;
  releaseStartedAt = now;
  lastAnyMotorActiveAt = now;
  lastHeavyMotorActiveAt = now;
  for (uint8_t f = 0; f < FSR_COUNT; ++f) {
    const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
    if (servoIdx < 0) continue;
    setTarget(servoIdx, openingAngleForFinger(f));
    printPosition("ACK", servoIdx);
  }
  Serial.println("GRIPSTATE,RELEASING");
}

void updateSmartGripController(unsigned long now) {
  if (gripControllerState == GRIP_IDLE) {
    if (waitForObjectRemoval) {
      if (!lidarOnline || !lidarValid || lidarDistanceMm > (lidarTriggerMm + LIDAR_REMOVAL_HYST_MM)) {
        waitForObjectRemoval = false;
      }
    }
    if (autoLidarGripEnabled && !autoGripLockedByStop && !waitForObjectRemoval &&
        lidarOnline && lidarValid && lidarDistanceMm <= lidarTriggerMm) {
      gripControllerState = GRIP_DWELL;
      lidarDwellStartedAt = now;
      Serial.println("GRIPSTATE,DWELL");
    }
    return;
  }

  if (gripControllerState == GRIP_DWELL) {
    if (!autoLidarGripEnabled || !lidarOnline || !lidarValid || lidarDistanceMm > lidarTriggerMm) {
      gripControllerState = GRIP_IDLE;
      Serial.println("GRIPSTATE,IDLE");
      return;
    }
    if (now - lidarDwellStartedAt >= lidarDwellMs) {
      startClosingCycle(now);
    }
    return;
  }

  if (gripControllerState == GRIP_RELEASING) {
    if (now - releaseStartedAt >= releaseDurationMs) {
      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
        if (servoIdx >= 0) {
          targets[servoIdx] = DEFAULT_ANGLE;
          writeTargetImmediately(servoIdx);
          printPosition("ACK", servoIdx);
        }
        fingerStrokeMs[f] = 0;
        fingerStalled[f] = false;
        activePullAccumMs[f] = 0;
        fingerMicroPulsing[f] = false;
        fingerRegulating[f] = false;
        fingerReleasingOver[f] = false;
        overReleaseRefFsr[f] = 0;
      }
      resetAllFingerPulseOrigins();
      resetReleasePauseState();
      slipForceBoost = 0;
      boostPendingTighten = false;
      waitForObjectRemoval = true;
      lastAnyMotorActiveAt = now;
      lastHeavyMotorActiveAt = now;
      gripControllerState = GRIP_IDLE;
      Serial.println("GRIPSTATE,RELEASED");
    }
    return;
  }

  if (gripControllerState == GRIP_CLOSING) {
    bool hasContact[FSR_COUNT] = {false, false, false};
    bool anyContact = false;
    bool allEnabledContact = true;
    bool anyEnabledOverPressed = false;
    bool allEnabledStalled = true;
    uint8_t enabledFsrCount = 0;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0 || !fsrEnabled[f]) continue;
      ++enabledFsrCount;
      if (!fingerStalled[f]) allEnabledStalled = false;
      hasContact[f] = (fsrState[f] != FSR_SENSOR_ERROR && fsrNet[f] >= fsrContactThreshold[f]);
      if (hasContact[f]) {
        anyContact = true;
        if (fsrNet[f] >= fsrContactThreshold[f] + 40) {
          anyEnabledOverPressed = true;
        }
      } else {
        allEnabledContact = false;
      }
    }

    if (enabledFsrCount == 0) {
      bool allDisabledStalled = true;
      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
        if (servoIdx >= 0 && !fingerStalled[f]) {
          allDisabledStalled = false;
          break;
        }
      }
      if (allDisabledStalled) {
        stopAllFingerPostContact(now);
        cancelSmartController();
        Serial.println("GRIPSTATE,STALL");
        return;
      }
      if (now - autoGripStartedAt >= autoGripTimeoutMs) {
        stopAllFingerPostContact(now);
        cancelSmartController();
        Serial.println("GRIPSTATE,DONE");
        return;
      }
      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
        if (servoIdx < 0 || fingerStalled[f]) continue;
        const int cmd = closingAngleForFinger(f);
        if (targets[servoIdx] != cmd) {
          setTarget(servoIdx, cmd);
          printPosition("ACK", servoIdx);
        }
      }
      return;
    }

    if (allEnabledStalled && !anyContact) {
      stopAllFingerPostContact(now);
      cancelSmartController();
      Serial.println("GRIPSTATE,STALL");
      return;
    }

    if (anyContact && firstContactAt == 0) {
      firstContactAt = now;
    }
    const bool pauseFollowAtContact =
        allEnabledContact ||
        anyEnabledOverPressed ||
        (anyContact && firstContactAt != 0 && (now - firstContactAt >= 350UL));

    if (slipDetectionEnabled) {
      if (now - autoGripStartedAt >= autoGripTimeoutMs) {
        stopAllFingerPostContact(now);
        if (!anyContact) {
          cancelSmartController();
          Serial.println("GRIPSTATE,TIMEOUT");
          return;
        }
        for (uint8_t f = 0; f < FSR_COUNT; ++f) {
          fingerParticipating[f] = fsrEnabled[f] ? hasContact[f] : true;
          fingerAtTarget[f] = true;
          fingerEqualizePaused[f] = false;
          fingerRegulating[f] = false;
          gripHoldBaseTarget[f] = fsrContactThreshold[f];
        }
        finalizeGripHoldingTransition(now);
        return;
      }

      if (anyContact && !allEnabledContact && firstContactAt != 0 &&
          (now - firstContactAt >= CONTACT_CATCHUP_MAX_MS)) {
        for (uint8_t f = 0; f < FSR_COUNT; ++f) {
          const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
          if (servoIdx >= 0) {
            stopFingerPostContact(f, servoIdx, now);
          }
          if (!fsrEnabled[f]) {
            fingerParticipating[f] = true;
          } else if (hasContact[f]) {
            fingerParticipating[f] = true;
            fingerAtTarget[f] = true;
          } else {
            fingerParticipating[f] = false;
            fingerAtTarget[f] = true;
            if (!fingerStalled[f]) {
              fingerStalled[f] = true;
              Serial.print("STALL,");
              Serial.print(f);
              Serial.print(',');
              Serial.println(fsrNet[f]);
            }
          }
          fingerEqualizePaused[f] = false;
          fingerRegulating[f] = false;
          gripHoldBaseTarget[f] = fsrContactThreshold[f];
        }
        finalizeGripHoldingTransition(now);
        return;
      }

      bool allEnabledReached = true;
      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        if (!fsrEnabled[f]) continue;
        const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
        if (servoIdx < 0) continue;
        if (fingerStalled[f]) {
          fingerAtTarget[f] = true;
          stopFingerPostContact(f, servoIdx, now);
          continue;
        }
        const uint16_t contactResume = (fsrContactThreshold[f] > FSR_HYSTERESIS)
                                           ? (fsrContactThreshold[f] - FSR_HYSTERESIS)
                                           : (fsrContactThreshold[f] / 2);
        const bool stoppedAtLimit = hasContact[f] ||
                                    (fsrState[f] == FSR_HIGH_PRESSURE) ||
                                    (fsrState[f] == FSR_SENSOR_ERROR);
        if (stoppedAtLimit) {
          if (!fingerAtTarget[f] || targets[servoIdx] != DEFAULT_ANGLE) {
            fingerAtTarget[f] = true;
            stopFingerPostContact(f, servoIdx, now);
            Serial.print("GRIPSTOP,");
            Serial.print(f);
            Serial.print(',');
            Serial.println(fsrNet[f]);
          }
        } else if (!fingerAtTarget[f] || fsrNet[f] <= contactResume) {
          fingerAtTarget[f] = false;
          allEnabledReached = false;
          driveFingerTowardContact(f, servoIdx, approachContactAngleForFinger(f), false, now);
        }
      }

      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        if (fsrEnabled[f]) continue;
        const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
        if (servoIdx < 0) continue;
        if (pauseFollowAtContact || allEnabledReached || fingerStalled[f]) {
          stopFingerPostContact(f, servoIdx, now);
        } else {
          const int followCmd = anyContact
                                    ? (fingerInvertClose[f] ? (DEFAULT_ANGLE - 24) : (DEFAULT_ANGLE + 24))
                                    : closingAngleForFinger(f);
          if (targets[servoIdx] != followCmd) {
            setTarget(servoIdx, followCmd);
            printPosition("ACK", servoIdx);
          }
        }
      }

      if (allEnabledContact || allEnabledReached) {
        stopAllFingerPostContact(now);
        bool anyHeld = false;
        for (uint8_t f = 0; f < FSR_COUNT; ++f) {
          if (fsrEnabled[f] &&
              (hasContact[f] ||
               (fingerAtTarget[f] && !fingerStalled[f] && fsrState[f] != FSR_SENSOR_ERROR))) {
            anyHeld = true;
            break;
          }
        }
        if (!anyHeld) {
          cancelSmartController();
          Serial.println("GRIPSTATE,STALL");
          return;
        }
        for (uint8_t f = 0; f < FSR_COUNT; ++f) {
          const bool held = hasContact[f] ||
                            (fingerAtTarget[f] && !fingerStalled[f] && fsrState[f] != FSR_SENSOR_ERROR);
          fingerParticipating[f] = fsrEnabled[f] ? held : true;
          fingerAtTarget[f] = true;
          fingerEqualizePaused[f] = false;
          fingerRegulating[f] = false;
          gripHoldBaseTarget[f] = fsrContactThreshold[f];
        }
        finalizeGripHoldingTransition(now);
      }
      return;
    }

    // Slip Detection OFF: close via 2-stage equalized grip (Stage 2 uses calm micro-pulses).
    if (now - autoGripStartedAt >= autoGripTimeoutMs) {
      stopAllFingerPostContact(now);
      if (!anyContact) {
        cancelSmartController();
        Serial.println("GRIPSTATE,TIMEOUT");
        return;
      }
      if (forceHoldEnabled && enabledFsrCount > 0) {
        enterForceHoldFromStage2(now, hasContact, false);
        return;
      }
      cancelSmartController();
      Serial.println("GRIPSTATE,DONE");
      return;
    }

    if (closingContactStage) {
      if (allEnabledContact) {
        closingContactStage = false;
        resetAllFingerPulseOrigins();
      } else if (anyContact && firstContactAt != 0 &&
                 (now - firstContactAt >= CONTACT_CATCHUP_MAX_MS)) {
        closingContactStage = false;
        resetAllFingerPulseOrigins();
        for (uint8_t f = 0; f < FSR_COUNT; ++f) {
          const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
          if (!fsrEnabled[f]) {
            fingerParticipating[f] = true;
            if (servoIdx >= 0) stopFingerPostContact(f, servoIdx, now);
          } else if (hasContact[f]) {
            fingerParticipating[f] = true;
          } else {
            fingerParticipating[f] = false;
            fingerAtTarget[f] = true;
            if (servoIdx >= 0) stopFingerPostContact(f, servoIdx, now);
            if (!fingerStalled[f]) {
              fingerStalled[f] = true;
              Serial.print("STALL,");
              Serial.print(f);
              Serial.print(',');
              Serial.println(fsrNet[f]);
            }
          }
        }
      }
    }

    if (closingContactStage) {
      // Stage 1: Bring enabled fingers to Contact Thr while disabled fingers follow smoothly.
      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
        if (servoIdx < 0) continue;
        if (!fsrEnabled[f]) {
          if (pauseFollowAtContact || fingerStalled[f]) {
            stopFingerPostContact(f, servoIdx, now);
          } else {
            const int cmd = closingAngleForFinger(f);
            if (targets[servoIdx] != cmd) {
              setTarget(servoIdx, cmd);
              printPosition("ACK", servoIdx);
            }
          }
          continue;
        }
        if (fingerStalled[f]) {
          stopFingerPostContact(f, servoIdx, now);
          continue;
        }
        const uint16_t contactResume = (fsrContactThreshold[f] > FSR_HYSTERESIS)
                                           ? (fsrContactThreshold[f] - FSR_HYSTERESIS)
                                           : (fsrContactThreshold[f] / 2);
        if (hasContact[f] || fsrState[f] == FSR_HIGH_PRESSURE || fsrState[f] == FSR_SENSOR_ERROR) {
          stopFingerPostContact(f, servoIdx, now);
        } else if (fingerMicroPulsing[f] || targets[servoIdx] != DEFAULT_ANGLE ||
                   fsrNet[f] <= contactResume) {
          driveFingerTowardContact(f, servoIdx, closingAngleForFinger(f), false, now);
        }
      }
      return;
    }

    // Stage 2: Tighten enabled participating fingers evenly via calm micro-pulses up to Grip Stop Thr.
    bool allDone = true;
    uint16_t minActiveForce = 0xFFFF;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f] || !fingerParticipating[f]) continue;
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;
      const uint16_t refForce = activeTargetForceForFinger(f);
      const bool reached = (fsrNet[f] >= refForce) ||
                           (fsrState[f] == FSR_HIGH_PRESSURE) ||
                           (fsrState[f] == FSR_SENSOR_ERROR);
      if (reached) {
        if (!fingerAtTarget[f] || fingerMicroPulsing[f] || targets[servoIdx] != DEFAULT_ANGLE) {
          fingerAtTarget[f] = true;
          fingerEqualizePaused[f] = false;
          stopFingerPostContact(f, servoIdx, now);
          Serial.print("GRIPSTOP,");
          Serial.print(f);
          Serial.print(',');
          Serial.println(fsrNet[f]);
        }
      } else if (fingerStalled[f]) {
        fingerAtTarget[f] = true;
        fingerEqualizePaused[f] = false;
        stopFingerPostContact(f, servoIdx, now);
      } else if (!fingerAtTarget[f] && fsrNet[f] < minActiveForce) {
        minActiveForce = fsrNet[f];
      }
    }

    int sumStage2Offset = 0;
    uint8_t stage2MovingCount = 0;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f] || !fingerParticipating[f] || fingerAtTarget[f]) continue;
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;
      allDone = false;
      const uint16_t refForce = activeTargetForceForFinger(f);
      const int32_t lead = (minActiveForce == 0xFFFF)
                               ? 0
                               : ((int32_t)fsrNet[f] - (int32_t)minActiveForce);
      if (lead >= CLOSING_EQUALIZE_BAND_ADC) {
        fingerEqualizePaused[f] = true;
      } else if (lead <= CLOSING_EQUALIZE_RESUME_ADC) {
        fingerEqualizePaused[f] = false;
      }

      if (fingerEqualizePaused[f]) {
        stopFingerPostContact(f, servoIdx, now);
      } else {
        int32_t effError = (int32_t)refForce - (int32_t)fsrNet[f] - (lead / 2);
        if (effError < 1) effError = 1;
        const int cmd = calmSlipClosingAngleForFinger(f, effError, refForce);
        applyPostContactMicroPulse(f, servoIdx, cmd, now);
        sumStage2Offset += abs(cmd - DEFAULT_ANGLE);
        ++stage2MovingCount;
      }
    }

    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (fsrEnabled[f]) continue;
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;
      if (!allDone && stage2MovingCount > 0 && !fingerStalled[f]) {
        const int avgOff = sumStage2Offset / (int)stage2MovingCount;
        const int followCmd = fingerInvertClose[f]
                                  ? (DEFAULT_ANGLE - avgOff)
                                  : (DEFAULT_ANGLE + avgOff);
        applyPostContactMicroPulse(f, servoIdx, followCmd, now);
      } else {
        stopFingerPostContact(f, servoIdx, now);
      }
    }

    if (allDone) {
      stopAllFingerPostContact(now);
      if (!anyContact) {
        cancelSmartController();
        Serial.println("GRIPSTATE,STALL");
      } else if (forceHoldEnabled && enabledFsrCount > 0) {
        enterForceHoldFromStage2(now, hasContact, true);
      } else {
        cancelSmartController();
        Serial.println("GRIPSTATE,DONE");
      }
    }
    return;
  }

  if (gripControllerState == GRIP_HOLDING) {
    if (!slipDetectionEnabled && !forceHoldEnabled) {
      stopAllFingerPostContact(now);
      cancelSmartController();
      Serial.println("GRIPSTATE,DONE");
      return;
    }

    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f]) continue;
      if (fsrState[f] != FSR_SENSOR_ERROR) {
        fingerParticipating[f] = true;
      }
      if (fingerStrokeMs[f] < MAX_FINGER_STROKE_MS) {
        fingerStalled[f] = false;
      }
    }

    // Outer Slip Integrator driven by sensor-fused SlipState (Optical + LiDAR + FSR-armed).
    if (slipDetectionEnabled) {
      const bool triggerBoostNow = slipFreshlyConfirmed;
      slipFreshlyConfirmed = false;
      // Step-wise boost: wait the configured interval AND until the previous step has been
      // reached by the fingers, so continued optical motion during tightening does not stack steps.
      // Severe slips (>= 2x threshold) skip the wait for the previous step.
      const bool severeSlipNow = (slipSeverityMaxMult > 1) && (slipSeverityPeak >= 2.0f);
      const bool previousStepPending =
          !severeSlipNow && boostPendingTighten && lastSlipBoostAt != 0 &&
          (now - lastSlipBoostAt < SLIP_BOOST_PENDING_TIMEOUT_MS);
      // Each new step needs fresh optical data: Mag is frozen during finger pulses, so a
      // stale high value must not trigger repeated boosts.
      const bool freshEvidence =
          (lastSlipBoostAt == 0) || (optSampleSeq - slipBoostSampleSeq >= SLIP_MIN_FRESH_SAMPLES);
      if (triggerBoostNow && !previousStepPending && freshEvidence &&
          (lastSlipBoostAt == 0 || (now - lastSlipBoostAt >= slipBoostIntervalMs))) {
        uint16_t maxPossibleBoost = 0;
        for (uint8_t f = 0; f < FSR_COUNT; ++f) {
          if (!fsrEnabled[f] || !fingerParticipating[f]) continue;
          if (fsrMaxThreshold[f] > gripHoldBaseTarget[f]) {
            const uint16_t span = fsrMaxThreshold[f] - gripHoldBaseTarget[f];
            if (span > maxPossibleBoost) maxPossibleBoost = span;
          }
        }
        if (slipMaxTotalBoost > 0 && maxPossibleBoost > slipMaxTotalBoost) {
          maxPossibleBoost = slipMaxTotalBoost;
        }
        // Step size = base step x severity (Mag / threshold) x repeat escalation.
        float severityMult = 1.0f;
        if (slipSeverityMaxMult > 1) {
          severityMult = slipSeverityPeak;
          if (severityMult < 1.0f) severityMult = 1.0f;
          if (severityMult > (float)slipSeverityMaxMult) severityMult = (float)slipSeverityMaxMult;
        }
        if (lastSlipBoostAt != 0 && (now - lastSlipBoostAt <= SLIP_REPEAT_WINDOW_MS)) {
          if (slipStreak < SLIP_REPEAT_MAX_STREAK) ++slipStreak;
        } else {
          slipStreak = 1;
        }
        const float repeatMult =
            1.0f + ((float)slipRepeatBonusPct / 100.0f) * (float)(slipStreak - 1);
        const uint32_t stepNow =
            (uint32_t)lroundf((float)slipBoostStep * severityMult * repeatMult);
        if (severityMult >= 2.0f) {
          slipUrgentUntil = now + SLIP_URGENT_HOLD_MS;
        }
        slipSeverityPeak = 0.0f;
        slipBoostSampleSeq = optSampleSeq;
        // Slip after we already lowered the force => that level was too low; keep this one.
        if (decayRelockMoveDeg > 0 && lastBoostDecayAt != 0 &&
            (lastSlipBoostAt == 0 || lastBoostDecayAt > lastSlipBoostAt)) {
          setDecayLocked(true);
        }
        uint32_t nextBoost = (uint32_t)slipForceBoost + stepNow;
        if (nextBoost > maxPossibleBoost) nextBoost = maxPossibleBoost;
        const char* src = (latchedSlipOptActive && latchedSlipLidarActive)
                              ? "BOTH"
                              : (latchedSlipLidarActive ? "LIDAR" : "OPT");
        lastSlipBoostAt = now;
        optCreepX = 0.0f;
        optCreepY = 0.0f;
        resetLidarSlipWindow();
        resetSlipEvidenceWindow();
        if (lidarValid) gripHoldLidarMm = lidarDistanceMm;
        if (latchedSlipLidarActive) {
          lastLidarSlipAt = now;
          lidarState = LIDAR_SLIP;
        }
        if (nextBoost > slipForceBoost) {
          slipForceBoost = (uint16_t)nextBoost;
          boostPendingTighten = true;
          lastTightenAt = now;
          resetHoldBlockedState();
          resetReleasePauseState();
          for (uint8_t f = 0; f < FSR_COUNT; ++f) {
            if (fingerStrokeMs[f] < MAX_FINGER_STROKE_MS) {
              fingerStalled[f] = false;
            }
            fingerReleasingOver[f] = false;
          }
        }
        Serial.print("SLIP,");
        Serial.print(src);
        Serial.print(',');
        Serial.println(slipForceBoost);
      }

      // Resume paused wrist/arm motion once the grip reached the boosted force and stayed slip-free.
      if (armPausedBySlip) {
        const bool gripSettled = !boostPendingTighten &&
                                 (lastSlipSeenAt == 0 || now - lastSlipSeenAt >= armPauseResumeMs);
        if (gripSettled || (now - armPauseStartedAt >= ARM_PAUSE_MAX_MS)) {
          setArmPausedBySlip(false, now);
        }
      }

      // Boost decay back toward the base target when no slip has been seen for a while.
      // The slip-free wait starts at the latest of: last slip seen, last boost, and the moment
      // the fingers actually reached the boosted force (tightening can take a while).
      unsigned long quietSince =
          (lastSlipSeenAt > lastSlipBoostAt) ? lastSlipSeenAt : lastSlipBoostAt;
      if (boostReachedAt > quietSince) quietSince = boostReachedAt;
      // Never loosen while the wrist/arm is moving; the wait restarts when motion stops.
      if (lastArmServoMoveAt > quietSince) quietSince = lastArmServoMoveAt;
      checkDecayUnlockByOrientation();
      if (slipDecayStep > 0 && slipForceBoost > 0 && !boostPendingTighten && !decayLocked &&
          (quietSince == 0 || now - quietSince >= slipDecayDelayMs) &&
          (lastBoostDecayAt == 0 || lastBoostDecayAt < quietSince ||
           now - lastBoostDecayAt >= slipDecayIntervalMs)) {
        slipForceBoost = (slipForceBoost > slipDecayStep)
                             ? (uint16_t)(slipForceBoost - slipDecayStep)
                             : 0;
        lastBoostDecayAt = now;
        for (uint8_t f = 0; f < FSR_COUNT; ++f) {
          fingerReleaseStalled[f] = false;
        }
        Serial.print("BOOSTDECAY,");
        Serial.println(slipForceBoost);
      }
    } else {
      boostPendingTighten = false;
      slipFreshlyConfirmed = false;
    }

    const bool slipLockout =
        ((slipState == SLIP_SUSPECTED) && (slipConfidence >= 55)) ||
        (slipState == SLIP_CORROBORATED) ||
        (slipState == SLIP_OPTICAL_CONFIRMED) ||
        (slipState == SLIP_LIDAR_CONFIRMED) ||
        boostPendingTighten ||
        (lastSlipBoostAt != 0 && (now - lastSlipBoostAt < POST_SLIP_RELEASE_LOCKOUT_MS));

    // Inner Two-Way Force Loop: runs when (forceHoldEnabled || boostPendingTighten) with
    // asymmetric hysteresis (tighten below target; gentle micro-release well above target when !slipLockout).
    uint8_t enabledPartCount = 0;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f] || !fingerParticipating[f]) {
        fingerRegulating[f] = false;
        fingerReleasingOver[f] = false;
        activeReleaseAccumMs[f] = 0;
        continue;
      }
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) {
        fingerRegulating[f] = false;
        fingerReleasingOver[f] = false;
        activeReleaseAccumMs[f] = 0;
        continue;
      }
      ++enabledPartCount;
      const uint16_t refForce = activeTargetForceForFinger(f);
      const int32_t tol = (int32_t)forceHoldDeadband;
      int32_t innerMargin = tol / 4;
      if (innerMargin < 4) innerMargin = 4;
      if (innerMargin > 12) innerMargin = 12;

      const int32_t net = (int32_t)fsrNet[f];
      const int32_t lowAccept = (int32_t)refForce - tol;
      const int32_t lowStop = boostPendingTighten
                                  ? ((int32_t)refForce - innerMargin)
                                  : (lowAccept + innerMargin);
      const int32_t highAccept = (int32_t)refForce + tol;
      const int32_t highStop = highAccept - innerMargin;
      int32_t safeFloor = (int32_t)fsrContactThreshold[f] - tol + innerMargin;
      if (safeFloor < 20) safeFloor = 20;
      if (safeFloor > (int32_t)refForce) safeFloor = (int32_t)refForce;

      if (net >= lowStop ||
          fsrState[f] == FSR_HIGH_PRESSURE ||
          fsrState[f] == FSR_SENSOR_ERROR ||
          fingerStalled[f] ||
          fingerHoldBlockedPause[f] ||
          (!forceHoldEnabled && !boostPendingTighten)) {
        fingerRegulating[f] = false;
      } else if (!fingerRegulating[f] &&
                 ((boostPendingTighten && net < lowStop) ||
                  (forceHoldEnabled && net < lowAccept))) {
        if (boostPendingTighten ||
            fsrNet[f] < 12 ||
            lastRegReleaseAt[f] == 0 ||
            (now - lastRegReleaseAt[f] >= REG_DIRECTION_REVERSE_COOLDOWN_MS)) {
          fingerRegulating[f] = true;
        }
      }

      if (!forceHoldEnabled ||
          slipLockout ||
          fingerRegulating[f] ||
          fsrState[f] == FSR_SENSOR_ERROR ||
          fingerReleaseStalled[f] ||
          net <= highStop ||
          net <= safeFloor) {
        fingerReleasingOver[f] = false;
        activeReleaseAccumMs[f] = 0;
      } else if (!fingerReleasingOver[f] &&
                 net > highAccept &&
                 net > safeFloor) {
        if (lastRegTightenAt[f] == 0 ||
            (now - lastRegTightenAt[f] >= REG_DIRECTION_REVERSE_COOLDOWN_MS)) {
          fingerReleasingOver[f] = true;
          overReleaseRefFsr[f] = fsrNet[f];
          activeReleaseAccumMs[f] = 0;
        }
      }

      if (fingerRegulating[f]) {
        lastRegTightenAt[f] = now;
      }
      if (fingerReleasingOver[f]) {
        lastRegReleaseAt[f] = now;
      }
    }

    bool anyTightening = false;
    int sumHoldOffset = 0;
    uint8_t holdMovingCount = 0;
    int sumReleaseOffset = 0;
    uint8_t releaseMovingCount = 0;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f] || !fingerParticipating[f]) continue;
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;

      fingerEqualizePaused[f] = false;
      if (fingerRegulating[f]) {
        const uint16_t refForce = activeTargetForceForFinger(f);
        int32_t error = (int32_t)refForce - (int32_t)fsrNet[f];
        if (error < 1) error = 1;
        anyTightening = true;
        const int cmd = calmSlipClosingAngleForFinger(f, error, refForce);
        applyPostContactMicroPulse(f, servoIdx, cmd, now);
        sumHoldOffset += abs(cmd - DEFAULT_ANGLE);
        ++holdMovingCount;
        continue;
      }

      if (fingerReleasingOver[f]) {
        const uint16_t refForce = activeTargetForceForFinger(f);
        int32_t overAmount = (int32_t)fsrNet[f] - (int32_t)refForce;
        if (overAmount < 1) overAmount = 1;
        const int openCmd = calmOpeningAngleForFinger(f, overAmount, refForce);
        applyOverTargetReleaseMicroPulse(f, servoIdx, openCmd, now);
        sumReleaseOffset += abs(openCmd - DEFAULT_ANGLE);
        ++releaseMovingCount;
      } else {
        stopFingerPostContact(f, servoIdx, now);
      }
    }

    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (fsrEnabled[f]) continue;
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;
      if (holdMovingCount > 0 && !fingerStalled[f]) {
        anyTightening = true;
        const int avgOff = sumHoldOffset / (int)holdMovingCount;
        const int followCmd = fingerInvertClose[f]
                                  ? (DEFAULT_ANGLE - avgOff)
                                  : (DEFAULT_ANGLE + avgOff);
        applyPostContactMicroPulse(f, servoIdx, followCmd, now);
      } else if (releaseMovingCount > 0 &&
                 enabledPartCount > 0 &&
                 releaseMovingCount == enabledPartCount &&
                 !slipLockout &&
                 !fingerReleaseStalled[f]) {
        const int avgOff = sumReleaseOffset / (int)releaseMovingCount;
        const int followOpenCmd = fingerInvertClose[f]
                                      ? (DEFAULT_ANGLE + avgOff)
                                      : (DEFAULT_ANGLE - avgOff);
        applyOverTargetReleaseMicroPulse(f, servoIdx, followOpenCmd, now);
      } else {
        stopFingerPostContact(f, servoIdx, now);
      }
    }

    if (!anyTightening && boostPendingTighten) {
      boostPendingTighten = false;
      boostReachedAt = now;
    }

    // If all participating enabled fingers stalled with zero contact, abort holding safely.
    uint8_t participatingEnabled = 0;
    bool allParticipatingStalled = true;
    bool anyParticipatingContact = false;
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      if (!fsrEnabled[f] || !fingerParticipating[f]) continue;
      ++participatingEnabled;
      if (!fingerStalled[f]) allParticipatingStalled = false;
      const uint16_t minHoldContact =
          (fsrContactThreshold[f] / 3 > 10) ? (fsrContactThreshold[f] / 3) : 10;
      if (fsrState[f] != FSR_SENSOR_ERROR && fsrNet[f] >= minHoldContact) {
        anyParticipatingContact = true;
      }
    }
    if (participatingEnabled > 0 && allParticipatingStalled && !anyParticipatingContact) {
      stopAllFingerPostContact(now);
      cancelSmartController();
      Serial.println("GRIPSTATE,STALL");
      return;
    }
  }
}

void reportTelemetry(unsigned long now) {
  if (!hostConnected || (now - lastTelemetryReportAt < TELEMETRY_REPORT_MS)) return;
  lastTelemetryReportAt = now;

  Serial.print("FSR,");
  Serial.print(fsrNet[0]);
  Serial.print(',');
  Serial.print(fsrNet[1]);
  Serial.print(',');
  Serial.print(fsrNet[2]);
  Serial.print(',');
  Serial.print(fsrRaw[0]);
  Serial.print(',');
  Serial.print(fsrRaw[1]);
  Serial.print(',');
  Serial.print(fsrRaw[2]);
  Serial.print(',');
  Serial.print(fsrState[0]);
  Serial.print(',');
  Serial.print(fsrState[1]);
  Serial.print(',');
  Serial.println(fsrState[2]);

  Serial.print("OPT,");
  Serial.print(optAccumX);
  Serial.print(',');
  Serial.print(optAccumY);
  Serial.print(',');
  Serial.print(optMag);
  Serial.print(',');
  Serial.print(optTotalX);
  Serial.print(',');
  Serial.print(optTotalY);
  Serial.print(',');
  Serial.print(optState);
  Serial.print(',');
  Serial.println(optSqual);
  optAccumX = 0;
  optAccumY = 0;

  Serial.print("LIDAR,");
  Serial.print(lidarDistanceMm);
  Serial.print(',');
  Serial.print(lidarSignedVelMmS);
  Serial.print(',');
  Serial.print(lidarState);
  Serial.print(',');
  Serial.print(gripControllerState);
  Serial.print(',');
  Serial.println(slipForceBoost);

  Serial.print("SLIP,");
  Serial.print(slipConfidence);
  Serial.print(',');
  Serial.print(slipState);
  Serial.print(',');
  Serial.print(slipOpticalActive ? 1 : 0);
  Serial.print(',');
  Serial.print(slipLidarActive ? 1 : 0);
  Serial.print(',');
  Serial.println(optTrustPct);
}

void updateMotion(unsigned long now) {
  if (now - lastMotionUpdateAt < MOTION_UPDATE_MS) return;
  float dt = (now - lastMotionUpdateAt) / 1000.0f;
  lastMotionUpdateAt = now;
  if (dt > 0.1f) dt = 0.1f;

  for (int index = 0; index < SERVO_COUNT; ++index) {
    const int f = fingerIndexForServo(index);
    if (f >= 0 && fingerMicroPulsing[f]) continue;
    if (!motionProfileEnabled[index]) continue;
    if (!isContinuousServo(index) && !servoPositionValid[index]) continue;
    if (armPausedBySlip && !isContinuousServo(index)) {
      // Slip while moving: brake smoothly and hold here; targets are kept for resuming.
      const float brake = ARM_PAUSE_DECEL_FACTOR * accelerationDegPerSecondSquared[index] * dt;
      float v = currentVelocities[index];
      if (v > brake) v -= brake;
      else if (v < -brake) v += brake;
      else v = 0.0f;
      currentVelocities[index] = v;
      if (v != 0.0f) {
        currentAngles[index] += v * dt;
        writePulseForAngle(index, currentAngles[index]);
        lastArmServoMoveAt = now;
      }
      continue;
    }
    const float delta = targets[index] - currentAngles[index];
    const float distance = fabsf(delta);
    if (!isContinuousServo(index) && servoPositionValid[index] &&
        (distance >= 0.05f || fabsf(currentVelocities[index]) >= 0.2f)) {
      lastArmServoMoveAt = now;
    }
    if (distance < 0.02f && fabsf(currentVelocities[index]) < 0.1f) {
      currentAngles[index] = targets[index];
      currentVelocities[index] = 0;
      if (isContinuousServo(index) && targets[index] == DEFAULT_ANGLE) {
        stopContinuousServo(index);
      }
      continue;
    }

    const float direction = delta >= 0 ? 1.0f : -1.0f;
    float desiredSpeed = direction * (float)maxSpeedDegPerSecond[index];
    if (!isContinuousServo(index)) {
      const float brakingSpeed = sqrtf(
          2.0f * accelerationDegPerSecondSquared[index] * distance);
      desiredSpeed = direction * fminf((float)maxSpeedDegPerSecond[index], brakingSpeed);
    }
    const float maxVelocityChange = accelerationDegPerSecondSquared[index] * dt;
    float velocityChange = desiredSpeed - currentVelocities[index];
    if (velocityChange > maxVelocityChange) velocityChange = maxVelocityChange;
    if (velocityChange < -maxVelocityChange) velocityChange = -maxVelocityChange;
    currentVelocities[index] += velocityChange;

    const float nextAngle = currentAngles[index] + currentVelocities[index] * dt;
    if ((targets[index] - currentAngles[index]) * (targets[index] - nextAngle) <= 0) {
      currentAngles[index] = targets[index];
      currentVelocities[index] = 0;
    } else {
      currentAngles[index] = nextAngle;
    }
    if (isContinuousServo(index) && currentAngles[index] == DEFAULT_ANGLE) {
      stopContinuousServo(index);
    } else {
      writePulseForAngle(index, currentAngles[index]);
    }
  }
}

void stopAllContinuousServos() {
  for (int i = 0; i < SERVO_COUNT; ++i) {
    if (!isContinuousServo(i)) continue;
    targets[i] = DEFAULT_ANGLE;
    currentAngles[i] = DEFAULT_ANGLE;
    currentVelocities[i] = 0;
    stopContinuousServo(i);
  }
}

void centerAll() {
  cancelSmartController();
  for (int i = 0; i < SERVO_COUNT; ++i) {
    targets[i] = DEFAULT_ANGLE;
    currentAngles[i] = DEFAULT_ANGLE;
    currentVelocities[i] = 0;
    if (isContinuousServo(i)) {
      stopContinuousServo(i);
    } else {
      servoPositionValid[i] = true;
      writePulseForAngle(i, DEFAULT_ANGLE);
    }
  }
}

void handleCalibration(char* command) {
  char* fields[4] = {nullptr, nullptr, nullptr, nullptr};
  fields[0] = command;
  for (int i = 1; i < 4; ++i) {
    char* comma = strchr(fields[i - 1], ',');
    if (!comma) {
      Serial.println("ERR,BAD_CAL_FORMAT");
      return;
    }
    *comma = '\0';
    fields[i] = comma + 1;
  }
  long channel = 0, minUs = 0, centerUs = 0, maxUs = 0;
  if (!parseNumber(fields[0], channel) || !parseNumber(fields[1], minUs) ||
      !parseNumber(fields[2], centerUs) || !parseNumber(fields[3], maxUs)) {
    Serial.println("ERR,BAD_CAL_NUMBER");
    return;
  }
  const int index = findServoIndex(channel);
  if (index < 0 || minUs < PULSE_MIN_ALLOWED_US || minUs > PULSE_MAX_ALLOWED_US ||
      centerUs < PULSE_MIN_ALLOWED_US || centerUs > PULSE_MAX_ALLOWED_US ||
      maxUs < PULSE_MIN_ALLOWED_US || maxUs > PULSE_MAX_ALLOWED_US ||
      !(minUs < centerUs && centerUs < maxUs)) {
    Serial.println("ERR,BAD_CAL_RANGE");
    return;
  }
  servoConfig[index] = {(uint16_t)minUs, (uint16_t)centerUs, (uint16_t)maxUs};
  lastPulseUs[index] = PULSE_UNSET;
  if ((!isContinuousServo(index) && servoPositionValid[index]) ||
      (isContinuousServo(index) && targets[index] != DEFAULT_ANGLE)) {
    writePulseForAngle(index, currentAngles[index]);
  }
  Serial.print("ACKCAL,");
  Serial.print(channel);
  Serial.print(',');
  Serial.print(minUs);
  Serial.print(',');
  Serial.print(centerUs);
  Serial.print(',');
  Serial.println(maxUs);
}

void handleFsrCalibration(char* command) {
  char* fields[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  fields[0] = command;
  uint8_t fieldCount = 1;
  for (uint8_t i = 1; i < 6; ++i) {
    char* comma = strchr(fields[i - 1], ',');
    if (!comma) break;
    *comma = '\0';
    fields[i] = comma + 1;
    ++fieldCount;
  }
  if (fieldCount < 5) {
    Serial.println("ERR,BAD_FSRCAL_FORMAT");
    return;
  }
  long finger = 0, contact = 0, grip = 0, maxThr = 0, invert = 0, enabled = 1;
  if (!parseNumber(fields[0], finger) || !parseNumber(fields[1], contact) ||
      !parseNumber(fields[2], grip) || !parseNumber(fields[3], maxThr) ||
      !parseNumber(fields[4], invert) ||
      (fieldCount >= 6 && !parseNumber(fields[5], enabled))) {
    Serial.println("ERR,BAD_FSRCAL_NUMBER");
    return;
  }
  if (finger < 0 || finger >= FSR_COUNT ||
      contact < FSR_MIN_THR || maxThr > FSR_MAX_THR ||
      !(contact < grip && grip < maxThr) ||
      (invert != 0 && invert != 1) ||
      (enabled != 0 && enabled != 1)) {
    Serial.println("ERR,BAD_FSRCAL_RANGE");
    return;
  }
  resetHoldBlockedState();
  resetReleasePauseState();
  fsrContactThreshold[finger] = (uint16_t)contact;
  fsrGripThreshold[finger] = (uint16_t)grip;
  gripHoldBaseTarget[finger] = closingTargetForceForFinger((uint8_t)finger);
  fsrMaxThreshold[finger] = (uint16_t)maxThr;
  fingerInvertClose[finger] = (invert == 1);
  fsrEnabled[finger] = (enabled == 1);
  if (!fsrEnabled[finger]) {
    fsrRaw[finger] = 0;
    fsrFiltered[finger] = 0.0f;
    fsrInitialized[finger] = false;
    fsrNet[finger] = 0;
    fsrState[finger] = FSR_DISABLED;
    fingerMicroPulsing[finger] = false;
    fingerMicroPulsePwmOn[finger] = false;
    fingerPulseOrigin[finger] = 0;
    fingerPulseDir[finger] = 0;
    fingerPulseAcked[finger] = false;
    fingerRegulating[finger] = false;
    activePullAccumMs[finger] = 0;
    fingerReleasingOver[finger] = false;
    overReleaseRefFsr[finger] = 0;
    lastRegTightenAt[finger] = 0;
    lastRegReleaseAt[finger] = 0;
  } else {
    updateFsrState((uint8_t)finger);
  }
  Serial.print("ACKFSRCAL,");
  Serial.print(finger);
  Serial.print(',');
  Serial.print(fsrContactThreshold[finger]);
  Serial.print(',');
  Serial.print(fsrGripThreshold[finger]);
  Serial.print(',');
  Serial.print(fsrMaxThreshold[finger]);
  Serial.print(',');
  Serial.print(fingerInvertClose[finger] ? 1 : 0);
  Serial.print(',');
  Serial.println(fsrEnabled[finger] ? 1 : 0);
}

void handleLoopCalibration(char* command) {
  char* fields[10] = {
      nullptr, nullptr, nullptr, nullptr, nullptr,
      nullptr, nullptr, nullptr, nullptr, nullptr};
  fields[0] = command;
  uint8_t fieldCount = 1;
  for (uint8_t i = 1; i < 10; ++i) {
    char* comma = strchr(fields[i - 1], ',');
    if (!comma) break;
    *comma = '\0';
    fields[i] = comma + 1;
    ++fieldCount;
  }
  if (fieldCount < 6) {
    Serial.println("ERR,BAD_LOOPCAL_FORMAT");
    return;
  }
  long trig = 0, dwell = 0, vel = 0, relMs = 0, boost = 0, deadband = 0;
  long gripTimeout = autoGripTimeoutMs;
  long slipSpeed = slipTightenSpeedPct;
  long slipConfirm = slipConfirmMs;
  long palmZone = palmZoneMaxMm;
  if (!parseNumber(fields[0], trig) || !parseNumber(fields[1], dwell) ||
      !parseNumber(fields[2], vel) || !parseNumber(fields[3], relMs) ||
      !parseNumber(fields[4], boost) || !parseNumber(fields[5], deadband) ||
      (fieldCount >= 7 && !parseNumber(fields[6], gripTimeout)) ||
      (fieldCount >= 8 && !parseNumber(fields[7], slipSpeed)) ||
      (fieldCount >= 9 && !parseNumber(fields[8], slipConfirm)) ||
      (fieldCount >= 10 && !parseNumber(fields[9], palmZone))) {
    Serial.println("ERR,BAD_LOOPCAL_NUMBER");
    return;
  }
  if (trig < 15 || trig > 500 || dwell < 100 || dwell > 2000 ||
      vel < 10 || vel > 500 || relMs < 200 || relMs > 5000 ||
      boost < MIN_SLIP_BOOST_STEP_ADC || boost > 500 || deadband < 10 || deadband > 300 ||
      gripTimeout < MIN_AUTO_GRIP_TIMEOUT_MS || gripTimeout > MAX_AUTO_GRIP_TIMEOUT_MS ||
      slipSpeed < MIN_SLIP_TIGHTEN_SPEED_PCT || slipSpeed > MAX_SLIP_TIGHTEN_SPEED_PCT ||
      slipConfirm < MIN_SLIP_CONFIRM_MS || slipConfirm > MAX_SLIP_CONFIRM_MS ||
      palmZone < MIN_PALM_ZONE_MAX_MM || palmZone > MAX_PALM_ZONE_MAX_MM) {
    Serial.println("ERR,BAD_LOOPCAL_RANGE");
    return;
  }
  lidarTriggerMm = (uint16_t)trig;
  lidarDwellMs = (uint16_t)dwell;
  lidarSlipVelocityThr = (uint16_t)vel;
  releaseDurationMs = (uint16_t)relMs;
  slipBoostStep = (uint16_t)boost;
  forceHoldDeadband = (uint16_t)deadband;
  autoGripTimeoutMs = (uint16_t)gripTimeout;
  slipTightenSpeedPct = (uint8_t)slipSpeed;
  slipConfirmMs = (uint16_t)slipConfirm;
  palmZoneMaxMm = (uint16_t)palmZone;
  resetHoldBlockedState();
  resetReleasePauseState();
  Serial.print("ACKLOOPCAL,");
  Serial.print(lidarTriggerMm);
  Serial.print(',');
  Serial.print(lidarDwellMs);
  Serial.print(',');
  Serial.print(lidarSlipVelocityThr);
  Serial.print(',');
  Serial.print(releaseDurationMs);
  Serial.print(',');
  Serial.print(slipBoostStep);
  Serial.print(',');
  Serial.print(forceHoldDeadband);
  Serial.print(',');
  Serial.print(autoGripTimeoutMs);
  Serial.print(',');
  Serial.print(slipTightenSpeedPct);
  Serial.print(',');
  Serial.print(slipConfirmMs);
  Serial.print(',');
  Serial.println(palmZoneMaxMm);
}

void handleSlipCalibration(char* command) {
  char* fields[5] = {command, nullptr, nullptr, nullptr, nullptr};
  uint8_t fieldCount = 1;
  for (uint8_t i = 1; i < 5; ++i) {
    char* comma = strchr(fields[i - 1], ',');
    if (!comma) break;
    *comma = '\0';
    fields[i] = comma + 1;
    ++fieldCount;
  }
  if (fieldCount < 4) {
    Serial.println("ERR,BAD_SLIPCAL_FORMAT");
    return;
  }
  long mode = 0, hits = 0, windowMs = 0, lidarEnable = 0;
  long minOptTrust = (long)optMinTrustPct;
  if (!parseNumber(fields[0], mode) || !parseNumber(fields[1], hits) ||
      !parseNumber(fields[2], windowMs) || !parseNumber(fields[3], lidarEnable) ||
      (fieldCount >= 5 && !parseNumber(fields[4], minOptTrust)) ||
      mode < SLIP_EVIDENCE_COMBINED || mode > SLIP_EVIDENCE_DURATION ||
      hits < MIN_SLIP_REQUIRED_HITS || hits > MAX_SLIP_REQUIRED_HITS ||
      windowMs < MIN_SLIP_EVIDENCE_WINDOW_MS || windowMs > MAX_SLIP_EVIDENCE_WINDOW_MS ||
      (lidarEnable != 0 && lidarEnable != 1) ||
      minOptTrust < MIN_OPT_MIN_TRUST_PCT || minOptTrust > MAX_OPT_MIN_TRUST_PCT) {
    Serial.println("ERR,BAD_SLIPCAL");
    return;
  }
  slipEvidenceMode = (uint8_t)mode;
  slipRequiredHits = (uint8_t)hits;
  slipEvidenceWindowMs = (uint16_t)windowMs;
  lidarSlipEnabled = (lidarEnable == 1);
  if (fieldCount >= 5) {
    optMinTrustPct = (uint8_t)minOptTrust;
  }
  resetSlipEvidenceWindow();
  computeFsrOpticalTrust();
  Serial.print("ACKSLIPCAL,");
  Serial.print(slipEvidenceMode);
  Serial.print(',');
  Serial.print(slipRequiredHits);
  Serial.print(',');
  Serial.print(slipEvidenceWindowMs);
  Serial.print(',');
  Serial.print(lidarSlipEnabled ? 1 : 0);
  Serial.print(',');
  Serial.println(optMinTrustPct);
}

void handleGripCommand(const char* action) {
  if (strcmp(action, "START") == 0) {
    startClosingCycle(millis());
    return;
  }
  if (strcmp(action, "ARM") == 0) {
    const unsigned long now = millis();
    stopAllContinuousServosWithAck(now);
    if (!tryArmHoldingFromCurrentContact(now, true)) {
      cancelSmartController();
      Serial.println("GRIPSTATE,NO_CONTACT");
    }
    return;
  }
  if (strcmp(action, "RELEASE_HOLD") == 0) {
    const unsigned long now = millis();
    stopAllContinuousServosWithAck(now);
    if (!tryArmHoldingFromCurrentContact(now, false)) {
      cancelSmartController();
      Serial.println("GRIPSTATE,STOPPED");
    }
    return;
  }
  if (strcmp(action, "RELEASE") == 0) {
    startTimedRelease(millis());
    return;
  }
  if (strcmp(action, "CLOSE_HOLD") == 0) {
    cancelSmartController();
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;
      setTarget(servoIdx, closingAngleForFinger(f));
      printPosition("ACK", servoIdx);
    }
    Serial.println("GRIPSTATE,CLOSE_HOLD");
    return;
  }
  if (strcmp(action, "OPEN_HOLD") == 0) {
    cancelSmartController();
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx < 0) continue;
      setTarget(servoIdx, openingAngleForFinger(f));
      printPosition("ACK", servoIdx);
    }
    Serial.println("GRIPSTATE,OPEN_HOLD");
    return;
  }
  if (strcmp(action, "STOP") == 0) {
    const unsigned long now = millis();
    stopAllContinuousServosWithAck(now);
    cancelSmartController();
    autoGripLockedByStop = true;
    Serial.println("GRIPSTATE,STOPPED");
    Serial.println("AUTOLOCK,1");
    return;
  }
  if (strcmp(action, "RESET") == 0) {
    autoGripLockedByStop = false;
    Serial.println("AUTOLOCK,0");
    return;
  }
  Serial.println("ERR,BAD_GRIP_ACTION");
}

void handleCommand(char* command) {
  hostConnected = true;
  lastHostActivityAt = millis();

  if (strcmp(command, "HELLO") == 0) {
    if (!opticalSensorOnline) initOpticalSensor();
    if (!lidarOnline) initLidarSensor();
    for (int i = 0; i < SERVO_COUNT; ++i) {
      if (!isContinuousServo(i) && servoPositionValid[i]) {
        printPosition("SYNC", i);
      }
    }
    Serial.print("READY,");
    Serial.println(SERVO_COUNT);
    Serial.print("AUTOLOCK,");
    Serial.println(autoGripLockedByStop ? 1 : 0);
    return;
  }
  if (strcmp(command, "PING") == 0) {
    Serial.println("PONG");
    return;
  }
  if (strcmp(command, "CENTER") == 0) {
    cancelSmartController();
    for (int i = 0; i < SERVO_COUNT; ++i) setTarget(i, DEFAULT_ANGLE);
    for (int i = 0; i < SERVO_COUNT; ++i) printPosition("ACK", i);
    return;
  }
  if (strcmp(command, "FSRTARE") == 0) {
    resetHoldBlockedState();
    resetReleasePauseState();
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      fingerStrokeMs[f] = 0;
      fingerStalled[f] = false;
      activePullAccumMs[f] = 0;
      if (!fsrEnabled[f]) {
        fsrZeroOffset[f] = 0;
        fsrNet[f] = 0;
        fsrState[f] = FSR_DISABLED;
        continue;
      }
      fsrZeroOffset[f] = (uint16_t)lroundf(fsrFiltered[f]);
      recomputeFsrNet(f);
      updateFsrState(f);
    }
    Serial.print("ACKFSRTARE,");
    Serial.print(fsrZeroOffset[0]);
    Serial.print(',');
    Serial.print(fsrZeroOffset[1]);
    Serial.print(',');
    Serial.println(fsrZeroOffset[2]);
    return;
  }
  if (strncmp(command, "FSRGUARD,", 9) == 0) {
    long enabled = 0;
    if (!parseNumber(command + 9, enabled) || (enabled != 0 && enabled != 1)) {
      Serial.println("ERR,BAD_FSRGUARD");
      return;
    }
    fsrGuardEnabled = (enabled == 1);
    Serial.print("ACKFSRGUARD,");
    Serial.println(fsrGuardEnabled ? 1 : 0);
    return;
  }
  if (strncmp(command, "FSRCAL,", 7) == 0) {
    handleFsrCalibration(command + 7);
    return;
  }
  if (strncmp(command, "LOOPCAL,", 8) == 0) {
    handleLoopCalibration(command + 8);
    return;
  }
  if (strncmp(command, "BOOSTCAL,", 9) == 0) {
    char* fields[9] = {command + 9, nullptr, nullptr, nullptr, nullptr,
                       nullptr, nullptr, nullptr, nullptr};
    uint8_t fieldCount = 1;
    for (uint8_t i = 1; i < 9; ++i) {
      char* comma = strchr(fields[i - 1], ',');
      if (!comma) break;
      *comma = '\0';
      fields[i] = comma + 1;
      ++fieldCount;
    }
    long intervalMs = 0, maxTotal = 0;
    long decayStep = (long)slipDecayStep;
    long decayInterval = (long)slipDecayIntervalMs;
    long decayDelay = (long)slipDecayDelayMs;
    long sevMult = (long)slipSeverityMaxMult;
    long repeatPct = (long)slipRepeatBonusPct;
    long relockDeg = (long)decayRelockMoveDeg;
    long pauseResumeMs = (long)armPauseResumeMs;
    if ((fieldCount != 2 && fieldCount != 5 && fieldCount != 7 && fieldCount != 8 &&
         fieldCount != 9) ||
        (fieldCount >= 8 && !parseNumber(fields[7], relockDeg)) ||
        (fieldCount == 9 && !parseNumber(fields[8], pauseResumeMs)) ||
        pauseResumeMs < 0 || pauseResumeMs > MAX_ARM_PAUSE_RESUME_MS ||
        relockDeg < 0 || relockDeg > MAX_DECAY_RELOCK_MOVE_DEG ||
        !parseNumber(fields[0], intervalMs) || !parseNumber(fields[1], maxTotal) ||
        (fieldCount >= 7 && (!parseNumber(fields[5], sevMult) ||
                             !parseNumber(fields[6], repeatPct))) ||
        sevMult < 1 || sevMult > MAX_SLIP_SEVERITY_MAX_MULT ||
        repeatPct < 0 || repeatPct > MAX_SLIP_REPEAT_BONUS_PCT ||
        (fieldCount >= 5 && (!parseNumber(fields[2], decayStep) ||
                             !parseNumber(fields[3], decayInterval) ||
                             !parseNumber(fields[4], decayDelay))) ||
        intervalMs < MIN_SLIP_BOOST_INTERVAL_MS || intervalMs > MAX_SLIP_BOOST_INTERVAL_MS ||
        maxTotal < 0 || maxTotal > MAX_SLIP_MAX_TOTAL_BOOST ||
        decayStep < 0 || decayStep > MAX_SLIP_DECAY_STEP ||
        decayInterval < MIN_SLIP_DECAY_INTERVAL_MS || decayInterval > MAX_SLIP_DECAY_INTERVAL_MS ||
        decayDelay < 0 || decayDelay > MAX_SLIP_DECAY_DELAY_MS) {
      Serial.println("ERR,BAD_BOOSTCAL");
      return;
    }
    slipBoostIntervalMs = (uint16_t)intervalMs;
    slipMaxTotalBoost = (uint16_t)maxTotal;
    slipDecayStep = (uint16_t)decayStep;
    slipDecayIntervalMs = (uint16_t)decayInterval;
    slipDecayDelayMs = (uint16_t)decayDelay;
    slipSeverityMaxMult = (uint8_t)sevMult;
    slipRepeatBonusPct = (uint8_t)repeatPct;
    decayRelockMoveDeg = (uint8_t)relockDeg;
    if (decayRelockMoveDeg == 0) setDecayLocked(false);
    armPauseResumeMs = (uint16_t)pauseResumeMs;
    if (armPauseResumeMs == 0) setArmPausedBySlip(false, millis());
    if (slipMaxTotalBoost > 0 && slipForceBoost > slipMaxTotalBoost) {
      slipForceBoost = slipMaxTotalBoost;
    }
    Serial.print("ACKBOOSTCAL,");
    Serial.print(slipBoostIntervalMs);
    Serial.print(',');
    Serial.print(slipMaxTotalBoost);
    Serial.print(',');
    Serial.print(slipDecayStep);
    Serial.print(',');
    Serial.print(slipDecayIntervalMs);
    Serial.print(',');
    Serial.print(slipDecayDelayMs);
    Serial.print(',');
    Serial.print(slipSeverityMaxMult);
    Serial.print(',');
    Serial.print(slipRepeatBonusPct);
    Serial.print(',');
    Serial.print(decayRelockMoveDeg);
    Serial.print(',');
    Serial.println(armPauseResumeMs);
    return;
  }
  if (strncmp(command, "SLIPCAL,", 8) == 0) {
    handleSlipCalibration(command + 8);
    return;
  }
  if (strncmp(command, "AUTOMODE,", 9) == 0) {
    char* fields[4] = {command + 9, nullptr, nullptr, nullptr};
    uint8_t fieldCount = 1;
    for (uint8_t i = 1; i < 4; ++i) {
      char* comma = strchr(fields[i - 1], ',');
      if (!comma) break;
      *comma = '\0';
      fields[i] = comma + 1;
      ++fieldCount;
    }
    if (fieldCount < 2) {
      Serial.println("ERR,BAD_AUTOMODE_FORMAT");
      return;
    }
    long autoLidar = 0, slipEnabled = 0, forceHold = 0;
    long sensorMode = (long)slipSensorMode;
    if (!parseNumber(fields[0], autoLidar) || !parseNumber(fields[1], slipEnabled) ||
        (fieldCount >= 3 && !parseNumber(fields[2], forceHold)) ||
        (fieldCount >= 4 && !parseNumber(fields[3], sensorMode)) ||
        (autoLidar != 0 && autoLidar != 1) || (slipEnabled != 0 && slipEnabled != 1) ||
        (fieldCount >= 3 && forceHold != 0 && forceHold != 1) ||
        (fieldCount >= 4 && (sensorMode < SLIP_MODE_AUTO || sensorMode > SLIP_MODE_FINGERTIP_LIDAR))) {
      Serial.println("ERR,BAD_AUTOMODE");
      return;
    }
    const bool prevAutoLidar = autoLidarGripEnabled;
    const bool prevSlipEnabled = slipDetectionEnabled;
    const bool prevForceHold = forceHoldEnabled;
    autoLidarGripEnabled = (autoLidar == 1);
    slipDetectionEnabled = (slipEnabled == 1);
    forceHoldEnabled = (fieldCount >= 3) ? (forceHold == 1) : slipDetectionEnabled;
    if (!slipDetectionEnabled) {
      slipForceBoost = 0;
      boostPendingTighten = false;
      slipOpticalActive = false;
      slipLidarActive = false;
      resetSlipEvidenceWindow();
    }
    const bool modesChanged =
        (prevAutoLidar != autoLidarGripEnabled) ||
        (prevSlipEnabled != slipDetectionEnabled) ||
        (prevForceHold != forceHoldEnabled);
    const bool sensorModeChanged =
        (fieldCount >= 4 && (uint8_t)sensorMode != slipSensorMode);
    if (prevSlipEnabled != slipDetectionEnabled) {
      for (uint8_t f = 0; f < FSR_COUNT; ++f) {
        gripHoldBaseTarget[f] = closingTargetForceForFinger(f);
      }
    }
    if (sensorModeChanged) {
      slipSensorMode = (uint8_t)sensorMode;
      slipOpticalActive = false;
      slipLidarActive = false;
      resetSlipEvidenceWindow();
    }
    if (modesChanged || sensorModeChanged) {
      resetHoldBlockedState();
      resetReleasePauseState();
    }
    if (!autoLidarGripEnabled && gripControllerState == GRIP_DWELL) {
      gripControllerState = GRIP_IDLE;
      Serial.println("GRIPSTATE,IDLE");
    }
    if (!slipDetectionEnabled && !forceHoldEnabled && gripControllerState == GRIP_HOLDING) {
      stopAllFingerPostContact(millis());
      cancelSmartController();
      Serial.println("GRIPSTATE,DONE");
    }
    Serial.print("ACKAUTOMODE,");
    Serial.print(autoLidarGripEnabled ? 1 : 0);
    Serial.print(',');
    Serial.print(slipDetectionEnabled ? 1 : 0);
    Serial.print(',');
    Serial.print(forceHoldEnabled ? 1 : 0);
    Serial.print(',');
    Serial.println(slipSensorMode);
    return;
  }
  if (strncmp(command, "GRIP,", 5) == 0) {
    handleGripCommand(command + 5);
    return;
  }
  if (strncmp(command, "OPTCAL,", 7) == 0) {
    char* fields[6] = {command + 7, nullptr, nullptr, nullptr, nullptr, nullptr};
    uint8_t fieldCount = 1;
    for (uint8_t i = 1; i < 6; ++i) {
      char* comma = strchr(fields[i - 1], ',');
      if (!comma) break;
      *comma = '\0';
      fields[i] = comma + 1;
      ++fieldCount;
    }
    if (fieldCount < 2) {
      Serial.println("ERR,BAD_OPTCAL_FORMAT");
      return;
    }
    long motionThr = 0, squalThr = 0;
    long winSamples = (long)optWindowSamples;
    long divisor = (long)optDivisor;
    long smoothingPct = (long)optSmoothingPct;
    long creepCounts = (long)optCreepThreshold;
    if (!parseNumber(fields[0], motionThr) || !parseNumber(fields[1], squalThr) ||
        (fieldCount >= 3 && !parseNumber(fields[2], winSamples)) ||
        (fieldCount >= 4 && !parseNumber(fields[3], divisor)) ||
        (fieldCount >= 5 && !parseNumber(fields[4], smoothingPct)) ||
        (fieldCount >= 6 && !parseNumber(fields[5], creepCounts)) ||
        creepCounts < 0 || creepCounts > MAX_OPTICAL_CREEP_COUNTS ||
        motionThr < OPTICAL_MIN_MOTION_THR || motionThr > OPTICAL_MAX_MOTION_THR ||
        squalThr < 0 || squalThr > OPTICAL_MAX_SQUAL_THR ||
        winSamples < MIN_OPTICAL_WINDOW_SAMPLES || winSamples > MAX_OPTICAL_WINDOW_SAMPLES ||
        divisor < MIN_OPTICAL_DIVISOR || divisor > MAX_OPTICAL_DIVISOR ||
        smoothingPct < MIN_OPTICAL_SMOOTHING_PCT || smoothingPct > MAX_OPTICAL_SMOOTHING_PCT) {
      Serial.println("ERR,BAD_OPTCAL_RANGE");
      return;
    }
    optMotionThreshold = (uint16_t)motionThr;
    optSqualThreshold = (uint8_t)squalThr;
    if (fieldCount >= 3) optWindowSamples = (uint8_t)winSamples;
    if (fieldCount >= 4) optDivisor = (uint8_t)divisor;
    if (fieldCount >= 5) optSmoothingPct = (uint8_t)smoothingPct;
    if (fieldCount >= 6) optCreepThreshold = (uint16_t)creepCounts;
    optCreepX = 0.0f;
    optCreepY = 0.0f;
    if (opticalSensorOnline) {
      optSqual = readOpticalSqual();
    } else {
      optSqual = 0;
    }
    evaluateOpticalState(millis());
    Serial.print("ACKOPTCAL,");
    Serial.print(optMotionThreshold);
    Serial.print(',');
    Serial.print(optSqualThreshold);
    Serial.print(',');
    Serial.print(optWindowSamples);
    Serial.print(',');
    Serial.print(optDivisor);
    Serial.print(',');
    Serial.print(optSmoothingPct);
    Serial.print(',');
    Serial.println(optCreepThreshold);
    return;
  }
  if (strncmp(command, "OPTLED,", 7) == 0) {
    long enabled = 0;
    if (!parseNumber(command + 7, enabled) || (enabled != 0 && enabled != 1)) {
      Serial.println("ERR,BAD_OPTLED");
      return;
    }
    opticalLedEnabled = (enabled == 1);
    if (!opticalSensorOnline) {
      initOpticalSensor();
    } else {
      setOpticalLed(opticalLedEnabled);
    }
    Serial.print("ACKOPTLED,");
    Serial.println(opticalLedEnabled ? 1 : 0);
    return;
  }
  if (strcmp(command, "OPTZERO") == 0) {
    optTotalX = 0;
    optTotalY = 0;
    optAccumX = 0;
    optAccumY = 0;
    resetOpticalMotionWindow();
    Serial.println("ACKOPTZERO");
    return;
  }
  if (strncmp(command, "MOTION,", 7) == 0) {
    char* channelText = command + 7;
    char* firstComma = strchr(channelText, ',');
    if (!firstComma) {
      Serial.println("ERR,BAD_MOTION_FORMAT");
      return;
    }
    *firstComma = '\0';
    char* enabledText = firstComma + 1;
    char* secondComma = strchr(enabledText, ',');
    if (!secondComma) {
      Serial.println("ERR,BAD_MOTION_FORMAT");
      return;
    }
    *secondComma = '\0';
    char* speedText = secondComma + 1;
    char* thirdComma = strchr(speedText, ',');
    if (!thirdComma) {
      Serial.println("ERR,BAD_MOTION_FORMAT");
      return;
    }
    *thirdComma = '\0';
    long channel = 0, enabled = 0, speed = 0, acceleration = 0;
    const int index = parseNumber(channelText, channel) ? findServoIndex(channel) : -1;
    if (index < 0 || !parseNumber(enabledText, enabled) ||
        (enabled != 0 && enabled != 1) || !parseNumber(speedText, speed) ||
        !parseNumber(thirdComma + 1, acceleration) ||
        speed < 5 || speed > 360 || acceleration < 10 || acceleration > 1440) {
      Serial.println("ERR,BAD_MOTION_PROFILE");
      return;
    }
    motionProfileEnabled[index] = enabled == 1;
    maxSpeedDegPerSecond[index] = speed;
    accelerationDegPerSecondSquared[index] = acceleration;
    if (!motionProfileEnabled[index] && (isContinuousServo(index) || servoPositionValid[index])) {
      writeTargetImmediately(index);
    }
    Serial.print("ACKMOTION,");
    Serial.print(channel);
    Serial.print(',');
    Serial.print(motionProfileEnabled[index] ? 1 : 0);
    Serial.print(',');
    Serial.print(maxSpeedDegPerSecond[index]);
    Serial.print(',');
    Serial.println(accelerationDegPerSecondSquared[index]);
    return;
  }
  if (strncmp(command, "CAL,", 4) == 0) {
    handleCalibration(command + 4);
    return;
  }
  if (strncmp(command, "SET,", 4) != 0) {
    Serial.println("ERR,BAD_COMMAND");
    return;
  }
  char* channelText = command + 4;
  char* comma = strchr(channelText, ',');
  if (!comma) {
    Serial.println("ERR,BAD_FORMAT");
    return;
  }
  *comma = '\0';
  long channel = 0, angle = 0;
  if (!parseNumber(channelText, channel) || !parseNumber(comma + 1, angle)) {
    Serial.println("ERR,BAD_NUMBER");
    return;
  }
  const int index = findServoIndex(channel);
  if (index < 0 || angle < 0 || angle > 180) {
    Serial.println("ERR,OUT_OF_RANGE");
    return;
  }
  const int f = fingerIndexForServo(index);
  if (f >= 0) {
    const bool wasClosing = manualFingerClosing[f];
    if (angle != DEFAULT_ANGLE) {
      if (gripControllerState != GRIP_IDLE) {
        for (uint8_t k = 0; k < FSR_COUNT; ++k) {
          if ((int)k == f) continue;
          const int sIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + k);
          if (sIdx >= 0) stopFingerPostContact(k, sIdx, millis());
        }
      }
      cancelSmartController();
      setTarget(index, (int)angle);
      manualFingerClosing[f] = isFingerClosing(f, targets[index]);
      printPosition("ACK", index);
    } else {
      manualFingerClosing[f] = false;
      if (gripControllerState == GRIP_HOLDING) {
        fingerMicroPulsing[f] = false;
        fingerMicroPulsePwmOn[f] = false;
        fingerPulseOrigin[f] = 0;
        fingerPulseDir[f] = 0;
        fingerPulseAcked[f] = false;
      } else {
        cancelSmartController();
      }
      setTarget(index, (int)angle);
      printPosition("ACK", index);
      if (wasClosing && gripControllerState == GRIP_IDLE &&
          (slipDetectionEnabled || forceHoldEnabled)) {
        bool allOtherStopped = true;
        for (uint8_t k = 0; k < FSR_COUNT; ++k) {
          const int sIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + k);
          if (sIdx >= 0 && targets[sIdx] != DEFAULT_ANGLE) {
            allOtherStopped = false;
            break;
          }
        }
        if (allOtherStopped) {
          tryArmHoldingFromCurrentContact(millis(), false);
        }
      }
    }
    return;
  }
  setTarget(index, (int)angle);
  printPosition("ACK", index);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  recoverI2CBus();
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  if (!pca.begin()) {
    Serial.println("ERR,PCA9685_NOT_FOUND");
    while (true) delay(1000);
  }
  pca.setOscillatorFrequency(PCA9685_OSCILLATOR_HZ);
  pca.setPWMFreq(SERVO_PWM_FREQUENCY_HZ);
  delay(15);
  stopAllContinuousServos();
  sampleFsrSensors(millis(), true);
  initOpticalSensor();
  initLidarSensor();
  Serial.print("READY,");
  Serial.println(SERVO_COUNT);
}

void loop() {
  const unsigned long now = millis();
  if (bufferIndex > 0 && (now - lastSerialByteAt > SERIAL_LINE_TIMEOUT_MS)) {
    bufferIndex = 0;
  }
  while (Serial.available()) {
    lastSerialByteAt = millis();
    const char ch = (char)Serial.read();
    if (ch == '\n') {
      commandBuffer[bufferIndex] = '\0';
      if (bufferIndex > 0) handleCommand(commandBuffer);
      bufferIndex = 0;
    } else if (ch != '\r') {
      if (bufferIndex < sizeof(commandBuffer) - 1) {
        commandBuffer[bufferIndex++] = ch;
      } else {
        bufferIndex = 0;
        Serial.println("ERR,LINE_TOO_LONG");
      }
    }
  }

  if (hostConnected && (millis() - lastHostActivityAt > HOST_INACTIVITY_TIMEOUT_MS)) {
    hostConnected = false;
    cancelSmartController();
    lastHeavyMotorActiveAt = millis();
    for (uint8_t f = 0; f < FSR_COUNT; ++f) {
      const int servoIdx = findServoIndex(CONTINUOUS_SERVO_FIRST_CHANNEL + f);
      if (servoIdx >= 0 &&
          (targets[servoIdx] != DEFAULT_ANGLE ||
           (lastPulseUs[servoIdx] != PULSE_FULL_OFF && lastPulseUs[servoIdx] != PULSE_UNSET))) {
        targets[servoIdx] = DEFAULT_ANGLE;
        writeTargetImmediately(servoIdx);
      }
    }
  }

  const unsigned long tick = millis();
  sampleFsrSensors(tick, false);
  sampleOpticalSensor(tick);
  sampleLidarSensor(tick);
  updateSlipDetection(tick);
  updateSmartGripController(tick);
  updateMotion(tick);
  reportTelemetry(tick);
}
