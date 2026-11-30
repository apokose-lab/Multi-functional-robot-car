#include <Arduino.h>
#include <esp_system.h>

#include "LidarC1Protocol.h"
#include "LidarSectors.h"
#include "ObstacleAvoidance.h"
#include "AsyncUltrasonic.h"
#include "WheelControl.h"
#include "FastUdpLink.h"

/**
 * @file src/ESP32_Brain/main.cpp
 * @brief High-speed ESP32-S3 Brain firmware (v2) for autonomous room-cleaning robot car.
 *
 * Key upgrades over v1:
 *  1. Binary UDP protocol (port 8888) with WiFi.setSleep(false): <5ms latency, zero CSV/PowerShell overhead.
 *  2. Zero-blocking hardware-interrupt ultrasonic array (no 30ms pulseIn freezes; >200cm = CLEAR, never Error).
 *  3. Directional safety guard: rear obstacles NEVER block forward motion or strafing; tight corner check for spins.
 *  4. Full holonomic Mecanum drive (simultaneous vx + vy + omega) with smooth slew-rate acceleration & ESP32 PID
 *     with automatic encoder polarity detection (eliminates M2 runaway even before reflashing Motion 2350 Pro).
 *  5. Built-in sequential 4-wheel diagnostic mode & clean Arm controller hook.
 */

// =============================================================================
// 1. HARDWARE PIN DEFINITIONS
// =============================================================================
constexpr int UART_RX_PIN  = 44; // GP16 (TX) on Cytron Motion 2350 Pro
constexpr int UART_TX_PIN  = 43; // GP17 (RX) on Cytron Motion 2350 Pro
constexpr int LIDAR_RX_PIN = 16; // RPLIDAR C1 TX -> ESP32 RX
constexpr int LIDAR_TX_PIN = 15; // RPLIDAR C1 RX -> ESP32 TX
constexpr uint8_t BUZZER_PIN = 11;

HardwareSerial MotionSerial(1);
HardwareSerial LidarSerial(2);

SmartWheelController wheels;
FastUdpLink netLink;

AsyncUltrasonicArray ultrasonics(
    {9, 6, 5.0f},  // Front: TRIG=9, ECHO=6, inset=5mm
    {4, 5, 8.0f},  // Left:  TRIG=4, ECHO=5, inset=8mm
    {8, 10, 8.0f}  // Right: TRIG=8, ECHO=10, inset=8mm
);

// =============================================================================
// 2. RPLIDAR C1 NON-BLOCKING DRIVER & SECTOR ACCUMULATOR
// =============================================================================
constexpr LidarChassisGeometry DEFAULT_CHASSIS{250.0f, 200.0f, 25.0f, 0.0f, 0.0f, 0.0f};

enum class LidarPhase : uint8_t { Boot, StopDelay, Health, MotorDelay, Scan, Fault };

static LidarPhase lidarPhase = LidarPhase::Boot;
static unsigned long lidarPhaseAt = 0;
static ScanReceiver scanReceiver;
static HealthReplyReceiver healthReceiver;
static LidarSectorAccumulator lidarSectors{DEFAULT_CHASSIS};
static LidarSectors latestLidarSectors{};
static unsigned long lidarLastScanMs = 0;
static unsigned long lidarPrevScanMs = 0;
static uint16_t lidarHz10 = 0;
static int lidarHealth = -1;

static void sendLidarCmd(uint8_t cmd)
{
    const uint8_t pkt[]{0xA5, cmd};
    LidarSerial.write(pkt, sizeof(pkt));
}

static void startC1Motor600Rpm()
{
    constexpr uint16_t rpm = 600;
    uint8_t pkt[]{0xA5, 0xA8, 0x02, static_cast<uint8_t>(rpm), static_cast<uint8_t>(rpm >> 8), 0};
    for (size_t i = 0; i < sizeof(pkt) - 1; ++i) pkt[sizeof(pkt) - 1] ^= pkt[i];
    LidarSerial.write(pkt, sizeof(pkt));
}

static void resetLidarStartup(unsigned long now)
{
    sendLidarCmd(0x25); // STOP
    scanReceiver = {};
    healthReceiver = {};
    latestLidarSectors = {};
    lidarPhase = LidarPhase::StopDelay;
    lidarPhaseAt = now;
}

static void updateLidar(unsigned long now)
{
    const unsigned long elapsed = now - lidarPhaseAt;
    switch (lidarPhase)
    {
        case LidarPhase::Boot:
            if (elapsed >= 600) resetLidarStartup(now);
            break;
        case LidarPhase::StopDelay:
            if (elapsed >= 120)
            {
                sendLidarCmd(0x52); // GET_HEALTH
                lidarPhase = LidarPhase::Health;
                lidarPhaseAt = now;
            }
            break;
        case LidarPhase::Health:
            if (elapsed >= 400)
            {
                startC1Motor600Rpm();
                lidarPhase = LidarPhase::MotorDelay;
                lidarPhaseAt = now;
            }
            break;
        case LidarPhase::MotorDelay:
            if (elapsed >= 120)
            {
                sendLidarCmd(0x20); // SCAN
                lidarPhase = LidarPhase::Scan;
                lidarPhaseAt = now;
            }
            break;
        case LidarPhase::Scan:
            if (now - (lidarLastScanMs != 0 ? lidarLastScanMs : lidarPhaseAt) >= 3000)
            {
                resetLidarStartup(now);
            }
            break;
        case LidarPhase::Fault:
            if (elapsed >= 4000) resetLidarStartup(now);
            break;
    }

    int avail = LidarSerial.available();
    if (avail > 512) avail = 512; // Bound per-loop work so control stays >500 Hz
    for (int i = 0; i < avail; ++i)
    {
        const int c = LidarSerial.read();
        if (c < 0) break;
        const uint8_t b = static_cast<uint8_t>(c);

        if (lidarPhase == LidarPhase::Health)
        {
            HealthReply rep{};
            if (healthReceiver.push(b, rep))
            {
                lidarHealth = static_cast<int>(rep.status);
                if (rep.status == HealthStatus::Error)
                {
                    lidarPhase = LidarPhase::Fault;
                    lidarPhaseAt = now;
                }
                else
                {
                    startC1Motor600Rpm();
                    lidarPhase = LidarPhase::MotorDelay;
                    lidarPhaseAt = now;
                }
            }
            continue;
        }
        if (lidarPhase != LidarPhase::Scan) continue;

        ScanPoint pt{};
        if (!scanReceiver.push(b, pt)) continue;

        netLink.pushLidarPoint(pt, now);

        LidarSectors completed{};
        if (lidarSectors.push(pt, completed))
        {
            latestLidarSectors = completed;
            if (lidarLastScanMs != 0 && now > lidarLastScanMs)
            {
                const unsigned long periodMs = now - lidarLastScanMs;
                if (periodMs >= 40 && periodMs <= 1000)
                {
                    lidarHz10 = static_cast<uint16_t>(10000ul / periodMs);
                }
            }
            lidarPrevScanMs = lidarLastScanMs;
            lidarLastScanMs = now;
        }
    }
}

// =============================================================================
// 3. ROBOT OPERATING STATE & ARM HOOK
// =============================================================================
enum RobotMode : uint8_t
{
    MODE_STOPPED      = 0,
    MODE_REMOTE_DRIVE = 1,
    MODE_LOCAL_DEMO   = 2,
    MODE_WHEEL_DIAG   = 3,
    MODE_ARM_ACTION   = 4
};

static RobotMode currentMode = MODE_STOPPED;
static NetCommandPacket activeCmd{};
static unsigned long lastCmdMs = 0;
static constexpr unsigned long REMOTE_WATCHDOG_MS = 650; // Smooth tolerance at 40Hz command stream

// Arm hook state (ready for friend's 4-DOF manipulator controller over UART/I2C/GPIO)
static uint8_t armStatus = 0; // 0=IDLE, 1=BUSY, 2=DONE_OK, 3=DONE_FAIL
static uint8_t pendingArmAction = 0;
static unsigned long armStartedMs = 0;

static void startArmHook(uint8_t action, unsigned long now)
{
    if (action == 0)
    {
        armStatus = 0;
        pendingArmAction = 0;
        return;
    }
    pendingArmAction = action;
    armStatus = 1; // BUSY
    armStartedMs = now;
    wheels.stopImmediate();
    currentMode = MODE_ARM_ACTION;
    // NOTE FOR MANIPULATOR TEAMMATE:
    // Insert servo sequence call here for action: 1 = PICK_UP, 2 = UNLOAD, 3 = HOME_POSE.
}

static void updateArmHook(unsigned long now)
{
    if (currentMode == MODE_ARM_ACTION && armStatus == 1)
    {
        // Hardware placeholder completes cleanly so firmware state never hangs if PC requests ESP32-side arm
        if (now - armStartedMs >= 1200)
        {
            armStatus = 2; // DONE_OK
            currentMode = MODE_REMOTE_DRIVE;
        }
    }
}

static DirectionalClearances buildClearances(unsigned long now)
{
    DirectionalClearances c{};
    const bool lidarFresh = (lidarLastScanMs != 0) && (now - lidarLastScanMs <= 500);

    if (lidarFresh)
    {
        c.frontMm = latestLidarSectors.frontMm;
        c.backMm  = latestLidarSectors.backMm;
        c.leftMm  = latestLidarSectors.leftMm;
        c.rightMm = latestLidarSectors.rightMm;
        c.spinMm  = latestLidarSectors.spinMm;
    }

    // Fuse 3 non-blocking ultrasonic sensors (nearer obstacle wins; >2000mm = open space)
    if (ultrasonics.allReady())
    {
        const float usF = ultrasonics.clearanceMm(0);
        const float usL = ultrasonics.clearanceMm(1);
        const float usR = ultrasonics.clearanceMm(2);
        if (usF < c.frontMm) c.frontMm = usF;
        if (usL < c.leftMm)  c.leftMm  = usL;
        if (usR < c.rightMm) c.rightMm = usR;
    }
    return c;
}

static void playBootBeep()
{
    pinMode(BUZZER_PIN, OUTPUT);
    tone(BUZZER_PIN, 2200, 90);
}

// =============================================================================
// 4. SETUP & MAIN REAL-TIME LOOP
// =============================================================================
void setup()
{
    Serial0.end(); // Free GPIO 43/44 for MotionSerial
    Serial.begin(115200);

    MotionSerial.setRxBufferSize(512);
    MotionSerial.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

    LidarSerial.setRxBufferSize(4096);
    LidarSerial.begin(460800, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);

    ultrasonics.begin();
    wheels.begin(MotionSerial);
    netLink.begin();
    playBootBeep();

    lidarPhase = LidarPhase::Boot;
    lidarPhaseAt = millis();

    Serial.println("============================================================");
    Serial.println("ROBOT CLEANER V2 - HIGH-SPEED UDP + HOLONOMIC MECANUM BRAIN");
    Serial.println("Serial shortcuts: 'x'=STOP, 'w'=Wheel Diag, 'r'=Local Demo");
    Serial.println("============================================================");
}

void loop()
{
    const unsigned long now = millis();

    // 1. Update non-blocking sensors & Wi-Fi link
    updateLidar(now);
    ultrasonics.update();
    netLink.updateWifiFallback(now);

    // 2. Process incoming UDP commands from PC Mission Control
    NetCommandPacket incoming{};
    if (netLink.pollCommand(incoming))
    {
        lidarSectors.setForwardAngleDeg(incoming.lidarOffsetDeg10 * 0.1f);
        if (incoming.flags & NET_FLAG_BEEP)
        {
            wheels.triggerBeep();
        }

        switch (incoming.cmdType)
        {
            case NET_CMD_DISCOVER:
                break;
            case NET_CMD_STOP:
                currentMode = MODE_STOPPED;
                activeCmd = {};
                wheels.stopImmediate();
                break;
            case NET_CMD_WHEEL_DIAG:
                currentMode = MODE_WHEEL_DIAG;
                wheels.startWheelDiagnostic();
                break;
            case NET_CMD_LOCAL_DEMO:
                currentMode = MODE_LOCAL_DEMO;
                break;
            case NET_CMD_ARM:
                startArmHook(incoming.armAction, now);
                break;
            case NET_CMD_DRIVE:
                activeCmd = incoming;
                lastCmdMs = now;
                if (currentMode != MODE_ARM_ACTION && currentMode != MODE_WHEEL_DIAG)
                {
                    currentMode = MODE_REMOTE_DRIVE;
                }
                break;
        }
    }

    // Optional USB Serial shortcuts for bench testing
    const int serialKey = Serial.read();
    if (serialKey == 'x' || serialKey == ' ')
    {
        currentMode = MODE_STOPPED;
        wheels.stopImmediate();
    }
    else if (serialKey == 'w')
    {
        currentMode = MODE_WHEEL_DIAG;
        wheels.startWheelDiagnostic();
    }
    else if (serialKey == 'r')
    {
        currentMode = MODE_LOCAL_DEMO;
    }

    // 3. Evaluate directional safety & apply smooth wheel control
    const DirectionalClearances clearances = buildClearances(now);
    uint8_t safetyFlags = SAFETY_CLEAR;

    updateArmHook(now);

    if (currentMode == MODE_WHEEL_DIAG)
    {
        if (!wheels.isDiagnosticRunning())
        {
            currentMode = MODE_STOPPED;
        }
    }
    else if (currentMode == MODE_REMOTE_DRIVE)
    {
        if (now - lastCmdMs > REMOTE_WATCHDOG_MS)
        {
            wheels.setTarget(0, 0, 0, PidControlMode::SMART_ESP_PID);
            currentMode = MODE_STOPPED;
        }
        else
        {
            const bool closeApproach = (activeCmd.flags & NET_FLAG_CLOSE_APPROACH) != 0;
            const bool bypassSafety  = (activeCmd.flags & NET_FLAG_BYPASS_SAFETY) != 0;
            safetyFlags = evaluateDirectionalSafety(
                activeCmd.vx, activeCmd.vy, activeCmd.omega, clearances, closeApproach);

            int16_t safeVx = activeCmd.vx;
            int16_t safeVy = activeCmd.vy;
            int16_t safeOmega = activeCmd.omega;

            if (!bypassSafety && safetyFlags != SAFETY_CLEAR)
            {
                // Block ONLY the dangerous vector component so the robot can still slide/turn away!
                if (safetyFlags & (SAFETY_BLOCK_FRONT | SAFETY_BLOCK_BACK)) safeVx = 0;
                if (safetyFlags & (SAFETY_BLOCK_LEFT  | SAFETY_BLOCK_RIGHT)) safeVy = 0;
                if (safetyFlags & SAFETY_BLOCK_SPIN) safeOmega = 0;
            }

            const auto pidMode = activeCmd.pidMode <= 2
                ? static_cast<PidControlMode>(activeCmd.pidMode)
                : PidControlMode::SMART_ESP_PID;
            wheels.setTarget(safeVx, safeVy, safeOmega, pidMode);
        }
    }
    else if (currentMode == MODE_LOCAL_DEMO)
    {
        // Fast, smooth standalone obstacle-avoiding cruise (uses strafing + turning, never blocked by rear!)
        if (clearances.frontMm > 320.0f)
        {
            int16_t vyBias = 0;
            if (clearances.leftMm < 240.0f && clearances.rightMm > 300.0f) vyBias = -70;
            else if (clearances.rightMm < 240.0f && clearances.leftMm > 300.0f) vyBias = 70;
            wheels.setTarget(155, vyBias, 0, PidControlMode::SMART_ESP_PID);
        }
        else
        {
            const int16_t turnDir = (clearances.leftMm >= clearances.rightMm) ? 140 : -140;
            wheels.setTarget(0, 0, turnDir, PidControlMode::SMART_ESP_PID);
        }
    }
    else
    {
        wheels.setTarget(0, 0, 0, PidControlMode::SMART_ESP_PID);
    }

    // 4. Maintain 50Hz UART control stream to Cytron Motion 2350 Pro
    wheels.update();

    // 5. Stream 25Hz binary telemetry over UDP to PC Mission Control
    static unsigned long lastTelemetryMs = 0;
    if (now - lastTelemetryMs >= 40)
    {
        lastTelemetryMs = now;
        NetTelemetryPacket tel{};
        tel.robotState = static_cast<uint8_t>(currentMode);
        tel.uptimeMs = now;
        tel.safetyFlags = safetyFlags;
        tel.pidMode = static_cast<uint8_t>(wheels.mode());
        tel.driverAlive = wheels.isDriverAlive() ? 1 : 0;
        for (int i = 0; i < 4; ++i)
        {
            tel.wheelRpm[i] = wheels.correctedRpm(i);
            tel.wheelPwm[i] = wheels.appliedPwm(i);
            tel.encSign[i]  = wheels.encoderSign(i);
        }
        for (int i = 0; i < 3; ++i)
        {
            const float u = ultrasonics.clearanceMm(i);
            tel.usMm[i] = static_cast<uint16_t>(constrain(std::lround(u), 0L, 9999L));
        }
        tel.lidarSectorMm[0] = static_cast<uint16_t>(constrain(std::lround(clearances.frontMm), 0L, 9999L));
        tel.lidarSectorMm[1] = static_cast<uint16_t>(constrain(std::lround(clearances.backMm),  0L, 9999L));
        tel.lidarSectorMm[2] = static_cast<uint16_t>(constrain(std::lround(clearances.leftMm),  0L, 9999L));
        tel.lidarSectorMm[3] = static_cast<uint16_t>(constrain(std::lround(clearances.rightMm), 0L, 9999L));
        tel.lidarSectorMm[4] = static_cast<uint16_t>(constrain(std::lround(clearances.spinMm),  0L, 9999L));
        tel.lidarHz10 = lidarHz10;
        tel.armStatus = armStatus;
        netLink.sendTelemetry(tel);
    }

    // 6. Periodic human-readable USB Serial status every 1500ms
    static unsigned long lastPrintMs = 0;
    if (now - lastPrintMs >= 1500)
    {
        lastPrintMs = now;
        Serial.printf("[Mode=%u Safety=0x%02X] Clear(mm) F=%.0f B=%.0f L=%.0f R=%.0f | RPM=[%d,%d,%d,%d] Sign=[%d,%d,%d,%d] | LiDAR=%.1fHz",
                      static_cast<unsigned>(currentMode), safetyFlags,
                      static_cast<double>(clearances.frontMm),
                      static_cast<double>(clearances.backMm),
                      static_cast<double>(clearances.leftMm),
                      static_cast<double>(clearances.rightMm),
                      wheels.correctedRpm(0), wheels.correctedRpm(1),
                      wheels.correctedRpm(2), wheels.correctedRpm(3),
                      wheels.encoderSign(0), wheels.encoderSign(1),
                      wheels.encoderSign(2), wheels.encoderSign(3),
                      lidarHz10 * 0.1);
        netLink.printStatus();
        Serial.println();
    }
}
