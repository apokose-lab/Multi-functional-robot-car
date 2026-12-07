#include <Arduino.h>
#include <esp_system.h>

#include "LidarC1Protocol.h"
#include "LidarSectors.h"
#include <ObstacleAvoidance.h>
#include <AsyncUltrasonic.h>
#include <RobotConstants.h>
#include "WheelControl.h"
#include "FastUdpLink.h"

/**
 * @file src/ESP32_Brain/main.cpp
 * @brief High-reliability ESP32-S3 Brain firmware (v2.1) for autonomous room-cleaning robot car.
 *
 * Key hardware protections & upgrades:
 *  1. Progressive motor soft-start + zero-crossing reversal pause, to limit 2S battery voltage dips that reset the ESP32-S3.
 *  2. Open-loop ramped PWM default, so unplugged or noisy wheel encoders cannot drive a wheel to full PWM.
 *  3. O(1) double-buffered 460800-baud RPLIDAR C1 UART drain, to keep the UART FIFO from overflowing at 10 Hz scans.
 *  4. Directional safety + proportional proximity slowdown (rear obstacles never block forward motion).
 */

// =============================================================================
// 1. HARDWARE PIN DEFINITIONS
// =============================================================================
constexpr int     UART_RX_PIN  = 44; // GP16 (TX) on Cytron Motion 2350 Pro
constexpr int     UART_TX_PIN  = 43; // GP17 (RX) on Cytron Motion 2350 Pro
constexpr int     LIDAR_RX_PIN = 16; // RPLIDAR C1 TX -> ESP32 RX
constexpr int     LIDAR_TX_PIN = 15; // RPLIDAR C1 RX -> ESP32 TX
constexpr uint8_t BUZZER_PIN   = 11;

HardwareSerial MotionSerial(1);
HardwareSerial LidarSerial(2);

SmartWheelController wheels;
FastUdpLink          netLink;

AsyncUltrasonicArray ultrasonics({9, 6, 5.0f}, // Front: TRIG=9, ECHO=6, inset=5mm
                                 {4, 5, 8.0f}, // Left:  TRIG=4, ECHO=5, inset=8mm
                                 {8, 10, 8.0f} // Right: TRIG=8, ECHO=10, inset=8mm
);

// =============================================================================
// 2. RPLIDAR C1 NON-BLOCKING DRIVER & SECTOR ACCUMULATOR
// =============================================================================
constexpr LidarChassisGeometry DEFAULT_CHASSIS{
    RobotConstants::CHASSIS_LENGTH_MM, RobotConstants::CHASSIS_WIDTH_MM, 30.0f, 0.0f, 0.0f, 0.0f};

enum class LidarPhase : uint8_t
{
    Boot,
    StopDelay,
    Health,
    MotorDelay,
    Scan,
    Fault
};

static LidarPhase             lidarPhase   = LidarPhase::Boot;
static unsigned long          lidarPhaseAt = 0;
static ScanReceiver           scanReceiver;
static HealthReplyReceiver    healthReceiver;
static LidarSectorAccumulator lidarSectors{DEFAULT_CHASSIS};
static LidarSectors           latestLidarSectors{};
static unsigned long          lidarLastScanMs  = 0;
static unsigned long          lidarLastPointMs = 0;
static uint16_t               lidarHz10        = 0;
static int                    lidarHealth      = -1;

static void sendLidarCmd(uint8_t cmd)
{
    const uint8_t pkt[]{0xA5, cmd};
    LidarSerial.write(pkt, sizeof(pkt));
}

static void startC1Motor600Rpm()
{
    constexpr uint16_t rpm = 600;
    uint8_t            pkt[]{0xA5, 0xA8, 0x02, static_cast<uint8_t>(rpm), static_cast<uint8_t>(rpm >> 8), 0};
    for (size_t i = 0; i < sizeof(pkt) - 1; ++i) pkt[sizeof(pkt) - 1] ^= pkt[i];
    LidarSerial.write(pkt, sizeof(pkt));
}

static void resetLidarStartup(unsigned long now)
{
    sendLidarCmd(0x25); // STOP
    while (LidarSerial.available() > 0) LidarSerial.read();
    scanReceiver       = {};
    healthReceiver     = {};
    latestLidarSectors = {};
    lidarHz10          = 0;
    lidarPhase         = LidarPhase::StopDelay;
    lidarPhaseAt       = now;
}

static void updateLidar(unsigned long now)
{
    const unsigned long elapsed = now - lidarPhaseAt;
    switch (lidarPhase)
    {
        case LidarPhase::Boot:
            if (elapsed >= 700) resetLidarStartup(now);
            break;
        case LidarPhase::StopDelay:
            if (elapsed >= 120)
            {
                sendLidarCmd(0x52); // GET_HEALTH
                lidarPhase   = LidarPhase::Health;
                lidarPhaseAt = now;
            }
            break;
        case LidarPhase::Health:
            if (elapsed >= 450)
            {
                // Match proven C1 fallback: start scan directly even if health reply was missed
                sendLidarCmd(0x20); // SCAN
                lidarPhase       = LidarPhase::Scan;
                lidarPhaseAt     = now;
                lidarLastPointMs = now;
            }
            break;
        case LidarPhase::MotorDelay:
            if (elapsed >= 120)
            {
                sendLidarCmd(0x20); // SCAN
                lidarPhase       = LidarPhase::Scan;
                lidarPhaseAt     = now;
                lidarLastPointMs = now;
            }
            break;
        case LidarPhase::Scan:
        {
            const unsigned long refMs = (lidarLastPointMs != 0) ? lidarLastPointMs : lidarPhaseAt;
            if (now - refMs >= 4500)
            {
                resetLidarStartup(now);
            }
            else if (lidarLastScanMs != 0 && (now - lidarLastScanMs > 1200))
            {
                lidarHz10 = 0;
            }
            break;
        }
        case LidarPhase::Fault:
            if (elapsed >= 4500) resetLidarStartup(now);
            break;
    }

    int avail = LidarSerial.available();
    if (avail > 2048)
        avail = 2048; // Drain full 460800-baud FIFO rapidly to reduce the chance of ScanReceiver losing sync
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
                    lidarPhase   = LidarPhase::Fault;
                    lidarPhaseAt = now;
                }
                else
                {
                    startC1Motor600Rpm();
                    lidarPhase   = LidarPhase::MotorDelay;
                    lidarPhaseAt = now;
                }
            }
            continue;
        }
        if (lidarPhase != LidarPhase::Scan) continue;

        ScanPoint pt{};
        if (!scanReceiver.push(b, pt)) continue;

        if (pt.distanceMm > 0.0f)
        {
            lidarLastPointMs = now;
        }

        netLink.pushLidarPoint(pt, now);

        LidarSectors completed{};
        if (lidarSectors.push(pt, completed))
        {
            if (completed.validPoints >= 12)
            {
                latestLidarSectors = completed;
                if (lidarLastScanMs != 0 && now > lidarLastScanMs)
                {
                    const unsigned long periodMs = now - lidarLastScanMs;
                    if (periodMs >= 45 && periodMs <= 1000)
                    {
                        lidarHz10 = static_cast<uint16_t>(10000ul / periodMs);
                    }
                }
                lidarLastScanMs = now;
            }
        }
    }

    // Transmit completed scan over UDP after draining UART FIFO
    netLink.flushPendingScan();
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

static RobotMode        currentMode = MODE_STOPPED;
static NetCommandPacket activeCmd{};
static unsigned long    lastCmdMs = 0;
// The PC sends DRIVE packets at 40 Hz (25 ms). 250 ms tolerates about 10 lost packets
// and stays below the Motion 2350 UART watchdog (350 ms), so the Brain stops first.
static constexpr unsigned long REMOTE_WATCHDOG_MS = 250;

static NetArmStatus  armStatus        = NetArmStatus::Idle;
static NetArmAction  pendingArmAction = NetArmAction::Clear;
static bool          armSawBusy       = false;
static unsigned long armStartedMs     = 0;

static void resetArmStatus()
{
    armStatus        = NetArmStatus::Idle;
    pendingArmAction = NetArmAction::Clear;
    armSawBusy       = false;
}

static void startArmHook(const NetCommandPacket& cmd, unsigned long now)
{
    const auto action = static_cast<NetArmAction>(cmd.armAction);
    if (action == NetArmAction::Clear)
    {
        resetArmStatus();
        if (currentMode == MODE_ARM_ACTION)
        {
            currentMode = MODE_STOPPED;
        }
        return;
    }

    // Ignore duplicate UDP retries while the same arm action is already executing
    if (armStatus == NetArmStatus::Busy && pendingArmAction == action)
    {
        return;
    }

    pendingArmAction = action;
    armStatus        = NetArmStatus::Busy;
    armSawBusy       = false;
    armStartedMs     = now;
    activeCmd        = {};
    wheels.stopImmediate();
    currentMode = MODE_ARM_ACTION;

    switch (action)
    {
        case NetArmAction::Pick:
        {
            // Camera-measured distance from the front ultrasonic sensor and optional height, both in mm
            const float distCm   = (cmd.armDistanceMm > 0) ? cmd.armDistanceMm * 0.1f : RobotConstants::PICK_TARGET_CM;
            const float heightCm = (cmd.armHeightMm > 0) ? constrain(cmd.armHeightMm * 0.1f, 1.0f, 15.0f) : -1.0f;
            if (!RobotConstants::isPickDistanceInRange(distCm))
            {
                // Rejected, not clamped: report failure without moving the arm.
                armStatus   = NetArmStatus::DoneFail;
                currentMode = MODE_STOPPED;
                Serial.printf(">>> ARM PICK rejected: dist=%.1fcm outside %.1f..%.1fcm\n", static_cast<double>(distCm),
                              static_cast<double>(RobotConstants::PICK_MIN_CM),
                              static_cast<double>(RobotConstants::PICK_MAX_CM));
                break;
            }
            if (heightCm > 0.0f)
            {
                wheels.armPickAt(distCm, heightCm);
            }
            else
            {
                wheels.armPick(distCm);
            }
            Serial.printf(">>> ARM PICK: dist=%.1fcm height=%.1fcm\n", static_cast<double>(distCm),
                          static_cast<double>(heightCm));
            break;
        }
        case NetArmAction::Drop:
        {
            // No clamp: ServoArm's IK rejects unreachable drop targets.
            const float distCm   = (cmd.armDistanceMm > 0) ? cmd.armDistanceMm * 0.1f : 16.0f;
            const float heightCm = (cmd.armHeightMm > 0) ? constrain(cmd.armHeightMm * 0.1f, 1.0f, 15.0f) : -1.0f;
            if (heightCm > 0.0f)
            {
                wheels.armDropAt(distCm, heightCm);
            }
            else
            {
                wheels.armDrop(distCm);
            }
            Serial.printf(">>> ARM DROP: dist=%.1fcm height=%.1fcm\n", static_cast<double>(distCm),
                          static_cast<double>(heightCm));
            break;
        }
        case NetArmAction::Park:
            wheels.armPark();
            Serial.println(">>> ARM PARK");
            break;
        case NetArmAction::Open:
            wheels.armOpenGripper();
            Serial.println(">>> ARM OPEN GRIPPER");
            break;
        case NetArmAction::Close:
            wheels.armCloseGripper();
            Serial.println(">>> ARM CLOSE GRIPPER");
            break;
        case NetArmAction::Ready:
            wheels.armReady();
            Serial.println(">>> ARM READY");
            break;
        case NetArmAction::Relax:
            wheels.armRelax();
            Serial.println(">>> ARM RELAX ALL");
            break;
        default: // Unknown action code from the wire (Clear is handled above)
            armStatus   = NetArmStatus::DoneFail;
            currentMode = MODE_STOPPED;
            break;
    }
}

// Expected arm state after a successful action; other actions only need "no error".
static bool armFinishedOk(ArmState st, ArmError err)
{
    bool ok = (err == ArmError::NONE);
    if (pendingArmAction == NetArmAction::Pick)
    {
        ok = ok && (st == ArmState::HOLDING);
    }
    else if (pendingArmAction == NetArmAction::Drop || pendingArmAction == NetArmAction::Park)
    {
        ok = ok && (st == ArmState::IDLE);
    }
    return ok;
}

static void updateArmHook(unsigned long now)
{
    if (currentMode != MODE_ARM_ACTION || armStatus != NetArmStatus::Busy)
    {
        return;
    }

    const unsigned long elapsed = now - armStartedMs;
    const ArmState      st      = wheels.getArmState();
    const ArmError      err     = wheels.getArmError();

    if (st == ArmState::BUSY)
    {
        armSawBusy = true;
    }

    if (!wheels.isDriverAlive(600) && elapsed >= 600)
    {
        armStatus   = NetArmStatus::DoneFail; // Motion 2350 driver offline
        currentMode = MODE_STOPPED;
        return;
    }

    if (elapsed >= 250 && err != ArmError::NONE && st != ArmState::BUSY)
    {
        armStatus   = NetArmStatus::DoneFail; // e.g. IK_UNREACHABLE
        currentMode = MODE_STOPPED;
        Serial.printf(">>> ARM FAIL: err=%u state=%u\n", static_cast<unsigned>(err), static_cast<unsigned>(st));
        return;
    }

    if (armSawBusy && st != ArmState::BUSY)
    {
        const bool ok = armFinishedOk(st, err);
        armStatus     = ok ? NetArmStatus::DoneOk : NetArmStatus::DoneFail;
        currentMode   = MODE_STOPPED;
        Serial.printf(">>> ARM DONE: ok=%d state=%u err=%u (%.1fs)\n", ok ? 1 : 0, static_cast<unsigned>(st),
                      static_cast<unsigned>(err), elapsed * 0.001);
        return;
    }

    if (!armSawBusy && elapsed >= 1500)
    {
        // Motion 2350 either already sat at the requested pose or rejected the command
        const bool ok = armFinishedOk(st, err);
        armStatus     = ok ? NetArmStatus::DoneOk : NetArmStatus::DoneFail;
        currentMode   = MODE_STOPPED;
        return;
    }

    if (elapsed >= 35000)
    {
        armStatus   = NetArmStatus::DoneFail; // Safety timeout
        currentMode = MODE_STOPPED;
    }
}

// A LiDAR scan older than this is treated as missing.
static constexpr unsigned long LIDAR_STALE_TIMEOUT_MS = 650;
// Forward/side command cap (same 0..255 units as vx/vy/omega) while LiDAR is stale:
// only the three ultrasonic sensors still see obstacles, and they cover front/left/right only.
static constexpr int16_t LIDAR_STALE_SPEED_CAP = 60;

static bool isLidarFresh(unsigned long now)
{
    return (lidarLastScanMs != 0) && (now - lidarLastScanMs <= LIDAR_STALE_TIMEOUT_MS);
}

static DirectionalClearances buildClearances(unsigned long now)
{
    DirectionalClearances c{};
    const bool            lidarFresh = isLidarFresh(now);

    if (lidarFresh)
    {
        c.frontMm = latestLidarSectors.frontMm;
        c.backMm  = latestLidarSectors.backMm;
        c.leftMm  = latestLidarSectors.leftMm;
        c.rightMm = latestLidarSectors.rightMm;
        c.spinMm  = latestLidarSectors.spinMm;
    }
    else
    {
        // Fail closed: no sensor covers the back, and spin clearance needs the full ring.
        c.backMm = 0.0f;
        c.spinMm = 0.0f;
    }

    // Fuse 3 non-blocking ultrasonic sensors continuously (OPEN_SPACE_MM = 2000 mm)
    const float usF = ultrasonics.clearanceMm(0);
    const float usL = ultrasonics.clearanceMm(1);
    const float usR = ultrasonics.clearanceMm(2);
    c.frontMm       = std::min(c.frontMm, usF);
    c.leftMm        = std::min(c.leftMm, usL);
    c.rightMm       = std::min(c.rightMm, usR);
    c.spinMm = std::min(c.spinMm, sonarSpinGap(usF, usL, usR, DEFAULT_CHASSIS.lengthMm, DEFAULT_CHASSIS.widthMm));
    return c;
}

// Non-blocking Serial Monitor parser for emergency drive stop/resume, wheel diag, and robotic arm test commands.
// Send commands terminated by newline ('\n'):
//   Drive:  x / d = stop,  w = wheel diag,  r = local demo
//   Arm:    pick <dist_cm> [height_cm],  drop <dist_cm> [height_cm],
//           ready,  park,  open,  close,  stop,  off,  <1..4>:<angle_deg>
// Builds the same command a UDP NET_CMD_ARM packet carries (distance/height in mm)
// and hands it to startArmHook().
static void startSerialArmAction(NetArmAction action, float distCm, float heightCm, unsigned long now)
{
    NetCommandPacket cmd{};
    cmd.cmdType       = NET_CMD_ARM;
    cmd.armAction     = static_cast<uint8_t>(action);
    cmd.armDistanceMm = (distCm > 0.0f) ? static_cast<int16_t>(std::lround(distCm * 10.0f)) : 0;
    cmd.armHeightMm   = (heightCm > 0.0f) ? static_cast<int16_t>(std::lround(heightCm * 10.0f)) : 0;
    startArmHook(cmd, now);
}

void handleSerialCommands(unsigned long now)
{
    static char    lineBuf[64];
    static uint8_t lineLen = 0;

    while (Serial.available() > 0)
    {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;

        if (c == '\n')
        {
            lineBuf[lineLen] = '\0';
            lineLen          = 0;

            String input(lineBuf);
            input.trim();
            input.toLowerCase();
            if (input.length() == 0) continue;

            if (input == "x" || input == "d")
            {
                wheels.stopImmediate();
                currentMode = MODE_STOPPED;
                Serial.println(">>> EMERGENCY STOP (send 'r' for local demo or reconnect PC)");
            }
            else if (input == "w")
            {
                currentMode = MODE_WHEEL_DIAG;
                wheels.startWheelDiagnostic();
                Serial.println(">>> WHEEL DIAGNOSTIC STARTED");
            }
            else if (input == "r")
            {
                currentMode = MODE_LOCAL_DEMO;
                Serial.println(">>> LOCAL DEMO STARTED");
            }
            else if (input.startsWith("pick ") || input.startsWith("drop "))
            {
                const bool isPick = input.startsWith("pick ");
                String     args   = input.substring(5);
                args.trim();

                float     distCm   = 0.0f;
                float     heightCm = -1.0f;
                const int sp       = args.indexOf(' ');
                if (sp == -1)
                {
                    distCm = args.toFloat();
                }
                else
                {
                    distCm   = args.substring(0, sp).toFloat();
                    heightCm = args.substring(sp + 1).toFloat();
                }

                // Same path as UDP NET_CMD_ARM, so armStatus and MODE_ARM_ACTION stay consistent
                startSerialArmAction(isPick ? NetArmAction::Pick : NetArmAction::Drop, distCm, heightCm, now);
            }
            else if (input == "ready")
            {
                startSerialArmAction(NetArmAction::Ready, 0.0f, -1.0f, now);
            }
            else if (input == "park")
            {
                startSerialArmAction(NetArmAction::Park, 0.0f, -1.0f, now);
            }
            else if (input == "open")
            {
                startSerialArmAction(NetArmAction::Open, 0.0f, -1.0f, now);
            }
            else if (input == "close")
            {
                startSerialArmAction(NetArmAction::Close, 0.0f, -1.0f, now);
            }
            else if (input == "stop")
            {
                wheels.stopImmediate();
                wheels.armStop();
                resetArmStatus();
                currentMode = MODE_STOPPED;
                Serial.println(">>> DRIVE & ARM STOP sent");
            }
            else if (input == "off")
            {
                startSerialArmAction(NetArmAction::Relax, 0.0f, -1.0f, now);
            }
            else if (input.indexOf(':') != -1)
            {
                const int   sep   = input.indexOf(':');
                const int   id    = input.substring(0, sep).toInt();
                const float angle = input.substring(sep + 1).toFloat();
                if (id >= 1 && id <= 4)
                {
                    wheels.stopImmediate();
                    currentMode = MODE_STOPPED;
                    wheels.armMoveJoint(static_cast<uint8_t>(id), angle);
                    Serial.printf(">>> ARM MOVE J%d -> %.1f deg\n", id, static_cast<double>(angle));
                }
            }
        }
        else if (lineLen < sizeof(lineBuf) - 1)
        {
            lineBuf[lineLen++] = c;
        }
    }
}

// =============================================================================
// 4. SETUP & MAIN REAL-TIME LOOP
// =============================================================================
static uint8_t guardMotion(int16_t& vx, int16_t& vy, int16_t& omega, const DirectionalClearances& c, bool closeApproach,
                           bool lidarStale)
{
    applyProximitySlowdown(vx, vy, c, closeApproach);
    const uint8_t bits = evaluateDirectionalSafety(vx, vy, omega, c, closeApproach);
    const bool    bx   = (bits & (SAFETY_BLOCK_FRONT | SAFETY_BLOCK_BACK)) != 0;
    const bool    by   = (bits & (SAFETY_BLOCK_LEFT | SAFETY_BLOCK_RIGHT)) != 0;
    const bool    bs   = (bits & SAFETY_BLOCK_SPIN) != 0;

    if (bx) vx = 0;
    if (by) vy = 0;
    if (bs)
    {
        omega = 0;
        // Anti-Deadlock Active Corner Escape: nudge away from close contact so robot can finish turning
        // Skipped while LiDAR is stale, because back/spin clearances are then placeholders, not measurements.
        if (!lidarStale && vx == 0 && vy == 0)
        {
            if (c.frontMm <= 60.0f && c.backMm > 220.0f)
                vx = -65;
            else if (c.backMm <= 60.0f && c.frontMm > 220.0f)
                vx = 65;
            else if (c.leftMm <= 85.0f && c.rightMm > 220.0f)
                vy = -68;
            else if (c.rightMm <= 85.0f && c.leftMm > 220.0f)
                vy = 68;
        }
    }
    if (lidarStale)
    {
        vx = constrain(vx, static_cast<int16_t>(-LIDAR_STALE_SPEED_CAP), LIDAR_STALE_SPEED_CAP);
        vy = constrain(vy, static_cast<int16_t>(-LIDAR_STALE_SPEED_CAP), LIDAR_STALE_SPEED_CAP);
    }
    wheels.brakeBlockedAxes(bx && vx == 0, by && vy == 0, bs);
    return bits;
}

void setup()
{
    Serial0.end(); // Free GPIO 43/44 for MotionSerial
    Serial.begin(115200);

    MotionSerial.setRxBufferSize(512);
    MotionSerial.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

    LidarSerial.setRxBufferSize(8192); // 8KB RX buffer prevents any overflow at 460800 baud
    LidarSerial.begin(460800, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);

    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    ultrasonics.begin();
    wheels.begin(MotionSerial);
    netLink.begin();

    // Only play a tiny boot chirp on normal power-on reset (silent if brownout occurred)
    if (esp_reset_reason() == ESP_RST_POWERON)
    {
        tone(BUZZER_PIN, 2200, 45);
    }

    lidarPhase   = LidarPhase::Boot;
    lidarPhaseAt = millis();

    Serial.println("============================================================");
    Serial.printf("ROBOT CLEANER V2.1 READY (Reset reason = %d)\n", static_cast<int>(esp_reset_reason()));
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
                if (currentMode == MODE_ARM_ACTION)
                {
                    wheels.armStop();
                    resetArmStatus();
                }
                currentMode = MODE_STOPPED;
                activeCmd   = {};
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
                startArmHook(incoming, now);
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

    // Optional USB Serial shortcuts & robotic arm bench commands
    handleSerialCommands(now);

    // 3. Evaluate directional safety & apply smooth anti-brownout wheel control
    const DirectionalClearances clearances  = buildClearances(now);
    const bool                  lidarStale  = !isLidarFresh(now);
    uint8_t                     safetyFlags = SAFETY_CLEAR;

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
            wheels.setTarget(0, 0, 0, PidControlMode::OPEN_LOOP_RAMPED);
            currentMode = MODE_STOPPED;
        }
        else
        {
            const bool closeApproach = (activeCmd.flags & NET_FLAG_CLOSE_APPROACH) != 0;

            int16_t safeVx    = activeCmd.vx;
            int16_t safeVy    = activeCmd.vy;
            int16_t safeOmega = activeCmd.omega;

            safetyFlags = guardMotion(safeVx, safeVy, safeOmega, clearances, closeApproach, lidarStale);

            const auto pidMode = activeCmd.pidMode <= 2 ? static_cast<PidControlMode>(activeCmd.pidMode)
                                                        : PidControlMode::OPEN_LOOP_RAMPED;
            wheels.setTarget(safeVx, safeVy, safeOmega, pidMode);
        }
    }
    else if (currentMode == MODE_LOCAL_DEMO)
    {
        int16_t vx = 0, vy = 0, omega = 0;
        if (clearances.frontMm > 220.0f)
        {
            vx = 100;
            if (clearances.leftMm < 260.0f && clearances.rightMm > 320.0f)
                vy = -55;
            else if (clearances.rightMm < 260.0f && clearances.leftMm > 320.0f)
                vy = 55;
        }
        else if (std::max(clearances.leftMm, clearances.rightMm) > 320.0f)
            vy = clearances.leftMm >= clearances.rightMm ? 72 : -72;
        else
            omega = (clearances.leftMm >= clearances.rightMm) ? 95 : -95;
        safetyFlags = guardMotion(vx, vy, omega, clearances, false, lidarStale);
        wheels.setTarget(vx, vy, omega, PidControlMode::OPEN_LOOP_RAMPED);
    }
    else
    {
        wheels.setTarget(0, 0, 0, PidControlMode::OPEN_LOOP_RAMPED);
    }

    // 4. Maintain 50Hz UART control stream to Cytron Motion 2350 Pro
    wheels.update();

    // 5. Stream 25Hz binary telemetry over UDP to PC Mission Control
    static unsigned long lastTelemetryMs = 0;
    if (now - lastTelemetryMs >= 40)
    {
        lastTelemetryMs = now;
        NetTelemetryPacket tel{};
        tel.robotState  = static_cast<uint8_t>(currentMode);
        tel.uptimeMs    = now;
        tel.safetyFlags = safetyFlags | (lidarStale ? SAFETY_LIDAR_STALE : 0);
        tel.pidMode     = static_cast<uint8_t>(wheels.mode());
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
            tel.usMm[i]   = static_cast<uint16_t>(constrain(std::lround(u), 0L, 2000L));
        }
        tel.lidarSectorMm[0] = static_cast<uint16_t>(constrain(std::lround(clearances.frontMm), 0L, 9999L));
        tel.lidarSectorMm[1] = static_cast<uint16_t>(constrain(std::lround(clearances.backMm), 0L, 9999L));
        tel.lidarSectorMm[2] = static_cast<uint16_t>(constrain(std::lround(clearances.leftMm), 0L, 9999L));
        tel.lidarSectorMm[3] = static_cast<uint16_t>(constrain(std::lround(clearances.rightMm), 0L, 9999L));
        tel.lidarSectorMm[4] = static_cast<uint16_t>(constrain(std::lround(clearances.spinMm), 0L, 9999L));
        tel.lidarHz10        = lidarHz10;
        tel.armStatus        = static_cast<uint8_t>(armStatus);
        netLink.sendTelemetry(tel);
    }

    // 6. Periodic human-readable USB Serial status every 1500ms
    static unsigned long lastPrintMs = 0;
    if (now - lastPrintMs >= 1500)
    {
        lastPrintMs = now;
        Serial.printf("[Mode=%u Safety=0x%02X Rst=%d] Clear(mm) F=%.0f B=%.0f L=%.0f R=%.0f | PWM=[%d,%d,%d,%d] "
                      "RPM=[%d,%d,%d,%d] | LiDAR=%.1fHz",
                      static_cast<unsigned>(currentMode), safetyFlags, static_cast<int>(esp_reset_reason()),
                      static_cast<double>(clearances.frontMm), static_cast<double>(clearances.backMm),
                      static_cast<double>(clearances.leftMm), static_cast<double>(clearances.rightMm),
                      wheels.appliedPwm(0), wheels.appliedPwm(1), wheels.appliedPwm(2), wheels.appliedPwm(3),
                      wheels.correctedRpm(0), wheels.correctedRpm(1), wheels.correctedRpm(2), wheels.correctedRpm(3),
                      lidarHz10 * 0.1);
        netLink.printStatus();
        Serial.println();
    }
}
