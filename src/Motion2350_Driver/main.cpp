#include <Arduino.h>
#include <RobotProtocol.h>
#include <MotorPID.h>
#include <ServoArm.h>
#include <MotionPins.h>

/**
 * @file src/Motion2350_Driver/main.cpp
 * @brief Firmware entry point for the Cytron Motion 2350 Pro (RP2350) Motor & Robotic Arm Driver board.
 *
 * Responsibilities:
 *   1. Receives binary ControlPackets (0xAA 0x55) and ArmCommandPackets (0xCC 0x77)
 *      from the ESP32-S3 Brain over UART1 (GP16/GP17 @ 115200 baud).
 *   2. Executes the 50Hz (20ms) closed-loop PID + Feed-Forward motor speed controller
 *      (automatically locked/stopped whenever the robotic arm is busy or deployed).
 *   3. Executes the non-blocking 50Hz Quintic S-curve 4-DOF robotic arm controller
 *      with 2D Inverse Kinematics using native RP2350 hardware PWM on GP0..GP4.
 *   4. Enforces a 350ms communication safety watchdog (stops all motors if UART signal is lost).
 *   5. Sends MotionFeedbackPackets (actual PWM, encoder RPM, arm_state, arm_error)
 *      back to ESP32-S3 at 25Hz (40ms).
 */

// UART1 to the ESP32-S3 Brain and the onboard buzzer; values live in MotionPins.h
const uint8_t MOTION_UART_TX = MotionPins::UART_TX;
const uint8_t MOTION_UART_RX = MotionPins::UART_RX;
const uint8_t BUZZER_PIN     = MotionPins::BUZZER;

// Subsystems and single-stream dual-header UART parser
MotorPID                                                                  drivetrain;
ServoArm                                                                  arm;
DualPacketParser<ControlPacket, 0xAA, 0x55, ArmCommandPacket, 0xCC, 0x77> uartParser;

unsigned long lastPacketTime   = 0;
bool          wheelsWereLocked = false;

static const char* armStateName(ArmState s)
{
    switch (s)
    {
        case ArmState::IDLE:
            return "IDLE";
        case ArmState::BUSY:
            return "BUSY";
        case ArmState::HOLDING:
            return "HOLDING";
        case ArmState::DEPLOYED:
            return "DEPLOYED";
        default:
            return "UNKNOWN";
    }
}

/**
 * @brief Optional non-blocking USB Serial command console for standalone bench testing
 *        when the Motion 2350 Pro is connected directly to a PC over USB.
 *        Commands: pick <dist> [h], drop <dist> [h], ik <dist> [h], ready, park,
 *                  open, close, stop, off, pos, encraw, <1..4>:<angle>
 */
static void handleUsbDebugCommands()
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

            if (input == "open")
            {
                arm.cmdOpenGripper();
                Serial.println("[ARM] OPEN");
            }
            else if (input == "close")
            {
                arm.cmdCloseGripper();
                Serial.println("[ARM] CLOSE");
            }
            else if (input == "ready")
            {
                arm.cmdReady();
                Serial.println("[ARM] READY");
            }
            else if (input == "park")
            {
                arm.cmdPark();
                Serial.println("[ARM] PARK");
            }
            else if (input == "off")
            {
                arm.cmdRelaxAll();
                Serial.println("[ARM] RELAX ALL");
            }
            else if (input == "stop")
            {
                arm.stopAllMotion();
                Serial.println("[ARM] STOP");
            }
            else if (input == "encraw")
            {
                // Bench only: blocks the loop for a few seconds and ignores the Brain meanwhile
                drivetrain.runEncoderRawDiagnostic(Serial);
            }
            else if (input == "pos")
            {
                Serial.print("[ARM] State=");
                Serial.print(armStateName(arm.getState()));
                for (uint8_t i = 0; i < ServoArm::NUM_JOINTS; i++)
                {
                    Serial.print(" | J");
                    Serial.print(i + 1);
                    Serial.print(":");
                    Serial.print(arm.getJointAngle(i), 1);
                    Serial.print(arm.isJointAttached(i) ? "(ON)" : "(OFF)");
                }
                Serial.println();
            }
            else if (input.startsWith("pick ") || input.startsWith("drop ") || input.startsWith("ik "))
            {
                const bool isPick = input.startsWith("pick ");
                const bool isDrop = input.startsWith("drop ");
                String     args   = input.substring(input.indexOf(' ') + 1);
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

                const ArmIKSolution sol = arm.solveIK(distCm, heightCm);
                if (!sol.reachable)
                {
                    Serial.print("[IK] UNREACHABLE target x=");
                    Serial.print(sol.targetXCm, 1);
                    Serial.print("cm, z=");
                    Serial.print(sol.targetZCm, 1);
                    Serial.println("cm");
                }
                else
                {
                    Serial.print("[IK] OK -> J1=");
                    Serial.print(sol.j1Deg, 1);
                    Serial.print(", J2=");
                    Serial.print(sol.j2Deg, 1);
                    Serial.print(", J3=");
                    Serial.print(sol.j3Deg, 1);
                    Serial.print(" (phi=");
                    Serial.print(sol.usedPhiDeg, 1);
                    Serial.println(" deg)");

                    if (isPick)
                    {
                        arm.cmdPick(distCm, heightCm);
                        Serial.println("[ARM] PICK started");
                    }
                    else if (isDrop)
                    {
                        arm.cmdDrop(distCm, heightCm);
                        Serial.println("[ARM] DROP started");
                    }
                }
            }
            else if (input.indexOf(':') != -1)
            {
                const int   sep = input.indexOf(':');
                const int   id  = input.substring(0, sep).toInt();
                const float v   = input.substring(sep + 1).toFloat();
                if (id >= 1 && id <= 4)
                {
                    arm.cmdMoveJoint(static_cast<uint8_t>(id - 1), v);
                    Serial.print("[ARM] Move J");
                    Serial.print(id);
                    Serial.print(" -> ");
                    Serial.println(v, 1);
                }
            }
        }
        else if (lineLen < sizeof(lineBuf) - 1)
        {
            lineBuf[lineLen++] = c;
        }
    }
}

void setup()
{
    // 1. Initialize all 5 servo PWM channels at 0% duty (LOW / relaxed) immediately on boot
    arm.begin();

    // 2. Initialize H-bridge 20kHz PWM outputs and quadrature encoder interrupts for M1..M4
    drivetrain.begin();

    // 3. Play a short dual-tone startup chime to confirm the driver board booted cleanly
    pinMode(BUZZER_PIN, OUTPUT);
    tone(BUZZER_PIN, 2000, 100);
    delay(150);
    tone(BUZZER_PIN, 2500, 100);

    // 4. Start UART1 link to ESP32-S3 Brain and optional USB debug Serial
    Serial.begin(115200);
    Serial1.setTX(MOTION_UART_TX);
    Serial1.setRX(MOTION_UART_RX);
    Serial1.begin(115200);
}

void loop()
{
    // 1. Decode incoming ControlPackets (0xAA 0x55) and ArmCommandPackets (0xCC 0x77) from ESP32-S3
    ControlPacket    ctrlPkt;
    ArmCommandPacket armPkt;
    DualPacketResult res;
    while ((res = uartParser.readFrom(Serial1, ctrlPkt, armPkt)) != DualPacketResult::NONE)
    {
        lastPacketTime = millis();

        if (res == DualPacketResult::PACKET_A)
        {
            // Only apply motor targets when the robotic arm is safely parked (IDLE or HOLDING)
            if (arm.canDriveWheels())
            {
                drivetrain.setTargets(ctrlPkt.pid_enable, ctrlPkt.target_val);
            }
            else
            {
                drivetrain.stopAll();
            }

            if (ctrlPkt.buzzer_cmd == 1)
            {
                tone(BUZZER_PIN, 1800, 80);
            }
        }
        else if (res == DualPacketResult::PACKET_B)
        {
            const bool accepted = arm.handleCommandPacket(armPkt);
            if (!arm.canDriveWheels())
            {
                // Immediately halt and lock all 4 wheels the instant the arm starts moving
                drivetrain.stopAll();
                wheelsWereLocked = true;
            }
            if (!accepted && arm.getLastError() == ArmError::IK_UNREACHABLE)
            {
                // Low audible warning tone when requested target is outside arm reach
                tone(BUZZER_PIN, 900, 140);
            }
        }
    }

    // Optional standalone USB Serial console (non-blocking)
    handleUsbDebugCommands();

    // 2. Run 50Hz non-blocking robotic arm trajectory & sequential queue scheduler
    arm.update();

    // 3. Motor safety lock + 350ms communication watchdog
    //    While the arm is BUSY or DEPLOYED, keep all 4 wheels stopped and skip PID work
    //    to protect hardware and reduce CPU load. Wheels unlock once arm returns to IDLE or HOLDING.
    if (!arm.canDriveWheels())
    {
        if (!wheelsWereLocked)
        {
            drivetrain.stopAll();
            wheelsWereLocked = true;
        }
    }
    else
    {
        wheelsWereLocked = false;
        if (millis() - lastPacketTime > 350)
        {
            drivetrain.stopAll();
        }
        // Run 50Hz (20ms) encoder RPM measurement and PID / PWM motor update
        drivetrain.update(20);
    }

    // 4. Send motor telemetry + robotic arm state/error back to ESP32-S3 Brain every 40ms (25Hz)
    static unsigned long lastFB = 0;
    const unsigned long  now    = millis();
    if (now - lastFB >= 40)
    {
        lastFB                  = now;
        MotionFeedbackPacket fb = drivetrain.buildFeedbackPacket(now);
        fb.arm_state            = static_cast<uint8_t>(arm.getState());
        fb.arm_error            = static_cast<uint8_t>(arm.getLastError());
        sendPacket(Serial1, fb);
    }
}
