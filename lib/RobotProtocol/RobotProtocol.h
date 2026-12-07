#pragma once
#include <Arduino.h>

/**
 * @file RobotProtocol.h
 * @brief Binary UART communication protocol shared between the ESP32-S3 Brain
 *        and the Cytron Motion 2350 Pro (RP2350) Motor & Robotic Arm Driver board.
 *
 * Packet architecture:
 *   - ControlPacket (14 bytes, 0xAA 0x55):        ESP32-S3 Brain  --->  Motion 2350 Pro (50Hz motor stream)
 *   - ArmCommandPacket (14 bytes, 0xCC 0x77):     ESP32-S3 Brain  --->  Motion 2350 Pro (on-demand arm commands)
 *   - MotionFeedbackPacket (26 bytes, 0xBB 0x66): Motion 2350 Pro --->  ESP32-S3 Brain  (25Hz motor + arm status)
 *
 * Every packet uses a 2-byte sync header, a protocol version byte, 1-byte packing
 * (no struct padding), and a trailing 8-bit XOR checksum to detect UART transmission errors.
 * The parsers drop packets whose version differs from UART_PROTOCOL_VERSION, so a Brain and
 * a Motion 2350 Pro flashed from different protocol revisions do not act on each other's data.
 */

// Increment whenever a UART packet layout or meaning changes; flash both boards together.
constexpr uint8_t UART_PROTOCOL_VERSION = 1;

// Arm command opcodes sent in ArmCommandPacket::cmd
enum class ArmCommandType : uint8_t
{
    NONE          = 0,
    PICK          = 1, // param1 = distance_cm (from front US), param2 = height_cm (<= 0 uses default 3.0 cm)
    DROP          = 2, // param1 = distance_cm (from front US), param2 = height_cm (<= 0 uses default 3.0 cm)
    READY         = 3, // Unfold bottom-up to READY pose (J1=90, J2=90, J3=90)
    PARK          = 4, // Open gripper & fold top-down to rest pose (all joints auto-release)
    OPEN_GRIPPER  = 5, // Open gripper (J4 -> GRIP_OPEN, auto-releases)
    CLOSE_GRIPPER = 6, // Close gripper (J4 -> GRIP_CLOSE, holds gripping torque)
    MOVE_JOINT    = 7, // joint_id = 1..4, param1 = target_angle_deg
    STOP          = 8, // Stop all arm motion immediately
    RELAX_ALL     = 9  // Stop motion and immediately cut PWM (0% duty) on all 5 servos
};

// High-level robotic arm states reported in MotionFeedbackPacket::arm_state
enum class ArmState : uint8_t
{
    IDLE     = 0, // Safely parked at rest with gripper open/relaxed (wheels UNLOCKED)
    BUSY     = 1, // Actively moving joints (wheels SAFETY-LOCKED)
    HOLDING  = 2, // Safely parked in carry/rest pose with gripper closed holding object (wheels UNLOCKED)
    DEPLOYED = 3  // Stationary in an extended/manual pose (wheels SAFETY-LOCKED until PARK/RELAX)
};

// Result / error code for the most recent arm command reported in MotionFeedbackPacket::arm_error
enum class ArmError : uint8_t
{
    NONE           = 0, // Last command succeeded
    IK_UNREACHABLE = 1, // Requested (distance, height) is outside the 3-DOF arm workspace / joint limits
    INVALID_PARAM  = 2, // Invalid joint ID or malformed parameter
    BUSY_REJECTED  = 3  // Command rejected because another pick/drop sequence is still running
};

// Force 1-byte struct alignment so binary layouts match identically on ESP32-S3 and RP2350
#pragma pack(push, 1)

/**
 * @brief Motion command packet sent from ESP32-S3 Brain -> Motion 2350 Pro over UART (14 bytes).
 */
struct ControlPacket
{
    uint8_t header1    = 0xAA; // Sync byte 1
    uint8_t header2    = 0x55; // Sync byte 2
    uint8_t version    = UART_PROTOCOL_VERSION;
    uint8_t pid_enable = 1; // Control mode: 1 = Closed-loop PID (target_val is RPM), 0 = Open-loop raw PWM (-255..255)
    int16_t target_val[4];  // Wheel setpoints for [M1: Front-Left, M2: Front-Right, M3: Rear-Left, M4: Rear-Right]
    uint8_t buzzer_cmd = 0; // Buzzer trigger: 1 = Emit a short beep on Motion 2350 Pro, 0 = Silent
    uint8_t checksum   = 0; // 8-bit XOR checksum of all preceding bytes in this struct
};

/**
 * @brief Robotic arm command packet sent from ESP32-S3 Brain -> Motion 2350 Pro over UART (14 bytes).
 */
struct ArmCommandPacket
{
    uint8_t header1  = 0xCC; // Sync byte 1
    uint8_t header2  = 0x77; // Sync byte 2
    uint8_t version  = UART_PROTOCOL_VERSION;
    uint8_t cmd      = 0;    // ArmCommandType opcode
    uint8_t joint_id = 0;    // Target joint (1..4) for MOVE_JOINT; 0 otherwise
    float   param1   = 0.0f; // distance_cm (PICK/DROP) or angle_deg (MOVE_JOINT)
    float   param2   = 0.0f; // height_cm (PICK/DROP; <= 0 uses default height on Motion 2350 Pro)
    uint8_t checksum = 0;    // 8-bit XOR checksum of all preceding bytes in this struct
};

/**
 * @brief Telemetry feedback packet sent from Motion 2350 Pro -> ESP32-S3 Brain over UART (26 bytes).
 */
struct MotionFeedbackPacket
{
    uint8_t  header1 = 0xBB; // Sync byte 1
    uint8_t  header2 = 0x66; // Sync byte 2
    uint8_t  version = UART_PROTOCOL_VERSION;
    int16_t  actual_pwm[4]; // Current PWM duty cycle (-255..255) applied to motors [M1..M4]
    int16_t  actual_rpm[4]; // Current wheel rotational speed (RPM) measured by encoders [M1..M4]
    uint32_t uptime_ms = 0; // Motion 2350 Pro system uptime in milliseconds
    uint8_t  arm_state = 0; // Current ArmState reported by the robotic arm controller
    uint8_t  arm_error = 0; // Last ArmError code from the robotic arm controller
    uint8_t  checksum  = 0; // 8-bit XOR checksum of all preceding bytes in this struct
};

#pragma pack(pop)

static_assert(sizeof(ControlPacket) == 14, "ControlPacket wire size changed");
static_assert(sizeof(ArmCommandPacket) == 14, "ArmCommandPacket wire size changed");
static_assert(sizeof(MotionFeedbackPacket) == 26, "MotionFeedbackPacket wire size changed");

/**
 * @brief Computes an 8-bit XOR checksum over all bytes of a packet excluding the final checksum byte.
 * @tparam T Packet struct type whose last byte is `checksum`.
 * @param pkt Packet instance to checksum.
 * @return 8-bit XOR checksum value.
 */
template <typename T> inline uint8_t calculateChecksum(const T& pkt)
{
    const uint8_t* ptr    = reinterpret_cast<const uint8_t*>(&pkt);
    uint8_t        xorSum = 0;
    for (size_t i = 0; i < sizeof(T) - 1; i++)
    {
        xorSum ^= ptr[i];
    }
    return xorSum;
}

/**
 * @brief True if the packet's checksum matches and it was built with this UART_PROTOCOL_VERSION.
 */
template <typename T> inline bool isAcceptablePacket(const T& pkt)
{
    return pkt.checksum == calculateChecksum(pkt) && pkt.version == UART_PROTOCOL_VERSION;
}

/**
 * @brief Populates the packet's checksum field and transmits the binary struct over UART.
 * @tparam T Packet struct type whose last byte is `checksum`.
 * @param serialPort Target Arduino Stream/HardwareSerial interface.
 * @param pkt        Packet to finalize and send.
 */
template <typename T> inline void sendPacket(Stream& serialPort, T& pkt)
{
    pkt.checksum = calculateChecksum(pkt);
    serialPort.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(T));
}

/**
 * @brief Non-blocking byte-by-byte state machine parser for fixed-size binary UART packets.
 *        Synchronizes on a 2-byte header (H1, H2) and validates the XOR checksum before accepting data.
 *
 * @tparam T   Packet struct type (must end with a 1-byte `checksum` field).
 * @tparam H1  Expected first sync header byte.
 * @tparam H2  Expected second sync header byte.
 */
template <typename T, uint8_t H1, uint8_t H2> class PacketParser
{
public:
    /**
     * @brief Reads all currently available bytes from serialPort and decodes complete valid packets.
     * @param serialPort Incoming UART/Serial stream.
     * @param outPkt     Output struct populated only when a complete packet passes checksum validation.
     * @return true if a valid packet was decoded during this call; false otherwise.
     */
    bool readFrom(Stream& serialPort, T& outPkt)
    {
        while (serialPort.available() > 0)
        {
            uint8_t b = serialPort.read();
            if (idx_ == 0)
            {
                // Wait for the first sync byte
                if (b == H1)
                {
                    buf_[idx_++] = b;
                }
            }
            else if (idx_ == 1)
            {
                // Verify the second sync byte (preserve alignment if H1 repeats back-to-back)
                if (b == H2)
                {
                    buf_[idx_++] = b;
                }
                else if (b == H1)
                {
                    idx_ = 1;
                }
                else
                {
                    idx_ = 0;
                }
            }
            else
            {
                // Collect payload bytes until the full struct size is buffered
                buf_[idx_++] = b;
                if (idx_ == sizeof(T))
                {
                    idx_ = 0;
                    T candidate;
                    memcpy(&candidate, buf_, sizeof(T));
                    // Accept packet only if the checksum and protocol version match
                    if (isAcceptablePacket(candidate))
                    {
                        outPkt = candidate;
                        return true;
                    }
                }
            }
        }
        return false;
    }

private:
    uint8_t buf_[sizeof(T)];
    size_t  idx_ = 0;
};

/**
 * @brief Result returned by DualPacketParser::readFrom() indicating which packet type was decoded.
 */
enum class DualPacketResult : uint8_t
{
    NONE     = 0,
    PACKET_A = 1,
    PACKET_B = 2
};

/**
 * @brief Non-blocking single-stream demux parser for two fixed-size binary packet types
 *        sharing the same UART port (e.g., ControlPacket 0xAA/0x55 and ArmCommandPacket 0xCC/0x77).
 *        Prevents payload bytes of one packet from being misinterpreted as the header of the other.
 */
template <typename TA, uint8_t HA1, uint8_t HA2, typename TB, uint8_t HB1, uint8_t HB2> class DualPacketParser
{
public:
    DualPacketResult readFrom(Stream& serialPort, TA& outA, TB& outB)
    {
        while (serialPort.available() > 0)
        {
            uint8_t b = serialPort.read();

            if (active_ == ActiveType::NONE)
            {
                if (b == HA1)
                {
                    active_ = ActiveType::TYPE_A;
                    buf_[0] = b;
                    idx_    = 1;
                }
                else if (b == HB1)
                {
                    active_ = ActiveType::TYPE_B;
                    buf_[0] = b;
                    idx_    = 1;
                }
            }
            else if (idx_ == 1)
            {
                uint8_t expectedH2 = (active_ == ActiveType::TYPE_A) ? HA2 : HB2;
                if (b == expectedH2)
                {
                    buf_[idx_++] = b;
                }
                else if (b == HA1)
                {
                    active_ = ActiveType::TYPE_A;
                    buf_[0] = b;
                    idx_    = 1;
                }
                else if (b == HB1)
                {
                    active_ = ActiveType::TYPE_B;
                    buf_[0] = b;
                    idx_    = 1;
                }
                else
                {
                    active_ = ActiveType::NONE;
                    idx_    = 0;
                }
            }
            else
            {
                buf_[idx_++]             = b;
                const size_t expectedLen = (active_ == ActiveType::TYPE_A) ? sizeof(TA) : sizeof(TB);
                if (idx_ == expectedLen)
                {
                    const ActiveType completed = active_;
                    active_                    = ActiveType::NONE;
                    idx_                       = 0;

                    if (completed == ActiveType::TYPE_A)
                    {
                        TA candidate;
                        memcpy(&candidate, buf_, sizeof(TA));
                        if (isAcceptablePacket(candidate))
                        {
                            outA = candidate;
                            return DualPacketResult::PACKET_A;
                        }
                    }
                    else
                    {
                        TB candidate;
                        memcpy(&candidate, buf_, sizeof(TB));
                        if (isAcceptablePacket(candidate))
                        {
                            outB = candidate;
                            return DualPacketResult::PACKET_B;
                        }
                    }
                }
            }
        }
        return DualPacketResult::NONE;
    }

private:
    enum class ActiveType : uint8_t
    {
        NONE   = 0,
        TYPE_A = 1,
        TYPE_B = 2
    };
    static constexpr size_t MAX_BUF = (sizeof(TA) > sizeof(TB)) ? sizeof(TA) : sizeof(TB);

    uint8_t    buf_[MAX_BUF];
    size_t     idx_    = 0;
    ActiveType active_ = ActiveType::NONE;
};
