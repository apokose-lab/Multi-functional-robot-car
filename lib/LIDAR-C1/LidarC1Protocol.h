#pragma once
#include <cstdint>
#include <cstddef>

enum class HealthStatus : std::uint8_t
{
    Good    = 0,
    Warning = 1,
    Error   = 2
};

struct HealthReply
{
    HealthStatus  status;
    std::uint16_t errorCode;
};

bool parseHealthReply(const std::uint8_t* bytes, std::size_t size, HealthReply& reply);

class HealthReplyReceiver
{
public:
    bool push(std::uint8_t byte, HealthReply& reply);

private:
    static constexpr std::size_t packetSize = 10;
    std::uint8_t                 buffer[packetSize]{};
    std::size_t                  bytesReceived = 0;
};

struct ScanPoint
{
    float        angleDeg;
    float        distanceMm;
    std::uint8_t quality;
    bool         newRotation;
};

bool parseScanPoint(const std::uint8_t* bytes, std::size_t size, ScanPoint& point);

// Byte-stream receiver for the standard-scan response.
//
// A 5-byte sample carries only weak framing (two complementary flag bits and one
// check bit), so after a lost UART byte a shifted window can still parse as a
// valid sample. The receiver therefore also checks that consecutive samples are
// plausible: the angle increases, except on a rotation start, and two rotation
// starts never follow each other. A sample that fails either check drops the
// receiver out of alignment; it then slides one byte at a time and emits nothing
// until samplesToRelock consecutive plausible samples have been seen at one
// alignment. Directly after the descriptor the alignment is trusted, so a clean
// stream yields every sample from the first one.
class ScanReceiver
{
public:
    bool push(std::uint8_t byte, ScanPoint& point);

private:
    static constexpr std::size_t sampleSize = 5;
    // Enough to make a chance match at a wrong alignment unlikely while losing
    // only a few samples (a few degrees of one rotation) per resync.
    static constexpr std::size_t samplesToRelock = 3;

    bool isPlausibleAfterPrevious(const ScanPoint& next) const;
    void slideWindowByOneByte();

    std::size_t  descriptorBytesReceived = 0;
    std::uint8_t sample[sampleSize]{};
    std::size_t  sampleBytesReceived = 0;
    bool         aligned             = true;
    std::size_t  plausibleRun        = 0;
    bool         hasPrevious         = false;
    ScanPoint    previous{};
};
