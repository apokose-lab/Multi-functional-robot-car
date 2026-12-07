#pragma once

// Minimal host stand-in for the parts of Arduino.h that lib/RobotProtocol/RobotProtocol.h
// uses, so the packet parsers can be unit-tested with `pio test -e native`.
// Only the native env puts this folder on the include path.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

class Stream
{
public:
    virtual ~Stream() = default;
    virtual int available() = 0;
    virtual int read() = 0;
    virtual size_t write(const uint8_t* data, size_t len) = 0;
};

// Byte FIFO: write() appends, read() consumes from the front.
class FakeStream : public Stream
{
public:
    int available() override { return static_cast<int>(data_.size() - pos_); }
    int read() override { return pos_ < data_.size() ? data_[pos_++] : -1; }
    size_t write(const uint8_t* data, size_t len) override
    {
        data_.insert(data_.end(), data, data + len);
        return len;
    }
    void writeByte(uint8_t b) { data_.push_back(b); }

private:
    std::vector<uint8_t> data_;
    size_t pos_ = 0;
};
