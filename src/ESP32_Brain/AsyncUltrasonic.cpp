#include "AsyncUltrasonic.h"

#ifndef ARDUINO_ISR_ATTR
#define ARDUINO_ISR_ATTR
#endif

AsyncUltrasonicArray* AsyncUltrasonicArray::s_instance = nullptr;

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::handleEdge(uint8_t idx)
{
    Channel& ch = channels_[idx];
    const uint32_t t = micros();
    if (digitalRead(ch.echoPin) == HIGH)
    {
        ch.riseUs = t;
        ch.waitingFall = true;
    }
    else if (ch.waitingFall)
    {
        ch.pulseUs = t - ch.riseUs;
        ch.waitingFall = false;
        ch.echoDone = true;
    }
}

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::isr0()
{
    if (s_instance != nullptr)
    {
        s_instance->handleEdge(0);
    }
}

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::isr1()
{
    if (s_instance != nullptr)
    {
        s_instance->handleEdge(1);
    }
}

void ARDUINO_ISR_ATTR AsyncUltrasonicArray::isr2()
{
    if (s_instance != nullptr)
    {
        s_instance->handleEdge(2);
    }
}
