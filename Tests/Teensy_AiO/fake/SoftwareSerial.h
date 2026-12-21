// SoftwareSerial.h - minimal stub for the PC test harness (Tests/Teensy_AiO).
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "Arduino.h"

class SoftwareSerial : public Stream
{
public:
    SoftwareSerial(uint8_t /*rxPin*/, uint8_t /*txPin*/) {}
    void begin(uint32_t /*baud*/) {}
    void end() {}
    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    void flush() override {}
    size_t write(uint8_t /*b*/) override { return 1; }
    using Print::write;
};
