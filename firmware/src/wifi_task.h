/*
 * Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
 * Released under the Apache License, Version 2.0.
 */
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <vector>

#include "task.h"
#include "motor_task.h"

struct MotorMsg {
    int32_t knob_state;
};

struct ForceMsg {
    float force_cmd;
};

class WifiTask : public Task<WifiTask> {
    friend class Task<WifiTask>;

public:
    WifiTask(const uint8_t task_core, MotorTask& motor_task);
    virtual ~WifiTask();

    void sendActualKnobState(const MotorMsg& msg);
protected:
    void run();

private:
    WiFiUDP udp;
    MotorTask& motor_task_;  // Reference to motor task
    
    void setupWiFi();
    void receiveUdpForce();
};