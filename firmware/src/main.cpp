/*
 * Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
 * Released under the Apache License, Version 2.0.
 */
#include <Arduino.h>
#include <SimpleFOC.h>

#include "motor_task.h"
#include "wifi_task.h"
#include "task.h"

static MotorTask motor_task(0);
static WifiTask wifi_task(0, motor_task);

void setup() {
    // Initialize serial communication
    Serial.begin(115200);
    delay(1000);  // Give time for serial to initialize
    Serial.println("\n\nStarting...");
    Serial.println("\n\nSHEAR haptic knob firmware starting...");
    Serial.flush();
    
    // Initialize tasks
    wifi_task.begin();
    motor_task.begin();
    
}

void loop() {
    // Not used - FreeRTOS scheduler handles task execution
}