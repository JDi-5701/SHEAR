/*
 * Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
 * Released under the Apache License, Version 2.0.
 */
#include <SimpleFOC.h>
#include "motor_task.h"

static float ZERO_ELECTRICAL_OFFSET = 3.2198;
static Direction FOC_DIRECTION = Direction::CCW;
static const int MOTOR_POLE_PAIRS = 7;

// Knob zone thresholds (knob_state = 1000 * angle_from_initial)
static const int32_t THETA_ENG  = 1000;   // engagement threshold (sensing -> teleoperation)
static const int32_t THETA_MAX  = 2400;   // virtual wall (upper limit)
static const int32_t THETA_MIN  = -400;   // lower deadzone / reverse limit
// Engagement-zone vibrotactile confirmation signal (v_eng)
static const float   V_ENG_FREQ = 40.0f;  // Hz
static const float   V_ENG_AMP  = 0.01f;  // V

MotorTask::MotorTask(const uint8_t task_core) : Task("Motor", 2500, 1, task_core) {}

MotorTask::~MotorTask() {}

MagneticSensorI2C encoder = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Cone = TwoWire(0);

float MotorTask::computeForceFeedback(float projected_force_cmd) {
    // Base resistive torque from the host: projected contact force tau = gamma*(F.d) + tau_bias
    float total_v = projected_force_cmd;
    int32_t ks = knob_state;
    float t = micros() / 1000000.0f;

    if (ks < THETA_ENG) {
        // Sensing zone: render contact force only, no teleoperation, no v_eng.
        return constrain(total_v, -0.15f, 0.15f);
    }
    else if (ks <= THETA_MAX) {
        // Engagement zone: superimpose v_eng vibrotactile confirmation on the rendered torque.
        total_v += V_ENG_AMP * sinf(2.0f * PI * V_ENG_FREQ * t);
    }
    else {
        // Virtual wall: clamp at upper limit.
        total_v = 0.08f;
    }

    if (ks < THETA_MIN) {
        // Reverse limit.
        total_v = -0.08f;
    }

    // Final clamp on commanded voltage.
    return constrain(total_v, -0.15f, 0.15f);
}

void MotorTask::run() {
    Serial.println("\n--- [DEBUG] Motor Task Starting ---");

    I2Cone.begin(23, 5, 400000UL); 
    encoder.init(&I2Cone);
    
    driver.voltage_power_supply = 12;
    driver.init();
    motor.linkDriver(&driver);
    motor.linkSensor(&encoder);

    motor.voltage_limit = 3.0;   
    motor.velocity_limit = 100;  
    motor.pole_pairs = MOTOR_POLE_PAIRS;

    motor.useMonitoring(Serial);
    motor.init();
    motor.initFOC(); 

    motor.controller = MotionControlType::torque;
    motor.torque_controller = TorqueControlType::voltage;

    encoder.update(); 
    float initial_position = encoder.getAngle();

    Serial.println("--- [DEBUG] Motor Ready. Loop starting ---");
    uint32_t last_print = 0;

    while (1) {
        motor.loopFOC();
        encoder.update(); 

        float angle_to_detent_center = encoder.getAngle() - initial_position;
        knob_state = int32_t(1000 * angle_to_detent_center);

        if (fabsf(motor.shaft_velocity) > 600) {
            motor.move(0);
        } else {
            motor_command = computeForceFeedback(projected_force_cmd);
            motor.move(motor_command);
        }

        motor_torque = motor.voltage.q;
        motor_timestamp = micros();

        if (millis() - last_print > 200) {
            Serial.printf("V_In:%.2f | V_Cmd:%.2f | Knob:%ld | Vel:%.2f\n",
                          projected_force_cmd, motor_command, knob_state, motor.shaft_velocity);
            last_print = millis();
        }

        vTaskDelay(pdMS_TO_TICKS(5)); 
    }
}