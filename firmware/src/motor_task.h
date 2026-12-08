/*
 * Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
 * Released under the Apache License, Version 2.0.
 */
#pragma once

#include <Arduino.h>
#include <SimpleFOC.h>
#include <vector>

#include "task.h"

class MotorTask : public Task<MotorTask> {
    friend class Task<MotorTask>; // Allow base Task to invoke protected run()

    public:
        MotorTask(const uint8_t task_core);
        ~MotorTask();
        float projected_force_cmd;          // Projected contact-force command from host (volts)
        int32_t knob_state;                 // Knob angular position (scaled)
        uint64_t force_timestamp;           // Timestamp of the last received force value
        float motor_torque = 0.0;           // Current torque applied to the motor
        uint64_t motor_timestamp = 0.0;     // Timestamp of the last torque value
        float motor_command = 0.0;          // Commanded motor voltage (torque command)

    protected:
        void run();

    private:

        BLDCMotor motor = BLDCMotor(7, 11.2);                       // pole pairs, phase resistance
        BLDCDriver3PWM driver = BLDCDriver3PWM(26, 27, 14, 12);     // 3-PWM + enable
        
        float computeForceFeedback(float projected_force_cmd);
};