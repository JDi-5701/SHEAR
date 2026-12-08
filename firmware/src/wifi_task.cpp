/*
 * Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
 * Released under the Apache License, Version 2.0.
 */

#include "wifi_task.h"
#include <IPAddress.h>
#include "WiFi.h"

// Network configuration — replace with your own values.
IPAddress ip(192, 168, 1, 200);        // ESP32 static IP
IPAddress server(192, 168, 1, 100);    // host PC running the ROS 2 teleop node
uint16_t serverPort = 5001;
uint16_t localPort = 5000;
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
const char* ssid = "YOUR_SSID";
const char* password = "YOUR_PASSWORD";



WifiTask::WifiTask(const uint8_t task_core, MotorTask& motor_task) 
    : Task("Wifi", 3000, 1, task_core),
      motor_task_(motor_task) {
}

void WifiTask::sendActualKnobState(const MotorMsg& msg) {
    if (udp.beginPacket(server, serverPort)) {
        udp.write((uint8_t*)&msg, sizeof(MotorMsg));
        if (!udp.endPacket()) {
            Serial.println("UDP send failed");
        }
    }
}

void WifiTask::receiveUdpForce() {
    int packetSize = udp.parsePacket();
    
    if (packetSize > 0) {
        if (packetSize == sizeof(ForceMsg)) { 
            ForceMsg msg;
            udp.read((uint8_t*)&msg, sizeof(ForceMsg));

            motor_task_.projected_force_cmd = msg.force_cmd;
            motor_task_.force_timestamp = micros();
        } else {
            udp.flush();
        }
    }
}

void WifiTask::setupWiFi() {
    Serial.println("Connecting to WiFi...");
    WiFi.disconnect();
    WiFi.mode(WIFI_STA);
    WiFi.config(ip, gateway, subnet);
    WiFi.begin(ssid, password);
 
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("\nConnected! SSID: %s, IP: %s\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
        if (udp.begin(localPort)) {
            Serial.printf("UDP initialized on port %d\n", localPort);
        }
    } else {
        Serial.println("\nWiFi connection failed.");
    }
}

void WifiTask::run() {
    setupWiFi();
    
    for(;;) {
        if (WiFi.status() != WL_CONNECTED) {
            setupWiFi();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
    
        MotorMsg msg;
        msg.knob_state = motor_task_.knob_state;

        sendActualKnobState(msg);
        receiveUdpForce();

        // Host communication at ~80 Hz
        vTaskDelay(pdMS_TO_TICKS(12)); 
    }
}

WifiTask::~WifiTask() {
    udp.stop();
}