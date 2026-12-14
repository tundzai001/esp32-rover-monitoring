#ifndef ROVER_NTRIP_H
#define ROVER_NTRIP_H

#include <Arduino.h>

struct RoverNtripStatus
{
    String version;
    String broker;
    uint16_t brokerPort;
    bool dataConnected;
    bool dataTls;
    bool configured = false;
    bool connected = false;
    uint32_t correctionBytes = 0;
    String state;
    String host;
    uint16_t port = 2101;
    String mountpoint;
    bool usernameConfigured = false;
    bool passwordConfigured = false;
};

bool configureRoverNtrip(const String &host, uint16_t port, const String &username,
                         const String &password, const String &mountpoint, const String &version, const String &broker, uint16_t brokerPort, const String &mqttUser, const String &mqttPass, const String &topic, bool dataTls);
void loopRoverNtrip();
bool usesDataBroker();
void serviceDataBroker(const String &serial);
bool publishRoverData(const String &serial, const uint8_t *data, size_t length);
RoverNtripStatus roverNtripStatus();

#endif
