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

struct NtripCasterConfig
{
    String host;
    uint16_t port = 2101;
    String username;
    String password;
    String mountpoint;
    String version = "1.0";
};

struct RoverDataBrokerConfig
{
    String host;
    uint16_t port = 1883;
    String username;
    String password;
    String topic;
    bool tls = false;
};

struct RoverNtripConfig
{
    NtripCasterConfig caster;
    RoverDataBrokerConfig broker;
};

bool configureRoverNtrip(const RoverNtripConfig &settings);
void loopRoverNtrip();
bool usesDataBroker();
void serviceDataBroker(const String &serial);
bool publishRoverData(const String &serial, const uint8_t *data, size_t length);
RoverNtripStatus roverNtripStatus();

#endif
