#ifndef BACKEND_AGENT_H
#define BACKEND_AGENT_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include "functions/backend/Station_Lock.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <memory>

class BackendAgentWebsocket;
class BackendAgent;
void initializeBackendGsmClient();
struct GnssTelemetrySnapshot;

struct BackendAgentIdentityState
{
    String serialNumber_;
    String agentState_ = "initializing";
    String deviceName_;
    String licenseToken_;
    String deviceToken_;
    String commandSigningKey_;
    String websocketUrl_;
    bool provisioned_ = false;
    StationLock stationLock_;
    bool licenseValid_ = false;
};

struct BackendAgentControlState
{
    bool mqttConnected_ = false;
    bool websocketConnected_ = false;
    bool controlPlaneFailOpen_ = false;
    volatile bool statusDirty_ = false;
    uint32_t lastStatusMs_ = 0;
    uint32_t firmwareSize_ = 0;
    bool statusPublishConfirmed_ = false;
    uint32_t controlPlaneArmedMs_ = 0;
    uint32_t lastControlCheckMs_ = 0;
    uint32_t lastMqttAckMs_ = 0;
    uint32_t lastWebsocketAckMs_ = 0;
    uint32_t recoveryStartedMs_ = 0;
    int32_t lastMqttAckSequence_ = -1;
    int32_t lastWebsocketAckSequence_ = -1;
    int32_t statusSequence_ = 0;
    int32_t failOpenEntrySequence_ = -1;
};

struct BackendAgentSurveyState
{
    String statusBootId_;
};

struct BackendAgentRuntimeState
{
    QueueHandle_t nmeaQueue_ = nullptr;
    std::unique_ptr<BackendAgentWebsocket> websocket_;
};

class BackendAgentState
    : protected BackendAgentIdentityState,
      protected BackendAgentControlState,
      protected BackendAgentSurveyState,
      protected BackendAgentRuntimeState
{
};


class BackendAgentTransport
{
private:
    BackendAgent *owner_ = nullptr;
protected:
    void setOwner(BackendAgent *owner) { owner_ = owner; }

    String normalAgentState() const;
    void setupWebsocket() const;
    void refreshWebsocket();
    void loopWebsocket() const;
    void drainDataQueues();
    void markStatusDirty();
    String statusTopic() const;
    String rawDataTopic() const;
    String commandTopic() const;
    String controlAckTopic() const;
    void handleWebsocketText(const String &message);
    void handleControlAck(const String &source, const String &message, bool retained);
};

class BackendAgentCommands
{
private:
    BackendAgent *owner_ = nullptr;
protected:
    void setOwner(BackendAgent *owner) { owner_ = owner; }
    void handleCommand(const String &source, const String &message);
};

class BackendAgentStatus
{
private:
    BackendAgent *owner_ = nullptr;
protected:
    void setOwner(BackendAgent *owner) { owner_ = owner; }

    String buildStatusPayload() const;
    String buildPayload() const;
    String buildLwtPayload() const;
    String statusForPayload() const;
    void appendStatusFields(JsonDocument &doc, const String &status,
                            const GnssTelemetrySnapshot &gnss, uint32_t nowMs,
                            const String &timestamp) const;
    void appendSystemInfo(JsonDocument &doc, uint32_t nowMs,
                          const String &timestamp) const;
    void appendResourceInfo(JsonObject system, const String &timestamp) const;
    void appendGnssStatus(JsonDocument &doc, const GnssTelemetrySnapshot &gnss,
                          uint32_t nowMs) const;
    void appendTransportStatus(JsonDocument &doc, const GnssTelemetrySnapshot &gnss,
                               uint32_t nowMs, int32_t signal) const;
};

class BackendAgentStorage
{
private:
    BackendAgent *owner_ = nullptr;
protected:
    void setOwner(BackendAgent *owner) { owner_ = owner; }

    void loadPreferences();
    bool saveStatePreferences() const;
};

class BackendAgent
    : private BackendAgentState,
      private BackendAgentTransport,
      private BackendAgentCommands,
      private BackendAgentStatus,
      private BackendAgentStorage
{
public:
    BackendAgent();
    ~BackendAgent();
    void begin();
    void loop();

    void onMqttConnected();
    void onMqttDisconnected();
    void onNetworkChanged();
    void onMqttMessage(const char *topic, const uint8_t *payload, size_t length);
    bool sendWebsocketMessage(const String &message);

    void enqueueNmea(const uint8_t *data, size_t length);

    void publishStatus(bool force = false);
    void setAgentState(const String &state);
    String lwtPayload() const;

    const String &serial() const { return serialNumber_; }
    const String &commandSigningKey() const { return commandSigningKey_; }
    bool isLocked() const { return stationLock_.locked(); }
    bool isServerLocked(uint8_t serverId) const { return stationLock_.locked(serverId); }
    bool isProvisioned() const { return provisioned_; }
    bool licenseValid() const { return licenseValid_; }
    bool mqttConnected() const;
    bool websocketConnected() const;
    bool controlPlaneFailOpen() const { return controlPlaneFailOpen_; }

private:
    friend class BackendAgentWebsocket;
    friend class BackendAgentTransport;
    friend class BackendAgentCommands;
    friend class BackendAgentStatus;
    friend class BackendAgentStorage;
};

BackendAgent &backendAgent();

// Expose device permissions and fail-open state to network transports.
bool backendDeviceLocked(uint8_t serverId = 0);
bool backendControlPlaneFailOpen();
bool backendDeviceProvisioned();
bool backendLicenseValid();

#endif // BACKEND_AGENT_H
