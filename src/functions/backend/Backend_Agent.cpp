#include "functions/backend/Backend_Agent.h"
#include "functions/backend/Backend_TlsClient.h"
#include "functions/backend/Backend_Agent_Internal.h"
#include "functions/backend/Backend_Agent_Websocket.h"

#include "Prog_Config.h"
#include "functions/mqtt/MQTT_Manager.h"
#include "functions/gnss/NMEA_Receiver.h"
#include "functions/gnss/Rover_NTRIP.h"
#include "functions/backend/Device_Token.h"
#include "hardware/Connection_type.h"
#include "hardware/Sim_handler.h"
#include "hardware/Wifi_handler.h"

#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>
#include <array>
#include <cstddef>
#include <vector>
#include <ctype.h>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <cmath>

#if !defined(NATIVE_BUILD)
#include <esp_random.h>
#include <esp_system.h>

using namespace BackendAgentInternal;
#endif


namespace BackendAgentInternal
{

    constexpr size_t MAX_NMEA_PACKET = 512;
    constexpr size_t NMEA_QUEUE_LENGTH = 16;

    struct NmeaPacket
    {
        uint16_t length = 0;
        std::array<uint8_t, MAX_NMEA_PACKET> data = {};
    };

    String epochString()
    {
        if (const time_t now = time(nullptr); now > 1700000000)
        {
            return String(static_cast<unsigned long>(now));
        }
        // Before clock synchronization, report uptime seconds rather than Unix time.
        return String(millis() / 1000UL);
    }



} // namespace BackendAgentInternal

namespace
{
#if BACKEND_WEBSOCKET_ENABLED
    BackendTlsClient &backendWebsocketWifiClient()
    {
        static WiFiClient transport;
        static BackendTlsClient client(transport);
        return client;
    }
#endif
    BackendTlsClient &backendWebsocketGsmClient()
    {
        static TinyGsmClient transport(getModem(), 3);
        static BackendTlsClient client(transport);
        return client;
    }
}

void initializeBackendGsmClient()
{
    (void)backendWebsocketGsmClient();
}

BackendAgent::BackendAgent()
{
    BackendAgentTransport::setOwner(this);
    BackendAgentCommands::setOwner(this);
    BackendAgentStatus::setOwner(this);
    BackendAgentStorage::setOwner(this);
}
BackendAgent::~BackendAgent() = default;

BackendAgent &backendAgent()
{
    static BackendAgent instance;
    return instance;
}

void BackendAgent::begin()
{
    // Image verification uses shared bootloader mappings; do it once before tasks.
    firmwareSize_ = ESP.getSketchSize();
    loadPreferences();
    if (!nmeaQueue_)
    {
        nmeaQueue_ = xQueueCreate(NMEA_QUEUE_LENGTH, sizeof(NmeaPacket));
    }
#if BACKEND_WEBSOCKET_ENABLED
    if (!websocket_)
    {
        websocket_ = std::make_unique<BackendAgentWebsocket>(this);
    }
#endif
    // Initialize the WebSocket endpoint with the restored device identity and token.
    setupWebsocket();
    lastStatusMs_ = 0;
    lastControlCheckMs_ = millis();
    statusDirty_ = true;
}

void BackendAgent::setAgentState(const String &state)
{
    agentState_ = state;
    agentState_.toLowerCase();
    markStatusDirty();
}

String BackendAgentTransport::normalAgentState() const
{
    if (owner_->stationLock_.all)
        return "locked";
    if (owner_->provisioned_)
        return "online";
    if (!owner_->licenseValid_)
        return "awaiting_license";
    return "unprovisioned";
}

void BackendAgentTransport::markStatusDirty()
{
    owner_->statusDirty_ = true;
}

String BackendAgentTransport::statusTopic() const
{
    return String("pi/devices/") + owner_->serialNumber_ + "/status";
}

String BackendAgentTransport::rawDataTopic() const
{
    return String("device/") + owner_->serialNumber_ + "/raw_data";
}

String BackendAgentTransport::commandTopic() const
{
    return String("pi/devices/") + owner_->serialNumber_ + "/command";
}

String BackendAgentTransport::controlAckTopic() const
{
    return String("pi/devices/") + owner_->serialNumber_ + "/control_ack";
}

bool BackendAgent::mqttConnected() const
{
    return mqttConnected_ && mqttClient().connected();
}

bool BackendAgent::websocketConnected() const
{
    return websocketConnected_ && websocket_ && websocket_->connected();
}

void BackendAgent::publishStatus(bool force)
{
    if (serialNumber_.isEmpty())
        return;
    if (statusDirty_)
        force = true;
    if (!force && millis() - lastStatusMs_ < BACKEND_STATUS_INTERVAL_MS)
    {
        return;
    }
    statusDirty_ = false;
    if (statusSequence_ == 0)
        controlPlaneArmedMs_ = millis();
    lastStatusMs_ = millis();
    ++statusSequence_;
    const auto payload = buildStatusPayload();
    if (payload.isEmpty())
    {
        Serial.println("[BACKEND][ERROR] Cannot build complete status payload");
        return;
    }
    auto delivered = false;
    if (mqttConnected())
    {
        delivered = mqttClient().publish(statusTopic().c_str(), payload.c_str(), true);
        if (!delivered || !statusPublishConfirmed_)
        {
            Serial.printf("[BACKEND][MQTT] STATUS %s topic=%s bytes=%u\n",
                          delivered ? "SENT" : "FAILED", statusTopic().c_str(), payload.length());
        }
        statusPublishConfirmed_ = delivered;
    }
    if (!delivered && websocketConnected())
    {
        DynamicJsonDocument status(STATUS_DOCUMENT_SIZE + 2048);
        DynamicJsonDocument message(STATUS_DOCUMENT_SIZE + 2048);
        if (deserializeJson(status, payload) != DeserializationError::Ok || !status.is<JsonObject>())
            return;
        message["type"] = "heartbeat";
        message["payload"] = status.as<JsonObjectConst>();
        String websocketPayload;
        serializeJson(message, websocketPayload);
        delivered = websocket_->sendText(websocketPayload);
        if (delivered)
            Serial.println("[BACKEND][WebSocket] STATUS sent as MQTT fallback.");
    }
}

String BackendAgent::lwtPayload() const
{
    return buildLwtPayload();
}

bool BackendAgent::sendWebsocketMessage(const String &message)
{
    return websocketConnected() && websocket_->sendText(message);
}

void BackendAgent::onMqttConnected()
{
    mqttConnected_ = true;
    statusPublishConfirmed_ = false;
    Serial.println("[BACKEND][MQTT] Kenh MQTT san sang nhan lenh.");
    publishStatus(true);
}

void BackendAgent::onNetworkChanged()
{
    onMqttDisconnected();
    statusDirty_ = true;
    refreshWebsocket();
}

void BackendAgent::onMqttDisconnected()
{
    mqttConnected_ = false;
}

void BackendAgent::enqueueNmea(const uint8_t *data, size_t length)
{
    if (!nmeaQueue_ || !data || length == 0)
        return;
    NmeaPacket packet;
    packet.length = static_cast<uint16_t>(min(length, MAX_NMEA_PACKET - 1));
    memcpy(packet.data.data(), data, packet.length);
    packet.data[packet.length] = 0;
    if (xQueueSend(nmeaQueue_, &packet, 0) != pdTRUE)
    {
        NmeaPacket discarded;
        xQueueReceive(nmeaQueue_, &discarded, 0);
        xQueueSend(nmeaQueue_, &packet, 0);
    }
}

void BackendAgentTransport::drainDataQueues()
{
    NmeaPacket nmea;
    while (owner_->nmeaQueue_ && xQueueReceive(owner_->nmeaQueue_, &nmea, 0) == pdTRUE)
    {
        auto delivered = false;
        if (owner_->mqttConnected())
        {
            delivered = mqttClient().publish(owner_->rawDataTopic().c_str(), nmea.data.data(), nmea.length);
        }
        if (!delivered && owner_->websocketConnected())
        {
            DynamicJsonDocument message(1024);
            message["type"] = "event";
            message["event_type"] = "gnss.nmea";
            message["payload"]["nmea"] = reinterpret_cast<const char *>(nmea.data.data());
            String serialized;
            serializeJson(message, serialized);
            delivered = owner_->websocket_->sendText(serialized);
        }
        if (!delivered)
        {
            // Preserve telemetry across a short transport outage; the queue
            // has a bounded size and enqueueNmea() drops the oldest item when
            // it is full.
            xQueueSendToFront(owner_->nmeaQueue_, &nmea, 0);
            break;
        }
    }

}

void BackendAgentTransport::setupWebsocket() const
{
#if BACKEND_WEBSOCKET_ENABLED
    if (!owner_->websocket_)
        return;
    String baseUrl = owner_->websocketUrl_;
    if (baseUrl.isEmpty())
        baseUrl = String("wss://") + BACKEND_HOST + ":" + BACKEND_WEBSOCKET_PORT;
    if (!baseUrl.startsWith("wss://"))
        return;
    const size_t authorityStart = 6;
    const int pathStart = baseUrl.indexOf('/', authorityStart);
    const String authority = pathStart < 0 ? baseUrl.substring(authorityStart) : baseUrl.substring(authorityStart, pathStart);
    const String path = String("/ws/agent/") + owner_->serialNumber_ +
                        (owner_->deviceToken_.isEmpty() ? String() : String("?token=") + urlEncode(owner_->deviceToken_));
    const int portSeparator = authority.lastIndexOf(':');
    String host = portSeparator < 0 ? authority : authority.substring(0, portSeparator);
    const uint16_t port = portSeparator < 0 ? 443 : static_cast<uint16_t>(authority.substring(portSeparator + 1).toInt());
    if (host.isEmpty() || port == 0)
        return;
    if (isWifiConnection())
    {
        owner_->websocket_->begin(host, port, path, backendWebsocketWifiClient());
    }
    else
    {
        owner_->websocket_->begin(host, port, path, backendWebsocketGsmClient());
    }
#endif
}

void BackendAgentTransport::refreshWebsocket()
{
    if (!owner_->websocket_)
        return;
    owner_->websocket_->disconnect(false);
    owner_->setupWebsocket();
}

void BackendAgentTransport::loopWebsocket() const
{
#if BACKEND_WEBSOCKET_ENABLED
    if (owner_->websocket_)
        owner_->websocket_->loop();
#endif
}

void BackendAgent::loop()
{
    if (!websocket_)
        setupWebsocket();
    loopWebsocket();
    loopRoverNtrip();
    drainDataQueues();
    publishStatus(false);
}

void BackendAgentTransport::handleControlAck(const String &source, const String &message, bool retained)
{
    if (retained)
        return;
    DynamicJsonDocument doc(4096);
    if (deserializeJson(doc, message) != DeserializationError::Ok)
        return;
    if (doc["type"] != "control_plane_ack")
        return;
    if (doc["status_boot_id"].as<String>() != owner_->statusBootId_)
        return;
    if (doc["serial"].as<String>() != owner_->serialNumber_)
        return;
    const int32_t sequence = doc["status_sequence"] | -1;
    if (sequence < 0)
        return;
    if (source == "mqtt")
    {
        if (sequence > owner_->lastMqttAckSequence_)
        {
            owner_->lastMqttAckSequence_ = sequence;
            owner_->lastMqttAckMs_ = millis();
        }
    }
    else
    {
        if (sequence > owner_->lastWebsocketAckSequence_)
        {
            owner_->lastWebsocketAckSequence_ = sequence;
            owner_->lastWebsocketAckMs_ = millis();
        }
    }
}

void BackendAgent::onMqttMessage(const char *topic, const uint8_t *payload, size_t length)
{
    if (!topic || !payload || length == 0)
        return;
    const String topicString(topic);
    String message;
    message.reserve(length + 1);
    for (size_t i = 0; i < length; ++i)
        message += static_cast<char>(payload[i]);

    if (topicString == controlAckTopic())
    {
        handleControlAck("mqtt", message, false);
        return;
    }
    if (topicString == commandTopic() || topicString == String("pi/devices/") + serialNumber_ + "/commands" || topicString == String("pi/device/") + serialNumber_ + "/command")
    {
        handleCommand("mqtt", message);
    }
}

void BackendAgentTransport::handleWebsocketText(const String &message)
{
    DynamicJsonDocument envelope(4096);
    if (deserializeJson(envelope, message) != DeserializationError::Ok)
        return;
    if (envelope["type"] == "control_plane_ack")
    {
        owner_->handleControlAck("websocket", message, false);
        return;
    }
    owner_->handleCommand("websocket", message);
}


bool backendDeviceLocked(uint8_t serverId) { return serverId == 0 ? backendAgent().isLocked() : backendAgent().isServerLocked(serverId); }
bool backendControlPlaneFailOpen() { return backendAgent().controlPlaneFailOpen(); }
bool backendDeviceProvisioned() { return backendAgent().isProvisioned(); }
bool backendLicenseValid() { return backendAgent().licenseValid(); }
