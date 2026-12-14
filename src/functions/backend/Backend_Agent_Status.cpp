#include "functions/backend/Backend_Agent.h"
#include "functions/backend/Backend_Agent_Internal.h"
#include "functions/backend/Storage_Status.h"
#include "Prog_Config.h"
#include "functions/gnss/NMEA_Receiver.h"
#include "functions/gnss/Rover_NTRIP.h"
#include "functions/mqtt/MQTT_Manager.h"
#include "hardware/Connection_type.h"
#include "hardware/Sim_handler.h"
#include "hardware/Wifi_handler.h"

using namespace BackendAgentInternal;

String BackendAgentStatus::statusForPayload() const
{
    if (owner_->stationLock_.all)
        return "locked";
    if (owner_->provisioned_)
        return "online";
    if (!owner_->licenseValid_)
        return "awaiting_license";
    return "unprovisioned";
}

void BackendAgentStatus::appendStatusFields(JsonDocument &doc, const String &status,
                                            const GnssTelemetrySnapshot &, uint32_t,
                                            const String &timestamp) const
{
    doc["serial"] = owner_->serialNumber_;
    doc["name"] = owner_->deviceName_;
    doc["status"] = status;
    doc["version"] = AGENT_VERSION;
    doc["agent_token_fingerprint"] = tokenFingerprint(owner_->deviceToken_);
    doc["timestamp"] = timestamp.toInt();
    doc["agent_timestamp"] = timestamp.toInt();
    doc["status_boot_id"] = owner_->statusBootId_;
    doc["status_sequence"] = owner_->statusSequence_;
    doc["is_provisioned"] = owner_->provisioned_;
    doc["is_locked"] = owner_->stationLock_.all;
    doc["is_synced"] = true;
    doc["is_lte"] = isGsmConnection();
    doc["device_type"] = "rover_monitoring";
    doc["capabilities"]["rover_monitoring"] = true;
}

void BackendAgentStatus::appendSystemInfo(JsonDocument &doc, uint32_t,
                                          const String &timestamp) const
{
    JsonObject system = doc["system_info"].to<JsonObject>();
    appendResourceInfo(system, timestamp);
    appendStorageStatus(system);
    JsonObject deviceLock = system["device_lock"].to<JsonObject>();
    deviceLock["scoped"] = true;
    deviceLock["all"] = owner_->stationLock_.all;
    JsonArray lockedServers = deviceLock["locked_servers"].to<JsonArray>();
    for (uint8_t id = 1; id <= 2; ++id)
        if (owner_->isServerLocked(id))
            lockedServers.add(id);
}

void BackendAgentStatus::appendResourceInfo(JsonObject system, const String &timestamp) const
{
    JsonObject memory = system["memory"].to<JsonObject>();
    memory["free_heap_bytes"] = ESP.getFreeHeap();
    memory["total_heap_bytes"] = ESP.getHeapSize();
    JsonObject disk = system["disk"].to<JsonObject>();
    disk["firmware_bytes"] = owner_->firmwareSize_;
    disk["app_capacity_bytes"] = ESP.getSketchSize();
    system["uptime_seconds"] = millis() / 1000UL;
    system["timestamp"] = timestamp.toInt();
    const auto ntrip = roverNtripStatus();
    JsonObject ntripInfo = system["ntrip"].to<JsonObject>();
    ntripInfo["version"] = ntrip.version;
    system["data_mqtt"]["rtcm_supported"] = true;
    system["data_mqtt"]["tls_supported"] = true;
    system["data_mqtt"]["tls"] = ntrip.dataTls;
    system["data_mqtt"]["host"] = ntrip.broker;
    system["data_mqtt"]["port"] = ntrip.brokerPort;
    system["data_mqtt"]["connected"] = ntrip.dataConnected;
    ntripInfo["configured"] = ntrip.configured;
    ntripInfo["connected"] = ntrip.connected;
    ntripInfo["correction_bytes"] = ntrip.correctionBytes;
    ntripInfo["state"] = ntrip.state;
    ntripInfo["host"] = ntrip.host;
    ntripInfo["port"] = ntrip.port;
    ntripInfo["mountpoint"] = ntrip.mountpoint;
    ntripInfo["username_configured"] = ntrip.usernameConfigured;
    ntripInfo["password_configured"] = ntrip.passwordConfigured;
    JsonObject cellular = system["cellular"].to<JsonObject>();
    cellular["carrier"] = gsmProvider();
    cellular["apn"] = gsmApn();
    cellular["transport"] = isGsmConnection() ? "4G" : "Wi-Fi";
}

void BackendAgentStatus::appendGnssStatus(JsonDocument &doc, const GnssTelemetrySnapshot &gnss,
                                          uint32_t nowMs) const
{
    JsonObject stats = doc["gnss_stats"].to<JsonObject>();
    stats["nmea_packets"] = gnss.traffic.nmeaSentences;
    stats["bytes_read"] = gnss.traffic.bytesRead;
    stats["seconds_since_data"] = gnss.hasData ? (nowMs - gnss.lastDataMs) / 1000UL : 0;
}

void BackendAgentStatus::appendTransportStatus(JsonDocument &doc,
                                               const GnssTelemetrySnapshot &gnss,
                                               uint32_t nowMs, int32_t signal) const
{
    const bool mqtt = owner_->mqttConnected();
    const bool websocket = owner_->websocketConnected();
    JsonObject antenna = doc["antenna_status"].to<JsonObject>();
    const bool gnssOk = gnss.hasData && nowMs - gnss.lastDataMs <= 15000UL;
    antenna["state"] = gnssOk ? "OK" : "FAULT";
    if (!gnssOk)
        antenna["message"] = "Không nhận được dữ liệu GNSS trong 15 giây";

    JsonObject transport = doc["transport_status"].to<JsonObject>();
    transport["mqtt_connected"] = mqtt;
    transport["websocket_connected"] = websocket;
    const char *activeChannel = "none";
    if (mqtt)
        activeChannel = "mqtt";
    else if (websocket)
        activeChannel = "websocket";
    transport["active_channel"] = activeChannel;
    transport["mqtt_broker"] = readPreference("MQTT_SERVER", MQTT_SERVER);
    transport["websocket_host"] = readPreference("BACKEND_HOST", BACKEND_HOST);
    transport["control_plane_fail_open"] = owner_->controlPlaneFailOpen_;

    JsonObject control = doc["control_plane_failover"].to<JsonObject>();
    control["active"] = owner_->controlPlaneFailOpen_;
    control["stale_after_seconds"] = BACKEND_CONTROL_STALE_MS / 1000UL;
    control["recovery_after_seconds"] = BACKEND_CONTROL_RECOVERY_MS / 1000UL;
    JsonObject acks = control["last_ack_sequence"].to<JsonObject>();
    acks["mqtt"] = owner_->lastMqttAckSequence_;
    acks["websocket"] = owner_->lastWebsocketAckSequence_;

    doc["connected_via"] = isWifiConnection() ? "WIFI" : "GSM";
    doc["rssi_dbm"] = signal;
    doc["system_info"]["rssi_dbm"] = signal;
    doc["free_heap_bytes"] = ESP.getFreeHeap();
    doc["uptime_s"] = millis() / 1000UL;
}

String BackendAgentStatus::buildPayload() const
{
    JsonDocument doc;
    const GnssTelemetrySnapshot gnss = getGnssTelemetrySnapshot();
    const uint32_t nowMs = millis();
    const int32_t signal = isWifiConnection() ? WiFi.RSSI() : getModem().getSignalQuality();
    const auto timestamp = epochString();
    appendStatusFields(doc, statusForPayload(), gnss, nowMs, timestamp);
    appendSystemInfo(doc, nowMs, timestamp);
    appendGnssStatus(doc, gnss, nowMs);
    appendTransportStatus(doc, gnss, nowMs, signal);
    if (doc.overflowed())
    {
        Serial.println("[BACKEND][ERROR] Status doc allocation failed");
        return String();
    }
    String output;
    if (serializeJson(doc, output) == 0)
        return String();
    return output;
}

String BackendAgentStatus::buildStatusPayload() const
{
    return buildPayload();
}

String BackendAgentStatus::buildLwtPayload() const
{
    return buildPayload();
}
