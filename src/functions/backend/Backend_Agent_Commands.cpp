#include "functions/backend/Backend_Agent.h"
#include "functions/gnss/Rover_NTRIP.h"
#include "functions/mqtt/MQTT_Manager.h"

#include <ArduinoJson.h>
#include <mbedtls/md.h>
#include <nvs_flash.h>
#include <esp_system.h>
#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

namespace
{
void appendJsonString(String &output, const String &value)
{
    static constexpr char hex[] = "0123456789abcdef";
    output += '"';
    for (const char character : value)
    {
        const auto ch = static_cast<uint8_t>(character);
        if (ch == '"' || ch == '\\')
        {
            output += '\\';
            output += static_cast<char>(ch);
        }
        else if (ch == '\b') output += "\\b";
        else if (ch == '\f') output += "\\f";
        else if (ch == '\n') output += "\\n";
        else if (ch == '\r') output += "\\r";
        else if (ch == '\t') output += "\\t";
        else if (ch < 0x20)
        {
            output += "\\u00";
            const std::byte byte{ch};
            output += hex[std::to_integer<unsigned int>(byte >> 4)];
            output += hex[std::to_integer<unsigned int>(byte & std::byte{0x0f})];
        }
        else output += static_cast<char>(ch);
    }
    output += '"';
}

void publishCommandResult(BackendAgent *agent, const String &source, const String &commandId,
                         bool ok, const String &detail)
{
    JsonDocument result;
    result["type"] = "result";
    result["command_id"] = commandId;
    JsonObject payload = result["payload"].to<JsonObject>();
    payload["ok"] = ok;
    payload["detail"] = detail;
    if (ok)
        payload["provisioned"] = true;
    String message;
    serializeJson(result, message);
    if (source == "mqtt" && mqttClient().connected())
    {
        const auto topic = String("pi/devices/") + agent->serial() + "/events";
        mqttClient().publish(topic.c_str(), message.c_str());
    }
    else if (agent->websocketConnected())
    {
        agent->sendWebsocketMessage(message);
    }
}

void appendCanonical(String &output, JsonVariantConst value)
{
    if (value.is<JsonObjectConst>())
    {
        std::vector<String> keys;
        for (JsonPairConst item : value.as<JsonObjectConst>()) keys.emplace_back(item.key().c_str());
        std::sort(keys.begin(), keys.end());
        output += '{';
        for (size_t index = 0; index < keys.size(); ++index)
        {
            if (index) output += ',';
            appendJsonString(output, keys[index]);
            output += ':';
            appendCanonical(output, value[keys[index]]);
        }
        output += '}';
    }
    else if (value.is<JsonArrayConst>())
    {
        output += '[';
        bool first = true;
        for (JsonVariantConst item : value.as<JsonArrayConst>())
        {
            if (!first) output += ',';
            appendCanonical(output, item);
            first = false;
        }
        output += ']';
    }
    else if (value.is<const char *>() || value.is<String>())
    {
        appendJsonString(output, value.as<String>());
    }
    else
    {
        String scalar;
        serializeJson(value, scalar);
        output += scalar;
    }
}

bool isProvisionCommand(const String &type)
{
    return type == "device.provision" || type == "PROVISION_DEVICE";
}

void resetRover(BackendAgent *agent, const String &source, const String &commandId)
{
    // Erase both the default NVS partition (network/NTRIP settings) and
    // the dedicated agent_state partition (identity and device keys).
    const esp_err_t stateErased = nvs_flash_erase_partition("agent_state");
    const esp_err_t appErased = nvs_flash_erase();
    if (stateErased != ESP_OK || appErased != ESP_OK)
    {
        publishCommandResult(agent, source, commandId, false, "could not erase all NVS partitions");
        return;
    }
    publishCommandResult(agent, source, commandId, true, "all NVS partitions erased; rebooting unprovisioned");
    delay(500);
    esp_restart();
}

bool validWebsocketUrl(const String &url)
{
    return url.startsWith("wss://") && url.length() <= 512 &&
           url.indexOf('\r') < 0 && url.indexOf('\n') < 0;
}

bool verifyEnvelope(JsonObjectConst envelope, const String &key)
{
    const String supplied = envelope["signature"] | String();
    if (key.isEmpty() || supplied.length() != 64) return false;
    String canonical = "{";
    static constexpr std::array<const char *, 6> fields = {
        "command_id", "command_type", "device_id", "expires_at", "issued_at", "payload"};
    bool first = true;
    for (const char *field : fields)
    {
        if (envelope[field].isUnbound()) return false;
        if (!first) canonical += ',';
        appendJsonString(canonical, String(field));
        canonical += ':';
        appendCanonical(canonical, envelope[field]);
        first = false;
    }
    canonical += '}';
    const auto *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!info) return false;
    std::array<uint8_t, 32> digest{};
    if (mbedtls_md_hmac(info, reinterpret_cast<const uint8_t *>(key.c_str()), key.length(),
                        reinterpret_cast<const uint8_t *>(canonical.c_str()), canonical.length(),
                        digest.data()) != 0)
        return false;
    std::byte mismatch{};
    for (size_t i = 0; i < digest.size(); ++i)
    {
        const auto digestValue = std::to_integer<unsigned int>(std::byte{digest[i]});
        const std::byte expected{static_cast<unsigned char>(
            "0123456789abcdef"[(digestValue >> 4) & 0x0f])};
        const std::byte expectedLow{static_cast<unsigned char>(
            "0123456789abcdef"[digestValue & 0x0f])};
        const std::byte high = std::byte{static_cast<unsigned char>(supplied[i * 2])}
                               | std::byte{0x20};
        const std::byte low = std::byte{static_cast<unsigned char>(supplied[i * 2 + 1])}
                              | std::byte{0x20};
        mismatch |= expected ^ high;
        mismatch |= expectedLow ^ low;
    }
    return mismatch == std::byte{};
}
}

void BackendAgentCommands::handleCommand(const String &source, const String &message)
{
    JsonDocument envelope;
    if (deserializeJson(envelope, message) != DeserializationError::Ok || !envelope.is<JsonObject>())
        return;
    const String type = envelope["command_type"] | String(envelope["command"] | "");
    const String commandId = envelope["command_id"] | String();
    const JsonObject payload = envelope["payload"].as<JsonObject>();
    if (const String signingKey = isProvisionCommand(type)
                ? String(payload["device_token"] | "")
                : owner_->commandSigningKey_;
        !verifyEnvelope(envelope.as<JsonObjectConst>(), signingKey))
    {
        publishCommandResult(owner_, source, commandId, false, "invalid command signature");
        return;
    }

    if (type == "rover.ntrip.configure")
    {
        const String name = payload["name"] | String();
        const RoverNtripConfig settings{
            {payload["host"] | String(), payload["port"] | uint16_t{0},
             payload["username"] | String(), payload["password"] | String(),
             payload["mountpoint"] | String(), payload["ntrip_version"] | "1.0"},
            {payload["data_host"] | "", payload["data_port"] | uint16_t{1883},
             payload["data_username"] | "", payload["data_password"] | "",
             payload["data_topic"] | "", payload["data_tls"] | false}};
        const String websocketBaseUrl = payload["websocket_base_url"] | owner_->websocketUrl_;
        if (name.isEmpty() || !validWebsocketUrl(websocketBaseUrl) || !configureRoverNtrip(settings))
        {
            publishCommandResult(owner_, source, commandId, false, "invalid Rover configuration or NVS write failed");
            return;
        }
        owner_->deviceName_ = name;
        const bool websocketChanged = owner_->websocketUrl_ != websocketBaseUrl;
        owner_->websocketUrl_ = websocketBaseUrl;
        if (!owner_->saveStatePreferences())
        {
            publishCommandResult(owner_, source, commandId, false, "could not persist Rover settings");
            return;
        }
        publishCommandResult(owner_, source, commandId, true, "Rover settings saved");
        if (websocketChanged) owner_->refreshWebsocket();
        return;
    }
    if (type == "device.rename")
    {
        const String name = payload["name"] | String();
        if (name.isEmpty())
        {
            publishCommandResult(owner_, source, commandId, false, "missing device name");
            return;
        }
        owner_->deviceName_ = name;
        const bool saved = owner_->saveStatePreferences();
        publishCommandResult(owner_, source, commandId, saved, saved ? "Rover renamed" : "could not persist Rover name");
        return;
    }
    if (type == "rover.factory_reset")
    {
        resetRover(owner_, source, commandId);
        return;
    }
    if (!isProvisionCommand(type))
    {
        publishCommandResult(owner_, source, commandId, false, "unsupported Rover command");
        return;
    }

    const String name = payload["name"] | String();
    const String deviceToken = payload["device_token"] | String();
    const String provisionSigningKey = payload["command_signing_key"] | String();
    const String websocketBaseUrl = payload["websocket_base_url"] | String();
    if (name.isEmpty() || deviceToken.isEmpty() || provisionSigningKey.length() != 64 ||
        !validWebsocketUrl(websocketBaseUrl))
    {
        publishCommandResult(owner_, source, commandId, false, "incomplete Rover provisioning data");
        return;
    }
    owner_->deviceName_ = name;
    owner_->deviceToken_ = deviceToken;
    owner_->commandSigningKey_ = provisionSigningKey;
    owner_->websocketUrl_ = websocketBaseUrl;
    owner_->provisioned_ = true;
    if (!owner_->saveStatePreferences())
    {
        owner_->provisioned_ = false;
        publishCommandResult(owner_, source, commandId, false, "could not persist Rover credentials");
        return;
    }
    owner_->setAgentState("online");
    owner_->refreshWebsocket();
    publishCommandResult(owner_, source, commandId, true, "Rover provisioned");
}
