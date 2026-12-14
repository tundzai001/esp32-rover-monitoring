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
    for (const auto ch : value)
    {
        if (ch == '"' || ch == '\\')
        {
            output += '\\';
            output += ch;
        }
        else if (ch == '\b') output += "\\b";
        else if (ch == '\f') output += "\\f";
        else if (ch == '\n') output += "\\n";
        else if (ch == '\r') output += "\\r";
        else if (ch == '\t') output += "\\t";
        else if (static_cast<unsigned char>(ch) < 0x20)
        {
            const auto byte = static_cast<std::byte>(ch);
            output += "\\u00";
            output += hex[std::to_integer<size_t>(byte >> 4)];
            output += hex[std::to_integer<size_t>(byte & std::byte{0x0f})];
        }
        else output += ch;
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
    static constexpr char hex[] = "0123456789abcdef";
    std::byte mismatch{};
    size_t index = 0;
    for (const auto octet : digest)
    {
        const auto byte = static_cast<std::byte>(octet);
        const auto expectedHigh = static_cast<std::byte>(hex[std::to_integer<size_t>(byte >> 4)]);
        const auto expectedLow = static_cast<std::byte>(hex[std::to_integer<size_t>(byte & std::byte{0x0f})]);
        const auto high = static_cast<std::byte>(supplied[index++]) | std::byte{0x20};
        const auto low = static_cast<std::byte>(supplied[index++]) | std::byte{0x20};
        mismatch |= (expectedHigh ^ high) | (expectedLow ^ low);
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
    const String signingKey = type == "device.provision" || type == "PROVISION_DEVICE"
                                  ? String(payload["device_token"] | "")
                                  : owner_->commandSigningKey_;
    if (!verifyEnvelope(envelope.as<JsonObjectConst>(), signingKey))
    {
        publishCommandResult(owner_, source, commandId, false, "invalid command signature");
        return;
    }

    if (type == "rover.ntrip.configure")
    {
        const String name = payload["name"] | String();
        const String host = payload["host"] | String();
        const uint16_t port = payload["port"] | 0;
        const String username = payload["username"] | String();
        const String password = payload["password"] | String();
        const String mountpoint = payload["mountpoint"] | String();
        const String websocketBaseUrl = payload["websocket_base_url"] | owner_->websocketUrl_;
        if (name.isEmpty() || !websocketBaseUrl.startsWith("wss://") || websocketBaseUrl.length() > 512 ||
            websocketBaseUrl.indexOf('\r') >= 0 || websocketBaseUrl.indexOf('\n') >= 0 ||
            !configureRoverNtrip(host, port, username, password, mountpoint,
                payload["ntrip_version"] | "1.0", payload["data_host"] | "", payload["data_port"] | 1883,
                payload["data_username"] | "", payload["data_password"] | "", payload["data_topic"] | "", payload["data_tls"] | false))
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
        // Erase both the default NVS partition (network/NTRIP settings) and
        // the dedicated agent_state partition (identity and device keys).
        const esp_err_t stateErased = nvs_flash_erase_partition("agent_state");
        const esp_err_t appErased = nvs_flash_erase();
        if (stateErased != ESP_OK || appErased != ESP_OK)
        {
            publishCommandResult(owner_, source, commandId, false, "could not erase all NVS partitions");
            return;
        }
        publishCommandResult(owner_, source, commandId, true, "all NVS partitions erased; rebooting unprovisioned");
        delay(500);
        esp_restart();
        return;
    }
    if (type != "device.provision" && type != "PROVISION_DEVICE")
    {
        publishCommandResult(owner_, source, commandId, false, "unsupported Rover command");
        return;
    }

    const String name = payload["name"] | String();
    const String deviceToken = payload["device_token"] | String();
    const String provisionSigningKey = payload["command_signing_key"] | String();
    const String websocketBaseUrl = payload["websocket_base_url"] | String();
    if (name.isEmpty() || deviceToken.isEmpty() || provisionSigningKey.length() != 64 ||
        !websocketBaseUrl.startsWith("wss://") ||
        websocketBaseUrl.length() > 512 || websocketBaseUrl.indexOf('\r') >= 0 || websocketBaseUrl.indexOf('\n') >= 0)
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
