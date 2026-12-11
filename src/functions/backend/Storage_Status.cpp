#include "functions/backend/Storage_Status.h"
#include "functions/backend/Backend_Agent_Internal.h"
#include "hardware/Wifi_Credentials.h"
#include <Preferences.h>
#include <nvs.h>
#include <esp_partition.h>
#include <esp_ota_ops.h>
#include <string>

namespace {
size_t obsoleteWifiKeys() {
    nvs_handle_t handle;
    if (nvs_open("wifi_config", NVS_READONLY, &handle) != ESP_OK) return 0;
    size_t count = 0;
    for (const char *key : {"profiles", "ap_pass"}) {
        size_t length = 0;
        if (nvs_get_str(handle, key, nullptr, &length) == ESP_OK) ++count;
    }
    nvs_close(handle);
    return count;
}
void partitionStatus(JsonArray partitions, const char *label) {
    JsonObject item = partitions.createNestedObject();
    item["id"] = label;
    nvs_stats_t stats{};
    const esp_err_t result = nvs_get_stats(label, &stats);
    item["available"] = result == ESP_OK;
    if (result != ESP_OK) return;
    item["used_entries"] = stats.used_entries;
    item["free_entries"] = stats.free_entries;
    item["total_entries"] = stats.total_entries;
    item["namespaces"] = stats.namespace_count;
    const esp_partition_t *partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, label);
    if (partition) item["size_bytes"] = partition->size;
}

bool isSensitiveKey(const char *key) {
    String normalized(key);
    normalized.toUpperCase();
    return normalized == "NTRIP_CONFIG" || normalized.indexOf("PASS") >= 0 ||
           normalized.indexOf("SECRET") >= 0 || normalized.indexOf("TOKEN") >= 0 ||
           normalized.indexOf("LICENSE") >= 0 || normalized.indexOf("CREDENTIAL") >= 0 ||
           normalized.indexOf("_KEY") >= 0 || normalized.indexOf("AUTH") >= 0 ||
           normalized.indexOf("PRIVATE") >= 0 ||
           normalized.endsWith("_USER") || normalized.endsWith("_USERNAME");
}

const char *nvsTypeName(nvs_type_t type) {
    switch (type) {
    case NVS_TYPE_U8: return "u8";
    case NVS_TYPE_I8: return "i8";
    case NVS_TYPE_U16: return "u16";
    case NVS_TYPE_I16: return "i16";
    case NVS_TYPE_U32: return "u32";
    case NVS_TYPE_I32: return "i32";
    case NVS_TYPE_U64: return "u64";
    case NVS_TYPE_I64: return "i64";
    case NVS_TYPE_STR: return "string";
    case NVS_TYPE_BLOB: return "blob";
    default: return "unknown";
    }
}

esp_err_t readNvsValue(JsonObject entry, nvs_handle_t handle, const char *key, nvs_type_t type) {
    esp_err_t result = ESP_OK;
    switch (type) {
        case NVS_TYPE_U8: {
            uint8_t value = 0;
            result = nvs_get_u8(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_I8: {
            int8_t value = 0;
            result = nvs_get_i8(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_U16: {
            uint16_t value = 0;
            result = nvs_get_u16(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_I16: {
            int16_t value = 0;
            result = nvs_get_i16(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_U32: {
            uint32_t value = 0;
            result = nvs_get_u32(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_I32: {
            int32_t value = 0;
            result = nvs_get_i32(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_U64: {
            uint64_t value = 0;
            result = nvs_get_u64(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_I64: {
            int64_t value = 0;
            result = nvs_get_i64(handle, key, &value);
            if (result == ESP_OK) {
                entry["value"] = value;
            }
            break;
        }
        case NVS_TYPE_STR: {
            size_t length = 0;
            result = nvs_get_str(handle, key, nullptr, &length);
            if (result != ESP_OK || length <= 0) break;
            std::string value(length, '\0');
            result = nvs_get_str(handle, key, value.data(), &length);
            if (result == ESP_OK) entry["value"] = value.c_str();
            break;
        }
        case NVS_TYPE_BLOB: {
            size_t length = 0;
            result = nvs_get_blob(handle, key, nullptr, &length);
            if (result == ESP_OK) {
                entry["value"] = "[dữ liệu nhị phân đã ẩn]";
                entry["value_bytes"] = length;
                entry["redacted"] = true;
            }
            break;
        }
        default:
            entry["read_error"] = "Kiểu NVS chưa hỗ trợ";
            break;
    }
    return result;
}

void appendNvsEntries(JsonArray entries, const char *partition) {
    nvs_iterator_t iterator = nvs_entry_find(partition, nullptr, NVS_TYPE_ANY);
    while (iterator != nullptr) {
        nvs_entry_info_t info{};
        nvs_entry_info(iterator, &info);
        iterator = nvs_entry_next(iterator);

        JsonObject entry = entries.createNestedObject();
        entry["partition"] = partition;
        entry["namespace"] = info.namespace_name;
        entry["key"] = info.key;
        entry["type"] = nvsTypeName(info.type);
        if (isSensitiveKey(info.key)) {
            entry["value"] = "[ẩn]";
            entry["redacted"] = true;
            continue;
        }

        nvs_handle_t handle;
        if (nvs_open_from_partition(partition, info.namespace_name, NVS_READONLY, &handle) != ESP_OK) {
            entry["read_error"] = "Không mở được namespace";
            continue;
        }
        const esp_err_t result = readNvsValue(entry, handle, info.key, info.type);
        nvs_close(handle);
        if (result != ESP_OK) entry["read_error"] = esp_err_to_name(result);
    }
}
}

void appendStorageStatus(JsonObject system) {
    JsonObject memory = system["memory"];
    memory["minimum_free_heap_bytes"] = ESP.getMinFreeHeap();
    memory["largest_free_block_bytes"] = ESP.getMaxAllocHeap();
    JsonObject disk = system["disk"];
    if (const esp_partition_t *app = esp_ota_get_running_partition(); app) disk["app_capacity_bytes"] = app->size;
    // Physical flash also holds OTA/NVS/data partitions; it is not one free pool.
    disk["firmware_bytes"] = disk["used_bytes"];
    JsonObject nvs = system.createNestedObject("nvs");
    nvs["cleanup_supported"] = true;
    nvs["inventory_supported"] = true;
    nvs["sampled_at_ms"] = millis();
    partitionStatus(nvs.createNestedArray("partitions"), "nvs");
    partitionStatus(nvs["partitions"].as<JsonArray>(), "agent_state");
    JsonArray groups = nvs.createNestedArray("cleanup_groups");
    JsonObject wifi = groups.createNestedObject();
    wifi["id"] = "unused_wifi";
    wifi["keys"] = obsoleteWifiKeys();
    JsonArray entries = nvs.createNestedArray("entries");
    appendNvsEntries(entries, "nvs");
    appendNvsEntries(entries, "agent_state");
}

bool clearUnusedWifi(String &error) {
    nvs_handle_t handle;
    esp_err_t opened = nvs_open("wifi_config", NVS_READONLY, &handle);
    if (opened == ESP_ERR_NVS_NOT_FOUND) return true;
    if (opened != ESP_OK) { error = "Cannot open obsolete Wi-Fi storage"; return false; }
    nvs_close(handle);
    opened = nvs_open("wifi_config", NVS_READWRITE, &handle);
    if (opened != ESP_OK) { error = "Cannot update obsolete Wi-Fi storage"; return false; }
    esp_err_t erased = ESP_OK;
    for (const char *key : {"profiles", "ap_pass"}) {
        const esp_err_t result = nvs_erase_key(handle, key);
        if (result != ESP_OK && result != ESP_ERR_NVS_NOT_FOUND) erased = result;
    }
    const esp_err_t committed = erased == ESP_OK ? nvs_commit(handle) : erased;
    nvs_close(handle);
    if (committed != ESP_OK) error = "Cannot clear obsolete Wi-Fi storage";
    return committed == ESP_OK;
}


bool saveMigratedWifi(const String &ssid, const String &password) {
    if (!validWifiSsid(ssid) || !validWifiPassword(password)) return false;
    Preferences active;
    if (!active.begin("myPrefs", false)) return false;
    const bool hadSsid = active.isKey("WIFI_SSID");
    const bool hadPassword = active.isKey("WIFI_PASS");
    const String oldSsid = active.getString("WIFI_SSID", "");
    const String oldPassword = active.getString("WIFI_PASS", "");
    active.putString("WIFI_SSID", ssid);
    active.putString("WIFI_PASS", password);
    const bool saved = active.isKey("WIFI_SSID") && active.isKey("WIFI_PASS")
        && active.getString("WIFI_SSID", "") == ssid && active.getString("WIFI_PASS", "") == password;
    if (!saved) {
        if (hadSsid) active.putString("WIFI_SSID", oldSsid); else active.remove("WIFI_SSID");
        if (hadPassword) active.putString("WIFI_PASS", oldPassword); else active.remove("WIFI_PASS");
    }
    active.end();
    if (!saved) return false;
    String error;
    return clearUnusedWifi(error);
}
