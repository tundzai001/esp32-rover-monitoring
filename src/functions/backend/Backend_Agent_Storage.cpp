#include "functions/backend/Backend_Agent.h"
#include "functions/backend/Backend_Agent_Internal.h"
#include "Prog_Config.h"
#include <array>
#include <cstdio>
#include <nvs.h>
#include <esp_err.h>

using namespace BackendAgentInternal;

namespace BackendAgentInternal
{
    constexpr char BACKEND_PREFS_NAMESPACE[] = "backend";
    constexpr char BACKEND_PREFS_PARTITION[] = "agent_state";
    Preferences &backendPrefs()
    {
        static Preferences store;
        return store;
    }
    bool &useDedicatedBackendPrefs()
    {
        static bool enabled = false;
        return enabled;
    }

    Preferences &backendPreferences()
    {
        return useDedicatedBackendPrefs() ? backendPrefs() : appPrefs();
    }

    bool beginBackendPreferences(bool readOnly)
    {
        return useDedicatedBackendPrefs()
                   ? backendPrefs().begin(BACKEND_PREFS_NAMESPACE, readOnly, BACKEND_PREFS_PARTITION)
                   : appPrefs().begin("myPrefs", readOnly);
    }

    bool migrateBackendPreferences()
    {
        if (!backendPrefs().begin(BACKEND_PREFS_NAMESPACE, false, BACKEND_PREFS_PARTITION))
        {
            return false;
        }
        const auto alreadyMigrated = backendPrefs().isKey("MIGRATED");
        backendPrefs().end();
        if (alreadyMigrated)
            return true;

        if (!appPrefs().begin("myPrefs", true))
            return false;
        if (!backendPrefs().begin(BACKEND_PREFS_NAMESPACE, false, BACKEND_PREFS_PARTITION))
        {
            appPrefs().end();
            return false;
        }

        auto copyString = [](const char *key)
        {
            if (!appPrefs().isKey(key))
                return true;
            const auto value = appPrefs().getString(key);
            return backendPrefs().putString(key, value) == value.length();
        };
        auto copyBool = [](const char *key)
        {
            if (!appPrefs().isKey(key))
                return true;
            return backendPrefs().putBool(key, appPrefs().getBool(key)) == 1;
        };

        auto migrated = true;
        migrated &= copyString("DEVICE_SERIAL");
        migrated &= copyString("DEVICE_NAME");
        migrated &= copyBool("PROVISIONED");
        migrated &= copyBool("REMOTE_LOCK");
        if (appPrefs().isKey("LOCK_SERVERS"))
        {
            migrated &= backendPrefs().putUChar("LOCK_SERVERS", appPrefs().getUChar("LOCK_SERVERS")) == 1;
        }
        migrated &= copyString("LICENSE_KEY");
        if (migrated)
            migrated = backendPrefs().putBool("MIGRATED", true) == 1;
        appPrefs().end();
        backendPrefs().end();
        Serial.printf("[BACKEND][NVS] Migrasi state sang agent_state: %s.\n",
                      migrated ? "THANH CONG" : "THAT BAI");
        return migrated;
    }

    String readPreference(const char *key, const String &fallback)
    {
        appPrefs().begin("myPrefs", true);
        const auto value = appPrefs().isKey(key) ? appPrefs().getString(key) : fallback;
        appPrefs().end();
        return value;
    }

} // namespace BackendAgentInternal

void BackendAgentStorage::loadPreferences()
{
    useDedicatedBackendPrefs() = migrateBackendPreferences();
    if (!beginBackendPreferences(true))
    {
        useDedicatedBackendPrefs() = false;
        appPrefs().begin("myPrefs", true);
        Serial.println("[BACKEND][NVS] Khong mo duoc agent_state; dung NVS cu.");
    }
    Preferences &statePrefs = backendPreferences();

    owner_->serialNumber_ = statePrefs.getString("DEVICE_SERIAL", String());
    auto serialNeedsSave = false;
    if (owner_->serialNumber_.isEmpty())
    {
        uint64_t mac = 0;
#if !defined(NATIVE_BUILD)
        mac = ESP.getEfuseMac();
#endif
        std::array<char, 24> generated = {};
        snprintf(generated.data(), generated.size(), "esp_%012llX",
                 mac & 0xFFFFFFFFFFFFULL);
        owner_->serialNumber_ = String(generated.data());
        serialNeedsSave = true;
    }
    else if (owner_->serialNumber_.startsWith("LP_"))
    {
        // Replace the legacy LP_ prefix while preserving the device identifier suffix.
        owner_->serialNumber_ = String("esp_") + owner_->serialNumber_.substring(3);
        serialNeedsSave = true;
    }

    owner_->deviceName_ = statePrefs.getString("DEVICE_NAME", "ESP32-GNSS");
    owner_->provisioned_ = statePrefs.getBool("PROVISIONED", false);
    owner_->stationLock_.restore(statePrefs.getBool("REMOTE_LOCK", false),
                         statePrefs.getUChar("LOCK_SERVERS", 0));
    owner_->licenseToken_ = statePrefs.getString("LICENSE_KEY", "");
    owner_->deviceToken_ = statePrefs.getString("DEVICE_TOKEN", "");
    owner_->websocketUrl_ = statePrefs.getString("BACKEND_WS_URL", "");
    owner_->commandSigningKey_ = statePrefs.getString("CMD_SIGN_KEY", "");
    statePrefs.end();
    appPrefs().begin("myPrefs", true);
    const auto bootCounter = static_cast<uint32_t>(appPrefs().getInt("RSTRT_COUNT", 0));
    appPrefs().end();
    if (serialNeedsSave)
    {
        const auto opened = beginBackendPreferences(false);
        const auto saved = opened && backendPreferences().putString("DEVICE_SERIAL", owner_->serialNumber_) == owner_->serialNumber_.length();
        if (opened)
            backendPreferences().end();
        Serial.printf("[BACKEND] Serial %s: %s\n", owner_->serialNumber_.c_str(), saved ? "da luu NVS" : "LOI luu NVS");
    }
    owner_->licenseValid_ = licenseMatchesSerial(owner_->serialNumber_, owner_->licenseToken_);
    Serial.printf("[BACKEND] Device Serial: %s\n", owner_->serialNumber_.c_str());
    Serial.printf("[BACKEND][LICENSE] NVS: %s; kiem tra: %s\n",
                  owner_->licenseToken_.isEmpty() ? "chua co key" : "da co key",
                  owner_->licenseValid_ ? "HOP LE" : "KHONG HOP LE");

    std::array<char, 40> bootId = {};
    snprintf(bootId.data(), bootId.size(), "%s-%08lx", owner_->serialNumber_.c_str(),
             static_cast<unsigned long>(bootCounter));
    owner_->statusBootId_ = String(bootId.data());
    owner_->agentState_ = owner_->normalAgentState();
}

bool BackendAgentStorage::saveStatePreferences() const
{
    if (owner_->serialNumber_.isEmpty())
    {
        Serial.println("[BACKEND][NVS] Refusing to save state before agent identity is loaded.");
        return false;
    }
    // Persist the state snapshot with native NVS calls and one commit.
    nvs_handle_t handle;
    if (const esp_err_t opened = useDedicatedBackendPrefs()
                                 ? nvs_open_from_partition(BACKEND_PREFS_PARTITION, BACKEND_PREFS_NAMESPACE, NVS_READWRITE, &handle)
                                 : nvs_open("myPrefs", NVS_READWRITE, &handle); opened != ESP_OK)
    {
        Serial.printf("[BACKEND][NVS] Open failed: %s (0x%x)\n", esp_err_to_name(opened), opened);
        return false;
    }
    auto saved = true;
    const auto check = [&](const char *key, esp_err_t error)
    {
        if (error != ESP_OK)
        {
            Serial.printf("[BACKEND][NVS] Write %s failed: %s (0x%x)\n", key, esp_err_to_name(error), error);
            saved = false;
        }
    };
    check("DEVICE_SERIAL", nvs_set_str(handle, "DEVICE_SERIAL", owner_->serialNumber_.c_str()));
    check("DEVICE_NAME", nvs_set_str(handle, "DEVICE_NAME", owner_->deviceName_.c_str()));
    check("PROVISIONED", nvs_set_u8(handle, "PROVISIONED", owner_->provisioned_));
    check("REMOTE_LOCK", nvs_set_u8(handle, "REMOTE_LOCK", owner_->stationLock_.all));
    check("LOCK_SERVERS", nvs_set_u8(handle, "LOCK_SERVERS", owner_->stationLock_.servers));
    check("LICENSE_KEY", nvs_set_str(handle, "LICENSE_KEY", owner_->licenseToken_.c_str()));
    check("DEVICE_TOKEN", nvs_set_str(handle, "DEVICE_TOKEN", owner_->deviceToken_.c_str()));
    check("BACKEND_WS_URL", nvs_set_str(handle, "BACKEND_WS_URL", owner_->websocketUrl_.c_str()));
    check("CMD_SIGN_KEY", nvs_set_str(handle, "CMD_SIGN_KEY", owner_->commandSigningKey_.c_str()));
    check("commit", nvs_commit(handle));
    nvs_close(handle);
    return saved;
}
