#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include "functions/backend/Backend_Agent_Codec.h"

// Shared implementation details for BackendAgent translation units.
namespace BackendAgentInternal
{
    inline constexpr size_t CONFIG_DOCUMENT_SIZE = 6144;

    Preferences &backendPreferences();
    bool beginBackendPreferences(bool readOnly);
    String readPreference(const char *key, const String &fallback = String());
    String epochString();
} // namespace BackendAgentInternal
