#include <cstddef>
#include "functions/gnss/NMEA_Receiver.h"

#include "HardwareSerial.h"
#include "Prog_Config.h"
#include "functions/backend/Backend_Agent.h"
#include <array>
#include <cstddef>
#include <cstdlib>
#include <cstring>

namespace
{

    constexpr size_t MAX_NMEA_LENGTH = 512;
    struct NmeaReceiverState
    {
        String nmeaBuffer;
        std::array<uint8_t, 6> ubxHeader = {};
        size_t ubxHeaderLength = 0;
        size_t ubxBytesRemaining = 0;
    };

    NmeaReceiverState &parserState()
    {
        static NmeaReceiverState state;
        return state;
    }

    GnssTelemetrySnapshot &telemetryState()
    {
        static GnssTelemetrySnapshot state;
        return state;
    }

    portMUX_TYPE &telemetryMux()
    {
        static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
        return mux;
    }

/** @brief Implements noteInputBytes. */
    void noteInputBytes(size_t count)
    {
        portENTER_CRITICAL(&telemetryMux());
        telemetryState().traffic.bytesRead += count;
        portEXIT_CRITICAL(&telemetryMux());
    }

    void updateNmeaTelemetry()
    {
        portENTER_CRITICAL(&telemetryMux());
        telemetryState().hasData = true;
        telemetryState().lastDataMs = millis();
        ++telemetryState().traffic.nmeaSentences;
        portEXIT_CRITICAL(&telemetryMux());
    }

    void publishNmeaSentence(const String &rawSentence)
    {
        auto outbound = rawSentence;
        outbound.trim();
        outbound += "\r\n";
        backendAgent().enqueueNmea(reinterpret_cast<const uint8_t *>(outbound.c_str()),
                                 outbound.length());
    }

/** @brief Implements parseNmeaSentence. */
    void parseNmeaSentence(const String &rawSentence)
    {
        auto sentence = rawSentence;
        sentence.trim();
        if (sentence.length() < 7 || sentence[0] != '$')
            return;
        const int checksumMarker = sentence.lastIndexOf('*');
        if (checksumMarker < 1 || checksumMarker + 2 >= sentence.length())
            return;
        std::byte checksum{};
        for (int i = 1; i < checksumMarker; ++i)
            checksum ^= static_cast<std::byte>(sentence[i]);
        char *end = nullptr;
        const auto expected = strtoul(sentence.c_str() + checksumMarker + 1, &end, 16);
        if (end != sentence.c_str() + checksumMarker + 3 || expected != std::to_integer<unsigned long>(checksum))
            return;
        updateNmeaTelemetry();
        if (sentence.startsWith("$GPGGA,") || sentence.startsWith("$GNGGA,"))
        {
            portENTER_CRITICAL(&telemetryMux());
            const auto length = min(sentence.length(), telemetryState().lastGga.size() - 1);
            memcpy(telemetryState().lastGga.data(), sentence.c_str(), length);
            telemetryState().lastGga[length] = '\0';
            telemetryState().lastGgaMs = millis();
            portEXIT_CRITICAL(&telemetryMux());
        }
        publishNmeaSentence(rawSentence);
    }

/** @brief Implements processUbxHeaderByte. */
    bool processUbxHeaderByte(uint8_t value)
    {
        if (parserState().ubxHeaderLength == 1 && value != 0x62)
        {
            parserState().ubxHeaderLength = 0;
            return false;
        }

        parserState().ubxHeader[parserState().ubxHeaderLength++] = value;
        if (parserState().ubxHeaderLength != parserState().ubxHeader.size())
            return true;

        const auto payloadLength = size_t(parserState().ubxHeader[4]) | (size_t(parserState().ubxHeader[5]) << 8);
        parserState().ubxHeaderLength = 0;
        if (payloadLength <= 8192)
            parserState().ubxBytesRemaining = payloadLength + 2;
        return true;
    }

/** @brief Implements consumeByte. */
    void consumeByte(uint8_t value)
    {
        // UBX payload is binary and may contain '$' or LF; skip whole frame.
        if (parserState().ubxBytesRemaining > 0)
        {
            --parserState().ubxBytesRemaining;
            return;
        }
        if (parserState().ubxHeaderLength > 0 && processUbxHeaderByte(value))
            return;

        if (!parserState().nmeaBuffer.isEmpty())
        {
            if (value == '\n')
            {
                parserState().nmeaBuffer += static_cast<char>(value);
                parseNmeaSentence(parserState().nmeaBuffer);
                parserState().nmeaBuffer = "";
            }
            else if (value == '$')
            {
                // A malformed/incomplete line should not swallow the next valid
                // sentence when the GNSS stream recovers.
                parserState().nmeaBuffer = "$";
            }
            else if ((value < 0x20 && value != '\r') || value > 0x7E)
            {
                parserState().nmeaBuffer = "";
                consumeByte(value);
            }
            else if (parserState().nmeaBuffer.length() < MAX_NMEA_LENGTH - 1)
            {
                parserState().nmeaBuffer += static_cast<char>(value);
            }
            else
            {
                parserState().nmeaBuffer = "";
            }
            return;
        }

        if (value == 0xB5)
        {
            parserState().ubxHeader[0] = value;
            parserState().ubxHeaderLength = 1;
        }
        else if (value == '$')
        {
            parserState().nmeaBuffer = "$";
        }
    }

} // namespace

/** @brief Implements receiveNmeaFromGnss. */
void receiveNmeaFromGnss()
{
    std::array<uint8_t, 128> buffer = {};
    if (gnssSerialMutex() == nullptr ||
        !xSemaphoreTake(gnssSerialMutex(), pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)))
        return;

    while (Serial1.available() > 0)
    {
        const auto bytesAvailable = static_cast<size_t>(Serial1.available());
        const auto bytesToRead = min(bytesAvailable, buffer.size());
        const auto bytesRead = bytesToRead == 0 ? 0 : Serial1.readBytes(
            reinterpret_cast<char *>(buffer.data()), bytesToRead);
        if (bytesRead == 0)
            break;
        noteInputBytes(bytesRead);
        for (size_t i = 0; i < bytesRead; ++i)
            consumeByte(buffer[i]);
    }
    xSemaphoreGive(gnssSerialMutex());
}

/** @brief Implements getGnssTelemetrySnapshot. */
GnssTelemetrySnapshot getGnssTelemetrySnapshot()
{
    GnssTelemetrySnapshot copy;
    portENTER_CRITICAL(&telemetryMux());
    copy = telemetryState();
    portEXIT_CRITICAL(&telemetryMux());
    return copy;
}
