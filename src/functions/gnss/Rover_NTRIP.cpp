#include "functions/gnss/Rover_NTRIP.h"

#include "functions/gnss/NMEA_Receiver.h"
#include "hardware/Connection_type.h"
#include "hardware/Sim_handler.h"
#include "hardware/Wifi_handler.h"

#include <Preferences.h>
#include <ArduinoJson.h>
#include <TinyGsmClient.h>
#include <mbedtls/base64.h>
#include <array>
#include <algorithm>
#include <cstring>

namespace
{
    struct Session
    {
        String host;
        String username;
        String password;
        String mountpoint;
        String state = "Chưa cấu hình";
        uint16_t port = 2101;
        uint32_t bytes = 0;
        uint32_t retryAt = 0;
        uint32_t lastGgaAt = 0;
        bool configured = false;
        bool connected = false;
        bool wifiTransport = false;
    };

    Session &session()
    {
        static Session value;
        return value;
    }

    WiFiClient &wifiClient()
    {
        static WiFiClient value;
        return value;
    }

    TinyGsmClient &gsmClient()
    {
        static TinyGsmClient value(getModem(), 5);
        return value;
    }

    Client &client()
    {
        return isWifiConnection() ? static_cast<Client &>(wifiClient()) : static_cast<Client &>(gsmClient());
    }

    String base64(const String &plain)
    {
        size_t outputLength = 0;
        std::array<unsigned char, 384> output{};
        if (plain.length() >= 280 || mbedtls_base64_encode(output.data(), output.size(), &outputLength,
                reinterpret_cast<const unsigned char *>(plain.c_str()), plain.length()) != 0)
            return String();
        return String(reinterpret_cast<const char *>(output.data())).substring(0, outputLength);
    }

    void disconnect(const String &reason)
    {
        wifiClient().stop();
        gsmClient().stop();
        session().connected = false;
        session().state = reason;
        session().retryAt = millis() + 5000UL;
    }

    bool openStream()
    {
        auto &s = session();
        Client &stream = client();
        wifiClient().stop();
        gsmClient().stop();
        stream.setTimeout(3000);
        if (!stream.connect(s.host.c_str(), s.port))
        {
            s.state = "Không kết nối được caster";
            s.retryAt = millis() + 5000UL;
            return false;
        }
        const String auth = base64(s.username + ":" + s.password);
        if (auth.isEmpty())
        {
            disconnect("Lỗi mã hóa xác thực");
            return false;
        }
        
        if (const String request = "GET /" + s.mountpoint + 
            " HTTP/1.0\r\nUser-Agent: NTRIP Aitogy-Rover/1\r\nAuthorization: Basic " + 
            auth + "\r\nAccept: */*\r\nConnection: Keep-Alive\r\n\r\n";
            stream.print(request) != request.length()
        )
        {
            disconnect("Không gửi được yêu cầu NTRIP");
            return false;
        }
        const uint32_t started = millis();
        String firstLine;
        bool receivedFirstLine = false;
        while (millis() - started < 5000UL && !receivedFirstLine)
        {
            if (stream.available())
            {
                firstLine = stream.readStringUntil('\n');
                firstLine.trim();
                receivedFirstLine = true;
            }
            else if (!stream.connected())
            {
                break;
            }
            else
            {
                delay(10);
            }
        }
        if (!(firstLine.startsWith("ICY 200") || firstLine.indexOf(" 200 ") >= 0))
        {
            disconnect(firstLine.isEmpty() ? "Caster không phản hồi" : "Caster từ chối: " + firstLine.substring(0, 40));
            return false;
        }
        // Discard remaining response headers before the binary RTCM stream.
        uint32_t headerStarted = millis();
        while (firstLine.startsWith("HTTP/") && millis() - headerStarted < 1000UL && stream.available())
        {
            String line = stream.readStringUntil('\n');
            if (line == "\r" || line.isEmpty()) break;
        }
        s.connected = true;
        s.wifiTransport = isWifiConnection();
        s.state = "Đã kết nối";
        s.lastGgaAt = 0;
        return true;
    }

    void sendGga()
    {
        auto &s = session();
        if (!s.connected || millis() - s.lastGgaAt < 5000UL) return;
        const auto snapshot = getGnssTelemetrySnapshot();
        if (!snapshot.lastGga[0] || snapshot.lastGgaMs == 0 || millis() - snapshot.lastGgaMs > 5000UL) return;
        String line = String(snapshot.lastGga.data()) + "\r\n";
        if (client().print(line) == line.length()) s.lastGgaAt = millis();
    }

    bool loadConfiguration()
    {
        auto &s = session();
        if (s.configured) return true;

        Preferences store;
        if (!store.begin("myPrefs", true)) return false;
        String serialized = store.getString("NTRIP_CONFIG", "");
        if (DynamicJsonDocument config(768);
            !serialized.isEmpty() && deserializeJson(config, serialized) == DeserializationError::Ok)
        {
            s.host = config["host"] | "";
            s.port = config["port"] | (uint16_t)2101;
            s.username = config["username"] | "";
            s.password = config["password"] | "";
            s.mountpoint = config["mountpoint"] | "";
            s.configured = !s.host.isEmpty() && !s.mountpoint.isEmpty();
        }
        else if (store.getBool("NTRIP_ENABLED", false))
        {
            // Migrate the earlier per-key settings into one replaceable config blob.
            s.host = store.getString("NTRIP_HOST", "");
            s.port = store.getUShort("NTRIP_PORT", 2101);
            s.username = store.getString("NTRIP_USER", "");
            s.password = store.getString("NTRIP_PASS", "");
            s.mountpoint = store.getString("NTRIP_MOUNT", "");
            s.configured = !s.host.isEmpty() && !s.mountpoint.isEmpty();
            if (s.configured)
            {
                DynamicJsonDocument migrated(768);
                migrated["host"] = s.host;
                migrated["port"] = s.port;
                migrated["username"] = s.username;
                migrated["password"] = s.password;
                migrated["mountpoint"] = s.mountpoint;
                String encoded;
                serializeJson(migrated, encoded);
                if (store.putString("NTRIP_CONFIG", encoded) == encoded.length())
                {
                    store.remove("NTRIP_ENABLED");
                    store.remove("NTRIP_HOST");
                    store.remove("NTRIP_PORT");
                    store.remove("NTRIP_USER");
                    store.remove("NTRIP_PASS");
                    store.remove("NTRIP_MOUNT");
                }
            }
        }
        store.end();
        return s.configured;
    }
}

bool configureRoverNtrip(const String &host, uint16_t port, const String &username,
                         const String &password, const String &mountpoint)
{
    if (host.isEmpty() || mountpoint.isEmpty() || port == 0 ||
        host.indexOf('\r') >= 0 || host.indexOf('\n') >= 0 ||
        username.indexOf('\r') >= 0 || username.indexOf('\n') >= 0 ||
        password.indexOf('\r') >= 0 || password.indexOf('\n') >= 0 ||
        mountpoint.indexOf('\r') >= 0 || mountpoint.indexOf('\n') >= 0)
        return false;

    auto &s = session();
    s.host = host;
    s.port = port;
    s.username = username;
    s.password = password;
    s.mountpoint = mountpoint;
    while (s.mountpoint.startsWith("/")) s.mountpoint.remove(0, 1);
    Preferences store;
    if (!store.begin("myPrefs", false)) return false;
    DynamicJsonDocument config(768);
    config["host"] = s.host;
    config["port"] = s.port;
    config["username"] = s.username;
    config["password"] = s.password;
    config["mountpoint"] = s.mountpoint;
    String serialized;
    serializeJson(config, serialized);
    const bool saved = store.putString("NTRIP_CONFIG", serialized) == serialized.length();
    if (saved)
    {
        store.remove("NTRIP_ENABLED");
        store.remove("NTRIP_HOST");
        store.remove("NTRIP_PORT");
        store.remove("NTRIP_USER");
        store.remove("NTRIP_PASS");
        store.remove("NTRIP_MOUNT");
    }
    store.end();
    if (!saved) return false;
    wifiClient().stop();
    gsmClient().stop();
    s.configured = true;
    s.connected = false;
    s.state = "Đang kết nối caster";
    s.retryAt = millis();
    return true;
}

void loopRoverNtrip()
{
    auto &s = session();
    if (!loadConfiguration()) return;
    if (s.connected && s.wifiTransport != isWifiConnection())
    {
        disconnect("Mạng Rover đã chuyển đổi");
        return;
    }
    if (!s.connected)
    {
        if (static_cast<int32_t>(millis() - s.retryAt) >= 0) openStream();
        return;
    }
    Client &stream = client();
    if (!stream.connected())
    {
        disconnect("Mất kết nối caster");
        return;
    }
    sendGga();
    if (stream.available() <= 0) return;
    std::array<uint8_t, 512> buffer{};
    const int received = stream.read(buffer.data(), std::min(static_cast<size_t>(stream.available()), buffer.size()));
    if (received <= 0) return;
    const size_t written = Serial1.write(buffer.data(), static_cast<size_t>(received));
    s.bytes += static_cast<uint32_t>(received);
    if (written != static_cast<size_t>(received)) disconnect("Lỗi ghi RTCM vào UART GNSS");
}

RoverNtripStatus roverNtripStatus()
{
    const auto &s = session();
    RoverNtripStatus status;
    status.configured = s.configured;
    status.connected = s.connected;
    status.correctionBytes = s.bytes;
    status.state = s.state;
    status.host = s.host;
    status.port = s.port;
    status.mountpoint = s.mountpoint;
    status.usernameConfigured = !s.username.isEmpty();
    status.passwordConfigured = !s.password.isEmpty();
    return status;
}
