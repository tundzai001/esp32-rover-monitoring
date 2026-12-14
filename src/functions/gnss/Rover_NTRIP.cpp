#include "functions/gnss/Rover_NTRIP.h"

#include "functions/gnss/NMEA_Receiver.h"
#include "hardware/Connection_type.h"
#include "hardware/Sim_handler.h"
#include "hardware/Wifi_handler.h"

#include "functions/backend/Backend_Agent.h"
#include "functions/gnss/DataTlsClient.h"
#include <Preferences.h>
#include <PubSubClient.h>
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
        String version = "1.0";
        String broker, mqttUser, mqttPass, topic;
        bool dataTls = false;
        uint16_t brokerPort = 1883;
        bool chunked = false;
        size_t remaining = 0;
        String host;
        String username;
        String password;
        String mountpoint;
        String state = "Chưa cấu hình";
        uint16_t port = 2101;
        uint32_t bytes = 0;
        uint32_t retryAt = 0;
        uint32_t lastGgaAt = 0;
        bool routingKnown = false;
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

    PubSubClient &dataClient()
    {
        static PubSubClient mqtt;
        return mqtt;
    }

    uint32_t dataRetryAt = 0;
    bool dataWifi = false;

    String base64(const String &plain)
    {
        size_t outputLength = 0;
        std::array<unsigned char, 576> output{};
        if (plain.length() >= 425 || mbedtls_base64_encode(output.data(), output.size(), &outputLength,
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

        const bool v2 = s.version == "2.0";
        String request = "GET /" + s.mountpoint;
        if (v2)
            request += " HTTP/1.1\r\nHost: " + s.host + ":" + String(s.port) + "\r\nNtrip-Version: Ntrip/2.0\r\n";
        else
            request += " HTTP/1.0\r\n";
        request += "User-Agent: NTRIP Aitogy-Rover/2\r\n";
        if (!s.username.isEmpty() || !s.password.isEmpty())
            request += "Authorization: Basic " + auth + "\r\n";
        request += "Accept: */*\r\nConnection: close\r\n\r\n";
        if (stream.print(request) != request.length())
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
        if (!(firstLine.startsWith("ICY 200") || (firstLine.startsWith("HTTP/") && firstLine.indexOf(" 200 ") >= 0)))
        {
            disconnect(firstLine.isEmpty() ? "Caster không phản hồi" : "Caster từ chối: " + firstLine.substring(0, 40));
            return false;
        }
        s.chunked = false;
        s.remaining = 0;
        if (firstLine.startsWith("HTTP/"))
        {
            for (;;)
            {
                String line = stream.readStringUntil('\n');
                if (line == "\r") break;
                line.toLowerCase();
                if (line.isEmpty() || millis() - started > 8000 || line.indexOf("sourcetable") >= 0)
                {
                    disconnect("Phản hồi caster không hợp lệ");
                    return false;
                }
                if (line.startsWith("transfer-encoding:") && line.indexOf("chunked") >= 0)
                    s.chunked = true;
            }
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
        s.routingKnown = serialized.isEmpty() && !store.isKey("NTRIP_CONFIG");
        if (JsonDocument config;
            !serialized.isEmpty() && deserializeJson(config, serialized) == DeserializationError::Ok)
        {
            s.routingKnown = true;
            s.version = config["version"] | "1.0";
            s.broker = config["data_host"] | "";
            s.brokerPort = config["data_port"] | 1883;
            s.mqttUser = config["data_username"] | "";
            s.mqttPass = config["data_password"] | "";
            s.dataTls = config["data_tls"] | false;
            s.topic = config["data_topic"] | "";
            s.host = config["host"] | "";
            s.port = config["port"] | (uint16_t)2101;
            s.username = config["username"] | "";
            s.password = config["password"] | "";
            s.mountpoint = config["mountpoint"] | "";
            s.configured = !s.host.isEmpty() && !s.mountpoint.isEmpty();
        }
        else if (s.routingKnown && store.getBool("NTRIP_ENABLED", false))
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
                JsonDocument migrated;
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
                         const String &password, const String &mountpoint, const String &version, const String &broker, uint16_t brokerPort, const String &mqttUser, const String &mqttPass, const String &topic, bool dataTls)
{
    if ((version != "1.0" && version != "2.0") || !brokerPort || host.isEmpty() || mountpoint.isEmpty() || port == 0 ||
        host.indexOf('\r') >= 0 || host.indexOf('\n') >= 0 ||
        username.indexOf('\r') >= 0 || username.indexOf('\n') >= 0 ||
        password.indexOf('\r') >= 0 || password.indexOf('\n') >= 0 ||
        mountpoint.indexOf('\r') >= 0 || mountpoint.indexOf('\n') >= 0)
        return false;

    auto &s = session();
    Preferences store;
    if (!store.begin("myPrefs", false)) return false;
    JsonDocument config;
    config["version"] = version;
    config["data_host"] = broker;
    config["data_port"] = brokerPort;
    config["data_username"] = mqttUser;
    config["data_password"] = mqttPass;
    config["data_topic"] = topic;
    config["data_tls"] = dataTls;
    config["host"] = host;
    config["port"] = port;
    config["username"] = username;
    config["password"] = password;
    config["mountpoint"] = mountpoint;
    if (config.overflowed()) { store.end(); return false; }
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
    if (!s.broker.isEmpty() && dataClient().connected()) dataClient().disconnect();
    dataRetryAt = 0;
    s.routingKnown = true;
    s.version = version;
    s.broker = broker;
    s.brokerPort = brokerPort;
    s.mqttUser = mqttUser;
    s.mqttPass = mqttPass;
    s.topic = topic;
    s.dataTls = dataTls;
    s.host = host;
    s.port = port;
    s.username = username;
    s.password = password;
    s.mountpoint = mountpoint;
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
    if (s.chunked && !s.remaining)
    {
        String line = stream.readStringUntil('\n');
        if (line == "\r") return;
        char *end = nullptr;
        s.remaining = strtoul(line.c_str(), &end, 16);
        if (!s.remaining || end == line.c_str() || (*end != ';' && *end != '\r'))
            disconnect("Kết thúc luồng NTRIP");
        return;
    }
    size_t count = std::min(static_cast<size_t>(stream.available()), buffer.size());
    if (s.chunked) count = std::min(count, s.remaining);
    const int received = stream.read(buffer.data(), count);
    if (received <= 0) return;
    if (s.chunked) s.remaining -= received;
    const size_t written = Serial1.write(buffer.data(), static_cast<size_t>(received));
    backendAgent().enqueueNmea(buffer.data(), static_cast<size_t>(received));
    s.bytes += static_cast<uint32_t>(received);
    if (written != static_cast<size_t>(received)) disconnect("Lỗi ghi RTCM vào UART GNSS");
}

RoverNtripStatus roverNtripStatus()
{
    const auto &s = session();
    RoverNtripStatus status;
    status.version = s.version;
    status.broker = s.broker;
    status.brokerPort = s.brokerPort;
    status.dataTls = s.dataTls;
    status.dataConnected = usesDataBroker() && dataClient().connected();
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

bool usesDataBroker()
{
    return !session().routingKnown || !session().broker.isEmpty();
}

static bool ensureDataBroker(const String &serial)
{
    if (!session().routingKnown || session().broker.isEmpty()) return false;
    static WiFiClient wifi;
    static TinyGsmClient cellular(getModem(), 2);
    auto &mqtt = dataClient();
    const auto &s = session();
    const bool useWifi = isWifiConnection();
    if (dataWifi != useWifi)
    {
        if (mqtt.connected()) mqtt.disconnect();
        dataWifi = useWifi;
        dataRetryAt = 0;
    }
    if (!mqtt.connected())
    {
        if (dataRetryAt && int32_t(millis() - dataRetryAt) < 0) return false;
        dataRetryAt = millis() + 15000;
        Client &link = useWifi ? static_cast<Client &>(wifi) : static_cast<Client &>(cellular);
        static DataTlsClient tls;
        tls.stop();
        mqtt.setClient(s.dataTls ? static_cast<Client &>(tls) : link).setServer(s.broker.c_str(), s.brokerPort).setSocketTimeout(3);
        if (!mqtt.setBufferSize(2048)) return false;
        const bool ready = useWifi ? wifi.connect(s.broker.c_str(), s.brokerPort, 2500)
                                   : cellular.connect(s.broker.c_str(), s.brokerPort, 3);
        if (!ready || (s.dataTls && !tls.start(link, s.broker.c_str())) || !mqtt.connect(("data-" + serial).c_str(), s.mqttUser.isEmpty() ? nullptr : s.mqttUser.c_str(), s.mqttPass.c_str()))
        {
            tls.stop();
            link.stop();
            return false;
        }
    }
    return true;
}

void serviceDataBroker(const String &serial)
{
    if (ensureDataBroker(serial)) dataClient().loop();
}

bool publishRoverData(const String &serial, const uint8_t *data, size_t length)
{
    const auto &s = session();
    if (!dataClient().connected()) return false;
    const String topic = s.topic.isEmpty() ? "device/" + serial + "/raw_data" : s.topic;
    return dataClient().publish(topic.c_str(), data, length);
}
