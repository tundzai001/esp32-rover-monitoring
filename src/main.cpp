#include "functions/backend/Backend_Agent.h"
#include "functions/gnss/NMEA_Receiver.h"
#include "functions/mqtt/MQTT_Manager.h"
#include "Prog_Config.h"

#include <time.h>
#include <sys/time.h>
#include "hardware/Connection_type.h"
#include <Preferences.h>
#include "esp_bt.h"
#include "hardware/Wifi_handler.h"
#include "hardware/Sim_handler.h"

// ================= ĐỊNH NGHĨA CÁC BIẾN TOÀN CỤC =================
Preferences &appPrefs()
{
    static Preferences store;
    return store;
}


namespace
{
    // The MQTT task also runs WebSocket and JSON command handling.
    constexpr uint32_t MQTT_TASK_STACK_BYTES = 12288;
    constexpr uint32_t GNSS_TASK_STACK_BYTES = 6144;
}

SemaphoreHandle_t &tcpStreamMutex()
{
    static SemaphoreHandle_t mutex = nullptr;
    return mutex;
}

SemaphoreHandle_t &gnssSerialMutex()
{
    static SemaphoreHandle_t mutex = nullptr;
    return mutex;
}


void initPrefs();
static void serviceMqtt();
static bool tryWifiFallback(bool protocolsRunning);
static void checkSimInternetFallback();
static void checkSimRecovery();
static void activateNetwork(ConnectionType type, bool protocolsRunning);
static void logNetworkStatus(bool force = false);
static bool &wifiFallbackActive()
{
    static bool active = false;
    return active;
}
static uint32_t &lastSimProbeMs()
{
    static uint32_t ms = 0;
    return ms;
}
static uint8_t &simRecoverySuccesses()
{
    static uint8_t count = 0;
    return count;
}

__attribute__((noreturn)) void gnssReceiveTask([[maybe_unused]] void *parameter);  //NOSONAR
// This is required by FreeRTOS and can only receive void pointer parameter.
__attribute__((noreturn)) void taskMQTT([[maybe_unused]] void *parameter); //NOSONAR
// This is required by FreeRTOS and can only receive void pointer parameter.

/** @brief Implements setup. */
static void syncClockFromCellular()
{
    setenv("TZ", "UTC0", 1);
    tzset();
    for (uint8_t attempt = 0; attempt < 4 && time(nullptr) < 1730000000; ++attempt)
    {
        int year = 0;
        int month = 0;
        int day = 0;
        int hour = 0;
        int minute = 0;
        int second = 0;
        if (float modemTimezoneQuarterHours = 0;
            getModem().getNetworkTime(&year, &month, &day, &hour, &minute, &second, &modemTimezoneQuarterHours)
            && year >= 2024)
        {
            struct tm local = {};
            local.tm_year = year - 1900;
            local.tm_mon = month - 1;
            local.tm_mday = day;
            local.tm_hour = hour;
            local.tm_min = minute;
            local.tm_sec = second;
            const time_t utc = mktime(&local) - static_cast<time_t>(modemTimezoneQuarterHours * 900.0f);
            const timeval now = {utc, 0};
            if (settimeofday(&now, nullptr) == 0) return;
        }
        delay(1000);
    }
}

void setup()
{
    Serial.begin(115200);
    // Initialize modem clients before starting any tasks.
    (void)getModem();
    initializeMqttGsmClients();
    initializeBackendGsmClient();

    Serial.println("[DEBUG] Serial initialized");
    Serial.println("\n=========================================");
    Serial.println("     ESP32 GNSS GATEWAY KHOI DONG        ");
    Serial.println("=========================================");
    Serial.printf("[FIRMWARE] %s | build %s %s\n", AGENT_VERSION, __DATE__, __TIME__);

    // Release controller memory because this firmware does not use Bluetooth.
    esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);

    appPrefs().begin("myPrefs");
    const auto needReset = appPrefs().getBool("NEED_RESET", true);
    const auto restartCount = appPrefs().getInt("RSTRT_COUNT", 0);
    appPrefs().putInt("RSTRT_COUNT", restartCount + 1);
    if (needReset)
    {
        Serial.println("[SETUP] Khoi tao Preferences lan dau tien...");
        initPrefs();
    }

    loadConnectionTypeFromPrefs();
    const auto gnssTX = TX_GNSS;
    const auto gnssRX = RX_GNSS;
    const auto rx2ModemTX = RX_TO_MODEM_TX;
    const auto tx2ModemRX = TX_TO_MODEM_RX;
    appPrefs().end();

    (void)restartCount;
    Serial.println("[SETUP] Khoi dong UART GNSS: TX=" + String(gnssTX) + ", RX=" + String(gnssRX));
    // Buffer GNSS bursts while network tasks wait on sockets.
    Serial1.setRxBufferSize(8192);
    Serial1.begin(GNSS_BAUD, SERIAL_8N1, static_cast<uint8_t>(gnssRX), static_cast<uint8_t>(gnssTX));
    Serial1.setTimeout(100);

    // Restore identity, activation and services before any transport can publish.
    backendAgent().begin();

    confirmRoverOtaBoot();

    tcpStreamMutex() = xSemaphoreCreateMutex();
    while (tcpStreamMutex() == nullptr)
    {
        Serial.println("[ERROR] Tao mutex tcpStreamMutex that bai! Dang thu lai...");
        tcpStreamMutex() = xSemaphoreCreateMutex();
    }
    Serial.println("[SETUP] Tao mutex tcpStreamMutex thanh cong!");

    gnssSerialMutex() = xSemaphoreCreateMutex();
    while (gnssSerialMutex() == nullptr)
    {
        Serial.println("[ERROR] Tao mutex gnssSerialMutex that bai! Dang thu lai...");
        gnssSerialMutex() = xSemaphoreCreateMutex();
    }
    Serial.println("[SETUP] Tao mutex gnssSerialMutex thanh cong!");

#ifndef NATIVE_BUILD
    if (isGsmConnection())
    {
        SerialAT.begin(115200, SERIAL_8N1,
                       static_cast<uint8_t>(rx2ModemTX), static_cast<uint8_t>(tx2ModemRX));
        delay(500);
    }
#endif

    auto networkConnected = false;
    while (!networkConnected)
    {
        if (isWifiConnection())
        {
            Serial.println("[SETUP] Su dung ket noi WIFI");
            networkConnected = setupWiFi();
        }
        else
        {
            Serial.println("[SETUP] Su dung ket noi SIM/GSM");

            networkConnected = startSIM() && connectGSM(1);
            if (!networkConnected)
                networkConnected = tryWifiFallback(false);
        }
        if (networkConnected)
        {
            Serial.println("[SETUP] Ket noi mang thanh cong!");
            setupMQTT();
        }
        else
        {
            Serial.println("[ERROR] Khong the ket noi mang. Vui long kiem tra cau hinh va thu lai.");
            delay(1000);
        }
    }

    Serial.println("[SETUP] Ket noi mang thanh cong!");
    logNetworkStatus(true);
    if (isGsmConnection()) syncClockFromCellular();
    configTime(0, 0, "pool.ntp.org", "time.google.com");

    Serial.println("[SETUP] Task MQTT: Quan ly ket noi MQTT va callback.");
    xTaskCreatePinnedToCore(taskMQTT, "MQTT Task", MQTT_TASK_STACK_BYTES, nullptr, 3, nullptr, 1);
    Serial.println("[SETUP] Da khoi dong Task MQTT!");

    Serial.println("[SETUP] Task GNSS: Doc du lieu receiver va dua NMEA vao hang doi telemetry.");
    xTaskCreatePinnedToCore(gnssReceiveTask, "GNSS RX Task", GNSS_TASK_STACK_BYTES, nullptr, 2, nullptr, 1);
    Serial.println("[SETUP] Da khoi dong Task GNSS!");

    Serial.println("=========================================");
    Serial.println("        KHOI DONG HOAN TAT               ");
    Serial.println("=========================================\n");
    digitalWrite(LED_PIN, HIGH);
    delay(500);
    digitalWrite(LED_PIN, LOW);
}

__attribute__((noreturn)) void gnssReceiveTask([[maybe_unused]] void *parameter) //NOSONAR
// This is required by FreeRTOS and can only receive void pointer parameter.
{
    Serial.println("[GNSS RX] Bat dau doc telemetry tu receiver...");
    while (true)
    {
        receiveNmeaFromGnss();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

__attribute__((noreturn)) void taskMQTT([[maybe_unused]] void *parameter) //NOSONAR
// This is required by FreeRTOS and can only receive void pointer parameter.
{
    Serial.println("[MQTT TASK] Bat dau task MQTT...");
    while (true)
    {
        if (tcpStreamMutex() && xSemaphoreTake(tcpStreamMutex(), pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)))
        {
            checkSimInternetFallback();
            serviceMqtt();
            checkSimInternetFallback();
            backendAgent().loop();
            logNetworkStatus();
            xSemaphoreGive(tcpStreamMutex());
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/** @brief Implements loop. */
void loop()
{
    if (isGsmConnection() && tcpStreamMutex() && xSemaphoreTake(tcpStreamMutex(), pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)))
    {
        if (!getModem().isGprsConnected())
        {
            digitalWrite(LED_PIN, HIGH);
            if (!tryWifiFallback(true)) (void)connectGSM(1);
        }
        else
        {
            digitalWrite(LED_PIN, LOW);
            checkSimInternetFallback();
        }
        xSemaphoreGive(tcpStreamMutex());
    }

    if (isWifiConnection() && tcpStreamMutex() && xSemaphoreTake(tcpStreamMutex(), pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)))
    {
        checkSimRecovery();
        if (isWifiConnection() && WiFiClass::status() != WL_CONNECTED)
        {
            digitalWrite(LED_PIN, HIGH);
            mqttClient().disconnect();
            backendAgent().onNetworkChanged();
            if (setupWiFi())
                digitalWrite(LED_PIN, LOW);
        }
        xSemaphoreGive(tcpStreamMutex());
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
}

// Called with the shared modem mutex held once worker tasks are running.

/** @brief Implements tryWifiFallback. */
static bool tryWifiFallback(bool protocolsRunning)
{
    Serial.println("[NETWORK] SIM khong truy cap duoc dich vu; thu Wi-Fi du phong da luu.");
    if (!setupWiFi([] { return probeMqttTransport(false); }))
    {
        Serial.println("[NETWORK] Wi-Fi chua truy cap duoc MQTT broker; giu SIM va se thu lai.");
        return false;
    }
    activateNetwork(ConnectionType::WIFI, protocolsRunning);
    wifiFallbackActive() = true;
    lastSimProbeMs() = millis();
    simRecoverySuccesses() = 0;
    Serial.println("[NETWORK] Da chuyen sang Wi-Fi du phong; giu nguyen tuy chon SIM da luu.");
    logNetworkStatus(true);
    return true;
}

// Both switching directions close old sockets before selecting new clients.

/** @brief Implements activateNetwork. */
static void activateNetwork(ConnectionType type, bool protocolsRunning)
{
    if (protocolsRunning)
    {
        mqttClient().disconnect();
    }
    activeConnectionType() = type;
    backendAgent().onNetworkChanged();
    if (protocolsRunning)
    {
        setupMQTT();
    }
}

// Only Wi-Fi entered through SIM fallback is eligible for automatic return.

/** @brief Implements checkSimRecovery. */
static void checkSimRecovery()
{
    if (!wifiFallbackActive() || !isWifiConnection())
        return;
    const auto wifiConnected = WiFiClass::status() == WL_CONNECTED;
    const uint32_t now = millis();
    if (const uint32_t interval = wifiConnected ? 60000UL : 15000UL;
        now - lastSimProbeMs() < interval)
        return;
    lastSimProbeMs() = now;
    // Avoid a blocking registration wait while healthy Wi-Fi carries traffic.
    if (const auto reachable = getModem().isNetworkConnected() && (getModem().isGprsConnected() || connectGSM(1)) && probeMqttTransport(true); !reachable)
    {
        simRecoverySuccesses() = 0;
        return;
    }
    // Two successful broker handshakes a minute apart avoid switching on a blip.
    if (++simRecoverySuccesses() < 2 && wifiConnected)
        return;
    Serial.println("[NETWORK] SIM da truy cap lai MQTT broker; chuyen ve SIM.");
    activateNetwork(ConnectionType::GSM, true);
    wifiFallbackActive() = false;
    simRecoverySuccesses() = 0;
    WiFi.disconnect();
    logNetworkStatus(true);
}

// Caller holds tcpStreamMutex after startup; connected() can access the modem.
static void logNetworkStatus(bool force)
{
    static uint32_t lastLogMs = 0;
    const uint32_t now = millis();
    if (!force && now - lastLogMs < 30000UL)
        return;
    lastLogMs = now;
    Serial.printf("[NETWORK][ACTIVE] transport=%s; fallback=%s; MQTT=%s; WebSocket=%s\n",
                  isWifiConnection() ? "WIFI" : "SIM/4G", wifiFallbackActive() ? "YES" : "NO",
                  mqttClient().connected() ? "UP" : "DOWN",
                  backendAgent().websocketConnected() ? "UP" : "DOWN");
    if (isWifiConnection())
        Serial.printf("[NETWORK][WIFI] connected=%s; SSID=%s; IP=%s; RSSI=%d dBm\n",
                      WiFiClass::status() == WL_CONNECTED ? "YES" : "NO", WiFi.SSID().c_str(),
                      WiFi.localIP().toString().c_str(), WiFi.RSSI());
}

/** @brief Implements checkSimInternetFallback. */
static void checkSimInternetFallback()
{
    static uint32_t unavailableSinceMs = 0;
    static uint32_t lastWifiAttemptMs = 0;
    if (!isGsmConnection())
        return;
    if (mqttClient().connected() || backendAgent().websocketConnected())
    {
        unavailableSinceMs = 0;
        return;
    }
    const uint32_t now = millis();
    if (unavailableSinceMs == 0)
    {
        unavailableSinceMs = now ? now : 1;
        Serial.println("[NETWORK] GPRS con ket noi nhung MQTT va WebSocket deu chua truy cap duoc; se thu Wi-Fi sau 30s.");
        return;
    }
    if (now - unavailableSinceMs < 30000UL)
        return;
    if (lastWifiAttemptMs != 0 && now - lastWifiAttemptMs < 30000UL)
        return;
    lastWifiAttemptMs = now;
    if (tryWifiFallback(true))
        unavailableSinceMs = 0;
}

/** @brief Implements initPrefs. */
void initPrefs()
{
    appPrefs().clear();
    appPrefs().putBool("NEED_RESET", false);
    appPrefs().putInt("RSTRT_COUNT", 0);
    // Hai giá trị hợp lệ: "4G" và "WIFI". Giá trị này được nạp khi khởi động.
    appPrefs().putString("CONNECTION_TYPE", CONNECTION_PREFERENCE);
    appPrefs().putString("APN", APN);
    appPrefs().putString("WIFI_SSID", WIFI_SSID);
    appPrefs().putString("WIFI_PASS", WIFI_PASSWORD);
    appPrefs().putString("GPRS_USER", "");
    appPrefs().putString("GPRS_PASS", "");
    appPrefs().putString("MQTT_SERVER", MQTT_SERVER);
    appPrefs().putUShort("MQTT_PORT", MQTT_PORT);
    appPrefs().putString("MQTT_USER", MQTT_USER);
    appPrefs().putString("MQTT_PASS", MQTT_PASS);

}

/** @brief Implements serviceMqtt. */
static void serviceMqtt()
{
    if (mqttClient().connected())
    {
        mqttClient().loop();
        return;
    }

    backendAgent().onMqttDisconnected();
    connectMQTT();
}
