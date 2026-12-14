#pragma once
#include <Arduino.h>
#include <WiFiClientSecure.h>
#include <esp_crt_bundle.h>

// One verified TLS session over an already connected WiFi or TinyGSM socket.
extern const uint8_t mqttRootsStart asm("_binary_mqtt_roots_bundle_start");
class DataTlsClient final : public Client
{
    Client *socket = nullptr;
    mbedtls_ssl_context ssl{};
    mbedtls_ssl_config config{};
    int cached = -1;

    static int receive(void *ctx, unsigned char *buf, size_t len) // NOSONAR: mbedTLS BIO callback ABI requires void*.
    {
        auto &link = *static_cast<Client *>(ctx);
        if (!link.available()) return link.connected() ? MBEDTLS_ERR_SSL_WANT_READ : 0;
        return link.read(buf, len);
    }
    static int sendBytes(void *ctx, const unsigned char *buf, size_t len) // NOSONAR: mbedTLS BIO callback ABI requires void*.
    {
        size_t n = static_cast<Client *>(ctx)->write(buf, len);
        return n ? int(n) : MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    }
    bool handshake(const char *host)
    {
        mbedtls_ssl_init(&ssl);
        mbedtls_ssl_config_init(&config);
        if (mbedtls_ssl_config_defaults(&config, MBEDTLS_SSL_IS_CLIENT,
            MBEDTLS_SSL_TRANSPORT_STREAM, MBEDTLS_SSL_PRESET_DEFAULT)) return false;
        mbedtls_ssl_conf_authmode(&config, MBEDTLS_SSL_VERIFY_REQUIRED);
        mbedtls_ssl_conf_rng(&config, [](void *, unsigned char *buf, size_t n) { // NOSONAR: mbedTLS RNG callback ABI requires void*.
            esp_fill_random(buf, n);
            return 0;
        }, nullptr);
        arduino_esp_crt_bundle_set(&mqttRootsStart);
        if (arduino_esp_crt_bundle_attach(&config) != ESP_OK ||
            mbedtls_ssl_setup(&ssl, &config) || mbedtls_ssl_set_hostname(&ssl, host)) return false;
        mbedtls_ssl_set_bio(&ssl, socket, sendBytes, receive, nullptr);
        const uint32_t start = millis();
        while (millis() - start < 8000)
        {
            int rc = mbedtls_ssl_handshake(&ssl);
            if (!rc) return !mbedtls_ssl_get_verify_result(&ssl);
            if (rc != MBEDTLS_ERR_SSL_WANT_READ && rc != MBEDTLS_ERR_SSL_WANT_WRITE) break;
            delay(2);
        }
        return false;
    }
public:
    bool start(Client &link, const char *host)
    {
        socket = &link;
        if (handshake(host)) return true;
        stop();
        return false;
    }
    int connect(IPAddress, uint16_t) override { return 0; }
    int connect(const char *, uint16_t) override { return 0; }
    void stop() override
    {
        if (!socket) return;
        socket->stop();
        socket = nullptr;
        cached = -1;
        mbedtls_ssl_free(&ssl);
        mbedtls_ssl_config_free(&config);
    }
    uint8_t connected() override { return socket && socket->connected(); }
    explicit operator bool() override { return connected(); }
    void flush() override { if (socket) socket->flush(); }
    size_t write(uint8_t b) override { return write(&b, 1); }
    size_t write(const uint8_t *data, size_t len) override
    {
        if (!socket) return 0;
        int n = mbedtls_ssl_write(&ssl, data, len);
        if (n != int(len)) { stop(); return 0; }
        return len;
    }
    int peek() override
    {
        if (cached < 0 && socket)
        {
            uint8_t b;
            int n = mbedtls_ssl_read(&ssl, &b, 1);
            if (n == 1) cached = b;
            else if (n != MBEDTLS_ERR_SSL_WANT_READ && n != MBEDTLS_ERR_SSL_WANT_WRITE) stop();
        }
        return cached;
    }
    int available() override { return peek() < 0 ? 0 : 1 + mbedtls_ssl_get_bytes_avail(&ssl); }
    int read() override { int b = peek(); cached = -1; return b; }
    int read(uint8_t *buf, size_t len) override
    {
        size_t n = 0;
        while (n < len && peek() >= 0) buf[n++] = read();
        return n;
    }
};
