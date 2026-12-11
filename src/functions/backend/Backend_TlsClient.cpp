#include "functions/backend/Backend_TlsClient.h"

#include "functions/backend/Backend_Tls_Root.h"

#include <Arduino.h>
#include <arpa/inet.h>
#include <esp_timer.h>
#include <mbedtls/error.h>
#include <time.h>
#include <array>

namespace {
constexpr uint32_t TLS_HANDSHAKE_TIMEOUT_MS = 20000;
}

BackendTlsClient::BackendTlsClient(Client &transport) : transport_(transport) {
    mbedtls_ssl_init(&ssl_);
    mbedtls_ssl_config_init(&config_);
    mbedtls_ctr_drbg_init(&random_);
    mbedtls_entropy_init(&entropy_);
    mbedtls_x509_crt_init(&rootCa_);
}

BackendTlsClient::~BackendTlsClient() {
    stop();
    mbedtls_ssl_free(&ssl_);
    mbedtls_ssl_config_free(&config_);
    mbedtls_ctr_drbg_free(&random_);
    mbedtls_entropy_free(&entropy_);
    mbedtls_x509_crt_free(&rootCa_);
}

void BackendTlsClient::resetTls() {
    mbedtls_ssl_free(&ssl_);
    mbedtls_ssl_init(&ssl_);
    mbedtls_ssl_config_free(&config_);
    mbedtls_ssl_config_init(&config_);
    mbedtls_x509_crt_free(&rootCa_);
    mbedtls_x509_crt_init(&rootCa_);
    active_ = false;
    peeked_ = -1;
}

int BackendTlsClient::connect(IPAddress ip, uint16_t port) {
    std::array<char, 16> host = {};
    snprintf(host.data(), host.size(), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    return connect(host.data(), port);
}

int BackendTlsClient::connect(const char *host, uint16_t port) {
    stop();
    if (!host || !*host || time(nullptr) < 1730000000 || !transport_.connect(host, port)) return 0;

    static constexpr char personalization[] = "aitogy-backend-wss";
    int result = mbedtls_ctr_drbg_seed(&random_, mbedtls_entropy_func, &entropy_,
        reinterpret_cast<const unsigned char *>(personalization), sizeof(personalization) - 1);
    if (result == 0) result = mbedtls_x509_crt_parse(&rootCa_,
        reinterpret_cast<const unsigned char *>(BACKEND_TLS_ROOT_CA), sizeof(BACKEND_TLS_ROOT_CA));
    if (result == 0) result = mbedtls_ssl_config_defaults(&config_, MBEDTLS_SSL_IS_CLIENT,
        MBEDTLS_SSL_TRANSPORT_STREAM, MBEDTLS_SSL_PRESET_DEFAULT);
    if (result == 0) {
        mbedtls_ssl_conf_authmode(&config_, MBEDTLS_SSL_VERIFY_REQUIRED);
        mbedtls_ssl_conf_ca_chain(&config_, &rootCa_, nullptr);
        mbedtls_ssl_conf_rng(&config_, mbedtls_ctr_drbg_random, &random_);
        mbedtls_ssl_conf_min_version(&config_, MBEDTLS_SSL_MAJOR_VERSION_3, MBEDTLS_SSL_MINOR_VERSION_3);
        result = mbedtls_ssl_setup(&ssl_, &config_);
    }
    if (result == 0) result = mbedtls_ssl_set_hostname(&ssl_, host);
    if (result != 0) {
        transport_.stop();
        resetTls();
        return 0;
    }

    mbedtls_ssl_set_bio(&ssl_, this, sendBio, receiveBio, nullptr);
    const uint64_t started = esp_timer_get_time() / 1000;
    do {
        result = mbedtls_ssl_handshake(&ssl_);
        if (result == 0) {
            active_ = true;
            return 1;
        }
        if (result != MBEDTLS_ERR_SSL_WANT_READ && result != MBEDTLS_ERR_SSL_WANT_WRITE) break;
        delay(10);
    } while ((esp_timer_get_time() / 1000) - started < TLS_HANDSHAKE_TIMEOUT_MS && transport_.connected());

    transport_.stop();
    resetTls();
    return 0;
}

int BackendTlsClient::sendBio(void *context, const unsigned char *buffer, size_t size) { //NOSONAR
    // This function is called by mbedTLS to read data from the underlying transport.
    // the void* is required when passing the function pointer to `mbedtls_ssl_set_bio`
    auto *client = static_cast<BackendTlsClient *>(context);
    const size_t sent = client->transport_.write(buffer, size);
    return sent ? static_cast<int>(sent) : MBEDTLS_ERR_SSL_WANT_WRITE;
}

int BackendTlsClient::receiveBio(void *context, unsigned char *buffer, size_t size) { //NOSONAR
    // This function is called by mbedTLS to read data from the underlying transport.
    // the void* is required when passing the function pointer to `mbedtls_ssl_set_bio`
    auto *client = static_cast<BackendTlsClient *>(context);
    if (!client->transport_.connected()) return 0;
    if (client->transport_.available() <= 0) return MBEDTLS_ERR_SSL_WANT_READ;
    const int received = client->transport_.read(buffer, size);
    return received > 0 ? received : MBEDTLS_ERR_SSL_WANT_READ;
}

size_t BackendTlsClient::write(uint8_t value) { return write(&value, 1); }

size_t BackendTlsClient::write(const uint8_t *buffer, size_t size) {
    if (!active_ || !buffer || !size) return 0;
    const int written = mbedtls_ssl_write(&ssl_, buffer, size);
    return written > 0 ? static_cast<size_t>(written) : 0;
}

int BackendTlsClient::available() {
    if (!active_) return 0;

    if (const auto pending = static_cast<int>(mbedtls_ssl_get_bytes_avail(&ssl_));
        pending > 0)
        return pending;

    if (transport_.available() <= 0) return 0;
    return 1;
}

int BackendTlsClient::read() {
    uint8_t value = 0;
    return read(&value, 1) == 1 ? value : -1;
}

int BackendTlsClient::read(uint8_t *buffer, size_t size) {
    if (!active_ || !buffer || !size) return -1;
    if (peeked_ >= 0) {
        buffer[0] = static_cast<uint8_t>(peeked_);
        peeked_ = -1;
        return 1;
    }
    const int received = mbedtls_ssl_read(&ssl_, buffer, size);
    if (received == MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY || received == 0) {
        active_ = false;
        return -1;
    }
    return received > 0 ? received : -1;
}

int BackendTlsClient::peek() {
    if (peeked_ < 0) {
        uint8_t value = 0;
        if (read(&value, 1) != 1) return -1;
        peeked_ = value;
    }
    return peeked_;
}

void BackendTlsClient::flush() { transport_.flush(); }

void BackendTlsClient::stop() {
    if (active_) (void)mbedtls_ssl_close_notify(&ssl_);
    transport_.stop();
    resetTls();
}

uint8_t BackendTlsClient::connected() { return active_ && transport_.connected(); }
BackendTlsClient::operator bool() { return connected() != 0; }
