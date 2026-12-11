#pragma once

#include <Client.h>
#include <mbedtls/ctr_drbg.h>
#include <mbedtls/entropy.h>
#include <mbedtls/ssl.h>
#include <mbedtls/x509_crt.h>

class BackendTlsClient final : public Client {
public:
    explicit BackendTlsClient(Client &transport);
    ~BackendTlsClient() override;

    using Print::write;

    int connect(IPAddress ip, uint16_t port) override;
    int connect(const char *host, uint16_t port) override;
    size_t write(uint8_t value) override;
    size_t write(const uint8_t *buffer, size_t size) override;
    int available() override;
    int read() override;
    int read(uint8_t *buffer, size_t size) override;
    int peek() override;
    void flush() override;
    void stop() override;
    uint8_t connected() override;
    explicit operator bool() override;

private:
    static int sendBio(void *context, const unsigned char *buffer, size_t size); //NOSONAR
    static int receiveBio(void *context, unsigned char *buffer, size_t size); //NOSONAR
    void resetTls();

    Client &transport_;
    mbedtls_ssl_context ssl_;
    mbedtls_ssl_config config_;
    mbedtls_ctr_drbg_context random_;
    mbedtls_entropy_context entropy_;
    mbedtls_x509_crt rootCa_;
    bool active_ = false;
    int peeked_ = -1;
};
