"""Run the Rover NMEA transport against simulated MQTT and WebSocket failures."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'src/functions/backend/Backend_Agent.cpp').read_text()
method = source[source.index('void BackendAgentTransport::drainDataQueues()'):source.index('void BackendAgentTransport::setupWebsocket()')]
topic = source[source.index('String BackendAgentTransport::rawDataTopic() const'):source.index('String BackendAgentTransport::commandTopic() const')]
harness = r'''
#include <Arduino.h>
#define ARDUINOJSON_ENABLE_ARDUINO_STRING 1
#include <ArduinoJson.h>
#include <array>
#include <cassert>
#include <cstring>
#include <deque>
struct NmeaPacket { std::array<uint8_t, 256> data{}; uint16_t length = 0; };
using Queue = std::deque<NmeaPacket>;
constexpr int pdTRUE = 1;
int xQueueReceive(Queue *q, NmeaPacket *p, int) {
    if (q->empty()) return 0;
    *p = q->front(); q->pop_front(); return pdTRUE;
}
int xQueueSendToFront(Queue *q, NmeaPacket *p, int) { q->push_front(*p); return pdTRUE; }
struct Mqtt {
    bool up = true, accept = true;
    int calls = 0; String topic; std::string payload;
    bool publish(const char *t, const uint8_t *p, size_t n) {
        ++calls; topic = t; payload = std::string(reinterpret_cast<const char *>(p), n); return accept;
    }
} mqtt;
Mqtt &mqttClient() { return mqtt; }
Mqtt data;
bool separate = false;
bool usesDataBroker() { return separate; }
bool publishRoverData(const String &serial, const uint8_t *bytes, size_t length) {
    return data.publish(serial.c_str(), bytes, length);
}
struct Socket {
    bool up = true, accept = true; int calls = 0; String payload;
    bool sendText(const String &p) { ++calls; payload = p; return accept; }
} socket;
struct Owner {
    Queue *nmeaQueue_; Socket *websocket_ = &socket; String serialNumber_ = "rover-42";
    String serial() const { return serialNumber_; }
    bool mqttConnected() const { return mqtt.up; }
    bool websocketConnected() const { return socket.up; }
    String rawDataTopic() const { return String("device/") + serialNumber_ + "/raw_data"; }
};
struct BackendAgentTransport {
    Owner *owner_;
    String rawDataTopic() const;
    void drainDataQueues();
};
'''
checks = r'''
int main() {
    Queue q; Owner owner{&q}; BackendAgentTransport transport{&owner};
    NmeaPacket packet; const char *line = "$GNGGA,123519,,,,,0,00,99.9,,,,,,*48\r\n";
    packet.length = std::strlen(line); std::memcpy(packet.data.data(), line, packet.length);
    assert(transport.rawDataTopic() == "device/rover-42/raw_data");
    q.push_back(packet); transport.drainDataQueues();
    assert(q.empty() && mqtt.calls == 0 && socket.calls == 0 && data.calls == 0);
    separate = true; data.accept = false; socket.accept = true;
    q.push_back(packet); transport.drainDataQueues();
    assert(q.size() == 1 && data.calls == 1 && mqtt.calls == 0 && socket.calls == 0);
    data.accept = true; transport.drainDataQueues();
    assert(q.empty() && data.calls == 2 && data.payload == line && data.topic == "rover-42");
    packet.length = 3;
    packet.data[0] = 0xd3; packet.data[1] = 0; packet.data[2] = 0xff;
    q.push_back(packet); transport.drainDataQueues();
    assert(data.payload.size() == 3 && !std::memcmp(data.payload.data(), packet.data.data(), 3));
    assert(mqtt.calls == 0 && socket.calls == 0);
}
'''
with tempfile.TemporaryDirectory(prefix='rover-transport-') as directory:
    path = Path(directory)
    (path / 'check.cpp').write_text(harness + topic + method + checks)
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-I' + str(root / 'test/host'),
                    '-I' + str(root / '.pio/libdeps/tdm240x_dev_general/ArduinoJson/src'),
                    str(path / 'check.cpp'), '-o', str(path / 'check')], check=True)
    subprocess.run([str(path / 'check')], check=True)
print('PASS: device serial topic, separate MQTT routing, disabled publishing and outage retry')
