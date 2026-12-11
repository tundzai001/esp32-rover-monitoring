# Rover monitoring firmware

- Firmware queues checksum-valid NMEA sentences from the GNSS UART.
- MQTT is the primary telemetry transport. Rover publishes to `device/<serial>/raw_data`, which Connect stores as telemetry.
- MQTT is attempted first for every NMEA sentence. Only when it is disconnected or publish fails, WebSocket sends `event_type=gnss.nmea` to the WSS endpoint entered in Connect during Rover creation (default `wss://connect.aitogy.com:443`); Connect adds the serial and provisioned device token.
- The provisioned WSS endpoint is stored in agent NVS and reconnects after reboot.
- VN2000, RTCM uplink, NTRIP caster, Base/Reference workflows, receiver setup commands, and legacy Serial/MQTT ATG commands are removed.
- Connect provides separate Rover upload, release, download, and signed OTA update routes.

Build: `pio run -e tdm240x_dev_general`.
