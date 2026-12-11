# ESP32 Rover Monitoring

Firmware Rover đọc dữ liệu GNSS qua UART và chuyển tiếp NMEA hợp lệ lên Connect:

- MQTT là kênh chính.
- WebSocket thay MQTT khi mất kết nối hoặc publish thất bại. Địa chỉ gốc `wss://host:port` được nhập trong Connect lúc tạo Rover; Connect ghép serial và token vào endpoint `/ws/agent/<serial>?token=<device_token>`. Mặc định là `wss://connect.aitogy.com:443`.
- Không tính chuyển dịch hay biến đổi tọa độ trong firmware.
- PlatformIO bật `BACKEND_WEBSOCKET_ENABLED=1` cho các environment Rover.
- Các lệnh Auto Base, Reference Check và VN2000 không được hỗ trợ trong bản Rover; bộ giải mã VN2000 bị loại khỏi build.

Rover publish NMEA lên MQTT topic `device/<serial>/raw_data`; Connect lưu telemetry từ topic này. WebSocket dự phòng gửi cùng dữ liệu dưới event `gnss.nmea`.

OTA Rover dùng API riêng trong `connect/aitogy.click/backend/control_plane/rover_firmware_routes.py`. Firmware kiểm tra chữ ký và SHA-256 trước khi ghi vào phân vùng OTA.
