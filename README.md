# WSN nhiệt độ Zigbee dạng cây

Dự án học phần EE4552: xây dựng và đánh giá mạng cảm biến không dây đa chặng để giám sát nhiệt độ tại các khu vực trong tòa nhà. Mạng mục tiêu gồm bốn node cảm biến và một Gateway, dùng Zigbee trên ESP32-C6.

README này mô tả cấu trúc và trạng thái của source hiện có, đồng thời ghi lại các yêu cầu và phép thử trong báo cáo. “Có source” không đồng nghĩa với “đã kiểm thử đạt”.

## 1. Mô hình hệ thống

```text
N1 ─┐
    ├──> N3 (Router + relay) ───> Gateway (Coordinator) ───> PC/Dashboard
N2 ─┘
N4 ────────────────────────────> Gateway
```

| Node | Vị trí/vai trò theo báo cáo | Tuyến dự kiến | Trạng thái source trong folder |
|---|---|---|---|
| N1 | Kho hóa chất, khu lạnh; End Device | N1 → N3 → Gateway | Có firmware; gửi tới short address N3 cấu hình trong `main.c` |
| N2 | Kho hóa chất, khu nhiệt độ phòng; End Device | N2 → N3 → Gateway | Chưa có project/firmware |
| N3 | Phòng thí nghiệm chính; Router, cảm biến và relay | N3 → Gateway; nhận N1/N2 | Có firmware Router và logic nhận/chuyển tiếp packet N1/N2 |
| N4 | Phòng thiết bị; End Device | N4 → Gateway | Chưa có project/firmware |
| Gateway | Phòng quản lý; Coordinator, kết nối PC qua UART | Gốc mạng | Có firmware nhận packet, xuất JSON và theo dõi timeout N1/N3 |

Đây là topology tree hai tầng. Star chỉ dùng làm cấu hình đối chứng nếu còn thời gian; không thay topology tree trong bài kiểm tra chính. Tree hiện không có yêu cầu tự tìm đường vòng khi relay hỏng.

## 2. Cấu trúc thư mục

```text
.
├── CMakeLists.txt                         # CMake mẫu ở root; không phải project firmware tổng
├── README.md
└── firmware
    ├── common
    │   └── wsn_protocol.h                 # Tham số Zigbee và packet chung 12 byte
    ├── components
    │   └── wsn_end_device                  # Component End Device dùng chung; hiện chưa được N1 nối vào build
    ├── gateway_coordinator                 # Project Gateway độc lập
    ├── node_n1                             # Project N1 độc lập
    └── node_relay_n3                       # Project N3 độc lập
```

Mỗi thư mục Gateway/N1/N3 là một ESP-IDF project riêng, có `CMakeLists.txt`, `sdkconfig` và thư mục `build` riêng. Chạy `idf.py` từ thư mục project tương ứng; không build từ root repository.

## 3. Protocol và luồng dữ liệu hiện tại

Thông số chung trong `firmware/common/wsn_protocol.h`:

- Zigbee channel: 25; custom cluster: `0xFC01`; endpoint: 1.
- Coordinator short address: `0x0000`.
- Packet `wsn_pkt_t` dài 12 byte, gồm `node_id`, `seq`, `ts`, nhiệt độ ×100, điện áp pin và `flags`.
- Node ID: N1=1, N2=2, N3=3, N4=4.
- `seq` bắt đầu từ 0 là hợp lệ và tăng theo từng packet. Nó là số thứ tự, không phải nhiệt độ.
- `flags` có bit báo lỗi cảm biến, pin yếu, cảnh báo nhiệt độ và mã lỗi cảm biến. Khi có `WSN_FLAG_SENSOR_ERR`, trường nhiệt độ bằng 0 trong packet không phải số đo thật.

N1 hiện gửi packet unicast tới short address N3. N3 nhận packet có ID N1/N2, loại packet lặp theo `(node_id, seq)`, rồi gửi nguyên packet tới Gateway `0x0000`. N3 cũng gửi telemetry của chính nó. N4 sau này sẽ gửi trực tiếp tới Gateway.

Gateway xuất từng dòng JSON qua UART, chưa tự ghi CSV/SQLite và chưa có Web Dashboard trong repository. Packet lỗi cảm biến được xuất với `temp: null`, `sensor_ok: false` và mã/tên lỗi; packet hợp lệ có `temp` dạng số và `sensor_ok: true`. Với packet N1 đi qua N3, `src_addr` mà Gateway nhìn thấy là địa chỉ hop gửi trực tiếp tới Gateway (thường là N3), không phải địa chỉ gốc N1.

Source Gateway hiện theo dõi trạng thái ứng dụng của N1 và N3: startup grace 60 giây, timeout 15 giây. Trạng thái `offline` nghĩa là quá thời hạn không nhận telemetry; nó không tự chứng minh node đã rời mạng Zigbee. Cần build/flash và đo lại ngưỡng trên thiết bị. Báo cáo đặt mục tiêu phát hiện lỗi relay dưới 10 giây, vì vậy timeout 15 giây hiện chưa đạt mục tiêu này.

## 4. Môi trường build

Môi trường ghi nhận trong log của dự án:

- ESP-IDF v5.4.2 (log hiển thị `v5.4.2-dirty`).
- Target: ESP32-C6.
- Gateway: COM5; N1: COM7; N3: COM8 theo cấu hình thiết bị hiện tại. Kiểm tra lại Device Manager nếu cổng thay đổi.

Mở PowerShell đã chạy ESP-IDF `export.ps1`. Nếu terminal báo `IDF_TARGET` là `esp32` trong khi project dùng ESP32-C6, đặt target cho terminal hiện tại:

```powershell
$env:IDF_TARGET = "esp32c6"
```

Các project đã có `sdkconfig` target C6 và partition table tùy chỉnh. Không xóa `sdkconfig` hoặc thay `partitions.csv` tùy tiện: bảng có các partition `zb_storage` và `zb_fct` cho Zigbee.

## 5. Build, flash và mở monitor

Mở **ba terminal ESP-IDF riêng** vì lệnh `monitor` chiếm terminal. Khởi động Gateway trước, rồi N3, sau đó N1. Giữ các node đang chạy trong lúc kiểm tra tuyến.

### Gateway — COM5

```powershell
cd firmware\gateway_coordinator
idf.py -p COM5 build flash monitor
```

### N3 — COM8

```powershell
cd firmware\node_relay_n3
idf.py -p COM8 build flash monitor
```

### N1 — COM7

```powershell
cd firmware\node_n1
idf.py -p COM7 build flash monitor
```

Thoát monitor bằng `Ctrl+]`. Nếu firmware đã được nạp và chỉ cần xem log, vào project tương ứng rồi chạy `idf.py -p COMx monitor`.

N1 hiện cấu hình `N3_SHORT_ADDR` trong `firmware/node_n1/main/main.c` (địa chỉ gần nhất trong log là `0x48EF`). Nếu N3 gia nhập lại mạng và short address thay đổi, cập nhật địa chỉ N1 rồi build/flash lại N1. Địa chỉ này là Zigbee short address, không phải COM port.

## 6. Log cần quan sát khi kiểm tra tuyến

Với N1 → N3 → Gateway, đối chiếu theo thứ tự:

1. N1 báo đưa packet vào hàng đợi gửi tới N3.
2. N3 có log `RX N1`, sau đó `FORWARD GW`.
3. Gateway có JSON telemetry với `node_id: 1`.

TSN trong log N1/N3 không xác nhận Gateway đã nhận packet. Dùng log RX tại N3 và JSON tại Gateway làm bằng chứng đầu-cuối.

Ví dụ trạng thái node để chương trình PC/Dashboard xử lý:

```json
{"type":"node_status","node_id":1,"status":"offline","reason":"data_timeout","last_seen_age_ms":15000}
{"type":"node_status","node_id":1,"status":"online","reason":"packet_received","last_seen_age_ms":0}
```

Ví dụ packet lỗi cảm biến:

```json
{"type":"telemetry","node_id":1,"seq":7,"temp":null,"sensor_ok":false,"sensor_error_code":1,"sensor_error":"NO_RESPONSE"}
```

Không bỏ packet đầu tiên chỉ vì `seq` bằng 0. Với nhiệt độ, ghi `null`/ô trống khi `sensor_ok` là `false`; chỉ ghi `0°C` khi đó thực sự là số đo hợp lệ.

## 7. Yêu cầu và kế hoạch kiểm thử trong báo cáo

Các mục tiêu định lượng cần dùng khi hoàn thiện và nghiệm thu:

- Kiến trúc: 4 sensor + 1 Gateway theo tree; N1/N2 qua N3, N4 trực tiếp Gateway.
- Theo báo cáo, mục tiêu đo nhiệt độ môi trường là dải 0–60 °C, sai số ±0.5 °C và độ phân giải 0.125 °C; cần đối chiếu với nhiệt kế chuẩn. Chốt lại tiêu chí cùng cảm biến cuối cùng vì phần cứng cảm biến đang được thay đổi.
- Phần cứng/nền tảng trong báo cáo: ESP32-C6, Zigbee 2.4 GHz, node pin dùng cell 18650; BOM dự toán 1.272.000 VNĐ.
- Chu kỳ lấy mẫu/gửi: 30 giây vận hành, 5 giây thử nghiệm, 120 giây đo năng lượng.
- Phạm vi mục tiêu 20 m; PDR mục tiêu ≥95% cho 1-hop và ≥90% cho 2-hop.
- Độ trễ mục tiêu ≤300 ms cho 1-hop và ≤500 ms cho 2-hop. Chỉ báo cáo độ trễ một chiều nếu có đồng bộ thời gian/điểm đo chung; nếu không, đo RTT bằng cùng đồng hồ.
- Bài T6 yêu cầu phát hiện lỗi relay dưới 10 giây và đo thời gian phục hồi.
- Gateway/Dashboard cần hiển thị theo node, lưu lịch sử, cảnh báo ngưỡng và xuất CSV/Excel.

| Test | Nội dung cần có minh chứng |
|---|---|
| T1 | Đối chiếu nhiệt độ với nhiệt kế chuẩn; báo sai số và độ lặp lại theo cấu hình cảm biến cuối cùng |
| T2 | Đo 1-hop N4/N3 → Gateway; số gói gửi/nhận, PDR, độ trễ/RTT và RSSI/LQI nếu thu được |
| T3 | Chứng minh N1/N2 → N3 → Gateway; log ở source, relay và Gateway; kiểm tra forwarding/chống trùng |
| T4 | So sánh tải 1, 2, 3, 4 node; PDR, trễ và packet trùng/mất |
| T5 | Thử LOS, tường/cửa và vị trí trong/ngoài tủ kim loại; phân tích ảnh hưởng tới liên kết |
| T6 | Tắt N3, ghi thời điểm Gateway cảnh báo N1/N2/N3 offline, bật lại và đo phục hồi |
| T7 | Đo dòng active/TX/RX/sleep; so sánh chu kỳ 30 và 120 giây; ước lượng tuổi thọ pin |
| T8 | Demo toàn hệ thống, cảnh báo ngưỡng, dashboard, lịch sử và export CSV/Excel |

Các phép đo T1–T8 chưa có dữ liệu minh chứng trong folder source hiện tại. Khi đo độ tin cậy, báo cáo tối thiểu 100 packet nguồn cho mỗi cấu hình theo kế hoạch trong báo cáo; lưu log thô cùng cấu hình, vị trí, vật cản và thời gian đo.

## 8. Những phần còn thiếu so với mục tiêu dự án

- **N2 và N4:** chưa có ESP-IDF project/firmware.
- **Dashboard, lịch sử và CSV/Excel:** chưa có chương trình PC; hiện Gateway chỉ xuất JSON qua UART.
- **Watchdog:** source Gateway mới cấu hình theo dõi N1/N3 với timeout 15 giây; cần kiểm tra thực tế và điều chỉnh để đạt mục tiêu T6 dưới 10 giây. Thêm N2/N4 vào danh sách node mong đợi khi firmware của chúng sẵn sàng. Với chu kỳ vận hành 30/120 giây, phải cấu hình timeout tương ứng, không giữ máy móc 15 giây.
- **Bằng chứng hop:** `wsn_pkt_t` hiện chưa có trường `Hop_Count` hoặc `Via_Relay_ID` như test T3 yêu cầu. Gateway chỉ thấy `src_addr` của hop gửi trực tiếp tới nó; cần bổ sung trường protocol hoặc ghép log RX/forward tại N3 với log Gateway để chứng minh tuyến 2-hop.
- **Telemetry/độ tin cậy:** chưa có ACK ứng dụng, PDR/RTT tổng hợp hay log RSSI/LQI đầu-cuối. Log TSN không thay thế ACK.
- **Shared component:** `wsn_end_device` đã có source nhưng N1 hiện vẫn là firmware riêng và chưa gọi component; chưa có N2/N4 dùng thử component.
- **Tài liệu sản phẩm:** cần bổ sung sơ đồ khối/topology thực tế, BOM cuối, hình lắp đặt và hướng dẫn triển khai.

Sensor driver trong code hiện có là phần có thể thay thế; chốt phần cứng cuối trước khi làm T1 và cập nhật mô tả/cấu hình tương ứng.
