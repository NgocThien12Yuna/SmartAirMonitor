# Smart Air Monitor V9 – chỉnh ngưỡng cảnh báo đơn giản

## Nạp mã
- Arduino IDE: mở `SmartAirMonitor_V9/SmartAirMonitor_V9.ino`.
- Board ESP32 Dev Module (ESP32 DevKit V1), Arduino ESP32 core 3.x.
- Thư viện: Adafruit AHTX0, ScioSense ENS160.
- Giữ nguyên chân trên PCB: SDA=21, SCL=22, GP2Y LED=25, ADC=34, PWM quạt=26, còi=27.
- Kết nối Wi-Fi `SmartAirMonitor` (mật khẩu ghi trong mã, hãy thay trước khi sử dụng công khai), mở `http://192.168.4.1`.

## Ngưỡng cảnh báo
- Mục `Chỉnh ngưỡng cảnh báo (số đo thật)` có đúng ba ô: GP2Y (µg/m³ ước tính), TVOC (ppb), eCO2 (ppm).
- Chỉnh bất kỳ giá trị nào, nhấn `Áp dụng ngưỡng`.
- Nếu bất kỳ chỉ số thật nào vượt ngưỡng và qua thời gian xác nhận: trạng thái cao, quạt 80% trong chế độ tự động, còi kêu theo nhịp.
- Mỗi giới hạn có vùng trễ tự động khoảng 10% (bụi tối thiểu 0.2 µg/m³, TVOC tối thiểu 2 ppb, eCO2 tối thiểu 10 ppm), giúp tránh bật/tắt chớp nhoáng.
- `Khôi phục mặc định` hoặc hết 10 phút: trả về thuật toán phân loại ba mức cũ với các ngưỡng chuẩn của sketch.
- Đây là chế độ KIỂM THỬ bằng cảm biến thật, không có nghĩa không khí đạt mức ô nhiễm cao theo tiêu chuẩn môi trường.
- Chế độ quạt Thủ công giữ PWM do người dùng chọn; còi vẫn báo theo trạng thái.

## Không thay đổi
Các bộ lọc GP2Y, dữ liệu cảm biến, biểu đồ, quạt PWM/kick-start, còi, cảnh báo lỗi và giả lập 5 tình huống được giữ nguyên về chức năng.

## Kiểm tra
Kiểm tra cú pháp JS bằng Node và cấu trúc mã. Chưa thể biên dịch trên Arduino ESP32 core hoặc nạp thử PCB trong môi trường này.
