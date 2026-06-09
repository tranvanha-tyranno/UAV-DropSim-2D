# UAV DropSim 2D

Trình mô phỏng 2D bằng Pygame cho bài toán UAV bay theo line, tìm vòng màu bằng
camera top-down và thả bóng vào đủ 5 mục tiêu. Dự án dùng để thử nghiệm thuật
toán điều khiển tự động trong `mission/auto.py` mà không cần phần cứng thật.

Repository: <https://github.com/tranvanha-tyranno/UAV-DropSim-2D.git>

## Tải source code v1.0.0

Khuyến nghị tải đúng tag `v1.0.0` để mã nguồn khớp với tài liệu này.

Cách 1: clone bằng Git.

```bash
git clone --branch v1.0.0 --depth 1 https://github.com/tranvanha-tyranno/UAV-DropSim-2D.git
cd UAV-DropSim-2D
```

Cách 2: tải file nén source code.

- ZIP: <https://github.com/tranvanha-tyranno/UAV-DropSim-2D/archive/refs/tags/v1.0.0.zip>
- TAR.GZ: <https://github.com/tranvanha-tyranno/UAV-DropSim-2D/archive/refs/tags/v1.0.0.tar.gz>

## Tạo môi trường Python

Dự án cần Python 3.10 trở lên. Nên dùng môi trường ảo để các thư viện không lẫn
với hệ thống.

Trên Linux/macOS:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Trên Windows PowerShell:

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Nếu PowerShell chặn activate script, chạy:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

Thoát môi trường ảo:

```bash
deactivate
```

## Chạy mô phỏng

Chế độ người dùng nhập tay:

```bash
python app.py --mode user --map 1
```

Chế độ tự động, dùng thuật toán trong `mission/auto.py`:

```bash
python app.py --mode auto --map 1
```

Tham số:

- `--mode user`: điều khiển bằng lệnh nhập tay.
- `--mode auto`: UAV tự bám line, tìm vòng và thả bóng.
- `--map 1`: map cố định.
- `--map 2..5`: map random đã lưu trong thư mục `maps/`.

Trong cửa sổ Pygame:

- Khung bên trái là ảnh camera top-down `640x640`.
- Khung bên phải là HUD và minimap.
- Phím `M`: đổi map.
- Phím `R`: reset môi trường, sinh sai số hướng mới.
- Phím `ESC`: thoát.

Điều khiển ở `--mode user`:

- Nhập `dy dx` rồi Enter để di chuyển, ví dụ `2 0.5`.
- Nhập `d` để thả bằng dropper đang nằm trên vòng hợp lệ.
- Nhập `d1` đến `d5` để thả bằng dropper cụ thể.

## Cấu trúc dự án

```text
UAV-DropSim-2D/
├── app.py                 # điểm vào chương trình
├── world.py               # hằng số sân, camera, map, màu
├── requirements.txt       # thư viện Python cần cài
├── maps/                  # map_01..05.json
├── drone/                 # engine vật lý, telemetry, DroneAPI
├── mission/               # controller user/auto và lệnh HighLevelCommand
├── ui/                    # cửa sổ Pygame, HUD, minimap
└── vision/                # render camera và VisionAPI
```

Luồng 3 layer:

```text
VISION  ->  MISSION  ->  DRONE
frame       decision     execute
            command      telemetry
```

Các API chính:

- `VisionAPI.read()` trả về ảnh camera RGB dạng `ndarray`.
- `DroneAPI.get_telemetry()` trả về `y_m`, `x_m`, `balls_left`, `dropped_count`.
- `DroneAPI.command(cmd)` thực thi `HighLevelCommand`.
- `HighLevelCommand.move(dy, dx)` di chuyển một bước.
- `HighLevelCommand.drop(i)` thả bóng từ dropper `i`.
- `HighLevelCommand.none()` đứng yên hoặc kết thúc.

## Sân, camera và tọa độ

Tọa độ dùng dạng `(y, x)`, đơn vị mét:

- `+Y`: hướng tiến dọc line trắng.
- `+X`: hướng sang phải.
- Line trắng: từ `(0.0, 0.0)` đến `(7.5, 0.0)`.
- Tâm vùng thả: `(10.5, 0.0)`.
- Bán kính vùng thả: `2.5 m`.
- Camera: `640x640 px`, nhìn vùng `2m x 2m`.
- Tỉ lệ ảnh: `320 px/m`.

Mỗi map có 5 vòng:

- 1 vòng đỏ ở tâm vùng thả.
- 4 vòng nằm trên biên vùng thả.
- Vòng đỏ bán kính `0.5 m`.
- Vòng vàng bán kính `0.3 m`.
- Vòng xanh bán kính `0.2 m`.

Môi trường có sai số hướng ẩn khoảng `5.00` đến `9.99` độ. Sai số này không lộ
qua telemetry; nó chỉ làm lệnh di chuyển bị lệch so với hướng mong muốn. Vì vậy
thuật toán tự động phải tự hiệu chuẩn trước khi bay.

## Thuật toán tự động trong `mission/auto.py`

`mission/auto.py` hiện thực `AutoController`. Controller chỉ dùng camera,
telemetry và lệnh mức cao, không đọc trực tiếp vị trí thật của vòng trong map.

Các hằng số chính:

```python
ACT_EVERY = 4
TARGET_COUNT = world.N_DROPPERS
SCAN_WIDTH_M = 2.6
SCAN_FORWARD_M = 5.8
SCAN_ROW_STEP_M = 0.8
```

### 1. Hiệu chuẩn sai số hướng

Ở tick đầu, UAV lưu vị trí hiện tại rồi gửi một lệnh đi thẳng dài
`world.MAX_STEP_M = 0.5 m`.

Sau khi UAV di chuyển, thuật toán đọc telemetry để lấy vector di chuyển thật:

```text
dy = y_hien_tai - y_ban_dau
dx = x_hien_tai - x_ban_dau
bias = atan2(dx, dy)
```

Góc `bias` này được lưu vào `_bias_rad`. Từ đó, mọi lệnh bay tới điểm mục tiêu
đều được xoay ngược lại để bù sai số hướng.

### 2. Di chuyển tới một điểm

Hàm `_move_to()` nhận điểm đích `(y_m, x_m)`, tính vector từ UAV tới đích, giới
hạn độ dài vector tối đa `0.5 m`, rồi bù góc lệch hướng:

```text
cmd_dy = cos(bias) * wy + sin(bias) * wx
cmd_dx = -sin(bias) * wy + cos(bias) * wx
```

Nhờ vậy, dù engine áp sai số hướng ẩn, vector di chuyển thật vẫn tiến gần về
tọa độ mong muốn trong hệ tọa độ sân.

### 3. Bám line trắng

Ở đoạn đầu, UAV tìm line trắng trong ảnh camera:

```python
mask = (r > 220) & (g > 220) & (b > 220)
```

Các pixel trắng được gom thành connected components. Một cụm được xem là line
nếu đủ cao và đủ hẹp:

- `h >= 55`
- `w <= 45`

Thuật toán chọn cụm line cao nhất, tính độ lệch ngang của tâm line so với tâm
ảnh, rồi vừa bay tiến vừa sửa ngang:

```text
dx_correction = clip(offset_m * 0.9, -0.18, 0.18)
target_y = y_hien_tai + 0.45
target_x = x_hien_tai + dx_correction
```

Nếu không thấy line trong 2 tick liên tiếp, UAV chuyển sang pha scan.

### 4. Quét ziczac khi mất line

Khi hết line, UAV tự sinh các waypoint ziczac từ vị trí hiện tại:

```text
trai -> phai
phai -> trai
trai -> phai
...
```

Ý nghĩa các hằng số scan:

- `SCAN_WIDTH_M = 2.6`: quét sang trái/phải quanh trục giữa. Vùng thả có bán
  kính `2.5 m`, nên `2.6 m` phủ hết hai biên và dư một chút sai số.
- `SCAN_FORWARD_M = 5.8`: quét từ cuối line gần `y = 7.5` tới mép xa vùng thả
  gần `y = 13.0`, có thêm khoảng dự phòng.
- `SCAN_ROW_STEP_M = 0.8`: khoảng cách giữa hai hàng quét. Camera nhìn vùng
  `2m x 2m`, nên bước `0.8 m` tạo vùng chồng lấn để giảm nguy cơ bỏ sót vòng
  nhỏ, đặc biệt là vòng xanh bán kính `0.2 m`.

Nếu đi hết danh sách waypoint mà vẫn chưa thả đủ 5 bóng, controller sinh lại
đường scan từ vị trí hiện tại và tiếp tục tìm.

### 5. Nhận diện vòng màu

Thuật toán tách ba màu chính bằng ngưỡng RGB:

| Màu | Điều kiện RGB |
|---|---|
| Đỏ | `R > 150`, `G < 120`, `B < 120` |
| Vàng | `R > 180`, `G > 140`, `B < 120` |
| Xanh | `R < 120`, `60 < G < 170`, `B > 150` |

Sau khi có mask màu, thuật toán gom cụm bằng connected components. Tâm cụm
trong ảnh được đổi sang tọa độ sân:

```text
rx = (cx - center_x) / world.SCALE
ry = (center_y - cy) / world.SCALE
target_y = telemetry.y_m + ry
target_x = telemetry.x_m + rx
```

Để lọc nhiễu, chỉ giữ các detection nằm trong vùng hợp lý:

```text
7.2 <= target_y <= 13.6
abs(target_x) <= 3.2
```

Nếu chưa có mục tiêu, UAV chọn vòng gần tâm ảnh nhất. Nếu đang theo một mục tiêu
cũ, UAV chọn detection gần mục tiêu cũ nhất để tránh đổi mục tiêu liên tục.

### 6. Thả bóng

Mỗi tick, controller gọi:

```python
dropper = self.drone.suggest_dropper()
```

Nếu kết quả khác `None`, tức là có dropper đang nằm trên một vòng chưa thả. Khi
đó controller gửi:

```python
HighLevelCommand.drop(dropper)
```

Sau khi thả, controller so sánh `dropped_count` trước và sau lệnh. Nếu tăng,
mục tiêu hiện tại được xóa để UAV tìm vòng tiếp theo.

### 7. Điều kiện kết thúc

Controller trả `HighLevelCommand.none()` và dừng khi:

- `telemetry.dropped_count >= 5`, hoặc
- `telemetry.balls_left <= 0`.

Pseudo-code tổng quát:

```text
while chua_xong:
    if da_tha_du_5_vong or het_bong:
        return NONE

    if chua_hieu_chuan:
        bay_thu_1_buoc_va_tinh_goc_lech
        continue

    if co_dropper_dang_nam_tren_vong:
        return DROP

    if camera_thay_vong_mau:
        cap_nhat_muc_tieu
        return bay_toi_muc_tieu

    if con_thay_line:
        return bam_line

    return scan_ziczac
```

## Kiểm tra nhanh

Chạy auto trên map cố định:

```bash
python app.py --mode auto --map 1
```

Kỳ vọng: HUD hiển thị số vòng đã thả tăng dần tới `5/5`.

Chạy thử các map khác:

```bash
python app.py --mode auto --map 2
python app.py --mode auto --map 3
python app.py --mode auto --map 4
python app.py --mode auto --map 5
```

Sinh lại map random với seed cố định:

```bash
python world.py --seed 7
```

## Ghi chú khi phát triển

- Sửa thuật toán tự động trong `mission/auto.py`.
- Không cần sửa `drone/engine.py` để giải nhiệm vụ; engine cố tình giấu sai số
  hướng.
- `mission/user.py` dùng cho điều khiển tay và đối chiếu hành vi.
- Nếu muốn dùng OpenCV cho xử lý ảnh, có thể cài thêm `opencv-python`, nhưng bản
  `v1.0.0` chỉ cần `pygame` và `numpy`.
