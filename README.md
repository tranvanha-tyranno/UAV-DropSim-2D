# Drone Drop Sim - Auto Drop 5 Targets

Trình mô phỏng (Pygame) cho bài toán drone thả bóng với **1 camera top-down**. Dùng để
luyện/viết thuật toán điều khiển tự động (`mission/auto.py`) mà **không cần phần cứng thật**.

Drone bay dọc một line trắng vào vùng thả bóng, nhìn xuống bằng 1 camera 90°, mang 5 quả bóng ở
5 bộ phận thả (dropper). Môi trường có **sai số hướng ẩn** mô phỏng sai lệch thực tế.

---

## 1. Cài đặt & chạy

```bash
pip install pygame numpy

# (tùy chọn) sinh lại 5 map
python world.py --seed 7

# chế độ người dùng (nhập tay) - mặc định
python app.py --mode user --map 1

# chế độ tự động (logic ở mission/auto.py)
python app.py --mode auto --map 1
```

- `--map 1` = map **cố định** (đúng bản đồ thi đấu). `--map 2..5` = map **random**.
- Chạy từ máy có màn hình (cửa sổ Pygame). Trái = camera 640×640, phải = HUD + minimap.

### Điều khiển (mode user)
Gõ vào ô nhập rồi **Enter**:
- `dy dx`  → đi: `dy` tiến (+Y), `dx` sang phải (+X). VD `2 0.5`. Tự chia bước ≤ 0.5 m và chạy dần.
- `d`        → thả bóng từ dropper đang nằm trên 1 vòng (tự chọn).
- `d1`..`d5` → thả bóng từ dropper cụ thể.

Phím chung: **M** đổi map · **R** reset map (sai số mới) · **ESC** thoát.

---

## 2. Hệ tọa độ & sân

Tọa độ ghi dạng **(y, x)**, đơn vị mét:
- **+Y** = đi thẳng dọc line (forward) → **lên trên** trong ảnh camera.
- **+X** = sang **phải** → sang phải trong ảnh camera.

Sân (theo bản đồ thi đấu):
- Line trắng: `(0,0) → (7.5,0)`.
- Đầu line (7.5) = mép gần vòng đỏ trung tâm-cạnh; tâm vùng thả `(10.5, 0)`, bán kính `2.5 m`
  (vùng tròn này **không vẽ** trên camera).
- **5 vòng tròn:** 1 đỏ ở tâm + 4 vòng tâm nằm trên đường biên r=2.5 (mỗi 1/4 cung tối đa 1 vòng):
  đỏ r=0.5, vàng r=0.3 ×2, xanh r=0.2.

Camera: 640×640 px ↔ 2×2 m thực (**320 px/m**), tâm ảnh = vị trí drone.

### Sai số hướng ẩn (quan trọng)
Lúc khởi tạo, drone bị lệch hướng ngẫu nhiên **±5.00°–9.99°** (không hiển thị ở đâu). **Bản đồ/camera
vẫn hiển thị tọa độ chuẩn** (line thẳng) — sai số **chỉ** tác động lên **chuyển động**: ra lệnh
"đi thẳng" thì drone sẽ **trôi lệch** dần. Thuật toán phải tự phát hiện sai số và bù lại khi bay.

---

## 3. Kiến trúc 3 layer

```
VISION ──Target(frame)──▶ MISSION ──HighLevelCommand──▶ DRONE ──▶ (engine vật lý)
  ▲ frame ảnh                 │  quyết định                 │ thực thi + sai số ẩn
  └───────────────── Telemetry ◀───────────────────────────┘
```

| Thư mục | Vai trò | Cổng giao tiếp |
|---|---|---|
| `vision/` | Cấp **frame ảnh** camera (sensor) | `VisionAPI.read()` → ndarray (640,640,3) RGB |
| `mission/` | **Quyết định** (user/auto) | phát `HighLevelCommand` (MOVE / DROP / NONE) |
| `drone/` | **Thực thi**: di chuyển (+ sai số ẩn), thả bóng | `DroneAPI.command()` , `get_telemetry()` |
| `world.py` | Môi trường/cấu hình dùng chung (map, tọa độ, hằng số) | — |
| `ui/runner.py` | Cửa sổ Pygame + HUD/minimap | — |

Các layer **chỉ chạm nhau qua API**, payload là dataclass:
- `Telemetry(y_m, x_m, balls_left, dropped_count)` — **không** lộ sai số hướng.
- `HighLevelCommand.move(dy, dx)` / `.drop(i)` / `.none()`.

### Cây file
```
testcases/
├── app.py            entry: parse args + wire 3 layer
├── world.py          map, tọa độ, màu, hằng số (dùng chung)
├── maps/             map_01..05.json
├── vision/   render.py · api.py(VisionAPI)
├── drone/    state.py(Drone) · engine.py · telemetry.py · api.py(DroneAPI)
├── mission/  command.py · loader.py · mission.json · controller.py · user.py · auto.py
└── ui/       runner.py
```

---

## 4. Thuật toán tự động trong `mission/auto.py`

File `mission/auto.py` hiện đã có thuật toán để UAV tự tìm và thả bóng vào đủ **5 ô tròn**.
Thuật toán chỉ điều khiển qua API của simulator:

```python
frame = self.vision.read()              # ndarray (640,640,3) RGB — ảnh camera hiện tại
telem = self.drone.get_telemetry()      # y_m, x_m, balls_left, dropped_count
self.drone.command(HighLevelCommand.move(dy, dx) | .drop(i) | .none())
```

### Luồng xử lý

1. **Hiệu chuẩn sai số hướng**
   - UAV bay thử 1 bước thẳng.
   - Đọc telemetry sau bước đó để biết thực tế bị lệch trái/phải bao nhiêu.
   - Từ đó tính góc lệch và bù ngược lại ở các lệnh bay sau.

2. **Bám line ở đoạn đầu**
   - Khi còn thấy line trắng trong camera, UAV giữ line gần giữa ảnh và bay tiến.
   - Line chỉ dùng để đưa UAV vào vùng thả ban đầu, không dùng để tìm toàn bộ các ô.

3. **Quét ziczac khi hết line**
   - Khi không còn thấy line, UAV chuyển sang scan ziczac trong vùng trước mặt.
   - Scan ziczac không dùng góc 180/150/... và không biết trước vị trí từng ô.
   - Mục tiêu của scan chỉ là đưa camera đi qua đủ nhiều vùng để phát hiện vòng màu.

4. **Nhận diện vòng bằng camera**
   - Thuật toán tách màu đỏ, vàng, xanh từ frame RGB.
   - Các pixel cùng màu được gom thành cụm bằng connected components.
   - Tâm cụm màu được đổi từ tọa độ ảnh sang tọa độ mét dựa trên `world.SCALE`.

5. **Bay tới vòng và thả bóng**
   - Khi thấy một vòng, UAV bay tới tâm vòng đó.
   - Mỗi tick đều gọi `drone.suggest_dropper()` để kiểm tra có dropper nào đang nằm trên vòng chưa thả không.
   - Nếu có, UAV gửi lệnh `HighLevelCommand.drop(i)`.
   - Vòng đã thả sẽ chuyển sang màu xám, nên không bị detect lại.

6. **Kết thúc**
   - Khi `telemetry.dropped_count == 5`, controller trả `HighLevelCommand.none()` và dừng.

### Pseudo-code

```text
while chua_tha_du_5_o:
    neu_chua_hieu_chuan:
        bay_thu_1_buoc_va_tinh_goc_lech
        continue

    neu_dropper_dang_nam_tren_vong:
        tha_bong
        continue

    neu_camera_thay_vong_mau:
        tinh_toa_do_vong_tu_anh
        bay_toi_vong
        continue

    neu_con_thay_line_trang:
        bam_line_va_bay_tien
    else:
        scan_ziczac_de_tim_vong
```

### Ghi chú về scan ziczac

Sau khi hết line, UAV không bay theo các góc quanh hình tròn nữa. Nó lấy vị trí hiện tại làm điểm
bắt đầu, rồi quét trái/phải theo từng hàng:

```text
trai -> phai
phai -> trai
trai -> phai
...
```

Các hằng số chính trong `mission/auto.py`:

```python
SCAN_WIDTH_M = 2.6
SCAN_FORWARD_M = 5.8
SCAN_ROW_STEP_M = 0.8
```

Nhờ vậy thuật toán thực tế hơn: line chỉ dùng ở đoạn đầu, còn việc tìm ô phụ thuộc vào camera và
đường scan tự sinh.

### Quy ước
- `move(dy, dx)`: 1 bước, engine tự giới hạn ≤ 0.5 m và áp sai số ẩn. Gọi lại mỗi tick.
- `drop(i)`: thả bóng dropper `i` (0..4). Trúng vòng → `telemetry.dropped_count` tăng.
- Trả `none()` để kết thúc.

### Kiểm tra
```bash
python app.py --mode auto --map 1
```
Quan sát minimap/HUD: `Dropped circles` cần đạt `5/5`. Đổi map bằng **M** để kiểm tra map 2-5,
hoặc bấm **R** để reset map và sinh sai số hướng mới.
