# Dựng robot AGV lật khay trong MuJoCo, từng bước

Robot theo báo cáo *Thiết kế robot AGV lật khay cho trung tâm phân loại bưu kiện* (Nhóm 02): xe vi sai 0.50 × 0.44 m, 30 kg, khay 0.52 × 0.52 m lật sang phải 40° bằng xi lanh khí nén Ø25, có 18 cảm biến.

| Mặt trước + kiện | Lật khay 40° (nhìn từ sau) | Gầm xe | Sân thử |
|---|---|---|---|
| ![](images/front_right.png) | ![](images/tilt_front.png) | ![](images/under.png) | ![](images/scene.png) |

File trong thư mục này:

| File | Nội dung |
|---|---|
| `agv.xml` | Robot hoàn chỉnh: thân, bánh, khay, xi lanh, cảm biến, actuator |
| `scene.xml` | Sàn thử 3 × 3 ô 0.8 m, 1 lỗ thả có bao hứng, 1 kiện 5 kg; `include` file `agv.xml` |
| `demo.py` | Chạy 1 chu trình: tới ô → quay → lật khay → về |

Các bước dưới đây dựng lại `agv.xml` từ đầu. Mỗi bước có một đoạn XML để dán vào và một cách để kiểm tra. Bị kẹt thì mở file hoàn chỉnh ra so.

---

## Bước 0. Cài đặt

Đã thử với **MuJoCo 4.2.0**, Python 3.13. MuJoCo 3.x (bản báo cáo dùng) cũng đọc được cú pháp MJCF trong file này.

### Ubuntu 22.04 (cùng máy chạy ROS 2 Humble)

```bash
sudo apt install python3-venv python3-pip
```

```bash
python3 -m venv ~/mujoco_env
```

```bash
source ~/mujoco_env/bin/activate
```

```bash
pip install mujoco numpy
```

### Windows

Cài Python 3.10+ từ python.org (tích **Add to PATH**), mở PowerShell:

```bash
python -m venv mujoco_env
```

```bash
mujoco_env\Scripts\activate
```

```bash
pip install mujoco numpy
```

### Kiểm tra

```bash
python -c "import mujoco; print(mujoco.__version__)"
```

```bash
python -m mujoco.viewer
```

Một cửa sổ trống hiện ra là được. Kéo thả file `.xml` vào cửa sổ để mở model. Từ giờ mỗi lần sửa xong thì mở lại bằng:

```bash
python -m mujoco.viewer --mjcf=scene.xml
```

Cách dùng viewer:
- Chuột trái kéo: xoay. Chuột phải kéo: dời. Cuộn: zoom.
- Nháy đúp vào một vật để chọn, rồi giữ **Ctrl + chuột phải** kéo để đẩy nó.
- Panel phải, mục **Control**: thanh trượt cho từng actuator (bánh, xi lanh).
- Panel trái: **Rendering** bật hiện site, khung toạ độ, điểm tiếp xúc; **Group enable** bật/tắt nhóm geom/site (cảm biến nằm ở site group 4).
- Panel trái, mục **File** → **Reload**: nạp lại file sau khi sửa XML, không cần tắt cửa sổ.

---

## Quy ước dùng trong cả bài

- Trục robot giống bảng 4.1 của báo cáo: **x hướng tiến, y sang trái, z lên**, đơn vị m, kg.
- Gốc toạ độ robot nằm trên mặt sàn, ngay dưới tâm trục bánh.
- `<compiler angle="degree">`: góc trong file viết bằng độ, cảm biến vẫn trả về radian.
- Trong `size` của MuJoCo, box ghi **nửa** kích thước: thân 0.50 × 0.44 × 0.21 thì viết `size="0.25 0.22 0.105"`. Cylinder ghi `bán kính nửa_chiều_cao`.

Bảng số liệu lấy từ báo cáo:

| Bộ phận | Số liệu | Nằm ở bước |
|---|---|---|
| Thân | 0.50 × 0.44 × 0.21 m, gầm 3.5 cm, 24 kg | 2 |
| Bánh | 2 × Ø150, cách nhau 0.36 m, ở giữa thân | 3 |
| Bi đỡ | 2 × Ø40, trước và sau | 3 |
| Khay | 0.52 × 0.52 m, mặt cao 0.31 m, gờ 3 cm ở trước/sau/trái | 4 |
| Bản lề | dọc thân, cách mép phải 2 cm, cao 0.27 m, chặn 40° | 4 |
| Xi lanh | Ø25, 6 bar, hành trình 108 mm, chốt đầu cần cách bản lề 0.16 m | 5 |
| Cảm biến | 18 cái, toạ độ theo bảng 4.1 | 7 |

---

## Bước 1. Khung file và sàn

Tạo `agv.xml`:

```xml
<mujoco model="agv_lat_khay">
  <compiler angle="degree" autolimits="true"/>

  <default>
    <default class="agv">
      <default class="visual">      <!-- chỉ để nhìn: không va chạm, không khối lượng -->
        <geom contype="0" conaffinity="0" group="2" density="0"/>
      </default>
      <default class="collision">   <!-- có va chạm -->
        <geom group="0" friction="1 0.005 0.0001"/>
      </default>
      <default class="sensor_site">
        <site group="4" size="0.008" rgba="0.1 0.4 1 1"/>
      </default>
    </default>
  </default>

  <asset>
    <material name="body_black" rgba="0.12 0.12 0.13 1"/>
    <material name="red"        rgba="0.75 0.08 0.08 1"/>
    <material name="tray_white" rgba="0.92 0.92 0.92 1"/>
    <material name="rubber"     rgba="0.05 0.05 0.05 1"/>
    <material name="steel"      rgba="0.7 0.7 0.72 1"/>
    <material name="green"      rgba="0.1 0.8 0.2 1"/>
    <material name="orange"     rgba="1 0.55 0.1 1"/>
  </asset>

  <worldbody>
    <!-- robot sẽ thêm ở bước 2 -->
  </worldbody>
</mujoco>
```

Tạo `scene_min.xml` để thử trong lúc dựng (sân thử đầy đủ để ở bước 8):

```xml
<mujoco model="test">
  <include file="agv.xml"/>
  <option timestep="0.004" integrator="implicitfast"/>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="5 5 0.1" rgba="0.8 0.8 0.8 1"/>
  </worldbody>
</mujoco>
```

- `timestep 0.004` và `implicitfast` giống bảng 7.1 của báo cáo.
- Class `visual` có `density="0"`: các chi tiết trang trí như đèn, tiếp điểm, nút dừng khẩn không làm sai khối lượng xe.

**Kiểm tra:** `python -m mujoco.viewer --mjcf=scene_min.xml` hiện ra một sàn trống.

---

## Bước 2. Thân xe

Dán vào trong `<worldbody>` của `agv.xml`:

```xml
<body name="agv" pos="0 0 0" childclass="agv">
  <freejoint name="agv_root"/>
  <!-- gầm 3.5 cm + nửa chiều cao 0.105 => tâm thân cao 0.14 m -->
  <geom name="chassis" class="collision" type="box" size="0.25 0.22 0.105"
        pos="0 0 0.14" mass="22" material="body_black"/>

  <!-- các bước sau dán tiếp vào đây, bên trong body "agv" -->
</body>
```

- `freejoint` cho thân chuyển động tự do 6 bậc trên sàn.
- Báo cáo ghi thân nặng 24 kg. Ở đây để 22 kg vì bánh, cản va và xi lanh có khối lượng riêng. Cộng lại cả xe khoảng 29–30 kg.

**Kiểm tra:** thân rơi xuống nằm trên sàn (chưa có bánh nên nằm sát đất).

---

## Bước 3. Bánh chủ động và bi đỡ

Dán vào trong body `agv`:

```xml
<!-- bánh Ø150 => r = 0.075, cách nhau 0.36 m => y = ±0.18 -->
<body name="wheel_left" pos="0 0.18 0.075">
  <joint name="wheel_left" type="hinge" axis="0 1 0" damping="0.05"/>
  <geom class="collision" type="cylinder" size="0.075 0.02" zaxis="0 1 0"
        mass="1.2" material="rubber"/>
  <geom class="visual" type="cylinder" size="0.035 0.021" zaxis="0 1 0" material="red"/>
</body>
<body name="wheel_right" pos="0 -0.18 0.075">
  <joint name="wheel_right" type="hinge" axis="0 1 0" damping="0.05"/>
  <geom class="collision" type="cylinder" size="0.075 0.02" zaxis="0 1 0"
        mass="1.2" material="rubber"/>
  <geom class="visual" type="cylinder" size="0.035 0.021" zaxis="0 1 0" material="red"/>
</body>

<!-- bi đỡ Ø40, không ma sát -->
<geom name="caster_front" class="collision" type="sphere" size="0.02"
      pos="0.18 0 0.02" condim="1" priority="1" mass="0.1" material="steel"/>
<geom name="caster_rear"  class="collision" type="sphere" size="0.02"
      pos="-0.18 0 0.02" condim="1" priority="1" mass="0.1" material="steel"/>
```

Sau `</worldbody>` (ngoài body), thêm actuator:

```xml
<actuator>
  <!-- BLDC liền bánh: lệnh = vận tốc góc (rad/s), giới hạn mô-men 3 N·m như mục 3.2 -->
  <velocity name="wheel_left"  joint="wheel_left"  kv="8" ctrlrange="-25 25" forcerange="-3 3"/>
  <velocity name="wheel_right" joint="wheel_right" kv="8" ctrlrange="-25 25" forcerange="-3 3"/>
</actuator>
```

Giải thích:
- Cylinder trong MuJoCo mặc định nằm dọc trục z. `zaxis="0 1 0"` xoay nó nằm ngang theo trục y để thành bánh xe.
- `ctrlrange ±25 rad/s` tương ứng 1.9 m/s, là tốc độ tối đa trong mục 3.2.
- **Bi đỡ phải có `priority="1"`.** Khi hai geom chạm nhau, MuJoCo lấy `condim` lớn hơn trong hai cái. Sàn có `condim=3` nên nếu thiếu `priority`, bi đỡ vẫn bị ma sát và hãm xe lại như phanh: mô-men đã chạm 3 N·m mà xe chỉ bò khoảng 3 mm/s. `priority` bắt MuJoCo dùng thông số của bi đỡ.

**Kiểm tra:** panel phải → Control, kéo cả hai thanh `wheel_left`, `wheel_right` lên +10: xe chạy thẳng. Kéo một thanh +10, thanh kia −10: xe quay tại chỗ.

---

## Bước 4. Khay lật và bản lề

Dán vào body `agv`:

```xml
<!-- bản lề: cách mép phải khay 2 cm => y = -0.26 + 0.02 = -0.24; cao 0.27 m -->
<body name="tray" pos="0 -0.24 0.27">
  <!-- quay quanh +x: góc dương = mép trái nâng lên = khay đổ sang PHẢI; chặn cơ khí 0..40° -->
  <joint name="tray_hinge" type="hinge" axis="1 0 0" range="0 40" damping="0.5"/>
  <geom class="visual" type="cylinder" size="0.012 0.25" zaxis="1 0 0" material="steel"/>

  <!-- mặt khay dày 12 mm, mặt trên cao 0.31 m => trong khung khay z = 0.31 - 0.27 - 0.006 = 0.034 -->
  <geom name="tray_plate" class="collision" type="box" size="0.26 0.26 0.006"
        pos="0 0.24 0.034" mass="1.7" friction="0.5 0.005 0.0001" material="tray_white"/>

  <!-- gờ chắn 3 cm ở trước, sau, trái; mép phải để trống -->
  <geom name="rail_front" class="collision" type="box" size="0.01 0.26 0.015"
        pos="0.25 0.24 0.055" mass="0.25" material="red"/>
  <geom name="rail_rear"  class="collision" type="box" size="0.01 0.26 0.015"
        pos="-0.25 0.24 0.055" mass="0.25" material="red"/>
  <geom name="rail_left"  class="collision" type="box" size="0.24 0.01 0.015"
        pos="0 0.49 0.055" mass="0.3" material="red"/>
</body>
```

- Khung toạ độ của body `tray` đặt đúng tại bản lề, nên toạ độ các geom bên trong tính từ bản lề. Tâm khay nằm cách bản lề 0.24 m về bên trái (`y = 0.24`).
- Ma sát khay 0.5 theo mục 3.3. Góc trượt arctan(0.5) = 26.6° < 40°, nên khi lật kiện tự trượt ra.
- Khay là body con của `agv`. MuJoCo tự bỏ va chạm giữa body cha và body con, nên khay không kẹt vào thân.

**Kiểm tra:** khay nằm ngang trên thân. Chọn khay rồi Ctrl + chuột phải kéo mép trái lên: khay lật quanh mép phải và dừng ở 40°.

---

## Bước 5. Xi lanh khí nén (cơ cấu khép kín)

Phần khó nhất. Theo bảng 7.1 của báo cáo: thân xi lanh quay quanh chốt đáy, cần trượt trong thân, đầu cần nối vào khay. Đây là vòng kín khung → xi lanh → cần → khay → bản lề → khung. MuJoCo chỉ dựng được cây, nên ta dựng nhánh xi lanh–cần rồi "hàn" đầu cần vào khay bằng ràng buộc `<connect>`.

### 5.1 Tính vị trí chốt đáy

Xét trong mặt phẳng y–z:
- Bản lề H = (−0.24, 0.27).
- Chốt đầu cần dưới khay A, cách bản lề 0.16 m: khi khay ngang A₀ = (−0.08, 0.27); khi lật 40° A₁ = H + 0.16·(cos40°, sin40°) = (−0.117, 0.373).
- Cần tìm chốt đáy P trên khung sao cho |A₁ − P| − |A₀ − P| = 0.108 m, tức hành trình 108 mm.

Chạy thử vài điểm sẽ thấy P = (0.03, 0.09) cho L₀ = |A₀ − P| = 0.211 m và hành trình 0.108 m. Hướng xi lanh lúc khay ngang là A₀ − P = (−0.11, 0.18).

### 5.2 XML

Dán vào body `agv`:

```xml
<body name="cyl_barrel" pos="0 0.03 0.09" zaxis="0 -0.11 0.18">
  <joint name="cyl_pivot" type="hinge" axis="1 0 0"/>
  <geom class="visual" type="cylinder" size="0.018 0.065" pos="0 0 0.065" mass="0.8" density="1000" material="steel"/>
  <body name="cyl_rod">
    <joint name="cyl_rod" type="slide" axis="0 0 1" range="0 0.125" damping="280"/>
    <geom class="visual" type="capsule" fromto="0 0 0.10 0 0 0.211" size="0.006"
          mass="0.3" density="1000" material="steel"/>
    <site name="rod_tip" pos="0 0 0.211" size="0.006" group="4"/>
  </body>
</body>
```

Trong body `tray` (bước 4), thêm điểm nối:

```xml
<geom class="visual" type="box" size="0.015 0.01 0.015" pos="0 0.16 0.015" material="steel"/>
<site name="tray_rod_anchor" pos="0 0.16 0" size="0.006" group="4"/>
```

Sau `</worldbody>`:

```xml
<equality>
  <connect name="rod_to_tray" site1="rod_tip" site2="tray_rod_anchor" solref="0.008 1"/>
</equality>

<contact>
  <exclude body1="agv"  body2="cyl_rod"/>
  <exclude body1="tray" body2="cyl_barrel"/>
</contact>
```

Trong `<actuator>`, thêm:

```xml
<!-- xi lanh tác động đơn: lệnh = áp suất (Pa). 0 = xả khí, 6e5 = 6 bar.
     area = π·0.025²/4 = 4.91e-4 m², trễ nạp khí 0.08 s (bảng 7.1) -->
<cylinder name="tray_cylinder" joint="cyl_rod" area="4.91e-4" timeconst="0.08" ctrlrange="0 6e5"/>
```

Giải thích:
- `zaxis="0 -0.11 0.18"` quay trục z của body thẳng về phía A₀, nên cần trượt dọc trục z là đúng phương xi lanh. Không phải tự tính góc euler.
- Tại `cyl_rod = 0`, đầu cần (z = 0.211 = L₀) trùng đúng với `tray_rod_anchor`, nên ràng buộc thoả mãn ngay từ đầu.
- Lực xi lanh = 6·10⁵ × 4.91·10⁻⁴ = 295 N, khớp mục 3.4.
- Hành trình xi lanh ISO là 125 mm, nhưng khay dừng ở 40° nhờ `range` của bản lề, nên cần chỉ ra khoảng 108–110 mm.
- `damping="280"` trên cần đóng vai van tiết lưu: lật mất khoảng 0.4 s, hạ về ngang nhờ trọng lượng mất khoảng 1.1 s (báo cáo: ≈ 0.5 s và 1–1.5 s).
- `solref="0.008 1"` làm ràng buộc cứng hơn mặc định (0.02). Với mặc định, khi khay chạm chặn 40° thì lực 295 N kéo đầu cần lệch khỏi khay tới 1 cm. Không nên để nhỏ hơn 2 × timestep = 0.008.

**Kiểm tra:** Control → kéo `tray_cylinder` lên 600000: khay lật 40°. Kéo về 0: khay từ từ hạ xuống.

---

## Bước 6. Cản va, tiếp điểm sạc, đèn, nút dừng khẩn

Dán vào body `agv`:

```xml
<geom name="bumper_front" class="collision" type="box" size="0.012 0.21 0.03" pos="0.262 0 0.10" mass="0.5" material="red"/>
<geom name="bumper_rear"  class="collision" type="box" size="0.012 0.21 0.03" pos="-0.262 0 0.10" mass="0.5" material="red"/>
<!-- vùng cảm ứng của công tắc hành trình (dùng cho cảm biến touch ở bước 7) -->
<site name="bumper_front" class="sensor_site" type="box" size="0.016 0.212 0.034" pos="0.262 0 0.10" rgba="1 0 0 0.2"/>
<site name="bumper_rear"  class="sensor_site" type="box" size="0.016 0.212 0.034" pos="-0.262 0 0.10" rgba="1 0 0 0.2"/>

<geom class="visual" type="box" size="0.006 0.03 0.012" pos="0.272 0.08 0.05"  material="orange"/>  <!-- tiếp điểm sạc -->
<geom class="visual" type="box" size="0.006 0.03 0.012" pos="0.272 -0.08 0.05" material="orange"/>
<geom class="visual" type="box" size="0.20 0.003 0.008" pos="0 0.222 0.21"  material="green"/>    <!-- dải đèn -->
<geom class="visual" type="box" size="0.20 0.003 0.008" pos="0 -0.222 0.21" material="green"/>
<geom class="visual" type="cylinder" size="0.018 0.01" pos="-0.252 0.15 0.20" zaxis="-1 0 0" material="red"/> <!-- dừng khẩn -->
<geom class="visual" type="box" size="0.02 0.02 0.0125" pos="0.22 -0.24 0.2575"  material="steel"/>  <!-- gối bản lề -->
<geom class="visual" type="box" size="0.02 0.02 0.0125" pos="-0.22 -0.24 0.2575" material="steel"/>
```

---

## Bước 7. Cảm biến

Mỗi cảm biến trong báo cáo được thay bằng một loại cảm biến có sẵn của MuJoCo:

| Báo cáo (bảng 4.1) | SL | MuJoCo | Ghi chú |
|---|---|---|---|
| Camera QR OV9281, (0, 0, 30), góc nhìn 70° | 1 | `<camera>` | Camera MuJoCo nhìn theo −z của chính nó, nên để hướng mặc định là đang nhìn xuống |
| IMU BNO085, (0, 0, 65) | 1 | `accelerometer` + `gyro` + `framequat` | |
| Encoder trong động cơ | 2 | `jointpos` của khớp bánh | |
| ToF 8×8 VL53L5CX, (±267, 0, 140), chúc 5° | 2 | `rangefinder` | 1 tia giữa thay cho 64 vùng |
| ToF VL6180X hụt sàn, (±215, ±190, 26) | 4 | `rangefinder` nhìn xuống | |
| ToF VL53L0X có kiện, gờ trái x = ±130, cao 15 mm | 2 | `rangefinder` gắn trên khay | |
| Công tắc từ trên xi lanh | 2 | `jointpos` của cần | đặt ngưỡng trong code |
| Công tắc khay hạ hết | 1 | `jointpos` của bản lề | góc < 1° là đóng |
| Cảm biến áp 0–10 bar | 1 | `actuatorfrc` | lực = áp × diện tích |
| Công tắc cản va | 2 | `touch` | |

Rangefinder bắn tia theo **trục +z của site**, nên dùng `zaxis` để chỉ hướng. Tia tự bỏ qua các geom của chính body chứa site.

Dán vào body `agv`:

```xml
<camera name="qr_cam" pos="0 0 0.03" fovy="70"/>
<geom class="visual" type="cylinder" size="0.03 0.002" pos="0 0 0.033" rgba="0.9 0.85 0.65 1"/> <!-- đèn LED vòng -->
<site name="imu" class="sensor_site" pos="0 0 0.065"/>
<!-- chúc 5°: tan5° = 0.0875 -->
<site name="tof_front" class="sensor_site" pos="0.267 0 0.14"  zaxis="1 0 -0.0875"/>
<site name="tof_rear"  class="sensor_site" pos="-0.267 0 0.14" zaxis="-1 0 -0.0875"/>
<site name="cliff_fl" class="sensor_site" pos="0.215 0.19 0.026"   zaxis="0 0 -1"/>
<site name="cliff_fr" class="sensor_site" pos="0.215 -0.19 0.026"  zaxis="0 0 -1"/>
<site name="cliff_rl" class="sensor_site" pos="-0.215 0.19 0.026"  zaxis="0 0 -1"/>
<site name="cliff_rr" class="sensor_site" pos="-0.215 -0.19 0.026" zaxis="0 0 -1"/>
```

Dán vào body `tray` (toạ độ tính từ bản lề; gờ trái ở y = 0.49, mặt khay z = 0.04):

```xml
<site name="tof_pkg_1" class="sensor_site" pos="0.13 0.478 0.055"  zaxis="0 -1 0"/>
<site name="tof_pkg_2" class="sensor_site" pos="-0.13 0.478 0.055" zaxis="0 -1 0"/>
```

Sau `</actuator>`:

```xml
<sensor>
  <accelerometer name="imu_acc"  site="imu"/>
  <gyro          name="imu_gyro" site="imu"/>
  <framequat     name="imu_quat" objtype="site" objname="imu"/>
  <jointpos name="enc_left"  joint="wheel_left"/>
  <jointpos name="enc_right" joint="wheel_right"/>
  <rangefinder name="tof_front" site="tof_front"/>
  <rangefinder name="tof_rear"  site="tof_rear"/>
  <rangefinder name="cliff_fl" site="cliff_fl"/>
  <rangefinder name="cliff_fr" site="cliff_fr"/>
  <rangefinder name="cliff_rl" site="cliff_rl"/>
  <rangefinder name="cliff_rr" site="cliff_rr"/>
  <rangefinder name="tof_pkg_1" site="tof_pkg_1"/>
  <rangefinder name="tof_pkg_2" site="tof_pkg_2"/>
  <jointpos name="tray_angle" joint="tray_hinge"/>
  <jointpos name="rod_stroke" joint="cyl_rod"/>
  <actuatorfrc name="cyl_force" actuator="tray_cylinder"/>
  <touch name="bumper_front" site="bumper_front"/>
  <touch name="bumper_rear"  site="bumper_rear"/>
</sensor>
```

**Kiểm tra:** tia rangefinder hiện thành đường vàng trong viewer (bật/tắt ở panel trái → Rendering). Hoặc in số đo:

```bash
python -c "import mujoco as m; M=m.MjModel.from_xml_path('scene.xml'); D=m.MjData(M); m.mj_forward(M,D); [print(M.sensor(i).name, D.sensor(i).data) for i in range(M.nsensor)]"
```

Rangefinder trả −1 khi tia không chạm gì.

---

## Bước 8. Sân thử

`scene.xml` (đã có sẵn) gồm:
- Sàn nâng: mặt trên ở z = 0, lưới 3 × 3 ô 0.8 m, mã QR 80 mm ở tâm mỗi ô.
- Một lỗ thả 0.6 × 0.6 m ở ô (1.6, 0), viền đỏ, bao hứng phía dưới.
- Kiện 0.30 × 0.20 × 0.15 m, 5 kg, ma sát 0.5, đặt trên khay. Cạnh 0.30 nằm dọc x để cả 2 tia "có kiện" đều chạm.
- `<map znear="0.001"/>` trong `<visual>`: camera QR chỉ cách sàn 3 cm, nên phải hạ mặt cắt gần thì mới thấy sàn.

Kiện là một body tự do:

```xml
<body name="parcel" pos="0 0 0.386">
  <freejoint name="parcel"/>
  <geom name="parcel" type="box" size="0.15 0.10 0.075" mass="5" friction="0.5 0.005 0.0001"/>
</body>
```

**Kiểm tra:** `python -m mujoco.viewer --mjcf=scene.xml`, rồi kéo `tray_cylinder` lên 600000: kiện trượt khỏi khay sang phải.

---

## Bước 9. Điều khiển: chạy 1 chu trình

```bash
python demo.py
```

```bash
python demo.py --headless
```

`demo.py` làm theo mục 6.1 của báo cáo:
- **Chạy tới điểm:** bám đoạn thẳng với ω = 4·(ψ_đoạn − atan(1.5·e) − ψ), v = min(1.2, √(2·0.8·d_còn_lại)), gia tốc tối đa 0.8 m/s².
- **Quay tại chỗ:** tối đa 2 rad/s.
- **Đổ hàng:** cấp 6 bar → chờ khay ≥ 39.5° (công tắc từ "đẩy hết") → chờ 0.5 s → kiểm tra cảm biến có kiện → xả khí → chờ khay < 1° (công tắc "khay hạ hết").
- Vi sai: ω_trái = (v − ω·0.18)/0.075, ω_phải = (v + ω·0.18)/0.075.
- Vị trí robot lấy thẳng từ mô phỏng, thay cho phần đọc QR + encoder + IMU, cho code gọn.

Kết quả chạy `--headless`:

```
Co kien tren khay: 0.138 m
-> chay toi (0.80, 0.00)
   dung tai (0.796, -0.000), lech 0.4 cm
-> quay toi 90 do
-> lat khay
   khay toi 40 do sau 0.40 s
   cam bien co kien do 1.04 m -> KHAY TRONG
   khay ve ngang sau 1.13 s
Kien o (1.78, 0.00, -0.88) -> VAO BAO
-> quay toi 180 do
-> chay toi (0.00, 0.00)
   dung tai (0.005, 0.000), lech 0.5 cm
Xong, thoi gian mo phong 13.3 s
```

So với báo cáo:

| Đại lượng | Báo cáo | Model này |
|---|---|---|
| Khối lượng không tải | 30 kg | 29.2 kg |
| ToF trước, đường trống | 1.60 m | 1.61 m |
| Hụt sàn, đứng trên sàn | 26 mm | 26 mm |
| Có kiện, khay trống | không thấy gì | −1 (không chạm) |
| Lật lên 40° | ≈ 0.5 s | 0.40 s |
| Hạ về ngang | 1–1.5 s | 1.13 s |
| Dừng lệch | ≤ 2 cm | 0.4–0.5 cm |

---

## Lỗi hay gặp

| Hiện tượng | Nguyên nhân / cách sửa |
|---|---|
| Xe gần như không chạy dù bánh đã max lực | Bi đỡ bị ma sát vì MuJoCo lấy `condim` lớn hơn của sàn. Thêm `priority="1"` cho bi đỡ (bước 3) |
| Không thấy thân/khay trong viewer | Geom nằm ở group 3–5, viewer mặc định ẩn. Đưa về group 0–2, hoặc bật trong *Group enable* |
| Khay vượt quá 40°, đầu cần tách khỏi khay | Ràng buộc `connect` quá mềm. Giảm `solref` (bước 5) |
| Kiện bay lên khi lật | Lật quá nhanh. Tăng `damping` của `cyl_rod` |
| Camera QR chỉ ra màu xám | `znear` lớn hơn 3 cm nên sàn bị cắt. Thêm `<map znear="0.001"/>` |
| `Error: mass and inertia of moving bodies must be larger than mjMINVAL` | Body có khớp mà mọi geom đều là `visual` (density 0). Cho một geom `mass` riêng |
| Rangefinder luôn ra −1 | `zaxis` chỉ sai hướng, hoặc tia đi qua mép sàn thử (như ToF sau khi robot đứng sát mép) |

---

## Một điểm cần xem lại trong thiết kế

Với camera QR cao 30 mm và góc nhìn 70°, vùng nhìn trên sàn chỉ rộng 2 × 30 × tan35° ≈ **42 mm**, nhỏ hơn mã QR 80 mm. Trong mô phỏng, ảnh từ `qr_cam` toàn màu đen (nằm trọn trong mã). Có ba cách:
- Đặt camera cao hơn, khoảng ≥ 70 mm, nhìn qua một lỗ trên tấm đáy.
- Dùng ống kính góc rộng hơn.
- Dùng mã nhỏ hơn, khoảng 30–35 mm.
