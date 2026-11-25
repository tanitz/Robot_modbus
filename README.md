# Robot_mitsu - Mitsubishi robot cell (FX5U + Simple Motion), ROS 2 Humble

## Layout

| Path | What it is |
|---|---|
| `src/robot_mitsu_core/` | **The control system in use** (C++ core + web UI). Docs: `src/robot_mitsu_core/docs/` - start with `HANDOVER_TH.md` (Thai) and `BUILD.md`. |
| `src/robot_mitsu_plcsim/` | PLC simulator of `plc/plc_v3_4.st` behind Modbus TCP (tests, SIM mode). |
| `src/robot_mitsu_description/` | Robot URDF and meshes. |
| `src/robot_mitsu_moveit_config/` | MoveIt 2 configuration (also the old system's launch). |
| `src/upstream_deps.repos` | Upstream packages cloned separately (vcs import). |
| `plc/` | The FX5U ladder in use: `plc_v3_4.st`, the GX Works3 label lists and the on-machine test checklist. |
| `gui/` | The OLD PyQt GUI - kept only as the fallback (HANDOVER_TH.md section 9). |
| `programs/`, `variable/` | **Live data** of the cell (robot programs, points, variables). The core reads and writes them here (`paths.data_dir = ~/Robot_mitsu`) - do not move. |

Not in git: `build/`, `install/`, `log/` (colcon), `logs/` (runtime event / audit logs).
`install/` holds the built description + moveit_config that the new system sources - do not delete it.

## ติดตั้ง (Install)

ต้องมี: Ubuntu 22.04, ROS 2 Humble, MoveIt 2, colcon, g++ 11 และ Firefox หรือ Chromium (ไม่ต้องใช้ node/npm)
RAM: ตอน build ไฟล์ฝั่ง server ใช้ประมาณ 1.5 GB ต่อไฟล์ จึงต้องจำกัดงานพร้อมกันตามคำสั่งข้างล่าง

```bash
# 0) แพ็กเกจของระบบ
sudo apt install ros-humble-desktop ros-humble-moveit ros-humble-pick-ik \
                 python3-colcon-common-extensions libboost-all-dev libssl-dev

# 1) โค้ด
cd ~ && git clone https://github.com/tanitz/Robot_modbus.git Robot_mitsu
cd ~/Robot_mitsu
source /opt/ros/humble/setup.bash

# 2) build รุ่นหุ่นยนต์ + MoveIt config ลง ~/Robot_mitsu/install
colcon build --packages-select robot_mitsu_description robot_mitsu_moveit_config

# 3) build ระบบใหม่ (core + simulator) ลง ~/robot_mitsu_core_ws  (ประมาณ 15-20 นาที)
source ~/Robot_mitsu/install/setup.bash
B=~/robot_mitsu_core_ws
MAKEFLAGS=-j2 colcon --log-base $B/log build \
  --packages-select robot_mitsu_core robot_mitsu_plcsim \
  --build-base $B/build --install-base $B/install \
  --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
rm -rf $B/build                                   # คืนดิสก์ (install ใช้งานได้ต่อ)

# 4) ไฟล์ตั้งค่า + ผู้ใช้
source $B/install/setup.bash
mkdir -p ~/.config/robot_mitsu_core
cp -n src/robot_mitsu_core/config/core.example.json ~/.config/robot_mitsu_core/core.json
ros2 run robot_mitsu_core robot_mitsu_passwd add eng1 --role engineer   # ตั้งรหัสผ่านเอง
```

- IP ของ PLC อยู่ใน `~/.config/robot_mitsu_core/core.json` (`plc.ip`, ค่าใช้งาน `192.168.3.250`) และแก้ได้จากหน้า Connection ในเว็บ
- PLC ต้องรัน ladder `plc/plc_v3_4.st`; รายการทดสอบหน้าเครื่องอยู่ใน `plc/plc_v3_4_checklist.md`
- แก้ไฟล์หน้าเว็บ (`src/robot_mitsu_core/web/`) แล้ว ต้องรันขั้นที่ 3 ใหม่ หรือคัดลอก `web/` ไปทับ
  `~/robot_mitsu_core_ws/install/robot_mitsu_core/share/robot_mitsu_core/web/`
- build แบบมีชุดทดสอบ (สำหรับพัฒนา): `src/robot_mitsu_core/docs/BUILD.md`

## รันโปรแกรม (Run)

ทุก terminal ใหม่ต้อง source ตามลำดับนี้:

```bash
source /opt/ros/humble/setup.bash
source ~/Robot_mitsu/install/setup.bash
source ~/robot_mitsu_core_ws/install/setup.bash
```

**วิธีปกติ (ใช้บนเครื่องหุ่นยนต์):** รันสคริปต์เดียว เปิดทั้ง core, move_group และหน้าจอ kiosk

```bash
~/Robot_mitsu/src/robot_mitsu_core/deploy/start_robot_mitsu_core.sh          # PLC จริง
RMC_SIM=true ~/Robot_mitsu/src/robot_mitsu_core/deploy/start_robot_mitsu_core.sh   # simulator ไม่แตะ PLC
```

- ให้เปิดเองตอน login: คัดลอก `src/robot_mitsu_core/deploy/robot_mitsu_core.desktop` ไปที่ `~/.config/autostart/`
- สคริปต์จะไม่ยอมเริ่ม ถ้า GUI เก่าหรือ core อีกตัวกำลังรันอยู่ (ห้ามมีสองระบบคุม PLC พร้อมกัน)
- **หยุด:** กด Ctrl-C **หนึ่งครั้ง** ในหน้าต่าง terminal `robot_mitsu_core` แล้วรอจนจบ (ไม่เกิน ~20 วินาที) core จะส่ง STOP ให้ PLC ก่อนปิด

**รันทีละส่วน (debug):**

```bash
ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=false config:=$HOME/.config/robot_mitsu_core/core.json
ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=true              # simulator
ros2 run robot_mitsu_core robot_mitsu_ui --kiosk --wait 120                    # หน้าจอเต็มจอ (อีก terminal)
```

**เปิดหน้าเว็บ:**
- บนเครื่องหุ่นยนต์: http://127.0.0.1:8080 (หน้าจอ kiosk เปิดให้เอง)
- จากเครื่องอื่นในวงเดียวกัน: ตั้ง `server.listen_address` เป็น `0.0.0.0` และเปิด `server.tls` ใน core.json
  แล้วเปิด `https://<IP ของเครื่อง>:8080` และ login ด้วยบัญชีที่สร้างในขั้นที่ 4
- หน้าจอปรับขนาดตามจอเองในสัดส่วนของจอ 10.1" (1280x800); ตั้งค่าได้ที่ F8 Settings

**ถอยกลับไป GUI เก่า:** หยุดระบบใหม่ก่อน แล้วทำตาม `src/robot_mitsu_core/docs/HANDOVER_TH.md` หัวข้อ 9

## เอกสารเพิ่มเติม

| ไฟล์ | เนื้อหา |
|---|---|
| `src/robot_mitsu_core/docs/HANDOVER_TH.md` | คู่มือส่งมอบภาษาไทย: ติดตั้ง ผู้ใช้ ตั้งค่า เริ่ม/หยุด สลับระบบ log สำรองข้อมูล |
| `src/robot_mitsu_core/docs/BUILD.md` | build และรันชุดทดสอบ |
| `src/robot_mitsu_core/docs/WEB.md` | หน้าเว็บ |
| `src/robot_mitsu_core/docs/API.md` | WebSocket / HTTP API |
| `src/robot_mitsu_core/docs/ARCHITECTURE.md` | โครงสร้างระบบ |
