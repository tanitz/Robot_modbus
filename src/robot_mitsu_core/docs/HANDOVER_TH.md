# robot_mitsu_core — เอกสารส่งมอบ (สำหรับผู้ใช้และผู้ติดตั้ง)

วันที่ 2026-11-20 ชื่อไฟล์ คำสั่ง และชื่อค่าต่าง ๆ เป็นภาษาอังกฤษตามที่ใช้จริง

**สรุปสถานะในบรรทัดเดียว:** ระบบใหม่ build ได้ (ไม่มี warning) ผ่านชุดทดสอบ 1097 รายการ และผ่านการทดสอบทั้งระบบ 26 รายการกับ **simulator**
ยัง **ไม่เคยต่อกับ PLC จริง** และ `plc_v3_4.st` ยัง **ไม่เคย compile** ใน GX Works3
ก่อนใช้งานจริงต้องทำแผนทดสอบใน `~/Robot_mitsu/plc/plc_v3_4_checklist.md` ให้ครบ

> **สถานะจริงของเครื่องนี้ ณ วันที่เขียน (2026-11-20) — อ่านก่อน**
> - PLC ยังรัน ladder **เดิม** (`plc.st`) ส่วน GUI เดิมใน `gui/` เป็นฉบับที่ **ถูกแก้แล้ว** (7 ไฟล์ ราว +2000 / −390 บรรทัดเทียบกับ commit เดียวที่มีใน git) ไม่ใช่ฉบับดั้งเดิม
> - GUI ฉบับแก้นี้ **เปิดเองตอน login** (autostart) และ **ต่อกับ PLC จริงทันที** คู่ "GUI ฉบับแก้ + ladder เดิม" ทดสอบกับ simulator เท่านั้น **ยังไม่เคยทดสอบบนเครื่องจริงอย่างเป็นระบบ**
> - การแก้ `gui/PLC.py` รอบสุดท้าย (รอ `D212.D` ก่อน arm CT) ทำหลังจาก GUI ที่รันอยู่ถูกเปิด จึงจะถูกใช้กับ PLC จริง **ครั้งแรกตอน login ครั้งถัดไป**
> - ต้องการ GUI ฉบับดั้งเดิมกลับมา: `cd ~/Robot_mitsu && git stash push gui/` (หรือ `git checkout -- gui/` ถ้าไม่ต้องการเก็บฉบับแก้)
> - งานทั้งหมด **ยังไม่ได้ commit**: `gui/` (แก้), `plc.st`, `plc_v3_4.st`, `src/robot_mitsu_core`, `src/robot_mitsu_plcsim` (ไม่อยู่ใน git) ควรสำรองหรือ commit ก่อนทดสอบ

สารบัญ: 1 ระบบใหม่คืออะไร · 2 สิ่งที่ต้องมี · 3 ติดตั้งบน PC ของเซลล์ · 4 ผู้ใช้และรหัสผ่าน · 5 การตั้งค่า ·
6 เริ่มและหยุด · 7 สลับจากระบบเดิม · 8 ห้ามรันพร้อมกัน · 9 ถอยกลับไป GUI เดิม · 10 Log · 11 สำรองและกู้คืน ·
12 ความปลอดภัยของเครือข่าย · 13 สิ่งที่ต่างจาก GUI เดิม · 14 เรื่องที่ผู้ใช้ต้องตัดสินใจ · 15 ข้อจำกัดและสิ่งที่ยังไม่ได้ยืนยัน · 16 ไฟล์ที่เกี่ยวข้อง

---

## 1. ระบบใหม่คืออะไร และเกี่ยวกับ GUI เดิมอย่างไร

| | ระบบเดิม | ระบบใหม่ |
|---|---|---|
| โปรแกรม | `gui/gui_main_v1.py` (PyQt) + `robot_mitsu.launch.py` | `robot_mitsu_core` (C++ ไม่มีหน้าจอ) + หน้าเว็บในเบราว์เซอร์ |
| คุยกับ PLC | จากตัว GUI | จาก core เท่านั้น หน้าเว็บคุยกับ core ผ่าน HTTP / WebSocket |
| MoveIt | วางแผนและ replay | ใช้เป็นบริการวางแผนอย่างเดียว (`move_group` ไม่มี controller) |
| ladder | `plc.st` หรือ `plc_v3_4.st` | **ต้องเป็น `plc_v3_4.st`** (กับ `plc.st` เดิม core จะอยู่ในโหมดดูอย่างเดียว MONITOR_ONLY) |
| ข้อมูลงาน | `~/Robot_mitsu/programs`, `~/Robot_mitsu/variable` | **โฟลเดอร์เดียวกัน** ไฟล์รูปแบบเดียวกัน |

- GUI เดิม **ยังอยู่ครบและเป็นทางถอยกลับ** ไม่มีไฟล์ใดของระบบเดิมถูกลบ
  แต่ไฟล์ใน `gui/` **ถูกแก้** ในงานนี้ (หยุดอย่างปลอดภัยเมื่อปิด/หลุด, heartbeat, ตรวจ limit, ตรวจไฟล์, pause แบบมีสถานะ, code 8, รอ `D212.D` ก่อน arm CT) ดูกรอบ "สถานะจริงของเครื่องนี้" ด้านบน
- สองระบบใช้ PLC ตัวเดียวกันและไฟล์ข้อมูลชุดเดียวกัน จึง **ห้ามเปิดพร้อมกัน** (หัวข้อ 8)
- มี simulator ของ PLC (`robot_mitsu_plcsim`) สำหรับลองระบบใหม่โดยไม่ต่อเครื่องจริง (`sim:=true`)

## 2. สิ่งที่ต้องมี

- Ubuntu 22.04, ROS 2 Humble, MoveIt 2 (ที่เครื่องนี้มีอยู่แล้ว), g++ 11, colcon
- workspace เดิม `~/Robot_mitsu` ที่ build แล้ว (`~/Robot_mitsu/install` มีแพ็กเกจ `robot_mitsu_description` และ `robot_mitsu_moveit_config` ซึ่งระบบใหม่ยังใช้)
- เบราว์เซอร์: Firefox (snap) หรือ Chromium ไม่ต้องใช้ node / npm
- RAM: ระหว่าง build ไฟล์ของ server (Boost.Beast) ใช้หน่วยความจำมาก: วัดได้ ~1.5 GB ต่อไฟล์ในสูตรติดตั้ง (หัวข้อ 3) และ ~3.3 GB ต่อไฟล์ใน build แบบพัฒนาที่มีชุดทดสอบ จึงต้องจำกัดจำนวนงานพร้อมกัน
- ดิสก์: สูตรติดตั้งใช้ไม่ถึง 100 MB (ตัวเลขที่วัดได้อยู่ในหัวข้อ 3.3); build แบบพัฒนาที่มีชุดทดสอบใช้ ~4.2 GB

## 3. ติดตั้งบน PC ของเซลล์

### 3.1 กติกา

- **ห้าม** build ลง `~/Robot_mitsu/build`, `install`, `log` (เป็นของระบบเดิม)
- **ห้าม** ใช้ `/tmp` เป็นที่ติดตั้ง (ถูกล้างเมื่อ reboot)
- ใช้ที่ติดตั้งถาวร: `~/robot_mitsu_core_ws/{build,install,log}`

### 3.2 คำสั่ง (ลองแล้วบน PC เครื่องนี้ ดูผลใน 3.3)

```bash
# 1) เตรียม environment — ลำดับนี้เท่านั้น
source /opt/ros/humble/setup.bash
source ~/Robot_mitsu/install/setup.bash        # robot_mitsu_description + robot_mitsu_moveit_config (ของเดิม)

# 2) build: งานพร้อมกันไม่เกิน 2 และทีละแพ็กเกจ
#    เหตุผล: ไฟล์ของ server (Boost.Beast) ใช้ RAM 1.5-3.3 GB ต่อไฟล์ ถ้าไม่จำกัด colcon จะรัน -j เท่าจำนวน core
#    (12 งานพร้อมกันบนเครื่องนี้) แล้วหน่วยความจำหมดกลางทาง
cd ~/Robot_mitsu
B=~/robot_mitsu_core_ws
MAKEFLAGS=-j2 colcon --log-base $B/log build \
  --packages-select robot_mitsu_core robot_mitsu_plcsim \
  --build-base $B/build --install-base $B/install \
  --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

# 3) ตรวจ
source $B/install/setup.bash
ros2 pkg executables robot_mitsu_core          # ต้องเห็น robot_mitsu_core, robot_mitsu_passwd, robot_mitsu_ui

# 4) ลบ build tree เพื่อคืนดิสก์ (install ใช้งานได้ต่อโดยไม่ต้องมี build)
rm -rf $B/build
```

- `-DBUILD_TESTING=OFF`: ไม่ build ชุดทดสอบ (ประหยัดเวลาและดิสก์มาก ชุดทดสอบรันแล้วบน PC พัฒนา)
- `--log-base` ต้องอยู่ **ก่อน** คำว่า `build`
- คำเตือนของ colcon ว่า `robot_mitsu_description` / `robot_mitsu_moveit_config` "haven't been built ... used from /home/it/Robot_mitsu/install" เป็นเรื่องปกติ
- หลังแก้ไฟล์ของระบบใหม่ (รวมไฟล์หน้าเว็บใน `web/`) ต้องรันขั้นที่ 2 ใหม่ หน้าเว็บที่เปิดค้างอยู่จะขึ้น "The UI was updated - reload"

**ลำดับ `source` ทุกครั้งที่จะรันระบบใหม่** (terminal ใหม่ทุกอัน):

```bash
source /opt/ros/humble/setup.bash
source ~/Robot_mitsu/install/setup.bash
source ~/robot_mitsu_core_ws/install/setup.bash
```

### 3.3 ผลการลองสูตรนี้ (PC เครื่องนี้: 12 core, RAM 15 GB)

ลองสูตรข้างบนทั้งหมดหนึ่งครั้ง ลงที่ติดตั้งชั่วคราว (`~/.cache/robot_mitsu_work/w4/final/install_try`) แล้วลบทิ้ง:

| รายการ | ที่วัดได้ |
|---|---|
| เวลา build (`MAKEFLAGS=-j2`, `--parallel-workers 1`, Release, ไม่มีชุดทดสอบ) | **3 นาที 37 วินาที** |
| RAM สูงสุดของ compiler หนึ่งตัว | 1.47 GB |
| RAM สูงสุดรวมของ compiler / linker ที่รันพร้อมกัน (สุ่มวัดทุก 2 วินาที) | 2.3 GB |
| ดิสก์: `build` / `install` / `log` | 61 MB / 28 MB / < 1 MB (รวม ~89 MB; หลังลบ `build` เหลือ 28 MB) |
| ผล | `robot_mitsu_core`, `robot_mitsu_passwd`, `robot_mitsu_ui`, `robot_mitsu_webdev`, `robot_mitsu_plcsim` ครบ |
| ทดลองใช้งาน install นี้ (โหมด simulator ผ่านสคริปต์ใน `deploy/`) | เริ่มและหยุดได้; ผ่านการทดสอบทั้งระบบ 23 จาก 23 รายการ (15 รายการเดิม + 8 รายการใหม่ที่ไม่ต้องเริ่มระบบแบบพิเศษ) |

เทียบกัน: build แบบพัฒนาที่มีชุดทดสอบ (`-j3`) ใช้ ~15 นาที, RAM สูงสุด 3.3 GB ต่อ compiler, ดิสก์ 3.5 GB + 0.73 GB
PC ของเซลล์ที่ช้ากว่าหรือ RAM น้อยกว่าจะใช้เวลานานกว่านี้ ถ้า RAM น้อยกว่า 8 GB ให้ใช้ `MAKEFLAGS=-j1`
ชุดทดสอบและการทดสอบทั้งระบบส่วนใหญ่รันกับ build แบบพัฒนา (ไม่ใช่ Release) ดูหัวข้อ 15

## 4. ผู้ใช้และรหัสผ่าน

บทบาทมี 3 ระดับ: `viewer` (ดูอย่างเดียว กด STOP ได้) < `operator` (ควบคุมโรบอท รันโปรแกรม) < `engineer` (แก้โปรแกรม จุด การตั้งค่า ผู้ใช้ และยึด control จากคนอื่นได้)

```bash
ros2 run robot_mitsu_core robot_mitsu_passwd add eng1 --role engineer     # ถามรหัสผ่าน 2 ครั้ง (8–128 ตัวอักษร)
ros2 run robot_mitsu_core robot_mitsu_passwd list
ros2 run robot_mitsu_core robot_mitsu_passwd passwd eng1                  # เปลี่ยนรหัสผ่าน
ros2 run robot_mitsu_core robot_mitsu_passwd role op1 operator
ros2 run robot_mitsu_core robot_mitsu_passwd disable op1                  # enable / remove ก็มี
```

- ไฟล์ผู้ใช้: `~/.config/robot_mitsu_core/users.json` (สิทธิ์ 0600 เก็บเฉพาะ hash ของรหัสผ่าน)
- เปลี่ยนที่เก็บได้ 3 ทาง ลำดับความสำคัญจากมากไปน้อย: `--file <path>` ของเครื่องมือ / `server.users_file` ใน core.json → ตัวแปร `$ROBOT_MITSU_USERS` → ค่าเริ่มต้นข้างบน
  core และเครื่องมือใช้กติกาเดียวกัน ถ้าตั้ง `$ROBOT_MITSU_USERS` ต้องตั้งให้ทั้ง core และ terminal ที่รัน `robot_mitsu_passwd`
- engineer เปลี่ยนผู้ใช้จากหน้า Users ในหน้าเว็บได้ด้วย
- รหัสผ่านผิดหลายครั้ง: ล็อกเฉพาะคู่ (ชื่อผู้ใช้ + เครื่องที่พิมพ์ผิด) เครื่องอื่นที่ใส่รหัสถูกยังเข้าได้ การ login จากวงเดียวกันจะช้าลง (สูงสุด ~4 วินาที)

**สำคัญ — บนหน้าจอของเครื่องเอง (panel):** เบราว์เซอร์ที่เปิดจากเครื่องเดียวกับ core (127.0.0.1) ได้บทบาท `server.local_role` **โดยไม่ต้อง login** (ค่าเริ่มต้น `operator`)
ดังนั้นบน panel **บทบาทต่ำสุดคือ `local_role`**: คนที่ login เป็น viewer แล้ว logout จะกลับเป็น operator
ถ้าต้องการให้ผู้ใช้บน panel ต้อง login ก่อนสั่งงาน ให้ตั้ง `"local_role": "viewer"` (หรือ `"none"`) ใน core.json
การ login ผิดบน panel ไม่ถูกล็อก แต่ถูกหน่วง (สูงสุด 1 วินาทีต่อครั้ง)

## 5. การตั้งค่า (core.json)

ไฟล์ตัวอย่างพร้อมคำอธิบายทุกค่า: `src/robot_mitsu_core/config/core.example.json`
แนะนำให้เก็บไฟล์จริงที่ `~/.config/robot_mitsu_core/core.json` (สคริปต์เริ่มระบบในหัวข้อ 7 ใช้ที่นี้) ใส่เฉพาะค่าที่ต่างจากค่าเริ่มต้น
ชื่อค่าที่ไม่รู้จักหรือชนิดผิด = core ไม่เริ่มและบอกชื่อค่านั้น

| ค่า | ค่าเริ่มต้น | ความหมาย |
|---|---|---|
| `plc.ip`, `plc.port`, `plc.unit_id` | `192.168.3.250`, 502, 1 | ที่อยู่ของ FX5U (ใช้ IP ไม่ใช้ชื่อเครื่อง) |
| `plc.auto_connect` | false | เชื่อมต่อ PLC เองตอนเริ่ม |
| `plc.servo_max_dps` | 33.333 | ความเร็วอ้างอิง 100 % ของ CT (องศา/วินาที) ช่วง **1..100** เหมือน "CT max spd" ของ GUI เดิม |
| `plc.scan_frozen_ms` | 300 | ถ้าตัวนับ scan `D220` ไม่เปลี่ยนนานเท่านี้ทั้งที่ PLC ยังตอบ → FAULT `plc_frozen` (0 = ปิดการตรวจ ใช้เฉพาะเมื่อ ladder ไม่มี D220) |
| `plc.lost_after_ms` | 300 | ไม่ได้สถานะจาก PLC นานเท่านี้ → FAULT `plc_lost` |
| `sim.enabled` | false | ใช้ simulator แทน PLC จริง **ตัวตัดสินจริงคือ argument `sim:=` ของ launch** (`sim:=false` บังคับโหมด REAL เสมอ) |
| `server.listen_address`, `server.port` | `127.0.0.1`, 8080 | ที่ที่หน้าเว็บเปิดได้ ค่าเริ่มต้น = เฉพาะเครื่องนี้ ถ้าตั้งเป็น IP อื่น **ต้อง** มีผู้ใช้อย่างน้อยหนึ่งคนและเปิด TLS |
| `server.tls`, `server.tls_cert`, `server.tls_key` | false | เปิด HTTPS (ไฟล์ PEM) จำเป็นเมื่อเปิดหน้าเว็บจากเครื่องอื่น |
| `server.local_role` | `operator` | บทบาทของเบราว์เซอร์บนเครื่องเดียวกันที่ไม่ได้ login (หัวข้อ 4) |
| `server.audit_keep_days` | 90 | จำนวนวันที่เก็บไฟล์ audit และ events |
| `paths.data_dir` | `~/Robot_mitsu` | ที่เก็บ `programs/`, `variable/`, `logs/`, `motion_logs/`, `settings.json` |
| `app.on_control_lost` | `continue` | เมื่อเบราว์เซอร์ที่ถือ control หลุด: `continue` โปรแกรม / Go to วิ่งต่อ, `pause` โปรแกรมหยุดพักและ Go to ถูกหยุด, `stop` หยุดทุกอย่าง (jog หยุดเสมอ) |
| `motion.cart_speed_mms_max` | 250 | เพดานความเร็วปลายเครื่องมือของ Cartesian jog และ Go to แบบเส้นตรง |
| `motion.motion_log_keep` | 100 | จำนวน motion log ที่เก็บ |
| `motion.motion_log_max_mb` | 500 | ขนาดรวมสูงสุดของ motion log (ลบของเก่าสุดก่อน) |
| `motion.motion_log_max_minutes` | 120 | การบันทึกหนึ่งครั้งหยุดและบันทึกเองเมื่อครบเวลานี้ |

**ข้อควรรู้เรื่อง `settings.json`:** หน้า Connection ของหน้าเว็บบันทึกค่าลง `<data_dir>/settings.json`
(ที่อยู่ PLC, auto connect, `servo_max_dps`, ความเร็วเริ่มต้น) และไฟล์นี้ **ชนะ core.json**
ลำดับ: ค่าในโปรแกรม < core.json < `settings.json` < command line
ผลคือ แก้ `plc.ip` ใน core.json แล้ว **ไม่มีผล** ถ้า `settings.json` มีค่าอยู่ ต้องแก้ที่หน้า Connection หรือลบ `settings.json` (ขณะ core ปิด)
ตอนเริ่ม core พิมพ์ `robot_mitsu_core: PLC <ip>:<port> unit <n> (from ...)` บอกว่าใช้ค่าจากไหน และหน้าเว็บขึ้นแถบแจ้งเมื่อ `settings.json` ทับค่าของ core.json
`settings.json` ที่มี `servo_max_dps` เกิน 100 จะถูกปฏิเสธทั้งไฟล์ตอนเริ่ม (เก็บสำเนาเป็น `.corrupt-<n>` แล้วใช้ค่าจาก core.json)

## 6. เริ่มและหยุด

```bash
# เริ่ม (PLC จริง)
# ครั้งแรก: สร้างไฟล์ config ก่อน (launch จะไม่เริ่มถ้าไฟล์ไม่มี)
mkdir -p ~/.config/robot_mitsu_core
[ -f ~/.config/robot_mitsu_core/core.json ] || cp ~/Robot_mitsu/src/robot_mitsu_core/config/core.example.json ~/.config/robot_mitsu_core/core.json
ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=false config:=$HOME/.config/robot_mitsu_core/core.json
# เริ่ม (simulator — ไม่แตะ PLC จริง)
ros2 launch robot_mitsu_core robot_mitsu_core.launch.py sim:=true
```

- `sim:=true|false` (ค่าเริ่มต้น false), `config:=<path>`, `ros_domain_id:=<n>` (ค่าเริ่มต้น **42**), `use_rviz:=true` (เฉพาะตอน debug), `sim_port:=1502`
- launch ตั้ง `ROS_DOMAIN_ID` ของทุก node เองตาม `ros_domain_id` **ค่า `ROS_DOMAIN_ID` ใน shell ไม่มีผล** ระบบเดิมอยู่ domain 0 ระบบใหม่อยู่ 42 จึงไม่ปนกัน
  ถ้าจะดู topic จาก terminal: `ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 ros2 topic list`
- launch ตั้ง `ROS_LOCALHOST_ONLY=1` ให้ทุก node (ไม่รับข้อมูล ROS จากเครื่องอื่น)

**เปิดหน้าจอ:**

```bash
ros2 run robot_mitsu_core robot_mitsu_ui --kiosk --mm 5.9 --wait 120    # จอ 10.1" 1280x800 เต็มจอ
ros2 run robot_mitsu_core robot_mitsu_ui                                # หน้าต่างปกติบนจอ desktop
```

- `--mm 5.9` = จำนวน pixel ต่อมิลลิเมตรของจอ 10.1" 1280x800 ทำให้ปุ่มมีขนาดจริงตามที่ออกแบบ (ปุ่มกดค้าง ≥ 12 mm, STOP ≥ 15 mm)
  จออื่นใช้ค่าอื่นได้ หรือไม่ใส่ก็ได้ หน้าเว็บจัดวางเองตามขนาดหน้าต่าง
- `--wait 120` รอ core ได้ถึง 120 วินาที (ตอนเปิดเครื่อง move_group ใช้เวลาเริ่ม)
- ตัวเปิดลอง `https://` ก่อนเสมอ แล้วจึง `http://` ถ้า core เปิด TLS ให้ใส่ `--tls` (ใช้ https อย่างเดียว)
- **ปุ่ม jog อยู่ขอบไหน:** หน้า Settings ของอุปกรณ์ (รูปเฟือง) → "jog side: right / left" (ค่าเริ่มต้น right) เก็บในเบราว์เซอร์เครื่องนั้น
  ค่าอื่นในหน้าเดียวกัน: frame cap ของภาพ 3D (15 / 20 / 30) และ antialiasing; ค่า panel (`--mm 5.9`) ใช้ 15 fps ไม่มี antialiasing
- **profile ของ Firefox แบบ kiosk:** Firefox ที่เป็น snap ใช้ `~/snap/firefox/common/robot_mitsu_ui` (snap อ่านโฟลเดอร์ซ่อนใน home ไม่ได้)
  Firefox แบบอื่นใช้ `~/.local/state/robot_mitsu_ui/firefox` และ Chromium ใช้ `~/.local/state/robot_mitsu_ui`
  เป็น profile แยกจากเบราว์เซอร์ที่ผู้ใช้เปิดเอง ลบโฟลเดอร์นี้ได้ถ้าต้องการเริ่มใหม่

**หยุด:** กด **Ctrl-C หนึ่งครั้ง** ใน terminal ของ launch แล้วรอจนจบ (ไม่เกิน ~20 วินาที)
core ส่ง STOP ให้ PLC แล้วปิดการเชื่อมต่อ จากนั้นตรวจ:

```bash
pgrep -af "robot_mitsu_core|robot_mitsu_plcsim|move_group|robot_state_publisher"     # ต้องไม่มีอะไรออกมา
```

ข้อความที่ดูเหมือนผิดปกติแต่ไม่ใช่: `move_group` แจ้ง "No 3D sensor plugin(s) defined" ตอนเริ่ม และ `move_group` segfault ตอนปิด (ข้อบกพร่องของ MoveIt 2.5.9 เกิดหลัง core ปิดแล้ว)

## 7. สลับจากระบบเดิมไประบบใหม่ (SWITCH-OVER)

**ระบบเดิมเริ่มเองทุกครั้งที่ login:** `~/.config/autostart/robot_startup.desktop` → `~/start_robot.sh`
(เปิด `robot_mitsu.launch.py` และ `gui_main_v1.py`) เอกสารนี้และผู้จัดทำ **ไม่ได้แก้ไฟล์สองไฟล์นั้น** ผู้ใช้เป็นคนสลับเอง:

1. **ปิด autostart ของระบบเดิม** (เลือกวิธีเดียว)
   - แก้บรรทัดใน `~/.config/autostart/robot_startup.desktop` จาก `X-GNOME-Autostart-enabled=true` เป็น `false` หรือ
   - เปิดโปรแกรม "Startup Applications" แล้วเอาเครื่องหมายถูกหน้า "Robot Auto Start" ออก
   - หมายเหตุ: ใน `~/.config/autostart/` มี **สองไฟล์** ที่ใช้ชื่อ "Robot Auto Start" และคำสั่งเดียวกัน คือ `robot_startup.desktop` (เปิดอยู่) และ `bash.desktop` (ปิดอยู่ ณ วันที่เขียน) ต้องปิด **ทั้งสอง** ตรวจด้วย `grep -H Autostart-enabled ~/.config/autostart/*.desktop`
2. logout / reboot แล้วตรวจว่าไม่มีอะไรขึ้นเอง: `pgrep -af "gui_main|robot_mitsu.launch|ros2_control_node"` ต้องว่าง
3. ลองระบบใหม่ด้วยมือก่อน: `~/Robot_mitsu/src/robot_mitsu_core/deploy/start_robot_mitsu_core.sh`
   (Ctrl-C เพื่อหยุด) สคริปต์นี้ **ไม่ยอมเริ่ม** ถ้าเห็นระบบเดิมหรือ core อีกตัวรันอยู่
4. เมื่อพร้อมให้ระบบใหม่ขึ้นเอง:

   ```bash
   cp ~/Robot_mitsu/src/robot_mitsu_core/deploy/robot_mitsu_core.desktop ~/.config/autostart/
   # แล้วแก้ในสำเนา: X-GNOME-Autostart-enabled=true
   ```

5. reboot แล้วตรวจข้อ N24 ของ checklist: ระบบใหม่ขึ้น หน้า kiosk ขึ้น **ระบบเดิมไม่ขึ้น**

ไฟล์ที่เตรียมไว้ (อยู่ใน source เท่านั้น **ยังไม่ได้ติดตั้ง** ไม่มีอะไรเรียกใช้จนกว่าจะทำข้อ 4):

| ไฟล์ | หน้าที่ |
|---|---|
| `src/robot_mitsu_core/deploy/start_robot_mitsu_core.sh` | ตรวจว่าไม่มีระบบอื่นรัน → `source` ตามลำดับ → เริ่ม launch → เปิด UI แบบ kiosk → เมื่อได้ Ctrl-C / SIGINT / SIGTERM / ปิด terminal จะส่ง SIGINT ให้ launch และรอจนทุกอย่างปิด ลบ ROS log ที่เก่ากว่า 14 วัน |
| `src/robot_mitsu_core/deploy/robot_mitsu_core.desktop` | รายการ autostart เปิด terminal ที่รันสคริปต์ข้างบน (เห็น log และกด Ctrl-C ได้) ในไฟล์ตั้ง `X-GNOME-Autostart-enabled=false` ไว้ |

ค่าที่ปรับได้ของสคริปต์ (ตัวแปร environment): `RMC_WS` (ที่ติดตั้ง ค่าเริ่มต้น `~/robot_mitsu_core_ws`), `RMC_CONFIG` (`~/.config/robot_mitsu_core/core.json`), `RMC_SIM` (false), `RMC_DOMAIN` (42), `RMC_UI` (`kiosk` | `window` | `none`), `RMC_MM` (5.9)
สำหรับลองกับ simulator ขณะที่ GUI เดิมยังเปิดอยู่: `RMC_SIM=true RMC_SIM_BESIDE_OLD=1` พร้อม config ที่มี `paths.data_dir` ของตัวเอง (ในโหมด PLC จริงสคริปต์ปฏิเสธเสมอเมื่อเห็นระบบเดิม)

**หมายเหตุของวันที่ 2026-11-20:** ระหว่างการทดสอบรอบนี้ `gui_main_v1.py` ของระบบเดิม **กำลังรันอยู่บน PC เครื่องนี้** (ขึ้นจาก autostart) และ `eno1` (192.168.3.9) เชื่อมต่ออยู่
การทดสอบระบบใหม่ทั้งหมดจึงทำกับ simulator ใน ROS domain 47 และโฟลเดอร์ข้อมูลสำเนา ไม่ได้แตะ PLC และไม่ได้แตะ GUI เดิม

## 8. สิ่งที่ห้ามรันพร้อมกัน

| ห้าม | เพราะ |
|---|---|
| GUI เดิม (หรือ `robot_mitsu.launch.py`) + core ใหม่ ที่ต่อ PLC ตัวเดียวกัน | สองโปรแกรมเขียนคำสั่งและ heartbeat ลง PLC ตัวเดียว ผลคาดเดาไม่ได้ **ไม่มีอะไรใน PLC ป้องกันเรื่องนี้** |
| launch ของระบบใหม่สองชุด | เหตุผลเดียวกัน (ชุดที่สองเปิด port 8080 ไม่ได้ แต่ move_group จะซ้อนกัน) |
| สองระบบแก้ไฟล์ใน `programs/` / `variable/` พร้อมกัน | core เก็บ points และ variables ไว้ในหน่วยความจำ ไม่อ่านไฟล์ซ้ำ ค่าที่อีกระบบเขียนจะถูกทับ |

core ตรวจได้อย่างเดียว: ถ้ามีผู้ส่ง `/joint_states` สองรายใน ROS domain เดียวกัน จะขึ้น `moveit.conflict` และปฏิเสธคำสั่งที่ต้องใช้ท่าเครื่องมือ
แต่ระบบเดิมอยู่คนละ domain จึง **ตรวจไม่เจอ** ต้องป้องกันด้วยขั้นตอน (หัวข้อ 7 และสคริปต์เริ่มระบบ)

## 9. ถอยกลับไป GUI เดิม (FALLBACK) ทีละขั้น

1. กด STOP บนหน้าเว็บ รอให้โรบอทนิ่ง
2. หยุดระบบใหม่: Ctrl-C หนึ่งครั้งใน terminal ของ launch (หรือของ `start_robot_mitsu_core.sh`) รอจนจบ
3. ตรวจว่าไม่เหลืออะไร:

   ```bash
   pgrep -af "robot_mitsu_core|robot_mitsu_plcsim|move_group|robot_state_publisher"
   ```

   ต้องไม่มีบรรทัดใดออกมา ถ้ายังมี: `kill -INT <pid>` รอ 10 วินาที ถ้ายังอยู่จึง `kill <pid>`
4. ถ้าเคยติดตั้ง autostart ของระบบใหม่: ลบ `~/.config/autostart/robot_mitsu_core.desktop` (หรือตั้ง enabled เป็น false)
5. เริ่มระบบเดิมใน terminal ใหม่ (ไม่ต้อง source install ของระบบใหม่):

   ```bash
   source /opt/ros/humble/setup.bash
   source ~/Robot_mitsu/install/setup.bash
   ros2 launch robot_mitsu_moveit_config robot_mitsu.launch.py
   ```

   แล้วอีก terminal หนึ่ง:

   ```bash
   source /opt/ros/humble/setup.bash
   python3 ~/Robot_mitsu/gui/gui_main_v1.py
   ```

   (หรือเปิด autostart เดิมกลับ: `X-GNOME-Autostart-enabled=true` ใน `robot_startup.desktop` แล้ว login ใหม่)
6. Connect ใน GUI เดิม ถ้าจอขึ้น WATCHDOG ให้กด STOP หรือ Reset หนึ่งครั้ง (เป็นปกติหลังไม่มี PC ต่ออยู่ช่วงหนึ่ง)

สิ่งที่ระบบใหม่ทิ้งไว้ในโฟลเดอร์ข้อมูลร่วม (`~/Robot_mitsu`): `settings.json`, `logs/`, `motion_logs/`, และไฟล์ `*.corrupt-<n>` (ถ้ามี) GUI เดิมไม่อ่านไฟล์เหล่านี้ ไม่ต้องลบ
โปรแกรมและจุดที่บันทึกจากระบบใหม่เป็นรูปแบบไฟล์เดิม GUI เดิมเปิดได้ (ยกเว้นค่าที่อยู่นอกช่วงที่หน้าต่างแก้ไขของ GUI เดิมยอม ดูหัวข้อ 13)
ladder: GUI เดิมใช้ได้ทั้งกับ `plc_v3_4.st` และ `plc.st` ไม่ต้องเปลี่ยน ladder เพื่อถอยกลับ

## 10. Log

| Log | ที่อยู่ | เก็บนานเท่าไร | มีอะไร |
|---|---|---|---|
| audit | `<data_dir>/logs/audit-YYYYMMDD.jsonl` | 90 วัน (`server.audit_keep_days`) | ทุกคำสั่งที่มีคนสั่ง ใคร จากเครื่องไหน ผลเป็นอย่างไร บรรทัด `"cmd":"*"` คือสรุปคำสั่งที่ถูกปฏิเสธซ้ำจำนวนมาก |
| events | `<data_dir>/logs/events-YYYYMMDD.jsonl` | เท่ากับ audit | ทุก FAULT, การเปลี่ยนสถานะของ core, การเชื่อมต่อ PLC, คำเตือนและข้อผิดพลาดทั้งหมด **ดูไฟล์นี้ก่อนเมื่อมีปัญหา** |
| motion log | `<data_dir>/motion_logs/motion_*.csv` | 100 ชุดล่าสุด และรวมไม่เกิน 500 MB | ตำแหน่งแกนตามเวลา เมื่อกดบันทึกจากหน้า Log |
| ROS log | `~/.ros/log` หรือ `$ROS_LOG_DIR` (สคริปต์เริ่มระบบตั้งเป็น `~/robot_mitsu_core_ws/log/ros`) | **launch ไม่ลบให้** สคริปต์เริ่มระบบลบไฟล์ที่เก่ากว่า 14 วัน | ข้อความของ move_group (~35 MB ต่อวัน) และ core |
| หน้าจอ terminal | terminal ของ launch | ไม่เก็บ | ข้อความเริ่มต้นของ core |

`<data_dir>` ค่าเริ่มต้นคือ `~/Robot_mitsu` ไฟล์ log เป็นข้อความ บรรทัดละหนึ่งรายการ (JSON) เปิดด้วย `less` หรือ `jq` ได้
ถ้าเขียน audit หรือ events ไม่ได้ (ดิสก์เต็ม สิทธิ์ผิด) หน้าเว็บจะขึ้นแถบแจ้ง "audit log not written: ..."
ลบเอง: ลบไฟล์ของวันเก่าได้ตลอดเวลา (ไม่ต้องหยุด core) ถ้าไม่ได้ใช้สคริปต์เริ่มระบบ ให้ลบ `~/.ros/log` เป็นระยะ เช่น `find ~/.ros/log -mindepth 1 -mtime +14 -delete`

## 11. สำรองและกู้คืน

**ต้องหยุด core ก่อนทุกครั้ง** (core เก็บ points / variables ในหน่วยความจำและเขียนทับไฟล์เมื่อมีการแก้)

```bash
# สำรอง (core และ GUI เดิมปิดอยู่)
D=~/backup_robot_$(date +%Y%m%d_%H%M); mkdir -p $D
cp -a ~/Robot_mitsu/programs ~/Robot_mitsu/variable $D/
cp -a ~/Robot_mitsu/settings.json $D/ 2>/dev/null
[ -d ~/.config/robot_mitsu_core ] && cp -a ~/.config/robot_mitsu_core $D/config_robot_mitsu_core        # users.json, core.json

# กู้คืน (core และ GUI เดิมปิดอยู่)
cp -a $D/programs/. ~/Robot_mitsu/programs/
cp -a $D/variable/. ~/Robot_mitsu/variable/
```

- **ห้าม** ใช้ `git checkout` / `git stash` ทับ `programs/` และ `variable/` ขณะใช้งาน: โฟลเดอร์ข้อมูลอยู่ใน git work tree และเป็นข้อมูลจริงของเครื่อง
- ไฟล์ที่ core เขียนและไม่ควร commit: แนะนำให้ผู้ใช้เพิ่มบรรทัดเหล่านี้ใน `~/Robot_mitsu/.gitignore` เอง (ผู้จัดทำไม่ได้แก้ไฟล์นั้น)

  ```
  /settings.json
  /users.json
  /logs/
  /motion_logs/
  *.corrupt-*
  ```

## 12. ความปลอดภัยของเครือข่าย

- **FX5U รับคำสั่ง Modbus TCP (port 502) จากทุกเครื่องโดยไม่ถามรหัส** ระบบผู้ใช้ บทบาท control token และ audit ของ core ป้องกันได้เฉพาะหน้าเว็บของ core
  เครื่องใดก็ตามที่เข้าถึงวง PLC ได้ สามารถเขียนคำสั่งเคลื่อนที่ลง PLC โดยตรง
- ดังนั้น **วง PLC 192.168.3.x ต้องเป็นวงแยก** ที่มีเฉพาะ PC ของเซลล์กับ PLC (และ servo) ไม่ต่อสวิตช์ร่วมกับเครือข่ายโรงงานหรือ Wi-Fi
- PC เครื่องนี้มีสองเครือข่าย: `eno1` 192.168.3.9 (วง PLC) และ Wi-Fi `wlp1s0` (10.1.68.x) ต้อง **ไม่ส่งต่อแพ็กเก็ต** ระหว่างสองวง:
  `sysctl net.ipv4.ip_forward` ต้องได้ 0 (วันนี้เป็น 0) ห้ามเปิด internet sharing / bridge / VPN ที่เชื่อมสองวง
- ค่าเริ่มต้นของ core เปิดหน้าเว็บเฉพาะ 127.0.0.1 (เครื่องตัวเอง) ถ้าจะเปิดหน้าเว็บจากเครื่องอื่น **ต้องใช้ TLS** (`server.tls`) และมีผู้ใช้ที่มีรหัสผ่าน
  core ปฏิเสธการเปิดนอกเครื่องโดยไม่มี TLS เว้นแต่ตั้ง `server.allow_insecure_remote` (ไม่แนะนำ: รหัสผ่านวิ่งเป็นข้อความธรรมดา)
- ถ้ามี reverse proxy / SSH forward / container port map หน้า core: ตั้ง `server.local_role: "none"` เพราะทุกคนที่ผ่านมาจะดูเหมือนมาจากเครื่องเดียวกัน
- ถ้า FX5U รุ่นที่ใช้มี IP filter (จำกัด IP ที่ต่อเข้ามาได้) ให้เปิดและอนุญาตเฉพาะ IP ของ PC เซลล์ (192.168.3.9) — ตั้งใน GX Works3 ผู้จัดทำ **ไม่ได้ตรวจ** ว่ารุ่นนี้มีหรือไม่
- ROS: launch ตั้ง `ROS_LOCALHOST_ONLY=1` ไว้แล้ว อย่าเปลี่ยนเป็น false ในการใช้งานจริง

## 13. สิ่งที่ผู้ใช้จะรู้สึกว่าต่างจาก GUI เดิม

**หน้าจอแบบ teach pendant (2026-11-21, แบบที่ 4 ที่ผู้ใช้เลือก):**
- แถบล่าง: ปุ่ม **F1 TEACH, F2 RUN, F3 POINTS, F4 I/O, F5 VARS, F6 LOG, F7 MONITOR, F8 SETTINGS** (กดแป้น F1–F8 บนคีย์บอร์ดได้ด้วย) และ **STOP ขวาสุดเหมือนเดิม**
- แถบบน: ปุ่ม Servo, Reset, Take/Release control และ **Pause / Resume ขึ้นเมื่อโปรแกรมกำลังวิ่ง** กดได้จากทุกหน้า
- **TEACH** = jog กับการเขียนโปรแกรมในหน้าเดียว: ตาราง step ซ้าย, ปุ่มสอน (TEACH = Rec L, Teach J, Add, Edit, Dup, Up/Down, Go to step, Delete) ตรงกลาง, ปุ่ม jog ชิดขอบจอ (JOINT / XYZ / TOOL) หน้า Jog เต็ม (Go to, Bend) และ Program เต็มยังอยู่เป็นแท็บย่อยของ TEACH
- **RUN** = ปุ่ม Run / Pause / Resume / Run selected step, ตัวนับงาน (ตัวแปรที่ตั้ง Show on Run ในหน้า VARS) และ Loop
- ภาพ 3D ไม่มีคอลัมน์ถาวรแล้ว เปิดในหน้า TEACH (3D: off / split / full), RUN, POINTS (ปุ่ม 3D) และอยู่ข้างค่าในหน้า MONITOR
- ความเร็ว jog / go-to (`speedPct`) ปรับที่หน้า TEACH และหน้า Jog แทนแถบล่าง


| เรื่อง | ระบบใหม่ |
|---|---|
| ยืนยันก่อนเคลื่อนที่ | Go to pose, Go to point, Bend และ Run-to-step ถามยืนยันก่อน (ปุ่มที่เลือกไว้คือ Cancel) และแสดงเป้าหมาย GUI เดิมไม่ถาม |
| ปุ่ม jog | ต้อง **กดค้าง** (deadman): ปล่อย = หยุด; นิ้วเลื่อนออกนอกปุ่มเกิน 4 mm = หยุด; เบราว์เซอร์หลุดหรือค้างเกิน 0.3 วินาที = หยุด; แตะด้วยนิ้วที่สองไม่มีผล |
| ตำแหน่งปุ่ม jog | อยู่ชิดขอบจอ (ขวาเป็นค่าเริ่มต้น เปลี่ยนเป็นซ้ายได้) |
| Cartesian tap | ค่าเริ่มต้น **1 mm** (GUI เดิม 10 mm) เลือกได้ 0.1 / 1 / 10 / 50 mm และ 0.1 / 1 / 5 องศา tap วิ่งจนครบระยะเองแม้ยกนิ้ว (สูงสุด 50 mm / 5 องศา) หยุดก่อนได้ด้วย STOP หรือออกจากหน้า |
| Go to แบบเส้นตรง | ความเร็วปลายเครื่องมือถูกจำกัดที่ 250 mm/s เสมอ (MOVEL ในโปรแกรมไม่ถูกจำกัดแบบนี้) |
| Go to pose | เป็น IK + การเคลื่อนที่แบบ joint (ทางระหว่างจุดไม่ได้ตรวจการชน) หรือเส้นตรง ไม่มี "Plan + Execute ใน RViz" แล้ว |
| จังหวะของโปรแกรม | **ไม่มีหน่วง 100 ms ต่อขั้น** แล้ว `SET_OUT` ON แล้ว OFF ติดกันจะเป็นพัลส์สั้นมาก ต้องใส่ `DELAY` คั่นเองถ้าอุปกรณ์ต้องการเวลา |
| ความเร็วตอนบันทึกขั้น | หน้า Program มีช่อง record speed ของตัวเอง (ค่าเริ่มต้น 50 %) ใช้กับ Rec J / Rec L / Add ไม่ใช่ความเร็วของแถบด้านล่าง |
| ชื่อขั้นที่บันทึก | `P001`, `L001` … นับจากจำนวนขั้น และข้ามชื่อที่มีแล้ว |
| Save / Save as | โปรแกรมที่เปิดเป็นเอกสารเดียวบน core ที่ทุกจอเห็นร่วมกัน Save เขียนทับไฟล์เดิม Save as สร้างไฟล์ชื่อใหม่ มีเครื่องหมายบอกว่ายังไม่ได้บันทึก |
| ช่วงค่าในหน้าต่างแก้ไข | DELAY / WAIT_IN รับ 0..86 400 000 ms (เดิม 50..600 000 / 100..600 000), BEND ±360 องศา (เดิม ±180) |
| ตัวเลือกจุดของขั้น MOVEJ / MOVEL / BEND | เลือกจากรายการจุดที่มี (เดิมพิมพ์ชื่อใหม่ได้) |
| สิทธิ์ | แก้โปรแกรม จุด การตั้งค่า ต้องเป็น engineer; มี control token: ทีละจอเท่านั้นที่สั่งเคลื่อนที่ได้ จออื่นดูและกด STOP ได้ |
| Digital output | สั่งด้วยมือได้ตอน IDLE / PAUSED / FAULT แต่ **ไม่ได้ระหว่างโปรแกรมวิ่ง** (เดิมสั่งได้) |
| หลัง STOP | ปุ่มเริ่มถูกปฏิเสธ ~50 ms ("PLC is still stopping (stop latch active) - retry") เป็นปกติ |
| โหมด AUTO / MANUAL | ไม่มีแล้ว |
| CT max spd (`servo_max_dps`) | อยู่หน้า Connection ช่วง 1..100 และ **จำค่าไว้ข้ามการปิดเปิด** (เดิมไม่จำ) |
| ข้อมูลหยุดมา | ถ้า core ไม่ส่งข้อมูลเกิน 0.6 วินาที จอขึ้น STALE ปุ่มสั่งงานทั้งหมดถูกปิด เหลือ STOP |

## 14. เรื่องที่ผู้ใช้ต้องตัดสินใจ (ค่าปัจจุบันในวงเล็บ)

| # | เรื่อง | ค่าปัจจุบัน | ทางเลือก / ผล |
|---|---|---|---|
| 1 | `app.on_control_lost`: เบราว์เซอร์ที่ถือ control หลุดระหว่างโปรแกรมวิ่ง | `continue` (วิ่งต่อ) | `pause` หรือ `stop` ปลอดภัยกว่าเมื่อไม่มีคนเฝ้า แต่งานหยุดเมื่อ Wi-Fi หลุด ทดสอบแล้วทั้งสามค่ากับ simulator |
| 2 | `U1\G35 := 1` ใน ladder (forced stop ของโมดูลถูกปิด) | คงไว้ตามคำขอ | E-stop ทำงานผ่านโปรแกรม PLC เท่านั้น ต้องยืนยันว่ามีวงจรตัดไฟ servo ทางฮาร์ดแวร์ (checklist ข้อ S1) และควรทบทวนก่อนใช้งานจริง |
| 3 | ความแม่นยำ IK: `cost_threshold` ของ pick_ik ใน `robot_mitsu_moveit_config/config/kinematics.yaml` | 0.001 (คลาดเคลื่อน ~1 mm) | Go to pose ลงห่างเป้า ~1 mm และเส้นตรงเบี้ยวจากเส้นจริง 0.7–1 mm ที่จุดกลางทาง (ปลายเส้นถูกแก้ให้ตรงแล้วในระบบใหม่) GUI เดิมเป็นเหมือนกัน ถ้าจะปรับต้องทดสอบ `compute_cartesian_path` ใหม่ |
| 4 | autostart: จะสลับเป็นระบบใหม่เมื่อไร | ระบบเดิมยังขึ้นเอง | หัวข้อ 7 |
| 5 | ช่วงค่า DELAY / WAIT_IN / BEND ในหน้าต่างแก้ไข | กว้างตาม API | จะให้แคบเท่า GUI เดิมหรือไม่ |
| 6 | แถบแจ้ง "`settings.json` ทับค่าใน core.json" | ขึ้นทุกครั้งที่เริ่ม เมื่อให้ `--config` และค่าต่างกัน | จะให้ขึ้นเสมอ / ครั้งเดียว / ไม่ขึ้น |
| 7 | `server.local_role` บน panel | `operator` (ไม่ต้อง login) | `viewer` ถ้าต้องการให้ login ก่อนสั่งงาน |
| 8 | ค่าเริ่มต้นของ Cartesian tap | 1 mm | 10 mm เหมือน GUI เดิม |
| 9 | Go to pose ไม่ตรวจการชนตลอดทาง (B1); สั่ง output ด้วยมือระหว่างโปรแกรมวิ่งไม่ได้ (B15); เลข X / Y แสดงเป็น index ไม่ใช่เลขฐานแปดของ FX5 (C1) | ตามที่เขียน | บอกถ้าต้องการแบบเดิม |

## 15. ข้อจำกัดที่รู้ และสิ่งที่ยังไม่ได้ยืนยันกับเครื่องจริง

**ยังไม่ได้ทำกับเครื่องจริงเลย (ทั้งหมดนี้):**

- `plc_v3_4.st` ยังไม่ compile ใน GX Works3 label ใหม่ 50 ตัวยังไม่ได้ประกาศ
- ระบบใหม่ไม่เคยต่อ FX5U จริง: เวลาตอบ Modbus, คาบสถานะ, เวลา CT handshake, เวลา STOP ถึงนิ่ง, watchdog — ตัวเลขทั้งหมดในเอกสารมาจาก simulator ที่ scan 4 ms
  FX5U จริงตอบ Modbus หนึ่งรายการต่อ END scan ตัวเลขจริงจะช้ากว่าหลายเท่า
- พฤติกรรมของโมดูล FX5-80SSC-G ที่ simulator ต้องสมมติ: BUSY หลัง STOP ภายในตาราง CT, BUSY ของ start ที่ไม่มีระยะทาง, `[Cd.6]` ถูกล้างเอง, start ขณะ `[Cd.180]` ON
- **การกู้คืน BUSY ค้างอัตโนมัติ** (point_move ระยะศูนย์หลัง STOP) พิสูจน์กับ simulator เท่านั้น
- ตัวนับ scan `D220` ต้องนับจริง ไม่เช่นนั้น core ขึ้น FAULT `plc_frozen` ทันทีหลัง connect
- หน้าจอ 10.1" จริง: ระยะปุ่ม jog จากขอบ, ปุ่มกดค้างกับการสัมผัสหลายนิ้ว / ฝ่ามือ / จอดับ, ภาระ CPU ที่ 15 fps, Firefox kiosk หลัง reboot (ว่าไม่มีแท็บแรกมาบัง) — ทดสอบแล้วเฉพาะในเบราว์เซอร์บน PC เครื่องนี้ด้วยขนาดหน้าต่างเท่ากัน
- สคริปต์เริ่มระบบใน `deploy/`: ทดสอบแล้วในโหมด simulator เท่านั้น (เริ่มได้; หยุดทุกอย่างได้ด้วย Ctrl-C, SIGTERM, ปิด terminal; ไม่ยอมเริ่มซ้ำ; ไม่ยอมเริ่มเมื่อ GUI เดิมรันอยู่) **ยังไม่เคยเริ่มในโหมด PLC จริง และยังไม่เคยเปิด UI แบบ kiosk จากสคริปต์นี้**
  รายการ autostart (`robot_mitsu_core.desktop`): ตรวจรูปแบบไฟล์แล้ว (`desktop-file-validate`) แต่ **ยังไม่เคยใช้กับการ login จริง**
- core ที่เปิด TLS (`server.tls`): มีชุดทดสอบของ server ครอบคลุม แต่ไม่ได้เริ่มทั้งระบบด้วย TLS ในรอบนี้
- GUI เดิมกับการแก้ `gui/PLC.py` รอบสุดท้าย (รอ `D212.D` ก่อน arm): ตรวจแค่ว่า compile ได้ ยังไม่ได้รัน
- ชุดทดสอบ 1097 รายการ, การทดสอบ BUSY ค้าง, `on_control_lost` แบบ pause / stop และการทดสอบในเบราว์เซอร์ รันกับ build แบบพัฒนา (มีชุดทดสอบ ไม่ใช่ Release)
  install แบบ Release ตามสูตรหัวข้อ 3 ผ่านการทดสอบทั้งระบบ 23 รายการ (หัวข้อ 3.3)

**ข้อจำกัดที่รู้:**

- จุดกลางทางของเส้นตรงคลาดเคลื่อนได้ ~1 mm (IK ของ pick_ik) ดูหัวข้อ 14 ข้อ 3
- Cartesian เร็ว (250 mm/s) มีจุดทุก 10 mm = 40 ms ต่อจุด ถ้า handshake ของ FX5U ช้าใกล้ค่านี้ เส้นอาจวิ่งทันการป้อนจุด ต้องวัด `plc.last_ack_ms` บนเครื่อง (checklist ข้อ N8)
- event ที่ส่งสดให้หน้าเว็บไม่มีการจำกัดอัตรา
- การหน่วง login ไม่ใช่การกันเด็ดขาดต่อผู้ที่สลับ IP ภายในวงเดียวกัน (ที่กันจริงคือเพดานรวม 20 login ต่อวินาทีและ 8 การเชื่อมต่อต่อ IP)
- STOP ที่ส่งทาง WebSocket หลังเบราว์เซอร์ส่ง close ไปแล้วจะถูกทิ้ง (หน้าเว็บมีทางสำรองคือ `POST /api/stop`)
- `move_group` segfault ตอนปิด (MoveIt 2.5.9) ไม่มีผลต่อโรบอท
- รายการละเอียดทั้งหมด: `docs/OPEN_ISSUES.md` (ส่วนท้าย "final round - ...") และ `docs/INTEGRATION.md` หัวข้อ 7–12

## 16. ไฟล์ที่เกี่ยวข้อง

| ไฟล์ | เนื้อหา |
|---|---|
| `~/Robot_mitsu/plc/plc_v3_4_checklist.md` | แผนทดสอบบนเครื่องจริง เรียงลำดับ (ไทย) |
| `~/Robot_mitsu/plc/plc_v3_4.st` | ladder ใหม่ (ยังไม่ compile) หัวไฟล์มีรายการ VERIFY |
| `src/robot_mitsu_core/docs/HANDOVER_TH.md` | เอกสารนี้ |
| `src/robot_mitsu_core/docs/BUILD.md` | การ build และทดสอบ (อังกฤษ) |
| `src/robot_mitsu_core/docs/INTEGRATION.md` | ผลการทดสอบทั้งระบบและตัวเลขที่วัดได้ (อังกฤษ) |
| `src/robot_mitsu_core/docs/API.md`, `WEB.md`, `ARCHITECTURE.md` | สัญญาของ API หน้าเว็บ และโครงสร้าง (อังกฤษ) |
| `src/robot_mitsu_core/docs/OPEN_ISSUES.md` | การตัดสินใจและเรื่องเปิดทุกเรื่อง (อังกฤษ ยาว) |
| `src/robot_mitsu_core/config/core.example.json` | ตัวอย่างการตั้งค่าพร้อมคำอธิบาย |
| `src/robot_mitsu_core/deploy/` | สคริปต์เริ่มระบบและรายการ autostart (ยังไม่ติดตั้ง) |
| `src/robot_mitsu_core/scripts/plc_label_diff.py` | ตรวจรายชื่อ label ใหม่ของ ladder |
| `src/robot_mitsu_plcsim/README.md` | simulator ของ PLC |
