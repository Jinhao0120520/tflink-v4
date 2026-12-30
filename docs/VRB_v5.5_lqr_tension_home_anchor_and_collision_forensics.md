# VRB v5.5 實飛黑盒子鑑識、拉力校準 LQR 與地面絕對鎖定研究報告

> **日期**：2026-12-29  
> **硬體架構**：三機 ArduCopter V4.7.3 (`SDMODELH7V2`) + Seeed XIAO ESP32-S3 (`OV3660` 光流／視覺航向 + DW1000 UWB + TFmini-Plus LiDAR)  
> **鎖定幾何**：`C (Node 7)` 前頂點、`A (Node 5)` 右後、`B (Node 6)` 左後（NED `+CW` 公轉）

---

## 一、VRB v5.4 實飛驗證（`B#48/C#34` 與 `B#51/C#37`）

在 v5.4 以 25 Hz 無偏位置差分（`LOCAL_POSITION_NED.x/y` / `XKF1.P`）取代具穩態偏差的 `XKF1.V`、並加入領機 `est` 權威同步與 3D→2D 斜距投影後，實飛確認：

- **`B#48 / C#34`（空載公轉）**：飛行 `53.1 s`，完成 `+220°` 公轉，`|BC|` 平均 `1.76 m`（`std = 0.084 m`）。
- **`B#51 / C#37`（載重 `z ≈ 2.0 m` 完整 `360°` 公轉）**：
  - `0–24 s` 轉過 `243°` 期間，角度誤差穩定維持在 `angErr = +1.8°..+3.5°`。
  - 雙機航向差全程 `max|Y_B - Y_C| = 5.4°`。
  - 殘留問題：停止後 `36–48 s` 出現 `+41°..+70°` 的慢速旋轉／圓心漂移（約 `0.48–0.77 m`），證實純光流＋距離觀測在長時間內仍存在水平位置與旋轉的**狀態可觀測性漂移**，必須透過地板紋理關鍵影格（`home_anchor_`）閉環修正。

---

## 二、`A#18 / B#53 / C#39` 內縮碰撞根因鑑識與 `> 0.80 m` 硬底線

### 1. 碰撞根因（`dt = 83.0..88.4 s`）
1. **`CH8` 絕對映射突跳**：飛行員將 `CH8` 轉動超過 40 µs 死區（`965 → 1068 → 1483`）後，目標邊長瞬間由 `~1.75 m` 被拉至 `1.03 m`／`0.95 m`。
2. **前饋繞過內縮速限**：`ff + rel` 疊加後未對總指令進行徑向內縮鉗位，實際內縮命令達 `0.30–0.33 m/s`（雙機逼近速度 `0.57 m/s`），4.5 秒內 `AC` 縮短 `1.37 m`、`AB` 縮短 `1.24 m`，直到 `88.4 s` 觸發 `RC7 E-Stop`。
3. **歪斜隊形切入彈跳（`dt = 60 s`）**：從 `LOITER` 切入 `GUIDED` 時，隊形歪斜（B 偏前 `+0.35 m`）造成 `-0.38 m/s` 瞬時拉扯與 10 秒超調回彈（A 達 `+0.79 m`）。

### 2. v5.4.1 / v5.5 不可突破的 `> 0.80 m` 防撞硬底線
- `kLMin = 1.15 m`（目標邊長最小下限）
- `kStopSepM = 0.88 m`（硬停止與成對強制分離距離，保留 `8 cm` 餘裕確保實距 `> 0.80 m`）
- `kTaperSepM = 1.03 m`（`1.03 m → 0.88 m` 漸進線性降速與內縮加速度衰減區）
- `kDLRateMax = 0.10 m/s`、`kMaxInwardSpeedMs = 0.10 m/s`（鉗位在**總指令 `ff + fbFilt - vFleet`**，前饋絕不可繞過）
- `kEntryRampSec = 2.50 s`（軟切入斜坡消除進入彈跳；反內縮推力維持 `1.0` 全強度）
- `CH8` 改為**相對於鎖存基準的增量縮放**（`g_vrbLAtLatch` / `g_triBaseLM`），向上轉永遠放大、向下轉永遠縮小。
- `LOITER` 模式下任何一邊 `<= 0.88 m` 時硬性封鎖向內微調。

---

## 三、三機吊掛實測拉力提取與物理平衡傾角

從 **`A#18 / B#53 / C#39`** 擷取載重懸停段（`LOITER`，`20–40 s`，`alt = 1.86–2.03 m`）與空載 `GUIDED` 段（`68–80 s`，`alt = 1.12–1.21 m`）的飛控實測值：

| 機號 | 載重 `ThO` | 載重 `Roll / Pitch` | 總傾角 `\|tilt\|` | 晃動標準差 `rock_std` | 空載 `ThO` / `\|tilt\|` | 實測徑向拉力加速度 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **A 機（右後，理論 `+120°`）** | `0.159` | `+6.45° / +6.76°` | **`9.34°`** | `2.24°`（GUIDED `1.76°`） | `0.133` / `2.42°` | **`1.46 m/s²`**（方位 `+140.1°`） |
| **C 機（前頂點，理論 `0°`）** | `0.150` | `-0.94° / -8.73°` | **`8.78°`** | `2.29°`（GUIDED `2.75°`） | `0.134` / `3.66°` | **`1.48 m/s²`**（方位 `-9.9°`） |
| **B 機（左後，理論 `-120°`）** | `0.144` | `-4.82° / +2.46°` | **`5.42°`** | `2.21°`（GUIDED `2.61°`） | `0.139` / `4.02°` | **`0.54–0.80 m/s²`**（繩略鬆） |

**重要物理結論**：
- 斜吊繩狀態下，四旋翼依牛頓第一定律**無法以 `0.0°` 水平懸停**（零傾角 = 零向外分力 → 必向圓心碰撞）。
- 實測中 A、C 承擔了主要重量（`~9°` 傾角），主因是 **B 機吊繩偏鬆／略長**，同時 B 機本身在靜止空載下有約 `4°` 靜態傾角偏置（`Roll=-3.15°, Pitch=+2.49°`）。調平 B 機吊繩長度後，三機平衡傾角可對稱降至 `~5.5°–6.5°`。
- 過去 `rock_std = 2.2°–2.75°` 搖晃的主因是純速度指令（`0x05C7`）缺乏靜態拉力前饋，飛控必須靠積分慢追產生一拉一推的擺盪。

---

## 四、VRB v5.5 控制器架構與減弱版 LQR 參數

### 1. LQR + 自動適應徑向拉力觀測器（`0x0407`）
- 將 `SET_POSITION_TARGET_LOCAL_NED` 升級為 `VRB_LOCAL_VEL_ACC_MASK = 0x0407U`（同步輸出平滑限斜率的 `vx, vy, vz, afx, afy, yaw_rate`）。
- 每個頂點獨立估測 `aRadHat[i] >= 0`：空載時因 `kTensionDecayRate = 4.50` 快速歸零，**零外擴**；載重時自動補償各繩差異；公轉時疊加向心加速度（`-ω² q`）與切向加速度（`α q⊥`）前饋。
- **首飛保守減弱版參數（已寫入並燒錄至 A、B、C 三機）**：

| 參數 | 初版 v5.5 | 減弱後（現行燒錄版） | 說明 |
| :--- | :---: | :---: | :--- |
| `kTensionFfMaxMs2` | `1.60 m/s²` | **`0.85 m/s²`** | 向外拉力前饋上限（約 `5.0°`） |
| `kTensionKi` | `2.60` | **`1.10`** | 溫和慢速積分補償 |
| `kTensionDecayRate` | `4.50` | **`4.50`** | 外飄時快速衰減，避免空載外擴 |
| `kLqrAccKp` | `0.35 s⁻²` | **`0.16 s⁻²`** | 位置→加速度前饋減弱約 54% |
| `kLqrAccKd` | `0.40 s⁻¹` | **`0.20 s⁻¹`** | 速度→加速度阻尼減半 |
| `kAccFfMax` | `1.85 m/s²` | **`1.00 m/s²`** | 總水平加速度前饋硬上限（約 `5.8°`） |
| `kAccSlewMax` | `2.50 m/s³` | **`1.50 m/s³`** | 放緩斜率避免姿態突動 |
| `kShapeKd` | `0.35` | **`0.28`** | 抑制 10 Hz 光流延遲造成的微漣波 |

### 2. `home_anchor_` 地板關鍵影格絕對鎖定與通訊協定擴充
- [camera_optical_flow.h](../flow_flight_logger/src/camera_optical_flow.h) / [.cpp](../flow_flight_logger/src/camera_optical_flow.cpp)：新增獨立不覆蓋的 `home_anchor_` 灰階影格（`12 KB` SRAM），於 `cameraTask`（Core 0）以 5 Hz 呼叫 `matchHomeAnchorWithPrior()` 比對地板紋理。
- Core 1 透過 Huber 濾波平滑更新各機 `g_homeCorrN/E`（不污染飛控 EKF3 的 `OPTICAL_FLOW`）；靜止 `>= 600 ms` 自動鎖點，主動平移放桿後自動重抓；公轉繞回原扇區自動觸發 360° 閉環。
- [dual_swarm_protocol.h](../flow_flight_logger/src/dual_swarm_protocol.h)：`VrbPeerStatePkt` 末尾新增 `home_err_n_m`、`home_err_e_m`、`home_qual`（+9 bytes → 73 bytes packed，遠低於 250 B MTU）與 `kVrbEstHomeLocked`。

### 3. `CH6` 三段開關模式
- **一段（`< 1300 µs`）**：升級版安全手動 `LOITER`（A 機手動起降；B/C 不對稱三角形微調：向外防內縮最大 `62 µs`、向內限 `32 µs`，任一邊 `<= 0.88 m` 禁內縮）。
- **二段（`1300–1700 µs`）**：`GUIDED` 正三角形剛體 + `home_anchor_` 對地絕對位置鎖定（LQR Hold，`ω = 0`，防誤轉）。
- **三段（`> 1700 µs`）**：`GUIDED` 正三角形剛體公轉（與二段無縫切換不斷模式，`CH4` 控制公轉角速度）。

---

## 五、驗證結果總覽

### 1. 主機 C++ 閉環測試（`test_vrb_upgrade.cpp`）：**19/19 PASS**
- `T1–T11, T13–T20` 全數通過（`EXIT=0`）；診斷項 `T12`（無 `home_anchor_`）如預期維持 FAIL 以凸顯地面關鍵影格的重要性。
- `T2`（10 Hz 延遲光流 + CH4 抖動公轉）：`steadyCAccelFlips=1`、`maxCSlew=0.299 m/s²`。
- `T16`（`>0.80 m` 硬底線 + `CH8` 猛縮 + `0.84 m` 強制推開）：`minEdge=1.093 m` / `0.840 m → 1.150 m`。
- `T17`（歪斜切入 `GUIDED` 無彈跳）：`peakSpd=0.111 m/s`、終端邊長誤差 `0.0235 m`。
- `T18`（減弱版 LQR 空載／載重）：空載 `aRad=0.0000`、`|acc|=0.0000`；載重收斂 `[C=0.85, A=0.83, B=0.33] m/s²`、`minEdge=1.110 m`、`maxSlew=1.50 m/s³`。
- `T19`（8 分鐘 480 s 懸停 + `home_anchor_`）：`maxCentroid=0.0226 m`、`maxEdgeErr=0.0002 m`、`homeLocked=1`。
- `T20`（720° 雙圈載重公轉）：`minEdge=1.247 m`、穩態邊長誤差 `0.092 m`、`maxCentroid=0.090 m`、`maxYawDiff=0.10°`、`maxFF=0.88 m/s²`。

### 2. PlatformIO 編譯與三機依序燒錄（未執行 `erase_flash`，NVS 完整保留）
- **A 機（`COM10`, Node 5）**：`dual_swarm_leader_a_lidar` — `PASS`（`cam=running`, `qual=246`, `uwb_ok=True`, `sck=7`, `antd=16441`, `focal=100.0`, `drop=0/0`）
- **B 機（`COM22`, Node 6）**：`dual_swarm_follower_b` — `PASS`（`cam=running`, `qual=255`, `uwb_ok=True`, `sck=7`, `antd=16449`, `focal=104.0`, `drop=0/0`）
- **C 機（`COM14`, Node 7）**：`dual_swarm_follower_c_sck_d2` — `PASS`（`cam=running`, `qual=127`, `uwb_ok=True`, `sck=3`, `antd=16496`, `focal=180.0`, `drop=0/0`）
- **地面觀察器**：`ground_observer_c3` 同步編譯通過。
- **跨鏈路與感測器檢查**：`CROSS_LINK_CHECK: PASS`、`arm_mask = 0x333`、三機飛控（`GYRO/ACCEL/BARO/OPTFLOW/VISION/AHRS/MOTOR/BATT/LOGGING/SD`）全數健康；`C` 機相機曾於碰撞後出現 `err=261 (ESP_ERR_NOT_FOUND)`，重新插拔後已完全恢復並通過 `OPTFLOW qual=144` 與 `arm_mask=0x333` 實測。

---

## 六、封存日誌清單

- `flight_logs/drone_A/`：`new_A_00000001.BIN`、`new_A_00000002.BIN`、`new_A_00000003.BIN`、`new_A_00000017.BIN`、`new_A_00000018.BIN`
- `flight_logs/drone_B/`：`new_B_00000048.BIN`–`new_B_00000053.BIN`
- `flight_logs/drone_C/`：`new_C_00000034.BIN`–`new_C_00000039.BIN`
