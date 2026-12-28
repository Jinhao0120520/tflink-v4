# VRB v5.2 撞機黑盒子根因分析與非卡爾曼 UWB 濾波調研報告

> 更新時間：2026-12-29（UTC+8）  
> 適用平台：三機（`A = Node 5`, `B = Node 6`, `C = Node 7`）`SDMODELH7V2`（ArduCopter V4.7.3）+ Seeed XIAO ESP32-S3 光流 / 視覺偏航 / DW1000 UWB  
> 鎖定幾何：NED 俯視 **`C` 前頂點 (`vtx 0`)、`A` 右後 (`vtx 1`)、`B` 左後 (`vtx 2`)**，`+CW`

---

## 1. VRB v5.2 現況與本次保存檔案

### 韌體與程式碼
- `flow_flight_logger/src/dual_swarm_main.cpp`：整合空中切入 VRB、三機同步 `VrbPeerStatePkt` / `VrbFleetCmdPkt`、起飛航向座標轉換（`localNedToTakeoffFrame` / `takeoffFrameToLocalNed`）、RC 維持與雙機跟隨。
- `flow_flight_logger/src/vrb_controller.h`：VRB v5.2 解耦地面中心與三角形隊形控制器（含 `kYawFollowKp = 1.60` 剛體協同航向鎖定、UWB-primary 邊長彈簧 `kUwbDirectKp = 1.15` / `kUwbShrinkKp = 1.65`、`kEdgeFuseGain = 0.80`）。
- `flow_flight_logger/src/uwb_p2p_driver.h`：三時隙 TDMA DW1000 DS-TWR 驅動與現行 `RangeFilter`（5 點中值 + 1D CV 卡爾曼 + `holdLocked_` 滯環鎖定，**已確認為本次嚴重滯後根因之一，待 v5.3 移除**）。
- `flow_flight_logger/src/dual_swarm_protocol.h`：三機通訊封包定義。
- `flow_flight_logger/src/camera_optical_flow.cpp`、`flow_flight_logger/src/a_flow_timing.h`：光流計算與領機 `A` 光流提前推送計時。
- `flow_flight_logger/test/test_vrb_upgrade.cpp`：主機 C++ 離線閉環測試（v5.2 燒錄前 8/8 通過）。

### 測試與歸檔工具
- `scripts/vrb_bench/`：`apply_fc_params.py`、`cross_check.py`、`verify_s3.py`、`fetch_latest_logs.py`。
- `flight_logs/drone_A/`：新增 `drone_A_log4.bin`（`COM16` 目前 SD 卡未掛載，`LOG_ENTRY = 0`，本次碰撞未寫入 A 機日誌）。
- `flight_logs/drone_B/`：新增 `drone_B_log39.bin`、`new_B_00000040.BIN`、`new_B_00000041.BIN`、`crash_B_00000042.BIN`。
- `flight_logs/drone_C/`：新增 `drone_C_log25.bin`、`new_C_00000026.BIN`、`new_C_00000027.BIN`、`crash_C_00000028.BIN`。

---

## 2. `B#42` / `C#28` 碰撞事件黑盒子根因分析（飛手已成功降落）

> **備註**：本次事件中無人機未墜毀，飛手及時切 `LAND` 並觸發 `CH7` 急停，已成功降落。

### 2.1 時間軸對齊（`B` 時鐘 = `C` 時鐘 `+ 13.19 s`）
- **排除項**：完全排除節點映射錯誤、航向衝突、遙控器誤觸與光流失效。
  - `RC1–4` 全程居中（`1510 / 1505 / 1515 / 1515`）。
  - `Yaw` 穩定在 `358.8°–1.4°`。
  - `OF.Qual` 在碰撞前維持 `187–255`。
- **起飛後前 `7.2 s`（`C 24.22–31.37 s` / `B 37.41–44.51 s`）**：
  - 兩機進入 `GUIDED`（`mode=4`）後 `DVN / DVE = 0.000`、`DesYaw` 完全凍結（`B = 0.2°`, `C = 359.8°`），平穩升至 `0.94 m` 懸停。
  - 證實起飛階段因 `BC` 邊缺失，`motionAllowed`（`uwb_tri_valid && !stopTooClose`）為 `false`。
- **第 `7.2 s` 瞬間觸發（`C 31.37 s == B 44.61 s`, `Alt = 0.94 m`）**：
  - 兩機在同一 `100 ms` 週期內 `DesYaw` 開始微動，證實 `uwb_tri_valid` 由 `false` 翻為 `true`。
  - 兩機同時收到直指圓心的速度命令：
    - **C 機（前頂點 `0°`）**：`DV` 自 `0.004` 加速至 **`0.428–0.434 m/s`**，方向由 `-176°`（正南）轉向 `-160°`（直指 B 機）；至 `33.97 s` 位移 **`PN = -0.910 m, PE = -0.032 m`**。
    - **B 機（左後 `240°`）**：`DV` 自 `0.008` 加速至 **`0.408 m/s`**，方向鎖死 **`+55.8° → +60.5°`**（正對圓心與 C 機）；至 `47.01 s` 位移 **`PN = +0.291 m, PE = +0.460 m`**。
  - 兩機在 `2.3 s` 內相對逼近約 **`1.33 m`**，直到 `C 33.97 s / B 47.15 s` 飛手切 `LAND`（`mode=9`）並於 `C 37.17 s / B 50.41 s` 觸發 `CH7` 急停落地。

### 2.2 五大疊加根因（主機閉環重演精準復現 `2.32 s` 逼近至 `0.32 m`）
1. **缺少 `target_L` 遲到鎖存（Late-Latch）** — `flow_flight_logger/src/dual_swarm_main.cpp:2480-2488`
   - 升至 `0.45 m` 切入 VRB 當下因 `BC` 缺失，領機 `A` 無法鎖存真實平均邊長，退回讀取 `CH8 = 965 us` 將 `g_vrbTargetLM` 鎖在 **`0.95 m`**。
   - `7.2 s` 後 `BC` 恢復瞬間，控制器將原本約 `1.5–1.7 m` 的大三角形以高增益 `kUwbDirectKp = 1.15` 直接拉滿 `0.45 m/s` 向 `0.95 m` 猛縮。
2. **`RangeFilter` 1D 卡爾曼靜止協方差塌縮與 `holdLocked_` 嚴重滯後** — `flow_flight_logger/src/uwb_p2p_driver.h:148-227`
   - 7 秒懸停後 `stationary = true` 使 `accelVar = 0.00004` 協方差塌縮且 `holdLocked_ = true`，疊加 5 點中值濾波的 `270 ms` 延遲。
   - 主機重演顯示：以 `0.70 m/s` 對衝時濾波輸出落後實距 **`0.47–0.61 m`**（`ddb=11 dB` 時 `t=1.22 s` 實距 `0.649 m`，濾波仍報 `1.241 m`）。
3. **遠端邊雙來源 50 Hz `edge_cnt` 乒乓覆寫，造成假新鮮鎖死** — `flow_flight_logger/src/dual_swarm_main.cpp:947-993`
   - `gatherBestFilteredEdges()` 同時接收兩台鄰機廣播的同一條遠端邊（例如 `A` 同時收 `B` 與 `C` 廣播的 `d_bc_m`，但兩機的 `bc_cnt` 計數不同）。
   - 每 `20 ms`（50 Hz）切換來源時 `edge_cnt` 改變，誤判每次都是新測距樣本；不僅將已斷線的舊大距離續命 **`+1.2 s`（合計 `2.7 s` 假新鮮）**，還以 50 Hz、`kEdgeFuseGain = 0.80` 反覆覆寫掉光流速度積分。
4. **`triViol` 反殺真實收縮邊且 `stopTooClose` 未封鎖向內拉力** — `flow_flight_logger/src/vrb_controller.h:350-397`、`620-642`
   - 當 `BC` 被乒乓鎖死在舊大值時，真實變小的 `AB`、`AC` 反而被 `triViol` 判為違反三角不等式而丟棄。
   - 第 `2.30 s`（`C 33.67 s / B 46.91 s`）`stopTooClose` 觸發並凍結 `DesYaw`，但第 `632` 行未阻斷 `errL > 0` 的向內拉力，導致兩機仍持續互拉逼近。
5. **實機硬體與日誌狀態讀回異常**
   - **`BC` 鏈路嚴重 NLOS**：桌上實機 `UWB_TRI` 顯示 `BC` 的 `ddb = 19.9–20.1 dB`（門檻 `13.5 dB`），`raw_cnt = 2550–2558` 僅通過 `ok_cnt = 38` 筆（**通過率 1.5%**）；同時 `AC = 0.085–0.092 m`、`BC_raw = 0.761–0.798 m` 時 `AB` 卻因多徑（`ddb = 7.9–8.1 dB`）報 `1.244–1.256 m`。
   - **A 機飛控（`COM16`）SD 卡未掛載**：`LOG_ENTRY count = 0`，MAVFTP `/APM/LOGS` 回傳 `NAK 2/28`。

---

## 3. 開源 UWB 多邊形 / 多機編隊非卡爾曼濾波調研總結

針對使用者要求「棄用容易塌縮的 1D 距離卡爾曼，學習開源多機編隊作法」，整理社群與研究團隊主流方案：

### 3.1 港科大 HKUST-Aerial-Robotics：`Omni-swarm` / `D2SLAM`
- 倉庫：`HKUST-Aerial-Robotics/Omni-swarm`、`HKUST-Aerial-Robotics/D2SLAM`（搭配 `HKUST-Swarm/inf_uwb_ros` / Nooploop LinkTrack）。
- 核心作法：不對單一 UWB 距離跑 1D CV 卡爾曼，而是在滑動視窗因子圖後端將 UWB 測距殘差套用 **Huber / Cauchy 魯棒核函數（robust loss）**，直接對大殘差 NLOS 野值自動降權，並搭配視覺慣導里程計約束短時連續性，避免協方差塌縮。

### 3.2 Bitcraze Crazyflie：`mm_distance_robust.c` (`robustTwr`)
- 核心作法：在 `estimator_kalman.c` 之外引入基於 M-estimation 的 **Geman-McClure 魯棒代價函數 + IRLS（`MAX_ITER = 2`）**，以殘差權重 $w(e) = \frac{1}{e}\frac{d\rho}{de}$ 直接壓制多徑與 NLOS 突跳，避免單一野值把距離估測拖偏或鎖死。

### 3.3 輕量級 ESP32 / STM32 / LinkTrack DR 編隊工程實作
- 參考倉庫與實務：`rmingon/drone-uwb`（DW1000 滑動中位值 + First-Path 功率比檢核）、`TuanLinh05/UWB-For-Drone`（DS-TWR 逐錨校正與無效旗標）、國內 Nooploop LinkTrack DR 多機編隊常見四層管線。
- 推薦取代現行 `RangeFilter`（零卡爾曼、無協方差塌縮、適合 ESP32-S3）的四層架構：
  1. **物理限幅（Rate Limiter）+ DW1000 First-Path 功率比檢核**  
     依物理最大相對速度限制單筆跳變量，並保留 `deltaDb` NLOS 門檻；明顯不可能的野值直接剔除。
  2. **3 點滑動中位值（Median-of-3）**  
     僅濾除單發脈衝多徑毛刺，延遲從 5 點中值的 `~270 ms` 減半至 `~135 ms`。
  3. **光流/速度輔助互補濾波（Flow-Aided Complementary Filter）+ Huber 權重**  
     用兩機光流速度積分預測該邊距離變化：  
     $$d_{\text{pred}} = d_{\text{prev}} + \Delta d_{\text{flow}}, \quad r = d_{\text{uwb}} - d_{\text{pred}}$$  
     以固定 Huber 權重 $w = \min(1, \delta / |r|)$（建議 $\delta \approx 0.15\text{ m}$）與固定互補增益 $\alpha \approx 0.25\text{–}0.35$ 融合：  
     $$d \leftarrow d_{\text{pred}} + (\alpha \cdot w) \cdot r$$  
     **優點**：沒有協方差塌縮、沒有靜止 `holdLocked_` 鎖死。（**更正**：v5.3 實測模擬在 `0.70 m/s` 對衝下濾波滯後仍有 `0.16–0.31 m`，並非 `< 0.08 m`；v5.3 靠「向內速度上限 0.15 m/s」把實際滯後壓到約 `0.06 m` 量級，而不是靠濾波本身。）
  4. **多邊形幾何約束（加權最小二乘 / 殘差限幅）**  
     僅在三邊皆新鮮且未違反物理速度約束時修正三角形頂點，單邊過期或 NLOS 期間不允許拿舊大距離反殺另外兩條真實變小的邊。

---

## 4. VRB v5.3 待實作防撞清單（下次接續開發）

1. **移除 `RangeFilter` 1D 卡爾曼與 `holdLocked_`**（`uwb_p2p_driver.h`），改為上述「物理限幅 + 3 點中位值 + 光流輔助互補濾波 + Huber 權重」管線。
2. **首次三邊齊全強制遲到鎖存 `target_L`**（`dual_swarm_main.cpp`）：在飛手尚未撥動 `CH8` 前，一律於 `uwb_tri_valid` 首次成立時鎖存當下實測平均邊長，杜絕退回 `0.95 m` 後突然猛縮。
3. **修正遠端邊單一權威來源**：`AB` 固定取 `A (Node 5)`、`AC` 固定取 `A (Node 5)`、`BC` 固定取 `B (Node 6)`，徹底根除 50 Hz `edge_cnt` 乒乓續命；並將 `kEdgeMaxAgeMs` 收緊至 `600–800 ms`。
4. **硬性防撞護欄**（`vrb_controller.h`）：
   - 向內收縮命令獨立限速（建議 `<= 0.12 m/s`）。
   - `stopTooClose` 觸發或任一邊過期時，**絕對封鎖所有向內分量（`errL > 0`）**，只允許向外推開。
   - 避免單邊陳舊值透過 `triViol` 拒絕另外兩條真實收縮的邊。
5. **新增 `T9` 撞機重演回歸測試**（`flow_flight_logger/test/test_vrb_upgrade.cpp`），重現 `B#42/C#28`（`BC` 延遲 `7 s`、`CH8=965`、`BC` 斷續丟失、快速逼近），確認 `minEdge >= 0.90 m` 且無暴衝。
6. **實機硬體檢查**：
   - 確認 `B ↔ C` UWB 天線擺位與電池/機臂遮擋（解決 `ddb = 19.9–20.1 dB` 嚴重 NLOS）。
   - 重插或檢查 `A` 機飛控（`COM16`）microSD 卡，確保三機皆正常寫入黑盒子。
