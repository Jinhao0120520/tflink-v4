# 去中心化微型無人機蜂群 4D 戰術沙盤系統 — 主工程開發規劃書
> **Swarm 4D Tactical Sandbox System — Master Engineering Plan (MEP-01)**  
> **提案人：** 許晉豪 (慈濟大學 醫學資訊/資工)  
> **工程基準：** TFLink V4.0 / ArduCopter 4.6.3 (`4oo.param`) / Seeed XIAO ESP32-S3 Sense / RTX 4070 GCS  
> **狀態：** 規劃凍結 (LOCKED FOR REVIEW)

---

## 視覺化系統架構總覽 (System Architecture)

```mermaid
flowchart TD
    subgraph P0 ["Phase 0: 單機物理底座與飛控閉環 (Ground Zero)"]
        FC["Pixhawk / ArduCopter 4.6.3"]
        MTF["MTF-01 (光流 + ToF 測距)"]
        RNG["修復 RNGFND1 (高度尺規)"] --> FC
        MTF -->|水平像素差| FC
        FC -->|LOITER 模式主動反推| Hover["無 GPS / 無 LiDAR 室內定點懸停"]
    end

    subgraph P1 ["Phase 1: 單機 S3 純視覺 3D 體素化 (Edge-to-Host)"]
        XIAO["XIAO ESP32-S3 Sense"] -->|USB-CDC / ESP-NOW 影像串流| HostGPU["地面工作站 (RTX 4070)"]
        HostGPU --> MonocularNet["單目幾何深度 (Depth-Anything / SLAM3R)"]
        MonocularNet --> Raycast["Bresenham 3D 射線投射"]
        Raycast --> VoxelWorld["10x10x10 cm3 Minecraft 佔用體素"]
        VoxelWorld --> PoseAccum["空間記憶持久累加 (Voxel SLAM)"]
    end

    subgraph P2 ["Phase 2: 機載 S3 輕量化邊緣反射 (S3 Edge Reflex)"]
        S3_Core0["S3 Core 0: DMA 擷取 + ESP-NOW 廣播"]
        S3_Core1["S3 Core 1: 8x8 巨集網格光流 + 運動視差"]
        IMU_6050["MPU6050 (200Hz)"] --> S3_Core1
        S3_Core1 --> SRAM_Voxel["SRAM 30x30x30 局部體素 (1000 bits)"]
        SRAM_Voxel --> Repulsion["100Hz 本能斥力避障"]
        SRAM_Voxel --> Rewind["抗干擾：歷史安全體素倒車返航"]
        SRAM_Voxel --> HeartbeatPack["打包 158 Bytes 戰術心跳包"]
    end

    subgraph P3 ["Phase 3: 分層天網與骨幹中繼 (ESP-NOW Swarm Mesh)"]
        HeartbeatPack --> ESPNOW_Cast["萬用廣播 (10~50Hz)"]
        RelayHighway["31 台精英中繼機 (高速公路 P2P 鏈路)"]
        ScoutRamps["前線探險機 (無狀態廣播匝道)"] --> RelayHighway
        RelayHighway --> AirExchange["第 32 號空中交流道 (樹梅派 + 雙 S3)"]
        ChunkSync["16x16x16 Chunk (RLE 壓縮 ~1.5KB)"] --> EventSync["主動/被動對答案同步"]
    end

    subgraph P4 ["Phase 4: 上帝視角 4D 戰術沙盤與 ATC 仲裁 (Unity 3D / AR)"]
        Hub["地面 4 路 S3 集線器 (Ch 1, 5, 9, 13)"] --> GCS_Brain["地面沙盤大腦 (Unity DOTS)"]
        GCS_Brain --> VoxelRender["4D 語義色彩渲染 (藍/紅/淡紅/黃/紫/網格)"]
        GCS_Brain --> ATC_SOGM["SOGM 時空軌跡預留 + 全域防撞仲裁"]
        GCS_Brain --> AR_HUD["AR 混合實境 (掩體透視 / 目光標記黃色盲降)"]
        ATC_SOGM --> MAVLink_OA["下發 OBSTACLE_DISTANCE / 航線覆寫"]
    end

    Hover --> XIAO
    PoseAccum --> S3_Core1
    AirExchange --> Hub
    MAVLink_OA --> FC
```

---

## 演進階段與里程碑詳細規劃 (Phased Milestones)

### 📍 Phase 0：單機實體飛行底座與安全閉環（基石階段）
> **目標：** 徹底解決實機「放手往一邊飄」的硬體物理問題，在不依賴任何外部電腦的情況下，讓無人機在室內 $0.5\text{m} \sim 1.0\text{m}$ 實現穩如泰山的自主懸停。

* **關鍵問題排查（Log 89 深度診斷）：**
  1. **下向高度計 (`RNGFND1`) 數值卡死 `0.00m`**：
     - 原因：MTF-01 的 ToF 測距排線鬆脫、I2C/UART 通訊鮑率不匹配，或參數 `RNGFND1_TYPE` 未正確載入。
     - 影響：飛控 EKF3 無法取得絕對對地高度，導致光流角速度無法乘上高度換算為公尺/秒速度，光流定點完全失效。
     - 動作：修復硬體接線，校準 `RNGFND1_MIN_CM=10`, `RNGFND1_MAX_CM=250`。
  2. **飛行模式切換（`ALT_HOLD` $\rightarrow$ `LOITER`）**：
     - 剛才實測處於 `ALT_HOLD`（純氣壓/雷達定高，無水平定點阻尼）。
     - 動作：在地面站確認光流（`FLOW_QUALITY > 50`）與測距正常後，由遙控器第 5 檔或 App 切入 `LOITER` 模式，測試反向煞車阻尼。
* **驗收標準（Exit Criteria）：**
  - [ ] 實機離地 $0.5\text{m}$ 懸停，放開油門與方向桿，機身在 $1\text{m} \times 1\text{m}$ 範圍內自主定點超過 30 秒不飄移。
  - [ ] 四連點緊急停機（`E-Stop`）與低油門鎖扣（`CenterLatch 1105 -> 1580`）台架 100% 觸發正常。

---

### 📍 Phase 1：單機 S3 純視覺 3D 體素化管線（單目驗證）
> **目標：** 將目前 Webcam 驗證成功的 Minecraft 方塊世界，正式移植為機載 Seeed XIAO ESP32-S3 Sense 影像串流與持久空間記憶。

* **核心任務分解：**
  * **Task 1.1：S3 影像管線對接**：
    - 支援 USB-CDC 序列埠直連（COM 埠）或現有 ESP-NOW 接收棒（COM8, 8080 端口），將 QQVGA/QVGA 影像送入 PC 顯卡。
  * **Task 1.2：空間持久體素化（Voxel SLAM）**：
    - 引入相機 6DoF 位姿估計（結合手機 IMU / 機載光流推算）。
    - 建立全域空間 Hash Grid，舊視角的方塊**永久鎖定**在世界座標系中，新視野動態擴展。
  * **Task 1.3：Bresenham 3D 射線雕刻與空氣洗白**：
    - 穿過之體素標記為 `Free`（綠色可飛），末端碰撞點標記為 `Occupied`（實體障礙），未探測區為 `Unknown`。
* **驗收標準（Exit Criteria）：**
  - [ ] 手持 S3 鏡頭在房間環視一周，PC 端 3D 視窗完整長出房間桌椅、牆面，累計體素超過 10,000 顆，無飄浮錯位。

---

### 📍 Phase 2：機載 S3 邊緣端小腦反射與戰術心跳包（極限壓縮）
> **目標：** 壓榨 ESP32-S3 雙核心，不靠顯卡，在晶片內部直接完成 $100\text{Hz}$ 避障反射與 $158\text{ Bytes}$ 封包打包。

* **核心任務分解：**
  * **Task 2.1：雙核心 FreeRTOS 算力分工**：
    - `Core 0`：相機 DMA 雙緩衝取圖、ESP-NOW 廣播發送、UART 飛控通訊（嚴格無動態記憶體分配 `malloc`）。
    - `Core 1`：$8 \times 8$ 巨集網格純平移光流計算、IMU 旋轉誤差扣除、SRAM 體素矩陣寫入。
  * **Task 2.2：SRAM $30 \times 30 \times 30$ 局部體素矩陣**：
    - 於 SRAM 配置 $1000\text{ bits} = 125\text{ Bytes}$ 空間，記錄機體前方 3 米空間。
    - 若前方格子連續出現實心，直接向飛控輸出主動斥力速度向量，達成 $100\text{Hz}$ 本能反射避障。
  * **Task 2.3：158 Bytes 戰術心跳包實作**：
    - 實作 C 語言 `#pragma pack(push, 1)` 結構，包含機體 ID、定點數座標、四元數、速度與 125 Bytes 體素矩陣。
  * **Task 2.4：抗干擾歷史體素倒車返航（Tunnel Rewind FSM）**：
    - 維護長度為 30 的「歷史安全體素佇列」（每秒推入 1 點）。
    - 當 ESP-NOW 斷訊超過 1.5 秒時，自動觸發倒車狀態機，沿歷史安全走廊全速後退 3 公尺脫離干擾區。
* **驗收標準（Exit Criteria）：**
  - [ ] ESP32-S3 雙核心負載率維持在 70% 以下，SRAM 剩餘大於 120KB。
  - [ ] 封包長度嚴格為 158 Bytes，通過 Wireshark / Python 接收端 50Hz 零掉包驗證。

---

### 📍 Phase 3：分層通訊天網與 RLE Chunk 同步（蜂群架構）
> **目標：** 突破 ESP-NOW 32 台設備限制，實作骨幹高速公路、探險匝道與動態對答案補包。

* **核心任務分解：**
  * **Task 3.1：$16 \times 16 \times 16$ Chunk 行程編碼 (RLE)**：
    - 將 $4096\text{ 體素}$ 壓縮至 $1.5\text{ KB}$ 以內，設計分包機制（每子包 $\le 240\text{ Bytes}$）。
  * **Task 3.2：主動/被動「對答案」同步機制**：
    - 地面站從心跳包監聽各機之 `chunk_version`，落後時觸發微差補包。
  * **Task 3.3：四路骨幹與空中交流道拓撲**：
    - 地面 4 顆 S3 分別鎖定 Channel 1, 5, 9, 13。
    - 定義第 32 號機「空中交流道」中繼轉發通訊協定。
* **驗收標準（Exit Criteria）：**
  - [ ] 在 5 台節點模擬環境下，地圖 Chunk 同步延遲 $< 200\text{ms}$，無廣播風暴。

---

### 📍 Phase 4：上帝視角 4D 戰術沙盤與 ATC 航管仲裁（地面大腦）
> **目標：** 打造戰術級 Unity 3D / AR 監控沙盤，具備語意色彩編碼、全域防撞與滑鼠無標籤盲降。

* **核心任務分解：**
  * **Task 4.1：Unity DOTS / DrawMeshInstanced 高效渲染**：
    - 支援 50,000+ 顆立方體素在 60 FPS 下即時渲染。
    - 實作 6 色語義材質（藍色障礙、高亮紅動態、淡紅 SOGM、黃色目標、紫色禁飛區、網格天花板）。
  * **Task 4.2：時空佔用預留 (SOGM) 與 ATC 防撞仲裁**：
    - 推算各機未來 2 秒佔用體素，重疊時自動向低權限機體發送 `ATC_BRAKE`。
  * **Task 4.3：滑鼠 Ray-casting 點擊盲降**：
    - 地面站直接點擊 3D 空間任意像素，生成黃色目標方塊，無人機導航至該體素後透過 ToF 實施精確降落。
* **驗收標準（Exit Criteria）：**
  - [ ] 地面站即時追蹤多機軌跡，防撞仲裁響應延遲 $< 50\text{ms}$。

---

## 嚴謹安全閘門控制矩陣 (Safety Gate Matrix)

| 階段別 | 測試項目 | 必備先決條件 | 判定合格標準 | 否決條件 (Stop Gate) |
| :--- | :--- | :--- | :--- | :--- |
| **Gate 0** | MTF-01 測距與光流驗證 | 拆槳台架、USB 連線 | `RNGFND1` 讀數 10~250cm 精確；`FLOW_QUAL > 50` | 測距讀數為 0 或跳動；光流方向相反 |
| **Gate 1** | LOITER 定點懸停實飛 | 網內安全防護網、繫留繩 | 離地 0.5m 懸停，放手水平飄移 $< 0.3\text{m}$ | 機身自主傾斜側衝、油門暴衝 |
| **Gate 2** | S3 158B 封包封裝校驗 | 靜態地面接收腳本 | CRC16 正確，封包長度嚴格為 158 Bytes | 出現記憶體溢位、封包長度波動 |
| **Gate 3** | 歷史體素倒退撤退驗證 | 拆槳台架、人為切斷 Wi-Fi | 斷訊 1.5 秒後輸出逆向 RC 指令持續 3 秒 | 斷訊後持續向前推進或馬達鎖死 |

---

## 立即執行工作包 (Immediate Next Work Package)

> [!IMPORTANT]
> **遵照航太工程原則：「先穩定物理底座，再堆疊上層智慧」。**  
> 建議我們立即展開 **Phase 0（單機實體底座排查）**：
> 1. 排查 `RNGFND1` 測距儀未連線/卡零問題（檢查接線與參數）。
> 2. 進行室內定點懸停（LOITER）前置硬體驗證。
> 3. 同步將本規劃書正式歸檔於專案 `docs/`。
