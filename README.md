# OS Robot：階段 2 軟體基礎模組

## 1. 預設硬體型態（全部參數在 `include/config.h`）

| 接埠 | 裝置 | 用途 |
|---|---|---|
| Out A | 中型馬達 | 夾爪（正轉 = 夾緊） |
| Out B / C | 大型馬達 ×2 | 左輪 / 右輪（差速驅動，後方萬向球） |
| Out D | 大型馬達 | 投射臂（catapult，正轉 = 揮出） |
| In 1 | 超音波 | 朝前，量牆距做位置校正 |
| In 2 | 陀螺儀 | 水平裝在車體中心 |
| In 3 | 顏色感測器 | 朝下裝在車頭，偵測中線 |
| In 4 | 觸碰感測器 | 夾爪內側，判斷有沒有夾到球 |

軟體環境是 EV3 + ev3dev + [ev3dev-c](https://github.com/in4lio/ev3dev-c)，輪徑 56 mm。

**座標系**：原點在我方左後角，x 沿底線向右，y 朝中線。θ 逆時針為正，90° 表示車頭朝中線。

> 機構做好以後，一定要實測並修改 `config.h` 裡標 TODO 的數值：場地尺寸、`AXLE_TRACK_MM`、`ROBOT_FRONT/BACK_MM`、感測器位置，還有各馬達的 `*_DIR`。

## 2. Thread 架構

```
            ┌────────────┐ 100Hz  snapshot (mutex)  ┌────────────┐
  硬體 ───► │  sensors   │ ───────────────────────► │  position  │ ← cond_wait 等新資料
            └────────────┘    cond_broadcast        └─────┬──────┘
                                                          │ pose (mutex)
            ┌────────────┐                                 ▼
            │  midline   │ ◄──── pose + color ─────  ┌────────────┐
            │ (prio 60)  │ ── drive_override ──────► │ main/策略  │ move_* / gripper / launcher
            └────────────┘                           └────────────┘
            ┌────────────┐   cond_timedwait 180 s
            │ gametimer  │ ── game_over (atomic) ──► 所有模組 + HAL 拒絕馬達指令
            └────────────┘
```

和 OS 課程相關的設計重點：

- **單一寫入者**：只有 sensors thread 會讀硬體，其他 thread 讀 snapshot，所以不會兩個 thread 同時存取 sysfs。
- **Producer / consumer**：position thread 用 `pthread_cond_timedwait` 阻塞等待新資料，不會 busy-wait。
- **馬達仲裁**：safety 先設定 atomic 旗標，再拿 `drive_lock`。`drive_set()` 拿到鎖之後會再檢查一次旗標，所以不會出現「safety 剛停車，movement 又把馬達打開」的 race condition。
- **週期性 thread**：用 `clock_nanosleep(TIMER_ABSTIME)`，週期不會累積漂移。
- **即時排程**：嘗試設 `SCHED_FIFO` 優先權（safety > timer > sensors > position）。沒有 root 權限時自動退回一般排程。
- **雙重保險停機**：時間到時 `game_over` 這個 atomic 旗標生效，HAL 也會直接拒絕所有 run 指令。
- 已用 **ThreadSanitizer** 跑過全部測試情境，結果是 0 個 data race。

## 3. 檔案與分工建議（4 人）

| 人 | 檔案 |
|---|---|
| A | `movement.c`：直走、原地轉、goto、馬達仲裁 |
| B | `sensors.c`、`position.c`：感測 thread、里程計與陀螺儀融合、撞牆／超音波校正 |
| C | `gripper.c`、`launcher.c`、`actuator.c` |
| D | `safety.c`（中線 thread、3 分鐘 timer）、`main.c`、`hal_*.c` |

共用的部分：`config.h`、`common.c`、`robot_state.c`。

## 4. 編譯與測試

```bash
# 筆電上的模擬器（不用機器人，就能測 thread 和控制邏輯）
make SIM=1
./robot_sim -n straight 800     # -n：關掉中線保護，只在桌上測試時使用
./robot_sim -n turn 90
./robot_sim -n square 400       # 檢查里程計漂移
./robot_sim -n wall             # 撞牆校正
./robot_sim -n us               # 超音波校正
./robot_sim grip | launch
./robot_sim midline             # 故意衝向中線，safety 必須擋下來
./robot_sim -t 5 timer          # 5 秒後 timer 必須停掉所有馬達
./robot_sim -y -t 40 run        # 完整比賽流程（示範策略）

# EV3 真機（在 brick 上，或在 ev3dev cross-compile docker 裡）
cd ev3dev-c/source/ev3 && make          # 先編好函式庫
cd os_robot && make EV3DEV_C=../ev3dev-c
./robot sensors                          # 先確認每個感測器都抓得到
```

模擬器裡右輪故意比左輪大 1.5%，陀螺儀也會漂移。直走 800 mm 時航向仍維持在 ±0.5° 內，估計位置和真實位置差不到 3 mm。

## 5. 上機調參順序

1. `./robot sensors`：確認 `*_DIR` 方向正確。輪子往前轉時 tacho 要增加，左轉時陀螺儀讀值要增加。
2. `straight 1000`：用捲尺量實際距離，修正 `WHEEL_DIAMETER_MM`。
3. 把陀螺儀拔掉跑 `turn 360`，修正 `AXLE_TRACK_MM`。這個值決定沒有陀螺儀時的備援精度。
4. 調 `HEADING_KP/KD`（直走會左右晃就調小）和 `TURN_KP`。
5. `midline`：在真實場地上確認停車距離，並確認顏色感測器讀到的中線顏色編號。

## 6. 給階段 3 的注意事項

- 所有 `move_*` 都是阻塞式，回傳 `MOVE_ABORT_SAFETY` 時，策略要決定下一步怎麼走。
- 連續轉彎請用 `move_turn_to()` 指定絕對角度，不要連續呼叫 `move_turn()`，否則每次 ±1° 的誤差會累積。
- 起始位置車尾貼著牆，原地轉之前要先往前開 50 mm 以上，否則車尾角落會撞牆。
- `strategy_run()` 裡的球座標只是示範，要換成實際場地上的位置。
