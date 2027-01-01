# 小喵掌机 蓝牙音频说明

> 本文档为**实现现状说明**（随代码更新）：`components/drivers/bluetooth_audio/bluetooth_audio.c` 把掌机变成蓝牙音频**源**（A2DP Source），并向远端暴露 AVRCP 媒体键 / 音量。

## 1. 角色与架构

```text
掌机（A2DP Source / AVRCP TG + CT，设备名 "Xiaomao MP3"）
  │
  ├─ A2DP：解码 PCM（路由自 audio.c）→ 内部重采样 → SBC（Bluedroid 编码，bitpool 预设 33/45/53）→ 蓝牙耳机/音箱
  ├─ AVRCP TG：耳机媒体键（播放/暂停/上/下曲）+ 绝对音量 → 本地回调
  └─ AVRCP CT：本机 BT 音量 0..127 → SetAbsoluteVolume 推送 sink（双向镜像）

PCM 环形缓冲 128KB（bluetooth_audio_init 分配，优先 PSRAM；~740ms @44.1kHz 立体声）
```

- 目标 ESP-IDF v6.1（正式版，IDF 路径 `D:\esp\v6.1\esp-idf`），`CONFIG_BT_ENABLED` + `CONFIG_BT_A2DP_ENABLE`。
- 所有入口在蓝牙被裁剪时均为安全 no-op。
- **懒启动**：`bluetooth_audio_init()` 只分配环形缓冲，不碰控制器；`bluetooth_audio_enable()`（进入蓝牙页时调用）才拉起控制器 + Bluedroid + A2DP Source，避免开机即广播 A2DP。
- 只启用 BR/EDR（A2DP 不需要 BLE），启动时释放 BLE 内存；本机**默认不可连接也不可发现**，仅在用户拨号期间短暂开窗，拨号结果落地（连上/失败/掉线）立即关闭（见 §3）。

## 2. 生命周期

| API | 说明 |
| ---- | ---- |
| `bluetooth_audio_init()` | 分配 PCM 环形缓冲（启动时一次） |
| `bluetooth_audio_enable()` | 懒启动蓝牙栈（幂等；首次做实事） |
| `bluetooth_audio_disable()` | 拆栈并关控制器（总开关关时调用，无线电真正静默；状态全复位） |
| `bluetooth_audio_set_enabled(bool)` / `bluetooth_audio_is_enabled()` | 开关/查询解码 PCM → 蓝牙路由；关闭时中止自动重试并断开当前连接 |
| `bluetooth_audio_is_connected()` | A2DP 已连接 |

- **拆栈安全性**：`bluetooth_audio_disable()` 在有连接/扫描/配对进行时把真实 teardown 延迟到 FreeRTOS Timer 任务（`bluetooth_audio_teardown`）：先 SUSPEND 媒体流 + 断开链路，再以 50ms 轮询（上限 **3s**，`BT_TD_MAX_RECHECK=60`）等链路/查询/配对全部静止；链路卡住或 `esp_bluedroid_disable()` 非 OK 时不强拆，而是 `xTimerPendFunctionCall` 延迟 **500ms** 重新排队 teardown。正常路径才按 `esp_avrc_tg_deinit → esp_avrc_ct_deinit → esp_a2d_source_deinit → bluedroid → controller` 顺序拆（AVRC 必须先于 A2DP）；另有 4s 安全兜底，确保断开事件丢失时也不会卡死在半禁用状态。拆栈期间 `s_tx_stopped` 冻结 PCM 喂送，防止向半释放的栈推 SBC 导致 BTC 任务崩溃。

## 3. 设备发现与连接（驱动蓝牙 UI 页）

```text
bluetooth_audio_scan_start()     清空列表 + GAP inquiry（发现周边设备，12.8s）
bluetooth_audio_is_scanning()    扫描中
bluetooth_audio_device_count()   已发现设备数（扫描期间增长，最多 8 台）
bluetooth_audio_device_version() 列表变更计数（UI 只在递增时重格式化）
bluetooth_audio_device_name(i)   设备名（无名设备回退 MAC）
bluetooth_audio_connect_index(i) 连接第 i 台（取消扫描、置起自动重试）
bluetooth_audio_disconnect()     断开但保留栈
bluetooth_audio_peer_name()      已连/连接中设备名
```

- **媒体流延迟启动（settle delay）**：A2DP `CONNECTED` 后不立即 `CHECK_SRC_RDY`，而是起一个 500ms 一次性定时器（`BT_MEDIA_START_DELAY_MS`，`bt_media_start_cb`），到点且链路仍在才请求媒体启动。原因：连上瞬间对端的 media RX / AVRCP 通道通常还没起来，流跑在对端前面会撑爆 L2CAP 发送窗口（`l2cab is_cong_cback_context` 洪水），对端随即挂起并拆链——实测过一次“连上后 1ms 开流、AVRCP 1.3s 后才上、4s 时对端拆链”的会话。掉线/关蓝牙/拆栈都会取消该定时器（`xTimerStop`），不会向已死的链路请求媒体。

- 配对进度 `bt_pair_state_t`：`CONNECTING → PAIRING（SSP 进行中）→ OK / FAIL`。**配对模型为纯 Just Works**：`bluetooth_audio_enable()` 显式声明 IO 能力 `NoInputNoOutput`（`esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE)`），与手机/对端协商全自动零交互配对——与耳机/音箱的配对体验一致；屏幕上不要求核对配对码（数字比对只有用户真能在两端核对时才有 MITM 防护，键盘-less  sink 自动确认等于没有，故不采用）。`CFM_REQ`/`KEY_NOTIF` 仅作不合规对端强制数值比较时的防御性自动确认回退；老对端（2.0）走 Legacy PIN 时自动回固定 `1234`。
- **扫描过滤**：仅保留 COD 有效（`esp_bt_gap_is_valid_cod`）的设备；已去掉 RENDERING-only 过滤，手机/音箱等省略 rendering 服务位的设备也能看到（能否 A2DP 连接仍由对端决定）。
- **拨号自动重试**：首次拨号常因 "remote features unknown" 竞态失败，FreeRTOS 定时器以 3.5s 退避自动重拨（`bluetooth_audio_connect_index` 置起 `s_conn_auto`），最多 4 次后才回到 UI "A重试"，避免用户反复按 A。重试跑在 Timer 服务任务而非 BTC 任务，重拨时不会阻塞协议栈回调；每次重拨都经 `bt_conn_start()` 重新打开可连接窗口（见下条）。注意：这只是**本机拨号失败后的重拨**，与对端音箱的自动回连是两回事。
- **不会自动回连已配对设备**：进入蓝牙页只扫描并展示设备列表，必须由用户在列表里选择一个设备才会 `esp_a2d_source_connect()` 拨号。**空闲时协议栈保持不可被连接**（`ESP_BT_NON_CONNECTABLE`），仅在拨号进行中打开可连接窗口、拨号结果落地（连上/失败/掉线）立即关闭——配对过的音箱开机或回到范围时会主动 page 我们，若允许建链再到 A2DP 层拒绝，用户看到的就是"连上→瞬间断开"的反复闪烁；page scan 关闭后对端的回连在控制器层直接失败，根本不会产生 A2DP 事件。窗口期内蹭进来的非目标链路（`s_user_dialing` 为真但 `remote_bda` 与拨号目标不符）同样在 `a2d_cb` 的 `CONNECTED` 里拒绝。开机/进蓝牙页不做任何回连。

## 4. PCM 输入与重采样

```text
bluetooth_audio_write_pcm(frames, n)   仅当 开启 + 已连接 + 流式中 才入队，否则 no-op
bluetooth_audio_set_sample_rate(hz)    A2DP/SBC 恒 44.1kHz，其它采样率内部线性插值重采样（Q16 定点）
                                （否则远端会变速变调）；流开始前丢弃上一会话残留 PCM
```

- 路由由 `audio.c` 的单一状态 `s_route` 决定：**连接成功会通过 `s_conn_state_cb`（`audio.c` 的 `hw_audio_on_bt_conn_state`）自动切到 `AUDIO_ROUTE_BT`**（手机式"蓝牙接管输出"体验），PCM 随即改喂蓝牙（音量、全频段，无喇叭侧的 HPF/限幅）；`hw_audio_write_pcm()` 只在开头读一次路由，绝不探测是否已连接。
  - **链路掉线会自动回喇叭**（`hw_audio_on_bt_conn_state`），无论当前在哪个 UI 页，保证喇叭会话立刻恢复。
  - **不会自动重连已配对设备**：进入蓝牙页只扫描并展示设备列表，必须由用户在列表里选择一个设备才会 `esp_a2d_source_connect()` 拨号。**空闲时协议栈保持不可被连接**（`ESP_BT_NON_CONNECTABLE`），仅在用户拨号进行中打开可连接窗口、拨号结果落地（连上/失败/掉线）立即关闭——配对过的音箱开机或回到范围时会主动 page 我们，若允许建链再到 A2DP 层拒绝，用户看到的就是"连上→瞬间断开"的反复闪烁；page scan 关闭后对端的回连在控制器层直接失败，根本不会产生 A2DP 事件。窗口期内蹭进来的非目标链路（`s_user_dialing` 为真但 `remote_bda` 与拨号目标不符）同样在 `a2d_cb` 的 `CONNECTED` 里拒绝。
  - 蓝牙页的蓝牙总开关只改 `s_enabled` / 拆栈，**不切路由**（连接（用户操作）才触发路由切换，见 `docs/audio.md` §1）。
- 数据回调 `a2d_data_cb`：栈按 44.1kHz 拉取；欠载时补静音保证流不断；teardown 期间返回 0 让 Bluedroid 自行静音填充。

## 5. AVRCP 远端控制（TG + CT 双向）

Bluedroid 自动 ACK passthrough / 绝对音量，本模块负责过滤/翻译与镜像（媒体键仅响应 PRESSED，忽略 RELEASE）：

```c
bluetooth_audio_set_avrc_cmd_cb(cb);        /* BT_AVRC_CMD_PLAY/PAUSE/STOP/NEXT/PREV */
bluetooth_audio_set_avrc_volume_cb(cb);     /* 入站绝对音量 0..127 → 蓝牙音量槽位 */
bluetooth_audio_set_avrc_sync_vol_cb(cb);   /* 本机音量快照 → 出站镜像 */
```

- **入站（TG）**：音量映射 0..127 → `hw_audio_set_avrc_volume()` 按满刻度查共用 0.1dB 表（每步 ≈ 0.31dB，满量程 40dB），写蓝牙槽位并更新百分比视图；扬声器路由下只存槽位、不劫持输出也不回显。
- **出站（CT）**：蓝牙路由由本机 40dB 锥度完成全部衰减，sink 固定满绝对音量：`main.c` 的 `hw_audio_set_bt_volume_change_cb()` 回调与连接快照都推 `bluetooth_audio_set_sink_volume(100)`（→ 127/127），本机按键不再把百分比镜像成低 AVRCP 值（旧方案会出现 sink 近静音区跳变与 <5% 无声）。`bluetooth_audio_set_sink_volume(pct)` 把 pct 按 `pct×127/100` 四舍五入后经 `esp_avrc_ct_send_set_absolute_volume_cmd()` 推送，带 200ms 节流与去重；A2DP CONNECTED 只快照待推音量，等 AVRC CT 建链后延迟 500ms 再推，3s 内 CT 未出现则兜底丢弃，避免过早推送被引擎忽略；RSP 回读差异过大时告警。sink 不支持绝对音量时只告警并以本机增益为准。入站音量不回传，避免环路。本地按键步进 1dB（见 `docs/audio.md` §2）。
- TG 初始化后必须调用 `esp_avrc_tg_set_psth_cmd_filter()` 声明支持的媒体键（PLAY/PAUSE/STOP/FORWARD/BACKWARD/FAST_FORWARD/REWIND）。Bluedroid 默认对所有 passthrough 回复 `NOT IMPLEMENTED`，不设置过滤器时 `ESP_AVRC_TG_PASSTHROUGH_CMD_EVT` 根本不会到达应用回调，表现为遥控器按键完全无反应。
- main.c 回调：PLAY 仅当**已暂停**时恢复；PAUSE 仅当**播放中**时暂停；STOP 停止；NEXT/PREV 投递到队列，由 LVGL 任务调用 `player_next()/player_prev()` 切歌（空闲时忽略），避免在 BT 任务里直接改播放器索引状态。

## 6. 与其它模块接口

```text
audio.c：   hw_audio_write_pcm() 内按路由分发 → 蓝牙走 bluetooth_audio_write_pcm()，
            喇叭走 I2S 环形；采样率变更同时通知 bluetooth_audio_set_sample_rate()
main.c：    bluetooth_audio_init() 启动时调用；AVRCP 回调注册（媒体键 → player，
            音量 → hw_audio_set_avrc_volume）
ui.c：      蓝牙页刷新设备列表/配对状态/连接名；蓝牙页 BT 总开关 → set_enabled/disable
```

## 7. 已知限制

- 源角色一次只能连一台 sink。
- 扫描为 GAP inquiry，范围/速度受蓝牙射频环境限制。
- SBC 编码 CPU 开销随 44.1kHz 固定，重采样在内部完成。
- SBC bitpool 上限 **33**（`BT_SBC_MAX_BITPOOL`，44.1kHz joint stereo ≈ 229 kbps）。已从最初的 64 逐级下调（64 → 53 → 45 → 33）以消除弱 sink 上的 L2CAP 拥塞与爆音；现在也可在设置里切到 45/53。另新增动态自愈兜底：`main.c` 的日志过滤钩子在捕获 `is_cong_cback_context` 时调用 `bluetooth_audio_note_congestion()`，累计 50 次且过 15s 冷却后由定时器上下文执行 SUSPEND→CHECK_SRC_RDY→ACK→START 重启 A2DP 流，避免日志回调里直接改协议状态。
- 该上限现在可在**设置 → 音频 → 蓝牙音质**里切换（预设 稳定/33、均衡/45、高质/53，持久化到 NVS，下次蓝牙连接生效）。驱动层经 `bluetooth_audio_set_bitpool()` 改写 A2DP SEP 的 `max_bitpool`；UI 不在蓝牙页时只储值，进入蓝牙页拉起栈时才应用。
