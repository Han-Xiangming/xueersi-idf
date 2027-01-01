# 小喵掌机 音频输出说明

> 本文档为**实现现状说明**（随代码更新）：`components/drivers/audio/audio.c` 的 I2S 输出链路、DSP 链、音量模型与双路由。

## 1. 硬件链路

```text
MP3 解码（helix） ──> hw_audio_write_pcm() → 按路由分发
 ├─ 蓝牙已连接 + 开启 → 音量（~5ms 平滑，全频段）→ bluetooth_audio_write_pcm() → BT 环形缓冲(128KB) → A2DP
 └─ 喇叭 → 800Hz 保护高通 → 心理声学低频谐波增强 → 音量（平滑）→ 响度低音架 → ReplayGain/主增益 → 双频段 DRC（400Hz 分频，各段软拐点压缩）→ 硬顶棚 → (L+R)/2 单声道下混 → 复制到 L/R 两个 slot → xRingbufferSend() 送 PCM 环形缓冲
                                       → DMA writer 任务 → i2s_channel_write() → I2S(MAX98357)
```

- 输出 DAC：MAX98357 单声道 Class-D，I2S 标准模式（16-bit stereo slot），引脚 BCLK=32 / LRC=15 / DIN=21，无 MCLK。MAX98357 的 `SD_MODE` 可选左/右/(L+R)/2；固件在喇叭路径统一做 `(L+R)/2` 下混并把同一 mono 样本写进两个 slot，因此不依赖板上 `SD_MODE` 接法，左右声道交替的音源也不会听成静音。蓝牙路径保留完整立体声。
- 蓝牙输出：A2DP Source，SBC 编码由 Bluedroid 完成（见 `docs/bluetooth.md`）。
- **路由互斥**：蓝牙连接时只走蓝牙，I2S 不喂数据（喇叭静音），解码任务由 BT 环形缓冲的阻塞发送单一时钟驱动，避免双时钟漂移丢音。
- **环形缓冲 + 独立 DMA writer 任务（无 ADF 中间层）**：MP3 解码任务在 DSP 后把 PCM 推入一个 32KB 的 FreeRTOS 字节环形缓冲（`xRingbufferSend()`，100ms 有界超时，满则阻塞——天然背压；~186ms @44.1kHz，叠加 DMA 的 ~279ms 共 ~465ms 生产者停摆裕量，可吸收一次 SD 读重试退避）；一个专用 writer 任务（`i2s_wr`，优先级 8，绑 Core 1，高于同核 `lvgl` 的 7）独立地从 ring 取出 PCM 喂 `i2s_channel_write()`。I2S DMA（12×1024 帧，`auto_clear`）即抖动缓冲，writer 任务按硬件时钟定速取走 ring 中的数据——解码快则 ring 背压堵住解码，解码慢则 writer 发数字静音填空，解码与 DMA 不会互相跑飞。
- **通道常驻与无缝切换（由 writer 任务控制）**：`i2s_std` 频道在 `hw_audio_init()` 时启用一次并**永不主动停钟**；暂停/曲间（`player_active=false`）、整段停止（`hw_audio_park()`）、蓝牙路由都**不再** `i2s_channel_disable()`，只由 `i2s_seam_rearm()` 用 1KB 静音块循环**写满整圈 DMA 描述符环**（实测 49104 B，约 280ms）后阻塞等待——BCLK/LRCLK 持续输出零帧，功放看不到被撕裂的时钟序列（BCLK 在而 LRCLK 停/迟到是 MAX98357 锁死 DC 的触发条件）。唯一允许停钟的是受控 L2 重建事务（停钟 `AUDIO_REBUILD_GAP_MS`=100ms，再 open→预载全零→enable）。硬切换前还有 64 阶 Q15 余弦表的 20ms 淡出，避免直接丢弃旧 PCM 产生 click；park 排空改为 20ms 分步循环。所有 I2S 通道操作都收敛到唯一 writer 任务内部，天然串行，无需互斥锁；跨任务停止安全。

## 2. 音量模型

| 概念 | 说明 |
| ---- | ---- |
| 百分比 0..100 | UI 层音量（`hw_audio_get/set_volume`），NVS 持久化 |
| 每路由独立槽位 | 喇叭与蓝牙各一个（`hw_audio_set/get_speaker_volume`、`hw_audio_set/get_bt_volume`）；`hw_audio_get/set_volume` 操作**当前生效路由**的槽位，路由切换时 `hw_audio_set_route()` 切换生效槽位 |
| dB 锥度 | `gain_dB(v) = (v/100 - 1) × 40dB`，0dB@100%、0% 硬静音；dB 对百分比线性，故定 dB 步进 = 定百分比步进，每 1% = 0.4dB。**两路由同深度 0..-40dB**：蓝牙路由现由本机完成全部衰减，sink 固定在满绝对音量（127/127），低端不再叠加 sink 的 AVRCP 静音区（旧方案 12dB 本地 trim + 百分比线性镜像到 0..127，sink 按自身曲线解释 0..127，低于 10% 时镜像值 13/127→8/127 落入 sink 近静音区，每按一档掉 4~5dB） |
| 按键步进 | UI 侧 **1dB/按**（两路由一致），经 `hw_audio_volume_step_db()` 在 dB 域步进后取整回百分比；1dB 为人耳 JND，每按可闻且近静音可精细微调，1 档 ≈ 旋钮 2.5%；按住加速见 `docs/ui.md` §4 |
| 增益表 | 初始化时预计算一张 0.1dB Q15 线性增益表：**401 项**（0..-40dB，`s_vol_tab`，两路由共用），运行时零浮点；AVRCP 0..127 满刻度走该表，每步 ≈ 0.31dB（40/127） |
| 平滑 | 一阶 **~5ms** 时间常数（`VOL_SMOOTH_A_Q15`）线性渐变到目标，避免音量突变爆音（点击）；路由切换/换曲时增益快照直达 |

- **路由切换**（喇叭⇄蓝牙）：由调用方通过 `hw_audio_set_route()` 完成，内部切到新路由的音量槽位并更新 `s_volume`，再 `audio_dsp_reset()` 清空滤波历史，`s_vol_gain_sm` 快照直达（不淡入），写入侧平滑掩盖切换瞬间。
- **AVRCP 绝对音量**（0..127）：`hw_audio_set_avrc_volume()` 按 0..127 满刻度查共用 0.1dB 表（每步 ≈ 0.31dB，满量程 40dB），写蓝牙槽位并更新百分比视图（映射 `((v×100)+63)/127`）。出站方向不再镜像本机百分比，而是把 sink 固定在 127/127（见 `docs/bluetooth.md` §5）。

## 3. DSP 链（喇叭路由，逐样本）

```text
800Hz 保护高通 → 心理声学低频谐波增强 → 主音量（~5ms 平滑) → 响度低音架（800Hz，boost 0→+9dB 随音量下降） → ReplayGain → 主增益 → 双频段 DRC → 硬顶棚
```

- **顺序约束（响度架必须在主音量之后）**：响度架最多回补 +9 dB，若跑在满刻度上（= 音量衰减之前）其输出会顶破 int16 并被硬钳削波；且补量随音量下降而增大，**削波量随旋钮位置变化**——调小音量时声音发毛/失真、调大后又恢复正常。音量前置后 `g×(1+boost) ≤ 1` 对任意音量成立，架永远不再削波；限幅器之前全是线性环节，**频响逐位不变**（`g×(y+b·lp(y)) ≡ g·y + b·lp(g·y)`）。

- **喇叭保护高通**：板载喇叭为手机跑道型小单元（有效 ~800Hz..8kHz，谐振峰值 850..920Hz）。每声道一阶 DC 阻断高通，截止频率 800Hz（`SPEAKER_HPF_FC_HZ`），Q15 递归系数仅采样率变化时重算：

  ```text
  y[n] = (x[n] - x[n-1]) + lambda × y[n-1]
  lambda = cos(w) - sqrt((1-cos(w)) × (3-cos(w))),  w = 2π·fc/fs
  ```

  滤除 DC 偏移与深低音，避免扬声器振膜无效行程与失真。
- **心理声学低频谐波增强**：喇叭物理上放不出 20–200 Hz 基频，直接推低频只会白吃 ±0.22 mm 行程。按小喇叭行业通用做法（Waves《8 Tips for Great Sounding Mixes on Small Speakers》），改为从 800 Hz 高通后的残余低中频里生成 2/3 次谐波，让低音通过泛音在 1–2 kHz 高效区被“脑补”出来。实现：一阶 LP（800 Hz）提取残余 → ×8 工作点 → 三次方轻饱和 `s = a - k·a³`（`k=2048` Q15）→ 缩回后按 `mix=8192` Q15 回注到主路（在音量之前，随音量同步衰减）。参数由整链逐位仿真选定：重低音测试信号 RMS +11%、1–2 kHz 能量 +11%、削波占比 0；可听区 THD < 3%，符合“温和”取向。换曲/路由切换时 `audio_dsp_reset()` 清空 LP 历史。
- **响度补偿（低音架）**：低音量时人耳对低频不敏感，一阶低通（`SPEAKER_LOUDNESS_FC_HZ=800Hz`，贴合跑道单元可用频段下沿）与主路并联，回加量 `boost(v) = 10^(dB/20) - 1`，`dB = (1 - v/100) × 9dB`——满音量 0dB，最小音量 +9dB，安静播放时补足低音。
- **双频段 DRC / MBC（替代旧的单段 ∞:1 软限幅）**：旧的峰值归一化把所有频率一起压死（热轨中高频被压 2.4 dB、且是硬拐点突变）。现改为 400 Hz 互补分频（`low = 一阶LP`，`high = x - low`，`low+high` 精确重构 x，分频点无梳状滤波），每频段独立峰值包络 + 独立 Q15 平滑增益，查表来自**软拐点(knee 6 dB)增益曲线**，按包络 log2 索引（16 步/倍频程，无运行时浮点）：

  | 频段 | 阈值 | 压缩比 | 增益下限 | 作用 |
  | ---- | ---- | ------ | -------- | ---- |
  | <400 Hz | −20 dBFS | 4:1 | −12 dB | 抑制吃 ±0.22 mm 行程的低频，实测该段压约 2 dB |
  | >400 Hz | −6 dBFS  | 3:1 | −24 dB | 温和控制可听段动态，实测仅压 0.3 dB，基本透明 |

  增益起音 `DRC_ATT_Q15` ~0.3 ms、释放 `DRC_REL_Q15` ~30 ms（包络释放 ~100 ms），比旧限幅更不易泵动；**硬顶棚 `LOUD_LIMIT_CEIL`=−2.5 dBFS 保留在两段重组之后**作最后防线，满幅白噪声实测输出严格 ≤24576，无溢出/削波。参数用完整链路（HPF→音量→响度架→DRC）逐位仿真在重低音热曲上选定：更狠的 −24 dBFS/6:1 会削掉 5.5 dB 低频且小喇叭听不出差别，故弃用。ALC 未加——ReplayGain 已做按曲目响度归一化，ALC 会抹平音乐动态；MBC 仅两频段，因 800 Hz 高通已切除更低频，多频段收益有限。
- 换曲/路由切换时 `audio_dsp_reset()` 清空全部滤波历史（两个频段的包络归零、增益回 0 dB，新曲首帧不被上一曲的峰值压制）。

## 4. 解码/输出解耦（防爆音与欠载）

```text
环形缓冲：hw_audio_write_pcm() 就地 DSP → xRingbufferSend() 送 32KB PCM ring（100ms 有界超时，背压阻塞）
  DMA writer 任务（i2s_wr，优先级 8 / Core 1）→ i2s_channel_write() 喂 I2S DMA（12×1024 帧 ≈ 279ms @44.1kHz，auto_clear 欠载自动静音）
  解码任务被 ring 背压钉在硬件时钟附近（ring 满则阻塞解码；ring 空则 writer 发静音，绝无超前）
```

- 停止/暂停：`hw_audio_set_player_active(false)` 声明播放器不再写数据，解码任务下一帧写返回 `AUDIO_WRITE_ABANDONED` 即时静音；writer 丢弃队列 PCM 后进入空闲分支（条件：`BT 路由 || s_parked || !s_player_active`）：暂停/boot 空闲直接阻塞在任务通知上（不写零、不 re-arm，`auto_clear` 随描述符退休自动清零，避免每 20ms 写 1KB 造成的 `TX starved` 秒级刷屏与暂停时的 ~280ms 重写突发），park/BT 路由则先 `i2s_seam_rearm()` 全环静默重写再阻塞；唤醒由 flush 或 `hw_audio_set_player_active(true)` 的通知触发。**通道保持 RUNNING，BCLK/LRCLK 不停**。
- **链路自愈（分级，非硬件策略）**：所有 I2S 写入经 `i2s_write_bounded()` 返回枚举 OK/SHORT/MISALIGNED/TIMEOUT/DISABLED，4 字节帧对齐契约；短写不清零失败计数、错位立即置 `s_link_dirty`；`on_sent`/`on_send_q_ovf` 回调（IRAM_ATTR，READY 时注册）统计 TX EOF 与 `on_send_q_ovf`；`on_send_q_ovf` 按驱动真实语义（**欠载/写端落后**，非损坏）只计数并限频（1s）告警，绝不触发重建或重启。恢复分级：**L0** 一整个 500ms 窗口无 EOF 只做一次补零宽限并观察下一窗口；**L1** `i2s_seam_rearm()` 全环零覆盖（不停钟）；**L2** `audio_recover_link()` 受控重建——先置 `s_link_rebuilding`（写端快速返回 `AUDIO_WRITE_STALLED`）并清 ring，teardown → **100ms** BCLK/LRCLK 低电平 → 重新创建/初始化 → `i2s_channel_preload_data()` 预载并校验**驱动实际环大小**（`i2s_channel_get_info()` 读回 `total_dma_buf_size` = 12×4092 = 49104 B）的零帧 → enable，失败重试一次；两次重建至少间隔 5s，60s 窗口内最多 3 次；**L3** 超出窗口或重建失败则 `s_audio_degraded=true`：关闭通道、`audio_park_dout()` 把 DIN(GPIO21) 从 GPIO matrix 摘出并拉低（`i2s_del_channel()` 只清预留不拆路由）、写端得到 STALLED/解码中止、**绝不自动 `esp_restart()`**，主循环弹一次「音频异常，请重启」提示；手动重启（START+MENU 或断电）是唯一复位。**首次 open/enable 捕获基线**：环大小（`s_i2s_ring_base_bytes`）与 BCLK/SCLK（`s_i2s_bclk_base_hz`/`s_i2s_sclk_base_hz`），后续任何一次 open/enable 回读不一致（`get_info` 失败回落到编译期上界、时钟源回退等）即置 `s_baseline_bad` 并判 L2（重建后仍不一致则保持 dirty，受窗口上限约束最终 L3）。每次故障由首个检出的检测器记录原因码 `audio_link_fault_t`（`write_stall`/`short_write`/`seam_incomplete`/`eof_stall`/`ring_mismatch`/`clock_mismatch`/`too_many_rebuilds`/`rebuild_failed`），重建成功后清除。`stats` 输出 `short`/`tx_eof`/`q_ovf`/`rebuilds`/`degraded` 以及 `i2s(ring bclk sclk degraded fault=<code>:<name> last_rebuild_s=<uptime s>)` 供现场取证。编译期时钟源开关 `AUDIO_I2S_CLK_SRC_APLL`（当前默认 1 = APLL，44.1 kHz×256=11.2896 MHz 整数合成，消除 PLL_F160M 小数分频抖动；置 0 回 PLL；需实测 BT/WiFi 共存与功耗，禁止运行期切换）。
- **flush 代际确认**：切歌/重播的 flush 由 `s_flush_req_gen` / `s_flush_done_gen` 代际计数确认，调用方等 `done >= req`；`hw_audio_flush_wait()` 上限 **1200ms**、每 20ms 轮询并 `esp_task_wdt_reset()` 喂狗，覆盖 park 排空 ~350ms + park re-arm ~286ms + fade 20/30ms + switch re-arm ~286ms（约 950ms）。writer 仅在无更新请求时清标志，避免超时残留 token 吞掉新曲头部；park 排空遇 `!s_parked || s_flush_req` 提前退出，修复快速 stop→play 卡在排空的问题。**曲内 seek**（`player.c: seek_to_permille()`）走 `hw_audio_pipeline_seek()`：ring 中旧位置 PCM 先 30ms 余弦淡出（`s_fade_cos_q15`）再丢弃，随后全环静音重写；`s_flush_fadeout` 置 `s_fadein_pending`，writer 对下一段真实 PCM 做 30ms 余弦淡入，避免新位置首帧从静音跳起（硬切歌 `hw_audio_pipeline_switch()` 仍为 20ms 淡出/淡入）。旧行为使用软 flush 直接把波形切成静音，阶跃激起扬声器 ~5kHz 谐振咔哒（实机录音已确认）。
- **采样率处理（软件重采样，不重建通道）**：I2S 通道在初始化时以**单一固定速率**（`AUDIO_DEFAULT_RATE`，当前 44100 Hz）创建并启用一次，之后整段会话**绝不因采样率变化**而 disable/rebuild（接缝 re-arm 是独立路径，见上）。解码任务每曲首帧调用 `hw_audio_set_sample_rate()` 仅记录解码器的原生码率；**当前生效路由在 `hw_audio_write_pcm()` 里惰性同步该码率**：喇叭路径在源速率变化时（每曲目首帧 / 路由切回）先做 `(L+R)/2` 单声道下混，再用 **SpeexDSP 定点单声道重采样器**（8-tap 窗化 sinc，`RESAMP_QUALITY=0`，重置接缝历史，同速率曲库直接旁路，零开销）重采样到固定速率，最后复制成双声道进入原有 DSP 链；重采样是线性系统，先下混与后下混等价（定点舍入差 ≤1 LSB），单声道 + q0 把 48 kHz→44.1 kHz 的重采样 CPU 降到原双声道 q1 的约 1/4，消除稳态 I2S 欠载。BT 路径在写前同步 `bluetooth_audio_set_sample_rate()` 并保持立体声。两者都由解码任务单独改动，路由切换不会释放喇叭重采样器或让 BT 停留在默认 44.1 kHz，避免切蓝牙/切回后变调。这样曲目接缝处的换速只是一次重采样，不触碰 I2S 通道——彻底消除了"运行通道 disable→enable"这一会卡死 ESP32 DMA 的 out-link stop/start（即"首曲有声、之后整片无声、仅 I2S 受影响"的失败模式：随机/单曲循环选到不同码率文件时原本会在接缝触发通道重建）。正常情况下变调问题不存在：重采样保证音高正确，且 DSP 链系数始终按固定 I2S 速率计算。已知降级：若 SpeexDSP 重采样器初始化失败（内存不足或非法码率），当前实现会旁路重采样并以原码率写入固定 I2S 速率，此时该曲会**变调**并打印 `speex resampler init failed` 错误日志——这是明确的兜底取舍（宁可变调也不静默无声），不是正常路径。i2s_std 通道在初始化时启用并常驻，采样率变化不重建；接缝的 disable/enable 只由 writer 内的 `i2s_seam_rearm()` 执行，无自愈逻辑，DMA 真卡死只能 terminate+reinit（当前未实现，须避免该路径）。
- **播放时钟对齐（取舍说明）**：MP3 解码速率精确而 I2S BCLK（APLL 派生）仅 ppm 级精度，旧架构用 ring+feed+插样主动抵消漂移；新架构（ringbuf + 独立 writer 任务）下该漂移由 DMA 吸收，最坏表现为长时间播放中偶发一次约几十 ms 的欠载静音（`auto_clear` 兜底、自恢复），远轻于旧架构概率性整首无声。
- **通道生命周期**：通道在 `hw_audio_init()` 时预载完整零帧（实测环 49104 B）后启用并常驻；暂停/boot 空闲直接阻塞（`auto_clear` 清零），park、蓝牙路由与切歌/重播由 `i2s_seam_rearm()` 做「全环静默重写」（约 280ms），不是采样率重建。唯一停钟点是受控 L2 重建事务（100ms 停钟 + 预载 + enable）与 L3 降级后的关闭。全部 I2S 通道操作（enable/disable/预载/写 ring/重建）都收敛到唯一的 DMA writer 任务内部，天然串行，无需互斥锁；跨任务停止安全。
- 蓝牙路由时 I2S 通道保持 RUNNING 输出零帧（见 §1），蓝牙侧由 A2DP 流控自行定钟。
- **回归约束（禁止项，改音频链路时必须遵守）**：除 `audio_close_channel()`（仅 L2 重建 / L3 降级使用）外，任何路径不得调用 `i2s_channel_disable()` / `i2s_channel_enable()`，禁止在暂停/停止/切歌/BT 路由上停钟；禁止运行期 `i2s_channel_reconfig_std_mode()` / `i2s_channel_reconfig_std_clock()` 或切换时钟源（APLL 仅编译期开关 `AUDIO_I2S_CLK_SRC_APLL`、当前默认 1），整段会话固定 44.1 kHz；禁止引入 legacy `i2s_read` / FIFO 寄存器访问（工程内只走 i2s_std TX DMA）；预载/覆盖/校验一律使用 `i2s_channel_get_info()` 读回的真实环大小 `s_i2s_ring_bytes`（49104 B，而非 48 KB 编译期上界），并与首次 open/enable 捕获的环/时钟基线比对，不一致判 L2（不得忽略回读差异）；`on_send_q_ovf` 只计数，绝不作为重建/重启判据；L3 降级必须 `audio_park_dout()` 拉低 DIN，且该路径之后不得再重新打开通道；任何长循环（seam rearm、预载、重建停钟等待）必须递增 `s_writer_beat`；非硬件策略下不得自动 `esp_restart()`（L3 降级后由用户手动重启）。

## 5. 接口摘要

```text
components/drivers/audio/audio.c
  hw_audio_init()                        I2S 初始化 + 音量表 + DSP 系数 + 启动 DMA writer 任务（通道常驻）
  hw_audio_set/get_volume(pct)           当前生效路由的音量 0..100
  hw_audio_get_volume_steps()/step()     当前路由档位总数 / 当前档位（两路由均 40 档，UI 显示 N/40）
  hw_audio_get_volume_step_db()          当前路由每档 dB（两路由均 1.0，UI 按键步进用）
  hw_audio_set/get_speaker_volume(pct)   喇叭路由音量槽位（NVS 恢复用）
  hw_audio_set/get_bt_volume(pct)        蓝牙路由音量槽位
  hw_audio_set_bt_volume_change_cb(cb)   本机 BT 音量变化 → AVRCP CT 推送 sink（不入站回声）
  hw_audio_set_avrc_volume(v)            AVRCP 绝对音量 0..127（写蓝牙槽位）
  hw_audio_set_master_gain_db()/get()    全局前置增益 -12..+12 dB（两路由共用）
  hw_audio_set_track_gain_db(dB)         每曲 ReplayGain（两路由通用）
  hw_audio_set_route()/set_route_change_cb()  显式路由切换与切换完成回调
  hw_audio_set_sample_rate(hz)           记录解码器原生码率（写入路径按当前路由惰性同步，采样率变化不重建通道）
  hw_audio_set_player_active(bool)       MP3 播放器声明 I2S 总线归属（释放后不关通道，靠静音填充；真正停止由 hw_audio_park()）
  hw_audio_pipeline_flush()/switch()/seek() 接缝 flush / 硬切歌 / 曲内 seek（静默重写 + re-arm；switch 20ms、seek 30ms 余弦淡出 + 下一段 PCM 同长度淡入）
  hw_audio_pending() / drain_blocking()  查询 PCM 环余量 / 等待 DMA 尾音排净
  hw_audio_is_playing()                  解码任务持有总线且 I2S 真正在出声（电池补偿用）
  hw_audio_write_pcm(frames,n)           就地 DSP 后推入 32KB PCM 环形缓冲（或送 BT 路由），由 writer 任务喂 DMA
```
