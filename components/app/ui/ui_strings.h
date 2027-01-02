#pragma once

/* Centralized UI string table.
 *
 * All user-facing text lives here so wording can be tuned in one place and,
 * later, swapped for another language (the macros are the i18n seam). Keep the
 * values short to fit the 320 px screen at 16 px font.
 * Bluetooth strings are centralised in the BT section below. */

/* --- Settings menu labels --- */
#define UI_STR_SET_VOL        "音量"
#define UI_STR_SET_GAIN       "总音量补偿"   /* was 总增益 (engineering term) */
#define UI_STR_SET_BACKLIGHT  "背光"
#define UI_STR_SET_STANDBY    "息屏"
#define UI_STR_SET_RESCAN     "刷新播放列表" /* was 重建播放列表 (sounded destructive) */
#define UI_STR_SET_RESET      "恢复出厂设置" /* was 重置NVS (internal jargon) */
#define UI_STR_SET_CLEAR_PROG "清除阅读进度"
#define UI_STR_SET_AUTOPAUSE  "路由变更暂停"
#define UI_STR_SET_BT_BITPOOL "蓝牙音质"   /* SBC bitpool 预设：稳定/均衡/高质 */

/* --- Settings value / action feedback --- */
#define UI_STR_NEVER      "永不"
#define UI_STR_CACHE_YES  "有缓存"
#define UI_STR_CACHE_NO   "无缓存"
#define UI_STR_RESTORE    "按A还原"
#define UI_STR_RESCANNING "刷新中..."   /* was 重建中... */
#define UI_STR_RESETTING  "重置中..."
#define UI_STR_STOP_FIRST "请先停止播放"
#define UI_STR_CLEAR_A    "按A清除"
#define UI_STR_CLEARED    "已清除进度"
#define UI_STR_SET_REPEAT "循环模式"   /* settings row: 列表/单曲/随机 */
/* Destructive settings actions: first A arms the row, second A executes. */
#define UI_STR_CONFIRM      "再按确认"
#define UI_STR_HINT_CONFIRM "再按A确认  B:取消"

/* --- Player panel controls --- */
#define UI_STR_PREV        "上一曲"
#define UI_STR_PLAY        "播放"
#define UI_STR_NEXT        "下一曲"
#define UI_STR_STOP        "停止"
#define UI_STR_LOOP        "循环"
#define UI_STR_PICK_MUSIC  "去选歌" /* idle panel primary action */
#define UI_STR_REPEAT_ONE    "单曲"
#define UI_STR_REPEAT_LIST   "列表"
#define UI_STR_REPEAT_RANDOM "随机"
#define UI_STR_PAUSE       "暂停"
#define UI_STR_RESUME      "继续"

/* --- Player state / action feedback --- */
#define UI_STR_PLAYING       "正在播放"   /* was 播放中 (unify with 已/未 pattern) */
#define UI_STR_PAUSED        "已暂停"
#define UI_STR_NOT_PLAYING   "未播放"
#define UI_STR_STOPPED       "已停止"
#define UI_STR_LOOP_ONE      "已切换为单曲循环" /* was 已切换单曲循环 */
#define UI_STR_LOOP_LIST     "已切换为列表循环" /* was 已切换列表循环 */
#define UI_STR_LOOP_RANDOM   "已切换为随机循环" /* was 已切换随机播放 */

/* --- Source pickers / status --- */
#define UI_STR_SEL_MUSIC  "选择播放列表" /* was 选择来源 / 选择播放来源 */
#define UI_STR_SEL_EBOOK  "选择书籍"     /* was 选择阅读来源 */
#define UI_STR_LOADING    "加载中..."

/* --- Hints (spaced + expanded verbs for readability; direction keys use the
 *      ← → ↑ ↓ glyphs added to the font subset in P2) --- */
#define UI_STR_HINT_NAV        "↑↓ 选择  A 进入  B 返回"
#define UI_STR_HINT_NAV_LR     "↑↓ 选择  A 进入  ←→ 设置  B 返回"
#define UI_STR_HINT_PANEL      "←→选 ↑↓音量 A确认 B关闭"
/* Floating-panel seek mode: Select toggles it, ←→ nudges ±10 s, A finishes. */
#define UI_STR_HINT_PANEL_SEEK "←→ 快退/快进10秒 A完成 Select退出"
/* Player seek-bar hints (←→切歌, ↑↓音量/选择, A播放/暂停/继续, Select循环). */
#define UI_STR_HINT_SEEK_PLAY  "←→ 切歌  ↑↓ 音量  A 暂停  Select 循环"
#define UI_STR_HINT_SEEK_PAUSE "←→ 切歌  ↑↓ 音量  A 继续  Select 循环"
#define UI_STR_HINT_SEEK_IDLE  "←→ 切歌  ↑↓ 选择  A 播放  Select 循环"
#define UI_STR_HINT_EBOOK_OPEN "↑↓ 选择  A 打开  B 返回"

/* --- Bluetooth page (centralised from ui_pages_bt.c literals) --- */
#define UI_STR_BT_LABEL      "蓝牙"
#define UI_STR_BT_POWER_ON   "蓝牙开"
#define UI_STR_BT_POWER_OFF  "蓝牙关"
#define UI_STR_BT_OFF        "蓝牙已关闭"
#define UI_STR_BT_ON         "开"
#define UI_STR_BT_SWITCH_OFF "关"
#define UI_STR_BT_SCAN       "扫描中..."
#define UI_STR_BT_CONNECTED  "已连接"
#define UI_STR_BT_PAIRING    "配对中"
#define UI_STR_BT_PAIRFAIL   "配对失败"
#define UI_STR_BT_NODATA     "无设备"
#define UI_STR_BT_DEVICES    "个设备"
#define UI_STR_BT_PAIRCODE   "配对码"
#define UI_STR_BT_RETRY      "重试中"
#define UI_STR_BT_OFF_HINT   "A开关 B返回"
#define UI_STR_BT_ON_HINT    "↑↓选 A开关/连接 Select扫描 B返回"
#define UI_STR_BT_CONN_HINT  "A断开 B返回"
#define UI_STR_BT_PAIR_HINT  "配对中... B返回"
#define UI_STR_BT_LINK_HINT  "连接中... B返回"
#define UI_STR_BT_FAIL_HINT  "A重试 B返回"
#define UI_STR_BT_SCAN_HINT  "Select扫描 B返回"
