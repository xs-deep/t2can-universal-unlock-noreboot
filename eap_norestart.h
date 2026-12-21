// ─────────────────────────────────────────────────────────────
// TLSSC 0x331 断电免重启（eapnr8 · T2CAN 混合版）
//
// 综合以下开源实现：
//   · baicyber/t2can-no-reboot（tlssc_replay.h）
//       —— 上电即开 60 s 窗口、10 Hz 补发、600 帧上限、NVS 缓存
//   · CARyanChan/P4can-universal-noreboot（eapnr4）
//   · Kaiser-DMr/p4can-firmware-ban-reboot-fix（eapnr5 根因分析）
//       —— 车端 0x331 出现只让位不结束窗口；0x331 静默 ≥6 s 才恢复补发，避免交替注入
//   · VictorHall6055/P4can-universal-noreboot-plus（tlssc_norestart.h）
//       —— 上电必开窗、前 5 s 20 Hz 抢占、事件重开窗、读改回发成功才让位、
//          只走 CAN B 不依赖 CAN A
//
// 状态机：
//   1) 上电 CAN B 就绪 + 缓存有效 + 前提满足 → 开窗 60 s；前 5 s 20 Hz，之后 10 Hz；
//      单窗口最多 600 帧。
//   2) 重开窗（不限总次数，但每次都是真实事件，并受 60 s / 600 帧 / 总线活跃约束）：
//        · CAN B 静默 ≥6 s 后恢复（车辆唤醒）
//        · 0x331 静默 ≥6 s 后重新出现（车机重启 / 再唤醒）
//        · CAN TX recovery epoch 变化（总线恢复）
//        · canRecoveryWakeCount 增加（恢复监督器判定车辆唤醒）
//        · 用户打开开关或前置开关从不满足变为满足
//   3) 让位：车端 0x331 在 6 s 内且逐帧读改回发成功（echoOk=true）→ 只让位，不结束窗口；
//      读改回发失败（回发被屏障/准入挡住、CAN 未就绪）→ 补发立即接管；
//      0x331 静默 ≥6 s → 自动恢复补发。
//   4) 总线 1 s 内没有报文时不发送，绝不向休眠中的总线补发。
//   5) 缓存 0x331 更新后标记 dirty，由 loop() 的 eapNrService() 限流写 NVS（≤每 60 s 一次），
//      不再只在第一次落盘，也不在 CAN 任务里写 flash。
//   6) 0x331 只走 CAN B（TWAI）；发送条件不要求 mcpReady（CAN A 是否就绪不影响补发）。
// ─────────────────────────────────────────────────────────────
#pragma once
#include <esp_system.h>

#define EAP_NR_NS          "eapnr"
#define EAP_NR_KEY_ON      "on"
#define EAP_NR_KEY_FRAME   "frame6"   // 缓存 0x331 载荷（hex，长度 2..16 字符）
#define EAP_NR_KEY_LEGACY  "frame"    // eapnr1/2 写的 8 字节缓存，启动时删除

#define EAP_NR_WINDOW_MS          60000u
#define EAP_NR_PERIOD_MS            100u
#define EAP_NR_FAST_PERIOD_MS        50u   // 前 5 s 20 Hz 抢占
#define EAP_NR_FAST_MS             5000u
#define EAP_NR_MAX_FRAMES            600u
#define EAP_NR_STOCK_QUIET_MS       6000u  // 车端 0x331 静默这么久才恢复补发
#define EAP_NR_STOCK_GAP_MS         6000u  // 0x331 静默这么久后重现 = 车机重启
#define EAP_NR_BUS_IDLE_REARM_MS    6000u  // CAN B 静默这么久后恢复 = 车辆唤醒
#define EAP_NR_ASLEEP_MS           10000u
#define EAP_NR_BUS_ALIVE_MS         1000u  // 总线 1 s 内有报文才算“车醒着”
#define EAP_NR_TICK_GAP_MS           500u
#define EAP_NR_PERSIST_INTERVAL_MS 60000u  // NVS 缓存落盘限流

enum : uint8_t {
  EAP_NR_ARM_NONE = 0,
  EAP_NR_ARM_BOOT = 1,
  EAP_NR_ARM_WAKE = 2,
  EAP_NR_ARM_STOCK_GAP = 3,
  EAP_NR_ARM_EPOCH = 4,
  EAP_NR_ARM_ENABLE = 5,
};
enum : uint8_t {
  EAP_NR_END_NONE = 0,
  EAP_NR_END_DISABLED = 1,
  EAP_NR_END_TIMEOUT = 2,
  EAP_NR_END_MAX = 3,
};

static portMUX_TYPE eapNrMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool eapNrEnabled = true;

static uint8_t eapNrFrame[8] = {};
static volatile uint8_t eapNrFrameLen = 0;
static volatile bool eapNrFrameValid = false;
static volatile bool eapNrPersisted = false;
static volatile bool eapNrPersistDirty = false;
static uint32_t eapNrLastPersistMs = 0;

static bool eapNrPowerOnBoot = false;
static volatile bool eapNrAsleep = false;
static uint32_t eapNrQuietSinceMs = 0;
static uint32_t eapNrLastTickMs = 0;
static uint32_t eapNrLastRxCount = 0;
static uint8_t eapNrResetReason = 0;

static volatile uint32_t eapNrWakeCount = 0;
static volatile uint32_t eapNrWakeRearms = 0;
static volatile uint32_t eapNrWindows = 0;
static volatile uint32_t eapNrArmedMs = 0;
static volatile uint16_t eapNrBurst = 0;
static volatile bool eapNrIdleLatched = false;
static volatile bool eapNrStockGapArmed = false;
static volatile uint32_t eapNrEpochSeen = 0;
static volatile uint32_t eapNrWakeCountSeen = 0;
static volatile bool eapNrArmRequest = false;
static bool eapNrCanArmPrev = false;
static volatile uint8_t eapNrArmReason = EAP_NR_ARM_NONE;

static volatile uint32_t eapNrStockRx = 0;
static volatile uint32_t eapNrStockMs = 0;
static volatile uint32_t eapNrBusRxCount = 0;
static volatile uint32_t eapNrLastBusMs = 0;
static volatile uint32_t eapNrReplayOk = 0;
static volatile uint32_t eapNrReplayFail = 0;
static volatile uint32_t eapNrReplayBusy = 0;
static volatile uint32_t eapNrReplaySkip = 0;
static volatile uint32_t eapNrStockYield = 0;
static volatile uint32_t eapNrEchoOk = 0;
static volatile uint32_t eapNrEchoFail = 0;
static volatile uint32_t eapNrLastReplayMs = 0;
static volatile int16_t eapNrLastErr = 0;
static volatile bool eapNrLastEchoOk = false;
static volatile bool eapNrStockHold = false;

// 由 CAN B 接收路径调用：每收到一帧就记一次总线活动。
static inline void eapNrNoteBusRx() {
  if (eapNrBusRxCount != 0xFFFFFFFFu) eapNrBusRxCount++;
}

// 由 doInjectTlsscRestore() 的结果调用：逐帧读改回发是否成功。
static inline void eapNrNoteEcho(bool ok) {
  eapNrLastEchoOk = ok;
  if (ok) {
    if (eapNrEchoOk != 0xFFFFFFFFu) eapNrEchoOk++;
  } else {
    if (eapNrEchoFail != 0xFFFFFFFFu) eapNrEchoFail++;
  }
}

// T2CAN：0x331 免重启补发只走 CAN B，要求标准 3/Y 底盘拓扑。
static bool eapNrProfileSupported() {
  return !activeProfileIsYl() &&
         activeProfileTlsscRestoreSupported() &&
         activeProfileBannedCarSupported() &&
         activeCanBIsChassis();
}

static bool eapNrPrereq() {
  return bannedCar && tlsscRestoreEnabled && eapNrProfileSupported();
}

static bool eapNrCanArm() {
  return eapNrEnabled && eapNrPrereq() && twaiReady &&
         eapNrFrameValid && eapNrFrameLen > 0u && activeCanBIsChassis();
}

static inline bool eapNrBusAlive(uint32_t now) {
  return eapNrLastBusMs != 0u &&
         (uint32_t)(now - eapNrLastBusMs) <= EAP_NR_BUS_ALIVE_MS;
}

static inline bool eapNrWindowOpenAt(uint32_t now) {
  return eapNrArmedMs != 0u &&
         (uint32_t)(now - eapNrArmedMs) < EAP_NR_WINDOW_MS &&
         eapNrBurst < EAP_NR_MAX_FRAMES;
}

static void eapNrArm(uint8_t reason, uint32_t now) {
  eapNrArmedMs = now ? now : 1u;
  eapNrBurst = 0;
  eapNrLastReplayMs = 0;
  eapNrStockHold = false;
  eapNrLastEchoOk = false;   // 新窗口先给补发一次机会，下一帧车端 0x331 会刷新 echoOk
  eapNrArmRequest = false;
  eapNrArmReason = reason;
  if (eapNrWindows != 0xFFFFFFFFu) eapNrWindows++;
  if (reason != EAP_NR_ARM_BOOT && eapNrWakeRearms != 0xFFFFFFFFu) eapNrWakeRearms++;
  eapNrAsleep = false;
}

// ── NVS ───────────────────────────────────────────────────────
static int8_t eapNrNib(char c) {
  if (c >= '0' && c <= '9') return (int8_t)(c - '0');
  if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
  if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
  return -1;
}

static void eapNrLoad() {
  const esp_reset_reason_t rr = esp_reset_reason();
  eapNrResetReason = (uint8_t)rr;
  eapNrPowerOnBoot = (rr == ESP_RST_POWERON || rr == ESP_RST_BROWNOUT);
  eapNrAsleep = false;
  eapNrArmedMs = 0;
  eapNrBurst = 0;
  eapNrLastReplayMs = 0;
  eapNrStockHold = false;
  eapNrLastEchoOk = false;
  eapNrEpochSeen = 0;
  eapNrWakeCountSeen = canRecoveryWakeCount;
  eapNrIdleLatched = false;
  eapNrStockGapArmed = false;
  eapNrArmRequest = false;
  eapNrCanArmPrev = false;

  Preferences p;
  if (!p.begin(EAP_NR_NS, true)) return;
  eapNrEnabled = p.getBool(EAP_NR_KEY_ON, true);
  const String hex = p.getString(EAP_NR_KEY_FRAME, "");
  const bool legacy = p.isKey(EAP_NR_KEY_LEGACY);
  p.end();

  if (legacy) {
    Preferences w;
    if (w.begin(EAP_NR_NS, false)) { w.remove(EAP_NR_KEY_LEGACY); w.end(); }
  }

  if (hex.length() < 2u || hex.length() > 16u || (hex.length() % 2u) != 0u) return;
  uint8_t buf[8] = {};
  const uint8_t n = (uint8_t)(hex.length() / 2u);
  for (uint8_t i = 0; i < n; i++) {
    const int8_t a = eapNrNib(hex[i * 2]);
    const int8_t b = eapNrNib(hex[i * 2 + 1]);
    if (a < 0 || b < 0) return;
    buf[i] = (uint8_t)((a << 4) | b);
  }
  if ((buf[0] & 0x3FU) != 0x1BU) return;
  memcpy(eapNrFrame, buf, n);
  eapNrFrameLen = n;
  eapNrFrameValid = true;
  eapNrPersisted = true;
  eapNrPersistDirty = false;
}

// loop() 调用：缓存变化后限流写入 NVS（不在 CAN 任务里写 flash）。
static void eapNrService() {
  if (!eapNrPersistDirty) return;
  const uint32_t now = (uint32_t)millis();
  if (eapNrLastPersistMs != 0u &&
      (uint32_t)(now - eapNrLastPersistMs) < EAP_NR_PERSIST_INTERVAL_MS) return;

  uint8_t buf[8] = {};
  uint8_t len = 0;
  bool valid = false;
  portENTER_CRITICAL(&eapNrMux);
  valid = eapNrFrameValid;
  len = eapNrFrameLen > 8u ? 8u : eapNrFrameLen;
  if (valid && len > 0u) memcpy(buf, eapNrFrame, len);
  eapNrPersistDirty = false;
  portEXIT_CRITICAL(&eapNrMux);
  if (!valid || len == 0u) return;

  char hex[17];
  for (uint8_t i = 0; i < len; i++)
    snprintf(hex + i * 2, 3, "%02X", buf[i]);
  hex[len * 2] = '\0';

  Preferences p;
  if (!p.begin(EAP_NR_NS, false)) { eapNrPersistDirty = true; return; }
  const size_t n = p.putString(EAP_NR_KEY_FRAME, hex);
  p.end();
  if (n > 0u) {
    eapNrPersisted = true;
    eapNrLastPersistMs = now ? now : 1u;
  } else {
    eapNrPersistDirty = true;
  }
}

static bool eapNrSetEnabled(bool on, const char *&note) {
  note = "applied";
  Preferences p;
  if (!p.begin(EAP_NR_NS, false)) { note = "nvs-open-failed"; return false; }
  const size_t n = p.putBool(EAP_NR_KEY_ON, on);
  p.end();
  if (n == 0u) { note = "nvs-write-failed"; return false; }
  eapNrEnabled = on;
  if (on) eapNrArmRequest = true;   // 打开开关后立即请求一次开窗
  return true;
}

// ── 观察车端 0x331 ────────────────────────────────────────────
static void eapNrCache331(uint8_t dlc, const uint8_t *data) {
  if (!data) return;
  const uint32_t now = (uint32_t)millis();
  const uint32_t prevStockMs = eapNrStockMs;
  eapNrStockRx++;
  eapNrStockMs = now ? now : 1u;
  eapNrStockHold = true;   // tick 会按 echoOk / 静默时间重新判断

  // 0x331 静默 >=6 s 后重新出现 = 车机重启 / 再唤醒：重新开窗。
  if (prevStockMs != 0u &&
      (uint32_t)(now - prevStockMs) >= EAP_NR_STOCK_GAP_MS) {
    eapNrStockGapArmed = false;
    if (eapNrCanArm()) eapNrArm(EAP_NR_ARM_STOCK_GAP, now);
  }
  eapNrStockGapArmed = false;

  const uint8_t n = dlc > 8u ? 8u : dlc;
  if (n == 0u) return;
  uint8_t patched[8] = {};
  memcpy(patched, data, n);
  patched[0] = (uint8_t)((patched[0] & 0xC0U) | 0x1BU);

  bool changed = (eapNrFrameLen != n) || !eapNrFrameValid;
  for (uint8_t i = 0; i < n && !changed; i++)
    if (eapNrFrame[i] != patched[i]) changed = true;
  if (changed) {
    portENTER_CRITICAL(&eapNrMux);
    memcpy(eapNrFrame, patched, n);
    eapNrFrameLen = n;
    eapNrFrameValid = true;
    eapNrPersistDirty = true;   // 由 loop() 的 eapNrService() 限流落盘
    portEXIT_CRITICAL(&eapNrMux);
  }
}

static void eapNrObserve331(const twai_message_t &f) {
  if (!activeCanBIsChassis()) return;
  if (f.extd || f.rtr || f.identifier != 0x331u) return;
  eapNrCache331(f.data_length_code, f.data);
}

// ── 总线活动 / 休眠 / 唤醒检测 ───────────────────────────────
static void eapNrTrackBus(uint32_t now) {
  if (!activeCanBIsChassis()) {
    eapNrLastTickMs = 0;
    eapNrQuietSinceMs = 0;
    return;
  }
  const uint32_t cnt = __atomic_load_n(&eapNrBusRxCount, __ATOMIC_RELAXED);
  // CAN 任务刚恢复或首次运行：之前没在看总线，安静计时从现在重来。
  if (eapNrLastTickMs == 0 || (uint32_t)(now - eapNrLastTickMs) > EAP_NR_TICK_GAP_MS) {
    eapNrLastRxCount = cnt;
    eapNrQuietSinceMs = now ? now : 1u;
    eapNrLastTickMs = now ? now : 1u;
    return;
  }
  eapNrLastTickMs = now ? now : 1u;

  if (cnt != eapNrLastRxCount) {
    eapNrLastRxCount = cnt;
    eapNrQuietSinceMs = 0;
    eapNrLastBusMs = now ? now : 1u;
    eapNrAsleep = false;
    if (eapNrIdleLatched) {
      eapNrIdleLatched = false;
      if (eapNrWakeCount != 0xFFFFFFFFu) eapNrWakeCount++;
      // 车辆从静默中醒来：重新开窗（不依赖 POWERON / 软件重启判断）。
      if (eapNrCanArm()) eapNrArm(EAP_NR_ARM_WAKE, now);
    }
    return;
  }
  if (eapNrQuietSinceMs == 0u) eapNrQuietSinceMs = now ? now : 1u;
  const uint32_t quiet = (uint32_t)(now - eapNrQuietSinceMs);
  if (quiet >= EAP_NR_BUS_IDLE_REARM_MS) eapNrIdleLatched = true;
  if (quiet >= EAP_NR_ASLEEP_MS) eapNrAsleep = true;
}

// ── 周期补发（CAN B 任务 service 段）─────────────────────────
static void eapNrTick() {
  const uint32_t now = (uint32_t)millis();
  eapNrTrackBus(now);

  // recovery epoch 变化 = 总线恢复，重新开窗。
  const uint32_t epochNow = canTxEpochSnapshot();
  if (epochNow != 0u) {
    if (eapNrEpochSeen == 0u) {
      eapNrEpochSeen = epochNow;
    } else if (epochNow != eapNrEpochSeen) {
      eapNrEpochSeen = epochNow;
      if (eapNrCanArm()) eapNrArm(EAP_NR_ARM_EPOCH, now);
    }
  }

  // 恢复监督器判定车辆唤醒。
  const uint32_t wakeNow = canRecoveryWakeCount;
  if (wakeNow > eapNrWakeCountSeen) {
    eapNrWakeCountSeen = wakeNow;
    if (eapNrCanArm()) eapNrArm(EAP_NR_ARM_WAKE, now);
  } else if (wakeNow < eapNrWakeCountSeen) {
    eapNrWakeCountSeen = wakeNow;   // Reset Stats 清零计数，不当作唤醒
  }

  // 前置条件从不满足变为满足（用户打开被封/恢复开关）→ 请求开窗。
  const bool canNow = eapNrCanArm();
  if (canNow && !eapNrCanArmPrev) eapNrArmRequest = true;
  eapNrCanArmPrev = canNow;

  // 上电后 CAN B 就绪、缓存有效、总线有报文 → 首次开窗（任意复位原因）。
  if (canNow && (eapNrArmedMs == 0u || eapNrArmRequest) && eapNrBusAlive(now)) {
    eapNrArmRequest = false;
    eapNrArm(eapNrArmedMs == 0u ? EAP_NR_ARM_BOOT : EAP_NR_ARM_ENABLE, now);
  }

  // 0x331 静默 ≥6 s 且总线还活着，但窗口已过期/已用尽 → 重开窗（每次静默周期只开一次）。
  if (canNow && !eapNrWindowOpenAt(now) && !eapNrStockGapArmed &&
      eapNrStockMs != 0u &&
      (uint32_t)(now - eapNrStockMs) >= EAP_NR_STOCK_GAP_MS &&
      eapNrBusAlive(now)) {
    eapNrStockGapArmed = true;
    eapNrArm(EAP_NR_ARM_STOCK_GAP, now);
  }

  if (!eapNrWindowOpenAt(now)) return;
  if (!eapNrEnabled || !eapNrPrereq()) return;
  if (!eapNrFrameValid || eapNrFrameLen == 0u) return;
  if (!twaiReady || canTxAdministrativeHold || canUsbPassive()) return;
  if (!eapNrBusAlive(now)) return;   // 绝不向休眠中的总线补发

  // 车端自己在发且逐帧读改回发成功 → 让位（不结束窗口）；
  // 读改回发失败 → 补发立即接管；0x331 静默 ≥6 s → 恢复补发。
  const uint32_t stockAge = eapNrStockMs
      ? (uint32_t)(now - eapNrStockMs) : 0xFFFFFFFFu;
  if (stockAge < EAP_NR_STOCK_QUIET_MS && eapNrLastEchoOk) {
    eapNrStockHold = true;
    if (eapNrStockYield != 0xFFFFFFFFu) eapNrStockYield++;
    return;
  }
  eapNrStockHold = false;

  const uint32_t period =
      (uint32_t)(now - eapNrArmedMs) < EAP_NR_FAST_MS
          ? EAP_NR_FAST_PERIOD_MS : EAP_NR_PERIOD_MS;
  if (eapNrLastReplayMs && (uint32_t)(now - eapNrLastReplayMs) < period) return;

  twai_message_t out = {};
  out.identifier = 0x331u;
  out.extd = 0;
  out.rtr = 0;
  out.data_length_code = eapNrFrameLen;
  portENTER_CRITICAL(&eapNrMux);
  memcpy(out.data, eapNrFrame, eapNrFrameLen);
  portEXIT_CRITICAL(&eapNrMux);

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) {
    if (eapNrReplayBusy != 0xFFFFFFFFu) eapNrReplayBusy++;
    eapNrLastErr = (int16_t)ESP_ERR_TIMEOUT;
    return;
  }
  esp_err_t err = ESP_ERR_INVALID_STATE;
  // 持锁期间直接读 epoch，避免 canTxEpochSnapshot() 再次取非递归锁失败。
  const uint32_t epoch = canTxBarrierState.epoch;
  if (eapNrWindowOpenAt(now) && activeCanBIsChassis() &&
      !canTxAdministrativeHold && !canUsbPassive() && twaiReady &&
      epoch != 0u &&
      canTxBarrierAllowsMaskedPure(canTxBarrierState, epoch, CAN_TX_FRESH_VH) &&
      twaiNonSummonAdmissionOpen()) {
    err = twai_transmit(&out, 0);
  }
  xSemaphoreGive(canTxBarrierMutex);

  eapNrLastErr = (int16_t)err;
  if (err == ESP_ERR_TIMEOUT) {
    if (eapNrReplayBusy != 0xFFFFFFFFu) eapNrReplayBusy++;
    return;
  }
  eapNrLastReplayMs = now ? now : 1u;
  if (eapNrBurst < 0xFFFFu) eapNrBurst++;
  if (err == ESP_OK) {
    if (eapNrReplayOk != 0xFFFFFFFFu) eapNrReplayOk++;
  } else {
    if (eapNrReplayFail != 0xFFFFFFFFu) eapNrReplayFail++;
  }
}

static const char *eapNrArmName(uint8_t r) {
  switch (r) {
    case EAP_NR_ARM_BOOT: return "boot";
    case EAP_NR_ARM_WAKE: return "wake";
    case EAP_NR_ARM_STOCK_GAP: return "stock-gap";
    case EAP_NR_ARM_EPOCH: return "epoch";
    case EAP_NR_ARM_ENABLE: return "enable";
    default: return "none";
  }
}

static const char *eapNrEndName(uint8_t r) {
  switch (r) {
    case EAP_NR_END_DISABLED: return "disabled";
    case EAP_NR_END_TIMEOUT: return "timeout";
    case EAP_NR_END_MAX: return "max-frames";
    default: return "";
  }
}

static uint8_t eapNrEndReasonAt(uint32_t now) {
  if (!eapNrEnabled || !eapNrPrereq()) return EAP_NR_END_DISABLED;
  if (eapNrArmedMs == 0u) return EAP_NR_END_NONE;
  if (eapNrBurst >= EAP_NR_MAX_FRAMES) return EAP_NR_END_MAX;
  if ((uint32_t)(now - eapNrArmedMs) >= EAP_NR_WINDOW_MS) return EAP_NR_END_TIMEOUT;
  return EAP_NR_END_NONE;
}

static const char *eapNrLastErrName(int16_t err) {
  switch ((uint16_t)err) {
    case ESP_OK: return "OK";
    case ESP_ERR_TIMEOUT: return "TX-busy";
    case ESP_ERR_INVALID_STATE: return "gate-closed";
    default: return "send-failed";
  }
}

static String eapNrStatsJson() {
  uint8_t buf[8] = {};
  uint8_t len = 0;
  bool valid = false;
  portENTER_CRITICAL(&eapNrMux);
  valid = eapNrFrameValid;
  len = eapNrFrameLen > 8u ? 8u : eapNrFrameLen;
  if (valid && len > 0u) memcpy(buf, eapNrFrame, len);
  portEXIT_CRITICAL(&eapNrMux);

  const uint32_t now = (uint32_t)millis();
  const bool canArm = eapNrEnabled && eapNrPrereq() && valid && len > 0u;
  const bool windowOpen = eapNrWindowOpenAt(now);
  const bool windowActive = canArm && windowOpen;
  const bool windowDone = eapNrArmedMs != 0u && !windowOpen;
  uint32_t windowLeftMs = 0;
  if (windowOpen)
    windowLeftMs = EAP_NR_WINDOW_MS - (uint32_t)(now - eapNrArmedMs);
  const uint8_t endReason = eapNrEndReasonAt(now);

  String j = "{";
  j += "\"version\":5";
  j += ",\"enabled\":"; j += eapNrEnabled ? "true" : "false";
  j += ",\"supported\":"; j += eapNrProfileSupported() ? "true" : "false";
  j += ",\"prereq\":"; j += eapNrPrereq() ? "true" : "false";
  j += ",\"cacheValid\":"; j += valid ? "true" : "false";
  j += ",\"cacheLen\":"; j += String((unsigned)len);
  j += ",\"cacheHex\":\"";
  if (valid) for (uint8_t i = 0; i < len; i++) {
    char b[3]; snprintf(b, sizeof(b), "%02X", buf[i]); j += b;
  }
  j += "\",\"persisted\":"; j += eapNrPersisted ? "true" : "false";
  j += ",\"stockRx\":"; j += String((unsigned long)eapNrStockRx);
  j += ",\"stockMs\":"; j += String((unsigned long)eapNrStockMs);
  j += ",\"replayOk\":"; j += String((unsigned long)eapNrReplayOk);
  j += ",\"replayFail\":"; j += String((unsigned long)eapNrReplayFail);
  j += ",\"replayBusy\":"; j += String((unsigned long)eapNrReplayBusy);
  j += ",\"replaySkip\":"; j += String((unsigned long)eapNrReplaySkip);
  j += ",\"stockYield\":"; j += String((unsigned long)eapNrStockYield);
  j += ",\"echoOk\":"; j += String((unsigned long)eapNrEchoOk);
  j += ",\"echoFail\":"; j += String((unsigned long)eapNrEchoFail);
  j += ",\"lastEchoOk\":"; j += eapNrLastEchoOk ? "true" : "false";
  j += ",\"burst\":"; j += String((unsigned)eapNrBurst);
  j += ",\"lastMs\":"; j += String((unsigned long)eapNrLastReplayMs);
  j += ",\"lastErr\":"; j += String((int)eapNrLastErr);
  j += ",\"lastErrName\":\""; j += eapNrLastErrName(eapNrLastErr); j += "\"";
  j += ",\"windowActive\":"; j += windowActive ? "true" : "false";
  j += ",\"windowDone\":"; j += windowDone ? "true" : "false";
  j += ",\"windowLeftMs\":"; j += String((unsigned long)windowLeftMs);
  j += ",\"armReason\":\""; j += eapNrArmName(eapNrArmReason); j += "\"";
  j += ",\"endReason\":\""; j += eapNrEndName(endReason); j += "\"";
  j += ",\"asleep\":"; j += eapNrAsleep ? "true" : "false";
  j += ",\"wakeCount\":"; j += String((unsigned long)eapNrWakeCount);
  j += ",\"wakeRearms\":"; j += String((unsigned long)eapNrWakeRearms);
  j += ",\"windows\":"; j += String((unsigned long)eapNrWindows);
  j += ",\"stockHold\":"; j += eapNrStockHold ? "true" : "false";
  j += ",\"powerOnBoot\":"; j += eapNrPowerOnBoot ? "true" : "false";
  j += ",\"resetReason\":"; j += String((unsigned)eapNrResetReason);
  j += "}";
  return j;
}
