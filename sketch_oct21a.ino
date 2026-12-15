// ===== 板子：ESP32 DevKit V1（30 針，ESP32-WROOM-32）=====
// Arduino IDE → 開發板選「ESP32 Dev Module」
// PCA9685：SDA → GPIO21、SCL → GPIO22、VCC → 3V3、GND → GND、V+ → 外部 5V
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>

// I2C 腳位（原版 ESP32 預設；GPIO 6~11 接內部 Flash，不可使用）
constexpr int I2C_SDA = 21;
constexpr int I2C_SCL = 22;

Adafruit_PWMServoDriver pwm(0x40);
WebServer server(80);
Preferences prefs;

const char* AP_SSID = "RobotDog";
const char* AP_PASS = "12345678";   // 至少 8 碼

// ---------- 設定 ----------
constexpr uint16_t SERVO_MIN_US = 600;
constexpr uint16_t SERVO_MAX_US = 2300;
constexpr uint16_t HYST_US      = 3;     // 遲滯門檻（摩擦大時用小一點）

const uint8_t legs[4][3] = {
  {12, 13, 14},
  {8, 9, 10},
  {4, 5, 6},
  {0, 1, 2},
};
const float HOME[4][3] = {
  {98, 155, 160},
  {94, 17, 25},
  {92, 22, 25},
  {98, 155, 160}
};

float    curAngle[16];
uint16_t lastUs[16] = {0};

// ---------- 步態參數（A 左前、B 右前、C 左後、D 右後）----------
constexpr float S = 15;
const float   CENTER[4]   = {98, 94, 92, 98};          // 要與 HOME 的髖一致（站立時髖不動）
const int8_t  DIR[4]      = {-1, +1, -1, +1};
const float   STAND_DEF[4][2] = {{130,135},{45,45},{45,45},{130,135}};   // 站姿預設值
float         STAND[4][2]     = {{130,135},{45,45},{55,55},{130,130}};   // 站姿 femur, tibia（網頁可改）
float         LIFT[4]     = {-20, +20, +20, -20};      // tibia 抬腿量，由網頁設定
const int8_t  LIFT_SGN[4] = {-1, +1, +1, -1};          // 方向固定，網頁只調大小
const float   TIB_MIN[4]  = {10, 20, 20, 10};          // tibia 可用範圍
const float   TIB_MAX[4]  = {160, 170, 170, 160};
const uint8_t ORDER[4]    = {0, 3, 1, 2};              // A D B C
constexpr uint16_t READY_MS = 800;
constexpr uint16_t LIFT_MS  = 200;
constexpr uint16_t SWING_MS = 400;

float WALK_FEMUR_UP = 15;                // 擺腿時 femur 額外抬高（度），由網頁設定，0 = 關閉
constexpr float FEMUR_UP_MAX = 40;       // 網頁可設定的上限

// ---------- 轉向參數 ----------
constexpr float    TURN_S        = 20;
constexpr uint16_t TURN_BODY_MS  = 1200;
constexpr uint16_t TURN_LIFT_MS  = 300;
constexpr uint16_t TURN_SWING_MS = 600;
constexpr uint32_t BEAT_TIMEOUT  = 1500;   // 網頁按住轉向時，超過這時間沒收到心跳就停

// ---------- 底層輸出（含遲滯）----------
void setServoEx(uint8_t ch, float angle, bool force) {
  angle = constrain(angle, 0.0f, 180.0f);
  curAngle[ch] = angle;

  uint16_t us = SERVO_MIN_US + (uint16_t)(angle * (SERVO_MAX_US - SERVO_MIN_US) / 180.0f + 0.5f);

  if (!force && lastUs[ch] != 0 && abs((int)us - (int)lastUs[ch]) < HYST_US) return;

  lastUs[ch] = us;
  pwm.writeMicroseconds(ch, us);
}

// ---------- 腳緩動 ----------
constexpr uint32_t UPDATE_MS = 20;

struct Pose  { float a[3]; uint16_t ms; };   // a[i] = NAN 代表該關節維持目前角度
struct Seq   { const Pose* p; uint8_t n; };
struct Phase { Seq s[4]; };

// 手動原型（避免 Arduino 自動原型插在 struct 之前）
void setPose(Pose& p, uint8_t l, float x, float tibiaOff, uint16_t ms);
void setPoseF(Pose& p, uint8_t l, float x, float femurOff, float tibiaOff, uint16_t ms);

constexpr uint8_t PHASES        = 5;   // 走路：1 = 就位，2~5 = 依序抬 A D B C
constexpr uint8_t TURN_PHASES   = 6;   // 轉向：1 = 機身先轉，2~5 = 換腳，6 = 機身轉；循環 2~6
constexpr uint8_t SETTLE_PHASES = 4;
constexpr uint8_t STAND_PHASES  = 6;   // 站立：1~4 依序收腳，5 前腳抬升，6 後腳抬升
Pose  gaitPose[PHASES][4][3];
Phase gaitPhase[PHASES];
Pose  turnPose[TURN_PHASES][4][3];
Phase turnPhase[TURN_PHASES];
Pose  standPose[STAND_PHASES][4][3];
Phase standPhase[STAND_PHASES];
Pose  settlePose[SETTLE_PHASES][2];
Phase settlePhase[SETTLE_PHASES];

float hipAng(uint8_t l, float x) { return CENTER[l] + DIR[l] * x; }

void setPose(Pose& p, uint8_t l, float x, float tibiaOff, uint16_t ms) {
  p.a[0] = hipAng(l, x);
  p.a[1] = STAND[l][0];
  p.a[2] = STAND[l][1] + tibiaOff;
  p.ms = ms;
}

// femur 抬高方向 = 站立方向的反方向（自動判斷）
float femurUpSign(uint8_t l) { return (HOME[l][1] >= STAND[l][0]) ? +1.0f : -1.0f; }

// 同 setPose，但 femur 額外抬高 femurOff 度
void setPoseF(Pose& p, uint8_t l, float x, float femurOff, float tibiaOff, uint16_t ms) {
  setPose(p, l, x, tibiaOff, ms);
  p.a[1] = constrain(STAND[l][0] + femurUpSign(l) * femurOff, 5.0f, 175.0f);
}

// ---- 走路 ----
void buildGait() {
  float x[4];
  x[ORDER[0]] = -S;
  x[ORDER[1]] = -S / 3;
  x[ORDER[2]] =  S / 3;
  x[ORDER[3]] =  S;

  for (uint8_t l = 0; l < 4; l++) {          // 階段 1：從任何已知位置到「站姿 + 錯開髖」
    setPose(gaitPose[0][l][0], l, x[l], 0, READY_MS);
    gaitPhase[0].s[l] = {gaitPose[0][l], 1};
  }

  for (uint8_t k = 0; k < 4; k++) {
    uint8_t s = ORDER[k];
    for (uint8_t l = 0; l < 4; l++)          // 抬腿：femur + tibia 一起抬
      setPoseF(gaitPose[k + 1][l][0], l, x[l],
               (l == s) ? WALK_FEMUR_UP : 0, (l == s) ? LIFT[l] : 0, LIFT_MS);

    for (uint8_t l = 0; l < 4; l++) {
      if (l == s) x[l] = S;
      else        x[l] -= 2 * S / 3;
    }

    for (uint8_t l = 0; l < 4; l++) {
      Pose* q = gaitPose[k + 1][l];
      setPoseF(q[1], l, x[l],                // 擺動：維持抬高
               (l == s) ? WALK_FEMUR_UP : 0, (l == s) ? LIFT[l] : 0, SWING_MS);
      setPose(q[2], l, x[l], 0, LIFT_MS);    // 放下：回到站姿
      gaitPhase[k + 1].s[l] = {q, 3};
    }
  }
}

// ---- 站姿：收腳後，前後兩組依序抬升 ----
// 階段 1~4：依序 A B C D，每隻腳：femur 抬腳 → 空中轉 tibia → femur 放下
// 階段 5  ：前腳 A、B 的 femur + tibia 一起抬升
// 階段 6  ：後腳 C、D 的 femur + tibia 一起抬升
constexpr uint16_t STAND_UP_MS   = 300;     // 抬腳時間
constexpr uint16_t STAND_TIP_MS  = 500;     // 空中轉腳尖時間
constexpr uint16_t STAND_DOWN_MS = 300;     // 放下時間
constexpr uint16_t STAND_GAP1_MS = 500;     // 收腳完成 → 前腳、前腳 → 後腳 的等待
constexpr uint16_t STAND_GAP2_MS = 200;     // 收腳時腳與腳之間的等待
const uint8_t STAND_ORDER[4]   = {0, 1, 2, 3};          // A B C D
const uint8_t RISE_GROUP[2][2] = { {0, 1}, {2, 3} };    // 先前腳 A B，再後腳 C D

// 以下由網頁設定（存在 Preferences）
uint16_t STAND_RISE_MS = 2500;              // 每組抬升時間
float    STAND_LEGUP   = 30;                // 收腳時抬腳幅度（度）
const float TUCK_DEF[4] = {+15, -15, -15, +15};
float    TUCK[4]       = {+15, -15, -15, +15};   // 收腳量（相對站姿 tibia），正負號決定往內或往外

void buildStand() {
  for (uint8_t k = 0; k < 4; k++) {          // 階段 1~4：抬腳 → 轉腳尖 → 放下
    uint8_t s = STAND_ORDER[k];
    for (uint8_t l = 0; l < 4; l++) standPhase[k].s[l] = {nullptr, 0};

    float fHome = HOME[s][1];
    float fUp   = constrain(fHome + femurUpSign(s) * STAND_LEGUP, 5.0f, 175.0f);
    float tib   = constrain(STAND[s][1] + TUCK[s], TIB_MIN[s], TIB_MAX[s]);

    Pose* q = standPose[k][s];
    q[0].a[0] = NAN; q[0].a[1] = fUp;   q[0].a[2] = NAN; q[0].ms = STAND_UP_MS;    // 1. 抬腳
    q[1].a[0] = NAN; q[1].a[1] = NAN;   q[1].a[2] = tib; q[1].ms = STAND_TIP_MS;   // 2. 空中轉腳尖
    q[2].a[0] = NAN; q[2].a[1] = fHome; q[2].a[2] = NAN; q[2].ms = STAND_DOWN_MS;  // 3. 放下
    standPhase[k].s[s] = {q, 3};
  }
  for (uint8_t g = 0; g < 2; g++) {          // 階段 5、6：分組抬升
    uint8_t p = 4 + g;
    for (uint8_t l = 0; l < 4; l++) standPhase[p].s[l] = {nullptr, 0};
    for (uint8_t j = 0; j < 2; j++) {
      uint8_t l = RISE_GROUP[g][j];
      Pose* q = standPose[p][l];
      q[0].a[0] = NAN;
      q[0].a[1] = STAND[l][0];
      q[0].a[2] = STAND[l][1];
      q[0].ms   = STAND_RISE_MS;
      standPhase[p].s[l] = {q, 1};
    }
  }
}

// ---- 收腳：依序抬腿、髖回中立、放下 ----
constexpr uint16_t SETTLE_LIFT_MS = 500;
constexpr uint16_t SETTLE_DOWN_MS = 300;
void buildSettle() {
  for (uint8_t k = 0; k < SETTLE_PHASES; k++) {
    uint8_t s = ORDER[k];
    for (uint8_t l = 0; l < 4; l++) settlePhase[k].s[l] = {nullptr, 0};
    setPoseF(settlePose[k][0], s, 0, WALK_FEMUR_UP, LIFT[s], SETTLE_LIFT_MS);
    setPose (settlePose[k][1], s, 0, 0,             SETTLE_DOWN_MS);
    settlePhase[k].s[s] = {settlePose[k], 2};
  }
}

// ---- 轉向（每個階段結束時腳都著地，可在任一階段邊界停下）----
void buildTurn(int8_t dir) {
  float xs[4], xe[4];
  for (uint8_t l = 0; l < 4; l++) {
    int8_t side = (l == 0 || l == 2) ? 1 : -1;
    xs[l] = dir * side * TURN_S;
    xe[l] = -xs[l];
  }

  for (uint8_t p = 0; p < TURN_PHASES; p++)
    for (uint8_t l = 0; l < 4; l++) turnPhase[p].s[l] = {nullptr, 0};

  for (uint8_t l = 0; l < 4; l++) {                       // 階段 1：機身先轉
    setPose(turnPose[0][l][0], l, xe[l], 0, TURN_BODY_MS);
    turnPhase[0].s[l] = {turnPose[0][l], 1};
  }
  for (uint8_t k = 0; k < 4; k++) {                       // 階段 2~5：依序換腳
    uint8_t s = ORDER[k];
    Pose* q = turnPose[k + 1][s];
    setPoseF(q[0], s, xe[s], WALK_FEMUR_UP, LIFT[s], TURN_LIFT_MS);
    setPoseF(q[1], s, xs[s], WALK_FEMUR_UP, LIFT[s], TURN_SWING_MS);
    setPose (q[2], s, xs[s], 0,                      TURN_LIFT_MS);
    turnPhase[k + 1].s[s] = {q, 3};
  }
  for (uint8_t l = 0; l < 4; l++) {                       // 階段 6：機身轉
    setPose(turnPose[5][l][0], l, xe[l], 0, TURN_BODY_MS);
    turnPhase[5].s[l] = {turnPose[5][l], 1};
  }
}

// ---- 抬腿設定（網頁調整，存在 Preferences）----
// m[i] = tibia 抬腿大小 0~60；fUp = femur 抬高 0~FEMUR_UP_MAX
void applyLift(const float m[4], float fUp, bool save) {
  for (uint8_t i = 0; i < 4; i++) {
    float mag = constrain(m[i], 0.0f, 60.0f);
    float tib = constrain(STAND[i][1] + LIFT_SGN[i] * mag, TIB_MIN[i], TIB_MAX[i]);
    LIFT[i] = tib - STAND[i][1];
    if (save) { char k[3] = {'l', char('0' + i), 0}; prefs.putFloat(k, fabsf(LIFT[i])); }
  }
  WALK_FEMUR_UP = constrain(fUp, 0.0f, FEMUR_UP_MAX);
  if (save) prefs.putFloat("fu", WALK_FEMUR_UP);
  buildGait();
  buildSettle();
  buildStand();
}

void loadLift() {
  float m[4];
  for (uint8_t i = 0; i < 4; i++) {
    char k[3] = {'l', char('0' + i), 0};
    m[i] = prefs.getFloat(k, 20);          // 預設 20
  }
  applyLift(m, prefs.getFloat("fu", 15), false);   // femur 抬高預設 15
}

// ---- 站立設定（網頁調整，存在 Preferences）----
void stKey(char* k, char a, uint8_t i) { k[0] = 's'; k[1] = a; k[2] = char('0' + i); k[3] = 0; }

void loadStand() {
  char k[4];
  for (uint8_t i = 0; i < 4; i++) {
    stKey(k, 'f', i); STAND[i][0] = prefs.getFloat(k, STAND_DEF[i][0]);
    stKey(k, 't', i); STAND[i][1] = prefs.getFloat(k, STAND_DEF[i][1]);
    stKey(k, 'k', i); TUCK[i]     = prefs.getFloat(k, TUCK_DEF[i]);
  }
  STAND_LEGUP   = prefs.getFloat("su", 30);
  STAND_RISE_MS = prefs.getUShort("sr", 2500);
}

void saveStand() {
  char k[4];
  for (uint8_t i = 0; i < 4; i++) {
    stKey(k, 'f', i); prefs.putFloat(k, STAND[i][0]);
    stKey(k, 't', i); prefs.putFloat(k, STAND[i][1]);
    stKey(k, 'k', i); prefs.putFloat(k, TUCK[i]);
  }
  prefs.putFloat("su", STAND_LEGUP);
  prefs.putUShort("sr", STAND_RISE_MS);
}

// 站姿改變後，抬腿量要以新站姿重新計算，並重建所有動作表
void rebuildAll() {
  float m[4];
  for (uint8_t i = 0; i < 4; i++) m[i] = fabsf(LIFT[i]);
  applyLift(m, WALK_FEMUR_UP, false);
}

struct LegMotion {
  const Pose* seq = nullptr;
  uint8_t  len = 0, idx = 0, leg = 0;
  uint32_t t0 = 0;
  float    from[3] = {0, 0, 0};
  bool     active = false;

  void beginStep() {
    t0 = millis();
    for (int i = 0; i < 3; i++) from[i] = curAngle[legs[leg][i]];
  }

  void start(const Pose* s, uint8_t n) {
    for (int i = 0; i < 3; i++) {
      if (isnan(curAngle[legs[leg][i]])) {
        Serial.println("位置未知，請先執行 r (reload)");
        return;
      }
    }
    seq = s; len = n; idx = 0; active = true;
    beginStep();
  }

  void update() {
    if (!active) return;

    const Pose& p = seq[idx];
    float u = p.ms ? (millis() - t0) / (float)p.ms : 1.0f;
    if (u > 1.0f) u = 1.0f;
    float e = u * u * (3.0f - 2.0f * u);
    bool done = (u >= 1.0f);

    for (int i = 0; i < 3; i++) {
      float target = isnan(p.a[i]) ? from[i] : p.a[i];     // NAN = 維持目前角度
      setServoEx(legs[leg][i], from[i] + (target - from[i]) * e, done);
    }

    if (done) {
      if (++idx >= len) active = false;
      else beginStep();
    }
  }
};

LegMotion motionLeg[4];

// ---------- 狀態機 ----------
// M_OFF     斷電 / 位置未知      只能 r
// M_RELOAD  歸位中（非阻塞）
// M_HOME    歸位完成（初始態）    只能 t
// M_IDLE    站立態 / 停住        可執行任意指令
// M_WALK / M_TURN 動作中；M_SETTLE 收腳中；M_STANDING 移到站姿中
// r、s 在任何狀態都可執行，s 優先級最高
enum Mode : uint8_t { M_OFF, M_RELOAD, M_HOME, M_IDLE, M_WALK, M_TURN, M_SETTLE, M_STANDING };
Mode mode = M_OFF;

const Phase* curTable = gaitPhase;
uint8_t phase       = 0;       // 0 = 沒有進行中的階段
bool    pauseReq    = false;   // 要求在下一個「腳著地」的階段邊界停住
int8_t  pendingTurn = 0;       // 停住後要接的轉向
bool    pendingWalk = false;   // 停住後要接的走路
uint8_t walkResume  = 0;       // 走路暫停位置（下一個要跑的階段，0 = 無）
uint8_t turnResume  = 0;       // 轉向暫停位置
int8_t  turnDir     = 0;       // 目前 / 上次轉向方向

uint8_t  gapNext  = 0;         // 階段間等待：等待結束後要啟動的階段（0 = 沒在等）
uint32_t gapUntil = 0;

bool     viaWeb    = false;    // 目前指令是否來自網頁
bool     holdWatch = false;    // 轉向由網頁按住觸發 → 啟用心跳逾時
uint32_t lastBeat  = 0;

// ---- 歸位（含緩動）----
constexpr uint16_t RELOAD_EASE_MS   = 600;    // 每個關節緩動時間（位置已知時）
constexpr uint16_t RELOAD_GAP_MS    = 300;    // 髖 → 腳中、腳中 → 腳尖 之間的等待
constexpr uint16_t RELOAD_GROUP_MS  = 1500;   // A、B 做完 → 換 C、D 的等待
uint8_t  reloadStep   = 0;
uint32_t reloadAt     = 0;
bool     reloadMoving = false;
uint32_t reloadT0     = 0;
uint16_t reloadDur    = 0;
float    reloadFrom[2];

bool isRunning() { return mode == M_WALK || mode == M_TURN; }
bool canEdit()   { return mode == M_OFF || mode == M_HOME || mode == M_IDLE; }

const char* modeName() {
  switch (mode) {
    case M_OFF:      return "斷電（請按歸位）";
    case M_RELOAD:   return "歸位中…";
    case M_HOME:     return "已歸位（請按站立）";
    case M_IDLE:     return walkResume ? "停住（可繼續走）" : "站立態";
    case M_WALK:     return pauseReq ? "停住中…" : "走路中";
    case M_TURN:     return pauseReq ? "停住中…" : "轉向中";
    case M_SETTLE:   return "收腳中…";
    case M_STANDING: return "站立中…";
  }
  return "?";
}

void clearPlans() {
  pauseReq = false; pendingTurn = 0; pendingWalk = false;
  walkResume = 0; turnResume = 0;
  gapNext = 0;
}

void resetState() {
  clearPlans();
  phase = 0;
  curTable = gaitPhase;
  for (int i = 0; i < 4; i++) motionLeg[i].active = false;
}

// 回傳 true 代表現在不能執行一般指令（已印出原因）
bool blocked(bool needStand) {
  switch (mode) {
    case M_OFF:    Serial.println("尚未歸位，請先按 r"); return true;
    case M_RELOAD: Serial.println("歸位中，請稍候"); return true;
    case M_HOME:   if (needStand) { Serial.println("請先站立 t"); return true; } return false;
    case M_SETTLE:
    case M_STANDING: Serial.println("收腳 / 站立中，請稍候"); return true;
    default: return false;
  }
}

// ---------- 指令：斷電 / 歸位 ----------
void stopAll() {                       // 最高優先級
  Serial.println("clearing");
  resetState();
  mode = M_OFF;
  for (int ch = 0; ch < 16; ch++) {
    pwm.setPWM(ch, 0, 4096);
    curAngle[ch] = NAN;
    lastUs[ch] = 0;
  }
  Serial.println("cleared");
}

void reload() {                        // 非阻塞，歸位中仍可按 s
  Serial.println("reloading");
  resetState();
  mode = M_RELOAD;
  reloadStep = 0;
  reloadMoving = false;
  reloadAt = millis();
}

// 順序：A、B 的髖 → 腳中 → 腳尖，再 C、D 的髖 → 腳中 → 腳尖
// 位置已知的關節用 smoothstep 緩動；位置未知（剛開機 / 斷電後）的直接到位
void updateReload() {
  if (mode != M_RELOAD) return;
  uint32_t now = millis();

  if (reloadMoving) {                            // 正在緩動
    uint8_t grp = reloadStep / 3, j = reloadStep % 3;
    float u = reloadDur ? (now - reloadT0) / (float)reloadDur : 1.0f;
    if (u > 1.0f) u = 1.0f;
    float e = u * u * (3.0f - 2.0f * u);
    bool done = (u >= 1.0f);

    for (uint8_t k = 0; k < 2; k++) {
      uint8_t l  = grp * 2 + k;
      uint8_t ch = legs[l][j];
      float target = HOME[l][j];
      if (isnan(reloadFrom[k])) setServoEx(ch, target, true);   // 位置未知：直接到位
      else setServoEx(ch, reloadFrom[k] + (target - reloadFrom[k]) * e, done);
    }
    if (!done) return;

    reloadMoving = false;
    reloadAt = now + (j < 2 ? RELOAD_GAP_MS : RELOAD_GROUP_MS);
    reloadStep++;
    return;
  }

  if ((int32_t)(now - reloadAt) < 0) return;     // 等待中

  if (reloadStep >= 6) {
    mode = M_HOME;
    Serial.println("reload done");
    return;
  }

  // 開始下一個關節：記錄起點
  uint8_t grp = reloadStep / 3, j = reloadStep % 3;
  bool anyKnown = false;
  for (uint8_t k = 0; k < 2; k++) {
    uint8_t l = grp * 2 + k;
    reloadFrom[k] = curAngle[legs[l][j]];
    if (!isnan(reloadFrom[k])) anyKnown = true;
  }
  reloadDur    = anyKnown ? RELOAD_EASE_MS : 0;   // 兩顆都未知就不用等緩動時間
  reloadT0     = now;
  reloadMoving = true;
}

// ---------- 階段控制 ----------
void startPhase(uint8_t p) {
  phase = p;
  Serial.print("階段 "); Serial.println(p);
  const Phase& ph = curTable[p - 1];
  for (uint8_t i = 0; i < 4; i++)
    if (ph.s[i].p) motionLeg[i].start(ph.s[i].p, ph.s[i].n);
  for (uint8_t i = 0; i < 4; i++)
    if (ph.s[i].p && !motionLeg[i].active) {   // 位置未知
      resetState();
      mode = M_OFF;
      return;
    }
}

void beginStand() {
  Serial.println("站立");
  clearPlans();
  mode = M_STANDING;
  curTable = standPhase;
  startPhase(1);
}

void beginWalk() {
  uint8_t p = walkResume ? walkResume : 1;
  Serial.println(walkResume ? "從停住位置繼續走" : "開始走");
  walkResume = 0; turnResume = 0; pauseReq = false;
  mode = M_WALK;
  curTable = gaitPhase;
  startPhase(p);
}

void beginTurn(int8_t dir) {
  Serial.println(dir > 0 ? "開始右轉（按住持續轉）" : "開始左轉（按住持續轉）");
  uint8_t p = (turnResume && turnDir == dir) ? turnResume : 1;
  turnDir = dir; turnResume = 0; walkResume = 0; pauseReq = false;
  buildTurn(dir);
  mode = M_TURN;
  curTable = turnPhase;
  startPhase(p);
}

// 在「腳著地」的邊界停住：記錄位置，進入站立態，再處理排隊的指令
void finishPause() {
  pauseReq = false;
  phase = 0;
  mode = M_IDLE;
  Serial.println("已停在目前位置（腳著地）");
  if (pendingTurn) {
    int8_t d = pendingTurn; pendingTurn = 0; beginTurn(d);
  } else if (pendingWalk) {
    pendingWalk = false; beginWalk();
  }
}

void updatePhase() {
  if (phase == 0) return;

  if (gapNext) {                                  // 階段間等待（非阻塞）
    if ((int32_t)(millis() - gapUntil) < 0) return;
    uint8_t n = gapNext;
    gapNext = 0;
    startPhase(n);
    return;
  }

  for (uint8_t i = 0; i < 4; i++)
    if (motionLeg[i].active) return;   // 本階段還有腳在動

  switch (mode) {
    case M_SETTLE:                     // 收腳 → 站立
      if (phase < SETTLE_PHASES) startPhase(phase + 1);
      else beginStand();
      return;

    case M_STANDING:                   // 站立完成 → 站立態（可接任意指令）
      if (phase < STAND_PHASES) {
        gapNext  = phase + 1;
        gapUntil = millis() + (phase >= 4 ? STAND_GAP1_MS : STAND_GAP2_MS);
        return;
      }
      Serial.println("站立完成，可執行任意指令");
      phase = 0;
      mode = M_IDLE;
      curTable = gaitPhase;
      return;

    case M_TURN: {                     // 轉向：循環 2~6
      uint8_t next = (phase < TURN_PHASES) ? phase + 1 : 2;
      if (pauseReq) { turnResume = next; finishPause(); return; }
      startPhase(next);
      return;
    }

    case M_WALK: {                     // 走路：循環 2~5
      uint8_t next = (phase < PHASES) ? phase + 1 : 2;
      if (pauseReq) { walkResume = next; finishPause(); return; }
      startPhase(next);
      return;
    }

    default:
      phase = 0;
      return;
  }
}

// ---------- 指令 ----------
void softStop() {                      // e：立刻中斷，依序收腳後站立
  if (!isRunning()) {
    Serial.println(mode == M_IDLE ? "已在站立態" : "目前沒有動作");
    return;
  }
  Serial.println("收腳後站立");
  for (int i = 0; i < 4; i++) motionLeg[i].active = false;
  clearPlans();
  mode = M_SETTLE;
  curTable = settlePhase;
  startPhase(1);
}

void stand() {                         // t
  if (blocked(false)) return;
  if (mode == M_HOME || mode == M_IDLE) beginStand();
  else softStop();                     // 走路 / 轉向中 → 收腳後自動站立
}

void cmdWalk() {                       // w
  if (blocked(true)) return;
  switch (mode) {
    case M_IDLE: beginWalk(); break;   // 有暫停位置就從那裡繼續
    case M_WALK: pauseReq = false; pendingTurn = 0; Serial.println("繼續走"); break;
    case M_TURN:
      pauseReq = true; pendingTurn = 0; pendingWalk = true;
      Serial.println("先停止轉向，再前進");
      break;
    default: break;
  }
}

void pauseCmd() {                      // p：停在腳著地的位置
  if (!isRunning()) { Serial.println("目前沒有動作"); return; }
  pauseReq = true; pendingTurn = 0; pendingWalk = false;
  Serial.println("將在腳著地時停住");
}

void turnCommand(int8_t dir) {         // a / d：按住持續轉，放手停住
  if (blocked(true)) return;
  lastBeat = millis();
  holdWatch = viaWeb;
  switch (mode) {
    case M_IDLE: beginTurn(dir); break;
    case M_WALK:
      pauseReq = true; pendingTurn = dir; pendingWalk = false;
      Serial.println("先停住，再轉向");
      break;
    case M_TURN:
      if (turnDir == dir) { pauseReq = false; pendingTurn = 0; pendingWalk = false; }
      else { pauseReq = true; pendingTurn = dir; pendingWalk = false; }
      break;
    default: break;
  }
}

void action3() {
  Serial.println("動作 3：尚未設定");
}

// ---------- 指令入口 ----------
void handleCommand(char c) {
  switch (c) {
    case 's': stopAll();        break;   // 任何狀態，最高優先
    case 'r': reload();         break;   // 任何狀態
    case 't': stand();          break;
    case 'w': cmdWalk();        break;
    case 'p': pauseCmd();       break;
    case 'e': softStop();       break;
    case 'a': turnCommand(-1);  break;
    case 'd': turnCommand(+1);  break;
    case 'h':                   break;   // 心跳
    case 'c': action3();        break;
    default:  Serial.println("指令：s 斷電 / r 歸位 / t 站立 / w 走 / p 停住 / e 收腳站立 / a 左轉 / d 右轉"); break;
  }
}

const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<style>
:root{--bg:#f2f1ec;--fg:#222;--pad:rgba(0,0,0,.08);--padb:rgba(0,0,0,.35);
  --btnb:rgba(0,0,0,.4);--sh:rgba(0,0,0,.18);
  --hint:#667;--press:rgba(0,0,0,.22);--inset:rgba(0,0,0,.12)}
:root.dark{--bg:#1d2733;--fg:#fff;--pad:rgba(255,255,255,.3);--padb:rgba(255,255,255,.75);
  --btnb:rgba(255,255,255,.8);--sh:rgba(0,0,0,.35);
  --hint:#9fb3c8;--press:rgba(255,255,255,.65);--inset:rgba(0,0,0,.25)}

*{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none}
html{background:var(--bg)}
html,body{margin:0;height:100%;overflow:hidden;color:var(--fg);
  font-family:sans-serif;touch-action:none}
body{background:transparent}

#top{position:fixed;top:8px;left:0;right:0;text-align:center;pointer-events:none;z-index:5}
#st{display:inline-block;padding:4px 14px;border-radius:14px;font-size:14px;font-weight:bold}
#st.dark{background:#000;color:#fff}
#st.light{background:#fff;color:#000;border:1px solid #0003}

#gear{position:fixed;top:6px;right:8px;width:44px;height:44px;border-radius:50%;z-index:12;
  background:var(--pad);border:2px solid var(--btnb);color:#111;
  display:flex;align-items:center;justify-content:center}
#gear svg{width:62%;height:62%}

#fs{position:fixed;top:6px;left:8px;width:44px;height:44px;border-radius:50%;z-index:12;
  background:var(--pad);border:2px solid var(--btnb);color:#111;
  display:flex;align-items:center;justify-content:center}
#fs svg{width:56%;height:56%}

#stickWrap{position:fixed;width:170px;height:170px}
#base{position:absolute;inset:0;border-radius:50%;
  background:var(--pad);border:3px solid var(--padb);
  box-shadow:inset 0 0 16px var(--inset)}
#knob{position:absolute;width:46%;height:46%;left:27%;top:27%;border-radius:50%;
  background:radial-gradient(circle at 38% 30%,#555 0%,#111 60%,#000 100%);
  border:2px solid rgba(255,255,255,.55);box-shadow:0 3px 8px rgba(0,0,0,.55)}

.b{position:fixed;width:64px;height:64px;border-radius:50%;
  background:var(--pad);border:3px solid var(--btnb);color:#111;
  display:flex;flex-direction:column;align-items:center;justify-content:center;
  box-shadow:0 3px 8px var(--sh)}
.b svg{width:46%;height:46%}
.b .tx{font-size:11px;font-weight:bold;line-height:1;margin-top:3px}
.b:active{background:var(--press);transform:scale(.92)}
#bS{color:#b00020}

#hint{position:fixed;left:2vw;bottom:1.2vh;font-size:11px;color:var(--hint);pointer-events:none}

.editing .mv{outline:2px dashed #e0a800;outline-offset:3px}
.editing .b:active{transform:none;background:var(--pad)}
#editbar{display:none;position:fixed;top:50px;left:50%;transform:translateX(-50%);z-index:15;
  background:#000c;color:#fff;border:1px solid #ffd84d;border-radius:12px;padding:6px 10px;
  font-size:13px;white-space:nowrap}
#editbar button{margin-left:8px}

/* ---------- 設定面板：可上下左右滑動，字體可調 ---------- */
#panel{display:none;position:fixed;inset:4vh 5vw;z-index:15;background:#26323ff5;color:#fff;
  border:2px solid #fff4;border-radius:14px;padding:10px 22px 20px 14px;
  overflow:auto;-webkit-overflow-scrolling:touch;overscroll-behavior:contain;
  touch-action:pan-x pan-y;font-size:13px;scrollbar-width:none}
#panel::-webkit-scrollbar{display:none}
#panel *{touch-action:pan-x pan-y}
#panel input[type=range]{touch-action:pan-y}          /* 橫拖動滑桿、直滑捲動面板 */
#panel input{-webkit-user-select:text;user-select:text}
.ph{display:flex;align-items:center;justify-content:space-between;gap:6px;margin-bottom:8px;flex-wrap:wrap}
.tabs{display:flex;flex-wrap:wrap;gap:4px}
.tools{display:flex;flex-wrap:wrap;gap:4px}
.tabs button.on,.seg button.on{background:#fff;color:#000}
.sec{display:none}.sec.on{display:block}
.row{display:flex;align-items:center;gap:.6em;margin:.5em 0;font-size:1em;flex-wrap:wrap}
.row label{flex:0 1 7em;min-width:4.5em}
.row input[type=range]{flex:1 1 6em;min-width:5em}
.num{width:4.6em;flex:none;font-size:1em;padding:.25em .35em;border-radius:6px;
  border:1px solid #fff5;background:#1b2530;color:#fff;text-align:right}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(17em,1fr));gap:0 22px}
.seg{display:inline-flex;flex-wrap:wrap;gap:4px}
button.g{background:#3a4a5c;color:#fff;border:1px solid #fff5;border-radius:8px;
  padding:.5em .8em;font-size:1em}
button.g:disabled{opacity:.35}
button.p{background:#2e9e5b}
.msg{font-size:.9em;color:#ffd84d;margin-left:8px}
.sub{font-size:.9em;color:#9fb3c8;margin:.8em 0 .2em}

/* ---------- 常駐捲軸（自繪）---------- */
.sbar{display:none;position:fixed;z-index:16;border-radius:6px;background:#ffffff26;touch-action:none}
.sbar i{position:absolute;border-radius:6px;background:#9fb3c8}
.sbar i:active{background:#cfe0f0}
#vbar{width:10px}#vbar i{left:0;right:0}
#hbar{height:10px}#hbar i{top:0;bottom:0}

#rot{display:none;position:fixed;inset:0;background:var(--bg);color:var(--fg);z-index:30;
  align-items:center;justify-content:center;font-size:20px;text-align:center;padding:30px}
@media (orientation:portrait){#rot{display:flex}}
</style></head><body>

<div id="rot" data-i="rot"></div>
<div id="top"><span id="st" class="dark">…</span></div>

<div id="gear"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor">
  <circle cx="12" cy="12" r="8.5" stroke-width="3" stroke-dasharray="2.67 2.67"/>
  <circle cx="12" cy="12" r="6" stroke-width="3"/>
  <circle cx="12" cy="12" r="1.8" fill="currentColor" stroke="none"/></svg></div>

<div id="fs"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/></svg></div>

<div id="stickWrap" class="mv">
  <div id="base"></div>
  <div id="knob"></div>
</div>
<div id="hint" data-i="hint"></div>

<div class="b mv" id="bT"><svg viewBox="0 0 24 24" fill="currentColor"><path d="M7 4l13 8-13 8z"/></svg><span class="tx" data-i="stand"></span></div>
<div class="b mv" id="bE"><svg viewBox="0 0 24 24" fill="currentColor"><rect x="3" y="7" width="18" height="1.8"/><rect x="7" y="8.8" width="10" height="4.5"/></svg><span class="tx" data-i="rest"></span></div>
<div class="b mv" id="bR"><svg viewBox="0 0 24 24" fill="currentColor"><path d="M3 11.5 12 3l9 8.5h-2.6V20h-4.8v-6h-3.2v6H5.6v-8.5z"/></svg><span class="tx" data-i="home"></span></div>
<div class="b mv" id="bS"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3.4" stroke-linecap="round"><path d="M5 5l14 14M19 5L5 19"/></svg><span class="tx" data-i="off"></span></div>

<div id="editbar"><span data-i="dragHint"></span>
  <button class="g" id="eUndo" data-i="undo"></button>
  <button class="g" id="eReset" data-i="reset"></button><button class="g p" id="eDone" data-i="done"></button></div>

<div class="sbar" id="vbar"><i></i></div>
<div class="sbar" id="hbar"><i></i></div>

<div id="panel">
  <div class="ph">
    <div class="tabs">
      <button class="g on" data-tab="g" data-i="tGeneral"></button>
      <button class="g" data-tab="l" data-i="tLayout"></button>
      <button class="g" data-tab="t" data-i="tLift"></button>
      <button class="g" data-tab="s" data-i="tStand"></button>
    </div>
    <div class="tools">
      <button class="g" id="pUndo" data-i="undo"></button>
      <button class="g" id="pfDown">A−</button>
      <button class="g" id="pfUp">A+</button>
      <button class="g" id="pClose">✕</button>
    </div>
  </div>

  <div class="sec on" id="sec-g">
    <div class="row"><label data-i="language"></label>
      <div class="seg" id="segLang"><button class="g" data-v="en">English</button><button class="g" data-v="zh">中文</button></div></div>
    <div class="row"><label data-i="statusStyle"></label>
      <div class="seg" id="segBar"><button class="g" data-v="dark" data-i="barDark"></button><button class="g" data-v="light" data-i="barLight"></button></div></div>
    <div class="row"><label data-i="theme"></label>
      <div class="seg" id="segTheme"><button class="g" data-v="light" data-i="themeLight"></button><button class="g" data-v="dark" data-i="themeDark"></button></div></div>
    <div class="row"><label data-i="bgColor"></label>
      <input type="color" id="bgPick" value="#f2f1ec">
      <button class="g" id="bgReset" data-i="bgDefault"></button></div>
    <div class="row"><label data-i="fullscreen"></label>
      <div class="seg" id="segFs"><button class="g" data-v="1" data-i="on"></button><button class="g" data-v="0" data-i="off2"></button></div></div>
  </div>

  <div class="sec" id="sec-l">
    <div class="row"><button class="g" id="pEdit" data-i="editPos"></button>
      <button class="g" id="pResetAll" data-i="resetAll"></button></div>
    <div class="grid" id="sizeGrid"></div>
  </div>

  <div class="sec" id="sec-t">
    <div class="sub" data-i="tibSub"></div>
    <div class="grid" id="liftGrid"></div>
    <div class="row"><label style="flex:none"><input type="checkbox" id="link" checked> <span data-i="link"></span></label></div>
    <div class="sub" data-i="femSub"></div>
    <div id="femBox"></div>
    <div class="sub"><span data-i="liveHint"></span><span class="msg" id="msg"></span></div>
  </div>

  <div class="sec" id="sec-s">
    <div class="sub" data-i="standSub"></div>
    <div class="grid" id="standGrid"></div>
    <div class="sub" data-i="standSeq"></div>
    <div id="seqBox"></div>
    <div class="row"><button class="g" id="sDef" data-i="standDef"></button><span class="msg" id="msg2"></span></div>
    <div class="sub" data-i="liveHint"></div>
    <div class="sub" data-i="standHint"></div>
  </div>
</div>

<script>
const $=id=>document.getElementById(id);
const ROOT=document.documentElement;

const TX={
 en:{stand:'Stand',rest:'Rest',home:'Home',off:'Off',
  hint:'Up: walk · Down: stop · Left/Right: hold to turn',
  rot:'Please rotate your phone ↻',
  dragHint:'Drag the stick / buttons',reset:'Reset',done:'Done',undo:'↶ Undo',
  tGeneral:'General',tLayout:'Layout',tLift:'Leg lift',tStand:'Stand',
  language:'Language',statusStyle:'Status bar',barDark:'White on black',barLight:'Black on white',
  theme:'Theme',themeLight:'Light',themeDark:'Dark',bgColor:'Background color',bgDefault:'Default',
  on:'On',off2:'Off',
  fullscreen:'Fullscreen',fsNo:'Fullscreen not supported (iPhone: Add to Home Screen)',
  editPos:'Edit positions',resetAll:'Reset layout & size',
  szStick:'Joystick',szT:'Stand',szE:'Rest',szR:'Home',szS:'Off',
  tibSub:'Foot lift (tibia, per leg)',femSub:'Leg raise while stepping (femur, all legs)',
  femurLift:'Femur raise',
  standSub:'Standing pose (per leg)',standSeq:'Stand-up sequence',
  colFemur:'Femur',colTibia:'Tibia',colTuck:'Tuck',
  legUp:'Tuck leg raise',riseMs:'Rise time (ms)',standDef:'Restore defaults',
  liveHint:'Changes are applied and saved as soon as you release the slider.',
  standHint:'Press Home then Stand to see the new pose.',
  legA:'A front-left',legB:'B front-right',legC:'C rear-left',legD:'D rear-right',
  link:'Link all legs',saved:'Saved',undone:'Undone',
  fail:'Connection failed',readFail:'Read failed',busy:'Busy: stop first'},
 zh:{stand:'站立',rest:'收腳',home:'歸位',off:'斷電',
  hint:'上：前進　下：停住　左右：按住轉向',
  rot:'請將手機橫放 ↻',
  dragHint:'拖曳搖桿 / 按鈕',reset:'重設',done:'完成',undo:'↶ 撤銷',
  tGeneral:'一般',tLayout:'版面',tLift:'抬腿',tStand:'站立',
  language:'語言',statusStyle:'狀態列',barDark:'黑底白字',barLight:'白底黑字',
  theme:'主題',themeLight:'淺色',themeDark:'深色',bgColor:'背景顏色',bgDefault:'預設',
  on:'開',off2:'關',
  fullscreen:'全螢幕',fsNo:'此瀏覽器不支援全螢幕（iPhone 請加入主畫面）',
  editPos:'編輯位置',resetAll:'重設版面與大小',
  szStick:'搖桿',szT:'站立',szE:'收腳',szR:'歸位',szS:'斷電',
  tibSub:'腳尖抬起（各腳）',femSub:'擺腿時腳中抬高（四腳共用）',
  femurLift:'腳中抬高',
  standSub:'站姿角度（各腳）',standSeq:'站起流程',
  colFemur:'腳中',colTibia:'腳尖',colTuck:'收腳量',
  legUp:'收腳抬高',riseMs:'抬升時間 (ms)',standDef:'還原預設值',
  liveHint:'放開滑桿（或輸入後按 Enter）就會立即套用並儲存。',
  standHint:'按「歸位」再「站立」即可看到新站姿。',
  legA:'A 左前',legB:'B 右前',legC:'C 左後',legD:'D 右後',
  link:'四腳連動',saved:'已套用並儲存',undone:'已撤銷',
  fail:'連線失敗',readFail:'讀取失敗',busy:'動作中，請先停住再調整'}
};
const SMAP={'斷電（請按歸位）':'Off (press Home)','歸位中…':'Homing…',
 '已歸位（請按站立）':'Home (press Stand)','站立態':'Standing',
 '停住（可繼續走）':'Paused (can resume)','停住中…':'Stopping…',
 '走路中':'Walking','轉向中':'Turning','收腳中…':'Resting…','站立中…':'Standing up…'};

const SIZE_DEF={stickWrap:170,bT:88,bE:64,bR:64,bS:64};
const POS_DEF={stickWrap:[4,50],bT:[84,56],bE:[72,38],bR:[62,66],bS:[88,28]};
const PF_MIN=10, PF_MAX=24;
let cfg={lang:'en',bar:'dark',theme:'light',bg:'',pf:13,sz:Object.assign({},SIZE_DEF)};
let layout={};
try{ const c=JSON.parse(localStorage.getItem('cfg3')||'null'); if(c) cfg=Object.assign(cfg,c,{sz:Object.assign({},SIZE_DEF,c.sz||{})}); }catch(e){}
try{ layout=JSON.parse(localStorage.getItem('layout3')||'{}'); }catch(e){}
function saveCfg(){ try{localStorage.setItem('cfg3',JSON.stringify(cfg));}catch(e){} }
function saveLayout(){ try{localStorage.setItem('layout3',JSON.stringify(layout));}catch(e){} }
const t=k=>(TX[cfg.lang]&&TX[cfg.lang][k])||TX.en[k]||k;

/* ---------- 狀態列 ---------- */
let rawStatus='';
function show(raw){
  rawStatus=raw;
  $('st').textContent=(cfg.lang==='en'&&SMAP[raw])?SMAP[raw]:raw;
}
function showFail(){ rawStatus=''; $('st').textContent=t('fail'); }
function send(c){
  fetch('/cmd?c='+c,{cache:'no-store'}).then(r=>r.text()).then(show).catch(showFail);
}
setInterval(()=>{ fetch('/st',{cache:'no-store'}).then(r=>r.text()).then(show).catch(showFail); },1200);

/* ---------- 常駐捲軸 ---------- */
const P=$('panel'), VB=$('vbar'), HB=$('hbar');
const VT=VB.firstElementChild, HT=HB.firstElementChild;
function updBars(){
  if(P.style.display!=='block'){ VB.style.display=HB.style.display='none'; return; }
  const r=P.getBoundingClientRect();
  // 直向：面板打開就一直顯示
  const vh=r.height-16, vMax=P.scrollHeight-P.clientHeight;
  const vth=Math.max(28, vh*Math.min(1,P.clientHeight/P.scrollHeight));
  VB.style.display='block';
  VB.style.left=(r.right-14)+'px'; VB.style.top=(r.top+8)+'px'; VB.style.height=vh+'px';
  VT.style.height=vth+'px';
  VT.style.top=(vMax>0?(vh-vth)*P.scrollTop/vMax:0)+'px';
  VB.style.opacity=vMax>0?1:.35;
  // 橫向：內容比面板寬時才顯示
  const hMax=P.scrollWidth-P.clientWidth;
  if(hMax>2){
    const hw=r.width-30, hth=Math.max(28, hw*P.clientWidth/P.scrollWidth);
    HB.style.display='block';
    HB.style.left=(r.left+8)+'px'; HB.style.top=(r.bottom-14)+'px'; HB.style.width=hw+'px';
    HT.style.width=hth+'px';
    HT.style.left=((hw-hth)*P.scrollLeft/hMax)+'px';
  } else HB.style.display='none';
}
function dragBar(bar,thumb,vertical){
  let on=false, off=0;
  const go=ev=>{
    const r=bar.getBoundingClientRect();
    const len=vertical?r.height:r.width;
    const th=vertical?thumb.offsetHeight:thumb.offsetWidth;
    const pos=(vertical?ev.clientY-r.top:ev.clientX-r.left)-off;
    const k=Math.min(1,Math.max(0,pos/Math.max(1,len-th)));
    if(vertical) P.scrollTop=k*(P.scrollHeight-P.clientHeight);
    else P.scrollLeft=k*(P.scrollWidth-P.clientWidth);
  };
  bar.addEventListener('pointerdown',ev=>{
    ev.preventDefault(); on=true; bar.setPointerCapture(ev.pointerId);
    const tr=thumb.getBoundingClientRect();
    const inThumb=vertical?(ev.clientY>=tr.top&&ev.clientY<=tr.bottom)
                          :(ev.clientX>=tr.left&&ev.clientX<=tr.right);
    const th=vertical?tr.height:tr.width;
    off=inThumb?(vertical?ev.clientY-tr.top:ev.clientX-tr.left):th/2;   // 點軌道：跳到該位置
    go(ev);
  });
  bar.addEventListener('pointermove',ev=>{ if(on) go(ev); });
  bar.addEventListener('pointerup',()=>{ on=false; });
  bar.addEventListener('pointercancel',()=>{ on=false; });
}
dragBar(VB,VT,true); dragBar(HB,HT,false);
P.addEventListener('scroll',updBars);
window.addEventListener('resize',updBars);

/* ---------- 撤銷（所有改動共用一個步驟清單）---------- */
const UNDO=[];
function updUndo(){ const d=!UNDO.length; $('pUndo').disabled=d; $('eUndo').disabled=d; }
function pushU(e){ UNDO.push(e); if(UNDO.length>50) UNDO.shift(); updUndo(); }
let snapT=0;
function snapLocal(){                 // 記錄目前的本機設定（同一個動作只記一次）
  const now=Date.now(); if(now-snapT<300) return; snapT=now;
  pushU({k:'local',cfg:JSON.stringify(cfg),layout:JSON.stringify(layout)});
}

/* ---------- 滑桿 + 數字輸入 ---------- */
function makeRow(parent,lk,mn,mx,st){
  st=st||1;
  const row=document.createElement('div'); row.className='row';
  const lab=document.createElement('label'); lab.dataset.i=lk;
  const rg=document.createElement('input'); rg.type='range'; rg.min=mn; rg.max=mx; rg.step=st;
  const nm=document.createElement('input'); nm.type='number'; nm.className='num';
  nm.min=mn; nm.max=mx; nm.step=st;
  rg.addEventListener('input',()=>{ nm.value=rg.value; });
  const commit=()=>{
    let v=parseFloat(nm.value);
    if(isNaN(v)){ nm.value=rg.value; return; }
    v=Math.min(mx,Math.max(mn,v));
    if(String(v)===rg.value){ nm.value=rg.value; return; }
    rg.value=v; nm.value=rg.value;
    rg.dispatchEvent(new Event('input'));
    rg.dispatchEvent(new Event('change'));
  };
  nm.addEventListener('change',commit);
  nm.addEventListener('keydown',e=>{ if(e.key==='Enter'){ commit(); nm.blur(); } });
  rg.num=nm;
  row.append(lab,rg,nm); parent.appendChild(row);
  return rg;
}
function setR(rg,v){ rg.value=v; rg.num.value=rg.value; }
function undoable(rg){               // 本機設定的滑桿：開始操作時記錄撤銷點
  rg.addEventListener('pointerdown',snapLocal);
  rg.num.addEventListener('focus',snapLocal);
}

/* ---------- 套用外觀 ---------- */
const IDS=['stickWrap','bT','bE','bR','bS'];
const SZ_KEY={stickWrap:'szStick',bT:'szT',bE:'szE',bR:'szR',bS:'szS'};
function applyLang(){
  document.querySelectorAll('[data-i]').forEach(e=>{ e.textContent=t(e.dataset.i); });
  document.querySelectorAll('#segLang button').forEach(b=>b.classList.toggle('on',b.dataset.v===cfg.lang));
  if(rawStatus) show(rawStatus);
  updBars();
}
function applyBar(){
  $('st').className=cfg.bar;
  document.querySelectorAll('#segBar button').forEach(b=>b.classList.toggle('on',b.dataset.v===cfg.bar));
}
function applyTheme(){
  ROOT.classList.toggle('dark',cfg.theme==='dark');
  if(cfg.bg) ROOT.style.setProperty('--bg',cfg.bg);
  else ROOT.style.removeProperty('--bg');
  $('bgPick').value=cfg.bg||(cfg.theme==='dark'?'#1d2733':'#f2f1ec');
  document.querySelectorAll('#segTheme button').forEach(b=>b.classList.toggle('on',b.dataset.v===cfg.theme));
}
function applySizes(){
  IDS.forEach(id=>{
    const s=cfg.sz[id], el=$(id);
    el.style.width=el.style.height=s+'px';
    if(id!=='stickWrap'){ const tx=el.querySelector('.tx'); if(tx) tx.style.fontSize=Math.max(9,Math.round(s*0.17))+'px'; }
  });
}
function applyPf(){ P.style.fontSize=cfg.pf+'px'; updBars(); }
function place(id){
  const p=layout[id]||POS_DEF[id], el=$(id);
  el.style.left=p[0]+'%'; el.style.top=p[1]+'%';
}

/* ---------- 全螢幕 ---------- */
function fsElem(){ return document.fullscreenElement||document.webkitFullscreenElement; }
function fsSupported(){ return !!(ROOT.requestFullscreen||ROOT.webkitRequestFullscreen); }
function fsEnter(){
  const p=(ROOT.requestFullscreen||ROOT.webkitRequestFullscreen).call(ROOT);
  if(p&&p.catch) p.catch(()=>{});
  try{ if(screen.orientation&&screen.orientation.lock) screen.orientation.lock('landscape').catch(()=>{}); }catch(x){}
}
function fsExit(){
  try{ if(screen.orientation&&screen.orientation.unlock) screen.orientation.unlock(); }catch(x){}
  (document.exitFullscreen||document.webkitExitFullscreen).call(document);
}
function fsToggle(){
  if(!fsSupported()){ $('st').textContent=t('fsNo'); return; }
  if(fsElem()) fsExit(); else fsEnter();
}
function applyFs(){
  const on=!!fsElem();
  document.querySelectorAll('#segFs button').forEach(b=>b.classList.toggle('on',(+b.dataset.v===1)===on));
  setTimeout(updBars,200);
}
$('fs').addEventListener('pointerdown',ev=>{ ev.preventDefault(); fsToggle(); });
document.querySelectorAll('#segFs button').forEach(b=>b.onclick=()=>{
  if((+b.dataset.v===1)!==!!fsElem()) fsToggle();
});
document.addEventListener('fullscreenchange',applyFs);
document.addEventListener('webkitfullscreenchange',applyFs);

/* ---------- 一般設定 ---------- */
document.querySelectorAll('#segLang button').forEach(b=>b.onclick=()=>{ snapLocal(); cfg.lang=b.dataset.v; saveCfg(); applyLang(); });
document.querySelectorAll('#segBar button').forEach(b=>b.onclick=()=>{ snapLocal(); cfg.bar=b.dataset.v; saveCfg(); applyBar(); });
document.querySelectorAll('#segTheme button').forEach(b=>b.onclick=()=>{ snapLocal(); cfg.theme=b.dataset.v; cfg.bg=''; saveCfg(); applyTheme(); });
$('bgPick').addEventListener('pointerdown',snapLocal);
$('bgPick').addEventListener('focus',snapLocal);
$('bgPick').addEventListener('input',e=>{ cfg.bg=e.target.value; saveCfg(); applyTheme(); });
$('bgReset').onclick=()=>{ snapLocal(); cfg.bg=''; saveCfg(); applyTheme(); };

/* ---------- 設定字體大小（只影響設定面板）---------- */
$('pfDown').onclick=()=>{ if(cfg.pf<=PF_MIN) return; snapLocal(); cfg.pf--; saveCfg(); applyPf(); };
$('pfUp').onclick  =()=>{ if(cfg.pf>=PF_MAX) return; snapLocal(); cfg.pf++; saveCfg(); applyPf(); };

/* ---------- 版面：大小 ---------- */
const SZR={};
IDS.forEach(id=>{
  const rg=makeRow($('sizeGrid'),SZ_KEY[id],id==='stickWrap'?110:44,id==='stickWrap'?240:120);
  undoable(rg);
  rg.addEventListener('input',()=>{ cfg.sz[id]=+rg.value; applySizes(); saveCfg(); });
  SZR[id]=rg;
});
function syncSizeUI(){ IDS.forEach(id=>setR(SZR[id],cfg.sz[id])); }

/* ---------- 版面：位置 ---------- */
let edit=false;
IDS.forEach(id=>{
  const el=$(id); let drag=null;
  el.addEventListener('pointerdown',ev=>{
    if(!edit) return;
    ev.preventDefault(); ev.stopPropagation();
    snapLocal();
    const r=el.getBoundingClientRect();
    drag={ox:ev.clientX-r.left,oy:ev.clientY-r.top,pid:ev.pointerId};
    el.setPointerCapture(ev.pointerId);
  },true);
  el.addEventListener('pointermove',ev=>{
    if(!edit||!drag||ev.pointerId!==drag.pid) return;
    const W=innerWidth,H=innerHeight,r=el.getBoundingClientRect();
    let x=ev.clientX-drag.ox, y=ev.clientY-drag.oy;
    x=Math.max(0,Math.min(W-r.width,x)); y=Math.max(0,Math.min(H-r.height,y));
    layout[id]=[+(x/W*100).toFixed(1),+(y/H*100).toFixed(1)];
    place(id);
  },true);
  el.addEventListener('pointerup',()=>{ if(drag) saveLayout(); drag=null; },true);
  el.addEventListener('pointercancel',()=>{drag=null;},true);
});
function setEdit(on){
  edit=on;
  document.body.classList.toggle('editing',on);
  $('editbar').style.display=on?'block':'none';
  if(!on) saveLayout();
}
$('eDone').onclick=()=>setEdit(false);
$('eReset').onclick=()=>{ snapLocal(); layout={}; IDS.forEach(place); saveLayout(); };
$('pEdit').onclick=()=>{ P.style.display='none'; updBars(); setEdit(true); };
$('pResetAll').onclick=()=>{
  snapLocal();
  layout={}; cfg.sz=Object.assign({},SIZE_DEF);
  saveLayout(); saveCfg(); IDS.forEach(place); applySizes(); syncSizeUI();
};

/* ---------- 功能按鈕 ---------- */
[['bT','t'],['bE','e'],['bR','r'],['bS','s']].forEach(([id,c])=>{
  $(id).addEventListener('pointerdown',ev=>{
    if(edit) return;
    ev.preventDefault(); send(c);
  });
});

/* ---------- 搖桿 ---------- */
const wrap=$('stickWrap'), knob=$('knob');
let pid=null, zone='none', timer=null;
function setZone(z){
  if(z===zone) return;
  const prev=zone; zone=z;
  clearInterval(timer); timer=null;
  if(z==='up') send('w');
  else if(z==='down') send('p');
  else if(z==='left'||z==='right'){
    send(z==='left'?'a':'d');
    timer=setInterval(()=>send('h'),400);
  } else if(prev==='left'||prev==='right'){
    send('p');
  }
}
function move(ev){
  const r=wrap.getBoundingClientRect();
  const R=r.width*0.3, DEAD=0.35*R;
  let dx=ev.clientX-(r.left+r.width/2), dy=ev.clientY-(r.top+r.height/2);
  const d=Math.hypot(dx,dy);
  if(d>R){dx*=R/d;dy*=R/d;}
  knob.style.transform='translate('+dx+'px,'+dy+'px)';
  let z='none';
  if(d>DEAD){
    if(Math.abs(dy)>Math.abs(dx)) z=dy<0?'up':'down';
    else z=dx<0?'left':'right';
  }
  setZone(z);
}
function release(){ pid=null; knob.style.transform='translate(0,0)'; setZone('none'); }
wrap.addEventListener('pointerdown',ev=>{
  if(edit) return;
  ev.preventDefault(); pid=ev.pointerId; wrap.setPointerCapture(pid); move(ev);
});
wrap.addEventListener('pointermove',ev=>{ if(!edit&&ev.pointerId===pid) move(ev); });
wrap.addEventListener('pointerup',ev=>{ if(ev.pointerId===pid) release(); });
wrap.addEventListener('pointercancel',release);
document.addEventListener('visibilitychange',()=>{ if(document.hidden) release(); });
document.addEventListener('contextmenu',e=>e.preventDefault());

/* ---------- 抬腿（改動即時送到 ESP32）---------- */
const LEGK=['legA','legB','legC','legD'];
const sl=LEGK.map(k=>makeRow($('liftGrid'),k,0,60));
sl.forEach(rg=>rg.addEventListener('input',()=>{
  if($('link').checked) sl.forEach(o=>{ if(o!==rg) setR(o,rg.value); });
}));
const fu=makeRow($('femBox'),'femurLift',0,40);
function msg(x){ $('msg').textContent=x; }
let lastLift='';
function fillLift(x){            // "a,b,c,d,f"
  const v=x.split(',');
  sl.forEach((s,i)=>{ if(v[i]!==undefined) setR(s,v[i]); });
  if(v[4]!==undefined) setR(fu,v[4]);
}
function liftQuery(v){ return '?'+['a','b','c','d'].map((k,i)=>k+'='+v[i]).join('&')+'&f='+v[4]; }
function liftReq(q,undoEntry){
  fetch('/lift'+q,{cache:'no-store'}).then(async r=>{
    const x=await r.text();
    if(r.ok){
      if(q && !undoEntry && lastLift && x!==lastLift) pushU({k:'lift',prev:lastLift});
      lastLift=x; fillLift(x);
      msg(undoEntry?t('undone'):(q?t('saved'):''));
    } else {
      if(undoEntry) pushU(undoEntry);
      else if(lastLift) fillLift(lastLift);          // 被拒絕：滑桿退回 ESP32 目前的值
      msg(x.indexOf('動作中')>=0?t('busy'):x);
    }
  }).catch(()=>{
    if(undoEntry) pushU(undoEntry); else if(lastLift) fillLift(lastLift);
    msg(q?t('fail'):t('readFail'));
  });
}
function sendLift(){ liftReq(liftQuery(sl.map(s=>s.value).concat([fu.value]))); }
sl.forEach(rg=>rg.addEventListener('change',sendLift));
fu.addEventListener('change',sendLift);

/* ---------- 站立（改動即時送到 ESP32）---------- */
const SF=[],ST=[],SK=[];
for(let i=0;i<4;i++){
  const box=document.createElement('div');
  const h=document.createElement('div'); h.className='sub'; h.dataset.i=LEGK[i]; box.appendChild(h);
  SF.push(makeRow(box,'colFemur',0,180));
  ST.push(makeRow(box,'colTibia',0,180));
  SK.push(makeRow(box,'colTuck',-40,40));
  $('standGrid').appendChild(box);
}
const su=makeRow($('seqBox'),'legUp',0,60);
const sr=makeRow($('seqBox'),'riseMs',500,6000,100);
function msg2(x){ $('msg2').textContent=x; }
let lastStand='';
function fillStand(x){           // "f0..f3,t0..t3,k0..k3,u,r"
  const v=x.split(',');
  if(v.length<14) return;
  for(let i=0;i<4;i++){ setR(SF[i],v[i]); setR(ST[i],v[4+i]); setR(SK[i],v[8+i]); }
  setR(su,v[12]); setR(sr,v[13]);
}
function standQuery(v){
  const q=[];
  for(let i=0;i<4;i++) q.push('f'+i+'='+v[i],'t'+i+'='+v[4+i],'k'+i+'='+v[8+i]);
  q.push('u='+v[12],'r='+v[13]);
  return '?'+q.join('&');
}
function standReq(q,undoEntry){
  fetch('/stand'+q,{cache:'no-store'}).then(async r=>{
    const x=await r.text();
    if(r.ok){
      if(q && !undoEntry && lastStand && x!==lastStand) pushU({k:'stand',prev:lastStand});
      lastStand=x; fillStand(x);
      msg2(undoEntry?t('undone'):(q?t('saved'):''));
    } else {
      if(undoEntry) pushU(undoEntry);
      else if(lastStand) fillStand(lastStand);
      msg2(x.indexOf('動作中')>=0?t('busy'):x);
    }
  }).catch(()=>{
    if(undoEntry) pushU(undoEntry); else if(lastStand) fillStand(lastStand);
    msg2(q?t('fail'):t('readFail'));
  });
}
function sendStand(){
  const v=SF.map(r=>r.value).concat(ST.map(r=>r.value),SK.map(r=>r.value),[su.value,sr.value]);
  standReq(standQuery(v));
}
SF.concat(ST,SK,[su,sr]).forEach(rg=>rg.addEventListener('change',sendStand));
$('sDef').onclick=()=>standReq('?def=1');

/* ---------- 撤銷執行 ---------- */
function undo(){
  const e=UNDO.pop(); updUndo();
  if(!e) return;
  if(e.k==='local'){
    cfg=JSON.parse(e.cfg); layout=JSON.parse(e.layout);
    saveCfg(); saveLayout(); applyAll();
  } else if(e.k==='lift'){
    liftReq(liftQuery(e.prev.split(',')),e);
  } else if(e.k==='stand'){
    standReq(standQuery(e.prev.split(',')),e);
  }
}
$('pUndo').onclick=undo;
$('eUndo').onclick=undo;

/* ---------- 設定面板 ---------- */
function openTab(k){
  document.querySelectorAll('.tabs button').forEach(b=>b.classList.toggle('on',b.dataset.tab===k));
  document.querySelectorAll('.sec').forEach(s=>s.classList.toggle('on',s.id==='sec-'+k));
  if(k==='t') liftReq('');
  if(k==='s') standReq('');
  if(k==='l') syncSizeUI();
  P.scrollTop=0; P.scrollLeft=0;
  updBars();
}
document.querySelectorAll('.tabs button').forEach(b=>b.onclick=()=>openTab(b.dataset.tab));
$('gear').addEventListener('pointerdown',ev=>{
  ev.preventDefault(); if(edit) return;
  P.style.display='block'; openTab('g');
});
$('pClose').onclick=()=>{ P.style.display='none'; updBars(); };

if(window.ResizeObserver){               // 內容大小改變（字體、分頁、資料載入）時更新捲軸
  const ro=new ResizeObserver(updBars);
  ro.observe(P); document.querySelectorAll('#panel .sec').forEach(s=>ro.observe(s));
}

function applyAll(){
  applySizes(); IDS.forEach(place); applyBar(); applyTheme(); applyLang(); applyPf(); syncSizeUI();
}
applyAll(); applyFs(); updUndo();
show('…');
</script></body></html>
)HTML";

void handleRoot() { server.send_P(200, "text/html; charset=utf-8", PAGE); }

void handleCmd() {
  if (!server.hasArg("c") || server.arg("c").length() == 0) {
    server.send(400, "text/plain; charset=utf-8", "missing c");
    return;
  }
  char c = server.arg("c")[0];
  viaWeb = true;
  lastBeat = millis();
  handleCommand(c);
  viaWeb = false;
  server.send(200, "text/plain; charset=utf-8", modeName());
}

void handleStatus() {
  server.send(200, "text/plain; charset=utf-8", modeName());
}

// /lift                → 回傳目前值 "a,b,c,d,f"（a~d = tibia 抬腿，f = femur 抬高）
// /lift?a=20&...&f=15  → 設定（只有斷電 / 歸位完成 / 站立態時才能改）
void handleLift() {
  if (server.hasArg("a") || server.hasArg("b") || server.hasArg("c") ||
      server.hasArg("d") || server.hasArg("f")) {
    if (!canEdit()) {
      server.send(409, "text/plain; charset=utf-8", "動作中，請先停住再調整");
      return;
    }
    const char* k[4] = {"a", "b", "c", "d"};
    float m[4];
    for (uint8_t i = 0; i < 4; i++)
      m[i] = server.hasArg(k[i]) ? server.arg(k[i]).toFloat() : fabsf(LIFT[i]);
    float f = server.hasArg("f") ? server.arg("f").toFloat() : WALK_FEMUR_UP;
    applyLift(m, f, true);
  }
  char buf[40];
  snprintf(buf, sizeof(buf), "%d,%d,%d,%d,%d",
           (int)lroundf(fabsf(LIFT[0])), (int)lroundf(fabsf(LIFT[1])),
           (int)lroundf(fabsf(LIFT[2])), (int)lroundf(fabsf(LIFT[3])),
           (int)lroundf(WALK_FEMUR_UP));
  server.send(200, "text/plain; charset=utf-8", buf);
}

// /stand        → 回傳 "f0,f1,f2,f3,t0,t1,t2,t3,k0,k1,k2,k3,u,r"
//                 f = 站姿 femur、t = 站姿 tibia、k = 收腳量、u = 收腳抬高、r = 抬升時間 ms
// /stand?f0=..  → 設定；/stand?def=1 → 還原預設（只有斷電 / 歸位完成 / 站立態時才能改）
void handleStand() {
  if (server.args() > 0) {
    if (!canEdit()) {
      server.send(409, "text/plain; charset=utf-8", "動作中，請先停住再調整");
      return;
    }
    if (server.hasArg("def")) {
      for (uint8_t i = 0; i < 4; i++) {
        STAND[i][0] = STAND_DEF[i][0];
        STAND[i][1] = STAND_DEF[i][1];
        TUCK[i]     = TUCK_DEF[i];
      }
      STAND_LEGUP = 30;
      STAND_RISE_MS = 2500;
    } else {
      for (uint8_t i = 0; i < 4; i++) {
        String f = String("f") + i, t = String("t") + i, k = String("k") + i;
        if (server.hasArg(f)) STAND[i][0] = constrain(server.arg(f).toFloat(), 0.0f, 180.0f);
        if (server.hasArg(t)) STAND[i][1] = constrain(server.arg(t).toFloat(), TIB_MIN[i], TIB_MAX[i]);
        if (server.hasArg(k)) TUCK[i]     = constrain(server.arg(k).toFloat(), -40.0f, 40.0f);
      }
      if (server.hasArg("u")) STAND_LEGUP   = constrain(server.arg("u").toFloat(), 0.0f, 60.0f);
      if (server.hasArg("r")) STAND_RISE_MS = (uint16_t)constrain(server.arg("r").toInt(), 500L, 6000L);
    }
    saveStand();
    rebuildAll();
  }
  String out;
  for (uint8_t i = 0; i < 4; i++) { out += (int)lroundf(STAND[i][0]); out += ','; }
  for (uint8_t i = 0; i < 4; i++) { out += (int)lroundf(STAND[i][1]); out += ','; }
  for (uint8_t i = 0; i < 4; i++) { out += (int)lroundf(TUCK[i]);     out += ','; }
  out += (int)lroundf(STAND_LEGUP); out += ',';
  out += STAND_RISE_MS;
  server.send(200, "text/plain; charset=utf-8", out);
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);    // ESP32 DevKit V1：SDA = GPIO21、SCL = GPIO22

  if (!pwm.begin()) {
    Serial.println("PCA9685 Not Found.（請檢查 SDA=GPIO21、SCL=GPIO22 接線）");
    while (true) delay(1000);
  } else {
    Serial.println("PCA9685 Found.");
  }
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  for (uint8_t i = 0; i < 4; i++) motionLeg[i].leg = i;

  for (int ch = 0; ch < 16; ch++) {
    pwm.setPWM(ch, 0, 4096);
    curAngle[ch] = NAN;
    lastUs[ch] = 0;
  }
  mode = M_OFF;
  Serial.println("Stop all output");

  prefs.begin("robot", false);
  loadStand();           // 先載入站姿（抬腿量要以站姿為基準計算）
  loadLift();            // 內部會呼叫 buildGait()、buildSettle()、buildStand()

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/st", handleStatus);
  server.on("/lift", handleLift);
  server.on("/stand", handleStand);
  server.begin();
}

void loop() {
  server.handleClient();

  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') handleCommand(c);
  }

  // 網頁按住轉向時若心跳中斷（斷線 / 手機當機），自動停住
  if (mode == M_TURN && holdWatch && !pauseReq && millis() - lastBeat > BEAT_TIMEOUT) {
    pauseReq = true; pendingTurn = 0; pendingWalk = false;
    Serial.println("訊號中斷，停止轉向");
  }

  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last >= UPDATE_MS) {
    last = now;
    updateReload();
    for (uint8_t i = 0; i < 4; i++) motionLeg[i].update();
    updatePhase();
  }
}