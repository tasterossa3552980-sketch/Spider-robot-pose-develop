#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);
WebServer server(80);
Preferences prefs;

const char* AP_SSID = "RobotDog";
const char* AP_PASS = "12345678";   // 至少 8 碼

// ---------- 設定 ----------
constexpr uint16_t SERVO_MIN_US = 600;
constexpr uint16_t SERVO_MAX_US = 2300;
constexpr uint16_t HYST_US      = 5;

const uint8_t legs[4][3] = {
  {0, 1, 2},
  {4, 5, 6},
  {8, 9, 10},
  {12, 13, 14},
};
const float HOME[4][3] = {
  {95, 160, 160},
  {90, 20, 25},
  {92, 25, 20},
  {100, 155, 160}
};

float    curAngle[16];
uint16_t lastUs[16] = {0};

// ---------- 步態參數（A 左前、B 右前、C 左後、D 右後）----------
constexpr float S = 25;
const float   CENTER[4]   = {95, 90, 92, 100};
const int8_t  DIR[4]      = {-1, +1, -1, +1};
const float   STAND[4][2] = {{130,130},{45,65},{55,55},{130,130}};
float         LIFT[4]     = {-20, +20, +20, -20};      // 由網頁設定，開機時從 Preferences 載入
const int8_t  LIFT_SGN[4] = {-1, +1, +1, -1};          // 方向固定，網頁只調大小
const float   TIB_MIN[4]  = {10, 20, 20, 10};          // tibia 可用範圍
const float   TIB_MAX[4]  = {160, 170, 170, 160};
const uint8_t ORDER[4]    = {0, 3, 1, 2};              // A D B C
constexpr uint16_t READY_MS = 800;
constexpr uint16_t LIFT_MS  = 200;
constexpr uint16_t SWING_MS = 400;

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

void setPose(Pose& p, uint8_t l, float x, float tibiaOff, uint16_t ms);   // 手動原型

constexpr uint8_t PHASES        = 5;   // 走路：1 = 就位，2~5 = 依序抬 A D B C
constexpr uint8_t TURN_PHASES   = 6;   // 轉向：1 = 機身先轉，2~5 = 換腳，6 = 機身轉；循環 2~6
constexpr uint8_t SETTLE_PHASES = 4;
constexpr uint8_t STAND_PHASES  = 1;   // 站立：四隻腳同時，每隻腳內部 3 步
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
    for (uint8_t l = 0; l < 4; l++)
      setPose(gaitPose[k + 1][l][0], l, x[l], (l == s) ? LIFT[l] : 0, LIFT_MS);

    for (uint8_t l = 0; l < 4; l++) {
      if (l == s) x[l] = S;
      else        x[l] -= 2 * S / 3;
    }

    for (uint8_t l = 0; l < 4; l++) {
      Pose* q = gaitPose[k + 1][l];
      setPose(q[1], l, x[l], (l == s) ? LIFT[l] : 0, SWING_MS);
      setPose(q[2], l, x[l], 0, LIFT_MS);
      gaitPhase[k + 1].s[l] = {q, 3};
    }
  }
}

// ---- 站姿：四隻腳同時，關節順序：femur+tibia 抬起 → 髖到中立 → tibia 放下 ----
constexpr uint16_t STAND_STEP_MS = 400;
void buildStand() {
  for (uint8_t l = 0; l < 4; l++) {
    Pose* q = standPose[0][l];
    q[0].a[0] = NAN;                                 // NAN = 髖維持目前角度
    q[0].a[1] = STAND[l][0];
    q[0].a[2] = STAND[l][1] + LIFT[l];
    q[0].ms   = STAND_STEP_MS;
    setPose(q[1], l, 0, LIFT[l], STAND_STEP_MS);     // 髖到中立
    setPose(q[2], l, 0, 0,       STAND_STEP_MS);     // tibia 放下
    standPhase[0].s[l] = {q, 3};
  }
}

// ---- 收腳：依序抬腿、髖回中立、放下 ----
constexpr uint16_t SETTLE_LIFT_MS = 500;
constexpr uint16_t SETTLE_DOWN_MS = 300;
void buildSettle() {
  for (uint8_t k = 0; k < SETTLE_PHASES; k++) {
    uint8_t s = ORDER[k];
    for (uint8_t l = 0; l < 4; l++) settlePhase[k].s[l] = {nullptr, 0};
    setPose(settlePose[k][0], s, 0, LIFT[s], SETTLE_LIFT_MS);
    setPose(settlePose[k][1], s, 0, 0,       SETTLE_DOWN_MS);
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
    setPose(q[0], s, xe[s], LIFT[s], TURN_LIFT_MS);
    setPose(q[1], s, xs[s], LIFT[s], TURN_SWING_MS);
    setPose(q[2], s, xs[s], 0,       TURN_LIFT_MS);
    turnPhase[k + 1].s[s] = {q, 3};
  }
  for (uint8_t l = 0; l < 4; l++) {                       // 階段 6：機身轉
    setPose(turnPose[5][l][0], l, xe[l], 0, TURN_BODY_MS);
    turnPhase[5].s[l] = {turnPose[5][l], 1};
  }
}

// ---- 抬腿設定（網頁調整，存在 Preferences）----
// m[i] = 抬腿大小 0~60，自動夾在 tibia 可用範圍內，並重建步態表
void applyLift(const float m[4], bool save) {
  for (uint8_t i = 0; i < 4; i++) {
    float mag = constrain(m[i], 0.0f, 60.0f);
    float tib = constrain(STAND[i][1] + LIFT_SGN[i] * mag, TIB_MIN[i], TIB_MAX[i]);
    LIFT[i] = tib - STAND[i][1];
    if (save) { char k[3] = {'l', char('0' + i), 0}; prefs.putFloat(k, fabsf(LIFT[i])); }
  }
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
  applyLift(m, false);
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

bool     viaWeb    = false;    // 目前指令是否來自網頁
bool     holdWatch = false;    // 轉向由網頁按住觸發 → 啟用心跳逾時
uint32_t lastBeat  = 0;

uint8_t  reloadStep = 0;
uint32_t reloadAt   = 0;

bool isRunning() { return mode == M_WALK || mode == M_TURN; }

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
  reloadAt = millis();
}

void updateReload() {
  if (mode != M_RELOAD) return;
  if ((int32_t)(millis() - reloadAt) < 0) return;

  if (reloadStep >= 6) {
    mode = M_HOME;
    Serial.println("reload done");
    return;
  }
  uint8_t grp = reloadStep / 3, j = reloadStep % 3;
  for (uint8_t k = 0; k < 2; k++) {
    uint8_t l = grp * 2 + k;
    setServoEx(legs[l][j], HOME[l][j], true);
  }
  reloadAt = millis() + (j < 2 ? 500 : 2000);
  reloadStep++;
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
  for (uint8_t i = 0; i < 4; i++)
    if (motionLeg[i].active) return;   // 本階段還有腳在動

  switch (mode) {
    case M_SETTLE:                     // 收腳 → 站立
      if (phase < SETTLE_PHASES) startPhase(phase + 1);
      else beginStand();
      return;

    case M_STANDING:                   // 站立完成 → 站立態（可接任意指令）
      if (phase < STAND_PHASES) { startPhase(phase + 1); return; }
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

// ---------- 手機網頁 ----------
const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<style>
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none}
html,body{margin:0;height:100%;overflow:hidden;background:#1d2733;color:#fff;
  font-family:sans-serif;touch-action:none}
#top{position:fixed;top:8px;left:0;right:0;text-align:center;font-size:15px;color:#9fb3c8;pointer-events:none}
#st{display:inline-block;padding:4px 14px;border-radius:14px;background:#0006}

#gear{position:fixed;top:6px;right:8px;width:44px;height:44px;border-radius:50%;z-index:12;
  background:rgba(60,60,60,.5);border:2px solid rgba(255,255,255,.6);font-size:24px;
  display:flex;align-items:center;justify-content:center}

/* 搖桿：半透明底盤 */
#stickWrap{position:fixed;width:170px;height:170px}
#base{position:absolute;inset:0;border-radius:50%;
  background:rgba(60,60,60,.35);border:3px solid rgba(255,255,255,.55);
  box-shadow:inset 0 0 18px rgba(0,0,0,.35)}
#base i{position:absolute;color:rgba(255,255,255,.45);font-style:normal;font-size:16px}
#up{top:6px;left:50%;transform:translateX(-50%)}
#lf{left:10px;top:50%;transform:translateY(-50%)}
#rt{right:10px;top:50%;transform:translateY(-50%)}
#dn{bottom:6px;left:50%;transform:translateX(-50%)}
#knob{position:absolute;width:78px;height:78px;left:46px;top:46px;border-radius:50%;
  background:radial-gradient(circle at 40% 32%,rgba(255,255,255,.85) 0%,rgba(210,210,210,.7) 55%,rgba(150,150,150,.6) 100%);
  border:2px solid rgba(255,255,255,.8);box-shadow:0 3px 8px rgba(0,0,0,.5)}
#hint{position:fixed;left:2vw;bottom:1.5vh;font-size:12px;color:#9fb3c8;pointer-events:none}

/* 右側按鈕：半透明圓鈕 + 圖示 */
.b{position:fixed;width:64px;height:64px;border-radius:50%;
  background:rgba(60,60,60,.45);border:3px solid rgba(255,255,255,.7);color:#fff;
  display:flex;flex-direction:column;align-items:center;justify-content:center;
  text-shadow:0 1px 3px #000;box-shadow:0 3px 8px rgba(0,0,0,.45)}
.b .ic{font-size:26px;line-height:1}
.b .tx{font-size:11px;margin-top:1px;font-weight:bold}
.b:active{transform:scale(.9);background:rgba(255,255,255,.35)}
#bT{width:88px;height:88px;background:radial-gradient(circle at 40% 30%,#7ee37e,#2e9e3b 70%);border-color:#fff}
#bT .ic{font-size:36px}#bT .tx{font-size:13px}
#bT:active{background:radial-gradient(circle at 40% 30%,#9cf09c,#3fb84c 70%)}
#bS{background:rgba(190,50,40,.55)}
.editing .mv{outline:2px dashed #ffd84d;outline-offset:3px}
.editing .b:active{transform:none}

#editbar{display:none;position:fixed;top:48px;left:50%;transform:translateX(-50%);z-index:15;
  background:#000a;border:1px solid #ffd84d;border-radius:12px;padding:6px 10px;font-size:14px;white-space:nowrap}
#editbar button{margin-left:8px}

#panel{display:none;position:fixed;inset:5vh 6vw;z-index:15;background:#26323ff2;
  border:2px solid #fff4;border-radius:14px;padding:12px 16px;overflow:auto;touch-action:pan-y}
#panel h3{margin:0 0 8px;font-size:17px}
#panel .row{display:flex;align-items:center;gap:8px;margin:6px 0;font-size:14px}
#panel .row label{width:78px}
#panel .row span{width:30px;text-align:right}
#panel input[type=range]{flex:1;touch-action:auto}
#panel .grid{display:grid;grid-template-columns:1fr 1fr;gap:0 24px}
button.g{background:#3a4a5c;color:#fff;border:1px solid #fff5;border-radius:8px;padding:8px 12px;font-size:14px}
button.p{background:#2e9e5b}
#msg{font-size:13px;color:#ffd84d;margin-left:8px}

#rot{display:none;position:fixed;inset:0;background:#1d2733;z-index:30;
  align-items:center;justify-content:center;font-size:22px;text-align:center;padding:30px}
@media (orientation:portrait){#rot{display:flex}}
</style></head><body>
<div id="rot">請將手機橫放 ↻</div>
<div id="top"><span id="st">連線中…</span></div>
<div id="gear">⚙</div>

<div id="stickWrap" class="mv">
  <div id="base">
    <i id="up">▲</i><i id="lf">◀</i><i id="rt">▶</i><i id="dn">▼</i>
  </div>
  <div id="knob"></div>
</div>
<div id="hint">上：前進　下：停住　左右：按住轉向</div>

<div class="b mv" id="bT"><span class="ic">🧍</span><span class="tx">Stand</span></div>
<div class="b mv" id="bE"><span class="ic">🦶</span><span class="tx">Rest</span></div>
<div class="b mv" id="bR"><span class="ic">🏠</span><span class="tx">Home</span></div>
<div class="b mv" id="bS"><span class="ic">⏻</span><span class="tx">Off</span></div>

<div id="editbar">拖曳搖桿 / 按鈕到想要的位置
  <button class="g" id="eReset">重設</button><button class="g p" id="eDone">完成</button></div>

<div id="panel">
  <h3>設定</h3>
  <div><button class="g" id="pEdit">編輯按鈕位置</button></div>
  <h3 style="margin-top:12px">抬腿角度（數字越大腳尖抬越高）</h3>
  <div class="grid">
    <div class="row"><label>A 左前</label><input type="range" id="l0" min="0" max="60"><span id="v0"></span></div>
    <div class="row"><label>B 右前</label><input type="range" id="l1" min="0" max="60"><span id="v1"></span></div>
    <div class="row"><label>C 左後</label><input type="range" id="l2" min="0" max="60"><span id="v2"></span></div>
    <div class="row"><label>D 右後</label><input type="range" id="l3" min="0" max="60"><span id="v3"></span></div>
  </div>
  <div class="row"><label><input type="checkbox" id="link" checked> 四腳連動</label></div>
  <div style="margin-top:8px">
    <button class="g p" id="pApply">套用</button>
    <button class="g" id="pClose">關閉</button>
    <span id="msg"></span>
  </div>
</div>

<script>
const $=id=>document.getElementById(id);
const st=$('st');
function show(t){st.textContent=t;}
function send(c){
  fetch('/cmd?c='+c,{cache:'no-store'}).then(r=>r.text()).then(show).catch(()=>show('連線失敗'));
}
setInterval(()=>{
  fetch('/st',{cache:'no-store'}).then(r=>r.text()).then(show).catch(()=>show('連線失敗'));
},1200);

/* ---------- 版面（存在這支手機的瀏覽器）---------- */
let edit=false;
const IDS=['stickWrap','bT','bE','bR','bS'];
const DEF={stickWrap:[5,48],bT:[84,56],bE:[72,38],bR:[62,66],bS:[88,28]};   // 左上角位置，%
let layout={};
try{ layout=JSON.parse(localStorage.getItem('layout2')||'{}'); }catch(e){}
function place(id){
  const p=layout[id]||DEF[id], el=$(id);
  el.style.left=p[0]+'%'; el.style.top=p[1]+'%';
}
IDS.forEach(place);
function saveLayout(){ try{localStorage.setItem('layout2',JSON.stringify(layout));}catch(e){} }

IDS.forEach(id=>{
  const el=$(id); let drag=null;
  el.addEventListener('pointerdown',ev=>{
    if(!edit) return;
    ev.preventDefault(); ev.stopPropagation();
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
  el.addEventListener('pointerup',()=>{drag=null;},true);
  el.addEventListener('pointercancel',()=>{drag=null;},true);
});

function setEdit(on){
  edit=on;
  document.body.classList.toggle('editing',on);
  $('editbar').style.display=on?'block':'none';
  if(!on) saveLayout();
}
$('eDone').onclick=()=>setEdit(false);
$('eReset').onclick=()=>{layout={};IDS.forEach(place);saveLayout();};

/* ---------- 右側按鈕 ---------- */
[['bT','t'],['bE','e'],['bR','r'],['bS','s']].forEach(([id,c])=>{
  $(id).addEventListener('pointerdown',ev=>{
    if(edit) return;
    ev.preventDefault(); send(c);
  });
});

/* ---------- 左側搖桿 ---------- */
const wrap=$('stickWrap'), knob=$('knob');
const R=60, DEAD=0.35*R;
let pid=null, zone='none', timer=null;

function setZone(z){
  if(z===zone) return;
  const prev=zone; zone=z;
  clearInterval(timer); timer=null;
  if(z==='up') send('w');                          // 前進（有停住位置就從那裡繼續）
  else if(z==='down') send('p');                   // 往後拉：停在腳著地的位置
  else if(z==='left'||z==='right'){
    send(z==='left'?'a':'d');                      // 按住持續轉
    timer=setInterval(()=>send('h'),400);          // 心跳，斷線時機器人會自動停
  } else if(prev==='left'||prev==='right'){
    send('p');                                     // 放手：停在目前位置
  }
}
function move(ev){
  const r=wrap.getBoundingClientRect();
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
function release(){
  pid=null; knob.style.transform='translate(0,0)'; setZone('none');
}
wrap.addEventListener('pointerdown',ev=>{
  if(edit) return;
  ev.preventDefault(); pid=ev.pointerId; wrap.setPointerCapture(pid); move(ev);
});
wrap.addEventListener('pointermove',ev=>{ if(!edit&&ev.pointerId===pid) move(ev); });
wrap.addEventListener('pointerup',ev=>{ if(ev.pointerId===pid) release(); });
wrap.addEventListener('pointercancel',release);
document.addEventListener('visibilitychange',()=>{ if(document.hidden) release(); });
document.addEventListener('contextmenu',e=>e.preventDefault());

/* ---------- 設定面板 ---------- */
const sl=[0,1,2,3].map(i=>$('l'+i));
function syncLabels(){ sl.forEach((s,i)=>$('v'+i).textContent=s.value); }
sl.forEach(s=>s.addEventListener('input',()=>{
  if($('link').checked) sl.forEach(o=>o.value=s.value);
  syncLabels();
}));
function msg(t){ $('msg').textContent=t; }
function loadLift(){
  fetch('/lift',{cache:'no-store'}).then(r=>r.text()).then(t=>{
    t.split(',').forEach((v,i)=>{ if(sl[i]) sl[i].value=v; });
    syncLabels(); msg('');
  }).catch(()=>msg('讀取失敗'));
}
$('gear').addEventListener('pointerdown',ev=>{
  ev.preventDefault();
  if(edit) return;
  $('panel').style.display='block'; loadLift();
});
$('pClose').onclick=()=>{ $('panel').style.display='none'; };
$('pEdit').onclick=()=>{ $('panel').style.display='none'; setEdit(true); };
$('pApply').onclick=()=>{
  const q=['a','b','c','d'].map((k,i)=>k+'='+sl[i].value).join('&');
  fetch('/lift?'+q,{cache:'no-store'}).then(async r=>{
    const t=await r.text();
    if(r.ok){ t.split(',').forEach((v,i)=>{ if(sl[i]) sl[i].value=v; }); syncLabels(); msg('已套用並儲存'); }
    else msg(t);
  }).catch(()=>msg('連線失敗'));
};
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

// /lift            → 回傳目前值 "a,b,c,d"
// /lift?a=20&b=... → 設定（只有斷電 / 歸位完成 / 站立態時才能改）
void handleLift() {
  if (server.hasArg("a") || server.hasArg("b") || server.hasArg("c") || server.hasArg("d")) {
    if (!(mode == M_OFF || mode == M_HOME || mode == M_IDLE)) {
      server.send(409, "text/plain; charset=utf-8", "動作中，請先停住再調整");
      return;
    }
    const char* k[4] = {"a", "b", "c", "d"};
    float m[4];
    for (uint8_t i = 0; i < 4; i++)
      m[i] = server.hasArg(k[i]) ? server.arg(k[i]).toFloat() : fabsf(LIFT[i]);
    applyLift(m, true);
  }
  char buf[32];
  snprintf(buf, sizeof(buf), "%d,%d,%d,%d",
           (int)lroundf(fabsf(LIFT[0])), (int)lroundf(fabsf(LIFT[1])),
           (int)lroundf(fabsf(LIFT[2])), (int)lroundf(fabsf(LIFT[3])));
  server.send(200, "text/plain; charset=utf-8", buf);
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);

  if (!pwm.begin()) {
    Serial.println("PCA9685 Not Found.");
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
  loadLift();            // 內部會呼叫 buildGait()、buildSettle()、buildStand()

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/st", handleStatus);
  server.on("/lift", handleLift);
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