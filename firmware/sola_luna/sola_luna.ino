/*
  해·달 전등 (Sun & Moon Lamp) — ESP32 38핀
  ------------------------------------------------------------
  원판이 낮에는 실제 해의 고도를, 밤에는 달의 고도를 따라 위아래로 움직임.
  0% = 지평선, 100% = 그날 해(달)의 최고 고도.
  + 상·하 NeoPixel 스틱 2개로 하늘/석양 색 표현 (위 = 하늘, 아래 = 지평선)

  필요한 라이브러리 (라이브러리 매니저에서 설치)
    - Adafruit NeoPixel
    - Rtc by Makuna (Michael Miller)
    - WebSockets (Markus Sattler)
  보드: ESP32 Dev Module
  폰 연결: 소개 페이지나 스티커의 QR을 카메라로 찍으면 와이파이 연결 → 앱 화면이 저절로 열림 (캡티브 포털)
  파일 하나로 되어 있음: 설정 → 천문 계산 → 동작 코드 → 웹 페이지(맨 아래) 순서

  핀
    STEP 25 / DIR 26 / EN 27 (TMC2209)
    리밋 스위치 22 (COM→GND, NO→22)
    링 NeoPixel 8 : 23 (330Ω)
    무드 스틱 A(위·하늘)  : 16 (330Ω) — 따로 연결
    무드 스틱 B(아래·노을): 18 (330Ω) — 따로 연결
    DS1302 RST 17 / DAT 19 / CLK 21
    조이스틱 VRx 34 / VRy 35 / SW 33, +5V 핀은 3.3V에 연결

  조이스틱 (웹 페이지와 동일, 누르기 없음) — 앱 ↔ 제품 양방향 연동
    앱에서 밀면 제품이 따라 하고, 제품 조이스틱을 밀면 앱 화면의 조이스틱·시각·밝기가 함께 움직임
    좌/우 = 시간 속도. 오른쪽 누르는 동안 점점 빨라짐(최대 1440배), 왼쪽은 점점 느려짐(최소 1배)
            손 떼도 그 속도 유지
    위/아래 = 밝기 (위 밝게, 아래 어둡게), 자동 저장
    한 바퀴(24시간) 돌아 다시 지금 시각이 되면 가속 끝 → LIVE
    왼쪽으로 늦춰서 속도가 x1이 되면 바로 지금 시각으로

  움직임 (웹 앱과 동일)
    켤 때: 원점 → 가운데로 천천히 떠오름 → 잠깐 머묾 → 지금 높이로 이동, 빛은 서서히 켜짐
    평소: 앱의 원과 같은 식으로 목표 높이를 따라감 (남은 거리 ÷ 0.35초의 속도 → 빨리 출발, 부드럽게 멈춤)
    스텝 펄스는 하드웨어 타이머가 만들어서 와이파이·LED 처리 중에도 끊기지 않음

  색: 6구간 색 (PAL_DEFAULT). 앱 오른쪽 위 '색' 버튼에서 구간별로 바꾸고 '전등에 저장'하면 전등에 남음
    원판 높이는 해 기준: 일출·일몰 = 0%, 낮에는 해 고도, 밤에는 해가 지평선 아래로 깊어질수록 위로 (자정 무렵 맨 위)
    달은 빛으로 표현: 밤에 달이 떠 있으면 은빛, 없으면 어두운 푸른빛

  시리얼 / 텔넷(포트 23) / 앱 '로그' 화면 명령
    T2026-11-13 15:40:00  현지 시각 설정     H  원점 다시 잡기
    N  지금 시각으로                          D  상태 출력
    S60  속도 60배
*/
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <Preferences.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#include <Adafruit_NeoPixel.h>
#include <ThreeWire.h>
#include <RtcDS1302.h>
#include <time.h>
#include <sys/time.h>
#include "esp_sntp.h"
extern const char PAGE[];   // 웹 페이지 내용은 파일 맨 아래에 있음

// ================= 천문 계산 (원래 astro.h) =================
struct Sky {
  float sunAlt, sunMax;     // 해 고도, 오늘 해의 최고 고도 (도)
  float moonAlt, moonMax;   // 달 고도, 오늘 달의 최고 고도 (도)
  float moonLit;            // 달이 빛나는 비율 0~1
  bool  waxing;             // 차오르는 중이면 true
  float sunDec, moonDec;    // 적위 (도)
};

// ===== 천문 계산 (저정밀 공식, 오차 약 0.5° 이내) =====
// 아두이노(float 32bit)에서도 정밀도를 지키기 위해 날짜는 정수 일수 + 소수 부분으로 나눠 계산합니다.
#include <math.h>
#ifndef PI
#define PI 3.14159265358979f
#endif
#define RAD (PI / 180.0f)
#define DEG (180.0f / PI)
#define OBLIQ (23.4397f * RAD)

// 1970-01-01부터의 일수 (그레고리력)
long daysFromCivil(int y, int m, int d) {
  y -= m <= 2;
  long era = (y >= 0 ? y : y - 399) / 400;
  long yoe = y - era * 400;
  long doy = (153L * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097L + doe - 719468L;
}

float wrap360(float x) { x = fmod(x, 360.0f); return x < 0 ? x + 360.0f : x; }

// 각도 = a + b * (dayInt + frac) 를 정밀도 손실 없이 계산
float angleAt(float a, float b, long dayInt, float frac) {
  float p = fmod(b * (float)dayInt, 360.0f);
  return wrap360(a + p + b * frac);
}


static float altitudeOf(float ra, float dec, long dayInt, float frac, float latR, float lonDeg) {
  // 항성시: 280.16 + 360.9856235*d = 280.16 + 360*frac + 0.9856235*d (360*정수일은 생략)
  float th = wrap360(280.16f + 360.0f * frac + angleAt(0, 0.9856235f, dayInt, frac) + lonDeg) * RAD;
  float H = th - ra;
  return asin(sin(latR) * sin(dec) + cos(latR) * cos(dec) * cos(H)) * DEG;
}

// dayInt, frac: J2000.0(2000-01-01 12:00 UTC)부터의 일수를 정수와 소수로 나눈 값
Sky computeSky(long dayInt, float frac, float latDeg, float lonDeg) {
  Sky s;
  float latR = latDeg * RAD;
  // --- 해 ---
  float M = angleAt(357.5291f, 0.98560028f, dayInt, frac) * RAD;
  float C = (1.9148f * sin(M) + 0.02f * sin(2 * M) + 0.0003f * sin(3 * M)) * RAD;
  float Ls = M + C + 102.9372f * RAD + PI;                // 황경
  float sDec = asin(sin(OBLIQ) * sin(Ls));
  float sRa = atan2(sin(Ls) * cos(OBLIQ), cos(Ls));
  s.sunAlt = altitudeOf(sRa, sDec, dayInt, frac, latR, lonDeg);
  s.sunMax = 90.0f - fabs(latDeg - sDec * DEG);
  s.sunDec = sDec * DEG;
  // --- 달 ---
  float L = angleAt(218.316f, 13.176396f, dayInt, frac) * RAD;
  float Mm = angleAt(134.963f, 13.064993f, dayInt, frac) * RAD;
  float F = angleAt(93.272f, 13.229350f, dayInt, frac) * RAD;
  float l = L + 6.289f * RAD * sin(Mm);
  float b = 5.128f * RAD * sin(F);
  float mRa = atan2(sin(l) * cos(OBLIQ) - tan(b) * sin(OBLIQ), cos(l));
  float mDec = asin(sin(b) * cos(OBLIQ) + cos(b) * sin(OBLIQ) * sin(l));
  float alt = altitudeOf(mRa, mDec, dayInt, frac, latR, lonDeg);
  s.moonAlt = alt - 0.95f * cos(alt * RAD);              // 시차 보정
  s.moonMax = 90.0f - fabs(latDeg - mDec * DEG);
  s.moonDec = mDec * DEG;
  // --- 달의 위상 ---
  float elong = acos(cos(b) * cos(l - Ls));
  s.moonLit = (1.0f - cos(elong)) / 2.0f;
  s.waxing = sin(l - Ls) > 0;
  return s;
}
// ===========================================================

// ---------- Wi-Fi ----------
const char *STA_SSID = "";            // 집 와이파이 이름 (비워두면 AP만 사용)
const char *STA_PASS = "";
const char *AP_SSID  = "SOLA LUNA";      // 화면의 제품명과 같은 이름
const char *AP_PASS  = "sunmoon123";  // 8자 이상 (비워 두면 암호 없는 와이파이)
const char *OTA_NAME = "sola-luna";

// ---------- 핀 ----------
#define PIN_STEP 25
#define PIN_DIR 26
#define PIN_EN 27
#define PIN_LIMIT 22
#define PIN_RING 23
#define PIN_MOOD_TOP 16
#define PIN_MOOD_BOT 18
#define PIN_RST 17
#define PIN_DAT 19
#define PIN_CLK 21
#define PIN_JX 34
#define PIN_JY 35
#define PIN_JSW 33

// ---------- 축 ----------
const float LEAD_MM = 6.0f;            // 리드 (1바퀴당 이동 mm)
const int MICROSTEP = 8;               // TMC2209 MS1/MS2 설정
const float STEPS_PER_MM = 200.0f * MICROSTEP / LEAD_MM;   // 266.67
const float STROKE_MM = 137.0f;        // 0% → 100% 이동 거리 (위 끝에 닿지 않게 140 → 137)
const float HOME_OFFSET_MM = 2.0f;     // 리밋에서 0% 위치까지
const bool DIR_INVERT = true;          // 방향이 반대면 false
const bool HOLD_ENABLED = true;        // 6mm 리드는 무게로 밀려 내려갈 수 있어 정지 중에도 전류 유지
const float SPD_NORMAL = 1500, SPD_FAST = 6000, SPD_SWITCH = 4500, SPD_HOME = 2400, SPD_HOME_SLOW = 400;
const float ACCEL = 12000;             // 가속도 (스텝/초²)

// ---------- 시간 배속 ----------
const float MAX_RATE = 1440;           // 1분에 하루
const float SPEED_DOUBLINGS = 3.0f;    // 끝까지 밀면 초당 2배씩 ×3 빨라짐
const float START_RATE = 8.0f;         // 오른쪽으로 밀기 시작하면 바로 ×8부터 (처음 가속을 빠르게)
const uint32_t JOY_RETURN_MS = 120000; // 2분 무입력 → 지금 시각

// ---------- 밝기 ----------
const float BRIGHT_PER_SEC = 150;
const int BRIGHT_MIN = 10, BRIGHT_MAX = 255, DEFAULT_MAX_BRIGHT = 255;   // 색 고르기에서 정한 밝기
const float MOOD_RATIO = 1.0f;         // 배경 스틱 밝기 = 최대밝기 × 이 값 (색 고르기와 같게 1.0)
const float FADE_SEC = 0.6f;           // 색 바뀔 때 부드럽게 (시간상수)

// ---------- 기본 위치 ----------
const float DEFAULT_LAT = 37.5665f, DEFAULT_LON = 126.978f;
const int DEFAULT_TZ = 540;            // 분 단위 (+9h)

// ---------- 조이스틱 ----------
const bool JOY_SWAP_XY = true;         // 조이스틱이 90° 돌아가 달려 있음 (위아래로 밀면 속도가 바뀌던 문제)
const bool JOY_INV_X = false, JOY_INV_Y = true;   // 좌우가 반대로 동작하면 JOY_INV_X를 true로, 위아래가 반대면 JOY_INV_Y를 바꾸기
const int JOY_DEAD = 350;              // 중앙 데드존 (0~2048)

// ============================================================
Adafruit_NeoPixel ring(8, PIN_RING, NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel moodTop(8, PIN_MOOD_TOP, NEO_GRB + NEO_KHZ800);   // 위 스틱
Adafruit_NeoPixel moodBot(8, PIN_MOOD_BOT, NEO_GRB + NEO_KHZ800);   // 아래 스틱
Adafruit_NeoPixel *moodStick[2] = {&moodTop, &moodBot};
ThreeWire rtcWire(PIN_DAT, PIN_CLK, PIN_RST);
RtcDS1302<ThreeWire> Rtc(rtcWire);
WebServer http(80);
DNSServer dns;   // 캡티브 포털: 전등 와이파이에 연결하면 앱 화면이 저절로 열림
WebSocketsServer ws(81);
WiFiServer telnetSrv(23);
WiFiClient telnet;
Preferences prefs;


enum Ctl { C_LIVE, C_SPEED };
Ctl ctl = C_LIVE;
double shownEpoch = 0;       // 화면/모터가 보여주는 UTC 시각
float rate = 1;
float lat = DEFAULT_LAT, lon = DEFAULT_LON;
int tzMin = DEFAULT_TZ;
String city = "서울";
float maxBright = DEFAULT_MAX_BRIGHT;
bool brightDirty = false;
uint32_t lastJoyMs = 0;
int jxC = 2048, jyC = 2048;
float webJx = 0, webJy = 0; uint32_t webJoyMs = 0;
float physAx = 0, physAy = 0;   // 제품 조이스틱 값 (앱 화면에 보여 줌)   // 웹 페이지에서 온 조이스틱 값
int jxRaw = 0, jyRaw = 0; bool swNow = false;
volatile bool ntpSynced = false;
bool homed = false;
const bool darkTravel = false;   // (예전 기능, 웹 호환용)
int lastRehomeDay = -1;

Sky sky;
float posPct = 0;
// 앱과 같은 움직임: 목표 높이를 0.35초 시간상수로 부드럽게 따라감 + 켤 때 시작 애니메이션
float lightAppear = 1;           // 시작할 때 빛이 서서히 켜짐 (0~1)
uint32_t introStartMs = 0; bool introDone = false;
const float FOLLOW_SEC = 0.35f;  // 앱의 원과 같은 따라가기 속도
const float INTRO_CENTER = 44;   // 앱 화면 가운데에 해당하는 높이(%)
const float INTRO_RISE_SEC = 3.0f, INTRO_HOLD_UNTIL = 4.3f, INTRO_MOVE_SEC = 2.5f;
float easeOut3(float x) { x = x < 0 ? 0 : (x > 1 ? 1 : x); return 1 - (1 - x) * (1 - x) * (1 - x); }
float ringCur[8][3], ringTgt[8][3];
float moodCur[2][3], moodTgt[2][3];
long riseDay = LONG_MIN; int riseMin = -1, setMin = -1;

// ---------- 로그 ----------
// 시리얼 모니터 내용은 앱의 '로그' 화면에도 보냄 (최근 40줄 기억)
const int LOG_KEEP = 40;
String logBuf[LOG_KEEP]; int logHead = 0, logCount = 0;
String logJson(const String &s) {
  String j = "{\"log\":\"";
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { j += '\\'; j += c; }
    else if ((uint8_t)c >= 0x20) j += c;
  }
  return j + "\"}";
}
void logln(const String &s) {
  Serial.println(s);
  if (telnet && telnet.connected()) telnet.println(s);
  logBuf[logHead] = s; logHead = (logHead + 1) % LOG_KEEP; if (logCount < LOG_KEEP) logCount++;
  String j = logJson(s); ws.broadcastTXT(j);
}
void sendLogHistory(uint8_t num) {
  for (int i = 0; i < logCount; i++) { String j = logJson(logBuf[(logHead - logCount + i + LOG_KEEP) % LOG_KEEP]); ws.sendTXT(num, j); }
}

// ---------- 시간 ----------
time_t nowUtc() { return time(nullptr); }
void setSystem(time_t t) { timeval tv = {t, 0}; settimeofday(&tv, nullptr); }
bool timeValid() { return nowUtc() > 1700000000; }
void saveRtc(time_t t) { RtcDateTime d; d.InitWithUnix32Time((uint32_t)t); Rtc.SetDateTime(d); }
void onNtp(struct timeval *tv) { ntpSynced = true; }

void splitJ2000(double epoch, long &dInt, float &frac) {
  double d = (epoch - 946728000.0) / 86400.0;
  dInt = (long)floor(d);
  frac = (float)(d - dInt);
}
Sky skyAt(double epoch) { long di; float fr; splitJ2000(epoch, di, fr); return computeSky(di, fr, lat, lon); }
long localDay(double epoch) { return (long)floor((epoch + tzMin * 60.0) / 86400.0); }

// 그날(현지) 해 뜨는/지는 시각을 5분 간격으로 찾아 캐시
void findSunCross(double epoch) {
  long ld = localDay(epoch);
  if (ld == riseDay) return;
  riseDay = ld; riseMin = setMin = -1;
  double start = ld * 86400.0 - tzMin * 60.0;
  float prev = skyAt(start).sunAlt;
  for (int m = 5; m <= 1440; m += 5) {
    float a = skyAt(start + m * 60.0).sunAlt;
    const float H = -0.833f;
    if (prev < H && a >= H && riseMin < 0) riseMin = m - 5 + (int)(5 * (H - prev) / (a - prev));
    if (prev >= H && a < H && setMin < 0) setMin = m - 5 + (int)(5 * (prev - H) / (prev - a));
    prev = a;
  }
}

// ---------- 색 도우미 ----------
float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }
float smooth01(float x) { x = clamp01(x); return x * x * (3 - 2 * x); }
void mix3(const float a[3], const float b[3], float t, float out[3]) { for (int i = 0; i < 3; i++) out[i] = a[i] + (b[i] - a[i]) * t; }
void setTgt(float t[3], float r, float g, float b, float s) { t[0] = r * s; t[1] = g * s; t[2] = b * s; }

// ---------- 무드 하늘 팔레트 (해 고도 기준) ----------
// 구간별 색. 앱의 '색' 화면에서 바꾸고 전등에 저장할 수 있음 (처음 값 = 색 고르기에서 정한 색)
// 구간 순서: 낮, 골든아워, 노을, 박명, 달밤, 그믐밤 / 그룹 순서: 링(원판), 위 스틱(하늘), 아래 스틱(지평선)
const int NSCENE = 6;
const float SCENE_ALT[NSCENE] = {20, 8, -2, -9, -15, -15};
const uint8_t PAL_DEFAULT[NSCENE][3][3] = {
  {{255, 237, 204}, {111, 164, 255}, { 91, 229, 235}},   // 낮
  {{182,  28,   0}, { 49,  20,   0}, {255,  82,   0}},   // 골든아워
  {{255,  54,  12}, { 70,  40,  25}, {255,  90,  30}},   // 노을
  {{ 60,  46,  63}, {  2,   4,   8}, {  0,   0,   2}},   // 박명 (해가 진 뒤 어둑한 하늘)
  {{111, 107, 115}, {  1,   0,   2}, {  5,   0,   9}},   // 달밤 (달이 떠 있을 때, 달빛)
  {{  9,   8,   8}, {  2,   1,   1}, {  5,   4,   6}},   // 그믐밤 (달 없음)
};
uint8_t pal[NSCENE][3][3];
uint32_t lastWsMs = 0;                              // 앱에서 마지막으로 받은 시각
int previewScene = -1; uint32_t previewMs = 0;      // 앱에서 색을 고르는 동안 그 구간 색으로 고정
const uint32_t PREVIEW_TIMEOUT = 90000;            // 앱이 끊기면 90초 뒤 자동으로 원래대로

void loadPalette() {
  memcpy(pal, PAL_DEFAULT, sizeof(pal));
  prefs.begin("sunmoon", true);
  bool saved = prefs.getBytesLength("pal") == sizeof(pal);
  if (saved) prefs.getBytes("pal", pal, sizeof(pal));
  bool swapped = prefs.getInt("palsw", 0) == 1;   // 예전 펌웨어가 박명과 달밤 색을 서로 바꿔 저장했는지
  int ver = prefs.getInt("palv", 0);
  prefs.end();
  if (ver < 2) {                                   // 박명과 달밤 색을 원래 자리로 되돌림 (한 번만)
    if (saved && swapped) { uint8_t t[3][3]; memcpy(t, pal[3], sizeof(t)); memcpy(pal[3], pal[4], sizeof(t)); memcpy(pal[4], t, sizeof(t)); }
    prefs.begin("sunmoon", false); if (saved) prefs.putBytes("pal", pal, sizeof(pal)); prefs.putInt("palv", 2); prefs.end();
  }
}
void savePalette() { prefs.begin("sunmoon", false); prefs.putBytes("pal", pal, sizeof(pal)); prefs.end(); }

// moonUp: 0 = 달 없음, 1 = 달이 떠 있음. out[그룹][RGB]
void paletteAt(float sunAlt, float moonUp, float out[3][3]) {
  float key[5][3][3];                                  // 낮, 골든, 노을, 박명, 밤(달에 따라 섞음)
  for (int k = 0; k < 4; k++) for (int g = 0; g < 3; g++) for (int c = 0; c < 3; c++) key[k][g][c] = pal[k][g][c];
  for (int g = 0; g < 3; g++) for (int c = 0; c < 3; c++) key[4][g][c] = pal[5][g][c] + (pal[4][g][c] - pal[5][g][c]) * moonUp;
  const float alt[5] = {SCENE_ALT[0], SCENE_ALT[1], SCENE_ALT[2], SCENE_ALT[3], SCENE_ALT[4]};
  int k0 = 4, k1 = 4; float t = 0;
  if (sunAlt >= alt[0]) { k0 = k1 = 0; }
  else for (int k = 0; k < 4; k++) if (sunAlt <= alt[k] && sunAlt > alt[k + 1]) { k0 = k; k1 = k + 1; t = smooth01((alt[k] - sunAlt) / (alt[k] - alt[k + 1])); break; }
  for (int g = 0; g < 3; g++) mix3(key[k0][g], key[k1][g], t, out[g]);
}

// ---------- 조명 목표 계산 ----------
float bodyHeight(float alt, float maxUp, float dec) {
  if (alt >= 0) return clamp01(alt / max(maxUp, 5.0f));
  float lowest = 90.0f - fabsf(lat + dec);          // 가장 낮을 때의 깊이 (자정 무렵)
  return clamp01(-alt / max(lowest, 5.0f));
}
float nightMix(float sunAlt) { return smooth01((-1.0f - sunAlt) / 8.0f); }   // 0 낮 → 1 밤

void computeLights(const Sky &s) {
  float B = maxBright / 255.0f * lightAppear;
  float moonUp = 1.0f;                                     // 시연용: 달이 졌을 때도 밤은 늘 달밤 색 (그믐밤 쓰지 않음)
  float pc[3][3];
  if (previewScene >= 0 && millis() - previewMs < PREVIEW_TIMEOUT) {          // 앱에서 색 고르는 중
    for (int g = 0; g < 3; g++) for (int c = 0; c < 3; c++) pc[g][c] = pal[previewScene][g][c];
  } else { previewScene = -1; paletteAt(s.sunAlt, moonUp, pc); }
  for (int i = 0; i < 8; i++) setTgt(ringTgt[i], pc[0][0], pc[0][1], pc[0][2], B);
  float mb = B * MOOD_RATIO;
  setTgt(moodTgt[0], pc[1][0], pc[1][1], pc[1][2], mb);
  setTgt(moodTgt[1], pc[2][0], pc[2][1], pc[2][2], mb);
}

void showLights(float dt) {
  float k = 1 - expf(-dt / FADE_SEC);
  for (int i = 0; i < 8; i++) {
    for (int c = 0; c < 3; c++) ringCur[i][c] += (ringTgt[i][c] - ringCur[i][c]) * k;
    ring.setPixelColor(i, (uint8_t)ringCur[i][0], (uint8_t)ringCur[i][1], (uint8_t)ringCur[i][2]);
  }
  for (int s = 0; s < 2; s++) {
    for (int c = 0; c < 3; c++) moodCur[s][c] += (moodTgt[s][c] - moodCur[s][c]) * k;
    for (int i = 0; i < 8; i++) moodStick[s]->setPixelColor(i, (uint8_t)moodCur[s][0], (uint8_t)moodCur[s][1], (uint8_t)moodCur[s][2]);
  }
  ring.show(); moodTop.show(); moodBot.show();
}

// ---------- 모터 ----------
// 하드웨어 타이머(20kHz)가 스텝 펄스를 만들어서, 와이파이·LED 처리 중에도 끊김 없이 일정하게 움직임
long pctToSteps(float p) { return lroundf((HOME_OFFSET_MM + STROKE_MM * p / 100.0f) * STEPS_PER_MM); }

const int32_t TICK_HZ = 20000;
volatile int32_t isrVel = 0;          // 스텝/초 (부호 = 방향)
volatile int32_t motorPos = 0;        // 현재 위치 (스텝)
volatile int32_t stepAcc = 0;
volatile bool stepHigh = false;
volatile int8_t curDir = 0;
hw_timer_t *stepTimer = nullptr;

// 안전장치: 와이파이 처리 등으로 메인 코드가 잠깐 멈추면 모터 속도를 갱신하지 못해 마지막 속도로 계속 달림.
// 메인 코드가 0.15초 넘게 소식이 없으면 인터럽트가 스스로 멈추고, 리밋 스위치가 눌린 채로는 아래로 더 가지 않음.
volatile uint32_t isrNoFeed = 0;
volatile bool isrStalled = false;
void IRAM_ATTR onStepTimer() {
  if (isrNoFeed < 0xFFFFFFF0u) isrNoFeed++;
  if (isrNoFeed > (uint32_t)(TICK_HZ * 3 / 20) && isrVel != 0) { isrVel = 0; isrStalled = true; }
  if (isrVel < 0 && !(REG_READ(GPIO_IN_REG) & BIT(PIN_LIMIT))) isrVel = 0;   // 리밋 눌림 → 아래로 금지
  int32_t v = isrVel, av = v > 0 ? v : -v;
  if (stepHigh) { REG_WRITE(GPIO_OUT_W1TC_REG, BIT(PIN_STEP)); stepHigh = false; stepAcc += av; return; }
  if (v == 0) { stepAcc = 0; return; }
  int8_t d = v > 0 ? 1 : -1;
  if (d != curDir) {                              // 방향 바꾸고 한 틱 기다림
    curDir = d;
    REG_WRITE(((d > 0) != DIR_INVERT) ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, BIT(PIN_DIR));
    stepAcc = 0; return;
  }
  stepAcc += av;
  if (stepAcc >= TICK_HZ) { stepAcc -= TICK_HZ; REG_WRITE(GPIO_OUT_W1TS_REG, BIT(PIN_STEP)); stepHigh = true; motorPos += d; }
}
void startStepTimer() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  stepTimer = timerBegin(1000000);
  timerAttachInterrupt(stepTimer, &onStepTimer);
  timerAlarm(stepTimer, 1000000 / TICK_HZ, true, 0);
#else
  stepTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(stepTimer, &onStepTimer, true);
  timerAlarmWrite(stepTimer, 1000000 / TICK_HZ, true);
  timerAlarmEnable(stepTimer);
#endif
}

// 움직임 방식: 앱의 원과 같은 식 (목표까지 남은 거리 ÷ FOLLOW_SEC 의 속도로 다가감 → 빨리 출발, 부드럽게 멈춤)
enum MotorMode { M_IDLE, M_VEL, M_FOLLOW };
MotorMode mmode = M_IDLE;
float curVel = 0, cmdVel = 0, followTau = 0.35f, vMax = 6000;
long followTarget = 0;
bool homing = false;

inline bool limitHitFast() { return !(REG_READ(GPIO_IN_REG) & BIT(PIN_LIMIT)); }
void logln(const String &s);
void stopNow() { cmdVel = 0; curVel = 0; isrVel = 0; }
void motorService() {
  static uint32_t lu = micros();
  uint32_t n = micros(); float dt = (n - lu) * 1e-6f; lu = n; if (dt > 0.05f) dt = 0.05f;
  if (mmode == M_FOLLOW) {
    long err = followTarget - motorPos;
    if (labs(err) <= 1) cmdVel = 0;
    else {
      float v = err / followTau;
      float vb = sqrtf(2 * ACCEL * fabsf((float)err));          // 넘치지 않고 멈출 수 있는 속도
      if (fabsf(v) > vb) v = v > 0 ? vb : -vb;
      cmdVel = constrain(v, -vMax, vMax);
    }
  } else if (mmode == M_IDLE) cmdVel = 0;
  isrNoFeed = 0;
  if (isrStalled) { isrStalled = false; curVel = 0; logln("모터 안전 정지 (메인 코드 지연)"); }   // 멈춘 자리에서 다시 천천히 출발
  if (cmdVel < 0 && limitHitFast()) { cmdVel = 0; curVel = 0; }
  float dv = cmdVel - curVel, mx = ACCEL * dt;
  curVel += constrain(dv, -mx, mx);
  if (mmode == M_FOLLOW && cmdVel == 0 && fabsf(curVel) < 150) curVel = 0;
  isrVel = (int32_t)curVel;
  if (!HOLD_ENABLED) digitalWrite(PIN_EN, (isrVel == 0 && mmode != M_VEL) ? HIGH : LOW);
}

void serviceNet();
void breathe() {                                  // 원점 잡는 동안 주황 숨쉬기
  float t = millis() / 1000.0f;
  float v = 0.15f + 0.85f * (0.5f - 0.5f * cosf(t * 2.5f));
  float b = maxBright / 255.0f * v;
  for (int i = 0; i < 8; i++) ring.setPixelColor(i, 255 * b, 70 * b, 10 * b);
  for (int i = 0; i < 8; i++) { moodTop.setPixelColor(i, 120 * b * 0.4f, 30 * b * 0.4f, 5 * b * 0.4f); moodBot.setPixelColor(i, 120 * b * 0.4f, 30 * b * 0.4f, 5 * b * 0.4f); }
  ring.show(); moodTop.show(); moodBot.show();
}
// 휴대폰이 전등 와이파이에 붙거나 떨어지면 원점을 다시 잡음
volatile bool wifiChanged = false;
volatile uint32_t wifiChangedMs = 0;
uint32_t lastWifiHomeMs = 0;
void onWifiEvent(arduino_event_id_t ev) {
  if (ev == ARDUINO_EVENT_WIFI_AP_STACONNECTED || ev == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) {
    wifiChanged = true; wifiChangedMs = millis();
  }
}
bool limitHit() { return digitalRead(PIN_LIMIT) == LOW; }

void homeAxis() {
  logln("원점 잡는 중...");
  homing = true; digitalWrite(PIN_EN, LOW);
  uint32_t t0 = millis(), lastL = 0;
  auto spin = [&](auto done, uint32_t timeout) -> bool {
    uint32_t st = millis();
    while (!done()) {
      motorService();
      if (millis() - lastL > 30) { lastL = millis(); breathe(); serviceNet(); }
      if (millis() - st > timeout) return false;
      delay(0);
    }
    return true;
  };
  mmode = M_VEL;
  if (limitHit()) {                                // 이미 눌려 있으면 먼저 5mm 벗어나기
    long p0 = motorPos; cmdVel = SPD_HOME;
    spin([&] { return motorPos - p0 >= lroundf(5 * STEPS_PER_MM); }, 10000);
  }
  cmdVel = -SPD_HOME;                              // 빠르게 리밋 쪽으로
  if (!spin([&] { return limitHit(); }, 60000)) {
    stopNow(); mmode = M_IDLE; homed = false; homing = false;
    logln("리밋 스위치를 못 찾음! 배선 확인"); return;
  }
  stopNow(); motorPos = 0;
  cmdVel = SPD_HOME / 2;                           // 3mm 물러났다가
  spin([&] { return motorPos >= lroundf(3 * STEPS_PER_MM); }, 10000);
  cmdVel = 0; spin([&] { return fabsf(curVel) < 1; }, 3000); stopNow();
  cmdVel = -SPD_HOME_SLOW;                         // 천천히 다시
  spin([&] { return limitHit(); }, 20000);
  stopNow(); motorPos = 0;
  followTarget = pctToSteps(0); mmode = M_FOLLOW; homed = true; homing = false;
  logln("원점 완료 (" + String((millis() - t0) / 1000.0f, 1) + "s)");
}

// ---------- 설정 저장 ----------
void loadPrefs() {
  prefs.begin("sunmoon", true);
  lat = prefs.getFloat("lat", DEFAULT_LAT); lon = prefs.getFloat("lon", DEFAULT_LON);
  tzMin = prefs.getInt("tz", DEFAULT_TZ); city = prefs.getString("city", "서울");
  maxBright = prefs.getInt("bri", DEFAULT_MAX_BRIGHT);
  int palv = prefs.getInt("palv", 0);
  prefs.end();
  if (palv < 2) {                     // 새 색으로 바꾼 뒤 처음 켤 때 한 번만 밝기 255로
    maxBright = DEFAULT_MAX_BRIGHT;
    prefs.begin("sunmoon", false); prefs.putInt("bri", (int)maxBright); prefs.putInt("palv", 2); prefs.end();
  }
}
void savePrefs() {
  prefs.begin("sunmoon", false);
  prefs.putFloat("lat", lat); prefs.putFloat("lon", lon); prefs.putInt("tz", tzMin);
  prefs.putString("city", city); prefs.putInt("bri", (int)maxBright);
  prefs.end();
}

void goLive() { ctl = C_LIVE; rate = 1; shownEpoch = nowUtc(); riseDay = LONG_MIN; }

// ---------- 명령 ----------
String fmtLocal(double e) {
  time_t t = (time_t)(e + tzMin * 60); struct tm tm; gmtime_r(&t, &tm);
  char b[32]; strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", &tm); return b;
}
void status() {
  logln("시각 " + fmtLocal(shownEpoch) + (ctl == C_LIVE ? " LIVE" : " x" + String(rate, 0)) +
        " | 해 " + String(sky.sunAlt, 1) + "/" + String(sky.sunMax, 1) + "° 달 " + String(sky.moonAlt, 1) +
        "° 밝음 " + String(sky.moonLit * 100, 0) + "% | 위치 " + String(posPct, 1) + "% | 밝기 " + String((int)maxBright) +
        " | 리밋 " + String(limitHit() ? "눌림" : "열림") + " | " + city);
}
void command(String s) {
  s.trim(); if (!s.length()) return;
  char c = toupper(s[0]);
  if (c == 'T') {
    int y, mo, d, h, mi, se = 0;
    if (sscanf(s.c_str() + 1, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &se) >= 5) {
      time_t t = (time_t)daysFromCivil(y, mo, d) * 86400 + h * 3600 + mi * 60 + se - tzMin * 60;
      setSystem(t); saveRtc(t); goLive(); logln("시각 설정: " + fmtLocal(t));
    } else logln("형식: T2026-11-13 15:40:00");
  } else if (c == 'H') homeAxis();
  else if (c == 'N') { goLive(); logln("지금 시각으로"); }
  else if (c == 'D') status();
  else if (c == 'S') { float r = s.substring(1).toFloat(); if (r >= 1) { rate = min(r, MAX_RATE); ctl = rate > 1 ? C_SPEED : ctl; lastJoyMs = millis(); logln("속도 x" + String(rate, 0)); } }
  else logln("명령: T날짜 / H / N / D / S배속");
}

// ---------- 웹소켓 ----------
void sendPalette(uint8_t num) {
  String j = "{\"pal\":[";
  for (int s = 0; s < NSCENE; s++) {
    j += s ? ",[" : "[";
    for (int g = 0; g < 3; g++) j += String(g ? "," : "") + "[" + pal[s][g][0] + "," + pal[s][g][1] + "," + pal[s][g][2] + "]";
    j += "]";
  }
  j += "]}";
  ws.sendTXT(num, j);
}
void onWs(uint8_t num, WStype_t type, uint8_t *payload, size_t len) {
  if (type != WStype_TEXT) return;
  lastWsMs = millis();                        // 앱에서 무언가 보내면 한동안 상태를 자주 보냄
  String m = String((char *)payload).substring(0, len);
  auto num_ = [&](const char *key, float def) -> float {
    int i = m.indexOf(String("\"") + key + "\""); if (i < 0) return def;
    i = m.indexOf(':', i); return m.substring(i + 1).toFloat();
  };
  if (m.indexOf("\"joy\"") >= 0) {             // 웹 페이지 조이스틱 (초당 20번)
    webJx = constrain(num_("x", 0), -1.0f, 1.0f); webJy = constrain(num_("y", 0), -1.0f, 1.0f); webJoyMs = millis();
    return;
  }
  // ---- 앱 '색' 화면 ----
  // ---- 앱 '로그' 화면 (시리얼 모니터) ----
  if (m.indexOf("\"log_get\"") >= 0) { sendLogHistory(num); return; }
  if (m.indexOf("\"cli\"") >= 0) {                 // 앱에서 보낸 명령 (T, H, N, D, S)
    int i = m.indexOf("\"line\""); if (i < 0) return;
    int a = m.indexOf('"', m.indexOf(':', i) + 1), b = m.indexOf('"', a + 1);
    if (a > 0 && b > a) { String line = m.substring(a + 1, b); logln("> " + line); command(line); }
    return;
  }
  if (m.indexOf("\"pal_get\"") >= 0) { sendPalette(num); return; }
  if (m.indexOf("\"preview\"") >= 0) { previewScene = constrain((int)num_("scene", 0), 0, NSCENE - 1); previewMs = millis(); return; }
  if (m.indexOf("\"preview_off\"") >= 0) { previewScene = -1; return; }
  if (m.indexOf("\"pal_set\"") >= 0) {
    int sc = constrain((int)num_("scene", 0), 0, NSCENE - 1), g = constrain((int)num_("g", 0), 0, 2);
    pal[sc][g][0] = constrain((int)num_("r", 0), 0, 255); pal[sc][g][1] = constrain((int)num_("gr", 0), 0, 255); pal[sc][g][2] = constrain((int)num_("b", 0), 0, 255);
    previewScene = sc; previewMs = millis(); return;
  }
  if (m.indexOf("\"pal_save\"") >= 0) { savePalette(); savePrefs(); logln("앱에서 색 저장"); sendPalette(num); return; }
  if (m.indexOf("\"pal_reset\"") >= 0) {
    int sc = constrain((int)num_("scene", 0), 0, NSCENE - 1);
    memcpy(pal[sc], PAL_DEFAULT[sc], sizeof(pal[sc])); previewScene = sc; previewMs = millis(); sendPalette(num); return;
  }
  if (m.indexOf("\"bri_set\"") >= 0) { maxBright = constrain(num_("v", maxBright), (float)BRIGHT_MIN, (float)BRIGHT_MAX); brightDirty = true; return; }
  if (m.indexOf("\"loc\"") >= 0) {
    lat = constrain(num_("lat", lat), -89.9f, 89.9f);
    lon = constrain(num_("lon", lon), -180.0f, 180.0f);
    tzMin = (int)num_("tz", tzMin);
    int i = m.indexOf("\"city\"");
    if (i >= 0) { int a = m.indexOf('"', m.indexOf(':', i) + 1), b = m.indexOf('"', a + 1); if (a > 0 && b > a) city = m.substring(a + 1, b); }
    savePrefs(); riseDay = LONG_MIN;
    logln("위치 변경: " + city + " " + String(lat, 4) + ", " + String(lon, 4) + " UTC" + String(tzMin / 60.0f, 1));
  } else if (m.indexOf("\"now\"") >= 0) goLive();
}

void broadcast() {
  static char buf[720];
  uint8_t r = ringCur[0][0], g = ringCur[0][1], b = ringCur[0][2];
  for (int i = 1; i < 8; i++) if (ringCur[i][0] + ringCur[i][1] + ringCur[i][2] > r + g + b) { r = ringCur[i][0]; g = ringCur[i][1]; b = ringCur[i][2]; }
  snprintf(buf, sizeof buf,
    "{\"pv\":%d,\"px\":%.2f,\"py\":%.2f,\"jx\":%d,\"jy\":%d,\"sw\":%d,\"t\":%.1f,\"off\":%.1f,\"ctl\":\"%s\",\"sunAlt\":%.2f,\"sunMax\":%.2f,\"moonAlt\":%.2f,"
    "\"lit\":%.3f,\"wax\":%d,\"pos\":%.1f,\"rgb\":[%d,%d,%d],\"skyT\":[%d,%d,%d],\"skyB\":[%d,%d,%d],\"dark\":%d,"
    "\"lat\":%.4f,\"lon\":%.4f,\"tz\":%d,\"city\":\"%s\",\"limit\":%d,\"bri\":%d,\"rate\":%.1f,\"rise\":%d,\"set\":%d}",
    previewScene, physAx, physAy, jxRaw, jyRaw, swNow, shownEpoch, shownEpoch - (double)nowUtc(), ctl == C_LIVE ? "live" : "speed", sky.sunAlt, sky.sunMax, sky.moonAlt,
    sky.moonLit, sky.waxing, posPct, r, g, b,
    (int)moodCur[0][0], (int)moodCur[0][1], (int)moodCur[0][2], (int)moodCur[1][0], (int)moodCur[1][1], (int)moodCur[1][2],
    darkTravel, lat, lon, tzMin, city.c_str(), limitHit(), (int)maxBright, rate, riseMin, setMin);
  ws.broadcastTXT(buf);
}

// ---------- 네트워크 처리 ----------
void serviceNet() {
  dns.processNextRequest(); http.handleClient(); ws.loop();
  if (WiFi.status() == WL_CONNECTED) ArduinoOTA.handle();
  if (telnetSrv.hasClient()) { if (telnet) telnet.stop(); telnet = telnetSrv.available(); telnet.println("해·달 전등 텔넷. D = 상태"); }
}

// ---------- 배속 변화 시리얼 출력 ----------
void logRate() {
  static float lastRate = 1; static uint32_t lastMs = 0;
  if (fabsf(rate - lastRate) < 0.1f * max(1.0f, lastRate) && !(rate == 1 && lastRate != 1)) return;
  if (millis() - lastMs < 200 && rate != 1) return;
  logln(String(rate > lastRate ? "가속" : "감속") + " 속도 x" + String(rate, rate < 10 ? 1 : 0) + "  | 표시 시각 " + fmtLocal(shownEpoch));
  lastRate = rate; lastMs = millis();
}

// ---------- 조이스틱 ----------
void readJoystick(float dt) {
  int x = analogRead(PIN_JX), y = analogRead(PIN_JY);
  if (JOY_SWAP_XY) { int t = x; x = y; y = t; }
  jxRaw = x; jyRaw = y;
  int dx = x - jxC, dy = y - jyC;
  if (JOY_INV_X) dx = -dx;
  if (JOY_INV_Y) dy = -dy;
  auto norm = [](int d) -> float { if (abs(d) < JOY_DEAD) return 0; float v = (abs(d) - JOY_DEAD) / (2048.0f - JOY_DEAD); return (d > 0 ? 1 : -1) * clamp01(v); };
  float ax = norm(dx), ay = -norm(dy);             // 위로 밀면 +
  physAx = ax; physAy = ay;
  // 웹 페이지 조이스틱을 쓰는 중이면 그 값을 사용 (0.4초 동안 소식 없으면 무시)
  if (millis() - webJoyMs < 400 && (fabsf(webJx) > 0.12f || fabsf(webJy) > 0.12f)) {
    auto wn = [](float v) -> float { return fabsf(v) < 0.12f ? 0 : (v > 0 ? 1 : -1) * (fabsf(v) - 0.12f) / 0.88f; };
    ax = wn(webJx); ay = wn(webJy);
  }
  bool sw = digitalRead(PIN_JSW) == LOW;
  static bool swPrev = false;
  swNow = sw;
  if (sw && !swPrev) { goLive(); lastJoyMs = millis(); logln("조이스틱: 지금 시각"); }
  swPrev = sw;
  if (fabsf(ax) >= fabsf(ay)) ay = 0; else ax = 0;   // 한 축만
  // 좌우 = 속도 조절 (손 떼도 유지)
  if (ax != 0) {
    lastJoyMs = millis();
    if (ax > 0 && rate < START_RATE) rate = START_RATE;   // 처음 밀 때 바로 ×8에서 시작
    rate = constrain(rate * powf(2, (ax > 0 ? 1 : -1) * SPEED_DOUBLINGS * fabsf(ax) * dt), 1.0f, MAX_RATE);
    if (rate > 1.001f) ctl = C_SPEED;
  }
  logRate();
  // 위아래 = 밝기 (위 밝게, 아래 어둡게), 손 떼면 저장
  if (ay != 0) {
    maxBright = constrain(maxBright + ay * BRIGHT_PER_SEC * dt, (float)BRIGHT_MIN, (float)BRIGHT_MAX);
    brightDirty = true; lastJoyMs = millis();
  } else if (brightDirty) { brightDirty = false; savePrefs(); logln("최대 밝기 " + String((int)maxBright)); }
  // 한 바퀴(24시간) 돌아 다시 지금 시각이 되면 가속 끝
  if (ctl == C_SPEED && shownEpoch - nowUtc() >= 86400) { goLive(); logln("한 바퀴 → 지금 시각, 가속 끝"); }
  if (ctl == C_SPEED && rate <= 1.001f) { goLive(); logln("속도 x1 → 지금 시각"); }   // 속도를 1까지 늦추면 지금 시각으로
}

// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.printf("\n[부팅] 이유 코드 %d (1 전원 켬, 3 소프트웨어, 4 오류로 멈춤, 6/7 와치독, 9 전원 부족)\n", (int)esp_reset_reason());
  pinMode(PIN_LIMIT, INPUT_PULLUP);
  pinMode(PIN_JSW, INPUT_PULLUP);
  analogReadResolution(12);
  ring.begin(); moodTop.begin(); moodBot.begin();
  ring.clear(); moodTop.clear(); moodBot.clear(); ring.show(); moodTop.show(); moodBot.show();
  loadPrefs();
  loadPalette();

  // 조이스틱 중앙값 보정 (켤 때 손대지 않기)
  long sx = 0, sy = 0;
  for (int i = 0; i < 32; i++) { sx += analogRead(PIN_JX); sy += analogRead(PIN_JY); delay(2); }
  jxC = sx / 32; jyC = sy / 32;
  if (JOY_SWAP_XY) { int t = jxC; jxC = jyC; jyC = t; }

  // RTC (UTC로 저장)
  Rtc.Begin();
  if (Rtc.GetIsWriteProtected()) Rtc.SetIsWriteProtected(false);
  if (!Rtc.GetIsRunning()) Rtc.SetIsRunning(true);
  RtcDateTime compiled(__DATE__, __TIME__);
  uint32_t compiledUtc = compiled.Unix32Time() - 9 * 3600;  // 컴파일한 PC가 한국 시각이라고 가정
  RtcDateTime r = Rtc.GetDateTime();
  if (!r.IsValid() || r.Unix32Time() < compiledUtc) { saveRtc(compiledUtc); r = Rtc.GetDateTime(); logln("DS1302 초기화"); }
  setSystem(r.Unix32Time());

  // 모터
  pinMode(PIN_STEP, OUTPUT); pinMode(PIN_DIR, OUTPUT); pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_STEP, LOW); digitalWrite(PIN_EN, LOW);   // EN은 LOW가 켜짐
  startStepTimer();

  // Wi-Fi
  WiFi.persistent(false);
  WiFi.mode(strlen(STA_SSID) ? WIFI_AP_STA : WIFI_AP);   // 집 와이파이를 안 쓰면 AP만 (연결이 더 안정적)
  WiFi.setSleep(false);                // 절전 끄기: 폰 접속이 끊기거나 거부되는 일 줄임
  WiFi.setTxPower(WIFI_POWER_11dBm);   // 송신 세기 낮춤: 순간 전류가 줄어 전원 불안으로 재부팅되는 일 줄임 (방 안이면 충분)
  WiFi.onEvent(onWifiEvent);
  WiFi.softAP(AP_SSID, strlen(AP_PASS) ? AP_PASS : NULL, 6, 0, 8);   // 채널 6, 숨기지 않음, 동시 접속 8대 (기본은 4대)
  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", WiFi.softAPIP());   // 모든 주소 → 전등 (QR로 연결하면 바로 앱이 뜸)
  if (strlen(STA_SSID)) WiFi.begin(STA_SSID, STA_PASS);
  sntp_set_time_sync_notification_cb(onNtp);
  configTime(0, 0, "pool.ntp.org", "time.google.com");
  http.on("/", []() { http.send_P(200, "text/html", PAGE); });
  // 폰이 인터넷 확인용으로 여는 주소(애플 hotspot-detect, 안드로이드 generate_204 등)를 모두 앱으로 보냄
  http.onNotFound([]() {
    String host = http.hostHeader();
    if (host.length() && host != WiFi.softAPIP().toString() && host != WiFi.localIP().toString() && !host.endsWith(".local")) {
      http.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/"); http.send(302, "text/plain", "");
    } else { http.sendHeader("Location", "/"); http.send(302, "text/plain", ""); }
  });
  http.begin();
  ws.begin(); ws.onEvent(onWs);
  telnetSrv.begin(); telnetSrv.setNoDelay(true);
  ArduinoOTA.setHostname(OTA_NAME); ArduinoOTA.begin();
  MDNS.addService("http", "tcp", 80);   // 집 와이파이에서 http://sola-luna.local 로 접속
  logln("AP: " + String(AP_SSID) + " → http://192.168.4.1");

  homeAxis();
  goLive();
  introStartMs = millis(); lightAppear = 0;   // 원점 잡은 뒤 시작 애니메이션
  logln("시작: " + fmtLocal(shownEpoch));
}

void loop() {
  static uint32_t lastBc = 0, lastLight = 0;
  uint32_t ms = millis();

  motorService();
  serviceNet();
  motorService();

  if (ntpSynced) { ntpSynced = false; saveRtc(nowUtc()); logln("인터넷 시간 동기화 → DS1302 저장"); if (ctl == C_LIVE) shownEpoch = nowUtc(); }

  while (Serial.available()) { static String sl; char c = Serial.read(); if (c == '\n') { command(sl); sl = ""; } else sl += c; }
  while (telnet && telnet.connected() && telnet.available()) { static String tl; char c = telnet.read(); if (c == '\n') { command(tl); tl = ""; } else if (c != '\r') tl += c; }

  if (ms - lastLight < 20) return;                 // 이하 50Hz
  float ldt = (ms - lastLight) / 1000.0f; lastLight = ms;

  readJoystick(ldt);
  if (ctl == C_LIVE) shownEpoch = nowUtc();
  else { shownEpoch += rate * ldt; if (rate == 1.0f && fabs(shownEpoch - nowUtc()) < 2) goLive(); }

  sky = skyAt(shownEpoch);
  findSunCross(shownEpoch);

  // 지평선 위: 고도/그날 최고 고도, 지평선 아래: |고도|/가장 낮은 고도 → 아래로 내려갈수록 원판은 위로 올라감
  // 원판 높이는 해 기준: 일출·일몰 = 0%, 낮 최고점·밤 가장 깊을 때 = 100%. 달은 빛(색)으로만 표현
  float tgt = bodyHeight(sky.sunAlt, sky.sunMax, sky.sunDec) * 100;
  posPct = tgt;
  float tau = FOLLOW_SEC;                                       // 앱의 원과 같은 따라가기
  if (!introDone) {
    // 시작 애니메이션 (앱과 같은 순서): 바닥 → 가운데로 떠오름 → 잠깐 머묾 → 실제 높이로 이동, 빛은 서서히 켜짐
    float t = (millis() - introStartMs) / 1000.0f;
    posPct = INTRO_CENTER * easeOut3(t / INTRO_RISE_SEC) + (tgt - INTRO_CENTER) * easeOut3((t - INTRO_HOLD_UNTIL) / INTRO_MOVE_SEC);
    lightAppear = smooth01((t - 0.2f) / 1.8f);
    tau = 0.12f;                                                // 애니메이션 곡선을 바짝 따라감
    if (t > INTRO_HOLD_UNTIL + INTRO_MOVE_SEC + 0.3f) { introDone = true; lightAppear = 1; logln("시작 애니메이션 끝"); }
  }
  if (homed && !homing) { mmode = M_FOLLOW; followTarget = pctToSteps(posPct); followTau = tau; vMax = SPD_FAST; }

  computeLights(sky);
  showLights(ldt);

  // 와이파이 연결이나 끊김 뒤 원점 다시 잡기: 1.5초 기다렸다가 (여러 대가 한꺼번에 붙어도 한 번만), 최소 10초 간격
  if (wifiChanged && !homing && ms - wifiChangedMs > 1500 && ms - lastWifiHomeMs > 10000) {
    wifiChanged = false;
    logln("와이파이 연결 변화 → 원점 다시 잡기");
    homeAxis();
    lastWifiHomeMs = millis(); wifiChanged = false;   // 원점 잡는 동안 생긴 변화는 무시
  }

  // 매일 새벽 3시(현지) 원점 다시 잡기 (LIVE일 때만)
  if (ctl == C_LIVE && timeValid()) {
    time_t lt = nowUtc() + tzMin * 60; struct tm tm; gmtime_r(&lt, &tm);
    if (tm.tm_hour == 3 && tm.tm_yday != lastRehomeDay) { lastRehomeDay = tm.tm_yday; homeAxis(); }
  }

  // 상태 보내기: 조작 중이거나 원판이 움직일 때는 0.1초마다, 가만히 있을 때는 0.5초마다 (휴대폰 배터리 절약)
  static float lastBcPos = -1;
  bool busy = ctl != C_LIVE || previewScene >= 0 || fabsf(physAx) > 0.12f || fabsf(physAy) > 0.12f || swNow
              || ms - webJoyMs < 1500 || ms - lastWsMs < 2000 || fabsf(posPct - lastBcPos) > 0.05f;
  if (ms - lastBc >= (busy ? 100u : 500u)) { lastBc = ms; lastBcPos = posPct; broadcast(); }
}

// ================= 웹 페이지 (폰에서 192.168.4.1) =================
// 해·달 전등 웹 페이지 (ESP32가 192.168.4.1 에서 보여줌)
const char PAGE[] PROGMEM =
"<!DOCTYPE html>\n"
"<html lang=\"ko\"><head>\n"
"<meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">\n"
"<title>Sola Luna Lamp</title>\n"
"<link rel=\"preconnect\" href=\"https://fonts.googleapis.com\"><style>/* Inter Tight 영문, 숫자만 앱 안에 담음: 인터넷 없이 전등 와이파이로 열어도 같은 글꼴 */@font-face{font-family:\"Inter Tight\";font-weight:500;font-display:block;src:url(data:font/woff2;base64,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) format(\"woff2\")}@font-face{font-family:\"Inter Tight\";font-weight:800;font-display:block;src:url(data:font/woff2;base64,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) format(\"woff2\")}</style>\n"
"<link href=\"https://fonts.googleapis.com/css2?family=Noto+Sans+KR:wght@400;600&display=swap\" rel=\"stylesheet\">\n"
"<style>\n"
"/* VOICE  조용한 포스터, 실제 전등 앱 화면을 그대로 웹에서 체험\n"
"   IDEA   해와 달 전등의 폰 화면 + 평면 조이스틱 원판\n"
"   PICTURE 지평선 위를 오르내리는 원, SOLA/LUNA 대형 글자\n"
"   COLOUR 낮 종이색 → 밤 먹색, 해 주황 #e4522a 하나만 강조\n"
"   TYPE   Inter Tight 800 대형 + Noto Sans KR, LAYOUT 전체 화면 한 장 */\n"
":root{color-scheme:light;--bg:rgb(239,235,227);--ink:rgb(18,18,18);--acc:#e4522a}\n"
"*{box-sizing:border-box;margin:0;padding:0;min-width:0}\n"
"html,body{height:100%}\n"
"body{word-break:keep-all;background:var(--bg);color:var(--ink);font:15px/1.4 \"Noto Sans KR\",\"Helvetica Neue\",Arial,sans-serif;overflow:hidden;transition:background 1.2s,color 1.2s}\n"
"\n"
"</style></head><body class=\"intro\">\n"
"<style>\n"
".grain{position:fixed;inset:0;pointer-events:none;opacity:.35;mix-blend-mode:multiply;transition:opacity 1.2s;\n"
"background-image:url(\"data:image/svg+xml;utf8,<svg xmlns='http://www.w3.org/2000/svg' width='160' height='160'><filter id='n'><feTurbulence type='fractalNoise' baseFrequency='.9' numOctaves='2' stitchTiles='stitch'/><feColorMatrix values='0 0 0 0 0  0 0 0 0 0  0 0 0 0 0  0 0 0 .18 0'/></filter><rect width='100%' height='100%' filter='url(%23n)'/></svg>\")}\n"
".top{position:absolute;top:0;left:0;right:0;display:flex;justify-content:space-between;align-items:flex-start;padding:20px;font-size:13px}\n"
".brand b{display:block;font:800 17px \"Inter Tight\",sans-serif;letter-spacing:-.01em}\n"
".locbtn{width:52px;height:52px;flex:none;padding:0;border-radius:50%;border:1px solid currentColor;background:none;color:inherit;font:600 13px \"Noto Sans KR\",sans-serif;cursor:pointer}\n"
".words{position:absolute;left:0;right:0;top:calc(50% + 10px);transform:translateY(-50%);display:grid;pointer-events:none}\n"
".word{grid-area:1/1;line-height:.82;overflow:hidden;font:800 1px \"Inter Tight\",sans-serif;letter-spacing:-.04em}\n"
".word p{padding:0 14px;transition:transform 1.1s cubic-bezier(.6,0,.2,1),opacity .9s ease}\n"
".word.hide p{opacity:0}.word.hide .l{transform:translateX(-70%)}.word.hide .r{transform:translateX(70%)}.word .l{text-align:left}.word .r{text-align:right}\n"
".sun p{font-size:min(40vw,240px)}.moon p{font-size:min(40vw,240px)}\n"
".horizon{z-index:0;position:absolute;left:184px;right:0;top:72%;border-top:1px dashed currentColor;opacity:.25}\n"
".orb{position:absolute;left:50%;width:min(46vw,250px);aspect-ratio:1;border-radius:50%;transform:translate(-50%,-50%);top:72%;background:rgb(228,82,40);opacity:.84;will-change:top}\n"
".side{position:absolute;right:20px;top:96px;text-align:right;font-size:13px;color:var(--acc);font-variant-numeric:tabular-nums}\n"
".side span{display:block;margin-bottom:5px;white-space:nowrap}\n"
".bottom{position:absolute;bottom:0;left:0;right:0;display:flex;justify-content:flex-end;gap:36px;padding:16px 20px;font-size:13px;border-top:1px solid currentColor}\n"
".bottom b{display:block;font:500 22px \"Inter Tight\",sans-serif;margin-top:2px;font-variant-numeric:tabular-nums}\n"
"\n"
"</style>\n"
"<style>\n"
".top,.side,.pad,.padlab,.bottom,.note,.horizon{transition:transform 1s cubic-bezier(.2,.8,.2,1),opacity 1s ease}\n"
"body.intro .top{transform:translateY(-130%);opacity:0}\n"
"body.intro .side{transform:translateX(130%);opacity:0}\n"
"body.intro .pad,body.intro .padlab{transform:translateX(-160%);opacity:0}\n"
"body.intro .bottom{transform:translateY(110%);opacity:0}\n"
"body.intro .note,body.intro .horizon{opacity:0}\n"
".side{transition-delay:.25s}.bottom{transition-delay:.35s}.pad,.padlab{transition-delay:.45s}.note{transition-delay:.65s}.horizon{transition-delay:.5s}\n"
".cap{position:fixed;left:50%;bottom:16%;transform:translate(-50%,16px);opacity:0;font:500 15px \"Inter Tight\",sans-serif;white-space:nowrap;pointer-events:none;z-index:3}\n"
".cap em{font-style:normal;opacity:.5;margin:0 .5em}\n"
"body.intro .cap{animation:cap 3s cubic-bezier(.3,.6,.3,1) 1.3s forwards}\n"
"@keyframes cap{0%{opacity:0;transform:translate(-50%,16px)}28%{opacity:1;transform:translate(-50%,0)}72%{opacity:1;transform:translate(-50%,-5px)}100%{opacity:0;transform:translate(-50%,-14px)}}\n"
"</style>\n"
"<div class=\"cap\" id=\"cap\" aria-hidden=\"true\">SOLA<em>and</em>LUNA</div>\n"
"<div class=\"grain\" id=\"grain\"></div>\n"
"<div class=\"top\"><div class=\"brand\"><b>SOLA LUNA</b><span id=\"city\">서울</span></div><div class=\"btns\"><button class=\"locbtn\" id=\"logbtn\" aria-label=\"시리얼 모니터\">로그</button><button class=\"locbtn\" id=\"tunebtn\" aria-label=\"색 고르기\">색</button><button class=\"locbtn\" id=\"locbtn\" aria-label=\"위치 바꾸기\">위치</button></div></div>\n"
"<div class=\"words\" aria-hidden=\"true\">\n"
" <div class=\"word sun hide\" id=\"wsun\"><p class=\"l\">SO</p><p class=\"r\">LA</p></div>\n"
" <div class=\"word moon hide\" id=\"wmoon\"><p class=\"l\">LU</p><p class=\"r\">NA</p></div>\n"
"</div>\n"
"<div class=\"horizon\"></div>\n"
"<div class=\"orb\" id=\"orb\"></div>\n"
"<style>.words.over{z-index:1;color:#fff;clip-path:circle(0 at 0 0)}</style>\n"
"<div class=\"words over\" id=\"wover\" aria-hidden=\"true\">\n"
" <div class=\"word sun hide\"><p class=\"l\">SO</p><p class=\"r\">LA</p></div>\n"
" <div class=\"word moon hide\"><p class=\"l\">LU</p><p class=\"r\">NA</p></div>\n"
"</div>\n"
"\n"
"\n"
"<style>\n"
".pad{z-index:2;position:absolute;left:20px;bottom:96px;width:132px;height:132px;border-radius:50%;border:1px solid currentColor;touch-action:none;cursor:grab;background:none;-webkit-tap-highlight-color:transparent;-webkit-user-select:none;user-select:none;outline:none}\n"
".puck{position:absolute;left:50%;top:50%;width:56px;height:56px;margin:-28px 0 0 -28px;border-radius:50%;background:var(--ink);box-shadow:0 6px 14px rgba(0,0,0,.25);transition:transform .18s ease-out}\n"
".puck.drag{transition:none}\n"
".lap{display:block;background:none;position:absolute;inset:-7px;width:calc(100% + 14px);height:calc(100% + 14px);transform:rotate(-90deg);pointer-events:none;overflow:visible}\n"
".lap circle{fill:none;stroke:var(--acc);stroke-width:2.5;stroke-dasharray:0 100;stroke-linecap:round}\n"
".ic{position:absolute;font:600 16px \"Inter Tight\",sans-serif;font-style:normal;opacity:.55;pointer-events:none;line-height:1}\n"
".ic.t{top:6px;left:50%;transform:translateX(-50%)}.ic.b{bottom:6px;left:50%;transform:translateX(-50%)}\n"
".ic.l{left:8px;top:50%;transform:translateY(-50%)}.ic.r{right:8px;top:50%;transform:translateY(-50%)}\n"
".padlab{z-index:2;position:absolute;left:20px;bottom:240px;width:164px;margin-left:-16px;text-align:center;white-space:nowrap;font-size:12px;line-height:1.4;opacity:.75}\n"
".padlab span{display:block;margin-top:4px;opacity:.75}\n"
".note{position:absolute;right:20px;bottom:96px;font-size:12px;opacity:.6;max-width:40%;text-align:right}\n"
"@media(max-width:600px){.pad{width:112px;height:112px;bottom:92px}.puck{width:48px;height:48px;margin:-24px 0 0 -24px}.padlab{bottom:214px;width:150px;margin-left:-19px;font-size:11.5px}.horizon{left:162px}.side{top:96px}.words{top:calc(50% - 20px)}}\n"
"</style>\n"
"<div class=\"dock\">\n"
" <div class=\"readout\">\n"
"  <div class=\"clock\" id=\"clock\" aria-live=\"off\">--:--</div>\n"
"  <p class=\"sub\" id=\"sub\">--월 --일</p>\n"
" </div>\n"
" <div class=\"tuner\">\n"
"  <div class=\"joy\" id=\"pad\" tabindex=\"0\" role=\"slider\" aria-label=\"평면 조이스틱. 좌우는 시간 속도, 위아래는 밝기. 둘레의 주황 선이 지금 밝기예요.\"><svg class=\"ring\" viewBox=\"0 0 100 100\" aria-hidden=\"true\"><circle cx=\"50\" cy=\"50\" r=\"48\" pathLength=\"100\" id=\"briRing\"/></svg><span class=\"pl t\" title=\"밝게\"><svg viewBox=\"0 0 10 10\" aria-hidden=\"true\"><path d=\"M4.25 0h1.5v4.25H10v1.5H5.75V10h-1.5V5.75H0v-1.5h4.25Z\"/></svg></span><span class=\"pl b\" title=\"어둡게\"><svg viewBox=\"0 0 10 10\" aria-hidden=\"true\"><path d=\"M0 4.25h10v1.5H0Z\"/></svg></span><span class=\"pl l\" title=\"천천히\"><svg viewBox=\"0 0 16 10\" aria-hidden=\"true\"><path d=\"M16 0 8 5 16 10ZM8 0 0 5 8 10Z\"/></svg></span><span class=\"pl r\" title=\"빠르게\"><svg viewBox=\"0 0 16 10\" aria-hidden=\"true\"><path d=\"M0 0 8 5 0 10ZM8 0 16 5 8 10Z\"/></svg></span><div class=\"puck\" id=\"puck\"></div></div>\n"
"  <canvas id=\"ruler\" tabindex=\"0\" role=\"slider\" aria-label=\"시간 눈금. 오른쪽으로 끌면 빨라지고 왼쪽으로 끌면 느려져요. 위아래로 끌면 밝기가 바뀌어요.\"></canvas>\n"
"  <i class=\"needle\" aria-hidden=\"true\"></i>\n"
" </div>\n"
" <p class=\"note\" id=\"note\">전등과 연결되지 않아 브라우저에서 같은 계산으로 보여 줘요.</p>\n"
"</div>\n"
"\n"
"<style>\n"
".btns{display:flex;gap:10px}\n"
"@media(max-width:600px){.btns{gap:7px}.top .locbtn{width:46px;height:46px;font-size:12px}}\n"
".panel{position:fixed;inset:0;z-index:8;background:var(--bg);color:var(--ink);overflow-y:auto;overscroll-behavior:contain;transform:translateY(102%);transition:transform .39s cubic-bezier(.2,.8,.2,1);-webkit-overflow-scrolling:touch}\n"
".panel.open{transform:none}\n"
".pn-in{max-width:640px;margin:0 auto;padding:0 20px 56px}\n"
".pn-head{position:sticky;top:0;z-index:2;display:flex;justify-content:space-between;align-items:center;gap:16px;padding:20px 0 16px;margin-bottom:18px;background:var(--bg);border-bottom:1px solid currentColor}\n"
".pn-head h2{font:600 22px/1.3 \"Noto Sans KR\",sans-serif}\n"
".pn-lead{font-size:15px;line-height:1.65;opacity:.8;max-width:34em}\n"
".pn-h{font-size:14px;font-weight:600;margin:26px 0 0}\n"
"</style>\n"
"<style>\n"
".tn-chips{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px;margin-top:10px}\n"
".tn-chips button{min-height:44px;border:1px solid currentColor;background:none;color:inherit;border-radius:22px;font:15px \"Noto Sans KR\",sans-serif;cursor:pointer}\n"
".tn-chips button.on{background:var(--ink);color:var(--bg)}\n"
".tn-sw{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:10px;margin-top:10px}\n"
".tn-sw button{display:block;padding:0 0 8px;border:0;border-bottom:3px solid transparent;background:none;color:inherit;text-align:left;font:13px/1.4 \"Noto Sans KR\",sans-serif;cursor:pointer}\n"
".tn-sw button.on{border-bottom-color:var(--acc);font-weight:600}\n"
".tn-sw i{display:block;height:58px;margin-bottom:6px;box-shadow:inset 0 0 0 1px rgba(128,128,128,.3)}\n"
".tn-rgb{display:grid;grid-template-columns:24px minmax(0,1fr) 40px;gap:4px 10px;align-items:center;margin-top:10px}\n"
".tn-rgb output{text-align:right;font-variant-numeric:tabular-nums}\n"
".tn-rgb input,.tn-bri input{width:100%;height:32px}\n"
"#tnR{accent-color:#e23b3b}#tnG{accent-color:#2f9e55}#tnB{accent-color:#3263d6}#tnBri{accent-color:var(--acc)}\n"
".tn-pick{display:flex;gap:12px;align-items:center;margin-top:8px}\n"
".tn-pick input{width:56px;height:44px;border:0;padding:0;background:none}\n"
".tn-bri label{display:flex;justify-content:space-between;font-weight:600}\n"
".tn-act{display:flex;gap:10px;flex-wrap:wrap;margin-top:22px}\n"
".tn-act button{min-height:48px;border-radius:24px;padding:0 20px;font:600 15px \"Noto Sans KR\",sans-serif;cursor:pointer;border:1px solid currentColor;background:none;color:inherit}\n"
".tn-act .save{background:var(--acc);border-color:var(--acc);color:#fff}\n"
".tn-msg{margin-top:12px;font-size:14px;min-height:1.4em;color:var(--acc)}\n"
"</style>\n"
"<style>\n"
"/* 색 화면: 가운데 큰 원 = 원판 링, 위 호 = 위쪽 빛, 아래 호 = 아래쪽 빛. 아래는 Braun 오디오 같은 세로 슬라이더와 노브 */\n"
".tn-stage{margin:36px 0 8px}\n"
".tn-orb{display:block;width:100%;max-width:440px;margin:0 auto;overflow:visible}\n"
".tn-orb .part{cursor:pointer;outline:none}\n"
".tn-orb .hit{fill:none;stroke:transparent;stroke-width:44}\n"
".tn-orb .arc{fill:none;stroke-width:14;stroke-linecap:butt}\n"
".tn-orb .disc{stroke:none}\n"
".tn-orb .lead{fill:none;stroke:currentColor;stroke-width:1;opacity:.35}\n"
".tn-orb .lb{font:500 13px \"Noto Sans KR\",sans-serif;fill:currentColor;opacity:.55}\n"
".tn-orb .lv{font:11px \"Inter Tight\",sans-serif;fill:currentColor;opacity:.45;font-variant-numeric:tabular-nums}\n"
".tn-orb .part.on .lb{opacity:1;font-weight:700}.tn-orb .part.on .lead{opacity:1}.tn-orb .part.on .lv{opacity:.8}\n"
".tn-orb .part:focus-visible .lb{text-decoration:underline}\n"
".tn-con{display:flex;flex-wrap:wrap;align-items:flex-start;justify-content:space-between;gap:40px 28px;margin-top:30px}\n"
".tn-vs{display:flex;gap:30px;padding-left:30px}\n"
".vs,.kn{display:flex;flex-direction:column;align-items:center;gap:14px;outline:none;touch-action:none;cursor:ns-resize;-webkit-user-select:none;user-select:none}\n"
".vl{font-size:12px;opacity:.6}\n"
".vs output,.kn output{font:12px \"Inter Tight\",sans-serif;font-variant-numeric:tabular-nums;opacity:.7;min-width:3ch;text-align:center}\n"
".vt{position:relative;width:34px;height:184px}\n"
".vt::before{content:\"\";position:absolute;left:50%;top:0;bottom:0;width:2px;margin-left:-1px;background:currentColor}\n"
".vt::after{content:\"\";position:absolute;left:-6px;width:8px;top:0;bottom:0;background:repeating-linear-gradient(currentColor 0 1px,transparent 1px calc(12.5% - .125px));opacity:.5}\n"
".vt b{position:absolute;right:calc(100% + 10px);transform:translateY(50%);font:400 10px \"Inter Tight\",sans-serif;opacity:.5}\n"
".vs+.vs .vt b{display:none}\n"
".vk{position:absolute;left:50%;width:30px;height:9px;margin:0 0 -4.5px -15px;background:var(--ink);bottom:0}\n"
".vs:focus-visible .vk,.kn:focus-visible .kd{outline:2px solid var(--acc);outline-offset:3px}\n"
".kn svg{width:120px;height:120px;overflow:visible}\n"
".kn .kd{fill:var(--ink)}.kn .kl{stroke:var(--bg);stroke-width:3;stroke-linecap:round}\n"
".kn circle.d{fill:currentColor;opacity:.2}.kn circle.d.on{opacity:1}\n"
".tn-btns{display:flex;gap:26px;align-items:flex-end;align-self:flex-end}\n"
".tb{display:flex;flex-direction:column;align-items:center;gap:10px;border:0;background:none;color:inherit;padding:0;font:500 12px \"Noto Sans KR\",sans-serif;cursor:pointer}\n"
".tb i{display:block;width:30px;height:30px;border-radius:50%;background:var(--ink)}\n"
".tb.save i{width:58px;height:58px;background:var(--acc)}\n"
".tb input{width:30px;height:30px;border:0;padding:0;border-radius:50%;overflow:hidden;background:none;cursor:pointer}\n"
".tb input::-webkit-color-swatch-wrapper{padding:0}.tb input::-webkit-color-swatch{border:0;border-radius:50%}.tb input::-moz-color-swatch{border:0;border-radius:50%}\n"
"@media(max-width:600px){.tn-con{gap:44px 20px}.tn-vs{gap:22px}.vt{height:160px}.tn-btns{width:100%;justify-content:flex-end}}\n"
"</style>\n"
"<style>\n"
"/* 색 화면 열기: 메인의 큰 원이 가운데로 날아가 원판 링이 되고, 나머지는 사방으로 빠지고, 조절부는 아래에서 올라옴 */\n"
".top,.words,.dock,.horizon{transition:transform .52s cubic-bezier(.4,0,.2,1),opacity .39s ease}\n"
"body.tuning .top{transform:translateY(-140%);opacity:0;transition-delay:0s}\n"
"body.tuning .dock{transform:translateY(130%);opacity:0;transition-delay:0s}\n"
"body.tuning .horizon{opacity:0}\n"
"body.tuning .word p{transition:transform .52s cubic-bezier(.4,0,.2,1),opacity .39s ease!important}\n"
"body.tuning .word p.l{transform:translateX(-110vw)!important}body.tuning .word p.r{transform:translateX(110vw)!important}\n"
"body.orbaway .orb{opacity:0!important}\n"
".flyer{position:fixed;z-index:9;border-radius:50%;pointer-events:none;transform-origin:0 0;will-change:transform}\n"
"#tune{background:transparent;transform:none;visibility:hidden;transition:visibility 0s .52s}\n"
"#tune.open{visibility:visible;transition:visibility 0s}\n"
"#tune .pn-head,#tune .pn-lead{opacity:0;transform:translateY(-12px);transition:opacity .33s ease,transform .39s cubic-bezier(.2,.8,.2,1)}\n"
"#tune.open .pn-head,#tune.open .pn-lead{opacity:1;transform:none;transition-delay:.23s}\n"
"#tune .tn-orb #tnC0{opacity:0}\n"
"#tune.arrived .tn-orb #tnC0{opacity:1}\n"
"#tune .tn-orb .arc,#tune .tn-orb .lead,#tune .tn-orb text{opacity:0;transition:opacity .29s ease}\n"
"#tune.arrived .tn-orb .arc{opacity:1}#tune.arrived .tn-orb .lead{opacity:.35}#tune.arrived .tn-orb .lb{opacity:.55}#tune.arrived .tn-orb .lv{opacity:.45}\n"
"#tune.arrived .tn-orb .part.on .lead,#tune.arrived .tn-orb .part.on .lb{opacity:1}#tune.arrived .tn-orb .part.on .lv{opacity:.8}\n"
"#tune.arrived .tn-orb .arc{transition-delay:0s}#tune.arrived .tn-orb .lead,#tune.arrived .tn-orb text{transition-delay:.1s}\n"
".tn-lower{transform:translateY(75vh);opacity:0;transition:transform .45s cubic-bezier(.4,0,.2,1),opacity .26s ease}\n"
"#tune.open .tn-lower{transform:none;opacity:1;transition:transform .59s cubic-bezier(.2,.8,.2,1) .2s,opacity .33s ease .2s}\n"
"</style>\n"
"<style>\n"
"/* 구간은 한 줄, 조절은 가로 슬라이더. 막대 색이 그 값을 올리면 어떻게 바뀌는지 보여 줌 */\n"
".tn-chips{grid-template-columns:repeat(6,minmax(0,1fr))!important;gap:0 4px!important;margin-top:18px!important}\n"
".tn-chips button{font-size:12px!important;gap:10px!important;white-space:nowrap}\n"
".tn-chips button::after{width:18px!important;height:18px!important}\n"
".tn-con{display:block!important;margin-top:26px}\n"
".tn-hs{display:grid;grid-template-columns:44px minmax(0,1fr) 40px;gap:30px 14px;align-items:center}\n"
".hs{display:contents}\n"
".hs .vl{font-size:12px;opacity:.65}\n"
".hs output{font:12px \"Inter Tight\",sans-serif;font-variant-numeric:tabular-nums;opacity:.7;text-align:right}\n"
".ht{position:relative;height:30px;touch-action:none;cursor:ew-resize;outline:none}\n"
".ht::before{content:\"\";position:absolute;left:0;right:0;top:50%;height:8px;margin-top:-4px;background:var(--trk,currentColor);border-radius:1px}\n"
".ht::after{content:\"\";position:absolute;left:0;right:0;top:calc(50% + 9px);height:5px;background:repeating-linear-gradient(90deg,currentColor 0 1px,transparent 1px calc(10% - .1px));opacity:.4}\n"
".hk{position:absolute;top:50%;left:0;width:9px;height:28px;margin:-14px 0 0 -4.5px;background:var(--ink);border-radius:1px;box-shadow:0 0 0 2px var(--bg)}\n"
".hs:focus-visible .hk{outline:2px solid var(--acc);outline-offset:3px}\n"
".tn-btns{justify-content:flex-end;margin-top:44px;padding-top:24px;border-top:1px solid color-mix(in srgb,var(--ink) 16%,transparent)}\n"
"@media(max-width:600px){.tn-chips button{font-size:11px!important}.tn-hs{grid-template-columns:34px minmax(0,1fr) 34px;gap:28px 12px}}\n"
"</style>\n"
"<style>\n"
"/* 설정 창: 화면 아래에서 올라오는 시트. 뒤는 살짝 어둡게, 바깥을 누르면 닫힘 */\n"
".panel{background:rgba(0,0,0,.28)!important;transform:none!important;overflow:hidden!important;visibility:hidden;opacity:0;transition:opacity .29s ease,visibility 0s .39s!important}\n"
".panel.open{visibility:visible;opacity:1;transition:opacity .29s ease,visibility 0s!important}\n"
".panel .pn-in{position:absolute;left:0;right:0;bottom:0;margin:0 auto;max-width:680px;max-height:88vh;max-height:88dvh;overflow-y:auto;overscroll-behavior:contain;-webkit-overflow-scrolling:touch;background:var(--bg);border-radius:26px 26px 0 0;box-shadow:0 -12px 40px rgba(0,0,0,.18);transform:translateY(104%);transition:transform .27s cubic-bezier(.4,0,.9,.6)}\n"
".panel.open .pn-in{transform:none;transition:transform .4s cubic-bezier(.32,.72,0,1)}\n"
".pn-head{border-radius:26px 26px 0 0}\n"
".pn-head::before{content:\"\";position:absolute;left:50%;top:10px;width:40px;height:4px;margin-left:-20px;border-radius:2px;background:currentColor;opacity:.2}\n"
"#tune{background:transparent!important}\n"
"/* 색 화면은 창이 올라오지 않음: 화면 전체를 쓰고, 원은 날아와 자리잡고, 설정 내용만 아래에서 올라옴 */\n"
"#tune .pn-in,#tune.open .pn-in{top:0;max-height:none;height:100%;border-radius:0;box-shadow:none;background:transparent;transform:none;transition:none}\n"
"#tune .pn-head{border-radius:0}#tune .pn-head::before{display:none}\n"
"#tune .pn-head,#tune .pn-lead{opacity:0;transform:translateY(-10px);transition:opacity .23s ease,transform .26s ease}\n"
"#tune.open .pn-head,#tune.open .pn-lead{opacity:1;transform:none;transition:opacity .33s ease .23s,transform .39s cubic-bezier(.32,.72,0,1) .23s}\n"
"#tune .tn-lower{transform:translateY(80vh);opacity:0;transition:transform .27s cubic-bezier(.4,0,.9,.6),opacity .2s ease .08s}\n"
"#tune.open .tn-lower{transform:none;opacity:1;transition:transform .52s cubic-bezier(.32,.72,0,1) .16s,opacity .26s ease .16s}\n"
"</style>\n"
"<section class=\"panel\" id=\"tune\" role=\"dialog\" aria-modal=\"true\" aria-labelledby=\"tnTitle\">\n"
" <div class=\"pn-in\">\n"
"  <div class=\"pn-head\"><h2 id=\"tnTitle\">빛의 색</h2><button class=\"locbtn\" id=\"tuneClose\" aria-label=\"빛의 색 닫기\">닫기</button></div>\n"
"  <p class=\"pn-lead\" id=\"tnState\">전등과 연결되면 고르는 색이 실제 조명에 바로 보여요.</p>\n"
"  <div class=\"tn-stage\">\n"
"  <svg class=\"tn-orb\" viewBox=\"0 0 400 300\" role=\"group\" aria-label=\"세 가지 빛. 누르면 그 빛의 색을 고쳐요.\">\n"
"   <g id=\"tnG1\" class=\"part\" role=\"button\" tabindex=\"0\" aria-label=\"위쪽 빛 고치기\"><path d=\"M257.1 111.0 A114 114 0 0 0 42.9 111.0\" class=\"hit\"/><path d=\"M257.1 111.0 A114 114 0 0 0 42.9 111.0\" class=\"arcol\"/><path d=\"M257.1 111.0 A114 114 0 0 0 42.9 111.0\" id=\"tnC1\" class=\"arc\"/><path d=\"M230.6 69.4 L254.6 45.4 L300 45.4\" class=\"lead\"/><text x=\"306\" y=\"49.4\" class=\"lb\">위쪽 빛</text><text x=\"306\" y=\"65.4\" class=\"lv\" id=\"tnT1\"></text></g>\n"
"   <g id=\"tnG0\" class=\"part\" role=\"button\" tabindex=\"0\" aria-label=\"원판 링 고치기\"><circle cx=\"150\" cy=\"150\" r=\"92.5\" class=\"discol\"/><circle cx=\"150\" cy=\"150\" r=\"92\" id=\"tnC0\" class=\"disc\"/><path d=\"M242.0 150.0 L300 150.0\" class=\"lead\"/><text x=\"306\" y=\"154.0\" class=\"lb\">원판 링</text><text x=\"306\" y=\"170.0\" class=\"lv\" id=\"tnT0\"></text></g>\n"
"   <g id=\"tnG2\" class=\"part\" role=\"button\" tabindex=\"0\" aria-label=\"아래쪽 빛 고치기\"><path d=\"M42.9 189.0 A114 114 0 0 0 257.1 189.0\" class=\"hit\"/><path d=\"M42.9 189.0 A114 114 0 0 0 257.1 189.0\" class=\"arcol\"/><path d=\"M42.9 189.0 A114 114 0 0 0 257.1 189.0\" id=\"tnC2\" class=\"arc\"/><path d=\"M230.6 230.6 L254.6 254.6 L300 254.6\" class=\"lead\"/><text x=\"306\" y=\"258.6\" class=\"lb\">아래쪽 빛</text><text x=\"306\" y=\"274.6\" class=\"lv\" id=\"tnT2\"></text></g>\n"
"  </svg>\n"
"  </div>\n"
"  <div class=\"tn-lower\">\n"
"  <div class=\"tn-chips\" id=\"tnScenes\" role=\"group\" aria-label=\"시간대\"></div>\n"
"  <p class=\"pn-h\">조절</p>\n"
"  <div class=\"tn-con\">\n"
"   <div class=\"tn-hs\">\n"
"    <div class=\"hs\" data-ch=\"0\" role=\"slider\" tabindex=\"0\" aria-label=\"빨강\" aria-valuemin=\"0\" aria-valuemax=\"255\"><span class=\"vl\">R</span><div class=\"ht\"><i class=\"hk\"></i></div><output></output></div>\n"
"    <div class=\"hs\" data-ch=\"1\" role=\"slider\" tabindex=\"0\" aria-label=\"초록\" aria-valuemin=\"0\" aria-valuemax=\"255\"><span class=\"vl\">G</span><div class=\"ht\"><i class=\"hk\"></i></div><output></output></div>\n"
"    <div class=\"hs\" data-ch=\"2\" role=\"slider\" tabindex=\"0\" aria-label=\"파랑\" aria-valuemin=\"0\" aria-valuemax=\"255\"><span class=\"vl\">B</span><div class=\"ht\"><i class=\"hk\"></i></div><output></output></div>\n"
"    <div class=\"hs\" data-ch=\"bri\" role=\"slider\" tabindex=\"0\" aria-label=\"전체 밝기\" aria-valuemin=\"10\" aria-valuemax=\"255\"><span class=\"vl\">밝기</span><div class=\"ht\"><i class=\"hk\"></i></div><output></output></div>\n"
"   </div>\n"
"   <div class=\"tn-btns\">\n"
"    <label class=\"tb\"><input type=\"color\" id=\"tnPick\" aria-label=\"색 고르기 판\"><span>직접</span></label>\n"
"    <button class=\"tb\" id=\"tnReset\"><i></i><span>처음 색</span></button>\n"
"    <button class=\"tb save\" id=\"tnSave\"><i></i><span>저장</span></button>\n"
"   </div>\n"
"  </div>\n"
"  <p class=\"tn-msg\" id=\"tnMsg\" aria-live=\"polite\"></p>\n"
"  </div>\n"
" </div>\n"
"</section>\n"
"<style>\n"
".lg-term{background:#141517;color:#e9e6df;padding:12px 14px;height:min(52vh,460px);overflow-y:auto;font:13px/1.55 ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;white-space:pre-wrap;word-break:break-all;margin-top:18px}\n"
".lg-term .t{color:#8b8a86;margin-right:8px}.lg-term .me{color:#ff8a5c}\n"
".lg-in{display:grid;grid-template-columns:minmax(0,1fr) auto;gap:8px;margin-top:10px}\n"
".lg-in input{min-height:46px;border:1px solid currentColor;border-radius:23px;background:none;color:inherit;font:16px ui-monospace,Menlo,monospace;padding:0 16px}\n"
".lg-in button,.lg-q button{min-height:46px;border:1px solid currentColor;border-radius:23px;background:none;color:inherit;font:600 15px \"Noto Sans KR\",sans-serif;padding:0 18px;cursor:pointer}\n"
".lg-q{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}\n"
".lg-q button{font-weight:400;font-size:14px}\n"
"</style>\n"
"<section class=\"panel\" id=\"logp\" role=\"dialog\" aria-modal=\"true\" aria-labelledby=\"lgTitle\">\n"
" <div class=\"pn-in\">\n"
"  <div class=\"pn-head\"><h2 id=\"lgTitle\">시리얼 모니터</h2><button class=\"locbtn\" id=\"logClose\" aria-label=\"시리얼 모니터 닫기\">닫기</button></div>\n"
"  <p class=\"pn-lead\" id=\"lgState\">전등과 연결되면 시리얼 모니터에 찍히는 내용이 여기에 그대로 보여요.</p>\n"
"  <div class=\"lg-term\" id=\"lgTerm\" role=\"log\" aria-live=\"polite\"></div>\n"
"  <form class=\"lg-in\" id=\"lgForm\"><input id=\"lgCmd\" autocomplete=\"off\" autocapitalize=\"characters\" placeholder=\"명령 (예: D)\" aria-label=\"명령 입력\"><button>보내기</button></form>\n"
"  <div class=\"lg-q\"><button data-c=\"D\">D 상태</button><button data-c=\"H\">H 원점 다시</button><button data-c=\"N\">N 지금 시각</button><button data-c=\"S60\">S60 60배속</button><button data-x=\"clear\">화면 지우기</button></div>\n"
" </div>\n"
"</section>\n"
"<style>\n"
".cities{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:8px;margin-top:10px}\n"
".cities button,.loc-row button{min-height:44px;border:1px solid currentColor;background:none;color:inherit;font:15px \"Noto Sans KR\",sans-serif;border-radius:22px;cursor:pointer}\n"
".cities button.on{background:var(--ink);color:var(--bg)}\n"
".loc-row{display:grid;grid-template-columns:repeat(3,minmax(0,1fr)) auto;gap:14px;align-items:end;margin-top:10px}\n"
".loc-row label{font-size:13px;display:block;opacity:.75}\n"
".loc-row input{width:100%;padding:8px 2px;border:none;border-bottom:1px solid currentColor;background:none;color:inherit;font-size:16px}\n"
".loc-row button{padding:0 22px;background:var(--acc);border-color:var(--acc);color:#fff;font-weight:600}\n"
"@media(max-width:600px){.cities{grid-template-columns:repeat(3,minmax(0,1fr))}.loc-row{grid-template-columns:repeat(2,minmax(0,1fr))}.loc-row button{grid-column:1/-1}}\n"
"*{-webkit-tap-highlight-color:transparent}\n"
"button:focus-visible,.pad:focus-visible,input:focus-visible{outline:2px solid var(--acc);outline-offset:2px}\n"
"</style>\n"
"<section class=\"panel\" id=\"locp\" role=\"dialog\" aria-modal=\"true\" aria-labelledby=\"locTitle\">\n"
" <div class=\"pn-in\">\n"
"  <div class=\"pn-head\"><h2 id=\"locTitle\">위치</h2><button class=\"locbtn\" id=\"locClose\" aria-label=\"위치 닫기\">닫기</button></div>\n"
"  <p class=\"pn-lead\">해와 달의 고도를 이 위치 기준으로 계산해요. 도시를 고르거나 위도와 경도를 직접 넣어 주세요.</p>\n"
"  <p class=\"pn-h\">도시</p>\n"
"  <div class=\"cities\" id=\"cities\"></div>\n"
"  <p class=\"pn-h\">직접 입력</p>\n"
"  <div class=\"loc-row\">\n"
"   <div><label for=\"iLat\">위도</label><input id=\"iLat\" type=\"number\" step=\"0.0001\"></div>\n"
"   <div><label for=\"iLon\">경도</label><input id=\"iLon\" type=\"number\" step=\"0.0001\"></div>\n"
"   <div><label for=\"iTz\">시간대 (UTC + 시간)</label><input id=\"iTz\" type=\"number\" step=\"0.5\"></div>\n"
"   <button id=\"apply\">적용</button>\n"
"  </div>\n"
" </div>\n"
"</section>\n"
"\n"
"<style>\n"
"/* 조작: 라디오 튜너처럼 시각 하나를 크게, 아래에 하루 눈금 하나. 바늘은 가운데 고정, 눈금이 흘러감 */\n"
".dock{position:absolute;left:0;right:0;bottom:0;z-index:2;text-align:center;padding-bottom:16px;transition:transform 1s cubic-bezier(.2,.8,.2,1) .35s,opacity 1s ease .35s}\n"
"body.intro .dock{transform:translateY(110%);opacity:0}\n"
".readout{position:relative;margin-bottom:14px}\n"
".clock{font:500 clamp(56px,8.5vw,88px)/1 \"Inter Tight\",sans-serif;letter-spacing:-.035em;font-variant-numeric:tabular-nums}\n"
".clock em{font-style:normal;opacity:.3}\n"
".sub{margin-top:8px;font-size:13px;opacity:.65}\n"
".nowbtn{position:absolute;left:50%;top:-38px;transform:translateX(-50%);height:28px;padding:0 14px;border:0;border-radius:14px;background:color-mix(in srgb,var(--ink) 10%,transparent);color:inherit;font:500 12px \"Noto Sans KR\",sans-serif;cursor:pointer}\n"
".nowbtn[hidden]{display:none}\n"
".tuner{position:relative;height:86px}\n"
"#ruler{position:absolute;left:0;top:0;width:100%;height:100%;touch-action:none;cursor:ew-resize;outline:none}\n"
"#ruler:focus-visible{outline:2px solid var(--acc);outline-offset:-2px}\n"
".needle{position:absolute;left:50%;top:-6px;bottom:18px;width:2px;margin-left:-1px;background:var(--acc);pointer-events:none}\n"
".joy{position:absolute;left:28px;bottom:calc(100% + 16px);width:96px;height:96px;border-radius:50%;color:var(--ink);background:color-mix(in srgb,currentColor 12%,transparent);box-shadow:inset 0 0 0 1px color-mix(in srgb,currentColor 30%,transparent);-webkit-backdrop-filter:blur(8px);backdrop-filter:blur(8px);touch-action:none;cursor:grab;outline:none;-webkit-user-select:none;user-select:none}\n"
".joy:focus-visible{outline:2px solid var(--acc);outline-offset:6px}\n"
".joy .puck{position:absolute;left:50%;top:50%;width:22px;height:22px;margin:-11px 0 0 -11px;border-radius:50%;background:var(--acc);transition:transform .18s ease-out}\n"
".joy .puck.drag{transition:none}\n"
".joy .ring{position:absolute;inset:-8px;width:calc(100% + 16px);height:calc(100% + 16px);transform:rotate(-90deg);overflow:visible;pointer-events:none}\n"
".joy .ring circle{fill:none;stroke:var(--acc);stroke-width:1.2;stroke-dasharray:0 100;stroke-linecap:round}\n"
".bri{position:absolute;top:-74px;width:44px;height:44px;border-radius:50%;border:1px solid color-mix(in srgb,var(--ink) 22%,transparent);background:none;color:inherit;font:400 20px/1 \"Inter Tight\",sans-serif;cursor:pointer;display:grid;place-items:center}\n"
".bri#briDn{left:24px}.bri.up{right:24px}\n"
".bri svg{position:absolute;inset:-1px;width:calc(100% + 2px);height:calc(100% + 2px);transform:rotate(-90deg);overflow:visible}\n"
".bri svg circle{fill:none;stroke:var(--acc);stroke-width:1.5;stroke-dasharray:0 100}\n"
".dock .note{position:static;margin-top:6px;max-width:none;text-align:center;font-size:11.5px;opacity:.5}\n"
".horizon{left:0!important;top:60%}\n"
".words{top:calc(50% - 85px)}\n"
"@media(max-width:600px){.clock{font-size:60px}.joy{left:18px;width:80px;height:80px;bottom:calc(100% + 12px)}.joy .puck{width:20px;height:20px;margin:-10px 0 0 -10px}.tuner{height:78px}.words{top:calc(50% - 70px)}}\n"
"</style>\n"
"<style>\n"
"/* 아래 줄: 날짜와 시각, 속도 눈금, 밝기 노브. 숫자 대신 바늘과 점으로 보여 줌 */\n"
".bottom{display:grid!important;grid-template-columns:auto minmax(0,1fr) auto;align-items:center;gap:32px;padding:14px 20px 16px}\n"
".when{display:flex;gap:14px;align-items:baseline}\n"
".when b{display:inline;margin:0;font:500 22px \"Inter Tight\",sans-serif;font-variant-numeric:tabular-nums}\n"
".gauge{display:flex;align-items:center;gap:12px;font-size:11px}\n"
".gl{opacity:.75;white-space:nowrap}\n"
".scale{position:relative;flex:none;width:min(340px,30vw);height:30px}\n"
".scale::before{content:\"\";position:absolute;left:0;right:0;top:50%;border-top:1.5px solid currentColor}\n"
".scale .tk{position:absolute;top:calc(50% + 4px);width:1px;height:5px;background:currentColor;opacity:.6}\n"
".scale .tk.big{height:9px;opacity:1}\n"
".scale .mk{position:absolute;top:50%;left:0;width:9px;height:26px;margin:-13px 0 0 -4.5px;background:var(--ink);border-radius:1px;transition:background .3s}\n"
".scale .mk.go{background:var(--acc)}\n"
".spd{justify-content:flex-end}\n"
".knob{width:78px;height:50px;overflow:visible}\n"
".knob .kd{fill:color-mix(in srgb,var(--ink) 38%,transparent)}.knob .kn{stroke:var(--ink);stroke-width:2.2;stroke-linecap:round}\n"
".knob circle.d{fill:currentColor;opacity:.22}.knob circle.d.on{opacity:1}\n"
"@media(max-width:600px){.scale{flex:1;width:auto}.bottom{gap:14px;padding:12px 14px 14px}.when{flex-direction:column;gap:2px}.when b{font-size:17px}.gauge{gap:8px}.gl{display:none}.knob{width:66px;height:43px}}\n"
"</style>\n"
"<style>\n"
"/* 조작 UI: 디터 람스(Braun) 오디오처럼 검은 원판, 가는 눈금, 작은 글자. 색은 --bg / --ink / --acc 그대로 */\n"
".locbtn{width:52px;height:auto;border:0;border-radius:0;background:none;display:flex;flex-direction:column;align-items:center;gap:7px;font:500 12px \"Noto Sans KR\",sans-serif;line-height:1}\n"
".locbtn::after{content:\"\";width:26px;height:26px;border-radius:50%;background:color-mix(in srgb,currentColor 12%,transparent);box-shadow:inset 0 0 0 1px color-mix(in srgb,currentColor 30%,transparent);-webkit-backdrop-filter:blur(8px);backdrop-filter:blur(8px);transition:transform .12s}\n"
".locbtn:active::after{transform:scale(.92)}\n"
"@media(max-width:600px){.top .locbtn{width:44px;height:auto;font-size:11.5px}.top .locbtn::after{width:24px;height:24px}}\n"
".pad{left:60px;bottom:126px;width:100px;height:100px;border:0;background:color-mix(in srgb,var(--ink) 38%,transparent);overflow:visible}\n"
".puck{width:22px;height:22px;margin:-11px 0 0 -11px;background:var(--acc)!important;box-shadow:none}\n"
".lap{inset:-16px;width:calc(100% + 32px);height:calc(100% + 32px);transform:none}\n"
".lap line{stroke:currentColor;stroke-width:.7;opacity:.3;stroke-linecap:butt}\n"
".lap line.on{stroke:var(--acc);opacity:1}\n"
".pl{position:absolute;font-size:11px;line-height:1;white-space:nowrap;opacity:.75;pointer-events:none}\n"
".pl.t{bottom:calc(100% + 22px);left:50%;transform:translateX(-50%)}.pl.b{top:calc(100% + 22px);left:50%;transform:translateX(-50%)}\n"
".pl.l{right:calc(100% + 22px);top:50%;transform:translateY(-50%)}.pl.r{left:calc(100% + 22px);top:50%;transform:translateY(-50%)}\n"
".padlab{display:none}\n"
".horizon{left:240px}\n"
"@media(max-width:600px){.pad{left:52px;bottom:108px;width:84px;height:84px}.puck{width:20px;height:20px;margin:-10px 0 0 -10px}.pl.l,.pl.r{writing-mode:vertical-rl}.pl.l{right:calc(100% + 18px)}.pl.r{left:calc(100% + 18px)}.pl.t{bottom:calc(100% + 18px)}.pl.b{top:calc(100% + 18px)}.horizon{left:196px}}\n"
"/* 패널 안 조작 */\n"
".tn-chips,.cities{gap:14px 8px}\n"
".tn-chips button,.cities button{min-height:0;border:0;border-radius:0;background:none;display:flex;flex-direction:column;align-items:center;gap:8px;padding:4px 0;font-size:13px}\n"
".tn-chips button::after,.cities button::after{content:\"\";width:24px;height:24px;border-radius:50%;background:var(--ink)}\n"
".tn-chips button.on,.cities button.on{background:none;color:inherit;font-weight:600}\n"
".tn-chips button.on::after,.cities button.on::after{background:radial-gradient(circle,var(--acc) 0 34%,var(--ink) 36%)}\n"
".tn-sw button{text-align:center;border-bottom:0;padding:0}\n"
".tn-sw i{width:60px;height:60px;margin:0 auto 8px;border-radius:50%}\n"
".tn-sw button.on i{box-shadow:0 0 0 3px var(--bg),0 0 0 4.5px var(--ink)}\n"
"input[type=range]{-webkit-appearance:none;appearance:none;height:30px;background:\n"
" linear-gradient(currentColor,currentColor) 0 50%/100% 1.5px no-repeat,\n"
" repeating-linear-gradient(90deg,currentColor 0 1px,transparent 1px calc(10% - .1px)) 0 100%/calc(100% + 1px) 5px no-repeat}\n"
"input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:9px;height:26px;border-radius:1px;background:var(--ink);border:0}\n"
"input[type=range]::-moz-range-thumb{width:9px;height:26px;border-radius:1px;background:var(--ink);border:0}\n"
"input[type=range]::-moz-range-track{background:none}\n"
".tn-rgb b{font-weight:500}\n"
".tn-act{gap:28px;align-items:flex-end}\n"
".tn-act button{min-height:0;border:0;border-radius:0;background:none;padding:0;display:flex;flex-direction:column;align-items:center;gap:8px;font:500 13px \"Noto Sans KR\",sans-serif}\n"
".tn-act button::before{content:\"\";width:32px;height:32px;border-radius:50%;background:var(--ink)}\n"
".tn-act .save{background:none;color:inherit}\n"
".tn-act .save::before{width:56px;height:56px;background:var(--acc)}\n"
".lg-in{align-items:end;gap:18px}\n"
".lg-in input{border:0;border-bottom:1px solid currentColor;border-radius:0;padding:0 2px}\n"
".lg-in button,.lg-q button{min-height:0;border:0;border-radius:0;background:none;padding:0;display:flex;flex-direction:column;align-items:center;gap:7px;font:500 12px \"Noto Sans KR\",sans-serif}\n"
".lg-in button::before,.lg-q button::before{content:\"\";width:26px;height:26px;border-radius:50%;background:var(--ink)}\n"
".lg-q{gap:16px 22px;margin-top:18px}\n"
".loc-row button{min-height:0;border:0;border-radius:0;background:none;color:inherit;padding:0;display:flex;flex-direction:column;align-items:center;gap:7px;font:600 13px \"Noto Sans KR\",sans-serif}\n"
".loc-row button::before{content:\"\";width:40px;height:40px;border-radius:50%;background:var(--acc)}\n"
"@media(max-width:600px){.loc-row button{grid-column:auto;justify-self:start}}\n"
"</style>\n"
"<style>\n"
"/* 시계 작게, 조이스틱 글자, 패널 여백 (람스: 넓은 여백, 가는 구분선, 작은 이름표) */\n"
".clock{font-size:clamp(44px,5.6vw,64px)}\n"
".joy{left:76px;bottom:calc(100% + 34px)}\n"
".joy .pl{position:absolute;font-size:11px;line-height:1;white-space:nowrap;opacity:.7;pointer-events:none}\n"
".joy .pl.t{bottom:calc(100% + 14px);left:50%;transform:translateX(-50%)}.joy .pl.b{top:calc(100% + 14px);left:50%;transform:translateX(-50%)}\n"
".joy .pl.l{right:calc(100% + 14px);top:50%;transform:translateY(-50%)}.joy .pl.r{left:calc(100% + 14px);top:50%;transform:translateY(-50%)}\n"
".pn-in{max-width:620px;padding:0 28px 88px}\n"
".pn-head{padding:28px 0 22px;margin-bottom:8px}\n"
".pn-head h2{font:600 24px/1.25 \"Noto Sans KR\",sans-serif}\n"
".pn-lead{font-size:14px;line-height:1.75;opacity:.7;margin-bottom:8px}\n"
".pn-h{font-size:12px;font-weight:500;opacity:.6;margin:44px 0 0;padding-top:18px;border-top:1px solid color-mix(in srgb,var(--ink) 16%,transparent)}\n"
".tn-chips,.cities{gap:26px 12px;margin-top:22px}\n"
".tn-sw{gap:22px;margin-top:22px}\n"
".tn-rgb{gap:18px 16px;margin-top:22px}\n"
".tn-pick{margin-top:22px;gap:16px}\n"
".tn-bri{margin-top:0}.tn-bri input{margin-top:18px}\n"
".tn-act{gap:40px;margin-top:52px;padding-top:24px;border-top:1px solid color-mix(in srgb,var(--ink) 16%,transparent)}\n"
".tn-msg{margin-top:20px}\n"
".lg-term{margin-top:28px;padding:18px 20px}\n"
".lg-in{margin-top:26px;gap:24px}\n"
".lg-q{gap:24px 30px;margin-top:34px;padding-top:24px;border-top:1px solid color-mix(in srgb,var(--ink) 16%,transparent)}\n"
".loc-row{gap:28px 20px;margin-top:24px}\n"
".loc-row button{margin-top:8px}\n"
"@media(max-width:600px){.clock{font-size:46px}.joy{left:40px;width:72px;height:72px;bottom:calc(100% + 30px)}.joy .pl.l,.joy .pl.r{writing-mode:vertical-rl}.joy .pl.l{right:calc(100% + 10px)}.joy .pl.r{left:calc(100% + 10px)}.joy .pl.t{bottom:calc(100% + 10px)}.joy .pl.b{top:calc(100% + 10px)}\n"
" .pn-in{padding:0 22px 72px}.pn-h{margin-top:36px}\n"
" .readout{text-align:right;padding-right:24px}}\n"
".tn-chips button.on::after,.cities button.on::after{background:radial-gradient(circle,var(--acc) 0 30%,var(--bg) 32% 46%,var(--ink) 48%)}\n"
"</style>\n"
"<style>\n"
"/* 아래 표시부 축소 */\n"
".dock{padding-bottom:10px}\n"
".readout{margin-bottom:8px}\n"
".clock{font-size:clamp(36px,4.2vw,48px)!important}\n"
".sub{margin-top:5px;font-size:11.5px}\n"
".tuner{height:60px}\n"
".needle{top:-4px;bottom:14px}\n"
".joy{left:64px;width:76px;height:76px;bottom:calc(100% + 26px)}\n"
".joy .puck{width:18px;height:18px;margin:-9px 0 0 -9px}\n"
".joy .ring{inset:-6px;width:calc(100% + 12px);height:calc(100% + 12px)}\n"
".joy .pl{font-size:10px}\n"
".joy .pl.t{bottom:calc(100% + 10px)}.joy .pl.b{top:calc(100% + 10px)}.joy .pl.l{right:calc(100% + 10px)}.joy .pl.r{left:calc(100% + 10px)}\n"
".dock .note{margin-top:2px;font-size:10.5px}\n"
"@media(max-width:600px){.clock{font-size:36px!important}.tuner{height:56px}.joy{left:36px;width:60px;height:60px;bottom:calc(100% + 22px)}.joy .puck{width:16px;height:16px;margin:-8px 0 0 -8px}\n"
" .joy .pl.l{right:calc(100% + 8px)}.joy .pl.r{left:calc(100% + 8px)}.joy .pl.t{bottom:calc(100% + 8px)}.joy .pl.b{top:calc(100% + 8px)}.readout{padding-right:20px}}\n"
"</style>\n"
"<style>\n"
"/* 조이스틱 둘레: 글자 대신 음악 재생 기호(되감기/빨리 감기)와 +/- */\n"
".joy .pl{display:block;line-height:0;opacity:.7;writing-mode:horizontal-tb!important;letter-spacing:0!important}\n"
".joy .pl svg{display:block;fill:currentColor}\n"
".joy .pl.l svg,.joy .pl.r svg{width:15px;height:9px}\n"
".joy .pl.t svg,.joy .pl.b svg{width:10px;height:10px}\n"
"</style>\n"
"<style>\n"
"/* 위쪽 버튼: 글자를 원 안에 */\n"
".locbtn{width:44px!important;height:44px!important;border-radius:50%!important;display:grid!important;place-items:center;gap:0!important;font:500 12px \"Noto Sans KR\",sans-serif!important;\n"
" background:color-mix(in srgb,currentColor 10%,transparent);box-shadow:inset 0 0 0 1px color-mix(in srgb,currentColor 30%,transparent);-webkit-backdrop-filter:blur(8px);backdrop-filter:blur(8px)}\n"
".locbtn::after{display:none!important}\n"
"@media(max-width:600px){.top .locbtn{width:42px!important;height:42px!important;font-size:11.5px!important}}\n"
"/* 색 화면 시간대: 부제 없이 한 줄, 낮게 */\n"
".tn-lower>.tn-chips{display:flex!important;justify-content:space-between;gap:0!important;margin:28px 0 0!important;padding:0}\n"
".tn-chips button{flex:1;display:block!important;padding:6px 0 8px!important;border:0;background:none;color:inherit;font:400 12px \"Noto Sans KR\",sans-serif!important;opacity:.5;position:relative;white-space:nowrap;cursor:pointer}\n"
".tn-chips button::after{content:\"\"!important;position:absolute;left:50%;bottom:-6px;width:6px!important;height:6px!important;margin-left:-3px;border-radius:50%;background:transparent!important}\n"
".tn-chips button.on{opacity:1;font-weight:600!important}\n"
".tn-chips button.on::after{background:var(--acc)!important}\n"
".tn-lower>.pn-h{margin-top:30px}\n"
"/* 어두운 밤 색도 보이게 원판과 위아래 호에 옅은 외곽선 */\n"
".tn-orb .arcol{fill:none;stroke:color-mix(in srgb,currentColor 28%,transparent);stroke-width:16;stroke-linecap:butt;opacity:0;transition:opacity .29s ease}\n"
"#tune.arrived .tn-orb .arcol{opacity:var(--night,0)}   /* 외곽선은 밤 화면일 때만 */\n"
".tn-orb .discol{fill:none;stroke:color-mix(in srgb,currentColor 28%,transparent);stroke-width:1;opacity:0;transition:opacity .29s ease}\n"
"#tune.arrived .tn-orb .discol{opacity:var(--night,0)}\n"
"@media(max-width:600px){.tn-chips button{font-size:11px!important}}\n"
"</style>\n"
"<style>\n"
"/* 반투명 원(위쪽 버튼, 닫기, 조이스틱)은 회색 대신 아이보리. 밤에는 옅게 */\n"
".locbtn,.joy{background:rgba(250,244,230,var(--ivA,.72))!important;box-shadow:none!important;color:var(--ink)}\n"
".joy{bottom:calc(100% + 5px)!important}   /* 조이스틱 중심을 시계+날짜 묶음 가운데에 맞춤 */\n"
".joy .puck{width:28px!important;height:28px!important;margin:-14px 0 0 -14px!important}\n"
"@media(max-width:600px){.joy{bottom:calc(100% + 6px)!important}.joy .puck{width:24px!important;height:24px!important;margin:-12px 0 0 -12px!important}}\n"
"</style>\n"
"<style>\n"
"/* 시간대를 바꾸면 점 하나가 미끄러져 가고, 원판과 호, 슬라이더도 부드럽게 바뀜 */\n"
".tn-lower>.tn-chips{position:relative}\n"
".tn-chips button::after,.tn-chips button.on::after{display:none!important}\n"
".tn-ind{position:absolute;left:0;bottom:-6px;width:6px;height:6px;border-radius:50%;background:var(--acc);transition:transform .36s cubic-bezier(.32,.72,0,1);pointer-events:none}\n"
".tn-chips button{transition:opacity .23s ease}\n"
".tn-orb .disc{transition:fill .39s ease}\n"
"#tune .tn-orb .arc{transition:stroke .39s ease,opacity .29s ease!important}\n"
".tn-orb .lv{transition:opacity .2s ease}\n"
".hk{transition:left .29s cubic-bezier(.32,.72,0,1)}\n"
".hs.drag .hk{transition:none}\n"
"</style>\n"
"<script>\n"
"{\n"
"const $=id=>document.getElementById(id);\n"
"const RAD=Math.PI/180,DEG=180/Math.PI,OB=23.4397*RAD;\n"
"const w360=x=>((x%360)+360)%360;\n"
"function sky(epoch,lat,lon){\n"
"  const d=(epoch-946728000)/86400,lr=lat*RAD;\n"
"  const th=w360(280.16+360.9856235*d+lon)*RAD;\n"
"  const altOf=(ra,dec)=>Math.asin(Math.sin(lr)*Math.sin(dec)+Math.cos(lr)*Math.cos(dec)*Math.cos(th-ra))*DEG;\n"
"  const azOf=(ra,dec)=>{const H=th-ra;return Math.atan2(Math.sin(H),Math.cos(H)*Math.sin(lr)-Math.tan(dec)*Math.cos(lr))*DEG};  // 남쪽 기준, 서쪽이 +\n"
"  const M=w360(357.5291+0.98560028*d)*RAD,C=(1.9148*Math.sin(M)+0.02*Math.sin(2*M)+0.0003*Math.sin(3*M))*RAD;\n"
"  const Ls=M+C+102.9372*RAD+Math.PI,sDec=Math.asin(Math.sin(OB)*Math.sin(Ls)),sRa=Math.atan2(Math.sin(Ls)*Math.cos(OB),Math.cos(Ls));\n"
"  const L=w360(218.316+13.176396*d)*RAD,Mm=w360(134.963+13.064993*d)*RAD,F=w360(93.272+13.229350*d)*RAD;\n"
"  const l=L+6.289*RAD*Math.sin(Mm),b=5.128*RAD*Math.sin(F);\n"
"  const mRa=Math.atan2(Math.sin(l)*Math.cos(OB)-Math.tan(b)*Math.sin(OB),Math.cos(l)),mDec=Math.asin(Math.sin(b)*Math.cos(OB)+Math.cos(b)*Math.sin(OB)*Math.sin(l));\n"
"  const ma=altOf(mRa,mDec);\n"
"  return{sunAz:azOf(sRa,sDec),moonAz:azOf(mRa,mDec),sunAlt:altOf(sRa,sDec),sunMax:90-Math.abs(lat-sDec*DEG),sunDec:sDec*DEG,moonDec:mDec*DEG,moonAlt:ma-0.95*Math.cos(ma*RAD),moonMax:90-Math.abs(lat-mDec*DEG),lit:(1-Math.cos(Math.acos(Math.cos(b)*Math.cos(l-Ls))))/2};\n"
"}\n"
"function satur(c,f){const[r,g,b]=c.map(v=>v/255),mx=Math.max(r,g,b),mn=Math.min(r,g,b),L=(mx+mn)/2;\n"
"  return c.map(v=>(L+(v/255-L)*f)*255)}\n"
"const clamp=(x,a,b)=>Math.min(b,Math.max(a,x)),c01=x=>clamp(x,0,1);\n"
"const sm01=x=>{x=c01(x);return x*x*(3-2*x)};\n"
"const smooth=(a,b,x)=>sm01((x-a)/(b-a));\n"
"const mix=(a,b,t)=>a.map((v,i)=>v+(b[i]-v)*t);\n"
"const css=c=>`rgb(${c.map(Math.round).join(',')})`;\n"
"const pad2=n=>String(n).padStart(2,'0');\n"
"// 펌웨어와 같은 하늘 팔레트\n"
"const KEYS=[[20,[111,164,255],[91,229,235]],[8,[49,20,0],[255,82,0]],[-2,[70,40,25],[255,90,30]],[-9,[2,4,8],[0,0,2]],[-15,[2,1,1],[5,4,6]]];   // 색 고르기에서 정한 색\n"
"function mood(a){\n"
"  if(a>=KEYS[0][0])return[KEYS[0][1],KEYS[0][2]];\n"
"  for(let i=0;i<KEYS.length-1;i++){const A=KEYS[i],B=KEYS[i+1];if(a<=A[0]&&a>B[0]){const t=sm01((A[0]-a)/(A[0]-B[0]));return[mix(A[1],B[1],t),mix(A[2],B[2],t)]}}\n"
"  const z=KEYS[KEYS.length-1];return[z[1],z[2]];\n"
"}\n"
"// 링 LED 색 (펌웨어 computeLights와 같은 식)\n"
"function ring(s,bri){\n"
"  const B=bri/255,a=s.sunAlt,k=smooth(-1,-9,a),t=sm01(a/25);\n"
"  const sun=[255,90+140*t,20+180*t];const sI=a>0?1:.25+.75*sm01((a+6)/6);\n"
"  if(a<=0){const w=sm01((a+3)/3);sun[1]=60+(sun[1]-60)*w;sun[2]=10+(sun[2]-10)*w}\n"
"  const u=1,moon=mix([60,80,255],[200,210,255],u),mI=6/70+(40/70-6/70)*u;\n"
"  return sun.map((v,i)=>(v*sI*(1-k)+moon[i]*mI*k)*B);\n"
"}\n"
"const PAPER=[239,235,227],NIGHT=[12,12,13],INK=[18,18,18],CHALK=[236,232,224],SUNC=[228,82,40],MOONC=[242,240,234];\n"
"const CITIES=[[\"서울\",37.5665,126.978,9],[\"부산\",35.1796,129.0756,9],[\"제주\",33.4996,126.5312,9],[\"도쿄\",35.6762,139.6503,9],[\"런던\",51.5074,-0.1278,0],[\"뉴욕\",40.7128,-74.006,-5],[\"시드니\",-33.8688,151.2093,11],[\"레이캬비크\",64.1466,-21.9426,0]];\n"
"let st={lat:37.5665,lon:126.978,tz:540,city:\"서울\",bri:70};\n"
"try{const s=JSON.parse(localStorage.getItem('smlamp')||'null');if(s)st=Object.assign(st,s)}catch(e){}\n"
"st.bri=255;   // 시작할 때 밝기는 항상 최대\n"
"const save=()=>{try{localStorage.setItem('smlamp',JSON.stringify(st))}catch(e){}};\n"
"let puckK=0,lapDone=-1e9,briDir=0,dPos=null,dK=null;\n"
"let shown=Date.now()/1000,live=true,rate=1,jx=0,jy=0,lastJoy=Date.now(),crossDay=null,rise=-1,set=-1;\n"
"function findCross(ep){\n"
"  const day=Math.floor((ep+st.tz*60)/86400);if(day===crossDay)return;crossDay=day;rise=set=-1;\n"
"  const start=day*86400-st.tz*60;let prev=sky(start,st.lat,st.lon).sunAlt;const H=-0.833;\n"
"  for(let m=5;m<=1440;m+=5){const a=sky(start+m*60,st.lat,st.lon).sunAlt;\n"
"    if(prev<H&&a>=H&&rise<0)rise=m-5+5*(H-prev)/(a-prev);\n"
"    if(prev>=H&&a<H&&set<0)set=m-5+5*(prev-H)/(prev-a);prev=a}\n"
"}\n"
"const hm=m=>m<0?\"--:--\":pad2(Math.floor(m/60)%24)+\":\"+pad2(Math.round(m)%60);\n"
"const hgt=(alt,mx,dec)=>alt>=0?c01(alt/Math.max(mx,5)):c01(-alt/Math.max(90-Math.abs(st.lat+dec),5));\n"
"function goLive(){live=true;rate=1;shown=Date.now()/1000}\n"
"// ---------- 전등 연결 ----------\n"
"// 전등(ESP32)이 이 페이지를 보여줄 때(http://전등주소) 웹소켓으로 연결해 전등과 같은 상태를 보여 주고,\n"
"// 조이스틱 값을 전등으로 보냄. claude.ai처럼 https로 열면 연결하지 않고 브라우저 시뮬레이션으로 동작.\n"
"let lampPx=0,lampPy=0,wsock=null,netOk=false,netLast=0,netOff=0,netRx=0,joySent=0,joyZero=0;\n"
"const linked=()=>netOk&&performance.now()-netLast<2500;\n"
"function netSend(o){try{if(wsock&&wsock.readyState===1)wsock.send(JSON.stringify(o))}catch(_){}}\n"
"let timeChecked=false;\n"
"function netConnect(){\n"
"  if(location.protocol!=='http:'||!location.hostname)return;\n"
"  timeChecked=false;\n"
"  try{wsock=new WebSocket(`ws://${location.hostname}:81/`)}catch(_){return}\n"
"  wsock.onmessage=e=>{let m;try{m=JSON.parse(e.data)}catch(_){return}\n"
"    // 처음 받은 상태에서 전등 시계가 휴대폰보다 30초 넘게 다르면 휴대폰 시각으로 맞춤 (와이파이 없는 곳에서도 시각 유지)\n"
"    if(!timeChecked&&m.t!==undefined){timeChecked=true;if(m.ctl==='live'&&Math.abs(+m.t-Date.now()/1000)>30){const d=new Date(Date.now()+(+m.tz||0)*60000),z=n=>String(n).padStart(2,'0');netSend({cmd:\"cli\",line:`T${d.getUTCFullYear()}-${z(d.getUTCMonth()+1)}-${z(d.getUTCDate())} ${z(d.getUTCHours())}:${z(d.getUTCMinutes())}:${z(d.getUTCSeconds())}`})}}\n"
"    if(m.pal){tnPal=m.pal.map(sc=>sc.map(c=>c.slice()));tnRender();return}\n"
"    if(m.log!==undefined){lgAdd(String(m.log));return}\n"
"    const wasLive=live;netOk=true;netLast=netRx=performance.now();\n"
"    live=m.ctl==='live';rate=Math.max(1,+m.rate||1);st.bri=+m.bri;shown=+m.t;netOff=+m.off||0;\n"
"    if(st.lat!==m.lat||st.lon!==m.lon||st.tz!==m.tz){st.lat=+m.lat;st.lon=+m.lon;st.tz=+m.tz;crossDay=null}\n"
"    if(m.city)st.city=String(m.city);\n"
"    lampPx=+m.px||0;lampPy=+m.py||0;   // 제품 조이스틱 움직임\n"
"    if(!wasLive&&live)lapDone=performance.now();\n"
"    $(\"note\").textContent=\"전등과 연결됐어요 (\"+location.hostname+\")\"};\n"
"  wsock.onclose=()=>{netOk=false;$(\"note\").textContent=\"전등 연결이 끊겨 다시 연결하는 중이에요.\";setTimeout(netConnect,2000)};\n"
"  wsock.onerror=()=>{try{wsock.close()}catch(_){}};\n"
"}\n"
"const offNow=()=>linked()?netOff+(live?0:(rate-1)*(performance.now()-netRx)/1000):shown-Date.now()/1000;\n"
"function frame(dt){\n"
" if(linked()){\n"
"  // 연결됨: 계산은 전등이 하고, 조이스틱 값만 초당 20번 보냄\n"
"  const now=performance.now();\n"
"  if((Math.abs(jx)>.05||Math.abs(jy)>.05)&&now-joySent>50){netSend({cmd:\"joy\",x:+jx.toFixed(3),y:+jy.toFixed(3)});joySent=now;joyZero=3}\n"
"  else if(Math.abs(jx)<=.05&&Math.abs(jy)<=.05&&joyZero>0&&now-joySent>50){netSend({cmd:\"joy\",x:0,y:0});joySent=now;joyZero--}\n"
"  // 화면을 안 만지는 동안엔 제품 조이스틱의 움직임을 화면 조이스틱에 그대로 보여 줌\n"
"  const useLamp=!drag&&Math.abs(jx)<=.05&&Math.abs(jy)<=.05;\n"
"  if(useLamp)movePuck(lampPx,lampPy);\n"
"  const vx=useLamp?lampPx:jx,vy=useLamp?lampPy:jy;\n"
"  briDir=Math.abs(vy)>Math.abs(vx)&&Math.abs(vy)>.12?Math.sign(vy):0;\n"
"  shown+=(live?1:rate)*dt;\n"
" } else {\n"
"  // 조이스틱 → 배속/밝기 (한 축만)\n"
"  let ax=jx,ay=jy;if(Math.abs(ax)>=Math.abs(ay))ay=0;else ax=0;\n"
"  // 좌우 = 속도 조절: 오른쪽을 누르면 바로 ×8부터 시작해 점점 빨라지고, 왼쪽은 점점 느려짐. 손 떼도 그 속도 유지\n"
"  if(Math.abs(ax)>0.12){const m=(Math.abs(ax)-0.12)/0.88;if(ax>0&&rate<8)rate=8;rate=clamp(rate*Math.pow(2,Math.sign(ax)*3*m*dt),1,1440);if(rate>1.001)live=false;lastJoy=Date.now()}\n"
"  // 위아래 = 밝기 (위 밝게, 아래 어둡게)\n"
"  if(Math.abs(ay)>0.12){st.bri=clamp(st.bri+Math.sign(ay)*(Math.abs(ay)-0.12)/0.88*150*dt,10,255);lastJoy=Date.now();save()}\n"
"  briDir=Math.abs(ay)>0.12?Math.sign(ay):0;\n"
"  // 한 바퀴(24시간) 돌아 다시 지금 시각이 되면 가속 끝 → LIVE\n"
"  if(!live&&shown-Date.now()/1000>=86400){goLive();lapDone=performance.now()}\n"
"  // 속도를 ×1까지 늦추면 지금 시각으로\n"
"  if(!live&&rate<=1.001){goLive();lapDone=performance.now()}\n"
"  if(live)shown=Date.now()/1000;else shown+=rate*dt;\n"
" }\n"
"  const s=sky(shown,st.lat,st.lon);findCross(shown);\n"
"  // 해 위치와 달 위치를 박명 동안 서서히 섞음 → 끊김 없이 해가 지고 달로 넘어감\n"
"  const k=smooth(-1,-9,s.sunAlt);\n"
"  // 높이: 지평선 위면 고도/최고고도, 아래면 |고도|/가장 낮은 고도 → 지평선 아래로 내려갈수록 위로 올라가는 것으로 표현 (전등과 같은 식)\n"
"  const sp=hgt(s.sunAlt,s.sunMax,s.sunDec);\n"
"  const a=dPos===null?1:1-Math.exp(-dt/0.35);if(dPos===null){dPos=0;dK=0}\n"
"  dPos+=(sp*100-dPos)*a;   // 원 높이는 해 기준 (일출·일몰에 0, 낮 최고점·밤 가장 깊은 때 100%)\n"
"  dK+=(k-dK)*a;\n"
"  render(s,dPos,dK,mood(s.sunAlt));\n"
"}\n"
"let isNight=false;\n"
"// 시작 애니메이션: 빈 화면 → 원이 서서히 떠오름 → 'SOLA and LUNA' → UI가 밀려 들어옴\n"
"const T0=performance.now(), REDUCED=false;   // 기기의 동작 줄이기 설정과 상관없이 시작 화면을 보여 줌\n"
"const T_REVEAL=REDUCED?0:4300; let revealed=false;\n"
"const ease=x=>{x=c01(x);return x*x*(3-2*x)};\n"
"const easeOut=x=>1-Math.pow(1-c01(x),3);   // 빠르게 출발, 부드럽게 멈춤\n"
"function swapWords(k){\n"
"  const n=isNight?k>.45:k>.55; if(n===isNight)return; isNight=n;\n"
"  document.querySelectorAll(n?'.word.sun':'.word.moon').forEach(out=>{out.querySelectorAll('p').forEach(p=>p.style.transitionDelay=\"0s\");out.classList.add('hide')});\n"
"  document.querySelectorAll(n?'.word.moon':'.word.sun').forEach(inn=>{inn.querySelectorAll('p').forEach(p=>p.style.transitionDelay=\".7s\");inn.classList.remove('hide')});\n"
"}\n"
"function render(s,pos,k,md){\n"
"  const t=performance.now()-T0, appear=REDUCED?1:ease((t-200)/1800), riseE=REDUCED?1:easeOut((t-200)/1900), ri=REDUCED?1:ease((t-T_REVEAL)/1500), move=REDUCED?1:easeOut((t-T_REVEAL)/1700);\n"
"  if(!revealed&&t>=T_REVEAL){revealed=true;document.body.classList.remove('intro');\n"
"    isNight=k>.5;document.querySelectorAll(isNight?'.word.moon':'.word.sun').forEach(w=>{w.querySelectorAll('p').forEach(p=>p.style.transitionDelay=\".15s\");w.classList.remove('hide')})}\n"
"  k=k*ri;   // 시작할 땐 흰 공간 + 주황 원, 들어오면서 실제 낮/밤으로\n"
"  const bg=mix(PAPER,NIGHT,k),fg=mix(INK,CHALK,k),R=document.documentElement.style;\n"
"  R.setProperty('--bg',css(bg));R.setProperty('--ink',css(fg));R.setProperty('--night',c01((k-.4)/.3).toFixed(3));R.setProperty('--ivA',(.72-.58*k).toFixed(3));R.setProperty('--ivB',(.7-.45*k).toFixed(3));\n"
"  {const a=css(mix([228,82,42],[242,240,234],k));if(a!==accNow){accNow=a;R.setProperty('--acc',a)}}   // 조작 강조색: 낮엔 해 주황, 달 뜨는 밤엔 흰색\n"
"  $(\"grain\").style.opacity=(.35*(1-k)).toFixed(2);if(revealed)swapWords(k);\n"
"  // 화면의 원 색은 조명과 별개: 해 = 붉은 주황, 달 = 흰색\n"
"  const bb=(st.bri-10)/245;\n"
"  // 원 하나 = 전등 원판과 같은 높이\n"
"  const orb=$(\"orb\");const span=innerWidth<=600?38:44,base=60;   // 원은 지평선(60%)에서 위로\n"
"  orb.style.top=(50+(1-riseE)*4+((base-pos/100*span)-50)*move)+\"%\";   // 처음엔 가운데, 들어오면서 실제 높이로\n"
"  const col=mix(satur(SUNC,.68+.32*bb),mix([214,212,206],MOONC,bb),k);   // 밝기 → 채도/흰빛 살짝\n"
"  orb.style.background=css(col);\n"
"  {const ov=$(\"wover\"),o=orb.getBoundingClientRect(),w=ov.getBoundingClientRect();\n"
"   ov.style.clipPath=`circle(${o.width/2}px at ${o.left+o.width/2-w.left}px ${o.top+o.height/2-w.top}px)`;\n"
"   ov.style.color=k<.5?\"#fff\":\"#111\"}\n"
"  orb.style.opacity=((.74+.14*bb+k*(.08+.04*bb))*appear).toFixed(3);\n"
"  orb.style.boxShadow=k>.3?`0 0 ${30+50*bb}px ${Math.round(2+6*bb)}px rgba(${col.map(Math.round).join(',')},${(.3*(k-.3)/.7*(.4+.6*bb)).toFixed(2)})`:\"none\";\n"
"  const d=new Date((shown+st.tz*60)*1000);\n"
"  {const hh=pad2(d.getUTCHours()),mm=pad2(d.getUTCMinutes()),key=hh+mm;\n"
"   if(clockKey!==key){clockKey=key;$(\"clock\").innerHTML=(hh[0]===\"0\"?\"<em>0</em>\"+hh[1]:hh)+\":\"+mm}\n"
"   const sub=(d.getUTCMonth()+1)+\"월 \"+d.getUTCDate()+\"일 \"+st.city;if($(\"sub\").textContent!==sub)$(\"sub\").textContent=sub}\n"
"  drawRuler(((shown+st.tz*60)%86400+86400)%86400,fg);\n"
"  {const b=Math.round(c01((st.bri-10)/245)*100);if(b!==briShown){briShown=b;$(\"briRing\").style.strokeDasharray=b+\" 100\";$(\"pad\").setAttribute('aria-valuetext',\"밝기 \"+b+\"%\")}}\n"
"  $(\"city\").textContent=st.city;\n"
"}\n"
"let t0=performance.now();\n"
"function loop(t){requestAnimationFrame(loop);const dt=Math.min(.1,Math.max(0,(t-t0)/1000));t0=t;try{frame(dt)}catch(err){console.error(err)}}\n"
"requestAnimationFrame(loop);\n"
"// ---------- 튜너: 하루 눈금 ----------\n"
"let clockKey=\"\",briShown=-1,accNow=\"\";\n"
"const rul=$(\"ruler\"),rctx=rul.getContext('2d');\n"
"function drawRuler(tday,fg){\n"
"  const dpr=Math.min(2,devicePixelRatio||1),W=rul.clientWidth,H=rul.clientHeight;\n"
"  if(rul.width!==Math.round(W*dpr)||rul.height!==Math.round(H*dpr)){rul.width=Math.round(W*dpr);rul.height=Math.round(H*dpr)}\n"
"  const c=rctx;c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,W,H);\n"
"  const pxh=W/(W<=600?5:10),cx=W/2,base=H-20;   // 휴대폰은 화면에 5시간, 넓은 화면은 10시간\n"
"  c.fillStyle=`rgb(${fg.map(Math.round).join(',')})`;c.font='10px \"Noto Sans KR\",sans-serif';c.textAlign='center';\n"
"  const sunUp=m=>rise>=0&&set>=0?(rise<set?(m>=rise&&m<set):(m>=rise||m<set)):true;   // 해 떠 있는 시간 눈금은 진하게\n"
"  const m0=Math.floor((tday/60-(cx/pxh)*60)/5)*5,m1=tday/60+(cx/pxh)*60;\n"
"  for(let m=m0;m<=m1;m+=5){const x=cx+(m*60-tday)/3600*pxh,mm=((m%1440)+1440)%1440,hr=mm%60===0,half=mm%30===0;\n"
"    const h=hr?18:half?11:6;c.globalAlpha=sunUp(mm)?.85:.3;c.fillRect(Math.round(x),base-h,1,h);\n"
"    if(hr){c.globalAlpha=.6;c.fillText(pad2(mm/60),x,base+13)}}\n"
"  c.globalAlpha=.85;c.fillRect(0,base,W,1);\n"
"  if(!live){const f=c01(offNow()/86400);c.globalAlpha=1;c.fillStyle=accNow||'#e4522a';c.fillRect(0,H-3,W*f,2)}   // 하루 중 앞당긴 만큼\n"
"  c.globalAlpha=1}\n"
"// 눈금 끌기 = 조이스틱 (좌우 속도, 위아래 밝기). 손을 떼면 0으로\n"
"let drag=false,dx0=0,dy0=0;\n"
"const setJoy=(x,y)=>{jx=clamp(x,-1,1);jy=clamp(y,-1,1);if(typeof movePuck===\"function\")movePuck(jx,jy)};\n"
"rul.addEventListener('pointerdown',e=>{drag=true;dx0=e.clientX;dy0=e.clientY;try{rul.setPointerCapture(e.pointerId)}catch(_){}});\n"
"rul.addEventListener('pointermove',e=>{if(!drag)return;const R=Math.min(160,rul.clientWidth*.3);setJoy((e.clientX-dx0)/R,-(e.clientY-dy0)/(R*.6))});\n"
"const end=()=>{drag=false;setJoy(0,0)};\n"
"rul.addEventListener('pointerup',end);rul.addEventListener('pointercancel',end);rul.addEventListener('lostpointercapture',()=>{if(drag)end()});\n"
"window.addEventListener('pointerup',()=>{if(drag)end()});window.addEventListener('blur',()=>{if(drag)end();for(const k in keys)delete keys[k]});\n"
"const keys={};\n"
"const keyJoy=()=>setJoy((keys.ArrowRight?0.8:0)-(keys.ArrowLeft?0.8:0),(keys.ArrowUp?0.8:0)-(keys.ArrowDown?0.8:0));\n"
"rul.addEventListener('keydown',e=>{if(e.key.startsWith('Arrow')){keys[e.key]=1;e.preventDefault();keyJoy()}});\n"
"rul.addEventListener('keyup',e=>{delete keys[e.key];keyJoy()});\n"
"// 평면 조이스틱 (눈금 끌기와 같은 값)\n"
"const padEl=$(\"pad\"),puck=$(\"puck\");\n"
"function movePuck(x,y){const r=padEl.clientWidth*0.32;puck.style.transform=`translate(${x*r}px,${-y*r}px)`}\n"
"let pdrag=false;\n"
"function padEv(e){const b=padEl.getBoundingClientRect(),r=b.width*0.32;let x=(e.clientX-b.left-b.width/2)/r,y=-(e.clientY-b.top-b.height/2)/r;const L=Math.hypot(x,y);if(L>1){x/=L;y/=L}setJoy(x,y)}\n"
"padEl.addEventListener('pointerdown',e=>{pdrag=true;drag=true;try{padEl.setPointerCapture(e.pointerId)}catch(_){}puck.classList.add('drag');padEv(e)});\n"
"padEl.addEventListener('pointermove',e=>{if(pdrag)padEv(e)});\n"
"const pend=()=>{pdrag=false;drag=false;puck.classList.remove('drag');setJoy(0,0)};\n"
"padEl.addEventListener('pointerup',pend);padEl.addEventListener('pointercancel',pend);padEl.addEventListener('lostpointercapture',()=>{if(pdrag)pend()});\n"
"window.addEventListener('pointerup',()=>{if(pdrag)pend()});\n"
"padEl.addEventListener('keydown',e=>{if(e.key.startsWith('Arrow')){keys[e.key]=1;e.preventDefault();keyJoy()}});\n"
"padEl.addEventListener('keyup',e=>{delete keys[e.key];keyJoy()});\n"
"// 위치\n"
"const locp=$(\"locp\");\n"
"function closeAll(){[tune,logp,locp].forEach(x=>{if(x.classList.contains('open')){if(x===tune)tnTeardown();else x.classList.remove('open')}})}\n"
"function cityRender(){document.querySelectorAll('#cities button').forEach(b=>b.classList.toggle('on',CITIES[+b.dataset.i][0]===st.city))}\n"
"function openLoc(){closeAll();locp.classList.add('open');$(\"iLat\").value=st.lat;$(\"iLon\").value=st.lon;$(\"iTz\").value=st.tz/60;cityRender();setTimeout(()=>$(\"locClose\").focus({preventScroll:true}),430)}\n"
"function closeLoc(){locp.classList.remove('open');$(\"locbtn\").focus({preventScroll:true})}\n"
"$(\"cities\").innerHTML=CITIES.map((c,i)=>`<button data-i=\"${i}\">${c[0]}</button>`).join('');\n"
"$(\"cities\").addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;const c=CITIES[+b.dataset.i];setLoc(c[1],c[2],c[3],c[0])});\n"
"function setLoc(lat,lon,h,city){if(!isFinite(lat)||!isFinite(lon)||!isFinite(h))return;st.lat=clamp(lat,-89.9,89.9);st.lon=clamp(lon,-180,180);st.tz=Math.round(h*60);st.city=city;crossDay=null;save();netSend({cmd:\"loc\",lat:st.lat,lon:st.lon,tz:st.tz,city});closeLoc()}\n"
"$(\"locbtn\").addEventListener('click',openLoc);$(\"locClose\").addEventListener('click',closeLoc);\n"
"$(\"apply\").addEventListener('click',()=>setLoc(+$(\"iLat\").value,+$(\"iLon\").value,+$(\"iTz\").value,\"직접 입력\"));\n"
"// ---------- 시리얼 모니터 ----------\n"
"const logp=$(\"logp\"),lgTerm=$(\"lgTerm\");\n"
"function lgAdd(line){\n"
"  const atBottom=lgTerm.scrollHeight-lgTerm.scrollTop-lgTerm.clientHeight<40;\n"
"  const d=document.createElement('div'),t=document.createElement('span'),now=new Date();\n"
"  t.className='t';t.textContent=pad2(now.getHours())+\":\"+pad2(now.getMinutes())+\":\"+pad2(now.getSeconds());\n"
"  if(line.startsWith('> '))d.className='me';\n"
"  d.appendChild(t);d.appendChild(document.createTextNode(line));lgTerm.appendChild(d);\n"
"  while(lgTerm.childNodes.length>400)lgTerm.removeChild(lgTerm.firstChild);\n"
"  if(atBottom)lgTerm.scrollTop=lgTerm.scrollHeight;\n"
"}\n"
"function lgState(){$(\"lgState\").textContent=linked()?\"전등과 연결됐어요. 시리얼 모니터 내용이 실시간으로 보이고, 아래에서 명령도 보낼 수 있어요.\":\"전등과 연결되지 않았어요. 전등 와이파이에서 열면 전등의 시리얼 출력이 여기에 보여요.\"}\n"
"[['tune',()=>closeTune()],['logp',()=>closeLog()],['locp',()=>closeLoc()]].forEach(([id,fn])=>{const el=document.getElementById(id);el.addEventListener('click',e=>{if(e.target===el)fn()})});\n"
"function openLog(){closeAll();logp.classList.add('open');\n"
"  lgTerm.textContent=\"\";if(linked())netSend({cmd:\"log_get\"});else lgAdd(\"(전등과 연결되지 않음)\");lgState();setTimeout(()=>$(\"logClose\").focus({preventScroll:true}),430)}\n"
"function closeLog(){logp.classList.remove('open');$(\"logbtn\").focus({preventScroll:true})}\n"
"function lgSend(c){c=String(c).trim();if(!c)return;if(!linked()){lgAdd(\"(연결 안 됨) \"+c);return}netSend({cmd:\"cli\",line:c.replace(/\"/g,\"\")})}\n"
"$(\"logbtn\").addEventListener('click',openLog);$(\"logClose\").addEventListener('click',closeLog);\n"
"$(\"lgForm\").addEventListener('submit',e=>{e.preventDefault();lgSend($(\"lgCmd\").value);$(\"lgCmd\").value=\"\"});\n"
"document.querySelector('.lg-q').addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;if(b.dataset.x==='clear'){lgTerm.textContent=\"\";return}lgSend(b.dataset.c)});\n"
"setInterval(()=>{if(logp.classList.contains('open'))lgState()},1500);\n"
"\n"
"// ---------- 색 고르기 ----------\n"
"const TN_NAMES=[\"낮\",\"골든아워\",\"노을\",\"박명\",\"달밤\",\"그믐밤\"];\n"
"const TN_DEF=[[[255,237,204],[111,164,255],[91,229,235]],[[182,28,0],[49,20,0],[255,82,0]],[[255,54,12],[70,40,25],[255,90,30]],[[60,46,63],[2,4,8],[0,0,2]],[[111,107,115],[1,0,2],[5,0,9]],[[9,8,8],[2,1,1],[5,4,6]]];\n"
"let tnPal=TN_DEF.map(sc=>sc.map(c=>c.slice())),tnScene=0,tnGroup=0,tnT=null;\n"
"const tune=$(\"tune\"),hex2=c=>\"#\"+c.map(v=>(+v).toString(16).padStart(2,\"0\")).join(\"\");\n"
"$(\"tnScenes\").innerHTML=TN_NAMES.map((n,i)=>`<button data-i=\"${i}\">${n}</button>`).join('')+'<i class=\"tn-ind\" aria-hidden=\"true\"></i>';\n"
"function tnRender(){\n"
"  document.querySelectorAll('#tnScenes button').forEach(b=>b.classList.toggle('on',+b.dataset.i===tnScene));\n"
"  {const b=document.querySelector('#tnScenes button.on'),ind=document.querySelector('#tnScenes .tn-ind');if(b&&ind&&b.offsetWidth)ind.style.transform=`translateX(${b.offsetLeft+b.offsetWidth/2-3}px)`}   // 주황 점이 고른 시간대로 미끄러짐\n"
"  for(let g=0;g<3;g++){const c=tnPal[tnScene][g],col=`rgb(${c})`,el=$(\"tnC\"+g);if(g===0)el.style.fill=col;else el.style.stroke=col;$(\"tnT\"+g).textContent=c.join(\" \");$(\"tnG\"+g).classList.toggle('on',g===tnGroup)}\n"
"  const c=tnPal[tnScene][tnGroup];\n"
"  document.querySelectorAll('.hs').forEach(v=>{if(v.dataset.ch===\"bri\")return;const ch=+v.dataset.ch,val=c[ch],lo=c.slice(),hi=c.slice();lo[ch]=0;hi[ch]=255;\n"
"    v.querySelector('.hk').style.left=(val/255*100)+'%';v.querySelector('output').textContent=val;v.setAttribute('aria-valuenow',val);\n"
"    v.querySelector('.ht').style.setProperty('--trk',TRK[ch])});\n"
"  $(\"tnPick\").value=hex2(c);tnKnobRender();\n"
"  $(\"tnState\").textContent=linked()?\"전등과 연결됐어요. 고르는 색이 실제 조명에 바로 보여요.\":\"전등과 연결되지 않았어요. 전등 와이파이에서 열면 실제 조명에 바로 보여요.\";\n"
"}\n"
"function tnPreview(){netSend({cmd:\"preview\",scene:tnScene})}\n"
"// 메인 원 <-> 색 화면 원판 사이를 나는 원 (위치, 크기, 색을 함께 바꿈)\n"
"const RM=matchMedia('(prefers-reduced-motion:reduce)');let flyer=null;\n"
"function fly(from,to,c0,c1,o0,o1,ms,done){if(flyer){flyer.remove();flyer=null}\n"
"  if(!from.width||!to.width){done();return}\n"
"  const f=document.createElement('div');f.className='flyer';Object.assign(f.style,{left:from.left+'px',top:from.top+'px',width:from.width+'px',height:from.height+'px',background:c0,opacity:o0});\n"
"  document.body.appendChild(f);flyer=f;\n"
"  const a=f.animate([{transform:'translate(0,0) scale(1)',background:c0,opacity:o0},{transform:`translate(${to.left-from.left}px,${to.top-from.top}px) scale(${to.width/from.width})`,background:c1,opacity:o1}],{duration:ms,easing:'cubic-bezier(.4,0,.2,1)',fill:'forwards'});\n"
"  a.onfinish=()=>{done();requestAnimationFrame(()=>{f.remove();if(flyer===f)flyer=null})}}\n"
"const ringCol=()=>`rgb(${tnPal[tnScene][0]})`;\n"
"const tnSheet=tune.querySelector('.pn-in');\n"
"function openTune(){closeAll();tnRender();tnSheet.scrollTop=0;tune.classList.remove('arrived');tune.classList.add('open');\n"
"  const orb=$(\"orb\"),from=orb.getBoundingClientRect(),c0=getComputedStyle(orb).backgroundColor,o0=+getComputedStyle(orb).opacity||1;\n"
"  document.body.classList.add('tuning','orbaway');\n"
"  requestAnimationFrame(()=>{const r=$(\"tnC0\").getBoundingClientRect(),dy=new DOMMatrixReadOnly(getComputedStyle(tnSheet).transform).m42;   // 시트가 다 올라왔을 때의 원판 자리\n"
"    fly(from,{left:r.left,top:r.top-dy,width:r.width,height:r.height},c0,ringCol(),o0,1,560,()=>tune.classList.add('arrived'))});\n"
"  netSend({cmd:\"pal_get\"});tnPreview();setTimeout(()=>$(\"tuneClose\").focus({preventScroll:true}),600);\n"
"  clearInterval(tnT);tnT=setInterval(()=>{if(tune.classList.contains('open'))tnPreview()},20000)}\n"
"function tnTeardown(){clearInterval(tnT);netSend({cmd:\"preview_off\"});\n"
"  tnSheet.scrollTop=0;const from=$(\"tnC0\").getBoundingClientRect(),orb=$(\"orb\"),to=orb.getBoundingClientRect();\n"
"  tune.classList.remove('arrived','open');document.body.classList.remove('tuning');\n"
"  fly(from,to,ringCol(),orb.style.background||getComputedStyle(orb).backgroundColor,1,+orb.style.opacity||.84,520,()=>document.body.classList.remove('orbaway'))}\n"
"function closeTune(){tnTeardown();$(\"tunebtn\").focus({preventScroll:true})}\n"
"$(\"tunebtn\").addEventListener('click',openTune);$(\"tuneClose\").addEventListener('click',closeTune);\n"
"$(\"tnScenes\").addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;tnScene=+b.dataset.i;tnPreview();tnRender()});\n"
"[0,1,2].forEach(g=>{const el=$(\"tnG\"+g);el.addEventListener('click',()=>{tnGroup=g;tnRender()});el.addEventListener('keydown',e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();tnGroup=g;tnRender()}})});\n"
"let tnSend=null;\n"
"function tnSetRGB(r,g,b){const c=tnPal[tnScene][tnGroup];c[0]=r;c[1]=g;c[2]=b;tnRender();$(\"tnMsg\").textContent=\"\";\n"
"  clearTimeout(tnSend);tnSend=setTimeout(()=>netSend({cmd:\"pal_set\",scene:tnScene,g:tnGroup,r,gr:g,b}),40)}\n"
"// 가로 슬라이더: 끌거나 누른 곳이 값, 화살표 키로 1씩 (Shift는 10씩). 밝기도 같은 모양\n"
"const TRK=[\"linear-gradient(90deg,#2a1414,#ff2a2a)\",\"linear-gradient(90deg,#122416,#22c55e)\",\"linear-gradient(90deg,#121a2c,#2f6bff)\"];   // 빨강, 초록, 파랑 막대\n"
"function tnCh(ch,v){const c=tnPal[tnScene][tnGroup].slice();c[ch]=Math.round(clamp(v,0,255));tnSetRGB(c[0],c[1],c[2])}\n"
"function tnKnobRender(){const v=document.querySelector('.hs[data-ch=\"bri\"]'),b=c01((st.bri-10)/245);\n"
"  v.querySelector('.hk').style.left=(b*100)+'%';v.querySelector('output').textContent=Math.round(st.bri);v.setAttribute('aria-valuenow',Math.round(st.bri));\n"
"  v.querySelector('.ht').style.setProperty('--trk','linear-gradient(90deg,#1a1918,#fff6e4)')}\n"
"let tnBriT=null;function tnBriSet(v){v=Math.round(clamp(v,10,255));st.bri=v;save();tnKnobRender();clearTimeout(tnBriT);tnBriT=setTimeout(()=>netSend({cmd:\"bri_set\",v}),60)}\n"
"document.querySelectorAll('.hs').forEach(v=>{const bri=v.dataset.ch===\"bri\",ch=+v.dataset.ch,t=v.querySelector('.ht');let on=false;\n"
"  const setF=f=>{f=c01(f);if(bri)tnBriSet(10+f*245);else tnCh(ch,f*255)};\n"
"  const at=e=>{const b=t.getBoundingClientRect();setF((e.clientX-b.left)/b.width)};\n"
"  t.addEventListener('pointerdown',e=>{on=true;v.classList.add('drag');try{t.setPointerCapture(e.pointerId)}catch(_){}at(e)});\n"
"  t.addEventListener('pointermove',e=>{if(on)at(e)});\n"
"  ['pointerup','pointercancel','lostpointercapture'].forEach(k=>t.addEventListener(k,()=>{on=false;v.classList.remove('drag')}));\n"
"  v.addEventListener('keydown',e=>{const d=(e.shiftKey?10:1)*(e.key==='ArrowUp'||e.key==='ArrowRight'?1:e.key==='ArrowDown'||e.key==='ArrowLeft'?-1:0);if(!d)return;e.preventDefault();\n"
"    if(bri)tnBriSet(st.bri+d*2);else tnCh(ch,tnPal[tnScene][tnGroup][ch]+d)})});\n"
"$(\"tnPick\").addEventListener('input',e=>{const v=e.target.value;tnSetRGB(parseInt(v.slice(1,3),16),parseInt(v.slice(3,5),16),parseInt(v.slice(5,7),16))});\n"
"$(\"tnSave\").addEventListener('click',()=>{if(linked()){netSend({cmd:\"pal_save\"});$(\"tnMsg\").textContent=\"전등에 저장했어요. 껐다 켜도 이 색으로 켜져요.\"}else{$(\"tnMsg\").textContent=\"전등과 연결되어 있지 않아 저장하지 못했어요.\"}});\n"
"$(\"tnReset\").addEventListener('click',()=>{tnPal[tnScene]=TN_DEF[tnScene].map(c=>c.slice());netSend({cmd:\"pal_reset\",scene:tnScene});tnRender();$(\"tnMsg\").textContent=TN_NAMES[tnScene]+\" 색을 처음 값으로 되돌렸어요. 남기려면 저장을 눌러 주세요.\"});\n"
"document.addEventListener('keydown',e=>{if(e.key==='Escape'){if(locp.classList.contains('open'))closeLoc();if(tune.classList.contains('open'))closeTune();if(logp.classList.contains('open'))closeLog()}});\n"
"netConnect();\n"
"}\n"
"</script>\n"
"</body></html>\n";
