/*
 * csi_diag_COM8.ino  —  CSI 데이터 품질 & 안테나 배치 진단기 (COM8 보드)
 *
 * 목적 2가지:
 *   (1) "CSI 데이터가 진짜 제대로 나오는가?"를 숫자로 검증
 *   (2) "지금 안테나 배치가 좋은가?"를 점수로 판정 → 배치 튜닝
 *
 * 보는 법: Arduino IDE의 "Serial MONITOR"(115200)로 본다.  (Plotter 아님!)
 *          1초마다 [DIAG] 한 줄로 핵심 지표 + PASS/WARN 판정이 뜬다.
 *
 * 같이 쓰면 좋음:
 *   - csi_tx_COM7.ino  : COM7에 올려서 50Hz로 패킷 송출 (재료 공급)
 *   - csi_rx_COM8.ino  : 라이브 그래프(Plotter)로 미세 조정할 때
 *   이 스케치(csi_diag)는 "데이터/배치가 OK인지 합격 판정"이 목적.
 *
 * Arduino ESP32 Core 3.x 기준. CSI 파싱 로직은 csi_rx_COM8.ino와 동일.
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

// 우리 TX 보드 MAC (다른 와이파이 잡음 배제용 필터)
static const uint8_t TX_MAC[6] = {0x70, 0x4B, 0xCA, 0x46, 0xA4, 0x84};

// ---- CSI 콜백 → loop 로 넘기는 누적 통계 (WiFi 태스크에서 갱신) ----
volatile uint32_t g_pkts      = 0;     // 이번 1초 구간에 받은 CSI 패킷 수
volatile uint32_t g_zeroPkts  = 0;     // 진폭이 사실상 0인(죽은) 패킷 수
volatile uint32_t g_satPkts   = 0;     // 포화 의심(127 근처 다수) 패킷 수
volatile int      g_lastN     = 0;     // 마지막 패킷의 부반송파 개수
volatile int      g_nMin      = 9999;  // 구간 내 부반송파 개수 min
volatile int      g_nMax      = 0;     // 구간 내 부반송파 개수 max
volatile double   g_ampSum    = 0;     // 진폭 누적(평균 계산용)
volatile double   g_rssiSum   = 0;     // RSSI 누적
volatile int      g_rssiMin   = 0;     // RSSI 최저(가장 약한 순간)
volatile int      g_rssiMax   = -127;  // RSSI 최고(가장 강한 순간)

// ---- CSI 수신 콜백 (WiFi 태스크에서 호출됨 → 짧게 유지) ----
void csi_cb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf) return;
  if (memcmp(info->mac, TX_MAC, 6) != 0) return;   // TX 패킷만

  int8_t *d = info->buf;
  int n = info->len / 2;                            // 2바이트(허수,실수)당 1 부반송파
  if (n <= 2) return;

  double sum = 0;
  int satCnt = 0;
  for (int i = 2; i < n; i++) {                     // 첫 부반송파는 HW상 불안정 → 건너뜀
    double im = d[i * 2];
    double re = d[i * 2 + 1];
    sum += sqrt(im * im + re * re);
    if (abs(d[i * 2]) >= 120 || abs(d[i * 2 + 1]) >= 120) satCnt++;  // 8bit 한계 근접
  }
  double amp = sum / (n - 2);

  // 누적 통계 갱신
  g_pkts++;
  g_ampSum += amp;
  g_lastN = n;
  if (n < g_nMin) g_nMin = n;
  if (n > g_nMax) g_nMax = n;

  int rssi = info->rx_ctrl.rssi;
  g_rssiSum += rssi;
  if (rssi < g_rssiMin) g_rssiMin = rssi;
  if (rssi > g_rssiMax) g_rssiMax = rssi;

  if (amp < 1.0) g_zeroPkts++;                      // 신호 사실상 죽음
  if (satCnt > (n - 2) / 2) g_satPkts++;            // 절반 이상 포화 → 안테나 너무 가깝/이득과다
}

// ESP-NOW 수신 콜백 (Core 3.x 새 시그니처). CSI 콜백이 뜨게 하려면
// RX가 ESP-NOW 프레임을 "수신"하는 상태여야 함.
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info; (void)data; (void)len;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // --- 폴백: promiscuous 모드 ON ---
  // ESP32는 AP 미연결 STA + 순수 ESP-NOW 수신만으로는 CSI 콜백이 안 뜨는 경우가 많음.
  // promiscuous로 채널의 모든 패킷을 수신해야 CSI 콜백이 안정적으로 발생한다.
  esp_wifi_set_promiscuous(true);

  // --- CSI 설정/활성화 (csi_rx_COM8.ino와 동일) ---
  // ※ 이 블록에서 컴파일 에러(필드명 다름)가 나면 Core 헤더에 맞춰 수정.
  wifi_csi_config_t csi_config = {
    .lltf_en           = true,
    .htltf_en          = true,
    .stbc_htltf2_en    = true,
    .ltf_merge_en      = true,
    .channel_filter_en = true,
    .manu_scale        = false,
    .shift             = 0,
  };
  esp_wifi_set_csi_config(&csi_config);
  esp_wifi_set_csi_rx_cb(csi_cb, NULL);
  esp_wifi_set_csi(true);

  // 현재 Wi-Fi 채널 확인용
  uint8_t ch; wifi_second_chan_t sec;
  esp_wifi_get_channel(&ch, &sec);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[DIAG] esp_now_init FAILED");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  Serial.println("==========================================================");
  Serial.println(" CSI 데이터 품질 & 배치 진단기 (Serial MONITOR로 볼 것)");
  Serial.printf ("  RX 채널=%d   TX필터=%02X:%02X:%02X:%02X:%02X:%02X\n",
                 ch, TX_MAC[0],TX_MAC[1],TX_MAC[2],TX_MAC[3],TX_MAC[4],TX_MAC[5]);
  Serial.println("  사람 없는 빈 공간에서 먼저 측정 → baseline 확인");
  Serial.println("  목표: RATE~50Hz / RSSI > -65 / AMP 적당 / 판정 PASS");
  Serial.println("==========================================================");
}

// 한 구간(1초)의 스냅샷을 atomic하게 떠 가고 누적값을 리셋
static void snapshotAndReset(uint32_t &pkts, uint32_t &zero, uint32_t &sat,
                             int &nMin, int &nMax, int &lastN,
                             double &ampAvg, double &rssiAvg,
                             int &rssiMin, int &rssiMax) {
  noInterrupts();
  pkts  = g_pkts;      zero = g_zeroPkts;  sat = g_satPkts;
  nMin  = g_nMin;      nMax = g_nMax;      lastN = g_lastN;
  double aS = g_ampSum, rS = g_rssiSum;
  rssiMin = g_rssiMin; rssiMax = g_rssiMax;
  // 리셋
  g_pkts = 0; g_zeroPkts = 0; g_satPkts = 0;
  g_nMin = 9999; g_nMax = 0;
  g_ampSum = 0; g_rssiSum = 0;
  g_rssiMin = 0; g_rssiMax = -127;
  interrupts();

  ampAvg  = (pkts > 0) ? (aS / pkts) : 0;
  rssiAvg = (pkts > 0) ? (rS / pkts) : 0;
}

// 배치 점수: RSSI 강도 + 수신율 + 신호 건강도로 0~100 환산
static int placementScore(uint32_t pkts, double rssiAvg, double ampAvg,
                          uint32_t zero, uint32_t sat) {
  if (pkts == 0) return 0;
  // 1) 수신율(0~40점): 50Hz 만점, 비례
  float rate = (float)pkts;
  int sRate = (int)(constrain(rate / 50.0f, 0.0f, 1.0f) * 40);
  // 2) RSSI(0~40점): -90 → 0점, -45 이상 → 만점
  float r = constrain((float)(rssiAvg + 90) / 45.0f, 0.0f, 1.0f);
  int sRssi = (int)(r * 40);
  // 3) 신호 건강(0~20점): 죽은/포화 패킷 비율로 감점
  float bad = (float)(zero + sat) / (float)pkts;
  int sHealth = (int)(constrain(1.0f - bad, 0.0f, 1.0f) * 20);
  return sRate + sRssi + sHealth;
}

void loop() {
  static uint32_t lastTick = 0;
  uint32_t now = millis();
  if (now - lastTick < 1000) { delay(2); return; }
  lastTick = now;

  uint32_t pkts, zero, sat; int nMin, nMax, lastN, rssiMin, rssiMax;
  double ampAvg, rssiAvg;
  snapshotAndReset(pkts, zero, sat, nMin, nMax, lastN, ampAvg, rssiAvg, rssiMin, rssiMax);

  // ---- 판정 ----
  if (pkts == 0) {
    Serial.println("[DIAG] RATE:0Hz  *** NO CSI ***  TX 켜졌나? 채널 동일한가? "
                   "콜백 안 뜨면 esp_wifi_set_promiscuous(true) 폴백 검토");
    return;
  }

  int subc = (lastN > 2) ? (lastN - 2) : 0;         // 유효 부반송파 수
  bool nStable = (nMin == nMax);                    // 부반송파 개수 일정한가
  int score = placementScore(pkts, rssiAvg, ampAvg, zero, sat);

  // 핵심 진단 한 줄 (Serial Monitor용)
  Serial.printf(
    "[DIAG] RATE:%luHz  SUBC:%d%s  RSSI:%.0f(%d~%d)  AMP:%.1f  "
    "zero:%lu sat:%lu  SCORE:%d/100  %s\n",
    (unsigned long)pkts,
    subc, nStable ? "" : "(!개수변동)",
    rssiAvg, rssiMin, rssiMax,
    ampAvg,
    (unsigned long)zero, (unsigned long)sat,
    score,
    score >= 75 ? "PASS(좋은 배치)"
      : score >= 50 ? "WARN(쓸만/개선여지)"
      : "BAD(배치 재조정)"
  );

  // 구체적 경고 (원인별 힌트)
  if (pkts < 35)
    Serial.println("       └ 수신율 낮음: 채널 혼잡/거리 과다/안테나 방향. TX delay(20) 확인.");
  if (rssiAvg < -75)
    Serial.println("       └ 링크 약함: 안테나 정면 정렬/거리 단축/높이 1.0~1.4m.");
  if (sat > pkts / 4)
    Serial.println("       └ 포화 빈발: 두 안테나가 너무 가깝거나 이득 과다 → 거리 늘리기.");
  if (zero > pkts / 4)
    Serial.println("       └ 죽은 신호 빈발: 케이블/U.FL 접촉, 안테나 연결 점검.");
  if (!nStable)
    Serial.println("       └ 부반송파 개수 변동: 대역폭(HT20/HT40) 혼재 가능 → 채널 고정 점검.");
}
