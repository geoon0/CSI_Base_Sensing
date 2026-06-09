/*
 * csi_motion_COM8.ino  —  환경 변화(움직임) 반응 검증기 (COM8 보드)
 *
 * 목적: "CSI가 주변 변화에 실제로 반응하는가 + 빈 공간 잡음과 구분되는가"를 검증.
 *       이 프로젝트의 핵심(사람 감지)이 물리적으로 가능한지 보는 단계.
 *
 * 동작:
 *   1) 부팅 후 CAL_MS(기본 8초) 동안 "빈 공간"에서 잡음 바닥 자동 측정
 *      → 임계값 THRESH 자동 설정.  (이 8초간 측정 영역에서 비켜 있을 것!)
 *   2) 이후 실시간으로 MOTION 지표를 THRESH와 비교 → 넘으면 "환경 반응 감지".
 *
 * 모션 지표: 연속 패킷 간 "부반송파별 진폭 변화량 |Δamp|의 평균".
 *   (평균진폭 std보다 미세한 움직임에 민감. 정적 다중경로엔 둔감.)
 *
 * 보는 법: Arduino IDE "Serial PLOTTER"(115200).
 *   - MOTION  : 실시간 움직임 (손 흔들면 확 솟음)
 *   - THRESH  : 자동 설정된 감지 임계선
 *   - DETECT  : 임계 초과 시에만 솟는 마커(스파이크 강조)
 *   → 빈 공간에선 MOTION이 THRESH 아래로 평평, 움직이면 위로 튀면 정상.
 *   Serial MONITOR로 보면 1초 요약(배수/감지여부)도 함께 출력됨.
 *
 * 같이: csi_tx_COM7(HT20 MCS0 레이트 강제본)이 COM7에서 송신 중이어야 함.
 * Arduino ESP32 Core 3.x.
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

static const uint8_t TX_MAC[6] = {0x70, 0x4B, 0xCA, 0x46, 0xA4, 0x84};

#define CAL_MS      8000     // 빈 공간 캘리브레이션 시간(ms)
#define MAXSC       160      // 부반송파 최대 개수(버퍼)
#define EMA_A       0.4f     // 모션 EMA 가중(클수록 민감/덜 부드러움)

// CSI 콜백 ↔ loop 공유
volatile float g_motion = 0.0f;   // 현재(EMA) 모션 지표
volatile int   g_rssi   = 0;
volatile bool  g_alive  = false;  // 패킷 들어오는 중인지

// 콜백 내부 상태(직전 패킷의 부반송파 진폭)
static float prevAmp[MAXSC];
static int   prevM = 0;
static float motEma = 0.0f;

void csi_cb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf) return;
  if (memcmp(info->mac, TX_MAC, 6) != 0) return;

  int8_t *d = info->buf;
  int n = info->len / 2;
  if (n <= 2) return;
  int m = n - 2;                 // 유효 부반송파 수(앞 2개 HW 불안정 → 제외)
  if (m > MAXSC) m = MAXSC;

  float cur[MAXSC];
  for (int i = 0; i < m; i++) {
    float im = d[(i + 2) * 2];
    float re = d[(i + 2) * 2 + 1];
    cur[i] = sqrtf(im * im + re * re);
  }

  // 연속 패킷 간 부반송파별 변화량 평균 = 순간 모션
  if (prevM == m) {
    float diff = 0;
    for (int i = 0; i < m; i++) diff += fabsf(cur[i] - prevAmp[i]);
    diff /= m;
    motEma = (1.0f - EMA_A) * motEma + EMA_A * diff;
    g_motion = motEma;
  }
  memcpy(prevAmp, cur, m * sizeof(float));
  prevM = m;

  g_rssi  = info->rx_ctrl.rssi;
  g_alive = true;
}

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info; (void)data; (void)len;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);     // CSI 콜백 유도용 폴백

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

  if (esp_now_init() != ESP_OK) {
    Serial.println("[MOT] esp_now_init FAILED");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  Serial.println("==========================================================");
  Serial.println(" CSI 환경반응(움직임) 검증기");
  Serial.printf ("  %d초간 '빈 공간'에서 잡음 바닥 측정 → 측정 영역에서 비켜 있을 것!\n", CAL_MS/1000);
  Serial.println("  끝나면 손 흔들기/걸어가기 → MOTION이 THRESH 위로 솟으면 정상.");
  Serial.println("==========================================================");
}

void loop() {
  static uint32_t t0 = 0;
  static bool calibrating = true;
  static double sum = 0, sumsq = 0;
  static uint32_t cnt = 0;
  static float thr = 0;
  static uint32_t lastTick = 0;
  static uint32_t detCnt = 0, totCnt = 0;
  static float peak = 0;

  if (t0 == 0) t0 = millis();
  uint32_t now = millis();

  // CSI 흐름 끊김 감지
  if (!g_alive && now - t0 > 2000) {
    if (now - lastTick >= 1000) {
      lastTick = now;
      Serial.println("[MOT] NO CSI — TX(COM7) 송신/레이트 확인 (HT20 MCS0 본인지).");
    }
    delay(5); return;
  }

  float mot = g_motion;

  // --- 1) 캘리브레이션 단계 ---
  if (calibrating) {
    sum += mot; sumsq += (double)mot * mot; cnt++;
    // 플로터엔 측정 중에도 MOTION을 그려줌(THRESH는 아직 0)
    Serial.printf("MOTION:%.2f THRESH:0 DETECT:0\n", mot);
    if (now - t0 >= CAL_MS && cnt > 20) {
      double mean = sum / cnt;
      double var  = sumsq / cnt - mean * mean;
      double sd   = (var > 0) ? sqrt(var) : 0;
      // 임계값: 평균 + 5σ, 최소한 평균의 2.5배는 되도록
      thr = (float)(mean + 5 * sd);
      float thrMin = (float)(mean * 2.5);
      if (thr < thrMin) thr = thrMin;
      calibrating = false;
      Serial.println("==========================================================");
      Serial.printf("[MOT] baseline 완료: 평균=%.3f σ=%.3f → THRESH=%.3f\n",
                    mean, sd, thr);
      Serial.println("  이제 움직여 보세요. MOTION이 THRESH를 넘으면 감지.");
      Serial.println("==========================================================");
      lastTick = now;
    }
    delay(20);
    return;
  }

  // --- 2) 실시간 감지 단계 ---
  bool det = (mot > thr);
  totCnt++; if (det) detCnt++;
  if (mot > peak) peak = mot;

  // 플로터용: DETECT는 감지 시에만 mot 높이로 솟는 마커
  Serial.printf("MOTION:%.2f THRESH:%.2f DETECT:%.2f\n", mot, thr, det ? mot : 0.0f);

  // 1초마다 모니터용 요약(배수 = 민감도 지표)
  if (now - lastTick >= 1000) {
    lastTick = now;
    float ratio = (thr > 0) ? (peak / (thr / 2.5f)) : 0;  // peak / baseline평균 근사
    Serial.printf("[MOT] peak=%.2f THRESH=%.2f  baseline대비 x%.1f  감지율=%lu%%  %s\n",
                  peak, thr, ratio,
                  (unsigned long)(totCnt ? detCnt * 100 / totCnt : 0),
                  det ? ">>> MOVE <<<" : "still");
    peak = 0; detCnt = 0; totCnt = 0;
  }
  delay(20);
}
