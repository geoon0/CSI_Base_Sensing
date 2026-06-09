/*
 * csi_rx_COM8.ino  —  CSI 라이브 모니터 (COM8 보드)
 * 역할: TX(70:4B:CA:46:A4:84)에서 온 패킷의 CSI를 실시간으로 뽑아
 *       RSSI / 평균진폭(AMP) / 움직임지표(MOTION)를 시리얼로 출력.
 *       Arduino IDE의 "Serial Plotter"로 보면 안테나 위치를 바꿀 때마다
 *       세 그래프가 즉시 반응한다 → 그걸 보면서 구도를 잡으면 됨.
 * Arduino ESP32 Core 3.x 기준.
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

// 우리 TX 보드 MAC (다른 와이파이 잡음 배제용 필터)
static const uint8_t TX_MAC[6] = {0x70, 0x4B, 0xCA, 0x46, 0xA4, 0x84};

// CSI 콜백 → loop 로 넘기는 공유 변수
volatile float g_amp  = 0.0f;
volatile int   g_rssi = 0;
volatile bool  g_new  = false;

// ---- CSI 수신 콜백 (WiFi 태스크에서 호출됨 → 짧게 유지) ----
void csi_cb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf) return;
  if (memcmp(info->mac, TX_MAC, 6) != 0) return;   // TX 패킷만

  int8_t *d = info->buf;
  int n = info->len / 2;                            // 2바이트(허수,실수)당 1 부반송파
  if (n <= 2) return;

  double sum = 0;
  for (int i = 2; i < n; i++) {                     // 첫 부반송파는 HW상 불안정 → 건너뜀
    double im = d[i * 2];
    double re = d[i * 2 + 1];
    sum += sqrt(im * im + re * re);
  }
  g_amp  = (float)(sum / (n - 2));
  g_rssi = info->rx_ctrl.rssi;
  g_new  = true;
}

// ESP-NOW 수신 콜백 (Core 3.x 새 시그니처). 내용은 안 봐도 됨.
// CSI 콜백이 뜨게 하려면 RX가 ESP-NOW 프레임을 "수신"하는 상태여야 함.
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info; (void)data; (void)len;
}

// 움직임 지표용 슬라이딩 윈도
#define WIN 30
static float win[WIN];
static int   widx = 0, wcnt = 0;

void setup() {
  Serial.begin(115200);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // 폴백: promiscuous ON (AP 미연결 STA에서 CSI 콜백이 안 뜨는 경우 대비)
  esp_wifi_set_promiscuous(true);

  // --- CSI 설정/활성화 ---
  // ※ 만약 이 블록에서 컴파일 에러(필드명 다름)가 나면 알려주세요.
  //    Core 버전에 따라 wifi_csi_config_t 필드명이 다를 수 있습니다.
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

  // --- ESP-NOW 수신 준비 ---
  if (esp_now_init() != ESP_OK) {
    Serial.println("[RX] esp_now_init FAILED");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  Serial.println("[RX] CSI live monitor ready");
}

void loop() {
  if (!g_new) { delay(1); return; }
  g_new = false;

  float amp = g_amp;
  int   rssi = g_rssi;

  // 최근 WIN개 진폭의 표준편차 = MOTION (채널이 얼마나 출렁이는지)
  win[widx] = amp;
  widx = (widx + 1) % WIN;
  if (wcnt < WIN) wcnt++;

  float mean = 0;
  for (int i = 0; i < wcnt; i++) mean += win[i];
  mean /= wcnt;
  float var = 0;
  for (int i = 0; i < wcnt; i++) { float dd = win[i] - mean; var += dd * dd; }
  float motion = sqrt(var / wcnt);

  // Teleplot 친화 포맷: ">변수명:값"
  Serial.printf(">RSSI:%d\n>AMP:%.2f\n>MOTION:%.2f\n", rssi, amp, motion);
}
