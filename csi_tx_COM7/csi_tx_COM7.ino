/*
 * csi_tx_COM7.ino  —  CSI 튜닝용 송신기 (COM7 보드)
 * 역할: 브로드캐스트 ESP-NOW 패킷을 50Hz로 계속 쏴서
 *       RX가 CSI를 끊김 없이 뽑을 "재료"를 공급한다.
 * Arduino ESP32 Core 3.x 기준.
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

static uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint32_t sent = 0;
static uint32_t lastReport = 0;

void setup() {
  Serial.begin(115200);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();           // AP 연결 시도 끄고 채널 고정 안정화

  if (esp_now_init() != ESP_OK) {
    Serial.println("[TX] esp_now_init FAILED");
    while (true) delay(1000);
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = 0;            // 0 = 현재 채널 사용 (RX와 동일 채널 유지)
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  // --- ★ CSI 핵심: 송신 레이트를 HT(OFDM)로 강제 ---
  // ESP-NOW 기본 레이트는 802.11b 1Mbps(DSSS) → OFDM LTF가 없어 CSI가 안 생긴다.
  // HT20 MCS0(롱 GI)로 보내면 HT-LTF가 실려 RX의 CSI 콜백이 발생한다.
  esp_now_rate_config_t rate = {};
  rate.phymode = WIFI_PHY_MODE_HT20;
  rate.rate    = WIFI_PHY_RATE_MCS0_LGI;
  rate.ersu    = false;
  rate.dcm     = false;
  esp_err_t rc = esp_now_set_peer_rate_config(BROADCAST, &rate);
  Serial.printf("[TX] rate_config(HT20 MCS0) rc=%d (0=OK)\n", rc);

  Serial.println("[TX] start broadcasting @50Hz");
}

void loop() {
  uint8_t payload[8] = {0};            // 내용은 의미 없음, CSI 유발용 패킷
  esp_now_send(BROADCAST, payload, sizeof(payload));
  sent++;

  uint32_t now = millis();
  if (now - lastReport >= 1000) {       // 1초마다 살아있음 표시
    lastReport = now;
    Serial.printf("[TX] alive, sent=%lu\n", (unsigned long)sent);
  }

  delay(20);                            // 20ms = 약 50Hz
}
