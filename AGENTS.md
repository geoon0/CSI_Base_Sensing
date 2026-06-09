# AGENTS.md — Wi-Fi CSI 사람 위치 추적 프로젝트

> 이 파일은 에이전트(Antigravity의 Claude 에이전트 / Claude Code 등)가 프로젝트를 이어서 진행하기 위한 표준 컨텍스트입니다.
> **이미 결정된 사항은 다시 묻지 말고 그대로 유지하세요.** 사용자가 요청하는 다음 단계부터 이어가면 됩니다.
> 진행 언어: **한국어**.

---

## 0. 지금 어디까지 왔나 (TL;DR)

- 하드웨어·드라이버·Arduino 환경·**ESP-NOW 통신까지 완벽 검증 완료** (패킷 손실 0).
- **CSI 라이브 데이터 정상 출력 확인 완료** (2026-06-09). RATE~45Hz, SUBC 126, zero/sat 0, SCORE 96/100.
  - ★ 결정적 원인: ESP-NOW 기본 송신은 802.11b 1Mbps(DSSS)라 OFDM LTF가 없어 **CSI가 아예 안 생김**.
    TX에서 `esp_now_set_peer_rate_config()`로 **HT20 MCS0(LGI) 강제**해야 HT-LTF가 실려 CSI 콜백이 뜬다. (csi_tx_COM7.ino에 반영됨)
  - RX(csi_diag/csi_rx)에는 보조로 `esp_wifi_set_promiscuous(true)` 추가.
- 현재 작업: **안테나 위치/구도를 라이브로 보면서 튜닝하는 단계**.
  - Arduino 스케치 3개로 ESP-IDF 없이 CSI를 실시간 관찰 중. 각 스케치는 **자기 이름 폴더**에 단독으로 둠
    (Arduino는 한 폴더에 .ino 여러 개면 setup/loop 중복으로 컴파일 에러). (아래 4번)
- 다음 큰 단계: ESP-IDF v5.x + 공식 esp-csi 파이프라인 → Python 수집 → KNN → Flask 대시보드.

### 업로드 방법 (GUI 없이 터미널에서)
arduino-cli 1.5.0 + esp32 코어 3.3.9 설치됨. FQBN=`esp32:esp32:esp32`.
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 csi_tx_COM7
arduino-cli upload -p COM7 --fqbn esp32:esp32:esp32 csi_tx_COM7
arduino-cli upload -p COM8 --fqbn esp32:esp32:esp32 csi_diag_COM8
```
시리얼 모니터는 arduino-cli monitor 캡처가 잘 안 됨 → PowerShell `System.IO.Ports.SerialPort`로 직접 읽는 게 안정적
(DtrEnable/RtsEnable=true, Encoding=UTF8, 부팅 1.8s 대기 후 ReadLine).

---

## 1. 목표

Wi-Fi CSI(Channel State Information)로 **카메라 없이** 사람의 위치/움직임을 실시간 감지.
최종 결과물: 브라우저 레이더 대시보드. 정면 5개 구역(좌→우)에서 사람 점이 부드럽게 이동, 정지/이동 상태 표시.

원리: TX ESP32가 Wi-Fi 패킷을 송출 → RX ESP32가 CSI(부반송파 진폭)를 추출 → 위치별 패턴을 사전 학습 → 패턴 매칭으로 위치 추정 → 확률 가중 평균으로 부드럽게 보간.

---

## 2. 하드웨어 (확정)

| 부품 | 스펙 | 역할 |
|---|---|---|
| ESP32 #1 | ESP32 DevKitC WROOM-32U V4 + CH9102X | TX(송신), **COM7** |
| ESP32 #2 | ESP32 DevKitC WROOM-32U V4 + CH9102X | RX(수신), **COM8** |
| 안테나 | TXWF-JKS-20 5dBi 2.4G/5.8G (SMA-J) | 각 보드 연결됨 |
| 케이블 | U.FL → SMA Female 25cm | 각 보드 연결됨 |

**MAC**
- COM7 (TX): `70:4B:CA:46:A4:84`
- COM8 (RX): `88:57:21:BF:55:FC`

주의: WROOM-32U V4는 GPIO2 내장 LED 없음. 칩은 **원본 ESP32**(Xtensa, C-시리즈 아님) → CSI는 LLTF/HT-LTF/STBC-HT-LTF만 지원.

---

## 3. 개발 환경

| 항목 | 상태 |
|---|---|
| OS | **Windows** |
| Arduino IDE | 설치됨, **ESP32 Core 3.3.9** |
| ESP-IDF | **미설치** (설치 시 v5.x, 아래 5번 참고) |
| Python | 미설치 |

### ⚠️ Arduino Core 3.x ESP-NOW 콜백 시그니처 (반드시 신형 사용)
```cpp
// 수신 콜백 (신형 ✓)
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    const uint8_t *mac = info->src_addr;
}
// 송신 콜백 (신형 ✓)
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) { ... }
```
구형(`const uint8_t *mac, ...`) 쓰면 컴파일 에러.

---

## 4. 현재 단계: 안테나 튜닝용 Arduino CSI 라이브 모니터

ESP-IDF 풀 파이프라인 전에, **이미 작동하는 Arduino + ESP-NOW 환경에서 CSI를 바로 관찰**해 안테나 구도를 잡는 사전 검증 단계. 이 단계는 최종 zone 분류 파이프라인의 **대체가 아니라 사전 검증**임.

### 파일 (각각 자기 이름 폴더 안에 단독으로 둠)
- `csi_tx_COM7/csi_tx_COM7.ino` — TX(COM7). 브로드캐스트 ESP-NOW를 50Hz 송출 + **HT20 MCS0 레이트 강제**(CSI 필수).
- `csi_rx_COM8/csi_rx_COM8.ino` — RX(COM8). `RSSI / AMP / MOTION` 출력 → **Serial Plotter**로 라이브 미세조정.
- `csi_diag_COM8/csi_diag_COM8.ino` — RX(COM8). 1초마다 `RATE/SUBC/RSSI/AMP/zero/sat/SCORE` + PASS·WARN 판정
  → **Serial Monitor**로 데이터 품질 검증 & 배치 점수화. (csi_rx와 번갈아 올려서 사용)

### 사용법
1. COM7에 TX 스케치 업로드 (`[TX] alive...` 확인).
2. COM8에 RX 스케치 업로드.
3. Arduino IDE → **Serial Plotter**(115200)로 COM8 관찰.
4. 안테나를 움직이며 읽기:
   - `RSSI`: 0에 가까울수록 링크 강함(1차 구도 지표).
   - `AMP`: CSI 평균 진폭(신호 살아있는지).
   - `MOTION`: 빈 공간에서 낮고 평평 / 사람이 지나가면 확 튀어야 정상 → **핵심 검증 지표**.

### 알려진 함정 / 폴백
- `wifi_csi_config_t` 필드명은 원본 ESP32 기준(`lltf_en`, `htltf_en`, `stbc_htltf2_en`, `ltf_merge_en`, `channel_filter_en`, `manu_scale`, `shift`)으로 작성. 최신 코어에서 필드명이 다르면 컴파일 에러 → 에러 메시지 기준으로 해당 코어 헤더에 맞춰 수정할 것.
- 플로터에 줄이 전혀 안 나오면: 일반 ESP-NOW 수신 경로로 CSI가 안 잡히는 경우 → RX에 `esp_wifi_set_promiscuous(true)` 추가 폴백 적용.
- ESP32 HW 한계: `first_word_invalid`로 첫 부반송파 4바이트가 무효일 수 있음 → 진폭 계산 시 앞 2개 건너뜀(코드에 반영됨).

---

## 5. 다음 단계: 본 파이프라인 (ESP-IDF + 공식 esp-csi)

### ⚠️ 중요 정정 — ESP-IDF 버전
- **최신 stable ESP-IDF v5.x를 설치할 것. v4.3 아님.**
- (배경) 과거 문서에 적혔던 "v4.3"은 *대안 도구*인 `StevenMHernandez/ESP32-CSI-Tool`의 요구사항이 잘못 섞인 것. 본 프로젝트가 쓰는 **공식 `espressif/esp-csi`** master는 ESP32~C61까지 지원하며 v5.x 기준으로 유지보수됨. v4.3에서 공식 esp-csi를 빌드하면 깨질 가능성이 큼.
- 설치: VS Code "ESP-IDF" 확장(Espressif) → Configure → 최신 stable 선택. 또는 ESP-IDF Tools Installer.

### ⚠️ 중요 정정 — esp-csi 예제 경로
공식 repo의 실제 경로는 `tools/` 하위가 아님:
```bash
git clone https://github.com/espressif/esp-csi.git
cd esp-csi/examples/get-started/csi_send   # TX (NOT .../tools/csi_send)
idf.py set-target esp32 && idf.py build && idf.py -p COM7 flash monitor

cd esp-csi/examples/get-started/csi_recv   # RX
idf.py set-target esp32 && idf.py build && idf.py -p COM8 flash monitor
```
`examples/get-started/tools/` 는 별도로 Python 파싱 스크립트(`csi_data_read_parse.py`)가 있는 폴더.

성공 시 COM8에서 `CSI_DATA,...,[amplitudes]` 형식 출력.

### 이후 순서
- [ ] Python 환경 + CSI 수집 스크립트(pyserial → CSV)
- [ ] Zone 캘리브레이션 (15개 위치 × 30초, baseline 60초, 총 ~8분)
- [ ] scikit-learn KNN 학습
- [ ] 실시간 추론 엔진
- [ ] 웹 대시보드 (Flask + Flask-SocketIO + HTML Canvas)

---

## 6. 시스템 설계 (확정)

### 물리 배치
```
        추적 영역 (가로 2.5m × 세로 1.5m)
   +----+----+----+----+----+
   | Z1 | Z2 | Z3 | Z4 | Z5 |   <- 좌우 5구역 (각 ~50cm)
   | 좌 |중좌|중앙|중우| 우 |
   +----+----+----+----+----+
              ^ 1.5~2m
 [TX/COM7]  <-1.5m->  [RX/COM8]
```
- 안테나 높이 1.0~1.4m (가슴 높이). 거리 3단계: 0.5m / 1m / 1.5m.

### 알고리즘
```
CSI 수집 (100Hz)
 -> 전처리: Hampel + Low-pass filter
 -> 특징: 64 subcarrier 진폭 (위상 제외)
 -> KNN: 15클래스(5구역×3거리) + baseline(-1)
 -> 확률 가중 평균: position = sum(zone_i * prob_i)  (1.0~5.0 연속값)
 -> EMA 스무딩 (alpha=0.3)
 -> WebSocket -> 브라우저 레이더
```
학습: Fingerprinting (각 위치 30초 수집 후 KNN).

### 소프트웨어 스택
ESP32 TX(csi_send) -> ESP32 RX(csi_recv) -> Python 수집기(pyserial->CSV) -> scikit-learn KNN -> Flask + Flask-SocketIO -> HTML/Canvas/JS 레이더.

---

## 7. 가능 / 불가능 (솔직하게)

- **가능**: 구역 위치, 이동 방향, 정지/이동 상태, motion 강도, trail.
- **불가능(하드웨어 한계)**: 정확한 좌표(cm), 심박수, 호흡, 정확한 인원 수.

---

## 8. 작업 방식 / 사용자 선호

- 임베디드/하드웨어(아두이노 수준)·Python 경험 있음. ESP-IDF는 처음.
- **단계별로** 안내. 한 번에 과한 정보보다 한 스텝씩.
- 이미 결정된 사항은 다시 묻지 말 것. 단, 빌드가 깨질 기술적 위험은 솔직히 먼저 짚을 것.
- 가능/불가능을 솔직하게.

---

## 9. 참고 링크
- 공식 esp-csi: https://github.com/espressif/esp-csi
- ESP-IDF (최신 stable) Windows get-started: https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/windows-setup.html
- 대안 도구(v4.3 고정): https://github.com/StevenMHernandez/ESP32-CSI-Tool
