# SOLA LUNA

하루의 하늘을 방 안으로 옮겨 오는 조명입니다. 원판은 낮에는 해의 고도를, 밤에는 해가 지평선 아래로 깊어지는 정도를 따라 오르내리고, 위아래 빛은 그 시각의 하늘 색을 보여 줍니다.

고려대학교 디자인조형학부 디자인 프로토타이핑 (26-02) 기말 프로젝트, 임용민

## 폴더

| 폴더 | 내용 |
|---|---|
| `site/` | 제품 소개 사이트. 휴대폰과 컴퓨터에서 모두 열립니다 |
| `app/` | 조명 제어 앱. 전등 와이파이에 연결하면 조명과 함께 움직이고, 연결하지 않으면 브라우저에서 같은 계산으로 보여 줍니다 |
| `firmware/sun_moon_lamp/` | ESP32 펌웨어. 웹 서버, 천문 계산, 모터와 LED 제어, 조이스틱 입력이 한 파일에 있습니다 |
| `docs/` | 작동 구조 요약, 배선도 |

## 웹으로 열기 (GitHub Pages)

저장소의 Settings → Pages에서 Branch를 `main`, 폴더를 `/ (root)`로 두면 아래 주소로 열립니다.

- 소개 사이트: `https://limyongmin.github.io/final-project/site/`
- 제어 앱: `https://limyongmin.github.io/final-project/app/`

## 하드웨어

- ESP32 38핀, TMC2209 드라이버와 28H30 스테퍼 모터, 225mm 리니어 모듈 (이동 137mm), 리밋 스위치
- 네오픽셀 8구 링 (원판), 8구 스틱 2개 (위쪽 하늘, 아래쪽 노을)
- DS1302 시계 모듈, HW-504 기반 평면 조이스틱
- USB-C PD 9V 입력, LM2596 강압 모듈

## 펌웨어 올리기

1. Arduino IDE에서 보드를 ESP32 Dev Module로 고릅니다.
2. 라이브러리 매니저에서 Adafruit NeoPixel, Rtc by Makuna, WebSockets (Markus Sattler)를 설치합니다.
3. `firmware/sun_moon_lamp/sun_moon_lamp.ino`를 열어 업로드합니다. 이후에는 와이파이로 무선 업로드(OTA)할 수 있습니다.

전등을 켜면 `SunMoonLamp` 와이파이가 생기고, 연결하면 제어 앱이 열립니다 (192.168.4.1).

## 사용한 툴

Claude AI (코드와 계산), Figma (디자인 시스템과 발표), Rhino (형태와 하우징), Arduino (보드와 센서), GitHub (코드 관리와 배포)

저장소: https://github.com/LimYongmin/final-project
