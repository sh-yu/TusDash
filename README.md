# TusDash

TusDash는 Waveshare ESP32-S3-Touch-LCD-5와 WS2812B 시프트 라이트를 사용하는 투스카니 GK용 디지털 계기판 프로젝트입니다.

- [펌웨어 및 빌드 가이드](ESPRacingDash/README.ko.md)
- [CAN 신호 정의](ESPRacingDash/GK.dbc)
- [SquareLine Studio 프로젝트](SquareLine_Project.spj)와 [디자인 에셋](assets)
- [케이스·계기판 스캔·디스플레이 CAD 자료](models)

SquareLine Studio 1.6.1에서 루트의 `SquareLine_Project.spj`를 엽니다. 프로젝트 파일과 `assets/`를 같은 폴더 구조로 유지하세요.

펌웨어 빌드에는 ESP-IDF 5.3.5를 사용합니다. ESP-IDF 환경을 활성화한 PowerShell에서 실행하세요.

```powershell
cd ESPRacingDash
idf.py build
```

ESP32-S3 대상과 빌드 기본값은 `sdkconfig.defaults`에 들어 있습니다. LVGL, 터치, LED 스트립 드라이버 소스는 `ESPRacingDash/components/`에 포함되어 있습니다.
