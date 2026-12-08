# Door Guard

Raspberry Pi 4에서 HC-SR501 PIR 센서로 움직임을 감지하면 LED와 부저로 경고하고, USB 웹캠으로 녹화하고, 서보 모터로 문을 잠그는 프로그램입니다. DHT11 온습도와 웹 대시보드가 있고, 센서값과 작동 이벤트를 날짜별 파일로 저장합니다.

## 하드웨어

| 장치 | GPIO (BCM) | 물리 핀 |
|---|---|---|
| HC-SR501 PIR | 26 | 37 |
| LED | 17 | 11 |
| 액티브 부저 | 18 | 12 |
| 서보 (문 잠금) | 12 | 32 (5V: 2/4, GND: 34) |
| DHT11 | 4 | 7 |
| USB 웹캠 (MJPEG 지원) | /dev/video0 | - |

큰 서보(MG996R 등)는 별도 5V 전원을 쓰고 GND만 Pi와 묶으세요.

## 의존성

- [lgpio](https://github.com/joan2937/lg) (`sudo apt install liblgpio-dev`)
- ffmpeg (`sudo apt install ffmpeg`), 녹화 시 외부 프로세스로 실행
- g++ (C++17)

## 빌드와 실행

```sh
make
cd src
./door_guard              # 대시보드: http://<PI-IP>:8081/
./door_guard --warmup 30  # PIR 워밍업 30초 후 감시 시작 (기본 0초)
./pir_test                # PIR 단독 테스트
```

실행한 디렉터리에 `clips/`(녹화)와 `logs/`(로그)가 생깁니다.

## 동작

1. 기본은 워밍업 없이 바로 감시를 시작합니다. `--warmup N`을 주면 N초 동안 감지를 무시합니다.
2. 움직임이 감지되면 LED를 켜고, 부저를 3번 울리고, 녹화를 시작하고, 서보로 문을 잠급니다.
3. 알람 중 다시 감지되면 알람을 연장합니다(알람 한 번당 최대 3회).
4. 마지막 움직임 후 10초 동안 감지가 없으면 녹화와 LED를 끕니다. 잠금은 유지됩니다.
5. 잠금 해제는 웹 대시보드에서만 할 수 있습니다.

## 로그

| 파일 (`logs/`) | 내용 |
|---|---|
| `events_YYYYMMDD.log` | 시작/종료, PIR 감지와 HIGH 유지 시간, 알람, 녹화(길이, 크기), 서보 잠금/해제와 원인, 웹 요청 IP, DHT 실패/복구, 카메라 오류 |
| `sensors_YYYYMMDD.csv` | 1초마다 PIR, 온도, 습도, DHT 상태, 잠금, 알람, 녹화, 감지 수 |
| `ffmpeg.log` | ffmpeg 오류 출력 |

## 보안 주의

- **웹 대시보드에 인증이 없습니다.** 같은 네트워크의 누구나 `/unlock`으로 잠금을 해제할 수 있습니다. 신뢰할 수 있는 네트워크에서만 실행하고, 실제 문에 쓰려면 인증을 추가하세요.
- 서버는 HTTP(평문)로 동작합니다.
- 녹화에 쓰는 ffmpeg는 시스템 패키지입니다. 보안 업데이트가 자주 나오므로 `sudo apt update && sudo apt full-upgrade`로 최신 상태를 유지하세요.

## 라이선스

MIT. [LICENSE](LICENSE) 참고. lgpio는 Unlicense이고, ffmpeg는 외부 프로세스로 실행할 뿐 이 저장소에 포함되거나 링크되지 않습니다.
