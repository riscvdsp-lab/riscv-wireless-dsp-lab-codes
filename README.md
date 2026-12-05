# RISC-V 무선 보드로 배우는 직관적 디지털 신호 처리 — 12주 실습(Lab) 소스 코드

본 패키지는 《RISC-V 무선 보드로 배우는 직관적 디지털 신호 처리》 12주 커리큘럼에 맞춘 학생 배포용 실습 소스 코드 모음입니다.

## 폴더 구성
- `week00_hello/`: 0주차 ESP-IDF 개발 환경 테스트 프로젝트 (`idf.py --preview set-target esp32s31`)
- `week02_cap20/`: 2주차 Windows Python `CAP20` Raw I/Q 수신 및 시간축 파형 플롯
- `week03_iq_rotation/`: 3주차 실수 vs 복소수(`I+jQ`) 스펙트럼 및 `-Q` 반전 실험
- `week04_wifi_analyzer/`: 4주차 Hann 윈도우 FFT 기반 2.4 GHz Wi-Fi 채널(1·6·11) 혼잡도 분석기
- `week05_fir_filter/`: 5주차 15-tap FIR 저역통과 필터 (Python 계수 설계 + ESP-IDF C 온칩 이식)
- `week06_decimation/`: 6주차 4배 데시메이션과 에일리어싱(주파수 접힘) 비교 실험
- `week07_bpsk/`: 7주차 문자열 BPSK 변조기 (ESP-IDF C + Python 시각화)
- `week08_qpsk_pack/`: 8주차 Gray-coded QPSK 및 ESP-SDR 32비트 10비트 I/Q 패킹 (ESP-IDF C)
- `week09_10_cfo_loopback/`: 9~10주차 가상 RF 채널(AWGN·DC·CFO) + 프리앰블 자기상관 CFO 보정 복조기 (ESP-IDF C)
- `week11_ber_evm/`: 11주차 SNR 0~16 dB 스윕 BER/EVM 성능 평가 (ESP-IDF C + Python 그래프)
- `week12_capstone/`: 12주차 캡스톤 스타터(트랙 A 전파 감지기 / 트랙 B 디지털 무전기 시뮬레이터)
- `reference_solutions/`: 부록 E 검증 완료 통합 레퍼런스 코드 (`espsdr_win_capture.py`, `esp32_iq_loopback.c`)

## Python 패키지 설치 (Windows PowerShell)
```powershell
pip install -r requirements.txt
```
