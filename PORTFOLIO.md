# 내 기여 — 이예찬 (LIMO Pro 화재 대응 로봇)

한국항공대 로봇프로그래밍 팀 프로젝트(2026년 10~12월, 팀원 5명). 원본: [juyoung020/limo_fire_ws](https://github.com/juyoung020/limo_fire_ws)

**맡은 일:** 연기 모드 — 연기로 카메라와 라이다를 쓸 수 없을 때, 바퀴·IMU·초음파로 위치를 추정하며 저장된 지도 위를 주행하고, 레이더로 사람을, 열화상으로 불을 찾는 기능

**사용 기술:** C++ · ROS 2 Humble · Nav2 · Webots · ESP32-S3 · HC-SR04 초음파 · HLK-LD2450 레이더 · MLX90640 열화상 · Jetson Orin

## 직접 처음 만든 프로그램

| 프로그램 | 하는 일 |
|---|---|
| `smoke_mode` | 연기 모드의 중심. 바퀴·IMU로 위치를 추정하고 초음파로 보정하며 저장된 지도 위를 주행 ([60f5da86](https://github.com/juyoung020/limo_fire_ws/commit/60f5da86)) |
| `sonar_wall` | 초음파 측정값을 지도의 벽에 맞춰 위치를 고치는 계산 ([40808594](https://github.com/juyoung020/limo_fire_ws/commit/40808594)) |
| `smoke_search` | 연기 속 수색. 다익스트라 경유점, 허프·빔 보정 시작 위치, 멈춰 살피기 ([2531b264](https://github.com/juyoung020/limo_fire_ws/commit/2531b264)) |
| `smoke_replay` | 실물 녹화를 다시 돌려 라이다 정답과 비교하는 분석 도구 ([efd787b0](https://github.com/juyoung020/limo_fire_ws/commit/efd787b0)) |
| `nav_benchmark` | 시뮬레이션 주행의 도착·위치 오차를 자동으로 재는 평가 도구 ([1289b871](https://github.com/juyoung020/limo_fire_ws/commit/1289b871)) |
| `spin_exact`, `sonar_map` | 정확히 360° 돌기, 초음파만으로 지도 그리기 ([24983db8](https://github.com/juyoung020/limo_fire_ws/commit/24983db8)) |

이후 팀원들도 이 파일들을 함께 고쳤습니다.

## 핵심 결과

| 항목 | 값 |
|---|---|
| 초음파만으로 시작 위치 찾기 (벽이 가까운 미로) | 12번 중 12번 성공 |
| 시작 방향 최대 오차 (허프 → 허프 + 빔 보정) | 13.3° → 5.8° |
| 주행 중 초음파 보정 효과 (실물 녹화 13개) | 평균 오차 11.8 → 9.7 cm |
| 실물 주행 (11월 26일, 20.4 m) | 평균 오차 0.10 m, 최대 0.26 m |
| 수색 경유점 간격 1 m → 2 m (같은 맵 계산) | 18곳 · 19.4 m → 7곳 · 12.5 m, 본 바닥 98 → 97 % |

> 시험은 실제 연기를 피우지 않고, 라이다와 카메라를 주행에 쓰지 않는 조건에서 진행했습니다.

---

## 1. 초음파만으로 첫 위치 찾기

연기 속에서는 라이다로 시작 위치를 줄 수 없어서, 로봇이 제자리에서 한 바퀴 돌며 초음파만으로 지도 위 위치를 찾게 했습니다.

- 팀원이 만든 제자리 378° 회전 기능은 현재 추정 위치 근처만 찾았습니다. 이를 **라이다 없이 지도 전체에서 찾도록 확장**했습니다. ([a5e3378d](https://github.com/juyoung020/limo_fire_ws/commit/a5e3378d))
- 정확히 360°를 도는 시험 기능을 만들어 다섯 곳에서 녹화하고, 초음파가 퍼지는 각도와 사용 거리를 바꿔 가며 비교했습니다. ([24983db8](https://github.com/juyoung020/limo_fire_ws/commit/24983db8), [보고서](docs/smoke_sonar_report.md))
- RCD, MLE, 허프 변환, 파티클 필터를 검토해 **허프 변환**을 고르고, 지도에서 계산한 예상 거리와 실제 거리를 비교하는 **빔 보정**을 C++로 더했습니다. 녹화 8개에서 기준(위치 10 cm, 방향 3°)을 만족한 경우가 3개에서 5개로 늘었습니다. ([8f684ddc](https://github.com/juyoung020/limo_fire_ws/commit/8f684ddc), [비교 문서](docs/sonar_localization_1211.md))
- 실제 맵 두 곳에서 여러 방식을 같은 경유점으로 비교한 뒤, **위치는 초음파를 지도 벽에 직접 겹쳐서, 방향은 허프와 빔 보정으로** 구하는 방식을 최종 선택했습니다. 초음파가 한쪽으로 치우쳐 보는 것으로 나타나 방향도 잠정적으로 4° 보정했습니다. ([f58ee0e9](https://github.com/juyoung020/limo_fire_ws/commit/f58ee0e9), [비교 결과](docs/benchmarks/smoke-start-pose-20261215/README.md))
- 한계: 가구가 많은 실험실에서는 기준을 만족하지 못했고, 벽이 가까운 미로에서는 12번 모두 성공했습니다.

| 허프 변환: 초음파 호마다 가능한 벽에 투표 | 빔 보정: 예상 거리와 측정 거리 비교 |
|---|---|
| <img src="portfolio/hough_vote.png" width="420"> | <img src="portfolio/beam_refine.png" width="420"> |

<img src="portfolio/start_pose_compare.png" width="860" alt="시작 위치 방식 비교">

## 2. 주행 중 위치 보정과 장애물 회피

- 초음파를 AMCL에 넣는 방식은 위치를 잃어 폐기하고, **측정값을 지도의 벽에 맞추는 방식**을 새로 만들었습니다. Webots 맵 4개에서 평균 위치 오차가 바퀴와 IMU만 쓸 때의 약 0.15 m에서 0.10 m로 줄었습니다. ([40808594](https://github.com/juyoung020/limo_fire_ws/commit/40808594))
- 초음파를 3개에서 실물 설계대로 2개로 바꾸고, 각도를 좌우 ±20°에서 실제 받침에 맞춘 ±10°(위로 5°)로 바꿔 다시 검증했습니다. ([ab753682](https://github.com/juyoung020/limo_fire_ws/commit/ab753682))
- 최근 2.5초의 초음파를 초당 2회 지도와 맞춥니다. 1.8 m 이내만 쓰고, 지도와 0.25 m 넘게 다르면 버리며, 보정량의 30 %만 반영해 갑자기 튀지 않게 했습니다. 실물에서 장애물 앞에서 멈칫하던 문제를 이 값과 경로 추종의 앞보기 거리(0.5 → 0.3 m)를 조정해 줄였습니다. ([7e1e4f2d](https://github.com/juyoung020/limo_fire_ws/commit/7e1e4f2d))
- 지도에 없는 장애물을 초음파로 피하게 해, 시뮬레이션에서 최고 속도를 0.20에서 0.70 m/s로 올리고도 상자 시험 20회 동안 부딪히지 않았습니다. ([f718f10b](https://github.com/juyoung020/limo_fire_ws/commit/f718f10b))

**같은 녹화에서 보정을 뺀 경우(왼쪽)와 넣은 경우(오른쪽)** — 16.8 m 주행, 평균 오차 19.5 → 12.0 cm

<img src="portfolio/sonar_correction_compare.gif" width="860" alt="초음파 보정 유무 비교">

## 3. 수색 주행

- 연기 속 수색 프로그램의 첫 버전을 만들었습니다. 다익스트라로 벽을 돌아가는 실제 길 거리를 계산하고, 정해진 지점마다 3초간 멈춰 살핍니다. ([2531b264](https://github.com/juyoung020/limo_fire_ws/commit/2531b264))
- 0.5 m 간격 경유점도 시도했고, 이후 팀원의 1 m 간격 버전을 바탕으로 실제 로봇에서 개선했습니다.
  - 1 m 간격은 이동 거리가 길어 20곳 중 16곳에서 중단되어 **2 m로 늘렸습니다.** ([1036618e](https://github.com/juyoung020/limo_fire_ws/commit/1036618e), 로봇 공용 계정으로 커밋됨)
  - 아직 보지 못한 곳이 있으면 제자리에서 돌아 다시 3초간 살피게 했습니다(한 경유점 최대 5방향).
- 실제 주행에서 레이더가 사람 수를 실제보다 많게 세는 것으로 보이는 문제를 발견했습니다.
- 대피 안내 방송이 불을 발견했을 때 나오도록 바꾸고, 연기 모드를 켜면 카메라와 라이다가 자동으로 꺼지게 했습니다. ([608e763d](https://github.com/juyoung020/limo_fire_ws/commit/608e763d), [7a385ec1](https://github.com/juyoung020/limo_fire_ws/commit/7a385ec1))

| 2 m 간격 경유점 (큰 맵) | 실물 수색 주행 |
|---|---|
| <img src="portfolio/waypoints_2m.png" width="420"> | <img src="portfolio/search_real_run.png" width="420"> |

## 4. 실물 시험과 문제 해결

- 지도가 소용돌이처럼 깨지는 원인이 주행 모드 설정으로 바퀴 이동량이 안 나오는 것임을 찾아 해결했습니다.
- 초음파 측정 시각이 위치 정보보다 앞서 값이 모두 버려지던 문제를 고쳤습니다.
- 녹화를 다시 재생하는 분석 도구(`smoke_replay`)를 만들어, 위치 보정이 자주 멈추던 원인을 찾아 고쳤습니다. ([efd787b0](https://github.com/juyoung020/limo_fire_ws/commit/efd787b0))
- 화면에 표시되는 예상 오차가 실제(평균 0.10 m, 1.1°)보다 훨씬 크게(0.78 m, 21°) 나오던 것을 녹화로 맞췄고, 같은 프로그램이 두 번 켜지는 사고를 막았습니다. ([bc1566ab](https://github.com/juyoung020/limo_fire_ws/commit/bc1566ab))
- 연기 모드를 켤 때 시작 위치가 틀어져 있으면 마지막 라이다 스캔으로 고치고, 지도가 거의 비어 있으면 경고하게 했습니다. ([ff70a3a3](https://github.com/juyoung020/limo_fire_ws/commit/ff70a3a3), [166942d6](https://github.com/juyoung020/limo_fire_ws/commit/166942d6))
- 이 과정을 거쳐 11월 26일 실험실 주행에서 20.4 m를 보정 멈춤 없이 달려 평균 오차 0.10 m를 기록했습니다.

## 5. 하드웨어와 그 밖의 일

- **시나리오와 맵:** 최종 시연 시나리오와, 덕트호스 통로·장애물 배치를 구상했습니다.
- **센서:** 프로젝트 초기(10월 28일)에 로봇 센서별 토픽과 측정 주기를 조사해 문서로 정리했습니다(팀 문서는 이후 팀원이 따로 작성). 레이더와 열화상을 처음 연결해 초당 11~12회, 약 4회 측정을 확인하고, 레이더가 걷는 사람을 1.3~6.8 m에서 감지하는 것을 확인했습니다. 실시간 보기 프로그램(C++/Qt5)도 만들었습니다. ([27dc83da](https://github.com/juyoung020/limo_fire_ws/commit/27dc83da))
- **회로:** ESP32-S3에 초음파 2개·레이더·열화상을 묶는 회로를 설계하고 배선·납땜했습니다. 초음파는 아두이노 우노로도 따로 시험했고, 초기 운용 화면(RViz)에 세 센서 값을 표시했습니다. ([cba22700](https://github.com/juyoung020/limo_fire_ws/commit/cba22700), [139d0f57](https://github.com/juyoung020/limo_fire_ws/commit/139d0f57), [b4ed3a5d](https://github.com/juyoung020/limo_fire_ws/commit/b4ed3a5d))
- **발사대:** 3D 프린팅한 초기 발사대를 팀원과 조립하고 장전·발사 각도를 찾아, 탁구공으로 불꽃 과녁을 쓰러뜨렸습니다. 서보가 움직일 때 보드가 재시작되는 문제는 전원 분리와 보드 교체로 해결했고, 발사대를 로봇에 장착했습니다. ([57dba864](https://github.com/juyoung020/limo_fire_ws/commit/57dba864))
- **강화학습 실험:** 시뮬레이션에서 탐사 강화학습 실험 7가지를 했고, 갈 지점을 고르는 방식이 탐사 면적 비율을 약 66 %에서 88 %로 높였습니다(최종 시스템에는 미채택). RTX 50 시리즈에서 학습 시뮬레이터가 빌드되지 않던 문제도 해결했습니다. ([8a2b3252](https://github.com/juyoung020/limo_fire_ws/commit/8a2b3252))
- **조작 화면:** 프론티어 탐사·발사 화면에 지도 저장 단추를 넣자고 제안하고 초기 버전을 구현했습니다(최종 반영본은 팀원이 다시 만듦).
- **데이터·문서:** 불 촬영 영상과 주행 녹화를 팀에 공유하고, 초음파 실험 보고서와 발표 자료의 연기 모드 부분을 썼으며, 팀 노션 칸반보드를 정리했습니다.
