# 2.5D 지형 기반 UGV 순찰 경로 계획 제어기

[![CI](https://github.com/jjaewon-Hong/UGV_Patrol_Planner/actions/workflows/ci.yml/badge.svg)](https://github.com/jjaewon-Hong/UGV_Patrol_Planner/actions/workflows/ci.yml)
[![Web demo](https://github.com/jjaewon-Hong/UGV_Patrol_Planner/actions/workflows/pages.yml/badge.svg)](https://jjaewon-hong.github.io/UGV_Patrol_Planner/)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Python](https://img.shields.io/badge/Python-rclpy-3776AB?logo=python&logoColor=white)
![C++17](https://img.shields.io/badge/C%2B%2B17-rclcpp-00599C?logo=cplusplus&logoColor=white)
![PyTorch](https://img.shields.io/badge/PyTorch-DeepLabV3-EE4C2C?logo=pytorch&logoColor=white)

고도가 있는 지형에서 무인 지상 차량(UGV)이 순찰 지점을 고르게 돌도록 경로를 계획하는 ROS 2 제어기입니다. **[▶ 웹 데모](https://jjaewon-hong.github.io/UGV_Patrol_Planner/)**에서 설치 없이 돌려 볼 수 있습니다.

**핵심:** UGV는 장애물과 오를 수 있는 최대 경사(캠퍼스 지도에서 15°)보다 가파른 비탈을 지나가지 않고, 등록된 순찰 지점을 가장 오래 비워 둔 곳부터 반복해서 돕니다. 지점 사이는 A\*가 거리와 경사를 함께 따진 최소 비용 경로로 이어서, 최단 거리보다 완만한 길을 고를 수 있습니다. 길이 막히면 다시 계획하고, 배터리가 모자라기 전에 기지로 돌아옵니다.

지도는 **영남대 경산캠퍼스 항공사진에서 딥러닝으로 찾은 장애물**과 실제 고도 자료로 만들었고, 제어기는 Python과 C++ 두 가지로 구현했습니다.

| 2D 화면 (밝을수록 높음) | RViz2 (높이 x5 증폭) |
|---|---|
| ![2D 화면](docs/images/run_2d.png) | ![RViz2](docs/images/run_rviz.png) |

캠퍼스 1 km × 1 km(10 m 칸). 빨강 건물, 초록 나무, 하늘색 물, 파란 선 경로, 자홍색 점 UGV.

## 실행 (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
bash scripts/setup_ros2_jazzy.sh   # 처음 한 번: ROS 2 설치
bash scripts/build.sh              # 빌드
bash scripts/run.sh campus cpp     # 지도(campus 등), 제어기(py/cpp)
bash scripts/demo.sh campus        # 다른 터미널에서: 순찰 지점 등록 후 시작
bash scripts/ci.sh                 # 전체 시험
```

- Docker: `docker build -f scripts/Dockerfile -t ugv-patrol . && docker run --rm ugv-patrol`
- 웹 데모 로컬 빌드: `bash scripts/setup_emsdk.sh && bash scripts/build_web.sh && bash scripts/serve_web.sh`

## 검증 결과

| 항목 | 결과 |
|---|---|
| 시험 | 단위 시험 Python 83개·C++ 37개, ROS 2 시나리오 S1~S5 모두 통과 (두 제어기) |
| 캠퍼스 순찰 | 깃발 3개 모두 방문, 장애물 진입 0회, 최대 경사 13.5° (한계 15°) |
| 장애물 재계획 | 0.5초 목표에 Python 48 ms, C++ 8 ms |
| 장애물 인식 | 직접 칠한 정답 기준 건물+나무 IoU **0.63** (목표 0.6) |
| C++ vs Python | 600개 경로가 칸 단위로 같음, C++가 약 20배 빠름 |

## 만든 과정

```
정사영상 → 좌표 보정(OSM) → 장애물 인식(DeepLabV3) → 장애물 격자 ┐
DEM(고도) → 10 m 격자로 보간 ───────────────────────→ 고도 격자   ┴→ ROS 2 제어기
```

- **장애물 인식.** LoveDA로 학습한 DeepLabV3로 찾았습니다. OSM은 가로수와 일부 건물이 빠져 있어 정답으로 쓸 수 없었고, 라벨링 도구를 만들어 캠퍼스 중앙 200 m × 200 m를 직접 칠했습니다. ([비교 그림](docs/images/label_compare.png))
- **등판 한계 15°.** 고도 자료(약 30 m 간격)가 거칠어 30°로는 막히는 곳이 없었기 때문에, 소형 바퀴형 UGV를 가정해 15°로 정했습니다.
- **C++ 포팅.** 동점 처리까지 Python과 맞춰 경로가 똑같이 나오는지 비교했고, push마다 CI에서 두 제어기를 시험합니다.

요구사항·설계·시험 기준은 직접 정했고, 구현에는 AI 코딩 도구(Claude Code)를 활용했습니다. 자세한 내용은 [관리](docs/report1.md) · [요구사항](docs/report2.md) · [설계](docs/report3.md) · [구현·시험](docs/report4.md) 리포트에 있습니다.

## 데이터 출처

- 항공 정사영상: 국토지리정보원 국토정보플랫폼 (원본은 저장소에 넣지 않음, `tools/prepare_ortho.py`로 준비)
- 고도: Copernicus GLO-30 DEM. © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018, provided under COPERNICUS by the European Union and ESA
- 건물·물·숲 윤곽: © OpenStreetMap contributors (ODbL)
- 학습 데이터: LoveDA (Wang et al., NeurIPS 2021)
