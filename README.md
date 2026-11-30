# LiDAR–Visual SLAM

KITTI Odometry 02의 **5.07 km 실제 도로 주행**에서 스테레오 단독과 스테레오 + Velodyne을 비교합니다. C++17 재생기가 KITTI 기록을 읽고 RTAB-Map Core에 전달합니다. [블로그](https://yoojuno.github.io/blog/lidar-visual-slam/)

| 구성 | 공통 입력 | Loop Closure 검증 | 2D Occupancy Grid |
| --- | --- | --- | --- |
| Stereo | 스테레오 영상, 공유 odometry | 영상 특징 기반 자세 정합 | 스테레오 depth |
| Stereo + LiDAR grid | 스테레오 영상, 공유 odometry, Velodyne | 영상 특징 기반 자세 정합 | 실제 LiDAR 점군 |
| Stereo + LiDAR | 스테레오 영상, 공유 odometry, Velodyne | 영상으로 초기 상대 자세 계산 후 LiDAR ICP | 실제 LiDAR 점군 |

![동일 프레임의 360도 Velodyne range image와 전방 카메라 투영](media/kitti02-panorama.gif)

위는 360° **Range Image**입니다. 방위각을 가로축, 고도각을 세로축으로 펴고 각 칸에 가장 가까운 LiDAR 거리를 넣습니다. 전방은 가운데, 후방은 양끝에 이어집니다. 아래는 동일 스캔을 전방 영상에 투영한 결과입니다. 두 화면의 색은 LiDAR 거리 1–80 m+를 나타냅니다.

KITTI의 `Tr`로 Velodyne 점을 왼쪽 카메라 좌표로 옮기고, `P0`를 곱한 결과를 깊이로 나눠 픽셀을 구합니다. 양의 깊이와 카메라 시야를 확인하고 픽셀마다 카메라에 가장 가까운 점을 남깁니다. [전방 투영 정지 화면](media/kitti02-projection.png) · [프레임별 투영 수](results/kitti02/projection.csv)

## Front End and Back End

- **Stereo odometry** · 좌우 영상과 `P0`·`P1`에서 매 프레임 카메라 움직임을 계산합니다. 자세, covariance, 타임스탬프를 한 번 저장해 두 모드에서 재사용합니다.
- **Keyframes** · 원래 영상 순서에서 다섯 프레임마다 그래프 업데이트를 시도합니다. 융합 모드는 해당 키프레임의 Velodyne 스캔을 읽어 3점마다 1점씩 남깁니다. 위치가 유효한 프레임만 그래프에 전달합니다.
- **Loop Closure** · Front End에서 영상 단어 검색으로 재방문 후보를 찾고 `Reg/Strategy=0`(Visual)과 `Reg/Strategy=2`(Visual + ICP) 중 하나로 상대 자세를 검증합니다. Back End는 공유 odometry에서 얻은 인접 edge와 검증된 재방문 edge를 같은 Pose Graph 설정으로 최적화합니다. RTAB-Map은 이 두 정합 방식을 같은 백엔드에서 비교할 수 있어 선택했습니다.
- **Mapping** · 최적화된 키프레임 자세에 0.50 m 로컬 격자를 누적하고 PGM과 YAML을 내보냅니다. 스테레오 지도는 바닥 높이 ±0.30 m로 지면을 분류합니다. LiDAR 지도는 지면 후보의 표면 법선과 이웃 점을 사용해 경사면도 지면으로 분류합니다.
- **평가** · 두 모드에 공통으로 남은 그래프 프레임에서 KITTI 기준 궤적과 SE(3) 강체 정렬한 뒤 위치 APE를 계산합니다. 기준 자세 파일은 평가에서 읽습니다. [RTAB-Map 문서](https://introlab.github.io/rtabmap/api/latest/) · [KITTI Odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)

## KITTI 02 결과

| 실행 | Stereo odometry | 그래프 자세 | Loop Edges | 위치 APE RMSE |
| --- | ---: | ---: | ---: | ---: |
| Stereo | 4,661/4,661 | 933 | 48 | 7.52 m |
| Stereo + LiDAR grid | 4,661/4,661 | 933 | 49 | 7.51 m |
| Stereo + LiDAR | 4,661/4,661 | 933 | 48 | 7.65 m |

공통 그래프 자세 933개에서 공유 stereo odometry의 위치 APE RMSE는 13.22 m였습니다. 기준 궤적과는 스케일을 고정해 3D 강체 정렬했습니다. LiDAR를 격자에만 적용한 대조군과 ICP 융합군의 위치 APE RMSE는 각각 7.51 m, 7.65 m였습니다. 세 실행의 odometry는 동일했고, Loop Closure가 채택한 프레임 쌍에는 차이가 있었습니다. [평가 수치](results/kitti02/metrics.json)

스테레오 단독과 ICP 융합이 공통으로 연결한 47쌍을 KITTI의 상대 자세와 대조했습니다. 상대 이동 오차 중앙값은 두 실행에서 각각 2.206 m, 2.208 m였습니다. 아래 예시의 frame 935와 4205 사이에서 ICP는 0.31 m의 이동을 추정했고, KITTI 기준 이동은 4.11 m였습니다. `Icp/MaxTranslation`의 실행 기본값은 0.20 m로, 대응점 검색 거리 2.00 m와 별개로 초기 자세에서 허용할 ICP 이동 보정량을 제한합니다. [재방문 쌍별 오차](results/kitti02/paired_loop_errors.csv) · [실제 재방문 영상 쌍](media/kitti02-revisit.jpg)

![KITTI 02 스테레오 단독과 Velodyne 융합의 궤적 비교](media/kitti02-trajectory.png)

![KITTI 02 전체 주행의 0.50 m 점유 격자 비교](media/kitti02-occupancy.png)

### LiDAR Ground Segmentation

기존 ±0.30 m 높이 기준으로는 경사진 도로가 장애물로 누적됐습니다. 같은 **933개 스캔과 최적화 자세**에서 LiDAR 지면 후보 높이를 −1.50~1.20 m로 넓히고, 표면 법선의 각도(18°)와 군집으로 지면을 분류했습니다. 차체 위치가 occupied인 키프레임은 **434/933 → 0/933**으로 줄었고, 도로 가장자리의 장애물은 지도에 남았습니다. 이 지표는 주행 궤적과 격자의 일관성을 확인합니다. [RTAB-Map 지면 분류](https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Parameters.h)

![같은 LiDAR 지도 구간에서 지면 분류를 바꾸기 전과 후의 비교](media/kitti02-grid-detail.png)

파란 선은 두 그림에 공통으로 표시한 차체 궤적입니다. [변경 전 PGM·YAML](results/kitti02/fusion-fixed-height/) · [변경 후 PGM·YAML](results/kitti02/fusion/) · [궤적 셀 비교](results/kitti02/grid_quality.json)

## 재현

Docker와 Python 3를 사용합니다. 검증 환경은 Ubuntu 24.04, ROS 2 Jazzy의 RTAB-Map 0.23.14입니다. KITTI의 grayscale stereo, calibration, reference poses 아카이브를 준비합니다. Velodyne 스크립트는 공식 ZIP에서 선택한 시퀀스만 가져옵니다. 02의 스캔 범위는 약 9.37 GB이며, 추출 중에는 캐시와 스캔 파일을 함께 보관합니다. [KITTI 다운로드](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)

```bash
docker build -t lidar-visual-slam:jazzy .
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:/workspace" -w /workspace \
  lidar-visual-slam:jazzy bash -c 'cmake -S . -B build/ros -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH=/opt/ros/jazzy && cmake --build build/ros -j2'

python3 scripts/prepare_kitti.py 02 /path/to/dataset/sequences/02 \
  /path/to/data_odometry_calib.zip /path/to/data_odometry_poses.zip data/kitti
python3 scripts/fetch_velodyne.py 02 data/kitti/velodyne

scripts/replay.sh odometry data/kitti runs/kitti02/frontend
scripts/replay.sh stereo data/kitti runs/kitti02/stereo runs/kitti02/frontend/motion.txt
scripts/replay.sh lidar-grid data/kitti runs/kitti02/lidar-grid runs/kitti02/frontend/motion.txt
scripts/replay.sh fusion data/kitti runs/kitti02/fusion runs/kitti02/frontend/motion.txt

python3 -m pip install -r requirements.txt
python3 scripts/report.py data/kitti data/kitti/groundtruth.txt \
  runs/kitti02/stereo runs/kitti02/fusion runs/kitti02/report --lidar-grid runs/kitti02/lidar-grid
```

`replay.sh odometry` 뒤에 `1800 40`을 붙이면 실제 주행의 40프레임으로 입력과 지도 출력을 빠르게 점검할 수 있습니다. `fetch_velodyne.py --frame N`은 지정한 스캔만 다운로드합니다.

기존 RTAB-Map DB가 있다면 아래 명령으로 저장된 자세와 스캔에서 LiDAR 격자를 다시 만듭니다. `--fixed-height`를 붙이면 이전 높이 기준을 재현합니다.

```bash
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:/workspace" -w /workspace \
  lidar-visual-slam:jazzy build/ros/rebuild_lidar_grid \
  runs/kitti02/fusion/map.db runs/kitti02/fusion-regenerated

python3 scripts/grid_audit.py results/kitti02/fusion/robot_poses.txt \
  results/kitti02/fusion-fixed-height results/kitti02/fusion runs/kitti02/grid-audit \
  --crop 625 814 -416 -250
```

360° 스캔과 전방 투영 GIF는 OpenCV 개발 패키지와 FFmpeg가 있는 머신에서 생성합니다.

```bash
cmake -S . -B build/projection -DWITH_RTABMAP=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/projection -j2
scripts/render_projection.sh build/projection/project_scan data/kitti 1800 90 runs/kitti02/projection panorama
```

| 경로 | 내용 |
| --- | --- |
| `cpp/replay.cpp` | 스테레오 odometry 저장, 동일 궤적 재생, RTAB-Map 처리, Loop Closure와 궤적 내보내기 |
| `cpp/rebuild_lidar_grid.cpp` | 저장된 RTAB-Map 자세에서 LiDAR 지면 재분류와 격자 재생성 |
| `cpp/project_scan.cpp` | 360° Range Image 생성과 KITTI 캘리브레이션을 적용한 전방 투영 |
| `scripts/` | 공식 데이터 준비, Docker 재생, 영상 생성, 결과 비교 |
| `results/kitti02/` | 평가 결과와 PGM·YAML·CSV |

KITTI 원본은 Andreas Geiger, Philip Lenz, Raquel Urtasun 및 KITTI 팀이 제공했습니다. 원본 영상과 기준 궤적을 사용한 그림은 KITTI의 조건을 따릅니다. [KITTI 데이터](https://www.cvlibs.net/datasets/kitti/) · [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/)
