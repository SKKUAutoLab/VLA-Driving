# VLA 자율주행 - 시뮬레이션 · 실제 환경

## 초기 환경설정
```
git clone https://github.com/SKKUAutoLab/VLA-Driving.git
cd ~/VLA-Driving
./install.sh
```


## 설치 확인
```
cd ~/VLA-Driving
./install.sh --check
```


## 패키지 빌드 (코드를 업데이트했을 때)
```
cd ~/VLA-Driving
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```


## 데이터 수집
```
cd ~/VLA-Driving
./gui/collect_studio.sh
```


## 학습 및 모델 평가
```
cd ~/VLA-Driving
./gui/train_studio.sh
```


## 종료
```
cd ~/VLA-Driving
./gui/vla_studio.sh down
```
