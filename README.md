# HAL062_autonomy
![OS](https://img.shields.io/badge/OS-Ubutu_24.04-orange)
![ROS](https://img.shields.io/badge/ROS-Lyrical_Luth-cyan)


## Quick Description
HAL062 autonomy software repository. ROS2 based packages, mainly responsible for navigation, perception, mapping, planning and traversal.


## Setup Guide
### 1. General environment setup guide
**Expected result:** Working NVIDIA docker environment.  
Visit our Wiki, and follow instructions on ["How To Setup"](https://wiki.knr.edu.pl/doc/how-to-setup-Ri1gZDAwQM) page.
### 2. Codebase setup guide
**Expected result:** Custom NVIDIA docker environment based development environment for HAL062.
```bash
git clone git@github.com:KNR-PW/HAL062_autonomy.git
cd HAL062_autonomy
docker build -f docker/Dockerfile -t hal062_autonomy .
```
## Launch and attach guide
Simply run one bash script.
```bash
cd HAL062_autonomy/docker
chmod +x launch_docker.sh
./launch_docker.sh
```
If you want to attach to the exisiting container (like `docker exec`)
```bash
./launch_docker.sh
```

## Build Guide
Currently its just simple building.
```bash
cd /root/workspace
colcon build
source install/setup.bash
```

## Use Guide
### Simulation
**Launch simulation only**
```bash
ros2 launch hal_simulation simulation.launch.py [rviz:=false]
```
World and sensor parameters (GPS origin lat/lon, rates, noise) are in `workspace/hal_simulation/config/simulation.yaml`
<br/>
<br/>
**Launch full autonomy ready for testing (Simulation + MockVIO + NAV2)**
```bash
ros2 launch hal_navigation autonomy.launch.py location:=blank_large simulation:=True
```


**Autonomy stack (MockVIO + Nav2) on the simulation**
```bash
ros2 launch hal_navigation autonomy.launch.py simulation:=true [headless:=true] [nvblox:=false]
```
Same launch as on the rover: `simulation:=true` starts `hal_simulation` instead of the bare description, skips the ZED
wrapper and runs everything with `use_sim_time`.

### Real Rover
**Run the autonomy stack (ZED 2i on USB 3.0, ZED Studio closed on the host)**
```bash
ros2 launch hal_navigation autonomy.launch.py location:=blank_large      # description + VSLAM (+nvblox) + Nav2 + rviz
# or step by step:
ros2 launch hal_description description.launch.py
ros2 launch hal_vslam bringup.launch.py publish_urdf:=false publish_base_to_camera_tf:=false
ros2 launch hal_navigation navigation.launch.py location:=blank_large
```



