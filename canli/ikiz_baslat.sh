#!/usr/bin/env bash
# Xavier host'ta: RViz canlı ikizini (yeniden) başlatır. hucre konteyneri + kamera çalışıyor olmalı.
#   ~/dobot-cell/work/canli/ikiz_baslat.sh        # rviz2 yoksa önce kurar (konteyner yeniden yaratılınca gider)
set -e
docker exec hucre bash -c "test -x /opt/ros/humble/bin/rviz2 || ls /opt/ros/humble/lib/rviz2/rviz2 >/dev/null 2>&1" || \
  docker exec hucre bash -c "apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends ros-humble-rviz2"
docker exec hucre pkill -x rviz2 || true
docker exec hucre pkill -f robot_state_publisher || true
docker exec hucre pkill -f ikiz_rviz.py || true
sleep 1
# kol modeli vantuzlu (xacro tool:=suction_cup); eklem açıları sürücünün /joint_states'inden
docker exec -d hucre bash -c 'source /cell_ws/install/setup.bash; ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro /cell_ws/install/dobot_description/share/dobot_description/model/magician_standalone.urdf.xacro tool:=suction_cup)" > /canli/rsp.log 2>&1'
docker exec -d -w /canli hucre bash -c "source /cell_ws/install/setup.bash; python3 /canli/ikiz_rviz.py > /canli/ikiz.log 2>&1"
DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority xhost +local: >/dev/null
sleep 3
docker exec -d -e DISPLAY=:1 -e QT_X11_NO_MITSHM=1 hucre bash -c "source /cell_ws/install/setup.bash; rviz2 -d /canli/hucre.rviz > /canli/rviz.log 2>&1"
echo "RViz canlı ikiz başladı (ekran :1). Durdurmak: docker exec hucre pkill -x rviz2; docker exec hucre pkill -f ikiz_rviz.py"
