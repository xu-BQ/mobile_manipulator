#!/usr/bin/env bash
# 一键复现：抓取 → 底盘搬运 → 放置
#
# 用法：
#   bash tools/demo_pick_place.sh
#
# 脚本假设：工作区在 ~/mobile_manipulator_ws，已 colcon build 过。
# 全程约 3~4 分钟（仿真实时比 1:1，含启动等待）。

# 注意：不能用 set -u。/opt/ros/humble/setup.bash 会引用未定义变量
# （AMENT_TRACE_SETUP_FILES 等），在 nounset 下会把整个脚本打断。
WS=~/mobile_manipulator_ws
PKG=$WS/src/mobile_manipulator
W=$PKG/mobile_manipulator_description/worlds
T=$PKG/tools
LOGPREFIX=/tmp/demo

say() { echo; echo "===== $* ====="; }

say "0/9 清场"
pkill -9 -f "move_group"            2>/dev/null
pkill -9 -f "ign gazebo"            2>/dev/null
pkill -9 -f "gz sim"                2>/dev/null
pkill -9 -f "ros_gz_bridge"         2>/dev/null
pkill -9 -f "parameter_bridge"      2>/dev/null
pkill -9 -f "robot_state_publisher" 2>/dev/null
pkill -9 -f "controller_manager"    2>/dev/null
pkill -9 -f "spawner"               2>/dev/null
pkill -9 -f "ruby"                  2>/dev/null
pkill -9 -f "detector_node"         2>/dev/null
sleep 2
ros2 daemon stop >/dev/null 2>&1
sleep 1

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash" || { echo "【失败】install/setup.bash 不存在 —— 先 colcon build"; exit 1; }
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

say "1/9 起仿真（约 20 s）"
setsid nohup ros2 launch mobile_manipulator_description base_gazebo.launch.py \
    > "$LOGPREFIX-base.log" 2>&1 < /dev/null &
sleep 20
for _ in 1 2 3 4 5 6 7 8 9 10; do
    [ "$(ros2 control list_controllers 2>/dev/null | grep -c active)" -ge 4 ] && break
    sleep 2
done
ros2 control list_controllers

say "2/9 起 MoveIt（约 15 s）"
setsid nohup ros2 launch mobile_manipulator_moveit move_group.launch.py \
    > "$LOGPREFIX-moveit.log" 2>&1 < /dev/null &
sleep 15

say "3/9 摆两张桌子和箱子"
ros2 run ros_gz_sim create -file "$W/grasp_stand.sdf" -name grasp_stand   -x 0.45 -y 0    -z 0.0
ros2 run ros_gz_sim create -file "$W/grasp_stand.sdf" -name grasp_stand_b -x 0.0  -y 1.02 -z 0.0
ros2 run ros_gz_sim create -file "$W/grasp_box.sdf"   -name grasp_box     -x 0.45 -y 0    -z 0.20

say "4/9 起检测节点（约 12 s 等 TF 收敛）"
setsid nohup ros2 run mobile_manipulator_perception detector_node \
    --ros-args -p target_frame:=odom > "$LOGPREFIX-detector.log" 2>&1 < /dev/null &
sleep 12

say "5/9 把箱子写进规划场景 + 张开夹爪"
python3 "$T/scene_box.py" --from-topic --size 0.06,0.06,0.10
python3 "$T/gripper_test.py" --open

say "6/9 视觉驱动抓取（IK → 规划 → 直线下降 → 合拢）"
python3 "$T/arm_move_test.py" --from-topic --above 0.17 --obj-depth 0.06 \
    --ik --cart-to 0.2463 --cart-exec --plan-time 20
python3 "$T/gripper_test.py" --close

say "7/9 抬到搬运高度 0.40 m"
python3 "$T/scene_box.py" --remove
python3 "$T/arm_move_test.py" --cart-only --cart-to 0.40 --cart-exec

say "8/9 底盘搬运：原地转 90°，再走 0.55 m"
python3 "$T/base_move.py" --rotate 90
python3 "$T/base_move.py" --forward 0.55
python3 "$T/gripper_test.py" --watch

say "9/9 放置并验证"
python3 "$T/arm_move_test.py" --cart-only --cart-to 0.2463 --cart-exec
python3 "$T/gripper_test.py" --open
python3 "$T/arm_move_test.py" --cart-only --cart-to 0.377 --cart-exec
python3 "$T/scene_box.py" --from-topic --size 0.06,0.06,0.10

echo
echo "===== 完成。看上面最后的箱心，应在 (0.0, 1.0, 0.17) 附近 ====="
echo "===== 日志：${LOGPREFIX}-base.log / -moveit.log / -detector.log ====="
