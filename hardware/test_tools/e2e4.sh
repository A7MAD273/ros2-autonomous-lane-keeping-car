source /tmp/ws/env.sh; source /tmp/v4ws/install/setup.bash; export ROS_DOMAIN_ID=87 HOME=/tmp/v4home PYTHONUNBUFFERED=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
echo '"home"' > $HOME/.amr/track.json
python /tmp/v4/fake_car4.py > /tmp/v4/car4.log 2>&1 & C=$!
sleep 4
ros2 launch amr_ackermann_hw robot.launch.py camera:=false port:=$(cat /tmp/v4/pty4) > /tmp/v4/launch4.log 2>&1 & L=$!
sleep 9; u=http://127.0.0.1:8080
curl -s --noproxy '*' -X POST -d '{"t1":0.3,"t2":0.3}' $u/api/speeds; curl -s --noproxy '*' -X POST -d '{"task":2}' $u/api/task
sleep 19; kill -TERM $(pgrep -f "/tmp/v4ws/install") $L $C
