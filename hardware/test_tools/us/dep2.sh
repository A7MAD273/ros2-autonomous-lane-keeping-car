I=/tmp/v4ws/install
for n in lane_detector autonomous_driver obstacle_detector; do for f in $I/amr_ackermann_sim/lib/amr_ackermann_sim/$n $I/amr_ackermann_sim/lib/amr_ackermann_sim/$n.py; do [ -e $f ] && cp /tmp/v4/us/mix_sim/scripts/$n.py $f && chmod +x $f && echo $f; done; done
cp /tmp/v4/us/mix_sim/config/parameters.yaml $I/amr_ackermann_sim/share/amr_ackermann_sim/config/parameters.yaml
cp /tmp/v4/hw/config/hardware.yaml $I/amr_ackermann_hw/share/amr_ackermann_hw/config/hardware.yaml
sed "s/\"t1\":0.3,\"t2\":0.3/\"t1\":$1,\"t2\":$1/; s/\"task\":2/\"task\":$2/" /tmp/v4/e2e4.sh > /tmp/v4/us/e2e_run.sh
