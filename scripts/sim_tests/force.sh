# S1 -> T2 via dashboard, then S2 forced to serve_T3 (blocked) bypassing the dashboard
cd $(dirname $0)
python3 - <<'P'
import json,urllib.request
r=urllib.request.Request('http://localhost:8080/api/service',json.dumps({'action':'loaded','robot':'serving1','table':'T2'}).encode(),{'Content-Type':'application/json'})
print(json.load(urllib.request.urlopen(r,timeout=10)))
P
for i in $(seq 40); do sleep 1; python3 -c "
import json,urllib.request;d=json.load(urllib.request.urlopen('http://localhost:8080/api/state'));print(d['fleet']['service']['robots']['serving1'].get('state'))" | grep -q at_table && break; done; echo "S1 at T2 $(date +%X)"
cd /home/logan/pinky_serving_ws && source /opt/ros/jazzy/setup.bash; source scripts/sim_env.sh >/dev/null 2>&1
ROS_DOMAIN_ID=48 timeout 8 ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable /tray/loaded std_msgs/msg/String "{data: '{\"table\": \"T3\", \"stop\": \"serve_T3\", \"by\": \"test\", \"t\": $(date +%s)}'}" >/dev/null 2>&1; echo "sent $(date +%X)"
