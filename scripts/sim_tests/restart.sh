api(){ curl -s -m 30 -X POST -H 'Content-Type: application/json' -d "$1" localhost:8080/api/startup >/dev/null; }
api '{"action":"stop"}'; sleep 12; api '{"action":"start","mode":"sim"}'; sleep 40
python3 $(dirname $0)/scen.py ready
