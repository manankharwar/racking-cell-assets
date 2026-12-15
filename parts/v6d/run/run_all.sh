#!/bin/bash
# Rebuild the demo on a fresh sim host: record both cycles, cut, upload.  usage: run_all.sh <pass> <dataset_id>
set -u
PASS=$1; DS=$2
B=https://raw.githubusercontent.com/manankharwar/racking-cell-assets/e899a06e16b01f5a8283c2680aba72d50cc4e433/parts/v6d/run
mkdir -p /root/yc/episodes /root/yc/assets && cd /root/yc
cat > conn.py <<'EOF'
import json
from viam.robot.client import RobotClient
async def connect():
    c = json.load(open('/etc/viam.json'))['cloud']['api_key']
    opts = RobotClient.Options.with_api_key(api_key=c['key'], api_key_id=c['id'])
    opts.dial_options.disable_webrtc = True
    return await RobotClient.at_address('localhost:8080', opts)
EOF
for f in traj.json runner2.py a.bin e.bin; do curl -sfO $B/$f || { echo "FAIL fetch $f" >> status.log; exit 1; }; done
openssl enc -d -aes-256-cbc -pbkdf2 -in a.bin -out assets.tar -pass pass:$PASS && tar xf assets.tar -C assets
openssl enc -d -aes-256-cbc -pbkdf2 -in e.bin -out assets/edit_yc.py -pass pass:$PASS
PY=/opt/isaac-sim-venv/bin/python
# wait until the world answers
until timeout 20 $PY -c "
import asyncio,sys; sys.path.insert(0,'/root/yc')
from conn import connect
from viam.components.generic import Generic
async def m():
    r=await connect(); s=await Generic.from_robot(r,'sim-world').do_command({'command':'status'}); assert s['booted']; await r.close()
asyncio.run(m())" >/dev/null 2>&1; do sleep 10; done
echo "booted $(date +%T)" >> status.log
$PY runner2.py traj.json cycle2 --episode 000012 --cams hero-cam,wide-cam,close-cam > rec12.log 2>&1; echo "cycle2 $(date +%T) $(tail -1 rec12.log)" >> status.log
$PY runner2.py traj.json cycle1 --episode 000013 > rec13.log 2>&1; echo "cycle1 $(date +%T) $(tail -1 rec13.log)" >> status.log
mkdir -p deliver/yc_demo_video
$PY assets/edit_yc.py assets episodes/000013 run2_cycle1_000013.json episodes/000012 run2_cycle2_000012.json deliver/yc_demo_video/copper_robotics_yc_demo.mp4 > final.log 2>&1
echo "edit $(date +%T) $(tail -1 final.log)" >> status.log
cp episodes/000013/manifest.json deliver/yc_demo_video/manifest.json
cp -r deliver/yc_demo_video deliver/backup_copy
$PY -c "
import asyncio,sys,json; sys.path.insert(0,'/root/yc')
from conn import connect
from viam.components.generic import Generic
async def m():
    r=await connect()
    res=await Generic.from_robot(r,'sim-world').do_command({'command':'upload_episode','path':'/root/yc/deliver/yc_demo_video','upload':{'dataset_id':'$DS','tags':['yc-demo']}})
    print(json.dumps(res,default=str)); await r.close()
asyncio.run(m())" > upload.log 2>&1
echo "upload $(date +%T) $(tail -c 400 upload.log)" >> status.log
echo ALLDONE >> status.log
