"""Play a planned trajectory in the Isaac sim, paced by simulator time, and optionally record an episode.

usage: python runner.py traj.json cycle1 [--episode ID --out DIR] [--no-reset]
Writes run_<cycle>.json with event sim-times relative to the episode start.
"""
import argparse
import asyncio
import json
import math
import sys
import time

sys.path.insert(0, "/root/yc")
from conn import connect  # noqa: E402
from viam.components.arm import Arm  # noqa: E402
from viam.components.generic import Generic  # noqa: E402
from viam.components.gripper import Gripper  # noqa: E402
from viam.proto.component.arm import JointPositions  # noqa: E402

BORE = [0.48, 0.0, 0.785]
HIDE = [0.48, 0.0, -1.0]
PROPS = [f"bead_{k:02d}" for k in range(12)] + ["spot_L", "spot_R"]


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("traj")
    ap.add_argument("cycle")
    ap.add_argument("--episode")
    ap.add_argument("--out", default="/root/yc/episodes")
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--cams", default="hero-cam,close-cam,close2-cam")
    a = ap.parse_args()
    plan = json.load(open(a.traj))[a.cycle]
    Q, rate, events = plan["q"], plan["rate"], plan["events"]
    r = await connect()
    world = Generic.from_robot(r, "sim-world")
    arm = Arm.from_robot(r, "arm")
    grip = Gripper.from_robot(r, "gripper")
    log = {"cycle": a.cycle, "events": [], "wall": time.time()}

    async def simt():
        s = await world.do_command({"command": "status"})
        return float(s["sim_time"])

    if not a.no_reset:
        await world.do_command({"command": "reset"})
        await asyncio.sleep(2)
    await grip.open()
    for p in PROPS:
        await world.do_command({"command": "set_prop_pose", "prop": p, "position": HIDE, "orientation_wxyz": [1, 0, 0, 0]})
    await arm.move_to_joint_positions(JointPositions(values=[math.degrees(x) for x in Q[0]]))
    await asyncio.sleep(1.0)
    if a.episode:
        cams = a.cams.split(",")
        t_before = await simt()
        res = await world.do_command({
            "command": "start_episode", "output_dir": a.out, "episode_id": a.episode, "seed": 0,
            "task": f"masking demo {a.cycle}", "arm": "arm", "gripper": "gripper",
            "fixed_camera": cams[0], "fixed_camera_2": cams[1] if len(cams) > 2 else "", "wrist_camera": cams[-1],
            "target": {"prop_name": "vise_part", "position_m": BORE, "rotation_wxyz": [1, 0, 0, 0]},
        })
        t_after = await simt()
        log["episode_start"] = {"before": t_before, "after": t_after, "result": str(res)[:500]}
    t0 = await simt()
    log["t0"] = t0
    N = len(Q)
    ei = 0
    i = 0
    iters = 0
    while True:
        t = await simt() - t0
        while ei < len(events) and events[ei]["t"] <= t:
            e = events[ei]
            ok = None
            if e["do"] == "grab":
                ok = await grip.grab()
            elif e["do"] == "open":
                await grip.open()
            elif e["do"] == "show":
                await world.do_command({"command": "set_prop_pose", "prop": e["prop"], "position": BORE, "orientation_wxyz": [1, 0, 0, 0]})
            te = await simt() - t0
            log["events"].append({**e, "t_sim": round(te, 3), "ok": ok})
            ei += 1
        i = int(t * rate) + 1
        if i >= N:
            break
        await arm.do_command({"command": "set_joint_targets_radians", "values": Q[i]})
        iters += 1
    await arm.do_command({"command": "set_joint_targets_radians", "values": Q[-1]})
    await asyncio.sleep(0.5)
    log["t_end"] = await simt() - t0
    log["iters"] = iters
    log["wall_s"] = round(time.time() - log["wall"], 1)
    if a.episode:
        res = await world.do_command({"command": "stop_episode", "outcome": "success"})
        log["episode_stop"] = res
    try:
        h = await grip.is_holding_something()
        log["holding_end"] = str(h)
    except Exception as ex:  # noqa: BLE001
        log["holding_end"] = str(ex)
    json.dump(log, open(f"/root/yc/run_{a.cycle}_{a.episode or 'dry'}.json", "w"), indent=1, default=str)
    print("done", log["t_end"], iters, log["wall_s"])
    await r.close()


asyncio.run(main())
