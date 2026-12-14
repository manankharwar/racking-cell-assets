"""Play a planned trajectory with the arm's timestamped streaming API (sim-time exact), firing gripper
events between batches and prop reveals from a sim-time watcher. Optionally records an episode.

usage: python runner2.py traj.json cycle1 [--episode ID] [--cams a,b,c] [--limit SECONDS]
"""
import argparse
import asyncio
import json
import math
import sys
import time
from datetime import timedelta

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
    ap.add_argument("--cams", default="hero-cam,close-cam,close2-cam")
    ap.add_argument("--limit", type=float, default=0)
    a = ap.parse_args()
    plan = json.load(open(a.traj))[a.cycle]
    Q, rate, events = plan["q"], plan["rate"], plan["events"]
    if a.limit:
        Q = Q[: int(a.limit * rate)]
        events = [e for e in events if e["t"] < a.limit]
    r = await connect()
    world = Generic.from_robot(r, "sim-world")
    arm = Arm.from_robot(r, "arm")
    grip = Gripper.from_robot(r, "gripper")
    log = {"cycle": a.cycle, "events": [], "batches": [], "wall": time.time()}

    async def simt():
        return float((await world.do_command({"command": "status"}))["sim_time"])

    await world.do_command({"command": "reset"})
    await asyncio.sleep(2)
    await grip.open()
    for p in PROPS:
        await world.do_command({"command": "set_prop_pose", "prop": p, "position": HIDE, "orientation_wxyz": [1, 0, 0, 0]})
    await arm.move_to_joint_positions(JointPositions(values=[math.degrees(x) for x in Q[0]]))
    await asyncio.sleep(1.0)

    # split into batches at blocking events (grab / open)
    blocking = [e for e in events if e["do"] in ("grab", "open")]
    cuts = [int(round(e["t"] * rate)) for e in blocking] + [len(Q) - 1]
    batches, s = [], 0
    for k, c in enumerate(cuts):
        batches.append((s, c, blocking[k] if k < len(blocking) else None))
        s = c
    shows = [e for e in events if e["do"] == "show"]
    others = [e for e in events if e["do"] not in ("grab", "open", "show")]

    if a.episode:
        cams = a.cams.split(",")
        tb = await simt()
        res = await world.do_command({
            "command": "start_episode", "output_dir": a.out, "episode_id": a.episode, "seed": 0,
            "task": f"masking demo {a.cycle}", "arm": "arm", "gripper": "gripper",
            "fixed_camera": cams[0], "fixed_camera_2": cams[1] if len(cams) > 2 else "", "wrist_camera": cams[-1],
            "target": {"prop_name": "vise_part", "position_m": BORE, "rotation_wxyz": [1, 0, 0, 0]},
        })
        log["episode_start"] = {"before": tb, "after": await simt(), "result": str(res)[:300]}

    batch_start_sim = {}
    done_q: asyncio.Queue = asyncio.Queue()

    async def gen():
        for k, (i0, i1, ev) in enumerate(batches):
            pts = []
            for i in range(i0 if k == 0 else i0 + 1, i1 + 1):
                pts.append(Arm.TrajectoryPoint(time=timedelta(seconds=i / rate), positions=[math.degrees(x) for x in Q[i]]))
            batch_start_sim[k] = await simt()
            log["batches"].append({"k": k, "i0": i0, "i1": i1, "plan_t0": i0 / rate, "sim_start": batch_start_sim[k]})
            yield pts
            await done_q.get()
            if ev is not None:
                ok = await (grip.grab() if ev["do"] == "grab" else grip.open())
                log["events"].append({**ev, "sim": await simt(), "ok": ok})

    def plan_to_sim(tp):
        # find the batch holding plan time tp
        for k in sorted(batch_start_sim, reverse=True):
            b = log["batches"][k]
            if tp >= b["plan_t0"]:
                return batch_start_sim[k] + (tp - b["plan_t0"])
        return None

    async def watcher():
        pend = sorted(shows + others, key=lambda e: e["t"])
        while pend:
            now = await simt()
            while pend:
                ts = plan_to_sim(pend[0]["t"])
                if ts is None or ts > now:
                    break
                e = pend.pop(0)
                if e["do"] == "show":
                    await world.do_command({"command": "set_prop_pose", "prop": e["prop"], "position": BORE, "orientation_wxyz": [1, 0, 0, 0]})
                log["events"].append({**e, "sim": await simt(), "sim_planned": ts})
            await asyncio.sleep(0)

    wt = asyncio.create_task(watcher())
    async for _ in arm.move_through_joint_positions_streamed(gen()):
        done_q.put_nowait(1)
    await asyncio.sleep(0.3)
    wt.cancel()
    log["sim_end"] = await simt()
    if a.episode:
        log["episode_stop"] = await world.do_command({"command": "stop_episode", "outcome": "success"})
    log["wall_s"] = round(time.time() - log["wall"], 1)
    json.dump(log, open(f"/root/yc/run2_{a.cycle}_{a.episode or 'dry'}.json", "w"), indent=1, default=str)
    print("done", log["wall_s"], len(log["events"]))
    await r.close()


asyncio.run(main())
