"""Observe the dual SDUog commissioning run and verify both radio directions."""
from bisect import bisect_right
import csv
import json
import math
import os
from pathlib import Path

from controller import Supervisor

IDS = ("sduog-a", "sduog-b")
DURATION = 40.0
MIN_SEPARATION = 0.9


def read_csv(folder, name):
    with (folder / name).open() as f:
        return list(csv.DictReader(f))


def angle_delta(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def verify_link(sender, sent_log, receiver, received_log, samples, truth, errors, duration, cooperative):
    prefix = f"{sender} -> {receiver}"
    sent = [row["packet"] for row in sent_log if row["direction"] == "tx"]
    received = [row for row in received_log if row["direction"] == "rx"]
    delivered = [row["packet"] for row in received]
    sent_set = set(sent)
    if any(packet not in sent_set for packet in delivered) or len(set(delivered)) != len(delivered):
        errors.append(f"{prefix}: missing transmit evidence or duplicate delivery")
    ages, pose_errors, yaw_errors, sequences, receive_times = [], [], [], [], []
    states, matched_clues = set(), set()
    clue_packets = grid_packets = frontier_packets = victim_packets = 0
    for row in received:
        version, identity, seq, t, x, y, yaw, state, count, *clues = row["packet"].split()
        t = float(t)
        count = int(count)
        if cooperative:
            claim, gx, gy, cost, grid = clues[count*5:]
            clues = clues[:count*5]
            if len(grid) != 5712 or claim not in ("N", "F", "V"):
                raise ValueError("Invalid shared grid or claim")
            grid_packets += any(cell != "A" for cell in grid)
            frontier_packets += claim == "F"
            victim_packets += claim == "V"
        if version != ("SAR2" if cooperative else "SAR1") or identity != sender or len(clues) != count * 5:
            raise ValueError("Invalid radio packet in receiver log")
        rx = float(row["time"])
        receive_times.append(rx)
        sequences.append(int(seq))
        ages.append(rx - t)
        sample = samples[min(len(samples)-1,max(0,round(t*10)-1))]
        pose_errors.append(math.dist((float(x), float(y)), (sample["x"], sample["y"])))
        yaw_errors.append(angle_delta(float(yaw), sample["yaw"]))
        states.add(state)
        clue_packets += bool(count)
        for k in range(0, len(clues), 5):
            track, cx, cy, seen, confirmed = clues[k:k + 5]
            if float(seen) > t or int(confirmed) not in (0, 1):
                raise ValueError("Invalid clue fields in receiver log")
            if any(math.dist((float(cx), float(cy)), point) < .75 for point in truth):
                matched_clues.add(int(track))

    max_age = max(ages, default=0)
    max_pose_error = max(pose_errors, default=0)
    max_yaw_error = max(yaw_errors, default=0)
    times = [0, *receive_times, duration]
    max_gap = max(b - a for a, b in zip(times, times[1:]))
    delivery = len(received) / max(1, len(sent))
    if len(sent) < 70 or delivery < .95 or min(ages, default=0) < 0 or max_age > .6 or max_gap > 1.5:
        errors.append(f"{prefix}: insufficient or stale updates")
    if sequences != sorted(set(sequences)) or max_pose_error > .07 or max_yaw_error > .14:
        errors.append(f"{prefix}: state stream disagrees with independent physical samples")
    if len(states) < 2 or not matched_clues:
        errors.append(f"{prefix}: no task transition or no usable red marker clue delivered")
    if cooperative and (not grid_packets or not frontier_packets or not victim_packets):
        errors.append(f"{prefix}: missing map, frontier or victim claim traffic")
    return dict(grid_packets=grid_packets, frontier_packets=frontier_packets, victim_packets=victim_packets, sent=len(sent), received=len(received), delivery=delivery, max_age_s=max_age,
                max_gap_s=max_gap, max_pose_error_m=max_pose_error, max_yaw_error_rad=max_yaw_error,
                states=sorted(states), clue_packets=clue_packets, matched_local_track_ids=sorted(matched_clues))


def main():
    s = Supervisor()
    if "QUADRUPED_RESULTS" not in os.environ:
        while s.step(int(s.getBasicTimeStep())) != -1:
            pass
        return
    output = Path(os.environ["QUADRUPED_RESULTS"])
    robots = dict(zip(IDS, (s.getFromDef("SDUOG_A"), s.getFromDef("SDUOG_B"))))
    if any(node is None or node.getField("name").getSFString() != name for name, node in robots.items()):
        raise RuntimeError("Team world is missing a distinct SDUog identity")
    truth = []
    children = s.getRoot().getField("children")
    for i in range(children.getCount()):
        node = children.getMFNode(i)
        if node.getTypeName() == "Victim":
            truth.append(node.getPosition()[:2])

    samples = {name: [] for name in IDS}
    min_separation = math.inf
    cooperative = os.environ.get("QUADRUPED_MODE") == "coop"
    duration = 360.0 if cooperative else DURATION
    missions, confirmed = {}, {}
    idle_since = None
    dt = int(s.getBasicTimeStep())
    while s.step(dt) != -1:
        t = s.getTime()
        if round(t * 1000) % 100:
            continue
        for name, node in robots.items():
            x, y, z = node.getPosition()
            r = node.getOrientation()
            samples[name].append(dict(t=t, x=x, y=y, z=z, roll=math.atan2(r[7], r[8]),
                                      pitch=math.asin(max(-1, min(1, -r[6]))), yaw=math.atan2(r[3], r[0]),
                                      high_contacts=sum(p.point[2] > .13 for p in node.getContactPoints(True)) if t > 2 else 0))
        a, b = (samples[name][-1] for name in IDS)
        min_separation = min(min_separation, math.hypot(a["x"] - b["x"], a["y"] - b["y"]))
        if cooperative and round(t*1000)%200==0:
            for name in IDS:
                try:
                    mission=json.loads((output/name/"rescue.json").read_text())
                except (OSError,ValueError):
                    continue
                missions[name]=mission
                for v in mission["victims"]:
                    key=(name,v["id"])
                    if not v["confirmed"] or key in confirmed:
                        continue
                    estimate=(v["x"],v["y"])
                    nearest=min(range(len(truth)),key=lambda i:math.dist(estimate,truth[i]))
                    p=samples[name][-1]
                    window=samples[name][-15:]
                    drift=max(math.dist((q["x"],q["y"]),(window[0]["x"],window[0]["y"])) for q in window)
                    confirmed[key]=dict(robot=name, track=v["id"], t=t, victim=nearest,
                                        error_m=math.dist(estimate,truth[nearest]),
                                        physical_range_m=math.dist((p["x"],p["y"]),truth[nearest]), drift_m=drift)
            idle=len(missions)==2 and all(m["state"]=="team_idle" for m in missions.values())
            idle_since=(idle_since if idle_since is not None else t) if idle else None
            if idle_since is not None and t-idle_since>=3:
                break
        if t >= duration:
            break
    else:
        return

    errors, metrics, radios = [], {}, {}
    if min_separation < MIN_SEPARATION:
        errors.append("Robots did not maintain separation in the commissioning course")
    for name, rows in samples.items():
        folder = output / name
        folder.mkdir(exist_ok=True)
        with (folder / "pose.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        live = [p for p in rows if p["t"] > 2]
        distance = sum(math.hypot(a["x"]-b["x"], a["y"]-b["y"]) for a, b in zip(live, live[1:]))
        displacement = max(math.hypot(p["x"] - live[0]["x"], p["y"] - live[0]["y"]) for p in live)
        tilt = max(max(abs(p["roll"]), abs(p["pitch"])) for p in live)
        height = min(p["z"] for p in live)
        contacts = sum(p["high_contacts"] for p in live)
        metrics[name] = dict(distance_m=distance, displacement_m=displacement, max_tilt_rad=tilt,
                             min_height_m=height, high_contacts=contacts)
        if displacement < .5 or tilt > .75 or height < .19 or contacts:
            errors.append(f"{name}: insufficient motion, unsafe pose or high obstacle contact")
        try:
            nav = read_csv(folder, "navigation.csv")
            mission = json.loads((folder / "rescue.json").read_text())
            radios[name] = read_csv(folder, "radio.csv")
            nav_times = [float(row["t"]) for row in nav]
            tracking = [row for row in nav if int(row["path_points"]) > 0]
            metrics[name].update(scans=int(nav[-1]["scans"]), plans=int(nav[-1]["plans"]),
                                 path_samples=len(tracking), local_tracks=len(mission["victims"]),
                                 task_state=mission["state"], task_states=sorted({row["state"] for row in nav}))
            if (float(nav[-1]["t"]) < t - .3 or int(nav[-1]["scans"]) < 300 or
                    len(tracking) < 10 or not mission["victims"] or
                    any(row["state"] in ("fault", "sensor_stop", "motion_blocked", "search_blocked") for row in nav)):
                errors.append(f"{name}: insufficient independent sensing, navigation or task evidence")
            if cooperative:
                stats={k:mission[k] for k in ("peak_map_cells","peak_coverage_cells","claim_conflicts","peer_wait_samples")}
                metrics[name].update(stats, exploration_goals=mission["exploration_goals"])
                if not stats["peak_map_cells"] or not stats["peak_coverage_cells"] or not mission["exploration_goals"]:
                    errors.append(f"{name}: no actual fused map/coverage or assigned frontiers")
            for i, p in enumerate(live if not cooperative else []):
                if p["t"] < 17:
                    continue
                frame = nav[max(0, bisect_right(nav_times, p["t"]) - 1)]
                if frame["state"] in ("approaching", "exploring", "replanning"):
                    window = live[max(0, i-149):i+1]
                    if (max(math.hypot(q["x"]-p["x"], q["y"]-p["y"]) for q in window) < .08
                            and max(angle_delta(q["yaw"], p["yaw"]) for q in window) < .35):
                        errors.append(f"{name}: no physical progress for 15 s during navigation")
                        break
        except (OSError, ValueError, KeyError, IndexError) as e:
            errors.append(f"{name}: missing or invalid controller evidence ({e})")

    links = {}
    if len(radios) == 2:
        for sender, receiver in (IDS, IDS[::-1]):
            try:
                links[f"{sender}->{receiver}"] = verify_link(sender, radios[sender], receiver, radios[receiver],
                                                             samples[sender], truth, errors, t, cooperative)
            except (ValueError, KeyError, IndexError) as e:
                errors.append(f"{sender}->{receiver}: {e}")
    extra = {}
    if cooperative:
        valid=[c for c in confirmed.values() if c["error_m"]<.45 and .55<c["physical_range_m"]<1.55 and c["drift_m"]<.08]
        unique={c["victim"] for c in valid}
        reach=set().union(*(m["reachable_cells"] for m in missions.values()))
        coverage=set().union(*(m["covered"] for m in missions.values()))
        ratio=len(reach & coverage)/max(1,len(reach))
        if len(unique)!=len(truth) or len(confirmed)!=len(truth) or len(valid)!=len(truth):
            errors.append("Incomplete, invalid or duplicate cooperative confirmations")
        if ratio<.90 or idle_since is None or t-idle_since<3:
            errors.append("Cooperative exploration not complete")
        extra=dict(victims_total=len(truth), confirmed_unique=len(unique), confirmations=list(confirmed.values()),
                   joint_reachable=len(reach), joint_coverage=ratio, team_idle=idle_since is not None)
    report = dict(passed=not errors, errors=errors, world=Path(s.getWorldPath()).name,
                  simulation_time_s=t, robots=metrics, min_separation_m=min_separation, links=links,
                  scope="cooperative mission" if cooperative else "40-second dual robot commissioning", **extra)
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print("[M2]", json.dumps(report), flush=True)
    if os.environ.get("QUADRUPED_HOLD_VIEW") == "1":
        s.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
        while s.step(dt) != -1:
            pass
    else:
        s.simulationQuit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
