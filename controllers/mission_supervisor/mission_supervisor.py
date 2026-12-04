"""Common physical criteria for matched full searches and traffic fixtures."""
import csv
import json
import math
import os
from pathlib import Path

from controller import Supervisor

MIN_SEPARATION = .90
COVERAGE_REQUIRED = .90
SEARCH_LIMIT = 360.0
ENCOUNTER_LIMIT = 125.0
GOALS = {"sduog-a": (3.4, 0), "sduog-b": (-3.4, 0)}


def xy(p):
    return p["x"], p["y"]


def task_state(folder):
    try:
        return json.loads((folder / "rescue.json").read_text())
    except (OSError, ValueError):
        return None


def confirmation(name, marker, truth, samples):
    estimate = marker["x"], marker["y"]
    match = min(range(len(truth)), key=lambda i: math.dist(estimate, truth[i]), default=None)
    error = math.dist(estimate, truth[match]) if match is not None else None
    actual = math.dist(xy(samples[-1]), truth[match]) if match is not None else None
    window = samples[-15:]
    drift = max(math.dist(xy(p), xy(window[0])) for p in window)
    valid = match is not None and error < .45 and .55 < actual < 1.55 and drift < .08
    return dict(robot=name, track=marker["id"], truth=match, t=samples[-1]["t"], estimate=estimate,
                error_m=error, distance_m=actual, drift_m=drift, valid=valid)


def get_events(folder):
    try:
        with (folder / "rescue-events.csv").open() as f:
            return list(csv.DictReader(f))
    except OSError:
        return []


def terminal_search(missions, expected):
    return len(missions) == expected and all(
        r["state"] == "team_idle" or r.get("unavailable", False) for r in missions.values()
    )


def main():
    supervisor = Supervisor()
    dt = int(supervisor.getBasicTimeStep())
    if "QUADRUPED_RESULTS" not in os.environ:
        while supervisor.step(dt) != -1:
            pass
        return
    output = Path(os.environ["QUADRUPED_RESULTS"])
    mode = os.environ["QUADRUPED_MODE"]
    encounter = os.environ.get("QUADRUPED_ENCOUNTER")
    handoff = "QUADRUPED_STOP_A" in os.environ
    fleet_case = os.environ.get("QUADRUPED_FLEET_CASE")
    recovery = None
    if fleet_case in ("recovery-open", "recovery-blocked", "disaster-recovery", "recovery-side-single", "recovery-side-double"):
        from recovery_trial import RecoveryTrial
        recovery = RecoveryTrial(fleet_case,supervisor)
    require_handoff = handoff or bool(recovery and recovery.blocked)
    ids = tuple(os.environ["QUADRUPED_ROSTER"].split()) if fleet_case else (
        ("sduog-a",) if mode == "rescue" else ("sduog-a", "sduog-b"))
    robots = {name: supervisor.getFromDef(name.upper().replace("-", "_")) for name in ids}
    if any(robot is None for robot in robots.values()):
        raise ValueError("World is missing a robot from the validation roster")
    wheel = set(n for n, node in robots.items() if node.getTypeName() == "SarRosbot")
    disaster = None
    rib_cases = ("disaster-rough", "disaster-showcase", "disaster-quake")
    if fleet_case in ("disaster", "disaster-recovery", *rib_cases):
        from disaster_trial import DisasterTrial
        disaster = DisasterTrial(supervisor, robots, wheel, fleet_case in rib_cases)
    deck_trial=None
    if fleet_case=="active-step":
        deck=supervisor.getFromDef("ACTIVE_DECK")
        center=deck.getPosition()
        size=deck.getField("size").getSFVec3f()
        deck_trial={"edge":center[0]-size[0]/2,"top":center[2]+size[2]/2,
                    "feet":[robots["sduog-a"].getFromProtoDef(f"SKILL_{leg}_FOOT") for leg in ("FL","FR","RL","RR")]}
        if not all(deck_trial["feet"]):
            raise RuntimeError("Step rescue requires physical foot observations")
    min_peers = {(a,b): math.inf for i,a in enumerate(ids) for b in ids[i+1:]}
    goals = {n:tuple(map(float,os.environ[f"QUADRUPED_GOAL_{i}"].split())) for i,n in enumerate(ids)} if fleet_case and encounter else GOALS
    directories = {name: output if mode == "rescue" else output/name for name in ids}
    truth = []
    children = supervisor.getRoot().getField("children")
    for i in range(children.getCount()):
        node = children.getMFNode(i)
        if node.getTypeName() == "Victim":
            truth.append(tuple(node.getPosition()[:2]))

    samples = {name: [] for name in ids}
    reports, missions = {}, {}
    all_confirmed_at = None
    near_goal_since = None
    done = False
    min_separation = None
    limit = 28.0 if encounter=="step-probe" else ENCOUNTER_LIMIT if encounter else SEARCH_LIMIT
    while supervisor.step(dt) != -1:
        t = supervisor.getTime()
        if recovery:
            leg=robots["sduog-a"]
            # The integrated recovery pulse is applied in the flat entry bay.
            # The robot continues to use only its own devices during disturbance.
            if fleet_case!="disaster-recovery" or recovery.start is not None or leg.getPosition()[0]<-1.32:
                recovery.disturb(t,leg,missions.get("sduog-a"))
        if round(t * 1000) % 100:
            continue
        for name, robot in robots.items():
            x, y, z = robot.getPosition()
            rotation = robot.getOrientation()
            contacts=robot.getContactPoints(True) if t>2 else ()
            row=dict(t=t,x=x,y=y,z=z,roll=math.atan2(rotation[7],rotation[8]),
                pitch=math.asin(max(-1,min(1,-rotation[6]))),yaw=math.atan2(rotation[3],rotation[0]),
                high_contacts=sum(c.point[2] > (.065 if name in wheel else .13) for c in contacts))
            if deck_trial and name=="sduog-a":
                feet=[foot.getPosition() for foot in deck_trial["feet"]]
                row["rear_x_min"]=min(foot[0] for foot in feet[2:])
                row["rear_z_min"]=min(foot[2] for foot in feet[2:])
                row["rear_deck_support"]=all(
                    toe[0]>deck_trial["edge"]+.014 and toe[2]>deck_trial["top"]+.018
                    and any(math.dist(c.point,toe)<.04 for c in contacts)
                    for toe in feet[2:])
                row["nonfoot_contact"]=any(all(math.dist(c.point,toe)>=.041 for toe in feet) for c in contacts)
            if disaster:
                disaster.sample(name,row,rotation,contacts)
            samples[name].append(row)
        for (a,b),prev in min_peers.items():
            separation = math.dist(xy(samples[a][-1]),xy(samples[b][-1]))
            min_peers[a,b]=min(prev,separation)
        if min_peers:
            min_separation=min(min_peers.values())
        if encounter:
            terminal = t>=25. if encounter=="step-probe" else all(
                math.dist(xy(samples[name][-1]), goals[name]) < .28 for name in ids)
        else:
            if round(t*1000) % 200:
                continue
            for name in ids:
                mission = task_state(directories[name])
                if mission is None:
                    continue
                missions[name] = mission
                for marker in mission["victims"]:
                    key = (name, marker["id"])
                    if marker["confirmed"] and key not in reports:
                        reports[key] = confirmation(name,marker,truth,samples[name])
            seen = {r["truth"] for r in reports.values() if r["valid"]}
            if all_confirmed_at is None and len(seen) == len(truth):
                all_confirmed_at = t
            terminal = terminal_search(missions, len(ids))
        near_goal_since = (near_goal_since if near_goal_since is not None else t) if terminal else None
        done = near_goal_since is not None and t-near_goal_since >= 3
        if done or t >= limit:
            break
    else:
        return

    errors = []
    if not done:
        errors.append("Mission did not reach its terminal state within the common limit")
    if min_separation is not None and min_separation < MIN_SEPARATION:
        errors.append("Peer separation below 0.90 m")
    pose_metrics, events = {}, {}
    for name,directory in directories.items():
        directory.mkdir(exist_ok=True)
        rows = samples[name]
        with (directory/"pose.csv").open("w",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        live = [r for r in rows if r["t"]>2]
        tilt=max(max(abs(r["roll"]),abs(r["pitch"])) for r in live)
        height=min(r["z"] for r in live)
        contact=sum(r["high_contacts"] for r in live)
        length=sum(math.dist(xy(a),xy(b)) for a,b in zip(live,live[1:]))
        pose_metrics[name]=dict(distance_m=length, high_contacts=contact, max_tilt_rad=tilt,
                                min_height_m=height, finish=xy(rows[-1]))
        if fleet_case:
            pose_metrics[name].update(type="wheeled" if name in wheel else "legged",
                observed_speed_max_m_s=max(math.dist(xy(a),xy(b))/(b["t"]-a["t"]) for a,b in zip(live,live[1:])),
                furthest_x=max(r["x"] for r in live))
        events[name]=get_events(directory)
        ordinary = live
        if recovery and name=="sduog-a":
            exempt=recovery.evaluation_window(events[name],live,errors)
            named_times={row["t"] for row in exempt}
            ordinary=[row for row in live if row["t"] not in named_times]
            pose_metrics[name]["disturbance_pose_samples"]=len(exempt)
        if disaster:
            ordinary=disaster.crossings(name,live,events[name],ordinary,errors)
        if contact or any(max(abs(r["roll"]),abs(r["pitch"]))>.75 or
                          r["z"]<(-.05 if name in wheel else .19) for r in ordinary):
            errors.append(name+": high obstacle contact or unsafe physical pose")

    extra = {}
    if disaster:
        extra["disaster"]=disaster.report(events,errors)
    if recovery:
        extra["recovery"]={"pulse_start_s":recovery.start,"pulse_steps":recovery.pulse_steps,
                           "peak_roll_rad":recovery.peak_roll,"peak_tilt_rad":recovery.peak_tilt,
                           "min_height_m":recovery.lowest,"blocked":recovery.blocked,
                           "events":[e for e in events["sduog-a"] if e["event"].startswith("skill_")]}
        if recovery.side:
            extra['recovery']['side_decision']=recovery.side_decision
    if encounter:
        actions = {n: [e["event"] for e in events[n]] for n in ids}
        if encounter=="step-probe":
            leg_x=pose_metrics["sduog-a"]["furthest_x"]
            wheel_x=pose_metrics["rosbot-c"]["furthest_x"]
            extra["probe"]={"step_front_x":1.05,"legged_furthest_x":leg_x,"wheel_furthest_x":wheel_x}
            if leg_x<1.7 or not .78<wheel_x<1.16:
                errors.append("Missing physical evidence of the expected capability difference")
        elif fleet_case and encounter.startswith("wide"):
            pair = ("sduog-a", "rosbot-c" if encounter=="wide" else "sduog-b")
            if not all("flow_passing" in actions[n] for n in pair):
                errors.append("Both opposing robots must execute the flowing pass")
            overlap = []
            for name in pair:
                moving = None
                periods = []
                for e in events[name]:
                    if e["event"] == "flow_passing":
                        moving=float(e["time"])
                    elif moving is not None and e["event"] in ("traffic_clear","peer_wait","priority_wait","flow_prepare","yielding","traffic_replan"):
                        periods.append((moving,float(e["time"])))
                        moving=None
                overlap.append(periods)
            simultaneous=0.
            for l,h in overlap[0]:
                for m,n in overlap[1]:
                    simultaneous+=max(0.,min(h,n)-max(l,m))
            extra["simultaneous_flow_s"]=simultaneous
            if simultaneous<1.:
                errors.append("No sustained simultaneous flowing pass")
        elif "passing" not in actions["sduog-a"] or not {"yielding","yield_hold","traffic_clear"}.issubset(actions["sduog-b"]):
            errors.append("Missing physical yield/pass/release sequence")
        if encounter == "outage":
            for name in ids:
                stopped = [p for p in samples[name] if 13.5 <= p["t"] <= 16.9]
                drift = max((math.dist(xy(p),xy(stopped[0])) for p in stopped),default=0)
                pose_metrics[name]["outage_drift_m"]=drift
                if "link_wait" not in actions[name] or drift > .08:
                    errors.append(name+": did not stay stopped during the radio outage")
        extra.update(traffic_events=actions)
    else:
        valid=[r for r in reports.values() if r["valid"]]
        unique={r["truth"] for r in valid}
        duplicates=len(valid)-len(unique)
        reach=set().union(*(r["reachable_cells"] for r in missions.values()))
        local=[set(r["local_covered"]) for r in missions.values()]
        covered=set().union(*local)
        common=covered & reach
        overlap=set()
        prior=set()
        for mask in local:
            overlap|=prior & mask
            prior|=mask
        overlap &= reach
        coverage=len(common)/max(1,len(reach))
        if len(unique)!=len(truth) or len(valid)!=len(reports) or duplicates:
            errors.append("Missing, inaccurate or duplicate physical confirmation")
        if coverage<COVERAGE_REQUIRED:
            errors.append("Joint online reachable coverage below 90%")
        sources=("sduog-a",) if require_handoff or not fleet_case else ids
        receivers=ids if fleet_case else ("sduog-b",)
        offers=[dict(e,robot=n) for n in sources for e in events.get(n,[]) if e["event"]=="handoff_offer"]
        accepts=[dict(e,robot=n) for n in receivers for e in events.get(n,[]) if e["event"]=="handoff_accept"]
        completed_handoff=any(
            o["robot"]!=a["robot"] and float(o["time"])<=float(a["time"])
            and o["id"]==a["id"]=="86" and math.dist((float(o["x"]),float(o["y"])),(float(a["x"]),float(a["y"])))<.65
            and any(c["robot"]==a["robot"] and math.dist(c["estimate"],(float(o["x"]),float(o["y"])))<.65
                    and c["t"]>float(a["time"]) for c in valid)
            for o in offers for a in accepts
        )
        if require_handoff and not completed_handoff:
            errors.append("Injected failure did not yield an observed accepted and completed handoff")
        if not require_handoff and any(r.get("unavailable",False) for r in missions.values()):
            errors.append("Unexpected controller unavailable")
        if fleet_case and len(ids)>1:
            extra["shared_map_peak"]={n:m["peak_map_cells"] for n,m in missions.items()}
            extra["shared_coverage_peak"]={n:m["peak_coverage_cells"] for n,m in missions.items()}
            extra["frontier_assignments"]={n:sum(e["event"]=="frontier" for e in ev) for n,ev in events.items()}
            if len(missions)!=len(ids) or any(m["peak_map_cells"]==0 or m["peak_coverage_cells"]==0 for m in missions.values()):
                errors.append("Missing fused occupancy or coverage evidence for a team member")
            if len(ids)==3 and not require_handoff and sum(pose_metrics[n]["distance_m"]>.6 for n in ids)!=3:
                errors.append("At least one robot did not take part in the search")
        if fleet_case in ("terrain","ridge","ridge-ramp"):
            deck_confirmations=[r["robot"] for r in valid if truth[r["truth"]][0]>3.]
            low_markers=[r["robot"] for r in valid if truth[r["truth"]][0]<0.]
            extra["terrain"]={"deck_confirmations":deck_confirmations,"flat_confirmations":low_markers}
            if not deck_confirmations or any(n in wheel for n in deck_confirmations) or not any(n in wheel for n in low_markers):
                errors.append("Missing capability-specific confirmations")
            wheel_limit=1.46 if fleet_case=="terrain" else -.25
            if not any(pose_metrics[n]["furthest_x"]>2. for n in ids if n not in wheel) or pose_metrics["rosbot-c"]["furthest_x"]>wheel_limit:
                errors.append("Missing safe differentiation on the observed terrain course")
        if deck_trial:
            leg_events={}
            for event in events["sduog-a"]:
                leg_events.setdefault(event["event"],float(event["time"]))
            start=leg_events.get("active_step_policy")
            finish=leg_events.get("active_step_passed")
            supported=next((r["t"] for r in samples["sduog-a"]
                            if start is not None and finish is not None and start<r["t"]<finish
                            and r["rear_deck_support"]),None)
            anomaly=sum(r["nonfoot_contact"] for r in samples["sduog-a"] if start is not None and
                        r["t"]>=start and (finish is None or r["t"]<=finish))
            high=[r for r in valid if truth[r["truth"]][0]>deck_trial["edge"]]
            flat=[r for r in valid if truth[r["truth"]][0]<deck_trial["edge"]]
            wheel_x=pose_metrics["rosbot-c"]["furthest_x"]
            extra["active_step"]={"detected_at_s":leg_events.get("observed_active_step"),
                                  "policy_start_s":start,"rear_deck_support_s":supported,
                                  "policy_handoff_s":finish,"physical_step_height_m":deck_trial["top"],
                                  "physical_step_edge_x_m":deck_trial["edge"],
                                  "nonfoot_contact_samples":anomaly,
                                  "wheel_furthest_x_m":wheel_x,"deck_confirmations":[r["robot"] for r in high],
                                  "flat_confirmations":[r["robot"] for r in flat]}
            if (supported is None or anomaly or not high or any(r["robot"]!="sduog-a" or r["t"]<=finish for r in high)
                or not any(r["robot"]=="rosbot-c" for r in flat) or wheel_x>deck_trial["edge"]+.10):
                errors.append("Missing physical step/handoff evidence or heterogeneous confirmation split")
        extra.update(victims_total=len(truth), confirmed_unique=len(unique), all_confirmed_at=all_confirmed_at,
                     confirmations=list(reports.values()), duplicate_confirmations=duplicates,
                     joint_online_coverage=coverage, reachable_cells=sorted(reach),
                     covered_cells=sorted(covered), overlap_m2=len(overlap)*.01,
                     handoff_completed=completed_handoff, handoff_offers=offers,handoff_accepts=accepts)
    if fleet_case:
        extra["fleet_case"]=fleet_case
        extra["pair_minimum_m"]={f"{a}/{b}":value for (a,b),value in min_peers.items()}
    report=dict(passed=not errors,errors=errors,mode=mode,encounter=encounter,handoff_test=handoff,
                simulation_time_s=t,terminal=done,robots=pose_metrics,
                min_separation_m=min_separation,total_distance_m=sum(p["distance_m"] for p in pose_metrics.values()),
                **extra)
    (output/"report.json").write_text(json.dumps(report,indent=2)+"\n")
    print("[M2.3]", "PASS" if report["passed"] else "FAIL", t, errors, flush=True)
    if os.environ.get("QUADRUPED_HOLD_VIEW")=="1":
        supervisor.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
        while supervisor.step(dt) != -1:
            pass
    else:
        supervisor.simulationQuit(0 if report["passed"] else 1)


if __name__=="__main__":
    main()
