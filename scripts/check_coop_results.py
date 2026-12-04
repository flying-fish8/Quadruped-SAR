#!/usr/bin/env python3
"""Cross-check archived cooperative runs using pose, event and radio logs."""
import argparse
import csv
import gzip
import json
import math
from pathlib import Path

ROBOTS = ("sduog-a", "sduog-b")
GRID_ALPHABET = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_"


def csv_rows(folder, filename):
    path = folder / filename
    stream = path.open() if path.exists() else gzip.open(str(path) + ".gz", "rt")
    with stream:
        return list(csv.DictReader(stream))


def grid_coverage(packet):
    grid = packet.split()[-1]
    return {2*i + bit for i, c in enumerate(grid) for bit in (0, 1)
            if GRID_ALPHABET.index(c) & (4 << (3*bit))}


def verify(folder):
    run = json.loads((folder / "run.json").read_text())
    report = json.loads((folder / "report.json").read_text())
    assert run["status"] == "finished" and run["returncode"] == 0 and report["passed"]
    poses = {r: csv_rows(folder / r, "pose.csv") for r in ROBOTS}
    radios = {r: csv_rows(folder / r, "radio.csv") for r in ROBOTS}
    xys = {r: [(float(p["x"]), float(p["y"])) for p in poses[r]] for r in ROBOTS}
    assert len(xys[ROBOTS[0]]) == len(xys[ROBOTS[1]])
    separation = min(math.dist(a,b) for a,b in zip(*xys.values()))
    assert math.isclose(separation,report["min_separation_m"],abs_tol=1e-8)
    assert separation >= .9
    cover = []
    for sender, receiver in (ROBOTS, ROBOTS[::-1]):
        sent = [p["packet"] for p in radios[sender] if p["direction"] == "tx"]
        received = [p["packet"] for p in radios[receiver] if p["direction"] == "rx"]
        sent_packets = set(sent)
        assert all(p in sent_packets for p in received)
        assert len(received) == report["links"][f"{sender}->{receiver}"]["received"]
        events = csv_rows(folder/sender,"rescue-events.csv")
        local_confirmations = [p for p in events if p["event"] == "confirmed"]
        physical = [c for c in report["confirmations"] if c["robot"] == sender]
        assert sorted(int(p["id"]) for p in local_confirmations) == sorted(c["track"] for c in physical)
        cover.append(grid_coverage(sent[-1]))
    assert len({p["victim"] for p in report["confirmations"]}) == report["victims_total"]
    return dict(joint_coverage=report["joint_coverage"], min_separation_m=separation,
                coverage_union_cells=len(cover[0]|cover[1]),
                coverage_overlap_cells=len(cover[0]&cover[1]),
                confirmed_unique=report["confirmed_unique"],
                simulation_time_s=report["simulation_time_s"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    print(json.dumps(verify(parser.parse_args().folder), indent=2))
