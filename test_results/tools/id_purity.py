"""Identity quality of a scored flight (evaluate_detections.py output): does one track id ever follow two
different real entities (wrong merge), and how many ids does each entity get (fragmentation)?
usage: id_purity.py <flight.eval.json> [more.json ...]"""
import collections, json, sys
for path in sys.argv[1:]:
    d = json.load(open(path))
    by, ent = collections.defaultdict(set), collections.defaultdict(set)
    for m in d["detections"]:
        if m.get("match"):
            by[m["id"]].add(m["match"]); ent[m["match"]].add(m["id"])
    mixed = {i: sorted(s) for i, s in by.items() if len(s) > 1}
    span = max((m["stamp"] for m in d["detections"]), default=0) - min((m["stamp"] for m in d["detections"]), default=0)
    print(f"{path}: {len(by)} ids over {span:.0f} s, wrong merges (id on 2+ entities): {len(mixed)} {mixed if mixed else ''}; "
          f"ids per entity mean {sum(len(s) for s in ent.values()) / max(len(ent), 1):.1f}, max {max((len(s) for s in ent.values()), default=0)}")
