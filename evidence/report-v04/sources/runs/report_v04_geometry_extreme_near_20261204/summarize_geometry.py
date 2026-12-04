from collections import Counter
from pathlib import Path
import json
import numpy as np

out = Path(__file__).resolve().parent
methods = ("box_center", "leg_center", "mlp")

def read(name):
    return [json.loads(x) for x in (out / f"{name}.jsonl").read_text().splitlines()]

def summarize(rows):
    common = [r for r in rows if all(r["result"][m]["error_cm"] is not None for m in methods)]
    metrics = {}
    for m in methods:
        on_common = [r["result"][m]["error_cm"] for r in common]
        all_valid = [r["result"][m]["error_cm"] for r in rows if r["result"][m]["error_cm"] is not None]
        metrics[m] = {
            "valid": len(all_valid),
            "mean_common_cm": float(np.mean(on_common)) if on_common else None,
            "p95_common_cm": float(np.percentile(on_common, 95)) if on_common else None,
            "mean_valid_cm": float(np.mean(all_valid)) if all_valid else None,
            "statuses": dict(Counter(r["result"][m]["status"] for r in rows)),
        }
    pair = [r for r in rows if all(r["result"][m]["error_cm"] is not None for m in ("box_center", "mlp"))]
    pair_metrics = {m: {"mean": float(np.mean([r["result"][m]["error_cm"] for r in pair])),
                        "p95": float(np.percentile([r["result"][m]["error_cm"] for r in pair], 95))}
                    for m in ("box_center", "mlp")} if pair else {}
    return dict(n=len(rows), common=len(common), metrics=metrics, pair_n=len(pair), pair_metrics=pair_metrics)

standing, near = read("standing"), read("near")
assert len(standing) == 384 and len(near) == 1946
assert len({(r["label"], r["episode"]) for r in near}) == 1946
near_output = {}
bounds = {"all": (0, 1.3), "extreme": (.65, .80), "near_2": (.80, .95),
          "near_3": (.95, 1.10), "near_4": (1.10, 1.3)}
for label in ("x", "n"):
    pool = [r for r in near if r["label"] == label]
    near_output[label] = {name: summarize([r for r in pool if lo <= r["forward_m"] < hi])
                          for name, (lo, hi) in bounds.items()}
    assert sum(ex["n"] for name, ex in near_output[label].items() if name != "all") == 973
    near_output[label]["closest_forward"] = min(pool, key=lambda r: r["forward_m"])
    near_output[label]["closest_range"] = min(pool, key=lambda r: r["range_m"])
    near_output[label]["closest_valid"] = {m: min((r for r in pool if r["result"][m]["error_cm"] is not None),
                                                  key=lambda r: r["forward_m"]) for m in methods}
summ = dict(standing={f"{w}_{l}": summarize([r for r in standing if (r["width"], r["label"]) == (w,l)])
                     for w in (320,640) for l in ("x","n")}, near=near_output,
            forward_range_m=[min(r["forward_m"] for r in near),max(r["forward_m"] for r in near)])
(out / "summary.json").write_text(json.dumps(summ, indent=2, allow_nan=False) + "\n", encoding="utf-8")
for family, entries in (("standing", summ["standing"]), *near_output.items()):
    for tag, value in entries.items():
        if not tag.startswith("closest"):
            print(family, tag, value["n"], value["common"], value["pair_n"], value["pair_metrics"], [
                (m, v["valid"], v["mean_common_cm"], v["p95_common_cm"], v["statuses"])
                for m, v in value["metrics"].items()])
        elif tag in ("closest_forward", "closest_range"):
            print(family, tag, value["episode"], value["forward_m"], value["range_m"], value["result"])
print("forward range", summ["forward_range_m"])

