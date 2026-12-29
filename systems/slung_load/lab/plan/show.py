"""Lost flights and mean RMS (cm) of the flights that were not lost: a line for each plan and law, a column for each scenario.   show.py CSV..."""
import csv, sys
from collections import defaultdict
KEYS = "plan law scenario seed lost touch rms max end tmin tmax slack apart tilt saturated power turn".split()
flights = defaultdict(dict)
for name in sys.argv[1:]:
    for row in csv.reader(open(name)):
        r = dict(zip(KEYS, row))
        flights[r["plan"], r["law"]][r["scenario"], r["seed"]] = r
names = []
for f in flights.values():
    names += [s for s, _ in f if s not in names]
names = list(dict.fromkeys(names))
print(f"{'lost/rms(worst) cm':32}" + "".join(f"{n.replace('loop', 'l').replace('hover', 'h'):>15}" for n in names) + f"{'lost':>7}{'power':>7}")
for (plan, law), f in sorted(flights.items(), key=lambda kv: (kv[0][1], kv[0][0])):
    line, lost, power = f"{plan:23}{law:9}", 0, []
    for n in names:
        rows = [r for (s, _), r in f.items() if s == n]
        good = [r for r in rows if r["lost"] == "0"]
        gone = len(rows) - len(good)
        lost += gone
        power += [float(r["power"]) for r in good]
        line += f"{(str(gone) + '/' + format(sum(float(r['rms']) for r in good) / len(good), '.1f') + '(' + format(max(float(r['max']) for r in good), '.0f') + ')') if good else (str(gone) + '/-' if rows else ''):>15}"
    print(line + f"{lost:4}/{len(f):<3}{sum(power) / max(1, len(power)):6.3f}")
