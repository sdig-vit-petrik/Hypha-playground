"""One line for each law and scenario of the CSV files of lab/duel.sh. Means and the worst are over the flights that were not lost."""
import csv
import statistics as st
import sys
from collections import defaultdict

flights = defaultdict(list)
for name in sys.argv[1:]:
    for row in csv.DictReader(open(name)):
        flights[row["scenario"], row["law"]].append(row)
print(f"{'scenario':16}{'law':14}{'n':>4}{'lost':>5}{'rms cm':>8}{'max cm':>8}{'worst':>8}{'end cm':>8}{'known':>7}{'T min':>7}{'T max':>7}"
      f"{'slack ms':>9}{'power':>7}{'N/ms':>7}{'p50 us':>8}{'p99.9':>8}{'max us':>9}")
for (scenario, law), rows in flights.items():
    good = [r for r in rows if r["lost"] == "0"]
    value = lambda key, of: of([float(r[key]) for r in good]) if good else float("nan")
    print(f"{scenario:16}{law:14}{len(rows):4}{len(rows) - len(good):5}{value('rms_cm', st.mean):8.2f}{value('max_cm', st.mean):8.2f}"
          f"{value('max_cm', max):8.1f}{value('end_cm', st.mean):8.1f}{value('known_cm', st.mean):7.2f}{value('tension_min', min):7.2f}{value('tension_max', max):7.1f}"
          f"{value('slack_ms', max):9.0f}{value('power', st.mean):7.3f}{value('jerkiness', st.mean):7.3f}{value('p50_us', st.median):8.1f}"
          f"{value('p999_us', st.median):8.1f}{value('max_us', max):9.1f}")
