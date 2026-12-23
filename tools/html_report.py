"""A standalone filterable view of the same tables saved in report.md."""

import html
import sys
from pathlib import Path

root = Path(sys.argv[1])
rows = []
for line in (root / "report.md").read_text().splitlines():
    if line.startswith("## "):
        level = line[3:]
    if line.startswith("| Scene"):
        header = ["Test"] + [s.strip() for s in line.strip("|").split("|")]
    elif line.startswith("| "):
        rows.append([level] + [s.strip() for s in line.strip("|").split("|")])
title = (
    html.escape((root / "revision.txt").read_text().strip()[:12])
    if (root / "revision.txt").exists()
    else "local"
)
with (root / "report.html").open("w") as out:
    print(
        """<!doctype html><meta charset="utf-8"><title>Nav2 collision benchmarks</title>
<style>
body{font:15px system-ui;margin:2rem;color:#14263b;background:#fafbfd}
h1{letter-spacing:-.03em}table{border-collapse:collapse;font-size:13px;width:100%}
th{position:sticky;top:0;background:#163046;color:white}
td,th{padding:.6em;text-align:right;white-space:nowrap;border-bottom:1px solid #dde3ea}
td:nth-child(-n+3){text-align:left}tr:nth-child(odd){background:#eef2f7}
td.fast{background:#cff2e2;color:#035237}td.slow{background:#ffdfcf;color:#78290c}
select{margin:.3rem 1rem .8rem .3rem;padding:.4rem}tr:hover{background:#e3ebff}
</style><h1>Nav2 collision benchmarks</h1>""",
        file=out,
    )
    print(
        f"<p>Nav2 {title} · Median µs per batch · Total = preparation + work · Change relative to stock (negative is faster)</p>",
        file=out,
    )
    print(
        "<p>Work measures a pose batch or MPPI CostCritic scoring. Calls count footprint checks. Hits count colliding poses or trajectories. EDT is shared.</p>",
        file=out,
    )
    for i in (0, 1, 2, 4, 5, 6, 7):
        print(
            f'<label>{header[i]}<select data-col="{i}"><option value="">All</option>',
            file=out,
        )
        for value in sorted({r[i] for r in rows}):
            print(f"<option>{html.escape(value)}</option>", file=out)
        print("</select></label>", file=out)
    print(
        "<table><thead><tr>"
        + "".join(f"<th>{h}</th>" for h in header)
        + "</tr></thead><tbody>",
        file=out,
    )
    for row in rows:
        delta = float(row[-1].strip("%"))
        color = "fast" if delta < 0 else "slow" if delta > 0 else ""
        print(
            "<tr>"
            + "".join(f"<td>{html.escape(x)}</td>" for x in row[:-1])
            + f'<td class="{color}">{row[-1]}</td></tr>',
            file=out,
        )
    print(
        """</tbody></table><script>
const inputs = [...document.querySelectorAll('select')];
function filterRows(){
  for(const r of document.querySelectorAll('tbody tr'))
    r.hidden = inputs.some(i=>i.value && r.cells[i.dataset.col].textContent!==i.value);
}
inputs.forEach(i=>i.onchange=filterRows);filterRows();
</script>""",
        file=out,
    )
