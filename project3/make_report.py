"""Export scientific figures and a self-contained bilingual HTML handoff."""

import csv
import html
import json
import os
from io import StringIO
from math import sqrt
from pathlib import Path

from .problem import load_config
from .verification import ARTIFACTS, audit


def main():
    config=load_config()
    os.environ.setdefault("MPLCONFIGDIR",str(Path(__file__).resolve().parents[1]/".project3_plot_cache"))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    summary=json.loads((ARTIFACTS/"reference_summary.json").read_text(encoding="utf-8"))
    with (ARTIFACTS/"reference_rollout.csv").open(encoding="utf-8",newline="") as stream:
        rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
    def values(key):return [r[key] for r in rows]
    time=values("time_s")
    thrust=[sqrt(sum(r[k]**2 for k in ("thrust_e_n","thrust_n_n","thrust_u_n")))/1000 for r in rows]
    plt.rcParams.update({"font.size":10,"axes.spines.top":False,"axes.spines.right":False,"svg.fonttype":"none"})
    fig,axes=plt.subplots(3,2,figsize=(13,12),layout="constrained")
    blue,orange="#166b9c","#c45e17"
    ax=axes[0,0];ax.plot([v/1000 for v in values("east_m")],[v/1000 for v in values("up_m")],color=blue)
    ax.scatter([rows[0]["east_m"]/1000,0],[rows[0]["up_m"]/1000,0],color=[blue,orange],zorder=3)
    ax.set(xlabel="East / downrange (km)",ylabel="Up / altitude (km)",title="Independent reference trajectory")
    ax=axes[0,1];ax.plot(time,[v/1000 for v in values("up_m")],color=blue);ax.set(xlabel="Time since ignition (s)",ylabel="Altitude (km)",title="Altitude")
    ax=axes[1,0];ax.plot(time,values("ve_mps"),label="East",color=orange);ax.plot(time,values("vu_mps"),label="Up",color=blue)
    ax.legend();ax.set(xlabel="Time (s)",ylabel="Velocity (m/s)",title="ENU velocity")
    ax=axes[1,1];ax.plot(time,thrust,color=blue,label="Reference")
    ax.axhline(config["vehicle"]["thrust_max_n"]/1000,color=orange,ls="--",label="Upper limit")
    ax.axhline(0,color="#667788",ls=":",label="Ideal comparison lower limit")
    ax.set(xlabel="Time (s)",ylabel="Thrust (kN)",ylim=(-25,710),title="Full-thrust reference; comparison permits throttling");ax.legend(fontsize=8)
    ax=axes[2,0];ax.plot(time,[v/1000 for v in values("mass_kg")],color=blue)
    ax.axhline(config["vehicle"]["dry_mass_kg"]/1000,color=orange,ls="--",label="Dry mass")
    ax.legend();ax.set(xlabel="Time (s)",ylabel="Mass (t)",title="Variable-mass dynamics")
    tail=[r for r in rows if r["time_s"]>=config["terminal_time_s"]-1]
    ax=axes[2,1];ax.plot([r["time_s"] for r in tail],[r["up_m"] for r in tail],color=blue)
    ax.axhline(0,color=orange,ls="--",label="Ground")
    ax.axhline(-config["verification_tolerances"]["ground_numerical_tolerance_m"],color="#667788",ls=":",label="Numerical residual allowance")
    ax.set(xlabel="Time (s)",ylabel="Altitude (m)",title="Terminal residual retained, never clamped");ax.legend(fontsize=8)
    for ax in axes.flat:ax.grid(alpha=.2)
    fig.suptitle("Team B | Literature duration: 83.0886 s | Independent numerical reference",fontsize=15)
    fig.savefig(ARTIFACTS/"reference_figure.png",dpi=150)
    fig.savefig(ARTIFACTS/"reference_figure.svg")
    svg_file=ARTIFACTS/"reference_figure.svg"
    svg_file.write_text("\n".join(line.rstrip() for line in svg_file.read_text(encoding="utf-8").splitlines())+"\n",encoding="utf-8")
    svg=StringIO();fig.savefig(svg,format="svg");plt.close(fig)
    svg_text=svg.getvalue();svg_text=svg_text[svg_text.index("<svg"):]
    svg_text="\n".join(line.rstrip() for line in svg_text.splitlines())
    m=summary["verification"];refined=summary["verification_half_step"]
    cells=[("Fixed duration / 고정시간",f'{config["terminal_time_s"]:.4f} s'),
        ("Position error / 위치 오차",f'{m["terminal_position_norm_m"]:.6f} m'),
        ("Speed relative to zero aim / 속도",f'{m["terminal_velocity_norm_mps"]:.6f} m/s'),
        ("Vertical-bound residual / 원문 범위 초과",f'{1000*m["terminal_vertical_constraint_violation_mps"]:.3f} mm/s')]
    cards="".join(f'<div class="card"><span>{html.escape(label)}</span><strong>{html.escape(value)}</strong></div>' for label,value in cells)
    result_rows=[("Terminal altitude",f'{rows[-1]["up_m"]:.9f} m'),
        ("Vertical speed",f'{m["terminal_vertical_velocity_mps"]:.9f} m/s'),
        ("Literal source vertical interval satisfied",str(m["inside_literal_source_vertical_interval"])),
        ("First sampled ground crossing",f'{m["first_ground_crossing_s"]:.6f} s'),
        ("Maximum force",f'{m["maximum_thrust_n"]:.6f} N'),
        ("Final mass",f'{m["final_mass_kg"]:.6f} kg'),
        ("Position error, half integration step",f'{refined["terminal_position_norm_m"]:.9f} m'),
        ("Source fixed-thrust mass / calculated",f'{summary["paper_fixed_thrust_final_mass_reported_kg"]:.4f} / {summary["paper_fixed_thrust_final_mass_calculated_kg"]:.6f} kg')]
    table="".join(f'<tr><td>{html.escape(k)}</td><td>{html.escape(v)}</td></tr>' for k,v in result_rows)
    report=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Team B Project 3 · Common baseline</title><style>
body{{margin:0;background:#edf2f6;color:#172d40;font:16px/1.65 "Segoe UI","Malgun Gothic",sans-serif}}main{{max-width:1080px;margin:32px auto;padding:32px;background:white;border-radius:12px}}h1{{font-size:30px;line-height:1.25}}h2{{font-size:22px;margin-top:36px}}.tag{{color:#32667e;font-weight:700}}.cards{{display:grid;grid-template-columns:repeat(2,1fr);gap:14px}}.card{{background:#eff5f8;padding:18px;border-radius:8px}}.card span{{display:block;font-size:14px}}.card strong{{display:block;font-size:25px}}.note{{border-left:5px solid #cf7b24;background:#fff5e8;padding:16px 20px}}table{{border-collapse:collapse;width:100%}}td,th{{padding:10px;border-bottom:1px solid #d9e2e8;text-align:left}}svg{{width:100%;height:auto}}code{{background:#edf2f6;padding:2px 5px}}a{{color:#12648d}}small{{color:#506779}}@media(max-width:600px){{main{{margin:0;padding:20px}}.cards{{grid-template-columns:1fr}}}}
</style><main><div class="tag">TEAM B · PROJECT 3 · SAVED HANDOFF</div><h1>공통 문제·인터페이스·수치 검증<br>Common problem, interface and numerical evidence</h1>
<p>팀원은 이 저장 보고서를 열어 기준을 확인하면 됩니다. 각자 예제를 다시 실행할 필요는 없습니다.</p>
<div class="note"><b>Declared-tolerance reconstruction / 수치 허용값 내 근사 재구성</b><br>
원문 수직속도 범위를 {1000*m["terminal_vertical_constraint_violation_mps"]:.3f} mm/s 벗어나며, 종말 고도는 {rows[-1]["up_m"]:.6f} m입니다. 설정한 5 mm/s·5 cm 수치해 허용값 내에 있습니다. 잔차를 숨기거나 정확한 제약 만족으로 표현하지 않습니다. 적분 간격을 줄여도 남는 잔차이므로 단순 적분 오차라고 볼 수 없습니다.<br>
This passes declared numerical tolerances, not an exact feasibility certificate. Neither new guidance law nor the full Team 4 navigation/plant integration has been completed.</div>
<h2>시간은 어디서 왔나 / Time provenance</h2><p>Garrido &amp; Sagliano (2021), §IV.D, Table 6: <b>303.5469 − 220.4583 = 83.0886 s</b>. The source optimized recovery-event times; fixing their powered-segment difference is our design decision. This is a simplified Falcon 9-based research case, not an operational Falcon 9 burn duration.</p>
<div class="cards">{cards}</div>
<h2>시작 조건 / Initial conditions</h2><p>ENU r₀ ≈ (6997.188, 0, 56043.088) m; v₀ ≈ (−262.811, 0, −1101.699) m/s; m₀ ≈ 47554.945 kg. These are integrated from the same source's boostback and coast. Position was not interpolated to choose the time. The thrust-angle control history is our independent fit.</p>
<h2>모델 선택 / Model decision</h2><p>원문은 착륙 추력 654 kN을 일정하게 둡니다. 고정시간에서 연료 비교가 가능하도록 공통 비교 모델은 <b>이상적인 0–654 kN 가변 추력</b>으로 확장했습니다. 실제 Merlin 최소 스로틀, 재점화, 엔진 지연 조건은 아닙니다. 저장 기준은 전 추력 구간이며 여유가 작습니다. Robustness and real-engine feasibility remain unproven.</p>
{svg_text}<h2>검증 결과 / Verification</h2><table>{table}</table>
<p>The fitting step is 0.2 s; independent rollouts use approximately 0.02 and 0.01 s. The ground state is not frozen or reset to the target. Raw results are in <a href="reference_summary.json">reference_summary.json</a> and <a href="reference_rollout.csv">reference_rollout.csv</a>.</p>
<h2>다음 개발 / Next development</h2><table><tr><th>Owner</th><th>Work</th></tr><tr><td>Anand</td><td>Optimization guidance · 최적화 정식화와 명령 생성</td></tr><tr><td>Kwanwoo</td><td>ZEM/ZEV · 중력 보상과 종말 시각 처리</td></tr><tr><td>Jaehyun</td><td>Shared Team 4 plant/sensor/navigation integration · 공통 연결</td></tr><tr><td>Phillipp</td><td>Scoring, paired uncertainty trials and report figures · 평가·실험</td></tr></table>
<p>Common input: estimated ENU position/velocity, auxiliary mass and episode time. Common output: ENU thrust force in N. Team 4 remains NED internally; the adapter swaps horizontal axes and reverses the vertical sign. Both algorithms use the same plant/navigation when integration is complete.</p>
<h2>출처 / Sources</h2><p><a href="https://elib.dlr.de/140558/">Garrido &amp; Sagliano (2021)</a> · <a href="https://www.nationalacademies.org/read/23659/chapter/10">Blackmore: Autonomous Precision Landing</a> · <a href="https://doi.org/10.3390/aerospace12020111">Research scoring margins</a></p>
<p>Blackmore is the physical motivation reference recommended by the professor. It does not publish this numerical benchmark or fixed time.</p><p><a href="../../docs/project3/SOURCES.md">Detailed provenance</a> · <a href="../../docs/project3/INTERFACES.md">Interface</a> · <a href="../../docs/project3/DEVELOPMENT.md">Development handoff</a></p>
<small>Config SHA-256: {html.escape(summary["config_sha256"])}</small></main></html>'''
    (ARTIFACTS/"report.html").write_text(report,encoding="utf-8")
    (ARTIFACTS/"audit.json").write_text(json.dumps(audit(),indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(ARTIFACTS/"report.html")


if __name__=="__main__":main()
