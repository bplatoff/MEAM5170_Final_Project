#!/usr/bin/env python3
"""Read-only analysis of MEAM5170 narrow-gap and overnight sweeps.
Run from repo root: python MEAM5170_presentation_plots.py
No simulation or project imports. Requires numpy, matplotlib; PyYAML for maps.
"""
import argparse, csv, math, warnings
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle, Patch

P=argparse.ArgumentParser(description=__doc__)
P.add_argument("--root",type=Path,default=Path("."))
P.add_argument("--out",type=Path,default=Path("data/presentation_plots"))
P.add_argument("--seed",type=int,default=0,help="narrow-gap seed (one observation per condition)")
P.add_argument("--no-logs",action="store_true",help="skip optional raw trajectory plots")
a=P.parse_args()
root=a.root.resolve(); out=a.out.resolve(); out.mkdir(parents=True,exist_ok=True)
C=["nominal_mpc","margin10","margin20","robust"]
labels=dict(zip(C,["Nominal MPC","Margin 10 cm","Margin 20 cm","Tube MPC"]))
labels["nominal"]="Nominal (feet μ=0.5)"
colors=dict(zip(C,["#C74D5C","#E5A035","#739A41","#17346A"]))
colors["nominal"]="#901D36"
plt.rcParams.update({"font.size":12,"axes.spines.top":False,"axes.spines.right":False,"axes.titleweight":"bold","axes.grid":True,"grid.alpha":.18,"figure.facecolor":"white","savefig.facecolor":"white"})
index=[]
def save(fig,name,desc):
    fig.savefig(out/(name+".png"),dpi=240,bbox_inches="tight")
    fig.savefig(out/(name+".pdf"),bbox_inches="tight")
    plt.close(fig); index.append((name,desc)); print(name)
def num(r,k):
    try: return float(r.get(k,""))
    except (ValueError,TypeError): return np.nan
def finite(x): return np.isfinite(x)
def load(path):
    with path.open(newline="") as f: return list(csv.DictReader(f))
# Raw and published copies may coexist. Prefer local logs, and the latest batch
# for repeated conditions; keep one record per controller/gap/cap/seed/variant.
sources=[]
for rel in ["results/narrow_gap","data/narrow_gap_reproduction","data/minimum_robust_gap","data/robust_gap_135","data/full_gap_sweep","data/narrow_gap_stress"]:
    sources+=sorted((root/rel).rglob("runs.csv"))
records={}
for p in sources:
    for r in load(p):
        if r.get("controller") not in C or r.get("variant")!="low" or num(r,"seed")!=a.seed: continue
        g,v=num(r,"gap"),num(r,"v_cap")
        if not (finite(g) and finite(v)): continue
        key=(r["controller"],round(g,5),round(v,5))
        r["source"]=str(p); r["_dir"]=p.parent
        if key in records and records[key].get("source")!=str(p):
            print("Duplicate condition (using later source):", key, p)
        records[key]=r
rows=list(records.values())
if not rows: warnings.warn("No narrow-gap results found; check --root and saved run folders.")
speeds=sorted({k[2] for k in records})
gaps=sorted({k[1] for k in records})
def ratio(r):
    return 100*num(r,"drift_over_tube" if r.get("controller")=="robust" else "drift_over_margin")
def dw(r):
    b=num(r,"r_w_pnorm"); return 100*num(r,"max_disturbance_pnorm")/b if b>0 else np.nan
def metric(k,scale=1):
    return lambda r: scale*num(r,k)
M=[
("clearance","Minimum body clearance [cm]",metric("body_clearance",100),0),
("cross_track","Maximum cross-track error [cm]",metric("cross_track_max",100),None),
("cross_track_p95","95th percentile cross-track error [cm]",metric("cross_track_p95",100),None),
("margin_use","Cross-track error / allocated margin or tube [%]",ratio,100),
("lag","Maximum along-track lag [m]",metric("lag_max"),None),
("ref_error","Time-aligned position error / tube radius [%]",metric("ref_tube_used_max",100),100),
("saturation","Commands saturated [%]",metric("cmd_saturated_fraction",100),None),
("disturbance_peak","Peak disturbance / assumed bound [%]",dw,100),
("disturbance_fraction","Feedback intervals exceeding disturbance bound [%]",metric("disturbance_exceedance_fraction",100),None),
("state_tube_exceedances","Full-state tube exceedances (intervals)",metric("tube_exceedances"),None),
("completion_time","Collision-free time to goal [s]",metric("time_to_goal"),None),
("speed","Mean achieved speed [m/s]",metric("achieved_speed_mean"),None),
("slips","Detected slip events",metric("slips"),None),
("contact_steps","Logged wall contacts",metric("collision_steps"),None),
("circle_slack","Minimum circle slack [cm]",metric("circle_slack",100),0),
("plan_duration","Planned duration [s]",metric("plan_T"),None),
]
# Heatmap differentiates infeasible geometry from nonlinear optimization failure.
def outcome(r):
    if not r:return 0
    s=r.get("outcome")
    if s=="success":return 1
    if s=="collision":return 2
    if s=="no_feasible_plan":
        return 3 if "footprint needs" in r.get("plan_failure","") else 4
    return 5
names=["Not tested","Success","Collision","Geometry rejected","Planner failed","Other failure"]
pal=["#EEEEEE","#C5E6CF","#F4B7B9","#D9E0E8","#F9D29D","#C6B5DF"]
if rows:
    fig,axes=plt.subplots(1,len(speeds),figsize=(5.1*len(speeds),4.5),squeeze=False,layout="constrained")
    for ax,v in zip(axes[0],speeds):
        z=np.array([[outcome(records.get((c,g,v))) for g in gaps] for c in C])
        ax.imshow(z,cmap=ListedColormap(pal),vmin=-.5,vmax=5.5,aspect="auto")
        ax.grid(False);ax.set_xticks(range(len(gaps)),[f"{g:.2f}" for g in gaps]);ax.set_yticks(range(4),[labels[c] for c in C])
        ax.set_title(f"Speed cap {v:.2f} m/s");ax.set_xlabel("Opening [m]")
        for i in range(4):
            for j in range(len(gaps)):
                ax.text(j,i,["—","Pass","Hit","Reject","NLP fail","Other"][z[i,j]],ha="center",va="center",fontsize=10)
    fig.legend(handles=[Patch(color=p,label=n) for p,n in zip(pal,names)],loc="outside lower center",ncol=3,fontsize=9)
    fig.suptitle(f"Narrow-passage outcomes | low ground, seed {a.seed}")
    save(fig,"01_outcomes","All conditions; missing data and infeasibility are not collisions.")
    # Each metric versus gap, one panel per cap. Open X = collision, dot = success.
    for j,(key,title,fn,threshold) in enumerate(M,2):
        fig,axes=plt.subplots(1,len(speeds),figsize=(5.4*len(speeds),4.2),squeeze=False,layout="constrained")
        anydata=False
        for ax,v in zip(axes[0],speeds):
            for c in C:
                ys=[fn(records.get((c,g,v),{})) for g in gaps]
                if not any(map(finite,ys)):continue
                anydata=True; ax.plot(gaps,ys,color=colors[c],lw=1.7,label=labels[c])
                for g,y in zip(gaps,ys):
                    if finite(y):ax.scatter(g,y,color=colors[c],marker="x" if outcome(records.get((c,g,v)))==2 else "o",s=55)
            if threshold is not None:ax.axhline(threshold,ls="--",color="0.35",lw=1)
            ax.set(title=f"{v:.2f} m/s cap",xlabel="Opening [m]",ylabel=title)
            ax.set_xticks(gaps);ax.tick_params(axis="x",rotation=30)
        if anydata:
            fig.legend(handles=[Patch(color=colors[c],label=labels[c]) for c in C],loc="outside lower center",ncol=4,fontsize=10)
            fig.suptitle(f"{title} | × = collision, missing = no metric")
            save(fig,f"{j:02d}_{key}_vs_gap",title)
        else:plt.close(fig)
    # Side-by-side dashboard and separate slide-friendly bars for widest shared gap.
    wide=1.35 if 1.35 in gaps else max(gaps)
    for v in speeds:
        comp=[records.get((c,wide,v),{}) for c in C]
        if not any(comp):continue
        chosen=[M[i] for i in [0,1,3,4,6,10]]
        fig,axes=plt.subplots(2,3,figsize=(13,7.2),layout="constrained")
        for ax,(key,title,fn,thr) in zip(axes.flat,chosen):
            y=[fn(r) for r in comp]
            ax.bar(range(4),y,color=[colors[c] for c in C],width=.65)
            for i,val in enumerate(y):
                if finite(val):ax.annotate(f"{val:.1f}",(i,val),xytext=(0,4),textcoords="offset points",ha="center",fontsize=10)
            if thr is not None:ax.axhline(thr,color="0.4",ls="--")
            ax.set_title(title,fontsize=11);ax.set_xticks(range(4),["Nom.","M10","M20","Tube"]);ax.margins(y=.18)
        fig.suptitle(f"Same opening: {wide:.2f} m | {v:.2f} m/s | seed {a.seed}",fontsize=16)
        save(fig,f"dashboard_g{wide:.2f}_v{v:.2f}","Wide-gap tracking and clearance comparison (one run each).")
        for key,title,fn,thr in chosen:
            fig,ax=plt.subplots(figsize=(7,4.2),layout="constrained")
            y=[fn(r) for r in comp];ax.bar(range(4),y,color=[colors[c] for c in C],width=.65)
            for i,val in enumerate(y):
                if finite(val):ax.annotate(f"{val:.1f}",(i,val),xytext=(0,4),textcoords="offset points",ha="center")
            if thr is not None:ax.axhline(thr,color="0.4",ls="--")
            ax.set_xticks(range(4),[labels[c] for c in C]);ax.tick_params(axis="x",labelrotation=10)
            ax.set(ylabel=title,title=f"{wide:.2f} m opening • {v:.2f} m/s cap");ax.margins(y=.18)
            save(fig,f"bar_{key}_g{wide:.2f}_v{v:.2f}",title)
    # Portable combined CSV; do not change source files.
    fields=sorted(set().union(*(r.keys() for r in rows))-{"_dir"})
    with (out/"combined_gap_runs.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction="ignore");w.writeheader();w.writerows(rows)
# Optional trajectory and time-series figures (requires raw logs locally).
if not a.no_logs:
    try:import yaml
    except ImportError:yaml=None
    for v in speeds:
        for g in gaps:
            available=[]
            for c in C:
                r=records.get((c,g,v),{}); d=r.get("_dir")
                if not d:continue
                p=d/"logs"/(r["id"]+".npz"); q=d/"plans"/(r["id"]+".npz")
                if p.exists() and q.exists():available.append((c,r,p,q))
            if not available:continue
            if yaml:
                fig,axes=plt.subplots(len(available),1,figsize=(10,2.9*len(available)),squeeze=False,layout="constrained")
                for ax,(c,r,p,q) in zip(axes[:,0],available):
                    course=yaml.safe_load((r["_dir"]/"courses"/(r["id"]+".yaml")).read_text())
                    with np.load(p) as log,np.load(q) as plan:
                        xy=log["base_pos"][:,:2];t=log["t"];ht=log["wall_hit_t"]
                        for ob in course["obstacles"]:
                            x,y=ob["center"];w,h=ob["size"];ax.add_patch(Rectangle((x-w/2,y-h/2),w,h,color="#535A66"))
                        ax.axhline(0,color="#535A66");ax.axhline(course["course"]["width"],color="#535A66")
                        ax.plot(plan["xy"][:,0],plan["xy"][:,1],"--",lw=1.6,color="#5878BD",label="Reference")
                        ax.plot(xy[:,0],xy[:,1],color=colors[c],lw=1.6,label="Actual CoM")
                        ii=np.searchsorted(t,np.unique(ht)).clip(0,len(t)-1)
                        if len(ii):ax.scatter(xy[ii,0],xy[ii,1],s=8,color="#D32335",label="Contact timesteps")
                        ax.set(aspect="equal",ylim=(-.05,course["course"]["width"]+.12),ylabel="y [m]",title=f"{labels[c]} — {r['outcome']}")
                        ax.legend(loc="lower right",fontsize=8,ncol=3)
                axes[-1,0].set_xlabel("x [m]");fig.suptitle(f"Executed vs planned paths | gap {g:.2f} m, cap {v:.2f} m/s")
                save(fig,f"paths_g{g:.2f}_v{v:.2f}","Actual CoM, reference, contact events (no fabricated trajectories for rejected plans).")
            fig,axes=plt.subplots(2,2,figsize=(10,7),layout="constrained")
            for c,r,p,q in available:
                with np.load(p) as log,np.load(q) as plan:
                    t=log["t"];skip=max(1,len(t)//3000)
                    for ax,k,title in zip(axes.flat,["mid_ref_error","mid_e_pnorm","mid_pos_error","mid_cmd_saturated"],["Time-aligned reference position error [m]","State tracking P-norm","Position error to QP nominal [m]","Command saturation (0/1)"]):
                        if k not in log:continue
                        ax.plot(t[::skip],log[k][::skip],color=colors[c],alpha=.85,lw=1,label=labels[c]);ax.set(title=title,xlabel="Time [s]")
                        if c=="robust" and k=="mid_e_pnorm":ax.plot(t[::skip],log["mid_tube_alpha"][::skip],color="black",ls="--",label="State tube bound")
                        if c=="robust" and k=="mid_pos_error":ax.plot(t[::skip],log["mid_tube_radius"][::skip],color="black",ls="--",label="Position tube radius")
            for ax in axes.flat:ax.legend(fontsize=8)
            fig.suptitle(f"Execution traces | {g:.2f} m opening, {v:.2f} m/s cap")
            save(fig,f"traces_g{g:.2f}_v{v:.2f}","Time-aligned errors, saturation and tube bounds from raw logs.")
# Ben's independent overnight sweep: plot each course/ground separately; show
# individual seed points and per-condition means (no pooling course variants).
reports=sorted(root.rglob("sweep_runs.csv"))
if reports:
    path=reports[-1]; R=load(path); print("Overnight source:",path)
    for course,variant in sorted({(r["course"],r["variant"]) for r in R}):
        sub=[r for r in R if r["course"]==course and r["variant"]==variant]
        for key,title,fn,thr in [M[i] for i in [0,1,4,6,7,8,10,11,12]]:
            fig,ax=plt.subplots(figsize=(7.6,4.5),layout="constrained")
            for c in ["nominal"]+C:
                cr=[r for r in sub if r["controller"]==c];vs=sorted({num(r,"v_cap") for r in cr})
                if not vs:continue
                means=[]
                for v in vs:
                    vals=[fn(r) for r in cr if num(r,"v_cap")==v];vals=[z for z in vals if finite(z)]
                    means.append(np.mean(vals) if vals else np.nan)
                    for r in cr:
                        if num(r,"v_cap")==v and finite(fn(r)):ax.scatter(v,fn(r),color=colors[c],marker="o" if r["outcome"]=="success" else "x",alpha=.7)
                ax.plot(vs,means,color=colors[c],label=labels[c],lw=1.6)
            if thr is not None:ax.axhline(thr,ls="--",color="0.4")
            ax.set(title=f"{course} | {variant} ground",xlabel="Speed cap [m/s]",ylabel=title);ax.legend(fontsize=8)
            save(fig,f"overnight_{course}_{variant}_{key}",title+" (individual seeds and means)")
(out/"plot_index.txt").write_text("\n".join(f"{n}.png / .pdf — {desc}" for n,desc in index)+"\n")
print(f"Generated {len(index)} figures (PNG + PDF) in {out}")
