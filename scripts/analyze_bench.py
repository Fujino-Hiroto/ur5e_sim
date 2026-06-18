#!/usr/bin/env python3
"""leaf5_sweep.csv を集計し、報告用の図(PNG)とサマリを生成する (TODO-3)。
使い方: python3 analyze_bench.py [csv_path] [out_dir]
既定: results/leaf5_sweep.csv -> results/figures/
- TF起動失敗(COARSE,TF,FAIL)の試行は除外。
- 図ラベルはASCII(日本語フォント無し環境でも描画可)。
"""
import sys, csv, re, os
from collections import defaultdict
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

CSV = sys.argv[1] if len(sys.argv) > 1 else "results/leaf5_sweep.csv"
OUT = sys.argv[2] if len(sys.argv) > 2 else "results/figures"
os.makedirs(OUT, exist_ok=True)

CONDS = ['ts_base','ts_f5','ts_cf','hy_base','hy_imp','os_imp']
LABEL = {'ts_base':'2stg\nbase','ts_f5':'2stg\n+FINE5','ts_cf':'2stg\n+COARSE',
         'hy_base':'hybrid\nbase','hy_imp':'hybrid\n+best5','os_imp':'1stg\ndirect'}
NOISE = ['clean','weak','medium','strong']

hdr = open(CSV).readline().strip().split(','); ix = {h:i for i,h in enumerate(hdr)}
trial = defaultdict(list)
for r in csv.reader(open(CSV, encoding='utf-8', errors='ignore')):
    if len(r) < len(hdr) or r[0]=='iso8601_utc': continue
    trial[r[3]].append(r)

def val(row,k):
    try: v=row[ix[k]]; return float(v) if v not in ('',None) else None
    except: return None
def find(rid,phase,event,status=None):
    for r in trial[rid]:
        if r[4]==phase and r[5]==event and (status is None or r[6]==status): return r
    return None

succ = defaultdict(lambda:[0,0])            # cond -> [ok, valid]
succ_n = defaultdict(lambda:[0,0])          # (cond,noise)
met = defaultdict(lambda: defaultdict(list))# cond -> metric -> [vals]
for rid in trial:
    m = re.match(r'('+'|'.join(CONDS)+r')_('+'|'.join(NOISE)+r')_\d+', rid)
    if not m: continue
    c,n = m.group(1), m.group(2)
    if find(rid,'COARSE','TF','FAIL'): continue  # 起動失敗は除外
    succ[c][1]+=1; succ_n[(c,n)][1]+=1
    ex = find(rid,'END','EXIT')
    ok = ex is not None and 'code=0' in ex[ix['detail']]
    if not ok: continue
    succ[c][0]+=1; succ_n[(c,n)][0]+=1
    fine = find(rid,'FINE','EXECUTE','SUCCESS') or find(rid,'FINE','TRY','SUCCESS') or find(rid,'DIRECT','TRY','SUCCESS')
    coarse = find(rid,'COARSE','TRY','SUCCESS')
    ct=(val(coarse,'joint_travel') or 0) if coarse else 0
    cx=(val(coarse,'exec_t') or 0) if coarse else 0
    if fine:
        ft=val(fine,'joint_travel'); fx=val(fine,'exec_t')
        if ft is not None: met[c]['travel'].append(ct+ft)
        if fx is not None: met[c]['exec'].append(cx+fx)
        for k in ['ee_jerk_rms','jerk_rms','clearance_min','pos_err_m']:
            v=val(fine,k)
            if v is not None: met[c][k].append(v)

def mean(v): return float(np.mean(v)) if v else 0.0
def med(v):  return float(np.median(v)) if v else 0.0
x = np.arange(len(CONDS)); labels=[LABEL[c] for c in CONDS]
colors=['#c44','#4a8','#284','#48c','#26a','#a6a']

# Fig1: success rate per method
sr=[100*succ[c][0]/succ[c][1] if succ[c][1] else 0 for c in CONDS]
plt.figure(figsize=(8,4.5))
b=plt.bar(x,sr,color=colors)
for i,v in enumerate(sr): plt.text(i,v+1,f"{v:.0f}%\n{succ[CONDS[i]][0]}/{succ[CONDS[i]][1]}",ha='center',fontsize=9)
plt.xticks(x,labels); plt.ylabel('Success rate (%)'); plt.ylim(0,105)
plt.title('Success rate by method (TF-startup failures excluded)')
plt.tight_layout(); plt.savefig(f"{OUT}/fig1_success.png",dpi=130); plt.close()

# Fig2: success rate by method x noise
plt.figure(figsize=(9,4.5))
w=0.2
for j,n in enumerate(NOISE):
    ys=[100*succ_n[(c,n)][0]/succ_n[(c,n)][1] if succ_n[(c,n)][1] else 0 for c in CONDS]
    plt.bar(x+(j-1.5)*w, ys, w, label=n)
plt.xticks(x,labels); plt.ylabel('Success rate (%)'); plt.ylim(0,105)
plt.title('Success rate by method x noise'); plt.legend(title='noise',fontsize=8)
plt.tight_layout(); plt.savefig(f"{OUT}/fig2_success_by_noise.png",dpi=130); plt.close()

# Fig3: trade-offs (exec / travel / EE-jerk)
# exec/travel は平均、jerkは裾が重い(外れ値)ので中央値で評価
fig,axs=plt.subplots(1,3,figsize=(13,4))
for ax,key,ttl,logy,agg in [(axs[0],'exec','total exec time (s) [mean]',False,mean),
                            (axs[1],'travel','total joint travel (rad) [mean]',False,mean),
                            (axs[2],'ee_jerk_rms','EE jerk (camera shake) [MEDIAN]',False,med)]:
    ys=[agg(met[c][key]) for c in CONDS]
    ax.bar(x,ys,color=colors)
    for i,v in enumerate(ys): ax.text(i,v,f"{v:.2f}" if v<10 else f"{v:.0f}",ha='center',va='bottom',fontsize=8)
    ax.set_xticks(x); ax.set_xticklabels(labels,fontsize=8); ax.set_title(ttl,fontsize=10)
    if logy: ax.set_yscale('log')
fig.suptitle('Trade-offs by method (successful trials)')
plt.tight_layout(); plt.savefig(f"{OUT}/fig3_tradeoff.png",dpi=130); plt.close()

print("=== summary (TF-excluded) ===")
for c in CONDS:
    ok,va=succ[c]
    print(f"  {c:8} success {ok}/{va} ({100*ok/va:.0f}%)  exec={mean(met[c]['exec']):.1f}s "
          f"travel={mean(met[c]['travel']):.1f} EEjerk={mean(met[c]['ee_jerk_rms']):.2f}")
print(f"\nfigures -> {OUT}/  (fig1_success.png, fig2_success_by_noise.png, fig3_tradeoff.png)")
