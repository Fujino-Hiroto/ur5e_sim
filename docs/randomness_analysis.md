# 実行時間ばらつきの原因分析（2026-07-17）

COARSE フェーズの `exec_t` が同条件でも数倍変動する問題の原因分析。
**暫定結果**であり、確定には後述の分散成分分析が必要。

---

## 結論（暫定）

観測されるばらつきは **独立な2つのランダム源の直交合成** である。単一原因ではない。

| 原因 | CV | 寄与（分散比） | 確度 |
|---|---|---|---|
| **プランナのサンプリング**（RRTConnect の非最適性） | 0.272 | 約63% | 強い |
| **IK多重解の選択**（ゴールサンプリングのランダムシード） | 0.209 | 約37% | 強い |
| 合成 | 0.343 | 100% | 実測と一致 |

√(0.272² + 0.209²) = 0.343 = 実測値。分解は整合している。

**寄与比「6:4」は暫定**（n=3〜4 のグループからの推定）。存在は確実、比率は未確定。

---

## 背景

`exec_t` が 13.95〜66.41 秒（4.8倍）と変動していた。当初「単純な計画のはずが関節がぐるぐる回る」
という定性的観察から、関節可動域が無制限（±360°）であることが疑われた。

並行して `~/ur5e_planning_ws` では OMPL のランダム性を原因と仮定したプランナ比較実験が進行していた。

本分析の結果、**両方が原因**であることが判明した。

---

## 原因1: IK多重解（寄与 約37%）

### 機構

`coarse_to_fine_go_to_leaf5.cpp:953` は `setPoseTarget()` を使っている。
これはゴールを「姿勢拘束」として OMPL に渡すため、OMPL 側がゴール配位を **IKでサンプリング** する。
そのサンプラは毎回 **ランダムなシード** で `setFromIK` を呼ぶ。

UR5e は6軸球面手首アームなので、1つのEE姿勢に対し原理的に**最大8個の解**が存在する:

| 分枝 | 意味 |
|---|---|
| shoulder left / right | 肩を左右どちらに張るか |
| elbow up / down | 肘を上げるか下げるか |
| wrist flip / no-flip | 手首を裏返すか |

さらに各解に **θ±2π の巻き違い**が乗る（可動域が ±360° のため両方が有効）。

KDL は数値解法（Newton-Raphson）でシード依存。ランダムシード → ランダムな分枝に収束する。

### 証拠

- 同一ゴール姿勢に対し3回以上IKを引いた **120 run のうち 120 run（100%）が複数の分枝**を引いた
- ゴール配位 `qend` の `|q| > π` 率（n=1043）:

| 軸 | 可動域 | `\|q\| > π` |
|---|---|---|
| shoulder_pan | ±360° | 35.9% |
| shoulder_lift | ±360° | 8.1% |
| **elbow** | **±180°** | **0.0%** ← 制限済みの軸のみゼロ |
| wrist_1 | ±360° | 42.5% |
| wrist_2 | ±360° | 38.7% |
| wrist_3 | ±360° | 37.8% |

- 巻き付き軸数と実測 `exec_t`（実行された n=238）:

| 巻き付き軸数 | n | exec_t 中央値 |
|---|---|---|
| 0軸 | 58 | 25.38 s |
| 1軸 | 106 | 32.91 s |
| 2軸 | 63 | 42.16 s |
| 3軸 | 10 | 46.86 s |

- `joint_travel` と `exec_t` の相関 **r = 0.80**（n=238）

### 注意

**KDL は原因ではない。** 仕様どおりシードから最近傍解に収束しているだけ。
TRAC-IK に差し替えても同じ（数値解法はすべてシード依存）。
原因はランダムシードを渡している呼び出し側（`setPoseTarget` 経由のゴールサンプリング）にある。

---

## 原因2: プランナのサンプリング（寄与 約63%）

### 機構

`ompl_planning.yaml` の `ur_manipulator` で `projection_evaluator` がコメントアウトされているため、
MoveIt のデフォルト **RRTConnect** が選択される（同ファイル内に明記あり）。
`leaf5` は `setPlannerId()` を一度も呼んでいないので、これがそのまま動いている。

RRTConnect は非最適プランナで、初期解が見つかった時点で終了する。経路長を最適化しない。

### 証拠（`~/ur5e_planning_ws` 本番データ N=100）

ゴールを関節角 `qG` で固定 = **IKのランダム性がゼロ**の条件下でも大きくばらつく:

| planner | Lv.1 CV | Lv.2 CV |
|---|---|---|
| **BITstar** | **0.115** | 0.192 |
| **ABITstar** | **0.109** | 0.193 |
| **AITstar** | 0.122 | **0.152** |
| **RRTstar** | 0.121 | — |
| PRMstar | 0.184 | 0.362 |
| RRTConnect | 0.279 | 0.368 |
| PRM | 0.321 | 0.406 |
| TRRT | 0.383 | 0.477 |

Lv.1 RRTConnect: 平均 8.27 ± 2.31 rad（max/min 3.62倍）
Lv.1 BITstar: 平均 4.00 ± 0.46 rad — **短くて安定**

### 独立した裏付け

| 測定 | 環境 | 可動域 | CV |
|---|---|---|---|
| planning_ws / ゴール固定 / N=100 | 単柱 | ±135° | **0.279** |
| ur5e_sim / 同一分枝内 / 45グループ | 植物の葉 | ±360° | **0.272** |

**環境も可動域もタスクも異なるのに一致。** CV≈0.27〜0.28 は RRTConnect 固有の性質と考えられる。
2つのワークスペースが互いを検証した形。

---

## 分散分解の方法

同一 `run_id`（= 同一ゴール姿勢・同一start・plan onlyで robot は動いていない）の候補を、
**IK分枝ごとにグループ化**する。分枝の署名は `qend` を [-π, π] に畳んで 0.1 rad に丸めた組。

| 条件 | 何が動くか | CV |
|---|---|---|
| 同一run・**同一分枝**・複数計画（45グループ） | プランナのみ | 0.272 |
| 同一run・分枝自由・複数計画（117 run） | IK + プランナ | 0.343 |

同一環境・同一ゴールなので引き算が成立する。

CV_IK = √(0.343² − 0.272²) = **0.209**

### この方法の限界

45グループの多くが n=3〜4。**3サンプルからのCV推定は非常に不安定**（個々の値は 0.130〜0.485 とばらける）。
45個の中央値なので多少均されるが、無視できない誤差がある。
planning_ws の n≈90 の測定（0.279）と独立に一致した点が、推定の妥当性を支持する。

---

## 証拠の強さ

**強い（複数の独立測定が一致）**
- RRTConnect の CV ≈ 0.27〜0.28（2環境で一致）
- IKの多重解の存在（120/120 run）

**強い（単一環境・大きなN）**
- 最適化系プランナの CV 0.11〜0.19、RRTConnect比で分散約1/6（N=100）
- 巻き付き軸数と exec_t の単調対応（n=238）

**暫定（弱い）**
- 寄与比 プランナ:IK ≈ 6:4（n=3〜4 からの推定）

---

## 検討して棄却した仮説

### 「原因は関節可動域が ±360° であること」→ 部分的に正しいが対策としては不適

可動域制限は **IK由来（37%）の一部しか潰せない**。8分枝の選択は ±180° にしても1つも消えない
（全分枝が ±180° 内に収まるため）。プランナ由来（63%）にも無効。

さらに、制限値を今のデータから決めるのは**過剰適合**になる。
「shoulder_pan は -1.72〜1.54 しか使わないから ±180° 安全」は、
現在の植物モデルが固定位置にあるという事実の言い換えにすぎない。
将来的にランダム植物・全葉走査を行うなら崩れる。

`joint_limits.yaml` を一度 ±180° に編集したが、上記理由により**差し戻した**。

#### 参考: 各軸を [-π, π] に畳んだ後の分布（n=1043）

| 軸 | 畳んだ後の範囲 | 壁±π から20°以内 |
|---|---|---|
| shoulder_pan | -1.72 〜 1.54 | 0.0% |
| shoulder_lift | -2.25 〜 3.05 | 8.0% |
| wrist_1 | -2.95 〜 2.28 | 3.2% |
| wrist_2 | -2.30 〜 2.33 | 0.0% |
| **wrist_3** | **-3.10 〜 3.00** | **26.8%** |

wrist_3 は円周をほぼ丸ごと使う。ここに ±180° の壁を立てると探索空間が分断され、
本来 0.28 rad の巻き回りで済む動きが 6 rad の遠回りになる
（`joint_limits.yaml` の elbow コメントが警告している現象そのもの）。

重複解が残る条件は `|θ₀| ≥ 2π − L`。壁の害は L=180° でのみ発生し、L>180° では消える（下表）。

| L | wrist_3 重複残存 | wrist_3 壁際 |
|---|---|---|
| 180° | 0.0% | 26.8% |
| 210° | 33.7% | 0.0% |
| 270° | 62.5% | 0.0% |
| 360° | 100% | 0.0% |

### 「原因は KDL」→ 誤り

KDLは仕様どおり動作している。TRAC-IK 等に替えても直らない。
ただし KDL が数値解法で1呼び出し1解しか返さない点は、「全分枝を列挙して最良を選ぶ」戦略を
取りにくくしている（`~/ur5e_planning_ws/src/ur_planning_bench/src/ur_analytic_ik.hpp` の
冒頭コメントに同じ指摘あり）。

### 「原因は OMPL であり IK ではない」→ 誤り

逆でもある。両方が原因。プランナのほうが寄与が大きい可能性が高い。

### 「探索空間が広いので計画が遅い」→ 否定

`plan_t` 中央値 0.132 s に対し `exec_t` 中央値 27.46 s。**計画時間は実行時間の0.5%**。
探索空間の広さは律速ではない。可動域制限の「サンプリング効率」を根拠にはできない。

---

## 対策と予測効果

| 対策 | 予測CV | CV削減 | 分散削減 |
|---|---|---|---|
| 現状（RRTConnect + ランダムIK） | 0.343 | — | — |
| IKシードのみ | 0.272 | 21% | 37% |
| BIT* のみ | 0.239〜0.284 | 17〜30% | 32〜52% |
| **両方（BIT* + IKシード）** | **0.115〜0.192** | **44〜66%** | **69〜89%** |

**片方だけでは2〜3割しか減らない。** 直交合成のため、小さい成分を消しても大きい成分がほぼ残る。
両方やって初めて4〜7割減る。どちらを先にやるかを議論するより、両方前提で計画するのが正しい。

### 対策1: プランナを最適化系に変更

`leaf5` は `setPlannerId()` を呼んでいないので RRTConnect が動いている。
`ompl_planning.yaml` の `planner_configs` には `RRTstarkConfigDefault` 等が既に定義済みなので、
`move_group.setPlannerId("RRTstarkConfigDefault")` の1行で切り替わる（yaml変更不要）。

注意: 最適化系は `planning_time` を使い切る（anytime）。`plan_t` が 0.13秒 → 設定値まで増える。
現状 `plan_t` は `exec_t` の0.5%なので、多少増えても割に合う可能性が高いが、要測定。

### 対策2: IKシード

`setPoseTarget` をやめ、現在の関節角をシードにIKを解いて `setJointValueTarget` で1点に確定させる。

```cpp
moveit::core::RobotState seed(*move_group.getCurrentState());   // 現在姿勢をシードに
const auto* jmg = seed.getJointModelGroup("ur_manipulator");
if (seed.setFromIK(jmg, goal_ee, ee_link_for_target, 0.05 /*timeout*/)) {
  std::vector<double> q_goal;
  seed.copyJointGroupPositions(jmg, q_goal);
  move_group.setJointValueTarget(q_goal);
  auto pret = move_group.plan(plan);
}
```

`robot_state.h` は include 済み（`coarse_to_fine_go_to_leaf5.cpp:26`）。追加依存なし。

可動域制限と違い、**ゴール分布に依存しない**（ランダム植物・全葉走査でも同じように効く）。
円周のトポロジーを壊さないので壁もできない。

注意点:
- 最近傍解が障害物と干渉することはある。シード解を第一候補にしつつ失敗時のみランダムシードに
  フォールバックするのが実務的
- KDL はシード固定だと局所収束で解けないケースが増える。`kinematics.yaml` の
  `kinematics_solver_timeout: 0.005` は短いので 0.05 程度への延長が必要かもしれない
- より強い方法として `~/ur5e_planning_ws/src/ur_planning_bench/src/ur_analytic_ik.hpp`
  （決定論・8分枝列挙・ROS非依存/Eigenのみ）を移植し、全分枝を列挙して最良を選ぶ手もある

---

## 確定のための実験設計（未実施）

**分散成分分析（nested ANOVA）**

| 要因 | 水準 | 役割 |
|---|---|---|
| 葉（ゴール） | 10箇所程度 | ブロック化。1つの葉への過剰適合を防ぐ |
| IK分枝 | `urIkDh()` で列挙（有効なもの、最大8） | IK由来を分離する因子 |
| 反復 | 各条件30回 | プランナの乱数を拾う |
| プランナ | RRTConnect / BIT* | 対策の検証を同時に行う |

測定値: `joint_travel`（`exec_t` の代理。r=0.80、実行不要で高速）

分解:
- 同一(葉, 分枝)内のばらつき → プランナ由来
- 同一葉で分枝をまたぐばらつき → IK由来
- 葉をまたぐばらつき → ゴール距離差（ブロックで除去）

### 対照アームを必ず入れる

分枝を均等に列挙すると「分枝が一様に選ばれた場合のIK分散」が出る。
実際の MoveIt はランダムシードなりの偏った分布で引いているので、現行動作を測るアームを同居させる。

| アーム | ゴール指定 | 測るもの |
|---|---|---|
| A（対照） | `setPoseTarget`（現状のまま） | 実際に起きている総分散 |
| B | `setJointValueTarget(分枝b)` | 分枝固定 → プランナ由来のみ |

A − B = 実際の分枝分布のもとでのIK寄与。同一セッション・同一環境・同一葉なので交絡なし。

### コスト

plan-only（実行しない）なので安い。
- RRTConnect アーム: 10葉 × 4分枝 × 30反復 ≈ 1200計画 × 0.2秒 ≈ **4分**
- 対照アーム A: 10葉 × 30反復 ≈ 300計画 ≈ **1分**
- BIT* アーム: 最適化系は planning_time を使い切る（10秒設定なら）1200 × 10秒 ≈ **3.3時間** → 夜間

RRTConnect + 対照だけなら**5分で分解が終わる**。

---

## 未解決・要注意

- **寄与比 6:4 は未確定。** 上記実験で確定させる
- **独立性は未検証。** プランナとIKが相互作用する（ある分枝は本質的に計画が難しく分散も大きい）
  可能性は残る。nested ANOVA なら交互作用項として検出できる
- **`~/ur5e_planning_ws` Lv.2 の疑わしい点**: RRTConnect / LBKPIECE / SBL / BKPIECE / EST /
  KPIECE / RRT / TRRT の `joint_travel` 最小値が揃って **2.00 ちょうど**。qS→qG の直線距離ではないか。
  もしそうなら障害物を迂回せず直進している。同 ws の `docs/experiment_review_for_codex.md` が
  自己申告している「LVSF=0.005 はデカルトで約100mm ＝ 壁(40mm)より粗い」と符合し、
  **壁をすり抜けた経路が success 計上されている**可能性。最適化系の min が 2.66〜2.94 と高いのは
  そちらが正しく迂回しているためかもしれない。要確認

---

## 関連する設定ファイルの所在

| 内容 | ファイル |
|---|---|
| 関節可動域（**生きている方**） | `src/Universal_Robots_ROS2_Description/config/ur5e/joint_limits.yaml`（パッケージ名 `ur_description`） |
| 関節可動域（**未参照のダミー**） | `src/ur_slam_bringup/config/ur5e/joint_limits.yaml` — どこからも読まれない |
| URDF生成 | `.urdf` の実ファイルは存在しない。`ur5e_with_camera.urdf.xacro:14` が上記yamlを読み、launch時に `robot_description` を生成 |
| プランナ設定 | `src/Universal_Robots_ROS2_Driver/ur_moveit_config/config/ompl_planning.yaml` |
| IKソルバ設定 | `src/Universal_Robots_ROS2_Driver/ur_moveit_config/config/kinematics.yaml`（KDL, timeout 0.005, attempts 3） |
| リタイミング用（**位置限界を含まない**） | `src/Universal_Robots_ROS2_Driver/ur_moveit_config/config/joint_limits.yaml` — 加速度上限のみ |
| 解析IK（決定論・8分枝列挙） | `~/ur5e_planning_ws/src/ur_planning_bench/src/ur_analytic_ik.hpp` |

`joint_limits.yaml` を編集した場合、xacro が読むのは install 配下なので
`colcon build --packages-select ur_description` が必要。

---

## 解析の再現

すべて `results/leaf5_sweep.csv` の `detail` 列に記録された `qend=[...]`（IKが返したゴール関節角）
から導出している。このログがなければ本分析は不可能だった。

```bash
# 巻き付き軸数 vs exec_t
cd ~/ur5e_sim && python3 - <<'EOF'
import csv, re, math, collections, statistics as st
PI=math.pi
rows=list(csv.DictReader(open('results/leaf5_sweep.csv')))
qmap={}
for r in rows:
    m=re.search(r'qend=\[([^\]]+)\]', r.get('detail',''))
    if m and r['phase']=='COARSE' and r['joint_travel'] not in ('','nan'):
        qmap[(r['run_id'], round(float(r['joint_travel']),4))]=[float(x) for x in m.group(1).split('|')]
pairs=[]
for r in rows:
    if r['phase']!='COARSE' or r['event']!='TRY': continue
    if r['exec_t'] in ('','nan') or float(r['exec_t'])<1.0: continue
    k=(r['run_id'], round(float(r['joint_travel']),4))
    if k in qmap: pairs.append((qmap[k], float(r['exec_t'])))
w=lambda q: sum(1 for i in (0,3,4,5) if abs(q[i])>PI)
g=collections.defaultdict(list)
for q,et in pairs: g[w(q)].append(et)
for k in sorted(g): print('%d軸: n=%3d median=%6.2f'%(k,len(g[k]),st.median(g[k])))
EOF

# 分散分解（同一run・同一分枝 = プランナのみ）
cd ~/ur5e_sim && python3 - <<'EOF'
import csv, re, math, collections, statistics as st
PI=math.pi; wrap=lambda a:(a+PI)%(2*PI)-PI
def cv(v):
    m=sum(v)/len(v); return math.sqrt(sum((x-m)**2 for x in v)/(len(v)-1))/m
rows=list(csv.DictReader(open('results/leaf5_sweep.csv')))
by=collections.defaultdict(list)
for r in rows:
    m=re.search(r'qend=\[([^\]]+)\]', r.get('detail',''))
    if m and r['phase']=='COARSE' and r['event']=='CAND' and r['joint_travel'] not in ('','nan'):
        q=[float(x) for x in m.group(1).split('|')]
        by[r['run_id']].append((tuple(round(wrap(x),1) for x in q), float(r['joint_travel'])))
groups=[]
for rid,v in by.items():
    g=collections.defaultdict(list)
    for sig,jt in v: g[sig].append(jt)
    groups += [j for j in g.values() if len(j)>=3]
print('同一分枝グループ %d, CV中央値 %.3f (=プランナのみ)'%(len(groups), st.median([cv(j) for j in groups])))
allruns=[[jt for _,jt in v] for v in by.values() if len(v)>=4]
print('分枝自由 run %d, CV中央値 %.3f (=IK+プランナ)'%(len(allruns), st.median([cv(v) for v in allruns])))
EOF
```

planning_ws 側:

```bash
cd ~/ur5e_planning_ws && python3 - <<'EOF'
import csv, collections, math, statistics as st
def cv(v):
    m=sum(v)/len(v); return math.sqrt(sum((x-m)**2 for x in v)/(len(v)-1))/m
for f,label in [('lv1_result_N100','Lv.1 単柱'),('lv2_result_N100','Lv.2 薄壁+穴')]:
    rows=list(csv.DictReader(open('results/%s.csv'%f)))
    by=collections.defaultdict(list)
    for r in rows:
        if r['plan_success']=='1' and r['joint_travel_rad'] not in ('','nan','0'):
            by[r['planner_id']].append(float(r['joint_travel_rad']))
    print('=== %s ==='%label)
    for p,v in sorted(by.items(), key=lambda x:-len(x[1])):
        if len(v)>=5: print('  %-24s n=%3d CV=%.3f'%(p.replace('kConfigDefault',''),len(v),cv(v)))
EOF
```

---

## ゼミ等で述べる際の注意

**言えること**
- ばらつきは2つの独立なランダム源の合成。プランナが主要因、IKが副次要因
- RRTConnect の CV ≈ 0.27〜0.28 は2環境で独立に一致 → アルゴリズム固有の性質
- 最適化系プランナで分散が約1/6（N=100、直接測定）
- 直交合成のため片方のみの対策では17〜30%減、両方で44〜66%減

**言わないほうがよいこと**

| ✗ | 理由 |
|---|---|
| 「原因はKDL」 | KDLは仕様どおり動作。差し替えても直らない |
| 「原因はOMPLではなくIK」 | 逆。プランナのほうが寄与が大きい。プランナ比較の成果を自ら取り下げることになる |
| 「63%対37%」 | n=3〜4 からの推定。「6:4程度」まで |
| 「可動域制限で直る」 | 現モデルへの過剰適合。かつプランナ由来には無効 |

`~/ur5e_planning_ws` で OMPL を疑ってプランナ比較を行った判断は、**寄与の大きいほうを先に攻めていた**
ということであり、見当違いではない。正確には「主要因を正しく特定していたが、第二要因を見落としていた」。
かつ同比較実験は対策（最適化系でCV 1/6）まで既に発見している。
