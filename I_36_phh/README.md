# THUBO I_36_phh — Yaw → Pitch → Roll 原型

## 当前版本：YPR

**仅用于装配与运动检查，不可直接打印装机、部署或训练。** [YPR MJCF](thubo_i36_ypr.xml) 和六件 `_ypr` STL 独立于旧 YPY。双腿前三轴局部方向为 Z/Y/X；左髋 Roll 是 `J3/A2`，右髋 Roll 是 `J9/A8`。`J0` 仍为浮动根，舵机标签使用实际零起索引 `J1–J12/A0–A11`，不代表硬件总线地址。

### MuJoCo 大模型与独立关节面板

运行 `python view_model.py` 会同时打开 MuJoCo 大模型和**独立的 I36 Joint Control 面板**；该面板的 12 个角度滑块控制同一 MuJoCo 实例，单位为度，直接设置关节姿态，不积分物理。标签只贴在舵机外壳，写明显示序号 `#`、真实 joint ID `J` 与 actuator ID `A`。面板按钮 `Reset angles` 归零，`Foot clash example` 载入左髋 Roll −4° 的离散碰撞样例。若需要原生右侧控件，则运行 `python view_native.py`：在运行状态用 **Control** 写位置目标，暂停后用 **Joint** 设姿态，单位 rad；该演示副本才使用位置执行器，源 MJCF 仍保留部署用力矩接口。实际独立面板见 [截图](results/joint_control_panel.png)。

若未安装 `manifold3d` 和 `trimesh`，独立面板仍可调角度，但状态栏显示未测足板实体交叠。显式选择模型：`python view_model.py --model thubo_i36_ypr.xml`。见 [原生 Control 实测](results/ypr_native_control.png) 和 [12 通道检查](results/ypr_native_check.txt)。

### 紧凑连接件与校核

- Pitch→Roll 轴距 **90 → 75 mm**；二级 X 宽 **68 → 44 mm**，三级 Y 宽 **69.5 → 44 mm**，但三级 X 宽从 **50 → 59.6 mm**。二、三级 STL 合计体积每腿减 **14.0%**。可编辑的 [过渡筋代码](make_ypr_cad.py)、[STEP](results/ypr_cad/third_stage_transition.step) 和 [回读结果](results/ypr_cad/validation.txt) 仅覆盖连接筋，不是整套支架的 STEP。
- 一级安装轴相对底盘下移 12 mm 属候选方案；尚未确认实物固定、紧固件、走线或受力。旧薄层位置的 81 条采样线均测得 10.000 mm 局部材料弦长，不是全件最小壁厚。每侧 31 个 Yaw 单轴姿态未见一级与底盘实体重叠。
- 309 个采样姿态中 39 个有非安装界面冲突，均为双腿互碰；未检出同腿、底盘或板件冲突。底盘与腿的最小采样表面间距约 0.141 mm，不是制造余量。
- 其余关节归零时，左髋 Roll −4° 或右髋 Roll +4° 已见足板重叠（1° 离散步长，不是连续碰撞阈值）。当前 ±30° 是检查用模型限位，**不是安全范围**；下一步需要验证双腿耦合运动域。见 [实体报告](results/ypr_solid_fit.txt) 和 [全身表面报告](results/ypr_surface_audit.txt)。

在本目录用项目 MuJoCo Python 环境运行；几何脚本另需 numpy、trimesh、manifold3d、python-fcl、scipy、shapely、rtree。构建脚本还使用共享技能的 build123d 环境。

```bash
python view_model.py
python view_native.py --check
python view_assembly.py --check
python view_assembly.py --exploded
python build_ypr.py
python check_ypr_fit.py
python check_clearance.py --candidate thubo_i36_ypr.xml --sweep-steps 9 --samples 96
```

---

## 历史对照：YPY（旧 Distal Yaw，不是当前设计）

**状态：已用 MuJoCo 加载与采样检查；仍有双腿干涉，不是可打印、可部署或可训练的发布版本。**

## 资产与修改

- `thubo_i36_ypy.xml`：两侧髋链从上到下为 yaw / pitch / distal yaw；零位轴分别为 Z/Y/Z，暂定范围 ±15° / ±45° / ±15°。左右各保留 6 路驱动，膝/踝限位不变。
- `baseline.xml` 及对应 STL：来自本机 `THUBO_deploy_phh/MODEL_I35_FOOT88`，未经修改。原 I_36_phh 目录没有装配模型，所以这是 **I35 对照**，不是原 I36 实测基线。
- 保留原件 `meshes/I36_one_piece_print.stl` 与 `meshes/plate_v1.STL`，按四角孔做候选装配。将新版板件作为一个独立网格使用；未改板件原始三角面。两个配准方向里，选择内侧四孔布局较接近的方向；四角对中时，内侧四孔仍有约 2 mm 的共同偏移，其他内孔不保证对齐。
- 重做左右一级至三级支架的连接段。一级按底盘轮廓做局部让位；二、三级轴间距从 75 mm 增至 90 mm，连接筋外绕；第三级保留原膝座接口形状，避免样机初版的深屈膝碰撞。初始根部高度相应加 15 mm，保持原足底高度。
- 质量、惯量和普通仿真碰撞包络仍是 I35 参考值；拆下的旧托盘、电子件和新版板件没有做质量重分配。未更新策略、标定或硬件控制配置。

## 检查结果

1. MuJoCo 3.11.0 加载 15 个网格和 12 个驱动器。零位没有检出非安装界面三角面相交。闭合 STL 布尔扫描在限定采样内未检出底盘与一级、同侧 1/2/3 三级支架之间的体积重叠。底盘与新版板件的配合位置未检出体积重叠。
2. 全身检查每版各 309 个不同姿态。I35 对照 47 个姿态有非安装界面相交；I36 候选 26 个，均为双腿互碰。两版关节空间不同，这不是同比安全改善比例；共用关节的同角度随机样本均为 8/96 个姿态。
3. 候选版的底盘—一级支架最小采样表面间距约 0.201 mm，板件—腿部最小约 15.400 mm。这些是 STL 名义间距，不是制造余量。一级电机到一体件最近约 0.700 mm，不代表已有实物固定接口。台阶、螺丝头、走线及受力需另核。
4. 有明确的足板干涉：其余关节为零，左侧任一级 yaw 单独到 −15°、或右侧到 +15°，双足板都出现约 9.112 mm³ 水密网格交叠；单独到 ±14° 的对应采样未见交叠。连续阈值和耦合安全域未确定，不能把 ±14° 当安全限位。
5. FCL 按原 STL 三角面检查，安装界面单独列出且并未隐藏。STS3250 网格不水密，安装界面有无相交不等于装配通过。检查为离散、固定根部的几何采样，不是动态仿真或全行程认证。

## 复现

进入本目录，用包含以下包的 Python 环境执行：`mujoco==3.11.0`、`numpy==2.5.5`、`trimesh==5.2.2`、`manifold3d==4.0.0`、`python-fcl==0.7.0.11`、`Pillow==13.0.0`。装配窗口不需要 FCL 或网格布尔包；关节面板另需 Python 的 Tk 支持。缺少 `manifold3d` 或 `trimesh` 时仍可拖动，但不显示实体交叠量。

```bash
python view_model.py
python view_assembly.py --model thubo_i36_ypy.xml --exploded
python view_assembly.py --model thubo_i36_ypy.xml --check
python build_candidate.py
MUJOCO_GL=egl python check_assembly.py --render-dir results
python check_clearance.py --sweep-steps 9 --samples 96 --seed 36
```

### 舵机标签与关节角度

原生 Viewer 保持浮动基座的零位，不积分动力学。由于 MuJoCo 被动 Viewer 的内置 Joint 滑块只读，使用同一进程打开的 **I36 Joint Control** 窗口拖动角度（单位为度），无需运行仿真或发真机指令。只在 12 个舵机外壳上标标签。`J` 是 `mjModel` 的实际 0 起关节索引；`A` 是实际 0 起 actuator 索引；`#` 是 1 起显示序号，不是已核对过的硬件总线地址。浮动基座是 `J0`，没有舵机。

| 从上到下 | 左舵机 | 右舵机 |
|---|---|---|
| Yaw | `#2 J1/A0` | `#8 J7/A6` |
| Pitch | `#3 J2/A1` | `#9 J8/A7` |
| Distal yaw | `#4 J3/A2` | `#10 J9/A8` |
| Knee pitch | `#5 J4/A3` | `#11 J10/A9` |
| Ankle pitch | `#6 J5/A4` | `#12 J11/A10` |
| Ankle roll | `#7 J6/A5` | `#13 J12/A11` |

点 **Reset angles**，然后把 `#2` 或 `#4` 单独拖到 `−15°`（右侧则将 `#8` 或 `#10` 单独拖到 `+15°`）。有布尔包时面板读取两块原始足板 STL 的交叠体积，约 `9.112 mm³`；它不是 MuJoCo 接触求解器的接触值。点击 **Foot clash example** 或在 Viewer 按 `K` 可直接载入 `#4` 的复现姿态。见 [滑块面板](results/joint_slider_acceptance.png)。

### 装配演示

独立装配窗口使用相同 STL；`E` 爆炸、`A` 合拢、`[` / `]` 分步调节、`B` 看板件、`V` 返回全景。`H` 可临时显示孔位标记（四角绿色，内孔橙色），`L` 仅切换舵机标签，默认都关闭。爆炸方向是展示用，不代表真实拆装方向。底盘与一级舵机的固定方式仍未验证。见 [爆炸视图](results/assembly_view.png)。

### 强度筛查

见 [截面与四面体网格报告](results/structure_screening.md)。一级让位位置在左右各一个 2×2 mm 采样区域内测到约 0.20 mm 的残余层，是优先处理项；二级连接筋根部和三级双臂过渡也已量出截面。六件均可生成原始四面体网格，但一级网格有大量低质量单元，不能直接做可信的应力分析。首先修掉薄屑、整理过渡，再补材料、打印方向、固定边界和载荷，做网格收敛与试验。商业 CAD 不是必需品，精确修补这些特征时可选 CAD。

干涉结果见 [实体交叠报告](results/solid_fit.txt)、[全身三角面报告](results/surface_audit.txt)，以及 [零位](results/neutral.png)、[髋部组合姿态](results/hips_sweep.png)、[脚板冲突姿态](results/feet_interference.png)。
