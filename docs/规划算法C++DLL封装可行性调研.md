# 规划算法封装为 C++ DLL 并由 Python 调用 — 可行性调研

> 背景：纯 Python 侧已完成近邻索引、宽相、解析距离、精确 LRU 等加速（见 `算法加速优化方案.md`），端到端 Bi-RRT 相对最初 BASE 约 **−86%～−89%**。继续用线程并行多种子被 **GIL** 卡住（线程池反而更慢；进程池朴素方案约 **1.08×**）。本文评估把规划相关算法下沉为 **C++ DLL + Python 调用** 的可行性、边界与推荐路线。  
> 日期：2026-11-26 · 针对本仓库 `arm-planner`（CS66 / Bi-RRT / 碰撞检测现状）。

---

## 1. 结论摘要

| 问题 | 结论 |
|------|------|
| **技术上是否可行？** | **可行**。业界常见（OMPL、Drake/pydrake、Tesseract、各类 RRT pybind 封装）；Windows 上以 MSVC 产出 `.dll` / `.pyd`，Python 用 **pybind11 / nanobind**（推荐）或 ctypes 调用均可。 |
| **能否绕开 GIL 再提速？** | **仅当热路径整段在 C++ 内跑、且不回调 Python** 时，可用 `gil_scoped_release` 真正多线程并行。若碰撞仍留在 Python 回调，规划循环每步抢 GIL → **几乎无并行收益**。 |
| **对本项目的价值** | **单线程**：C++ 化碰撞 + FK + 近邻/Bi-RRT 有望再降墙钟（量级依赖移植完整度，经验上热路径常 **数倍～一个量级**）。**多线程**：多种子 / 多算法对比可在释放 GIL 后接近线性墙钟收益（需每线程独立场景副本）。 |
| **最大风险** | 真正热点是 **碰撞 + FK**，不是 Bi-RRT 控制流本身。只把 `bi_rrt.py` 译成 C++、碰撞仍调 Python → **收益很小**。mesh/FCL/自碰已接 `python-fcl`，C++ 侧需重接 FCL 或复用同库 ABI。 |
| **是否建议立刻全量重写？** | **不建议一口吃掉**。建议分阶段：先 **碰撞几何核 + FK** 下沉并测，再 **Bi-RRT + NearestIndex**，最后再考虑多种子并行产品开关。Python 服务 / GUI / OpenAPI 保持外层。 |

**一句话**：C++ DLL 路线**可行且与「再提速」目标匹配**，但必须把 **规划器与碰撞检测一起** 放进无 GIL 区间；否则只是换了语言，GIL 问题依旧。

---

## 2. 现状与 GIL 瓶颈（本仓库证据）

### 2.1 已耗尽的 Python 内加速

参见 `算法加速优化方案.md`：NearestIndex、中点序、capsule/OBB 宽相、解析段–AABB、精确 `tobytes` LRU、可选 Numba。稳态硬对 Bi-RRT 约 **1.6–2.0 s**（同 iters），相对最初 BASE 约 **−89%**。

### 2.2 并行实验（E4）

| 方式 | 结果 | 含义 |
|------|------|------|
| `ThreadPoolExecutor` 多种子 | **慢于串行** | 纯 Python 规划持有 GIL，线程争用无收益 |
| `ProcessPoolExecutor` 朴素满跑 | ~**1.08×** | 可绕过 GIL，但 Windows spawn + 每进程重载模型贵 |

因此：**「再提速」若指望多核，必须在扩展内释放 GIL，或接受重型进程池工程化。** C++ DLL 是前者的正统解。

### 2.3 热点画像（定性）

单次 Bi-RRT 迭代大致：

```
采样 → nearest → steer → is_segment_valid（多次 is_state_valid）
                         ├─ FK / 连杆几何
                         ├─ 宽相 + 窄相（胶囊 / OBB / FCL / GJK / 自碰）
                         └─ 可选 LRU
```

控制流（几十行 Python）占比低；**碰撞与 FK** 调用次数随 `collision_resolution` 与树规模放大。Numba 只加速段–AABB 核时端到端接近噪声，说明热点已散在 **FK + 多几何路径 + 解释器调度**。下沉价值最大的是整条 `is_state_valid` / `is_segment_valid` 链，其次才是树扩展循环。

---

## 3. 目标架构（推荐形态）

```
┌─────────────────────────────────────────────┐
│  Python：FastAPI / GUI / 场景 YAML / 轨迹    │
│  PlanningService.run_plan / compare / verify │
└──────────────────┬──────────────────────────┘
                   │ 一次拷贝：q_min/max、障碍 AABB、
                   │ DH、可选 mesh/FCL 句柄、PlanParams
                   ▼
┌─────────────────────────────────────────────┐
│  C++ 核心（.pyd 或 .dll）  gil_scoped_release │
│  • FK + CollisionChecker                    │
│  • NearestIndex / Bi-RRT / RRT …            │
│  • cancel 原子标志 / timeout                 │
│  返回：path、metrics、可选树摘要              │
└─────────────────────────────────────────────┘
```

原则：

1. **边界清晰**：进入 C++ 前把场景与机器人打成纯 C++ 结构；规划全程不碰 `PyObject`。  
2. **释放 GIL**：`py::call_guard<py::gil_scoped_release>()` 包住 `plan()`（pybind11 官方做法；Drake/Tesseract 同类）。  
3. **取消**：`std::atomic_bool`；Python 的 `cancel` 只写标志，C++ 循环轮询（勿在释放 GIL 期间调 Python `cancel()`）。  
4. **双实现**：初期保留纯 Python planner 作对照与无扩展时的回退。

---

## 4. 调用方式对比

| 方案 | 形态 | GIL 释放 | 工程体验 | 对本项目 |
|------|------|----------|----------|----------|
| **ctypes / cffi + 纯 C ABI DLL** | `planner.dll` 导出 `extern "C"` | 可：C 函数内全是原生码则不持 GIL | ABI 手写、结构体打包、无异常跨界 | 可行；适合极薄 C API，长期维护差 |
| **pybind11 → `.pyd`** | 扩展模块 `arm_planner_cpp` | **一等公民**（`call_guard` / `gil_scoped_release`） | STL/Eigen 绑定成熟；可抛 C++ 异常到 Python | **首选** |
| **nanobind** | 同上，更轻 | 同左；文档强调 threading 规则 | 编译更快、依赖更瘦 | 与 pybind11 同级备选 |
| **Cython** | `.pyd` | `nogil` 块 | 语法近 Python，但 mesh/FCL 互操作别扭 | 中等；不如直接 C++ 控热点 |
| **subprocess / 独立 C++ 进程** | 可执行文件 + stdin/JSON | 进程级隔离 | 无 GIL；IPC 与打包重 | 多种子墙钟可用；延迟与部署成本高 |

**推荐**：**C++ 核心 + pybind11（或 nanobind）扩展**，Windows 产出 `arm_planner_native.pyd`（本质是 DLL）。对外若坚持「DLL」产品口径，可再包一层 `extern "C"` 供非 Python 客户端；**主路径仍用 pybind**，避免手写编组。

不推荐：仅 ctypes 调「无碰撞的 Bi-RRT」，碰撞用 Python 回调——与 DIRRT 一类绑定类似，回调内会 `gil_scoped_acquire`，**多线程收益被串行化**。

---

## 5. 必须一起下沉的范围

### 5.1 最小有效集（否则不值得做）

| 模块 | 现状 | C++ 必要性 |
|------|------|------------|
| `CollisionChecker.is_state_valid` / `is_segment_valid` | `scene/collision.py` | **必须** |
| DH FK | `robot/dh.py` | **必须**（状态检测每点一次） |
| 宽相 / 段–AABB / OBB-SAT | 同 collision | **必须**（L0/aabb 主路径） |
| `NearestIndex` | `planners/nn_index.py` | 强烈建议（与循环同在 C++） |
| Bi-RRT / RRT 扩展循环 | `planners/bi_rrt.py` 等 | **必须**（与碰撞同编译单元才无回调） |

### 5.2 第二阶段

| 模块 | 说明 |
|------|------|
| Shortcut | 同分辨率；逻辑简单，宜随 Bi-RRT 一并移植 |
| mesh 模式 + FCL | 链 `libfcl` / 与 `python-fcl` 同版本原生库；或 C++ 内嵌 BVH |
| 凸包 GJK / 自碰 | 已有 Python 实现，可平移 |
| 轨迹 densify 碰撞复核 | 可调用同一 C++ `validate_qs` 批量接口 |

### 5.3 可留在 Python

- FastAPI / OpenAPI / 登录 / 导出 PNG  
- 场景 YAML、构型切换、工具 OBB 配置 UI  
- 时间轨迹定时（梯形/S 曲线）— 非规划热点；若需可后移  
- 算法注册表、参数校验、中文错误文案  

### 5.4 接口草图（概念）

```text
struct RobotModelCpp { dof; q_min; q_max; dh[]; link_radius; meshes? };
struct SceneCpp { collision_mode; check_self; obstacles[]; };
struct PlanRequest { start; goal; seed; step; reso; max_iter; timeout_ms; algo; };
struct PlanReply { success; path[][]; n_iters; n_nodes; time_ms; message; };

PlanReply plan_bi_rrt(const RobotModelCpp&, const SceneCpp&, const PlanRequest&,
                      std::atomic_bool* cancel);
```

Python：

```python
# 伪代码
with gil 已由 binding 释放:
    reply = native.plan_bi_rrt(robot_blob, scene_blob, req, cancel_flag)
```

---

## 6. 性能预期（量级，非承诺）

| 场景 | 预期 | 依据 |
|------|------|------|
| 单线程，仅 Bi-RRT 控制流 C++、碰撞仍 Python | **~0–15%** | 热点不在控制流；且每次碰撞抢 GIL |
| 单线程，碰撞+FK+Bi-RRT 全 C++（L0/aabb） | **约 2×～5×** 墙钟（题面相关） | 去掉解释器与 NumPy 调度；紧循环 + 可内联 |
| 单线程 + mesh/FCL | 相对 L0 仍更贵；相对现 Python+FCL **中等收益** | FCL 本已是原生；收益在少跨语言与自碰批处理 |
| 多线程 N 种子，全 C++ 且释放 GIL | 墙钟接近 **~min(串行)/N**（受核数与题面） | 对比当前线程池无效、进程池 ~1.08× |
| 多算法 compare | 可并行跑多个 `plan_*` | 产品向「对比更快」 |

验收必须继续遵守：`collision_resolution` 不放粗、无假自由；固定种子下路径/iters 与 Python 参考实现对齐（或允许实现细节差但最终全分辨率复查等价）。

---

## 7. 工程与部署（Windows / 本项目约束）

| 项 | 说明 |
|----|------|
| 工具链 | MSVC（与 win-win 打包机一致）；CMake 生成 `Release` `.pyd` |
| 依赖 | Eigen（FK/几何）、可选 FCL+CCD；避免强依赖整份 ROS |
| 与现打包 | PyInstaller / 桌面壳需带走 `.pyd` 及 FCL 等 DLL；缺原生依赖时 **回退 Python 实现** |
| 调试 | 保留 `ARM_PLANNER_NATIVE=0` 强制纯 Python；对照脚本复用 `_bench_*` |
| 测试 | 同一批种子：success、iters、path 碰撞复查、耗时；自碰用例回归 |
| 人力粗估 | 碰撞+FK+Bi-RRT MVP：**2–4 人周**；全算法+mesh/FCL+并行产品化：**6–10 人周** 量级（视熟悉度） |

---

## 8. 风险与误区

| 风险 | 说明 | 缓解 |
|------|------|------|
| **半吊子移植** | 只译 RRT、碰撞回调 Python | 明确「最小有效集」门禁；基准不达标不合并 |
| **语义漂移** | C++ 宽相/中点序与 Python 不一致 → 假自由或更慢 | 逐函数黄金向量测试；随机构型 bit 级对照 |
| **取消/超时** | 释放 GIL 后不能调 Python 回调 | 原子标志 + 超时用 `steady_clock` |
| **线程安全** | 多线程共享一份 mesh/FCL 模型 | 每任务拷贝场景或只读共享+无状态查询；禁止共享可变 LRU |
| **FCL 双份** | Python `python-fcl` 与 C++ 链两套 | 统一版本；或 mesh 模式短期仍走 Python、仅 L0/aabb 加速 |
| **可维护性** | 双栈长期分叉 | 算法以 C++ 为准后，Python 规划器标 deprecated；文档标明真源 |
| **期望管理** | 直连快路径题本就毫秒级 | C++ 主要利好 **硬绕障与 compare/多种子** |

---

## 9. 替代与补充方案（不必互斥）

| 方案 | 与 C++ DLL 关系 | 备注 |
|------|-----------------|------|
| 进程池 + 共享模型预热 + 先胜取消 | 不换语言 | 可先做产品开关；仍有 spawn 成本 |
| 接入 OMPL（C++）再 pybind | 买现成规划器 | 碰撞模型需 OMPL StateValidityChecker，与现 URDF/FCL 对接工作量不小 |
| Python 3.13+ free-threading | 减 GIL | 生态与依赖（NumPy/FCL 轮子）尚未作为本项目基线 |
| 更多 Python 微优化 | 边际 | 文档 §6 已列增量 KD 等，难破 GIL 墙 |

---

## 10. 推荐落地路线

### 阶段 A — 可行性钉死（约 1 周）

1. CMake + pybind11 空模块，`plan_sleep` 带 `gil_scoped_release`，用线程池证明多线程墙钟下降。  
2. 移植 **DH FK + L0 胶囊碰撞 + is_segment_valid（中点序）**，Python 对照 1e4 随机 `q`。  
3. 单线程基准：纯 Python collision vs native collision（不含 RRT）。

**出门条件**：判定一致；状态/段检测明显快于 Python。

### 阶段 B — Bi-RRT MVP（约 1–2 周）

1. C++ `NearestIndex` + `BiRRT`，参数对齐 `PlanParams`。  
2. `PlanningService`：若 native 可用且 `algorithm==bi_rrt` 且模式为 sphere_approx/aabb，走 native。  
3. 硬对种子 `(7,11,13)` 与 `_bench_*` 对照。

**出门条件**：成功率与安全性不降；单线程硬对明显快于当前 ~1.6–2 s 量级。

### 阶段 C — 产品能力（可选）

1. mesh/FCL、自碰、轨迹批量 `verify`。  
2. 多种子 / compare 线程并行（释放 GIL）。  
3. 打包与回退；更新 `算法加速优化方案.md` / 详细设计。

---

## 11. 与现有文档的关系

| 文档 | 关系 |
|------|------|
| `算法加速优化方案.md` | Python 内加速已做完；E4 证明 GIL/进程池边界；本文接「下一步 native」 |
| `碰撞检测原理与升级方案.md` | 数模/FCL/自碰语义；C++ 移植必须保持同语义 |
| `详细设计.md` §5/§6 | 规划器与碰撞接口；native 应作为同协议后端，不改 REST 外形 |

---

## 12. 最终建议

1. **可行性：高** — 技术路径清晰，与「GIL 限制再提速」问题直接对应。  
2. **前提：碰撞与 FK 必须进 DLL/扩展** — 否则不要开坑。  
3. **绑定：pybind11/nanobind + 释放 GIL** 优于纯 ctypes 叙事；DLL 可作为 C ABI 附加。  
4. **节奏：A→B 小步验证**；用现有 CS66 硬对基准说话，再决定是否上 mesh 与多线程产品开关。  
5. **短期若只要墙钟、不愿维 C++**：可并行评估「预热进程池 + 先胜取消」，但天花板与工程脏度通常不如干净的 native 核心。

---

## 13. 实现过程记录（已落地）

### 13.1 阶段 A — 脚手架 + GIL + L0 碰撞

| 步骤 | 内容 | 结果 |
|------|------|------|
| A0 | 工具链：VS 2022 BuildTools 14.44 + pip `pybind11`/`cmake` | 可用；本机无系统 PATH 的 cmake/`cl`，经 `vcvars64.bat` 构建 |
| A1 | `native/`：CMakeLists + `setup_native.py` + `scripts/build_native.ps1` | 产出 `arm_planner_native.cp314-win_amd64.pyd` |
| A2 | `sleep_nogil` / `parallel_sleep_demo` | **4 线程 × 200 ms 睡眠 → 墙钟 205 ms**（≈并行，证明释放 GIL） |
| A3 | C++ MDH/标准 DH FK + L0 胶囊（宽相 + 段–AABB 三分化）+ 中点序 `is_segment_valid` + 工具 OBB | 与 Python 对照 |
| A4 | 随机 400 构型 `is_state_valid` | **mismatch=0/400**；python 195.1 ms vs native **4.0 ms（≈48.7×）** |

### 13.2 阶段 B — Bi-RRT + 双后端切换

| 步骤 | 内容 | 结果 |
|------|------|------|
| B1 | C++ `NearestIndex` + Bi-RRT（树交换 / bridge，对齐 Python 结构） | `plan_bi_rrt` 内 `gil_scoped_release` |
| B2 | `native_bridge.py` + `PlanningService` 路由 | `extra.backend` / `ARM_PLANNER_BACKEND` / `GET\|PUT /api/runtime/planner-backend` |
| B3 | GUI「规划后端」下拉 | python / native；未编译时禁用 native |
| B4 | 范围门禁 | 仅 `bi_rrt` + `collision_mode=sphere_approx` 走 native；否则回退 python 并 warning |
| B5 | 硬对 Bi-RRT 种子 7/11/13 | 见 §13.3 |

**未做（阶段 C）**：mesh/FCL/自碰下沉、compare 多线程并行、win-win 打包带走 `.pyd` 的自动化。

### 13.3 测速对比（CS66，L0 `sphere_approx`，本机 2026-11-26）

复现：

```text
powershell -ExecutionPolicy Bypass -File scripts/build_native.ps1
$env:PYTHONPATH='src'; python scripts/_bench_python_vs_native.py
```

| 指标 | python | native (C++ .pyd) | 比值 |
|------|--------|-------------------|------|
| 状态碰撞 400× | 195.1 ms | **4.0 ms** | **≈48.7×** |
| 状态判定一致 | — | **0 mismatch** | — |
| Bi-RRT 硬对均值 | **2213 ms**（ok 3/3，iters≈169） | **36 ms**（ok 3/3，iters≈742） | **≈61×** |
| `PlanningService` 同题 | 2409 ms | **31.5 ms** | **≈76×** |
| GIL 并行睡眠 4×200ms | — | 墙钟 **205 ms** | 近线性 |

说明：

- 对比强制 **L0**，与 native 能力对齐；mesh/自碰仍走 python。  
- Bi-RRT **iters 不必相同**（RNG / 采样细节与 NumPy 非 bit 一致），验收以成功率 + 路径碰撞语义 + 墙钟为准。  
- native 路径规划循环全程无 Python 回调，故可释放 GIL；后续多种子线程并行可在此基础上加。

### 13.4 为什么能快这么多（量级解释）

端到端出现 **几十倍** 不是「算法变聪明了」，也不是把 `collision_resolution` 放粗了（两边同为 `0.08`，状态判定 **0 mismatch**）。主要来自**执行模型差异**：同语义工作在 C++ 紧循环里做完，而 Python 路径每次迭代都要付解释器与对象层开销。

#### 1. 热点本身就是「海量小函数」

Bi-RRT 的时间几乎都花在：

`采样 → nearest → steer → is_segment_valid → 多次 is_state_valid → FK + 胶囊/工具几何`

一条边按 `collision_resolution` 离散后，往往要查 **数十个构型**；整次规划又是 **数百～数千次扩展**。  
Python 侧每个 `is_state_valid` 仍伴随：字节码调度、NumPy 数组构造/广播、`list` 装 FK 矩阵、多层 Python 函数调用。  
单次看起来只有亚毫秒，乘上调用次数后成为秒级。C++ 把同一条链做成**内联友好的原生循环**，常数项差一个数量级很常见；状态微基准 **≈49×** 就是这个常数被直接量出来。

#### 2. 「整段下沉」消除了跨语言回调税

若只把 Bi-RRT 壳子写成 C++、碰撞仍回调 Python，每步都要 `gil_scoped_acquire`，加速会被串行化掉（调研 §4～§5 的半吊子风险）。  
当前 native 把 **FK + L0 碰撞 + 近邻 + Bi-RRT** 放在同一次 `gil_scoped_release` 区间内，规划期间**零 Python 回调** → 解释器开销从「每步一次」变成「进/出各一次」。这是能从「略快」跳到「几十倍」的结构原因。

#### 3. 内存与抽象层更轻

| Python 路径 | Native 路径 |
|-------------|-------------|
| 大量临时 `ndarray` / 4×4 `list` | 栈上/`vector<double>`、手写 `Mat4` |
| 障碍物、工具经对象属性访问 | 连续结构体字段 |
| LRU / 异常路径等 Python 对象簿记 | 热路径几乎无堆分配 |

对「微内核、高调用频率」的碰撞检测，**分配与间接访问**往往比算术本身更贵；C++ Release（`/O2`）后差距会被放大。

#### 4. 与「Python 内已加速 ~89%」不矛盾

`算法加速优化方案.md` 里的 −86%～−89% 是相对**更早的纯 Python BASE**（list 近邻、无宽相等）。  
那一轮已经把 Python 实现推到较优形态；**再往上**会被 GIL + 解释器天花板挡住（线程池无效）。  
Native 对比的是「已经优化过的 Python」，所以：

- 相对旧 BASE：整体可以理解为「先优化 Python，再换执行引擎」的两级收益；  
- 相对当前 Python：表中的 **≈50×～60×** 才是「换 C++ 紧循环」的增量。

#### 5. 端到端比值为什么有时高于状态微基准

| 现象 | 解释 |
|------|------|
| Bi-RRT ≈61×、Service ≈76× > 状态 ≈49× | 规划循环里还有 nearest、steer、树维护、多次段检测；这些在 Python 里同样「碎」，下沉后一起变快 |
| native iters（≈742）> python iters（≈169） | RNG/采样与 NumPy **非 bit 一致**，搜索轨迹不同；墙钟仍低说明**每步更便宜**，不是靠少做碰撞作弊 |
| 直连成功的题 | 两边都很快，看不出几十倍；表中硬对题才反映稳态差距 |

#### 6. 哪些因素不是主因（避免误读）

- **不是**放粗碰撞步长或减少采样点（分辨率相同，状态一致）。  
- **不是**关掉工具/障碍（对照同一 CS66 L0 场景）。  
- **单线程测速不依赖多核**；GIL 释放的价值主要在「将来多种子并行」和「规划时不堵死其它 Python 线程」。本次几十倍来自**单核上的常数优化**。  
- mesh/FCL 模式若仍走 Python，**不会**自动获得同样加速；那是阶段 C 的事。

**一句话**：加速大，是因为规划时间 ≈「碰撞+FK 被调用的次数 × 单次成本」；把整条热路径放进无回调的 C++ 后，单次成本降了一个数量级以上，总时间就按同一因子缩小。

### 13.5 如何选择两条路线

| 路线 | 怎么开 | 适用 |
|------|--------|------|
| **python（当前完整实现）** | GUI「规划后端」= python；或 `PUT /api/runtime/planner-backend {"backend":"python"}`；默认 | mesh / 自碰 / 全算法；可复现与文档语义完整 |
| **native（C++ DLL/pyd）** | 先 `scripts/build_native.ps1`；后端选 native；场景建议 `collision_mode: sphere_approx` | Bi-RRT 硬绕障要速度；可多线程扩展 |

环境变量：`ARM_PLANNER_BACKEND=native|python`。  
单次规划也可在 `params.extra.backend` 覆盖。

### 13.6 新增/修改文件

| 路径 | 作用 |
|------|------|
| `native/include|src/*` | C++ FK / collision / Bi-RRT / pybind 模块 |
| `native/setup_native.py` / `CMakeLists.txt` | 构建 |
| `scripts/build_native.ps1` | VS vcvars 一键编 |
| `scripts/_bench_python_vs_native.py` | 正确性 + 测速 |
| `src/arm_planner/native_bridge.py` | 加载与会话 |
| `src/arm_planner/arm_planner_native*.pyd` | 构建产物（可本地生成，勿强依赖仓库内二进制） |
| `service.py` / `web/server.py` / GUI | 双后端切换 |

---

## 14. 修订记录

| 版本 | 日期 | 说明 |
|------|------|------|
| v0.1 | 2026-11-26 | 首版：基于本仓库加速实验与 GIL 结论，评估 C++ DLL/pybind 可行性与分期 |
| v0.2 | 2026-11-26 | 落地阶段 A/B：构建、GIL 证明、L0 一致、Bi-RRT 双后端与测速（§13） |
| v0.3 | 2026-11-26 | §13.4 补充「为何能快几十倍」：热点×单次成本、整段下沉、与 Python 内加速的关系 |
