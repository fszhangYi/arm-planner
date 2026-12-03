/**
 * Arm Planner multi-tour teach catalog.
 * Each tour is a guided highlight walkthrough; `build(id, api)` returns steps.
 */
(function (global) {
  "use strict";

  var CATALOG = [
    {
      id: "quick_start",
      title: "五步主路径（推荐）",
      badge: "入门",
      minutes: 3,
      summary: "构型 → 场景 → 规划 → 回放 → 录像，一次走完日常主流程。",
    },
    {
      id: "empty_scene",
      title: "空场景快速规划",
      badge: "入门",
      minutes: 2,
      summary: "不布障碍也能规划；学会跳过场景、直接 Ctrl+Enter。",
    },
    {
      id: "scene_draw",
      title: "三维手绘障碍",
      badge: "场景",
      minutes: 2,
      summary: "在画布上切换球/盒绘制，理解障碍如何进碰撞检测。",
    },
    {
      id: "teach_pose",
      title: "示教起终点与构型位姿",
      badge: "规划",
      minutes: 2,
      summary: "恢复示教起终点、改中栏位姿，看画布如何跟着刷新。",
    },
    {
      id: "r5_r9_compare",
      title: "R5/R9 路径对比",
      badge: "优化",
      minutes: 2,
      summary: "顶栏「路径对比」叠画基线 / R5 / R5+R9 差异。",
    },
    {
      id: "r8_moveit",
      title: "R8 MoveIt 旁路",
      badge: "MoveIt",
      minutes: 3,
      summary: "展开 MoveIt 面板与 MotionPlanning 设置；理解无头规划 / 同步拉回。",
    },
    {
      id: "gplus_g17",
      title: "G+ G1–G7 示教（逐步介绍）",
      badge: "G+",
      minutes: 10,
      summary:
        "逐模块打开「怎么做/契约」，介绍每个 teach_step；示教不代跑「跑一次」或一键准备。",
    },
    {
      id: "gplus_g8",
      title: "G8 R8 / MoveIt 旁路",
      badge: "G+",
      minutes: 4,
      summary: "逐步介绍 G8 teach_steps 与 R8 面板；示教不代跑。真 KPI 需 Linux ROS。",
    },
    {
      id: "gplus_g9",
      title: "G9 TOPP 重赋时",
      badge: "G+",
      minutes: 4,
      summary: "逐步介绍规划→TOPP→白盒→恢复；示教不代跑。配方 ec616_gplus_g9。",
    },
    {
      id: "gplus_g11",
      title: "G11 动力学辨识步骤",
      badge: "G+",
      minutes: 4,
      summary: "逐步介绍采数→交卷→落盘；示教不代跑。配方 ec616_gplus_g11。",
    },
    {
      id: "gplus_prep",
      title: "G+ 面板与怎么做",
      badge: "G+",
      minutes: 3,
      summary: "打开 G+，用「怎么做」逐步看 teach_steps；示教不代跑一键准备。",
    },
    {
      id: "tool_tcp",
      title: "工具 TCP 与构型核对",
      badge: "标定",
      minutes: 2,
      summary: "左栏工具开关、TCP 与 R6 构型核对区用途。",
    },
    {
      id: "playback_record",
      title: "轨迹回放与多机位录像",
      badge: "导出",
      minutes: 2,
      summary: "倍速回放、打开录像面板、清晰演示预设。",
    },
    {
      id: "execution_export",
      title: "执行契约导出",
      badge: "执行",
      minutes: 2,
      summary: "右栏执行适配器、预览/导出命令契约（本机不连臂）。",
    },
    {
      id: "shortcuts",
      title: "快捷键与帮助",
      badge: "速查",
      minutes: 1,
      summary: "?, Ctrl+Enter, 工作流步骤条与验收清单。",
    },
  ];

  function list() {
    return CATALOG.slice();
  }

  function getMeta(id) {
    for (var i = 0; i < CATALOG.length; i++) {
      if (CATALOG[i].id === id) return CATALOG[i];
    }
    return null;
  }

  function clickEl(sel) {
    var el = document.querySelector(sel);
    if (el) el.click();
  }

  function expandDetails(sel) {
    var el = document.querySelector(sel);
    if (el && el.tagName === "DETAILS") el.open = true;
  }

  /** Per-module teach_steps mirrored from gplus hw_playbook; tour intro only, never runOne. */
  var GPLUS_TEACH = {
    G1: [
      {
        title: "Planner 规划并导出契约",
        body: "顶栏加载 elite_ec616 → 中栏确认起终点 → 点「规划」→ 执行页导出轨迹 JSON。",
        expect: "规划 ok=true；导出含 last trajectory / run_id",
        ui: "中栏「规划」+ 画布旁「执行」→ 导出",
      },
      {
        title: "Client 拉取并执行采数",
        body: "Client 选配方 ec616_gplus_g1：连 Planner → pull-run；真机须急停旁，演示可 dry_run。",
        expect: "Client 侧 measured 就绪（dry_run 亦须标明来源）",
        ui: "arm-client 配方「G1 交卷分析」",
      },
      {
        title: "交卷 G1 分析",
        body: "把 measured 与名义轨迹一并 POST；服务端只做分析，不伪造采数。",
        expect: "报告含跟踪误差、measured_source=client_submitted",
        ui: "G+ 卡 G1 →「怎么做」看 schema；交卷在 Client",
      },
    ],
    G2: [
      {
        title: "在 Planner 查看 G2 剧本",
        body: "展开 G+ → 点 G2「契约」记下 demo 场景 id。",
        expect: "返回 scenarios 列表与 materials_schema",
        ui: "G+ 卡 G2 →「契约」",
      },
      {
        title: "Client 执行注入剧本",
        body: "配方 ec616_gplus_g2 选 scenario；真机须打出期望停因。语义：执行失败 = 剧本通过。",
        expect: "observed_states / log_events 与剧本期望停因一致",
        ui: "arm-client 配方 G2",
      },
      {
        title: "交卷 analyze 对照",
        body: "提交 scenario_id + 观测状态；服务端对照剧本，不代替 Client 注入。",
        expect: "analyze ok； mismatch 时报告标明差异项",
        ui: "Client 交卷；Planner G2 只看报告",
      },
    ],
    G3: [
      {
        title: "先规划出时间轨迹",
        body: "G3 依赖 last_trajectory；空场景短段即可，Ctrl+Enter 规划。",
        expect: "ok=true，摘要区出现轨迹长度",
        ui: "中栏「规划」",
      },
      {
        title: "G3 门禁应 PASS",
        body: "G+ 点 G3「跑一次」；默认软限幅下对最近轨迹做 R3 可执行检查。",
        expect: "gate=PASS 或等价 ok",
        ui: "G+ 卡 G3 → 运行",
      },
      {
        title: "演示 REJECT（可选）",
        body: "params 收紧速度上限；故意 REJECT 验证门禁会拦。",
        expect: "gate=REJECT；本步演示通过",
        ui: "G+ 报告区看 gate 字段",
      },
      {
        title: "可执行才导出",
        body: "导出时带 require_executable=true，与 G3 决策一致。",
        expect: "PASS 可导出；REJECT 应拒绝或警告",
        ui: "执行页导出",
      },
    ],
    G4: [
      {
        title: "载入演示构型",
        body: "顶栏选 elite_ec616；跑分前确认 profile 已加载。",
        expect: "current_profile_id=elite_ec616",
        ui: "顶栏构型下拉",
      },
      {
        title: "G4 批量跑分应通过",
        body: "G+ 运行 G4；可先缩小 scene_ids、n_repeats=1 加快演示。",
        expect: "success_rate 达默认门槛；报告含耗时/路径指标",
        ui: "G+ 卡 G4 → 运行",
      },
      {
        title: "收紧门槛演示 FAIL",
        body: "再次跑 G4，params.success_rate_min=1.01；批跑 FAIL 即验证门槛生效。",
        expect: "ok=false 或 bench FAIL；本步演示通过",
        ui: "G+ 摘要看失败分类",
      },
    ],
    G5: [
      {
        title: "Planner 加载构型",
        body: "核对左栏机器人摘要与 TCP 定义；G5 分析依赖当前 FK 模型。",
        expect: "构型已加载",
        ui: "顶栏 elite_ec616",
      },
      {
        title: "Client 示教采点备料",
        body: "配方 ec616_gplus_g5：采集法兰/TCP 实测；无 measured 时 analyze 为 incomplete。",
        expect: "materials 含 tcp、measured_flange、measured_tcp",
        ui: "arm-client 配方 G5",
      },
      {
        title: "交卷 FK 残差分析",
        body: "POST analyze；服务端对比模型与实测，不伪造测点。",
        expect: "残差报告；超差时 FAIL",
        ui: "G+ G5「契约」看 schema",
      },
      {
        title: "可选：故意超差演示",
        body: "fk_self 路径可改实测制造 FAIL；manual 路径跳过本步。",
        expect: "FAIL 时报告标明超差轴",
        ui: "Client 交卷参数",
      },
    ],
    G6: [
      {
        title: "触发一次规划",
        body: "成功或失败均可；G6 读 last_result 做诊断。可故意收紧障碍制造失败。",
        expect: "last_result 有记录",
        ui: "中栏「规划」",
      },
      {
        title: "G6 诊断与冻结包",
        body: "G+ 点 G6；报告含 reason_code 与参数快照。",
        expect: "reason_codes 中之一；含 frozen_params",
        ui: "G+ 卡 G6 → 运行",
      },
      {
        title: "换种子重试（可选）",
        body: "reseed_retry=true 演示自动换种子再规划。",
        expect: "新 seed 与重试结果写入报告",
        ui: "G+ 报告 / Client 配方 ec616_gplus_g6",
      },
    ],
    G7: [
      {
        title: "中栏填起终点",
        body: "接近/过程/撤离三段模板依赖当前 q_start/q_goal。",
        expect: "报告含三段关节路点",
        ui: "G+ G7 → 运行；或「应用到表单」",
      },
      {
        title: "分段规划并合并（可选）",
        body: "plan_segments=true 时每段单独规划再合并为 last_trajectory。",
        expect: "store_merged 后三维可回放",
        ui: "G+ 摘要 + 中栏起终点",
      },
      {
        title: "契约版本核对",
        body: "导出/下游 Client 应识别合同版本字段。",
        expect: "报告 contract_version 一致",
        ui: "执行页导出",
      },
    ],
    G8: [
      {
        title: "Planner 跑 G8 离线骨架",
        body: "Windows 本机可跑契约骨架；真 KPI 需 Linux ROS。",
        expect: "报告含 assumed_apis / blocked_reason",
        ui: "G+ → G8「怎么做」后自行「跑一次」",
      },
      {
        title: "R8 MoveIt 同题对照",
        body: "中栏展开 R8：sync 场景 → 无头 plan 或 RViz 拉回紫线。",
        expect: "有 ROS 时 pull-path 叠画；无则看 API 错误指引",
        ui: "R8 面板 / 示教 r8_moveit",
      },
    ],
    G9: [
      {
        title: "规划成功后再 TOPP",
        body: "G9 不改几何，只重算时间律；须先有 last_trajectory。",
        expect: "ok=true",
        ui: "中栏规划",
      },
      {
        title: "G9 插件重赋时",
        body: "选 lab/demo profile；可看峰值 qd/qdd 报表。",
        expect: "重赋后轨迹可回放；compare_only 不覆盖",
        ui: "G+ G9 → 运行",
      },
      {
        title: "白盒 API（可选）",
        body: "POST /api/plan/topp-retime 与 G9 同能力。",
        expect: "GET last/topp-retime 可读快照",
        ui: "API / Client 配方",
      },
      {
        title: "恢复基线",
        body: "restore_baseline=true 撤销覆盖 last_trajectory。",
        expect: "轨迹回到快照",
        ui: "G+ G9 params",
      },
    ],
    G11: [
      {
        title: "Planner 加载构型",
        body: "G11 辨识结果写入当前构型 dynamics.yaml；需先 load-profile。",
        expect: "robot 已加载",
        ui: "顶栏构型",
      },
      {
        title: "Client 激励采力矩",
        body: "配方 ec616_gplus_g11：record/start → 激励运动 → samples → stop。",
        expect: "samples 含 t,q,qd,qdd,tau",
        ui: "arm-client 配方 G11",
      },
      {
        title: "交卷 OLS/RLS 辨识",
        body: "POST G11/analyze；dry_run 可用合成样本验收算法。",
        expect: "gate PASS/WARN/FAIL + residual_rms",
        ui: "G+ / API analyze",
      },
      {
        title: "持久化与复核",
        body: "成功辨识写入 profile dynamics.yaml；GET params 复核。",
        expect: "persisted_to 非空",
        ui: "GET /api/model/dynamics/params",
      },
    ],
  };

  function build(id, api) {
    api = api || {};
    var sleep = api.demoSleep || function (ms) {
      return new Promise(function (r) {
        setTimeout(r, ms);
      });
    };
    var pid = (api.pickDemoProfileId && api.pickDemoProfileId()) || "elite_ec616";

    function gplus() {
      return window.ArmPlannerGplus;
    }

    function pushGplusTeachWalk(out, gid, kind) {
      var steps = GPLUS_TEACH[gid] || [];
      out.push({
        title: gid + " · 打开说明书",
        body:
          kind === "schema"
            ? "点哪里：" +
              gid +
              "「交卷契约」。期望：摘要列出 schema / 材料字段。示教不代跑、不点「一键」。"
            : "点哪里：" +
              gid +
              "「怎么做」。期望：摘要列出 teach_steps。示教不点「跑一次」代跑——听完子步骤后自己操作。",
        selector: '#gplusCards .gplus-card[data-gid="' + gid + '"]',
        wf: "plan",
        run: async function () {
          if (!gplus()) return;
          if (kind === "schema" && gplus().showSchema) await gplus().showSchema(gid);
          else if (gplus().showHw) await gplus().showHw(gid);
        },
      });
      for (var i = 0; i < steps.length; i++) {
        (function (ts, idx, isLastMod) {
          out.push({
            title: gid + " 子步骤 " + (idx + 1) + "：" + (ts.title || ""),
            body:
              "点哪里：" +
              (ts.ui || "按「怎么做」自行操作") +
              "（示教不代跑）。\n说明：" +
              (ts.body || "") +
              "\n期望：" +
              (ts.expect || "见摘要") +
              "\n失败：对照摘要/报告；勿跳步。学完后从子步骤①自行操作。",
            selector: '#gplusCards .gplus-card[data-gid="' + gid + '"]',
            wf: "plan",
            nextLabel: isLastMod ? undefined : "下一子步骤",
            run: async function () {
              if (gplus() && gplus().focusCard) gplus().focusCard(gid);
            },
          });
        })(steps[i], i, false);
      }
    }

    if (id === "quick_start") {
      return [
        {
          title: "五步主路径",
          body: "顶栏五步：模型 → 场景 → 规划 → 轨迹 → 导出。这是最常用的日常闭环。",
          selector: ".workflow-steps",
          wf: "model",
        },
        {
          title: "① 选择机械臂构型",
          body: "切换内置/用户构型。演示会加载 EC616（或其它可用六轴）。",
          selector: ".profile-select",
          wf: "model",
          run: async function () {
            if (!api.loadProfileById) return;
            await api.loadProfileById(pid, { silent: true });
            await sleep(500);
          },
        },
        {
          title: "机器人摘要",
          body: "左栏「机器人」卡片显示名称、自由度、工具。日常保持默认即可。",
          selector: "#modelCard",
          wf: "model",
        },
        {
          title: "② 场景障碍（可选）",
          body: "空场景也可规划。演示放入桌面+立柱；也可在三维手绘。",
          selector: "#sceneBlock",
          wf: "scene",
          run: async function () {
            if (api.applyDemoScene) await api.applyDemoScene(pid);
            clickEl('.tab[data-tab="viz"]');
            await sleep(600);
          },
        },
        {
          title: "③ 规划",
          body:
            "点哪里：中栏起终点输入区 →「规划」或 Ctrl+Enter。期望：状态条显示规划中。失败：检查构型是否加载、关节是否越界。",
          selector: "#planPanel",
          wf: "plan",
        },
        {
          title: "正在规划",
          body:
            "点哪里：保持中栏可见。期望：ok 后右侧/摘要出现路点与时间轨迹。失败：看 reason 文案，常为空场景关节限位或障碍过密。",
          selector: ".plan-actions-card",
          wf: "plan",
          busy: true,
          nextLabel: "规划中…",
          run: async function () {
            if (api.runPlan) await api.runPlan();
            await sleep(400);
          },
        },
        {
          title: "④ 三维回放",
          body: "青虚线=路径，琥珀线=轨迹。可用暂停/重播与倍速。",
          selector: "#vizHost",
          wf: "traj",
          run: async function () {
            clickEl('.tab[data-tab="viz"]');
            await sleep(300);
            if (global.ArmViz && ArmViz.resize) ArmViz.resize();
          },
        },
        {
          title: "⑤ 导出录像",
          body: "打开「录像」，用「清晰演示」导出 MP4。",
          selector: "#btnRecordOpen",
          wf: "export",
          nextLabel: "完成",
          run: async function () {
            if (api.openRecordPanel) api.openRecordPanel({ preset: "demo" });
            await sleep(300);
          },
        },
      ];
    }

    if (id === "empty_scene") {
      return [
        {
          title: "空场景也能规划",
          body: "障碍完全可选。本示教强调：跳过场景 → 直接规划。",
          selector: ".workflow-steps",
          wf: "model",
        },
        {
          title: "加载构型",
          body: "先选一个内置构型，保证模型已就绪。",
          selector: ".profile-select",
          wf: "model",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById(pid, { silent: true });
            await sleep(400);
          },
        },
        {
          title: "跳过障碍",
          body: "可点「跳过障碍 / 空场景」类按钮，或保持障碍列表为空。",
          selector: "#sceneBlock",
          wf: "scene",
          run: async function () {
            if (api.skipSceneStep) api.skipSceneStep();
            await sleep(200);
          },
        },
        {
          title: "直接规划",
          body: "中栏确认起终点，点「规划」。空场景通常更快。",
          selector: ".plan-actions-card",
          wf: "plan",
          busy: true,
          nextLabel: "规划中…",
          run: async function () {
            if (api.runPlan) await api.runPlan();
          },
        },
        {
          title: "看结果",
          body: "三维里应看到路径折线；没有障碍时折线通常更直。",
          selector: "#vizHost",
          wf: "traj",
          nextLabel: "完成",
          run: async function () {
            clickEl('.tab[data-tab="viz"]');
          },
        },
      ];
    }

    if (id === "scene_draw") {
      return [
        {
          title: "三维手绘障碍",
          body: "障碍既可以在左栏列表管理，也可以在画布上拖出来。",
          selector: "#vizHost",
          wf: "scene",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById(pid, { silent: true });
            clickEl('.tab[data-tab="viz"]');
            await sleep(300);
          },
        },
        {
          title: "工具栏「绘制」",
          body: "把模式改成球障碍或盒障碍，在画布拖一下即可生成障碍体。",
          selector: ".viz-toolbar",
          wf: "scene",
        },
        {
          title: "左栏会同步列表",
          body: "新障碍会出现在场景列表；可开关、编辑尺寸、删除。",
          selector: "#sceneBlock",
          wf: "scene",
        },
        {
          title: "改完再规划",
          body: "障碍参与碰撞后，再点规划看绕障效果。",
          selector: ".plan-actions-card",
          wf: "plan",
          nextLabel: "完成",
        },
      ];
    }

    if (id === "teach_pose") {
      return [
        {
          title: "示教起终点",
          body: "每个构型可带默认示教起终点。规划栏可一键恢复。",
          selector: "#planPanel",
          wf: "plan",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById(pid, { silent: true });
            await sleep(300);
          },
        },
        {
          title: "恢复示教起终点",
          body: "点「恢复示教起终点」把中栏位姿重置为构型默认教点。",
          selector: "#btnR5TeachPose",
          wf: "plan",
          run: async function () {
            clickEl("#btnR5TeachPose");
            await sleep(300);
          },
        },
        {
          title: "画布跟随位姿",
          body: "改起点/终点后，三维预览会尽量对齐（异步 URDF 加载后也会重绘）。",
          selector: "#vizHost",
          wf: "traj",
          nextLabel: "完成",
          run: async function () {
            clickEl('.tab[data-tab="viz"]');
          },
        },
      ];
    }

    if (id === "r5_r9_compare") {
      return [
        {
          title: "路径对比做什么",
          body:
            "点哪里：顶栏「路径对比」。期望：三维叠出多色路径。失败：先跑一次规划；若无 last plan 对比按钮会空跑或报错。",
          selector: "#btnTopOptimizeCompare",
          wf: "plan",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById(pid, { silent: true });
            if (api.applyDemoScene) await api.applyDemoScene(pid);
          },
        },
        {
          title: "中栏对比区",
          body: "规划栏底部也有 R5/R9 叠画入口；顶栏按钮更快。",
          selector: "#planPanel",
          wf: "plan",
        },
        {
          title: "跑一次对比",
          body: "点击顶栏「路径对比」。成功后看三维多色路径。",
          selector: "#btnTopOptimizeCompare",
          wf: "plan",
          busy: true,
          nextLabel: "对比中…",
          run: async function () {
            clickEl("#btnTopOptimizeCompare");
            await sleep(1200);
          },
        },
        {
          title: "看叠画",
          body: "图层可单独开关；对比不等于日常「规划」流水线。",
          selector: "#vizHost",
          wf: "traj",
          nextLabel: "完成",
          run: async function () {
            clickEl('.tab[data-tab="viz"]');
          },
        },
      ];
    }

    if (id === "r8_moveit") {
      return [
        {
          title: "R8 是旁路",
          body:
            "点哪里：中栏 R8 折叠区 → 展开。期望：看到 MotionPlanning 入口。失败：Windows 无 ROS 时只能看契约/错误，真 plan 在 Linux。",
          selector: "#planPanel",
          wf: "plan",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById("elite_ec616", { silent: true }).catch(function () {});
            expandDetails("#r8Panel");
            expandDetails("[data-r8-panel]");
            var btn = document.getElementById("btnExpandR8");
            if (btn && !btn.hidden) btn.click();
            // Prefer scrolling to R8 open button if present
            await sleep(200);
          },
        },
        {
          title: "MotionPlanning 设置",
          body: "打开类似 RViz 的 Query / Planning / Scene 面板，配置起终点与规划器。",
          selector: "#btnR8OpenMp",
          wf: "plan",
          run: async function () {
            clickEl("#btnR8OpenMp");
            await sleep(400);
          },
        },
        {
          title: "无头规划 vs 同步拉回",
          body: "无头：服务端 plan；有 RViz：sync → 示教器规划 → pull-path 紫线叠画。",
          selector: "#btnR8OpenMp",
          wf: "plan",
        },
        {
          title: "API 也有专用 REST",
          body: "客户端可用 /api/r8/sync|plan|pull-path 与 recipes。本示教只圈 UI。",
          selector: "#planPanel",
          wf: "plan",
          nextLabel: "完成",
          run: async function () {
            var m = document.getElementById("r8MpModal");
            if (m && !m.hidden) {
              var close = m.querySelector("[data-r8-mp-close]");
              if (close) close.click();
            }
          },
        },
      ];
    }

    if (id === "gplus_prep") {
      return [
        {
          title: "G+ 是旁路",
          body: "点哪里：顶栏 G+。期望：旁路面板展开。不替代主路径「规划」。真机交卷（G1/G2/G5）在 Client。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (window.ArmPlannerGplus && ArmPlannerGplus.scrollOpen) {
              await ArmPlannerGplus.scrollOpen();
            }
            await sleep(300);
          },
        },
        {
          title: "卡片「怎么做」= 子步骤说明书",
          body: "点哪里：任选 G3/G4 卡上「怎么做」。期望：摘要区列出 teach_steps（点哪里/期望/失败）。示教不点「一键准备」代跑。",
          selector: "#gplusCards",
          wf: "plan",
          run: async function () {
            if (window.ArmPlannerGplus && ArmPlannerGplus.showHw) {
              await ArmPlannerGplus.showHw("G3");
            }
          },
        },
        {
          title: "一键准备仅验收用",
          body: "点哪里：看到 #btnGplusPrepare 即可，示教不点击。熟练后可用它批跑 G3/G4/G6/G7；学习请逐卡「怎么做」+ 手动「运行」。",
          selector: "#btnGplusPrepare",
          wf: "plan",
          nextLabel: "完成",
        },
      ];
    }

    if (id === "gplus_g17") {
      var g17 = [
        {
          title: "架构说明（不代跑）",
          body:
            "点哪里：顶栏 G+。期望：面板列出 G1–G12。示教只介绍每个模块的 teach_steps，不点「一键准备 / 一键跑服务项 / 跑一次」。G1/G2/G5 交卷在 Client。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (api.loadProfileById) {
              await api.loadProfileById("elite_ec616", { silent: true }).catch(function () {});
            }
            if (gplus() && gplus().scrollOpen) await gplus().scrollOpen();
            await sleep(400);
          },
        },
      ];
      pushGplusTeachWalk(g17, "G1", "schema");
      pushGplusTeachWalk(g17, "G2", "schema");
      pushGplusTeachWalk(g17, "G5", "schema");
      pushGplusTeachWalk(g17, "G3", "hw");
      pushGplusTeachWalk(g17, "G4", "hw");
      pushGplusTeachWalk(g17, "G6", "hw");
      pushGplusTeachWalk(g17, "G7", "hw");
      g17.push({
        title: "下一步：Client 配方",
        body:
          "Planner 侧子步骤已介绍完。请到 Client 用 ec616_gplus_g1…g7 逐步「运行此步」交卷；服务项 G3/G4/G6/G7 熟练后可自行点「跑一次」。",
        selector: "#gplusSummary",
        wf: "plan",
        nextLabel: "完成",
        run: async function () {
          try {
            var st = JSON.parse(localStorage.getItem("arm_planner_accept_v1") || "{}") || {};
            st.gplus = true;
            st.gplus_server = true;
            localStorage.setItem("arm_planner_accept_v1", JSON.stringify(st));
          } catch (e) {}
        },
      });
      return g17;
    }

    if (id === "gplus_g8") {
      var g8 = [
        {
          title: "打开 G+",
          body: "点哪里：顶栏 G+。期望：旁路组可见 G8。示教不代跑「跑一次」。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (gplus() && gplus().scrollOpen) await gplus().scrollOpen();
            await sleep(300);
          },
        },
      ];
      pushGplusTeachWalk(g8, "G8", "hw");
      g8.push({
        title: "R8 面板对照",
        body:
          "点哪里：R8 展开 → MotionPlanning。期望：sync/plan UI。失败：无 ROS 看 API 错误即可。示教只展开面板，不代跑 plan。",
        selector: "#planPanel",
        wf: "plan",
        nextLabel: "完成",
        run: async function () {
          expandDetails("#r8Panel");
          clickEl("#btnR8OpenMp");
          await sleep(300);
        },
      });
      return g8;
    }

    if (id === "gplus_g9") {
      var g9 = [
        {
          title: "打开 G+",
          body:
            "点哪里：顶栏 G+。期望：看到 G9 卡。示教不点「一键准备」代规划——子步骤①会说明先自行规划。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (gplus() && gplus().scrollOpen) await gplus().scrollOpen();
            await sleep(300);
          },
        },
      ];
      pushGplusTeachWalk(g9, "G9", "hw");
      g9.push({
        title: "Client 配方（可选）",
        body: "配方 ec616_gplus_g9 可对照；只做 Planner 侧可跳过。示教不代跑。",
        selector: "#gplusSummary",
        wf: "plan",
        nextLabel: "完成",
      });
      return g9;
    }

    if (id === "gplus_g11") {
      var g11 = [
        {
          title: "打开 G+",
          body:
            "点哪里：顶栏 G+ → G11。期望：卡上「怎么做」可读。示教介绍采数/交卷/落盘子步骤，不代跑。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (gplus() && gplus().scrollOpen) await gplus().scrollOpen();
            await sleep(300);
          },
        },
      ];
      pushGplusTeachWalk(g11, "G11", "hw");
      g11.push({
        title: "回到 Client 实操",
        body: "真机/ dry_run 采数在 Client 配方 ec616_gplus_g11；学完后自行逐步运行。",
        selector: "#gplusSummary",
        wf: "plan",
        nextLabel: "完成",
      });
      return g11;
    }

    if (id === "tool_tcp") {
      return [
        {
          title: "工具参与碰撞",
          body: "左栏可开关末端工具几何；开启后法兰坐标系挂工具 mesh。",
          selector: "#modelPanel",
          wf: "model",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById(pid, { silent: true });
          },
        },
        {
          title: "TCP / 工具位姿",
          body: "工具位姿影响 FK/IK 与可视化末端。改完记得再预览。",
          selector: "#modelCard",
          wf: "model",
        },
        {
          title: "构型核对（R6）",
          body: "中栏上方构型核对区用于 FK/TCP/viz 对点，不是日常必点。",
          selector: "#planPanel",
          wf: "plan",
          nextLabel: "完成",
        },
      ];
    }

    if (id === "playback_record") {
      return [
        {
          title: "先有轨迹",
          body: "回放与录像都依赖最近一次成功规划。演示先快速规划一次。",
          selector: ".plan-actions-card",
          wf: "plan",
          busy: true,
          nextLabel: "规划中…",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById(pid, { silent: true });
            if (api.runPlan) await api.runPlan();
          },
        },
        {
          title: "回放控件",
          body: "暂停 / 重播 / 倍速。步骤条点「轨迹」也会聚焦画布。",
          selector: "#vizHost",
          wf: "traj",
          run: async function () {
            clickEl('.tab[data-tab="viz"]');
          },
        },
        {
          title: "打开录像",
          body: "「录像」可导出多机位 MP4；可用「清晰演示」预设。",
          selector: "#btnRecordOpen",
          wf: "export",
          nextLabel: "完成",
          run: async function () {
            if (api.openRecordPanel) api.openRecordPanel({ preset: "demo" });
          },
        },
      ];
    }

    if (id === "execution_export") {
      return [
        {
          title: "执行栏定位",
          body: "画布旁「执行」页：选适配器、预览/导出命令契约。Planner 本机不连真机。",
          selector: "#tab-exec",
          wf: "export",
          run: async function () {
            if (api.loadProfileById) await api.loadProfileById(pid, { silent: true });
            clickEl('.tab[data-tab="exec"]');
            await sleep(200);
          },
        },
        {
          title: "适配器与模式",
          body: "拉模式 analyze / 推模式 session。真机闭环在 arm-client。",
          selector: "#execAdapterId",
          wf: "export",
        },
        {
          title: "先规划再导出",
          body: "没有 last trajectory 时导出会失败；先跑通规划。",
          selector: ".plan-actions-card",
          wf: "plan",
          nextLabel: "完成",
        },
      ];
    }

    if (id === "shortcuts") {
      return [
        {
          title: "帮助入口",
          body: "顶栏「?」或键盘 ? 打开快捷键与流程说明。",
          selector: "#btnHelp",
          wf: "model",
          run: async function () {
            if (api.openHelpModal) api.openHelpModal();
            await sleep(200);
          },
        },
        {
          title: "常用快捷键",
          body: "Ctrl+Enter 规划；Ctrl+Shift+O 路径对比；Esc 关闭浮层。",
          selector: "#helpModal .help-card",
          wf: "model",
        },
        {
          title: "验收清单",
          body: "顶栏「验收」勾交付项，状态保存在本机浏览器。",
          selector: "#btnAccept",
          wf: "export",
          nextLabel: "完成",
          run: async function () {
            if (api.closeHelpModal) api.closeHelpModal();
          },
        },
      ];
    }

    return build("quick_start", api);
  }

  global.ArmPlannerTours = {
    list: list,
    getMeta: getMeta,
    build: build,
    defaultId: "quick_start",
  };
})(window);
