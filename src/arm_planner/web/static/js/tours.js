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
      title: "G+ G1–G7 示教（契约 + 服务跑）",
      badge: "G+",
      minutes: 6,
      summary:
        "G1/G2/G5 看交卷 schema；G3/G4/G6/G7 本机实跑。Client 配方 ec616_gplus_g1…g7。",
    },
    {
      id: "gplus_g8",
      title: "G8 R8 / MoveIt 旁路",
      badge: "G+",
      minutes: 3,
      summary: "G8 离线骨架 + R8 面板 sync→plan→pull；真 KPI 需 Linux ROS。",
    },
    {
      id: "gplus_g9",
      title: "G9 TOPP 重赋时",
      badge: "G+",
      minutes: 3,
      summary: "规划成功后 G9 插件重算时间律；可恢复基线。配方 ec616_gplus_g9。",
    },
    {
      id: "gplus_g11",
      title: "G11 动力学占位说明",
      badge: "G+",
      minutes: 1,
      summary: "诚实边界：不占日常验收；地图完整性 + 配方 ec616_gplus_g11 预留。",
    },
    {
      id: "gplus_prep",
      title: "G+ 一键服务项",
      badge: "G+",
      minutes: 2,
      summary: "打开 G+ → 一键跑 G3/G4/G6/G7；交卷项显示待 Client。",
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

  function build(id, api) {
    api = api || {};
    var sleep = api.demoSleep || function (ms) {
      return new Promise(function (r) {
        setTimeout(r, ms);
      });
    };
    var pid = (api.pickDemoProfileId && api.pickDemoProfileId()) || "elite_ec616";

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
          body: "不替代主路径「规划」。真机交卷（G1/G2/G5）在 Client；本页只跑服务项。",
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
          title: "一键跑服务项",
          body: "缺轨迹会先规划，再跑 G3/G4/G6/G7；G1/G2/G5 显示待交卷。",
          selector: "#btnGplusPrepare",
          wf: "plan",
          busy: true,
          nextLabel: "跑服务…",
          run: async function () {
            if (window.ArmPlannerGplus && ArmPlannerGplus.prepare) {
              await ArmPlannerGplus.prepare();
            }
          },
        },
      ];
    }

    if (id === "gplus_g17") {
      function gplus() {
        return window.ArmPlannerGplus;
      }
      return [
        {
          title: "架构说明",
          body:
            "点哪里：顶栏 G+。期望：面板列出 G1–G12。失败：未加载 JS 时刷新；G1/G2/G5 本机不假跑 analyze。",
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
        {
          title: "准备：构型 + 规划",
          body: "加载 EC616，确保有时间轨迹（G3 依赖）。",
          selector: "#btnRun",
          wf: "plan",
          busy: true,
          nextLabel: "准备中…",
          run: async function () {
            if (gplus() && gplus().teachEnsureReady) {
              await gplus().teachEnsureReady(api);
            }
          },
        },
        {
          title: "G1 交卷契约（不假跑）",
          body:
            "点哪里：G1 卡「契约」。期望：materials_schema 含 measured/nominal。失败：若点「运行」应见交卷指引而非假报告。",
          selector: '#gplusCards .gplus-card[data-gid="G1"]',
          wf: "plan",
          run: async function () {
            if (gplus()) await gplus().showSchema("G1");
          },
        },
        {
          title: "G2 剧本契约",
          body:
            "点哪里：G2「契约」。期望：scenarios 列表。失败：真注入必须在 Client 配方 ec616_gplus_g2。",
          selector: '#gplusCards .gplus-card[data-gid="G2"]',
          wf: "plan",
          run: async function () {
            if (gplus()) await gplus().showSchema("G2");
          },
        },
        {
          title: "G5 标定契约",
          body:
            "点哪里：G5「契约」。期望：measured_flange/tcp 字段说明。失败：无 measured 时 analyze=incomplete。",
          selector: '#gplusCards .gplus-card[data-gid="G5"]',
          wf: "plan",
          run: async function () {
            if (gplus()) await gplus().showSchema("G5");
          },
        },
        {
          title: "G3 可执行门禁",
          body:
            "点哪里：G3「运行」。期望：gate PASS。失败：先规划；无轨迹时 G3 报错 NO_LAST_PLAN。",
          selector: '#gplusCards .gplus-card[data-gid="G3"]',
          wf: "plan",
          busy: true,
          nextLabel: "跑 G3…",
          run: async function () {
            if (gplus()) await gplus().runOne("G3");
          },
        },
        {
          title: "G4 场景目录",
          body:
            "点哪里：G4「运行」。期望：bench 报告与成功率。失败：未 load-profile 时指标异常，先 elite_ec616。",
          selector: '#gplusCards .gplus-card[data-gid="G4"]',
          wf: "plan",
          busy: true,
          nextLabel: "跑 G4…",
          run: async function () {
            if (gplus()) await gplus().runOne("G4");
          },
        },
        {
          title: "G6 规划诊断",
          body:
            "点哪里：G6「运行」。期望：reason_code + 冻结参数。失败：从未规划则 NO_LAST_PLAN。",
          selector: '#gplusCards .gplus-card[data-gid="G6"]',
          wf: "plan",
          busy: true,
          nextLabel: "跑 G6…",
          run: async function () {
            if (gplus()) await gplus().runOne("G6");
          },
        },
        {
          title: "G7 段模板",
          body:
            "点哪里：G7「运行」→ 摘要「应用到表单」。期望：中栏起终点更新、可再规划。失败：起终点非法时报告标明段失败。",
          selector: '#gplusCards .gplus-card[data-gid="G7"]',
          wf: "plan",
          busy: true,
          nextLabel: "跑 G7…",
          run: async function () {
            if (gplus()) {
              await gplus().runOne("G7");
              await sleep(200);
              gplus().applyG7ToForm();
            }
          },
        },
        {
          title: "下一步：Client G1",
          body: "服务项演示完成。G1 证据包请在 Client 用配方 ec616_gplus_g1（执行→analyze）。",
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
        },
      ];
    }

    if (id === "gplus_g8") {
      function g8plus() {
        return window.ArmPlannerGplus;
      }
      return [
        {
          title: "打开 G+ 与 G8",
          body:
            "点哪里：顶栏 G+ → G8「怎么做」。期望：teach_steps 含 R8 对照。失败：deferred 卡仍可读边界。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (g8plus() && g8plus().scrollOpen) await g8plus().scrollOpen();
            await sleep(300);
          },
        },
        {
          title: "G8 离线骨架",
          body:
            "点哪里：G8「运行」。期望：assumed_apis 报告。失败：无 last plan 时仍可读骨架。",
          selector: '#gplusCards .gplus-card[data-gid="G8"]',
          wf: "plan",
          busy: true,
          nextLabel: "跑 G8…",
          run: async function () {
            if (g8plus()) await g8plus().runOne("G8");
          },
        },
        {
          title: "R8 面板对照",
          body:
            "点哪里：R8 展开 → MotionPlanning。期望：sync/plan UI。失败：无 ROS 看 API 错误即可。",
          selector: "#planPanel",
          wf: "plan",
          nextLabel: "完成",
          run: async function () {
            expandDetails("#r8Panel");
            clickEl("#btnR8OpenMp");
            await sleep(300);
          },
        },
      ];
    }

    if (id === "gplus_g9") {
      function g9plus() {
        return window.ArmPlannerGplus;
      }
      return [
        {
          title: "准备轨迹",
          body:
            "点哪里：G+ 一键准备或中栏规划。期望：有 last_trajectory。失败：G9 依赖几何不变的路径。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (g9plus() && g9plus().teachEnsureReady) {
              await g9plus().teachEnsureReady(api);
            }
          },
        },
        {
          title: "G9 TOPP",
          body:
            "点哪里：G9「运行」。期望：qd/qdd 报表或新时间律。失败：先规划；restore 可回基线。",
          selector: '#gplusCards .gplus-card[data-gid="G9"]',
          wf: "plan",
          busy: true,
          nextLabel: "跑 G9…",
          run: async function () {
            if (g9plus()) await g9plus().runOne("G9");
          },
        },
        {
          title: "Client 配方（可选）",
          body:
            "点哪里：G9「怎么做」。期望：client_recipe ec616_gplus_g9。失败：只做 Planner 侧可跳过 Client。",
          selector: "#gplusSummary",
          wf: "plan",
          nextLabel: "完成",
          run: async function () {
            if (g9plus()) await g9plus().showHw("G9");
          },
        },
      ];
    }

    if (id === "gplus_g11") {
      function g11plus() {
        return window.ArmPlannerGplus;
      }
      return [
        {
          title: "G11 诚实边界",
          body:
            "点哪里：G+ → G11「怎么做」。期望：deferred + teach_steps。失败：勿期待可跑动力学。",
          selector: "#btnGplus",
          wf: "plan",
          run: async function () {
            if (g11plus() && g11plus().scrollOpen) await g11plus().scrollOpen();
            await sleep(300);
          },
        },
        {
          title: "占位报告",
          body:
            "点哪里：G11「运行」。期望：wont_schedule。失败：若 ok 仍只是占位卡。",
          selector: '#gplusCards .gplus-card[data-gid="G11"]',
          wf: "plan",
          busy: true,
          nextLabel: "跑 G11…",
          run: async function () {
            if (g11plus()) await g11plus().runOne("G11");
          },
        },
        {
          title: "配方预留",
          body: "Client ec616_gplus_g11 仅占位；验收看 G1–G7。",
          selector: "#gplusSummary",
          wf: "plan",
          nextLabel: "完成",
          run: async function () {
            if (g11plus()) await g11plus().showHw("G11");
          },
        },
      ];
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
