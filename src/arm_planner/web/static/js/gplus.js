/**
 * G+ workbench — server_service run vs client_submit (no fake measured).
 */
(function (global) {
  "use strict";

  var lastBatch = null;
  var lastG7 = null;
  var G17 = ["G1", "G2", "G3", "G4", "G5", "G6", "G7"];
  var CLIENT_IDS = { G1: 1, G2: 1, G5: 1 };
  var SERVER_IDS = { G3: 1, G4: 1, G6: 1, G7: 1 };

  function $(id) {
    return document.getElementById(id);
  }

  function notify(msg, kind) {
    if (global.notify) global.notify(msg, kind || "info");
  }

  function parseQ(id) {
    var el = $(id);
    if (!el) return null;
    try {
      var a = String(el.value || "")
        .split(",")
        .map(function (x) {
          return parseFloat(String(x).trim());
        })
        .filter(function (x) {
          return !isNaN(x);
        });
      return a.length ? a : null;
    } catch (e) {
      return null;
    }
  }

  function setQ(id, arr) {
    var el = $(id);
    if (!el || !arr) return;
    el.value = arr
      .map(function (x) {
        return Number(x).toFixed(6);
      })
      .join(",");
    el.dispatchEvent(new Event("change", { bubbles: true }));
  }

  function paramsFor(id) {
    var p = {};
    if (id === "G3") {
      var req = $("gplusRequireExec");
      p.require_executable = !!(req && req.checked);
    }
    if (id === "G4") {
      p.dry_plan_default = true;
      p.run_plan = false;
    }
    var sq = parseQ("start");
    var gq = parseQ("goal");
    if (id === "G7" || id === "G6") {
      if (sq) {
        p.q = sq;
        p.start_q = sq;
      }
      if (gq) p.goal_q = gq;
    }
    return p;
  }

  function setPill(text, kind) {
    var pill = $("gplusStatusPill");
    if (!pill) return;
    pill.textContent = text;
    pill.className = "pill " + (kind || "warn");
  }

  function showReport(obj) {
    var pre = $("gplusReport");
    if (!pre) return;
    pre.hidden = false;
    pre.textContent = JSON.stringify(obj, null, 2);
  }

  function openModuleDetails() {
    var adv = document.querySelector("#gplusPanel details.gplus-advanced");
    if (adv) adv.open = true;
  }

  function resultMap() {
    var map = {};
    if (lastBatch && lastBatch.results) {
      lastBatch.results.forEach(function (r) {
        if (r && r.module_id) map[r.module_id] = r;
      });
    }
    return map;
  }

  function setStepRail(activeId, resultById) {
    var rail = $("gplusStepRail");
    if (!rail) return;
    var nodes = rail.querySelectorAll("[data-gstep]");
    nodes.forEach(function (li) {
      var id = li.getAttribute("data-gstep");
      li.classList.remove("is-active", "is-ok", "is-bad", "is-pending");
      if (CLIENT_IDS[id]) li.classList.add("is-pending");
      if (resultById && resultById[id]) {
        var r = resultById[id];
        var pending = r.report && r.report.pending_client_submit;
        li.classList.remove("is-pending");
        if (pending) li.classList.add("is-pending");
        else li.classList.add(r.ok ? "is-ok" : "is-bad");
      }
      if (id === activeId) li.classList.add("is-active");
    });
  }

  function focusCard(id) {
    openModuleDetails();
    var cards = document.querySelectorAll("#gplusCards .gplus-card");
    cards.forEach(function (c) {
      c.classList.toggle("is-focus", c.getAttribute("data-gid") === id);
    });
    var card = document.querySelector('#gplusCards .gplus-card[data-gid="' + id + '"]');
    if (card) card.scrollIntoView({ behavior: "smooth", block: "nearest" });
    setStepRail(id, resultMap());
  }

  function humanLine(r) {
    var id = r.module_id || "?";
    var ok = !!r.ok;
    var rep = r.report || {};
    var detail = rep.ui_blurb || "";
    if (rep.pending_client_submit) {
      detail = "待 Client 交卷 analyze";
      ok = false;
    }
    if (!detail) {
      if (CLIENT_IDS[id]) detail = r.error || "需客户端交卷";
      else detail = ok ? "完成" : r.error || "未通过";
    }
    return {
      id: id,
      ok: ok,
      pending: !!rep.pending_client_submit || (!!CLIENT_IDS[id] && !ok && !rep.tracking && !rep.fk_check),
      title: (r.meta && r.meta.title) || r.title || id,
      detail: detail,
    };
  }

  function renderSummary(batch, extraHtml) {
    var host = $("gplusSummary");
    if (!host) return;
    var results = (batch && batch.results) || [];
    if (!results.length && !extraHtml) {
      host.hidden = true;
      return;
    }
    host.hidden = false;
    var lines = results.map(humanLine);
    var nOk = lines.filter(function (x) {
      return x.ok;
    }).length;
    var nPend = lines.filter(function (x) {
      return x.pending;
    }).length;
    var map = {};
    results.forEach(function (r) {
      map[r.module_id] = r;
    });
    setStepRail(null, map);
    host.innerHTML =
      (results.length
        ? '<div class="gplus-summary-head">G+ 结果：<strong>' +
          nOk +
          "/" +
          lines.length +
          "</strong> 通过" +
          (nPend ? " · <span class=\"gplus-pend\">" + nPend + " 待交卷</span>" : "") +
          "</div><ul class=\"gplus-summary-list\">" +
          lines
            .map(function (x) {
              return (
                '<li class="' +
                (x.ok ? "is-ok" : x.pending ? "is-pending" : "is-bad") +
                '"><span class="gplus-sum-id">' +
                x.id +
                "</span> " +
                x.title +
                " — " +
                x.detail +
                "</li>"
              );
            })
            .join("") +
          "</ul>"
        : "") +
      (extraHtml || "") +
      (lastG7 && lastG7.ok
        ? '<div class="gplus-g7-actions"><button type="button" class="btn compact" id="btnGplusApplyG7">应用 G7：接近→撤离写入起终点</button></div>'
        : "") +
      '<p class="muted gplus-next">架构：真机材料由 <strong>Client</strong> 交卷；Planner 只跑 G3/G4/G6/G7 服务。G1 验收用 Client 配方 ec616_gplus_g1。</p>';
    var btn = $("btnGplusApplyG7");
    if (btn) {
      btn.onclick = function () {
        applyG7ToForm();
      };
    }
  }

  function applyG7ToForm() {
    var apply = lastG7 && lastG7.report && lastG7.report.apply_to_form;
    if (!apply) {
      notify("尚无 G7 模板，请先跑 G7", "warn");
      return false;
    }
    setQ("start", apply.start_q);
    setQ("goal", apply.goal_q);
    notify("已写入：起点=接近点，终点=撤离点", "ok");
    return true;
  }

  function modeClass(mode) {
    if (mode === "server_service" || mode === "offline_ready") return "is-offline";
    if (mode === "client_submit") return "is-client";
    if (mode === "deferred") return "is-deferred";
    return "";
  }

  function renderCards(modules) {
    var host = $("gplusCards");
    if (!host) return;
    host.innerHTML = "";
    var groups = [
      { title: "客户端交卷 · G1 / G2 / G5", ids: ["G1", "G2", "G5"] },
      { title: "服务端能力 · G3 / G4 / G6 / G7", ids: ["G3", "G4", "G6", "G7"] },
      { title: "旁路 / 占位", ids: ["G8", "G9", "G10", "G11", "G12"] },
    ];
    var byId = {};
    (modules || []).forEach(function (m) {
      byId[m.id] = m;
    });
    groups.forEach(function (g) {
      var wrap = document.createElement("div");
      wrap.className = "gplus-group";
      wrap.innerHTML = '<div class="gplus-group-title">' + g.title + "</div>";
      g.ids.forEach(function (id) {
        var m = byId[id];
        if (!m) return;
        var card = document.createElement("div");
        card.className = "gplus-card " + modeClass(m.mode);
        card.setAttribute("data-gid", m.id);
        var isClient = m.mode === "client_submit";
        var missing = (m.missing || [])
          .slice(0, 2)
          .map(function (x) {
            return "<li>" + x + "</li>";
          })
          .join("");
        card.innerHTML =
          '<div class="gplus-card-top"><span class="gplus-id">' +
          m.id +
          '</span><span class="gplus-mode">' +
          m.mode +
          "</span></div>" +
          '<div class="gplus-title">' +
          m.title +
          "</div>" +
          '<p class="gplus-sum muted">' +
          (m.summary || "") +
          "</p>" +
          (missing ? '<ul class="gplus-missing muted">' + missing + "</ul>" : "") +
          '<div class="gplus-card-actions">' +
          (m.mode === "deferred"
            ? ""
            : isClient
              ? '<button type="button" class="btn compact" data-gplus-schema="' +
                m.id +
                '">交卷契约</button>'
              : '<button type="button" class="btn compact" data-gplus-run="' +
                m.id +
                '">跑一次</button>') +
          '<button type="button" class="btn ghost compact" data-gplus-hw="' +
          m.id +
          '">怎么做</button></div>';
        wrap.appendChild(card);
      });
      host.appendChild(wrap);
    });
  }

  async function refresh() {
    var dash = $("gplusDash");
    try {
      var resp = await fetch("/api/gplus/dashboard");
      var data = await resp.json().catch(function () {
        return { detail: "bad_json" };
      });
      if (!resp.ok) {
        var msg =
          resp.status === 404
            ? "G+ API 404：请用 G_plus 分支重启 Planner。"
            : "G+ API " + resp.status + "：" + (data.detail || "");
        if (dash) dash.textContent = msg;
        setPill("需重启服务", "warn");
        showReport(data);
        renderCards([]);
        return null;
      }
      if (dash) {
        dash.textContent =
          "构型 " +
          (data.profile_id || "未加载") +
          " · 规划 " +
          (data.has_last_plan ? "有" : "无") +
          " · 轨迹 " +
          (data.has_last_traj ? "有" : "无") +
          " · 架构：Client 交卷 / Server 分析";
      }
      if (!data.has_last_traj) setPill("服务项需先规划", "warn");
      else if (!lastBatch) setPill("可跑 G3/G4/G6/G7", "ok");
      renderCards((data.listing && data.listing.modules) || []);
      return data;
    } catch (e) {
      if (dash) dash.textContent = "G+ 连不上服务：" + e;
      setPill("不可用", "warn");
      return null;
    }
  }

  async function ensurePlan(dash) {
    if (dash && dash.has_last_traj) return true;
    var start = parseQ("start");
    var goal = parseQ("goal");
    if (!start || !goal || start.length < 6 || goal.length < 6) {
      notify("请先填起终点，或加载 EC616 后再试", "warn");
      return false;
    }
    notify("尚无轨迹，先规划一路…", "info");
    setPill("规划中…", "warn");
    var body = {
      start: start,
      goal: goal,
      params: {
        algorithm: ($("algorithm") && $("algorithm").value) || "bi_rrt",
        seed: ($("seed") && parseInt($("seed").value, 10)) || 7,
      },
      store: true,
    };
    var res = await fetch("/api/plan/run", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    }).then(function (r) {
      return r.json().then(function (j) {
        return { status: r.status, body: j };
      });
    });
    if (res.status >= 400 || (res.body && res.body.ok === false)) {
      notify("自动规划未成功，请先手动「规划」", "warn");
      setPill("规划失败", "warn");
      showReport(res.body);
      return false;
    }
    return true;
  }

  async function runServerG17() {
    setPill("服务项 G3–G7…", "warn");
    var body = {
      params_by_id: {
        G3: paramsFor("G3"),
        G4: paramsFor("G4"),
        G6: paramsFor("G6"),
        G7: paramsFor("G7"),
      },
    };
    var res = await fetch("/api/gplus/run-g17", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    }).then(function (r) {
      return r.json();
    });
    lastBatch = res;
    lastG7 = (res.results || []).find(function (x) {
      return x.module_id === "G7";
    });
    showReport(res);
    renderSummary(res);
    setPill(
      (res.n_ok || 0) + " 服务通过 · " + (res.n_pending_client || 0) + " 待交卷",
      "ok"
    );
    try {
      var st = JSON.parse(localStorage.getItem("arm_planner_accept_v1") || "{}") || {};
      if ((res.n_ok || 0) >= 3) {
        st.gplus_server = true;
        localStorage.setItem("arm_planner_accept_v1", JSON.stringify(st));
      }
    } catch (e) {}
    notify(
      "G+ 服务 " + (res.n_ok || 0) + " 通过；G1/G2/G5 请走 Client 交卷",
      "ok"
    );
    return res;
  }

  async function prepare() {
    expand(true);
    openModuleDetails();
    var dash = await refresh();
    var planned = await ensurePlan(dash);
    if (!planned) notify("无轨迹：G3 可能失败，其余服务项仍会跑", "info");
    else await refresh();
    return runServerG17();
  }

  async function runOne(id) {
    focusCard(id);
    if (CLIENT_IDS[id]) {
      return showSchema(id);
    }
    setPill(id + "…", "warn");
    var res = await fetch(
      "/api/gplus/modules/" + encodeURIComponent(id) + "/run",
      {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ params: paramsFor(id) }),
      }
    ).then(function (r) {
      return r.json();
    });
    if (id === "G7") lastG7 = res;
    var byId = resultMap();
    byId[id] = res;
    var results = G17.map(function (gid) {
      return byId[gid];
    }).filter(Boolean);
    lastBatch = {
      results: results,
      n: results.length,
      n_ok: results.filter(function (x) {
        return x && x.ok;
      }).length,
      ok: false,
      scope: "partial",
    };
    showReport(res);
    renderSummary(lastBatch);
    setPill(id + (res.ok ? " 通过" : " 未过"), res.ok ? "ok" : "warn");
    notify(
      id + (res.ok ? " 完成" : "：" + (res.error || "未通过")),
      res.ok ? "ok" : "warn"
    );
    return res;
  }

  async function showSchema(id) {
    focusCard(id);
    var res = await fetch("/api/gplus/modules/" + encodeURIComponent(id)).then(
      function (r) {
        return r.json();
      }
    );
    showReport(res);
    var schema = res.materials_schema || (res.meta && res.meta.materials_schema) || {};
    renderSummary(
      { results: [] },
      '<div class="gplus-summary-head">' +
        id +
        " · 交卷契约（Client 备料）</div><pre class=\"gplus-hw-pre\">" +
        JSON.stringify(schema, null, 2) +
        "</pre><p class=\"muted\">请在 Client 配方提交 analyze，Planner 不伪造 measured。</p>"
    );
    setPill(id + " 待交卷", "warn");
    return res;
  }

  function formatHwPlaybook(pb) {
    pb = pb || {};
    var lines = [];
    if (pb.client_recipe) {
      lines.push("Client 配方: " + pb.client_recipe);
      lines.push("");
    }
    var teach = pb.teach_steps;
    if (teach && teach.length) {
      teach.forEach(function (s, i) {
        lines.push(i + 1 + ". " + (s.title || ""));
        if (s.body) lines.push("   " + s.body);
        if (s.api) lines.push("   API: " + s.api);
        if (s.expect) lines.push("   期望: " + s.expect);
        if (s.ui) lines.push("   UI: " + s.ui);
        if (i < teach.length - 1) lines.push("");
      });
    } else {
      (pb.steps || []).forEach(function (s, i) {
        lines.push(i + 1 + ". " + (s.ui || s.api || JSON.stringify(s)));
      });
    }
    return lines.join("\n") || "（无）";
  }

  async function showHw(id) {
    focusCard(id);
    var res = await fetch("/api/gplus/modules/" + encodeURIComponent(id)).then(
      function (r) {
        return r.json();
      }
    );
    showReport(res);
    var pre = formatHwPlaybook(res.hw_playbook);
    renderSummary(
      { results: [] },
      '<div class="gplus-summary-head">' +
        id +
        " · 怎么做</div><pre class=\"gplus-hw-pre\">" +
        pre +
        "</pre>"
    );
  }

  function expand(open) {
    var sec = $("gplusSection");
    var panel = $("gplusPanel");
    var btn = $("btnCollapseGplus");
    if (!sec || !panel) return;
    if (open) {
      sec.classList.remove("is-collapsed");
      panel.hidden = false;
      if (btn) btn.textContent = "收起";
    } else {
      sec.classList.add("is-collapsed");
      panel.hidden = true;
      if (btn) btn.textContent = "展开";
    }
  }

  function scrollOpen() {
    expand(true);
    var sec = $("gplusSection");
    if (sec) {
      sec.scrollIntoView({ behavior: "smooth", block: "start" });
      sec.classList.add("gplus-flash");
      setTimeout(function () {
        sec.classList.remove("gplus-flash");
      }, 1000);
    }
    return refresh();
  }

  async function teachEnsureReady(api) {
    lastBatch = null;
    lastG7 = null;
    expand(true);
    openModuleDetails();
    if (api && api.loadProfileById) {
      try {
        await api.loadProfileById("elite_ec616", { silent: true });
      } catch (e) {}
    }
    await new Promise(function (r) {
      setTimeout(r, 400);
    });
    var dash = await refresh();
    await ensurePlan(dash);
    await refresh();
    setStepRail(null, {});
    setPill("服务示教就绪", "ok");
    return true;
  }

  function bind() {
    var top = $("btnGplus");
    if (top)
      top.addEventListener("click", function () {
        scrollOpen();
      });
    var col = $("btnCollapseGplus");
    if (col) {
      col.addEventListener("click", function () {
        var collapsed =
          $("gplusSection") && $("gplusSection").classList.contains("is-collapsed");
        expand(!!collapsed);
        if (!$("gplusSection").classList.contains("is-collapsed")) refresh();
      });
    }
    var prep = $("btnGplusPrepare");
    if (prep) {
      prep.addEventListener("click", function () {
        prepare().catch(function (e) {
          notify(String(e), "warn");
        });
      });
    }
    var ref = $("btnGplusRefresh");
    if (ref) ref.addEventListener("click", refresh);
    var bat = $("btnGplusBatch");
    if (bat) {
      bat.addEventListener("click", function () {
        runServerG17().catch(function (e) {
          notify(String(e), "warn");
        });
      });
    }
    var cards = $("gplusCards");
    if (cards) {
      cards.addEventListener("click", function (ev) {
        var t = ev.target;
        if (!t || !t.getAttribute) return;
        var run = t.getAttribute("data-gplus-run");
        var hw = t.getAttribute("data-gplus-hw");
        var schema = t.getAttribute("data-gplus-schema");
        if (run) runOne(run);
        if (hw) showHw(hw);
        if (schema) showSchema(schema);
      });
    }
  }

  global.ArmPlannerGplus = {
    refresh: refresh,
    prepare: prepare,
    runG17: runServerG17,
    runServerG17: runServerG17,
    runOne: runOne,
    showSchema: showSchema,
    focusCard: focusCard,
    applyG7ToForm: applyG7ToForm,
    teachEnsureReady: teachEnsureReady,
    scrollOpen: scrollOpen,
    expand: expand,
    openModuleDetails: openModuleDetails,
    G17: G17,
    CLIENT_IDS: CLIENT_IDS,
    SERVER_IDS: SERVER_IDS,
    bind: bind,
  };

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", bind);
  } else {
    bind();
  }
})(window);
