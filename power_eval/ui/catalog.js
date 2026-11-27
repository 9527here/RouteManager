"use strict";

const el = (id) => document.getElementById(id);
const node = (tag, text, style) => {
  const result = document.createElement(tag);
  if (text !== undefined) result.textContent = text;
  if (style) result.className = style;
  return result;
};

const suites = {
  button: {
    code: "H012 / RM65",
    title: "台架按钮",
    tags: ["单钮按压", "顺序按压"],
    desc: "用 H012 右臂依次测试红绿按钮，核对按压顺序和回位。",
    specs: [
      ["执行机构", "RM65 右臂 · CTAG2F120"],
      ["观察项", "按压行程、回位和回撤"],
    ],
    href: "/buttons",
    views: { front: "前视", wrist: "腕部" },
    preferred: "front",
  },
  knob: {
    code: "D3 / 026",
    title: "储能旋钮",
    tags: ["旋钮操作", "轨迹采集"],
    desc: "用 H012 右手拧动 D3 柜的 026 储能旋钮，核对转角与储能灯。",
    specs: [
      ["执行机构", "H012 整机 · 右手"],
      ["观察项", "旋钮转角、脱离和 018 灯态"],
    ],
    href: "/d3",
    views: { chest: "胸部", wrist: "腕部" },
    preferred: "wrist",
  },
};
const states = {
  completed: "已完成",
  preparing: "准备中",
  running: "运行中",
  waiting_asset: "等待资产",
  interrupted: "已中断",
  error: "运行出错",
};
const date = new Intl.DateTimeFormat("zh-CN", {
  month: "2-digit",
  day: "2-digit",
  hour: "2-digit",
  minute: "2-digit",
  hourCycle: "h23",
});
const preview = location.pathname === "/design";
const bench = preview && new URLSearchParams(location.search).get("view") === "bench";
let selected = "knob";
let camera = suites[selected].preferred;
let jobs = [];
let loaded = false;
let expanded = false;

const runUrl = (job, file) => "/runs/" + encodeURIComponent(job.name) + "/" + file;
const kind = (job) =>
  (job.protocol || "").startsWith("routemanager.d3_knob/") || job.mode ? "knob" : "button";
const norm = (value) => value.trim().toLocaleLowerCase();
function matches(query, fields) {
  const index = norm(fields.join(" "));
  return !query || query.split(/\s+/).every((word) => index.includes(word));
}
function frameJob(key) {
  const candidates = jobs.filter(
    (job) => kind(job) === key && job.camera_views?.some((view) => view in suites[key].views)
  );
  return (
    candidates.find((job) =>
      key === "button" ? job.background_mode === "fixed" : job.mode === "collect"
    ) || candidates[0]
  );
}
function showFrame(container, job, view, alt) {
  const empty = () =>
    container.replaceChildren(node("span", loaded ? "暂无可用画面" : "正在读取画面…", "frame-empty"));
  if (!job || !view) {
    empty();
    return;
  }
  const image = new Image();
  image.alt = alt;
  image.width = 640;
  image.height = 480;
  image.src = runUrl(job, "initial_" + view + ".png");
  image.addEventListener("error", () => {
    if (container.contains(image)) empty();
  });
  container.replaceChildren(image);
}

function taskCard(key) {
  const suite = suites[key];
  const job = frameJob(key);
  const view = job?.camera_views.includes(suite.preferred) ? suite.preferred : job?.camera_views[0];
  const card = node("a", undefined, "task-card");
  card.href = suite.href;
  const art = node("div", undefined, "card-frame");
  showFrame(art, job, view, suite.title + "仿真初态");
  const text = node("div", undefined, "card-body");
  const title = node("h3", suite.title);
  title.append(node("span", "↗", "arrow"));
  title.lastElementChild.setAttribute("aria-hidden", "true");
  const tags = node("div", undefined, "tags");
  for (const tag of suite.tags) tags.append(node("span", tag));
  text.append(node("span", suite.code, "code"), title, node("p", suite.desc), tags);
  card.append(art, text);
  return card;
}

function renderCatalog(query) {
  const visible = Object.entries(suites).filter(([, s]) =>
    matches(query, [s.title, s.code, s.desc, ...s.tags])
  );
  el("tasks").replaceChildren(...visible.map(([key]) => taskCard(key)));
  el("match-count").textContent = visible.length + " 项";
  el("tasks-empty").hidden = Boolean(visible.length);
}

function renderBench() {
  const suite = suites[selected];
  const job = frameJob(selected);
  const views = job?.camera_views.filter((view) => view in suite.views) || [];
  if (views.length && !views.includes(camera)) camera = views[0];
  for (const button of document.querySelectorAll("[data-task]"))
    button.setAttribute("aria-pressed", String(button.dataset.task === selected));
  el("unit-code").textContent = suite.code;
  el("unit-title").textContent = suite.title;
  el("unit-desc").textContent = suite.desc;
  el("configure").href = suite.href;
  el("specs").replaceChildren(
    ...suite.specs.map(([label, value]) => {
      const row = node("div");
      row.append(node("dt", label), node("dd", value));
      return row;
    })
  );
  const options = el("camera-options");
  const active = options.contains(document.activeElement);
  options.replaceChildren(
    ...Object.entries(suite.views).map(([view, label]) => {
      const button = node("button", label);
      button.type = "button";
      button.dataset.view = view;
      button.disabled = !views.includes(view);
      button.setAttribute("aria-pressed", String(views.includes(view) && view === camera));
      return button;
    })
  );
  if (active) options.querySelector('[aria-pressed="true"]')?.focus({ preventScroll: true });
  showFrame(
    el("bench-frame"),
    job,
    views.includes(camera) && camera,
    suite.title + " · " + suite.views[camera] + "初态帧"
  );
  el("frame-label").textContent = job ? suite.views[camera] + " / " + job.name : "暂无来源批次";
  el("source-report").hidden = !job?.report;
  if (job?.report) el("source-report").href = runUrl(job, "report.html");
}

function renderRecords(query) {
  const records = jobs.filter((job) => {
    const s = suites[kind(job)];
    return matches(query, [job.name, job.policy, s.code, s.title, s.desc, ...s.tags, states[job.state]]);
  });
  const root = el("record-list");
  const more = el("more");
  const rows = expanded ? records : records.slice(0, 4);
  el("result-count").textContent = loaded ? records.length + " 个批次" : "";
  more.hidden = records.length <= 4;
  more.setAttribute("aria-expanded", String(expanded));
  more.textContent = expanded ? "收起批次" : "查看其余 " + (records.length - rows.length) + " 个批次";
  if (!records.length) {
    root.replaceChildren(
      node(
        "p",
        loaded
          ? query
            ? "没有匹配的批次，试试 D3、H012 或策略名称。"
            : "尚无批次记录。"
          : "批次记录尚未载入。",
        "empty"
      )
    );
    return;
  }
  root.replaceChildren(
    ...rows.map((job) => {
      const row = node("div", undefined, "record");
      const key = kind(job);
      const task = (key === "knob" ? "D3 " : "H012 ") + suites[key].title;
      const info = node("div", undefined, "record-detail");
      const title = node(
        job.report ? "a" : "span",
        task + (job.mode === "collect" ? "采集" : "评测") + " · " + (job.policy || "策略未登记")
      );
      if (job.report) title.href = runUrl(job, "report.html");
      info.append(title, node("small", job.name));
      const count = node(
        "span",
        (job.scored ?? 0) + " / " + (job.planned ?? 0) + " 回合",
        "record-progress"
      );
      const when = new Date(job.updated);
      row.append(
        info,
        count,
        node("span", states[job.state] || job.state, "state"),
        node("time", Number.isFinite(when.getTime()) ? date.format(when) : "—")
      );
      return row;
    })
  );
}

function filter() {
  const query = norm(el("find").value);
  if (!bench) renderCatalog(query);
  renderRecords(query);
}
// 旧书签的片段曾直接指向按钮表单或批次管理，片段仅浏览器可见。
function followOldBookmark() {
  if (!preview && location.hash && location.hash !== "#top" && !el(location.hash.slice(1))) {
    location.replace("/buttons" + location.search + location.hash);
  }
}
followOldBookmark();
window.addEventListener("hashchange", followOldBookmark);
el("review").hidden = el("home-link").hidden = !preview;
if (preview) document.title = "首页设计预览 · RouteManager";
el(bench ? "bench" : "library").hidden = false;
document.body.classList.toggle("bench-mode", bench);
el(bench ? "pick-bench" : "pick-library").setAttribute("aria-current", "page");
if (bench) {
  el("find-label").textContent = el("find").placeholder = "搜索批次或策略";
  renderBench();
}
document.querySelector(".task-switch").addEventListener("click", (event) => {
  const key = event.target.closest("[data-task]")?.dataset.task;
  if (key && key !== selected) {
    selected = key;
    camera = suites[key].preferred;
    renderBench();
  }
});
el("camera-options").addEventListener("click", (event) => {
  const view = event.target.closest("[data-view]")?.dataset.view;
  if (view && view !== camera) {
    camera = view;
    renderBench();
  }
});
el("find").addEventListener("input", () => {
  expanded = false;
  filter();
});
el("find").addEventListener("keydown", (event) => {
  if (event.key === "Enter" && (bench || !el("tasks-empty").hidden)) el("records").scrollIntoView();
});
el("more").addEventListener("click", () => {
  expanded = !expanded;
  renderRecords(norm(el("find").value));
});
filter();
let loading = false;
let lastListing;
async function load() {
  if (loading) return;
  loading = true;
  try {
    const response = await fetch("/api/jobs");
    if (!response.ok) throw Error();
    const next = (await response.json()).jobs;
    const signature = JSON.stringify(next);
    if (signature !== lastListing) {
      lastListing = signature;
      jobs = next;
      loaded = true;
      filter();
      if (bench) renderBench();
    }
    el("notice").hidden = true;
  } catch {
    el("notice").hidden = false;
    el("notice").textContent = loaded ? "连接中断，当前显示上次读取的记录。" : "暂时无法读取本机批次。";
    if (!loaded)
      for (const box of document.querySelectorAll(".frame-empty")) box.textContent = "画面暂不可用";
  } finally {
    loading = false;
  }
}
load();
document.addEventListener("visibilitychange", () => {
  if (!document.hidden) load();
});
// 批次更新不打断正在键盘操作的任务或报告链接。
setInterval(() => {
  if (!document.hidden && !document.activeElement.closest(".task-card, .record-detail, #camera-options"))
    load();
}, 10000);
