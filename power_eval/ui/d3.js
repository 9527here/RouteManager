"use strict";

const el = id => document.getElementById(id);
let seedFieldVisited = false;
const form = el("setup");
const cameraNames = {wrist: "右腕", chest: "胸部"};
const frameNames = {initial: "初态", final: "终态"};
const stateNames = {preparing: "准备中", waiting_asset: "等待验收", running: "运行中", completed: "已完成", error: "出错", interrupted: "已中断"};
const cameraButtons = document.querySelectorAll("[data-camera]");
const frameButtons = document.querySelectorAll("[data-frame]");
let ready = false;
let delivered = false;
let submitting = false;
let waitingJob = false;
let refreshing = false;
let archive = null;
let camera = "wrist";
let stage = "initial";
let lastRows = null;

function sync() {
  const collect = form.elements.mode.value === "collect";
  const policy = form.elements.policy.value;
  el("http").hidden = policy !== "http";
  el("lerobot").hidden = policy !== "lerobot";
  for (const k of ["endpoint", "model-id"]) form.elements[k].required = policy === "http";
  form.elements.checkpoint.required = policy === "lerobot";

  const raw = form.elements.seeds.value.trim();
  const values = raw ? raw.split(/[\s，,]+/) : [];
  const seeds = values.map(Number);
  const valid = values.every(v => /^\d+$/.test(v) && Number(v) < 2**32) && new Set(seeds).size === seeds.length;
  form.elements.seeds.setCustomValidity(valid ? "" : "用空格或逗号分开填写 0 至 4294967295 的整数，每个数只用一次。");
  const seedMessage = seedFieldVisited ? form.elements.seeds.validationMessage : "";
  form.elements.seeds.setAttribute("aria-invalid", String(Boolean(seedMessage)));
  if (el("seed-error").textContent !== seedMessage) el("seed-error").textContent = seedMessage;
  form.elements.seeds.placeholder = collect ? "默认 41001, 41007" : "默认 10 个评测种子";
  const count = (seeds.length || (collect ? 2 : 10)) * Number(form.elements.repeats.value);
  el("budget").textContent = valid && Number.isSafeInteger(count) && count > 0 ? count : "—";

  if (collect) form.elements.rgb.checked = true;
  form.elements.rgb.disabled = collect;
  el("collect-hint").hidden = !collect;
  const alreadyQueued = collect && waitingJob && !delivered;
  el("collect-hint").textContent = alreadyQueued ? "已有采集批次在等待验收，可在下方批次记录查看进度。" : "每个回合保存一条 HDF5 5.0.0 轨迹，并生成胸腕同步回放。";
  el("launch").disabled = !ready || submitting || !valid || alreadyQueued;
  el("launch").textContent = submitting ? "正在提交…" : alreadyQueued ? "已在队列" :
    collect ? (delivered ? "开始采集" : "定版后采集") : "开始评测";
  return seeds;
}

function message(text, error = false) {
  el("message").hidden = !text;
  el("message").classList.toggle("error", error);
  el("message").textContent = text;
}

async function api(path, data) {
  const response = await fetch("/api/" + path, data ? {
    method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(data)
  } : {});
  const result = await response.json();
  if (!response.ok) throw Error(result.error || "请求失败");
  return result;
}

async function release() {
  try {
    const state = await api("d3");
    delivered = state.package_ready;
    ready = true;
    el("delivery").dataset.release = delivered ? "ready" : "waiting";
    el("release").textContent = delivered ? "资产已验收" : "等待资产验收";
    el("release-detail").textContent = delivered ? "当前柜体已通过交付验收，可开始采集。" :
      !state.receipt_sha256 ? "缺少验收记录，采集批次将等待交付。" :
      state.cabinet_sha256 !== state.receipt_sha256 ? "柜体与验收记录的版本不同，采集批次将等待交付。" :
      "当前版本的验收项目尚未全部通过。";
    for (const [id, hash] of [["cabinet-hash", state.cabinet_sha256], ["receipt-hash", state.receipt_sha256]]) {
      el(id).textContent = hash ? hash.slice(0, 12) : "缺失";
      el(id).title = hash || "";
    }
    el("goal").textContent = state.target_deg;
  } catch (err) {
    ready = false;
    delivered = false;
    el("delivery").dataset.release = "error";
    el("release").textContent = "资产状态未知";
    el("release-detail").textContent = err.message;
    el("goal").textContent = "—";
    for (const id of ["cabinet-hash", "receipt-hash"]) { el(id).textContent = "—"; el(id).title = ""; }
  }
  sync();
}

const runRoot = job => "/runs/" + encodeURIComponent(job.name) + "/";
function setArchiveView() {
  const frames = archive?.frames || {};
  if (!frames[stage]?.length) stage = frames.initial?.length ? "initial" : "final";
  const available = frames[stage] || [];
  if (!available.includes(camera) && available.length) camera = available[0];
  const root = archive ? runRoot(archive) : "";
  for (const button of frameButtons) {
    const frame = button.dataset.frame;
    button.disabled = !frames[frame]?.length;
    button.setAttribute("aria-pressed", String(!button.disabled && stage === frame));
  }
  for (const button of cameraButtons) {
    const view = button.dataset.camera;
    button.disabled = !available.includes(view);
    button.setAttribute("aria-pressed", String(!button.disabled && camera === view));
    const thumb = button.querySelector("img");
    thumb.hidden = button.disabled;
    const file = root + stage + "_" + view + ".png";
    if (!button.disabled && thumb.getAttribute("src") !== file) thumb.src = file;
  }
  el("scene-report").hidden = !archive;
  if (archive) el("scene-report").href = root + "report.html";
  if (!available.length) {
    el("frame-link").hidden = true;
    el("scene-image").removeAttribute("src");
    el("scene-empty").hidden = false;
    el("scene-empty").textContent = "暂无参考评测图像";
    el("frame-caption").textContent = "参考评测存档";
    return;
  }

  const label = cameraNames[camera] + "相机 · " + frameNames[stage];
  const file = root + stage + "_" + camera + ".png";
  el("scene-image").alt = label + "，H012 操作 D3 柜体。点击查看原图";
  el("frame-link").href = file;
  if (el("scene-image").getAttribute("src") !== file) {
    el("frame-link").hidden = true;
    el("scene-empty").hidden = false;
    el("scene-empty").textContent = "正在读取图像…";
    el("frame-caption").textContent = label;
    el("scene-image").src = file;
  }
}
el("scene-image").addEventListener("load", () => {
  const img = el("scene-image");
  el("frame-link").hidden = false;
  el("scene-empty").hidden = true;
  el("frame-caption").textContent = cameraNames[camera] + "相机 · " + frameNames[stage] + "　" + img.naturalWidth + " × " + img.naturalHeight;
});
el("scene-image").addEventListener("error", () => {
  el("frame-link").hidden = true;
  el("scene-empty").hidden = false;
  el("scene-empty").textContent = "图像读取失败，可打开来源报告核对。";
});
for (const b of cameraButtons) b.onclick = () => { camera = b.dataset.camera; setArchiveView(); };
for (const b of frameButtons) b.onclick = () => { stage = b.dataset.frame; setArchiveView(); };

function element(tag, text, className) {
  const node = document.createElement(tag);
  node.textContent = text;
  if (className) node.className = className;
  return node;
}

function batchRow(job) {
  const row = document.createElement("tr");
  row.id = "batch-" + job.name;
  row.dataset.state = job.state;
  const mode = {collect: "轨迹采集", eval: "仿真评测"}[job.mode];
  row.insertCell().append(
    element("span", [mode, job.policy].filter(Boolean).join(" · "), "batch-type"),
    element("span", job.name, "batch-name")
  );
  row.insertCell().append(element("span", stateNames[job.state] || job.state, "status"));
  row.insertCell().textContent = (job.scored ?? "—") + " / " + (job.planned ?? "—");
  const actions = row.insertCell();
  if (job.report) {
    const link = element("a", "报告");
    link.setAttribute("aria-label", "查看报告 " + job.name);
    link.href = runRoot(job) + "report.html";
    actions.append(link);
    if (job.has_replays) {
      const replay = element("a", "回放");
      replay.setAttribute("aria-label", "查看回放 " + job.name);
      replay.href = link.href + "#evidence";
      actions.append(replay);
    }
  }
  for (const [allowed, op, label] of [[job.can_stop, "stop", "停止"], [job.can_resume, "resume", "续跑"]]) {
    if (!allowed) continue;
    const button = element("button", label, "mini-btn");
    button.type = "button";
    button.setAttribute("aria-label", label + " " + job.name);
    button.onclick = async () => {
      button.disabled = true;
      try { await api(op, {name: job.name}); message("已提交" + label + "请求"); await refresh(); }
      catch (err) { message(err.message, true); }
      finally { button.disabled = false; }
    };
    actions.append(button);
  }
  if (!actions.childElementCount) actions.textContent = "—";
  return row;
}

async function refresh() {
  if (refreshing) return;
  refreshing = true;
  try {
    const {jobs} = await api("jobs");
    const rows = jobs.filter(j => j.protocol === "routemanager.d3_knob/v1" || j.name.startsWith("d3_"));
    const signature = JSON.stringify(rows);
    el("batch-empty").hidden = rows.length > 0;
    el("batch-empty").textContent = "尚无 D3 批次";
    el("batch-table").hidden = !rows.length;
    if (signature === lastRows) return;
    lastRows = signature;
    waitingJob = rows.some(j => j.state === "waiting_asset");
    const active = rows.find(j => j.mode === "collect" && ["waiting_asset", "preparing", "running"].includes(j.state));
    el("pending-run").hidden = !active;
    if (active) {
      el("pending-link").href = "#batch-" + encodeURIComponent(active.name);
      el("pending-state").textContent = stateNames[active.state];
      el("pending-count").textContent = "已评分 " + (active.scored ?? 0) + " / " + active.planned + " 回合";
    }
    archive = rows.find(j => j.mode === "eval" && j.report && j.policy === "物理参考脚本" && (j.frames?.initial.length || j.frames?.final.length));
    setArchiveView();
    sync();
    const focusedAction = el("runs").contains(document.activeElement) ? document.activeElement.getAttribute("aria-label") : null;
    el("runs").replaceChildren(...rows.map(batchRow));
    if (focusedAction) el("runs").querySelector('[aria-label="' + CSS.escape(focusedAction) + '"]')?.focus({preventScroll:true});
    el("batch-count").textContent = rows.length + " 批";
  } catch (err) {
    el("batch-empty").hidden = false;
    el("batch-empty").textContent = "批次状态更新失败。 " + err.message;
    if (lastRows === null) setArchiveView();
  } finally { refreshing = false; }
}
form.elements.seeds.addEventListener("blur", () => {
  seedFieldVisited = true;
  sync();
});
form.addEventListener("input", sync);
form.addEventListener("submit", async event => {
  event.preventDefault();
  const seeds = sync();
  if (!form.reportValidity() || el("launch").disabled) return;
  const data = Object.fromEntries(new FormData(form));
  data.suite = "d3";
  data.seeds = seeds;
  data.wait_release = data.mode === "collect" && !delivered;
  data.rgb = form.elements.rgb.checked;
  data.repeats = Number(data.repeats);
  submitting = true;
  sync();
  try { const job = await api("start", data); message("已提交 " + job.name); await refresh(); }
  catch (err) { message(err.message, true); }
  finally { submitting = false; sync(); }
});

release();
refresh();
setInterval(() => { if (!document.hidden) refresh(); }, 3000);
setInterval(() => { if (!document.hidden) release(); }, 30000);
document.addEventListener("visibilitychange", () => { if (!document.hidden) { release(); refresh(); } });
