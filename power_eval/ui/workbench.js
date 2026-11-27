"use strict";

const languages = { canonical: "标准指令", paraphrase: "同义改写", attribute: "属性描述", spatial: "空间关系", heldout: "留出表达" };
const compareAxes = {
  policy: "策略", eval_background: "测试背景", eval_initial: "测试初态", language: "指令组",
  disturbance: "在途扰动", collection_background: "训练数据背景", training_initial: "采集初态",
  vr: "VR 纠偏数据", filter: "数据筛选", action_mode: "训练动作表示",
};
const stateNames = { preparing: "准备中", waiting_asset:"等待资产定版", running: "运行中", completed: "已完成", interrupted: "已中断", error: "运行出错" };
const backgroundNames = { fixed: "固定台架", photos: "六面工厂照片", "3d": "三维工厂" };
const cameraNames = { front: "前视", wrist: "腕部" };
const byId = (id) => document.getElementById(id);
let seedFieldVisited = false;
const form = byId("setup");
const formatNumber = new Intl.NumberFormat("zh-CN");
const formatTime = new Intl.DateTimeFormat("zh-CN", {
  month: "2-digit", day: "2-digit", hour: "2-digit", minute: "2-digit", hourCycle: "h23",
});
let jobs = [];
let jobsSignature;
let refreshPromise;
let selectedCamera = "front";
let pictureKey = "";
let submitting = false;
let online = false;

function element(tag, text, css) {
  const result = document.createElement(tag);
  if (text !== undefined) result.textContent = text;
  if (css) result.className = css;
  return result;
}

for (const [family, label] of Object.entries(languages)) {
  const option = element("label", undefined, "choice");
  const input = element("input");
  input.type = "checkbox";
  input.name = "language";
  input.value = family;
  input.defaultChecked = family === "canonical";
  option.append(input, element("span", label));
  byId("language").append(option);
}
for (const [key, label] of Object.entries(compareAxes)) byId("vary").add(new Option(label, key));

function configuration() {
  const data = new FormData(form);
  const values = Object.fromEntries(data);
  values.tasks = data.getAll("tasks");
  values.language = data.getAll("language");
  values.repeats = Number(values.repeats);
  values.horizon = Number(values.horizon);
  values.rgb = data.has("rgb");
  const rawSeeds = values.seeds.trim();
  values.seeds = rawSeeds ? rawSeeds.split(/[\s,，]+/).map(Number) : [];
  return values;
}

function updatePlan() {
  const d = configuration();
  const seedInput = form.elements.seeds;
  const rawSeeds = seedInput.value.trim();
  const validSeeds = !rawSeeds || (
    rawSeeds.split(/[\s,，]+/).every((v) => /^\d+$/.test(v)) &&
    d.seeds.every((v) => Number.isInteger(v) && v >= 0 && v < 2 ** 32) &&
    new Set(d.seeds).size === d.seeds.length
  );
  seedInput.setCustomValidity(validSeeds ? "" : "用空格或逗号分开填写 0 至 4294967295 的整数，每个数只用一次。");
  const seedMessage = seedFieldVisited ? seedInput.validationMessage : "";
  seedInput.setAttribute("aria-invalid", String(Boolean(seedMessage)));
  if (byId("seed-error").textContent !== seedMessage) byId("seed-error").textContent = seedMessage;
  const seeds = d.seeds.length || 10;
  const validNumbers = Number.isSafeInteger(d.repeats) && d.repeats > 0 && Number.isSafeInteger(d.horizon) && d.horizon > 0;
  const n = seeds * d.tasks.length * d.language.length * d.repeats;
  const valid = validSeeds && validNumbers && Number.isSafeInteger(n) && n > 0;
  const count = valid ? formatNumber.format(n) : "—";
  byId("count").textContent = count;
  byId("mobile-count").textContent = count;
  let formula = d.tasks.length + " 项任务 × " + d.language.length + " 组指令 × " + seeds + " 个种子 × " + d.repeats + " 次";
  if (!validSeeds) formula = seedInput.validationMessage;
  else if (!d.tasks.length || !d.language.length) formula = "请至少选择一项任务和一组指令";
  else if (!validNumbers || !Number.isSafeInteger(n)) formula = "请核对回合长度和重复次数";
  byId("formula").textContent = formula;
  byId("launch").disabled = submitting || !online || !valid;
  byId("launch-label").textContent = submitting ? "正在提交…" : "开始评测";
  byId("mobile-launch").disabled = byId("launch").disabled;
  byId("mobile-launch-label").textContent = byId("launch-label").textContent;
  form.elements.endpoint.required = d.policy === "http";
  form.elements["model-id"].required = d.policy === "http";
  form.elements.checkpoint.required = d.policy === "lerobot";
}

function message(id, text, isError = false) {
  const box = byId(id);
  box.textContent = text;
  box.hidden = !text;
  box.classList.toggle("error", isError);
}

async function api(path, data) {
  const options = data ? {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data),
  } : {};
  const response = await fetch("/api/" + path, options);
  const result = await response.json();
  if (!response.ok) throw Error(result.error || "请求未完成");
  return result;
}

function runFile(run, filename) {
  return "/runs/" + encodeURIComponent(run) + "/" + filename;
}

form.elements.seeds.addEventListener("blur", () => {
  seedFieldVisited = true;
  updatePlan();
});
form.addEventListener("input", updatePlan);
form.addEventListener("invalid", (e) => {
  const section = e.target.closest("details");
  if (section) section.open = true;
}, true);
form.elements.policy.addEventListener("change", () => {
  if (["http", "lerobot"].includes(form.elements.policy.value)) byId("sources").open = true;
});
form.elements.background.addEventListener("change", () => {
  if (form.elements.background.value !== "fixed") byId("sources").open = true;
  updatePicture();
});
form.addEventListener("reset", () => {
  seedFieldVisited = false;
  requestAnimationFrame(() => {
    byId("sources").open = false;
    byId("controls").open = false;
    selectedCamera = "front";
    message("notice", "已恢复默认评测配置");
    updatePlan();
    updatePicture();
  });
});
form.addEventListener("submit", async (e) => {
  e.preventDefault();
  updatePlan();
  if (byId("launch").disabled || !form.reportValidity()) return;
  submitting = true;
  updatePlan();
  try {
    const result = await api("start", configuration());
    message("notice", "已提交 " + result.name);
    await refresh();
  } catch (error) {
    message("notice", error.message, true);
  } finally {
    submitting = false;
    updatePlan();
  }
});

function updatePicture() {
  const background = form.elements.background.value;
  const record = jobs.find((j) => j.background_mode === background && j.camera_views?.length);
  const views = record?.camera_views || [];
  if (views.length && !views.includes(selectedCamera)) selectedCamera = views[0];
  for (const button of document.querySelectorAll("[data-camera]")) {
    button.setAttribute("aria-pressed", String(button.dataset.camera === selectedCamera));
    button.disabled = !views.includes(button.dataset.camera);
  }
  const key = record ? runFile(record.name, "initial_" + selectedCamera + ".png") : "empty:" + background;
  if (pictureKey === key) return;
  pictureKey = key;
  const image = byId("camera-image");
  const empty = byId("camera-empty");
  const link = byId("frame-source");
  const caption = byId("frame-caption");
  const size = byId("frame-size");
  byId("open-image").disabled = true;
  image.hidden = true;
  size.hidden = true;
  empty.hidden = false;
  caption.textContent = backgroundNames[background];
  link.hidden = !record?.report;
  if (record?.report) link.href = runFile(record.name, "report.html");
  if (!record) {
    empty.textContent = "此背景暂无初态图。启用 RGB 后运行一批即可保存。";
    return;
  }
  empty.textContent = "正在读取初态帧";
  image.onload = () => {
    if (pictureKey !== key) return;
    image.hidden = false;
    empty.hidden = true;
    byId("open-image").disabled = false;
    caption.textContent = backgroundNames[background] + "初态图";
    size.textContent = image.naturalWidth + " × " + image.naturalHeight;
    size.hidden = false;
  };
  image.onerror = () => {
    if (pictureKey === key) empty.textContent = "此记录的相机帧无法读取";
  };
  image.alt = backgroundNames[background] + "的" + cameraNames[selectedCamera] + "相机初态图";
  image.dataset.record = record.name;
  image.src = key;
}

for (const button of document.querySelectorAll("[data-camera]")) {
  button.addEventListener("click", () => { selectedCamera = button.dataset.camera; updatePicture(); });
}
const dialog = byId("image-dialog");
byId("open-image").addEventListener("click", () => {
  const image = byId("camera-image");
  byId("large-image").src = image.src;
  byId("large-image").alt = image.alt;
  byId("image-title").textContent = image.alt;
  byId("image-source").textContent = image.dataset.record;
  dialog.showModal();
});
byId("close-image").addEventListener("click", () => dialog.close());
dialog.addEventListener("click", (e) => { if (e.target === dialog) dialog.close(); });

function statusBadge(job) {
  const badge = element("span", stateNames[job.state] || job.state, "status");
  badge.dataset.state = job.state;
  return badge;
}

function jobActions(job, openErrors) {
  const actions = element("div", undefined, "row-actions");
  if (job.report) {
    const link = element("a", "查看报告", "inline-link");
    link.href = runFile(job.name, "report.html");
    link.target = "_blank";
    link.rel = "noopener";
    actions.append(link);
  }
  for (const [allowed, op, label] of [[job.can_stop, "stop", "停止"], [job.can_resume, "resume", "续跑"]]) {
    if (!allowed) continue;
    const b = element("button", label, "mini-btn");
    b.type = "button";
    b.dataset.op = op;
    b.addEventListener("click", async () => {
      b.disabled = true;
      try {
        await api(op, { name: job.name });
        message("notice", op === "stop" ? "已请求在控制步边界停止" : "正在按原配置续跑");
        await refresh();
      } catch (error) {
        message("notice", error.message, true);
      } finally {
        b.disabled = false;
      }
    });
    actions.append(b);
  }
  if (job.error) {
    const error = element("details");
    error.open = openErrors.has(job.name);
    error.append(element("summary", "错误详情"), element("pre", job.error));
    actions.append(error);
  }
  return actions;
}

function renderJobs() {
  const root = byId("runs");
  const query = byId("job-search").value.trim().toLowerCase();
  const visible = jobs.filter((j) => (j.name + " " + j.policy + " " + (stateNames[j.state] || j.state)).toLowerCase().includes(query));
  if (!visible.length) {
    root.replaceChildren(element("p", jobs.length ? "没有匹配的评测批次" : "尚无评测批次", "empty"));
    return;
  }
  const openErrors = new Set([...root.querySelectorAll("details[open]")].map((d) => d.closest("tr").dataset.run));
  const focus = root.contains(document.activeElement) ? document.activeElement : null;
  const focusRun = focus?.closest("tr")?.dataset.run;
  const focusTarget = focus?.dataset.op || focus?.tagName;
  const table = element("table");
  table.setAttribute("aria-label", "评测批次记录");
  const head = table.createTHead().insertRow();
  for (const [title, css] of [["批次标识"], ["策略", "policy-col"], ["状态"], ["评分进度"], ["最近更新", "time-col"], ["操作"]]) {
    const th = element("th", title, css);
    th.scope = "col";
    head.append(th);
  }
  const body = table.createTBody();
  for (const job of visible) {
    const tr = body.insertRow();
    tr.dataset.run = job.name;
    const idCell = tr.insertCell();
    idCell.textContent = job.name;
    idCell.dataset.policy = job.policy || "";
    tr.append(element("td", job.policy || "—", "policy-col"));
    tr.insertCell().append(statusBadge(job));
    tr.insertCell().textContent = (job.scored ?? 0) + " / " + (job.planned ?? 0);
    const when = job.updated ? new Date(job.updated) : null;
    const stamp = element("td", when && !isNaN(when) ? formatTime.format(when) : "—", "time-col time-cell");
    if (job.updated) stamp.title = job.updated;
    tr.append(stamp);
    tr.insertCell().append(jobActions(job, openErrors));
  }
  const wrap = element("div", undefined, "scroll");
  wrap.append(table);
  root.replaceChildren(wrap);
  if (focusRun) {
    const row = [...body.rows].find((tr) => tr.dataset.run === focusRun);
    const nextFocus = [...(row?.querySelectorAll("a,button,summary") || [])].find((e) => (e.dataset.op || e.tagName) === focusTarget);
    nextFocus?.focus({ preventScroll: true });
  }
}

byId("job-search").addEventListener("input", renderJobs);

function runOptions(id, list, index) {
  const select = byId(id);
  if (select.length === list.length && list.every((j, i) => select.options[i].value === j.name)) return;
  const value = select.value;
  select.replaceChildren(...list.map((j) => new Option(j.name, j.name)));
  if (list.some((j) => j.name === value)) select.value = value;
  else select.selectedIndex = index;
}

function renderSummary() {
  byId("total-jobs").textContent = formatNumber.format(jobs.length);
  byId("total-scored").textContent = formatNumber.format(jobs.reduce((sum, j) => sum + (j.scored || 0), 0));
  byId("active-jobs").textContent = formatNumber.format(jobs.filter((j) => j.state === "running" || j.state === "preparing").length);
  const complete = jobs.filter((j) => j.state === "completed");
  const latest = complete.filter((j) => j.report).slice(0, 3);
  const list = byId("recent-reports");
  const signature = JSON.stringify(latest.map(({name, policy, scored, protocol}) => [name, policy, scored, protocol]));
  if (list.dataset.signature !== signature) {
    list.dataset.signature = signature;
    list.replaceChildren(...latest.map((job) => {
      const item = element("li");
      const link = element("a");
      link.href = runFile(job.name, "report.html");
      const task = job.protocol === "routemanager.d3_knob/v1" ? "D3 储能旋钮" : "H012 按钮";
      link.append(element("span", task + " · " + job.policy), element("small", (job.scored ?? 0) + " 回合"));
      item.append(link);
      return item;
    }));
    if (!latest.length) list.append(element("li", "暂无已完成的评测报告"));
  }
  byId("comparison").hidden = complete.length < 2;
  byId("comparison-link").hidden = complete.length < 2;
  if (complete.length >= 2) {
    const previous = [byId("left").value, byId("right").value];
    runOptions("left", complete, 1);
    runOptions("right", complete, 0);
    if (previous[0] !== byId("left").value || previous[1] !== byId("right").value) message("delta", "");
  } else message("delta", "");
  renderJobs();
  updatePicture();
}

async function loadJobs() {
  try {
    const result = await api("jobs");
    online = true;
    const next = JSON.stringify(result.jobs);
    if (next !== jobsSignature) {
      jobs = result.jobs;
      jobsSignature = next;
      renderSummary();
    }
  } catch (error) {
    online = false;
    if (!jobsSignature) {
      byId("recent-reports").replaceChildren(element("li", "暂时无法读取报告"));
      byId("runs").replaceChildren(element("p", "暂时无法读取评测批次", "empty"));
      byId("camera-empty").textContent = "暂时无法读取相机记录";
      for (const button of document.querySelectorAll("[data-camera]")) button.disabled = true;
    }
  }
  const connection = byId("connection");
  connection.dataset.state = online ? "online" : "offline";
  connection.lastElementChild.textContent = online ? "本机服务在线" : "服务连接中断";
  updatePlan();
}

function refresh() {
  if (!refreshPromise) refreshPromise = loadJobs().finally(() => { refreshPromise = null; });
  return refreshPromise;
}

const pair = byId("pair");
pair.addEventListener("change", () => message("delta", ""));
pair.addEventListener("submit", async (e) => {
  e.preventDefault();
  const button = pair.querySelector("button[type=submit]");
  const selection = { left: byId("left").value, right: byId("right").value, vary: byId("vary").value };
  const stillSelected = () => Object.entries(selection).every(([id, value]) => byId(id).value === value);
  if (selection.left === selection.right) {
    message("delta", "请选择两个不同的批次", true);
    return;
  }
  button.disabled = true;
  try {
    const x = await api("compare", selection);
    if (stillSelected()) message("delta", x.pairs.length + " 个配对回合，基线成功率 " +
      (100 * x.left.success_rate).toFixed(1) + "%，对照 " + (100 * x.right.success_rate).toFixed(1) +
      "%，相差 " + x.success_delta_pp.toFixed(1) + " 个百分点。");
  } catch (error) {
    if (stillSelected()) message("delta", error.message, true);
  } finally {
    button.disabled = false;
  }
});

const navigation = [...document.querySelectorAll('.topnav a[href^="#"]')];
function markNavigation() {
  const links = navigation.filter((a) => !a.hidden);
  let current = links[0];
  for (const a of links) if (document.querySelector(a.hash).getBoundingClientRect().top <= 105) current = a;
  if (window.scrollY > 0 && Math.ceil(window.innerHeight + window.scrollY) >= document.documentElement.scrollHeight - 2) current = links.at(-1);
  for (const a of links) {
    if (a === current) a.setAttribute("aria-current", "location");
    else a.removeAttribute("aria-current");
  }
}
let navScheduled = false;
const setupPanel = byId("workspace");
function updateMobilePlan() {
  const bounds = setupPanel.getBoundingClientRect();
  const button = byId("launch").getBoundingClientRect();
  const keyboard = document.activeElement?.matches("input:not([type=checkbox]),select");
  const visibleButton = button.top >= 0 && button.bottom <= innerHeight;
  byId("mobile-plan").hidden = !matchMedia("(max-width:600px)").matches || dialog.open ||
    keyboard || visibleButton || bounds.top > innerHeight || bounds.bottom < 60;
}
window.addEventListener("scroll", () => {
  if (!navScheduled) {
    navScheduled = true;
    requestAnimationFrame(() => { markNavigation(); updateMobilePlan(); navScheduled = false; });
  }
}, { passive: true });
window.addEventListener("resize", updateMobilePlan);
document.addEventListener("focusin", updateMobilePlan);
document.addEventListener("focusout", () => requestAnimationFrame(updateMobilePlan));
dialog.addEventListener("close", updateMobilePlan);
new ResizeObserver(updateMobilePlan).observe(setupPanel);
updateMobilePlan();
updatePlan();
// 直接打开批次或配对实验时，等列表和原本隐藏的配对区出现后再定位。
const initialSection = location.hash;
refresh().then(() => {
  if (initialSection && location.hash === initialSection) {
    requestAnimationFrame(() => document.getElementById(initialSection.slice(1))?.scrollIntoView());
  }
});
window.setInterval(() => { if (!document.hidden) refresh(); }, 3000);
document.addEventListener("visibilitychange", () => { if (!document.hidden) refresh(); });
