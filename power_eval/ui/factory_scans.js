(() => {
  const el = id => document.getElementById(id);
  const captions = {overview: "全景", aisle: "通道", cabinets: "暂存双柜"};
  let sites = [], current, view = "overview", compare = false, connected = false, timer, generation = 0;
  function selectSite(id, sync = true) {
    const next = sites.find(x => x.id === id);
    if (!next) return;
    current = next;
    if (!current.reference_available) compare = false;
    el("sites").value = current.id;
    history.replaceState(null, "", "#" + current.id);
    for (const b of el("site-list").querySelectorAll("button")) {
      if (b.dataset.site === id) b.setAttribute("aria-current", "true");
      else b.removeAttribute("aria-current");
    }
    update();
    if (sync && connected && el("sync").checked) open("editable");
  }
  function update() {
    const prefix = "/factory/scans/" + current.id + "/";
    const canCompare = current.reference_available && view !== "cabinets";
    const both = canCompare && compare;
    el("name").textContent = current.name;
    el("note").textContent = view === "cabinets" ? "两台柜的模型和操作面可在这个机位核对，安装位置暂定。" : current.note;
    el("edit-label").textContent = "资产搭建 · " + captions[view];
    el("original").hidden = !both;
    el("toggle-reference").hidden = !canCompare;
    el("toggle-reference").textContent = both ? "收起现场参考" : "查看现场参考";
    el("toggle-reference").setAttribute("aria-expanded", String(both));
    el("open-source").hidden = !both;
    document.querySelector(".pair").classList.toggle("single", !both);
    for (const b of el("views").querySelectorAll("button")) b.setAttribute("aria-pressed", String(b.dataset.view === view));
    if (both) {
      el("ref").src = prefix + "photographs/" + view + ".jpg";
      el("ref-link").href = el("ref").src;
    } else {
      el("ref").removeAttribute("src"); el("ref-link").removeAttribute("href");
    }
    el("edit").src = prefix + "inspection/" + view + ".jpg"; el("edit-link").href = el("edit").src;
    el("parts").textContent = current.parts + " 组"; el("size").textContent = current.size_m.join(" × ") + " 米";
    el("path").textContent = current.path;
    el("list-link").href = prefix + "assets.json"; el("qa-link").href = prefix + "validation.json";
    el("map-link").href = prefix + "ros_map.zip";
    el("source-links").replaceChildren(); el("references").hidden = !current.sources.length;
    for (const source of current.sources) {
      const a = document.createElement("a"); a.textContent = source.title; a.href = source.url;
      a.title = source.detail; a.target = "_blank"; a.rel = "noopener noreferrer"; el("source-links").append(a);
    }
  }
  async function open(mode) {
    clearTimeout(timer);
    const local = ++generation, selection = {site:current.id, mode, view}, label = current.name;
    el("status").textContent = "正在打开" + label + "…";
    try {
      const r = await fetch("/api/factory-scans/open", {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(selection)});
      const result = await r.json(); if (!r.ok) throw Error(result.error);
      const until = Date.now() + 180000;
      async function check() {
        if (local !== generation) return;
        try {
          const s = await (await fetch("/api/factory-scans/viewer", {cache:"no-store"})).json();
          if (local !== generation) return;
          if (s.request === result.request && s.status === "ready") {
            connected = true; el("sync-label").hidden = false;
            el("status").textContent = "Isaac 正在显示" + label + "的" + (mode === "reference" ? "原扫描" : captions[selection.view]) + "。"; return;
          }
          if ((s.request === result.request && s.status === "error") || s.status === "closed" || Date.now() > until) {
            if (s.status === "closed") connected = false;
            el("status").textContent = s.detail || (s.status === "closed" ? "Isaac 窗口已关闭。" : "窗口尚未就绪，可再次打开。"); return;
          }
          timer = setTimeout(check, 650);
        } catch { if (local === generation) el("status").textContent = "暂时无法连接本机 Isaac。"; }
      }
      if (local === generation) check();
    } catch (err) { if (local === generation) el("status").textContent = err.message; }
  }
  el("sites").addEventListener("change", e => selectSite(e.target.value));
  for (const b of el("views").querySelectorAll("button")) b.addEventListener("click", () => {
    view = b.dataset.view; update(); if (connected && el("sync").checked) open("editable");
  });
  el("toggle-reference").onclick = () => { compare = !compare; update(); };
  el("open-model").onclick = () => open("editable"); el("open-source").onclick = () => open("reference");
  fetch("/api/factory-scans").then(r => r.json()).then(data => {
    sites = data.sites; if (!sites?.length) throw Error("厂房清单尚未生成");
    for (const [kind,label] of [["site","参考现场布局"],["designed","独立设计"]]) {
      const group = document.createElement("optgroup"); group.label = label;
      const heading = document.createElement("h3"); heading.textContent = label; el("site-list").append(heading);
      for (const site of sites.filter(s => s.kind === kind)) {
        const o = document.createElement("option"); o.value = site.id; o.textContent = site.name; group.append(o);
        const b = document.createElement("button"); b.type = "button"; b.dataset.site = site.id;
        b.textContent = site.name; b.onclick = () => selectSite(site.id); el("site-list").append(b);
      }
      el("sites").append(group);
    }
    const desired = location.hash.slice(1);
    selectSite(sites.some(site => site.id === desired) ? desired : data.default, false);
    addEventListener("hashchange", () => selectSite(location.hash.slice(1)));
  }).catch(e => { el("status").textContent = e.message; el("name").textContent = "未读取到厂房清单"; });
})();
