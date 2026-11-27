(() => {
  const $ = (id) => document.getElementById(id);
  const lijia = location.pathname.replace(/\/$/, "") === "/factory/lijia-3dgs";
  const onServer = document.documentElement.hasAttribute("data-lijia-server");
  const endpoint = lijia ? "/api/lijia-3dgs" : "/api/gui-demo";
  const files = lijia ? "/lijia-demo-assets/" : "/gui-demo-assets/";
  const preview="/factory/lijia-3dgs/files/verification/overview.jpg";
  const captions = { side: "机械臂侧视", gallery: "管廊工位", row: "双柜暂存", button: "按钮近景", conveyor: "输送线", receiving: "收货月台", custom: "手动视角" };
  const windows = { closed: "窗口已关闭。", opening: "正在启动 Isaac Sim 并加载工厂…", syncing: "正在同步仿真初态…", ready: "已连接桌面窗口「H012 原动力柜演示」。" };
  let coordinateFile;
  function displayD3(pose) {
    if (!coordinateFile) return;
    const m = coordinateFile.map_from_scan_row_matrix, p = pose || coordinateFile.map;
    const d = p.position.map((v,i) => v - m[3][i]);
    const scan = [0,1,2].map(j => d.reduce((sum,x,k) => sum + x * m[j][k], 0));
    const xyz = a => "(" + a.map(n=>n.toFixed(3)).join(", ") + ") 米";
    const [qx,qy,qz,qw]=p.orientation;
    const yaw=Math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))*180/Math.PI;
    $("d3-coordinates").textContent=(pose ? (onServer ? "服务器实例" : "当前 GUI") : "默认布置")+"的 D3 根原点在 map 中为 "+xyz(p.position)
      +"，柜门朝向角为 "+yaw.toFixed(1)+"°。礼嘉原始扫描中为 "+xyz(scan)+"。";
  }
  if (lijia) {
    document.title = "礼嘉 3DGS 实景测评 · RouteManager";
    $("scene-title").textContent = "礼嘉 3DGS 实景测评";
    $("scene-description").textContent = "礼嘉原始厂房中，H012 在坡道旁操作原动力柜 Btn05。";
    document.querySelector("nav [aria-current]").href = "/factory/lijia-3dgs";
    $("lijia-position").hidden = false;
    if (onServer) {
      const nav = document.querySelector(".main-nav");
      const status = nav.querySelector('a[href="/"]');
      status.href = "/sim/status";
      status.textContent = "仿真状态";
      const truth = nav.querySelector('a[href="/factory/"]');
      truth.href = "/sim/ground_truth";
      truth.textContent = "实时状态与事件";
      document.querySelector('#lijia-position a[href*="/sim/ground_truth"]').href =
        "/sim/ground_truth?object_ids=d3_01";
    }
    Object.assign(captions, {row:"D3 柜位",gallery:"厂房俯视",conveyor:"坡道通道",receiving:"工位总览"});
    windows.ready = onServer ? "已连接服务器的 Isaac 实时视口。" : "已连接桌面窗口「礼嘉 3DGS · H012 与双柜」。";
    for (const b of document.querySelectorAll("[data-view]")) if (captions[b.dataset.view]) b.textContent=captions[b.dataset.view];
    fetch("/factory/lijia-3dgs/files/d3_pose.json").then(r=>r.json()).then(p=>{
      coordinateFile=p;displayD3();
    }).catch(()=>{ $("d3-coordinates").textContent="坐标文件暂时无法读取。"; });
    fetch("/factory/lijia-3dgs/files/package.json",{cache:"no-store"}).then(r=>{if(r.ok) $("lijia-package").hidden=false;}).catch(()=>{});

  }
  let state = {}, sending = false, frame = "", tableKey = "", fault = "", revision = 0;
  const lamp = (value) => value ? "亮" : "灭";
  function render() {
    if (lijia) displayD3(state.d3_pose);
    const job = state.job, ready = state.window === "ready", busy = ["running","stopping"].includes(job?.state);
    $("window-status").textContent = windows[state.window] || "正在连接工作台…";
    $("open").textContent = ready ? (onServer ? "刷新实时视口" : "显示 Isaac 窗口") : state.window === "opening" ? "正在打开…" : "打开 Isaac Sim";
    $("open").disabled = sending || !state.window || ["opening","syncing"].includes(state.window);
    $("send").disabled = sending || !ready || busy || state.safety !== "NORMAL";
    $("send").textContent = job?.state === "passed" ? "再按两次 Btn05" : "连续按两次 Btn05";
    $("stop").hidden = !busy;
    $("stop").disabled = sending || job?.state === "stopping";
    $("run-status").textContent = job?.phase || (ready ? "可以发出指令。窗口会自动运行。" : "等待 Isaac 窗口。");
    const problem = fault || state.error || (job?.state === "failed" ? job.phase : "");
    $("error").textContent = problem;
    $("error").hidden = !problem;
    const shot = state.viewport;
    for (const b of document.querySelectorAll("[data-view]")) {
      b.disabled = !ready || sending;
      b.setAttribute("aria-pressed", String((shot?.mode || "auto") === b.dataset.view));
    }
    if (shot && state.session) {
      const stream = state.stream && !document.hidden;
      const next = stream ? state.stream : state.session + "/" + shot.frame;
      if (next !== frame) {
        frame = next;
        $("frame").src = stream ? state.stream : files + state.session + "/viewport.jpg?v=" + shot.frame;
        $("frame").hidden = false;
        $("placeholder").hidden = true;
      }
      const fps = state.performance?.viewport_fps;
      $("view-status").textContent = (captions[shot.view] || "Isaac 视口") + (Number.isFinite(fps) ? " · 原生视口 " + fps.toFixed(1) + " FPS" : "");
    } else {
      frame = "";
      if (lijia) {
        if ($("frame").getAttribute("src") !== preview) $("frame").src = preview;
        $("frame").hidden = false; $("placeholder").hidden = true;
        $("view-status").textContent = "礼嘉工位 · 原生验收画面";
      } else {
        $("frame").hidden = true; $("placeholder").hidden = false;
        $("view-status").textContent = "等待视口";
      }
    }
    $("sensor-mode").textContent = state.camera_streams === "off" ? "流畅观看模式，机载相机已关闭。" :
      (ready && lijia ? "七路机载 RGB 与四路深度正在渲染。" : "");
    const live = state.truth;
    $("lamp").textContent = live ? "Btn05 自身绿灯 · " + lamp(live.state.lit) : "Btn05 灯态待采样";
    const events = job?.episode && live?.episode === job.episode ? live.events : (job?.events || []);
    const key = JSON.stringify(events);
    if (key !== tableKey) {
      tableKey = key;
      $("rows").replaceChildren(...events.map(e => {
        const tr = document.createElement("tr");
        for (const value of [e.seq, seconds(e.stamp) + " 秒", e.action === "press" ? "按下" : "松手", lamp(e.state_before.lit), lamp(e.state_after.lit)]) {
          const td = document.createElement("td"); td.textContent = value; tr.append(td);
        }
        return tr;
      }));
    }
    $("table").hidden = !events.length;
    $("events-empty").hidden = !!events.length;
    $("transcript").hidden = !job?.transcript;
    if (job?.transcript) $("transcript").href = files + state.session + "/" + job.id + "/http_transcript.json";
  }
  function seconds(t) { return (t.sec + t.nanosec / 1e9).toFixed(3); }
  async function refresh() {
    const request = ++revision;
    try {
      const response = await fetch(document.hidden ? endpoint : endpoint + "?watch=1", {cache:"no-store"});
      const data = await response.json();
      if (!response.ok) throw new Error(data.error);
      if (request !== revision) return;
      state = data;
      render();
    } catch (err) {
      if (request !== revision) return;
      state.window = null;
      render();
      $("window-status").textContent = "工作台连接中断，正在重连。";
    }
  }
  async function action(name, extra={}) {
    if (sending) return;
    sending = true; fault = ""; render();
    try {
      const response = await fetch(endpoint + "/" + name, {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify({session:state.session, ...extra})});
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || "指令发送失败。");
    } catch (err) { fault = err.message; }
    finally { await refresh(); sending = false; render(); }
  }
  $("open").addEventListener("click", () => action("open"));
  $("send").addEventListener("click", () => action("start"));
  $("stop").addEventListener("click", () => action("stop", {job:state.job.id}));
  for (const b of document.querySelectorAll("[data-view]")) b.addEventListener("click", () => action("view", {view:b.dataset.view}));
  $("frame").addEventListener("load", () => { if (frame) { $("frame").hidden=false; $("placeholder").hidden=true; } });
  $("frame").addEventListener("error", () => { frame=""; $("frame").hidden=true; $("placeholder").hidden=false; });
  async function poll() {
    await refresh();
    window.setTimeout(poll, document.hidden ? 3000 : 850);
  }
  document.addEventListener("visibilitychange", refresh);
  poll();
})();
