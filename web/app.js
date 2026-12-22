// app.js - giao diện xem bố cục, tự giải file JSON trực tiếp trên trình duyệt và chấm điểm
(function () {
  const $ = (id) => document.getElementById(id);
  const svg = $("svg"), wrap = $("wrap"), tip = $("tooltip");
  const NS = "http://www.w3.org/2000/svg";
  const state = {
    input: null, output: null, result: null, colorBy: "type", view: null,
    focusSet: null, showGap: false, meta: null,
    v6Output: null, v6Result: null, v0Output: null, viewingV0: false,
    examples: [], customInput: null, customOutput: null, customName: null,
    worker: null, solving: false,
  };

  const fmt = (x, d = 0) => x == null ? "–" : x.toLocaleString("vi-VN", { minimumFractionDigits: d, maximumFractionDigits: d });
  function hue(i) { return `hsl(${(i * 137.508) % 360} 62% 70%)`; }

  function normalizeInput(raw) {
    if (!raw || typeof raw !== "object" || !Array.isArray(raw.pieces) || raw.pieces.length === 0) {
      throw new Error("File JSON không có danh sách mảnh 'pieces' hợp lệ.");
    }
    const L = raw.L != null ? Number(raw.L) : 6000;
    const W = raw.W != null ? Number(raw.W) : 1500;
    if (!Number.isFinite(L) || L <= 0 || !Number.isFinite(W) || W <= 0) {
      throw new Error("Kích thước tấm vải L, W không hợp lệ.");
    }
    return { ...raw, L, W };
  }

  function parseJsonText(text) {
    const clean = String(text || "").replace(/^\uFEFF/, "").trim();
    if (!clean) throw new Error("Nội dung JSON trống.");
    return JSON.parse(clean);
  }

  function stopSolver() {
    if (state.worker) {
      try { state.worker.postMessage({ type: "stop" }); } catch (_) {}
      try { state.worker.terminate(); } catch (_) {}
      state.worker = null;
    }
    state.solving = false;
    updateSolveUi();
  }

  function updateSolveUi(statusText = null) {
    const isCustom = $("example").value === "custom";
    $("drop").classList.toggle("custom-active", isCustom);
    const hasCustomIn = !!state.customInput;
    $("solveControls").hidden = !hasCustomIn && !isCustom;
    $("btnSolve").disabled = !hasCustomIn || state.solving;
    $("btnStop").hidden = !state.solving;
    $("solveTime").disabled = state.solving;

    const info = $("customFileInfo");
    if (hasCustomIn) {
      const inp = state.customInput;
      const pcsPerSet = inp.pieces.reduce((s, p) => s + (p.quantity || 0), 0);
      info.hidden = false;
      info.innerHTML = `<b>${(state.customName || "custom.json").replace(/</g, "&lt;")}</b> · ` +
        `${fmt(inp.L)} × ${fmt(inp.W)} mm · ${inp.pieces.length} loại (${pcsPerSet} mảnh/bộ)`;
    } else {
      info.hidden = true;
    }

    const st = $("solveStatus");
    if (statusText) {
      st.hidden = false;
      st.textContent = statusText;
    } else if (!state.solving) {
      st.hidden = true;
    }
  }

  function runBrowserSolver(inp) {
    if (!inp) return;
    stopSolver();
    state.solving = true;
    const timeSec = Number($("solveTime").value) || 5;
    updateSolveUi(`Đang xếp vải trên trình duyệt (tối đa ${timeSec}s)...`);
    const v = $("verdict");
    v.className = "verdict wait";
    v.textContent = `Đang giải (tối đa ${timeSec}s)...`;

    const onDone = (res) => {
      state.solving = false;
      state.worker = null;
      const out = res.output || { placements: [] };
      state.customOutput = out;
      const sec = ((res.elapsedMs || 0) / 1000).toFixed(2);
      updateSolveUi(`Hoàn tất trong ${sec}s · xếp được ${res.n}/${res.ub} bộ (bấm "Tải JSON" để lưu).`);
      setData(inp, out, { customSolved: true, elapsedMs: res.elapsedMs }, null);
    };

    const onError = (msg) => {
      state.solving = false;
      state.worker = null;
      updateSolveUi(`Lỗi khi giải: ${msg}`);
      setData(inp, { placements: [] }, null, null);
    };

    // Ưu tiên chạy Web Worker để không đơ giao diện; fallback main thread nếu mở file://
    let workerStarted = false;
    if (typeof Worker !== "undefined" && location.protocol !== "file:") {
      try {
        const w = new Worker("solver-worker.js");
        state.worker = w;
        w.onmessage = (ev) => {
          const msg = ev.data || {};
          if (msg.type === "progress") {
            updateSolveUi(`${msg.phase || "Đang tối ưu..."} (${msg.pct || 0}%)`);
            $("verdict").textContent = `Đang giải... ${msg.n || 0}/${msg.ub || "?"} bộ (${msg.pct || 0}%)`;
          } else if (msg.type === "done") {
            w.terminate();
            onDone(msg);
          } else if (msg.type === "error") {
            w.terminate();
            onError(msg.message || "Không giải được");
          }
        };
        w.onerror = () => {
          w.terminate();
          state.worker = null;
          // Fallback chạy trực tiếp trên main thread nếu Worker lỗi
          setTimeout(() => {
            try { onDone(window.solveLayoutInBrowser(inp, timeSec)); }
            catch (e) { onError(e.message || String(e)); }
          }, 30);
        };
        w.postMessage({ type: "solve", input: inp, timeSec });
        workerStarted = true;
      } catch (_) {
        workerStarted = false;
      }
    }

    if (!workerStarted) {
      setTimeout(() => {
        try {
          if (typeof window.solveLayoutInBrowser !== "function") {
            throw new Error("Không tải được bộ giải trên trình duyệt.");
          }
          onDone(window.solveLayoutInBrowser(inp, timeSec));
        } catch (e) {
          onError(e.message || String(e));
        }
      }, 30);
    }
  }

  // ---------- nạp dữ liệu (6 lựa chọn: Tự nhập + 5 demo) ----------
  async function loadExamples() {
    const sel = $("example");
    try {
      const list = await (await fetch("examples/index.json")).json();
      state.examples = list;
      const opts = [
        `<option value="custom">✏️ Tự nhập file JSON đề bài (giải trực tiếp)</option>`,
        ...list.map((e, i) => `<option value="${i}">${e.name}</option>`),
      ];
      sel.innerHTML = opts.join("");
      sel.onchange = async () => {
        stopSolver();
        if (sel.value === "custom") {
          updateSolveUi(state.customInput ? null : "Chọn hoặc kéo thả file đề bài .json ở khung trên.");
          if (state.customInput) {
            setData(state.customInput, state.customOutput || { placements: [] }, null, null);
          } else {
            showEmptyCustomPrompt();
          }
          return;
        }
        const e = list[Number(sel.value)];
        if (!e) return;
        updateSolveUi();
        const reqs = [fetch(e.input).then(r => r.json()), fetch(e.output).then(r => r.json())];
        if (e.v0_output) reqs.push(fetch(e.v0_output).then(r => r.ok ? r.json() : null).catch(() => null));
        const [a, b, v0] = await Promise.all(reqs);
        setData(normalizeInput(a), b, e, v0 || null);
      };
      if (list.length) {
        sel.value = "0";
        sel.onchange();
      }
    } catch (err) {
      sel.innerHTML = `<option value="custom">✏️ Tự nhập file JSON đề bài (giải trực tiếp)</option>`;
      sel.value = "custom";
      updateSolveUi("Chọn hoặc kéo thả file đề bài .json để tự giải.");
      showEmptyCustomPrompt();
    }
  }

  function showEmptyCustomPrompt() {
    state.input = null; state.output = null; state.result = null;
    state.meta = null; state.v0Output = null; state.v6Output = null;
    svg.innerHTML = "";
    const v = $("verdict");
    v.className = "verdict wait";
    v.textContent = "Chưa nạp file JSON đề bài";
    ["mN", "mUB", "mWA", "mU", "mGap", "mP"].forEach(id => $(id).textContent = "–");
    $("uBar").style.width = "0%";
    $("compareBox").hidden = true;
    $("errCard").hidden = true;
    $("typeCount").textContent = "";
    $("legend").innerHTML = "";
  }

  function readFile(file) {
    return new Promise((res, rej) => {
      const fr = new FileReader();
      fr.onload = () => { try { res(parseJsonText(fr.result)); } catch (e) { rej(e); } };
      fr.onerror = () => rej(new Error("Không đọc được file."));
      fr.readAsText(file, "utf-8");
    });
  }

  async function handleFiles(files, role = "auto") {
    if (!files || !files.length) return;
    let newInput = null, newOutput = null, newName = null;
    for (const f of files) {
      try {
        const j = await readFile(f);
        if (role === "input" || (role === "auto" && Array.isArray(j.pieces))) {
          newInput = normalizeInput(j);
          newName = f.name;
        } else if (role === "output" || (role === "auto" && Array.isArray(j.placements))) {
          newOutput = j;
        } else {
          alert(`File "${f.name}" không đúng định dạng đề bài (thiếu "pieces") hoặc kết quả (thiếu "placements").`);
        }
      } catch (e) {
        alert(`Không đọc được "${f.name}": ${e.message}`);
      }
    }

    if (newInput) {
      stopSolver();
      state.customInput = newInput;
      state.customName = newName;
      $("example").value = "custom";
      if (newOutput) {
        // Người dùng nạp đồng thời cả input và output => chấm & vẽ ngay
        state.customOutput = newOutput;
        updateSolveUi("Đã nạp cặp input + output có sẵn.");
        setData(newInput, newOutput, null, null);
      } else {
        // Chỉ nạp input => xóa output cũ và TỰ ĐỘNG GIẢI ngay trên trình duyệt!
        state.customOutput = { placements: [] };
        setData(newInput, { placements: [] }, null, null);
        runBrowserSolver(newInput);
      }
    } else if (newOutput) {
      const targetInput = state.input || state.customInput;
      if (!targetInput) {
        alert("Bạn hãy chọn file đề bài (input.json) trước khi nạp output.json.");
        return;
      }
      stopSolver();
      if ($("example").value === "custom") state.customOutput = newOutput;
      updateSolveUi("Đã nạp output.json có sẵn.");
      setData(targetInput, newOutput, null, null);
    }
  }

  $("fileIn").onchange = (e) => { handleFiles(e.target.files, "input"); e.target.value = ""; };
  $("fileOut").onchange = (e) => { handleFiles(e.target.files, "output"); e.target.value = ""; };
  $("btnSolve").onclick = () => { if (state.customInput) runBrowserSolver(state.customInput); };
  $("btnStop").onclick = () => { stopSolver(); updateSolveUi("Đã dừng giải."); };
  $("btnParsePaste").onclick = () => {
    try {
      const j = parseJsonText($("jsonPaste").value);
      if (Array.isArray(j.pieces)) {
        const inp = normalizeInput(j);
        stopSolver();
        state.customInput = inp;
        state.customName = "json_dan_tay.json";
        state.customOutput = { placements: [] };
        $("example").value = "custom";
        $("pasteBox").open = false;
        setData(inp, { placements: [] }, null, null);
        runBrowserSolver(inp);
      } else if (Array.isArray(j.placements)) {
        if (!state.input) { alert("Hãy nạp JSON đề bài (có 'pieces') trước."); return; }
        stopSolver();
        setData(state.input, j, null, null);
      } else {
        alert("JSON dán vào cần có trường 'pieces' (đề bài) hoặc 'placements' (kết quả).");
      }
    } catch (e) {
      alert(`JSON không hợp lệ: ${e.message}`);
    }
  };

  const drop = $("drop");
  ["dragenter", "dragover"].forEach(ev => drop.addEventListener(ev, e => { e.preventDefault(); drop.classList.add("over"); }));
  ["dragleave", "drop"].forEach(ev => drop.addEventListener(ev, e => { e.preventDefault(); drop.classList.remove("over"); }));
  drop.addEventListener("drop", e => handleFiles(e.dataTransfer.files, "auto"));

  function setData(inp, out, meta = null, v0Out = null) {
    const normInp = normalizeInput(inp);
    state.input = normInp; state.output = out; state.v6Output = out; state.v0Output = v0Out; state.viewingV0 = false;
    state.focusSet = null; state.showGap = false; state.meta = meta;
    const zg = $("zoomGap"); if (zg) zg.classList.remove("active-btn");
    const t0 = performance.now();
    state.result = checkLayout(normInp, out);
    state.result.ms = performance.now() - t0;
    state.v6Result = state.result;
    renderMetrics(); renderLegend(); draw(); fit();
  }

  function toggleVersion() {
    if (!state.input || !state.v6Output || !state.v0Output) return;
    state.viewingV0 = !state.viewingV0;
    state.output = state.viewingV0 ? state.v0Output : state.v6Output;
    state.focusSet = null; state.showGap = false;
    const zg = $("zoomGap"); if (zg) zg.classList.remove("active-btn");
    const t0 = performance.now();
    state.result = checkLayout(state.input, state.output);
    state.result.ms = performance.now() - t0;
    renderMetrics(); draw(); fit();
  }

  // ---------- bảng chỉ số ----------
  function renderMetrics() {
    const r = state.result, v = $("verdict");
    v.className = "verdict " + (r.valid ? "ok" : "bad");
    const verTag = state.v0Output ? (state.viewingV0 ? "Bản gốc V0 · " : "Bản V8 · ")
      : (state.meta && state.meta.customSolved ? "Tự giải trên web · " : "");
    v.textContent = r.valid ? `${verTag}Hợp lệ · chấm trong ${fmt(r.ms)} ms` : `${verTag}Không hợp lệ · ${r.errors.length} lỗi`;
    $("mN").textContent = fmt(r.n);
    $("mUB").textContent = fmt(r.ub);
    $("mWA").textContent = fmt(r.WA / 1e6, 4) + " m²";
    $("mU").textContent = fmt(r.utilization * 100, 2) + " %";
    $("mGap").textContent = r.minGap == null ? "–" : fmt(r.minGap, 4) + " mm";
    $("mP").textContent = fmt(r.pieces);
    $("uBar").style.width = (r.utilization * 100).toFixed(2) + "%";
    const cb = $("compareBox");
    const ref6 = state.v6Result || r;
    if (cb && state.meta && state.meta.v0_n != null && ref6.valid) {
      const dn = ref6.n - state.meta.v0_n;
      const du = (ref6.utilization - state.meta.v0_util) * 100;
      const dWA = (ref6.setArea * dn) / 1e6;
      const sign = dn >= 0 ? "+" : "";
      cb.hidden = false;
      cb.classList.toggle("v0-mode", state.viewingV0);
      let html = "";
      if (state.viewingV0) {
        html = `Đang xem <strong>bản gốc V0</strong> (${state.meta.v0_n} bộ · ${fmt(state.meta.v0_util * 100, 1)}%). ` +
          `Bản V8 đạt <strong>${ref6.n} bộ (${sign}${dn} bộ, ${sign}${fmt(du, 2)}% vải)</strong>`;
      } else {
        html = `So với bản gốc V0 (${state.meta.v0_n} bộ · ${fmt(state.meta.v0_util * 100, 1)}%): ` +
          `<strong>${sign}${dn} bộ (${sign}${fmt(du, 2)}% vải${dn > 0 ? `, −${fmt(dWA, 3)} m² phế phẩm` : ""})</strong>`;
      }
      if (state.v0Output) {
        const btnCls = state.viewingV0 ? "btn active-btn compare-toggle" : "btn ghost compare-toggle";
        const btnTxt = state.viewingV0
          ? `Quay lại bố cục V8 (${ref6.n} bộ · ${fmt(ref6.utilization * 100, 1)}%)`
          : `Xem trực tiếp bố cục V0 (${state.meta.v0_n} bộ · ${fmt(state.meta.v0_util * 100, 1)}%)`;
        html += `<button id="toggleVersion" class="${btnCls}" type="button">${btnTxt}</button>`;
      }
      cb.innerHTML = html;
      const tb = $("toggleVersion");
      if (tb) tb.onclick = toggleVersion;
    } else if (cb && state.meta && state.meta.customSolved && ref6.valid) {
      cb.hidden = false;
      cb.classList.remove("v0-mode");
      cb.innerHTML = `Bộ giải nhanh trên trình duyệt đạt <strong>${ref6.n}/${ref6.ub} bộ (${fmt(ref6.utilization * 100, 2)}%)</strong>. ` +
        `Để tối ưu sâu hơn ở mức thi đấu, chạy <code>CHAY_THU.bat</code> (C++ V8) rồi bấm <b>Nạp output sẵn</b>.`;
    } else if (cb) {
      cb.hidden = true;
      cb.classList.remove("v0-mode");
    }
    const ec = $("errCard");
    ec.hidden = r.errors.length === 0;
    $("errors").innerHTML = r.errors.slice(0, 100).map(e => `<li>${e.replace(/</g, "&lt;")}</li>`).join("");
  }
  function renderLegend() {
    const inp = state.input;
    $("typeCount").textContent = `(${inp.pieces.length} loại, ${inp.pieces.reduce((s, p) => s + p.quantity, 0)} mảnh/bộ)`;
    $("legend").innerHTML = inp.pieces.map((p, i) =>
      `<li><span class="sw" style="background:${hue(i)}"></span>${p.id}<span class="q">× ${p.quantity}</span></li>`).join("");
  }

  // ---------- vẽ ----------
  function draw() {
    const { input: inp, output: out, result: r } = state;
    if (!inp) return;
    svg.innerHTML = "";
    const g = document.createElementNS(NS, "g");
    g.setAttribute("id", "world");
    const fab = document.createElementNS(NS, "rect");
    Object.entries({ x: 0, y: 0, width: inp.L, height: inp.W, fill: "#efe8da", stroke: "#8a8270" }).forEach(([k, v]) => fab.setAttribute(k, v));
    fab.setAttribute("vector-effect", "non-scaling-stroke");
    g.appendChild(fab);
    const idx = {}; inp.pieces.forEach((p, i) => idx[p.id] = i);
    const rad = {}; inp.pieces.forEach(p => rad[p.id] = p.radius);
    (out.placements || []).forEach((q, k) => {
      let el;
      if (q.center) {
        el = document.createElementNS(NS, "circle");
        el.setAttribute("cx", q.center[0]); el.setAttribute("cy", q.center[1]); el.setAttribute("r", rad[q.piece_id] || 1);
      } else if (q.vertices) {
        el = document.createElementNS(NS, "polygon");
        el.setAttribute("points", q.vertices.map(p => p[0] + "," + p[1]).join(" "));
      } else return;
      const c = state.colorBy === "type" ? hue(idx[q.piece_id] || 0) : hue((q.set_id || 0) * 3 + 1);
      el.setAttribute("fill", c);
      const isGapPair = state.showGap && r.minGapPair && (k === r.minGapPair.idxA || k === r.minGapPair.idxB);
      const dimByFocus = state.focusSet != null && q.set_id !== state.focusSet;
      const dimByGap = state.showGap && r.minGapPair && !isGapPair;
      el.setAttribute("class", "piece" + (r.bad.has(k) ? " bad" : "") + (isGapPair ? " gap-hi" : "") + ((dimByFocus || dimByGap) ? " dim" : ""));
      el.dataset.k = k;
      g.appendChild(el);
    });
    if (state.showGap && r.minGapPair && r.minGapPair.p1 && r.minGapPair.p2) {
      const { p1, p2 } = r.minGapPair;
      const ln = document.createElementNS(NS, "line");
      ln.setAttribute("x1", p1[0]); ln.setAttribute("y1", p1[1]);
      ln.setAttribute("x2", p2[0]); ln.setAttribute("y2", p2[1]);
      ln.setAttribute("class", "gap-line");
      g.appendChild(ln);
      for (const pt of [p1, p2]) {
        const dot = document.createElementNS(NS, "circle");
        dot.setAttribute("cx", pt[0]); dot.setAttribute("cy", pt[1]);
        dot.setAttribute("r", 1.2); dot.setAttribute("class", "gap-dot");
        g.appendChild(dot);
      }
    }
    svg.appendChild(g);
    applyView();
  }

  function zoomToMinGap() {
    if (!state.result || !state.result.minGapPair || !state.result.minGapPair.p1) return;
    state.showGap = !state.showGap;
    $("zoomGap").classList.toggle("active-btn", state.showGap);
    if (!state.showGap) { draw(); fit(); return; }
    state.focusSet = null;
    draw();
    const { p1, p2 } = state.result.minGapPair;
    const mx = 0.5 * (p1[0] + p2[0]), my = 0.5 * (p1[1] + p2[1]);
    const W = wrap.clientWidth, H = wrap.clientHeight;
    const span = Math.max(45, Math.hypot(p2[0] - p1[0], p2[1] - p1[1]) * 18);
    const s = Math.min(W / span, H / span);
    state.view = { s, tx: W / 2 - s * mx, ty: H / 2 + s * my };
    applyView();
  }

  function exportCurrentJson() {
    if (!state.output) return;
    const base = (state.customName ? state.customName.replace(/\.json$/i, "") : "vainest") +
      `_n${state.result ? state.result.n : 0}_out.json`;
    const blob = new Blob([JSON.stringify(state.output, null, 2)], { type: "application/json;charset=utf-8" });
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = base;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1500);
  }

  function exportCurrentSvg() {
    if (!state.input || !state.output) return;
    const inp = state.input, W = inp.W, L = inp.L;
    const clone = svg.cloneNode(true);
    clone.setAttribute("viewBox", `-20 -20 ${L + 40} ${W + 40}`);
    clone.setAttribute("width", "1200");
    clone.setAttribute("height", String(Math.round(1200 * (W + 40) / (L + 40))));
    const w = clone.querySelector("#world");
    if (w) w.setAttribute("transform", `translate(0,${W}) scale(1,-1)`);
    const style = document.createElementNS(NS, "style");
    style.textContent = ".piece{stroke:rgba(20,22,40,.55);stroke-width:1.2}.piece.dim{opacity:.18}.gap-line{stroke:#d62828;stroke-width:2.5}";
    clone.insertBefore(style, clone.firstChild);
    const blob = new Blob([new XMLSerializer().serializeToString(clone)], { type: "image/svg+xml;charset=utf-8" });
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = `vainest_${state.viewingV0 ? "v0" : "v8"}_n${state.result ? state.result.n : 0}.svg`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1500);
  }

  // Hệ toạ độ đề: y hướng lên. SVG: y hướng xuống => lật trục y.
  function fit() {
    if (!state.input) return;
    const W = wrap.clientWidth, H = wrap.clientHeight, pad = 16;
    const s = Math.min((W - 2 * pad) / state.input.L, (H - 2 * pad) / state.input.W);
    state.view = { s, tx: (W - s * state.input.L) / 2, ty: (H + s * state.input.W) / 2 };
    applyView();
  }
  function applyView() {
    const w = $("world"); if (!w || !state.view) return;
    const { s, tx, ty } = state.view;
    w.setAttribute("transform", `translate(${tx},${ty}) scale(${s},${-s})`);
  }
  $("fit").onclick = () => { state.showGap = false; $("zoomGap").classList.remove("active-btn"); draw(); fit(); };
  $("zoomGap").onclick = zoomToMinGap;
  $("exportJson").onclick = exportCurrentJson;
  $("exportSvg").onclick = exportCurrentSvg;
  window.addEventListener("resize", fit);

  wrap.addEventListener("wheel", (e) => {
    e.preventDefault();
    if (!state.view) return;
    const rect = wrap.getBoundingClientRect(), mx = e.clientX - rect.left, my = e.clientY - rect.top;
    const f = Math.exp(-e.deltaY * 0.0015), v = state.view;
    v.tx = mx - (mx - v.tx) * f; v.ty = my - (my - v.ty) * f; v.s *= f;
    applyView();
  }, { passive: false });
  let drag = null;
  wrap.addEventListener("mousedown", (e) => { drag = { x: e.clientX, y: e.clientY, moved: false }; wrap.classList.add("drag"); });
  window.addEventListener("mouseup", () => { wrap.classList.remove("drag"); setTimeout(() => drag = null, 0); });
  window.addEventListener("mousemove", (e) => {
    if (drag && state.view) {
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 2) drag.moved = true;
      state.view.tx += dx; state.view.ty += dy; drag.x = e.clientX; drag.y = e.clientY;
      applyView();
    }
  });
  svg.addEventListener("mousemove", (e) => {
    const t = e.target;
    if (!t.dataset || t.dataset.k === undefined || !state.output) { tip.hidden = true; return; }
    const q = state.output.placements[+t.dataset.k];
    const rect = wrap.getBoundingClientRect();
    tip.hidden = false;
    tip.style.left = (e.clientX - rect.left + 12) + "px";
    tip.style.top = (e.clientY - rect.top + 12) + "px";
    tip.textContent = `${q.piece_id} · bộ ${q.set_id}${state.result.bad.has(+t.dataset.k) ? " · VI PHẠM" : ""}`;
  });
  svg.addEventListener("mouseleave", () => tip.hidden = true);
  svg.addEventListener("click", (e) => {
    if (drag && drag.moved) return;
    const t = e.target;
    if (t.dataset && t.dataset.k !== undefined && state.output) {
      const sid = state.output.placements[+t.dataset.k].set_id;
      state.focusSet = state.focusSet === sid ? null : sid;
    } else state.focusSet = null;
    draw();
  });

  document.querySelectorAll(".segbtn").forEach(b => b.onclick = () => {
    document.querySelectorAll(".segbtn").forEach(x => x.classList.toggle("active", x === b));
    state.colorBy = b.dataset.color; if (state.input) draw();
  });
  document.querySelectorAll(".tab").forEach(b => b.onclick = () => {
    document.querySelectorAll(".tab").forEach(x => x.classList.toggle("active", x === b));
    $("view-layout").hidden = b.dataset.view !== "layout";
    $("view-howto").hidden = b.dataset.view !== "howto";
    if (b.dataset.view === "layout") fit();
  });

  loadExamples();
})();
