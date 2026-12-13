/* Tendra study hub: shared helpers.
   - T.MODULES: the course list (used by the top bar, the hub and prev/next links)
   - progress in localStorage (key "tendra-study-v1"), safe if storage is missing
   - T.plot(): small canvas line plotter that reads colours from CSS variables
   - T.sim(): binds range inputs inside a .sim to a draw function
   - quizzes: <div class="quiz" data-a="1"> with .opts buttons and a .fb paragraph */
(function () {
  const T = (window.T = {});
  T.MODULES = [
    { id: "m01", t: "Force, torque and friction", s: "Physics", min: 60 },
    { id: "m02", t: "The human hand", s: "Benchmark", min: 45 },
    { id: "m03", t: "Actuators", s: "Motors", min: 70 },
    { id: "m04", t: "Tendons and transmissions", s: "Tendons", min: 60 },
    { id: "m05", t: "Finger kinematics and statics", s: "Kinematics", min: 60 },
    { id: "m06", t: "Feedback control and PID", s: "PID", min: 75 },
    { id: "m07", t: "Smooth motion", s: "Smoothness", min: 60 },
    { id: "m08", t: "Force, impedance and admittance", s: "Force", min: 60 },
    { id: "m09", t: "Sensors and signals", s: "Sensing", min: 55 },
    { id: "m10", t: "Precision and calibration", s: "Precision", min: 50 },
    { id: "m11", t: "Grasping and touch", s: "Grasping", min: 55 },
    { id: "m12", t: "The frontier and your capstone", s: "Frontier", min: 60 },
  ];
  const KEY = "tendra-study-v1";
  T.load = () => {
    try { return JSON.parse(localStorage.getItem(KEY)) || {}; } catch (e) { return {}; }
  };
  T.save = (s) => { try { localStorage.setItem(KEY, JSON.stringify(s)); } catch (e) {} };

  const here = (location.pathname.split("/").pop() || "index.html").replace(".html", "");

  function topbar() {
    const st = T.load();
    const nav = document.createElement("nav");
    nav.className = "top";
    nav.setAttribute("aria-label", "Course modules");
    nav.innerHTML =
      '<div class="in"><a class="brand" href="index.html">Tendra study</a><div class="mods">' +
      T.MODULES.map((m, i) =>
        `<a href="${m.id}.html" class="${m.id === here ? "on" : ""} ${st[m.id] ? "done" : ""}" title="${m.t}">${i + 1} ${m.s}</a>`
      ).join("") +
      "</div></div>";
    document.body.prepend(nav);
    const on = nav.querySelector(".on");
    if (on) on.scrollIntoView({ block: "nearest", inline: "center" });
  }

  function donebar() {
    const el = document.getElementById("donebar");
    if (!el) return;
    const i = T.MODULES.findIndex((m) => m.id === here);
    const prev = T.MODULES[i - 1], next = T.MODULES[i + 1];
    const st = T.load();
    el.className = "donebar";
    el.innerHTML =
      `<label><input type="checkbox" id="done-${here}" ${st[here] ? "checked" : ""}> I have finished this module</label>` +
      '<div class="pn">' +
      (prev ? `<a class="btn" href="${prev.id}.html">← ${i}. ${prev.s}</a>` : '<a class="btn" href="index.html">← Hub</a>') +
      (next ? `<a class="btn primary" style="color:#fff;background:var(--blue);border-color:var(--blue)" href="${next.id}.html">${i + 2}. ${next.s} →</a>` : '<a class="btn" href="index.html">Back to the hub</a>') +
      "</div>";
    el.querySelector("input").addEventListener("change", (e) => {
      const s = T.load(); s[here] = e.target.checked ? Date.now() : 0; T.save(s);
      const a = document.querySelector(`.mods a[href="${here}.html"]`);
      if (a) a.classList.toggle("done", e.target.checked);
    });
  }

  function quizzes() {
    document.querySelectorAll(".quiz").forEach((q) => {
      const right = +q.dataset.a;
      const fb = q.querySelector(".fb");
      const why = fb ? fb.innerHTML : "";
      if (fb) fb.innerHTML = "";
      q.querySelectorAll(".opts button").forEach((b, i) => {
        b.addEventListener("click", () => {
          q.querySelectorAll(".opts button").forEach((x) => x.classList.remove("right", "wrong"));
          b.classList.add(i === right ? "right" : "wrong");
          if (fb) fb.innerHTML = (i === right ? "<b>Correct.</b> " : "<b>Not quite.</b> ") + why;
        });
      });
    });
  }

  /* colour from a CSS variable, resolved for canvas */
  T.col = (name) => {
    const p = document.createElement("span");
    p.style.color = `var(${name})`;
    document.body.appendChild(p);
    const c = getComputedStyle(p).color;
    p.remove();
    return c;
  };

  /* ---- canvas plotting ----
     T.plot(canvas, {series:[{d:[[x,y],...], c:"--c1", w:2, dash:[4,4], label}],
       x:[min,max], y:[min,max], xl:"time (s)", yl:"angle (°)", hl:[{y, c, label}], vl:[{x,c,label}], pts:[{x,y,c,r}]}) */
  T.plot = (cv, o) => {
    const dpr = window.devicePixelRatio || 1;
    const W = cv.clientWidth, H = cv.clientHeight;
    if (!W || !H) return;
    cv.width = W * dpr; cv.height = H * dpr;
    const g = cv.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    const ink = T.col("--ink2"), rule = T.col("--rule");
    const m = { l: 52, r: 14, t: 14, b: 38 };
    let [x0, x1] = o.x || auto(o.series, 0);
    let [y0, y1] = o.y || auto(o.series, 1, true);
    if (y1 === y0) { y1 += 1; y0 -= 1; }
    const X = (x) => m.l + ((x - x0) / (x1 - x0)) * (W - m.l - m.r);
    const Y = (y) => H - m.b - ((y - y0) / (y1 - y0)) * (H - m.t - m.b);
    g.font = "12px Inter,system-ui,sans-serif";
    g.strokeStyle = rule; g.fillStyle = ink; g.lineWidth = 1;
    const nt = W < 420 ? 3 : 5;
    ticks(y0, y1, nt).forEach((v) => {
      g.beginPath(); g.moveTo(m.l, Y(v)); g.lineTo(W - m.r, Y(v)); g.stroke();
      g.textAlign = "right"; g.textBaseline = "middle"; g.fillText(fmt(v), m.l - 6, Y(v));
    });
    ticks(x0, x1, nt).forEach((v) => {
      g.textAlign = "center"; g.textBaseline = "top"; g.fillText(fmt(v), X(v), H - m.b + 6);
    });
    if (o.xl) { g.textAlign = "right"; g.textBaseline = "bottom"; g.fillText(o.xl, W - m.r, H - 2); }
    if (o.yl) { g.save(); g.translate(12, m.t); g.rotate(-Math.PI / 2); g.textAlign = "right"; g.textBaseline = "top"; g.fillText(o.yl, 0, -8); g.restore(); }
    g.save(); g.beginPath(); g.rect(m.l, m.t, W - m.l - m.r, H - m.t - m.b); g.clip();
    (o.hl || []).forEach((h) => {
      g.strokeStyle = T.col(h.c || "--c2"); g.setLineDash([5, 4]); g.beginPath(); g.moveTo(m.l, Y(h.y)); g.lineTo(W - m.r, Y(h.y)); g.stroke(); g.setLineDash([]);
      if (h.label) { g.fillStyle = T.col(h.c || "--c2"); g.textAlign = "left"; g.textBaseline = "bottom"; g.fillText(h.label, m.l + 6, Y(h.y) - 3); }
    });
    (o.vl || []).forEach((h) => {
      g.strokeStyle = T.col(h.c || "--c2"); g.setLineDash([5, 4]); g.beginPath(); g.moveTo(X(h.x), m.t); g.lineTo(X(h.x), H - m.b); g.stroke(); g.setLineDash([]);
      if (h.label) { g.fillStyle = T.col(h.c || "--c2"); g.textAlign = "left"; g.textBaseline = "top"; g.fillText(h.label, X(h.x) + 4, m.t + 2); }
    });
    o.series.forEach((s) => {
      if (!s.d.length) return;
      g.strokeStyle = T.col(s.c || "--c1"); g.lineWidth = s.w || 2; g.setLineDash(s.dash || []);
      g.beginPath();
      s.d.forEach(([x, y], i) => (i ? g.lineTo(X(x), Y(y)) : g.moveTo(X(x), Y(y))));
      g.stroke(); g.setLineDash([]);
    });
    (o.pts || []).forEach((p) => { g.fillStyle = T.col(p.c || "--c1"); g.beginPath(); g.arc(X(p.x), Y(p.y), p.r || 4, 0, 7); g.fill(); });
    g.restore();
    return { X, Y };
  };
  function auto(ser, k, pad) {
    let a = Infinity, b = -Infinity;
    ser.forEach((s) => s.d.forEach((p) => { a = Math.min(a, p[k]); b = Math.max(b, p[k]); }));
    if (!isFinite(a)) return [0, 1];
    if (pad) { const d = (b - a) * 0.08 || 1; return [a - d, b + d]; }
    return [a, b];
  }
  function ticks(a, b, n) {
    const span = b - a, raw = span / n, mag = 10 ** Math.floor(Math.log10(raw));
    const step = [1, 2, 2.5, 5, 10].map((k) => k * mag).find((k) => span / k <= n) || mag * 10;
    const out = [];
    for (let v = Math.ceil(a / step) * step; v <= b + 1e-9; v += step) out.push(+v.toFixed(10));
    return out;
  }
  function fmt(v) {
    const a = Math.abs(v);
    if (a >= 1000) return (v / 1000).toFixed(a >= 10000 ? 0 : 1) + "k";
    if (a >= 10 || v === 0) return String(+v.toFixed(1));
    return String(+v.toPrecision(2));
  }
  T.fmt = fmt;

  /* ---- simulator binding ----
     T.sim(root, draw): every input[data-k] inside root becomes a key in the values object.
     A <b data-o="key"> inside the label shows the value (with data-u unit). Redraws on input and resize. */
  T.sim = (root, draw) => {
    if (typeof root === "string") root = document.getElementById(root);
    const v = {};
    const read = () => {
      root.querySelectorAll("input[data-k]").forEach((i) => {
        v[i.dataset.k] = i.type === "checkbox" ? i.checked : +i.value;
        const o = root.querySelector(`[data-o="${i.dataset.k}"]`);
        if (o) o.textContent = (i.dataset.f ? (+i.value).toFixed(+i.dataset.f) : i.value) + (i.dataset.u || "");
      });
    };
    const run = () => { read(); try { draw(v, root); } catch (e) { console.error(e); } };
    root.addEventListener("input", run);
    root.addEventListener("change", run);
    const ro = new ResizeObserver(() => run());
    root.querySelectorAll(".fig").forEach((f) => ro.observe(f));
    root.run = run;
    run();
    return v;
  };
  T.legend = (el, items) => {
    el.innerHTML = items.map((i) => `<span><i style="background:var(${i.c})"></i>${i.t}</span>`).join("");
  };
  T.out = (root, k, txt) => { const e = root.querySelector(`[data-r="${k}"]`); if (e) e.textContent = txt; };
  T.clamp = (x, a, b) => Math.max(a, Math.min(b, x));
  T.deg = (r) => (r * 180) / Math.PI;
  T.rad = (d) => (d * Math.PI) / 180;

  document.addEventListener("DOMContentLoaded", () => {
    if (!document.body.dataset.nonav) topbar();
    donebar();
    quizzes();
  });
})();
