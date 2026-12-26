// The force model of ../wrench.py, so the page can answer while you press. Checked against it by test_model.py.
// mm, N, tesla. Finger frame: x = thumb side, -y = pad, +z = tip.
const TipModel = (() => {
  const M = TIP.model, C = M.centre, G = M.grid, GRIP = 0.8; // GRIP: ASSUMED friction of the skin
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const add = (a, b, k = 1) => a.map((v, i) => v + k * b[i]);
  // place on the pad (u across, s along the curved surface) -> point on the skin and its outward normal
  function surface(u, s) {
    const a = Math.max(0, (s - G.arcZ) / G.arcR), d = G.depth;
    const z = a ? G.arcZ + G.arcR * Math.sin(a) : s, y = G.padY + G.arcR * (1 - Math.cos(a));
    return { p: [u, y - d * Math.cos(a), z + d * Math.sin(a)], n: [0, -Math.cos(a), Math.sin(a)] };
  }
  // point on the skin -> place on the pad
  function place(p) {
    const a = Math.atan2(p[2] - G.arcZ, G.padY + G.arcR - p[1]), s = p[2] <= G.arcZ ? p[2] : G.arcZ + G.arcR * a;
    return clamp(p[0], s);
  }
  const clamp = (u, s) => [Math.max(-4, Math.min(4, u)), Math.max(G.z0 + 0.5, Math.min(G.z0 + G.rows * G.pz - 0.5, s))];
  // movement of a shell point for shell movement q = [shift, turn]
  const moved = (q, p) => add(q.slice(0, 3), cross(q.slice(3), add(p, C, -1)));
  function field(q) {
    const [a, b, c] = q.slice(3), out = [];
    // in the shell's frame the magnets move: (m - C - shift) (1 + skew(turn)) + C, row vector times matrix
    const src = M.src.map(([x, y, z, w]) => {
      const X = x - C[0] - q[0], Y = y - C[1] - q[1], Z = z - C[2] - q[2];
      return [X + Y * c - Z * b + C[0], -X * c + Y + Z * a + C[1], X * b - Y * a + Z + C[2], w];
    });
    for (const o of M.obs) {
      const B = [0, 0, 0];
      for (const [x, y, z, w] of src) {
        const d = [o[0] - x, o[1] - y, o[2] - z], k = w / Math.hypot(...d) ** 3;
        for (let i = 0; i < 3; i++) B[i] += k * d[i];
      }
      out.push(B);
    }
    return out;
  }
  const REST = field([0, 0, 0, 0, 0, 0]);
  // press straight in and pull sideways (N) at (u, s)
  function touch(u, s, press, side) {
    const { p, n } = surface(u, s), slipping = Math.abs(side) > GRIP * press + 1e-9 && press > 0;
    const sideways = Math.sign(side) * Math.min(Math.abs(side), GRIP * press);
    const f = add([sideways, 0, 0], n, -press), w = [...f, ...cross(add(p, C, -1), f)];
    const q = M.ki.map(r => r.reduce((t, k, i) => t + k * w[i], 0));
    const travel = Math.max(...M.corners.map(c => Math.max(...moved(q, c).map(Math.abs))));
    const B = field(q), dB = B.map((b, i) => b.map((v, k) => (v - REST[i][k]) * 1e3));
    // how the pressure spreads: a soft ball of 8 mm, ESTIMATE (the force above is the model, this is only a picture)
    const r = 0.9 + 0.75 * Math.cbrt(press / 5), cells = [];
    for (let j = 0; j < G.rows; j++) for (let i = 0; i < G.cols; i++) {
      const x = (i - (G.cols - 1) / 2) * G.px - u, y = G.z0 + (j + 0.5) * G.pz - s;
      cells.push((press * 1000) / (2 * Math.PI * r * r) * Math.exp(-(x * x + y * y) / 2 / r / r));
    }
    return { p, n, f, q, travel, stop: travel > M.stop, dB, cells, slipping, sideways, press };
  }
  return { touch, surface, place, clamp, moved, field, GRIP };
})();
if (typeof module !== 'undefined') module.exports = TipModel;
