// Same equations as cartpend/model.py, integrated with RK4. Runs in the browser and in Node.
(function (root) {
  const SWING_CAP = 0.26; // the controller ignores swing beyond about 15 degrees
  const GAINS = {
    original: { Kp: 180, Ki: 40, Kd: 120, Kth: 0 },
    fast: { Kp: 98, Ki: 35, Kd: 58, Kth: 0 },
    gentle: { Kp: 6.5, Ki: 11.7, Kd: 21.4, Kth: 0 },
    damped: { Kp: 200, Ki: 40, Kd: 120, Kth: 100 },
  };
  const PLANT = { M: 5, m: 1, k: 10, l: 0.5, mu: 0.7, g: 9.81, Kt: 0.5 };

  function derivatives(z, G, target, p) {
    const [x, xd, th, thd, ei] = z;
    const c = Math.cos(th),
      s = Math.sin(th);
    const u = G.Kp * (target - x) + G.Ki * ei - G.Kd * xd + G.Kth * Math.max(-SWING_CAP, Math.min(SWING_CAP, s));
    const F = p.Kt * u;
    const a11 = p.M + p.m,
      a12 = 0.5 * p.m * p.l * c,
      a22 = (p.m * p.l * p.l) / 3;
    const b1 = 0.5 * p.m * p.l * thd * thd * s - p.mu * xd - p.k * x + F;
    const b2 = -0.5 * p.m * p.g * p.l * s;
    const det = a11 * a22 - a12 * a12;
    return [xd, (a22 * b1 - a12 * b2) / det, thd, (a11 * b2 - a12 * b1) / det, target - x];
  }

  function step(z, G, target, p, dt) {
    const add = (a, b, h) => a.map((v, i) => v + h * b[i]);
    const k1 = derivatives(z, G, target, p);
    const k2 = derivatives(add(z, k1, dt / 2), G, target, p);
    const k3 = derivatives(add(z, k2, dt / 2), G, target, p);
    const k4 = derivatives(add(z, k3, dt), G, target, p);
    return z.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  }

  const api = { PLANT, GAINS, step };
  if (typeof module !== "undefined") module.exports = api;
  else root.Physics = api;
})(this);
