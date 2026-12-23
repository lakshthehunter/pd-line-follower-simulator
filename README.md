# PD Line-Follower Robot Simulator

An interactive, zero-dependency 2D browser simulator for tuning **PD**, **PID**, and **Bang-Bang** controllers on a differential-drive line-follower robot—built using **HTML5 Canvas & vanilla ES6 JavaScript**.

Inspired by my robotics competition experience in the **World STEM and Robotics Olympiad (WSRO 2024 — Regional Qualifier for Nationals, Ahmedabad)** and **Quintessence 3.0**.

> **Live Demo:** [https://lakshthehunter.github.io/pd-line-follower-simulator/](https://lakshthehunter.github.io/pd-line-follower-simulator/)

---

## Features

- **Real IR Reflectance Sensor Array:** Switch between **3, 5, or 7 sensors** with Gaussian tape-edge response and optional sensor noise. Computes normalized line error via weighted centroid—just like real QTR / TCRT5000 arrays.
- **Controller Modes:**
  - **PD (Default):** `u(t) = Kp · e(t) + Kd · de/dt` with a low-pass filtered derivative term to suppress sensor noise spikes.
  - **PID:** Adds integral control `Ki · ∫e(t)dt` with anti-windup clamping.
  - **Bang-Bang:** Classic threshold steering baseline for side-by-side comparison.
- **4 Closed-Loop Spline Tracks:**
  - `S-Curve` — mixed sweeping transitions
  - `Oval` — baseline speed tuning
  - `Hairpin` — tight high-curvature switchbacks
  - `Broken Line` — deliberate tape gaps testing coast/recovery behavior
- **Live Telemetry & Oscilloscope:**
  - Real-time `e(t)` cross-track error and steering output `u(t)` plot
  - P / D / I term bar meters
  - Color-coded error trail on the track (green = locked on, amber = drifting, red = high error)
  - `RMSE Error`, `Max |Error|`, `Oscillations`, `Last Lap`, and `Best Lap` tracking
- **One-Click Tuning Presets:** Compare **Tuned PD**, **Oscillating (Low Kd)**, and **Overdamped (High Kd)** instantly.

---

## Control Math

1. **Weighted-Centroid Line Error:**

   $$e = \frac{\sum_{i=1}^{N} w_i \cdot r_i}{\sum_{i=1}^{N} r_i}, \qquad w_i \in [-1, +1]$$

   where $r_i \in [0, 1]$ is each IR sensor's reflectance reading and $w_i$ is its normalized lateral position across the bar.

2. **PD Steering Law:**

   $$u(t) = K_p \cdot e(t) + K_d \cdot \frac{de(t)}{dt}$$

3. **Differential-Drive Kinematics:**

   $$v_L = v_{\text{base}} + u, \qquad v_R = v_{\text{base}} - u, \qquad \omega = \frac{v_L - v_R}{L}$$

   (In canvas coordinates where $+y$ points downward, $v_L > v_R$ turns the robot clockwise toward the right-hand side of the track.)

---

## Run Locally

No build step or package manager required—just open `index.html` in any modern browser:

```bash
git clone https://github.com/lakshthehunter/pd-line-follower-simulator.git
cd pd-line-follower-simulator
open index.html   # macOS (or double-click index.html on Windows/Linux)
```

### Keyboard Shortcuts
- **`Space`** — Play / Pause simulation
- **`R`** — Reset robot to start/finish gate

---

## Suggested Experiments

1. **Why Kd matters:** Click **Oscillating (Low Kd)** on the `S-Curve` track and watch the yellow steering curve ring out of phase with the cyan error line. Slowly raise `Kd` until the oscillations flatten.
2. **Noise vs. Derivative Kick:** Raise **IR Sensor Noise** to `0.15` while `Kd` is high—notice how high derivative gain amplifies noise.
3. **Broken-Line Recovery:** Switch to the `Broken Line` track and compare how the robot coasts cleanly across tape gaps vs. losing track in `Bang-Bang` mode.
4. **3 vs. 7 Sensors:** Compare tracking smoothness at high speed (`240+ px/s`) using 3 sensors versus 7 sensors.

---

## Deploy Free on GitHub Pages

1. Create a new public repo on GitHub named `pd-line-follower-simulator`.
2. Push this folder to `main`.
3. Go to **Settings → Pages → Build and deployment**, set **Source** to `Deploy from a branch`, choose `main` / `/ (root)`, and click **Save**.
4. Your live URL will appear at `https://lakshthehunter.github.io/pd-line-follower-simulator/` in ~1 minute.

---

## License

MIT License — see [LICENSE](LICENSE).
