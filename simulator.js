/**
 * PD / PID Line-Follower Robot Simulator
 * Author: Laksh Katara
 *
 * Models a differential-drive robot with an array of IR reflectance sensors
 * tracking closed-loop spline tracks using a weighted-centroid line estimator
 * and discrete PD / PID / Bang-Bang control.
 */

(() => {
  'use strict';

  // ---- Geometry & Simulation Constants ----
  const WORLD_W = 900;
  const WORLD_H = 560;
  const LINE_WIDTH = 16;          // Track black-tape width (px)
  const FIXED_DT = 1 / 120;       // Fixed physics step (120 Hz) for stable tuning
  const SENSOR_OFFSET = 18;       // IR bar distance ahead of wheel axle (px)
  const SENSOR_SPAN = 42;         // Outer-to-outer sensor span width (px)
  const WHEEL_BASE = 30;          // Distance between left/right wheels (px)
  const MAX_MOTOR_SPEED = 360;    // Motor saturation clamp (px/s)
  const MAX_TRAIL_POINTS = 520;
  const PLOT_HISTORY = 220;

  // ---- Closed Catmull-Rom Spline Track Builder ----
  function catmullRom(p0, p1, p2, p3, t) {
    const t2 = t * t;
    const t3 = t2 * t;
    return {
      x: 0.5 * (
        (2 * p1.x) +
        (-p0.x + p2.x) * t +
        (2 * p0.x - 5 * p1.x + 4 * p2.x - p3.x) * t2 +
        (-p0.x + 3 * p1.x - 3 * p2.x + p3.x) * t3
      ),
      y: 0.5 * (
        (2 * p1.y) +
        (-p0.y + p2.y) * t +
        (2 * p0.y - 5 * p1.y + 4 * p2.y - p3.y) * t2 +
        (-p0.y + 3 * p1.y - 3 * p2.y + p3.y) * t3
      ),
    };
  }

  function buildTrack(controlPoints, samplesPerSeg = 40, gapRanges = []) {
    const n = controlPoints.length;
    const pts = [];
    for (let i = 0; i < n; i++) {
      const p0 = controlPoints[(i - 1 + n) % n];
      const p1 = controlPoints[i];
      const p2 = controlPoints[(i + 1) % n];
      const p3 = controlPoints[(i + 2) % n];
      for (let s = 0; s < samplesPerSeg; s++) {
        const t = s / samplesPerSeg;
        const p = catmullRom(p0, p1, p2, p3, t);
        pts.push(p);
      }
    }

    // Compute cumulative arc length and mark optional line gaps
    let arc = 0;
    const total = pts.length;
    const cumLen = new Array(total);
    cumLen[0] = 0;
    for (let i = 1; i < total; i++) {
      arc += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
      cumLen[i] = arc;
    }
    const closingLen = Math.hypot(pts[0].x - pts[total - 1].x, pts[0].y - pts[total - 1].y);
    const totalLength = arc + closingLen;

    const isGap = pts.map((_, idx) => {
      const frac = cumLen[idx] / totalLength;
      return gapRanges.some(([a, b]) => frac >= a && frac <= b);
    });

    // Build spatial grid buckets for fast nearest-point queries
    const cellSize = 40;
    const cols = Math.ceil(WORLD_W / cellSize);
    const rows = Math.ceil(WORLD_H / cellSize);
    const grid = Array.from({ length: cols * rows }, () => []);
    for (let i = 0; i < total; i++) {
      const cx = Math.max(0, Math.min(cols - 1, Math.floor(pts[i].x / cellSize)));
      const cy = Math.max(0, Math.min(rows - 1, Math.floor(pts[i].y / cellSize)));
      grid[cy * cols + cx].push(i);
    }

    // Tangent angle at start index 0
    const next = pts[1];
    const startAngle = Math.atan2(next.y - pts[0].y, next.x - pts[0].x);

    return {
      pts,
      cumLen,
      totalLength,
      isGap,
      grid,
      cellSize,
      cols,
      rows,
      start: { x: pts[0].x, y: pts[0].y, angle: startAngle },
      gapRanges,
    };
  }

  const TRACK_DEFS = {
    scurve: {
      points: [
        { x: 185, y: 430 },
        { x: 460, y: 455 },
        { x: 720, y: 430 },
        { x: 800, y: 310 },
        { x: 690, y: 205 },
        { x: 545, y: 270 },
        { x: 420, y: 120 },
        { x: 220, y: 115 },
        { x: 110, y: 225 },
        { x: 220, y: 315 },
      ],
      gaps: [],
    },
    oval: {
      points: [
        { x: 250, y: 440 },
        { x: 650, y: 440 },
        { x: 790, y: 280 },
        { x: 650, y: 120 },
        { x: 250, y: 120 },
        { x: 110, y: 280 },
      ],
      gaps: [],
    },
    hairpin: {
      points: [
        { x: 165, y: 465 },
        { x: 710, y: 465 },
        { x: 805, y: 390 },
        { x: 705, y: 325 },
        { x: 430, y: 330 },
        { x: 350, y: 235 },
        { x: 475, y: 185 },
        { x: 735, y: 175 },
        { x: 795, y: 105 },
        { x: 560, y: 78 },
        { x: 205, y: 100 },
        { x: 105, y: 240 },
        { x: 185, y: 355 },
      ],
      gaps: [],
    },
    gap: {
      points: [
        { x: 195, y: 435 },
        { x: 495, y: 455 },
        { x: 735, y: 410 },
        { x: 785, y: 265 },
        { x: 640, y: 130 },
        { x: 365, y: 125 },
        { x: 175, y: 180 },
        { x: 120, y: 320 },
      ],
      gaps: [
        [0.18, 0.215],
        [0.64, 0.675],
      ],
    },
  };

  function distanceToTrack(track, x, y, ignoreGaps = false) {
    const { pts, isGap, grid, cellSize, cols, rows } = track;
    const cx = Math.floor(x / cellSize);
    const cy = Math.floor(y / cellSize);
    let minDistSq = Infinity;
    let bestIdx = -1;

    // Search 3x3 neighborhood first
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
        const bucket = grid[ny * cols + nx];
        for (let k = 0; k < bucket.length; k++) {
          const idx = bucket[k];
          if (!ignoreGaps && isGap[idx]) continue;
          const ddx = x - pts[idx].x;
          const ddy = y - pts[idx].y;
          const dSq = ddx * ddx + ddy * ddy;
          if (dSq < minDistSq) {
            minDistSq = dSq;
            bestIdx = idx;
          }
        }
      }
    }

    // Fallback full scan if far from track
    if (bestIdx === -1) {
      for (let i = 0; i < pts.length; i++) {
        if (!ignoreGaps && isGap[i]) continue;
        const ddx = x - pts[i].x;
        const ddy = y - pts[i].y;
        const dSq = ddx * ddx + ddy * ddy;
        if (dSq < minDistSq) {
          minDistSq = dSq;
          bestIdx = i;
        }
      }
    }

    return { dist: Math.sqrt(minDistSq), idx: bestIdx };
  }

  // ---- Presets ----
  const PRESETS = {
    tuned:       { mode: 'pd', kp: 2.60, kd: 0.34, ki: 0.00, baseSpeed: 170 },
    underdamped: { mode: 'pd', kp: 4.80, kd: 0.00, ki: 0.00, baseSpeed: 205 },
    overdamped:  { mode: 'pd', kp: 1.40, kd: 1.25, ki: 0.00, baseSpeed: 155 },
  };

  // ---- State ----
  const state = {
    trackKey: 'scurve',
    track: buildTrack(TRACK_DEFS.scurve.points, 42, TRACK_DEFS.scurve.gaps),
    mode: 'pd',
    kp: 2.60,
    kd: 0.34,
    ki: 0.00,
    baseSpeed: 170,
    noise: 0.02,
    sensorCount: 5,
    running: true,
    simSpeed: 1,
    showTrail: true,
    showSensors: true,
    showCenterline: false,

    robot: {
      x: 0,
      y: 0,
      angle: 0,
      vL: 0,
      vR: 0,
      speed: 0,
      omega: 0,
    },

    sensors: [],
    error: 0,
    prevError: 0,
    filteredDeriv: 0,
    integral: 0,
    lastKnownSide: 1,
    pTerm: 0,
    dTerm: 0,
    iTerm: 0,
    steerOutput: 0,
    lineDetected: true,
    offTrackTimer: 0,

    // Telemetry
    simTime: 0,
    lapStartTime: 0,
    lapCount: 1,
    lastLapTime: null,
    bestLapTime: null,
    trackProgress: 0,
    maxProgress: 0,
    errSqSum: 0,
    errSamples: 0,
    maxAbsErr: 0,
    oscillations: 0,
    prevSign: 0,

    trail: [],
    plotErr: [],
    plotOut: [],
    plotTick: 0,
  };

  // ---- DOM References ----
  const trackCanvas = document.getElementById('trackCanvas');
  const tCtx = trackCanvas.getContext('2d');
  const plotCanvas = document.getElementById('plotCanvas');
  const pCtx = plotCanvas.getContext('2d');

  const ui = {
    hudLap: document.getElementById('hudLap'),
    hudTime: document.getElementById('hudTime'),
    hudSpeed: document.getElementById('hudSpeed'),
    hudStatus: document.getElementById('hudStatus'),
    hudStatusChip: document.getElementById('hudStatusChip'),
    btnPlayPause: document.getElementById('btnPlayPause'),
    btnReset: document.getElementById('btnReset'),
    btnSpeed: document.getElementById('btnSpeed'),
    kpSlider: document.getElementById('kpSlider'),
    kdSlider: document.getElementById('kdSlider'),
    kiSlider: document.getElementById('kiSlider'),
    kiRow: document.getElementById('kiRow'),
    speedSlider: document.getElementById('speedSlider'),
    noiseSlider: document.getElementById('noiseSlider'),
    kpVal: document.getElementById('kpVal'),
    kdVal: document.getElementById('kdVal'),
    kiVal: document.getElementById('kiVal'),
    speedVal: document.getElementById('speedVal'),
    noiseVal: document.getElementById('noiseVal'),
    modeBadge: document.getElementById('modeBadge'),
    mRmse: document.getElementById('mRmse'),
    mMaxErr: document.getElementById('mMaxErr'),
    mOsc: document.getElementById('mOsc'),
    mLastLap: document.getElementById('mLastLap'),
    lapBest: document.getElementById('lapBest'),
    barP: document.getElementById('barP'),
    barD: document.getElementById('barD'),
    barI: document.getElementById('barI'),
    valP: document.getElementById('valP'),
    valD: document.getElementById('valD'),
    valI: document.getElementById('valI'),
    sensorDots: document.getElementById('sensorDots'),
    centroidReadout: document.getElementById('centroidReadout'),
    toggleTrail: document.getElementById('toggleTrail'),
    toggleSensors: document.getElementById('toggleSensors'),
    toggleCenterline: document.getElementById('toggleCenterline'),
  };

  // ---- HiDPI Canvas Scaling ----
  function setupHiDPI(canvas, logicalW, logicalH) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = logicalW * dpr;
    canvas.height = logicalH * dpr;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  setupHiDPI(trackCanvas, WORLD_W, WORLD_H);
  setupHiDPI(plotCanvas, 380, 145);

  // ---- Build Sensor LED DOM ----
  let sensorLedNodes = [];
  let sensorValNodes = [];
  function rebuildSensorUI() {
    ui.sensorDots.innerHTML = '';
    sensorLedNodes = [];
    sensorValNodes = [];
    const mid = (state.sensorCount - 1) / 2;
    for (let i = 0; i < state.sensorCount; i++) {
      const cell = document.createElement('div');
      cell.className = 'sensor-cell';
      const led = document.createElement('div');
      led.className = 'sensor-led';
      const label = document.createElement('span');
      const offset = i - mid;
      label.textContent = offset === 0 ? 'C' : (offset < 0 ? `L${Math.abs(offset)}` : `R${offset}`);
      const val = document.createElement('span');
      val.textContent = '0.0';
      cell.append(led, label, val);
      ui.sensorDots.appendChild(cell);
      sensorLedNodes.push(led);
      sensorValNodes.push(val);
    }
  }

  // ---- Reset Simulation ----
  function resetRobot(keepBest = true) {
    const start = state.track.start;
    state.robot.x = start.x;
    state.robot.y = start.y;
    state.robot.angle = start.angle;
    state.robot.vL = state.baseSpeed;
    state.robot.vR = state.baseSpeed;
    state.robot.speed = state.baseSpeed;
    state.robot.omega = 0;

    state.error = 0;
    state.prevError = 0;
    state.filteredDeriv = 0;
    state.integral = 0;
    state.lastKnownSide = 1;
    state.pTerm = 0;
    state.dTerm = 0;
    state.iTerm = 0;
    state.steerOutput = 0;
    state.lineDetected = true;
    state.offTrackTimer = 0;

    state.simTime = 0;
    state.lapStartTime = 0;
    state.lapCount = 1;
    state.lastLapTime = null;
    if (!keepBest) state.bestLapTime = null;
    state.trackProgress = 0;
    state.maxProgress = 0;
    state.errSqSum = 0;
    state.errSamples = 0;
    state.maxAbsErr = 0;
    state.oscillations = 0;
    state.prevSign = 0;

    state.trail = [];
    state.plotErr = [];
    state.plotOut = [];
    state.plotTick = 0;

    state.sensors = Array.from({ length: state.sensorCount }, () => ({ x: 0, y: 0, reading: 0, weight: 0 }));
    updateHUD();
  }

  // ---- Sensor Array Computation ----
  function readSensors() {
    const r = state.robot;
    const count = state.sensorCount;
    const cos = Math.cos(r.angle);
    const sin = Math.sin(r.angle);
    // Lateral right-hand unit vector (screen coords: +y down)
    const rx = -sin;
    const ry = cos;

    let weightedSum = 0;
    let totalReading = 0;
    const halfSpan = SENSOR_SPAN / 2;

    if (state.sensors.length !== count) {
      state.sensors = Array.from({ length: count }, () => ({ x: 0, y: 0, reading: 0, weight: 0 }));
    }

    for (let i = 0; i < count; i++) {
      const frac = count === 1 ? 0 : (i / (count - 1)) * 2 - 1; // -1 (left) to +1 (right)
      const lateral = frac * halfSpan;
      const sx = r.x + cos * SENSOR_OFFSET + rx * lateral;
      const sy = r.y + sin * SENSOR_OFFSET + ry * lateral;

      const { dist } = distanceToTrack(state.track, sx, sy, false);
      // Smooth Gaussian reflectance profile across tape edge
      const sigma = LINE_WIDTH * 0.42;
      let reading = Math.exp(-(dist * dist) / (2 * sigma * sigma));

      // Add optional IR sensor noise
      if (state.noise > 0) {
        reading += (Math.random() * 2 - 1) * state.noise;
      }
      reading = Math.max(0, Math.min(1, reading));

      state.sensors[i].x = sx;
      state.sensors[i].y = sy;
      state.sensors[i].reading = reading;
      state.sensors[i].weight = frac;

      if (reading > 0.14) {
        weightedSum += frac * reading;
        totalReading += reading;
      }
    }

    if (totalReading > 0.2) {
      const e = weightedSum / totalReading; // Normalized [-1, +1]; + means line is to robot's RIGHT
      state.lineDetected = true;
      state.offTrackTimer = 0;
      if (Math.abs(e) > 0.08) {
        state.lastKnownSide = e > 0 ? 1 : -1;
      }
      return e;
    }

    // Line temporarily lost (gap or sharp overshoot): steer softly toward last seen side
    state.lineDetected = false;
    state.offTrackTimer += FIXED_DT;
    return state.lastKnownSide * 1.15;
  }

  // ---- Physics & Control Step ----
  function stepPhysics(dt) {
    state.simTime += dt;
    const rawError = readSensors();
    state.error = rawError;

    // Derivative with light low-pass filter to tame sensor noise
    const rawDeriv = state.lineDetected ? (rawError - state.prevError) / dt : 0;
    const alpha = 0.28;
    state.filteredDeriv = alpha * rawDeriv + (1 - alpha) * state.filteredDeriv;

    // Integral with anti-windup clamp (active only in PID mode)
    if (state.mode === 'pid' && state.lineDetected) {
      state.integral = Math.max(-1.6, Math.min(1.6, state.integral + rawError * dt));
    } else if (state.mode !== 'pid') {
      state.integral = 0;
    }

    // Compute steering command u
    // Positive error = line is to robot's right -> turn right (+omega -> vL > vR)
    let u = 0;
    if (state.mode === 'bangbang') {
      const deadband = 0.08;
      state.pTerm = Math.abs(rawError) > deadband ? Math.sign(rawError) * 1.65 : 0;
      state.dTerm = 0;
      state.iTerm = 0;
      u = state.pTerm;
    } else if (state.mode === 'pd') {
      state.pTerm = state.kp * rawError;
      state.dTerm = state.kd * state.filteredDeriv;
      state.iTerm = 0;
      u = state.pTerm + state.dTerm;
    } else {
      state.pTerm = state.kp * rawError;
      state.dTerm = state.kd * state.filteredDeriv;
      state.iTerm = state.ki * state.integral;
      u = state.pTerm + state.dTerm + state.iTerm;
    }

    // Gentle recovery damping if riding over a deliberate broken-line gap
    if (!state.lineDetected && state.trackKey === 'gap' && state.offTrackTimer < 0.36) {
      u *= 0.05;
    }

    state.steerOutput = u;
    state.prevError = rawError;

    // Scale normalized control output into differential wheel speed delta
    const wheelDelta = u * 115;
    // Slight cornering speed reduction for realism when steering hard
    const cornerSlowdown = Math.min(0.45, Math.abs(u) * 0.09);
    const vBase = state.baseSpeed * (1 - cornerSlowdown);

    let vL = vBase + wheelDelta;
    let vR = vBase - wheelDelta;

    vL = Math.max(-MAX_MOTOR_SPEED * 0.5, Math.min(MAX_MOTOR_SPEED, vL));
    vR = Math.max(-MAX_MOTOR_SPEED * 0.5, Math.min(MAX_MOTOR_SPEED, vR));

    const v = (vL + vR) * 0.5;
    const omega = (vL - vR) / WHEEL_BASE; // Positive omega turns clockwise (+angle in canvas coords)

    state.robot.vL = vL;
    state.robot.vR = vR;
    state.robot.speed = v;
    state.robot.omega = omega;

    state.robot.angle += omega * dt;
    state.robot.x += Math.cos(state.robot.angle) * v * dt;
    state.robot.y += Math.sin(state.robot.angle) * v * dt;

    // Auto-reset gently if robot wanders far outside the arena
    if (
      state.robot.x < -50 || state.robot.x > WORLD_W + 50 ||
      state.robot.y < -50 || state.robot.y > WORLD_H + 50
    ) {
      resetRobot(true);
      return;
    }

    // Measure true centerline cross-track distance for unbiased RMSE & lap tracking
    const { dist: trueDist, idx: nearestIdx } = distanceToTrack(state.track, state.robot.x, state.robot.y, true);
    const normTrueErr = Math.min(2, trueDist / (LINE_WIDTH * 1.4));
    state.errSqSum += normTrueErr * normTrueErr;
    state.errSamples += 1;
    if (normTrueErr > state.maxAbsErr) state.maxAbsErr = normTrueErr;

    // Oscillation zero-crossing count (with hysteresis deadband)
    if (state.lineDetected && Math.abs(rawError) > 0.12) {
      const sign = rawError > 0 ? 1 : -1;
      if (state.prevSign !== 0 && sign !== state.prevSign) {
        state.oscillations += 1;
      }
      state.prevSign = sign;
    }

    // Lap completion detection
    const totalPts = state.track.pts.length;
    const progress = nearestIdx / totalPts;
    if (progress > state.maxProgress && progress - state.trackProgress < 0.3) {
      state.maxProgress = progress;
    }
    if (state.trackProgress > 0.82 && progress < 0.15 && state.maxProgress > 0.8) {
      const lapTime = state.simTime - state.lapStartTime;
      if (lapTime > 3) {
        state.lastLapTime = lapTime;
        if (state.bestLapTime === null || lapTime < state.bestLapTime) {
          state.bestLapTime = lapTime;
        }
        state.lapCount += 1;
        state.lapStartTime = state.simTime;
        state.maxProgress = 0;
      }
    }
    state.trackProgress = progress;

    // Record trail & plot buffers every few physics ticks
    state.plotTick += 1;
    if (state.plotTick % 3 === 0) {
      state.trail.push({
        x: state.robot.x,
        y: state.robot.y,
        err: Math.min(1, trueDist / 26),
      });
      if (state.trail.length > MAX_TRAIL_POINTS) state.trail.shift();

      state.plotErr.push(Math.max(-1.3, Math.min(1.3, rawError)));
      state.plotOut.push(Math.max(-3.0, Math.min(3.0, u)) / 2.3);
      if (state.plotErr.length > PLOT_HISTORY) {
        state.plotErr.shift();
        state.plotOut.shift();
      }
    }
  }

  // ---- Drawing: Track Arena ----
  function drawGrid(ctx) {
    ctx.fillStyle = '#0d1428';
    ctx.fillRect(0, 0, WORLD_W, WORLD_H);

    ctx.strokeStyle = 'rgba(139, 155, 184, 0.08)';
    ctx.lineWidth = 1;
    const step = 40;
    ctx.beginPath();
    for (let x = 0; x <= WORLD_W; x += step) {
      ctx.moveTo(x, 0);
      ctx.lineTo(x, WORLD_H);
    }
    for (let y = 0; y <= WORLD_H; y += step) {
      ctx.moveTo(0, y);
      ctx.lineTo(WORLD_W, y);
    }
    ctx.stroke();
  }

  function drawTrack(ctx) {
    const { pts, isGap } = state.track;
    const n = pts.length;

    // Subtle white arena mat border beneath the black tape (contrast like real competition mats)
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.beginPath();
    ctx.moveTo(pts[0].x, pts[0].y);
    for (let i = 1; i < n; i++) ctx.lineTo(pts[i].x, pts[i].y);
    ctx.closePath();
    ctx.strokeStyle = '#dde6f5';
    ctx.lineWidth = LINE_WIDTH + 48;
    ctx.stroke();

    // Inner track mat border line
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.14)';
    ctx.lineWidth = LINE_WIDTH + 42;
    ctx.stroke();
    ctx.strokeStyle = '#e7eef9';
    ctx.lineWidth = LINE_WIDTH + 40;
    ctx.stroke();

    // Black electrical tape segments (respecting gaps)
    ctx.strokeStyle = '#111622';
    ctx.lineWidth = LINE_WIDTH;
    ctx.beginPath();
    let penDown = false;
    for (let i = 0; i <= n; i++) {
      const idx = i % n;
      if (isGap[idx]) {
        if (penDown) {
          ctx.stroke();
          ctx.beginPath();
          penDown = false;
        }
        continue;
      }
      if (!penDown) {
        ctx.moveTo(pts[idx].x, pts[idx].y);
        penDown = true;
      } else {
        ctx.lineTo(pts[idx].x, pts[idx].y);
      }
    }
    if (penDown) ctx.stroke();

    // Start / Finish checkered gate
    const s = state.track.start;
    ctx.save();
    ctx.translate(s.x, s.y);
    ctx.rotate(s.angle);
    const gateH = LINE_WIDTH + 40;
    const sq = 8;
    for (let r = 0; r < gateH / sq; r++) {
      for (let c = 0; c < 2; c++) {
        ctx.fillStyle = (r + c) % 2 === 0 ? '#0f172a' : '#22d3ee';
        ctx.fillRect(-sq + c * sq, -gateH / 2 + r * sq, sq, sq);
      }
    }
    ctx.restore();

    // Optional centerline overlay
    if (state.showCenterline) {
      ctx.beginPath();
      ctx.setLineDash([6, 6]);
      ctx.moveTo(pts[0].x, pts[0].y);
      for (let i = 1; i < n; i++) ctx.lineTo(pts[i].x, pts[i].y);
      ctx.closePath();
      ctx.strokeStyle = 'rgba(34, 211, 238, 0.5)';
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  function drawTrail(ctx) {
    if (!state.showTrail || state.trail.length < 2) return;
    ctx.lineWidth = 2.6;
    ctx.lineCap = 'round';
    for (let i = 1; i < state.trail.length; i++) {
      const a = state.trail[i - 1];
      const b = state.trail[i];
      const age = i / state.trail.length;
      const err = b.err;
      // Green (locked) -> Amber (drift) -> Rose (high error)
      const r = Math.round(err < 0.5 ? 16 + (245 - 16) * (err * 2) : 245);
      const g = Math.round(err < 0.5 ? 185 + (158 - 185) * (err * 2) : 158 - (158 - 63) * ((err - 0.5) * 2));
      const bl = Math.round(err < 0.5 ? 129 - 118 * (err * 2) : 11 + 83 * ((err - 0.5) * 2));
      ctx.strokeStyle = `rgba(${r}, ${g}, ${bl}, ${0.15 + 0.72 * age})`;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
  }

  function drawRobot(ctx) {
    const r = state.robot;
    ctx.save();
    ctx.translate(r.x, r.y);
    ctx.rotate(r.angle);

    // Shadow
    ctx.fillStyle = 'rgba(0, 0, 0, 0.25)';
    ctx.beginPath();
    ctx.roundRect(-17, -15, 42, 34, 8);
    ctx.fill();

    // Wheels
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(-10, -WHEEL_BASE / 2 - 4, 18, 7);
    ctx.fillRect(-10, WHEEL_BASE / 2 - 3, 18, 7);

    // Sensor arm bar
    ctx.fillStyle = '#1e293b';
    ctx.fillRect(SENSOR_OFFSET - 3, -SENSOR_SPAN / 2 - 4, 6, SENSOR_SPAN + 8);

    // Chassis PCB body
    const bodyGrad = ctx.createLinearGradient(-16, 0, 22, 0);
    bodyGrad.addColorStop(0, '#0f2847');
    bodyGrad.addColorStop(1, '#0891b2');
    ctx.fillStyle = bodyGrad;
    ctx.strokeStyle = '#67e8f9';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(-16, -13);
    ctx.lineTo(12, -13);
    ctx.lineTo(22, -6);
    ctx.lineTo(22, 6);
    ctx.lineTo(12, 13);
    ctx.lineTo(-16, 13);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Microcontroller chip graphic on top
    ctx.fillStyle = '#0b1020';
    ctx.fillRect(-6, -6, 12, 12);
    ctx.strokeStyle = 'rgba(103, 232, 249, 0.6)';
    ctx.lineWidth = 1;
    ctx.strokeRect(-4, -4, 8, 8);

    // Status LED
    ctx.fillStyle = state.lineDetected ? '#10b981' : '#f43f5e';
    ctx.beginPath();
    ctx.arc(-11, 0, 2.5, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();

    // World-space IR sensor dots
    if (state.showSensors) {
      for (const s of state.sensors) {
        ctx.beginPath();
        ctx.arc(s.x, s.y, 3.8, 0, Math.PI * 2);
        const on = s.reading > 0.25;
        ctx.fillStyle = on ? `rgba(34, 211, 238, ${0.4 + s.reading * 0.6})` : 'rgba(244, 63, 94, 0.35)';
        ctx.fill();
        ctx.strokeStyle = on ? '#67e8f9' : 'rgba(15, 23, 42, 0.65)';
        ctx.lineWidth = 1;
        ctx.stroke();
      }
    }
  }

  // ---- Drawing: Oscilloscope Error & Control Plot ----
  function drawPlot() {
    const w = 380;
    const h = 145;
    pCtx.fillStyle = '#0b1020';
    pCtx.fillRect(0, 0, w, h);

    // Grid & zero line
    pCtx.strokeStyle = 'rgba(139, 155, 184, 0.14)';
    pCtx.lineWidth = 1;
    pCtx.beginPath();
    pCtx.moveTo(0, h * 0.25); pCtx.lineTo(w, h * 0.25);
    pCtx.moveTo(0, h * 0.75); pCtx.lineTo(w, h * 0.75);
    pCtx.stroke();

    pCtx.strokeStyle = 'rgba(255, 255, 255, 0.25)';
    pCtx.beginPath();
    pCtx.moveTo(0, h * 0.5);
    pCtx.lineTo(w, h * 0.5);
    pCtx.stroke();

    const drawSeries = (arr, color, scale) => {
      if (arr.length < 2) return;
      pCtx.strokeStyle = color;
      pCtx.lineWidth = 1.8;
      pCtx.beginPath();
      for (let i = 0; i < arr.length; i++) {
        const x = (i / (PLOT_HISTORY - 1)) * w;
        const y = h * 0.5 - arr[i] * (h * 0.38) * scale;
        if (i === 0) pCtx.moveTo(x, y);
        else pCtx.lineTo(x, y);
      }
      pCtx.stroke();
    };

    drawSeries(state.plotOut, '#f59e0b', 0.9);
    drawSeries(state.plotErr, '#22d3ee', 1.0);
  }

  // ---- HUD & Telemetry DOM Sync ----
  function updateTermBar(fillEl, valEl, value, maxAbs = 3.2) {
    const clamped = Math.max(-maxAbs, Math.min(maxAbs, value));
    const pct = (Math.abs(clamped) / maxAbs) * 50;
    if (clamped >= 0) {
      fillEl.style.left = '50%';
      fillEl.style.width = `${pct}%`;
    } else {
      fillEl.style.left = `${50 - pct}%`;
      fillEl.style.width = `${pct}%`;
    }
    valEl.textContent = value.toFixed(2);
  }

  function updateHUD() {
    ui.hudLap.textContent = String(state.lapCount);
    ui.hudTime.textContent = `${(state.simTime - state.lapStartTime).toFixed(2)}s`;
    ui.hudSpeed.textContent = `${Math.round(Math.abs(state.robot.speed))} px/s`;

    ui.hudStatusChip.classList.remove('ok', 'warn', 'lost');
    if (state.lineDetected && Math.abs(state.error) < 0.65) {
      ui.hudStatus.textContent = 'LOCKED';
      ui.hudStatusChip.classList.add('ok');
    } else if (state.lineDetected) {
      ui.hudStatus.textContent = 'TURNING';
      ui.hudStatusChip.classList.add('warn');
    } else {
      ui.hudStatus.textContent = state.trackKey === 'gap' && state.offTrackTimer < 0.36 ? 'GAP COAST' : 'SEARCHING';
      ui.hudStatusChip.classList.add('lost');
    }

    const rmse = state.errSamples > 0 ? Math.sqrt(state.errSqSum / state.errSamples) : 0;
    ui.mRmse.textContent = rmse.toFixed(2);
    ui.mMaxErr.textContent = state.maxAbsErr.toFixed(2);
    ui.mOsc.textContent = String(state.oscillations);
    ui.mLastLap.textContent = state.lastLapTime ? `${state.lastLapTime.toFixed(2)}s` : '—';
    ui.lapBest.textContent = state.bestLapTime ? `Best: ${state.bestLapTime.toFixed(2)}s` : 'Best: —';

    updateTermBar(ui.barP, ui.valP, state.pTerm);
    updateTermBar(ui.barD, ui.valD, state.dTerm);
    updateTermBar(ui.barI, ui.valI, state.iTerm);

    ui.centroidReadout.textContent = `e = ${state.error >= 0 ? '+' : ''}${state.error.toFixed(2)}`;
    for (let i = 0; i < state.sensors.length && i < sensorLedNodes.length; i++) {
      const r = state.sensors[i].reading;
      sensorLedNodes[i].style.background = r > 0.14
        ? `rgba(34, 211, 238, ${0.25 + r * 0.75})`
        : '#1b243d';
      sensorLedNodes[i].style.boxShadow = r > 0.5 ? '0 0 10px rgba(34, 211, 238, 0.75)' : 'none';
      sensorValNodes[i].textContent = r.toFixed(1);
    }
  }

  // ---- UI Controls Sync ----
  function syncModeUI() {
    document.querySelectorAll('[data-mode]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.mode === state.mode);
    });
    const isPID = state.mode === 'pid';
    const isBB = state.mode === 'bangbang';
    ui.kiSlider.disabled = !isPID;
    ui.kiRow.classList.toggle('disabled', !isPID);
    ui.kpSlider.disabled = isBB;
    ui.kdSlider.disabled = isBB;

    if (state.mode === 'pd') {
      ui.modeBadge.textContent = 'u = Kp·e + Kd·de/dt';
    } else if (state.mode === 'pid') {
      ui.modeBadge.textContent = 'u = Kp·e + Ki·∫e + Kd·de/dt';
    } else {
      ui.modeBadge.textContent = 'u = ±1.65 · sign(e)';
    }
  }

  function applySliderValues() {
    ui.kpSlider.value = state.kp.toFixed(2);
    ui.kdSlider.value = state.kd.toFixed(2);
    ui.kiSlider.value = state.ki.toFixed(2);
    ui.speedSlider.value = String(state.baseSpeed);
    ui.noiseSlider.value = state.noise.toFixed(2);
    ui.kpVal.textContent = state.kp.toFixed(2);
    ui.kdVal.textContent = state.kd.toFixed(2);
    ui.kiVal.textContent = state.ki.toFixed(2);
    ui.speedVal.textContent = `${state.baseSpeed} px/s`;
    ui.noiseVal.textContent = state.noise.toFixed(2);
  }

  // Event listeners
  document.querySelectorAll('[data-track]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-track]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.trackKey = btn.dataset.track;
      const def = TRACK_DEFS[state.trackKey];
      state.track = buildTrack(def.points, 42, def.gaps);
      resetRobot(false);
    });
  });

  document.querySelectorAll('[data-mode]').forEach((btn) => {
    btn.addEventListener('click', () => {
      state.mode = btn.dataset.mode;
      if (state.mode === 'pid' && state.ki === 0) {
        state.ki = 0.25;
        applySliderValues();
      }
      state.integral = 0;
      syncModeUI();
    });
  });

  document.querySelectorAll('[data-preset]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const p = PRESETS[btn.dataset.preset];
      state.mode = p.mode;
      state.kp = p.kp;
      state.kd = p.kd;
      state.ki = p.ki;
      state.baseSpeed = p.baseSpeed;
      syncModeUI();
      applySliderValues();
      resetRobot(true);
    });
  });

  document.querySelectorAll('[data-sensors]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-sensors]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.sensorCount = Number(btn.dataset.sensors);
      rebuildSensorUI();
      state.sensors = Array.from({ length: state.sensorCount }, () => ({ x: 0, y: 0, reading: 0, weight: 0 }));
    });
  });

  ui.kpSlider.addEventListener('input', (e) => {
    state.kp = Number(e.target.value);
    ui.kpVal.textContent = state.kp.toFixed(2);
  });
  ui.kdSlider.addEventListener('input', (e) => {
    state.kd = Number(e.target.value);
    ui.kdVal.textContent = state.kd.toFixed(2);
  });
  ui.kiSlider.addEventListener('input', (e) => {
    state.ki = Number(e.target.value);
    ui.kiVal.textContent = state.ki.toFixed(2);
  });
  ui.speedSlider.addEventListener('input', (e) => {
    state.baseSpeed = Number(e.target.value);
    ui.speedVal.textContent = `${state.baseSpeed} px/s`;
  });
  ui.noiseSlider.addEventListener('input', (e) => {
    state.noise = Number(e.target.value);
    ui.noiseVal.textContent = state.noise.toFixed(2);
  });

  ui.toggleTrail.addEventListener('change', (e) => { state.showTrail = e.target.checked; });
  ui.toggleSensors.addEventListener('change', (e) => { state.showSensors = e.target.checked; });
  ui.toggleCenterline.addEventListener('change', (e) => { state.showCenterline = e.target.checked; });

  ui.btnPlayPause.addEventListener('click', () => {
    state.running = !state.running;
    ui.btnPlayPause.textContent = state.running ? 'Pause' : 'Play';
  });

  ui.btnReset.addEventListener('click', () => resetRobot(true));

  const speeds = [0.5, 1, 2];
  ui.btnSpeed.addEventListener('click', () => {
    const idx = speeds.indexOf(state.simSpeed);
    state.simSpeed = speeds[(idx + 1) % speeds.length];
    ui.btnSpeed.innerHTML = `${state.simSpeed}&times;`;
  });

  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT') return;
    if (e.code === 'Space') {
      e.preventDefault();
      state.running = !state.running;
      ui.btnPlayPause.textContent = state.running ? 'Pause' : 'Play';
    } else if (e.key === 'r' || e.key === 'R') {
      resetRobot(true);
    }
  });

  // ---- Main Animation Loop ----
  let lastFrame = performance.now();
  let accumulator = 0;

  function frame(now) {
    const dtFrame = Math.min(0.05, (now - lastFrame) / 1000);
    lastFrame = now;

    if (state.running) {
      accumulator += dtFrame * state.simSpeed;
      let steps = 0;
      while (accumulator >= FIXED_DT && steps < 12) {
        stepPhysics(FIXED_DT);
        accumulator -= FIXED_DT;
        steps += 1;
      }
    }

    drawGrid(tCtx);
    drawTrack(tCtx);
    drawTrail(tCtx);
    drawRobot(tCtx);
    drawPlot();
    updateHUD();

    requestAnimationFrame(frame);
  }

  // ---- Boot ----
  rebuildSensorUI();
  syncModeUI();
  applySliderValues();
  resetRobot(false);
  requestAnimationFrame(frame);
})();
