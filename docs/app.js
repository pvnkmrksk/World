const MOVIES = [
  {
    id: 'sm01',
    badge: 'Movie S1 · Live Arena Overview',
    title: 'MultiMoVR Arena Live Overview & Active Closed-Loop Control',
    caption: 'PNAS Official Legend: "MultiMoVR arena live overview showing active components with an apple fly controlling the world." Demonstrates the 32 × 60 cm 165 Hz 3-monitor IPS prism arena, 16-capillary directional wind/odor revolver, real-time wingbeat tracking, and live trajectory plotting.',
    tech: '1280 × 720 · 29.97 fps · H.264 · 0:59 (28.0 MB)',
    poster: 'assets/posters/sm01.jpg',
    stream: 'https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm01.mp4',
    pmc: 'https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm01.mp4',
    pnas: 'https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm01.mp4'
  },
  {
    id: 'sm02',
    badge: 'Movie S2 · Host-Tree Fixation',
    title: 'Apple Fly Approaching Virtual 3D Host Tree with Wingbeat & Trajectory Overlays',
    caption: 'PNAS Official Legend: "Apple fly flying towards a tree-like object with overlays for trajectories and fly wingbeat view." Shows Rhagoletis pomonella fixating on a 3D apple tree, executing rapid canopy saccades, and extending its forelegs prior to landing (<10 cm).',
    tech: '1280 × 720 · 29.97 fps · H.264 · 0:52 (24.5 MB)',
    poster: 'assets/posters/sm02.jpg',
    stream: 'https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm02.mp4',
    pmc: 'https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm02.mp4',
    pnas: 'https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm02.mp4'
  },
  {
    id: 'sm03',
    badge: 'Movie S3 · Cross-Species VR & Hovering',
    title: 'Mosquito, Crane Fly & Hoverfly Closed-Loop Speed Hovering',
    caption: 'PNAS Official Legend: "Examples of a mosquito, Aedes aegypti, and a crane fly, Pselliophora laeta flying to virtual tree-like objects and a hoverfly Eristalis tenax, flying to a virtual flower-like object. The hoverfly was also provided with speed control to allow for hovering as shown in the final 10 s of video footage."',
    tech: '1280 × 720 · 29.97 fps · H.264 · 1:41 (27.6 MB)',
    poster: 'assets/posters/sm03.jpg',
    stream: 'https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm03.mp4',
    pmc: 'https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm03.mp4',
    pnas: 'https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm03.mp4'
  },
  {
    id: 'sm04',
    badge: 'Movie S4 · 3D Motion Parallax',
    title: 'Differential Optic Expansion & Depth Discrimination via Motion Parallax',
    caption: 'PNAS Official Legend: "Example of motion parallax as seen in MultiMoVR with different expansion rates due to differences in the distances to objects." Compares a nearby tree against a 2× larger tree at 2× distance subtending identical initial visual angles.',
    tech: '1280 × 720 · 29.97 fps · H.264 · 0:24 (11.2 MB)',
    poster: 'assets/posters/sm04.jpg',
    stream: 'https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm04.mp4',
    pmc: 'https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm04.mp4',
    pnas: 'https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm04.mp4'
  },
  {
    id: 'sm05',
    badge: 'Movie S5 · Multimodal Odor Plume',
    title: 'Closed-Loop Upwind Optomotor Anemotaxis in a Virtual Odor Flux Plume',
    caption: 'PNAS Official Legend: "Example of an apple fly responding to an odorfield in VR with virtual odor tracking." Shows R. pomonella integrating closed-loop directional airflow from 16 capillaries with intermittent 1–10 Hz fruit-blend odor pulses.',
    tech: '960 × 540 · 29.97 fps · H.264 · 1:20 (22.4 MB)',
    poster: 'assets/posters/sm05.jpg',
    stream: 'https://pmc-oa-opendata.s3.amazonaws.com/PMC7275712.1/pnas.1912124117.sm05.mp4',
    pmc: 'https://pmc.ncbi.nlm.nih.gov/articles/instance/7275712/bin/pnas.1912124117.sm05.mp4',
    pnas: 'https://www.pnas.org/doi/suppl/10.1073/pnas.1912124117/suppl_file/pnas.1912124117.sm05.mp4'
  }
];

// Theme Toggle
(function initTheme() {
  const saved = localStorage.getItem('multimovr-theme');
  if (saved === 'light' || saved === 'dark') {
    document.documentElement.setAttribute('data-theme', saved);
  }
  const btn = document.getElementById('themeToggle');
  if (!btn) return;
  const syncIcon = () => {
    const isLight = document.documentElement.getAttribute('data-theme') === 'light';
    btn.textContent = isLight ? '☾' : '☀';
    btn.title = isLight ? 'Switch to Dark Mode' : 'Switch to Light Mode';
  };
  syncIcon();
  btn.addEventListener('click', () => {
    const current = document.documentElement.getAttribute('data-theme') === 'light' ? 'dark' : 'light';
    document.documentElement.setAttribute('data-theme', current);
    localStorage.setItem('multimovr-theme', current);
    syncIcon();
  });
})();

// Video Cinema Playlist
(function initCinema() {
  const player = document.getElementById('cinemaPlayer');
  const source = document.getElementById('cinemaSource');
  const badge = document.getElementById('cinemaBadge');
  const tech = document.getElementById('cinemaTech');
  const title = document.getElementById('cinemaTitle');
  const caption = document.getElementById('cinemaCaption');
  const linkDirect = document.getElementById('cinemaDirect');
  const linkPmc = document.getElementById('cinemaPmc');
  const linkPnas = document.getElementById('cinemaPnas');
  const items = document.querySelectorAll('.playlist-item');

  if (!player || !source) return;

  function selectMovie(idx, autoplay) {
    const m = MOVIES[idx];
    if (!m) return;
    items.forEach((el, i) => el.classList.toggle('active', i === idx));
    badge.textContent = m.badge;
    tech.textContent = m.tech;
    title.textContent = m.title;
    caption.textContent = m.caption;
    linkDirect.href = m.stream;
    linkPmc.href = m.pmc;
    linkPnas.href = m.pnas;

    player.pause();
    player.setAttribute('poster', m.poster);
    source.setAttribute('src', m.stream);
    player.load();
    if (autoplay) {
      player.play().catch(() => {});
    }
  }

  items.forEach((btn, idx) => {
    btn.addEventListener('click', () => selectMovie(idx, true));
  });
})();

// Click-to-play YouTube PhD Defense embed
(function initYoutubeEmbed() {
  const stage = document.getElementById('ytDefenseStage');
  if (!stage) return;
  stage.addEventListener('click', () => {
    const iframe = document.createElement('iframe');
    iframe.src = 'https://www.youtube-nocookie.com/embed/nvKbHqxlY7s?autoplay=1&rel=0';
    iframe.title = 'Prakruti Maye: Using Virtual Reality to deconstruct insect ecology — Pavan Kumar Kaushik';
    iframe.allow = 'accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share';
    iframe.allowFullscreen = true;
    iframe.style.width = '100%';
    iframe.style.height = '100%';
    iframe.style.border = '0';
    stage.innerHTML = '';
    stage.appendChild(iframe);
  }, { once: true });
})();

// Code Tabs & Copy Buttons
(function initTabsAndCopy() {
  const tabs = document.querySelectorAll('.code-tab');
  const panels = document.querySelectorAll('.code-panel');
  tabs.forEach((tab) => {
    tab.addEventListener('click', () => {
      const target = tab.dataset.tab;
      tabs.forEach((t) => t.classList.toggle('active', t === tab));
      panels.forEach((p) => p.classList.toggle('active', p.id === target));
    });
  });

  document.querySelectorAll('[data-copy-target]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const el = document.getElementById(btn.dataset.copyTarget);
      if (!el) return;
      const text = el.innerText.trim();
      navigator.clipboard.writeText(text).then(() => {
        const prev = btn.textContent;
        btn.textContent = '✓ Copied';
        setTimeout(() => { btn.textContent = prev; }, 1800);
      });
    });
  });
})();

// Lightbox for Figures & Screenshots
(function initLightbox() {
  const lightbox = document.getElementById('lightbox');
  const lbImg = document.getElementById('lightboxImg');
  const lbCap = document.getElementById('lightboxCap');
  const lbClose = document.getElementById('lightboxClose');
  if (!lightbox) return;

  document.querySelectorAll('[data-lightbox]').forEach((el) => {
    el.addEventListener('click', () => {
      const src = el.getAttribute('src') || el.querySelector('img')?.getAttribute('src');
      const cap = el.dataset.caption || el.querySelector('img')?.getAttribute('alt') || '';
      if (!src) return;
      lbImg.src = src;
      lbCap.textContent = cap;
      lightbox.classList.add('open');
    });
  });

  const close = () => lightbox.classList.remove('open');
  lbClose.addEventListener('click', close);
  lightbox.addEventListener('click', (e) => {
    if (e.target === lightbox) close();
  });
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') close();
  });
})();

// Interactive HTML5 Closed-Loop MultiMoVR Arena Mini-Simulator
(function initArenaSimulator() {
  const canvas = document.getElementById('arenaCanvas');
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const readout = document.getElementById('simReadout');
  const gainInput = document.getElementById('gainSlider');
  const gainVal = document.getElementById('gainVal');
  const windInput = document.getElementById('windSlider');
  const windVal = document.getElementById('windVal');
  const resetBtn = document.getElementById('simResetBtn');
  const modeBtns = document.querySelectorAll('.sim-mode-btn');

  let mode = 'plume'; // 'plume' | 'parallax' | 'nowind' | 'manual'
  let gain = 36;
  let windSpeed = 0.4;
  let keys = { left: false, right: false };
  let pointerSteer = 0;

  const fly = {
    x: 0.5,
    y: 0.84,
    heading: -38, // degrees, 0 = North (up)
    wbad: 0,
    odorPulse: false,
    odorFreq: 0,
    capillary: 0,
    trail: []
  };

  let packets = [];
  let frame = 0;

  function resetFly() {
    fly.x = mode === 'parallax' ? 0.5 : 0.52;
    fly.y = 0.85;
    fly.heading = mode === 'parallax' ? 0 : -42;
    fly.wbad = 0;
    fly.trail = [{ x: fly.x, y: fly.y }];
    packets = [];
    for (let i = 0; i < 22; i++) {
      packets.push({
        x: 0.5 + (Math.random() - 0.5) * 0.11,
        y: 0.14 + Math.random() * 0.72,
        r: 3 + Math.random() * 4,
        phase: Math.random() * Math.PI * 2
      });
    }
  }

  modeBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      mode = btn.dataset.mode;
      modeBtns.forEach((b) => b.classList.toggle('active', b === btn));
      resetFly();
    });
  });

  gainInput?.addEventListener('input', () => {
    gain = Number(gainInput.value);
    gainVal.textContent = `${gain} deg/deg·s`;
  });

  windInput?.addEventListener('input', () => {
    windSpeed = Number(windInput.value);
    windVal.textContent = `${windSpeed.toFixed(1)} m/s`;
  });

  resetBtn?.addEventListener('click', resetFly);

  window.addEventListener('keydown', (e) => {
    if (e.key === 'ArrowLeft' || e.key === 'a') keys.left = true;
    if (e.key === 'ArrowRight' || e.key === 'd') keys.right = true;
  });
  window.addEventListener('keyup', (e) => {
    if (e.key === 'ArrowLeft' || e.key === 'a') keys.left = false;
    if (e.key === 'ArrowRight' || e.key === 'd') keys.right = false;
  });

  canvas.addEventListener('mousemove', (e) => {
    if (mode !== 'manual') return;
    const rect = canvas.getBoundingClientRect();
    const relX = (e.clientX - rect.left) / rect.width;
    pointerSteer = (relX - 0.5) * 0.45;
  });
  canvas.addEventListener('mouseleave', () => { pointerSteer = 0; });

  function step() {
    frame++;
    const w = canvas.clientWidth || 540;
    const h = canvas.clientHeight || 310;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Compute stimuli & WBAD
    const inPlume = mode !== 'parallax' && Math.abs(fly.x - 0.5) < 0.068 && fly.y > 0.14;
    const distNorm = Math.max(0, Math.min(1, (0.88 - fly.y) / 0.72));
    fly.odorFreq = inPlume ? (1 + 9 * distNorm) : 0;
    const pulsePeriod = fly.odorFreq > 0 ? Math.max(4, Math.round(60 / fly.odorFreq)) : 999;
    fly.odorPulse = inPlume && (frame % pulsePeriod < 3);

    const ouNoise = Math.sin(frame * 0.11) * 0.035 + Math.cos(frame * 0.27) * 0.025;

    if (mode === 'manual') {
      const keyTurn = (keys.right ? 0.22 : 0) - (keys.left ? 0.22 : 0);
      fly.wbad = keyTurn + pointerSteer;
    } else if (mode === 'plume') {
      // Closed-loop upwind anemotaxis + edge casting when odor + directional wind present
      if (inPlume && windSpeed > 0.05) {
        const upwindErr = (0 - fly.heading) * (Math.PI / 180);
        fly.wbad = -Math.sin(upwindErr) * 0.16 + Math.sin(frame * 0.09) * 0.045 + ouNoise * 0.4;
      } else if (windSpeed > 0.05) {
        // Crosswind casting back toward plume centerline
        const castTarget = fly.x > 0.5 ? -58 : 58;
        const err = (castTarget - fly.heading) * (Math.PI / 180);
        fly.wbad = -Math.sin(err) * 0.19 + ouNoise * 0.5;
      } else {
        fly.wbad = Math.sin(frame * 0.05) * 0.14 + ouNoise;
      }
    } else if (mode === 'nowind') {
      // Odor present without directional wind -> random meandering, fails to surge upwind
      fly.wbad = Math.sin(frame * 0.045) * 0.16 + Math.cos(frame * 0.08) * 0.09;
    } else if (mode === 'parallax') {
      // Near smaller tree at (0.64, 0.48), 2x larger distant tree at (0.28, 0.16)
      // Local motion parallax expansion rate is 2x stronger for the closer tree
      const dxNear = 0.64 - fly.x;
      const dyNear = fly.y - 0.48;
      const targetDeg = Math.atan2(dxNear, Math.max(0.02, dyNear)) * (180 / Math.PI);
      const err = (targetDeg - fly.heading) * (Math.PI / 180);
      fly.wbad = -Math.sin(err) * 0.17 + ouNoise * 0.45;
    }

    // Closed-loop heading law: Heading <- Heading + wbad * (gain / 36) * scale
    fly.heading += fly.wbad * (gain / 36) * 14.0;
    if (fly.heading > 180) fly.heading -= 360;
    if (fly.heading < -180) fly.heading += 360;

    const rad = (fly.heading * Math.PI) / 180;
    const speed = 0.0023;
    const effectiveDrift = (mode === 'nowind' ? 0 : windSpeed * 0.00045);
    fly.x += Math.sin(rad) * speed;
    fly.y -= Math.cos(rad) * speed - effectiveDrift;

    // Active capillary (0..15) around insect based on heading vs northerly wind
    const relWindDeg = ((0 - fly.heading) % 360 + 360) % 360;
    fly.capillary = Math.round((relWindDeg / 360) * 16) % 16;

    fly.trail.push({ x: fly.x, y: fly.y });
    if (fly.trail.length > 260) fly.trail.shift();

    // Auto-reset on reaching goal or bounds
    const reachedPlumeTree = mode !== 'parallax' && Math.hypot(fly.x - 0.5, fly.y - 0.14) < 0.055;
    const reachedNearTree = mode === 'parallax' && Math.hypot(fly.x - 0.64, fly.y - 0.48) < 0.055;
    if (reachedPlumeTree || reachedNearTree || fly.x < 0.04 || fly.x > 0.96 || fly.y < 0.05 || fly.y > 0.95) {
      resetFly();
    }

    // Render background grid
    ctx.fillStyle = '#050b08';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = 'rgba(52, 211, 153, 0.07)';
    ctx.lineWidth = 1;
    for (let gx = 0; gx < w; gx += 36) {
      ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, h); ctx.stroke();
    }
    for (let gy = 0; gy < h; gy += 36) {
      ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();
    }

    // Wind vector streamlines (unless 'nowind')
    if (mode !== 'nowind' && windSpeed > 0.02) {
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.18)';
      ctx.lineWidth = 1.2;
      const offset = (frame * windSpeed * 1.4) % 44;
      for (let wx = 44; wx < w - 20; wx += 68) {
        for (let wy = -20 + offset; wy < h; wy += 44) {
          ctx.beginPath();
          ctx.moveTo(wx, wy);
          ctx.lineTo(wx, wy + 13);
          ctx.stroke();
        }
      }
    }

    if (mode !== 'parallax') {
      // Draw 2m-wide intermittent odor plume strip
      const grad = ctx.createLinearGradient(0, h * 0.14, 0, h * 0.88);
      grad.addColorStop(0, 'rgba(244, 63, 94, 0.34)');
      grad.addColorStop(1, 'rgba(244, 63, 94, 0.05)');
      ctx.fillStyle = grad;
      ctx.fillRect(w * 0.432, h * 0.14, w * 0.136, h * 0.74);

      // Odor packets advecting downwind
      packets.forEach((p) => {
        p.y += 0.0022 * Math.max(0.25, windSpeed);
        if (p.y > 0.88) {
          p.y = 0.14;
          p.x = 0.5 + (Math.random() - 0.5) * 0.11;
        }
        const px = p.x * w + Math.sin(frame * 0.05 + p.phase) * 4;
        const py = p.y * h;
        ctx.beginPath();
        ctx.arc(px, py, p.r, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(251, 113, 133, 0.42)';
        ctx.fill();
      });

      // Distant host tree
      drawTree(ctx, w * 0.5, h * 0.14, 15, 'Host Tree + Odor Source (20 m)');
    } else {
      // Motion parallax: 2x larger distant tree vs 1x closer tree subtending equal angle at start
      drawSightlines(ctx, w, h);
      drawTree(ctx, w * 0.28, h * 0.16, 24, '2× Size @ 2× Distance (Low Parallax)');
      drawTree(ctx, w * 0.64, h * 0.48, 12, '1× Size @ 1× Distance (High Parallax ★)');
    }

    // Starting marker
    ctx.beginPath();
    ctx.arc(w * (mode === 'parallax' ? 0.5 : 0.52), h * 0.85, 4.5, 0, Math.PI * 2);
    ctx.fillStyle = '#ef4444';
    ctx.fill();

    // Fly trajectory trail
    if (fly.trail.length > 1) {
      ctx.beginPath();
      fly.trail.forEach((pt, i) => {
        if (i === 0) ctx.moveTo(pt.x * w, pt.y * h);
        else ctx.lineTo(pt.x * w, pt.y * h);
      });
      ctx.strokeStyle = '#34d399';
      ctx.lineWidth = 2.4;
      ctx.stroke();
    }

    // Draw Fly
    const fx = fly.x * w;
    const fy = fly.y * h;
    ctx.save();
    ctx.translate(fx, fy);
    ctx.rotate(rad);
    const wingBeat = Math.sin(frame * 0.85) * 0.35;
    ctx.fillStyle = 'rgba(226, 232, 240, 0.82)';
    ctx.beginPath();
    ctx.ellipse(-6, 1, 7, 3.2 + wingBeat * 2, -0.4 - fly.wbad, 0, Math.PI * 2);
    ctx.fill();
    ctx.beginPath();
    ctx.ellipse(6, 1, 7, 3.2 + wingBeat * 2, 0.4 - fly.wbad, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = fly.odorPulse ? '#fbbf24' : '#10b981';
    ctx.beginPath();
    ctx.ellipse(0, 0, 3.3, 7.5, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    // Draw 16-Capillary Revolver HUD widget in bottom-right corner
    drawCapillaryRing(ctx, w - 54, h - 54, 34, fly.capillary, fly.odorPulse, mode !== 'nowind' && windSpeed > 0.02);

    if (readout) {
      const hdgDisp = ((fly.heading % 360) + 360) % 360;
      readout.innerHTML =
        `HEADING: ${hdgDisp.toFixed(1).padStart(5, ' ')}°  |  WBAD: ${(fly.wbad >= 0 ? '+' : '') + fly.wbad.toFixed(3)} rad<br>` +
        `CAPILLARY: #${String(fly.capillary + 1).padStart(2, '0')}/16 |  ODOR FLUX: ${fly.odorFreq.toFixed(1)} Hz ${fly.odorPulse ? '● PULSE' : ''}`;
    }

    requestAnimationFrame(step);
  }

  function drawTree(c, x, y, r, label) {
    c.beginPath();
    c.arc(x, y, r, 0, Math.PI * 2);
    c.fillStyle = 'rgba(34, 197, 94, 0.28)';
    c.fill();
    c.lineWidth = 2;
    c.strokeStyle = '#22c55e';
    c.stroke();
    c.beginPath();
    c.arc(x - r * 0.35, y - r * 0.2, 2.3, 0, Math.PI * 2);
    c.arc(x + r * 0.3, y + r * 0.22, 2.3, 0, Math.PI * 2);
    c.fillStyle = '#f43f5e';
    c.fill();
    c.fillStyle = '#cbd5e1';
    c.font = '11px Inter, sans-serif';
    c.textAlign = 'center';
    c.fillText(label, x, y - r - 7);
  }

  function drawSightlines(c, w, h) {
    c.save();
    c.setLineDash([4, 4]);
    c.strokeStyle = 'rgba(245, 158, 11, 0.32)';
    c.beginPath();
    c.moveTo(w * 0.5, h * 0.85);
    c.lineTo(w * 0.28, h * 0.16);
    c.moveTo(w * 0.5, h * 0.85);
    c.lineTo(w * 0.64, h * 0.48);
    c.stroke();
    c.restore();
  }

  function drawCapillaryRing(c, cx, cy, radius, activeIdx, odorOn, windOn) {
    c.save();
    c.fillStyle = 'rgba(5, 11, 8, 0.84)';
    c.beginPath();
    c.arc(cx, cy, radius + 10, 0, Math.PI * 2);
    c.fill();
    c.strokeStyle = 'rgba(110, 231, 183, 0.25)';
    c.stroke();
    for (let i = 0; i < 16; i++) {
      const ang = (i / 16) * Math.PI * 2 - Math.PI / 2;
      const nx = cx + Math.cos(ang) * radius;
      const ny = cy + Math.sin(ang) * radius;
      c.beginPath();
      c.arc(nx, ny, i === activeIdx ? 4.2 : 2.3, 0, Math.PI * 2);
      if (i === activeIdx && windOn) {
        c.fillStyle = odorOn ? '#f43f5e' : '#38bdf8';
      } else {
        c.fillStyle = 'rgba(148, 163, 184, 0.35)';
      }
      c.fill();
    }
    c.fillStyle = '#94a3b8';
    c.font = '9px JetBrains Mono, monospace';
    c.textAlign = 'center';
    c.fillText('16-CAP', cx, cy + 3);
    c.restore();
  }

  resetFly();
  if (window.location.hash) {
    const target = document.querySelector(window.location.hash);
    if (target) target.scrollIntoView();
  }
  requestAnimationFrame(() => {
    document.documentElement.classList.add('smooth-scroll');
    step();
  });
})();
