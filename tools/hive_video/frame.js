// Evaluated inside tools/planner/hive.html by render.mjs: uses The Hive's own globals (state, loaded, choose, rerun,
// res, anim, draw, cv, S, ...) to load a pair of plans and to draw one 1920 x 1080 video frame at a given time.
(() => {
  const W = 1920, H = 1080, MAP_W = 1840, MAP_X = 40, MAP_Y = 150;
  const out = document.createElement('canvas'); out.width = W; out.height = H;
  const o = out.getContext('2d');
  NAMES[0] = '1'; NAMES[1] = '2';   // not A / B: those are the sequence names in the video
  let seq = null;
  const font = (px, w) => `${w || 400} ${px}px system-ui, "Segoe UI", sans-serif`;
  function mapSize() {   // red wall at the bottom: the map is FIELD (144 in) across and FIELD_W (72 in) high
    state.rot = true;
    S = MAP_W / FK.FIELD;
    const w = Math.floor(FK.FIELD * S), h = Math.floor(FK.FIELD_W * S);
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
  }
  window.__vid = {
    async load(s) {
      seq = s;
      state.robots = s.robots.map(r => ({ plan: r.plan, delayS: r.delayS || 0 }));
      state.shots = {};
      for (const r of [0, 1]) await choose(r, s.robots[r].plan, true);
      renderCards(); rerun(); anim.t = 0; mapSize();
      return { end: res.end, robots: s.robots.map((r, i) => ({ ...r, loaded: !!loaded[i] })),
        warnings: res.warnings.map(w => w.text) };
    },
    frame(t, card) {
      mapSize();
      anim.t = t; draw();
      const f = HS.frameAt(res, t), h = f.hive;
      o.fillStyle = css('--bg'); o.fillRect(0, 0, W, H);
      // title and clock
      o.fillStyle = css('--ink'); o.textBaseline = 'alphabetic';
      o.font = font(54, 700); o.textAlign = 'left'; o.fillText(seq.title, MAP_X, 70);
      o.textAlign = 'right'; o.font = font(54, 700); o.fillText(t.toFixed(1) + ' s', W - MAP_X, 70);
      // the hive, between the title and the clock
      o.font = font(26, 600); o.textAlign = 'center';
      const side = g => h.seen[g] ? 'UP' : 'down';
      const hiveText = h.tip ? `Hive TIPPING ${Math.round(h.tip.f * 100)}%` : `Hive: ${h.gardenUp ? 'garden' : 'loading'} side up, ${h.count}/${state.hive.volleysToTip}`;
      o.fillStyle = css('--muted'); o.fillText(`${hiveText}  ·  garden reads ${side('garden')}  ·  loading reads ${side('loading')}`, W / 2, 62);
      // one line per robot: color, plan, start delay, what it is doing
      [0, 1].forEach(r => {
        const y = 105 + r * 32, col = css(COLORS[r]), R = seq.robots[r];
        o.fillStyle = col; o.fillRect(MAP_X, y - 18, 20, 20);
        o.textAlign = 'left'; o.font = font(24, 700); o.fillStyle = col;
        const name = `${NAMES[r]}  ${R.plan}` + (R.delayS ? ` (starts at ${R.delayS} s)` : '');
        o.fillText(name, MAP_X + 30, y);
        const nameW = o.measureText(name).width;
        const act = f.active[r] || [];
        const now = f.done[r] ? 'done' : act.length ? act.map(k => labelCache[r][k] || k).join(' + ') : (t < (R.delayS || 0) ? 'waiting (start delay)' : '');
        o.font = font(22); o.fillStyle = css('--ink');
        o.fillText(`balls ${f.balls[r]}/${HS.CAPACITY}${now ? '  ·  ' + now : ''}`, MAP_X + 30 + nameW + 30, y);
      });
      o.drawImage(cv, MAP_X, MAP_Y);
      o.strokeStyle = css('--line'); o.lineWidth = 1; o.strokeRect(MAP_X - 0.5, MAP_Y - 0.5, cv.width + 1, cv.height + 1);
      // title card over the start, fading out
      if (card > 0) {
        o.save(); o.globalAlpha = 0.82 * card; o.fillStyle = css('--panel'); o.fillRect(0, 0, W, H);
        o.globalAlpha = card; o.textAlign = 'center'; o.fillStyle = css('--ink'); o.font = font(72, 800); o.fillText('G-FORCE 2818', W / 2, H / 2 - 180);
        o.font = font(120, 800); o.fillText(seq.title, W / 2, H / 2 - 40);
        o.font = font(40, 600);
        seq.robots.forEach((R, r) => { o.fillStyle = css(COLORS[r]); o.fillText(`${NAMES[r]}: ${R.plan}` + (R.delayS ? `  (start delay ${R.delayS} s)` : ''), W / 2, H / 2 + 50 + r * 56); });
        o.restore();
      }
      return out.toDataURL('image/jpeg', 0.92);
    },
  };
})();
