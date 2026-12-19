const WINDOW = 8;
const SAMPLE_INTERVAL = 0.05;
const units = new Intl.NumberFormat('id-ID', { maximumFractionDigits: 2 });

export function mountDistanceTrace(canvas, scaleLabel) {
  const ctx = canvas.getContext('2d');
  let points = [];
  let threshold = null;
  let width = 0;
  let height = 0;

  function draw() {
    if (!width || !height) return;
    const edge = 5;
    const topValue = points.reduce((max, sample) => Math.max(max, sample.distance), threshold ?? 0.25);
    const ceiling = Math.max(0.25, Math.ceil(topValue * 4) / 4);
    const y = (distance) => height - edge - distance / ceiling * (height - edge * 2);
    ctx.clearRect(0, 0, width, height);
    ctx.setLineDash([]);
    ctx.lineWidth = 1;
    ctx.strokeStyle = '#304448';
    ctx.beginPath();
    for (let i = 0; i <= 4; i++) {
      const lineY = y(ceiling * i / 4);
      ctx.moveTo(0, lineY);
      ctx.lineTo(width, lineY);
    }
    for (let i = 1; i < 8; i++) {
      ctx.moveTo(width * i / 8, edge);
      ctx.lineTo(width * i / 8, height - edge);
    }
    ctx.stroke();
    if (threshold !== null) {
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = '#ffc776';
      ctx.beginPath();
      ctx.moveTo(0, y(threshold));
      ctx.lineTo(width, y(threshold));
      ctx.stroke();
    }
    if (points.length) {
      const end = points.at(-1).time;
      const span = Math.max(1, end - points[0].time);
      ctx.setLineDash([]);
      ctx.strokeStyle = '#58e4cb';
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      for (const { time, distance } of points) {
        ctx.lineTo(edge + (1 - (end - time) / span) * (width - 2 * edge), y(distance));
      }
      ctx.stroke();
      ctx.fillStyle = '#58e4cb';
      ctx.beginPath();
      ctx.arc(width - edge, y(points.at(-1).distance), 2.2, 0, Math.PI * 2);
      ctx.fill();
    }
    const label = points.length ? `0–${units.format(ceiling)} m` : 'Menunggu data';
    if (scaleLabel.textContent !== label) scaleLabel.textContent = label;
  }

  new ResizeObserver(() => {
    width = canvas.clientWidth;
    height = canvas.clientHeight;
    if (!width || !height) return;
    const pixelRatio = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = width * pixelRatio;
    canvas.height = height * pixelRatio;
    ctx.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
    draw();
  }).observe(canvas);

  return {
    start(appliedThreshold) {
      threshold = appliedThreshold;
      points = [];
      draw();
    },
    update(time, sample) {
      const last = points.at(-1);
      if (last && time < last.time) { points = []; draw(); }
      if (!sample || (points.length && time - points.at(-1).time < SAMPLE_INTERVAL)) return;
      points.push({ time, distance: sample.distance });
      while (points[0].time < time - WINDOW) points.shift();
      draw();
    },
  };
}
