/** Simple 2D top-down sketch of joint path (q0 vs q1). */
function drawPathSketch(canvas, result) {
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = "#080c14";
  ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = "rgba(58,77,102,0.75)";
  ctx.strokeRect(20.5, 20.5, w - 41, h - 41);

  if (!result || !result.path || !result.path.length) {
    ctx.fillStyle = "#8b9bb4";
    ctx.fillText("无路径可绘", 28, 40);
    return;
  }

  const xs = result.path.map((p) => p.q[0]);
  const ys = result.path.map((p) => p.q[1] ?? 0);
  const minX = Math.min(...xs, -1);
  const maxX = Math.max(...xs, 1);
  const minY = Math.min(...ys, -1);
  const maxY = Math.max(...ys, 1);
  const pad = 36;
  const sx = (x) => pad + ((x - minX) / (maxX - minX || 1)) * (w - pad * 2);
  const sy = (y) => h - pad - ((y - minY) / (maxY - minY || 1)) * (h - pad * 2);

  ctx.strokeStyle = "#3dd6c6";
  ctx.lineWidth = 2;
  ctx.beginPath();
  result.path.forEach((p, i) => {
    const x = sx(p.q[0]);
    const y = sy(p.q[1] ?? 0);
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  });
  ctx.stroke();

  const start = result.path[0];
  const end = result.path[result.path.length - 1];
  ctx.fillStyle = "#4ade80";
  ctx.beginPath();
  ctx.arc(sx(start.q[0]), sy(start.q[1] ?? 0), 5, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = "#f0b429";
  ctx.beginPath();
  ctx.arc(sx(end.q[0]), sy(end.q[1] ?? 0), 5, 0, Math.PI * 2);
  ctx.fill();

  ctx.fillStyle = "#8b9bb4";
  ctx.fillText("投影: q0–q1（绿起点 / 琥珀终点）", 28, h - 14);
}