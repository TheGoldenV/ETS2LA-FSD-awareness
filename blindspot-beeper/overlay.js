// FSD awareness overlay: draws what the TheGoldenV plugins see on top of ETS2LA's visualization.
// The page puts truck-centred coordinates in its scene, so a world point is (point - truck position)
// and a shape attached to the truck is already relative to it. Both go through the page's own camera.
(function () {
  "use strict";
  var data = null, received = 0;

  function connect() {
    var socket = new WebSocket("ws://localhost:37527");
    socket.onmessage = function (e) {
      try { data = JSON.parse(e.data); received = Date.now(); } catch (error) { }
    };
    socket.onclose = function () { setTimeout(connect, 2000); };
  }

  var canvas = document.createElement("canvas");
  canvas.id = "tgv-overlay";
  canvas.style.cssText = "position:fixed;left:0;top:0;width:100%;height:100%;pointer-events:none;z-index:10";
  var context = canvas.getContext("2d");
  var NEAR = 0.5;

  function times(m, x, y, z, w) { // column-major 4x4, as three.js stores it
    return [m[0] * x + m[4] * y + m[8] * z + m[12] * w,
            m[1] * x + m[5] * y + m[9] * z + m[13] * w,
            m[2] * x + m[6] * y + m[10] * z + m[14] * w,
            m[3] * x + m[7] * y + m[11] * z + m[15] * w];
  }

  // Cut off whatever is behind the camera, in view space.
  function clip(points) {
    var out = [];
    for (var i = 0; i < points.length; i++) {
      var a = points[i], b = points[(i + 1) % points.length];
      var inA = a[2] <= -NEAR, inB = b[2] <= -NEAR;
      if (inA) out.push(a);
      if (inA !== inB) {
        var t = (-NEAR - a[2]) / (b[2] - a[2]);
        out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, -NEAR]);
      }
    }
    return out;
  }

  function drawShape(shape, camera, center, width, height) {
    var view = [], p = shape.p;
    for (var i = 0; i + 2 < p.length; i += 3) {
      var x = p[i], y = p[i + 1], z = p[i + 2];
      if (!shape.truck) { x -= center.X; y -= center.Y; z -= center.Z; }
      view.push(times(camera.matrixWorldInverse.elements, x, y, z, 1));
    }
    view = clip(view);
    if (view.length < 3) return;
    context.beginPath();
    for (var k = 0; k < view.length; k++) {
      var c = times(camera.projectionMatrix.elements, view[k][0], view[k][1], view[k][2], 1);
      var sx = (c[0] / c[3] + 1) / 2 * width, sy = (1 - c[1] / c[3]) / 2 * height;
      if (k === 0) context.moveTo(sx, sy); else context.lineTo(sx, sy);
    }
    context.closePath();
    if (shape.fill) { context.fillStyle = shape.fill; context.fill(); }
    if (shape.stroke) { context.strokeStyle = shape.stroke; context.lineWidth = 2; context.stroke(); }
  }

  // A red box around a vehicle (and its trailers), taken from the page's own model of it.
  function drawMarked(id, renderer, camera, center, width, height) {
    var found = [];
    renderer.vehicleMap.forEach(function (entry, key) { if (String(key) === id) found.push(entry); });
    renderer.vehicleTrailers.forEach(function (entries, key) { if (String(key) === id) found = found.concat(entries); });
    found.forEach(function (entry) {
      var mesh = entry.mesh, size = mesh.geometry.parameters, Vector = mesh.position.constructor;
      var corner = function (x, y, z) {
        var p = mesh.localToWorld(new Vector(x * size.width / 2, y * size.height / 2, z * size.depth / 2));
        return [p.x, p.y, p.z];
      };
      [[[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1]], [[-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]],
       [[-1, -1, -1], [-1, -1, 1], [-1, 1, 1], [-1, 1, -1]], [[1, -1, -1], [1, -1, 1], [1, 1, 1], [1, 1, -1]],
       [[-1, 1, -1], [1, 1, -1], [1, 1, 1], [-1, 1, 1]]].forEach(function (face) {
        var points = [];
        face.forEach(function (c) { points.push.apply(points, corner(c[0], c[1], c[2])); });
        // already in the scene's own coordinates
        drawShape({ truck: true, p: points, fill: "rgba(255,40,30,0.18)", stroke: "rgba(255,60,50,0.95)" },
                  camera, center, width, height);
      });
    });
  }

  function drawText(lines, width) {
    if (!lines.length) return;
    context.font = "600 13px system-ui, sans-serif";
    context.textBaseline = "middle";
    var wide = 0;
    lines.forEach(function (line) { wide = Math.max(wide, context.measureText(line.s).width); });
    var x = Math.max(8, width - wide - 28), y = 10;
    context.fillStyle = "rgba(10,12,16,0.72)";
    context.fillRect(x, y, wide + 20, lines.length * 20 + 10);
    lines.forEach(function (line, i) {
      context.fillStyle = line.c;
      context.fillText(line.s, x + 10, y + 15 + i * 20);
    });
  }

  function frame() {
    requestAnimationFrame(frame);
    if (!canvas.isConnected) {
      if (!document.body) return;
      document.body.appendChild(canvas);
    }
    var width = window.innerWidth, height = window.innerHeight, ratio = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
    }
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, width, height);

    var page = window.__tgvViz;
    if (!data || Date.now() - received > 1000 || !page) return; // nothing fresh: draw nothing
    var camera = page.camera && page.camera.c;
    var center = page.truckRenderer && page.truckRenderer.center;
    if (camera && center) {
      for (var i = 0; i < data.shapes.length; i++) drawShape(data.shapes[i], camera, center, width, height);
      var vehicles = page.vehicleRenderer;
      if (vehicles && vehicles.vehicleMap) {
        data.marked.forEach(function (id) { drawMarked(id, vehicles, camera, center, width, height); });
      }
    }
    drawText(data.text, width);
  }

  connect();
  requestAnimationFrame(frame);
})();
