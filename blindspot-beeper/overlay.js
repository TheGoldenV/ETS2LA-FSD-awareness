// FSD awareness overlay: draws what the TheGoldenV plugins see on top of ETS2LA's visualization.
// The page puts truck-centred coordinates in its scene, so a world point is (point - truck position)
// and a shape attached to the truck is already relative to it. Both go through the page's own camera.
(function () {
  "use strict";
  var data = null, received = 0, arrived = [], kept = new Map();

  function connect() {
    var socket = new WebSocket("ws://localhost:37527");
    socket.onopen = function () { arrived = []; kept.forEach(drop); kept.clear(); }; // it is all sent again
    socket.onmessage = function (e) {
      try { data = JSON.parse(e.data); received = Date.now(); if (data.tiles) arrived = arrived.concat(data.tiles); } catch (error) { }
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

  // ---- What is solid, as soft shapes in the page's own 3D scene. The world comes in squares of 16 m that stay as they are.
  var NODES = 35, CELL = 0.5, SQUARE = 16, FORGET = 170;
  var solid = null; // what is needed to draw them: made from the page's own sky, which has all the parts

  function drop(tile) { if (tile.mesh) { tile.mesh.parent && tile.mesh.parent.remove(tile.mesh); tile.mesh.geometry.dispose(); tile.mesh = null; } }

  function prepare(page) {
    if (solid && solid.page === page) return solid;
    var sky = page.scene && page.scene.children.find(function (o) { return o.isMesh && o.material && o.material.isShaderMaterial; });
    if (!sky) return null;
    kept.forEach(drop);
    var light = page.colors && Number(page.colors.groundColor) > 0x808080, grey = light ? [0.70, 0.71, 0.73] : [0.47, 0.49, 0.52];
    var ground = page.colors ? Number(page.colors.groundColor) : 0x272727;
    var material = new sky.material.constructor({
      transparent: true, depthWrite: true, side: 2,
      uniforms: { center: { value: [0, 0, 0] }, grey: { value: grey }, boxes: { value: new Array(16).fill(1e6) }, sizes: { value: new Array(8).fill(0) },
                  mist: { value: [(ground >> 16 & 255) / 255, (ground >> 8 & 255) / 255, (ground & 255) / 255] } },
      vertexShader: "uniform vec3 center; attribute float high; varying vec3 at; varying vec3 up; varying float h;" +
        "void main() { at = position - center; up = normal; h = high; gl_Position = projectionMatrix * viewMatrix * vec4(at, 1.0); }",
      fragmentShader: "uniform vec3 grey; uniform vec3 mist; uniform vec4 boxes[4]; uniform vec2 sizes[4]; varying vec3 at; varying vec3 up; varying float h;" +
        "void main() { vec3 n = normalize(up); float away = 1e6;" +
        " for (int i = 0; i < 4; i++) { vec2 d = at.xz - boxes[i].xy, f = boxes[i].zw; away = min(away, length(max(abs(vec2(dot(d, f), dot(d, vec2(-f.y, f.x)))) - sizes[i], 0.0))); }" +
        " float light = 0.58 + 0.34 * n.y + 0.16 * dot(n, vec3(0.62, 0.35, 0.70));" +
        " vec3 c = grey * light * mix(0.78, 1.0, smoothstep(0.0, 0.9, h));" +
        " float near = 1.0 - smoothstep(0.15, 1.5, away), touch = 1.0 - smoothstep(0.0, 0.45, away);" +
        " c = mix(c, mix(vec3(1.0, 0.60, 0.16), vec3(0.96, 0.22, 0.12), touch) * (0.75 + 0.35 * light), near * smoothstep(0.02, 0.35, h));" +
        " float far = length(at.xz); c = mix(c, mist, 0.75 * smoothstep(45.0, 115.0, far));" +
        " gl_FragColor = vec4(c, 0.94 * smoothstep(0.02, 0.30, h) * (1.0 - smoothstep(80.0, 112.0, far))); }"
    });
    solid = { page: page, sky: sky, material: material, Geometry: Object.getPrototypeOf(sky.geometry.constructor), Attribute: sky.geometry.attributes.position.constructor, origin: null };
    // The scene moves with the truck: its place is read as the picture is drawn, so nothing lags a frame behind.
    var before = page.scene.onBeforeRender;
    page.scene.onBeforeRender = function () {
      if (before) before.apply(this, arguments);
      var c = page.truckRenderer && page.truckRenderer.center;
      if (c && solid.origin) material.uniforms.center.value = [c.X - solid.origin[0], c.Y, c.Z - solid.origin[1]];
    };
    return solid;
  }

  function shape(tile) {
    var space = tile.d.indexOf(" "), road = Number(tile.d.slice(0, space)), raw = atob(tile.d.slice(space + 1)), bytes = new Uint8Array(raw.length);
    for (var b = 0; b < raw.length; b++) bytes[b] = raw.charCodeAt(b);
    var v = new Int16Array(bytes.buffer), number = new Int32Array(NODES * NODES).fill(-1), place = [], normal = [], high = [], index = [];
    if (!solid.origin) solid.origin = [tile.x * SQUARE, tile.z * SQUARE];
    var x0 = tile.x * SQUARE - solid.origin[0], z0 = tile.z * SQUARE - solid.origin[1];
    function is(i, j) { return v[(j * NODES + i) * 2 + 1] !== -32768; }
    function y(i, j) { var n = (j * NODES + i) * 2; return (v[n] + v[n + 1]) / 100; }
    function node(i, j) {
      var n = j * NODES + i;
      if (number[n] >= 0) return number[n];
      var here = y(i, j), dx = (is(i + 1, j) ? y(i + 1, j) : here) - (is(i - 1, j) ? y(i - 1, j) : here), dz = (is(i, j + 1) ? y(i, j + 1) : here) - (is(i, j - 1) ? y(i, j - 1) : here);
      var long = Math.hypot(dx, 2 * CELL, dz);
      place.push(x0 + (i - 1) * CELL, road + here, z0 + (j - 1) * CELL); normal.push(-dx / long, 2 * CELL / long, -dz / long); high.push(v[n * 2] / 100);
      return number[n] = high.length - 1;
    }
    for (var j = 1; j < NODES - 2; j++)
      for (var i = 1; i < NODES - 2; i++) {
        if (!is(i, j) || !is(i + 1, j) || !is(i, j + 1) || !is(i + 1, j + 1)) continue;
        var n = (j * NODES + i) * 2, m = n + NODES * 2;
        if (Math.max(v[n], v[n + 2], v[m], v[m + 2]) < 3) continue;
        var a = node(i, j), c = node(i + 1, j), d = node(i, j + 1), e = node(i + 1, j + 1);
        // Split along the wall, not across it: else its edge looks like a saw.
        if (Math.abs(y(i, j) - y(i + 1, j + 1)) < Math.abs(y(i + 1, j) - y(i, j + 1))) index.push(a, d, e, a, e, c); else index.push(a, d, c, c, d, e);
      }
    if (!index.length) return;
    var geometry = new solid.Geometry();
    geometry.setAttribute("position", new solid.Attribute(place, 3));
    geometry.setAttribute("normal", new solid.Attribute(normal, 3));
    geometry.setAttribute("high", new solid.Attribute(high, 1));
    geometry.setIndex(index);
    tile.mesh = new solid.sky.constructor(geometry, solid.material);
    tile.mesh.frustumCulled = false; // its place is only known to the graphics card
    tile.mesh.renderOrder = 2;
    solid.page.scene.add(tile.mesh);
  }

  function solids(page, center, fresh) {
    if (!prepare(page)) return;
    arrived.splice(0, 4).forEach(function (tile) { // a few with each picture
      var key = tile.x + "_" + tile.z, old = kept.get(key);
      if (old) drop(old);
      if (tile.d) kept.set(key, tile); else kept.delete(key);
    });
    var made = 0;
    kept.forEach(function (tile, key) {
      if (center && Math.hypot((tile.x + 0.5) * SQUARE - center.X, (tile.z + 0.5) * SQUARE - center.Z) > FORGET) { drop(tile); kept.delete(key); return; }
      if (!tile.mesh && !tile.empty && made < 4) { made++; shape(tile); tile.empty = !tile.mesh; }
      if (tile.mesh) tile.mesh.visible = fresh;
    });
    var u = solid.material.uniforms, rig = data && data.rig || [];
    for (var i = 0; i < 4; i++) {
      var b = rig[i] || [1e6, 1e6, 1, 0, 0, 0];
      for (var k = 0; k < 4; k++) u.boxes.value[i * 4 + k] = b[k];
      u.sizes.value[i * 2] = b[4]; u.sizes.value[i * 2 + 1] = b[5];
    }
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

    var page = window.__tgvViz, fresh = data && Date.now() - received <= 1000;
    if (!page) return;
    var camera = page.camera && page.camera.c;
    var center = page.truckRenderer && page.truckRenderer.center;
    try { solids(page, center, !!fresh); } catch (error) { if (!frame.told) { frame.told = true; console.warn("FSD awareness shapes:", error); } }
    if (!fresh) return; // nothing fresh: draw nothing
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
