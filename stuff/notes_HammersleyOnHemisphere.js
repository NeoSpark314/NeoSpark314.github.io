// Interactive images for the notes on Hammersley points on the hemisphere.
(function () {
  "use strict";

  function radicalInverse(bits) {
    bits = ((bits << 16) | (bits >>> 16)) >>> 0;
    bits = (((bits & 0x55555555) << 1) | ((bits & 0xAAAAAAAA) >>> 1)) >>> 0;
    bits = (((bits & 0x33333333) << 2) | ((bits & 0xCCCCCCCC) >>> 2)) >>> 0;
    bits = (((bits & 0x0F0F0F0F) << 4) | ((bits & 0xF0F0F0F0) >>> 4)) >>> 0;
    bits = (((bits & 0x00FF00FF) << 8) | ((bits & 0xFF00FF00) >>> 8)) >>> 0;
    return bits / 0x100000000;
  }

  function readCount(input) {
    var n = parseInt(input.value, 10);
    return n > 0 ? Math.min(n, 2048) : 0;
  }

  // The point set in the unit square.
  function init2d() {
    var canvas = document.getElementById("canvas-Hammersley2d");
    var input = document.getElementById("input-Hammersley2d-numPoints");
    var ctx = canvas.getContext("2d");

    function line(x0, y0, x1, y1) {
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
    }

    function draw() {
      var n = readCount(input), size = canvas.width, border = size / 32;
      var len = size - 2 * border, bottom = size - border, i, radius;
      if (!n) return;
      ctx.clearRect(0, 0, size, size);
      if (n <= 64) {
        ctx.strokeStyle = "lightgray";
        ctx.beginPath();
        for (i = 1; i < n; i++) {
          line(border + i / n * len, bottom, border + i / n * len, border);
          line(border, bottom - i / n * len, size - border, bottom - i / n * len);
        }
        ctx.stroke();
      }
      ctx.strokeStyle = "black";
      ctx.beginPath();
      line(border - size / 64, bottom, size - border, bottom);
      line(border, bottom + size / 64, border, border);
      ctx.stroke();
      radius = Math.max(1, size / (16 * Math.sqrt(n)));
      ctx.fillStyle = "#0088CC";
      for (i = 0; i < n; i++) {
        ctx.beginPath();
        ctx.arc(border + i / n * len, bottom - radicalInverse(i) * len, radius, 0, 2 * Math.PI);
        ctx.fill();
      }
    }

    input.addEventListener("input", draw);
    draw();
  }

  // The points on the hemisphere, ray cast per pixel. The camera looks at the
  // origin, y is up and the light comes from (1, 1, 1).
  function initHemisphere() {
    var canvas = document.getElementById("canvas-HammersleyOnHemisphere");
    var input = document.getElementById("input-HammersleyOnSphere-numPoints");
    var mapping = document.getElementById("input-HammersleyOnSphere-mapping");
    var ctx = canvas.getContext("2d");
    var DISTANCE = 3, TAN_HALF_FOV = Math.tan(Math.PI / 8), LIGHT = 1 / Math.sqrt(3);
    var theta = Math.PI / 4, phi = Math.PI / 2, points = [], radius = 0, last = null, pending = false;

    // Twice the resolution for smooth edges.
    canvas.style.width = canvas.width + "px";
    canvas.style.height = canvas.height + "px";
    var size = canvas.width *= 2;
    canvas.height = size;
    var image = ctx.createImageData(size, size), depth = new Float32Array(size * size);

    function updatePoints() {
      var n = readCount(input), i, u, a, cosTheta, sinTheta;
      if (!n) return;
      points = [];
      radius = Math.max(0.02, 0.125 / Math.sqrt(n));
      for (i = 0; i < n; i++) {
        u = i / n;
        a = 2 * Math.PI * radicalInverse(i);
        cosTheta = mapping.selectedIndex === 0 ? 1 - u : Math.sqrt(1 - u);
        sinTheta = Math.sqrt(1 - cosTheta * cosTheta);
        points.push([Math.cos(a) * sinTheta, cosTheta, Math.sin(a) * sinTheta]);
      }
      requestDraw();
    }

    function draw() {
      var st = Math.sin(theta), ct = Math.cos(theta), sp = Math.sin(phi), cp = Math.cos(phi);
      // Camera position and the axes back, right and up.
      var bx = cp * st, by = ct, bz = sp * st;
      var ox = DISTANCE * bx, oy = DISTANCE * by, oz = DISTANCE * bz;
      var rx = sp, rz = -cp;
      var ux = by * rz, uy = bz * rx - bx * rz, uz = -by * rx;
      var data = image.data, scale = 2 * TAN_HALF_FOV / size;
      var x, y, k, sx, sy, dx, dy, dz, a, b, disc, t, px, py, pz, light;

      for (y = 0, k = 0; y < size; y++) {
        sy = TAN_HALF_FOV - (y + 0.5) * scale;
        for (x = 0; x < size; x++, k++) {
          sx = (x + 0.5) * scale - TAN_HALF_FOV;
          dx = sx * rx + sy * ux - bx;
          dy = sy * uy - by;
          dz = sx * rz + sy * uz - bz;
          depth[k] = Infinity;
          data[4 * k + 3] = 0;

          // Unit hemisphere, only the part above the ground.
          a = dx * dx + dy * dy + dz * dz;
          b = ox * dx + oy * dy + oz * dz;
          disc = b * b - a * (DISTANCE * DISTANCE - 1);
          if (disc > 0) {
            t = (-b - Math.sqrt(disc)) / a;
            px = ox + t * dx; py = oy + t * dy; pz = oz + t * dz;
            if (py >= 0) {
              light = Math.max(0, (px + py + pz) * LIGHT);
              depth[k] = t;
              data[4 * k] = 0;
              data[4 * k + 1] = 0x88 * light;
              data[4 * k + 2] = 0xCC * light;
              data[4 * k + 3] = 255;
              continue;
            }
          }
          // Ground plane.
          if (dy < 0) {
            t = -oy / dy;
            px = ox + t * dx; pz = oz + t * dz;
            if (Math.abs(px) <= 2 && Math.abs(pz) <= 2) {
              depth[k] = t;
              data[4 * k] = data[4 * k + 1] = data[4 * k + 2] = 128;
              data[4 * k + 3] = 255;
            }
          }
        }
      }

      // Points as small discs that are tested against the depth of the scene.
      points.forEach(function (p) {
        var z = DISTANCE - (p[0] * bx + p[1] * by + p[2] * bz);
        var cx = ((p[0] * rx + p[2] * rz) / z + TAN_HALF_FOV) / scale;
        var cy = (TAN_HALF_FOV - (p[0] * ux + p[1] * uy + p[2] * uz) / z) / scale;
        var r = radius / z / scale, x, y, k, h;
        for (y = Math.max(0, Math.ceil(cy - r)); y <= Math.min(size - 1, cy + r); y++) {
          for (x = Math.max(0, Math.ceil(cx - r)); x <= Math.min(size - 1, cx + r); x++) {
            h = 1 - ((x - cx) * (x - cx) + (y - cy) * (y - cy)) / (r * r);
            k = y * size + x;
            if (h >= 0 && z - radius * Math.sqrt(h) < depth[k]) {
              depth[k] = z - radius * Math.sqrt(h);
              data[4 * k] = data[4 * k + 3] = 255;
              data[4 * k + 1] = data[4 * k + 2] = 0;
            }
          }
        }
      });
      ctx.putImageData(image, 0, 0);
    }

    function requestDraw() {
      if (pending) return;
      pending = true;
      window.requestAnimationFrame(function () { pending = false; draw(); });
    }

    canvas.addEventListener("pointerdown", function (e) {
      last = [e.clientX, e.clientY];
      canvas.setPointerCapture(e.pointerId);
    });
    canvas.addEventListener("pointermove", function (e) {
      if (!last) return;
      theta = Math.min(Math.PI / 2.5, Math.max(0.01, theta + (last[1] - e.clientY) / 64));
      phi -= (last[0] - e.clientX) / 64;
      last = [e.clientX, e.clientY];
      requestDraw();
    });
    ["pointerup", "pointercancel"].forEach(function (name) {
      canvas.addEventListener(name, function () { last = null; });
    });
    input.addEventListener("input", updatePoints);
    mapping.addEventListener("change", updatePoints);
    updatePoints();
  }

  init2d();
  initHemisphere();
}());
