/* 触屏（手机/平板）上的相机取流。
 *
 * 为什么不用原来的 MJPEG <img>：
 *   iOS Safari 对 multipart/x-mixed-replace 支持很不稳，画面会在某一刻静默停住，
 *   而且 <img> 不会触发 error，所以前端无法察觉、只能靠刷新页面恢复。
 *
 * 这里的做法：每帧单独请求 /camera/<name>/snapshot，画到 canvas 上。
 *   - 每一帧都是独立请求 → 任何一帧失败都只是重试，不会永久卡死
 *   - 切换到后台暂停请求，回到前台自动恢复
 *   - 失败时指数退避，不会把树莓派打满
 *
 * 只在触屏设备上启用；桌面继续走原来的 MJPEG（更省请求）。
 */
(function () {
  "use strict";

  var touch = (navigator.maxTouchPoints || 0) > 0 ||
              (window.matchMedia && window.matchMedia("(pointer: coarse)").matches);
  if (!touch) return;

  var FPS = 12;
  var NAMES = ["head", "left", "right"];

  function sleep(ms) { return new Promise(function (r) { setTimeout(r, ms); }); }

  function drawFromBlob(ctx, canvas, blob) {
    return new Promise(function (resolve, reject) {
      // 优先 createImageBitmap（无闪烁）；不支持时退回 Image
      if (window.createImageBitmap) {
        createImageBitmap(blob).then(function (bmp) {
          if (canvas.width !== bmp.width) { canvas.width = bmp.width; canvas.height = bmp.height; }
          ctx.drawImage(bmp, 0, 0);
          if (bmp.close) bmp.close();
          resolve();
        }).catch(reject);
        return;
      }
      var url = URL.createObjectURL(blob);
      var im = new Image();
      im.onload = function () {
        if (canvas.width !== im.width) { canvas.width = im.width; canvas.height = im.height; }
        ctx.drawImage(im, 0, 0);
        URL.revokeObjectURL(url);
        resolve();
      };
      im.onerror = function () { URL.revokeObjectURL(url); reject(new Error("decode failed")); };
      im.src = url;
    });
  }

  function start(name) {
    var img = document.getElementById("cam-" + name);
    if (!img || img.dataset.resilient === "1") return;
    var host = img.parentElement;
    if (!host) return;
    img.dataset.resilient = "1";

    var canvas = document.createElement("canvas");
    canvas.className = "cam-canvas";
    canvas.width = 640;
    canvas.height = 480;
    host.appendChild(canvas);
    img.style.display = "none";

    var ctx = canvas.getContext("2d");
    var idle = false;
    var fails = 0;

    document.addEventListener("visibilitychange", function () {
      idle = document.hidden;
    });

    (async function loop() {
      while (true) {
        if (idle) { await sleep(500); continue; }
        var t0 = performance.now();
        try {
          var res = await fetch("/camera/" + name + "/snapshot?t=" + Date.now(),
                               { cache: "no-store" });
          if (!res.ok) throw new Error("HTTP " + res.status);
          await drawFromBlob(ctx, canvas, await res.blob());
          fails = 0;
          var spent = performance.now() - t0;
          await sleep(Math.max(0, 1000 / FPS - spent));
        } catch (err) {
          fails++;
          await sleep(Math.min(2000, 150 * fails));
        }
      }
    })();
  }

  /* 先探一下服务器有没有 snapshot 接口：老版本没有这个路由，
     这时必须原样保留 MJPEG <img>，否则手机上的画面会变成空白。 */
  async function hasSnapshotApi() {
    try {
      var r = await fetch("/camera/head/snapshot?t=" + Date.now(), { cache: "no-store" });
      return r.ok;
    } catch (e) {
      return false;
    }
  }

  async function boot() {
    if (!(await hasSnapshotApi())) return;   // 退回 MJPEG
    NAMES.forEach(start);
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", boot);
  } else {
    boot();
  }
})();
