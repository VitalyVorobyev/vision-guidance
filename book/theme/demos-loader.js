// Lazy loader for the book's live demos (docs/dev/adr/0011-wasm-demo-boundary.md).
// A page without a `.vg-demo` element does nothing here; a page with one loads the demo
// modules and the WebAssembly package only when the demo scrolls near the viewport.
(function () {
  "use strict";
  var nodes = document.querySelectorAll(".vg-demo[data-demo]");
  if (nodes.length === 0) return;

  // `path_to_root` is defined by mdBook on every page ("" for top-level chapters).
  var rootPath = typeof path_to_root === "string" ? path_to_root : "";
  var runtimeUrl = new URL(rootPath + "demos/runtime.js", document.baseURI).href;

  function start(el) {
    if (el.dataset.state) return;
    el.dataset.state = "loading";
    import(runtimeUrl)
      .then(function (rt) {
        return rt.mountDemo(el);
      })
      .catch(function (err) {
        el.dataset.state = "failed";
        var p = el.querySelector(".vg-demo-status") || el.appendChild(document.createElement("p"));
        p.className = "vg-demo-status vg-demo-error";
        p.textContent =
          "The live demo could not be loaded (" +
          (err && err.message ? err.message : err) +
          "). Demos need the book to be served over HTTP by a browser with ES modules and WebAssembly.";
      });
  }

  if (!("IntersectionObserver" in window)) {
    nodes.forEach(start);
    return;
  }
  var io = new IntersectionObserver(
    function (entries) {
      entries.forEach(function (e) {
        if (e.isIntersecting) {
          io.unobserve(e.target);
          start(e.target);
        }
      });
    },
    { rootMargin: "600px 0px" }
  );
  nodes.forEach(function (n) {
    io.observe(n);
  });
})();
