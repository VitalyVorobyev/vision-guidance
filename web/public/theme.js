// The theme chosen last, or the system's, before the page is drawn.
(function () {
  try {
    var stored = localStorage.getItem("vitavision-theme");
    var dark =
      stored === "dark" ||
      ((stored === null || stored === "system") && window.matchMedia("(prefers-color-scheme: dark)").matches);
    if (dark) document.documentElement.classList.add("dark");
  } catch (_) {}
})();
