# The book: building locally

Published at <https://vitalyvorobyev.github.io/vision-guidance/> by `.github/workflows/book-pages.yml` on pushes to `main`.

- Build: `mdbook build book` (needs `mdbook` 0.4.52 and `mdbook-katex` 0.9.4; `mdbook-linkcheck` 0.7.7 for the link check). HTML goes to `book/book/html/`.
- Live demos (chapters 3 and 5): build them first with `book/build-demos.sh` (needs `rustup target add wasm32-unknown-unknown` and `wasm-pack` 0.15.1), then `mdbook serve book`, since the demos need HTTP. Without that step the book builds and the demo areas say "live demo not built".
- Parity: `book/check-demo-parity.sh` (needs Node) checks the WebAssembly results against the native runner; the CI `book` job and the Pages workflow both run it.
- Figures: `book/scripts/make_figures*.py` regenerate the SVG figures from measured values.
