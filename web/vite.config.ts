import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";
import tailwindcss from "@tailwindcss/vite";

const server = process.env.VG_SERVER_URL ?? "http://127.0.0.1:8787";

export default defineConfig({
  plugins: [react(), tailwindcss()],
  clearScreen: false,
  server: {
    port: 5174,
    proxy: {
      "/api": {
        target: server,
        changeOrigin: true,
      },
    },
  },
  build: {
    target: "es2021",
    sourcemap: true,
    license: { fileName: "THIRD-PARTY-LICENSES.md" },
  },
});
