# Basestation Frontend

## Frontend only (offline / no ROS2)

This branch supports running the UI without Django or ROS2 backends.

`.env.development` sets `VITE_OFFLINE=true`, which bypasses PIN auth and serves static mock camera feeds.

```bash
cd basestationproject/frontend
npm install
npm run dev
```

Open **http://localhost:3000/** (Cameras: `/cameras`).

To talk to real backends again, set `VITE_OFFLINE=false` (or remove it) and restart `npm run dev`.

---

# React + Vite

This template provides a minimal setup to get React working in Vite with HMR and some ESLint rules.

Currently, two official plugins are available:

- [@vitejs/plugin-react](https://github.com/vitejs/vite-plugin-react/blob/main/packages/plugin-react) uses [Babel](https://babeljs.io/) for Fast Refresh
- [@vitejs/plugin-react-swc](https://github.com/vitejs/vite-plugin-react/blob/main/packages/plugin-react-swc) uses [SWC](https://swc.rs/) for Fast Refresh

## Expanding the ESLint configuration

If you are developing a production application, we recommend using TypeScript with type-aware lint rules enabled. Check out the [TS template](https://github.com/vitejs/vite/tree/main/packages/create-vite/template-react-ts) for information on how to integrate TypeScript and [`typescript-eslint`](https://typescript-eslint.io) in your project.
