# AGENTS.md

- Keep the Node.js, Express, Socket.IO, and UDP bridge in `server/server.js`. The dashboard uses vanilla HTML, CSS, JavaScript modules, and Chart.js.
- Preserve Socket.IO events, firmware UDP command names, JSON field names, wheel ordering, and units. Coordinate changes with the MCU workspace.
- Keep UDP reconnection and signal cleanup functional. Treat telemetry and log fields as untrusted data when rendering them.
- Keep DOM updates bounded and batched. Respect existing component IDs, dashboard controls, and theme variables.
- Use English for interface text, diagnostics, and comments. Run installs, the server, or browser tests only when requested.
