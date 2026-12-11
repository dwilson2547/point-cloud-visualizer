---
title: Live client dies on dev-server restarts; the vlp16 client cannot resume a session
date: 2026-12-11
tags: pcv,wsl2,vlp16,lidar
source: tools/point-cloud-visualizer/docs/protocol-v1.md
---

npm run dev is tsx watch: every edit under src/ bounces the server and closes all WebSockets, killing the running vlp16 client. The protocol has resume_session (server restores the session from its log and acks resume_from_sequence), but src/vlp16-client.ts only ever sends create_session, which the server rejects with 'Session ... already exists'. So a mid-capture bounce means continuing under a new session id (e.g. -p2) until the client gets a resume path. The durable log keeps every finished session viewable regardless. Source: tools/point-cloud-visualizer live bring-up session 2026-12-11.
