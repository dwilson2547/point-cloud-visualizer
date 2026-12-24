---
title: JetStream PullConfig default silently stalls read-only consumers at 1000 messages
date: 2026-12-24
tags: nats,jetstream,rust,pipeline,gotcha
---

async-nats jetstream::consumer::pull::Config::default() sets ack_policy: AckPolicy::Explicit with max_ack_pending: 1000. Any ephemeral read-only pull consumer (such as a post-processing pipeline reading RIG_PLACED or RIG_RAW) that iterates messages without acking them silently stops receiving after 1,000 messages with no error, truncating recordings longer than ~100 s at 10 Hz. Rule: explicitly set ack_policy: AckPolicy::None on read-only replay/pipeline consumers (as in crates/pcv-scene-server/src/pipeline.rs and crates/pcv-mapper/src/main.rs).
