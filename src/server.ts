import { randomUUID } from 'node:crypto';
import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { URL, fileURLToPath } from 'node:url';

import { WebSocketServer, type RawData, type WebSocket } from 'ws';

import {
  INGEST_ROLE,
  POINT_FORMAT,
  POINT_STRIDE_BYTES,
  PROTOCOL_VERSION,
  VIEWER_ROLE,
  makeError,
  parseClientMessage,
  type ChunkBootstrapMessage,
  type ChunkDeltaMessage,
  type ChunkDropMessage,
  type ChunkLodMessage,
  type ChunkUpdateMessage,
  type ConnectionRole,
  type PointBatchHeaderMessage,
  type Pose,
  type ServerMessage,
  type ViewerJoinMessage,
  type ViewerViewMessage,
} from './protocol.js';
import { ChunkStore, DurableBatchError, type ObservationFilter, type RebuildResult, DEFAULT_MAX_CHUNKS_PER_BATCH } from './chunk-store.js';
import { validatePoseCorrections } from './pose-corrections.js';
import { IggyHttpClient } from './iggy-http.js';
import { IggyConsumer } from './iggy-consumer.js';
import { replayLog, type LogRecord } from './batch-log.js';
import type { CreateSessionMessage } from './protocol.js';
import { RAW_IMU_FORMAT } from './protocol.js';
import { RawJournalWriter } from './raw-journal.js';
import { linkRecording } from './recordings.js';
import { RawCapture, RAW_CAPTURE_DEFAULTS } from './raw-capture.js';
import { OdomWorker } from './odom-worker.js';
import { isUnitQuaternion } from './dual-head-extrinsics.js';
import { PipelineRuns, PipelineRunError, stageRegistry } from './pipeline-runs.js';
import type { LaserCalibration } from './vlp32-calibration.js';
import {
  INGEST_FORMATS,
  INGEST_FORMAT_Q4,
  Q4_METERS,
  Q4_STRIDE_BYTES,
  SERVE_FORMATS,
  SERVE_FORMAT_Q8,
  Q8_STEPS,
  Q8_STRIDE_BYTES,
  encodeQ8Chunk,
  selectRows,
  worldPositions,
} from './point-formats.js';
import { SessionStore, type AcceptedBatch } from './session-store.js';
import {
  buildFrustum,
  frustumContainsPoint,
  selectChunkLevel,
  type Aabb,
  type Frustum,
  type LodLadder,
  type ViewCamera,
} from './lod-select.js';

interface ConnectionState {
  role: ConnectionRole;
  sessionId?: string;
  publisherId?: string;
  pendingBatchHeader?: PointBatchHeaderMessage;
  // Viewer-only, LOD mode (connected with ?lod=1): the level currently sent for each
  // chunk_key (so a view update sends just the diffs) and the last frustum (so live
  // refresh can re-evaluate a changed chunk against this viewer's current camera).
  lodMode?: boolean;
  sent?: Map<string, SentChunk>;
  frustum?: Frustum;
  lastViewAt?: number;
  filter?: ObservationFilter;
  // Served point format for this viewer's base layer (?fmt=; default xyz_rgb_i_v1).
  serveFormat?: string;
  // Live overlay: off, or culled to this viewer's frustum and capped per batch (0 = no cap).
  overlay: boolean;
  overlayMaxPoints: number;
  // Live-frame viewers ask for whole batches: skip the per-point frustum cull.
  overlayUnculled: boolean;
  // Raw capture mode (create_session with raw_capture): binary frames are sensor
  // packets, and this object owns spin assembly plus the odometry worker.
  rawCapture?: RawCapture;
  rawReplaced?: boolean; // the forwarder came back on another connection
}

// What an LOD viewer holds for one chunk: the level, the chunk version (fine voxel
// count) its content reflects, how many points it has, and the version at its last
// keyframe (a chunk that doubles since then gets a fresh keyframe so early voxel
// means, which move most, are re-sent).
interface SentChunk {
  level: number;
  version: number;
  count: number;
  keyframeVersion: number;
}

class StorageOperationError extends Error {
  constructor(message: string, options: ErrorOptions) {
    super(message, options);
    this.name = 'StorageOperationError';
  }
}

type ChunkCell = { chunkKey: string; chunkX: number; chunkY: number; chunkZ: number };

const port = parseIntegerEnv(process.env.PORT, 8080);
const maxPointsPerBatch = parseIntegerEnv(process.env.MAX_POINTS_PER_BATCH, 1_000_000);
const maxViewerBufferedBytes = parseIntegerEnv(process.env.MAX_VIEWER_BUFFERED_BYTES, 32 * 1024 * 1024);
const maxRetainedPoses = parseIntegerEnv(process.env.MAX_RETAINED_POSES, 64);
const chunkStore = new ChunkStore({
  rootDir: path.resolve(process.env.DATA_DIR ?? 'data'),
  chunkSizeMeters: parseFloatEnv(process.env.CHUNK_SIZE_METERS, 2),
  fuseVoxelMeters: parseFloatEnv(process.env.FUSE_VOXEL_METERS, 0.04),
  numLevels: parseIntegerEnv(process.env.LOD_LEVELS, 6),
  flushPointThreshold: parseIntegerEnv(process.env.FLUSH_POINT_THRESHOLD, 50_000),
  maxDirtyChunks: parseIntegerEnv(process.env.MAX_DIRTY_CHUNKS, 128),
  maxChunksPerBatch: parseIntegerEnv(process.env.MAX_CHUNKS_PER_BATCH, DEFAULT_MAX_CHUNKS_PER_BATCH),
  refuseToleranceM: process.env.REFUSE_TOLERANCE_M ? parseFloatEnv(process.env.REFUSE_TOLERANCE_M, 0.02) : undefined,
  sensorFov: {
    elevationMinDeg: parseSignedFloatEnv(process.env.SENSOR_ELEVATION_MIN_DEG, -15),
    elevationMaxDeg: parseSignedFloatEnv(process.env.SENSOR_ELEVATION_MAX_DEG, 15),
    maxRangeM: parseFloatEnv(process.env.SENSOR_MAX_RANGE_M, 100),
  },
  // Walker shell: points closer than this to the batch pose never fuse (0 disables;
  // ~1.0 for legacy publishers that stream unfiltered near returns).
  selfMinRangeM: parseFloatEnv(process.env.SELF_MIN_RANGE_M, 0),
});
const sessionStore = new SessionStore({ maxPointsPerBatch, maxRetainedPoses });
sessionStore.restoreSessions(chunkStore.loadSessions());
// Pipeline runs (P0-1/P0-2): stage-run records + the clean job runner. A run
// completing re-notifies viewers exactly like a rebuild — the ray mask is a
// serve-time artifact, so every viewer must re-fetch its chunks.
const pipelineRuns = new PipelineRuns({
  dataDir: path.resolve(process.env.DATA_DIR ?? 'data'),
  chunkStore,
  onRunDone: (sessionId) => {
    notifySessionRebuilt(sessionId, {
      batches: sessionStore.listSessions().find((s) => s.sessionId === sessionId)?.pointBatches ?? 0,
      chunks: 0,
      mode: 'unchanged',
    });
  },
});
const viewerSockets = new Map<string, Set<WebSocket>>();
const publisherSockets = new Map<string, WebSocket>();

// A raw capture belongs to its session and not to a connection: when the link breaks it goes
// on with what it has received, and the forwarder's next connection continues it with the
// same odometry. (Until 2026-12-23 a new connection threw away the spins still waiting and
// started again at the origin, on top of the map so far.)
interface LiveCapture {
  capture: RawCapture;
  config: string;
  ws: WebSocket | null; // of the forwarder, while it is connected
  finishing: boolean; // closed by the forwarder, still working through the backlog
  idle?: NodeJS.Timeout;
}
const liveCaptures = new Map<string, LiveCapture>();
const rawConnections = new WeakMap<WebSocket, ConnectionState>();
// How long a capture without a connection keeps its odometry worker, after its last spin.
const CAPTURE_IDLE_MS = 30 * 60_000;
// Per-viewer connection state, so the live-refresh tick can reach each LOD viewer's
// frustum + sent levels (the ws Set above only tracks membership).
const viewerStates = new Map<WebSocket, ConnectionState>();
// Chunk keys changed by ingest since the last refresh tick, per session. Coalesces a
// burst of batches into one re-send per chunk per tick.
const dirtyChunksBySession = new Map<string, Set<string>>();
const liveRefreshMs = parseIntegerEnv(process.env.LIVE_REFRESH_MS, 250);
// Incremental checkpoint: every tick, rewrite at most this many dirty chunk files so
// the replay-on-restart window stays short without ever stalling ingest for a full
// cache rewrite (see docs/batch-log.md).
const checkpointTickMs = parseIntegerEnv(process.env.CHECKPOINT_TICK_MS, 1000);
const checkpointChunksPerTick = parseIntegerEnv(process.env.CHECKPOINT_CHUNKS_PER_TICK, 8);
// off: raw captures are only recorded, for a server whose live map src/live-join.ts makes.
const rawOdometry = process.env.RAW_ODOMETRY ?? 'on';
if (rawOdometry !== 'on' && rawOdometry !== 'off') {
  throw new Error(`RAW_ODOMETRY must be "on" or "off", not "${rawOdometry}"`);
}
let shuttingDown = false;
const maxPayloadBytes = Math.max(64 * 1024, maxPointsPerBatch * POINT_STRIDE_BYTES);
// permessage-deflate on both roles (clients negotiate it; ws, browsers and the Python
// websockets library all do by default). Level 1: the payloads are integer-heavy once
// quantised and the win is in the format, so spend little CPU here.
const wsDeflate = (process.env.WS_DEFLATE ?? '1') !== '0'
  ? { zlibDeflateOptions: { level: 1 }, threshold: 1024, serverNoContextTakeover: true, clientNoContextTakeover: true }
  : false;
const ingestWss = new WebSocketServer({ noServer: true, maxPayload: maxPayloadBytes, perMessageDeflate: wsDeflate });
const viewerWss = new WebSocketServer({ noServer: true, maxPayload: 64 * 1024, perMessageDeflate: wsDeflate });

// Static viewer assets live in <project>/public. This module runs from <project>/src under tsx
// and from <project>/dist/src when compiled, so the project root is one or two levels up.
const moduleDir = path.dirname(fileURLToPath(import.meta.url));
const publicDir = path.resolve(moduleDir, path.basename(path.dirname(moduleDir)) === 'dist' ? '../..' : '..', 'public');
const STATIC_CONTENT_TYPES: Record<string, string> = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json',
  '.svg': 'image/svg+xml',
};

// Tells a capture rig that two addresses (cable and WiFi) are one server.
const instanceId = randomUUID();

const server = http.createServer(async (req, res) => {
  if (!req.url) {
    res.writeHead(400).end('Missing URL');
    return;
  }

  const url = new URL(req.url, `http://${req.headers.host ?? 'localhost'}`);

  if (url.pathname === '/healthz') {
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(
      JSON.stringify({
        ok: true,
        instance: instanceId,
        protocolVersion: PROTOCOL_VERSION,
        pointFormat: POINT_FORMAT,
        pointStrideBytes: POINT_STRIDE_BYTES,
        ingestFormats: Object.keys(INGEST_FORMATS),
        serveFormats: Object.keys(SERVE_FORMATS),
        wsDeflate: wsDeflate !== false,
        sessions: sessionStore.getSessionCount(),
        storage: chunkStore.getStorageSummary(),
      }),
    );
    return;
  }

  if (url.pathname === '/storage') {
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(JSON.stringify(chunkStore.getStorageSummary()));
    return;
  }

  if (url.pathname === '/sessions') {
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(
      JSON.stringify(
        sessionStore.listSessions().map((session) => ({
          sessionId: session.sessionId,
          publisherId: session.publisherId,
          startedAt: session.startedAt,
          lastSeenAt: session.lastSeenAt,
          closed: session.closed,
          totalPoints: session.totalPoints,
          pointBatches: session.pointBatches,
          lastSequence: session.lastSequence,
          lastPoseSequence: session.lastPoseSequence,
          log: chunkStore.getSessionLogSummary(session.sessionId),
        })),
      ),
    );
    return;
  }

  const chunkPathMatch = url.pathname.match(/^\/sessions\/([^/]+)\/chunks$/);
  if (chunkPathMatch) {
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(JSON.stringify(chunkStore.listSessionChunks(decodeURIComponent(chunkPathMatch[1]))));
    return;
  }

  const sessionResourceMatch = url.pathname.match(
    /^\/sessions\/([^/]+)\/(log|pose-corrections|rebuild|timeline|trim)$/,
  );
  if (sessionResourceMatch) {
    void handleSessionResource(
      req,
      res,
      url,
      decodeURIComponent(sessionResourceMatch[1]),
      sessionResourceMatch[2] as 'log' | 'pose-corrections' | 'rebuild' | 'timeline' | 'trim',
    );
    return;
  }

  // Pipeline runs (P0-1/P0-2, docs/pipeline-studio-ui-design.md):
  //   GET    /sessions/:id/runs            list runs (records + synthesized
  //                                       trim/align/legacy-mask status)
  //   GET    /pipeline/stages              the stage registry (labels, params)
  //   POST   /sessions/:id/runs            start a stage job {stage, params}
  //   GET    /sessions/:id/runs/:runId     one run (status polling)
  //   DELETE /sessions/:id/runs/:runId     delete a finished run record
  const stagesMatch = url.pathname.match(/^\/pipeline\/stages$/);
  if (stagesMatch && req.method === 'GET') {
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(JSON.stringify({ stages: stageRegistry() }));
    return;
  }
  // Finalize (P1-6): mark a live session closed from the UI — the same
  // semantics as the raw-capture close path (drain happens naturally: HTTP is
  // fire-and-forget after this).
  const finalizeMatch = url.pathname.match(/^\/sessions\/([^/]+)\/finalize$/);
  if (finalizeMatch && req.method === 'POST') {
    const sessionId = decodeURIComponent(finalizeMatch[1]);
    try {
      const session = sessionStore.markClosed(sessionId);
      runStorageOperation('persist closed session', () => {
        chunkStore.flushSession(sessionId);
        chunkStore.syncSession(session);
      });
      res.writeHead(200, { 'content-type': 'application/json' });
      res.end(JSON.stringify({ closed: sessionId }));
    } catch (error) {
      res.writeHead(404, { 'content-type': 'application/json' });
      res.end(JSON.stringify({ error: (error as Error).message }));
    }
    return;
  }
  // Export artifacts (P1-7): download a PLY an export run produced.
  const exportDownloadMatch = url.pathname.match(/^\/exports\/([A-Za-z0-9._-]+)$/);
  if (exportDownloadMatch && (req.method === 'GET' || req.method === 'HEAD')) {
    const fileName = exportDownloadMatch[1];
    const filePath = path.join(path.resolve(process.env.DATA_DIR ?? 'data'), 'exports', fileName);
    if (
      filePath === path.join(path.resolve(process.env.DATA_DIR ?? 'data'), 'exports', fileName) &&
      fs.existsSync(filePath) &&
      fs.statSync(filePath).isFile()
    ) {
      res.writeHead(200, {
        'content-type': 'application/octet-stream',
        'content-length': fs.statSync(filePath).size,
        'content-disposition': `attachment; filename="${fileName}"`,
      });
      if (req.method === 'HEAD') {
        res.end();
        return;
      }
      fs.createReadStream(filePath).pipe(res);
      return;
    }
    res.writeHead(404).end('Not found');
    return;
  }
  const runsListMatch = url.pathname.match(/^\/sessions\/([^/]+)\/runs$/);
  if (runsListMatch) {
    const sessionId = decodeURIComponent(runsListMatch[1]);
    if (req.method === 'GET') {
      res.writeHead(200, { 'content-type': 'application/json' });
      res.end(JSON.stringify({ runs: pipelineRuns.listRuns(sessionId) }));
      return;
    }
    if (req.method === 'POST') {
      try {
      const body = (await readJsonBody(req, 16 * 1024)) as { stage?: string; params?: Record<string, unknown> };
      if (typeof body.stage !== 'string') {
        res.writeHead(400, { 'content-type': 'application/json' });
        res.end(JSON.stringify({ error: 'body must name a stage' }));
        return;
      }
      try {
        const run = pipelineRuns.startRun(sessionId, body.stage, body.params ?? {});
        res.writeHead(202, { 'content-type': 'application/json' });
        res.end(JSON.stringify(run));
      } catch (error) {
        const status = error instanceof PipelineRunError ? error.statusCode : 500;
        res.writeHead(status, { 'content-type': 'application/json' });
        res.end(JSON.stringify({ error: (error as Error).message }));
      }
      } catch (error) {
        res.writeHead(400, { 'content-type': 'application/json' });
        res.end(JSON.stringify({ error: (error as Error).message }));
      }
      return;
    }
  }
  const runsItemMatch = url.pathname.match(/^\/sessions\/([^/]+)\/runs\/([^/]+)$/);
  if (runsItemMatch) {
    void handleRunItem(req, res, decodeURIComponent(runsItemMatch[1]), decodeURIComponent(runsItemMatch[2]));
    return;
  }

  if (serveStatic(req, res, url.pathname)) {
    return;
  }

  res.writeHead(404).end('Not found');
});

// Alignment-facing HTTP surface (see docs/alignment.md):
//   GET    /sessions/:id/log               the raw batch log, for the sidecar
//   GET    /sessions/:id/pose-corrections  the installed corrections, if any
//   PUT    /sessions/:id/pose-corrections  install corrections and rebuild the session
//   DELETE /sessions/:id/pose-corrections  remove corrections and rebuild from raw poses
//   POST   /sessions/:id/rebuild           re-fuse from the log under current poses
// Pipeline-run item routes: GET polls one run; DELETE removes a finished run's
// record (and the mask artifact when it was the last clean run).
async function handleRunItem(
  req: http.IncomingMessage,
  res: http.ServerResponse,
  sessionId: string,
  runId: string,
): Promise<void> {
  if (req.method === 'GET') {
    const run = pipelineRuns.getRun(sessionId, runId);
    if (!run) {
      res.writeHead(404, { 'content-type': 'application/json' });
      res.end(JSON.stringify({ error: `no run '${runId}' for session '${sessionId}'` }));
      return;
    }
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(JSON.stringify(run));
    return;
  }
  if (req.method === 'DELETE') {
    try {
      const deleted = pipelineRuns.deleteRun(sessionId, runId);
      if (!deleted) {
        res.writeHead(404, { 'content-type': 'application/json' });
        res.end(JSON.stringify({ error: `no run '${runId}' for session '${sessionId}'` }));
        return;
      }
    } catch (error) {
      const status = error instanceof PipelineRunError ? error.statusCode : 500;
      res.writeHead(status, { 'content-type': 'application/json' });
      res.end(JSON.stringify({ error: (error as Error).message }));
      return;
    }
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(JSON.stringify({ deleted: runId }));
    return;
  }
  if (req.method === 'POST') {
    // POST /sessions/:id/runs (list-level) starts a job; the item route only
    // supports GET/DELETE, so a POST here is a malformed run id at best.
    res.writeHead(405, { 'content-type': 'application/json' });
    res.end(JSON.stringify({ error: 'method not allowed on a run item' }));
    return;
  }
}

async function handleSessionResource(
  req: http.IncomingMessage,
  res: http.ServerResponse,
  url: URL,
  sessionId: string,
  resource: 'log' | 'pose-corrections' | 'rebuild' | 'timeline' | 'trim',
): Promise<void> {
  if (!sessionStore.hasSession(sessionId)) {
    res.writeHead(404, { 'content-type': 'application/json' });
    res.end(JSON.stringify({ error: `Unknown session ${sessionId}` }));
    return;
  }
  try {
    if (resource === 'log' && req.method === 'GET') {
      const logPath = chunkStore.sessionLogPath(sessionId);
      let stat: fs.Stats;
      try {
        stat = fs.statSync(logPath);
      } catch {
        res.writeHead(404).end('No batch log for this session');
        return;
      }
      // `Range: bytes=N-` lets the alignment sidecar fetch only what was appended
      // since its last pass. The end is pinned at the size seen here, so a record
      // appended mid-stream is not half-read.
      const range = req.headers.range?.match(/^bytes=(\d+)-$/);
      const start = range ? Number(range[1]) : 0;
      if (start > stat.size || (range && start === stat.size)) {
        res.writeHead(416, { 'content-range': `bytes */${stat.size}` }).end();
        return;
      }
      res.writeHead(range ? 206 : 200, {
        'content-type': 'application/octet-stream',
        'content-length': stat.size - start,
        'accept-ranges': 'bytes',
        ...(range ? { 'content-range': `bytes ${start}-${stat.size - 1}/${stat.size}` } : {}),
      });
      if (stat.size === start) {
        res.end();
        return;
      }
      fs.createReadStream(logPath, { start, end: stat.size - 1 }).pipe(res);
      return;
    }
    if (resource === 'timeline' && req.method === 'GET') {
      const logPath = chunkStore.sessionLogPath(sessionId);
      if (!fs.existsSync(logPath)) {
        res.writeHead(404).end('No batch log for this session');
        return;
      }
      const strideParam = Number.parseInt(url.searchParams.get('stride') ?? '4', 10);
      const stride = Number.isFinite(strideParam) ? Math.min(64, Math.max(1, strideParam)) : 4;
      const poses = chunkStore.getSessionTimelinePoses(sessionId);
      res.writeHead(200, { 'content-type': 'application/octet-stream' });
      const fileHeader = Buffer.allocUnsafe(8);
      fileHeader.writeUInt32LE(0x54564350, 0); // 'PCVT'
      fileHeader.writeUInt32LE(1, 4);
      res.write(fileHeader);
      replayLog(logPath, 0, (record) => {
        const format = record.header.point_format ?? POINT_FORMAT;
        const srcStride = format === INGEST_FORMAT_Q4 ? Q4_STRIDE_BYTES : POINT_STRIDE_BYTES;
        const total = Math.floor(record.payload.byteLength / srcStride);
        const count = Math.ceil(total / stride);
        const pose = poses.get(record.header.sequence) ?? record.header.pose;
        const batchBuf = Buffer.allocUnsafe(44 + count * Q4_STRIDE_BYTES);
        batchBuf.writeUInt32LE(record.header.sequence >>> 0, 0);
        batchBuf.writeDoubleLE(Date.parse(record.header.timestamp) || 0, 4);
        batchBuf.writeFloatLE(pose.translation_m[0], 12);
        batchBuf.writeFloatLE(pose.translation_m[1], 16);
        batchBuf.writeFloatLE(pose.translation_m[2], 20);
        batchBuf.writeFloatLE(pose.rotation_xyzw[0], 24);
        batchBuf.writeFloatLE(pose.rotation_xyzw[1], 28);
        batchBuf.writeFloatLE(pose.rotation_xyzw[2], 32);
        batchBuf.writeFloatLE(pose.rotation_xyzw[3], 36);
        batchBuf.writeUInt32LE(count >>> 0, 40);
        let outOffset = 44;
        if (format === INGEST_FORMAT_Q4) {
          for (let i = 0; i < total; i += stride) {
            const src = i * Q4_STRIDE_BYTES;
            record.payload.copy(batchBuf, outOffset, src, src + Q4_STRIDE_BYTES);
            outOffset += Q4_STRIDE_BYTES;
          }
        } else {
          for (let i = 0; i < total; i += stride) {
            const src = i * POINT_STRIDE_BYTES;
            const qx = Math.max(-32768, Math.min(32767, Math.round(record.payload.readFloatLE(src) / Q4_METERS)));
            const qy = Math.max(-32768, Math.min(32767, Math.round(record.payload.readFloatLE(src + 4) / Q4_METERS)));
            const qz = Math.max(-32768, Math.min(32767, Math.round(record.payload.readFloatLE(src + 8) / Q4_METERS)));
            batchBuf.writeInt16LE(qx, outOffset);
            batchBuf.writeInt16LE(qy, outOffset + 2);
            batchBuf.writeInt16LE(qz, outOffset + 4);
            batchBuf[outOffset + 6] = record.payload.readUInt16LE(src + 15) >> 8;
            outOffset += Q4_STRIDE_BYTES;
          }
        }
        res.write(batchBuf);
      });
      res.end();
      return;
    }
    if (resource === 'pose-corrections' && req.method === 'GET') {
      const corrections = chunkStore.getPoseCorrections(sessionId);
      res.writeHead(corrections ? 200 : 404, { 'content-type': 'application/json' });
      res.end(JSON.stringify(corrections ?? { error: 'No pose corrections installed' }));
      return;
    }
    if (resource === 'trim' && req.method === 'GET') {
      const trim = chunkStore.getSessionTrim(sessionId);
      res.writeHead(trim ? 200 : 404, { 'content-type': 'application/json' });
      res.end(JSON.stringify(trim ? { session_id: sessionId, ...trim } : { error: 'No trim installed' }));
      return;
    }
    let rebuilt: RebuildResult;
    if (resource === 'pose-corrections' && req.method === 'PUT') {
      const body = await readJsonBody(req, 64 * 1024 * 1024);
      const corrections = validatePoseCorrections(body, sessionId);
      rebuilt = chunkStore.setPoseCorrections(sessionId, corrections);
    } else if (resource === 'pose-corrections' && req.method === 'DELETE') {
      rebuilt = chunkStore.setPoseCorrections(sessionId, null);
    } else if (resource === 'trim' && req.method === 'PUT') {
      const body = (await readJsonBody(req, 64 * 1024)) as Record<string, unknown>;
      const minSeq = body?.min_sequence;
      const maxSeq = body?.max_sequence;
      if (minSeq !== undefined && (typeof minSeq !== 'number' || !Number.isInteger(minSeq) || minSeq < 0)) {
        throw new Error('trim.min_sequence must be a non-negative integer');
      }
      if (maxSeq !== undefined && (typeof maxSeq !== 'number' || !Number.isInteger(maxSeq) || maxSeq < 0)) {
        throw new Error('trim.max_sequence must be a non-negative integer');
      }
      if (minSeq !== undefined && maxSeq !== undefined && minSeq > maxSeq) {
        throw new Error('trim.min_sequence must be <= trim.max_sequence');
      }
      rebuilt = chunkStore.setSessionTrim(sessionId, {
        ...(minSeq !== undefined ? { min_sequence: minSeq } : {}),
        ...(maxSeq !== undefined ? { max_sequence: maxSeq } : {}),
      });
    } else if (resource === 'trim' && req.method === 'DELETE') {
      rebuilt = chunkStore.setSessionTrim(sessionId, null);
    } else if (resource === 'rebuild' && req.method === 'POST') {
      rebuilt = chunkStore.rebuildSession(sessionId);
    } else {
      res.writeHead(405).end('Method not allowed');
      return;
    }
    notifySessionRebuilt(sessionId, rebuilt);
    res.writeHead(200, { 'content-type': 'application/json' });
    res.end(JSON.stringify({ session_id: sessionId, ...rebuilt }));
  } catch (error) {
    res.writeHead(400, { 'content-type': 'application/json' });
    res.end(JSON.stringify({ error: getErrorMessage(error) }));
  }
}

function readJsonBody(req: http.IncomingMessage, limitBytes: number): Promise<unknown> {
  return new Promise((resolve, reject) => {
    const chunks: Buffer[] = [];
    let received = 0;
    req.on('data', (chunk: Buffer) => {
      received += chunk.byteLength;
      if (received > limitBytes) {
        reject(new Error(`Request body exceeds ${limitBytes} bytes`));
        req.destroy();
        return;
      }
      chunks.push(chunk);
    });
    req.on('end', () => {
      try {
        resolve(JSON.parse(Buffer.concat(chunks).toString('utf8')));
      } catch (error) {
        reject(error);
      }
    });
    req.on('error', reject);
  });
}

// After a rebuild every viewer of the session holds stale data: tell them to clear,
// forget what was sent to LOD viewers, and mark every chunk dirty so the refresh tick
// re-sends the visible base layer against each viewer's current camera.
function notifySessionRebuilt(sessionId: string, rebuilt: RebuildResult): void {
  const viewers = viewerSockets.get(sessionId);
  if (viewers) {
    for (const ws of viewers) {
      viewerStates.get(ws)?.sent?.clear();
      send(ws, { type: 'session_rebuilt', session_id: sessionId, ...rebuilt });
    }
  }
  markChunksDirty(
    sessionId,
    chunkStore.listSessionChunkKeys(sessionId).map((cell) => cell.chunkKey),
  );
}

function serveStatic(req: http.IncomingMessage, res: http.ServerResponse, pathname: string): boolean {
  if (req.method !== 'GET' && req.method !== 'HEAD') {
    return false;
  }
  const relative = pathname === '/' ? 'index.html' : decodeURIComponent(pathname.replace(/^\/+/, ''));
  const filePath = path.resolve(publicDir, relative);
  // Path-traversal guard: the resolved path must stay inside publicDir.
  if (filePath !== publicDir && !filePath.startsWith(publicDir + path.sep)) {
    return false;
  }
  let stat: fs.Stats;
  try {
    stat = fs.statSync(filePath);
  } catch {
    return false;
  }
  if (!stat.isFile()) {
    return false;
  }
  const contentType = STATIC_CONTENT_TYPES[path.extname(filePath).toLowerCase()] ?? 'application/octet-stream';
  res.writeHead(200, { 'content-type': contentType, 'content-length': stat.size });
  if (req.method === 'HEAD') {
    res.end();
    return true;
  }
  fs.createReadStream(filePath).pipe(res);
  return true;
}

server.on('upgrade', (req, socket, head) => {
  if (!req.url) {
    socket.destroy();
    return;
  }

  const url = new URL(req.url, `http://${req.headers.host ?? 'localhost'}`);
  if (url.pathname === '/ws/ingest') {
    ingestWss.handleUpgrade(req, socket, head, (ws) => {
      configureIngestSocket(ws);
    });
    return;
  }

  if (url.pathname === '/ws/view') {
    const lodMode = url.searchParams.get('lod') === '1';
    const fmt = url.searchParams.get('fmt') ?? POINT_FORMAT;
    if (!(fmt in SERVE_FORMATS)) {
      socket.destroy();
      return;
    }
    viewerWss.handleUpgrade(req, socket, head, (ws) => {
      configureViewerSocket(ws, url.searchParams.get('session_id') ?? undefined, lodMode, fmt);
    });
    return;
  }

  socket.destroy();
});

function configureIngestSocket(ws: WebSocket): void {
  const state: ConnectionState = { role: INGEST_ROLE, overlay: false, overlayMaxPoints: 0, overlayUnculled: false };
  rawConnections.set(ws, state);
  ws.on('error', (error) => {
    console.error(`Ingest WebSocket error: ${error.message}`);
  });

  ws.on('message', (data, isBinary) => {
    if (shuttingDown) {
      return;
    }
    try {
      if (isBinary) {
        if (state.rawCapture) {
          addRawFrame(ws, state.rawCapture, state.sessionId!, normalizeRawData(data));
          return;
        }
        // What a connection that was replaced by a newer one still had under way.
        if (state.rawReplaced) return;
        handlePointBatchBinary(ws, state, data);
        return;
      }
      handleIngestText(ws, state, data.toString());
    } catch (error) {
      if (error instanceof DurableBatchError || error instanceof StorageOperationError) {
        failFastOnStorageError(ws, error);
        return;
      }
      send(ws, makeError('protocol_error', getErrorMessage(error), true, state.sessionId));
    }
  });
  ws.on('close', () => {
    if (state.rawCapture) leaveCapture(ws, state.sessionId!);
    if (state.sessionId && publisherSockets.get(state.sessionId) === ws) {
      publisherSockets.delete(state.sessionId);
    }
  });
}

function handleIngestText(ws: WebSocket, state: ConnectionState, payload: string): void {
  const message = parseClientMessage(payload);

  if (state.rawCapture && message.type !== 'create_session' && message.type !== 'close_session') {
    // A raw capture connection forwards packets; the server is the pose producer.
    throw new Error(`${message.type} is not valid on a raw capture connection`);
  }

  switch (message.type) {
    case 'create_session': {
      requireUnboundPublisher(state);
      const session = sessionStore.createSession(message);
      runStorageOperation('persist created session', () => chunkStore.syncSession(session));
      state.sessionId = session.sessionId;
      state.publisherId = session.publisherId;
      publisherSockets.set(session.sessionId, ws);
      if (message.raw_capture) {
        state.rawCapture = joinCapture(ws, message.raw_capture, session);
      }
      send(ws, {
        type: 'session_ack',
        session_id: session.sessionId,
        accepted: true,
        server_sequence: session.lastSequence,
        resume_from_sequence: session.lastSequence + 1,
        ...(state.rawCapture ? { received_frames: state.rawCapture.receivedFrames } : {}),
        viewer_endpoint: `/ws/view?session_id=${encodeURIComponent(session.sessionId)}`,
      });
      return;
    }
    case 'resume_session': {
      requireUnboundPublisher(state);
      if (message.raw_capture) {
        const live = liveCaptures.get(message.session_id);
        if (live?.finishing) throw new Error(`Session ${message.session_id} is being finished`);
        if (live && sessionStore.publisherOf(message.session_id) === message.publisher_id) {
          // The forwarder notices a dead link before this side does.
          replaceConnection(message.session_id, live);
        }
      }
      if (publisherSockets.has(message.session_id)) {
        throw new Error(`Session ${message.session_id} already has an active publisher`);
      }
      const session = sessionStore.resumeSession(message);
      runStorageOperation('persist resumed session', () => chunkStore.syncSession(session));
      state.sessionId = session.sessionId;
      state.publisherId = session.publisherId;
      publisherSockets.set(session.sessionId, ws);
      if (message.raw_capture) {
        // The forwarder reconnecting: on with the capture it left, or after a restart of
        // this server a new one that appends to the same recording (src/raw-journal.ts).
        state.rawCapture = joinCapture(ws, message.raw_capture, session);
      }
      send(ws, {
        type: 'session_ack',
        session_id: session.sessionId,
        accepted: true,
        server_sequence: session.lastSequence,
        resume_from_sequence: session.lastSequence + 1,
        ...(state.rawCapture ? { received_frames: state.rawCapture.receivedFrames } : {}),
        viewer_endpoint: `/ws/view?session_id=${encodeURIComponent(session.sessionId)}`,
      });
      return;
    }
    case 'pose_update': {
      requireBoundPublisher(state, message.session_id, message.publisher_id);
      const session = sessionStore.applyPoseUpdate(message);
      runStorageOperation('persist pose sequence', () => chunkStore.syncSession(session));
      state.sessionId = message.session_id;
      state.publisherId = message.publisher_id;
      return;
    }
    case 'point_batch_header': {
      requireBoundPublisher(state, message.session_id, message.publisher_id);
      if (state.pendingBatchHeader) {
        throw new Error('Received point_batch_header while previous batch is still pending');
      }
      if (!(message.point_format in INGEST_FORMATS)) {
        throw new Error(`Unsupported point format ${message.point_format}`);
      }
      if (message.encoding !== 'binary_le' || message.compression !== 'none') {
        throw new Error('Unsupported batch encoding or compression');
      }
      state.sessionId = message.session_id;
      state.publisherId = message.publisher_id;
      state.pendingBatchHeader = message;
      return;
    }
    case 'close_session': {
      requireBoundPublisher(state, message.session_id, message.publisher_id);
      if (state.rawCapture) {
        // The server owns the raw capture's sequence space, so it closes
        // authoritatively: drain the queued spins first (the forwarder cannot know
        // the final sequence while spins are in the worker round-trip), then mark
        // the session closed like the pub/sub inlet does.
        const capture = state.rawCapture;
        state.rawCapture = undefined;
        const live = liveCaptures.get(message.session_id);
        if (live) live.finishing = true;
        send(ws, { type: 'close_ack', session_id: message.session_id, received_frames: capture.receivedFrames });
        void capture.drain().then(
          () => {
            capture.close();
            liveCaptures.delete(message.session_id);
            const session = sessionStore.markClosed(message.session_id);
            runStorageOperation('persist closed session', () => {
              chunkStore.flushSession(message.session_id);
              chunkStore.syncSession(session);
            });
          },
          (error: unknown) => {
            console.error(`raw capture ${message.session_id} close: ${getErrorMessage(error)}`);
          },
        );
        state.pendingBatchHeader = undefined;
        return;
      }
      const session = sessionStore.closeSession(message.session_id, message.publisher_id, message.sequence);
      runStorageOperation('persist closed session', () => {
        chunkStore.flushSession(message.session_id);
        chunkStore.syncSession(session);
      });
      state.pendingBatchHeader = undefined;
      return;
    }
    case 'viewer_join':
      throw new Error('viewer_join is only valid on /ws/view');
  }
}

function handlePointBatchBinary(ws: WebSocket, state: ConnectionState, data: RawData): void {
  if (!state.pendingBatchHeader) {
    throw new Error('Received binary payload without a preceding point_batch_header');
  }

  const payload = normalizeRawData(data);
  const { header } = { header: state.pendingBatchHeader };
  state.pendingBatchHeader = undefined;
  acceptPointBatch(ws, header, payload);
}

// The durable accept path shared by publisher batches, the raw capture inlet and the
// Iggy consumer: validate against the session, log + fuse durably, fan out, ack.
function acceptPointBatch(ws: WebSocket | null, header: PointBatchHeaderMessage, payload: Buffer): void {
  const accepted = sessionStore.preparePointBatch(header, payload);
  const nextSession = {
    ...accepted.session,
    pointBatches: accepted.session.pointBatches + 1,
    totalPoints: accepted.session.totalPoints + accepted.header.point_count,
    lastSequence: accepted.header.sequence,
    lastSeenAt: accepted.header.timestamp,
  };
  const { touchedKeys, pose } = chunkStore.storeAcceptedBatchDurably(accepted, nextSession);
  sessionStore.commitPointBatch(accepted);
  fanOutAccepted(accepted, touchedKeys, pose);

  if (!ws) return;
  send(ws, {
    type: 'point_batch_ack',
    session_id: accepted.session.sessionId,
    sequence: accepted.header.sequence,
    accepted_points: accepted.header.point_count,
    rejected_points: 0,
  });
}

// ------------------------------------------------------------------ raw capture

// The capture of this session, for the connection that starts or continues it.
function joinCapture(
  ws: WebSocket,
  config: NonNullable<CreateSessionMessage['raw_capture']>,
  session: { sessionId: string; publisherId: string; lastSequence: number },
): RawCapture {
  const { sessionId } = session;
  const wanted = JSON.stringify(config);
  const known = liveCaptures.get(sessionId);
  if (known) {
    if (known.config !== wanted) {
      throw new Error(`raw journal of ${sessionId}: resumed with a different raw_capture config (had ${known.config}, got ${wanted})`);
    }
    clearTimeout(known.idle);
    known.ws = ws;
    return known.capture;
  }
  const live: LiveCapture = {
    capture: createRawCapture(config, session, () => live.ws),
    config: wanted,
    ws,
    finishing: false,
  };
  liveCaptures.set(sessionId, live);
  return live.capture;
}

function replaceConnection(sessionId: string, live: LiveCapture): void {
  const old = live.ws;
  if (!old) return;
  live.ws = null;
  const state = rawConnections.get(old);
  if (state) {
    state.rawCapture = undefined;
    state.rawReplaced = true;
  }
  if (publisherSockets.get(sessionId) === old) publisherSockets.delete(sessionId);
  old.terminate();
}

// The connection is gone; the capture works on, and waits for the next one.
function leaveCapture(ws: WebSocket, sessionId: string): void {
  const live = liveCaptures.get(sessionId);
  if (!live || live.ws !== ws || live.finishing) return;
  live.ws = null;
  void live.capture.drain().then(() => {
    if (live.ws || live.finishing || liveCaptures.get(sessionId) !== live) return;
    clearTimeout(live.idle);
    live.idle = setTimeout(() => {
      if (live.ws || live.finishing) return;
      live.capture.close();
      liveCaptures.delete(sessionId);
    }, CAPTURE_IDLE_MS).unref();
  });
}

// A frame that could not be written to the recording must stay with the forwarder. Breaking
// the connection does that: it resumes with the number of frames that did get there.
function addRawFrame(ws: WebSocket, capture: RawCapture, sessionId: string, frame: Buffer): void {
  try {
    capture.addFrame(frame);
  } catch (error) {
    console.error(`raw capture ${sessionId}: could not record a frame: ${getErrorMessage(error)}`);
    const live = liveCaptures.get(sessionId);
    if (live) replaceConnection(sessionId, live);
    ws.terminate();
  }
}

// Builds a raw capture: spin assembly + the odometry worker (neither when
// RAW_ODOMETRY is off), wired to the same session operations the publisher protocol uses.
// The default worker command points at the repo's kiss-icp venv; ODOM_WORKER_PYTHON or a
// per-session worker_command override it (tests use the latter with a stub).
function createRawCapture(
  config: CreateSessionMessage['raw_capture'],
  session: { sessionId: string; publisherId: string; lastSequence: number },
  connection: () => WebSocket | null,
): RawCapture {
  if (!config || config.sensor !== 'vlp16') {
    throw new Error('raw_capture sensor must be "vlp16"');
  }
  if (config.imu && config.imu.format !== RAW_IMU_FORMAT) {
    throw new Error(`raw_capture imu format must be "${RAW_IMU_FORMAT}"`);
  }
  const lidarFromImuXyzw = config.imu?.lidar_from_imu_xyzw;
  if (lidarFromImuXyzw !== undefined && !isUnitQuaternion(lidarFromImuXyzw)) {
    throw new Error('raw_capture imu.lidar_from_imu_xyzw must be a unit quaternion [x, y, z, w]');
  }
  if (config.odometry?.imu_deskew && !config.imu) {
    throw new Error('raw_capture odometry.imu_deskew requires raw_capture.imu');
  }
  if (config.odometry?.imu_gravity && !config.imu) {
    throw new Error('raw_capture odometry.imu_gravity requires raw_capture.imu');
  }
  const calibration = validateWireCalibration(config.calibration?.lasers);
  const odometry = config.odometry ?? {};
  // The raw journal records every received frame losslessly (src/raw-journal.ts)
  // so the capture can be replayed offline (scripts/replay-raw-capture.ts).
  const journal = new RawJournalWriter(chunkStore.sessionRawJournalPath(session.sessionId), {
    create_raw_capture: config as unknown as Record<string, unknown>,
    tagged: Boolean(config.imu),
  });
  // Its name in the recordings folder (docs/recordings.md), unless it is an old one being replayed. The capture
  // goes on without one.
  if (process.env.RECORDINGS_DIR && session.publisherId !== 'raw-replay') {
    try {
      linkRecording(chunkStore.sessionRawJournalPath(session.sessionId), session.sessionId, process.env.RECORDINGS_DIR);
    } catch (error) {
      console.error(`recordings folder: ${session.sessionId} is not in it: ${(error as Error).message}`);
    }
  }
  const command =
    odometry.worker_command ??
    [process.env.ODOM_WORKER_PYTHON ?? 'clients/kiss-icp/.venv/bin/python', '-m', 'pcv_kiss_icp.odom_worker'];
  const cwd = odometry.worker_cwd ?? path.resolve('clients/kiss-icp');
  const imuDeskew = config.imu && odometry.imu_deskew
    ? {
        // raw_capture config keys are snake_case (wire format); the worker bridge
        // interface is camelCase — map explicitly, optional props hide mismatches.
        yawAxis: odometry.imu_deskew.yaw_axis ?? 'z',
        sign: odometry.imu_deskew.sign ?? 1,
        offsetUs: odometry.imu_deskew.offset_us ?? 0,
        ...(odometry.imu_deskew.bias_tau_ms !== undefined
          ? { biasTauMs: odometry.imu_deskew.bias_tau_ms }
          : {}),
        ...(odometry.imu_deskew.bias_stationary_rad_s !== undefined
          ? { biasStationaryRadS: odometry.imu_deskew.bias_stationary_rad_s }
          : {}),
      }
    : undefined;
  const imuGravity = config.imu && odometry.imu_gravity
    ? { timeConstantMs: odometry.imu_gravity.time_constant_ms ?? 1500 }
    : undefined;
  const worker = rawOdometry === 'off' ? null : new OdomWorker(command, {
    cwd,
    minRange: odometry.min_range ?? RAW_CAPTURE_DEFAULTS.minRange,
    maxRange: odometry.max_range ?? RAW_CAPTURE_DEFAULTS.maxRange,
    voxelSize: odometry.voxel_size,
    ...(imuDeskew ? { imuDeskew } : {}),
    ...(imuGravity ? { imuGravity } : {}),
    ...(lidarFromImuXyzw ? { lidarFromImuXyzw } : {}),
  });
  return new RawCapture({
    sessionId: session.sessionId,
    publisherId: session.publisherId,
    lastSequence: session.lastSequence,
    calibration,
    minimumPoints: odometry.minimum_points ?? RAW_CAPTURE_DEFAULTS.minimumPoints,
    worker,
    ...(config.imu ? { imuLogPath: chunkStore.sessionImuLogPath(session.sessionId) } : {}),
    journal,
    hooks: {
      applyPose: (message) => {
        const updated = sessionStore.applyPoseUpdate(message);
        runStorageOperation('persist pose sequence', () => chunkStore.syncSession(updated));
      },
      acceptBatch: (header, payload) => acceptPointBatch(connection(), header, payload),
      recording: () => {
        sessionStore.touch(session.sessionId);
        const ws = connection();
        if (!ws) return;
        // Forwarders from before 2026-12-23 delete what they kept when the acks go quiet.
        send(ws, {
          type: 'point_batch_ack',
          session_id: session.sessionId,
          sequence: session.lastSequence,
          accepted_points: 0,
          rejected_points: 0,
        });
      },
      fail: (message) => {
        // Not to the forwarder: it would reconnect, and there is nothing it could do better.
        console.error(
          `raw capture ${session.sessionId}: THE LIVE MAP ENDS HERE: ${message}. ` +
            'The recording goes on; make the map from it afterwards (join-walk).',
        );
      },
    },
  });
}

function validateWireCalibration(lasers: unknown): LaserCalibration[] {
  if (!Array.isArray(lasers) || lasers.length !== 16) {
    throw new Error('raw_capture calibration must contain exactly 16 laser entries');
  }
  const result: LaserCalibration[] = [];
  for (let index = 0; index < lasers.length; index += 1) {
    const laser = lasers[index] as Record<string, unknown>;
    const laserId = laser?.laserId;
    const verticalDegrees = laser?.verticalDegrees;
    if (laserId !== index) {
      throw new Error(`raw_capture calibration is missing laserId ${index}`);
    }
    if (typeof verticalDegrees !== 'number' || !Number.isFinite(verticalDegrees)) {
      throw new Error(`raw_capture laser ${index} needs a finite verticalDegrees`);
    }
    const rotationalDegrees = laser?.rotationalDegrees;
    const distanceOffsetMeters = laser?.distanceOffsetMeters;
    if (
      (rotationalDegrees !== undefined && (typeof rotationalDegrees !== 'number' || !Number.isFinite(rotationalDegrees))) ||
      (distanceOffsetMeters !== undefined && (typeof distanceOffsetMeters !== 'number' || !Number.isFinite(distanceOffsetMeters)))
    ) {
      throw new Error(`raw_capture laser ${index} has non-finite corrections`);
    }
    result.push({
      laserId: index,
      verticalDegrees,
      ...(rotationalDegrees !== undefined ? { rotationalDegrees } : {}),
      ...(distanceOffsetMeters !== undefined ? { distanceOffsetMeters } : {}),
    });
  }
  return result;
}

// After a batch is durable: mark its chunks for the LOD refresh and broadcast the live
// overlay. Viewers place the overlay with the pose the batch was actually fused with,
// which differs from the publisher's when pose corrections are installed.
function fanOutAccepted(accepted: AcceptedBatch, touchedKeys: string[], pose: Pose): void {
  markChunksDirty(accepted.session.sessionId, touchedKeys);
  broadcastChunkUpdate(accepted.header, accepted.payload, pose);
}

// ---------------------------------------------------------------- pub/sub inlet
// Batches arriving from the Iggy consumer take the same durable path as socket
// batches, minus the ack (the consumer commits its offset instead) and minus the
// one-publisher-per-session socket rule. See docs/pubsub.md.
function ingestExternalBatch(sessionId: string, record: LogRecord): void {
  const accepted = sessionStore.prepareExternalBatch(sessionId, record.header, record.payload);
  if (!accepted) {
    return; // redelivered or out of order: already committed
  }
  const nextSession = {
    ...accepted.session,
    closed: false,
    pointBatches: accepted.session.pointBatches + 1,
    totalPoints: accepted.session.totalPoints + accepted.header.point_count,
    lastSequence: accepted.header.sequence,
    lastPoseSequence: accepted.header.pose_sequence,
    lastSeenAt: accepted.header.timestamp,
  };
  const { touchedKeys, pose } = chunkStore.storeAcceptedBatchDurably(accepted, nextSession);
  sessionStore.commitExternalBatch(accepted);
  fanOutAccepted(accepted, touchedKeys, pose);
}

function ingestExternalControl(sessionId: string, message: Record<string, unknown>): void {
  if (message.type === 'create_session') {
    const create = { ...(message as unknown as CreateSessionMessage), session_id: sessionId };
    const session = sessionStore.ensureSession(create);
    runStorageOperation('persist consumed session', () => chunkStore.syncSession(session));
    return;
  }
  if (message.type === 'close_session') {
    if (!sessionStore.hasSession(sessionId)) {
      return;
    }
    const session = sessionStore.markClosed(sessionId);
    runStorageOperation('persist consumed session close', () => {
      chunkStore.flushSession(sessionId);
      chunkStore.syncSession(session);
    });
    return;
  }
  console.error(`iggy: ${sessionId}: ignoring control message of type ${String(message.type)}`);
}

function startIggyConsumer(): IggyConsumer | undefined {
  const url = process.env.IGGY_HTTP_URL;
  if (!url) {
    return undefined;
  }
  const client = new IggyHttpClient({
    url,
    username: process.env.IGGY_USERNAME ?? 'iggy',
    password: process.env.IGGY_PASSWORD ?? 'iggy',
  });
  const consumer = new IggyConsumer(
    client,
    {
      stream: process.env.IGGY_STREAM ?? 'pcv',
      consumer: process.env.IGGY_CONSUMER ?? 'pcv-server',
      pollMs: parseIntegerEnv(process.env.IGGY_POLL_MS, 100),
      pageSize: parseIntegerEnv(process.env.IGGY_PAGE_SIZE, 32),
    },
    {
      onControl: (sessionId, message) => {
        try {
          ingestExternalControl(sessionId, message);
        } catch (error) {
          if (error instanceof StorageOperationError) {
            throw error;
          }
          console.error(`iggy: ${sessionId}: control message rejected: ${getErrorMessage(error)}`);
        }
      },
      onBatch: (sessionId, record) => {
        if (!sessionStore.hasSession(sessionId)) {
          console.error(`iggy: ${sessionId}: batch ${record.header.sequence} before create_session; skipped`);
          return;
        }
        try {
          ingestExternalBatch(sessionId, record);
        } catch (error) {
          if (error instanceof DurableBatchError || error instanceof StorageOperationError) {
            console.error(error.message, error.cause);
            setImmediate(() => process.exit(1)); // same fail-fast rule as the socket path
            return;
          }
          console.error(`iggy: ${sessionId}: batch ${record.header.sequence} rejected: ${getErrorMessage(error)}`);
        }
      },
      log: (message) => console.log(message),
    },
  );
  consumer
    .start()
    .then(() => console.log(`iggy consumer following stream ${process.env.IGGY_STREAM ?? 'pcv'} at ${url}`))
    .catch((error) => console.error(`iggy consumer failed to start: ${getErrorMessage(error)}`));
  return consumer;
}

function configureViewerSocket(
  ws: WebSocket,
  sessionIdFromQuery?: string,
  lodMode = false,
  serveFormat: string = POINT_FORMAT,
): void {
  const state: ConnectionState = {
    role: VIEWER_ROLE,
    lodMode,
    sent: new Map(),
    serveFormat,
    overlay: true,
    overlayMaxPoints: 0,
    overlayUnculled: false,
  };
  viewerStates.set(ws, state);
  ws.on('error', (error) => {
    console.error(`Viewer WebSocket error: ${error.message}`);
  });

  ws.on('message', (data, isBinary) => {
    if (shuttingDown) {
      return;
    }
    try {
      if (isBinary) {
        throw new Error('Viewer endpoint does not accept binary client messages');
      }
      const message = parseClientMessage(data.toString());
      if (message.type === 'viewer_join') {
        attachViewer(ws, state, message);
        return;
      }
      if (message.type === 'viewer_view') {
        onViewerView(ws, state, message);
        return;
      }
      throw new Error('Viewer endpoint expects viewer_join or viewer_view');
    } catch (error) {
      send(ws, makeError('protocol_error', getErrorMessage(error), false, state.sessionId));
    }
  });

  ws.on('close', () => {
    viewerStates.delete(ws);
    detachViewer(ws, state.sessionId);
  });

  if (sessionIdFromQuery) {
    try {
      attachViewer(ws, state, {
        type: 'viewer_join',
        session_id: sessionIdFromQuery,
      });
    } catch (error) {
      // An unknown session must not take the server down: tell the viewer and close.
      send(ws, makeError('unknown_session', getErrorMessage(error), true, sessionIdFromQuery));
      ws.close(1008, getErrorMessage(error));
    }
  }
}

function attachViewer(ws: WebSocket, state: ConnectionState, message: ViewerJoinMessage): void {
  if (state.sessionId && state.sessionId !== message.session_id) {
    detachViewer(ws, state.sessionId);
    state.sent?.clear();
    state.frustum = undefined;
  }
  state.sessionId = message.session_id;
  let viewers = viewerSockets.get(message.session_id);
  if (!viewers) {
    viewers = new Set();
    viewerSockets.set(message.session_id, viewers);
  }
  viewers.add(ws);

  send(ws, sessionStore.getSessionState(message.session_id));
  // LOD-mode viewers get their base layer from view-driven chunk_lod messages (once
  // they send viewer_view) instead of the full cloud, so skip the bootstrap here. Plain
  // viewers still get the whole accumulated world up front.
  if (state.lodMode) {
    return;
  }
  for (const worldPoints of chunkStore.iterateSessionWorldChunks(message.session_id)) {
    if (!sendChunkBootstrap(ws, message.session_id, worldPoints)) {
      break;
    }
  }
}

function detachViewer(ws: WebSocket, sessionId?: string): void {
  if (!sessionId) {
    return;
  }
  const viewers = viewerSockets.get(sessionId);
  if (!viewers) {
    return;
  }
  viewers.delete(ws);
  if (viewers.size === 0) {
    viewerSockets.delete(sessionId);
  }
}

// Fan a batch out as the live overlay. A plain viewer (no frustum) gets the whole
// batch. An LOD viewer gets only the points inside its current view — a spinning
// lidar's batch spans the whole room, so culling has to be per point, not per batch —
// decimated to its cap if it set one, and nothing at all if it turned the overlay off.
function broadcastChunkUpdate(header: PointBatchHeaderMessage, payload: Buffer, pose: Pose): void {
  const viewers = viewerSockets.get(header.session_id);
  if (!viewers) {
    return;
  }
  let world: Float32Array | null = null;
  const keep = new Uint32Array(header.point_count);
  for (const viewer of viewers) {
    if (viewer.readyState !== viewer.OPEN) {
      continue;
    }
    const state = viewerStates.get(viewer);
    if (!state) {
      sendChunkUpdate(viewer, header, payload, pose);
      continue;
    }
    if (!state.overlay) {
      continue;
    }
    // Live-frame viewers asked for whole batches: skip the frustum cull. The cap still
    // applies — an unculled viewer on a slow link must be able to thin the stream.
    if (state.overlayUnculled || !state.lodMode || !state.frustum) {
      if (state.overlayMaxPoints > 0 && header.point_count > state.overlayMaxPoints) {
        // Even stride over the batch: points are ordered by azimuth, so this thins
        // uniformly rather than dropping one side of the sweep.
        const step = header.point_count / state.overlayMaxPoints;
        for (let j = 0; j < state.overlayMaxPoints; j++) {
          keep[j] = Math.floor(j * step);
        }
        const subset = selectRows(payload, header.point_format, keep, state.overlayMaxPoints);
        sendChunkUpdate(viewer, { ...header, point_count: state.overlayMaxPoints }, subset, pose);
      } else {
        sendChunkUpdate(viewer, header, payload, pose);
      }
      continue;
    }
    world ??= worldPositions(payload, header.point_format, pose);
    let inside = 0;
    for (let i = 0; i < header.point_count; i++) {
      if (frustumContainsPoint(state.frustum, world[i * 3], world[i * 3 + 1], world[i * 3 + 2])) {
        keep[inside++] = i;
      }
    }
    if (inside === 0) {
      continue;
    }
    let count = inside;
    if (state.overlayMaxPoints > 0 && inside > state.overlayMaxPoints) {
      // Even stride over the kept rows: a spin's points are ordered by azimuth, so this
      // thins uniformly rather than dropping one side of the view.
      const step = inside / state.overlayMaxPoints;
      count = state.overlayMaxPoints;
      for (let j = 0; j < count; j++) {
        keep[j] = keep[Math.floor(j * step)];
      }
    }
    const subset = count === header.point_count ? payload : selectRows(payload, header.point_format, keep, count);
    sendChunkUpdate(viewer, { ...header, point_count: count }, subset, pose);
  }
}

function sendChunkUpdate(
  ws: WebSocket,
  header: PointBatchHeaderMessage,
  payload: Buffer,
  pose: Pose,
): boolean {
  const message: ChunkUpdateMessage = {
    type: 'chunk_update',
    session_id: header.session_id,
    sequence: header.sequence,
    pose_sequence: header.pose_sequence,
    point_count: header.point_count,
    point_format: header.point_format,
    stride_bytes: header.stride_bytes,
    timestamp: header.timestamp,
    pose,
  };
  return sendPair(ws, message, payload);
}

function sendChunkBootstrap(ws: WebSocket, sessionId: string, worldPoints: Buffer): boolean {
  const message: ChunkBootstrapMessage = {
    type: 'chunk_bootstrap',
    session_id: sessionId,
    point_count: worldPoints.byteLength / POINT_STRIDE_BYTES,
    point_format: POINT_FORMAT,
    stride_bytes: POINT_STRIDE_BYTES,
  };
  return sendPair(ws, message, worldPoints);
}

// Recompute the LOD base layer for a viewer against its latest camera: for each chunk
// cell, cull or pick a level, and send only the diffs — a chunk_lod when its level
// changed (or it is newly visible) and a chunk_drop when it left the view.
function onViewerView(ws: WebSocket, state: ConnectionState, message: ViewerViewMessage): void {
  if (!state.lodMode) {
    throw new Error('viewer_view requires an LOD-mode connection');
  }
  if (state.sessionId && state.sessionId !== message.session_id) {
    throw new Error('viewer_view session_id does not match the joined session');
  }
  const now = Date.now();
  if (state.lastViewAt !== undefined && now - state.lastViewAt < 100) {
    return;
  }
  state.lastViewAt = now;
  state.sessionId = message.session_id;
  const sent = state.sent ?? (state.sent = new Map());
  const frustum = buildFrustum(toViewCamera(message));
  state.frustum = frustum; // remembered so live refresh can re-evaluate changed chunks
  state.overlay = message.overlay !== false;
  state.overlayMaxPoints = toOverlayCap(message);
  state.overlayUnculled = message.overlay_unculled === true;
  const filter = toObservationFilter(message);
  if (!sameFilter(filter, state.filter)) {
    // A different filter changes every chunk's content: forget what was sent so the
    // loop below re-sends (or drops) each visible chunk.
    state.filter = filter;
    sent.clear();
  }

  const visible = new Set<string>();
  for (const cell of chunkStore.listSessionChunkKeys(message.session_id)) {
    const level = selectChunkLevel(cellAabb(cell), frustum, currentLadder());
    if (level === null) {
      continue; // culled
    }
    visible.add(cell.chunkKey);
    if (sent.get(cell.chunkKey)?.level === level) {
      continue; // already at this level — no re-send on a camera nudge
    }
    sendChunkKeyframe(ws, message.session_id, cell.chunkKey, level, state);
  }

  for (const chunkKey of [...sent.keys()]) {
    if (!visible.has(chunkKey)) {
      sendChunkDrop(ws, message.session_id, chunkKey);
      sent.delete(chunkKey);
    }
  }
}

// Record chunk keys a batch changed so the next refresh tick re-sends them to viewers.
function markChunksDirty(sessionId: string, chunkKeys: string[]): void {
  if (chunkKeys.length === 0) {
    return;
  }
  let dirty = dirtyChunksBySession.get(sessionId);
  if (!dirty) {
    dirty = new Set();
    dirtyChunksBySession.set(sessionId, dirty);
  }
  for (const key of chunkKeys) {
    dirty.add(key);
  }
}

// Periodic pass: for each session with changed chunks, re-send those chunks to every
// LOD viewer at the level its current camera calls for (unlike a camera-driven update,
// a live-dirty chunk is re-sent even when its level is unchanged, because its point data
// grew). Newly-visible changed chunks are picked up here too; ones that left the view
// are dropped. This is what makes the base cloud grow without needing camera motion.
function refreshLiveBases(): void {
  for (const [sessionId, dirty] of dirtyChunksBySession) {
    if (dirty.size === 0) {
      continue;
    }
    const viewers = viewerSockets.get(sessionId);
    if (viewers && viewers.size > 0) {
      const cells = new Map<string, ChunkCell>(
        chunkStore.listSessionChunkKeys(sessionId).map((cell) => [cell.chunkKey, cell]),
      );
      for (const ws of viewers) {
        const state = viewerStates.get(ws);
        if (!state?.lodMode || !state.frustum || ws.readyState !== ws.OPEN) {
          continue;
        }
        for (const chunkKey of dirty) {
          const cell = cells.get(chunkKey);
          if (cell) {
            refreshChunkForViewer(ws, state, sessionId, cell);
          }
        }
      }
    }
    dirty.clear();
  }
}

// Re-evaluate one changed chunk against a viewer's current frustum: drop it if it left
// the view, send a keyframe if the level changed or the viewer holds nothing, else
// send just the voxels added since the viewer's version.
function refreshChunkForViewer(
  ws: WebSocket,
  state: ConnectionState,
  sessionId: string,
  cell: ChunkCell,
): void {
  const sent = state.sent ?? (state.sent = new Map());
  const level = selectChunkLevel(cellAabb(cell), state.frustum!, currentLadder());
  if (level === null) {
    if (sent.has(cell.chunkKey)) {
      sendChunkDrop(ws, sessionId, cell.chunkKey);
      sent.delete(cell.chunkKey);
    }
    return;
  }
  const held = sent.get(cell.chunkKey);
  if (!held || held.level !== level) {
    sendChunkKeyframe(ws, sessionId, cell.chunkKey, level, state);
    return;
  }
  const delta = chunkStore.deriveChunk(sessionId, cell.chunkKey, level, state.filter, held.version);
  const added = delta.points.byteLength / POINT_STRIDE_BYTES;
  const diverged = delta.total !== held.count + added;
  const settled = delta.version >= 2 * Math.max(held.keyframeVersion, 1);
  if (diverged || settled) {
    sendChunkKeyframe(ws, sessionId, cell.chunkKey, level, state);
    return;
  }
  if (added === 0) {
    held.version = delta.version;
    return;
  }
  const served = encodeServed(cell.chunkKey, delta.points, state.serveFormat ?? POINT_FORMAT);
  const message: ChunkDeltaMessage = {
    type: 'chunk_delta',
    session_id: sessionId,
    chunk_key: cell.chunkKey,
    level,
    spacing_m: chunkStore.levelVoxelMeters(level),
    version: delta.version,
    point_count: added,
    ...served.fields,
  };
  if (sendPair(ws, message, served.payload)) {
    held.version = delta.version;
    held.count = delta.total;
  }
}

function currentLadder(): LodLadder {
  return { fuseVoxelMeters: chunkStore.fuseVoxelMeters, numLevels: chunkStore.numLevels };
}

function cellAabb(cell: ChunkCell): Aabb {
  const size = chunkStore.chunkSizeMeters;
  return {
    min: [cell.chunkX * size, cell.chunkY * size, cell.chunkZ * size],
    max: [(cell.chunkX + 1) * size, (cell.chunkY + 1) * size, (cell.chunkZ + 1) * size],
  };
}

// Derive a chunk in full at a level and send it as a keyframe, recording what the
// viewer now holds. An empty derivation drops the chunk from the viewer instead.
function sendChunkKeyframe(
  ws: WebSocket,
  sessionId: string,
  chunkKey: string,
  level: number,
  state: ConnectionState,
): void {
  const sent = state.sent ?? (state.sent = new Map());
  const full = chunkStore.deriveChunk(sessionId, chunkKey, level, state.filter);
  if (full.points.byteLength === 0) {
    // Nothing passes (an empty chunk, or the filter removed everything): make sure
    // the viewer is not left showing a stale version.
    if (sent.has(chunkKey)) {
      sendChunkDrop(ws, sessionId, chunkKey);
      sent.delete(chunkKey);
    }
    return;
  }
  if (sendChunkLod(ws, sessionId, chunkKey, level, full.version, full.points, state.serveFormat ?? POINT_FORMAT)) {
    sent.set(chunkKey, { level, version: full.version, count: full.total, keyframeVersion: full.version });
  }
}

// Encode internal world-frame points for a viewer's served format, with the message
// fields that describe the payload.
function encodeServed(
  chunkKey: string,
  internal: Buffer,
  format: string,
): { payload: Buffer; fields: { point_format: string; stride_bytes: number; origin?: [number, number, number]; quantum?: number } } {
  if (format === SERVE_FORMAT_Q8) {
    const [cx, cy, cz] = chunkKey.split('_').map(Number);
    const size = chunkStore.chunkSizeMeters;
    const origin: [number, number, number] = [cx * size, cy * size, cz * size];
    return {
      payload: encodeQ8Chunk(internal, origin, size),
      fields: { point_format: SERVE_FORMAT_Q8, stride_bytes: Q8_STRIDE_BYTES, origin, quantum: size / Q8_STEPS },
    };
  }
  return { payload: internal, fields: { point_format: POINT_FORMAT, stride_bytes: POINT_STRIDE_BYTES } };
}

function toObservationFilter(message: ViewerViewMessage): ObservationFilter | undefined {
  const raw = message.filter;
  if (raw === undefined || raw === null) {
    return undefined;
  }
  if (typeof raw !== 'object') {
    throw new Error('viewer_view filter must be an object');
  }
  const minHits = raw.min_hits ?? 1;
  const minRatio = raw.min_ratio ?? 0;
  if (!Number.isInteger(minHits) || minHits < 1 || minHits > 1_000_000) {
    throw new Error('viewer_view filter.min_hits must be an integer >= 1');
  }
  if (!Number.isFinite(minRatio) || minRatio < 0 || minRatio > 1) {
    throw new Error('viewer_view filter.min_ratio must be within [0, 1]');
  }
  const rayClean = raw.ray_clean === true;
  if (minHits === 1 && minRatio === 0 && !rayClean) {
    return undefined;
  }
  return { minHits, minRatio, ...(rayClean ? { rayClean } : {}) };
}

function toOverlayCap(message: ViewerViewMessage): number {
  const cap = message.overlay_max_points;
  if (cap === undefined || cap === null) {
    return 0;
  }
  if (!Number.isInteger(cap) || cap < 0 || cap > 10_000_000) {
    throw new Error('viewer_view overlay_max_points must be a non-negative integer');
  }
  return cap;
}

function sameFilter(a?: ObservationFilter, b?: ObservationFilter): boolean {
  if (!a || !b) {
    return !a && !b;
  }
  return a.minHits === b.minHits && a.minRatio === b.minRatio && a.rayClean === b.rayClean;
}

function toViewCamera(message: ViewerViewMessage): ViewCamera {
  const isVec3 = (v: unknown): v is [number, number, number] =>
    Array.isArray(v) && v.length === 3 && v.every((n) => Number.isFinite(n));
  if (!isVec3(message.position) || !isVec3(message.forward) || !isVec3(message.up)) {
    throw new Error('viewer_view requires finite [x,y,z] position, forward, and up');
  }
  if (
    !Array.isArray(message.viewport_px) ||
    message.viewport_px.length !== 2 ||
    !message.viewport_px.every((n) => Number.isFinite(n))
  ) {
    throw new Error('viewer_view requires a finite viewport_px [width, height]');
  }
  if (![message.fov_y_rad, message.near_m, message.far_m].every((n) => Number.isFinite(n))) {
    throw new Error('viewer_view requires finite fov_y_rad, near_m, and far_m');
  }
  if (Math.hypot(...message.forward) < 1e-9 || Math.hypot(...message.up) < 1e-9) {
    throw new Error('viewer_view forward and up vectors must be non-zero');
  }
  if (
    message.viewport_px[0] <= 0 ||
    message.viewport_px[1] <= 0 ||
    message.fov_y_rad <= 0 ||
    message.fov_y_rad >= Math.PI ||
    message.near_m <= 0 ||
    message.far_m <= message.near_m
  ) {
    throw new Error('viewer_view requires a positive viewport, valid FOV, and 0 < near_m < far_m');
  }
  return {
    position: message.position,
    forward: message.forward,
    up: message.up,
    fovYRad: message.fov_y_rad,
    viewportPx: message.viewport_px,
    nearM: message.near_m,
    farM: message.far_m,
  };
}

function sendChunkLod(
  ws: WebSocket,
  sessionId: string,
  chunkKey: string,
  level: number,
  version: number,
  worldPoints: Buffer,
  format: string,
): boolean {
  const served = encodeServed(chunkKey, worldPoints, format);
  const message: ChunkLodMessage = {
    type: 'chunk_lod',
    session_id: sessionId,
    chunk_key: chunkKey,
    level,
    spacing_m: chunkStore.levelVoxelMeters(level),
    version,
    point_count: worldPoints.byteLength / POINT_STRIDE_BYTES,
    ...served.fields,
  };
  return sendPair(ws, message, served.payload);
}

function sendChunkDrop(ws: WebSocket, sessionId: string, chunkKey: string): void {
  const message: ChunkDropMessage = {
    type: 'chunk_drop',
    session_id: sessionId,
    chunk_key: chunkKey,
  };
  send(ws, message);
}

function send(ws: WebSocket, message: ServerMessage): boolean {
  if (!canSend(ws, 0)) {
    return false;
  }
  ws.send(JSON.stringify(message));
  return true;
}

function sendPair(ws: WebSocket, message: ServerMessage, payload: Buffer): boolean {
  const control = JSON.stringify(message);
  if (!canSend(ws, Buffer.byteLength(control) + payload.byteLength)) {
    return false;
  }
  ws.send(control);
  ws.send(payload, { binary: true });
  return true;
}

function canSend(ws: WebSocket, additionalBytes: number): boolean {
  if (ws.readyState !== ws.OPEN) {
    return false;
  }
  if (ws.bufferedAmount + additionalBytes <= maxViewerBufferedBytes) {
    return true;
  }
  ws.close(1013, 'Client is not consuming point-cloud updates quickly enough');
  return false;
}

function getErrorMessage(error: unknown): string {
  return error instanceof Error ? error.message : 'Unknown error';
}

function failFastOnStorageError(
  ws: WebSocket,
  error: DurableBatchError | StorageOperationError,
): void {
  console.error(error.message, error.cause);
  if (ws.readyState === ws.OPEN) {
    ws.close(1011, 'Durable storage failure; reconnect after the server restarts');
  }
  // Continuing would retain an uncommitted batch in memory and could bias a retry.
  setImmediate(() => process.exit(1));
}

function runStorageOperation(description: string, operation: () => void): void {
  try {
    operation();
  } catch (error) {
    throw new StorageOperationError(`Failed to ${description}`, { cause: error });
  }
}

function normalizeRawData(data: RawData): Buffer {
  if (Buffer.isBuffer(data)) {
    return data;
  }
  if (Array.isArray(data)) {
    return Buffer.concat(data);
  }
  return Buffer.from(data);
}

function parseIntegerEnv(value: string | undefined, fallback: number): number {
  const parsed = Number.parseInt(value ?? '', 10);
  return Number.isFinite(parsed) && parsed > 0 ? parsed : fallback;
}

function parseSignedFloatEnv(value: string | undefined, fallback: number): number {
  const parsed = Number.parseFloat(value ?? '');
  return Number.isFinite(parsed) ? parsed : fallback;
}

function parseFloatEnv(value: string | undefined, fallback: number): number {
  const parsed = Number.parseFloat(value ?? '');
  return Number.isFinite(parsed) && parsed > 0 ? parsed : fallback;
}

async function shutdown(signal: string): Promise<void> {
  if (shuttingDown) {
    return;
  }
  shuttingDown = true;
  console.log(`Received ${signal}, flushing dirty chunks`);
  for (const [sessionId, { capture }] of liveCaptures) {
    if (capture.behind) {
      console.error(`raw capture ${sessionId}: stopped before the live map was finished. The recording is complete; make the map from it (join-walk).`);
    }
    capture.close();
  }
  clearInterval(liveRefreshTimer);
  clearInterval(checkpointTimer);
  iggyConsumer?.stop();
  const httpClosed = new Promise<void>((resolve) => server.close(() => resolve()));
  for (const ws of [...ingestWss.clients, ...viewerWss.clients]) {
    ws.close(1001, 'Server shutting down');
  }
  await new Promise((resolve) => setTimeout(resolve, 250));
  for (const ws of [...ingestWss.clients, ...viewerWss.clients]) {
    if (ws.readyState !== ws.CLOSED) {
      ws.terminate();
    }
  }
  chunkStore.flushAll();
  await httpClosed;
  await Promise.all([
    new Promise<void>((resolve) => ingestWss.close(() => resolve())),
    new Promise<void>((resolve) => viewerWss.close(() => resolve())),
  ]);
  chunkStore.close();
  process.exit(0);
}

process.on('SIGINT', () => {
  void shutdown('SIGINT');
});

process.on('SIGTERM', () => {
  void shutdown('SIGTERM');
});

const liveRefreshTimer = setInterval(refreshLiveBases, liveRefreshMs);
const checkpointTimer = setInterval(() => {
  try {
    chunkStore.checkpointTick(checkpointChunksPerTick);
  } catch (error) {
    // A failed checkpoint leaves the log as the source of truth; the next tick retries.
    console.error('Checkpoint tick failed', error);
  }
}, checkpointTickMs);

const iggyConsumer = startIggyConsumer();

server.listen(port, () => {
  console.log(`point-cloud-visualizer listening on http://localhost:${port}`);
});

function requireUnboundPublisher(state: ConnectionState): void {
  if (state.sessionId || state.publisherId) {
    throw new Error('This ingest connection is already bound to a session');
  }
}

function requireBoundPublisher(
  state: ConnectionState,
  sessionId: string,
  publisherId: string,
): void {
  if (!state.sessionId || !state.publisherId) {
    throw new Error('Create or resume a session before publishing data');
  }
  if (state.sessionId !== sessionId || state.publisherId !== publisherId) {
    throw new Error('Message session or publisher does not match this ingest connection');
  }
}
