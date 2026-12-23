// Pipeline runs (P0-1/P0-2, docs/pipeline-studio-ui-design.md): the observability
// and execution model for the processing stages. A run is one execution of a
// stage against a session with a parameter set:
//
//   data/runs/<session>/<runId>.json
//     { id, stage, status: queued|running|done|failed, params, started_at,
//       finished_at?, duration_ms?, artifact?, summary?, error? }
//
// Stage registry is code-defined. Today: `clean` (spawns
// scripts/clean-session-rays.py, which already reads the session's lossless log,
// trim and pose corrections; its --out-mask artifact is applied at serve time
// by chunk-store exactly as before). The trim / align / legacy-mask artifacts
// are NOT migrated writes — they are synthesized into the run LIST so the UI
// can show honest status for stages that predate the record (observability,
// not a new application path).
//
// Concurrency: one run per stage per session at a time (POST while running →
// error). Completion notifies the caller's callback (server wires
// notifySessionRebuilt + markChunksDirty so every viewer re-fetches).

import { spawn } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import type { ChunkStore } from './chunk-store.js';

export type RunStatus = 'queued' | 'running' | 'done' | 'failed';

export interface PipelineRun {
  id: string;
  stage: string;
  status: RunStatus;
  params: Record<string, unknown>;
  started_at: string;
  finished_at?: string;
  duration_ms?: number;
  artifact?: string;
  summary?: Record<string, unknown>;
  error?: string;
}

export interface StageSpec {
  id: string;
  order: number;
  label: string;
  description: string;
  // JSON-schema-ish parameter description for the UI (type-directed controls).
  params: { name: string; type: 'integer' | 'float'; default: number; min?: number; max?: number; step?: number; doc: string }[];
  kind: 'job' | 'virtual';
}

export const STAGES: StageSpec[] = [
  {
    id: 'clean',
    order: 3,
    label: 'CLEAN',
    description: 'ray-traversal cleaner: drop voxels observed as shot-through',
    kind: 'job',
    params: [
      {
        name: 'min_hits',
        type: 'integer',
        default: 2,
        min: 1,
        step: 1,
        doc: 'minimum hits to keep a voxel (also a live serve-time filter knob)',
      },
      {
        name: 'max_pass_ratio',
        type: 'float',
        default: 2.0,
        min: 0,
        step: 0.1,
        doc: 'drop a voxel when its pass-throughs exceed hits × this ratio',
      },
    ],
  },
  {
    // P1-7: PLY export of the current fused state (trim and pose corrections
    // are honored — the script reads the same artifacts the server serves).
    id: 'export',
    order: 7,
    label: 'EXPORT',
    description: 'PLY export of the fused session (voxel centroids, post trim/corrections)',
    kind: 'job',
    params: [],
  },
];

const VIRTUAL_STAGES: StageSpec[] = [
  {
    id: 'trim',
    order: 1,
    label: 'TRIM',
    description: 'non-destructive sequence trim; rebuilds fused chunks for the range',
    kind: 'virtual',
    params: [],
  },
  {
    id: 'align',
    order: 2,
    label: 'ALIGN',
    description: 'pose corrections from the alignment sidecar',
    kind: 'virtual',
    params: [],
  },
];

export function stageRegistry(): StageSpec[] {
  return [...VIRTUAL_STAGES, ...STAGES].sort((a, b) => a.order - b.order);
}

// The project's own Python, which has numpy. A bare `python3` is whichever comes first in the
// PATH: with a conda environment active that was one without it.
function scriptPython(): string {
  const own = path.resolve('clients/kiss-icp/.venv/bin/python');
  return process.env.ODOM_WORKER_PYTHON ?? (fs.existsSync(own) ? own : 'python3');
}

// How the script's ray grid must match the server's fuse grid for serve-time
// masking (clean-session-rays.py --out-mask contract).
const FUSE_VOXEL_SIZE = 0.04;

export class PipelineRuns {
  private readonly rootDir: string;
  private readonly dataDir: string;
  private readonly chunkStore: ChunkStore;
  private readonly onRunDone: (sessionId: string) => void;

  constructor(options: { dataDir: string; chunkStore: ChunkStore; onRunDone: (sessionId: string) => void }) {
    this.dataDir = options.dataDir;
    this.chunkStore = options.chunkStore;
    this.onRunDone = options.onRunDone;
    this.rootDir = path.join(options.dataDir, 'runs');
  }

  private safe(sessionId: string): string {
    return sessionId.replace(/[^a-zA-Z0-9._-]/g, '_');
  }

  private runDir(sessionId: string): string {
    return path.join(this.rootDir, this.safe(sessionId));
  }

  private runPath(sessionId: string, runId: string): string {
    return path.join(this.runDir(sessionId), `${runId}.json`);
  }

  listRuns(sessionId: string): PipelineRun[] {
    const runs: PipelineRun[] = [];
    const dir = this.runDir(sessionId);
    if (fs.existsSync(dir)) {
      for (const entry of fs.readdirSync(dir).sort()) {
        if (!entry.endsWith('.json')) continue;
        try {
          runs.push(JSON.parse(fs.readFileSync(path.join(dir, entry), 'utf8')) as PipelineRun);
        } catch {
          // unreadable record: skip, never wedge the list
        }
      }
    }
    runs.push(...this.virtualRuns(sessionId));
    return runs.sort((a, b) => (a.started_at < b.started_at ? 1 : -1));
  }

  getRun(sessionId: string, runId: string): PipelineRun | undefined {
    if (runId === 'trim-current' || runId === 'align-current' || runId === 'clean-legacy') {
      return this.virtualRuns(sessionId).find((r) => r.id === runId);
    }
    const p = this.runPath(sessionId, runId);
    if (!fs.existsSync(p)) return undefined;
    try {
      return JSON.parse(fs.readFileSync(p, 'utf8')) as PipelineRun;
    } catch {
      return undefined;
    }
  }

  // Synthesized runs for the pre-registry artifacts: the UI shows honest status
  // for trim / corrections / a mask that predates the run records. These have
  // no POST/DELETE through this store — their lifecycle is the existing
  // trim / pose-corrections endpoints.
  private virtualRuns(sessionId: string): PipelineRun[] {
    const out: PipelineRun[] = [];
    const trim = this.chunkStore.getSessionTrim(sessionId);
    if (trim) {
      out.push({
        id: 'trim-current',
        stage: 'trim',
        status: 'done',
        params: { min_sequence: trim.min_sequence, max_sequence: trim.max_sequence },
        started_at: 'unknown',
        summary: { note: 'applied trim (predates run records)' },
      });
    }
    const corrections = this.chunkStore.getPoseCorrections(sessionId);
    if (corrections) {
      out.push({
        id: 'align-current',
        stage: 'align',
        status: 'done',
        params: {},
        started_at: 'unknown',
        summary: { note: 'installed pose corrections (predates run records)' },
      });
    }
    const maskPath = path.join(this.dataDir, 'poses', `${this.safe(sessionId)}.raymask.bin`);
    if (fs.existsSync(maskPath) && !this.listJobRuns('clean', sessionId).length) {
      out.push({
        id: 'clean-legacy',
        stage: 'clean',
        status: 'done',
        params: {},
        started_at: 'unknown',
        artifact: maskPath,
        summary: { note: 'mask predates run records (scripts/clean-session-rays.py run by hand)' },
      });
    }
    return out;
  }

  private listJobRuns(stage: string, sessionId: string): PipelineRun[] {
    const dir = this.runDir(sessionId);
    if (!fs.existsSync(dir)) return [];
    const runs: PipelineRun[] = [];
    for (const entry of fs.readdirSync(dir)) {
      if (!entry.endsWith('.json')) continue;
      try {
        const run = JSON.parse(fs.readFileSync(path.join(dir, entry), 'utf8')) as PipelineRun;
        if (run.stage === stage) runs.push(run);
      } catch {
        // skip unreadable
      }
    }
    return runs;
  }

  /**
   * Start a stage job. Returns the queued run; rejects when the stage is
   * unknown, params are invalid, or a run of the same stage is already active.
   */
  startRun(sessionId: string, stageId: string, params: Record<string, unknown>): PipelineRun {
    const stage = STAGES.find((s) => s.id === stageId);
    if (!stage || stage.kind !== 'job') {
      throw new PipelineRunError(`unknown pipeline stage '${stageId}'`, 400);
    }
    if (!fs.existsSync(path.join(this.dataDir, 'log', `${this.safe(sessionId)}.log`))) {
      throw new PipelineRunError(`session '${sessionId}' has no batch log to clean`, 404);
    }
    const active = this.listJobRuns(stageId, sessionId).find(
      (r) => r.status === 'queued' || r.status === 'running',
    );
    if (active) {
      throw new PipelineRunError(`a '${stageId}' run is already active (${active.id})`, 409);
    }
    const clean = this.validateParams(stage, params);
    const runId = `${stageId}-${Date.now().toString(36)}-${crypto.randomBytes(3).toString('hex')}`;
    const run: PipelineRun = {
      id: runId,
      stage: stageId,
      status: 'running',
      params: clean,
      started_at: new Date().toISOString(),
    };
    const dir = this.runDir(sessionId);
    fs.mkdirSync(dir, { recursive: true });
    fs.writeFileSync(this.runPath(sessionId, runId), JSON.stringify(run, null, 2));
    if (stageId === 'clean') {
      this.spawnClean(sessionId, run);
    } else if (stageId === 'export') {
      this.spawnExport(sessionId, run);
    } else {
      this.finish(sessionId, run, 'failed', { error: `stage '${stageId}' has no runner` });
    }
    return run;
  }

  private validateParams(stage: StageSpec, params: Record<string, unknown>): Record<string, unknown> {
    const out: Record<string, unknown> = {};
    for (const spec of stage.params) {
      const raw = params[spec.name] ?? spec.default;
      const value = typeof raw === 'string' ? Number(raw) : raw;
      if (typeof value !== 'number' || !Number.isFinite(value)) {
        throw new PipelineRunError(`param '${spec.name}' must be a finite number`, 400);
      }
      if (spec.type === 'integer' && !Number.isInteger(value)) {
        throw new PipelineRunError(`param '${spec.name}' must be an integer`, 400);
      }
      if (spec.min !== undefined && value < spec.min) {
        throw new PipelineRunError(`param '${spec.name}' must be >= ${spec.min}`, 400);
      }
      out[spec.name] = value;
    }
    return out;
  }

  private spawnClean(sessionId: string, run: PipelineRun): void {
    const maskPath = path.join(this.dataDir, 'poses', `${this.safe(sessionId)}.raymask.bin`);
    const summaryPath = path.join(this.runDir(sessionId), `${run.id}.summary.json`);
    const args = [
      'scripts/clean-session-rays.py',
      '--session-id',
      sessionId,
      '--data-dir',
      this.dataDir,
      '--voxel-size',
      String(FUSE_VOXEL_SIZE),
      '--min-hits',
      String(run.params.min_hits),
      '--max-pass-ratio',
      String(run.params.max_pass_ratio),
      '--out-mask',
      maskPath,
      '--out-json',
      summaryPath,
    ];
    const child = spawn(scriptPython(), args, { cwd: process.cwd(), stdio: ['ignore', 'pipe', 'pipe'] });
    let stderr = '';
    child.stdout.on('data', () => {
      /* progress text: the summary JSON is the parse target */
    });
    child.stderr.on('data', (chunk: Buffer) => {
      stderr += chunk.toString();
      if (stderr.length > 64_000) stderr = stderr.slice(-32_000);
    });
    child.on('error', (error: Error) => this.finish(sessionId, run, 'failed', { error: error.message }));
    child.on('close', (code: number | null) => {
      if (code === 0) {
        let summary: Record<string, unknown> | undefined;
        try {
          summary = JSON.parse(fs.readFileSync(summaryPath, 'utf8')) as Record<string, unknown>;
        } catch {
          // summary is best-effort; the mask artifact is the real output
        }
        this.finish(sessionId, run, 'done', { artifact: maskPath, summary });
      } else {
        this.finish(sessionId, run, 'failed', { error: stderr.trim() || `clean exited with code ${code}` });
      }
    });
  }

  // P1-7: PLY export. Reuses the clean script's traversal with permissive
  // keep-rules (min_hits 1, no shot-through drop) so the export is the current
  // fused state — the same voxels the viewer shows — as voxel centroids,
  // honoring trim and pose corrections. Artifact is unique per run, so the
  // generic delete path removes it cleanly.
  private spawnExport(sessionId: string, run: PipelineRun): void {
    const exportsDir = path.join(this.dataDir, 'exports');
    fs.mkdirSync(exportsDir, { recursive: true });
    const fileName = `${this.safe(sessionId)}-${run.id}.ply`;
    const plyPath = path.join(exportsDir, fileName);
    const args = [
      'scripts/clean-session-rays.py',
      '--session-id',
      sessionId,
      '--data-dir',
      this.dataDir,
      '--voxel-size',
      String(FUSE_VOXEL_SIZE),
      '--min-hits',
      '1',
      '--max-pass-ratio',
      '1e9',
      '--out-ply',
      plyPath,
    ];
    const child = spawn(scriptPython(), args, { cwd: process.cwd(), stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.on('data', (chunk: Buffer) => {
      stdout += chunk.toString();
      if (stdout.length > 64_000) stdout = stdout.slice(-32_000);
    });
    child.stderr.on('data', (chunk: Buffer) => {
      stderr += chunk.toString();
      if (stderr.length > 64_000) stderr = stderr.slice(-32_000);
    });
    child.on('error', (error: Error) => this.finish(sessionId, run, 'failed', { error: error.message }));
    child.on('close', (code: number | null) => {
      if (code === 0 && fs.existsSync(plyPath)) {
        const verticesMatch = stdout.match(/([\d,]+) vertices/);
        this.finish(sessionId, run, 'done', {
          artifact: plyPath,
          summary: {
            bytes: fs.statSync(plyPath).size,
            vertices: verticesMatch ? Number(verticesMatch[1].replace(/,/g, '')) : undefined,
            file: fileName,
          },
        });
      } else {
        this.finish(sessionId, run, 'failed', {
          error: stderr.trim() || stdout.trim() || `export exited with code ${code}`,
        });
      }
    });
  }

  private finish(
    sessionId: string,
    run: PipelineRun,
    status: 'done' | 'failed',
    extra: { artifact?: string; summary?: Record<string, unknown>; error?: string },
  ): void {
    const current = this.getRun(sessionId, run.id);
    if (!current || (current.status !== 'running' && current.status !== 'queued')) return;
    const finished = new Date();
    const updated: PipelineRun = {
      ...current,
      status,
      finished_at: finished.toISOString(),
      duration_ms: finished.getTime() - new Date(current.started_at).getTime(),
      ...(extra.artifact ? { artifact: extra.artifact } : {}),
      ...(extra.summary ? { summary: extra.summary } : {}),
      ...(extra.error ? { error: extra.error } : {}),
    };
    fs.writeFileSync(this.runPath(sessionId, run.id), JSON.stringify(updated, null, 2));
    this.onRunDone(sessionId);
  }

  deleteRun(sessionId: string, runId: string): boolean {
    const run = this.getRun(sessionId, runId);
    if (!run) return false;
    if (run.id === 'trim-current' || run.id === 'align-current' || run.id === 'clean-legacy') {
      throw new PipelineRunError(
        `'${run.id}' mirrors the live ${run.stage} artifact — remove it via its own control`,
        400,
      );
    }
    if (run.status === 'running' || run.status === 'queued') {
      throw new PipelineRunError(`run '${runId}' is still running`, 409);
    }
    const p = this.runPath(sessionId, runId);
    const dir = path.dirname(p);
    fs.unlinkSync(p);
    const summaryPath = path.join(dir, `${runId}.summary.json`);
    if (fs.existsSync(summaryPath)) fs.unlinkSync(summaryPath);
    // Artifacts: the clean mask is shared per session (remove only with the
    // last clean run — the honest undo, the durable log was never touched);
    // an export's PLY is unique per run and always removed with it.
    const sameStage = this.listJobRuns(run.stage, sessionId);
    if (run.artifact && fs.existsSync(run.artifact)) {
      const sharedWithSibling = sameStage.some((r) => r.artifact === run.artifact);
      if (!sharedWithSibling) fs.unlinkSync(run.artifact);
    }
    return true;
  }
}

export class PipelineRunError extends Error {
  constructor(
    message: string,
    readonly statusCode: number,
  ) {
    super(message);
    this.name = 'PipelineRunError';
  }
}
