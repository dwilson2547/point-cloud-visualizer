import { WebSocket } from 'ws';

import { encodeDeskewed } from './raw-capture.js';
import { POINT_FORMAT, POINT_STRIDE_BYTES, PROTOCOL_VERSION, type Pose } from './protocol.js';

const PUBLISHER_ID = 'live-join';
const RECONNECT_MS = 1_000;
const CLOSE_WAIT_MS = 30_000;
// Clouds the server has not stored yet, at most. Beyond that it is behind, and more would
// only make the map later.
const MAX_UNSTORED = 3;

export interface PlacedCloud {
  points: Float32Array; // sensor frame
  pose: Pose;
}

// Sends a live map to a server that must never hold up the sender: a cloud the server has no
// time for is left out, and a lost connection is picked up again in the same session.
export class MapPublisher {
  stored = 0;
  leftOut = 0;
  private ws: WebSocket | null = null;
  private ready = false; // this connection's session is acknowledged
  private created = false;
  private closing = false;
  private sequence = 0;
  private readonly unstored: Array<() => void> = [];

  constructor(
    private readonly serverUrl: string, // ws://host:port/ws/ingest
    private readonly sessionId: string,
  ) {}

  // The first call connects; the session is made then, so no walk leaves an empty map.
  // False when the cloud was left out. onStored runs once the server has it on disk.
  send(cloud: PlacedCloud, onStored: () => void = () => {}): boolean {
    this.ws ??= this.connect();
    if (!this.ready || this.unstored.length >= MAX_UNSTORED) {
      this.leftOut += 1;
      return false;
    }
    const { payload, bounds } = encodeDeskewed(cloud.points);
    if (payload.byteLength === 0) return false;
    const common = { session_id: this.sessionId, publisher_id: PUBLISHER_ID, timestamp: new Date().toISOString() };
    const poseSequence = ++this.sequence;
    this.sendJson({ type: 'pose_update', ...common, sequence: poseSequence, pose: cloud.pose });
    this.sendJson({
      type: 'point_batch_header',
      ...common,
      sequence: ++this.sequence,
      pose_sequence: poseSequence,
      point_count: payload.byteLength / POINT_STRIDE_BYTES,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
      bounds_local: bounds,
    });
    this.ws.send(payload, { binary: true });
    this.unstored.push(onStored);
    return true;
  }

  // Ends the session once the server has everything that was sent.
  async close(): Promise<void> {
    this.closing = true;
    const deadline = Date.now() + CLOSE_WAIT_MS;
    while (this.ready && this.unstored.length > 0 && Date.now() < deadline) {
      await new Promise((resolve) => setTimeout(resolve, 20));
    }
    const ws = this.ws;
    if (!ws) return;
    if (this.ready) {
      this.sendJson({
        type: 'close_session',
        session_id: this.sessionId,
        publisher_id: PUBLISHER_ID,
        sequence: ++this.sequence,
      });
    } else {
      console.error(`${this.sessionId}: no connection to the map server at the end; the map stays open there`);
    }
    if (ws.readyState === WebSocket.CLOSED) return;
    await new Promise<void>((resolve) => {
      const timer = setTimeout(() => {
        ws.terminate();
        resolve();
      }, CLOSE_WAIT_MS);
      ws.once('close', () => {
        clearTimeout(timer);
        resolve();
      });
      ws.close(); // the close frame goes out behind what is still being sent
    });
  }

  private sendJson(message: object): void {
    this.ws?.send(JSON.stringify(message));
  }

  private connect(): WebSocket {
    const ws = new WebSocket(this.serverUrl, { perMessageDeflate: false });
    ws.on('error', (error) => console.error(`${this.sessionId}: map server: ${error.message}`));
    ws.on('open', () => {
      const session = { protocol_version: PROTOCOL_VERSION, session_id: this.sessionId, publisher_id: PUBLISHER_ID };
      this.sendJson(
        this.created
          ? { type: 'resume_session', ...session, last_client_sequence: 0 }
          : {
              type: 'create_session',
              ...session,
              started_at: new Date().toISOString(),
              frame_id: 'joined_live',
              units: 'meters',
            },
      );
    });
    ws.on('message', (data) => {
      const message = JSON.parse(data.toString()) as { type: string; server_sequence?: number; message?: string };
      if (message.type === 'session_ack') {
        this.sequence = message.server_sequence ?? 0;
        this.created = true;
        this.ready = true;
      } else if (message.type === 'point_batch_ack') {
        this.stored += 1;
        this.unstored.shift()?.();
      } else if (message.type === 'error') {
        console.error(`${this.sessionId}: map server refused: ${message.message}`);
        // Made on an earlier connection that was lost before it was acknowledged.
        if (message.message?.includes('already exists')) this.created = true;
        // Coming back resumes the session, with the sequence the server is at.
        ws.close();
      }
    });
    ws.on('close', () => {
      this.ready = false;
      this.leftOut += this.unstored.length;
      this.unstored.length = 0;
      setTimeout(() => {
        if (!this.closing) this.ws = this.connect();
      }, RECONNECT_MS);
    });
    return ws;
  }
}
