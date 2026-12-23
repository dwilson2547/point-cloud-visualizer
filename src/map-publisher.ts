import { WebSocket } from 'ws';

import { encodeDeskewed } from './raw-capture.js';
import { POINT_FORMAT, POINT_STRIDE_BYTES, PROTOCOL_VERSION, type PointBatchHeaderMessage, type Pose } from './protocol.js';

const RECONNECT_MS = 1_000;
const CLOSE_WAIT_MS = 30_000;
// Clouds the server has not stored yet, at most. Beyond that the sender waits.
const MAX_UNSTORED = 3;

export interface PlacedCloud {
  points: Float32Array; // sensor frame
  pose: Pose;
  about?: Partial<PointBatchHeaderMessage>; // more for its batch header
}

interface Sent {
  cloud: PlacedCloud;
  sequence: number; // of its batch, on this connection
  onStored: () => void;
}

// Sends a live map to a server. When the server is behind, send() makes the caller wait; when
// the connection is lost, the session is picked up again and the clouds it had not stored are
// sent again. None is left out while the caller goes on waiting.
export class MapPublisher {
  stored = 0;
  private ws: WebSocket | null = null;
  private ready = false; // this connection's session is acknowledged
  private created = false;
  private closing = false;
  private sequence = 0;
  private unstored: Sent[] = [];
  private readonly waiting: Array<() => void> = [];

  constructor(
    private readonly serverUrl: string, // ws://host:port/ws/ingest
    private readonly sessionId: string,
    private readonly publisherId = 'live-join',
    private readonly frameId = 'joined_live',
  ) {}

  // The first call connects; the session is made then, so no walk leaves an empty map.
  // Resolves when there is room for another. onStored runs once the server has it on disk.
  async send(cloud: PlacedCloud, onStored: () => void = () => {}): Promise<void> {
    this.ws ??= this.connect();
    const sent: Sent = { cloud, sequence: 0, onStored };
    this.unstored.push(sent);
    if (this.ready) this.transmit(sent);
    while (this.unstored.length >= MAX_UNSTORED && !this.closing) {
      await new Promise<void>((resolve) => this.waiting.push(resolve));
    }
  }

  private transmit(sent: Sent): void {
    const { cloud } = sent;
    const { payload, bounds } = encodeDeskewed(cloud.points);
    if (payload.byteLength === 0) {
      this.unstored.splice(this.unstored.indexOf(sent), 1); // nothing in it to store
      this.wake();
      return;
    }
    const common = { session_id: this.sessionId, publisher_id: this.publisherId, timestamp: new Date().toISOString() };
    const poseSequence = ++this.sequence;
    this.sendJson({ type: 'pose_update', ...common, sequence: poseSequence, pose: cloud.pose });
    sent.sequence = ++this.sequence;
    this.sendJson({
      type: 'point_batch_header',
      ...common,
      sequence: sent.sequence,
      pose_sequence: poseSequence,
      point_count: payload.byteLength / POINT_STRIDE_BYTES,
      point_format: POINT_FORMAT,
      encoding: 'binary_le',
      compression: 'none',
      stride_bytes: POINT_STRIDE_BYTES,
      bounds_local: bounds,
      ...cloud.about,
    });
    this.ws!.send(payload, { binary: true });
  }

  private wasStored(): void {
    this.stored += 1;
    this.unstored.shift()?.onStored();
    this.wake();
  }

  private wake(): void {
    for (const resolve of this.waiting.splice(0)) resolve();
  }

  // Resolves when the server has everything that was sent, however long it is away.
  async allStored(): Promise<void> {
    while (this.unstored.length > 0) await new Promise<void>((resolve) => this.waiting.push(resolve));
  }

  // Ends the session once the server has everything that was sent.
  async close(): Promise<void> {
    this.closing = true;
    this.wake();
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
        publisher_id: this.publisherId,
        sequence: ++this.sequence,
      });
    } else {
      console.error(
        `${this.sessionId}: no connection to the map server at the end; the map stays open there` +
          `, without its last ${this.unstored.length} spins`,
      );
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
      const session = { protocol_version: PROTOCOL_VERSION, session_id: this.sessionId, publisher_id: this.publisherId };
      this.sendJson(
        this.created
          ? { type: 'resume_session', ...session, last_client_sequence: 0 }
          : {
              type: 'create_session',
              ...session,
              started_at: new Date().toISOString(),
              frame_id: this.frameId,
              units: 'meters',
            },
      );
    });
    ws.on('message', (data) => {
      const message = JSON.parse(data.toString()) as { type: string; server_sequence?: number; message?: string };
      if (message.type === 'session_ack') {
        const at = message.server_sequence ?? 0;
        // Stored just before the connection broke, and never acknowledged.
        while (this.unstored[0]?.sequence && this.unstored[0].sequence <= at) this.wasStored();
        this.sequence = at;
        this.created = true;
        this.ready = true;
        for (const sent of [...this.unstored]) this.transmit(sent);
      } else if (message.type === 'point_batch_ack') {
        this.wasStored();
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
      setTimeout(() => {
        if (!this.closing) this.ws = this.connect();
      }, RECONNECT_MS);
    });
    return ws;
  }
}
