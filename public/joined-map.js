// Finding the one map a walk's two recordings share, <walk>-a and <walk>-b.

export function isRecording(sessionId) {
  return /.-[ab]$/.test(sessionId ?? '');
}

// The joined map to show in place of the opened recording, or null when the recording has a
// map of its own or there is none. sessions: what /sessions answers. The full map that
// join-walk makes afterwards comes before the thinned live one, and a later try before an
// earlier one.
export function joinedMapFor(opened, sessions) {
  if (!isRecording(opened)) return null;
  if (sessions.some((s) => s.sessionId === opened && s.pointBatches > 0)) return null;
  const walk = opened.slice(0, -2);
  const maps = [];
  for (const { sessionId, pointBatches, closed } of sessions) {
    if (!sessionId.startsWith(walk) || pointBatches === 0) continue;
    const match = /^-joined(-live)?(?:-(\d+))?$/.exec(sessionId.slice(walk.length));
    // One that join-walk is still writing starts out nearly empty.
    if (match && (match[1] || closed)) maps.push({ sessionId, live: Boolean(match[1]), nth: Number(match[2] ?? 1) });
  }
  maps.sort((a, b) => Number(a.live) - Number(b.live) || b.nth - a.nth);
  return maps[0]?.sessionId ?? null;
}
