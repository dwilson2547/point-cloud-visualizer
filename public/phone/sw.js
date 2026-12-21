// Offline copy of the phone page: answer from the copy at once and refresh it in the
// background, so it never waits for the network. A new version shows one load later.
const CACHE = 'pcv-edge';
const FILES = ['index.html', 'manifest.json', 'icon.svg'];

self.addEventListener('install', (event) => {
  event.waitUntil(caches.open(CACHE).then((cache) => cache.addAll(FILES)).then(() => self.skipWaiting()));
});
self.addEventListener('activate', (event) => event.waitUntil(self.clients.claim()));

self.addEventListener('fetch', (event) => {
  if (event.request.method !== 'GET' || !event.request.url.startsWith(self.registration.scope)) return;
  // The page is index.html whatever its query (?stage=...) and also as the bare folder.
  const key = event.request.mode === 'navigate' ? 'index.html' : event.request;
  const refresh = caches.open(CACHE).then(async (cache) => {
    const fresh = await fetch(key, { cache: 'no-cache' });
    if (fresh.ok) await cache.put(key, fresh.clone());
    return fresh;
  });
  event.waitUntil(refresh.catch(() => {}));
  event.respondWith(caches.open(CACHE).then((cache) => cache.match(key)).then((copy) => copy ?? refresh));
});
