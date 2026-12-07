// Shows the notifications the C4 sends (settings_web/push.py). No caching: the app always loads live from the C4.
self.addEventListener("install", () => self.skipWaiting());
self.addEventListener("activate", (e) => e.waitUntil(self.clients.claim()));

self.addEventListener("push", (e) => {
  let d = {};
  try { d = e.data ? e.data.json() : {}; } catch (err) { d = { body: e.data ? e.data.text() : "" }; }
  e.waitUntil(self.registration.showNotification(d.title || "C4", { body: d.body || "", tag: d.tag || "c4", icon: "/icon.png", badge: "/icon.png", data: { url: d.url || "/" } }));
});

self.addEventListener("notificationclick", (e) => {
  e.notification.close();
  const url = new URL((e.notification.data && e.notification.data.url) || "/", self.location.origin).href;
  e.waitUntil((async () => {
    const wins = await self.clients.matchAll({ type: "window", includeUncontrolled: true });
    // app already open: it opens the page itself (a hash-only navigate wouldn't reload it).
    // Message first: iOS can reject focus() for a backgrounded app, which used to skip the message.
    for (const w of wins) { if ("focus" in w) { w.postMessage({ open: new URL(url).hash }); try { await w.focus(); } catch (err) {} return; } }
    if (self.clients.openWindow) await self.clients.openWindow(url);
  })());
});
