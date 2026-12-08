// Shows the notifications the C4 sends (settings_web/push.py), and keeps the last page that loaded so the app
// opens at once (with its last data, see index.html): the kept page is shown right away and replaced in the background;
// the page reloads itself with ?fresh (network first) when the C4 has a newer version of it.
const CACHE = "c4-shell-v1", KEEP = ["/", "/app.js", "/c4.png", "/icon.png", "/manifest.json"];
// the app's code is kept per version (/app.js?v=...): the kept page always gets its own code, and a new page brings its code along
const codeOk = (r, key) => r.ok && !r.redirected && r.headers.get("X-C4-UI") === new URL(key, self.location.origin).searchParams.get("v"); // never one version's code under another's address
const keepCode = async (cache, key, r) => {
  await cache.put(key, r);
  for (const k of await cache.keys()) { const u = new URL(k.url); if (u.pathname === "/app.js" && u.pathname + u.search !== key) await cache.delete(k); }
};
self.addEventListener("install", () => self.skipWaiting());
self.addEventListener("activate", (e) => e.waitUntil(self.clients.claim()));

self.addEventListener("fetch", (e) => {
  const req = e.request, url = new URL(req.url);
  if (req.method !== "GET" || url.origin !== self.location.origin) return;
  const nav = req.mode === "navigate", path = url.pathname === "/index.html" ? "/" : url.pathname, fresh = url.searchParams.has("fresh");
  if (!KEEP.includes(path)) return;
  if (path === "/app.js") {
    const key = path + url.search;
    e.respondWith((async () => {
      const cache = await caches.open(CACHE), c = await cache.match(key);
      if (c) return c;
      const any = async () => { for (const k of await cache.keys()) if (new URL(k.url).pathname === "/app.js") return cache.match(k); return null; };
      try {
        const r = await fetch(req);
        if (codeOk(r, key)) { try { await keepCode(cache, key, r.clone()); } catch (err) {} }
        if (r.ok) return r;
        return (await any()) || r;
      } catch (err) { const k = await any(); if (k) return k; throw err; } // C4 unreachable: the kept code still opens the app
    })());
    return;
  }
  e.respondWith((async () => {
    const cache = await caches.open(CACHE);
    const net = fetch(req).then(async (r) => {
      // only the app itself: not a login page, a redirect or a "C4 is offline" page from the proxy
      const html = path === "/" ? await r.clone().text() : "";
      if (r.ok && !r.redirected && (path !== "/" || html.includes("<title>C4 Settings</title>"))) {
        try {
          // the new page's code first: the page is kept only once its code is, so the next open (maybe offline) has both
          const code = (html.match(/\/app\.js\?v=[\w.-]+/) || [])[0];
          let ok = !code || !!(await cache.match(code));
          if (!ok) { const c = await fetch(code); if (codeOk(c, code)) { await keepCode(cache, code, c); ok = true; } }
          if (ok) await cache.put(path, r.clone());
        } catch (err) {}
      }
      return r;
    });
    try { e.waitUntil(net.catch(() => {})); } catch (err) {} // the kept copy is refreshed even when the page was answered without it
    const kept = async () => {
      const c = await cache.match(path); if (!c) return null;
      if (path !== "/") return c;
      const ver = (c.headers.get("X-C4-UI") || "1").replace(/[^\w.-]/g, ""); // the page's version, "1" if kept before it was sent
      const html = (await c.text()).replace("<html lang=\"en\">", `<html lang="en" data-kept="${ver}">`); // tells the page it may be old
      return new Response(html, { headers: { "Content-Type": "text/html; charset=utf-8" } });
    };
    // the app opens at once from the kept page; the C4's copy replaces it in the background (was up to 5 s of black screen)
    if (nav && path === "/" && !fresh) { const k = await kept(); if (k) return k; }
    try {
      const r = await Promise.race([net, new Promise((_, no) => setTimeout(() => no(new Error("slow")), nav ? 5000 : 8000))]);
      if (r.status >= 502 && r.status <= 504) return (await kept()) || r; // proxy says the C4 is offline
      return r;
    } catch (err) {
      net.catch(() => {});
      return (await kept()) || net;
    }
  })());
});
// tells the C4 what this worker saw, so a phone that drops a tap can be traced (never holds up the notification)
const trace = (ev, url) => fetch("/api/push", { method: "POST", credentials: "same-origin", headers: { "Content-Type": "application/json", "X-C4": "1" },
  body: JSON.stringify({ action: "trace", ev, hash: new URL(url || "/", self.location.origin).hash }) }).catch(() => {});
self.addEventListener("push", (e) => {
  let d = {};
  try { d = e.data ? e.data.json() : {}; } catch (err) { d = { body: e.data ? e.data.text() : "" }; }
  // navigate: the phone opens the link itself on a tap (no notificationclick then): iOS never sends notificationclick to an
  // app that is open in the background (WebKit bug 282935). Phones that don't know it ignore it and use notificationclick.
  const url = new URL(d.url || "/", self.location.origin).href;
  e.waitUntil(Promise.all([self.registration.showNotification(d.title || "C4", { body: d.body || "", tag: d.tag || "c4", icon: "/icon.png", badge: "/icon.png", data: { url }, navigate: url }), trace("push", d.url)]));
});

self.addEventListener("notificationclick", (e) => {
  e.notification.close();
  const url = new URL((e.notification.data && e.notification.data.url) || "/", self.location.origin).href;
  e.waitUntil((async () => {
    trace("click", url);
    const hash = new URL(url).hash, t = Date.now();
    // also left where the page looks when it comes back (index.html takeOpen): iOS can drop the message to a
    // suspended app, or list one it already closed, which then reopens at / without the link
    try { await (await caches.open("c4-open")).put("/__open", new Response(JSON.stringify({ hash, t }))); } catch (err) {}
    const wins = await self.clients.matchAll({ type: "window", includeUncontrolled: true });
    // app already open: it opens the page itself (a hash-only navigate wouldn't reload it).
    // Message first: iOS can reject focus() for a backgrounded app, which used to skip the message.
    for (const w of wins) { if ("focus" in w) { w.postMessage({ open: hash, t }); try { await w.focus(); } catch (err) {} return; } }
    if (self.clients.openWindow) await self.clients.openWindow(url);
  })());
});
