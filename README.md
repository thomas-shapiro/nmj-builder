# nmj-builder

Interactive tool for hand-building candidate "near-miss Johnson solids" by
clicking polygons onto an open edge, one at a time — a companion to
[catalan-like-solid-viewer](https://github.com/thomas-shapiro/catalan-like-solid-viewer)
(fullerene-viewer), reusing its numerical core.

## How it works

1. Place a floor polygon (any number of sides).
2. Click an open (orange) edge and attach another polygon to it. The
   structure live-relaxes after every attach — edges want to stay equal
   length, non-triangle faces want regular interior angles, and it's never
   allowed to go concave or self-intersect.
3. Click an existing face instead of an edge to **surround** it symmetrically
   with copies of a polygon at once (every edge, every 2nd, every 3rd, ...).
4. A vertex is hard-rejected the moment its *idealized* (regular-polygon)
   corner angles would sum to 360° or more — no flat or hyperbolic vertices,
   ever, checked before any geometry is even created.
5. When every edge finds a partner (the open boundary vanishes), the shape
   auto-welds closed, gets canonicalized (Hart's midsphere algorithm), and
   reports its final edge-length ratio — the same `max/min edge length`
   admissibility metric used throughout the near-miss Johnson solid project
   (admissible if < 1.10).

## Run it

Static site, no build step. Serve the directory with any static file server
and open `index.html`, e.g.:

```
python -m http.server 8080
```

## Tests

Headless logic tests (no browser needed) for `geometry.js` + `builder.js`:

```
node test/run_tests.js
```
