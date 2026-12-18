# Project page

A static site. Serve the folder with any web server, or copy it to a GitHub Pages repository.

Live at https://flocknavigation.github.io (repository `flocknavigation/flocknavigation.github.io`). To update it: `git add -A && git commit -m "..." && git push`.
It needs a server: opening `index.html` as a file does not load the scripts.

```bash
python3 -m http.server 8000
```

- `js/nmpc.js`: LiDAR, point cloud processing and the follower NMPC that run in the demo. The constants at the top say which values come from the paper and which were set for the page.
- `js/world.js`: the 3D course (three.js 0.170 from jsDelivr). `js/pi.js`: the Raspberry Pi board. `js/site.js`: opening, demo, figures, charts.
- `node tools/check.mjs`: runs the controller over the paper's route, checks clearance and spacing, and rewrites `data/run.json`, which the opening replays.
- Japanese: each element keeps its Japanese text in `data-ja` beside the English; text made by scripts uses `tx(en, ja)` in `js/site.js`. After changing Japanese text, run `python3 tools/font_ja.py <NotoSansJP.ttf>`. Add `#ja` to the address to open the page in Japanese.
- `node tools/bench.mjs`: scores how the demo feels, with six kinds of simulated players and laps of the paper's route. Lower is better. `SPEEDS=1,1.5,2,2.5` sets the flock speeds (m/s) and `COUNT=3` the number of followers. `node tools/tune.mjs <minutes> <log.tsv>` searches the settings the paper does not give, over 1 to 2.5 m/s. Logs are in `../tuning/`.
- Speed: `setSpeed(v)` in `js/nmpc.js` sets the flock's speed and scales the settings listed in `P.grow`. The page offers 1 to 2.5 m/s and 2 to 4 followers.
- `python3 tools/mesh.py <STL folder> data/husky.json`: repacks the Husky meshes.
- The three-minute film plays from YouTube. The two video ids are in `data-film` on the narration buttons in `index.html`; `js/site.js` builds the player address from them. The masters are in the folder above.
- `node tools/shot.mjs <url> <folder> <width> <height> <name::position>`: screenshots.
