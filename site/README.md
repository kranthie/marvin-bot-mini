# Marvin Bot Mini documentation site

The project website, published to GitHub Pages at <https://kranthie.github.io/marvin-bot-mini/>.
It is Marvin Bot's site without its interactive guide, which it links to instead. It has three
parts:

| Part | Where it comes from |
|---|---|
| Home page and scripted skill loop | `src/pages/index.astro`, `src/scripts/marvin-viewer.js` and `src/scripts/marvin-showcase.js` |
| The 3-D model page (layers, assembly, scripted skills, joints) | `src/content/docs/model.mdx`, with its viewer, controls and styles in `src/model/` |
| Documentation | the repository's own Markdown (`README.md`, `docs/`, `sim/*/README.md`, `bom/README.md`, `CONTRIBUTING.md`, …), copied in at build time by `scripts/sync-docs.mjs`; plus two pages written for the site (`src/content/docs/getting-started.md`, `tutorials.md`) |

It is built with [Astro Starlight](https://starlight.astro.build) (MIT) and three.js (MIT).
Dependencies are pinned in `package.json` and `package-lock.json`. The `css-what`
override keeps both SVGO and its selector engine on the patched parser. Remove it
when both resolve to 8.1.0 or later without the override. Check with `npm ls css-what` and
run `npm test`, the build and the link check after updating the lockfile.

## Editing

- **Docs:** edit the Markdown in the repository, never the copies in `src/content/docs/` (they are
  generated and git-ignored; the list is in `src/content/docs/.gitignore`). Relative links between
  synced files become site links; links to other repository files go to GitHub; images are copied.
  To add a document to the site, add it to `PAGES` in `scripts/sync-docs.mjs` and to the sidebar
  in `astro.config.mjs`.
- **The 3-D model:** `scripts/build_model.py` packs the generated URDF, `description/cad_model.yaml`
  and the code-CAD meshes with the optional two-colour regions from `cad/trim.py` into `public/guide/model/marvin_model.js` (git-ignored), used by the home
  page and the 3-D model page. Both viewers share `src/scripts/marvin-render.js`: smooth shading
  that keeps sharp edges, image-based lighting and soft shadows, and the printed parts' colours.
  Both use the rear eye bolts from `cad.frame.back_eyes()` and the routes in
  `description/harness_routes.yaml`. The shared renderer in `src/scripts/marvin-wiring.js`
  follows each cable's supporting links. Free spans are illustrative. The harness adds
  no simulated mass. The Pages workflow regenerates the model on every deploy.
- **Wiring links** open the model at `/marvin-bot-mini/model/#view=wiring`.
  Use `&wire=servo`, `&wire=power`, `&wire=signal` or `&wire=ribbon` to isolate a group.
- **Motion clips** are encoded from the original WebPs. Run `python site/scripts/build_clips.py`
  after changing them. The script checks source timing and caches MP4s by content hash in
  `site/.clips/`. The site shows a still until playback is requested. The frame controls
  step through rendered frames, which can differ from the simulator's sampling rate.
  The original WebPs are always linked. Without the cache, local previews fall back to
  the original animations. The Pages build requires all clip conversions to succeed.
- **Home animation** loops seven scripted skills over 35 seconds. Select a skill to jump
  to it. Dragging or clicking the robot keeps playback running. The loop starts paused
  for reduced motion, and selecting a skill while paused shows its middle pose.
  The walking camera tracks the pelvis, with the grid moving under the planted foot.
  The home page uses black cable jackets. The model page keeps the four route colours.
  The site tests sample the loop at 120 Hz. See the simulation gallery for reference
  comparisons.
- **The link-preview card:** `scripts/social-card.html` draws the finished robot with the site's
  viewer; its header comment gives the headless-browser commands that render
  `public/social-card.png` (GitHub's Social preview, 1280×640) and `public/og-image.png` (the
  site's `og:image`, 1200×630), and the transparent `public/robot-poster.png` shown while the home
  page loads or when WebGL is unavailable. Re-render them when the design changes.

## Building and previewing locally

You need Node.js 22.22 or later and the repository's Python environment (for the 3-D model).

```bash
pip install -e ".[cad]" imageio-ffmpeg==0.6.0
python -m cad.build && python site/scripts/build_model.py
python site/scripts/build_clips.py
cd site
npm ci
npm test               # viewer data, contact geometry, limits and assembly order
npm run dev            # http://localhost:4321/marvin-bot-mini/
npm run build          # the static site in dist/
npm run check-links    # internal links, assets, metadata, headings and skill index
```

`.github/workflows/pages.yml` does the same on every push to `main` that touches the site, the docs
or the design, and deploys `dist/` to GitHub Pages.
