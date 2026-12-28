# Marvin Bot Mini documentation site

The project website, published to GitHub Pages at <https://kranthie.github.io/marvin-bot-mini/>.
The site links to Marvin Bot’s interactive robotics lessons and includes the Mini tools below.

| Part | Where it comes from |
|---|---|
| Home page and scripted skill loop | `src/pages/index.astro`, `src/scripts/marvin-viewer.js` and `src/scripts/marvin-showcase.js` |
| The 3-D model page (layers, assembly, scripted skills, joints) | `src/content/docs/model.mdx`, with its viewer, controls and styles in `src/model/` |
| Parts checklist | `src/components/PartsChecklist.astro` and the local checklist’s public catalog |
| 3D assembly guide | `src/pages/build/guide.astro`, `src/assembly/` and `scripts/build_guide.py` |
| Illustrated assembly guide | `src/components/AssemblyGuide.astro`, `docs/assembly.md` and `src/model/design.js` |
| Documentation and skills | Repository Markdown copied by `scripts/sync-docs.mjs` and site pages in `src/content/docs/` |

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
  It compares reflected triangles before sharing left and right mesh buffers.
  The remaining mesh data uses lossless delta and zlib compression. Keep
  `encode_mesh_data()` and `decodeBin()` in sync.
- **Parts checklist** at `/marvin-bot-mini/build/checklist/` runs
  `python tools/bom/checklist.py --catalog` at build time. This uses the workbook and
  print comparison, without reading progress. The browser saves the same JSON format
  as the local tool, under a separate storage key. Backups preserve retired IDs.
  Keep the schema compatible with `bom/checklist.html` and `tools/bom/checklist.py`.
- **3D assembly guide** at `/marvin-bot-mini/build/guide/` starts at the overview.
  Choose a phase, expand a group of steps and select an action. Only the knee and
  torso are unpowered fit trials. The full frame is a design review. Step checks
  and problems stay in the browser. Use **Fit log → Export log** to move to a
  different browser or to the standalone HTML, then import the JSON there.
  **BOM & plates** lists all three fit-only 3MFs and the matching CAD fit report.
  **Step BOM** includes already-fitted parts. **Phase BOM** counts reused items
  once. On the same site, opening a BOM line links to the matching checklist item.
  The standalone guide embeds the plates and report. External references and
  the separate parts checklist need a connection.
  Deep links include `#plan-knee`, `#knee-overview`, `#torso-overview`,
  `#left-inside~2` (second action) and `#frame-1`.
  Maintain the group order in `src/assembly/plan.js`, step instructions in
  `trials.js` and `frame.js`, and individual actions in `trial-actions.js` and
  `frame-actions.js`. Keep step IDs stable so saved observations still match.
  Updated checks start unchecked. Keep the old check text in `log.js` for migration.
  Run `python site/scripts/build_guide.py` from the repository root after changing the CAD
  or either geometry collector (`guide_fit.py` and `guide_frame.py`). The site tests
  read the generated, git-ignored `public/guide/model/assembly.js` directly.
  Regenerate `public/guide/plates/` with `python site/scripts/guide_plates.py`.
  Layouts use separate objects, millimetres, and a 220 mm square bed. Each 3MF
  contains geometry only. Use your slicer to check the profile, brims, supports
  and actual stock. The plates use extra PAHT-CF beyond the standard design.
  Update the allocations in `trial-bom.js` and `frame-bom.js` when steps change.
  `inventory.js` validates them against the public catalog and plate manifest.
- **Illustrated assembly guide** reads the numbered hardware table and crops the drawings in
  `docs/media/assembly_steps.png`. Update `src/components/assembly-review.js` when
  changing the order or the corresponding 3-D stages. Link to a drawing with
  `/marvin-bot-mini/build/assembly/#assembly-step-8`.
- **Skill search** uses section headings and errors in the original `docs/skills.md`
  captions. Sort the comparison table to compare errors. The gallery keeps its source
  order and existing links. Missing gripper measurements appear as a dash.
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

You need Node.js 22.22 or later and the repository's Python environment. The checklist
build uses the Python interpreter in `.venv` or on your path. Set `PYTHON` to override it.

```bash
pip install -e ".[cad]" imageio-ffmpeg==0.6.0
python -m cad.build && python site/scripts/build_model.py
python site/scripts/build_guide.py
python site/scripts/guide_plates.py
python site/scripts/test_guide_plates.py
python site/scripts/build_clips.py
cd site
npm ci
npm test               # model, assembly, motions, skill search and checklist
npm run dev            # http://localhost:4321/marvin-bot-mini/
npm run build          # the static site in dist/
npm run guide:offline  # single-file workbench guide in ../outputs/ after building
npm run check-links    # internal links, assets, metadata, parts, assembly and skill index
```

`.github/workflows/pages.yml` does the same on every push to `main` that touches the site, the docs
or the design, and deploys `dist/` to GitHub Pages.
