// Copy the repository's Markdown docs into the Starlight content collection, so the repository
// stays the single source of truth and the site never holds a second, drifting copy.
//
// For each source file in PAGES it:
// - takes the first "# " heading as the page title and the first paragraph as its description;
// - rewrites relative links: to another synced page -> that page's URL; to an image or video in
//   the repository -> a copy under public/repo-media/; to any other repository file -> GitHub;
// - turns GitHub alert blocks (> [!WARNING]) into Starlight asides;
// - sets the page's "Edit page" link to the source file on GitHub.
// Generated files are listed in .gitignore files next to them and are never committed.
import { createHash } from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import sharp from 'sharp';

const SITE = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const REPO = path.resolve(SITE, '..');
const BASE = '/marvin-bot-mini';
const GITHUB = 'https://github.com/kranthie/marvin-bot-mini';
const CONTENT = path.join(SITE, 'src/content/docs');
const MEDIA = path.join(SITE, 'public/repo-media');

// repository file -> site slug (and an optional title when the file's own heading does not suit)
const PAGES = {
  'README.md': { slug: 'overview', title: 'Overview' },
  'docs/README.md': { slug: 'glossary', title: 'Documentation index and glossary' },
  'docs/plan.md': { slug: 'plan' },
  'docs/roadmap.md': { slug: 'roadmap' },
  'docs/requirements.md': { slug: 'requirements' },
  'docs/reframe.md': { slug: 'reframe', title: 'Reframe design review' },
  'docs/decisions.md': { slug: 'decisions' },
  'sim/isaaclab/README.md': { slug: 'simulation/isaac-lab', title: 'Walking in Isaac Lab' },
  'sim/motion/README.md': { slug: 'simulation/motion-tracking', title: 'Motion tracking pipeline' },
  'docs/skills.md': { slug: 'simulation/skills' },
  'docs/assist-training.md': { slug: 'simulation/assist-training' },
  'docs/precision.md': { slug: 'simulation/precision' },
  'docs/fit-kit.md': { slug: 'build/fit-kit' },
  'docs/build-readiness.md': { slug: 'build/readiness' },
  'bom/README.md': { slug: 'build/bom', title: 'Bill of materials' },
  'docs/safety.md': { slug: 'build/safety' },
  'docs/assembly.md': { slug: 'build/assembly' },
  'electrical/README.md': { slug: 'build/power' },
  'CONTRIBUTING.md': { slug: 'project/contributing' },
  'ACKNOWLEDGMENTS.md': { slug: 'project/acknowledgments' },
  'SECURITY.md': { slug: 'project/security' },
  'CODE_OF_CONDUCT.md': { slug: 'project/code-of-conduct' },
  'LICENSES/README.md': { slug: 'project/licences', title: 'Licences' },
};
const MEDIA_EXT = /\.(png|jpe?g|gif|webp|svg|mp4|webm)$/i;
const ALERTS = { NOTE: 'note', TIP: 'tip', IMPORTANT: 'note', WARNING: 'caution', CAUTION: 'danger' };

const pageUrl = (slug, hash = '') => `${BASE}/${slug}/${hash}`;

function rewriteLink(target, fromFile) {
  if (target.startsWith(`https://kranthie.github.io${BASE}/`)) return target.slice('https://kranthie.github.io'.length);
  if (/^([a-z]+:|#|\/\/)/i.test(target)) return target; // absolute URL, anchor or protocol-relative
  const [p, hash = ''] = target.split('#');
  const anchor = hash ? `#${hash}` : '';
  const rel = path.posix.normalize(path.posix.join(path.posix.dirname(fromFile), p));
  if (PAGES[rel]) return pageUrl(PAGES[rel].slug, anchor);
  // Only offer the published workbook, never a local copy with personal progress.
  if (rel === 'bom/bom.xlsx') return `${GITHUB}/raw/main/${rel}`;
  if (MEDIA_EXT.test(rel) && fs.existsSync(path.join(REPO, rel))) {
    const dest = path.join(MEDIA, rel);
    fs.mkdirSync(path.dirname(dest), { recursive: true });
    fs.copyFileSync(path.join(REPO, rel), dest);
    return `${BASE}/repo-media/${rel}`;
  }
  const isDir = fs.existsSync(path.join(REPO, rel)) && fs.statSync(path.join(REPO, rel)).isDirectory();
  return `${GITHUB}/${isDir ? 'tree' : 'blob'}/main/${rel}${anchor}`;
}

const escape = (s) => s.replaceAll('&', '&amp;').replaceAll('"', '&quot;').replaceAll('<', '&lt;');
const previews = new Map();

// Prefer a seekable clip with a static poster. The source animation remains
// accessible at full resolution, even without a compatible video decoder.
async function preview(src) {
  const file = path.join(SITE, 'public', src.slice(BASE.length));
  const { width, height, pages = 1 } = await sharp(file).metadata();
  const suffix = '.preview.webp';
  await sharp(file, { page: Math.floor(pages / 2) })
    .resize({ width: 1600, withoutEnlargement: true })
    .webp({ quality: 90 })
    .toFile(file + suffix);
  let video;
  if (pages > 1) {
    const digest = createHash('sha256').update(fs.readFileSync(file)).digest('hex');
    const clip = path.join(SITE, '.clips', digest + '.mp4');
    if (fs.existsSync(clip)) {
      fs.copyFileSync(clip, file + '.mp4');
      video = src + '.mp4';
    } else if (process.env.GITHUB_ACTIONS) {
      throw new Error(`Missing video for ${src}. Run python site/scripts/build_clips.py first.`);
    }
  }
  return { width, height, animated: pages > 1, still: src + suffix, video, pages };
}

async function docImage(src, alt, title, gallery) {
  if (!previews.has(src)) previews.set(src, preview(src));
  const { width, height, animated, still, video, pages } = await previews.get(src);
  const tooltip = title ? ` title="${escape(title.trim().slice(1, -1))}"` : '';
  if (video) {
    const back = gallery ? '<a href="#skill-index">Back to skill index ↑</a>' : '';
    const frames = src.includes('/media/skills/') ? ` data-frames="${pages}"` : '';
    const player = `<video aria-label="${escape(alt)}" width="${width}" height="${height}"${frames} controls playsinline loop muted preload="none" poster="${escape(still)}" src="${escape(video)}"></video>`;
    const original = `<a href="${escape(src)}" aria-label="Original animation · ${escape(alt)}">Original WebP</a>`;
    return `<span class="doc-clip not-content">${player}<span class="clip-links" data-pagefind-ignore>${original}${back}</span></span>`;
  }
  const img = `<img src="${escape(animated ? src : still)}" alt="${escape(alt)}"${tooltip} width="${width}" height="${height}" loading="lazy" decoding="async">`;
  const content = animated
    ? `<picture><source media="(prefers-reduced-motion: reduce)" srcset="${escape(still)}">${img}</picture><span>Open animation</span>`
    : img;
  return `<a class="doc-figure" href="${escape(src)}">${content}</a>`;
}

async function rewriteMarkdown(md, src) {
  const out = [];
  for (const [i, chunk] of md.split(/(^```[\s\S]*?^```)/m).entries()) {
    if (i % 2) {
      out.push(chunk);
      continue;
    }
    let start = 0;
    for (const match of chunk.matchAll(/(!?)\[([^\]]*)\]\(([^)\s]+)(\s+"[^"]*")?\)/g)) {
      const [raw, bang, text, url, title = ''] = match;
      const target = rewriteLink(url, src);
      out.push(chunk.slice(start, match.index));
      if (bang && target.startsWith(`${BASE}/repo-media/`) && /\.(png|webp)$/i.test(target)) {
        out.push(docImage(target, text, title, src === 'docs/skills.md' && target.includes('/media/skills/')));
      } else {
        out.push(`${bang}[${text}](${target}${title})`);
      }
      start = match.index + raw.length;
    }
    out.push(chunk.slice(start));
  }
  return (await Promise.all(out)).join('');
}

// Keep the order, groups and labels from the Markdown gallery. Derive the
// fragments from filenames so controller metrics can change without breaking links.
export function indexSkills(md) {
  const sections = md.split(/(?=^## )/m);
  const groups = [];
  const options = [];
  const caption = /^\*\*([^*\n]+)\*\*([^\n]*)(\n\s*!\[[^\]]*\]\(media\/skills\/([\w-]+)\.webp(?:\s+"[^"]*")?\))/gm;
  for (let i = 1; i < sections.length; i++) {
    const heading = escape(sections[i].split('\n', 1)[0].slice(3).trim());
    const links = [];
    sections[i] = sections[i].replace(caption, (_, label, details, image, file) => {
      const id = 'skill-' + file.replaceAll('_', '-');
      const errors = details.match(/hands (\d+(?:\.\d+)?) cm, feet (\d+(?:\.\d+)?) cm/);
      const gripper = details.match(/gripper (\d+(?:\.\d+)?)° RMS/);
      if (!errors || (details.includes('gripper') && !gripper)) {
        throw new Error(`Check the tracking error units in the ${file} caption in docs/skills.md`);
      }
      const angle = gripper ? ` data-gripper="${gripper[1]}"` : '';
      links.push(`<a href="#${id}" data-hands="${errors[1]}" data-feet="${errors[2]}"${angle}>${escape(label)}</a>`);
      return `<div class="skill-clip">\n\n<strong class="skill-name" id="${id}">${escape(label)}</strong>${details}${image}\n\n</div>`;
    });
    if (!links.length) continue;
    options.push(`<option>${heading}</option>`);
    groups.push(`<div><b>${heading}</b><div>${links.join(' ')}</div></div>`);
    sections[i] = `<div class="skill-group">\n\n${sections[i].trim()}\n\n</div>\n\n`;
  }
  sections[0] += `## Skill index

Choose a motion to see the replay. Smaller [tracking errors](#reading-the-results) mean the robot followed its target more closely.

<div class="skill-browser not-content">
  <div class="skill-filters" role="search" aria-label="Filter skills" hidden data-pagefind-ignore>
    <input type="search" aria-label="Search skills" placeholder="Search skills" autocomplete="off">
    <select aria-label="Skill category"><option value="">All categories</option>${options.join('')}</select>
    <div class="skill-summary">
      <span role="status"></span>
      <button type="button" hidden>Reset filters</button>
      <label><input type="checkbox"> Compare errors</label>
    </div>
  </div>
  <nav aria-label="Jump to a skill" class="skill-index">${groups.join('')}</nav>
  <table hidden data-pagefind-ignore>
    <caption>Hands and feet show mean error in cm. Gripper shows RMS error in degrees where measured.</caption>
    <thead><tr>${['Skill', 'Hands', 'Feet', 'Gripper'].map(label =>
      `<th scope="col"><button type="button" data-key="${label.toLowerCase()}">${label}<span aria-hidden="true">↕</span></button></th>`).join('')}</tr></thead>
    <tbody></tbody>
  </table>
</div>

`;
  return sections.join('');
}

function convertAlerts(md) {
  // > [!WARNING]\n> text\n> more  ->  :::caution\ntext\nmore\n:::
  return md.replace(/^> \[!(\w+)\][ \t]*\n((?:>.*(?:\n|$))*)/gm, (_, kind, body) => {
    const text = body.replace(/^> ?/gm, '').trimEnd();
    return `:::${ALERTS[kind.toUpperCase()] || 'note'}\n${text}\n:::\n`;
  });
}

function plain(s) {
  return s
    .replace(/!\[[^\]]*\]\([^)]*\)/g, '')
    .replace(/\[([^\]]*)\]\([^)]*\)/g, '$1')
    .replace(/<[^>]+>/g, '')
    .replace(/^[-+]\s+/gm, '')
    .replace(/[*`>#]/g, '')
    .replace(/\s+/g, ' ')
    .trim();
}

const yaml = (s) => JSON.stringify(s); // a JSON string is a valid YAML scalar

async function sync() {
  fs.rmSync(MEDIA, { recursive: true, force: true });
  const written = [];
  for (const [src, { slug, title }] of Object.entries(PAGES)) {
    const file = path.join(REPO, src);
    if (!fs.existsSync(file)) {
      throw new Error(`Missing source for ${slug}: ${src}`);
    }
    let md = fs.readFileSync(file, 'utf8');
    const h1 = md.match(/^# (.+)$/m);
    const pageTitle = title || (h1 ? h1[1].trim() : slug);
    if (h1) md = md.replace(h1[0], '');
    // status badges belong on GitHub; on the site they would stack up as separate images
    md = md.replace(/^\[?!\[[^\n]*(?:badge\.svg|shields\.io)[^\n]*\n/gm, '');
    md = convertAlerts(md);
    if (slug === 'simulation/skills') md = indexSkills(md);
    md = await rewriteMarkdown(md, src);
    const wiring = `[Trace the cable routes in the 3-D model](${pageUrl('model', '#view=wiring')}).`;
    if (slug === 'build/assembly') {
      const torso = `**[Rehearse the torso trial in 3D](${pageUrl('build/guide', '#torso-overview')})** to inspect the six rear seats and four removable rails.`;
      md = md.replace(/^### Torso fit trial$/m, `$&\n\n${torso}`)
        .replace(/^## Wiring$/m, `$&\n\n${wiring}`);
    }
    if (slug === 'build/fit-kit') {
      const knee = `**[Open the knee trial in 3D](${pageUrl('build/guide', '#knee-overview')})** to separate the five prints, inspect the screws and record each fit check.`;
      md = md.replace(/^(?=<a class="doc-figure")/m, `${knee}\n\n`);
    }
    if (slug === 'build/power') md = md.replace(/^```text/m, `${wiring}\n\n$&`);
    const firstPara = md.split(/\n\s*\n/).map(plain).find((p) => p.length > 30 && !p.startsWith('|')) || pageTitle;
    const description = firstPara.length > 200 ? `${firstPara.slice(0, 197).replace(/\s+\S*$/, '')}…` : firstPara;
    const front = [
      '---',
      `title: ${yaml(pageTitle)}`,
      `description: ${yaml(description)}`,
      `editUrl: ${yaml(`${GITHUB}/edit/main/${src}`)}`,
      '---',
      '',
      `<!-- Generated from ${src} by site/scripts/sync-docs.mjs. Edit the source file, not this copy. -->`,
      '',
    ].join('\n');
    const footer = `\n\n---\n\n<small>This page is generated from [\`${src}\`](${GITHUB}/blob/main/${src}) in the repository.</small>\n`;
    const out = path.join(CONTENT, `${slug}.md`);
    fs.mkdirSync(path.dirname(out), { recursive: true });
    fs.writeFileSync(out, front + md.trim() + footer);
    written.push(`${slug}.md`);
  }
  fs.writeFileSync(
    path.join(CONTENT, '.gitignore'),
    `# Generated by site/scripts/sync-docs.mjs from the repository's Markdown\n${written.map((w) => `/${w}`).join('\n')}\n`,
  );
  console.log(`synced ${written.length} pages`);
}

if (import.meta.main) await sync();
