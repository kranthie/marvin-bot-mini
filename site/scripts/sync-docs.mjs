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
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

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
  'electrical/README.md': { slug: 'build/power', title: 'Power wiring' },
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
  if (/^([a-z]+:|#|\/\/)/i.test(target)) return target; // absolute URL, anchor or protocol-relative
  const [p, hash = ''] = target.split('#');
  const anchor = hash ? `#${hash}` : '';
  const rel = path.posix.normalize(path.posix.join(path.posix.dirname(fromFile), p));
  if (PAGES[rel]) return pageUrl(PAGES[rel].slug, anchor);
  if (MEDIA_EXT.test(rel) && fs.existsSync(path.join(REPO, rel))) {
    const dest = path.join(MEDIA, rel);
    fs.mkdirSync(path.dirname(dest), { recursive: true });
    fs.copyFileSync(path.join(REPO, rel), dest);
    return `${BASE}/repo-media/${rel}`;
  }
  const isDir = fs.existsSync(path.join(REPO, rel)) && fs.statSync(path.join(REPO, rel)).isDirectory();
  return `${GITHUB}/${isDir ? 'tree' : 'blob'}/main/${rel}${anchor}`;
}

// Animated WebP stores its canvas dimensions (minus one) in the VP8X chunk header.
// Reserve that space so a phone can load just the clips near the reader.
function skillImage(src, alt, title) {
  const bytes = fs.readFileSync(path.join(SITE, 'public', src.slice(BASE.length)));
  const size = bytes.toString('ascii', 12, 16) === 'VP8X'
    ? ` width="${bytes.readUIntLE(24, 3) + 1}" height="${bytes.readUIntLE(27, 3) + 1}"` : '';
  const escape = (s) => s.replaceAll('&', '&amp;').replaceAll('"', '&quot;').replaceAll('<', '&lt;');
  const tooltip = title ? ` title="${escape(title.trim().slice(1, -1))}"` : '';
  const img = `<img src="${escape(src)}" alt="${escape(alt)}"${tooltip}${size} loading="lazy" decoding="async">`;
  return `<a href="${escape(src)}">${img}</a>`;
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
    .replace(/[*_`>#]/g, '')
    .replace(/\s+/g, ' ')
    .trim();
}

const yaml = (s) => JSON.stringify(s); // a JSON string is a valid YAML scalar

function sync() {
  fs.rmSync(MEDIA, { recursive: true, force: true });
  const written = [];
  for (const [src, { slug, title }] of Object.entries(PAGES)) {
    const file = path.join(REPO, src);
    if (!fs.existsSync(file)) {
      console.warn(`skipped (missing): ${src}`);
      continue;
    }
    let md = fs.readFileSync(file, 'utf8');
    const h1 = md.match(/^# (.+)$/m);
    const pageTitle = title || (h1 ? h1[1].trim() : slug);
    if (h1) md = md.replace(h1[0], '');
    // status badges belong on GitHub; on the site they would stack up as separate images
    md = md.replace(/^\[?!\[[^\n]*(?:badge\.svg|shields\.io)[^\n]*\n/gm, '');
    md = convertAlerts(md);
    // Markdown links and images, outside code blocks
    md = md
      .split(/(^```[\s\S]*?^```)/m)
      .map((chunk, i) =>
        i % 2
          ? chunk
          : chunk.replace(/(!?)\[([^\]]*)\]\(([^)\s]+)(\s+"[^"]*")?\)/g, (m, bang, text, url, t = '') => {
              const target = rewriteLink(url, src);
              if (bang && target.startsWith(`${BASE}/repo-media/docs/media/skills/`) && target.endsWith('.webp')) {
                return skillImage(target, text, t);
              }
              return `${bang}[${text}](${target}${t})`;
            }),
      )
      .join('');
    const firstPara = md.split(/\n\s*\n/).map(plain).find((p) => p.length > 40 && !p.startsWith('|')) || pageTitle;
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

sync();
