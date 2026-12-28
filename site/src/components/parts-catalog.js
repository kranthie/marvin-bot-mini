// Build-time only. The public catalog excludes all personal checklist data.
import { execFileSync } from 'node:child_process';
import { existsSync } from 'node:fs';
import { resolve } from 'node:path';

// Astro prerenders from a temporary module location. Resolve from the
// site package (npm) or the repository root (direct node --test runs).
const root = existsSync('tools/bom/checklist.py') ? process.cwd() : resolve('..');
const venv = resolve(root,process.platform === 'win32' ? '.venv/Scripts/python.exe' : '.venv/bin/python');
const python = process.env.PYTHON || (existsSync(venv) ? venv : 'python');
export const catalog = JSON.parse(execFileSync(python, ['tools/bom/checklist.py', '--catalog'], {
  cwd:root, encoding:'utf8', stdio:['ignore', 'pipe', 'inherit'],
}));
