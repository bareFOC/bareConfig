import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const WEB_DIR = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const TMP_DIST_DIR = '/tmp/bareconfig-dist';
const LOCAL_DIST_DIR = path.resolve(WEB_DIR, 'dist');
const PORT = Number(process.env.PORT || 3000);
const HOST = '0.0.0.0';

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.mjs': 'application/javascript; charset=utf-8',
  '.wasm': 'application/wasm',
  '.css': 'text/css; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.ico': 'image/x-icon',
  '.json': 'application/json; charset=utf-8',
  '.map': 'application/json; charset=utf-8',
};

function resolveDistDir() {
  if (fs.existsSync(path.join(TMP_DIST_DIR, 'index.html'))) {
    return TMP_DIST_DIR;
  }
  if (fs.existsSync(path.join(LOCAL_DIST_DIR, 'index.html'))) {
    return LOCAL_DIST_DIR;
  }
  return null;
}

let buildInProgress = false;
let buildError = null;

function ensureBuiltInBackground(forceRetry = false) {
  if (resolveDistDir() || buildInProgress || (buildError && !forceRetry)) {
    return;
  }
  buildInProgress = true;
  buildError = null;
  console.log('[bareConfig] WebAssembly bundle not found; starting background Trunk build to /tmp/bareconfig-dist...');
  const cargoBin = path.join(process.env.HOME || '/root', '.cargo', 'bin');
  const env = {
    ...process.env,
    CARGO_TARGET_DIR: process.env.CARGO_TARGET_DIR || '/tmp/cargo-target',
    CARGO_BUILD_JOBS: process.env.CARGO_BUILD_JOBS || '2',
    CARGO_INCREMENTAL: process.env.CARGO_INCREMENTAL || '0',
    CARGO_PROFILE_RELEASE_OPT_LEVEL: process.env.CARGO_PROFILE_RELEASE_OPT_LEVEL || '1',
    CARGO_PROFILE_RELEASE_LTO: process.env.CARGO_PROFILE_RELEASE_LTO || 'false',
    CARGO_PROFILE_RELEASE_DEBUG: process.env.CARGO_PROFILE_RELEASE_DEBUG || '0',
    CARGO_PROFILE_RELEASE_CODEGEN_UNITS: process.env.CARGO_PROFILE_RELEASE_CODEGEN_UNITS || '16',
    PATH: `${cargoBin}:/usr/local/bin:/tmp:${process.env.PATH || ''}`,
  };
  const cmd = [
    'set -e',
    'if ! command -v rustc >/dev/null 2>&1; then',
    '  curl --proto "=https" --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain stable',
    '  "$HOME/.cargo/bin/rustup" target add wasm32-unknown-unknown',
    '  ln -sf "$HOME/.cargo/bin"/* /usr/local/bin/ 2>/dev/null || true',
    'fi',
    'if ! command -v trunk >/dev/null 2>&1; then',
    '  curl -fsSL https://github.com/trunk-rs/trunk/releases/download/v0.22.2/trunk-x86_64-unknown-linux-gnu.tar.gz | tar -xz -C /tmp trunk',
    '  chmod +x /tmp/trunk',
    '  ln -sf /tmp/trunk /usr/local/bin/trunk 2>/dev/null || true',
    'fi',
    'for repo in bareBoot bareFOC barefoc-comms barefoc-master bare-bsp barefoc-registers; do',
    '  if [ ! -d "../../$repo" ]; then git clone --depth 1 "https://github.com/bareFOC/${repo}.git" "../../$repo" & fi',
    'done',
    'wait',
    'if [ ! -d "../../bare-commons" ]; then',
    '  GIT_TERMINAL_PROMPT=0 git clone --depth 1 "https://github.com/bareFOC/bare-commons.git" "../../bare-commons" 2>/dev/null || true',
    'fi',
    'if [ ! -d "../../bare-commons" ] && [ -f "../../bareBoot/crates/bareboot-protocol/src/multibus.rs" ]; then',
    '  node scripts/synth_bare_commons.mjs "../../bare-commons" "../../bareBoot/crates/bareboot-protocol/src/multibus.rs"',
    'fi',
    'trunk build --release --dist /tmp/bareconfig-dist --skip-version-check',
  ].join('\n');

  const logPath = '/tmp/bareconfig-build.log';
  const child = spawn('bash', ['-c', cmd], { cwd: WEB_DIR, stdio: ['ignore', 'pipe', 'pipe'], env });
  const tailLines = [];
  const logStream = fs.createWriteStream(logPath, { flags: 'w' });
  const capture = (chunk) => {
    logStream.write(chunk);
    const lines = chunk.toString('utf8').split(/\r?\n/).filter(Boolean);
    for (const line of lines) {
      tailLines.push(line);
      if (tailLines.length > 40) {
        tailLines.shift();
      }
    }
  };
  child.stdout?.on('data', capture);
  child.stderr?.on('data', capture);

  child.on('exit', (code) => {
    logStream.end();
    buildInProgress = false;
    if (code !== 0) {
      buildError = `Trunk build exited with code ${code}`;
      console.error(`[bareConfig] ${buildError}\n${tailLines.join('\n')}`);
    } else {
      console.log('[bareConfig] WebAssembly bundle ready in /tmp/bareconfig-dist');
    }
  });
}

const server = http.createServer((req, res) => {
  const distDir = resolveDistDir();
  if (!distDir) {
    const forceRetry = (req.url || '').includes('retry=1');
    ensureBuiltInBackground(forceRetry);
    const statusText = buildError
      ? `Build failed: ${buildError}`
      : 'Compiling bareConfig Rust/egui WebAssembly workbench...';
    res.writeHead(200, {
      'Content-Type': 'text/html; charset=utf-8',
      'Cache-Control': 'no-cache',
    });
    if (req.method === 'HEAD') {
      res.end();
      return;
    }
    res.end(`<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta http-equiv="refresh" content="4" />
  <title>bareConfig Workbench</title>
  <style>
    body { margin: 0; min-height: 100vh; display: grid; place-items: center; background: #171212; color: #cbc9ca; font-family: system-ui, sans-serif; }
    .card { padding: 24px 32px; border: 1px solid #2a2424; border-radius: 10px; background: #1e1919; text-align: center; max-width: 440px; }
    h1 { font-size: 18px; margin: 0 0 8px; color: #1eb854; }
    p { font-size: 14px; margin: 0; opacity: 0.85; }
  </style>
</head>
<body>
  <div class="card">
    <h1>bareConfig Workbench</h1>
    <p>${statusText}</p>
  </div>
</body>
</html>`);
    return;
  }

  const urlPath = (req.url || '/').split('?')[0];
  const relPath = urlPath === '/' ? 'index.html' : urlPath.replace(/^\/+/, '');
  let filePath = path.resolve(distDir, relPath);

  if (!filePath.startsWith(distDir)) {
    res.writeHead(403, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end('Forbidden');
    return;
  }

  if (!fs.existsSync(filePath) || fs.statSync(filePath).isDirectory()) {
    filePath = path.join(distDir, 'index.html');
  }

  const ext = path.extname(filePath).toLowerCase();
  const contentType = MIME_TYPES[ext] || 'application/octet-stream';

  res.writeHead(200, {
    'Content-Type': contentType,
    'Cache-Control': ext === '.html' ? 'no-cache' : 'public, max-age=3600',
  });

  if (req.method === 'HEAD') {
    res.end();
    return;
  }

  fs.createReadStream(filePath).pipe(res);
});

server.listen(PORT, HOST, () => {
  console.log(`[bareConfig] Rust egui WASM workbench listening on http://${HOST}:${PORT}`);
  ensureBuiltInBackground();
});
