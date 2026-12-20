/* Offline Chromium harness for the G1 course web client. Every request terminates
 * inside this process. Only recordings and test fixtures are returned to pages.
 * To capture a reference: node app/tests/g1_console_fixture.cjs WEB_DIR OUT_DIR
 */
'use strict';
const {execFileSync} = require('node:child_process');
const assert = require('node:assert/strict');
const path = require('node:path');
const fs = require('node:fs');

const origin = 'https://g1.invalid';
const app = path.resolve(__dirname, '..');
const pythonEnv = require('../config/b_runtime.json').conda_prefix;
const cachedBrowser = process.env.G1_TEST_BROWSER_DIR || path.join(app,'runtime/browser-cache');
const withCache = fs.existsSync(path.join(cachedBrowser, 'playwright'));
const bin = name => path.join(cachedBrowser, name);
const fixtures = new Map();

async function launch() {
  const {chromium} = require(withCache ? bin('playwright') : 'playwright');
  const env = {...process.env};
  if (withCache) {
    env.LD_LIBRARY_PATH = [path.join(pythonEnv, 'lib'), bin('libroot/usr/lib/x86_64-linux-gnu'), env.LD_LIBRARY_PATH].filter(Boolean).join(':');
    env.FONTCONFIG_FILE = bin('fonts.conf');
  }
  return chromium.launch({
    env, headless: true,
    executablePath: withCache ? bin('chrome-headless-shell-linux64/chrome-headless-shell') : undefined,
    args: ['--no-proxy-server', '--disable-background-networking', '--disable-component-update',
      '--host-resolver-rules=MAP * ~NOTFOUND', '--disable-gpu'],
  });
}

function load(web) {
  if (!fixtures.has(web)) {
    const python = process.env.G1_TEST_PYTHON || path.join(pythonEnv, 'bin/python');
    const result = execFileSync(python, ['-B', path.join(__dirname, 'g1_console_fixture.py'), web], {
      encoding: 'utf8', maxBuffer: 16 * 1024 * 1024, env: {...process.env, OPENBLAS_NUM_THREADS:'1'},
    });
    const {files, frames, ...data} = JSON.parse(result);
    for (const file of Object.values(files)) {
      if (!file.base64) continue;
      file.body = Buffer.from(file.base64, 'base64');
      delete file.base64;
    }
    for (const key in frames) frames[key] = frames[key].map(name => fs.readFileSync(name));
    fixtures.set(web, {files, frames, data});
  }
  return fixtures.get(web);
}

async function createFixture(browser, options = {}) {
  const {width = 1366, height = 768, web = path.join(app, 'web'), ...contextOptions} = options;
  const {files, frames, data} = load(web);
  const context = await browser.newContext({
    viewport: {width, height}, locale:'zh-CN', ...contextOptions, serviceWorkers: 'block',
  });
  const f = {
    ...structuredClone(data), context, page: await context.newPage(),
    chat: {phase: 'idle', navigation: {status: 'idle'}, messages: []},
    posts: [], requests: [], errors: [], routes: Object.create(null), alternate: false,
    counts: Object.create(null), poseSeq: 0,
    open: (url = '/') => f.page.goto(origin + url, {waitUntil:'domcontentloaded'}),
    close: () => context.close(),
  };
  f.page.setDefaultTimeout(6000);
  f.page.on('pageerror', error => f.errors.push(String(error)));
  await context.routeWebSocket('**/*', socket => socket.close());
  await context.route('**/*', async route => {
    const request = route.request(), url = new URL(request.url());
    const path = url.pathname, method = request.method();
    const entry = {path, method};
    f.requests.push(entry);
    const n = f.counts[path] = (f.counts[path] || 0) + 1;
    if (url.origin !== origin) {
      f.errors.push('Blocked external request ' + url.origin);
      return route.abort();
    }
    if (method === 'POST') {
      const body = request.postDataJSON();
      f.posts.push({path, body});
      entry.body = body;
    }
    if (f.routes[path]) return f.routes[path](route, entry);
    if (method === 'POST' && path === '/pose') return route.fulfill({json:{seq: ++f.poseSeq}});
    if (method !== 'GET' && method !== 'HEAD') {
      return route.fulfill({status:409, json:{error:'隔离测试已拦截指令'}});
    }
    const replies = {
      '/course/state':f.state, '/chat/state':f.chat, '/api/district/state':f.district,
      '/api/district/locations':f.locations, '/api/oracle/robot_state':f.robot,
      '/api/oracle/map':f.map, '/api/oracle/locations':f.local,
      '/pose/status':{ready:true, applied_seq:f.poseSeq, requested_seq:f.poseSeq},
    };
    if (Object.hasOwn(replies, path)) return route.fulfill({json:replies[path]});
    if (path === '/camera' || path === '/overhead') {
      // Use a second recorded frame only for explicit pixel-change tests.
      await new Promise(resolve => setTimeout(resolve, path === '/overhead' ? 140 : 200));
      if (f.page.isClosed()) return;
      return route.fulfill({contentType:'image/jpeg', body:frames[path][f.alternate ? n % 2 : 0],
        headers:{'X-Frame-Sequence':String(n), 'X-Observer-Pose-Seq':String(f.poseSeq),
          'X-Frame-Tier':url.searchParams.get('tier') || 'full', 'ETag':'"sample-' + n + '"'}});
    }
    const file = files[path + url.search] || files[path];
    if (file) return route.fulfill(file);
    if (path === '/favicon.ico') return route.fulfill({status:204});
    if (path === '/media/config') return route.fulfill({status:503, json:{}});
    f.errors.push('Unexpected request ' + path);
    return route.fulfill({status:404});
  });
  return f;
}

module.exports = {launch, createFixture};

async function captureBefore(web, out) {
  assert(web && out, 'Expected WEB_DIR OUT_DIR');
  fs.mkdirSync(out, {recursive:true});
  const browser = await launch();
  try {
    for (const [width, height] of [[1366, 768], [1920, 1080], [390, 844]]) {
      const f = await createFixture(browser, {width, height, web});
      await f.open();
      await f.page.waitForFunction(() => ['overhead','cam','mini-map'].every(id =>
        document.getElementById(id)?.naturalWidth > 0) && document.querySelectorAll('#course-product option').length === 52);
      await f.page.evaluate(() => document.fonts.ready);
      const file = path.join(out, 'before-' + width + 'x' + height + '.png');
      await f.page.screenshot({path:file});
      assert.deepEqual(f.posts.filter(entry => entry.path !== '/pose'), []);
      assert.deepEqual(f.errors, []);
      console.log(file, f.counts);
      await f.close();
    }
  } finally {
    await browser.close();
  }
}

if (require.main === module) captureBefore(...process.argv.slice(2)).catch(error => {
  console.error(error);
  process.exitCode = 1;
});
