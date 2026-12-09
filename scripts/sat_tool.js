// Small local helper for cutting the ground texture out of a Sentinel-2 true-colour COG in the browser
// (scripts/sat_tool.html does the reading with geotiff.js). Serves that page and saves what it POSTs into web/.
// Run from launch.json ("sat-tool"), open http://127.0.0.1:8371/.
const http = require('http'), fs = require('fs'), path = require('path');
const ROOT = __dirname, OUT = path.join(__dirname, '..', 'web');
http.createServer((req, res) => {
  const url = new URL(req.url, 'http://x');
  if (req.method === 'POST' && url.pathname === '/save') {
    const name = path.basename(url.searchParams.get('name') || '');
    if (!/^[\w.-]+\.(webp|jpg|png)$/.test(name)) { res.writeHead(400); return res.end('bad name'); }
    const chunks = [];
    req.on('data', (c) => chunks.push(c));
    req.on('end', () => {
      const buf = Buffer.concat(chunks);
      fs.writeFileSync(path.join(OUT, name), buf);
      res.end('saved ' + name + ' ' + buf.length);
    });
    return;
  }
  const f = path.join(ROOT, url.pathname === '/' ? 'sat_tool.html' : path.basename(url.pathname));
  if (!fs.existsSync(f)) { res.writeHead(404); return res.end(); }
  res.writeHead(200, { 'content-type': f.endsWith('.html') ? 'text/html' : 'application/octet-stream' });
  fs.createReadStream(f).pipe(res);
}).listen(8371, '127.0.0.1');
