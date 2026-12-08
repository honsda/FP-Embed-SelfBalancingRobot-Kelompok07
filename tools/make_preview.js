/* ---------------------------------------------------------------------
 *  tools/make_preview.js
 *
 *  Extracts the PROGMEM HTML out of the firmware headers and writes
 *  browser-runnable copies to preview/ with a fake telemetry layer
 *  injected. Run it whenever a page changes; the preview is generated,
 *  never hand-edited.
 *
 *      node tools/make_preview.js
 * ------------------------------------------------------------------- */

const fs = require('fs');
const path = require('path');

const root = path.resolve(__dirname, '..');
const mockFile = path.join(root, 'tools', 'preview_mock.js');

const pages = [
  { header: 'include/dashboard_html.h', out: 'preview/index.html', name: 'monitor' },
  { header: 'include/drive_html.h',     out: 'preview/drive.html', name: 'drive'   }
];

const mock = '<script>\n' + fs.readFileSync(mockFile, 'utf8') + '</script>\n';

const banner = `
<div style="background:#3d2f0d;color:#d29922;text-align:center;font-size:11px;
     letter-spacing:.12em;padding:7px;border-bottom:1px solid #4a3a12">
  PREVIEW &middot; SIMULATED DATA &middot; THE REAL PAGE IS SERVED BY THE ESP32 AT 192.168.4.1
</div>
`;

for (const page of pages) {
  const file = path.join(root, page.header);
  const src = fs.readFileSync(file, 'utf8');

  const start = src.indexOf('R"HTML(');
  const end = src.lastIndexOf(')HTML";');
  if (start < 0 || end < 0) {
    console.error('error: no R"HTML( ... )HTML" block in ' + page.header);
    process.exit(1);
  }

  let html = src.slice(start + 7, end);

  /* /drive and / are routes on the ESP32; on file:// they are files. */
  html = html.replace(/href="\/drive"/g, 'href="drive.html"')
             .replace(/href="\/"/g, 'href="index.html"');

  html = html.replace('<body>', '<body>' + banner);

  const idx = html.lastIndexOf('<script>');
  if (idx < 0) {
    console.error('error: no <script> tag in ' + page.header);
    process.exit(1);
  }
  html = html.slice(0, idx) + mock + html.slice(idx);

  const outPath = path.join(root, page.out);
  fs.mkdirSync(path.dirname(outPath), { recursive: true });
  fs.writeFileSync(outPath, html, 'utf8');

  console.log('wrote ' + page.out.padEnd(22) + ' (' + html.length + ' bytes)  ' + page.name);
}
