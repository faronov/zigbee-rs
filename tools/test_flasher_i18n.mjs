// node --test tools/test_flasher_i18n.mjs
// The flasher pages' English/Russian strings (docs/flasher/i18n.js, strings.en.js, strings.ru.js): both tables have
// every key the pages, dmax.js, gate.js and tools/prepare-pages.py use (a missing key fails here, not in a browser),
// the same placeholders and markup, and the static English text in the HTML is the English table's.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {STRINGS, LANGS, pickLang, setLang, getLang, t, th, raw, num, isHtmlKey} from '../docs/flasher/i18n.js';

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), 'utf8');
const PAGES = ['docs/flasher/index.html', 'docs/flasher/console.html', 'docs/flasher/sensor.html'];
const SOURCES = [...PAGES, 'docs/flasher/dmax.js', 'docs/flasher/gate.js', 'docs/flasher/i18n.js', 'tools/prepare-pages.py'];
const {en, ru} = STRINGS;
const PREFIXES = [...new Set(Object.keys(en).map((k) => k.split('.')[0]))];
// Keys the pages build from parts (index.html dmaxRenderPlan: dmax.confirm_${install|update}_${one|many}).
const FAMILIES = [/^dmax\.confirm_(install|update)_(one|many)$/];

const placeholders = (s) => [...s.matchAll(/\{(\w+)\}/g)].map((m) => m[1]).sort();
const tags = (s) => [...s.matchAll(/<\/?[a-z0-9]+/g)].map((m) => m[0]).sort();
const attrs = (s) => [...s.matchAll(/\s(href|class|style|target|rel|title)="([^"]*)"/g)].map((m) => m.slice(1).join('=')).sort();
const squash = (s) => s.replace(/\s+/g, ' ').trim();
const unescape = (s) => s.replace(/&lt;/g, '<').replace(/&gt;/g, '>').replace(/&quot;/g, '"').replace(/&#39;/g, "'").replace(/&amp;/g, '&');

test('both tables have the same keys, placeholders and markup', () => {
  assert.deepEqual(LANGS, ['en', 'ru']);
  assert.deepEqual(Object.keys(ru).sort(), Object.keys(en).sort(), 'keys missing from one table');
  for (const key of Object.keys(en)) {
    for (const [lang, table] of Object.entries(STRINGS)) {
      assert.equal(typeof table[key], 'string', `${lang} ${key}`);
      assert.ok(table[key].trim(), `${lang} ${key} is empty`);
      if (!isHtmlKey(key)) assert.doesNotMatch(table[key], /<[a-z/]/i, `${lang} ${key}: markup in a plain string`);
    }
    assert.deepEqual(placeholders(ru[key]), placeholders(en[key]), `${key}: placeholders`);
    if (isHtmlKey(key)) {
      assert.deepEqual(tags(ru[key]), tags(en[key]), `${key}: markup`);
      assert.deepEqual(attrs(ru[key]), attrs(en[key]), `${key}: links and attributes`);
    }
  }
});

test('the Russian table is Russian', () => {
  // Bare placeholders, names and commands stay as they are; two layouts of placeholders and Latin terms have no
  // Russian word; everything else is translated.
  const same = Object.keys(en).filter((k) => ru[k] === en[k]);
  assert.deepEqual(same.sort(), ['con.error', 'dm.image', 'dmax.backup_how_md5']);
  const latin = Object.keys(ru).filter((k) => !same.includes(k) && !/[А-Яа-яЁё]/.test(ru[k]));
  assert.deepEqual(latin.sort(), ['dmax.write_item_html', 'layout.psram']);
  // No English prose left over (ESP Web Tools' own button labels in <em>, code and quoted names excepted).
  const prose = (s) => s.replace(/<(code|em)>.*?<\/\1>/g, '').replace(/<[^>]*>/g, '').replace(/"[^"]*"|«[^»]*»|\{\w+\}/g, '');
  const english = Object.keys(ru).filter((k) => /\b(the|and|is|not|of|with|from)\b/i.test(prose(ru[k])));
  assert.deepEqual(english, []);
});

// Every element with data-i18n / data-i18n-html in the pages, its key and its HTML content.
function staticTexts(html) {
  const out = [];
  for (const m of html.matchAll(/<(\w+)\b[^>]*?\sdata-i18n(-html)?="([^"]+)"[^>]*>/g)) {
    const [, tag, isHtml, key] = m;
    const open = new RegExp(`<(/?)${tag}\\b[^>]*>`, 'g');
    open.lastIndex = m.index + m[0].length;
    let depth = 1, end;
    for (let n; (n = open.exec(html));) {
      depth += n[1] ? -1 : 1;
      if (!depth) { end = n.index; break; }
    }
    assert.ok(end !== undefined, `unclosed <${tag}> of ${key}`);
    out.push({key, html: !!isHtml, content: html.slice(m.index + m[0].length, end)});
  }
  for (const m of html.matchAll(/<[^>]*\sdata-i18n-attr="([^"]+)"[^>]*>/g)) {
    for (const pair of m[1].split(',')) {
      const [attr, key] = pair.split(':').map((x) => x.trim());
      const value = new RegExp(`\\s${attr}="([^"]*)"`).exec(m[0]);
      out.push({key, html: false, content: value ? value[1] : ''});
    }
  }
  return out;
}

test("the pages' static text is the English table's, and every key in them exists", () => {
  let count = 0;
  for (const path of [...PAGES, 'tools/prepare-pages.py']) {
    for (const {key, html, content} of staticTexts(read(path))) {
      count++;
      assert.ok(key in en && key in ru, `${path}: ${key} missing from a table`);
      assert.equal(isHtmlKey(key), html, `${path}: ${key} is ${html ? 'data-i18n-html' : 'data-i18n'}, the key must ${html ? '' : 'not '}end in _html`);
      if (html) assert.equal(squash(content), squash(en[key]), `${path}: ${key}`);
      else {
        assert.doesNotMatch(content, /<[a-z]/i, `${path}: ${key}: data-i18n replaces the element's children`);
        assert.equal(squash(unescape(content)), squash(en[key]), `${path}: ${key}`);
      }
    }
  }
  assert.ok(count > 100, `only ${count} static texts found`);
  // An element whose text is replaced must not hold inputs or buttons (their listeners would be lost).
  for (const path of PAGES) {
    for (const {key, html, content} of staticTexts(read(path))) {
      if (html) assert.doesNotMatch(content, /<(input|button|select|esp-web-install-button)\b|\sid="/, `${path}: ${key}`);
    }
  }
});

test('every key the code uses exists in both tables, and every string is used', () => {
  const code = SOURCES.map(read).join('\n');
  const literal = new RegExp(`['"\`]((?:${PREFIXES.join('|')})\\.[a-z0-9_]+)['"\`]`, 'g');
  const used = new Set([...code.matchAll(literal)].map((m) => m[1]));
  for (const path of [...PAGES, 'tools/prepare-pages.py']) for (const {key} of staticTexts(read(path))) used.add(key);
  for (const key of used) assert.ok(key in en && key in ru, `${key} is used but not in both tables`);
  // Every t()/th() call takes a literal key, a variable holding one, or a key built from a family above.
  for (const m of code.matchAll(/\bt\(\s*`([^`]*)`/g)) {
    assert.ok(FAMILIES.some((f) => f.source.includes(m[1].split('${')[0].replace('.', '\\.'))), `t(\`${m[1]}\`) builds a key no test knows`);
  }
  const unused = Object.keys(en).filter((k) => !used.has(k) && !FAMILIES.some((f) => f.test(k)));
  assert.deepEqual(unused, [], 'strings no page uses');
  for (const f of FAMILIES) assert.equal(Object.keys(en).filter((k) => f.test(k)).length, 4);
});

test('the language: ?lang=, then the stored choice, then the browser, else English', () => {
  assert.equal(pickLang({}), 'en');
  assert.equal(pickLang({language: 'ru-RU'}), 'ru');
  assert.equal(pickLang({language: 'ru'}), 'ru');
  assert.equal(pickLang({language: 'RU'}), 'ru');
  assert.equal(pickLang({language: 'uk-UA'}), 'en');
  assert.equal(pickLang({language: 'run'}), 'en');
  assert.equal(pickLang({language: 'de-DE'}), 'en');
  assert.equal(pickLang({stored: 'ru', language: 'en-US'}), 'ru');
  assert.equal(pickLang({stored: 'en', language: 'ru-RU'}), 'en');
  assert.equal(pickLang({param: 'en', stored: 'ru', language: 'ru'}), 'en');
  assert.equal(pickLang({param: 'ru', stored: 'en'}), 'ru');
  assert.equal(pickLang({param: 'xx', stored: 'ru'}), 'ru', 'an unknown ?lang= falls through');
  assert.equal(pickLang({param: 'fr', stored: 'de', language: 'en'}), 'en');
});

test('t() fills plain text, th() escapes everything but the table\'s own markup and raw()', () => {
  try {
    setLang('ru');
    assert.equal(getLang(), 'ru');
    assert.equal(t('common.no_port', {error: '<b>x</b>'}), 'Порт не выбран: <b>x</b>');
    assert.equal(th('common.no_port', {error: '<b>x</b>'}), 'Порт не выбран: &lt;b&gt;x&lt;/b&gt;');
    assert.equal(th('con.online_html', {ip: '"><script>'}), 'Хаб в сети по адресу <strong>&quot;&gt;&lt;script&gt;</strong>.');
    assert.equal(th('mode.kept', {kept: raw('<code>nvs</code>')}), 'Сохраняется: <code>nvs</code>.');
    assert.equal(th('pp.see_html', {url: 'https://x/"onmouseover="a'}).includes('href="https://x/&quot;onmouseover=&quot;a"'), true);
    assert.throws(() => t('gate.untested_html'), /use th\(\)/);
    assert.throws(() => th('no.such_key'), /no string/);
    assert.equal(num(1.5, 2), '1,50');
    assert.equal(t('unit.mib', {n: num(16)}), '16\u00a0МиБ');
    setLang('xx');
    assert.equal(getLang(), 'en');
    assert.equal(num(1.5, 2), '1.50');
    assert.equal(t('unit.mib', {n: 16}), '16 MiB');
  } finally {
    setLang('en');
  }
});

test('the pages load the strings, show the switch and keep generated output keyed', () => {
  const index = read('docs/flasher/index.html');
  assert.match(index, /import \{t, th, raw, esc, num, live, initLang, onLangChange\} from '\.\/i18n\.js';\n\s*initLang\(\);/);
  for (const path of ['docs/flasher/console.html', 'docs/flasher/sensor.html']) {
    // Served one level down (/flasher/console/, /flasher/sensor/).
    assert.match(read(path), /from '\.\.\/i18n\.js';\n\s*initLang\(\);/, path);
  }
  for (const path of PAGES) assert.match(read(path), /<nav id="lang-switch" class="lang-switch" aria-label="Language"><\/nav>/, path);
  // The page's own HTML escaper is the i18n module's: one esc() for every page.
  assert.doesNotMatch(index, /const esc = /);
  assert.match(read('docs/flasher/dmax.js'), /^import \{t, num\} from '\.\/i18n\.js';$/m);
});
