// The flasher pages' English/Russian strings: no framework, no network. The tables are strings.en.js (the source)
// and strings.ru.js; tools/test_flasher_i18n.mjs fails on a key missing from either, on placeholders that differ, and
// on static page text that is not the English table's.
//
//   t(key, params)    plain text (for textContent and attributes); `{name}` placeholders filled with String(value)
//   th(key, params)   HTML: a `*_html` entry is trusted static markup from the table, a plain entry is escaped; every
//                     parameter is escaped unless it is raw(html) (markup the page built with esc())
//   applyStatic()     data-i18n (text), data-i18n-html (a `*_html` entry), data-i18n-attr ("placeholder:key,title:key")
//   live(el, fn)      el.innerHTML = fn(), again on a language switch unless the page wrote something else there since
//   initLang()        ?lang=, then localStorage, then navigator.language (ru* -> ru), else en; the EN | RU switch
// Only the words change with the language: decisions (safety gates, plans, refusals) never read translated text.
import en from './strings.en.js';
import ru from './strings.ru.js';

export const STRINGS = Object.freeze({en, ru});
export const LANGS = Object.freeze(['en', 'ru']);
export const DEFAULT_LANG = 'en';
export const STORAGE_KEY = 'zigbee-rs-flasher-lang';

let current = DEFAULT_LANG;
const listeners = [];
const lives = new Map();

export const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
const RAW = Symbol('raw');
export const raw = (html) => ({[RAW]: String(html ?? '')});
export const isHtmlKey = (key) => key.endsWith('_html');

const norm = (v) => {
  const l = String(v ?? '').trim().toLowerCase();
  return LANGS.includes(l) ? l : null;
};

// The language to show: an explicit ?lang= or stored choice (en|ru), then the browser's language.
export function pickLang({param = null, stored = null, language = null} = {}) {
  return norm(param) || norm(stored) || (/^ru\b/i.test(String(language ?? '')) ? 'ru' : DEFAULT_LANG);
}

export const getLang = () => current;
export function setLang(lang) {
  current = norm(lang) || DEFAULT_LANG;
  return current;
}

function lookup(key) {
  const s = STRINGS[current][key] ?? STRINGS[DEFAULT_LANG][key];
  if (s === undefined) throw new Error(`i18n: no string ${key}`);
  return s;
}
const fill = (s, params, render) => s.replace(/\{(\w+)\}/g, (m, name) => (name in params ? render(params[name]) : m));

export function t(key, params = {}) {
  if (isHtmlKey(key)) throw new Error(`i18n: ${key} is markup, use th()`);
  return fill(lookup(key), params, (v) => String(v ?? ''));
}

export function th(key, params = {}) {
  const s = lookup(key);
  return fill(isHtmlKey(key) ? s : esc(s), params, (v) => (v && typeof v === 'object' && RAW in v ? v[RAW] : esc(v)));
}

export function applyStatic(root = document) {
  for (const el of root.querySelectorAll('[data-i18n]')) el.textContent = t(el.dataset.i18n);
  for (const el of root.querySelectorAll('[data-i18n-html]')) el.innerHTML = th(el.dataset.i18nHtml);
  for (const el of root.querySelectorAll('[data-i18n-attr]')) {
    for (const pair of el.dataset.i18nAttr.split(',')) {
      const [attr, key] = pair.split(':').map((x) => x.trim());
      el.setAttribute(attr, t(key));
    }
  }
}

// Content that follows the language: shown now, rebuilt on a switch while the element still shows it.
export function live(el, fn) {
  el.innerHTML = fn();
  lives.set(el, {fn, html: el.innerHTML});
}

// A number as the language writes it: 1.25 / 1,25.
export function num(x, digits) {
  const s = digits === undefined ? String(x) : Number(x).toFixed(digits);
  return current === 'ru' ? s.replace('.', ',') : s;
}

export const onLangChange = (fn) => listeners.push(fn);

function refresh() {
  document.documentElement.lang = current;
  applyStatic();
  for (const [el, entry] of lives) {
    if (!el.isConnected || el.innerHTML !== entry.html) { lives.delete(el); continue; }
    el.innerHTML = entry.fn();
    entry.html = el.innerHTML;
  }
  for (const b of document.querySelectorAll('[data-lang]')) b.setAttribute('aria-pressed', String(b.dataset.lang === current));
  for (const fn of listeners) fn(current);
}

function store(lang) {
  try { localStorage.setItem(STORAGE_KEY, lang); } catch { /* private mode */ }
}

export function switchLang(lang) {
  if (setLang(lang) === lang) store(lang);
  const url = new URL(location.href);
  if (url.searchParams.has('lang')) {
    url.searchParams.set('lang', current);
    history.replaceState(history.state, '', url);
  }
  refresh();
}

// Picks the language, translates the page and fills `#lang-switch` with EN | RU.
export function initLang() {
  let stored = null;
  try { stored = localStorage.getItem(STORAGE_KEY); } catch { /* private mode */ }
  const param = new URLSearchParams(location.search).get('lang');
  setLang(pickLang({param, stored, language: navigator.language}));
  if (norm(param)) store(current);
  const box = document.getElementById('lang-switch');
  if (box) {
    box.textContent = '';
    LANGS.forEach((lang, i) => {
      if (i) box.append(' | ');
      const b = document.createElement('button');
      b.type = 'button';
      b.dataset.lang = lang;
      b.textContent = lang.toUpperCase();
      b.lang = lang;
      b.title = STRINGS[lang]['common.lang_name'];
      b.addEventListener('click', () => switchLang(lang));
      box.append(b);
    });
  }
  refresh();
  return current;
}
