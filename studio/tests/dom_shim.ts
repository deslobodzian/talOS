// Minimal offline zero-dependency DOM shim for testing real React 19 mounts
// (`react-dom/client` `createRoot` + `React.act`) in Node without jsdom/happy-dom.

const HTML_NS = 'http://www.w3.org/1999/xhtml';
const DEFAULT_RAF_STEP_MS = 16;

export class ShimEvent {
  readonly type: string;
  readonly bubbles: boolean;
  readonly cancelable: boolean;
  readonly composed: boolean;
  target: ShimEventTarget|null = null;
  currentTarget: ShimEventTarget|null = null;
  eventPhase = 0;
  defaultPrevented = false;
  cancelBubble = false;
  _stopImmediate = false;

  constructor(type: string, init: EventInit = {}) {
    this.type = type;
    this.bubbles = Boolean(init.bubbles);
    this.cancelable = Boolean(init.cancelable);
    this.composed = Boolean(init.composed);
  }

  preventDefault(): void {
    if (this.cancelable) {
      this.defaultPrevented = true;
    }
  }

  stopPropagation(): void {
    this.cancelBubble = true;
  }

  stopImmediatePropagation(): void {
    this.cancelBubble = true;
    this._stopImmediate = true;
  }
}

export class ShimKeyboardEvent extends ShimEvent {
  readonly key: string;
  readonly code: string;
  readonly ctrlKey: boolean;
  readonly metaKey: boolean;
  readonly shiftKey: boolean;
  readonly altKey: boolean;
  readonly repeat: boolean;

  constructor(type: string, init: KeyboardEventInit = {}) {
    super(type, {bubbles: true, cancelable: true, ...init});
    this.key = init.key ?? '';
    this.code = init.code ?? '';
    this.ctrlKey = Boolean(init.ctrlKey);
    this.metaKey = Boolean(init.metaKey);
    this.shiftKey = Boolean(init.shiftKey);
    this.altKey = Boolean(init.altKey);
    this.repeat = Boolean(init.repeat);
  }
}

export class ShimMouseEvent extends ShimEvent {
  readonly button: number;
  readonly buttons: number;
  readonly clientX: number;
  readonly clientY: number;

  constructor(type: string, init: MouseEventInit = {}) {
    super(type, {bubbles: true, cancelable: true, ...init});
    this.button = init.button ?? 0;
    this.buttons = init.buttons ?? 0;
    this.clientX = init.clientX ?? 0;
    this.clientY = init.clientY ?? 0;
  }
}

type ListenerEntry = {
  fn: (event: ShimEvent) => void;
  capture: boolean;
  once: boolean;
};

export class ShimEventTarget {
  private readonly _listeners = new Map<string, ListenerEntry[]>();

  addEventListener(
    type: string,
    listener: EventListenerOrEventListenerObject|((e: ShimEvent) => void)|null,
    options?: boolean|AddEventListenerOptions,
  ): void {
    if (!listener) return;
    const capture = typeof options === 'boolean' ? options : Boolean(options?.capture);
    const once = typeof options === 'object' && options !== null ? Boolean(options.once) : false;
    const fn = typeof listener === 'function'
      ? (listener as (e: ShimEvent) => void)
      : (e: ShimEvent) => listener.handleEvent(e as unknown as Event);
    const list = this._listeners.get(type) ?? [];
    if (!list.some(entry => entry.fn === fn && entry.capture === capture)) {
      list.push({fn, capture, once});
      this._listeners.set(type, list);
    }
  }

  removeEventListener(
    type: string,
    listener: EventListenerOrEventListenerObject|((e: ShimEvent) => void)|null,
    options?: boolean|EventListenerOptions,
  ): void {
    if (!listener) return;
    const capture = typeof options === 'boolean' ? options : Boolean(options?.capture);
    const list = this._listeners.get(type);
    if (!list) return;
    this._listeners.set(
      type,
      list.filter(entry => !(entry.fn === listener && entry.capture === capture)),
    );
  }

  _invokeListeners(event: ShimEvent, capturePhase: boolean): void {
    const list = [...(this._listeners.get(event.type) ?? [])];
    for (const entry of list) {
      if (entry.capture !== capturePhase) continue;
      if (entry.once) {
        this.removeEventListener(event.type, entry.fn, {capture: entry.capture});
      }
      entry.fn.call(this, event);
      if (event._stopImmediate) return;
    }
  }

  _propagationPath(): ShimEventTarget[] {
    return [this];
  }

  private _setEventField(
    event: ShimEvent,
    prop: 'target' | 'currentTarget' | 'eventPhase',
    value: unknown,
  ): void {
    if (event instanceof ShimEvent) {
      (event as unknown as Record<string, unknown>)[prop] = value;
      return;
    }
    // Native Node Event defines target/currentTarget/eventPhase as getter-only on prototype.
    Object.defineProperty(event, prop, {
      value,
      configurable: true,
      writable: true,
    });
  }

  dispatchEvent(event: ShimEvent): boolean {
    this._setEventField(event, 'target', this);
    const path = this._propagationPath();
    // Capture phase: outermost -> target's parent.
    this._setEventField(event, 'eventPhase', 1);
    for (let i = path.length - 1; i >= 1; i--) {
      if (event.cancelBubble) break;
      this._setEventField(event, 'currentTarget', path[i]);
      path[i]._invokeListeners(event, true);
    }
    // Target phase.
    if (!event.cancelBubble) {
      this._setEventField(event, 'eventPhase', 2);
      this._setEventField(event, 'currentTarget', this);
      this._invokeListeners(event, true);
      if (!event._stopImmediate) {
        this._invokeListeners(event, false);
      }
    }
    // Bubble phase.
    if (event.bubbles) {
      this._setEventField(event, 'eventPhase', 3);
      for (let i = 1; i < path.length; i++) {
        if (event.cancelBubble) break;
        this._setEventField(event, 'currentTarget', path[i]);
        path[i]._invokeListeners(event, false);
      }
    }
    this._setEventField(event, 'eventPhase', 0);
    this._setEventField(event, 'currentTarget', null);
    return !event.defaultPrevented;
  }
}

export class ShimNode extends ShimEventTarget {
  readonly nodeType: number;
  readonly nodeName: string;
  parentNode: ShimNode|null = null;
  readonly childNodes: ShimNode[] = [];
  ownerDocument: ShimDocument|null = null;

  constructor(nodeType: number, nodeName: string, ownerDocument: ShimDocument|null = null) {
    super();
    this.nodeType = nodeType;
    this.nodeName = nodeName;
    this.ownerDocument = ownerDocument;
  }

  get parentElement(): ShimElement|null {
    return this.parentNode instanceof ShimElement ? this.parentNode : null;
  }

  get firstChild(): ShimNode|null {
    return this.childNodes[0] ?? null;
  }

  get lastChild(): ShimNode|null {
    return this.childNodes[this.childNodes.length - 1] ?? null;
  }

  get nextSibling(): ShimNode|null {
    if (!this.parentNode) return null;
    const idx = this.parentNode.childNodes.indexOf(this);
    return idx >= 0 ? (this.parentNode.childNodes[idx + 1] ?? null) : null;
  }

  get previousSibling(): ShimNode|null {
    if (!this.parentNode) return null;
    const idx = this.parentNode.childNodes.indexOf(this);
    return idx > 0 ? (this.parentNode.childNodes[idx - 1] ?? null) : null;
  }

  override _propagationPath(): ShimEventTarget[] {
    const path: ShimEventTarget[] = [];
    let cur: ShimNode|null = this;
    while (cur) {
      path.push(cur);
      cur = cur.parentNode;
    }
    if (this.ownerDocument && this.ownerDocument.defaultView &&
        path[path.length - 1] === this.ownerDocument) {
      path.push(this.ownerDocument.defaultView);
    }
    return path;
  }

  contains(other: ShimNode|null): boolean {
    let cur = other;
    while (cur) {
      if (cur === this) return true;
      cur = cur.parentNode;
    }
    return false;
  }

  appendChild<T extends ShimNode>(child: T): T {
    return this.insertBefore(child, null);
  }

  insertBefore<T extends ShimNode>(child: T, refChild: ShimNode|null): T {
    if (child.nodeType === 11) {
      const items = [...child.childNodes];
      for (const item of items) {
        this.insertBefore(item, refChild);
      }
      return child;
    }
    if (child.parentNode) {
      child.parentNode.removeChild(child);
    }
    const idx = refChild ? this.childNodes.indexOf(refChild) : -1;
    if (refChild && idx < 0) {
      throw new Error('Reference node is not a child');
    }
    if (idx >= 0) {
      this.childNodes.splice(idx, 0, child);
    } else {
      this.childNodes.push(child);
    }
    child.parentNode = this;
    return child;
  }

  removeChild<T extends ShimNode>(child: T): T {
    const idx = this.childNodes.indexOf(child);
    if (idx < 0) {
      throw new Error('Node to remove is not a child');
    }
    this.childNodes.splice(idx, 1);
    child.parentNode = null;
    return child;
  }

  replaceChild<T extends ShimNode>(newChild: ShimNode, oldChild: T): T {
    this.insertBefore(newChild, oldChild);
    return this.removeChild(oldChild);
  }

  get textContent(): string {
    return this.childNodes.map(c => c.textContent).join('');
  }

  set textContent(value: string) {
    for (const c of [...this.childNodes]) {
      this.removeChild(c);
    }
    if (value) {
      const doc = this.ownerDocument ?? (this instanceof ShimDocument ? this : null);
      this.appendChild(new ShimText(String(value), doc));
    }
  }

  cloneNode(deep = false): ShimNode {
    const copy = new ShimNode(this.nodeType, this.nodeName, this.ownerDocument);
    if (deep) {
      for (const child of this.childNodes) {
        copy.appendChild(child.cloneNode(true));
      }
    }
    return copy;
  }
}

export class ShimText extends ShimNode {
  data: string;

  constructor(data: string, ownerDocument: ShimDocument|null = null) {
    super(3, '#text', ownerDocument);
    this.data = String(data);
  }

  get nodeValue(): string {
    return this.data;
  }

  set nodeValue(val: string) {
    this.data = String(val);
  }

  override get textContent(): string {
    return this.data;
  }

  override set textContent(val: string) {
    this.data = String(val);
  }

  override cloneNode(): ShimText {
    return new ShimText(this.data, this.ownerDocument);
  }
}

export class ShimComment extends ShimNode {
  data: string;

  constructor(data: string, ownerDocument: ShimDocument|null = null) {
    super(8, '#comment', ownerDocument);
    this.data = String(data);
  }

  get nodeValue(): string {
    return this.data;
  }

  set nodeValue(val: string) {
    this.data = String(val);
  }

  override get textContent(): string {
    return '';
  }

  override set textContent(_val: string) {}

  override cloneNode(): ShimComment {
    return new ShimComment(this.data, this.ownerDocument);
  }
}

export class ShimDocumentFragment extends ShimNode {
  constructor(ownerDocument: ShimDocument|null = null) {
    super(11, '#document-fragment', ownerDocument);
  }
}

class ShimClassList {
  private readonly _el: ShimElement;

  constructor(el: ShimElement) {
    this._el = el;
  }

  private _tokens(): string[] {
    return this._el.className.split(/\s+/).filter(Boolean);
  }

  add(...names: string[]): void {
    const set = new Set(this._tokens());
    for (const name of names) {
      if (name) set.add(name);
    }
    this._el.className = [...set].join(' ');
  }

  remove(...names: string[]): void {
    const drop = new Set(names);
    this._el.className = this._tokens().filter(t => !drop.has(t)).join(' ');
  }

  contains(name: string): boolean {
    return this._tokens().includes(name);
  }

  toggle(name: string, force?: boolean): boolean {
    const has = this.contains(name);
    const next = force ?? !has;
    if (next) this.add(name);
    else this.remove(name);
    return next;
  }
}

function matchesSimpleSelector(el: ShimElement, selector: string): boolean {
  const trimmed = selector.trim();
  if (!trimmed) return false;
  if (trimmed === '*') return true;
  // Support comma-separated selectors.
  if (trimmed.includes(',')) {
    return splitSelectorCommas(trimmed).some(part => matchesSimpleSelector(el, part));
  }
  // Support descendant chains (`a b`) and child (`a > b`) respecting quotes/brackets.
  const parts = splitSelectorCombinators(trimmed);
  if (parts.length > 1) {
    const last = parts[parts.length - 1];
    if (!matchesCompoundSelector(el, last)) return false;
    let cur = el.parentElement;
    for (let i = parts.length - 2; i >= 0; i--) {
      const part = parts[i];
      if (part === '>') {
        if (!cur || !matchesCompoundSelector(cur, parts[i - 1])) return false;
        cur = cur.parentElement;
        i--;
        continue;
      }
      while (cur && !matchesCompoundSelector(cur, part)) {
        cur = cur.parentElement;
      }
      if (!cur) return false;
      cur = cur.parentElement;
    }
    return true;
  }
  return matchesCompoundSelector(el, trimmed);
}

function splitSelectorCombinators(selector: string): string[] {
  const parts: string[] = [];
  let depth = 0;
  let quote = '';
  let cur = '';
  for (let i = 0; i < selector.length; i++) {
    const ch = selector[i];
    if (quote) {
      cur += ch;
      if (ch === quote && selector[i - 1] !== '\\') quote = '';
      continue;
    }
    if (ch === '"' || ch === "'") {
      quote = ch;
      cur += ch;
    } else if (ch === '[') {
      depth++;
      cur += ch;
    } else if (ch === ']') {
      depth = Math.max(0, depth - 1);
      cur += ch;
    } else if (/\s/.test(ch) && depth === 0) {
      if (cur) {
        parts.push(cur);
        cur = '';
      }
    } else {
      cur += ch;
    }
  }
  if (cur) parts.push(cur);
  return parts;
}

function splitSelectorCommas(selector: string): string[] {
  const parts: string[] = [];
  let depth = 0;
  let quote = '';
  let start = 0;
  for (let i = 0; i < selector.length; i++) {
    const ch = selector[i];
    if (quote) {
      if (ch === quote && selector[i - 1] !== '\\') quote = '';
      continue;
    }
    if (ch === '"' || ch === "'") quote = ch;
    else if (ch === '[') depth++;
    else if (ch === ']') depth = Math.max(0, depth - 1);
    else if (ch === ',' && depth === 0) {
      parts.push(selector.slice(start, i));
      start = i + 1;
    }
  }
  parts.push(selector.slice(start));
  return parts;
}

function matchesCompoundSelector(el: ShimElement, compound: string): boolean {
  let rest = compound;
  const tagMatch = /^[A-Za-z0-9_-]+/.exec(rest);
  if (tagMatch) {
    if (el.localName !== tagMatch[0].toLowerCase()) return false;
    rest = rest.slice(tagMatch[0].length);
  }
  while (rest.length > 0) {
    if (rest.startsWith('#')) {
      const m = /^#([A-Za-z0-9_-]+)/.exec(rest);
      if (!m || el.id !== m[1]) return false;
      rest = rest.slice(m[0].length);
    } else if (rest.startsWith('.')) {
      const m = /^\.([A-Za-z0-9_-]+)/.exec(rest);
      if (!m || !el.classList.contains(m[1])) return false;
      rest = rest.slice(m[0].length);
    } else if (rest.startsWith('[')) {
      const m = /^\[([A-Za-z0-9_:-]+)(?:=(?:"([^"]*)"|'([^']*)'|([^\]]*)))?\]/.exec(rest);
      if (!m) return false;
      const attrName = m[1];
      const expected = m[2] ?? m[3] ?? m[4];
      const actual = el.getAttribute(attrName);
      if (expected === undefined) {
        if (actual === null) return false;
      } else if (actual !== expected) {
        return false;
      }
      rest = rest.slice(m[0].length);
    } else if (rest.startsWith(':disabled')) {
      if (!el.hasAttribute('disabled')) return false;
      rest = rest.slice(':disabled'.length);
    } else {
      return false;
    }
  }
  return true;
}

function collectElements(root: ShimNode, out: ShimElement[]): void {
  for (const child of root.childNodes) {
    if (child instanceof ShimElement) {
      out.push(child);
      collectElements(child, out);
    }
  }
}

export class ShimElement extends ShimNode {
  readonly tagName: string;
  readonly localName: string;
  readonly namespaceURI: string;
  readonly style: Record<string, string> = {};
  readonly classList: ShimClassList;
  private readonly _attrs = new Map<string, string>();
  private _value = '';
  private _checked = false;
  private _files: FileList|null = null;

  constructor(tagName: string, ownerDocument: ShimDocument|null = null, namespaceURI = HTML_NS) {
    super(1, tagName.toUpperCase(), ownerDocument);
    this.localName = tagName.toLowerCase();
    this.tagName = namespaceURI === HTML_NS ? tagName.toUpperCase() : tagName;
    this.namespaceURI = namespaceURI;
    this.classList = new ShimClassList(this);
  }

  get id(): string {
    return this._attrs.get('id') ?? '';
  }

  set id(val: string) {
    this._attrs.set('id', String(val));
  }

  get className(): string {
    return this._attrs.get('class') ?? '';
  }

  set className(val: string) {
    this._attrs.set('class', String(val));
  }

  get dataset(): Record<string, string> {
    const out: Record<string, string> = {};
    for (const [k, v] of this._attrs.entries()) {
      if (k.startsWith('data-')) {
        const camel = k.slice(5).replace(/-([a-z])/g, (_, ch: string) => ch.toUpperCase());
        out[camel] = v;
      }
    }
    return out;
  }

  get value(): string {
    return this._value;
  }

  set value(val: string) {
    this._value = String(val ?? '');
  }

  get checked(): boolean {
    return this._checked;
  }

  set checked(val: boolean) {
    this._checked = Boolean(val);
  }

  get disabled(): boolean {
    return this.hasAttribute('disabled');
  }

  set disabled(val: boolean) {
    if (val) this.setAttribute('disabled', '');
    else this.removeAttribute('disabled');
  }

  get files(): FileList|null {
    return this._files;
  }

  set files(val: FileList|null) {
    this._files = val;
  }

  get children(): ShimElement[] {
    return this.childNodes.filter((n): n is ShimElement => n instanceof ShimElement);
  }

  get firstElementChild(): ShimElement|null {
    return this.children[0] ?? null;
  }

  get lastElementChild(): ShimElement|null {
    const ch = this.children;
    return ch[ch.length - 1] ?? null;
  }

  get nextElementSibling(): ShimElement|null {
    if (!this.parentNode) return null;
    const idx = this.parentNode.childNodes.indexOf(this);
    for (let i = idx + 1; i < this.parentNode.childNodes.length; i++) {
      const node = this.parentNode.childNodes[i];
      if (node instanceof ShimElement) return node;
    }
    return null;
  }

  get previousElementSibling(): ShimElement|null {
    if (!this.parentNode) return null;
    const idx = this.parentNode.childNodes.indexOf(this);
    for (let i = idx - 1; i >= 0; i--) {
      const node = this.parentNode.childNodes[i];
      if (node instanceof ShimElement) return node;
    }
    return null;
  }

  setAttribute(name: string, value: string): void {
    const key = String(name).toLowerCase();
    const str = String(value);
    this._attrs.set(key, str);
    if (key === 'value') this._value = str;
    if (key === 'checked') this._checked = true;
  }

  getAttribute(name: string): string|null {
    return this._attrs.get(String(name).toLowerCase()) ?? null;
  }

  hasAttribute(name: string): boolean {
    return this._attrs.has(String(name).toLowerCase());
  }

  removeAttribute(name: string): void {
    const key = String(name).toLowerCase();
    this._attrs.delete(key);
    if (key === 'checked') this._checked = false;
  }

  setAttributeNS(_ns: string|null, name: string, value: string): void {
    this.setAttribute(name, value);
  }

  getAttributeNS(_ns: string|null, name: string): string|null {
    return this.getAttribute(name);
  }

  removeAttributeNS(_ns: string|null, name: string): void {
    this.removeAttribute(name);
  }

  get innerHTML(): string {
    return this.childNodes.map(c => {
      if (c instanceof ShimElement) return c.outerHTML;
      if (c instanceof ShimText) return c.data;
      return '';
    }).join('');
  }

  set innerHTML(html: string) {
    for (const c of [...this.childNodes]) {
      this.removeChild(c);
    }
    if (html) {
      this.appendChild(new ShimText(String(html), this.ownerDocument));
    }
  }

  get outerHTML(): string {
    const attrs = [...this._attrs.entries()]
      .map(([k, v]) => (v === '' && k === 'disabled') ? ` ${k}` : ` ${k}="${v}"`)
      .join('');
    return `<${this.localName}${attrs}>${this.innerHTML}</${this.localName}>`;
  }

  matches(selector: string): boolean {
    return matchesSimpleSelector(this, selector);
  }

  closest(selector: string): ShimElement|null {
    let cur: ShimElement|null = this;
    while (cur) {
      if (cur.matches(selector)) return cur;
      cur = cur.parentElement;
    }
    return null;
  }

  querySelector(selector: string): ShimElement|null {
    return this.querySelectorAll(selector)[0] ?? null;
  }

  querySelectorAll(selector: string): ShimElement[] {
    const all: ShimElement[] = [];
    collectElements(this, all);
    return all.filter(el => el.matches(selector));
  }

  click(): void {
    if (this.disabled) return;
    this.dispatchEvent(new ShimMouseEvent('click', {bubbles: true, cancelable: true}));
  }

  getBoundingClientRect(): DOMRect {
    return {
      x: 0,
      y: 0,
      width: 1024,
      height: 768,
      top: 0,
      left: 0,
      right: 1024,
      bottom: 768,
      toJSON: () => ({}),
    } as DOMRect;
  }
}

export class ShimHTMLElement extends ShimElement {
  isContentEditable = false;
  tabIndex = 0;
  selected = false;
  defaultSelected = false;
  offsetWidth = 800;
  offsetHeight = 600;
  clientWidth = 800;
  clientHeight = 600;
  scrollTop = 0;
  scrollLeft = 0;
  scrollHeight = 600;

  get options(): ShimElement[] {
    return this.querySelectorAll('option');
  }

  get type(): string {
    return this.getAttribute('type') ?? (this.localName === 'input' ? 'text' : '');
  }

  set type(val: string) {
    this.setAttribute('type', String(val));
  }

  override get value(): string {
    return super.value;
  }

  override set value(val: string) {
    super.value = val;
  }

  override get checked(): boolean {
    return super.checked;
  }

  override set checked(val: boolean) {
    super.checked = val;
  }

  get selectedIndex(): number {
    return this.options.findIndex(o => (o as ShimHTMLElement).selected);
  }

  focus(): void {
    if (this.ownerDocument) {
      this.ownerDocument.activeElement = this;
    }
    this.dispatchEvent(new ShimEvent('focus', {bubbles: false}));
    this.dispatchEvent(new ShimEvent('focusin', {bubbles: true}));
  }

  blur(): void {
    if (this.ownerDocument && this.ownerDocument.activeElement === this) {
      this.ownerDocument.activeElement = this.ownerDocument.body;
    }
    this.dispatchEvent(new ShimEvent('blur', {bubbles: false}));
    this.dispatchEvent(new ShimEvent('focusout', {bubbles: true}));
  }

  select(): void {}

  get open(): boolean {
    return this.hasAttribute('open');
  }

  showModal(): void {
    this.setAttribute('open', '');
  }

  close(): void {
    this.removeAttribute('open');
  }
}

export class ShimSVGElement extends ShimElement {}

export class ShimHTMLIFrameElement extends ShimHTMLElement {
  readonly contentWindow = null;
}

export class ShimDocument extends ShimNode {
  readonly documentElement: ShimHTMLElement;
  readonly head: ShimHTMLElement;
  readonly body: ShimHTMLElement;
  activeElement: ShimElement|null = null;
  defaultView: ShimWindow|null = null;
  oninput: unknown = null;
  onchange: unknown = null;

  constructor() {
    super(9, '#document');
    this.ownerDocument = this;
    this.documentElement = new ShimHTMLElement('html', this);
    this.head = new ShimHTMLElement('head', this);
    this.body = new ShimHTMLElement('body', this);
    this.appendChild(this.documentElement);
    this.documentElement.appendChild(this.head);
    this.documentElement.appendChild(this.body);
    this.activeElement = this.body;
  }

  createElement(tag: string): ShimHTMLElement {
    return new ShimHTMLElement(tag, this);
  }

  createElementNS(ns: string|null, tag: string): ShimElement {
    if (ns === HTML_NS || !ns) {
      return new ShimHTMLElement(tag, this, HTML_NS);
    }
    return new ShimSVGElement(tag, this, ns);
  }

  createTextNode(text: string): ShimText {
    return new ShimText(text, this);
  }

  createComment(text: string): ShimComment {
    return new ShimComment(text, this);
  }

  createDocumentFragment(): ShimDocumentFragment {
    return new ShimDocumentFragment(this);
  }

  createEvent(_kind: string): ShimEvent {
    return new ShimEvent('event', {bubbles: true, cancelable: true});
  }

  hasFocus(): boolean {
    return true;
  }

  getElementById(id: string): ShimElement|null {
    // An exact id match, as in a browser: ids such as "page:1" are not valid
    // selectors.
    return this.querySelectorAll('*').find(el => el.getAttribute('id') === id) ?? null;
  }

  querySelector(selector: string): ShimElement|null {
    return this.documentElement.querySelector(selector);
  }

  querySelectorAll(selector: string): ShimElement[] {
    return this.documentElement.querySelectorAll(selector);
  }
}

class MemoryStorage {
  private readonly _map = new Map<string, string>();
  get length(): number {
    return this._map.size;
  }
  key(index: number): string|null {
    return [...this._map.keys()][index] ?? null;
  }
  getItem(key: string): string|null {
    return this._map.get(String(key)) ?? null;
  }
  setItem(key: string, value: string): void {
    this._map.set(String(key), String(value));
  }
  removeItem(key: string): void {
    this._map.delete(String(key));
  }
  clear(): void {
    this._map.clear();
  }
}

export class ShimWindow extends ShimEventTarget {
  readonly document: ShimDocument;
  readonly localStorage = new MemoryStorage();
  readonly sessionStorage = new MemoryStorage();
  readonly Node = ShimNode;
  readonly Element = ShimElement;
  readonly HTMLElement = ShimHTMLElement;
  readonly HTMLInputElement = ShimHTMLElement;
  readonly HTMLSelectElement = ShimHTMLElement;
  readonly HTMLTextAreaElement = ShimHTMLElement;
  readonly HTMLButtonElement = ShimHTMLElement;
  readonly HTMLIFrameElement = ShimHTMLIFrameElement;
  readonly SVGElement = ShimSVGElement;
  readonly location = {
    protocol: 'http:',
    hostname: '127.0.0.1',
    port: '5800',
    host: '127.0.0.1:5800',
    origin: 'http://127.0.0.1:5800',
    pathname: '/',
    search: '',
    hash: '',
    href: 'http://127.0.0.1:5800/',
  };
  readonly navigator = {
    userAgent: 'talos-dom-shim',
    clipboard: {
      writeText: async (_text: string) => {},
    },
  };
  narrowMatches = false;
  readonly devicePixelRatio = 1;
  readonly innerWidth = 1024;
  readonly innerHeight = 768;
  private _nextRaf = 1;
  private _rafTimeMs = 0;
  private readonly _rafs = new Map<number, (ts: number) => void>();

  constructor() {
    super();
    this.document = new ShimDocument();
    this.document.defaultView = this;
  }

  matchMedia = (query: string) => ({
    matches: query.includes('768px') ? this.narrowMatches : false,
    media: query,
    onchange: null,
    addEventListener: () => {},
    removeEventListener: () => {},
    addListener: () => {},
    removeListener: () => {},
    dispatchEvent: () => true,
  });

  getComputedStyle = () => ({
    getPropertyValue: () => '',
  });

  requestAnimationFrame = (cb: (ts: number) => void): number => {
    const id = this._nextRaf++;
    this._rafs.set(id, cb);
    return id;
  };

  cancelAnimationFrame = (id: number): void => {
    this._rafs.delete(id);
  };

  flushAnimationFrames = (stepMs = DEFAULT_RAF_STEP_MS): number => {
    if (!Number.isFinite(stepMs) || stepMs < 0) {
      throw new RangeError(`stepMs must be a non-negative finite number: ${stepMs}`);
    }
    this._rafTimeMs += stepMs;
    const queued = [...this._rafs.values()];
    this._rafs.clear();
    for (const cb of queued) {
      cb(this._rafTimeMs);
    }
    return queued.length;
  };

  clearAnimationFrames = (): void => {
    this._rafs.clear();
  };
}

export interface DomShimEnv {
  window: ShimWindow;
  document: ShimDocument;
  cleanup: () => void;
}

export function installDomShim(): DomShimEnv {
  const win = new ShimWindow();
  const doc = win.document;
  const g = globalThis as Record<string, unknown>;
  const keys = [
    'window',
    'document',
    'localStorage',
    'sessionStorage',
    'location',
    'devicePixelRatio',
    'innerWidth',
    'innerHeight',
    'Node',
    'Element',
    'HTMLElement',
    'HTMLInputElement',
    'HTMLSelectElement',
    'HTMLTextAreaElement',
    'HTMLButtonElement',
    'HTMLIFrameElement',
    'SVGElement',
    'Text',
    'Comment',
    'DocumentFragment',
    'Document',
    'Event',
    'KeyboardEvent',
    'MouseEvent',
    'matchMedia',
    'getComputedStyle',
    'requestAnimationFrame',
    'cancelAnimationFrame',
    'IS_REACT_ACT_ENVIRONMENT',
  ] as const;

  const saved = new Map<string, PropertyDescriptor|undefined>();
  for (const k of keys) {
    saved.set(k, Object.getOwnPropertyDescriptor(g, k));
  }

  const setGlobal = (k: string, v: unknown) => {
    Object.defineProperty(g, k, {value: v, configurable: true, writable: true});
  };

  setGlobal('window', win);
  setGlobal('document', doc);
  setGlobal('localStorage', win.localStorage);
  setGlobal('sessionStorage', win.sessionStorage);
  setGlobal('location', win.location);
  setGlobal('devicePixelRatio', win.devicePixelRatio);
  setGlobal('innerWidth', win.innerWidth);
  setGlobal('innerHeight', win.innerHeight);
  setGlobal('Node', ShimNode);
  setGlobal('Element', ShimElement);
  setGlobal('HTMLElement', ShimHTMLElement);
  setGlobal('HTMLInputElement', ShimHTMLElement);
  setGlobal('HTMLSelectElement', ShimHTMLElement);
  setGlobal('HTMLTextAreaElement', ShimHTMLElement);
  setGlobal('HTMLButtonElement', ShimHTMLElement);
  setGlobal('HTMLIFrameElement', ShimHTMLIFrameElement);
  setGlobal('SVGElement', ShimSVGElement);
  setGlobal('Text', ShimText);
  setGlobal('Comment', ShimComment);
  setGlobal('DocumentFragment', ShimDocumentFragment);
  setGlobal('Document', ShimDocument);
  setGlobal('Event', ShimEvent);
  setGlobal('KeyboardEvent', ShimKeyboardEvent);
  setGlobal('MouseEvent', ShimMouseEvent);
  setGlobal('matchMedia', win.matchMedia);
  setGlobal('getComputedStyle', win.getComputedStyle);
  setGlobal('requestAnimationFrame', win.requestAnimationFrame);
  setGlobal('cancelAnimationFrame', win.cancelAnimationFrame);
  setGlobal('IS_REACT_ACT_ENVIRONMENT', true);

  return {
    window: win,
    document: doc,
    cleanup: () => {
      win.clearAnimationFrames();
      for (const k of keys) {
        const desc = saved.get(k);
        if (desc) Object.defineProperty(g, k, desc);
        else delete g[k];
      }
    },
  };
}

// Triggers a React-compatible value/input change on a shimmed input/select/textarea.
export function changeControlValue(el: ShimHTMLElement, nextValue: string): void {
  const setter =
    Object.getOwnPropertyDescriptor(ShimHTMLElement.prototype, 'value')?.set ??
    Object.getOwnPropertyDescriptor(ShimElement.prototype, 'value')?.set;
  if (setter) setter.call(el, nextValue);
  else el.value = nextValue;
  el.dispatchEvent(new ShimEvent('input', {bubbles: true}));
  el.dispatchEvent(new ShimEvent('change', {bubbles: true}));
}
