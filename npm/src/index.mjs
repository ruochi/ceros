/**
 * Universal zero-dependency JavaScript/TypeScript client for `ceros_wasm.wasm`.
 * Runs identically in Node.js 18+ and modern Web Browsers without `wasm-bindgen`.
 */

const encoder = new TextEncoder();
const decoder = new TextDecoder("utf-8");

/** @type {Map<string, Promise<WebAssembly.Instance>>} */
const instanceCache = new Map();

const registry =
  typeof FinalizationRegistry !== "undefined"
    ? new FinalizationRegistry(({ exports, handle }) => {
        try {
          exports.ceros_session_free(handle);
        } catch {
          // Ignore teardown errors during GC.
        }
      })
    : null;

function isNodeRuntime() {
  return (
    typeof process !== "undefined" &&
    process.versions != null &&
    typeof process.versions.node === "string"
  );
}

/**
 * Load and instantiate `ceros_wasm.wasm` from a URL, file path, byte buffer, or compiled `WebAssembly.Module`.
 * @param {string | URL | Uint8Array | ArrayBuffer | WebAssembly.Module | undefined} wasmInput
 * @returns {Promise<WebAssembly.Instance>}
 */
export async function loadCerosWasmInstance(wasmInput) {
  if (wasmInput instanceof WebAssembly.Instance) {
    return wasmInput;
  }
  if (wasmInput instanceof WebAssembly.Module) {
    return await WebAssembly.instantiate(wasmInput, {});
  }
  if (wasmInput instanceof Uint8Array || wasmInput instanceof ArrayBuffer) {
    const { instance } = await WebAssembly.instantiate(wasmInput, {});
    return instance;
  }

  const resolvedUrl = wasmInput
    ? wasmInput instanceof URL
      ? wasmInput
      : new URL(String(wasmInput), import.meta.url)
    : new URL("../wasm/ceros_wasm.wasm", import.meta.url);

  const cacheKey = resolvedUrl.href;
  let pending = instanceCache.get(cacheKey);
  if (!pending) {
    pending = (async () => {
      if (isNodeRuntime() && resolvedUrl.protocol === "file:") {
        const [{ readFile }, { fileURLToPath }] = await Promise.all([
          import("node:fs/promises"),
          import("node:url"),
        ]);
        const bytes = await readFile(fileURLToPath(resolvedUrl));
        const { instance } = await WebAssembly.instantiate(bytes, {});
        return instance;
      }

      const response = await fetch(resolvedUrl);
      if (!response.ok) {
        throw new Error(
          `Failed to load ceros_wasm.wasm (${response.status} ${response.statusText}) from ${resolvedUrl}`
        );
      }
      if (typeof WebAssembly.instantiateStreaming === "function") {
        const cloned = response.clone();
        try {
          const { instance } = await WebAssembly.instantiateStreaming(response, {});
          return instance;
        } catch {
          // Fall back when static server omits `application/wasm` MIME header.
          const buf = await cloned.arrayBuffer();
          const { instance } = await WebAssembly.instantiate(buf, {});
          return instance;
        }
      }
      const bytes = await response.arrayBuffer();
      const { instance } = await WebAssembly.instantiate(bytes, {});
      return instance;
    })();

    pending.catch(() => {
      instanceCache.delete(cacheKey);
    });
    instanceCache.set(cacheKey, pending);
  }
  return await pending;
}

/**
 * Error thrown by Ceros kernel / RPC operations with structured `code` and optional `hint`.
 */
export class CerosError extends Error {
  /**
   * @param {string} code
   * @param {string} message
   * @param {string | null | undefined} [hint]
   */
  constructor(code, message, hint) {
    super(hint ? `[${code}] ${message} (Hint: ${hint})` : `[${code}] ${message}`);
    this.name = "CerosError";
    this.code = code;
    this.rawMessage = message;
    this.hint = hint ?? null;
  }
}

/**
 * Stateful transactional Ceros NURBS & B-Rep CAD modeling session.
 */
export class CerosSession {
  #exports;
  #handle;
  #disposed = false;

  /**
   * @param {WebAssembly.Exports} exports
   * @param {number} handle
   */
  constructor(exports, handle) {
    this.#exports = exports;
    this.#handle = handle;
    if (registry) {
      registry.register(this, { exports, handle }, this);
    }
  }

  /**
   * Instantiate a new transactional Ceros CAD session.
   * @param {{ wasm?: string | URL | Uint8Array | ArrayBuffer | WebAssembly.Module } | string | URL | Uint8Array | ArrayBuffer | WebAssembly.Module} [options]
   * @returns {Promise<CerosSession>}
   */
  static async create(options) {
    const wasmInput =
      options != null &&
      typeof options === "object" &&
      !(options instanceof URL) &&
      !(options instanceof Uint8Array) &&
      !(options instanceof ArrayBuffer) &&
      !(options instanceof WebAssembly.Module) &&
      !(options instanceof WebAssembly.Instance)
        ? options.wasm
        : options;

    const instance = await loadCerosWasmInstance(wasmInput);
    const exports = /** @type {any} */ (instance.exports);
    const handle = exports.ceros_session_new();
    if (!handle) {
      throw new Error("ceros_session_new() returned invalid handle 0.");
    }
    return new CerosSession(exports, handle);
  }

  get handle() {
    return this.#handle;
  }

  get disposed() {
    return this.#disposed;
  }

  /**
   * Release the underlying WebAssembly session memory.
   */
  dispose() {
    if (!this.#disposed) {
      this.#disposed = true;
      if (registry) {
        registry.unregister(this);
      }
      this.#exports.ceros_session_free(this.#handle);
    }
  }

  [Symbol.dispose]() {
    this.dispose();
  }

  /**
   * Low-level C-ABI call returning `{ rc, bytes }`.
   * @param {Record<string, unknown>} payload
   * @returns {{ rc: number, bytes: Uint8Array }}
   */
  #callAbi(payload) {
    if (this.#disposed) {
      throw new CerosError("DISPOSED", "CerosSession has already been disposed.");
    }
    const reqBytes = encoder.encode(JSON.stringify(payload));
    const reqLen = reqBytes.byteLength;
    const reqPtr = this.#exports.ceros_alloc(reqLen);
    if (reqLen > 0 && !reqPtr) {
      throw new CerosError("OOM", `ceros_alloc(${reqLen}) failed.`);
    }

    let rc;
    try {
      if (reqLen > 0) {
        new Uint8Array(this.#exports.memory.buffer, reqPtr, reqLen).set(reqBytes);
      }
      rc = this.#exports.ceros_session_call(this.#handle, reqPtr, reqLen);
    } finally {
      this.#exports.ceros_free(reqPtr, reqLen);
    }

    const outPtr = this.#exports.ceros_result_ptr();
    const outLen = this.#exports.ceros_result_len();
    const outBytes =
      outLen > 0
        ? new Uint8Array(this.#exports.memory.buffer, outPtr, outLen).slice()
        : new Uint8Array(0);

    if (rc < 0) {
      let parsed = null;
      try {
        parsed = JSON.parse(decoder.decode(outBytes));
      } catch {
        // Fallback if non-JSON error payload
      }
      const err = parsed?.error;
      throw new CerosError(
        err?.code ?? "CEROS_ERROR",
        err?.message ?? (decoder.decode(outBytes) || "Unknown WebAssembly error"),
        err?.hint ?? null
      );
    }

    return { rc, bytes: outBytes };
  }

  /**
   * @param {Record<string, unknown>} payload
   * @returns {any}
   */
  #callJson(payload) {
    const { rc, bytes } = this.#callAbi(payload);
    if (rc !== 0) {
      throw new CerosError("UNEXPECTED_BINARY", `Expected JSON response for op "${payload.op}", got rc=${rc}.`);
    }
    return JSON.parse(decoder.decode(bytes));
  }

  /**
   * @param {Record<string, unknown>} payload
   * @returns {Uint8Array}
   */
  #callBytes(payload) {
    const { rc, bytes } = this.#callAbi(payload);
    if (rc === 1) {
      return bytes;
    }
    // Support JSON string fallback if needed
    return bytes;
  }

  /**
   * Execute Rhino Python or JavaScript/TypeScript `rs.*` modeling code.
   * Failed scripts automatically roll back `(document, variables)` to the pre-turn state.
   *
   * @param {string} code
   * @param {{ reset?: boolean, lint?: boolean } | boolean} [opts]
   */
  runScript(code, opts = {}) {
    const normalized =
      typeof opts === "boolean" ? { reset: opts, lint: false } : opts ?? {};
    return this.#callJson({
      op: "run_script",
      code: String(code),
      reset: Boolean(normalized.reset),
      lint: Boolean(normalized.lint),
    });
  }

  /**
   * Return concise summaries of all active objects in creation order.
   */
  listObjects() {
    return this.#callJson({ op: "list_objects" });
  }

  /**
   * Return full NURBS / B-Rep definition and exact Gauss mass properties for `id`
   * (or `{ tolerance, objects, teardown? }` when `id` is omitted).
   * @param {string} [id]
   * @param {{ teardown?: boolean }} [opts]
   */
  inspectObject(id, opts = {}) {
    return this.#callJson({
      op: "inspect_object",
      ...(id ? { id: String(id) } : {}),
      ...(opts?.teardown ? { teardown: true } : {}),
    });
  }

  /**
   * Compute exact minimum 3D distance and closest points between objects `a` and `b`.
   * @param {string} a
   * @param {string} b
   */
  measureDistance(a, b) {
    return this.#callJson({
      op: "measure_distance",
      a: String(a),
      b: String(b),
    });
  }

  /**
   * Run deterministic manifold & multi-part assembly contact-graph lint (with optional 3D-print `dfm: "fdm"`).
   * @param {{ dfm?: "fdm", overhang_deg?: number }} [opts]
   */
  lint(opts = {}) {
    return this.#callJson({
      op: "lint",
      ...(opts?.dfm ? { dfm: String(opts.dfm) } : {}),
      ...(opts?.overhang_deg != null ? { overhang_deg: Number(opts.overhang_deg) } : {}),
    });
  }

  /**
   * Save a named copy-on-write checkpoint of `(document, script_env)`.
   * @param {string} tag
   */
  checkpoint(tag) {
    return this.#callJson({
      op: "tx",
      action: "checkpoint",
      tag: String(tag),
    });
  }

  /**
   * Restore `(document, script_env)` from a saved checkpoint `tag`.
   * @param {string} tag
   */
  rollback(tag) {
    return this.#callJson({
      op: "tx",
      action: "rollback",
      tag: String(tag),
    });
  }

  /**
   * Undo the most recent successful `runScript` turn. Returns `true` if a turn was undone.
   * @returns {boolean}
   */
  undo() {
    const res = this.#callJson({ op: "tx", action: "undo" });
    return Boolean(res.undone);
  }

  /**
   * Clear document, script variables, undo history, and checkpoints.
   */
  reset() {
    return this.#callJson({ op: "tx", action: "reset" });
  }

  /**
   * List saved checkpoint tags and undo stack depth.
   */
  txStatus() {
    return this.#callJson({ op: "tx", action: "list" });
  }

  /**
   * Remove objects by ID or name.
   * @param {string[]} ids
   */
  deleteObjects(ids) {
    return this.#callJson({
      op: "delete_objects",
      ids: Array.from(ids, String),
    });
  }

  /**
   * Clear all objects from the document while keeping script variables.
   */
  clearDocument() {
    return this.#callJson({ op: "clear_document" });
  }

  /**
   * Render a zero-GPU 2x SSAA Studio shaded PNG (`"quad"`, `"perspective"`, `"top"`, `"front"`, `"right"`, `"iso"`).
   * @param {string} [view="quad"]
   * @param {number} [width=1024]
   * @param {number} [height=768]
   * @param {string[]} [ids]
   * @returns {Uint8Array}
   */
  renderPng(view = "quad", width = 1024, height = 768, ids, style = "studio") {
    return this.#callBytes({
      op: "render_png",
      view,
      style,
      width,
      height,
      ...(ids ? { ids } : {}),
    });
  }

  /**
   * Generate a 4-view hidden-line engineering blueprint `.svg` markup string.
   * @param {string} [title]
   * @param {string[]} [ids]
   * @returns {string}
   */
  drawSvg(title, ids) {
    const { rc, bytes } = this.#callAbi({
      op: "draw_svg",
      ...(title ? { title: String(title) } : {}),
      ...(ids ? { ids } : {}),
    });
    if (rc === 1) {
      return decoder.decode(bytes);
    }
    const parsed = JSON.parse(decoder.decode(bytes));
    return parsed.svg;
  }

  /**
   * Export raw file bytes for `"step" | "3dm" | "3mf" | "glb" | "stl" | "obj" | "svg" | "png" | "onbrep"`.
   * @param {string} format
   * @param {{ unit?: string, view?: string, width?: number, height?: number, title?: string, ids?: string[], path?: string }} [opts]
   * @returns {Uint8Array}
   */
  exportBytes(format, opts = {}) {
    return this.#callBytes({
      op: "export",
      ...(format ? { format: String(format) } : {}),
      ...(opts.path ? { path: String(opts.path) } : {}),
      ...(opts.unit ? { unit: String(opts.unit) } : {}),
      ...(opts.view ? { view: String(opts.view) } : {}),
      ...(opts.style ? { style: String(opts.style) } : {}),
      ...(opts.width != null ? { width: Number(opts.width) } : {}),
      ...(opts.height != null ? { height: Number(opts.height) } : {}),
      ...(opts.title ? { title: String(opts.title) } : {}),
      ...(opts.ids ? { ids: opts.ids } : {}),
    });
  }

  /**
   * Export bytes together with format inference and STEP warnings metadata.
   * @param {string | null | undefined} format
   * @param {{ unit?: string, view?: string, width?: number, height?: number, title?: string, ids?: string[], path?: string }} [opts]
   * @returns {{ format: string, bytes: Uint8Array, byteLength: number, warnings: string[] }}
   */
  exportWithMeta(format, opts = {}) {
    const res = this.#callJson({
      op: "export",
      meta: true,
      ...(format ? { format: String(format) } : {}),
      ...(opts.path ? { path: String(opts.path) } : {}),
      ...(opts.unit ? { unit: String(opts.unit) } : {}),
      ...(opts.view ? { view: String(opts.view) } : {}),
      ...(opts.style ? { style: String(opts.style) } : {}),
      ...(opts.width != null ? { width: Number(opts.width) } : {}),
      ...(opts.height != null ? { height: Number(opts.height) } : {}),
      ...(opts.title ? { title: String(opts.title) } : {}),
      ...(opts.ids ? { ids: opts.ids } : {}),
    });
    const binary = decodeBase64(res.data_b64);
    return {
      format: res.format,
      bytes: binary,
      byteLength: res.bytes,
      warnings: res.warnings ?? [],
    };
  }

  /**
   * Import an ISO 10303-21 `.step`/`.stp`, Rhino `.3dm`, `.stl`, or `.obj` byte buffer into the session.
   * @param {Uint8Array | ArrayBuffer | string} data
   * @param {{ format?: string, path?: string, reset?: boolean }} [opts]
   * @returns {{ format: string, imported: string[], active_objects: number, warnings: string[] }}
   */
  importBytes(data, opts = {}) {
    const raw =
      typeof data === "string"
        ? encoder.encode(data)
        : data instanceof Uint8Array
          ? data
          : new Uint8Array(data);
    return this.#callJson({
      op: "import",
      data_b64: encodeBase64(raw),
      ...(opts.format ? { format: String(opts.format) } : {}),
      ...(opts.path ? { path: String(opts.path) } : {}),
      ...(opts.reset ? { reset: Boolean(opts.reset) } : {}),
    });
  }

  /**
   * Return the compact (~450-token) LLM `rhinoscriptsyntax` cheat sheet and engine version.
   * @returns {{ version: string, spec: string }}
   */
  specInfo() {
    return this.#callJson({ op: "spec" });
  }

  /**
   * Return the compact (~450-token) LLM `rhinoscriptsyntax` cheat sheet text.
   * @returns {string}
   */
  spec() {
    return this.specInfo().spec;
  }

  /**
   * Process a JSON-RPC 2.0 Model Context Protocol (MCP) message or batch array.
   * Staged file writes (`out` / `path`) are returned in `files` for the host to persist.
   * @param {unknown} message
   * @returns {{ reply: any, files: Array<{ path: string, format: string, bytes: number, warnings?: string[], data_b64: string }> }}
   */
  mcpRpc(message) {
    return this.#callJson({
      op: "mcp_rpc",
      message,
    });
  }
}

/**
 * Portable base64 -> Uint8Array decoder working in both Node.js and Browsers.
 * @param {string} b64
 * @returns {Uint8Array}
 */
function decodeBase64(b64) {
  if (typeof Buffer !== "undefined") {
    return new Uint8Array(Buffer.from(b64, "base64"));
  }
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) {
    out[i] = bin.charCodeAt(i);
  }
  return out;
}

/**
 * Portable Uint8Array -> base64 encoder working in both Node.js and Browsers.
 * @param {Uint8Array} bytes
 * @returns {string}
 */
function encodeBase64(bytes) {
  if (typeof Buffer !== "undefined") {
    return Buffer.from(bytes).toString("base64");
  }
  let bin = "";
  const chunk = 0x8000;
  for (let i = 0; i < bytes.length; i += chunk) {
    bin += String.fromCharCode(...bytes.subarray(i, i + chunk));
  }
  return btoa(bin);
}

export default CerosSession;
