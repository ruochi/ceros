export type CerosView = "quad" | "perspective" | "top" | "front" | "right" | "iso";
export type CerosRenderStyle =
  | "studio"
  | "diag"
  | "topo"
  | "zebra"
  | "ruler"
  | "xray"
  | "section"
  | "selectors";
export type CerosUnit = "mm" | "cm" | "m" | "inch";
export type CerosExportFormat = "step" | "3dm" | "3mf" | "glb" | "stl" | "obj" | "svg" | "png" | "onbrep";
export type CerosImportFormat = "step" | "stp" | "3dm" | "stl" | "obj";

export interface RunErrorInfo {
  code: string;
  message: string;
  hint?: string;
  line?: number;
  col?: number;
}

export interface RunResult {
  ok: boolean;
  created: string[];
  deleted: string[];
  logs: string[];
  value?: unknown;
  rolled_back: boolean;
  error?: RunErrorInfo;
}

export interface ObjectLint {
  id: string;
  name: string | null;
  kind: string;
  status: "CURVE" | "CLOSED_SOLID" | "OPEN_SHELL" | "DEGENERATE" | string;
  closed: boolean;
  naked_edges: number;
  faces: number;
  area: number | null;
  volume: number | null;
  bbox_min: [number, number, number];
  bbox_max: [number, number, number];
  issues: string[];
}

export interface PairRelation {
  a: string;
  b: string;
  relation: "Contact" | "Intersecting" | "NearGap" | "Disjoint" | string;
  distance: number;
  point_a: [number, number, number];
  point_b: [number, number, number];
  note?: string | null;
}

export interface LintReport {
  ok: boolean;
  error_count: number;
  warning_count: number;
  objects: ObjectLint[];
  relations: PairRelation[];
  summary: string;
}

export interface RunScriptResponse {
  run: RunResult;
  active_objects: number;
  objects: Record<string, unknown>[];
  lint?: LintReport;
}

export interface ExportOptions {
  unit?: CerosUnit;
  view?: CerosView;
  width?: number;
  height?: number;
  title?: string;
  ids?: string[];
  path?: string;
}

export class CerosError extends Error {
  code: string;
  rawMessage: string;
  hint: string | null;
  constructor(code: string, message: string, hint?: string | null);
}

export function loadCerosWasmInstance(
  wasmInput?: string | URL | Uint8Array | ArrayBuffer | WebAssembly.Module | WebAssembly.Instance
): Promise<WebAssembly.Instance>;

export class CerosSession {
  static create(
    options?:
      | { wasm?: string | URL | Uint8Array | ArrayBuffer | WebAssembly.Module }
      | string
      | URL
      | Uint8Array
      | ArrayBuffer
      | WebAssembly.Module
  ): Promise<CerosSession>;

  readonly handle: number;
  readonly disposed: boolean;

  dispose(): void;
  runScript(code: string, opts?: { reset?: boolean; lint?: boolean } | boolean): RunScriptResponse;
  listObjects(): Record<string, unknown>[];
  inspectObject(id?: string, opts?: { teardown?: boolean }): Record<string, unknown>;
  measureDistance(a: string, b: string): { distance: number; pointA: number[]; pointB: number[] };
  lint(opts?: { dfm?: "fdm"; overhang_deg?: number }): LintReport & { dfm?: Record<string, unknown> };
  checkpoint(tag: string): { action: string; tag: string; checkpoints: string[] };
  rollback(tag: string): { action: string; tag: string; active_objects: number };
  undo(): boolean;
  reset(): { action: string; cleared: boolean };
  txStatus(): { checkpoints: string[]; undo_depth: number; active_objects: number };
  deleteObjects(ids: string[]): { deleted: number };
  clearDocument(): { cleared: boolean };
  renderPng(
    view?: CerosView,
    width?: number,
    height?: number,
    ids?: string[],
    style?: CerosRenderStyle
  ): Uint8Array;
  drawSvg(title?: string, ids?: string[]): string;
  exportBytes(format: CerosExportFormat, opts?: ExportOptions): Uint8Array;
  exportWithMeta(
    format: CerosExportFormat | null | undefined,
    opts?: ExportOptions
  ): { format: string; bytes: Uint8Array; byteLength: number; warnings: string[] };
  importBytes(
    data: Uint8Array | ArrayBuffer | string,
    opts?: { format?: CerosImportFormat; path?: string; reset?: boolean }
  ): { format: string; imported: string[]; active_objects: number; warnings: string[] };
  specInfo(): { version: string; spec: string };
  spec(): string;
  mcpRpc(message: unknown): {
    reply: unknown;
    files: Array<{ path: string; format: string; bytes: number; warnings?: string[]; data_b64: string }>;
  };
}

export default CerosSession;
