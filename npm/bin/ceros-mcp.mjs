#!/usr/bin/env node
/**
 * `ceros-mcp` — WebAssembly-powered JSON-RPC 2.0 `stdio` Model Context Protocol (MCP) server.
 * Supports both newline-delimited JSON-RPC (`\n`) and LSP-style `Content-Length` header framing.
 */

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import { CerosSession } from "../src/index.mjs";

/**
 * Resolve an output path relative to `process.cwd()`.
 * @param {string} rawPath
 * @returns {string}
 */
function resolveOutputPath(rawPath) {
  return path.isAbsolute(rawPath) ? rawPath : path.resolve(process.cwd(), rawPath);
}

/**
 * Write a framed JSON-RPC message to `stream`.
 * @param {NodeJS.WritableStream} stream
 * @param {unknown} message
 * @param {"line" | "content-length"} framing
 */
function writeFramedMessage(stream, message, framing) {
  const jsonText = JSON.stringify(message);
  if (framing === "content-length") {
    const body = Buffer.from(jsonText, "utf8");
    stream.write(`Content-Length: ${body.byteLength}\r\n\r\n`);
    stream.write(body);
  } else {
    stream.write(jsonText + "\n");
  }
}

/**
 * Parse as many complete framed JSON-RPC messages (`line` or `content-length`) as exist in `buf`.
 * @param {Buffer} buf
 * @returns {{ messages: Array<{ msg: any, framing: "line" | "content-length" }>, rest: Buffer }}
 */
function drainFramedMessages(buf) {
  /** @type {Array<{ msg: any, framing: "line" | "content-length" }>} */
  const messages = [];
  let offset = 0;

  while (offset < buf.length) {
    // Skip leading ASCII whitespace (\r, \n, space, \t) between frames
    while (
      offset < buf.length &&
      (buf[offset] === 0x20 ||
        buf[offset] === 0x09 ||
        buf[offset] === 0x0d ||
        buf[offset] === 0x0a)
    ) {
      offset += 1;
    }
    if (offset >= buf.length) {
      break;
    }

    const firstByte = buf[offset];
    if (firstByte === 0x7b /* '{' */ || firstByte === 0x5b /* '[' */) {
      // Line-delimited JSON-RPC frame
      const nlIdx = buf.indexOf(0x0a, offset);
      if (nlIdx === -1) {
        break; // Wait for newline
      }
      const lineStr = buf.subarray(offset, nlIdx).toString("utf8").trim();
      offset = nlIdx + 1;
      if (lineStr.length > 0) {
        messages.push({ msg: JSON.parse(lineStr), framing: "line" });
      }
      continue;
    }

    // Content-Length header frame: look for \r\n\r\n (or \n\n)
    let headerEnd = buf.indexOf("\r\n\r\n", offset, "utf8");
    let sepLen = 4;
    const lfLf = buf.indexOf("\n\n", offset, "utf8");
    if (lfLf !== -1 && (headerEnd === -1 || lfLf < headerEnd)) {
      headerEnd = lfLf;
      sepLen = 2;
    }
    if (headerEnd === -1) {
      break; // Wait for complete headers
    }

    const headerText = buf.subarray(offset, headerEnd).toString("utf8");
    let contentLength = null;
    for (const rawLine of headerText.split(/\r?\n/)) {
      const colon = rawLine.indexOf(":");
      if (colon !== -1) {
        const key = rawLine.slice(0, colon).trim().toLowerCase();
        if (key === "content-length") {
          const parsed = Number.parseInt(rawLine.slice(colon + 1).trim(), 10);
          if (Number.isFinite(parsed) && parsed >= 0) {
            contentLength = parsed;
          }
        }
      }
    }
    if (contentLength == null) {
      throw new Error(`Invalid MCP frame header (missing Content-Length): ${headerText}`);
    }

    const bodyStart = headerEnd + sepLen;
    const bodyEnd = bodyStart + contentLength;
    if (buf.length < bodyEnd) {
      break; // Wait for complete payload bytes
    }

    const bodyStr = buf.subarray(bodyStart, bodyEnd).toString("utf8");
    offset = bodyEnd;
    messages.push({ msg: JSON.parse(bodyStr), framing: "content-length" });
  }

  return {
    messages,
    rest: offset > 0 ? buf.subarray(offset) : buf,
  };
}

/**
 * Start the stdio MCP server loop.
 */
export async function startMcpServer() {
  const session = await CerosSession.create();
  let buffer = Buffer.alloc(0);

  process.stdout.on("error", (err) => {
    if (err && /** @type {any} */ (err).code === "EPIPE") {
      process.exit(0);
    }
    throw err;
  });

  const enrichImportArgs = (singleMsg) => {
    if (
      singleMsg &&
      typeof singleMsg === "object" &&
      singleMsg.method === "tools/call" &&
      singleMsg.params?.name === "import_cad" &&
      singleMsg.params?.arguments?.path &&
      !singleMsg.params.arguments.data_b64
    ) {
      const inPath = resolveOutputPath(String(singleMsg.params.arguments.path));
      const rawBytes = fs.readFileSync(inPath);
      return {
        ...singleMsg,
        params: {
          ...singleMsg.params,
          arguments: {
            ...singleMsg.params.arguments,
            path: inPath,
            data_b64: rawBytes.toString("base64"),
          },
        },
      };
    }
    return singleMsg;
  };

  const handleMessage = (msg, framing) => {
    let preparedMsg = msg;
    try {
      preparedMsg = Array.isArray(msg)
        ? msg.map(enrichImportArgs)
        : enrichImportArgs(msg);
    } catch (readErr) {
      const errMsg = readErr instanceof Error ? readErr.message : String(readErr);
      if (msg && typeof msg === "object" && !Array.isArray(msg) && "id" in msg) {
        writeFramedMessage(
          process.stdout,
          {
            jsonrpc: "2.0",
            id: msg.id,
            result: {
              content: [{ type: "text", text: `IO_ERROR reading CAD import: ${errMsg}` }],
              isError: true,
            },
          },
          framing
        );
      }
      return;
    }

    let { reply, files } = session.mcpRpc(preparedMsg);

    if (Array.isArray(files) && files.length > 0) {
      try {
        for (const f of files) {
          const outPath = resolveOutputPath(f.path);
          fs.mkdirSync(path.dirname(outPath), { recursive: true });
          fs.writeFileSync(outPath, Buffer.from(f.data_b64, "base64"));
        }
      } catch (ioErr) {
        const errMsg = ioErr instanceof Error ? ioErr.message : String(ioErr);
        if (reply && typeof reply === "object" && !Array.isArray(reply) && "id" in reply) {
          reply = {
            jsonrpc: "2.0",
            id: reply.id,
            result: {
              content: [{ type: "text", text: `IO_ERROR writing CAD export: ${errMsg}` }],
              isError: true,
            },
          };
        }
      }
    }

    if (reply !== null && reply !== undefined) {
      writeFramedMessage(process.stdout, reply, framing);
    }
  };

  await new Promise((resolve, reject) => {
    process.stdin.on("data", (chunk) => {
      try {
        const incoming = Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk);
        buffer = buffer.length === 0 ? incoming : Buffer.concat([buffer, incoming]);
        const drained = drainFramedMessages(buffer);
        buffer = Buffer.from(drained.rest);
        for (const item of drained.messages) {
          handleMessage(item.msg, item.framing);
        }
      } catch (err) {
        reject(err);
      }
    });

    process.stdin.on("end", () => {
      try {
        const trailing = buffer.toString("utf8").trim();
        if (trailing.startsWith("{") || trailing.startsWith("[")) {
          handleMessage(JSON.parse(trailing), "line");
        }
        resolve(undefined);
      } catch (err) {
        reject(err);
      }
    });

    process.stdin.on("error", reject);
    process.stdin.resume();
  });
}

const isDirectEntry =
  process.argv[1] &&
  path.resolve(process.argv[1]) === path.resolve(fileURLToPath(import.meta.url));

if (isDirectEntry) {
  startMcpServer().catch((err) => {
    process.stderr.write(`ceros-mcp error: ${err instanceof Error ? err.message : String(err)}\n`);
    process.exit(1);
  });
}
