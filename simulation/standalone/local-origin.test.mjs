import assert from "node:assert/strict";
import test from "node:test";
import { isTrustedLocalRequest } from "./local-origin.mjs";

test("Studio's own page and local tools are trusted", () => {
  assert.equal(isTrustedLocalRequest({ host: "127.0.0.1:8770", origin: "http://127.0.0.1:8770" }), true);
  assert.equal(isTrustedLocalRequest({ host: "localhost:5173", origin: "http://localhost:5173" }), true);
  assert.equal(isTrustedLocalRequest({ host: "127.0.0.1:8770" }), true);
  assert.equal(isTrustedLocalRequest({ host: "[::1]:8770", origin: "http://[::1]:8770" }), true);
});

test("other web pages and rebinding host names are refused", () => {
  assert.equal(isTrustedLocalRequest({ host: "127.0.0.1:8770", origin: "https://example.com" }), false);
  assert.equal(isTrustedLocalRequest({ host: "127.0.0.1:8770", origin: "http://127.0.0.1.example.com" }), false);
  assert.equal(isTrustedLocalRequest({ host: "127.0.0.1:8770", origin: "null" }), false);
  assert.equal(isTrustedLocalRequest({ host: "rebind.example.com:8770" }), false);
  assert.equal(isTrustedLocalRequest({}), false);
});
