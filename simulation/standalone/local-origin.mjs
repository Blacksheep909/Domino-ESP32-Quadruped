// Studio's server listens on 127.0.0.1 only, but any web page open in the
// user's browser can still send it requests (a "simple" text/plain POST or a
// WebSocket needs no CORS approval) and a DNS-rebinding page can reach it
// under its own host name. Only requests addressed to a loopback host, from a
// loopback page or from no page at all (Node tools, curl), are let through.
const LOOPBACK_HOSTS = new Set(["127.0.0.1", "localhost", "[::1]", "::1"]);

function loopbackHostname(value) {
  try {
    return LOOPBACK_HOSTS.has(new URL(value).hostname);
  } catch {
    return false;
  }
}

export function isTrustedLocalRequest(headers = {}) {
  const host = headers.host;
  if (!host || !loopbackHostname(`http://${host}`)) return false;
  const origin = headers.origin;
  if (origin === undefined) return true;
  if (origin === "null") return false;
  return loopbackHostname(origin);
}
