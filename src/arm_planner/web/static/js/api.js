async function api(path, options = {}) {
  const res = await fetch(path, {
    credentials: "same-origin",
    headers: { "Content-Type": "application/json", ...(options.headers || {}) },
    ...options,
  });
  const text = await res.text();
  let data = null;
  try { data = text ? JSON.parse(text) : null; } catch (_) { data = { raw: text }; }
  if (!res.ok) {
    const detail =
      data &&
      (data.message ||
        (typeof data.detail === "string" ? data.detail : null) ||
        (Array.isArray(data.detail) ? data.detail[0] && data.detail[0].msg : null));
    const err = new Error(detail || res.statusText || "request failed");
    err.status = res.status;
    err.data = data;
    throw err;
  }
  return data;
}