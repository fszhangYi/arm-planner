document.getElementById("loginForm").addEventListener("submit", async (e) => {
  e.preventDefault();
  const err = document.getElementById("loginError");
  err.hidden = true;
  try {
    const status = await api("/api/auth/status");
    if (!status.auth_enabled) {
      location.replace("/");
      return;
    }
    await api("/api/auth/login", {
      method: "POST",
      body: JSON.stringify({
        username: document.getElementById("username").value,
        password: document.getElementById("password").value,
      }),
    });
    location.replace("/");
  } catch (_) {
    err.textContent = "登录失败";
    err.hidden = false;
  }
});

(async function () {
  try {
    const me = await api("/api/auth/me");
    if (me.authenticated) location.replace("/");
  } catch (_) {}
})();