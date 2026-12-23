/** Session bootstrap, authenticated RPC fetch helpers, and browser file download utilities. */

export function bootstrapSession() {
  const session = location.hash.slice(1) || sessionStorage.keyForArm
  if (session) sessionStorage.keyForArm = session
  history.replaceState(null, '', '/')
  return session || ''
}

export function createApiClient(session) {
  async function postJson(action, params = {}, timeoutMs = 6000) {
    const reply = await fetch('/api', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-Session': session || '' },
      body: JSON.stringify({ action, ...params }),
      signal: AbortSignal.timeout(timeoutMs),
    })
    const out = await reply.json()
    if (!reply.ok) {
      throw Object.assign(new Error(out.error || '请求失败'), { known: reply.status === 409 })
    }
    return out
  }

  function utilApi(action, params = {}) {
    return postJson(action, params, action === 'depth_start' ? 14000 : 6000)
  }

  function armApi(action, params = {}) {
    return postJson(action, params, action === 'connect' ? 24000 : 6000)
  }

  async function downloadSessionZip(sessionId) {
    const r = await fetch(`/datasets/${encodeURIComponent(sessionId)}.zip`, {
      headers: { 'X-Session': session || '' },
    })
    if (!r.ok) throw new Error(`HTTP ${r.status}`)
    const blob = await r.blob()
    const a = document.createElement('a')
    a.href = URL.createObjectURL(blob)
    a.download = `${sessionId}.zip`
    a.click()
    setTimeout(() => URL.revokeObjectURL(a.href), 5000)
  }

  function sendKeepalive(action) {
    fetch('/api', {
      method: 'POST',
      keepalive: true,
      headers: { 'Content-Type': 'application/json', 'X-Session': session || '' },
      body: JSON.stringify({ action }),
    }).catch(() => {})
  }

  return { utilApi, armApi, downloadSessionZip, sendKeepalive }
}

export function downloadJson(name, content) {
  const a = document.createElement('a')
  a.href = URL.createObjectURL(new Blob([JSON.stringify(content, null, 2)], { type: 'application/json' }))
  a.download = `${name}-${Date.now()}.json`
  a.click()
  setTimeout(() => URL.revokeObjectURL(a.href), 5000)
}
