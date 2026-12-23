/** Fluent SVG icon registry and declarative DOM injector. */
export const ICONS = {
  home: 'M3 10.5 12 3l9 7.5V20a1 1 0 0 1-1 1h-5v-6H9v6H4a1 1 0 0 1-1-1z',
  camera: 'M3 6h12v12H3zM15 10l6-4v12l-6-4',
  play: 'M6 4l14 8-14 8z',
  cpu: 'M9 3v3m6-3v3M9 18v3m6-3v3M3 9h3m-3 6h3m12-6h3m-3 6h3M7 7h10v10H7z',
  log: 'M3 12a9 9 0 1 0 2-6L3 8m0-5v5h5m4-1v5l3 2',
  help: 'M12 2a10 10 0 1 0 0 20 10 10 0 1 0 0-20zm-2.3 7.3a2.5 2.5 0 0 1 4.6 1c0 1.4-2.3 1.8-2.3 3m0 3.2h.01',
  stop: 'M8 2h8l6 6v8l-6 6H8l-6-6V8zM9 9h6v6H9z',
  plug: 'M8 3v5m8-5v5M5 8h14M6 8v3a6 6 0 1 0 12 0V8m-6 9v5',
  cube: 'M12 2 3 7v10l9 5 9-5V7zM3 7l9 5 9-5m-9 5v10',
  rotate: 'M3 11a9 9 0 1 1 2 7M3 4v7h7',
  off: 'M3 3l18 18M8 6h7v7m0-3 6-4v11M3 7v11h12',
  snapshot: 'M3 7h4l2-3h6l2 3h4v13H3zM8 13a4 4 0 1 0 8 0 4 4 0 1 0-8 0',
  sliders: 'M3 6h4m4 0h10M3 12h11m4 0h3M3 18h4m4 0h10M7 4h4v4H7zm7 6h4v4h-4zm-7 6h4v4H7z',
  grip: 'M4 4v8l5 4h6l5-4V4M4 5h4m8 0h4M9 16v4h6v-4',
  depth: 'M12 3 2 8l10 5 10-5-10-5zM2 13l10 5 10-5M2 18l10 5 10-5',
  target: 'M12 2v4m0 12v4M2 12h4m12 0h4M12 7a5 5 0 1 0 0 10 5 5 0 1 0 0-10z',
  focus: 'M3 8V4h5m8 0h5v4M3 16v4h5m8 0h5v-4M8 12a4 4 0 1 0 8 0 4 4 0 1 0-8 0',
  bookmark: 'M6 3h12v18l-6-4-6 4z',
  arm: 'M4 20h12M8 20l-1-8 7-6 5 4m-2 4 4-1',
  database: 'M4 6c0-1.7 3.6-3 8-3s8 1.3 8 3-3.6 3-8 3-8-1.3-8-3zm0 0v6c0 1.7 3.6 3 8 3s8-1.3 8-3V6m-16 6v6c0 1.7 3.6 3 8 3s8-1.3 8-3v-6',
  theme: 'M12 3a6 6 0 0 0 9 9 9 9 0 1 1-9-9z',
}

export function injectIcons(root = document) {
  root.querySelectorAll('[data-i]').forEach(el => {
    const d = ICONS[el.dataset.i]
    if (d) {
      el.innerHTML = `<svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="${d}"/></svg>`
    }
  })
}
