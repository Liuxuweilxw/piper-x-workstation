"""Updated Playwright UI smoke test matching the current Windows 11 workstation DOM."""
from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile

from playwright.sync_api import expect, sync_playwright

APP_DIR = Path(__file__).resolve().parents[1] / 'app'
OUT_DIR = Path(tempfile.gettempdir())


def main() -> None:
    proc = subprocess.Popen(
        [sys.executable, '-X', 'utf8', str(APP_DIR / 'main.py'), '--headless'],
        stdout=subprocess.PIPE,
        encoding='utf-8',
    )
    assert proc.stdout is not None
    proc.stdout.readline()
    url = proc.stdout.readline().strip()
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch(
                args=[
                    '--no-sandbox',
                    '--enable-unsafe-swiftshader',
                    '--use-fake-device-for-media-stream',
                    '--use-fake-ui-for-media-stream',
                ]
            )
            page = browser.new_page(viewport={'width': 1366, 'height': 900}, accept_downloads=True)
            errors: list[str] = []
            page.on('pageerror', lambda ex: errors.append(str(ex)))
            page.goto(url)
            q = page.locator
            page.wait_for_timeout(1200)
            page.screenshot(path=str(OUT_DIR / 'PiperHome.png'), full_page=True)

            # 3D canvas & pose preview
            expect(q('#scene canvas')).to_have_count(1)
            expect(q('#pillModel')).to_contain_text('PiPER X')

            # Joint jog & step size
            j1_val = q('.axis .axisVal').first
            expect(j1_val).to_have_text('0.0°')
            q('.axis .stepBtn').nth(1).click()
            expect(j1_val).to_have_text('1.0°')
            q('#steps button').first.click()
            q('.axis .stepBtn').first.click()
            expect(j1_val).to_have_text('0.5°')

            # Gripper jog
            expect(q('#width')).to_have_text('48.0')
            q('[data-grip="-5"]').click()
            expect(q('#width')).to_have_text('43.0')

            # Lock / unlock & E-stop / reset
            q('#lock').click()
            expect(q('.axis .stepBtn').first).to_be_disabled()
            q('#lock').click()
            expect(q('.axis .stepBtn').first).to_be_enabled()
            q('#stop').click()
            expect(q('#warning')).to_be_visible()
            expect(q('[data-grip="5"]')).to_be_disabled()
            q('#reset').click()
            expect(j1_val).to_have_text('0.0°')

            # Switch across NavigationView tabs
            for tab_id in ('vision', 'choreo', 'dataset', 'devices', 'logs', 'home'):
                q(f'[data-tab="{tab_id}"]').click()
                expect(q(f'#tab-{tab_id}')).to_be_visible()

            # Logs export
            q('[data-tab="logs"]').click()
            with page.expect_download() as dl:
                q('#export').click()
            assert len(json.loads(dl.value.path().read_text(encoding='utf-8'))) >= 3

            # Responsive widths without horizontal overflow
            q('[data-tab="home"]').click()
            for w in (1280, 1024, 820):
                page.set_viewport_size({'width': w, 'height': 780})
                page.wait_for_timeout(150)
                assert page.evaluate('document.documentElement.scrollWidth<=innerWidth'), w

            assert not errors, errors
            print('PASS: Windows 11 Workstation Playwright UI smoke test')
            browser.close()
    finally:
        proc.terminate()
        proc.wait(timeout=5)


if __name__ == '__main__':
    main()
