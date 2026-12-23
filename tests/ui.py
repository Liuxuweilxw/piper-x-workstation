import sys
from pathlib import Path
import subprocess
from playwright.sync_api import sync_playwright, expect
app=Path(__file__).resolve().parents[1]/'app'
proc=subprocess.Popen([sys.executable,str(app/'main.py'),'--headless'],stdout=subprocess.PIPE,encoding='utf8')
proc.stdout.readline()
url=proc.stdout.readline().strip()
try:
    with sync_playwright() as pw:
        b=pw.chromium.launch(args=['--no-sandbox','--enable-unsafe-swiftshader','--use-fake-device-for-media-stream','--use-fake-ui-for-media-stream'])
        p=b.new_page(viewport={'width':1366,'height':900},accept_downloads=True)
        errors=[]
        p.on('pageerror',lambda ex:errors.append(str(ex)))
        p.on('console',lambda msg: print(msg.type,msg.text[:130]))
        p.goto(url)
        q=p.locator
        p.wait_for_timeout(1400)
        p.screenshot(path='/tmp/PiperHome.png',full_page=True)
        print(errors)
        expect(q('#scene canvas')).to_have_count(1)
        angle=q('.axis b').first
        expect(angle).to_have_text('0.0°')
        q('.axis button').nth(1).click()
        expect(angle).to_have_text('1.0°')
        q('#steps button').first.click()
        q('.axis button').first.click()
        expect(angle).to_have_text('0.5°')
        q('[data-grip="-5"]').click()
        expect(q('#width')).to_have_text('43.0')
        q('#lock').click()
        expect(q('.axis button').first).to_be_disabled()
        q('#lock').click()
        expect(q('.axis button').first).to_be_enabled()
        q('#stop').click()
        expect(q('#warning')).to_be_visible()
        expect(q('[data-grip="5"]')).to_be_disabled()
        q('#reset').click()
        expect(angle).to_have_text('0.0°')
        q('#connect').click()
        q('#confirm').click()
        expect(q('#toast')).to_contain_text('Windows')
        expect(q('#detail')).to_contain_text('连接未确认')
        expect(q('#mode')).to_have_text('模拟模式')
        q('#dismiss').click()
        expect(q('#diagnosis')).to_be_hidden()
        q('#expand').click()
        q('#demo').click()
        el=q('#pixels')
        box=el.bounding_box()
        el.click(position={'x':box['width']*.2,'y':box['height']*.4})
        expect(q('#result')).to_contain_text('中心像素')
        with p.expect_download() as dl:q('#save').click()
        import json
        t=json.loads(dl.value.path().read_text())['target']
        assert abs(t['x']-164)<3 and abs(t['y']-265)<3,t
        p.screenshot(path='/tmp/PiperVision.png',full_page=True)
        q('#openCam').click()
        expect(q('#shot')).to_be_enabled()
        with p.expect_download() as dl:q('#shot').click()
        assert dl.value.path().read_bytes().startswith(b'\x89PNG')
        q('#openCam').click()
        expect(q('#shot')).to_be_disabled()
        q('[data-tab="logs"]').click()
        with p.expect_download() as dl:q('#export').click()
        assert len(json.loads(dl.value.path().read_text()))>=9
        q('[data-tab="home"]').click()
        for w in [1024,820,390]:
            p.set_viewport_size({'width':w,'height':780})
            p.wait_for_timeout(200)
            assert p.evaluate('document.documentElement.scrollWidth<=innerWidth'),w
        assert not errors,errors
        print('PASS: Chromium UI, joints, gripper, lock, stop, error handling, pixel target, virtual camera, downloads and widths')
        b.close()
finally:proc.terminate();proc.wait()
