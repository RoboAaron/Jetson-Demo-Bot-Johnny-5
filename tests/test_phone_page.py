"""The real phone page in a real browser with simulated fingers, talking to the real ESP32 rules.

Skipped where Chrome, playwright, aiohttp or g++ is missing. An iPhone or Android phone still has to be tried by hand.
"""
import asyncio, re, shutil, subprocess, time
from pathlib import Path
import pytest

aiohttp = pytest.importorskip('aiohttp')
pw = pytest.importorskip('playwright.async_api')
from aiohttp import web

ROOT = Path(__file__).resolve().parents[1]
if not (shutil.which('google-chrome') and shutil.which('g++')):
    pytest.skip('needs Chrome and g++', allow_module_level=True)
PAGE = re.search(r'R"PAGE\((.*)\)PAGE"', (ROOT / 'esp32/phone_drive/page.h').read_text(), re.S).group(1)
SEND = 5  # PHONE_SEND


class Esp:
    """Stands in for phone_drive.ino. Lines the Teensy would get end up in self.lines as (time, text)."""
    def __init__(self, exe):
        self.p = subprocess.Popen([exe, 'pipe'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.lines, self.sockets, self.n, self.key = [], [], 0, 'abc123'

    def ask(self, i, msg):
        self.p.stdin.write(f'{i} {int(time.monotonic() * 1000)} {msg}\n'); self.p.stdin.flush()
        r, line = self.p.stdout.readline().rstrip('\n').split(' ', 1)
        if int(r) == SEND: self.lines.append((time.monotonic(), line.split('*')[0]))
        return int(r)

    async def page(self, _): return web.Response(text=PAGE.replace('%KEY%', self.key), content_type='text/html')

    async def ws(self, req):
        s = web.WebSocketResponse(); await s.prepare(req)
        self.n += 1; me = self.n; self.sockets.append(s); k = 0
        async for m in s:
            r = self.ask(me, m.data); k += 1
            if r == 0: break
            if r in (1, 2, 3, 4): await s.send_str({1: 'OK', 2: 'N', 3: 'B', 4: 'H'}[r])
            elif k % 5 == 0 and m.data[0] == 'D': await s.send_str(f"S,{m.data.split(',')[2]},37.4,1,0")
        self.ask(me, 'CLOSE')
        return s

    def cmds(self, since): return [tuple(map(int, l.split(',')[3:])) for t, l in self.lines if t >= since and l.startswith('DRV')]


def moving(c): return [x for x in c if x != (0, 0)]


@pytest.fixture(scope='module')
def exe(tmp_path_factory):
    e = str(tmp_path_factory.mktemp('phone') / 'link')
    subprocess.run(['g++', '-std=c++17', '-o', e, str(ROOT / 'tests/firmware/test_phone_link.cpp')], check=True)
    return e


def with_phone(exe, check, size=(390, 844)):
    async def go():
        esp = Esp(exe); app = web.Application(); app.router.add_get('/', esp.page); app.router.add_get('/ws', esp.ws)
        run = web.AppRunner(app, shutdown_timeout=0.2); await run.setup(); site = web.TCPSite(run, '127.0.0.1', 0); await site.start()
        url = f'http://127.0.0.1:{site._server.sockets[0].getsockname()[1]}/'
        async with pw.async_playwright() as p:
            b = await p.chromium.launch(channel='chrome')
            ctx = await b.new_context(viewport={'width': size[0], 'height': size[1]}, has_touch=True, is_mobile=True)
            page = await ctx.new_page(); errors = []; page.on('pageerror', lambda e: errors.append(str(e)))
            await page.goto(url); await page.wait_for_selector('#state.ok')
            cdp = await ctx.new_cdp_session(page)

            async def touch(kind, *names):  # fingers now on the glass, by button name or (x, y)
                pts = []
                for i, n in enumerate(names):
                    if isinstance(n, str):
                        box = await page.get_by_role('button', name=n).bounding_box(); n = (box['x'] + box['width'] / 2, box['y'] + box['height'] / 2)
                    pts.append({'x': n[0], 'y': n[1], 'id': i})
                await cdp.send('Input.dispatchTouchEvent', {'type': 'touch' + kind, 'touchPoints': pts})
            try:
                await check(esp, page, touch, ctx, url)
                assert errors == []
            finally:
                await b.close(); await run.cleanup(); esp.p.kill()
    asyncio.run(go())


def test_buttons_signs_and_release(exe):
    async def check(esp, page, touch, *_):
        for name, want in (('Forward', (100, 0)), ('Back', (-100, 0)), ('Turn left', (0, 500)), ('Turn right', (0, -500))):
            t = time.monotonic(); await touch('Start', name); await asyncio.sleep(.5); c = moving(esp.cmds(t))
            assert set(c) == {want} and 7 <= len(c) <= 14, (name, c)
            await touch('End'); await asyncio.sleep(.1); t = time.monotonic(); await asyncio.sleep(.3)
            assert set(esp.cmds(t)) == {(0, 0)}
        t = time.monotonic(); await touch('Start', 'Forward'); await touch('Start', 'Forward', 'Turn left'); await asyncio.sleep(.3)
        assert esp.cmds(t)[-1] == (100, 500)
        await touch('End'); await asyncio.sleep(.1)
        t = time.monotonic(); await touch('Start', 'Forward', 'Back'); await asyncio.sleep(.2); assert esp.cmds(t)[-1] == (0, 0)  # they cancel
        await touch('End')
        assert '37.4 V' in await page.inner_text('#batt')
    with_phone(exe, check)


def test_everything_that_must_count_as_letting_go(exe):
    async def check(esp, page, touch, *_):
        async def press():
            await touch('Start', 'Forward'); await asyncio.sleep(.2); assert esp.cmds(0)[-1] == (100, 0)

        async def stopped(why):
            await asyncio.sleep(.1); t = time.monotonic(); await asyncio.sleep(.3)
            assert moving(esp.cmds(t)) == [], why
        await press(); await touch('Move', (195, 60)); await stopped('slid off')
        await touch('Move', 'Forward'); await stopped('slid back on without a new press')
        await touch('End')
        await press(); await touch('Cancel'); await stopped('phone took the touch away')
        await press(); await page.evaluate("dispatchEvent(new Event('blur'))"); await stopped('something came in front'); await touch('End')
        await press()
        await page.evaluate("Object.defineProperty(document,'hidden',{value:true,configurable:true});document.dispatchEvent(new Event('visibilitychange'))")
        await asyncio.sleep(.1); t = time.monotonic(); await asyncio.sleep(.6)
        assert esp.cmds(t) == [], 'locked or in the background: silent'
        await page.evaluate("Object.defineProperty(document,'hidden',{value:false,configurable:true});document.dispatchEvent(new Event('visibilitychange'))")
        await page.wait_for_selector('#state.ok'); await stopped('back, finger still down'); await touch('End')
        await press(); await esp.sockets[-1].close(); await stopped('connection dropped')
        await page.wait_for_selector('#state.ok', timeout=4000); await stopped('reconnected, finger still down'); await touch('End'); await press()
        await page.close(); t = time.monotonic() + .1; await asyncio.sleep(.6)
        assert esp.cmds(t) == [], 'page closed'
    with_phone(exe, check)


def test_frozen_page_then_catch_up(exe):
    async def check(esp, page, touch, *_):
        await touch('Start', 'Forward'); await asyncio.sleep(.3)
        await page.evaluate("()=>{const e=performance.now()+800;while(performance.now()<e);}")  # the phone hangs, finger down
        t = time.monotonic(); await asyncio.sleep(.4)
        assert moving(esp.cmds(t)) == [], 'must let go and press again'
        assert 'Signal stalled' in await page.inner_text('#state')
        assert not await page.get_by_role('button', name='Forward').evaluate("b=>b.classList.contains('on')")
        await touch('End'); await asyncio.sleep(.1); await touch('Start', 'Forward'); await asyncio.sleep(.2); assert esp.cmds(0)[-1] == (100, 0)
    with_phone(exe, check)


def test_opposing_buttons_cancel_and_do_not_resume_on_single_release(exe):
    async def check(esp, page, touch, *_):
        await touch('Start', 'Forward'); await asyncio.sleep(.2)
        assert esp.cmds(0)[-1] == (100, 0)
        t = time.monotonic()
        await touch('Start', 'Forward', 'Back'); await asyncio.sleep(.2)
        assert esp.cmds(t)[-1] == (0, 0)
        assert not await page.get_by_role('button', name='Forward').evaluate("b=>b.classList.contains('on')")
        assert not await page.get_by_role('button', name='Back').evaluate("b=>b.classList.contains('on')")
        # Release Back while keeping Forward finger down: must NOT resume Forward.
        t = time.monotonic()
        await touch('Move', 'Forward'); await asyncio.sleep(.25)
        assert moving(esp.cmds(t)) == []
        await touch('End')
    with_phone(exe, check)


def test_second_phone_and_motors_off(exe):
    async def check(esp, page, touch, ctx, url):
        two = await ctx.new_page(); await two.goto(url)
        await two.wait_for_function("document.querySelector('#state').textContent==='Someone else is driving'")
        await page.bring_to_front()
        await touch('Start', 'Hold for motors off'); await asyncio.sleep(.25); await touch('End'); await asyncio.sleep(.5)
        assert not [l for _, l in esp.lines if l == 'KILL'], 'a tap must not do it'
        await touch('Start', 'Hold for motors off'); await asyncio.sleep(.8); await touch('End')
        assert len([l for _, l in esp.lines if l == 'KILL']) == 3
    with_phone(exe, check)


@pytest.mark.parametrize('size', [(320, 568), (390, 844), (844, 390), (568, 320)])
def test_fits_the_screen(exe, size):
    async def check(esp, page, *_):
        for b in await page.get_by_role('button').all():
            r = await b.bounding_box()
            assert r['x'] >= 0 and r['y'] >= 0 and r['x'] + r['width'] <= size[0] and r['y'] + r['height'] <= size[1] and min(r['width'], r['height']) >= 44, r
    with_phone(exe, check, size)
