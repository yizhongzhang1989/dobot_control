"""Replay local samples through the actual 3D renderer; no ROS or device access."""

from pathlib import Path
from urllib.parse import urlparse

import pytest
from playwright.sync_api import sync_playwright

WEB = Path(__file__).resolve().parents[1] / "dobot_control"


def serve(route):
    # Do not run the application or let this fixture make a network request.
    path = urlparse(route.request.url).path
    if path == "/":
        html = (WEB / "dashboard.html").read_text()
        return route.fulfill(
            content_type="text/html",
            body=html.replace('<script type="module" src="/web_assets/app.js"></script>', ""),
        )
    asset = WEB / (
        "assets/model/m1pro.urdf"
        if path == "/robot/model.urdf"
        else path[1:].replace("robot/meshes/", "assets/model/meshes/")
    )
    if not asset.is_file() or not asset.resolve().is_relative_to(WEB):
        return route.abort()
    return route.fulfill(path=asset)


@pytest.mark.parametrize("webgl", [True, False])
def test_visual_playback_is_bounded_and_never_changes_measurements(webgl):
    with sync_playwright() as pw:
        args = ["--enable-unsafe-swiftshader"] if webgl else ["--disable-webgl"]
        browser = pw.chromium.launch(args=args)
        try:
            page = browser.new_page(viewport={"width": 1160, "height": 780})
            page.route("**/*", serve)
            page.goto("http://127.0.0.1:17719/")
            report = page.evaluate(REPLAY)
            assert report["webgl"] == webgl
            assert report["draws"] > report["samples"] * 2
            assert report["rawZ"] == pytest.approx(report["expectedZ"])
            assert report["trail"] == pytest.approx(report["expectedZ"])
            assert report["last"] == pytest.approx(report["expectedZ"][-1])
            assert report["lag"] <= 90.001
            assert report["disconnect"] and report["reset"] and report["hold"]
            assert report["preview"] and report["axes"] and report["viewChanged"]
            assert report["bufferReused"]
            widths = report["stripeWidths"]
            assert min(widths) >= 4 and max(widths) - min(widths) <= 2, widths
        finally:
            browser.close()


REPLAY = """
async () => {
  const {Viewer} = await import('/web_assets/viewer.js');
  const {Telemetry} = await import('/web_assets/telemetry.js');
  // Deliver identical, deterministic 20 Hz feedback to a 60 Hz display.
  let now = 0, callbacks = [], seq = 0;
  performance.now = () => now;
  window.requestAnimationFrame = (cb) => { callbacks.push(cb); return ++seq };
  const render = (time) => {
    now = time;
    const current = callbacks;
    callbacks = [];
    current.forEach((cb) => cb(time));
  };
  const v = new Viewer(), chart = new Telemetry();
  await v.load();
  const links = v.model.groups.map(group=>group.children.find(item=>item.isMesh));
  if (links.map(m=>m.geometry.attributes.position.count/3).join()!=='25346,5524,10564,6718,446')
    throw Error('Missing OEM mesh');
  v.model.set([.25,-.7,.12,.1]);
  const flange=v.model.wrist.getWorldPosition(v.camera.position.clone());
  if (Math.abs(flange.x-.2*(Math.cos(.25)+Math.cos(-.45)))>1e-8 ||
      Math.abs(flange.y-.2*(Math.sin(.25)+Math.sin(-.45)))>1e-8 || Math.abs(flange.z-.12)>1e-8)
    throw Error('CAD offsets changed the flange');
  const emit = (t, z, extra = {}) => {
    const s = {
      backend:'hardware', instance_id:'rig', feedback_generation:1, frames:{revision:1},
      timestamp_ms:1700000000000+t, enabled:true, connected:true, errors:[],
      mode:'running', positions:[0,.8,z,.4], velocities:[0,0,.05,0],
      tcp_pose:{position:[.33934134,.14347122,z],orientation:[0,0,0,1]},
      target_positions:[0,.8,.24,.4], ...extra,
    };
    v.update(s); chart.update(s);
  };
  let z = .06, last = z, lag = 0;
  const firstBuffer = v.trail.geometry.attributes.position;
  const initialView = v.camera.position.clone();
  const rendered = new Set(), expectedZ = [];
  for (let i=0; i<42; i++) {
    now = i*1000/60;
    if (i%3===0) {
      z = .06 + now*.00005;
      emit(i/3*50,z);
      expectedZ.push(z*1000);
    }
    render(now);
    const shown = v.model.slide.position.z;
    if (shown > z+1e-9 || shown < last-1e-9) throw Error('Prediction or rewind');
    const visibleTail = v.trace[v.trail.geometry.drawRange.count - 1];
    if (visibleTail?.z > shown+1e-9) throw Error('Trail leads visible measured pose');
    rendered.add(shown);
    lag = Math.max(lag,(z-shown)/.00005);
    last = shown;
  }
  render(now+100);
  const result = {
    webgl:!!v.renderer, draws:rendered.size, samples:expectedZ.length, expectedZ, lag,
    last:v.model.slide.position.z*1000, rawZ:chart.samples.map(r=>r.positions[2]),
    trail:v.trace.map(p=>p.z*1000), bufferReused:firstBuffer===v.trail.geometry.attributes.position,
  };
  emit(650,z); // stale duplicate cannot contribute to history or speeds.
  if (chart.samples.length!==expectedZ.length) throw Error('Duplicate');
  v.preview([0,.8,.24,.4]); render(now+16);
  result.preview=v.ghost.base.visible && v.aim.visible &&
      v.ghost.slide.position.z===.24 && v.model.slide.position.z===z;
  document.getElementById('toggle-axes').click(); render(now+16);
  result.axes=!v.axes.visible;
  v.view('top'); render(now+16);
  result.viewChanged=v.camera.position.distanceTo(initialView)>.1;
  emit(700,.11); render(now+16);
  emit(750,.12,{mode:'fault',errors:['hold'],stop_unconfirmed:true}); render(now+16);
  result.hold=v.model.slide.position.z===.12 && callbacks.length===0;
  emit(800,.14,{feedback_generation:2}); render(now+16);
  result.reset=v.model.slide.position.z===.14 && v.trace.length===1 &&
      chart.samples.length===1 && !v.ghost.base.visible;
  emit(850,.15,{feedback_generation:2}); render(now+16);
  // The front-view stripe used to taper into long blue triangles. Read the
  // actual framebuffer in the same frame, before WebGL discards its contents.
  v.view('front'); render(now+16);
  const source = document.getElementById('arm');
  const ctx = document.createElement('canvas').getContext('2d', {willReadFrequently:true});
  ctx.canvas.width = source.width;
  ctx.canvas.height = source.height;
  ctx.drawImage(source, 0, 0);
  result.stripeWidths = [0.2, 0.3, 0.4, 0.5, 0.6, 0.7].map(f => {
    const y = Math.round(f * source.height);
    const row = ctx.getImageData(0, y, source.width / 2, 1).data;
    let blue = 0;
    for (let i = 0; i < row.length; i += 4)
      if (row[i+2] > 100 && row[i+2] - row[i] > 65 && row[i+2] - row[i+1] > 30) blue++;
    return blue;
  });
  v.update(null); chart.update(null); render(now+16);
  result.disconnect=!v.model.base.visible && !v.marker.visible && !v.trace.length &&
      !chart.samples.length && !callbacks.length;
  return result;
}
"""
