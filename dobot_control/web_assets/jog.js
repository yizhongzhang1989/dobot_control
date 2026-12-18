import { $, sleep } from './common.js';

export function setupJog(ui, canMove, update) {
  const physical = () => ui.info?.backend === 'hardware';
  const nativeJog = () => physical() && ui.has('native_jog') && ui.info.dashboard_writable;
  const continuous = () => nativeJog() && $('jog-mode').value === 'hold';
  const jogHint = '按住单轴 ± 点动，松开制动。点动倍率 1%，最多 2 秒，约 5° 或 5 mm 开始制动。';
  let heldJog = null;
  const jogReady = () => nativeJog() && canMove() && !ui.state.motion && !ui.state.feedback_frozen &&
    ui.feedbackAge < 0.12 && !ui.state.errors?.length && ui.state.frames?.tcp?.active === 'flange';
  function releaseJog() {
    const op = heldJog;
    if (!op) return;
    heldJog = null;
    delete op.button.dataset.held;
    if (op.begun) {
      ui.session.post('jog', { finish_drag: op.id }).catch(e =>
        ui.report('点动停止请求未确认：' + e.message, 'error'));
    }
  }
  async function pressJog(button, axis, event) {
    if (event.button !== 0 || !event.isPrimary || heldJog || !jogReady()) return;
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    const s = ui.state;
    const op = heldJog = {
      button, axis, id: crypto.randomUUID(), pointer: event.pointerId, session: ui.session.generation,
      start: [s.instance_id, s.command_generation, s.feedback_generation, s.takeover_generation,
        s.frames.revision, s.settings_revision], begun: false,
    };
    button.dataset.held = 'true';
    try {
      while (heldJog === op && !document.hidden && ui.tab === 'control' && ui.authorized &&
             ui.session.generation === op.session && ui.state?.enabled && !ui.state.errors?.length &&
             !ui.state.feedback_frozen && button.hasPointerCapture(op.pointer)) {
        const result = await ui.session.post('jog', { jog: {
          axis, id: op.id, start: op.start, begin: !op.begun, stamp_ms: Date.now(),
        } });
        if (!result.accepted || !Number.isInteger(result.generation)) throw Error('点动请求未确认');
        if (!result.streaming) break;
        op.start[1] = result.generation;
        if (!op.begun && heldJog !== op) {
          await ui.session.post('jog', {finish_drag: op.id});
          break;
        }
        op.begun = true;
        await sleep(35);
      }
    } catch (e) {
      if (heldJog === op) ui.report(e.message, 'error');
    } finally {
      if (heldJog === op) releaseJog();
    }
  }
  function bindJog(button, axis, enabled) {
    button.addEventListener('pointerdown', e => {
      if (enabled()) pressJog(button, axis, e);
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      button.addEventListener(type, e => {
        if (heldJog?.pointer === e.pointerId && heldJog.button === button) releaseJog();
      });
    }
  }
  $('jog-mode').onchange = () => { releaseJog(); update(); };
  window.addEventListener('pagehide', releaseJog);
  return {
    bind: bindJog,
    release: releaseJog,
    enabled: nativeJog,
    continuous,
    hint: jogHint,
    get active() { return !!heldJog; },
    disabled: button => heldJog ? heldJog.button !== button : !jogReady(),
  };
}
