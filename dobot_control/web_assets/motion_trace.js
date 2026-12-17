// Browser transport events are observations, not motion outcomes.
// Retain only bounded diagnostics; never record request bodies or control tokens.
export class MotionTrace {
  constructor() {
    this.records = [];
    this.transport = null;
  }
  begin(kind, state, generation) {
    const entry = {
      kind, instance_id: state?.instance_id, generation, id: null,
      started_ms: Date.now(), status: 'submitting', events: [],
    };
    this.records.unshift(entry);
    this.records.length = Math.min(20, this.records.length);
    this.current = entry;
    this.note('submit', { transport: this.transport, source_ms: state?.timestamp_ms });
    return entry;
  }
  note(event, fields = {}, entry = this.current) {
    if (!entry) return;
    const now = Date.now();
    entry.events.push({ event, time_ms: now, ...fields });
    if (entry.events.length > 64) entry.events.splice(1, 1);
  }
  state(s, transport) {
    const entry = this.current;
    if (this.transport !== transport)
      this.note('transport', { transport, source_ms: s.timestamp_ms });
    this.transport = transport;
    if (!entry || entry.instance_id !== s.instance_id) return;
    const task = s.last_motion;
    if (!task || !entry.id || task.id !== entry.id) return;
    const phase = task.firmware_status || task.status;
    if (phase !== entry.phase) {
      entry.phase = phase;
      this.note('phase', { phase, source_ms: s.timestamp_ms,
        feedback_age_ms: Math.round(s.feedback_age * 1000) });
    }
  }
  finish(entry, result, via) {
    if (!entry.id || result?.id !== entry.id || !['succeeded', 'cancelled', 'aborted'].includes(result.status))
      return false;
    entry.status = result.status;
    this.note('terminal', { via, status: result.status, firmware_status: result.firmware_status,
      elapsed_s: result.elapsed, error: result.error || '' }, entry);
    if (this.current === entry) this.current = null;
    return true;
  }
  unknown(entry, reason) {
    entry.status = 'unknown';
    this.note('unknown', { reason }, entry);
    if (this.current === entry) this.current = null;
  }
}
