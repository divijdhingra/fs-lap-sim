// Current or out of date: a status for every stored result.
//
// A stored result (a sweep, the points table, a run from the team sim) keeps a
// note of the inputs it was worked out from: its "stamp". When the page draws the
// result it compares the stamp with today's inputs. If nothing it depends on has
// changed the result is current; otherwise it is out of date, and the badge says
// which inputs changed. Out-of-date results are kept, never deleted, so they can
// still be read and compared.
//
// Inputs are a flat object of "label, unit" -> value, so the reason can be shown
// in plain words without knowing what kind of result it is.

export function stamp(deps) {
  return { at: new Date().toISOString(), deps: JSON.parse(JSON.stringify(deps)) };
}

// What changed between the stamp and the inputs now: [{ label, was, now }].
export function changes(st, now) {
  if (!st || !now) return [];
  const keys = [...new Set([...Object.keys(st.deps), ...Object.keys(now)])];
  return keys.filter((k) => JSON.stringify(st.deps[k]) !== JSON.stringify(now[k]))
    .map((k) => ({ label: k, was: st.deps[k], now: now[k] }));
}

const show = (v) => (v == null ? "none" : typeof v === "number" ? String(+v.toFixed(4)) : String(v));
const when = (iso) => {
  const d = new Date(iso), today = new Date().toDateString() === d.toDateString();
  return today ? d.toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", hourCycle: "h23" }) : d.toLocaleString([], { day: "numeric", month: "short", hour: "2-digit", minute: "2-digit", hourCycle: "h23" });
};

// now: today's inputs, or null when they cannot be read (then the badge only says when it was worked out).
export function status(st, now) {
  if (!st) return { state: "missing", text: "Not run yet", reasons: [] };
  if (now == null) return { state: "unknown", text: `Worked out ${when(st.at)}`, reasons: ["Cannot check whether it is still current: the simulator it came from is not connected."] };
  const ch = changes(st, now);
  if (!ch.length) return { state: "current", text: `Current · ${when(st.at)}`, reasons: [] };
  const reasons = ch.map((c) => `${c.label}: was ${show(c.was)}, now ${show(c.now)}`);
  return { state: "stale", text: `Out of date · ${when(st.at)}`, reasons };
}

// The badge itself. The first reason is shown in full, the rest on hover.
export function badge(st, now, esc) {
  const s = status(st, now);
  const more = s.reasons.length > 1 ? ` and ${s.reasons.length - 1} more` : "";
  const why = s.state === "stale" ? `<span class="why">${esc(s.reasons[0])}${more}</span>` : "";
  return `<span class="rbadge ${s.state}" title="${esc(s.reasons.join("\n"))}"><i></i>${esc(s.text)}</span>${why}`;
}
