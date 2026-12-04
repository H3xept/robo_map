const byId = (id) => document.getElementById(id);
const formatTime = new Intl.DateTimeFormat(undefined, {timeStyle: "medium"});
const pane = byId("robots");
const refreshButton = byId("refresh");
const feed = byId("feed");
const sampleTime = byId("sample-time");
const cards = new Map();
let timer;
let refreshing = false;

const types = {
  "gorino-sim": ["GoRino · MuJoCo", "SIM"],
  "cerberus-shoulder": ["Cerberus · shoulder robot", "HW"],
};

function setFeed(state, text) {
  feed.dataset.state = state;
  if (feed.textContent !== text) feed.textContent = text;
}

function factsFor(robot) {
  const sample = robot.observation;
  const facts = [["Target", robot.mode === "simulation" ? "Simulation" : "Hardware"]];
  if (!sample) return facts;
  if (robot.kind === "gorino-sim") {
    const feedback = sample.feedback?.connected;
    facts.push(
      ["Task preflight", sample.admission?.protocol_version != null ? "Ready" : "Unavailable"],
      ["Installed skills", String(sample.installed_skills.length)],
      ["Runnable skills", sample.runnable_skills.join(", ") || "None"],
      ["Control feedback", feedback === true ? "Connected" : feedback === false ? "Disconnected" : "Unavailable"],
    );
  } else if (robot.kind === "cerberus-shoulder") {
    const tracking = sample.dashboard_tracking;
    const enabled = tracking.enabled;
    facts.push(["Dashboard tracking", enabled === true ? "Enabled" : enabled === false ? "Disabled" : "Unknown"]);
    if (tracking.error) facts.push(["Tracking error", String(tracking.error)]);
  }
  return facts;
}

function renderRobot(robot) {
  let card = cards.get(robot.id);
  if (!card) {
    card = byId("robot-card").content.firstElementChild.cloneNode(true);
    card.dataset.robotId = robot.id;
    pane.append(card);
    cards.set(robot.id, card);
  }
  const [label, icon] = types[robot.kind] ?? [robot.kind, "RB"];
  card.querySelector(".robot-kind").textContent = label;
  card.querySelector(".robot-icon").textContent = icon;
  card.querySelector(".robot-id").textContent = robot.id;
  const status = card.querySelector(".robot-status");
  status.dataset.state = robot.status;
  status.textContent = robot.status === "observed" ? "Observed" : "Unavailable";
  const error = card.querySelector(".endpoint-error");
  error.hidden = robot.status === "observed";
  error.textContent = robot.error || "";
  card.querySelector(".facts").replaceChildren(...factsFor(robot).map(([label, value]) => {
    const row = document.createElement("div");
    const title = document.createElement("dt");
    const text = document.createElement("dd");
    title.textContent = label;
    text.textContent = value;
    row.append(title, text);
    return row;
  }));
  card.querySelector("pre").textContent = JSON.stringify(robot.observation ?? {error: robot.error}, null, 2);
}

function render(snapshot) {
  const responding = snapshot.robots.filter((robot) => robot.status === "observed").length;
  byId("responding").textContent = `${responding} / ${snapshot.robots.length}`;
  byId("unavailable").textContent = String(snapshot.robots.length - responding);
  const current = new Set();
  for (const robot of snapshot.robots) {
    renderRobot(robot);
    current.add(robot.id);
  }
  for (const [id, card] of cards) {
    if (!current.has(id)) {
      card.remove();
      cards.delete(id);
    }
  }
  byId("empty").hidden = snapshot.robots.length !== 0;
  sampleTime.dateTime = snapshot.sampled_at;
  sampleTime.textContent = `Last survey · ${formatTime.format(new Date(snapshot.sampled_at))}`;
  setFeed("live", "Auto-refresh on");
}

async function refresh() {
  clearTimeout(timer);
  if (refreshing || document.hidden) return;
  refreshing = true;
  refreshButton.disabled = true;
  try {
    const response = await fetch("/api/fleet", {cache: "no-store", signal: AbortSignal.timeout(12000)});
    if (!response.ok) throw new Error(`Fleet status returned HTTP ${response.status}`);
    render(await response.json());
  } catch {
    setFeed("stale", sampleTime.dateTime ? "Updates lost · stale" : "No fleet data");
  } finally {
    refreshing = false;
    refreshButton.disabled = false;
    if (!document.hidden) timer = setTimeout(refresh, 3000);
  }
}

refreshButton.addEventListener("click", refresh);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) clearTimeout(timer);
  else void refresh();
});
void refresh();
