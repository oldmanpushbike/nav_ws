/* Runtime recovery is read-only: this reducer never sends robot commands. */
export function reconcileSession(previous, snapshot) {
  const session = snapshot.session;
  if (!session || session.schema_version !== 1) return { supported: false };
  const changedServer = previous.serverId !== session.server_id;
  if (!changedServer && session.snapshot_sequence <= (previous.sequence || 0)) return null;
  const nav = session.navigation || {};
  const loc = session.localization || {};
  const shutdown = session.shutdown || { state: 'idle' };
  const activeNav = Boolean(nav.started && nav.process_running);
  const activeLoc = Boolean(loc.started && loc.process_running);
  const ending = shutdown.state === 'stopping';
  const failed = shutdown.state === 'failed';
  const execution = nav.execution_state || 'unknown';
  const goalKey = `${session.server_id}:${nav.run_id || ''}:${nav.goal_revision || 0}`;
  return {
    supported: true, serverId: session.server_id, sequence: session.snapshot_sequence,
    project: session.project || null, session,
    localized: activeLoc && loc.state === 'ready' && Boolean(snapshot.localization?.accepted),
    locStarted: activeLoc || Boolean(loc.started) || session.transition === 'localize',
    prepared: activeNav,
    running: activeNav && ['moving', 'requested', 'waiting_segment', 'unknown'].includes(execution),
    phase: execution === 'finished' ? 'arrived' : 'idle',
    pathReady: activeNav && Boolean(nav.readiness?.ready) && execution !== 'unknown' && !ending && !failed,
    ending, failed, shutdown,
    hasServices: Boolean((session.resources_remaining || []).length || loc.started || nav.started),
    goalKey, restoreGoal: changedServer || previous.goalKey !== goalKey,
    goal: nav.goal || null,
  };
}
