// Read-only SCAN render helpers. No display toggle issues a navigation command.
export function canShowScanGrid(state) {
  const nav = state.runtimeSession?.navigation;
  return Boolean(state.scene === 'nav' && state.view === 'grid' && state.prepared &&
    state.localized && !state.backendUnknown && !state.shuttingDown && !state.shutdownFailed &&
    nav?.controller_mode === 'unified_scan' && nav.process_running && nav.run_id);
}

export function trackingLookahead(snapshot) {
  const controller = snapshot?.controller;
  const target = controller?.lookahead;
  const local = snapshot?.local_trajectory;
  if (!local?.fresh || !controller?.fresh || controller.age > 1 ||
      !['track', 'rotate'].includes(controller.mode) || target?.frame_id !== 'map' ||
      target.traj_id !== local.id || ![target.x, target.y, target.z].every(Number.isFinite)) return null;
  return target;
}

export function scanGridPositions(layer) {
  const positions = new Float32Array((layer.points || []).flat());
  if (!layer.pose) return positions; // SCAN occupancy topics are already in map.
  const { x, y, z, roll, pitch, yaw } = layer.pose;
  const cr = Math.cos(roll), sr = Math.sin(roll), cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  for (let i = 0; i < positions.length; i += 3) {
    const px = positions[i], py = positions[i + 1], pz = positions[i + 2];
    const ry = cr * py - sr * pz, rz = sr * py + cr * pz;
    const tx = cp * px + sp * rz;
    positions[i] = x + cy * tx - sy * ry;
    positions[i + 1] = y + sy * tx + cy * ry;
    positions[i + 2] = z - sp * px + cp * rz;
  }
  return positions;
}
