// Rosbridge protocol fragments are JSON envelopes, not WebSocket frames.
// Older bundled roslib does not reassemble them. Topics here use compression=none.
export function createRosbridgeDecoder({maxBytes = 64 * 1024 * 1024, ttlMs = 30000} = {}) {
  const pending = new Map();
  return function decode(data, deliver) {
    try {
      const message = JSON.parse(typeof data === 'string' ? data : new TextDecoder().decode(data));
      const now = Date.now();
      for (const [id, entry] of pending) if (now - entry.time > ttlMs) pending.delete(id);
      if (message.op !== 'fragment') { deliver(message); return; }
      const {id, num, total} = message;
      if (typeof id !== 'string' || !Number.isInteger(total) || total < 1 || total > 4096 ||
          !Number.isInteger(num) || num < 0 || num >= total || typeof message.data !== 'string') {
        throw new Error('Invalid rosbridge fragment');
      }
      let entry = pending.get(id);
      if (!entry) {
        if (pending.size >= 16) throw new Error('Too many incomplete rosbridge messages');
        entry = {parts: new Array(total), count: 0, bytes: 0, time: now};
        pending.set(id, entry);
      }
      if (entry.parts.length !== total) { pending.delete(id); throw new Error('Fragment count changed'); }
      if (entry.parts[num] === undefined) {
        entry.bytes += message.data.length * 2;
        if (entry.bytes > maxBytes) { pending.delete(id); throw new Error('Rosbridge message too large'); }
        entry.parts[num] = message.data;
        entry.count++;
      }
      if (entry.count === total) {
        pending.delete(id);
        deliver(JSON.parse(entry.parts.join('')));
      }
    } catch (error) {
      console.error('ROSBridge message decoding failed:', error);
    }
  };
}
