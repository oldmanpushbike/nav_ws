/* 验证实时点云的累积逻辑：帧数增加、超限丢最早的。 */
const state = { accumulatedScan: [], lastScan: null, maxAccumulated: 1000, mapToOdom: null };
const pushed = [];
function renderScan(framePoints) {
  state.lastScan = framePoints;
  const { positions, count } = framePoints;
  const acc = state.accumulatedScan;
  acc.push(new Float32Array(positions));
  let total = 0;
  for (const chunk of acc) total += chunk.length / 3;
  while (total > state.maxAccumulated && acc.length > 1) {
    total -= acc[0].length / 3;
    acc.shift();
  }
  const merged = new Float32Array(total * 3);
  let offset = 0;
  for (const chunk of acc) { merged.set(chunk, offset); offset += chunk.length; }
  pushed.push(total);
  return total;
}

let pass = 0, fail = 0;
const check = (n, ok, d = "") => { ok ? pass++ : fail++; console.log(`  ${ok ? "✔" : "✘"} ${n}${d ? "  " + d : ""}`); };

const makeFrame = (n) => ({ positions: new Float32Array(n * 3), count: n });

console.log("实时点云累积");
check("首帧", renderScan(makeFrame(300)) === 300);
check("第二帧累加", renderScan(makeFrame(300)) === 600, `total=${pushed.at(-1)}`);
check("第三帧累加", renderScan(makeFrame(300)) === 900, `total=${pushed.at(-1)}`);
const t4 = renderScan(makeFrame(300));
check("超过上限后丢最早的", t4 <= 1000 && t4 >= 900, `total=${t4}`);
check("缓冲有界", state.accumulatedScan.length <= 4, `chunks=${state.accumulatedScan.length}`);

// 积累很多帧后仍然有界
for (let i = 0; i < 50; i++) renderScan(makeFrame(200));
check("50 帧后仍在上限内", pushed.at(-1) <= 1000, `total=${pushed.at(-1)}`);

console.log(`\n通过 ${pass}/${pass + fail}`);
process.exit(fail ? 1 : 0);
