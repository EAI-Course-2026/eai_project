// DeepSeek-V4.1-Flash exact measured token breakdown (0 missing-usage steps).
// Official pricing per million tokens (USD, 2026-12-21): hit $0.003, miss $0.15, output $0.60 (off-peak); 2x peak.
(() => {
  const root = document.getElementById('costs');
  if (!root) return;
  const prices = { hit: 0.003, miss: 0.15, output: 0.60 };
  const form = root.querySelector('form');
  const hitSlider = form.elements.namedItem('cache');
  const peakCheck = form.elements.namedItem('peak');
  const rows = [...root.querySelectorAll('tr[data-hit]')];

  let useMeasured = true;
  const measuredTotals = rows.reduce(
    (acc, r) => ({
      hit: acc.hit + Number(r.dataset.hit),
      miss: acc.miss + Number(r.dataset.miss),
      out: acc.out + Number(r.dataset.out)
    }),
    { hit: 0, miss: 0, out: 0 }
  );
  const baseHitRate = measuredTotals.hit / (measuredTotals.hit + measuredTotals.miss);

  function fmtUsd(v) {
    return '$' + v.toFixed(4);
  }

  function update() {
    const mult = peakCheck.checked ? 2 : 1;
    const overrideHit = hitSlider.valueAsNumber / 100;
    const successCosts = [];

    rows.forEach((row) => {
      const mHit = Number(row.dataset.hit);
      const mMiss = Number(row.dataset.miss);
      const out = Number(row.dataset.out);
      const totalIn = mHit + mMiss;
      const hitTokens = useMeasured ? mHit : totalIn * overrideHit;
      const missTokens = useMeasured ? mMiss : totalIn * (1 - overrideHit);
      const cost =
        mult * ((hitTokens * prices.hit + missTokens * prices.miss + out * prices.output) / 1e6);
      row.querySelector('.charge').textContent = fmtUsd(cost);
      if (row.dataset.formalSuccess === 'true') successCosts.push(cost);
    });

    const hitText = useMeasured
      ? (100 * baseHitRate).toFixed(2) + '%（逐局实测）'
      : hitSlider.value + '%（假设统一）';
    root.querySelector('#hit-share').textContent = hitText;
    root.querySelector('#unit-period').textContent = peakCheck.checked ? '高峰' : '非高峰';
    const avg = successCosts.reduce((s, x) => s + x, 0) / Math.max(1, successCosts.length);
    root.querySelector('#cost-average').textContent = fmtUsd(avg);
  }

  function reset() {
    useMeasured = true;
    hitSlider.value = (100 * baseHitRate).toFixed(2);
    peakCheck.checked = false;
    update();
  }

  hitSlider.addEventListener('input', () => {
    useMeasured = false;
    update();
  });
  peakCheck.addEventListener('change', update);
  form.querySelector('button').onclick = reset;
  reset();
})();
