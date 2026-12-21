// USD per million tokens. Base mix: arm-acceptance-20261220-184639.
(() => {
  const root = document.getElementById('costs');
  const mix = { hit: 100864, miss: 13206, output: 3267 };
  const total = mix.hit + mix.miss + mix.output;
  const prices = { hit: 0.003, miss: 0.15, output: 0.60 };
  const form = root.querySelector('form');
  const hit = form.elements.namedItem('cache');
  const output = form.elements.namedItem('generated');
  const peak = form.elements.namedItem('peak');
  const rows = [...root.querySelectorAll('[data-billable]')];
  const baseHit = mix.hit / (mix.hit + mix.miss);
  const baseOutput = mix.output / total;
  // Round only the slider display, keeping the original receipt proportions.
  function share(control, base) {
    return control.valueAsNumber === Number((100 * base).toFixed(2))
      ? base : control.valueAsNumber / 100;
  }
  function update() {
    const cached = share(hit, baseHit);
    const generated = share(output, baseOutput);
    const multiplier = peak.checked ? 2 : 1;
    const inputPrice = cached * prices.hit + (1 - cached) * prices.miss;
    const perMillion = multiplier * ((1 - generated) * inputPrice + generated * prices.output);
    const dollars = n => '$' + (n * perMillion / 1e6).toFixed(4);
    const values = rows.map(row => Number(row.dataset.billable));
    rows.forEach((row, i) => {
      row.querySelector('.charge').textContent = dollars(values[i]);
    });
    root.querySelector('#hit-share').textContent = hit.value + '%';
    root.querySelector('#out-share').textContent = output.value + '%';
    root.querySelector('#unit-cost').textContent = '$' + perMillion.toFixed(4);
    root.querySelector('#unit-period').textContent = peak.checked ? '高峰' : '非高峰';
    root.querySelector('#cost-average').textContent =
      dollars(values.reduce((sum, n) => sum + n, 0) / values.length);
  }
  function reset() {
    hit.value = (100 * baseHit).toFixed(2);
    output.value = (100 * baseOutput).toFixed(2);
    peak.checked = false;
    update();
  }
  form.addEventListener('input', update);
  form.querySelector('button').onclick = reset;
  reset();
})();
