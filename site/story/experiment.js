// DeepSeek-V4.1-Flash 绿块入盒受控真机对照（同一 B 臂、900 s 硬时限）
(() => {
  const positions = [
    {
      id: 'P01',
      img: 'pos-p01.jpg',
      desc: '常规斜摆（距胶带适中）',
      alt: 'P01 起点顶视图：绿色长方体斜摆在黑色胶带卷右上方'
    },
    {
      id: 'P02',
      img: 'pos-p02.jpg',
      desc: '旋转 90° 摆位（考验朝向重测）',
      alt: 'P02 起点顶视图：绿色长方体旋转约 90° 摆放'
    },
    {
      id: 'P03',
      img: 'pos-p03.jpg',
      desc: '近基座且紧邻黑胶带干扰物',
      alt: 'P03 起点顶视图：绿色长方体紧邻黑色胶带卷下方摆放'
    }
  ];

  const formalGroups = [
    {
      name: 'Bare Raw I/O',
      passed: 0,
      total: 3,
      cells: ['0/3', '—', '—'],
      note: '仅开放原始图像与单关节百分比/点动（1×900 s + 2×300 s，全部失败）'
    },
    {
      name: 'RUA Full',
      passed: 2,
      total: 3,
      cells: ['1/1', '0/1', '1/1'],
      note: '正式三点位套件：P01 干净成功、P03 次优成功、P02 超时'
    }
  ];

  const records = [
    {
      group: 'Bare Raw I/O',
      pos: 'P01 (900 s)',
      seconds: 900.7,
      model_s: 615.3,
      motion_s: 238.4,
      commands: 177,
      tokens: '8.55M',
      result: 'timeout',
      note: '15 分钟零接触，末段臂扭至盒侧超时'
    },
    {
      group: 'Bare Raw I/O',
      pos: 'P01 (300 s #1)',
      seconds: 291.3,
      model_s: 223.4,
      motion_s: 30.2,
      commands: 206,
      tokens: '1.14M',
      result: 'fail',
      note: '2 次空夹未抓起，人工判失败'
    },
    {
      group: 'Bare Raw I/O',
      pos: 'P01 (300 s #2)',
      seconds: 300.7,
      model_s: 197.3,
      motion_s: 77.9,
      commands: 71,
      tokens: '0.86M',
      result: 'timeout',
      note: '300 s 超时，绿块未动'
    },
    {
      group: 'RUA Full',
      pos: 'P01',
      seconds: 501.5,
      model_s: 356.4,
      motion_s: 134.5,
      commands: 85,
      tokens: '5.21M',
      result: 'clean',
      note: '1 次闭爪稳夹，高位入盒撤离零碰移'
    },
    {
      group: 'RUA Full',
      pos: 'P02',
      seconds: 900.2,
      model_s: 590.4,
      motion_s: 287.0,
      commands: 167,
      tokens: '13.16M',
      result: 'timeout',
      note: '90° 碰转清遮挡；低位残差 14.4 mm 触发 3 mm XY 门禁拦截后超时'
    },
    {
      group: 'RUA Full',
      pos: 'P03',
      seconds: 632.8,
      model_s: 405.7,
      motion_s: 214.4,
      commands: 131,
      tokens: '7.73M',
      result: 'suboptimal',
      note: '碰转 72° 后重测 1 次闭爪入盒；释后低撤勾盒拖行 51.8 s'
    }
  ];

  const timingRows = [
    { label: 'RUA Full · P01（干净）', total: 501.5, model: 356.4, motion: 134.5 },
    { label: 'RUA Full · P03（次优）', total: 632.8, model: 405.7, motion: 214.4 },
    { label: 'RUA Full · 90° 自恢复', total: 882.3, model: 561.3, motion: 308.2 },
    { label: 'RUA Full · P02（超时）', total: 900.2, model: 590.4, motion: 287.0 },
    { label: 'Bare Raw I/O（900 s）', total: 900.7, model: 615.3, motion: 238.4 }
  ];

  const labels = {
    clean: '干净成功',
    suboptimal: '次优成功',
    fail: '失败',
    timeout: '超时'
  };
  const tagClass = {
    clean: 'tag-clean',
    suboptimal: 'tag-sub',
    fail: 'tag-fail',
    timeout: 'tag-fail'
  };

  const get = (id) => document.getElementById(id);

  const overviewBars = [
    { name: 'GPT Astra · RUA', passed: 4, total: 4, frac: '4/4*' },
    { name: 'DeepSeek · RUA', passed: 2, total: 3, frac: '2/3' },
    { name: 'DeepSeek · Bare', passed: 0, total: 3, frac: '0/3' }
  ];

  // 00 Overview bar chart
  const ratesEl = get('rates');
  if (ratesEl) {
    ratesEl.innerHTML = overviewBars
      .map((g) => {
        const pct = (100 * g.passed) / g.total;
        return `<div class="rate"><b>${g.name}</b><span class="track"><i style="width:${pct}%"></i></span>
          <strong>${+pct.toFixed(1)}%</strong><span>${g.frac}</span></div>`;
      })
      .join('');
  }

  // 05 Interactive 3-position matrix + real initial snapshots
  const matrixEl = get('matrix');
  if (matrixEl) {
    matrixEl.innerHTML = formalGroups
      .map(
        (g) =>
          `<tr><th scope="row">${g.name}</th>${g.cells
            .map((c) => `<td class="${c.startsWith('1/') ? 'hit' : ''}">${c}</td>`)
            .join('')}<td><b>${g.passed}/${g.total}</b></td></tr>`
      )
      .join('');
  }

  const pickButtons = [...document.querySelectorAll('#pick button')];
  const pointImg = get('point-img');
  const pointNote = get('point-note');
  const posSummaries = [
    'P01（常规斜摆）：RUA Full 501.5 s 单闭干净入盒；Bare Raw I/O 三局全败（0/3）。',
    'P02（旋转 90°）：RUA Full 碰转后触发静态 3 mm XY 门禁拦截，900.2 s 超时。',
    'P03（紧邻黑胶带）：RUA Full 碰转 72° 后重测单闭入盒（632.8 s），但释后低撤拖盒 51.8 s。'
  ];

  function selectPosition(index) {
    const pos = positions[index];
    pickButtons.forEach((btn, i) => btn.setAttribute('aria-pressed', String(i === index)));
    if (pointImg) {
      pointImg.src = pos.img;
      pointImg.alt = pos.alt;
    }
    if (matrixEl) {
      for (const row of matrixEl.rows) {
        [...row.cells].forEach((cell, i) => cell.classList.toggle('selected', i === index + 1));
      }
    }
    if (pointNote) pointNote.textContent = posSummaries[index];
  }
  pickButtons.forEach((btn, i) => {
    btn.onclick = () => selectPosition(i);
  });
  if (pickButtons.length) selectPosition(0);

  // 05 Full trial table
  const recordsEl = get('records');
  if (recordsEl) {
    recordsEl.innerHTML = records
      .map(
        (r) =>
          `<tr class="${r.result === 'clean' ? 'hit' : ''}">
            <td>${r.group}</td>
            <td>${r.pos}</td>
            <td><span class="${tagClass[r.result]}">${labels[r.result]}</span></td>
            <td>${r.seconds.toFixed(1)} s<small>${r.model_s.toFixed(0)} / ${r.motion_s.toFixed(0)} s</small></td>
            <td>${r.commands} / ${r.tokens}</td>
            <td>${r.note}</td>
          </tr>`
      )
      .join('');
  }

  // 06 Wall-clock breakdown bars
  const timingEl = get('timing-bars');
  if (timingEl) {
    timingEl.innerHTML = timingRows
      .map((row) => {
        const mPct = (100 * row.model) / row.total;
        const aPct = (100 * row.motion) / row.total;
        const oPct = Math.max(0, 100 - mPct - aPct);
        return `<div class="timing-row">
          <b>${row.label}</b>
          <div class="timing-track">
            <span class="t-model" style="width:${mPct.toFixed(1)}%">${Math.round(row.model)}s (${Math.round(mPct)}%)</span>
            <span class="t-motion" style="width:${aPct.toFixed(1)}%">${Math.round(row.motion)}s</span>
            <span class="t-other" style="width:${oPct.toFixed(1)}%"></span>
          </div>
          <span>${row.total.toFixed(1)} s</span>
        </div>`;
      })
      .join('');
  }
})();
