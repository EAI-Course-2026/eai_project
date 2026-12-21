// 项目组逐局记录，单位为秒。Bare 每点一次，工具组按尝试顺序记录。
(() => {
  const positions = ['P01', 'P02', 'P03'];
  const labels = { success: '成功', limit: '命令耗尽', timeout: '超时' };
  const timeout = { seconds: 900, result: 'timeout' };
  const limit = seconds => ({ seconds, result: 'limit' });
  const success = (seconds, commands, grasp, note) => ({
    seconds, commands, grasp, note, result: 'success'
  });
  const groups = [
    { name: 'Bare', trials: [
      [{ ...timeout, note: '未开始运动' }],
      [{ ...timeout, note: '已运动，未夹住' }],
      [{ ...timeout, note: '已运动，未夹住' }]
    ] },
    { name: 'Minimal', trials: [
      [limit(714), limit(803), limit(756)],
      [limit(825), timeout, limit(725)],
      [limit(862), limit(731), limit(740)]
    ] },
    { name: 'RUA Full', trials: [
      [limit(716), limit(774), success(545, 41, 30, '退开重测后夹住')],
      [limit(718), success(231.74, 23, 15, '首抓，录像确认'), limit(733)],
      [success(803, 48, 36, '多轮调整'), limit(748), success(521, 38, 27, '一次重试')]
    ] }
  ];
  const all = groups.flatMap(g => g.trials.flat());
  const count = (rows, result = 'success') => rows.filter(r => r.result === result).length;
  const fraction = rows => count(rows) + '/' + rows.length;
  const rate = rows => 100 * count(rows) / rows.length;
  const mean = rows => rows.reduce((sum, r) => sum + r.seconds, 0) / rows.length;
  const average = rows => Math.round(mean(rows));
  const get = id => document.getElementById(id);
  const series = Object.entries(labels);
  const full = groups[2].trials.flat();
  get('rates').innerHTML = groups.map(({ name, trials }) => {
    const rows = trials.flat();
    return `<div class="rate"><b>${name}</b><span class="track"><i style="width:${rate(rows)}%"></i></span>
      <strong>${+rate(rows).toFixed(1)}%</strong><span>${fraction(rows)}</span></div>`;
  }).reverse().join('');
  get('gain').textContent = (rate(full) - rate(groups[1].trials.flat())).toFixed(1);
  get('matrix').innerHTML = groups.map(({name, trials}) =>
    `<tr><th scope="row">${name}</th>${trials.map(rows =>
      `<td class="${count(rows) ? 'hit' : ''}">${fraction(rows)}</td>`).join('')}<td><b>${fraction(trials.flat())}</b></td></tr>`
  ).join('');
  const buttons = [...document.querySelectorAll('#pick button')];
  function select(index) {
    buttons.forEach((button, i) => button.setAttribute('aria-pressed', index === i));
    get('points').dataset.point = positions[index];
    for (const row of get('matrix').rows) {
      [...row.cells].forEach((cell, i) => cell.classList.toggle('selected', i === index + 1));
    }
    get('point-note').textContent = positions[index] + '　' +
      groups.map(g => g.name + ' ' + fraction(g.trials[index])).join('，');
  }
  buttons.forEach((button, i) => button.onclick = () => select(i));
  select(0);

  get('endings').innerHTML = groups.map(({name, trials}) => {
    const rows = trials.flat();
    return `<div class="outcomes"><b>${name}</b><div class="stacked">${series.map(([key,label]) => {
      const n = count(rows,key);
      return n ? `<span class="${key}" style="flex:${n}" aria-label="${label} ${n} 局">${n}</span>` : '';
    }).join('')}</div><span>${average(rows)} 秒</span></div>`;
  }).join('');
  get('totals').textContent = all.length + ' 局中，' +
    series.map(([key,label]) => count(all,key) + ' 局' + label).join('，') +
    '。全部尝试平均用时 ' + average(all) + ' 秒。';
  const wins = groups[2].trials.flatMap((runs, i) =>
    runs.map((r, j) => ({...r, label: positions[i] + ' 第 ' + (j + 1) + ' 次'}))
  ).filter(r => r.result === 'success').sort((a,b) => a.seconds - b.seconds);
  get('success-time').textContent = average(wins);
  get('budget-table').innerHTML = [...groups.slice(1), {name: '合计', trials: all}].map(g => {
    const capped = g.trials.flat().filter(r => r.result === 'limit');
    return `<tr><th scope="row">${g.name}</th><td>${capped.length}</td><td>${average(capped)} 秒</td>
      <td>${(mean(capped)/50).toFixed(1)} 秒/条</td></tr>`;
  }).join('');
  get('phases').innerHTML = wins.map(({label, commands, grasp, seconds}) =>
    `<div class="phase"><b>${label}</b><div class="phase-track">
      <span style="width:${grasp*2}%">${grasp}</span><span style="width:${(commands-grasp)*2}%">${commands-grasp}</span>
      </div><span>${commands} 条</span><span>${Math.round(seconds)} 秒</span></div>`
  ).join('');
  get('phase-table').innerHTML = wins.map(({label, commands, seconds}) =>
    `<tr><th scope="row">${label}</th><td>${(seconds/commands).toFixed(1)}</td>
     <td>${(commands/wins[0].commands).toFixed(2)}×</td><td>${(seconds/wins[0].seconds).toFixed(2)}×</td></tr>`
  ).join('');
  const symbols = {success:'●', limit:'◆', timeout:'×'};
  get('duration').innerHTML = groups.map(({name,trials}) =>
    `<div class="time-group"><b>${name}</b>${trials.map((runs,i) =>
      `<div class="time-row"><span>${positions[i]}</span><div class="scale">${runs.map(({seconds,result},j) =>
        `<span class="attempt ${result}" style="width:${100*seconds/900}%" title="第 ${j+1} 次，${labels[result]}，${Math.round(seconds)} 秒"><small>${Math.round(seconds)}</small><i>${symbols[result]}</i></span>`
      ).join('')}</div></div>`).join('')}</div>`
  ).join('');
  get('records').innerHTML = groups.map(({name,trials}) => trials.map((runs,i) =>
    runs.map(({result,seconds,note},j) => `<tr><td>${name}</td><td>${positions[i]}</td><td>${j+1}</td>
      <td>${Math.round(seconds)}</td><td>${labels[result]}${note ? '，' + note : ''}</td></tr>`).join('')
  ).join('')).join('');
  const video = get('p02-video');
  const jump = get('replay');
  function unavailable() {
    video.hidden = jump.hidden = true;
    get('still').hidden = false;
  }
  video.onerror = unavailable;
  if (video.error) unavailable();
  jump.onclick = () => {
    video.currentTime = 28;
    video.play().catch(() => { if (video.error) unavailable(); });
  };
})();
