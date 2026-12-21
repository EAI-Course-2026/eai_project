'use strict';
document.querySelectorAll('.task-prompt').forEach((panel) => {
  const button = panel.querySelector('button');
  const source = panel.querySelector('pre');
  let reset;
  button.onclick = async () => {
    clearTimeout(reset);
    try {
      await navigator.clipboard.writeText(source.textContent);
      button.textContent = '已复制';
    } catch {
      const range = document.createRange();
      range.selectNodeContents(source);
      const selection = window.getSelection();
      selection.removeAllRanges();
      selection.addRange(range);
      button.textContent = '已选中，请复制';
    }
    reset = setTimeout(() => { button.textContent = '复制原文'; }, 3000);
  };
});
