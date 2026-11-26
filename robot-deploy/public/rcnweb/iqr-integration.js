(() => {
  const style = document.createElement('style');
  style.textContent = `
    .iqr-open { position: fixed; right: 22px; bottom: 96px; z-index: 1000;
      border: 0; border-radius: 6px; padding: 11px 18px; color: white;
      background: #3264bb; font-size: 14px; cursor: pointer; }
    .iqr-dialog { position: fixed; inset: 0; z-index: 10001; background: #10141e;
      display: flex; flex-direction: column; }
    .iqr-dialog[hidden], .iqr-open[hidden] { display: none; }
    .iqr-header { height: 48px; flex: none; display: flex; align-items: center;
      justify-content: space-between; padding: 0 16px; color: white; background: #202838; }
    .iqr-header button { color: white; background: #34445b; border: 0;
      border-radius: 4px; padding: 7px 14px; cursor: pointer; }
    .iqr-dialog iframe { width: 100%; flex: 1; min-height: 0; border: 0; background: white; }
  `;
  document.head.appendChild(style);
  const button = document.createElement('button');
  button.className = 'iqr-open';
  button.textContent = '往返换道任务';
  button.hidden = true;
  const dialog = document.createElement('div');
  dialog.className = 'iqr-dialog';
  dialog.hidden = true;
  dialog.innerHTML = '<div class="iqr-header"><strong>往返换道任务</strong><button type="button">返回导航</button></div><iframe title="往返换道任务"></iframe>';
  document.body.append(button, dialog);
  const frame = dialog.querySelector('iframe');
  button.onclick = () => { frame.src = '/iqr/console'; dialog.hidden = false; };
  dialog.querySelector('button').onclick = () => { dialog.hidden = true; frame.src = 'about:blank'; };
  const update = () => { button.hidden = !location.hash.startsWith('#/slam-navigation'); };
  window.addEventListener('hashchange', update);
  update();
  document.addEventListener('click', async event => {
    const target = event.target.closest('button');
    if (!target || !target.textContent.includes('紧急停止')) return;
    event.preventDefault();
    event.stopImmediatePropagation();
    try {
      const response = await fetch('/api/iqr/stop', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: '{}'});
      const result = await response.json();
      if (!response.ok || !result.ok) throw new Error(result.why || '停止请求失败');
      alert('已发送停止指令');
    } catch (error) { alert('停止指令发送失败：' + error.message); }
  }, true);
})();
