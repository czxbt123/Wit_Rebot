export const $ = (id) => document.getElementById(id);

export function log(message, level = 'info') {
  const node = $('log');
  if (!node) return;
  node.textContent += `[${new Date().toLocaleTimeString()}] [${level}] ${message}\n`;
  node.scrollTop = node.scrollHeight;
}

let actionTimer = null;

export function showAction(message, type = 'info') {
  const node = $('actionStatus');
  if (!node) return;
  clearTimeout(actionTimer);
  node.className = `action-status ${type}`;
  node.textContent = message;
  if (type !== 'busy') {
    actionTimer = setTimeout(() => {
      node.classList.add('hidden');
      node.textContent = '';
    }, type === 'error' ? 6000 : 3500);
  }
}

export function toast(message, type = 'info') {
  const node = document.createElement('div');
  node.className = `toast ${type}`;
  node.textContent = message;
  $('toastHost').appendChild(node);
  setTimeout(() => node.remove(), 3200);
}

export function setBusy(button, busy, text = '处理中…') {
  if (!button) return;
  if (busy) {
    button.dataset.label = button.textContent;
    button.textContent = text; button.disabled = true;
  } else {
    button.textContent = button.dataset.label || button.textContent; button.disabled = false;
  }
}

export function value(value, digits = 4) {
  if (value === null || value === undefined || value === '') return '—';
  return Number.isFinite(Number(value)) ? Number(value).toFixed(digits) : '—';
}

export function askConfirm(title, message, danger = true) {
  return new Promise((resolve) => {
    const modal = $('confirmDialog');
    $('confirmTitle').textContent = title;
    $('confirmMessage').textContent = message;
    $('confirmAccept').className = danger ? 'danger' : 'accent';
    modal.hidden = false;
    const close = (answer) => {
      modal.hidden = true;
      $('confirmAccept').onclick = null; $('confirmCancel').onclick = null;
      resolve(answer);
    };
    $('confirmAccept').onclick = () => close(true);
    $('confirmCancel').onclick = () => close(false);
  });
}

export function downloadText(filename, text, type = 'text/plain;charset=utf-8') {
  const blob = new Blob([text], { type });
  const link = document.createElement('a');
  link.href = URL.createObjectURL(blob); link.download = filename; link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}

