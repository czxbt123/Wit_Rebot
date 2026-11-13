export async function api(path, options = {}) {
  const response = await fetch(path, {
    headers: { 'Content-Type': 'application/json', ...(options.headers || {}) },
    ...options,
  });
  const data = await response.json().catch(() => ({}));
  if (!response.ok) {
    const detail = data.detail;
    let message = `HTTP ${response.status}`;
    if (typeof detail === 'string') message = detail;
    else if (Array.isArray(detail)) {
      message = detail.map((item) => {
        const field = Array.isArray(item?.loc) ? item.loc.filter((part) => part !== 'body').join('.') : '';
        return `${field ? `${field}：` : ''}${item?.msg || JSON.stringify(item)}`;
      }).join('；');
    } else if (detail && typeof detail === 'object') message = detail.message || JSON.stringify(detail);
    throw new Error(message);
  }
  return data;
}

export const postJson = (path, body = {}) => api(path, {
  method: 'POST', body: JSON.stringify(body),
});

