import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const source = await readFile(new URL('../src/ui/SdkUI.js', import.meta.url), 'utf8');
const module = await import(`data:text/javascript;base64,${Buffer.from(
    source.replace(/^import .*;?\r?\n/gm, ''),
).toString('base64')}`);

test('firmware report aligns Chinese labels and never presents zero placeholders', () => {
    const report = module.renderFirmwareReport({
        sdk_version: '4.6.0',
        motors: Array.from({ length: 7 }, (_, index) => ({
            motor_id: index + 1,
            version: index === 6 ? '0.0.0' : '4.14.1',
        })),
    });
    const rows = report.split('\n').filter(line => /^J\d/.test(line));
    assert.equal(rows.length, 7);
    assert.equal(rows.at(-1).includes('J7 夹爪'), true);
    assert.equal(rows.at(-1).endsWith('未读取'), true);
    const versionColumns = new Set(rows.map((line) => {
        const marker = line.includes('v4.14.1') ? 'v4.14.1' : '未读取';
        return module.displayWidth(line.slice(0, line.indexOf(marker)));
    }));
    assert.deepEqual([...versionColumns], [26]);
});
