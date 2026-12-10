import { Terminal } from '@xterm/xterm';
import { FitAddon } from '@xterm/addon-fit';
import '@xterm/xterm/css/xterm.css';


export class TerminalUI {
    constructor(panelManager, connection = null) {
        this.panelManager = panelManager;
        this.connection = connection;
        this.panel = document.getElementById('floating-terminal-panel');
        this.toggle = document.getElementById('toggle-terminal');
        this.container = document.getElementById('terminal-container');
        this.status = document.getElementById('terminal-status');
        this.workspace = document.getElementById('workspace-grid');
        this.centerDockButton = document.getElementById('terminal-dock-center');
        this.fullDockButton = document.getElementById('terminal-dock-full');
        this.undockButton = document.getElementById('terminal-undock');
        this.demoSelect = document.getElementById('terminal-demo-command');
        this.insertCommandButton = document.getElementById('terminal-insert-command');
        this.socket = null;
        this.terminal = null;
        this.fitAddon = null;
        this.resizeObserver = null;
        this.boundRosSessionId = null;

        this.toggle?.addEventListener('click', () => this.togglePanel());
        this.panel?.querySelector('.panel-close-btn')?.addEventListener('click', event => {
            event.stopPropagation();
            this.close();
        });
        this.centerDockButton?.addEventListener('click', event => {
            event.stopPropagation();
            this.dockBottom('center');
        });
        this.fullDockButton?.addEventListener('click', event => {
            event.stopPropagation();
            this.dockBottom('full');
        });
        this.undockButton?.addEventListener('click', event => {
            event.stopPropagation();
            this.panelManager.undockPanel('floating-terminal-panel');
            this.updateLayoutButtons();
            requestAnimationFrame(() => this.fit());
        });
        this.demoSelect?.addEventListener('change', () => {
            if (this.insertCommandButton) this.insertCommandButton.disabled = !this.demoSelect.value;
        });
        this.insertCommandButton?.addEventListener('click', () => this.insertDemoCommand());
        this.panel?.addEventListener('paneldockchange', () => {
            this.updateLayoutButtons();
            requestAnimationFrame(() => this.fit());
        });
        this.updateLayoutButtons();
        this.loadDemoCatalog();
        window.addEventListener('beforeunload', () => this.disconnect());
    }

    async loadDemoCatalog() {
        if (!this.demoSelect) return;
        try {
            const response = await fetch('/api/sdk/demos');
            const payload = await response.json();
            if (!response.ok) throw new Error(payload.detail || `HTTP ${response.status}`);
            for (const demo of payload.demos || []) {
                const option = document.createElement('option');
                option.value = demo.command;
                option.textContent = `${demo.motion ? '⚠ ' : ''}${demo.name_zh}`;
                this.demoSelect.append(option);
            }
        } catch (error) {
            this.setStatus(`Demo 清单加载失败：${error.message}`);
        }
    }

    insertDemoCommand() {
        const command = this.demoSelect?.value;
        if (!command || this.socket?.readyState !== WebSocket.OPEN) return;
        // Deliberately omit the newline: the operator reviews the command and
        // presses Enter. Motion CLIs still require their own confirmation.
        this.socket.send(JSON.stringify({ type: 'input', data: command }));
        this.terminal?.focus();
    }

    isBottomDocked() {
        return this.panel?.parentElement?.dataset.panelDock === 'bottom';
    }

    dockBottom(mode) {
        if (!['center', 'full'].includes(mode)) return;
        if (this.workspace) this.workspace.dataset.bottomDockMode = mode;
        this.panelManager.dockPanel('floating-terminal-panel', 'bottom');
        this.updateLayoutButtons();
        requestAnimationFrame(() => this.fit());
    }

    updateLayoutButtons() {
        const docked = this.isBottomDocked();
        const mode = this.workspace?.dataset.bottomDockMode || 'full';
        this.centerDockButton?.setAttribute('aria-pressed', String(docked && mode === 'center'));
        this.fullDockButton?.setAttribute('aria-pressed', String(docked && mode === 'full'));
        this.undockButton?.setAttribute('aria-pressed', String(!docked));
    }

    togglePanel() {
        if (this.panelManager.isPanelVisible('floating-terminal-panel')) {
            this.close();
            return;
        }
        this.panelManager.showPanel('floating-terminal-panel', 'flex', {
            anchorEl: this.toggle,
            align: 'right',
        });
        this.toggle?.classList.add('active');
        this.toggle?.setAttribute('aria-expanded', 'true');
        this.open();
    }

    open() {
        if (this.socket || !this.container) return;
        this.terminal = new Terminal({
            cursorBlink: true,
            convertEol: false,
            fontFamily: "'JetBrains Mono', 'Cascadia Code', 'Noto Sans Mono', monospace",
            fontSize: 14,
            scrollback: 5000,
            theme: {
                background: '#101820',
                foreground: '#e7edf4',
                cursor: '#55a3ff',
                selectionBackground: '#285b8f',
            },
        });
        this.fitAddon = new FitAddon();
        this.terminal.loadAddon(this.fitAddon);
        this.terminal.open(this.container);
        this.terminal.onData(data => {
            if (this.socket?.readyState === WebSocket.OPEN) {
                this.socket.send(JSON.stringify({ type: 'input', data }));
            }
        });
        this.terminal.onResize(({ cols, rows }) => this.sendResize(cols, rows));
        this.resizeObserver = new ResizeObserver(() => this.fit());
        this.resizeObserver.observe(this.container);

        const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
        const session = this.connection?.rosSessionId;
        this.boundRosSessionId = session || null;
        const query = session ? `?ros_session_id=${encodeURIComponent(session)}` : '';
        const socket = new WebSocket(`${protocol}//${location.host}/ws/terminal${query}`);
        this.socket = socket;
        this.setStatus('正在启动 Bash…');
        socket.addEventListener('open', () => {
            if (this.socket === socket) this.fit();
        });
        socket.addEventListener('message', event => {
            if (this.socket === socket) this.handleMessage(event);
        });
        socket.addEventListener('error', () => {
            if (this.socket === socket) this.setStatus('终端连接失败');
        });
        socket.addEventListener('close', () => {
            if (this.socket !== socket) return;
            this.setStatus('终端会话已关闭');
            this.socket = null;
        });
        requestAnimationFrame(() => {
            this.fit();
            this.terminal?.focus();
        });
    }

    handleMessage(event) {
        let message;
        try {
            message = JSON.parse(event.data);
        } catch {
            return;
        }
        if (message.type === 'output') {
            this.terminal?.write(message.data || '');
        } else if (message.type === 'ready') {
            const control = message.ros_control ? ' · ROS 命令已授权' : '';
            this.setStatus(`Bash · ${message.cwd}${control}`);
            this.fit();
            this.terminal?.focus();
        } else if (message.type === 'exit') {
            this.setStatus('Shell 已退出');
        }
    }

    fit() {
        if (!this.fitAddon || !this.terminal || !this.panelManager.isPanelVisible('floating-terminal-panel')) return;
        try {
            this.fitAddon.fit();
            this.sendResize(this.terminal.cols, this.terminal.rows);
        } catch {
            // A panel can be between layout states while it is being docked.
        }
    }

    sendResize(cols, rows) {
        if (this.socket?.readyState === WebSocket.OPEN) {
            this.socket.send(JSON.stringify({ type: 'resize', cols, rows }));
        }
    }

    setStatus(text) {
        if (this.status) {
            this.status.textContent = text;
            this.status.title = text;
        }
    }

    syncRosSession() {
        const session = this.connection?.rosSessionId || null;
        if (!this.socket || session === this.boundRosSessionId) return;
        // PTY environment variables cannot be changed safely after Bash has
        // started. Recreate an open terminal when ROS ownership changes so
        // Demo commands receive the current browser session lease.
        this.disconnect();
        this.open();
    }

    disconnect() {
        const socket = this.socket;
        this.socket = null;
        if (socket && socket.readyState < WebSocket.CLOSING) socket.close(1000, 'terminal closed');
        this.resizeObserver?.disconnect();
        this.resizeObserver = null;
        this.terminal?.dispose();
        this.terminal = null;
        this.fitAddon = null;
        this.boundRosSessionId = null;
    }

    close() {
        this.disconnect();
        this.panelManager.hidePanel('floating-terminal-panel');
        this.toggle?.classList.remove('active');
        this.toggle?.setAttribute('aria-expanded', 'false');
    }
}
