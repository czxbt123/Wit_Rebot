/**
 * PanelManager - Panel drag and resize management module
 * Responsible for drag, resize, and Z-index management of all floating panels
 */

export class PanelManager {
    constructor() {
        this.panels = new Map();
        this.modelGraphView = null;
    }

    setModelGraphView(modelGraphView) {
        this.modelGraphView = modelGraphView;
    }

    /**
     * Register panel
     */
    registerPanel(panelId, headerSelector = '.floating-panel-header', dockable = false) {
        if (this.panels.has(panelId)) {
            return;
        }

        const panel = document.getElementById(panelId);
        const header = panel?.querySelector(headerSelector);

        if (!panel || !header) {
            return;
        }

        if (dockable || !this.isDocked(panel)) this.setupPanelDragAndResize(panel, header, dockable);
        this.panels.set(panelId, { panel, header });
    }

    getPanelRecord(panelId) {
        return this.panels.get(panelId);
    }

    isPanelVisible(panelId) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        if (!panel) return false;
        return !panel.classList.contains('hidden') &&
            panel.style.display !== 'none' &&
            getComputedStyle(panel).display !== 'none';
    }

    lockPanelToViewportPosition(panel) {
        const rect = panel.getBoundingClientRect();
        panel.style.left = `${rect.left}px`;
        panel.style.top = `${rect.top}px`;
        panel.style.right = 'auto';
        panel.style.bottom = 'auto';
        panel.style.transform = 'translate(0px, 0px)';
    }

    isDocked(panel) {
        return panel.parentElement?.matches('#workspace-grid, [data-panel-dock]');
    }

    keepPanelInWorkspace(panel) {
        if (this.isDocked(panel)) return;
        if (!panel.classList.contains('floating-panel') || getComputedStyle(panel).display === 'none') return;
        const topBar = document.getElementById('top-control-bar');
        const margin = 8;
        const top = (topBar?.getBoundingClientRect().bottom ?? 0) + margin;
        const rect = panel.getBoundingClientRect();
        const left = Math.max(margin, Math.min(rect.left, window.innerWidth - rect.width - margin));
        const y = Math.max(top, Math.min(rect.top, window.innerHeight - rect.height - margin));
        if (Math.abs(left - rect.left) < 1 && Math.abs(y - rect.top) < 1) return;
        this.lockPanelToViewportPosition(panel);
        panel.style.left = `${left}px`;
        panel.style.top = `${y}px`;
    }

    bringToFront(panel) {
        if (this.isDocked(panel)) return;
        const panels = document.querySelectorAll('.floating-panel, #code-editor-panel');
        const top = Math.max(50, ...Array.from(panels, other =>
            other === panel ? 50 : Number.parseInt(getComputedStyle(other).zIndex, 10) || 50));
        panel.style.zIndex = top + 1;
    }

    savePanelGeometry(panelId) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        if (!panel || this.isDocked(panel) || getComputedStyle(panel).display === 'none') return;

        const rect = panel.getBoundingClientRect();
        const geometry = {
            left: rect.left,
            top: rect.top,
            width: rect.width,
            height: rect.height
        };
        panel.dataset.lastGeometry = JSON.stringify(geometry);
    }

    restorePanelGeometry(panelId) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        if (!panel?.dataset.lastGeometry) return;

        try {
            const geometry = JSON.parse(panel.dataset.lastGeometry);
            panel.style.left = `${geometry.left}px`;
            panel.style.top = `${geometry.top}px`;
            panel.style.right = 'auto';
            panel.style.bottom = 'auto';
            panel.style.width = `${geometry.width}px`;
            panel.style.height = `${geometry.height}px`;
            panel.style.transform = 'translate(0px, 0px)';
        } catch (error) {
            console.warn('[PanelManager] Failed to restore panel geometry:', error);
        }
    }

    dockPanel(panelId, dockName) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        const dock = document.querySelector(`[data-panel-dock="${dockName}"]`);
        if (!panel || !dock) return false;
        if (panel.parentElement === dock) return true;

        this.savePanelGeometry(panelId);
        dock.append(panel);
        panel.style.removeProperty('--dock-panel-basis');
        for (const property of ['left', 'top', 'right', 'bottom', 'width', 'height', 'transform', 'z-index']) {
            panel.style.removeProperty(property);
        }
        panel.dispatchEvent(new CustomEvent('paneldockchange', { detail: { dock: dockName } }));
        return true;
    }

    undockPanel(panelId) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        if (!panel || !this.isDocked(panel)) return false;
        const home = document.getElementById('canvas-container');
        if (!home) return false;

        home.append(panel);
        panel.style.removeProperty('--dock-panel-basis');
        for (const property of ['left', 'top', 'right', 'bottom', 'width', 'height', 'transform', 'z-index']) {
            panel.style.removeProperty(property);
        }
        this.restorePanelGeometry(panelId);
        this.keepPanelInWorkspace(panel);
        this.bringToFront(panel);
        panel.dispatchEvent(new CustomEvent('paneldockchange', { detail: { dock: null } }));
        return true;
    }

    positionPanelBelowElement(panelId, anchorEl, preferredAlign = 'left', gap = 10, offsetX = 0) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        if (!panel || !anchorEl || panel.dataset.lastGeometry) return;

        const anchorRect = anchorEl.getBoundingClientRect();
        const panelRect = panel.getBoundingClientRect();
        const viewportPadding = 12;
        const width = panelRect.width || parseFloat(panel.style.width) || 320;

        let left;
        if (preferredAlign === 'right') {
            left = anchorRect.right - width;
        } else if (preferredAlign === 'center') {
            left = anchorRect.left + anchorRect.width / 2 - width / 2;
        } else {
            left = anchorRect.left;
        }
        left += offsetX;
        let top = anchorRect.bottom + gap;

        left = Math.max(viewportPadding, Math.min(left, window.innerWidth - width - viewportPadding));
        top = Math.max(viewportPadding, Math.min(top, window.innerHeight - 120));

        panel.style.left = `${left}px`;
        panel.style.top = `${top}px`;
        panel.style.right = 'auto';
        panel.style.bottom = 'auto';
        panel.style.transform = 'translate(0px, 0px)';
    }

    showPanel(panelId, display = 'flex', options = {}) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        if (!panel) return;

        panel.classList.remove('hidden');
        panel.style.display = display;
        panel.style.opacity = '';
        if (this.isDocked(panel)) return;
        if (options.anchorEl) {
            this.positionPanelBelowElement(
                panelId,
                options.anchorEl,
                options.align || 'left',
                options.gap ?? 10,
                options.offsetX || 0
            );
        }
        this.restorePanelGeometry(panelId);
        this.keepPanelInWorkspace(panel);
        this.bringToFront(panel);
        panel.style.opacity = '0';

        panel.offsetHeight;

        panel.style.transition = 'opacity 0.2s ease';
        panel.style.opacity = '1';

        setTimeout(() => {
            panel.style.transition = '';
        }, 200);
    }

    hidePanel(panelId) {
        const panel = this.getPanelRecord(panelId)?.panel || document.getElementById(panelId);
        if (!panel) return;

        this.savePanelGeometry(panelId);
        panel.style.transition = 'opacity 0.2s ease';
        panel.style.opacity = '0';

        setTimeout(() => {
            panel.style.display = 'none';
            panel.classList.add('hidden');
            panel.style.opacity = '';
        }, 200);
    }

    togglePanel(panelId, display = 'flex', options = {}) {
        if (this.isPanelVisible(panelId)) {
            this.hidePanel(panelId);
            return false;
        }

        this.showPanel(panelId, display, options);
        return true;
    }

    /**
     * Setup panel drag and resize
     */
    setupPanelDragAndResize(panel, header, dockable) {
        let isDragging = false;
        let isResizing = false;
        let resizeDirection = null;
        let currentX, currentY, initialX, initialY;
        let xOffset = 0, yOffset = 0;
        let startWidth, startHeight;
        let startTransformX, startTransformY;
        let pointerId;
        let moved = false;
        const home = this.isDocked(panel) ? document.getElementById('canvas-container') : panel.parentElement;
        const docks = dockable ? [...document.querySelectorAll('[data-panel-dock]')].map(target => ({
            target, preview: document.querySelector(`[data-dock-preview="${target.dataset.panelDock}"]`),
        })) : [];
        if (dockable) header.classList.add('dockable-header');
        const moveEvent = dockable ? 'pointermove' : 'mousemove';
        const endEvent = dockable ? 'pointerup' : 'mouseup';
        const dockAt = event => docks.find(({ preview }) => {
            const bounds = preview.getBoundingClientRect();
            return event.clientX >= bounds.left && event.clientX <= bounds.right &&
                event.clientY >= bounds.top && event.clientY <= bounds.bottom;
        });

        const resizeBorderWidth = 12;

        const lockPanelPosition = () => {
            this.lockPanelToViewportPosition(panel);
            xOffset = 0;
            yOffset = 0;
        };

        // Mouse move to detect edges
        panel.addEventListener('mousemove', (e) => {
            if (isDragging || isResizing || this.isDocked(panel)) return;

            const rect = panel.getBoundingClientRect();
            const x = e.clientX - rect.left;
            const y = e.clientY - rect.top;

            let cursor = 'default';
            resizeDirection = null;

            const isNearLeftEdge = x < resizeBorderWidth;
            const isNearRightEdge = x > rect.width - resizeBorderWidth;
            const isNearTopEdge = y < resizeBorderWidth;
            const isNearBottomEdge = y > rect.height - resizeBorderWidth;

            if (isNearLeftEdge && isNearTopEdge) {
                cursor = 'nw-resize';
                resizeDirection = 'nw';
            } else if (isNearRightEdge && isNearTopEdge) {
                cursor = 'ne-resize';
                resizeDirection = 'ne';
            } else if (isNearLeftEdge && isNearBottomEdge) {
                cursor = 'sw-resize';
                resizeDirection = 'sw';
            } else if (isNearRightEdge && isNearBottomEdge) {
                cursor = 'se-resize';
                resizeDirection = 'se';
            } else if (isNearLeftEdge) {
                cursor = 'w-resize';
                resizeDirection = 'w';
            } else if (isNearRightEdge) {
                cursor = 'e-resize';
                resizeDirection = 'e';
            } else if (isNearTopEdge) {
                cursor = 'n-resize';
                resizeDirection = 'n';
            } else if (isNearBottomEdge) {
                cursor = 's-resize';
                resizeDirection = 's';
            }

            panel.style.cursor = cursor;
        });

        // Mouse down to start drag or resize
        panel.addEventListener('mousedown', (e) => {
            if (this.isDocked(panel)) return;
            this.bringToFront(panel);

            if (e.target === header || header.contains(e.target)) {
                return;
            }

            if (resizeDirection) {
                e.preventDefault();
                lockPanelPosition();
                isResizing = true;

                // Disable transition animation during resize to avoid delay
                panel.style.transition = 'none';

                const rect = panel.getBoundingClientRect();
                const style = window.getComputedStyle(panel);
                const matrix = new DOMMatrixReadOnly(style.transform);

                startWidth = rect.width;
                startHeight = rect.height;
                startTransformX = matrix.m41;
                startTransformY = matrix.m42;
                initialX = e.clientX;
                initialY = e.clientY;

                document.addEventListener('mousemove', resize);
                document.addEventListener('mouseup', stopResize);
            }
        });

        // Drag start
        const dragStart = (e) => {
            if (e.button !== 0 || isDragging || isResizing) return;
            this.bringToFront(panel);

            const target = e.target;
            if (target.tagName === 'BUTTON' || target.tagName === 'SELECT' ||
                target.closest('button') || target.closest('.code-editor-actions')) {
                return;
            }

            if (target === header || header.contains(target)) {
                if (!this.isDocked(panel)) lockPanelPosition();
                initialX = e.clientX - xOffset;
                initialY = e.clientY - yOffset;
                pointerId = e.pointerId;
                moved = false;
                isDragging = true;
                header.style.cursor = 'grabbing';

                // Disable transition animation during drag to avoid delay
                panel.style.transition = 'none';

                document.addEventListener(moveEvent, drag);
                document.addEventListener(endEvent, dragEnd);
                if (dockable) document.addEventListener('pointercancel', dragEnd);
            }
        };

        const drag = (e) => {
            if (isDragging && e.pointerId === pointerId) {
                e.preventDefault();
                if (dockable && !moved && Math.hypot(e.clientX - initialX, e.clientY - initialY) < 5) return;
                moved = true;
                if (this.isDocked(panel)) {
                    const rect = panel.getBoundingClientRect();
                    home.append(panel);
                    panel.style.removeProperty('--dock-panel-basis');
                    panel.style.height = `${rect.height}px`;
                    panel.style.transform = 'none';
                    panel.style.left = `${rect.left}px`;
                    panel.style.top = `${rect.top}px`;
                    panel.style.right = 'auto';
                    panel.style.bottom = 'auto';
                    panel.style.width = `${rect.width}px`;
                    panel.style.cursor = '';
                    this.bringToFront(panel);
                    panel.dispatchEvent(new CustomEvent('paneldockchange', { detail: { dock: null } }));
                }
                currentX = e.clientX - initialX;
                currentY = e.clientY - initialY;
                xOffset = currentX;
                yOffset = currentY;
                panel.style.transform = `translate(${currentX}px, ${currentY}px)`;
                const destination = dockAt(e);
                for (const dock of docks) dock.preview.classList.toggle('active', dock === destination);
            }
        };

        const dragEnd = (event) => {
            if (event.pointerId !== pointerId) return;
            isDragging = false;
            header.style.cursor = '';

            // Restore transition animation after drag ends
            panel.style.transition = '';

            document.removeEventListener(moveEvent, drag);
            document.removeEventListener(endEvent, dragEnd);
            if (dockable) document.removeEventListener('pointercancel', dragEnd);
            for (const dock of docks) dock.preview.classList.remove('active');
            if (this.isDocked(panel)) return;
            this.keepPanelInWorkspace(panel);
            this.savePanelGeometry(panel.id);
            const destination = moved && event.type !== 'pointercancel' && dockAt(event);
            if (destination) {
                this.dockPanel(panel.id, destination.target.dataset.panelDock);
                xOffset = 0;
                yOffset = 0;
            }
        };

        const resize = (e) => {
            if (!isResizing) return;
            e.preventDefault();

            if (panel._resizeFrame) return;

            panel._resizeFrame = requestAnimationFrame(() => {
                panel._resizeFrame = null;

                const dx = e.clientX - initialX;
                const dy = e.clientY - initialY;

                let newWidth = startWidth;
                let newHeight = startHeight;
                let newTransformX = startTransformX;
                let newTransformY = startTransformY;

                if (resizeDirection.includes('w')) {
                    const desiredWidth = startWidth - dx;
                    newWidth = Math.max(280, desiredWidth);
                    if (desiredWidth >= 280) {
                        newTransformX = startTransformX + dx;
                    } else {
                        newTransformX = startTransformX - (startWidth - 280);
                    }
                }

                if (resizeDirection.includes('e')) {
                    newWidth = Math.max(280, startWidth + dx);
                    newTransformX = startTransformX;
                }

                if (resizeDirection.includes('s')) {
                    newHeight = Math.max(100, startHeight + dy);
                    newTransformY = startTransformY;
                }

                if (resizeDirection.includes('n')) {
                    const desiredHeight = startHeight - dy;
                    newHeight = Math.max(100, desiredHeight);
                    if (desiredHeight >= 100) {
                        newTransformY = startTransformY + dy;
                    } else {
                        newTransformY = startTransformY + (startHeight - 100);
                    }
                }

                panel.style.width = newWidth + 'px';
                panel.style.height = newHeight + 'px';
                panel.style.transform = `translate(${newTransformX}px, ${newTransformY}px)`;

                xOffset = newTransformX;
                yOffset = newTransformY;
            });
        };

        const stopResize = () => {
            isResizing = false;
            resizeDirection = null;
            panel.style.cursor = 'default';

            // Restore transition animation after resize ends
            panel.style.transition = '';

            document.removeEventListener('mousemove', resize);
            document.removeEventListener('mouseup', stopResize);
            const saveSize = () => {
                this.keepPanelInWorkspace(panel);
                this.savePanelGeometry(panel.id);
            };
            if (panel._resizeFrame) requestAnimationFrame(saveSize);
            else saveSize();
        };

        header.addEventListener(dockable ? 'pointerdown' : 'mousedown', dragStart);
    }

    /**
     * Initialize all panels
     */
    initAllPanels() {
        this.registerPanel('floating-files-panel', undefined, true);
        this.registerPanel('floating-model-tree');
        this.registerPanel('floating-joints-panel', undefined, true);
        this.registerPanel('floating-help-panel');
        this.registerPanel('floating-fk-panel', undefined, true);
        this.registerPanel('floating-vision-panel', undefined, true);
        this.registerPanel('floating-teaching-panel', undefined, true);
        this.registerPanel('floating-terminal-panel', undefined, true);
        this.registerPanel('code-editor-panel', '.code-editor-header');
        if (window.matchMedia('(max-width: 700px)').matches) {
            document.getElementById('floating-joints-panel')?.classList.add('hidden');
            document.getElementById('toggle-joints-panel')?.classList.remove('active');
        }
        const topBar = document.getElementById('top-control-bar');
        if (topBar) {
            const layout = () => {
                const top = Math.ceil(topBar.getBoundingClientRect().bottom + 12);
                document.documentElement.style.setProperty('--workspace-top', `${top}px`);
                this.panels.forEach(({ panel }) => this.keepPanelInWorkspace(panel));
            };
            new ResizeObserver(layout).observe(topBar);
            window.addEventListener('resize', layout);
            layout();
        }

        // Setup all maximize buttons (common functionality)
        this.setupMaximizeButtons();
    }

    /**
     * Setup maximize buttons (common functionality)
     * Automatically find all buttons with panel-maximize-btn class and bind events
     */
    setupMaximizeButtons() {
        // Find all maximize buttons
        const maximizeButtons = document.querySelectorAll('.panel-maximize-btn');

        maximizeButtons.forEach(button => {
            // Get panel ID from data-panel-id attribute
            const panelId = button.getAttribute('data-panel-id');

            if (!panelId) {
                return;
            }

            const panel = document.getElementById(panelId);
            if (!panel) {
                return;
            }

            // Bind click event
            button.addEventListener('click', () => {
                const maximized = panel.classList.toggle('maximized');
                button.textContent = maximized ? '❐' : '⛶';
            });
        });
    }
}
