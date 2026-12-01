export class LogViewer {
    constructor() {
        this.logContainer = document.getElementById('log-container');
        this.logList = document.getElementById('log-list');
        this.toggleAutoscroll = document.getElementById('toggle-autoscroll');

        this.MAX_LOGS = 1000;
        this.logBatch = [];
        this.isRendering = false;
        this.isActive = true;
        this.renderLogs = this.renderLogs.bind(this);
    }

    setActive(active) {
        this.isActive = active;
        this.scheduleRender();
    }

    addLog(logEntry) {
        // Keep the newest entries even while the log tab is hidden.
        this.logBatch.push(logEntry);
        if (this.logBatch.length > this.MAX_LOGS) {
            this.logBatch.splice(0, this.logBatch.length - this.MAX_LOGS);
        }
        this.scheduleRender();
    }

    scheduleRender() {
        if (this.isActive && this.logBatch.length > 0 && !this.isRendering) {
            this.isRendering = true;
            requestAnimationFrame(this.renderLogs);
        }
    }

    renderLogs() {
        this.isRendering = false;
        if (!this.isActive || this.logBatch.length === 0) return;

        const fragment = document.createDocumentFragment();
        for (const entry of this.logBatch.splice(0)) {
            const item = document.createElement('li');
            item.innerHTML = [
                '<div class="log-meta"><span class="timestamp"></span> ',
                '<span class="source"></span></div>',
                '<div class="log-content"></div>'
            ].join('');

            // The template is static. Packet data is inserted only as text.
            item.querySelector('.timestamp').textContent = entry.timestamp;
            item.querySelector('.source').textContent = '[' + entry.from + ']';
            item.querySelector('.log-content').appendChild(this.formatLogData(entry.data));
            fragment.appendChild(item);
        }

        this.logList.appendChild(fragment);
        while (this.logList.children.length > this.MAX_LOGS) {
            this.logList.firstElementChild.remove();
        }

        if (this.toggleAutoscroll.checked) {
            this.logContainer.scrollTop = this.logContainer.scrollHeight;
        }
    }

    clear() {
        this.logList.replaceChildren();
        this.logBatch = [];
    }

    formatLogData(data) {
        let json;
        try {
            json = JSON.stringify(JSON.parse(data), null, 2);
        } catch {
            const plainText = document.createElement('span');
            plainText.className = 'plain-text';
            plainText.textContent = data;
            return plainText;
        }

        const block = document.createElement('pre');
        block.className = 'json-block';
        const tokenPattern = /"(?:[^"\\]|\\.)*"(\s*:)?|\b(true|false|null)\b|-?\d+(?:\.\d+)?(?:e[+-]?\d+)?/gi;

        let previousEnd = 0;
        for (const token of json.matchAll(tokenPattern)) {
            block.append(json.slice(previousEnd, token.index));

            const value = token[0];
            const span = document.createElement('span');
            if (value.startsWith('"')) {
                span.className = token[1] ? 'json-key' : 'json-string';
            } else if (value === 'null') {
                span.className = 'json-null';
            } else {
                span.className = token[2] ? 'json-boolean' : 'json-number';
            }
            span.textContent = value;
            block.appendChild(span);
            previousEnd = token.index + value.length;
        }
        block.append(json.slice(previousEnd));
        return block;
    }
}
