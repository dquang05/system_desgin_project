const express = require('express');
const http = require('http');
const { Server } = require('socket.io');
const dgram = require('dgram');
const path = require('path');

const app = express();
const server = http.createServer(app);
const io = new Server(server);

// The two UDP directions use separate ports in the firmware protocol.
const UDP_PORT = Number(process.env.UDP_PORT || 54321);
const MCU_COMMAND_PORT = 54322;
const HTTP_PORT = process.env.PORT || 3000;

let udpSocket = null;
let isReconnecting = false;
let reconnectTimer = null;
let esp32Ip = null;

app.use(express.static(path.join(__dirname, 'public')));

/**
 * Releases the UDP listener and clears any pending reconnect timer.
 */
function cleanupResources() {
    if (udpSocket) {
        try {
            udpSocket.close();
        } catch (err) {
            console.error('Error closing UDP socket:', err.message);
        }
        udpSocket = null;
    }
    
    if (reconnectTimer) {
        clearTimeout(reconnectTimer);
        reconnectTimer = null;
    }
    
    isReconnecting = false;
}

/**
 * Initializes and starts the UDP server for receiving telemetry data.
 * Implements self-recovery in case of errors.
 */
function startUdpServer() {
    if (udpSocket) return; // Prevent duplicate socket creation

    try {
        udpSocket = dgram.createSocket('udp4');

        udpSocket.on('error', (err) => {
            console.error(`UDP server error:\n${err.stack}`);
            
            // Handle EADDRINUSE specifically
            if (err.code === 'EADDRINUSE') {
                console.error(`Port ${UDP_PORT} is already in use.`);
            }

            cleanupResources();
            io.to('log_subscribers').emit('status', 'reconnecting'); 
            
            // Self-recovery: Attempt to reconnect after 3 seconds
            if (!isReconnecting) {
                isReconnecting = true;
                reconnectTimer = setTimeout(() => {
                    console.log("Attempting to reconnect...");
                    isReconnecting = false;
                    startUdpServer();
                }, 3000);
            }
        });

        udpSocket.on('message', (msg, rinfo) => {
            // Reply to the IPv4 address of the latest telemetry sender.
            if (rinfo && rinfo.address) {
                esp32Ip = rinfo.address;
            }
            
            try {
                // The browser also supports plain-text telemetry and logs.
                const logData = msg.toString('utf8');
                const fromAddress = rinfo ? `${rinfo.address}:${rinfo.port}` : 'unknown';
                
                io.to('log_subscribers').emit('log', { 
                    timestamp: new Date().toLocaleTimeString(), 
                    data: logData, 
                    from: fromAddress
                });
            } catch (err) {
                console.error("Malformed packet received", err.message);
            }
        });

        udpSocket.on('listening', () => {
            const address = udpSocket.address();
            console.log(`UDP server listening ${address.address}:${address.port}`);
            isReconnecting = false;
            io.to('log_subscribers').emit('status', 'listening');
        });

        udpSocket.bind(UDP_PORT);
    } catch (err) {
        console.error("Failed to create UDP socket", err.message);
        cleanupResources();
        io.to('log_subscribers').emit('status', 'reconnecting');
    }
}

function forwardCommand(socket, data) {
    if (!esp32Ip || !udpSocket) {
        socket.emit('error_msg', 'Cannot send command. Wait for ESP32 telemetry.');
        return;
    }

    const destination = esp32Ip;
    try {
        const payload = JSON.stringify(data);
        udpSocket.send(payload, MCU_COMMAND_PORT, destination, (err) => {
            if (err) {
                console.error('Failed to send UDP packet:', err.message);
                socket.emit('error_msg', 'Failed to send UDP packet.');
            } else {
                console.log(`Sent UDP packet to ${destination}:${MCU_COMMAND_PORT}`, payload);
            }
        });
    } catch (err) {
        console.error('Failed to forward UDP command:', err.message);
        socket.emit('error_msg', 'Error processing command.');
    }
}

io.on('connection', (socket) => {
    console.log('Frontend connected');
    
    // Each browser subscribes to the running UDP stream independently.
    socket.emit('status', 'disconnected');

    // Keep the older event names for dashboard clients using them.
    for (const event of ['send_udp', 'send_tune', 'send_manual_drive']) {
        socket.on(event, (data) => forwardCommand(socket, data));
    }

    socket.on('command', (cmd) => {
        if (cmd === 'connect') {
            socket.join('log_subscribers');
            if (udpSocket && !isReconnecting) {
                socket.emit('status', 'listening');
            } else if (isReconnecting) {
                socket.emit('status', 'reconnecting');
            } else {
                startUdpServer();
            }
        } else if (cmd === 'disconnect') {
            socket.leave('log_subscribers');
            socket.emit('status', 'disconnected');
        }
    });


    socket.on('disconnect', () => {
        console.log('Frontend disconnected');
    });
});

server.listen(HTTP_PORT, () => {
    console.log(`Web interface running at http://localhost:${HTTP_PORT}`);
    // Learn the MCU address even before a browser subscribes.
    startUdpServer();
});

// Release UDP resources before terminating the HTTP and Socket.IO process.
process.on('SIGINT', () => {
    cleanupResources();
    process.exit();
});
process.on('SIGTERM', () => {
    cleanupResources();
    process.exit();
});
